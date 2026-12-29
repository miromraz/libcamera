/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "tintless_client.h"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <poll.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/un.h>
#include <unistd.h>

namespace libcamera::ipa::camss {

namespace {

constexpr size_t kRegions = 768;
constexpr size_t kRegionSize = 24;

/*
 * The library's TintlessConfig as stock's IFELSC34::CheckDependenceChange fills
 * it for a sensor mode (tools/camss_stock_lsc_live.py).
 */
struct Config {
	uint32_t columns = 17, rows = 13;
	std::array<uint32_t, 2> subgrid;
	uint32_t scale;
	std::array<uint32_t, 2> offset;
	std::array<uint32_t, 2> size;
	std::array<uint32_t, 2> region;
	uint32_t regionColumns = 32, regionRows = 24, reserved = 0;
	uint32_t saturation[4] = { 16382, 16382, 16382, 16382 };
	uint32_t bits = 14;
	uint8_t enable = 255;
	uint8_t threshold[16];
	uint8_t unknown[3] = { 0, 3, 0 };
	float strength[3] = { 0.4f, 1.0f, 1.0f };
	uint8_t history;
	uint8_t padding[3] = {};
} __attribute__((packed));

struct Request {
	char op = 'P';
	uint32_t slot = 0;
	Config config;
	struct {
		uint32_t reserved = 0, regions = kRegions, bits = 14;
		uint32_t saturation[4] = { 16383, 16383, 16383, 16383 };
		uint8_t data[3072 * kRegionSize] = {};
	} __attribute__((packed)) stats;
	TintlessClient::Mesh mesh;
} __attribute__((packed));

static_assert(sizeof(Config) == 112 && sizeof(Request) == 5 + 112 + 28 + 3072 * 24 + 3536);

/* The tuning's tintless20_sw: 1 up to the first lux index of \a range, 4 from the second */
uint8_t threshold(double lux, const std::array<double, 2> &range)
{
	const float f = static_cast<float>(lux);
	if (f >= static_cast<float>(range[1]))
		return 4;
	if (f <= static_cast<float>(range[0]))
		return 1;
	const float ratio = static_cast<float>((f - range[0]) / (range[1] - range[0]));
	return static_cast<uint8_t>(static_cast<float>(1.0 + 3.0 * ratio) + 0.5);
}

} /* namespace */

bool TintlessClient::connect(const char *path)
{
	close();

	sockaddr_un addr = {};
	addr.sun_family = AF_UNIX;
	if (strlen(path) >= sizeof(addr.sun_path))
		return false;
	strcpy(addr.sun_path, path);

	fd_ = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
	/* A request fits the socket's buffer: sending does not wait for the library. */
	const int size = 4 * sizeof(Request);
	const timeval tv = { 0, 100000 };
	const char create[5] = { 'C', 0, 0, 0, 0 };
	if (fd_ < 0 || setsockopt(fd_, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv)) ||
	    setsockopt(fd_, SOL_SOCKET, SO_SNDBUF, &size, sizeof(size)) ||
	    ::connect(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) ||
	    !send(create, sizeof(create))) {
		close();
		return false;
	}

	return true;
}

bool TintlessClient::submit(double lux, const std::vector<uint8_t> &stats, bool history,
			    const Shading &shading)
{
	if (fd_ < 0 || busy_ || stats.size() != kRegions * kRegionSize)
		return false;

	Request request;
	std::fill(std::begin(request.config.threshold), std::end(request.config.threshold),
		  threshold(lux, shading.lux));
	request.config.subgrid = shading.subgrid;
	request.config.scale = shading.scale;
	request.config.offset = shading.offset;
	request.config.size = shading.size;
	request.config.region = { shading.size[0] / 32 & ~1, shading.size[1] / 24 & ~1 };
	request.config.history = history;
	memcpy(request.stats.data, stats.data(), stats.size());
	request.mesh = shading.mesh;
	if (!send(&request, sizeof(request))) {
		close();
		return false;
	}

	received_ = 0;
	busy_ = true;
	return true;
}

std::optional<TintlessClient::Mesh> TintlessClient::receive()
{
	if (fd_ < 0)
		return std::nullopt;

	const ssize_t n = recv(fd_, reply_.data() + received_, reply_.size() - received_,
			       MSG_DONTWAIT);
	if (n < 0 && (errno == EAGAIN || errno == EINTR))
		return std::nullopt;
	/* End of stream, or a reply that was not asked for. */
	if (n <= 0 || !busy_) {
		close();
		return std::nullopt;
	}

	received_ += n;
	if (received_ != reply_.size())
		return std::nullopt;

	busy_ = false;
	int32_t status;
	Mesh mesh;
	memcpy(&status, reply_.data(), sizeof(status));
	memcpy(&mesh, reply_.data() + sizeof(status), sizeof(mesh));
	const bool valid = std::all_of(mesh.begin(), mesh.end(), [](const auto &plane) {
		return std::all_of(plane.begin(), plane.end(),
				   [](float v) { return v >= 1.0f && v <= 8.0f; });
	});
	if (status || !valid) {
		close();
		return std::nullopt;
	}

	return mesh;
}

std::optional<TintlessClient::Mesh> TintlessClient::wait(int timeoutMs)
{
	while (busy_) {
		pollfd p = { fd_, POLLIN, 0 };
		if (poll(&p, 1, timeoutMs) != 1)
			break;
		if (std::optional<Mesh> mesh = receive())
			return mesh;
	}

	close();
	return std::nullopt;
}

void TintlessClient::close()
{
	if (fd_ >= 0)
		::close(fd_);
	fd_ = -1;
	busy_ = false;
}

bool TintlessClient::send(const void *data, size_t size)
{
	const char *p = static_cast<const char *>(data);
	while (size) {
		const ssize_t n = ::send(fd_, p, size, MSG_NOSIGNAL);
		if (n < 0 && errno == EINTR)
			continue;
		if (n <= 0)
			return false;
		p += n;
		size -= n;
	}
	return true;
}

std::vector<uint8_t> tintlessStats(const uint8_t *block, size_t size)
{
	/* A 48 byte header, then each region as the hardware wrote it and decoded */
	constexpr size_t kHeader = 48, kStride = 48;
	if (size != kHeader + kRegions * kStride)
		return {};

	std::vector<uint8_t> out(kRegions * kRegionSize);
	for (size_t i = 0; i < kRegions; i++)
		memcpy(&out[i * kRegionSize], block + kHeader + i * kStride, kRegionSize);
	return out;
}

} /* namespace libcamera::ipa::camss */
