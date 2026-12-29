/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * The client of the stock multi-frame libraries.
 *
 * Without arguments: a fake helper that merges, refuses, dies and hangs, and
 * none at all. With CAMSS_MF_SOCKET (a running mfhelper) and arguments OUT
 * RAW...: a night merge of those raws, written to OUT; with two arguments: the
 * matrix between two registration images of 1600 x 1216.
 */
#include <array>
#include <chrono>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <thread>
#include <unistd.h>
#include <vector>

#include "camss_multiframe.h"

using namespace std::chrono_literals;

#define CHECK(cond)                                                   \
	do {                                                          \
		if (!(cond)) {                                        \
			std::cerr << __LINE__ << ": " #cond << "\n"; \
			return EXIT_FAILURE;                          \
		}                                                     \
	} while (0)

namespace {

constexpr camssmf::Night kNight = { 6, 4624, 3468, 5792, 0.04f, 250, 1.7f, 2.2f, 400 };

/* Answers requests until its limit, then misbehaves. */
struct FakeHelper {
	enum End { Die, Hang, Refuse };

	FakeHelper(unsigned int limit, End end)
	{
		path = "/tmp/camss-mf-" + std::to_string(getpid());
		unlink(path.c_str());
		sockaddr_un addr = {};
		addr.sun_family = AF_UNIX;
		strcpy(addr.sun_path, path.c_str());
		fd = socket(AF_UNIX, SOCK_STREAM, 0);
		if (bind(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) || listen(fd, 1))
			abort();
		thread = std::thread([this, limit, end] { serve(limit, end); });
	}

	~FakeHelper()
	{
		thread.join();
		close(fd);
		unlink(path.c_str());
	}

	void serve(unsigned int limit, End end)
	{
		const int s = accept(fd, nullptr, nullptr);
		uint32_t request[16];
		for (unsigned int n = 0;; n++) {
			iovec iov = { request, sizeof(request) };
			alignas(cmsghdr) char control[CMSG_SPACE(5 * sizeof(int))];
			msghdr m = {};
			m.msg_iov = &iov;
			m.msg_iovlen = 1;
			m.msg_control = control;
			m.msg_controllen = sizeof(control);
			if (recvmsg(s, &m, 0) != sizeof(request))
				break;
			ops += static_cast<char>(request[0]);
			int32_t reply[16] = {};
			if (cmsghdr *c = CMSG_FIRSTHDR(&m); c && request[0] == 'R') {
				/* The matrix has what the images begin with. */
				int image[2];
				memcpy(image, CMSG_DATA(c), sizeof(image));
				for (unsigned int i : { 0, 1 }) {
					float value;
					if (pread(image[i], &value, sizeof(value), 0) != sizeof(value))
						abort();
					memcpy(&reply[7 + 8 * i], &value, sizeof(value));
					close(image[i]);
				}
			} else if (c && request[0] == 'H') {
				/* The merged picture gets the request and what the others begin with. */
				int image[5];
				const unsigned int count = request[1];
				if (c->cmsg_len != CMSG_LEN((count + 1) * sizeof(int)))
					abort();
				memcpy(image, CMSG_DATA(c), (count + 1) * sizeof(int));
				uint32_t out[20] = {};
				memcpy(out, request, sizeof(request));
				for (unsigned int i = 0; i < count; i++)
					if (pread(image[i], &out[16 + i], 4, 0) != 4)
						abort();
				if (pwrite(image[count], out, sizeof(out), 0) != sizeof(out))
					abort();
				for (unsigned int i = 0; i <= count; i++)
					close(image[i]);
			} else if (c) {
				int raw;
				memcpy(&raw, CMSG_DATA(c), sizeof(raw));
				if (request[0] == 'E' && pwrite(raw, "merged", 6, 0) != 6)
					abort();
				close(raw);
			}
			if (n == limit && end == Hang)
				continue;
			if (n == limit && end == Die)
				break;
			if (n == limit)
				reply[0] = 5;
			if (send(s, reply, sizeof(reply), MSG_NOSIGNAL) != sizeof(reply))
				break;
		}
		close(s);
	}

	std::string path, ops;
	int fd;
	std::thread thread;
};

/*
 * PATH has a line per preview frame, "LUX DRC CELLS AVERAGE MEASURED SETTING
 * TYPE", TYPE from stock's library (mf_choice.py check, RULE). A setting of -1
 * starts a session. Returns how many types differ, or -1.
 */
int compareRule(const char *path)
{
	std::ifstream file(path);
	camssmf::PhotoRule rule;
	float lux, drc;
	unsigned int cells, average, measured, stock, frames = 0;
	int setting, wrong = 0;
	while (file >> std::dec >> lux >> drc >> cells >> average >> measured >> setting >> std::hex >> stock) {
		if (setting < 0) {
			rule = {};
			continue;
		}
		rule.frame(lux, drc, cells, average, measured, setting == camssmf::PhotoRule::NightMode);
		wrong += rule.type(static_cast<camssmf::PhotoRule::Setting>(setting)) != stock;
		frames++;
	}
	std::cout << frames << " preview frames of stock, " << wrong << " types differ\n";
	return file.eof() && frames ? wrong : -1;
}

/* The limits of the types, and that of HDR with its hysteresis */
bool ruleWorks()
{
	using camssmf::PhotoRule;
	PhotoRule rule;
	auto type = [&](float lux, unsigned int cells, float drc = 1, PhotoRule::Setting setting = PhotoRule::Auto,
			bool measured = true) {
		rule.frame(lux, drc, cells, 135, measured, setting == PhotoRule::NightMode);
		return rule.type(setting);
	};
	return type(319, 0) == 0 && type(320, 0) == 0x53 && type(420, 0) == 0x55 && type(999, 0) == 0 &&
	       type(400, 45) == 0x53 && type(400, 46) == 0x63 && type(400, 41) == 0x63 && type(430, 41) == 0xa2 &&
	       type(400, 0, 1, PhotoRule::Auto, false) == 0x63 && type(400, 40) == 0x53 && type(400, 41) == 0x53 &&
	       type(300, 0, 1.3f) == 0x63 && type(300, 0, 1.3f, PhotoRule::NoHdr) == 0 &&
	       type(300, 0, 1, PhotoRule::AlwaysHdr) == 0x63 && type(373, 0, 1, PhotoRule::NightMode) == 0x53 &&
	       type(374, 99, 1, PhotoRule::NightMode) == 0xbc && type(373, 0, 1, PhotoRule::NightMode, false) == 0x53 &&
	       type(374, 0, 1, PhotoRule::NightMode) == 0xbc && PhotoRule::kind(0xbc) == PhotoRule::Night &&
	       PhotoRule::frames(0xbc) == 12 && !PhotoRule::hdr(0xbc) && PhotoRule::evs(0x55).empty() &&
	       PhotoRule::hdr(0x63) && PhotoRule::frames(0x63) == 3 && PhotoRule::evs(0x63).size() == 4 &&
	       PhotoRule::hdr(0xa2) && PhotoRule::frames(0xa2) == 5 && PhotoRule::evs(0xa2).size() == 3;
}

/* Sends a whole photo; the number of requests that worked */
unsigned int photo(camssmf::Helper &helper, const std::string &path, int raw)
{
	if (!helper.connect(path.c_str()))
		return 0;
	if (!helper.nightBegin(kNight))
		return 1;
	for (unsigned int i = 0; i < kNight.frames; i++)
		if (!helper.nightAdd(raw))
			return 2 + i;
	return helper.nightEnd(raw) ? 100 : 2 + kNight.frames;
}

} /* namespace */

int main(int argc, char **argv)
{
	CHECK(ruleWorks());
	if (const char *path = getenv("CAMSS_MF_RULE"))
		CHECK(!compareRule(path));

	camssmf::Helper helper;
	const size_t size = size_t{ kNight.stride } * kNight.height;

	if (const char *path = getenv("CAMSS_MF_SOCKET"); path && argc > 6) {
		camssmf::Night night = kNight;
		night.frames = argc - 2;
		CHECK(helper.connect(path) && helper.nightBegin(night));
		int raw = -1;
		for (int i = 2; i < argc; i++) {
			std::ifstream file(argv[i], std::ios::binary);
			std::vector<char> data(size);
			CHECK(file.read(data.data(), size));
			close(raw);
			raw = memfd_create("raw", MFD_CLOEXEC);
			CHECK(write(raw, data.data(), size) == static_cast<ssize_t>(size));
			CHECK(helper.nightAdd(raw));
		}
		CHECK(helper.nightEnd(raw));
		std::vector<char> data(size);
		CHECK(pread(raw, data.data(), size, 0) == static_cast<ssize_t>(size));
		std::ofstream(argv[1], std::ios::binary).write(data.data(), size);
		std::cout << "merged " << night.frames << " frames\n";
		return EXIT_SUCCESS;
	}

	if (const char *path = getenv("CAMSS_MF_SOCKET"); path && argc == 3) {
		std::array<double, 9> matrix;
		const int first = open(argv[1], O_RDONLY), next = open(argv[2], O_RDONLY);
		CHECK(helper.connect(path) && helper.align(first, next, 1600, 1216, &matrix));
		for (double v : matrix)
			std::cout << std::setprecision(9) << v << "\n";
		return EXIT_SUCCESS;
	}

	CHECK(camssmf::memoryAvailable() > 100);

	const int raw = memfd_create("raw", MFD_CLOEXEC);
	CHECK(!ftruncate(raw, size));

	CHECK(photo(helper, "/nonexistent/mf.sock", raw) == 0);
	CHECK(!helper.error().empty());
	{
		FakeHelper fake(1000, FakeHelper::Die);
		CHECK(photo(helper, fake.path, raw) == 100);
		char text[7] = {};
		CHECK(pread(raw, text, 6, 0) == 6 && !strcmp(text, "merged"));
	}
	for (auto [limit, end] : { std::pair{ 0U, FakeHelper::Die }, { 3U, FakeHelper::Die },
				   { 7U, FakeHelper::Die }, { 0U, FakeHelper::Refuse },
				   { 7U, FakeHelper::Refuse }, { 2U, FakeHelper::Hang } }) {
		FakeHelper fake(limit, end);
		const auto start = std::chrono::steady_clock::now();
		CHECK(photo(helper, fake.path, raw) == limit + 1);
		CHECK(std::chrono::steady_clock::now() - start < 4s);
		std::cout << helper.error() << "\n";
		/* After an error every request fails at once. */
		CHECK(!helper.nightAdd(raw));
	}

	{
		FakeHelper fake(2, FakeHelper::Refuse);
		const float values[] = { 1.5, -2.25 };
		const int first = memfd_create("a", MFD_CLOEXEC), next = memfd_create("b", MFD_CLOEXEC);
		CHECK(write(first, &values[0], 4) == 4 && write(next, &values[1], 4) == 4);
		std::array<double, 9> matrix = {};
		CHECK(helper.connect(fake.path.c_str()));
		for (unsigned int i = 0; i < 2; i++)
			CHECK(helper.align(first, next, 1600, 1216, &matrix) && matrix[0] == 1.5 &&
			      matrix[8] == -2.25 && helper.connected());
		CHECK(!helper.align(first, next, 1600, 1216, &matrix) && !helper.connected());
	}

	for (unsigned int type : { 0x63, 0xa2 }) {
		using camssmf::PhotoRule;
		const std::vector<int32_t> evs = PhotoRule::evs(type);
		const auto kind = static_cast<PhotoRule::Kind>(PhotoRule::kind(type));
		std::vector<int> files;
		for (uint32_t i = 0; i <= evs.size(); i++) {
			const uint32_t value = 100 + i;
			files.push_back(memfd_create("picture", MFD_CLOEXEC));
			CHECK(write(files[i], &value, 4) == 4);
		}

		FakeHelper fake(1, FakeHelper::Refuse);
		CHECK(helper.connect(fake.path.c_str()));
		CHECK(helper.hdr(kind, files, evs, 250, 4624, 3468) && !helper.connected());
		uint32_t out[20];
		CHECK(pread(files.back(), out, sizeof(out), 0) == sizeof(out));
		CHECK(out[0] == 'H' && out[1] == evs.size() && out[2] == 4624 && out[3] == 3468 &&
		      out[4] == 4624 && out[10] == PhotoRule::kind(type));
		float iso, value;
		memcpy(&iso, &out[6], sizeof(iso));
		CHECK(iso == 250);
		for (unsigned int i = 0; i < evs.size(); i++) {
			memcpy(&value, &out[11 + i], sizeof(value));
			CHECK(value == evs[i] / 10.0f && out[16 + i] == 100 + i);
		}
		for (int file : files)
			close(file);
	}
	{
		FakeHelper fake(0, FakeHelper::Refuse);
		CHECK(helper.connect(fake.path.c_str()));
		CHECK(!helper.hdr(camssmf::PhotoRule::Llhdr, { raw, raw, raw, raw }, { 0, -30, 0 }, 250, 4624, 3468));
		std::cout << helper.error() << "\n";
	}

	return EXIT_SUCCESS;
}
