/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "stock3a_client.h"

#include <cerrno>
#include <cstring>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <sys/un.h>
#include <unistd.h>
#include <vector>

#ifdef __aarch64__
#include <arm_neon.h>
#endif

namespace libcamera::ipa::camss {

namespace {

/* An A3R1 reply ends before the brightness fields. */
constexpr size_t kPlainDecision = offsetof(Stock3aDecision, brightCells);

/* Little-endian on both ends; layouts mirror daemon.py. */
struct Hello {
	char magic[4];
	uint32_t status, delay;
	/* The start values, as a reply */
	char startMagic[4];
	uint32_t startStatus;
	uint8_t start[kPlainDecision];
} __attribute__((packed));

struct Request {
	char magic[4];
	uint32_t sequence;
	uint64_t timestampUs;
	uint32_t exposureLines, analogueGainCode, length;
} __attribute__((packed));

static_assert(sizeof(Hello) == 96 && sizeof(Request) == 28 &&
	      sizeof(Stock3aDecision) == 88 && sizeof(StockAfRequest) == 60 &&
	      sizeof(StockAfReply) == 284 && sizeof(Stock3aControls) == 24 &&
	      sizeof(StockAfView) == 36);
static_assert(kStockPdSize == kPdWidth * 2 * kPdHeight + 2048);

/*
 * The daemon takes the stock blocks only. Drop the kernel's later ones from
 * the QCIS container: tintless BG (0x8005, titan170_tlbg), BF (0x8006,
 * titan170_bf) and RS (0x8007, titan170_rs).
 */
constexpr uint16_t kFirstExtraBlock = 0x8005;

std::vector<uint8_t> stockBlocks(const uint8_t *data, size_t size)
{
	std::vector<uint8_t> out(data, data + 8);
	for (size_t at = 8; size - at >= 8;) {
		uint16_t type;
		uint32_t length;
		memcpy(&type, data + at, sizeof(type));
		memcpy(&length, data + at + 4, sizeof(length));
		if (length < 8 || length > size - at)
			break;
		if (type < kFirstExtraBlock)
			out.insert(out.end(), data + at, data + at + length);
		at += length;
	}

	const uint32_t payload = out.size() - 8;
	memcpy(out.data() + 4, &payload, sizeof(payload));
	return out;
}

} /* namespace */

bool Stock3aClient::connect(const char *path, int startTimeoutMs)
{
	close();

	sockaddr_un addr = {};
	addr.sun_family = AF_UNIX;
	if (strlen(path) >= sizeof(addr.sun_path))
		return false;
	strcpy(addr.sun_path, path);

	fd_ = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
	if (fd_ < 0)
		return false;

	timeval tv = { startTimeoutMs / 1000, (startTimeoutMs % 1000) * 1000 };
	/* A statistics block fits the buffer of an idle daemon, mostly. */
	int size = 1 << 20;
	Hello hello;
	if (setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)) ||
	    setsockopt(fd_, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv)) ||
	    setsockopt(fd_, SOL_SOCKET, SO_SNDBUF, &size, sizeof(size)) ||
	    ::connect(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) ||
	    !receiveHello(&hello, sizeof(hello)) || memcmp(hello.magic, "A3H3", 4) ||
	    hello.status) {
		close();
		return false;
	}

	/* From here a stuck daemon may hold the statistics thread this long. */
	tv = { 0, 100000 };
	if (setsockopt(fd_, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv))) {
		close();
		return false;
	}

	delay_ = hello.delay;
	start_ = {};
	memcpy(&start_, hello.start, sizeof(hello.start));
	/* No frame's number, but what the daemon can do; 0 from an older one */
	brightness_ = start_.sequence & 1;
	start_.sequence = 0;
	return true;
}

bool Stock3aClient::submit(uint32_t sequence, uint64_t timestampUs, uint32_t exposureLines,
			   uint32_t analogueGainCode, const void *stats, size_t size)
{
	if (fd_ < 0 || busy_)
		return false;

	std::vector<uint8_t> stock;
	if (size > kStatsSize) {
		stock = stockBlocks(static_cast<const uint8_t *>(stats), size);
		stats = stock.data();
		size = stock.size();
	}
	/* Other statistics never fit later either: let the caller fall back. */
	if (size != kStatsSize) {
		close();
		return false;
	}

	Request request = { { 'A', '3', 'Q', brightness_ ? '2' : '1' }, sequence, timestampUs, exposureLines,
			    analogueGainCode, static_cast<uint32_t>(size) };
	if (!transfer(&request, sizeof(request), true) ||
	    !transfer(const_cast<void *>(stats), size, true)) {
		close();
		return false;
	}

	sequence_ = sequence;
	received_ = 0;
	busy_ = true;
	return true;
}

bool Stock3aClient::limitFrameRate(float lowest, float highest)
{
	struct {
		char magic[4];
		float lowest, highest;
	} __attribute__((packed)) message = { { 'A', '3', 'L', '1' }, lowest, highest };
	return tell(&message, sizeof(message));
}

bool Stock3aClient::setControls(const Stock3aControls &controls)
{
	struct {
		char magic[4];
		Stock3aControls controls;
	} __attribute__((packed)) message = { { 'A', '3', 'C', '1' }, controls };
	return tell(&message, sizeof(message));
}

bool Stock3aClient::setAfView(const StockAfView &view)
{
	struct {
		char magic[4];
		StockAfView view;
	} __attribute__((packed)) message = { { 'A', '3', 'C', '2' }, view };
	return tell(&message, sizeof(message));
}

/* A message without a reply, at any time */
bool Stock3aClient::tell(const void *message, size_t size)
{
	if (fd_ < 0)
		return false;
	if (!transfer(const_cast<void *>(message), size, true)) {
		close();
		return false;
	}
	return true;
}

bool Stock3aClient::setFaces(const void *result, size_t size)
{
	uint8_t message[4 + kFacesSize] = { 'A', '3', 'D', '3' };
	if (fd_ < 0 || size != kFacesSize)
		return false;
	memcpy(message + 4, result, size);
	if (!transfer(message, sizeof(message), true)) {
		close();
		return false;
	}
	return true;
}

std::vector<StockPhoto> Stock3aClient::photo(const std::vector<int32_t> &evs)
{
	constexpr unsigned int kPhotos = 4;
	if (fd_ < 0 || !brightness_ || evs.size() > kPhotos)
		return {};

	struct {
		char magic[4];
		int8_t evs[kPhotos][2];
	} __attribute__((packed)) request = { { 'A', '3', 'B', '1' }, {} };
	for (unsigned int i = 0; i < evs.size(); i++) {
		request.evs[i][0] = evs[i] != kNoEv;
		request.evs[i][1] = evs[i] != kNoEv ? evs[i] : 0;
	}
	struct {
		char magic[4];
		uint32_t status;
		StockPhoto photos[kPhotos];
	} __attribute__((packed)) reply;
	static_assert(sizeof(request) == 12 && sizeof(reply) == 136);

	/* A decision takes 60 ms at most, this 3 ms. */
	const timeval tv = { 0, 300000 };
	const size_t pending = busy_ ? 8 + sizeof(Stock3aDecision) - received_ : 0;
	if (setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)) ||
	    !transfer(reply_ + received_, pending, false) ||
	    !transfer(&request, sizeof(request), true) ||
	    !transfer(&reply, sizeof(reply), false) ||
	    memcmp(reply.magic, "A3E1", 4) || reply.status) {
		close();
		return {};
	}

	busy_ = false;
	return { reply.photos, reply.photos + evs.size() };
}

/* Whether a whole reply of \a size bytes is in reply_ by now */
bool Stock3aClient::receiveReply(size_t size)
{
	if (fd_ < 0)
		return false;

	ssize_t n = recv(fd_, reply_ + received_, size - received_, MSG_DONTWAIT);
	if (n < 0 && (errno == EAGAIN || errno == EINTR))
		return false;
	/* End of stream, or a reply that was not asked for. */
	if (n <= 0 || !busy_) {
		close();
		return false;
	}

	received_ += n;
	return received_ == size;
}

std::optional<Stock3aDecision> Stock3aClient::receive()
{
	const size_t size = brightness_ ? sizeof(Stock3aDecision) : kPlainDecision;
	if (!receiveReply(8 + size))
		return std::nullopt;

	uint32_t status;
	Stock3aDecision decision = {};
	memcpy(&status, reply_ + 4, sizeof(status));
	memcpy(&decision, reply_ + 8, size);
	if (memcmp(reply_, brightness_ ? "A3R2" : "A3R1", 4) || status || decision.sequence != sequence_) {
		close();
		return std::nullopt;
	}

	busy_ = false;
	return decision;
}

bool Stock3aClient::submitAf(const StockAfRequest &head, const uint8_t *bf,
			     const uint8_t *pd)
{
	if (fd_ < 0 || busy_)
		return false;

	char magic[4] = { 'A', '3', 'F', '1' };
	StockAfRequest request = head;
	if (!transfer(magic, sizeof(magic), true) ||
	    !transfer(&request, sizeof(request), true) ||
	    !transfer(const_cast<uint8_t *>(bf), kStockBfSize, true) ||
	    ((head.flags & (kStockAfPd | kStockAfPdShared)) == kStockAfPd &&
	     !transfer(const_cast<uint8_t *>(pd), kStockPdSize, true))) {
		close();
		return false;
	}

	sequence_ = head.sequence;
	received_ = 0;
	busy_ = true;
	return true;
}

std::optional<StockAfReply> Stock3aClient::receiveAf()
{
	if (!receiveReply(4 + sizeof(StockAfReply)))
		return std::nullopt;

	StockAfReply reply;
	memcpy(&reply, reply_ + 4, sizeof(reply));
	if (memcmp(reply_, "A3S1", 4) || reply.status || reply.sequence != sequence_) {
		close();
		return std::nullopt;
	}

	busy_ = false;
	return reply;
}

bool stockBf(const uint8_t *block, size_t size, uint8_t *out)
{
	/* header, num_regions, reserved, then the hardware records */
	constexpr size_t kRecords = 16;
	constexpr unsigned int kRegions = 25;
	if (size != kRecords + kRegions * 32)
		return false;

	uint64_t sums[4][kRegions];
	uint32_t counts[2][kRegions];
	uint32_t seen = 0;
	for (unsigned int i = 0; i < kRegions; i++) {
		uint64_t w[4];
		memcpy(w, block + kRecords + i * 32, sizeof(w));
		const unsigned int region = w[1] >> 54 & 0xff;
		if (region >= kRegions || seen & 1 << region)
			return false;
		seen |= 1 << region;

		/* H sum, V sum, H sharpness, V sharpness, H and V counts */
		sums[0][region] = w[0] & ((UINT64_C(1) << 37) - 1);
		sums[1][region] = w[2] & ((UINT64_C(1) << 37) - 1);
		sums[2][region] = w[1] & ((UINT64_C(1) << 40) - 1);
		sums[3][region] = w[3] & ((UINT64_C(1) << 40) - 1);
		counts[0][region] = w[0] >> 39 & 0x7fffff;
		counts[1][region] = w[2] >> 39 & 0x7fffff;
	}

	memcpy(out, sums, sizeof(sums));
	memcpy(out + sizeof(sums), counts, sizeof(counts));
	return true;
}

bool stockPd(const uint8_t *frame, size_t size, unsigned int stride, uint8_t *out)
{
	constexpr size_t kLine = kPdWidth * 5 / 4;
	if (stride < kLine || size < stride * (kPdHeight - 1) + kLine)
		return false;

	/* Four MSB bytes, then one with the 4x2 low bits */
	for (unsigned int y = 0; y < kPdHeight; y++) {
		const uint8_t *in = frame + static_cast<size_t>(y) * stride;
		uint16_t line[kPdWidth];
		unsigned int x = 0;
#ifdef __aarch64__
		/* Eight pixels from 10 of 16 bytes read, in this line's data. */
		static constexpr uint8_t kHigh[16] = { 0, 255, 1, 255, 2, 255, 3, 255,
						       5, 255, 6, 255, 7, 255, 8, 255 };
		static constexpr uint8_t kLow[16] = { 4, 255, 4, 255, 4, 255, 4, 255,
						      9, 255, 9, 255, 9, 255, 9, 255 };
		static constexpr int16_t kShift[8] = { 0, -2, -4, -6, 0, -2, -4, -6 };
		for (; x + 16 <= kPdWidth; x += 8, in += 10) {
			const uint8x16_t bytes = vld1q_u8(in);
			const uint16x8_t high = vreinterpretq_u16_u8(vqtbl1q_u8(bytes, vld1q_u8(kHigh)));
			const uint16x8_t low = vreinterpretq_u16_u8(vqtbl1q_u8(bytes, vld1q_u8(kLow)));
			vst1q_u16(line + x, vorrq_u16(vshlq_n_u16(high, 2),
						      vandq_u16(vshlq_u16(low, vld1q_s16(kShift)),
								vdupq_n_u16(3))));
		}
#endif
		for (; x < kPdWidth; x += 4, in += 5) {
			for (unsigned int k = 0; k < 4; k++)
				line[x + k] = in[k] << 2 | (in[4] >> 2 * k & 3);
		}
		memcpy(out + static_cast<size_t>(y) * sizeof(line), line, sizeof(line));
	}
	memset(out + kPdHeight * kPdWidth * 2, 0, kStockPdSize - kPdHeight * kPdWidth * 2);

	return true;
}

void Stock3aClient::close()
{
	if (fd_ >= 0)
		::close(fd_);
	fd_ = -1;
	busy_ = false;
	if (pd_)
		munmap(pd_, kStockPdSize);
	pd_ = nullptr;
}

/* The hello, whose first byte carries the PD buffer's descriptor, if any. */
bool Stock3aClient::receiveHello(void *data, size_t size)
{
	alignas(cmsghdr) char control[CMSG_SPACE(sizeof(int))];
	iovec iov = { data, size };
	msghdr message = {};
	message.msg_iov = &iov;
	message.msg_iovlen = 1;
	message.msg_control = control;
	message.msg_controllen = sizeof(control);

	const ssize_t n = recvmsg(fd_, &message, MSG_CMSG_CLOEXEC);
	if (n <= 0)
		return false;

	const cmsghdr *header = CMSG_FIRSTHDR(&message);
	if (header && header->cmsg_level == SOL_SOCKET && header->cmsg_type == SCM_RIGHTS &&
	    header->cmsg_len == CMSG_LEN(sizeof(int))) {
		int fd;
		struct stat status;
		memcpy(&fd, CMSG_DATA(header), sizeof(fd));
		if (!fstat(fd, &status) && status.st_size == static_cast<off_t>(kStockPdSize)) {
			void *map = mmap(nullptr, kStockPdSize, PROT_READ | PROT_WRITE,
					 MAP_SHARED | MAP_POPULATE, fd, 0);
			if (map != MAP_FAILED)
				pd_ = static_cast<uint8_t *>(map);
		}
		::close(fd);
	}

	return transfer(static_cast<char *>(data) + n, size - n, false);
}

/* The timeout is per syscall; a daemon that trickles bytes is not a threat here. */
bool Stock3aClient::transfer(void *data, size_t size, bool write)
{
	char *p = static_cast<char *>(data);
	while (size) {
		ssize_t n = write ? send(fd_, p, size, MSG_NOSIGNAL) : recv(fd_, p, size, 0);
		if (n <= 0) {
			if (n < 0 && errno == EINTR)
				continue;
			return false;
		}
		p += n;
		size -= n;
	}
	return true;
}

} /* namespace libcamera::ipa::camss */
