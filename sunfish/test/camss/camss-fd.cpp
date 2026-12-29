/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Replay qcom-fd jobs over real MMAP buffers, with the V4L2 ioctls substituted. */

#include <array>
#include <cerrno>
#include <cstdarg>
#include <cstdlib>
#include <cstring>
#include <endian.h>
#include <fcntl.h>
#include <iostream>
#include <string>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include "camss_fd.h"

using namespace libcamera;

namespace {

#define REQUIRE(x) do { if (!(x)) { std::cerr << "Failed line " << __LINE__ << ": " #x "\n"; std::exit(1); } } while (0)

unsigned int pixels = 640 * 480;
constexpr unsigned int stride = 1312;
constexpr unsigned int offset = 1 << 20;
std::array<uint32_t, 144> packet;
bool busy, badCard, badSize, failed;
unsigned int starts, stops, jobs;

void record(unsigned int n, uint32_t cx, uint32_t cy, uint32_t sizeConf, uint32_t angle)
{
	packet[0] = htole32(n);
	packet[4 * n] = htole32(cx);
	packet[4 * n + 1] = htole32(cy);
	packet[4 * n + 2] = htole32(sizeConf);
	packet[4 * n + 3] = htole32(angle);
}

} /* namespace */

extern "C" int __wrap_ioctl(int fd, unsigned long op, ...);

extern "C" int __wrap_ioctl(int fd, unsigned long op, ...)
{
	va_list args;
	va_start(args, op);
	void *arg = va_arg(args, void *);
	va_end(args);
	REQUIRE(fcntl(fd, F_GETFL) & O_NONBLOCK);
	switch (op) {
	case VIDIOC_QUERYCAP:
		if (!badCard)
			memcpy(static_cast<v4l2_capability *>(arg)->card, "qcom-fd", 8);
		break;
	case VIDIOC_S_FMT: {
		auto &f = *static_cast<v4l2_format *>(arg);
		if (f.type == V4L2_BUF_TYPE_VIDEO_OUTPUT) {
			REQUIRE(f.fmt.pix.pixelformat == V4L2_PIX_FMT_GREY);
			REQUIRE(f.fmt.pix.width == (pixels == 640 * 480 ? 640u : 854u) && f.fmt.pix.height == 480);
			f.fmt.pix.bytesperline = pixels / 480;
			f.fmt.pix.sizeimage = pixels;
		} else {
			REQUIRE(f.type == V4L2_BUF_TYPE_META_CAPTURE);
			REQUIRE(f.fmt.meta.dataformat == v4l2_fourcc('Q', 'F', 'D', '0'));
			f.fmt.meta.buffersize = sizeof(packet);
		}
		break;
	}
	case VIDIOC_REQBUFS:
		REQUIRE(static_cast<v4l2_requestbuffers *>(arg)->count == 1);
		break;
	case VIDIOC_QUERYBUF: {
		auto &b = *static_cast<v4l2_buffer *>(arg);
		bool image = b.type == V4L2_BUF_TYPE_VIDEO_OUTPUT;
		b.length = image ? pixels : sizeof(packet);
		b.m.offset = image ? 0 : offset;
		break;
	}
	case VIDIOC_STREAMON:
		starts++;
		break;
	case VIDIOC_STREAMOFF:
		stops++;
		break;
	case VIDIOC_QBUF: {
		auto &b = *static_cast<v4l2_buffer *>(arg);
		if (b.type == V4L2_BUF_TYPE_VIDEO_OUTPUT) {
			REQUIRE(b.bytesused == pixels);
			jobs++;
		} else {
			REQUIRE(b.bytesused == 0);
		}
		break;
	}
	case VIDIOC_DQBUF: {
		if (busy) {
			errno = EAGAIN;
			return -1;
		}
		auto &b = *static_cast<v4l2_buffer *>(arg);
		if (b.type == V4L2_BUF_TYPE_META_CAPTURE) {
			REQUIRE(pwrite(fd, packet.data(), sizeof(packet), offset) == sizeof(packet));
			b.bytesused = sizeof(packet) - badSize;
		} else if (failed) {
			b.flags |= V4L2_BUF_FLAG_ERROR;
		}
		break;
	}
	default:
		REQUIRE(false);
	}
	return 0;
}

int main()
{
	UniqueFD fd(memfd_create("camss-fd", MFD_CLOEXEC));
	REQUIRE(fd.isValid() && !ftruncate(fd.get(), offset + sizeof(packet)));
	std::string path = "/proc/self/fd/" + std::to_string(fd.get());
	const Size size(1280, 960);
	const Rectangle crop(4, 8, 2560, 1920);
	std::vector<uint8_t> y(stride * size.height, 0xee);
	for (unsigned int j = 0; j < size.height; j++)
		for (unsigned int i = 0; i < size.width; i++)
			y[j * stride + i] = (3 * i + j) & 255;

	auto start = [&](camss::FaceDetector &detector) {
		return detector.start(path.c_str(), size, stride, crop);
	};
	{
		camss::FaceDetector detector;
		REQUIRE(detector.start(path.c_str(), { 1280, 800 }, stride, crop) == -EINVAL);
		badCard = true;
		REQUIRE(start(detector) == -ENODEV);
		badCard = false;
	}
	{
		camss::FaceDetector detector;
		REQUIRE(!start(detector));
		REQUIRE(!detector.submit(5, y));
		REQUIRE(detector.faces(5).empty());
		std::vector<uint8_t> scaled(pixels);
		REQUIRE(pread(fd.get(), scaled.data(), pixels, 0) == pixels);
		for (unsigned int j = 0; j < 480; j++)
			for (unsigned int i = 0; i < 640; i++)
				REQUIRE(scaled[j * 640 + i] == y[(j * 2 + 1) * stride + 2 * i + 1]);

		/* integ4 FD-JOB face, 2026-12-13: centre (288,112), side 82, confidence 9. */
		record(1, 0x120, 0x70, 0x1252, 0x200);
		REQUIRE(!detector.submit(6, y));
		REQUIRE(detector.faces(4).empty());
		REQUIRE(detector.faces(6) == std::vector<Rectangle>{ Rectangle(992, 292, 328, 328) });
		busy = true;
		REQUIRE(!detector.submit(7, y) && jobs == 2);
		REQUIRE(detector.faces(8).size() == 1 && detector.faces(9).empty());
		busy = false;
		packet = {};
		REQUIRE(!detector.submit(9, y) && detector.faces(9).empty());
		record(1, 1, 1, 0x1252, 0);
		record(2, 220, 220, 82, 0);
		record(3, 639, 479, 0x1252, 0);
		REQUIRE(!detector.submit(10, y));
		const std::vector<Rectangle> clipped{ Rectangle(4, 8, 328, 328), Rectangle(2396, 1760, 168, 168) };
		REQUIRE(detector.faces(10) == clipped);
		for (unsigned int i = 1; i <= 35; i++)
			record(i, i + 80, 90, 0x1252, 0);
		REQUIRE(!detector.submit(11, y) && detector.faces(11).size() == 35);
	}
	REQUIRE(starts == 2 && stops == 2);
	for (int i = 0; i < 8; i++) {
		camss::FaceDetector detector;
		REQUIRE(!start(detector));
		packet = {};
		if (!i) {
			REQUIRE(detector.submit(0, {}) == -EINVAL);
			continue;
		}
		REQUIRE(!detector.submit(0, y));
		record(1, 288, 112, 0x1252, 0x200);
		if (i == 1) packet[0] = htole32(36);
		if (i == 2) packet[2] = 1;
		if (i == 3) packet[4] = htole32(640);
		if (i == 4) packet[6] = htole32(0x2000);
		if (i == 5) packet[7] = htole32(0x1000);
		badSize = i == 6;
		failed = i == 7;
		REQUIRE(detector.submit(1, y) == (i >= 6 ? -EIO : -EBADMSG));
	}
	/* WVGA has 854 visible columns but a 16-byte-aligned stride of 864. */
	{
		badSize = failed = false;
		pixels = 864 * 480;
		camss::FaceDetector detector;
		REQUIRE(!detector.start(path.c_str(), { 2016, 1136 }, 2048, { 0, 376, 4032, 2272 }));
		y.assign(2048 * 1136, 0x7b);
		REQUIRE(!detector.submit(20, y));
		std::vector<uint8_t> scaled(pixels);
		REQUIRE(pread(fd.get(), scaled.data(), pixels, 0) == pixels);
		REQUIRE(scaled[479 * 864 + 853] == 0x7b && scaled[479 * 864 + 854] == 0);
		packet = {};
		record(1, 427, 240, 0x1252, 0x200);
		REQUIRE(!detector.submit(21, y));
		REQUIRE(detector.faces(21) == std::vector<Rectangle>{ Rectangle(1822, 1318, 388, 388) });
	}
	REQUIRE(starts == stops);
	std::cout << "PASS qcom-fd MMAP replay, scaling, bounds, expiration, failures, teardown\n";
	return 0;
}
