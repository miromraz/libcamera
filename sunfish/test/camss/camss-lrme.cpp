/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * The motion for the temporal filter: stock's calculation on made vectors, and
 * the qcom-lrme node with the V4L2 ioctls substituted.
 */

#include <cerrno>
#include <cstdarg>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <vector>

#include <linux/videodev2.h>

#include "camss_lrme.h"
#include "camss_motion.h"

using namespace libcamera;
using namespace libcamera::camss;

namespace {

#define REQUIRE(x) do { if (!(x)) { std::cerr << "Failed line " << __LINE__ << ": " #x "\n"; std::exit(1); } } while (0)

constexpr unsigned int kOut = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
constexpr unsigned int kCap = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
constexpr size_t kPicture = 768 * 44, kVectors = 13 * 11 * 6, kStep = 1 << 16;

bool oneSize, failed;
unsigned int jobs, streaming;

/* What a scene of 2400x1352 gives: at rest, a turn with blocks that disagree, chaos */
enum Scene { Still, Turn, Crowd, Chaos };

std::vector<uint8_t> vectors(Scene scene)
{
	std::vector<uint8_t> out;
	for (int n = 0; n < 13 * 11; n++) {
		int v[3] = { 0, 0, 40 };
		if (scene == Chaos || (scene == Turn && n % 6 == 0) || (scene == Crowd && n % 3)) {
			v[0] = n * 37 % 161 - 80;
			v[1] = n * 53 % 113 - 56;
		} else if (scene != Still) {
			/* floor(), as the reference */
			v[0] = 24 + ((n / 13 - 5) >> 1);
			v[1] = -9 - ((n % 13 - 6) >> 1);
		}
		for (int value : v) {
			out.push_back(value & 0xff);
			out.push_back(value >> 8 & 0xff);
		}
	}
	return out;
}

/* Expected values: camss_ransac.execute() and camss_ica.perspective_lut() of linux-a52q */
void testMotion()
{
	const Size picture(2400, 1352);
	const std::array<int32_t, 8> identity{ 81920, 0, 0, 0, 81920 };
	const struct {
		std::vector<uint8_t> vectors;
		unsigned int confidence;
		std::array<int32_t, 8> lut;
	} frames[] = {
		{ {}, 100, identity },
		{ vectors(Still), 256, identity },
		{ vectors(Turn), 256, { 81920, 3688667, 479427, 3784559, 81920, 438634 } },
		{ vectors(Crowd), 256, { 81922, 3690883, 479373, 3782595, 81922, 438203 } },
		{ vectors(Chaos), 100, identity },
		{ vectors(Still), 256, identity },
	};

	Motion motion(picture);
	REQUIRE(motion.size() == Size(150, 86) && motion.vectorSize() == kVectors);
	REQUIRE(Motion({ 2016, 1136 }).size() == Size(126, 72));
	REQUIRE(Motion({ 4032, 2272 }).size() == Size(252, 142));
	for (const auto &frame : frames) {
		const Motion::Result result = motion.step(frame.vectors);
		const auto lut = ipeReferenceLut(result.transform, picture);
		REQUIRE(result.confidence == frame.confidence);
		REQUIRE(std::equal(frame.lut.begin(), frame.lut.end(), lut.begin()));
	}
	/* The turn: 23.7 pixels to the right in the previous frame, 8.6 up */
	const Motion::Result turn = motion.step(frames[2].vectors);
	REQUIRE(std::abs(turn.transform[2] - 23.66) < 0.01 && std::abs(turn.transform[5] + 8.65) < 0.01);
}

void testFilter()
{
	std::vector<int32_t> params(86), regs(94, 0x55555555);
	for (unsigned int i = 44; i < 80; i++)
		params[i] = (i - 44) % 9 * 10 + (i - 44) / 9;
	const int32_t a2[] = { 10, 20, 50, 60, 64, 128 };
	std::copy(std::begin(a2), std::end(a2), params.begin() + 80);

	std::vector<int32_t> same = params, sameRegs = regs;
	ipeTfConfidence(same, sameRegs, 256);
	REQUIRE(same == params && sameRegs[84] == 0x03020100 && sameRegs[92] == 0x53525150);
	REQUIRE(sameRegs[82] == 0x3c14320a && sameRegs[83] == 0x55558040 && sameRegs[81] == 0x55555555);

	ipeTfConfidence(params, regs, 100);
	REQUIRE(params[43] == 0 && params[44] == 0 && params[52] == 31 && params[53] == 1 && params[61] == 32);
	const std::vector<int32_t> weak{ 34, 44, 50, 60, 25, 50 };
	REQUIRE(std::equal(weak.begin(), weak.end(), params.begin() + 80));
	REQUIRE(regs[82] == 0x3c2c3222 && regs[83] == 0x55553219 && regs[92] == 0x2221201f);
}

} /* namespace */

extern "C" int __wrap_ioctl(int fd, unsigned long op, ...);

/* The node gives the first bytes of the two pictures as its first vectors. */
extern "C" int __wrap_ioctl(int fd, unsigned long op, ...)
{
	va_list args;
	va_start(args, op);
	void *arg = va_arg(args, void *);
	va_end(args);

	switch (op) {
	case VIDIOC_S_FMT: {
		auto &f = *static_cast<v4l2_format *>(arg);
		auto &pix = f.fmt.pix_mp;
		if (oneSize && f.type == kOut) {
			pix.width = 360;
			pix.height = 270;
		}
		pix.num_planes = f.type == kOut ? 2 : 1;
		for (unsigned int i = 0; i < pix.num_planes; i++)
			pix.plane_fmt[i].sizeimage = f.type == kOut ? kPicture : kVectors;
		return 0;
	}
	case VIDIOC_REQBUFS:
		REQUIRE(static_cast<v4l2_requestbuffers *>(arg)->memory == V4L2_MEMORY_MMAP);
		return 0;
	case VIDIOC_QUERYBUF: {
		auto &b = *static_cast<v4l2_buffer *>(arg);
		REQUIRE(b.length == (b.type == kOut ? 2 : 1));
		for (unsigned int i = 0; i < b.length; i++) {
			b.m.planes[i].length = b.type == kOut ? kPicture : kVectors;
			b.m.planes[i].m.mem_offset = (b.type == kOut ? i : 2) * kStep;
		}
		return 0;
	}
	case VIDIOC_STREAMON:
		streaming++;
		return 0;
	case VIDIOC_QBUF: {
		auto &b = *static_cast<v4l2_buffer *>(arg);
		jobs += b.type == kOut;
		REQUIRE(b.m.planes[0].bytesused == (b.type == kOut ? kPicture : 0));
		return 0;
	}
	case VIDIOC_DQBUF: {
		auto &b = *static_cast<v4l2_buffer *>(arg);
		if (b.type == kCap) {
			uint8_t bytes[2];
			for (unsigned int i = 0; i < 2; i++)
				REQUIRE(pread(fd, &bytes[i], 1, i * kStep) == 1);
			REQUIRE(pwrite(fd, bytes, 2, 2 * kStep) == 2);
			if (failed)
				b.flags |= V4L2_BUF_FLAG_ERROR;
		}
		return 0;
	}
	}
	REQUIRE(false);
	return -1;
}

int main()
{
	testMotion();
	testFilter();

	UniqueFD fd(memfd_create("camss-lrme", MFD_CLOEXEC));
	REQUIRE(fd.isValid() && !ftruncate(fd.get(), 3 * kStep));
	const std::string path = "/proc/self/fd/" + std::to_string(fd.get());
	const Size size(150, 86);

	/* The driver before it took a size */
	oneSize = true;
	REQUIRE(MotionSearch().start(path.c_str(), size, kPicture, kVectors) == -EINVAL);
	oneSize = false;
	REQUIRE(MotionSearch().start(path.c_str(), size, kPicture + 1, kVectors) == -EINVAL);

	MotionSearch search;
	REQUIRE(!search.start(path.c_str(), size, kPicture, kVectors) && streaming == 2);
	auto picture = [](uint8_t value) { return std::vector<uint8_t>(kPicture, value); };

	/* The first picture has none before it. */
	REQUIRE(!search.take());
	search.submit(picture(1));
	REQUIRE(!jobs);
	auto result = search.take();
	REQUIRE(result && result->empty());
	search.submit(picture(2));
	REQUIRE(jobs == 1);
	result = search.take();
	REQUIRE(result && result->size() == kVectors && (*result)[0] == 2 && (*result)[1] == 1);

	/* Pictures that come before the last one is taken keep their order. */
	for (uint8_t i = 3; i < 6; i++)
		search.submit(picture(i));
	for (uint8_t i = 3; i < 6; i++) {
		result = search.take();
		REQUIRE(result && (*result)[0] == i && (*result)[1] == i - 1);
	}
	REQUIRE(jobs == 4 && !search.take());

	/* What was found before a failure still counts, then it is over. */
	search.submit(picture(6));
	search.submit({});
	REQUIRE(search.take() && !search.take());
	search.submit(picture(7));
	REQUIRE(jobs == 5 && !search.take());

	MotionSearch second;
	REQUIRE(!second.start(path.c_str(), size, kPicture, kVectors));
	second.submit(picture(1));
	failed = true;
	second.submit(picture(2));
	REQUIRE(second.take() && !second.take());

	return 0;
}
