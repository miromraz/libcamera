/* SPDX-License-Identifier: LGPL-2.1-or-later */
/* Titan 170 motion estimation, the qcom-lrme mem2mem node */

#include "camss_lrme.h"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <utility>

#include <linux/videodev2.h>

namespace libcamera {

namespace camss {

namespace {

/* include/uapi/linux/qcom-lrme.h of the kernel */
constexpr uint32_t kPictures = v4l2_fourcc('Q', 'L', 'P', 'D');
constexpr uint32_t kVectors = v4l2_fourcc('Q', 'L', 'M', 'V');
constexpr unsigned int kOut = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
constexpr unsigned int kCap = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
/* The largest picture takes 12 to 15 ms, those of the videos 5 at most. */
constexpr int kTimeoutMs = 30;

int call(int fd, unsigned long request, void *arg)
{
	int ret;
	do {
		ret = ioctl(fd, request, arg);
	} while (ret < 0 && errno == EINTR);
	return ret < 0 ? -errno : 0;
}

} /* namespace */

MotionSearch::~MotionSearch()
{
	for (Plane *plane : { &in_[0], &in_[1], &out_ }) {
		if (plane->data)
			munmap(plane->data, plane->length);
	}
}

int MotionSearch::allocate(unsigned int type, Plane *planes, unsigned int count, size_t bytes)
{
	v4l2_requestbuffers request = {};
	request.count = 1;
	request.type = type;
	request.memory = V4L2_MEMORY_MMAP;
	int ret = call(fd_.get(), VIDIOC_REQBUFS, &request);
	if (ret || !request.count)
		return ret ? ret : -ENOMEM;

	v4l2_plane info[2] = {};
	v4l2_buffer buffer = {};
	buffer.type = type;
	buffer.memory = V4L2_MEMORY_MMAP;
	buffer.length = count;
	buffer.m.planes = info;
	ret = call(fd_.get(), VIDIOC_QUERYBUF, &buffer);
	if (ret)
		return ret;
	for (unsigned int i = 0; i < count; i++) {
		if (info[i].length < bytes)
			return -EINVAL;
		void *data = mmap(nullptr, info[i].length, PROT_READ | PROT_WRITE, MAP_SHARED,
				  fd_.get(), info[i].m.mem_offset);
		if (data == MAP_FAILED)
			return -errno;
		planes[i] = { static_cast<uint8_t *>(data), info[i].length };
	}

	return call(fd_.get(), VIDIOC_STREAMON, &type);
}

int MotionSearch::start(const char *node, const Size &size, size_t pictureBytes, size_t vectorBytes)
{
	fd_ = UniqueFD(open(node, O_RDWR | O_NONBLOCK | O_CLOEXEC));
	if (!fd_.isValid())
		return -errno;

	for (unsigned int type : { kOut, kCap }) {
		const bool out = type == kOut;
		v4l2_format format = {};
		format.type = type;
		v4l2_pix_format_mplane &pix = format.fmt.pix_mp;
		pix.pixelformat = out ? kPictures : kVectors;
		pix.width = size.width;
		pix.height = size.height;
		int ret = call(fd_.get(), VIDIOC_S_FMT, &format);
		if (ret)
			return ret;
		/* An older driver only has one size. */
		if (pix.pixelformat != (out ? kPictures : kVectors) || pix.num_planes != 1u + out ||
		    pix.plane_fmt[0].sizeimage != (out ? pictureBytes : vectorBytes) ||
		    (out && (pix.width != size.width || pix.height != size.height)))
			return -EINVAL;
	}

	pictureBytes_ = pictureBytes;
	vectorBytes_ = vectorBytes;
	int ret = allocate(kOut, in_, 2, pictureBytes);
	return ret ? ret : allocate(kCap, &out_, 1, vectorBytes);
}

int MotionSearch::exchange(unsigned long request, unsigned int type, unsigned int count,
			   size_t bytes)
{
	v4l2_plane planes[2] = {};
	for (v4l2_plane &plane : planes)
		plane.bytesused = bytes;
	v4l2_buffer buffer = {};
	buffer.type = type;
	buffer.memory = V4L2_MEMORY_MMAP;
	buffer.field = V4L2_FIELD_NONE;
	buffer.length = count;
	buffer.m.planes = planes;
	int ret = call(fd_.get(), request, &buffer);
	if (ret)
		return ret;
	return request == VIDIOC_DQBUF && (buffer.flags & V4L2_BUF_FLAG_ERROR) ? -EIO : 0;
}

/* There is one buffer for the pictures, so the search before has to end first. */
void MotionSearch::submit(Span<const uint8_t> picture)
{
	if (busy_)
		finish();
	if (picture.size() != pictureBytes_)
		failed_ = true;
	if (failed_)
		return;

	const bool first = previous_.empty();
	if (!first)
		memcpy(in_[1].data, previous_.data(), pictureBytes_);
	previous_.assign(picture.begin(), picture.end());
	if (first) {
		done_.emplace_back();
		return;
	}
	memcpy(in_[0].data, previous_.data(), pictureBytes_);

	failed_ = exchange(VIDIOC_QBUF, kCap, 1, 0) || exchange(VIDIOC_QBUF, kOut, 2, pictureBytes_);
	busy_ = !failed_;
}

void MotionSearch::finish()
{
	busy_ = false;

	pollfd pfd = { fd_.get(), POLLIN, 0 };
	int ret;
	do {
		ret = poll(&pfd, 1, kTimeoutMs);
	} while (ret < 0 && errno == EINTR);
	if (ret <= 0 || exchange(VIDIOC_DQBUF, kCap, 1, 0) || exchange(VIDIOC_DQBUF, kOut, 2, 0))
		failed_ = true;
	else
		done_.emplace_back(out_.data, out_.data + vectorBytes_);
}

std::optional<std::vector<uint8_t>> MotionSearch::take()
{
	if (done_.empty() && busy_)
		finish();
	if (done_.empty())
		return std::nullopt;

	std::vector<uint8_t> vectors = std::move(done_.front());
	done_.pop_front();
	return vectors;
}

} /* namespace camss */

} /* namespace libcamera */
