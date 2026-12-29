/* SPDX-License-Identifier: LGPL-2.1-or-later */

#include "camss_fd.h"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <endian.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/mman.h>

namespace libcamera::camss {

namespace {

/* qcom_fd.c: VGA or WVGA, 16-byte aligned, then count + padding + 35 records. */
constexpr unsigned int height = 480;
constexpr unsigned int maxFaces = 35, metaBytes = 16 * (1 + maxFaces);
constexpr unsigned int qfd0 = v4l2_fourcc('Q', 'F', 'D', '0');
constexpr unsigned int maxAge = 3;

int call(int fd, unsigned long request, void *arg)
{
	int ret;
	do {
		ret = ioctl(fd, request, arg);
	} while (ret < 0 && errno == EINTR);
	return ret < 0 ? -errno : 0;
}

} /* namespace */

FaceDetector::~FaceDetector()
{
	for (Buffer *buffer : { &image_, &meta_ }) {
		if (buffer->streaming)
			call(fd_.get(), VIDIOC_STREAMOFF, &buffer->type);
		if (buffer->data)
			munmap(buffer->data, buffer->length);
	}
}

int FaceDetector::allocate(Buffer &buffer, unsigned int bytes)
{
	v4l2_requestbuffers request{};
	request.count = 1;
	request.memory = V4L2_MEMORY_MMAP;
	request.type = buffer.type;
	int ret = call(fd_.get(), VIDIOC_REQBUFS, &request);
	if (ret || !request.count)
		return ret ? ret : -ENOMEM;
	v4l2_buffer b{};
	b.type = buffer.type;
	b.memory = V4L2_MEMORY_MMAP;
	ret = call(fd_.get(), VIDIOC_QUERYBUF, &b);
	if (ret || b.length < bytes)
		return ret ? ret : -EINVAL;
	void *p = mmap(nullptr, b.length, PROT_READ | PROT_WRITE,
		       MAP_SHARED, fd_.get(), b.m.offset);
	if (p == MAP_FAILED)
		return -errno;
	buffer.data = static_cast<uint8_t *>(p);
	buffer.length = b.length;
	ret = call(fd_.get(), VIDIOC_STREAMON, &buffer.type);
	buffer.streaming = !ret;
	return ret;
}

int FaceDetector::start(const char *node, const Size &size, unsigned int stride,
			const Rectangle &crop)
{
	if (fd_.isValid())
		return -EBUSY;

	/* Allow sensor alignment at the edges (3280x2464 and 2016x1136). */
	auto fits = [&](unsigned int w) {
		uint64_t scaled = static_cast<uint64_t>(size.width) * height;
		uint64_t expected = static_cast<uint64_t>(size.height) * w;
		return scaled * 100 >= expected * 99 && scaled * 100 <= expected * 101;
	};
	width_ = fits(640) ? 640 : fits(854) ? 854 : 0;
	if (!width_ || size.width < width_ || size.height < height ||
	    stride < size.width || !crop.width || !crop.height)
		return -EINVAL;
	pitch_ = (width_ + 15) & ~15u;
	/* Centre samples, with no division on the per-frame inner loop. */
	columns_.resize(width_);
	for (unsigned int i = 0; i < width_; i++)
		columns_[i] = (2 * i + 1ULL) * size.width / (2 * width_);
	size_ = size;
	stride_ = stride;
	crop_ = crop;
	fd_.reset(open(node, O_RDWR | O_NONBLOCK | O_CLOEXEC));
	if (!fd_.isValid())
		return -errno;

	v4l2_capability cap{};
	int ret = call(fd_.get(), VIDIOC_QUERYCAP, &cap);
	if (ret || strncmp(reinterpret_cast<char *>(cap.card), "qcom-fd", sizeof(cap.card)))
		return ret ? ret : -ENODEV;

	v4l2_format output{};
	output.type = image_.type;
	auto &pix = output.fmt.pix;
	pix.width = width_;
	pix.height = height;
	pix.pixelformat = V4L2_PIX_FMT_GREY;
	pix.field = V4L2_FIELD_NONE;
	ret = call(fd_.get(), VIDIOC_S_FMT, &output);
	if (ret || pix.width != width_ || pix.height != height ||
	    pix.pixelformat != V4L2_PIX_FMT_GREY || pix.bytesperline != pitch_ ||
	    pix.sizeimage != pitch_ * height)
		return ret ? ret : -EINVAL;

	v4l2_format capture{};
	capture.type = meta_.type;
	capture.fmt.meta.dataformat = qfd0;
	ret = call(fd_.get(), VIDIOC_S_FMT, &capture);
	if (ret || capture.fmt.meta.dataformat != qfd0 || capture.fmt.meta.buffersize != metaBytes)
		return ret ? ret : -EINVAL;
	ret = allocate(image_, pitch_ * height);
	return ret ? ret : allocate(meta_, metaBytes);
}

int FaceDetector::queue(Buffer &buffer, unsigned int bytes)
{
	v4l2_buffer b{};
	b.type = buffer.type;
	b.memory = V4L2_MEMORY_MMAP;
	b.field = V4L2_FIELD_NONE;
	b.bytesused = bytes;
	return call(fd_.get(), VIDIOC_QBUF, &b);
}

int FaceDetector::dequeue(Buffer &buffer)
{
	v4l2_buffer b{};
	b.type = buffer.type;
	b.memory = V4L2_MEMORY_MMAP;
	int ret = call(fd_.get(), VIDIOC_DQBUF, &b);
	if (ret)
		return ret;
	if (b.index || (b.flags & V4L2_BUF_FLAG_ERROR) ||
	    (b.type == meta_.type && b.bytesused != metaBytes))
		return -EIO;
	return 0;
}

/* QFD0 is private to the sunfish driver, not a generic camera metadata ABI. */
bool FaceDetector::decode()
{
	auto words = reinterpret_cast<const uint32_t *>(meta_.data);
	unsigned int count = le32toh(words[0]);
	if (count > maxFaces || words[1] || words[2] || words[3])
		return false;

	/* Scale rounded edges separately. Apply the analogue crop origin once. */
	auto x = [&](uint64_t p) { return (p * crop_.width + width_ / 2) / width_; };
	auto y = [&](uint64_t p) { return (p * crop_.height + height / 2) / height; };
	for (unsigned int i = 0; i < count; i++) {
		words += 4;
		unsigned int cx = le32toh(words[0]), cy = le32toh(words[1]);
		unsigned int packed = le32toh(words[2]);
		if (cx >= width_ || cy >= height || packed >> 13 || le32toh(words[3]) >> 12)
			return false;
		unsigned int side = packed & 0x1ff;
		/* Keep hardware order. No invented confidence-to-weight curve. */
		if (!side || !(packed >> 9))
			continue;
		unsigned int left = cx - std::min(cx, side / 2);
		unsigned int top = cy - std::min(cy, side / 2);
		unsigned int right = std::min(left + side, width_);
		unsigned int bottom = std::min(top + side, height);
		faces_.emplace_back(crop_.x + static_cast<int>(x(left)),
				    crop_.y + static_cast<int>(y(top)),
				    x(right) - x(left), y(bottom) - y(top));
	}
	return true;
}

int FaceDetector::submit(uint32_t frame, Span<const uint8_t> y)
{
	if (!image_.streaming || !meta_.streaming)
		return -EINVAL;
	if (pending_) {
		int ret = dequeue(meta_);
		if (ret == -EAGAIN)
			return 0;
		if (ret)
			return ret;
		/* qcom_fd_finish_job() completes the source before the result. */
		ret = dequeue(image_);
		if (ret)
			return ret;
		faces_.clear();
		if (!decode()) {
			faces_.clear();
			return -EBADMSG;
		}
		detected_ = *pending_;
		pending_.reset();
	}

	/* A private copy lets PIX return immediately, even when FD is busy. */
	if (y.size() < static_cast<size_t>(stride_) * size_.height)
		return -EINVAL;
	for (unsigned int j = 0; j < height; j++) {
		const uint8_t *row = y.data() + ((2 * j + 1ULL) * size_.height / (2 * height)) * stride_;
		for (unsigned int i = 0; i < width_; i++)
			image_.data[j * pitch_ + i] = row[columns_[i]];
	}

	int ret = queue(image_, pitch_ * height);
	if (!ret)
		ret = queue(meta_, 0);
	if (!ret)
		pending_ = frame;
	return ret;
}

std::vector<Rectangle> FaceDetector::faces(uint32_t frame) const
{
	/* Unsigned subtraction also rejects statistics older than the image. */
	if (frame - detected_ > maxAge)
		return {};
	return faces_;
}

} /* namespace libcamera::camss */
