/* SPDX-License-Identifier: LGPL-2.1-or-later */
/* Titan FD 5.0.1: one non-blocking GREY -> QFD0 job at a time. */

#pragma once

#include <cstdint>
#include <optional>
#include <vector>
#include <linux/videodev2.h>

#include <libcamera/base/span.h>
#include <libcamera/base/unique_fd.h>
#include <libcamera/geometry.h>

namespace libcamera::camss {

class FaceDetector
{
public:
	~FaceDetector();

	int start(const char *node, const Size &size, unsigned int stride, const Rectangle &crop);
	int submit(uint32_t frame, Span<const uint8_t> y);
	std::vector<Rectangle> faces(uint32_t frame) const;

private:
	struct Buffer {
		unsigned int type;
		uint8_t *data = nullptr;
		size_t length = 0;
		bool streaming = false;
	};

	int allocate(Buffer &buffer, unsigned int bytes);
	int queue(Buffer &buffer, unsigned int bytes);
	int dequeue(Buffer &buffer);
	bool decode();

	UniqueFD fd_;
	Buffer image_{ V4L2_BUF_TYPE_VIDEO_OUTPUT };
	Buffer meta_{ V4L2_BUF_TYPE_META_CAPTURE };
	Size size_;
	unsigned int width_ = 0, pitch_ = 0;
	std::vector<unsigned int> columns_;
	unsigned int stride_ = 0;
	Rectangle crop_;
	std::optional<uint32_t> pending_;
	uint32_t detected_ = 0;
	std::vector<Rectangle> faces_;
};

} /* namespace libcamera::camss */
