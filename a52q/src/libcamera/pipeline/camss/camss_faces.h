/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Client of stock's face detector (cameras/face/README.md), which runs in a
 * process of its own, a52q-3a-face@.service. submit() sends a small grey copy
 * of a frame, receive() returns the faces once fd() is readable, and the frames
 * that come while busy() go without. Nothing here waits for the detector, and
 * any error ends the connection.
 */
#pragma once

#include <array>
#include <optional>
#include <stddef.h>
#include <stdint.h>
#include <string>
#include <vector>

#include <libcamera/base/span.h>
#include <libcamera/base/unique_fd.h>

#include <libcamera/geometry.h>

namespace libcamera {

namespace camss {

struct Faces {
	/* The frame, and the time the detector took for it */
	uint32_t frame = 0;
	uint32_t microseconds = 0;
	/* camera.qcom.so's OEMFDResults, which stock's 3A libraries take */
	std::vector<uint8_t> stock = std::vector<uint8_t>(496);
	/* Stock's Android metadata, in pixels of the sensor mode */
	std::vector<Rectangle> rectangles;
	std::vector<uint8_t> scores;
};

class FaceDetector
{
public:
	bool connect(const std::string &path);
	bool connected() const { return fd_.isValid(); }
	int fd() const { return fd_.get(); }
	bool busy() const { return busy_; }

	/* \a luma shows \a area of the \a sensor mode in \a size pixels. */
	bool submit(uint32_t frame, Span<const uint8_t> luma, const Size &size,
		    unsigned int stride, const Size &sensor, const Rectangle &area);
	/* The faces, once they have arrived whole */
	std::optional<Faces> receive();
	void close();

private:
	static constexpr size_t kReplySize = 688;

	UniqueFD fd_;
	bool busy_ = false;
	uint32_t frame_ = 0;
	std::array<uint8_t, kReplySize> reply_;
	size_t received_ = 0;
};

/* The picture stock detects in for one of \a size: 320x240, 16:9 320x180 */
Size faceSize(const Size &size);
/* The part of the sensor mode in a PIX picture of \a size (vfe_pix_scaled()) */
Rectangle faceArea(const Size &size, const Size &sensor);
/* Average \a in down to \a outSize, false if it is not that large. */
bool shrinkLuma(Span<const uint8_t> in, const Size &size, unsigned int stride,
		uint8_t *out, const Size &outSize);

} /* namespace camss */

} /* namespace libcamera */
