/* SPDX-License-Identifier: LGPL-2.1-or-later */
/* Titan 170 motion estimation, the qcom-lrme mem2mem node */

#pragma once

#include <deque>
#include <optional>
#include <stddef.h>
#include <stdint.h>
#include <vector>

#include <libcamera/base/span.h>
#include <libcamera/base/unique_fd.h>

#include <libcamera/geometry.h>

namespace libcamera {

namespace camss {

class MotionSearch
{
public:
	~MotionSearch();

	/* \a size of the picture, the bytes of it and those of its vectors */
	int start(const char *node, const Size &size, size_t pictureBytes, size_t vectorBytes);

	/* Start the search from \a picture to the one of the last call. */
	void submit(Span<const uint8_t> picture);

	/*
	 * The vectors of the oldest picture not taken yet, none for the first one.
	 * Waits for a running search. A null result ends the searches.
	 */
	std::optional<std::vector<uint8_t>> take();

private:
	/* Two of these are the planes of the only input buffer. */
	struct Plane {
		uint8_t *data = nullptr;
		size_t length = 0;
	};

	int allocate(unsigned int type, Plane *planes, unsigned int count, size_t bytes);
	int exchange(unsigned long request, unsigned int type, unsigned int count, size_t bytes);
	void finish();

	UniqueFD fd_;
	Plane in_[2], out_;
	size_t pictureBytes_ = 0, vectorBytes_ = 0;
	std::vector<uint8_t> previous_;
	std::deque<std::vector<uint8_t>> done_;
	bool busy_ = false, failed_ = false;
};

} /* namespace camss */

} /* namespace libcamera */
