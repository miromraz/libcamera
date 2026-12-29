/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * The motion of the whole picture, for the temporal filter of the IPE
 */

#pragma once

#include <array>
#include <stddef.h>
#include <stdint.h>

#include <libcamera/base/span.h>

#include <libcamera/geometry.h>

namespace libcamera {

namespace camss {

class Motion
{
public:
	struct Result {
		/* 100 (stock's least) to 256 */
		unsigned int confidence;
		/* From a place in the frame to that in the previous one, row major */
		std::array<double, 9> transform;
	};

	/* Stock searches in the picture of a sixteenth of the width in its videos. */
	static constexpr unsigned int kDownscale = 16;

	Motion(const Size &picture = {});

	/* The size of the small picture, and the bytes of its vectors */
	const Size &size() const { return size_; }
	size_t vectorSize() const;

	Result step(Span<const uint8_t> vectors);

private:
	Size picture_;
	Size size_;
	bool forceIdentity_ = false;
};

/* The IPE control that fetches the previous frame through \a transform */
std::array<int32_t, 72> ipeReferenceLut(const std::array<double, 9> &transform, const Size &picture);

/* Weakens the temporal filter of the full size, 86 parameters and 94 registers */
void ipeTfConfidence(Span<int32_t> params, Span<int32_t> regs, unsigned int confidence);

} /* namespace camss */

} /* namespace libcamera */
