/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Per-frame controls of the qcom-icp-ipe-video node (stock's 1440x1080 preview
 * program) from tuning, the 3A values and the LRME motion vectors of the
 * frame. Port of linux-a52q cameras/ipe/n10b-video.py, byte for byte.
 */

#pragma once

#include <optional>

#include "ipe_controls.h"

namespace libcamera::camssipe {

class Video
{
public:
	static constexpr size_t kVectorBytes = 6120;

	struct Exposure {
		uint64_t time; /* ns */
		float gain;
		float sensitivity;
	};

	struct Frame {
		uint32_t id; /* request number, seeds the ANR dither */
		float lux; /* stock lux index */
		unsigned int cct; /* K */
		std::array<Exposure, 3> exposures; /* AEC short, long, safe */
		/*
		 * kVectorBytes of LRME output. nullptr on the first frame, and on
		 * a frame that must not use the temporal reference: its program
		 * is that of a first frame, to be run after a TF reset.
		 */
		const uint8_t *vectors;
	};

	using Controls = camssipe::Controls;

	/* \a tuning: the file n10b-video.py --export writes. Throws. */
	explicit Video(const std::vector<uint8_t> &tuning);
	/* Frames of one stream, in order. Throws on input stock rejects. */
	Controls controls(const Frame &frame);

private:
	Controls calculate(const Frame &frame, float drc, float previousLux,
			   unsigned int confidence, bool hasRef);

	Tree tuning_;
	std::vector<double> gamma_;
	unsigned int count_ = 0;
	std::optional<std::array<float, 6>> triggers_;
	Controls held_;
	float lux_ = 0;
	Motion motion_;
	Ltm13 ltm_;
};

} /* namespace libcamera::camssipe */
