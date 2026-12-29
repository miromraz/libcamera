/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "ipe_video.h"

#include <cmath>
#include <stdexcept>

namespace libcamera::camssipe {

namespace {

/* CCM, CST, CV, gamma, ASF, ANR, LTM, TF, 2D LUT, CS. */
constexpr uint32_t kStages = 0x3ff;
/* The LTM history is reset on the first requests (IPELTM13::Execute). */
constexpr unsigned int kLtmHistoryReset = 4;

} /* namespace */

Video::Video(const std::vector<uint8_t> &tuning)
{
	const uint8_t *p = tuning.data();
	tuning_ = Tree::parse(p, p + tuning.size());
	gamma_ = tuning_["ltm_gamma"].nums();
}

Controls Video::controls(const Frame &frame)
{
	const auto &[t0, g0, s0] = frame.exposures[0];
	const auto &[t1, g1, s1] = frame.exposures[1];
	const float gain = frame.exposures[2].gain;
	/* Not the gain ratio: in a bright scene LONG differs from SHORT by its time only. */
	const float drc = s0 ? static_cast<float>(static_cast<double>(s1) / s0) : 1.0f;

	count_++;
	if (count_ == 1 && frame.vectors)
		throw std::runtime_error("IPE: the first frame has no motion vectors");
	/* Identity warp without vectors. */
	const Motion::Result motion = motion_.step(frame.vectors, count_);
	const bool hasRef = count_ > 1 && frame.vectors;

	/*
	 * IQSetupTriggerData: stock recalculates only when a trigger moves or
	 * the reference appears. The kernel then clears the stripes'
	 * recalculate byte, as the controls repeat.
	 */
	const std::array<float, 6> triggers = {
		t0 ? static_cast<float>(t1) / static_cast<float>(t0) : 1.0f,
		std::abs(s0) >= 1e-9 ? static_cast<float>(static_cast<double>(s1) / s0) : 1.0f,
		gain, frame.lux, static_cast<float>(frame.cct), hasRef ? 1.0f : 0.0f,
	};
	const float previousLux = count_ <= kLtmHistoryReset ? frame.lux : lux_;
	lux_ = frame.lux;

	bool moved = !triggers_;
	for (size_t i = 0; !moved && i < triggers.size(); i++)
		moved = std::abs(static_cast<double>(triggers[i] - (*triggers_)[i])) >= 1e-9;
	if (moved) {
		/* The reference is no trigger of ANR, which keeps its frame number. */
		const bool onlyRef = triggers_ && std::equal(triggers.begin(), triggers.end() - 1,
							     triggers_->begin(), [](float a, float b) {
			return std::abs(static_cast<double>(a - b)) < 1e-9;
		});
		/* A throw leaves the triggers unset: recalculate next time. */
		triggers_.reset();
		Controls next = calculate(frame, drc, previousLux, motion.confidence, hasRef);
		if (onlyRef) {
			for (uint32_t id : { ANR_PARAMS, ANR_REGS, ANR_DC_PARAMS, ANR_DC_REGS })
				next[id] = held_[id];
		}
		held_ = std::move(next);
		triggers_ = triggers;
	}

	Controls out = held_;
	out[ICA2_LUT] = bytes(ica2Lut(motion.transform));
	return out;
}

Controls Video::calculate(const Frame &frame, float drc, float previousLux,
			  unsigned int confidence, bool hasRef)
{
	const double gain = frame.exposures[2].gain, lux = frame.lux;
	Controls c;

	colourControls(tuning_, gain, lux, frame.cct, drc, {}, c);
	c[GRA] = bytes(tuning_["gra"].nums<uint32_t>());
	anrControls(anr10(tuning_["anr10"], gain, lux, drc, frame.id), c);
	tfControls(tf10(tuning_["tf10"], gain, lux, drc, confidence, hasRef), 2, c);
	ltmControls(ltm_.calculate(tuning_["ltm13"], gamma_, lux, drc, previousLux), c);
	c[STAGES] = bytes(&kStages, 1);
	return c;
}

} /* namespace libcamera::camssipe */
