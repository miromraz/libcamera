/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024, Red Hat Inc.
 *
 * Exposure and gain
 */

#include "agc.h"

#include <algorithm>
#include <cmath>
#include <stdint.h>

#include <libcamera/base/log.h>

#include "control_ids.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(IPASoftExposure)

namespace ipa::soft::algorithms {

/*
 * The number of bins to use for the optimal exposure calculations.
 */
static constexpr unsigned int kExposureBinsCount = 5;

/*
 * The exposure is optimal when the mean sample value of the histogram is
 * in the middle of the range.
 */
static constexpr float kExposureOptimal = kExposureBinsCount / 2.0;

/*
 * This implements the hysteresis for the exposure adjustment.
 * It is small enough to have the exposure close to the optimal, and is big
 * enough to prevent the exposure from wobbling around the optimal value.
 */
static constexpr float kExposureSatisfactory = 0.2;

/*
 * Exposure is a multiplicative quantity, so the AGC regulates ln(exposure).
 * A correction expressed as a fixed additive fraction of the error converges
 * geometrically, which is agonisingly slow far from the target: the earlier
 * "factor = 1.0 + 0.04 * error" form needed ~18-20 s to answer an 8x change,
 * because stats only arrive every SwStatsCpu::kStatPerNumFrames (4th) frame.
 *
 * The plant gain measured on the Pixel 4a IMX363 is dMSV/d(ln exposure) ~0.435
 * (exposure 62 -> 230, dln 1.31, moved MSV 1.096 -> 1.666, dMSV 0.570), so a
 * deadbeat step would be dln(exposure) = error / 0.435 ~= 2.3 * error.
 * kExpLoopGain backs that off to a loop gain of ~0.35 for stability margin
 * across scenes, and kExpMaxRatio bounds a single update so a dramatic scene
 * change cannot swing exposure by more than 2x per stats frame.
 *
 * Measured on that device: 3 corrections (~0.3 s) to settle an 8x error, in
 * both directions, with no overshoot past the kExposureSatisfactory band.
 */
static constexpr float kExpLoopGain = 0.8f;	/* loop gain ~0.35 */
static constexpr float kExpMaxRatio = 2.0f;	/* per-update bound */

Agc::Agc()
{
}

void Agc::updateExposure(IPAContext &context, IPAFrameContext &frameContext, double exposureMSV)
{
	const auto &agcCfg = context.configuration.agc;
	int32_t &exposure = frameContext.sensor.exposure;
	double &again = frameContext.sensor.gain;
	int32_t &vblank = frameContext.sensor.vblank;

	double error = kExposureOptimal - exposureMSV;

	if (std::abs(error) <= kExposureSatisfactory)
		return;

	/*
	 * Compute a multiplicative correction factor in log space. The sign of
	 * the error determines the direction: positive error means too dark
	 * (factor > 1, increase), negative means too bright (factor < 1,
	 * decrease). factor ranges over [1/kExpMaxRatio, kExpMaxRatio].
	 */
	float logStep = std::clamp(static_cast<float>(error) * kExpLoopGain,
				   -std::log(kExpMaxRatio), std::log(kExpMaxRatio));
	float factor = std::exp(logStep);

	/*
	 * The sensor's exposure ceiling grows one line for every extra VBLANK
	 * line (the kernel driver widens V4L2_CID_EXPOSURE's range from its
	 * V4L2_CID_VBLANK handler). exposureMax in the configuration is the
	 * ceiling at vblankMin, so the effective ceiling at the current frame
	 * duration is exposureMax + (vblank - vblankMin).
	 */
	auto exposureMaxFor = [&](int32_t vb) {
		return agcCfg.exposureMax + (vb - agcCfg.vblankMin);
	};

	if (factor > 1.0f) {
		/*
		 * Scene too dark. Priority of light-gathering levers:
		 *   1. exposure, up to the current frame-duration ceiling
		 *   2. frame duration (VBLANK), which widens that ceiling and
		 *      lets exposure keep growing - cleaner than gain
		 *   3. analogue gain, as the last resort (adds noise)
		 */
		if (exposure < exposureMaxFor(vblank)) {
			int32_t next = static_cast<int32_t>(exposure * factor);
			exposure = std::max(next, exposure + 1);
		} else if (agcCfg.vblankAvailable && vblank < agcCfg.vblankMax) {
			int32_t next = static_cast<int32_t>(vblank * factor);
			vblank = std::clamp(std::max(next, vblank + 1),
					    agcCfg.vblankMin, agcCfg.vblankMax);
			/* Let exposure take up the newly available headroom. */
			exposure = std::max(exposure + 1,
					    static_cast<int32_t>(exposure * factor));
		} else {
			double next = again * factor;
			if (next - again < agcCfg.againMinStep)
				again += agcCfg.againMinStep;
			else
				again = next;
		}
	} else {
		/*
		 * Scene too bright. Reverse order: drop gain, then exposure,
		 * and once exposure fits within the base ceiling again pull
		 * VBLANK back down to restore the frame rate.
		 */
		if (again > agcCfg.again10) {
			double next = again * factor;
			if (again - next < agcCfg.againMinStep)
				again -= agcCfg.againMinStep;
			else
				again = next;
		} else if (exposure > agcCfg.exposureMax || !agcCfg.vblankAvailable ||
			   vblank <= agcCfg.vblankMin) {
			int32_t next = static_cast<int32_t>(exposure * factor);
			exposure = std::min(next, exposure - 1);
		} else {
			int32_t next = static_cast<int32_t>(vblank * factor);
			vblank = std::clamp(std::min(next, vblank - 1),
					    agcCfg.vblankMin, agcCfg.vblankMax);
		}
	}

	exposure = std::clamp(exposure, agcCfg.exposureMin, exposureMaxFor(vblank));
	again = std::clamp(again, agcCfg.againMin, agcCfg.againMax);

	context.activeState.agc.exposure = exposure;
	context.activeState.agc.again = again;
	context.activeState.agc.vblank = vblank;

	LOG(IPASoftExposure, Debug)
		<< "exposureMSV " << exposureMSV
		<< " error " << error << " factor " << factor
		<< " exp " << exposure << " again " << again
		<< " vblank " << vblank;
}

void Agc::process(IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  const SwIspStats *stats,
		  ControlList &metadata)
{
	utils::Duration exposureTime =
		context.configuration.agc.lineDuration * frameContext.sensor.exposure;
	metadata.set(controls::ExposureTime, exposureTime.get<std::micro>());
	metadata.set(controls::AnalogueGain, frameContext.sensor.gain);

	if (!context.activeState.agc.valid) {
		/*
		 * Init active-state from sensor values in case updateExposure()
		 * does not run for the first frame.
		 */
		context.activeState.agc.exposure = frameContext.sensor.exposure;
		context.activeState.agc.again = frameContext.sensor.gain;
		context.activeState.agc.vblank = frameContext.sensor.vblank;
		context.activeState.agc.valid = true;
	}

	if (!stats->valid) {
		/*
		 * Use the new exposure and gain values calculated the last time
		 * there were valid stats.
		 */
		frameContext.sensor.exposure = context.activeState.agc.exposure;
		frameContext.sensor.gain = context.activeState.agc.again;
		frameContext.sensor.vblank = context.activeState.agc.vblank;
		return;
	}

	/*
	 * Calculate Mean Sample Value (MSV) according to formula from:
	 * https://www.araa.asn.au/acra/acra2007/papers/paper84final.pdf
	 */
	const auto &histogram = stats->yHistogram;
	const unsigned int blackLevelHistIdx =
		context.activeState.blc.level / (256 / SwIspStats::kYHistogramSize);
	const unsigned int histogramSize =
		SwIspStats::kYHistogramSize - blackLevelHistIdx;
	const unsigned int yHistValsPerBin = histogramSize / kExposureBinsCount;
	const unsigned int yHistValsPerBinMod =
		histogramSize / (histogramSize % kExposureBinsCount + 1);
	int exposureBins[kExposureBinsCount] = {};
	unsigned int denom = 0;
	unsigned int num = 0;

	if (yHistValsPerBin == 0) {
		LOG(IPASoftExposure, Debug)
			<< "Not adjusting exposure due to insufficient histogram data";
		return;
	}

	for (unsigned int i = 0; i < histogramSize; i++) {
		unsigned int idx = (i - (i / yHistValsPerBinMod)) / yHistValsPerBin;
		exposureBins[idx] += histogram[blackLevelHistIdx + i];
	}

	for (unsigned int i = 0; i < kExposureBinsCount; i++) {
		LOG(IPASoftExposure, Debug) << i << ": " << exposureBins[i];
		denom += exposureBins[i];
		num += exposureBins[i] * (i + 1);
	}

	float exposureMSV = (denom == 0 ? 0 : static_cast<float>(num) / denom);
	updateExposure(context, frameContext, exposureMSV);
}

REGISTER_IPA_ALGORITHM(Agc, "Agc")

} /* namespace ipa::soft::algorithms */

} /* namespace libcamera */
