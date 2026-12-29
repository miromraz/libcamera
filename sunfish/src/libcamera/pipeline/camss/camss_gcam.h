/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include <cmath>
#include <cstdint>
#include <deque>
#include <utility>

#include <libcamera/control_ids.h>
#include <libcamera/controls.h>

namespace libcamera::camss {

/*
 * PIX and RAW, and the picture of an IPE job too, can beat their statistics
 * through the isolated IPA. Statistics arrive in order, so wait until the IPA
 * has answered for this frame or a later one (a skipped frame is never
 * answered). Its latency is roughly constant in time: a period late at
 * 30 fps is several at 60 or 120 fps. Wait for up to kGcamMaxLate
 * further PIX frames while the IPA keeps answering. The newest frame is
 * always awaited, so a stalled or silent IPA does not hold the queue.
 * The caller bounds the wait in time: with every buffer held here, no
 * further PIX frame arrives.
 */
constexpr uint32_t kGcamMaxLate = 6;

inline bool awaitGcam(uint32_t sequence, uint32_t latestPix,
		      const std::deque<std::pair<uint32_t, ControlList>> &history,
		      const ControlList &metadata)
{
	using namespace controls;
	if (metadata.get(ExposureTimeMode) != ExposureTimeModeAuto ||
	    metadata.get(AnalogueGainMode) != AnalogueGainModeAuto)
		return false;
	if (!history.empty() && history.back().first >= sequence)
		return false;
	if (sequence == latestPix)
		return true;

	return latestPix > sequence && latestPix - sequence <= kGcamMaxLate &&
	       !history.empty() &&
	       sequence - history.back().first <= kGcamMaxLate + 1;
}

/*
 * Never reuse a previous scene's guidance. The request reports whole
 * microseconds, while the IPA uses line time.
 */
inline void reportGcam(uint32_t sequence,
		      const std::deque<std::pair<uint32_t, ControlList>> &history,
		      ControlList *metadata)
{
	using namespace controls;
	if (metadata->get(ExposureTimeMode) != ExposureTimeModeAuto ||
	    metadata->get(AnalogueGainMode) != AnalogueGainModeAuto)
		return;

	const int32_t us = metadata->get(ExposureTime).value_or(0);
	const float gain = metadata->get(AnalogueGain).value_or(0);
	if (us <= 0 || !std::isfinite(gain) || gain <= 0)
		return;

	for (auto it = history.rbegin(); it != history.rend(); ++it) {
		if (it->first != sequence)
			continue;

		const ControlList &stats = it->second;
		const float frameTet = stats.get(debug::GcamFrameTet).value_or(0);
		const float shortTet = stats.get(debug::GcamShortTet).value_or(0);
		const float longTet = stats.get(debug::GcamLongTet).value_or(0);
		const float drcGain = stats.get(debug::GcamDrcGain).value_or(0);
		const float captureTet = stats.get(debug::GcamCaptureTet).value_or(0);
		const float cappedTet = stats.get(debug::GcamCappedShortTet).value_or(0);
		if (!std::isfinite(frameTet) || !std::isfinite(shortTet) ||
		    !std::isfinite(longTet) || !std::isfinite(drcGain) ||
		    !std::isfinite(captureTet) || !std::isfinite(cappedTet) ||
		    frameTet <= 0 || shortTet <= 0 || longTet < shortTet || drcGain <= 0 ||
		    captureTet <= 0 || cappedTet <= 0)
			return;

		const double sourceUs = frameTet * 1000.0 / gain;
		const double rounding = 2e-7 * us;
		if (sourceUs < us - rounding || sourceUs > us + 1.0 + rounding)
			return;

		if (auto ev = stats.get(ExposureValue); ev && std::isfinite(*ev))
			metadata->set(ExposureValue, *ev);
		const auto fraction = stats.get(debug::GcamPureFraction);
		const auto clamped = stats.get(debug::GcamClampedLongTet);
		if (fraction && *fraction >= 0 && *fraction <= 1 &&
		    clamped && std::isfinite(*clamped) && *clamped > 0) {
			metadata->set(debug::GcamPureFraction, *fraction);
			metadata->set(debug::GcamClampedLongTet, *clamped);
			auto target = stats.get(debug::GcamTargetLong);
			if (target && std::isfinite(*target) && *target > 0)
				metadata->set(debug::GcamTargetLong, *target);
		}
		metadata->set(debug::GcamFrameTet, frameTet);
		metadata->set(debug::GcamShortTet, shortTet);
		metadata->set(debug::GcamLongTet, longTet);
		metadata->set(debug::GcamDrcGain, drcGain);
		metadata->set(debug::GcamCaptureTet, captureTet);
		metadata->set(debug::GcamCappedShortTet, cappedTet);
		if (auto time = stats.get(debug::GcamCaptureTime);
		    time && std::isfinite(*time) && *time > 0)
			metadata->set(debug::GcamCaptureTime, *time);
		if (auto brightness = stats.get(debug::GcamSceneBrightness);
		    brightness && std::isfinite(*brightness))
			metadata->set(debug::GcamSceneBrightness, *brightness);
		return;
	}
}

} /* namespace libcamera::camss */
