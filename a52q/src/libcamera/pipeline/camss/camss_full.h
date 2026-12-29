/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdint.h>

namespace libcamera::camss {

struct FullTiming {
	int32_t exposure;
	int32_t frame;
};

/* Round in the destination timebase. Never shorten the exposure to fit a
 * frame before trying the sensor's programmable blanking range. */
inline std::optional<FullTiming> fullTiming(int32_t exposure, int32_t frame,
					    double sourceNs, double targetNs,
					    int32_t minFrame, int32_t maxFrame,
					    int32_t minExposure, int32_t margin)
{
	if (!(sourceNs > 0) || !(targetNs > 0) || !std::isfinite(sourceNs) ||
	    !std::isfinite(targetNs) || exposure <= 0 || frame < exposure ||
	    minFrame <= 0 || maxFrame < minFrame || margin <= 0 ||
	    minExposure <= 0 || minExposure > maxFrame - margin)
		return std::nullopt;

	const double scale = sourceNs / targetNs;
	const double lines = std::round(exposure * scale);
	if (lines < minExposure || lines > maxFrame - margin)
		return std::nullopt;
	const int32_t converted = static_cast<int32_t>(lines);
	const int32_t duration = static_cast<int32_t>(std::clamp(std::round(frame * scale),
								 double(minFrame), double(maxFrame)));
	return FullTiming{ converted, std::max(duration, converted + margin) };
}

} /* namespace libcamera::camss */
