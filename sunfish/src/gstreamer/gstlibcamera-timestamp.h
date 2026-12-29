/* SPDX-License-Identifier: LGPL-2.1-or-later */
/* Capture age to GStreamer running-time conversion, independent of GstClock. */
#pragma once

#include <algorithm>
#include <cstdint>
#include <limits>
#include <optional>

namespace libcamera::gst {

struct FrameTiming {
	uint64_t pts;
	uint64_t latency;
};

/*
 * SensorTimestamp uses CLOCK_BOOTTIME. A V4L2 capture timestamp uses
 * CLOCK_MONOTONIC and may refer to frame completion. Translate through the
 * frame's age in its own clock domain, without relabelling a completion time
 * as exposure start. Missing or invalid timestamps use receipt time.
 */
inline std::optional<FrameTiming> frameTiming(std::optional<int64_t> sensorBoot,
					    std::optional<uint64_t> captureMono,
					    uint64_t bootNow, uint64_t monoNow,
					    uint64_t gstNow, uint64_t gstBase)
{
	constexpr uint64_t none = std::numeric_limits<uint64_t>::max();
	if (gstNow == none || gstBase == none || gstNow < gstBase)
		return std::nullopt;

	uint64_t age = 0;
	if (sensorBoot && *sensorBoot > 0 &&
	    static_cast<uint64_t>(*sensorBoot) <= bootNow)
		age = bootNow - *sensorBoot;
	else if (captureMono && *captureMono && *captureMono <= monoNow)
		age = monoNow - *captureMono;

	uint64_t running = gstNow - gstBase;
	/* A queued frame may precede the pipeline base time. */
	return FrameTiming{ running - std::min(running, age), age };
}

} /* namespace libcamera::gst */
