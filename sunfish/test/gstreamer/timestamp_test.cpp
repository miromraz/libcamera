/* SPDX-License-Identifier: GPL-2.0-or-later */
#include <iostream>
#include <cstdint>
#include <limits>
#include <optional>

#include "gstlibcamera-timestamp.h"

using libcamera::gst::frameTiming;

#define CHECK(condition) do { if (!(condition)) { \
	std::cerr << __LINE__ << ": " << #condition << std::endl; return 1; \
} } while (0)

int main()
{
	/* BOOTTIME includes suspended time; GStreamer need not use that epoch. */
	auto timing = frameTiming(990, 780, 1000, 800, 300, 100);
	CHECK(timing && timing->pts == 190 && timing->latency == 10);
	/* Missing SensorTimestamp uses monotonic capture completion time. */
	timing = frameTiming(std::nullopt, 780, 1000, 800, 300, 100);
	CHECK(timing && timing->pts == 180 && timing->latency == 20);
	/* Invalid future, negative and zero sensor times fall back safely. */
	for (int64_t invalid : { -1, 0, 1001 }) {
		timing = frameTiming(invalid, 790, 1000, 800, 300, 100);
		CHECK(timing && timing->pts == 190 && timing->latency == 10);
	}
	/* A frame preceding base time must not wrap to a huge unsigned PTS. */
	timing = frameTiming(std::nullopt, 500, 1000, 800, 300, 100);
	CHECK(timing && timing->pts == 0 && timing->latency == 300);
	/* Missing/invalid capture timestamps use the current running time. */
	for (uint64_t invalid : { 0u, 801u }) {
		timing = frameTiming(std::nullopt, invalid, 1000, 800, 300, 100);
		CHECK(timing && timing->pts == 200 && timing->latency == 0);
	}
	timing = frameTiming(std::nullopt, std::nullopt, 1000, 800, 300, 100);
	CHECK(timing && timing->pts == 200 && timing->latency == 0);
	constexpr uint64_t none = std::numeric_limits<uint64_t>::max();
	CHECK(!frameTiming(990, 780, 1000, 800, 99, 100));
	CHECK(!frameTiming(990, 780, 1000, 800, none, 100));
	CHECK(!frameTiming(990, 780, 1000, 800, 300, none));
	return 0;
}
