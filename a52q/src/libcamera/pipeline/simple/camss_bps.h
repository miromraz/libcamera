/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Per-shot control payloads (struct icp_bps_params, qcom-icp-bps.h) for the
 * Titan 170 BPS still path. Port of cameras/bps/still/still_capture.py, which
 * is its test oracle. The tuning text comes from convert_tuning.py, run on the
 * device: it is derived from private vendor data and is never shipped.
 */
#pragma once

#include <array>
#include <map>
#include <stdint.h>
#include <string>
#include <vector>

namespace camssbps {

constexpr size_t kParamsSize = 3988;
/* BLOCKS bit of the last 8 bytes, which older kernels do not take */
constexpr uint32_t kGicScaleBlock = 1U << 14;
/*
 * The same bit in MODULES_OFF: no noise filter in the green balance. Kernels
 * before review27 have it always on; there a strength of 0 comes next to it.
 */
constexpr uint32_t kGicNoiseOff = 1U << 14;
constexpr size_t kGicNoiseStrengthAt = 3562;
/* The block after them, only in a payload for the sensor's own size */
constexpr uint32_t kGicRadiusBlock = 1U << 15;
constexpr size_t kGicRadiusSize = 60;

struct Shot {
	double gain;		/* total sensor gain */
	double lux;
	double cct;
	double wb[3];		/* AWB R, G, B */
	double digitalGain = 1.0;
	double drcGain = 1.0;
	int hnrSmoothing = 2;	/* noise reduction HIGH_QUALITY, as in every stock photo */
	double expRatio = 1.0;	/* AEC exposure-gain ratio; 1 for one exposure */
	/* 4 x 221 Q10 lens shading gains made elsewhere, or empty for the tuning's */
	std::vector<uint16_t> lsc;
};

/* One trigger level: intervals over children, or a vector of values. */
struct Node {
	struct Edge;
	std::vector<Edge> edges;
	std::vector<double> values;
};

struct Node::Edge {
	double lo, hi;
	Node child;
};

class BpsParams
{
public:
	/* Load the tables before the corresponding QC block. Mode 0 and
	 * ordinary photos use separate tables, even for the same sensor. */
	bool loadTuning(const std::string &text);
	bool loadQcLsc(const std::vector<uint8_t> &block);

	/*
	 * kParamsSize bytes; the first word is the BLOCKS control. The lens
	 * shading is the shot's, else the tuning's, with the module's
	 * calibration if there is a QC LSC block. Empty on bad input.
	 *
	 * \a native: a smaller sensor's picture is not placed in the 4624x3468
	 * frame. kGicRadiusSize more bytes, and BLOCKS has only the modules
	 * stock runs for this sensor.
	 */
	std::vector<uint8_t> payload(const Shot &shot, bool native = false) const;
	/* The MODULES_OFF control to it */
	uint32_t modulesOff(const Shot &shot) const;

	/* The tables have what a native payload needs. */
	bool hasNative() const { return tables_.count("native"); }
	/* Version 3 is single-frame, sensor mode 0 only. Pass native=true. */
	bool matchesFullSize(unsigned int width, unsigned int height) const;

private:
	std::map<std::string, Node> tables_;
	std::vector<double> qcLsc_;
};

} /* namespace camssbps */
