/* SPDX-License-Identifier: LGPL-2.1-or-later */
/* Owned Software ISP / IPA wire snapshots. */
#pragma once

#include <algorithm>
#include <cmath>

#include <libcamera/ipa/soft_ipa_interface.h>

#include "libcamera/internal/software_isp/debayer_params.h"
#include "libcamera/internal/software_isp/swisp_stats.h"

namespace libcamera::ipa::soft {

inline SwStats statsToIPA(const SwIspStats &stats)
{
	SwStats out{};
	out.valid = stats.valid;
	out.sums = { stats.sum_[0], stats.sum_[1], stats.sum_[2] };
	out.histogram.assign(stats.yHistogram.begin(), stats.yHistogram.end());
	out.sharpness = stats.sharpness;
	return out;
}

inline bool statsFromIPA(const SwStats &in, SwIspStats &stats)
{
	/* The libcamera mojom generator represents arrays as owned vectors. */
	if (in.sums.size() != 3 || in.histogram.size() != SwIspStats::kYHistogramSize)
		return false;

	stats.valid = in.valid;
	for (unsigned int i = 0; i < 3; ++i)
		stats.sum_[i] = in.sums[i];
	std::copy(in.histogram.begin(), in.histogram.end(), stats.yHistogram.begin());
	stats.sharpness = in.sharpness;
	return true;
}

inline IspParams paramsToIPA(const DebayerParams &params)
{
	IspParams out{};
	const auto matrix = params.combinedMatrix.data();
	out.matrix.assign(matrix.begin(), matrix.end());
	for (unsigned int i = 0; i < 3; ++i) {
		out.blackLevel.push_back(params.blackLevel[i]);
		out.gains.push_back(params.gains[i]);
	}
	out.gamma = params.gamma;
	out.contrastExp = params.contrastExp;
	out.lscWidth = params.lscWidth;
	out.lscHeight = params.lscHeight;
	out.lscSeq = params.lscSeq;
	out.lscStrength = params.lscStrength;
	/* Send only active mesh nodes; unused storage need not be initialized. */
	const uint64_t nodes = uint64_t(params.lscWidth) * params.lscHeight;
	if (nodes <= DebayerParams::kLscMaxNodes) {
		out.lscGains.reserve(nodes * 3);
		for (unsigned int n = 0; n < nodes; ++n)
			for (unsigned int c = 0; c < 3; ++c)
				out.lscGains.push_back(params.lscGains[n][c]);
	}
	return out;
}

inline bool paramsFromIPA(const IspParams &in, DebayerParams &params)
{
	const uint64_t nodes = uint64_t(in.lscWidth) * in.lscHeight;
	if (in.matrix.size() != 9 || in.blackLevel.size() != 3 || in.gains.size() != 3 ||
	    (nodes && (in.lscWidth < 2 || in.lscHeight < 2)) ||
	    ((in.lscWidth == 0) != (in.lscHeight == 0)) ||
	    nodes > DebayerParams::kLscMaxNodes || in.lscGains.size() != nodes * 3)
		return false;

	auto finite = [](const auto &values) {
		return std::all_of(values.begin(), values.end(),
				   [](float value) { return std::isfinite(value); });
	};
	if (!finite(in.matrix) || !finite(in.blackLevel) || !finite(in.gains) ||
	    !finite(in.lscGains) || !std::isfinite(in.gamma) || in.gamma <= 0 ||
	    !std::isfinite(in.contrastExp) || in.contrastExp < 0 ||
	    !std::isfinite(in.lscStrength) || in.lscStrength < 0 || in.lscStrength > 1)
		return false;

	for (unsigned int row = 0; row < 3; ++row) {
		for (unsigned int col = 0; col < 3; ++col)
			params.combinedMatrix[row][col] = in.matrix[row * 3 + col];
		params.blackLevel[row] = in.blackLevel[row];
		params.gains[row] = in.gains[row];
	}
	params.gamma = in.gamma;
	params.contrastExp = in.contrastExp;
	params.lscWidth = in.lscWidth;
	params.lscHeight = in.lscHeight;
	params.lscSeq = in.lscSeq;
	params.lscStrength = in.lscStrength;
	for (unsigned int n = 0; n < nodes; ++n)
		for (unsigned int c = 0; c < 3; ++c)
			params.lscGains[n][c] = in.lscGains[n * 3 + c];
	return true;
}

} /* namespace libcamera::ipa::soft */
