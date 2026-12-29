/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Lens shading correction for the software ISP
 */

#pragma once

#include <vector>

#include "algorithm.h"

namespace libcamera {

namespace ipa::soft::algorithms {

class Lsc : public Algorithm
{
public:
	Lsc() = default;
	~Lsc() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context,
		      const IPAConfigInfo &configInfo) override;
	void prepare(IPAContext &context,
		     const uint32_t frame,
		     IPAFrameContext &frameContext,
		     DebayerParams *params) override;

private:
	unsigned int width_ = 0;
	unsigned int height_ = 0;
	std::vector<RGB<float>> gains_;
	/* gains_ resampled over the analogue crop of the configured mode */
	std::vector<RGB<float>> mesh_;
	/* Analogue gain range over which the correction fades out. */
	double fadeStart_ = 0.0;
	double fadeEnd_ = 0.0;
	unsigned int seq_ = 0;
	bool uploaded_ = false;
};

} /* namespace ipa::soft::algorithms */

} /* namespace libcamera */
