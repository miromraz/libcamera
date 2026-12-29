/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2025 Vasiliy Doylov <nekodevelopper@gmail.com>
 *
 * Auto focus
 */

#pragma once

#include <optional>
#include <utility>

#include "algorithm.h"
#include "libipa/pwl.h"

namespace libcamera {

namespace ipa::soft::algorithms {

class Af : public Algorithm
{
public:
	Af();
	~Af() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPAConfigInfo &configInfo) override;
	void queueRequest(typename Module::Context &context,
			  const uint32_t frame,
			  typename Module::FrameContext &frameContext,
			  const ControlList &controls)
		override;
	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     const SwIspStats *stats,
		     ControlList &metadata) override;

private:
	void updateFocus(IPAContext &context, IPAFrameContext &frameContext, double focus);
	void step(IPAContext &context, double &focus_pos, uint64_t sharp, bool &sweep, bool continuous);
	void monitor(IPAContext &context, uint64_t sharp);
	void restart(IPAContext &context);

	std::optional<std::pair<int32_t, int32_t>> lensRange_;
	Pwl lensMap_;
	Pwl inverseLensMap_;
	int32_t focusMin_ = 0;
	int32_t focusMax_ = 0;
};

} /* namespace ipa::soft::algorithms */

} /* namespace libcamera */
