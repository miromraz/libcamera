/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * The control payloads (linux/qcom-icp-ipe.h) of the generated modules, shared
 * by the viewfinder's and the photo's programs. Port of controls() of
 * linux-a52q cameras/ipe/ipe_params.py.
 */

#pragma once

#include <map>
#include <stdint.h>
#include <vector>

#include "ipe_modules.h"

namespace libcamera::camssipe {

inline constexpr uint32_t kCid = 0x00980900 + 0x1300;
enum : uint32_t {
	STAGES = kCid, CCM, CST, CV, GAMMA, ASF_PARAMS, ASF_REGS, ASF_LUT, ANR_PARAMS,
	ANR_REGS, LTM_PARAMS, LTM_LUTS, TF_PARAMS, TF_REGS, TF_REFINEMENT,
	INPUT_ICA = kCid + 17, TDL, CS, GRA, ANR_DC_PARAMS, ANR_DC_REGS, TF_DC_PARAMS,
	TF_DC_REGS, ICA2_LUT,
};

/* Control id to payload. */
using Controls = std::map<uint32_t, std::vector<uint8_t>>;

template<typename T>
std::vector<uint8_t> bytes(const T *data, size_t n)
{
	const uint8_t *p = reinterpret_cast<const uint8_t *>(data);
	return std::vector<uint8_t>(p, p + n * sizeof(T));
}

template<typename C>
std::vector<uint8_t> bytes(const C &c)
{
	return bytes(c.data(), c.size());
}

/* CST, CV, CCM, gamma, chroma suppression, 2D LUT and sharpening of \a tuning. */
void colourControls(const Tree &tuning, double gain, double lux, double cct, double drc,
		    const Picture &picture, Controls &c);
void anrControls(const Anr10 &anr, Controls &c);
/* \a dcPasses: how many of the smaller levels the program filters (0 or 2). */
void tfControls(const Tf10 &tf, unsigned int dcPasses, Controls &c);
void ltmControls(const Ltm13::Result &ltm, Controls &c);

} /* namespace libcamera::camssipe */
