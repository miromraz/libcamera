/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * The colour modules of the IPE post-LTM program, as their control payloads.
 * Ports of camss_ccm.py, camss_gamma.py, camss_cs20.py and camss_tdl.py; the
 * region pair and blend are shared by all four.
 */

#pragma once

#include <stdint.h>
#include <vector>

#include "ipe_tree.h"

namespace libcamera::camssipe {

std::vector<uint32_t> cc13(const Tree &entry, double cct, double lux, double gain);
/* Three 257-knot curves, G, B, R. */
std::vector<uint16_t> gamma15(const Tree &entry, double cct, double lux, double gain);
/* The 42 register words. */
std::vector<uint32_t> cs20(const Tree &entry, double lux, double gain);
/* The 11 control words and the 12 tables. */
std::vector<uint32_t> tdl10(const Tree &entry, double cct, double lux, double gain);

} /* namespace libcamera::camssipe */
