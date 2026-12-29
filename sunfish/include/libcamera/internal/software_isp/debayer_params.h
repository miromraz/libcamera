/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2023-2026 Red Hat Inc.
 *
 * Authors:
 * Hans de Goede <hdegoede@redhat.com>
 *
 * DebayerParams header
 */

#pragma once

#include <array>
#include <stdint.h>

#include "libcamera/internal/matrix.h"
#include "libcamera/internal/vector.h"

namespace libcamera {

struct DebayerParams {
	Matrix<float, 3, 3> combinedMatrix = { { 1.0, 0.0, 0.0,
						 0.0, 1.0, 0.0,
						 0.0, 0.0, 1.0 } };
	RGB<float> blackLevel = RGB<float>({ 0.0, 0.0, 0.0 });
	float gamma = 1.0;
	float contrastExp = 1.0;
	RGB<float> gains = RGB<float>({ 1.0, 1.0, 1.0 });

	/*
	 * Lens shading correction: a lscWidth x lscHeight mesh of RGB gains
	 * whose nodes span the whole input frame, in sensor orientation,
	 * row-major. lscWidth == 0 disables it. lscSeq changes whenever the
	 * mesh content changes, lscStrength (0..1) blends the gains towards 1.
	 */
	static constexpr unsigned int kLscMaxNodes = 32 * 32;
	unsigned int lscWidth = 0;
	unsigned int lscHeight = 0;
	unsigned int lscSeq = 0;
	float lscStrength = 1.0;
	std::array<RGB<float>, kLscMaxNodes> lscGains;
};

} /* namespace libcamera */
