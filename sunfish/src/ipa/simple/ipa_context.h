/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024-2026 Red Hat, Inc.
 *
 * Simple pipeline IPA Context
 */

#pragma once

#include <array>
#include <optional>
#include <stdint.h>

#include <libcamera/controls.h>

#include "libcamera/internal/matrix.h"
#include "libcamera/internal/vector.h"

#include <libipa/fc_queue.h>

#include "core_ipa_interface.h"

namespace libcamera {

namespace ipa::soft {

struct IPASessionConfiguration {
	struct {
		int32_t exposureMin, exposureMax;
		double againMin, againMax, again10, againMinStep;
		utils::Duration lineDuration;
		/*
		 * VBLANK (frame duration) control. vblankMax is capped so the
		 * frame rate never drops below a floor (see soft_simple.cpp).
		 * Raising VBLANK by N lines widens the sensor exposure ceiling
		 * by N lines, so exposureMax above is the ceiling at vblankMin.
		 */
		bool vblankAvailable;
		int32_t vblankMin, vblankMax;
	} agc;
	struct {
		std::optional<uint8_t> level;
	} black;
	struct {
		/* Actuator code limits for the internal contrast scan. */
		int32_t focus_min, focus_max;
		double focus_max_pos;
		uint64_t sharpness_max;
		/* Lowest sharpness seen during the sweep = plateau/defocus floor,
		 * used for the peak-to-plateau confidence test (P7). */
		uint64_t sharpness_min;
		double start, stop, step;
		uint32_t skip;
		/* Coarse-to-fine peak bracketing (P4): the sample immediately
		 * before and after the running best, for parabolic interpolation,
		 * plus the previous sample and the step they were spaced by. */
		double prev_pos, best_lo_pos, best_hi_pos, sample_step;
		uint64_t prev_val, best_lo_val, best_hi_val;
		bool want_hi;
		/* Monitor state for anti-hunting re-scan (P2). */
		uint64_t monitor;
		int lost;
		/* Warm-refocus seeding (P8): last converged peak, whether we have
		 * one, and whether the current sweep is a seeded windowed scan. */
		double converged_pos;
		bool have_focus;
		bool seeded;
		/* Reported AF state (controls::AfState* enum). */
		int32_t af_state;
	} focus;
};

struct IPAActiveState {
	struct {
		int32_t exposure;
		double again;
		int32_t vblank;
		bool valid;
	} agc;

	struct {
		uint8_t level;
		int32_t lastExposure;
		double lastGain;
	} blc;

	struct {
		RGB<float> gains;
		unsigned int temperatureK;
	} awb;

	Matrix<float, 3, 3> combinedMatrix;

	struct {
		float gamma;
		/* 0..2 range, 1.0 = normal */
		std::optional<float> contrast;
		std::optional<float> saturation;
		/* Internal scan coordinate, 0..100; never an API LensPosition. */
		std::optional<double> focus_pos;
		/* 0..1 range, 0 = normal */
		std::optional<bool> focus_sweep;
		/* controls::AfMode* enum, default AfModeContinuous */
		std::optional<int32_t> af_mode;
	} knobs;
};

struct IPAFrameContext : public FrameContext {
	Matrix<float, 3, 3> ccm;

	struct {
		int32_t exposure;
		double gain;
		int32_t vblank;
	} sensor;

	struct {
		/* VCM code, only set when the Af algorithm drives a lens */
		std::optional<int32_t> focus_pos;
	} lens;

	RGB<float> gains;

	float gamma;
	std::optional<float> contrast;
	std::optional<float> saturation;
};

struct IPAContext {
	IPAContext(unsigned int frameContextSize)
		: frameContexts(frameContextSize)
	{
	}

	IPACameraSensorInfo sensorInfo;
	ControlInfoMap lensControls;
	IPASessionConfiguration configuration;
	IPAActiveState activeState;
	FCQueue<IPAFrameContext> frameContexts;
	ControlInfoMap::Map ctrlMap;
	bool ccmEnabled = false;
};

} /* namespace ipa::soft */

} /* namespace libcamera */
