/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2025 Vasiliy Doylov <nekodevelopper@gmail.com>
 *
 * Auto focus
 */

#include "af.h"

#include <algorithm>
#include <cmath>
#include <stdint.h>
#include <vector>

#include <linux/v4l2-controls.h>

#include <libcamera/base/log.h>
#include "libcamera/base/utils.h"

#include "control_ids.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(IPASoftAutoFocus)

namespace ipa::soft::algorithms {

Af::Af()
{
}

/*
 * lensRange is an optional safe actuator-code interval for contrast scanning.
 * It is not a distance calibration. A lensMap, when present, must contain
 * measured [dioptres, actuator code] pairs in increasing dioptre order, with
 * strictly monotonic codes. Never infer distances from actuator travel or an
 * EEPROM macro code whose target distance is unknown.
 *
 * Without a map, expose automatic modes only and omit LensPosition altogether.
 * Without a focus actuator, do not advertise any AF controls.
 */
int Af::init(IPAContext &context, const ValueNode &tuningData)
{
	auto range = tuningData["lensRange"].get<std::vector<int32_t>>();
	if (tuningData.contains("lensRange")) {
		if (!range || range->size() != 2 || (*range)[0] >= (*range)[1]) {
			LOG(IPASoftAutoFocus, Error) << "Invalid 'lensRange'";
			return -EINVAL;
		}
		lensRange_ = { (*range)[0], (*range)[1] };
	}

	if (tuningData.contains("lensMap")) {
		auto map = tuningData["lensMap"].get<std::vector<double>>();
		if (!map || map->size() < 4 || map->size() % 2)
			return -EINVAL;

		double previousDioptres = -1;
		double previousCode = 0;
		int direction = 0;
		for (unsigned int i = 0; i < map->size(); i += 2) {
			double dioptres = (*map)[i];
			double code = (*map)[i + 1];
			if (!std::isfinite(dioptres) || !std::isfinite(code) ||
			    dioptres < 0 || dioptres <= previousDioptres ||
			    !std::isfinite(static_cast<float>(dioptres)) ||
			    code < 0 || code > INT32_MAX || code != std::floor(code))
				return -EINVAL;
			if (i) {
				int delta = code > previousCode ? 1 : code < previousCode ? -1 : 0;
				if (!delta || (direction && delta != direction))
					return -EINVAL;
				direction = delta;
			}
			lensMap_.append(dioptres, code);
			previousDioptres = dioptres;
			previousCode = code;
		}
		auto [inverse, valid] = lensMap_.inverse();
		if (!valid || inverse.size() != map->size() / 2 ||
		    lensMap_.size() != map->size() / 2)
			return -EINVAL;
		inverseLensMap_ = std::move(inverse);
	}

	auto lens = context.lensControls.find(V4L2_CID_FOCUS_ABSOLUTE);
	if (lens == context.lensControls.end())
		return 0;

	focusMin_ = lens->second.min().get<int32_t>();
	focusMax_ = lens->second.max().get<int32_t>();
	if (focusMax_ <= focusMin_)
		return 0;

	if (lensRange_) {
		if (lensRange_->first < focusMin_ || lensRange_->second > focusMax_)
			return -EINVAL;
		focusMin_ = lensRange_->first;
		focusMax_ = lensRange_->second;
	}

	if (!lensMap_.empty()) {
		const auto codes = lensMap_.range();
		/* Do not extrapolate a physical distance beyond measured points. */
		if (codes.start < focusMin_ || codes.end > focusMax_ ||
		    codes.end - codes.start < 1)
			return -EINVAL;
		focusMin_ = std::ceil(codes.start);
		focusMax_ = std::floor(codes.end);
		if (focusMax_ <= focusMin_)
			return -EINVAL;

		float lo = inverseLensMap_.eval(focusMin_);
		float hi = inverseLensMap_.eval(focusMax_);
		if (lo > hi)
			std::swap(lo, hi);
		context.ctrlMap[&controls::LensPosition] = ControlInfo(lo, hi, lo);
		context.ctrlMap[&controls::AfMode] =
			ControlInfo(controls::AfModeValues,
				    ControlValue(controls::AfModeContinuous));
	} else {
		context.ctrlMap[&controls::AfMode] =
			ControlInfo(std::vector<ControlValue>{ controls::AfModeAuto,
							      controls::AfModeContinuous },
				    ControlValue(controls::AfModeContinuous));
		LOG(IPASoftAutoFocus, Info)
			<< "No measured lensMap: LensPosition and manual AF unavailable";
	}
	context.ctrlMap[&controls::AfTrigger] =
		ControlInfo(controls::AfTriggerValues,
			    ControlValue(controls::AfTriggerStart));
	return 0;
}

int Af::configure(IPAContext &context, const IPAConfigInfo &configInfo)
{
	auto lens = configInfo.lensControls.find(V4L2_CID_FOCUS_ABSOLUTE);
	auto &focus = context.configuration.focus;
	if (lens == configInfo.lensControls.end() || focusMax_ <= focusMin_) {
		focus.focus_min = focus.focus_max = 0;
		return 0;
	}
	if (focusMin_ < lens->second.min().get<int32_t>() ||
	    focusMax_ > lens->second.max().get<int32_t>())
		return -EINVAL;

	focus.focus_min = focusMin_;
	focus.focus_max = focusMax_;
	context.activeState.knobs.focus_sweep = false;
	context.activeState.knobs.focus_pos = 0;
	context.activeState.knobs.af_mode = controls::AfModeContinuous;
	focus = {};
	focus.focus_min = focusMin_;
	focus.focus_max = focusMax_;
	focus.af_state = controls::AfStateIdle;
	/* Continuous mode starts scanning immediately. */
	restart(context);
	return 0;
}

void Af::queueRequest([[maybe_unused]] typename Module::Context &context,
		      [[maybe_unused]] const uint32_t frame,
		      [[maybe_unused]] typename Module::FrameContext &frameContext,
		      const ControlList &controls)
{
	if (focusMax_ <= focusMin_)
		return;

	auto &knobs = context.activeState.knobs;
	auto &focus = context.configuration.focus;
	if (const auto mode = controls.get(controls::AfMode)) {
		bool supported = *mode == controls::AfModeAuto ||
				 *mode == controls::AfModeContinuous ||
				 (*mode == controls::AfModeManual && !lensMap_.empty());
		if (supported && *mode != knobs.af_mode.value()) {
			knobs.af_mode = *mode;
			knobs.focus_sweep = false;
			focus.af_state = controls::AfStateIdle;
			if (*mode == controls::AfModeContinuous)
				restart(context);
		}
	}

	const int32_t mode = knobs.af_mode.value();
	if (const auto position = controls.get(controls::LensPosition);
	    position && mode == controls::AfModeManual && !lensMap_.empty() &&
	    std::isfinite(*position)) {
		double dioptres = lensMap_.domain().clamp(*position);
		double code = std::clamp(lensMap_.eval(dioptres),
					 static_cast<double>(focusMin_),
					 static_cast<double>(focusMax_));
		knobs.focus_pos = 100.0 * (code - focusMin_) / (focusMax_ - focusMin_);
		focus.skip = 10;
	}

	/* AfTrigger is specified only for automatic, single-scan mode. */
	if (const auto trigger = controls.get(controls::AfTrigger);
	    trigger && mode == controls::AfModeAuto) {
		if (*trigger == controls::AfTriggerStart) {
			restart(context);
		} else if (*trigger == controls::AfTriggerCancel) {
			knobs.focus_sweep = false;
			focus.af_state = controls::AfStateIdle;
		}
	}
}

void Af::updateFocus([[maybe_unused]] IPAContext &context, [[maybe_unused]] IPAFrameContext &frameContext, [[maybe_unused]] double exposureMSV)
{
	const auto &focus = context.configuration.focus;
	frameContext.lens.focus_pos = focus.focus_min +
		std::lround(std::clamp(context.activeState.knobs.focus_pos.value_or(0.0), 0.0, 100.0) / 100.0 *
			    (focus.focus_max - focus.focus_min));
}

/*
 * Half-width of the seeded coarse window, in focus_pos units (0..100). A warm
 * refocus scans only [last-WINDOW .. last+WINDOW] instead of the full range,
 * expanding outward one window at a time if the peak lands on a (non-limit)
 * window edge. The inherited window is a scan heuristic, not an A52 actuator
 * travel or physical-distance calibration.
 */
static constexpr double kSeedWindow = 10.0;

/*
 * Frame-based hold-off after a seeded lens jump. This inherited value is not
 * a measured A52 actuator or statistics delay. Repeated sharpness on invalid
 * statistics frames reflects decimated statistics, not a lens-delay measurement.
 * Fresh statistics still need correct lens-position attribution; keep the
 * existing frame countdown until module-specific timing has been measured.
 */
static constexpr uint32_t kSeedSettle = 5;

void Af::restart(IPAContext &context)
{
	auto &f = context.configuration.focus;
	f.focus_max_pos = 0;
	f.sharpness_max = 0;
	f.sharpness_min = UINT64_MAX;
	f.step = 2;
	f.sample_step = 2;
	f.best_lo_val = 0;
	f.best_hi_val = 0;
	f.want_hi = false;
	f.prev_val = 0;
	f.af_state = controls::AfStateScanning;

	if (f.have_focus) {
		/*
		 * P8: warm refocus. Seed the search at the last converged
		 * position and scan a small window around it. The full-range
		 * park-to-0 slew and most of the coarse pass are skipped; the
		 * fine pass that follows is identical to the cold path, so the
		 * converged peak and its sharpness use the same refinement.
		 * The hold-off below remains an uncalibrated timing heuristic.
		 */
		f.seeded = true;
		f.start = std::clamp(f.converged_pos - kSeedWindow, 0.0, 100.0);
		f.stop = std::clamp(f.converged_pos + kSeedWindow, 0.0, 100.0);
		f.skip = kSeedSettle;
	} else {
		/* Cold start: no history, park and sweep the full range. */
		f.seeded = false;
		f.start = 0;
		f.stop = 100;
		f.skip = 10;
	}
	f.prev_pos = f.start;
	context.activeState.knobs.focus_pos = f.start;
	context.activeState.knobs.focus_sweep = true;
	LOG(IPASoftAutoFocus, Info) << "Starting focus sweep (seeded="
		<< f.seeded << " " << f.start << ".." << f.stop << ")";
}

/*
 * Anti-hunting monitor (P2). While locked, keep a rolling baseline of the scene
 * metric so slow lighting drift is tracked rather than chased. Re-scan only when
 * the metric deviates from that baseline by more than trigger_threshold for
 * sensitivity consecutive fresh samples -- the hysteresis prevents a single
 * fresh-sample fluctuation from throwing the lens into a full rescan (the old code
 * re-triggered on a single 30 % wobble).
 */
void Af::monitor(IPAContext &context, uint64_t sharp)
{
	auto &f = context.configuration.focus;
	constexpr uint64_t trigger_threshold = 40; /* percent from baseline */
	constexpr int sensitivity = 10;		    /* consecutive fresh samples */

	f.monitor = (f.monitor * 15 + sharp) / 16;
	uint64_t dev = utils::abs_diff(sharp, f.monitor);
	if (f.monitor && dev > f.monitor * trigger_threshold / 100)
		f.lost++;
	else
		f.lost = 0;
	if (f.lost >= sensitivity) {
		LOG(IPASoftAutoFocus, Info) << "Scene change -> re-scan (dev "
			<< dev << " base " << f.monitor << ")";
		restart(context);
	}
}

void Af::step(IPAContext &context, double &focus_pos, uint64_t sharp, bool &sweep, bool continuous)
{
	auto &f = context.configuration.focus;

	/*
	 * Per-step settle (P5): discard frames captured during/just after a lens
	 * move. Count frames even when statistics are invalid, and return before
	 * consuming sharpness. The inherited counts are not measured A52 settling
	 * times and do not establish frame-to-lens-position attribution.
	 */
	if (f.skip != 0) {
		f.skip--;
		return;
	}

	if (!sweep) {
		/* Re-scan only makes sense in continuous mode. */
		if (continuous)
			monitor(context, sharp);
		return;
	}

	/*
	 * Settled measurement at the current position. Track the best sample and
	 * its immediate neighbours (for the P4 parabolic peak) and the plateau
	 * floor (for the P7 confidence test).
	 */
	if (sharp > f.sharpness_max) {
		f.best_lo_val = f.prev_val;
		f.best_lo_pos = f.prev_pos;
		f.sharpness_max = sharp;
		f.focus_max_pos = focus_pos;
		f.want_hi = true;
	} else if (f.want_hi) {
		f.best_hi_val = sharp;
		f.best_hi_pos = focus_pos;
		f.want_hi = false;
	}
	if (sharp < f.sharpness_min)
		f.sharpness_min = sharp;
	f.prev_val = sharp;
	f.prev_pos = focus_pos;

	focus_pos += f.step;
	if (focus_pos > f.start && focus_pos < f.stop)
		return;

	/*
	 * P8: seeded coarse pass finished. If the best sits on a window edge
	 * that is not a hard focus limit, the true peak may lie beyond it:
	 * shift the window that way and keep scanning coarse (carry the running
	 * best). Only when the peak is bracketed inside the window -- or pinned
	 * to a 0/100 hard stop -- do we fall through to the fine refine.
	 */
	if (f.seeded && f.step >= 1.0) {
		double eps = f.step;
		if (f.focus_max_pos >= f.stop - eps && f.stop < 100.0) {
			f.start = f.stop;
			f.stop = std::clamp(f.stop + 2.0 * kSeedWindow, 0.0, 100.0);
			focus_pos = f.start;
			f.skip = kSeedSettle;
			return;
		}
		if (f.focus_max_pos <= f.start + eps && f.start > 0.0) {
			f.stop = f.start;
			f.start = std::clamp(f.start - 2.0 * kSeedWindow, 0.0, 100.0);
			focus_pos = f.start;
			f.skip = kSeedSettle;
			return;
		}
	}

	/* End of this pass: bracket the best and refine, or finish. */
	int spread = 5;
	f.start = std::clamp(f.focus_max_pos - f.step * spread, 0.0, 100.0);
	f.stop = std::clamp(f.focus_max_pos + f.step * spread, 0.0, 100.0);
	LOG(IPASoftAutoFocus, Info) << "Best focus on step " << f.step << " ("
		<< f.start << ".." << f.stop << "): " << f.focus_max_pos
		<< " value " << f.sharpness_max;
	focus_pos = f.start;
	f.sample_step = f.step;	/* spacing of the samples just taken */
	f.step /= 4;		/* P4: coarse 2 -> fine 0.5 -> stop */
	/* Settle after the jump back to the pass start. The seeded jump-back can
	 * come from the top of range with a stale-high reading, so flush harder. */
	f.skip = f.seeded ? kSeedSettle : 2;
	if (f.step > 0.2) {
		/* Run a real fine pass around the coarse peak; keep the plateau
		 * floor, reset the peak tracker. */
		f.sharpness_max = 0;
		f.best_lo_val = 0;
		f.best_hi_val = 0;
		f.want_hi = false;
		f.prev_val = 0;
		return;
	}

	/*
	 * Done. Parabolic interpolation through the best three fine samples (P4)
	 * gives a sub-step peak; fall back to the best sample if they don't
	 * bracket a maximum.
	 */
	double peak = f.focus_max_pos;
	if (f.best_lo_val && f.best_hi_val) {
		double a = f.best_lo_val, b = f.sharpness_max, c = f.best_hi_val;
		double denom = a - 2.0 * b + c;
		if (denom != 0.0) {
			double off = 0.5 * (a - c) / denom;
			if (off > -1.0 && off < 1.0)
				peak = f.focus_max_pos + off * f.sample_step;
		}
	}
	peak = std::clamp(peak, 0.0, 100.0);
	f.focus_max_pos = peak;
	focus_pos = peak;
	sweep = false;

	/* Remember this peak so the next refocus can seed from it (P8). */
	f.converged_pos = peak;
	f.have_focus = true;
	f.seeded = false;

	/* Seed the anti-hunting monitor baseline (P2). */
	f.monitor = f.sharpness_max;
	f.lost = 0;

	LOG(IPASoftAutoFocus, Info) << "Sweep end. Best focus: " << peak
		<< " peak " << f.sharpness_max
		<< " floor " << f.sharpness_min;
}

void Af::process([[maybe_unused]] IPAContext &context,
		 [[maybe_unused]] const uint32_t frame,
		 [[maybe_unused]] IPAFrameContext &frameContext,
		 [[maybe_unused]] const SwIspStats *stats,
		 [[maybe_unused]] ControlList &metadata)
{
	/* No lens (focus_min == focus_max == 0): nothing to drive. */
	if (context.configuration.focus.focus_max <= context.configuration.focus.focus_min)
		return;

	const int32_t mode = context.activeState.knobs.af_mode.value_or(controls::AfModeContinuous);

	if (mode == controls::AfModeManual) {
		/* Do not move the lens; honour LensPosition directly. */
		context.activeState.knobs.focus_sweep = false;
		context.configuration.focus.af_state = controls::AfStateIdle;
	} else {
		bool &sweep = context.activeState.knobs.focus_sweep.value();
		const bool wasSweeping = sweep;
		/*
		 * Invalid frames retain old sharpness. They may consume a frame
		 * of settle time (step returns before reading sharpness), but must
		 * never advance the scan, peak/confidence or scene-change monitor.
		 * Keep metadata and manual positioning outside this gate.
		 */
		if (stats->valid || context.configuration.focus.skip)
			step(context,
			     context.activeState.knobs.focus_pos.value(),
			     stats->sharpness,
			     sweep,
			     mode == controls::AfModeContinuous);
		if (sweep)
			context.configuration.focus.af_state = controls::AfStateScanning;
		else if (wasSweeping) {
			/*
			 * P7: report Focused only on a real peak, i.e. the best
			 * sharpness stands clearly above the sweep's defocus
			 * floor. A flat/low-contrast scene (peak ~= floor) is a
			 * Failed lock, not a false Focused on mere sensor noise.
			 */
			const auto &f = context.configuration.focus;
			bool focused = f.sharpness_min &&
				       f.sharpness_min != UINT64_MAX &&
				       f.sharpness_max > f.sharpness_min * 3 / 2;
			context.configuration.focus.af_state =
				focused ? controls::AfStateFocused
					: controls::AfStateFailed;
		}
	}

	updateFocus(context, frameContext, 0);

	metadata.set(controls::AfState, context.configuration.focus.af_state);
	if (!lensMap_.empty())
		metadata.set(controls::LensPosition,
			     static_cast<float>(inverseLensMap_.eval(*frameContext.lens.focus_pos)));
}

REGISTER_IPA_ALGORITHM(Af, "Af")

} /* namespace ipa::soft::algorithms */

} /* namespace libcamera */
