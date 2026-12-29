/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * The stock autofocus core behind the interface of Af
 */

#include "camss_stock_af.h"

#include <algorithm>
#include <cmath>
#include <iterator>

#include <libcamera/base/log.h>

namespace libcamera {

LOG_DECLARE_CATEGORY(IPACamssAf)

namespace ipa::camss {

using google::AfCore;

namespace {

/*
 * The actuator arrives this long after a write (measured on the Pixel 4a, a
 * step of 1024 codes).
 */
constexpr double kSettleMs = 35;
constexpr size_t kLensWrites = 8;

/* Phase data that came this many frames late is lost; the frames kept for it */
constexpr uint32_t kPhaseWait = 3;
constexpr size_t kSamples = 8;

} /* namespace */

bool StockAf::init(const std::vector<uint8_t> &photo, const std::vector<uint8_t> &video,
		   const Module &module, int macroDac, int infinityDac)
{
	focal_ = module[3];
	return core_.init(photo, video) && focal_ > 0 && module[0] == std::floor(module[0]) &&
	       lens_.init(macroDac, infinityDac, module[1], module[2], module[0]);
}

void StockAf::controls(ControlInfoMap::Map *ctrls) const
{
	Af::controls(ctrls);
	(*ctrls)[&controls::AfPause] =
		ControlInfo(controls::AfPauseValues, ControlValue(controls::AfPauseResume));
	(*ctrls)[&controls::AfMode] =
		ControlInfo(controls::AfModeValues, ControlValue(controls::AfModeContinuous));
	const AfCore::Input in = distanceInput();
	const google::AfTuning &tuning = core_.tuning(video_);
	(*ctrls)[&controls::LensPosition] =
		ControlInfo(static_cast<float>(core_.positionDioptres(in, tuning.rangeMax)),
			    static_cast<float>(core_.positionDioptres(in, tuning.rangeMin)), 0.0f);
}

/* What the core needs to turn a distance into a position and back */
AfCore::Input StockAf::distanceInput() const
{
	AfCore::Input in;
	in.video = video_;
	in.focal = focal_;
	return in;
}

std::optional<float> StockAf::lensPosition() const
{
	if (!target_)
		return std::nullopt;
	return core_.positionDioptres(distanceInput(), position_);
}

void StockAf::session(const Size &size, bool video, double readout, bool phase, bool warm)
{
	/*
	 * The stock camera does not stop between the preview and a photo. After a
	 * short stop the core goes on, so that a photo does not start a scan.
	 */
	warm_ = warm && ran_ && video == video_ && out_.state == AfCore::Monitor;
	size_ = size;
	video_ = video;
	readout_ = readout;
	phaseActive_ = phase;
}

void StockAf::start(const ControlList &controls)
{
	region_ = libcamera::camss::AfRegion(region_.crop());
	paused_ = stopped_ = searching_ = finishing_ = false;
	commands_.clear();
	command_ = AfCore::None;
	writes_.clear();
	time_.reset();
	grid_.reset();
	luma_.reset();
	match_ = 1;
	samples_.clear();
	taken_.reset();
	rebase_ = false;
	ran_.reset();
	if (!warm_) {
		core_.reset();
		out_ = {};
		precise_ = true;
		state_ = controls::AfStateIdle;
		reasons_ = "start";
	}

	queueRequest(controls);
	if (!enabled())
		return;
	updateSetup();
	/* The lens stays where the last session left it, the stock one too. */
	target_ = code(position_);
}

bool StockAf::queueRequest(const ControlList &controls)
{
	if (!enabled())
		return false;

	const bool changed = region_.update(controls);
	if (changed) {
		/* Measured in the old window */
		samples_.clear();
		updateSetup();
	}

	const auto mode = controls.get(controls::AfMode);
	if (mode && *mode != mode_ &&
	    (*mode == controls::AfModeAuto || *mode == controls::AfModeContinuous ||
	     *mode == controls::AfModeManual)) {
		mode_ = *mode;
		if (mode_ == controls::AfModeManual)
			state_ = controls::AfStateIdle;
		finishing_ = mode_ == controls::AfModeAuto && out_.status == AfCore::Scanning;
		paused_ = stopped_ = searching_ = false;
		commands_.clear();
	}

	const auto lens = controls.get(controls::LensPosition);
	if (lens && std::isfinite(*lens) && mode_ == controls::AfModeManual) {
		const google::AfTuning &tuning = core_.tuning(video_);
		const AfCore::Input in = distanceInput();
		const double dioptres = std::min<double>(*lens, core_.positionDioptres(in, tuning.rangeMin));
		position_ = std::clamp(core_.dioptrePosition(in, dioptres), tuning.rangeMin,
				       tuning.rangeMax);
		target_ = code(position_);
	}

	/*
	 * The stock lock is a level: a running scan ends first, then the lens holds
	 * until it is released. AfPauseImmediate stops the scan, like Auto mode.
	 */
	const auto pause = controls.get(controls::AfPause);
	if (pause && mode_ == controls::AfModeContinuous) {
		paused_ = *pause == controls::AfPauseDeferred;
		stopped_ = *pause == controls::AfPauseImmediate;
		if (stopped_ && state_ == controls::AfStateScanning)
			state_ = controls::AfStateIdle;
	}

	const auto trigger = controls.get(controls::AfTrigger);
	if (trigger && mode_ == controls::AfModeAuto) {
		if (*trigger == controls::AfTriggerStart && !searching_) {
			searching_ = true;
			finishing_ = false;
			commands_.push_back(AfCore::Start);
			deadline_ = Clock::now() + kTriggerTimeout;
			state_ = controls::AfStateScanning;
		} else if (*trigger == controls::AfTriggerCancel && searching_) {
			searching_ = false;
			commands_ = { AfCore::Cancel };
			state_ = controls::AfStateIdle;
		}
	}

	return changed;
}

void StockAf::resume(const Af &last)
{
	Af::resume(last);
	/* The core knows nothing of what the other one did. */
	ran_.reset();
	if (target_)
		position_ = lens_.position(*target_);
}

void StockAf::setTarget(int32_t code)
{
	Af::setTarget(code);
	position_ = lens_.position(*target_);
}

bool StockAf::expire(Clock::time_point now)
{
	if (!searching_ || now < *deadline_)
		return false;

	LOG(IPACamssAf, Warning) << "The scan did not end in time";
	searching_ = false;
	commands_ = { AfCore::Cancel };
	state_ = controls::AfStateFailed;
	return true;
}

int32_t StockAf::code(int position) const
{
	return std::clamp(lens_.code(position), min_, max_);
}

/* The region of the app in the sensor mode, or the default one */
AfCore::Region StockAf::coreRegion() const
{
	const Rectangle r = region_.mapped(size_);
	if (r.isNull())
		return {};

	return { AfCore::Touch, r.x, r.y, static_cast<int>(r.width), static_cast<int>(r.height) };
}

Rectangle StockAf::window() const
{
	/* Before the first frame the core has taken no region yet. */
	const auto [x, y, w, h] = AfCore::window(core_.tuning(video_),
						 ran_ ? out_.region : coreRegion(),
						 size_.width, size_.height, out_.dark);
	return { x, y, static_cast<unsigned int>(w), static_cast<unsigned int>(h) };
}

unsigned int StockAf::windowType() const
{
	/* Faces, with sets of their own, are not given to the core. */
	if ((ran_ ? out_.region : coreRegion()).type == AfCore::Touch)
		return 4;
	return out_.dark;
}

void StockAf::updateSetup()
{
	const auto now = followWindow_ ? std::make_tuple(window(), windowType(), precise_)
				       : std::make_tuple(Rectangle(), 0u, precise_);
	if (now != setupNow_) {
		setupNow_ = now;
		setup_++;
	}
}

/*
 * The timing of the pixels. A frame starts with its readout. The middle row was
 * exposed around middle() ms after that.
 */
double StockAf::middle() const
{
	return (readout_ - scene_.exposure) / 2;
}

/* The lens code \a frame was exposed at: every write moves it in kSettleMs. */
double StockAf::exposedCode(uint32_t frame) const
{
	if (writes_.empty())
		return code(position_);

	auto since = [&](double write) {
		return (frame - write) * interval_ + middle();
	};

	/* ponytail: a straight ramp, the real curve needs a lens step on the phone */
	double lens = writes_.front().second;
	for (auto it = std::next(writes_.begin()); it != writes_.end(); ++it) {
		auto next = std::next(it);
		const double begin = since(it->first);
		const double end = next == writes_.end() ? 0 : std::max(since(next->first), 0.0);
		lens += (it->second - lens) * std::clamp((begin - end) / kSettleMs, 0.0, 1.0);
	}
	return lens;
}

/*
 * Whether \a frame was exposed after the lens arrived at the commanded position.
 * It may still do the end of a small step of the fine scan in the first half.
 */
bool StockAf::settled(uint32_t frame) const
{
	const double before = out_.state == AfCore::Fine ? 0 : scene_.exposure / 2;
	return !writes_.empty() && writes_.back().second == target_ &&
	       (frame - writes_.back().first) * interval_ + middle() - before >= kSettleMs;
}

void StockAf::picture(uint32_t frame, uint64_t timestamp, const BgGrid &grid,
		      const SignalLevels &levels, const Scene &scene)
{
	if (time_ && frame > time_->first && timestamp > time_->second)
		interval_ = (timestamp - time_->second) / 1e6 / (frame - time_->first);
	time_ = { frame, timestamp };

	const unsigned int columns = grid.columns();
	const double range = levels.white - levels.black;
	if (!columns || grid.size() % columns || !(range > 0))
		return;

	const unsigned int rows = grid.size() / columns;
	const Rectangle roi = window();
	AfCore::Grid now{};
	std::array<unsigned int, 256> cells{};
	double sum = 0;
	unsigned int count = 0;
	for (unsigned int i = 0; i < grid.size(); i++) {
		const BgGrid::Region cell = grid.region(i);
		std::array<double, 4> mean;
		bool valid = true;
		for (unsigned int c = 0; c < 4; c++) {
			valid &= cell.count[c] > 0;
			mean[c] = valid ? static_cast<double>(cell.sum[c]) / cell.count[c] : 0;
		}
		if (!valid)
			continue;
		/* BT.709, as the stock statistics; to the 8-bit scale */
		const double luma = std::clamp((0.2126 * mean[0] + 0.0722 * mean[1] +
						0.3576 * (mean[2] + mean[3]) - levels.black) /
						       range * 255, 0.0, 255.0);

		const unsigned int column = i % columns, row = i / columns;
		const unsigned int index = row * 16 / rows * 16 + column * 16 / columns;
		now[index] += luma;
		cells[index]++;

		const int x = (2 * column + 1) * size_.width / (2 * columns);
		const int y = (2 * row + 1) * size_.height / (2 * rows);
		if (x >= roi.x && x < roi.x + static_cast<int>(roi.width) &&
		    y >= roi.y && y < roi.y + static_cast<int>(roi.height)) {
			sum += luma;
			count++;
		}
	}
	for (unsigned int i = 0; i < now.size(); i++)
		now[i] /= std::max(cells[i], 1u);

	const float match = grid_ ? AfCore::match(core_.tuning(video_), coreRegion(),
						  size_.width, size_.height, now, *grid_)
				  : 1;
	grid_ = now;
	if (count)
		luma_ = { sum / count, scene.exposure * scene.gain };
	Sample *s = sample(frame);
	if (!s) {
		match_ = std::min(match_, match);
		return;
	}
	s->scene = scene;
	s->luma = count ? sum / count : 0;
	s->match = match;
	join();
}

/* What is known of \a frame, none for one the core has gone past */
StockAf::Sample *StockAf::sample(uint32_t frame)
{
	if (taken_ && static_cast<int32_t>(frame - *taken_) <= 0)
		return nullptr;

	return &samples_[frame];
}

/*
 * Offer the core the frames that are complete, in order. One without its phase
 * data waits kPhaseWait frames for it. An incomplete frame is dropped when a
 * later one is complete.
 */
void StockAf::join()
{
	for (auto it = samples_.begin(); it != samples_.end();) {
		const Sample &s = it->second;
		const bool late = samples_.rbegin()->first - it->first >= kPhaseWait;
		if (!s.scene || !s.contrast || (phaseActive_ && !s.phase && !late)) {
			++it;
			continue;
		}

		const uint32_t frame = it->first;
		const Sample now = s;
		it = std::next(it);
		for (auto old = samples_.begin(); old != it; ++old)
			match_ = std::min(match_, old->second.match);
		samples_.erase(samples_.begin(), it);
		taken_ = frame;
		run(frame, now);
	}

	while (samples_.size() > kSamples) {
		match_ = std::min(match_, samples_.begin()->second.match);
		samples_.erase(samples_.begin());
	}
}

void StockAf::process(uint32_t frame, double measure, int32_t lensCode, double lensAge)
{
	if (!enabled())
		return;

	/* The same write comes with every frame until the next, but for rounding. */
	const double written = frame - lensAge;
	if (writes_.empty() || written - writes_.back().first > 0.001) {
		writes_.emplace_back(written, lensCode);
		if (writes_.size() > kLensWrites)
			writes_.pop_front();
	}

	if (Sample *s = sample(frame)) {
		s->contrast = measure;
		s->sums = sums_;
		s->setup = measured_;
		join();
	}
}

void StockAf::phase(uint32_t frame, std::optional<int32_t> defocus, int32_t confidence)
{
	if (!enabled())
		return;

	if (Sample *s = sample(frame)) {
		s->phase = { defocus, confidence };
		join();
	}
}

/*
 * Run the core on a frame.
 *
 * The core takes its last position for the one in the picture. In stock that is
 * nearly so, here a write reaches the picture one to three frames later, and run
 * on such frames the core swings around the focus (specification 6). So
 * - phase counts from the code its frame was exposed at. The rest of the way is
 *   then right in every frame of a move, and a phase scan keeps its speed,
 * - a coarse contrast scan moves the lens with every frame as in stock, and is
 *   told where each picture was taken,
 * - without phase and in a fine scan the core sees only frames exposed after the
 *   lens arrived. Contrast has to be measured with the filter and in the window
 *   it asked for.
 */
void StockAf::run(uint32_t frame, const Sample &sample)
{
	const std::optional<Phase> &phase = sample.phase;
	scene_ = *sample.scene;

	const bool valid = phase && phase->defocus;
	const bool contrastScan = (out_.state == AfCore::Coarse || out_.state == AfCore::Fine) &&
				  out_.search != AfCore::Phase;
	const bool coarse = contrastScan && out_.state == AfCore::Coarse;
	/* The first write comes from an unknown place. */
	if ((((!valid || contrastScan) && !coarse) || writes_.size() == 1) && !settled(frame))
		return;
	/* Whether the setup matters, now or for the scan the core waits to start */
	const bool filtered = out_.search == AfCore::Contrast || contrastScan;
	if (filtered && sample.setup && *sample.setup != setup_)
		return;

	const google::AfTuning &tuning = core_.tuning(video_);
	AfCore::Input in;
	in.video = video_;
	in.wide = true;
	/* Auto mode is one-shot. Entered during a scan, it lets that end first. */
	const bool manual = mode_ == controls::AfModeManual;
	const bool automatic = stopped_ || manual ||
			       (mode_ == controls::AfModeAuto && !finishing_);
	in.mode = manual ? AfCore::Manual : automatic ? AfCore::OneShot : AfCore::Continuous;
	in.manual = position_;
	/* The core sees an event as a change, so the same twice needs a gap. */
	in.command = paused_ || finishing_ ? AfCore::Lock : AfCore::None;
	if (!commands_.empty() && commands_.front() != command_) {
		in.command = commands_.front();
		commands_.pop_front();
	}
	command_ = in.command;
	in.width = size_.width;
	in.fps = 1000 / interval_;
	/* The core has seen no frame with the wrong setup, so it need not wait. */
	if (filtered && sample.setup)
		in.delay = 1;
	in.position = position_;
	if (coarse)
		in.seen = position_ + std::lround((exposedCode(frame) - code(position_)) *
						  lens_.sensitivity());
	in.sensitivity = lens_.sensitivity();
	in.focal = focal_;
	in.region = coreRegion();
	/* The stock index is the light index without its fraction (com.google.stats.af). */
	in.aeSettled = scene_.settled;
	in.aeError = scene_.error;
	in.aeIndex = std::trunc(scene_.light);
	in.exposure = scene_.exposure;
	in.pictureMatch = match_;
	in.light = scene_.light;
	in.bv = scene_.bv;
	/* Stock gives its core the gain of the whole exposure (CAFIOUtil::ReadAECInput). */
	in.gain = scene_.gain;
	/*
	 * Without a gyroscope: a hand that holds still, which is above the
	 * tripod level and below what puts off a scan.
	 */
	in.gyro = std::isnan(scene_.gyro) ? (tuning.motionLevels[0] + tuning.gyroScanMax) / 2
					  : scene_.gyro;
	/* Without an accelerometer the camera does not look at the sky. */
	in.gravityZ = std::isnan(scene_.gravityZ) ? 0 : scene_.gravityZ;
	if (sample.sums) {
		in.contrastNorm = sample.sums->normalised;
		in.contrastRaw = sample.sums->raw;
		/* The thresholds are for 8 bit */
		in.afLuma = sample.sums->luma / 64;
	} else {
		/*
		 * focusMeasure() adds up squares, the stock sharpness amplitudes.
		 * Only ratios count for the core, but below 1 it sees no contrast
		 * at all, and our numbers are smaller than the stock ones.
		 */
		in.contrastNorm = 1000 * std::sqrt(*sample.contrast);
		in.contrastRaw = in.contrastNorm * std::max(sample.luma, 1.0);
		in.afLuma = sample.luma;
	}
	in.phase = valid;
	if (valid) {
		in.defocus = *phase->defocus +
			     static_cast<int>(std::lround(exposedCode(frame) - code(position_)));
		in.confidence = phase->confidence;
	}

	const bool scanning = out_.state == AfCore::Coarse || out_.state == AfCore::Fine;
	out_ = core_.process(in);
	sceneChanges_ += out_.changed;
	/* CModHwController::GenerateBafConfig, sent when the core asks for it */
	if (out_.reconfigure) {
		precise_ = out_.search != AfCore::Contrast;
		rebase_ = true;
	}
	ran_ = frame;
	updateSetup();
	match_ = 1;
	position_ = out_.position;
	target_ = code(position_);

	if (!scanning && (out_.state == AfCore::Coarse || out_.state == AfCore::Fine))
		scans_++;
	if (out_.reason) {
		constexpr std::array<const char *, 6> names{ "picture", "motion", "phase",
							     "window", "mode", "trigger" };
		reasons_.clear();
		for (unsigned int i = 0; i < names.size(); i++) {
			if (out_.reason & (1u << i))
				reasons_ += (reasons_.empty() ? "" : "+") + std::string(names[i]);
		}
	}
	reason_ = reasons_.c_str();

	if (searching_ && !out_.completed) {
		state_ = controls::AfStateScanning;
		return;
	}
	/* In Auto mode the last result stands until the next trigger, Manual has none. */
	if (automatic && !searching_) {
		/*
		 * Cancelled in the few frames before a contrast scan, the stock core
		 * still starts it (seen in the stock library).
		 */
		if (out_.status == AfCore::Scanning && commands_.empty())
			commands_.push_back(AfCore::Cancel);
		return;
	}
	searching_ = false;
	finishing_ &= out_.status == AfCore::Scanning;
	constexpr std::array<int32_t, 4> states{ controls::AfStateIdle, controls::AfStateFocused,
						 controls::AfStateFailed, controls::AfStateScanning };
	state_ = states[out_.status];
}

} /* namespace ipa::camss */

} /* namespace libcamera */
