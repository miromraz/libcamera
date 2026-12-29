/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Google autofocus core of the Pixel 4a rear camera, see google_af.h.
 * Section numbers are those of stock-af-spec-20261222.md.
 */

#include "google_af.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdlib.h>
#include <string.h>

namespace libcamera::ipa::camss::google {

namespace {

/* Stock constants that are code, not tuning (section given at the use) */
constexpr int kConfident = 3;
constexpr int kZoomDelay = 5, kScanDelay = 2;
constexpr int kPhaseLostFrames = 3, kPhaseFoundFrames = 6;
constexpr int kNoConfidenceFrames = 10, kInconsistentFrames = 2;
constexpr int kMinContrastSamples = 6, kMinWideSamples = 8;
constexpr size_t kHistory = 50;
constexpr float kRangeEndContrast = 1.2f;
/*
 * The search in the dim, from recorded searches of this library and of the stock
 * camera in a room at dusk: a frame's contrast is off by half a per cent, the
 * subject adds a tenth, half of it within 92 positions. Smoothing in positions;
 * how far inside of what was seen a top has to lie to end the search; its least
 * height; how many times its own error it is high, on the way and once all was
 * seen; frames after which a search ends. On a table, 1 % off a frame, chance alone
 * made tops of 3 % and 3.4 times their error.
 */
constexpr float kWideSmooth = 14, kWideHalf = 92;
constexpr int kWideInside = 40;
constexpr float kWideLeast = 0.04f, kWideSure = 6, kWideSureDark = 8, kWideEnd = 4;
constexpr int kWideFrames = 90;
constexpr double kSkyGravity = -2.45;
constexpr float kTorchOffDioptres = 0.8333333f, kNoContrastDioptres = 1.2f;

float interpolate(const std::vector<AfTuning::Row> &rows, float x)
{
	if (x <= rows.front().first)
		return rows.front().second;
	for (size_t i = 1; i < rows.size(); i++) {
		const auto &[x0, y0] = rows[i - 1];
		const auto &[x1, y1] = rows[i];
		if (x <= x1)
			return y1 + (y0 - y1) * ((x1 - x) / (x1 - x0));
	}
	return rows.back().second;
}

template<typename T>
bool ascending(const T &values)
{
	return std::is_sorted(values.begin(), values.end());
}

} /* namespace */

/* -----------------------------------------------------------------------------
 * Tuning and module data
 */

bool AfTuning::parse(const std::vector<uint8_t> &blob)
{
	if (blob.size() != kSize)
		return false;

	auto at = [&]<typename T>(T *out, size_t offset) {
		memcpy(out, &blob[offset], sizeof(T));
	};
	auto i32 = [&](size_t offset) { int32_t v; at(&v, offset); return v; };
	auto u32 = [&](size_t offset) { uint32_t v; at(&v, offset); return v; };
	auto f32 = [&](size_t offset) { float v; at(&v, offset); return v; };
	auto s16 = [&](size_t offset) { int16_t v; at(&v, offset); return v; };
	auto u16 = [&](size_t offset) { uint16_t v; at(&v, offset); return v; };
	/* Count, then rows {int, float} */
	auto pairs = [&](size_t offset, size_t end, std::vector<Row> *rows) {
		uint32_t n = u32(offset);
		rows->clear();
		if (!n || offset + 4 + n * 8ull > end)
			return false;
		for (uint32_t i = 0; i < n; i++)
			rows->emplace_back(i32(offset + 4 + i * 8), f32(offset + 8 + i * 8));
		return std::is_sorted(rows->begin(), rows->end());
	};

	rangeMin = s16(0x04);
	rangeMax = s16(0x06);
	roiW = f32(0x0c);
	roiH = f32(0x10);
	at(&roiOther, 0x14);
	infinityPos = u16(0x6c);
	hyperfocalPos = u16(0x70);
	hyperfocalMm = u16(0x72);
	posPerUm = f32(0x74);
	vcmWait = u32(0x78);
	vcmStdMax = f32(0x7c);
	vcmHoldMax = i32(0x80);

	pdEnable = u32(0x1f84) == 1;
	pdOffset = i32(0x1f94);
	gyroMove = f32(0x1fc0);
	gyroStill = f32(0x1fc8);
	moveFrames = i32(0x1fcc);
	stillFrames = i32(0x1fd0);
	gyroScanMax = f32(0x1fd4);
	at(&motionLevels, 0x1fec);
	at(&lightLevels, 0x2004);
	zmnccChange = f32(0x2014);
	zmnccStable = f32(0x2018);
	aeDeltaMax = f32(0x2030);
	aeStillFrames = i32(0x2034);
	aeIndexDelta = f32(0x2038);
	roiCentrePx = f32(0x20a8);
	zmnccGrid = i32(0x203c);
	at(&zmnccAtten, 0x2040);
	pdDefocusThr = f32(0x20b8);
	pdDefocusThrStill = f32(0x20bc);
	pdDefocusLarge = f32(0x20c0);
	pdCountLarge = i32(0x20c4);
	pdCount = i32(0x20c8);
	pdRangeLimit = i32(0x20cc);
	pdRing = i32(0x20d4);
	pdStableMsMove = f32(0x20d8);
	pdStableMs = f32(0x20dc);
	pdFilter = blob[0x22d1];
	pdFilterGain = f32(0x22d4);

	uint32_t gainRows = u32(0x20e8);
	if (!gainRows || gainRows > (0x227c - 0x20ec) / 40)
		return false;
	pdGainRows.resize(gainRows);
	memcpy(pdGainRows.data(), &blob[0x20ec], gainRows * 40);

	at(&cdafStepPos, 0x2308);
	at(&cdafStep, 0x231c);
	at(&bvBins, 0x236c);
	at(&upRatio, 0x238c);
	at(&downRatio, 0x23ac);
	at(&reverseDrop, 0x23cc);
	at(&totalDrop, 0x23ec);
	at(&peakDrop, 0x240c);
	at(&minContrast, 0x246c);
	dirPivot = i32(0x248c);
	pdDone = f32(0x2498);
	pdFineConf = f32(0x2504);
	pdFinalMoveMax = i32(0x2508);
	fineEnable = i32(0x253c) == 1;
	fineStep = i32(0x2544);
	fineCount = i32(0x2548);
	fineOver = u32(0x254c);
	fineExtMax = i32(0x2550);
	fineDrop = f32(0x2554);
	fineExtStart = i32(0x2558);
	bracket = blob[0x2560];
	bracketMin = i32(0x2564);
	bracketStep = i32(0x2568);
	switchEnable = u32(0x256c);
	swfvEnable = u32(0x25b0) == 1;

	/*
	 * What the stock files leave off is not implemented: frames to ignore
	 * after a move, the contrast trigger, triggers of the coarse scan during
	 * the fine one, a scan start from the face size, lens sag, the look past
	 * the fine range, and a fine step that grows with low confidence. What
	 * they have on is taken as on.
	 */
	if (i32(0x2304) || i32(0x2494) || i32(0x2540) || u16(0x4c) || blob[0x5c] ||
	    blob[0x22d0] || blob[0x22dc] || blob[0x2580] || blob[0x255d] || blob[0x250c] ||
	    !blob[0x1fb0] || !blob[0x1fb4] || !blob[0x2000] || !blob[0x2060] ||
	    !blob[0x20b4] || !blob[0x20b5])
		return false;

	return pairs(0x227c, 0x22d0, &pdPosScale) && pairs(0x24a0, 0x2504, &pdRate) &&
	       ascending(pdGainRows) && ascending(cdafStepPos) &&
	       ascending(bvBins) && ascending(lightLevels) && ascending(motionLevels) &&
	       rangeMin < hyperfocalPos && hyperfocalPos <= rangeMax &&
	       hyperfocalMm > 0 && posPerUm > 0 && pdRing > 1 && pdRing <= 100 &&
	       zmnccChange > 0 && zmnccChange < zmnccStable && zmnccStable <= 1 &&
	       zmnccGrid > 0 && zmnccGrid <= 16 &&
	       zmnccAtten[0] > zmnccAtten[1] && zmnccAtten[2] > zmnccAtten[3] &&
	       zmnccAtten[4] > zmnccAtten[5] && zmnccAtten[6] > zmnccAtten[7] &&
	       roiW > 0 && roiW <= 1 && roiH > 0 && roiH <= 1 &&
	       std::all_of(roiOther.begin(), roiOther.end(),
			   [](float v) { return v > 0 && v <= 1; }) &&
	       fineStep > 0 && fineCount > 0 && bracketMin > 0 && bracketStep > 0;
}

bool AfLens::init(int macroDac, int infinityDac, float macroMargin,
		  float infinityMargin, int steps)
{
	dac_.clear();
	const int range = std::abs(macroDac - infinityDac);
	/* 400 is the size of the stock table */
	if (!range || steps < 2 || steps > 400)
		return false;

	const int sign = macroDac > infinityDac ? 1 : -1;
	const int infinity = infinityDac - static_cast<int>(infinityMargin * range) * sign;
	const int macro = macroDac + static_cast<int>(macroMargin * range) * sign;
	const float step = static_cast<float>(macro - infinity) / steps;

	dac_.resize(steps);
	float dac = infinity;
	for (int i = steps - 1; i >= 0; i--, dac += step)
		dac_[i] = static_cast<int>(dac);

	if (dac_[0] == infinity)
		return false;
	sensitivity_ = static_cast<double>(steps) / (dac_[0] - infinity);
	return sensitivity_ > 0;
}

int AfLens::code(int position) const
{
	return 2047 - dac_[std::clamp<int>(position, 0, dac_.size() - 1)];
}

int AfLens::position(double code) const
{
	/* DAC values fall with the position */
	auto it = std::lower_bound(dac_.begin(), dac_.end(), 2047 - code,
				   [](int dac, double v) { return dac > v; });
	if (it == dac_.end())
		return dac_.size() - 1;
	if (it != dac_.begin() && *(it - 1) - (2047 - code) < (2047 - code) - *it)
		--it;
	return it - dac_.begin();
}

/* -----------------------------------------------------------------------------
 * Core
 */

bool AfCore::init(const std::vector<uint8_t> &photo, const std::vector<uint8_t> &video)
{
	if (!photo_.parse(photo) || !video_.parse(video))
		return false;
	reset();
	return true;
}

void AfCore::reset()
{
	AfTuning photo = std::move(photo_), video = std::move(video_);
	*this = AfCore();
	photo_ = std::move(photo);
	video_ = std::move(video);
}

int AfCore::dioptrePosition(const Input &in, double dioptres) const
{
	const AfTuning &t = tuning(in.video);
	/* Stock takes this for less than 0 as well, positionDioptres() needs the way back. */
	if (dioptres == 0)
		return t.infinityPos;
	/* Lens travel from infinity in micrometres */
	auto shift = [&](double d) { return 1e6 / (1000 / in.focal - d) - 1e3 * in.focal; };
	return std::lround(t.hyperfocalPos -
			   t.posPerUm * (shift(dioptres) - shift(1000.0 / t.hyperfocalMm)));
}

double AfCore::positionDioptres(const Input &in, int position) const
{
	const AfTuning &t = tuning(in.video);
	const double focal = 1e3 * in.focal;
	const double hyperfocal = 1e6 / (1000 / in.focal - 1000.0 / t.hyperfocalMm) - focal;
	const double shift = hyperfocal - (position - t.hyperfocalPos) / t.posPerUm;
	return 1000 / in.focal - 1e6 / (focal + shift);
}

int AfCore::clampPosition(int position) const
{
	return std::max(std::min(position, t_->rangeMax), t_->rangeMin);
}

unsigned int AfCore::brightnessBin(float bv) const
{
	unsigned int bin = 0;
	while (bin + 1 < t_->bvBins.size() && bv > t_->bvBins[bin])
		bin++;
	return bin;
}

/* -----------------------------------------------------------------------------
 * What happened in the scene, section 2 and 3
 */

/* All that was seen counts as answered (0x12e148) */
void AfCore::resetTriggers()
{
	changed_ = regionTaken_ = false;
	reasons_ = 0;
	picture_.change = picture_.stable = false;
	motion_.change = motion_.stable = false;
	phase_.change = phase_.stable = false;
	region_.change = region_.stable = false;
	average_ = 0;
	if (t_->pdRing > 1 && ring_.size() != static_cast<size_t>(t_->pdRing)) {
		ring_.assign(t_->pdRing, 0);
		ringCount_ = 0;
	}
}

void AfCore::setStatus(Status status)
{
	if (status == out_.status)
		return;
	out_.status = status;
	if (status == Unknown)
		return;
	resetTriggers();
	if (status == Scanning)
		external_ = false;
	else
		triggerDelay_ = kScanDelay;
}

void AfCore::setState(State state)
{
	if (state == out_.state)
		return;
	out_.state = state;
	if (state == Fine)
		resetTriggers();
}

void AfCore::resetStatus()
{
	if (out_.status != Focused || mode_ == Manual)
		setStatus(Unknown);
	setState(mode_ == Continuous ? Monitor : Inactive);
}

void AfCore::takeRegion(const Input &in, SceneType scene)
{
	previousRegion_ = currentRegion_;
	previousScene_ = scene_;
	currentRegion_ = in.region;
	scene_ = scene;
}

/* Changes of the settings, in the stock order (0x123a58) */
void AfCore::settings(const Input &in)
{
	const AfTuning *tuning = in.video ? &video_ : &photo_;
	const bool first = !t_;
	if (first)
		t_ = tuning;

	if (std::abs(in.zoom - zoom_) > 0.001f) {
		zoom_ = in.zoom;
		picture_.change = picture_.stable = false;
		triggerDelay_ = kZoomDelay;
	}

	if (in.command != command_) {
		command_ = in.command;
		if (command_ == Cancel) {
			external_ = false;
			setState(mode_ == Continuous ? Monitor : Inactive);
			setStatus(out_.status == Scanning ? Unknown : out_.status);
		} else if (command_ == Start) {
			external_ = true;
			startSeen_ = true;
		}
	}

	if (in.mode != mode_) {
		mode_ = in.mode;
		resetTriggers();
		changed_ = mode_ == Continuous && out_.status != Focused;
		resetStatus();
	}

	if (first || tuning != t_) {
		t_ = tuning;
		resetTriggers();
		resetStatus();
	}
}

/* The object centre moved (0x12d26c) */
bool AfCore::regionMoved(const Region &now) const
{
	const Region &was = currentRegion_;
	const int limit = t_->roiCentrePx;
	return std::abs(was.x + was.w / 2 - now.x - now.w / 2) > limit ||
	       std::abs(was.y + was.h / 2 - now.y - now.h / 2) > limit;
}

/* 2.4, 0x12eabc and 0x12d3a4 */
void AfCore::analyzeRegion(const Input &in)
{
	auto automatic = [](RegionType type) { return type == Face ? Default : type; };
	if (in.mode == Continuous && automatic(currentRegion_.type) != automatic(in.region.type)) {
		resetTriggers();
		external_ = true;
		takeRegion_ = true;
	}

	switch (in.region.type) {
	case Default:
		region_.change = currentRegion_.type != Default;
		break;
	case Touch:
		region_.change = currentRegion_.type != Touch || region_.change ||
				 regionMoved(in.region);
		break;
	case Face:
		if (in.face)
			region_.change |= currentRegion_.type != Face;
		else
			region_.change = currentRegion_.type == Face;
		break;
	case Tracked:
		region_.change = (currentRegion_.type != Touch && currentRegion_.type != Tracked) ||
				 region_.change || regionMoved(in.region);
		break;
	}
	region_.valid = region_.stable = true;
}

/* 2.5: exposure, picture change and light level (0x129168, 0x129610) */
void AfCore::analyzePicture(const Input &in)
{
	/* The contrast value uses the light level of the previous frame. */
	if (out_.status != Scanning) {
		rawContrast_ = lightLevel_ == 3 && !(in.afLuma > 12.5f);
		wide_ = in.wide && lightLevel_ >= 2;
	}
	contrast_ = rawContrast_ ? in.contrastRaw : in.contrastNorm;
	/*
	 * In the dim nearly all of the value is photon noise, which goes with the root
	 * of the light. The window gets darker towards near, so divided by the light
	 * the noise grows there and hides the subject.
	 */
	if (wide_)
		contrast_ = std::sqrt(in.contrastRaw * in.contrastNorm);

	lightLevel_ = 0;
	for (float level : t_->lightLevels)
		lightLevel_ += in.light > level;

	if (std::abs(in.aeError) >= t_->aeDeltaMax ||
	    std::abs(in.aeIndex - aeIndex_) >= t_->aeIndexDelta)
		aeCount_ = 0;
	else
		aeCount_++;
	aeIndex_ = in.aeIndex;
	bool settled = in.aeSettled;
	if (aeCount_ > t_->aeStillFrames) {
		aeCount_ = t_->aeStillFrames;
		settled = true;
	}

	picture_.valid = true;
	picture_.change |= in.pictureMatch <= t_->zmnccChange;
	picture_.stable = settled && in.pictureMatch >= t_->zmnccStable;
}

/* 2.2, 0x12bce8 */
void AfCore::analyzePhase(const Input &in)
{
	confident_ = defocused_ = false;
	consistent_ = true;
	normConf_ = 0;
	int delta = 0;

	if (in.phase) {
		std::array<float, 10> row = t_->pdGainRows.front();
		for (unsigned int c = 1; c < row.size(); c++) {
			std::vector<AfTuning::Row> column;
			for (const auto &r : t_->pdGainRows)
				column.emplace_back(r[0], r[c]);
			row[c] = interpolate(column, in.gain);
		}
		noiseScale_ = row[3];
		posScale_ = interpolate(t_->pdPosScale, in.position);
		const unsigned int c = scene_ == SceneTouch ? 4 : scene_ == SceneFace ? 6 : 1;
		const float lo = row[c], hi = row[c + 1];

		const int conf = in.confidence;
		if (hi > lo && conf > lo)
			normConf_ = (std::min<float>(conf, hi) - lo) / (hi - lo);
		const int low = lo, high = hi;
		if (conf > low)
			confidentCount_ = std::min(confidentCount_ + 1, kConfident);
		if (conf < low)
			confidentCount_ = 0;
		else if (conf > high)
			confidentCount_ = kConfident;
		else
			confidentCount_ = std::min(confidentCount_, kConfident) + 1;
		confident_ = confidentCount_ >= kConfident;

		delta = static_cast<float>(in.sensitivity) * (in.defocus + t_->pdOffset);
		if (t_->pdFilter) {
			if (!filterSet_)
				filtered_ = in.position;
			filterSet_ = true;
			if (conf > lo)
				filtered_ = t_->pdFilterGain *
						    (in.position + delta - filtered_) + filtered_;
			delta = filtered_ - in.position;
		}

		/* A reading right after a large move does not enter the average. */
		const bool moved = !t_->bracket &&
				   std::abs(in.position - phasePosition_) >= t_->bracketMin;
		phasePosition_ = in.position;
		if (confident_ && !moved) {
			ring_[ringCount_ % ring_.size()] = in.position + delta;
			ringCount_++;
		}
		const int used = std::min<size_t>(ringCount_, ring_.size());
		average_ = used ? std::accumulate(ring_.begin(), ring_.end(), 0) / used : 0;

		analyzeDefocus(in, delta);
	}

	/* The core takes the commanded position for the one the statistics saw (6). */
	target_ = in.position + delta;

	const bool atEnd = (in.position == t_->rangeMin && delta < 0) ||
			   (in.position == t_->rangeMax && delta > 0);
	/* To the trigger, phase without confidence is no phase. */
	phase_ = { confident_, defocused_ && !atEnd, consistent_ };
}

/* Steady and out of focus (0x12ada4) */
void AfCore::analyzeDefocus(const Input &in, int delta)
{
	const float scale = std::max(noiseScale_, posScale_);
	const bool still = motionLevel_ == 0 && scene_ == SceneFace;
	defocusLimit_ = scale * (still ? t_->pdDefocusThrStill : t_->pdDefocusThr);

	const auto [min, max] = std::minmax_element(ring_.begin(), ring_.end());
	if (*max - *min <= static_cast<int>(scale * t_->pdRangeLimit))
		stableMs_ += in.fps > 0 ? 1000 / in.fps : 33.333332f;
	else
		stableMs_ = 0;
	consistent_ = confident_ &&
		      stableMs_ > (motionLevel_ ? t_->pdStableMsMove : t_->pdStableMs);

	delta = std::abs(delta);
	defocusCount_ = confident_ && delta > defocusLimit_ ? defocusCount_ + 1 : 0;
	largeCount_ = confident_ && in.video && scene_ == SceneFace && delta > t_->pdDefocusLarge
			      ? largeCount_ + 1 : 0;
	int extra = in.afLuma <= 30 ? 2 : in.afLuma <= 55 ? 1 : 0;
	extra += static_cast<float>(currentRegion_.w) / in.width <= 0.06f;
	extra += in.gain >= 100;
	defocused_ = confident_ && consistent_ &&
		     (defocusCount_ > t_->pdCount + extra || largeCount_ > t_->pdCountLarge);
}

/* 2.5, 0x12a5d8 and 0x12a968 */
void AfCore::analyzeMotion(const Input &in)
{
	motionLevel_ = 0;
	for (float level : t_->motionLevels)
		motionLevel_ += in.gyro > level;

	moveCount_ = in.gyro >= t_->gyroMove ? moveCount_ + 1 : 0;
	stillCount_ = in.gyro <= t_->gyroStill ? stillCount_ + 1 : 0;
	motion_.valid = true;
	motion_.change |= moveCount_ >= t_->moveFrames;
	motion_.stable = stillCount_ >= t_->stillFrames;
}

/* 3.1: did something change since the last scan (0x12f948) */
void AfCore::sceneChange(const Input &in)
{
	if (triggerDelay_ > 0) {
		changed_ = false;
		return;
	}

	/* Steady phase that is in focus: nothing else moves the lens in a video. */
	bool passive = true, active = true;
	if (in.video && t_->pdEnable && phase_.valid && phase_.stable && !phase_.change) {
		if (picture_.change && picture_.stable)
			picture_.change = picture_.stable = false;
		passive = false;
	}
	if (out_.status == Scanning) {
		const bool contrast = out_.state == Fine || out_.search == Contrast;
		const bool again = region_.change || (contrast && motion_.change);
		if (!again && !external_)
			passive = active = false;
	}

	const unsigned int reasons = (passive && picture_.change ? ReasonPicture : 0) |
				     (passive && motion_.change ? ReasonMotion : 0) |
				     (active && phase_.valid && phase_.change ? ReasonPhase : 0) |
				     (active && region_.change ? ReasonRegion : 0);
	reasons_ |= reasons;
	changed_ |= reasons || external_ || out_.status == Unknown;
}

/* 3.1: is it a good time to scan (0x12ff70) */
bool AfCore::sceneStable(const Input &in) const
{
	const bool scanning = out_.status == Scanning;
	const bool phaseSteady = phase_.valid && phase_.stable;
	bool phaseCounts = true, regionCounts = true;

	/* Steady phase out of focus does not wait for exposure or the hand. */
	bool forced = false;
	if (t_->pdEnable && phaseSteady && phase_.change && !region_.change && !scanning)
		forced = true, regionCounts = false;
	if (in.mode == Continuous && region_.change && region_.stable) {
		if (t_->pdEnable && phase_.valid)
			forced = true;
		else
			phaseCounts = false;
	}
	if (motion_.change && phase_.valid && !scanning)
		forced = true;
	const bool still = forced || (external_ && phaseSteady);

	return (forced || !picture_.valid || picture_.stable) &&
	       (still || !motion_.valid || motion_.stable) &&
	       (!phaseCounts || !phase_.valid || phase_.stable) &&
	       (!regionCounts || region_.stable);
}

void AfCore::analyze(const Input &in)
{
	takeRegion_ = false;
	analyzeRegion(in);
	analyzePicture(in);
	/* Phase still sees the motion level of the previous frame. */
	analyzePhase(in);
	analyzeMotion(in);
	sceneChange(in);

	out_.changed = changed_;
	out_.stable = sceneStable(in);
	out_.trigger = changed_ && out_.stable;
	if (command_ == Lock || in.mode == Manual || (in.mode == OneShot && !external_)) {
		out_.trigger = false;
		external_ = false;
	}
	if (triggerDelay_ > 0)
		triggerDelay_--;

	if (out_.trigger && !regionTaken_)
		takeRegion_ = regionTaken_ = true;
	/* A tracked object takes its window along (0x12ee10) */
	const bool phaseScan = out_.status == Scanning && out_.search == Phase && out_.state == Coarse;
	if ((currentRegion_.type == Tracked || (currentRegion_.type == Face && in.region.type == Face && in.face)) &&
	    (out_.state == Monitor || phaseScan))
		takeRegion_ = true;

	/* How still a face stands: its height over five frames (0x140fac) */
	if (in.region.type == Face) {
		faceHeight_[faceFrames_++ % faceHeight_.size()] = in.region.h;
	} else {
		faceFrames_ = 0;
	}
}

/* -----------------------------------------------------------------------------
 * The focus finder, section 4 (0x131ce0)
 */

AfCore::Output AfCore::process(const Input &in)
{
	const bool modeChanged = in.mode != mode_;
	settings(in);
	analyze(in);
	if (out_.status != Scanning && changed_)
		setStatus(Unknown);
	if (takeRegion_) {
		SceneType scene = lightLevel_ >= 2 ? SceneDark : SceneDefault;
		if (in.region.type == Face)
			scene = SceneFace;
		else if (in.region.type != Default)
			scene = SceneTouch;
		takeRegion(in, scene);
	}

	out_.position = in.mode == Manual ? clampPosition(in.manual) : in.position;
	out_.completed = out_.reconfigure = false;
	pending_ |= out_.trigger;
	const bool wasPending = pending_;

	if (resting_)
		resting_ = false;
	else if (in.mode != Manual && (out_.status == Scanning || pending_))
		find(in);

	/* The exposure the running scan began with (0x1201bc) */
	out_.holdExposure = out_.state == Coarse || out_.state == Fine || wasPending;
	if (!out_.holdExposure || out_.reconfigure)
		scanExposure_ = in.exposure * in.gain;

	out_.target = target_;
	out_.confidence = normConf_;
	out_.confident = confident_;
	out_.consistent = consistent_;
	out_.lightLevel = lightLevel_;
	out_.contrast = contrast_;
	out_.light = in.contrastNorm > 0 ? in.contrastRaw / in.contrastNorm : 0;
	out_.luma = in.afLuma;
	out_.raw = rawContrast_;
	/* 0x134b90: the size of the window is chosen when it is set, not per frame */
	if (takeRegion_ || out_.reconfigure || modeChanged) {
		out_.region = currentRegion_;
		out_.dark = currentRegion_.type == Touch || currentRegion_.type == Tracked
				    ? lightLevel_ >= 2 : scene_ == SceneDark;
	}
	return out_;
}

/* Another statistics window or filter: its first values come some frames later */
void AfCore::reconfigure(Search search)
{
	out_.search = search;
	out_.reconfigure = true;
	skip_ = 0;
}

void AfCore::startCoarse(const Input &in)
{
	/* Phase if it can be trusted, else contrast (0x130f1c) */
	if (confident_) {
		out_.search = Phase;
		startPhase(in);
	} else {
		out_.search = Contrast;
		startContrast(in);
	}
}

/* True if a scan may start on this frame */
bool AfCore::ready(const Input &in)
{
	hardware_ |= scene_ != previousScene_ || !(currentRegion_ == previousRegion_);

	const bool contrast = out_.search == Contrast;
	if (hardware_) {
		if (skip_ < in.delay - 1) {
			if (skip_ == 1 && !contrast && t_->pdEnable) {
				if (confident_)
					return true;
				reconfigure(Contrast);
			}
			skip_++;
			return false;
		}
	}
	if (!confident_ && !contrast) {
		hardware_ = true;
		reconfigure(Contrast);
		skip_++;
		return false;
	}
	return true;
}

void AfCore::find(const Input &in)
{
	const bool wasScanning = out_.status == Scanning;
	State state = out_.state;
	Status status = out_.status;

	if (pending_) {
		if (!ready(in))
			return;
		hardware_ = false;
		skip_ = 0;
		switchCount_ = 0;
		switchWait_ = false;
		out_.reason = reasons_ | (startSeen_ ? ReasonStart : 0);
		if (!out_.reason)
			out_.reason = ReasonMode;
		if (wasScanning) {
			/* Triggered again during a scan: start over */
			state = in.mode != OneShot ? Monitor : Inactive;
			resetTriggers();
			external_ = false;
		}
		startSeen_ = pending_ = fine_ = false;
	}

	Step step = { in.position, state, status, false };
	if (!fine_) {
		if (state != Coarse)
			startCoarse(in);
		switchSearch(in);

		if (switchWait_ && skip_ < in.delay - 1) {
			skip_++;
		} else {
			switchWait_ = false;
			step = out_.search == Phase ? continuePhase(in) : continueContrast(in);
			if (step.found && t_->fineEnable && (out_.search == Contrast || fineAfter_)) {
				fine_ = true;
				if (out_.search == Contrast) {
					hardware_ = true;
					reconfigure(FineScan);
				} else if (!wasScanning) {
					state = Coarse;
					status = Scanning;
					hardware_ = true;
					skip_ = 0;
				} else {
					const float now = in.exposure * in.gain;
					if (now > 0 && scanExposure_ > 0 &&
					    std::max(now, scanExposure_) /
							    std::min(now, scanExposure_) > 1.3f) {
						hardware_ = true;
						reconfigure(FineScan);
					}
				}
				out_.search = FineScan;
			}
		}
	}

	if (fine_) {
		if (hardware_ && skip_ < in.delay - 1) {
			skip_++;
			step = { in.position, state, status, false };
		} else if (state == Fine) {
			step = continueFine(in);
		} else {
			hardware_ = false;
			skip_ = 0;
			step = startFine(in);
		}
	}

	int position = step.position;
	const int move = position - in.position;
	if (t_->bracket) {
		if (std::abs(move) >= t_->bracketMin)
			position = in.position + std::copysign(t_->bracketStep, move);
	} else {
		/* One frame of rest after a large move */
		resting_ = std::abs(move) >= t_->bracketMin;
	}
	out_.completed = status == Scanning &&
			 (step.status == Focused || step.status == NotFocused);

	/* Section 5: the torch goes off during a scan, keep what is known */
	torch_ |= in.torch;
	if (torch_ && step.status != Scanning) {
		torch_ = false;
	} else if (torch_ && !in.torch) {
		torch_ = false;
		step.status = Focused;
		step.state = in.mode == Continuous ? Monitor : Inactive;
		if (!confident_)
			position = out_.search == Contrast ? dioptrePosition(in, kTorchOffDioptres)
							   : in.position;
	}

	out_.position = clampPosition(position);
	setState(step.state);
	setStatus(step.status);
}

/* Phase got lost or came back during a coarse scan: use the other way once */
void AfCore::switchSearch(const Input &in)
{
	if (!t_->switchEnable || switchCount_)
		return;

	if (out_.search == Phase) {
		if (confident_ || !picture_.valid || !picture_.stable || !motion_.valid ||
		    !motion_.stable) {
			lostCount_ = 0;
		} else if (++lostCount_ > kPhaseLostFrames) {
			startCoarse(in);
			switchCount_++;
			switchWait_ = true;
			reconfigure(Contrast);
		}
	} else if (out_.search == Contrast) {
		if (!confident_ || !t_->pdEnable) {
			foundCount_ = 0;
		} else if (++foundCount_ >= kPhaseFoundFrames) {
			startCoarse(in);
			switchCount_++;
			out_.reconfigure = true;
		}
	}
}

/* -----------------------------------------------------------------------------
 * Phase scan, 4.1
 */

/* 0x13f3ec */
void AfCore::startPhase(const Input &in)
{
	phaseStart_ = true;
	noConfidence_ = vcmHold_ = phaseWait_ = 0;
	fineAfter_ = false;

	start_ = in.position;
	const int rest = clampPosition(target_) - in.position;
	if (std::abs(rest) > 4 * phaseDone_)
		start_ = clampPosition(in.position + static_cast<int>(rate(rest) * rest));
}

float AfCore::rate(int rest) const
{
	return interpolate(t_->pdRate, std::abs(rest));
}

/* 0x13f8d8 */
AfCore::Step AfCore::continuePhase(const Input &in)
{
	const int rest = clampPosition(target_) - in.position;
	const int far = clampPosition(average_) - in.position;
	int step = rate(far) * far;

	if (normConf_ > 0) {
		noConfidence_ = 0;
	} else if (noConfidence_ < kNoConfidenceFrames) {
		noConfidence_++;
		step = 0;
	}
	/* The face of the last scan is gone: wait */
	if (scene_ == SceneFace && !(in.region.type == Face && in.face))
		step = 0;

	if (!confident_ || normConf_ <= 0) {
		if (noConfidence_ >= kNoConfidenceFrames)
			return { t_->hyperfocalPos, Monitor, NotFocused, false };
		return { in.position, Coarse, Scanning, false };
	}

	return landPhase(in, rest, in.position + step);
}

/* 0x13fed0 and 0x1408ac */
AfCore::Step AfCore::landPhase(const Input &in, int rest, int next)
{
	phaseDone_ = t_->pdDone;
	const int target = clampPosition(in.position + rest);
	const bool atEnd = (in.position == t_->rangeMin && rest <= 0 && next <= in.position) ||
			   (in.position == t_->rangeMax && rest >= 0 && next >= in.position);
	const bool inRange = !phaseStart_ && (atEnd || std::abs(rest) <= phaseDone_);
	const bool still = motion_.stable || !motion_.valid;
	const bool moving = in.gyro > t_->gyroScanMax / 10;

	bool found = std::abs(rest) <= phaseDone_;
	fineAfter_ = t_->fineEnable &&
		     (in.confidence <= t_->pdFineConf || (moving && !consistent_));
	if (fineAfter_) {
		const float scale = std::max({ noiseScale_, posScale_, 1.0f });
		fineStepSize_ = scale * t_->fineStep + 0.5f;
		fineNear_ = std::max(target - t_->fineCount * fineStepSize_, t_->rangeMin);
		fineFar_ = std::min(target + t_->fineCount * fineStepSize_, t_->rangeMax);
		/* The next step lands in the range of the fine scan */
		const int landing = clampPosition(next);
		found |= landing >= fineNear_ && landing <= fineFar_;
	}
	found &= still;

	bool done = inRange && std::abs(target - in.position) <= t_->pdFinalMoveMax && still;
	if (t_->vcmWait) {
		vcmHold_ = done && in.vcmStd >= t_->vcmStdMax ? vcmHold_ + 1 : 0;
		if (vcmHold_ < t_->vcmHoldMax)
			done &= in.vcmStd < t_->vcmStdMax;
	}
	if (moving)
		done &= consistent_;
	if (in.video && in.region.type == Face && t_->pdEnable)
		found &= faceStill();

	if (fineAfter_) {
		found &= picture_.stable;
		done &= picture_.stable;
	}
	if (fineAfter_ && moving && (done || found)) {
		if (consistent_ && t_->pdEnable) {
			fineAfter_ = false;
		} else if (phaseWait_ < kInconsistentFrames) {
			phaseWait_++;
			done = found = false;
		}
	} else {
		phaseWait_ = 0;
	}

	Step step = { clampPosition(next), Coarse, Scanning, found };
	if (phaseStart_)
		step.position = start_;
	else if (inRange)
		step.position = target;
	phaseStart_ = false;
	if (done && found) {
		step.status = Focused;
		step.state = in.mode == OneShot ? Inactive : Monitor;
	}
	return step;
}

bool AfCore::faceStill() const
{
	const float n = faceHeight_.size();
	if (faceFrames_ < faceHeight_.size())
		return false;
	const float mean = std::accumulate(faceHeight_.begin(), faceHeight_.end(), 0.0f) / n;
	float square = 0;
	for (int h : faceHeight_)
		square += (h - mean) * (h - mean);
	return std::sqrt(square / (n - 1)) < 2;
}

/* -----------------------------------------------------------------------------
 * Contrast scan, 4.2 and 4.3
 */

int AfCore::coarseStep(const Input &in, int position) const
{
	const auto &steps = t_->cdafStep[(in.mode == OneShot ? 2 : 0) + (lightLevel_ >= 2)];
	std::vector<AfTuning::Row> rows;
	for (unsigned int i = 0; i < steps.size(); i++)
		rows.emplace_back(t_->cdafStepPos[i], steps[i]);
	return interpolate(rows, position);
}

/* 0x137a00 */
void AfCore::startContrast(const Input &in)
{
	samples_.clear();
	landing_.reset();
	/*
	 * Not stock's: how dark it is now decides, and the search in the dim gets the
	 * window for weak light. In the first session of a camera the region is taken
	 * while the exposure still grows.
	 */
	wide_ = in.wide && lightLevel_ >= 2;
	if (wide_ && scene_ == SceneDefault)
		scene_ = SceneDark;
	out_.dark |= wide_ && scene_ != SceneFace;
	if (wide_)
		rawContrast_ = lightLevel_ == 3 && !(in.afLuma > 12.5f);
	peakHint_ = false;
	turning_ = true;
	reversals_ = 0;
	points_ = 0;
	low_ = sinceTop_ = 1e12f;
	high_ = 0;
	ratio_ = 1;
	reference_ = in.position;
	direction_ = in.position <= t_->dirPivot ? 1 : -1;

	/* Half a step the other way first gives the slope. */
	halfStep_ = coarseStep(in, in.position) / 2;
	const int test = in.position - direction_ * halfStep_;
	testStep_ = in.gyro <= t_->gyroMove && test > t_->rangeMin && test < t_->rangeMax;
	start_ = testStep_ ? test : in.position;
	/*
	 * In a dark photo stock searches with contrast values made in software,
	 * and when they do not come goes on as here, but its first full step is
	 * already out: the start is not a sample (0x13b1e4).
	 */
	if (!testStep_ && t_->swfvEnable && lightLevel_ == 3)
		start_ = in.position + direction_ * coarseStep(in, in.position);
}

AfCore::Trend AfCore::trend(float value, float before, unsigned int bin) const
{
	const float ratio = before > 0 ? value / before : 1;
	return ratio >= t_->upRatio[bin] ? Up : ratio <= t_->downRatio[bin] ? Down : Level;
}

/* What the contrast curve says after a new sample (0x1392f0) */
AfCore::Curve AfCore::analyzeCurve(unsigned int bin)
{
	const size_t n = samples_.size();
	auto value = [&](size_t back) { return n > back ? samples_[n - 1 - back].value : 0.0f; };
	const float now = value(0), before = value(1);

	const float ratio = before > 0 ? now / before : 1;
	const float both = ratio_ * ratio;
	ratio_ = ratio;
	low_ = std::min(low_, now);
	if (now > high_)
		high_ = sinceTop_ = now;
	else
		sinceTop_ = std::min(sinceTop_, now);

	Curve curve = Go;
	if (points_ == 2) {
		const Trend t = trend(now, before, bin);
		if (t == Down && ratio < t_->reverseDrop[bin])
			curve = Turn;
		else if (t == Up && 1 / ratio <= t_->peakDrop[bin])
			peakHint_ = true;
	} else if (points_ > 2) {
		const Trend first = trend(before, value(2), bin), last = trend(now, before, bin);
		if (first == Up ? last != Down : first == Level && last == Up) {
			/* Climbing */
			if (std::min(1 / both, 1 / ratio) <= t_->peakDrop[bin])
				peakHint_ = true;
		} else if (first == Up && last == Down) {
			if (ratio < t_->peakDrop[bin] || peakHint_)
				curve = Peak;
			else
				peakHint_ = true;
		} else if (first == Down ? last != Up : last == Down) {
			/* Falling */
			const float total = high_ > 0 ? low_ / high_ : 1;
			const float local = high_ > 0 ? sinceTop_ / high_ : 1;
			if (peakHint_)
				curve = local < t_->totalDrop[bin] || ratio < t_->peakDrop[bin] ? Peak : Go;
			else
				curve = total < t_->totalDrop[bin] || ratio < t_->totalDrop[bin] ? Turn : Go;
		}
	}
	if (curve != Go)
		return curve;

	const bool atMin = samples_.back().position == t_->rangeMin && direction_ < 0;
	const bool atMax = samples_.back().position == t_->rangeMax && direction_ > 0;
	if (!atMin && !atMax)
		return Go;
	const float span = high_ / low_;
	curve = Turn;
	if ((now == high_ && span >= t_->minContrast[bin]) || span >= kRangeEndContrast)
		curve = Peak;
	if ((atMin ? reference_ > t_->dirPivot : reference_ < t_->dirPivot) &&
	    span < t_->minContrast[bin])
		curve = Flat;
	return curve;
}

/* 0x138700 */
AfCore::Step AfCore::continueContrast(const Input &in)
{
	Step out = { in.position, Coarse, Scanning, false };
	/* Blurred by movement: measure again */
	if (in.gyro > 2 * t_->gyroScanMax)
		return out;

	if (!points_) {
		points_ = 1;
		out.position = start_;
		return out;
	}

	if (wide_)
		return continueWide(in);

	const int step = coarseStep(in, in.position);
	const int before = samples_.empty() ? in.seen.value_or(0) : samples_.back().position;
	samples_.push_back({ in.seen.value_or(in.position), contrast_ });
	/* Until the picture shows the lens well on its way, the scan has not begun. */
	turning_ &= in.seen && (*in.seen - before) * direction_ <= halfStep_ / 2;
	if (turning_) {
		points_ = 2;
		low_ = high_ = sinceTop_ = contrast_;
		out.position = in.position + direction_ * (testStep_ ? halfStep_ : step);
		testStep_ = false;
		return out;
	}
	const unsigned int bin = brightnessBin(in.bv);
	Curve curve = analyzeCurve(bin);
	const bool flat = high_ / low_ < t_->minContrast[bin] && points_ >= kMinContrastSamples;

	if (curve == Turn && reversals_ < 2) {
		reversals_++;
		direction_ = -direction_;
		reference_ = in.position;
		out.position = in.position + direction_ * step;
		peakHint_ = false;
		turning_ = true;
		low_ = high_ = sinceTop_ = samples_.back().value;
		points_ = 2;
		return out;
	}
	points_++;
	if (curve == Go) {
		out.position = in.position + direction_ * (testStep_ ? halfStep_ : step);
		testStep_ = false;
		return out;
	}

	out.position = contrastPeak(in.seen.has_value());
	out.state = Inactive;
	if (curve == Flat || flat) {
		/* 4.3: nothing to focus on. No retry until something changes. */
		if (in.gravityZ < kSkyGravity && curve != Peak)
			out.position = t_->hyperfocalPos;
		out.status = NotFocused;
		return out;
	}
	out.status = Focused;
	out.found = true;

	/* 4.4: half a coarse step on each side */
	const int half = coarseStep(in, out.position) / 2;
	fineNear_ = std::max(out.position - half, t_->rangeMin);
	fineFar_ = std::min(out.position + half, t_->rangeMax);
	fineStepSize_ = std::max(t_->fineStep, (fineFar_ - fineNear_) / t_->fineCount);
	return out;
}

/*
 * The search in the dim, not stock's. What the subject adds there is less than the
 * limits of analyzeCurve(), so stock often turns nowhere and ends at an end of the
 * range. Here all samples count: on to the end of the range, then from the start to
 * the other end, until their smoothed curve has a top that falls to both sides.
 * No fine scan, single samples are too noisy for it.
 */
AfCore::Step AfCore::continueWide(const Input &in)
{
	if (landing_)
		return landWide(in);

	/* The noise goes with the exposure time, one curve is of one time. */
	if (!samples_.empty() && std::abs(in.exposure - sampleTime_) > 0.05f * sampleTime_)
		samples_.clear();
	if (samples_.empty())
		sampleTime_ = in.exposure;

	Step out = { in.position, Coarse, Scanning, false };
	samples_.push_back({ in.seen.value_or(in.position), contrast_,
			     in.contrastNorm > 0 ? static_cast<float>(in.contrastRaw / in.contrastNorm)
						 : 0 });
	points_++;

	const auto [first, last] = std::minmax_element(samples_.begin(), samples_.end(),
		[](const Sample &a, const Sample &b) { return a.position < b.position; });
	const int near = first->position, far = last->position;
	std::vector<float> curve;
	for (int position = near; position <= far; position++) {
		float sum = 0, weights = 0;
		for (const Sample &sample : samples_) {
			const float distance = (sample.position - position) / kWideSmooth;
			const float weight = std::exp(-distance * distance / 2);
			sum += weight * sample.value;
			weights += weight;
		}
		curve.push_back(sum / weights);
	}
	const auto top = std::max_element(curve.begin(), curve.end());
	const Bump bump = fitBump(near, far);

	bool found = samples_.size() >= kMinWideSamples && bump.height >= kWideLeast &&
		     bump.sure >= (rawContrast_ ? kWideSureDark : kWideSure) &&
		     bump.position >= near + kWideInside &&
		     bump.position <= far - kWideInside;
	if (!found && points_ < kWideFrames) {
		/* The lens may stop just short of an end. */
		const bool nearSeen = near < t_->rangeMin + kWideSmooth / 2;
		const bool farSeen = far > t_->rangeMax - kWideSmooth / 2;
		int from = in.position;
		if (nearSeen && direction_ < 0 && !farSeen) {
			from = far;
			direction_ = 1;
		} else if (farSeen && direction_ > 0 && !nearSeen) {
			from = near;
			direction_ = -1;
		}
		if (!nearSeen || !farSeen) {
			out.position = clampPosition(from + direction_ * coarseStep(in, from));
			return out;
		}
	}

	/* In the dark the top of the curve is the luckiest sample, the fit knows better. */
	out.position = clampPosition(rawContrast_ ? bump.position : near + (top - curve.begin()));
	/*
	 * All was seen. In the dark a rise towards near says nothing: the noise of the
	 * sensor does not go with the root of the light, and the window gets darker there.
	 * A rise that may as well go on past the far end is no place to focus on either.
	 */
	found |= bump.height >= kWideLeast && bump.sure >= kWideEnd &&
		 !(rawContrast_ && (bump.position < near + kWideInside || bump.open));
	out.state = Inactive;
	out.status = found ? Focused : NotFocused;
	/*
	 * Without a subject the top of the curve is chance, or near as the window gets
	 * darker there. Far is the least wrong then, however the camera is held.
	 */
	if (!found)
		out.position = t_->hyperfocalPos;
	landing_ = out;
	return landWide(in);
}

/*
 * The least squares fit of a subject to the samples of the search in the dim. In the
 * dark the noise goes with more than the root of the light, and the picture gets
 * brighter during the search, after the change of the exposure at its start. Only what
 * the light does not explain is a subject there.
 */
AfCore::Bump AfCore::fitBump(int near, int far) const
{
	Bump best = {};
	const double n = samples_.size();
	const double none = std::numeric_limits<double>::infinity();
	double least = none, rest = none;
	double light = 0, lights = 0, lit = 0, all = 0;
	for (const Sample &sample : samples_) {
		light += sample.light / n;
		all += sample.value / n;
	}
	for (const Sample &sample : samples_) {
		lights += (sample.light - light) * (sample.light - light);
		lit += (sample.light - light) * (sample.value - all);
	}
	const bool shaded = rawContrast_ && lights > 1e-9 * n * light * light;
	const double free = n - (shaded ? 4 : 3);
	for (int top = near; top <= far; top += 4) {
		double shape = 0, value = 0, shapes = 0, values = 0, both = 0, shade = 0;
		for (const Sample &sample : samples_) {
			const double e = (sample.position - top) / kWideHalf;
			const double s = 1 / (1 + e * e);
			shape += s;
			value += sample.value;
			shapes += s * s;
			values += static_cast<double>(sample.value) * sample.value;
			both += s * sample.value;
			shade += s * (sample.light - light);
		}
		shapes -= shape * shape / n;
		both -= shape * value / n;
		values -= value * value / n;
		if (shaded) {
			shapes -= shade * shade / lights;
			both -= shade * lit / lights;
			values -= lit * lit / lights;
		}
		rest = free <= 0 || shapes < 1e-6 || both <= 0 ? none :
			std::max(values - both * both / shapes, 1e-9 * values);
		if (rest >= least)
			continue;
		least = rest;
		best = { top, static_cast<float>(both / shapes * n / value),
			 static_cast<float>(both / std::sqrt(shapes * rest / free)), false };
	}
	/* The end of the range fits as well, but for twice the error. */
	best.open = rest < least * (1 + 4 / free);
	return best;
}

/* In a video find() cuts a large move into small ones: the search ends with the last. */
AfCore::Step AfCore::landWide(const Input &in) const
{
	if (t_->bracket && std::abs(landing_->position - in.position) >= t_->bracketMin)
		return { landing_->position, Coarse, Scanning, false };
	return *landing_;
}

/* The top of a parabola through three samples (0x1277ec) */
std::optional<int> AfCore::fitPeak(const Sample *s)
{
	const int x1 = s[0].position, x2 = s[1].position, x3 = s[2].position;
	const float f1 = s[0].value, f2 = s[1].value, f3 = s[2].value;
	if (f1 <= 0 || f2 <= 0 || f3 <= 0 || x1 == x2 || x2 == x3 || x1 == x3 ||
	    f1 > f2 || f3 > f2)
		return {};
	const float a = ((f3 - f1) * (x2 - x1) - (f2 - f1) * (x3 - x1)) /
			static_cast<float>((x3 - x1) * (x2 - x1) * (x3 - x2));
	if (a > 0)
		return {};
	const float b = (f2 - f1) / (x2 - x1) - a * (x1 + x2);
	/* Three equal samples give no number; stock converts that to 0. */
	const float top = -b / (a + a);
	return std::isnan(top) ? 0 : std::lround(std::clamp(top, -1e9f, 1e9f));
}

/*
 * The best sample of the whole scan, the first of equal ones (0x13839c). Where the
 * lens was \a seen to turn, its neighbours may be on the same side: no parabola.
 */
int AfCore::contrastPeak(bool seen) const
{
	const size_t n = samples_.size();
	const size_t first = n > kHistory ? n - kHistory : 0;
	size_t best = first;
	for (size_t i = first; i < n; i++) {
		if (samples_[i].value > samples_[best].value)
			best = i;
	}
	const int position = samples_[best].position;
	if (best > first && best + 1 < n &&
	    (!seen || (samples_[best - 1].position < position) ==
			      (position < samples_[best + 1].position))) {
		if (std::optional<int> top = fitPeak(&samples_[best - 1]))
			return *top;
	}
	return position;
}

/* -----------------------------------------------------------------------------
 * Fine scan, 4.4
 */

/* 0x127d90 */
AfCore::Step AfCore::startFine(const Input &in)
{
	samples_.clear();
	fineExtended_ = 0;
	best_ = { in.position, 0 };
	bestIndex_ = 0;

	fineDirection_ = in.position * 2 < fineNear_ + fineFar_ ? 1 : -1;
	start_ = fineDirection_ > 0 ? fineNear_ : fineFar_;
	if (in.video && in.position >= fineNear_ && in.position <= fineFar_)
		start_ = in.position;
	return { start_, Fine, Scanning, false };
}

/* 0x1283b8 */
AfCore::Step AfCore::continueFine(const Input &in)
{
	Step out = { in.position, Fine, Scanning, false };
	if (in.gyro > t_->gyroScanMax)
		return out;

	const int index = samples_.size();
	samples_.push_back({ in.position, contrast_ });
	if (contrast_ > best_.value) {
		best_ = samples_.back();
		bestIndex_ = index;
	}
	const State ended = in.mode == OneShot ? Inactive : Monitor;

	if (static_cast<int>(contrast_) == 0) {
		int position = t_->hyperfocalPos;
		if (confident_ && t_->pdEnable)
			position = target_;
		else if (lightLevel_ >= 2)
			position = dioptrePosition(in, kNoContrastDioptres);
		return { position, ended, NotFocused, false };
	}

	const int next = in.position + fineDirection_ * fineStepSize_;
	const bool end = fineDirection_ > 0 ? next > fineFar_ : next < fineNear_;
	const bool fallen = best_.value > contrast_ &&
			    (best_.value - contrast_) / best_.value > t_->fineDrop;
	out.position = next;
	if (!fallen && !end)
		return out;

	/* The best sample is at an end of the range: look further */
	const bool atFirst = bestIndex_ == 0, atLast = !atFirst && bestIndex_ == index;
	const bool rangeEnd = in.position == (fineDirection_ > 0 ? t_->rangeMax : t_->rangeMin);
	const int width = t_->fineStep * t_->fineCount;
	int peak = best_.position;
	if (!t_->fineOver || !(atFirst || atLast)) {
		if (!atFirst && !atLast && index >= 2 && index > bestIndex_) {
			std::optional<int> top = fitPeak(&samples_[bestIndex_ - 1]);
			if (top && *top >= t_->rangeMin && *top <= t_->rangeMax)
				peak = *top;
		}
	} else if (fineExtended_ < t_->fineExtMax && !rangeEnd && (!fallen || atLast)) {
		fineExtended_++;
		if (fineDirection_ > 0)
			fineFar_ = std::min(fineFar_ + width, t_->rangeMax);
		else
			fineNear_ = std::max(fineNear_ - width, t_->rangeMin);
		return out;
	} else if (fineExtended_ < t_->fineExtMax && !rangeEnd) {
		/* Falls from the first sample on: turn around and look there */
		fineExtended_++;
		out.position = clampPosition(peak + fineDirection_ * t_->fineStep * t_->fineExtStart);
		fineDirection_ = -fineDirection_;
		if (fineDirection_ > 0) {
			fineNear_ = out.position;
			fineFar_ = std::min(out.position + 2 * width, t_->rangeMax);
		} else {
			fineFar_ = out.position;
			fineNear_ = std::max(out.position - 2 * width, t_->rangeMin);
		}
		/* The first sample stays in the list, but is not the best any more. */
		best_ = { -1, 0 };
		bestIndex_ = -1;
		samples_.resize(1);
		return out;
	}

	/* 4.4: certain phase overrules the contrast peak */
	if (confident_ && consistent_ && t_->pdEnable &&
	    std::abs(target_ - peak) > static_cast<int>(defocusLimit_))
		peak = target_;
	return { peak, ended, Focused, false };
}

/* -----------------------------------------------------------------------------
 * Window and picture change
 */

std::array<int, 4> AfCore::window(const AfTuning &tuning, const Region &region,
				  int width, int height, bool dark)
{
	int x = region.x, y = region.y, w = region.w, h = region.h;

	if (region.type == Touch || region.type == Tracked) {
		/*
		 * A square, or as wide as a region of more than half the frame, moved
		 * in from the right and the bottom edge (0x134b90, 0x1350d0).
		 * Non-stock: at the left and the top the window stops at the edge.
		 * In stock its place wraps around there, to the opposite edge.
		 */
		h = width * tuning.roiOther[dark ? 8 : 6];
		if (region.w * 2 <= width)
			w = h;
		x = std::max(region.x + region.w / 2 - w / 2, 0);
		y = std::max(region.y + region.h / 2 - h / 2, 0);
		if (x + w > width)
			x = std::max(width - w - 1, 0);
		if (y + h > height - 32)
			y = std::max(height - h - 33, 0);
	} else if (region.type != Face) {
		w = width * (dark ? tuning.roiOther[0] : tuning.roiW);
		h = height * (dark ? tuning.roiOther[1] : tuning.roiH);
		x = (width - w) / 2;
		y = (height - h) / 2;
	}

	return { x & ~1, y & ~1, w & ~1, h & ~1 };
}

float AfCore::match(const AfTuning &tuning, const Region &region, int width,
		    int height, const Grid &now, const Grid &previous)
{
	const int n = tuning.zmnccGrid;
	int left = (16 - n) / 2, top = left;
	if (region.type != Default && width > 0 && height > 0) {
		/* A block over the far edge ends one cell before it, as in stock. */
		auto place = [&](int centre, int size) {
			const int start = std::max(centre * 16 / size - n / 2, 0);
			return start + n > 16 ? std::max(15 - n, 0) : start;
		};
		left = place(region.x + region.w / 2, width);
		top = place(region.y + region.h / 2, height);
	}

	double sum[2] = {}, square[2] = {}, product = 0;
	for (int y = top; y < top + n; y++) {
		for (int x = left; x < left + n; x++) {
			const double a = now[y * 16 + x], b = previous[y * 16 + x];
			sum[0] += a;
			sum[1] += b;
			square[0] += a * a;
			square[1] += b * b;
			product += a * b;
		}
	}
	if (sum[1] <= 0)
		return 1;

	const int count = n * n;
	const double mean = sum[0] / count, before = sum[1] / count;
	const double std0 = std::sqrt(std::max(square[0] / count - mean * mean, 0.0));
	const double std1 = std::sqrt(std::max(square[1] / count - before * before, 0.0));
	double ncc = std0 * std1 > 0
			     ? std::max((product / count - mean * before) / (std0 * std1), 0.0) : 0;

	const std::array<float, 8> &a = tuning.zmnccAtten;
	auto attenuate = [&](double value, double high, double low) {
		if (value < high)
			ncc = 1 - (1 - ncc) * std::clamp((value - low) / (high - low), 0.0, 1.0);
	};
	attenuate(mean, a[0], a[1]);
	double high = a[4], low = a[5];
	if (mean < a[2]) {
		const double t = (std::max<double>(mean, a[3]) - a[3]) / (a[2] - a[3]);
		high = a[6] + (high - a[6]) * t;
		low = a[7] + (low - a[7]) * t;
	}
	attenuate(std0, high, low);
	return ncc;
}

} /* namespace libcamera::ipa::camss::google */
