/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Google autofocus core of the Pixel 4a rear camera, clean implementation of
 * docs/camera/stock-af-spec-20261222.md ("the specification" below). The
 * order of events where the specification leaves it open follows the private
 * test vectors of the stock library (test/ipa/camss-google-af.cpp).
 *
 * The core works in lens positions: 0 is the near end, larger is farther.
 * All tuning comes from the private table file (google_blob.h). Standard C++
 * only, so the host tests build it without libcamera.
 */

#pragma once

#include <array>
#include <optional>
#include <stdint.h>
#include <utility>
#include <vector>

#include "google_blob.h"

namespace libcamera::ipa::camss::google {

/* The fields of one stock tuning blob the core uses (specification 7.3) */
struct AfTuning {
	/* The size of the stock blob */
	static constexpr size_t kSize = 0x27c4;

	/* False if \a blob does not have the layout of the specification */
	bool parse(const std::vector<uint8_t> &blob);

	using Row = std::pair<float, float>;
	using Bins = std::array<float, 8>;

	int rangeMin, rangeMax, infinityPos, hyperfocalPos, hyperfocalMm;
	float roiW, roiH, posPerUm;
	std::array<float, 12> roiOther;
	bool vcmWait;
	float vcmStdMax;
	int vcmHoldMax;

	bool pdEnable;
	int pdOffset;
	float pdDefocusThr, pdDefocusThrStill;
	float pdDefocusLarge;
	int pdCountLarge, pdCount, pdRangeLimit, pdRing;
	float pdStableMsMove, pdStableMs;
	std::vector<std::array<float, 10>> pdGainRows;
	std::vector<Row> pdPosScale;
	bool pdFilter;
	float pdFilterGain;

	float gyroMove, gyroStill, gyroScanMax;
	int moveFrames, stillFrames;
	std::array<float, 4> motionLevels;

	std::array<float, 3> lightLevels;
	float zmnccChange, zmnccStable;
	float aeDeltaMax, aeIndexDelta;
	int aeStillFrames;
	float roiCentrePx;
	/* The centre block of the picture grid, and its dark and flat limits */
	int zmnccGrid;
	std::array<float, 8> zmnccAtten;

	int cdafSkip;
	std::array<int, 5> cdafStepPos;
	/* Continuous bright and dark, one-shot bright and dark */
	std::array<std::array<int, 5>, 4> cdafStep;
	Bins bvBins, upRatio, downRatio, reverseDrop, totalDrop, peakDrop, minContrast;
	int dirPivot;

	int pdSkip;
	float pdDone;
	std::vector<Row> pdRate;
	float pdFineConf;
	int pdFinalMoveMax;

	bool fineEnable, fineOver;
	int fineSkip, fineStep, fineCount, fineExtMax, fineExtStart;
	float fineDrop;

	bool bracket, switchEnable, swfvEnable;
	int bracketMin, bracketStep;
};

/*
 * Lens positions and actuator codes of one module (specification 7.1). The
 * code is the value of the V4L2 focus control, 2047 minus the stock DAC value.
 */
class AfLens
{
public:
	/* Macro and infinity DAC from the EEPROM, margins and steps of the module */
	bool init(int macroDac, int infinityDac, float macroMargin,
		  float infinityMargin, int steps);

	int code(int position) const;
	/* The position whose code is nearest to \a code */
	int position(double code) const;
	/* Positions per actuator code */
	double sensitivity() const { return sensitivity_; }

private:
	std::vector<int> dac_;
	double sensitivity_ = 0;
};

class AfCore
{
public:
	/* Events count when they change, Lock holds while it is there. */
	enum Command { Cancel = 0, Start = 1, Lock = 3, None = 5 };
	enum Mode { Continuous = 1, OneShot = 2, Manual = 3 };
	enum RegionType { Default = 1, Touch = 2, Face = 3, Tracked = 4 };
	enum State { Inactive, Monitor, Waiting, Coarse, Fine };
	enum Status { Unknown, Focused, NotFocused, Scanning };
	enum Search { Phase, Contrast, FineScan };
	/* What asked for the running or the last scan (bits) */
	enum Reason {
		ReasonPicture = 1, ReasonMotion = 2, ReasonPhase = 4,
		ReasonRegion = 8, ReasonMode = 16, ReasonStart = 32,
	};

	struct Region {
		RegionType type = Default;
		int x = 0, y = 0, w = 0, h = 0;
		bool operator==(const Region &) const = default;
	};

	struct Input {
		/* Video intent with continuous-video or one-shot focus */
		bool video = false;
		Mode mode = Continuous;
		Command command = None;
		int width = 0;
		float fps = 30;
		/* Frames until a new window or filter shows in the statistics */
		int delay = 3;

		/*
		 * The last commanded position. The core takes it for the one these
		 * statistics saw (specification 6), the caller has to see to that.
		 */
		int position = 0;
		/*
		 * Where the lens was in the picture, for a coarse contrast scan. Stock
		 * does without: its lens is less than a frame behind.
		 */
		std::optional<int> seen;
		/* Positions per actuator code */
		double sensitivity = 0;
		/* Focal length in mm, for positions given as a distance */
		double focal = 0;
		/* The position asked for in manual mode */
		int manual = 0;
		float zoom = 1;
		Region region;
		/* A Face region has a tracked face in it */
		bool face = false;

		/*
		 * Exposure: settled, or its error (stops) and its index hold still
		 * for some frames. Milliseconds.
		 */
		bool aeSettled = true;
		float aeError = 0, aeIndex = 0, exposure = 0;
		/* match() of this picture and the previous one, 1 is the same */
		float pictureMatch = 1;
		float light = 0, bv = 0, gain = 1;
		bool torch = false;
		/* rad/s; gravity along the optical axis in m/s2, below 0 looking up */
		float gyro = 0, gravityZ = 0;

		double contrastRaw = 0, contrastNorm = 0;
		/* Mean of the window, 0..255 */
		float afLuma = 0;

		/*
		 * Not stock's: in the dark scene (light level 2 and up) look at the whole
		 * range for the top of the contrast, see continueWide()
		 */
		bool wide = false;

		bool phase = false;
		/* Actuator codes, positive means the subject is farther */
		int defocus = 0;
		int confidence = 0;

		/* Spread of the actuator samples */
		float vcmStd = 0;
	};

	struct Output {
		int position = 0;
		State state = Monitor;
		Status status = Unknown;
		Search search = Phase;
		/* The contrast window or filter must be set again */
		bool reconfigure = false;
		bool completed = false;
		/* A scan runs or is about to: hold the exposure of the contrast (0x1201bc) */
		bool holdExposure = false;
		/* Lens position phase asks for, its confidence 0..1 and stability */
		int target = 0;
		float confidence = 0;
		bool confident = false, consistent = false;
		unsigned int reason = 0;
		int lightLevel = 0;
		/* For the trace: the contrast used, the light it goes by, and whether that is the dark */
		float contrast = 0, light = 0, luma = 0;
		bool raw = false;
		/* The region the statistics window follows, and whether it is the dark one */
		Region region;
		bool dark = false;
		/* (trigger, changed, stable) for the replay test and the trace */
		bool trigger = false, changed = false, stable = false;
	};

	/* Both blobs; false if either is missing or has another layout */
	bool init(const std::vector<uint8_t> &photo, const std::vector<uint8_t> &video);
	const AfTuning &tuning(bool video) const { return video ? video_ : photo_; }

	/* The lens position for a subject at \a dioptres (specification 7.2) */
	int dioptrePosition(const Input &in, double dioptres) const;
	/* The distance \a position focuses at, below 0 for the margin beyond infinity */
	double positionDioptres(const Input &in, int position) const;

	/* Start of a streaming session; the stock lens begins at \a kStartPosition */
	static constexpr int kStartPosition = 200;
	void reset();

	Output process(const Input &in);

	/*
	 * The statistics window of \a region (sensor coordinates of the mode) in a
	 * \a width x \a height mode, x, y, w, h (specification 2.4).
	 */
	static std::array<int, 4> window(const AfTuning &tuning, const Region &region,
					 int width, int height, bool dark);

	/* Mean 8-bit luma of 16 x 16 cells of the picture, by rows */
	using Grid = std::array<float, 256>;
	/*
	 * How much of the picture in and around \a region stayed the same: the
	 * normalised correlation of two grids, 0 to 1 (converter 0x1056f8). Dark
	 * and flat pictures count as unchanged, in steps.
	 */
	static float match(const AfTuning &tuning, const Region &region, int width,
			   int height, const Grid &now, const Grid &previous);

private:
	struct Sample {
		int position = 0;
		float value = 0;
		/* Of the window */
		float light = 0;
	};
	/* What happened to one kind of input since the last scan */
	struct Metric {
		bool valid = false, change = false, stable = false;
	};
	/* What one search says after a frame; found: the fine scan may start */
	struct Step {
		int position;
		State state;
		Status status;
		bool found;
	};
	enum SceneType { SceneDefault, SceneDark, SceneFace, SceneTouch = 4 };
	enum Trend { Up, Down, Level };
	enum Curve { Go, Turn, Peak, Flat };

	void settings(const Input &in);
	void setState(State state);
	void setStatus(Status status);
	void resetStatus();
	void resetTriggers();
	void takeRegion(const Input &in, SceneType scene);

	void analyze(const Input &in);
	void analyzeRegion(const Input &in);
	void analyzePicture(const Input &in);
	void analyzePhase(const Input &in);
	void analyzeDefocus(const Input &in, int delta);
	void analyzeMotion(const Input &in);
	void sceneChange(const Input &in);
	bool sceneStable(const Input &in) const;
	bool regionMoved(const Region &now) const;

	void find(const Input &in);
	bool ready(const Input &in);
	void reconfigure(Search search);
	void switchSearch(const Input &in);
	void startCoarse(const Input &in);
	void startPhase(const Input &in);
	Step continuePhase(const Input &in);
	Step landPhase(const Input &in, int rest, int next);
	void startContrast(const Input &in);
	Step continueContrast(const Input &in);
	Curve analyzeCurve(unsigned int bin);
	Step continueWide(const Input &in);
	Step landWide(const Input &in) const;
	struct Bump {
		int position;
		/* Part of the mean, and in units of its error */
		float height, sure;
		/* The top may as well lie at the far end or behind it */
		bool open;
	};
	Bump fitBump(int near, int far) const;
	Step startFine(const Input &in);
	Step continueFine(const Input &in);

	int clampPosition(int position) const;
	float rate(int rest) const;
	bool faceStill() const;
	int coarseStep(const Input &in, int position) const;
	unsigned int brightnessBin(float bv) const;
	Trend trend(float value, float before, unsigned int bin) const;
	int contrastPeak(bool seen) const;
	static std::optional<int> fitPeak(const Sample *s);

	AfTuning photo_, video_;
	const AfTuning *t_ = nullptr;

	Output out_;

	/* Settings of the last frame */
	Mode mode_ = Mode(0);
	Command command_ = Cancel;
	float zoom_ = 0;
	/* The window in use and the one before */
	Region currentRegion_ = { .type = RegionType(0) }, previousRegion_ = currentRegion_;
	SceneType scene_ = SceneDefault, previousScene_ = SceneDefault;
	bool takeRegion_ = false, regionTaken_ = false;

	/* Trigger */
	Metric region_, picture_, motion_, phase_;
	bool changed_ = false, external_ = false, startSeen_ = false;
	int triggerDelay_ = 0;
	unsigned int reasons_ = 0;

	/* Picture and exposure */
	int lightLevel_ = 1, aeCount_ = 0;
	float aeIndex_ = 0, contrast_ = 0, scanExposure_ = 0;
	bool rawContrast_ = false, wide_ = false;

	/* Motion and faces */
	int moveCount_ = 0, stillCount_ = 0, motionLevel_ = 0;
	std::array<int, 5> faceHeight_ = {};
	size_t faceFrames_ = 0;

	/* Phase */
	int confidentCount_ = 0, defocusCount_ = 0, largeCount_ = 0;
	std::vector<int> ring_;
	size_t ringCount_ = 0;
	int filtered_ = 0, target_ = 0, average_ = 0, phasePosition_ = 0;
	bool filterSet_ = false;
	float stableMs_ = 0, normConf_ = 0, noiseScale_ = 1, posScale_ = 1, defocusLimit_ = 0;
	bool confident_ = false, consistent_ = false, defocused_ = false;

	/* Finder: waiting for a window or filter, and rest after a large move */
	bool pending_ = false, hardware_ = false, switchWait_ = false, resting_ = false;
	bool fine_ = false, torch_ = false;
	int skip_ = 0, switchCount_ = 0, lostCount_ = 0, foundCount_ = 0;
	int start_ = 0;

	/* Phase scan; phaseDone_ is set by the first one of the session */
	bool phaseStart_ = false, fineAfter_ = false;
	int phaseDone_ = 0, noConfidence_ = 0, vcmHold_ = 0, phaseWait_ = 0;

	/* Contrast scans */
	std::vector<Sample> samples_;
	int points_ = 0, reversals_ = 0, direction_ = 1, reference_ = 0, halfStep_ = 0;
	bool testStep_ = false, peakHint_ = false, turning_ = false;
	float low_ = 0, high_ = 0, sinceTop_ = 0, ratio_ = 1;
	/* The search in the dim: the exposure time of the samples (ms), where it ends */
	float sampleTime_ = 0;
	std::optional<Step> landing_;
	int fineNear_ = 0, fineFar_ = 0, fineStepSize_ = 1, fineExtended_ = 0;
	int fineDirection_ = 1, bestIndex_ = 0;
	Sample best_;
};

} /* namespace libcamera::ipa::camss::google */
