/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Google AE of the Pixel 4a camera, clean-room reimplementation after
 * docs/camera/google-camera-re-20261216.md sections 3.2-3.3: the GABC wrapper
 * (centre-weighted metering, histogram band targets, scene targets, the four
 * temporal sensitivity loops, the staircase exposure/gain split, flicker
 * snapping and APEX brightness) and the parts of the Gcam AE core that are
 * specified (stats pseudo-image, clipped fraction, shot limits, LDR model).
 *
 * The sensor follows the mid (viewfinder) loop: the stock pipeline drives it
 * with the Gcam short exposure and recovers the difference with the DRC and
 * HDR+ merge, which this pipeline does not have. The other loops are reported.
 *
 * All tuning comes from the private table file (google_blob.h). Standard C++
 * only, so the host tests build it without libcamera.
 */

#pragma once

#include <array>
#include <functional>
#include <stdint.h>
#include <utility>
#include <vector>

#include "google_blob.h"
#include "google_ae_photo.h"
#include "google_ae_render.h"
#include "google_motion.h"
#include "google_state.h"

namespace libcamera::ipa::camss::google {

struct AeLimits {
	double minExposure = 0; /* s */
	double maxExposure = 0; /* s, at the current frame duration */
	double minGain = 1;
	double maxGain = 1;
	double frameDuration = 0; /* s */
	/*
	 * Gain the caller applies after the sensor, on top of maxGain. 0 when
	 * it applies none and clamps the gain itself.
	 */
	double maxDigitalGain = 0;
};

struct AeColour {
	float wb[3]; /* R, green, B */
	float ccm[9]; /* row-major sensor RGB to target RGB */
};

struct AeStats {
	const uint8_t *regions; /* BG grid, 48-byte cells as in AwbStats */
	unsigned int cols;
	unsigned int rows;
	double black;
	double white;
	std::vector<uint32_t> histogram; /* Bayer-quad means */
	double exposureTime; /* s, of the frame the statistics describe */
	double gain;
	double histogramScale = 1; /* black and white level units per histogram bin */
	AeColour colour{}; /* zero gains indicate unavailable */
	double timestamp = 0; /* ms, of the frame */
};

/*
 * Gcam AE example database (the stock "AeTraining"): 84-byte records of a
 * scene descriptor, f0 being the target LDR value of a record.
 */
struct GcamScene {
	float f0; /* target LDR value (records only) */
	float f1; /* log scene brightness */
	float f2; /* not used by the similarity */
	float f3; /* clipped fraction */
	uint32_t f4; /* tag */
	int16_t c[32]; /* four curves: 14, 8, 6 and 4 entries */
};
static_assert(sizeof(GcamScene) == 84);

/* Similarity and T regression of the example database, float32 as the stock code */
class GcamKnn
{
public:
	bool init(const TableFile &tables);
	/* \a mode 0: short exposure, 1: long exposure */
	float similarity(const GcamScene &scene, const GcamScene &record, unsigned int mode) const;
	/* Target LDR value of \a scene; \a best gets the best similarity (0: none similar) */
	float regress(const GcamScene &scene, unsigned int mode, float *best = nullptr) const;

private:
	std::vector<GcamScene> records_[2];
	std::array<float, 2> window_{}, threshold_{}, tagScale_{}, norm_{};
	float alignment_ = 0, offset_ = 0;
	std::array<std::array<uint16_t, 32>, 2> weights_{};
};

/* The runtime values of the Gcam AE tuning chain (device, UX mode) */
struct GcamLimits {
	double deviceMinTet = 0;
	double maxExposureMs = 0;
	double maxHdrRatio = 1;
	double maxOverallGain = 1;
	std::array<double, 2> postCaptureGain{ 1, 1 }; /* ZSL, non-ZSL */
	double highlightSaturation = 1, shadowSaturation = 1;
	/* FinalizeAe split ramp over the weighted clipped fraction */
	double rampStart = 0, rampWidth = 1;
	/* See-in-the-dark: factor on the overall and post-capture gains, its maximum exposure */
	double ux4Factor = 0, ux4MaxExposureMs = 0;

	/* From the "ae.gcam.sensor", "ae.gcam.limits", "ae.gcam.hdrsplit" and "ae.gcam.ux4" sections */
	bool load(const TableFile &tables);
	double deviceMaxTet() const { return maxOverallGain * maxExposureMs; }
	/* The tuning as the UX mode (1..4, 4 = see in the dark) changes it */
	GcamLimits forUx(unsigned int ux) const;
};

struct ShotLimits {
	double min, max;
};

/* The bounds of the TETs (ms x gain) one Gcam run may ask for */
ShotLimits shotLimits(const GcamLimits &limits, unsigned int ux, double exposureMs,
		      double gain, double viewfinderTet, double maxUnderexposure);

struct FinalizeResult {
	double shortTet, longTet; /* split by the HDR ratio */
	double clampedShort, clampedLong;
	double weightedFraction;
};

/*
 * FinalizeAe: clamp the ideal TETs to the shot limits and the device range,
 * scale by the exposure compensation (stops) and split the excess over the
 * maximum HDR ratio between the two. \a fraction gives the weighted clipped
 * fraction when the scene is exposed at a TET.
 */
FinalizeResult finalizeAe(const GcamLimits &limits, const ShotLimits &shot, double idealShort,
			  double idealLong, double ev,
			  const std::function<double(double)> &fraction);

/*
 * AvgLdrValueToTet: the TET within the range at which \a ldr, an increasing
 * function of it, gives \a target; the end of the range nearest to it if none.
 */
double avgLdrValueToTet(double target, double minTet, double maxTet,
			const std::function<double(double)> &ldr);

struct GcamAeResult {
	double shortTet = 0; /* ms x gain */
	double longTet = 0;
	double clippedFraction = 0;
	double sceneBrightness = 0; /* ln, of the scene descriptor */
	/* The run behind them */
	double idealShortTet = 0, idealLongTet = 0;
	double targetShort = 0, targetLong = 0; /* kNN regression, LDR values */
	double similarity = 0; /* best similarity of the short regression */
	double weightedFraction = 0;
	double pureFraction = -1; /* unavailable without rendering inputs */
	double clampedLong = 0; /* ms x gain, before HDR ratio redistribution */
	bool renderedWeight = false; /* weightedFraction used the native ROI grid */
	double hdrRatio = 1;
	/* CalculateGcamTarget: DRC gain with the Gcam under-exposure, its cap and the capped short TET */
	double drcGain = 1;
	double underExposureCap = 1;
	double cappedShortTet = 0;
};

/*
 * The part of a picture that a zoom shows: left, top, width and height of its
 * middle, in the same shape and in even pixels. The stock HAL lays the grid and
 * the histogram of the exposure over the crop region of the application
 * (GetCropWindow, camera.sm6150.so 0x398b60), but not under 384 of the 4032
 * pixels of the picture (IFENode::Get3AFrameConfig, 0x1f926c), nor under the
 * 128x96 of a grid with the smallest cells, which the driver needs as well.
 */
std::array<int, 4> zoomArea(unsigned int width, unsigned int height, double zoom);

/* The same area again from the number of 2x2 quads a histogram counted in it */
std::array<int, 4> countedArea(unsigned int width, unsigned int height, uint64_t quads);

/*
 * A statistics grid in pixels of the CAMIF picture: the first cell and the
 * size of each.
 */
struct StatsWindow {
	int left, top;
	int cellWidth, cellHeight;
};

/*
 * CAECStatsProcessor::AdjustCropROI (camera.sm6150.so 0x3a1810): the cells the
 * stock exposure statistics lay over \a crop {left, top, width, height}. The
 * cell sizes are even, the rest is left out on both sides.
 */
StatsWindow stockWindow(const std::array<int, 4> &crop, unsigned int cols, unsigned int rows);

/*
 * \a regions, cells at \a grid, measured again on as many cells at \a window:
 * each new cell is the mean of the old ones it lies on, by area.
 */
std::vector<uint8_t> cutGrid(const uint8_t *regions, unsigned int cols, unsigned int rows,
			     const StatsWindow &grid, const StatsWindow &window);

/*
 * A face as the stock wrapper hands it to SpatialRoiAnalysis: left, top,
 * width and height as fractions of the statistics crop, and whether it
 * passes the crop bounds test of CalculateRoiLuma (an ROI that fails it adds
 * no luma but still counts for the face size).
 */
struct AeRoi {
	float x, y, width, height;
	bool inside;
};

/*
 * GabcSetParams face ROIs (google_abc_wrapper.cpp): the first ten detector
 * rectangles {left, top, width, height}, in the coordinates of \a crop
 * {left, top, width, height}, normalised to it. Left and top saturate at the
 * crop origin with the width and height kept, then both are cut at the far
 * crop edge. Not stock, fail-closed: rectangles with non-finite values, no
 * area or nothing left inside the crop are dropped; an invalid crop drops all.
 */
std::vector<AeRoi> faceRois(const std::vector<std::array<float, 4>> &rects,
			    const std::array<float, 4> &crop);

/*
 * SpatialRoiAnalysis::CalculateRoiLuma: the luma of \a roi on the \a cols x
 * \a rows cell luma map, weighted by 1 - k d / 0.7071 with d the distance
 * from the ROI centre in ROI units, and its weight (the weight sum, at least
 * 1). {0, 0} when the ROI covers no whole cell column or row.
 */
std::pair<float, float> roiLuma(const std::vector<float> &map, unsigned int cols,
				unsigned int rows, const AeRoi &roi, float k);

/* The inputs of ExposureLockDecision, the AF luma term of the Gcam under-exposure cap and the motion rule */
struct AeAuxInputs {
	/* The autofocus is in its fine search (kGAfFineSearch) */
	bool fineSearch = false;
	/* The lock of the application */
	int halLock = 0;
	/* The length of the turn rate, rad/s; stock has 0 without a sample */
	double gyro = 0;
	/*
	 * AF luma (8 bit) and the TES of the frame it is from. Only an AF that
	 * runs reports one, else stock keeps its start value (AlgorithmInputs
	 * +0x1bc) at any exposure.
	 */
	double afLuma = 200;
	double afTes = 0;
	/*
	 * Android AF state. The motion rule waits in the states inactive (0)
	 * and passive scan (1), so it is off by default.
	 */
	int afState = 0;
	/* The tapped area as fractions of the picture: left, right, top, bottom; empty: none */
	std::array<float, 4> tap{};
};

struct AeResult {
	double exposureTime = 0; /* s */
	double gain = 1;
	double bv = 0; /* median-filtered, luma-normalised APEX brightness */
	double luxIndex = 0; /* the stock index the tuning's light regions go by */
	double luma = 0; /* mid luma, 10-bit */
	double target = 0; /* mid target, 10-bit */
	/* CombineMeasuredLumas: metered frame luma, face ROI luma and weight (0: no face) */
	double averageLuma = 0;
	double roiLuma = 0;
	double roiWeight = 0;
	std::array<double, 4> tes{}; /* ms x gain of the mid, low, gcam and high loops */
	/* How the gcam loop, the exposure of an HDR+ shot, splits into time (s) and gain */
	double captureTime = 0;
	double captureGain = 1;
	double motion = -1; /* px/ms, negative if unknown */
	double drcGain = 1;
	bool converged = false;
	GcamAeResult gcam;
};

class GoogleAe
{
public:
	/* Use the GABC table of the \a width x \a height sensor mode. */
	bool init(const TableFile &tables, unsigned int width, unsigned int height);
	/*
	 * Start a stream at the initial TES, or at \a warmTes (ms x gain) past
	 * the start-up frames: non-stock, for a restart in the same process.
	 */
	void reset(double warmTes = 0);
	/* What goes on in the next session, to write it, see resume() */
	void state(State &s);
	/*
	 * Start a stream where the state in \a s left off, without its share of
	 * the motion rule unless \a motion; false: reset, it is not usable
	 */
	bool resume(State &s, bool motion = true);

	void setLimits(const AeLimits &limits) { limits_ = limits; }
	/* The staircase's last exposure time (s): the longest the AE asks for */
	double maxStairExposure() const { return stairs_.back()[1] * 0.001; }
	/* Exposure compensation in stops */
	void setEv(double ev) { ev_ = ev; }
	/* UX mode of the Gcam tuning: 1 photo, 2 non-ZSL, 3 and 4 (see in the dark) */
	bool setUxMode(unsigned int ux);
	/* Meter as the photo does, for a viewfinder that looks like it; no effect without its tables */
	void setPhotoMeter(bool on) { photo_ = on; }
	void setAuxInputs(const AeAuxInputs &in) { aux_ = in; }
	/* Face ROIs (faceRois()) for the next process(); empty: none */
	void setFaces(std::vector<AeRoi> faces) { faces_ = std::move(faces); }
	/* Mains frequency 50 or 60 Hz, 0 for the time-zone default, else no snapping */
	void setFlicker(unsigned int mainsHz) { mainsHz_ = mainsHz; }

	AeResult process(const AeStats &stats);
	/*
	 * The TES (ms x gain) the stock wrapper starts a stream with (AECGetParam
	 * StartExposure), and a TES on the staircase as {time (s), gain}
	 */
	double startTes() const;
	/* The TES the mid loop asked for last */
	double tes() const { return loops_[0].hist[0]; }
	std::pair<double, double> exposure(double tes) const;
	/* The same as process() gives it in a scene without motion, clear of the mains flicker */
	std::pair<double, double> restingExposure(double tes) const;

private:
	static constexpr unsigned int kPipe = 4;

	struct Loop {
		std::array<double, kPipe> hist; /* every frame */
		std::array<double, kPipe> out; /* adjusted frames only */
		double minTes, maxTes;
		double baseline;
		double lastEv = 0;
		double tolMult = 1;
		double oscNorm = 0;
		unsigned int esFill = 0;
		bool converged = false;
		bool convergedOut = false;
		bool warm = false;
	};

	float f32(size_t offset) const;
	uint32_t u32(size_t offset) const;
	uint8_t u8(size_t offset) const { return table_[offset]; }

	void spatial(const AeStats &stats);
	std::vector<GcamMotion::Face> seenFaces(const AeStats &stats) const;
	void spatialRoi(const AeStats &stats);
	void histogram(const AeStats &stats);
	void scene();
	void adjust(unsigned int type, double target, double luma, bool ready);
	double speedControl(double target, double luma) const;
	std::array<double, 2> distribute(double tes) const;
	void factorize(unsigned int user, double *t, double *g);
	void flicker(double *t, double *g) const;
	void apex(double luma, double t, double g);
	GcamAeResult gcam(const AeStats &stats);
	GcamScene describe(const std::vector<double> &green, double frameTet, double clipped) const;
	void underExposureWithCaps();
	void gcamTarget(const GcamAeResult &gcam);
	void exposureLockDecision(double before);
	double filterSpeed(double x, double y) const;

	std::vector<uint8_t> table_;
	std::vector<uint8_t> flicker_;
	std::vector<float> tone_;
	GcamKnn knn_;
	GcamLimits gcamLimits_;
	render::ExposureTables renderTables_{};
	bool renderAvailable_ = false;
	std::vector<float> defaultRoi_;
	PhotoMeter photoMeter_;
	bool photo_ = false;
	unsigned int ux_ = 1;
	AeAuxInputs aux_;
	std::vector<AeRoi> faces_;
	GcamMotion motion_;
	/* The gain ratio of the last motion rule for the sensor and for the shot */
	std::array<double, 2> motionRatio_{ 1, 1 };

	AeLimits limits_;
	double ev_ = 0;
	unsigned int mainsHz_ = 0;

	double kmax_ = 1023;
	double tesMin_, tesMax_;
	std::vector<std::array<double, 2>> stairs_; /* gain, time ms */
	std::vector<double> weights_;
	unsigned int weightCols_ = 0, weightRows_ = 0;

	unsigned int frame_ = 0;
	double u_ = 1;
	/* SpatialAnalysis outputs */
	double brightRatio_, darkRatio_, frameLuma_, weightedLuma_, sensorLuma_;
	std::vector<float> lumaMap_; /* cell lumas, row major */
	/*
	 * SpatialRoiAnalysis: a face was metered, its luma, the widest face;
	 * CombineMeasuredLumas: the face weight
	 */
	bool face_ = false;
	double roiLuma_ = 0, roiSize_ = 0, roiWeight_ = 0;
	/* HistogramAnalysis band IIRs (lowlow, lowhigh, highlow, highhigh) */
	std::array<double, 4> bands_;
	/* SceneAnalysis */
	double bv_ = 0;
	double luxIndex_ = 0;
	std::array<double, 5> bvHist_{};
	bool bvValid_ = false;
	double gcamLuma_, lowLuma_, midLuma_, highLuma_;
	double midTarget_, lowTarget_, highTarget_;
	double drcGain_ = 1, drcCap_ = 1, darkBoost_ = 1, darkBoostCap_ = 1;
	/* CalculateGcamTarget, UpdateUnderExposureWithCaps, ExposureLockDecision */
	double underCap_ = 1, bvCap_ = 1, gcamShort_ = 0, gcamLong_ = 0, gcamRatio_ = 1;
	double gcamTargetLuma_ = 0, cappedShort_ = 0, gcamGain_ = 1, gcamGainPrev_ = 1;
	bool tesLock_ = false, unlocked_ = false;
	/* The last mid TES asked for at least what the sensor and the ISP deliver */
	bool atLimit_ = false;
	std::array<Loop, 4> loops_;
};

} /* namespace libcamera::ipa::camss::google */
