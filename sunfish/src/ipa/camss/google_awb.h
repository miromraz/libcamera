/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Google AWB of the Pixel 4a camera, clean-room reimplementation after
 * docs/camera/google-camera-re-20261216.md section 4: the FFCC estimator
 * (Barron and Tsai 2017, with Google's edge channel, brightness-conditioned
 * model mixture, ellipse constraint and Kalman filter), the wrapper's trust
 * blend, the CCT look-up table and the brightness and CCT blended CCM.
 *
 * All tuning comes from the private table file (google_blob.h). Standard C++
 * only, so the host tests build it without libcamera.
 *
 * With the stock tuning blocks in the tables (awb.ghawb) the decision is that
 * of the stock wrapper (google_ghawb.h). Tables made before go on with the
 * simpler grey analysers here.
 */

#pragma once

#include <array>
#include <deque>
#include <functional>
#include <optional>
#include <tuple>
#include <stdint.h>
#include <vector>

#include "google_blob.h"
#include "google_ghawb.h"
#include "google_state.h"

namespace libcamera::ipa::camss::google {

constexpr unsigned int kFfccBins = 64;
/* Pixel and edge histograms of the frame, then of the face cells */
constexpr unsigned int kFfccChannels = 4;

using FfccHistogram = std::array<std::array<std::array<double, kFfccBins>, kFfccBins>, kFfccChannels>;
using FfccMap = std::array<std::array<double, kFfccBins>, kFfccBins>;

/* Mean and covariance of the illuminant in (u, v) = (log G/R, log G/B) */
struct FfccFit {
	std::array<double, 2> mu;
	/* uu, vv, uv */
	std::array<double, 3> cov;
};

/*
 * A face as the stock AWB takes it (gcam::FaceInfo): centre and size as
 * fractions of the frame, the size of a square box in units of the longer
 * side, detector confidence 0..1 (0 or less: none given, counted as 1).
 */
struct AwbFace {
	float x, y, size, confidence;
};

/*
 * GenerateFaceMask of the stock AWB, binarised as its face channels use it:
 * 1 for the cells of a w x h grid inside a face whose confidence is above
 * \a threshold.
 */
std::vector<uint8_t> awbFaceMask(const std::vector<AwbFace> &faces, unsigned int w,
				 unsigned int h, float threshold);

/*
 * The stock ghawb face conversion (UpdateFaceROI) of rectangles (x, y,
 * width, height) against \a crop (x, y, width, height), both in pixel array
 * coordinates: faces whose centre lies beyond the crop's far edges are
 * dropped, at most ten are kept, no confidence is given.
 */
std::vector<AwbFace> awbFaces(const std::vector<std::array<float, 4>> &rects,
			      const std::array<float, 4> &crop);

class Ffcc
{
public:
	bool init(const TableFile &tables);
	void reset() { state_.reset(); }

	/*
	 * Soft log-chroma histograms of \a rgb (w x h cells, row-major, R G B),
	 * cells with a zero \a mask entry excluded; the face channels from the
	 * cells set in \a faceMask, zero without one.
	 */
	void featurize(const std::vector<std::array<double, 3>> &rgb,
		       const std::vector<uint8_t> &mask, unsigned int w,
		       unsigned int h, FfccHistogram *hist,
		       const std::vector<uint8_t> *faceMask = nullptr) const;
	std::array<double, 4> brightnessWeights(double logBrightness) const;
	/* Fused filter spectra [channel][re, im][33][64] and bias map */
	void fuse(const std::array<double, 4> &weights, std::vector<double> *kernel,
		  FfccMap *bias) const;
	FfccFit evaluate(const FfccHistogram &hist, const std::vector<double> &kernel,
			 const FfccMap &bias) const;
	std::array<double, 2> constrain(const std::array<double, 2> &uv) const;
	/* Constant-position Kalman update with measurement \a fit */
	FfccFit filter(const FfccFit &fit);

	/* The Pixel estimator returns constrained (u, v) without Kalman smoothing */
	std::array<double, 2> estimate(const std::vector<std::array<double, 3>> &rgb,
				       const std::vector<uint8_t> &mask, unsigned int w,
				       unsigned int h, double logBrightness,
				       const std::vector<AwbFace> &faces = {});

	double firstBin_ = 0, binSize_ = 0, pad_ = 0;

private:
	std::vector<float> kernelBase_, kernelExt_, biasBase_, biasExt_;
	std::array<double, 4> knots_{};
	std::optional<std::array<double, 6>> ellipse_;
	double ellipseAlpha_ = 0;
	double kalmanNoise_ = 0;
	/* Face confidence threshold; no face channels without one (awb.face) */
	std::optional<float> faceThreshold_;

	struct State {
		std::array<double, 2> x;
		std::array<double, 4> p;
	};
	std::optional<State> state_;
};

/*
 * Per-unit sensor <-> golden colour calibration. The stock Pixel 4a uses a
 * normalized Laplacian radial basis residual, sampled into a forward LUT;
 * its backward operation solves the inverse numerically.
 */
class ColorCalibration
{
public:
	bool init(const TableFile &tables);
	bool active() const { return active_; }
	bool hasLut() const { return active_ && !lut_.empty(); }
	void transformRgbToGolden(std::array<double, 3> *rgb) const;
	std::array<double, 2> forwardUv(const std::array<double, 2> &uv) const;
	std::array<double, 2> forwardLutUv(const std::array<double, 2> &uv) const;
	std::array<double, 2> backwardUv(const std::array<double, 2> &uv) const;

private:
	bool active_ = false;
	float sigma_ = 0;
	float lutMin_ = 0;
	float lutStep_ = 0;
	std::vector<std::array<float, 2>> references_;
	std::vector<std::array<float, 2>> warp_;
	std::vector<float> lut_;
};

/* ghawb CCT and tint plane of (R/G, B/G) */
class CctLut
{
public:
	bool init(const std::vector<uint8_t> &file);
	/* Plane index of an illuminant (R/G, B/G); exposed for the tests */
	int index(double rg, double bg) const;
	std::pair<unsigned int, int> lookup(double rg, double bg) const;
	/* Anchor illuminants (CCT, R/G, B/G) */
	std::vector<std::array<double, 3>> anchors() const;

private:
	struct Anchor {
		int32_t cct;
		float rg, bg;
		int32_t col, row;
		float rgStep, bgStep;
	};
	float rgMin_ = 0, rgMax_ = 0, bgMin_ = 0, bgMax_ = 0;
	int32_t cols_ = 0, rows_ = 0;
	std::array<Anchor, 11> anchors_{};
	std::vector<uint16_t> cct_;
	std::vector<int16_t> tint_;
};

/*
 * ghawb ConvergenceControl, all float32 as the stock code: the first-order
 * smoothing of the three linear gains with one coefficient per regime
 * (start-up, normal, flash, after a mode switch) and the flag that the
 * (R/G, B/G) ratios have stayed within a threshold for four frames.
 */
class Convergence
{
public:
	void init(const std::array<float, 4> &ratios, float threshold);
	void reset(unsigned int switchFrame = 0);
	void setThreshold(float threshold) { threshold_ = threshold; }
	void setRatios(const std::array<float, 4> &ratios) { ratios_ = ratios; }

	/* ConvergeGain: returns the new state of the first gain */
	float converge(const std::array<float, 3> &gains, unsigned int frame, int flash = 0);
	/* CheckRgBgConverged */
	void check(float rg, float bg);
	void state(State &s) { s(state_, started_, prev_, count_, converged_); }

	const std::array<float, 3> &state() const { return state_; }
	bool converged() const { return converged_; }
	int count() const { return count_; }
	bool started() const { return started_; }

private:
	std::array<float, 4> ratios_{ 1, 1, 1, 1 };
	std::array<float, 3> state_{};
	bool started_ = false;
	unsigned int switchFrame_ = 0;
	float threshold_ = 0;
	std::optional<std::array<float, 2>> prev_;
	int count_ = 0;
	bool converged_ = false;
};

/*
 * The grey analyser of the stock video tuning (ghawb usecase 2, and any use
 * case of the 16:9 sensor modes), from the optional "awb.video" section: GreyRegion, IlluminantStatsAnalyzer and
 * GreyFrameAnalyzer. A cell counts when its (CCT, tint) lies in the range the
 * brightness gives, weighted by its CCT, so that a lit screen or another
 * coloured thing in the frame does not move the white point.
 */
class GreyAnalyser
{
public:
	/* False without a valid section, which is then unused */
	bool init(const TableFile &tables);
	bool valid() const { return window_ > 0; }

	/* Decisions the stock TemporalFilter averages, and the ConvergeGain ratios */
	unsigned int window() const { return window_; }
	const std::array<float, 4> &ratios() const { return ratios_; }

	/* Select the tuning for the brightness \a bv, for a frame of \a cells cells */
	void config(double bv, unsigned int cells);
	/* Add a cell of the illuminant ratios \a rg and \a bg, with their LUT entry */
	void add(double rg, double bg, unsigned int cct, int tint);

	/* The trust by brightness alone, of the stock blend with the outdoor analysers */
	double brightnessTrust() const { return brightnessTrust_; }
	/* Weighted mean (R/G, B/G); none when too few cells are grey to trust it */
	std::optional<std::array<double, 2>> decision() const;

private:
	/* A key and its values, keys descending */
	using Row = std::vector<double>;

	static Row blend(const std::vector<Row> &rows, double key);

	unsigned int window_ = 0;
	std::array<float, 4> ratios_{};
	/* By brightness: (CCT hi, CCT lo, tint lo, tint hi) per range */
	std::vector<Row> region_;
	/* By brightness: the weight at each of ccts_ */
	std::vector<Row> weight_;
	std::vector<double> ccts_;
	std::vector<Row> trust_;
	/* By brightness: (share of grey cells, trust) pairs, shares ascending */
	std::vector<Row> share_;

	Row ranges_, shares_;
	std::vector<Row> weights_;
	double brightnessTrust_ = 0;
	unsigned int cells_ = 0, grey_ = 0;
	double sum_ = 0, rg_ = 0, bg_ = 0;
};

/*
 * AdaptivePreference of the stock ghawb tuning: factors on the red and the blue
 * gain of a decision by brightness, CCT and tint, which leave some of the
 * colour of warm light in the picture. The sections "awb.preference" (photo)
 * and "awb.preference.video" are the stock blocks as they are.
 */
class Preference
{
public:
	/* False without a valid block, which then changes nothing */
	bool init(const std::vector<uint8_t> &block);
	/* The factors for a brightness value x 100, a CCT and a tint */
	std::array<double, 2> adjust(int bv, int cct, int tint) const;

private:
	using Factors = std::array<double, 2>;
	template<typename T>
	struct Range {
		int lo, hi;
		T value;
	};
	using Tints = std::vector<Range<Factors>>;

	template<typename T, typename F>
	static Factors blend(const std::vector<Range<T>> &ranges, int x, F value);

	/* By rising brightness, each by rising CCT */
	std::vector<std::pair<int, std::vector<Range<Tints>>>> rows_;
};

/* ghawb::TruncatedMean: mean of the central \a n sorted entries (0 for no entry or n < 1) */
float truncatedMean(std::vector<float> history, int n);

struct AwbStats {
	/* 48-byte camss_ife_bg_region_stats records: R B Gr Gb sums, counts, saturated sums, counts */
	const uint8_t *regions;
	unsigned int cols, rows;
	/* Black and white level of the region means */
	double black, white;
	double exposureTime; /* seconds */
	double gain;
	/* Brightness value from AE, if any */
	std::optional<double> bv;
	/* The light index that goes with it, estimated from the brightness if not given */
	std::optional<double> luxIndex = {};
	/* Faces in the grid's frame (awbFaces()), none for a frame-only estimate */
	std::vector<AwbFace> faces = {};
	/* A video mode: the stock video tuning, if the tables have it */
	bool video = false;
	/* Lit by the torch: stock takes each frame at its word then */
	bool torch = false;
};

struct AwbResult {
	/* R, G, B white balance gains */
	std::array<double, 3> gains;
	unsigned int cct;
	int tint;
	std::array<double, 9> ccm;
	double luxIndex;
	double bv;
	/* FFCC trust and the raw FFCC gains, for debugging */
	double trust;
	std::array<double, 2> ffccGains;
	/* The decision stayed within the threshold for four frames */
	bool converged = false;

	void state(State &s)
	{
		s(gains, cct, tint, ccm, luxIndex, bv, trust, ffccGains, converged);
	}
};

class GoogleAwb
{
public:
	bool init(const TableFile &tables);
	void reset();
	/* The tables have a valid "awb.video" section */
	bool hasVideoTuning() const { return grey_.valid() || ghawb_[1].valid(); }
	/* No result: the gains in use stay, as in the stock wrapper */
	std::optional<AwbResult> process(const AwbStats &stats);
	/*
	 * What goes on in the next session, to write it or read it back; not the
	 * brightness, of which a session with a manual exposure measures none
	 */
	void state(State &s) { s(decision_, convergence_, preferred_, decisions_, ccts_, ccm_); }

	/* The stock AWB's start gains (R, G, B), with no session result before */
	std::optional<std::array<double, 3>> startGains;

	Ffcc ffcc;
	ColorCalibration calibration;
	CctLut lut;

private:
	struct CcmRegion {
		std::array<double, 2> lux;
		std::vector<std::pair<std::array<double, 2>, std::array<double, 9>>> ccts;
	};

	/* GHAWBCore::Process from the analysers on; \a estimator gives the FFCC's (R/G, B/G) */
	std::optional<AwbResult> process(const Ghawb &tuning, const AwbStats &stats, double bv,
					 const std::vector<Ghawb::Cell> &cells,
					 const std::function<std::array<double, 2>()> &estimator);

	std::array<double, 9> ccm(double luxIndex, double cct) const;
	double filterBv(std::optional<double> bv);

	double fNumber_ = 0, brightnessK_ = 0, brightLimit_ = 1;
	std::vector<std::array<double, 2>> trust_;
	std::vector<CcmRegion> ccms_;
	/* Decision (R/G, B/G) after the convergence control, without the preference */
	std::optional<std::array<double, 2>> decision_;
	Convergence convergence_;
	/* The gains in use: the same with the preference on them */
	Convergence preferred_;
	std::array<float, 4> ratios_{ 1, 1, 1, 1 };
	unsigned int frame_ = 0;
	/* Convergence thresholds by brightness value: lo, hi, threshold */
	std::vector<std::array<double, 3>> thresholds_;
	/* Brightness values (x100, integers) the brightness filter averages */
	std::deque<float> bvHistory_;
	/* The stock tuning for photos and for video, and what its filters keep */
	std::array<Ghawb, 2> ghawb_;
	std::deque<int> ccts_;
	std::optional<std::array<float, 9>> ccm_;
	/* Stock video tuning: its grey analyser and the last decisions (R/G, B/G) */
	GreyAnalyser grey_;
	std::deque<std::array<double, 2>> decisions_;
	Preference preference_, videoPreference_;
};

/*
 * CamX-style trigger blend over sorted [lo, hi] regions: inside a region its
 * entry, in a gap a linear blend of both neighbours, outside the ends the end.
 * Returns the two regions and the weight of the second.
 */
std::tuple<size_t, size_t, double> regionBlend(const std::vector<std::array<double, 2>> &regions,
					      double x);

} /* namespace libcamera::ipa::camss::google */
