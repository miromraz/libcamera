/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Titan 170 statistics parsing, AE and AWB measurements, Bayer-stage tuning,
 * contrast-detect autofocus
 */

#pragma once

#include <array>
#include <deque>
#include <optional>
#include <stdint.h>
#include <string_view>
#include <utility>
#include <vector>

#include <libcamera/base/span.h>
#include <libcamera/base/utils.h>

#include <libcamera/control_ids.h>
#include <libcamera/controls.h>
#include <libcamera/geometry.h>

#include "libcamera/internal/matrix.h"
#include "libcamera/internal/value_node.h"
#include "libcamera/internal/vector.h"

#include "libipa/agc_mean_luminance.h"
#include "libipa/awb.h"
#include "libipa/interpolator.h"

#include "camss_af_region.h"
#include "camss_isp.h"

namespace libcamera {

namespace ipa::camss {

/*
 * Both statistics see the Bayer data after linearization, black level
 * subtraction and lens shading, and before white balance, colour correction
 * and gamma (cameras/isp/evidence/20261026-awbbg/PHONE-VALIDATION.md,
 * 20261026-lsc). Their black and white levels follow the black processing
 * applied; without it the sensor pedestal of 64 at 10 bits remains.
 */
constexpr unsigned int kHistogramBins = 1024;

/* Black and white levels of the statistics in 14-bit units (16 per RAW10) */
struct SignalLevels {
	double black = 64 * 16;
	double white = 1023 * 16;
};

/* AWB-BG regions in the measured 14-bit domain, R, B, Gr, Gb order */
class BgGrid
{
public:
	struct Region {
		uint32_t sum[4];
		uint16_t count[4];
	};

	BgGrid(Span<const uint8_t> regions, unsigned int samples,
	       unsigned int columns = 0, const Rectangle &first = {})
		: regions_(regions), samples_(samples), columns_(columns), first_(first)
	{
	}

	unsigned int size() const;
	/* All pixels of a region, saturated or not */
	Region region(unsigned int index) const;
	/* Samples of each channel in a complete region */
	unsigned int samples() const { return samples_; }
	/*
	 * The 48-byte region records and the regions per row. The second half of
	 * a record has the saturated pixels, zero from a driver without the split.
	 */
	Span<const uint8_t> data() const { return regions_; }
	unsigned int columns() const { return columns_; }
	/* Where the first region lies in the CAMIF picture */
	const Rectangle &first() const { return first_; }

private:
	Span<const uint8_t> regions_;
	unsigned int samples_;
	unsigned int columns_;
	Rectangle first_;
};

/*
 * The BF sums of a window as the stock stats converter gives them to the focus
 * core (GAfStatsFv::PreProcess, com.google.stats.af.stats_converter 0x105dc4):
 * the sharpness, the same over the mean the BF block measured itself, and that
 * mean, 14 bit.
 */
struct FocusSums {
	double raw = 0;
	double normalised = 0;
	double luma = 0;
};

/*
 * The BF gamma table that scales a frame by \a ratio, which keeps the contrast
 * of a scan at one exposure (CamX IFEBFStats24::ConfigureGamma, camera.sm6150
 * 0x373fa0, with the identity table of the tuning)
 */
std::array<uint32_t, 32> bafGamma(float ratio);
std::optional<Rectangle> bafRoi(const Rectangle &window, const Size &frame);

struct Statistics {
	/* Uniform Bayer-quad mean histogram in RAW10 levels, or empty */
	Span<const uint32_t> histogram;
	/* AWB grid, if present in the measured domain, the split one if there is one */
	std::optional<BgGrid> grid;
	/* The 24x32 tintless grid for the dynamic shading, if present */
	std::optional<BgGrid> tintless;
	/* The BF (BAF) focus value, H plus V sharpness per pixel, if present */
	std::optional<double> focusValue;
	FocusSums focusSums;
	/* BafParams::frameTag of the setup it was measured with */
	uint64_t focusTag = 0;
};

int parseStatistics(Span<const uint8_t> data, Statistics *stats);

/*
 * The BAF setup that was sent, by its BafParams::frameTag. The driver may refuse
 * or lose the buffer with it, which only the statistics tell.
 */
struct SetupTag {
	/* More than any way from a parameters buffer to the statistics of its frame */
	static constexpr unsigned int kLateFrames = 10;

	/* A frame measured with \a tag while \a now is the setup to use */
	void measured(uint64_t tag, uint64_t now)
	{
		if (now != wanted)
			late = 0;
		wanted = now;
		if (tag == wanted)
			late = 0;
		else if (++late == kLateFrames)
			sent = tag; /* once more */
		else if (late == 2 * kLateFrames)
			lost = true;
	}

	uint64_t sent = 0, wanted = 0;
	unsigned int late = 0;
	/* It did not arrive the second time either: go on without. */
	bool lost = false;
};

std::optional<RGB<double>> greyWorldMeans(const BgGrid &grid,
					  const SignalLevels &levels);

class AwbMeans final : public AwbStats
{
public:
	AwbMeans(const RGB<double> &means)
		: means_(means)
	{
	}

	double computeColourError([[maybe_unused]] const RGB<double> &gains) const override
	{
		return 0.0;
	}

	RGB<double> rgbMeans() const override { return means_; }

private:
	RGB<double> means_;
};

class Agc : public AgcMeanLuminance
{
public:
	/* Digital gain from which the exposure counts as beyond the limits */
	static constexpr double kWindupGain = 1.05;

	void setBlackLevel(double black);
	std::optional<std::pair<utils::Duration, double>>
	process(Span<const uint32_t> histogram, utils::Duration exposureTime,
		double gain);

private:
	double estimateLuminance(double gain) const override;

	/* Histogram bin of the black level */
	unsigned int black_ = 64;

	/* Histogram bins above black, normalised to the white level */
	std::vector<uint32_t> signal_;
	uint64_t total_ = 0;
};

std::pair<double, double> splitGain(double gain, double maxAnalogueGain, double maxDigitalGain);

const ValueNode &algorithmTuning(const ValueNode &tuning, std::string_view name);

std::pair<utils::Duration, double>
clampExposure(utils::Duration exposureTime, double gain,
	      utils::Duration minExposureTime, utils::Duration maxExposureTime,
	      double minGain, double maxGain);

/*
 * The Bayer-stage blocks, gamma and global tone mapping of a tuning file.
 * Demux, BLS, gamma and GTM are fixed. Linearization and BPC are fixed or
 * follow the total gain over stock regions. The BPC, ABF and LSC
 * templates are completed with the white balance ratios, a gain region's
 * noise table and the lens shading gains.
 */
class IspTuning
{
public:
	int parse(const ValueNode &tuning);

	SignalLevels signalLevels() const;
	unsigned int abfRegion(double gain) const;
	libcamera::camss::AbfParams abfParams(unsigned int region) const;
	bool setStockAbf(Span<const float> table);
	libcamera::camss::AbfParams abf(double gain) const;
	bool selectLsc(const Size &size);
	bool hasTorchLsc() const { return lsc_ && lsc_->torch; }
	libcamera::camss::LscParams lscParams(unsigned int temperature, double gain,
					      std::optional<double> lux = {}, bool torch = false);
	std::optional<libcamera::camss::LinearizationParams> linearizationParams(double gain) const;
	std::optional<libcamera::camss::BpcParams> bpcParams(double gain) const;

	/* The phase 1 colour and gamma, with the tuning's Bayer-stage blocks */
	libcamera::camss::IspParams params = libcamera::camss::defaultIspParams();
	/* The sensor output size the selected lens shading mesh covers */
	Size lscSize;

private:
	struct AbfNoise {
		double gain;
		uint16_t lo;
		std::array<uint16_t, 65> levels;
		/* Region overrides of the template's noise preservation and shifts */
		std::optional<std::array<int16_t, 2>> noiseSlope;
		std::optional<std::array<uint8_t, 2>> noiseShift;
		std::optional<uint8_t> maxShift;
		std::optional<uint8_t> minShift;
	};

	/* A stock total (real) gain region: its plateau and its values */
	template<size_t N>
	struct GainRegion {
		std::array<double, 2> gain;
		std::array<double, N> values;
	};

	/* R, Gr, Gb, B: eight knees and nine bases each */
	std::vector<GainRegion<68>> linearization_;
	/* Hot, cold and same-channel disables, fmax, fmin, BPC, BCC offsets, threshold */
	std::vector<GainRegion<8>> bpc_;
	std::vector<AbfNoise> abfNoise_;
	/* The stock table of the sensor mode, which replaces abfNoise_ */
	struct StockAbf {
		std::array<double, 5> radius;
		bool singleBpc;
		std::vector<GainRegion<99>> regions;
	};
	std::optional<StockAbf> stockAbf_;
	/* A lens shading tuning of one sensor output size, and the selected one */
	struct LscMode {
		Size size;
		libcamera::camss::LscParams block;
		Interpolator<Matrix<float, 4, libcamera::camss::kLscNodes>> sets;
		std::optional<std::array<double, 2>> fade;
		/* Of the lit torch, and of the dark: all of it from the second light index on */
		std::optional<Interpolator<Matrix<float, 4, libcamera::camss::kLscNodes>>> torch, dark;
		std::array<double, 2> darkLux{};
	};
	std::vector<LscMode> lscModes_;
	std::optional<LscMode> lsc_;
};

/*
 * Autofocus on the pipeline handler's per-frame focus measure
 * (camss::focusMeasure()) and on phase detection estimates.
 *
 * The first scan, with an unknown lens, sweeps the safe actuator range
 * coarsely and then finely around the best code. Every later one starts where
 * the lens is: a probe of a small step either side tells a lens in focus from
 * one that is off, and only then the lens climbs towards the peak and stops
 * once past it, covering the whole range only when it finds none.
 *
 * In focus, confident phase estimates move the lens straight to the subject.
 * Without them, a lasting contrast change starts a probe. A sample counts only
 * when its frame is newer than the last one and was exposed with the lens
 * settled at the code asked for, so neither stale nor in-motion frames advance
 * a scan.
 *
 * Without a measured dioptre map there is no LensPosition and no manual mode,
 * only the stock autofocus (StockAf) has one.
 */
class Af
{
public:
	virtual ~Af() = default;

	int parseTuningData(const ValueNode &tuning);
	bool configure(const ControlInfoMap &lensControls, const Rectangle &crop = {});
	virtual void controls(ControlInfoMap::Map *ctrls) const;

	virtual void start(const ControlList &controls);
	virtual bool queueRequest(const ControlList &controls);
	const libcamera::camss::AfRegion &region() const { return region_; }
	virtual void process(uint32_t frame, double measure, int32_t lensCode,
			     double lensAge);
	void pdafEstimate(uint32_t frame, int32_t lensCode);
	void setPhaseStart(std::optional<int32_t> code) { phaseStart_ = code; }
	void brightness(double exposure, double level);
	/* Go on in place of another autofocus: its mode and lens position */
	virtual void resume(const Af &last);
	/* The lens is at \a code, from a session of another process */
	virtual void setTarget(int32_t code);
	/*
	 * End a triggered scan as failed when it is overdue, as its measurements may
	 * never come. To be called for every request and frame.
	 */
	using Clock = std::chrono::steady_clock;
	virtual bool expire(Clock::time_point now = Clock::now());

	bool enabled() const { return max_ > min_; }
	uint32_t settleFrames() const { return settleFrames_; }
	/* Scans started so far, to tell a new scan from the last one */
	uint32_t scans() const { return scans_; }
	int32_t state() const { return state_; }
	int32_t mode() const { return mode_; }
	/* Why the last scan or phase correction started */
	const char *reason() const { return reason_; }
	/* The lens code to hold or move to, none before the first sweep */
	std::optional<int32_t> target() const { return target_; }
	/* The same in dioptres, none without a map */
	virtual std::optional<float> lensPosition() const { return std::nullopt; }

protected:
	int32_t min_ = 0;
	int32_t max_ = 0;
	uint32_t scans_ = 0;
	libcamera::camss::AfRegion region_;
	int32_t mode_ = controls::AfModeContinuous;
	int32_t state_ = controls::AfStateIdle;
	const char *reason_ = "none";
	/* The code to write */
	std::optional<int32_t> target_;
	/* Non-stock: when the scan of an AfTrigger is given up */
	static constexpr std::chrono::seconds kTriggerTimeout{ 10 };
	std::optional<Clock::time_point> deadline_;

private:
	enum class Pass {
		Coarse,
		Fine,
		Probe,
		Climb,
	};

	struct Sample {
		int32_t code;
		double measure;
	};

	void scan(const char *reason, bool monitored = false);
	void refine(int32_t centre);
	void finishPass();
	void finishProbe();
	void climb();
	void conclude(double code, bool focused);
	void moveTo(int32_t code, bool smooth);
	void advance();
	void verify(double measure);
	void monitor(double measure);
	bool brightnessStable() const;
	size_t bestSample() const;
	double peak(size_t best, bool logarithmic) const;

	std::optional<std::pair<int32_t, int32_t>> lensRange_;
	uint32_t settleFrames_ = 2;
	int32_t coarseStep_ = 0;

	/* What target_ approaches in steps of a smooth move */
	int32_t goal_ = 0;
	std::optional<uint32_t> firstFrame_;
	std::optional<uint32_t> lastFrame_;

	/* The codes of the current pass and the samples taken so far */
	Pass pass_ = Pass::Coarse;
	bool contrastOnly_ = false;
	std::optional<int32_t> phaseStart_;
	std::vector<int32_t> positions_;
	std::vector<Sample> samples_;
	double floor_ = 0.0;
	/* Where a probe started, and whether the monitor started it */
	int32_t origin_ = 0;
	bool monitored_ = false;
	/* The best contrast of the scan, to be found again at its result, and its code */
	double best_ = 0.0;
	std::optional<int32_t> bestCode_;
	unsigned int retries_ = 0;
	/* The result of the scan, reported once the lens settled at the peak */
	std::optional<int32_t> verdict_;

	/* The contrast in focus, the latest measures, and that of the last good focus */
	std::optional<double> baseline_;
	bool seeded_ = false;
	std::deque<double> window_;
	double reference_ = 0.0;
	/* Exposure and level of the latest frames */
	std::deque<std::pair<double, double>> brightness_;

	/* The latest phase estimates, and the frame when they last agreed */
	std::deque<int32_t> phases_;
	uint32_t phaseSequence_ = 0;
	std::optional<uint32_t> phaseFrame_;
};

} /* namespace ipa::camss */

} /* namespace libcamera */
