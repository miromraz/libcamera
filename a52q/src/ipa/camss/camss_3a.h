/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Titan 170 statistics parsing, AE and AWB measurements, Bayer-stage tuning,
 * contrast-detect autofocus
 */

#pragma once

#include <array>
#include <map>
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

#include "camss_isp.h"
#include "tintless_client.h"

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

	BgGrid(Span<const uint8_t> regions, unsigned int samples)
		: regions_(regions), samples_(samples)
	{
	}

	unsigned int size() const;
	Region region(unsigned int index) const;
	/* Samples of each channel in a complete region */
	unsigned int samples() const { return samples_; }

private:
	Span<const uint8_t> regions_;
	unsigned int samples_;
};

struct Statistics {
	/* Uniform Bayer-quad mean histogram in RAW10 levels, or empty */
	Span<const uint32_t> histogram;
	/* AWB grid, if present in the measured domain */
	std::optional<BgGrid> grid;
	/*
	 * The stock 3A profile (titan170_3a=1): its histogram is nonuniform,
	 * so \a histogram is made of the grid's region means instead.
	 */
	bool stock = false;
	std::vector<uint32_t> gridHistogram;
};

int parseStatistics(Span<const uint8_t> data, Statistics *stats);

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

const ValueNode &algorithmTuning(const ValueNode &tuning, std::string_view name);

std::pair<utils::Duration, double>
clampExposure(utils::Duration exposureTime, double gain,
	      utils::Duration minExposureTime, utils::Duration maxExposureTime,
	      double minGain, double maxGain);

/*
 * The Bayer-stage blocks, gamma and global tone mapping of a tuning file.
 * Linearization, demux, BLS, gamma and GTM are fixed. The BPC, ABF and LSC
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
	/*
	 * Take the lens shading mesh of a sensor mode, the first one after
	 * parse(). False without one: \a params keeps the mesh it has.
	 */
	bool selectLsc(const Size &size);
	libcamera::camss::LscParams lscParams(unsigned int temperature, double gain,
					      double lux);
	/*
	 * The mesh of a mode with meshes by lux index, as gains, else empty. For
	 * a photo those of its own lux regions, where the tuning has them.
	 */
	std::optional<TintlessClient::Shading> lscMesh(const Size &size, double lux,
						       bool photo = false) const;
	/* The signal of a sensor mode per exposure time and gain, if known */
	std::optional<double> sensitivity(const Size &size) const;

	/* The phase 1 colour and gamma, with the tuning's Bayer-stage blocks */
	libcamera::camss::IspParams params = libcamera::camss::defaultIspParams();
	/* The sensor output size the selected lens shading mesh covers */
	Size lscSize;

private:
	struct AbfNoise {
		double gain;
		uint16_t lo;
		std::array<uint16_t, 65> levels;
	};

	/* The meshes of a sensor mode by colour temperature, or by lux index */
	struct LscMode {
		Size size;
		libcamera::camss::LscParams block;
		Interpolator<Matrix<float, 4, libcamera::camss::kLscNodes>> sets;
		bool byLux;
		bool photo;
		std::optional<std::array<double, 2>> fade;
		std::array<double, 2> tintlessLux{ 200, 220 };
	};

	std::vector<AbfNoise> abfNoise_;
	std::vector<LscMode> lscModes_;
	size_t lscMode_ = 0;
	std::vector<std::pair<Size, double>> sensitivity_;
};

/* Tells when the focus measure has left the level it had in focus. */
class FocusWatch
{
public:
	void start(double measure);
	void stop() { baseline_.reset(); }
	bool active() const { return baseline_.has_value(); }
	/* Of consecutive frames; false while stopped */
	bool lost(double measure);

private:
	std::optional<double> baseline_;
	unsigned int lost_ = 0;
};

/*
 * Contrast-detect autofocus on the pipeline handler's per-frame focus measure
 * (camss::focusMeasure()), after the soft IPA's (patches 0012, 0019, 0021): a
 * coarse sweep that moves the lens one step per frame over the safe actuator
 * range, a fine hill climb of settled samples around its best code, a
 * Gaussian peak, Focused only on a clear peak over the sweep's floor, and the
 * continuous-mode scene change monitor. Each frame counts once and in order,
 * so stale frames never advance anything. The coarse sweep attributes a
 * frame labelled with a write at its own start to the code before it; the
 * fine pass, the verdict and the monitor only take frames exposed with the
 * lens settled at the code asked for.
 *
 * Without a measured dioptre map there is no LensPosition and no manual mode.
 */
class Af
{
public:
	int parseTuningData(const ValueNode &tuning);
	bool configure(const ControlInfoMap &lensControls);
	void controls(ControlInfoMap::Map *ctrls) const;

	void start(const ControlList &controls);
	void queueRequest(const ControlList &controls);
	void process(uint32_t frame, double measure, int32_t lensCode,
		     uint32_t lensAge);

	bool enabled() const { return max_ > min_; }
	int32_t state() const { return state_; }
	/* The lens code to hold or move to, none before the first sweep */
	std::optional<int32_t> target() const { return target_; }

private:
	void scan();
	void sweepCoarse(double measure, int32_t lensCode, uint32_t lensAge,
			 std::optional<int32_t> previous, bool settled);
	void refine();
	int32_t fineCode(int k) const;
	std::vector<int> fineWindow(int k) const;
	void monitor(double measure);

	std::optional<std::pair<int32_t, int32_t>> lensRange_;
	uint32_t settleFrames_ = 2;
	int32_t min_ = 0;
	int32_t max_ = 0;
	int32_t coarseStep_ = 0;
	int32_t fineStep_ = 0;

	int32_t mode_ = controls::AfModeContinuous;
	int32_t state_ = controls::AfStateIdle;
	std::optional<int32_t> target_;
	std::optional<uint32_t> firstFrame_;
	std::optional<uint32_t> lastFrame_;
	/* The lens code the last frame was labelled with */
	int32_t lastLabel_ = 0;

	/*
	 * The coarse sweep: its codes in order, the index of the target, the
	 * samples as (lens code, measure) and the samples in a row
	 * below the early stop level
	 */
	bool fine_ = false;
	std::vector<int32_t> positions_;
	size_t next_ = 0;
	std::vector<std::pair<int32_t, double>> coarse_;
	unsigned int below_ = 0;
	/* The fine pass: settled samples by index k of code centre_ + k * fineStep_ */
	int32_t centre_ = 0;
	std::map<int, double> fineSamples_;
	int pending_ = 0;
	double floor_ = 0.0;
	/* The result of the sweep, reported once the lens settled at the peak */
	std::optional<int32_t> verdict_;

	FocusWatch watch_;
};

} /* namespace ipa::camss */

} /* namespace libcamera */
