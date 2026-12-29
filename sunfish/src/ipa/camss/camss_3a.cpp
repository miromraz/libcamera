/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Titan 170 statistics parsing, AE and AWB measurements, Bayer-stage tuning,
 * contrast-detect autofocus
 */

#include "camss_3a.h"

#include <algorithm>
#include <cmath>
#include <errno.h>
#include <limits>
#include <numeric>
#include <string.h>
#include <tuple>

#include <linux/v4l2-controls.h>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

#include "libipa/histogram.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(IPACamssTuning)
LOG_DEFINE_CATEGORY(IPACamssAf)

namespace ipa::camss {

namespace {

/*
 * QCIS container (v4l2-isp.h) and the experimental Titan 170 blocks of
 * the matched driver-private camss-vfe-config.h.
 */
constexpr uint32_t kQcisVersion = 1;
constexpr size_t kContainerHeaderSize = 8;
constexpr size_t kBlockHeaderSize = 8;
constexpr uint16_t kBlockBhist = 1;
constexpr uint16_t kBlockAwbBg = 0x8001;
constexpr uint16_t kBlockTlBg = 0x8005;
/* The AWB grid with the saturated pixels apart, kBlockAwbBg has them all in one */
constexpr uint16_t kBlockAwbBgSat = 0x8007;
/* struct camss_stats_baf: counts at 40/44, sharpness at 56 (H) and 72 (V) */
constexpr uint16_t kBlockBaf = 0x8006;
constexpr size_t kBafSize = 80;
constexpr size_t kBgHeaderSize = 48;
constexpr size_t kBgRegionSize = 48;
constexpr uint32_t kBgScaleUnverified = 1;
constexpr uint8_t kBgMeasuredSampleBits = 14;

/* Grey-world region acceptance from tools/camss_awb.py */
constexpr double kRegionLow = 0.02;
constexpr double kRegionHigh = 0.95;
constexpr double kGreenMismatch = 0.15;
constexpr unsigned int kMinRegions = 32;

template<typename T>
T read(Span<const uint8_t> data, size_t offset)
{
	T value;
	memcpy(&value, data.data() + offset, sizeof(value));
	return value;
}

/* Sensor pedestal and white level, 64 and 1023 at 10 bits, in 14-bit units */
constexpr unsigned int kSensorBlack = 64 * 16;
constexpr unsigned int kSensorWhite = 1023 * 16;

/* Lens shading fade steps towards unity at high gain: each change uploads a mesh */
constexpr double kLscFadeSteps = 16;

template<typename T>
bool readValue(const ValueNode &node, T *value)
{
	std::optional<T> result = node.get<T>();
	if (result)
		*value = *result;
	return result.has_value();
}

template<typename T, size_t N>
bool readArray(const ValueNode &node, std::array<T, N> *array)
{
	std::optional<std::vector<T>> values = node.get<std::vector<T>>();
	if (!values || values->size() != N)
		return false;
	std::copy(values->begin(), values->end(), array->begin());
	return true;
}

/*
 * Stock CamX trigger selection over sorted [lo, hi] gain regions: the values
 * of a region inside it, a linear blend in the gap to the next one, the last
 * region above all. Returns the two regions and the blend ratio.
 */
template<typename Region>
std::tuple<const Region &, const Region &, double>
regionPair(const std::vector<Region> &regions, double gain)
{
	for (size_t i = 0; i + 1 < regions.size(); i++) {
		const Region &region = regions[i];
		const Region &next = regions[i + 1];
		if (gain <= region.gain[1])
			return { region, region, 0.0 };
		if (gain < next.gain[0])
			return { region, next, (gain - region.gain[1]) /
					       (next.gain[0] - region.gain[1]) };
	}

	return { regions.back(), regions.back(), 0.0 };
}

/* Read sorted, non-overlapping gain regions of N values. */
template<typename Region>
bool readRegions(const ValueNode &node, std::vector<Region> *regions)
{
	for (const ValueNode &entry : node.asList()) {
		Region &region = regions->emplace_back();
		if (!readArray(entry["gain"], &region.gain) ||
		    !readArray(entry["values"], &region.values) ||
		    region.gain[0] > region.gain[1] ||
		    (regions->size() > 1 && (regions->end() - 2)->gain[1] >= region.gain[0]))
			return false;
	}

	return !regions->empty();
}

/* A stock linearization curve at an input level (CamX DoInterpolation). */
double linearize(const double *knee, const double *base, double x)
{
	constexpr double kMax = 16383;

	double xi, xn, yi, yn;
	if (x < knee[0]) {
		xi = 0;
		xn = knee[0];
		yi = base[0];
		yn = base[1];
	} else if (x >= knee[7]) {
		xi = knee[7];
		xn = kMax;
		yi = base[8];
		yn = kMax;
	} else {
		unsigned int i = std::upper_bound(knee, knee + 8, x) - knee - 1;
		xi = knee[i];
		xn = knee[i + 1];
		yi = base[i + 1];
		yn = base[i + 2];
	}

	return xn != xi ? yi + (x - xi) * (yn - yi) / (xn - xi) : kMax;
}

} /* namespace */

unsigned int BgGrid::size() const
{
	return regions_.size() / kBgRegionSize;
}

BgGrid::Region BgGrid::region(unsigned int index) const
{
	Span<const uint8_t> data = regions_.subspan(index * kBgRegionSize, kBgRegionSize);
	Region region;

	for (unsigned int c = 0; c < 4; c++) {
		region.sum[c] = read<uint32_t>(data, 4 * c) + read<uint32_t>(data, 24 + 4 * c);
		region.count[c] = read<uint16_t>(data, 16 + 2 * c) +
				  read<uint16_t>(data, 40 + 2 * c);
	}

	return region;
}

/**
 * \brief Locate the statistics used by AE and AWB in a QCIS buffer
 * \param[in] data The statistics buffer
 * \param[out] stats The histogram, grids and BF focus value, referencing \a data
 *
 * Unknown blocks, the non-uniform histogram of the stock 3A profile and a grid
 * whose sample domain the driver marks as unverified are skipped.
 *
 * \return 0 on success, or -EINVAL if the container is malformed
 */
int parseStatistics(Span<const uint8_t> data, Statistics *stats)
{
	*stats = {};

	if (data.size() < kContainerHeaderSize ||
	    read<uint32_t>(data, 0) != kQcisVersion ||
	    read<uint32_t>(data, 4) > data.size() - kContainerHeaderSize)
		return -EINVAL;

	size_t end = kContainerHeaderSize + read<uint32_t>(data, 4);
	for (size_t offset = kContainerHeaderSize; offset < end;) {
		if (end - offset < kBlockHeaderSize)
			return -EINVAL;

		uint16_t type = read<uint16_t>(data, offset);
		uint32_t size = read<uint32_t>(data, offset + 4);
		if (size < kBlockHeaderSize || size % 8 || size > end - offset)
			return -EINVAL;

		Span<const uint8_t> block = data.subspan(offset, size);
		offset += size;

		if (type == kBlockBhist) {
			const uint8_t *bins = block.data() + kBlockHeaderSize;
			if (size != kBlockHeaderSize + kHistogramBins * sizeof(uint32_t) ||
			    reinterpret_cast<uintptr_t>(bins) % alignof(uint32_t))
				return -EINVAL;

			stats->histogram = { reinterpret_cast<const uint32_t *>(bins),
					     kHistogramBins };
			/* No samples is different from all samples in bin zero. */
			if (std::none_of(stats->histogram.begin(), stats->histogram.end(),
					 [](uint32_t count) { return count != 0; }))
				stats->histogram = {};
		} else if (type == kBlockAwbBg || type == kBlockTlBg || type == kBlockAwbBgSat) {
			if (size < kBgHeaderSize)
				return -EINVAL;

			unsigned int regions =
				static_cast<unsigned int>(read<uint16_t>(block, 20)) *
					       read<uint16_t>(block, 22);
			unsigned int samples =
				static_cast<unsigned int>(read<uint16_t>(block, 24)) *
					       read<uint16_t>(block, 26) / 4;
			if (size != kBgHeaderSize + regions * kBgRegionSize)
				return -EINVAL;

			if (read<uint32_t>(block, 8) & kBgScaleUnverified ||
			    read<uint8_t>(block, 47) != kBgMeasuredSampleBits)
				continue;

			if (!regions)
				return -EINVAL;

			if (type == kBlockAwbBg && stats->grid)
				continue; /* the split grid came first */

			(type == kBlockTlBg ? stats->tintless : stats->grid) =
				BgGrid(block.subspan(kBgHeaderSize), samples,
				       read<uint16_t>(block, 20),
				       Rectangle(read<uint16_t>(block, 16), read<uint16_t>(block, 18),
						 read<uint16_t>(block, 24), read<uint16_t>(block, 26)));
		} else if (type == kBlockBaf) {
			if (size != kBafSize)
				return -EINVAL;

			/*
			 * Sharpness per filtered pixel, as the stock stats
			 * converter normalises the BF sums: comparable across
			 * frames of one ROI, not an absolute contrast.
			 */
			uint32_t hNum = read<uint32_t>(block, 40);
			uint32_t vNum = read<uint32_t>(block, 44);
			if (hNum && vNum) {
				const uint64_t hSum = read<uint64_t>(block, 48);
				const uint64_t vSum = read<uint64_t>(block, 64);
				const double h = read<uint64_t>(block, 56);
				const double v = read<uint64_t>(block, 72);
				stats->focusValue = h / hNum + v / vNum;
				stats->focusSums = { h + v,
						     h * hNum / (hSum + 1) + v * vNum / (vSum + 1),
						     (hSum / hNum + vSum / vNum) / 2.0 };
			}
			stats->focusTag = read<uint64_t>(block, 16);
		}
	}

	return 0;
}

std::array<uint32_t, 32> bafGamma(float ratio)
{
	ratio = std::max(ratio, 0.125f);
	const bool unity = std::abs(ratio - 1.0f) < 1e-9;
	const uint32_t end = ratio >= 1.0f ? 0x4000 : static_cast<uint32_t>(ratio * 16384.0f);

	std::array<uint32_t, 33> out;
	for (unsigned int i = 0; i < 32; i++) {
		const float x = ratio * i;
		const unsigned int k = std::min(static_cast<unsigned int>(x), 30u);
		/* 512 a step, the identity over 14 bits */
		out[i] = unity ? i * 512
			       : std::min({ static_cast<uint32_t>((x - k) * 512.0f + k * 512.0f),
					    end, 0x3fffu });
	}
	out[32] = end;

	std::array<uint32_t, 32> words;
	for (unsigned int i = 0; i < 32; i++)
		words[i] = out[i] | std::min(out[i + 1] - out[i], 0x1fffu) << 14;
	return words;
}

/**
 * \brief Fit an autofocus window into what the BF v2.4 block can measure
 * \param[in] window The window, with an even position and size
 * \param[in] frame The CAMIF frame
 *
 * As the stock HAL does for a setup without the 2:1 scaler, which the stock
 * autofocus leaves off (IFEBFStats24::ValidateAndAdjustROIBoundary,
 * camera.sm6150.so 0x2778ec): cut off what is too close to the left and the top
 * edge, and halve the frame at most. It drops a window too close to the others.
 *
 * \return The ROI in register form, with sizes that count from 0, or nothing if
 * the block cannot measure there
 */
std::optional<Rectangle> bafRoi(const Rectangle &window, const Size &frame)
{
	const int frameWidth = frame.width, frameHeight = frame.height;
	const int left = std::max(window.x, 152), top = std::max(window.y, 36);
	int width = window.x + static_cast<int>(window.width) - left - 1;
	int height = window.y + static_cast<int>(window.height) - top - 1;

	if (width + 1 < 12 || height + 1 < 8)
		return std::nullopt;
	width = std::min(width, frameWidth / 2 - 1);
	height = std::min(height, frameHeight / 2 - 1);
	if (left + width > frameWidth - 24 || top + height > frameHeight - 4)
		return std::nullopt;

	return Rectangle(left, top, width, height);
}

/**
 * \brief Compute the grey-world channel means of an AWB grid
 * \param[in] grid The AWB grid
 * \param[in] levels The black and white levels of the grid
 *
 * Use complete regions whose black-subtracted channel means are neither near
 * black nor near clipping, and whose two greens agree. Region means are
 * proxies for clipped or noisy pixels, the grid has no per-pixel flags.
 *
 * \return The red, green and blue means above black, or std::nullopt when
 * too few regions qualify
 */
std::optional<RGB<double>> greyWorldMeans(const BgGrid &grid,
					  const SignalLevels &levels)
{
	const double range = levels.white - levels.black;
	RGB<double> sum(0.0);
	unsigned int accepted = 0;

	if (!grid.samples())
		return std::nullopt;

	for (unsigned int i = 0; i < grid.size(); i++) {
		BgGrid::Region region = grid.region(i);
		std::array<double, 4> mean;
		bool usable = true;

		for (unsigned int c = 0; c < 4; c++) {
			mean[c] = static_cast<double>(region.sum[c]) / grid.samples() - levels.black;
			usable &= region.count[c] == grid.samples() &&
				  mean[c] > kRegionLow * range &&
				  mean[c] < kRegionHigh * range;
		}

		double green = (mean[2] + mean[3]) / 2;
		if (!usable || std::abs(mean[2] - mean[3]) > kGreenMismatch * green)
			continue;

		sum += RGB<double>({ mean[0], green, mean[1] });
		accepted++;
	}

	if (accepted < kMinRegions)
		return std::nullopt;

	return sum / static_cast<double>(accepted);
}

/**
 * \brief Set the black level of the histograms
 * \param[in] black The black level in 14-bit units
 */
void Agc::setBlackLevel(double black)
{
	black_ = std::clamp<long>(std::lround(black / 16), 0, kHistogramBins - 1);
}

/**
 * \brief Compute the next exposure from a histogram
 * \param[in] histogram The BHIST bins of the frame
 * \param[in] exposureTime The exposure time in effect for the frame
 * \param[in] gain The analogue gain in effect for the frame
 *
 * The limits set with setLimits() split the exposure, exposure time first.
 *
 * \return The new exposure time and analogue gain, or std::nullopt if the
 * histogram is empty
 */
std::optional<std::pair<utils::Duration, double>>
Agc::process(Span<const uint32_t> histogram, utils::Duration exposureTime,
	     double gain)
{
	if (histogram.size() != kHistogramBins)
		return std::nullopt;

	/* Levels below black are noise around it. */
	signal_.assign(kHistogramBins - black_, 0);
	total_ = 0;
	for (unsigned int i = 0; i < kHistogramBins; i++) {
		signal_[i > black_ ? i - black_ : 0] += histogram[i];
		total_ += histogram[i];
	}
	if (!total_)
		return std::nullopt;

	/*
	 * There is no digital gain stage. An exposure beyond the limits stays
	 * darker than the target.
	 */
	auto result = calculateNewEv(controls::ConstraintNormal,
				     controls::ExposureNormal,
				     Histogram(signal_), exposureTime * gain);

	/*
	 * libipa filters the wanted exposure value before the limits apply, so
	 * a scene beyond them winds the filter up, and the exposure then sits
	 * on the limit for as long as the filter needs to come back after the
	 * scene changes (22 frames when a covered lens is uncovered). What the
	 * limits could not provide is the digital gain, which this IPA does
	 * not apply: while there is any, restart the unfiltered phase.
	 */
	double digitalGain = std::get<3>(result);
	if (digitalGain > kWindupGain || digitalGain < 1.0 / kWindupGain)
		resetFrameCount();

	return std::pair{ std::get<0>(result), std::get<1>(result) };
}

double Agc::estimateLuminance(double gain) const
{
	double sum = 0.0;

	for (unsigned int i = 0; i < signal_.size(); i++)
		sum += signal_[i] * std::min(1.0, (i + 0.5) / signal_.size() * gain);

	return sum / total_;
}

/**
 * \brief Find an algorithm's entry in a tuning file
 * \param[in] tuning The tuning file
 * \param[in] name The algorithm name
 *
 * \return The entry, or an empty node if the tuning file has none
 */
const ValueNode &algorithmTuning(const ValueNode &tuning, std::string_view name)
{
	static const ValueNode empty;

	for (const ValueNode &algorithm : tuning["algorithms"].asList()) {
		if (algorithm.contains(name))
			return algorithm[name];
	}

	return empty;
}

/**
 * \brief Bring an exposure within new limits, keeping exposure time x gain
 * \param[in] exposureTime The exposure time
 * \param[in] gain The analogue gain
 * \param[in] minExposureTime The shortest exposure time
 * \param[in] maxExposureTime The longest exposure time
 * \param[in] minGain The lowest gain
 * \param[in] maxGain The highest gain
 *
 * A sensor mode with another line time or frame length bounds the exposure
 * time differently. Whatever the clamped exposure time loses or gains moves
 * into the gain, as far as its own limits allow.
 *
 * \return The exposure time and gain
 */
std::pair<utils::Duration, double>
clampExposure(utils::Duration exposureTime, double gain,
	      utils::Duration minExposureTime, utils::Duration maxExposureTime,
	      double minGain, double maxGain)
{
	utils::Duration clamped = std::clamp(exposureTime, minExposureTime, maxExposureTime);

	return { clamped, std::clamp(gain * (exposureTime / clamped), minGain, maxGain) };
}

/**
 * \brief Split a total gain into the sensor's analogue gain and a digital gain
 * \param[in] gain The total gain
 * \param[in] maxAnalogueGain The highest analogue gain
 * \param[in] maxDigitalGain The highest digital gain
 *
 * The sensor takes gain as far as it goes, the rest is applied by the ISP.
 *
 * \return The analogue and the digital gain, whose product is \a gain up to
 * the limits
 */
std::pair<double, double> splitGain(double gain, double maxAnalogueGain, double maxDigitalGain)
{
	const double analogue = std::min(gain, maxAnalogueGain);

	return { analogue, std::clamp(gain / analogue, 1.0, maxDigitalGain) };
}

/**
 * \brief Read the Bayer-stage blocks of a tuning file
 * \param[in] tuning The tuning file
 *
 * Linearization, demux and BLS apply one curve or value to all four channels,
 * or linearization lists stock per-channel curves by analogue gain region.
 * BPC is one setting or a list of them by analogue gain region. ABF lists
 * noise tables by the analogue gain they apply from, LSC 17x13 R, Gr, Gb, B
 * Q10 meshes by colour temperature. Absent blocks stay unset.
 *
 * \return 0 on success, or -EINVAL if a block is malformed
 */
int IspTuning::parse(const ValueNode &tuning)
{
	auto invalid = [](const char *name) {
		LOG(IPACamssTuning, Error) << "Invalid " << name << " tuning";
		return -EINVAL;
	};

	const ValueNode &linearization = algorithmTuning(tuning, "Linearization");
	if (linearization.contains("regions")) {
		if (!readRegions(linearization["regions"], &linearization_))
			return invalid("Linearization");
		params.linearization = linearizationParams(linearization_[0].gain[0]);
	} else if (linearization) {
		std::array<uint16_t, 8> knee;
		std::array<uint16_t, 9> base;
		std::array<uint32_t, 9> slope;
		if (!readArray(linearization["knee"], &knee) ||
		    !readArray(linearization["base"], &base) ||
		    !readArray(linearization["slope"], &slope))
			return invalid("Linearization");

		libcamera::camss::LinearizationParams &curves = params.linearization.emplace();
		curves.knee.fill(knee);
		curves.base.fill(base);
		curves.slopeQ11.fill(slope);
	}

	const ValueNode &demux = algorithmTuning(tuning, "Demux");
	if (demux) {
		libcamera::camss::DemuxParams &block = params.demux.emplace();
		uint16_t gain;
		if (!readValue(demux["gain"], &gain) ||
		    !readValue(demux["black"], &block.blackOffset))
			return invalid("Demux");
		block.gainQ10.fill(gain);
	}

	const ValueNode &bls = algorithmTuning(tuning, "Bls");
	if (bls) {
		/* Zero thresholds: every residual below the offset is black. */
		libcamera::camss::BlsParams &block = params.bls.emplace();
		if (!readValue(bls["offset"], &block.offset) ||
		    !readValue(bls["scale"], &block.scaleQ11))
			return invalid("Bls");
	}

	const ValueNode &bpc = algorithmTuning(tuning, "Bpc");
	if (bpc.contains("regions")) {
		libcamera::camss::BpcParams &block = params.bpc.emplace();
		block.ratioQ12.fill(4096);
		if (!readValue(bpc["black"], &block.blackLevel) ||
		    !readRegions(bpc["regions"], &bpc_))
			return invalid("Bpc");
		params.bpc = bpcParams(bpc_[0].gain[0]);
	} else if (bpc) {
		libcamera::camss::BpcParams &block = params.bpc.emplace();
		block.ratioQ12.fill(4096);
		if (!readValue(bpc["black"], &block.blackLevel) ||
		    !readValue(bpc["bpcOffset"], &block.bpcOffset) ||
		    !readValue(bpc["bccOffset"], &block.bccOffset) ||
		    !readValue(bpc["threshold"], &block.threshold) ||
		    !readValue(bpc["fmax"], &block.fmax) ||
		    !readValue(bpc["fmin"], &block.fmin) ||
		    !readValue(bpc["hotDisabled"], &block.hotDisabled) ||
		    !readValue(bpc["coldDisabled"], &block.coldDisabled) ||
		    !readValue(bpc["sameChannel"], &block.sameChannel))
			return invalid("Bpc");
	}

	const ValueNode &abf = algorithmTuning(tuning, "Abf");
	if (abf) {
		libcamera::camss::AbfParams &block = params.abf.emplace();
		bool valid = readArray(abf["radialAnchor"], &block.radialAnchor) &&
			     readArray(abf["radialBase"], &block.radialBase) &&
			     readArray(abf["radialSlope"], &block.radialSlope) &&
			     readArray(abf["radialShift"], &block.radialShift) &&
			     readValue(abf["black"], &block.blackLevel) &&
			     readValue(abf["bpcOffset"], &block.bpcOffset) &&
			     readValue(abf["noiseAnchor"], &block.noiseAnchor) &&
			     readValue(abf["noiseGap"], &block.noiseGap) &&
			     readArray(abf["noiseSlope"], &block.noiseSlope) &&
			     readArray(abf["noiseShift"], &block.noiseShift) &&
			     readArray(abf["curveOffset"], &block.curveOffset) &&
			     readArray(abf["pixelMatch"], &block.pixelMatch) &&
			     readArray(abf["distance"], &block.distance) &&
			     readValue(abf["fmax"], &block.fmax) &&
			     readValue(abf["fmin"], &block.fmin) &&
			     readValue(abf["maxShift"], &block.maxShift) &&
			     readValue(abf["minShift"], &block.minShift) &&
			     readValue(abf["crossPlane"], &block.crossPlane) &&
			     readValue(abf["singleBpc"], &block.singleBpc);

		for (const ValueNode &entry : abf["noise"].asList()) {
			AbfNoise &noise = abfNoise_.emplace_back();
			valid &= readValue(entry["gain"], &noise.gain) &&
				 readValue(entry["lo"], &noise.lo) &&
				 readArray(entry["levels"], &noise.levels);
			if (entry.contains("noiseSlope"))
				valid &= readArray(entry["noiseSlope"], &noise.noiseSlope.emplace());
			if (entry.contains("noiseShift"))
				valid &= readArray(entry["noiseShift"], &noise.noiseShift.emplace());
			if (entry.contains("maxShift"))
				valid &= readValue(entry["maxShift"], &noise.maxShift.emplace());
			if (entry.contains("minShift"))
				valid &= readValue(entry["minShift"], &noise.minShift.emplace());
		}

		if (!valid || abfNoise_.empty() ||
		    !std::is_sorted(abfNoise_.begin(), abfNoise_.end(),
				    [](const AbfNoise &a, const AbfNoise &b) {
					    return a.gain < b.gain;
				    }))
			return invalid("Abf");
	}

	/*
	 * One Lsc entry per sensor output size: the mesh covers one mode. The
	 * first entry is the default until configure() selects a size.
	 */
	for (const ValueNode &algorithm : tuning["algorithms"].asList()) {
		if (!algorithm.contains("Lsc"))
			continue;

		const ValueNode &lsc = algorithm["Lsc"];
		LscMode mode;
		std::array<uint16_t, 2> size;
		std::array<uint16_t, 2> subgrid;
		std::array<uint16_t, 2> offset;
		if (!readArray(lsc["size"], &size) || !readArray(lsc["subgrid"], &subgrid) ||
		    !readArray(lsc["offset"], &offset) ||
		    !readValue(lsc["interpolation"], &mode.block.interpolationFactor) ||
		    mode.sets.readYaml(lsc["sets"], "ct", "gains"))
			return invalid("Lsc");

		if (lsc.contains("fadeGain")) {
			std::array<double, 2> fade;
			if (!readArray(lsc["fadeGain"], &fade) || fade[0] >= fade[1])
				return invalid("Lsc");
			mode.fade = fade;
		}
		if (lsc.contains("torch") && mode.torch.emplace().readYaml(lsc["torch"], "ct", "gains"))
			return invalid("Lsc");
		if (lsc.contains("dark") &&
		    (mode.dark.emplace().readYaml(lsc["dark"], "ct", "gains") ||
		     !readArray(lsc["darkLux"], &mode.darkLux) || mode.darkLux[0] >= mode.darkLux[1]))
			return invalid("Lsc");

		mode.size = Size(size[0], size[1]);
		mode.block.subgridWidth = subgrid[0];
		mode.block.subgridHeight = subgrid[1];
		mode.block.offsetX = offset[0];
		mode.block.offsetY = offset[1];
		lscModes_.push_back(std::move(mode));
	}
	if (!lscModes_.empty())
		selectLsc(lscModes_.front().size);

	const ValueNode &gamma = algorithmTuning(tuning, "Gamma");
	if (gamma) {
		std::array<uint16_t, 65> curve;
		if (!readArray(gamma["curve"], &curve))
			return invalid("Gamma");
		params.gamma.fill(curve);
	}

	const ValueNode &gtm = algorithmTuning(tuning, "Gtm");
	if (gtm) {
		libcamera::camss::GtmParams &block = params.gtm.emplace();
		if (!readArray(gtm["base"], &block.base) ||
		    !readArray(gtm["slope"], &block.slope))
			return invalid("Gtm");
	}

	/* The serializer checks both against the hardware fields. */
	libcamera::camss::IspParams check = libcamera::camss::defaultIspParams();
	check.gamma = params.gamma;
	check.gtm = params.gtm;
	if (libcamera::camss::serializeIspParams(check).empty())
		return invalid("Gamma or Gtm");

	return 0;
}

/**
 * \brief Compute the statistics levels of the sensor pedestal and white
 *
 * \return The levels after the black processing, averaged over the channels
 */
SignalLevels IspTuning::signalLevels() const
{
	SignalLevels levels{ 0.0, 0.0 };

	for (unsigned int c = 0; c < 4; c++) {
		levels.black += libcamera::camss::bayerLevel(params, c, kSensorBlack) / 4.0;
		levels.white += libcamera::camss::bayerLevel(params, c, kSensorWhite) / 4.0;
	}

	return levels;
}

/**
 * \brief Select the noise table of an analogue gain
 * \param[in] gain The analogue gain
 *
 * Stock ABF34 interpolates between its gain regions; this takes the last
 * region whose gain is reached.
 *
 * \return The region index
 */
unsigned int IspTuning::abfRegion(double gain) const
{
	unsigned int region = 0;
	while (region + 1 < abfNoise_.size() && abfNoise_[region + 1].gain <= gain)
		region++;

	return region;
}

/**
 * \brief Complete the ABF template with a region's noise table
 * \param[in] region The region from abfRegion()
 *
 * \return The ABF block, with the stock ABF34 base and delta noise LUT
 */
libcamera::camss::AbfParams IspTuning::abfParams(unsigned int region) const
{
	libcamera::camss::AbfParams block = *params.abf;
	const AbfNoise &noise = abfNoise_[region];

	block.noiseLo = { noise.lo, noise.lo };
	block.noiseSlope = noise.noiseSlope.value_or(block.noiseSlope);
	block.noiseShift = noise.noiseShift.value_or(block.noiseShift);
	block.maxShift = noise.maxShift.value_or(block.maxShift);
	block.minShift = noise.minShift.value_or(block.minShift);
	for (unsigned int i = 0; i < block.noiseBase.size(); i++) {
		block.noiseBase[i] = noise.levels[i];
		block.noiseDelta[i] = std::min(511, std::abs(noise.levels[i + 1] - noise.levels[i]));
	}

	return block;
}

/**
 * \brief Set the stock noise filter table of the sensor mode
 * \param[in] table Single channel BPC flag, five radii, then for each gain
 * region its first and last total gain and the 99 region floats of abf34_ife;
 * empty for the tuning file's Abf
 *
 * The stock tuning has one table per sensor mode, and none of the rear modes
 * uses the default one, which the tuning file holds.
 *
 * \return False if the table is not valid, and the tuning file's is used
 */
bool IspTuning::setStockAbf(Span<const float> table)
{
	static constexpr size_t kHeader = 6, kRegion = 2 + 99;

	stockAbf_.reset();
	if (abfNoise_.empty())
		params.abf.reset();
	if (table.empty())
		return true;

	if (!params.demux || table.size() < kHeader + kRegion ||
	    (table.size() - kHeader) % kRegion ||
	    !std::all_of(table.begin(), table.end(), [](float v) { return std::isfinite(v); }))
		return false;

	StockAbf abf;
	abf.singleBpc = table[0];
	std::copy_n(&table[1], 5, abf.radius.begin());
	if (abf.radius[0] < 0 || abf.radius[4] != 1 ||
	    !std::is_sorted(abf.radius.begin(), abf.radius.end()))
		return false;
	for (size_t i = kHeader; i < table.size(); i += kRegion) {
		GainRegion<99> &region = abf.regions.emplace_back();
		std::copy_n(&table[i], 2, region.gain.begin());
		std::copy_n(&table[i + 2], 99, region.values.begin());
		/* No tuning of these sensors has a radial noise gain. */
		if (region.gain[0] > region.gain[1] ||
		    (i > kHeader && region.gain[0] < abf.regions.end()[-2].gain[1]) ||
		    !std::all_of(&region.values[88], &region.values[98],
				 [](double v) { return v == 1; }))
			return false;
	}

	stockAbf_ = std::move(abf);
	if (!params.abf)
		params.abf.emplace();
	return true;
}

/**
 * \brief Compute the noise filter block
 * \param[in] gain The total gain, analogue and digital
 *
 * With a stock table, blend the two regions the gain selects and convert the
 * result, as stock does (IFEABF34Interpolation, IFEABF34Setting). The centre
 * comes from the template.
 *
 * \return The ABF block
 */
libcamera::camss::AbfParams IspTuning::abf(double gain) const
{
	if (!stockAbf_)
		return abfParams(abfRegion(gain));

	auto rounded = [](double v, int max) {
		return static_cast<int>(std::clamp(std::floor(v + 0.5), 0.0, double(max)));
	};

	const auto [a, b, ratio] = regionPair(stockAbf_->regions, gain);
	std::array<double, 99> r;
	for (unsigned int i = 0; i < r.size(); i++)
		r[i] = a.values[i] + (b.values[i] - a.values[i]) * ratio;

	libcamera::camss::AbfParams block = *params.abf;
	block.blackLevel = params.demux->blackOffset;
	block.crossPlane = 1;
	block.singleBpc = stockAbf_->singleBpc;
	block.fmax = rounded(r[0], 63);
	block.fmin = rounded(r[1], 63);
	block.minShift = rounded(r[2], 14);
	block.maxShift = rounded(r[3], 14);
	block.bpcOffset = rounded(r[4], 4095);
	block.pixelMatch = { static_cast<uint8_t>(rounded(r[6], 4)),
			     static_cast<uint8_t>(rounded(r[5], 4)) };

	std::array<int, 65> levels;
	for (unsigned int i = 0; i < levels.size(); i++) {
		const double v = std::min(511.0, r[7 + i]) * r[98];
		levels[i] = rounded(v > 0 ? 8192 / v : 8192, 511);
	}
	for (unsigned int i = 0; i < block.noiseBase.size(); i++) {
		block.noiseBase[i] = levels[i];
		block.noiseDelta[i] = std::abs(levels[i + 1] - levels[i]);
	}

	for (unsigned int i = 0; i < block.distance.size(); i++) {
		static constexpr std::array<double, 3> kMax{ 4, 2, 1 };
		block.distance[i] = std::clamp(r[72 + i], i % 3 ? 0.0 : 1.0, kMax[i % 3]);
	}
	for (unsigned int i = 0; i < block.curveOffset.size(); i++)
		block.curveOffset[i] = rounded(r[78 + i], 64);

	/* Noise preservation: a line between two levels, with the largest shift that fits */
	const int gap = std::max(1, rounded(r[83] == r[82] ? 1 : r[83] - r[82], 1023));
	block.noiseAnchor = rounded(r[82], 1023);
	block.noiseGap = gap;
	for (unsigned int c = 0; c < 2; c++) {
		const int lo = rounded(r[84 + c] * 256, 256);
		const int delta = rounded(r[86 + c] * 256, 256) - lo;
		int shift = 10;
		while (shift && std::abs(delta * (1 << shift) / gap) > 256)
			shift--;
		block.noiseLo[c] = lo;
		block.noiseShift[c] = shift;
		block.noiseSlope[c] = std::clamp<long>(std::lround(delta * double(1 << shift) / gap),
						       -256, 256);
	}

	/* The radial gains are 1: only the lines between the squared radii count. */
	std::array<int, 5> anchors;
	for (unsigned int i = 0; i < anchors.size(); i++) {
		const double radius = stockAbf_->radius[i];
		anchors[i] = static_cast<float>(radius * radius) * 4095.0;
	}
	for (unsigned int i = 0; i < 4; i++) {
		const int width = std::clamp(anchors[i + 1] - anchors[i], 1, 4095);
		const int shift = std::log2(width * 255.0);
		block.radialAnchor[i] = anchors[i];
		for (unsigned int c = 0; c < 8; c += 4) {
			block.radialBase[c + i] = 255;
			block.radialSlope[c + i] = std::min(255, (1 << shift) / width);
			block.radialShift[c + i] = std::min(shift, 15);
		}
	}

	return block;
}

/**
 * \brief Select the lens shading tuning of a sensor output size
 * \param[in] size The sensor output size
 *
 * \return True if the tuning has lens shading tables for \a size
 */
bool IspTuning::selectLsc(const Size &size)
{
	for (const LscMode &mode : lscModes_) {
		if (mode.size != size)
			continue;

		params.lsc = mode.block;
		lscSize = mode.size;
		lsc_ = mode;
		return true;
	}

	return false;
}

/**
 * \brief Compute the lens shading gains
 * \param[in] temperature The colour temperature
 * \param[in] gain The analogue gain
 * \param[in] lux The light index, if known
 * \param[in] torch The torch is lit
 *
 * Interpolate the meshes by colour temperature, then between those of the light
 * and of the dark by the light index, as the stock tuning tree does. The torch
 * has meshes of its own there, for all light. Without meshes for the dark, fade
 * to unity between the fadeGain analogue gains, as the soft IPA approximates
 * them.
 *
 * \return The LSC block
 */
libcamera::camss::LscParams IspTuning::lscParams(unsigned int temperature, double gain,
						 std::optional<double> lux, bool torch)
{
	torch = torch && hasTorchLsc();
	double strength = 1.0;
	if (lsc_->fade && !lsc_->dark && !torch)
		strength = std::clamp(((*lsc_->fade)[1] - gain) /
				      ((*lsc_->fade)[1] - (*lsc_->fade)[0]), 0.0, 1.0);
	strength = std::round(strength * kLscFadeSteps) / kLscFadeSteps;

	libcamera::camss::LscParams block = *params.lsc;
	Matrix<float, 4, libcamera::camss::kLscNodes> mesh =
		(torch ? *lsc_->torch : lsc_->sets).getInterpolated(temperature);
	if (lsc_->dark && lux && !torch) {
		const auto &[from, to] = lsc_->darkLux;
		const float dark = std::clamp((*lux - from) / (to - from), 0.0, 1.0);
		if (dark > 0)
			mesh = mesh * (1 - dark) + lsc_->dark->getInterpolated(temperature) * dark;
	}
	for (unsigned int c = 0; c < 4; c++) {
		for (unsigned int i = 0; i < libcamera::camss::kLscNodes; i++)
			block.gains[c][i] = std::clamp<long>(std::lround(1024 + (mesh[c][i] - 1024) * strength),
							     1024, 8191);
	}

	return block;
}

/**
 * \brief Compute the linearization curves of an analogue gain
 * \param[in] gain The analogue gain
 *
 * With stock gain regions, blend the two regions the gain selects as CamX
 * does: interpolate the knees, take each region's curve at them, blend, and
 * derive the segment slopes (CalculateDelta, no pedestal). Knees, bases and
 * Q11 slopes are rounded to the 14-bit setting domain.
 *
 * \return The linearization block, or the fixed one of the tuning
 */
std::optional<libcamera::camss::LinearizationParams>
IspTuning::linearizationParams(double gain) const
{
	if (linearization_.empty())
		return params.linearization;

	static constexpr double kMax = 16383;
	auto rounded = [](double v) {
		return static_cast<uint32_t>(std::clamp(std::floor(v + 0.5), 0.0, kMax));
	};

	const auto [a, b, ratio] = regionPair(linearization_, gain);
	libcamera::camss::LinearizationParams block;
	for (unsigned int c = 0; c < 4; c++) {
		const double *ka = &a.values[17 * c], *ba = ka + 8;
		const double *kb = &b.values[17 * c], *bb = kb + 8;
		std::array<double, 8> knee;
		std::array<double, 9> base;
		base[0] = ba[0] + (bb[0] - ba[0]) * ratio;
		for (unsigned int i = 0; i < 8; i++) {
			knee[i] = ka[i] + (kb[i] - ka[i]) * ratio;
			double ya = linearize(ka, ba, knee[i]);
			base[i + 1] = std::clamp(ya + (linearize(kb, bb, knee[i]) - ya) * ratio,
						 0.0, kMax);
		}

		std::array<double, 9> slope;
		slope[0] = knee[0] < 1e-9 ? 1.0 : (base[1] - base[0]) / knee[0];
		for (unsigned int i = 1; i < 8; i++) {
			double width = knee[i] - knee[i - 1];
			slope[i] = width < 1e-9 ? 0.0 : (base[i + 1] - base[i]) / width;
		}
		slope[8] = knee[7] < kMax ? (kMax - base[8]) / (kMax - knee[7]) : 0.0;

		for (unsigned int i = 0; i < 9; i++) {
			if (i < 8)
				block.knee[c][i] = rounded(knee[i]);
			block.base[c][i] = rounded(base[i]);
			block.slopeQ11[c][i] = rounded(slope[i] * 2048);
		}
	}

	return block;
}

/**
 * \brief Compute the bad pixel correction of an analogue gain
 * \param[in] gain The analogue gain
 *
 * With stock gain regions, the disables come from the lower region and the
 * numeric fields blend in the gap between regions, quantized as the stock
 * BPCBCC50 calculation does. The white balance ratios stay to be completed.
 *
 * \return The BPC block, or the fixed one of the tuning
 */
std::optional<libcamera::camss::BpcParams> IspTuning::bpcParams(double gain) const
{
	if (bpc_.empty())
		return params.bpc;

	const auto [a, b, ratio] = regionPair(bpc_, gain);
	auto value = [&](unsigned int i, double high) {
		double v = a.values[i] + (b.values[i] - a.values[i]) * ratio;
		return static_cast<uint16_t>(std::clamp(std::floor(v + 0.5), 0.0, high));
	};

	libcamera::camss::BpcParams block = *params.bpc;
	block.hotDisabled = a.values[0] >= 1;
	block.coldDisabled = a.values[1] >= 1;
	block.sameChannel = a.values[2] >= 1;
	block.fmax = std::max<uint16_t>(64, value(3, 127));
	block.fmin = value(4, 64);
	block.bpcOffset = value(5, 16383);
	block.bccOffset = value(6, 16383);
	block.threshold = value(7, 8191);

	return block;
}

namespace {

/*
 * Sweep shape: 16 coarse codes over the range, then a fine pass at a quarter
 * of the coarse step over the coarse best code +-1 coarse step.
 */
constexpr int32_t kCoarsePositions = 16;
constexpr int32_t kFineDivisions = 4;

/*
 * Frames to ignore after the start, as AE settles in about 8 frames on the
 * device (evidence/20261106-camss-0032) and the focus measure is only
 * normalised for the brightness, not for the noise of a changing gain.
 */
constexpr uint32_t kStartupFrames = 15;

/* Focused needs the best sample 1.5 times the sweep's floor (0012 P7). */
constexpr double kFocusedRatio = 1.5;

/*
 * The constants below are choices, checked by test/ipa/camss-af-loop.cpp.
 *
 * A probe steps half a coarse step to either side, 48 codes on the IMX363:
 * enough to show a slope, and still nearly sharp. Contrast within 10 % over a
 * probe shows none.
 */
constexpr int32_t kProbeDivisions = 2;
constexpr double kFlatRatio = 1.1;

/*
 * Continuous mode checks the focus when the contrast fell below 40 % of that in
 * focus: hand shake alone halves it, and moire spread it by 4 in a clip of the
 * Pixel 4a. It takes the third best of 10 frames, as motion blur only lowers
 * the contrast. The contrast in focus follows a rise slowly. When the last scan
 * failed, a rise to 2.5 times is something to focus on.
 */
constexpr size_t kMonitorFrames = 10;
constexpr size_t kMonitorRank = 2;
constexpr double kContrastLoss = 0.4;
constexpr double kContrastGain = 2.5;
constexpr double kBaselineRise = 16;

/*
 * Contrast below a third of the last in focus is no focus: a scan that ends
 * there, or below half of its own peak, met a moving scene and runs again, up
 * to twice. It failed when its peak is gone then, too.
 */
constexpr double kDefocused = 3.0;
constexpr unsigned int kRetries = 2;

/* The brightness is stable when it stays within 15 % over 5 frames. */
constexpr size_t kBrightnessFrames = 5;
constexpr double kBrightnessChange = 1.15;

/*
 * Phase detection counts when five estimates agree within a coarse step, with
 * no more than one step of a scan (four frames) between two of them. It
 * corrects the focus when all are off to the same side by a quarter coarse step
 * (24 codes on the IMX363, where the estimate and the contrast peak were
 * measured 18 codes apart). It has the say over the contrast for 10 frames
 * after the last agreement.
 */
constexpr size_t kPhaseFrames = 5;
constexpr uint32_t kPhaseGap = 4;
constexpr int32_t kPhaseDivisions = 4;
constexpr uint32_t kPhaseHold = 10;

std::vector<int32_t> sweep(int32_t from, int32_t to, int32_t step)
{
	std::vector<int32_t> codes;
	for (int32_t code = from; code < to; code += step)
		codes.push_back(code);
	codes.push_back(to);
	return codes;
}

} /* namespace */

/**
 * \brief Read the autofocus tuning
 * \param[in] tuning The Af algorithm tuning, or an empty node
 *
 * lensRange is the safe actuator code interval to sweep, such as the module
 * EEPROM's infinity and macro codes. It is not a distance calibration.
 * settleFrames is the lens age, in frames from the frame start the lens was
 * written at, from which a frame shows the new position.
 *
 * \return 0 on success, -EINVAL for an invalid tuning
 */
int Af::parseTuningData(const ValueNode &tuning)
{
	if (tuning.contains("lensRange")) {
		auto range = tuning["lensRange"].get<std::vector<int32_t>>();
		if (!range || range->size() != 2 || (*range)[0] >= (*range)[1]) {
			LOG(IPACamssAf, Error) << "Invalid lensRange";
			return -EINVAL;
		}
		lensRange_ = { (*range)[0], (*range)[1] };
	}

	uint32_t settle = tuning["settleFrames"].get<uint32_t>(2);
	if (!settle || settle > 30) {
		LOG(IPACamssAf, Error) << "Invalid settleFrames";
		return -EINVAL;
	}
	settleFrames_ = settle;

	return 0;
}

/**
 * \brief Enable autofocus for a focus lens
 * \param[in] lensControls The lens controls, empty without a lens
 * \param[in] crop Sensor crop in active array pixels, empty without window support
 * \return True when autofocus is available
 */
bool Af::configure(const ControlInfoMap &lensControls, const Rectangle &crop)
{
	region_ = libcamera::camss::AfRegion(crop);
	min_ = max_ = 0;

	auto lens = lensControls.find(V4L2_CID_FOCUS_ABSOLUTE);
	if (lens == lensControls.end())
		return false;

	int32_t min = lens->second.min().get<int32_t>();
	int32_t max = lens->second.max().get<int32_t>();
	if (lensRange_) {
		if (lensRange_->first < min || lensRange_->second > max) {
			LOG(IPACamssAf, Error)
				<< "lensRange outside the lens codes " << min
				<< ".." << max << ", autofocus disabled";
			return false;
		}
		std::tie(min, max) = *lensRange_;
	}
	if (max <= min)
		return false;

	min_ = min;
	max_ = max;
	coarseStep_ = (max - min + kCoarsePositions - 2) / (kCoarsePositions - 1);
	if (target_ && (*target_ < min_ || *target_ > max_))
		target_.reset();

	LOG(IPACamssAf, Info)
		<< "Autofocus over lens codes " << min_ << ".." << max_
		<< ", settle " << settleFrames_ << " frames";
	return true;
}

void Af::controls(ControlInfoMap::Map *ctrls) const
{
	(*ctrls)[&controls::AfMode] =
		ControlInfo(std::vector<ControlValue>{ ControlValue(controls::AfModeAuto),
						       ControlValue(controls::AfModeContinuous) },
			    ControlValue(controls::AfModeContinuous));
	if (region_.supported()) {
		(*ctrls)[&controls::AfMetering] =
			ControlInfo(controls::AfMeteringValues, ControlValue(controls::AfMeteringAuto));
		(*ctrls)[&controls::AfWindows] =
			ControlInfo(Rectangle{}, region_.crop(), Span<const Rectangle, 1>{ { Rectangle{} } });
	}
	(*ctrls)[&controls::AfTrigger] =
		ControlInfo(controls::AfTriggerValues,
			    ControlValue(controls::AfTriggerStart));
}

/*
 * Start a session: the frame counts restart, the mode and the lens persist.
 * Continuous mode scans at once, Auto waits for a trigger.
 */
void Af::start(const ControlList &controls)
{
	region_ = libcamera::camss::AfRegion(region_.crop());
	firstFrame_.reset();
	lastFrame_.reset();
	state_ = controls::AfStateIdle;
	reference_ = 0.0;
	brightness_.clear();
	phases_.clear();
	phaseFrame_.reset();
	verdict_.reset();

	queueRequest(controls);
	if (enabled() && mode_ == controls::AfModeContinuous &&
	    state_ != controls::AfStateScanning)
		scan("start");
}

bool Af::queueRequest(const ControlList &controls)
{
	if (!enabled())
		return false;

	const bool changed = region_.update(controls);
	const auto mode = controls.get(controls::AfMode);
	if (mode && *mode != mode_ &&
	    (*mode == controls::AfModeAuto || *mode == controls::AfModeContinuous)) {
		mode_ = *mode;
		if (mode_ == controls::AfModeContinuous) {
			scan("mode");
		} else {
			/* Lock at the best focus of an unfinished scan. */
			if (target_)
				moveTo(state_ == controls::AfStateScanning && !verdict_ && bestCode_
					       ? *bestCode_ : goal_, false);
			state_ = controls::AfStateIdle;
			verdict_.reset();
		}
	} else if (changed) {
		/* Do not mix samples from different windows in a sweep. */
		if (mode_ == controls::AfModeContinuous || state_ == controls::AfStateScanning)
			scan("window");
		else
			state_ = controls::AfStateIdle;
	}

	/*
	 * AfTrigger applies to Auto mode only: Start is ignored during a scan,
	 * Cancel outside one. The lens stays on cancel.
	 */
	const auto trigger = controls.get(controls::AfTrigger);
	if (trigger && mode_ == controls::AfModeAuto) {
		bool scanning = state_ == controls::AfStateScanning;
		if (*trigger == controls::AfTriggerStart && !scanning) {
			scan("trigger");
			deadline_ = Clock::now() + kTriggerTimeout;
		} else if (*trigger == controls::AfTriggerCancel && scanning) {
			state_ = controls::AfStateIdle;
			verdict_.reset();
			moveTo(*target_, false);
		}
	}

	return changed;
}

void Af::resume(const Af &last)
{
	/* Only one of them has a manual mode. Auto without a trigger holds the lens too. */
	mode_ = last.mode_ == controls::AfModeManual ? static_cast<int32_t>(controls::AfModeAuto)
						     : last.mode_;
	state_ = controls::AfStateIdle;
	target_ = last.target_;
	if (target_)
		target_ = std::clamp(*target_, min_, max_);
	goal_ = target_.value_or(0);
}

void Af::setTarget(int32_t code)
{
	goal_ = std::clamp(code, min_, max_);
	target_ = goal_;
}

bool Af::expire(Clock::time_point now)
{
	if (!deadline_ || mode_ != controls::AfModeAuto || state_ != controls::AfStateScanning) {
		deadline_.reset();
		return false;
	}
	if (now < *deadline_)
		return false;

	LOG(IPACamssAf, Warning) << "The scan did not end in time";
	deadline_.reset();
	verdict_.reset();
	if (target_)
		moveTo(*target_, false);
	state_ = controls::AfStateFailed;
	return true;
}

/*
 * Start a scan. \a monitored is a check of the focus by the scene monitor,
 * which ends where it began when it finds no slope; the others look further.
 */
void Af::scan(const char *reason, bool monitored)
{
	scans_++;
	state_ = controls::AfStateScanning;
	reason_ = reason;
	monitored_ = monitored;
	/* Another window has another contrast, and maybe another measure. */
	if (!monitored)
		reference_ = 0.0;
	retries_ = 0;
	contrastOnly_ = false;
	samples_.clear();
	floor_ = std::numeric_limits<double>::infinity();
	best_ = 0.0;
	bestCode_ = target_;
	verdict_.reset();
	baseline_.reset();
	window_.clear();
	phases_.clear();
	LOG(IPACamssAf, Debug) << "Scan: " << reason;

	/* The lens is somewhere in range: look around it first. */
	if (target_) {
		const int32_t step = std::max(1, coarseStep_ / kProbeDivisions);
		pass_ = Pass::Probe;
		origin_ = *target_;
		if (origin_ - step < min_)
			positions_ = { origin_, origin_ + step, origin_ + 2 * step };
		else if (origin_ + step > max_)
			positions_ = { origin_, origin_ - step, origin_ - 2 * step };
		else
			positions_ = { origin_, origin_ + step, origin_ - step };
		for (int32_t &code : positions_)
			code = std::clamp(code, min_, max_);
		moveTo(positions_[0], true);
		return;
	}

	pass_ = Pass::Coarse;
	positions_ = sweep(min_, max_, coarseStep_);
	/* Start near calibrated mid-travel so phase can settle during AE
	 * startup. Preserve every coarse sample for contrast fallback.
	 */
	if (phaseStart_ && *phaseStart_ >= min_ && *phaseStart_ <= max_) {
		auto first = std::min_element(positions_.begin(), positions_.end(),
					      [&](int32_t a, int32_t b) {
						      return std::abs(a - *phaseStart_) < std::abs(b - *phaseStart_);
					      });
		std::rotate(positions_.begin(), first, positions_.end());
	}
	moveTo(positions_[0], false);
}

/*
 * Move the lens, at once or in continuous mode by at most half a coarse step
 * per frame, so that a recording shows no jump.
 */
void Af::moveTo(int32_t code, bool smooth)
{
	goal_ = code;
	if (smooth && target_ && mode_ == controls::AfModeContinuous)
		advance();
	else
		target_ = code;
}

void Af::advance()
{
	const int32_t step = std::max(1, coarseStep_ / kProbeDivisions);
	if (target_)
		target_ = *target_ + std::clamp(goal_ - *target_, -step, step);
}

/**
 * \brief Take the exposure and brightness of a frame
 * \param[in] exposure The exposure time times gain, in any unit
 * \param[in] level The mean raw level
 *
 * The scene monitor waits while they change, as contrast then does too.
 */
void Af::brightness(double exposure, double level)
{
	brightness_.emplace_back(exposure, level);
	if (brightness_.size() > kBrightnessFrames)
		brightness_.pop_front();
}

bool Af::brightnessStable() const
{
	if (brightness_.empty())
		return true;

	const auto [e0, e1] = std::minmax_element(brightness_.begin(), brightness_.end(),
						  [](auto &a, auto &b) { return a.first < b.first; });
	const auto [l0, l1] = std::minmax_element(brightness_.begin(), brightness_.end(),
						  [](auto &a, auto &b) { return a.second < b.second; });
	return e1->first <= e0->first * kBrightnessChange &&
	       l1->second <= l0->second * kBrightnessChange;
}

/**
 * \brief Take the focus measure of a frame
 * \param[in] frame The frame sequence
 * \param[in] measure The frame's focus measure
 * \param[in] lensCode The lens code last written at or before the frame start
 * \param[in] lensAge The frames from that write to the start of this frame
 */
void Af::process(uint32_t frame, double measure, int32_t lensCode,
		 double lensAge)
{
	/* Each frame counts once and in order (0021), late ones never. */
	if (!enabled() || (lastFrame_ && frame <= *lastFrame_))
		return;
	lastFrame_ = frame;
	if (!firstFrame_)
		firstFrame_ = frame;

	advance();

	if (frame - *firstFrame_ < kStartupFrames || !target_ ||
	    lensCode != goal_ || lensAge < settleFrames_ ||
	    !std::isfinite(measure) || measure < 0)
		return;

	if (verdict_) {
		verify(measure);
		return;
	}
	if (state_ != controls::AfStateScanning) {
		if (mode_ == controls::AfModeContinuous)
			monitor(measure);
		return;
	}

	/* The first sample counts even if it is black. */
	if (measure > best_ || !bestCode_) {
		best_ = measure;
		bestCode_ = lensCode;
	}
	samples_.push_back({ lensCode, measure });
	if (pass_ == Pass::Climb)
		climb();
	else if (samples_.size() < positions_.size())
		moveTo(positions_[samples_.size()], pass_ == Pass::Probe);
	else if (pass_ == Pass::Probe)
		finishProbe();
	else
		finishPass();
}

/*
 * The lens settled at the result of a scan or phase correction. A frame has to
 * confirm the contrast before Focused is reported.
 */
void Af::verify(double measure)
{
	/* Phase detection found it without a contrast to compare with. */
	if (*verdict_ == controls::AfStateFocused && best_ > 0) {
		/* When it is gone the scene moved during the scan: look again. */
		const bool gone = measure * 2 < best_;
		if (retries_ < kRetries && (gone || measure * kDefocused < reference_)) {
			const unsigned int retries = retries_ + 1;
			scan("retry", monitored_);
			retries_ = retries;
			return;
		}
		if (gone)
			verdict_ = controls::AfStateFailed;
	}

	/* Report the result, seed the monitor. */
	state_ = *verdict_;
	verdict_.reset();
	contrastOnly_ = false;
	baseline_ = measure;
	seeded_ = true;
	if (state_ == controls::AfStateFocused)
		reference_ = measure;
}

/**
 * \brief Take a phase detection estimate of the in-focus lens code
 * \param[in] frame The sequence of the phase-detect frame, which has its own count
 * \param[in] lensCode The lens code PDAF puts in focus
 *
 * A confident estimate replaces the rest of the first coarse sweep, the fine
 * sweep then runs around it. After that, estimates that agree end a scan, or
 * in continuous mode correct the focus, by moving the lens straight there.
 * Those that contradict each other are ignored, and the contrast decides.
 *
 * The caller converts phase into an absolute lens control position, and only
 * passes estimates of frames exposed with the lens settled. Estimates from
 * before and after a move are therefore comparable.
 */
void Af::pdafEstimate(uint32_t frame, int32_t lensCode)
{
	const bool scanning = state_ == controls::AfStateScanning;
	if (!enabled() || !target_ || verdict_ || contrastOnly_ ||
	    (!scanning && mode_ != controls::AfModeContinuous))
		return;

	const bool coarse = scanning && pass_ == Pass::Coarse;
	/* Clipping an impossible estimate can strand the fine scan at a stop. */
	if (lensCode < min_ || lensCode > max_) {
		contrastOnly_ = coarse;
		phases_.clear();
		return;
	}
	if (scanning && pass_ == Pass::Fine)
		return;
	if (coarse) {
		LOG(IPACamssAf, Debug) << "PDAF estimate " << lensCode;
		best_ = 0.0;
		bestCode_ = lensCode;
		refine(lensCode);
		return;
	}

	if (!phases_.empty() && frame - phaseSequence_ > kPhaseGap)
		phases_.clear();
	phaseSequence_ = frame;
	phases_.push_back(lensCode);
	if (phases_.size() > kPhaseFrames)
		phases_.pop_front();
	const auto [low, high] = std::minmax_element(phases_.begin(), phases_.end());
	if (phases_.size() < kPhaseFrames || *high - *low > coarseStep_)
		return;

	phaseFrame_ = lastFrame_;
	const int32_t deadband = std::max(1, coarseStep_ / kPhaseDivisions);
	if (!scanning && *low <= goal_ + deadband && *high >= goal_ - deadband)
		return;

	const int32_t code = std::lround(std::accumulate(phases_.begin(), phases_.end(), 0.0) /
					 phases_.size());
	LOG(IPACamssAf, Debug) << "PDAF moves " << goal_ << " to " << code;
	if (!scanning) {
		reason_ = "phase";
		/* A correction that one frame completes stays Focused. */
		if (state_ != controls::AfStateFocused ||
		    std::abs(code - goal_) > coarseStep_ / kProbeDivisions)
			state_ = controls::AfStateScanning;
	}
	pass_ = Pass::Probe;
	best_ = 0.0;
	baseline_.reset();
	conclude(code, true);
}

/* Sweep finely around a lens code, one coarse step either side. */
void Af::refine(int32_t centre)
{
	pass_ = Pass::Fine;
	positions_ = sweep(std::max(min_, centre - coarseStep_),
			   std::min(max_, centre + coarseStep_),
			   std::max(1, coarseStep_ / kFineDivisions));
	samples_.clear();
	moveTo(positions_[0], false);
	LOG(IPACamssAf, Debug)
		<< "Refining around " << centre << ": "
		<< positions_.front() << ".." << positions_.back();
}

size_t Af::bestSample() const
{
	return std::max_element(samples_.begin(), samples_.end(),
				[](const Sample &a, const Sample &b) { return a.measure < b.measure; }) -
	       samples_.begin();
}

/*
 * The vertex of the parabola through the best sample and its neighbours in a
 * list sorted by code (0012 P4). Wide steps span the bell of the focus curve,
 * whose logarithm is the parabola.
 */
double Af::peak(size_t best, bool logarithmic) const
{
	if (!best || best + 1 >= samples_.size())
		return samples_[best].code;

	auto value = [&](size_t i) {
		const double y = samples_[i].measure;
		return logarithmic ? std::log(std::max(y, samples_[best].measure * 1e-3)) : y;
	};
	double x0 = samples_[best - 1].code, x1 = samples_[best].code, x2 = samples_[best + 1].code;
	double y0 = value(best - 1), y1 = value(best), y2 = value(best + 1);
	double num = (x1 - x0) * (x1 - x0) * (y1 - y2) - (x1 - x2) * (x1 - x2) * (y1 - y0);
	double den = (x1 - x0) * (y1 - y2) - (x1 - x2) * (y1 - y0);
	return den > 0 ? std::clamp(x1 - 0.5 * num / den, x0, x2) : x1;
}

/* Keep scanning until a frame shows the lens settled at the result. */
void Af::conclude(double code, bool focused)
{
	moveTo(std::clamp<int32_t>(std::lround(code), min_, max_), pass_ != Pass::Fine);
	verdict_ = focused ? controls::AfStateFocused : controls::AfStateFailed;
	window_.clear();
	phases_.clear();

	LOG(IPACamssAf, Info)
		<< (focused ? "Focused" : "Focus failed") << " at lens code "
		<< goal_ << ", peak " << best_ << ", floor " << floor_
		<< " (" << reason_ << ")";
}

void Af::finishPass()
{
	size_t best = bestSample();
	for (const Sample &sample : samples_)
		floor_ = std::min(floor_, sample.measure);

	if (pass_ == Pass::Coarse) {
		refine(samples_[best].code);
		return;
	}

	if (samples_[best].measure > floor_ * kFocusedRatio)
		conclude(peak(best, false), true);
	else
		conclude(*bestCode_, false);
}

/* Three samples around the lens: at the peak, on a slope, or nothing to see */
void Af::finishProbe()
{
	const double centre = samples_[0].measure;
	std::sort(samples_.begin(), samples_.end(),
		  [](const Sample &a, const Sample &b) { return a.code < b.code; });
	const size_t best = bestSample();
	floor_ = std::min({ samples_[0].measure, samples_[1].measure, samples_[2].measure });

	if (best_ > floor_ * kFlatRatio && best == 1) {
		conclude(peak(best, true), true);
		return;
	}
	/* Texture without a slope, as good as it was: stay. */
	if (best_ <= floor_ * kFlatRatio && reference_ > 0 && centre * kDefocused > reference_) {
		conclude(origin_, true);
		return;
	}

	pass_ = Pass::Climb;
	climb();
}

/*
 * Walk from the samples around the lens towards the peak, by the last sample
 * on the better side, until the contrast fell to 1 / kFocusedRatio of the best
 * behind the peak, then make sure that it also falls on the other side.
 */
void Af::climb()
{
	std::sort(samples_.begin(), samples_.end(),
		  [](const Sample &a, const Sample &b) { return a.code < b.code; });
	const size_t best = bestSample();
	const Sample low = samples_.front(), high = samples_.back();
	floor_ = std::min(low.measure, high.measure);

	/* No contrast at all is open too. */
	auto open = [&](const Sample &end, int32_t limit) {
		return end.code != limit && end.measure * kFocusedRatio >= best_;
	};
	/* The better end first, then the one that is not clearly lower. */
	const bool up = high.measure >= low.measure;
	const bool openUp = open(high, max_);
	const bool openDown = open(low, min_);
	if (openUp && (up || !openDown)) {
		moveTo(std::min(max_, high.code + coarseStep_), true);
		return;
	}
	if (openDown) {
		moveTo(std::max(min_, low.code - coarseStep_), true);
		return;
	}

	for (const Sample &sample : samples_)
		floor_ = std::min(floor_, sample.measure);
	if (best_ > floor_ * kFocusedRatio) {
		conclude(peak(best, true), true);
		return;
	}
	/* No peak: back to the start unless another place was clearly better. */
	const auto origin = std::find_if(samples_.begin(), samples_.end(),
					 [&](const Sample &s) { return s.code == origin_; });
	const bool better = origin == samples_.end() || best_ > origin->measure * kFlatRatio;
	conclude(better ? *bestCode_ : origin_, false);
}

/*
 * The scene monitor: check the focus on a lasting change of the contrast only,
 * and not while phase detection watches it or the brightness is changing. The
 * contrast to compare with does not follow a decline, which would hide a slowly
 * moving subject.
 */
void Af::monitor(double measure)
{
	window_.push_back(measure);
	if (window_.size() > kMonitorFrames)
		window_.pop_front();
	if (window_.size() < kMonitorFrames)
		return;

	std::vector<double> sorted(window_.begin(), window_.end());
	std::nth_element(sorted.begin(), sorted.begin() + kMonitorRank, sorted.end(), std::greater<>());
	const double contrast = sorted[kMonitorRank];
	/* Phase detection watches the focus: take its contrast, then wait. */
	const uint32_t phaseAge = phaseFrame_ ? *lastFrame_ - *phaseFrame_ : kPhaseHold;
	if (!baseline_ || phaseAge <= 1)
		baseline_ = contrast;
	if (phaseAge < kPhaseHold)
		return;

	const bool focused = state_ == controls::AfStateFocused;
	if (contrast >= *baseline_ * kContrastLoss && (focused || contrast <= *baseline_ * kContrastGain)) {
		if (seeded_)
			baseline_ = contrast;
		else if (focused && contrast > *baseline_)
			baseline_ = *baseline_ + (contrast - *baseline_) / kBaselineRise;
		seeded_ = false;
		return;
	}
	if (!brightnessStable())
		return;
	if (focused)
		reference_ = *baseline_;

	scan(contrast < *baseline_ ? "contrast loss" : "contrast gain", true);
}

} /* namespace ipa::camss */

} /* namespace libcamera */
