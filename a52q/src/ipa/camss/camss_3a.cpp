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
 * include/uapi/linux/qcom-camss-config.h, as tools/camss_bhist.py reads them.
 */
constexpr uint32_t kQcisVersion = 1;
constexpr size_t kContainerHeaderSize = 8;
constexpr size_t kBlockHeaderSize = 8;
constexpr uint16_t kBlockBhist = 1;
constexpr uint16_t kBlockAwbBg = 0x8001;
constexpr uint16_t kBlockStockBhist = 0x8004;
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
/* And the steps of the lux index, where that selects the mesh */
constexpr double kLscLuxStep = 5;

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
		region.sum[c] = read<uint32_t>(data, 4 * c);
		region.count[c] = read<uint16_t>(data, 16 + 2 * c);
	}

	return region;
}

/**
 * \brief Locate the statistics used by AE and AWB in a QCIS buffer
 * \param[in] data The statistics buffer
 * \param[out] stats The histogram and grid, referencing \a data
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
		} else if (type == kBlockStockBhist) {
			stats->stock = true;
		} else if (type == kBlockAwbBg) {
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

			/*
			 * The kernel marks the stock profile's scale unverified,
			 * its sums are those of Android: 14-bit, as measured.
			 */
			if (!stats->stock &&
			    (read<uint32_t>(block, 8) & kBgScaleUnverified ||
			     read<uint8_t>(block, 47) != kBgMeasuredSampleBits))
				continue;

			stats->grid = BgGrid(block.subspan(kBgHeaderSize), samples);
		}
	}

	if (stats->stock && stats->grid) {
		/*
		 * ponytail: 3072 region means stand in for a per-quad
		 * histogram, so AE sees highlights inside a region averaged.
		 * Only the fallback without the stock daemon.
		 */
		stats->gridHistogram.assign(kHistogramBins, 0);
		for (unsigned int i = 0; i < stats->grid->size(); i++) {
			BgGrid::Region region = stats->grid->region(i);
			double level = 0;

			for (unsigned int ch = 0; ch < 4; ch++)
				level += region.count[ch]
				       ? static_cast<double>(region.sum[ch]) / region.count[ch]
				       : 1023 * 16;

			unsigned int bin = std::clamp<long>(std::lround(level / 4 / 16),
							    0, kHistogramBins - 1);
			stats->gridHistogram[bin]++;
		}
		stats->histogram = stats->gridHistogram;
	}

	return 0;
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
 * \brief Read the Bayer-stage blocks of a tuning file
 * \param[in] tuning The tuning file
 *
 * Linearization, demux and BLS apply one curve or value to all four channels.
 * ABF lists noise tables by the analogue gain they apply from, LSC 17x13 R,
 * Gr, Gb, B Q10 meshes by colour temperature. Absent blocks stay unset.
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
	if (linearization) {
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
	if (bpc) {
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
		}

		if (!valid || abfNoise_.empty() ||
		    !std::is_sorted(abfNoise_.begin(), abfNoise_.end(),
				    [](const AbfNoise &a, const AbfNoise &b) {
					    return a.gain < b.gain;
				    }))
			return invalid("Abf");
	}

	/* One block for each sensor mode */
	for (const ValueNode &algorithm : tuning["algorithms"].asList()) {
		if (!algorithm.contains("Lsc"))
			continue;

		const ValueNode &lsc = algorithm["Lsc"];
		LscMode &mode = lscModes_.emplace_back();
		std::array<uint16_t, 2> size;
		std::array<uint16_t, 2> subgrid;
		std::array<uint16_t, 2> offset;
		mode.photo = lsc.contains("photo");
		mode.byLux = lsc["sets"].size() && lsc["sets"][0].contains("lux");
		if (!readArray(lsc["size"], &size) || !readArray(lsc["subgrid"], &subgrid) ||
		    !readArray(lsc["offset"], &offset) ||
		    !readValue(lsc["interpolation"], &mode.block.interpolationFactor) ||
		    mode.sets.readYaml(lsc["sets"], mode.byLux ? "lux" : "ct", "gains"))
			return invalid("Lsc");

		if (lsc.contains("fadeGain")) {
			std::array<double, 2> fade;
			if (!readArray(lsc["fadeGain"], &fade) || fade[0] >= fade[1])
				return invalid("Lsc");
			mode.fade = fade;
		}
		if (lsc.contains("tintlessLux") && !readArray(lsc["tintlessLux"], &mode.tintlessLux))
			return invalid("Lsc");

		mode.size = Size(size[0], size[1]);
		mode.block.subgridWidth = subgrid[0];
		mode.block.subgridHeight = subgrid[1];
		mode.block.offsetX = offset[0];
		mode.block.offsetY = offset[1];
	}
	if (!lscModes_.empty())
		selectLsc(lscModes_[0].size);

	for (const ValueNode &mode : algorithmTuning(tuning, "Sensitivity")["modes"].asList()) {
		std::array<uint16_t, 2> size;
		double factor;
		if (!readArray(mode["size"], &size) || !readValue(mode["factor"], &factor) ||
		    factor <= 0)
			return invalid("Sensitivity");
		sensitivity_.emplace_back(Size(size[0], size[1]), factor);
	}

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
	for (unsigned int i = 0; i < block.noiseBase.size(); i++) {
		block.noiseBase[i] = noise.levels[i];
		block.noiseDelta[i] = std::min(511, std::abs(noise.levels[i + 1] - noise.levels[i]));
	}

	return block;
}

bool IspTuning::selectLsc(const Size &size)
{
	for (size_t i = 0; i < lscModes_.size(); i++) {
		if (lscModes_[i].size != size || lscModes_[i].photo)
			continue;
		lscMode_ = i;
		lscSize = size;
		params.lsc = lscModes_[i].block;
		return true;
	}

	return false;
}

std::optional<double> IspTuning::sensitivity(const Size &size) const
{
	for (const auto &[mode, factor] : sensitivity_) {
		if (mode == size)
			return factor;
	}

	return std::nullopt;
}

/**
 * \brief Compute the lens shading gains
 * \param[in] temperature The colour temperature
 * \param[in] gain The analogue gain
 * \param[in] lux The lux index
 *
 * Interpolate the meshes by colour temperature and fade them to unity between
 * the fadeGain analogue gains, as the soft IPA approximates the stock low
 * light lux index regions. Meshes listed by lux index are those regions.
 *
 * \return The LSC block
 */
libcamera::camss::LscParams IspTuning::lscParams(unsigned int temperature, double gain,
						  double lux)
{
	LscMode &mode = lscModes_[lscMode_];
	double strength = 1.0;
	if (mode.fade)
		strength = std::clamp(((*mode.fade)[1] - gain) /
				      ((*mode.fade)[1] - (*mode.fade)[0]), 0.0, 1.0);
	strength = std::round(strength * kLscFadeSteps) / kLscFadeSteps;

	libcamera::camss::LscParams block = mode.block;
	const Matrix<float, 4, libcamera::camss::kLscNodes> &mesh =
		mode.sets.getInterpolated(mode.byLux ? std::lround(lux / kLscLuxStep) * kLscLuxStep
						     : temperature);
	for (unsigned int c = 0; c < 4; c++) {
		for (unsigned int i = 0; i < libcamera::camss::kLscNodes; i++)
			block.gains[c][i] = std::clamp<long>(std::lround(1024 + (mesh[c][i] - 1024) * strength),
							     1024, 8191);
	}

	return block;
}

std::optional<TintlessClient::Shading> IspTuning::lscMesh(const Size &size, double lux,
							  bool photo) const
{
	const auto mode = std::find_if(lscModes_.begin(), lscModes_.end(), [&](const LscMode &m) {
		return m.byLux && m.size == size && m.photo == photo;
	});
	if (mode == lscModes_.end())
		return photo ? lscMesh(size, lux) : std::nullopt;

	const auto &sets = mode->sets.data();
	auto hi = std::find_if(sets.begin(), sets.end(),
			       [&](const auto &set) { return set.first >= lux; });
	if (hi == sets.end())
		hi = std::prev(hi);
	const auto lo = hi == sets.begin() || hi->first <= lux ? hi : std::prev(hi);
	const float lambda = lo == hi ? 0 : (lux - lo->first) / (hi->first - lo->first);

	/* The hardware's mesh is in quads of 2x2 pixels. */
	const libcamera::camss::LscParams &block = mode->block;
	TintlessClient::Shading shading{
		{},
		{ size.width, size.height },
		{ 2u * block.subgridWidth, 2u * block.subgridHeight },
		{ 2u * block.offsetX, 2u * block.offsetY },
		1u << block.interpolationFactor,
		mode->tintlessLux,
	};
	for (unsigned int c = 0; c < 4; c++) {
		for (unsigned int i = 0; i < libcamera::camss::kLscNodes; i++)
			shading.mesh[c][i] = std::max(1.0f, (lo->second[c][i] * (1 - lambda) +
							     hi->second[c][i] * lambda) / 1024);
	}
	return shading;
}

namespace {

/*
 * The timing budget: continuous AF has to settle on a scene change within one
 * second, 30 frames at 30 fps. On the device the focus measure of frame F
 * reaches the IPA about 22 ms after its start, before the start of F + 1
 * where the next lens write lands, and a frame shows the lens settled from
 * settleFrames (2) after the write. A settled sample therefore costs 3
 * frames: write at W, sample frame W + 2, next write at W + 3. The previous
 * design spent 10 frames confirming a scene change and ~26 settled samples
 * (~80 frames, Focused at frame ~84 on 2026-11-06). Now: 3 frames to confirm,
 * 3 to jump to the sweep start, at most 11 moving frames for the coarse
 * sweep, 3-5 settled fine samples and the settled verdict: 26-30 frames.
 */

/*
 * The coarse sweep moves the lens one step per frame without waiting for it
 * to settle, over 11 codes (10 steps) of the range, so a full sweep takes 11
 * frames after the start code. A step of a tenth of the range is 58 codes on
 * a limited lens range, which a focus peak of 20 codes sigma still shows on
 * at least one coarse code (exp(-(29 / 20)^2 / 2) = 0.35 of the peak half a
 * step away); the fine pass then works around it.
 */
constexpr int32_t kCoarsePositions = 11;

/*
 * The fine pass samples a grid of half the coarse step, so its three codes
 * around the coarse best one bracket any peak within half a coarse step of
 * it.
 */
constexpr int32_t kFineDivisions = 2;

/*
 * Each fine sample costs 3 frames: the window around the coarse best code (3)
 * plus up to 3 hill climb steps bounds a flat or noisy scene to 18 frames.
 */
constexpr size_t kMaxFineSamples = 6;

/*
 * The coarse sweep stops early once it is past a clear peak: the best sample
 * is 1.5 times the lowest (kFocusedRatio, below) and the latest 2 samples are
 * under half of the best, which a single noisy frame cannot cause.
 */
constexpr double kCoarseStopRatio = 0.5;
constexpr unsigned int kCoarseStopFrames = 2;

/*
 * Frames to ignore after the start, as AE settles in about 8 frames on the
 * device (evidence/20261106-camss-0032) and the focus measure is only
 * normalised for the brightness, not for the noise of a changing gain.
 */
constexpr uint32_t kStartupFrames = 15;

/* Focused needs the best sample 1.5 times the sweep's floor (0012 P7). */
constexpr double kFocusedRatio = 1.5;

/*
 * Continuous mode re-scans after 3 fresh settled samples 40% off the baseline
 * (0012 P2). 40% is far above frame-to-frame noise (the steady-scene test
 * holds with 10% ripple), and 3 frames in a row rule out a single glitch or
 * a passing object while costing only 0.1 s of the one second budget.
 */
constexpr double kSceneChange = 0.4;
constexpr unsigned int kSceneChangeFrames = 3;

} /* namespace */

void FocusWatch::start(double measure)
{
	baseline_ = measure;
	lost_ = 0;
}

bool FocusWatch::lost(double measure)
{
	if (!baseline_)
		return false;

	if (std::abs(measure - *baseline_) > *baseline_ * kSceneChange) {
		lost_++;
	} else {
		lost_ = 0;
		*baseline_ = (*baseline_ * 15 + measure) / 16;
	}

	return lost_ >= kSceneChangeFrames;
}

namespace {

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
 * \return True when autofocus is available
 */
bool Af::configure(const ControlInfoMap &lensControls)
{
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
	fineStep_ = std::max(1, coarseStep_ / kFineDivisions);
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
	(*ctrls)[&controls::AfTrigger] =
		ControlInfo(controls::AfTriggerValues,
			    ControlValue(controls::AfTriggerStart));
}

/*
 * Start a session: the frame counts restart, the mode persists. Continuous
 * mode sweeps at once, Auto waits for a trigger.
 */
void Af::start(const ControlList &controls)
{
	firstFrame_.reset();
	lastFrame_.reset();
	state_ = controls::AfStateIdle;

	queueRequest(controls);
	if (enabled() && mode_ == controls::AfModeContinuous &&
	    state_ != controls::AfStateScanning)
		scan();
}

void Af::queueRequest(const ControlList &controls)
{
	if (!enabled())
		return;

	const auto mode = controls.get(controls::AfMode);
	if (mode && *mode != mode_ &&
	    (*mode == controls::AfModeAuto || *mode == controls::AfModeContinuous)) {
		mode_ = *mode;
		if (mode_ == controls::AfModeContinuous)
			scan();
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
		if (*trigger == controls::AfTriggerStart && !scanning)
			scan();
		else if (*trigger == controls::AfTriggerCancel && scanning)
			state_ = controls::AfStateIdle;
	}
}

/*
 * Sweep the range from its end nearer the lens, so a refocus starts with a
 * short jump. A session's first sweep, without a lens code yet, starts at
 * the bottom.
 */
void Af::scan()
{
	state_ = controls::AfStateScanning;
	fine_ = false;
	positions_ = sweep(min_, max_, coarseStep_);
	if (target_ && *target_ - min_ > max_ - *target_)
		std::reverse(positions_.begin(), positions_.end());
	next_ = 0;
	coarse_.clear();
	below_ = 0;
	fineSamples_.clear();
	floor_ = std::numeric_limits<double>::infinity();
	verdict_.reset();
	target_ = positions_[0];
	watch_.stop();
	LOG(IPACamssAf, Debug)
		<< "Sweeping " << positions_.front() << ".." << positions_.back();
}

/**
 * \brief Take the focus measure of a frame
 * \param[in] frame The frame sequence
 * \param[in] measure The frame's focus measure
 * \param[in] lensCode The lens code last written at or before the frame start
 * \param[in] lensAge The frames from that write to this frame
 */
void Af::process(uint32_t frame, double measure, int32_t lensCode,
		 uint32_t lensAge)
{
	/* Each frame counts once and in order (0021), late ones never. */
	if (!enabled() || (lastFrame_ && frame <= *lastFrame_))
		return;
	std::optional<int32_t> previous;
	if (lastFrame_ && *lastFrame_ + 1 == frame)
		previous = lastLabel_;
	lastFrame_ = frame;
	lastLabel_ = lensCode;
	if (!firstFrame_)
		firstFrame_ = frame;

	if (frame - *firstFrame_ < kStartupFrames || !target_ ||
	    !std::isfinite(measure) || measure < 0)
		return;

	bool settled = lensCode == *target_ && lensAge >= settleFrames_;
	if (state_ == controls::AfStateScanning && !fine_) {
		sweepCoarse(measure, lensCode, lensAge, previous, settled);
		return;
	}

	if (!settled)
		return;

	if (state_ != controls::AfStateScanning) {
		if (mode_ == controls::AfModeContinuous)
			monitor(measure);
		return;
	}

	/* The lens settled at the peak: report the result, seed the monitor. */
	if (verdict_) {
		state_ = *verdict_;
		verdict_.reset();
		watch_.start(measure);
		return;
	}

	fineSamples_[pending_] = measure;
	floor_ = std::min(floor_, measure);
	refine();
}

/*
 * The coarse sweep: once a frame shows the lens settled at the start code
 * (the jump there can be large), the target moves on one code per fresh
 * frame. A frame labelled with a write at its own start (lensAge 0) counts at
 * the previous frame's code: the write lands after the frame's central rows
 * were read out. Measured on the 0033 device run at 33 ms exposure
 * (evidence/20261106-camss-0033/scene-metadata.json): such a frame shows a
 * median -4% (-10..+7%) of the move, the next frame (lensAge 1) 97%. A
 * shorter exposure does not change this, as a rolling shutter row's exposure
 * ends at its readout whatever its length; it only starts later. An older
 * label counts at its code, so the sweep ends with a frame showing the move
 * to the last code.
 */
void Af::sweepCoarse(double measure, int32_t lensCode, uint32_t lensAge,
		     std::optional<int32_t> previous, bool settled)
{
	auto byMeasure = [](const auto &a, const auto &b) { return a.second < b.second; };
	std::optional<int32_t> code;
	if (next_ == 0) {
		if (!settled)
			return;
		code = lensCode;
	} else if (lensAge > 0) {
		code = lensCode;
	} else if (previous) {
		code = *previous;
	}

	if (code) {
		coarse_.emplace_back(*code, measure);
		auto [low, high] = std::minmax_element(coarse_.begin(), coarse_.end(), byMeasure);
		if (high->second >= low->second * kFocusedRatio &&
		    measure < high->second * kCoarseStopRatio)
			below_++;
		else
			below_ = 0;
	}

	bool last = next_ + 1 == positions_.size();
	if (!last)
		target_ = positions_[++next_];

	/* Past a clear peak, or a frame shows the lens at the last code. */
	if (below_ < kCoarseStopFrames && !(last && code == positions_.back()))
		return;

	auto [low, high] = std::minmax_element(coarse_.begin(), coarse_.end(), byMeasure);
	floor_ = low->second;
	centre_ = high->first;
	fine_ = true;
	LOG(IPACamssAf, Debug)
		<< "Coarse best " << high->first << " of " << coarse_.size()
		<< " samples, refining around " << centre_;
	refine();
}

int32_t Af::fineCode(int k) const
{
	return std::clamp(centre_ + k * fineStep_, min_, max_);
}

/* The (up to) three grid indices around k, shifted inside the range */
std::vector<int> Af::fineWindow(int k) const
{
	int lo = -((centre_ - min_ + fineStep_ - 1) / fineStep_);
	int hi = (max_ - centre_ + fineStep_ - 1) / fineStep_;
	int first = std::max(lo, std::min(k - 1, hi - 2));

	std::vector<int> window;
	for (int i = first; i <= std::min(first + 2, hi); i++)
		window.push_back(i);
	return window;
}

/*
 * The fine pass: settled samples on the fine grid, first the window around
 * the coarse best code, then the window around the best sample until it has
 * a lower neighbour on each side or is a range end, nearest code first. The
 * peak is the vertex of the parabola through the logarithms of the best
 * sample and its neighbours, exact for a Gaussian focus curve, or through the
 * measures themselves when one is zero (0012 P4), within the neighbours.
 */
void Af::refine()
{
	std::vector<int> window = fineWindow(0);
	auto sampled = [&](int k) { return fineSamples_.count(k) > 0; };
	auto best = std::max_element(fineSamples_.begin(), fineSamples_.end(),
				     [](const auto &a, const auto &b) { return a.second < b.second; });
	if (std::all_of(window.begin(), window.end(), sampled))
		window = fineWindow(best->first);

	std::optional<int> next;
	for (int k : window) {
		if (sampled(k))
			continue;
		if (!next || std::abs(fineCode(k) - *target_) < std::abs(fineCode(*next) - *target_))
			next = k;
	}
	if (next && fineSamples_.size() < kMaxFineSamples) {
		pending_ = *next;
		target_ = fineCode(*next);
		return;
	}

	double peak = fineCode(best->first);
	if (!next && window.size() == 3) {
		double x[3], y[3];
		bool positive = true;
		for (unsigned int i = 0; i < 3; i++) {
			x[i] = fineCode(window[i]);
			y[i] = fineSamples_.at(window[i]);
			positive &= y[i] > 0;
		}
		if (positive) {
			for (double &v : y)
				v = std::log(v);
		}
		double num = (x[1] - x[0]) * (x[1] - x[0]) * (y[1] - y[2]) -
			     (x[1] - x[2]) * (x[1] - x[2]) * (y[1] - y[0]);
		double den = (x[1] - x[0]) * (y[1] - y[2]) - (x[1] - x[2]) * (y[1] - y[0]);
		if (den > 0)
			peak = std::clamp(x[1] - 0.5 * num / den, x[0], x[2]);
	}

	/* Keep scanning until a frame shows the lens settled at the peak. */
	target_ = std::clamp<int32_t>(std::lround(peak), min_, max_);
	bool focused = best->second > floor_ * kFocusedRatio;
	verdict_ = focused ? controls::AfStateFocused : controls::AfStateFailed;

	LOG(IPACamssAf, Info)
		<< (focused ? "Focused" : "Focus failed") << " at lens code "
		<< *target_ << ", peak " << best->second << ", floor " << floor_
		<< ", " << fineSamples_.size() << " fine samples";
}

/*
 * The scene change monitor (0012 P2): re-scan on a sustained large deviation
 * only. The rolling baseline follows slow drift, but freezes while a change is
 * being confirmed, so a sustained step cannot be absorbed before it counts.
 */
void Af::monitor(double measure)
{
	/* Started when a sweep's result is reported, which precedes monitoring. */
	if (watch_.lost(measure)) {
		LOG(IPACamssAf, Info) << "Scene change, re-scanning";
		scan();
	}
}

} /* namespace ipa::camss */

} /* namespace libcamera */
