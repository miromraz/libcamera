/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Titan 170 VFE PIX geometry and ISP parameter helpers
 */

#include "camss_isp.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <utility>

#include <libcamera/base/utils.h>

#include <libcamera/control_ids.h>

namespace libcamera {

namespace camss {

std::optional<SensorProfile> selectSensorProfile(const std::string &model,
						 const std::string &experimentalSensor,
						 const std::string &cameras)
{
	/* By entity name; the DT label tells the two GC5035 apart. */
	static const std::map<std::string, SensorProfile> profiles{
		{ "s5kgw1p", { SensorGainModel::Linear32, { 4624, 3468 }, "" } },
		{ "imx616", { SensorGainModel::Reciprocal1024, { 3264, 2448 }, "front" } },
		{ "s5k3l6xx", { SensorGainModel::Linear32, { 4000, 3000 }, "uw" } },
		{ "gc5035_macro", { SensorGainModel::Linear256, { 2576, 1932 }, "macro" } },
		{ "gc5035", { SensorGainModel::Linear256, { 2576, 1932 }, "depth" } },
	};
	const auto it = profiles.find(model);
	if (it == profiles.end())
		return std::nullopt;
	SensorProfile profile = it->second;

	/* These paths are fixed-parameter transport diagnostics, not tuning. */
	if (!experimentalSensor.empty()) {
		if (model != experimentalSensor || (model != "imx616" && model != "s5k3l6xx"))
			return std::nullopt;
		profile.fixedDiagnostic = true;
		return profile;
	}

	if (profile.name.empty())
		return profile;
	for (const std::string &name : utils::split(cameras, ",")) {
		if (name == profile.name)
			return profile;
	}
	return std::nullopt;
}

double sensorGain(SensorGainModel model, int32_t code)
{
	/* Same models as CameraSensorHelperS5kgw1p and CameraSensorHelperImx616. */
	if (model == SensorGainModel::Reciprocal1024)
		return 1024.0 / (1024 - code);
	return code / (model == SensorGainModel::Linear256 ? 256.0 : 32.0);
}

std::optional<int32_t> sensorGainCode(SensorGainModel model, double gain,
				     int32_t minimum, int32_t maximum)
{
	if (!std::isfinite(gain) || minimum < 0 || maximum < minimum ||
	    (model == SensorGainModel::Reciprocal1024 && maximum >= 1024))
		return std::nullopt;

	/* Bound the gain before rounding, including very large finite requests. */
	gain = std::clamp(gain, sensorGain(model, minimum), sensorGain(model, maximum));
	double code = model == SensorGainModel::Reciprocal1024
		    ? 1024.0 - 1024.0 / gain
		    : gain * (model == SensorGainModel::Linear256 ? 256.0 : 32.0);
	return std::clamp<int32_t>(std::lround(code), minimum, maximum);
}

/**
 * \brief List the PIX output modes available from a set of sensor modes
 * \param[in] sensorSizes The sensor output sizes
 * \param[in] maxInputSize The largest VFE PIX sink size
 *
 * The PIX path only scales down, without cropping. A sensor mode that exceeds
 * the output limits is scaled to the largest output that preserves its aspect
 * ratio. Smaller modes are output 1:1.
 *
 * \return The modes, sorted by increasing output size
 */
std::vector<PixMode> pixModes(const std::vector<Size> &sensorSizes,
			      const Size &maxInputSize)
{
	std::vector<PixMode> modes;

	for (const Size &size : sensorSizes) {
		if (size.width % kPixWidthAlignment ||
		    size.height % kPixHeightAlignment ||
		    size.width > maxInputSize.width ||
		    size.height > maxInputSize.height)
			continue;

		Size output = size;
		if (output.width > kPixMaxOutputWidth) {
			output.height = static_cast<uint64_t>(output.height) *
					kPixMaxOutputWidth / output.width;
			output.width = kPixMaxOutputWidth;
		}
		if (output.height > kPixMaxOutputHeight) {
			output.width = static_cast<uint64_t>(output.width) *
				       kPixMaxOutputHeight / output.height;
			output.height = kPixMaxOutputHeight;
		}
		output = output.alignedDownTo(kPixWidthAlignment,
					      kPixHeightAlignment);
		if (output.isNull())
			continue;

		modes.push_back({ size, output });
	}

	/*
	 * 1080p and 4K video, from the smallest about-16:9 sensor mode that
	 * covers each. Lines are a multiple of 32 (1088, 2176), as the video
	 * encoder reads NV12 chroma after such a multiple; the excess lines
	 * are cropped away in the H.264 stream.
	 */
	const size_t sensorModes = modes.size();
	for (const Size &video : { Size{ 1920, 1088 }, Size{ 3840, 2176 } }) {
		std::optional<Size> source;
		for (size_t i = 0; i < sensorModes; i++) {
			const Size &s = modes[i].sensorSize;
			uint64_t wide = static_cast<uint64_t>(s.width) * 9;
			uint64_t high = static_cast<uint64_t>(s.height) * 16;

			if (s.width >= video.width && s.height >= video.height &&
			    wide * 100 >= high * 98 && wide * 100 <= high * 102 &&
			    (!source || s < *source))
				source = s;
		}
		if (source)
			modes.push_back({ *source, video });
	}

	std::sort(modes.begin(), modes.end(),
		  [](const PixMode &a, const PixMode &b) {
			  if (a.outputSize != b.outputSize)
				  return a.outputSize < b.outputSize;
			  return a.sensorSize < b.sensorSize;
		  });

	/* Keep the smallest sensor mode for each output size. */
	auto last = std::unique(modes.begin(), modes.end(),
				[](const PixMode &a, const PixMode &b) {
					return a.outputSize == b.outputSize;
				});
	modes.erase(last, modes.end());

	return modes;
}

/**
 * \brief Select the PIX mode for a requested output size
 * \param[in] modes The modes returned by pixModes()
 * \param[in] size The requested output size
 *
 * \return The smallest mode whose output covers \a size, the largest mode if
 * none does, or nullptr if \a modes is empty
 */
const PixMode *selectPixMode(const std::vector<PixMode> &modes,
			     const Size &size)
{
	if (modes.empty())
		return nullptr;

	for (const PixMode &mode : modes) {
		if (mode.outputSize.width >= size.width &&
		    mode.outputSize.height >= size.height)
			return &mode;
	}

	return &modes.back();
}

/**
 * \brief The lens code to write for a move
 * \param[in] from The code the lens is at
 * \param[in] target The code asked for
 *
 * From outside the calibrated range, where the driver parks the lens, the first
 * write is the nearest end of it, as stock's power-up does.
 *
 * \return A code in the calibrated range, at most kLensStep from \a from in it
 */
int32_t lensStep(int32_t from, int32_t target)
{
	if (from < kLensMin || from > kLensMax)
		return std::clamp(from, kLensMin, kLensMax);

	target = std::clamp(target, kLensMin, kLensMax);
	return std::clamp(target, from - kLensStep, from + kLensStep);
}

void SensorUpdates::queue(uint32_t applyFrame, const ControlList &controls)
{
	if (!applyFrame)
		updates_.clear();
	updates_.emplace_back(applyFrame, controls);
}

/*
 * At most one update a frame, so the history ring of DelayedControls cannot
 * overflow. Not at frame 0: it writes an update from there one frame later than
 * all others, and every later one too.
 */
std::optional<ControlList> SensorUpdates::take(uint32_t frame, unsigned int delay)
{
	std::optional<ControlList> update;
	while (frame && !updates_.empty() && updates_.front().first <= frame + delay) {
		update = std::move(updates_.front().second);
		updates_.pop_front();
	}

	return update;
}

/**
 * \brief Retrieve the fixed phase 1 ISP parameters
 *
 * Identity white balance, colour matrix and a linear 10-bit ramp.
 */
const IspParams &defaultIspParams()
{
	static const IspParams params = [] {
		IspParams p{};
		p.wbGains = { 1.0, 1.0, 1.0 };
		p.ccm = { 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };
		for (auto &curve : p.gamma)
			for (unsigned int i = 0; i < curve.size(); ++i)
				curve[i] = (i * 1023 + 32) / 64;
		return p;
	}();

	return params;
}

namespace {

/* QCIP container and block types (qcom-camss-config.h, tools/camss_params.py) */
constexpr uint32_t kParamsVersion = 1;
constexpr uint16_t kBlockWb = 1;
constexpr uint16_t kBlockCcm = 3;
constexpr uint16_t kBlockGamma = 9;
constexpr uint16_t kBlockBls = 0x8002;
constexpr uint16_t kBlockLinearization = 0x8003;
constexpr uint16_t kBlockLsc = 0x8004;
constexpr uint16_t kBlockDemux = 0x8006;
constexpr uint16_t kBlockBpc = 0x8007;
constexpr uint16_t kBlockAbf = 0x8008;
constexpr uint16_t kBlockGtm = 0x8009;
constexpr uint16_t kBlockBf = 0x800a;
constexpr uint16_t kBlockCrop = 0x800b;
constexpr uint16_t kBlockDisable = 1 << 0;
constexpr uint16_t kBlockEnable = 1 << 1;

void append8(std::vector<uint8_t> &data, uint8_t value)
{
	data.push_back(value);
}

void append16(std::vector<uint8_t> &data, uint16_t value)
{
	data.push_back(value & 0xff);
	data.push_back(value >> 8);
}

void append32(std::vector<uint8_t> &data, uint32_t value)
{
	append16(data, value & 0xffff);
	append16(data, value >> 16);
}

void appendHeader(std::vector<uint8_t> &data, uint16_t type, uint32_t size,
		  uint16_t flags = kBlockEnable)
{
	append16(data, type);
	append16(data, flags);
	append32(data, size);
}

template<typename T, size_t N>
void appendArray(std::vector<uint8_t> &data, const std::array<T, N> &values)
{
	for (T value : values) {
		if constexpr (sizeof(T) == 1)
			append8(data, value);
		else if constexpr (sizeof(T) == 2)
			append16(data, value);
		else
			append32(data, value);
	}
}

void appendZeros(std::vector<uint8_t> &data, size_t count)
{
	data.insert(data.end(), count, 0);
}

/* Bayer-stage blocks in the order of tools/camss_params.py pack(). */
bool appendBayerBlocks(std::vector<uint8_t> &data, const IspParams &params)
{
	if (params.crop) {
		const Rectangle &crop = *params.crop;
		appendHeader(data, kBlockCrop, 16,
			     crop.isNull() ? kBlockDisable : kBlockEnable);
		for (unsigned int value : { static_cast<unsigned int>(crop.x),
					    static_cast<unsigned int>(crop.y),
					    crop.width, crop.height })
			append16(data, value);
	}

	if (params.bf) {
		appendHeader(data, kBlockBf, 256);
		for (const auto &window : params.bf->windows)
			appendArray(data, window);
		appendArray(data, params.bf->registers);
	}

	if (params.abf) {
		const AbfParams &abf = *params.abf;
		appendHeader(data, kBlockAbf, 344);
		appendArray(data, abf.noiseBase);
		appendArray(data, abf.noiseDelta);
		append32(data, abf.rSquareInit);
		appendArray(data, abf.radialAnchor);
		append16(data, abf.bx);
		append16(data, abf.by);
		append16(data, abf.blackLevel);
		append16(data, abf.bpcOffset);
		append16(data, abf.noiseAnchor);
		append16(data, abf.noiseGap);
		appendArray(data, abf.noiseLo);
		appendArray(data, abf.noiseSlope);
		appendArray(data, abf.radialBase);
		appendArray(data, abf.radialSlope);
		appendArray(data, abf.radialShift);
		appendArray(data, abf.curveOffset);
		appendArray(data, abf.noiseShift);
		append8(data, abf.rSquareShift);
		appendArray(data, abf.pixelMatch);
		appendArray(data, abf.distance);
		for (uint8_t value : { abf.fmax, abf.fmin, abf.maxShift, abf.minShift,
				       abf.crossPlane, abf.singleBpc })
			append8(data, value);
		appendZeros(data, 3);
	}

	if (params.bpc) {
		const BpcParams &bpc = *params.bpc;
		appendHeader(data, kBlockBpc, 40);
		for (uint32_t ratio : bpc.ratioQ12) {
			if (ratio < 128 || ratio > 131071)
				return false;
			append32(data, ratio);
		}
		for (uint16_t value : { bpc.blackLevel, bpc.bpcOffset, bpc.bccOffset,
					bpc.threshold })
			append16(data, value);
		for (uint8_t value : { bpc.hotDisabled, bpc.coldDisabled,
				       bpc.sameChannel, bpc.fmax, bpc.fmin })
			append8(data, value);
		appendZeros(data, 3);
	}

	if (params.demux) {
		appendHeader(data, kBlockDemux, 24);
		appendArray(data, params.demux->gainQ10);
		append16(data, params.demux->blackOffset);
		appendZeros(data, 6);
	}

	if (params.lsc) {
		const LscParams &lsc = *params.lsc;
		appendHeader(data, kBlockLsc, 1792);
		for (uint16_t value : { lsc.subgridWidth, lsc.subgridHeight,
					lsc.offsetX, lsc.offsetY })
			append16(data, value);
		append8(data, lsc.interpolationFactor);
		appendZeros(data, 7);
		for (const std::array<uint16_t, kLscNodes> &plane : lsc.gains) {
			for (uint16_t gain : plane) {
				if (gain < 1024 || gain > 8191)
					return false;
				append16(data, gain);
			}
		}
	}

	if (params.linearization) {
		appendHeader(data, kBlockLinearization, 288);
		for (const auto &knee : params.linearization->knee)
			appendArray(data, knee);
		for (const auto &base : params.linearization->base)
			appendArray(data, base);
		for (const auto &slope : params.linearization->slopeQ11)
			appendArray(data, slope);
	}

	if (params.bls) {
		appendHeader(data, kBlockBls, 32);
		append16(data, params.bls->offset);
		append16(data, 0);
		append32(data, params.bls->scaleQ11);
		appendArray(data, params.bls->thresholds);
		appendZeros(data, 8);
	}

	return true;
}

} /* namespace */

/**
 * \brief Serialize ISP parameters to a Titan 170 QCIP buffer
 * \param[in] params The ISP parameters
 * \param[in] gamma Include the gamma block
 *
 * This mirrors tools/camss_params.py, the format validated on the device:
 * global tone mapping and the Bayer-stage blocks that are set, then white
 * balance, colour correction and gamma. The driver keeps the blocks a live update omits, so white
 * balance and colour correction can change without uploading a gamma bank.
 *
 * \return The QCIP buffer, or an empty vector if a value does not fit the
 * hardware fields
 */
std::vector<uint8_t> serializeIspParams(const IspParams &params, bool gamma)
{
	std::vector<uint8_t> data;
	append32(data, kParamsVersion);
	append32(data, 0);

	if (params.gtm) {
		appendHeader(data, kBlockGtm, 520);
		for (uint32_t base : params.gtm->base) {
			if (base > 0x3ffff)
				return {};
			append32(data, base);
		}
		for (int32_t slope : params.gtm->slope) {
			if (slope < -(1 << 25) || slope >= 1 << 25)
				return {};
			append32(data, slope);
		}
	}

	if (!appendBayerBlocks(data, params))
		return {};

	/* White balance, Q10 gains in G, B, R order. */
	appendHeader(data, kBlockWb, 32);
	for (unsigned int c : { 1, 2, 0 }) {
		double gain = params.wbGains[c];
		if (!std::isfinite(gain) || gain < 0.0 || gain > 32763.0 / 1024)
			return {};
		append16(data, std::lround(gain * 1024));
	}
	for (unsigned int i = 0; i < 9; i++)
		append16(data, 0);

	/*
	 * Colour correction, Q7 coefficients. The hardware orders outputs and
	 * inputs as G, B, R and stores the matrix column-major.
	 */
	appendHeader(data, kBlockCcm, 40);
	constexpr std::array<unsigned int, 3> gbr{ 1, 2, 0 };
	for (unsigned int col : gbr) {
		for (unsigned int row : gbr) {
			double value = params.ccm[row * 3 + col];
			if (!std::isfinite(value))
				return {};
			long coeff = std::lround(value * 128);
			if (coeff < -2048 || coeff > 2047)
				return {};
			append16(data, coeff & 0xfff);
		}
	}
	for (unsigned int i = 0; i < 7; i++)
		append16(data, 0);

	/* Gamma, 64 segments of a 10-bit base and a signed 10-bit delta. */
	if (gamma)
		appendHeader(data, kBlockGamma, 776);
	for (const std::array<uint16_t, 65> &curve : params.gamma) {
		for (unsigned int i = 0; i < 64; i++) {
			int base = curve[i];
			int delta = curve[i + 1] - base;
			if (base > 1023 || curve[i + 1] > 1024 ||
			    delta < -512 || delta > 511)
				return {};
			if (gamma)
				append32(data, base | (delta & 0x3ff) << 10);
		}
	}

	uint32_t size = data.size() - 8;
	for (unsigned int i = 0; i < 4; i++)
		data[4 + i] = size >> (8 * i);

	return data;
}

/**
 * \brief Model a Bayer level through the black processing of the ISP
 * \param[in] params The ISP parameters
 * \param[in] channel The R, Gr, Gb or B channel index
 * \param[in] value The 14-bit sensor level
 *
 * Linearization and black level subtraction follow the device measurements of
 * tools/camss_signal.py and tools/camss_bls.py. The demux gain is modelled as
 * a rounded gain around its black offset, which is not measured. Lens shading
 * is spatial and left out.
 *
 * \return The 14-bit level the statistics see, before lens shading
 */
unsigned int bayerLevel(const IspParams &params, unsigned int channel,
			unsigned int value)
{
	int64_t level = value;

	if (params.linearization) {
		const std::array<uint16_t, 8> &knee = params.linearization->knee[channel];
		unsigned int segment = std::upper_bound(knee.begin(), knee.end(), level) -
				       knee.begin();
		int64_t start = segment ? knee[segment - 1] : 0;
		level = std::min<int64_t>(16383, params.linearization->base[channel][segment] +
						 (level - start) *
						 params.linearization->slopeQ11[channel][segment] / 2048);
	}

	if (params.demux) {
		int64_t black = params.demux->blackOffset;
		level = black + std::lround((level - black) *
					    params.demux->gainQ10[channel] / 1024.0);
		level = std::clamp<int64_t>(level, 0, 16383);
	}

	if (params.bls) {
		static constexpr std::array<unsigned int, 4> thresholdIndex{ 0, 2, 3, 1 };
		int64_t residual = level - params.bls->offset;
		if (residual < params.bls->thresholds[thresholdIndex[channel]])
			return 0;
		level = std::min<int64_t>(16383, (residual * params.bls->scaleQ11 + 1024) / 2048);
	}

	return level;
}

/**
 * \brief Measure the sharpness of the centre of a frame for contrast-detect AF
 * \param[in] luma The 8-bit luma plane
 * \param[in] size The frame size
 * \param[in] stride The luma line stride
 *
 * Sum the luma of 2x2 blocks in the central half of the width and height,
 * which halves the noise and the cost, and add up the squared differences of
 * horizontally and vertically neighbouring blocks. The result peaks at best
 * focus. Dividing it by the squared mean block value makes it independent of
 * the exposure to first order, as AE may change that during a scan.
 *
 * Of a frame more than about 1920 pixels wide take only every second block of
 * every second row, and so on: the cost is that of 1920x1088, not of the size.
 *
 * \return The focus measure, or 0 for a black, too small or short frame
 */
double focusMeasure(Span<const uint8_t> luma, const Size &size,
		    unsigned int stride)
{
	const unsigned int step = 2 * std::max(1U, (size.width + 960) / 1920);
	const unsigned int width = size.width / 2 / step;
	const unsigned int height = size.height / 2 / step;
	if (width < 2 || height < 2 || stride < size.width ||
	    luma.size() < static_cast<size_t>(stride) * size.height)
		return 0;

	const uint8_t *origin = luma.data() + size.height / 4 * stride + size.width / 4;
	std::vector<int32_t> row(width);
	std::vector<int32_t> previous(width);
	uint64_t energy = 0;
	uint64_t sum = 0;

	for (unsigned int y = 0; y < height; y++) {
		const uint8_t *line = origin + step * y * stride;
		const uint8_t *next = line + stride;
		for (unsigned int x = 0; x < width; x++) {
			const unsigned int at = step * x;
			row[x] = line[at] + line[at + 1] + next[at] + next[at + 1];
			sum += row[x];
			if (x) {
				int32_t d = row[x] - row[x - 1];
				energy += d * d;
			}
			if (y) {
				int32_t d = row[x] - previous[x];
				energy += d * d;
			}
		}
		std::swap(row, previous);
	}

	if (!sum)
		return 0;

	double blocks = static_cast<double>(width) * height;
	double mean = sum / blocks;
	return energy / (blocks * mean * mean);
}

void AeModes::update(const ControlList &controls)
{
	const auto aeEnable = controls.get(controls::AeEnable);
	const auto exposureMode = controls.get(controls::ExposureTimeMode);
	const auto gainMode = controls.get(controls::AnalogueGainMode);

	if (exposureMode)
		exposureAuto = *exposureMode == controls::ExposureTimeModeAuto;
	else if (aeEnable)
		exposureAuto = *aeEnable;
	if (gainMode)
		gainAuto = *gainMode == controls::AnalogueGainModeAuto;
	else if (aeEnable)
		gainAuto = *aeEnable;

	if (automatic())
		valued = false;
	else if ((!exposureAuto && controls.contains(controls::EXPOSURE_TIME)) ||
		 (!gainAuto && controls.contains(controls::ANALOGUE_GAIN)))
		valued = true;
}

Rectangle zoomRegion(const Rectangle &crop, const Size &image, const Size &output)
{
	const Size whole = image.boundedToAspectRatio(output);
	const Size smallest{ whole.width / kMaxZoom, whole.height / kMaxZoom };
	const Size size = crop.size().boundedTo(image).boundedToAspectRatio(output)
				  .expandedTo(smallest);

	return size.centeredTo(crop.center()).enclosedIn(Rectangle(image));
}

Rectangle zoomWindow(const Rectangle &region, const Size &image, const Size &output)
{
	/* The whole image is scaled by output / window, then cropped. */
	const unsigned int width = std::max(output.width,
		(image.width * output.width + kPixMaxOutputWidth - 1) / kPixMaxOutputWidth);
	if (region.width >= width)
		return region;

	const Size size{ width, (width * output.height + output.width / 2) / output.width };
	return size.boundedTo(image).centeredTo(region.center())
		   .enclosedIn(Rectangle(image));
}

Rectangle zoomShown(const Rectangle &region, const Rectangle &window)
{
	return region.boundedTo(window) == region ? region : window;
}

namespace {

/* A 4-tap Catmull-Rom step: the first source pixel and Q12 taps */
struct ZoomTap {
	int first;
	std::array<int16_t, 4> taps;
};

std::vector<ZoomTap> zoomTaps(unsigned int size, double start, double length)
{
	std::vector<ZoomTap> steps(size);
	for (unsigned int i = 0; i < size; i++) {
		const double at = (start + (i + 0.5) * length / size) * size - 0.5;
		const double floor = std::floor(at);
		const double t = at - floor;
		const std::array<double, 4> taps{
			((-0.5 * t + 1) * t - 0.5) * t,
			(1.5 * t - 2.5) * t * t + 1,
			((-1.5 * t + 2) * t + 0.5) * t,
			(0.5 * t - 0.5) * t * t,
		};
		ZoomTap &step = steps[i];
		step.first = static_cast<int>(floor) - 1;
		for (unsigned int k = 0; k < 4; k++)
			step.taps[k] = std::lround(taps[k] * 4096);
		/* A flat area must stay flat. */
		step.taps[1] += 4096 - (step.taps[0] + step.taps[1] + step.taps[2] + step.taps[3]);
	}
	return steps;
}

} /* namespace */

void zoomPlane(uint8_t *data, unsigned int stride, const Size &size,
	       unsigned int channels, const std::array<double, 4> &region)
{
	const std::vector<ZoomTap> columns = zoomTaps(size.width, region[0], region[2]);
	const std::vector<ZoomTap> rows = zoomTaps(size.height, region[1], region[3]);
	const int width = size.width, height = size.height;
	const int left = columns.front().first, right = columns.back().first + 4;
	const int top = rows.front().first, bottom = rows.back().first + 4;
	const size_t samples = static_cast<size_t>(size.width) * channels;

	/* All source lines first, as they are overwritten: Q6, across only */
	std::vector<int16_t> lines((bottom - top) * samples);
	std::vector<uint8_t> source((right - left) * channels);
	for (int y = top; y < bottom; y++) {
		const uint8_t *in = data + static_cast<size_t>(std::clamp(y, 0, height - 1)) * stride;
		const int first = std::max(left, 0), last = std::min(right, width);
		memcpy(source.data() + (first - left) * channels, in + first * channels,
		       (last - first) * channels);
		for (int x = left; x < first; x++)
			memcpy(source.data() + (x - left) * channels, in, channels);
		for (int x = last; x < right; x++)
			memcpy(source.data() + (x - left) * channels,
			       in + (width - 1) * channels, channels);

		int16_t *out = &lines[(y - top) * samples];
		for (const ZoomTap &step : columns) {
			const uint8_t *p = source.data() + (step.first - left) * channels;
			for (unsigned int c = 0; c < channels; c++, p++)
				*out++ = (p[0] * step.taps[0] + p[channels] * step.taps[1] +
					  p[2 * channels] * step.taps[2] +
					  p[3 * channels] * step.taps[3] + 32) >> 6;
		}
	}

	for (unsigned int y = 0; y < size.height; y++) {
		const ZoomTap &step = rows[y];
		const int16_t *in = &lines[(step.first - top) * samples];
		uint8_t *out = data + static_cast<size_t>(y) * stride;
		for (size_t x = 0; x < samples; x++) {
			const int32_t sum = in[x] * step.taps[0] +
					    in[x + samples] * step.taps[1] +
					    in[x + 2 * samples] * step.taps[2] +
					    in[x + 3 * samples] * step.taps[3];
			out[x] = std::clamp((sum + (1 << 17)) >> 18, 0, 255);
		}
	}
}

} /* namespace camss */

} /* namespace libcamera */
