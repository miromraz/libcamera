/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Titan 170 VFE PIX geometry and ISP parameter helpers
 */

#include "camss_isp.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <errno.h>
#include <sched.h>
#include <stdint.h>
#include <string.h>
#include <sys/syscall.h>
#include <unistd.h>
#include <utility>

/*
 * struct sched_attr comes with SCHED_ATTR_SIZE_VER0, from <sched.h> (glibc
 * 2.41) or the kernel's linux/sched/types.h. Without it, define the kernel's
 * layout here: that header clashes with <sched.h> on older kernel headers.
 */
#ifndef SCHED_ATTR_SIZE_VER0
struct sched_attr {
	uint32_t size;
	uint32_t sched_policy;
	uint64_t sched_flags;
	int32_t sched_nice;
	uint32_t sched_priority;
	uint64_t sched_runtime;
	uint64_t sched_deadline;
	uint64_t sched_period;
	uint32_t sched_util_min;
	uint32_t sched_util_max;
};
#endif
#ifndef SCHED_FLAG_KEEP_ALL
#define SCHED_FLAG_KEEP_ALL 0x18
#endif
#ifndef SCHED_FLAG_UTIL_CLAMP_MIN
#define SCHED_FLAG_UTIL_CLAMP_MIN 0x20
#endif

#include <libcamera/base/log.h>
#include <libcamera/base/message.h>
#include <libcamera/base/utils.h>

namespace libcamera {

LOG_DECLARE_CATEGORY(Camss)

namespace camss {

std::optional<SensorProfile> selectSensorProfile(const std::string &model,
					       const std::string &experimentalSensor)
{
	if (experimentalSensor.empty()) {
		if (model == "s5kgw1p")
			return SensorProfile{ SensorGainModel::Linear32, false };
		if (model == "imx363")
			return SensorProfile{ SensorGainModel::Reciprocal512, false };
		/* Pixel 4a rear and front cameras have independent IFEs. */
		if (model == "imx355")
			return SensorProfile{ SensorGainModel::Reciprocal1024, false, true, 1 };
		return std::nullopt;
	}

	/* Opt-in sensors; imx616 and s5k3l6xx are fixed transport diagnostics. */
	if (experimentalSensor == "imx616" && model == experimentalSensor)
		return SensorProfile{ SensorGainModel::Reciprocal1024, true };
	if (experimentalSensor == "s5k3l6xx" && model == experimentalSensor)
		return SensorProfile{ SensorGainModel::Linear32, true };
	/*
	 * The Pixel 4a front camera runs the IPA with its own tuning file,
	 * NV12 only until its RAW route is qualified.
	 */
	if (experimentalSensor == "imx355" && model == experimentalSensor)
		return SensorProfile{ SensorGainModel::Reciprocal1024, false, false };

	return std::nullopt;
}

double sensorGain(SensorGainModel model, int32_t code)
{
	/* Same models as the corresponding libipa camera sensor helpers. */
	if (model == SensorGainModel::Reciprocal512)
		return 512.0 / (512 - code);
	if (model == SensorGainModel::Reciprocal1024)
		return 1024.0 / (1024 - code);
	return code / 32.0;
}

bool sensorGainRangeValid(SensorGainModel model, int32_t minimum, int32_t maximum)
{
	if (minimum < 0 || maximum < minimum)
		return false;
	/* IMX363's stock helper limits the 512-based analogue stage to 8x. */
	if (model == SensorGainModel::Reciprocal512)
		return maximum <= 448;
	if (model == SensorGainModel::Reciprocal1024)
		return maximum < 1024;
	return true;
}

std::optional<int32_t> sensorGainCode(SensorGainModel model, double gain,
				     int32_t minimum, int32_t maximum)
{
	if (!std::isfinite(gain) || !sensorGainRangeValid(model, minimum, maximum))
		return std::nullopt;

	/* Bound the gain before rounding, including very large finite requests. */
	gain = std::clamp(gain, sensorGain(model, minimum), sensorGain(model, maximum));
	if (model == SensorGainModel::Reciprocal512)
		return std::clamp<int32_t>(512.0 - 512.0 / gain, minimum, maximum);
	double code = model == SensorGainModel::Reciprocal1024
		    ? 1024.0 - 1024.0 / gain : gain * 32.0;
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
 * \return The mode of that output size, else the smallest mode whose output
 * covers \a size, the largest mode if none does, or nullptr if \a modes is empty.
 * The fast mode is for its exact size only.
 */
const PixMode *selectPixMode(const std::vector<PixMode> &modes,
			     const Size &size)
{
	if (modes.empty())
		return nullptr;

	for (const PixMode &mode : modes) {
		if (mode.outputSize == size)
			return &mode;
	}

	for (const PixMode &mode : modes) {
		if (!mode.fast && mode.outputSize.width >= size.width &&
		    mode.outputSize.height >= size.height)
			return &mode;
	}

	return &modes.back();
}

/**
 * \brief Add the 1280x720 mode for 240 fps
 * \param[inout] modes The modes returned by pixModes()
 *
 * The stock camera records 240 fps in this size, from the 2016x1136 sensor mode
 * on a faster link. Neither the first mode, the default, nor the last one, the
 * largest, change.
 */
void addFastMode(std::vector<PixMode> &modes)
{
	const Size sensor{ 2016, 1136 }, output{ 1280, 720 };
	const auto is = [&](const Size &size) {
		return std::any_of(modes.begin(), modes.end(), [&](const PixMode &mode) {
			return mode.outputSize == size;
		});
	};

	if (modes.size() > 1 && is(sensor) && !is(output))
		modes.insert(modes.begin() + 1, { sensor, output, true });
}

/**
 * \brief Add the 2400x1352 mode for 1080p30 from the full sensor width
 * \param[inout] modes The modes returned by pixModes()
 *
 * The stock camera records 1080p30 so: the unbinned 4032x2272 sensor mode, scaled
 * down to a size of which its stabiliser keeps 1920x1080.
 */
void addWideMode(std::vector<PixMode> &modes)
{
	const PixMode wide{ { 4032, 2272 }, { 2400, 1352 }, false, true };
	const auto full = std::find_if(modes.begin(), modes.end(), [&](const PixMode &mode) {
		return mode.outputSize == wide.sensorSize;
	});

	if (full != modes.end() && full != modes.begin() &&
	    std::prev(full)->outputSize != wide.outputSize)
		modes.insert(full, wide);
}

/**
 * \brief Find the sensor link a PIX mode needs besides its sensor size
 * \param[in] mode The mode
 * \param[in] links The entries of the sensor's link frequency menu
 *
 * The format selects the slowest link. The IMX363 driver lists that of the
 * 240 fps variant last. Newer ones have a third in between, on which the full
 * width is read out in 16 ms, as in stock, instead of 24.
 *
 * \return The menu entry, or none for the link of the format
 */
std::optional<int32_t> sensorLink(const PixMode &mode, Span<const ControlValue> links)
{
	if (mode.fast && !links.empty())
		return links.back().get<int32_t>();
	if (mode.wide && links.size() > 2)
		return links[1].get<int32_t>();
	return std::nullopt;
}

/**
 * \brief Select the PIX mode beside a raw stream
 * \param[in] modes The modes returned by pixModes()
 * \param[in] full The mode of the raw stream
 * \param[in] size The requested output size
 *
 * The sensor stays in the raw stream's mode. The PIX line scales it down to
 * the output of another mode, if that one shows the same field of view within
 * 1 %: a viewfinder with full size raw frames beside it.
 *
 * \return \a full, scaled down if \a size is such an output
 */
PixMode sidePixMode(const std::vector<PixMode> &modes, const PixMode &full,
		    const Size &size)
{
	const bool known = std::any_of(modes.begin(), modes.end(), [&](const PixMode &mode) {
		return mode.outputSize == size;
	});
	const double aspect = static_cast<double>(size.width) * full.sensorSize.height /
			      std::max<double>(1.0, static_cast<double>(size.height) *
						    full.sensorSize.width);
	if (known && size.width <= full.outputSize.width &&
	    size.height <= full.outputSize.height && std::abs(aspect - 1.0) < 0.01)
		return { full.sensorSize, size };

	return full;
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

/* Uncalibrated IMX363 uses the standard sRGB transfer, not another module's tune. */
IspParams sensorIspParams(std::string_view model)
{
	IspParams params = defaultIspParams();
	if (model != "imx363")
		return params;

	std::array<uint16_t, 65> curve;
	for (unsigned int i = 0; i < curve.size(); i++) {
		double linear = std::min(i * 16 / 1023.0, 1.0);
		double encoded = linear <= 0.0031308
				 ? 12.92 * linear
				 : 1.055 * std::pow(linear, 1.0 / 2.4) - 0.055;
		curve[i] = std::lround(encoded * 1023);
	}
	params.gamma.fill(curve);
	return params;
}

namespace {

/* Private experimental wire types; see the matched camss-vfe-config.h. */
constexpr uint32_t kParamsVersion = 1;
constexpr uint16_t kBlockWb = 0x8101;
constexpr uint16_t kBlockCcm = 0x8103;
constexpr uint16_t kBlockGamma = 0x8109;
constexpr uint16_t kBlockBls = 0x8002;
constexpr uint16_t kBlockLinearization = 0x8003;
constexpr uint16_t kBlockLsc = 0x8004;
constexpr uint16_t kBlockDemux = 0x8006;
constexpr uint16_t kBlockBpc = 0x8007;
constexpr uint16_t kBlockAbf = 0x8008;
constexpr uint16_t kBlockGtm = 0x8009;
constexpr uint16_t kBlockBaf = 0x800a;
constexpr uint16_t kBlockBhist = 0x800b;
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

void appendHeader(std::vector<uint8_t> &data, uint16_t type, uint32_t size)
{
	append16(data, type);
	append16(data, kBlockEnable);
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

	/* struct camss_params_baf, 280 bytes; the kernel validates the fields. */
	if (params.baf) {
		const BafParams &baf = *params.baf;
		size_t start = data.size();
		appendHeader(data, kBlockBaf, 280);
		append32(data, baf.frameTag);
		append32(data, baf.frameTag >> 32);
		for (uint16_t value : { baf.left, baf.top, baf.width, baf.height })
			append16(data, value);
		/* g_sel, gamma_en, ch_y (G), padding, Y weights, padding */
		append8(data, baf.gb);
		append8(data, baf.gamma.has_value());
		appendZeros(data, 14);
		for (const BafFilter *filter : { &baf.horizontal, &baf.vertical }) {
			appendArray(data, filter->coefficients);
			append8(data, filter->shift);
			appendZeros(data, 3);
		}
		for (const BafFilter *filter : { &baf.horizontal, &baf.vertical }) {
			append32(data, filter->threshold);
			appendArray(data, filter->coring);
			append8(data, 0);
			append16(data, filter->gain);
			appendZeros(data, 8);
		}
		for (uint32_t word : baf.gamma.value_or(std::array<uint32_t, 32>{}))
			append32(data, word);
		if (data.size() - start != 280)
			return {};
	}

	if (params.histogramArea) {
		appendHeader(data, kBlockBhist, 16);
		for (int value : *params.histogramArea)
			append16(data, value);
	}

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
 * \brief Measure the sharpness of a region for contrast-detect AF
 * \param[in] luma The 8-bit luma plane
 * \param[in] size The frame size
 * \param[in] stride The luma line stride
 * \param[in] roi Region in luma pixels, empty for automatic selection
 *
 * Sum the luma of 2x2 blocks, which halves the noise and the cost,
 * and add up the squared differences of
 * horizontally and vertically neighbouring blocks. The result peaks at best
 * focus. Dividing it by the squared mean block value makes it independent of
 * the exposure to first order, as AE may change that during a scan.
 *
 * \return The focus measure, or 0 for a black, too small or short frame
 */
double focusMeasure(Span<const uint8_t> luma, const Size &size,
		    unsigned int stride, Rectangle roi)
{
	if (roi.isNull() && (size.width < 8 || size.height < 8))
		return 0;
	if (roi.isNull() && size == Size(4032, 3024))
		roi = { 252, 188, 3528, 2648 };
	if (roi.isNull())
		roi = { static_cast<int>(size.width / 4), static_cast<int>(size.height / 4),
			size.width / 2, size.height / 2 };
	if (roi.x < 0 || roi.y < 0 || uint64_t(roi.x) + roi.width > size.width ||
	    uint64_t(roi.y) + roi.height > size.height || stride < size.width ||
	    luma.size() < static_cast<size_t>(stride) * size.height ||
	    size.width < 4 || size.height < 4)
		return 0;

	/*
	 * Full-resolution IMX363 stills can have a featureless centre. Include
	 * off-centre edges unless the caller selected a window. Pool 4x4 pixels
	 * to suppress gain noise and favour coherent edges with a fourth-power
	 * gradient. Keep the existing metric for preview and tiny windows.
	 */
	if (size == Size(4032, 3024) && roi.width >= 8 && roi.height >= 8) {
		const unsigned int cols = roi.width / 4;
		const unsigned int rows = roi.height / 4;
		std::vector<int> above(cols);
		double energy = 0;
		uint64_t total = 0;
		auto fourth = [](double d) { return d * d * d * d; };

		for (unsigned int y = 0; y < rows; ++y) {
			const uint8_t *line = luma.data() + (roi.y + 4 * y) * size_t(stride) + roi.x;
			int left = 0;
			for (unsigned int x = 0; x < cols; ++x) {
				int block = 0;
				for (unsigned int i = 0; i < 4; ++i) {
					const uint8_t *p = line + i * size_t(stride) + 4 * x;
					block += p[0] + p[1] + p[2] + p[3];
				}
				if (x)
					energy += fourth(block - left);
				if (y)
					energy += fourth(block - above[x]);
				above[x] = left = block;
				total += block;
			}
		}

		double count = double(cols) * rows;
		return total ? energy / (count * fourth(total / count)) : 0;
	}

	/* Two blocks in each direction are needed even for a single-pixel tap. */
	const unsigned int width = std::max(2u, roi.width / 2);
	const unsigned int height = std::max(2u, roi.height / 2);
	unsigned int x0 = std::min<unsigned int>(roi.x, size.width - 2 * width);
	unsigned int y0 = std::min<unsigned int>(roi.y, size.height - 2 * height);
	const uint8_t *origin = luma.data() + static_cast<size_t>(y0) * stride + x0;
	std::vector<int32_t> row(width);
	std::vector<int32_t> previous(width);
	uint64_t energy = 0;
	uint64_t sum = 0;

	for (unsigned int y = 0; y < height; y++) {
		const uint8_t *line = origin + 2 * y * stride;
		const uint8_t *next = line + stride;
		for (unsigned int x = 0; x < width; x++) {
			row[x] = line[2 * x] + line[2 * x + 1] + next[2 * x] + next[2 * x + 1];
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

FocusWorker::FocusWorker()
	: thread_("CamssFocus"), worker_(this)
{
	worker_.moveToThread(&thread_);
	thread_.start();
	worker_.invokeMethod(&Worker::boost, ConnectionTypeQueued);
}

FocusWorker::~FocusWorker()
{
	thread_.exit();
	thread_.wait();
}

/*
 * Queue the measure of a frame. The luma plane must stay mapped and unwritten
 * until measured is emitted for it, or flush() returns.
 */
void FocusWorker::measure(uint32_t sequence, FrameBuffer *buffer,
			  Span<const uint8_t> luma, const Size &size,
			  unsigned int stride, Rectangle roi)
{
	worker_.invokeMethod(&Worker::run, ConnectionTypeQueued, sequence, buffer,
			     luma, size, stride, roi);
}

/* Wait for the queued measures and emit their results before returning. */
void FocusWorker::flush()
{
	worker_.invokeMethod(&Worker::sync, ConnectionTypeBlocking);
	Thread::current()->dispatchMessages(Message::Type::InvokeMessage, this);
}

/*
 * Energy-aware scheduling keeps the measure, about 55% of a little core at
 * 12 MP 30 fps, on a little core: 16-20 ms per 12 MP frame on SM7150 against
 * 3.6 ms on a big core. A minimum utilisation above the little cores'
 * capacity (398 of 1024 there) moves it to a big core while it runs; it
 * sleeps between frames. Without utilisation clamping it stays where it is.
 */
void FocusWorker::Worker::boost()
{
	struct sched_attr attr = {};
	attr.size = sizeof(attr);
	attr.sched_flags = SCHED_FLAG_KEEP_ALL | SCHED_FLAG_UTIL_CLAMP_MIN;
	attr.sched_util_min = 512;
	/* ponytail: syscall, not the glibc 2.41 sched_setattr() wrapper, for older targets */
	if (syscall(SYS_sched_setattr, 0, &attr, 0))
		LOG(Camss, Warning)
			<< "Focus worker utilisation clamp: " << strerror(errno)
			<< "; focus measures may run on a slow core";
}

void FocusWorker::Worker::run(uint32_t sequence, FrameBuffer *buffer,
			      Span<const uint8_t> luma, Size size,
			      unsigned int stride, Rectangle roi)
{
	auto start = std::chrono::steady_clock::now();
	double measure = focusMeasure(luma, size, stride, roi);
	auto time = std::chrono::steady_clock::now() - start;
	LOG(Camss, Debug)
		<< "Focus measure of frame " << sequence << ": " << measure << " in "
		<< std::chrono::duration_cast<std::chrono::microseconds>(time).count()
		<< " us on CPU " << sched_getcpu();

	owner_->invokeMethod(&FocusWorker::done, ConnectionTypeQueued, sequence,
			     buffer, measure);
}

void FocusWorker::done(uint32_t sequence, FrameBuffer *buffer, double measure)
{
	measured.emit(sequence, buffer, measure);
}

} /* namespace camss */

} /* namespace libcamera */
