/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Titan 170 VFE PIX geometry and ISP parameter helpers
 */

#pragma once

#include <array>
#include <optional>
#include <stdint.h>
#include <string>
#include <string_view>
#include <vector>

#include <libcamera/base/object.h>
#include <libcamera/base/signal.h>
#include <libcamera/base/span.h>
#include <libcamera/base/thread.h>

#include <libcamera/control_ids.h>
#include <libcamera/geometry.h>

namespace libcamera {

class FrameBuffer;

namespace camss {

/* VFE PIX output limits of the Titan 170 bus (VFE_PIX_170_MAX_WIDTH/HEIGHT) */
constexpr unsigned int kPixMaxOutputWidth = 4096;
constexpr unsigned int kPixMaxOutputHeight = 4096;

/* Line based write masters need 16 pixel wide lines, 4:2:0 even heights */
constexpr unsigned int kPixWidthAlignment = 16;
constexpr unsigned int kPixHeightAlignment = 2;

/*
 * The modes of the rear camera that run with phase data: the photo preview,
 * 1080p30, 1080p60 and 4K30. The full mode only as a preview, \a scaled.
 */
inline bool hybridFocusMode(const std::string &sensor, const Size &size, bool raw,
			    bool scaled = false)
{
	return sensor == "imx363" && !raw &&
	       (size == Size(2016, 1512) || size == Size(2016, 1136) ||
		size == Size(4032, 2272) || (scaled && size == Size(4032, 3024)));
}

/*
 * Whether phase-detect data can be captured with these formats. The CSID copies
 * its sink format to the PD pad (csid_try_format(), camss-csid.c), so pad and
 * buffer have the size of the image, and the data fills the first quarter of the
 * rows: \a sensor is the mode, \a stride and \a length are of the buffer.
 */
inline bool pdCaptureValid(const Size &sensor, const Size &pad, const Size &video,
			   unsigned int stride, uint64_t length)
{
	return pad == sensor && video == sensor && !(sensor.height % 4) &&
	       stride >= sensor.width * 5 / 4 &&
	       length >= uint64_t{ stride } * (sensor.height / 4);
}

/*
 * The image frame that a phase-detect buffer completed at \a time belongs to,
 * from \a sequence and \a reference of a statistics buffer and the frame
 * \a period. The PD output counts the buffers it filled (vfe_isr_wm_done(),
 * camss-vfe-17x.c) and starts after the image, whose count follows the sensor, so
 * its own number says nothing. Both complete at the end of the readout.
 */
inline std::optional<uint32_t> pdFrame(uint64_t time, uint32_t sequence,
				       uint64_t reference, uint64_t period)
{
	if (!period)
		return std::nullopt;

	const int64_t offset = static_cast<int64_t>(time - reference);
	const int64_t half = static_cast<int64_t>(period / 2);
	const int64_t frame = sequence + (offset + (offset < 0 ? -half : half)) /
						 static_cast<int64_t>(period);
	if (frame < 0)
		return std::nullopt;
	return frame;
}

/*
 * The time in frames of a lens write \a now, in the \a frame that began at
 * \a start, or none if it has to wait for the next one. The IPA learns only of the
 * \a last write before each frame, so there is one from each frame start to the
 * next. A frame start that is not known yet does not count.
 */
inline std::optional<double> lensWriteTime(double last, uint32_t frame, uint64_t start,
					   uint64_t now, uint64_t period)
{
	if (last >= frame)
		return std::nullopt;
	if (!start || !period || now < start)
		return frame;

	return frame + std::min(static_cast<double>(now - start) / period, 0.999);
}

/* AfPauseState: a paused autofocus may still have a scan to end. */
inline int32_t afPauseState(bool paused, int32_t afState)
{
	if (!paused)
		return controls::AfPauseStateRunning;
	return afState == controls::AfStateScanning ? controls::AfPauseStatePausing
						    : controls::AfPauseStatePaused;
}

struct PixMode {
	Size sensorSize;
	Size outputSize;
	/* On the sensor's fastest link, which selects its fastest variant */
	bool fast = false;
	/* The full width for 1080p, on the link between where there is one */
	bool wide = false;

	bool scaled() const { return outputSize != sensorSize; }
};

enum class SensorGainModel {
	Linear32,
	Reciprocal512,
	Reciprocal1024,
};

struct SensorProfile {
	SensorGainModel gainModel;
	bool fixedDiagnostic;
	/* Offer the RDI RAW route; false keeps an unqualified sensor NV12 only. */
	bool raw = true;
	/* Independent CSID and VFE pair; two active profiles may not share it. */
	unsigned int ife = 0;
};

inline std::string csidEntityName(unsigned int ife)
{
	return "msm_csid" + std::to_string(ife);
}

inline std::string vfePixEntityName(unsigned int ife)
{
	return "msm_vfe" + std::to_string(ife) + "_pix";
}

inline std::string vfeRdiEntityName(unsigned int ife)
{
	return "msm_vfe" + std::to_string(ife) + "_rdi0";
}

inline std::string vfeVideoEntityName(unsigned int ife)
{
	return "msm_vfe" + std::to_string(ife) + "_video3";
}

inline std::string vfeParamsEntityName(unsigned int ife)
{
	return "msm_vfe" + std::to_string(ife) + "_params";
}

inline std::string vfeStatsEntityName(unsigned int ife)
{
	return "msm_vfe" + std::to_string(ife) + "_stats";
}

/* Main sensors use an IPA; fixed diagnostic profiles require an opt-in. */
std::optional<SensorProfile> selectSensorProfile(const std::string &model,
					       const std::string &experimentalSensor);
double sensorGain(SensorGainModel model, int32_t code);
bool sensorGainRangeValid(SensorGainModel model, int32_t minimum, int32_t maximum);
std::optional<int32_t> sensorGainCode(SensorGainModel model, double gain,
				     int32_t minimum, int32_t maximum);

/* RDI lines of MIPI packed Bayer, aligned to 16 bytes (vfe_bpl_align_rdi()) */
constexpr unsigned int rawStride(unsigned int width, unsigned int bitsPerPixel)
{
	return ((width * bitsPerPixel + 7) / 8 + 15) / 16 * 16;
}

/*
 * NV12 lines. The PIX node aligns them to 16 bytes, the IPE to 32 and up to the
 * next 64. The GPU imports lines of a multiple of 64 bytes only, so a program
 * that shows the frames asks for those: it sets StreamConfiguration::stride to
 * them before validate(). Everybody else gets lines without padding, the only
 * ones that a web browser takes from PipeWire.
 */
constexpr unsigned int pixStride(unsigned int width, bool padded)
{
	return padded ? (width + 63) / 64 * 64 : (width + 31) / 32 * 32;
}

constexpr bool pixPadded(const Size &asked, unsigned int stride)
{
	return stride > asked.width && stride == pixStride(asked.width, true);
}

std::vector<PixMode> pixModes(const std::vector<Size> &sensorSizes,
			      const Size &maxInputSize);
const PixMode *selectPixMode(const std::vector<PixMode> &modes,
			     const Size &size);
void addFastMode(std::vector<PixMode> &modes);
void addWideMode(std::vector<PixMode> &modes);
std::optional<int32_t> sensorLink(const PixMode &mode, Span<const ControlValue> links);
PixMode sidePixMode(const std::vector<PixMode> &modes, const PixMode &full,
		    const Size &size);

/*
 * Experimental Titan 170 Bayer-stage blocks of qcom-camss-config.h, in the
 * 14-bit pipeline domain where a RAW10 level x is 16 * x. Per-channel arrays
 * are in R, Gr, Gb, B order unless noted. The driver validates the ranges.
 */
constexpr unsigned int kLscNodes = 17 * 13;

struct BlsParams {
	uint16_t offset;
	uint32_t scaleQ11;
	/* Residual thresholds, R, B, Gr, Gb order */
	std::array<uint16_t, 4> thresholds;
};

/* Eight knees delimit nine segments of a base and a Q11 slope */
struct LinearizationParams {
	std::array<std::array<uint16_t, 8>, 4> knee;
	std::array<std::array<uint16_t, 9>, 4> base;
	std::array<std::array<uint32_t, 9>, 4> slopeQ11;
};

struct LscParams {
	/* Mesh geometry in Bayer quads */
	uint16_t subgridWidth;
	uint16_t subgridHeight;
	uint16_t offsetX;
	uint16_t offsetY;
	uint8_t interpolationFactor;
	/* 17x13 row-major Q10 gains in [1024, 8191] */
	std::array<std::array<uint16_t, kLscNodes>, 4> gains;
};

struct DemuxParams {
	std::array<uint16_t, 4> gainQ10;
	uint16_t blackOffset;
};

struct BpcParams {
	/* R/G, B/G, G/R, G/B white balance ratios */
	std::array<uint32_t, 4> ratioQ12;
	uint16_t blackLevel;
	uint16_t bpcOffset;
	uint16_t bccOffset;
	uint16_t threshold;
	uint8_t hotDisabled;
	uint8_t coldDisabled;
	uint8_t sameChannel;
	uint8_t fmax;
	uint8_t fmin;
};

/* struct camss_params_abf, two-dimensional fields flattened row-major */
struct AbfParams {
	std::array<uint16_t, 64> noiseBase;
	std::array<uint16_t, 64> noiseDelta;
	uint32_t rSquareInit;
	std::array<uint16_t, 4> radialAnchor;
	int16_t bx;
	int16_t by;
	uint16_t blackLevel;
	uint16_t bpcOffset;
	uint16_t noiseAnchor;
	uint16_t noiseGap;
	std::array<uint16_t, 2> noiseLo;
	std::array<int16_t, 2> noiseSlope;
	std::array<uint8_t, 8> radialBase;
	std::array<uint8_t, 8> radialSlope;
	std::array<uint8_t, 8> radialShift;
	std::array<uint8_t, 4> curveOffset;
	std::array<uint8_t, 2> noiseShift;
	uint8_t rSquareShift;
	std::array<uint8_t, 2> pixelMatch;
	std::array<uint8_t, 6> distance;
	uint8_t fmax;
	uint8_t fmin;
	uint8_t maxShift;
	uint8_t minShift;
	uint8_t crossPlane;
	uint8_t singleBpc;

	bool operator==(const AbfParams &) const = default;
};

/*
 * struct camss_params_gtm: a luminance ratio curve applied to all three
 * colour channels before gamma, on the fixed 65 knot grid of the Titan 170
 * GTM10 block. Bases are unsigned 18-bit Q12 ratios (4096 is unity), slopes
 * signed 26-bit, the base step per input level times 256.
 */
struct GtmParams {
	std::array<uint32_t, 64> base;
	std::array<int32_t, 64> slope;
};

/*
 * struct camss_params_baf: Titan 170 BF v2.4 autofocus statistics over one
 * ROI in CAMIF pixels. A stream starts with it and may take another filter with
 * another tag later, and another ROI if the driver has titan170_baf_window.
 * Coefficients are Q14 in the
 * register order b10, b11, b12, b22, a11, a12, b20, b21, a21, a22.
 */
struct BafFilter {
	std::array<int16_t, 10> coefficients;
	uint8_t shift;
	uint32_t threshold;
	std::array<uint8_t, 17> coring;
	uint16_t gain;
};

struct BafParams {
	uint64_t frameTag;
	uint16_t left;
	uint16_t top;
	uint16_t width;
	uint16_t height;
	/* G_SEL: Gb instead of Gr */
	bool gb;
	BafFilter horizontal;
	BafFilter vertical;
	/* Before the filters, off without: 14 bit base, signed 14 bit step << 14 */
	std::optional<std::array<uint32_t, 32>> gamma;
};

struct IspParams {
	/* Red, green and blue white balance gains */
	std::array<double, 3> wbGains;
	/* Row-major RGB to RGB colour correction matrix */
	std::array<double, 9> ccm;
	/* Red, green and blue gamma curves, 65 knots in [0, 1023] */
	std::array<std::array<uint16_t, 65>, 3> gamma;
	/* Global tone mapping, serialized only when set */
	std::optional<GtmParams> gtm;

	/* Bayer-stage blocks, serialized only when set */
	std::optional<AbfParams> abf;
	std::optional<BpcParams> bpc;
	std::optional<DemuxParams> demux;
	std::optional<LscParams> lsc;
	std::optional<LinearizationParams> linearization;
	std::optional<BlsParams> bls;

	/* Autofocus statistics, serialized only when set, startup only */
	std::optional<BafParams> baf;
	/* The area of the histogram: left, top, width, height in CAMIF pixels */
	std::optional<std::array<int, 4>> histogramArea;
};

const IspParams &defaultIspParams();
IspParams sensorIspParams(std::string_view model);
std::vector<uint8_t> serializeIspParams(const IspParams &params,
					bool gamma = true);
unsigned int bayerLevel(const IspParams &params, unsigned int channel,
			unsigned int value);

double focusMeasure(Span<const uint8_t> luma, const Size &size,
		    unsigned int stride, Rectangle roi = {});

/*
 * Runs focusMeasure() on its own thread, in submission order, and emits
 * measured on the thread that created it, so that the measure does not hold
 * up that thread's event loop.
 */
class FocusWorker : public Object
{
public:
	FocusWorker();
	~FocusWorker();

	void measure(uint32_t sequence, FrameBuffer *buffer,
		     Span<const uint8_t> luma, const Size &size,
		     unsigned int stride, Rectangle roi = {});
	void flush();

	Signal<uint32_t, FrameBuffer *, double> measured;

private:
	class Worker : public Object
	{
	public:
		Worker(FocusWorker *owner) : owner_(owner) {}
		void run(uint32_t sequence, FrameBuffer *buffer,
			 Span<const uint8_t> luma, Size size,
			 unsigned int stride, Rectangle roi);
		void sync() {}
		void boost();

	private:
		FocusWorker *owner_;
	};

	void done(uint32_t sequence, FrameBuffer *buffer, double measure);

	Thread thread_;
	Worker worker_;
};

} /* namespace camss */

} /* namespace libcamera */
