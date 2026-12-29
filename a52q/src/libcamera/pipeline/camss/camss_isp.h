/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Titan 170 VFE PIX geometry and ISP parameter helpers
 */

#pragma once

#include <array>
#include <deque>
#include <optional>
#include <stdint.h>
#include <string>
#include <utility>
#include <vector>

#include <libcamera/base/span.h>

#include <libcamera/controls.h>
#include <libcamera/geometry.h>

namespace libcamera {

namespace camss {

/* VFE PIX output limits of the Titan 170 bus (VFE_PIX_170_MAX_WIDTH/HEIGHT) */
constexpr unsigned int kPixMaxOutputWidth = 4096;
constexpr unsigned int kPixMaxOutputHeight = 4096;

/* Line based write masters need 16 pixel wide lines, 4:2:0 even heights */
constexpr unsigned int kPixWidthAlignment = 16;
constexpr unsigned int kPixHeightAlignment = 2;

struct PixMode {
	Size sensorSize;
	Size outputSize;
};

enum class SensorGainModel {
	Linear32,
	Reciprocal1024,
	Linear256,
};

struct SensorProfile {
	SensorGainModel gainModel;
	/* The mode stock runs, for the viewfinder, video and photos */
	Size size;
	/* In the names of its stock tuning and sockets; the main camera has none */
	std::string name;
	bool fixedDiagnostic = false;
};

/*
 * Only the main camera is qualified by default. Others are opt-in: by \a cameras,
 * names of SensorProfile separated by commas, with their stock tuning.
 */
std::optional<SensorProfile> selectSensorProfile(const std::string &model,
						 const std::string &experimentalSensor,
						 const std::string &cameras = {});
double sensorGain(SensorGainModel model, int32_t code);
std::optional<int32_t> sensorGainCode(SensorGainModel model, double gain,
				     int32_t minimum, int32_t maximum);

/* RDI lines of MIPI packed Bayer, aligned to 16 bytes (vfe_bpl_align_rdi()) */
constexpr unsigned int rawStride(unsigned int width, unsigned int bitsPerPixel)
{
	return ((width * bitsPerPixel + 7) / 8 + 15) / 16 * 16;
}

std::vector<PixMode> pixModes(const std::vector<Size> &sensorSizes,
			      const Size &maxInputSize);
const PixMode *selectPixMode(const std::vector<PixMode> &modes,
			     const Size &size);

/* Synthetic domain for offline lensStep tests. These numbers must
 * never reach an actuator. The public pipeline disables focus writes.
 */
constexpr bool kCalibratedLens = false;
constexpr int32_t kLensMin = 200;
constexpr int32_t kLensMax = 700;
constexpr int32_t kLensStep = 64;

int32_t lensStep(int32_t from, int32_t target);

/*
 * Sensor controls waiting for the frame start from which they take effect in
 * the frame they are for. Stock AEC takes the exposure of a frame from the
 * decision it made for it, so a decision must not come early either.
 */
class SensorUpdates
{
public:
	/* For \a applyFrame, or the next frame possible instead of all others if 0 */
	void queue(uint32_t applyFrame, const ControlList &controls);
	/* The update to push at the start of \a frame, in effect \a delay later */
	std::optional<ControlList> take(uint32_t frame, unsigned int delay);
	void clear() { updates_.clear(); }

private:
	std::deque<std::pair<uint32_t, ControlList>> updates_;
};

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
 * AF (BF) statistics windows and filters, as struct camss_params_bf: the
 * windows {left, top, width, height}, region = row * 5 + column, and the
 * registers in the driver's order (10 filter words, 2 coring thresholds).
 */
constexpr unsigned int kBfRegions = 25;

struct BfParams {
	std::array<std::array<uint16_t, 4>, kBfRegions> windows;
	std::array<uint32_t, 12> registers;

	bool operator==(const BfParams &o) const
	{
		return windows == o.windows && registers == o.registers;
	}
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
	std::optional<BfParams> bf;

	/* Digital zoom window, null for the whole image; serialized when set */
	std::optional<Rectangle> crop;
};

const IspParams &defaultIspParams();
std::vector<uint8_t> serializeIspParams(const IspParams &params,
					bool gamma = true);
unsigned int bayerLevel(const IspParams &params, unsigned int channel,
			unsigned int value);

double focusMeasure(Span<const uint8_t> luma, const Size &size,
		    unsigned int stride);

/*
 * The AE modes the requests ask for, manual values being those of the last
 * manual period. Both manual without a value is a lock: stock's AEC then keeps
 * its whole decision, of which the exposure time and gain are only a part.
 */
struct AeModes {
	bool exposureAuto = true;
	bool gainAuto = true;
	bool valued = false;

	void update(const ControlList &controls);
	bool automatic() const { return exposureAuto && gainAuto; }
	bool locked() const { return !exposureAuto && !gainAuto && !valued; }
	/* Whether a decision of stock's AEC is in force */
	bool stock() const { return automatic() || locked(); }
};

/*
 * Digital zoom, in pixels of the sensor image. Stock zooms up to 10x, by an IFE
 * crop and the rest in the IPE, whose output scaler is not used here: that rest
 * is upscaled by the CPU.
 */
constexpr unsigned int kMaxZoom = 10;

/* What is shown for \a crop: of the shape of \a output, inside the image */
Rectangle zoomRegion(const Rectangle &crop, const Size &image, const Size &output);
/*
 * The window around \a region the IFE can fill \a output with. It has no
 * upscaler, and its scaled image is at most 4096 wide, as stock's.
 */
Rectangle zoomWindow(const Rectangle &region, const Size &image, const Size &output);
/* What to show of a frame that holds \a window only, when \a region is wanted */
Rectangle zoomShown(const Rectangle &region, const Rectangle &window);

/*
 * Upscale a part of an 8-bit plane of \a size pixels of \a channels bytes to the
 * whole of it: \a region is left, top, width and height as fractions of it.
 */
void zoomPlane(uint8_t *data, unsigned int stride, const Size &size,
	       unsigned int channels, const std::array<double, 4> &region);

} /* namespace camss */

} /* namespace libcamera */
