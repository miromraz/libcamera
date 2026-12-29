/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Phase-detect autofocus calibration of the Pixel 4a rear module (IMX363)
 *
 * The module calibration is the flash of the LC898123F40 OIS controller, read
 * as 759 32-bit words (3036 bytes, BengalOS/tools/hwtest/
 * camera-calibration-rear.py). The stock CamX formatter (camera.sm6150.so
 * 0x4a9b18, addresses from com.qti.sensormodule.metric_imx363.bin) builds the
 * Google PD library's calibration from it: a defocus conversion coefficient
 * (DCC) grid that turns a phase disparity into a lens move, plus the
 * infinity and macro actuator codes (FormatAFData 0x4a78f4). The values come
 * from the owner's phone; they are never part of the source tree.
 *
 * Standard C++ only, so that the host tests build it without libcamera.
 */

#pragma once

#include <cmath>
#include <optional>
#include <stddef.h>
#include <stdint.h>
#include <utility>
#include <vector>

namespace libcamera::ipa::camss::google {

/* Length of the stock rear calibration read, in bytes */
constexpr unsigned int kPdafEepromSize = 0xbdc;

/*
 * A PD frame of the IMX363: samples per row (left, right per pair) and rows, the
 * full width and a quarter of the rows of its sensor mode.
 */
struct PdafLayout {
	unsigned int width, rows;

	unsigned int pairs() const { return width / 2; }
	/* 1 for the full width, 2 for the binned modes */
	unsigned int downsampling() const { return 4032 / width; }
	/*
	 * The pairs from one block of two to the next. Stock has the PD data
	 * unpacked to 16 bits in all rear modes (the com.qti.chi.override.so links
	 * and PDSensorNativePatternInfo of the sensor module), and for such a
	 * binned frame its wrapper asks for overlapping blocks
	 * (com.google.stats.pdaf.so 0x105590, the core's 0x1c47e0).
	 */
	unsigned int blockStep() const { return 2 / downsampling(); }
};

/*
 * The PD layout of a sensor mode, or nothing for a mode other than the four the
 * core was checked in: 4032x3024, 4032x2272, 2016x1512 and 2016x1136.
 */
std::optional<PdafLayout> pdafLayout(unsigned int width, unsigned int height);

struct PdafCalibration {
	unsigned int width = 0;
	unsigned int height = 0;
	unsigned int qShift = 0;
	std::vector<int16_t> dcc;	/* row-major [height][width] */
	int16_t infinityDac = 0;
	int16_t macroDac = 0;

	bool parse(const std::vector<uint8_t> &dump);

	std::optional<int32_t> defocus(float disparity, unsigned int x,
				       unsigned int y, const PdafLayout &layout) const;
};

/*
 * Tuning of the Google PD core's classical path (private tables, section
 * pdaf.core, from the stock wrapper): the saturation level as a fraction of
 * the 13-bit range and the valid fraction of the window that enables the
 * saturation mask, then the confidence ramp of the peak estimator, a scale
 * from scaleLow to scaleHigh over the curvature curvatureLow..curvatureHigh.
 */
struct PdafCoreTuning {
	float overflowLevel;
	float overflowRatio;
	float curvatureLow;
	float curvatureHigh;
	float scaleLow;
	float scaleHigh;
};

/* The AF window, as fractions of the frame */
struct PdafRoi {
	float left, top, right, bottom;
	/* Blocks of sixteen rows instead of four */
	bool coarse = false;
	/* Leave out saturated blocks, stock does up to 30 fps (0x105b84) */
	bool mask = true;
};

/* Block-matching sums of one tile, per shift from shiftMin up */
struct PdafCurve {
	int shiftMin;
	std::vector<int64_t> num, denLeft, denRight;
};

struct PdafWindow {
	/* Stock phase difference, in pixels of the full 4032 wide frame */
	float phase;
	/* 0..1 */
	float confidence;
	/* Centre in pairs and rows of the PD frame, for the DCC grid */
	unsigned int x, y;
};

PdafRoi pdafWindow(const PdafRoi &roi, const PdafLayout &layout);

std::optional<std::pair<int, unsigned int>> pdafSearchRange(float lensFraction, const PdafLayout &layout);

std::optional<std::vector<PdafCurve>>
pdafBlockMatch(const uint8_t *frame, size_t size, unsigned int stride,
	       const PdafLayout &layout, const PdafRoi &roi, unsigned int tiles, int shiftMin,
	       unsigned int shifts, const PdafCoreTuning &tuning);

PdafWindow pdafEstimate(const PdafCurve &curve, const PdafCoreTuning &tuning);

std::optional<std::vector<PdafWindow>>
pdafProcess(const uint8_t *frame, size_t size, unsigned int stride,
	    const PdafLayout &layout, const PdafRoi &roi, unsigned int tiles, float lensFraction,
	    const PdafCoreTuning &tuning);

/*
 * The lens position as a fraction of the module's infinity..macro DAC range,
 * for pdafSearchRange(); none for an unknown lens code (-1). The lens code is
 * 2047 - DAC (lc898219xi).
 */
std::optional<float> pdafLensFraction(int32_t lensCode, const PdafCalibration &calibration);

/*
 * Checks the core tuning and the AF's confidence rows (gain, low, high), as
 * the IPA loads them: PD stays off unless they are usable.
 */
bool pdafTuningValid(const PdafCoreTuning &tuning, const std::vector<float> &rows);

/* The AF's low and high confidence thresholds at a sensor gain */
std::pair<float, float> pdafThresholds(const std::vector<float> &rows, float gain);

/*
 * The stock AF's PD confidence count (CMetricPd::ProcessStats): a window
 * confidence in 1/1000 above \a low counts twice, above \a high sets three
 * counts, below \a low resets; confident from the third count on, so after
 * two frames above \a low or one above \a high.
 */
class PdafConfidence
{
public:
	bool update(int32_t confidence, float low, float high);
	void reset() { count_ = 0; }

private:
	unsigned int count_ = 0;
};

/*
 * The stock actuator code to move to. \a gain is the code per defocus unit,
 * sign included; it is a hardware measurement, not a stock value.
 */
inline int32_t pdafLensTarget(int32_t lensDac, int32_t defocus, float gain)
{
	return lensDac + static_cast<int32_t>(std::lround(gain * defocus));
}

} /* namespace libcamera::ipa::camss::google */
