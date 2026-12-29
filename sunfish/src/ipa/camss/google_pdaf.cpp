/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Phase-detect autofocus calibration of the Pixel 4a rear module (IMX363)
 *
 * Field addresses are those of the production layout. The stock code moves
 * them on DEV1.0/DEV1.1 boards only (camera.sm6150.so 0x515554); such a dump
 * fails the checksums here.
 */

#include "google_pdaf.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>

namespace libcamera::ipa::camss::google {

namespace {

/*
 * The stock reader reverses every 32-bit word of the first 0xb78 bytes
 * (camera.sm6150.so 0x514f8c); the fields are big endian in the result.
 */
uint8_t swappedByte(const std::vector<uint8_t> &dump, unsigned int offset)
{
	return dump[(offset & ~3u) + 3 - (offset & 3)];
}

uint16_t be16(const std::vector<uint8_t> &dump, unsigned int offset)
{
	return (swappedByte(dump, offset) << 8) | swappedByte(dump, offset + 1);
}

/* A block followed by the 16-bit sum of its bytes */
bool checksumValid(const std::vector<uint8_t> &dump, unsigned int start,
		   unsigned int end)
{
	uint16_t sum = 0;
	for (unsigned int i = start; i < end; i++)
		sum += swappedByte(dump, i);
	return sum == be16(dump, end);
}

/* PD block: gain maps from 0x770, then Q, width, height and the DCC grid */
constexpr unsigned int kPdBlock = 0x770;
constexpr unsigned int kPdChecksum = 0xb50;
constexpr unsigned int kDccQ = 0xaea;
constexpr unsigned int kDccWidth = 0xaec;
constexpr unsigned int kDccHeight = 0xaee;
constexpr unsigned int kDcc = 0xaf0;
/* The metric bin's DCC count; the stock formatter reads exactly this many */
constexpr unsigned int kDccCount = 48;

/* AF block: infinity then macro codes, each up/forward/down */
constexpr unsigned int kAfBlock = 0x760;
constexpr unsigned int kAfChecksum = 0x76c;
constexpr unsigned int kInfinityForward = 0x762;
constexpr unsigned int kMacroForward = 0x768;

/* PD rows of the uncropped frame at full resolution (af-pdaf.md step 6) */
constexpr unsigned int kPdRows = 756;

} /* namespace */

std::optional<PdafLayout> pdafLayout(unsigned int width, unsigned int height)
{
	if (!(width == 4032 && (height == 3024 || height == 2272)) &&
	    !(width == 2016 && (height == 1512 || height == 1136)))
		return std::nullopt;
	return PdafLayout{ width, height / 4 };
}

/**
 * \brief Read the PDAF calibration from the rear module's raw flash dump
 * \param[in] dump The 3036 bytes in bus order
 *
 * The grid shape is the module's own Q, width and height, bounded as the
 * Google core accepts them (width 1..16, height 1..11), and must hold the
 * 48 coefficients the stock formatter copies. The infinity and macro codes
 * are the forward-facing ones CamX selects. Both blocks must pass their
 * checksums.
 *
 * \return True on success, false for any other layout, leaving no grid
 */
bool PdafCalibration::parse(const std::vector<uint8_t> &dump)
{
	*this = {};
	if (dump.size() != kPdafEepromSize ||
	    !checksumValid(dump, kPdBlock, kPdChecksum) ||
	    !checksumValid(dump, kAfBlock, kAfChecksum))
		return false;

	unsigned int q = be16(dump, kDccQ);
	unsigned int w = be16(dump, kDccWidth);
	unsigned int h = be16(dump, kDccHeight);
	if (q > 15 || w < 1 || w > 16 || h < 1 || h > 11 || w * h != kDccCount)
		return false;

	int16_t infinity = static_cast<int16_t>(be16(dump, kInfinityForward));
	int16_t macro = static_cast<int16_t>(be16(dump, kMacroForward));
	/* The Google core rejects equal codes */
	if (infinity == macro)
		return false;

	width = w;
	height = h;
	qShift = q;
	dcc.resize(kDccCount);
	for (unsigned int i = 0; i < kDccCount; i++)
		dcc[i] = static_cast<int16_t>(be16(dump, kDcc + 2 * i));
	infinityDac = infinity;
	macroDac = macro;
	return true;
}

/**
 * \brief Convert a phase disparity to defocus, as the Google core's mode 1
 * \param[in] disparity The disparity of a tile, in the core's pixel units
 * \param[in] x The tile centre, in pairs of the PD frame
 * \param[in] y The tile centre, in rows of the PD frame
 * \param[in] layout The PD frame. The grid covers the uncropped one, so a 16:9
 * mode starts three quarters of a cell inside it (stock-af-spec-20261222.md 9.1)
 *
 * The tile takes the nearest grid cell, no interpolation, and defocus is the
 * cell's coefficient times the disparity truncated to an integer
 * (libgoog_pdaf_core_imx363.so 0x1c4fb4, 0x1c560c). The unit is the stock
 * actuator code per the calibration, unverified on Linux.
 *
 * \return The defocus, or nothing for a tile outside the grid
 */
std::optional<int32_t> PdafCalibration::defocus(float disparity, unsigned int x,
						unsigned int y,
						const PdafLayout &layout) const
{
	if (dcc.empty())
		return std::nullopt;

	/* parse() accepts at most 16x11 cells, so none is empty */
	const unsigned int fullRows = kPdRows / layout.downsampling();
	const unsigned int cellWidth = layout.pairs() / width;
	const unsigned int cellHeight = fullRows / height;
	const unsigned int col = x / cellWidth;
	const unsigned int row = ((fullRows - layout.rows) / 2 + y) / cellHeight;
	if (col >= width || row >= height)
		return std::nullopt;

	float coefficient = static_cast<float>(dcc[row * width + col]) /
			    static_cast<float>(1u << qShift);
	return static_cast<int32_t>(coefficient * disparity);
}

/*
 * The classical path of the Google PD core, PdafGetDefocus in
 * libgoog_pdaf_core_imx363.so (file address 0xb6abc). One kernel serves all
 * layouts, in blocks of two pairs, see PdafLayout::blockStep(). Checked bit for bit (the
 * block-matching sums) and to float rounding (phase, confidence) against the
 * stock library run under qemu-user, pixel-pdaf-real.md and
 * stock-af-spec-20261222.md 9.1.
 */
namespace {

/* Block matching (Halide pipelines 0x26c768, 16-row blocks 0x27f2ec) */
constexpr unsigned int kBlackLevel = 64;
/* Image margin of the saturation mask: 5-wide minimum and 7x31 box */
constexpr int kMaskRows = 3;
constexpr int kMaskCols = 15 + 2;
/* Sobel margin, and the shift each tile keeps room for */
constexpr int kSobelRows = 1;
constexpr int kSobelCols = 7;
constexpr int kShiftMargin = 12;
/* Larger ones reach into the Sobel margin, which repeats the window's edge */
constexpr int kShiftLimit = kShiftMargin + kSobelCols;
/* The stock code subtracts the third tile's mean from all later tiles */
constexpr unsigned int kLastMeanTile = 2;

/* Euclidean division by a positive divisor, as Halide's */
int64_t floorDiv(int64_t a, int64_t b)
{
	int64_t q = a / b;
	return q - (a % b < 0);
}

/* Mean of rows of a tile, each row's mean taken first, both rounded down */
template<typename F>
int64_t tileMean(unsigned int rows, unsigned int cols, F &&value)
{
	int64_t sum = 0;
	for (unsigned int y = 0; y < rows; y++) {
		int64_t row = 0;
		for (unsigned int x = 0; x < cols; x++)
			row += value(y, x);
		sum += floorDiv(row, cols);
	}
	return floorDiv(sum, rows);
}

} /* namespace */

/**
 * \brief The window the stock wrapper gives the core for an AF window
 * \param[in] roi The AF window
 * \param[in] layout The PD frame
 *
 * A window too narrow grows around its centre and stays in the frame; one too low
 * grows at its top (com.google.stats.pdaf.so 0x105060, for unpacked frames). One of 0.3 or more in
 * either direction takes the coarse rows. Non-stock: not when that leaves fewer
 * than three of them, where the stock core does not return.
 */
PdafRoi pdafWindow(const PdafRoi &roi, const PdafLayout &layout)
{
	const float minWidth = 0.06f;
	const float minHeight = 0.025f * layout.downsampling();
	PdafRoi out = roi;
	if (roi.right - roi.left < minWidth) {
		out.left = std::clamp((roi.left + roi.right - minWidth) / 2, 0.0f, 1.0f - minWidth);
		out.right = out.left + minWidth;
	}
	if (roi.bottom - roi.top < minHeight) {
		out.top = std::max(roi.bottom - minHeight, 0.0f);
		out.bottom = std::max(roi.bottom, minHeight);
	}
	out.coarse = (out.right - out.left >= 0.3 || out.bottom - out.top >= 0.3) &&
		     static_cast<int>(layout.rows * out.bottom) -
			     static_cast<int>(layout.rows * out.top) >= 3 * 16;
	return out;
}

/**
 * \brief The shifts the core searches at a lens position
 * \param[in] lensFraction The lens position, 0 at infinity and 1 at macro
 * \param[in] layout The PD frame
 *
 * The core takes the lens position in GAF units and scales it with its
 * built-in infinity and macro positions (0x2b5250); a fraction of the
 * module's infinity..macro range is the same ratio if GAF units are linear in
 * the actuator code (INFERRED). Shifts are in units of the layout's
 * blockStep().
 *
 * \return The lowest shift and the shift count, or nothing for a lens
 * position far outside the range
 */
std::optional<std::pair<int, unsigned int>> pdafSearchRange(float lensFraction,
							   const PdafLayout &layout)
{
	/* Any real position is within a few ranges; this keeps the casts defined */
	if (!(std::abs(lensFraction) < 100.0f))
		return std::nullopt;

	const float f = lensFraction * 10.0f - 10.0f;
	const float step = layout.blockStep();
	int low = static_cast<int>(std::floor(f / step)) - 2;
	int count = 3 + static_cast<int>(std::ceil((f + 10.0f) / step)) - low;
	if (low > -2)
		low = -1;
	if (low + count <= 1)
		low += 2 - (low + count);
	if (count < 3 || low < -kShiftLimit || low + count - 1 > kShiftLimit)
		return std::nullopt;
	return std::make_pair(low, static_cast<unsigned int>(count));
}

/**
 * \brief Block-match the left and right phases of an IMX363 PD frame
 * \param[in] frame The PD frame, RAW10 CSI-2 packed
 * \param[in] size The bytes at \a frame
 * \param[in] stride The bytes per row
 * \param[in] layout The frame's samples per row and rows, see pdafLayout()
 * \param[in] roi The window, see pdafWindow()
 * \param[in] tiles The tiles across the window
 * \param[in] shiftMin The first shift, in units of the layout's blockStep()
 * \param[in] shifts The shift count
 * \param[in] tuning The core tuning
 *
 * Blocks of two pairs by four rows (sixteen, divided by four, for a coarse
 * window) are summed above the black level and scaled to 12 bits. A 15x3
 * horizontal gradient, less its tile mean, is correlated between left and right
 * per shift. Blocks within 3 rows and 15 columns of five saturated blocks in a
 * row are left out, if that keeps more than the ratio of the window.
 *
 * The two halves of the pixels are shaded in opposite directions, and stock
 * does not correct that: only the DCC grid of its calibration is read
 * (0x104588). Blocks that overlap in the binned frame give the gradient the
 * width in the picture that it has in the full modes. With blocks side by side
 * it is twice as wide, and the shading alone moves the phase by about 90 lens
 * codes.
 *
 * \return Per tile the numerator and denominators of the normalised
 * correlation, or nothing for a window too small or outside the frame
 */
std::optional<std::vector<PdafCurve>>
pdafBlockMatch(const uint8_t *frame, size_t size, unsigned int stride,
	       const PdafLayout &layout, const PdafRoi &roi, unsigned int tiles, int shiftMin,
	       unsigned int shifts, const PdafCoreTuning &tuning)
{
	if (!frame || !pdafLayout(layout.width, 4 * layout.rows))
		return std::nullopt;

	const int pairs = layout.pairs();
	const int rows = layout.rows;
	const int step = layout.blockStep();
	const unsigned int line = layout.width / 4 * 5;
	if (stride < line || size < static_cast<size_t>(stride) * (rows - 1) + line ||
	    !tiles || !shifts || shifts > 2 * kShiftLimit + 1 || shiftMin < -kShiftLimit ||
	    shiftMin + static_cast<int>(shifts) - 1 > kShiftLimit ||
	    !(roi.left >= 0.0f && roi.left < roi.right && roi.right <= 1.0f &&
	      roi.top >= 0.0f && roi.top < roi.bottom && roi.bottom <= 1.0f))
		return std::nullopt;

	const int blockRows = roi.coarse ? 16 : 4;
	const int blockShift = roi.coarse ? 2 : 0;
	const int x0 = static_cast<int>(pairs * roi.left);
	const int y0 = static_cast<int>(rows * roi.top);
	const int W = (static_cast<int>(pairs * roi.right) - x0) / step;
	const int H = (static_cast<int>(rows * roi.bottom) - y0) / blockRows;
	const int sobelRows = H - 2 * kSobelRows;
	const int sobelCols = W - 2 * kSobelCols;
	const int tileWidth = sobelCols / static_cast<int>(tiles);
	const int n = tileWidth - 2 * kShiftMargin;
	if (sobelRows < 1 || n < 1)
		return std::nullopt;

	/*
	 * Block sums with the mask margin, on the frame's grid of columns from
	 * x0 and of rows from y0. Outside the frame (only the mask sees it)
	 * blocks are clamped, except below where rows are. approx: the last
	 * overlapping block of a row has its only pair twice, stock differs there.
	 */
	const int MW = W + 2 * kMaskCols, MH = H + 2 * kMaskRows;
	std::vector<int32_t> left(MW * MH), right(MW * MH);
	auto sample = [&](int y, int pair, unsigned int phase) {
		y = std::clamp(y, 0, rows - 1);
		pair = std::min(pair, pairs - 1);
		const uint8_t *group = frame + static_cast<size_t>(y) * stride + pair / 2 * 5;
		const unsigned int s = (pair & 1) * 2 + phase;
		int v = (group[s] << 2) | ((group[4] >> (2 * s)) & 3);
		return static_cast<int32_t>(std::max(v, static_cast<int>(kBlackLevel)) - kBlackLevel);
	};
	for (int by = 0; by < MH; by++) {
		for (int bx = 0; bx < MW; bx++) {
			const int ry = y0 % blockRows +
				       std::max(y0 / blockRows + by - kMaskRows, 0) * blockRows;
			const int first = x0 % step;
			const int px = first + std::clamp(x0 / step + bx - kMaskCols, 0,
							  (pairs - first) / step - 1) * step;
			for (int dx = 0; dx < 2; dx++) {
				int32_t l = 0, r = 0;
				for (int dy = 0; dy < blockRows; dy++) {
					l += sample(ry + dy, px + dx, 0);
					r += sample(ry + dy, px + dx, 1);
				}
				left[by * MW + bx] += l >> blockShift;
				right[by * MW + bx] += r >> blockShift;
			}
		}
	}
	auto at = [&](const std::vector<int32_t> &v, int y, int x) {
		return v[(y + kMaskRows) * MW + x + kMaskCols];
	};

	/* Scale the window to 12 bits */
	int32_t maximum = 0;
	for (int y = 0; y < H; y++)
		for (int x = 0; x < W; x++)
			maximum = std::max({ maximum, at(left, y, x), at(right, y, x) });
	int bits = 0;
	while (bits < 32 && (maximum >> bits))
		bits++;
	const int scale = bits - 12;
	auto normalised = [&](const std::vector<int32_t> &v, int y, int x) {
		int32_t s = at(v, y, x);
		return scale >= 0 ? s >> scale : s << -scale;
	};

	/* Gradient: weights 2,2,1,1,1,1,1 outwards, rows above and below at 6 and 7 */
	const int SW = sobelCols + 2 * kSobelCols;
	auto sobel = [&](const std::vector<int32_t> &v) {
		std::vector<int32_t> out(sobelRows * SW);
		for (int y = 0; y < sobelRows; y++) {
			const int cy = y + kSobelRows;
			for (int cx = 0; cx < SW; cx++) {
				int32_t side[2] = { 0, 0 };
				for (int s = 0; s < 2; s++) {
					const int dir = s ? 1 : -1;
					for (int j = 1; j <= 7; j++) {
						const int c = std::clamp(cx + dir * j, 0, W - 1);
						side[s] += (j >= 6 ? 2 : 1) * normalised(v, cy, c);
						if (j >= 6)
							side[s] += normalised(v, cy - 1, c) +
								   normalised(v, cy + 1, c);
					}
				}
				out[y * SW + cx] = (side[0] >> 1) - (side[1] >> 1);
			}
		}
		return out;
	};
	const std::vector<int32_t> sl = sobel(left), sr = sobel(right);

	/* Saturation: five blocks in a row above the level, in either phase */
	/* In float, as the stock pipelines (0x34cf98) */
	const int32_t level = static_cast<int32_t>(tuning.overflowLevel * 8191.0f);
	const int OW = W + 2 * (kMaskCols - 2);
	/* Sums of all blocks above and left, for the box below */
	std::vector<int32_t> over((OW + 1) * (MH + 1));
	for (int y = 0; y < MH; y++) {
		int32_t row = 0;
		for (int x = 0; x < OW; x++) {
			int32_t m = std::numeric_limits<int32_t>::max();
			for (int dx = 0; dx < 5; dx++) {
				const int i = y * MW + x + dx;
				m = std::min(m, std::max(left[i], right[i]));
			}
			row += m > level;
			over[(y + 1) * (OW + 1) + x + 1] = over[y * (OW + 1) + x + 1] + row;
		}
	}
	std::vector<uint8_t> valid(H * W);
	unsigned int validCount = 0;
	for (int y = 0; y < H; y++)
		for (int x = 0; x < W; x++) {
			const int32_t *top = &over[y * (OW + 1) + x];
			const int32_t *bottom = top + (2 * kMaskRows + 1) * (OW + 1);
			constexpr int box = 2 * (kMaskCols - 2) + 1;
			const bool c = bottom[box] - bottom[0] != top[box] - top[0];
			valid[y * W + x] = !c;
			validCount += !c;
		}
	/* The stock count and area are 16-bit */
	const bool masked = roi.mask && static_cast<float>(static_cast<int16_t>(validCount)) >
			    tuning.overflowRatio * static_cast<float>((H * W) & 0xffff);
	std::vector<int32_t> mask(sobelRows * SW);
	for (int y = 0; y < sobelRows; y++)
		for (int x = 0; x < SW; x++)
			mask[y * SW + x] = !masked || valid[(y + kSobelRows) * W + x];

	std::vector<int64_t> meanL(tiles), meanR(tiles);
	for (unsigned int t = 0; t < tiles; t++) {
		const int c = kSobelCols + t * tileWidth;
		meanL[t] = tileMean(sobelRows, tileWidth, [&](int y, int x) {
			return sl[y * SW + c + x];
		});
		meanR[t] = tileMean(sobelRows, tileWidth, [&](int y, int x) {
			return sr[y * SW + c + x];
		});
	}

	std::vector<PdafCurve> curves(tiles);
	for (unsigned int t = 0; t < tiles; t++) {
		const unsigned int m = std::min(t, kLastMeanTile);
		/* The gradients of the tile and its margin less their mean, 0 where left out */
		const int TW = tileWidth + 2 * kSobelCols;
		std::vector<int32_t> a(sobelRows * TW), b(sobelRows * TW);
		for (int y = 0; y < sobelRows; y++)
			for (int x = 0; x < TW; x++) {
				const int i = y * SW + t * tileWidth + x;
				a[y * TW + x] = mask[i] * (sl[i] - meanL[m]);
				b[y * TW + x] = mask[i] * (sr[i] - meanR[m]);
			}

		PdafCurve &curve = curves[t];
		curve.shiftMin = shiftMin;
		for (unsigned int k = 0; k < shifts; k++) {
			const int s = shiftMin + static_cast<int>(k);
			int64_t num = 0, denLeft = 0, denRight = 0;
			/* As tileMean(), all three at once */
			for (int y = 0; y < sobelRows; y++) {
				const int32_t *l = &a[y * TW + kShiftLimit];
				const int32_t *r = &b[y * TW + kShiftLimit + s];
				const int32_t *ml = &mask[y * SW + t * tileWidth + kShiftLimit];
				const int32_t *mr = ml + s;
				int64_t lr = 0, ll = 0, rr = 0;
				for (int x = 0; x < n; x++) {
					lr += static_cast<int64_t>(l[x]) * r[x];
					ll += static_cast<int64_t>(l[x]) * (l[x] * mr[x]);
					rr += static_cast<int64_t>(r[x]) * (r[x] * ml[x]);
				}
				num += floorDiv(lr, n);
				denLeft += floorDiv(ll, n);
				denRight += floorDiv(rr, n);
			}
			curve.num.push_back(floorDiv(num, sobelRows));
			curve.denLeft.push_back(floorDiv(denLeft, sobelRows));
			curve.denRight.push_back(floorDiv(denRight, sobelRows));
		}
	}
	return curves;
}

/**
 * \brief Locate the correlation peak of a tile (0x2b5818)
 * \param[in] curve The block-matching sums
 * \param[in] tuning The core tuning
 *
 * The normalised correlation's maximum is refined by a parabola through its
 * neighbours; the confidence is the refined peak scaled by the tuning's ramp
 * over the parabola's curvature. A shift is four pixels of the full frame in
 * all layouts.
 *
 * A peak at the first or last shift gives that shift, too small and with a
 * confidence that may be near 1. Stock does nothing against it, the scan moves
 * there and measures again.
 *
 * \return The phase (0 without confidence) and confidence, the window centre
 * left at 0
 */
PdafWindow pdafEstimate(const PdafCurve &curve, const PdafCoreTuning &tuning)
{
	const size_t count = curve.num.size();
	std::vector<float> q(count);
	for (size_t i = 0; i < count; i++) {
		double d = std::sqrt(static_cast<double>(curve.denLeft[i]) *
				     static_cast<double>(curve.denRight[i]));
		q[i] = std::abs(d) < 1.1920929e-06 ? 0.0f
		       : static_cast<float>(static_cast<double>(curve.num[i]) / d);
	}
	if (count < 2)
		return { 0.0f, 0.0f, 0, 0 };

	size_t i = std::max_element(q.begin(), q.end()) - q.begin();
	size_t l = i - 1, r = i + 1;
	if (i == 0)
		l = r = 1;
	else if (i == count - 1)
		l = r = i - 1;

	const float c = q[r] + (q[l] - 2.0f * q[i]);
	const float curvature = -0.5f * c;
	float scale;
	if (curvature < tuning.curvatureLow)
		scale = tuning.scaleLow;
	else if (curvature > tuning.curvatureHigh)
		scale = tuning.scaleHigh;
	else
		scale = tuning.scaleLow + (tuning.scaleHigh - tuning.scaleLow) *
			(curvature - tuning.curvatureLow) /
			(tuning.curvatureHigh - tuning.curvatureLow);
	const float delta = -(q[r] - q[l]) / (2.0f * c + 1.1920929e-07f);
	const float index = static_cast<float>(i) + delta;
	const float peak = q[i] + ((q[r] - q[l]) * delta + delta * c * delta) * 0.5f;
	const float confidence = std::clamp(peak * scale, 0.0f, 1.0f);
	/*
	 * Without confidence the stock core reports no phase (seen in replay);
	 * this also catches a NaN from a zero curvature.
	 */
	if (!(confidence > 0.0f))
		return { 0.0f, 0.0f, 0, 0 };
	return { (index + static_cast<float>(curve.shiftMin)) * 4.0f,
		 confidence, 0, 0 };
}

/**
 * \brief Phase difference and confidence of each tile of a window
 * \param[in] frame,size,stride,layout The PD frame, see pdafBlockMatch()
 * \param[in] roi The window, see pdafWindow()
 * \param[in] tiles The tiles across the window
 * \param[in] lensFraction The lens position, see pdafSearchRange()
 * \param[in] tuning The core tuning
 *
 * \return The tiles left to right, with their centres for the DCC grid, or
 * nothing for an invalid window, frame or lens position
 */
std::optional<std::vector<PdafWindow>>
pdafProcess(const uint8_t *frame, size_t size, unsigned int stride,
	    const PdafLayout &layout, const PdafRoi &roi, unsigned int tiles, float lensFraction,
	    const PdafCoreTuning &tuning)
{
	auto range = pdafSearchRange(lensFraction, layout);
	if (!range)
		return std::nullopt;
	auto curves = pdafBlockMatch(frame, size, stride, layout, roi, tiles, range->first,
				     range->second, tuning);
	if (!curves)
		return std::nullopt;

	const unsigned int pairs = layout.pairs();
	const unsigned int x0 = static_cast<unsigned int>(pairs * roi.left);
	const unsigned int y0 = static_cast<unsigned int>(layout.rows * roi.top);
	const unsigned int tileWidth = (static_cast<unsigned int>(pairs * roi.right) - x0) / tiles;
	const unsigned int height = static_cast<unsigned int>(layout.rows * roi.bottom) - y0;
	std::vector<PdafWindow> windows;
	for (unsigned int t = 0; t < tiles; t++) {
		PdafWindow w = pdafEstimate((*curves)[t], tuning);
		w.x = x0 + static_cast<unsigned int>((t + 0.5f) * tileWidth);
		w.y = y0 + static_cast<unsigned int>(0.5f * height);
		windows.push_back(w);
	}
	return windows;
}

std::optional<float> pdafLensFraction(int32_t lensCode, const PdafCalibration &calibration)
{
	if (lensCode < 0)
		return std::nullopt;
	return static_cast<float>(2047 - lensCode - calibration.infinityDac) /
	       (calibration.macroDac - calibration.infinityDac);
}

bool pdafTuningValid(const PdafCoreTuning &tuning, const std::vector<float> &rows)
{
	auto finite = [](float v) { return std::isfinite(v); };
	const float core[] = { tuning.overflowLevel, tuning.overflowRatio, tuning.curvatureLow,
			       tuning.curvatureHigh, tuning.scaleLow, tuning.scaleHigh };
	if (!std::all_of(std::begin(core), std::end(core), finite) ||
	    !(tuning.overflowLevel > 0.0f) || !(tuning.overflowRatio >= 0.0f) ||
	    !(tuning.curvatureLow < tuning.curvatureHigh))
		return false;

	/* Rows by increasing gain; a negative low would count no-confidence frames */
	if (rows.empty() || rows.size() % 3 || !std::all_of(rows.begin(), rows.end(), finite))
		return false;
	for (size_t i = 0; i < rows.size(); i += 3)
		if (!(rows[i + 1] >= 0.0f && rows[i + 1] <= rows[i + 2]) ||
		    (i && !(rows[i] > rows[i - 3])))
			return false;
	return true;
}

/*
 * As CMetricPd::UpdateFrameTuningParam (0x12b4e4): the first row at or above
 * the gain, interpolated towards the row before it; the first row below it,
 * the last row above it.
 */
std::pair<float, float> pdafThresholds(const std::vector<float> &rows, float gain)
{
	if (!(gain > rows[0]))
		return { rows[1], rows[2] };
	for (size_t i = 3; i < rows.size(); i += 3) {
		if (gain <= rows[i]) {
			const float a = (rows[i] - gain) / (rows[i] - rows[i - 3]);
			return { rows[i + 1] + a * (rows[i - 2] - rows[i + 1]),
				 rows[i + 2] + a * (rows[i - 1] - rows[i + 2]) };
		}
	}
	return { rows[rows.size() - 2], rows[rows.size() - 1] };
}

/* CMetricPd::ProcessStats (0x12bce8), against the thresholds cast to int */
bool PdafConfidence::update(int32_t confidence, float low, float high)
{
	const int32_t lo = static_cast<int32_t>(low), hi = static_cast<int32_t>(high);
	count_ = std::min(count_ + (confidence > lo), 3u);
	if (confidence < lo)
		count_ = 0;
	else
		count_ = confidence > hi ? 3 : count_ + 1;
	return count_ > 2;
}

} /* namespace libcamera::ipa::camss::google */
