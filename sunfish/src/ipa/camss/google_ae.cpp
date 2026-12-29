/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Google AE of the Pixel 4a camera (see google_ae.h). Offsets T+x are bytes
 * into the GABC tuning table of the sensor mode, as named in the spec.
 */

#include "google_ae.h"

#include <algorithm>
#include <cmath>
#include <utility>
#include <string.h>
#include <time.h>

namespace libcamera::ipa::camss::google {

namespace {

constexpr size_t kTableSize = 1924;
constexpr size_t kFlickerSize = 112;
constexpr size_t kRegionSize = 48;
constexpr size_t kSa = 0x580; /* PhotoSensitivityAdjust block */
constexpr size_t kStairs = 0x6b0;
constexpr double kEps = 1.1920929e-07;

double clamp01(double x)
{
	return std::clamp(x, 0.0, 1.0);
}

uint32_t read32(const uint8_t *p)
{
	uint32_t v;
	memcpy(&v, p, 4);
	return v;
}

uint16_t read16(const uint8_t *p)
{
	uint16_t v;
	memcpy(&v, p, 2);
	return v;
}

/* Index and ratio of \a bv in the \a stride-byte BV table at \a p (GetBvRatio) */
std::pair<unsigned int, double> bvRatio(const uint8_t *p, size_t stride, double bv)
{
	auto at = [&](unsigned int i) {
		float v;
		memcpy(&v, p + i * stride, 4);
		return static_cast<double>(v);
	};
	unsigned int i = 0;
	if (bv > at(0))
		for (i = 1; i < 9 && at(i) < bv; i++)
			;
	unsigned int idx = i ? i - 1 : 0;
	double ratio = 0;
	if (std::abs(at(idx) - at(idx + 1)) >= 1e-4)
		ratio = clamp01((bv - at(idx)) / (at(idx + 1) - at(idx)));
	return { idx, ratio };
}

/* Interpolate the float at \a field of entries idx, idx + 1 */
double lerpField(const uint8_t *p, size_t stride, size_t field,
		 std::pair<unsigned int, double> r)
{
	float a, b;
	memcpy(&a, p + r.first * stride + field, 4);
	memcpy(&b, p + (r.first + 1) * stride + field, 4);
	return a + r.second * (static_cast<double>(b) - a);
}


/* Round half away from zero in float32, as the stock regression */
int roundAway(float x)
{
	return x <= 0 ? -static_cast<int>(0.5f - x) : static_cast<int>(x + 0.5f);
}

/* The quantile positions of the descriptor curves: 14, 8, 6 and 4 entries per curve */
constexpr double kQuantiles0[14] = { 0.07, 0.185, 0.28, 0.363, 0.44, 0.515, 0.59,
				     0.67, 0.76, 0.865, 0.935, 0.955, 0.973, 0.993 };
constexpr double kQuantiles1[8] = { 0.06, 0.19, 0.32, 0.45, 0.58, 0.71, 0.84, 0.97 };
constexpr double kQuantiles2[6] = { 0.1, 0.26, 0.42, 0.58, 0.74, 0.9 };
constexpr double kQuantiles3[4] = { 0.15, 0.45, 0.7, 0.95 };
/* Offset of the second and fourth curve to the first, in 1/1024 ln units (median of the examples) */
constexpr double kCurveOffset = -378;
/* approx: HAL input, the allowed under-exposure of the shot against the viewfinder */
constexpr double kMaxUnderexposure = 4;

/*
 * The Gcam AE of the HAL takes the saturation threshold of the statistics plus
 * one as their white level (TranslateStats, GcamAeAdapter::RunGcamAlgorithm).
 */
constexpr double kGcamWhite = 0x3bc1 / 16383.0;

double gcamWhite(const AeStats &stats)
{
	return stats.black + (stats.white - stats.black) * kGcamWhite;
}

} /* namespace */

namespace {

/* The middle of a picture, \a half quads wide */
std::array<int, 4> middle(int width, int height, int half)
{
	const int w = 2 * half, h = 2 * std::lround(static_cast<double>(half) * height / width);

	return { (width - w) / 2 & ~1, (height - h) / 2 & ~1, w, h };
}

} /* namespace */

std::array<int, 4> zoomArea(unsigned int width, unsigned int height, double zoom)
{
	/* Half the width at least, in quads: 64x48 cells of one each */
	const int least = std::max(64u, (48 * width + height - 1) / height);

	return middle(width, height,
		      std::max<int>(width / 2 / std::clamp(zoom, 1.0, 4032.0 / 384), least));
}

std::array<int, 4> countedArea(unsigned int width, unsigned int height, uint64_t quads)
{
	/* The height follows the width, so the count tells both exactly. */
	const long half = std::lround(std::sqrt(static_cast<double>(quads) * width / height));

	return middle(width, height, std::clamp<long>(half, 0, width / 2));
}

StatsWindow stockWindow(const std::array<int, 4> &crop, unsigned int cols, unsigned int rows)
{
	const int cellWidth = crop[2] / static_cast<int>(cols) & ~1;
	const int cellHeight = crop[3] / static_cast<int>(rows) & ~1;

	return { crop[0] + (crop[2] - cellWidth * static_cast<int>(cols)) / 2,
		 crop[1] + (crop[3] - cellHeight * static_cast<int>(rows)) / 2,
		 cellWidth, cellHeight };
}

std::vector<uint8_t> cutGrid(const uint8_t *regions, unsigned int cols, unsigned int rows,
			     const StatsWindow &grid, const StatsWindow &window)
{
	/* The old cells under each new column or row, and the share of each */
	auto shares = [](unsigned int n, int from, int size, int start, int step) {
		std::vector<std::vector<std::pair<unsigned int, double>>> out(n);
		for (unsigned int i = 0; i < n; i++) {
			const int a = start + static_cast<int>(i) * step, b = a + step;
			for (unsigned int j = 0; j < n; j++) {
				const int lo = std::max(a, from + static_cast<int>(j) * size);
				const int hi = std::min(b, from + static_cast<int>(j + 1) * size);
				if (hi > lo)
					out[i].emplace_back(j, static_cast<double>(hi - lo) / step);
			}
		}
		return out;
	};
	const auto across = shares(cols, grid.left, grid.cellWidth, window.left, window.cellWidth);
	const auto down = shares(rows, grid.top, grid.cellHeight, window.top, window.cellHeight);

	std::vector<uint8_t> out(size_t{ cols } * rows * kRegionSize);
	for (unsigned int y = 0; y < rows; y++) {
		for (unsigned int x = 0; x < cols; x++) {
			std::array<double, 8> sum{}, count{};
			for (const auto &[j, dy] : down[y]) {
				for (const auto &[i, dx] : across[x]) {
					const uint8_t *r = regions + (size_t{ j } * cols + i) * kRegionSize;
					for (unsigned int k = 0; k < 8; k++) {
						const uint8_t *half = r + 24 * (k / 4);
						sum[k] += dx * dy * read32(half + 4 * (k % 4));
						count[k] += dx * dy * read16(half + 16 + 2 * (k % 4));
					}
				}
			}
			uint8_t *w = &out[(size_t{ y } * cols + x) * kRegionSize];
			for (unsigned int k = 0; k < 8; k++) {
				/* Whole pixels, with the mean kept */
				const uint16_t n = std::lround(count[k]);
				const uint32_t s = n ? std::lround(sum[k] / count[k] * n) : 0;
				memcpy(w + 24 * (k / 4) + 4 * (k % 4), &s, sizeof(s));
				memcpy(w + 24 * (k / 4) + 16 + 2 * (k % 4), &n, sizeof(n));
			}
		}
	}
	return out;
}

std::vector<AeRoi> faceRois(const std::vector<std::array<float, 4>> &rects,
			    const std::array<float, 4> &crop)
{
	auto finite = [](const std::array<float, 4> &v) {
		return std::all_of(v.begin(), v.end(), [](float x) { return std::isfinite(x); });
	};
	const float L = crop[0], T = crop[1], W = crop[2], H = crop[3];
	std::vector<AeRoi> rois;
	if (!finite(crop) || !(W > 0) || !(H > 0))
		return rois;

	for (size_t i = 0; i < std::min<size_t>(rects.size(), 10); i++) {
		const std::array<float, 4> &r = rects[i];
		if (!finite(r) || !(r[2] > 0) || !(r[3] > 0))
			continue;
		const float left = std::max(r[0] - L, 0.0f);
		const float top = std::max(r[1] - T, 0.0f);
		const float w = W < r[2] + left ? W - left : r[2];
		const float h = H < r[3] + top ? H - top : r[3];
		if (!(w > 0) || !(h > 0))
			continue;

		AeRoi roi{ left / W, top / H, w / W, h / H, false };
		/* The bounds test of CalculateRoiLuma, in crop pixels */
		const float x = L + roi.x * W, y = T + roi.y * H;
		roi.inside = x + W * roi.width <= L + W && y + H * roi.height <= T + H &&
			     !(x < L) && !(y < T);
		rois.push_back(roi);
	}
	return rois;
}

std::pair<float, float> roiLuma(const std::vector<float> &map, unsigned int cols,
				unsigned int rows, const AeRoi &roi, float k)
{
	if (!(roi.x >= 0) || !(roi.y >= 0) || !(roi.width > 0) || !(roi.height > 0))
		return { 0, 0 };
	const float gw = static_cast<float>(cols), gh = static_cast<float>(rows);
	const unsigned int x0 = static_cast<unsigned int>(roi.x * gw);
	const unsigned int x1 = static_cast<unsigned int>((roi.x + roi.width) * gw);
	const unsigned int y0 = static_cast<unsigned int>(roi.y * gh);
	const unsigned int y1 = static_cast<unsigned int>((roi.y + roi.height) * gh);
	/* Not stock: the bounds test keeps the cells inside the grid; check the map too. */
	if (x1 <= x0 || y1 <= y0 || x1 > cols || y1 > rows ||
	    map.size() < static_cast<size_t>(cols) * rows)
		return { 0, 0 };

	const int nx = x1 - x0, ny = y1 - y0;
	float sum = 0, weight = 0;
	for (unsigned int y = y0; y < y1; y++) {
		const float fy = static_cast<float>(static_cast<int>(y - y0)) / ny - 0.5f;
		for (int i = 0; i < nx; i++) {
			const float fx = static_cast<float>(i) / nx - 0.5f;
			const float w = std::abs(std::sqrt(fy * fy + fx * fx)) / -0.70710677f * k + 1.0f;
			weight = w + weight;
			sum = sum + w * map[x0 + i + y * cols];
		}
	}
	weight = std::max(weight, 1.0f);
	return { sum / weight, weight };
}

bool GcamKnn::init(const TableFile &tables)
{
	std::vector<float> f;
	std::vector<uint16_t> w;
	if (!tables.get("ae.gcam.knn.f", TableFile::Float32, 11, &f) ||
	    !tables.get("ae.gcam.knn.w", TableFile::Uint16, 64, &w))
		return false;

	for (unsigned int i = 0; i < 2; i++) {
		std::vector<uint8_t> raw;
		if (!tables.get("ae.gcam.knn" + std::to_string(i), TableFile::Uint8, 0, &raw) ||
		    raw.empty() || raw.size() % sizeof(GcamScene))
			return false;
		records_[i].resize(raw.size() / sizeof(GcamScene));
		memcpy(records_[i].data(), raw.data(), raw.size());
		/* The search window is a binary search over the log scene brightness */
		if (!std::is_sorted(records_[i].begin(), records_[i].end(),
				    [](const GcamScene &a, const GcamScene &b) { return a.f1 < b.f1; }))
			return false;
		window_[i] = f[i];
		threshold_[i] = f[2 + i];
		tagScale_[i] = f[6 + i];
		norm_[i] = f[9 + i];
		std::copy_n(w.begin() + 32 * i, 32, weights_[i].begin());
	}
	alignment_ = f[4];
	offset_ = f[8];
	return true;
}

float GcamKnn::similarity(const GcamScene &a, const GcamScene &b, unsigned int mode) const
{
	if (window_[mode] < std::fabs(a.f1 - b.f1))
		return 0;

	/* The curves are compared up to the clipped fraction; short exposures are aligned first */
	const float c = std::min(std::max(std::max(a.f3, b.f3), 0.0f), 1.0f);
	const int idx = std::max(roundAway((1.0f - c) * 13.0f), 1);
	int offset = 0;
	if (mode == 0) {
		int k = roundAway(alignment_ * static_cast<float>(idx + 1));
		if (k > 12)
			k = 13;
		offset = -static_cast<int16_t>(a.c[k] - b.c[k]);
	}

	const auto &w = weights_[mode];
	auto term = [&](int i) -> uint64_t {
		return (static_cast<uint32_t>(std::abs(a.c[i] - b.c[i] + offset)) & 0xffff) * w[i];
	};

	float d;
	if (idx > 12) {
		uint64_t sum = 0;
		for (int i = 0; i < 32; i++)
			sum += term(i);
		d = norm_[mode] * static_cast<float>(static_cast<uint32_t>(sum));
	} else {
		const int ends[4][2] = { { 0, idx }, { 14, 14 + (4 * idx) / 7 },
					 { 22, 22 + (3 * idx) / 7 }, { 28, 28 + (2 * idx) / 7 } };
		uint64_t num = 0, den = 0;
		for (const auto &e : ends) {
			for (int i = e[0]; i <= e[1]; i++) {
				num += term(i);
				den += w[i];
			}
		}
		const uint32_t n = static_cast<uint32_t>(num), m = static_cast<uint32_t>(den);
		d = m ? (1.0f / static_cast<float>(m)) * static_cast<float>(n) : 0.0f;
	}

	float s = 1.0f / (d * 0.0009765625f + offset_);
	if (a.f4 != b.f4)
		s = s * tagScale_[mode];
	return s;
}

float GcamKnn::regress(const GcamScene &scene, unsigned int mode, float *best) const
{
	constexpr float kNoExamples = 128.0f;
	const std::vector<GcamScene> &records = records_[mode];
	if (best)
		*best = 0;
	if (records.empty() || !std::isfinite(scene.f1))
		return kNoExamples;

	const float lo = scene.f1 - window_[mode], hi = window_[mode] + scene.f1;
	auto first = std::lower_bound(records.begin(), records.end(), lo,
				      [](const GcamScene &r, float v) { return r.f1 < v; });
	auto last = std::upper_bound(records.begin(), records.end(), hi,
				     [](float v, const GcamScene &r) { return v < r.f1; });

	const float threshold = threshold_[mode];
	std::vector<std::pair<const GcamScene *, float>> kept;
	float smax = 0;
	for (auto it = first; it < last; ++it) {
		const float s = similarity(scene, *it, mode);
		smax = std::max(smax, s);
		if (smax * threshold <= s)
			kept.emplace_back(&*it, s);
	}
	if (smax == 0)
		return kNoExamples;
	if (best)
		*best = smax;

	/* Squared weights of the candidates that still reach the final threshold */
	const float a = -threshold / (1.0f - threshold), b = 1.0f / (1.0f - threshold);
	float sw = 0, swt = 0;
	for (const auto &[record, s] : kept) {
		if (!(smax * threshold <= s))
			continue;
		float w = a + (b * (1.0f / (smax + 0.001f))) * s;
		if (w <= 0)
			w = 0;
		const float ww = w * w;
		sw = sw + ww;
		swt = swt + ww * record->f0;
	}
	return sw > 0 ? swt * (1.0f / sw) : kNoExamples;
}

bool GcamLimits::load(const TableFile &tables)
{
	std::vector<float> sensor, limits, split, ux4;
	if (!tables.get("ae.gcam.sensor", TableFile::Float32, 2, &sensor) ||
	    !tables.get("ae.gcam.limits", TableFile::Float32, 6, &limits) ||
	    !tables.get("ae.gcam.hdrsplit", TableFile::Float32, 2, &split) || !(split[1] > 0))
		return false;
	*this = {};
	deviceMinTet = sensor[0];
	maxExposureMs = sensor[1];
	maxHdrRatio = limits[0];
	maxOverallGain = limits[1];
	postCaptureGain = { limits[2], limits[3] };
	highlightSaturation = limits[4];
	shadowSaturation = limits[5];
	rampStart = split[0];
	rampWidth = split[1];
	/* Optional: without it the see-in-the-dark mode is not available */
	if (tables.get("ae.gcam.ux4", TableFile::Float32, 2, &ux4)) {
		ux4Factor = ux4[0];
		ux4MaxExposureMs = ux4[1];
	}
	return true;
}

GcamLimits GcamLimits::forUx(unsigned int ux) const
{
	GcamLimits l = *this;
	if (ux == 4) {
		l.maxOverallGain *= ux4Factor;
		for (double &g : l.postCaptureGain)
			g *= ux4Factor;
		l.maxExposureMs = ux4MaxExposureMs;
	}
	return l;
}

ShotLimits shotLimits(const GcamLimits &limits, unsigned int ux, double exposureMs,
		      double gain, double viewfinderTet, double maxUnderexposure)
{
	const double rawTet = exposureMs * gain;
	const double post = limits.postCaptureGain[ux == 2 || ux == 4];
	double max = std::min(limits.maxOverallGain * exposureMs, post * rawTet);
	if (ux != 4)
		max = std::min(max, 32 * viewfinderTet);
	max = std::min(std::max(max, limits.deviceMinTet), limits.deviceMaxTet());
	const double min = std::min(std::max(limits.deviceMinTet, viewfinderTet / maxUnderexposure), max);
	return { min, max };
}

FinalizeResult finalizeAe(const GcamLimits &limits, const ShotLimits &shot, double idealShort,
			  double idealLong, double ev,
			  const std::function<double(double)> &fraction)
{
	const double lo = std::max(shot.min, limits.deviceMinTet);
	const double hi = std::min(shot.max, limits.deviceMaxTet());
	auto clamp = [&](double x) { return std::min(std::max(x, lo), hi); };

	const double e = std::exp2(ev);
	FinalizeResult r;
	r.clampedShort = clamp(e * std::min(idealShort, idealLong));
	r.clampedLong = clamp(e * idealLong);
	r.shortTet = r.clampedShort;
	r.longTet = r.clampedLong;
	r.weightedFraction = fraction(r.clampedLong);

	const double ratio = r.clampedLong / r.clampedShort;
	if (ratio > limits.maxHdrRatio) {
		/* The excess over the maximum ratio goes to the short exposure by a ramp over the clipped fraction */
		const double t = std::clamp((r.weightedFraction - limits.rampStart) / limits.rampWidth, 0.0, 1.0);
		const double k = ratio / limits.maxHdrRatio;
		r.shortTet = r.clampedShort * std::pow(k, t);
		r.longTet = r.clampedLong / std::pow(k, 1 - t);
	}
	return r;
}

/*
 * The bracketing on log TET of the stock search (libgcam_ae.so 0x22f514): the
 * next TET is on the line between the ends, kept 5 % away from either.
 * Not stock: that stops within 0.5 of the target, this one at the root.
 */
double avgLdrValueToTet(double target, double minTet, double maxTet,
			const std::function<double(double)> &ldr)
{
	constexpr double kLdrTolerance = 1e-9, kTetTolerance = 1e-12;
	double low = ldr(minTet), high = ldr(maxTet);
	if (target <= low)
		return minTet;
	if (target >= high)
		return maxTet;

	double lo = std::log(minTet), hi = std::log(maxTet);
	while (hi - lo > kTetTolerance) {
		const double x = lo + (hi - lo) * (0.9 * (target - low) / (high - low) + 0.05);
		const double value = ldr(std::exp(x));
		if (std::abs(value - target) < kLdrTolerance)
			return std::exp(x);
		if (value < target) {
			lo = x;
			low = value;
		} else {
			hi = x;
			high = value;
		}
	}
	return std::exp((lo + hi) / 2);
}

float GoogleAe::f32(size_t offset) const
{
	float v;
	memcpy(&v, &table_[offset], 4);
	return v;
}

uint32_t GoogleAe::u32(size_t offset) const
{
	return read32(&table_[offset]);
}

bool GoogleAe::init(const TableFile &tables, unsigned int width, unsigned int height)
{
	const std::string mode = "ae.gabc." + std::to_string(width) + "x" + std::to_string(height);
	if (!tables.get(mode, TableFile::Uint8, kTableSize, &table_) ||
	    !tables.get("ae.flicker", TableFile::Uint8, kFlickerSize, &flicker_) ||
	    !tables.get("ae.gcam.tone", TableFile::Float32, 0, &tone_) || tone_.size() < 2)
		return false;

	/* The runtime values of the Gcam AE tuning chain, see GcamLimits */
	if (!knn_.init(tables) || !gcamLimits_.load(tables))
		return false;
	/* Optional render inputs. Older tables and unsupported grids retain the original path. */
	std::vector<uint8_t> bytes;
	renderAvailable_ = tables.get("ae.gcam.render", TableFile::Uint8, sizeof(renderTables_), &bytes);
	defaultRoi_.clear();
	if (renderAvailable_) {
		memcpy(&renderTables_, bytes.data(), bytes.size());
		auto valid = [](int16_t v) { return v >= 0 && v <= 4095; };
		auto lut = [&](const auto &data) { return std::all_of(std::begin(data), std::end(data), valid); };
		renderAvailable_ = lut(renderTables_.punch) && lut(renderTables_.saturation) &&
				   renderTables_.response[0] > renderTables_.response[255] &&
				   std::is_sorted(std::rbegin(renderTables_.response), std::rend(renderTables_.response));
		auto weight = [](float v) { return v >= 0 && v <= 1e6f; };
		if (tables.get("ae.gcam.roi32x24", TableFile::Float32, 32 * 24, &defaultRoi_) &&
		    (!std::all_of(defaultRoi_.begin(), defaultRoi_.end(), weight) ||
		     *std::max_element(defaultRoi_.begin(), defaultRoi_.end()) <= 0))
			defaultRoi_.clear();
	}
	/* Optional: the live viewfinder keeps the metering of the HAL without it */
	photoMeter_.init(tables);
	/* Optional: no motion rule without it */
	motion_.init(tables);
	ux_ = 1;

	unsigned int n = u8(kStairs + 4);
	if (!n || n > 8 || u32(kStairs) != 0)
		return false;
	stairs_.clear();
	for (unsigned int i = 0; i < n; i++)
		stairs_.push_back({ f32(kStairs + 8 + 8 * i), f32(kStairs + 12 + 8 * i) });
	tesMin_ = std::max(stairs_[0][0] * stairs_[0][1], 1e-4);
	tesMax_ = stairs_.back()[0] * stairs_.back()[1];
	kmax_ = (1 << read16(&table_[0x14])) - 1;

	reset();
	return true;
}

bool GoogleAe::setUxMode(unsigned int ux)
{
	if (ux < 1 || ux > 4 || (ux == 4 && !(gcamLimits_.ux4Factor > 0)))
		return false;
	ux_ = ux;
	return true;
}

void GoogleAe::reset(double warmTes)
{
	/*
	 * The stock frame id is the CamX request id, which counts from 1 (the
	 * Session's per-pipeline counter in zeroed memory, incremented before
	 * use): the first statistics are frame 1, the gates below count from it.
	 */
	frame_ = 1;
	const double luma = std::max<double>(f32(0x18), 1.0);
	brightRatio_ = darkRatio_ = 0;
	frameLuma_ = weightedLuma_ = sensorLuma_ = luma;
	bands_.fill(luma);
	gcamLuma_ = lowLuma_ = midLuma_ = highLuma_ = luma;
	midTarget_ = lowTarget_ = highTarget_ = luma;
	/* approx: the AE state's initial DRC and dark-boost values are not lifted */
	drcGain_ = drcCap_ = darkBoost_ = darkBoostCap_ = 1;
	bvValid_ = false;
	bv_ = luxIndex_ = 0;
	underCap_ = bvCap_ = gcamRatio_ = gcamGain_ = gcamGainPrev_ = 1;
	gcamShort_ = gcamLong_ = cappedShort_ = 0;
	gcamTargetLuma_ = luma;
	tesLock_ = unlocked_ = false;
	atLimit_ = false;
	motion_.reset();
	motionRatio_.fill(1);
	weights_.clear();
	lumaMap_.clear();
	face_ = false;
	roiLuma_ = roiSize_ = roiWeight_ = 0;
	const double tes = warmTes > 0 ? warmTes : f32(kSa);
	for (Loop &l : loops_) {
		l = {};
		l.hist.fill(tes);
		l.out.fill(tes);
		l.baseline = tes;
	}
	/* Warm: meter from the first frame on, as if the stream had gone on */
	if (warmTes > 0)
		frame_ = 7;
}

/* Without the brightness history, a black picture makes that infinite; it starts with the first frame */
void GoogleAe::state(State &s)
{
	s(brightRatio_, darkRatio_, frameLuma_, weightedLuma_, sensorLuma_, bands_, bv_,
	  luxIndex_, gcamLuma_, lowLuma_, midLuma_, highLuma_, midTarget_,
	  lowTarget_, highTarget_, drcGain_, drcCap_, darkBoost_, darkBoostCap_, underCap_,
	  bvCap_, gcamShort_, gcamLong_, gcamRatio_, gcamTargetLuma_, cappedShort_, gcamGain_,
	  gcamGainPrev_, motionRatio_);
	for (Loop &l : loops_)
		s(l.hist, l.out, l.baseline, l.lastEv, l.tolMult, l.oscNorm, l.esFill,
		  l.converged, l.convergedOut, l.warm);
}

/*
 * The stock core is not even told of a new session: its exposure, lumas and
 * targets stay (see google_state.h), whatever the time between. On the phone
 * its first frame has the last exposure, and the scene changes that from the
 * fifth frame on, before the frames spatial() waits for at a cold start.
 */
bool GoogleAe::resume(State &s, bool motion)
{
	reset();
	state(s);
	bool valid = s.ok();
	for (Loop &l : loops_) {
		valid = valid && l.hist[0] > 0 && l.out[0] > 0;
		/* The first frame has the last exposure, and no other is on its way. */
		l.hist.fill(std::clamp(l.hist[0], tesMin_, tesMax_));
		l.out.fill(std::clamp(l.out[0], tesMin_, tesMax_));
	}
	if (!motion)
		motionRatio_.fill(1);
	if (valid)
		frame_ = 7;
	else
		reset();
	return valid;
}

/* SpatialAnalysis, centre-weighted metering (spec 3.3) */
void GoogleAe::spatial(const AeStats &stats)
{
	const unsigned int w = stats.cols, h = stats.rows, n = w * h;
	if (n < 2)
		return;

	if (w != weightCols_ || h != weightRows_ || weights_.empty()) {
		/* GenerateSpatialWeights: half-resolution Tukey window */
		const double beta = std::max<double>(f32(0x44), 0.01);
		double p = f32(0x48);
		if (std::abs(p) < 0.1)
			p = 0.1;
		const double floor = f32(0x4c);
		const double r0 = (1 - beta) * 0.5 / p, r1 = (1 + beta) * 0.5 / p;
		weights_.assign((w >> 1) * (h >> 1), 0);
		for (unsigned int y = 0; y < h; y += 2) {
			for (unsigned int x = 0; x < w; x += 2) {
				const double dy = static_cast<double>(y) / h - 0.5;
				const double dx = static_cast<double>(x) / w - 0.5;
				const double d = std::sqrt(dy * dy + dx * dx);
				const double t = d <= r0 ? 1
					       : d > r1 ? 0
							: (std::cos(p * 3.1416 / beta * (d - r0)) + 1) * 0.5;
				const size_t i = (y / 2) * (w >> 1) + x / 2;
				if (i < weights_.size())
					weights_[i] = floor + (1 - floor) * t;
			}
		}
		weightCols_ = w;
		weightRows_ = h;
	}

	const double cR = f32(0x08), cG = f32(0x0c), cB = f32(0x10);
	auto luma = [&](const std::array<double, 4> &a) {
		return cR * a[0] + cG * (a[2] * 0.5 + a[1] * 0.5) + cB * a[3];
	};
	const double brightThr = read16(&table_[0x34]), satWeight = f32(0x38);
	const double darkThr = read16(&table_[0x3c]), darkWeight = f32(0x40);
	const double bden = std::max(kmax_ - brightThr, 1.0), dden = std::max(darkThr, 1.0);
	const double range = stats.white - stats.black;
	const unsigned int w2 = w >> 1, h2 = h >> 1;
	lumaMap_.assign(n, 0);

	std::array<double, 4> wsum{}, sum{};
	double wtot = 0, br = 0, dr = 0, lc = 0;
	for (unsigned int y = 0; y < h; y++) {
		for (unsigned int x = 0; x < w; x++) {
			const uint8_t *r = stats.regions + (y * w + x) * kRegionSize;
			/*
			 * GetStats: the pixels below and above the saturation
			 * threshold are limited apart. approx: the kernel grid
			 * keeps the black level, so the means are
			 * black-subtracted and scaled to the table bit depth.
			 */
			std::array<double, 4> avg, raw;
			static constexpr unsigned int kOrder[4] = { 0, 2, 3, 1 }; /* R Gr Gb B */
			for (unsigned int c = 0; c < 4; c++) {
				const unsigned int k = kOrder[c];
				auto level = [&](const uint8_t *half) {
					const uint16_t count = read16(half + 16 + 2 * k);
					const double mean = count ? static_cast<double>(read32(half + 4 * k)) / count : 0;
					return count ? std::max((mean - stats.black) * kmax_ / range, 0.0) : 0;
				};
				const double low = level(r), high = level(r + 24);
				const unsigned int saturated = read16(r + 40 + 2 * k);
				const double share = static_cast<double>(saturated) /
						     std::max(read16(r + 16 + 2 * k) + saturated, 1u);
				raw[c] = low + (high - low) * share;
				avg[c] = std::min(u_ * low, kmax_);
				avg[c] += (std::min(u_ * high, kmax_) - avg[c]) * share;
			}
			const double l = std::clamp(luma(avg), 0.0, kmax_);
			lumaMap_[y * w + x] = l;
			lc += std::clamp(luma(raw), 0.0, kmax_);

			const double b = std::max((l - brightThr) / bden, 0.0);
			const double d = std::max((darkThr - l) / dden, 0.0);
			double wt = l < brightThr ? (darkThr <= l ? 1.0 : (1 - d) + d * darkWeight)
						  : (1 - b) + b * satWeight;

			/* WeightBilinearInterpolation */
			const unsigned int x0 = x >> 1, y0 = y >> 1;
			const unsigned int x1 = (x & 1) ? std::min(x0 + 1, w2 - 1) : x0;
			const unsigned int y1 = (y & 1) ? std::min(y0 + 1, h2 - 1) : y0;
			wt *= 0.25 * (weights_[y0 * w2 + x0] + weights_[y0 * w2 + x1] +
				      weights_[y1 * w2 + x0] + weights_[y1 * w2 + x1]);

			wtot += wt;
			for (unsigned int c = 0; c < 4; c++) {
				wsum[c] += wt * avg[c];
				sum[c] += avg[c];
			}
			br += b;
			dr += d;
		}
	}
	for (unsigned int c = 0; c < 4; c++) {
		wsum[c] /= wtot;
		sum[c] /= n;
	}
	weightedLuma_ = std::clamp(luma(wsum), 0.0, kmax_);
	frameLuma_ = std::clamp(luma(sum), 0.0, kmax_);
	sensorLuma_ = std::clamp(lc / n, 0.0, kmax_);
	brightRatio_ = br / n;
	darkRatio_ = dr / n;
}

/*
 * SpatialRoiAnalysis with face ROIs (there is no touch input) and
 * CalculateFinalLuma: the ROI luma is the mean of the faces' lumas weighted
 * by their weight sums; a face is metered once it is the only ROI kind and
 * some face has weight.
 */
void GoogleAe::spatialRoi(const AeStats &stats)
{
	face_ = false;
	roiLuma_ = roiSize_ = 0;
	if (faces_.empty())
		return;

	float size = 0, sum = 0, total = 0;
	for (const AeRoi &roi : faces_) {
		size = std::max(size, roi.width);
		/* CalculateRoiLuma: frames after the fifth, within the crop */
		if (!roi.inside || frame_ <= 5)
			continue;
		const auto [luma, weight] = roiLuma(lumaMap_, stats.cols, stats.rows, roi, f32(0xfc));
		total += weight;
		sum += weight * luma;
	}
	roiSize_ = size;
	if (std::abs(total) <= kEps)
		return;
	face_ = true;
	roiLuma_ = sum / total;
}

/* The faces within the picture, as the Gcam code gets them */
std::vector<GcamMotion::Face> GoogleAe::seenFaces(const AeStats &stats) const
{
	std::vector<GcamMotion::Face> faces;
	for (const AeRoi &roi : faces_) {
		if (roi.inside)
			faces.push_back({ roi.x + roi.width / 2, roi.y + roi.height / 2,
					  (roi.width * stats.cols + roi.height * stats.rows) / 2 /
						  std::max(stats.cols, stats.rows) });
	}
	return faces;
}

/* HistogramAnalysis (spec 3.3) */
void GoogleAe::histogram(const AeStats &stats)
{
	/*
	 * approx: the stock input is a 256-bin per-channel histogram (band
	 * ratios of channel 1); ours is one 1024-bin histogram of Bayer-quad
	 * means, black-subtracted and rebinned to 256 bins.
	 */
	constexpr unsigned int kBins = 256;
	std::array<double, kBins> bins{};
	/*
	 * CalTargets sets the band means against the luma at the gcam exposure
	 * (gcamLuma_), which is what the stock sensor runs at, so its histogram
	 * has that scale. Ours runs at another one: bring the levels to it. What
	 * our longer exposure clipped counts as just clipped, how much brighter
	 * it is nobody knows.
	 */
	const double range = (stats.white - stats.black) * stats.exposureTime * 1000 * stats.gain /
			     loops_[2].out[kPipe - 1];
	for (size_t i = 0; i < stats.histogram.size(); i++) {
		const double v = std::clamp((i * stats.histogramScale - stats.black) * kmax_ / range,
					    0.0, kmax_);
		const unsigned int j = std::min<unsigned int>(v * kBins / (kmax_ + 1), kBins - 1);
		bins[j] += stats.histogram[i];
	}
	std::array<double, kBins> cdf;
	double acc = 0;
	for (unsigned int i = 0; i < kBins; i++)
		cdf[i] = acc += bins[i];
	if (cdf[kBins - 1] <= 1e-4)
		return;

	/* CalHistAvgLo/Hi: mean bin index inside a CDF band */
	auto first = [&](double p) {
		unsigned int i = 0;
		while (i < kBins - 1 && cdf[i] < cdf[kBins - 1] * p)
			i++;
		return i;
	};
	auto bandMean = [&](double start, double end) {
		unsigned int i0 = first(start), i1 = first(end);
		double s = 0, c = 0;
		for (unsigned int i = i0; i <= i1; i++) {
			s += bins[i] * i;
			c += bins[i];
		}
		return c ? s / c : 0.0;
	};

	/* GetBvHistogramTargets: band i uses the table at T+0xd8 - 0x20 i */
	const double sc = (kmax_ + 1) / kBins;
	const double a = f32(0xf8);
	for (unsigned int band = 0; band < 4; band++) {
		const size_t tab = 0xd8 - 0x20 * band;
		auto bvAt = [&](unsigned int k) { return static_cast<double>(f32(tab + 8 * k)); };
		auto tgtAt = [&](unsigned int k) { return static_cast<double>(f32(tab + 8 * k + 4)); };
		const unsigned int seg = (bv_ <= bvAt(0) || bv_ <= bvAt(1)) ? 0 : bv_ <= bvAt(2) ? 1 : 2;
		double t = 0;
		if (std::abs(bvAt(seg) - bvAt(seg + 1)) >= 1e-4)
			t = clamp01((bv_ - bvAt(seg)) / (bvAt(seg + 1) - bvAt(seg)));
		const double target = tgtAt(seg) + t * (tgtAt(seg + 1) - tgtAt(seg));

		const double avg = std::min(std::max(sc * bandMean(f32(0x58 + 8 * band),
								    f32(0x5c + 8 * band)),
						     1.0),
					    kmax_);
		bands_[band] = a * bands_[band] + (1 - a) * (target / avg) * gcamLuma_;
	}
}

/* CalculateTemporalFilterSpeed */
double GoogleAe::filterSpeed(double x, double y) const
{
	const double maxDelta = std::pow(1.03, u32(0x534));
	const double minDelta = std::pow(1.03, u32(0x538));
	const double ratio = x <= y ? y / x : x / y;
	const double fast = f32(0x53c), slow = f32(0x540);
	double speed = slow;
	if (ratio > maxDelta)
		speed = fast;
	else if (ratio >= minDelta)
		speed = slow + (fast - slow) * ((ratio - minDelta) / (maxDelta - minDelta));
	/* The face ROI speed scale of PhotoSensitivityAdjust */
	if (face_ && u8(kSa + 0x60))
		speed *= f32(kSa + 0x64);
	return speed;
}

/* SceneAnalysis (spec 3.3): lumas and the low, mid and high targets */
void GoogleAe::scene()
{
	const uint8_t *view = &table_[0x100];
	/* GetBvRatio: a metered face selects the face ROI BV tables */
	const size_t bvTable = face_ ? 0x88 : 0x10;
	const auto r = bvRatio(view + bvTable, 12, bv_);

	/*
	 * CombineMeasuredLumas: the mid luma moves from the weighted frame luma
	 * towards the face luma by the face weight. That weight comes from the
	 * size of the widest face (FaceSizeWeightAdjust, in place of the BV
	 * table's ROI weight), times RoiWeightAdjust by the face to frame luma
	 * ratio, within [0, 1].
	 */
	roiWeight_ = 0;
	if (face_) {
		const double maxSize = f32(0x560), minSize = f32(0x564);
		double w = 0;
		if (minSize < maxSize) {
			w = f32(0x568);
			if (roiSize_ <= maxSize) {
				w = f32(0x56c);
				if (minSize <= roiSize_) {
					double t = 0;
					if (std::abs(minSize - maxSize) >= 1e-4)
						t = std::max((roiSize_ - minSize) / (maxSize - minSize), 0.0);
					w += (f32(0x568) - w) * t;
				}
			}
		}

		double adjust = 1;
		if (u8(0x544) && roiLuma_ >= 1e-4) {
			const bool darker = roiLuma_ < weightedLuma_;
			const double ratio = darker ? weightedLuma_ / roiLuma_ : roiLuma_ / weightedLuma_;
			const size_t o = darker ? 0x548 : 0x554;
			double t = 0;
			if (std::abs(f32(o + 4) - f32(o)) >= 1e-4)
				t = clamp01((ratio - f32(o + 4)) / (f32(o) - f32(o + 4)));
			adjust = f32(o + 8) + t * (1 - f32(o + 8));
		}
		roiWeight_ = std::clamp(w * adjust, 0.0, 1.0);
	}
	midLuma_ = weightedLuma_ + roiWeight_ * (roiLuma_ - weightedLuma_);
	const Loop &mid = loops_[0], &low = loops_[1], &gc = loops_[2], &high = loops_[3];
	const double g = gc.out[kPipe - 1];
	if (g != 0) {
		gcamLuma_ = midLuma_ * (g / std::max(tesMin_, mid.out[kPipe - 1]));
		lowLuma_ = gcamLuma_ * (low.out[kPipe - 1] / std::max(tesMin_, g));
		highLuma_ = gcamLuma_ * (high.out[kPipe - 1] / std::max(tesMin_, g));
	}

	/*
	 * CalculateLumaTargets. approx: the AWB green gains are taken as 1
	 * (normalised gains), so the target is not divided.
	 */
	const double base = lerpField(view + bvTable, 12, 4, r);

	/* CalculateHistogramTargets: median of the three upper bands, bounded */
	const double a = bands_[3], b = bands_[2], c = bands_[1];
	const double median = std::max(std::min(a, b), std::min(std::max(a, b), c));
	const double lo = lerpField(view + 0x178, 8, 4, r) * base;
	const double hi = lerpField(view + (face_ ? 0x218 : 0x1c8), 8, 4, r) * base;
	midTarget_ = std::min(hi, std::max(lo, median));
	lowTarget_ = highTarget_ = midTarget_;

	auto speed = [&](double x, double y) { return filterSpeed(x, y); };

	/* CalculateLowTarget */
	const double drcCap = lerpField(view + (face_ ? 0x2b8 : 0x268), 8, 4, r);
	double s = speed(drcCap, drcCap_);
	if (median >= 1e-4) {
		drcCap_ = s * drcCap + drcCap_ * (1 - s);
		double gain = std::max(std::min(midTarget_ / median, drcCap_), 1.0);
		const double q = drcGain_ / gain, tol = f32(0x530);
		if (q >= 1 - tol && q <= 1 + tol)
			gain = drcGain_;
		drcGain_ = gain;
		lowTarget_ = midTarget_ / gain;
	}

	/* CalculateHighTarget */
	const double boostCap = lerpField(view + 0x308, 12, 4, r);
	s = speed(boostCap, darkBoostCap_);
	if (midTarget_ >= 1e-4) {
		darkBoostCap_ = s * boostCap + darkBoostCap_ * (1 - s);
		const double want = lerpField(view + 0x308, 12, 8, r) * (bands_[0] / midTarget_);
		darkBoost_ = std::max(std::min(want, darkBoostCap_), 1.0);
		highTarget_ = midTarget_ * darkBoost_;
	}
}

/* PhotoSensitivityAdjust::SpeedControl */
double GoogleAe::speedControl(double target, double luma) const
{
	size_t o;
	double m;
	if (luma > target) {
		o = kSa + 0x30;
		m = brightRatio_;
	} else if (luma < target) {
		o = kSa + 0x44;
		m = darkRatio_;
	} else {
		return 1.0;
	}
	const double span = std::max(static_cast<double>(f32(o + 4)) - f32(o), 0.001);
	return std::max(f32(o + 8) * clamp01((m - f32(o)) / span) + 1.0, 0.0);
}

/* PhotoSensitivityAdjust Execute: EvCompensation, then SensitivityAdjust */
void GoogleAe::adjust(unsigned int type, double target, double luma, bool ready)
{
	Loop &l = loops_[type];
	auto shift = [](std::array<double, kPipe> &a, double v) {
		std::copy_backward(a.begin(), a.end() - 1, a.end());
		a[0] = v;
	};
	const double kp = std::max<double>(f32(kSa + 8 + 4 * type), 1e-4);

	/* EvCompensation, not FATP */
	const double ev = std::clamp<double>(ev_, -f32(0x30), f32(0x30));
	if (std::abs(ev) >= 1e-4) {
		const double t = std::clamp(std::exp2(ev) * l.baseline, tesMin_, tesMax_);
		shift(l.hist, t);
		l.out[0] = t;
		l.converged = ev == l.lastEv;
		l.lastEv = ev;
		return;
	}
	l.baseline = l.hist[0];
	l.lastEv = ev;

	/* SensitivityAdjust */
	if (std::abs(luma) < 1)
		luma = 1;
	const unsigned int interval = u8(kSa + 0x28);
	if (tesLock_ || (interval ? frame_ % interval : frame_)) {
		l.converged = true;
		shift(l.hist, l.hist[0]);
		/*
		 * Not in stock, where the sensor runs the gcam loop and only the
		 * ratio of two loops scales its statistics. Here the scale u_ is
		 * the exposure of the frame, also of one that came under the lock.
		 */
		shift(l.out, l.out[0]);
		return;
	}
	double x = target / luma;
	const double tol = f32(kSa + 4);
	bool conv;
	/*
	 * Stock holds a loop at the top of its staircase when it is still too
	 * dark. The mid loop is wound back to what the sensor and the ISP can
	 * deliver (process()), which may be less: that is its top.
	 */
	const bool top = l.hist[0] >= tesMax_ || (type == 0 && atLimit_);
	if (std::abs(x - 1) < tol * l.tolMult ||
	    (top && luma < target) || (l.hist[0] <= tesMin_ && target < luma) ||
	    std::abs(l.minTes - l.maxTes) <= kEps) {
		conv = true;
		x = 1;
	} else {
		conv = false;
	}
	l.converged = conv;
	double speed = 1.0;
	if (!l.warm)
		l.warm = conv;
	if (!conv && u8(kSa + 0x2c))
		x = std::pow(x, speedControl(target, luma));
	/* RoiEventSpeedControl, once warm: the face ROI speed scale */
	if (l.warm && face_ && u8(kSa + 0x60))
		speed *= f32(kSa + 0x64);

	/*
	 * OscillationPrevent (on in the three front ae.gabc tables), once the
	 * luma history of es_N frames is full. Its oscillation measure is a
	 * product with an ambient light term that stays 0 when the stock ALS
	 * read fails ("read als channel data fails"), as here, so the measure
	 * is 0. The norm has no lower clamp: with the front tables (lo 0.05,
	 * hi 0.3, k -0.8) the factor is 1 + 0.8 * 0.2 = 1.16, so AE speeds up,
	 * and min(speed, 1 / kp) below caps that at 1 / 0.9.
	 * UNVERIFIED: read from the decompiled OscillationPrevent (0x129c10),
	 * not measured against stock output.
	 * The norm is computed in every frame, the factor counts only while the
	 * phone turns at less than 0.1 rad/s (this+0xa8, set at 0x127cc4 from
	 * in+0x214, see exposureLockDecision()).
	 * ponytail: EsHistoryUpdate's up/down/settled/std are not ported; add
	 * them when an ALS feeds AE.
	 */
	const unsigned int esN = std::max<unsigned int>(u8(kSa + 0x69), 2);
	if (u8(kSa + 0x68) && l.esFill > esN) {
		const double lo = f32(kSa + 0x78);
		l.oscNorm = std::min((0.0 - lo) / std::max(f32(kSa + 0x7c) - lo, 0.001), 1.0);
		if (aux_.gyro < 0.1)
			speed *= f32(kSa + 0x80) * l.oscNorm + 1;
	}

	const double prev = l.hist[0];
	if (std::abs(prev) < 1e-4)
		return;
	double e = x * l.hist[kPipe - 1] / prev;
	if ((x > 1 && e < 1) || (x < 1 && e > 1))
		e = 1;

	/* SteadyConvegence */
	const double steady = f32(kSa + 0x84);
	if (steady >= kEps && std::abs(std::max(x, 1 / x) - 1) < steady) {
		double p = 1 / steady;
		const double beta = f32(kSa + 0x8c);
		if (std::abs(p) < 0.1)
			p = 0.1;
		const double d = std::abs(x - 1);
		const double r0 = (1 - beta) * 0.5 / p, r1 = (1 + beta) * 0.5 / p;
		const double w = d <= r0 ? 1 : d > r1 ? 0 : (std::cos(p * 3.1416 / beta * (d - r0)) + 1) * 0.5;
		speed -= w * (1 - f32(kSa + 0x88));
	}
	speed = std::min(speed, 1 / kp);

	const double xr = std::pow(x, 1.0 / kPipe);
	if (((1 + tol) * xr < e && (1 + tol) < x) || (e < xr / (1 - tol) && x < (1 - tol)))
		e = std::pow(e, 1.0 / kPipe);
	double y = std::pow(e, speed * kp);
	for (unsigned int i = 0; i < kPipe; i++)
		y *= std::pow(l.hist[i], f32(kSa + 0x18 + 4 * i));
	double next = std::clamp(y, l.minTes, l.maxTes);
	if (conv)
		next = std::clamp(l.hist[0], l.minTes, l.maxTes);

	shift(l.hist, next);
	/* ToleranceUpdate */
	if (l.oscNorm <= f32(kSa + 0x70))
		l.tolMult = conv ? 1.0 : 0.5;
	else
		l.tolMult = l.oscNorm * f32(kSa + 0x74) + 1;
	shift(l.out, next);
	if (l.esFill <= esN)
		l.esFill++;
	l.convergedOut = conv && ready;
}

/* SensitivityDistribution::DistributeSensitivity: TES (ms x gain) -> gain, time ms */
std::array<double, 2> GoogleAe::distribute(double tes) const
{
	const size_t n = stairs_.size(), m = 2 * n - 1;
	auto gainAt = [&](size_t k) { return stairs_[k >> 1][0]; };
	auto timeAt = [&](size_t k) { return stairs_[(k + 1) >> 1][1]; };
	size_t idx = m - 1;
	for (size_t k = 0; k + 1 < m; k++) {
		if (tes <= gainAt(k + 1) * timeAt(k + 1)) {
			idx = k;
			break;
		}
	}
	const double base = gainAt(idx) * timeAt(idx);
	const double over = tesMax_ > 0 ? std::max(tes / tesMax_, 1.0) : 1.0;
	const double frac = base > 0 ? std::min(tes, tesMax_) / base : 1.0;
	const bool timeRamp = (idx + 1) & 1;
	return { over * (timeRamp ? gainAt(idx) : gainAt(idx) * frac),
		 timeRamp ? timeAt(idx) * frac : timeAt(idx) };
}

double GoogleAe::startTes() const
{
	return f32(kSa);
}

std::pair<double, double> GoogleAe::exposure(double tes) const
{
	const std::array<double, 2> e = distribute(tes);
	return { e[1] * 0.001, e[0] };
}

std::pair<double, double> GoogleAe::restingExposure(double tes) const
{
	auto [time, gain] = exposure(tes);
	flicker(&time, &gain);
	return { time, gain };
}

/*
 * GcamAeAdapter::FactorizeExposure: move between time and gain by the motion
 * in the scene. \a t is in ms here. It holds the last ratio while the lens
 * seeks focus or the application locks the exposure, and stays out with
 * compensation. The lock of the fine search does not hold it (0x13f1b0 reads
 * in+0x26c only).
 */
void GoogleAe::factorize(unsigned int user, double *t, double *g)
{
	if (!motion_.ready() || ev_ != 0)
		return;

	const double tes = *t * *g, minGain = stairs_[0][0];
	double &ratio = motionRatio_[user];
	const GcamMotion::Tuning &tuning = motion_.tuning();
	const double min = stairs_[0][1];
	const double max = *t > tuning.maxExposure
				   ? *t
				   : std::max(min, std::min({ limits_.frameDuration * 1000, stairs_.back()[1],
							      static_cast<double>(tuning.maxExposure) }));
	const bool held = aux_.afState <= 1 || aux_.halLock || !(tes > 0);
	if (!held) {
		const double time = std::clamp(motion_.exposure(tes, gcamLong_ > 0 ? gcamLong_ : tes, min, max,
								gcamLimits_.maxOverallGain),
					       min, max);
		const double gain = std::max(std::min(tes / time, stairs_.back()[0]), minGain);
		const double fade = clamp01((tes - tuning.fadeStart) / tuning.fadeWidth);
		ratio = *g / gain * fade + 1 - fade;
	}
	if (ratio == 1)
		return;
	/* A held ratio is of another light: the limits of time and gain come first */
	const double gain = held ? std::min(tes / std::clamp(*t * ratio, min, max), stairs_.back()[0])
				 : *g / ratio;
	/* Not stock: it does not take the gain below the least */
	*g = std::max(gain, minGain);
	*t = held ? std::min(tes / *g, max) : tes / *g;
}

/* FlickerCancellation::FactorizeExposureByFlicker, no spectral sensor (spec 3.3) */
void GoogleAe::flicker(double *t, double *g) const
{
	unsigned int mains = mainsHz_;
	if (!mains) {
		/* CheckTimezone: UTC-2 h .. UTC+8 h is 50 Hz mains */
		time_t now = time(nullptr);
		struct tm local;
		localtime_r(&now, &local);
		mains = local.tm_gmtoff > -7200 && local.tm_gmtoff < 28800 ? 50 : 60;
	}
	if ((mains != 50 && mains != 60) || *t < kEps || *g < 1.0)
		return;

	auto flickerI32 = [&](size_t o) {
		int32_t v;
		memcpy(&v, &flicker_[o], 4);
		return v;
	};
	auto flickerF32 = [&](size_t o) {
		float v;
		memcpy(&v, &flicker_[o], 4);
		return static_cast<double>(v);
	};

	/* ComputeExposureLimit; the sensor's maximum exposure stands for 1/fps - blanking */
	const double minExp = stairs_[0][1] * 0.001, minGain = stairs_[0][0];
	double maxGain = stairs_.back()[0];
	if (std::abs(ev_) >= 1e-4)
		maxGain *= std::exp2(f32(0x30));
	double fpsCap = limits_.maxExposure;
	if (!u8(0x720))
		fpsCap += flickerF32(0x20);
	const double maxExp = std::min(stairs_.back()[1] * 0.001, fpsCap);

	/*
	 * ComputeFlickerFrequency: the time zone or antibanding mode gives one
	 * frequency with full confidence. approx: the weight test is left out,
	 * every coefficient set passes it at that confidence.
	 */
	const int freq = 2 * mains;
	const bool detected = freq >= flickerI32(0) && freq <= flickerI32(4) && *t >= minExp;

	/* AdjustExposureInternal, first step (no second frequency) */
	const double tes = *t * *g;
	const double cap = std::min(maxExp, tes / minGain);
	if (cap < *t) {
		if (cap * maxGain < tes) {
			*t = cap;
			*g = maxGain;
			return;
		}
		const double g2 = tes / cap;
		if (minExp <= cap && minGain <= g2 && g2 <= maxGain) {
			*t = cap;
			*g = g2;
		}
	}
	if (detected && cap >= 1.0 / freq) {
		const double period = 1.0 / freq;
		double t1 = period * std::max(std::floor(*t / period + 0.5), 1.0);
		if (t1 > cap || *g / minGain < t1 / *t)
			t1 -= period;
		double g1 = tes / t1;
		if (g1 > maxGain) {
			g1 = maxGain;
			if (maxGain * t1 / tes < flickerF32(0x38))
				g1 = tes / t1;
		}
		if (minExp <= t1 && t1 <= cap && minGain <= g1 && g1 <= maxGain) {
			*t = t1;
			*g = g1;
		}
	}

	/* CheckExposureWithFPSLimit */
	const double lim = u8(0x721) ? limits_.maxExposure * (f32(0x724) / 100.0 + 1)
				     : limits_.frameDuration;
	if (lim < *t) {
		const double g2 = lim > kEps ? std::min(*t * *g / lim, maxGain) : maxGain;
		if (minExp <= lim && lim <= cap && minGain <= g2 && g2 <= maxGain) {
			*t = lim;
			*g = g2;
		}
	}
}

/* SensitivityDistribution::CalculateApex and MedianFilterBv */
void GoogleAe::apex(double luma, double t, double g)
{
	const double fn = f32(0x20);
	const double av = std::log2(fn * fn);
	const double tv = std::log2(1 / t);
	const double sv = std::log2(g * (100.0 / f32(0x24)) * 0.32);
	const double bv = av + tv - sv + std::log2(luma / f32(0x1c));
	if (!bvValid_) {
		/* approx: the AE state's initial BV history is not lifted */
		bvHist_.fill(bv);
		bvValid_ = true;
	}
	std::copy_backward(bvHist_.begin(), bvHist_.end() - 1, bvHist_.end());
	bvHist_[0] = bv;

	double filtered = 0;
	switch (u32(0x28)) {
	case 0:
		filtered = bvHist_[0];
		break;
	case 1:
	case 2: {
		std::array<double, 5> h = bvHist_;
		const size_t n = u32(0x28) == 1 ? 3 : 5;
		std::nth_element(h.begin(), h.begin() + n / 2, h.begin() + n);
		filtered = h[n / 2];
		break;
	}
	}
	bv_ = std::isfinite(filtered) ? filtered : 0;
	/* gabc's light index: 3 % steps below the brightest scene of the tuning */
	luxIndex_ = std::max((f32(0x708) - bv_) / std::log2(1.03) + 1, 0.0);
}

/*
 * The descriptor of a scene for the example regression (stock
 * HdrImageToWeightedAeSamples). approx: the stock builder is not lifted. The
 * green plane stands in for its samples: the log scene brightness is the mean
 * of ln(1.25 G / TET) over the cells (G on the 10-bit scale, TET in ms x gain,
 * measured on the stock library to within 0.02), and the four curves are
 * quantiles of the same log brightness around it, in 1/1024 units, at
 * positions fitted to the stock curves of smooth scenes.
 */
GcamScene GoogleAe::describe(const std::vector<double> &green, double frameTet,
			     double clipped) const
{
	GcamScene scene{};
	const size_t n = green.size();
	std::vector<double> logs(n);
	double sum = 0;
	for (size_t i = 0; i < n; i++) {
		logs[i] = std::log(1.25 * std::max(green[i] * 1023, 1.0) / frameTet);
		sum += logs[i];
	}
	const double mean = sum / n;
	std::sort(logs.begin(), logs.end());
	auto curve = [&](double p, double offset) {
		const double pos = p * (n - 1);
		const size_t i = std::min<size_t>(pos, n - 2);
		const double q = logs[i] + (pos - i) * (logs[i + 1] - logs[i]);
		return static_cast<int16_t>(std::clamp(std::round(1024 * (q - mean) + offset), -32768.0, 32767.0));
	};

	scene.f1 = mean;
	scene.f3 = clipped;
	unsigned int k = 0;
	for (double p : kQuantiles0)
		scene.c[k++] = curve(p, 0);
	for (double p : kQuantiles1)
		scene.c[k++] = curve(p, kCurveOffset);
	for (double p : kQuantiles2)
		scene.c[k++] = curve(p, 0);
	for (double p : kQuantiles3)
		scene.c[k++] = curve(p, kCurveOffset);
	return scene;
}

/*
 * Gcam AE core (spec 3.2): pseudo-image, clipped fraction, the example
 * regression for the short and long exposure, the inverse of the LDR model,
 * the shot limits and FinalizeAe.
 */
GcamAeResult GoogleAe::gcam(const AeStats &stats)
{
	GcamAeResult result;
	const unsigned int n = stats.cols * stats.rows;
	/* The camera app meters a photo on the raw frame, whose white is the full scale */
	const double white = photo_ && photoMeter_.available() ? stats.white : gcamWhite(stats);
	const double range = white - stats.black;
	const double frameTet = stats.exposureTime * 1000 * stats.gain;
	if (!n || !(range > 0) || !(frameTet > 0))
		return result;

	/* Pseudo-image green plane and clipped cells */
	std::vector<double> green(n);
	unsigned int clipped = 0, full = 0;
	for (unsigned int i = 0; i < n; i++) {
		const uint8_t *r = stats.regions + i * kRegionSize;
		std::array<double, 3> s{}, a{}, b{};
		static constexpr unsigned int kPlane[4] = { 0, 2, 1, 1 }; /* R B Gr Gb */
		for (unsigned int k = 0; k < 4; k++) {
			s[kPlane[k]] += read32(r + 4 * k) + read32(r + 24 + 4 * k);
			a[kPlane[k]] += read16(r + 16 + 2 * k);
			b[kPlane[k]] += read16(r + 40 + 2 * k);
		}
		if (a[0] < b[0] || a[1] < b[1] || a[2] < b[2])
			clipped++;
		/* A driver without the saturation split counts no pixel as saturated. */
		for (unsigned int k = 0; k < 3; k++) {
			if (s[k] >= white * std::max(1.0, a[k] + b[k])) {
				full++;
				break;
			}
		}
		const double g = std::round(s[1] / std::max(1.0, a[1] + b[1]));
		/* approx: the kernel grid keeps the black level */
		green[i] = std::max(g - stats.black, 0.0) / range;
	}
	result.clippedFraction = static_cast<double>(clipped) / n;

	/*
	 * approx: the LDR value of a TET is the mean of the 33-knot tone curve
	 * after a 1/2.2 gamma over the green plane; the white balance, CCM, the
	 * second curve, blur and resampling of the Halide pipeline are not
	 * decoded.
	 */
	/* The four coefficients of the cubic between each two knots */
	const ptrdiff_t last = tone_.size() - 1;
	std::vector<std::array<double, 4>> cubics(last);
	for (ptrdiff_t i = 0; i < last; i++) {
		auto k = [&](ptrdiff_t j) { return static_cast<double>(tone_[std::clamp<ptrdiff_t>(j, 0, last)]); };
		const double p0 = k(i - 1), p1 = k(i), p2 = k(i + 1), p3 = k(i + 2);
		cubics[i] = { p1, 0.5 * (p2 - p0), 0.5 * (2 * p0 - 5 * p1 + 4 * p2 - p3),
			      0.5 * (3 * p1 - p0 - 3 * p2 + p3) };
	}
	auto tone = [&](double x) {
		const double s = std::min(x, 1.0) * last;
		const int i = std::min<int>(s, last - 1);
		const double t = s - i;
		const std::array<double, 4> &c = cubics[i];
		return c[0] + t * (c[1] + t * (c[2] + t * c[3]));
	};
	/* The power of each cell once: a TET then only scales them */
	std::vector<double> gamma(n);
	for (unsigned int i = 0; i < n; i++)
		gamma[i] = std::pow(green[i], 1 / 2.2);
	auto ldr = [&](double tet) {
		const double scale = std::pow(tet / frameTet, 1 / 2.2);
		double sum = 0;
		for (double g : gamma)
			sum += 255 * tone(g * scale);
		return sum / n;
	};
	const GcamLimits limits = gcamLimits_.forUx(ux_);
	const double minTet = limits.deviceMinTet, maxTet = std::max(minTet, limits.deviceMaxTet());

	/* The target LDR values of the two purposes: kNN regression over the examples */
	const GcamScene scene = describe(green, frameTet, result.clippedFraction);
	result.sceneBrightness = scene.f1;
	render::ExposureGrid grid;
	const AeColour &colour = stats.colour;
	const bool split = renderAvailable_ && ux_ == 1 &&
			   render::splitExposure(grid, stats.regions, size_t(n) * kRegionSize,
						 stats.cols, stats.rows, stats.black, white,
						 static_cast<float>(stats.exposureTime * 1000) *
							 static_cast<float>(stats.gain),
						 colour.wb);
	PhotoMeter::Result metered;
	if (photo_ && split && photoMeter_.measure(grid, static_cast<float>(std::max(clipped, full)) / n, colour.wb, colour.ccm, seenFaces(stats), &metered)) {
		result.targetShort = metered.target[0];
		result.targetLong = metered.target[1];
		result.similarity = metered.similarity;
		result.idealShortTet = std::clamp(metered.tet[0], minTet, maxTet);
		result.idealLongTet = std::clamp(metered.tet[1], minTet, maxTet);
	} else {
		float best = 0;
		result.targetShort = knn_.regress(scene, 0, &best);
		result.targetLong = knn_.regress(scene, 1);
		result.similarity = best;
		result.idealShortTet = avgLdrValueToTet(result.targetShort, minTet, maxTet, ldr);
		result.idealLongTet = avgLdrValueToTet(result.targetLong, minTet, maxTet, ldr);
	}

	/*
	 * Shot limits, then FinalizeAe. The viewfinder TET is the mid TES.
	 * ProcessQcStats uses a decreasing brightness response on both
	 * rendered grids. The default photo weights apply without face
	 * or touch ROIs, only at the verified statistics dimensions.
	 */
	const double viewfinder = loops_[0].out[0];
	const ShotLimits shot = shotLimits(limits, ux_, stats.exposureTime * 1000, stats.gain,
					   viewfinder, kMaxUnderexposure);
	auto fraction = [&](double tet) {
		if (split) {
			render::ExposureFractions fractions;
			const float *roi = stats.cols == 64 && stats.rows == 48 &&
					   faces_.empty() && !defaultRoi_.empty() ? defaultRoi_.data() : nullptr;
			if (render::measureExposure(fractions, grid, tet, colour.wb, colour.ccm,
						     limits.highlightSaturation, limits.shadowSaturation,
						     renderTables_, roi)) {
				result.pureFraction = fractions.pure;
				if (roi) {
					result.renderedWeight = true;
					return static_cast<double>(fractions.weighted);
				}
			}
		}

		/* Legacy approximation for unavailable inputs or unmodelled ROIs. */
		unsigned int count = 0;
		for (double g : green)
			count += g * tet / frameTet >= 1.0;
		return static_cast<double>(count) / n;
	};
	const double ev = std::clamp<double>(ev_, -f32(0x30), f32(0x30));
	const FinalizeResult fin = finalizeAe(limits, shot, result.idealShortTet, result.idealLongTet,
					      ev, fraction);
	result.shortTet = fin.shortTet;
	result.longTet = fin.longTet;
	result.weightedFraction = fin.weightedFraction;
	result.clampedLong = fin.clampedLong;
	result.hdrRatio = fin.longTet / fin.shortTet;

	gcamTarget(result);
	return result;
}

/* SceneAnalysis::UpdateUnderExposureWithCaps */
void GoogleAe::underExposureWithCaps()
{
	/* Ten (BV, cap) knots at T+0x480 */
	const uint8_t *knots = &table_[0x480];
	auto bvAt = [&](unsigned int i) { float v; memcpy(&v, knots + 8 * i, 4); return static_cast<double>(v); };
	auto capAt = [&](unsigned int i) { float v; memcpy(&v, knots + 8 * i + 4, 4); return static_cast<double>(v); };

	unsigned int i = 1;
	while (i < 9 && bv_ > bvAt(i))
		i++;
	double t = 0;
	if (std::abs(bvAt(i - 1) - bvAt(i)) >= 1e-4)
		t = clamp01((bv_ - bvAt(i - 1)) / (bvAt(i) - bvAt(i - 1)));
	bvCap_ = capAt(i - 1) + t * (capAt(i) - capAt(i - 1));

	/*
	 * A shot may be darker as long as the AF has its lowest luma, T+0x4d4 or
	 * with a face T+0x4d8 (one row per camera, all alike). The AF luma counts
	 * at the last gcam TES and with the gain that follows it (gcam_gain, key
	 * 0x11 +0x40). Half the old cap plus half the new, 1 without AF luma.
	 */
	const double lowest = f32(face_ ? 0x4d8 : 0x4d4);
	const double luma = aux_.afLuma *
			    (aux_.afTes > 0 ? loops_[2].out[0] / aux_.afTes : 1.0);
	double up = 0.5;
	if (luma > 0 && std::abs(lowest) > kEps)
		up = std::max(std::min(luma / lowest * gcamGain_, bvCap_), 1.0) * 0.5;
	underCap_ = underCap_ * 0.5 + up;
}

/*
 * SceneAnalysis::CalculateGcamTarget, without the live HDR and the
 * stock debug properties: the Gcam short and long TES (the short one capped
 * by the viewfinder TES) are smoothed, the capped short TES and the cap go to
 * the gcam loop, and the target of that loop and the DRC gain follow.
 */
void GoogleAe::gcamTarget(const GcamAeResult &g)
{
	const double viewfinder = loops_[0].out[0];
	const double shortTes = std::min(g.shortTet, viewfinder), longTes = g.longTet;
	underExposureWithCaps();
	if (shortTes <= kEps) {
		gcamRatio_ = 1;
		return;
	}

	const double tol = f32(0x530);
	const double q = gcamShort_ / shortTes;
	const bool outside = !(gcamShort_ > 0 && 1 - tol <= q && q <= 1 + tol);
	double ratio = std::max(std::min(viewfinder / shortTes, underCap_), 1.0);
	if (!tesLock_) {
		if (!outside) {
			gcamShort_ = shortTes;
			gcamLong_ = longTes;
		} else if (gcamShort_ <= 0) {
			gcamShort_ = shortTes;
			gcamLong_ = longTes;
		} else {
			/* approx: the floor of the filter speed argument (tuning) is 1 */
			const double a = filterSpeed(std::max(std::min(viewfinder / shortTes, ratio), 1.0),
						     gcamGainPrev_);
			gcamShort_ = gcamShort_ * (1 - a) + shortTes * a;
			gcamLong_ = gcamLong_ * (1 - a) + longTes * a;
		}
	}
	double r = viewfinder / gcamShort_;
	cappedShort_ = r > underCap_ ? gcamShort_ * r / underCap_ : gcamShort_;
	ratio = std::max(std::min(r, underCap_), 1.0);

	/* The target of the gcam loop and the DRC gain */
	gcamTargetLuma_ = std::max(std::min(lowTarget_ / ratio, lowTarget_), 1.0);
	gcamRatio_ = midTarget_ / gcamTargetLuma_;
}

/*
 * SceneAnalysis::ExposureLockDecision (0x13865c): the exposure rests during the
 * fine search of the autofocus, which compares the contrast of frames. A luma
 * more than 5 % off that of the frame \a before, or a phone that turns at
 * 1 rad/s, ends that until the next search. The turn rate is in+0x214, the
 * length of the newest gyroscope sample, unfiltered (0x124dd4).
 *
 * Stock does not do this with the flash (this+0xdd), which is not supported here.
 */
void GoogleAe::exposureLockDecision(double before)
{
	const bool search = frame_ >= 3 && aux_.fineSearch;
	const double ratio = before / midLuma_;
	const bool steady = 0.95 <= ratio && ratio <= 1.05 && aux_.gyro < 1.0;
	unlocked_ = search && (unlocked_ || !steady);
	tesLock_ = aux_.halLock == 1 || (search && !unlocked_);
}

AeResult GoogleAe::process(const AeStats &stats)
{
	AeResult result;
	const double statsTes = stats.exposureTime * 1000 * stats.gain;
	if (!(statsTes > 0) || !(stats.white > stats.black) || !stats.cols || !stats.rows)
		return result;

	/*
	 * approx: the stock grid is taken at the Gcam exposure and rescaled to
	 * the mid one of N frames ago; here the sensor runs the mid exposure,
	 * so the scale is that TES over the frame's own.
	 */
	u_ = loops_[0].out[kPipe - 1] / statsTes;

	if (frame_ >= 6)
		spatial(stats);
	spatialRoi(stats);
	if (!bvValid_)
		apex(sensorLuma_, stats.exposureTime, stats.gain);
	if (frame_ > 6)
		histogram(stats);
	const double before = midLuma_;
	scene();
	exposureLockDecision(before);
	result.gcam = gcam(stats);
	/* GcamAeAdapter::PopulateRoiInformation: faces within the picture, and the metering area */
	const GcamMotion::Rect tap{ aux_.tap[0], aux_.tap[1], aux_.tap[2], aux_.tap[3] };
	motion_.setRegions(seenFaces(stats), &tap);
	motion_.update(stats.regions, stats.cols, stats.rows, stats.black, gcamWhite(stats),
		       statsTes, stats.timestamp);

	/* The four loops; types 1-3 follow the newest mid TES. */
	Loop &mid = loops_[0], &low = loops_[1], &gc = loops_[2], &high = loops_[3];
	mid.minTes = tesMin_;
	mid.maxTes = tesMax_;
	adjust(0, midTarget_, midLuma_, frame_ > 5);

	const double m = mid.out[0];
	low.maxTes = std::min(m, tesMax_);
	low.minTes = std::max(m / std::max(drcCap_, 1.0), tesMin_);
	adjust(1, lowTarget_, lowLuma_, mid.convergedOut);

	/*
	 * The gcam loop follows the capped short TES of the Gcam target
	 * (PhotoSensitivityAdjust type 2 with Gcam enabled): pinned to it
	 * inside the tolerance, free on the dark side, rising only from it on
	 * the bright side.
	 */
	const double gcamCap = std::max(underCap_, 1.0);
	const double capped = std::max(m / std::max(bvCap_, 1.0), cappedShort_);
	const double cappedLow = std::min(capped, low.out[0]);
	const double r = capped / gc.out[0];
	if ((r >= 0.97 && r <= 1.03) || gc.converged) {
		gc.maxTes = gc.minTes = cappedLow;
	} else if (gcamLuma_ < gcamTargetLuma_) {
		gc.maxTes = std::min(cappedLow, tesMax_);
		gc.minTes = std::max(low.out[0] / gcamCap, tesMin_);
	} else {
		gc.maxTes = std::min(low.out[0], tesMax_);
		gc.minTes = std::max(cappedLow, tesMin_);
	}
	adjust(2, gcamTargetLuma_, gcamLuma_, mid.convergedOut && low.convergedOut);
	gcamGainPrev_ = gcamGain_;
	gcamGain_ = std::max(low.out[0] / std::max(tesMin_, gc.out[0]), 1.0);

	high.maxTes = std::min(tesMax_, darkBoostCap_ * m);
	high.minTes = std::max(m, tesMin_);
	adjust(3, highTarget_, highLuma_, mid.convergedOut);

	/* SensitivityDistribution: the sensor follows the mid TES. */
	auto [gain, timeMs] = distribute(mid.out[0]);
	factorize(0, &timeMs, &gain);
	double t = timeMs * 0.001;
	flicker(&t, &gain);

	/* The same chain for the exposure of a shot */
	auto [captureGain, captureMs] = distribute(gc.out[0]);
	factorize(1, &captureMs, &captureGain);
	result.captureTime = captureMs * 0.001;
	result.captureGain = captureGain;
	flicker(&result.captureTime, &result.captureGain);

	/*
	 * The mid loop asks for a TES the sensor and the digital gain cannot
	 * deliver. Wind it back to what is delivered: the stats scale u_ is the
	 * mid TES over the frame's own, so a loop that stays above it reads
	 * light that is not there and reports the target as reached.
	 */
	const double maxGain = limits_.maxGain * limits_.maxDigitalGain;
	/* At the limit, not only above it: a loop held there asks for exactly it */
	atLimit_ = limits_.maxDigitalGain > 0 && gain >= maxGain * (1 - 1e-6);
	if (limits_.maxDigitalGain > 0 && gain > maxGain) {
		gain = maxGain;
		mid.hist[0] = mid.out[0] = std::max(t * 1000 * gain, tesMin_);
	}
	/* approx: the stats frame's exposure stands for the one distributed N frames ago */
	apex(sensorLuma_, stats.exposureTime, stats.gain);

	result.exposureTime = t;
	result.motion = motion_.speed();
	result.gain = gain;
	result.bv = bv_;
	result.luxIndex = luxIndex_;
	result.luma = midLuma_;
	result.target = midTarget_;
	result.averageLuma = weightedLuma_;
	result.roiLuma = face_ ? roiLuma_ : 0;
	result.roiWeight = roiWeight_;
	for (unsigned int i = 0; i < 4; i++)
		result.tes[i] = loops_[i].out[0];
	result.drcGain = std::max(tesMin_, mid.out[0]) / std::max(tesMin_, low.out[0]);
	result.converged = mid.convergedOut;
	result.gcam.drcGain = gcamRatio_;
	result.gcam.underExposureCap = underCap_;
	result.gcam.cappedShortTet = cappedShort_;
	frame_++;
	return result;
}

} /* namespace libcamera::ipa::camss::google */
