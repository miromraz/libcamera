/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Pixel 4a ProcessQcStats long-exposure fraction. Inputs are the 48-byte
 * Bayer grid, colour transform, exposure guidance and private tuning.
 * The two split images share a scale derived from the row-wise RMS.
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC push_options
#pragma GCC optimize ("fp-contract=off")
#endif

namespace libcamera::ipa::camss::google::render {

// Pre-rendered split input is unsigned, interleaved RGB at the metering
// exposure. scale[] folds white balance into the new/old TET ratio.
// Keep FMA contraction off and round to nearest, ties to even.
struct ExposureParams {
	float white;
	float highlightSaturation;
	float shadowSaturation;
	float scale[3];
	float ccm[9];
};

inline void renderExposure(std::size_t count, const uint16_t *src, uint8_t *dst,
			   const ExposureParams &p, const int16_t (&punch)[4096],
			   const int16_t (&saturation)[4096])
{
	int matrix[9];
	for (int i = 0; i < 9; ++i)
		matrix[i] = int(std::clamp(std::nearbyint(p.ccm[i] * 4096.f), -32768.f, 32767.f));
	float scale[3];
	for (int c = 0; c < 3; ++c)
		scale[c] = (p.scale[c] * 4095.f) * (1.f / p.white);
	const float delta = p.shadowSaturation - p.highlightSaturation;
	for (std::size_t i = 0; i < count; ++i, src += 3, dst += 3) {
		int linear[3];
		for (int c = 0; c < 3; ++c)
			linear[c] = int(std::nearbyint(std::min(4095.f, src[c] * scale[c])));
		int rgb[3];
		for (int c = 0; c < 3; ++c) {
			int v = 2048;
			for (int j = 0; j < 3; ++j)
				v += matrix[c * 3 + j] * linear[j];
			rgb[c] = std::clamp(v >> 12, 0, 4095);
		}
		const auto ends = std::minmax({rgb[0], rgb[1], rgb[2]});
		const int level = (ends.first + ends.second * 3 + 2) >> 2;
		const float gain = std::max(1.f, (1.f / std::max(1, level)) * punch[level]);
		for (int &v : rgb)
			v = saturation[std::clamp(int(std::nearbyint(v * gain)), 0, 4095)];
		const auto toned = std::minmax({rgb[0], rgb[1], rgb[2]});
		const int sum = toned.first + toned.second;
		const float centre = sum * 0.5f;
		const float shadow = (4095 - (sum >> 1)) * (1.f / 4095);
		const float saturationGain = p.highlightSaturation + delta * (shadow * shadow);
		for (int c = 0; c < 3; ++c) {
			int v = int(std::nearbyint(centre + (rgb[c] - centre) * saturationGain));
			dst[c] = uint8_t(std::clamp((v + 8) >> 4, 0, 255));
		}
	}
}

// Both RGB8 images must already be rendered at the clamped long TET.
// The pure fraction omits ROI weighting, but still uses both split masks.
// Each plane is interleaved RGB, contiguous and in the same row-major order
// as the split and optional ROI grids. The response is private runtime data.
inline float longExposureFraction(std::size_t count, const uint8_t *first,
				  const uint8_t *second, const uint8_t *split,
				  const uint8_t (&response)[256], const float *roi = nullptr)
{
	float sum = 0, mass = 0;
	// Sequential accumulation over one complete image and then the other.
	for (int pass = 0; pass < 2; ++pass) {
		const uint8_t *p = pass ? second : first;
		for (std::size_t i = 0; i < count; ++i, p += 3) {
			float a = split[i] * (1.f / 255.f);
			float weight = pass ? 1.f - a : a;
			if (roi)
				weight *= roi[i];
			auto peak = std::max({p[0], p[1], p[2]});
			mass += weight;
			sum += weight * response[peak];
		}
	}
	return std::clamp(sum / (255.f * std::max(1.f, mass)), 0.f, 1.f);
}

// External, private stock data. Tables are packed little-endian on arm64.
struct ExposureTables {
	int16_t punch[4096];
	int16_t saturation[4096];
	uint8_t response[256];
};
static_assert(sizeof(ExposureTables) == 16640);

struct ExposureGrid {
	std::vector<uint8_t> mask;
	std::vector<uint16_t> first, second;
	float referenceTet = 0;
};

// 48-byte little-endian BG cells, R B Gr Gb sums and counts, then the
// saturated sums and counts in the same order. Restrict to the verified grids.
// Stock input is already black corrected. Nonzero black is a Linux adaptation.
inline bool splitExposure(ExposureGrid &grid, const uint8_t *regions, std::size_t size,
			  unsigned width, unsigned height, float black, float white,
			  float frameTet, const float (&wb)[3])
{
	const bool supported = (width == 64 && height == 48) || (width == 32 && height == 24) ||
			       (width == 16 && height == 12);
	if (!regions || !supported || size < 48u * width * height ||
	    !(black >= 0 && white > black && white <= 65535) ||
	    !(frameTet > 0 && std::isfinite(frameTet)))
		return false;
	for (float v : wb)
		if (!(v > 0 && std::isfinite(v)))
			return false;
	const unsigned cols = width / 2, rows = height / 2, count = rows * cols;
	grid.mask.resize(count);
	grid.first.resize(3 * count);
	grid.second.resize(3 * count);
	std::vector<float> light(3 * count), dark(3 * count);
	float total[3]{};
	for (unsigned y = 0; y < rows; ++y) {
		float row[3]{};
		for (unsigned x = 0; x < cols; ++x) {
			const unsigned i = y * cols + x;
			float values[4][3], sum[3]{};
			for (unsigned k = 0; k < 4; ++k) {
				const uint8_t *p = regions + 48 * ((2 * y + k / 2) * width + 2 * x + k % 2);
				uint64_t sums[3]{};
				unsigned counts[3]{};
				for (int group = 0; group < 2; ++group, p += 24) {
					for (int j = 0; j < 4; ++j) {
						uint32_t s;
						uint16_t n;
						std::memcpy(&s, p + j * 4, 4);
						std::memcpy(&n, p + 16 + j * 2, 2);
						const int c = j == 0 ? 0 : j == 1 ? 2 : 1;
						sums[c] += s;
						counts[c] += n;
					}
				}
				for (int c = 0; c < 3; ++c) {
					const float v = float(sums[c]) * (1.f / std::max(1u, counts[c]));
					values[k][c] = std::max(0.f, std::round(v) - black);
					sum[c] += values[k][c];
				}
			}
			float threshold = 0;
			for (float v : sum)
				threshold += std::round(v * .25f);
			unsigned bright = 0;
			float upper[3]{};
			for (const auto &cell : values) {
				if (cell[0] + cell[1] + cell[2] > threshold) {
					++bright;
					for (int c = 0; c < 3; ++c)
						upper[c] += cell[c];
				}
			}
			const bool split = bright && bright < 4;
			const uint8_t alpha = split ? (bright * 255 + 2) / 4 : 128;
			grid.mask[i] = alpha;
			for (int c = 0; c < 3; ++c) {
				const float a = split ? upper[c] * (1.f / bright) : sum[c] * .25f;
				const float b = split ? (sum[c] - upper[c]) * (1.f / (4 - bright)) : a;
				light[3 * i + c] = a;
				dark[3 * i + c] = b;
				const float mean = (a * alpha + b * (255 - alpha)) * (1.f / 255);
				row[c] += mean * mean;
			}
		}
		for (int c = 0; c < 3; ++c)
			total[c] += row[c];
	}
	float maxRms = 0;
	for (int c = 0; c < 3; ++c)
		maxRms = std::max(maxRms, std::sqrt(total[c] / count) * wb[c]);
	const float divisor = ((maxRms > 0 ? maxRms : 1.f) / frameTet) * 16;
	const float norm = (32767.f / divisor) / frameTet;
	grid.referenceTet = (white - black) / divisor;
	if (!(grid.referenceTet > 0) || !std::isfinite(grid.referenceTet) || !std::isfinite(norm))
		return false;
	for (unsigned i = 0; i < 3 * count; ++i) {
		grid.first[i] = uint16_t(std::min(32767.f, light[i] * norm + .5f));
		grid.second[i] = uint16_t(std::min(32767.f, dark[i] * norm + .5f));
	}
	return true;
}

// Render both subsets at the same clamped long TET, before FinalizeAe
// redistributes any excess HDR ratio. ROI is a separate, optional float
// plane matching the mask. No ROI means only pure is meaningful.
struct ExposureFractions {
	float pure;
	float weighted;
};

inline bool measureExposure(ExposureFractions &result, const ExposureGrid &grid,
			    float clampedLong, const float (&wb)[3], const float (&ccm)[9],
			    float highlightSaturation, float shadowSaturation,
			    const ExposureTables &tables, const float *roi = nullptr,
			    std::vector<uint8_t> *rendered = nullptr)
{
	const std::size_t n = grid.mask.size();
	if (!n || n > 768 || grid.first.size() != n * 3 || grid.second.size() != n * 3 ||
	    !(clampedLong > 0) || !(grid.referenceTet > 0) ||
	    !(highlightSaturation >= 0 && highlightSaturation <= 16) ||
	    !(shadowSaturation >= 0 && shadowSaturation <= 16))
		return false;
	ExposureParams p{};
	p.white = 32767;
	p.highlightSaturation = highlightSaturation;
	p.shadowSaturation = shadowSaturation;
	for (int c = 0; c < 3; ++c) {
		p.scale[c] = wb[c] * (clampedLong / grid.referenceTet);
		if (!(p.scale[c] > 0 && p.scale[c] <= 1e12f))
			return false;
	}
	for (int j = 0; j < 9; ++j) {
		if (!std::isfinite(ccm[j]))
			return false;
		p.ccm[j] = ccm[j];
	}
	std::vector<uint8_t> scratch;
	auto &images = rendered ? *rendered : scratch;
	images.resize(6 * n);
	uint8_t *a = images.data();
	uint8_t *b = a + 3 * n;
	renderExposure(n, grid.first.data(), a, p, tables.punch, tables.saturation);
	renderExposure(n, grid.second.data(), b, p, tables.punch, tables.saturation);
	result.pure = longExposureFraction(n, a, b, grid.mask.data(), tables.response);
	result.weighted = roi ? longExposureFraction(n, a, b, grid.mask.data(), tables.response, roi)
			    : result.pure;
	return true;
}

} /* namespace libcamera::ipa::camss::google::render */

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC pop_options
#endif
