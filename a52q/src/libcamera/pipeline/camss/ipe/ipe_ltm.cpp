/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * IPE LTM13, manual-curve non-ADRC path. Port of linux-a52q tools/camss_ltm.py
 * (and _region_pair/_blend of tools/camss_ccm.py), 1440x1080 preview only.
 */

#include <algorithm>
#include <cmath>
#include <stdlib.h>

#include "ipe_modules.h"

namespace libcamera::camssipe {

namespace {

constexpr unsigned int kRegionWords = 179;

double f32(double v)
{
	return static_cast<float>(v);
}

/* ARM VCVTA.S32.F32: nearest, ties away from zero, saturating. */
int32_t roundI32(double v)
{
	if (!std::isfinite(v))
		throw std::runtime_error("LTM13: non-finite value");
	return static_cast<int32_t>(std::clamp(std::round(v), -2147483648.0, 2147483647.0));
}

struct Pair {
	size_t a, b;
	double ratio;
};

/* _region_pair() over the selection[key] intervals of rows[first + n * step]. */
Pair regionPair(const Tree &rows, size_t first, size_t step, size_t count,
		const char *key, double value)
{
	value = f32(value);
	if (!std::isfinite(value))
		throw std::runtime_error("LTM13: non-finite trigger");
	for (size_t i = 0; i < count; i++) {
		const double end = f32(rows[first + step * i]["selection"][key][1].num());
		if (value <= end || i == count - 1)
			return { i, i, 0.0 };
		const double start = f32(rows[first + step * (i + 1)]["selection"][key][0].num());
		if (value < start)
			return { i, i + 1, f32((value - end) / (start - end)) };
	}
	throw std::runtime_error("LTM13: empty tuning regions");
}

/* blend_region() */
std::vector<double> blend(const std::vector<double> &a, const std::vector<double> &b,
			  double ratio)
{
	if (a.size() != kRegionWords || b.size() != kRegionWords)
		throw std::runtime_error("LTM13: interpolation needs complete regions");
	if (!(ratio > 0 && ratio < 1)) {
		if (std::fabs(ratio) < 1e-9)
			return a;
		if (std::fabs(f32(ratio - 1)) < 1e-9)
			return b;
		throw std::runtime_error("LTM13: interpolation ratio rejected");
	}
	/* Integer and fractional parts are interpolated separately. */
	std::vector<double> out(a.size());
	for (size_t i = 0; i < a.size(); i++) {
		const double x = f32(a[i]), y = f32(b[i]);
		const double ix = std::trunc(x), iy = std::trunc(y);
		const double fx = f32(x - f32(ix)), fy = f32(y - f32(iy));
		const double scaled = fx * 1000000.0;
		const double fraction = f32(f32(scaled + (fy * 1000000.0 - scaled) * ratio) / 1000000.0);
		const double integer = f32(ix + f32(iy - ix) * ratio);
		out[i] = f32(fraction + integer);
	}
	return out;
}

/*
 * select_ltm13(): lux regions inside equally large DRC groups. Main and
 * ultra-wide have four groups of three, front two of three, macro and depth
 * five of two.
 */
std::vector<double> selectRegion(const Tree &regions, double lux, double drc)
{
	auto group = [&](size_t row, size_t end) {
		return regions[row]["selection"]["drc_gain"][end].num();
	};
	size_t rows = 1;
	while (rows < regions.size() && group(rows, 0) == group(0, 0) &&
	       group(rows, 1) == group(0, 1))
		rows++;
	if (!regions.size() || regions.size() % rows)
		throw std::runtime_error("LTM13: unequal DRC groups");
	for (size_t i = 0; i < regions.size(); i++)
		if (group(i, 0) != group(i - i % rows, 0) || group(i, 1) != group(i - i % rows, 1))
			throw std::runtime_error("LTM13: unequal DRC groups");

	const Pair g = regionPair(regions, 0, rows, regions.size() / rows, "drc_gain", drc);
	auto aec = [&](size_t at) {
		const size_t first = rows * at;
		const Pair p = regionPair(regions, first, 1, rows, "lux_index", lux);
		std::vector<double> a = regions[first + p.a]["values"].nums();
		if (p.a == p.b)
			return a;
		return blend(a, regions[first + p.b]["values"].nums(), p.ratio);
	};
	std::vector<double> a = aec(g.a);
	if (g.a == g.b)
		return a;
	return blend(a, aec(g.b), g.ratio);
}

/* _pack_lut(): base/delta packing of consecutive entries. */
std::vector<uint32_t> packLut(std::vector<int32_t> values, unsigned int bits,
			      bool isSigned = false, bool forceDeltaSign = true)
{
	const int32_t limit = (1 << (isSigned ? bits - 1 : bits)) - 1;
	const uint32_t mask = (1u << bits) - 1;
	const uint32_t sign = 1u << (bits - 1);

	for (int32_t &v : values)
		v = std::min(v, limit);
	std::vector<uint32_t> words;
	for (size_t i = 0; i + 1 < values.size(); i++) {
		const int32_t a = values[i];
		uint32_t base = static_cast<uint32_t>(a) | (isSigned && a < 0 ? sign : 0);
		uint32_t delta = static_cast<uint32_t>(values[i + 1]) - static_cast<uint32_t>(a);
		/* Python: (int32)delta >> 15 is nonzero */
		if (forceDeltaSign && (delta >> 15))
			delta |= sign;
		words.push_back((base & mask) | ((delta & mask) << bits));
	}
	return words;
}

/* The search of inverse_gamma(): earliest closest sample of the encoded curve. */
std::vector<uint32_t> inverseGamma(const std::vector<double> &knots)
{
	std::vector<int32_t> curve;
	for (double v : knots)
		curve.push_back(static_cast<int32_t>(std::clamp(v * 16, 0.0, 16380.0)));
	curve.push_back(16383);

	std::vector<int32_t> samples;
	for (uint32_t word : packLut(curve, 14)) {
		const int32_t base = (word & 16383) * 2;
		int32_t delta = (word >> 14) & 16383;
		if (delta & 8192)
			delta -= 16384;
		for (int32_t k = 0; k < 64; k++)
			samples.push_back(base + (((delta * k >> 4) + 1) >> 1));
	}

	std::vector<int32_t> inverse;
	for (int32_t i = 0; i < 65; i++) {
		const int32_t target = std::min(i * 512, 32760);
		auto it = std::min_element(samples.begin(), samples.end(), [&](int32_t a, int32_t b) {
			return std::abs(a - target) < std::abs(b - target);
		});
		inverse.push_back(static_cast<int32_t>(it - samples.begin()) * 4);
	}
	return packLut(inverse, 14);
}

int32_t reserveInt(const Tree &v)
{
	return static_cast<int32_t>(v.num());
}

/* unpacked_fields() + pack_register_cache() + iq_ltm_parameters() */
std::array<uint32_t, 23> iqParameters(const Tree &reserve, double lceMin)
{
	auto bit = [&](const char *name) -> uint32_t {
		return std::clamp(reserveInt(reserve[name]), 0, 1);
	};

	std::array<uint32_t, 23> iq{};
	iq[0] = 1; /* module_enable, anr_dc4_en == 1 */
	iq[1] = bit("igamma_en");
	iq[2] = bit("la_en");
	iq[3] = bit("mask_filter_en");
	iq[4] = 0; /* unpacked offset 12 is never written */

	const char *const c[4] = { "c1", "c2", "c3", "c4" };
	for (unsigned int i = 0; i < 4; i++)
		iq[5 + i] = std::clamp(roundI32(f32(f32(reserve[c[i]].num()) * 64.0)),
				       0, i == 3 ? 64 : 63);

	iq[9] = std::clamp(reserveInt(reserve["lce_thd"]), 0, 1023);
	if (!std::isfinite(lceMin))
		throw std::runtime_error("LTM13: non-finite value");
	iq[10] = static_cast<uint32_t>(std::clamp(std::trunc(f32(lceMin)), 0.0, 1023.0));

	const Tree &kernel = reserve["mask_filter_kernel"];
	const unsigned int widths[6] = { 3, 3, 3, 2, 2, 2 };
	const uint32_t weights[5] = { 1, 4, 4, 4, 8 };
	uint32_t divisor = 4;
	if (kernel.size() != 6)
		throw std::runtime_error("LTM13: wrong mask filter kernel");
	for (int i = 0; i < 6; i++) {
		const int32_t v = std::min(6 - i, std::max(i == 0 ? 1 : 0,
							   std::min(7, reserveInt(kernel[i]))));
		iq[11 + i] = v & ((1 << widths[i]) - 1);
		if (i < 5 && v)
			divisor += weights[i] << (v - 1);
	}
	uint32_t shift = 16, scale = (1u << shift) / divisor;
	while (scale >= 4095 && shift)
		scale = (1u << --shift) / divisor;
	iq[17] = shift;
	iq[18] = std::min(scale, 4094u);
	iq[19] = iq[20] = 0; /* offsets 34 and 36 are never written */
	iq[21] = 1; /* unpacked offset 2 */
	iq[22] = bit("img_process_en");
	return iq;
}

} /* namespace */

Ltm13::Result Ltm13::calculate(const Tree &entry, const std::vector<double> &gamma,
			       double lux, double drc, double previousLux)
{
	const Tree &reserve = entry["reserve"];
	std::vector<double> data = selectRegion(entry["regions"], lux, drc);

	/* manual_luts() */
	if (reserve["ltm_scale_manual_curve_enable"].num() != 1 ||
	    reserve["la_manual_curve_enable"].num() != 1)
		throw std::runtime_error("LTM13: automatic curves are not ported");
	if (data.size() != kRegionWords || !std::isfinite(lux) || !std::isfinite(previousLux))
		throw std::runtime_error("LTM13: invalid region or controls");
	for (double &v : data) {
		if (!std::isfinite(v))
			throw std::runtime_error("LTM13: invalid region or controls");
		v = f32(v);
	}
	/* The strength adjustments are all zero here, leaving data[168..170]. */

	size_t dark = 0, bright = 0;
	if (data[65] >= 0)
		dark = bright = 65;
	bool found = false;
	for (size_t i = 0; i < 65; i++) {
		const double v = data[65 + i];
		if (!found && v == 0) {
			dark = i;
			found = true;
		} else if (found && v != 0) {
			bright = i;
			break;
		}
	}

	double delta = std::fabs(f32(f32(lux) - f32(previousLux)));
	delta = std::max(data[166], std::min(delta, data[167]));
	double ratio = 1.0;
	if (data[166] != data[167])
		ratio = std::min(1.0, std::max(0.0, f32(f32(data[167] - delta) /
							 f32(data[167] - data[166]))));

	for (size_t i = 0; i < 65; i++) {
		double v = data[65 + i];
		if (i < dark)
			v = f32(v * data[168]);
		else if (i >= bright)
			v = f32(v * data[169]);
		data[65 + i] = f32(f32(v * data[165]) * ratio);
	}
	for (size_t i = 130; i < 164; i++)
		data[i] = f32(f32(data[i] * data[170]) * ratio);

	auto rounded = [&](size_t first, size_t count) {
		std::vector<int32_t> out;
		for (size_t i = first; i < first + count; i++)
			out.push_back(roundI32(data[i]));
		return out;
	};
	auto curve = [&](const char *name) {
		std::vector<int32_t> out = reserve[name].nums<int32_t>();
		if (out.size() != 65)
			throw std::runtime_error("LTM13: wrong reserve curve");
		return out;
	};

	Result res;
	const Tree &wt = reserve["wt"];
	if (wt.size() != 24)
		throw std::runtime_error("LTM13: wrong weight table");
	for (int i = 0; i < 12; i++) {
		const int at = (i - i % 2) * 2 + 1 - i % 2;
		res.tables[0].push_back(((reserveInt(wt[at + 2]) & 65535u) << 8) |
					(reserveInt(wt[at]) & 65535u));
	}
	res.tables[1] = res.tables[2] = packLut(rounded(0, 65), 12);

	/* inverse_gamma(), with its cache */
	if (gamma.size() != 65)
		throw std::runtime_error("LTM13: gamma requires 65 knots");
	for (double v : gamma)
		if (!(v >= 0 && v <= 1024))
			throw std::runtime_error("LTM13: gamma requires knots in 0..1024");
	std::vector<double> knots;
	for (size_t i = 0; i < 64; i++)
		knots.push_back(roundI32(f32(gamma[i])));

	res.tables[3] = packLut(curve("ltm_curve"), 12);
	std::vector<int32_t> scale = rounded(65, 65);
	for (int32_t &v : scale)
		v = static_cast<int16_t>(static_cast<uint32_t>(v) & 0xffff);
	res.tables[4] = packLut(scale, 12, true);
	res.tables[5] = packLut(curve("mask_rect_curve"), 12);
	/* The 16-entry packer does not force the delta sign. */
	for (unsigned int t = 0; t < 2; t++) {
		std::vector<int32_t> v = rounded(130 + 17 * t, 17);
		for (int32_t &x : v)
			x = std::clamp(x, -2048, 2047);
		res.tables[6 + t] = packLut(v, 12, true, false);
	}

	res.iq = iqParameters(reserve, data[164]);

	/* An empty cache is Python's all-zero one. */
	if (knots_.empty()) {
		knots_.assign(64, 0);
		inverse_.assign(64, 0);
	}
	if (knots != knots_) {
		inverse_ = inverseGamma(knots);
		knots_ = std::move(knots);
	}
	for (size_t i = 8; i < 13; i++)
		res.tables[i] = inverse_;
	return res;
}

} /* namespace libcamera::camssipe */
