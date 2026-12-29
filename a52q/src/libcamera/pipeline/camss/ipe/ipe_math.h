/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Region selection and interpolation of stock's tuning, shared by the IPE
 * colour modules and the IFE ones (camss_ccm.py). Build with
 * -ffp-contract=off.
 */

#pragma once

#include <cmath>
#include <stddef.h>
#include <stdexcept>
#include <vector>

#include "ipe_tree.h"

namespace libcamera::camssipe {

inline void require(bool ok, const char *what)
{
	if (!ok)
		throw std::runtime_error(what);
}

inline float f32(double v)
{
	return static_cast<float>(v);
}

struct Pair {
	size_t a, b;
	float ratio;
};

/* camss_ccm._region_pair() over the [begin, end] trigger interval of rows. */
template<typename Interval>
Pair regionPair(size_t n, Interval interval, double trigger)
{
	const float value = f32(trigger);
	require(std::isfinite(value), "IPE: non-finite trigger");
	for (size_t i = 0; i < n; i++) {
		const float end = f32(interval(i)[1].num());
		if (value <= end || i == n - 1)
			return { i, i, 0.0f };
		const float start = f32(interval(i + 1)[0].num());
		if (value < start)
			return { i, i + 1,
				 f32((static_cast<double>(value) - end) /
				     (static_cast<double>(start) - end)) };
	}
	throw std::runtime_error("IPE: empty tuning regions");
}

using Values = std::vector<double>;

/* camss_ccm._blend(): integer and fraction parts separately. */
inline Values blend(const Values &a, const Values &b, float ratio)
{
	if (ratio == 0)
		return a;
	if (ratio == 1)
		return b;
	require(a.size() == b.size(), "IPE: blend sizes differ");
	Values out(a.size());
	for (size_t i = 0; i < a.size(); i++) {
		const float x = f32(a[i]), y = f32(b[i]);
		const double ix = std::trunc(x), iy = std::trunc(y);
		const float fx = f32(x - f32(ix)), fy = f32(y - f32(iy));
		const double scaled = fx * 1000000.0;
		const float fraction = f32(f32(scaled + (fy * 1000000.0 - scaled) * ratio) / 1000000.0);
		const float integer = f32(ix + static_cast<double>(f32(iy - ix)) * ratio);
		out[i] = f32(fraction + integer);
	}
	return out;
}

/* Row pair of \a rows, whose member \a key is the trigger interval. */
inline Pair pairOf(const Tree &rows, const char *key, double trigger)
{
	return regionPair(rows.size(), [&](size_t i) -> const Tree & { return rows[i][key]; },
			  trigger);
}

/* The values "v" of \a rows interpolated for one trigger */
inline Values blendRows(const Tree &rows, const char *key, double trigger)
{
	const Pair p = pairOf(rows, key, trigger);
	return blend(rows[p.a]["v"].nums(), rows[p.b]["v"].nums(), p.ratio);
}

} /* namespace libcamera::camssipe */
