/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * The decision of the stock white balance, see google_ghawb.h. The offsets are
 * those of the tuning block, the names those of libg3a_ghawb.so.
 */

#include "google_ghawb.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <iterator>

#include "google_awb.h"

namespace libcamera::ipa::camss::google {

namespace {

/* GHAWBBasicTuning */
constexpr size_t kLamps = 0xb0;
constexpr size_t kGreyRegion = 0x120, kGreyStride = 0xb4;
constexpr size_t kIlluminant = 0x780, kIlluminantStride = 0x84;
constexpr size_t kLuminance = 0xf44;
constexpr size_t kTemporal = 0xfec;
constexpr size_t kRatios = 0x1018;
constexpr size_t kThreshold = 0x102c, kLampThreshold = 0x1048;
constexpr size_t kGreyTrust = 0x1064;
constexpr size_t kPreference = 0x1124, kPreferenceStride = 0x29c;
/* GHAWBOutdoorTuning */
constexpr size_t kOutdoor = 0x268c;
constexpr size_t kOutdoorRegion = kOutdoor + 0x4, kOutdoorStride = 0x94;
constexpr size_t kBlueRegion = kOutdoor + 0x388, kBlueStride = 0x44;
constexpr size_t kBluePoints = kOutdoor + 0x4a4;
constexpr size_t kGreenRegion = kOutdoor + 0x4c8, kGreenStride = 0x80;
constexpr size_t kPreferencePoints = kOutdoor + 0x654;
constexpr size_t kBlueTrust = kOutdoor + 0x678;
constexpr size_t kGreenTrust = kOutdoor + 0x738;
constexpr size_t kPreferenceTrust = kOutdoor + 0x7f8;
constexpr size_t kRegionTrust = kOutdoor + 0x8b8;
constexpr size_t kOutdoorTrust = kOutdoor + 0x978;
constexpr size_t kSpecial = kOutdoor + 0xa38, kSpecialStride = 0x5c;
/* GHAWBCCMTuning */
constexpr size_t kCcm = 0x3188, kCcmRow = 0x124, kCcmEntry = 0x38;
/* GHAWBFeatureTuning */
constexpr size_t kGcam = 0x4d00 + 0x15ac;

} /* namespace */

int Ghawb::num(size_t o) const
{
	return static_cast<int>(static_cast<uint32_t>(block_[o]) | block_[o + 1] << 8 |
				block_[o + 2] << 16 | static_cast<uint32_t>(block_[o + 3]) << 24);
}

float Ghawb::real(size_t o) const
{
	return std::bit_cast<float>(num(o));
}

bool Ghawb::init(const std::vector<uint8_t> &block)
{
	block_ = block;
	if ([&] {
		if (block_.size() != kSize)
			return false;
		auto within = [&](size_t o, int least, int most) {
			return num(o) >= least && num(o) <= most;
		};
		/* A list of rows with a falling key, or one that nothing reads */
		auto falling = [&](size_t count, int most, size_t rows, size_t stride) {
			if (!within(count, 1, most))
				return false;
			for (int i = 1; i < num(count); i++)
				if (num(rows + i * stride) >= num(rows + (i - 1) * stride))
					return false;
			return true;
		};
		auto region = [&](size_t o, int ranges, int rows, size_t stride) {
			return !num(o) || (within(o + 4, 1, ranges) && falling(o + 8, rows, o + 12, stride));
		};
		auto shares = [&](size_t o, int part) {
			if (!falling(o, 5, o + 4, 8) || num(o + 0x2c) != part || num(o + 0x30) != 1 ||
			    num(o + 0x34) != 0 || !falling(o + 0x3c, 4, o + 0x40, 0x20))
				return false;
			for (int i = 0; i < num(o + 0x3c); i++)
				if (!within(o + 0x44 + i * 0x20, 1, 3))
					return false;
			return true;
		};

		if (!falling(kLamps, 9, kLamps + 4, 12) || num(kLamps) < 4 ||
		    !region(kGreyRegion, 11, 9, kGreyStride) ||
		    !region(kOutdoorRegion, 9, 6, kOutdoorStride) ||
		    !region(kBlueRegion, 4, 4, kBlueStride) ||
		    !region(kGreenRegion, 7, 3, kGreenStride) ||
		    (num(kIlluminant) &&
		     (!falling(kIlluminant + 4, 32, kIlluminant + 12, 4) ||
		      !falling(kIlluminant + 8, 14, kIlluminant + 0x8c, kIlluminantStride))) ||
		    (num(kLuminance) && !falling(kLuminance + 8, 10, kLuminance + 0x10, 4)) ||
		    !falling(kBluePoints, 2, kBluePoints + 4, 16) ||
		    !falling(kPreferencePoints, 2, kPreferencePoints + 4, 16) ||
		    !shares(kGreyTrust, 2) || !shares(kBlueTrust, 5) || !shares(kGreenTrust, 6) ||
		    !shares(kRegionTrust, 7) ||
		    !falling(kPreferenceTrust, 5, kPreferenceTrust + 4, 8) ||
		    !falling(kOutdoorTrust, 5, kOutdoorTrust + 4, 8) ||
		    !within(kThreshold, 1, 2) || !within(kLampThreshold, 1, 2) ||
		    !within(kPreference + 4, 1, (kOutdoor - kPreference - 8) / kPreferenceStride) ||
		    (num(kGcam) && !falling(kGcam + 12, 5, kGcam + 16, 8)))
			return false;
		if (num(kSpecial)) {
			if (!within(kSpecial + 4, 1, 2))
				return false;
			for (int i = 0; i < num(kSpecial + 4); i++) {
				const size_t o = kSpecial + 8 + i * kSpecialStride;
				if (!falling(o + 8, 4, o + 12, 20))
					return false;
			}
		}
		if (!within(kCcm, 1, 4))
			return false;
		for (int i = 0; i < num(kCcm); i++)
			if (!within(kCcm + 4 + i * kCcmRow + 8, 1, 5))
				return false;
		/* What the temporal filters average, and by how much they follow */
		for (unsigned int i : { 0, 1, 3, 4, 6, 7 })
			if (!within(kTemporal + 4 * i, 1, 120))
				return false;
		const std::array<float, 5> r = ratios();
		return std::all_of(r.begin(), r.end(), [](float x) { return x > 0 && x <= 1; });
	}())
		return true;
	block_.clear();
	return false;
}

/* FindIndex over falling keys: the ends beyond them, else the rows on both sides */
template<typename T, typename F>
Ghawb::Blend Ghawb::find(size_t rows, T x, F key)
{
	size_t i = 0;
	while (i < rows && x < key(i))
		i++;
	if (i == rows)
		return { rows - 1, rows - 1, 1 };
	if (!i || x == key(i))
		return { i, i, 1 };
	const float a = key(i - 1), b = key(i);
	return { i - 1, i, 1.0f - (static_cast<float>(x) - a) / (b - a) };
}

Ghawb::Blend Ghawb::byKey(size_t o, size_t stride, size_t rows, int key) const
{
	return find(rows, key, [&](size_t i) { return num(o + i * stride); });
}

Ghawb::Blend Ghawb::overlap(size_t o, size_t stride, size_t rows, int x) const
{
	/* Stock walks from the last, the lowest, to the first */
	size_t i = rows - 1;
	if (x < num(o + i * stride + 4))
		return { i, i, 1 };
	while (i && (x < num(o + i * stride + 4) || x > num(o + i * stride)))
		i--;
	if (!i || x < num(o + (i - 1) * stride + 4) || x > num(o + (i - 1) * stride))
		return { i, i, 1 };
	const float hi = num(o + i * stride), lo = num(o + (i - 1) * stride + 4);
	if (hi == lo)
		return { i, i, 1 };
	/* 1 where the next range begins, 0 where this one ends */
	return { i, i - 1, (static_cast<float>(x) - hi) / (lo - hi) };
}

Ghawb::Windows Ghawb::windows(bool lamp) const
{
	auto n = [&](unsigned int i) { return static_cast<size_t>(num(kTemporal + 4 * (i + lamp))); };
	return { n(6), static_cast<int>(n(9)), n(0), n(3) };
}

std::array<float, 5> Ghawb::ratios() const
{
	std::array<float, 5> r;
	for (size_t i = 0; i < r.size(); i++)
		r[i] = real(kRatios + 4 * i);
	return r;
}

float Ghawb::threshold(int key, bool lamp) const
{
	const size_t o = lamp ? kLampThreshold : kThreshold;
	const Blend b = overlap(o + 4, 12, num(o), key);
	return b.of(real(o + 12 + 12 * b.a), real(o + 12 + 12 * b.b));
}

std::vector<uint8_t> Ghawb::preference() const
{
	const auto start = block_.begin() + kPreference;
	return { start, start + 8 + num(kPreference + 4) * kPreferenceStride };
}

float Ghawb::ffccTrust(int key, bool lamp) const
{
	/* By rising trust: none above the first key, all of it below the last */
	if (!num(kGcam) || lamp)
		return 0;
	const Blend b = byKey(kGcam + 16, 8, num(kGcam + 12), key);
	return b.of(real(kGcam + 20 + 8 * b.a), real(kGcam + 20 + 8 * b.b));
}

/* The ranges at a brightness; none where the tuning has the region off */
std::vector<Ghawb::Range> Ghawb::region(size_t o, size_t stride, int key, bool ends) const
{
	const size_t ranges = num(o + 4), rows = num(o + 8);
	if (!num(o) || (ends && key < num(o + 12 + (rows - 1) * stride)))
		return {};
	const Blend b = byKey(o + 12, stride, rows, key);
	std::vector<Range> out(ranges);
	for (size_t i = 0; i < ranges; i++) {
		auto at = [&](size_t k) {
			auto v = [&](size_t row) { return num(o + 12 + row * stride + 4 + 16 * i + 4 * k); };
			return static_cast<int>(b.of(v(b.a), v(b.b)));
		};
		out[i] = { at(0), at(1), at(2), at(3) };
	}
	return out;
}

/* GreyRegion::IsInside and those of the other regions */
bool Ghawb::inside(const std::vector<Range> &region, int cct, int tint)
{
	if (region.empty() || cct > region.front().hi || cct < region.back().lo)
		return false;
	for (size_t i = 0; i < region.size(); i++) {
		const Range &r = region[i];
		if (cct > r.hi || cct < r.lo)
			continue;
		int lo = r.tintLo, hi = r.tintHi;
		if (i + 1 < region.size() && cct <= region[i + 1].hi && cct >= region[i + 1].lo) {
			const Range &n = region[i + 1];
			if (r.lo == n.hi) {
				lo = (lo + n.tintLo) / 2;
				hi = (hi + n.tintHi) / 2;
			} else {
				const float t = 1.0f - static_cast<float>(cct - n.hi) / (r.lo - n.hi);
				lo = static_cast<int>(t * (lo - n.tintLo) + n.tintLo);
				hi = static_cast<int>(t * (hi - n.tintHi) + n.tintHi);
			}
		}
		return lo != hi && tint >= lo && tint <= hi;
	}
	return false;
}

/* CalculateTrustLevelBV */
float Ghawb::brightnessTrust(size_t o, int key, bool ends) const
{
	const size_t rows = num(o);
	if (ends && key < num(o + 4 + (rows - 1) * 8))
		return 0;
	const Blend b = byKey(o + 4, 8, rows, key);
	return b.of(real(o + 8 + 8 * b.a), real(o + 8 + 8 * b.b));
}

/* and CalculateTrustLevelBVStats: by the share of the cells that count, too */
float Ghawb::trust(size_t o, int key, bool ends, unsigned int count, size_t cells) const
{
	const float bright = brightnessTrust(o, key, ends);
	const float share = static_cast<float>(count) / cells;
	auto row = [&](size_t i) {
		const size_t r = o + 0x40 + i * 0x20;
		/* Shares rise */
		const Blend b = find(num(r + 4), -share, [&](size_t k) { return -real(r + 8 + 8 * k); });
		return b.of(real(r + 12 + 8 * b.a), real(r + 12 + 8 * b.b));
	};
	const Blend b = byKey(o + 0x40, 0x20, num(o + 0x3c), key);
	return bright * b.of(row(b.a), row(b.b));
}

/* A white point the tuning gives by brightness: rows of key, CCT, R/G, B/G */
Ghawb::Decision Ghawb::point(size_t o, int key) const
{
	const Blend b = byKey(o + 4, 16, num(o), key);
	return { b.of(real(o + 12 + 16 * b.a), real(o + 12 + 16 * b.b)),
		 b.of(real(o + 16 + 16 * b.a), real(o + 16 + 16 * b.b)) };
}

std::optional<std::array<float, 2>> Ghawb::decide(int key, const std::vector<Cell> &cells,
						  const CctLut &lut, const Decision &ffcc) const
{
	const std::vector<Range> grey = region(kGreyRegion, kGreyStride, key, false),
				 outdoor = region(kOutdoorRegion, kOutdoorStride, key, true),
				 blue = region(kBlueRegion, kBlueStride, key, true),
				 green = region(kGreenRegion, kGreenStride, key, true);

	/* IlluminantStatsAnalyzer: a weight by CCT */
	std::vector<float> illuminant;
	const Blend row = byKey(kIlluminant + 0x8c, kIlluminantStride, num(kIlluminant + 8), key);
	for (int i = 0; num(kIlluminant) && i < num(kIlluminant + 4); i++) {
		auto at = [&](size_t r) { return num(kIlluminant + 0x90 + r * kIlluminantStride + 4 * i); };
		illuminant.push_back(row.of(at(row.a), at(row.b)));
	}
	/* LuminanceStatsAnalyzer: brighter cells count more */
	float slope = 0;
	int limit = 0;
	if (num(kLuminance)) {
		auto half = [&](size_t o) { return static_cast<int16_t>(block_[o] | block_[o + 1] << 8); };
		const Blend b = byKey(kLuminance + 0x10, 4, num(kLuminance + 8), key);
		slope = static_cast<uint16_t>(half(kLuminance + 12)) / 256.0f;
		limit = static_cast<int>(b.of(half(kLuminance + 0x38 + 2 * b.a), half(kLuminance + 0x38 + 2 * b.b)));
	}
	/* SpecialColorStatsAnalyzer: colours that look like a light, but are none */
	std::vector<std::pair<Range, float>> special;
	for (int i = 0; num(kSpecial) && i < num(kSpecial + 4); i++) {
		const size_t o = kSpecial + 8 + i * kSpecialStride, rows = num(o + 8);
		if (key > num(o + 12) || key < num(o + 12 + (rows - 1) * 20))
			continue;
		const Blend b = byKey(o + 12, 20, rows, key);
		auto at = [&](size_t k) {
			auto v = [&](size_t r) { return num(o + 16 + r * 20 + 4 * k); };
			return static_cast<int>(b.of(v(b.a), v(b.b)));
		};
		special.push_back({ { at(0), at(1), at(2), at(3) }, real(o + 4) });
	}

	/* The cells of a frame by what they look like (FrameSummary) */
	unsigned int greyCells = 0;
	Summary sBlue, sGreen, sOutdoor, sGrey;
	for (const Cell &c : cells) {
		if (!(c.r > 0 && c.g > 0 && c.b > 0))
			continue;
		const std::array<float, 2> ratio{ c.r / c.g, c.b / c.g };
		const auto [cct, tint] = lut.lookup(ratio[0], ratio[1]);
		if (inside(grey, cct, tint)) {
			float w = 1;
			if (!illuminant.empty()) {
				const Blend b = byKey(kIlluminant + 12, 4, illuminant.size(), cct);
				w = b.of(illuminant[b.a], illuminant[b.b]);
			}
			float least = 1;
			for (const auto &[r, weight] : special)
				if (r.hi != r.lo && static_cast<int>(cct) <= r.hi && static_cast<int>(cct) >= r.lo &&
				    tint >= r.tintLo && tint <= r.tintHi)
					least = std::min(least, weight);
			const float luma = (0.3f * c.r + 0.6f * c.g + 0.1f * c.b) / 64;
			greyCells++;
			sGrey.add(ratio, w * least * (slope > 0 && luma > limit ? slope * (luma - limit) : 1));
			if (inside(outdoor, cct, tint))
				sOutdoor.add(ratio, w);
		} else {
			if (inside(blue, cct, tint))
				sBlue.add(ratio, 1);
			if (inside(green, cct, tint))
				sGreen.add(ratio, 1);
		}
	}

	/* A trust-weighted mean; decisions that are none have no trust */
	auto mean = [](std::initializer_list<Decision> list) {
		Decision m;
		for (const Decision &d : list) {
			if (!(d.trust > 0 && d.rg > 0 && d.bg > 0))
				continue;
			m.rg += d.trust * d.rg;
			m.bg += d.trust * d.bg;
			m.trust += d.trust;
		}
		if (m.trust > 0) {
			m.rg /= m.trust;
			m.bg /= m.trust;
		}
		return m;
	};
	auto weighted = [](const Summary &s, float trust) {
		return s.weight > 0 ? Decision{ static_cast<float>(s.sum[0] / s.weight),
						static_cast<float>(s.sum[1] / s.weight), trust }
				    : Decision{};
	};

	/* OutdoorBlueFrameAnalyzer: much sky, so it is day */
	Decision sky = point(kBluePoints, key);
	sky.trust = trust(kBlueTrust, key, true, sBlue.count, cells.size());

	/* OutdoorGreenFrameAnalyzer: the light that makes leaves look like these */
	Decision leaves;
	if (num(kGreenRegion) && sGreen.count) {
		const Blend b = byKey(kGreenRegion + 12, kGreenStride, num(kGreenRegion + 8), key);
		auto adjust = [&](size_t k) {
			auto v = [&](size_t r) { return real(kGreenRegion + 12 + r * kGreenStride + 0x74 + 4 * k); };
			return b.of(v(b.a), v(b.b));
		};
		struct Lamp {
			int cct;
			float rg, bg;
		};
		auto lamp = [&](size_t i) {
			const size_t o = kLamps + 4 + 12 * i;
			return Lamp{ num(o), real(o + 4), real(o + 8) };
		};
		const auto [cct, tint] = lut.lookup(sGreen.plain[0] / sGreen.count,
						    sGreen.plain[1] / sGreen.count);
		const int x = std::clamp(static_cast<int>(adjust(0) * cct), lamp(3).cct, lamp(0).cct);
		const Lamp hi = x > lamp(1).cct ? lamp(0) : lamp(1), lo = x > lamp(1).cct ? lamp(1) : lamp(3);
		const float t = static_cast<float>(x - lo.cct) / (hi.cct - lo.cct);
		leaves = { (lo.rg + t * (hi.rg - lo.rg)) * adjust(1), (lo.bg + t * (hi.bg - lo.bg)) * adjust(2),
			   trust(kGreenTrust, key, true, sGreen.count, cells.size()) };
	}

	/* OutdoorPreferenceFrameAnalyzer: outdoors as such */
	Decision day = point(kPreferencePoints, key);
	day.trust = brightnessTrust(kPreferenceTrust, key, true);

	/* The face analyser of stock, which takes skin for one too, is not here */
	Decision out = mean({ sky, leaves, day,
			      weighted(sOutdoor, trust(kRegionTrust, key, true, sOutdoor.count, cells.size())) });
	if (out.trust > 0)
		out.trust = brightnessTrust(kOutdoorTrust, key, true);
	const Decision indoor = weighted(sGrey, trust(kGreyTrust, key, false, greyCells, cells.size()));
	if (!(out.trust > 0) && !(indoor.trust > 0))
		return std::nullopt;
	const Decision d = mean({ ffcc, out, indoor });
	return std::array<float, 2>{ d.rg, d.bg };
}

std::array<float, 9> Ghawb::ccm(int key, int cct) const
{
	const Blend bright = overlap(kCcm + 4, kCcmRow, num(kCcm), key);
	auto row = [&](size_t i) {
		const size_t r = kCcm + 4 + i * kCcmRow + 12;
		const Blend b = overlap(r, kCcmEntry, num(r - 4), cct);
		std::array<float, 9> m;
		for (size_t k = 0; k < m.size(); k++)
			m[k] = b.of(real(r + b.a * kCcmEntry + 8 + 4 * k), real(r + b.b * kCcmEntry + 8 + 4 * k));
		return m;
	};
	std::array<float, 9> a = row(bright.a);
	const std::array<float, 9> b = row(bright.b);
	for (size_t k = 0; k < a.size(); k++)
		a[k] = bright.of(a[k], b[k]);
	return a;
}

} /* namespace libcamera::ipa::camss::google */
