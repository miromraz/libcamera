/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "ipe_colour.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <stdexcept>
#include <string.h>
#include <string>

#include "ipe_math.h"

namespace libcamera::camssipe {

namespace {

/* ARM VCVTA.S32.F32: nearest, ties away from zero, saturating. */
int32_t roundI32(double v)
{
	require(std::isfinite(v), "IPE: non-finite value");
	v = v >= 0 ? std::floor(v + 0.5) : std::ceil(v - 0.5);
	return std::clamp(v, -2147483648.0, 2147483647.0);
}

/* VCVT(P).U32: toward zero or ceil, saturating, NaN -> 0. */
uint32_t u32(double v, bool ceil = false)
{
	if (std::isnan(v) || v <= 0)
		return 0;
	if (v >= 4294967296.0)
		return 0xffffffff;
	return std::min(ceil ? std::ceil(v) : std::trunc(v), 4294967295.0);
}

/* The non-flash rows of an entry with one DRC/HDR branch. */
std::vector<const Tree *> rows(const Tree &entry, bool led = true)
{
	std::vector<const Tree *> out;
	for (const Tree &r : entry["regions"]) {
		if (led && r["selection"]["led_index"].num() != 0)
			continue;
		if (!out.empty()) {
			const Tree &first = (*out[0])["selection"], &row = r["selection"];
			require(first["drc_gain"].nums() == row["drc_gain"].nums(),
				"IPE: several DRC branches");
			const Tree &x = first["hdr_triggers"], &y = row["hdr_triggers"];
			require(x.size() == y.size(), "IPE: several HDR branches");
			for (size_t i = 0; i < x.size(); i++)
				require(x[i].nums() == y[i].nums(), "IPE: several HDR branches");
		}
		out.push_back(&r);
	}
	require(!out.empty(), "IPE: no tuning regions");
	return out;
}

Pair aecPair(const std::vector<const Tree *> &r, bool byLux, double lux, double gain)
{
	const char *axis = byLux ? "lux_index" : "aec_gain";
	return regionPair(r.size(), [&](size_t i) -> const Tree & { return (*r[i])["selection"][axis]; },
			  byLux ? lux : gain);
}

bool byLux(const Tree &entry)
{
	const std::string &control = entry["aec_exp_control"].str();
	require(control == "lux_index" || control == "real_gain", "IPE: unknown AEC trigger");
	return control == "lux_index";
}

Pair cctPair(const Tree &tables, double cct)
{
	return regionPair(tables.size(), [&](size_t i) -> const Tree & { return tables[i]["cct"]; }, cct);
}

int32_t sext(uint32_t v, unsigned int bits)
{
	return static_cast<int32_t>(v << (32 - bits)) >> (32 - bits);
}

} /* namespace */

/* The CCM control: 9 coefficients (RGB row major) and 3 offsets. */
std::vector<uint32_t> cc13(const Tree &entry, double cct, double lux, double gain)
{
	const auto r = rows(entry);
	const Pair aec = aecPair(r, byLux(entry), lux, gain);
	auto colour = [&](size_t row, const char *key) {
		const Tree &t = (*r[row])["tables"];
		const Pair c = cctPair(t, cct);
		return blend(t[c.a][key].nums(), t[c.b][key].nums(), c.ratio);
	};
	const Values rgb = blend(colour(aec.a, "rgb_row_major"), colour(aec.b, "rgb_row_major"),
				 aec.ratio);
	const Values off = blend(colour(aec.a, "offsets_rgb"), colour(aec.b, "offsets_rgb"),
				 aec.ratio);
	const int q = entry["reserve_q_factor"].num();
	require(rgb.size() == 9 && off.size() == 3 && q >= 0 && q <= 3, "IPE: CC13 tuning");

	std::vector<uint32_t> out;
	for (double v : rgb)
		out.push_back(sext(roundI32(f32(static_cast<double>(f32(v)) * (1 << (7 + q)))), 12));
	for (double v : off)
		out.push_back(sext(roundI32(f32(v)), 11));
	/* The CCM control has no q_factor. */
	require(q == 0, "IPE: CC13 q_factor");
	return out;
}

std::vector<uint16_t> gamma15(const Tree &entry, double cct, double lux, double gain)
{
	const auto r = rows(entry);
	const Pair aec = aecPair(r, byLux(entry), lux, gain);
	auto channel = [](const Tree &table, const char *ch) {
		const Tree &list = table["channels"];
		if (list.size() == 1)
			return list[0]["table_257"].nums();
		require(list.size() == 3, "IPE: gamma channels");
		for (const Tree &c : list)
			if (c["channel"].str() == ch)
				return c["table_257"].nums();
		throw std::runtime_error("IPE: gamma channels");
	};

	std::vector<uint16_t> out;
	for (const char *ch : { "g", "b", "r" }) {
		auto colour = [&](size_t row) {
			const Tree &t = (*r[row])["tables"];
			const Pair c = cctPair(t, cct);
			return blend(channel(t[c.a], ch), channel(t[c.b], ch), c.ratio);
		};
		const Values curve = blend(colour(aec.a), colour(aec.b), aec.ratio);
		require(curve.size() == 257, "IPE: gamma knots");
		std::array<int32_t, 257> knot;
		for (size_t i = 0; i < 257; i++) {
			require(std::isfinite(curve[i]) && curve[i] >= 0 && curve[i] <= 1024,
				"IPE: gamma knot range");
			knot[i] = std::min(i == 256 ? 1024 : 1023, roundI32(f32(curve[i])));
		}
		for (size_t i = 0; i < 256; i++)
			out.push_back(knot[i]);
		/* The end knot as the last base and clamped delta give it. */
		out.push_back(knot[255] + std::clamp(knot[256] - knot[255], -512, 511));
	}
	return out;
}

std::vector<uint32_t> cs20(const Tree &entry, double lux, double gain)
{
	const auto r = rows(entry, false);
	const Pair aec = aecPair(r, byLux(entry), lux, gain);
	auto table = [&](const char *key) {
		for (const Tree *row : r)
			for (double v : (*row)["tables"][key].nums())
				require(std::isfinite(v) &&
					(v == 0 || (std::abs(v) >= std::ldexp(1.0, -126) &&
						    std::abs(v) < std::ldexp(1.0, 31))),
					"IPE: CS20 table range");
		Values v = blend((*r[aec.a])["tables"][key].nums(),
				 (*r[aec.b])["tables"][key].nums(), aec.ratio);
		require(v.size() == 16, "IPE: CS20 table size");
		return v;
	};
	const Values yKnee = table("y_knee"), yWeight = table("y_weight"),
		     lo = table("c_thr_lo"), hi = table("c_thr_hi");
	const int lumaQ = entry["luma_q"].num(), chromaQ = entry["chroma_q"].num();
	require(lumaQ >= 0 && chromaQ >= 0, "IPE: CS20 q");
	const int ql = std::min(lumaQ, 3), qc = std::min(chromaQ, 3);

	std::array<uint32_t, 16> knees{}, inverse{}, weight{}, thr{}, slope{};
	std::array<float, 16> knee;
	for (size_t i = 0; i < 16; i++)
		knee[i] = i ? f32(yKnee[i]) : 0.0f;
	const float lumaScale = 4096 << ql;
	for (size_t j = 0; j < 15; j++) {
		knees[j] = std::min(u32(f32(knee[j] * 4)), 1023u);
		const float inv = knee[j + 1] == knee[j] ? 0.0f
							 : f32(1.0 / f32(knee[j + 1] - knee[j]));
		inverse[j] = std::min(u32(f32(inv * lumaScale), true), 4095u);
	}
	knees[15] = 1023;
	const double chromaScale = 1 << (12 + qc);
	for (size_t i = 0; i < 16; i++) {
		weight[i] = std::min(u32(f32(f32(yWeight[i]) * 1024)) & 0xffff, 2048u);
		thr[i] = std::min(u32(f32(f32(lo[i]) * 4)), 511u);
		const int32_t diff = u32(f32(f32(hi[i]) * 4)) - thr[i];
		slope[i] = std::min(u32(diff == 0 ? HUGE_VAL : 1.0 / diff * chromaScale), 4095u);
	}

	std::vector<uint32_t> out;
	auto pairs = [&](const std::array<uint32_t, 16> &v, uint32_t mask) {
		for (size_t i = 0; i < 16; i += 2)
			out.push_back((v[i] & mask) | (v[i + 1] & mask) << 16);
	};
	pairs(knees, 0x3ff);
	out[0] &= ~0x3feu; /* the first knee field is one bit wide */
	pairs(weight, 0x7ff);
	pairs(thr, 0x1ff);
	pairs(slope, 0xfff);
	pairs(inverse, 0xfff);
	out.back() &= 0xfff; /* stock never writes the last inverse field */
	out.push_back(ql);
	out.push_back(qc);
	return out;
}

std::vector<uint32_t> tdl10(const Tree &entry, double cct, double lux, double gain)
{
	const auto r = rows(entry);
	const std::vector<double> raw = entry["root_slots_raw"].nums();
	require(raw.size() == 40 && (raw[11] == 0 || raw[11] == 1), "IPE: TDL10 tuning");
	const Pair aec = aecPair(r, raw[11] == 0, lux, gain);
	auto colour = [&](size_t row, const char *key) {
		const Tree &t = (*r[row])["tables"];
		const Pair c = cctPair(t, cct);
		return blend(t[c.a][key].nums(), t[c.b][key].nums(), c.ratio);
	};
	auto payload = [&](const char *key) {
		return blend(colour(aec.a, key), colour(aec.b, key), aec.ratio);
	};

	/* The reserve arrays occupy fixed slots of the 40 serialized u64. */
	std::array<uint64_t, 40> root;
	for (size_t i = 0; i < 40; i++)
		root[i] = static_cast<int64_t>(entry["root_slots_raw"][i].num());
	auto rootFloat = [&](size_t at) {
		float v;
		memcpy(&v, reinterpret_cast<const uint8_t *>(root.data()) + at, 4);
		return v;
	};
	const int hs = std::min<uint64_t>(root[38], 5), ss = std::min<uint64_t>(root[39], 3);
	auto q11 = [](double v, int max) {
		return std::clamp(roundI32(f32(v * 2048)), 0, max);
	};
	std::vector<int> hgrid, sgrid;
	for (size_t i = 0; i < 25; i++)
		hgrid.push_back(q11(f32(static_cast<double>(rootFloat(120 + 4 * i)) / 60), 12288));
	for (size_t i = 0; i < 16; i++)
		sgrid.push_back(q11(rootFloat(224 + 4 * i), 2048));

	std::array<std::array<uint32_t, 112>, 8> banks{};
	for (unsigned int t = 0; t < 2; t++) {
		const Values values = payload(t ? "table1_384" : "table0_384");
		require(values.size() == 384, "IPE: TDL10 table size");
		const int shift = t ? ss : hs;
		std::vector<int> q;
		for (double v : values) {
			float x = t ? f32(v) : f32(static_cast<double>(f32(v)) / 60);
			x = f32(f32(x * 2048.0f) / (1 << shift));
			q.push_back(std::clamp(roundI32(x), -511, 511));
		}
		for (size_t i = 0; i < 16; i++)
			q.push_back(q[i]); /* cyclic hue endpoint */
		for (size_t h = 0; h < 25; h++)
			for (size_t s = 0; s < 16; s++)
				banks[4 * t + 2 * (h % 2) + s % 2][8 * (h / 2) + s / 2] = q[16 * h + s];
	}

	const Values scalars = payload("scalars5");
	require(scalars.size() == 5, "IPE: TDL10 scalars");
	std::vector<uint32_t> out = { static_cast<uint32_t>(hs), static_cast<uint32_t>(ss) };
	std::array<int, 4> boundary;
	for (size_t i = 0; i < 4; i++) {
		boundary[i] = q11(scalars[i], 2047);
		out.push_back(boundary[i]);
	}
	for (size_t i = 0; i < 4; i += 2)
		out.push_back(boundary[i + 1] > boundary[i]
				      ? std::min(2047.0f, std::ceil(f32(2048.0 / (boundary[i + 1] - boundary[i]))))
				      : 1);
	out.push_back(std::clamp(roundI32(f32(scalars[4] * 16)), 0, 16));
	for (size_t at : { 288, 296 })
		out.push_back(std::clamp(roundI32(f32(static_cast<double>(rootFloat(at)) * 512)), 0, 255));

	for (const auto &bank : banks)
		out.insert(out.end(), bank.begin(), bank.end());
	auto inverse = [&](const std::vector<int> &grid, int scale, int max) {
		for (size_t i = 0; i + 1 < grid.size(); i++) {
			require(grid[i + 1] > grid[i], "IPE: TDL10 reserve grid");
			const float v = f32(static_cast<double>(scale) / (grid[i + 1] - grid[i]));
			out.push_back(std::min(static_cast<float>(max), std::ceil(v)));
		}
	};
	inverse(hgrid, 16384, 16383);
	inverse(sgrid, 2048, 2047);
	out.insert(out.end(), hgrid.begin(), hgrid.end());
	out.insert(out.end(), sgrid.begin(), sgrid.end());
	return out;
}

} /* namespace libcamera::camssipe */
