/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * IPE ANR10: port of tools/camss_anr.py select_anr10() + generate()
 * (8 bit, no margin, no faces, chromatix elliptic centre). Function names follow the Python ones. Arithmetic is modulo 2^32
 * wherever the Python masks its result.
 */

#include "ipe_modules.h"

#include <algorithm>
#include <cmath>

namespace libcamera::camssipe {

namespace {

using U = uint32_t;
using I = int64_t;

constexpr unsigned int kPasses = 4;
constexpr unsigned int kRgnFloats = 539;
constexpr unsigned int kRegWords = 327;

/* RGN_SCHEMA value indices with nearest ('n') interpolation. */
constexpr unsigned int kNearest[] = { 0, 2, 4, 8, 10, 47, 57, 71, 72, 75, 85, 92, 95 };

/* RESERVE_SCHEMA field names, in word order. */
const char *const kReserveFields[] = {
	"top/enable_luma_noise_reduction_pass",
	"top/enable_chroma_noise_reduction_pass",
	"power_control/enable_chroma_filter_extension",
	"power_control/enable_luma_smoothing_treatment_and_peak_treatment",
	"power_control/enable_chroma_smoothing_treatment_and_peak_treatment",
	"power_control/enable_luma_chroma_filter_all_thresholds_per_uv",
	"power_control/enable_luma_chroma_filter_uv_thresholds_per_yuv",
	"power_control/enable_luma_filter_uv_thresholds",
	"luma_filter_config/filter_decision_mode",
	"luma_filter_config/filter_enable_external_derivatives",
	"luma_filter_config/dcind_decision_mode",
	"luma_filter_config/dcind_enable_external_derivatives",
	"luma_filter_config/enable_use_second_derivative_for_luma_3x3",
	"chroma_filter_config/filter_decision_mode",
	"chroma_filter_config/dcind_decision_mode",
	"luma_filter_kernel/kernel_definition_mode",
	"luma_filter_kernel/manual_edge_kernel_complement_mode",
	"luma_filter_kernel/manual_flat_kernel_complement_mode",
	"luma_peak_management/enable_luma_peak_management",
	"chroma_peak_management/enable_chroma_peak_management",
	"inter_length_output_indication/luma_neighbours_impact_enable",
	"inter_length_output_indication/chroma_neighbours_impact_enable",
	"grey_treatment/enable_grey_treatment_thr_modification",
	"grey_treatment/enable_grey_treatment_isotropic_filter_blend",
	"chroma_filter_extension/enable_chroma_filter_extension_median",
	"chroma_filter_extension/enable_chroma_filter_extension_bilateral",
	"luma_smoothing_treatment/enable_luma_edge_smoothing",
	"luma_smoothing_treatment/enable_luma_transition_smoothing",
	"chroma_smoothing_treatment/enable_chroma_edge_smoothing",
	"chroma_smoothing_treatment/enable_chroma_transition_smoothing",
	"lnr/enable_lnr", "lnr/use_luts_from_full_pass_configuration",
	"cnr/enable_cnr", "cnr/input_select", "cnr/number_of_colors",
	"cnr/detect_chromaticity_calc_mode", "cnr/detect_color0_saturation_mode",
	"cnr/detect_color0_external_enable", "cnr/face_detection_dependency",
	"cnr/face_detection_boundary", "cnr/face_detection_transition",
	"luma_filter_detection_thresholds/control_per_uv_limit",
	"chroma_filter_detection_thresholds/control_per_uv_limit",
	"dcblend1/enable_dcblend1_chroma", "dcblend2/enable_dcblend2_luma",
	"dcblend2/enable_dcblend2_chroma", "dithering/dithering_y_en",
	"dithering/dithering_c_en",
};

/* NC_MAP: ANR_Chromatix word -> source. */
const char kNcMap[] =
	"o0 o1 s0 s1 s2 s3 s4 s5 s6 s7 a0 s8 p1 s9 a2 s10 p3 s11 a4 s12 a5 a6 s13 p7 "
	"a8 s14 p9 a10 p11 s15 m12 p13 p14 p15 p16 p17 p18 p19 p20 p21 p22 p23 p24 "
	"s16 p25 p26 p27 p28 p29 p30 p31 p32 p33 p34 p35 p36 p37 p38 s17 p39 s18 a40 "
	"a41 a42 a43 a44 a45 a46 a47 p48 a49 s19 a50 a51 a52 a53 a54 a55 a56 a57 p58 "
	"a59 a60 a61 p62 s20 p63 p64 p65 a66 p67 s21 p68 p69 a70 s22 s23 a71 a72 a73 "
	"a74 a75 a76 a77 a78 a79 a80 a81 a82 a83 a84 a85 s24 a86 a87 a88 a89 a90 a91 "
	"a92 a93 a94 a95 a96 a97 s25 p98 p99 p100 p101 p102 p103 s26 a104 a105 a106 "
	"s27 p107 a108 a109 a110 a111 a112 p113 a114 a115 p116 p117 s28 a118 a119 "
	"a120 s29 a121 a122 a123 a124 a125 p126 a127 p128 p129 s30 a130 a131 a132 "
	"a133 a134 a135 a136 a137 a138 a139 a140 a141 a142 a143 a144 a145 a146 a147 "
	"a148 a149 a150 a151 a152 a153 a154 a155 a156 a157 a158 a159 a160 a161 a162 "
	"a163 a164 a165 a166 a167 a168 a169 a170 a171 a172 a173 a174 a175 a176 a177 "
	"a178 a179 a180 a181 a182 a183 a184 a185 a186 a187 a188 a189 a190 a191 a192 "
	"a193 a194 a195 a196 a197 a198 a199 a200 a201 a202 a203 a204 a205 a206 a207 "
	"a208 a209 a210 a211 a212 a213 a214 a215 a216 a217 a218 a219 a220 s31 a221 "
	"a222 a223 s32 s33 s34 a224 a225 a226 a227 a228 a229 a230 a231 a232 a233 s35 "
	"s36 s37 s38 s39 a234 a235 a236 a237 a238 a239 a240 a241 a242 a243 a244 a245 "
	"a246 a247 a248 a249 a250 a251 a252 a253 s40 a254 a255 a256 a257 s41 a258 "
	"a259 a260 a261 a262 a263 a264 a265 a266 a267 a268 a269 a270 a271 a272 a273 "
	"a274 a275 a276 a277 a278 a279 a280 a281 a282 a283 a284 a285 a286 a287 a288 "
	"a289 a290 a291 a292 a293 a294 a295 a296 a297 a298 a299 a300 a301 a302 a303 "
	"a304 a305 a306 a307 a308 a309 a310 a311 a312 a313 a314 a315 a316 a317 a318 "
	"s42 s43 s44 s45 s46 s47 s48 a319 a320 a321 a322 a323 a324 a325 a326 a327 "
	"a328 a329 a330 a331 a332 a333 a334 a335 a336 a337 s49 a338 a339 a340 a341 "
	"a342 a343 a344 a345 a346 a347 a348 a349 a350 a351 a352 a353 a354 a355 a356 "
	"a357 a358 a359 a360 a361 a362 a363 a364 a365 a366 a367 a368 a369 a370 a371 "
	"a372 a373 a374 a375 a376 a377 a378 a379 a380 a381 a382 a383 a384 a385 a386 "
	"a387 a388 a389 a390 a391 a392 a393 a394 a395 a396 a397 a398 a399 a400 a401 "
	"a402 a403 a404 a405 a406 a407 a408 a409 a410 a411 a412 a413 a414 a415 a416 "
	"a417 a418 a419 a420 a421 a422 a423 a424 a425 a426 a427 a428 a429 a430 a431 "
	"a432 a433 a434 a435 a436 s50 a437 a438 a439 a440 a441 a442 a443 a444 a445 "
	"a446 a447 a448 a449 a450 a451 a452 a453 a454 a455 a456 a457 a458 a459 a460 "
	"a461 a462 a463 a464 a465 a466 a467 a468 a469 a470 a471 a472 a473 a474 a475 "
	"a476 a477 a478 a479 a480 a481 a482 a483 a484 a485 a486 a487 a488 a489 a490 "
	"a491 a492 a493 a494 a495 a496 a497 a498 a499 a500 a501 a502 a503 a504 a505 "
	"a506 a507 a508 a509 a510 a511 a512 a513 a514 a515 a516 a517 a518 a519 a520 "
	"a521 a522 a523 a524 a525 a526 a527 s51 s52 s53 a528 a529 a530 a531 a532 a533 "
	"a534 a535 a536 a537 a538 s54 s55";

constexpr unsigned int kNcWords = 597;
using Nc = std::array<I, kNcWords>; /* signed, as map_chromatix() yields */
using C = std::array<U, kNcWords>; /* the same, _u() */
using Passes = std::array<std::vector<double>, 4>;
using Regs = std::array<U, kRegWords>;

int32_t S(U v)
{
	return static_cast<int32_t>(v);
}

U sat8(U v)
{
	return std::min<U>(v, 255);
}

U rep(U b)
{
	return b | b << 8 | b << 16 | b << 24;
}

U udiv(U a, U b)
{
	return b ? a / b : 0;
}

U sdiv(U a, U b)
{
	return b ? static_cast<U>(static_cast<I>(S(a)) / S(b)) : 0;
}

U bfi(U word, U value, unsigned int lsb, unsigned int width)
{
	U mask = static_cast<U>(((uint64_t{ 1 } << width) - 1) << lsb);
	return (word & ~mask) | ((value << lsb) & mask);
}

/* bfi consecutive values into consecutive words; returns the next word. */
unsigned int putRows(Regs &w, unsigned int word, const U *values, unsigned int n,
		     std::initializer_list<unsigned int> lsbs, unsigned int width)
{
	for (unsigned int i = 0; i < n; i++) {
		U &out = w[word + i / lsbs.size()];
		out = bfi(out, values[i], lsbs.begin()[i % lsbs.size()], width);
	}
	return word + (n + lsbs.size() - 1) / lsbs.size();
}

/* Selection */

bool same(const Tree &a, const Tree &b)
{
	if (a.size() != b.size())
		return false;
	if (!a.size())
		return a.num() == b.num();
	for (size_t i = 0; i < a.size(); i++) {
		if (!same(a[i], b[i]))
			return false;
	}
	return true;
}

float blend1(float x, float y, double ratio)
{
	if (!std::isfinite(x) || !std::isfinite(y))
		throw std::runtime_error("ANR10: non-finite region value");
	double ix = std::trunc(x), iy = std::trunc(y);
	float fx = static_cast<float>(x - static_cast<double>(static_cast<float>(ix)));
	float fy = static_cast<float>(y - static_cast<double>(static_cast<float>(iy)));
	double scaled = fx * 1000000.0;
	float mixed = static_cast<float>(scaled + (fy * 1000000.0 - scaled) * ratio);
	float fraction = static_cast<float>(mixed / 1000000.0);
	float integer = static_cast<float>(ix + static_cast<double>(static_cast<float>(iy - ix)) * ratio);
	return static_cast<float>(static_cast<double>(fraction) + integer);
}

/* _region_pair() over the rows named by \a at. */
struct Pick {
	size_t a = 0, b = 0;
	float ratio = 0;
};

Pick pick(const Tree &rows, const std::vector<size_t> &at, const char *key, float value)
{
	if (!std::isfinite(value))
		throw std::runtime_error("ANR10: non-finite trigger");
	for (size_t i = 0;; i++) {
		float end = static_cast<float>(rows[at[i]]["selection"][key][1].num());
		if (value <= end || i == at.size() - 1)
			return { at[i], at[i], 0 };
		float start = static_cast<float>(rows[at[i + 1]]["selection"][key][0].num());
		if (value < start)
			return { at[i], at[i + 1],
				 static_cast<float>((static_cast<double>(value) - end) /
						    (static_cast<double>(start) - end)) };
	}
}

/* blend_passes() */
Passes blendPasses(Passes x, const Passes &y, float ratio)
{
	if (!(ratio > 0 && ratio < 1))
		return ratio <= 0.5 ? x : y;
	bool nearest = static_cast<float>(ratio + 0.5) >= 1.0f;
	for (size_t p = 0; p < x.size(); p++)
		for (unsigned int i = 0; i < kRgnFloats; i++) {
			if (std::binary_search(std::begin(kNearest), std::end(kNearest), i))
				x[p][i] = static_cast<float>(nearest ? y[p][i] : x[p][i]);
			else
				x[p][i] = blend1(x[p][i], y[p][i], ratio);
		}
	return x;
}

Passes select(const Tree &entry, double gain, double lux, double drc)
{
	const Tree &rows = entry["regions"];
	if (!rows.size())
		throw std::runtime_error("ANR10: no regions");
	for (const Tree &r : rows) {
		const Tree &sel = r["selection"], &first = rows[0]["selection"];
		bool one = sel.size() == first.size();
		for (const char *k : { "lens_position", "lens_zoom", "post_scale_ratio",
				       "pre_scale_ratio", "hdr_triggers" })
			one = one && same(sel[k], first[k]);
		/* One CCT row per AEC region: its CCT range does not matter. */
		for (const Tree &other : rows)
			one = one && (&other == &r ||
				      !same(sel["drc_gain"], other["selection"]["drc_gain"]) ||
				      !same(sel["lux_index"], other["selection"]["lux_index"]) ||
				      !same(sel["aec_gain"], other["selection"]["aec_gain"]));
		if (!one)
			throw std::runtime_error("ANR10 selection supports one non-DRC/AEC branch only");
	}

	const std::string &control = entry["aec_exp_control"].str();
	if (control != "real_gain" && control != "lux_index")
		throw std::runtime_error("ANR10: unknown aec_exp_control");
	const bool byGain = control == "real_gain";
	const char *key = byGain ? "aec_gain" : "lux_index";
	const float value = static_cast<float>(byGain ? gain : lux);

	auto passes = [&](size_t row) {
		Passes out;
		for (size_t p = 0; p < out.size(); p++) {
			out[p] = rows[row]["passes"][p]["values"].nums();
			if (out[p].size() != kRgnFloats)
				throw std::runtime_error("ANR10: wrong region value count");
		}
		return out;
	};
	/* The AEC regions of the DRC branch that starts at row \a first. */
	auto aec = [&](size_t first) {
		std::vector<size_t> at;
		for (size_t i = first; i < rows.size() &&
		     same(rows[i]["selection"]["drc_gain"], rows[first]["selection"]["drc_gain"]); i++)
			at.push_back(i);
		const Pick p = pick(rows, at, key, value);
		return p.a == p.b ? passes(p.a) : blendPasses(passes(p.a), passes(p.b), p.ratio);
	};

	std::vector<size_t> branches{ 0 };
	for (size_t i = 1; i < rows.size(); i++)
		if (!same(rows[i]["selection"]["drc_gain"], rows[i - 1]["selection"]["drc_gain"]))
			branches.push_back(i);
	const Pick p = pick(rows, branches, "drc_gain", static_cast<float>(drc));
	return p.a == p.b ? aec(p.a) : blendPasses(aec(p.a), aec(p.b), p.ratio);
}

I convert(double in, char op)
{
	float value = static_cast<float>(in);
	if (std::isnan(value))
		return 0;
	if (std::isinf(value))
		throw std::runtime_error("ANR10: infinite region value");
	double v = value;
	if (op == 'a')
		return std::clamp(v >= 0 ? std::floor(v + 0.5) : std::ceil(v - 0.5),
				  -2147483648.0, 2147483647.0);
	return std::clamp(op == 'p' ? std::ceil(v) : std::floor(v), 0.0, 4294967295.0);
}

std::array<Nc, kPasses> mapChromatix(const Passes &passes, const Tree &reserve, unsigned int npass)
{
	std::array<std::vector<I>, kPasses> flat;
	I luma = 0, chroma = 0;
	for (unsigned int p = 0; p < npass; p++) {
		const Tree &fields = reserve[size_t{ p }]["fields"];
		for (const char *name : kReserveFields) {
			const Tree &v = fields[name];
			if (v.size()) {
				for (const Tree &item : v)
					flat[p].push_back(item.num());
			} else {
				flat[p].push_back(v.num());
			}
		}
		luma |= flat[p].at(0) & 1;
		chroma |= flat[p].at(1) & 1;
	}

	std::array<Nc, kPasses> out = {};
	for (unsigned int p = 0; p < npass; p++) {
		const char *s = kNcMap;
		for (I &word : out[p]) {
			char op = *s++;
			unsigned int n = 0;
			while (*s >= '0' && *s <= '9')
				n = n * 10 + (*s++ - '0');
			s += *s == ' ';
			if (op == 'o')
				word = n ? chroma : luma;
			else if (op == 's')
				word = flat[p].at(n);
			else
				word = convert(passes[p].at(n), op);
		}
	}
	return out;
}

/* NcLibPass */

/* (luma, chroma) processing of one pass; both off past the last pass. */
struct On {
	bool luma, chroma;
};

On passOn(const C *c)
{
	if (!c)
		return { false, false };
	return { (*c)[0] && (*c)[2], (*c)[1] && (*c)[3] };
}

void head(const C &c, On next, Regs &w)
{
	bool dcblend1 = passOn(&c).chroma && next.chroma && c[581] == 1;
	w[0] = dcblend1 ? 0 : next.luma || next.chroma ? 2 : 1;
	w[33] = next.luma || next.chroma ? 0 : 1;
}

std::array<U, 5> blendFactors(U scale, const U *values)
{
	std::array<U, 5> out;
	U d = scale - 128;
	for (unsigned int i = 0; i < 5; i++) {
		U diff = scale >= values[i] ? scale - values[i] : 0;
		out[i] = d ? sat8(udiv(diff << 7, d)) : 128;
	}
	return out;
}

void putFactors(Regs &w, unsigned int word, U scale, const U *values)
{
	std::array<U, 5> f = blendFactors(scale, values);
	w[word] = f[0] | f[1] << 8 | f[2] << 16 | f[3] << 24;
	w[word + 1] = f[4];
}

bool any(const C &c, unsigned int first, unsigned int n, U other = 0)
{
	for (unsigned int i = first; i < first + n; i++) {
		if (c[i] != other)
			return true;
	}
	return false;
}

void dcblend2(const C &c, On next, Regs &w)
{
	On on = passOn(&c);
	bool idleL = true, idleC = true;
	if (on.luma && next.luma)
		idleL = c[44] == 0 && !(c[582] && any(c, 584, 5));
	if (on.chroma && next.chroma && c[583])
		idleC = !any(c, 589, 6);
	bool gate = (c[1] && c[3] && c[4]) || (idleL && idleC);
	w[46] = idleL && gate;
	w[47] = idleC && gate;
	if (idleL && idleC)
		return;

	if (idleL) {
		w[50] = 0x70;
	} else {
		bool cnr = c[258] != 0, lnr = c[162] != 0;
		bool scaleAny = any(c, 374, 5, 128), flatAny = any(c, 384, 5, 128);
		U flat = c[29] ? c[44] : 0, ip = c[251], target = c[252];
		U strength[5] = {}, sl = 128, cfg = 0x50, lr = 128;
		if (c[582]) {
			std::copy_n(&c[584], 5, strength);
			U peak = *std::max_element(strength, strength + 5);
			sl = *std::max_element(&c[374], &c[379]);
			sl = std::max<U>(std::min<U>(sl, 16384 / std::max<U>(peak, 1)), 256);
			cfg = peak == 0 ? 0x10 : 0;
		}
		if (flat) {
			lr = std::min<U>(*std::max_element(&c[384], &c[389]), 16384 / flat);
			lr = std::max<U>(lr, 256);
		} else {
			cfg |= 0x20;
		}
		if ((ip == 128 && sl == 128) || !((ip != 128 && lnr) || (cnr && scaleAny)))
			cfg |= 0x40;
		U k = sl * ip;
		for (unsigned int i = 0; i < 5; i++) {
			U s = strength[i];
			if (cfg & 0x40) {
				w[52 + i] = rep(s < 128 ? s & 0xff : 128);
				continue;
			}
			U t0 = s * k + 8192;
			U t1 = (s * sl + 64) >> 7;
			U t2 = (s * ip + 64) >> 7;
			w[52 + i] = (t0 < 0x3fc000 ? (t0 >> 14) & 0xff : 255) |
				    sat8(t1) << 8 | sat8(t2) << 16 | sat8(s) << 24;
		}
		putFactors(w, 304, sl, &c[374]);
		if (!((target != 128 || lr != 128) &&
		      ((cnr && flatAny) || (target != 128 && lnr))))
			cfg |= 0x20;
		if (flat) {
			U r6 = target * flat;
			U r7 = lr * r6;
			U r1 = lr * flat;
			const struct {
				unsigned int word;
				U mul, sh;
			} alts[] = { { 61, 1, 0 }, { 59, 1, 1 }, { 60, 102, 7 }, { 58, 26, 7 } };
			for (const auto &[word, mul, sh] : alts) {
				U a, alt;
				if (mul == 1) {
					a = sat8(flat >> sh);
					alt = a << 24 | sat8(r6 >> (7 + sh)) << 16 |
					      sat8(r1 >> (7 + sh)) << 8 | sat8(r7 >> (14 + sh));
				} else {
					a = sat8((flat * mul) >> 7);
					alt = a << 24 | sat8((r6 * mul) >> 14) << 16 |
					      sat8((r1 * mul) >> 14) << 8 | sat8((r7 * mul) >> 21);
				}
				w[word] = cfg & 0x20 ? rep(a) : alt;
			}
		}
		putFactors(w, 306, lr, &c[384]);
		w[50] = cfg;
	}

	/* Chroma */
	U cfgC = c[583] ? 0 : 0x800;
	U s[6] = {};
	if (c[583])
		std::copy_n(&c[589], 6, s);
	if (!idleC) {
		U t2 = c[253];
		bool cnr = (on.luma || on.chroma) && c[258] != 0;
		if (!(t2 != 128 && (c[162] || cnr))) {
			cfgC |= 0x800;
			t2 = 128;
		}
		auto word = [&](U v) {
			return sat8(v * t2) | (v < 255 ? (v << 8) & 0xffff : 0xff00);
		};
		w[62] = word(s[0]);
		if (c[4]) {
			for (unsigned int i = 1; i < 6; i++)
				w[62 + i] = word(s[i]);
		} else {
			const U mix[2][3] = { { 63, s[2], s[1] }, { 64, s[3], s[4] } };
			for (const auto &[out, a, b] : mix) {
				U u = ((b - a) * 43 + (a << 7)) >> 7;
				w[out] = sat8(u * t2) | sat8(u) << 8;
			}
			w[65] = w[66] = w[67] = word(s[5]);
		}
		if (cfgC & 0x800) {
			for (unsigned int i = 62; i < 68; i++)
				w[i] = (w[i] & ~0xffu) | ((w[i] >> 8) & 0xff);
		}
		putFactors(w, 308, t2, &c[379]);
	}
	w[51] = cfgC | 9 << 3 | (c[97] ? 7 : 0);
}

U indrank(U idx, U s, U extra)
{
	static constexpr U agreeA[] = { 4, 4, 6, 6 }, agreeB[] = { 12, 10, 12, 12 };
	return (((agreeA[idx] * s + 64) >> 7) & 7) |
	       (((agreeB[idx] * s + 64) >> 7) & 0xf) << 3 | extra;
}

void rnfFirLuma(const C &c, Regs &w, bool smooth)
{
	U r6 = c[137] == 2 ? 25 : 9;
	U fp = r6 + 1;
	U w28 = bfi(0, c[143], 23, 3);
	if (!smooth && c[144] > 128)
		w28 = (w28 & ~0x7c000000u) | fp << 26;
	else
		w28 = (w28 & ~0x7c000000u) | (((r6 * c[144]) << 19) & 0x7c000000);
	if (c[145] > 128 || !smooth)
		w28 = (w28 & ~0x7c0000u) | fp << 18;
	else
		w28 = (w28 & ~0x7c0000u) | (((r6 * c[145]) << 11) & 0x7c0000);
	U w26 = 0, w27 = 0;
	if (c[136] == 0 || !smooth) {
		w27 = fp | fp << 13 | r6 << 5 | 0x1000;
		w28 = (w28 & 0xfffc1c00) | fp | fp << 13 | r6 << 5;
		w26 = fp | fp << 13 | r6 << 18 | fp << 8 | fp << 26 | 0x80 | 0x2000000;
		w[26] = w26;
		w[27] = w27;
		w[28] = (w28 & 0xffff433a) | 0x1000;
		return;
	}
	U k = (c[141] * r6) >> 7;
	U sl = k * c[142];
	U r2 = k - (sl >> 7), r0 = sl >> 7;
	U n = c[139], mode = c[140];
	U sel = n != 0 ? fp : r2;
	U r3;
	if (mode == 0) {
		U r5 = fp | r6 << 5;
		w26 = (fp << 13 | r6 << 18 | (sel & 31)) | (w26 & 0xff801fe0);
		w27 = (w27 & ~0x3ffu) | r5;
		r3 = r5 | (w28 & ~0x3ffu);
	} else if (mode == 2) {
		r2 &= 31;
		r3 = sel & 31;
		U r1 = n >= 3 ? fp | r2 << 5 : r2 << 5;
		if (n >= 2)
			r3 |= fp << 13;
		w26 = r3 | r2 << 18 | (w26 & 0xff801fe0);
		w27 = r1 | (w27 & ~0x3ffu);
		r3 = fp | r6 << 5 | (w28 & ~0x3ffu);
	} else if (mode == 1) {
		U r7 = fp | r6 << 5;
		r2 &= 31;
		r3 = sel & 31;
		if (n >= 2)
			r3 |= fp << 13;
		w26 = r3 | r2 << 18 | (w26 & 0xff801fe0);
		w27 = r7 | (w27 & ~0x3ffu);
		r3 = r7 | (w28 & ~0x3ffu);
	} else {
		r3 = r2 & 31;
		U r1 = sel & 31;
		if (n >= 2)
			r1 |= fp << 13;
		w26 = r1 | r3 << 18 | (w26 & 0xff801fe0);
		U r4 = fp | r3 << 5;
		r1 = n >= 3 ? r4 : r3 << 5;
		if (n < 4)
			r4 = r3 << 5;
		w27 = r1 | (w27 & ~0x3ffu);
		r3 = r4 | (w28 & ~0x3ffu);
	}
	U v = r0 & 31;
	w28 = (r3 & ~0x3e000u) | v << 13;
	w27 = (w27 & ~0x3e000u) | v << 13;
	w26 = (w26 & 0x83ffe0ff) | v << 26 | v << 8;
	w28 &= ~0x1c00u;
	U m = c[138];
	w27 = bfi(w27, std::max<U>(m, 3), 10, 3);
	w26 = (w26 & 0xfc7fff1f) | (m ? (m << 5) & 0xff : 32) | (std::max<U>(m, 2) & 7) << 23;
	w28 |= (std::max<U>(m, 4) << 10) & 0x1c00;
	w[26] = w26;
	w[27] = w27;
	w[28] = w28;
}

void rnfFirChroma(const C &c, Regs &w, bool smooth)
{
	U w31 = bfi(0, c[158], 23, 3) & ~0x7c000000u;
	U r2 = ((c[159] * 9) << 19) & 0x7c000000;
	if (!smooth || c[159] > 128)
		r2 = 0x28000000;
	w31 |= r2;
	U w29 = 0, w30 = 0, w32 = 0;
	if (c[152] == 0 || !smooth) {
		w[31] = bfi(w31, 0x29552a, 0, 23);
		w[29] = bfi(w29, 0x2aa54aaa, 0, 31);
		w[32] = 0x1552a;
		w[30] = 0x1552a;
		return;
	}
	U k = (c[156] * 9) >> 7;
	U r7 = k * c[157];
	U r6 = k - (r7 >> 7), r0 = r7 >> 7;
	U n = c[154], mode = c[155];
	U t = r6 & 31;
	U r6v = n != 0 ? 10 : t;
	U r1, r3;
	if (mode == 0) {
		r1 = bfi(w32, 298, 0, 10);
		r2 = bfi(w30, 298, 0, 10);
		r3 = bfi(w31, 298, 0, 10);
		r7 = (n != 0 ? 0x25400a : t | 0x254000) | (w29 & 0xff801fe0);
	} else {
		U r5 = 10 | t << 5;
		if (mode == 1) {
			r1 = bfi(w32, 298, 0, 10);
			r2 = bfi(w30, 298, 0, 10);
			r3 = bfi(w31, 298, 0, 10);
		} else if (mode == 2) {
			r2 = (n >= 3 ? r5 : t << 5) | (w30 & ~0x3ffu);
			r1 = bfi(w32, 298, 0, 10);
			r3 = bfi(w31, 298, 0, 10);
		} else if (mode == 3) {
			r2 = (n >= 3 ? r5 : t << 5) | (w30 & ~0x3ffu);
			r3 = (n >= 4 ? r5 : t << 5) | (w31 & ~0x3ffu);
			r1 = bfi(w32, 298, 0, 10);
		} else {
			r2 = (n >= 3 ? r5 : t << 5) | (w30 & ~0x3ffu);
			r3 = (n >= 4 ? r5 : t << 5) | (w31 & ~0x3ffu);
			r1 = (n >= 5 ? r5 : t << 5) | (w32 & ~0x3ffu);
		}
		if (n >= 2)
			r6v |= 0x14000;
		r7 = r6v | t << 18 | (w29 & 0xff801fe0);
	}
	r1 = bfi(r1, 10, 13, 5);
	U v = r0 & 31;
	w30 = (r2 & ~0x3e000u) | v << 13;
	w31 = v << 18 | v << 13 | (r3 & 0xff801fff);
	w32 = r1 & ~0x2bc00u;
	w29 = v << 26 | v << 8 | (r7 & 0x83ffe0ff);
	U m = c[153];
	w[32] = bfi(w32, std::max<U>(m, 5), 10, 3);
	w[31] = bfi(w31, std::max<U>(m, 4), 10, 3);
	w[30] = bfi(w30, std::max<U>(m, 3), 10, 3);
	w[29] = (w29 & 0xfc7fff1f) | (m ? (m << 5) & 0xff : 32) | (std::max<U>(m, 2) & 7) << 23;
}

void rnf(const C &c, unsigned int p, Regs &w)
{
	static constexpr U edgeT1[] = { 0, 1, 2, 2, 2, 3 }, edgeT2[] = { 0, 2, 2, 3, 4, 5 };
	On on = passOn(&c);
	bool later = p != 0;
	bool peakL = false, smoothL = false, nbL = false;
	bool peakC = false, smoothC = false, nbC = false;
	if (on.luma) {
		peakL = c[60] && (c[66] != 255 || (c[62] != 255 && c[61] != 0) ||
				  c[64] != 255 || c[67] != 129);
		smoothL = (c[132] && c[133] < 5) || (c[136] && c[141] < 129) ||
			  c[144] < 129 || c[145] < 129;
		nbL = c[85] && later;
	}
	if (on.chroma) {
		peakC = c[71] && (c[77] != 255 || (c[73] != 255 && c[72] != 0) ||
				  c[75] != 255 || c[78] != 129);
		/* Stock tests the *luma* edge-smoothing enable here. */
		smoothC = (c[132] && c[149] < 6) || (c[152] && c[156] < 129) || c[159] < 129;
		nbC = c[91] && later;
	}
	if (!c[6])
		peakC = smoothC = false;
	if (!c[5])
		peakL = smoothL = false;
	bool active = (on.luma && (peakL || smoothL || nbL)) ||
		      (on.chroma && (peakC || smoothC || nbC));
	w[1] = active ? 0 : 3;
	w[2] = U{ !peakL } | U{ !peakC } << 3;

	if (peakL) {
		w[12] = (c[66] & 0xff) | (c[61] & 0xff) << 8 | (c[62] & 0xff) << 16;
		w[13] = (c[63] & 0xff) | (c[64] & 0xff) << 8 | ((c[65] << 16) & 0x3ff0000);
		U a = c[67] == 129 ? 9 : (c[67] >> 4) & 0xf;
		U b = c[67] == 129 ? 25 : ((3 * c[67]) >> 4) & 0x1f;
		U dc = b << 19 | b << 7 | a << 15 | a << 3;
		w[16] = 0x3002 | dc;
		w[17] = 0x4004 | dc;
		w[10] = c[68] == 1 ? 8 & ~0xc0 : bfi(0, c[69], 4, 2);
		w[20] = c[70] & 0xff;
	}
	if (peakC) {
		w[14] = (c[77] & 0xff) | (c[72] & 0xff) << 8 | (c[73] & 0xff) << 16;
		w[15] = (c[74] & 0xff) | (c[75] & 0xff) << 8 | ((c[76] << 16) & 0x3ff0000);
		U a = c[78] == 129 ? 9 : (c[78] >> 4) & 0xf;
		w[18] = 0x182 | a << 10 | a << 3;
		w[19] = 0x284 | a << 10 | a << 3;
		w[11] = c[79] == 1 ? 8 & ~0xc0 : bfi(0, c[80], 4, 2);
		w[21] = (c[81] & 0xff) | (c[81] & 0xff) << 8;
	}
	w[2] |= (nbL ? 0 : 4) | (nbC ? 0 : 32);
	if (nbL) {
		w[4] = (1 ^ (c[87] & 1)) | (c[88] & 1) << 1 | (c[86] & 7) << 2 | 0x120;
		U idx = std::min<U>((c[87] * 2 - 2) | c[88], 3);
		w[5] = indrank(idx, c[89], ((c[89] * 16 + 64) & 0xf80) | 0x2f000);
		w[6] = indrank(idx, c[89], ((c[89] * 20 + 64) & 0xf80) | 0x2f000);
	}
	w[4] = bfi(w[4], c[84], 12, 3);
	if (nbC) {
		w[7] = (c[93] & 1) | (c[92] & 7) << 1 | 0x90;
		w[8] = w[9] = indrank(std::min<U>(c[93], 3), c[94], 0x380);
	}
	w[7] = bfi(w[7], c[90], 11, 3);
	w[2] = (w[2] & ~18u) | U{ !smoothL } << 1 | U{ !smoothC } << 4;

	if (smoothL || smoothC) {
		if (c[132] && smoothL) {
			U n = std::min<U>(c[135], 5);
			U t1 = edgeT1[n], t2 = edgeT2[n];
			U m = std::min<U>(c[134], 4);
			U v = bfi(bfi(0, c[133], 0, 3), c[133], 3, 3) |
			      ((t1 << 6) & 0xff) | (t2 & 7) << 8;
			v = bfi(v, m, 11, 3) & ~0x3fc000u;
			v |= ((t1 << 17) & 0x60000) | (t2 & 7) << 19 | (m & 7) << 14;
			w[24] = bfi(v, std::min<U>(c[134] + 1, 4), 22, 3);
		} else {
			w[24] = 5;
		}
		if (c[148] && smoothC) {
			U m = std::min<U>(c[150], 5);
			U v = bfi(bfi(bfi(0, c[149], 0, 3), c[149], 3, 3), c[151], 6, 2);
			v = bfi(bfi(bfi(v, m, 8, 3), m, 11, 3), c[151], 14, 2);
			w[25] = bfi(v, std::min<U>(c[150] + 1, 5), 17, 3);
		} else {
			w[25] = 6;
		}
		w[22] = (c[146] & 3) << 1 | (c[147] & 1) << 3 | (c[137] != 2 ? 32 : 0);
		w[23] = (c[160] & 3) << 1 | (c[161] & 3) << 3;
		rnfFirLuma(c, w, smoothL);
		rnfFirChroma(c, w, smoothC);
	}
	if (w[1] & 1)
		w[4] = bfi(w[4], c[84], 2, 3);
	if (w[1] & 2)
		w[7] = bfi(w[7], c[90], 1, 3);
}

void filter2(const C &c, Regs &w)
{
	if (!(c[1] && c[3] && c[4])) {
		w[34] = 1;
		return;
	}
	U r1 = (c[97] ? 0 : 4) | (c[112] ? 0 : 16);
	w[36] = r1 | (c[125] ? 0 : 8);
	w[37] = c[126] & 7;
	w[42] = (c[127] & 3) | 4;
	w[38] = c[128] & 0xf;
	w[39] = c[129] & 0xf;
	w[40] = c[130] & 0x1f;
	w[41] = c[131] & 0x3f;
	if (c[126] == 6)
		w[36] = r1 | 8;
	if (!c[112])
		return;
	if (c[115] == 65)
		w[36] |= 16;
	U prod = (c[121] * c[120]) >> 4;
	U w43 = (c[119] == 0 ? 1 : 0) | ((((128 - c[120]) * 9) >> 5) & 60);
	if (prod <= 128)
		w43 |= ((128 - prod) * 100) & 0x3e00;
	w[43] = w43 | 0x100 | 0x90000;
	U r4 = 128 - c[123];
	U r2 = (((r4 * 9) << 1) & 0xffffff01) | (((r4 * 3) >> 5) & 28);
	U r3 = ((r2 + 260) & 0xf1c) | (c[122] == 0 ? 1 : 0);
	prod = (c[124] * c[123]) >> 4;
	U r6 = prod > 128 ? 0 : 128 - prod;
	r2 = ((((r4 * 5) >> 2) & 224) + 32) & 0xff;
	U r7 = (((r6 * 25600) & 0x3e0000) + 0x20000) & 0x3e0000;
	U r5 = (((r6 * 608) & 0x1f000) + 0x1000) & 0x1f000;
	r1 = ((((r6 * 15) << 5) & 0x1f000) + 0x1000) & 0x1f000;
	w[45] = r3 | r2 | r7 | r5;
	w[44] = r3 | r2 | r7 | r1;
}

void cnr(const C &c, On next, Regs &w)
{
	On on = passOn(&c);
	if (!((on.luma || on.chroma) && c[258]) || !c[260]) {
		w[252] = 1;
		return;
	}
	w[253] = U{ c[259] && next.chroma } | (c[260] & 7) << 1 | (c[301] & 1) << 4 | 0x20;
	w[255] = 0xf;
	for (unsigned int i = 0; i < 5; i++) {
		w[257] |= (c[271 + i] & 1) << i;
		w[275] |= (c[302 + i] & 15) << 4 * i;
	}
	putRows(w, 271, &c[286], 5, { 0, 10, 20 }, 10);
	putRows(w, 273, &c[291], 5, { 0, 10, 20 }, 10);
	unsigned int word = 278;
	for (unsigned int k = 0; k < 10; k++) {
		unsigned int width = k % 5 < 3 ? 11 : 9;
		word = width == 11 ? putRows(w, word, &c[313 + 5 * k], 5, { 0, 11 }, width)
				   : putRows(w, word, &c[313 + 5 * k], 5, { 0, 9, 18 }, width);
	}

	/* 8-bit */
	auto scaled = [](U v, U mode) -> U {
		if (mode == 1)
			v = static_cast<U>(S(v * 0x12a038 + 0x80000) >> 20);
		return static_cast<U>(S(v + 2) >> 2);
	};

	U w256 = c[296] & 3;
	if (c[302])
		w256 |= (udiv(c[312], c[302]) & 0xff) << 22;
	U a0[5], a1[5], flags[5] = {}, c0[5] = {}, c1[5] = {};
	std::copy_n(&c[261], 5, a0);
	std::copy_n(&c[266], 5, a1);
	U n = c[260];
	for (unsigned int i = 0; i < std::min<U>(n, 5); i++) {
		if (a0[i] > a1[i])
			std::swap(a0[i], a1[i]);
		else
			flags[i] = 1;
		if (i == 0 && !c[296]) { /* skin saturation */
			constexpr U hi = 255;
			auto y = [&](U v) -> U {
				if (c[271])
					return static_cast<U>(S(v * 1686) >> 1);
				return v << 10;
			};
			auto clamp = [&](U v) -> U {
				return std::clamp<int32_t>(S(v) >> 12, 0, hi);
			};
			U y299 = y(c[299]), y300 = y(c[300]);
			c0[0] = clamp(y299);
			c1[0] = clamp(y300);
			U span = c[291] - c[286];
			span = span <= 1 ? 1 : span;
			const U slopes[2][2] = { { 2, y(c[297]) - y299 }, { 12, y(c[298]) - y300 } };
			for (const auto &[lsb, num] : slopes) {
				int32_t q = S(sdiv(num << 8, span));
				w256 &= ~(0x3ffu << lsb);
				if (q >= -512) {
					U s = static_cast<U>((static_cast<I>(q) + 512) >> 10);
					w256 |= (std::min(s, hi) << lsb) & (0x3ffu << lsb);
				}
			}
		} else {
			c0[i] = scaled(c[276 + i], c[271 + i]);
			c1[i] = scaled(c[281 + i], c[271 + i]);
		}
	}
	w[256] = w256;

	auto pair = [](U lo, U hi) {
		return (lo & 0x7ff) | ((hi << 11) & 0x3ff800);
	};
	w[258] = pair(a0[0], a0[1]);
	w[259] = pair(a0[2], a0[3]);
	w[260] = a0[4] & 0x7ff;
	w[261] = pair(a1[0], a1[1]);
	w[262] = pair(a1[2], a1[3]);
	w[263] = a1[4] & 0x7ff;
	for (unsigned int i = 0; i < std::min<U>(n, 5); i++)
		w[264] |= flags[i] << i;
	w[265] = pair(c0[0], n >= 2 ? c0[1] : 0);
	w[268] = pair(c1[0], n >= 2 ? c1[1] : 0);
	if (n >= 3) {
		w[266] = pair(c0[2], n >= 4 ? c0[3] : 0);
		w[269] = pair(c1[2], n >= 4 ? c1[3] : 0);
	}
	if (n >= 5) {
		w[267] = c0[4] & 0x7ff;
		w[270] = c1[4] & 0x7ff;
	}
	U q[5];
	for (unsigned int i = 0; i < 5; i++)
		q[i] = udiv(c[307 + i], 16 - c[302 + i]);
	w[276] = q[0] & 0xff;
	if (n >= 2)
		w[276] |= (q[1] & 0xff) << 8;
	if (n >= 3)
		w[276] |= (q[2] & 0xff) << 16;
	if (n >= 4)
		w[276] |= q[3] << 24;
	if (n >= 5)
		w[277] = q[4] & 0xff;
}

/* CYLPF */

/* The public profile has no calibrated gain-code table. */
void dcind(const C &c, On next, Regs &)
{
	On on = passOn(&c);
	if ((on.luma && next.luma && c[82]) || (on.chroma && next.chroma && c[83]))
		throw std::runtime_error("ANR10: gain codes unavailable in the public profile");
}

/* Manual kernel 2-bit shifts after the centre: (lsb, sum weight). */
constexpr unsigned int kManualShifts[11][2] = { { 3, 4 }, { 6, 4 }, { 9, 4 }, { 11, 4 }, { 13, 8 }, { 15, 4 }, { 17, 4 }, { 19, 16 }, { 21, 4 }, { 23, 4 }, { 25, 24 } };
U ykernelManual(const C &c, U center, unsigned int first)
{
	U shift = center > 31 ? 5 : center > 15 ? 4 : center > 7 ? 3 : 2;
	U word = ((shift + 2) & 3) | ((center - (1u << shift)) & 15) << 27;
	for (unsigned int i = 0; i < 11; i++)
		word = bfi(word, c[first + 1 + i], kManualShifts[i][0], 2);
	return word;
}

U ykernelSum(U word)
{
	U total = ((word >> 27) & 15) + (4u << (word & 3));
	for (const auto &[lsb, weight] : kManualShifts)
		total += weight << ((word >> lsb) & 3);
	return total;
}

void yfilter(const C &c, Regs &w)
{
	static constexpr U derFlags[] = { 0x934f3e, 0x934f3f, 0x934fff, 0x93ffff };
	On on = passOn(&c);
	U edge = on.luma || on.chroma ? c[28] : 0;
	U flat = (on.luma || on.chroma) && c[29] ? c[45] : 0;
	w[191] = (edge & 7) | (flat & 7) << 12;
	if (!(edge || flat))
		return;
	bool automatic = !c[29];
	if (!automatic) {
		w[192] = ykernelManual(c, c[31], 31);
		w[193] = ykernelManual(c, c[46], 46);
		w[191] = bfi(bfi(w[191], c[43], 3, 2), c[58], 15, 2);
		automatic = ykernelSum(w[192]) > 256 || ykernelSum(w[193]) > 256;
	}
	if (automatic)
		throw std::runtime_error("ANR10: automatic kernels unavailable in the public profile");
	const unsigned int der[2][5] = { { 195, 11, 14, 12, 13 }, { 194, 15, 18, 16, 17 } };
	for (const auto &[word, decision, flags, size, external] : der) {
		if (c[decision]) {
			w[word] = c[flags] & 0xffffff;
			continue;
		}
		w[word] = c[size] <= 3 ? derFlags[c[size]] : 0xffffff;
		if (c[external])
			w[word] &= 0xff6db6db;
	}
}

/* smull, then the low word of the 64-bit product >> 4. */
int32_t smull4(U a, U b)
{
	return S(static_cast<U>((static_cast<I>(S(a)) * S(b)) >> 4));
}

bool greyThr(const C &c)
{
	return c[95] && (c[106] || c[107] || c[108]);
}

U greyIso(const C &c)
{
	return c[110] || c[109] ? c[96] : 0;
}

void cfilter(const C &c, Regs &w)
{
	static constexpr U derFlags[] = { 0x4f3e, 0x4f3f, 0x4fff };
	if (!passOn(&c).chroma)
		return;
	const unsigned int der[2][4] = { { 230, 22, 24, 23 }, { 229, 25, 27, 26 } };
	for (const auto &[word, decision, flags, size] : der) {
		if (c[decision])
			w[word] = c[flags] & 0xffff;
		else
			w[word] = c[size] < 3 ? derFlags[c[size]] : 0xffff;
	}
	if (c[115] == 16) {
		w[238] = 16;
		w[239] = ((c[518] << 6) & 0x1ffc0) | (c[517] & 63);
	} else {
		int32_t off = std::clamp(smull4(c[115], c[518]), -256, 255);
		int32_t scale = std::min(smull4(c[115], c[517]), 63);
		w[238] = std::min(S(c[115]), 63) & 63;
		w[239] = ((static_cast<U>(off) << 6) & 0x1ffc0) | (scale & 63);
	}
	const unsigned int mods[2][3] = { { 240, 546, 547 }, { 241, 577, 578 } };
	for (const auto &[word, scaleI, offI] : mods) {
		U scale = c[scaleI], off = c[offI];
		if (c[116] != 16) {
			scale = std::min(smull4(c[116], scale), 63);
			off = std::clamp(smull4(c[116], off), -256, 255);
		}
		w[word] = (scale & 63) | (off & 0x1ff) << 6;
	}
	bool thr = greyThr(c);
	U iso = greyIso(c);
	if (thr || iso) {
		U d = std::max<U>(c[100] - c[99], 1 + (c[99] >> 3));
		U q = udiv(4096, d);
		w[221] = ((0 - q) & 0x1fff) |
			 (((((((c[99] + (d >> 1)) * q) << 10) & 0x7ff0000) + 0x200000)) & 0x7ff0000);
		d = std::max<U>(c[103] - c[102], 1 + (c[102] >> 3));
		q = std::min<U>(udiv(4096, d), 0xfff);
		U r1 = ((q * (c[102] + (d >> 1))) << 10) & 0xfff0000;
		w[220] = q | ((0x400000 - r1) & 0xfff0000);
	}
	if (iso || c[97]) {
		w[225] = (c[105] & 0xff) | (c[104] & 0xff) << 8 |
			 (((c[104] * 0xe600 + 0x8000) >> 16) & 0xff) << 16;
		w[226] = ((c[104] * 306 + 64) >> 7) & 0x3ff;
	}
}

void cylpfCfg(const C &c, On next, Regs &w)
{
	On on = passOn(&c);
	U v = (c[9] ? 0 : 0x4000) | (c[7] ? 0 : 0x2000);
	v = c[19] ? v & ~0x80000u : v | 0x80000;
	if (on.luma) {
		v &= 0xfffffbfd;
		if (next.luma && c[82]) {
			v &= ~0x50000u;
			if (!c[19])
				v |= 0x40000;
		} else {
			v = (v & ~0x10000u) | 0x50000;
		}
	} else {
		v |= 0x10402;
	}
	U edge = on.luma || on.chroma ? c[28] : 0;
	U flat = (on.luma || on.chroma) && c[29] ? c[45] : 0;
	if (edge || flat)
		v &= ~0x40u;
	v = (v & ~0xa0u) | (c[8] ? 0 : 0x20);
	U cfg = on.luma || on.chroma ? std::min<U>(c[59], 3) : 0;
	if (on.chroma) {
		v &= 0xffff7763;
		v = next.chroma && c[83] ? v & ~0x20000u : v | 0x20000;
		bool thr = greyThr(c);
		U iso = greyIso(c);
		v = thr || iso || c[97] ? v & ~0x200u : v | 0x200;
		U lr = (cfg & 0xffe6fbf7 & 0xffff7cdf) | 0x8100;
		lr = thr ? lr | 0x20000 : lr & 0xfffdfddf;
		cfg = iso == 1 ? bfi(lr | 0x40000, c[111], 6, 2) : lr & 0xfffbff3f;
	} else {
		v = (v & 0xfffdf563) | 0x20a04;
	}
	w[69] = (v & 0x30000) == 0x30000 ? v | 0x1000 : v & ~0x1000u;
	w[217] = cfg;
}

/* {Y,C}FILTER detection threshold words relative to the *_UVLIMIT word. */
void thresholdTables(Regs &w, const C &c, unsigned int word,
		     unsigned int ncY, unsigned int ncU, unsigned int ncV)
{
	putRows(w, word + 3, &c[ncY], 17, { 0, 10, 20 }, 10);
	putRows(w, word + 9, &c[ncY + 17], 8, { 0, 16 }, 11);
	putRows(w, word + 13, &c[ncY + 25], 2, { 0, 12 }, 10);
	const unsigned int uv[2][2] = { { word + 14, ncU }, { word + 23, ncV } };
	for (const auto &[base, nc0] : uv) {
		putRows(w, base, &c[nc0], 17, { 0, 8, 16, 24 }, 8);
		putRows(w, base + 5, &c[nc0 + 17], 8, { 0, 10, 20 }, 9);
		putRows(w, base + 8, &c[nc0 + 25], 2, { 0, 8 }, 8);
	}
}

void cylpfTables(const C &c, Regs &w)
{
	/* *THR*MOD words: (word, NC scale index, offset width). */
	static constexpr unsigned int yMods[][3] = { { 199, 417, 11 }, { 200, 419, 11 }, { 201, 421, 11 }, { 204, 423, 11 }, { 205, 425, 11 }, { 202, 454, 9 }, { 206, 456, 9 }, { 203, 485, 9 }, { 207, 487, 9 } };
	static constexpr unsigned int cMods[][3] = { { 233, 517, 11 }, { 234, 546, 9 }, { 236, 548, 9 }, { 235, 577, 9 }, { 237, 579, 9 } };
	On on = passOn(&c);
	w[71] = U{ c[98] == 0 } | (c[10] & 3) << 1 | (c[101] & 1) << 14;
	w[72] = 9;
	if (c[19])
		w[196] = ((1u << std::min<U>(c[20], 4)) - 1) << 4 |
			 ((1u << std::min<U>(c[21], 4)) - 1);
	w[197] = w[231] = 0xffff0000;
	w[198] = w[232] = 0xff00;
	if (on.luma) {
		w[127] = c[389] & 0x7f;
		thresholdTables(w, c, 127, 390, 427, 458);
		for (const auto &[word, k, width] : yMods)
			w[word] = (c[k] & 63) | bfi(0, c[k + 1], 6, width);
	}
	if (on.chroma) {
		w[159] = c[489] & 0x7f;
		thresholdTables(w, c, 159, 490, 519, 550);
		for (const auto &[word, k, width] : cMods)
			w[word] = (c[k] & 63) | bfi(0, c[k + 1], 6, width);
		w[218] = (c[113] & 0xff) | (c[114] & 0xff) << 8;
		w[219] = (c[117] & 0xfff) | (c[118] & 0xfff) << 12;
		w[222] = 64;
		if (greyThr(c))
			w[227] = w[228] = (c[106] & 0x3ff) | (c[107] & 0xff) << 12 |
					  (c[108] & 0xff) << 20;
		if (greyIso(c) == 1) {
			w[223] = c[109] & 63;
			w[224] = c[110] & 127;
		}
	}
	if (c[258]) {
		w[128] = c[370] & 7;
		w[129] = c[371] & 7;
		w[160] = c[372] & 7;
		w[161] = c[373] & 7;
	}
}

/* CalculateHWSetting LNR stage */

void lnrLuts(const std::array<Nc, kPasses> &nc, unsigned int p, Regs &w)
{
	/* 17-entry Y/C filter threshold LUTs and their automatic influence. */
	static constexpr unsigned int luts[] = { 166, 183, 200, 217 };
	static constexpr unsigned int influence[] = { 255, 255, 256, 256 };
	const Nc &cur = nc[p];
	if (!cur[162])
		return;
	bool fromFull = cur[254];
	for (unsigned int i = 0; i < 36; i++) {
		unsigned int lut = i / 9, half = i % 9;
		U entries[2] = {};
		for (unsigned int j = 0; j < 2; j++) {
			unsigned int e = 2 * half + j;
			if (e > 16)
				continue;
			if (fromFull) {
				U v = nc[0][luts[lut] + e], s = cur[influence[lut]];
				entries[j] = ((s * v - (s << 7) + 16384) >> 7) & 0x7ff;
			} else {
				entries[j] = cur[luts[lut] + e] & 0x7ff;
			}
		}
		w[82 + i] = entries[0] | entries[1] << 16;
	}
	I a[17];
	for (unsigned int i = 0; i < 17; i++) {
		if (fromFull) {
			U s = cur[257], v = nc[0][234 + i];
			a[i] = (s * v + 16384 - (s << 7)) >> 7;
		} else {
			a[i] = static_cast<U>(cur[234 + i]);
		}
	}
	for (unsigned int k = 0; k < 8; k++) {
		I e0 = a[2 * k], e1 = a[2 * k + 1], e2 = a[2 * k + 2];
		w[118 + k] = (e0 & 0xff) | (((e0 + e1) >> 1) & 0xff) << 8 |
			     (e1 & 0xff) << 16 | static_cast<U>((((e1 + e2) >> 1) & 0xff) << 24);
	}
	w[126] = a[16] & 0xff;
}

U sbfx(U v, unsigned int lsb, unsigned int width)
{
	v = (v >> lsb) & ((1u << width) - 1);
	return v >> (width - 1) ? v - (1u << width) : v;
}

/* LNR ellipse: AnrPassParameters words 5..12. */
void elliptic(const Picture &picture, U a, U xc, U yc, U ws, U hs, U scale, U *out)
{
	auto axis = [scale](U full, U centre, U size, U weight, int32_t &pos) -> uint64_t {
		U num = (((full * centre) >> 4) & 0x0ffffc00) + (scale << 9);
		pos = S(sdiv(num, scale << 10));
		int32_t edge = S(size - 1);
		int32_t far = S(static_cast<U>(edge) - pos);
		if (far <= 0)
			far = S(1 - (static_cast<U>(pos) + size));
		int32_t d = S(static_cast<U>(std::abs(static_cast<I>(pos)) >= far ? 0 : edge) - pos);
		uint64_t v = static_cast<uint64_t>((static_cast<I>(d) * S(weight)) >> 10);
		return (v * v) >> 10;
	};
	U fp = 0x10000 - a;
	int32_t cx, cy;
	uint64_t dx = axis(picture.width, xc, ws, a, cx);
	uint64_t dy = axis(picture.height, yc, hs, fp, cy);
	I total = static_cast<I>(dx + dy);
	if (total < 0 || total >= I{ 1 } << 62)
		throw std::runtime_error("ANR10 elliptic radius outside the supported range");
	I radius = std::max<I>(std::ceil(std::sqrt(static_cast<double>(total))), 1);
	uint64_t q = 0xffff0000u / radius;
	int32_t ky = S(static_cast<U>((q * static_cast<uint64_t>(static_cast<I>(S(fp)))) >> 23));
	int32_t kx = S(static_cast<U>((q * static_cast<uint64_t>(static_cast<I>(S(a)))) >> 23));
	/* As compiled: hs pairs with cx, ws with cy. */
	U sl = hs - 1 - cx, r8 = ws - 1 - cy, ip = 0u - cx, lr = 0u - cy;
	constexpr U k = 0x01000001;
	int shift = 7;
	if (((static_cast<U>(ky) + 0x10000) | (static_cast<U>(kx) + 0x10000)) > 0x1ffff ||
	    (sl * kx + k) >> 25 || (r8 * ky + k) >> 25 ||
	    (kx * ip + k) >> 25 || (ky * lr + k) >> 25) {
		for (;;) {
			shift--;
			int32_t hy = ky / 2, hx = kx / 2;
			bool ok = static_cast<U>(ky) + 0x20001 <= 0x40000 &&
				  static_cast<U>(kx) + 0x20001 <= 0x40000 &&
				  !(((hy * r8 + k) | (hy * lr + k) | (hx * sl + k) | (hx * ip + k)) >> 25);
			ky = hy;
			kx = hx;
			if (ok)
				break;
			if (shift < -32)
				throw std::runtime_error("ANR10 elliptic shift did not converge");
		}
	}
	out[0] = sbfx(kx * ip + 1, 1, 24);
	out[1] = sbfx(kx, 0, 17);
	out[2] = sbfx(ky * lr + 1, 1, 24);
	out[3] = 0;
	out[4] = sbfx(ky, 0, 17);
	out[5] = 0;
	out[6] = shift;
	out[7] = 0;
}

} /* namespace */

Anr10 anr10(const Tree &entry, double gain, double lux, double drc, uint32_t frame,
	    const Picture &picture)
{
	if (!picture.passes || picture.passes > kPasses)
		throw std::runtime_error("ANR10 has one to four passes");
	std::array<Nc, kPasses> nc = mapChromatix(select(entry, gain, lux, drc), entry["reserve"],
						  picture.passes);
	std::array<C, kPasses> u;
	for (unsigned int p = 0; p < picture.passes; p++)
		std::copy(nc[p].begin(), nc[p].end(), u[p].begin());

	Anr10 out = {};
	U ws = picture.width, hs = picture.height;
	for (unsigned int p = 0; p < picture.passes; p++) {
		if (p) {
			ws = ((ws + 7) >> 2) & ~1u;
			hs = ((hs + 7) >> 2) & ~1u;
		}
		const C &c = u[p];
		On on = passOn(&c);
		On next = passOn(p + 1 < picture.passes ? &u[p + 1] : nullptr);
		if ((on.luma || on.chroma) && (ws < 30 || hs < 26 || (ws | hs) & 1))
			throw std::runtime_error("ANR10: stock rejects this picture size");
		Regs &w = out.regs[p];
		if (on.luma || on.chroma) {
			head(c, next, w);
			cnr(c, next, w);
			filter2(c, w);
			dcblend2(c, next, w);
			rnf(c, p, w);
			dcind(c, next, w);
			yfilter(c, w);
			cfilter(c, w);
			cylpfCfg(c, next, w);
			cylpfTables(c, w);
		}

		U *prm = &out.iq[14 * p];
		prm[0] = on.luma || on.chroma;
		prm[1] = w[1] & 1;
		prm[2] = (w[1] >> 1) & 1;
		prm[3] = w[34] & 1;
		prm[4] = w[68] & 1;
		prm[13] = ((frame << 1) & 0x1fffe) + 23;

		/* chromatix elliptic_xc/yc; out of range skips LNR and FD */
		U xc = c[163], yc = c[164];
		if (!(S(xc) >= 0 && S(xc) <= 16384 && yc <= 16384))
			continue;
		lnrLuts(nc, p, w);
		U a = c[165];
		if (!c[162] || a == 0 || a == 0x10000)
			w[69] |= 0x100;
		else
			elliptic(picture, a, xc, yc, ws, hs, 1u << 2 * p, &prm[5]);

		/* CNR_FD_* without faces: only the dependency mask. */
		std::fill(w.begin() + 310, w.end(), 0);
		for (unsigned int i = 0; i < 5; i++)
			w[325] |= (c[363 + i] & 1) << i;
		if (c[260] > kNcWords - 363)
			throw std::runtime_error("ANR10 number_of_colors beyond the face dependency table");
	}
	return out;
}

} /* namespace libcamera::camssipe */
