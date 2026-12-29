/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * CAMSS BPS still stage: the control payloads of a frame
 *
 * The arithmetic is in double with explicit narrowing (F) where the Python
 * reference, and stock, round to binary32. Build with -ffp-contract=off.
 */
#include "camss_bps_params.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <math.h>
#include <string.h>

namespace libcamera {

namespace camss {

namespace {

using Node = BpsParams::Node;
using Vec = std::vector<double>;

double F(double v) { return static_cast<float>(v); }
long clampl(long v, long lo, long hi) { return std::min(hi, std::max(lo, v)); }
/* half away from zero (CamX RoundFLOAT) */
long rnd(double v) { return static_cast<long>(copysign(floor(fabs(v) + 0.5), v)); }
/* floor(v + 0.5) */
long up(double v) { return static_cast<long>(floor(v + 0.5)); }

/* The frame of the BPS node on this SoC */
constexpr long kWidth = 4032, kHeight = 3024;

Vec slice(const Vec &v, size_t at, size_t n)
{
	return Vec(v.begin() + at, v.begin() + at + n);
}

/* Stock interpolates integer and fractional parts separately. */
Vec blend(const Vec &a, const Vec &b, double ratio)
{
	if (ratio == 0)
		return a;
	if (ratio == 1)
		return b;
	Vec out(a.size());
	for (size_t i = 0; i < a.size(); i++) {
		double x = F(a[i]), y = F(b[i]);
		double ix = trunc(x), iy = trunc(y);
		double fx = F(x - F(ix)), fy = F(y - F(iy));
		double scaled = fx * 1000000.0;
		double fraction = F(F(scaled + (fy * 1000000.0 - scaled) * ratio) / 1000000.0);
		double integer = F(ix + F(iy - ix) * ratio);
		out[i] = F(fraction + integer);
	}
	return out;
}

/* Walk one trigger level per value, blending neighbouring regions. */
template<typename Blend>
Vec select(const Node &node, const double *trigger, const Blend &mix)
{
	if (node.edges.empty())
		return node.values;

	const double value = F(trigger[0]);
	size_t a = 0, b = 0;
	double ratio = 0;
	for (size_t i = 0; i < node.edges.size(); i++) {
		const double end = F(node.edges[i].hi);
		a = b = i;
		if (value <= end || i == node.edges.size() - 1)
			break;
		const double start = F(node.edges[i + 1].lo);
		if (value < start) {
			b = i + 1;
			ratio = F((value - end) / (start - end));
			break;
		}
	}

	Vec first = select(node.edges[a].child, trigger + 1, mix);
	if (a == b)
		return first;
	return mix(first, select(node.edges[b].child, trigger + 1, mix), ratio);
}

/* Linearization: a region is 4 x (8 knees, 9 bases), 16383 full scale. */
constexpr double kMax = 16383.;

double evaluate(const double *knee, const double *base, double x)
{
	double xi, xn, yi, yn;
	if (x < knee[0]) {
		xi = 0; xn = knee[0]; yi = base[0]; yn = base[1];
	} else if (x >= knee[7]) {
		xi = knee[7]; xn = kMax; yi = base[8]; yn = kMax;
	} else {
		int i = 0;
		while (!(knee[i] <= x && x < knee[i + 1]))
			i++;
		xi = knee[i]; xn = knee[i + 1]; yi = base[i + 1]; yn = base[i + 2];
	}
	return xn != xi ? F(yi + F(F(F(x - xi) * F(yn - yi)) / F(xn - xi))) : kMax;
}

Vec linBlend(const Vec &first, const Vec &second, double ratio)
{
	Vec a = first, b = second;
	for (double &v : a)
		v = F(v);
	for (double &v : b)
		v = F(v);
	ratio = F(ratio);
	if (ratio == 0)
		return a;
	if (ratio == 1)
		return b;
	Vec out;
	for (int c = 0; c < 68; c += 17) {
		Vec knee = blend(slice(a, c, 8), slice(b, c, 8), ratio);
		Vec base = { 0. };
		for (double x : knee) {
			Vec p = { evaluate(&a[c], &a[c + 8], x) };
			Vec q = { evaluate(&b[c], &b[c + 8], x) };
			base.push_back(std::min(kMax, std::max(0., blend(p, q, ratio)[0])));
		}
		if (knee[0] != base[1])
			base[1] = 0.;
		out.insert(out.end(), knee.begin(), knee.end());
		out.insert(out.end(), base.begin(), base.end());
	}
	return out;
}

/* Little-endian struct writer (the targets are little-endian). */
struct Out {
	std::vector<uint8_t> data;
	size_t at = 0;

	explicit Out(size_t n) : data(n) {}
	template<typename T> void put(long v)
	{
		T t = static_cast<T>(v);
		memcpy(&data[at], &t, sizeof(t));
		at += sizeof(t);
	}
	void h(long v) { put<uint16_t>(v); }
	void w(long v) { put<uint32_t>(v); }
	void b(long v) { put<uint8_t>(v); }
};

/* ABF40 region fields, in the order of the tuning record. */
enum AbfField {
	MaxShft, MinShft, MinmaxOffset, MinmaxBls, BlkPix, NoiseStd, CurveOffset, DistKer,
	EdgeSoft, Denoise, PrsvAnchor, PrsvBase, RadialEdge, RadialPrsv, ActFacLut, ActFac0,
	ActFac1, ActThd0, ActThd1, ActSmth0, ActSmth1, DarkThd, DarkFacLut, EdgeDetectThd,
	EdgeCountLow, EdgeNoiseScaler, EdgeStrength, EdgeScaler, AbfFields,
};
constexpr int kAbfCount[AbfFields] = {
	1, 1, 1, 1, 2, 65, 4, 18, 4, 4, 5, 10, 5, 5, 32, 1, 1, 1, 1, 1, 1, 1, 42, 1, 1, 1, 1, 4,
};

size_t abfAt(int field)
{
	size_t at = 0;
	for (int i = 0; i < field; i++)
		at += kAbfCount[i];
	return at;
}

Vec abfBlend(const Vec &a, const Vec &b, double ratio)
{
	ratio = F(ratio);
	Vec x = a, y = b;
	for (double &v : x)
		v = F(v);
	for (double &v : y)
		v = F(v);
	Vec out = blend(x, y, ratio);
	/* distance kernels and block pixel levels are discrete */
	const Vec &pick = ratio == 1 ? y : x;
	for (int f : { BlkPix, DistKer })
		std::copy_n(pick.begin() + abfAt(f), kAbfCount[f], out.begin() + abfAt(f));
	return out;
}

/*
 * struct icp_bps_abf from a selected region. width holds the register field
 * width of each member, in struct order.
 */
void abf40(Out &o, const Vec &p, const Vec &anchorsIn, const Vec &width, const double *wb)
{
	auto q = [](double x, int bits, long lo, long hi) {
		return clampl(rnd(F(x * (1 << bits))), lo, hi);
	};
	auto field = [&](int f, int i = 0) { return p[abfAt(f) + i]; };
	size_t member = 0, start = o.at;
	/* one struct member of n elements, truncated to its register field */
	auto emit = [&](const std::vector<long> &v) {
		long mask = (1L << static_cast<int>(width[member++])) - 1;
		for (long x : v)
			o.h(x & mask);
	};
	auto emitSigned = [&](const std::vector<long> &v) {
		int bits = static_cast<int>(width[member++]);
		long mask = (1L << bits) - 1;
		for (long x : v) {
			long m = x & mask;
			o.h(m >> (bits - 1) ? m - (1L << bits) : m);
		}
	};
	auto each = [&](int f, int bits, long lo, long hi) {
		std::vector<long> v;
		for (int i = 0; i < kAbfCount[f]; i++)
			v.push_back(q(field(f, i), bits, lo, hi));
		return v;
	};

	const long w = kWidth, h = kHeight;
	const long bx = clampl(-(w >> 1), -8192, 8191), by = clampl(-(h >> 1), -8192, 8191);
	const long radius = w * w / 4 + h * h / 4;
	int rshift = 0;
	while (radius >> rshift > 8191)
		rshift++;

	double anchors[5];
	for (int i = 0; i < 5; i++) {
		double r = F(anchorsIn[i] / anchorsIn[4]);
		anchors[i] = static_cast<long>(F(F(r * r) * 4095));
	}
	std::vector<long> first, second;
	for (int i = 0; i < 5; i++) {
		first.push_back(q(field(RadialEdge, i), 8, 0, 0xffff));
		second.push_back(q(field(RadialPrsv, i), 8, 0, 0xffff));
	}
	auto slope = [](long delta, long diff, long factor, long lo, long hi, long &shift) {
		long sign = diff < 0 ? -1 : 1;
		diff = labs(diff);
		shift = diff ? static_cast<long>((log(delta) + log(factor) - log(diff)) / log(2.)) : 0;
		shift = clampl(shift, 0, 15);
		return clampl(sign * ((diff << shift) / delta), lo, hi);
	};
	std::vector<long> shift0(4), slope0(4), shift1(4), slope1(4);
	for (int i = 0; i < 4; i++) {
		long delta = clampl(anchors[i + 1] - anchors[i], 1, 4095);
		slope0[i] = slope(delta, clampl(first[i + 1] - first[i], 0, 4095), 4095, 0, 4095, shift0[i]);
		slope1[i] = slope(delta, clampl(second[i + 1] - second[i], -256, 256), 255, -512, 511, shift1[i]);
	}
	std::vector<long> nanchor, bases;
	for (int i = 0; i < 5; i++)
		nanchor.push_back(q(field(PrsvAnchor, i) * 4095, 0, 0, 4095));
	nanchor[0] = 0;
	nanchor[4] = 4095;
	for (int i = 0; i < 10; i++)
		bases.push_back(q(field(PrsvBase, i), 8, 0, 256));
	std::vector<long> pbase, pslope(8), pshift(8);
	for (int c = 0; c < 2; c++) {
		for (int i = 0; i < 4; i++) {
			pbase.push_back(bases[c * 5 + i]);
			long delta = clampl(nanchor[i + 1] - nanchor[i], 1, 4095);
			long diff = clampl(bases[c * 5 + i + 1] - bases[c * 5 + i], -256, 256);
			pslope[c * 4 + i] = slope(delta, diff, 255, -512, 511, pshift[c * 4 + i]);
		}
	}

	/* rSquareInit, the only 32-bit member */
	long mask = (1L << static_cast<int>(width[member++])) - 1;
	o.w(clampl(bx * bx + by * by, 0, (1L << 28) - 1) & mask);
	emit(each(EdgeSoft, 8, 0, 4095));
	std::vector<long> dist;
	for (int i = 0; i < 18; i++) {
		const long lo[3] = { 1, 0, 0 }, hi[3] = { 4, 2, 1 };
		dist.push_back(clampl(static_cast<long>(field(DistKer, i)), lo[i % 3], hi[i % 3]));
	}
	emit(dist);
	emit(each(CurveOffset, 0, 0, 127));
	emit(each(Denoise, 8, 0, 256));
	emit({ q(field(MinmaxBls), 0, 0, 4095) });
	emit({ q(field(MaxShft), 0, 0, 15) });
	emit({ q(field(MinShft), 0, 0, 15) });
	emit({ q(field(MinmaxOffset), 0, 0, 4095) });
	emitSigned({ bx });
	emitSigned({ by });
	emit({ clampl((4095 * 64 / (radius >> rshift)) & 0xffff, 0, 127) });
	emit({ rshift });
	std::vector<long> ranchor;
	for (int i = 0; i < 4; i++)
		ranchor.push_back(clampl(anchors[i], 0, 4095));
	emit(ranchor);
	std::vector<long> base0, base1;
	for (int i = 0; i < 4; i++) {
		base0.push_back(clampl(first[i], 256, 4095));
		base1.push_back(clampl(second[i], 0, 256));
	}
	emit(base0);
	emit(slope0);
	emit(shift0);
	emit(shift1);
	emit(base1);
	emitSigned(slope1);
	nanchor.pop_back();
	emit(nanchor);
	emit(pbase);
	emitSigned(pslope);
	emit(pshift);
	emit({ q(field(ActFac0), 0, 0, 8191) });
	emit({ q(field(ActFac1), 0, 0, 8191) });
	emit({ q(field(ActThd0), 0, 1, 8191) });
	emit({ q(field(ActThd1), 0, 0, 4095) });
	emit({ q(field(ActSmth0), 0, 0, 255) });
	emit({ q(field(ActSmth1), 0, 0, 255) });
	emit({ q(field(DarkThd), 0, 0, 4095) });
	const double r = F(wb[0]), g = F(wb[1]), b = F(wb[2]);
	const double ratios[6][2] = { { g, r }, { r, g }, { b, g }, { g, b }, { b, r }, { r, b } };
	for (const auto &n : ratios)	/* gr, rg, bg, gb, br, rb */
		emit({ clampl(rnd(F(F(n[0] * 256) / n[1])), 0, 4095) });
	emit({ q(field(EdgeCountLow), 0, 0, 16) });
	emit({ q(field(EdgeDetectThd), 0, 0, 15) });
	emit({ q(field(EdgeNoiseScaler), 6, 0, 4095) });
	emit({ q(field(EdgeStrength), 6, 0, 64) });
	emit(each(EdgeScaler, 8, 0, 4095));

	/* LUTs: noise (10-bit fields, stored as knots), activity, dark */
	std::vector<long> noise = each(NoiseStd, 2, 0, 511);
	for (size_t i = 0; i < 64; i++) {
		/* the hardware delta field is min(511, unsigned difference) */
		long delta = std::min<long>(511, static_cast<uint32_t>(noise[i + 1] - noise[i]));
		o.h(noise[i]);
		if (i == 63)
			o.h(noise[i] + delta);
	}
	for (long v : each(ActFacLut, 0, 0, 511))
		o.h(v);
	for (long v : each(DarkFacLut, 0, 0, 256))
		o.h(v);
	o.at = start + 512;
}

enum HnrPar {
	LnrShift, CnrLowThrdU, CnrLowThrdV, CnrLowGapU, CnrLowGapV, CnrAdjGain, CnrScale,
	FnrAcShift, AbsAmpShift, Lpf3Percent, Lpf3Offset, Lpf3Strength, BlendCnrAdjGain,
	SkinHueMin, SkinHueMax, SkinYMin, SkinYMax, SkinSatMinYMax, SkinSatMaxYMax,
	SkinSatMinYMin, SkinSatMaxYMin, SkinProbability, SkinPercent, SkinQRatio, HnrRadial,
};

/* The 22 configuration words, masked. The driver keeps the enables and faces. */
std::vector<uint32_t> hnrConfig(const Vec &p, const Vec &anchors)
{
	auto q = [](double x, long hi, long lo = 0) { return clampl(rnd(x), lo, hi); };
	auto v = [&](int name, long hi, long lo = 0) { return q(p[name], hi, lo); };
	auto u8q8 = [](double value) {
		long r = rnd(F(value * 256));
		return std::min<long>(255, static_cast<uint32_t>(r));
	};
	const long yMin = u8q8(p[SkinYMin]), yMax = u8q8(p[SkinYMax]), delta = yMax - yMin;
	long slopes[2] = { 0, 0 };
	if (delta > 0) {
		const double diff[2] = { F(p[SkinSatMinYMin] - p[SkinSatMinYMax]),
					 F(p[SkinSatMaxYMin] - p[SkinSatMaxYMax]) };
		for (int i = 0; i < 2; i++)
			slopes[i] = q(F(F(diff[i] / delta) * 256), 255);
	}
	const double probability = p[SkinProbability];
	const double step = F(F(F(100.0 - p[SkinPercent]) / F(200.0 * F(16.0 - probability))) * 256.0);

	std::vector<uint32_t> w;
	w.push_back(v(CnrLowGapV, 7) | (v(CnrLowThrdV, 127, -128) & 0xff) << 4 |
		    v(CnrLowGapU, 7) << 12 | (v(CnrLowThrdU, 127, -128) & 0xff) << 16);
	w.push_back(v(CnrScale, 15) | v(CnrAdjGain, 63) << 4);
	w.push_back(q(labs(rnd(F(p[SkinHueMax] * 256))), 255) |
		    q(labs(rnd(F(p[SkinHueMin] * 256))), 1023) << 8 | yMin << 20);
	w.push_back(yMax | q(step, 128) << 8 | q(F(p[SkinQRatio] * step), 128) << 16 |
		    q(probability, 15, 1) << 24);
	w.push_back(slopes[1] | slopes[0] << 8 | u8q8(p[SkinSatMaxYMax]) << 16 |
		    u8q8(p[SkinSatMinYMax]) << 24);

	long thr[7], gain[7];
	for (int i = 0; i < 7; i++) {
		double r = F(anchors[i] / anchors[6]);
		thr[i] = rnd(F(F(r * r) * 1024));
		gain[i] = rnd(F(p[HnrRadial + i] * 512));
	}
	for (int i = 0; i < 6; i++)
		w.push_back(clampl(gain[i], 0, 1023) | clampl(thr[i], 0, 1023) << 16);
	for (int i = 0; i < 6; i++) {
		long d = clampl(thr[i + 1] - thr[i], 0, 1023);
		long diff = clampl(gain[i + 1] - gain[i], -1023, 1023);
		if (!d)
			return {};
		long shift = diff ? clampl(static_cast<long>((log(d) + log(1023) - log(labs(diff))) /
							      log(2.)), 0, 15) : 0;
		long slope = ((labs(diff) << shift) / d) * (diff < 0 ? -1 : 1);
		w.push_back(shift | (slope & 0x7ff) << 16);
	}
	const long width = kWidth, height = kHeight;
	const long bx = clampl(-(width >> 1), -8192, 8191), by = clampl(-(height >> 1), -8192, 8191);
	const long radius = (width >> 1) * (width >> 1) + (height >> 1) * (height >> 1);
	long shift = 0;
	while (radius >> shift > 8191)
		shift++;
	w.push_back((by & 0x3fff) | (bx & 0x3fff) << 16);
	w.push_back(clampl(bx * bx + by * by, 0, 0x0fffffff));
	w.push_back(shift | clampl(4095 * 64 / (radius >> shift), 0, 127) << 8);
	w.push_back(v(Lpf3Offset, 255) | v(Lpf3Percent, 255) << 8 | v(Lpf3Strength, 5) << 16);
	w.push_back(v(BlendCnrAdjGain, 63) | v(AbsAmpShift, 3) << 8 | v(FnrAcShift, 3) << 12 |
		    v(LnrShift, 3) << 16);

	static const uint32_t masks[22] = {
		0x00ff7ff7, 0x3ff, 0x0ff3ffff, 0x0fffffff, 0xffffffff,
		0x03ff03ff, 0x03ff03ff, 0x03ff03ff, 0x03ff03ff, 0x03ff03ff, 0x03ff03ff,
		0x07ff000f, 0x07ff000f, 0x07ff000f, 0x07ff000f, 0x07ff000f, 0x07ff000f,
		0x3fff3fff, 0x0fffffff, 0x00007f0f, 0x0007ffff, 0x0003333f,
	};
	for (int i = 0; i < 22; i++)
		w[i] &= masks[i];
	return w;
}

bool parse(std::istream &in, Node &node, int depth)
{
	std::string kind;
	size_t n;
	if (depth > 4 || !(in >> kind >> n) || n > 4096)
		return false;
	if (kind == "L") {
		node.values.resize(n);
		for (double &v : node.values)
			if (!(in >> v) || !std::isfinite(v))
				return false;
		return true;
	}
	if (kind != "T" || !n || n > 64)
		return false;
	node.edges.resize(n);
	for (auto &e : node.edges)
		if (!(in >> e.lo >> e.hi) || !parse(in, e.child, depth + 1))
			return false;
	return true;
}

/* Every table: its trigger depth and leaf size. */
struct Shape {
	const char *name;
	int depth;
	size_t leaf;
};
const Shape kShapes[] = {
	{ "static", 0, 84 }, { "lin", 2, 68 }, { "bls", 2, 5 }, { "gamma", 0, 195 },
	{ "reserve", 0, 4 }, { "abf", 3, 215 }, { "abf_anchors", 0, 5 },
	{ "abf_widths", 0, 42 }, { "pdpc", 2, 12 }, { "gic", 1, 69 }, { "hnr_lut", 2, 135 },
	{ "hnr_gain", 2, 58 }, { "hnr_par", 2, 31 }, { "hnr_anchors", 0, 7 },
};

bool shaped(const Node &n, int depth, size_t leaf)
{
	if (!depth)
		return n.edges.empty() && n.values.size() == leaf;
	if (n.edges.empty())
		return false;
	for (const auto &e : n.edges)
		if (!shaped(e.child, depth - 1, leaf))
			return false;
	return true;
}

} /* namespace */

bool BpsParams::load(const std::string &path)
{
	std::ifstream in(path);
	std::string magic, name;
	int version;
	std::map<std::string, Node> tables;

	tables_.clear();
	if (!(in >> magic >> version) || magic != "camss-bps-tuning" || version != 1)
		return false;
	while (in >> name)
		if (!parse(in, tables[name], 0))
			return false;
	for (const Shape &s : kShapes)
		if (!tables.count(s.name) || !shaped(tables[s.name], s.depth, s.leaf))
			return false;
	tables_ = std::move(tables);
	return true;
}

std::vector<uint8_t> BpsParams::payload(const BpsShot &s) const
{
	for (double v : { s.gain, s.cct, s.digitalGain, s.wb[0], s.wb[1], s.wb[2] })
		if (!std::isfinite(v) || v <= 0 || v > 65535)
			return {};
	if (tables_.empty() || s.gain < 1 || s.gain > 511.875 || s.cct < 1)
		return {};
	if (!s.shading.empty() && s.shading.size() != kShadingGains)
		return {};

	auto table = [&](const char *name) -> const Node & { return tables_.at(name); };
	Out o(kBpsParamsSize);
	/* The BLOCKS control: all, the shading only with a mesh */
	o.w(s.shading.empty() ? 0x3fff & ~(1 << 7) : 0x3fff);

	const double gainCct[2] = { s.gain, s.cct };
	const Vec lin = select(table("lin"), gainCct, linBlend);

	Vec black = select(table("bls"), gainCct, blend);
	for (double &v : black)
		v = F(v);
	const long rounded = up(black[0]);
	const long blsScale = black[0] == 16384 ? 2048
			      : rounded == 16384 ? 65535
			      : static_cast<long>(std::min(131071., trunc(F(F(16384 / F(16384 - rounded)) * 2048)))) & 0xffff;
	const long offset = std::min(16383L, rounded);

	/* WB13 */
	for (double g : s.wb) {
		const double v = F(F(g) * 1024);
		const long n = v >= 32767.5 ? 32767 : up(v);
		if (!n)
			return {};
		o.h(n);
	}
	o.h(0);

	/* Demux13 */
	const Vec &reserve = table("reserve").values;
	double gains[4], top = 0;
	for (int i = 0; i < 4; i++) {
		const double stretch = 16383 / (16383 - lin[17 * i]);
		gains[i] = F(F(F(s.digitalGain) * F(stretch)) * F(reserve[(i + 3) % 4]));
		top = std::max(top, gains[i]);
	}
	const double limit = 0x1.fffbe8p+4;
	const double scale = top > limit ? F(limit / top) : 1.0;
	o.h(std::min(4095L, offset));
	for (double g : gains) {
		const long q = up(F(F(g * scale) * 1024));
		if (q <= 0 || q > 32767)
			return {};
		o.h(q);
	}
	o.h(0);

	/* demosaic36, cc13, cst12: no per-shot control */
	for (double v : table("static").values)
		o.b(static_cast<long>(v));

	/* Linearization34 */
	auto q14 = [](double v) { return clampl(rnd(v), 0, 16383); };
	for (int c = 0; c < 4; c++)
		for (int i = 0; i < 8; i++)
			o.h(q14(lin[17 * c + i]));
	for (int c = 0; c < 4; c++)
		for (int i = 0; i < 9; i++)
			o.h(q14(lin[17 * c + 8 + i]));
	for (int c = 0; c < 4; c++) {
		const double *knee = &lin[17 * c], *base = knee + 8;
		double slope[9];
		slope[0] = knee[0] == 0 ? 0.0 : (base[1] - base[0]) / knee[0];
		for (int i = 1; i < 8; i++) {
			const double w = knee[i] - knee[i - 1];
			slope[i] = w == 0 ? 0.0 : F((base[i + 1] - base[i]) / w);
		}
		slope[8] = knee[7] < 16383 ? F((16383 - base[8]) / (16383 - knee[7])) : 0.0;
		for (double v : slope)
			o.h(q14(F(v * 4096)));
	}

	/* Gamma16: G, B, R tables, one curve for every light */
	const Vec &gamma = table("gamma").values;
	for (int c = 0; c < 3; c++) {
		long q[65];
		for (int i = 0; i < 65; i++)
			q[i] = std::min(static_cast<long>(gamma[c * 65 + i] + 0.5), i < 64 ? 1023L : 1024L);
		for (int i = 0; i < 64; i++)
			o.h(q[i]);
		o.h(q[63] + clampl(q[64] - q[63], -512, 511));
	}
	o.h(0);

	/* LSC34: the nodes of the VFE's mesh at full size are those of the BPS */
	for (size_t i = 0; i < kShadingGains; i++)
		o.h(s.shading.empty() ? 1024 : clampl(up(F(s.shading[i] * 1024.0)), 1024, 8191));

	/* BLS12 */
	o.h(offset);
	o.h(0);
	o.w(blsScale);
	for (int i = 1; i < 5; i++)
		o.h(std::min(16383L, static_cast<long>(black[i])));

	/* GTM10: no curve. Stock's follows an ADRC gain, which this path does not have. */
	for (int i = 0; i < 64; i++)
		o.w(4096);
	for (int i = 0; i < 64; i++)
		o.w(0);

	/* ABF40 */
	const double abfKey[3] = { 1.0, 1.0, F(s.gain) };
	const double drcGain[2] = { 1.0, F(s.gain) };
	abf40(o, select(table("abf"), abfKey, abfBlend), table("abf_anchors").values,
	      table("abf_widths").values, s.wb.data());

	/* PDPC20: v0, v1, v4..v8, v11, cross */
	const Vec pdpc = select(table("pdpc"), drcGain, blend);
	const struct { int index; long max; } pd[] = {
		{ 0, 255 }, { 1, 255 }, { 4, 16383 }, { 5, 16383 }, { 6, 16383 },
		{ 7, 16383 }, { 8, 16383 }, { 11, 16383 },
	};
	for (const auto &f : pd) {
		long v = clampl(up(pdpc[f.index]), 0, f.max);
		o.h(f.index == 8 ? v & 0x3fff : v);
	}
	o.h(static_cast<long>(pdpc[10]));
	o.h(0);
	/* One exposure: ratio Q10, reciprocal Q8. Then the white balance ratios. */
	o.h(1024);
	o.h(256);
	const double r = s.wb[0], g = s.wb[1], b = s.wb[2];
	for (double v : { r / g, b / g, g / r, g / b })
		o.w(std::max(0x80L, static_cast<long>(std::min(v * 4096 + .5, 131071.0))));

	/* GIC30 */
	const double gain = F(s.gain);
	const Vec gic = select(table("gic"), &gain, blend);
	auto gq = [&](double x, long hi) { return clampl(up(F(x)), 0, hi); };
	o.h(gq(F(gic[66] * 256), 256));
	o.h(gq(F(gic[65] * 64), 1023));
	o.h(clampl(up(gic[67]), 0, 16383));
	o.h(clampl(up(F(gic[68] * 256)), 0, 256));
	for (int i = 0; i < 65; i++)
		o.h(up(F(std::min(i == 64 ? 512. : 511., std::max(0., gic[i])) * 4)));
	o.h(0);

	/* HNR10 */
	const Vec par = select(table("hnr_par"), drcGain, blend);
	const std::vector<uint32_t> config = hnrConfig(par, table("hnr_anchors").values);
	if (config.empty())
		return {};
	for (uint32_t w : config)
		o.w(w);
	const Vec lut = select(table("hnr_lut"), drcGain, blend);
	/* lnr, fnr_gain, fnr_clamp, fnr_ac, blend_lnr, blend_snr, snr */
	auto put = [&](const Vec &v, size_t at, size_t n, long max, long subtract) {
		for (size_t i = at; i < at + n; i++)
			o.b(clampl(up(v[i]) - subtract, 0, max));
	};
	put(lut, 0, 33, 63, 0);
	put(lut, 33, 17, 63, 0);
	put(lut, 50, 17, 255, 0);
	put(lut, 67, 17, 63, 0);
	put(lut, 118, 17, 31, 1);
	put(lut, 84, 17, 255, 0);
	put(lut, 101, 17, 31, 1);
	const Vec hnrGain = select(table("hnr_gain"), drcGain, blend);
	put(hnrGain, 0, 33, 255, 0);
	put(hnrGain, 33, 25, 63, 0);
	/* smoothing and padding */
	for (int i = 0; i < 3; i++)
		o.b(0);

	return o.at == kBpsParamsSize ? o.data : std::vector<uint8_t>{};
}

} /* namespace camss */

} /* namespace libcamera */
