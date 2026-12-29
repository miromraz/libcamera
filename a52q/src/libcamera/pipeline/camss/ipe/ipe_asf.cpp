/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * IPE ASF30: sharpness (1, 1), DRC gain 1, no
 * effects or faces. Port of linux-a52q cameras/ipe/modules/ipe_asf30.py
 * from_tuning()/pack() and the cameras/ipe/wip/camss_asf_*.py it calls.
 */

#include <algorithm>
#include <cmath>

#include "ipe_modules.h"

namespace libcamera::camssipe {

namespace {

double f32(double v)
{
	return static_cast<float>(v);
}

/* ARM VCVTA.S32.F32: nearest, ties away from zero, saturating. */
int32_t roundI32(double v)
{
	if (!std::isfinite(v))
		throw std::runtime_error("ASF30: non-finite value");
	return static_cast<int32_t>(std::clamp(std::round(v), -2147483648.0, 2147483647.0));
}

/* Finite value in low..high, narrowed to f32. */
double bounded(double v, double low, double high)
{
	if (!(v >= low && v <= high))
		throw std::runtime_error("ASF30: tuning value outside supported domain");
	return f32(v);
}

/* camss_ccm._blend() for one value. */
double blend(double a, double b, double ratio)
{
	if (ratio == 0)
		return a;
	if (ratio == 1)
		return b;
	const double x = f32(a), y = f32(b);
	const double ix = std::trunc(x), iy = std::trunc(y);
	const double fx = f32(x - f32(ix)), fy = f32(y - f32(iy));
	const double scaled = fx * 1000000.0;
	const double fraction = f32(f32(scaled + (fy * 1000000.0 - scaled) * ratio) / 1000000.0);
	const double integer = f32(ix + f32(iy - ix) * ratio);
	return f32(fraction + integer);
}

/* Payload: 12 curves of 64, contrast/chroma 2x32, skin 2x17, 84 scalars. */
constexpr unsigned int kCurves = 768;
constexpr unsigned int kContrast = kCurves;
constexpr unsigned int kChroma = kContrast + 64;
constexpr unsigned int kSkin = kChroma + 64;
constexpr unsigned int kScalars = kSkin + 34;
/* Parsed-region byte offsets of the scalars: start, words. */
constexpr std::array<std::array<unsigned int, 2>, 7> kScalarRuns{ {
	{ 0, 26 }, { 1640, 10 }, { 1680, 18 }, { 3288, 5 },
	{ 3308, 8 }, { 3340, 15 }, { 4048, 2 },
} };

unsigned int scalarIndex(unsigned int offset)
{
	unsigned int at = kScalars;
	for (const auto &[start, words] : kScalarRuns) {
		if (offset >= start && offset < start + 4 * words)
			return at + (offset - start) / 4;
		at += words;
	}
	throw std::runtime_error("ASF30: unknown scalar");
}

std::vector<double> leafPayload(const Tree &row)
{
	std::vector<double> out;
	auto curves = [&](const Tree &list, size_t count, size_t length) {
		if (list.size() != count)
			throw std::runtime_error("ASF30: incomplete leaf curves");
		for (const Tree &curve : list) {
			if (curve.size() != length)
				throw std::runtime_error("ASF30: incomplete leaf curves");
			for (const Tree &v : curve) {
				if (!std::isfinite(v.num()))
					throw std::runtime_error("ASF30: non-finite leaf curve");
				out.push_back(v.num());
			}
		}
	};
	curves(row["curves"], 4, 64);
	curves(row["activity"], 2, 64);
	curves(row["soft_threshold"], 2, 64);
	curves(row["gain_weight"], 2, 64);
	curves(row["weight_modulation"], 2, 64);
	const Tree &tail = row["tail"];
	curves(tail["contrast"], 2, 32);
	curves(tail["chroma"], 2, 32);
	curves(tail["skin"], 2, 17);

	const Tree &scalars = row["scalars"];
	for (const auto &[start, words] : kScalarRuns)
		for (unsigned int i = 0; i < words; i++) {
			const double v = scalars[std::to_string(start + 4 * i)].num();
			if (!std::isfinite(v))
				throw std::runtime_error("ASF30: non-finite scalar");
			out.push_back(v);
		}
	return out;
}

/* camss_asf_selection.select_asf30(): scale, DRC, HDR, AEC. */
struct Selection {
	const Tree &regions;
	std::array<double, 4> triggers;
	unsigned int hdr, axis;

	std::vector<double> visit(const Tree &nodes, unsigned int level) const
	{
		const size_t count = nodes.size();
		if (count < 1 || count > 20)
			throw std::runtime_error("ASF30: bad tuning siblings");
		std::vector<std::array<double, 2>> ranges;
		for (const Tree &node : nodes) {
			const Tree &interval = level < 2 ? node["interval"]
				: node["intervals"][static_cast<size_t>(level == 2 ? hdr : axis)];
			if (interval.size() != 2)
				throw std::runtime_error("ASF30: invalid trigger interval");
			const double low = interval[0].num(), high = interval[1].num();
			if (!std::isfinite(low) || !std::isfinite(high) || low > high ||
			    (!ranges.empty() && ranges.back()[1] > low))
				throw std::runtime_error("ASF30: invalid trigger interval");
			ranges.push_back({ low, high });
		}

		const double value = triggers[level];
		size_t left = 0, right = 0;
		double ratio = 0;
		for (size_t i = 0; i < count; i++) {
			const double end = f32(ranges[i][1]);
			left = right = i;
			if (value <= end || i == count - 1)
				break;
			const double start = f32(ranges[i + 1][0]);
			if (value < start) {
				right = i + 1;
				ratio = f32((value - end) / (start - end));
				break;
			}
		}

		auto descend = [&](size_t i) {
			if (level < 3)
				return visit(nodes[i]["children"], level + 1);
			const double leaf = nodes[i]["leaf"].num();
			if (!(leaf >= 0 && leaf < regions.size()))
				throw std::runtime_error("ASF30: invalid leaf");
			return leafPayload(regions[static_cast<size_t>(leaf)]);
		};
		std::vector<double> a = descend(left);
		if (left == right)
			return a;
		const std::vector<double> b = descend(right);
		std::vector<double> out(a.size());
		for (size_t i = 0; i < a.size(); i++)
			out[i] = blend(a[i], b[i], ratio);
		/* Filter coefficients and norm enables are not interpolated. */
		if (ratio > 0 && ratio < 1) {
			for (unsigned int o = 0; o < 104; o += 4)
				out[scalarIndex(o)] = a[scalarIndex(o)];
			for (unsigned int o = 1680; o < 1752; o += 4)
				out[scalarIndex(o)] = a[scalarIndex(o)];
			for (unsigned int o : { 1664, 3304 })
				out[scalarIndex(o)] = a[scalarIndex(o)];
		}
		return out;
	}
};

using Bytes = std::vector<uint32_t>;

/*
 * A 64 or 32 knot curve expanded by \a steps interpolated entries per knot
 * (the last knot repeats), each mapped by \a quantize.
 */
template<typename F>
Bytes expand(const double *curve, unsigned int knots, unsigned int steps, F quantize)
{
	Bytes out;
	for (unsigned int i = 0; i < knots; i++)
		for (unsigned int s = 0; s < steps; s++) {
			const double v = i == knots - 1 ? curve[i]
				: blend(curve[i], curve[i + 1], s * (1.0 / steps));
			out.push_back(quantize(v));
		}
	return out;
}

void checkRange(const std::vector<double> &p, unsigned int first, unsigned int count, double max)
{
	for (unsigned int i = first; i < first + count; i++)
		bounded(p[i], 0, max);
}

/* camss_asf.py, camss_asf_lanes.py, camss_asf_weights.py, camss_asf_tail.py */
void tables(const std::vector<double> &p, std::array<Bytes, 9> &out)
{
	checkRange(p, 0, 256, 64);	/* gains */
	checkRange(p, 256, 128, 1);	/* activity */
	checkRange(p, 384, 128, 1024);	/* soft threshold */
	checkRange(p, 512, 128, 1024);	/* gain weight */
	checkRange(p, 640, 128, 1);	/* modulation */
	checkRange(p, kContrast, kScalars - kContrast, 1);

	/* The knots are narrowed to f32 before interpolation. */
	std::vector<double> c;
	for (unsigned int i = 0; i < kScalars; i++)
		c.push_back(f32(p[i]));

	auto byte = [](double v) { return static_cast<uint32_t>(std::clamp(roundI32(v), 0, 255)); };
	/* Q5, rounded before the (unity) sharpness scaling. */
	auto gain = [](double v) {
		return static_cast<uint32_t>(std::clamp(f32(roundI32(f32(v * 32.0))), 0.0, 255.0));
	};
	auto q8 = [&](double v) { return byte(f32(v * 256.0)); };
	auto q8Inverted = [&](double v) { return 255 - q8(v); };
	auto soft = [&](double v) { return byte(f32(v)); };
	auto tail = [](double v) {
		return static_cast<uint32_t>(std::clamp(256 - roundI32(f32(v * 256.0)), 0, 255));
	};
	auto lane = [&](unsigned int curve, auto quantize) {
		return expand(&c[64 * curve], 64, 4, quantize);
	};

	for (unsigned int layer = 0; layer < 2; layer++) {
		const Bytes positive = lane(2 * layer, gain);
		const Bytes negative = lane(2 * layer + 1, gain);
		const Bytes activity = lane(4 + layer, q8Inverted);
		const Bytes threshold = lane(6 + layer, soft);
		Bytes &words = out[3 * layer];
		for (unsigned int i = 0; i < 256; i++)
			words.push_back(threshold[i] | negative[i] << 8 |
					positive[i] << 16 | activity[i] << 24);
		out[3 * layer + 1] = lane(8 + layer, q8Inverted);
		out[3 * layer + 2] = lane(10 + layer, q8);
	}

	/* Selector 7 chroma, 8 contrast: negative | positive << 8. */
	const unsigned int first[2] = { kChroma, kContrast };
	for (unsigned int t = 0; t < 2; t++) {
		const Bytes negative = expand(&c[first[t]], 32, 8, tail);
		const Bytes positive = expand(&c[first[t] + 32], 32, 8, tail);
		for (unsigned int i = 0; i < 256; i++)
			out[6 + t].push_back(negative[i] | positive[i] << 8);
	}
	for (unsigned int i = 0; i < 17; i++)
		out[8].push_back(tail(c[kSkin + i]) | tail(c[kSkin + 17 + i]) << 8);
}

/* Encoded fields by byte offset in the 4444-byte unpacked structure. */
using Fields = std::array<uint32_t, 4444>;

/* camss_asf_scalar.scalar_fields() + camss_asf_register_seed.py */
void scalarFields(const std::vector<double> &p, const Tree &appended, Fields &u)
{
	auto value = [&](unsigned int offset) {
		return bounded(p[scalarIndex(offset)], -1e6, 1e6);
	};
	for (unsigned int o = 3384; o < 3400; o += 4)
		bounded(value(o), 0, 1e6);
	const std::array<std::array<double, 2>, 4> seeds{ {
		{ 25, 8191 }, { 1, 255 }, { 1024, 65535 }, { 1024, 1023 },
	} };
	for (unsigned int i = 0; i < 4; i++)
		u[4360 + 4 * i] = std::min<int32_t>(seeds[i][1],
						    roundI32(f32(value(3384 + 4 * i) * seeds[i][0])));

	/* source, destination, coefficients; widths 10x8,11,12 or 8x4,9,10 */
	const std::array<std::array<unsigned int, 3>, 6> filters{ {
		{ 40, 22, 10 }, { 0, 42, 10 }, { 80, 62, 6 },
		{ 1704, 74, 6 }, { 1680, 86, 6 }, { 1728, 98, 6 },
	} };
	for (const auto &[source, destination, count] : filters)
		for (unsigned int i = 0; i < count; i++) {
			const unsigned int bits = count == 10 ? (i < 8 ? 10 : i + 3)
							      : (i < 4 ? 8 : i + 5);
			const unsigned int to = destination + 2 * i;
			int32_t v = static_cast<int32_t>(value(source + 4 * i));
			/* The scalar tail clamps the s32, the vectors narrow to s16 first. */
			if (to != 38 && to != 40 && to != 106 && to != 108)
				v = static_cast<int16_t>(static_cast<uint32_t>(v) & 0xffff);
			v = std::clamp(v, -(1 << (bits - 1)), (1 << (bits - 1)) - 1);
			u[to] = static_cast<uint32_t>(v) & ((1u << bits) - 1);
		}

	const std::array<std::array<unsigned int, 2>, 4> limits{ {
		{ 1648, 110 }, { 1652, 112 }, { 3288, 114 }, { 3292, 116 },
	} };
	for (const auto &[source, destination] : limits)
		u[destination] = static_cast<uint32_t>(std::clamp(roundI32(value(source)), -256, 255)) & 511;
	u[122] = std::clamp(static_cast<int32_t>(value(1664)), 0, 1);
	u[123] = std::clamp(static_cast<int32_t>(value(3304)), 0, 1);
	auto quantize = [&](unsigned int source, unsigned int destination, double scale, int32_t max) {
		u[destination] = std::clamp(roundI32(f32(value(source) * scale)), 0, max);
	};
	quantize(1660, 118, 1, 255);
	quantize(3300, 119, 1, 255);
	quantize(1656, 120, 64, 255);
	quantize(3296, 121, 64, 255);
	quantize(1640, 124, 1, 255);
	quantize(1644, 3197, 32, 255);
	quantize(1672, 3199, 16, 15);
	quantize(1668, 3198, 16, 15);
	u[1] = roundI32(f32(std::clamp(f32(value(1676) / 100.0), 0.0, 1.0) * 16.0));
	/* No effects: u2..u4 stay zero, the nonzero pattern is unity. */
	for (unsigned int i = 0; i < 8; i++)
		u[6 + 2 * i] = 1;

	auto control = [&](const char *offset) {
		const double v = appended[offset].num();
		if (!(v >= 0 && v <= 4294967295.0))
			throw std::runtime_error("ASF30: control outside unsigned width");
		return static_cast<uint32_t>(v);
	};
	u[0] = control("4060") & 255;
	u[4356] = control("4064") & 255;
	u[4355] = control("4068") & 255;
	u[4352] = control("4096") != 0;
	u[4353] = control("4100") != 0;
	u[3254] = control("4104") != 0;
	u[4354] = control("4108") != 0;
	u[4440] = std::clamp(static_cast<int32_t>(control("4088")), 0, 1);
	u[4357] = std::clamp(static_cast<int32_t>(control("4092")), 0, 1);
}

/* camss_asf_geometry.radial_fields() for a centred image. */
void radialFields(const std::vector<double> &p, const Tree &anchors, const Picture &picture,
		  Fields &u)
{
	const int x = -static_cast<int>(picture.width / 2);
	const int y = -static_cast<int>(picture.height / 2);
	const int area = x * x + y * y;

	if (anchors.size() != 4)
		throw std::runtime_error("ASF30: needs four radial anchors");
	int exponent;
	std::frexp(area, &exponent);
	const int shift = std::max(0, exponent - 12);
	std::array<int32_t, 4> knots;
	for (int i = 0; i < 4; i++) {
		const double v = bounded(anchors[i].num(), 0, 1);
		knots[i] = static_cast<int32_t>(std::floor(f32(f32(v * f32(area)) / f32(1 << shift))));
		if (i && knots[i] <= knots[i - 1])
			throw std::runtime_error("ASF30: radial anchors collapse");
	}
	for (unsigned int i = 0; i < 3; i++)
		u[3200 + 4 * i] = knots[i];
	u[3212] = shift;
	u[3242] = 64;

	for (unsigned int layer = 0; layer < 2; layer++) {
		std::array<double, 4> curve;
		for (unsigned int i = 0; i < 4; i++)
			curve[i] = std::min(2047.0 / 256, bounded(p[scalarIndex(3308 + 16 * layer + 4 * i)], 0, 64));
		for (unsigned int i = 0; i < 3; i++) {
			u[(layer ? 3232 : 3220) + 2 * i] = roundI32(f32(curve[i] * 256.0));
			const double slope = f32(f32(curve[i + 1] - curve[i]) /
						 f32(knots[i + 1] - knots[i]));
			if (std::fabs(slope) >= 4)
				throw std::runtime_error("ASF30: radial slope outside domain");
			double fraction = std::fabs(std::frexp(slope, &exponent));
			if (std::ceil(fraction * 2048.0) >= 2048) {
				fraction = 0.5;
				exponent++;
			}
			int32_t coefficient = static_cast<int32_t>(std::ceil(fraction * 2048.0));
			if (slope < 0)
				coefficient = -coefficient;
			const int slopeShift = std::max(0, 2 - exponent);
			if (slopeShift > 31)
				throw std::runtime_error("ASF30: radial slope shift outside domain");
			u[(layer ? 3226 : 3214) + 2 * i] = static_cast<uint32_t>(coefficient) & 0xfff;
			u[(layer ? 3248 : 3251) + i] = slopeShift;
		}
	}
}

/* camss_asf_geometry.skin_fields() and the checks of face_fields(). */
void skinFields(const std::vector<double> &p, Fields &u)
{
	std::array<double, 11> v; /* scalars 3340..3380 */
	for (unsigned int i = 0; i < 11; i++)
		v[i] = bounded(p[scalarIndex(3340 + 4 * i)], i < 2 ? -100 : 0, 100);
	auto at = [&](unsigned int offset) { return v[(offset - 3340) / 4]; };

	if (at(3372) >= 16)
		throw std::runtime_error("ASF30: skin denominator requires core < 16");
	std::array<int32_t, 4> q;
	for (unsigned int i = 0; i < 4; i++)
		u[3264 + 4 * i] = q[i] = std::min(255, roundI32(f32(at(3348 + 4 * i) * 256.0)));
	u[3256] = std::min<int64_t>(1023, std::abs(static_cast<int64_t>(roundI32(f32(at(3340) * 256.0)))));
	u[3260] = std::min<int64_t>(255, std::abs(static_cast<int64_t>(roundI32(f32(at(3344) * 256.0)))));
	u[3288] = std::clamp(roundI32(at(3372)), 1, 15);
	if (q[1] > q[0]) {
		const double denominator = f32(q[1] - q[0]);
		auto slope = [&](unsigned int a, unsigned int b) {
			const int32_t r = roundI32(f32(f32(f32(at(b) - at(a)) / denominator) * 256.0));
			return std::min(255u, static_cast<uint32_t>(r));
		};
		u[3280] = slope(3356, 3364);
		u[3284] = slope(3360, 3368);
	}
	const double factor = f32(f32(f32(100.0 - at(3376)) /
				      f32(f32(16.0 - at(3372)) * 200.0)) * 256.0);
	u[3290] = std::clamp(roundI32(factor), 0, 128);
	u[3292] = std::clamp(roundI32(f32(at(3380) * factor)), 0, 128);

	/* No faces: all face fields are zero. */
	bounded(p[scalarIndex(4048)], 0, 64);
	bounded(p[scalarIndex(4052)], 0, 64);
}

/* camss_asf_registers.py and camss_asf_register_layers.py */
void packRegisters(const Fields &u, Asf30 &res)
{
	auto &r = res.regs;
	r[0] = u[118] << 23 | u[112] | u[110] << 12;
	r[1] = u[119] << 23 | u[116] | u[114] << 12;
	r[2] = u[122] | u[120] << 2 | u[123] << 16 | u[121] << 18;
	r[3] = u[124] | u[3197] << 10 | u[3199] << 20 | u[3198] << 26;
	r[4] = 0;
	for (unsigned int i = 0; i < 8; i++)
		r[4] |= u[6 + 2 * i] << (2 * i);

	unsigned int n = 5;
	/* Pairs at consecutive operands, in the low and high half. */
	auto pairs = [&](unsigned int first, unsigned int count) {
		for (unsigned int i = 0; i < count; i++)
			r[n++] = u[first + 4 * i] | u[first + 4 * i + 2] << 16;
	};
	pairs(42, 5);
	pairs(22, 5);
	pairs(62, 3);
	pairs(86, 3);
	pairs(74, 3);
	pairs(98, 3);
	for (unsigned int o : { 3200, 3204, 3208 })
		r[n++] = u[o];
	r[n++] = u[3242] << 8 | u[3212];
	for (unsigned int o : { 3220, 3222, 3224, 3214, 3216, 3218, 3251, 3252, 3253,
				3232, 3234, 3236, 3226, 3228, 3230, 3248, 3249, 3250 })
		r[n++] = u[o];
	r[n++] = u[4360] | u[4364] << 16;
	r[n++] = u[4368] | u[4372] << 18;
	r[n++] = u[3260] | u[3256] << 9 | u[3264] << 20;
	r[n++] = u[3268] | u[3288] << 27 | u[3292] << 18 | u[3290] << 9;
	r[n++] = u[3276] << 16 | u[3272] << 24 | u[3284] | u[3280] << 8;
	r[n++] = u[4440] | u[4394] << 4;
	for (unsigned int i = 0; i < 5; i++) {
		const unsigned int k = 2 * i;
		r[n++] = u[4374 + k] | u[4384 + k] << 16;
		r[n++] = u[4396 + k] << 6 | u[4416 + k] | u[4406 + k] << 22 | u[4426 + k] << 16;
	}

	const unsigned int firmware[13] = { 0, 2, 3, 4352, 4353, 4354, 4355,
					    4357, 4356, 3254, 4, 1, 4438 };
	for (unsigned int i = 0; i < 13; i++)
		res.iq[i] = u[firmware[i]];
}

} /* namespace */

Asf30 asf30(const Tree &entry, double gain, double lux, double drc, const Picture &picture)
{
	if (!(gain > 0 && gain <= 65535) || !(lux >= 0 && lux <= 65535))
		throw std::runtime_error("ASF30: triggers outside domain");
	const std::string &control = entry["aec_exp_control"].str();
	const double hdr = entry["hdr_control_raw"].num();
	if ((control != "lux_index" && control != "real_gain") ||
	    (hdr != 0 && hdr != 1 && hdr != 2))
		throw std::runtime_error("ASF30: unsupported trigger controls");
	const unsigned int axis = control == "real_gain";

	/* total_scale_ratio and hdr_aec are 1. */
	const Selection selection{ entry["regions"],
				   { 1.0, f32(drc), 1.0, f32(axis ? gain : lux) },
				   static_cast<unsigned int>(hdr), axis };
	const std::vector<double> p = selection.visit(entry["tree"], 0);

	Asf30 res;
	tables(p, res.tables);

	Fields u{};
	scalarFields(p, entry["appended_raw"], u);
	radialFields(p, entry["radial_anchors"], picture, u);
	skinFields(p, u);
	packRegisters(u, res);
	return res;
}

} /* namespace libcamera::camssipe */
