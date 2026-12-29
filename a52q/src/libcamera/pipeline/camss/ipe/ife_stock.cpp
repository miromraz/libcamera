/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "ife_stock.h"

#include <algorithm>
#include <cmath>

#include "ipe_colour.h"
#include "ipe_math.h"

namespace libcamera::camssipe {

namespace {

constexpr float kMax = 16383.0f;

long rounded(double v, long high)
{
	return std::clamp<double>(std::floor(v + 0.5), 0, high);
}

/* camss_stock_black.bls12(): offset and thresholds R, Gr, Gb, B */
camss::BlsParams bls12(const Values &region)
{
	const long offset = std::floor(region.at(0) + 0.5);
	long scale;
	if (region[0] == 16384)
		scale = 2048;
	else if (offset == 16384)
		scale = 65535;
	else
		scale = std::min<long>(131071, f32(static_cast<double>(f32(16384.0 / f32(16384 - offset))) *
						   2048)) & 0xffff;

	auto threshold = [&](size_t i) {
		return static_cast<uint16_t>(std::min<long>(16383, region.at(i)));
	};
	return { static_cast<uint16_t>(std::min<long>(16383, offset)), static_cast<uint32_t>(scale),
		 { threshold(1), threshold(4), threshold(2), threshold(3) } };
}

/* camss_stock_linear.evaluate() of one curve, 8 knees then 9 bases */
float evaluate(const double *knee, const double *base, float x)
{
	float xi, xn, yi, yn;
	if (x < knee[0]) {
		xi = 0, xn = knee[0], yi = base[0], yn = base[1];
	} else if (x >= knee[7]) {
		xi = knee[7], xn = kMax, yi = base[8], yn = kMax;
	} else {
		size_t i = 0;
		while (!(knee[i] <= x && x < knee[i + 1]))
			i++;
		xi = knee[i], xn = knee[i + 1], yi = base[i + 1], yn = base[i + 2];
	}
	if (xn == xi)
		return kMax;
	return yi + (x - xi) * (yn - yi) / (xn - xi);
}

/* camss_stock_linear.interpolate(): regions of 4 curves in R, Gr, Gb, B order */
Values blendCurves(const Values &a, const Values &b, float ratio)
{
	require(a.size() == 68 && b.size() == 68, "IFE: linearization region");
	if (ratio == 0)
		return a;
	if (ratio == 1)
		return b;

	Values out;
	for (size_t c = 0; c < 68; c += 17) {
		const double *ak = &a[c], *bk = &b[c];
		const Values knee = blend({ ak, ak + 8 }, { bk, bk + 8 }, ratio);
		Values base{ 0.0 };
		for (double x : knee) {
			const double y = blend({ evaluate(ak, ak + 8, x) },
					       { evaluate(bk, bk + 8, x) }, ratio)[0];
			base.push_back(std::clamp<double>(y, 0, kMax));
		}
		if (knee[0] != base[1])
			base[1] = 0;
		out.insert(out.end(), knee.begin(), knee.end());
		out.insert(out.end(), base.begin(), base.end());
	}
	return out;
}

/* camss_stock_linear.parameters(), no pedestal */
camss::LinearizationParams linearization33(const Values &region)
{
	camss::LinearizationParams out;
	for (unsigned int c = 0; c < 4; c++) {
		const double *knee = &region[17 * c], *base = knee + 8;
		std::array<float, 9> slope;
		slope[0] = std::abs(knee[0]) < 1e-9 ? 1.0f : f32(base[1] - base[0]) / f32(knee[0]);
		for (unsigned int i = 1; i < 8; i++) {
			const float width = f32(knee[i] - knee[i - 1]);
			slope[i] = std::abs(width) < 1e-9 ? 0.0f : f32(base[i + 1] - base[i]) / width;
		}
		slope[8] = knee[7] < kMax ? f32(kMax - base[8]) / f32(kMax - knee[7]) : 0.0f;

		for (unsigned int i = 0; i < 8; i++)
			out.knee[c][i] = rounded(knee[i], 16383);
		for (unsigned int i = 0; i < 9; i++) {
			out.base[c][i] = rounded(base[i], 16383);
			out.slopeQ11[c][i] = rounded(slope[i] * 2048.0f, 16383);
		}
	}
	return out;
}

/* camss_stock_black.demux13() with the reserve gains of 1 */
camss::DemuxParams demux13(float digital, const Values &linear, unsigned int black)
{
	std::array<float, 4> gains;
	for (unsigned int c = 0; c < 4; c++)
		gains[c] = digital * f32(kMax / f32(kMax - linear[17 * c]));

	const float limit = 31.999f, highest = *std::max_element(gains.begin(), gains.end());
	camss::DemuxParams out = {};
	for (unsigned int c = 0; c < 4; c++) {
		if (highest > limit)
			gains[c] *= limit / highest;
		out.gainQ10[c] = rounded(gains[c] * 1024.0f, 32767);
	}
	out.blackOffset = std::min(4095u, black);
	return out;
}

/* camss_stock_bpc: hot, cold, same, fmax, fmin, bpc, bcc, threshold */
camss::BpcParams bpcbcc50(const Tree &rows, double gain, const std::array<double, 3> &wb,
			  unsigned int black)
{
	const Pair p = pairOf(rows, "gain", gain);
	const Values low = rows[p.a]["v"].nums(), high = rows[p.b]["v"].nums();
	Values v = blend(low, high, p.ratio);
	require(v.size() == 8, "IFE: BPC region");
	/* The flags are the lower region's, whatever the ratio but 1. */
	if (p.ratio != 1)
		std::copy_n(low.begin(), 3, v.begin());

	const float r = f32(wb[0]), g = f32(wb[1]), b = f32(wb[2]);
	require(r >= 1e-6f && g >= 1e-6f && b >= 1e-6f, "IFE: white balance");
	auto ratio = [](float x, float y) {
		return static_cast<uint32_t>(std::clamp<double>(rounded(x / y * 4096, 131071),
								128, 131071));
	};

	camss::BpcParams out = {};
	out.ratioQ12 = { ratio(r, g), ratio(b, g), ratio(g, r), ratio(g, b) };
	out.blackLevel = std::min(4095u, black);
	out.bpcOffset = rounded(v[5], 16383);
	out.bccOffset = rounded(v[6], 16383);
	out.threshold = rounded(v[7], 8191);
	out.hotDisabled = std::min(1.0, v[0]);
	out.coldDisabled = std::min(1.0, v[1]);
	out.sameChannel = std::min(1.0, v[2]);
	out.fmax = std::max(64L, rounded(v[3], 127));
	out.fmin = rounded(v[4], 64);
	return out;
}

/* camss_stock_abf: 99 values, see abf_registers() */
camss::AbfParams abf34(const Values &r, unsigned int black, const Values &size,
		       const Values &radii)
{
	require(r.size() == 99, "IFE: ABF region");
	camss::AbfParams out = {};

	std::array<long, 65> levels;
	for (unsigned int i = 0; i < 65; i++) {
		const double product = std::min(511.0, r[7 + i]) * r[98];
		levels[i] = rounded(product ? 8192.0 / product : 8192.0, 511);
	}
	for (unsigned int i = 0; i < 64; i++) {
		out.noiseBase[i] = levels[i];
		out.noiseDelta[i] = std::min(511L, std::labs(levels[i + 1] - levels[i]));
	}

	out.bx = std::clamp(-static_cast<long>(size.at(0)) / 2, -3120L, 3110L);
	out.by = std::clamp(-static_cast<long>(size.at(1)) / 2, -8192L, -5L);
	out.rSquareInit = std::min(0x4948900, out.bx * out.bx + out.by * out.by);
	while (out.rSquareShift < 15 && out.rSquareInit >> out.rSquareShift >= 8192)
		out.rSquareShift++;

	std::array<long, 5> anchors;
	for (unsigned int i = 0; i < 5; i++) {
		const float v = radii.at(i);
		anchors[i] = v * v * 4095.0f;
	}
	for (unsigned int c = 0; c < 2; c++) {
		for (unsigned int i = 0; i < 4; i++) {
			auto base = [&](unsigned int k) {
				return rounded(f32(r[88 + 5 * c + k] * 256.0), 255);
			};
			const long gap = std::clamp(anchors[i + 1] - anchors[i], 1L, 4095L);
			const long fall = std::clamp(base(i) - base(i + 1), 1L, 255L);
			const float bits = f32(std::log(gap)) + f32(std::log(255.0));
			const long shift = (bits - f32(std::log(fall))) / f32(std::log(2.0));
			out.radialBase[4 * c + i] = base(i);
			out.radialSlope[4 * c + i] = std::min(255L, (fall << shift) / gap);
			out.radialShift[4 * c + i] = std::min(15L, shift);
		}
	}
	for (unsigned int i = 0; i < 4; i++) {
		out.radialAnchor[i] = anchors[i];
		out.curveOffset[i] = rounded(r[78 + i], 64);
	}

	static constexpr std::array<double, 3> kLimit{ 4, 2, 1 };
	for (unsigned int i = 0; i < 6; i++)
		out.distance[i] = std::clamp(r[72 + i], i % 3 ? 0.0 : 1.0, kLimit[i % 3]);
	out.pixelMatch = { static_cast<uint8_t>(rounded(r[6], 4)),
			   static_cast<uint8_t>(rounded(r[5], 4)) };
	out.crossPlane = 1;

	const float high = r[83] == r[82] ? f32(r[82] + 1.0) : f32(r[83]);
	const long gap = rounded(f32(high - r[82]), 1023);
	const long preserve = rounded(f32(r[84] * 256.0), 256);
	const long delta = rounded(f32(r[86] * 256.0), 256) - preserve;
	/* A gap of 0 has no slope; the driver refuses it. */
	require(gap, "IFE: ABF noise anchors");
	long shift = 10;
	while (shift && std::labs((delta * (1L << shift)) / gap) > 256)
		shift--;
	const double quotient = f32(static_cast<double>(delta * (1L << shift)) / gap);
	const double slope = quotient >= 0 ? std::floor(quotient + 0.5) : std::ceil(quotient - 0.5);
	out.noiseAnchor = rounded(r[82], 1023);
	out.noiseGap = gap;
	for (unsigned int c = 0; c < 2; c++) {
		out.noiseLo[c] = preserve;
		out.noiseSlope[c] = std::clamp(slope, -256.0, 256.0);
		out.noiseShift[c] = shift;
	}

	out.fmax = rounded(r[0], 63);
	out.fmin = rounded(r[1], 63);
	out.minShift = rounded(r[2], 14);
	out.maxShift = rounded(r[3], 14);
	out.bpcOffset = rounded(r[4], 4095);
	out.blackLevel = std::min(4095u, black);
	return out;
}

/* Unity gain for the public profile, without a device tone curve. */
camss::GtmParams gtm10(const Values &v)
{
	require(v.size() == 66, "IFE: GTM region");
	camss::GtmParams out{};
	out.base.fill(4096);
	return out;
}

} /* namespace */

StockIfe::StockIfe(const std::vector<uint8_t> &tuning)
{
	const uint8_t *p = tuning.data();
	tree_ = Tree::parse(p, p + tuning.size());
	const Tree &ife = tree_["ife"];
	/* The main camera's tree has neither. */
	if (ife.contains("size"))
		size_ = ife["size"].nums();
	if (ife.contains("anchors"))
		radii_ = ife["anchors"].nums();
	params({});
}

camss::IspParams StockIfe::params(const Shot &shot, bool alone) const
{
	const Tree &ife = tree_["ife"];
	const double gain = f32(shot.gain), cct = shot.cct;
	require(gain >= 1 && gain <= 511.875 && cct >= 1 && cct <= 100000, "IFE: gain or CCT");
	camss::IspParams out = camss::defaultIspParams();

	const Tree &bls = ife["bls"];
	out.bls = bls[0].contains("lux") ? bls12(blendRows(bls, "lux", shot.lux))
					 : bls12(blendRows(bls, "gain", gain));
	const unsigned int black = out.bls->offset;

	/* Sensors without linearization: the demultiplexer has nothing to stretch. */
	Values curves(68);
	auto colour = [&](const Tree &row) {
		const Pair p = pairOf(row["cct"], "cct", cct);
		return blendCurves(row["cct"][p.a]["v"].nums(), row["cct"][p.b]["v"].nums(), p.ratio);
	};
	if (ife.contains("linear")) {
		const Tree &linear = ife["linear"];
		const Pair p = pairOf(linear, "gain", gain);
		curves = blendCurves(colour(linear[p.a]), colour(linear[p.b]), p.ratio);
		out.linearization = linearization33(curves);
	}
	out.demux = demux13(f32(shot.digitalGain), curves, black);

	out.bpc = bpcbcc50(ife["bpc"], gain, shot.wb, black);

	const Tree &abf = ife["abf"];
	const Pair d = pairOf(abf, "drc", shot.drc);
	out.abf = abf34(blend(blendRows(abf[d.a]["rows"], "gain", gain),
			      blendRows(abf[d.b]["rows"], "gain", gain), d.ratio), black, size_, radii_);

	/* camss_stock_wb.ife_wb12(): Q7, which the serializer's Q10 holds */
	for (unsigned int c = 0; c < 3; c++) {
		const float g = f32(shot.wb[c]) * f32(shot.predictiveGain);
		out.wbGains[c] = rounded(g * 128.0f, 4095) / 128.0;
	}

	if (ife.contains("gtm")) {
		const Tree &gtm = ife["gtm"];
		const Pair g = pairOf(gtm, "drc", shot.drc);
		out.gtm = gtm10(blend(blendRows(gtm[g.a]["rows"], "lux", shot.lux),
				      blendRows(gtm[g.b]["rows"], "lux", shot.lux), g.ratio));
	}

	if (alone) {
		const std::vector<uint32_t> ccm = cc13(tree_["cc13"], cct, shot.lux, gain);
		for (unsigned int i = 0; i < 9; i++)
			out.ccm[i] = static_cast<int32_t>(ccm[i]) / 128.0;
		/* Three curves of 257 knots, G, B, R */
		const std::vector<uint16_t> tone = gamma15(tree_["gamma15"], cct, shot.lux, gain);
		for (unsigned int c = 0; c < 3; c++) {
			for (unsigned int i = 0; i < 65; i++)
				out.gamma[(c + 1) % 3][i] = std::min<uint16_t>(tone[257 * c + 4 * i], 1023);
		}
		return out;
	}

	/* Three curves of 65 knots, R, G, B */
	const Tree &gamma = ife["gamma"];
	const Pair l = pairOf(gamma, "lux", shot.lux);
	const Values knots = blend(blendRows(gamma[l.a]["cct"], "cct", cct),
				   blendRows(gamma[l.b]["cct"], "cct", cct), l.ratio);
	require(knots.size() == 195, "IFE: gamma region");
	for (unsigned int i = 0; i < 195; i++)
		out.gamma[i / 65][i % 65] = rounded(knots[i], i % 65 == 64 ? 1024 : 1023);

	return out;
}

} /* namespace libcamera::camssipe */
