/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Google gATM, see google_gatm.h. Every float expression keeps the operand
 * order of the stock code: the sums are not associative in float32.
 */

#include "google_gatm.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <string.h>
#include <string>
#include <utility>

namespace libcamera::ipa::camss::google {

namespace {

constexpr unsigned int kBins = GoogleGatm::kBins;
constexpr size_t kTableSize = 0x10e0;
constexpr size_t kTuningOffset = 0x14;
constexpr size_t kTuningSize = 0x44;
constexpr size_t kGammaOffset = 0xe0;

/* Knots of the 1024 bin splines: every 32nd bin and the last one */
constexpr unsigned int kKnots = 33;

float f(int v) { return static_cast<float>(v); }

/* The conversions of the stock code are undefined out of range; saturate. */
int toInt(float v)
{
	if (!(v > -2147483648.0f))
		return v != v ? 0 : std::numeric_limits<int>::min();
	if (v >= 2147483648.0f)
		return std::numeric_limits<int>::max();
	return static_cast<int>(v);
}

uint32_t toU32(float v)
{
	if (!(v > 0))
		return 0;
	if (v >= 4294967296.0f)
		return 0xffffffffu;
	return static_cast<uint32_t>(v);
}

/* Monotone cubic slopes (CalculateDerivatives), n >= 3 */
bool derivatives(const float *x, const float *y, unsigned int n, float *d)
{
	float h[40], dl[40], r[40];
	if (n < 3 || n > 40)
		return false;
	for (unsigned int i = 0; i + 1 < n; i++) {
		h[i] = x[i + 1] - x[i];
		if (!(h[i] > 0))
			return false;
	}
	for (unsigned int i = 0; i + 1 < n; i++)
		dl[i] = (y[i + 1] - y[i]) / h[i];

	for (unsigned int i = 0; i < n; i++)
		d[i] = r[i] = 0;
	for (unsigned int j = 1; j + 1 < n; j++) {
		const float c = dl[j - 1], nx = dl[j];
		float v;
		if (c > 0)
			v = nx >= 0 ? (c + nx) * 0.5f : 0.0f;
		else if (c == 0)
			v = (c + nx) * 0.5f;
		else
			v = nx <= 0 ? (c + nx) * 0.5f : 0.0f;
		d[j] = v;
	}
	float s = h[0] + h[1];
	d[0] = s != 0 ? ((h[0] + h[0] + h[1]) * dl[0] - h[0] * dl[1]) / s : 0.0f;
	s = h[n - 2] + h[n - 3];
	d[n - 1] = s != 0 ? ((h[n - 2] + h[n - 2] + h[n - 3]) * dl[n - 2] -
			     h[n - 2] * dl[n - 3]) / s
			  : 0.0f;

	if (dl[0] == 0) {
		d[0] = 0;
		d[1] = 0;
	} else {
		const float a = d[0] / dl[0], b = d[1] / dl[0];
		r[0] = b;
		const float q = a * a + b * b;
		if (9.0f < q) {
			const float k = 3.0f / std::sqrt(q);
			d[0] = a * k * dl[0];
			d[1] = b * k * dl[0];
		}
	}
	for (unsigned int j = 1; j + 1 < n; j++) {
		if (dl[j] == 0) {
			d[j] = 0;
			d[j + 1] = 0;
			continue;
		}
		const float a = d[j] / dl[j], b = d[j + 1] / dl[j];
		r[j] = b;
		if (a < 0 || r[j - 1] < 0)
			d[j] = 0;
		const float q = a * a + b * b;
		if (9.0f < q) {
			const float k = 3.0f / std::sqrt(q);
			d[j] = a * k * dl[j];
			d[j + 1] = b * k * dl[j];
		}
	}
	return true;
}

/* Cubic Hermite segment, summed in the order of the stock instruction stream */
float hermite(float t, float y0, float y1, float d0, float d1, float h)
{
	const float t2 = t * t;
	const float t3 = t * t2;
	const float a = (((t3 + t3) - t2 * 3.0f) + 1.0f) * y0;
	const float b = (t2 * 3.0f - (t3 + t3)) * y1;
	const float c = (t + (t3 - (t2 + t2))) * (h * d0);
	const float e = (t3 - t2) * (h * d1);
	return ((a + c) + b) + e;
}

/* The curve through the 33 knots at every bin (0 where the segment test fails) */
bool spline(const float *knots, float *out)
{
	float x[kKnots];
	for (unsigned int k = 0; k + 1 < kKnots; k++)
		x[k] = f(32 * k);
	x[kKnots - 1] = 1023.0f;

	float d[kKnots];
	if (!derivatives(x, knots, kKnots, d))
		return false;
	for (unsigned int i = 0; i < kBins; i++) {
		const float fi = f(i);
		const unsigned int k = toInt(fi * 0.0009765625f * 32.0f);
		const float h = x[k + 1] - x[k];
		const float t = (fi - x[k]) / h;
		if (t > 1 || t < 0)
			out[i] = 0;
		else
			out[i] = hermite(t, knots[k], knots[k + 1], d[k], d[k + 1], h);
	}
	return true;
}

/* Merge the slopes of a gain curve into [lo, hi] and renormalise (CurveRegeneration) */
void regenerate(const float *c, float lo, float hi, float *out)
{
	float y[kBins], cum[kBins];
	for (unsigned int i = 0; i < kBins; i++)
		y[i] = c[i] * f(i);
	float acc = 0;
	cum[0] = y[0];
	for (unsigned int i = 1; i < kBins; i++) {
		float d = y[i] - y[i - 1];
		d = lo <= d ? d : lo;
		d = hi >= d ? d : hi;
		acc = acc + d;
		cum[i] = y[0] + acc;
	}
	const float scale = y[kBins - 1] / cum[kBins - 1];
	out[0] = y[0] > 1 ? y[0] : 1.0f;
	for (unsigned int i = 1; i < kBins; i++) {
		const float v = (cum[i] * scale) / f(i);
		out[i] = v > 1 ? v : 1.0f;
	}
}

/* UnderExposureComp: the gain of the shadows the DRC gain brightens, per bin */
bool underExposure(float drc, const GatmTuning &t, float *ue)
{
	if (drc == 0)
		return false;
	const float sq = std::sqrt(drc);
	const float lo = f(t.lowIndex), hi = f(t.highIndex);
	const float x[4] = { 0.0f, lo / sq, hi, 1023.0f };
	const float y[4] = { drc * (drc - 1.0f) * t.lowBoost,
			     t.lowTone * lo + sq * lo * (1.0f - t.lowTone),
			     t.highTone * hi + std::sqrt(sq) * hi * (1.0f - t.highTone),
			     1023.0f };
	float d[4];
	if (!derivatives(x, y, 4, d))
		return false;
	ue[0] = 1.0f;
	for (unsigned int i = 1; i < kBins; i++) {
		const float fi = f(i);
		const unsigned int s = fi <= x[1] ? 0 : fi <= hi ? 1 : 2;
		const float h = x[s + 1] - x[s];
		const float tt = (fi - x[s]) / h;
		float v;
		if (tt > 1 || tt < 0)
			v = 0.0f / fi;
		else
			v = hermite(tt, y[s], y[s + 1], d[s], d[s + 1], h) / fi;
		ue[i] = v > 1 ? v : 1.0f;
	}
	ue[0] = 1.0f;
	return true;
}

} /* namespace */

int GoogleGatm::selectTable(unsigned int sensorId, unsigned int mode, bool hdrnet)
{
	if (sensorId == 0) {
		if (mode == 0 && hdrnet)
			return 0;
		switch (mode) {
		case 2:
		case 3:
		case 9:
			return 3;
		case 1:
			return 2;
		case 4:
		case 5:
		case 6:
		case 7:
			return 4;
		default: /* 0, 8 and any other mode */
			return 1;
		}
	}
	if (sensorId == 1) {
		if (mode == 0 && hdrnet)
			return 5;
		return mode >= 1 && mode <= 5 ? 7 : 6;
	}
	return -1;
}

bool GoogleGatm::init(const TableFile &tables, int index)
{
	std::vector<uint8_t> table;
	std::vector<int32_t> positions;
	if (index < 0 || index > 7 ||
	    !tables.get("gatm.t" + std::to_string(index), TableFile::Uint8, kTableSize, &table) ||
	    !tables.get("gatm.hwpos", TableFile::Int32, 64, &positions))
		return false;

	memcpy(triggers_.data(), &table[4], sizeof(triggers_));
	static_assert(sizeof(GatmTuning) == kTuningSize);
	for (unsigned int i = 0; i < 3; i++)
		memcpy(&tunings_[i], &table[kTuningOffset + i * kTuningSize], kTuningSize);
	std::copy(positions.begin(), positions.end(), positions_.begin());
	gamma_.resize(kBins);
	memcpy(gamma_.data(), &table[kGammaOffset], kBins * sizeof(int32_t));

	/* The stock tables have increasing triggers and monotone in-range maps. */
	if (!(triggers_[0] > triggers_[1] && triggers_[1] > triggers_[2] &&
	      triggers_[2] > triggers_[3]))
		return false;
	for (unsigned int i = 0; i < kBins; i++)
		if (gamma_[i] < 0 || gamma_[i] > 1023 || (i && gamma_[i] < gamma_[i - 1]))
			return false;
	for (unsigned int i = 0; i < 64; i++)
		if (positions_[i] <= (i ? positions_[i - 1] : 0) || positions_[i] > 16383)
			return false;

	reset();
	return true;
}

void GoogleGatm::reset()
{
	previous_.fill(1.0f);
	output_ = {};
}

GatmTuning GoogleGatm::trigger(float bv) const
{
	const float p1 = triggers_[0], p2 = triggers_[1], p3 = triggers_[2], p4 = triggers_[3];
	auto interpolate = [](float t, const GatmTuning &a, const GatmTuning &b) {
		const float u = 1.0f - t;
		GatmTuning r = a;
		r.enable = a.enable & b.enable;
		auto fl = [&](float x, float y) { return x * t + u * y; };
		r.midTone = fl(a.midTone, b.midTone);
		r.lowTone = fl(a.lowTone, b.lowTone);
		r.highTone = fl(a.highTone, b.highTone);
		r.adrcWeight = fl(a.adrcWeight, b.adrcWeight);
		r.darkWeight = fl(a.darkWeight, b.darkWeight);
		r.maxGain = fl(a.maxGain, b.maxGain);
		r.faceTarget = fl(a.faceTarget, b.faceTarget);
		r.minSlope = fl(a.minSlope, b.minSlope);
		r.maxSlope = fl(a.maxSlope, b.maxSlope);
		r.temporal = fl(a.temporal, b.temporal);
		r.ltmMax = fl(a.ltmMax, b.ltmMax);
		r.clip = fl(a.clip, b.clip);
		r.lowBoost = fl(a.lowBoost, b.lowBoost);
		r.midIndex = toInt(fl(f(a.midIndex), f(b.midIndex)));
		r.lowIndex = toInt(fl(f(a.lowIndex), f(b.lowIndex)));
		r.highIndex = toInt(fl(f(a.highIndex), f(b.highIndex)));
		return r;
	};

	if (bv > p1)
		return tunings_[0];
	if (p2 < bv)
		return interpolate((bv - p2) / std::fabs(p1 - p2), tunings_[0], tunings_[1]);
	if (bv > p3)
		return tunings_[1];
	if (p4 < bv)
		return interpolate((bv - p4) / std::fabs(p3 - p4), tunings_[1], tunings_[2]);
	return tunings_[2];
}

int GoogleGatm::process(const GatmInput &in, const GatmTuning &T)
{
	output_.enable = T.enable;
	if (!T.enable)
		return 0;
	if (!in.histogram || in.faceCount > 16)
		return -1;

	/* Tuning indices bound the loops below */
	if (T.lowIndex < 0 || T.lowIndex > 1023 || T.highIndex < 0 || T.highIndex > 1023 ||
	    T.midIndex < 0 || T.midIndex > 1023)
		return -1;

	std::vector<uint32_t> hist(in.histogram, in.histogram + kBins);
	const uint32_t numPixels = in.numPixels;
	float drc = in.drcGain;
	const float fast = in.fastAeGain;
	const float ccm = in.ispGain;

	/* The gain applied after the statistics: into the DRC gain, or into the histogram */
	if (ccm <= 1) {
		drc = fast * drc;
	} else if (1 < fast && fast < 1024) {
		const int thr = toInt(1024.0f / fast);
		if (thr < 1024) {
			int j = 1022;
			bool cont;
			do {
				hist[1023] += hist[j];
				hist[j] = 0;
				cont = thr <= j;
				j--;
			} while (cont && j >= 0);
			unsigned int prev = 0;
			for (unsigned int m = 1023; m >= 2; m--) {
				const unsigned int s = toU32(f(m - 1) / fast);
				unsigned int target = m - 1;
				if (prev != s && s != 0) {
					hist[m - 1] = hist[s];
					target = s;
				}
				hist[target] = 0;
				prev = s;
			}
		}
	}

	output_.adrcWeight = T.adrcWeight;
	output_.yRatioMax = T.ltmMax * 64.0f;

	float ue[kBins];
	if (!underExposure(drc, T, ue))
		return -1;

	std::vector<uint32_t> shifted(kBins, 0);
	for (unsigned int i = 0; i < kBins; i++) {
		int j = toInt(ue[i] * f(i));
		if (j > 0x3fe)
			j = 0x3ff;
		shifted[j] += hist[i];
	}

	/* HistogramEqualization */
	float cur[kBins], gain[kBins];
	{
		std::vector<int64_t> h(shifted.begin(), shifted.end());
		int64_t cap = toU32(T.clip * f(numPixels >> 10));
		cap = std::min<int64_t>(cap, numPixels);
		int64_t excess = 0;
		for (unsigned int i = 0; i < kBins; i++) {
			if (h[i] > cap) {
				excess += h[i] - cap;
				h[i] = cap;
			}
		}
		const int64_t add = excess >> 10;
		int64_t total = 0;
		float cdf[kBins];
		std::vector<int64_t> c(kBins);
		for (unsigned int i = 0; i < kBins; i++) {
			total += h[i] + add;
			c[i] = total;
		}
		if (total == 0)
			return -2;
		const float tf = static_cast<float>(total);
		for (unsigned int i = 0; i < kBins; i++)
			cdf[i] = static_cast<float>(static_cast<uint32_t>(c[i] << 10)) / tf;
		if (cdf[0] <= 0)
			cdf[0] = 1.0f;

		float smooth[kBins];
		for (unsigned int i = 0; i < kBins; i++) {
			const unsigned int lo = i < 8 ? 0 : i - 8;
			const unsigned int hi = i >= 0x3f8 ? 1024 : i + 8;
			float sum = 0, n = 0;
			for (unsigned int k = lo; k < hi; k++) {
				n = n + 1.0f;
				sum = sum + cdf[k];
			}
			smooth[i] = n != 0 ? sum / n : 0.0f;
		}
		float knots[kKnots];
		for (unsigned int k = 0; k + 1 < kKnots; k++)
			knots[k] = smooth[32 * k];
		knots[kKnots - 1] = smooth[kBins - 1];
		if (knots[0] <= 0)
			knots[0] = knots[1];
		float eq[kBins];
		if (!spline(knots, eq))
			return -1;

		const float t = T.temporal;
		for (unsigned int i = 0; i < kBins; i++) {
			const float raw = i ? eq[i] / f(i) : 1.0f;
			cur[i] = raw * t + previous_[i] * (1.0f - t);
		}
		std::copy(cur, cur + kBins, previous_.begin());

		const int L = T.lowIndex, M = T.midIndex, H = T.highIndex;
		float y[kBins];
		for (unsigned int i = 0; i < kBins; i++) {
			float w;
			const int n = static_cast<int>(i);
			if (n < L) {
				w = T.lowTone;
			} else if (n < M) {
				w = 1.0f;
				if (static_cast<double>(1.1920928955078125e-07) < std::fabs(static_cast<double>(M - L)))
					w = f(n - L) / f(M - L);
				w = w * T.midTone + (1.0f - w) * T.lowTone;
			} else if (H <= n) {
				w = T.highTone;
			} else {
				w = 1.0f;
				if (2.220446049250313e-16 < std::fabs(static_cast<double>(M - L)))
					w = f(n - M) / f(H - M);
				w = w * T.highTone + (1.0f - w) * T.midTone;
			}
			y[i] = w * f(n) + (cur[i] * f(n)) * (1.0f - w);
		}
		const float limit = T.maxGain * (1.0f - T.darkWeight) + T.darkWeight * in.drcGainDark;
		gain[0] = y[0] <= limit ? y[0] : limit;
		for (unsigned int i = 1; i < kBins; i++) {
			float v = y[i] / f(i);
			v = v <= limit ? v : limit;
			gain[i] = v > 1 ? v : 1.0f;
		}
	}

	/* FaceLumaCompensation */
	{
		float lumas[16];
		unsigned int count = 0;
		if (in.faceCount < 6) {
			for (unsigned int i = 0; i < in.faceCount; i++)
				lumas[count++] = in.faceLuma[i];
		} else {
			std::vector<std::pair<float, float>> pairs;
			for (unsigned int i = 0; i < in.faceCount; i++)
				pairs.push_back({ in.faceWeight[i], in.faceLuma[i] });
			std::sort(pairs.begin(), pairs.end(),
				  std::greater<std::pair<float, float>>());
			for (unsigned int i = 0; i < 5; i++)
				lumas[count++] = pairs[i].second;
		}
		float ys[kKnots];
		for (unsigned int k = 0; k + 1 < kKnots; k++)
			ys[k] = gain[32 * k];
		ys[kKnots - 1] = gain[kBins - 1];
		ys[32] = gain[1023];
		const float target = f(toInt(T.faceTarget * 16384.0f));
		const unsigned int n = std::min(in.faceCount, 5u);
		for (unsigned int j = 0; j < n; j++) {
			const float L = lumas[j];
			if (!(static_cast<float>(1.1920929e-07) < std::fabs(L)))
				continue;
			const int idx = toInt(L * static_cast<float>(6.1035156e-05) * 32.0f);
			if (idx < 0)
				continue;
			if (target == 0 && target <= L) {
				if (idx < 32)
					ys[idx] = 1.0f;
				continue;
			}
			if (target != 0 && !(L < target))
				continue;
			const float q = target / L;
			const float candidate = q <= drc ? q : drc;
			if (idx < 32 && ys[idx] < candidate)
				ys[idx] = candidate;
		}
		if (ys[0] <= 0)
			ys[0] = ys[1];
		float sp[kBins];
		if (!spline(ys, sp))
			return -1;
		for (unsigned int i = 0; i < kBins; i++)
			if (gain[i] < sp[i])
				gain[i] = sp[i];
	}

	/* The two curve regenerations */
	float regenerated[kBins], merged[kBins], G[kBins];
	regenerate(gain, T.minSlope, T.maxSlope, regenerated);
	for (unsigned int i = 0; i < kBins; i++)
		merged[i] = (ue[i] + regenerated[i]) + (-1.0f);
	regenerate(merged, T.minSlope, T.maxSlope * 3.0f, G);

	/* HardwareInterface */
	auto q = [](float v) { return std::max<uint32_t>(toU32(v * 4096.0f + 0.5f), 4096); };
	output_.gtm[0] = q(G[0]);
	for (unsigned int k = 0; k < 64; k++) {
		const int pos = positions_[k];
		const unsigned int idx = pos >> 4;
		const float fi = f(idx);
		const float hi = k == 63 ? 16383.0f : G[idx + 1] * f(idx + 1) * 16.0f;
		const float fr = f(pos) * 0.0625f - fi;
		const float val = (G[idx] * fi * 16.0f * (1.0f - fr) + fr * hi) / f(pos);
		output_.gtm[k + 1] = q(val);
	}

	float l2[kBins];
	for (unsigned int i = 0; i < kBins; i++) {
		const int g = gamma_[i];
		const int i1 = std::clamp(toInt(f(g) * ccm), 0, 1023);
		const float l1 = std::max(cur[i1], 1.0f);
		const int i2 = std::clamp(toInt(ccm * f(g)), 0, 1023);
		float v = std::max(l1 / G[i2], 1.0f);
		l2[i] = v <= drc ? v : drc;
	}
	for (unsigned int k = 1; k < 65; k++)
		output_.ltm[k] = l2[std::min(16 * k, 0x3f0u)];
	output_.ltm[0] = output_.ltm[1];
	return 0;
}

GtmTable GoogleGatm::toTable(const std::array<uint32_t, 65> &gtm,
			     const std::array<int32_t, 64> &positions)
{
	/*
	 * CamX GTM10Setting::CalculateHWSetting: the curve points are doubles
	 * (the float of the unsigned Q12 gain), the base is the point cut to
	 * 18 bits, the slope the step to the next point times 256 over the
	 * segment length, rounded away from zero and saturated to 26 bits.
	 */
	std::array<double, 65> curve;
	for (unsigned int k = 0; k < 65; k++)
		curve[k] = static_cast<double>(static_cast<float>(gtm[k]));

	GtmTable t{};
	int32_t previous = 0;
	for (unsigned int k = 0; k < 64; k++) {
		t.base[k] = static_cast<uint32_t>(static_cast<int32_t>(curve[k])) & 0x3ffff;
		const int32_t length = positions[k] - previous;
		previous = positions[k];
		if (length < 1)
			continue;
		/* fcvtzs saturates, the add wraps */
		const double product = (curve[k + 1] - curve[k]) * 256.0;
		const int32_t step = product >= 2147483647.0 ? INT32_MAX
				     : product <= -2147483648.0 ? INT32_MIN
								: static_cast<int32_t>(product);
		const uint32_t half = length >> 1;
		const int32_t slope = static_cast<int32_t>(static_cast<uint32_t>(step) +
							   (step < 0 ? -half : half)) / length;
		t.slope[k] = slope < -(1 << 25) ? -(1 << 25) : slope > (1 << 25) - 1 ? (1 << 25) - 1 : slope;
	}
	return t;
}

} /* namespace libcamera::ipa::camss::google */
