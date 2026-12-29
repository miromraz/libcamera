/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Google AWB of the Pixel 4a camera (see google_awb.h)
 */

#include "google_awb.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <limits>
#include <numeric>
#include <string.h>
#include <tuple>

namespace libcamera::ipa::camss::google {

namespace {

constexpr unsigned int kN = kFfccBins;
constexpr unsigned int kHalf = kN / 2 + 1;
constexpr double kPi = 3.14159265358979323846;

/* Twiddles e^(-2 pi i k / 64) */
struct Twiddles {
	std::array<double, kN> c, s;
	Twiddles()
	{
		for (unsigned int k = 0; k < kN; k++) {
			c[k] = std::cos(2 * kPi * k / kN);
			s[k] = std::sin(2 * kPi * k / kN);
		}
	}
};

const Twiddles &twiddles()
{
	static const Twiddles t;
	return t;
}

/*
 * Fourier transform along the rows' index, in place and for all columns at
 * once: the sum over n of row[n] e^(-i 2 pi k n / N), or e^(+i ...) with
 * \a inverse, not divided by N
 */
template<size_t M>
void transform(std::array<std::array<double, M>, kN> &re,
	       std::array<std::array<double, M>, kN> &im, bool inverse = false)
{
	const Twiddles &tw = twiddles();
	for (unsigned int i = 1, j = 0; i < kN; i++) {
		unsigned int bit = kN / 2;
		for (; j & bit; bit /= 2)
			j ^= bit;
		j ^= bit;
		if (i < j) {
			std::swap(re[i], re[j]);
			std::swap(im[i], im[j]);
		}
	}
	for (unsigned int half = 1; half < kN; half *= 2) {
		for (unsigned int i = 0; i < kN; i++) {
			if (i & half)
				continue;
			const unsigned int k = (i % half) * (kN / 2 / half);
			const double c = tw.c[k], s = inverse ? -tw.s[k] : tw.s[k];
			double *ar = re[i].data(), *ai = im[i].data();
			double *br = re[i + half].data(), *bi = im[i + half].data();
			for (size_t x = 0; x < M; x++) {
				const double r = br[x] * c + bi[x] * s;
				const double t = bi[x] * c - br[x] * s;
				br[x] = ar[x] - r;
				bi[x] = ai[x] - t;
				ar[x] += r;
				ai[x] += t;
			}
		}
	}
}

/*
 * Soft (bilinear) splat of a log-chroma point into a toroidal histogram, or
 * with \a hard all of it into the nearest bin
 */
void splat(std::array<std::array<double, kN>, kN> &h, double u, double v,
	   double firstBin, double binSize, bool hard = false)
{
	double fu = (u - firstBin) / binSize;
	double fv = (v - firstBin) / binSize;
	auto wrap = [](double i) {
		long m = static_cast<long>(i) % static_cast<long>(kN);
		return static_cast<unsigned int>(m < 0 ? m + kN : m);
	};
	if (hard) {
		h[wrap(std::floor(fu + 0.5))][wrap(std::floor(fv + 0.5))] += 1;
		return;
	}
	double iu = std::floor(fu);
	double iv = std::floor(fv);
	double au = fu - iu;
	double av = fv - iv;
	unsigned int u0 = wrap(iu), u1 = wrap(iu + 1), v0 = wrap(iv), v1 = wrap(iv + 1);
	h[u0][v0] += (1 - au) * (1 - av);
	h[u0][v1] += (1 - au) * av;
	h[u1][v0] += au * (1 - av);
	h[u1][v1] += au * av;
}

/* Pixel and edge histograms of the cells set in \a mask, \a hard binned or soft */
void featurizeCells(const std::vector<std::array<double, 3>> &rgb,
		    const std::vector<uint8_t> &mask, unsigned int w, unsigned int h,
		    double firstBin, double binSize, bool hard, FfccMap &pixel, FfccMap &edge)
{
	/* Pixels: one count per valid cell (all of R, G, B above zero) */
	unsigned int pixels = 0;
	for (unsigned int i = 0; i < w * h; i++) {
		const auto &p = rgb[i];
		if (!mask[i] || !(p[0] > 0) || !(p[1] > 0) || !(p[2] > 0))
			continue;
		splat(pixel, std::log(p[1] / p[0]), std::log(p[1] / p[2]),
		      firstBin, binSize, hard);
		pixels++;
	}

	/*
	 * Edges: 8-neighbour absolute differences per colour, border
	 * replicated, each neighbour weighted by its mask.
	 */
	unsigned int edges = 0;
	for (unsigned int y = 0; y < h; y++) {
		for (unsigned int x = 0; x < w; x++) {
			if (!mask[y * w + x])
				continue;
			std::array<double, 3> e{};
			const auto &p = rgb[y * w + x];
			for (int dy = -1; dy <= 1; dy++) {
				for (int dx = -1; dx <= 1; dx++) {
					if (!dx && !dy)
						continue;
					int qy = std::clamp<int>(y + dy, 0, h - 1);
					int qx = std::clamp<int>(x + dx, 0, w - 1);
					const auto &q = rgb[qy * w + qx];
					double m = mask[qy * w + qx];
					for (unsigned int c = 0; c < 3; c++)
						e[c] += std::abs(p[c] - q[c]) * m;
				}
			}
			if (!(e[0] > 0) || !(e[1] > 0) || !(e[2] > 0))
				continue;
			splat(edge, std::log(e[1] / e[0]), std::log(e[1] / e[2]),
			      firstBin, binSize, hard);
			edges++;
		}
	}

	for (auto [channel, n] : { std::pair{ &pixel, pixels }, std::pair{ &edge, edges } }) {
		if (!n)
			continue;
		for (auto &row : *channel)
			for (double &v : row)
				v /= n;
	}
}

double interpolate(const std::vector<std::array<double, 2>> &table, double x)
{
	/* Linear in x over (x, y) pairs sorted in either direction, clamped at the ends */
	if (table.empty())
		return 0;
	if (table.size() == 1)
		return table[0][1];
	bool ascending = table.front()[0] <= table.back()[0];
	auto lo = ascending ? table.front() : table.back();
	auto hi = ascending ? table.back() : table.front();
	if (x <= lo[0])
		return lo[1];
	if (x >= hi[0])
		return hi[1];
	for (size_t i = 0; i + 1 < table.size(); i++) {
		double x0 = table[i][0], x1 = table[i + 1][0];
		if ((x - x0) * (x - x1) <= 0 && x0 != x1)
			return table[i][1] + (x - x0) / (x1 - x0) * (table[i + 1][1] - table[i][1]);
	}
	return lo[1];
}

uint32_t read32(const uint8_t *p)
{
	uint32_t v;
	memcpy(&v, p, 4);
	return v;
}

uint16_t read16(const uint8_t *p)
{
	uint16_t v;
	memcpy(&v, p, 2);
	return v;
}

} /* namespace */

std::tuple<size_t, size_t, double> regionBlend(const std::vector<std::array<double, 2>> &regions,
					      double x)
{
	for (size_t i = 0; i < regions.size(); i++) {
		if (x <= regions[i][1])
			return i == 0 || x >= regions[i][0]
				       ? std::tuple<size_t, size_t, double>{ i, i, 0.0 }
				       : std::tuple<size_t, size_t, double>{
					       i - 1, i,
					       (x - regions[i - 1][1]) / (regions[i][0] - regions[i - 1][1]) };
	}
	return { regions.size() - 1, regions.size() - 1, 0.0 };
}

std::vector<uint8_t> awbFaceMask(const std::vector<AwbFace> &faces, unsigned int w,
				 unsigned int h, float threshold)
{
	std::vector<uint8_t> level(w * h, 0);
	if (!w || !h)
		return level;

	/* Rounded half away from zero, as the stock grid conversion */
	auto round = [](float v) {
		return v > 0 ? static_cast<int>(v + 0.5f) : -static_cast<int>(0.5f - v);
	};
	const float fw = static_cast<float>(w), fh = static_cast<float>(h);
	for (const AwbFace &face : faces) {
		if (!std::isfinite(face.x) || !std::isfinite(face.y) ||
		    !std::isfinite(face.size) || !std::isfinite(face.confidence))
			continue;

		/* A square of size x the longer side */
		const float ex = h < w ? face.size : face.size * fh / fw;
		const float ey = h < w ? face.size * fw / fh : face.size;
		const int x0 = std::clamp(round((face.x - ex * 0.5f) * fw), 0, static_cast<int>(w));
		const int y0 = std::clamp(round((face.y - ey * 0.5f) * fh), 0, static_cast<int>(h));
		const int x1 = std::clamp(round((face.x + ex * 0.5f) * fw), 0, static_cast<int>(w));
		const int y1 = std::clamp(round((face.y + ey * 0.5f) * fh), 0, static_cast<int>(h));

		/* The highest confidence of the faces on a cell, 255 for none given */
		const unsigned int value = face.confidence <= 0.0f
						   ? 255
						   : static_cast<int>(face.confidence * 255.0);
		/*
		 * Stock covers [min(a, b - 1), max(a, b - 1)], so an empty range
		 * becomes two cells; those beyond the grid are dropped here.
		 */
		for (int y = std::max(std::min(y0, y1 - 1), 0);
		     y <= std::min(std::max(y0, y1 - 1), static_cast<int>(h) - 1); y++) {
			for (int x = std::max(std::min(x0, x1 - 1), 0);
			     x <= std::min(std::max(x0, x1 - 1), static_cast<int>(w) - 1); x++) {
				uint8_t &cell = level[y * w + x];
				cell = static_cast<uint8_t>(std::max<unsigned int>(value, cell));
			}
		}
	}

	const int cut = static_cast<int>(threshold * 255.0);
	for (uint8_t &cell : level)
		cell = cell > cut;
	return level;
}

std::vector<AwbFace> awbFaces(const std::vector<std::array<float, 4>> &rects,
			      const std::array<float, 4> &crop)
{
	std::vector<AwbFace> faces;
	if (!(crop[2] > 0) || !(crop[3] > 0))
		return faces;

	const float scale = 0.5f / std::max(crop[2], crop[3]);
	for (const auto &r : rects) {
		if (faces.size() == 10)
			break;
		const float cx = r[2] * 0.5f + (r[0] - crop[0]);
		const float cy = r[3] * 0.5f + (r[1] - crop[1]);
		if (!(cx < crop[2] && cy < crop[3]))
			continue;
		faces.push_back({ cx * (1.0f / crop[2]), cy * (1.0f / crop[3]),
				  (r[2] + r[3]) * scale, 0.0f });
	}
	return faces;
}

bool Ffcc::init(const TableFile &tables)
{
	std::vector<float> hist, knots, kalman, ellipse;
	if (!tables.get("awb.kbase", TableFile::Float32, 8 * kHalf * kN, &kernelBase_) ||
	    !tables.get("awb.kext", TableFile::Float32, 4 * 8 * kHalf * kN, &kernelExt_) ||
	    !tables.get("awb.bbase", TableFile::Float32, kN * kN, &biasBase_) ||
	    !tables.get("awb.bext", TableFile::Float32, 4 * kN * kN, &biasExt_) ||
	    !tables.get("awb.hist", TableFile::Float32, 3, &hist) ||
	    !tables.get("awb.knots", TableFile::Float32, 4, &knots) ||
	    !tables.get("awb.kalman", TableFile::Float32, 1, &kalman))
		return false;

	firstBin_ = hist[0];
	binSize_ = hist[1];
	pad_ = hist[2];
	if (!(binSize_ > 0))
		return false;
	std::copy(knots.begin(), knots.end(), knots_.begin());
	kalmanNoise_ = kalman[0];
	std::vector<float> face;
	faceThreshold_.reset();
	if (tables.get("awb.face", TableFile::Float32, 1, &face) && std::isfinite(face[0]))
		faceThreshold_ = face[0];
	ellipse_.reset();
	ellipseAlpha_ = 0;
	if (tables.get("awb.ellipse", TableFile::Float32, 6, &ellipse)) {
		std::array<double, 6> e;
		std::copy(ellipse.begin(), ellipse.end(), e.begin());
		double det = e[0] * e[3] - e[1] * e[2];
		if (!std::isfinite(det) || !det || !std::isfinite(e[4]) || !std::isfinite(e[5]))
			return false;
		ellipse_ = e;
		std::vector<float> alpha;
		if (tables.get("awb.ellipse_alpha", TableFile::Float32, 1, &alpha)) {
			if (!std::isfinite(alpha[0]) || alpha[0] <= 0)
				return false;
			ellipseAlpha_ = alpha[0];
		}
	}
	return true;
}

void Ffcc::featurize(const std::vector<std::array<double, 3>> &rgb,
		     const std::vector<uint8_t> &mask, unsigned int w,
		     unsigned int h, FfccHistogram *hist,
		     const std::vector<uint8_t> *faceMask) const
{
	for (auto &channel : *hist)
		for (auto &row : channel)
			row.fill(0.0);

	featurizeCells(rgb, mask, w, h, firstBin_, binSize_, false, (*hist)[0], (*hist)[1]);
	if (!faceMask)
		return;

	/*
	 * The face channels: the same histograms, hard binned, of the face
	 * cells, which stock masks by the face mask alone (FeaturizeImageHalideF
	 * with mask)
	 */
	featurizeCells(rgb, *faceMask, w, h, firstBin_, binSize_, true, (*hist)[2], (*hist)[3]);
}

std::array<double, 4> Ffcc::brightnessWeights(double logBrightness) const
{
	std::array<double, 4> w{};
	double x = std::clamp(logBrightness, knots_[0], knots_[3]);
	unsigned int i = 0;
	while (i < 2 && x > knots_[i + 1])
		i++;
	double t = (x - knots_[i]) / (knots_[i + 1] - knots_[i]);
	w[i] = 1 - t;
	w[i + 1] = t;
	return w;
}

void Ffcc::fuse(const std::array<double, 4> &weights, std::vector<double> *kernel,
		FfccMap *bias) const
{
	const size_t kSize = 8 * kHalf * kN;
	kernel->assign(kSize, 0.0);
	for (size_t i = 0; i < kSize; i++) {
		double v = kernelBase_[i];
		for (unsigned int k = 0; k < 4; k++)
			v += weights[k] * kernelExt_[k * kSize + i];
		(*kernel)[i] = v;
	}
	for (unsigned int i = 0; i < kN * kN; i++) {
		double v = biasBase_[i];
		for (unsigned int k = 0; k < 4; k++)
			v += weights[k] * biasExt_[k * kN * kN + i];
		(*bias)[i / kN][i % kN] = v;
	}
}

/*
 * Response = sum over channels of irfft2(rfft2(H^T) * S).T, the numpy
 * transform convention the stock kernels match: the half spectrum S of
 * channel c is K[2c] + i K[2c + 1], stored [33 u-frequencies][64 v-frequencies],
 * the real transform runs along u.
 */
FfccFit Ffcc::evaluate(const FfccHistogram &hist, const std::vector<double> &kernel,
		       const FfccMap &bias) const
{
	const Twiddles &tw = twiddles();
	/* P[kv][ku] = sum_c F_c[kv][ku] S_c[kv][ku] */
	static thread_local std::array<std::array<double, kHalf>, kN> pr, pi;
	for (auto &r : pr)
		r.fill(0);
	for (auto &r : pi)
		r.fill(0);

	static thread_local FfccMap re, im;
	static thread_local std::array<std::array<double, kHalf>, kN> fr, fi;
	for (unsigned int c = 0; c < kFfccChannels; c++) {
		const auto &hc = hist[c];
		/* An empty channel (the face channels without a face) adds nothing */
		if (std::all_of(hc.begin(), hc.end(), [](const auto &row) {
			    return std::all_of(row.begin(), row.end(), [](double v) { return v == 0; });
		    }))
			continue;
		/* Along u: H[u][v] to A[ku][v], then turned to [v][ku] and along v */
		re = hc;
		im = {};
		transform(re, im);
		for (unsigned int v = 0; v < kN; v++) {
			for (unsigned int ku = 0; ku < kHalf; ku++) {
				fr[v][ku] = re[ku][v];
				fi[v][ku] = im[ku][v];
			}
		}
		transform(fr, fi);
		const double *re0 = &kernel[(2 * c) * kHalf * kN];
		const double *im0 = &kernel[(2 * c + 1) * kHalf * kN];
		for (unsigned int kv = 0; kv < kN; kv++) {
			for (unsigned int ku = 0; ku < kHalf; ku++) {
				const double sr = re0[ku * kN + kv], si = im0[ku * kN + kv];
				pr[kv][ku] += fr[kv][ku] * sr - fi[kv][ku] * si;
				pi[kv][ku] += fr[kv][ku] * si + fi[kv][ku] * sr;
			}
		}
	}

	/*
	 * Back along kv, then along ku with the other half of the Hermitian
	 * spectrum (imaginary DC and Nyquist ignored), plus bias
	 */
	transform(pr, pi, true);
	for (unsigned int ku = 0; ku < kHalf; ku++) {
		const bool single = ku == 0 || ku == kN / 2;
		for (unsigned int v = 0; v < kN; v++) {
			re[ku][v] = pr[v][ku];
			im[ku][v] = single ? 0 : pi[v][ku];
			if (!single) {
				re[kN - ku][v] = pr[v][ku];
				im[kN - ku][v] = -pi[v][ku];
			}
		}
	}
	transform(re, im, true);
	FfccMap logits;
	for (unsigned int u = 0; u < kN; u++)
		for (unsigned int v = 0; v < kN; v++)
			logits[u][v] = re[u][v] / (kN * kN) + bias[u][v];

	/* Softmax over all bins */
	double peak = -INFINITY;
	for (const auto &row : logits)
		for (double l : row)
			peak = std::max(peak, l);
	double total = 0;
	for (auto &row : logits)
		for (double &l : row) {
			l = std::exp(l - peak);
			total += l;
		}

	/* Circular means of the marginals */
	std::array<double, kN> pu{}, pv{};
	for (unsigned int u = 0; u < kN; u++)
		for (unsigned int v = 0; v < kN; v++) {
			double p = logits[u][v] / total;
			logits[u][v] = p;
			pu[u] += p;
			pv[v] += p;
		}
	auto circularMean = [&](const std::array<double, kN> &m) {
		double s = 0, c = 0;
		for (unsigned int i = 0; i < kN; i++) {
			s += m[i] * tw.s[i];
			c += m[i] * tw.c[i];
		}
		return std::atan2(s, c);
	};
	double au = circularMean(pu), av = circularMean(pv);

	/* Wrapped covariance around the mean, with the bin quantisation pad */
	const double scale = kN / (2 * kPi);
	auto wrapped = [&](unsigned int i, double a) {
		double d = 2 * kPi * i / kN - a;
		d = std::fmod(d + kPi, 2 * kPi);
		if (d < 0)
			d += 2 * kPi;
		return (d - kPi) * scale;
	};
	double suu = 0, svv = 0, suv = 0;
	for (unsigned int u = 0; u < kN; u++) {
		double du = wrapped(u, au);
		for (unsigned int v = 0; v < kN; v++) {
			double dv = wrapped(v, av);
			double p = logits[u][v];
			suu += p * du * du;
			svv += p * dv * dv;
			suv += p * du * dv;
		}
	}

	auto toChroma = [&](double a) {
		double idx = std::fmod(a * scale, static_cast<double>(kN));
		if (idx < 0)
			idx += kN;
		return firstBin_ + binSize_ * idx;
	};
	const double bs2 = binSize_ * binSize_;
	return { { toChroma(au), toChroma(av) },
		 { (suu + pad_) * bs2, (svv + pad_) * bs2, suv * bs2 } };
}

std::array<double, 2> Ffcc::constrain(const std::array<double, 2> &uv) const
{
	if (!ellipse_)
		return uv;
	const auto &e = *ellipse_;
	double y0 = e[0] * uv[0] + e[1] * uv[1] + e[4];
	double y1 = e[2] * uv[0] + e[3] * uv[1] + e[5];
	double d = y0 * y0 + y1 * y1;
	if (d <= 1)
		return uv;
	/*
	 * Stock softens the squared radial distance outside the ellipse.
	 * Older tables omit alpha and use a hard boundary.
	 */
	if (ellipseAlpha_ > 0) {
		/* Preserve expf rounding. Stock falls back to the original
		 * distance when the exponential rounds to exactly one.
		 */
		float scale = std::exp(static_cast<float>((1 - d) / ellipseAlpha_));
		if (scale != 1.0f)
			d = 1 - ellipseAlpha_ * (scale - 1.0f);
	}
	/* Centre c = -W^-1 b */
	double det = e[0] * e[3] - e[1] * e[2];
	double c0 = -(e[3] * e[4] - e[1] * e[5]) / det;
	double c1 = -(-e[2] * e[4] + e[0] * e[5]) / det;
	double s = 1 / std::sqrt(d);
	return { c0 + (uv[0] - c0) * s, c1 + (uv[1] - c1) * s };
}

FfccFit Ffcc::filter(const FfccFit &fit)
{
	/* approx: the stock initial state is not lifted; start at the first measurement. */
	if (!state_) {
		state_ = State{ fit.mu, { fit.cov[0], fit.cov[2], fit.cov[2], fit.cov[1] } };
		return fit;
	}

	State &s = *state_;
	/* P- = P + Q */
	double p00 = s.p[0] + kalmanNoise_, p01 = s.p[1], p10 = s.p[2], p11 = s.p[3] + kalmanNoise_;
	/* K = P- (P- + R)^-1 */
	double a = p00 + fit.cov[0], b = p01 + fit.cov[2], c = p10 + fit.cov[2], d = p11 + fit.cov[1];
	double det = a * d - b * c;
	double i00 = d / det, i01 = -b / det, i10 = -c / det, i11 = a / det;
	double k00 = p00 * i00 + p01 * i10, k01 = p00 * i01 + p01 * i11;
	double k10 = p10 * i00 + p11 * i10, k11 = p10 * i01 + p11 * i11;
	double r0 = fit.mu[0] - s.x[0], r1 = fit.mu[1] - s.x[1];
	s.x = { s.x[0] + k00 * r0 + k01 * r1, s.x[1] + k10 * r0 + k11 * r1 };
	/* P = (I - K) P- */
	s.p = { (1 - k00) * p00 - k01 * p10, (1 - k00) * p01 - k01 * p11,
		-k10 * p00 + (1 - k11) * p10, -k10 * p01 + (1 - k11) * p11 };
	return { s.x, { s.p[0], s.p[3], s.p[1] } };
}

std::array<double, 2> Ffcc::estimate(const std::vector<std::array<double, 3>> &rgb,
				     const std::vector<uint8_t> &mask, unsigned int w,
				     unsigned int h, double logBrightness,
				     const std::vector<AwbFace> &faces)
{
	static thread_local FfccHistogram hist;
	static thread_local FfccMap bias;
	std::vector<double> kernel;

	std::optional<std::vector<uint8_t>> faceMask;
	if (faceThreshold_ && !faces.empty())
		faceMask = awbFaceMask(faces, w, h, *faceThreshold_);
	featurize(rgb, mask, w, h, &hist, faceMask ? &*faceMask : nullptr);
	fuse(brightnessWeights(logBrightness), &kernel, &bias);
	/*
	 * The Pixel HybridAwbHelperImpl::Run entry passes false for the
	 * optional Kalman filter. GHAWB converges the resulting gains after
	 * combining the analysers. Filtering twice delays scene changes.
	 */
	return constrain(evaluate(hist, kernel, bias).mu);
}

bool ColorCalibration::init(const TableFile &tables)
{
	active_ = false;
	references_.clear();
	warp_.clear();
	lut_.clear();

	std::vector<float> values;
	if (!tables.get("awb.calibration", TableFile::Float32, 0, &values))
		return true;
	constexpr size_t kPoints = 7;
	if (values.size() != 5 + 4 * kPoints || values[0] != kPoints)
		return false;

	sigma_ = values[1];
	lutMin_ = values[3];
	lutStep_ = values[4];
	if (!(sigma_ > 0) || !(lutStep_ > 0) || values[2] < 0 ||
	    !std::isfinite(sigma_) || !std::isfinite(lutMin_) ||
	    !std::isfinite(lutStep_) || !std::isfinite(values[2]))
		return false;

	references_.resize(kPoints);
	warp_.resize(kPoints);
	for (size_t i = 0; i < kPoints; i++) {
		for (unsigned int c = 0; c < 2; c++) {
			references_[i][c] = values[5 + c * kPoints + i];
			warp_[i][c] = values[5 + 2 * kPoints + c * kPoints + i];
			if (!std::isfinite(references_[i][c]) || !std::isfinite(warp_[i][c]))
				return false;
		}
	}

	if (tables.get("awb.calibration.lut", TableFile::Float32, 0, &lut_) &&
	    (lut_.size() != 2 * kN * kN || !std::isfinite(1.0f / lutStep_) ||
	     !std::all_of(lut_.begin(), lut_.end(), [](float v) { return std::isfinite(v); })))
		return false;
	active_ = true;
	return true;
}

std::array<double, 2> ColorCalibration::forwardUv(const std::array<double, 2> &uv) const
{
	if (!active_)
		return uv;
	std::array<double, 2> residual{};
	double sum = 0;
	for (size_t i = 0; i < references_.size(); i++) {
		double du = uv[0] - references_[i][0];
		double dv = uv[1] - references_[i][1];
		double distance = std::sqrt(du * du + dv * dv);
		double weight = std::exp(-distance / sigma_);
		sum += weight;
		for (unsigned int c = 0; c < 2; c++)
			residual[c] += weight * warp_[i][c];
	}
	if (!(sum > 0))
		return uv;
	return { uv[0] + residual[0] / sum, uv[1] + residual[1] / sum };
}

std::array<double, 2> ColorCalibration::forwardLutUv(const std::array<double, 2> &uv) const
{
	if (!active_ || lut_.empty())
		return forwardUv(uv);

	double highest = lutMin_ + (kN - 1) * lutStep_;
	double u = std::clamp(uv[0], static_cast<double>(lutMin_), highest);
	double v = std::clamp(uv[1], static_cast<double>(lutMin_), highest);
	double x = (u - lutMin_) / lutStep_;
	double y = (v - lutMin_) / lutStep_;
	unsigned int x0 = std::min(static_cast<unsigned int>(x), kN - 1);
	unsigned int y0 = std::min(static_cast<unsigned int>(y), kN - 1);
	unsigned int x1 = std::min(x0 + 1, kN - 1);
	unsigned int y1 = std::min(y0 + 1, kN - 1);
	double fx = x - x0, fy = y - y0;
	std::array<double, 2> out{};
	for (unsigned int c = 0; c < 2; c++) {
		const float *plane = lut_.data() + c * kN * kN;
		double p00 = plane[x0 + kN * y0], p01 = plane[x0 + kN * y1];
		double p10 = plane[x1 + kN * y0], p11 = plane[x1 + kN * y1];
		out[c] = (1 - fx) * (1 - fy) * p00 + (1 - fx) * fy * p01 +
			 fx * (1 - fy) * p10 + fx * fy * p11;
	}
	return out;
}

namespace {

/*
 * ForwardTransformRgbHalide on sunfish. One ulp in a calibrated cell
 * changes the differences of nearly uniform neighbours, and can move a
 * whole edge histogram bin. Keep the range reduction, single-precision
 * polynomial and multiply-add order of the vector path.
 */
float cellLog(float value)
{
	uint32_t bits = std::bit_cast<uint32_t>(value);
	uint32_t mantissa = bits & 0x7fffff;
	uint32_t bias = 127 - (mantissa >> 22);
	float x = std::bit_cast<float>(mantissa | (bias << 23)) - 1.0f;
	float z = x * x;
	float odd = std::fma(z, 0.0511197634f, 0.1497199386f);
	odd = std::fma(z, odd, 0.1998066753f);
	odd = std::fma(z, odd, 0.3333343565f);
	odd = std::fma(z, odd, 1.0f);
	float even = std::fma(z, -0.1179392338f, -0.16862005f);
	even = std::fma(z, even, -0.249912113f);
	even = std::fma(z, even, -0.500001073f);
	float log = std::fma(z, even, x * odd);
	int exponent = static_cast<int>(bits >> 23) - static_cast<int>(bias);
	return std::fma(static_cast<float>(exponent), 0.6931471825f, log);
}

float cellExpNegative(float value)
{
	if (!std::isfinite(value) || std::abs(value) > std::log(std::numeric_limits<float>::max()))
		return std::exp(-value);
	float power = std::floor(value * -1.4426950216f);
	float x = std::fma(power, 0.6931471825f, value);
	float z = x * x;
	float odd = std::fma(z, 0.0131435003f, 0.1687389016f);
	odd = std::fma(z, odd, 1.0f);
	float even = std::fma(z, 0.0366896503f, 0.4997051358f);
	float factor = 1.0f + std::fma(-x, odd, z * even);
	return std::ldexp(factor, static_cast<int>(power));
}

} /* namespace */

void ColorCalibration::transformRgbToGolden(std::array<double, 3> *rgb) const
{
	/*
	 * Keep black neighbours in the edge grid. A missing or clipped
	 * channel invalidates the whole cell, including where the colour
	 * transform itself pushes red or blue to full scale.
	 */
	if (!std::all_of(rgb->begin(), rgb->end(), [](double v) { return v > 0 && v < 1; })) {
		*rgb = {};
		return;
	}
	if (!active_)
		return;
	if (lut_.empty()) {
		auto uv = forwardUv({ std::log((*rgb)[1] / (*rgb)[0]),
				      std::log((*rgb)[1] / (*rgb)[2]) });
		(*rgb)[0] = (*rgb)[1] * std::exp(-uv[0]);
		(*rgb)[2] = (*rgb)[1] * std::exp(-uv[1]);
	} else {
		float green = (*rgb)[1];
		(*rgb)[1] = green;
		float logGreen = cellLog(green);
		auto coord = [&](float channel) {
			float offset = logGreen - (lutMin_ + cellLog(channel));
			return std::clamp(offset * (1.0f / lutStep_), 0.0f, static_cast<float>(kN - 1));
		};
		float x = coord((*rgb)[0]), y = coord((*rgb)[2]);
		unsigned int x0 = x, y0 = y;
		unsigned int x1 = std::min(x0 + 1, kN - 1);
		unsigned int y1 = std::min(y0 + 1, kN - 1);
		auto interpolate = [](float a, float b, float t) {
			return std::fma(1.0f - t, a, t * b);
		};
		for (unsigned int c = 0; c < 2; c++) {
			const float *p = lut_.data() + c * kN * kN;
			float lo = interpolate(p[x0 + kN * y0], p[x1 + kN * y0], x - x0);
			float hi = interpolate(p[x0 + kN * y1], p[x1 + kN * y1], x - x0);
			(*rgb)[2 * c] = green * cellExpNegative(interpolate(lo, hi, y - y0));
		}
	}
	if (!std::all_of(rgb->begin(), rgb->end(), [](double v) { return v > 0 && v < 1; }))
		*rgb = {};
}

std::array<double, 2> ColorCalibration::backwardUv(const std::array<double, 2> &uv) const
{
	if (!active_)
		return uv;

	std::array<double, 2> x = uv;
	for (unsigned int iteration = 0; iteration < 32; iteration++) {
		auto y = forwardUv(x);
		double fu = y[0] - uv[0], fv = y[1] - uv[1];
		if (std::fabs(fu) + std::fabs(fv) < 1e-12)
			break;

		double sum = 0;
		std::array<double, 2> residual{}, sumDerivative{};
		std::array<std::array<double, 2>, 2> derivative{};
		for (size_t i = 0; i < references_.size(); i++) {
			double du = x[0] - references_[i][0];
			double dv = x[1] - references_[i][1];
			double distance = std::sqrt(du * du + dv * dv);
			double weight = std::exp(-distance / sigma_);
			sum += weight;
			for (unsigned int row = 0; row < 2; row++)
				residual[row] += weight * warp_[i][row];
			if (!(distance > 0))
				continue;
			std::array<double, 2> dk{ -weight * du / (sigma_ * distance),
						 -weight * dv / (sigma_ * distance) };
			for (unsigned int col = 0; col < 2; col++) {
				sumDerivative[col] += dk[col];
				for (unsigned int row = 0; row < 2; row++)
					derivative[row][col] += warp_[i][row] * dk[col];
			}
		}
		if (!(sum > 0))
			break;

		std::array<std::array<double, 2>, 2> jacobian{ { { 1.0, 0.0 }, { 0.0, 1.0 } } };
		for (unsigned int row = 0; row < 2; row++)
			for (unsigned int col = 0; col < 2; col++)
				jacobian[row][col] += derivative[row][col] / sum -
						      residual[row] * sumDerivative[col] / (sum * sum);

		double a = jacobian[0][0], b = jacobian[0][1];
		double c = jacobian[1][0], d = jacobian[1][1];
		double det = a * d - b * c;
		if (!std::isfinite(det) || std::fabs(det) < 1e-15)
			break;
		double stepU = (-d * fu + b * fv) / det;
		double stepV = (c * fu - a * fv) / det;
		x = { x[0] + stepU, x[1] + stepV };
		if (std::fabs(stepU) + std::fabs(stepV) < 1e-12)
			break;
	}
	return x;
}

/*
 * The LUT file: a header of the (R/G, B/G) bounds, the plane width and
 * height, eleven anchor records {CCT, R/G, B/G, column, row, columns and rows
 * to the previous anchor, R/G and B/G per column and row}, padding to 0x1cc
 * bytes, then a uint16 CCT plane and an int16 tint plane, row-major.
 */
bool CctLut::init(const std::vector<uint8_t> &file)
{
	constexpr size_t kHeader = 0x1cc;
	if (file.size() < kHeader)
		return false;
	const uint8_t *p = file.data();
	auto f32 = [&](size_t o) {
		float v;
		memcpy(&v, p + o, 4);
		return v;
	};
	auto i32 = [&](size_t o) { return static_cast<int32_t>(read32(p + o)); };

	rgMin_ = f32(0);
	rgMax_ = f32(4);
	bgMin_ = f32(8);
	bgMax_ = f32(12);
	cols_ = i32(16);
	rows_ = i32(20);
	if (cols_ <= 0 || rows_ <= 0 ||
	    file.size() != kHeader + 4 * static_cast<size_t>(cols_) * rows_)
		return false;

	for (unsigned int k = 0; k < anchors_.size(); k++) {
		size_t o = 0x18 + 0x24 * k;
		anchors_[k] = { i32(o), f32(o + 4), f32(o + 8), i32(o + 12), i32(o + 16),
				f32(o + 28), f32(o + 32) };
		if (k < 10 && !(anchors_[k].rgStep != 0 && anchors_[k].bgStep != 0))
			return false;
	}

	size_t n = static_cast<size_t>(cols_) * rows_;
	cct_.resize(n);
	tint_.resize(n);
	memcpy(cct_.data(), p + kHeader, 2 * n);
	memcpy(tint_.data(), p + kHeader + 2 * n, 2 * n);
	return true;
}

/*
 * Piecewise-linear axes through the first ten anchors: R/G rises and B/G
 * falls with falling CCT. Segment k ends at anchor k and is walked with
 * anchor k's step; beyond anchor 9 the last step continues.
 */
int CctLut::index(double rg, double bg) const
{
	float r = std::min(std::max(static_cast<float>(rg), rgMin_), rgMax_);
	float b = std::min(std::max(static_cast<float>(bg), bgMin_), bgMax_);

	unsigned int u = 0;
	while (u < 10 && anchors_[u].rg <= r)
		u++;
	unsigned int v = 0;
	while (v < 10 && b <= anchors_[v].bg)
		v++;

	float col, row;
	if (u == 0)
		col = (r - rgMin_) * (1.0f / anchors_[0].rgStep);
	else
		col = (r - anchors_[u - 1].rg) * (1.0f / anchors_[std::min(u, 9u)].rgStep) +
		      static_cast<float>(anchors_[u - 1].col);

	if (v == 0)
		row = (b - bgMax_) * (1.0f / anchors_[0].bgStep) + static_cast<float>(rows_ - 1);
	else
		row = (b - anchors_[v - 1].bg) * (1.0f / anchors_[std::min(v, 9u)].bgStep) +
		      static_cast<float>(anchors_[v - 1].row);

	return static_cast<int>(col + 0.5f) + cols_ * static_cast<int>(row + 0.5f);
}

std::pair<unsigned int, int> CctLut::lookup(double rg, double bg) const
{
	int i = index(rg, bg);
	if (i < 0 || static_cast<size_t>(i) >= cct_.size())
		i = std::clamp<int>(i, 0, cct_.size() - 1);
	return { cct_[i], tint_[i] };
}

std::vector<std::array<double, 3>> CctLut::anchors() const
{
	std::vector<std::array<double, 3>> a;
	for (const Anchor &anchor : anchors_)
		a.push_back({ static_cast<double>(anchor.cct), anchor.rg, anchor.bg });
	return a;
}

void Convergence::init(const std::array<float, 4> &ratios, float threshold)
{
	ratios_ = ratios;
	threshold_ = threshold;
	reset();
}

void Convergence::reset(unsigned int switchFrame)
{
	state_ = {};
	started_ = false;
	switchFrame_ = switchFrame;
	prev_.reset();
	count_ = 0;
	converged_ = false;
}

float Convergence::converge(const std::array<float, 3> &gains, unsigned int frame, int flash)
{
	if (!started_) {
		state_ = gains;
		started_ = true;
		return state_[0];
	}

	float ratio;
	if (frame < 30)
		ratio = ratios_[0];
	else if (frame < switchFrame_ || switchFrame_ + 30 <= frame)
		ratio = (flash & ~1) == 4 ? ratios_[2] : ratios_[1];
	else
		ratio = ratios_[3];
	for (unsigned int i = 0; i < 3; i++)
		if (gains[i] != state_[i])
			state_[i] = state_[i] + ratio * (gains[i] - state_[i]);
	return state_[0];
}

void Convergence::check(float rg, float bg)
{
	if (!prev_) {
		converged_ = false;
		count_ = 0;
	} else if (std::fabs(rg - (*prev_)[0]) >= threshold_ || std::fabs(bg - (*prev_)[1]) >= threshold_) {
		converged_ = false;
		count_ = 0;
	} else if (count_ < 3) {
		converged_ = false;
		count_++;
	} else {
		converged_ = true;
	}
	prev_ = { rg, bg };
}

float truncatedMean(std::vector<float> history, int n)
{
	if (n < 1 || history.empty())
		return 0;
	size_t first = 0, count = history.size();
	if (static_cast<size_t>(n) < history.size()) {
		std::sort(history.begin(), history.end());
		first = (history.size() - n) / 2;
		count = n;
	}
	float sum = 0;
	for (size_t i = first; i < first + count; i++)
		sum = sum + history[i];
	return sum / static_cast<float>(count);
}

GreyAnalyser::Row GreyAnalyser::blend(const std::vector<Row> &rows, double key)
{
	/* ghawb::FindIndex over descending keys, clamped at both ends */
	size_t i = 0;
	while (i < rows.size() && key < rows[i][0])
		i++;
	if (i == 0)
		return rows.front();
	if (i == rows.size())
		return rows.back();
	const Row &a = rows[i - 1], &b = rows[i];
	const double t = (key - b[0]) / (a[0] - b[0]);
	Row out(a.size());
	for (size_t k = 0; k < out.size(); k++)
		out[k] = b[k] + t * (a[k] - b[k]);
	return out;
}

/*
 * The section, all float32: the window, the four ratios, then four tables of
 * rows {brightness value, values...}, each after its row count and the count
 * of values per row: ranges, weights (after them the CCTs), trust, shares.
 */
bool GreyAnalyser::init(const TableFile &tables)
{
	window_ = 0;
	std::vector<float> v;
	if (!tables.get("awb.video", TableFile::Float32, 0, &v))
		return false;

	size_t o = 5;
	auto rows = [&](size_t group, std::vector<Row> *out) {
		out->clear();
		if (v.size() < o + 2)
			return size_t(0);
		const float n = v[o], values = v[o + 1];
		o += 2;
		if (!(n >= 1 && n <= 64 && values >= group && values <= 256) ||
		    static_cast<size_t>(values) % group ||
		    v.size() - o < static_cast<size_t>(n) * (static_cast<size_t>(values) + 1))
			return size_t(0);
		for (size_t i = 0; i < static_cast<size_t>(n); i++) {
			out->emplace_back(v.begin() + o, v.begin() + o + static_cast<size_t>(values) + 1);
			o += static_cast<size_t>(values) + 1;
			if (i && !(out->at(i)[0] < out->at(i - 1)[0]))
				return size_t(0);
		}
		return static_cast<size_t>(values);
	};

	if (v.size() < 5 || !std::all_of(v.begin(), v.end(), [](float x) { return std::isfinite(x); }) ||
	    !(v[0] >= 1 && v[0] <= 120) ||
	    !std::all_of(v.begin() + 1, v.begin() + 5, [](float x) { return x > 0 && x <= 1; }) ||
	    !rows(4, &region_))
		return false;
	const size_t ccts = rows(1, &weight_);
	if (!ccts || v.size() - o < ccts)
		return false;
	ccts_.assign(v.begin() + o, v.begin() + o + ccts);
	o += ccts;
	if (!std::is_sorted(ccts_.rbegin(), ccts_.rend()) || rows(1, &trust_) != 1 ||
	    !rows(2, &share_) || o != v.size())
		return false;
	/* A negative weight would put the weighted mean outside the cells */
	for (const Row &row : weight_)
		if (std::any_of(row.begin() + 1, row.end(), [](double w) { return w < 0; }))
			return false;
	for (const Row &row : trust_)
		if (row[1] < 0 || row[1] > 1)
			return false;

	std::copy(v.begin() + 1, v.begin() + 5, ratios_.begin());
	window_ = v[0];
	return true;
}

void GreyAnalyser::config(double bv, unsigned int cells)
{
	ranges_ = blend(region_, bv);
	shares_ = blend(share_, bv);
	brightnessTrust_ = blend(trust_, bv)[1];
	const Row weight = blend(weight_, bv);
	weights_.clear();
	for (size_t i = 0; i < ccts_.size(); i++)
		weights_.push_back({ ccts_[i], weight[i + 1] });
	cells_ = cells;
	grey_ = 0;
	sum_ = rg_ = bg_ = 0;
}

void GreyAnalyser::add(double rg, double bg, unsigned int cct, int tint)
{
	/* GreyRegion::IsInside: ranges by falling CCT, blended where two overlap */
	for (size_t i = 1; i < ranges_.size(); i += 4) {
		const double *r = &ranges_[i];
		if (cct > r[0] || cct < r[1])
			continue;
		double lo = r[2], hi = r[3];
		if (i + 4 < ranges_.size() && cct <= r[4]) {
			const double t = r[1] != r[4] ? (cct - r[1]) / (r[4] - r[1]) : 0.5;
			lo = r[6] + t * (r[2] - r[6]);
			hi = r[7] + t * (r[3] - r[7]);
		}
		if (lo == hi || tint < lo || tint > hi)
			return;

		const double w = blend(weights_, cct)[1];
		grey_++;
		sum_ += w;
		rg_ += w * rg;
		bg_ += w * bg;
		return;
	}
}

std::optional<std::array<double, 2>> GreyAnalyser::decision() const
{
	if (!cells_ || !(sum_ > 0))
		return std::nullopt;

	/* CalculateTrustLevelStats: no trust up to the first share, rising from there */
	if (shares_[2] <= 0 && static_cast<double>(grey_) / cells_ <= shares_[1])
		return std::nullopt;
	return std::array<double, 2>{ rg_ / sum_, bg_ / sum_ };
}

bool Preference::init(const std::vector<uint8_t> &block)
{
	/* enable, rows; a row: BV x 100, CCTs, 11 x (hi, lo, tints, 3 x (lo, hi, red, blue)) */
	constexpr size_t kHeader = 8, kRow = 0x29c, kCct = 0x3c, kTint = 0x10;
	auto word = [&](size_t o) { return static_cast<int32_t>(read32(block.data() + o)); };
	auto real = [&](size_t o) { return static_cast<double>(std::bit_cast<float>(read32(block.data() + o))); };

	rows_.clear();
	if (block.size() <= kHeader || (block.size() - kHeader) % kRow || word(0) != 1 ||
	    static_cast<size_t>(word(4)) != (block.size() - kHeader) / kRow)
		return false;

	std::vector<std::pair<int, std::vector<Range<Tints>>>> rows;
	/* Stock lists the bright rows first */
	for (size_t r = block.size() - kRow; r >= kHeader && r < block.size(); r -= kRow) {
		const int ccts = word(r + 4);
		if (ccts < 1 || ccts > 11 || (!rows.empty() && word(r) <= rows.back().first))
			return false;
		rows.push_back({ word(r), {} });
		/* The stock list runs from cold to warm, and stock walks it backwards */
		for (int i = ccts - 1; i >= 0; i--) {
			const size_t c = r + 8 + i * kCct;
			const int tints = word(c + 8);
			if (word(c + 4) > word(c) || tints < 1 || tints > 3)
				return false;
			Tints values;
			for (int j = 0; j < tints; j++) {
				const size_t t = c + 12 + j * kTint;
				const Factors f{ real(t + 8), real(t + 12) };
				if (word(t) > word(t + 4) || !(f[0] > 0 && f[0] < 8 && f[1] > 0 && f[1] < 8))
					return false;
				values.push_back({ word(t), word(t + 4), f });
			}
			rows.back().second.push_back({ word(c + 4), word(c), values });
		}
	}
	rows_ = std::move(rows);
	return true;
}

/*
 * FindIndexInOverlapRange: the first range with \a x in it, blended with the
 * next one where the two overlap; the nearest end outside of all.
 */
template<typename T, typename F>
Preference::Factors Preference::blend(const std::vector<Range<T>> &ranges, int x, F value)
{
	size_t i = 0;
	if (x >= ranges[0].lo)
		while (i + 1 < ranges.size() && (x < ranges[i].lo || x > ranges[i].hi))
			i++;
	Factors a = value(ranges[i].value);
	if (i + 1 < ranges.size() && x >= ranges[i + 1].lo && x <= ranges[i + 1].hi &&
	    ranges[i].hi > ranges[i + 1].lo) {
		const Factors b = value(ranges[i + 1].value);
		const double t = (static_cast<double>(x) - ranges[i + 1].lo) / (static_cast<double>(ranges[i].hi) - ranges[i + 1].lo);
		for (unsigned int c = 0; c < 2; c++)
			a[c] += (b[c] - a[c]) * t;
	}
	return a;
}

/* AdaptivePreference::Adjust */
std::array<double, 2> Preference::adjust(int bv, int cct, int tint) const
{
	if (rows_.empty())
		return { 1, 1 };
	auto at = [&](const std::vector<Range<Tints>> &row) {
		return blend(row, cct, [&](const Tints &tints) {
			return blend(tints, tint, [](const Factors &f) { return f; });
		});
	};
	size_t i = 0;
	while (i < rows_.size() && rows_[i].first < bv)
		i++;
	if (!i || i == rows_.size())
		return at(rows_[i ? i - 1 : 0].second);
	const Factors a = at(rows_[i - 1].second), b = at(rows_[i].second);
	const double t = (static_cast<double>(bv) - rows_[i - 1].first) / (static_cast<double>(rows_[i].first) - rows_[i - 1].first);
	return { a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t };
}

bool GoogleAwb::init(const TableFile &tables)
{
	std::vector<float> bright, limit, trust, ccm;
	std::vector<uint8_t> lutFile;
	if (!ffcc.init(tables) || !calibration.init(tables) ||
	    !tables.get("awb.brightness", TableFile::Float32, 2, &bright) ||
	    !tables.get("awb.lut", TableFile::Uint8, 0, &lutFile) || !lut.init(lutFile) ||
	    !tables.get("awb.trust", TableFile::Float32, 0, &trust) || trust.size() % 2 ||
	    !tables.get("awb.ccm", TableFile::Float32, 0, &ccm) || ccm.empty() || ccm.size() % 13)
		return false;

	fNumber_ = bright[0];
	brightnessK_ = bright[1];
	if (tables.get("awb.brightlimit", TableFile::Float32, 1, &limit))
		brightLimit_ = limit[0];
	std::vector<float> start;
	startGains.reset();
	if (tables.get("awb.start", TableFile::Float32, 3, &start) &&
	    std::all_of(start.begin(), start.end(), [](float g) { return g > 0 && std::isfinite(g); }))
		startGains = { start[0], start[1], start[2] };

	trust_.clear();
	for (size_t i = 0; i < trust.size(); i += 2)
		trust_.push_back({ trust[i], trust[i + 1] });

	/*
	 * Convergence tuning: the four smoothing coefficients, then a count and
	 * (BV lo, BV hi, threshold) per range of the converged check.
	 */
	std::vector<float> conv;
	if (!tables.get("awb.converge", TableFile::Float32, 0, &conv) || conv.size() < 6 ||
	    conv.size() != 5 + 3 * static_cast<size_t>(conv[4]) || conv[4] < 1)
		return false;
	thresholds_.clear();
	for (size_t i = 5; i < conv.size(); i += 3)
		thresholds_.push_back({ std::min(conv[i], conv[i + 1]), std::max(conv[i], conv[i + 1]), conv[i + 2] });
	ratios_ = { conv[0], conv[1], conv[2], conv[3] };
	convergence_.init(ratios_, static_cast<float>(thresholds_[0][2]));
	preferred_ = convergence_;
	grey_.init(tables);
	std::vector<uint8_t> preference;
	preference_.init(tables.get("awb.preference", TableFile::Uint8, 0, &preference)
				 ? preference : std::vector<uint8_t>{});
	videoPreference_.init(tables.get("awb.preference.video", TableFile::Uint8, 0, &preference)
				      ? preference : std::vector<uint8_t>{});

	/* The stock tuning blocks: each brings its own preference and matrices */
	for (unsigned int video = 0; video < 2; video++) {
		std::vector<uint8_t> block;
		if (tables.get(video ? "awb.ghawb.video" : "awb.ghawb", TableFile::Uint8, 0, &block) &&
		    ghawb_[video].init(block))
			(video ? videoPreference_ : preference_).init(ghawb_[video].preference());
	}
	if (!ghawb_[0].valid() || !ghawb_[1].valid())
		ghawb_ = {};

	/* Records of lux lo, hi, CCT lo, hi, 3x3; grouped by lux region in file order */
	ccms_.clear();
	for (size_t i = 0; i < ccm.size(); i += 13) {
		std::array<double, 2> lux{ ccm[i], ccm[i + 1] };
		if (ccms_.empty() || ccms_.back().lux != lux)
			ccms_.push_back({ lux, {} });
		std::array<double, 9> m;
		std::copy(ccm.begin() + i + 4, ccm.begin() + i + 13, m.begin());
		ccms_.back().ccts.push_back({ { ccm[i + 2], ccm[i + 3] }, m });
	}

	reset();
	return true;
}

void GoogleAwb::reset()
{
	ffcc.reset();
	decision_.reset();
	convergence_.reset();
	preferred_.reset();
	bvHistory_.clear();
	decisions_.clear();
	ccts_.clear();
	ccm_.reset();
	frame_ = 0;
}

std::array<double, 9> GoogleAwb::ccm(double luxIndex, double cct) const
{
	auto inRegion = [&](const CcmRegion &region) {
		std::vector<std::array<double, 2>> ranges;
		for (const auto &entry : region.ccts)
			ranges.push_back(entry.first);
		auto [a, b, t] = regionBlend(ranges, cct);
		std::array<double, 9> m;
		for (unsigned int i = 0; i < 9; i++)
			m[i] = region.ccts[a].second[i] * (1 - t) + region.ccts[b].second[i] * t;
		return m;
	};

	std::vector<std::array<double, 2>> lux;
	for (const CcmRegion &region : ccms_)
		lux.push_back(region.lux);
	auto [a, b, t] = regionBlend(lux, luxIndex);
	std::array<double, 9> ma = inRegion(ccms_[a]), mb = inRegion(ccms_[b]);
	for (unsigned int i = 0; i < 9; i++)
		ma[i] = ma[i] * (1 - t) + mb[i] * t;
	return ma;
}

/*
 * AverageBrightnessValue: trimmed mean of the BV history, truncated to an
 * integer (BV x 100). Without a new value the last one counts again, as in
 * the stock GHAWBCore::UpdateBrightnessValue.
 */
double GoogleAwb::filterBv(std::optional<double> bv)
{
	/* approx: the history depth and the number of kept entries are tuning of the wrapper */
	constexpr size_t kDepth = 5;
	constexpr int kKeep = 3;
	bvHistory_.push_back(bv ? static_cast<float>(static_cast<int>(*bv * 100)) : bvHistory_.back());
	if (bvHistory_.size() > kDepth)
		bvHistory_.pop_front();
	return static_cast<int>(truncatedMean({ bvHistory_.begin(), bvHistory_.end() }, kKeep)) / 100.0;
}

std::optional<AwbResult> GoogleAwb::process(const Ghawb &tuning, const AwbStats &stats, double bv,
					    const std::vector<Ghawb::Cell> &cells,
					    const std::function<std::array<double, 2>()> &estimator)
{
	auto keep = [](auto &history, const auto &value, size_t n) {
		history.push_back(value);
		while (history.size() > n)
			history.pop_front();
	};
	const Ghawb::Windows windows = tuning.windows(stats.torch);

	/* UpdateBrightnessValue: without a new one the last counts again */
	keep(bvHistory_, stats.bv || bvHistory_.empty() ? Ghawb::key(bv) : bvHistory_.back(), windows.bv);
	const int key = truncatedMean({ bvHistory_.begin(), bvHistory_.end() }, windows.bvKept);

	Ghawb::Decision estimate;
	if (const float trust = tuning.ffccTrust(key, stats.torch); trust > 0) {
		const std::array<double, 2> rgbg = estimator();
		estimate = { static_cast<float>(rgbg[0]), static_cast<float>(rgbg[1]), trust };
	}
	/* When FrameAnalysis fails, Process sends its last gains again and moves nothing */
	const auto decision = tuning.decide(key, cells, lut, estimate);
	if (!decision || !((*decision)[0] > 0 && (*decision)[1] > 0) || !std::isfinite((*decision)[0]) ||
	    !std::isfinite((*decision)[1]))
		return std::nullopt;

	/* AverageAlgorithmDecision */
	keep(decisions_, std::array<double, 2>{ (*decision)[0], (*decision)[1] }, windows.decision);
	std::array<float, 2> mean{};
	for (const auto &d : decisions_)
		for (unsigned int c = 0; c < 2; c++)
			mean[c] += static_cast<float>(d[c]) / decisions_.size();
	decision_ = { mean[0], mean[1] };
	const auto [cct, tint] = lut.lookup(mean[0], mean[1]);

	convergence_.setThreshold(tuning.threshold(key, stats.torch));
	convergence_.check(mean[0], mean[1]);

	/* AdaptivePreference, ConvergeGain, GainNormalize */
	const std::array<double, 2> preference =
		(&tuning == &ghawb_[1] ? videoPreference_ : preference_).adjust(key, cct, tint);
	const std::array<float, 5> ratios = tuning.ratios();
	preferred_.setRatios({ ratios[0], ratios[1], ratios[2], ratios[3] });
	preferred_.converge({ static_cast<float>(preference[0] / mean[0]), 1.0f,
			      static_cast<float>(preference[1] / mean[1]) },
			    frame_++, stats.torch ? 4 : 0);
	const std::array<float, 3> &gains = preferred_.state();
	const float least = std::min({ gains[0], gains[1], gains[2] });
	AwbResult result;
	for (unsigned int c = 0; c < 3; c++)
		result.gains[c] = std::clamp(gains[c] / least, 1.0f, 8.0f);

	/* AverageTemporalDecisionCct, SelectCCM, ConvergeCcm */
	keep(ccts_, static_cast<int>(cct), windows.cct);
	result.cct = static_cast<unsigned int>(std::accumulate(ccts_.begin(), ccts_.end(), 0.0f) / ccts_.size());
	result.tint = tint;
	const std::array<float, 9> matrix = tuning.ccm(key, result.cct);
	if (!ccm_)
		ccm_ = matrix;
	for (unsigned int i = 0; i < 9; i++) {
		(*ccm_)[i] += ratios[4] * (matrix[i] - (*ccm_)[i]);
		result.ccm[i] = (*ccm_)[i];
	}

	result.bv = key / 32.0 - 32;
	result.trust = estimate.trust;
	result.ffccGains = {};
	if (estimate.trust > 0)
		result.ffccGains = { 1.0 / estimate.rg, 1.0 / estimate.bg };
	result.converged = convergence_.converged();
	return result;
}

std::optional<AwbResult> GoogleAwb::process(const AwbStats &stats)
{
	constexpr size_t kRegionSize = 48;
	const unsigned int n = stats.cols * stats.rows;
	const double range = stats.white - stats.black;
	if (!n || !(range > 0) || !(stats.exposureTime > 0) || !(stats.gain > 0))
		return std::nullopt;

	/*
	 * HybridAwbHelperImpl::Run normalizes by (1 << bitDepth) - 1.
	 * QCIS supplies 14-bit region means after black processing. Do not
	 * subtract the residual sensor pedestal again for the stock LUT.
	 * The grey analyser still uses the measured signal levels.
	 */
	constexpr float kQcisMax = (1 << 14) - 1;
	const bool calibrated = calibration.hasLut();
	const double black = calibrated ? 0 : stats.black;
	const double span = calibrated ? kQcisMax : range;

	std::vector<std::array<double, 3>> rgb(n);
	/* Stock FFCC uses the whole grid, including black neighbours and
	 * bright cells. Only the grey analyser rejects bright cell means.
	 */
	const std::vector<uint8_t> mask(n, 1);
	double lumaSum = 0;
	unsigned int lumaCells = 0;
	/* approx: grey-region analyser (not lifted), grey world of mid-level cells */
	std::array<double, 3> grey{};
	unsigned int greyCells = 0;
	const Ghawb &tuning = ghawb_[stats.video];
	std::vector<Ghawb::Cell> cells;
	const bool video = stats.video && grey_.valid();
	/* (R/G, B/G) of the cells for the video tuning, which needs the brightness first */
	std::vector<std::array<double, 2>> ratios;

	for (unsigned int i = 0; i < n; i++) {
		const uint8_t *r = stats.regions + i * kRegionSize;
		/* R, B, Gr, Gb */
		std::array<double, 4> mean, all;
		std::array<float, 4> cell{}, raw{}, counts{};
		bool complete = true, seen = true;
		for (unsigned int c = 0; c < 4; c++) {
			uint32_t sum = read32(r + 4 * c);
			uint16_t count = read16(r + 16 + 2 * c);
			uint32_t satSum = read32(r + 24 + 4 * c);
			uint16_t satCount = read16(r + 40 + 2 * c);
			mean[c] = count ? (static_cast<double>(sum) / count - stats.black) / range : 0;
			all[c] = count + satCount
				       ? ((static_cast<double>(sum) + satSum) / (count + satCount) -
					  black) / span
				       : 0;
			if (calibrated)
				cell[c] = count ? static_cast<float>(sum) / count / kQcisMax : 0;
			raw[c] = sum;
			counts[c] = count;
			complete &= count > 0;
			seen &= count + satCount > 0;
		}
		if (tuning.valid()) {
			/* StatsBayer: the means of the pixels that are not saturated */
			auto of = [](float sum, float count) { return count > 0 ? sum / count : 0.0f; };
			cells.push_back({ of(raw[0], counts[0]), of(raw[2] + raw[3], counts[2] + counts[3]),
					  of(raw[1], counts[1]) });
		}
		rgb[i] = { std::max(mean[0], 0.0), std::max((mean[2] + mean[3]) / 2, 0.0),
			   std::max(mean[1], 0.0) };
		/*
		 * The ISP moves pixels above its bright threshold into the
		 * saturated sums. approx: a cell whose mean is bright all the
		 * same, or from a driver without this split, is left out.
		 */
		bool greyCandidate = complete && std::max({ mean[0], mean[1], mean[2], mean[3] }) < brightLimit_;

		if (seen) {
			double g = (all[2] + all[3]) / 2;
			lumaSum += 0.2126 * all[0] + 0.7152 * g + 0.0722 * all[1];
			lumaCells++;
		}

		const auto &p = rgb[i];
		if (video && greyCandidate && std::min({ p[0], p[1], p[2] }) > 0)
			ratios.push_back({ p[0] / p[1], p[2] / p[1] });
		if (greyCandidate && std::min({ p[0], p[1], p[2] }) > 0.02 &&
		    std::max({ p[0], p[1], p[2] }) < 0.95) {
			for (unsigned int c = 0; c < 3; c++)
				grey[c] += p[c];
			greyCells++;
		}
		if (calibrated)
			rgb[i] = { cell[0], (cell[2] + cell[3]) * 0.5f, cell[1] };
	}
	if (!lumaCells)
		return std::nullopt;

	/* Scene brightness, ln(luma / (t g K / N^2) + FLT_EPSILON) */
	/* Empty cells contribute zero but still count toward grid area. */
	double luma = lumaSum / n;
	double logBrightness = std::log(luma / (stats.exposureTime * stats.gain * brightnessK_ /
						(fNumber_ * fNumber_)) +
					1.1920929e-07);

	/*
	 * approx: APEX brightness value from the same luma when AE gives none,
	 * with ISO 100 at unity gain and an 18% grey reference.
	 */
	auto estimatedBv = [&] {
		return std::log2(fNumber_ * fNumber_) + std::log2(1 / stats.exposureTime) -
		       std::log2(stats.gain * 100 * 0.32) + std::log2(luma / 0.18);
	};
	/* The illuminant (R/G, B/G) of the FFCC: statistics into golden space, the estimate back */
	auto estimate = [&] {
		std::vector<std::array<double, 3>> golden = rgb;
		for (auto &value : golden)
			calibration.transformRgbToGolden(&value);
		const std::array<double, 2> uv = calibration.backwardUv(
			ffcc.estimate(golden, mask, stats.cols, stats.rows, logBrightness, stats.faces));
		return std::array<double, 2>{ std::exp(-uv[0]), std::exp(-uv[1]) };
	};
	/*
	 * approx: without the AE's lux index, one BV step is log(2) / log(1.03)
	 * lux index steps, anchored so that BV 10 (daylight) gives the stock
	 * bright CCM region end (88).
	 */
	auto lux = [&](double value) {
		return stats.luxIndex.value_or(88 + (10 - value) * std::log(2.0) / std::log(1.03));
	};
	if (tuning.valid()) {
		auto result = process(tuning, stats, stats.bv.value_or(estimatedBv()), cells, estimate);
		if (result)
			result->luxIndex = lux(result->bv);
		return result;
	}

	double bv = stats.bv || (video && !bvHistory_.empty()) ? filterBv(stats.bv) : estimatedBv();

	if (video) {
		grey_.config(bv, n);
		for (const auto &[rg, bg] : ratios) {
			const auto [cct, tint] = lut.lookup(rg, bg);
			grey_.add(rg, bg, cct, tint);
		}
	}

	const std::array<double, 2> ffccRgBg = estimate();

	/*
	 * Trust-weighted mean of the analysers in (R/G, B/G). FFCC's trust
	 * follows the brightness value; approx: the grey analyser stands in for
	 * the stock grey, outdoor and face analysers with the remaining trust.
	 */
	double trust = interpolate(trust_, bv);
	double greyTrust = greyCells ? 1 - trust : 0;
	double total = trust + greyTrust;
	std::array<double, 2> rgbg;
	if (total > 0) {
		rgbg = { trust * ffccRgBg[0], trust * ffccRgBg[1] };
		if (greyTrust > 0) {
			rgbg[0] += greyTrust * grey[0] / grey[1];
			rgbg[1] += greyTrust * grey[2] / grey[1];
		}
		rgbg = { rgbg[0] / total, rgbg[1] / total };
	} else if (decision_) {
		rgbg = *decision_;
	} else {
		return std::nullopt;
	}

	/*
	 * The stock video tuning turns FFCC off: the grey cells decide. When no
	 * analyser has trust, FrameAnalysis (0x125804) fails the frame, and
	 * GHAWBCore::Process sends its last gains again: the start gains until
	 * a first decision. Neither the averaging nor the convergence moves.
	 * AverageAlgorithmDecision takes the plain mean of the last decisions.
	 * approx: the outdoor analysers that take over in daylight are not
	 * lifted, the estimate above stands in for them with the trust the grey
	 * one leaves.
	 */
	convergence_.setRatios(video ? grey_.ratios() : ratios_);
	preferred_.setRatios(video ? grey_.ratios() : ratios_);
	if (video) {
		const double outdoor = 1 - grey_.brightnessTrust();
		const auto decision = grey_.decision();
		if (!decision && outdoor <= 0)
			return std::nullopt;
		for (unsigned int c = 0; decision && c < 2; c++)
			rgbg[c] = outdoor * rgbg[c] + (1 - outdoor) * (*decision)[c];
		/* Stock fails the frame for a decision that is not positive, too */
		if (!std::all_of(rgbg.begin(), rgbg.end(), [](double x) { return x > 0 && std::isfinite(x); }))
			return std::nullopt;
		decisions_.push_back(rgbg);
		while (decisions_.size() > (stats.torch ? 1 : grey_.window()))
			decisions_.pop_front();
		rgbg = {};
		for (const auto &d : decisions_)
			for (unsigned int c = 0; c < 2; c++)
				rgbg[c] += d[c] / decisions_.size();
	} else {
		decisions_.clear();
	}

	/*
	 * ConvergeGain on the linear gains (stock order: before GainNormalize),
	 * CheckRgBgConverged on the decision. approx: outside the video tuning
	 * the decision enters the convergence as it is, without the stock
	 * averaging window.
	 */
	{
		double th = thresholds_.back()[2], nearest = 1e30;
		for (const auto &entry : thresholds_) {
			const double distance = std::max({ entry[0] - bv, bv - entry[1], 0.0 });
			if (distance < nearest) {
				nearest = distance;
				th = entry[2];
			}
		}
		convergence_.setThreshold(static_cast<float>(th));
	}
	convergence_.check(static_cast<float>(rgbg[0]), static_cast<float>(rgbg[1]));
	/*
	 * GHAWBCore::Process: the preference goes on the gains before
	 * ConvergeGain; the CCT and the tint stay those of the decision. So it
	 * converges beside the gains without it, which the rest goes by.
	 */
	const auto [cct, tint] = lut.lookup(rgbg[0], rgbg[1]);
	const std::array<double, 2> preference =
		(video ? videoPreference_ : preference_).adjust(std::lround(bv * 100), cct, tint);
	const int flash = stats.torch ? 4 : 0;
	convergence_.converge({ static_cast<float>(1 / rgbg[0]), 1.0f, static_cast<float>(1 / rgbg[1]) },
			      frame_, flash);
	preferred_.converge({ static_cast<float>(preference[0] / rgbg[0]), 1.0f,
			      static_cast<float>(preference[1] / rgbg[1]) },
			    frame_++, flash);
	const std::array<float, 3> &smoothed = convergence_.state();
	rgbg = { static_cast<double>(smoothed[1]) / smoothed[0], static_cast<double>(smoothed[1]) / smoothed[2] };

	AwbResult result;
	/* GainNormalize: the smallest gain to 1, clamped */
	constexpr double kMaxGain = 8.0;
	const std::array<float, 3> &preferred = preferred_.state();
	std::array<double, 3> g{ static_cast<double>(preferred[0]) / preferred[1], 1.0,
				 static_cast<double>(preferred[2]) / preferred[1] };
	double m = std::min({ g[0], g[1], g[2], 1.0 });
	for (unsigned int c = 0; c < 3; c++)
		result.gains[c] = std::min(g[c] / m, kMaxGain);

	decision_ = rgbg;
	std::tie(result.cct, result.tint) = lut.lookup(rgbg[0], rgbg[1]);

	result.luxIndex = lux(bv);
	result.ccm = ccm(result.luxIndex, result.cct);
	result.bv = bv;
	result.trust = trust;
	result.ffccGains = { 1 / ffccRgBg[0], 1 / ffccRgBg[1] };
	result.converged = convergence_.converged();
	return result;
}

} /* namespace libcamera::ipa::camss::google */
