/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * The motion of the whole picture between two frames, from the block vectors of
 * the motion estimation (LRME), as stock (RANSACNode::ExecuteProcessRequest()):
 * a rotation, scale and shift that most blocks agree on, how far it can be
 * trusted, and the lookup table that lets the temporal filter fetch the previous
 * frame with it.
 *
 * From the Galaxy A52 port of the same code (camss_ransac.py, camss_ica.py and
 * ipe_motion.cpp of linux-a52q), which is checked against stock captures; the
 * size of the picture is a parameter here. Built with -ffp-contract=off: the
 * original rounds each operation.
 */

#include <algorithm>
#include <float.h>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include "camss_motion.h"

namespace libcamera::camss {

namespace {

/* A block and the vector of one */
constexpr int kStepX = 12;
constexpr int kStepY = 8;
constexpr unsigned int kVector = 6;

struct Point {
	float x, y;
};

struct Entry {
	Point t, r;
	bool valid;
};

/* 3x3, row major. */
using Matrix = std::array<float, 9>;

const Matrix kIdentity = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
const std::array<double, 9> kIdentityTransform = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
/* 1e-7f */
constexpr float kTiny = 0x1.ad7f2ap-24f;
/* log(1e-4) */
constexpr double kLog1e4 = -0x1.26bb1bbb55515p+3;

/* decode_lrme(): vectors of three s16 (mvx, mvy, value). */
std::vector<Entry> decode(const uint8_t *buf, const Size &size)
{
	const int width = size.width, height = size.height;
	std::vector<Entry> out;
	for (int y = 0; y < height; y += kStepY) {
		float yv = std::min(y, height - 8) + 4;
		for (int x = 0; x < width; x += kStepX, buf += kVector) {
			float xv = std::min(x, width - 12) + 6;
			auto word = [buf](unsigned int i) {
				return static_cast<int16_t>(buf[2 * i] | buf[2 * i + 1] << 8);
			};
			out.push_back({ { xv, yv },
					{ xv + static_cast<float>(word(0)) * 0.0625f,
					  yv + static_cast<float>(word(1)) * 0.0625f },
					word(2) > 1 });
		}
	}
	return out;
}

bool pivotFail(double p)
{
	return std::fabs(p) < static_cast<double>(kTiny);
}

/* _div(): a positive quiet NaN for 0/0 on every target. */
template<typename T>
T div(T a, T b)
{
	if (b == 0 && (std::isnan(a) || a == 0))
		return std::numeric_limits<T>::quiet_NaN();
	return a / b;
}

/* The original's matrix-inverse self-check; it calls exit(1). */
void check(float product)
{
	double d = product - 1.0;
	if (d > 1e-5 || d < -1e-5)
		throw std::runtime_error("RANSAC: matrix inverse check");
}

/* _fit4(): 4-point similarity fit, the original instruction order. */
bool fit4(const std::vector<Point> &A, const std::vector<Point> &B,
	  const std::vector<unsigned int> &idx, Matrix &m)
{
	const float Z = 0.0f;
	const unsigned int i0 = idx[0], i1 = idx[1], i2 = idx[2], i3 = idx[3];
	float s0 = B[i0].x, s13 = B[i0].y;
	float s5 = A[i0].x, s8 = A[i0].y;
	const float s2x = A[i1].x, s10 = A[i1].y;
	float s4 = B[i1].x, s6 = B[i1].y;
	const float s14 = A[i2].x, s15 = A[i2].y;
	float s9 = B[i2].x, s26 = B[i2].y;
	const float s3 = A[i3].x, s31 = A[i3].y;
	const float s22u3 = B[i3].x;
	float s7 = B[i3].y;
	float s2 = s2x;
	float s1 = Z + s5 * s5;
	float s20 = Z + s8 * s8;
	s1 = s1 + s2 * s2;
	s20 = s20 + s10 * s10;
	s1 = s1 + s14 * s14;
	s20 = s20 + s15 * s15;
	const float sp204 = s7, sp200 = s22u3;
	s1 = s1 + s3 * s3;
	s20 = s20 + s31 * s31;
	const float s27 = s1 + s20;
	if (pivotFail(s27))
		return false;
	const float s28 = div(1.0f, s27);
	float s19 = s28 * Z;
	float s24 = s27 - s19 * Z;
	if (pivotFail(s24))
		return false;
	s20 = s5 + Z;
	s7 = s26;
	float s22 = div(1.0f, s24);
	s20 = s20 + s2;
	const float sp148 = s22;
	s20 = s20 + s14;
	const float s23 = s20 + s3;
	s20 = s8 + Z;
	s20 = s20 + s10;
	float s12 = s28 * s23;
	s20 = s20 + s15;
	float s17 = 4.0f - s23 * s12;
	const float sp112 = s12;
	s20 = s20 + s31;
	s26 = s20 - s12 * Z;
	s1 = s20 - s23 * s19;
	s26 = s22 * s26;
	s22 = 1.0f;
	s17 = s17 - s1 * s26;
	if (pivotFail(s17))
		return false;
	float s11 = Z - s23;
	s12 = s28 * s20;
	const float sp88 = s9;
	s9 = sp148;
	const float sp92 = s19;
	float s25 = s11;
	float s30 = 4.0f - s20 * s12;
	float s18 = Z - s23 * s12;
	const float sp104 = s12;
	s11 = s11 - s12 * Z;
	s12 = sp112;
	s25 = s25 - s20 * s19;
	const float sp96 = s25;
	s19 = Z - s20 * s12;
	s12 = s9 * s11;
	s9 = div(s22, s17);
	s19 = s19 - s25 * s26;
	s11 = s1;
	s18 = s18 - s1 * s12;
	s1 = s9;
	s30 = s30 - s25 * s12;
	const float sp100 = s19;
	s9 = s9 * s18;
	s30 = s30 - s19 * s9;
	if (pivotFail(s30))
		return false;
	s25 = div(s22, s30);
	check(s25 * s30);
	const float sp84 = s12;
	check(s1 * s17);
	s12 = s1;
	s19 = s9;
	check(sp148 * s24);
	check(s28 * s27);
	s1 = sp88;
	s9 = sp204;
	s22 = sp200;
	s24 = s13 + Z;
	s18 = Z + s13 * s5;
	s30 = Z + s0 * s8;
	s24 = s24 + s6;
	s18 = s18 + s6 * s2;
	s30 = s30 + s4 * s10;
	s24 = s24 + s7;
	s18 = s18 + s7 * s14;
	s30 = s30 + s1 * s15;
	s18 = s18 + s9 * s3;
	s30 = s30 + s22 * s31;
	s18 = s30 - s18;
	s24 = s24 + s9;
	s30 = Z + s13 * s8;
	s8 = Z + s0 * s5;
	s30 = s30 + s6 * s10;
	s6 = sp96;
	s0 = s0 + Z;
	s8 = s8 + s4 * s2;
	s30 = s30 + s7 * s15;
	s8 = s8 + s1 * s14;
	s30 = s30 + s9 * s31;
	s8 = s8 + s22 * s3;
	s0 = s0 + s4;
	s4 = sp148;
	s2 = s8 + s30;
	s8 = sp84;
	s2 = s28 * s2;
	s0 = s0 + s1;
	s18 = s18 - s2 * Z;
	s24 = s24 - s20 * s2;
	s4 = s4 * s18;
	s0 = s0 + s22;
	s24 = s24 - s6 * s4;
	s0 = s0 - s23 * s2;
	s0 = s0 - s11 * s4;
	s0 = s12 * s0;
	s24 = s24 - sp100 * s0;
	s6 = s25 * s24;
	s4 = s4 - s8 * s6;
	s0 = s0 - s19 * s6;
	s4 = s4 - s26 * s0;
	s2 = s2 - sp104 * s6;
	s2 = s2 - sp112 * s0;
	s2 = s2 - sp92 * s4;
	m = { s2, s4, s0, -s4, s2, s6, 0, 0, 1 };
	return true;
}

/* evaluate_affine()'s NEON arithmetic flushes subnormals to zero. */
float ftz(float v)
{
	return v != 0 && std::fabs(v) < FLT_MIN ? std::copysign(0.0f, v) : v;
}

/*
 * evaluate_affine() of idx[start, start + count): appends the inliers and
 * returns whether every point passed.
 */
bool evaluate(const std::vector<Point> &A, const std::vector<Point> &B,
	      const std::vector<unsigned int> &idx, size_t start, size_t count,
	      const Matrix &m, float threshold, std::vector<unsigned int> &inliers, float &cost)
{
	for (unsigned int i = 0; i < 6; i++)
		if (!std::isfinite(m[i]) || (m[i] != 0 && std::fabs(m[i]) < FLT_MIN))
			throw std::runtime_error("RANSAC: evaluator needs finite normal inputs");

	const size_t vectorEnd = count & ~size_t{ 3 };
	bool all = true;

	cost = 0;
	for (size_t pos = 0; pos < count; pos++) {
		const unsigned int index = idx[start + pos];
		const float x = A[index].x, y = A[index].y;
		float error;

		if (pos < vectorEnd) {
			float px = ftz(ftz(m[2] + ftz(m[0] * x)) + ftz(m[1] * y));
			float py = ftz(ftz(m[5] + ftz(m[3] * x)) + ftz(m[4] * y));
			float dx = ftz(px - B[index].x), dy = ftz(py - B[index].y);
			error = ftz(ftz(dx * dx) + ftz(dy * dy));
		} else {
			float px = m[2] + (m[1] * y + m[0] * x);
			float py = m[5] + (m[4] * y + m[3] * x);
			float dx = px - B[index].x, dy = py - B[index].y;
			error = dx * dx + dy * dy;
		}
		if (error < threshold) {
			inliers.push_back(index);
			cost += error;
		} else {
			all = false;
			cost += threshold;
		}
	}
	return all;
}

/* _refit(): double least squares over the inliers. */
Matrix refit(const std::vector<Point> &A, const std::vector<Point> &B,
	     const std::vector<unsigned int> &inliers)
{
	const Matrix zero = {};
	if (inliers.size() < 4)
		return zero;
	double n = 0, sxx = 0, syy = 0, sx = 0, sy = 0, dx = 0, dy = 0;
	double dxsx = 0, dysy = 0, dysx = 0, dxsy = 0;
	for (unsigned int i : inliers) {
		double x = A[i].x, y = A[i].y, u = B[i].x, v = B[i].y;
		n += 1.0;
		dysy = dysy + v * y;
		dxsx = dxsx + u * x;
		dysx = dysx + v * x;
		dxsy = dxsy + u * y;
		syy = syy + y * y;
		sxx = sxx + x * x;
		dy += v;
		dx += u;
		sx += x;
		sy += y;
	}
	double d29 = sxx + syy;
	if (pivotFail(d29))
		return zero;
	double d28 = div(1.0, d29);
	double d25 = d28 * 0.0;
	double d5 = d29 - d25 * 0.0;
	if (pivotFail(d5))
		return zero;
	double d26 = d28 * sx;
	double d27 = sy - d26 * 0.0;
	double d1 = div(1.0, d5);
	double d30 = sy - sx * d25;
	double d11 = n - sx * d26;
	d27 = d1 * d27;
	d11 = d11 - d30 * d27;
	if (pivotFail(d11))
		return zero;
	double d2 = 0.0 - sx;
	double d31 = d28 * sy;
	double d3 = d2;
	d2 = d2 - d31 * 0.0;
	double d6 = 0.0 - sx * d31;
	double d4 = 0.0 - sy * d26;
	double d24 = n - sy * d31;
	double d7 = div(1.0, d11);
	d2 = d1 * d2;
	d3 = d3 - sy * d25;
	d6 = d6 - d30 * d2;
	d4 = d4 - d3 * d27;
	d24 = d24 - d3 * d2;
	d6 = d7 * d6;
	d24 = d24 - d4 * d6;
	if (pivotFail(d24))
		return zero;
	double d8 = div(1.0, d24);
	check(d8 * d24);
	check(d7 * d11);
	check(d1 * d5);
	check(d28 * d29);
	double d22 = d28 * (dxsx + dysy);
	double d19 = (dxsy - dysx) - d22 * 0.0;
	double d17 = dx - sx * d22;
	double d16 = dy - sy * d22;
	d19 = d1 * d19;
	d17 = d17 - d30 * d19;
	d16 = d16 - d3 * d19;
	d17 = d7 * d17;
	d16 = d16 - d4 * d17;
	d16 = d8 * d16;
	d17 = d17 - d6 * d16;
	d19 = d19 - d2 * d16;
	d22 = d22 - d31 * d16;
	float ty = d16;
	d19 = d19 - d27 * d17;
	d22 = d22 - d26 * d17;
	float tx = d17;
	float b = d19;
	float a = d22 - d25 * d19;
	return { a, b, tx, -b, a, ty, 0, 0, 1 };
}

/* ransac_iterations(): the result only feeds ceil(), 0..143. */
int iterations(size_t inliers, size_t n)
{
	double w = inliers / static_cast<double>(n);
	w = 0.5 > w ? 0.5 : w;
	double q = 1.0 - std::pow(w, 4.0);
	double lg = q > 0 ? std::log(q) : -std::numeric_limits<double>::infinity();
	return std::ceil(kLog1e4 / lg);
}

/* ransac(): needs at least four correspondences. */
std::pair<Matrix, std::vector<unsigned int>>
ransac(const std::vector<Point> &A, const std::vector<Point> &B)
{
	const size_t n = A.size();
	const float threshold = 0.4f; /* subpel */
	std::vector<unsigned int> idx(n), best, first, rest;
	for (size_t i = 0; i < n; i++)
		idx[i] = i;

	uint32_t x = 0xffffffff, carry = 0;
	int limit = 143, it = 0;
	size_t bestForLimit = 0;
	float bestCost = FLT_MAX;

	while (true) {
		for (size_t k = 0; k < 4; k++) {
			uint64_t t = uint64_t{ x } * 0xf83f630a + carry;
			x = t;
			carry = t >> 32;
			std::swap(idx[k], idx[k + x % (n - k)]);
		}
		Matrix m = {};
		if (!fit4(A, B, idx, m))
			m = {};
		float cost1, cost2;
		first.clear();
		bool all = evaluate(A, B, idx, 0, 4, m, threshold, first, cost1);
		if (n == 4) {
			if (all)
				best = first;
			break;
		}
		if (all) {
			rest.clear();
			evaluate(A, B, idx, 4, n - 4, m, threshold, rest, cost2);
			size_t count = rest.size() + 4;
			float cost = cost1 + cost2;
			if (count > bestForLimit) {
				limit = iterations(count, n);
				bestForLimit = count;
			}
			if (bestCost > cost) {
				best = first;
				best.insert(best.end(), rest.begin(), rest.end());
				bestCost = cost;
			}
		}
		if (++it >= limit)
			break;
	}
	if (best.empty())
		return { kIdentity, {} };
	return { refit(A, B, best), best };
}

int32_t cvtS32(float x)
{
	if (std::isnan(x))
		return 0;
	if (x >= 0x1p31f)
		return INT32_MAX;
	if (x <= -0x1p31f)
		return INT32_MIN;
	return static_cast<int32_t>(x);
}

int32_t s32(uint32_t v)
{
	return static_cast<int32_t>(v);
}

/* _dilate_score(): 16x16 square dilation and border-weighted score. */
int dilateScore(const std::array<bool, 256> &grid, int radius)
{
	std::array<bool, 256> out = {};
	for (int y = 0; y < 16; y++)
		for (int x = 0; x < 16; x++) {
			if (!grid[y * 16 + x])
				continue;
			for (int yy = std::max(y - radius, 0); yy <= std::min(y + radius, 15); yy++)
				for (int xx = std::max(x - radius, 0); xx <= std::min(x + radius, 15); xx++)
					out[yy * 16 + xx] = true;
		}
	int score = 0;
	for (int y = 0; y < 16; y++)
		for (int x = 0; x < 16; x++) {
			bool border = y == 0 || y == 15 || x == 0 || x == 15;
			score += out[y * 16 + x] ? 2 : border;
		}
	return score;
}

/*
 * confidence_and_transform(). \a mask has one element per valid entry, or is
 * empty.
 */
std::pair<uint32_t, Matrix> confidenceAndTransform(const Matrix &m, const std::vector<Entry> &entries,
						   const std::vector<bool> &mask, const Size &size,
						   const Size &picture)
{
	const int width = size.width, height = size.height;
	const float s17 = m[8];
	const float s20 = div(m[7], s17), s22 = div(m[6], s17);
	float s16 = div(m[4], s17);
	const float s24 = div(m[3], s17), s26 = div(m[1], s17);
	float s18 = div(m[0], s17);

	std::array<bool, 256> grid = {};
	int cells = 0;
	if (!mask.empty()) {
		size_t k = 0;
		for (const Entry &e : entries) {
			if (!e.valid || !mask[k++])
				continue;
			int gx = std::min(s32(static_cast<uint32_t>(cvtS32(e.t.x)) << 4) / width, 15);
			int gy = std::max(std::min(s32(static_cast<uint32_t>(cvtS32(e.t.y)) << 4) / height, 15), 0);
			int cell = gy * 16 + std::max(gx, 0);
			if (!grid[cell])
				cells++;
			grid[cell] = true;
		}
	}

	const float sxs = static_cast<float>(width) / 1920.0f;
	float s8 = sxs * s22;
	const float sys = static_cast<float>(height) / 1080.0f;
	float s4 = sxs * s24;
	float s6 = sys * s26;
	float s10 = sys * s20;
	float s2 = s4 / sys;
	s4 = std::fabs(s16 - s18);
	float s0 = s6 / sxs;
	s6 = std::fabs(s8) * 20000.0f;
	s8 = std::fabs(s10) * 20000.0f;
	s0 = s0 + s2;
	s2 = std::fabs(s2) * 500.0f;
	s0 = std::fabs(s0);
	s6 = s8 > s6 ? s8 : s6;
	s4 = s4 * 1000.0f;
	s0 = s0 * 1000.0f;
	s8 = s18 + -1.0f;
	s4 = s6 > s4 ? s6 : s4;
	s0 = s4 > s0 ? s4 : s0;
	s4 = std::fabs(s8) * 500.0f;
	s0 = s0 > s2 ? s0 : s2;
	const float motion = s0 > s4 ? s0 : s4;

	int32_t span = s32(static_cast<uint32_t>(cvtS32(motion)) << 1);
	int32_t d = s32(static_cast<uint32_t>(std::min(span, 60)) + 25);
	int32_t r2 = cells * 256 - 1280;
	int32_t half = s32(static_cast<uint32_t>(d) + (static_cast<uint32_t>(d) >> 31)) >> 1;
	int32_t num = r2 > 0 ? s32(static_cast<uint32_t>(r2) + static_cast<uint32_t>(half)) : half;
	/* d is odd or even but never 0; -1 cannot occur with INT32_MIN. */
	int32_t cap = d ? static_cast<int32_t>(static_cast<int64_t>(num) / d) : 0;
	cap = std::min(cap, 256);
	int score = dilateScore(grid, motion > 10.0f ? 1 : 2);
	int32_t conf = score < 499 ? (256 * ((score + 1) / 2)) / 250 : 256;
	conf = conf >= cap ? cap : conf;

	/* Offsets are zero in the settings of stock; keep the signed zeros. */
	const float s28 = div(m[5], s17), s30 = div(m[2], s17);
	const float rx = 0, up = Motion::kDownscale, toy = 0, ry = 0, tox = 0;
	const float fh = picture.height, fw = picture.width;
	float s1 = s26 + s20 * rx;
	s2 = div(1.0f, up);
	const float s9 = s2 * s20;
	s1 = div(s2 * s1, s2);
	float s5 = -(toy * s20);
	float s11 = -(toy * s26);
	s4 = -(toy * s16);
	float s7 = s24 + s22 * ry;
	s16 = s16 + s20 * ry;
	s10 = fh * 0.5f;
	const float s12 = fw * 0.5f;
	const float s3 = s2 * s22;
	s7 = s2 * s7;
	const float s13 = s10 * s9;
	const float s15 = s12 * s3;
	s5 = s5 - s22 * tox;
	s11 = s11 - s18 * tox;
	s4 = s4 - s24 * tox;
	s18 = s18 + s22 * rx;
	s8 = s5 + 1.0f;
	s5 = div(s7, s2);
	s7 = s15 + s13;
	float s14 = s10 * s1;
	s1 = s1 - s12 * s9;
	s4 = s4 + s8 * ry;
	s11 = s11 + s8 * rx;
	s14 = s14 + s12 * s18;
	s6 = s7 + s8;
	s8 = s30 + s11;
	s4 = s28 + s4;
	s0 = s12 * s5;
	s5 = s5 - s10 * s3;
	s8 = div(s8, s2);
	s2 = div(s4, s2);
	s4 = s18 - s15;
	s14 = s14 - s12 * s6;
	s0 = s0 + s10 * s16;
	s8 = s8 + s14;
	s0 = s0 - s10 * s6;
	s10 = s16 - s13;
	s0 = s2 + s0;
	return { static_cast<uint32_t>(conf), { s4, s1, s8, s5, s10, s0, s3, s9, s6 } };
}

/* lrme_tf_confidence() */
unsigned int tfConfidence(uint32_t c)
{
	if (c < 101)
		return 100;
	if (c > 255)
		return 256;
	return 100 + (((((c * 156 - 15522) & 0xffff) >> 2) * uint64_t{ 0x34834835 }) >> 32 >> 3);
}

} /* namespace */

Motion::Motion(const Size &picture)
	: picture_(picture), size_(picture)
{
	/* The IFE divides by four for each small picture, to whole 2x2 blocks. */
	for (unsigned int i = 0; i < 2; i++)
		size_ = Size(((size_.width + 3) / 4 + 1) & ~1u, ((size_.height + 3) / 4 + 1) & ~1u);
}

size_t Motion::vectorSize() const
{
	return ((size_.width + kStepX - 1) / kStepX) * ((size_.height + kStepY - 1) / kStepY) * kVector;
}

/*
 * The motion to a frame from the one before it. No vectors: the first frame, or
 * nothing is known. Stock leaves the previous frame where it is when it trusts
 * the motion less than 128 of 256, and takes the motion again from 158 on.
 */
Motion::Result Motion::step(Span<const uint8_t> vectors)
{
	uint32_t confidence = 0;
	std::array<double, 9> transform = kIdentityTransform;

	if (vectors.size() && vectors.size() >= vectorSize()) {
		const std::vector<Entry> entries = decode(vectors.data(), size_);
		std::vector<Point> A, B;
		for (const Entry &e : entries) {
			if (!e.valid)
				continue;
			A.push_back(e.t);
			B.push_back(e.r);
		}
		/* The original ends the process when its arithmetic goes wrong. */
		try {
			Matrix model = kIdentity;
			std::vector<bool> mask;
			if (A.size() >= 4) {
				auto [fit, inliers] = ransac(A, B);
				model = fit;
				mask.assign(A.size(), false);
				for (unsigned int i : inliers)
					mask[i] = true;
			}
			auto [conf, full] = confidenceAndTransform(model, entries, mask,
								   size_, picture_);
			if (std::all_of(full.begin(), full.end(),
					[](float v) { return std::isfinite(v); })) {
				confidence = conf;
				std::copy(full.begin(), full.end(), transform.begin());
			}
		} catch (const std::runtime_error &) {
		}
	}

	forceIdentity_ = confidence < (forceIdentity_ ? 158u : 128u);

	return { tfConfidence(confidence), forceIdentity_ ? kIdentityTransform : transform };
}

/* camss_ica.perspective_lut() */
std::array<int32_t, 72> ipeReferenceLut(const std::array<double, 9> &transform, const Size &picture)
{
	std::array<float, 9> t;
	for (unsigned int i = 0; i < 9; i++)
		t[i] = transform[i];

	/* to_virtual(): the 8192x6144 virtual domain, double math. */
	const double sy = 6144.0 / picture.height, sx = 8192.0 / picture.width;
	const double iy = 1.0 / sy, ix = 1.0 / sx;
	const std::array<float, 9> v = {
		t[0], static_cast<float>(sx * (iy * t[1])), static_cast<float>(sx * t[2]),
		static_cast<float>(sy * (ix * t[3])), t[4], static_cast<float>(sy * t[5]),
		static_cast<float>(ix * t[6]), static_cast<float>(iy * t[7]), t[8],
	};

	/*
	 * coefficients() on the virtual domain scales by 1, leaving the m8
	 * normalisation; calc_mantissa_exp() with 15 bits follows.
	 */
	std::array<int32_t, 72> words = {};
	if (v[8] == 0)
		return words;
	for (unsigned int i = 0; i < 8; i++) {
		const float x = v[i] / v[8];
		if (x == 0 || !std::isfinite(x))
			continue;
		const float log = std::log(std::fabs(static_cast<double>(x)));
		int exp = std::floor(log / 0.6931471805599453 + 1.0);
		int mant = std::floor(0.5 + std::ldexp(1.0, 15 - exp) * x);
		const int hi = 1 << 15;
		if (mant == hi || mant == -hi) {
			mant >>= 1;
			exp++;
		}
		if (exp >= 32) {
			exp = 31;
			mant = mant > -1 ? hi - 1 : 1 - hi;
		}
		if (exp <= -33)
			continue;
		words[i] = (static_cast<uint32_t>(exp & 0x3f) << 16) | (mant & 0xffff);
	}
	return words;
}

namespace {

/* Process_TF.h linInterpQ8 */
int32_t linQ8(int32_t first, int32_t value, int32_t confidence)
{
	return first + (((value - first) * confidence + 128) >> 8);
}

/* Words of TfPassParameters: four curves of nine points, then the a2 settings */
constexpr unsigned int kMaps = 44;
constexpr unsigned int kA2 = 80; /* minY, minC, maxY, maxC, slopeY, slopeC */

} /* namespace */

/*
 * What stock (nclib_full(), full size only) makes of the settings of the
 * temporal filter when the motion is not fully trusted: the parameters for the
 * firmware and the registers that hold the same values.
 */
void ipeTfConfidence(Span<int32_t> params, Span<int32_t> regs, unsigned int confidence)
{
	int32_t *a2 = &params[kA2];

	for (unsigned int map = kMaps; map < kA2; map += 9) {
		const int32_t first = params[map];
		for (unsigned int i = 0; i < 9; i++)
			params[map + i] = linQ8(first, params[map + i], confidence);
	}
	for (unsigned int i = 0; i < 2; i++) {
		a2[i] = linQ8(a2[2 + i], a2[i], confidence);
		a2[4 + i] = linQ8(0, a2[4 + i], confidence);
	}

	auto pack = [](int32_t a, int32_t b, int32_t c, int32_t d) {
		return static_cast<int32_t>((a & 0xffu) | (b & 0xffu) << 8 | (c & 0xffu) << 16 |
					    (d & 0xffu) << 24);
	};
	regs[82] = pack(a2[0], a2[2], a2[1], a2[3]);
	regs[83] = (regs[83] & ~0xffff) | pack(a2[4], a2[5], 0, 0);
	for (unsigned int i = 0; i < 9; i++)
		regs[84 + i] = pack(params[kMaps + i], params[kMaps + 9 + i],
				    params[kMaps + 18 + i], params[kMaps + 27 + i]);
}

} /* namespace libcamera::camss */
