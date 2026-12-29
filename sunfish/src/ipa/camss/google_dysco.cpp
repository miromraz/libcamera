/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Dynamic shading colour (DysCo) of the stock Pixel camera, as a float32 port
 *
 * Plain IEEE float32 arithmetic in the order the stock code evaluates it: no
 * fused multiply-add and sequential sums, so the host test against the stock
 * code in an emulator matches to the last bit in nearly all values.
 */

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize("fp-contract=off")
#endif

#include "google_dysco.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace libcamera::ipa::camss::google {

namespace {

constexpr unsigned int R = kDyscoRows;
constexpr unsigned int C = kDyscoCols;
constexpr unsigned int kRows = 13, kCols = 17;

using Map = std::array<float, kDyscoNodes>;

struct Taps {
	int start;
	float w[4];
};

/* Catmull-Rom taps along an axis of n nodes, with linear extrapolation at the edges */
Taps taps(float pos, int n)
{
	int fl = pos >= 0 ? static_cast<int>(pos) : -1;
	int s = fl - 1;
	if (fl > n - 2)
		s = n - 3;
	float t = (pos - static_cast<float>(s)) - 1.0f;
	float w0 = t * (t * (1.0f - t * 0.5f) + -0.5f);
	float w1 = t * t * (t * 1.5f + -2.5f) + 1.0f;
	float w2 = t * (t * (2.0f - t * 1.5f) + 0.5f);
	float w3 = t * t * (t * 0.5f + -0.5f);
	if (s < 0)
		return { 0, { w1 + w0 + w0, w2 - w0, w3, 0.0f } };
	if (s > n - 4)
		return { n - 4, { 0.0f, w0, w1 - w3, w2 + w3 + w3 } };
	return { s, { w0, w1, w2, w3 } };
}

/* Resample a 13x17 table at the positions \a ypos (ny) and \a xpos (nx) */
void resample(const float *xpos, unsigned int nx, const float *ypos, unsigned int ny,
	      const float *tab, float *out)
{
	float tmp[24][kCols];
	for (unsigned int i = 0; i < ny; i++) {
		Taps t = taps(ypos[i], kRows);
		for (unsigned int c = 0; c < kCols; c++) {
			float acc = tab[t.start * kCols + c] * t.w[0];
			for (int k = 1; k < 4; k++)
				acc = acc + tab[(t.start + k) * kCols + c] * t.w[k];
			tmp[i][c] = acc;
		}
	}
	for (unsigned int j = 0; j < nx; j++) {
		Taps t = taps(xpos[j], kCols);
		for (unsigned int i = 0; i < ny; i++) {
			float acc = tmp[i][t.start] * t.w[0];
			for (int k = 1; k < 4; k++)
				acc = acc + tmp[i][t.start + k] * t.w[k];
			out[i * nx + j] = acc;
		}
	}
}

/* Upsample a 13x17 map to the 24x32 statistics grid with quarter-sample phases */
void upsample(const float *m, float *out)
{
	float h[kRows][C];
	for (unsigned int y = 0; y < kRows; y++) {
		for (unsigned int k = 0; k < 16; k++) {
			float a = m[y * kCols + k], b = m[y * kCols + k + 1];
			h[y][2 * k] = 0.75f * a + 0.25f * b;
			h[y][2 * k + 1] = 0.25f * a + 0.75f * b;
		}
	}
	for (unsigned int i = 0; i < 12; i++) {
		for (unsigned int x = 0; x < C; x++) {
			float a = h[i][x], b = h[i + 1][x];
			out[2 * i * C + x] = a * 0.75f + b * 0.25f;
			out[(2 * i + 1) * C + x] = a * 0.25f + b * 0.75f;
		}
	}
}

/* Reduce the 24x31 and 23x32 gradients to the 13x16 and 12x17 gradients of the mesh grid */
void reduce(const float *gx, const float *gy, float *ox, float *oy)
{
	float hx[24][16];
	for (unsigned int y = 0; y < 24; y++) {
		const float *row = gx + y * 31;
		for (unsigned int j = 0; j < 16; j++) {
			float l = row[std::max<int>(2 * j - 1, 0)];
			float c = row[std::min<unsigned int>(2 * j, 30)];
			float r = row[std::min<unsigned int>(2 * j + 1, 30)];
			hx[y][j] = (((r + l) + c) + c) * 0.5f;
		}
	}
	std::fill(ox, ox + 13 * 16, 0.0f);
	for (unsigned int k = 0; k < 12; k++) {
		for (unsigned int j = 0; j < 16; j++) {
			float a = hx[2 * k][j], b = hx[2 * k + 1][j];
			ox[k * 16 + j] = ox[k * 16 + j] + (a * 3.0f - b) * 0.25f;
			ox[(k + 1) * 16 + j] = ox[(k + 1) * 16 + j] + (b * 3.0f - a) * 0.25f;
		}
	}
	for (unsigned int j = 0; j < 16; j++) {
		ox[j] = ox[j] + ox[j];
		ox[12 * 16 + j] = ox[12 * 16 + j] + ox[12 * 16 + j];
	}

	/* The odd columns are filtered with [3,1]/2, the even ones with [1,2,1]/2 */
	float ve[12][C], vo[12][C];
	for (unsigned int i = 0; i < 12; i++) {
		for (unsigned int x = 0; x < C; x++) {
			float t = gy[std::max<int>(2 * i - 1, 0) * C + x];
			float c = gy[std::min<unsigned int>(2 * i, 22) * C + x];
			float b = gy[std::min<unsigned int>(2 * i + 1, 22) * C + x];
			ve[i][x] = (((b + t) + c) + c) * 0.5f;
			vo[i][x] = (((b + c) + c) + c) * 0.5f;
		}
	}
	std::fill(oy, oy + 12 * 17, 0.0f);
	for (unsigned int m = 0; m < 16; m++) {
		for (unsigned int i = 0; i < 12; i++) {
			float a = ve[i][2 * m], b = vo[i][2 * m + 1];
			oy[i * 17 + m] = oy[i * 17 + m] + (a * 3.0f - b) * 0.25f;
			oy[i * 17 + m + 1] = oy[i * 17 + m + 1] + (b * 3.0f - a) * 0.25f;
		}
	}
	for (unsigned int i = 0; i < 12; i++) {
		oy[i * 17] = oy[i * 17] + oy[i * 17];
		oy[i * 17 + 16] = oy[i * 17 + 16] + oy[i * 17 + 16];
	}
}

/* Integrate the gradients from the seed (x0, y0) into a 13x17 map */
void integrate(unsigned int x0, unsigned int y0, const float *gx, const float *gy, Map *map)
{
	float *o = map->data();
	std::fill(o, o + kDyscoNodes, 0.0f);
	auto at = [&](int y, int x) -> float & { return o[y * kCols + x]; };
	auto gX = [&](int y, int x) { return gx[y * 16 + x]; };
	auto gY = [&](int y, int x) { return gy[y * 17 + x]; };

	for (int x = x0 + 1; x < static_cast<int>(kCols); x++)
		at(y0, x) = at(y0, x - 1) + gX(y0, x - 1);
	for (int x = x0 - 1; x >= 0; x--)
		at(y0, x) = at(y0, x + 1) - gX(y0, x);
	for (int y = y0 + 1; y < static_cast<int>(kRows); y++)
		at(y, x0) = at(y - 1, x0) + gY(y - 1, x0);
	for (int y = y0 - 1; y >= 0; y--)
		at(y, x0) = at(y + 1, x0) - gY(y, x0);

	for (int y = y0 + 1; y < static_cast<int>(kRows); y++)
		for (int x = x0 + 1; x < static_cast<int>(kCols); x++)
			at(y, x) = (((at(y - 1, x) + gY(y - 1, x)) + at(y, x - 1)) + gX(y, x - 1)) * 0.5f;
	for (int y = y0 - 1; y >= 0; y--)
		for (int x = x0 + 1; x < static_cast<int>(kCols); x++)
			at(y, x) = (((at(y + 1, x) - gY(y, x)) + at(y, x - 1)) + gX(y, x - 1)) * 0.5f;
	for (int y = y0 + 1; y < static_cast<int>(kRows); y++)
		for (int x = x0 - 1; x >= 0; x--)
			at(y, x) = (((at(y - 1, x) + gY(y - 1, x)) + at(y, x + 1)) - gX(y, x)) * 0.5f;
	for (int y = y0 - 1; y >= 0; y--)
		for (int x = x0 - 1; x >= 0; x--)
			at(y, x) = (((at(y + 1, x) - gY(y, x)) + at(y, x + 1)) - gX(y, x)) * 0.5f;
}

/* Mean of the integrals from nine seeds */
void integrateSum(const float *gx, const float *gy, Map *map)
{
	Map acc, tmp;
	acc.fill(0.0f);
	for (unsigned int y0 : { 0u, 6u, 12u }) {
		for (unsigned int x0 : { 0u, 8u, 16u }) {
			integrate(x0, y0, gx, gy, &tmp);
			for (unsigned int i = 0; i < kDyscoNodes; i++)
				acc[i] = tmp[i] + acc[i];
		}
	}
	for (unsigned int i = 0; i < kDyscoNodes; i++)
		(*map)[i] = acc[i] / 9.0f;
}

void gauss3(Map *map)
{
	float *m = map->data();
	for (unsigned int y = 0; y < kRows; y++) {
		float t[kCols];
		for (unsigned int x = 0; x + 1 < kCols; x++)
			t[x] = m[y * kCols + x] + m[y * kCols + x + 1];
		for (unsigned int x = 0; x + 2 < kCols; x++)
			t[x] = t[x] + t[x + 1];
		for (unsigned int x = 0; x + 2 < kCols; x++)
			m[y * kCols + x + 1] = t[x] * 0.25f;
	}
	for (unsigned int x = 0; x < kCols; x++) {
		float t[kRows];
		for (unsigned int y = 0; y + 1 < kRows; y++)
			t[y] = m[y * kCols + x] + m[(y + 1) * kCols + x];
		for (unsigned int y = 0; y + 2 < kRows; y++)
			t[y] = t[y] + t[y + 1];
		for (unsigned int y = 0; y + 2 < kRows; y++)
			m[(y + 1) * kCols + x] = t[y] * 0.25f;
	}
}

template<typename T>
T load(const uint8_t *p, size_t offset)
{
	T v;
	memcpy(&v, p + offset, sizeof(v));
	return v;
}

} /* namespace */

bool Dysco::configure(const uint8_t *params, const DyscoCrop &crop, bool turned)
{
	configured_ = false;
	turned_ = turned;
	if (!params || crop.fullWidth <= 0 || crop.fullHeight <= 0)
		return false;

	p_.lo = load<float>(params, 4);
	p_.hi = load<float>(params, 8);
	p_.saturation = load<float>(params, 0xc);
	p_.gradientScale = load<float>(params, 0x10);
	p_.clamp = load<float>(params, 0x14);
	p_.gauss = load<uint32_t>(params, 0x18);
	p_.changeScale = load<float>(params, 0x1c);
	p_.baseGain = load<float>(params, 0x20);
	p_.temporal = load<uint32_t>(params, 0x24);
	if (!(p_.gradientScale > 0) || !(p_.changeScale > 0))
		return false;

	float tabs[2][kDyscoNodes];
	memcpy(tabs[0], params + 0x28, sizeof(tabs[0]));
	memcpy(tabs[1], params + 0x39c, sizeof(tabs[1]));

	float xp[17], yp[13], xp2[32], yp2[24];
	for (unsigned int k = 0; k < 17; k++)
		xp[k] = ((crop.x + (static_cast<float>(k) * crop.width) * 0.0625f) * 16.0f) / crop.fullWidth;
	for (unsigned int k = 0; k < 13; k++)
		yp[k] = ((crop.y + (static_cast<float>(k) * crop.height) / 12.0f) * 12.0f) / crop.fullHeight;
	for (unsigned int k = 0; k < 32; k++)
		xp2[k] = ((crop.x + ((static_cast<float>(k) + 0.5f) * crop.width) * 0.03125f) * 16.0f) / crop.fullWidth;
	for (unsigned int k = 0; k < 24; k++)
		yp2[k] = ((crop.y + ((static_cast<float>(k) + 0.5f) * crop.height) / 24.0f) * 12.0f) / crop.fullHeight;

	/* The tables are resampled to the crop, the tint fields are their gradients on the statistics grid */
	float *cropped[2] = { p_.utab, p_.vtab };
	float *basis[2] = { basisU_, basisV_ };
	for (int n = 0; n < 2; n++) {
		resample(xp, 17, yp, 13, tabs[n], cropped[n]);

		float m[R * C];
		resample(xp2, 32, yp2, 24, tabs[n], m);
		float *b = basis[n];
		for (unsigned int y = 0; y < R; y++)
			for (unsigned int x = 0; x < C - 1; x++)
				*b++ = m[y * C + x + 1] - m[y * C + x];
		for (unsigned int y = 0; y < R - 1; y++)
			for (unsigned int x = 0; x < C; x++)
				*b++ = m[(y + 1) * C + x] - m[y * C + x];
	}

	reset();
	configured_ = true;
	return true;
}

void Dysco::reset()
{
	filtU_ = filtV_ = 0;
	std::fill(std::begin(stateU_), std::end(stateU_), 0.0f);
	std::fill(std::begin(stateV_), std::end(stateV_), 0.0f);
	correction_.reset();
}

void Dysco::apply(const DyscoCell *cells, DyscoMesh *mesh)
{
	if (!cells) {
		for (unsigned int p = 0; correction_ && p < mesh->size(); p++)
			for (unsigned int n = 0; n < kDyscoNodes; n++)
				(*mesh)[p][n] *= (*correction_)[p][n];
		return;
	}

	/* The crops of the turned sensor are centred, a turn does not move them. */
	auto turn = [&](DyscoMesh *m) {
		for (unsigned int p = 0; turned_ && p < m->size(); p++)
			std::reverse((*m)[p].begin(), (*m)[p].end());
	};
	std::array<DyscoCell, R * C> turned;
	if (turned_) {
		std::reverse_copy(cells, cells + turned.size(), turned.begin());
		cells = turned.data();
	}
	DyscoMesh base = *mesh, out;
	turn(&base);
	correction_.reset();
	if (!process(cells, base, &out))
		return;

	turn(&out);
	correction_ = out;
	for (unsigned int p = 0; p < mesh->size(); p++)
		for (unsigned int n = 0; n < kDyscoNodes; n++)
			(*correction_)[p][n] /= (*mesh)[p][n];
	*mesh = out;
}

bool Dysco::process(const DyscoCell *cells, const DyscoMesh &base, DyscoMesh *out)
{
	if (!configured_ || !cells || !out)
		return false;

	/* Statistics to log(R/G), log(B/G) and the validity of each cell */
	const float full = 16383.0f;
	const float lo = full * p_.lo, hi = full * p_.hi, sat = full * p_.saturation;
	float logRG[R * C], logBG[R * C];
	bool okR[R * C], okB[R * C];
	auto clampLo = [&](float x) { return lo <= x ? x : lo; };
	auto limit = [&](float count) { return static_cast<uint32_t>(static_cast<int>(sat * count)); };
	for (unsigned int i = 0; i < R * C; i++) {
		const DyscoCell &c = cells[i];
		float g = static_cast<float>(c.sum[1] + c.sum[2]) /
			  static_cast<float>(static_cast<uint32_t>(c.count[2]) + c.count[1]);
		float r = static_cast<float>(c.sum[0]) / static_cast<float>(c.count[0]);
		float b = static_cast<float>(c.sum[3]) / static_cast<float>(c.count[3]);
		float gc = clampLo(g), rc = clampLo(r), bc = clampLo(b);
		logRG[i] = std::log(rc / gc);
		logBG[i] = std::log(bc / gc);
		bool badG = limit(c.count[1]) < c.saturated[1] || limit(c.count[2]) < c.saturated[2] ||
			    gc <= lo || hi < gc;
		okR[i] = !(badG || limit(c.count[0]) < c.saturated[0] || rc <= lo || hi < rc);
		okB[i] = !(badG || limit(c.count[3]) < c.saturated[3] || bc <= lo || hi < bc);
	}

	/* A gradient is usable if both its cells are in both colours */
	bool okDx[R][C - 1], okDy[R - 1][C];
	for (unsigned int y = 0; y < R; y++)
		for (unsigned int x = 0; x + 1 < C; x++) {
			unsigned int i = y * C + x;
			okDx[y][x] = okR[i] && okR[i + 1] && okB[i] && okB[i + 1];
		}
	for (unsigned int y = 0; y + 1 < R; y++)
		for (unsigned int x = 0; x < C; x++) {
			unsigned int i = y * C + x;
			okDy[y][x] = okR[i] && okR[i + C] && okB[i] && okB[i + C];
		}

	/* Add the base shading */
	float gainLog[2][R * C];
	for (int n = 0; n < 2; n++) {
		float ratio[kDyscoNodes];
		const auto &num = base[n ? 3 : 0];
		for (unsigned int i = 0; i < kDyscoNodes; i++) {
			float g = (base[2][i] + base[1][i]) * 0.5f;
			ratio[i] = g > 0 ? num[i] / g : 0.0f;
		}
		upsample(ratio, gainLog[n]);
		for (unsigned int i = 0; i < R * C; i++)
			gainLog[n][i] = std::log(gainLog[n][i]);
	}
	float mapU[R * C], mapV[R * C];
	for (unsigned int i = 0; i < R * C; i++) {
		mapU[i] = gainLog[0][i] + logRG[i];
		mapV[i] = gainLog[1][i] + logBG[i];
	}

	/* Weighted gradients */
	const float scale = p_.gradientScale;
	float gU[kFit], gV[kFit], w[kFit];
	auto weight = [&](float a, float b, float *stored) {
		float v = std::fmin(3.0f - (std::fabs(a) + std::fabs(b)) / scale, 1.0f);
		*stored = std::fmax(v, 0.0005f);
		return std::fmax(v, 0.0f);
	};
	for (unsigned int y = 0; y < R; y++)
		for (unsigned int x = 0; x + 1 < C; x++) {
			unsigned int i = y * (C - 1) + x;
			float a = mapU[y * C + x + 1] - mapU[y * C + x];
			float b = mapV[y * C + x + 1] - mapV[y * C + x];
			float u = weight(a, b, &w[i]);
			gU[i] = okDx[y][x] ? a * u : 0.0f;
			gV[i] = okDx[y][x] ? u * b : 0.0f;
		}
	for (unsigned int y = 0; y + 1 < R; y++)
		for (unsigned int x = 0; x < C; x++) {
			unsigned int i = R * (C - 1) + y * C + x;
			float a = mapU[(y + 1) * C + x] - mapU[y * C + x];
			float b = mapV[(y + 1) * C + x] - mapV[y * C + x];
			float u = weight(a, b, &w[i]);
			gU[i] = okDy[y][x] ? a * u : 0.0f;
			gV[i] = okDy[y][x] ? u * b : 0.0f;
		}

	/* Fit the learned tint fields */
	float numU = 0, denU = 0, numV = 0, denV = 0;
	for (unsigned int i = 0; i < kFit; i++) {
		numU = numU + (basisU_[i] * gU[i]) * w[i];
		denU = denU + (basisU_[i] * basisU_[i]) * w[i];
	}
	for (unsigned int i = 0; i < kFit; i++) {
		numV = numV + (basisV_[i] * gV[i]) * w[i];
		denV = denV + (basisV_[i] * basisV_[i]) * w[i];
	}
	float prjU = numU / (denU + 1e-07f);
	float prjV = numV / (denV + 1e-07f);

	float filtU = filtU_, filtV = filtV_, gain = 1.0f;
	if (p_.temporal) {
		float a = 2.0f - (std::fabs(prjU - filtU) + std::fabs(prjV - filtV)) / p_.changeScale;
		float t = a > 1.0f ? 1.0f : a;
		gain = p_.baseGain * (a >= 0.0f ? t * -0.8f + 1.0f : 1.0f);
		filtU = filtU + (prjU - filtU) * gain;
		filtV = filtV + (prjV - filtV) * gain;
		prjU = filtU;
		prjV = filtV;
	}

	/* What the fields do not explain, limited, goes to the mesh grid */
	const float lim = p_.clamp;
	auto residual = [&](float g, float b, float prj, float wt) {
		float r = (g - b * prj) * wt;
		float v = std::fmin(r, lim);
		return -lim <= r ? v : -lim;
	};
	float rU[kFit], rV[kFit];
	for (unsigned int i = 0; i < kFit; i++) {
		rU[i] = residual(gU[i], basisU_[i], prjU, w[i]);
		rV[i] = residual(gV[i], basisV_[i], prjV, w[i]);
	}
	float ux[13 * 16], uy[12 * 17], vx[13 * 16], vy[12 * 17];
	reduce(rU, rU + R * (C - 1), ux, uy);
	reduce(rV, rV + R * (C - 1), vx, vy);

	Map U, V;
	integrateSum(ux, uy, &U);
	integrateSum(vx, vy, &V);
	if (p_.gauss == 1) {
		gauss3(&U);
		gauss3(&V);
	}
	Map stateU, stateV;
	std::copy(std::begin(stateU_), std::end(stateU_), stateU.begin());
	std::copy(std::begin(stateV_), std::end(stateV_), stateV.begin());
	if (p_.temporal) {
		for (unsigned int i = 0; i < kDyscoNodes; i++) {
			stateU[i] = stateU[i] + gain * (U[i] - stateU[i]);
			stateV[i] = stateV[i] + gain * (V[i] - stateV[i]);
		}
		U = stateU;
		V = stateV;
	}
	for (unsigned int i = 0; i < kDyscoNodes; i++) {
		U[i] = p_.utab[i] * prjU + U[i];
		V[i] = p_.vtab[i] * prjV + V[i];
	}

	/* Back to linear gains with mean one */
	float sumU = 0, sumV = 0;
	for (unsigned int i = 0; i < kDyscoNodes; i++) {
		U[i] = std::exp(-U[i]);
		V[i] = std::exp(-V[i]);
		sumU = sumU + U[i];
		sumV = sumV + V[i];
	}
	float meanU = sumU / 221.0f, meanV = sumV / 221.0f;
	DyscoMesh mesh = base;
	float lowest = 1.0f;
	for (unsigned int i = 0; i < kDyscoNodes; i++) {
		mesh[0][i] = base[0][i] * (U[i] / meanU);
		mesh[3][i] = base[3][i] * (V[i] / meanV);
		for (int p = 0; p < 4; p++)
			lowest = std::fmin(lowest, mesh[p][i]);
	}
	if (0.1f < lowest && lowest < 1.0f)
		for (auto &plane : mesh)
			for (float &v : plane)
				v = v / lowest;

	for (const auto &plane : mesh)
		for (float v : plane)
			if (!std::isfinite(v))
				return false;

	*out = mesh;
	filtU_ = filtU;
	filtV_ = filtV;
	std::copy(stateU.begin(), stateU.end(), stateU_);
	std::copy(stateV.begin(), stateV.end(), stateV_);
	return true;
}

} /* namespace libcamera::ipa::camss::google */
