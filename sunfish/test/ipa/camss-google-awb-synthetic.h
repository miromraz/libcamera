/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Google AWB tables with invented values, so the AWB runs in CI without the owner's tables. */

#pragma once

#include <algorithm>
#include <cmath>
#include <fstream>
#include <stdint.h>
#include <string.h>
#include <string>
#include <vector>

#include "google_awb.h"

namespace synthetic {

using namespace libcamera::ipa::camss::google;

/*
 * White balance tables: a flat FFCC without trust, so outside the video
 * tuning the grey world decides; a (CCT, tint) table over R/G and B/G where
 * the tint is the distance from R/G x B/G = 0.36; the video tuning with grey
 * cells within a tint of 15, warm ones at full weight and cold ones at
 * \a cold. With \a ffcc the FFCC has a shape and half of the trust. The
 * \a preference goes to the photo tuning, the one after it to the video tuning,
 * and so do the stock tuning blocks \a ghawb.
 */
inline bool writeAwb(const std::string &path, bool video, float cold = 0.2f, bool ffcc = false,
		     const std::vector<std::vector<uint8_t>> &preference = {},
		     const std::vector<std::vector<uint8_t>> &ghawb = {})
{
	std::vector<uint8_t> data{ 'G', '3', 'A', 'T', 1, 0, 0, 0, 0, 0, 0, 0 };
	uint32_t count = 0;
	auto section = [&](const char *name, uint32_t type, uint32_t n, const void *p, size_t bytes) {
		char id[24] = {};
		strncpy(id, name, sizeof(id) - 1);
		const uint32_t head[2] = { type, n };
		data.insert(data.end(), id, id + 24);
		data.insert(data.end(), reinterpret_cast<const uint8_t *>(head),
			    reinterpret_cast<const uint8_t *>(head) + 8);
		data.insert(data.end(), static_cast<const uint8_t *>(p), static_cast<const uint8_t *>(p) + bytes);
		data.resize((data.size() + 3) & ~size_t(3));
		count++;
	};
	auto floats = [&](const char *name, const std::vector<float> &v) {
		section(name, TableFile::Float32, v.size(), v.data(), 4 * v.size());
	};

	auto wave = [&](unsigned int n, double step, double scale) {
		std::vector<float> v(n);
		for (unsigned int i = 0; ffcc && i < n; i++)
			v[i] = scale * std::sin(i * step);
		return v;
	};
	floats("awb.kbase", wave(8 * 33 * 64, 0.7, 0.5));
	floats("awb.kext", wave(4 * 8 * 33 * 64, 0.3, 0.2));
	floats("awb.bbase", wave(64 * 64, 0.11, 1));
	floats("awb.bext", wave(4 * 64 * 64, 0.05, 0.5));
	floats("awb.hist", { -1.1f, 0.05f, 0.07f });
	floats("awb.knots", { -3, -1, 2, 5 });
	floats("awb.kalman", { 0.01f });
	std::vector<float> calibration{ 7, 0.3f, 0.01f, -4, 0.125f };
	calibration.resize(33);
	floats("awb.calibration", calibration);
	floats("awb.brightness", { 1.7f, 12.5f });
	const float trust = ffcc ? 0.5f : 0;
	floats("awb.trust", { -10, trust, 20, trust });
	floats("awb.ccm", { 0, 500, 1000, 20000, 1, 0, 0, 0, 1, 0, 0, 0, 1 });
	floats("awb.converge", { 0.25f, 0.25f, 1, 0.25f, 1, -20, 20, 0.02f });

	constexpr int kSize = 64;
	constexpr float kStep = 0.03f, kMin = 0.2f, kMax = kMin + kStep * (kSize - 1);
	std::vector<uint8_t> lut(0x1cc + 4 * kSize * kSize, 0);
	auto put = [&](size_t o, auto v) { memcpy(&lut[o], &v, sizeof(v)); };
	put(0, kMin), put(4, kMax), put(8, kMin), put(12, kMax);
	put(16, int32_t(kSize)), put(20, int32_t(kSize));
	for (int k = 0; k < 12; k++) {
		const size_t o = 0x18 + 0x24 * k;
		const int cell = 5 * (k + 1);
		put(o + 4, kMin + kStep * cell), put(o + 8, kMax - kStep * cell);
		put(o + 12, int32_t(cell)), put(o + 16, int32_t(kSize - 1 - cell));
		put(o + 28, kStep), put(o + 32, kStep);
	}
	for (int y = 0; y < kSize; y++) {
		for (int x = 0; x < kSize; x++) {
			const double rg = kMin + kStep * x, bg = kMin + kStep * y;
			const size_t o = 0x1cc + 2 * (y * kSize + x);
			put(o, uint16_t(std::min(4500 * std::pow(bg / rg, 0.7), 20000.0)));
			put(o + 2 * kSize * kSize, int16_t(100 * std::log(rg * bg / 0.36)));
		}
	}
	section("awb.lut", TableFile::Uint8, lut.size(), lut.data(), lut.size());

	if (video)
		floats("awb.video", { 10, 0.1f, 0.1f, 0.1f, 0.1f,
				      1, 4, 0, 12000, 1500, -15, 15,
				      1, 2, 0, cold, 1, 6000, 3000,
				      1, 1, 0, 1,
				      1, 4, 0, 0.02f, 0, 0.1f, 1 });
	for (size_t i = 0; i < preference.size(); i++)
		section(i ? "awb.preference.video" : "awb.preference", TableFile::Uint8,
			preference[i].size(), preference[i].data(), preference[i].size());
	for (size_t i = 0; i < ghawb.size(); i++)
		section(i ? "awb.ghawb.video" : "awb.ghawb", TableFile::Uint8,
			ghawb[i].size(), ghawb[i].data(), ghawb[i].size());
	memcpy(&data[8], &count, 4);
	std::ofstream file(path, std::ios::binary);
	file.write(reinterpret_cast<const char *>(data.data()), data.size());
	return file.good();
}

} /* namespace synthetic */
