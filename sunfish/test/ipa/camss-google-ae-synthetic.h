/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Google AE tables and statistics with invented values, so the AE runs in CI
 * without the owner's tables: a GABC mode table (google_ae.cpp offsets) with
 * distinct frame and face tables, the face speed scale on and the face weight
 * inside its ramps, the flicker blob and the Gcam sections, and a statistics
 * grid with a dark face patch and a bright window.
 *
 * The no-face trace in camss-face-ae.cpp is recorded with:
 *   g++ -std=c++20 -O2 -DCAMSS_GOOGLE_AE_RECORD -I<tree>/src/ipa/camss \
 *       -x c++ camss-google-ae-synthetic.h <tree>/src/ipa/camss/google_ae.cpp
 */

#pragma once

#include <array>
#include <fstream>
#include <stdint.h>
#include <string.h>
#include <string>
#include <vector>

#include "google_ae.h"

namespace synthetic {

using namespace libcamera::ipa::camss::google;

constexpr size_t kGabcSize = 1924;
constexpr size_t kView = 0x100;
constexpr size_t kSa = 0x580;

/* Frame and face BV tables: mid target, histogram upper bound, DRC cap */
constexpr float kFrameTarget = 100, kFaceTarget = 300;
constexpr float kFrameHi = 0.95f, kFaceHi = 0.9f;
constexpr float kFrameDrc = 2.0f, kFaceDrc = 3.2f;
constexpr float kFaceSpeed = 0.6f;

/*
 * \a gain is the share of the way to the target per frame, \a boost its extra
 * exponent far from it, \a afLuma the lowest luma for the AF (0: none)
 */
inline std::vector<uint8_t> gabc(bool faceSpeed = true, float gain = 0.5f, float boost = 0.5f,
				 float afLuma = 0)
{
	std::vector<uint8_t> t(kGabcSize, 0);
	auto f = [&](size_t o, float v) { memcpy(&t[o], &v, 4); };
	auto u16 = [&](size_t o, uint16_t v) { memcpy(&t[o], &v, 2); };
	auto u32 = [&](size_t o, uint32_t v) { memcpy(&t[o], &v, 4); };
	/* Ten rows of \a stride bytes, the BV in field 0, \a a and \a b after it */
	auto rows = [&](size_t o, size_t stride, float a, float b = 0) {
		for (unsigned int i = 0; i < 10; i++) {
			f(o + stride * i, -6.0f + 2 * i);
			f(o + stride * i + 4, a);
			if (stride == 12)
				f(o + stride * i + 8, b);
		}
	};

	f(0x08, 0.25f), f(0x0c, 0.5f), f(0x10, 0.25f); /* luma of R, G, B */
	u16(0x14, 10);
	f(0x18, kFrameHi * kFrameTarget); /* initial luma: converged (warm) from frame 0 */
	f(0x1c, 100), f(0x20, 2.2f), f(0x24, 100); /* APEX */
	u32(0x28, 2); /* BV median of 5 */
	f(0x30, 2); /* EV range */
	u16(0x34, 900), f(0x38, 0.45f), u16(0x3c, 50), f(0x40, 0.5f);
	f(0x44, 0.5f), f(0x48, 1), f(0x4c, 0.2f); /* centre weights */
	for (unsigned int band = 0; band < 4; band++) {
		f(0x58 + 8 * band, 0.25f * band), f(0x5c + 8 * band, band < 3 ? 0.25f * (band + 1) : 0.99f);
		for (unsigned int k = 0; k < 4; k++)
			f(0xd8 - 0x20 * band + 8 * k, -4.0f + 4 * k), f(0xdc - 0x20 * band + 8 * k, 30.0f + 10 * band);
	}
	f(0xf8, 0.5f);
	f(0xfc, 0.3f); /* ROI falloff */

	rows(kView + 0x10, 12, kFrameTarget);
	rows(kView + 0x88, 12, kFaceTarget);
	rows(kView + 0x178, 8, 1.05f); /* lower bound: above the upper one, so the target is the upper */
	rows(kView + 0x1c8, 8, kFrameHi);
	rows(kView + 0x218, 8, kFaceHi);
	rows(kView + 0x268, 8, kFrameDrc);
	rows(kView + 0x2b8, 8, kFaceDrc);
	rows(kView + 0x308, 12, 1.5f, 1.2f); /* dark boost cap, want */
	rows(0x480, 8, 4.0f); /* under-exposure cap */
	f(0x4d4, afLuma), f(0x4d8, 2 * afLuma);

	f(0x530, 0.05f);
	u32(0x534, 20), u32(0x538, 2), f(0x53c, 0.75f), f(0x540, 0.2f); /* filter speed */
	t[0x544] = 2; /* RoiWeightAdjust */
	f(0x548, 5), f(0x54c, 1), f(0x550, 0.5f); /* darker face */
	f(0x554, 3.5f), f(0x558, 1), f(0x55c, 0.25f); /* brighter face */
	f(0x560, 0.5f), f(0x564, 0.12f), f(0x568, 0.9f), f(0x56c, 0.3f); /* face size weight */

	f(kSa, 10), f(kSa + 4, 0.035f);
	for (unsigned int i = 0; i < 4; i++)
		f(kSa + 8 + 4 * i, gain), f(kSa + 0x18 + 4 * i, i > 1 ? 0.0f : i ? 0.1f : 0.9f);
	t[kSa + 0x28] = 1; /* every frame */
	t[kSa + 0x2c] = 2;
	f(kSa + 0x30, 0), f(kSa + 0x34, 0.5f), f(kSa + 0x38, boost);
	f(kSa + 0x44, 0), f(kSa + 0x48, 0.5f), f(kSa + 0x4c, boost);
	t[kSa + 0x60] = faceSpeed ? 2 : 0;
	f(kSa + 0x64, kFaceSpeed);
	f(kSa + 0x70, 0.5f);

	u32(0x6b0, 0);
	t[0x6b4] = 4;
	const float stairs[8] = { 1, 0.1f, 1, 33, 4, 33, 16, 33 }; /* gain, ms */
	memcpy(&t[0x6b8], stairs, sizeof(stairs));
	return t;
}

/* The motion rule: even weights, a least motion of 0.01 px, 1/4 1/2 1/4 filter, 1 px of blur, gains 4 and 8, 40 ms */
inline const std::vector<float> kTuning = { 0.1f, 0.7f, 1, 1, 0.01f, 0.25f, 0.5f, 0.25f, 1, 4, 8, 40, 2, 8,
					    0, 1, 10, 1, 10, 4, 50, 8, 50, 16, 99999, 16 };

/* A face counts 7 in its middle and half of that at its corners, a tap 3 more and twice as wide */
inline const std::vector<float> kRegions = { 7, 0.5f, 1, 0.1f, 3, 2, 0.8f };

/*
 * A table file with gabc() for each "WxH" of \a modes and the other AE
 * sections, those of the motion rule only if given
 */
inline bool writeTables(const std::string &path, const std::vector<std::string> &modes,
			bool faceSpeed = true, float gain = 0.5f, float boost = 0.5f,
			const std::vector<float> &motion = {}, const std::vector<float> &net = {},
			const std::vector<float> &regions = {}, float afLuma = 0,
			float shortLevel = 128)
{
	std::vector<uint8_t> data{ 'G', '3', 'A', 'T', 1, 0, 0, 0, 0, 0, 0, 0 };
	uint32_t count = 0;
	auto section = [&](const std::string &name, uint32_t type, uint32_t n, const void *p, size_t bytes) {
		char id[24] = {};
		strncpy(id, name.c_str(), sizeof(id) - 1);
		data.insert(data.end(), id, id + 24);
		const uint32_t head[2] = { type, n };
		data.insert(data.end(), reinterpret_cast<const uint8_t *>(head),
			    reinterpret_cast<const uint8_t *>(head) + 8);
		data.insert(data.end(), static_cast<const uint8_t *>(p), static_cast<const uint8_t *>(p) + bytes);
		data.resize((data.size() + 3) & ~size_t(3));
		count++;
	};

	const std::vector<uint8_t> table = gabc(faceSpeed, gain, boost, afLuma);
	for (const std::string &mode : modes)
		section("ae.gabc." + mode, TableFile::Uint8, table.size(), table.data(), table.size());
	const std::vector<uint8_t> flicker(112, 0);
	section("ae.flicker", TableFile::Uint8, flicker.size(), flicker.data(), flicker.size());
	const float tone[2] = { 0, 1 };
	section("ae.gcam.tone", TableFile::Float32, 2, tone, sizeof(tone));
	/* window, threshold, alignment, -, tag scale, offset, norm */
	const float knn[11] = { 10, 10, 0.5f, 0.5f, 0.5f, 0, 1, 1, 1, 1, 1 };
	section("ae.gcam.knn.f", TableFile::Float32, 11, knn, sizeof(knn));
	std::array<uint16_t, 64> weights;
	weights.fill(1);
	section("ae.gcam.knn.w", TableFile::Uint16, 64, weights.data(), sizeof(weights));
	GcamScene record{};
	record.f0 = shortLevel;
	section("ae.gcam.knn0", TableFile::Uint8, sizeof(record), &record, sizeof(record));
	record.f0 = 128;
	section("ae.gcam.knn1", TableFile::Uint8, sizeof(record), &record, sizeof(record));
	const float sensor[2] = { 0.1f, 33 }, limits[6] = { 4, 16, 1, 1, 1.1f, 1 }, split[2] = { 0, 1 };
	section("ae.gcam.sensor", TableFile::Float32, 2, sensor, sizeof(sensor));
	section("ae.gcam.limits", TableFile::Float32, 6, limits, sizeof(limits));
	section("ae.gcam.hdrsplit", TableFile::Float32, 2, split, sizeof(split));
	if (!motion.empty()) {
		section("ae.gcam.motion", TableFile::Float32, motion.size(), motion.data(), motion.size() * 4);
		section("ae.gcam.motion.net", TableFile::Float32, net.size(), net.data(), net.size() * 4);
		section("ae.gcam.motion.regions", TableFile::Float32, regions.size(), regions.data(),
			regions.size() * 4);
	}

	memcpy(&data[8], &count, 4);
	std::ofstream file(path, std::ios::binary);
	file.write(reinterpret_cast<const char *>(data.data()), data.size());
	return file.good();
}

/*
 * A 16 x 12 grey grid taken at 10 ms x1, 10-bit: background 150, a dark face
 * patch of 40 (columns 10-12, rows 4-8) and a bright window of 950 (columns
 * 1-4, rows 1-3).
 */
constexpr unsigned int kCols = 16, kRows = 12;
constexpr unsigned int kFace[4] = { 10, 4, 3, 5 }; /* column, row, columns, rows */

struct Scene {
	std::vector<uint8_t> cells;
	AeStats stats{};

	Scene()
		: cells(kCols * kRows * 48, 0)
	{
		std::vector<uint32_t> histogram(1024, 0);
		for (unsigned int y = 0; y < kRows; y++) {
			for (unsigned int x = 0; x < kCols; x++) {
				uint32_t level = 150;
				if (x >= kFace[0] && x < kFace[0] + kFace[2] && y >= kFace[1] && y < kFace[1] + kFace[3])
					level = 40;
				else if (x >= 1 && x <= 4 && y >= 1 && y <= 3)
					level = 950;
				uint8_t *cell = &cells[(y * kCols + x) * 48];
				for (unsigned int c = 0; c < 4; c++) {
					const uint32_t sum = 100 * level;
					const uint16_t n = 100;
					memcpy(cell + 4 * c, &sum, 4);
					memcpy(cell + 16 + 2 * c, &n, 2);
				}
				histogram[level] += 400;
			}
		}
		stats = { cells.data(), kCols, kRows, 0, 1023, histogram, 0.01, 1, 1 };
	}
};

/* \a frames of the AE on Scene with the tables of \a path, its faces set by \a faces before each frame */
template<typename SetFaces>
std::vector<AeResult> run(const std::string &path, unsigned int frames, SetFaces faces)
{
	TableFile tables;
	GoogleAe ae;
	std::vector<AeResult> out;
	if (!tables.load(path) || !ae.init(tables, 3264, 2448))
		return out;
	ae.setLimits({ 1e-5, 0.0333, 1, 16, 0.0333, 16 });
	ae.setFlicker(1); /* no flicker snapping, no time zone */
	const Scene scene;
	for (unsigned int i = 0; i < frames; i++) {
		faces(ae);
		out.push_back(ae.process(scene.stats));
	}
	return out;
}

constexpr unsigned int kTraceFrames = 60;

/* The values of a no-face trace row, every fourth frame from 2 */
inline std::array<double, 11> traceRow(const AeResult &r)
{
	return { r.exposureTime, r.gain, r.bv, r.luma, r.target, r.tes[0], r.tes[1],
		 r.tes[2], r.tes[3], r.drcGain, r.gcam.drcGain };
}

} /* namespace synthetic */

#ifdef CAMSS_GOOGLE_AE_RECORD
#include <stdio.h>
#include <unistd.h>

int main()
{
	const std::string path = "/tmp/camss-google-ae-record-" + std::to_string(getpid()) + ".bin";
	if (!synthetic::writeTables(path, { "3264x2448" }))
		return 1;
	const auto trace = synthetic::run(path, synthetic::kTraceFrames, [](auto &) {});
	unlink(path.c_str());
	if (trace.size() != synthetic::kTraceFrames)
		return 1;
	for (unsigned int i = 2; i < trace.size(); i += 4) {
		printf("\t{");
		for (double v : synthetic::traceRow(trace[i]))
			printf(" %.10g,", v);
		printf(" },\n");
	}
	return 0;
}
#endif
