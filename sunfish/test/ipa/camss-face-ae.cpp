/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Face-priority Google AE (google_ae.cpp): the stock GABC wrapper's face ROI
 * conversion, SpatialRoiAnalysis::CalculateRoiLuma against a brute-force
 * reference, and fail-closed inputs. On invented tables
 * (camss-google-ae-synthetic.h): no faces as the AE of 0a3c152 (a trace
 * recorded from it, or with the AE frame ids from 1 as in 9a817d2 one
 * recorded from that), the face gate, weight and blend, the face BV, upper
 * bound and DRC tables and the face speed scale. With the private tables and
 * a recorded statistics buffer (LIBCAMERA_CAMSS_GOOGLE_TABLES, LIBCAMERA_CAMSS_FACE_QCIS
 * of the front 3264x2448 mode, LIBCAMERA_CAMSS_FACE_MODE=WxH to change it)
 * it also replays the AE with synthetic faces: the first metered frame
 * against the stock CombineMeasuredLumas formula, and the converged exposure.
 */

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
#include <string.h>
#include <unistd.h>

#include "camss-google-ae-synthetic.h"
#include "google_ae.h"

using namespace libcamera::ipa::camss::google;

namespace {

unsigned int checks = 0;

#define CHECK(condition)                                                    \
	do {                                                                \
		checks++;                                                   \
		if (!(condition)) {                                         \
			std::cerr << "FAIL line " << __LINE__ << ": " #condition "\n"; \
			std::exit(1);                                       \
		}                                                           \
	} while (0)

bool near(double a, double b, double tol = 1e-6)
{
	return std::abs(a - b) <= tol * std::max(1.0, std::abs(b));
}

bool same(const AeRoi &r, float x, float y, float w, float h, bool inside = true)
{
	return near(r.x, x) && near(r.y, y) && near(r.width, w) && near(r.height, h) &&
	       r.inside == inside;
}

/* CalculateRoiLuma in double, written from the decompiled loop */
std::pair<double, double> reference(const std::vector<float> &map, unsigned int cols,
				    unsigned int rows, const AeRoi &roi, double k)
{
	/* The cell range is float32 in the stock code too */
	const unsigned int x0 = roi.x * float(cols), x1 = (roi.x + roi.width) * float(cols);
	const unsigned int y0 = roi.y * float(rows), y1 = (roi.y + roi.height) * float(rows);
	if (x1 == x0 || y1 == y0)
		return { 0, 0 };
	double sum = 0, weight = 0;
	for (unsigned int y = y0; y < y1; y++) {
		for (unsigned int x = x0; x < x1; x++) {
			const double dy = double(y - y0) / (y1 - y0) - 0.5;
			const double dx = double(x - x0) / (x1 - x0) - 0.5;
			const double w = 1 - k * std::hypot(dx, dy) / std::sqrt(0.5);
			weight += w;
			sum += w * map[y * cols + x];
		}
	}
	weight = std::max(weight, 1.0);
	return { sum / weight, weight };
}

void pure()
{
	const std::array<float, 4> vga{ 0, 0, 640, 480 };
	const float nan = std::numeric_limits<float>::quiet_NaN();
	const float inf = std::numeric_limits<float>::infinity();

	auto r = faceRois({ { 100, 50, 64, 48 } }, vga);
	CHECK(r.size() == 1 && same(r[0], 100 / 640.f, 50 / 480.f, 64 / 640.f, 48 / 480.f));
	/* Stock saturates left/top and keeps the size: the box moves inside */
	r = faceRois({ { -50, -20, 100, 80 } }, vga);
	CHECK(r.size() == 1 && same(r[0], 0, 0, 100 / 640.f, 80 / 480.f));
	/* and cuts it at the far edges */
	r = faceRois({ { 600, 450, 100, 80 } }, vga);
	CHECK(r.size() == 1 && same(r[0], 600 / 640.f, 450 / 480.f, 40 / 640.f, 30 / 480.f));
	/* Coordinates relative to the crop */
	r = faceRois({ { 100, 50, 100, 100 } }, { 50, 50, 200, 100 });
	CHECK(r.size() == 1 && same(r[0], 0.25f, 0, 0.5f, 1));
	/* Order kept, at most ten */
	std::vector<std::array<float, 4>> many;
	for (int i = 0; i < 12; i++)
		many.push_back({ 10.f * i, 0, 10, 10 });
	r = faceRois(many, vga);
	CHECK(r.size() == 10 && near(r[9].x, 90 / 640.f));

	/* Fail closed */
	CHECK(faceRois({}, vga).empty());
	for (const std::array<float, 4> &bad :
	     { std::array<float, 4>{ nan, 0, 10, 10 }, { 0, inf, 10, 10 }, { 0, 0, 0, 10 },
	       { 0, 0, 10, -1 }, { 0, 0, nan, 10 }, { 640, 0, 10, 10 }, { 0, 480, 10, 10 },
	       { 700, 100, 10, 10 } })
		CHECK(faceRois({ bad }, vga).empty());
	for (const std::array<float, 4> &crop :
	     { std::array<float, 4>{ 0, 0, 0, 480 }, { 0, 0, 640, -1 }, { nan, 0, 640, 480 },
	       { 0, 0, inf, 480 } })
		CHECK(faceRois({ { 100, 50, 64, 48 } }, crop).empty());
	r = faceRois({ { nan, 0, 10, 10 }, { 100, 50, 64, 48 } }, vga);
	CHECK(r.size() == 1 && near(r[0].x, 100 / 640.f));

	/* CalculateRoiLuma */
	const unsigned int cols = 64, rows = 48;
	std::vector<float> map(cols * rows);
	std::mt19937 rng(1);
	std::uniform_real_distribution<float> level(0, 1023);
	for (float &v : map)
		v = level(rng);
	for (int i = 0; i < 200; i++) {
		std::uniform_real_distribution<float> pos(0, 0.9f);
		AeRoi roi{ pos(rng), pos(rng), 0, 0, true };
		roi.width = std::uniform_real_distribution<float>(0.02f, 1 - roi.x)(rng);
		roi.height = std::uniform_real_distribution<float>(0.03f, 1 - roi.y)(rng);
		const auto [luma, weight] = roiLuma(map, cols, rows, roi, 0.3f);
		const auto [rl, rw] = reference(map, cols, rows, roi, 0.3);
		CHECK(near(luma, rl, 1e-4) && near(weight, rw, 1e-4));
	}
	/* A uniform region reads its level; the centre weighs most */
	std::vector<float> flat(cols * rows, 300.f);
	auto [l, w] = roiLuma(flat, cols, rows, { 0.25f, 0.25f, 0.5f, 0.5f, true }, 0.3f);
	CHECK(near(l, 300, 1e-5) && w > 1);
	std::vector<float> spot(cols * rows, 0.f);
	spot[24 * cols + 32] = 1000;
	const float centre = roiLuma(spot, cols, rows, { 0.25f, 0.25f, 0.5f, 0.5f, true }, 0.3f).first;
	spot.assign(cols * rows, 0.f);
	spot[12 * cols + 16] = 1000;
	const float corner = roiLuma(spot, cols, rows, { 0.25f, 0.25f, 0.5f, 0.5f, true }, 0.3f).first;
	CHECK(centre > 1.42f * corner && centre < 1.44f * corner && corner > 0);
	/* One cell: weight 1 - k at the corner distance, raised to 1 */
	auto one = roiLuma(map, cols, rows, { 10.f / cols, 10.f / rows, 1.f / cols, 1.f / rows, true }, 0.3f);
	CHECK(near(one.second, 1) && near(one.first, 0.7 * map[10 * cols + 10], 1e-5));
	/* No whole cell column, outside the grid or a short map: nothing */
	CHECK(roiLuma(map, cols, rows, { 0.5f, 0.5f, 0.005f, 0.2f, true }, 0.3f).second == 0);
	CHECK(roiLuma(map, cols, rows, { 0.5f, 0.5f, 0.6f, 0.2f, true }, 0.3f).second == 0);
	CHECK(roiLuma(map, cols, rows, { -0.1f, 0.5f, 0.2f, 0.2f, true }, 0.3f).second == 0);
	CHECK(roiLuma({ 1.f, 2.f }, cols, rows, { 0.1f, 0.1f, 0.2f, 0.2f, true }, 0.3f).second == 0);
}

/* The 48-byte AWB-BG cells and the 1024-bin histogram of a QCIS buffer */
bool readQcis(const std::string &path, std::vector<uint8_t> *data, AeStats *stats)
{
	std::ifstream f(path, std::ios::binary);
	data->assign(std::istreambuf_iterator<char>(f), {});
	auto u16 = [&](size_t o) { uint16_t v; memcpy(&v, &(*data)[o], 2); return v; };
	auto u32 = [&](size_t o) { uint32_t v; memcpy(&v, &(*data)[o], 4); return v; };
	if (data->size() < 8 || u32(0) != 1) /* QCIS version 1 */
		return false;
	const size_t end = std::min<size_t>(8 + u32(4), data->size());
	for (size_t o = 8; o + 8 <= end;) {
		const uint16_t type = u16(o);
		const uint32_t size = u32(o + 4);
		if (size < 8 || o + size > end)
			return false;
		if (type == 0x8007 || (type == 0x8001 && !stats->regions)) { /* the split grid first, as the IPA */
			stats->cols = u16(o + 20);
			stats->rows = u16(o + 22);
			stats->regions = &(*data)[o + 48];
		} else if (type == 0x1 && size == 8 + 4096) {
			stats->histogram.resize(1024);
			memcpy(stats->histogram.data(), &(*data)[o + 8], 4096);
		}
		o += size;
	}
	return stats->regions && !stats->histogram.empty();
}

/* FaceSizeWeightAdjust x RoiWeightAdjust, from the decompile, on the mode's GABC table */
double expectedWeight(const std::vector<uint8_t> &t, double size, double roi, double avg)
{
	auto f = [&](size_t o) { float v; memcpy(&v, &t[0x100 + o], 4); return double(v); };
	const double mx = f(0x460), mn = f(0x464);
	double w = 0;
	if (mn < mx)
		w = size > mx ? f(0x468)
		  : size < mn ? f(0x46c)
			      : f(0x46c) + (f(0x468) - f(0x46c)) * (size - mn) / (mx - mn);
	double adj = 1;
	if (t[0x100 + 0x444] && roi >= 1e-4) {
		const size_t o = roi < avg ? 0x448 : 0x454;
		const double ratio = roi < avg ? avg / roi : roi / avg;
		double s = (ratio - f(o + 4)) / (f(o) - f(o + 4));
		s = std::min(std::max(s, 0.0), 1.0);
		adj = f(o + 8) + s * (1 - f(o + 8));
	}
	return std::min(std::max(w * adj, 0.0), 1.0);
}

/* The mid target column of a 12-byte BV table (GetBvRatio, CalculateLumaTargets) */
double baseTarget(const std::vector<uint8_t> &t, size_t table, double bv)
{
	auto f = [&](unsigned int i, size_t field) {
		float v;
		memcpy(&v, &t[0x100 + table + 12 * i + field], 4);
		return double(v);
	};
	unsigned int i = 0;
	while (i < 9 && bv > f(i, 0))
		i++;
	const unsigned int k = i ? i - 1 : 0;
	double s = 0;
	if (std::abs(f(k + 1, 0) - f(k, 0)) >= 1e-4)
		s = std::min(std::max((bv - f(k, 0)) / (f(k + 1, 0) - f(k, 0)), 0.0), 1.0);
	return f(k, 4) + s * (f(k + 1, 4) - f(k, 4));
}

/*
 * synthetic::run without faces, every fourth frame from 2 (traceRow), recorded
 * from this AE with the command in camss-google-ae-synthetic.h. Checked with
 * the AE before the histogram got the gcam scale (8e187b6), its band means
 * replaced frame by frame by those of the stock CalTargets run in an emulator:
 * the same within 9e-8.
 */
constexpr double kNoFaceTrace[][11] = {
	{ 0.01, 1, 10.48871891, 95, 94.99999881, 10, 10, 10, 10.58041819, 1, 1, },
	{ 0.00874136649, 1, 10.48871891, 171.5947383, 94.99999881, 8.74136649, 8.450476302, 8.450476302, 9.483951511, 1.034422934, 1.30218209, },
	{ 0.007248108937, 1, 11.49935743, 158.2502927, 94.99999881, 7.248108937, 5.845479918, 5.845479918, 7.623334128, 1.239951046, 1.683790641, },
	{ 0.006404495097, 1, 11.49935743, 131.8298223, 94.99999881, 6.404495097, 4.676094183, 4.676094183, 6.608363891, 1.369624915, 1.596121815, },
	{ 0.005923691277, 1, 11.49935743, 116.7948595, 94.99999881, 5.923691277, 4.081218405, 4.081218405, 6.040062747, 1.451451672, 1.596121815, },
	{ 0.005639640337, 1, 11.49935743, 108.1904021, 94.99999881, 5.639640337, 3.748032607, 3.748032607, 5.708170017, 1.504693509, 1.596121815, },
	{ 0.005467979502, 1, 11.49935743, 103.0948309, 94.99999881, 5.467979502, 3.509419746, 3.509419746, 5.509135893, 1.558086492, 1.688651961, },
	{ 0.005362744854, 1, 11.49935743, 100.0110089, 94.99999881, 5.362744854, 3.33842802, 3.33842802, 5.387768968, 1.606368273, 1.688651961, },
	{ 0.00525287474, 1, 11.49935743, 98.11886196, 94.99999881, 5.25287474, 3.236026775, 3.236026775, 5.312981998, 1.623248232, 1.688651961, },
	{ 0.005203439296, 1, 11.49935743, 96.14203086, 94.99999881, 5.203439296, 3.173692445, 3.173692445, 5.203439296, 1.639553733, 1.688651961, },
	{ 0.005203439296, 1, 11.49935743, 95.25212064, 94.99999881, 5.203439296, 3.108913308, 3.108913308, 5.203439296, 1.673716434, 1.688651961, },
	{ 0.005203439296, 1, 11.49935743, 95.25212064, 94.99999881, 5.203439296, 3.080169868, 3.080169868, 5.203439296, 1.689335172, 1.688651961, },
	{ 0.005203439296, 1, 11.49935743, 95.25212064, 94.99999881, 5.203439296, 3.080169868, 3.080169868, 5.203439296, 1.689335172, 1.688651961, },
	{ 0.005203439296, 1, 11.49935743, 95.25212064, 94.99999881, 5.203439296, 3.080169868, 3.080169868, 5.203439296, 1.689335172, 1.688651961, },
	{ 0.005203439296, 1, 11.49935743, 95.25212064, 94.99999881, 5.203439296, 3.080169868, 3.080169868, 5.203439296, 1.689335172, 1.688651961, },
};

/*
 * The first frame the AE meters a face on: 6 with frame ids from 0, 5 with
 * the stock ids from 1. Everything below is checked relative to it.
 */
unsigned int firstMetered(const std::vector<AeResult> &f)
{
	unsigned int i = 0;
	while (i < f.size() && f[i].roiWeight == 0)
		i++;
	CHECK(i == 5 || i == 6);
	return i;
}

void syntheticTables()
{
	using namespace synthetic;
	const std::string path = "/tmp/camss-face-ae-" + std::to_string(getpid()) + ".bin";
	const std::string unscaled = path + ".unscaled";
	CHECK(writeTables(path, { "3264x2448" }) && writeTables(unscaled, { "3264x2448" }, false));

	/* The dark patch of Scene as a face, in the pixels of the 3264x2448 mode */
	const float w = 3264, h = 2448;
	const std::vector<std::array<float, 4>> face{ { kFace[0] * w / kCols, kFace[1] * h / kRows,
							 kFace[2] * w / kCols, kFace[3] * h / kRows } };
	auto withFace = [&](GoogleAe &ae) { ae.setFaces(faceRois(face, { 0, 0, w, h })); };
	const auto none = run(path, kTraceFrames, [](GoogleAe &) {});
	const auto f = run(path, kTraceFrames, withFace);
	/* The face speed scale off (T+0x5e0 = 0) */
	const auto off = run(unscaled, kTraceFrames, withFace);
	unlink(unscaled.c_str());
	CHECK(none.size() == kTraceFrames && f.size() == kTraceFrames && off.size() == kTraceFrames);
	const unsigned int first = firstMetered(f);

	/* No faces. 1e-7 leaves margin for the ten printed digits across architectures. */
	for (unsigned int i = 2, row = 0; i < kTraceFrames; i += 4, row++) {
		const auto v = traceRow(none[i]);
		for (unsigned int k = 0; k < v.size(); k++)
			CHECK(near(v[k], kNoFaceTrace[row][k], 1e-7));
		CHECK(none[i].roiWeight == 0);
	}

	/* No face metered before the first metered frame: as without faces */
	for (unsigned int i = 0; i < first; i++)
		CHECK(f[i].roiWeight == 0 && traceRow(f[i]) == traceRow(none[i]) &&
		      traceRow(off[i]) == traceRow(none[i]));

	/*
	 * First metered frame: the face weight is the size ramp times the darker-face
	 * ramp, both inside their ramps here, and blends the mid luma. The
	 * target is the face BV table's under the face upper bound.
	 */
	const AeResult &a = f[first];
	const std::vector<uint8_t> table = gabc();
	const double sizeWeight = 0.3 + 0.6 * (3.0 / 16 - 0.12) / (0.5 - 0.12);
	std::cout << "synthetic face frame " << first << ": average " << a.averageLuma << " face " << a.roiLuma
		  << " weight " << a.roiWeight << " (size " << sizeWeight << ") mid " << a.luma
		  << " target " << a.target << "\n";
	CHECK(a.averageLuma == none[first].averageLuma && a.roiLuma > 0 && a.roiLuma < a.averageLuma);
	CHECK(near(a.roiWeight, expectedWeight(table, 3.0 / 16, a.roiLuma, a.averageLuma)));
	CHECK(a.roiWeight > 0.5 * sizeWeight && a.roiWeight < 0.99 * sizeWeight);
	CHECK(near(a.luma, a.averageLuma + a.roiWeight * (a.roiLuma - a.averageLuma), 1e-9));
	CHECK(near(none[first].target, kFrameHi * kFrameTarget) && near(a.target, kFaceHi * kFaceTarget));
	/* Below, inside and above the size ramp */
	for (unsigned int cols : { 1, 3, 10 }) {
		const std::vector<std::array<float, 4>> rect{ { 3 * w / kCols, face[0][1], cols * w / kCols, face[0][3] } };
		const auto r = run(path, first + 1, [&](GoogleAe &ae) { ae.setFaces(faceRois(rect, { 0, 0, w, h })); });
		CHECK(r.size() == first + 1 && r[first].roiWeight > 0 &&
		      near(r[first].roiWeight, expectedWeight(table, cols / 16.0, r[first].roiLuma, r[first].averageLuma)));
	}
	unlink(path.c_str());

	/*
	 * The face speed scale: on the first face frame (same state before
	 * it) the warm PSA step of the mid TES is kFaceSpeed of the unscaled
	 * one, and the scaled filter speed changes the Gcam DRC gain, which is
	 * computed before the loops.
	 */
	const double step = std::log(f[first].tes[0] / f[first - 1].tes[0]);
	const double unscaledStep = std::log(off[first].tes[0] / off[first - 1].tes[0]);
	std::cout << "synthetic face frame " << first << ": mid TES step " << step << " (unscaled " << unscaledStep
		  << "), gcam DRC " << f[first].gcam.drcGain << " (unscaled " << off[first].gcam.drcGain << ")\n";
	CHECK(unscaledStep > 0.01 && near(step, kFaceSpeed * unscaledStep, 1e-6));
	CHECK(std::abs(f[first].gcam.drcGain / off[first].gcam.drcGain - 1) > 1e-3);

	/* Converged: more exposure for the dark face, the face DRC cap */
	const AeResult &n = none.back(), &c = f.back();
	std::cout << "synthetic converged: mid TES " << c.tes[0] << " (none " << n.tes[0] << "), DRC "
		  << c.drcGain << " (none " << n.drcGain << ")\n";
	CHECK(c.tes[0] > 1.1 * n.tes[0] && std::abs(c.luma / c.target - 1) < 0.05);
	CHECK(n.drcGain < kFrameDrc && c.drcGain > kFrameDrc && c.drcGain < kFaceDrc);
}

void replay(const char *tablesPath, const char *qcisPath)
{
	unsigned int width = 3264, height = 2448;
	if (const char *mode = std::getenv("LIBCAMERA_CAMSS_FACE_MODE"))
		CHECK(sscanf(mode, "%ux%u", &width, &height) == 2);
	TableFile tables;
	CHECK(tables.load(tablesPath));
	std::vector<uint8_t> gabc;
	CHECK(tables.get("ae.gabc." + std::to_string(width) + "x" + std::to_string(height),
			 TableFile::Uint8, 1924, &gabc));
	std::vector<uint8_t> data;
	AeStats stats{};
	CHECK(readQcis(qcisPath, &data, &stats));
	/* The recorded grid is past the black level subtraction, 14 bits */
	stats.black = 0;
	stats.white = 16383;
	stats.exposureTime = 0.01;
	stats.gain = 1;
	stats.histogramScale = 16;

	auto run = [&](const std::vector<std::array<float, 4>> &faces, unsigned int frames) {
		GoogleAe ae;
		CHECK(ae.init(tables, width, height));
		ae.setLimits({ 1e-5, 0.0333, 1, 16, 0.0333, 16 });
		ae.setFlicker(1); /* no flicker snapping */
		std::vector<AeResult> out;
		for (unsigned int i = 0; i < frames; i++) {
			ae.setFaces(faceRois(faces, { 0, 0, float(width), float(height) }));
			out.push_back(ae.process(stats));
		}
		return out;
	};
	auto identical = [](const std::vector<AeResult> &a, const std::vector<AeResult> &b) {
		for (size_t i = 0; i < a.size(); i++)
			if (a[i].exposureTime != b[i].exposureTime || a[i].gain != b[i].gain ||
			    a[i].luma != b[i].luma || a[i].target != b[i].target ||
			    a[i].tes != b[i].tes)
				return false;
		return true;
	};

	constexpr unsigned int kFrames = 200;
	const auto none = run({}, kFrames);
	/* Fail closed: rejected faces change nothing */
	const float nan = std::numeric_limits<float>::quiet_NaN();
	for (const std::array<float, 4> &bad :
	     { std::array<float, 4>{ nan, 500, 300, 900 }, { 2000, 500, 0, 900 },
	       { float(width), 500, 300, 900 }, { 2000, float(height), 300, 900 } })
		CHECK(identical(run({ bad }, kFrames), none));

	/* A face over a dark and one over a bright part of the scene, 9 % of the width */
	const float fw = 0.09f * width, top = 0.3f * height, fh = 0.4f * height;
	const auto dark = run({ { 0.77f * width, top, fw, fh } }, kFrames);
	const auto bright = run({ { 0.13f * width, top, fw, fh } }, kFrames);
	const unsigned int first = firstMetered(dark);

	for (const auto *face : { &dark, &bright }) {
		const auto &f = *face;
		/* No ROI luma before the first metered frame: as without a face */
		for (unsigned int i = 0; i < first; i++)
			CHECK(f[i].roiWeight == 0 && f[i].luma == none[i].luma &&
			      f[i].tes == none[i].tes);
		/* First metered frame: same metering so far, then the stock combination */
		const AeResult &a = f[first];
		CHECK(a.averageLuma == none[first].averageLuma && none[first].roiWeight == 0);
		CHECK(a.roiWeight > 0);
		CHECK(near(a.roiWeight, expectedWeight(gabc, 0.09, a.roiLuma, a.averageLuma)));
		CHECK(near(a.luma, a.averageLuma + a.roiWeight * (a.roiLuma - a.averageLuma), 1e-9));
		std::cout << (face == &dark ? "dark" : "bright") << " face frame " << first << ": average "
			  << a.averageLuma << " face " << a.roiLuma << " weight " << a.roiWeight
			  << " mid " << a.luma << " target " << a.target << " (none "
			  << none[first].target << ")\n";
	}
	CHECK(dark[first].roiLuma < dark[first].averageLuma && bright[first].roiLuma > bright[first].averageLuma);

	/*
	 * A metered face takes the mid target from the face BV table. Checked
	 * where the frame's target is its table's, not the histogram bound.
	 */
	const double bv = none[first - 1].bv;
	if (near(none[first].target, baseTarget(gabc, 0x10, bv)))
		CHECK(near(dark[first].target, baseTarget(gabc, 0x88, bv)) &&
		      near(bright[first].target, baseTarget(gabc, 0x88, bv)));
	else
		std::cout << "target bound by the histogram, face table not checked\n";

	/* The widest face sets the size weight, across the table's size range */
	for (float size : { 0.15f, 0.25f, 0.4f, 0.6f }) {
		const auto f = run({ { (0.5f - size / 2) * width, top, size * width, fh } }, first + 1);
		CHECK(near(f[first].roiWeight, expectedWeight(gabc, size, f[first].roiLuma, f[first].averageLuma)));
	}
	/* A wide bright face, where the luma ratio may push the weight past 1 */
	const auto wide = run({ { 0, top, 0.35f * width, fh } }, first + 1);
	CHECK(near(wide[first].roiWeight, expectedWeight(gabc, 0.35, wide[first].roiLuma, wide[first].averageLuma)));
	/* Two faces: their lumas pooled by the weight sums, the widest one's size */
	const auto both = run({ { 0.13f * width, top, 2 * fw, fh },
				{ 0.77f * width, top, fw, fh } }, first + 1);
	CHECK(both[first].roiLuma > dark[first].roiLuma && both[first].roiLuma < bright[first].roiLuma);
	CHECK(near(both[first].roiWeight,
		   expectedWeight(gabc, 0.18, both[first].roiLuma, both[first].averageLuma)));
	CHECK(dark[first].luma < none[first].luma && bright[first].luma > none[first].luma);

	/* Converged: the dark face gets more exposure, the bright one less */
	const AeResult &d = dark.back(), &n = none.back(), &b = bright.back();
	std::cout << "converged mid TES: dark face " << d.tes[0] << ", none " << n.tes[0]
		  << ", bright face " << b.tes[0] << "\n";
	CHECK(d.tes[0] > 1.02 * n.tes[0] && b.tes[0] < n.tes[0] / 1.02);
	for (const AeResult *r : { &d, &n, &b })
		CHECK(std::abs(r->luma / r->target - 1) < 0.2);
}

} /* namespace */

int main()
{
	pure();
	syntheticTables();
	const char *tables = std::getenv("LIBCAMERA_CAMSS_GOOGLE_TABLES");
	const char *qcis = std::getenv("LIBCAMERA_CAMSS_FACE_QCIS");
	if (tables && qcis)
		replay(tables, qcis);
	else
		std::cout << "replay skipped: no LIBCAMERA_CAMSS_GOOGLE_TABLES/LIBCAMERA_CAMSS_FACE_QCIS\n";
	std::cout << "camss-face-ae: PASS (" << checks << " checks)\n";
	return 0;
}
