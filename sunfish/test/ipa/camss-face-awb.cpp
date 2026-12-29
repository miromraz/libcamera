/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Self-check of the stock face channels in the Google AWB's FFCC: the face
 * conversion, the face mask (cell ranges as the stock grid conversion gives
 * them), hard-binned face histograms of the face cells alone, the face
 * kernels, and the whole estimate with invented tables. All tuning values
 * here are invented.
 */

#include <bit>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <random>
#include <string.h>
#include <unistd.h>

#include "google_awb.h"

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

constexpr float kThreshold = 0.41f;
constexpr double kFirstBin = -1.1, kBinSize = 0.05, kPad = 0.07;

/* The cells [x0, x1] x [y0, y1] and nothing else are set */
bool box(const std::vector<uint8_t> &mask, unsigned int w, int x0, int x1, int y0, int y1)
{
	for (unsigned int i = 0; i < mask.size(); i++) {
		const int x = i % w, y = i / w;
		if (mask[i] != (x >= x0 && x <= x1 && y >= y0 && y <= y1))
			return false;
	}
	return true;
}

unsigned int count(const std::vector<uint8_t> &mask)
{
	unsigned int n = 0;
	for (uint8_t m : mask)
		n += m;
	return n;
}

void testMask()
{
	/* Square boxes in cells of the longer side, rounded half away from zero */
	CHECK(box(awbFaceMask({ { 0.25f, 0.5f, 0.2f, 0 } }, 64, 48, kThreshold), 64, 10, 21, 18, 29));
	CHECK(box(awbFaceMask({ { 0.25f, 0.5f, 0.2f, 0 } }, 48, 64, kThreshold), 48, 6, 17, 26, 37));
	CHECK(box(awbFaceMask({ { 0.5f, 0.5f, 0.1f, 0 } }, 64, 48, kThreshold), 64, 29, 34, 21, 26));
	/* Clamped at the grid */
	CHECK(box(awbFaceMask({ { 0.0f, 0.0f, 0.2f, 0 } }, 64, 48, kThreshold), 64, 0, 5, 0, 5));
	CHECK(box(awbFaceMask({ { 0.99f, 0.99f, 0.5f, 0 } }, 64, 48, kThreshold), 64, 47, 63, 32, 47));
	/* An empty range covers two cells; those beyond the grid are dropped */
	CHECK(box(awbFaceMask({ { 0.5f, 0.5f, 0.001f, 0 } }, 64, 48, kThreshold), 64, 31, 32, 23, 24));
	CHECK(box(awbFaceMask({ { 0.0f, 0.5f, 0.001f, 0 } }, 64, 48, kThreshold), 64, 0, 0, 23, 24));
	CHECK(box(awbFaceMask({ { 1.0f, 1.0f, 0.001f, 0 } }, 64, 48, kThreshold), 64, 63, 63, 47, 47));

	/* Confidence: above the threshold in 1/255 steps; none given counts as full */
	const AwbFace at{ 0.5f, 0.5f, 0.1f, kThreshold };
	const AwbFace above{ 0.5f, 0.5f, 0.1f, kThreshold + 0.002f };
	CHECK(count(awbFaceMask({ at }, 64, 48, kThreshold)) == 0);
	CHECK(count(awbFaceMask({ above }, 64, 48, kThreshold)) == 36);
	CHECK(count(awbFaceMask({ { 0.5f, 0.5f, 0.1f, -1.0f } }, 64, 48, kThreshold)) == 36);
	/* Overlapping faces keep the highest confidence */
	CHECK(count(awbFaceMask({ above, { 0.5f, 0.5f, 0.2f, 0.1f } }, 64, 48, kThreshold)) == 36);
	CHECK(box(awbFaceMask({ { 0.5f, 0.5f, 0.2f, 0.1f }, above }, 64, 48, kThreshold), 64,
		  29, 34, 21, 26));

	/* Fail closed */
	CHECK(count(awbFaceMask({ { NAN, 0.5f, 0.1f, 0 } }, 64, 48, kThreshold)) == 0);
	CHECK(count(awbFaceMask({ { 0.5f, 0.5f, INFINITY, 0 } }, 64, 48, kThreshold)) == 0);
	CHECK(awbFaceMask({ { 0.5f, 0.5f, 0.1f, 0 } }, 0, 48, kThreshold).empty());
}

void testFaces()
{
	const std::array<float, 4> crop{ 100, 50, 400, 300 };
	auto faces = awbFaces({ { 150, 100, 40, 60 } }, crop);
	CHECK(faces.size() == 1);
	CHECK(near(faces[0].x, 70 / 400.0) && near(faces[0].y, 80 / 300.0));
	CHECK(near(faces[0].size, 100 * 0.5 / 400) && faces[0].confidence == 0);

	/* A centre beyond the far edge is dropped, one before the origin kept */
	faces = awbFaces({ { 480, 60, 60, 20 }, { 60, 60, 20, 20 } }, crop);
	CHECK(faces.size() == 1 && near(faces[0].x, -30 / 400.0));

	/* The longer side scales the size, ten faces at most */
	faces = awbFaces(std::vector<std::array<float, 4>>(11, { 200, 100, 30, 50 }), { 0, 0, 300, 500 });
	CHECK(faces.size() == 10 && near(faces[0].size, 80 * 0.5 / 500));

	CHECK(awbFaces({ { 150, 100, 40, 60 } }, { 0, 0, 0, 300 }).empty());
}

/* A w x h grid of one chroma, a face block [fx0, fx1) x [fy0, fy1) of another */
std::vector<std::array<double, 3>> scene(unsigned int w, unsigned int h, unsigned int fx0,
					 unsigned int fx1, unsigned int fy0, unsigned int fy1,
					 double faceU, double faceV)
{
	std::vector<std::array<double, 3>> rgb(w * h);
	for (unsigned int y = 0; y < h; y++) {
		for (unsigned int x = 0; x < w; x++) {
			const double luma = 0.2 + 0.011 * ((x * 7 + y * 3) % 11);
			if (x >= fx0 && x < fx1 && y >= fy0 && y < fy1)
				rgb[y * w + x] = { luma * std::exp(-faceU), luma, luma * std::exp(-faceV) };
			else
				rgb[y * w + x] = { luma * 0.6, luma, luma * 0.8 };
		}
	}
	return rgb;
}

void testFeaturize()
{
	Ffcc f;
	f.firstBin_ = kFirstBin;
	f.binSize_ = kBinSize;
	f.pad_ = kPad;

	const unsigned int w = 16, h = 12;
	/* The face chroma 0.4 of a bin above bins 30 and 21: hard goes to the nearest */
	const double u = kFirstBin + 30.4 * kBinSize, v = kFirstBin + 21.4 * kBinSize;
	const auto rgb = scene(w, h, 4, 9, 3, 8, u, v);
	std::vector<uint8_t> mask(w * h, 1);
	std::vector<uint8_t> face(w * h, 0);
	for (unsigned int y = 3; y < 8; y++)
		for (unsigned int x = 4; x < 9; x++)
			face[y * w + x] = 1;

	FfccHistogram plain, faced;
	f.featurize(rgb, mask, w, h, &plain);
	f.featurize(rgb, mask, w, h, &faced, &face);
	CHECK(plain[0] == faced[0] && plain[1] == faced[1]);
	for (unsigned int c = 2; c < 4; c++)
		for (const auto &row : plain[c])
			for (double x : row)
				CHECK(x == 0);

	/* The pixel face channel: all of it in one bin */
	CHECK(near(faced[2][30][21], 1.0));
	/* So are the face edges, once the cells beyond the face weigh nothing */
	CHECK(near(faced[3][30][21], 1.0));

	/* The face mask alone selects the face cells, the frame mask does not */
	auto odd = rgb;
	odd[5 * w + 6] = { 0.37, 0.37, 0.37 };
	std::vector<uint8_t> holes = mask;
	holes[5 * w + 6] = 0;
	FfccHistogram holed;
	f.featurize(odd, holes, w, h, &holed, &face);
	CHECK(near(holed[2][30][21], 24 / 25.0));
}

std::vector<double> randomKernel(std::mt19937 &rng)
{
	std::uniform_real_distribution<double> d(-0.4, 0.4);
	std::vector<double> k(8 * 33 * kFfccBins);
	for (double &x : k)
		x = d(rng);
	return k;
}

void testEvaluate()
{
	Ffcc f;
	f.firstBin_ = kFirstBin;
	f.binSize_ = kBinSize;
	f.pad_ = kPad;

	std::mt19937 rng(7);
	std::vector<double> kernel = randomKernel(rng);
	/* The face slices 4..7 equal to the frame slices 0..3 */
	const size_t slice = 33 * kFfccBins;
	std::copy(kernel.begin(), kernel.begin() + 4 * slice, kernel.begin() + 4 * slice);
	FfccMap bias;
	std::uniform_real_distribution<double> d(-1, 1);
	for (auto &row : bias)
		for (double &x : row)
			x = d(rng);

	const auto rgb = scene(16, 12, 3, 11, 2, 9, kFirstBin + 40.2 * kBinSize,
			       kFirstBin + 18.7 * kBinSize);
	std::vector<uint8_t> mask(16 * 12, 1);
	FfccHistogram frame{}, faces{};
	f.featurize(rgb, mask, 16, 12, &frame);
	faces[2] = frame[0];
	faces[3] = frame[1];
	const FfccFit a = f.evaluate(frame, kernel, bias);
	const FfccFit b = f.evaluate(faces, kernel, bias);
	CHECK(near(a.mu[0], b.mu[0], 1e-9) && near(a.mu[1], b.mu[1], 1e-9));
	CHECK(near(a.cov[0], b.cov[0], 1e-9) && near(a.cov[2], b.cov[2], 1e-9));

	/* Without face slices the face channels do nothing */
	std::fill(kernel.begin() + 4 * slice, kernel.end(), 0.0);
	frame[2] = frame[0];
	const FfccFit c = f.evaluate(frame, kernel, bias);
	CHECK(near(a.mu[0], c.mu[0], 1e-9) && near(a.mu[1], c.mu[1], 1e-9));
}

/* A table file of invented FFCC sections, with the face threshold if \a face */
bool writeTables(const std::string &path, bool face, std::optional<float> alpha = {},
		 const std::vector<float> &lut = {})
{
	std::vector<uint8_t> data{ 'G', '3', 'A', 'T', 1, 0, 0, 0, 0, 0, 0, 0 };
	uint32_t n = 0;
	auto section = [&](const std::string &name, const std::vector<float> &v) {
		char id[24] = {};
		strncpy(id, name.c_str(), sizeof(id) - 1);
		data.insert(data.end(), id, id + 24);
		const uint32_t head[2] = { TableFile::Float32, static_cast<uint32_t>(v.size()) };
		data.insert(data.end(), reinterpret_cast<const uint8_t *>(head),
			    reinterpret_cast<const uint8_t *>(head) + 8);
		data.insert(data.end(), reinterpret_cast<const uint8_t *>(v.data()),
			    reinterpret_cast<const uint8_t *>(v.data() + v.size()));
		n++;
	};
	std::mt19937 rng(11);
	std::uniform_real_distribution<float> d(-0.27f, 0.27f);
	auto random = [&](size_t count) {
		std::vector<float> v(count);
		for (float &x : v)
			x = d(rng);
		return v;
	};
	section("awb.kbase", random(8 * 33 * 64));
	section("awb.kext", random(4 * 8 * 33 * 64));
	section("awb.bbase", random(64 * 64));
	section("awb.bext", random(4 * 64 * 64));
	section("awb.hist", { static_cast<float>(kFirstBin), static_cast<float>(kBinSize),
			      static_cast<float>(kPad) });
	section("awb.knots", { -3.3f, -0.7f, 1.9f, 4.6f });
	section("awb.kalman", { 0.013f });
	if (alpha) {
		section("awb.ellipse", { 1, 0, 0, 1, 0, 0 });
		section("awb.ellipse_alpha", { *alpha });
	}
	if (face)
		section("awb.face", { kThreshold });
	if (!lut.empty()) {
		std::vector<float> calibration{ 7, 0.3f, 0.01f, -4, 0.125f };
		calibration.resize(33);
		section("awb.calibration", calibration);
		section("awb.calibration.lut", lut);
	}
	memcpy(&data[8], &n, 4);

	std::ofstream out(path, std::ios::binary);
	out.write(reinterpret_cast<const char *>(data.data()), data.size());
	return static_cast<bool>(out);
}

void testIncompleteColour()
{
	ColorCalibration calibration;
	const std::array<double, 3> black{};
	std::array<double, 3> valid{ 0.3, 0.4, 0.5 };
	auto original = valid;
	calibration.transformRgbToGolden(&valid);
	CHECK(valid == original);
	for (unsigned int c = 0; c < 3; c++) {
		for (double invalid : { 0.0, 1.0, 1.1 }) {
			auto partial = original;
			partial[c] = invalid;
			calibration.transformRgbToGolden(&partial);
			CHECK(partial == black);
		}
		auto bright = original;
		bright[c] = 0.999;
		calibration.transformRgbToGolden(&bright);
		CHECK(bright[c] == 0.999);
	}
}

void testEstimate()
{
	char path[] = "/tmp/camss-face-awb-XXXXXX";
	const int fd = mkstemp(path);
	CHECK(fd >= 0);
	close(fd);

	const unsigned int w = 16, h = 12;
	const auto rgb = scene(w, h, 5, 11, 3, 9, kFirstBin + 33.3 * kBinSize,
			       kFirstBin + 25.6 * kBinSize);
	const std::vector<uint8_t> mask(w * h, 1);
	const AwbFace face{ 8 / 16.0f, 6 / 12.0f, 6 / 16.0f, 0 };
	const AwbFace weak{ 8 / 16.0f, 6 / 12.0f, 6 / 16.0f, kThreshold - 0.012f };

	auto estimate = [&](bool table, const std::vector<AwbFace> &faces) {
		CHECK(writeTables(path, table));
		TableFile tables;
		CHECK(tables.load(path));
		Ffcc f;
		CHECK(f.init(tables));
		return f.estimate(rgb, mask, w, h, 0.4, faces);
	};

	const auto none = estimate(true, {});
	const auto withFace = estimate(true, { face });
	CHECK(!near(none[0], withFace[0], 1e-4) || !near(none[1], withFace[1], 1e-4));
	CHECK(estimate(true, { weak }) == none);
	/* HybridAwbHelper::Run leaves Kalman filtering disabled. */
	CHECK(writeTables(path, true));
	TableFile sequential;
	Ffcc stream;
	CHECK(sequential.load(path) && stream.init(sequential));
	CHECK(stream.estimate(rgb, mask, w, h, 0.4) == none);
	CHECK(stream.estimate(rgb, mask, w, h, 0.4, { face }) == withFace);
	CHECK(stream.estimate(rgb, mask, w, h, 0.4) == none);
	/* No face channels without the threshold */
	CHECK(estimate(false, { face }) == estimate(false, {}));
	/* Identity ellipse, invented alpha. Check the float rounding branch
	 * as well as a point well beyond the unit circle.
	 */
	TableFile tables;
	Ffcc f;
	CHECK(writeTables(path, false, 2.0f));
	CHECK(tables.load(path) && f.init(tables));
	CHECK(f.constrain({ 0.5, 0 })[0] == 0.5);
	CHECK(near(f.constrain({ 2, 0 })[0], 2 / std::sqrt(3 - 2 * std::exp(-1.5)), 1e-6));
	CHECK(writeTables(path, false, 1e9f));
	CHECK(tables.load(path) && f.init(tables));
	CHECK(f.constrain({ 2, 0 })[0] == 1);
	CHECK(writeTables(path, false, -1.0f));
	CHECK(tables.load(path) && !f.init(tables));
	CHECK(writeTables(path, false));
	CHECK(tables.load(path) && f.init(tables));
	CHECK(f.constrain({ 2, 0 })[0] == 2);
	/*
	 * Run the same invented two-plane ramp and cells as in the
	 * ForwardTransformRgbHalide replay. Pin the float bits: a tolerant
	 * pixel comparison misses large errors in the FFCC edge histogram.
	 */
	std::vector<float> lut;
	for (int c = 0; c < 2; c++)
		for (int y = 0; y < 64; y++)
			for (int x = 0; x < 64; x++)
				lut.push_back((7 * x + 13 * y + 19 * c - 640) / 1024.0f);
	ColorCalibration calibration;
	CHECK(writeTables(path, false, {}, lut));
	CHECK(tables.load(path) && calibration.init(tables) && calibration.hasLut());
	struct Sample {
		float red, green, blue;
		uint32_t expectedRed, expectedBlue;
	};
	const Sample samples[] = {
		{ 0.23f, 0.41f, 0.49f, 0x3ecf1a54, 0x3ecb4baa },
		{ 0.001f, 0.25f, 0.085f, 0x3e399e86, 0x3e3634f4 },
		{ 0.272775f, 0.758f, 0.154f, 0x3f1c13c1, 0x3f193539 },
		{ 0.00013f, 0.126f, 0.397f, 0x3dea9415, 0x3de6441f },
		{ 0.5667f, 0.4411f, 0.6478f, 0x3eee1283, 0x3ee9b21c },
		{ 0.2f, 0.25f, 0.1001f, 0x3e667214, 0x3e623592 },
		{ 0.1f, 0.2f, 0.3f, 0x3e4d78b7, 0x3e49b1af },
		{ 0.57f, 0.84f, 0.96f, 0x3f5566fe, 0x3f517aae },
	};
	for (const Sample &input : samples) {
		std::array<double, 3> cell{ input.red, input.green, input.blue };
		calibration.transformRgbToGolden(&cell);
		CHECK(cell[0] == std::bit_cast<float>(input.expectedRed));
		CHECK(cell[1] == input.green);
		CHECK(cell[2] == std::bit_cast<float>(input.expectedBlue));
	}
	lut[123] = NAN;
	CHECK(writeTables(path, false, {}, lut));
	CHECK(tables.load(path) && !calibration.init(tables) && !calibration.hasLut());
	unlink(path);
}

} /* namespace */

int main()
{
	testMask();
	testFaces();
	testFeaturize();
	testEvaluate();
	testIncompleteColour();
	testEstimate();
	std::cout << "camss-face-awb: PASS (" << checks << " checks)\n";
	return 0;
}
