/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Synthetic Bayer statistics and invented tuning. With two file arguments
 * also exercise the private rear and front G3ATs, without logging any data.
 */
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

#include "google_ae.h"

using namespace libcamera::ipa::camss::google;

/* The metering of a photo on invented examples: one per picture, rated 60 and 140 */
static int photoMeter(const AeStats &stats)
{
	auto put = [](std::vector<uint8_t> &out, auto v) {
		const uint8_t *p = reinterpret_cast<const uint8_t *>(&v);
		out.insert(out.end(), p, p + sizeof(v));
	};
	std::vector<uint8_t> photo{ 'S', 'N', 'A', '1' };
	put(photo, 1u);
	put(photo, 1u);
	/* Sensitivity, limits, saturations, windows, share kept, mismatch, bias, knee, twice the centre weights */
	for (float v : { 14.6f, 0.01f, 1e5f, 9.f, 1.f, 1.f, 100.f, 100.f, .5f, .5f, 1.f, 1.f, 10.f, 10.f, 10.f,
			 0.f, 1.f, 1.f, 1.f, 0.f, 1.f, 1.f, 1.f })
		put(photo, v);
	photo.resize(photo.size() + 11 * 8);
	for (unsigned int i = 0; i < 56; ++i)
		put(photo, uint16_t(1));
	for (unsigned int i = 0; i < 2 * 4096; ++i)
		put(photo, int16_t(i % 4096));
	photo.resize(photo.size() + 256);
	for (float target : { 60.f, 140.f }) {
		put(photo, target);
		photo.resize(photo.size() + 72);
	}

	const std::string path = "camss-photo-meter.bin";
	auto load = [&](size_t size) {
		std::vector<uint8_t> file{ 'G', '3', 'A', 'T', 1, 0, 0, 0, 1, 0, 0, 0 };
		std::string name = "ae.gcam.photo";
		name.resize(24);
		file.insert(file.end(), name.begin(), name.end());
		put(file, 4u);
		put(file, uint32_t(size));
		file.insert(file.end(), photo.begin(), photo.begin() + size);
		std::ofstream(path, std::ios::binary).write(reinterpret_cast<const char *>(file.data()), file.size());
		TableFile tables;
		PhotoMeter meter;
		if (tables.load(path))
			meter.init(tables);
		std::remove(path.c_str());
		return meter;
	};
	if (load(photo.size() - 4).available() || load(8).available())
		return 10;
	const PhotoMeter meter = load(photo.size());
	PhotoMeter::Result once, twice;
	auto measure = [&](double frame, PhotoMeter::Result *out, const std::vector<GcamMotion::Face> &faces = {}) {
		render::ExposureGrid grid;
		return render::splitExposure(grid, stats.regions, 48 * stats.cols * stats.rows, stats.cols,
					     stats.rows, stats.black, stats.white, frame, stats.colour.wb) &&
		       meter.measure(grid, 0, stats.colour.wb, stats.colour.ccm, faces, out);
	};
	if (!measure(10, &once) || !measure(20, &twice))
		return 11;
	/* Wanted brightness reached in order; the same raw frame at twice the exposure needs twice as much */
	if (once.target[0] != 60 || once.target[1] != 140 || !(once.tet[0] < once.tet[1]) ||
	    std::abs(twice.tet[0] / once.tet[0] - 2) > 0.02 || std::abs(twice.tet[1] / once.tet[1] - 2) > 0.02)
		return 12;
	/* Below 174.5 lux the wanted brightness falls with the light */
	if (!measure(1e5, &once) || !measure(2e5, &twice) || !(twice.tet[1] < 1.9 * once.tet[1]))
		return 15;
	if (!measure(10, &once))
		return 11;
	/* The left half is dark: a face there gets more light, one in the bright half less */
	PhotoMeter::Result left, right, both;
	if (!measure(10, &left, { { .25f, .5f, .2f } }) || !measure(10, &right, { { .75f, .5f, .2f } }) ||
	    !measure(10, &both, { { .25f, .5f, .2f }, { .75f, .5f, .2f }, { .5f, .5f, 0 } }))
		return 13;
	if (!(left.tet[1] > 1.5 * once.tet[1]) || !(right.tet[0] < once.tet[0]) || !(both.tet[1] < left.tet[1]) ||
	    !(both.tet[1] > right.tet[1]))
		return 14;
	return 0;
}

int main(int argc, char **argv)
{
	constexpr unsigned int cols = 64, rows = 48;
	std::vector<uint8_t> cells(48 * cols * rows, 0);
	std::vector<uint32_t> histogram(1024, 0);
	for (unsigned int i = 0; i < cols * rows; ++i) {
		const uint16_t n = 100;
		const unsigned int level = (i % cols < cols / 2) ? 96 : 900;
		for (unsigned int c = 0; c < 4; ++c) {
			const uint32_t sum = n * (1024 + 15 * (level + c));
			memcpy(&cells[i * 48 + 4 * c], &sum, 4);
			memcpy(&cells[i * 48 + 16 + 2 * c], &n, 2);
		}
		histogram[(1024 + 15 * level) / 16] += 400;
	}
	AeStats stats{ cells.data(), cols, rows, 1024, 16383, histogram, 0.01, 1, 16 };
	stats.colour = { { 1, 1, 1 }, { 1, 0, 0, 0, 1, 0, 0, 0, 1 } };
	const auto &wb = stats.colour.wb;
	render::ExposureGrid grid;
	auto split = [&](size_t bytes, unsigned int width) {
		return render::splitExposure(grid, cells.data(), bytes, width, rows, stats.black,
					     stats.white, 10, wb);
	};
	if (split(cells.size() - 1, cols) || split(cells.size(), cols - 1) ||
	    !split(cells.size(), cols) || grid.mask.size() != cols * rows / 4 ||
	    !std::all_of(grid.mask.begin(), grid.mask.end(), [](uint8_t v) { return v == 128; }))
		return 1;

	render::ExposureTables tables{};
	for (int i = 0; i < 4096; ++i)
		tables.punch[i] = tables.saturation[i] = i;
	for (int i = 0; i < 256; ++i)
		tables.response[i] = 255 - i;
	std::vector<float> roi(grid.mask.size());
	for (size_t i = 0; i < roi.size(); ++i)
		roi[i] = i % (cols / 2) < cols / 4;
	render::ExposureFractions result;
	auto measure = [&](float tet) {
		return render::measureExposure(result, grid, tet, wb, stats.colour.ccm, 1, 1, tables, roi.data());
	};
	if (measure(0) || measure(std::numeric_limits<float>::infinity()) ||
	    !measure(10) || !(0 < result.pure && result.pure < result.weighted && result.weighted <= 1))
		return 2;
	const float dark = result.pure;
	if (!measure(20) || result.pure >= dark)
		return 3;
	if (int ret = photoMeter(stats))
		return ret;

	for (int i = 1; i < argc; ++i) {
		TableFile file;
		GoogleAe ae;
		if (!file.load(argv[i]) || !ae.init(file, i == 1 ? 2016 : 3264, i == 1 ? 1512 : 2448))
			return 4;
		ae.setLimits({ 1e-5, 0.0333, 1, 8, 0.0333, 2 });
		AeStats missing = stats;
		missing.colour = {};
		if (ae.process(missing).gcam.pureFraction != -1)
			return 5;
		auto g = ae.process(stats).gcam;
		if (!g.renderedWeight || !(g.pureFraction >= 0 && g.pureFraction <= 1) ||
		    !(g.weightedFraction >= 0 && g.weightedFraction <= 1 && g.clampedLong > 0))
			return 6;
		ae.setFaces({ { 0.1f, 0.2f, 0.25f, 0.3f, true } });
		g = ae.process(stats).gcam;
		if (g.renderedWeight || !(g.pureFraction >= 0 && g.pureFraction <= 1))
			return 7;
	}
	return 0;
}
