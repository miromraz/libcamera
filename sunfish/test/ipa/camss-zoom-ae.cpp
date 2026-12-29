/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * The exposure under zoom: the area the statistics see, the grid cut to it, and
 * the AE on a dark subject in bright surroundings, against statistics measured
 * over that area as the stock hardware does.
 */

#include <algorithm>
#include <cmath>
#include <cstring>
#include <deque>
#include <iostream>
#include <string>
#include <unistd.h>
#include <vector>

#include "camss-google-ae-synthetic.h"

using namespace libcamera::ipa::camss::google;

namespace {

constexpr int kCols = 64, kRows = 48;
constexpr double kBlack = 1024, kWhite = 16383;

unsigned int failures = 0;

#define CHECK(condition, what) \
	do { \
		if (!(condition)) { \
			std::cerr << __LINE__ << ": " << #condition << ", " << what << std::endl; \
			failures++; \
		} \
	} while (0)

bool operator==(const StatsWindow &a, const StatsWindow &b)
{
	return a.left == b.left && a.top == b.top && a.cellWidth == b.cellWidth &&
	       a.cellHeight == b.cellHeight;
}

struct Measured {
	std::vector<uint8_t> cells;
	std::vector<uint32_t> histogram;
};

/*
 * A dark subject with a pattern, two fifths of the picture wide, in front of a
 * bright background, with \a light on it: the cells of \a grid and the
 * histogram of \a area, as the hardware counts them
 */
Measured measure(int width, int height, const StatsWindow &grid, const std::array<int, 4> &area,
		 double light)
{
	std::vector<uint32_t> sum(kCols * kRows * 2), count(sum.size());
	Measured m{ std::vector<uint8_t>(kCols * kRows * 48), std::vector<uint32_t>(1024) };
	for (int y = 0; y < height; y += 2) {
		for (int x = 0; x < width; x += 2) {
			const double u = std::abs(x * 2.0 / width - 1), v = std::abs(y * 2.0 / height - 1);
			const double level = u < 0.4 && v < 0.4 ? 12 + 10 * u + ((x / 40 + y / 40) % 2) * 9
								: 500 + 200 * v;
			const double code = std::min(kBlack + 16 * level * light, kWhite);
			if (x >= area[0] && x < area[0] + area[2] && y >= area[1] && y < area[1] + area[3])
				m.histogram[static_cast<int>(code / 16)]++;
			const int c = x < grid.left ? kCols : (x - grid.left) / grid.cellWidth;
			const int r = y < grid.top ? kRows : (y - grid.top) / grid.cellHeight;
			if (c >= kCols || r >= kRows)
				continue;
			const size_t k = 2 * (r * kCols + c) + (code > 0x3bc0);
			sum[k] += std::lround(code);
			count[k]++;
		}
	}
	for (size_t k = 0; k < sum.size(); k++) {
		const uint16_t n = count[k];
		for (unsigned int c = 0; c < 4; c++) {
			memcpy(&m.cells[24 * k + 4 * c], &sum[k], 4);
			memcpy(&m.cells[24 * k + 16 + 2 * c], &n, 2);
		}
	}
	return m;
}

enum Mode { Stock, Cut, Whole };

/* The exposures in ms x gain of each frame while the zoom goes through \a zooms, in the binned picture */
std::vector<double> run(const TableFile &tables, int width, int height, Mode mode,
			const std::vector<double> &zooms)
{
	GoogleAe ae;
	std::vector<double> out;
	if (!ae.init(tables, 2 * width, 2 * height))
		return out;
	ae.setLimits({ 1e-5, 0.0333, 1, 16, 0.0333, 16 });
	ae.setFlicker(1);
	const StatsWindow whole = stockWindow({ 0, 0, width, height }, kCols, kRows);
	std::deque<double> pipe(3, 10);
	for (double zoom : zooms) {
		const double tes = pipe.front();
		pipe.pop_front();
		const std::array<int, 4> area = zoomArea(width, height, mode == Whole ? 1 : zoom);
		const StatsWindow window = stockWindow(area, kCols, kRows);
		Measured m = measure(width, height, mode == Stock ? window : whole, area, tes / 10);
		if (mode == Cut) {
			uint64_t quads = 0;
			for (uint32_t bin : m.histogram)
				quads += bin;
			m.cells = cutGrid(m.cells.data(), kCols, kRows, whole,
					  stockWindow(countedArea(width, height, quads), kCols, kRows));
		}
		const double gain = std::max(1.0, tes / 33);
		AeStats stats{ m.cells.data(), kCols, kRows, kBlack, kWhite, m.histogram,
			       tes / gain / 1000, gain, 16 };
		stats.timestamp = out.size() * 33.3;
		const AeResult result = ae.process(stats);
		pipe.push_back(result.exposureTime * 1000 * result.gain);
		out.push_back(pipe.back());
	}
	return out;
}

void areas()
{
	/* The registers of the unmodified stock camera at 4032x3024: 0xab8 0x00180020, 0xac0 0x003d003d */
	CHECK((stockWindow({ 0, 0, 4032, 3024 }, 64, 48) == StatsWindow{ 32, 24, 62, 62 }), "stock grid");
	CHECK((zoomArea(4032, 3024, 2) == std::array{ 1008, 756, 2016, 1512 }), "2x");
	CHECK((stockWindow({ 1008, 756, 2016, 1512 }, 64, 48) == StatsWindow{ 1056, 792, 30, 30 }), "2x grid");

	const int sizes[][2] = { { 4032, 3024 }, { 2016, 1512 }, { 4032, 2272 }, { 4032, 2268 }, { 3264, 2448 },
				 { 3264, 1836 }, { 1920, 1080 }, { 1632, 1224 }, { 1280, 720 } };
	for (const auto &[w, h] : sizes) {
		const std::string name = std::to_string(w) + "x" + std::to_string(h);
		CHECK((zoomArea(w, h, 1) == std::array{ 0, 0, w, h }), name);
		CHECK(zoomArea(w, h, 0.5) == zoomArea(w, h, 1), name);
		for (double zoom = 1; zoom < 20; zoom += 0.01) {
			const std::array<int, 4> a = zoomArea(w, h, zoom);
			const StatsWindow s = stockWindow(a, kCols, kRows);
			const bool even = !((a[0] | a[1] | a[2] | a[3]) & 1);
			CHECK(even && a[0] >= 0 && a[1] >= 0 && a[0] + a[2] <= w && a[1] + a[3] <= h, name);
			CHECK(std::abs(a[0] * 2 + a[2] - w) <= 2 && std::abs(a[1] * 2 + a[3] - h) <= 2, name);
			CHECK(zoom > std::min(10.5, h / 96.0) || std::abs(a[2] - w / zoom) <= 2, name);
			CHECK(countedArea(w, h, uint64_t(a[2] / 2) * (a[3] / 2)) == a, name + " at " + std::to_string(zoom));
			CHECK(a[2] >= 128 && a[3] >= 96, name + ": the driver refuses less");
			CHECK(s.cellWidth >= 2 && s.cellHeight >= 2 && s.left >= a[0] && s.top >= a[1] &&
			      s.left + 64 * s.cellWidth <= a[0] + a[2] && s.top + 48 * s.cellHeight <= a[1] + a[3], name);
		}
	}
}

void cells()
{
	const StatsWindow whole = stockWindow({ 0, 0, 4032, 3024 }, kCols, kRows);
	const Measured m = measure(4032, 3024, whole, { 0, 0, 4032, 3024 }, 1.4);
	CHECK(cutGrid(m.cells.data(), kCols, kRows, whole, whole) == m.cells, "the same window");

	/* Half as large, on the edges of the old cells: each of those four times, clipped pixels too */
	const std::vector<uint8_t> cut = cutGrid(m.cells.data(), kCols, kRows, whole,
						 { whole.left + 16 * 62, whole.top + 12 * 62, 31, 31 });
	bool same = true;
	for (int y = 0; y < kRows; y++)
		for (int x = 0; x < kCols; x++)
			same &= !memcmp(&cut[48 * (y * kCols + x)],
					&m.cells[48 * ((12 + y / 2) * kCols + 16 + x / 2)], 48);
	CHECK(same, "half the window");
}

void exposure(const TableFile &tables, int width, int height)
{
	const std::string name = std::to_string(width) + "x" + std::to_string(height);
	auto ev = [](double a, double b) { return std::log2(a / b); };
	for (double zoom : { 1.0, 2.0, 5.0 }) {
		const std::vector<double> zooms(50, zoom);
		const auto stock = run(tables, width, height, Stock, zooms);
		const auto cut = run(tables, width, height, Cut, zooms);
		const auto whole = run(tables, width, height, Whole, zooms);
		if (stock.size() != zooms.size() || cut.size() != zooms.size() || whole.size() != zooms.size()) {
			CHECK(false, name + ": no AE");
			return;
		}
		std::cout << name << " at " << zoom << "x: stock " << stock.back() << " ms, cut "
			  << ev(cut.back(), stock.back()) << " EV, whole picture "
			  << ev(whole.back(), stock.back()) << " EV" << std::endl;
		if (zoom == 1) {
			CHECK(cut == stock && whole == stock, name + ": changed without zoom");
			continue;
		}
		CHECK(std::abs(ev(cut.back(), stock.back())) < 0.1, name);
		/* What this is about: the bright surroundings, out of sight, made the subject dark. */
		CHECK(ev(whole.back(), stock.back()) < -1, name);
	}

	/* A slow zoom in and out: with stock's in every frame, and never a jump */
	std::vector<double> zooms(40, 1);
	for (int i = 0; i <= 90; i++)
		zooms.push_back(std::pow(5, i / 90.0));
	for (int i = 90; i >= 0; i--)
		zooms.push_back(std::pow(5, i / 90.0));
	zooms.insert(zooms.end(), 40, 1);
	const auto stock = run(tables, width, height, Stock, zooms);
	const auto cut = run(tables, width, height, Cut, zooms);
	double off = 0, step = 0, stockStep = 0;
	for (size_t i = 41; i < zooms.size(); i++) {
		off = std::max(off, std::abs(ev(cut[i], stock[i])));
		step = std::max(step, std::abs(ev(cut[i], cut[i - 1])));
		stockStep = std::max(stockStep, std::abs(ev(stock[i], stock[i - 1])));
	}
	std::cout << name << " zooming: at most " << off << " EV from stock, " << step
		  << " EV a frame, stock " << stockStep << std::endl;
	/* The exposure rises 32 times here; the edge of the subject crosses a cell a little early or late. */
	CHECK(off < 0.4 && step < stockStep + 0.02, name + ": zooming");
	CHECK(std::abs(ev(cut.back(), stock.back())) < 0.01, name + ": back at 1x");
}

} /* namespace */

int main()
{
	areas();
	cells();
	const std::string path = "/tmp/camss-zoom-ae-" + std::to_string(getpid()) + ".bin";
	TableFile tables;
	const bool loaded = synthetic::writeTables(path, { "4032x3024", "3264x2448" }) && tables.load(path);
	unlink(path.c_str());
	CHECK(loaded, "tables");
	if (loaded) {
		exposure(tables, 2016, 1512);
		exposure(tables, 1632, 1224);
	}
	return failures ? 1 : 0;
}
