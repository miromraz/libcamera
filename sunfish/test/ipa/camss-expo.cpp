/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * The Google AE and AWB in a closed loop: brightness steps, near black, a
 * bright small screen that enters a dark scene, a slow pan, mixed light and
 * clipped highlights. The exposure settles, rests and does not hunt; as in the
 * stock algorithm, it can pass its end once after a large step. In a video mode
 * a coloured screen does not move the white balance.
 * All tables and light levels are invented.
 */

#include <algorithm>
#include <cmath>
#include <deque>
#include <fstream>
#include <functional>
#include <iostream>
#include <memory>
#include <optional>
#include <string.h>
#include <string>
#include <unistd.h>
#include <vector>

#include "camss-google-ae-synthetic.h"
#include "camss-google-awb-synthetic.h"
#include "google_ae.h"
#include "google_awb.h"

using namespace libcamera::ipa::camss::google;

namespace {

unsigned int failures = 0;

void check(bool ok, const std::string &what)
{
	if (!ok) {
		std::cerr << "FAIL " << what << std::endl;
		failures++;
	}
}

constexpr unsigned int kCols = 32, kRows = 24;
/* The statistics of frame n reach the sensor with frame n + 4: read-out, then its delay of 2. */
constexpr unsigned int kDelay = 4;
constexpr double kMaxGain = 8, kMaxDigital = 16;

using Rgb = std::array<double, 3>;
/* Raw level (1 is full scale) per ms x gain at (x, y) of a frame */
using Light = std::function<Rgb(unsigned int frame, double x, double y)>;

struct Grid {
	std::vector<uint8_t> cells = std::vector<uint8_t>(kCols * kRows * 48, 0);
	std::vector<uint32_t> histogram = std::vector<uint32_t>(1024, 0);

	/* What the sensor delivers at \a tes, clipped at full scale */
	Grid(const Light &light, unsigned int frame, double tes)
	{
		for (unsigned int y = 0; y < kRows; y++) {
			for (unsigned int x = 0; x < kCols; x++) {
				const Rgb l = light(frame, (x + 0.5) / kCols, (y + 0.5) / kRows);
				uint8_t *cell = &cells[(y * kCols + x) * 48];
				double mean = 0;
				for (unsigned int c = 0; c < 4; c++) { /* R, B, Gr, Gb */
					const double level = std::min(l[c == 0 ? 0 : c == 1 ? 2 : 1] * tes, 1.0);
					const uint32_t sum = std::lround(100 * 16383 * level);
					const uint16_t n = 100;
					memcpy(cell + 4 * c, &sum, 4);
					memcpy(cell + 16 + 2 * c, &n, 2);
					mean += level / 4;
				}
				histogram[std::lround(1023 * mean)]++;
			}
		}
	}
};

/* A texture around 1, so that a bright scene clips by degrees */
double texture(double x, double y)
{
	return 0.6 + 0.8 * std::fmod(std::floor(x * 16) * 7 + std::floor(y * 12) * 5, 11) / 11;
}

/*
 * The exposure (ms x gain, the ISP's included) of each frame, and in \a lumas
 * what the AE takes for its luma. \a inputs are those of a frame.
 */
std::vector<double> runAe(const TableFile &tables, const Light &light, unsigned int frames,
			  const std::function<AeAuxInputs(unsigned int)> &inputs = {},
			  std::vector<double> *lumas = nullptr)
{
	GoogleAe ae;
	std::vector<double> total;
	if (!ae.init(tables, 3264, 2448))
		return total;
	ae.setLimits({ 1e-5, 0.0333, 1, kMaxGain, 0.0333, kMaxDigital });
	ae.setFlicker(1);
	std::deque<std::array<double, 2>> queue(kDelay, { 0.01, 1 });
	for (unsigned int i = 0; i < frames; i++) {
		const auto [time, gain] = queue.front();
		queue.pop_front();
		total.push_back(1000 * time * gain);
		const double sensor = std::min(gain, kMaxGain);
		const Grid grid(light, i, 1000 * time * sensor);
		if (inputs)
			ae.setAuxInputs(inputs(i));
		const AeResult r = ae.process({ grid.cells.data(), kCols, kRows, 0, 16383,
						grid.histogram, time, sensor, 16 });
		if (lumas)
			lumas->push_back(r.luma);
		queue.push_back(r.exposureTime > 0 ? std::array<double, 2>{ r.exposureTime, r.gain }
						   : std::array<double, 2>{ time, gain });
	}
	return total;
}

/*
 * A driver that splits the saturated pixels off tells a cell that is clipped
 * for the most part from one that is not. The light metered is the same.
 */
void testSaturated(const TableFile &tables)
{
	Grid whole([](unsigned int, double, double) { return Rgb{ 0.2, 0.2, 0.2 }; }, 0, 1);
	Grid split = whole;
	/* 16 cells have 60 pixels of 100 at full scale, 16 more have 40, and 16 have all. */
	for (unsigned int i = 0; i < 48; i++) {
		const uint16_t high = i < 16 ? 60 : i < 32 ? 40 : 100, low = 100 - high;
		for (unsigned int c = 0; c < 4; c++) {
			const uint32_t dark = low * 3000, bright = high * 16383, sum = dark + bright;
			memcpy(&whole.cells[48 * i + 4 * c], &sum, 4);
			memcpy(&split.cells[48 * i + 4 * c], &dark, 4);
			memcpy(&split.cells[48 * i + 16 + 2 * c], &low, 2);
			memcpy(&split.cells[48 * i + 24 + 4 * c], &bright, 4);
			memcpy(&split.cells[48 * i + 40 + 2 * c], &high, 2);
		}
	}
	AeResult r[2];
	for (unsigned int k = 0; k < 2; k++) {
		GoogleAe ae;
		check(ae.init(tables, 3264, 2448), "tables");
		ae.setLimits({ 1e-5, 0.0333, 1, kMaxGain, 0.0333, kMaxDigital });
		for (unsigned int i = 0; i < 20; i++)
			r[k] = ae.process({ (k ? split : whole).cells.data(), kCols, kRows, 0, 16383,
					    whole.histogram, 0.01, 1, 16 });
	}
	check(r[0].gcam.clippedFraction == 0, "nothing marked as clipped");
	check(r[1].gcam.clippedFraction == 32.0 / (kCols * kRows), "cells clipped for the most part");
	for (unsigned int k = 0; k < 3; k++)
		check(std::abs(r[0].tes[k] - r[1].tes[k]) < 1e-6 * r[0].tes[k], "same light, same exposure");
}

void testAe(const TableFile &tables)
{
	constexpr unsigned int kChange = 60, kFrames = 240;
	auto step = [](double before, double after) {
		return [=](unsigned int frame, double x, double y) {
			const double l = (frame < kChange ? before : after) * texture(x, y);
			return Rgb{ l, l, l };
		};
	};
	auto screen = [](double share) {
		return [=](unsigned int frame, double x, double y) {
			const double side = std::sqrt(share) / 2;
			const bool in = frame >= kChange && std::abs(x - 0.6) < side && std::abs(y - 0.4) < side;
			const double l = in ? 0.02 : 0.0005 * texture(x, y);
			return Rgb{ l, l, l };
		};
	};
	auto pan = [](unsigned int frame, double x, double y) {
		const double p = std::clamp((frame - 60.0) / 120, 0.0, 1.0);
		const double l = 0.001 * std::exp2(3 * std::clamp(x / 2 + p - 0.25, 0.0, 1.0)) * texture(x + p, y);
		return Rgb{ l, l, l };
	};

	const struct {
		const char *name;
		Light light;
		unsigned int settle; /* most frames to within 0.1 EV of the end */
	} scenes[] = {
		{ "step x2", step(0.002, 0.004), 40 },
		{ "step x8", step(0.002, 0.016), 40 },
		{ "step x32", step(0.002, 0.064), 40 },
		{ "step /2", step(0.004, 0.002), 40 },
		{ "step /8", step(0.016, 0.002), 40 },
		{ "step /32", step(0.064, 0.002), 40 },
		{ "to near black", step(0.002, 0.00001), 40 },
		{ "from near black", step(0.00001, 0.002), 40 },
		{ "2 % screen enters", screen(0.02), 40 },
		/* Slow: the highlight bands follow the exposure */
		{ "9 % screen enters", screen(0.09), 150 },
		{ "22 % screen enters", screen(0.22), 60 },
		{ "slow pan", pan, 130 },
	};
	for (const auto &s : scenes) {
		const std::vector<double> tes = runAe(tables, s.light, kFrames);
		if (tes.empty()) {
			check(false, "AE tables");
			return;
		}
		/* EV towards the end value: how far past it, and how often it turns */
		const double end = std::log2(tes.back()), start = std::log2(tes[kChange]);
		const double sign = end >= start ? 1 : -1;
		double extreme = 0, direction = 1, over = 0, idle = 0;
		unsigned int settle = 0, turns = 0;
		for (unsigned int i = kChange; i < kFrames; i++) {
			const double v = sign * (std::log2(tes[i]) - end);
			if (i == kChange || direction * (v - extreme) > 0) {
				extreme = v;
			} else if (std::abs(v - extreme) > 0.05) {
				direction = -direction;
				extreme = v;
				turns++;
			}
			over = std::max(over, v);
			if (std::abs(v) > 0.1)
				settle = i - kChange + 1;
			if (i >= kFrames - 30)
				idle = std::max(idle, std::abs(v));
		}
		std::cout << s.name << ": " << tes[kChange] << " -> " << tes.back() << ", over " << over
			  << " EV, " << turns << " turns, " << settle << " frames" << std::endl;
		check(turns <= 1, std::string(s.name) + " hunts");
		check(settle <= s.settle, std::string(s.name) + " is slow");
		check(idle == 0, std::string(s.name) + " does not rest");
	}
}

/*
 * A bright window makes the Gcam ask for a shorter exposure than the viewfinder
 * has. The shot follows it as long as the focus window keeps its lowest luma,
 * whatever exposure the frame has that the luma is from.
 */
void testShot(const TableFile &tables, float lowest)
{
	const Light light = [](unsigned int, double x, double y) {
		const double l = x > 0.6 && y < 0.5 ? 0.02 : 0.002;
		return Rgb{ l, l, l };
	};
	/* \a luma: of the focus window at the viewfinder exposure */
	auto shot = [&](std::optional<double> luma, double frame) {
		GoogleAe ae;
		check(ae.init(tables, 3264, 2448), "tables");
		ae.setLimits({ 1e-5, 0.0333, 1, kMaxGain, 0.0333, kMaxDigital });
		ae.setFlicker(1);
		AeResult r;
		double time = 0.01, gain = 1;
		for (unsigned int i = 0; i < 120; i++) {
			const Grid grid(light, i, 1000 * time * gain);
			if (luma && r.tes[0] > 0) {
				AeAuxInputs aux;
				aux.afTes = frame * r.tes[0];
				aux.afLuma = frame * *luma;
				ae.setAuxInputs(aux);
			}
			r = ae.process({ grid.cells.data(), kCols, kRows, 0, 16383, grid.histogram, time, gain, 16 });
			time = r.exposureTime;
			gain = r.gain;
		}
		return r;
	};
	const AeResult free = shot(std::nullopt, 1);
	std::cout << "shot: viewfinder " << free.tes[0] << " low " << free.tes[1] << " gcam short "
		  << free.gcam.shortTet << " long " << free.gcam.longTet << ": " << free.tes[2] << std::endl;
	check(free.gcam.shortTet < 0.6 * free.tes[0], "the scene asks for a shorter exposure");
	check(std::abs(free.tes[2] / free.gcam.shortTet - 1) < 0.03, "a camera without AF: the short target");
	for (double frame : { 1.0, 0.25 }) {
		const AeResult bright = shot(10 * lowest, frame), dark = shot(0.5 * lowest, frame),
			       some = shot(1.3 * lowest, frame);
		check(std::abs(bright.tes[2] / bright.gcam.shortTet - 1) < 0.03, "a bright focus window: the short target");
		check(std::abs(dark.tes[2] / dark.tes[1] - 1) < 1e-3, "a dark focus window: no shorter than the low loop");
		std::cout << "shot " << frame << ": " << bright.tes[2] << " " << some.tes[2] << " " << dark.tes[2]
			  << " cap " << some.gcam.underExposureCap << std::endl;
		check(std::abs(some.gcam.underExposureCap * some.tes[0] / some.tes[1] - 1.3) < 0.02 &&
		      some.tes[2] > 1.05 * some.gcam.shortTet && some.tes[2] < 0.99 * dark.tes[2],
		      "in between: down to the lowest luma");
	}
}

/*
 * A session that starts where the last one stopped is the stock core, which
 * goes on in memory: the same exposures as without the stop, in the same light
 * and in one 32 times brighter or darker. Damaged state is a cold start.
 */
void testResume(const TableFile &tables)
{
	constexpr unsigned int kStop = 100, kFrames = 160;
	for (double change : { 1.0, 32.0, 1 / 32.0 }) {
		const Light light = [=](unsigned int frame, double x, double y) {
			const double l = (frame < kStop ? 0.002 : 0.002 * change) * texture(x, y);
			return Rgb{ l, l, l };
		};
		std::array<std::vector<double>, 2> tes;
		for (bool stop : { false, true }) {
			auto ae = std::make_unique<GoogleAe>();
			auto init = [&]() {
				check(ae->init(tables, 3264, 2448), "tables");
				ae->setLimits({ 1e-5, 0.0333, 1, kMaxGain, 0.0333, kMaxDigital });
				ae->setFlicker(1);
			};
			init();
			std::deque<std::array<double, 2>> queue(kDelay, { 0.01, 1 });
			for (unsigned int i = 0; i < kFrames; i++) {
				if (stop && i == kStop) {
					State out;
					ae->state(out);
					/* Every frame before the first result has the last exposure asked for */
					queue.assign(kDelay, queue.back());
					ae = std::make_unique<GoogleAe>();
					init();
					State in(out.values());
					check(ae->resume(in) && in.done(), "the state of the AE");
				}
				const auto [time, gain] = queue.front();
				queue.pop_front();
				tes[stop].push_back(1000 * time * gain);
				const double sensor = std::min(gain, kMaxGain);
				const Grid grid(light, i, 1000 * time * sensor);
				const AeResult r = ae->process({ grid.cells.data(), kCols, kRows, 0, 16383,
								 grid.histogram, time, sensor, 16 });
				queue.push_back({ r.exposureTime, r.gain });
			}
		}
		double most = 0;
		for (unsigned int i = kStop; i < kFrames; i++)
			most = std::max(most, std::abs(std::log2(tes[1][i] / tes[0][i])));
		std::cout << "resumed in light x" << change << ": " << tes[1][kStop] << " -> "
			  << tes[1].back() << ", at most " << most << " EV from a core that ran on"
			  << std::endl;
		check(most < 0.01, "a resumed AE goes its own way");
		check(change != 1 || std::abs(std::log2(tes[1][kStop] / tes[1].back())) < 0.01,
		      "a resumed AE is not at its exposure");
	}

	GoogleAe ae, cold;
	check(ae.init(tables, 3264, 2448) && cold.init(tables, 3264, 2448), "tables");
	auto feed = [&](double level, unsigned int frames) {
		const Light light = [=](unsigned int, double x, double y) {
			const double l = level * texture(x, y);
			return Rgb{ l, l, l };
		};
		for (unsigned int i = 0; i < frames; i++) {
			const Grid grid(light, i, 10);
			ae.process({ grid.cells.data(), kCols, kRows, 0, 16383, grid.histogram, 0.01, 1, 16 });
		}
	};
	State reference;
	cold.state(reference);

	/* The camera is covered when the session ends. */
	feed(0, 40);
	State black;
	ae.state(black);
	State covered(black.values());
	check(black.ok() && ae.resume(covered), "state after a black picture");

	feed(0.02, 40);
	State out;
	ae.state(out);
	auto rejected = [&](const std::vector<double> &values) {
		State used(out.values()), bad(values), after;
		if (!ae.resume(used) || ae.resume(bad))
			return false;
		ae.state(after);
		return after.values() == reference.values();
	};
	check(out.ok() && out.values() != reference.values(), "the state of a used AE");
	const size_t size = out.values().size();
	for (size_t i : { size_t(0), size / 2, size - 1 }) {
		for (double bad : { double(NAN), double(INFINITY) }) {
			std::vector<double> values = out.values();
			values[i] = bad;
			check(rejected(values), "state that is not a number");
		}
	}
	for (std::vector<double> values : { std::vector<double>(size), std::vector<double>(size - 1, 1.0), std::vector<double>() }) {
		check(rejected(values), "state that is not the AE's");
	}
}

/*
 * The autofocus is in its fine search in the frames 90 to 119 while the light
 * grows by 2 % a frame: the exposure rests. A turn of 1 rad/s or a jump of the
 * light in frame 100 lets go of it until the next search.
 */
void testFineSearch(const TableFile &tables)
{
	constexpr unsigned int kStart = 90, kEnd = 120, kEvent = 100, kFrames = 160;
	/* Frames from the first one that can rest to the first that does not, and that after a gap in the search */
	auto rest = [&](double turn, double jump, bool gap = false) {
		auto level = [=](unsigned int frame) {
			return 0.001 * std::pow(1.02, std::max(frame, 60u) - 60.0) * (frame < kEvent ? 1 : jump);
		};
		const Light light = [=](unsigned int frame, double x, double y) {
			const double l = level(frame) * texture(x, y);
			return Rgb{ l, l, l };
		};
		std::vector<double> lumas;
		const std::vector<double> tes = runAe(tables, light, kFrames, [&](unsigned int frame) {
			AeAuxInputs aux;
			aux.fineSearch = frame >= kStart && frame < kEnd && !(gap && frame == kEvent + 5);
			aux.gyro = frame == kEvent ? turn : 0.02;
			return aux;
		}, &lumas);
		if (tes.size() != kFrames)
			return std::array<unsigned int, 2>{};

		/* The luma is that of the light at the exposure of the frame, also as the lock comes and goes. */
		double off = 0;
		for (unsigned int i = 80; i < kFrames; i++) {
			const double before = lumas[i - 1] / (level(i - 1) * tes[i - 1]);
			off = std::max(off, std::abs(lumas[i] / (level(i) * tes[i]) / before - 1));
		}
		check(jump != 1 || off < 0.005, "the luma does not follow the exposure");

		auto length = [&](unsigned int from) {
			unsigned int n = 0;
			while (from + n + 1 < kFrames && tes[from + n + 1] == tes[from])
				n++;
			return n;
		};
		return std::array{ length(kStart + kDelay - 1), length(kEvent + 6 + kDelay - 1) };
	};
	const unsigned int whole = kEnd - kStart, part = kEvent - kStart, second = kEnd - kEvent - 6;

	check(rest(0.02, 1)[0] == whole, "the exposure moves in a fine search");
	check(rest(0.99, 1)[0] == whole, "a slow turn lets go of the exposure");
	check(rest(1, 1) == std::array{ part, 0u }, "a fast turn does not let go of the exposure");
	check(rest(NAN, 1)[0] == part, "a turn that is not a number");
	check(rest(0.02, 1.02)[0] == whole, "a small jump lets go of the exposure");
	check(rest(0.02, 1.05) == std::array{ part, 0u } && rest(0.02, 0.9) == std::array{ part, 0u },
	      "a jump of the light does not let go of the exposure");
	check(rest(1, 1, true)[1] == second, "the next search does not hold the exposure");
}

/*
 * The front tables speed the AE up where it may hunt, stock only while the
 * phone turns at less than 0.1 rad/s.
 */
void testTurn(const std::string &path)
{
	auto run = [&](bool on, double turn) {
		TableFile tables;
		check(synthetic::writeTables(path, { "3264x2448" }), "tables");
		std::fstream file(path, std::ios::binary | std::ios::in | std::ios::out);
		/* The first section, after its header */
		constexpr size_t kSa = 12 + 32 + 0x580;
		const float limits[] = { 0.05f, 0.3f, -0.8f };
		file.seekp(kSa + 0x68).put(on).put(8);
		file.seekp(kSa + 0x78).write(reinterpret_cast<const char *>(limits), sizeof(limits));
		file.close();
		check(tables.load(path), "front tables");
		unlink(path.c_str());
		const Light light = [](unsigned int frame, double x, double y) {
			const double l = (frame < 60 ? 0.002 : 0.016) * texture(x, y);
			return Rgb{ l, l, l };
		};
		return runAe(tables, light, 100, [=](unsigned int) {
			AeAuxInputs aux;
			aux.gyro = turn;
			return aux;
		});
	};
	const std::vector<double> plain = run(false, 0), still = run(true, 0);
	check(still.size() == 100 && still[66] < 0.98 * plain[66], "no speed-up at rest");
	check(run(true, 0.09) == still, "a slow turn changes the speed");
	check(run(true, 0.1) == plain && run(false, 0.1) == plain, "a speed-up while the phone turns");
}

/*
 * log2 of the red and blue gain in use in each frame, at a fixed exposure of
 * 10 ms: 0 at the start, and as before in frames without a result. The AE
 * gives no brightness in the frames \a dark names.
 */
std::vector<std::array<double, 2>> runAwb(const TableFile &tables, const Light &light,
					  unsigned int frames, bool video,
					  const std::function<bool(unsigned int)> &dark = {},
					  unsigned int torchFrom = ~0u)
{
	GoogleAwb awb;
	std::vector<std::array<double, 2>> out;
	if (!awb.init(tables))
		return out;
	for (unsigned int i = 0; i < frames; i++) {
		const Grid grid(light, i, 10);
		AwbStats stats{ grid.cells.data(), kCols, kRows, 0, 16383, 0.01, 1, 2.0 };
		if (dark && dark(i))
			stats.bv.reset();
		stats.video = video;
		stats.torch = i >= torchFrom;
		const auto r = awb.process(stats);
		if (r)
			out.push_back({ std::log2(r->gains[0] / r->gains[1]), std::log2(r->gains[2] / r->gains[1]) });
		else
			out.push_back(out.empty() ? std::array<double, 2>{} : out.back());
		check(std::isfinite(out.back()[0]) && std::isfinite(out.back()[1]), "the gains are not finite");
	}
	return out;
}

/* The largest change of a gain after frame \a from - 1, and per frame */
std::array<double, 2> swing(const std::vector<std::array<double, 2>> &gains, unsigned int from)
{
	double total = 0, frame = 0;
	for (unsigned int c = 0; c < 2; c++) {
		double lo = 100, hi = -100;
		if (from && from <= gains.size())
			lo = hi = gains[from - 1][c];
		for (unsigned int i = from; i < gains.size(); i++) {
			lo = std::min(lo, gains[i][c]);
			hi = std::max(hi, gains[i][c]);
			frame = std::max(frame, std::abs(gains[i][c] - gains[i - 1][c]));
		}
		total = std::max(total, hi - lo);
	}
	return { total, frame };
}

void testAwb(const TableFile &video, const TableFile &plain, const TableFile &negative)
{
	constexpr unsigned int kChange = 20, kFrames = 100;
	/* A desk under a warm lamp, and a cyan screen as bright as \a level */
	auto desk = [](double x, double y) {
		const double l = 0.02 * texture(x, y);
		return Rgb{ 0.9 * l, l, 0.4 * l };
	};
	auto screen = [&](double level) {
		/* Comes closer and leaves twice, up to 25 % of the frame */
		return [=](unsigned int frame, double x, double y) {
			const double t = frame < kChange ? 0 : std::sin((frame - kChange) * M_PI / 40);
			const double side = std::abs(t) / 4;
			if (std::abs(x - 0.6) < side && std::abs(y - 0.4) < side)
				return Rgb{ 0.45 * level, level, level };
			return desk(x, y);
		};
	};

	/* The torch comes on: its first frame counts in full, any other change comes in steps. */
	auto lit = [&](unsigned int frame, double x, double y) {
		const Rgb rgb = desk(x, y);
		return frame < 40 ? rgb : Rgb{ rgb[0] * 0.7, rgb[1], rgb[2] * 1.6 };
	};
	for (bool torch : { true, false }) {
		const auto gains = runAwb(plain, lit, 80, false, {}, torch ? 40 : ~0u);
		const double left = std::abs(gains[40][1] - gains[79][1]);
		check(torch ? left < 0.005 : left > 0.1, "the white balance under the torch");
	}

	for (const auto &[name, level] : { std::pair{ "screen", 0.06 }, { "clipped screen", 0.3 } }) {
		const auto [before, beforeFrame] = swing(runAwb(video, screen(level), kFrames, false), kChange);
		const auto gains = runAwb(video, screen(level), kFrames, true);
		const auto [after, afterFrame] = swing(gains, kChange);
		std::cout << name << ": gains move " << before << " (" << beforeFrame << " per frame) without the video tuning, "
			  << after << " (" << afterFrame << ") with it" << std::endl;
		check(gains.size() == kFrames && after < 0.02, std::string(name) + " moves the white balance");
		/* and the lamp is what is balanced */
		check(!gains.empty() && std::abs(gains.back()[0] + std::log2(0.9)) < 0.03 &&
			      std::abs(gains.back()[1] + std::log2(0.4)) < 0.03,
		      std::string(name) + ": the desk is not grey");
	}

	/* From the lamp to a window: a real change of the light is followed, smoothly */
	const auto mixed = [&](unsigned int frame, double x, double y) {
		const double p = std::clamp((frame - 20.0) / 30, 0.0, 1.0);
		const double l = 0.02 * texture(x, y);
		return x < p ? Rgb{ 0.55 * l, l, 0.65 * l } : desk(x, y);
	};
	const auto gains = runAwb(video, mixed, kFrames, true);
	const auto [total, perFrame] = swing(gains, kChange);
	std::cout << "lamp to window: gains move " << total << " (" << perFrame << " per frame)" << std::endl;
	check(perFrame < 0.04, "the light change is not damped");
	check(!gains.empty() && std::abs(gains.back()[0] + std::log2(0.55)) < 0.03 &&
		      std::abs(gains.back()[1] + std::log2(0.65)) < 0.03,
	      "the light change is not followed");

	/*
	 * Only a coloured surface: nothing grey, the gains stay, from the first
	 * frame on too. The window light that follows is balanced again.
	 */
	const auto wall = [&](unsigned int first) {
		return [=](unsigned int frame, double x, double y) {
			const double l = 0.02 * texture(x, y);
			return frame < first ? desk(x, y) : frame < first + kChange ? Rgb{ 0.006, 0.02, 0.02 }
										    : Rgb{ 0.55 * l, l, 0.65 * l };
		};
	};
	for (unsigned int first : { 0u, kChange }) {
		const auto g = runAwb(video, wall(first), kFrames, true);
		const auto still = [&](unsigned int i) { return g[i] == (first ? g[first - 1] : std::array<double, 2>{}); };
		bool stays = true;
		for (unsigned int i = first; i < first + kChange; i++)
			stays &= still(i);
		check(stays, "a coloured wall moves the white balance");
		check(std::abs(g.back()[0] + std::log2(0.55)) < 0.03 && std::abs(g.back()[1] + std::log2(0.65)) < 0.03,
		      "the white balance does not go on after a coloured wall");
	}

	/* Frames without a brightness from the AE do not fall back to the photo tuning */
	const auto some = [](unsigned int i) { return i >= 25 && i % 7 == 0; };
	const auto all = [](unsigned int) { return true; };
	check(swing(runAwb(video, screen(0.06), kFrames, true, some), kChange)[0] < 0.02,
	      "a frame without brightness moves the white balance");
	check(swing(runAwb(video, screen(0.06), kFrames, true, all), kChange)[0] < 0.02,
	      "without brightness a screen moves the white balance");

	/* Photo modes, and tables with no or a bad section, use the photo tuning */
	const auto photo = runAwb(video, screen(0.06), 2 * kChange, false);
	check(photo == runAwb(plain, screen(0.06), 2 * kChange, false) &&
		      photo == runAwb(plain, screen(0.06), 2 * kChange, true) &&
		      photo == runAwb(negative, screen(0.06), 2 * kChange, true),
	      "the photo white balance depends on the video tuning");
}

/* A preference block as stock lays it out: bright rows first, cold ranges first */
struct PreferenceTint {
	int32_t lo, hi;
	float red, blue;
};

struct PreferenceCct {
	int32_t hi, lo;
	std::vector<PreferenceTint> tints;
};

std::vector<uint8_t> preferenceBlock(const std::vector<std::pair<int, std::vector<PreferenceCct>>> &rows)
{
	std::vector<uint8_t> block(8 + 0x29c * rows.size(), 0);
	auto put = [&](size_t o, auto v) { memcpy(&block[o], &v, sizeof(v)); };
	put(0, int32_t(1)), put(4, int32_t(rows.size()));
	for (size_t r = 0; r < rows.size(); r++) {
		const size_t row = 8 + 0x29c * r;
		put(row, int32_t(rows[r].first)), put(row + 4, int32_t(rows[r].second.size()));
		for (size_t c = 0; c < rows[r].second.size(); c++) {
			const PreferenceCct &cct = rows[r].second[c];
			const size_t o = row + 8 + 0x3c * c;
			put(o, cct.hi), put(o + 4, cct.lo), put(o + 8, int32_t(cct.tints.size()));
			for (size_t i = 0; i < cct.tints.size(); i++)
				put(o + 12 + 16 * i, cct.tints[i]);
		}
	}
	return block;
}

/*
 * The colour the stock tuning leaves in warm light: a factor on the red and
 * the blue gain, blended by brightness and where two ranges overlap. The CCT
 * and the tint stay those of the light.
 */
void testPreference(const std::string &path)
{
	const std::vector<PreferenceCct> none{ { 20000, 1000, { { -2000, 2000, 1, 1 } } } };
	const auto block = preferenceBlock({
		{ 1000, none },
		{ 500, { { 20000, 3800, { { -2000, 2000, 1, 1 } } },
			 { 4000, 3000, { { -2000, 2000, 1.1f, 0.9f } } },
			 { 3200, 1000, { { -2000, -10, 1.3f, 1 }, { -20, 2000, 1.2f, 0.8f } } } } },
	});
	Preference p;
	auto is = [&](int bv, int cct, int tint, double red, double blue) {
		const auto f = p.adjust(bv, cct, tint);
		return std::abs(f[0] - red) < 1e-6 && std::abs(f[1] - blue) < 1e-6;
	};
	check(is(100, 2000, 0, 1, 1), "no preference, no factor");
	check(p.init(block), "the preference block");
	check(is(100, 2000, 0, 1.2, 0.8) && is(500, 900, 0, 1.2, 0.8) && is(500, 30000, 0, 1, 1) &&
		      is(2000, 2000, 0, 1, 1) && is(500, 2000, -3000, 1.3, 1),
	      "the factor of a range, and of the nearest one outside of all");
	check(is(750, 2000, 0, 1.1, 0.9), "blended by brightness");
	check(is(500, 3050, 0, 1.175, 0.825) && is(500, 3000, 0, 1.2, 0.8) && is(500, 3200, 0, 1.1, 0.9),
	      "blended where two CCT ranges overlap");
	check(is(500, 2000, -15, 1.25, 0.9), "blended where two tint ranges overlap");

	std::vector<std::vector<uint8_t>> bad(6, block);
	bad[0].pop_back();
	bad[1][0] = 0; /* off */
	bad[2][4] = 3; /* more rows than there are */
	std::swap_ranges(bad[3].begin() + 8, bad[3].begin() + 12, bad[3].begin() + 8 + 0x29c);
	bad[4][8 + 4] = 12; /* more CCTs than a row has */
	std::fill_n(bad[5].begin() + 8 + 8 + 12 + 8, 4, 0xff); /* not a number */
	for (const auto &b : bad)
		check(!p.init(b) && is(100, 2000, 0, 1, 1), "a bad preference block is not used");

	/* In the loop, over the desk of testAwb(), which has a CCT of 2550 K and no tint */
	const auto video = preferenceBlock({ { 500, { { 20000, 1000, { { -2000, 2000, 0.9f, 1.1f } } } } } });
	const Light desk = [](unsigned int, double x, double y) {
		const double l = 0.02 * texture(x, y);
		return Rgb{ 0.9 * l, l, 0.4 * l };
	};
	TableFile with, without;
	check(synthetic::writeAwb(path, true, 0.2f, false, { block, video }) && with.load(path) &&
		      synthetic::writeAwb(path, true) && without.load(path), "preference tables");
	for (bool movie : { false, true }) {
		AwbResult r[2];
		for (bool preferred : { false, true }) {
			GoogleAwb awb;
			check(awb.init(preferred ? with : without), "preference tables");
			for (unsigned int i = 0; i < 100; i++) {
				const Grid grid(desk, i, 10);
				AwbStats stats{ grid.cells.data(), kCols, kRows, 0, 16383, 0.01, 1, 2.0 };
				stats.video = movie;
				if (const auto result = awb.process(stats))
					r[preferred] = *result;
			}
		}
		auto ratio = [&](unsigned int c) {
			return r[1].gains[c] / r[1].gains[1] / (r[0].gains[c] / r[0].gains[1]);
		};
		check(std::abs(ratio(0) - (movie ? 0.9 : 1.2)) < 1e-3 &&
			      std::abs(ratio(2) - (movie ? 1.1 : 0.8)) < 1e-3,
		      "the preference is not on the gains");
		check(r[0].cct == r[1].cct && r[0].tint == r[1].tint, "the preference moves the CCT");
	}

	/* The same light brighter or darker, so another factor: only the gains go there slowly */
	GoogleAwb plain, preferred;
	check(plain.init(without) && preferred.init(with), "preference tables");
	bool same = true, slow = false;
	for (unsigned int i = 0; i < 120; i++) {
		const Grid grid(desk, i, 10);
		AwbStats stats{ grid.cells.data(), kCols, kRows, 0, 16383, 0.01, 1, i < 60 ? 2.0 : 10.0 };
		const auto a = plain.process(stats), b = preferred.process(stats);
		if (!a || !b) {
			same = false;
			break;
		}
		same = same && a->cct == b->cct && a->tint == b->tint && a->ccm == b->ccm;
		const double red = b->gains[0] / b->gains[1] / (a->gains[0] / a->gains[1]);
		slow = slow || (red > 1.02 && red < 1.18);
	}
	check(same && slow, "a changing preference moves the CCT or the matrix");
}

/*
 * The photo white balance with FFCC, with unusable frames and frames without
 * brightness: the results of selected frames as the code gave them before it
 * had a video tuning (9e6c632).
 */
void testPhoto(const TableFile &tables)
{
	struct Frozen {
		unsigned int frame;
		std::array<double, 9> v;
	};
	static const Frozen frozen[] = {
		{ 0, { 1.94332409, 1, 3.62695122, 3073, -90, 2, 0.5, 7.74206487, 6.60382312 } },
		{ 7, { 1.94332409, 1, 3.62695122, 3073, -90, 1.55, 0.5, 7.74206487, 6.60382312 } },
		{ 10, { 1.94332409, 1, 3.62695122, 3073, -90, 1.2, 0.5, 7.74206487, 6.60382312 } },
		{ 13, { 2.36917424, 1, 2.85101652, 4028, -91, 1.66, 0.5, 7.82799455, 7.13597698 } },
		{ 14, { 2.50605464, 1, 2.60160899, 4266, -83, 4.19817423, 0.5, 7.82799455, 7.13597698 } },
		{ 16, { 2.68571043, 1, 2.27426171, 4986, -76, 1.31, 0.5, 7.82799455, 7.13597698 } },
		{ 19, { 2.78676653, 1, 2.09012866, 5531, -78, 1.65, 0.5, 7.82799455, 7.13597698 } },
		{ 24, { 3.1594615, 1, 1.84577107, 6406, -75, 1.98, 0.5, 7.80757805, 7.15124693 } },
		{ 31, { 3.35918093, 1, 1.75675082, 7132, -79, 1.59, 0.5, 7.80757805, 7.15124693 } },
	};

	GoogleAwb awb;
	check(awb.init(tables), "photo tables");
	const auto light = [](unsigned int frame, double x, double y) {
		const double l = 0.02 * texture(x, y);
		if (frame >= 12 && x > 0.4 && y < 0.7)
			return Rgb{ 0.03, 0.07, 0.08 };
		return frame < 22 ? Rgb{ 0.9 * l, l, 0.4 * l } : Rgb{ 0.55 * l, l, 0.65 * l };
	};
	const Frozen *next = frozen;
	for (unsigned int i = 0; i < 32; i++) {
		Grid grid(light, i, 10);
		if (i == 8 || i == 9)
			std::fill(grid.cells.begin(), grid.cells.end(), 0);
		AwbStats stats{ grid.cells.data(), kCols, kRows, 0, 16383, i == 18 ? 0 : 0.01, 1, 2 + 1.5 * std::sin(i) };
		if (i == 14 || i == 15)
			stats.bv.reset();
		const auto r = awb.process(stats);
		check(r.has_value() == (i != 8 && i != 9 && i != 18), "photo result of frame " + std::to_string(i));
		if (next == std::end(frozen) || next->frame != i)
			continue;
		const std::array<double, 9> v = r ? std::array<double, 9>{ r->gains[0], r->gains[1], r->gains[2],
									   double(r->cct), double(r->tint), r->bv,
									   r->trust, r->ffccGains[0], r->ffccGains[1] }
						  : std::array<double, 9>{};
		for (unsigned int k = 0; k < v.size(); k++)
			check(std::abs(v[k] - next->v[k]) <= 1e-6 * std::max(1.0, std::abs(next->v[k])),
			      "photo frame " + std::to_string(i) + " value " + std::to_string(k) + " changed");
		next++;
	}
	check(next == std::end(frozen), "photo frames");
}

/*
 * A tuning block as the stock camera has them, with invented values. A
 * brightness value of 2 is a key of 1088: only grey cells decide, those of a
 * tint within 15, one of 6000 K at twice the weight of one of 3000 K. From
 * 1300 on the outdoor analysers do: the sky, the leaves, the day.
 */
std::vector<uint8_t> ghawbBlock()
{
	std::vector<uint8_t> block(Ghawb::kSize, 0);
	auto put = [&](size_t o, std::initializer_list<int32_t> v) {
		for (int32_t x : v) {
			memcpy(&block[o], &x, 4);
			o += 4;
		}
	};
	auto real = [&](size_t o, std::initializer_list<float> v) {
		for (float x : v) {
			memcpy(&block[o], &x, 4);
			o += 4;
		}
	};
	constexpr size_t out = 0x268c, ccm = 0x3188, gcam = 0x4d00 + 0x15ac;
	/* Lamps: CCT, R/G, B/G */
	const std::array<std::array<float, 3>, 4> lamps{ { { 7000, 0.4f, 0.9f }, { 5000, 0.5f, 0.7f },
							   { 4000, 0.6f, 0.6f }, { 3000, 0.8f, 0.4f } } };
	put(0xb0, { 4 });
	for (size_t i = 0; i < lamps.size(); i++) {
		put(0xb4 + 12 * i, { static_cast<int32_t>(lamps[i][0]) });
		real(0xb8 + 12 * i, { lamps[i][1], lamps[i][2] });
	}
	/* Regions: on, ranges, rows; a row: key, then CCT hi, lo, tint lo, hi */
	put(0x120, { 1, 2, 2, 1100, 8000, 4000, -15, 15, 4100, 1000, -15, 15 });
	put(0x12c + 0xb4, { 900, 8000, 4000, -40, 40, 4100, 1000, -40, 40 });
	put(out + 0x4, { 1, 1, 2, 1300, 8000, 4000, -15, 15 });
	put(out + 0x10 + 0x94, { 1200, 8000, 4000, -15, 15 });
	put(out + 0x388, { 1, 1, 2, 1300, 50000, 9000, -800, 800 });
	put(out + 0x394 + 0x44, { 1200, 50000, 9000, -800, 800 });
	put(out + 0x4c8, { 1, 1, 2, 1300, 8000, 3000, -800, -30 });
	real(out + 0x4d4 + 0x74, { 1, 1, 1 });
	put(out + 0x4d4 + 0x80, { 1200, 8000, 3000, -800, -30 });
	real(out + 0x4d4 + 0x80 + 0x74, { 1, 1, 1 });
	/* The weight of an illuminant: on, CCTs, rows; the CCTs; a row: key, then a weight each */
	put(0x780, { 1, 2, 1, 6000, 3000 });
	put(0x80c, { 1100, 2, 1 });
	/* Decisions averaged, CCTs, brightness values and how many of them; each also with a lamp */
	put(0xfec, { 4, 1, 0, 2, 1, 0, 3, 1, 0, 1, 1 });
	real(0x1018, { 1, 1, 1, 1, 0.5f });
	for (size_t o : { 0x102c, 0x1048 }) {
		put(o, { 1, 1376, 0 });
		real(o + 12, { 0.03f });
	}
	/* The day's white points: count, then key, CCT, R/G, B/G */
	for (size_t o : { out + 0x4a4, out + 0x654 }) {
		put(o, { 1, 1300, 5500 });
		real(o + 12, { 0.45f, 0.8f });
	}
	real(out + 0x654 + 12, { 0.5f, 0.72f });
	/* Trust: count, (key, trust); its part of the cells: count, a row: key, pairs, (share, trust) */
	auto trust = [&](size_t o, int first, float a, int second, float b, int part) {
		put(o, { 2, first });
		real(o + 8, { a });
		put(o + 12, { second });
		real(o + 16, { b });
		if (!part)
			return;
		put(o + 0x2c, { part, 1, 0 });
		put(o + 0x3c, { 1, 1300, 2 });
		real(o + 0x48, { 0.1f, 0, 0.5f, 1 });
	};
	trust(0x1064, 1300, 0, 1200, 1, 2);
	trust(out + 0x678, 1300, 1, 1200, 0, 5);
	trust(out + 0x738, 1300, 1, 1200, 0, 6);
	trust(out + 0x7f8, 1300, 1, 1200, 0, 0);
	trust(out + 0x8b8, 1300, 1, 1200, 0, 7);
	trust(out + 0x978, 1300, 1, 1200, 0, 0);
	/* No preference */
	put(0x1124, { 1, 1, 1300, 1, 20000, 1000, 1, -2000, 2000 });
	real(0x1124 + 8 + 8 + 12 + 8, { 1, 1 });
	/* Matrices: count, a row: key hi, lo, count, (CCT hi, lo, matrix) */
	put(ccm, { 1, 1376, 0, 2, 9000, 4000 });
	put(ccm + 16 + 0x38, { 4800, 1000 });
	for (size_t i = 0; i < 2; i++)
		real(ccm + 24 + 0x38 * i, { i ? 2.0f : 1.0f, 0, 0, 0, 1, 0, 0, 0, 1 });
	/* The FFCC's trust: on, ., ., count, (key, trust) */
	put(gcam, { 1, 1, 0, 2, 900 });
	real(gcam + 20, { 0 });
	put(gcam + 24, { 800 });
	real(gcam + 28, { 1 });
	return block;
}

/*
 * The decision of the stock tuning. That it is the one of the stock library
 * was checked against that, with the tuning of the phone; here it is its parts.
 */
void testGhawb(const std::string &path)
{
	const std::vector<uint8_t> block = ghawbBlock();
	/* A tint of 0: a lamp of 2550 K and daylight of 5058 K; the leaves have a tint of -46 */
	constexpr Rgb lamp{ 0.9, 1, 0.4 }, day{ 0.55, 1, 0.65 }, leaves{ 0.5, 1, 0.45 }, sky{ 0.3, 1, 1.2 };
	auto split = [](Rgb a, Rgb b, double share) {
		return [=](unsigned int, double x, double) {
			Rgb c = x < share ? a : b;
			for (double &v : c)
				v *= 0.02;
			return c;
		};
	};
	/* The last of \a frames of a light, at a brightness value */
	auto run = [&](const TableFile &tables, const Light &light, double bv, unsigned int frames = 8,
		       bool torch = false) {
		GoogleAwb awb;
		check(awb.init(tables), "tables with a stock tuning");
		std::optional<AwbResult> r;
		for (unsigned int i = 0; i < frames; i++) {
			const Grid grid(light, i, 10);
			AwbStats stats{ grid.cells.data(), kCols, kRows, 0, 16383, 0.01, 1, bv };
			stats.torch = torch;
			r = awb.process(stats);
		}
		return r;
	};
	/* The illuminant (R/G, B/G) that the gains are for */
	auto is = [](const std::optional<AwbResult> &r, double rg, double bg, double most = 2e-3) {
		return r && std::abs(r->gains[1] / r->gains[0] - rg) < most && std::abs(r->gains[1] / r->gains[2] - bg) < most;
	};
	TableFile tables, bare;
	check(synthetic::writeAwb(path, true, 0.2f, true, {}, { block, block }) && tables.load(path) &&
		      synthetic::writeAwb(path, true, 0.2f, true) && bare.load(path), "tables with a stock tuning");

	check(is(run(tables, split(lamp, lamp, 1), 2), 0.9, 0.4), "one light");
	check(is(run(tables, split(lamp, leaves, 0.75), 2), 0.9, 0.4), "a colour that is not grey counts");
	const double w = 1 + (5058.0 - 3000) / 3000;
	check(is(run(tables, split(lamp, day, 0.5), 2), (0.9 + w * 0.55) / (1 + w), (0.4 + w * 0.65) / (1 + w)),
	      "the weight of a light by its CCT");
	check(!run(tables, split(leaves, leaves, 1), 2) && !run(tables, split(lamp, leaves, 0.05), 2),
	      "a decision of nothing, or of too little");

	/* A key of 1300, outdoors: half the trust of each kind at 30 % of the cells */
	check(is(run(tables, split(lamp, lamp, 1), 8.625), 0.5, 0.72), "the day by its brightness alone");
	check(is(run(tables, split(sky, lamp, 0.5), 8.625), 0.475, 0.76), "much sky");
	check(is(run(tables, split(day, lamp, 0.5), 8.625), 0.525, 0.685), "daylight on grey things");
	/* 4500 x 0.9^0.7 = 4180 K, between the lamps of 5000 K and 3000 K */
	const double t = (4180.0 - 3000) / 2000;
	check(is(run(tables, split(leaves, lamp, 0.5), 8.625), (0.5 + 0.8 - 0.3 * t) / 2, (0.72 + 0.4 + 0.3 * t) / 2, 0.01),
	      "leaves");
	/* Half way to indoors both have a say, the outdoor points with half of their trust */
	check(is(run(tables, split(lamp, lamp, 1), 7.0625), 0.7, 0.56), "between indoors and outdoors");

	/* In the dark the FFCC has its trust; a lamp takes it, and the time to settle */
	const auto dark = run(tables, split(lamp, lamp, 1), -7), lit = run(tables, split(lamp, lamp, 1), -7, 8, true);
	check(dark && dark->trust == 1 && dark->ffccGains[0] > 0 && !is(dark, 0.9, 0.4), "no FFCC in the dark");
	check(is(lit, 0.9, 0.4) && lit->trust == 0, "an FFCC by the light of a lamp");

	auto change = [&](bool torch, unsigned int after) {
		const Light light = [=](unsigned int frame, double x, double y) {
			return split(frame < 8 ? lamp : day, lamp, 1)(frame, x, y);
		};
		return run(tables, light, 2, 8 + after, torch);
	};
	check(is(change(false, 1), 0.8125, 0.4625) && is(change(false, 4), 0.55, 0.65) && is(change(true, 1), 0.55, 0.65),
	      "the mean of the last four decisions, of one with a lamp");
	/* The matrix: 5058 K has the first alone, 2550 K the second; it goes half the way each frame */
	const auto warm = run(tables, split(lamp, lamp, 1), 2), cold = change(false, 40);
	check(warm && cold && std::abs(warm->ccm[0] - 2) < 1e-6 && std::abs(cold->ccm[0] - 1) < 1e-6 &&
		      std::abs(change(true, 1)->ccm[0] - 1.5) < 1e-6, "the matrix of a CCT");

	/* One brightness value of three that is off does not count */
	GoogleAwb awb;
	check(awb.init(tables), "tables with a stock tuning");
	for (unsigned int i = 0; i < 12; i++) {
		const Grid grid(split(lamp, lamp, 1), i, 10);
		AwbStats stats{ grid.cells.data(), kCols, kRows, 0, 16383, 0.01, 1, i == 6 ? 9.0 : 2.0 };
		const auto r = awb.process(stats);
		check(r && r->bv == 2 && is(r, 0.9, 0.4), "a single brightness value moves the white balance");
	}

	/* A block that is not whole or not sane: as without */
	std::vector<std::vector<uint8_t>> bad(7, block);
	bad[0].pop_back();
	bad[1][0xb0] = 3; /* too few lamps */
	bad[2][0x128] = 10; /* more rows than there are */
	std::swap_ranges(bad[3].begin() + 0x12c, bad[3].begin() + 0x130, bad[3].begin() + 0x12c + 0xb4);
	bad[4][0xfec] = 0; /* the mean of nothing */
	bad[5][0x3188] = 5; /* more matrices than there are */
	bad[6][0x1064 + 0x2c] = 9; /* a part of the cells that does not exist */
	const auto plain = run(bare, split(lamp, day, 0.5), 2);
	for (const auto &b : bad) {
		TableFile with;
		check(synthetic::writeAwb(path, true, 0.2f, true, {}, { b, block }) && with.load(path), "tables");
		const auto r = run(with, split(lamp, day, 0.5), 2);
		check(plain && r && r->gains == plain->gains && r->ccm == plain->ccm, "a bad tuning block is used");
	}
}

} /* namespace */

int main()
{
	const std::string path = "/tmp/camss-expo-" + std::to_string(getpid()) + ".bin";
	constexpr float kLowest = 12;
	TableFile ae, shot, video, plain, negative, photo;
	const bool ok = synthetic::writeTables(path, { "3264x2448" }, true, 0.9f, 1.0f) && ae.load(path) &&
			synthetic::writeTables(path, { "3264x2448" }, true, 0.9f, 1.0f, {}, {}, {}, kLowest, 48) && shot.load(path) &&
			synthetic::writeAwb(path, true) && video.load(path) && synthetic::writeAwb(path, false) && plain.load(path) &&
			synthetic::writeAwb(path, true, -0.75f) && negative.load(path) &&
			synthetic::writeAwb(path, true, 0.2f, true) && photo.load(path);
	testPreference(path);
	testGhawb(path);
	unlink(path.c_str());
	check(ok, "tables");
	if (ok) {
		testSaturated(ae);
		testAe(ae);
		testShot(shot, kLowest);
		testResume(ae);
		testFineSearch(ae);
		testTurn(path);
		testAwb(video, plain, negative);
		testPhoto(photo);
	}
	return failures ? 1 : 0;
}
