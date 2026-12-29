/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * The motion rule of the Google AE with an invented network that sums the
 * change of the green level: the speed of a still and of a moving scene, the
 * exposure time each allows, and when the AE applies it.
 */

#include <cmath>
#include <iostream>
#include <optional>
#include <unistd.h>

#include "camss-google-ae-synthetic.h"

using namespace libcamera::ipa::camss::google;
using synthetic::kRegions;
using synthetic::kTuning;

namespace {

unsigned int failures = 0;

void check(bool ok, const std::string &what)
{
	if (!ok) {
		std::cerr << "FAIL " << what << std::endl;
		failures++;
	}
}

bool near(double a, double b)
{
	return std::abs(a - b) <= 1e-3 * std::max(std::abs(b), 1.0);
}

/* Rectified differences of green both ways, passed on and added: 10 px for full scale */
std::vector<float> network()
{
	std::vector<float> net(GcamMotion::kWeights, 0.0f);
	const size_t centre = 4;
	net[centre * 6 + 1] = -1, net[centre * 6 + 4] = 1;
	net[(9 + centre) * 6 + 1] = 1, net[(9 + centre) * 6 + 4] = -1;
	float *second = &net[9 * 6 * 8 + 8], *third = second + 9 * 8 * 8 + 8;
	second[centre * 8] = second[(9 + centre) * 8 + 1] = 1;
	third[centre * 8] = third[centre * 8 + 1] = 10;
	return net;
}

/* Grey cells of \a level out of 1000 above a black level of 64 */
std::vector<uint8_t> grid(double level)
{
	std::vector<uint8_t> cells(GcamMotion::kCols * GcamMotion::kRows * 48, 0);
	const uint32_t sum = std::lround(1000 * (level + 64));
	const uint16_t n = 1000;
	for (size_t i = 0; i < cells.size(); i += 48) {
		for (unsigned int c = 0; c < 4; c++) {
			memcpy(&cells[i + 4 * c], &sum, 4);
			memcpy(&cells[i + 16 + 2 * c], &n, 2);
		}
	}
	return cells;
}

void motion(const TableFile &tables)
{
	GcamMotion m;
	check(m.init(tables) && m.speed() < 0, "tables");
	auto frame = [&](double level, double tet, double time) {
		m.update(grid(level).data(), GcamMotion::kCols, GcamMotion::kRows, 64, 1064, tet, time);
	};
	/* Unknown speed: the fixed schedule */
	check(near(m.exposure(5, 5, 1, 40, 16), 5) && near(m.exposure(20, 20, 1, 40, 16), 10),
	      "fixed schedule");

	frame(100, 10, 0);
	check(m.speed() < 0, "one frame has no speed");
	/* Twice the exposure and twice the level: still */
	frame(200, 20, 50);
	check(near(m.speed(), 0.01 / 50), "still scene");
	check(near(m.exposure(30, 30, 1, 40, 16), 30), "a still scene takes the time");
	check(near(m.exposure(400, 400, 1, 40, 16), 40), "up to the limit");
	/* A quarter of full scale brighter at the same exposure: 2.5 px in 50 ms */
	frame(450, 20, 100);
	check(near(m.speed(), 2.5 / 50), "moving scene");
	/* 1 px of blur: 20 ms, then the gain up to 4, then both to 40 ms x 8 */
	check(near(m.exposure(10, 10, 1, 40, 16), 10) && near(m.exposure(60, 60, 1, 40, 16), 20) &&
		      near(m.exposure(160, 160, 1, 40, 16), 40 * std::pow(0.5, 0.5)),
	      "a moving scene takes the gain");
	/* The long exposure would pass the largest gain at the blur limit */
	check(near(m.exposure(60, 160, 1, 40, 16), 40 * std::pow(0.5, 0.5)), "long exposure");
	frame(450, 20, 150);
	check(near(m.speed(), (0.25 * 0.01 + 0.5 * 2.5 + 0.25 * 0.01) / 50), "filter");
	frame(450, 20, 1150);
	check(m.speed() < 0, "a gap starts over");
	m.update(grid(1).data(), 32, 24, 64, 1064, 20, 1200);
	check(m.speed() < 0, "another grid size");

	/* Only the cells of the top left quarter change, by 2.5 px */
	auto corner = [&](const std::vector<GcamMotion::Face> &faces, const GcamMotion::Rect *tap) {
		m.reset();
		m.setRegions(faces, tap);
		frame(200, 20, 0);
		std::vector<uint8_t> cells = grid(200);
		const std::vector<uint8_t> bright = grid(450);
		for (unsigned int i = 0; i < GcamMotion::kCols * GcamMotion::kRows; i++)
			if (i % GcamMotion::kCols < 32 && i / GcamMotion::kCols < 24)
				memcpy(&cells[i * 48], &bright[i * 48], 48);
		m.update(cells.data(), GcamMotion::kCols, GcamMotion::kRows, 64, 1064, 20, 100);
		return m.speed() * 100;
	};
	/* 48 of 192 cells */
	const double plain = (0.25 * 2.5 + 0.75 * 0.01);
	check(near(corner({}, nullptr), plain), "a moving corner");
	/* Cells 2 to 5 by 2 to 3 enlarged to 0 to 7 by 1 to 5, all of them moving and counted 4 times */
	const GcamMotion::Rect tap{ 0.125f, 0.3125f, 0.1875f, 0.3125f }, all{ 0, 1, 0, 1 };
	const double tapped = corner({}, &tap);
	const double cells = (std::lround(0.40625 * 16) - std::lround(0.03125 * 16) + 1) *
			     (std::lround(0.375 * 12) - std::lround(0.125 * 12) + 1);
	check(near(tapped, (2.5 * (48 + 3 * cells) + 0.01 * 144) / (192 + 3 * cells)), "a tap on it");
	check(near(corner({}, &all), plain), "a tap area of the whole picture");
	const double face = corner({ { 0.25f, 0.25f, 0.2f } }, nullptr);
	const double still = corner({ { 0.75f, 0.75f, 0.2f } }, nullptr);
	check(face > 1.3 * plain && still < 0.9 * plain, "a face on it, and one elsewhere");
	check(near(corner({ { 0.25f, 0.25f, 0 }, { NAN, 0.25f, NAN } }, nullptr), plain), "no face");
}

/*
 * The last result of the AE in a scene of \a level at 10 ms x1 with moving bars,
 * exposed \a over times as long as asked for. With \a stale the histogram is
 * that of the exposure asked for. It goes on from the state in \a session, with
 * its motion rule if \a photo, and leaves its own there. Halfway the inputs
 * change to \a then.
 */
AeResult settle(const TableFile &tables, int afState, double level, double ev = 0,
		double over = 1, bool stale = false, std::vector<double> *session = nullptr,
		bool photo = true, const std::optional<AeAuxInputs> &then = {})
{
	GoogleAe ae;
	AeResult result;
	if (!ae.init(tables, 3264, 2448))
		return result;
	ae.setLimits({ 1e-5, 0.05, 1, 16, 0.05, 16 });
	ae.setFlicker(1);
	ae.setEv(ev);
	AeAuxInputs aux;
	aux.afState = afState;
	ae.setAuxInputs(aux);
	if (session && !session->empty()) {
		State state(*session);
		check(ae.resume(state, photo), "state of the last session");
	}
	double time = 0.01, gain = 1;
	for (unsigned int i = 0; i < 80; i++) {
		if (then && i == 40)
			ae.setAuxInputs(*then);
		const double value = std::min(level * time * 100 * gain, 550.0);
		std::vector<uint8_t> cells = grid(value * 0.2);
		const std::vector<uint8_t> bright = grid(value * 1.8);
		for (unsigned int c = 0; c < cells.size(); c += 48)
			if ((c / 48 / 4 + i) % 2)
				memcpy(&cells[c], &bright[c], 48);
		std::vector<uint32_t> histogram(1064, 0);
		const double counted = stale ? value / over : value;
		histogram[std::lround(counted * 0.2 + 63)] = histogram[std::lround(counted * 1.8 + 63)] = 500;
		AeStats stats{ cells.data(), GcamMotion::kCols, GcamMotion::kRows, 64, 1064,
			       histogram, time, gain };
		stats.timestamp = i * 10;
		result = ae.process(stats);
		time = result.exposureTime * over;
		gain = result.gain;
	}
	if (session) {
		State state;
		ae.state(state);
		*session = state.values();
	}
	return result;
}

} /* namespace */

int main()
{
	const std::string path = "/tmp/camss-motion-" + std::to_string(getpid()) + ".bin";
	TableFile with, without;
	const bool ok = synthetic::writeTables(path, { "3264x2448" }, true, 0.5f, 0.5f, kTuning, network(),
					  kRegions) &&
			with.load(path) && synthetic::writeTables(path, { "3264x2448" }) && without.load(path);
	unlink(path.c_str());
	if (!ok)
		return 1;

	motion(with);

	/* Dim: the staircase asks for 33 ms and some gain, the motion for a shorter time */
	const AeResult off = settle(without, 2, 10), on = settle(with, 2, 10);
	check(off.gain > 1 && on.gain > off.gain && on.exposureTime < off.exposureTime &&
		      near(on.exposureTime * on.gain, off.exposureTime * off.gain),
	      "a dim moving scene trades time for gain");
	/* 0.2 and 1.8 of the level in turns, of a white level of 0x3bc1 in 14 bits; 10 ms a frame */
	const double level = 10 * on.exposureTime * 100 * on.gain;
	check(std::abs(on.motion / (1.6 * level / 1000 * 16383 / 0x3bc1) - 1) < 0.02, "white level of the Gcam AE");
	check(on.captureGain > off.captureGain && on.captureTime < off.captureTime &&
		      near(on.captureTime * on.captureGain * 1000, on.tes[2]),
	      "so does the shot");
	for (int state : { 0, 1 })
		check(settle(with, state, 10).gain == off.gain, "no rule before the focus is found");
	/* A tap starts a search: its exposure rests, the trade goes on. The lock of the application holds both. */
	AeAuxInputs search, lock;
	search.afState = lock.afState = 3;
	search.fineSearch = true;
	lock.halLock = 1;
	const AeResult searching = settle(with, 1, 10, 0, 1, false, nullptr, true, search);
	check(near(searching.tes[0], off.tes[0]) && searching.gain > 1.05 * off.gain, "the rule in a fine search");
	check(near(settle(with, 1, 10, 0, 1, false, nullptr, true, lock).gain, off.gain), "no rule under a lock");
	/* The next photo session holds the trade until the focus is found, a video has none. */
	std::vector<double> photo;
	settle(with, 2, 10, 0, 1, false, &photo);
	std::vector<double> video = photo;
	check(settle(with, 0, 10, 0, 1, false, &photo).gain > 1.05 * off.gain, "the rule goes on in a photo session");
	check(near(settle(with, 0, 10, 0, 1, false, &video, false).gain, off.gain), "no rule of the photo in a video");
	/* The histogram of a frame exposed otherwise is brought to the gcam exposure */
	const double tes = settle(without, 2, 30).tes[2];
	for (double over : { 0.5, 2.0 })
		check(std::abs(settle(without, 2, 30, 0, over).tes[2] / tes - 1) < 0.05, "histogram scale");
	/* The same with levels of another exposure than the frame says: the check above can fail */
	check(std::abs(settle(without, 2, 30, 0, 0.5, true).tes[2] / tes - 1) > 0.2, "the scale matters");
	const AeResult evOff = settle(without, 2, 10, 1), evOn = settle(with, 2, 10, 1);
	check(evOn.exposureTime == evOff.exposureTime && evOn.gain == evOff.gain, "no rule with compensation");
	/* Bright, at less than 2 ms x1: exactly as without the rule */
	const AeResult brightOff = settle(without, 2, 1000), brightOn = settle(with, 2, 1000);
	check(brightOff.tes[0] < 2 && brightOn.exposureTime == brightOff.exposureTime &&
		      brightOn.captureTime == brightOff.captureTime && brightOn.gain == brightOff.gain,
	      "no rule in daylight");
	return failures ? 1 : 0;
}
