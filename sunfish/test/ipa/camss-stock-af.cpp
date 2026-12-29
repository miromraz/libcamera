/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * The stock autofocus core behind libcamera's controls, in a closed loop with
 * a lens that is written late and needs time to arrive
 *
 * The tuning here is made up. With CAMSS_AF_TUNING, a private table file, all
 * checks run a second time with the stock one.
 */

#include <algorithm>
#include <cmath>
#include <iostream>
#include <map>
#include <memory>
#include <random>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <vector>

#include <linux/v4l2-controls.h>

#include <libcamera/control_ids.h>

#include "camss-af-synthetic.h"
#include "camss_isp.h"
#include "camss_stock_af.h"
#include "google_blob.h"
#include "google_pdaf.h"
#include "test.h"

using namespace libcamera;
using namespace libcamera::ipa::camss;
using google::AfCore;
using google::AfTuning;

namespace {

struct Tuning {
	std::vector<uint8_t> photo, video;
	StockAf::Module module;
	int macroDac, infinityDac;
};

Tuning madeUp()
{
	return { synthetic::afTuning(false), synthetic::afTuning(true), { 300, 0.1f, 0.1f, 4.f }, 560, -200 };
}

std::optional<Tuning> stock(const char *path)
{
	google::TableFile file;
	Tuning t;
	std::vector<float> module;
	std::vector<uint8_t> eeprom;
	google::PdafCalibration calibration;
	if (!file.load(path) ||
	    !file.get("af.photo", google::TableFile::Uint8, AfTuning::kSize, &t.photo) ||
	    !file.get("af.video", google::TableFile::Uint8, AfTuning::kSize, &t.video) ||
	    !file.get("af.module", google::TableFile::Float32, 4, &module) ||
	    !file.get("pdaf.eeprom", google::TableFile::Uint8, google::kPdafEepromSize, &eeprom) ||
	    !calibration.parse(eeprom))
		return std::nullopt;
	std::copy(module.begin(), module.end(), t.module.begin());
	t.macroDac = calibration.macroDac;
	t.infinityDac = calibration.infinityDac;
	return t;
}

ControlInfoMap lensControls()
{
	static const ControlId focus(V4L2_CID_FOCUS_ABSOLUTE, "FocusAbsolute", "V4L2",
				     ControlTypeInteger32,
				     ControlId::Direction::In | ControlId::Direction::Out);
	static const ControlIdMap ids = { { V4L2_CID_FOCUS_ABSOLUTE, &focus } };
	return ControlInfoMap({ { &focus, ControlInfo(1300, 2750, 1300) } }, ids);
}

/* The camera around the autofocus: one call of frame() per frame */
struct Rig {
	/* ms */
	static constexpr double kReadout = 9;

	struct Setup {
		bool video = true;
		bool phase = true;
		double fps = 30;
		/* Frames from statistics to the lens write that follows */
		unsigned int delay = 2;
		/*
		 * Or ms from the end of the readout to the write, up to a half more,
		 * as the pipeline handler does it
		 */
		double late = 0;
		/* Relative error of the contrast */
		double grain = 0;
		/* Nothing to focus on */
		bool flat = false;
		/*
		 * A room at dusk, as recorded: photon noise with a tenth of detail, the
		 * window gets darker towards near. No phase. The value is that far.
		 */
		double dim = 0;
		/*
		 * The contrast without detail goes with this power of the light: photon
		 * noise, less where the noise of the sensor itself counts
		 */
		double floor = 0.5;
		/* The window darkens a frame by this part instead of with the lens */
		double drift = 0;
		/* The window is brighter by this part with the lens far than near */
		double lean = 0;
		/* The noise itself is higher by this part with the lens at the far end */
		double tilt = 0;
		/* The exposure time grows in the first frames of the search, from 40 ms */
		bool ramp = false;
		/* ms */
		double exposure = 20;
		/* Error of the phase scale */
		double scale = 1;
		/*
		 * Tell the autofocus that the lens is always where it was sent, as if
		 * writes had no delay
		 */
		bool unpaired = false;
		/* Every so many frames one without statistics, as seen at 60 fps; 0: none */
		unsigned int lose = 0;
		/* Frames until the filter that was asked for is in the statistics */
		std::optional<unsigned int> filter;
	};

	Rig(const Tuning &tuning, const Setup &setup)
		: s(setup)
	{
		valid = af.init(tuning.photo, tuning.video, tuning.module, tuning.macroDac,
				tuning.infinityDac) &&
			!af.parseTuningData(ValueNode()) &&
			af.configure(lensControls(), { 0, 0, 4032, 2272 });
		restart(false);
	}

	void restart(bool warm, const Size &size = { 2016, 1136 })
	{
		ControlList none(controls::controls);
		af.session(size, s.video, kReadout, s.phase, warm);
		af.start(none);
		writes.clear();
		results.clear();
		pending.reset();
		number = started = 0;
		send(0);
	}

	void send(unsigned int at)
	{
		if (!af.target() || (!s.late && !writes.empty() && writes.rbegin()->second == *af.target()))
			return;
		if (!s.late || writes.empty()) {
			writes[at] = *af.target();
			return;
		}

		const double wait = s.late * (1 + std::uniform_real_distribution<>(0, 0.5)(random));
		const uint64_t now = (number + 1) * period() + (kReadout + wait) * 1000;
		results.emplace(std::max(now, results.empty() ? 0 : results.rbegin()->first),
				*af.target());
	}

	/* us */
	uint64_t period() const { return 1e6 / s.fps; }

	/* The pipeline handler: frame starts and results in the order they come */
	void pipeline(uint64_t until)
	{
		while (true) {
			const uint64_t start = (started + 2) * period();
			const uint64_t now = std::min(start, results.empty() ? start : results.begin()->first);
			if (now > until)
				return;
			if (now == start) {
				started++;
			} else {
				pending = results.begin()->second;
				results.erase(results.begin());
			}
			if (!pending || *pending == writes.rbegin()->second)
				continue;
			auto time = libcamera::camss::lensWriteTime(writes.rbegin()->first, started,
								    (started + 1) * period(), now, period());
			if (time) {
				writes[*time] = *pending;
				pending.reset();
			}
		}
	}

	template<typename T, typename V>
	void set(const Control<T> &control, const V &value)
	{
		ControlList list(controls::controls);
		list.set(control, value);
		af.queueRequest(list);
	}

	/* The lens at \a t ms, an actuator that nears the last write */
	double lensAt(double t) const
	{
		double lens = writes.begin()->second, from = 0;
		int code = writes.begin()->second;
		for (const auto &[at, to] : writes) {
			const double time = at * 1000 / s.fps;
			if (time > t)
				break;
			lens = code + (lens - code) * std::exp(-(time - from) / 10);
			from = time;
			code = to;
		}
		return code + (lens - code) * std::exp(-(t - from) / 10);
	}

	/* Its statistics */
	void picture(unsigned int frame, std::optional<float> other = std::nullopt)
	{
		std::vector<uint8_t> grid(48 * 16 * 16);
		for (unsigned int i = 0; i < 256; i++) {
			/* A texture that shifts when the scene changes */
			const uint32_t level = 1024 + 1000 + 3000 * ((i * 7 + scene * 13) % 11 > 5);
			const uint16_t count = 100;
			for (unsigned int c = 0; c < 4; c++) {
				const uint32_t sum = level * count;
				memcpy(&grid[i * 48 + 4 * c], &sum, 4);
				memcpy(&grid[i * 48 + 16 + 2 * c], &count, 2);
			}
		}
		StockAf::Scene state;
		state.exposure = s.exposure;
		state.light = other.value_or(light);
		state.gyro = gyro;
		state.gravityZ = gravityZ;
		af.picture(frame, frame * 1e9 / s.fps, BgGrid(grid, 400, 16), SignalLevels(), state);
	}

	void frame(double subject)
	{
		if (s.late)
			pipeline((number + 1) * period() + kReadout * 1000);
		const double start = number * 1000 / s.fps;
		/* The picture is the mean of the exposure. */
		double contrast = 0.02;
		position = 0;
		for (int i = 0; i < 8; i++) {
			const double lens = lensAt(start + kReadout / 2 - s.exposure * (i + 0.5) / 8);
			const double e = lens - subject;
			position += lens / 8;
			contrast += 1 / (1 + e * e / (120 * 120.0)) / 8;
		}
		if (s.flat)
			contrast = 0.02;
		contrast *= 1 + s.grain * noise(random) / noise.stddev();
		const bool lost = s.lose && number % s.lose == s.lose - 1;
		if (!lost)
			picture(number);

		/* The write in effect at this frame's start */
		auto write = writes.begin();
		for (auto it = writes.begin(); it != writes.end() && it->first <= number; ++it)
			write = it;
		int code = write->second;
		double age = number - write->first;
		if (s.unpaired) {
			code = *af.target();
			age = 10;
		}
		const double error = position - subject;
		std::optional<unsigned int> setup;
		if (s.filter) {
			/* The filter with more coring gives much smaller numbers. */
			filters.emplace_back(af.setup(), af.precise());
			const auto &used = filters[filters.size() - std::min<size_t>(filters.size(),
										      *s.filter + 1)];
			setup = used.first;
			contrast *= used.second ? 0.5 : 1;
		}
		FocusSums sums{ 1e7 * contrast, 1e4 * contrast, 64 * 60 };
		if (s.dim) {
			const double luma = s.dim *
				(s.drift || s.lean ? 1 + s.drift * number +
							     s.lean * (position - 1447) / 887 :
						     std::exp(-0.17 * (2224 - position) / 800));
			const double e = (position - subject) / 250;
			/* Less noise with more time, as recorded */
			const double raw = 1e7 * std::pow(luma / 27, s.floor) * std::pow(60 / s.exposure, 0.75) *
					   (1 + s.grain * noise(random) / noise.stddev()) *
					   (1 + s.tilt * std::pow((position - 1447) / 887, 4)) *
					   (1 + (s.flat ? 0 : 0.13 * std::sqrt(luma / 27) / (1 + e * e)));
			sums = { raw, raw / luma, 64 * luma };
		}
		af.amplitude(sums, setup);
		if (!lost)
			af.process(number, contrast, code, age);
		if (s.ramp && af.core().state == AfCore::Coarse)
			s.exposure = std::min(s.exposure + 2.5, 60.0);
		if (s.phase)
			af.phase(number, std::lround(-error * s.scale + noise(random)), 900);
		states.push_back(af.state());
		send(number + s.delay);
		number++;
	}

	/* Runs \a frames, returns the codes the commands travelled */
	int run(unsigned int frames, double subject)
	{
		int travel = 0;
		states.clear();
		for (unsigned int i = 0; i < frames; i++) {
			const int before = *af.target();
			frame(subject);
			travel += std::abs(*af.target() - before);
		}
		return travel;
	}

	bool saw(int32_t state) const
	{
		return std::find(states.begin(), states.end(), state) != states.end();
	}

	Setup s;
	bool valid = false;
	StockAf af;
	/* By time in frames */
	std::map<double, int> writes;
	/* What the autofocus asked for, by the time it did, and the last of it not written */
	std::multimap<uint64_t, int> results;
	std::optional<int> pending;
	uint32_t started = 0;
	unsigned int number = 0, scene = 0;
	float light = 300, gyro = NAN, gravityZ = NAN;
	double position = 0;
	std::vector<int32_t> states;
	std::vector<std::pair<unsigned int, bool>> filters;
	std::mt19937 random{ 1 };
	std::normal_distribution<double> noise{ 0, 2 };
};

} /* namespace */

class CamssStockAfTest : public Test
{
	bool ok_ = true;

	void check(bool pass, const std::string &name)
	{
		if (!pass)
			std::cout << "FAIL " << name << std::endl;
		ok_ &= pass;
	}

	void parts()
	{
		google::AfLens lens;
		check(lens.init(560, -200, 0.1f, 0.1f, 300), "lens");
		/* 760 codes and a tenth more at both ends, in 300 steps */
		check(lens.code(299) == 2047 + 276 && lens.code(0) == 2047 - 632, "lens ends");
		check(std::abs(lens.sensitivity() - 300 / 908.0) < 1e-3, "sensitivity");
		bool rising = true, same = true;
		for (int p = 0; p < 300; p++) {
			rising &= !p || lens.code(p) > lens.code(p - 1);
			same &= lens.position(lens.code(p)) == p;
		}
		check(rising && same, "positions and codes");
		check(!lens.init(5, 5, 0, 0, 300) && !lens.init(0, 9, 0, 0, 300) &&
			      !lens.init(560, -200, 0, 0, 401), "lens limits");

		AfTuning t;
		check(t.parse(synthetic::afTuning(false)), "tuning");
		std::vector<uint8_t> other = synthetic::afTuning(false);
		other.pop_back();
		check(!t.parse(other), "size of the tuning");
		other = synthetic::afTuning(false);
		other[0x2304] = 1;
		check(!t.parse(other), "a rule that is not implemented");

		check(AfCore::window(t, {}, 2016, 1136, false) == std::array<int, 4>{ 806, 454, 402, 226 },
		      "default window");

		/* Frame 7 started at 1000, 33 long, the last lens write was before or in it. */
		using libcamera::camss::lensWriteTime;
		check(lensWriteTime(6.9, 7, 1000, 1011, 33) == 7 + 11 / 33.0, "lens write at once");
		check(!lensWriteTime(7, 7, 1000, 1011, 33) && !lensWriteTime(7.4, 7, 1000, 1030, 33),
		      "second lens write in a frame");
		/* The start of frame 8 comes late: frame 8 has to know of this one, 9 of the next. */
		const double late = lensWriteTime(5, 7, 1000, 1034, 33).value_or(0);
		check(late > 7.9 && late < 8 && lensWriteTime(late, 8, 1033, 1035, 33) == 8 + 2 / 33.0,
		      "lens write, late event");
		check(lensWriteTime(0, 7, 0, 1011, 33) == 7 && lensWriteTime(0, 7, 1000, 1011, 0) == 7 &&
			      lensWriteTime(0, 7, 1000, 999, 33) == 7, "lens write without the time");
		/* As the stock library places them, but for the corner, where its window jumps away */
		check(AfCore::window(t, { AfCore::Touch, 1800, 900, 116, 136 }, 2016, 1136, false) ==
			      std::array<int, 4>{ 1808, 918, 100, 100 }, "tap window");
		check(AfCore::window(t, { AfCore::Touch, 1936, 1000, 80, 136 }, 2016, 1136, false) ==
			      std::array<int, 4>{ 1914, 1002, 100, 100 }, "tap window at the edges");
		check(AfCore::window(t, { AfCore::Touch, 300, 200, 1210, 600 }, 2016, 1136, true) ==
			      std::array<int, 4>{ 300, 400, 1210, 200 }, "wide tap window");
		check(AfCore::window(t, { AfCore::Touch, 0, 0, 80, 80 }, 2016, 1136, false) ==
			      std::array<int, 4>{ 0, 0, 100, 100 }, "tap window in the corner");

		AfCore::Grid a{}, b{}, flat{};
		for (unsigned int i = 0; i < a.size(); i++) {
			a[i] = 100 + 50 * (i % 2);
			b[i] = 100 + 50 * ((i + 1) % 2);
			flat[i] = 100;
		}
		check(AfCore::match(t, {}, 2016, 1136, a, a) > 0.999f, "same picture");
		check(AfCore::match(t, {}, 2016, 1136, b, a) < 0.001f, "other picture");
		check(AfCore::match(t, {}, 2016, 1136, flat, a) > 0.999f, "flat picture");
	}

	/* The best sample beside a turn of the lens: both neighbours are on one side. */
	void turnedPeak()
	{
		AfCore core;
		check(core.init(synthetic::afTuning(false), synthetic::afTuning(true)), "core");
		AfCore::Input in;
		in.width = 2016;
		in.delay = 1;
		in.position = 200;
		in.sensitivity = 0.33;
		in.focal = 4;
		in.light = 300;
		in.afLuma = 60;
		in.gyro = 0.05;
		AfCore::Output out;
		auto run = [&](std::optional<int> seen, double contrast) {
			in.seen = seen;
			in.contrastNorm = 1e6 * contrast;
			in.contrastRaw = 1e3 * contrast;
			out = core.process(in);
			in.position = out.position;
		};
		for (int i = 0; i < 60 && out.state != AfCore::Coarse; i++)
			run({}, 100);
		run(200, 100);
		run(206, 150);
		run(202, 118);
		/* Nothing better anywhere else */
		for (int i = 0; i < 60 && out.state == AfCore::Coarse; i++)
			run(out.position, 110 - 0.3 * std::abs(out.position - 206));
		check(out.state == AfCore::Fine && std::abs(out.position - 206) <= 12,
		      "peak beside a turn at " + std::to_string(out.position));
	}

	void loop(const Tuning &t, const std::string &name)
	{
		for (bool video : { false, true }) {
			for (double fps : { 30.0, 60.0 }) {
				for (unsigned int delay : { 1, 2, 3 }) {
					for (double exposure : { 2.0, 16.0, 33.0 }) {
						for (double scale : { 0.9, 1.0, 1.1 }) {
							if (exposure > 1000 / fps)
								continue;
							Rig::Setup s;
							s.video = video;
							s.fps = fps;
							s.delay = delay;
							s.exposure = exposure;
							s.scale = scale;
							follow(t, s, name);
						}
					}
				}
			}
		}

		/* Written at once, as the pipeline handler does it, not at a frame start */
		for (bool video : { false, true }) {
			for (double exposure : { 2.0, 16.0, 33.0, 66.0 }) {
				Rig::Setup s;
				s.video = video;
				s.fps = exposure > 33 ? 15 : 30;
				s.delay = 0;
				s.late = 40;
				s.exposure = exposure;
				follow(t, s, name);
			}
		}

		/* What the pairing is for: without it the lens swings around the focus. */
		Rig::Setup s;
		s.video = false;
		s.delay = 3;
		Rig good(t, s);
		s.unpaired = true;
		Rig bad(t, s);
		good.run(60, 2000);
		bad.run(60, 2000);
		const int paired = good.run(120, 1750), unpaired = bad.run(120, 1750);
		std::cout << name << ": travel for a step of 250 codes " << paired
			  << ", without pairing " << unpaired << std::endl;
		check(paired < 330 && unpaired > 1.5 * paired, name + ": pairing");

		s.unpaired = false;
		s.lose = 6;
		Rig gaps(t, s);
		gaps.run(60, 2000);
		const int gappy = gaps.run(120, 1750);
		check(std::abs(gaps.position - 1750) < 45 && gappy < 330,
		      name + ": statistics missing, travel " + std::to_string(gappy));

		for (bool video : { false, true })
			contrast(t, video, name);
		scans(t, name);
		filters(t, name);
		windows(t, name);
		firstWindow(t, name);
		commands(t, name);
		stops(t, name);
		order(t, name);
		taps(t, name);
		handOver(t, name);
		for (bool video : { false, true })
			turns(t, video, name);
		sky(t, name);
	}

	/*
	 * No contrast anywhere: a camera that looks up looks at the sky and focuses
	 * far, any other takes the best place there was. What has a peak, or what
	 * the gravity is not known for, does not change. In photo mode: in video
	 * stock's lens stops one step from the end of the scan either way.
	 */
	void sky(const Tuning &t, const std::string &name)
	{
		AfTuning tuning;
		check(tuning.parse(t.photo), name + ": tuning");
		auto end = [&](float gravityZ, bool flat) {
			Rig::Setup s;
			s.video = false;
			s.phase = false;
			Rig rig(t, s);
			rig.gravityZ = gravityZ;
			rig.run(200, 1900);
			rig.s.flat = flat;
			rig.scene++;
			rig.run(200, 1700);
			check(rig.saw(controls::AfStateScanning) &&
				      rig.af.state() == (flat ? controls::AfStateFailed
							      : controls::AfStateFocused),
			      name + ": a scan with gravity " + std::to_string(gravityZ));
			return rig.af.core().position;
		};
		const int far = tuning.hyperfocalPos, unknown = end(NAN, true);
		const int up = end(-9.8f, true), tilted = end(-2.5f, true);
		const int level = end(-2.4f, true), down = end(9.8f, true);
		check(up == far && tilted == far && unknown != far && level == unknown &&
			      down == unknown && end(-9.8f, false) == end(NAN, false),
		      name + ": sky " + std::to_string(up) + " " + std::to_string(tilted) + " " +
			      std::to_string(level) + " " + std::to_string(down) + ", unknown " +
			      std::to_string(unknown) + ", hyperfocal " + std::to_string(far));
	}

	/* The phone turns to something else that looks the same to the picture statistics */
	void turns(const Tuning &t, bool video, const std::string &name)
	{
		Rig::Setup s;
		s.video = video;
		s.phase = false;
		Rig rig(t, s);
		rig.gyro = 0.02f;
		rig.run(120, 1900);
		const unsigned int first = rig.af.scans();
		const int changes = rig.af.sceneChanges();
		const bool rest = !rig.run(200, 1900) && rig.af.scans() == first &&
				  rig.af.sceneChanges() == changes;

		/* A knock of two frames is no turn. */
		rig.gyro = 2;
		rig.run(2, 1900);
		rig.gyro = 0.02f;
		const bool knock = !rig.run(60, 1900) && rig.af.scans() == first;

		/* The change is known at once, the search waits for the end of the turn. */
		rig.gyro = 2;
		const bool turn = !rig.run(30, 1700) && rig.af.scans() == first &&
				  rig.af.sceneChanges() > changes;
		rig.gyro = 0.02f;
		rig.run(120, 1700);
		check(rest && knock && turn && rig.af.scans() == first + 1 &&
			      rig.af.state() == controls::AfStateFocused &&
			      std::abs(rig.position - 1700) < 60 &&
			      std::string(rig.af.reason()) == "motion",
		      name + (video ? ": turns, video " : ": turns, photo ") + std::to_string(rest) +
			      std::to_string(knock) + std::to_string(turn) + " scans " +
			      std::to_string(rig.af.scans() - first) + " " + rig.af.reason());
	}

	/* The lens of one session, taken over by another that must not search */
	void handOver(const Tuning &t, const std::string &name)
	{
		Rig::Setup s;
		s.video = false;
		Rig preview(t, s);
		ControlInfoMap::Map offered;
		preview.af.controls(&offered);
		const ControlInfo &range = offered[&controls::LensPosition];
		bool same = true;
		for (int subject : { 1500, 1700, 2000, 2200 }) {
			preview.run(90, subject);
			const float lens = *preview.af.lensPosition();
			same &= lens >= range.min().get<float>() && lens <= range.max().get<float>();

			Rig shot(t, s);
			ControlList start(controls::controls);
			start.set(controls::AfMode, controls::AfModeManual);
			start.set(controls::LensPosition, lens);
			shot.af.session({ 4032, 2272 }, false, 9.0, true, false);
			shot.af.start(start);
			same &= shot.af.target() == preview.af.target() && *shot.af.lensPosition() == lens;
			/* Whatever the picture does */
			shot.send(0);
			same &= !shot.run(30, subject) && !shot.run(60, 1800) &&
				shot.af.state() == controls::AfStateIdle;
		}
		check(same, name + ": manual lens position");

		/* Nonsense stays inside the range, and NaN does nothing. */
		preview.set(controls::AfMode, controls::AfModeManual);
		for (float lens : { -1e9f, 1e9f, 0.0f, 228.3f, INFINITY }) {
			preview.set(controls::LensPosition, lens);
			same &= *preview.af.lensPosition() >= range.min().get<float>() - 1e-3f &&
				*preview.af.lensPosition() <= range.max().get<float>() + 1e-3f;
		}
		const auto before = preview.af.target();
		preview.set(controls::LensPosition, NAN);
		check(same && preview.af.target() == before, name + ": lens position out of range");

		preview.set(controls::AfMode, controls::AfModeContinuous);
		preview.set(controls::LensPosition, 5.0f);
		check(preview.af.target() == before, name + ": lens position in continuous mode");
		preview.run(150, 2000);
		check(std::abs(preview.position - 2000) < 45, name + ": back to continuous");
	}

	/* A scan that is cancelled, paused, asked for again or never gets its data */
	void stops(const Tuning &t, const std::string &name)
	{
		Rig::Setup s;
		s.phase = false;
		for (unsigned int wait : { 0, 1, 2, 3, 6, 12 }) {
			const std::string id = name + ", " + std::to_string(wait) + " frames after the trigger: ";
			auto triggered = [&]() {
				auto rig = std::make_unique<Rig>(t, s);
				rig->run(200, 2000);
				rig->set(controls::AfMode, controls::AfModeAuto);
				rig->run(20, 2000);
				rig->set(controls::AfTrigger, controls::AfTriggerStart);
				rig->run(wait, 1700);
				return rig;
			};

			auto rig = triggered();
			rig->set(controls::AfTrigger, controls::AfTriggerCancel);
			int travel = rig->run(20, 1700);
			check(travel < 120 && !rig->run(100, 1700) &&
				      rig->af.state() == controls::AfStateIdle,
			      id + "cancelled, travel " + std::to_string(travel));

			/* Both before the core sees either */
			rig = triggered();
			rig->set(controls::AfTrigger, controls::AfTriggerCancel);
			rig->set(controls::AfTrigger, controls::AfTriggerStart);
			rig->run(250, 1700);
			check(rig->af.state() == controls::AfStateFocused &&
				      std::abs(rig->position - 1700) < 50,
			      id + "again, at " + std::to_string(rig->position));

			/* The result stands, whatever the picture does. */
			rig->scene++;
			check(!rig->run(60, 1900) && rig->af.state() == controls::AfStateFocused,
			      id + "keeps its result");

			/* Its statistics stop. */
			rig = triggered();
			const auto now = Af::Clock::now();
			check(!rig->af.expire(now) && rig->af.state() == controls::AfStateScanning &&
				      rig->af.expire(now + std::chrono::seconds(11)) &&
				      rig->af.state() == controls::AfStateFailed &&
				      !rig->af.expire(now + std::chrono::seconds(22)),
			      id + "overdue");
			rig->set(controls::AfTrigger, controls::AfTriggerStart);
			rig->run(250, 1700);
			check(rig->af.state() == controls::AfStateFocused, id + "after an overdue one");
		}

		/* In focus already: this has to end too. */
		s.phase = true;
		Rig still(t, s);
		still.run(150, 2000);
		still.set(controls::AfMode, controls::AfModeAuto);
		still.run(10, 2000);
		still.set(controls::AfTrigger, controls::AfTriggerStart);
		still.run(60, 2000);
		check(still.af.state() == controls::AfStateFocused, name + ": trigger in focus");

		s.phase = false;
		for (bool now : { true, false }) {
			const std::string id = name + (now ? ", immediate" : ", deferred") + " pause: ";
			Rig rig(t, s);
			rig.run(200, 2000);
			rig.scene++;
			for (int i = 0; i < 30 && rig.af.state() != controls::AfStateScanning; i++)
				rig.run(1, 1700);
			rig.run(10, 1700);
			check(rig.af.state() == controls::AfStateScanning, id + "scanning");
			rig.set(controls::AfPause, now ? controls::AfPauseImmediate
						       : controls::AfPauseDeferred);
			check((rig.af.state() == controls::AfStateScanning) == !now, id + "state");
			const int travel = rig.run(200, 1700);
			check(now ? travel < 60 : std::abs(rig.position - 1700) < 50,
			      id + "travel " + std::to_string(travel));
			check(rig.af.state() != controls::AfStateScanning && !rig.run(60, 1800), id + "holds");
			rig.set(controls::AfPause, controls::AfPauseResume);
			rig.scene++;
			rig.run(200, 1800);
			check(std::abs(rig.position - 1800) < 50,
			      id + "released, at " + std::to_string(rig.position));
		}
	}

	/* What belongs to one frame stays together, whatever comes in between. */
	void order(const Tuning &t, const std::string &name)
	{
		Rig rig(t, {});
		rig.run(150, 2000);
		const unsigned int n = rig.number;
		const int code = *rig.af.target();
		const int light = rig.af.core().lightLevel;
		rig.picture(n);
		/* Levels 1000 and 4000 over black, in 8 bit */
		const auto luma = rig.af.luma();
		check(luma && luma->first > 16.6 && luma->first < 66.4 && luma->second == rig.s.exposure,
		      name + ": luma of the focus window and its exposure");
		rig.af.process(n, 1, code, 20);
		rig.picture(n + 1, 460);
		rig.af.process(n + 1, 1, code, 21);
		rig.af.phase(n, 0, 900);
		check(rig.af.frame() == n, name + ": phase of the frame before");
		check(rig.af.core().lightLevel == light, name + ": light of the frame after");
		rig.af.phase(n, 0, 900);
		check(rig.af.frame() == n, name + ": phase twice");
		rig.af.phase(n + 1, 0, 900);
		check(rig.af.frame() == n + 1 && rig.af.core().lightLevel > light,
		      name + ": the next frame");

		/* A tap at the bottom of the photo preview, then a video */
		Rig tap(t, {});
		tap.restart(false, { 2016, 1512 });
		const Rectangle window(1800, 1900, 300, 300);
		tap.set(controls::AfWindows, Span<const Rectangle>(&window, 1));
		tap.set(controls::AfMetering, controls::AfMeteringWindows);
		tap.run(150, 2000);
		tap.restart(true);
		const Rectangle now = tap.af.window();
		check(now.y + static_cast<int>(now.height) <= 1136 && now.width > 200,
		      name + ": window after a mode change " + now.toString());

		/* Another autofocus takes over the mode and the lens. */
		Rig first(t, {});
		first.run(150, 1800);
		first.set(controls::AfMode, controls::AfModeAuto);
		Rig next(t, {});
		next.run(100, 2300);
		next.af.resume(first.af);
		next.restart(true);
		check(next.af.mode() == controls::AfModeAuto &&
			      std::abs(*next.af.target() - *first.af.target()) <= 4,
		      name + ": taken over at " + std::to_string(*next.af.target()));
	}

	/* The contrast of a tap, measured where the pipeline does: in the PIX output */
	void taps(const Tuning &t, const std::string &name)
	{
		struct Mode {
			Rectangle crop;
			Size sensor, output;
		};
		/* The photo view with full size raw frames, without them, 4K, 1080p, 120 fps */
		for (const auto &[crop, sensor, output] :
		     { Mode{ { 0, 0, 4032, 3024 }, { 4032, 3024 }, { 2016, 1512 } },
		       Mode{ { 0, 0, 4032, 3024 }, { 2016, 1512 }, { 2016, 1512 } },
		       Mode{ { 0, 376, 4032, 2272 }, { 4032, 2272 }, { 4032, 2272 } },
		       Mode{ { 0, 376, 4032, 2272 }, { 2016, 1136 }, { 2016, 1136 } } }) {
			std::vector<uint8_t> luma(output.width * output.height);
			uint32_t noise = 17;
			for (uint8_t &pixel : luma) {
				noise = 1664525 * noise + 1013904223;
				pixel = 50 + (noise >> 25);
			}

			/* The middle, and by the edges, as the app sends them */
			for (const auto &[x, y] : { std::pair{ 1904, 1400 }, { 0, 376 }, { 3810, 2424 },
						    { 3810, 376 } }) {
				Rig::Setup setup;
				setup.video = crop.y;
				Rig rig(t, setup);
				rig.af.configure(lensControls(), crop);
				rig.restart(false, sensor);
				const Rectangle window(x, y, 220, 220);
				rig.set(controls::AfWindows, Span<const Rectangle>(&window, 1));
				rig.set(controls::AfMetering, controls::AfMeteringWindows);
				rig.run(5, 2000);
				const Rectangle roi = libcamera::camss::rescaled(rig.af.window(),
										 Rectangle(sensor), output);
				const std::string id = name + ": tap at " + window.toString() + " in " +
						       sensor.toString() + " to " + output.toString() +
						       ", " + roi.toString();
				const Point centre = rig.af.region().mapped(output).center();
				const Rectangle middle(centre.x, centre.y, 1, 1);
				check(roi.boundedTo(middle) == middle && roi.boundedTo(Rectangle(output)) == roi &&
					      roi.width == roi.height && roi.width < output.width / 8, id);
				check(libcamera::camss::focusMeasure(luma, output, output.width, roi) > 0,
				      id + ": contrast");
			}
		}
	}

	void follow(const Tuning &t, const Rig::Setup &s, const std::string &name)
	{
		const std::string id = name + (s.video ? ", video " : ", photo ") +
				       std::to_string(int(s.fps)) + " fps, delay " +
				       std::to_string(s.delay) + ", exposure " +
				       std::to_string(int(s.exposure)) + ", scale " +
				       std::to_string(s.scale).substr(0, 3);
		Rig rig(t, s);
		check(rig.valid, id + ": setup");
		if (!rig.valid)
			return;
		rig.run(s.fps * 2, 2000);
		check(std::abs(rig.position - 2000) < 40, id + ": start at " + std::to_string(rig.position));

		int travel = rig.run(s.fps * 1.5, 1750);
		/* A phase scale of 1.1 runs past the focus before the picture shows it. */
		check(std::abs(rig.position - 1750) < 45 && travel < 250 * 2,
		      id + ": closer, at " + std::to_string(rig.position) + ", travel " + std::to_string(travel));
		check(rig.af.state() == controls::AfStateFocused, id + ": focused");
		travel = rig.run(s.fps * 5, 1750);
		/* At most one small correction of a stop at the edge of the dead band */
		check(travel <= 40, id + ": holds, travel " + std::to_string(travel));
	}

	void contrast(const Tuning &t, bool video, const std::string &name)
	{
		const std::string id = name + (video ? ", video" : ", photo") + " contrast";
		Rig::Setup s;
		s.phase = false;
		s.video = video;
		Rig rig(t, s);
		rig.run(200, 1900);
		std::cout << id << ": lens at " << std::lround(rig.position) << " for 1900" << std::endl;
		check(std::abs(rig.position - 1900) < 50, id + ": peak at " + std::to_string(rig.position));
		check(rig.af.state() == controls::AfStateFocused, id + ": focused");
		check(!rig.run(150, 1900), id + ": holds");
		/* It takes a change of the picture to look again. */
		rig.scene = 1;
		rig.run(200, 1700);
		check(rig.saw(controls::AfStateScanning) && std::abs(rig.position - 1700) < 50,
		      id + ": again, at " + std::to_string(rig.position));
	}

	/*
	 * A contrast scan moves the lens with every frame, and finds the focus
	 * although the picture shows each place a frame or two later.
	 */
	void scans(const Tuning &t, const std::string &name)
	{
		struct Mode {
			const char *name;
			bool video;
			double fps, exposure, late;
		};
		for (const Mode &mode : { Mode{ "dim photo", false, 15, 66, 40 },
					  Mode{ "photo", false, 30, 10, 40 },
					  Mode{ "dim video", true, 30, 33, 40 },
					  Mode{ "60 fps", true, 60, 16, 30 } }) {
			Rig::Setup s;
			s.phase = false;
			s.video = mode.video;
			s.fps = mode.fps;
			s.exposure = mode.exposure;
			s.late = mode.late;
			s.grain = 0.006;
			s.filter = 2;

			std::vector<double> errors;
			unsigned int frames = 0, moves = 0, fine = 0, fineMoves = 0, focused = 0;
			for (unsigned int seed = 0; seed < 60; seed++) {
				Rig rig(t, s);
				rig.random.seed(seed);
				std::uniform_real_distribution<> place(1550, 2250);
				rig.run(250, place(rig.random));
				rig.scene++;
				const double subject = place(rig.random);
				/* The last writes before the coarse scan, in it and in the fine one */
				std::array<double, 3> last{};
				for (int i = 0; i < 250; i++) {
					rig.frame(subject);
					const AfCore::State state = rig.af.core().state;
					last[state == AfCore::Coarse ? 1 : state == AfCore::Fine ? 2 :
					     last[1] ? 2 : 0] = rig.writes.rbegin()->first;
				}
				auto first = rig.writes.upper_bound(last[0]);
				auto middle = rig.writes.find(last[1]), end = rig.writes.find(last[2]);
				moves += std::distance(first, middle);
				frames += std::floor(middle->first) - std::floor(first->first);
				fineMoves += std::distance(middle, end);
				fine += std::floor(end->first) - std::floor(middle->first);
				focused += rig.af.state() == controls::AfStateFocused;
				errors.push_back(std::abs(*rig.af.target() - subject));
			}
			std::sort(errors.begin(), errors.end());
			const double half = errors[30], most = errors[54], worst = errors.back();
			const std::string id = name + ", scans, " + mode.name + ": " +
					       std::to_string(moves) + " steps in " +
					       std::to_string(frames) + " frames, " +
					       std::to_string(fineMoves) + " fine in " +
					       std::to_string(fine) + ", off by " +
					       std::to_string(std::lround(half)) + ", 9 of 10 below " +
					       std::to_string(std::lround(most)) + ", worst " +
					       std::to_string(std::lround(worst));
			std::cout << id << std::endl;
			/* A fine step of a dim photo takes two frames, the first ones less. */
			check(focused == errors.size() && moves > 300 && frames < moves * 1.2 &&
				      (mode.fps > 15 || fine < fineMoves * 1.9) &&
				      most < 25 && worst < 60, id);
		}
	}

	/* A fine scan has its own filter, whatever the time to change it. */
	void filters(const Tuning &t, const std::string &name)
	{
		for (bool video : { false, true }) {
			for (double fps : { 30.0, 60.0 }) {
				for (unsigned int late : { 1, 3, 6 }) {
					const std::string id = name + (video ? ", video" : ", photo") +
						", filter after " + std::to_string(late) + " at " +
						std::to_string(static_cast<int>(fps)) + ": ";
					Rig::Setup s;
					s.phase = false;
					s.video = video;
					s.fps = fps;
					s.exposure = 10;
					s.filter = late;
					Rig rig(t, s);
					check(rig.af.precise(), id + "starts precise");
					rig.run(400, 1900);
					const auto &f = rig.filters;
					auto is = [](bool precise) {
						return [precise](const auto &used) { return used.second == precise; };
					};
					auto coarse = std::find_if(f.begin(), f.end(), is(false));
					check(coarse != f.end() && std::find_if(coarse, f.end(), is(true)) != f.end(),
					      id + "coarse, then precise");
					check(f.back().second && std::abs(rig.position - 1900) < 50 &&
						      rig.af.state() == controls::AfStateFocused,
					      id + "at " + std::to_string(rig.position));
					rig.scene++;
					rig.run(400, 1700);
					check(std::abs(rig.position - 1700) < 50,
					      id + "again, at " + std::to_string(rig.position));
				}
			}
		}
	}

	/*
	 * The window for bright and for weak light and the one of a tap, each a new
	 * setup. It changes with a scan, not with the light (0x134b90).
	 */
	void windows(const Tuning &t, const std::string &name)
	{
		AfTuning tuning;
		check(tuning.parse(t.photo), name + ": tuning");
		Rig::Setup s;
		s.video = false;
		s.phase = false;
		s.filter = 3;
		Rig rig(t, s);
		rig.af.followWindow(true);
		rig.restart(false);
		auto is = [&](float w, float h, unsigned int type) {
			const Rectangle window = rig.af.window();
			return window.width == (static_cast<unsigned int>(w) & ~1u) &&
			       window.height == (static_cast<unsigned int>(h) & ~1u) &&
			       rig.af.windowType() == type;
		};
		auto scan = [&](double subject) {
			rig.scene++;
			rig.run(200, subject);
			return std::abs(rig.position - subject) < 50;
		};
		const float w = 2016, h = 1136;
		check(scan(1900) && is(w * tuning.roiW, h * tuning.roiH, 0),
		      name + ": window in bright light");

		unsigned int setup = rig.af.setup();
		rig.light = 450;
		rig.run(60, 1900);
		check(is(w * tuning.roiW, h * tuning.roiH, 0) && rig.af.setup() == setup,
		      name + ": window without a scan");
		check(scan(1700) && is(w * tuning.roiOther[0], h * tuning.roiOther[1], 1) &&
			      rig.af.setup() != setup,
		      name + ": window in weak light");

		setup = rig.af.setup();
		const Rectangle tap(600, 500, 400, 400);
		rig.set(controls::AfWindows, Span<const Rectangle>(&tap, 1));
		rig.set(controls::AfMetering, controls::AfMeteringWindows);
		check(scan(1850) && is(w * tuning.roiOther[8], w * tuning.roiOther[8], 4) &&
			      rig.af.setup() != setup,
		      name + ": window of a tap");

		/* Before the first frame */
		rig.restart(false);
		setup = rig.af.setup();
		rig.set(controls::AfWindows, Span<const Rectangle>(&tap, 1));
		rig.set(controls::AfMetering, controls::AfMeteringWindows);
		check(rig.af.windowType() == 4 && rig.af.setup() != setup,
		      name + ": window of an early tap");
	}

	/*
	 * The first session of a camera in the dark: the core takes its region while the
	 * exposure still grows, and has to search with the window for weak light.
	 */
	void firstWindow(const Tuning &t, const std::string &name)
	{
		Rig::Setup s;
		s.video = false;
		s.phase = false;
		s.fps = 16.7;
		s.exposure = 60;
		s.grain = 0.0045;
		s.dim = 27;
		s.filter = 3;
		/* Whenever it gets dark before the search begins */
		for (int before = 0; before < 20; before++) {
			Rig rig(t, s);
			rig.af.followWindow(true);
			rig.restart(false);
			rig.run(before, 2030);
			if (rig.af.core().state == AfCore::Coarse)
				break;
			rig.light = 430;
			const std::string id = name + ": dark after " + std::to_string(before) + " frames";
			for (int i = 0; i < 20 && rig.af.core().state != AfCore::Coarse; i++)
				rig.run(1, 2030);
			check(rig.af.core().state == AfCore::Coarse && rig.af.windowType() == 1,
			      id + ", window");
			rig.run(70, 2030);
			check(rig.af.state() == controls::AfStateFocused &&
				      std::abs(rig.position - 2030) <= 45,
			      id + ", ends at " + std::to_string(rig.position));
		}
	}

	void commands(const Tuning &t, const std::string &name)
	{
		for (bool phase : { true, false }) {
			const std::string id = name + (phase ? ", phase: " : ", contrast: ");
			Rig::Setup s;
			s.phase = phase;
			Rig rig(t, s);
			rig.run(150, 2000);

			/* Auto holds until the trigger, scans once and holds again. */
			rig.set(controls::AfMode, controls::AfModeAuto);
			rig.scene++;
			check(!rig.run(60, 1800), id + "auto holds");
			const Rectangle window(600, 500, 300, 300);
			rig.set(controls::AfWindows, Span<const Rectangle>(&window, 1));
			rig.set(controls::AfMetering, controls::AfMeteringWindows);
			rig.set(controls::AfTrigger, controls::AfTriggerStart);
			check(rig.af.state() == controls::AfStateScanning, id + "searching at once");
			rig.run(200, 1800);
			check(rig.af.state() == controls::AfStateFocused &&
				      std::abs(rig.position - 1800) < 50,
			      id + "tap, at " + std::to_string(rig.position));
			rig.scene++;
			check(!rig.run(90, 2050), id + "holds after the tap");

			/* Back to continuous */
			rig.set(controls::AfMode, controls::AfModeContinuous);
			rig.set(controls::AfMetering, controls::AfMeteringAuto);
			rig.run(200, 2050);
			check(std::abs(rig.position - 2050) < 50,
			      id + "continuous again, at " + std::to_string(rig.position));

			/* The lock */
			rig.set(controls::AfPause, controls::AfPauseImmediate);
			rig.scene++;
			check(!rig.run(90, 1850), id + "locked");
			rig.set(controls::AfPause, controls::AfPauseResume);
			rig.scene++;
			rig.run(200, 1850);
			check(std::abs(rig.position - 1850) < 50,
			      id + "released, at " + std::to_string(rig.position));

			/* A photo right after the preview takes its focus. */
			const int code = *rig.af.target();
			rig.restart(true);
			check(*rig.af.target() == code && !rig.run(30, 1850), id + "short stop");

			/* A new session scans from there, one of another process too. */
			rig.restart(false);
			check(*rig.af.target() == code, id + "lens left by the last session");
			rig.af.setTarget(1700);
			rig.restart(false);
			check(std::abs(*rig.af.target() - 1700) <= 1 && rig.run(200, 1850) &&
			      std::abs(rig.position - 1850) < 50, id + "lens left by another process");
		}
	}

	/* Starts in a room at dusk, from everywhere, and a sky without anything */
	/* \a least: the share of the starts that has to end right */
	void dim(const Tuning &tuning, bool video, double luma, float light, bool ramp, double least,
		 const std::string &id, double floor = 0.5, double grain = 0.0045,
		 double drift = 0, double lean = 0, double tilt = 0)
	{
		Rig::Setup setup;
		setup.video = video;
		setup.phase = false;
		setup.fps = 16.7;
		setup.exposure = ramp ? 40 : 60;
		setup.grain = grain;
		setup.dim = luma;
		setup.floor = floor;
		setup.drift = drift;
		setup.lean = lean;
		setup.tilt = tilt;
		setup.ramp = ramp;
		Rig::Setup nothing = setup;
		nothing.flat = true;
		AfTuning numbers;
		check(numbers.parse(video ? tuning.video : tuning.photo), id + ", dim: tuning");

		int right = 0, sky = 0, starts = 0;
		for (unsigned int seed = 1; seed <= 10; seed++) {
			for (int from : { 1500, 1850, 1995, 2060, 2224 }) {
				for (double subject : { 1850.0, 2030.0, 2160.0 }) {
					Rig rig(tuning, setup);
					rig.light = light;
					rig.random.seed(seed);
					rig.gravityZ = -9.8;
					rig.af.setTarget(from);
					rig.restart(false);
					rig.run(70, subject);
					right += rig.af.state() == controls::AfStateFocused &&
						 std::abs(rig.position - subject) <= 45;
					starts++;
				}
				Rig rig(tuning, nothing);
				rig.light = light;
				rig.random.seed(seed);
				/* Every other one held level, at a wall or a dark street */
				rig.gravityZ = seed % 2 ? -9.8 : 0;
				rig.af.setTarget(from);
				rig.restart(false);
				rig.run(70, 0);
				sky += rig.af.state() == controls::AfStateFailed &&
				       rig.af.core().position == numbers.hyperfocalPos;
			}
		}
		std::cout << id << ": dim, " << right << " of " << starts << " starts right, "
			  << sky << " of " << starts / 3 << " skies" << std::endl;
		check(right >= least * starts, id + ", dim: " + std::to_string(right));
		check(sky >= 0.9 * starts / 3, id + ", sky in the dim: " + std::to_string(sky));
	}

	void dims(const Tuning &tuning, const std::string &id)
	{
		dim(tuning, false, 27, 430, false, 0.95, id + ", photo");
		dim(tuning, true, 27, 430, false, 0.95, id + ", video");
		dim(tuning, false, 27, 430, true, 0.95, id + ", longer time in the search");
		/* The subject adds less there. */
		dim(tuning, false, 11, 530, false, 0.9, id + ", darkest level");
		/* Over the root of the light, the noise of the sensor rises towards near. */
		dim(tuning, false, 11, 530, false, 0.9, id + ", darkest level, noise of the sensor", 0);
		dim(tuning, false, 11, 530, false, 0.65, id + ", darkest level, more noise", 0.5, 0.011);
		/* A lens on a table: 1.1 % a frame, 2.9 % in the small window, drifting light */
		dim(tuning, false, 11, 530, false, 0.75, id + ", nearly black", 1, 0.012, 0.0025);
		dim(tuning, false, 11, 530, false, 0, id + ", black, small window", 1, 0.03, -0.0025);
		dim(tuning, true, 11, 530, false, 0, id + ", nearly black, video", 1, 0.02, 0.0025);
		/* As recorded: brighter with time, some also with the lens far, the noise even more */
		dim(tuning, false, 11, 530, false, 0.75, id + ", black, getting brighter", 1.5, 0.012, 0.0027,
		    0.05);
		/* As recorded in the light of a screen: a rise towards far without a top */
		dim(tuning, false, 11, 530, false, 0, id + ", black, open rise", 1, 0.012, 0, 0, 0.07);
		dim(tuning, true, 11, 530, false, 0, id + ", black, open rise, video", 1, 0.012, 0, 0, 0.07);
	}

	int run() override
	{
		parts();
		turnedPeak();
		loop(madeUp(), "made up");
		dims(madeUp(), "made up");
		if (const char *path = getenv("CAMSS_AF_TUNING")) {
			auto tuning = stock(path);
			check(tuning.has_value(), "stock tuning");
			if (tuning) {
				loop(*tuning, "stock");
				dims(*tuning, "stock");
			}
		}
		return ok_ ? TestPass : TestFail;
	}
};

TEST_REGISTER(CamssStockAfTest)
