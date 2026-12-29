/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Self-check of the PDAF calibration reader and the defocus conversion with
 * a synthetic dump, and of the PD core port with synthetic frames. With
 * the owner's rear dump as argument (or in CAMSS_PDAF_EEPROM) it also checks
 * the real layout; values are not printed.
 *
 * With private vectors of the stock core it replays them: CAMSS_PDAF_VECTORS is a
 * directory with the frames, cases.txt, results.txt, dcc.txt and lens.txt (the
 * lens codes of the core's infinity and macro), CAMSS_AF_TUNING the private table.
 */

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <iterator>
#include <map>
#include <sstream>
#include <stdint.h>
#include <string>
#include <vector>

#include "google_blob.h"
#include "google_pdaf.h"

using namespace libcamera::ipa::camss::google;

namespace {

int failures = 0;

/* The PD frames of the four modes */
constexpr PdafLayout kFull{ 4032, 756 }, kFullWide{ 4032, 568 };
constexpr PdafLayout kBinned{ 2016, 378 }, kBinnedWide{ 2016, 284 };

void check(bool ok, const char *what)
{
	if (!ok) {
		std::cerr << "FAIL: " << what << std::endl;
		failures++;
	}
}

/* Builds a dump in bus order from fields given in the stock (swapped) order */
class Dump
{
public:
	Dump() : s_(kPdafEepromSize, 0) {}

	void put16(unsigned int offset, int value)
	{
		s_[offset] = (value >> 8) & 0xff;
		s_[offset + 1] = value & 0xff;
	}

	void sum(unsigned int start, unsigned int end)
	{
		unsigned int total = 0;
		for (unsigned int i = start; i < end; i++)
			total += s_[i];
		put16(end, total & 0xffff);
	}

	std::vector<uint8_t> bus() const
	{
		std::vector<uint8_t> out = s_;
		for (unsigned int i = 0; i < 0xb78; i += 4)
			for (unsigned int j = 0; j < 4; j++)
				out[i + j] = s_[i + 3 - j];
		return out;
	}

	std::vector<uint8_t> s_;
};

/* A structurally valid dump: 8x6 grid, Q4, coefficient 16 * (100 + cell) */
Dump synthetic(unsigned int q = 4, unsigned int w = 8, unsigned int h = 6)
{
	Dump d;
	for (unsigned int i = 0; i < 3; i++) {
		d.put16(0x760 + 2 * i, -182);
		d.put16(0x766 + 2 * i, 519);
	}
	d.sum(0x760, 0x76c);
	d.put16(0x770, 4);
	d.put16(0x772, 17);
	d.put16(0x774, 13);
	for (unsigned int i = 0; i < 2 * 17 * 13; i++)
		d.put16(0x776 + 2 * i, 256 + i);
	d.put16(0xaea, q);
	d.put16(0xaec, w);
	d.put16(0xaee, h);
	for (unsigned int i = 0; i < 48; i++)
		d.put16(0xaf0 + 2 * i, 16 * (100 + i));
	d.sum(0x770, 0xb50);
	return d;
}

/*
 * Mean step between vertical neighbours when the 48 values are read \a width
 * wide. A real map is smooth only at its true width.
 */
double verticalStep(const std::vector<int16_t> &v, unsigned int width)
{
	double total = 0;
	unsigned int n = 0;
	for (unsigned int i = 0; i + width < v.size(); i++, n++)
		total += std::abs(v[i + width] - v[i]);
	return total / n;
}

void testSynthetic()
{
	PdafCalibration cal;
	check(cal.parse(synthetic().bus()), "synthetic dump parses");
	check(cal.width == 8 && cal.height == 6 && cal.qShift == 4,
	      "8x6 grid, Q4");
	check(cal.infinityDac == -182 && cal.macroDac == 519,
	      "forward infinity and macro codes");
	check(cal.dcc.size() == 48 && cal.dcc[0] == 1600 && cal.dcc[47] == 16 * 147,
	      "grid read big endian after the word swap");

	/* Full frame: cells of 252 pairs x 126 rows; DCC = 100 + cell */
	check(cal.defocus(2.0f, 0, 0, kFull) == 200, "top left cell");
	check(cal.defocus(2.0f, 251, 125, kFull) == 200, "last pixel of the first cell");
	check(cal.defocus(2.0f, 252, 0, kFull) == 202, "second column");
	check(cal.defocus(2.0f, 0, 126, kFull) == 216, "second row");
	check(cal.defocus(1.0f, 2015, 755, kFull) == 147, "bottom right cell");
	check(cal.defocus(1.5f, 2015, 755, kFull) == 220, "truncates 220.5");
	check(cal.defocus(-1.5f, 2015, 755, kFull) == -220, "truncates toward zero");
	check(!cal.defocus(1.0f, 2016, 0, kFull), "column past the grid");
	check(!cal.defocus(1.0f, 0, 756, kFull), "row past the grid");
	/* Binned: cells of 126 pairs x 63 rows */
	check(cal.defocus(1.0f, 1007, 377, kBinned) == 147, "binned bottom right cell");
	check(cal.defocus(1.0f, 126, 63, kBinned) == 109, "binned second row and column");
	check(!cal.defocus(1.0f, 1008, 0, kBinned), "binned column past the grid");
	/*
	 * The grid covers the uncropped frame: a 16:9 one starts 94 rows into it, 47
	 * binned, so its first row of cells ends after 32 rows (16).
	 */
	check(cal.defocus(1.0f, 0, 31, kFullWide) == 100 &&
	      cal.defocus(1.0f, 0, 32, kFullWide) == 108, "4032x568: 94 rows into the grid");
	check(cal.defocus(1.0f, 0, 283, kFullWide) == 116 &&
	      cal.defocus(1.0f, 0, 284, kFullWide) == 124 &&
	      cal.defocus(1.0f, 2015, 567, kFullWide) == 147, "4032x568: centre and last row");
	check(cal.defocus(1.0f, 0, 15, kBinnedWide) == 100 &&
	      cal.defocus(1.0f, 0, 16, kBinnedWide) == 108 &&
	      cal.defocus(1.0f, 1007, 283, kBinnedWide) == 147,
	      "2016x284: 47 rows into the grid");

	check(pdafLensTarget(100, -220, 1.0f) == -120, "lens target");
	check(pdafLensTarget(100, 3, -0.5f) == 98, "lens target, negative gain");
}

void testRejects()
{
	PdafCalibration cal;

	std::vector<uint8_t> bad = synthetic().bus();
	bad[0xaf0] ^= 1;
	check(!cal.parse(bad), "rejects a PD checksum error");

	bad = synthetic().bus();
	bad[0x762] ^= 1;
	check(!cal.parse(bad), "rejects an AF checksum error");

	check(!cal.parse(synthetic(4, 6, 4).bus()), "rejects 6x4 (24 values)");
	check(!cal.parse(synthetic(4, 4, 12).bus()), "rejects height 12");
	check(!cal.parse(synthetic(16).bus()), "rejects Q16");

	/* The dump without the word swap: the stock order must be applied */
	check(!cal.parse(synthetic().s_), "rejects an unswapped dump");

	/* The DEV1.x layout: every PD and AF field 12 or 8 bytes lower */
	Dump dev1 = synthetic();
	dev1.s_.erase(dev1.s_.begin() + 0x760, dev1.s_.begin() + 0x76c);
	dev1.s_.insert(dev1.s_.begin() + 0xb50, 12, 0);
	check(!cal.parse(dev1.bus()), "rejects a shifted layout");

	std::vector<uint8_t> shortDump = synthetic().bus();
	shortDump.resize(0xbdc - 232);
	check(!cal.parse(shortDump), "rejects a short dump");

	Dump same = synthetic();
	for (unsigned int i = 0; i < 3; i++)
		same.put16(0x766 + 2 * i, -182);
	same.sum(0x760, 0x76c);
	check(!cal.parse(same.bus()), "rejects equal infinity and macro");

	check(cal.parse(synthetic().bus()), "synthetic dump parses again");
	check(!cal.parse(same.bus()) && !cal.defocus(1.0f, 0, 0, kFull),
	      "a failed parse leaves no grid");
}

/* Invented core tuning; none of these is a stock value */
constexpr PdafCoreTuning kTuning = { 0.7f, 0.45f, 0.003f, 0.06f, 0.35f, 0.95f };

int texture(int x, int y)
{
	return 120 + (x * 7 + y * 3) % 61 * 5 + ((x / 9 + y / 7) % 5) * 40;
}

/*
 * A PD frame, RAW10 packed: left texture(x, y), right shifted by
 * \a shift pairs; optionally a saturated block and rows below black.
 */
std::vector<uint8_t> pdFrame(unsigned int stride, int shift, bool features,
			     bool flat = false, const PdafLayout &layout = kBinned)
{
	std::vector<uint8_t> frame(stride * layout.rows, 0);
	for (unsigned int y = 0; y < layout.rows; y++) {
		for (unsigned int x = 0; x < layout.pairs(); x++) {
			int l = flat ? 500 : texture(x, y);
			int r = flat ? 500 : texture(x + shift, y);
			if (features && y >= 150 && y < 230 && x >= 560 && x < 600)
				l = r = 1023;
			if (features && y < 12)
				l = r = 50;
			uint8_t *group = &frame[y * stride + x / 2 * 5];
			unsigned int s = (x & 1) * 2;
			group[s] = l >> 2;
			group[s + 1] = r >> 2;
			group[4] |= (l & 3) << (2 * s) | (r & 3) << (2 * s + 2);
		}
	}
	return frame;
}

void testRange()
{
	using R = std::optional<std::pair<int, unsigned int>>;
	/* As the stock core for lens codes 0 to 800, see replay() */
	check(pdafSearchRange(0.0f, kFull) == R{ { -7, 10 } }, "range at infinity");
	check(pdafSearchRange(0.55f, kFull) == R{ { -5, 11 } }, "range half way");
	check(pdafSearchRange(1.0f, kFull) == R{ { -2, 10 } }, "range at macro");
	check(pdafSearchRange(1.4f, kFull) == R{ { -1, 10 } }, "range past macro starts at -1");
	check(pdafSearchRange(0.93f, kFull) == R{ { -3, 11 } }, "range near macro");
	check(pdafSearchRange(2.5f, kFull) == R{ { -1, 11 } }, "range far past macro");
	check(pdafSearchRange(-3.0f, kFull) == R{ { -8, 10 } }, "range far past infinity");
	check(pdafSearchRange(0.0f, kBinned) == R{ { -12, 15 } }, "binned range at infinity");
	check(pdafSearchRange(0.55f, kBinned) == R{ { -7, 16 } }, "binned range half way");
	check(pdafSearchRange(-0.15f, kBinnedWide) == R{ { -14, 16 } }, "range into the margin");
	check(pdafSearchRange(-3.0f, kBinned) == R{ { -13, 15 } }, "binned range far past infinity");
	check(!pdafSearchRange(1e30f, kFull), "no range for a nonsense position");
	check(!pdafSearchRange(NAN, kFull), "no range without a lens position");
}

/*
 * Sums of the reference model (bit-exact against the stock core) for
 * pdFrame(stride, 3, true) and kTuning, per tile.
 */
struct Golden {
	PdafLayout layout;
	PdafRoi roi;
	float lens;
	std::vector<PdafCurve> tiles;
};

const std::vector<Golden> kGolden = {
	/* Fast mode (16-row blocks), the default AF window */
	{ kBinned, { 1 / 3.0f, 1 / 3.0f, 2 / 3.0f, 2 / 3.0f }, 0.6f, {
		{ -6,
		  { 31271, 50262, 66636, 73272, 66960, 50615, 31288, 16167, 10092,
		    13286, 21637, 28533, 28184, 18759, 3082 },
		  { 72894, 73094, 73175, 73276, 73458, 73647, 73864, 73671, 73504,
		    73408, 73297, 73066, 72662, 72037, 71260 },
		  { 72885, 72921, 73067, 73269, 73513, 73734, 73833, 73393, 72919,
		    72476, 71979, 71248, 70430, 69889, 69812 } },
	} },
	/* Four-row blocks, three tiles, saturated block inside the window */
	{ kBinned, { 0.40f, 0.30f, 0.62f, 0.55f }, 0.3f, {
		{ -9,
		  { 766693, 806881, 1003701, 1366823, 1812911, 2189802, 2337576,
		    2185928, 1809481, 1369139, 1017322, 830482, 794812, 823972,
		    793886 },
		  { 2337272, 2337272, 2337272, 2337272, 2337272, 2337272, 2337272,
		    2337272, 2337272, 2337272, 2337272, 2337272, 2337272, 2337272,
		    2337272 },
		  { 2348599, 2353695, 2354368, 2351496, 2346558, 2342998, 2338106,
		    2335454, 2337331, 2340695, 2345325, 2348143, 2347684, 2345829,
		    2346162 } },
		{ -9,
		  { 789200, 823955, 1015379, 1377969, 1831376, 2219675, 2376351,
		    2223472, 1836497, 1381086, 1013504, 816952, 779358, 813794,
		    790199 },
		  { 2375936, 2375936, 2375936, 2375936, 2375936, 2375936, 2375936,
		    2375936, 2375936, 2375936, 2375936, 2375936, 2375936, 2375936,
		    2375936 },
		  { 2347805, 2343514, 2345438, 2352761, 2361828, 2370227, 2376934,
		    2378579, 2376971, 2369141, 2355745, 2346623, 2342516, 2342288,
		    2344909 } },
		{ -9,
		  { 182819, 188810, 237345, 328838, 440916, 534090, 568339,
		    528027, 432703, 323732, 239183, 198649, 197338, 209904, 203878 },
		  { 568273, 568273, 568273, 568273, 568273, 568273, 568273,
		    568273, 568273, 568273, 568273, 568273, 568273, 568273, 568273 },
		  { 540169, 547440, 557426, 568517, 575450, 574267, 568419,
		    561123, 553491, 546789, 540794, 535476, 535063, 541047, 550213 } },
	} },
	/* Whole frame: edge clamping, masked tile, tile 3 with tile 2's mean */
	{ kBinned, { 0.0f, 0.0f, 1.0f, 1.0f }, 0.93f, {
		{ -3,
		  { 106791, 98475, 77036, 51490, 31129, 21834, 24113, 32982,
		    40159, 38210, 24542, 2664, -20251, -37270, -44615, -42977 },
		  { 106791, 106791, 106791, 106791, 106791, 106791, 106791,
		    106791, 106791, 106791, 106791, 106791, 106791, 106791,
		    106791, 106791 },
		  { 106791, 107090, 107225, 107226, 107175, 107099, 106938,
		    106668, 106479, 106597, 106862, 107094, 107231, 107254,
		    107161, 106991 } },
		{ -3,
		  { 107332, 98770, 77138, 51491, 31083, 21756, 24032, 32918,
		    40104, 38105, 24393, 2555, -20305, -37327, -44712, -43138 },
		  { 107332, 107332, 107332, 107332, 107332, 107332, 107332,
		    107332, 107332, 107332, 107332, 107332, 107332, 107332,
		    107332, 107332 },
		  { 107332, 107162, 106950, 106813, 106864, 107000, 107159,
		    107293, 107329, 107244, 107083, 106894, 106750, 106831,
		    107047, 107229 } },
		{ -3,
		  { 90331, 83553, 65747, 44357, 26977, 18966, 20742, 28055, 33913,
		    32085, 20533, 2312, -16669, -30786, -36922, -35651 },
		  { 90331, 90485, 90736, 91083, 90896, 90764, 90662, 90564, 90402,
		    90127, 89745, 89346, 89013, 88749, 88570, 88452 },
		  { 90331, 90862, 91373, 91712, 91485, 91182, 90761, 90314, 90036,
		    89841, 89692, 89589, 89473, 89287, 88999, 88603 } },
		{ -3,
		  { 107020, 98438, 76839, 51311, 31022, 21784, 24124, 33061,
		    40253, 38210, 24410, 2462, -20472, -37544, -44961, -43352 },
		  { 107020, 107020, 107020, 107020, 107020, 107020, 107020,
		    107020, 107020, 107020, 107020, 107020, 107020, 107020,
		    107020, 107020 },
		  { 107020, 106798, 106660, 106792, 106983, 107076, 107112,
		    107142, 107099, 106911, 106679, 106603, 106754, 106947,
		    107087, 107189 } },
	} },
	/* Full width: blocks side by side, from an odd pair */
	{ kFull, { 0.0801f, 0.20f, 0.32f, 0.31f }, 0.3f, {
		{ -6,
		  { 907576, 1560001, 2091255, 2561845, 2892942, 2892011, 2561427,
		    2093443, 1562978, 908253, 100960 },
		  { 2952637, 2952637, 2952637, 2952637, 2952637, 2952637, 2952637,
		    2952637, 2952637, 2952637, 2952637 },
		  { 2932604, 2933602, 2936578, 2938217, 2938239, 2936807, 2936104,
		    2935559, 2938050, 2940108, 2937947 } },
		{ -6,
		  { 552206, 942686, 1256450, 1535238, 1734510, 1739017, 1542919,
		    1239672, 906010, 512371, 54966 },
		  { 1767352, 1767352, 1767352, 1767352, 1767352, 1767352, 1767352,
		    1734068, 1699199, 1665623, 1633240 },
		  { 1767086, 1766867, 1766917, 1767870, 1768844, 1767983, 1765066,
		    1729065, 1694884, 1661849, 1632701 } },
	} },
};

void testBlockMatch()
{
	const unsigned int stride = 2528;
	const std::vector<uint8_t> f = pdFrame(stride, 3, true);
	for (const Golden &g : kGolden) {
		const unsigned int line = g.layout.width / 4 * 5 + 8;
		const std::vector<uint8_t> frame = pdFrame(line, 3, true, false, g.layout);
		auto range = pdafSearchRange(g.lens, g.layout);
		auto curves = pdafBlockMatch(frame.data(), frame.size(), line, g.layout,
					     pdafWindow(g.roi, g.layout),
					     g.tiles.size(), range->first,
					     range->second, kTuning);
		check(curves && curves->size() == g.tiles.size(), "block match runs");
		if (!curves || curves->size() != g.tiles.size())
			continue;
		for (size_t t = 0; t < g.tiles.size(); t++) {
			const PdafCurve &c = (*curves)[t], &e = g.tiles[t];
			check(c.shiftMin == e.shiftMin, "first shift");
			check(c.num == e.num, "numerator sums match the reference");
			check(c.denLeft == e.denLeft, "left denominators match");
			check(c.denRight == e.denRight, "right denominators match");
		}
	}

	check(!pdafBlockMatch(f.data(), f.size() - stride, stride, kBinned, kGolden[0].roi,
			      1, -4, 10, kTuning), "short frame rejected");
	check(!pdafBlockMatch(f.data(), f.size(), stride, kBinned, { 0.5f, 0.5f, 0.52f, 0.52f },
			      1, -4, 10, kTuning), "window too small rejected");
	check(!pdafBlockMatch(f.data(), f.size(), stride, kBinned, kGolden[0].roi,
			      1, -20, 10, kTuning), "shift past the margin rejected");
	check(!pdafBlockMatch(f.data(), f.size(), stride, kBinned, kGolden[0].roi,
			      1, 0, -1, kTuning), "nonsense shift count rejected");
}

void testEstimate()
{
	/* q = 0.87 - 0.023 (i - 4.3)^2: peak 0.87 at 4.3, curvature 0.023 */
	PdafCurve curve{ -5, {}, {}, {} };
	for (int i = 0; i < 10; i++) {
		double q = 0.87 - 0.023 * (i - 4.3) * (i - 4.3);
		curve.num.push_back(std::llround(q * 1e9));
		curve.denLeft.push_back(1000000000);
		curve.denRight.push_back(1000000000);
	}
	PdafWindow w = pdafEstimate(curve, kTuning);
	check(std::abs(w.phase - (4.3f - 5) * 4) < 1e-3f, "parabola peak phase");
	const float scale = 0.35f + 0.6f * (0.023f - 0.003f) / (0.06f - 0.003f);
	check(std::abs(w.confidence - 0.87f * scale) < 1e-4f, "confidence on the ramp");

	/* Past the last shift: that shift, and the confidence stays as in stock */
	PdafCurve rising{ -5, { 700000000, 800000000, 900000000 }, {}, {} };
	rising.denLeft = rising.denRight = { 1000000000, 1000000000, 1000000000 };
	w = pdafEstimate(rising, kTuning);
	check(w.phase == -3 * 4.0f && w.confidence > 0.8f, "peak past the range");

	for (auto &d : curve.denLeft)
		d = 0;
	w = pdafEstimate(curve, kTuning);
	check(w.confidence == 0.0f && w.phase == 0.0f, "no texture, no confidence or phase");

	/* Anticorrelated: a negative peak gives no confidence and no phase */
	for (auto &d : curve.denLeft)
		d = 1000000000;
	for (auto &v : curve.num)
		v = -v;
	w = pdafEstimate(curve, kTuning);
	check(w.confidence == 0.0f && w.phase == 0.0f, "negative peak, no phase");
}

void testProcess()
{
	const unsigned int stride = 2528;
	for (int shift : { 4, -2, 0 }) {
		std::vector<uint8_t> f = pdFrame(stride, shift, false);
		auto w = pdafProcess(f.data(), f.size(), stride, kBinned,
				     pdafWindow(kGolden[0].roi, kBinned), 3,
				     0.55f, kTuning);
		check(w && w->size() == 3, "three tiles");
		if (!w || w->size() != 3)
			continue;
		for (const PdafWindow &t : *w) {
			check(std::abs(t.phase + 4.0f * shift) < 0.5f,
			      "phase is -4 pixels per pair of shift");
			check(t.confidence > 0.3f, "textured tile is confident");
		}
		check((*w)[0].x == 336 + 56 && (*w)[1].x == 336 + 168 &&
		      (*w)[0].y == 126 + 63, "tile centres for the DCC grid");
	}
	/* Opposing phase shifts on opposite sides, one AF window at a time. */
	std::vector<uint8_t> composite = pdFrame(stride, -2, false);
	std::vector<uint8_t> right = pdFrame(stride, 4, false);
	for (unsigned int y = 0; y < kBinned.rows; ++y)
		std::copy_n(right.begin() + y * stride + 1260, 1260,
			    composite.begin() + y * stride + 1260);
	auto tap = [&](PdafRoi roi) {
		return pdafProcess(composite.data(), composite.size(), stride, kBinned,
				   pdafWindow(roi, kBinned), 1, 0.55f, kTuning);
	};
	auto a = tap({ 0, 0, 0.25f, 0.25f });
	auto b = tap({ 0.75f, 0.75f, 1, 1 });
	check(a && b && std::abs(a->front().phase - 8) < 0.5f &&
	      std::abs(b->front().phase + 16) < 0.5f && a->front().x < b->front().x &&
	      a->front().y < b->front().y, "off-centre taps choose different subjects and DCC cells");
	auto small = tap({ 0, 0, 0.01f, 0.01f });
	check(small && std::abs(small->front().phase - 8) < 0.5f && small->front().x == 30 &&
	      small->front().y == 9, "undersized window grows to the smallest one");

	std::vector<uint8_t> f = pdFrame(stride, 0, false, true);
	auto w = pdafProcess(f.data(), f.size(), stride, kBinned, pdafWindow(kGolden[0].roi, kBinned), 1,
			     0.55f, kTuning);
	check(w && (*w)[0].confidence == 0.0f, "flat window has no confidence");
}

void testWindow()
{
	auto is = [](const PdafRoi &a, const PdafRoi &b) {
		return std::abs(a.left - b.left) < 1e-6f && std::abs(a.top - b.top) < 1e-6f &&
		       std::abs(a.right - b.right) < 1e-6f &&
		       std::abs(a.bottom - b.bottom) < 1e-6f && a.coarse == b.coarse;
	};
	check(is(pdafWindow({ 0.4f, 0.4f, 0.6f, 0.6f }, kFull), { 0.4f, 0.4f, 0.6f, 0.6f }),
	      "a plain window stays");
	check(is(pdafWindow({ 0.5f, 0.5f, 0.52f, 0.51f }, kFull),
		 { 0.48f, 0.485f, 0.54f, 0.51f }), "smallest window, grows at the top");
	check(is(pdafWindow({ 0.5f, 0.5f, 0.52f, 0.51f }, kBinnedWide),
		 { 0.48f, 0.46f, 0.54f, 0.51f }), "smallest window, binned");
	check(is(pdafWindow({ 0.98f, 0.0f, 1.0f, 0.01f }, kFull),
		 { 0.94f, 0.0f, 1.0f, 0.025f }), "smallest window in the corner");
	check(is(pdafWindow({ 0.1f, 0.4f, 0.5f, 0.6f }, kFull),
		 { 0.1f, 0.4f, 0.5f, 0.6f, true }), "wide window is coarse");
	check(is(pdafWindow({ 0.4f, 0.1f, 0.6f, 0.5f }, kFull),
		 { 0.4f, 0.1f, 0.6f, 0.5f, true }), "high window is coarse");
	check(is(pdafWindow({ 0.1f, 0.4f, 0.9f, 0.5f }, kBinnedWide),
		 { 0.1f, 0.4f, 0.9f, 0.5f }), "not with less than three coarse rows");
}

/* One synthetic frame per layout */
void testLayouts()
{
	check(!pdafLayout(4032, 2268) && !pdafLayout(2016, 1134) && !pdafLayout(1640, 1232),
	      "unknown modes rejected");

	const PdafRoi centre{ 1 / 3.0f, 1 / 3.0f, 2 / 3.0f, 2 / 3.0f };
	for (const PdafLayout &expected : { kFull, kFullWide, kBinned, kBinnedWide }) {
		const auto layout = pdafLayout(expected.width, 4 * expected.rows);
		check(layout && layout->width == expected.width && layout->rows == expected.rows,
		      "layout of a mode");
		/* 16-byte aligned lines, as the kernel makes them */
		const unsigned int stride = (expected.width / 4 * 5 + 15) / 16 * 16;
		for (int shift : { 4, -2, 0 }) {
			std::vector<uint8_t> f = pdFrame(stride, shift, false, false, expected);
			auto w = pdafProcess(f.data(), f.size(), stride, expected,
					     pdafWindow(centre, expected), 1, 0.55f, kTuning);
			check(w && std::abs(w->front().phase +
					    2.0f * expected.downsampling() * shift) < 0.5f &&
			      w->front().confidence > 0.3f, "phase in every layout");
			check(!pdafProcess(f.data(), f.size() - stride, stride, expected, centre, 1,
					   0.55f, kTuning), "short buffer rejected");
			check(!pdafProcess(f.data(), f.size(), stride,
					   { expected.width, expected.rows - 1 }, centre, 1, 0.55f,
					   kTuning), "unknown row count rejected");
		}
	}
}

/*
 * A smooth scene in focus with the halves of the pixels shaded in opposite
 * directions, as this sensor's are: that must not look like a phase in any layout.
 */
void testShading()
{
	for (const PdafLayout &layout : { kFull, kFullWide, kBinned, kBinnedWide }) {
		const unsigned int stride = layout.width / 4 * 5;
		std::vector<uint8_t> f(stride * layout.rows, 0);
		for (unsigned int y = 0; y < layout.rows; y++) {
			for (unsigned int x = 0; x < layout.pairs(); x++) {
				const double at = x * layout.downsampling();
				const double scene = 200 + 6 * std::sin(at / 9) + 6 * std::sin(at / 23);
				const double tilt = 0.2 * (at / 2016 - 0.5);
				const int l = 64 + std::lround(scene * (1 - tilt));
				const int r = 64 + std::lround(scene * (1 + tilt));
				uint8_t *group = &f[y * stride + x / 2 * 5];
				const unsigned int s = (x & 1) * 2;
				group[s] = l >> 2;
				group[s + 1] = r >> 2;
				group[4] |= (l & 3) << (2 * s) | (r & 3) << (2 * s + 2);
			}
		}
		auto w = pdafProcess(f.data(), f.size(), stride, layout,
				     pdafWindow({ 0.375f, 0.375f, 0.625f, 0.625f }, layout), 1,
				     0.55f, kTuning);
		std::cout << layout.width << "x" << layout.rows << " shaded: phase "
			  << (w ? w->front().phase : NAN) << std::endl;
		check(w && std::abs(w->front().phase) < 1.0f, "shading is no phase");
	}
}

/* Invented rows of gain, low, high */
const std::vector<float> kRows = { 1.5f, 137, 419, 3.5f, 173, 587, 7.5f, 229, 683 };

void testLensFraction()
{
	PdafCalibration cal;
	cal.infinityDac = 129;
	cal.macroDac = 1153;
	check(!pdafLensFraction(-1, cal), "no fraction without a lens position");
	auto f = pdafLensFraction(1918, cal);
	check(f && *f == 0.0f, "code 2047 - infinity is infinity");
	f = pdafLensFraction(894, cal);
	check(f && *f == 1.0f, "code 2047 - macro is macro");
	f = pdafLensFraction(1406, cal);
	check(f && *f == 0.5f, "linear in between");
}

void testThresholds()
{
	auto is = [](std::pair<float, float> t, float low, float high) {
		return std::abs(t.first - low) < 1e-3f && std::abs(t.second - high) < 1e-3f;
	};
	check(is(pdafThresholds(kRows, 1.0f), 137, 419), "first row below its gain");
	check(is(pdafThresholds(kRows, 1.5f), 137, 419), "first row at its gain");
	check(is(pdafThresholds(kRows, 2.5f), 155, 503), "halfway between rows 0 and 1");
	check(is(pdafThresholds(kRows, 3.5f), 173, 587), "row 1 at its gain");
	check(is(pdafThresholds(kRows, 5.5f), 201, 635), "halfway between rows 1 and 2");
	check(is(pdafThresholds(kRows, 7.5f), 229, 683), "last row at its gain");
	check(is(pdafThresholds(kRows, 40.0f), 229, 683), "last row above its gain");
}

void testValid()
{
	check(pdafTuningValid(kTuning, kRows), "invented tuning is valid");

	PdafCoreTuning core = kTuning;
	core.scaleLow = NAN;
	check(!pdafTuningValid(core, kRows), "NaN core value");
	core = kTuning;
	core.curvatureHigh = core.curvatureLow;
	check(!pdafTuningValid(core, kRows), "empty curvature range");
	core = kTuning;
	core.overflowLevel = 0.0f;
	check(!pdafTuningValid(core, kRows), "zero overflow level");

	auto rowsWith = [](size_t i, float v) {
		std::vector<float> rows = kRows;
		rows[i] = v;
		return rows;
	};
	check(!pdafTuningValid(kTuning, rowsWith(5, NAN)), "NaN threshold");
	check(!pdafTuningValid(kTuning, rowsWith(4, -1.0f)), "negative low");
	check(!pdafTuningValid(kTuning, rowsWith(4, 611.0f)), "low above high");
	check(!pdafTuningValid(kTuning, rowsWith(6, 3.5f)), "gains not increasing");
	check(!pdafTuningValid(kTuning, { 1.5f, 137 }), "partial row");
	check(!pdafTuningValid(kTuning, {}), "no rows");
}

void testConfidence()
{
	PdafConfidence c;
	check(!c.update(521, 317, 763) && c.update(521, 317, 763),
	      "second frame above low is confident");
	check(!c.update(211, 317, 763), "below low resets");
	check(c.update(911, 317, 763), "above high is confident at once");
	check(c.update(433, 317, 763), "stays confident above low");
	c.reset();
	check(!c.update(521, 317, 763), "reset forgets the run");
	c.reset();
	check(!c.update(317, 317, 763) && !c.update(317, 317, 763) &&
	      c.update(317, 317, 763), "at low counts once a frame");
	c.reset();
	check(!c.update(317, 317.9f, 763) && !c.update(317, 317.9f, 763) &&
	      c.update(317, 317.9f, 763), "thresholds truncate to integers");
}

int testReal(const char *path)
{
	std::ifstream file(path, std::ios::binary);
	if (!file) {
		std::cerr << "cannot read " << path << std::endl;
		return 1;
	}
	std::vector<uint8_t> dump(std::istreambuf_iterator<char>(file), {});

	PdafCalibration cal;
	check(cal.parse(dump), "real dump parses with both checksums");
	if (!cal.width)
		return 1;
	check(cal.width == 8 && cal.height == 6 && cal.qShift == 4,
	      "real dump is 8x6, Q4");
	check(cal.infinityDac < cal.macroDac, "infinity below macro");

	/*
	 * No other width is as smooth as the stored one; multiples of it are
	 * skipped, as they keep the columns aligned.
	 */
	double own = verticalStep(cal.dcc, cal.width);
	for (unsigned int w : { 2u, 3u, 4u, 6u, 12u })
		check(verticalStep(cal.dcc, w) > 2 * own,
		      "stored width is the smoothest reading");
	for (int16_t v : cal.dcc)
		check(v > 0, "positive coefficients");

	std::cout << "real dump: " << cal.width << "x" << cal.height << " Q"
		  << cal.qShift << ", vertical step " << own << std::endl;
	return 0;
}

/* The private vectors, see the top. Returns false if they cannot be read. */
bool replay(const std::string &directory, const char *table)
{
	TableFile tables;
	std::vector<float> t;
	std::ifstream dccFile(directory + "/dcc.txt"), lensFile(directory + "/lens.txt");
	PdafCalibration cal;
	float infinity, macro;
	if (!table || !tables.load(table) || !tables.get("pdaf.core", TableFile::Float32, 6, &t) ||
	    !(lensFile >> infinity >> macro) || !(dccFile >> cal.qShift >> cal.width >> cal.height))
		return false;
	const PdafCoreTuning tuning{ t[0], t[1], t[2], t[3], t[4], t[5] };
	for (int v; dccFile >> v;)
		cal.dcc.push_back(v);
	if (cal.dcc.size() != cal.width * cal.height)
		return false;

	struct Result {
		float phase, confidence, defocus;
	};
	std::map<std::string, std::vector<Result>> expected;
	std::ifstream results(directory + "/results.txt"), cases(directory + "/cases.txt");
	std::string line, name, word;
	while (std::getline(results, line)) {
		std::istringstream words(line);
		Result r;
		words >> word;
		if (word == "CASE")
			words >> name;
		else if (word == "win" && words >> word >> word >> r.phase >> word >>
						  r.confidence >> word >> r.defocus)
			expected[name].push_back(r);
	}

	unsigned int total = 0, good = 0, apart = 0;
	while (std::getline(cases, line)) {
		std::istringstream fields(line);
		std::string file, options;
		std::getline(fields, name, '|');
		std::getline(fields, file, '|');
		std::getline(fields, options);
		std::map<std::string, std::string> o;
		for (std::istringstream words(options); words >> word;)
			o[word.substr(0, word.find('='))] = word.substr(word.find('=') + 1);

		const PdafLayout layout{ static_cast<unsigned int>(std::stoul(o["w"])),
					 static_cast<unsigned int>(std::stoul(o["height"])) };
		const unsigned int stride = layout.width / 4 * 5;
		std::ifstream in(directory + "/" + file, std::ios::binary);
		std::vector<uint8_t> frame(std::istreambuf_iterator<char>(in), {});
		frame.resize(std::min<size_t>(frame.size(), stride * std::stoul(o["rows"])));
		if (frame.size() < stride)
			return false;
		/* Rows not yet there are copies of the last one. */
		frame.reserve(stride * layout.rows);
		while (frame.size() < stride * layout.rows)
			frame.push_back(frame[frame.size() - stride]);

		PdafRoi roi{};
		char comma;
		std::istringstream(o["roi"]) >> roi.left >> comma >> roi.top >> comma >>
			roi.right >> comma >> roi.bottom;
		roi.coarse = o["fast"] == "1";
		/* The oracle's name for the wrapper's flag without the mask */
		roi.mask = o["lowlux"] != "1";
		const unsigned int tiles = o.count("grid") ? std::stoul(o["grid"]) : 1;
		auto windows = pdafProcess(frame.data(), frame.size(), stride, layout, roi, tiles,
					   (std::stof(o["lens"]) - infinity) / (macro - infinity),
					   tuning);
		const std::vector<Result> &stock = expected[name];
		/* The last overlapping block at the frame's edge differs, see pdafBlockMatch() */
		const float slack = layout.blockStep() == 1 && roi.right == 1.0f ? 2.5f : 1.0f;
		total += stock.size();
		for (size_t i = 0; i < stock.size(); i++) {
			const PdafWindow w = windows && i < windows->size() ? (*windows)[i]
									    : PdafWindow{};
			const float defocus = cal.defocus(w.phase, w.x, w.y, layout).value_or(1e9f);
			if (std::abs(w.phase - stock[i].phase) < 2e-3f * slack &&
			    std::abs(w.confidence - stock[i].confidence) < 1e-4f * slack &&
			    std::abs(defocus - stock[i].defocus) <= 1) {
				good++;
				apart += defocus != stock[i].defocus;
				continue;
			}
			std::cerr << name << " window " << i << ": " << w.phase << " "
				  << w.confidence << " " << defocus << ", stock " << stock[i].phase
				  << " " << stock[i].confidence << " " << stock[i].defocus
				  << std::endl;
		}
	}
	std::cout << good << " of " << total << " stock windows match, " << apart
		  << " with a defocus 1 apart" << std::endl;
	if (!total || good != total)
		failures++;
	return true;
}

} /* namespace */

int main(int argc, char *argv[])
{
	testSynthetic();
	testRejects();
	testRange();
	testBlockMatch();
	testEstimate();
	testProcess();
	testWindow();
	testLayouts();
	testShading();
	testLensFraction();
	testThresholds();
	testValid();
	testConfidence();

	const char *path = argc > 1 ? argv[1] : std::getenv("CAMSS_PDAF_EEPROM");
	if (path && testReal(path))
		failures++;

	const char *vectors = std::getenv("CAMSS_PDAF_VECTORS");
	if (vectors && !replay(vectors, std::getenv("CAMSS_AF_TUNING"))) {
		std::cerr << "cannot read the vectors" << std::endl;
		failures++;
	}

	if (failures) {
		std::cerr << failures << " failures" << std::endl;
		return 1;
	}
	std::cout << "camss-pdaf: all checks passed" << (path ? "" : " (no real dump)")
		  << std::endl;
	return 0;
}
