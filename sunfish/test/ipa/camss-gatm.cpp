/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * gATM on a synthetic table: the plausibility of the tone curve it makes, its
 * temporal state, the rejection of bad input and the conversion of the curve to
 * the registers of the IFE GTM10 block. The bit-exactness against the stock
 * code needs the owner's tables and is checked by google-3a-gatm-exact.
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <stdint.h>
#include <vector>

#include "camss-gatm-synthetic.h"
#include "google_gatm.h"
#include "test.h"

using namespace libcamera::ipa::camss::google;

#define CHECK(condition) do { if (!(condition)) { \
	std::cerr << __LINE__ << ": " << #condition << std::endl; return TestFail; \
} } while (0)

class CamssGatmTest : public Test
{
protected:
	/* A dark scene: most pixels in the low bins */
	static std::array<uint32_t, 1024> darkHistogram()
	{
		std::array<uint32_t, 1024> h{};
		for (unsigned int i = 0; i < 1024; i++)
			h[i] = static_cast<uint32_t>(1000000.0 * std::exp(-static_cast<double>(i) / 60.0)) + 20;
		return h;
	}

	static GatmInput input(const std::array<uint32_t, 1024> &h)
	{
		GatmInput in;
		in.histogram = h.data();
		uint64_t n = 0;
		for (uint32_t v : h)
			n += v;
		in.numPixels = static_cast<uint32_t>(n);
		in.drcGain = 2.0f;
		in.drcGainDark = 1.5f;
		in.bv = 0.0f;
		return in;
	}

	int run() override
	{
		SyntheticTable file;
		TableFile tables;
		CHECK(tables.load(file.path()));

		GoogleGatm gatm;
		CHECK(!gatm.init(tables, 0));
		CHECK(!gatm.init(tables, -1));
		CHECK(gatm.init(tables, 1));
		CHECK(GoogleGatm::selectTable(0, 0, false) == 1);
		CHECK(GoogleGatm::selectTable(0, 0, true) == 0);
		CHECK(GoogleGatm::selectTable(1, 3, false) == 7);
		CHECK(GoogleGatm::selectTable(2, 0, false) == -1);

		SyntheticTable noPositions(false);
		TableFile tables2;
		CHECK(tables2.load(noPositions.path()));
		GoogleGatm bad;
		CHECK(!bad.init(tables2, 1));

		/* Trigger: the dark tuning below the last trigger, the bright one above the first */
		CHECK(gatm.trigger(-10.0f).maxGain == 3.0f);
		CHECK(gatm.trigger(10.0f).maxGain == 1.0f);
		const float mid = gatm.trigger(0.0f).maxGain;
		CHECK(mid == 2.0f);

		/* A dark scene is brightened, shadows most, and never darkened */
		const std::array<uint32_t, 1024> hist = darkHistogram();
		GatmInput in = input(hist);
		CHECK(gatm.process(in) == 0);
		const GatmOutput &out = gatm.output();
		CHECK(out.enable);
		for (uint32_t g : out.gtm)
			CHECK(g >= 4096);
		CHECK(out.gtm[16] > 4096 + 100);
		CHECK(out.gtm[16] >= out.gtm[64]);
		for (float l : out.ltm)
			CHECK(l >= 1.0f && l <= in.drcGain);
		CHECK(out.yRatioMax == gatm.trigger(0.0f).ltmMax * 64.0f);

		/* A bright scene (everything in the top bins) gets less in the shadows */
		std::array<uint32_t, 1024> bright{};
		for (unsigned int i = 900; i < 1024; i++)
			bright[i] = 10000;
		GoogleGatm other;
		CHECK(other.init(tables, 1));
		CHECK(other.process(input(bright)) == 0);
		CHECK(other.output().gtm[2] < out.gtm[2]);

		/* The state is temporal: a second frame differs, a reset restores the first */
		const std::array<uint32_t, 65> first = out.gtm;
		CHECK(gatm.process(input(bright)) == 0);
		CHECK(gatm.output().gtm != first);
		gatm.reset();
		CHECK(gatm.process(in) == 0);
		CHECK(gatm.output().gtm == first);

		/* Bad input is rejected and leaves the output alone */
		const std::array<uint32_t, 65> keep = gatm.output().gtm;
		std::array<uint32_t, 1024> empty{};
		GatmInput none = input(empty);
		CHECK(gatm.process(none) == -2);
		GatmInput noDrc = input(hist);
		noDrc.drcGain = 0.0f;
		CHECK(gatm.process(noDrc) == -1);
		GatmInput tooMany = input(hist);
		tooMany.faceCount = 17;
		CHECK(gatm.process(tooMany) == -1);
		CHECK(gatm.output().gtm == keep);

		/* A face below the target luma lifts the curve */
		GoogleGatm faces;
		CHECK(faces.init(tables, 1));
		GatmTuning t = faces.trigger(0.0f);
		t.faceTarget = 0.5f;
		const float luma[1] = { 800.0f };
		const float weight[1] = { 1.0f };
		GatmInput withFace = in;
		withFace.faceCount = 1;
		withFace.faceLuma = luma;
		withFace.faceWeight = weight;
		GoogleGatm plain;
		CHECK(plain.init(tables, 1));
		CHECK(plain.process(in, t) == 0);
		CHECK(faces.process(withFace, t) == 0);
		uint64_t sumFace = 0, sumPlain = 0;
		for (unsigned int k = 0; k < 65; k++) {
			sumFace += faces.output().gtm[k];
			sumPlain += plain.output().gtm[k];
		}
		CHECK(sumFace > sumPlain);

		/* A disabled tuning computes nothing */
		GatmTuning off = gatm.trigger(0.0f);
		off.enable = 0;
		GoogleGatm disabled;
		CHECK(disabled.init(tables, 1));
		CHECK(disabled.process(in, off) == 0);
		CHECK(!disabled.output().enable);

		/* Conversion to registers: unity is flat, a ramp is rebuilt from base and slope */
		const std::array<int32_t, 64> &pos = gatm.positions();
		std::array<uint32_t, 65> unity;
		unity.fill(4096);
		GtmTable flat = GoogleGatm::toTable(unity, pos);
		for (unsigned int k = 0; k < 64; k++)
			CHECK(flat.base[k] == 4096 && flat.slope[k] == 0);

		std::array<uint32_t, 65> ramp;
		for (unsigned int k = 0; k < 65; k++)
			ramp[k] = 4096 + 3000 - k * 40;
		GtmTable table = GoogleGatm::toTable(ramp, pos);
		for (unsigned int k = 0; k < 64; k++) {
			CHECK(table.base[k] == ramp[k]);
			const int len = pos[k] - (k ? pos[k - 1] : 0);
			/* The value at the end of the segment is within a code of the next knot */
			const double end = table.base[k] + static_cast<double>(table.slope[k]) * len / 256.0;
			CHECK(std::fabs(end - ramp[k + 1]) <= 1.0 + len / 512.0);
		}
		/* The registers saturate: 26 bit slope, 18 bit base */
		std::array<uint32_t, 65> steep = unity;
		steep[10] = 262143;
		steep[11] = 4096;
		GtmTable st = GoogleGatm::toTable(steep, pos);
		CHECK(st.base[10] == 262143);
		CHECK(st.slope[10] < 0 && st.slope[9] > 0);
		steep[1] = 1u << 24;
		CHECK(GoogleGatm::toTable(steep, pos).slope[1] > -(1 << 25));

		/* The curve of the scene above goes through the same conversion */
		const GtmTable fromScene = gatm.table();
		CHECK(fromScene.base[0] == gatm.output().gtm[0]);

		return TestPass;
	}
};

TEST_REGISTER(CamssGatmTest)
