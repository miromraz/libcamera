/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * CAMSS IPE colour stage: tuning file parsing and the CCM control payload
 */

#include <array>
#include <cmath>
#include <fstream>
#include <iostream>
#include <optional>
#include <stdlib.h>
#include <string>
#include <sys/stat.h>
#include <tuple>
#include <unistd.h>

#include <libcamera/base/utils.h>

#include "libcamera/internal/global_configuration.h"

#include "camss_ipe.h"
#include "test.h"

using namespace libcamera;
using namespace libcamera::camss;

#define CHECK(condition) do { if (!(condition)) { \
	std::cerr << __LINE__ << ": " << #condition << std::endl; return TestFail; \
} } while (0)

namespace {

int parse(const std::string &text, IpeTuning *tuning)
{
	char path[] = "/tmp/camss-ipe-XXXXXX";
	int fd = mkstemp(path);
	if (fd < 0)
		return -errno;
	close(fd);
	std::ofstream(path) << text;
	int ret = parseIpeTuning(path, tuning);
	unlink(path);
	return ret;
}

} /* namespace */

class CamssIpeTest : public Test
{
protected:
	int run() override
	{
		/*
		 * LTM ADRC tables against ltm13_gen.py (adrc_curves, the mix and
		 * pack_u64/pack_s64 of generate()) on the same synthetic inputs.
		 */
		IpeTuning::Ltm ltm{ std::vector<int32_t>(23), std::vector<int32_t>(684, 7), {}, {}, {} };
		for (unsigned int i = 0; i < 65; i++) {
			ltm.gamma[i] = 1023 * std::sqrt(i / 64.0);
			ltm.curve[i] = 40 * i;
			ltm.scale[i] = 512 - 16 * static_cast<int>(i);
			if (i < 64)
				ltm.lut[364 + i] = i * i * 4;
		}
		std::array<float, 65> unit, falling, saw;
		for (unsigned int i = 0; i < 65; i++) {
			unit[i] = 1;
			falling[i] = 1 + 3 * (64 - i) / 64.0;
			saw[i] = 1 + (i % 7) * 0.25;
		}
		auto hash = [&](const std::array<float, 65> &gain, float dark) {
			const std::vector<int32_t> lut = ipeLtmLut(ltm, gain, dark);
			uint32_t h = 2166136261;
			for (unsigned int i = 140; i < 268; i++)
				h = (h ^ static_cast<uint32_t>(lut[i])) * 16777619;
			/* Only the curve and the scale change. */
			for (unsigned int i = 0; i < lut.size(); i++) {
				if ((i < 140 || i >= 268) && lut[i] != ltm.lut[i])
					return 0u;
			}
			return h;
		};
		/* A square root gamma: linear position i is gamma position sqrt(i / 64). */
		std::vector<int32_t> gamma(771);
		for (unsigned int i = 0; i < 257; i++)
			gamma[i] = std::min(1023.0, std::round(1024 * std::sqrt(i / 256.0)));
		std::array<float, 65> ramp;
		for (unsigned int i = 0; i < 65; i++)
			ramp[i] = 1 + i;
		const std::array<float, 65> linear = ipeLtmLinearGain(ramp, gamma);
		CHECK(linear[0] == 1 && linear[16] == 33 && linear[64] == 1 + 1023 / 16.0f);
		CHECK(ipeLtmLinearGain(ramp, {}) == ramp);

		/* Without an input gamma no LTM is left, with one only its reverse gamma. */
		IpeTuning plain;
		plain.stages = 15;
		plain.ltm = ltm;
		IpeTuning encoded = plain;
		encoded.inputGamma.assign(65, 0);
		ipeLtmNeutral(&plain);
		ipeLtmNeutral(&encoded);
		CHECK(!plain.ltm && plain.stages == 15);
		CHECK(encoded.ltm && encoded.ltm->neutral && encoded.stages == (15 | 1 << 6));
		for (unsigned int i = 0; i < 684; i++) {
			bool zero = (i >= 140 && i < 268) || (i >= 332 && i < 364);
			CHECK(encoded.ltm->lut[i] == (zero ? 0 : ltm.lut[i]));
		}
		CHECK(hash(unit, 1.0f) == 0xf217a8c5);
		CHECK(hash(falling, 1.0f) == 0xb4a1ce3c);
		CHECK(hash(falling, 1.5f) == 0x26b06b2d);
		CHECK(hash(saw, 3.0f) == 0xf242dc44);

		/*
		 * Radial words by frame size, synthetic anchors: (1008, 568) has
		 * r^2 1338688, so shift 9; (1008, 756) 1587600, shift 9;
		 * (2016, 1512) 6350400, shift 11.
		 */
		const std::array<float, 3> anchor = { 0.25f, 0.5f, 0.75f };
		CHECK((ipeAsfRadial({ 2016, 1136 }, anchor) ==
		       std::array<int32_t, 4>{ 653, 1307, 1960, 9 | 64 << 8 }));
		CHECK((ipeAsfRadial({ 2016, 1512 }, anchor) ==
		       std::array<int32_t, 4>{ 775, 1550, 2325, 9 | 64 << 8 }));
		CHECK((ipeAsfRadial({ 4032, 3024 }, anchor) ==
		       std::array<int32_t, 4>{ 775, 1550, 2325, 11 | 64 << 8 }));

		/* Stock rounds half away from zero at 128, then x4 for 8-bit input. */
		const std::array<float, 9> matrix = { 1.0f, -0.25f, 0.0f, 0.5f / 128, -0.5f / 128,
						      0.0f, 5.0f, -5.0f, 1.0f / 3 };
		std::array<int32_t, 12> ccm = ipeCcm(matrix, { 1, -2, 3 }, 4);
		const std::array<int32_t, 12> expected = { 512, -128, 0, 4, -4, 0,
							   2047, -2048, 172, 1, -2, 3 };
		CHECK(ccm == expected);
		/* Input aligned to the 10-bit MSB by the ICA: no lift. */
		ccm = ipeCcm(matrix, { 0, 0, 0 }, 1);
		CHECK((ccm == std::array<int32_t, 12>{ 128, -32, 0, 1, -1, 0,
						       640, -640, 43, 0, 0, 0 }));

		IpeTuning tuning;
		CHECK(!parse("{ \"stages\": 15, \"ccmOffset\": [0, 1, 2],"
			     " \"controls\": [ { \"offset\": 2, \"values\": [1, -2] },"
			     " { \"offset\": 4, \"values\": [7] } ] }", &tuning));
		CHECK(tuning.stages == 15);
		CHECK((tuning.ccmOffset == std::array<int32_t, 3>{ 0, 1, 2 }));
		CHECK(tuning.controls.size() == 2);
		CHECK(tuning.controls[0].offset == 2);
		CHECK((tuning.controls[0].values == std::vector<int32_t>{ 1, -2 }));
		CHECK(tuning.controls[1].offset == 4);
		CHECK(tuning.ccmScale == 4);

		/* The input ICA control (17) with eightBitOutputAlignment set. */
		CHECK(!parse("{ \"stages\": 15, \"ccmOffset\": [0, 0, 0],"
			     " \"controls\": [ { \"offset\": 17, \"values\": [0, 1, 0, 0, 0, 1] } ] }",
			     &tuning));
		CHECK(tuning.ccmScale == 1);
		CHECK(!parse("{ \"stages\": 15, \"ccmOffset\": [0, 0, 0],"
			     " \"controls\": [ { \"offset\": 17, \"values\": [0, 1, 0, 0, 0, 0] } ] }",
			     &tuning));
		CHECK(tuning.ccmScale == 4);

		/*
		 * 12 MP stream start as measured: PIX frame 2 arrives while job 0
		 * still runs and frame 1 waits. It must wait too, not drop.
		 */
		CHECK(kIpeQueueDepth >= 3);

		/* Consecutive entries with the same offset make one control. */
		CHECK(!parse("{ \"stages\": 16, \"ccmOffset\": [0, 0, 0],"
			     " \"controls\": [ { \"offset\": 7, \"values\": [1, 2] },"
			     " { \"offset\": 7, \"values\": [3] } ] }", &tuning));
		CHECK(tuning.controls.size() == 1);
		CHECK((tuning.controls[0].values == std::vector<int32_t>{ 1, 2, 3 }));

		/* The pipeline owns STAGES (0) and the matrix (1). */
		CHECK(parse("{ \"stages\": 1, \"ccmOffset\": [0, 0, 0],"
			    " \"controls\": [ { \"offset\": 1, \"values\": [1] } ] }", &tuning));
		CHECK(parse("{ \"stages\": 1, \"ccmOffset\": [0, 0] }", &tuning));
		CHECK(parse("{ \"ccmOffset\": [0, 0, 0] }", &tuning));
		CHECK(!parse("{ \"stages\": 16, \"ccmOffset\": [0, 0, 0],"
			     " \"asfRadialAnchor\": [0.25, 0.5, 0.75] }", &tuning));
		CHECK(tuning.asfRadialAnchor && (*tuning.asfRadialAnchor)[2] == 0.75f);
		/* The first anchor of most stock records is the centre. */
		CHECK((ipeAsfRadial({ 2016, 1512 }, { 0.0f, 0.5f, 0.75f }) ==
		       std::array<int32_t, 4>{ 0, 1550, 2325, 9 | 64 << 8 }));
		CHECK(!parse("{ \"stages\": 16, \"ccmOffset\": [0, 0, 0],"
			     " \"asfRadialAnchor\": [0, 0.5, 0.75] }", &tuning));
		for (const char *bad : { "[0.25, 0.5]", "[0.25, 0.5, 0.75, 1]", "[-0.1, 0.5, 0.75]" })
			CHECK(parse(std::string("{ \"stages\": 16, \"ccmOffset\": [0, 0, 0],"
						" \"asfRadialAnchor\": ") + bad + " }", &tuning));

		/* Gain nodes: ascending gain, each with its own controls. */
		/* Colour fringes are corrected up to a gain only. */
		CHECK(!parse("{ \"stages\": 2063, \"ccmOffset\": [0, 0, 0] }", &tuning));
		CHECK(ipeGainStages(tuning, 2063, 1000) == 2063);
		CHECK(!parse("{ \"stages\": 2063, \"ccmOffset\": [0, 0, 0],"
			     " \"cacMaxGain\": 8.5 }", &tuning));
		CHECK(ipeGainStages(tuning, 2063, 1) == 2063 && ipeGainStages(tuning, 2063, 8.49) == 2063);
		CHECK(ipeGainStages(tuning, 2063, 8.5) == 15 && ipeGainStages(tuning, 2063, 100) == 15);
		CHECK(ipeGainStages(tuning, 2063, NAN) == 2063);
		for (const char *bad : { "0", "-1", "\"x\"", "[8]" })
			CHECK(parse(std::string("{ \"stages\": 2063, \"ccmOffset\": [0, 0, 0], \"cacMaxGain\": ") + bad + " }", &tuning));
		CHECK(parse("{ \"stages\": 15, \"ccmOffset\": [0, 0, 0], \"cacMaxGain\": 8.5 }", &tuning));

		CHECK(!parse("{ \"stages\": 4, \"ccmOffset\": [0, 0, 0],"
			     " \"anrGains\": [ { \"gain\": 1, \"controls\": ["
			     " { \"offset\": 8, \"values\": [1] }, { \"offset\": 8, \"values\": [2] },"
			     " { \"offset\": 9, \"values\": [3] } ] },"
			     " { \"gain\": 2.5, \"controls\": [ { \"offset\": 8, \"values\": [4] },"
			     " { \"offset\": 9, \"values\": [5, 6] } ] } ] }",
			     &tuning));
		CHECK(tuning.controls.empty());
		CHECK(tuning.anrGains.size() == 2);
		CHECK(tuning.anrGains[0].gain == 1.0);
		CHECK(tuning.anrGains[0].controls.size() == 2);
		CHECK((tuning.anrGains[0].controls[0].values == std::vector<int32_t>{ 1, 2 }));
		CHECK(tuning.anrGains[0].controls[1].offset == 9);
		CHECK(tuning.anrGains[1].gain == 2.5);
		CHECK((tuning.anrGains[1].controls[0].values == std::vector<int32_t>{ 4 }));
		CHECK((tuning.anrGains[1].controls[1].values == std::vector<int32_t>{ 5, 6 }));
		CHECK(!tuning.pyramid && tuning.anrGains[0].first.empty());

		/* The video mode has other settings for a frame without a previous one. */
		CHECK(!parse("{ \"stages\": 255, \"ccmOffset\": [0, 0, 0], \"pyramid\": true,"
			     " \"anrGains\": [ { \"gain\": 1, \"controls\": ["
			     " { \"offset\": 12, \"values\": [1, 2] } ], \"first\": ["
			     " { \"offset\": 12, \"values\": [3, 4] } ] } ] }", &tuning));
		CHECK(tuning.pyramid && tuning.anrGains[0].first.size() == 1);
		CHECK(tuning.ccmScale == 1);
		CHECK((tuning.anrGains[0].first[0].values == std::vector<int32_t>{ 3, 4 }));

		const char *bad[] = {
			"{ \"gain\": 2, \"controls\": [ { \"offset\": 8, \"values\": [1] } ] },"
			" { \"gain\": 2, \"controls\": [ { \"offset\": 8, \"values\": [1] } ] }",
			"{ \"gain\": 0, \"controls\": [ { \"offset\": 8, \"values\": [1] } ] }",
			"{ \"controls\": [ { \"offset\": 8, \"values\": [1] } ] }",
			"{ \"gain\": 1 }",
			"{ \"gain\": 1, \"controls\": [ { \"offset\": 1, \"values\": [1] } ] }",
			/* a node without a control of the first node */
			"{ \"gain\": 1, \"controls\": [ { \"offset\": 8, \"values\": [1] },"
			" { \"offset\": 9, \"values\": [1] } ] },"
			" { \"gain\": 2, \"controls\": [ { \"offset\": 8, \"values\": [1] } ] }",
		};
		for (const char *nodes : bad)
			CHECK(parse(std::string("{ \"stages\": 4, \"ccmOffset\": [0, 0, 0], \"anrGains\": [ ") +
				    nodes + " ] }", &tuning));

		/* Lux and CCT regions: blended between two, then rounded. */
		const std::string luxHead = "{ \"stages\": 4, \"ccmOffset\": [0, 0, 0], \"triggers\":"
					    " [ { \"offset\": 3, \"lux\": [ ";
		const std::string day = "{ \"range\": [1, 100], \"ccts\": ["
					" { \"range\": [1, 3000], \"values\": [10, -10.5] },"
					" { \"range\": [4000, 9999], \"values\": [20, 0] } ] }";
		const std::string night = "{ \"range\": [200, 999], \"ccts\": ["
					  " { \"range\": [1, 9999], \"values\": [40, 100] } ] }";
		CHECK(!parse(luxHead + day + ", " + night + " ] } ] }", &tuning));
		CHECK(tuning.triggers.size() == 1 && tuning.triggers[0].offset == 3);
		const std::tuple<double, double, std::vector<int32_t>> luxCases[] = {
			{ 0, 0, { 10, -11 } }, { 50, 3000, { 10, -11 } }, { 100, 3500, { 15, -5 } },
			{ 100, 9999, { 20, 0 } }, { 150, 5000, { 30, 50 } },
			{ 150, 1000, { 25, 45 } }, { 200, 1000, { 40, 100 } },
			{ 5000, 20000, { 40, 100 } },
		};
		for (const auto &[lux, cct, values] : luxCases)
			CHECK(ipeTriggerValues(tuning.triggers[0], lux, cct) == values);
		for (const std::string &wrong : { night + ", " + day, std::string(),
						  std::string("{ \"range\": [1, 100] }"),
						  day + ", { \"range\": [200, 999], \"ccts\": ["
							" { \"range\": [1, 9999], \"values\": [1] } ] }" })
			CHECK(parse(luxHead + wrong + " ] } ] }", &tuning));

		/* Float32 gain bits 1.0, 2.0, 4.0. The first curve spans two YAML rows. */
		std::string base = R"({"stages":47,"ccmOffset":[0,0,0],"controls":[{"offset":9,"values":[0)";
		for (unsigned int i = 1; i < 327; i++)
			base += ",0";
		base += R"(]}],"anrSteps":)";
		CHECK(!parse(base + "[[0,1065353216,0,1073741824,-1],[0,1082130432,2],"
				    "[326,1065353216,0,1073741824,3]]}", &tuning));
		CHECK(tuning.anrSteps.size() == 2);
		auto regs = tuning.controls[0].values;
		CHECK(!ipeAnrUpdate(tuning.anrSteps, 1.999f, regs));
		CHECK(ipeAnrUpdate(tuning.anrSteps, 2, regs));
		CHECK(regs.front() == -1 && regs.back() == 3);
		CHECK(!ipeAnrUpdate(tuning.anrSteps, 3, regs));
		CHECK(ipeAnrUpdate(tuning.anrSteps, 128, regs));
		CHECK(regs.front() == 2 && regs.back() == 3);
		CHECK(ipeAnrUpdate(tuning.anrSteps, 0.5f, regs));
		CHECK(regs == tuning.controls[0].values);
		for (const char *invalid : {
			     "[]", "{}", "[[]]", "[[0,1065353216]]",
			     "[[-1,1065353216,0]]", "[[327,1065353216,0]]",
			     "[[0,1065353216,1]]", "[[0,1073741824,0]]",
			     "[[0,1065353216,0,2139095040,0]]",
			     "[[0,1065353216,0,2143289344,0]]",
			     "[[0,1065353216,0],[0,1065353216,0]]",
			     "[[1,1065353216,0],[0,1065353216,0]]",
		     })
			CHECK(parse(base + invalid + "}", &tuning));
		CHECK(parse(R"({"stages":47,"ccmOffset":[0,0,0],"anrSteps":[[0,1065353216,0]]})",
			    &tuning));

		/* The nearest node in log2 gain. */
		std::vector<IpeTuning::GainNode> nodes = { { 1, {} }, { 2, {} }, { 4, {} } };
		CHECK(ipeAnrIndex(nodes, 0.5) == 0);
		CHECK(ipeAnrIndex(nodes, 1.4) == 0);
		CHECK(ipeAnrIndex(nodes, 1.5) == 1);
		CHECK(ipeAnrIndex(nodes, 2.0) == 1);
		CHECK(ipeAnrIndex(nodes, 3.0) == 2);
		CHECK(ipeAnrIndex(nodes, 100.0) == 2);
		CHECK(ipeAnrIndex({ { 8, {} } }, 1.0) == 0);

		/* Preview and video bypass the RNF and filter 2, nothing else. */
		IpeTuning still;
		still.controls = { { 8, { 1, 0, 0, 0, 0, 7 } }, { 6, { 0, 0, 0, 0 } } };
		still.anrGains = { { 1, { { 8, { 1, 0, 0, 0, 0, 9 } } } } };
		ipeAnrRealtime(&still);
		CHECK((still.controls[0].values == std::vector<int32_t>{ 1, 1, 1, 1, 0, 7 }));
		CHECK((still.controls[1].values == std::vector<int32_t>{ 0, 0, 0, 0 }));
		CHECK((still.anrGains[0].controls[0].values == std::vector<int32_t>{ 1, 1, 1, 1, 0, 9 }));
		still.controls[0].values = { 1, 1, 1, 0, 0, 7 };
		still.pyramid = true;
		ipeAnrRealtime(&still);
		CHECK((still.controls[0].values == std::vector<int32_t>{ 1, 1, 1, 0, 0, 7 }));

		/* The IPE tuning is searched like the IPA tuning: config paths first. */
		char dir[] = "/tmp/camss-ipe-conf-XXXXXX";
		CHECK(mkdtemp(dir));
		const std::string sub = std::string(dir) + "/camss";
		const std::string file = sub + "/imx363.yaml";
		CHECK(!mkdir(sub.c_str(), 0700));
		std::ofstream(file) << "{}";
		setenv("LIBCAMERA_IPA_CONFIG_PATH", (std::string("/nonexistent:") + dir).c_str(), 1);
		std::string found = findIpeTuning(GlobalConfiguration(), "imx363.yaml");
		/* A processed size takes its own file if there is a valid one. */
		const std::string sized = sub + "/imx363-ipe-2016x1512.yaml";
		std::ofstream(sized) << "{ \"stages\": 175, \"ccmOffset\": [0, 0, 0] }";
		std::optional<IpeTuning> bySize =
			findIpeSizeTuning(GlobalConfiguration(), "imx363", { 2016, 1512 }, false);
		std::optional<IpeTuning> other =
			findIpeSizeTuning(GlobalConfiguration(), "imx363", { 4032, 3024 }, false);
		/* A still prefers its own file and takes the size's without one. */
		std::optional<IpeTuning> noStill =
			findIpeSizeTuning(GlobalConfiguration(), "imx363", { 2016, 1512 }, true);
		const std::string stillFile = sub + "/imx363-ipe-2016x1512-still.yaml";
		std::ofstream(stillFile) << "{ \"stages\": 47, \"ccmOffset\": [0, 0, 0] }";
		std::optional<IpeTuning> withStill =
			findIpeSizeTuning(GlobalConfiguration(), "imx363", { 2016, 1512 }, true);
		unlink(stillFile.c_str());
		CHECK(noStill && noStill->stages == 175 && withStill && withStill->stages == 47);
		/* The video mode has a file of its own and no other to fall back to. */
		CHECK(!findIpeVideoTuning(GlobalConfiguration(), "imx363", { 2016, 1512 }));
		const std::string videoFile = sub + "/imx363-ipe-2016x1512-video.yaml";
		std::ofstream(videoFile) << "{ \"stages\": 255, \"ccmOffset\": [0, 0, 0], \"pyramid\": true }";
		std::optional<IpeTuning> video =
			findIpeVideoTuning(GlobalConfiguration(), "imx363", { 2016, 1512 });
		unlink(videoFile.c_str());
		CHECK(video && video->pyramid && video->stages == 255);
		std::ofstream(sized) << "{ \"stages\": 175 }";
		std::optional<IpeTuning> invalid =
			findIpeSizeTuning(GlobalConfiguration(), "imx363", { 2016, 1512 }, false);
		unlink(sized.c_str());
		unlink(file.c_str());
		rmdir(sub.c_str());
		rmdir(dir);
		CHECK(found == file);
		CHECK(bySize && bySize->stages == 175);
		CHECK(!other && !invalid);
		/* No device tuning is shipped in this source distribution. */
		unsetenv("LIBCAMERA_IPA_CONFIG_PATH");
		CHECK(findIpeTuning(GlobalConfiguration(), "imx363.yaml").empty());
		CHECK(findIpeTuning(GlobalConfiguration(), "none-ipe.yaml").empty());

		/* The temporal filter (bit 7) is off only for a still above 1920x1440. */
		CHECK(!ipeExposureJump(0, 100));
		CHECK(!ipeExposureJump(100, 0));
		CHECK(!ipeExposureJump(100, 199));
		CHECK(!ipeExposureJump(199, 100));
		CHECK(ipeExposureJump(100, 200));
		CHECK(ipeExposureJump(200, 100));
		CHECK(ipeExposureJump(100, 650));

		IpeTuning withTf;
		withTf.stages = 0xaf;
		CHECK(ipeStages(withTf, false, { 4032, 3024 }) == 0xaf);
		CHECK(ipeStages(withTf, true, { 4032, 3024 }) == 0x2f);
		CHECK(ipeStages(withTf, true, { 1920, 1440 }) == 0xaf);
		CHECK(ipeStages(withTf, true, { 1920, 1442 }) == 0x2f);
		CHECK(ipeStages(withTf, true, { 2016, 1080 }) == 0x2f);

		return TestPass;
	}
};

TEST_REGISTER(CamssIpeTest)
