/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * CAMSS Titan 170 PIX mode selection, ISP parameter serialization and the
 * autofocus measure
 */

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <set>
#include <stdlib.h>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "camss_isp.h"
#include "test.h"

using namespace libcamera;
using namespace libcamera::camss;

#define CHECK(condition) do { if (!(condition)) { \
	std::cerr << __LINE__ << ": " << #condition << std::endl; return TestFail; \
} } while (0)

namespace {

uint32_t read32(const std::vector<uint8_t> &data, size_t offset)
{
	return data[offset] | data[offset + 1] << 8 | data[offset + 2] << 16 |
	       static_cast<uint32_t>(data[offset + 3]) << 24;
}

uint16_t read16(const std::vector<uint8_t> &data, size_t offset)
{
	return data[offset] | data[offset + 1] << 8;
}

/* Distinct entries expose the hardware G, B, R column-major ordering. */
IspParams permutedParams()
{
	IspParams params = defaultIspParams();
	params.wbGains = { 1.5, 1.0, 2.0 };
	for (unsigned int i = 0; i < 9; i++)
		params.ccm[i] = (i + 1) / 128.0;
	params.ccm[8] = -1 / 128.0;
	for (std::array<uint16_t, 65> &curve : params.gamma)
		for (unsigned int i = 0; i < 65; i++)
			curve[i] = std::min(i * 16, 1023u);
	return params;
}

/*
 * Distinct values in the Bayer-stage fields expose their packing order. The
 * same values feed tools/camss_params.py in patches/tests/camss-params-0032.py.
 */
IspParams bayerParams()
{
	IspParams params = permutedParams();

	AbfParams &abf = params.abf.emplace();
	for (unsigned int i = 0; i < 64; i++) {
		abf.noiseBase[i] = 511 - i;
		abf.noiseDelta[i] = i;
	}
	abf.rSquareInit = 1318096;
	abf.radialAnchor = { 0, 655, 1474, 2620 };
	abf.bx = -1000;
	abf.by = -564;
	abf.blackLevel = 514;
	abf.bpcOffset = 64;
	abf.noiseAnchor = 60;
	abf.noiseGap = 64;
	abf.noiseLo = { 205, 128 };
	abf.noiseSlope = { -3, 4 };
	abf.radialBase = { 255, 254, 253, 252, 251, 250, 249, 248 };
	abf.radialSlope = { 200, 160, 228, 177, 201, 161, 229, 178 };
	abf.radialShift = { 15, 14, 13, 12, 11, 10, 9, 8 };
	abf.curveOffset = { 0, 1, 2, 3 };
	abf.noiseShift = { 10, 9 };
	abf.rSquareShift = 8;
	abf.pixelMatch = { 1, 2 };
	abf.distance = { 3, 2, 1, 4, 1, 0 };
	abf.fmax = 8;
	abf.fmin = 7;
	abf.maxShift = 4;
	abf.minShift = 3;
	abf.crossPlane = 1;
	abf.singleBpc = 0;

	BpcParams &bpc = params.bpc.emplace();
	bpc.ratioQ12 = { 5603, 10289, 2994, 1631 };
	bpc.blackLevel = 514;
	bpc.bpcOffset = 128;
	bpc.bccOffset = 129;
	bpc.threshold = 130;
	bpc.hotDisabled = 1;
	bpc.coldDisabled = 0;
	bpc.sameChannel = 1;
	bpc.fmax = 64;
	bpc.fmin = 63;

	params.demux = DemuxParams{ { 1057, 1058, 1059, 1060 }, 514 };

	LscParams &lsc = params.lsc.emplace();
	lsc.subgridWidth = 32;
	lsc.subgridHeight = 24;
	lsc.offsetX = 12;
	lsc.offsetY = 6;
	lsc.interpolationFactor = 1;

	LinearizationParams &linearization = params.linearization.emplace();
	for (unsigned int c = 0; c < 4; c++) {
		for (unsigned int i = 0; i < kLscNodes; i++)
			lsc.gains[c][i] = 1024 + 4 * i + c;
		for (unsigned int i = 0; i < 8; i++)
			linearization.knee[c][i] = 512 + 1000 * i + c;
		for (unsigned int i = 0; i < 9; i++) {
			linearization.base[c][i] = 100 * i + c;
			linearization.slopeQ11[c][i] = 2048 + 16 * i + c;
		}
	}

	params.bls = BlsParams{ 514, 2114, { 1, 2, 3, 4 } };

	return params;
}

/* A live update of the white balance with the noise filter and lens shading */
IspParams bayerLiveParams()
{
	IspParams params = bayerParams();
	params.demux.reset();
	params.linearization.reset();
	params.bls.reset();
	return params;
}

/*
 * Distinct GTM fields at both ends of their ranges over the default colour.
 * The same values feed tools/camss_params.py in patches/tests/camss-params-0034.py.
 */
IspParams gtmParams()
{
	IspParams params = defaultIspParams();
	GtmParams &gtm = params.gtm.emplace();
	for (unsigned int i = 0; i < 64; i++) {
		gtm.base[i] = 4096 + 37 * i;
		gtm.slope[i] = (i & 1 ? 1 : -1) * static_cast<int32_t>(1000 * i + 7);
	}
	gtm.base[63] = 0x3ffff;
	gtm.slope[0] = -(1 << 25);
	gtm.slope[63] = (1 << 25) - 1;
	return params;
}

} /* namespace */

/*
 * The phase-detect route as the kernel has it (camss of the sunfish tree), not as
 * one would think: csid_try_format() copies the sink to every source pad,
 * video_mbus_to_pix_mp() makes a buffer of the pad's size with 16-byte aligned
 * lines, and video_buf_prepare() reports all of it as used. The RDI numbers the
 * buffers it filled, from its own start (vfe_isr_wm_done()).
 */
struct PdDriver {
	PdDriver(const Size &sink)
		: pad(sink), video(pad), stride((pad.width / 4 * 5 + 15) / 16 * 16),
		  length(stride * pad.height)
	{
	}

	Size pad, video;
	unsigned int stride;
	uint32_t length;
};

class CamssIspTest : public Test
{
	int phaseRoute()
	{
		/* Both sizes as in the log of the phone, 2026-12-22 */
		for (const Size &mode : { Size(2016, 1512), Size(2016, 1136), Size(4032, 2272),
					  Size(4032, 3024) }) {
			const PdDriver pd(mode);
			CHECK(pdCaptureValid(mode, pd.pad, pd.video, pd.stride, pd.length));
			CHECK(!pdCaptureValid(mode, pd.pad, pd.video, mode.width, pd.length));
			CHECK(!pdCaptureValid(mode, pd.pad, pd.video, pd.stride,
					      pd.stride * (mode.height / 4) - 1));
			CHECK(!pdCaptureValid(mode, { 1920, 1080 }, pd.video, pd.stride, pd.length));
		}

		/*
		 * PD starts three frames after the image and loses frame 20 for want of a
		 * buffer. It completes 2 ms after the statistics or 3 ms before.
		 */
		for (uint64_t period : { 16'666'667ull, 33'333'333ull }) {
			for (int64_t late : { 2'000'000ll, -3'000'000ll }) {
				unsigned int sequence = 0;
				for (uint32_t frame = 3; frame < 40; frame++) {
					if (frame == 20)
						continue;
					const uint64_t stats = 1'000'000'000 + frame * period;
					const uint64_t time = stats + late;
					CHECK(sequence++ != frame);
					CHECK(pdFrame(time, frame, stats, period) == frame);
					/* The statistics of this frame still to come, or lost */
					CHECK(pdFrame(time, frame - 1, stats - period, period) == frame);
				}
			}
		}
		CHECK(!pdFrame(5, 0, 5, 0));
		CHECK(!pdFrame(1'000'000'000, 0, 1'100'000'000, 33'333'333));

		CHECK(afPauseState(false, controls::AfStateScanning) == controls::AfPauseStateRunning);
		CHECK(afPauseState(true, controls::AfStateScanning) == controls::AfPauseStatePausing);
		CHECK(afPauseState(true, controls::AfStateFocused) == controls::AfPauseStatePaused);
		return TestPass;
	}

	int sensorProfiles()
	{
		CHECK(hybridFocusMode("imx363", { 2016, 1512 }, false));
		CHECK(!hybridFocusMode("imx355", { 2016, 1512 }, false));
		CHECK(!hybridFocusMode("imx363", { 2016, 1512 }, true));
		CHECK(hybridFocusMode("imx363", { 2016, 1136 }, false));
		CHECK(hybridFocusMode("imx363", { 4032, 2272 }, false));
		CHECK(!hybridFocusMode("imx363", { 4032, 3024 }, false));
		CHECK(hybridFocusMode("imx363", { 4032, 3024 }, false, true));
		CHECK(!hybridFocusMode("imx355", { 4032, 3024 }, false, true));

		auto pixel = selectSensorProfile("imx363", "");
		CHECK(pixel && !pixel->fixedDiagnostic && pixel->ife == 0);
		CHECK(pixel->gainModel == SensorGainModel::Reciprocal512);
		auto pixelFront = selectSensorProfile("imx355", "");
		CHECK(pixelFront && !pixelFront->fixedDiagnostic && pixelFront->raw);
		CHECK(pixelFront->gainModel == SensorGainModel::Reciprocal1024 && pixelFront->ife == 1);

		/* One match enumerates both Pixel cameras on disjoint IFE resources. */
		std::set<unsigned int> ifes;
		for (const std::string model : { "imx363", "imx355" }) {
			auto profile = selectSensorProfile(model, "");
			CHECK(profile && ifes.insert(profile->ife).second);
		}
		CHECK(ifes.size() == 2);
		CHECK(csidEntityName(pixel->ife) == "msm_csid0");
		CHECK(vfePixEntityName(pixel->ife) == "msm_vfe0_pix");
		CHECK(vfeRdiEntityName(pixel->ife) == "msm_vfe0_rdi0");
		CHECK(csidEntityName(pixelFront->ife) == "msm_csid1");
		CHECK(vfePixEntityName(pixelFront->ife) == "msm_vfe1_pix");
		CHECK(vfeRdiEntityName(pixelFront->ife) == "msm_vfe1_rdi0");
		CHECK(vfeVideoEntityName(pixelFront->ife) == "msm_vfe1_video3");
		CHECK(vfeParamsEntityName(pixelFront->ife) == "msm_vfe1_params");
		CHECK(vfeStatsEntityName(pixelFront->ife) == "msm_vfe1_stats");
		std::set<std::string> routeEntities;
		for (auto profile : { pixel, pixelFront }) {
			for (const std::string &entity : {
				     csidEntityName(profile->ife), vfePixEntityName(profile->ife),
				     vfeRdiEntityName(profile->ife), vfeVideoEntityName(profile->ife),
				     vfeParamsEntityName(profile->ife), vfeStatsEntityName(profile->ife) })
				CHECK(routeEntities.insert(entity).second);
		}
		CHECK(routeEntities.size() == 12);
		/* The legacy single-sensor override keeps its original IFE0 route. */
		auto selectedFront = selectSensorProfile("imx355", "imx355");
		CHECK(selectedFront && !selectedFront->raw && selectedFront->ife == 0);
		CHECK(!selectSensorProfile("imx355", "imx616"));
		CHECK(!selectSensorProfile("imx363", "imx616"));
		for (int32_t code = 0; code <= 448; code++) {
			double gain = sensorGain(pixel->gainModel, code);
			auto converted = sensorGainCode(pixel->gainModel, gain, 0, 448);
			CHECK(converted && std::abs(*converted - code) <= 1);
		}
		CHECK(sensorGain(pixel->gainModel, 0) == 1.0);
		CHECK(sensorGain(pixel->gainModel, 448) == 8.0);
		/* Native stock CalculateExposure truncates after float-to-double conversion. */
		CHECK(sensorGainCode(pixel->gainModel, 1.1f, 0, 448) == 46);
		CHECK(sensorGainCode(pixel->gainModel, 1.5f, 0, 448) == 170);
		CHECK(sensorGainCode(pixel->gainModel, -1.0, 0, 448) == 0);
		CHECK(sensorGainCode(pixel->gainModel, 100.0, 0, 448) == 448);
		CHECK(sensorGainRangeValid(pixel->gainModel, 0, 448));
		CHECK(!sensorGainRangeValid(pixel->gainModel, 0, 449));
		CHECK(!sensorGainRangeValid(pixel->gainModel, 0, 512));
		CHECK(!sensorGainRangeValid(pixel->gainModel, 0, 960));
		CHECK(!sensorGainCode(pixel->gainModel, 2.0, 0, 960));
		CHECK(!sensorGainCode(pixel->gainModel, INFINITY, 0, 448));
		CHECK(!sensorGainCode(pixel->gainModel, NAN, 0, 448));

		auto pixelModes = pixModes({ { 2016, 1512 }, { 4032, 3024 } }, { 4920, 4096 });
		CHECK(pixelModes.size() == 2);
		CHECK(pixelModes[0].sensorSize == Size(2016, 1512));
		CHECK(pixelModes[0].outputSize == Size(2016, 1512));
		CHECK(pixelModes[1].sensorSize == Size(4032, 3024));
		CHECK(pixelModes[1].outputSize == Size(4032, 3024));
		CHECK(selectPixMode(pixelModes, { 1920, 1080 }) == &pixelModes[0]);
		{
			/* 240 fps: its size only, and nothing else changes. */
			auto fast = pixModes({ { 2016, 1512 }, { 2016, 1136 }, { 4032, 3024 } }, { 4920, 4096 });
			const auto before = fast;
			addFastMode(fast);
			CHECK(fast.size() == 4 && fast.front().outputSize == before.front().outputSize &&
			      fast.back().outputSize == before.back().outputSize);
			const PixMode *mode = selectPixMode(fast, { 1280, 720 });
			CHECK(mode->fast && mode->sensorSize == Size(2016, 1136) && mode->outputSize == Size(1280, 720));
			for (const Size &size : { Size(640, 480), Size(1280, 721), Size(2016, 1136), Size(9999, 9999) }) {
				mode = selectPixMode(fast, size);
				CHECK(!mode->fast && mode->outputSize == selectPixMode(before, size)->outputSize);
			}
			addFastMode(fast);
			CHECK(fast.size() == 4);
		}
		{
			/* 1080p30 from the full width: no size that was there changes. */
			const Size full{ 4032, 2272 }, out{ 2400, 1352 };
			auto wide = pixModes({ { 2016, 1512 }, { 2016, 1136 }, full, { 4032, 3024 } }, { 4920, 4096 });
			const auto before = wide;
			addWideMode(wide);
			addWideMode(wide);
			CHECK(wide.size() == before.size() + 1);
			CHECK(std::is_sorted(wide.begin(), wide.end(), [](const PixMode &a, const PixMode &b) {
				return a.outputSize < b.outputSize;
			}));
			const PixMode *mode = selectPixMode(wide, out);
			CHECK(mode->sensorSize == full && mode->outputSize == out && mode->wide && mode->scaled() && !mode->fast);
			for (const Size &size : { Size(640, 480), Size(1920, 1080), Size(2016, 1512), full, Size(4032, 3024), Size(9999, 9999) }) {
				mode = selectPixMode(wide, size);
				CHECK(!mode->wide && mode->outputSize == selectPixMode(before, size)->outputSize);
			}
			auto none = pixModes({ { 2016, 1512 }, { 4032, 3024 } }, { 4920, 4096 });
			addWideMode(none);
			CHECK(none.size() == 2);

			/* The link: the last one for 240 fps, the middle of three for this. */
			const std::vector<ControlValue> two{ int32_t{ 0 }, int32_t{ 1 } }, three{ int32_t{ 0 }, int32_t{ 1 }, int32_t{ 2 } };
			const PixMode slow{ full, full }, fast{ { 2016, 1136 }, { 1280, 720 }, true }, fullWidth{ full, out, false, true };
			CHECK(!sensorLink(slow, three) && !sensorLink(fullWidth, two) && !sensorLink(fast, {}));
			CHECK(sensorLink(fast, two) == 1 && sensorLink(fast, three) == 2 && sensorLink(fullWidth, three) == 1);
		}
		CHECK(selectPixMode(pixelModes, { 4032, 3024 }) == &pixelModes[1]);

		/* Beside a raw stream: scaled to a known output of the same aspect only */
		pixelModes = pixModes({ { 2016, 1512 }, { 2016, 1136 }, { 4032, 3024 } }, { 4920, 4096 });
		const PixMode full = pixelModes.back();
		CHECK(!full.scaled());
		PixMode side = sidePixMode(pixelModes, full, { 2016, 1512 });
		CHECK(side.scaled() && side.sensorSize == Size(4032, 3024) &&
		      side.outputSize == Size(2016, 1512));
		for (const Size &size : { Size(4032, 3024), Size(2016, 1136), Size(1024, 768), Size() })
			CHECK(sidePixMode(pixelModes, full, size).outputSize == full.outputSize);
		auto frontModes = pixModes({ { 3264, 2448 }, { 3280, 2464 } }, { 4920, 4096 });
		side = sidePixMode(frontModes, frontModes.back(), { 3264, 2448 });
		CHECK(side.sensorSize == Size(3280, 2464) && side.outputSize == Size(3264, 2448));
		CHECK(pixStride(2016, false) == 2016 && pixStride(2016, true) == 2048);
		CHECK(pixStride(1920, false) == 1920 && pixStride(1920, true) == 1920);
		CHECK(pixPadded({ 2016, 1136 }, 2048) && !pixPadded({ 2016, 1136 }, 2016));
		/* Nobody asked, or the stride is left over from another size. */
		CHECK(!pixPadded({ 2016, 1136 }, 0) && !pixPadded({ 2016, 1136 }, 4032));
		CHECK(!pixPadded({ 1920, 1080 }, 1920));
		CHECK(rawStride(4032, 10) == 5040);
		CHECK(rawStride(3280, 10) == 4112);
		CHECK(rawStride(2016, 10) == 2528);

		auto pixelParams = sensorIspParams("imx363");
		CHECK((pixelParams.wbGains == std::array<double, 3>({ 1.0, 1.0, 1.0 })));
		CHECK(pixelParams.gamma[0][0] == 0 && pixelParams.gamma[0][64] == 1023);
		CHECK(pixelParams.gamma[0][1] == 135);
		CHECK(pixelParams.gamma[0][32] == 753);
		CHECK(std::is_sorted(pixelParams.gamma[0].begin(), pixelParams.gamma[0].end()));
		CHECK(pixelParams.gamma[0] == pixelParams.gamma[1]);
		CHECK(pixelParams.gamma[1] == pixelParams.gamma[2]);
		CHECK(sensorIspParams("s5kgw1p").gamma == defaultIspParams().gamma);

		auto main = selectSensorProfile("s5kgw1p", "");
		CHECK(main && main->gainModel == SensorGainModel::Linear32 && !main->fixedDiagnostic);
		CHECK(!selectSensorProfile("imx616", ""));
		CHECK(!selectSensorProfile("s5k3l6xx", ""));
		CHECK(!selectSensorProfile("s5kgw1p", "imx616"));
		CHECK(!selectSensorProfile("s5k3l6xx", "imx616"));
		CHECK(!selectSensorProfile("imx616", "unknown"));
		auto front = selectSensorProfile("imx616", "imx616");
		CHECK(front && front->gainModel == SensorGainModel::Reciprocal1024 && front->fixedDiagnostic);
		auto uw = selectSensorProfile("s5k3l6xx", "s5k3l6xx");
		CHECK(uw && uw->gainModel == SensorGainModel::Linear32 && uw->fixedDiagnostic);
		CHECK(!selectSensorProfile("s5kgw1p", "s5k3l6xx"));
		CHECK(!selectSensorProfile("imx616", "s5k3l6xx"));

		/* Vendor/helper reference points: gain=1024/(1024-code). */
		for (auto [gain, code] : std::array<std::pair<double, int32_t>, 4>{
				 { { 2, 512 }, { 4, 768 }, { 8, 896 }, { 16, 960 } } }) {
			CHECK(sensorGain(front->gainModel, code) == gain);
			CHECK(sensorGainCode(front->gainModel, gain, 112, 960) == code);
		}
		CHECK(std::abs(sensorGain(front->gainModel, 112) - 1.1228070175438596) < 1e-12);
		for (int32_t code = 112; code <= 960; code++)
			CHECK(sensorGainCode(front->gainModel, sensorGain(front->gainModel, code), 112, 960) == code);
		CHECK(sensorGainCode(front->gainModel, -1, 112, 960) == 112);
		CHECK(sensorGainCode(front->gainModel, std::numeric_limits<double>::max(), 112, 960) == 960);
		CHECK(!sensorGainCode(front->gainModel, INFINITY, 112, 960));
		CHECK(!sensorGainCode(front->gainModel, NAN, 112, 960));
		CHECK(!sensorGainCode(front->gainModel, 2, 112, 1024));
		CHECK(!sensorGainCode(front->gainModel, 2, 960, 112));
		for (int32_t code = 32; code <= 1024; code++) {
			CHECK(sensorGain(main->gainModel, code) == code / 32.0);
			CHECK(sensorGainCode(main->gainModel, code / 32.0, 32, 1024) == code);
		}
		CHECK(sensorGainCode(main->gainModel, std::numeric_limits<double>::max(), 32, 1024) == 1024);

		auto modes = pixModes({ { 1632, 1224 }, { 3264, 2448 } }, { 4920, 4096 });
		CHECK(modes.size() == 2 && modes[0].outputSize == Size(1632, 1224));
		CHECK(modes[1].outputSize == Size(3264, 2448));
		modes = pixModes({ { 2000, 1500 }, { 4000, 3000 } }, { 4920, 4096 });
		CHECK(modes.size() == 2 && modes[0].outputSize == Size(2000, 1500));
		CHECK(modes[1].outputSize == Size(4000, 3000));
		return TestPass;
	}
protected:
	int modes()
	{
		const Size maxInput{ 4920, 4096 };

		/* The a52q S5KGW1P modes: full array scaled, binned 1:1. */
		std::vector<PixMode> modes = pixModes({ { 4624, 3468 }, { 2000, 1128 } }, maxInput);
		CHECK(modes.size() == 2);
		CHECK(modes[0].sensorSize == Size(2000, 1128));
		CHECK(modes[0].outputSize == Size(2000, 1128));
		CHECK(modes[1].sensorSize == Size(4624, 3468));
		CHECK(modes[1].outputSize == Size(4096, 3072));

		/* Unaligned or too wide sensor modes are not usable. */
		CHECK(pixModes({ { 2008, 1128 }, { 2000, 1127 }, { 4928, 3000 } }, maxInput).empty());

		/* Height limited scaling keeps the aspect ratio. */
		modes = pixModes({ { 4000, 6000 } }, { 8192, 8192 });
		CHECK(modes.size() == 1);
		CHECK(modes[0].outputSize == Size(2720, 4096));

		/* Equal outputs keep the smaller sensor mode. */
		modes = pixModes({ { 4640, 3480 }, { 4624, 3468 } }, maxInput);
		CHECK(modes.size() == 1);
		CHECK(modes[0].sensorSize == Size(4624, 3468));

		modes = pixModes({ { 4624, 3468 }, { 2000, 1128 } }, maxInput);
		CHECK(selectPixMode(modes, { 1920, 1080 }) == &modes[0]);
		CHECK(selectPixMode(modes, { 2000, 1128 }) == &modes[0]);
		CHECK(selectPixMode(modes, { 1600, 1200 }) == &modes[1]);
		CHECK(selectPixMode(modes, { 8000, 6000 }) == &modes[1]);
		CHECK(selectPixMode({}, { 2000, 1128 }) == nullptr);

		/* The full mode RAW10 lines as the RDI writes them (stock BPS input). */
		CHECK(rawStride(4624, 10) == 5792 && rawStride(4624, 10) * 3468 == 20086656);
		CHECK(rawStride(2000, 10) == 2512 && rawStride(2002, 10) == 2512);
		CHECK(rawStride(4624, 8) == 4624);

		return TestPass;
	}

	int params()
	{
		std::vector<uint8_t> data = serializeIspParams(defaultIspParams());

		/* Fits the oldest QCIP driver (LEGACY_MAX_SIZE). */
		CHECK(data.size() == 856);
		CHECK(read32(data, 0) == 1);
		CHECK(read32(data, 4) == 848);

		CHECK(read16(data, 8) == 0x8101 && read16(data, 10) == 2 && read32(data, 12) == 32);
		for (unsigned int i = 0; i < 3; i++)
			CHECK(read16(data, 16 + 2 * i) == 1024);

		CHECK(read16(data, 40) == 0x8103 && read16(data, 42) == 2 && read32(data, 44) == 40);
		const std::vector<uint16_t> identity{ 128, 0, 0, 0, 128, 0, 0, 0, 128 };
		for (unsigned int i = 0; i < 9; i++)
			CHECK(read16(data, 48 + 2 * i) == identity[i]);

		CHECK(read16(data, 80) == 0x8109 && read16(data, 82) == 2 && read32(data, 84) == 776);
		CHECK(read32(data, 88) == (0u | 16u << 10));
		CHECK(read32(data, 88 + 4 * 63) == (1007u | 16u << 10));

		/* A live update without gamma: the same blocks, shorter. */
		std::vector<uint8_t> colour = serializeIspParams(defaultIspParams(), false);
		CHECK(colour.size() == 80 && read32(colour, 4) == 72);
		CHECK(std::equal(colour.begin() + 8, colour.end(), data.begin() + 8));

		data = serializeIspParams(permutedParams());
		CHECK(read16(data, 16) == 1024 && read16(data, 18) == 2048 &&
		      read16(data, 20) == 1536);
		const std::vector<uint16_t> permuted{ 5, 8, 2, 6, 0xfff, 3, 4, 7, 1 };
		for (unsigned int i = 0; i < 9; i++)
			CHECK(read16(data, 48 + 2 * i) == permuted[i]);

		IspParams invalid = defaultIspParams();
		invalid.wbGains[0] = 40.0;
		CHECK(serializeIspParams(invalid).empty());
		invalid = defaultIspParams();
		invalid.ccm[0] = 16.0;
		CHECK(serializeIspParams(invalid).empty());
		invalid = defaultIspParams();
		invalid.gamma[1][1] = 600;
		CHECK(serializeIspParams(invalid).empty());

		return TestPass;
	}

	int bayer()
	{
		/* The default parameters carry no Bayer-stage block. */
		CHECK(serializeIspParams(defaultIspParams()).size() == 856);

		/* ABF, BPC, demux, LSC, linearization, BLS, then WB, CCM, gamma. */
		std::vector<uint8_t> data = serializeIspParams(bayerParams());
		const std::vector<std::pair<uint16_t, uint32_t>> blocks{
			{ 0x8008, 344 }, { 0x8007, 40 }, { 0x8006, 24 }, { 0x8004, 1792 },
			{ 0x8003, 288 }, { 0x8002, 32 }, { 0x8101, 32 }, { 0x8103, 40 }, { 0x8109, 776 },
		};
		size_t offset = 8;
		for (const auto &[type, size] : blocks) {
			CHECK(offset + size <= data.size());
			CHECK(read16(data, offset) == type && read16(data, offset + 2) == 2 &&
			      read32(data, offset + 4) == size);
			offset += size;
		}
		CHECK(offset == data.size() && read32(data, 4) == data.size() - 8);

		/* Spot checks of the field layouts against qcom-camss-config.h */
		CHECK(read16(data, 8 + 8) == 511 && read16(data, 8 + 136 + 2) == 1);
		CHECK(read32(data, 8 + 264) == 1318096);
		CHECK(read16(data, 8 + 276) == static_cast<uint16_t>(-1000));
		CHECK(data[8 + 296] == 255 && data[8 + 340] == 0 && data[8 + 341] == 0);
		size_t bpc = 8 + 344;
		CHECK(read32(data, bpc + 8) == 5603 && read16(data, bpc + 24) == 514);
		CHECK(data[bpc + 32] == 1 && data[bpc + 35] == 64 && data[bpc + 36] == 63);
		size_t demux = bpc + 40;
		CHECK(read16(data, demux + 8) == 1057 && read16(data, demux + 16) == 514);
		size_t lsc = demux + 24;
		CHECK(read16(data, lsc + 8) == 32 && read16(data, lsc + 14) == 6 && data[lsc + 16] == 1);
		CHECK(read16(data, lsc + 24) == 1024 && read16(data, lsc + 24 + 2 * kLscNodes) == 1025);
		size_t linearization = lsc + 1792;
		CHECK(read16(data, linearization + 8 + 16) == 513);
		CHECK(read32(data, linearization + 144) == 2048);
		size_t bls = linearization + 288;
		CHECK(read16(data, bls + 8) == 514 && read32(data, bls + 12) == 2114 &&
		      read16(data, bls + 16) == 1);

		/* A live update without the fixed black processing and gamma */
		std::vector<uint8_t> live = serializeIspParams(bayerLiveParams(), false);
		CHECK(live.size() == 8 + 344 + 40 + 1792 + 32 + 40);

		/* Computed fields out of the hardware range fail. */
		IspParams invalid = bayerParams();
		invalid.lsc->gains[2][7] = 1023;
		CHECK(serializeIspParams(invalid).empty());
		invalid = bayerParams();
		invalid.bpc->ratioQ12[1] = 127;
		CHECK(serializeIspParams(invalid).empty());

		/* The black processing level model (tools/camss_signal.py). */
		IspParams black = defaultIspParams();
		CHECK(bayerLevel(black, 0, 1024) == 1024);
		black.bls = BlsParams{ 1024, 2048, { 0, 0, 0, 0 } };
		CHECK(bayerLevel(black, 0, 1024) == 0 && bayerLevel(black, 0, 4096) == 3072);
		/* Thresholds are in R, B, Gr, Gb order, Gb here. */
		black.bls->thresholds = { 0, 0, 0, 100 };
		CHECK(bayerLevel(black, 2, 1100) == 0 && bayerLevel(black, 3, 1100) == 76);
		black.bls->scaleQ11 = 3072;
		CHECK(bayerLevel(black, 0, 1025) == 2);

		IspParams curve = defaultIspParams();
		curve.linearization = bayerParams().linearization;
		CHECK(bayerLevel(curve, 0, 100) == 100);
		CHECK(bayerLevel(curve, 0, 2536) == 300 + 24 * 2096 / 2048);
		CHECK(bayerLevel(curve, 1, 400) == 1 + 400 * 2049 / 2048);

		IspParams gain = defaultIspParams();
		gain.demux = DemuxParams{ { 2048, 2048, 2048, 2048 }, 100 };
		CHECK(bayerLevel(gain, 0, 150) == 200 && bayerLevel(gain, 0, 50) == 0);
		CHECK(bayerLevel(gain, 3, 16000) == 16383);

		return TestPass;
	}

	/* Let a harness compare the buffers with tools/camss_params.py. */
	int dump()
	{
		const char *dir = getenv("CAMSS_ISP_DUMP_DIR");
		if (!dir)
			return TestPass;

		for (const auto &[name, ispParams, gamma] :
		     { std::tuple{ "default", defaultIspParams(), true },
		       std::tuple{ "permuted", permutedParams(), true },
		       std::tuple{ "bayer", bayerParams(), true },
		       std::tuple{ "bayer-live", bayerLiveParams(), false },
		       std::tuple{ "gtm", gtmParams(), true } }) {
			std::vector<uint8_t> data = serializeIspParams(ispParams, gamma);
			std::ofstream file(std::string(dir) + "/" + name + ".bin",
					   std::ios::binary);
			file.write(reinterpret_cast<const char *>(data.data()), data.size());
			CHECK(file.good());
		}

		return TestPass;
	}

	/* The focus measure prefers sharp frames, at any exposure, cheaply. */
	int focus()
	{
		const Size size(2000, 1128);
		const unsigned int stride = 2000;
		const size_t lumaSize = stride * size.height;
		std::vector<uint8_t> sharp(lumaSize * 3 / 2);
		uint32_t seed = 1;
		for (unsigned int y = 0; y < size.height; y += 4) {
			for (unsigned int x = 0; x < size.width; x += 4) {
				seed = seed * 1103515245 + 12345;
				uint8_t value = 40 + (seed >> 16) % 176;
				for (unsigned int i = 0; i < 16; i++)
					sharp[(y + i / 4) * stride + x + i % 4] = value;
			}
		}

		/* A 7x7 box blur as defocus, and half the exposure */
		std::vector<uint8_t> soft = sharp;
		std::vector<uint8_t> dark = sharp;
		for (unsigned int y = 3; y < size.height - 3; y++) {
			for (unsigned int x = 3; x < size.width - 3; x++) {
				unsigned int sum = 0;
				for (int dy = -3; dy <= 3; dy++)
					for (int dx = -3; dx <= 3; dx++)
						sum += sharp[(y + dy) * stride + x + dx];
				soft[y * stride + x] = sum / 49;
			}
		}
		for (size_t i = 0; i < lumaSize; i++)
			dark[i] = sharp[i] / 2;

		double sharpMeasure = focusMeasure(sharp, size, stride);
		double softMeasure = focusMeasure(soft, size, stride);
		double darkMeasure = focusMeasure(dark, size, stride);
		std::cout << "Focus measure sharp " << sharpMeasure << ", blurred "
			  << softMeasure << ", half exposure " << darkMeasure << std::endl;
		CHECK(sharpMeasure > 4 * softMeasure && softMeasure > 0);
		CHECK(std::abs(darkMeasure / sharpMeasure - 1) < 0.02);

		/* A low-texture still with an off-centre edge and sensor noise. */
		Size full(4032, 3024);
		std::vector<uint8_t> board(full.width * full.height);
		auto edge = [&](int blur, Rectangle roi) {
			uint32_t noise = 17;
			for (unsigned int y = 0; y < full.height; ++y) {
				for (int x = 0; x < static_cast<int>(full.width); ++x) {
					noise = 1664525 * noise + 1013904223;
					int ramp = std::clamp(x - 3350 + blur, 0, 2 * blur);
					board[y * full.width + x] = 50 + 120 * ramp / (2 * blur) +
								   (noise >> 27);
				}
			}
			return focusMeasure(board, full, full.width, roi);
		};
		for (Rectangle roi : { Rectangle(), Rectangle(2960, 1096, 800, 800) }) {
			double crisp = edge(2, roi);
			double blurred = edge(28, roi);
			std::cout << "Still edge " << crisp << " vs " << blurred << std::endl;
			CHECK(crisp > 1.5 * blurred && blurred > 0);
		}

		/* Black, too small or short frames have no measure. */
		std::vector<uint8_t> black(lumaSize);
		CHECK(focusMeasure(black, size, stride) == 0);
		CHECK(focusMeasure(sharp, Size(6, 6), 16) == 0);
		CHECK(focusMeasure(Span<const uint8_t>(sharp).first(lumaSize - 1), size, stride) == 0);
		CHECK(focusMeasure(sharp, size, stride - 16) == 0);

		constexpr unsigned int kRuns = 50;
		double total = 0;
		auto start = std::chrono::steady_clock::now();
		for (unsigned int i = 0; i < kRuns; i++)
			total += focusMeasure(sharp, size, stride);
		auto time = std::chrono::steady_clock::now() - start;
		CHECK(total > 0);
		std::cout << "Focus measure of 2000x1128: "
			  << std::chrono::duration_cast<std::chrono::microseconds>(time).count() / kRuns
			  << " us per frame on this host" << std::endl;

		/*
		 * The worker measures off the calling thread: queueing kRuns
		 * frames takes far less than measuring them, and after flush() the
		 * results have arrived, in order and unchanged.
		 */
		FocusWorker worker;
		std::vector<std::pair<uint32_t, double>> results;
		worker.measured.connect(this, [&](uint32_t sequence, FrameBuffer *, double measure) {
			results.emplace_back(sequence, measure);
		});
		start = std::chrono::steady_clock::now();
		for (unsigned int i = 0; i < kRuns; i++)
			worker.measure(i, nullptr, i % 2 ? soft : sharp, size, stride);
		auto queued = std::chrono::steady_clock::now() - start;
		CHECK(queued < time / 4);
		worker.flush();
		CHECK(results.size() == kRuns);
		for (unsigned int i = 0; i < kRuns; i++)
			CHECK(results[i].first == i &&
			      results[i].second == (i % 2 ? softMeasure : sharpMeasure));

		/* Only the top-left subject has texture, even with row padding. */
		std::vector<uint8_t> split(lumaSize, 64);
		for (unsigned int y = 0; y < 256; ++y)
			for (unsigned int x = 0; x < 256; ++x)
				split[y * stride + x] = 16 + 200 * ((x / 2 + y / 2) % 2);
		CHECK(focusMeasure(split, size, stride) == 0);
		CHECK(focusMeasure(split, size, stride, Rectangle(0, 0, 256, 256)) > 0);
		CHECK(focusMeasure(split, size, stride, Rectangle(-1, -1, 8, 8)) == 0);
		CHECK(focusMeasure(split, size, stride, Rectangle(3, 3, UINT32_MAX, 8)) == 0);
		worker.measure(kRuns, nullptr, split, size, stride, Rectangle(0, 0, 256, 256));
		worker.measure(kRuns + 1, nullptr, split, size, stride, Rectangle(1999, 1127, 1, 1));
		worker.flush();
		CHECK(results.size() == kRuns + 2 && results[kRuns].second > 0 &&
		      results[kRuns + 1].second == 0);

		return TestPass;
	}

	/* GTM leads, as in tools/camss_params.py, and only when set. */
	int gtm()
	{
		std::vector<uint8_t> data = serializeIspParams(gtmParams());
		CHECK(data.size() == 856 + 520 && read32(data, 4) == data.size() - 8);
		CHECK(read16(data, 8) == 0x8009 && read16(data, 10) == 2 && read32(data, 12) == 520);
		CHECK(read32(data, 16) == 4096 && read32(data, 16 + 4 * 63) == 0x3ffff);
		CHECK(read32(data, 16 + 256) == 0xfe000000 && read32(data, 16 + 260) == 1007);
		CHECK(read32(data, 16 + 256 + 4 * 63) == 0x1ffffff);
		CHECK(std::equal(data.begin() + 8 + 520, data.end(),
				 serializeIspParams(defaultIspParams()).begin() + 8));

		IspParams invalid = gtmParams();
		invalid.gtm->base[5] = 0x40000;
		CHECK(serializeIspParams(invalid).empty());
		invalid = gtmParams();
		invalid.gtm->slope[5] = 1 << 25;
		CHECK(serializeIspParams(invalid).empty());
		invalid = gtmParams();
		invalid.gtm->slope[6] = -(1 << 25) - 1;
		CHECK(serializeIspParams(invalid).empty());

		return TestPass;
	}

	/* struct camss_params_baf of the kernel, startup only and only when set */
	int baf()
	{
		IspParams params = defaultIspParams();
		BafParams &baf = params.baf.emplace();
		baf.frameTag = 0x1122334455667788ULL;
		baf.left = 756;
		baf.top = 566;
		baf.width = 503;
		baf.height = 377;
		baf.gb = true;
		for (unsigned int i = 0; i < 10; i++) {
			baf.horizontal.coefficients[i] = i + 1;
			baf.vertical.coefficients[i] = -static_cast<int16_t>(i + 1);
		}
		baf.horizontal.shift = 3;
		baf.vertical.shift = 5;
		baf.horizontal.threshold = 1182;
		baf.vertical.threshold = 0x1ffff;
		baf.horizontal.gain = 16;
		baf.vertical.gain = 17;
		for (unsigned int i = 0; i < 17; i++) {
			baf.horizontal.coring[i] = i;
			baf.vertical.coring[i] = 16 - i;
		}

		std::vector<uint8_t> data = serializeIspParams(params);
		CHECK(data.size() == 856 + 280 && read32(data, 4) == data.size() - 8);
		CHECK(read16(data, 8) == 0x800a && read16(data, 10) == 2 && read32(data, 12) == 280);
		CHECK(read32(data, 16) == 0x55667788 && read32(data, 20) == 0x11223344);
		CHECK(read16(data, 24) == 756 && read16(data, 26) == 566 &&
		      read16(data, 28) == 503 && read16(data, 30) == 377);
		/* g_sel, gamma_en, ch_y, then zero padding and Y weights */
		CHECK(data[32] == 1 && std::all_of(data.begin() + 33, data.begin() + 48,
						   [](uint8_t b) { return !b; }));
		CHECK(read16(data, 48) == 1 && read16(data, 48 + 18) == 10 && data[68] == 3);
		CHECK(read16(data, 72) == 0xffff && read16(data, 72 + 18) == 0xfff6 && data[92] == 5);
		CHECK(read32(data, 96) == 1182 && data[100] == 0 && data[116] == 16 &&
		      read16(data, 118) == 16);
		CHECK(read32(data, 128) == 0x1ffff && data[132] == 16 && data[148] == 0 &&
		      read16(data, 150) == 17);
		CHECK(std::all_of(data.begin() + 160, data.begin() + 288,
				  [](uint8_t b) { return !b; }));
		CHECK(std::equal(data.begin() + 8 + 280, data.end(),
				 serializeIspParams(defaultIspParams()).begin() + 8));

		return TestPass;
	}

	int run() override
	{
		if (phaseRoute() != TestPass || sensorProfiles() != TestPass || modes() != TestPass || params() != TestPass || bayer() != TestPass ||
		    gtm() != TestPass || baf() != TestPass || focus() != TestPass || dump() != TestPass)
			return TestFail;

		return TestPass;
	}
};

TEST_REGISTER(CamssIspTest)
