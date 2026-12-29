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
#include <stdlib.h>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <libcamera/control_ids.h>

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

class CamssIspTest : public Test
{
	int sensorProfiles()
	{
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
		/* Opted in by name; the main camera always comes, a name must match whole. */
		CHECK(selectSensorProfile("s5kgw1p", "", "front,macro"));
		front = selectSensorProfile("imx616", "", "front,macro");
		CHECK(front && !front->fixedDiagnostic && front->size == Size(3264, 2448) && front->name == "front");
		auto macro = selectSensorProfile("gc5035_macro", "", "front,macro");
		CHECK(macro && macro->gainModel == SensorGainModel::Linear256 && macro->name == "macro");
		CHECK(!selectSensorProfile("gc5035", "", "front,macro"));
		CHECK(!selectSensorProfile("s5k3l6xx", "", "front,macro,uwx"));
		CHECK(sensorGain(SensorGainModel::Linear256, 512) == 2.0);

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
		CHECK(modes.size() == 3);
		/* 1080p video from the 16:9 binned mode, 1088 encoder lines. */
		CHECK(modes[0].sensorSize == Size(2000, 1128));
		CHECK(modes[0].outputSize == Size(1920, 1088));
		CHECK(modes[1].sensorSize == Size(2000, 1128));
		CHECK(modes[1].outputSize == Size(2000, 1128));
		CHECK(modes[2].sensorSize == Size(4624, 3468));
		CHECK(modes[2].outputSize == Size(4096, 3072));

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

		/* The last mode is the raw and still size: never the remosaic one. */
		modes = pixModes({ { 9248, 6936 }, { 4624, 3468 }, { 4000, 3000 },
				   { 4624, 2604 }, { 2000, 1128 } },
				 maxInput);
		CHECK(modes.back().sensorSize == Size(4624, 3468));

		/* 4K video from the 16:9 mode (stock mode 5), 2176 encoder lines. */
		modes = pixModes({ { 4624, 3468 }, { 4624, 2604 }, { 2000, 1128 } },
				 maxInput);
		CHECK(selectPixMode(modes, { 3840, 2160 })->sensorSize == Size(4624, 2604));
		CHECK(selectPixMode(modes, { 3840, 2160 })->outputSize == Size(3840, 2176));
		CHECK(selectPixMode(modes, { 1920, 1080 })->outputSize == Size(1920, 1088));
		CHECK(modes.back().sensorSize == Size(4624, 3468));

		modes = pixModes({ { 4624, 3468 }, { 2000, 1128 } }, maxInput);
		CHECK(selectPixMode(modes, { 1920, 1080 }) == &modes[0]);
		CHECK(selectPixMode(modes, { 2000, 1128 }) == &modes[1]);
		CHECK(selectPixMode(modes, { 1600, 1200 }) == &modes[2]);
		CHECK(selectPixMode(modes, { 8000, 6000 }) == &modes[2]);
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

		CHECK(read16(data, 8) == 1 && read16(data, 10) == 2 && read32(data, 12) == 32);
		for (unsigned int i = 0; i < 3; i++)
			CHECK(read16(data, 16 + 2 * i) == 1024);

		CHECK(read16(data, 40) == 3 && read16(data, 42) == 2 && read32(data, 44) == 40);
		const std::vector<uint16_t> identity{ 128, 0, 0, 0, 128, 0, 0, 0, 128 };
		for (unsigned int i = 0; i < 9; i++)
			CHECK(read16(data, 48 + 2 * i) == identity[i]);

		CHECK(read16(data, 80) == 9 && read16(data, 82) == 2 && read32(data, 84) == 776);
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
			{ 0x8003, 288 }, { 0x8002, 32 }, { 1, 32 }, { 3, 40 }, { 9, 776 },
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

		/* Twice the size with the same picture: the same blocks */
		std::vector<uint8_t> large(4 * lumaSize);
		for (size_t i = 0; i < large.size(); i++)
			large[i] = sharp[i / (2 * stride) / 2 * stride + i % (2 * stride) / 2];
		const double largeMeasure = focusMeasure(large, size * 2, stride * 2);
		CHECK(largeMeasure > sharpMeasure / 2 && largeMeasure < sharpMeasure * 2);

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

	/* Never out of the synthetic range, never further than stock moves. */
	int lens()
	{
		/* Parked at 0 or left at the wrong end: to the near end of the range. */
		CHECK(lensStep(0, 500) == 200 && lensStep(-1, 500) == 200);
		CHECK(lensStep(1023, 500) == 700);
		for (int32_t target : { 0, 200, 300, 700, 1023 }) {
			int32_t code = 0;
			for (unsigned int i = 0; i < 10; i++) {
				const int32_t next = lensStep(code, target);
				CHECK(next >= 200 && next <= 700);
				CHECK(!i || std::abs(next - code) <= 64);
				code = next;
			}
			CHECK(code == std::clamp(target, 200, 700));
		}
		return TestPass;
	}

	/* A decision for frame 4 is pushed two frames ahead, not before. */
	int updates()
	{
		auto exposure = [](int32_t value) {
			ControlList ctrls(controls::controls);
			ctrls.set(controls::ExposureTime, value);
			return ctrls;
		};
		auto taken = [](const std::optional<ControlList> &update) {
			return update ? update->get(controls::ExposureTime).value_or(-1) : 0;
		};
		SensorUpdates updates;
		CHECK(!taken(updates.take(1, 2)));

		updates.queue(4, exposure(40));
		updates.queue(5, exposure(50));
		CHECK(!taken(updates.take(0, 2)) && !taken(updates.take(1, 2)));
		CHECK(taken(updates.take(2, 2)) == 40);
		CHECK(taken(updates.take(3, 2)) == 50 && !taken(updates.take(4, 2)));

		/* Late ones: the last, as the sensor takes one a frame. */
		updates.queue(6, exposure(60));
		updates.queue(7, exposure(70));
		CHECK(taken(updates.take(8, 2)) == 70 && !taken(updates.take(9, 2)));

		/* What the application or the built-in AE asks for replaces all. */
		updates.queue(20, exposure(200));
		updates.queue(0, exposure(1));
		CHECK(!taken(updates.take(0, 2)));
		CHECK(taken(updates.take(10, 2)) == 1 && !taken(updates.take(18, 2)));

		return TestPass;
	}

	/* A test image: \a line at (x, y) of a plane, for any fractional place */
	static double pattern(double x, double y)
	{
		return 128 + 60 * std::sin(x / 37) * std::cos(y / 23) + 40 * std::sin((x + y) / 90);
	}

	int zoom()
	{
		const Size image{ 4624, 3468 }, photo{ 1440, 1080 }, video{ 1920, 1088 };

		/* The same shape as the stream, at most tenfold, inside the image */
		CHECK(zoomRegion({ 0, 0, 4624, 3468 }, image, photo) == Rectangle(0, 0, 4624, 3468));
		CHECK(zoomRegion({ 0, 0, 4624, 3468 }, image, video) == Rectangle(0, 424, 4624, 2620));
		CHECK(zoomRegion({ 1156, 867, 2312, 1734 }, image, photo) == Rectangle(1156, 867, 2312, 1734));
		CHECK(zoomRegion({ 1156, 867, 2312, 1734 }, image, video) == Rectangle(1156, 1079, 2312, 1310));
		CHECK(zoomRegion({ 4600, 3400, 10, 10 }, image, photo) == Rectangle(4162, 3122, 462, 346));
		CHECK(zoomRegion({ -90000, 3, 0, 0 }, image, photo).size() == Size(462, 346));
		CHECK(zoomRegion({ 0, 0, 90000, 90000 }, image, image) == Rectangle(image));

		/* The IFE has it, down to a scaled image 4096 wide */
		CHECK(zoomWindow({ 1156, 867, 2312, 1734 }, image, photo) == Rectangle(1156, 867, 2312, 1734));
		CHECK(zoomWindow({ 2081, 1561, 462, 346 }, image, photo) == Rectangle(1499, 1124, 1626, 1220));
		CHECK(zoomWindow({ 4162, 3122, 462, 346 }, image, photo) == Rectangle(2998, 2248, 1626, 1220));
		CHECK(zoomWindow({ 2081, 1604, 462, 261 }, image, video).size() == Size(2168, 1229));

		/* Zooming in is shown at once, zooming out as far as the frame goes */
		const Rectangle twice{ 1156, 867, 2312, 1734 };
		CHECK(zoomShown(twice, Rectangle(image)) == twice);
		CHECK(zoomShown(Rectangle(image), twice) == twice);

		/*
		 * The upscaler puts every point of the region where it belongs: a
		 * smooth pattern stays itself, to a level, borders included.
		 */
		for (unsigned int channels : { 1, 2 }) {
			for (const std::array<double, 4> &part : {
				     std::array<double, 4>{ 0.35, 0.35, 0.3, 0.3 },
				     std::array<double, 4>{ 0, 0, 0.1, 0.1 },
				     std::array<double, 4>{ 0.5, 0.5, 0.5, 0.5 } }) {
				const Size size{ 720, 540 };
				const unsigned int stride = 1536;
				std::vector<uint8_t> data(stride * size.height, 0xaa);
				for (unsigned int y = 0; y < size.height; y++)
					for (unsigned int x = 0; x < size.width * channels; x++)
						data[y * stride + x] = std::lround(
							pattern(x / channels + x % channels * 1000, y));
				zoomPlane(data.data(), stride, size, channels, part);

				double worst = 0;
				for (unsigned int y = 0; y < size.height; y++) {
					for (unsigned int x = 0; x < size.width * channels; x++) {
						const double fromX = std::clamp((part[0] + (x / channels + 0.5) *
							part[2] / size.width) * size.width - 0.5, 0.0, size.width - 1.0);
						const double fromY = std::clamp((part[1] + (y + 0.5) *
							part[3] / size.height) * size.height - 0.5, 0.0, size.height - 1.0);
						worst = std::max(worst, std::abs(data[y * stride + x] -
							pattern(fromX + x % channels * 1000, fromY)));
					}
				}
				CHECK(worst < 2.5);
				/* The padding is not the image's. */
				CHECK(data[size.width * channels] == 0xaa);
			}
		}

		const Size frame{ 1440, 1080 };
		std::vector<uint8_t> flat(frame.width * frame.height * 3 / 2, 235);
		auto start = std::chrono::steady_clock::now();
		zoomPlane(flat.data(), 1440, frame, 1, { 0.35, 0.35, 0.3, 0.3 });
		zoomPlane(flat.data() + 1440 * 1080, 1440, { 720, 540 }, 2, { 0.35, 0.35, 0.3, 0.3 });
		std::cout << "zoom of a 1440x1080 frame: "
			  << std::chrono::duration_cast<std::chrono::microseconds>(
				     std::chrono::steady_clock::now() - start).count()
			  << " us" << std::endl;
		CHECK(std::all_of(flat.begin(), flat.end(), [](uint8_t v) { return v == 235; }));

		return TestPass;
	}

	int run() override
	{
		if (sensorProfiles() != TestPass || modes() != TestPass || params() != TestPass || bayer() != TestPass ||
		    gtm() != TestPass || focus() != TestPass || dump() != TestPass ||
		    lens() != TestPass || updates() != TestPass || zoom() != TestPass)
			return TestFail;

		return TestPass;
	}
};

TEST_REGISTER(CamssIspTest)
