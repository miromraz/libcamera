/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Run a saved RAW frame through libcamera's hardware still code:
 *   a52q-still-replay RAW OUT.nv12 GAIN LUX CCT R G B [COUNT]
 *   a52q-still-replay --ipe OUT GAIN LUX CCT      (IPE controls only, no device)
 *   a52q-still-replay --ipe-still OUT GAIN LUX CCT   (those of the multi-pass node)
 * LIBCAMERA_A52Q_SENSOR names the sensor's model, where the RAW size does not or
 * there is none; LIBCAMERA_A52Q_NATIVE=1 runs a smaller sensor in its own size.
 *   a52q-still-replay --self-test
 */
#include <array>
#include <assert.h>
#include <chrono>
#include <fstream>
#include <iostream>
#include <iterator>
#include <stdlib.h>
#include <vector>

#include "camss_still.h"

using namespace camssstill;

static int selfTest()
{
	/* 2x2 XRGB8888 white, padded to 4x4 */
	const std::array<uint8_t, 16> white = { 255, 255, 255, 0, 255, 255, 255, 0,
						255, 255, 255, 0, 255, 255, 255, 0 };
	std::array<uint8_t, 16> y{};
	std::array<uint8_t, 8> uv{};
	rgbToNv12(white.data(), 8, 2, 2, false, y.data(), uv.data(), 4, 4);
	for (uint8_t v : y)
		assert(v == 255);
	for (uint8_t v : uv)
		assert(v == 128);
	/* red, both byte orders */
	const uint8_t red[4] = { 0, 0, 255, 0 }, redBgr[4] = { 255, 0, 0, 0 };
	for (bool bgr : { false, true }) {
		rgbToNv12(bgr ? redBgr : red, 4, 1, 1, bgr, y.data(), uv.data(), 2, 2);
		assert(y[0] == 77 && uv[0] == 85 && uv[1] == 255);
	}
	assert(luxIndex(1, 1) == 1.0);
	const double step = luxIndex(30000, 4 * 1.03) - luxIndex(30000, 4);
	assert(step > 0.999 && step < 1.001);
	std::cout << "self-test OK" << std::endl;
	return 0;
}

int main(int argc, char **argv)
{
	/* Depth and macro have the same RAW size: name the sensor then. */
	const char *model = getenv("LIBCAMERA_A52Q_SENSOR");
	const Sensor *sensor = model ? findSensor(model) : nullptr;

	if (argc == 2 && std::string(argv[1]) == "--self-test")
		return selfTest();
	if (argc == 6 && (std::string(argv[1]) == "--ipe" || std::string(argv[1]) == "--ipe-still")) {
		camssbps::Shot shot{};
		shot.gain = atof(argv[3]);
		shot.lux = atof(argv[4]);
		shot.cct = atof(argv[5]);
		std::vector<uint8_t> records;
		std::string error;
		if (!ipeControls(shot, &records, &error, std::string(argv[1]) == "--ipe-still",
				 sensor ? *sensor : kMainSensor)) {
			std::cerr << error << std::endl;
			return 1;
		}
		std::ofstream o(argv[2], std::ios::binary);
		o.write(reinterpret_cast<const char *>(records.data()), records.size());
		return o ? 0 : 1;
	}
	if (argc != 9 && argc != 10) {
		std::cerr << "usage: " << argv[0] << " RAW OUT.nv12 GAIN LUX CCT R G B [COUNT] | --self-test\n";
		return 2;
	}

	std::ifstream in(argv[1], std::ios::binary);
	std::vector<uint8_t> raw((std::istreambuf_iterator<char>(in)), {});
	for (const Sensor *s : { &kMainSensor, &kUwSensor, &kFrontSensor, &kDepthSensor })
		if (!model && !sensor && raw.size() == s->rawSize())
			sensor = s;
	if (!sensor || raw.size() != sensor->rawSize() ||
	    (!model && sensor == &kDepthSensor)) {
		std::cerr << "unknown RAW size, or LIBCAMERA_A52Q_SENSOR=gc5035|gc5035_macro needed\n";
		return 1;
	}
	camssbps::Shot shot;
	shot.gain = atof(argv[3]);
	shot.lux = atof(argv[4]);
	shot.cct = atof(argv[5]);
	for (int i = 0; i < 3; i++)
		shot.wb[i] = atof(argv[6 + i]);

	/* COUNT > 1: repeat on one ICP session; every output must be equal. */
	const int count = argc == 10 ? atoi(argv[9]) : 1;
	std::vector<uint8_t> out(sensor->nv12Size()), first;
	Still still;
	std::string error;
	if (!still.load(&error, *sensor)) {
		std::cerr << error << std::endl;
		return 1;
	}
	for (int i = 0; i < count; i++) {
		const auto start = std::chrono::steady_clock::now();
		if (!still.process(raw.data(), shot, out.data(), out.data() + sensor->ySize(), &error)) {
			std::cerr << "frame " << i << ": " << error << std::endl;
			return 1;
		}
		const std::chrono::duration<double, std::milli> ms =
			std::chrono::steady_clock::now() - start;
		std::cout << "frame " << i << ": " << ms.count() << " ms" << std::endl;
		if (first.empty())
			first = out;
		else if (out != first) {
			std::cerr << "frame " << i << " differs from frame 0\n";
			return 1;
		}
	}
	std::ofstream o(argv[2], std::ios::binary);
	o.write(reinterpret_cast<const char *>(out.data()), out.size());
	return o ? 0 : 1;
}
