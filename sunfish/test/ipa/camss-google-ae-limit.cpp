/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * The Google AE held at its exposure and gain limit in a dark scene reports
 * converged, and stays so: AeState Converged, the state a client waits for.
 *
 * The TET search finds what a bisection to the last bit finds, in a few steps:
 * each looks at the whole grid, and at 60 fps 100 of them took a whole frame.
 */

#include <cmath>
#include <iostream>
#include <unistd.h>

#include "camss-google-ae-synthetic.h"

using namespace libcamera::ipa::camss::google;

static bool search()
{
	unsigned int calls = 0;
	/* A rendering of three cells that clip one after the other */
	auto ldr = [&](double tet) {
		calls++;
		double sum = 0;
		for (double cell : { 0.0004, 0.02, 0.3 })
			sum += 85 * std::pow(std::min(cell * tet, 1.0), 1 / 2.2);
		return sum;
	};
	constexpr double kMin = 0.05, kMax = 9000;
	for (double target = 1; target < 255; target += 1) {
		double lo = std::log(kMin), hi = std::log(kMax);
		for (unsigned int i = 0; i < 60; i++) {
			const double mid = (lo + hi) / 2;
			(ldr(std::exp(mid)) < target ? lo : hi) = mid;
		}
		calls = 0;
		const double tet = avgLdrValueToTet(target, kMin, kMax, ldr);
		if (std::abs(tet / std::exp(lo) - 1) > 1e-9 || calls > 32) {
			std::cerr << "target " << target << ": tet " << tet << " for "
				  << std::exp(lo) << " in " << calls << " steps" << std::endl;
			return false;
		}
	}
	return true;
}

int main()
{
	if (!search())
		return 1;

	const std::string path = "/tmp/camss-google-ae-limit-" + std::to_string(getpid()) + ".bin";
	TableFile tables;
	GoogleAe ae;
	const bool ok = synthetic::writeTables(path, { "3264x2448" }) && tables.load(path) &&
			ae.init(tables, 3264, 2448);
	unlink(path.c_str());
	if (!ok)
		return 1;

	/* Sensor up to x2, ISP up to x2: 33.3 ms x4, far below the staircase top */
	ae.setLimits({ 1e-5, 0.0333, 1, 2, 0.0333, 2 });
	ae.setFlicker(1);

	/* A uniform grid of level 3 (10 bit) taken at 10 ms x1: too dark at the limit */
	using synthetic::kCols, synthetic::kRows;
	std::vector<uint8_t> cells(kCols * kRows * 48, 0);
	std::vector<uint32_t> histogram(1024, 0);
	for (unsigned int i = 0; i < kCols * kRows; i++) {
		for (unsigned int c = 0; c < 4; c++) {
			const uint32_t sum = 100 * 3;
			const uint16_t n = 100;
			memcpy(&cells[i * 48 + 4 * c], &sum, 4);
			memcpy(&cells[i * 48 + 16 + 2 * c], &n, 2);
		}
		histogram[3] += 400;
	}
	const AeStats stats{ cells.data(), kCols, kRows, 0, 1023, histogram, 0.01, 1, 1 };

	constexpr unsigned int kFrames = 60, kStable = 20;
	for (unsigned int i = 0; i < kFrames; i++) {
		const AeResult r = ae.process(stats);
		if (i < kFrames - kStable)
			continue;
		const double tet = r.exposureTime * 1000 * r.gain;
		if (!r.converged || std::abs(tet / (33.3 * 4) - 1) > 0.01 || r.luma >= r.target) {
			std::cerr << "frame " << i << ": converged " << r.converged << " tet " << tet
				  << " luma " << r.luma << " target " << r.target << std::endl;
			return 1;
		}
	}
	return 0;
}
