/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Google gATM (adaptive tone mapping) of the Pixel 4a camera, clean-room
 * float32 reimplementation after docs/camera/gatm-dysco-spec-20261217.md and
 * docs/camera/gatm-impl-20261217.md: the per-frame tone generator (histogram
 * equalisation, under-exposure compensation, face luma compensation, curve
 * regeneration) with its temporal state, the trigger interpolation of the
 * tunings by scene brightness, and the conversion of the 65 point Q12 curve
 * to the base/slope table of the Titan 170 IFE GTM10 block.
 *
 * The arithmetic is plain IEEE float32 in the order of the stock code. It must
 * be compiled without floating point contraction (-ffp-contract=off): one
 * fused multiply-add changes the last bits.
 *
 * All tuning comes from the private table file (google_blob.h). Standard C++
 * only, so the host tests build it without libcamera.
 */

#pragma once

#include <array>
#include <stdint.h>
#include <vector>

#include "google_blob.h"
#include "google_state.h"

namespace libcamera::ipa::camss::google {

/* One tuning (stock TuningParams, 0x44 bytes) */
struct GatmTuning {
	uint32_t enable;
	float midTone;
	int32_t midIndex;
	float lowTone;
	int32_t lowIndex;
	float highTone;
	int32_t highIndex;
	float adrcWeight;
	float darkWeight;
	float maxGain;
	float faceTarget;
	float minSlope;
	float maxSlope;
	float temporal;
	float ltmMax;
	float clip;
	float lowBoost;
};

struct GatmInput {
	/* 1024 bins of 10-bit luma, black subtracted */
	const uint32_t *histogram = nullptr;
	/* Pixels the histogram counts */
	uint32_t numPixels = 0;
	/* Short to mid exposure ratio and mid to high exposure ratio of the AE */
	float drcGain = 1;
	float drcGainDark = 1;
	/* Gain applied after the statistics, and the part of it applied by the ISP */
	float fastAeGain = 1;
	float ispGain = 1;
	unsigned int faceCount = 0;
	const float *faceLuma = nullptr; /* 14-bit scale */
	const float *faceWeight = nullptr;
	/* Normalised brightness value of the scene */
	float bv = 0;
};

struct GatmOutput {
	bool enable = false;
	/* Gain x 4096 at the 65 hardware input positions (14-bit codes) */
	std::array<uint32_t, 65> gtm{};
	float adrcWeight = 0;
	/* LTM gain over the gamma domain luma, 1/64 steps */
	std::array<float, 65> ltm{};
	float yRatioMax = 0;
};

/* Registers of the IFE GTM10 table: base Q12 ratio, slope in Q8 per input code */
struct GtmTable {
	std::array<uint32_t, 64> base;
	std::array<int32_t, 64> slope;
};

class GoogleGatm
{
public:
	static constexpr unsigned int kBins = 1024;

	/*
	 * Table of the stock selection: \a sensorId 0 rear, 1 front, the stock
	 * sensor \a mode index and whether the HDRnet client is active. -1 for
	 * none (gATM stays off).
	 */
	static int selectTable(unsigned int sensorId, unsigned int mode, bool hdrnet);

	/* Load table \a index (see selectTable()) and the hardware positions */
	bool init(const TableFile &tables, int index);
	/* Back to the initial temporal state, outputs cleared */
	void reset();
	/* The temporal state and the outputs, to write them or read them back */
	void state(State &s)
	{
		s(previous_, output_.enable, output_.gtm, output_.adrcWeight, output_.ltm,
		  output_.yRatioMax);
	}

	/* Tuning interpolated for the brightness \a bv */
	GatmTuning trigger(float bv) const;
	/* \return 0, or a negative number when the frame was rejected (outputs kept) */
	int process(const GatmInput &input) { return process(input, trigger(input.bv)); }
	int process(const GatmInput &input, const GatmTuning &tuning);

	const GatmOutput &output() const { return output_; }
	/* The three tunings of the table, bright, mid and dark */
	const std::array<GatmTuning, 3> &tunings() const { return tunings_; }
	/* Input position (14-bit code) of GTM knot 1..64; knot 0 is 0 */
	const std::array<int32_t, 64> &positions() const { return positions_; }

	/* Fixed map from the gamma domain bin to the linear bin */
	const std::vector<int32_t> &gammaMap() const { return gamma_; }

	/* The GTM10 register table of the output (curve to hardware) */
	GtmTable table() const { return toTable(output_.gtm, positions_); }
	static GtmTable toTable(const std::array<uint32_t, 65> &gtm,
				const std::array<int32_t, 64> &positions);

private:
	std::array<float, 4> triggers_{};
	std::array<GatmTuning, 3> tunings_{};
	std::array<int32_t, 64> positions_{};
	std::vector<int32_t> gamma_;
	std::array<float, kBins> previous_;
	GatmOutput output_;
};

} /* namespace libcamera::ipa::camss::google */
