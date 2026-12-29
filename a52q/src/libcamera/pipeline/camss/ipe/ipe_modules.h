/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Per-frame calculation of the IPE modules of stock's 1440x1080 preview
 * program and, with another Picture, of its photo programs. Each is a port of the Python generator named at it (linux-a52q
 * tools/ and cameras/ipe/), which is byte-exact against stock captures.
 * The sources are built with -ffp-contract=off: the Python arithmetic is
 * unfused. All throw std::runtime_error on input stock rejects.
 */

#pragma once

#include <array>
#include <stdint.h>
#include <vector>

#include "ipe_tree.h"

namespace libcamera::camssipe {

static constexpr unsigned int kWidth = 1440;
static constexpr unsigned int kHeight = 1080;

/* What a program works on: the picture, and how many of its levels (1/1 to 1/64). */
struct Picture {
	unsigned int width = kWidth, height = kHeight, passes = 3;
};

/* camss_anr.select_anr10() + generate(). Unused passes are zero. */
struct Anr10 {
	std::array<std::array<uint32_t, 327>, 4> regs; /* full, dc4, dc16, dc64 */
	std::array<uint32_t, 56> iq; /* four 14-word AnrPassParameters */
};
Anr10 anr10(const Tree &entry, double gain, double lux, double drc, uint32_t frame,
	    const Picture &picture = {});

/* camss_tf.select_tf10() ... iq_tf_parameters(). */
struct Tf10 {
	std::array<std::array<uint32_t, 94>, 4> regs;
	std::array<uint32_t, 344> iq; /* four 86-word passes, unused ones zero */
	std::array<uint32_t, 28> refinement;
};
/*
 * tfConfigOption: a frame of a stream, or a job of a photo merged from several
 * frames. The frame number counts from 0 within the photo.
 */
struct TfJob {
	enum Kind { Video, Prefilter, Temporal } kind = Video;
	bool photo = false; /* map_chromatix(video=False) */
	unsigned int frame = 0, frames = 0;
	std::array<bool, 4> anr = { true, true, true, true }; /* passes ANR runs */
};
Tf10 tf10(const Tree &entry, double gain, double lux, double drc, unsigned int confidence,
	  bool hasRef, const Picture &picture = {}, const TfJob &job = {});

/* camss_ransac.execute() as Video.motion() calls it, one stream. */
class Motion
{
public:
	struct Result {
		unsigned int confidence; /* posted TF confidence */
		std::array<double, 9> transform;
	};
	/* \a vectors: the 6120-byte LRME output, nullptr on the first frame. */
	Result step(const uint8_t *vectors, unsigned int frame);

private:
	bool forceIdentity_ = false;
	std::array<double, 9> transform_ = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
	uint32_t confidence_ = 0;
};

/* camss_ica.perspective_lut(transform, width, height). */
std::array<uint32_t, 72> ica2Lut(const std::array<double, 9> &transform,
				 const Picture &picture = {});

/* camss_ltm.select_ltm13() ... iq_ltm_parameters(), the same for any large picture. */
class Ltm13
{
public:
	struct Result {
		std::array<std::vector<uint32_t>, 13> tables; /* selectors 1..13 */
		std::array<uint32_t, 23> iq;
	};
	Result calculate(const Tree &entry, const std::vector<double> &gamma,
			 double lux, double drc, double previousLux);

private:
	/* The inverse gamma cache manual_luts() carries (previous_gamma/inverse). */
	std::vector<double> knots_;
	std::vector<uint32_t> inverse_;
};

/* cameras/ipe/modules/ipe_asf30.from_tuning() without the gain of other apps' photos. */
struct Asf30 {
	std::array<uint32_t, 65> regs; /* in ipe_asf30.REGISTERS order */
	std::array<uint32_t, 13> iq;
	std::array<std::vector<uint32_t>, 9> tables; /* DMI selectors 1..9 */
};
Asf30 asf30(const Tree &entry, double gain, double lux, double drc, const Picture &picture = {});

} /* namespace libcamera::camssipe */
