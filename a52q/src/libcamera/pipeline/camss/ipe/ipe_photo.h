/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * The controls of the IPE jobs of a photo merged from several raws, as the
 * Samsung app takes it in low light (stock: MFNR). Port of linux-a52q
 * cameras/multiframe/mf_params.py, byte for byte.
 */

#pragma once

#include "ipe_controls.h"

namespace libcamera::camssipe {

class Photo
{
public:
	static constexpr Picture kPicture = { 4624, 3468, 4 };
	/* The registration image's size */
	static constexpr unsigned int kRegWidth = 1600, kRegHeight = 1216;

	struct Shot {
		unsigned int frames; /* 3 to 5 */
		double gain; /* of the safe exposure */
		double lux, cct, drc;
		uint32_t id; /* seeds the dither and the grain */
	};

	/* \a tuning: the .ipe file mf_export.py writes. All throw std::runtime_error. */
	explicit Photo(const std::vector<uint8_t> &tuning);

	/* The first raw alone becomes the average. */
	Controls prefilter(const Shot &shot) const;
	/*
	 * Raw \a index (from 1) joins the average. \a warp: what register_mf()
	 * says of the registration images of raws 0 and \a index.
	 */
	Controls merge(const Shot &shot, unsigned int index, const std::array<double, 9> &warp) const;
	/* The merged picture to NV12. */
	Controls final(const Shot &shot) const;

private:
	Controls noise(const Shot &shot, const TfJob &job) const;

	Tree tuning_;
};

} /* namespace libcamera::camssipe */
