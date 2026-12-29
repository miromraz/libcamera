/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "ipe_photo.h"

#include <algorithm>

#include "ipe_math.h"

namespace libcamera::camssipe {

namespace {

/* ANR and TF */
constexpr uint32_t kNoiseStages = 1 << 5 | 1 << 7;
/* CCM, CST, CV, gamma, ASF, ANR, LTM, TF, 2D LUT, CS, grain */
constexpr uint32_t kFinalStages = 0x7ff;

/* ipe_gra10.from_tuning(): the grain's strength and tables, and its seeds. */
std::vector<uint8_t> grain(const Tree &t, double gain, uint32_t id)
{
	const Tree &regions = t["regions"];
	std::vector<double> v = regions[regions.size() - 1]["v"].nums();
	for (size_t i = 0; i < regions.size(); i++) {
		const double lo = regions[i]["gain"][0].num(), hi = regions[i]["gain"][1].num();
		if (gain > hi)
			continue;
		v = regions[i]["v"].nums();
		if (gain < lo && i) {
			const double end = regions[i - 1]["gain"][1].num();
			const std::vector<double> a = regions[i - 1]["v"].nums();
			const double r = (gain - end) / (lo - end);
			for (size_t k = 0; k < v.size(); k++)
				v[k] = a.at(k) + (v[k] - a[k]) * r;
		}
		break;
	}
	if (v.size() != 97)
		throw std::runtime_error("IPE: wrong grain table");

	std::vector<uint32_t> out;
	for (double x : v)
		out.push_back(static_cast<int32_t>(x + .5));
	std::rotate(out.begin(), out.begin() + 1, out.end());
	/* The tables, both dither switches, the strength, the seeds. */
	const std::vector<uint32_t> root = t["root"].nums<uint32_t>();
	out.insert(out.begin() + 96, root.begin(), root.begin() + 2);
	out.push_back(6 * id + 1);
	out.insert(out.end(), root.begin() + 2, root.end());
	return bytes(out);
}

/* mf_params.full_size(): a matrix between registration images, for the photo. */
std::array<double, 9> fullSize(const std::array<double, 9> &m)
{
	const double s[3] = { static_cast<double>(Photo::kPicture.width) / Photo::kRegWidth,
			      static_cast<double>(Photo::kPicture.height) / Photo::kRegHeight, 1 };
	std::array<double, 9> out;
	for (unsigned int r = 0; r < 3; r++)
		for (unsigned int c = 0; c < 3; c++)
			out[3 * r + c] = m[3 * r + c] * s[r] / s[c];
	return out;
}

} /* namespace */

Photo::Photo(const std::vector<uint8_t> &tuning)
{
	const uint8_t *p = tuning.data();
	tuning_ = Tree::parse(p, p + tuning.size());
	if (tuning_["noise"]["tf10"].isNull() || tuning_["final"]["ltm_gamma"].isNull())
		throw std::runtime_error("IPE: no photo tuning");
}

Controls Photo::noise(const Shot &shot, const TfJob &noiseJob) const
{
	const Tree &t = tuning_["noise"];
	const bool merge = noiseJob.kind == TfJob::Temporal;
	TfJob job = noiseJob;
	Picture picture = kPicture;
	Controls c;

	const Anr10 anr = anr10(t["anr10"], shot.gain, shot.lux, shot.drc, shot.id, picture);
	for (unsigned int p = 0; p < 4; p++)
		job.anr[p] = anr.iq[14 * p] == 1;
	anrControls(anr, c);

	picture.passes = merge ? 4 : 1;
	tfControls(tf10(t["tf10"], shot.gain, shot.lux, shot.drc, 256, merge, picture, job),
		   merge ? 2 : 0, c);
	c[INPUT_ICA] = bytes(tuning_["input_ica"].nums<uint32_t>());
	c[STAGES] = bytes(&kNoiseStages, 1);
	return c;
}

Controls Photo::prefilter(const Shot &shot) const
{
	return noise(shot, { TfJob::Prefilter, true, 0, shot.frames });
}

Controls Photo::merge(const Shot &shot, unsigned int index, const std::array<double, 9> &warp) const
{
	Controls c = noise(shot, { TfJob::Temporal, true, index, shot.frames });
	c[ICA2_LUT] = bytes(ica2Lut(fullSize(warp), kPicture));
	return c;
}

Controls Photo::final(const Shot &shot) const
{
	const Tree &t = tuning_["final"];
	Controls c;

	colourControls(t, shot.gain, shot.lux, shot.cct, shot.drc, kPicture, c);
	anrControls(anr10(t["anr10"], shot.gain, shot.lux, shot.drc, shot.id, kPicture), c);
	Picture full = kPicture;
	full.passes = 1;
	tfControls(tf10(t["tf10"], shot.gain, shot.lux, shot.drc, 256, false, full,
			{ TfJob::Video, true }), 0, c);
	ltmControls(Ltm13().calculate(t["ltm13"], blendRows(t["ltm_gamma"], "lux", shot.lux),
				      shot.lux, shot.drc, shot.lux), c);
	c[GRA] = grain(t["gra10"], shot.gain, shot.id);
	c[INPUT_ICA] = bytes(tuning_["input_ica"].nums<uint32_t>());
	c[STAGES] = bytes(&kFinalStages, 1);
	return c;
}

} /* namespace libcamera::camssipe */
