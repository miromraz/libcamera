/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * IPE TF10: port of tools/camss_tf.py select_tf10(), map_chromatix(),
 * nclib_full() and iq_tf_parameters(), restricted to the arguments of
 * cameras/ipe/n10b-video.py and cameras/multiframe/mf_params.py: Titan 170,
 * upscale 1, no digital zoom, module enabled, no bypass, no validation.
 */

#include <algorithm>
#include <cmath>
#include <map>
#include <sstream>

#include "ipe_modules.h"

namespace libcamera::camssipe {

namespace {

constexpr unsigned int kPasses = 4;
constexpr unsigned int kRegWords = 94;

/* Name[:count] lists of the Python schema, as name -> word offset. */
struct Layout {
	std::vector<std::pair<std::string, unsigned int>> fields;
	std::map<std::string, unsigned int> offset;
	unsigned int words = 0;

	Layout(const char *text)
	{
		std::istringstream in(text);
		for (std::string token; in >> token;) {
			size_t colon = token.find(':');
			unsigned int n = colon == std::string::npos ? 1 : std::stoul(token.substr(colon + 1));
			token = token.substr(0, colon);
			fields.emplace_back(token, n);
			offset.emplace(token, words);
			words += n;
		}
	}
};

/* _FIELD_COUNTS: the region floats of one pass. */
const Layout &region()
{
	static const Layout l(R"(
en noise_params_y_ytb_tab:17 noise_params_y_ctb_tab:8
noise_params_y_top_lim noise_params_y_bot_lim
noise_params_cb_ytb_tab:17 noise_params_cb_ctb_tab:8
noise_params_cb_top_lim noise_params_cb_bot_lim
noise_params_cr_ytb_tab:17 noise_params_cr_ctb_tab:8
noise_params_cr_top_lim noise_params_cr_bot_lim
a2_max_y a2_min_y a2_slope_y a2_max_c a2_min_c a2_slope_c
is_same_blending_for_all_frequencies
fs_to_a1_map_y_tab:9 fs_to_a1_map_c_tab:9 fs_to_a4_map_y_tab:9 fs_to_a4_map_c_tab:9
dither_y dither_cb dither_cr lnr_lut_y_tab:16 lnr_lut_c_tab:16
lnr_opt_center_x lnr_opt_center_y lnr_ellipses_bounding_rect_w lnr_ellipses_bounding_rect_h
fs_decision_params_y_c1_tab:9 fs_decision_params_y_c2_tab:9
fs_decision_params_y_c3_tab:9 fs_decision_params_y_c4_tab:9
fs_decision_params_oof_y_c1 fs_decision_params_oof_y_c2
fs_decision_params_oof_y_c3 fs_decision_params_oof_y_c4
fs_decision_params_c_c1_tab:9 fs_decision_params_c_c2_tab:9
fs_decision_params_c_c3_tab:9 fs_decision_params_c_c4_tab:9
fs_decision_params_oof_c_c1 fs_decision_params_oof_c_c2
fs_decision_params_oof_c_c3 fs_decision_params_oof_c_c4
apply_fs_rank_filter apply_fs_lpf sad_y_calc_mode sad_c_calc_mode
use_indications indications_affect_fs_decision_also_directly
morph_erode_size morph_dilate_size tr_enable tr_block_num_x tr_block_num_y
tr_fs_threshold tr_dead_zone tr_count_percentage_threshold out_of_frame_pixels_confidence
is_dci_mode a3_t1_scale_y a3_t1_offs_y a3_t2_scale_y a3_t2_offs_y
a3_t1_scale_c a3_t1_offs_c a3_t2_scale_c a3_t2_offs_c
constant_blending_factor_y constant_blending_factor_c
video_first_frame_spatial_nr_percentage scene_cut_recovery_time
anr_final_blender_luma_min_strength_high_freq anr_final_blender_luma_min_strength_low_freq
anr_final_blender_chroma_min_strength_high_freq anr_final_blender_chroma_min_strength_low_freq
anr_final_blender_strength_decision_ythr_low anr_final_blender_strength_decision_ythr_high
anr_final_blender_strength_decision_cthr_low anr_final_blender_strength_decision_cthr_high
)");
	return l;
}

/* _CHROMATIX_COUNTS: stock TF_Chromatix. */
const Layout &chromatix()
{
	static const Layout l(R"(
use_indications disable_luma_ghost_detection disable_chroma_ghost_detection
smear_inputs_for_decisions use_anr_for_decisions_y use_anr_for_decisions_c enable_lnr
enable_noise_est_by_luma enable_noise_est_by_chroma padding_by_reflection
sad_y_calc_mode sad_c_calc_mode is_dci_mode indications_affect_fs_decision_also_directly
apply_fs_rank_filter apply_fs_lpf is_same_blending_for_all_frequencies
out_of_frame_pixels_confidence indications_premultiply_factor invert_temporal_blending_weights
blending_mode dither_y dither_cb dither_cr morph_erode_en morph_erode_size
morph_dilate_en morph_dilate_size tr_enable tr_fs_threshold tr_dead_zone tr_block_num_y
noise_params_y_ytb:17 noise_params_cb_ytb:17 noise_params_cr_ytb:17
noise_params_y_ctb:8 noise_params_cb_ctb:8 noise_params_cr_ctb:8
noise_params_y_uv_limit noise_params_cb_uv_limit noise_params_cr_uv_limit
noise_params_y_top_lim noise_params_cb_top_lim noise_params_cr_top_lim
noise_params_y_bot_lim noise_params_cb_bot_lim noise_params_cr_bot_lim
fs_decision_params_y_c1:9 fs_decision_params_y_c3:9
fs_decision_params_oof_y_c1 fs_decision_params_oof_y_c3
fs_decision_params_c_c1:9 fs_decision_params_c_c3:9
fs_decision_params_oof_c_c1 fs_decision_params_oof_c_c3
a3_t1_scale_y a3_t1_scale_c a3_t2_scale_y a3_t2_scale_c
a3_t1_offs_y a3_t1_offs_c a3_t2_offs_y a3_t2_offs_c
a2_min_y a2_max_y a2_min_c a2_max_c a2_slope_y a2_slope_c
fs_to_a1_map_y:9 fs_to_a1_map_c:9 fs_to_a4_map_y:9 fs_to_a4_map_c:9
constant_blending_factor_y constant_blending_factor_c en
lmc_enable lmc_default_sad_c1 lmc_default_sad_c2 lmc_sad_c1 lmc_sad_c2
lmc_smoothness_m lmc_smoothness_a lmc_max_x lmc_max_y master_en
lnr_opt_center_x lnr_opt_center_y lnr_ellipses_bounding_rect_w lnr_ellipses_bounding_rect_h
lnr_lut_y:16 lnr_lut_c:16 tr_count_percentage_threshold
fs_decision_params_y_c2:9 fs_decision_params_oof_y_c2
fs_decision_params_y_c4:9 fs_decision_params_oof_y_c4
fs_decision_params_c_c2:9 fs_decision_params_oof_c_c2
fs_decision_params_c_c4:9 fs_decision_params_oof_c_c4
tr_block_num_x padding_by_reflection_override
video_first_frame_spatial_nr_percentage scene_cut_recovery_time is_anr_strength_blender_mode
anr_final_blender_luma_min_strength_high_freq anr_final_blender_luma_min_strength_low_freq
anr_final_blender_chroma_min_strength_high_freq anr_final_blender_chroma_min_strength_low_freq
anr_final_blender_strength_decision_ythr_low anr_final_blender_strength_decision_ythr_high
anr_final_blender_strength_decision_cthr_low anr_final_blender_strength_decision_cthr_high
lmc_conf lmc_irreg
)");
	return l;
}

/* RESERVE_FIELDS */
const Layout &reserved()
{
	static const Layout l(R"(
blending_mode is_anr_strength_blender_mode disable_luma_ghost_detection
disable_chroma_ghost_detection enable_lnr noise_params_y_uv_limit
noise_params_cb_uv_limit noise_params_cr_uv_limit use_anr_for_decisions_y
use_anr_for_decisions_c enable_noise_est_by_luma enable_noise_est_by_chroma
padding_by_reflection_override padding_by_reflection morph_erode_en
morph_dilate_en smear_inputs_for_decisions indications_premultiply_factor
invert_temporal_blending_weights
)");
	return l;
}

/* NEAREST; "en" takes the first value, everything else is blended. */
bool nearest(const std::string &name)
{
	static const Layout l(R"(
dither_y dither_cb dither_cr apply_fs_rank_filter apply_fs_lpf
sad_y_calc_mode sad_c_calc_mode morph_erode_size morph_dilate_size
tr_enable tr_block_num_x tr_block_num_y tr_count_percentage_threshold is_dci_mode
)");
	return l.offset.count(name);
}

using Passes = std::array<std::vector<double>, 4>;

float finite(double v)
{
	float f = static_cast<float>(v);
	if (!std::isfinite(f))
		throw std::runtime_error("TF10: non-finite value");
	return f;
}

/* _blend_python() of one value, ratio strictly inside (0, 1). */
double blend(double a, double b, float ratio)
{
	float x = a, y = b;
	double ix = std::trunc(x), iy = std::trunc(y);
	float fx = x - static_cast<float>(ix), fy = y - static_cast<float>(iy);
	double scaled = fx * 1000000.0;
	float mixed = scaled + (fy * 1000000.0 - scaled) * ratio;
	float fraction = mixed / 1000000.0;
	float integer = ix + static_cast<double>(static_cast<float>(iy - ix)) * ratio;
	return fraction + integer;
}

/* validate_passes(); \a byTrigger reorders as blend_passes() does. */
Passes loadPasses(const Tree &row, bool byTrigger)
{
	const Tree &passes = row["passes"];
	Passes out;
	unsigned int seen = 0;

	if (passes.size() != 4)
		throw std::runtime_error("TF10 needs four passes");
	for (size_t i = 0; i < 4; i++) {
		double trigger = passes[i]["pass_trigger"].num();
		if (!(trigger == 0 || trigger == 1 || trigger == 2 || trigger == 3) ||
		    seen & 1u << static_cast<unsigned int>(trigger))
			throw std::runtime_error("TF10 pass triggers");
		unsigned int t = trigger;
		seen |= 1u << t;
		std::vector<double> &v = out[byTrigger ? t : i];
		v = passes[i]["values"].nums();
		if (v.size() != region().words ||
		    !std::all_of(v.begin(), v.end(), [](double x) { return std::isfinite(x); }))
			throw std::runtime_error("invalid TF10 runtime payload");
	}
	return out;
}

void flatten(const Tree &t, std::vector<double> &out)
{
	if (t.size() == 0) {
		out.push_back(t.isNull() ? 0 : t.num());
		return;
	}
	out.push_back(t.size());
	for (const Tree &item : t)
		flatten(item, out);
}

/* _region_pair() over the rows named by \a at. */
struct Pick {
	size_t a = 0, b = 0;
	float ratio = 0;
};

Pick pick(const Tree &rows, const std::vector<size_t> &at, const char *key, float value)
{
	for (size_t i = 0;; i++) {
		float end = rows[at[i]]["selection"][key][1].num();
		if (value <= end || i == at.size() - 1)
			return { at[i], at[i], 0 };
		float start = rows[at[i + 1]]["selection"][key][0].num();
		if (value < start)
			return { at[i], at[i + 1],
				 static_cast<float>((static_cast<double>(value) - end) /
						    (static_cast<double>(start) - end)) };
	}
}

/* blend_passes() of passes in trigger order. */
Passes blendPasses(Passes x, const Passes &y, float ratio)
{
	if (!(ratio >= 0 && ratio <= 1))
		throw std::runtime_error("TF10 ratio outside supported interpolation range");
	if (ratio == 0 || ratio == 1)
		return ratio == 0 ? x : y;
	for (unsigned int p = 0; p < 4; p++) {
		unsigned int at = 0;
		for (const auto &[name, count] : region().fields) {
			bool near = nearest(name);
			for (unsigned int i = at; i < at + count; i++) {
				if (name == "en")
					continue;
				if (near) {
					if (static_cast<float>(ratio + .5) >= 1)
						x[p][i] = y[p][i];
				} else {
					x[p][i] = blend(x[p][i], y[p][i], ratio);
				}
			}
			at += count;
		}
	}
	return x;
}

/* select_tf10() with one lens/zoom/scale/HDR/CCT branch. */
Passes selectPasses(const Tree &entry, double gain, double lux, double drc)
{
	const Tree &regions = entry["regions"];
	if (!regions.size())
		throw std::runtime_error("TF10 mode without regions");

	auto branch = [](const Tree &row) {
		std::vector<double> out;
		for (const char *key : { "lens_position", "lens_zoom", "post_scale_ratio",
					 "pre_scale_ratio", "hdr_triggers" })
			flatten(row["selection"][key], out);
		return out;
	};
	/* One CCT row per AEC region: its CCT range does not matter. */
	auto aecOf = [](const Tree &row) {
		std::vector<double> out;
		for (const char *key : { "drc_gain", "lux_index", "aec_gain" })
			flatten(row["selection"][key], out);
		return out;
	};
	for (size_t i = 0; i < regions.size(); i++) {
		if (branch(regions[i]) != branch(regions[0]))
			throw std::runtime_error("TF10 mode needs an explicit non-DRC/AEC branch");
		for (size_t j = 0; j < i; j++)
			if (aecOf(regions[i]) == aecOf(regions[j]))
				throw std::runtime_error("TF10 with several CCT rows is not supported");
	}

	/* _region_pair() */
	const std::string &control = entry["aec_exp_control"].str();
	if (control != "real_gain" && control != "lux_index")
		throw std::runtime_error("TF10 AEC control unknown");
	const char *key = control == "real_gain" ? "aec_gain" : "lux_index";
	const float value = finite(control == "real_gain" ? gain : lux);
	auto drcOf = [&](size_t row) { return regions[row]["selection"]["drc_gain"].nums(); };

	/* The AEC regions of the DRC branch that starts at row \a first. */
	auto aec = [&](size_t first, bool byTrigger) {
		std::vector<size_t> at;
		for (size_t i = first; i < regions.size() && drcOf(i) == drcOf(first); i++)
			at.push_back(i);
		const Pick p = pick(regions, at, key, value);
		if (p.a == p.b)
			return loadPasses(regions[p.a], byTrigger);
		return blendPasses(loadPasses(regions[p.a], true), loadPasses(regions[p.b], true), p.ratio);
	};

	std::vector<size_t> branches{ 0 };
	for (size_t i = 1; i < regions.size(); i++)
		if (drcOf(i) != drcOf(i - 1))
			branches.push_back(i);
	const Pick p = pick(regions, branches, "drc_gain", finite(drc));
	return p.a == p.b ? aec(p.a, false) : blendPasses(aec(p.a, true), aec(p.b, true), p.ratio);
}

/* map_chromatix() of one pass: TF_Chromatix words, read back signed. */
std::vector<int32_t> mapChromatix(const std::vector<double> &values, const Tree &reserve,
				  uint32_t masterEn, bool photo)
{
	std::vector<int32_t> words;
	const Tree &fields = reserve["fields"];
	std::vector<uint32_t> res;

	for (const auto &[name, count] : reserved().fields)
		res.push_back(name == "is_anr_strength_blender_mode" && !photo
				      ? 0 : static_cast<uint32_t>(static_cast<int64_t>(fields[name].num())));

	for (const auto &[name, count] : chromatix().fields) {
		/* _source_map(): a region field (with or without _tab), else reserve. */
		auto src = region().offset.find(name);
		if (src == region().offset.end())
			src = region().offset.find(name + "_tab");
		bool mapped = src != region().offset.end() && name != "tr_count_percentage_threshold";
		bool trunc = name == "en" || name == "video_first_frame_spatial_nr_percentage" ||
			     name == "scene_cut_recovery_time";
		auto r = reserved().offset.find(name);

		for (unsigned int k = 0; k < count; k++) {
			uint32_t word = 0;
			if (mapped) {
				float f = finite(values[src->second + k]);
				double v = f;
				if (trunc) {
					word = std::min(4294967295.0, std::max(0.0, std::trunc(v)));
				} else {
					/* round_i32() */
					v = v >= 0 ? std::floor(v + 0.5) : std::ceil(v - 0.5);
					word = static_cast<int32_t>(std::min(2147483647.0, std::max(-2147483648.0, v)));
				}
			} else if (r != reserved().offset.end()) {
				word = res[r->second];
			} else if (name == "master_en") {
				word = masterEn;
			}
			words.push_back(static_cast<int32_t>(word));
		}
	}
	return words;
}

/* TF_PARAM_FIELDS: word offsets of TfPassParameters. */
enum Param : unsigned int {
	EN, invalidMctfpImage, disableOutputIndications, disableUseIndications,
	disableLumaGhostDetection, disableChromaGhostDetection, smearInputsForDecisions,
	useAnrForDecisions_Y, useAnrForDecisions_C, enableLNR, enableNoiseEstByLuma,
	enableNoiseEstByChroma, paddingByReflection, sadYCalcMode, isSadC5x3, lnrLutShiftY,
	lnrLutShiftC, isDCI, indicationsDominateFsDecision, applyFsRankFilter, applyFsLpf,
	takeOofIndFrom, isSameBlendingForAllFrequencies, fsDecisionFreeParamShiftY,
	fsDecisionFreeParamShiftC, outOfFramePixelsConfidence, blendingMode,
	enableIndicationsDecreaseFactor, indicationsDecreaseFactor,
	invertTemporalBlendingWeights, ditherY, ditherCb, ditherCr, useAnroAsImgInput,
	useImgAsMctfpInput, morphErode, morphDilate, prngSeed, lnrStartIdxH, lnrStartIdxV,
	lnrScaleH, lnrScaleV, enableTransformConfidence, transformConfidenceVal,
	fsToA1MapY, fsToA1MapC = fsToA1MapY + 9, fsToA4MapY = fsToA1MapC + 9,
	fsToA4MapC = fsToA4MapY + 9, a2MinY = fsToA4MapC + 9, a2MinC, a2MaxY, a2MaxC,
	a2SlopeY, a2SlopeC, ParamWords,
};
static_assert(ParamWords == 86, "TfPassParameters layout");

constexpr Param kMaps[] = { fsToA1MapY, fsToA1MapC, fsToA4MapY, fsToA4MapC };

using Tf = std::array<int64_t, ParamWords>;
using Regs = std::array<uint32_t, kRegWords>;
using Refinement = std::array<int32_t, 28>;

int32_t s32(int64_t v)
{
	return static_cast<int32_t>(static_cast<uint32_t>(v));
}

/* ARM SDIV: truncating, x/0 = 0. */
int32_t sdiv(int32_t a, int32_t b)
{
	return b ? s32(static_cast<int64_t>(a) / b) : 0;
}

uint32_t bfi(uint32_t word, int64_t value, unsigned int shift, unsigned int width)
{
	uint32_t mask = ((1u << width) - 1) << shift;
	return (word & ~mask) | ((static_cast<uint32_t>(value) << shift) & mask);
}

struct Field {
	int64_t value;
	unsigned int shift, width;
};

uint32_t pack(std::initializer_list<Field> fields)
{
	uint32_t word = 0;
	for (const Field &f : fields)
		word = bfi(word, f.value, f.shift, f.width);
	return word;
}

/* Process_TF.h linInterpQ8 in 32-bit arithmetic. */
int32_t linQ8(int64_t v1, int64_t v2, int64_t dx)
{
	return s32(v1 + (s32((v2 - v1) * dx + 128) >> 8));
}

struct Chroma {
	std::vector<int32_t> words;
	const int32_t *operator()(const std::string &name) const
	{
		return &words.at(chromatix().offset.at(name));
	}
	int32_t operator[](const std::string &name) const { return *(*this)(name); }
};

/* _regular_fill(); \a ref is the pass' nine refinement words, null on pass 0. */
void regularFill(const Chroma &c, Tf &tf, Regs &R, int32_t *ref)
{
	auto morph = [](int32_t size) { return size == 0 ? 3 : size == 1 ? 1 : 2; };

	tf[useImgAsMctfpInput] = 0;
	tf[useAnroAsImgInput] = 0;
	tf[blendingMode] = c["blending_mode"];
	tf[indicationsDecreaseFactor] = c["indications_premultiply_factor"];
	tf[invertTemporalBlendingWeights] = c["invert_temporal_blending_weights"];
	tf[disableLumaGhostDetection] = c["disable_luma_ghost_detection"];
	tf[disableChromaGhostDetection] = c["disable_chroma_ghost_detection"];
	tf[ditherY] = c["dither_y"];
	tf[ditherCb] = c["dither_cb"];
	tf[ditherCr] = c["dither_cr"];
	tf[a2MinY] = c["a2_min_y"];
	tf[a2MaxY] = c["a2_max_y"];
	tf[a2MinC] = c["a2_min_c"];
	tf[a2MaxC] = c["a2_max_c"];
	tf[a2SlopeY] = c["a2_slope_y"];
	tf[a2SlopeC] = c["a2_slope_c"];
	tf[morphErode] = morph(c["morph_erode_size"]);
	tf[morphDilate] = morph(c["morph_dilate_size"]);
	if (ref) {
		ref[0] = c["tr_enable"];
		ref[1] = c["tr_fs_threshold"];
		ref[2] = c["tr_dead_zone"];
	}
	tf[disableUseIndications] = c["use_indications"] == 0;
	tf[smearInputsForDecisions] = c["smear_inputs_for_decisions"];
	tf[useAnrForDecisions_Y] = c["use_anr_for_decisions_y"];
	tf[useAnrForDecisions_C] = c["use_anr_for_decisions_c"];
	tf[enableNoiseEstByLuma] = c["enable_noise_est_by_luma"];
	tf[enableNoiseEstByChroma] = c["enable_noise_est_by_chroma"];
	tf[sadYCalcMode] = c["sad_y_calc_mode"];
	tf[isSadC5x3] = c["sad_c_calc_mode"];
	tf[isDCI] = c["is_dci_mode"];
	tf[indicationsDominateFsDecision] = c["indications_affect_fs_decision_also_directly"];
	tf[applyFsRankFilter] = c["apply_fs_rank_filter"];
	tf[applyFsLpf] = c["apply_fs_lpf"];
	tf[isSameBlendingForAllFrequencies] = c["is_same_blending_for_all_frequencies"];
	tf[outOfFramePixelsConfidence] = c["out_of_frame_pixels_confidence"];

	const int32_t *y = c("noise_params_y_ytb"), *cb = c("noise_params_cb_ytb"),
		      *cr = c("noise_params_cr_ytb");
	for (unsigned int i = 0; i < 17; i++)
		R[19 + i] = pack({ { y[i], 0, 12 }, { cb[i], 12, 10 }, { cr[i], 22, 10 } });
	unsigned int at = 36;
	for (const char *name : { "noise_params_y_ctb", "noise_params_cb_ctb", "noise_params_cr_ctb" }) {
		const int32_t *v = c(name);
		for (unsigned int i = 0; i < 4; i++)
			R[at++] = pack({ { v[2 * i], 0, 11 }, { v[2 * i + 1], 11, 11 } });
	}
	R[48] = pack({ { c["noise_params_y_uv_limit"], 0, 9 }, { c["noise_params_cb_uv_limit"], 9, 9 },
		       { c["noise_params_cr_uv_limit"], 18, 9 } });
	R[49] = pack({ { c["noise_params_y_top_lim"], 0, 12 }, { c["noise_params_cb_top_lim"], 12, 10 },
		       { c["noise_params_cr_top_lim"], 22, 10 } });
	R[50] = pack({ { c["noise_params_y_bot_lim"], 0, 12 }, { c["noise_params_cb_bot_lim"], 12, 10 },
		       { c["noise_params_cr_bot_lim"], 22, 10 } });
	R[79] = pack({ { c["a3_t1_scale_y"], 0, 5 }, { c["a3_t1_scale_c"], 5, 5 },
		       { c["a3_t2_scale_y"], 10, 6 }, { c["a3_t2_scale_c"], 16, 6 } });
	R[80] = pack({ { c["a3_t1_offs_y"], 0, 10 }, { c["a3_t1_offs_c"], 10, 10 } });
	R[81] = pack({ { c["a3_t2_offs_y"], 0, 12 }, { c["a3_t2_offs_c"], 12, 12 } });
	R[93] = pack({ { c["constant_blending_factor_y"], 0, 8 }, { c["constant_blending_factor_c"], 8, 8 } });

	const std::pair<Param, const char *> maps[] = {
		{ fsToA1MapY, "fs_to_a1_map_y" }, { fsToA1MapC, "fs_to_a1_map_c" },
		{ fsToA4MapY, "fs_to_a4_map_y" }, { fsToA4MapC, "fs_to_a4_map_c" },
	};
	for (const auto &[param, name] : maps)
		std::copy_n(c(name), 9, &tf[param]);

	/* Free parameters c2 (10 bits) and c4 (11 bits) share one rounding shift. */
	for (unsigned int k = 0; k < 2; k++) {
		const std::string ch = k ? "c" : "y";
		std::array<std::array<uint32_t, 10>, 4> sets;
		for (unsigned int n = 0; n < 4; n++) {
			const std::string num = std::to_string(n + 1);
			const int32_t *v = c("fs_decision_params_" + ch + "_c" + num);
			std::copy_n(v, 9, sets[n].begin());
			sets[n][9] = c["fs_decision_params_oof_" + ch + "_c" + num];
		}
		auto bits = [](const std::array<uint32_t, 10> &s) {
			int n = 0;
			for (uint32_t m = *std::max_element(s.begin(), s.end()); m; m >>= 1)
				n++;
			return n;
		};
		unsigned int shift = std::max({ 0, bits(sets[1]) - 10, bits(sets[3]) - 11 });
		auto free = [shift](uint32_t v, unsigned int width) {
			return std::min((1u << width) - 1, (v + ((1u << shift) >> 1)) >> shift);
		};
		for (unsigned int i = 0; i < 10; i++)
			R[(k ? 69 : 59) + i] = pack({ { sets[0][i], 0, 5 }, { free(sets[1][i], 10), 5, 10 },
						      { sets[2][i], 15, 6 }, { free(sets[3][i], 11), 21, 11 } });
		tf[k ? fsDecisionFreeParamShiftC : fsDecisionFreeParamShiftY] = shift;
	}
}

/*
 * _blender_fill(): a photo's full pass mixes the picture with its denoised
 * copy. Returns false when the pass is to be off.
 */
bool blenderFill(const Chroma &c, Tf &tf, Regs &R)
{
	const uint32_t strengths[4] = {
		static_cast<uint32_t>(c["anr_final_blender_luma_min_strength_high_freq"]),
		static_cast<uint32_t>(c["anr_final_blender_chroma_min_strength_high_freq"]),
		static_cast<uint32_t>(c["anr_final_blender_luma_min_strength_low_freq"]),
		static_cast<uint32_t>(c["anr_final_blender_chroma_min_strength_low_freq"]),
	};
	tf[morphDilate] = tf[morphErode] = 3;
	tf[useImgAsMctfpInput] = tf[useAnroAsImgInput] = 1;
	if (std::all_of(strengths, strengths + 4, [](uint32_t s) { return s == 256; }))
		return false;

	tf[fsDecisionFreeParamShiftY] = tf[fsDecisionFreeParamShiftC] = 3;
	tf[sadYCalcMode] = 3;
	tf[enableNoiseEstByLuma] = 1;
	tf[useAnrForDecisions_Y] = tf[useAnrForDecisions_C] = 1;
	tf[disableUseIndications] = 1;
	for (unsigned int k = 0; k < 2; k++) {
		const std::string name = std::string("anr_final_blender_strength_decision_") +
					 (k ? "cthr_" : "ythr_");
		const uint32_t low = c[name + "low"], high = c[name + "high"];
		const uint32_t t2 = (low << 1) & 0x7fffe, t4 = (high << 1) & 0x7fffe;
		const uint32_t word = (t2 < 1023 ? t2 & 0x3fe : 1023) << 5 |
				      (t4 < 2047 ? high << 22 : 0xffe00000);
		std::fill_n(&R[k ? 69 : 59], 9, word);
	}
	for (unsigned int j = 0; j < 4; j++)
		for (uint32_t k = 0; k < 9; k++) {
			const uint32_t v = 128 + 32 * k * (256 - strengths[j]);
			tf[kMaps[j] + k] = !k ? 0 : v < 0xff00 ? v >> 8 : 255;
		}
	return true;
}

/* _pass_dims() at upscale 1: ceil-even of size / 4^pass. */
int32_t passDim(unsigned int size, unsigned int pass)
{
	float v = static_cast<float>(size) / static_cast<float>(1u << (2 * pass));
	return std::ceil(v * 0.5) * 2;
}

/* _refinement_geometry(), Titan 170, no digital zoom; pass 1 to 3. */
void refinementGeometry(const Picture &picture, const Chroma &c, int32_t *ref, Regs &R,
			unsigned int pass)
{
	static constexpr int32_t kMaxY[] = { 0, 8, 4, 2 }, kMaxX[] = { 0, 10, 4, 2 };
	int32_t width = passDim(picture.width, pass), height = passDim(picture.height, pass);
	int32_t maxY = kMaxY[pass], maxX = kMaxX[pass];
	int32_t numX = std::min(maxX, sdiv(width - 2, 59));
	int32_t numY = std::min(maxY, sdiv(height - 4, 32));

	if (numX == 0 || numY == 0) {
		ref[0] = 0;
		return;
	}
	numX = std::min(c["tr_block_num_x"], numX);
	numY = std::min(c["tr_block_num_y"], numY);
	if (numX == 2)
		numY = std::min(numY, 4);

	int32_t bsx = std::min(sdiv(width - 2, numX), 334);
	int32_t q = sdiv(height - 4, numY);
	int32_t bsy = std::min(s32(static_cast<int64_t>(q) + (static_cast<uint32_t>(q) >> 31)) & ~1, 510);
	ref[3] = sdiv(s32(width - static_cast<int64_t>(bsx) * numX), 2);
	ref[4] = numX;
	ref[5] = bsx;
	ref[6] = s32(static_cast<int64_t>(sdiv(s32(height - static_cast<int64_t>(bsy) * numY), 4)) * 2);
	ref[7] = numY;
	ref[8] = bsy;

	uint32_t count = static_cast<uint32_t>(bsx) * static_cast<uint32_t>(bsy) *
			 static_cast<uint32_t>(c["tr_count_percentage_threshold"]);
	R[11] = bfi(R[11], count / 100, 0, 18);
}

/* _lnr(): optical-centre start index and scale, LUT shifts. */
void lnr(const Picture &picture, const Chroma &c, Tf &tf, unsigned int pass)
{
	const struct {
		const char *centre, *rect;
		unsigned int size;
		Param start, scale;
	} axes[] = {
		{ "lnr_opt_center_x", "lnr_ellipses_bounding_rect_w", picture.width, lnrStartIdxH, lnrScaleH },
		{ "lnr_opt_center_y", "lnr_ellipses_bounding_rect_h", picture.height, lnrStartIdxV, lnrScaleV },
	};
	for (const auto &a : axes) {
		uint32_t size = passDim(a.size, pass);
		uint32_t span = static_cast<uint32_t>(c[a.rect]) * size;
		uint32_t scale = span >> 14 ? (0xf0000u + (span >> 15)) / (span >> 14) : 0;
		uint32_t centre = (static_cast<uint32_t>(c[a.centre]) * size) >> 14;
		tf[a.start] = static_cast<int32_t>((0u - centre) * scale);
		tf[a.scale] = scale;
	}
	for (unsigned int k = 0; k < 2; k++) {
		const int32_t *v = c(k ? "lnr_lut_c" : "lnr_lut_y");
		tf[k ? lnrLutShiftC : lnrLutShiftY] =
			std::any_of(v, v + 16, [](int32_t x) { return static_cast<uint32_t>(x) > 255; });
	}
}

/* _REG_DEFAULTS */
Regs regDefaults()
{
	static const uint32_t decision[] = {
		0x08000000, 0x08018002, 0x08038004, 0x08058006, 0x08078008,
		0x0809800a, 0x080b800c, 0x080d800e, 0x080f8010, 0x02020001,
	};
	static const std::pair<unsigned int, uint32_t> words[] = {
		{ 0, 0x40184600 }, { 1, 0x40 }, { 2, 3 }, { 3, 5 }, { 9, 0x20341 }, { 10, 0xf0 },
		{ 12, 0x81001 }, { 18, 0x1010001 }, { 48, 0x7ffffff }, { 49, 0x0781e064 },
		{ 50, 0x0781e064 }, { 79, 0x1c71ef }, { 82, 0xfab4fa19 }, { 83, 0x2472 },
		{ 85, 0x18181818 }, { 86, 0x31313131 }, { 87, 0x49494949 }, { 88, 0x62626262 },
		{ 89, 0x7b7b7b7b }, { 90, 0x93939393 }, { 91, 0xacacacac }, { 92, 0xc5c5c5c5 },
		{ 93, 0x8080 },
	};
	Regs R = {};
	for (const auto &[i, v] : words)
		R[i] = v;
	std::fill(R.begin() + 19, R.begin() + 36, 0x0781e064);
	std::fill(R.begin() + 51, R.begin() + 59, 0x80808080);
	for (unsigned int i = 0; i < 20; i++)
		R[59 + i] = decision[i % 10];
	return R;
}

/* nclib_full() for one pass; \a ref is null on pass 0. */
void nclibPass(const Picture &picture, const TfJob &job, const Chroma &c, unsigned int p,
	       unsigned int confidence, bool hasRef, Tf &tf, Regs &R, int32_t *ref)
{
	tf[EN] = c["master_en"] ? c["en"] != 0 : 0;

	const bool strengthBlender = c["is_anr_strength_blender_mode"];
	if (tf[EN]) {
		R = regDefaults();
		if (job.kind != TfJob::Video || p || !strengthBlender)
			regularFill(c, tf, R, ref);
		else if (!blenderFill(c, tf, R))
			tf[EN] = 0;
	}

	if (tf[EN]) {
		tf[prngSeed] = bfi(1, job.frame, 1, 29);
		if (job.kind == TfJob::Prefilter) {
			for (Param n : { a2SlopeC, a2SlopeY, a2MinC, a2MinY, isDCI,
					 indicationsDominateFsDecision, applyFsRankFilter, applyFsLpf })
				tf[n] = 0;
			tf[useImgAsMctfpInput] = tf[useAnroAsImgInput] = 1;
			tf[disableChromaGhostDetection] = tf[disableLumaGhostDetection] = 1;
			tf[blendingMode] = 4;
			tf[sadYCalcMode] = 3;
		} else if (job.kind == TfJob::Temporal) {
			for (Param map : kMaps)
				for (unsigned int k = 0; k < 9; k++)
					tf[map + k] = 2048 * k / (63 * job.frame + 63);
			tf[a2SlopeC] = tf[a2SlopeY] = tf[a2MinC] = tf[a2MinY] = 0;
			tf[invertTemporalBlendingWeights] = 1;
			const int32_t w = std::max(0, 256 - sdiv(job.frame << 9, job.frames - 1));
			for (Param n : { a2MaxY, a2MaxC })
				tf[n] = sdiv(s32(tf[n] * w + 128), 256);
		} else if (!hasRef) {
			/* First video frame: a2 min = max = spatial-NR percentage point. */
			int32_t pct = c["video_first_frame_spatial_nr_percentage"];
			for (auto [lo, hi] : { std::pair{ a2MinY, a2MaxY }, std::pair{ a2MinC, a2MaxC } }) {
				int32_t q = s32((tf[hi] - tf[lo]) * pct);
				int32_t v = std::max(std::min(s32(tf[lo] + sdiv(q, 100)), 255), 0);
				tf[lo] = tf[hi] = v;
			}
		}
		bool both = tf[disableLumaGhostDetection] && tf[disableChromaGhostDetection];
		R[1] = bfi(R[1], both ? 1 : 2, 14, 2);
		tf[takeOofIndFrom] = job.kind == TfJob::Temporal || tf[useImgAsMctfpInput];
		tf[invalidMctfpImage] = !hasRef && !tf[useImgAsMctfpInput];
		if (p + 1 == picture.passes || tf[invalidMctfpImage])
			tf[disableUseIndications] = 1;
		tf[disableOutputIndications] = p == 0;
		if (ref && ref[0])
			refinementGeometry(picture, c, ref, R, p);
		if (std::equal(&tf[fsToA1MapY], &tf[fsToA1MapY] + 9, &tf[fsToA4MapY]) &&
		    std::equal(&tf[fsToA1MapC], &tf[fsToA1MapC] + 9, &tf[fsToA4MapC]) && !tf[isDCI])
			tf[isSameBlendingForAllFrequencies] = 1;
		if (tf[disableUseIndications])
			tf[indicationsDominateFsDecision] = 0;
		if (tf[blendingMode] == 0 && tf[smearInputsForDecisions])
			tf[smearInputsForDecisions] = 0;
		if (tf[invalidMctfpImage]) {
			tf[takeOofIndFrom] = 1;
			if (ref)
				ref[0] = 0;
			if (tf[blendingMode] == 3 || tf[blendingMode] == 4)
				tf[blendingMode] = 1;
			tf[enableNoiseEstByLuma] = tf[enableNoiseEstByChroma] = 0;
		} else {
			if (tf[disableLumaGhostDetection])
				tf[enableNoiseEstByLuma] = 0;
			if (tf[disableChromaGhostDetection])
				tf[enableNoiseEstByChroma] = 0;
		}
		tf[enableIndicationsDecreaseFactor] = tf[indicationsDecreaseFactor] != 16;
		tf[paddingByReflection] = c["padding_by_reflection_override"] ? c["padding_by_reflection"] : 0;
		tf[enableLNR] = strengthBlender ? 0 : c["enable_lnr"];
		if (tf[enableLNR]) {
			lnr(picture, c, tf, p);
			for (unsigned int k = 0; k < 2; k++) {
				unsigned int s = tf[k ? lnrLutShiftC : lnrLutShiftY];
				const int32_t *v = c(k ? "lnr_lut_c" : "lnr_lut_y");
				for (unsigned int i = 0; i < 4; i++) {
					uint32_t word = 0;
					for (unsigned int j = 0; j < 4; j++) {
						uint32_t x = static_cast<uint32_t>(v[4 * i + j]) + ((1u << s) >> 1);
						word |= std::min(255u, x >> s) << (8 * j);
					}
					R[51 + 4 * k + i] = word;
				}
			}
		}
		if (confidence != 256 && p == 0) {
			/* Transform confidence, full pass only. */
			for (Param map : kMaps) {
				int64_t first = tf[map];
				for (unsigned int i = 0; i < 9; i++)
					tf[map + i] = linQ8(first, tf[map + i], confidence);
			}
			for (Param n : { a2SlopeY, a2SlopeC })
				tf[n] = s32(s32(tf[n] * confidence + 128) >> 8);
			tf[a2MinY] = linQ8(tf[a2MaxY], tf[a2MinY], confidence);
			tf[a2MinC] = linQ8(tf[a2MaxC], tf[a2MinC], confidence);
		}
		tf[enableTransformConfidence] = 0;
	} else {
		tf[disableUseIndications] = tf[disableOutputIndications] = 1;
	}

	/* Packing */
	R[0] = bfi(R[0], tf[disableOutputIndications], 1, 1);
	R[0] = bfi(R[0], tf[disableUseIndications] == 0, 2, 1);
	if (tf[EN] != 1)
		return;
	R[0] = bfi(R[0], tf[invalidMctfpImage], 0, 1);
	const struct {
		Param name;
		unsigned int shift, width;
	} r0[] = {
		{ smearInputsForDecisions, 5, 1 }, { useAnrForDecisions_Y, 6, 1 },
		{ useAnrForDecisions_C, 7, 1 }, { enableLNR, 8, 1 }, { enableNoiseEstByLuma, 9, 1 },
		{ enableNoiseEstByChroma, 10, 1 }, { paddingByReflection, 11, 1 }, { sadYCalcMode, 12, 2 },
		{ isSadC5x3, 14, 1 }, { lnrLutShiftY, 15, 1 }, { lnrLutShiftC, 16, 1 }, { isDCI, 17, 1 },
		{ indicationsDominateFsDecision, 18, 1 }, { applyFsRankFilter, 19, 1 }, { applyFsLpf, 20, 1 },
		{ takeOofIndFrom, 21, 1 }, { isSameBlendingForAllFrequencies, 22, 1 },
		{ fsDecisionFreeParamShiftY, 23, 2 }, { fsDecisionFreeParamShiftC, 25, 2 },
		{ outOfFramePixelsConfidence, 27, 4 }, { disableLumaGhostDetection, 3, 1 },
		{ disableChromaGhostDetection, 4, 1 },
	};
	for (const auto &f : r0)
		R[0] = bfi(R[0], tf[f.name], f.shift, f.width);
	R[1] = bfi(R[1], tf[blendingMode], 8, 3);
	uint32_t dec = tf[enableIndicationsDecreaseFactor]
			       ? (static_cast<uint32_t>(tf[indicationsDecreaseFactor]) << 2) & 0x7c : 0x40;
	R[1] = (R[1] & ~0x7cu) | dec;
	const std::pair<Param, unsigned int> r1[] = {
		{ invertTemporalBlendingWeights, 7 }, { ditherY, 11 }, { ditherCb, 12 },
		{ ditherCr, 13 }, { useAnroAsImgInput, 16 }, { useImgAsMctfpInput, 17 },
	};
	for (const auto &[name, shift] : r1)
		R[1] = bfi(R[1], tf[name], shift, 1);
	for (auto [at, name] : { std::pair{ 2, morphErode }, std::pair{ 3, morphDilate } }) {
		int64_t m = tf[name];
		R[at] = static_cast<uint32_t>(m - 1) <= 1 ? bfi(R[at] | 1, m, 1, 2) : R[at] & ~7u;
	}
	R[9] = bfi(R[9], tf[prngSeed], 0, 30);
	if (tf[enableLNR] == 1) {
		R[6] = bfi(R[6], tf[lnrStartIdxH], 0, 21);
		R[15] = bfi(R[15], tf[lnrStartIdxV], 0, 21);
		R[16] = (static_cast<uint32_t>(tf[lnrScaleH]) & 0xffff) |
			(static_cast<uint32_t>(tf[lnrScaleV]) << 16);
	}
	for (unsigned int i = 0; i < 9; i++)
		R[84 + i] = pack({ { tf[fsToA1MapY + i], 0, 8 }, { tf[fsToA1MapC + i], 8, 8 },
				   { tf[fsToA4MapY + i], 16, 8 }, { tf[fsToA4MapC + i], 24, 8 } });
	R[83] = pack({ { tf[a2SlopeY], 0, 8 }, { tf[a2SlopeC], 8, 8 } }) | (R[83] & 0xffff0000);
	R[82] = pack({ { tf[a2MinY], 0, 8 }, { tf[a2MaxY], 8, 8 }, { tf[a2MinC], 16, 8 }, { tf[a2MaxC], 24, 8 } });
	if (ref && ref[0]) {
		R[10] = bfi(bfi(bfi(R[10], ref[0], 0, 1), ref[2], 11, 2), ref[1], 2, 6);
		R[18] = bfi(bfi(bfi(R[18], ref[8], 19, 9), ref[6], 0, 14), ref[7], 14, 5);
		R[12] = bfi(bfi(bfi(R[12], ref[5], 13, 10), ref[3], 0, 10), ref[4], 10, 3);
	} else {
		R[10] &= 0xffffe702;
		R[12] = (R[12] & 0xff800000) | 0x78400;
		R[18] = (R[18] & 0xf0000000) | 0x1004000;
	}
}

/* iq_tf_parameters(): the IQ TfParameters of one pass from its registers. */
void iqPass(const Regs &R, uint32_t *tf)
{
	auto bits = [&R](unsigned int w, unsigned int s, unsigned int n = 1) {
		return (R[w] >> s) & ((1u << n) - 1);
	};
	const struct {
		Param name;
		unsigned int reg, shift, width;
	} fields[] = {
		{ invalidMctfpImage, 0, 0, 1 }, { disableOutputIndications, 0, 1, 1 },
		{ disableLumaGhostDetection, 0, 3, 1 }, { disableChromaGhostDetection, 0, 4, 1 },
		{ smearInputsForDecisions, 0, 5, 1 }, { useAnrForDecisions_Y, 0, 6, 1 },
		{ useAnrForDecisions_C, 0, 7, 1 }, { enableLNR, 0, 8, 1 }, { enableNoiseEstByLuma, 0, 9, 1 },
		{ enableNoiseEstByChroma, 0, 10, 1 }, { paddingByReflection, 0, 11, 1 },
		{ sadYCalcMode, 0, 12, 2 }, { isSadC5x3, 0, 14, 1 }, { lnrLutShiftY, 0, 15, 1 },
		{ lnrLutShiftC, 0, 16, 1 }, { isDCI, 0, 17, 1 }, { indicationsDominateFsDecision, 0, 18, 1 },
		{ applyFsRankFilter, 0, 19, 1 }, { applyFsLpf, 0, 20, 1 }, { takeOofIndFrom, 0, 21, 1 },
		{ isSameBlendingForAllFrequencies, 0, 22, 1 }, { fsDecisionFreeParamShiftY, 0, 23, 2 },
		{ fsDecisionFreeParamShiftC, 0, 25, 2 }, { outOfFramePixelsConfidence, 0, 27, 4 },
		{ useImgAsMctfpInput, 1, 17, 1 }, { useAnroAsImgInput, 1, 16, 1 }, { ditherCr, 1, 13, 1 },
		{ ditherCb, 1, 12, 1 }, { ditherY, 1, 11, 1 }, { blendingMode, 1, 8, 3 },
		{ indicationsDecreaseFactor, 1, 2, 5 }, { invertTemporalBlendingWeights, 1, 7, 1 },
		{ morphErode, 2, 1, 2 }, { morphDilate, 3, 1, 2 }, { lnrScaleH, 16, 0, 16 },
		{ lnrScaleV, 16, 16, 16 }, { a2MinY, 82, 0, 8 }, { a2MinC, 82, 16, 8 },
		{ a2MaxY, 82, 8, 8 }, { a2MaxC, 82, 24, 8 }, { a2SlopeY, 83, 0, 8 },
		{ a2SlopeC, 83, 8, 8 },
	};
	for (const auto &f : fields)
		tf[f.name] = bits(f.reg, f.shift, f.width);
	tf[disableUseIndications] = 1 - bits(0, 2);
	tf[enableIndicationsDecreaseFactor] = (R[1] & 0x7c) != 0x40;
	for (auto [name, reg] : { std::pair{ lnrStartIdxH, 6 }, std::pair{ lnrStartIdxV, 15 } })
		tf[name] = (R[reg] & 0x1fffff) | (R[reg] & 0x100000 ? 0xffe00000 : 0);
	for (unsigned int j = 0; j < 4; j++)
		for (unsigned int i = 0; i < 9; i++)
			tf[kMaps[j] + i] = bits(84 + i, 8 * j, 8);
	tf[transformConfidenceVal] = 256;
}

} /* namespace */

Tf10 tf10(const Tree &entry, double gain, double lux, double drc, unsigned int confidence,
	  bool hasRef, const Picture &picture, const TfJob &job)
{
	const unsigned int npass = picture.passes;
	if (!npass || npass > kPasses || (job.kind == TfJob::Temporal && job.frames < 2))
		throw std::runtime_error("TF10: bad job");
	const Passes passes = selectPasses(entry, gain, lux, drc);
	uint32_t masterEn = static_cast<int64_t>(entry["enable_raw"].num());
	Refinement refinement = {};
	Tf10 out = {};
	std::array<int64_t, kPasses> enable = {};

	for (unsigned int p = 0; p < npass; p++) {
		Chroma c{ mapChromatix(passes[p], entry["reserve"][size_t{ p }], masterEn, job.photo) };
		Tf tf = {};
		out.regs[p] = {};
		nclibPass(picture, job, c, p, confidence, hasRef, tf, out.regs[p],
			  p ? &refinement[9 * (p - 1)] : nullptr);
		enable[p] = job.anr[p] ? tf[EN] : 0;
	}
	refinement[27] = 1;

	/* Unused passes are unpacked from a cleared register cache. */
	for (unsigned int p = 0; p < 4; p++) {
		iqPass(out.regs[p], &out.iq[p * ParamWords]);
		out.iq[p * ParamWords + EN] = enable[p] & 1;
	}
	for (unsigned int p = 1; p < 4; p++)
		if (!out.iq[p * ParamWords + EN])
			refinement[9 * (p - 1)] = 0;
	std::copy(refinement.begin(), refinement.end(), out.refinement.begin());
	return out;
}

} /* namespace libcamera::camssipe */
