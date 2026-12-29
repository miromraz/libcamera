/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * CAMSS IPE colour stage: the qcom-icp-ipe mem2mem node after the VFE PIX
 */

#include "camss_ipe.h"

#include <algorithm>
#include <bit>
#include <chrono>
#include <cmath>
#include <dirent.h>
#include <fcntl.h>
#include <fstream>
#include <poll.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <tuple>

#include <linux/v4l2-controls.h>
#include <linux/videodev2.h>

#include <libcamera/base/file.h>
#include <libcamera/base/log.h>
#include <libcamera/base/unique_fd.h>
#include <libcamera/base/utils.h>

#include <libcamera/controls.h>
#include <libcamera/formats.h>

#include "libcamera/internal/global_configuration.h"
#include "libcamera/internal/v4l2_videodevice.h"
#include "libcamera/internal/yaml_parser.h"

namespace libcamera {

LOG_DECLARE_CATEGORY(Camss)

namespace camss {

namespace {


/* The driver's private control range (icp-ipe-m2m.c) */
constexpr unsigned int kIpeCidBase = V4L2_CID_USER_BASE + 0x1300;
constexpr unsigned int kIpeStages = 0;
constexpr unsigned int kIpeCcm = 1;
constexpr unsigned int kIpeAsfRegs = 6;
constexpr unsigned int kIpeGamma = 4;
constexpr unsigned int kIpeAnrParams = 8;
constexpr unsigned int kIpeAnrRegs = 9;
constexpr unsigned int kIpeLtmParams = 10;
constexpr unsigned int kIpeLtmLuts = 11;
constexpr unsigned int kLtmParamWords = 23;
constexpr unsigned int kLtmLutWords = 684;
/* Parameter word that lets the LTM change the image */
constexpr unsigned int kLtmImageProcessing = 22;
/* Gains up to this leave the image alone; gATM's LTM gains step by 1/64 */
constexpr float kLtmUnit = 1.0f + 1.0f / 64;
/* Word offsets of the tables: tone curve, scale and the first reverse gamma */
constexpr unsigned int kLtmCurve = 140;
constexpr unsigned int kLtmScale = 204;
constexpr unsigned int kLtmLce = 332;
constexpr unsigned int kLtmIgamma = 364;
/* Share of a new gain taken per frame */
constexpr float kLtmSpeed = 0.2f;
constexpr unsigned int kAnrWords = 327;
constexpr unsigned int kIpeTfParams = 12;
constexpr unsigned int kIpeTfRegs = 13;
constexpr unsigned int kIpeTfReset = 15;
constexpr unsigned int kIpeReferenceLut = 25;
constexpr unsigned int kTfParamWords = 86;
constexpr unsigned int kTfRegWords = 94;
constexpr int32_t kTf = 1 << 7;
constexpr int32_t kGamma = 1 << 3;
constexpr int32_t kLtm = 1 << 6;
constexpr int32_t kCac = 1 << 11;
constexpr unsigned int kIpeInputIca = 17;
/* eightBitOutputAlignment in the input ICA control */
constexpr unsigned int kIcaAlignment = 5;

/*
 * Consecutive entries with the same offset are one control: the YAML parser
 * takes at most 1000 list elements.
 */
bool parseControls(const ValueNode &list, std::vector<IpeTuning::Control> *controls)
{
	for (const ValueNode &entry : list.asList()) {
		std::optional<uint32_t> id = entry["offset"].get<uint32_t>();
		std::optional<std::vector<int32_t>> values =
			entry["values"].get<std::vector<int32_t>>();
		/* The pipeline owns STAGES and the matrix. */
		if (!id || *id == kIpeStages || *id == kIpeCcm || !values ||
		    values->empty())
			return false;
		if (!controls->empty() && controls->back().offset == *id)
			controls->back().values.insert(controls->back().values.end(),
						       values->begin(), values->end());
		else
			controls->push_back({ *id, std::move(*values) });
	}

	return true;
}

/*
 * Each row is [word index, float32 gain bits, signed word, ...]. Adjacent
 * rows for one word allow splitting a long curve at the YAML list limit.
 * A complete gain-1 base lets the same lookup handle gain decreases, large
 * jumps and the first frame after reconfiguration. Older readers ignore
 * anrSteps and continue using the quarter-stop anrGains fallback.
 */
bool parseAnrSteps(const ValueNode &rows, IpeTuning *result)
{
	const IpeTuning::Control *base = nullptr;
	for (const auto &control : result->controls) {
		if (control.offset == kIpeAnrRegs) {
			if (base || control.values.size() != kAnrWords)
				return false;
			base = &control;
		}
	}
	if (!base || !rows.isList() || !rows.size())
		return false;

	auto &words = result->anrSteps;
	for (const ValueNode &row : rows.asList()) {
		auto data = row.get<std::vector<int32_t>>();
		if (!data || data->size() < 3 || !(data->size() % 2))
			return false;
		unsigned int index = (*data)[0];
		if (index >= kAnrWords || (!words.empty() && index < words.back().index))
			return false;
		if (words.empty() || index != words.back().index)
			words.push_back({ index, {} });

		auto &steps = words.back().steps;
		for (size_t i = 1; i < data->size(); i += 2) {
			float gain = std::bit_cast<float>((*data)[i]);
			int32_t value = (*data)[i + 1];
			if (!std::isfinite(gain) ||
			    (steps.empty() ? gain != 1 || value != base->values[index]
					   : gain <= steps.back().gain))
				return false;
			steps.push_back({ gain, value });
		}
	}

	return true;
}

bool parseLtm(const ValueNode &node, IpeTuning *result)
{
	auto ints = [&](const char *key, size_t size) -> std::optional<std::vector<int32_t>> {
		auto values = node[key].get<std::vector<int32_t>>();
		if (!values || values->size() != size)
			return std::nullopt;
		return values;
	};
	auto params = ints("params", kLtmParamWords);
	auto lut = ints("lut", kLtmLutWords);
	auto curve = ints("curve", 65);
	auto scale = ints("scale", 65);
	if (!params || !lut || !curve || !scale)
		return false;

	IpeTuning::Ltm ltm{ std::move(*params), std::move(*lut), {}, {}, {} };
	std::copy(curve->begin(), curve->end(), ltm.curve.begin());
	std::copy(scale->begin(), scale->end(), ltm.scale.begin());

	unsigned int count = 0;
	for (const ValueNode &entry : node["gamma"].asList()) {
		std::optional<double> value = entry.get<double>();
		if (!value || !std::isfinite(*value) || count >= ltm.gamma.size())
			return false;
		ltm.gamma[count++] = *value;
	}
	if (count != ltm.gamma.size())
		return false;

	result->ltm = std::move(ltm);
	return true;
}

/* [first, last] of a trigger region, above \a previous when there is one */
bool parseRange(const ValueNode &node, const std::array<double, 2> *previous,
		std::array<double, 2> *range)
{
	auto values = node.get<std::vector<double>>();
	if (!values || values->size() != 2 || !((*values)[0] <= (*values)[1]) ||
	    (previous && !((*values)[0] > (*previous)[1])))
		return false;
	*range = { (*values)[0], (*values)[1] };
	return true;
}

bool parseTriggers(const ValueNode &list, IpeTuning *result)
{
	for (const ValueNode &entry : list.asList()) {
		std::optional<uint32_t> id = entry["offset"].get<uint32_t>();
		if (!id || *id == kIpeStages || *id == kIpeCcm)
			return false;

		IpeTuning::Trigger trigger{ *id, {} };
		size_t size = 0;
		for (const ValueNode &luxNode : entry["lux"].asList()) {
			IpeTuning::Trigger::Lux lux;
			if (!parseRange(luxNode["range"],
					trigger.lux.empty() ? nullptr : &trigger.lux.back().range,
					&lux.range))
				return false;
			for (const ValueNode &cctNode : luxNode["ccts"].asList()) {
				IpeTuning::Trigger::Cct cct;
				auto values = cctNode["values"].get<std::vector<double>>();
				if (!values || values->empty() || (size && values->size() != size) ||
				    !parseRange(cctNode["range"],
						lux.ccts.empty() ? nullptr : &lux.ccts.back().range,
						&cct.range))
					return false;
				size = values->size();
				cct.values = std::move(*values);
				lux.ccts.push_back(std::move(cct));
			}
			if (lux.ccts.empty())
				return false;
			trigger.lux.push_back(std::move(lux));
		}
		if (trigger.lux.empty())
			return false;
		result->triggers.push_back(std::move(trigger));
	}

	return true;
}

/* The regions around \a x and the share of the second, as stock's GetIndexPtTrigger. */
template<typename T>
std::tuple<const T &, const T &, double> blendRegions(const std::vector<T> &regions, double x)
{
	for (size_t i = 0; i < regions.size(); i++) {
		if (x > regions[i].range[1])
			continue;
		if (!i || x >= regions[i].range[0])
			return { regions[i], regions[i], 0.0 };
		const double last = regions[i - 1].range[1];
		return { regions[i - 1], regions[i], (x - last) / (regions[i].range[0] - last) };
	}
	return { regions.back(), regions.back(), 0.0 };
}

} /* namespace */

/*
 * The tuning file, YAML or JSON:
 *   stages: <STAGES bitmask>
 *   ccmOffset: [r, g, b]
 *   controls: [ { offset: <from the control base>, values: [...] }, ... ]
 *   anrGains: [ { gain: <total gain>, controls: [ ... ] }, ... ]  (optional,
 *             ascending gain, the same control offsets in every node; with
 *             anrSteps, the node's ANR registers are not used)
 *   triggers: [ { offset: <from the control base>, lux: [ { range: [first, last],
 *             ccts: [ { range: [first, last], values: [...] }, ... ] }, ... ] }, ... ]
 *             (optional: controls that follow the brightness index and the
 *             colour temperature)
 *   inputGamma: [65 knots]  (optional, needs ltm with its reverse gamma)
 *   cacMaxGain: <total gain>  (optional: the CAC stage is off from there on;
 *             with pyramid the driver's file for this size needs a template
 *             without the stage, or the driver refuses those frames)
 */
int parseIpeTuning(const std::string &path, IpeTuning *tuning)
{
	File file(path);
	if (!file.open(File::OpenModeFlag::ReadOnly))
		return file.error();

	std::unique_ptr<ValueNode> root = YamlParser::parse(file);
	if (!root)
		return -EINVAL;

	IpeTuning result;
	std::optional<int32_t> stages = (*root)["stages"].get<int32_t>();
	std::optional<std::vector<int32_t>> offset =
		(*root)["ccmOffset"].get<std::vector<int32_t>>();
	if (!stages || !offset || offset->size() != 3)
		return -EINVAL;
	result.stages = *stages;
	std::copy(offset->begin(), offset->end(), result.ccmOffset.begin());

	if (!parseControls((*root)["controls"], &result.controls))
		return -EINVAL;

	for (const IpeTuning::Control &control : result.controls) {
		if (control.offset == kIpeInputIca && control.values.size() > kIcaAlignment &&
		    control.values[kIcaAlignment] == 1)
			result.ccmScale = 1;
	}

	for (const ValueNode &entry : (*root)["anrGains"].asList()) {
		std::optional<double> gain = entry["gain"].get<double>();
		if (!gain || !(*gain > 0) ||
		    (!result.anrGains.empty() && *gain <= result.anrGains.back().gain))
			return -EINVAL;

		IpeTuning::GainNode node{ *gain, {} };
		if (!parseControls(entry["controls"], &node.controls) ||
		    node.controls.empty())
			return -EINVAL;
		if (entry.contains("first") && !parseControls(entry["first"], &node.first))
			return -EINVAL;

		/* Every node sets the same controls: a frame must not keep the previous node's. */
		auto sameOffset = [](const IpeTuning::Control &a, const IpeTuning::Control &b) {
			return a.offset == b.offset;
		};
		if (!result.anrGains.empty() &&
		    !std::equal(node.controls.begin(), node.controls.end(),
				result.anrGains[0].controls.begin(),
				result.anrGains[0].controls.end(), sameOffset))
			return -EINVAL;
		result.anrGains.push_back(std::move(node));
	}

	result.pyramid = (*root)["pyramid"].get<bool>(false);
	/* The input ICA is the driver's there, and it aligns as stock does. */
	if (result.pyramid)
		result.ccmScale = 1;

	if (root->contains("ltm") && !parseLtm((*root)["ltm"], &result))
		return -EINVAL;

	if (root->contains("inputGamma")) {
		auto curve = (*root)["inputGamma"].get<std::vector<uint16_t>>();
		if (!curve || curve->size() != 65 || curve->back() > 1023 ||
		    !std::is_sorted(curve->begin(), curve->end()) || !result.ltm)
			return -EINVAL;
		result.inputGamma = std::move(*curve);
		result.stages |= kLtm;
	}

	if (root->contains("asfRadialAnchor")) {
		std::array<float, 3> anchor;
		unsigned int count = 0;
		for (const ValueNode &entry : (*root)["asfRadialAnchor"].asList()) {
			std::optional<double> value = entry.get<double>();
			if (!value || !(*value >= 0 && *value <= 1) || count >= anchor.size())
				return -EINVAL;
			anchor[count++] = *value;
		}
		if (count != anchor.size())
			return -EINVAL;
		result.asfRadialAnchor = anchor;
	}

	if (root->contains("cacMaxGain")) {
		result.cacMaxGain = (*root)["cacMaxGain"].get<double>();
		if (!result.cacMaxGain || !(*result.cacMaxGain > 0) || !(result.stages & kCac))
			return -EINVAL;
	}

	if (root->contains("triggers") && !parseTriggers((*root)["triggers"], &result))
		return -EINVAL;

	if (root->contains("anrSteps") && !parseAnrSteps((*root)["anrSteps"], &result))
		return -EINVAL;

	*tuning = std::move(result);
	return 0;
}

/*
 * The search order of ipaConfigurationFile() in ipa_proxy.cpp, without its
 * LIBCAMERA_<IPA>_TUNING_FILE override: that names the IPA tuning, not this
 * one (LIBCAMERA_CAMSS_IPE_TUNING_FILE is checked by the caller).
 */
std::string findIpeTuning(const GlobalConfiguration &configuration,
			  const std::string &name)
{
	std::vector<std::string> paths;
	for (const auto &dir : configuration.listOption({ "ipa", "config_paths" })
				       .value_or(utils::defopt)) {
		if (!dir.empty())
			paths.push_back(dir + "/camss/" + name);
	}

	std::string root = utils::libcameraSourcePath();
	if (!root.empty()) {
		paths.push_back(root + "src/ipa/camss/data/" + name);
	} else {
		for (const auto &dir : utils::split(IPA_CONFIG_DIR, ":"))
			paths.push_back(std::string(dir) + "/camss/" + name);
	}

	for (const auto &path : paths) {
		if (File::exists(path))
			return path;
	}

	return {};
}

namespace {

std::optional<IpeTuning> loadIpeTuning(const std::string &path, const Size &size)
{
	if (path.empty())
		return std::nullopt;

	IpeTuning tuning;
	int ret = parseIpeTuning(path, &tuning);
	if (ret) {
		LOG(Camss, Warning) << "Invalid IPE tuning " << path << ": " << strerror(-ret);
		return std::nullopt;
	}

	LOG(Camss, Info) << "IPE tuning " << path << " for " << size;
	return tuning;
}

} /* namespace */

std::optional<IpeTuning> findIpeSizeTuning(const GlobalConfiguration &configuration,
					   const std::string &model, const Size &size,
					   bool still)
{
	const std::string name = model + "-ipe-" + size.toString();
	std::string path;
	if (still)
		path = findIpeTuning(configuration, name + "-still.yaml");
	if (path.empty())
		path = findIpeTuning(configuration, name + ".yaml");
	return loadIpeTuning(path, size);
}

std::optional<IpeTuning> findIpeVideoTuning(const GlobalConfiguration &configuration,
					    const std::string &model, const Size &size)
{
	return loadIpeTuning(findIpeTuning(configuration, model + "-ipe-" + size.toString() +
							  "-video.yaml"), size);
}

std::array<int32_t, 12> ipeCcm(Span<const float, 9> ccm,
			       const std::array<int32_t, 3> &offset, unsigned int scale)
{
	std::array<int32_t, 12> values;

	/* The control range is signed 12-bit; stock rounds half away from 0. */
	for (unsigned int i = 0; i < 9; i++)
		values[i] = std::clamp<int32_t>(scale * std::lround(ccm[i] * 128.0f),
						-2048, 2047);
	std::copy(offset.begin(), offset.end(), values.begin() + 9);

	return values;
}

std::array<int32_t, 4> ipeAsfRadial(const Size &size, const std::array<float, 3> &anchor)
{
	const int x = size.width / 2, y = size.height / 2;
	const float square = x * x + y * y;
	int exp;
	std::frexp(square, &exp);
	const int shift = std::max(exp - 12, 0);

	std::array<int32_t, 4> words;
	for (unsigned int i = 0; i < 3; i++)
		words[i] = static_cast<int32_t>(square * anchor[i] / (1 << shift)) & 0xfff;
	/* rSquareShift, and rSquareScale fixed at 64. */
	words[3] = shift | 64 << 8;

	return words;
}

void ipeLtmNeutral(IpeTuning *tuning)
{
	if (tuning->inputGamma.empty()) {
		tuning->ltm.reset();
		return;
	}

	std::vector<int32_t> &lut = tuning->ltm->lut;
	std::fill(lut.begin() + kLtmCurve, lut.begin() + kLtmScale + 64, 0);
	std::fill(lut.begin() + kLtmLce, lut.begin() + kLtmIgamma, 0);
	tuning->ltm->neutral = true;
	/* The environment may have replaced the stages. */
	tuning->stages |= kLtm;
}

std::array<float, 65> ipeLtmLinearGain(const std::array<float, 65> &gain,
				       Span<const int32_t> gamma)
{
	if (gamma.size() < 257)
		return gain;

	std::array<float, 65> linear;
	for (unsigned int i = 0; i < 65; i++) {
		const float at = std::clamp(gamma[4 * i], 0, 1023) / 16.0f;
		const unsigned int k = at;
		linear[i] = gain[k] + (gain[k + 1] - gain[k]) * (at - k);
	}

	return linear;
}

/* Every operation rounds to float32 as in stock; only the final mix is fused. */
__attribute__((optimize("fp-contract=off")))
std::vector<int32_t> ipeLtmLut(const IpeTuning::Ltm &ltm,
			       const std::array<float, 65> &gain, float darkGain)
{
	const float drcGain = gain[0];
	float drcCurve = 1.0f;
	if (drcGain > 2047.0f / 1024.0f)
		drcCurve = std::clamp((drcGain - 1.0f) / (2047.0f / 1024.0f), 1.0f, 3.6f);

	/* The scale table: the gain the gamma output needs over the input. */
	std::array<float, 65> temp;
	temp[0] = 1024.0f;
	for (unsigned int i = 1; i < 65; i++) {
		/* The linear input of the bin, from the reverse gamma table. */
		const float in = i < 64 ? static_cast<float>((ltm.lut[kLtmIgamma + i] & 0x3fff) / 4)
					: 4095.0f;
		const float v = gain[i] * in * 64.0f;
		const float index = std::clamp(v / 4095.0f, 0.0f, 64.0f);
		const unsigned int x = static_cast<unsigned int>(index);
		const float low = ltm.gamma[x] * 4.0f;
		const float high = x + 1 >= 64 ? 4096.0f : ltm.gamma[x + 1] * 4.0f;
		const float eq = std::clamp((high - low) * (index - x) + low, 0.0f, 4095.0f);
		temp[i] = std::clamp(1024.0f * (eq / (64.0f * i) - 1.0f) / drcCurve,
				     0.0f, 2047.0f);
	}
	temp[0] = temp[1];
	temp[64] = temp[63];

	/* Monotonic falling, then smoothed above the flat dark end. */
	float max = temp[64];
	for (int i = 64; i >= 0; i--) {
		if (temp[i] < max)
			temp[i] = max;
		else
			max = temp[i];
	}
	unsigned int maxIndex = 1;
	for (unsigned int i = 2; i < 64 / 3; i++) {
		if (temp[i] == max)
			maxIndex = i;
	}
	for (unsigned int pass = 0; pass < 3; pass++) {
		for (unsigned int i = maxIndex + 1; i < 64; i++)
			temp[i] = (temp[i - 1] + temp[i] + temp[i + 1]) / 3.0f;
	}

	std::array<float, 65> curve;
	for (unsigned int i = 0; i < 65; i++)
		curve[i] = static_cast<float>(64 * i) * drcCurve;
	const int flat = std::floor(64.0f / (drcGain * 3.0f));
	const int span = 64 - flat;
	for (int i = 0; i <= span; i++)
		curve[i + flat] *= span ? static_cast<float>(span - i) / span : 0.0f;
	for (unsigned int pass = 0; pass < 4; pass++) {
		for (unsigned int i = 1; i < 64; i++)
			curve[i] = (curve[i - 1] + curve[i] + curve[i + 1]) / 3.0f;
	}

	/* Mix with the tuned curve and scale by the dark DRC gain. */
	const float mix = std::clamp(2.0f - darkGain, 0.0f, 1.0f);
	const float ratio = mix > 0 ? 3.0f : 1.0f;
	std::array<int, 65> toneCurve, scale;
	for (unsigned int i = 0; i < 65; i++) {
		const float base = curve[i] * ratio;
		toneCurve[i] = std::round(std::fma(ltm.curve[i] - base, mix, base));
		const float a = ltm.scale[i] * mix;
		const float b = temp[i] / ratio;
		scale[i] = static_cast<int16_t>(a > b ? a : b);
	}

	/* 12 bit base and delta words; a negative delta or base has bit 11 set. */
	std::vector<int32_t> lut = ltm.lut;
	auto pack = [&](unsigned int offset, const std::array<int, 65> &table,
			int limit, bool isSigned) {
		for (unsigned int i = 0; i < 64; i++) {
			const int v = std::min(table[i], limit);
			const int diff = std::min(table[i + 1], limit) - v;
			uint32_t base = v;
			uint32_t delta = diff;
			if (isSigned && (base >> 15))
				base |= 1 << 11;
			if (diff >> 15)
				delta |= 1 << 11;
			lut[offset + i] = (delta & 0xfff) << 12 | (base & 0xfff);
		}
	};
	pack(kLtmCurve, toneCurve, 4095, false);
	pack(kLtmScale, scale, 2047, true);

	return lut;
}

/*
 * Set the brightness and colour temperature regions around \a lux and \a cct
 * for the next frame, if the tuning has triggers. The LTM undoes the gamma among
 * them, so this comes before setLtm().
 */
int Ipe::setTriggers(std::optional<float> lux, double cct)
{
	/* Without a brightness index the static controls stay. */
	for (size_t i = 0; lux && i < tuning_.triggers.size(); i++) {
		const unsigned int offset = tuning_.triggers[i].offset;
		std::vector<int32_t> control = ipeTriggerValues(tuning_.triggers[i], *lux, cct);
		if (control == triggerValues_[i])
			continue;
		int ret = setControl(offset, control);
		if (ret)
			return ret;
		if (offset == kIpeGamma && (tuning_.stages & kGamma))
			gamma_ = control;
		triggerValues_[i] = std::move(control);
	}

	return 0;
}

int Ipe::setLtm(const std::array<float, 65> &gain, float darkGain)
{
	if (!tuning_.ltm || tuning_.ltm->neutral)
		return 0;

	std::array<float, 66> target;
	for (unsigned int i = 0; i < 65; i++) {
		if (!std::isfinite(gain[i]))
			return -EINVAL;
		target[i] = std::clamp(gain[i], 1.0f, 16.0f);
	}
	if (!std::isfinite(darkGain))
		return -EINVAL;
	target[65] = std::max(darkGain, 1.0f);

	/* ponytail: one fixed first order filter; stock filters in gATM only. */
	if (!ltmState_) {
		ltmState_ = target;
	} else {
		for (unsigned int i = 0; i < target.size(); i++)
			(*ltmState_)[i] += kLtmSpeed * (target[i] - (*ltmState_)[i]);
	}

	std::array<float, 65> smooth;
	std::copy_n(ltmState_->begin(), smooth.size(), smooth.begin());
	int ret = setLtmActive(!tuning_.inputGamma.empty() ||
			       *std::max_element(smooth.begin(), smooth.end()) > kLtmUnit);
	if (ret)
		return ret;
	if (tuning_.inputGamma.empty())
		smooth = ipeLtmLinearGain(smooth, gamma_);
	std::vector<int32_t> lut = ipeLtmLut(*tuning_.ltm, smooth, (*ltmState_)[65]);
	if (lut == ltmLut_)
		return 0;

	ret = setControl(kIpeLtmLuts, lut);
	if (ret)
		return ret;
	ltmLut_ = std::move(lut);

	return 0;
}

int Ipe::setLtmActive(bool active)
{
	if (active == ltmActive_)
		return 0;

	std::vector<int32_t> params = tuning_.ltm->params;
	params[kLtmImageProcessing] = active;
	int ret = setControl(kIpeLtmParams, params);
	if (ret)
		return ret;
	ltmActive_ = active;
	LOG(Camss, Debug) << "IPE LTM " << (active ? "on" : "off");

	return 0;
}

int32_t ipeStages(const IpeTuning &tuning, bool still, const Size &size)
{
	if (still && (size.width > 1920 || size.height > 1440))
		return tuning.stages & ~kTf;
	return tuning.stages;
}

int32_t ipeGainStages(const IpeTuning &tuning, int32_t stages, double gain)
{
	return tuning.cacMaxGain && gain >= *tuning.cacMaxGain ? stages & ~kCac : stages;
}

unsigned int ipeAnrIndex(const std::vector<IpeTuning::GainNode> &nodes, double gain)
{
	const double target = std::log2(gain);
	unsigned int best = 0;

	for (unsigned int i = 1; i < nodes.size(); i++) {
		if (std::abs(std::log2(nodes[i].gain) - target) <
		    std::abs(std::log2(nodes[best].gain) - target))
			best = i;
	}

	return best;
}

/* The filter in three sizes has its own bypass flags in each size. */
void ipeAnrRealtime(IpeTuning *tuning)
{
	if (tuning->pyramid)
		return;

	auto bypass = [](std::vector<IpeTuning::Control> &controls) {
		for (IpeTuning::Control &control : controls) {
			/* EN, RNF luma bypass, RNF chroma bypass, filter 2 bypass */
			if (control.offset == kIpeAnrParams && control.values.size() >= 4)
				std::fill_n(control.values.begin() + 1, 3, 1);
		}
	};

	bypass(tuning->controls);
	for (IpeTuning::GainNode &node : tuning->anrGains)
		bypass(node.controls);
}

bool ipeAnrUpdate(const std::vector<IpeTuning::AnrWord> &words, float gain,
		  Span<int32_t> registers)
{
	bool changed = false;
	for (const auto &word : words) {
		auto it = std::upper_bound(word.steps.begin(), word.steps.end(), gain,
					   [](float g, const auto &step) { return g < step.gain; });
		if (it != word.steps.begin())
			--it;
		if (registers[word.index] != it->value) {
			registers[word.index] = it->value;
			changed = true;
		}
	}

	return changed;
}

std::vector<int32_t> ipeTriggerValues(const IpeTuning::Trigger &trigger, double lux, double cct)
{
	auto region = [&](const IpeTuning::Trigger::Lux &node) {
		const auto &[a, b, t] = blendRegions(node.ccts, cct);
		std::vector<double> values(a.values);
		for (size_t i = 0; i < values.size(); i++)
			values[i] += t * (b.values[i] - values[i]);
		return values;
	};

	const auto &[a, b, t] = blendRegions(trigger.lux, lux);
	std::vector<double> low = region(a), high = region(b);
	std::vector<int32_t> values(low.size());
	for (size_t i = 0; i < values.size(); i++)
		values[i] = std::lround(static_cast<float>(low[i] + t * (high[i] - low[i])));
	return values;
}

std::string Ipe::findDevice(const std::string &name)
{
	DIR *dir = opendir("/sys/class/video4linux");
	if (!dir)
		return {};

	std::string node;
	while (struct dirent *entry = readdir(dir)) {
		std::string device = entry->d_name;
		if (device.rfind("video", 0))
			continue;

		std::ifstream file("/sys/class/video4linux/" + device + "/name");
		std::string line;
		if (std::getline(file, line) && line == name) {
			node = "/dev/" + device;
			break;
		}
	}
	closedir(dir);

	return node;
}

Ipe::Ipe(const std::string &deviceNode)
	: deviceNode_(deviceNode)
{
}

Ipe::~Ipe()
{
	close();
}

int Ipe::open(bool pyramid)
{
	if (m2m_ && pyramid == pyramid_)
		return 0;
	close();

	const std::string node = pyramid ? findDevice("qcom-icp-ipe-video") : deviceNode_;
	if (node.empty())
		return -ENODEV;
	auto m2m = std::make_unique<V4L2M2MDevice>(node);
	int ret = m2m->open();
	if (ret)
		return ret;

	m2m->output()->bufferReady.connect(this, [this](FrameBuffer *buffer) {
		if (buffer->metadata().status != FrameMetadata::FrameCancelled)
			frameDone();
		inputDone.emit(buffer);
	});
	m2m->capture()->bufferReady.connect(this, [this](FrameBuffer *buffer) {
		/* The driver forgets the previous frame on an error. */
		reference_ = buffer->metadata().status == FrameMetadata::FrameSuccess;
		outputDone.emit(buffer);
	});
	m2m->output()->dequeueTimeout.connect(this, [this]() {
		stalled_ = true;
		stalled.emit();
	});
	m2m_ = std::move(m2m);
	pyramid_ = pyramid;

	return 0;
}

void Ipe::close()
{
	m2m_.reset();
	ccm_.reset();
	anrNode_.reset();
}

int Ipe::setControl(unsigned int offset, Span<const int32_t> values)
{
	V4L2VideoDevice *device = m2m_->output();
	unsigned int id = kIpeCidBase + offset;
	const ControlInfoMap &info = device->controls();
	auto it = info.find(id);
	if (it == info.end())
		return -EINVAL;

	ControlList ctrls(info);
	if (values.size() == 1 && it->first->type() == ControlTypeInteger32) {
		ctrls.set(id, values[0]);
	} else if (it->first->type() == ControlTypeByte) {
		std::vector<uint8_t> data(values.begin(), values.end());
		ctrls.set(id, ControlValue(Span<const uint8_t>(data)));
	} else if (it->first->type() == ControlTypeUnsigned16) {
		std::vector<uint16_t> data(values.begin(), values.end());
		ctrls.set(id, ControlValue(Span<const uint16_t>(data)));
	} else if (it->first->type() == ControlTypeUnsigned32) {
		std::vector<uint32_t> data(values.begin(), values.end());
		ctrls.set(id, ControlValue(Span<const uint32_t>(data)));
	} else if (it->first->type() == ControlTypeInteger32) {
		ctrls.set(id, ControlValue(values));
	} else {
		return -EINVAL;
	}

	return device->setControls(&ctrls);
}

/* In three sizes the settings of the temporal filter wait for the motion. */
int Ipe::setNodeControl(const IpeTuning::Control &control)
{
	if (pyramid_ && control.offset == kIpeTfParams && control.values.size() == kTfParamWords)
		tfParams_ = control.values;
	else if (pyramid_ && control.offset == kIpeTfRegs && control.values.size() == kTfRegWords)
		tfRegs_ = control.values;
	else
		return setControl(control.offset, control.values);

	tfChanged_ = true;
	return 0;
}

/*
 * The picture of a sixteenth of the width ends the buffer that the VFE writes,
 * and starts on a page (icp_ipe_video_packed() of the kernel). Four bytes for
 * each column hold two lines (icp_ipe_video_layout()).
 */
void Ipe::startMotion()
{
	search_.reset();
	searches_ = trusted_ = moved_ = 0;
	searchTime_ = maxSearchTime_ = {};
	motion_ = Motion(size_);
	if (!pyramid_ || !(stages_ & kTf))
		return;

	const Size &small = motion_.size();
	smallBytes_ = size_t{ (small.width * 4 + 191) / 192 * 192 } * ((small.height / 2 + 3) & ~3u);
	smallOffset_ = inputSize_ - smallBytes_;
	int ret = -EINVAL;
	const std::string node = findDevice("qcom-lrme");
	if (node.empty()) {
		ret = -ENODEV;
	} else if (smallBytes_ < inputSize_ && smallOffset_ % 4096 == 0) {
		search_.emplace();
		ret = search_->start(node.c_str(), motion_.size(), smallBytes_, motion_.vectorSize());
	}
	if (ret) {
		search_.reset();
		LOG(Camss, Info) << "Temporal filter without motion: " << strerror(-ret);
	}
}

Span<const uint8_t> Ipe::smallPicture(const FrameBuffer *input)
{
	auto [it, added] = maps_.try_emplace(input, MAP_FAILED);
	if (added)
		it->second = mmap(nullptr, inputSize_, PROT_READ, MAP_SHARED,
				  input->planes()[0].fd.get(), 0);
	if (it->second == MAP_FAILED)
		return {};
	return { static_cast<const uint8_t *>(it->second) + smallOffset_, smallBytes_ };
}

void Ipe::prepare(const FrameBuffer *input)
{
	if (search_)
		search_->submit(smallPicture(input));
}

/*
 * Let the temporal filter follow the motion of the picture, as stock in its
 * videos: it fetches the previous frame from where the picture was, and blends
 * less of it the less the motion can be trusted. Without the motion estimation
 * the previous frame is taken as it lies, with full trust, as stock then does.
 */
int Ipe::followMotion()
{
	Motion::Result motion{ 256, { 1, 0, 0, 0, 1, 0, 0, 0, 1 } };

	if (search_) {
		const utils::time_point begin = utils::clock::now();
		auto vectors = search_->take();
		if (vectors) {
			/* After a failed frame the driver has no previous one. */
			if (!reference_)
				vectors->clear();
			motion = motion_.step(*vectors);
			const utils::Duration time = utils::clock::now() - begin;
			searches_ += !vectors->empty();
			trusted_ += motion.confidence == 256;
			searchTime_ += time;
			maxSearchTime_ = std::max(maxSearchTime_, time);
			LOG(Camss, Debug) << "Motion trusted " << motion.confidence << " shift "
					  << motion.transform[2] << "," << motion.transform[5];
		} else {
			LOG(Camss, Warning) << "Motion estimation failed, temporal filter without it";
			search_.reset();
		}
	}

	if (tfParams_.empty() || tfRegs_.empty())
		return 0;

	if (tfChanged_ || motion.confidence != confidence_) {
		std::vector<int32_t> params = tfParams_, regs = tfRegs_;
		if (motion.confidence != 256)
			ipeTfConfidence(params, regs, motion.confidence);
		int ret = setControl(kIpeTfParams, params);
		if (!ret)
			ret = setControl(kIpeTfRegs, regs);
		if (ret)
			return ret;
		tfChanged_ = false;
		confidence_ = motion.confidence;
	}

	const auto lut = ipeReferenceLut(motion.transform, size_);
	moved_ += search_ && lut != ipeReferenceLut({ 1, 0, 0, 0, 1, 0, 0, 0, 1 }, size_);
	if (lut != referenceLut_) {
		int ret = setControl(kIpeReferenceLut, lut);
		if (ret)
			return ret;
		referenceLut_ = lut;
	}

	return 0;
}

/*
 * Input and output are NV12 at the PIX stride, the size and stride the IPE
 * accepts or an error. The static stages are set once per open handle.
 */
int Ipe::configure(const Size &size, unsigned int stride, const IpeTuning &tuning,
		   bool still)
{
	for (V4L2VideoDevice *device : { m2m_->output(), m2m_->capture() }) {
		V4L2DeviceFormat format;
		format.fourcc = device->toV4L2PixelFormat(formats::NV12);
		format.size = size;
		format.planesCount = 1;
		format.planes[0].bpl = stride;
		int ret = device->setFormat(&format);
		if (ret)
			return ret;
		if (format.size != size || format.planes[0].bpl != stride ||
		    format.fourcc != device->toV4L2PixelFormat(formats::NV12)) {
			LOG(Camss, Debug) << "IPE does not take " << size << " at stride " << stride;
			return -EINVAL;
		}
		if (device == m2m_->output())
			inputSize_ = format.planes[0].size;
	}

	size_ = size;
	tfParams_.clear();
	tfRegs_.clear();
	referenceLut_.reset();
	tuning_ = tuning;
	if (!still)
		ipeAnrRealtime(&tuning_);

	if (tuning_.asfRadialAnchor) {
		const auto words = ipeAsfRadial(size, *tuning_.asfRadialAnchor);
		auto patch = [&](std::vector<IpeTuning::Control> &controls) {
			for (IpeTuning::Control &control : controls) {
				if (control.offset == kIpeAsfRegs && control.values.size() > 30)
					std::copy(words.begin(), words.end(),
						  control.values.begin() + 27);
			}
		};
		patch(tuning_.controls);
		for (IpeTuning::GainNode &node : tuning_.anrGains)
			patch(node.controls);
	}

	anrRegs_.clear();
	for (const IpeTuning::Control &control : tuning_.controls) {
		if (!tuning.anrSteps.empty() && control.offset == kIpeAnrRegs)
			anrRegs_ = control.values;
		int ret = setNodeControl(control);
		if (ret) {
			LOG(Camss, Error) << "IPE control " << control.offset
					  << " rejected: " << strerror(-ret);
			return ret;
		}
	}

	ltmState_.reset();
	ltmLut_.clear();
	gamma_.clear();
	for (const IpeTuning::Control &control : tuning_.controls) {
		if (control.offset == kIpeGamma && (tuning_.stages & kGamma))
			gamma_ = control.values;
	}
	if (tuning_.ltm) {
		ltmActive_ = tuning_.inputGamma.empty();
		int ret = setLtmActive(!ltmActive_);
		if (!ret)
			ret = setControl(kIpeLtmLuts, tuning_.ltm->lut);
		if (ret) {
			LOG(Camss, Error) << "IPE LTM rejected: " << strerror(-ret);
			return ret;
		}
		ltmLut_ = tuning_.ltm->lut;
	}

	triggerValues_.assign(tuning_.triggers.size(), {});

	int32_t stages = ipeStages(tuning, still, size);
	if (stages != tuning.stages)
		LOG(Camss, Info) << "IPE stages " << utils::hex(stages) << " for a still of " << size;
	int ret = setControl(kIpeStages, Span<const int32_t>(&stages, 1));
	if (ret)
		return ret;
	stages_ = gainStages_ = stages;

	/* Experimental: discard a reference taken at least one stop away. */
	const char *reset = utils::secure_getenv("LIBCAMERA_CAMSS_TF_RESET_ON_JUMP");
	resetTfOnJump_ = (stages & kTf) && !tuning.pyramid && reset && !strcmp(reset, "1");
	ccm_.reset();
	anrNode_.reset();

	return 0;
}

/*
 * After a stall, run one frame of the driver's default size on a separate
 * handle with the driver's own buffers before the IPE runs again: the driver
 * opens a fresh session for it. A stall that only ran long, or that left the
 * DMA state uncertain without a firmware failure, passes. After a firmware
 * failure the driver halts the ICP and refuses every new session until
 * reboot: it does not reset the IPE's bus master and keeps its clocks, so
 * the module cannot be reloaded either (icp-a5.c, "IPE frame %u failed;
 * retaining DMA").
 *
 * The stalled frame's output buffer went back to the application when the
 * stream stopped; whether the IPE still writes it is not known here.
 */
int Ipe::recover()
{
	if (!stalled_)
		return 0;

	int ret = probe();
	if (ret) {
		LOG(Camss, Error)
			<< "IPE unusable since a frame stalled (" << strerror(-ret)
			<< "): the ICP is halted, reboot to recover";
		return -EIO;
	}

	LOG(Camss, Info) << "IPE runs again after a stall";
	stalled_ = false;
	return 0;
}

/* One frame in a fresh session: 0 if it completed, a negative error if not. */
int Ipe::probe()
{
	UniqueFD fd(::open(deviceNode_.c_str(), O_RDWR | O_CLOEXEC));
	if (!fd.isValid())
		return -errno;

	for (uint32_t type : { V4L2_BUF_TYPE_VIDEO_OUTPUT, V4L2_BUF_TYPE_VIDEO_CAPTURE }) {
		struct v4l2_format format = {};
		format.type = type;
		struct v4l2_requestbuffers request = {};
		request.count = 1;
		request.type = type;
		request.memory = V4L2_MEMORY_MMAP;
		if (ioctl(fd.get(), VIDIOC_G_FMT, &format) < 0 ||
		    ioctl(fd.get(), VIDIOC_REQBUFS, &request) < 0)
			return -errno;
		if (request.count < 1)
			return -ENOMEM;

		struct v4l2_buffer buffer = {};
		buffer.type = type;
		buffer.memory = V4L2_MEMORY_MMAP;
		buffer.bytesused = format.fmt.pix.sizeimage;
		if (ioctl(fd.get(), VIDIOC_QBUF, &buffer) < 0 ||
		    ioctl(fd.get(), VIDIOC_STREAMON, &type) < 0)
			return -errno;
	}

	/* Closing the handle stops the queues and ends the session. */
	struct pollfd pfd = { fd.get(), POLLIN, 0 };
	int ret = poll(&pfd, 1, kFirstFrameTimeout.count());
	if (ret < 0)
		return -errno;
	if (ret == 0)
		return -ETIMEDOUT;

	struct v4l2_buffer buffer = {};
	buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	buffer.memory = V4L2_MEMORY_MMAP;
	if (ioctl(fd.get(), VIDIOC_DQBUF, &buffer) < 0)
		return -errno;

	return buffer.flags & V4L2_BUF_FLAG_ERROR ? -EIO : 0;
}

int Ipe::start(unsigned int inputCount, unsigned int outputCount)
{
	frames_ = 0;
	firstLatency_ = {};
	maxLatency_ = {};
	totalLatency_ = {};
	m2m_->output()->setDequeueTimeout(kFirstFrameTimeout);

	previousExposure_ = 0;
	reference_ = false;
	int ret = m2m_->output()->importBuffers(inputCount);
	if (ret)
		return ret;
	ret = m2m_->capture()->importBuffers(outputCount);
	if (ret)
		return ret;
	startMotion();
	ret = m2m_->output()->streamOn();
	if (ret)
		return ret;

	return m2m_->capture()->streamOn();
}

/* Cancels the queued buffers through inputDone and outputDone. */
void Ipe::stop()
{
	if (!m2m_)
		return;

	m2m_->capture()->streamOff();
	m2m_->output()->streamOff();
	m2m_->capture()->releaseBuffers();
	m2m_->output()->releaseBuffers();

	if (frames_)
		LOG(Camss, Info) << "IPE frames " << frames_ << ": first "
				 << firstLatency_.get<std::milli>() << " ms, later mean "
				 << (frames_ > 1 ? totalLatency_.get<std::milli>() / (frames_ - 1) : 0)
				 << " ms, max "
				 << maxLatency_.get<std::milli>() << " ms";
	if (searches_)
		LOG(Camss, Info) << "Motion in " << searches_ << " frames: trusted " << trusted_
				 << ", moved " << moved_ << ", wait mean "
				 << searchTime_.get<std::milli>() / searches_ << " ms, max "
				 << maxSearchTime_.get<std::milli>() << " ms";
	frames_ = searches_ = 0;
	search_.reset();
	for (const auto &[buffer, map] : maps_) {
		if (map != MAP_FAILED)
			munmap(map, inputSize_);
	}
	maps_.clear();
}

/*
 * A frame completed (or failed in the driver): from now on the stream runs
 * with the steady-state limit.
 */
void Ipe::frameDone()
{
	utils::Duration latency = utils::clock::now() - queued_;

	if (frames_++) {
		maxLatency_ = std::max(maxLatency_, latency);
		totalLatency_ += latency;
		return;
	}

	firstLatency_ = latency;
	m2m_->output()->setDequeueTimeout(kFrameTimeout);
	LOG(Camss, Info) << "IPE first frame in " << latency.get<std::milli>() << " ms";
}

bool ipeExposureJump(double previous, double current)
{
	return previous > 0 && current > 0 && std::isfinite(previous) && std::isfinite(current) &&
	       (current >= 2 * previous || previous >= 2 * current);
}

/*
 * Run one frame with \a ccm and the gain node nearest to the frame's total
 * \a gain, if the tuning has gain nodes. The driver copies its controls when
 * the job starts, so the caller queues the next frame after this one
 * completes.
 */
int Ipe::queue(FrameBuffer *input, FrameBuffer *output, Span<const float, 9> ccm,
	       double gain, int32_t exposureLines)
{
	std::array<int32_t, 12> values = ipeCcm(ccm, tuning_.ccmOffset, tuning_.ccmScale);
	if (values != ccm_) {
		int ret = setControl(kIpeCcm, values);
		if (ret)
			return ret;
		ccm_ = values;
	}

	const int32_t stages = ipeGainStages(tuning_, stages_, gain);
	if (stages != gainStages_) {
		int ret = setControl(kIpeStages, Span<const int32_t>(&stages, 1));
		if (ret)
			return ret;
		gainStages_ = stages;
		LOG(Camss, Debug) << "IPE stages " << utils::hex(stages) << " at gain " << gain;
	}

	if (!tuning_.anrSteps.empty()) {
		if (!std::isfinite(gain) || gain <= 0)
			return -EINVAL;
		if (ipeAnrUpdate(tuning_.anrSteps, gain, anrRegs_)) {
			int ret = setControl(kIpeAnrRegs, anrRegs_);
			if (ret)
				return ret;
			LOG(Camss, Debug) << "IPE ANR step at gain " << gain;
		}
	}

	/* The nodes also carry the other gain dependent stages, e.g. ASF. */
	if (!tuning_.anrGains.empty()) {
		unsigned int node = ipeAnrIndex(tuning_.anrGains, gain);
		if (node != anrNode_) {
			for (const IpeTuning::Control &control : tuning_.anrGains[node].controls) {
				/* anrSteps already follow the gain exactly. */
				if (!tuning_.anrSteps.empty() && control.offset == kIpeAnrRegs)
					continue;
				int ret = setNodeControl(control);
				if (ret)
					return ret;
			}
			anrNode_ = node;
			LOG(Camss, Debug) << "IPE gain " << gain << " node "
					  << tuning_.anrGains[node].gain;
		}

		const std::vector<IpeTuning::Control> &first = tuning_.anrGains[node].first;
		if (!reference_ && !first.empty()) {
			for (const IpeTuning::Control &control : first) {
				int ret = setNodeControl(control);
				if (ret)
					return ret;
			}
			/* The next frame takes them back. */
			anrNode_.reset();
		}
	}

	if (pyramid_) {
		int ret = followMotion();
		if (ret)
			return ret;
	}

	if (resetTfOnJump_) {
		/* Line duration is constant within one stream. Use applied controls. */
		double exposure = exposureLines * gain;
		if (ipeExposureJump(previousExposure_, exposure)) {
			const int32_t button = 0;
			int status = setControl(kIpeTfReset, Span<const int32_t>(&button, 1));
			if (status) {
				LOG(Camss, Warning) << "TF history reset failed: " << status;
				resetTfOnJump_ = false;
			} else {
				LOG(Camss, Debug) << "TF history reset on exposure jump";
			}
		}
		previousExposure_ = exposure;
	}

	queued_ = utils::clock::now();
	int ret = m2m_->output()->queueBuffer(input);
	if (ret)
		return ret;

	return m2m_->capture()->queueBuffer(output);
}

} /* namespace camss */

} /* namespace libcamera */
