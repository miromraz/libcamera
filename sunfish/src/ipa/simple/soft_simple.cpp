/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2023, Linaro Ltd
 *
 * Simple Software Image Processing Algorithm module
 */

#include <chrono>
#include <cmath>
#include <stdint.h>

#include <linux/v4l2-controls.h>

#include <libcamera/base/file.h>
#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>
#include <libcamera/controls.h>

#include <libcamera/ipa/ipa_interface.h>
#include <libcamera/ipa/ipa_module_info.h>
#include <libcamera/ipa/soft_ipa_interface.h>

#include "libcamera/internal/software_isp/debayer_params.h"
#include "libcamera/internal/software_isp/swisp_stats.h"
#include "libcamera/internal/software_isp/ipa_snapshot.h"
#include "libcamera/internal/yaml_parser.h"

#include "algorithms/adjust.h"
#include "libipa/camera_sensor_helper.h"

#include "module.h"

namespace libcamera {
LOG_DEFINE_CATEGORY(IPASoft)

using namespace std::literals::chrono_literals;

namespace ipa::soft {

/* Maximum number of frame contexts to be held */
static constexpr uint32_t kMaxFrameContexts = 16;

class IPASoftSimple : public ipa::soft::IPASoftInterface, public Module
{
public:
	IPASoftSimple()
		: context_(kMaxFrameContexts)
	{
	}

	int init(const IPASettings &settings,
		 const IPACameraSensorInfo &sensorInfo,
		 const ControlInfoMap &sensorControls,
		 const ControlInfoMap &lensControls,
		 ControlInfoMap *ipaControls,
		 bool *ccmEnabled) override;
	int configure(const IPAConfigInfo &configInfo) override;

	int start(uint64_t session) override;
	void stop() override;

	void queueRequest(uint64_t session, const uint32_t frame, const ControlList &controls) override;
	void computeParams(uint64_t session, const uint32_t frame) override;
	void processStats(uint64_t session, const uint32_t frame, const uint32_t bufferId,
			  const SwStats &stats, const ControlList &sensorControls) override;

protected:
	std::string logPrefix() const override;

private:
	void updateExposure(double exposureMSV);

	uint64_t session_ = 0;
	bool running_ = false;
	DebayerParams params_{};
	std::unique_ptr<CameraSensorHelper> camHelper_;
	ControlInfoMap sensorInfoMap_;
	ControlInfoMap lensInfoMap_;

	/* Local parameter storage */
	struct IPAContext context_;
};

int IPASoftSimple::init(const IPASettings &settings,
			const IPACameraSensorInfo &sensorInfo,
			const ControlInfoMap &sensorControls,
			const ControlInfoMap &lensControls,
			ControlInfoMap *ipaControls,
			bool *ccmEnabled)
{
	camHelper_ = CameraSensorHelperFactoryBase::create(settings.sensorModel);
	if (!camHelper_) {
		LOG(IPASoft, Warning)
			<< "Failed to create camera sensor helper for "
			<< settings.sensorModel;
	}

	context_.sensorInfo = sensorInfo;
	context_.lensControls = lensControls;

	/* Load the tuning data file */
	File file(settings.configurationFile);
	if (!file.open(File::OpenModeFlag::ReadOnly)) {
		int ret = file.error();
		LOG(IPASoft, Error)
			<< "Failed to open configuration file "
			<< settings.configurationFile << ": " << strerror(-ret);
		return ret;
	}

	std::unique_ptr<ValueNode> data = YamlParser::parse(file);
	if (!data)
		return -EINVAL;

	/* \todo Use the IPA configuration file for real. */
	unsigned int version = (*data)["version"].get<uint32_t>(0);
	LOG(IPASoft, Debug) << "Tuning file version " << version;

	if (!data->contains("algorithms")) {
		LOG(IPASoft, Error) << "Tuning file doesn't contain algorithms";
		return -EINVAL;
	}

	int ret = createAlgorithms(context_, (*data)["algorithms"]);
	if (ret)
		return ret;

	*ccmEnabled = context_.ccmEnabled;

	params_ = {};
	params_.gamma = 1.0 / algorithms::kDefaultGamma;

	ControlInfoMap::Map ctrlMap = context_.ctrlMap;
	*ipaControls = ControlInfoMap(std::move(ctrlMap), controls::controls);

	/*
	 * Check if the sensor driver supports the controls required by the
	 * Soft IPA.
	 * Don't save the min and max control values yet, as e.g. the limits
	 * for V4L2_CID_EXPOSURE depend on the configured sensor resolution.
	 */
	if (sensorControls.find(V4L2_CID_EXPOSURE) == sensorControls.end()) {
		LOG(IPASoft, Error) << "Don't have exposure control";
		return -EINVAL;
	}

	if (sensorControls.find(V4L2_CID_ANALOGUE_GAIN) == sensorControls.end()) {
		LOG(IPASoft, Error) << "Don't have gain control";
		return -EINVAL;
	}

	return 0;
}

int IPASoftSimple::configure(const IPAConfigInfo &configInfo)
{
	sensorInfoMap_ = configInfo.sensorControls;
	lensInfoMap_ = configInfo.lensControls;
	/*
	 * The sensor information passed to init() describes the sensor mode
	 * at pipeline creation time; line length, frame length and crop
	 * depend on the mode selected by this configuration.
	 */
	context_.sensorInfo = configInfo.sensorInfo;

	const ControlInfo &exposureInfo = sensorInfoMap_.find(V4L2_CID_EXPOSURE)->second;
	const ControlInfo &gainInfo = sensorInfoMap_.find(V4L2_CID_ANALOGUE_GAIN)->second;

	/* Clear the IPA context before the streaming session. */
	context_.configuration = {};
	context_.activeState = {};
	context_.frameContexts.clear();

	auto lens = lensInfoMap_.find(V4L2_CID_FOCUS_ABSOLUTE);
	if (lens == lensInfoMap_.end()) {
		LOG(IPASoft, Debug) << "No camera lens, focus control disabled";
		context_.configuration.focus.focus_min = 0;
		context_.configuration.focus.focus_max = 0;
	} else {
		const ControlInfo &lensInfo = lens->second;
		context_.configuration.focus.focus_min = lensInfo.min().get<int32_t>();
		context_.configuration.focus.focus_max = lensInfo.max().get<int32_t>();
		LOG(IPASoft, Info) << "Camera lens found, focus range "
				   << context_.configuration.focus.focus_min << "-"
				   << context_.configuration.focus.focus_max;
	}

	context_.configuration.agc.lineDuration =
		context_.sensorInfo.minLineLength * 1.0s / context_.sensorInfo.pixelRate;
	context_.configuration.agc.exposureMin = exposureInfo.min().get<int32_t>();
	context_.configuration.agc.exposureMax = exposureInfo.max().get<int32_t>();
	if (!context_.configuration.agc.exposureMin) {
		LOG(IPASoft, Warning) << "Minimum exposure is zero, that can't be linear";
		context_.configuration.agc.exposureMin = 1;
	}

	/*
	 * If the sensor exposes VBLANK, the AGC can extend the frame duration to
	 * raise the exposure ceiling once exposure is maxed. Cap VBLANK so the
	 * frame rate never drops below kMinFrameRate, keeping the preview live.
	 *
	 * The floor is the mode's default VBLANK, not the control minimum:
	 * many modes run at a nominal frame rate well below what the sensor
	 * could do, and a bright scene must not push them to 60 or 120 fps.
	 * The sensor driver resets VBLANK to its default on a mode change, so
	 * exposureMax above is the ceiling at that floor.
	 */
	static constexpr double kMinFrameRate = 15.0;
	context_.configuration.agc.vblankAvailable = false;
	auto vblankIt = sensorInfoMap_.find(V4L2_CID_VBLANK);
	double lineDurationUs =
		context_.configuration.agc.lineDuration.get<std::micro>();
	if (vblankIt != sensorInfoMap_.end() && lineDurationUs > 0) {
		const ControlInfo &vblankInfo = vblankIt->second;
		int32_t vblankHwMax = vblankInfo.max().get<int32_t>();
		int32_t vblankMin = std::clamp(vblankInfo.def().get<int32_t>(),
					       vblankInfo.min().get<int32_t>(),
					       vblankHwMax);
		int32_t frameHeight = context_.sensorInfo.outputSize.height;
		/* Largest frame length (lines) that still meets kMinFrameRate. */
		double maxFrameLines = (1.0e6 / kMinFrameRate) / lineDurationUs;
		int32_t vblankFpsMax =
			static_cast<int32_t>(maxFrameLines) - frameHeight;
		int32_t vblankMax = std::clamp(vblankFpsMax, vblankMin, vblankHwMax);
		if (vblankMax > vblankMin) {
			context_.configuration.agc.vblankAvailable = true;
			context_.configuration.agc.vblankMin = vblankMin;
			context_.configuration.agc.vblankMax = vblankMax;
		}
	}

	int32_t againMin = gainInfo.min().get<int32_t>();
	int32_t againMax = gainInfo.max().get<int32_t>();
	int32_t againDef = gainInfo.def().get<int32_t>();

	if (camHelper_) {
		context_.configuration.agc.againMin = camHelper_->gain(againMin);
		context_.configuration.agc.againMax = camHelper_->gain(againMax);
		if (!std::isfinite(context_.configuration.agc.againMin) ||
		    !std::isfinite(context_.configuration.agc.againMax) ||
		    context_.configuration.agc.againMin <= 0 ||
		    context_.configuration.agc.againMax < context_.configuration.agc.againMin) {
			LOG(IPASoft, Error) << "Invalid sensor analogue-gain bounds from the helper";
			return -EINVAL;
		}
		context_.configuration.agc.again10 = std::max(context_.configuration.agc.againMin, 1.0);
		context_.configuration.agc.againMinStep =
			(context_.configuration.agc.againMax -
			 context_.configuration.agc.againMin) /
			100.0;
		if (camHelper_->blackLevel().has_value()) {
			/*
			 * The black level from camHelper_ is a 16 bit value, software ISP
			 * works with 8 bit pixel values, both regardless of the actual
			 * sensor pixel width. Hence we obtain the pixel-based black value
			 * by dividing the value from the helper by 256.
			 */
			context_.configuration.black.level =
				camHelper_->blackLevel().value() / 256;
		}
	} else {
		context_.configuration.agc.againMax = againMax;
		context_.configuration.agc.again10 = againDef;
		context_.configuration.agc.againMin = againMin;
		context_.configuration.agc.againMinStep = 1.0;
	}

	for (const auto &algo : algorithms()) {
		int ret = algo->configure(context_, configInfo);
		if (ret)
			return ret;
	}

	LOG(IPASoft, Info)
		<< "Exposure " << context_.configuration.agc.exposureMin << "-"
		<< context_.configuration.agc.exposureMax
		<< ", gain " << context_.configuration.agc.againMin << "-"
		<< context_.configuration.agc.againMax
		<< " (" << context_.configuration.agc.againMinStep << ")";

	return 0;
}

int IPASoftSimple::start(uint64_t session)
{
	session_ = session;
	running_ = true;
	context_.frameContexts.clear();
	return 0;
}

void IPASoftSimple::stop()
{
	running_ = false;
	context_.frameContexts.clear();
}

void IPASoftSimple::queueRequest(uint64_t session, const uint32_t frame, const ControlList &controls)
{
	if (!running_ || session != session_)
		return;

	IPAFrameContext &frameContext = context_.frameContexts.alloc(frame);

	for (const auto &algo : algorithms())
		algo->queueRequest(context_, frame, frameContext, controls);
}

void IPASoftSimple::computeParams(uint64_t session, const uint32_t frame)
{
	if (!running_ || session != session_)
		return;

	context_.activeState.combinedMatrix = Matrix<float, 3, 3>::identity();

	IPAFrameContext &frameContext = context_.frameContexts.get(frame);
	for (const auto &algo : algorithms())
		algo->prepare(context_, frame, frameContext, &params_);
	params_.combinedMatrix = context_.activeState.combinedMatrix;

	setIspParams.emit(session, frame, paramsToIPA(params_));
}

void IPASoftSimple::processStats(uint64_t session, const uint32_t frame,
				 [[maybe_unused]] const uint32_t bufferId,
				 const SwStats &stats, const ControlList &sensorControls)
{
	if (!running_ || session != session_)
		return;

	/*
	 * Invalid sensor controls must not reach algorithms or ControlValue::get().
	 * Still return metadata so the pipeline can complete this request.
	 */
	auto validControl = [&sensorControls](uint32_t id) {
		if (!sensorControls.contains(id))
			return false;
		const ControlValue &value = sensorControls.get(id);
		return value.type() == ControlTypeInteger32 && !value.isArray();
	};
	SwIspStats snapshot{};
	if (!statsFromIPA(stats, snapshot) ||
	    !validControl(V4L2_CID_EXPOSURE) ||
	    !validControl(V4L2_CID_ANALOGUE_GAIN) ||
	    (context_.configuration.agc.vblankAvailable &&
	     !validControl(V4L2_CID_VBLANK))) {
		LOG(IPASoft, Error) << "Statistics or sensor control(s) missing or invalid";
		ControlList metadata(controls::controls);
		metadataReady.emit(session, frame, metadata);
		return;
	}

	IPAFrameContext &frameContext = context_.frameContexts.get(frame);

	frameContext.sensor.exposure =
		sensorControls.get(V4L2_CID_EXPOSURE).get<int32_t>();
	int32_t again = sensorControls.get(V4L2_CID_ANALOGUE_GAIN).get<int32_t>();
	frameContext.sensor.gain = camHelper_ ? camHelper_->gain(again) : again;

	if (context_.configuration.agc.vblankAvailable &&
	    sensorControls.contains(V4L2_CID_VBLANK))
		frameContext.sensor.vblank =
			sensorControls.get(V4L2_CID_VBLANK).get<int32_t>();
	else
		frameContext.sensor.vblank = context_.configuration.agc.vblankMin;

	ControlList metadata(controls::controls);
	for (const auto &algo : algorithms())
		algo->process(context_, frame, frameContext, &snapshot, metadata);
	metadataReady.emit(session, frame, metadata);

	ControlList ctrls(sensorInfoMap_);

	auto &againNew = frameContext.sensor.gain;
	ctrls.set(V4L2_CID_EXPOSURE, frameContext.sensor.exposure);
	ctrls.set(V4L2_CID_ANALOGUE_GAIN,
		  static_cast<int32_t>(camHelper_ ? camHelper_->gainCode(againNew) : againNew));

	/* Emit VBLANK so the frame duration follows the AGC. */
	if (context_.configuration.agc.vblankAvailable)
		ctrls.set(V4L2_CID_VBLANK, frameContext.sensor.vblank);

	ControlList lens_ctrls(lensInfoMap_);
	if (!lensInfoMap_.empty() && frameContext.lens.focus_pos)
		lens_ctrls.set(V4L2_CID_FOCUS_ABSOLUTE, *frameContext.lens.focus_pos);

	setSensorControls.emit(session, frame, ctrls, lens_ctrls);
}

std::string IPASoftSimple::logPrefix() const
{
	return "IPASoft";
}

} /* namespace ipa::soft */

/*
 * External IPA module interface
 */
extern "C" {
const struct IPAModuleInfo ipaModuleInfo = {
	IPA_MODULE_API_VERSION,
	0,
	"simple",
	"simple",
};

IPAInterface *ipaCreate()
{
	return new ipa::soft::IPASoftSimple();
}

} /* extern "C" */

} /* namespace libcamera */
