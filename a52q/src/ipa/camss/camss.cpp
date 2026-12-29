/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Titan 170 inline ISP image processing algorithms
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <stdlib.h>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string.h>
#include <tuple>
#include <utility>
#include <vector>

#include <linux/v4l2-controls.h>

#include <libcamera/base/event_notifier.h>
#include <libcamera/base/file.h>
#include <libcamera/base/log.h>
#include <libcamera/base/span.h>
#include <libcamera/base/utils.h>

#include <libcamera/control_ids.h>
#include <libcamera/framebuffer.h>
#include <libcamera/geometry.h>
#include <libcamera/ipa/camss_ipa_interface.h>
#include <libcamera/ipa/ipa_interface.h>
#include <libcamera/ipa/ipa_module_info.h>

#include "libcamera/internal/mapped_framebuffer.h"
#include "libcamera/internal/matrix.h"
#include "libcamera/internal/yaml_parser.h"

#include "libipa/awb_grey.h"
#include "libipa/camera_sensor_helper.h"
#include "libipa/colours.h"
#include "libipa/interpolator.h"

#include "camss_3a.h"
#include "camss_isp.h"
#include "ife_stock.h"
#include "stock3a_client.h"
#include "tintless_client.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(IPACamss)

using namespace std::literals::chrono_literals;

namespace ipa::camss {

namespace {

/*
 * White balance gain limits and smoothing. The grey-world estimate is filtered
 * and only replaces the applied gains after a 1% change, as each live update
 * costs a parameter transaction of about two frames.
 */
constexpr double kMinColourGain = 0.25;
constexpr double kMaxColourGain = 8.0;
constexpr double kAwbSpeed = 0.25;
constexpr double kAwbDeadband = 0.01;

/* Change the colour correction on bigger temperature changes, as the soft IPA */
constexpr unsigned int kCcmTemperatureStep = 100;

/* Lens shading before the first white balance estimate */
constexpr unsigned int kLscDefaultTemperature = 5000;

/*
 * Frames in a row the exposure in effect must match the one asked for before
 * AE counts as converged, within this many EV.
 */
constexpr unsigned int kConvergedFrames = 3;
constexpr double kConvergedEv = 0.1;
/* A still takes about a second: the library's start and one call are part of it. */
constexpr int kTintlessStillMs = 1000;

const char *tintlessPath()
{
	const char *path = utils::secure_getenv("LIBCAMERA_CAMSS_TINTLESS_SOCKET");
	return path ? path : "/run/a52q-3a/tintless.sock";
}

/* Stock decisions kept: they come 4 frames before the one they are for. */
constexpr unsigned int kDecisions = 8;
/* Exposure compensation of stock's app, in EV */
constexpr float kMaxExposureValue = 2;
/* Statistics frames a stock decision may take before the daemon is given up. */
constexpr unsigned int kStockStuckFrames = 30;
/* The first AF request starts the harnesses, give it longer. */
constexpr unsigned int kStockAfStuckFrames = 150;
/* The stock AF starts at this logical position (0 macro, 399 infinity). */
constexpr unsigned int kAfStartPosition = 365;
/* QCIS blocks of the tintless and BF statistics */
constexpr uint16_t kStatsBlockTintless = 0x8005;
constexpr uint16_t kStatsBlockBf = 0x8006;
/* Focus statistics missing or unusable for this long are not coming. */
constexpr unsigned int kAfBlindFrames = 30;
/* From writing a zoom window to the last frame without it */
constexpr unsigned int kZoomFrames = 4;
/* From a lens move to an image all of which shows it */
constexpr unsigned int kAfSettleFrames = 3;
/* Synthetic codes for the offline profile. No lens writes are enabled. */
constexpr float kInfinityCode = 300;
constexpr float kMacroCode = 700;
constexpr float kMacroDioptres = 10;
constexpr float kMaxDioptres = kMacroDioptres;
constexpr float kFirstCode = 200;
constexpr float kLastCode = 860;

float dioptres(int32_t code)
{
	return std::clamp((code - kInfinityCode) / (kMacroCode - kInfinityCode) *
			  kMacroDioptres, 0.0f, kMaxDioptres);
}

int32_t lensCodeFor(float dpt)
{
	return std::lround(kInfinityCode + std::clamp(dpt, 0.0f, kMaxDioptres) /
			   kMacroDioptres * (kMacroCode - kInfinityCode));
}

uint32_t logicalPosition(int32_t code)
{
	const float step = (kLastCode - kFirstCode) / 400;
	return std::clamp<long>(std::lround(399 - (code - kFirstCode) / step), 0, 399);
}

using LscGains = std::array<std::array<uint16_t, libcamera::camss::kLscNodes>, 4>;

/* The QCIS block of \a type, empty without one */
Span<const uint8_t> statsBlock(Span<const uint8_t> data, uint16_t type)
{
	for (size_t at = 8; data.size() >= 8 && at <= data.size() - 8;) {
		uint16_t found;
		uint32_t length;
		memcpy(&found, data.data() + at, sizeof(found));
		memcpy(&length, data.data() + at + 4, sizeof(length));
		if (length < 8 || length > data.size() - at)
			break;
		if (found == type)
			return data.subspan(at, length);
		at += length;
	}
	return {};
}

/* What stock decided for a frame, and the lens shading made from it */
struct StockFrame {
	Stock3aDecision decision;
	std::optional<LscGains> shading;
};

LscGains lscGains(const TintlessClient::Mesh &mesh)
{
	LscGains gains;
	for (unsigned int c = 0; c < gains.size(); c++) {
		for (unsigned int i = 0; i < gains[c].size(); i++)
			gains[c][i] = std::clamp<int>(std::floor(static_cast<double>(mesh[c][i] * 1024) + 0.5),
						      1024, 8191);
	}
	return gains;
}

/* The sensor controls of one exposure */
struct SensorCodes {
	int32_t exposure;
	int32_t gain;
	int32_t digitalGain;
	int32_t vblank;

	bool operator==(const SensorCodes &o) const
	{
		return exposure == o.exposure && gain == o.gain &&
		       digitalGain == o.digitalGain && vblank == o.vblank;
	}
};

/*
 * Stock's lux index of an exposure, for when stock AEC does not give it. The
 * same fit as camssstill::luxIndex() (full mode).
 */
double luxIndex(utils::Duration exposureTime, double gain)
{
	return std::clamp(std::log(exposureTime.get<std::nano>() * gain) / std::log(1.03) - 285.0,
			  1.0, 999.0);
}

uint32_t ratioQ12(double numerator, double denominator)
{
	return std::clamp<long>(std::lround(numerator / denominator * 4096), 128, 131071);
}

} /* namespace */

class IPACamss : public IPACamssInterface
{
public:
	int init(const IPASettings &settings, const IPAConfigInfo &configInfo,
		 ControlInfoMap *ipaControls) override;
	int configure(const IPAConfigInfo &configInfo,
		      ControlInfoMap *ipaControls) override;
	void start(const ControlList &controls, const uint32_t paramsBufferId,
		   const Rectangle &window, ControlList *sensorControls, uint32_t *paramsBytesused,
		   ControlList *paramsMetadata) override;
	void stop() override;

	void mapBuffers(const std::vector<IPABuffer> &buffers, bool readOnly) override;
	void unmapBuffers(const std::vector<uint32_t> &ids) override;

	void queueRequest(const ControlList &controls) override;
	void queueWhiteBalance(const ControlList &controls) override;
	void fillParams(const uint32_t bufferId, const uint32_t frame,
			const Rectangle &window) override;
	void processStats(const uint32_t frame, const uint32_t bufferId,
			  const uint32_t bytesused,
			  const ControlList &sensorControls,
			  const uint32_t pdBufferId) override;
	void processFocus(const uint32_t frame, const double measure,
			  const int32_t lensCode, const uint32_t lensAge) override;
	void setFaces(const std::vector<uint8_t> &result) override;
	void stillShading(const double lux, std::vector<uint16_t> *gains) override;
	void stillExposures(const std::vector<int32_t> &evs, std::vector<uint8_t> *photos) override;

private:
	void handleControls(const ControlList &controls);
	SensorCodes sensorCodes() const;
	ControlList sensorControlList(const SensorCodes &codes) const;
	void startStock();
	void stockReady();
	void applyStock(const Stock3aDecision &decision);
	void dropStock(const char *reason);
	void updateConverged(const ControlList &sensorControls);
	void reportState();
	void queueSensorControls(uint32_t applyFrame = 0);
	void updateAwb(const RGB<double> &means);
	void colourParams(libcamera::camss::IspParams *params, ControlList *metadata);
	uint32_t writeParams(uint32_t bufferId, uint32_t frame, const Rectangle &window,
			     ControlList *metadata);
	std::optional<libcamera::camss::IspParams> stockIfeParams(uint32_t frame,
								  ControlList *metadata);
	void limitFrameDuration(Span<const int64_t, 2> limits);
	Rectangle sensorArea(const Rectangle &area) const;
	void sendStockControls();
	void startTintless();
	void submitTintless(const Stock3aDecision &decision);
	void tintlessReady();
	void updateFocus();
	void startStockAf();
	bool connectStock(Stock3aClient *client, const char *path, const char *name);
	void stockAfControls(const ControlList &controls);
	void submitAf(Span<const uint8_t> stats, const ControlList &sensorControls,
		      uint32_t pdBufferId);
	void stockAfReady();
	void dropStockAf(const char *reason);
	void fallbackAf();
	bool watchesStockAf() const;
	void watchStockAf(double measure, uint32_t lensAge);
	void updateMeasure();
	void emitAf(int32_t state, int32_t code);

	std::unique_ptr<CameraSensorHelper> camHelper_;
	std::map<uint32_t, MappedFrameBuffer> buffers_;
	ControlInfoMap sensorInfoMap_;

	utils::Duration lineDuration_;
	unsigned int height_ = 0;
	/* The sensor mode exposureTime_ and gain_ are for, null before the first */
	Size sensorSize_;
	utils::Duration minExposureTime_;
	utils::Duration maxExposureTime_;
	/* FrameDurationLimits: what the sensor can do, and what the app has set */
	bool frameLimitsEnabled_ = false;
	std::array<utils::Duration, 2> frameRange_;
	std::optional<std::array<utils::Duration, 2>> frameLimits_;
	double minGain_ = 1.0;
	double maxGain_ = 1.0;

	Agc agc_;
	AwbGrey awb_;
	Af af_;
	/* AfState and lens code last sent to the pipeline handler */
	std::optional<std::pair<int32_t, int32_t>> focus_;
	std::optional<Interpolator<Matrix<float, 3, 3>>> ccms_;

	/* Bayer-stage blocks, and the statistics levels they result in */
	IspTuning tuning_;
	bool lscActive_ = false;
	SignalLevels levels_;

	/* Exposure requested from the sensor, by AE or manually */
	libcamera::camss::AeModes aeModes_;
	float exposureValue_ = 0;
	/*
	 * ScalerCropMaximum, and in pixels of the sensor image the zoom and the
	 * window to focus on, null without. libcamera has no window for AE: it
	 * takes that of AF, as stock's app sets both by a touch.
	 */
	Rectangle analogCrop_;
	Rectangle crop_;
	Rectangle afWindow_;
	bool afWindows_ = false;
	/* What the daemons have been told */
	Stock3aControls stockControls_;
	StockAfView stockView_;
	utils::Duration exposureTime_;
	double gain_ = 0.0;
	SensorCodes queuedCodes_{};

	/*
	 * The original stock AEC and AWB in their daemon, when the statistics
	 * are of the stock profile. The built-in algorithms stand in for
	 * whatever it does not decide.
	 */
	bool stock3a_ = false;
	Stock3aClient stock_;
	class StockNotifier : public EventNotifier
	{
	public:
		using EventNotifier::EventNotifier;

		std::vector<StockPhoto> photo(IPACamss *ipa, const std::vector<int32_t> &evs);
	};

	std::unique_ptr<StockNotifier> stockNotifier_;
	/* The decision in force, none with the built-in algorithms */
	std::optional<Stock3aDecision> decision_;
	unsigned int stockPending_ = 0;
	unsigned int stockSkipped_ = 0;
	unsigned int matched_ = 0;
	bool converged_ = false;

	/*
	 * The original stock AF in a daemon session of its own, when the
	 * pipeline has its statistics. afRuns_ holds from a successful connect
	 * to stop(), so the built-in contrast AF stays out of it.
	 */
	bool stockAf_ = false;
	bool video_ = false;
	/* stockIfe_ has to do without the IPE */
	bool ifeOnly_ = false;
	Size stockSize_;
	/* Names the daemon's sockets for a camera other than the main one */
	std::string camera_;
	/*
	 * The IPE does the colour: stock's IFE settings for it, from the
	 * decision for each frame, which arrives some frames ahead of it.
	 */
	std::unique_ptr<camssipe::StockIfe> stockIfe_;
	std::deque<StockFrame> decisions_;
	/*
	 * Stock's lens shading, which follows the light's colour: the library,
	 * the frame it works on, and the statistics of the last frames in the
	 * full sensor mode, kept for a still after the viewfinder.
	 */
	bool tintlessEnabled_ = false;
	TintlessClient tintless_;
	std::unique_ptr<EventNotifier> tintlessNotifier_;
	uint32_t tintlessSequence_ = 0;
	std::deque<std::pair<uint32_t, std::vector<uint8_t>>> tintlessStats_;
	unsigned int pdStride_ = 0;
	Stock3aClient afStock_;
	std::unique_ptr<EventNotifier> afNotifier_;
	bool afRuns_ = false;
	uint32_t afSequence_ = 0;
	unsigned int afSkipped_ = 0;
	unsigned int afBlind_ = 0;
	/* Continuous mode without PD: a new scan is due when the scene changed */
	bool afHasPd_ = false;
	/* measureFocus() as last sent */
	bool measures_ = true;
	FocusWatch afWatch_;
	bool afRescan_ = false;
	/* Frames until the picture shows the zoom window written last */
	unsigned int afZoomFrames_ = 0;
	uint32_t afPosition_ = kAfStartPosition;
	int32_t afMode_ = controls::AfModeContinuous;
	/* Auto mode: a start or cancel to send, and whether the lens follows */
	bool afStart_ = false;
	bool afCancel_ = false;
	bool afFollow_ = false;
	uint32_t afScanSequence_ = 0;
	int32_t afStatus_ = controls::AfStateIdle;
	std::vector<uint8_t> afPd_;
	/* The stock BF windows and filters, and those last written */
	std::optional<libcamera::camss::BfParams> bf_;
	std::optional<libcamera::camss::BfParams> bfWritten_;
	/* The zoom window last written */
	Rectangle window_;

	/* Applied grey-world gains, and the filtered estimate */
	bool awbAuto_ = true;
	std::optional<RGB<double>> awbGains_;
	std::optional<RGB<double>> awbFiltered_;
	RGB<double> manualGains_{ 1.0 };
	std::optional<Matrix<float, 3, 3>> ccm_;
	unsigned int ccmTemperature_ = 0;

	/* White balance, CCM and BPC blocks last written, empty before startup */
	std::vector<uint8_t> lastParams_;
	/* Noise filter region and lens shading gains last written */
	unsigned int abfRegion_ = 0;
	LscGains lscGains_{};
};

int IPACamss::init(const IPASettings &settings, const IPAConfigInfo &configInfo,
		   ControlInfoMap *ipaControls)
{
	camHelper_ = CameraSensorHelperFactoryBase::create(settings.sensorModel);
	if (!camHelper_) {
		LOG(IPACamss, Error)
			<< "No camera sensor helper for " << settings.sensorModel;
		return -ENODEV;
	}

	/* Without a tuning file, use the libipa defaults and no CCM. */
	std::unique_ptr<ValueNode> tuning = std::make_unique<ValueNode>();
	if (!settings.configurationFile.empty()) {
		File file(settings.configurationFile);
		if (!file.open(File::OpenModeFlag::ReadOnly)) {
			LOG(IPACamss, Error)
				<< "Failed to open " << settings.configurationFile;
			return file.error();
		}

		tuning = YamlParser::parse(file);
		if (!tuning)
			return -EINVAL;
	}

	int ret = agc_.parseTuningData(algorithmTuning(*tuning, "Agc"));
	if (ret)
		return ret;
	if (!agc_.exposureModeHelpers().count(controls::ExposureNormal)) {
		LOG(IPACamss, Error) << "Tuning lacks ExposureNormal";
		return -EINVAL;
	}

	ret = awb_.init(algorithmTuning(*tuning, "Awb"));
	if (ret)
		return ret;

	Interpolator<Matrix<float, 3, 3>> ccms;
	ret = ccms.readYaml(algorithmTuning(*tuning, "Ccm")["ccms"], "ct", "ccm");
	if (!ret)
		ccms_ = std::move(ccms);
	else if (ret != -ENOENT)
		return ret;
	else
		LOG(IPACamss, Warning) << "No CCM in the tuning file, using identity";

	ret = af_.parseTuningData(algorithmTuning(*tuning, "Af"));
	if (ret)
		return ret;

	ret = tuning_.parse(*tuning);
	if (ret)
		return ret;

	levels_ = tuning_.signalLevels();
	if (levels_.white <= levels_.black) {
		LOG(IPACamss, Error) << "Black processing leaves no signal range";
		return -EINVAL;
	}
	agc_.setBlackLevel(levels_.black);
	LOG(IPACamss, Debug)
		<< "Statistics black " << levels_.black << ", white " << levels_.white;

	return configure(configInfo, ipaControls);
}

int IPACamss::configure(const IPAConfigInfo &configInfo,
			ControlInfoMap *ipaControls)
{
	const IPACameraSensorInfo &info = configInfo.sensorInfo;
	const ControlInfoMap &sensorControls = configInfo.sensorControls;

	auto exposure = sensorControls.find(V4L2_CID_EXPOSURE);
	auto gain = sensorControls.find(V4L2_CID_ANALOGUE_GAIN);
	if (exposure == sensorControls.end() || gain == sensorControls.end() ||
	    !info.pixelRate) {
		LOG(IPACamss, Error) << "Sensor lacks exposure or gain controls";
		return -EINVAL;
	}

	sensorInfoMap_ = sensorControls;
	stock3a_ = configInfo.stock3a;
	const char *tintless = utils::secure_getenv("LIBCAMERA_CAMSS_TINTLESS");
	tintlessEnabled_ = tintless && std::string(tintless) == "1";
	video_ = configInfo.video;
	ifeOnly_ = configInfo.ifeOnly;
	stockSize_ = configInfo.stockSize;
	camera_ = configInfo.camera;
	stockIfe_.reset();
	if (!configInfo.ifeTuning.empty()) {
		try {
			stockIfe_ = std::make_unique<camssipe::StockIfe>(configInfo.ifeTuning);
		} catch (const std::exception &e) {
			LOG(IPACamss, Error) << e.what();
			return -EINVAL;
		}
	}
	height_ = info.outputSize.height;
	lineDuration_ = info.minLineLength * 1.0s / info.pixelRate;

	/*
	 * The sensor bounds the exposure by the current frame length, so these
	 * limits keep AE within the frame duration of the configured mode.
	 */
	minExposureTime_ = exposure->second.min().get<int32_t>() * lineDuration_;
	maxExposureTime_ = exposure->second.max().get<int32_t>() * lineDuration_;
	minGain_ = camHelper_->gain(gain->second.min().get<int32_t>());
	maxGain_ = camHelper_->gain(gain->second.max().get<int32_t>());

	utils::Duration defExposureTime = exposure->second.def().get<int32_t>() * lineDuration_;
	double defGain = camHelper_->gain(gain->second.def().get<int32_t>());

	/*
	 * Keep the exposure across sessions, as exposure time x gain within
	 * the new limits: a raw still in the full mode starts from the last
	 * preview AE result. Another sensor mode turns the same light into
	 * another signal: what AE decided follows the modes' sensitivity.
	 */
	if (!gain_) {
		exposureTime_ = defExposureTime;
		gain_ = defGain;
	} else if (info.outputSize != sensorSize_) {
		/* Stock's digital gain is part of its exposure. */
		auto digital = sensorInfoMap_.find(V4L2_CID_DIGITAL_GAIN);
		if (digital != sensorInfoMap_.end())
			gain_ *= static_cast<double>(sensorCodes().digitalGain) /
				 digital->second.def().get<int32_t>();
		decision_.reset();
		const auto before = tuning_.sensitivity(sensorSize_);
		const auto after = tuning_.sensitivity(info.outputSize);
		const double ratio = before && after ? *before / *after : 1.0;
		if (aeModes_.exposureAuto)
			exposureTime_ *= ratio;
		else if (aeModes_.gainAuto)
			gain_ *= ratio;
	}
	sensorSize_ = info.outputSize;
	analogCrop_ = info.analogCrop;
	crop_ = afWindow_ = {};
	std::tie(exposureTime_, gain_) =
		clampExposure(exposureTime_, gain_, minExposureTime_, maxExposureTime_,
			      minGain_, maxGain_);

	agc_.configure(lineDuration_, camHelper_.get());

	/* A lens shading mesh covers one sensor mode. */
	lscActive_ = tuning_.selectLsc(info.outputSize);
	if (tuning_.params.lsc && !lscActive_)
		LOG(IPACamss, Warning)
			<< "No lens shading tables for " << info.outputSize;

	/* The noise filter's radial origin is the image centre (stock ABF34). */
	std::optional<libcamera::camss::AbfParams> &abf = tuning_.params.abf;
	if (abf) {
		int32_t bx = std::clamp<int32_t>(-static_cast<int32_t>(info.outputSize.width / 2),
						 -3120, 3110);
		int32_t by = std::clamp<int32_t>(-static_cast<int32_t>(info.outputSize.height / 2),
						 -8192, -5);
		uint32_t rSquare = std::min<uint32_t>(0x4948900, bx * bx + by * by);
		uint8_t shift = 0;
		while (shift < 15 && rSquare >> shift >= 8192)
			shift++;

		abf->bx = bx;
		abf->by = by;
		abf->rSquareInit = rSquare;
		abf->rSquareShift = shift;
	}

	ControlInfoMap::Map ctrls;
	ctrls[&controls::AeEnable] = ControlInfo(false, true, true);
	ctrls[&controls::ExposureTimeMode] =
		ControlInfo({ { ControlValue(controls::ExposureTimeModeAuto),
				ControlValue(controls::ExposureTimeModeManual) } },
			    ControlValue(controls::ExposureTimeModeAuto));
	ctrls[&controls::AnalogueGainMode] =
		ControlInfo({ { ControlValue(controls::AnalogueGainModeAuto),
				ControlValue(controls::AnalogueGainModeManual) } },
			    ControlValue(controls::AnalogueGainModeAuto));
	ctrls[&controls::ExposureTime] =
		ControlInfo(static_cast<int32_t>(minExposureTime_.get<std::micro>()),
			    static_cast<int32_t>(maxExposureTime_.get<std::micro>()),
			    static_cast<int32_t>(defExposureTime.get<std::micro>()));
	ctrls[&controls::AnalogueGain] =
		ControlInfo(static_cast<float>(minGain_), static_cast<float>(maxGain_),
			    static_cast<float>(defGain));
	ctrls[&controls::ExposureValue] =
		ControlInfo(-kMaxExposureValue, kMaxExposureValue, 0.0f);
	ctrls[&controls::AwbEnable] = ControlInfo(false, true, true);
	ctrls[&controls::ColourGains] =
		ControlInfo(static_cast<float>(kMinColourGain),
			    static_cast<float>(kMaxColourGain), 1.0f);
	if (af_.configure(configInfo.lensControls))
		af_.controls(&ctrls);
	stockAf_ = configInfo.stockAf && af_.enabled();
	pdStride_ = configInfo.pdStride;
	if (stockAf_) {
		ctrls[&controls::AfMode] =
			ControlInfo({ { ControlValue(controls::AfModeManual),
					ControlValue(controls::AfModeAuto),
					ControlValue(controls::AfModeContinuous) } },
				    ControlValue(controls::AfModeContinuous));
		ctrls[&controls::LensPosition] = ControlInfo(0.0f, kMaxDioptres, 1.0f);
		/* ponytail: one window, and not with the built-in AF */
		const Rectangle pixels = info.analogCrop.isNull() ? Rectangle(info.outputSize)
								  : info.analogCrop;
		ctrls[&controls::AfMetering] =
			ControlInfo(controls::AfMeteringValues,
				    ControlValue(controls::AfMeteringAuto));
		ctrls[&controls::AfWindows] = ControlInfo(Rectangle(), pixels, Rectangle());
	}

	/* LIBCAMERA_CAMSS_FRAME_DURATION=1: an app can hold the frame rate in the dark. */
	const char *frameLimits = utils::secure_getenv("LIBCAMERA_CAMSS_FRAME_DURATION");
	auto vblank = sensorControls.find(V4L2_CID_VBLANK);
	frameLimitsEnabled_ = stock3a_ && frameLimits && std::string(frameLimits) == "1" &&
			      vblank != sensorControls.end();
	frameLimits_.reset();
	if (frameLimitsEnabled_) {
		frameRange_ = { (height_ + vblank->second.def().get<int32_t>()) * lineDuration_,
				(height_ + vblank->second.max().get<int32_t>()) * lineDuration_ };
		/*
		 * The sensor's 29.99 fps are what apps call 30: libcamerasrc
		 * would make 29 of a shortest frame above 1/30 s.
		 */
		const int64_t shortest = frameRange_[0].get<std::micro>();
		const std::array<int64_t, 2> range{
			std::min<int64_t>(shortest, 1000000 / std::lround(1s / frameRange_[0])),
			static_cast<int64_t>(frameRange_[1].get<std::micro>()),
		};
		ctrls[&controls::FrameDurationLimits] =
			ControlInfo(range[0], range[1],
				    ControlValue(Span<const int64_t, 2>(range)));
	}

	*ipaControls = ControlInfoMap(std::move(ctrls), controls::controls);

	return 0;
}

void IPACamss::start(const ControlList &controls, const uint32_t paramsBufferId,
		     const Rectangle &window, ControlList *sensorControls,
		     uint32_t *paramsBytesused, ControlList *paramsMetadata)
{
	handleControls(controls);
	agc_.resetFrameCount();
	focus_.reset();
	afRuns_ = false;
	measures_ = true;
	bf_.reset();
	if (stockAf_ && paramsBufferId)
		startStockAf();
	/* Only this side takes a lens position, and needs no daemon for it. */
	if (stockAf_ && controls.get(controls::AfMode) == controls::AfModeManual)
		afRuns_ = true;
	if (afRuns_) {
		stockAfControls(controls);
	} else {
		af_.start(controls);
		updateFocus();
	}

	/*
	 * A new stock session per stream: it starts from its own startup
	 * values, which the sensor has to start with too.
	 */
	if (stock3a_ && paramsBufferId) {
		decision_.reset();
		decisions_.clear();
		startTintless();
		startStock();
	}

	matched_ = 0;
	converged_ = false;
	queuedCodes_ = sensorCodes();
	*sensorControls = sensorControlList(queuedCodes_);

	/*
	 * A raw capture has no statistics and no parameters buffer: report
	 * the white balance it would get and the sensor black level, for
	 * processing it elsewhere.
	 */
	if (!paramsBufferId) {
		libcamera::camss::IspParams params = libcamera::camss::defaultIspParams();
		colourParams(&params, paramsMetadata);
		if (std::optional<int16_t> black = camHelper_->blackLevel()) {
			std::array<int32_t, 4> levels;
			levels.fill(*black);
			paramsMetadata->set(controls::SensorBlackLevels,
					    Span<const int32_t, 4>(levels));
		}
		*paramsBytesused = 0;
		return;
	}

	/* The startup buffer carries gamma, GTM and the black processing, live updates do not. */
	lastParams_.clear();
	*paramsBytesused = writeParams(paramsBufferId, 0, window, paramsMetadata);
}

void IPACamss::mapBuffers(const std::vector<IPABuffer> &buffers, bool readOnly)
{
	for (const IPABuffer &buffer : buffers) {
		const FrameBuffer fb(buffer.planes);
		MappedFrameBuffer map(&fb, readOnly ? MappedFrameBuffer::MapFlag::Read
						    : MappedFrameBuffer::MapFlag::ReadWrite);
		/* An unmapped buffer is unknown: its stats and params are rejected. */
		if (!map.isValid() || map.planes().empty()) {
			LOG(IPACamss, Error) << "Failed to map buffer " << buffer.id;
			continue;
		}

		buffers_.emplace(buffer.id, std::move(map));
	}
}

void IPACamss::unmapBuffers(const std::vector<uint32_t> &ids)
{
	for (uint32_t id : ids)
		buffers_.erase(id);
}

/* Apply the AE and AWB mode and manual value controls. */
void IPACamss::handleControls(const ControlList &controls)
{
	aeModes_.update(controls);

	const auto exposureValue = controls.get(controls::ExposureValue);
	if (exposureValue && std::isfinite(*exposureValue)) {
		exposureValue_ = std::clamp(*exposureValue, -kMaxExposureValue, kMaxExposureValue);
		agc_.setExposureCompensation(std::exp2(exposureValue_));
	}

	const auto crop = controls.get(controls::ScalerCrop);
	if (crop)
		crop_ = sensorArea(*crop);
	const auto windows = controls.get(controls::AfWindows);
	if (windows && !windows->empty())
		afWindow_ = sensorArea((*windows)[0]);
	const auto metering = controls.get(controls::AfMetering);
	if (metering)
		afWindows_ = *metering == controls::AfMeteringWindows;
	sendStockControls();

	const auto frameLimits = controls.get(controls::FrameDurationLimits);
	if (frameLimits && frameLimitsEnabled_)
		limitFrameDuration(*frameLimits);

	/* Manual values persist; without one the last AE value is kept. */
	const auto exposureTime = controls.get(controls::ExposureTime);
	if (!aeModes_.exposureAuto && exposureTime)
		exposureTime_ = std::clamp<utils::Duration>(*exposureTime * 1.0us,
							     minExposureTime_,
							     maxExposureTime_);

	const auto gain = controls.get(controls::AnalogueGain);
	if (!aeModes_.gainAuto && gain && std::isfinite(*gain))
		gain_ = std::clamp<double>(*gain, minGain_, maxGain_);

	queueWhiteBalance(controls);
}

void IPACamss::queueWhiteBalance(const ControlList &controls)
{
	const auto awbEnable = controls.get(controls::AwbEnable);
	if (awbEnable && *awbEnable != awbAuto_) {
		awbAuto_ = *awbEnable;
		if (!awbAuto_ && awbGains_)
			manualGains_ = *awbGains_;
	}

	const auto colourGains = controls.get(controls::ColourGains);
	if (!awbAuto_ && colourGains) {
		RGB<double> gains({ (*colourGains)[0], 1.0, (*colourGains)[1] });
		if (std::isfinite(gains.r()) && std::isfinite(gains.b()))
			manualGains_ = gains.clamp(kMinColourGain, kMaxColourGain);
	}
}

/* \a area of the pixel array, as ScalerCrop has it, in the sensor's image */
Rectangle IPACamss::sensorArea(const Rectangle &area) const
{
	const Rectangle image(sensorSize_);
	if (analogCrop_.isNull())
		return area.boundedTo(image);
	return area.boundedTo(analogCrop_).transformedBetween(analogCrop_, image)
		   .boundedTo(image);
}

/*
 * What the user set, for the stock algorithms, when it changed. AF takes the
 * zoom, which its own windows follow; stock's exposure does not follow it.
 */
void IPACamss::sendStockControls()
{
	const Rectangle touch = afWindows_ ? afWindow_ : Rectangle();
	const bool touched = touch.width && touch.height;

	Stock3aControls controls;
	controls.exposureValue = exposureValue_;
	/* A manual exposure is not its doing: it would run away. */
	controls.lock = !aeModes_.automatic();
	if (touched)
		controls.touch = { static_cast<float>(touch.x) / sensorSize_.width,
				   static_cast<float>(touch.y) / sensorSize_.height,
				   static_cast<float>(touch.width) / sensorSize_.width,
				   static_cast<float>(touch.height) / sensorSize_.height };
	if (stock_.connected() && !(controls == stockControls_)) {
		stockControls_ = controls;
		if (!stock_.setControls(controls))
			dropStock("failed");
	}

	const Rectangle crop = crop_.width && crop_.height ? crop_ : Rectangle(sensorSize_);
	StockAfView view;
	view.crop = { static_cast<uint32_t>(crop.x), static_cast<uint32_t>(crop.y),
		      crop.width, crop.height };
	view.touch = { static_cast<uint32_t>(touch.x), static_cast<uint32_t>(touch.y),
		       touch.width, touch.height, touched };
	if (afStock_.connected() && !(view == stockView_)) {
		stockView_ = view;
		if (!afStock_.setAfView(view))
			dropStockAf("failed");
	}
}

/*
 * The longest frame bounds stock's exposure time, which then raises the gain:
 * its AEC takes the frame rate range, in whole frames per second as apps set it
 * on stock. The shortest frame is the sensor's to hold.
 */
void IPACamss::limitFrameDuration(Span<const int64_t, 2> limits)
{
	std::array<utils::Duration, 2> frame;
	frame[0] = std::clamp<utils::Duration>(limits[0] * 1.0us, frameRange_[0], frameRange_[1]);
	frame[1] = std::clamp<utils::Duration>(limits[1] * 1.0us, frame[0], frameRange_[1]);
	if (frameLimits_ == frame)
		return;

	frameLimits_ = frame;
	/* A rate of 30.03 or 29.97 is 30. */
	const float lowest = std::max(std::ceil(1s / frame[1] - 0.1), 1.0);
	const float highest = std::max<float>(std::round(1s / frame[0]), lowest);
	LOG(IPACamss, Info) << "Frame rate " << lowest << " to " << highest;
	if (stock_.connected() && !stock_.limitFrameRate(lowest, highest))
		dropStock("failed");
}

/*
 * The daemon at \a path, or its socket for the tuning and use of the stream:
 * NAME[-CAMERA][-samsung][-video].sock, NAME.sock being the main camera's
 * viewfinder of an app that is not Samsung's. A given path is the main camera's.
 */
bool IPACamss::connectStock(Stock3aClient *client, const char *path, const char *name)
{
	if (path && camera_.empty())
		return client->connect(path);

	const std::string base = std::string("/run/a52q-3a/") + name +
				 (camera_.empty() ? "" : "-" + camera_);
	const char *variant = utils::secure_getenv("A52Q_TUNING_VARIANT");
	std::string selected;
	if (variant && std::string(variant) == "samsung")
		selected += "-samsung";
	if (video_)
		selected += "-video";
	if (!selected.empty()) {
		if (client->connect((base + selected + ".sock").c_str())) {
			LOG(IPACamss, Info) << "Stock tuning " << base << selected;
			return true;
		}
		LOG(IPACamss, Warning)
			<< "No stock daemon at " << base << selected
			<< ".sock, using the ordinary tuning";
	}

	return client->connect((base + ".sock").c_str());
}

void IPACamss::startStock()
{
	const char *path = utils::secure_getenv("LIBCAMERA_CAMSS_3A_SOCKET");
	if (path && !*path)
		return;

	if (!connectStock(&stock_, path, "3a")) {
		LOG(IPACamss, Warning) << "No stock 3A daemon, using the built-in AE and AWB";
		return;
	}

	stockPending_ = 0;
	stockSkipped_ = 0;
	stockNotifier_ = std::make_unique<StockNotifier>(stock_.fd(), EventNotifier::Read);
	stockNotifier_->activated.connect(this, &IPACamss::stockReady);
	LOG(IPACamss, Info)
		<< "Stock 3A daemon, pipeline delay " << stock_.pipelineDelay();
	if (frameLimits_) {
		const std::array<int64_t, 2> limits{
			std::llround(frameLimits_->at(0).get<std::micro>()),
			std::llround(frameLimits_->at(1).get<std::micro>()),
		};
		frameLimits_.reset();
		limitFrameDuration(limits);
	}
	stockControls_ = {};
	sendStockControls();
	applyStock(stock_.startDecision());
}

void IPACamss::stop()
{
	if (stock_.connected())
		LOG(IPACamss, Debug)
			<< "Stock 3A skipped " << stockSkipped_ << " statistics frames";

	stockNotifier_.reset();
	stock_.close();
	tintlessNotifier_.reset();
	tintless_.close();
	afNotifier_.reset();
	afStock_.close();
	afRuns_ = false;
}

/*
 * Stock's tintless library, LIBCAMERA_CAMSS_TINTLESS=1. Without it the lens
 * shading is the tuning's for the brightness alone.
 */
void IPACamss::startTintless()
{
	tintlessStats_.clear();
	if (!tintlessEnabled_ || !tuning_.lscMesh(sensorSize_, 300))
		return;

	if (!tintless_.connect(tintlessPath())) {
		LOG(IPACamss, Warning) << "No tintless library, using the tuning's lens shading";
		return;
	}
	tintlessNotifier_ = std::make_unique<EventNotifier>(tintless_.fd(), EventNotifier::Read);
	tintlessNotifier_->activated.connect(this, &IPACamss::tintlessReady);
	LOG(IPACamss, Info) << "Stock tintless lens shading";
}

/* As stock: from the statistics the decision was made of, one call for each. */
void IPACamss::submitTintless(const Stock3aDecision &d)
{
	const auto stats = std::find_if(tintlessStats_.begin(), tintlessStats_.end(),
					[&](const auto &s) { return s.first == d.sequence; });
	if (!tintless_.connected() || tintless_.busy() || stats == tintlessStats_.end())
		return;

	tintlessSequence_ = d.sequence;
	if (!tintless_.submit(d.lux, stats->second, true, *tuning_.lscMesh(sensorSize_, d.lux)))
		tintlessReady();
}

void IPACamss::tintlessReady()
{
	const std::optional<TintlessClient::Mesh> mesh = tintless_.receive();
	if (!tintless_.connected()) {
		LOG(IPACamss, Warning) << "Tintless library failed, using the tuning's lens shading";
		tintlessNotifier_->setEnabled(false);
		for (StockFrame &frame : decisions_)
			frame.shading.reset();
		return;
	}
	if (!mesh)
		return;

	/* From the back: the start values carry sequence 0, too. */
	const auto frame = std::find_if(decisions_.rbegin(), decisions_.rend(), [&](const auto &f) {
		return f.decision.sequence == tintlessSequence_;
	});
	if (frame != decisions_.rend())
		frame->shading = lscGains(*mesh);
}

void IPACamss::stillShading(const double lux, std::vector<uint16_t> *gains)
{
	gains->clear();
	if (!tintlessEnabled_)
		return;

	const auto mesh = tuning_.lscMesh(stockSize_, lux, true);
	std::optional<TintlessClient::Mesh> result;
	TintlessClient client;
	if (mesh && !tintlessStats_.empty() && client.connect(tintlessPath()) &&
	    client.submit(lux, tintlessStats_.back().second, false, *mesh))
		result = client.wait(kTintlessStillMs);
	if (!result) {
		LOG(IPACamss, Warning)
			<< (tintlessStats_.empty() ? "No tintless statistics" : "No tintless library")
			<< ", the still has the tuning's lens shading";
		return;
	}

	for (const auto &plane : lscGains(*result))
		gains->insert(gains->end(), plane.begin(), plane.end());
}

void IPACamss::setFaces(const std::vector<uint8_t> &result)
{
	if (stock_.connected() && !stock_.setFaces(result.data(), result.size()))
		dropStock("failed");
	if (afStock_.connected() && !afStock_.setFaces(result.data(), result.size()))
		dropStockAf("failed");
}

std::vector<StockPhoto> IPACamss::StockNotifier::photo(IPACamss *ipa,
						      const std::vector<int32_t> &evs)
{
	if (!ipa->decision_ || !ipa->aeModes_.stock())
		return {};

	auto found = ipa->stock_.photo(evs);
	if (!ipa->stock_.connected()) {
		setEnabled(false);
		LOG(IPACamss, Warning) << "Stock still exposure failed, keeping the preview exposure";
	}

	return found;
}

void IPACamss::stillExposures(const std::vector<int32_t> &evs, std::vector<uint8_t> *photos)
{
	photos->clear();
	if (!stockNotifier_)
		return;

	/*
	 * The threaded proxy calls this on the pipeline thread. Serialize
	 * the whole exchange with stockReady() and processStats() before stop().
	 */
	const auto found = stockNotifier_->invokeMethod(&StockNotifier::photo,
						       ConnectionTypeBlocking, this, evs);
	if (found.empty())
		return;

	const uint8_t *data = reinterpret_cast<const uint8_t *>(found.data());
	photos->assign(data, data + found.size() * sizeof(StockPhoto));
}

void IPACamss::startStockAf()
{
	const char *path = utils::secure_getenv("LIBCAMERA_CAMSS_AF_SOCKET");
	if (path && !*path)
		return;

	if (!connectStock(&afStock_, path, "af")) {
		LOG(IPACamss, Warning) << "No stock AF daemon, using the built-in AF";
		return;
	}

	afRuns_ = true;
	afSequence_ = 0;
	afSkipped_ = 0;
	afBlind_ = 0;
	afHasPd_ = afRescan_ = false;
	afZoomFrames_ = 0;
	afWatch_.stop();
	afPosition_ = kAfStartPosition;
	afMode_ = controls::AfModeContinuous;
	afStart_ = afCancel_ = afFollow_ = false;
	afStatus_ = controls::AfStateIdle;
	afNotifier_ = std::make_unique<EventNotifier>(afStock_.fd(), EventNotifier::Read);
	afNotifier_->activated.connect(this, &IPACamss::stockAfReady);
	LOG(IPACamss, Info) << "Stock AF daemon";
	stockView_ = { { 0, 0, sensorSize_.width, sensorSize_.height }, {} };
	sendStockControls();
}

void IPACamss::stockAfControls(const ControlList &controls)
{
	const auto mode = controls.get(controls::AfMode);
	if (mode && *mode != afMode_) {
		afMode_ = *mode;
		afStart_ = afCancel_ = afFollow_ = false;
		emitAf(controls::AfStateIdle, -1);
		/* Only a lens set by hand needs no daemon. */
		if (!afStock_.connected() && afMode_ != controls::AfModeManual) {
			fallbackAf();
			af_.queueRequest(controls);
			updateFocus();
			return;
		}
	}

	const auto trigger = controls.get(controls::AfTrigger);
	if (trigger && afMode_ == controls::AfModeAuto) {
		if (*trigger == controls::AfTriggerStart) {
			afStart_ = true;
			afCancel_ = false;
			emitAf(controls::AfStateScanning, -1);
		} else {
			/* The lens stays. */
			afCancel_ = true;
			afStart_ = afFollow_ = false;
			emitAf(controls::AfStateIdle, -1);
		}
	}

	const auto position = controls.get(controls::LensPosition);
	if (position && afMode_ == controls::AfModeManual && std::isfinite(*position)) {
		const int32_t code = lensCodeFor(*position);
		afPosition_ = logicalPosition(code);
		emitAf(controls::AfStateIdle, code);
	}
}

void IPACamss::emitAf(int32_t state, int32_t code)
{
	afStatus_ = state;
	focusUpdated.emit(state, code, code < 0 ? -1.0f : dioptres(code));
}

void IPACamss::dropStockAf(const char *reason)
{
	LOG(IPACamss, Warning) << "Stock AF daemon " << reason << ", using the built-in AF";
	if (afNotifier_)
		afNotifier_->setEnabled(false);
	afStock_.close();
	if (afMode_ != controls::AfModeManual)
		fallbackAf();
}

/* The built-in contrast AF goes on in the mode of the stock AF that ended. */
void IPACamss::fallbackAf()
{
	afRuns_ = false;
	focus_.reset();

	ControlList ctrls(controls::controls);
	ctrls.set(controls::AfMode, afMode_);
	if (afStart_ || (afFollow_ && afStatus_ == controls::AfStateScanning))
		ctrls.set(controls::AfTrigger, controls::AfTriggerStart);
	af_.start(ctrls);
	updateFocus();
}

/*
 * Stock notices a subject that moved by the PD. From the BF statistics alone it
 * holds the lens for good (cameras/3a-daemon/sim/sim_af.py), but a start in
 * its auto mode scans again. Not stock: the time to do so is the built-in AF's.
 */
bool IPACamss::watchesStockAf() const
{
	return afMode_ == controls::AfModeContinuous && afStock_.connected() && !afHasPd_ &&
	       (afStatus_ == controls::AfStateFocused || afStatus_ == controls::AfStateFailed);
}

/*
 * The measure costs the pipeline handler a read of each frame, too much at
 * 3840x2176: have it only for the built-in AF and while the watch runs.
 */
void IPACamss::updateMeasure()
{
	const bool wanted = !afRuns_ || watchesStockAf();
	if (wanted == measures_)
		return;

	measures_ = wanted;
	afWatch_.stop();
	measureFocus.emit(wanted);
}

void IPACamss::watchStockAf(double measure, uint32_t lensAge)
{
	if (afZoomFrames_) {
		afZoomFrames_--;
		afWatch_.stop();
		return;
	}

	if (!watchesStockAf()) {
		afWatch_.stop();
	} else if (!afWatch_.active()) {
		if (lensAge >= kAfSettleFrames)
			afWatch_.start(measure);
	} else if (afWatch_.lost(measure)) {
		LOG(IPACamss, Debug) << "Scene change, stock AF scans again";
		afRescan_ = true;
		afWatch_.stop();
	}
}

/*
 * One AF request with the statistics and PD of a frame, unless stock still
 * works on an earlier one. The AEC values are those stock AF gets from stock
 * AEC: with a decision in force its lux index (also the exposure index), total
 * gain and exposure time, else the sensor settings of the frame and a room's
 * lux index. The frame rate is always the frame's.
 */
void IPACamss::submitAf(Span<const uint8_t> stats, const ControlList &sensorControls,
			uint32_t pdBufferId)
{
	if (afMode_ == controls::AfModeManual)
		return;
	if (afStock_.busy()) {
		if (++afSkipped_ > kStockAfStuckFrames)
			dropStockAf("stopped replying");
		return;
	}

	StockAfRequest request = {};
	request.sequence = afSequence_ + 1;
	request.lens = afPosition_;
	/* AFFocusMode 1 continuous picture with unlock, or auto with a command */
	request.flags = afMode_ == controls::AfModeContinuous && !afRescan_
			? stockAfControl(1, 2)
			: afMode_ == controls::AfModeContinuous ? stockAfControl(0, 0)
			: stockAfControl(0, afStart_ ? 0 : afCancel_ ? 1 : kStockAfNoCommand);

	std::array<uint8_t, kStockBfSize> bf{};
	const Span<const uint8_t> block = statsBlock(stats, kStatsBlockBf);
	if (!block.empty() && stockBf(block.data(), block.size(), bf.data()))
		request.flags |= kStockAfBf;

	auto pd = buffers_.find(pdBufferId);
	if (pd != buffers_.end()) {
		uint8_t *shared = afStock_.pdBuffer();
		if (!shared)
			afPd_.resize(kStockPdSize);
		if (stockPd(pd->second.planes()[0].data(), pd->second.planes()[0].size(),
			    pdStride_, shared ? shared : afPd_.data()))
			request.flags |= kStockAfPd | (shared ? kStockAfPdShared : 0);
	}

	if (request.flags & (kStockAfBf | kStockAfPd)) {
		afBlind_ = 0;
	} else if (++afBlind_ > kAfBlindFrames) {
		dropStockAf("gets no focus statistics");
		return;
	}

	const int32_t lines = std::max(sensorControls.get(V4L2_CID_EXPOSURE).get<int32_t>(), 1);
	double gain = camHelper_->gain(sensorControls.get(V4L2_CID_ANALOGUE_GAIN).get<int32_t>());
	auto digital = sensorInfoMap_.find(V4L2_CID_DIGITAL_GAIN);
	if (digital != sensorInfoMap_.end() && sensorControls.contains(V4L2_CID_DIGITAL_GAIN))
		gain *= static_cast<double>(sensorControls.get(V4L2_CID_DIGITAL_GAIN).get<int32_t>()) /
			digital->second.def().get<int32_t>();
	int32_t vblank = 0;
	auto blanking = sensorInfoMap_.find(V4L2_CID_VBLANK);
	if (sensorControls.contains(V4L2_CID_VBLANK))
		vblank = sensorControls.get(V4L2_CID_VBLANK).get<int32_t>();
	else if (blanking != sensorInfoMap_.end())
		vblank = blanking->second.def().get<int32_t>();

	const double line = lineDuration_.get<std::nano>();
	request.exposureNs = std::llround(lines * line);
	/* Stock's total gain includes the ISP part the sensor codes do not. */
	if (decision_) {
		gain = decision_->totalGain;
		request.exposureNs = decision_->exposureNs;
	}
	request.gain = request.earlyGain = request.normalGain = gain;
	request.fps = request.earlyFps = request.normalFps =
		std::lround(1e9 / ((height_ + vblank) * line));
	request.earlyLines = height_;
	/* Without stock AEC, a room's lux index stands in. */
	const double lux = decision_ ? decision_->lux : 300.0;
	request.lux = lux;
	/* Stock's exposure index is the whole part of its lux index. */
	request.expIndex = static_cast<uint32_t>(lux);
	/*
	 * APEX brightness at f/1.8; the daemon does not report stock's bv. The
	 * base sensitivity (25) is fitted to the stock values seen (-4.10 at
	 * gain 106, -3.89 at gain 109).
	 */
	request.bv = std::log2(1.8 * 1.8) + std::log2(1e9 / request.exposureNs) -
		     std::log2(8 * gain);

	if (!afStock_.submitAf(request, bf.data(), afPd_.data())) {
		if (!afStock_.connected())
			dropStockAf("failed");
		return;
	}

	afSequence_++;
	afSkipped_ = 0;
	afHasPd_ = request.flags & kStockAfPd;
	afRescan_ = false;
	if (afStart_) {
		afScanSequence_ = afSequence_;
		afFollow_ = true;
	}
	afStart_ = afCancel_ = false;
}

void IPACamss::stockAfReady()
{
	std::optional<StockAfReply> reply = afStock_.receiveAf();
	if (!reply) {
		if (!afStock_.connected())
			dropStockAf("failed");
		return;
	}

	const bool manual = afMode_ == controls::AfModeManual;
	const bool follow = afMode_ == controls::AfModeContinuous || (!manual && afFollow_);
	/* Stock's table goes on beyond the macro code, the lens does not. */
	const int32_t code = std::clamp<int32_t>(reply->code, libcamera::camss::kLensMin,
						 libcamera::camss::kLensMax);
	if (!manual)
		afPosition_ = code == static_cast<int32_t>(reply->code) ? reply->position
									: logicalPosition(code);

	libcamera::camss::BfParams bf;
	for (unsigned int i = 0; i < libcamera::camss::kBfRegions; i++)
		for (unsigned int j = 0; j < 4; j++)
			bf.windows[i][j] = reply->windows[i][j];
	for (unsigned int i = 0; i < bf.registers.size(); i++)
		bf.registers[i] = reply->registers[i];
	/* The driver refuses windows outside the picture, and with them all later parameters. */
	if (std::all_of(bf.windows.begin(), bf.windows.end(), [&](const auto &w) {
		    return w[0] + w[2] <= static_cast<int>(sensorSize_.width) &&
			   w[1] + w[3] <= static_cast<int>(sensorSize_.height);
	    }))
		bf_ = bf;
	else
		LOG(IPACamss, Warning) << "Stock AF windows outside " << sensorSize_;

	/* AFAlgoStatusType: initialized, focusing, focused, not focused */
	static constexpr std::array<int32_t, 4> kStates{
		controls::AfStateIdle, controls::AfStateScanning,
		controls::AfStateFocused, controls::AfStateFailed
	};
	int32_t state = afStatus_;
	const bool known = reply->focusStatus >= 0 &&
			   reply->focusStatus < static_cast<int32_t>(kStates.size());
	if (known && afMode_ == controls::AfModeContinuous)
		state = kStates[reply->focusStatus];
	/* A scan is over once stock says so, for a reply made after its start. */
	else if (known && follow && reply->sequence >= afScanSequence_ &&
		 reply->focusStatus >= 2)
		state = kStates[reply->focusStatus];

	LOG(IPACamss, Debug)
		<< "Stock AF " << reply->sequence << ": position " << reply->position
		<< " code " << reply->code << " defocus " << reply->defocus
		<< " confidence " << reply->confidence << " status " << reply->focusStatus;

	emitAf(state, follow ? code : -1);
}

/* The built-in algorithms take over from the values in force. */
void IPACamss::dropStock(const char *reason)
{
	LOG(IPACamss, Warning)
		<< "Stock 3A daemon " << reason << ", using the built-in AE and AWB";

	if (stockNotifier_)
		stockNotifier_->setEnabled(false);
	stock_.close();
	decision_.reset();
	decisions_.clear();
}

void IPACamss::stockReady()
{
	std::optional<Stock3aDecision> decision = stock_.receive();
	if (!decision) {
		if (!stock_.connected()) {
			dropStock("failed");
			queueSensorControls();
		}
		return;
	}

	applyStock(*decision);
}

/* Take exposure, gain, white balance and colour temperature from stock. */
void IPACamss::applyStock(const Stock3aDecision &d)
{
	const std::array<float, 6> values{ d.totalGain, d.ispGain, d.predictiveGain,
					   d.wbRed, d.wbGreen, d.wbBlue };
	if (!std::all_of(values.begin(), values.end(),
			 [](float v) { return std::isfinite(v) && v > 0; }) ||
	    !d.exposureLines || d.wbGreen != 1.0f || !d.cct) {
		dropStock("sent an unusable decision");
		return;
	}

	decision_ = d;
	decisions_.push_back({ d, std::nullopt });
	if (decisions_.size() > kDecisions)
		decisions_.pop_front();
	submitTintless(d);
	stockPending_ = 0;

	/* A manual exposure or gain leaves AE to the built-in algorithm. */
	if (aeModes_.stock()) {
		exposureTime_ = d.exposureLines * lineDuration_;
		gain_ = std::clamp<double>(camHelper_->gain(d.analogueGainCode),
					   minGain_, maxGain_);
		queueSensorControls(d.applySequence);
	}

	if (awbAuto_) {
		RGB<double> gains({ d.wbRed, 1.0, d.wbBlue });
		awbGains_ = gains.clamp(kMinColourGain, kMaxColourGain);
		awbFiltered_ = awbGains_;
	}

	LOG(IPACamss, Debug)
		<< "Stock frame " << d.sequence << ": lines " << d.exposureLines
		<< " gain " << d.analogueGainCode << "/" << d.digitalGainCode
		<< " wb " << d.wbRed << "," << d.wbBlue << " cct " << d.cct
		<< " lux index " << d.lux << " drc " << d.drc
		<< " settled " << d.settled;

	reportState();
}

void IPACamss::reportState()
{
	std::vector<uint8_t> decision;
	if (decision_) {
		const uint8_t *data = reinterpret_cast<const uint8_t *>(&*decision_);
		decision.assign(data, data + sizeof(*decision_));
	}

	aeState.emit(converged_, decision);
}

/*
 * Converged: AE is manual, or the exposure in effect has been the one asked
 * for over a few frames, with AWB estimated and stock AEC, if any, settled.
 */
void IPACamss::updateConverged(const ControlList &sensorControls)
{
	bool match = !awbAuto_ || awbGains_;

	if (stock_.connected())
		match &= decision_ && decision_->settled;

	if (match && (aeModes_.exposureAuto || aeModes_.gainAuto)) {
		const SensorCodes codes = sensorCodes();
		auto total = [&](int32_t lines, int32_t gain, int32_t digital) {
			return std::max(lines, 1) * camHelper_->gain(gain) *
			       std::max(digital, 1);
		};
		int32_t digital = sensorControls.contains(V4L2_CID_DIGITAL_GAIN)
				? sensorControls.get(V4L2_CID_DIGITAL_GAIN).get<int32_t>()
				: 1;
		int32_t wanted = sensorInfoMap_.count(V4L2_CID_DIGITAL_GAIN)
			       ? codes.digitalGain : 1;
		double ratio = total(sensorControls.get(V4L2_CID_EXPOSURE).get<int32_t>(),
				     sensorControls.get(V4L2_CID_ANALOGUE_GAIN).get<int32_t>(),
				     digital) /
			       total(codes.exposure, codes.gain, wanted);
		match = std::abs(std::log2(ratio)) <= kConvergedEv;
	}

	matched_ = match ? matched_ + 1 : 0;
	converged_ = matched_ >= kConvergedFrames;
}

SensorCodes IPACamss::sensorCodes() const
{
	const ControlInfo &exposure = sensorInfoMap_.find(V4L2_CID_EXPOSURE)->second;
	const ControlInfo &gain = sensorInfoMap_.find(V4L2_CID_ANALOGUE_GAIN)->second;

	SensorCodes codes{};
	codes.exposure = std::lround(exposureTime_ / lineDuration_);
	codes.gain = std::clamp<int32_t>(camHelper_->gainCode(gain_),
					 gain.min().get<int32_t>(),
					 gain.max().get<int32_t>());

	auto digital = sensorInfoMap_.find(V4L2_CID_DIGITAL_GAIN);
	auto vblank = sensorInfoMap_.find(V4L2_CID_VBLANK);
	if (digital != sensorInfoMap_.end())
		codes.digitalGain = digital->second.def().get<int32_t>();
	if (vblank != sensorInfoMap_.end()) {
		codes.vblank = vblank->second.def().get<int32_t>();
		if (frameLimits_)
			codes.vblank = std::clamp<int32_t>(std::lround(frameLimits_->at(0) / lineDuration_) - height_,
							   codes.vblank,
							   vblank->second.max().get<int32_t>());
	}

	/* The exposure bound is that of the default frame length. */
	int32_t maxExposure = exposure.max().get<int32_t>();

	if (decision_ && aeModes_.stock()) {
		codes.exposure = decision_->exposureLines;
		codes.gain = std::clamp<int32_t>(decision_->analogueGainCode,
						 gain.min().get<int32_t>(),
						 gain.max().get<int32_t>());
		/* Stock takes long exposures by lengthening the frame. */
		if (digital != sensorInfoMap_.end())
			codes.digitalGain = std::clamp<int32_t>(decision_->digitalGainCode,
								digital->second.min().get<int32_t>(),
								digital->second.max().get<int32_t>());
		if (vblank != sensorInfoMap_.end()) {
			/* Frame limits can already have extended codes.vblank. */
			const int64_t margin = static_cast<int64_t>(height_) +
				vblank->second.def().get<int32_t>() - maxExposure;
			codes.vblank = std::clamp<int64_t>(static_cast<int64_t>(decision_->frameLines) - height_,
							   codes.vblank,
							   vblank->second.max().get<int32_t>());
			maxExposure = height_ + codes.vblank - margin;
		}
	}

	codes.exposure = std::clamp(codes.exposure, exposure.min().get<int32_t>(),
				    maxExposure);

	return codes;
}

ControlList IPACamss::sensorControlList(const SensorCodes &codes) const
{
	ControlList ctrls(sensorInfoMap_);
	ctrls.set(V4L2_CID_EXPOSURE, codes.exposure);
	ctrls.set(V4L2_CID_ANALOGUE_GAIN, codes.gain);
	if (stock3a_ && sensorInfoMap_.count(V4L2_CID_DIGITAL_GAIN))
		ctrls.set(V4L2_CID_DIGITAL_GAIN, codes.digitalGain);
	if (stock3a_ && sensorInfoMap_.count(V4L2_CID_VBLANK))
		ctrls.set(V4L2_CID_VBLANK, codes.vblank);
	return ctrls;
}

/* Send the sensor controls when they changed, for \a applyFrame if not 0. */
void IPACamss::queueSensorControls(uint32_t applyFrame)
{
	SensorCodes codes = sensorCodes();
	if (codes == queuedCodes_)
		return;

	queuedCodes_ = codes;
	setSensorControls.emit(sensorControlList(codes), applyFrame);
}

void IPACamss::queueRequest(const ControlList &controls)
{
	handleControls(controls);
	queueSensorControls();
	if (stockAf_ && controls.get(controls::AfMode) == controls::AfModeManual)
		afRuns_ = true;
	if (afRuns_) {
		stockAfControls(controls);
		return;
	}
	af_.queueRequest(controls);
	updateFocus();
}

void IPACamss::processFocus(const uint32_t frame, const double measure,
			    const int32_t lensCode, const uint32_t lensAge)
{
	if (afRuns_) {
		watchStockAf(measure, lensAge);
		return;
	}
	af_.process(frame, measure, lensCode, lensAge);
	updateFocus();
}

/* Send the autofocus state and lens target when they changed. */
void IPACamss::updateFocus()
{
	if (!af_.enabled())
		return;

	std::pair<int32_t, int32_t> focus{ af_.state(), af_.target().value_or(-1) };
	if (focus == focus_)
		return;

	focus_ = focus;
	focusUpdated.emit(focus.first, focus.second, -1.0f);
}

void IPACamss::updateAwb(const RGB<double> &means)
{
	AwbResult result = awb_.calculateAwb(AwbMeans(means), 0);
	RGB<double> target = result.gains.clamp(kMinColourGain, kMaxColourGain);

	if (!awbFiltered_) {
		awbFiltered_ = target;
		awbGains_ = target;
		return;
	}

	*awbFiltered_ = target * kAwbSpeed + *awbFiltered_ * (1.0 - kAwbSpeed);

	RGB<double> change = *awbFiltered_ / *awbGains_ - 1.0;
	if (std::abs(change.r()) > kAwbDeadband || std::abs(change.b()) > kAwbDeadband)
		awbGains_ = awbFiltered_;
}

void IPACamss::processStats(const uint32_t frame, const uint32_t bufferId,
			    const uint32_t bytesused,
			    const ControlList &sensorControls,
			    const uint32_t pdBufferId)
{
	auto it = buffers_.find(bufferId);
	Statistics stats;

	/* Parse the dequeued payload only, not stale bytes after it. */
	if (it == buffers_.end() || bytesused > it->second.planes()[0].size() ||
	    parseStatistics(it->second.planes()[0].first(bytesused), &stats)) {
		LOG(IPACamss, Warning) << "Invalid statistics for frame " << frame;
		statsProcessed.emit(bufferId);
		return;
	}

	if (tintlessEnabled_ && sensorSize_ == stockSize_) {
		const Span<const uint8_t> block =
			statsBlock(it->second.planes()[0].first(bytesused), kStatsBlockTintless);
		std::vector<uint8_t> regions = tintlessStats(block.data(), block.size());
		if (!regions.empty())
			tintlessStats_.emplace_back(frame, std::move(regions));
		if (tintlessStats_.size() > kDecisions)
			tintlessStats_.pop_front();
	}

	const bool haveControls = sensorControls.contains(V4L2_CID_EXPOSURE) &&
				  sensorControls.contains(V4L2_CID_ANALOGUE_GAIN);

	/*
	 * Hand the frame to stock unless it is still busy with an earlier one;
	 * stockReady() applies the decision when it arrives.
	 */
	if (stock_.connected() && !stats.stock)
		dropStock("cannot use these statistics");
	if (stock_.connected() && haveControls) {
		if (stock_.busy()) {
			stockSkipped_++;
			if (++stockPending_ > kStockStuckFrames)
				dropStock("stopped replying");
		} else if (!stock_.submit(frame, 0,
					  sensorControls.get(V4L2_CID_EXPOSURE).get<int32_t>(),
					  sensorControls.get(V4L2_CID_ANALOGUE_GAIN).get<int32_t>(),
					  it->second.planes()[0].data(), bytesused) &&
			   !stock_.connected()) {
			dropStock("failed");
		}
	}

	/* After the exposure, which must not wait for the PD frame's copy. */
	if (afStock_.connected() && haveControls)
		submitAf(it->second.planes()[0].first(bytesused), sensorControls,
			 pdBufferId);

	/* What stock decides for, the built-in algorithms leave alone. */
	const bool stockRuns = stock_.connected();
	const bool builtinAe = !stockRuns || !aeModes_.stock();

	if (builtinAe && (aeModes_.exposureAuto || aeModes_.gainAuto) && !stats.histogram.empty() &&
	    haveControls) {
		/* Evaluate the frame with the exposure in effect for it. */
		utils::Duration exposureTime =
			sensorControls.get(V4L2_CID_EXPOSURE).get<int32_t>() * lineDuration_;
		double gain = camHelper_->gain(
			sensorControls.get(V4L2_CID_ANALOGUE_GAIN).get<int32_t>());

		agc_.setLimits(aeModes_.exposureAuto ? minExposureTime_ : exposureTime_,
			       aeModes_.exposureAuto ? maxExposureTime_ : exposureTime_,
			       aeModes_.gainAuto ? minGain_ : gain_,
			       aeModes_.gainAuto ? maxGain_ : gain_, {});

		auto result = agc_.process(stats.histogram, exposureTime, gain);
		if (result) {
			exposureTime_ = result->first;
			gain_ = result->second;
		}

		LOG(IPACamss, Debug)
			<< "Frame " << frame << ": " << exposureTime << " x" << gain
			<< " -> " << exposureTime_ << " x" << gain_;

		queueSensorControls();
	}

	LOG(IPACamss, Debug) << "AWB consumer frame " << frame
		<< " auto=" << awbAuto_ << " grid=" << stats.grid.has_value();
	if (!stockRuns && awbAuto_ && stats.grid) {
		std::optional<RGB<double>> means = greyWorldMeans(*stats.grid, levels_);
		LOG(IPACamss, Debug) << "AWB means frame " << frame << " usable=" << means.has_value();
		if (means) {
			const bool beforeKnown = awbGains_.has_value();
			const RGB<double> before = awbGains_.value_or(RGB<double>(1.0));
			updateAwb(*means);
			LOG(IPACamss, Debug) << "AWB update frame " << frame
				<< " means=" << means->r() << "," << means->g() << "," << means->b()
				<< " before_known=" << beforeKnown << " before=" << before.r() << "," << before.b()
				<< " after=" << awbGains_->r() << "," << awbGains_->b();
		}
	}

	if (haveControls) {
		updateConverged(sensorControls);
		reportState();
	}
	updateMeasure();

	statsProcessed.emit(bufferId);
}

void IPACamss::fillParams(const uint32_t bufferId, const uint32_t frame,
			  const Rectangle &window)
{
	ControlList metadata(controls::controls);
	uint32_t bytesused = writeParams(bufferId, frame, window, &metadata);

	paramsFilled.emit(bufferId, bytesused, metadata);
}

/*
 * Stock's IFE settings for the IPE, from the 3A values in force for \a frame:
 * stock programs each frame from its own request's values. What the user or
 * the built-in algorithms decide has no DRC and no gain outside the sensor.
 */
std::optional<libcamera::camss::IspParams>
IPACamss::stockIfeParams(uint32_t frame, ControlList *metadata)
{
	const Stock3aDecision *d = decisions_.empty() ? nullptr : &decisions_.front().decision;
	for (const StockFrame &stock : decisions_) {
		if (stock.decision.applySequence <= frame)
			d = &stock.decision;
	}

	camssipe::StockIfe::Shot shot;
	shot.lux = d ? d->lux : luxIndex(exposureTime_, gain_);
	if (d && aeModes_.stock()) {
		shot.gain = d->safeGain;
		shot.drc = std::max<double>(d->drc, 1.0);
		shot.digitalGain = d->ispGain;
		shot.predictiveGain = d->predictiveGain;
	} else {
		shot.gain = std::max(gain_, 1.0);
	}

	std::optional<RGB<double>> gains = awbAuto_ ? awbGains_ : manualGains_;
	if (d && awbAuto_)
		gains = RGB<double>({ d->wbRed, d->wbGreen, d->wbBlue });
	if (gains) {
		shot.wb = { gains->r(), gains->g(), gains->b() };
		shot.cct = d && awbAuto_ ? d->cct : estimateCCT(RGB<double>(1.0) / *gains);
		metadata->set(controls::ColourTemperature, static_cast<int32_t>(shot.cct));
	}
	metadata->set(controls::ColourGains, { static_cast<float>(shot.wb[0]),
					       static_cast<float>(shot.wb[2]) });

	try {
		return stockIfe_->params(shot, ifeOnly_);
	} catch (const std::exception &e) {
		LOG(IPACamss, Error) << e.what() << " at frame " << frame;
		return std::nullopt;
	}
}

/*
 * Write the parameters to a buffer: all of them at startup, then the white
 * balance, colour correction and BPC with the noise filter and lens shading
 * when they changed, or nothing when none did. With the IPE, all of them when
 * one changed.
 *
 * \return The bytes written
 */
uint32_t IPACamss::writeParams(uint32_t bufferId, uint32_t frame, const Rectangle &window,
			       ControlList *metadata)
{
	auto it = buffers_.find(bufferId);
	if (it == buffers_.end()) {
		LOG(IPACamss, Error) << "Unknown parameters buffer " << bufferId;
		return 0;
	}

	libcamera::camss::IspParams params = libcamera::camss::defaultIspParams();
	params.gamma = tuning_.params.gamma;
	if (stockIfe_) {
		std::optional<libcamera::camss::IspParams> stock = stockIfeParams(frame, metadata);
		if (!stock)
			return 0;
		params = *stock;
	} else {
		colourParams(&params, metadata);
	}

	/* BPC compares the channels in white balanced ratios. */
	if (!stockIfe_ && tuning_.params.bpc) {
		const std::array<double, 3> &wb = params.wbGains;
		params.bpc = tuning_.params.bpc;
		params.bpc->ratioQ12 = { ratioQ12(wb[0], wb[1]), ratioQ12(wb[2], wb[1]),
					 ratioQ12(wb[1], wb[0]), ratioQ12(wb[1], wb[2]) };
	}

	/* Live updates leave the startup gamma in place. */
	bool startup = lastParams_.empty();
	std::vector<uint8_t> colour = libcamera::camss::serializeIspParams(params, !!stockIfe_);
	if (colour.empty()) {
		LOG(IPACamss, Error) << "ISP parameters out of range";
		return 0;
	}

	/*
	 * The noise filter follows the analogue gain, lens shading the gain and
	 * the CCM temperature, a default one before the first estimate.
	 */
	unsigned int region = tuning_.abfRegion(gain_);
	std::optional<libcamera::camss::LscParams> lsc;
	if (lscActive_)
		lsc = tuning_.lscParams(ccmTemperature_ ? ccmTemperature_
							: kLscDefaultTemperature,
					gain_,
					decision_ ? decision_->lux
						  : luxIndex(exposureTime_, gain_));
	/* That of a frame not ready in time is the one before. */
	for (const StockFrame &stock : decisions_) {
		if (lsc && stock.shading && stock.decision.applySequence <= frame)
			lsc->gains = *stock.shading;
	}
	/* The driver starts with stock's running BF profile and the whole image. */
	if (startup) {
		bfWritten_.reset();
		window_ = {};
	}
	const bool windowChanged = window != window_;
	const bool bfChanged = bf_ && !(bfWritten_ && *bfWritten_ == *bf_);
	bool abfChanged = !stockIfe_ && tuning_.params.abf && (startup || region != abfRegion_);
	bool lscChanged = lsc && (startup || lsc->gains != lscGains_);
	if (!startup && colour == lastParams_ && !abfChanged && !lscChanged &&
	    !bfChanged && !windowChanged)
		return 0;

	if (abfChanged)
		params.abf = tuning_.abfParams(region);
	if (lscChanged)
		params.lsc = lsc;
	if (bfChanged)
		params.bf = bf_;
	/* Another zoom is not another scene. */
	if (windowChanged) {
		params.crop = window;
		afZoomFrames_ = kZoomFrames;
	}
	if (startup && !stockIfe_) {
		params.demux = tuning_.params.demux;
		params.linearization = tuning_.params.linearization;
		params.bls = tuning_.params.bls;
		params.gtm = tuning_.params.gtm;
	}

	std::vector<uint8_t> data =
		libcamera::camss::serializeIspParams(params, startup || stockIfe_);
	if (data.empty()) {
		LOG(IPACamss, Error) << "ISP parameters out of range";
		return 0;
	}
	Span<uint8_t> plane = it->second.planes()[0];
	if (plane.size() < data.size()) {
		LOG(IPACamss, Error) << "Parameters buffer too small";
		return 0;
	}

	memcpy(plane.data(), data.data(), data.size());
	lastParams_ = std::move(colour);
	bfWritten_ = bf_;
	window_ = window;
	abfRegion_ = region;
	if (lsc)
		lscGains_ = lsc->gains;

	return data.size();
}

/*
 * Set the white balance gains and colour correction of \a params, from the
 * AWB or the manual gains, and report them in \a metadata with the colour
 * temperature. Until the first grey-world estimate, keep the fixed phase 1
 * colour: unity gains and identity CCM.
 */
void IPACamss::colourParams(libcamera::camss::IspParams *params, ControlList *metadata)
{
	std::optional<RGB<double>> gains = awbAuto_ ? awbGains_ : manualGains_;
	if (gains) {
		params->wbGains = { gains->r(), gains->g(), gains->b() };

		/*
		 * The soft IPA's estimate, which keys the stock-derived CCMs,
		 * or stock's own.
		 */
		unsigned int temperature = estimateCCT(RGB<double>(1.0) / *gains);
		if (decision_ && awbAuto_)
			temperature = decision_->cct;
		metadata->set(controls::ColourTemperature, static_cast<int32_t>(temperature));

		if (!ccmTemperature_ ||
		    utils::abs_diff(temperature, ccmTemperature_) >= kCcmTemperatureStep) {
			ccmTemperature_ = temperature;
			if (ccms_)
				ccm_ = ccms_->getInterpolated(temperature);
		}
		if (ccms_)
			std::copy(ccm_->data().begin(), ccm_->data().end(),
				  params->ccm.begin());
	}

	metadata->set(controls::ColourGains,
		      { static_cast<float>(params->wbGains[0]),
			static_cast<float>(params->wbGains[2]) });

	/*
	 * Stock's IFE white balance also carries the AEC predictive gain, and
	 * the gain left over from the sensor's quantisation goes to the IFE.
	 * ponytail: stock applies the latter in demux, before the statistics
	 * tap; it is within a few percent of 1.
	 */
	if (decision_ && aeModes_.stock()) {
		double scale = std::clamp<double>(static_cast<double>(decision_->predictiveGain) *
						  decision_->ispGain, 1.0, 4.0);
		for (double &gain : params->wbGains)
			gain = std::min(gain * scale, kMaxColourGain);
	}
	std::array<float, 9> ccm;
	std::copy(params->ccm.begin(), params->ccm.end(), ccm.begin());
	metadata->set(controls::ColourCorrectionMatrix, Span<const float, 9>(ccm));
}

} /* namespace ipa::camss */

/*
 * External IPA module interface
 */
extern "C" {
const struct IPAModuleInfo ipaModuleInfo = {
	IPA_MODULE_API_VERSION,
	1,
	"camss",
	"camss",
};

IPAInterface *ipaCreate()
{
	return new ipa::camss::IPACamss();
}

} /* extern "C" */

} /* namespace libcamera */
