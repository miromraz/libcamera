/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Pipeline handler for the Qualcomm CAMSS Titan 170 inline ISP (VFE PIX)
 */

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <map>
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <stdio.h>
#include <string.h>
#include <string>
#include <time.h>
#include <vector>

#include <linux/media-bus-format.h>
#include <linux/media.h>
#include <linux/v4l2-controls.h>

#include <libcamera/base/file.h>
#include <libcamera/base/log.h>
#include <libcamera/base/timer.h>
#include <libcamera/base/utils.h>

#include <libcamera/camera.h>
#include <libcamera/color_space.h>
#include <libcamera/control_ids.h>
#include <libcamera/controls.h>
#include <libcamera/formats.h>
#include <libcamera/framebuffer.h>
#include <libcamera/geometry.h>
#include <libcamera/property_ids.h>
#include <libcamera/request.h>
#include <libcamera/stream.h>

#include <libcamera/ipa/camss_ipa_interface.h>
#include <libcamera/ipa/camss_ipa_proxy.h>
#include <libcamera/ipa/core_ipa_interface.h>

#include "libcamera/internal/bayer_format.h"
#include "libcamera/internal/camera.h"
#include "libcamera/internal/camera_lens.h"
#include "libcamera/internal/camera_sensor.h"
#include "libcamera/internal/camera_sensor_properties.h"
#include "libcamera/internal/delayed_controls.h"
#include "libcamera/internal/device_enumerator.h"
#include "libcamera/internal/dma_buf_allocator.h"
#include "libcamera/internal/framebuffer.h"
#include "libcamera/internal/ipa_manager.h"
#include "libcamera/internal/mapped_framebuffer.h"
#include "libcamera/internal/media_device.h"
#include "libcamera/internal/pipeline_handler.h"
#include "libcamera/internal/request.h"
#include "libcamera/internal/v4l2_subdevice.h"
#include "libcamera/internal/v4l2_videodevice.h"

#include "camss_af_region.h"
#include "camss_bps.h"
#include "camss_fd.h"
#include "camss_isp.h"
#include "camss_fixed_controls.h"
#include "camss_ipe.h"
#include "camss_gcam.h"
#include "camss_gyro.h"
#include "camss_raw_side.h"
#include "camss_stats_observer.h"
#include "camss_vblank.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(Camss)

using namespace std::literals::chrono_literals;

namespace {

/*
 * Titan 170 routes use the sensor profile's independent CSID/VFE pair. The
 * NV12 capture node is on the VFE PIX source pad and, with titan170_bhist=1,
 * the QCIS statistics and QCIP parameters nodes are on its statistics and
 * parameters pads (camss-vfe.h).
 */
constexpr unsigned int kVfePadSink = 0;
constexpr unsigned int kVfePadSource = 1;
constexpr unsigned int kVfePadParams = 2;
constexpr unsigned int kVfePadStats = 3;

/*
 * Raw streams take the sensor's largest mode through the same CSID RDI0 into
 * the paired VFE RDI0, whose node writes MIPI packed Bayer as received. That
 * line has no statistics or frame start events, and the PIX stream needs
 * another sensor mode, so a raw stream runs alone.
 */
constexpr unsigned int kRdiPadSink = 0;
constexpr unsigned int kRdiPadSource = 1;

/*
 * In hybrid focus mode the PIX stream with the IPA also captures the
 * sensor's phase-detect data on VFE RDI1, through CSID port 1 (pad 2), which
 * the CSID gives the second entry of the sensor's frame descriptor: the
 * imx363 sends PD on VC1. Its frames go to the IPA only.
 */
constexpr unsigned int kCsidPadPd = 2;
constexpr unsigned int kPdBufferCount = 4;

/*
 * Without titan170_params_live=1 the driver applies parameters at stream
 * start only. The option is read-only once the module is loaded.
 */
constexpr const char *kParamsLiveOption =
	"/sys/module/qcom_camss/parameters/titan170_params_live";

bool moduleEnabled(const char *path)
{
	File file(path);
	char value = 'N';
	return file.open(File::OpenModeFlag::ReadOnly) &&
	       file.read({ reinterpret_cast<uint8_t *>(&value), 1 }) == 1 && value == 'Y';
}

/*
 * The kernel copies each PIX frame into one of these MMAP buffers, and this
 * handler copies it into the request buffer, or the IPE reads it from there.
 * The PIX node does not import DMABUFs.
 */
constexpr unsigned int kInternalBufferCount = 5;
/* At 240 fps, for 66 ms and 50 ms. */
constexpr unsigned int kFastInternalBufferCount = 16;
constexpr unsigned int kFastBufferCount = 12;
/*
 * In us. The IPE takes 13.6 ms for a 2016x1136 frame at the clock the driver
 * picks (72 fps), so a stream that may run faster than this goes without it.
 */
constexpr int64_t kIpeMinFrameDuration = 16000;
constexpr unsigned int kBufferCount = 4;
/* A full mode RAW10 frame takes 20 MB. */
constexpr unsigned int kRawBufferCount = 2;

/*
 * A raw stream beside the PIX stream: RDI0 runs on the PIX stream's full
 * sensor mode into internal buffers, and each request gets the raw frame of
 * its PIX frame, so the PIX frame's metadata describes it. Both lines
 * complete at the end of the same sensor frame; a raw frame matches a PIX
 * frame that completed within the tolerance. A few raw frames wait for the
 * PIX frame of their request.
 *
 * Beside a scaled PIX stream, which runs as long as the viewfinder, RDI0 writes
 * into the request buffers instead: the copy takes most of a CPU at 30 fps. The
 * raw frames then lead, and PIX frames wait for them, see matchRaw().
 */
constexpr unsigned int kRawSideBufferCount = 5;
constexpr unsigned int kRawSideHeld = 2;
/* For the BPS: those held, one with each IPE job, and three for the line */
constexpr unsigned int kBpsRawBufferCount = kRawSideHeld + camss::kIpeQueueDepth + 3;
/* ponytail: fixed skew bound, under half a frame up to 60 fps; derive it from the frame duration for faster modes */
constexpr uint64_t kRawSideToleranceNs = 8000000;

/*
 * With the IPE colour stage, the IPE reads the PIX buffers in place and writes
 * the request buffers. One frame runs at a time, so that the colour matrix
 * set for it is the one the driver copies at its start; camss::kIpeQueueDepth
 * bounds the frames held for it.
 */
constexpr unsigned int kIpeOutputSlots = 8;
/*
 * Reserve one buffer for a focus measure outside the IPE queue and
 * one for the PIX node, even when the queue is full.
 */
static_assert(camss::kIpeQueueDepth + 2 <= kInternalBufferCount);

/* Statistics buffers; the IPA holds one while it processes it. */
constexpr unsigned int kStatsBufferCount = 4;

/* Parameter completions kept to label the frames each one applies to */
constexpr unsigned int kParamsHistory = 8;

/* Lens writes kept to label the frames each one applies to */
constexpr unsigned int kLensHistory = 8;

/*
 * Frames from writing a sensor control at frame start to the first frame it
 * affects. Direct RAW captures showed exposure and gain steps on the second
 * frame after the write (cameras/isp/WORK.md, sensor control timing), which
 * is not a SOF-calibrated delay. LIBCAMERA_CAMSS_SENSOR_DELAYS="exposure,gain"
 * overrides it.
 */
constexpr unsigned int kExposureDelay = 2;
constexpr unsigned int kGainDelay = 2;

/*
 * Full range BT.601 YCbCr of camera native RGB (identity colour correction)
 * through the stock tone curve. That curve is display referred but no
 * standard transfer function; sRGB is the nearest one libcamera can express.
 */
constexpr ColorSpace kPixColorSpace{
	ColorSpace::Primaries::Raw,
	ColorSpace::TransferFunction::Srgb,
	ColorSpace::YcbcrEncoding::Rec601,
	ColorSpace::Range::Full,
};

/* The only data link from \a source to \a sink, or nullptr */
MediaLink *findLink(const MediaEntity *source, const MediaEntity *sink)
{
	MediaLink *found = nullptr;

	for (const MediaPad *pad : source->pads()) {
		if (!(pad->flags() & MEDIA_PAD_FL_SOURCE))
			continue;

		for (MediaLink *link : pad->links()) {
			if (link->sink()->entity() != sink)
				continue;
			if (found)
				return nullptr;
			found = link;
		}
	}

	return found;
}

/* Sensors and optional muxes have one outgoing data link on this board. */
MediaLink *uniqueSourceLink(const MediaEntity *entity)
{
	MediaLink *found = nullptr;
	for (const MediaPad *pad : entity->pads()) {
		if (!(pad->flags() & MEDIA_PAD_FL_SOURCE))
			continue;
		for (MediaLink *link : pad->links()) {
			if (found)
				return nullptr;
			found = link;
		}
	}
	return found;
}

struct SensorRoute {
	std::vector<MediaLink *> links;
	MediaEntity *csiphy;
	MediaEntity *mux;
};

std::optional<SensorRoute> findSensorRoute(MediaEntity *sensor,
					 MediaEntity *csid, MediaEntity *vfe)
{
	MediaLink *sensorLink = uniqueSourceLink(sensor);
	if (!sensorLink)
		return std::nullopt;
	SensorRoute route{ { sensorLink }, sensorLink->sink()->entity(), nullptr };
	if (route.csiphy->function() == MEDIA_ENT_F_VID_MUX) {
		route.mux = route.csiphy;
		MediaLink *output = uniqueSourceLink(route.mux);
		if (!output)
			return std::nullopt;
		route.links.push_back(output);
		route.csiphy = output->sink()->entity();
		if (route.csiphy->function() == MEDIA_ENT_F_VID_MUX)
			return std::nullopt;
	}
	route.links.push_back(findLink(route.csiphy, csid));
	route.links.push_back(findLink(csid, vfe));
	if (std::find(route.links.begin(), route.links.end(), nullptr) != route.links.end() ||
	    route.links.back()->sink()->index() != kVfePadSink)
		return std::nullopt;
	return route;
}

/* The only link on \a pad, or nullptr */
MediaLink *padLink(const MediaPad *pad)
{
	return pad->links().size() == 1 ? pad->links()[0] : nullptr;
}

} /* namespace */

class CamssCameraData : public Camera::Private
{
public:
	CamssCameraData(PipelineHandler *pipe)
		: Camera::Private(pipe),
		  dmaHeap_(DmaBufAllocator::DmaBufAllocatorFlag::CmaHeap |
			   DmaBufAllocator::DmaBufAllocatorFlag::SystemHeap |
			   DmaBufAllocator::DmaBufAllocatorFlag::UDmaBuf)
	{
	}

	int init(MediaDevice *media, MediaEntity *sensor,
		 const camss::SensorProfile &profile);
	void initRaw(MediaDevice *media);
	int setupRoute();
	int setupPixVideo(unsigned int size);
	int setupRdi(const V4L2SubdeviceFormat &format, unsigned int stride);
	void initPd(MediaDevice *media);
	int setupPd();
	void pdBufferReady(FrameBuffer *buffer);
	void updateControlInfo();
	int applyControls(const ControlList &controls, ControlList *queued = nullptr);
	bool fixedTiming() const
	{
		return !ipa_ && camss::FixedControls::supportsSensor(sensor_->model());
	}
	int startFixedControls();
	int startSensorControls();
	void fixedFrameStarted(uint32_t sequence);
	camss::FixedControls fixedControls_;
	uint64_t fixedFramePeriod_ = 0;
	int allocateStream(const ControlList *controls);
	int startStatistics();
	void releaseStream();
	void cancelPendingRequests();

	void imageBufferReady(FrameBuffer *buffer);
	void paramsBufferReady(FrameBuffer *buffer);
	void statsBufferReady(FrameBuffer *buffer);
	void startFocus(FrameBuffer *buffer);
	void focusMeasured(uint32_t sequence, FrameBuffer *buffer, double measure);
	void focusRequest(FrameBuffer *buffer, Request *request);
	void requeueImage(FrameBuffer *buffer);
	PixelFormat rawFormat(Transform transform) const;
	/* The capture node of the configured stream */
	V4L2VideoDevice *capture() const { return raw_ ? rawVideo_.get() : video_.get(); }

	std::unique_ptr<CameraSensor> sensor_;
	camss::SensorGainModel gainModel_ = camss::SensorGainModel::Linear32;
	bool fixedDiagnostic_ = false;
	bool rawProfile_ = true;
	unsigned int ife_ = 0;
	unsigned int sensorCode_ = 0;
	std::unique_ptr<V4L2Subdevice> csiphy_;
	std::unique_ptr<V4L2Subdevice> mux_;
	std::unique_ptr<V4L2Subdevice> csid_;
	std::unique_ptr<V4L2Subdevice> vfe_;
	std::unique_ptr<V4L2VideoDevice> video_;
	std::unique_ptr<V4L2VideoDevice> params_;
	/* AE/AWB from statistics, or nullptr for the fixed phase 1 path */
	std::unique_ptr<V4L2VideoDevice> stats_;
	std::unique_ptr<ipa::camss::IPAProxyCamss> ipa_;
	ControlInfoMap ipaControls_;
	std::unique_ptr<DelayedControls> delayedCtrls_;
	bool paramsLive_ = false;
	/* Sensor, optional video mux, CSIPHY, CSID, VFE PIX */
	std::vector<MediaLink *> links_;
	std::vector<camss::PixMode> modes_;
	Stream stream_;

	/* The raw route, as links_ but CSID to VFE RDI0, or none */
	std::unique_ptr<V4L2Subdevice> rdi_;
	std::unique_ptr<V4L2VideoDevice> rawVideo_;
	std::vector<MediaLink *> rawLinks_;
	Size rawSize_;

	/* The raw stream beside the PIX one, configured with rawSide_ */
	struct RawWait {
		Request *request;
		uint32_t sequence;
		uint64_t timestamp;
	};
	Stream rawStream_;
	bool rawSide_ = false;
	unsigned int rawStride_ = 0;
	std::vector<std::unique_ptr<FrameBuffer>> rawBuffers_;
	/* Raw frames waiting for their PIX frame, and requests for their raw frame */
	std::deque<FrameBuffer *> rawReady_;
	std::deque<RawWait> rawWaits_;
	void rawBufferReady(FrameBuffer *buffer);
	void bindRaw(Request *request, uint32_t sequence, uint64_t timestamp);
	void finishRaw(std::deque<RawWait>::iterator wait, FrameBuffer *raw);
	void endRawWait(std::deque<RawWait>::iterator wait, FrameMetadata::Status status);
	void requeueRaw(FrameBuffer *raw);
	FrameBuffer *takeRaw(uint64_t timestamp);

	/* RDI0 writes the request buffers; the completed ones, by request */
	struct RawDone {
		Request *request;
		uint64_t timestamp;
		bool valid;
	};
	bool rawImport_ = false;
	camss::RawQueueGuard rawGuard_;
	std::deque<RawDone> rawDone_;
	std::deque<FrameBuffer *> pixReady_;
	int queueRaw(Request *request);
	void matchRaw();
	void deliverImage(FrameBuffer *buffer);

	/* The phase-detect route and node, or none; active for this start */
	MediaLink *pdLink_ = nullptr;
	std::unique_ptr<V4L2Subdevice> pdRdi_;
	std::unique_ptr<V4L2VideoDevice> pdVideo_;
	std::vector<std::unique_ptr<FrameBuffer>> pdBuffers_;
	unsigned int pdStride_ = 0;
	bool pdActive_ = false;

	/* Configuration, a raw one with the full sensor mode in mode_ */
	bool raw_ = false;
	PixelFormat rawFormat_;
	/* A raw stream ignored request IPA controls, logged once per start */
	bool rawControlsIgnored_ = false;
	bool digitalGainUnity_ = false;
	camss::PixMode mode_;
	Transform transform_ = Transform::Identity;
	unsigned int stride_ = 0;
	utils::Duration lineDuration_;

	/* Streaming */
	std::vector<std::unique_ptr<FrameBuffer>> imageBuffers_;
	std::map<const FrameBuffer *, std::unique_ptr<MappedFrameBuffer>> imageMaps_;
	std::vector<std::unique_ptr<FrameBuffer>> paramsBuffers_;
	std::vector<std::unique_ptr<FrameBuffer>> statsBuffers_;
	camss::StatsObserver statsObserver_;
	std::map<const FrameBuffer *, std::unique_ptr<MappedFrameBuffer>> statsObserverMaps_;
	std::deque<Request *> pendingRequests_;
	bool running_ = false;
	bool failed_ = false;

	/*
	 * The single parameters buffer is busy from the IPA fill until its
	 * completion names the first frame using it. Completed metadata is kept
	 * per effective sequence.
	 */
	bool paramsBusy_ = false;
	bool paramsQueued_ = false;
	bool paramsUpdates_ = false;
	ControlList paramsMetadata_;
	/* The first frame the queued parameters may be in */
	uint32_t paramsFrame_ = 0;
	bool paramsLate(uint32_t sequence);
	FrameBuffer *lateStats_ = nullptr;
	void processStats(FrameBuffer *buffer);
	std::deque<std::pair<uint32_t, ControlList>> appliedParams_;
	const ControlList &appliedParams(uint32_t sequence) const;
	/* IPA metadata by statistics frame (metadataReady()) */
	std::deque<std::pair<uint32_t, ControlList>> statsMetadata_;
	/* Ends a statistics wait that no further event would (awaitGcam()) */
	Timer gcamTimer_;
	/* Drain only after a failing callback has unwound its job references. */
	Timer ipeDrain_;
	std::optional<uint32_t> gcamExpired_;
	void gcamWaitExpired();
	std::optional<uint32_t> lastStatsSequence_;
	/* Its completion, and the time per frame, in ns */
	uint64_t lastStatsTime_ = 0;
	uint64_t framePeriod_ = 0;
	uint32_t latestPix_ = 0;
	/* AE/AWB modes as of the latest queued request, reported per request */
	bool exposureAuto_ = true;
	bool gainAuto_ = true;
	bool awbAuto_ = true;
	/* The viewfinder shows the tones of the photo, by the statistics of the frame */
	bool liveTone_ = false;
	void reportModes(const ControlList &controls, ControlList *metadata);
	/* Coalesced IPA sensor controls, pushed at the next frame start */
	std::optional<ControlList> sensorControls_;
	std::optional<double> pendingDigital_;
	std::map<uint32_t, double> digitalSchedule_;
	uint32_t nextFrame_ = 0;
	double scheduledDigital_ = 0;
	/* Holds a shorter VBLANK back one push, see frameStarted() */
	camss::VblankHold vblankHold_;

	/*
	 * Autofocus, with a focus lens and the IPA: the latest IPA state, the
	 * lens code to write at the next frame start and the frame starts the
	 * lens codes were written at.
	 */
	bool afEnabled_ = false;
	camss::Gyro gyro_;
	bool afBaf_ = false;
	camss::AfRegion afRegion_;
	/* What the IPA measures of it, in the PIX output, empty for all */
	Rectangle afWindow_;
	/* The driver's statistics measure the window, if there are any */
	bool afMeasured_ = true;
	bool bafAvailable_ = false;
	/* The driver changes their filter while streaming. */
	bool bafLive_ = false;
	bool bafWindowLive_ = false;
	bool forcePd_ = false;
	Rectangle faceCrop_;
	bool detectFaces_ = false;
	std::unique_ptr<camss::FaceDetector> faceDetector_;
	int32_t afMode_ = controls::AfModeContinuous;
	bool afPaused_ = false;
	int32_t afState_ = controls::AfStateIdle;
	struct Lens {
		int32_t code;
		float position; /* the same place in dioptres, NAN if unknown */
	};
	std::optional<Lens> pendingLens_;
	/* With the time of the write in frames, from the start of frame 0 */
	std::deque<std::pair<double, Lens>> lensHistory_;
	const std::pair<double, Lens> *lensAt(uint32_t sequence) const;
	void writeLens();
	uint64_t frameStartTime_ = 0;
	/*
	 * PIX frames whose focus measure runs on the worker thread: the
	 * buffer returns to the PIX node, and the request completes, after it.
	 */
	struct FocusWait {
		uint32_t sequence;
		std::optional<std::pair<int32_t, double>> lens;
		Request *request;
		bool requeue;
	};
	std::map<FrameBuffer *, FocusWait> focusWaits_;
	std::unique_ptr<camss::FocusWorker> focusWorker_;

	/*
	 * Requests whose image completed while a parameters buffer was queued.
	 * Its completion may name their frames, and the poll loop may service
	 * the image node first, so they wait for it.
	 */
	std::deque<std::pair<Request *, uint32_t>> heldRequests_;
	void completeHeldRequests();

	/*
	 * The IPE colour stage, with a qcom-icp-ipe node and an IPE tuning
	 * file, active for the configurations the IPE takes. Its jobs wait in
	 * order, the front one running when ipeBusy_.
	 */
	struct IpeJob {
		FrameBuffer *input;
		Request *request;
		FrameBuffer *output;
		uint32_t sequence;
		uint64_t timestamp;
		/* The raw frame for the BPS, or it may still come */
		FrameBuffer *raw = nullptr;
		bool rawDue = false;
	};
	std::unique_ptr<camss::Ipe> ipe_;
	camss::IpeTuning ipeTuning_;
	/* Per processed size and role, unless the environment names one tuning file */
	bool ipeTuningFixed_ = false;
	std::map<std::pair<Size, bool>, std::optional<camss::IpeTuning>> ipeSizeTunings_;
	std::map<Size, std::optional<camss::IpeTuning>> ipeVideoTunings_;
	const camss::IpeTuning &ipeTuning(const camss::PixMode &mode, bool still);
	const camss::IpeTuning *ipeVideoTuning();
	int configureIpe(const camss::IpeTuning &tuning, bool still);
	static void ipeTuningOptions(camss::IpeTuning *tuning);
	/* The configuration can use the IPE; ipeActive_ is this capture's choice. */
	bool ipeConfigured_ = false;
	bool ipeActive_ = false;
	ipa::camss::IPAConfigInfo ipaConfig_;
	bool ipeBusy_ = false;
	std::deque<IpeJob> ipeJobs_;
	/* The matrix each request's frame ran with, reported over the parameters' */
	std::map<const Request *, std::array<float, 9>> ipeCcms_;
	void initIpe();
	void ipeRun();
	void ipeInputDone(FrameBuffer *buffer);
	void ipeOutputDone(FrameBuffer *buffer);
	void ipeFinish(IpeJob &job, FrameMetadata::Status status);
	void ipeStop();
	void ipeStalled();

	/*
	 * The still stage in front of the IPE, with a qcom-icp-bps node and the
	 * tables of the sensor: it makes the image from the raw frame of the
	 * side stream, which then has no user. The PIX image is the fallback.
	 */
	std::unique_ptr<camss::Bps> bps_;
	bool bpsActive_ = false;
	bool bpsRun(FrameBuffer *raw, uint32_t sequence, const ControlList &params, double gain);
	void bpsInputDone(FrameBuffer *buffer);
	void bpsImageDone(bool success);

	DmaBufAllocator dmaHeap_;

private:
	int initIpa();
	int fillParams(FrameBuffer *buffer);
	void queueParams();
	void paramsFilled(uint32_t bufferId, uint32_t bytesused,
			  const ControlList &metadata);
	void statsProcessed(uint32_t bufferId);
	void metadataReady(uint32_t frame, const ControlList &metadata);
	void pdProcessed(uint32_t bufferId);
	void setSensorControls(const ControlList &sensorControls, double digital, bool changed);
	void focusUpdated(int32_t afState, int32_t lensCode, float lensPosition,
			  const Rectangle &window, bool measured);
	void frameStarted(uint32_t sequence);
	void addMetadata(uint32_t sequence, ControlList *metadata);
	int copyFrame(const FrameBuffer *source, FrameBuffer *output);
	int propagateFormat(V4L2Subdevice *subdev, unsigned int sourcePad,
			    V4L2SubdeviceFormat *format, unsigned int sinkPad = 0);
	void fail();
	void captureStalled();
};

class CamssCameraConfiguration : public CameraConfiguration
{
public:
	CamssCameraConfiguration(CamssCameraData *data)
		: data_(data)
	{
	}

	Status validate() override;

	const camss::PixMode &mode() const { return mode_; }
	bool raw() const { return raw_; }
	/* A raw stream beside the PIX one, at index 1 - pixIndex() */
	bool rawSide() const { return rawSide_; }
	unsigned int pixIndex() const { return pixIndex_; }
	Transform combinedTransform() const { return combinedTransform_; }

	/* The processed stream was generated for StreamRole::StillCapture */
	bool still = false;

private:
	const CamssCameraData *data_;
	camss::PixMode mode_;
	bool raw_ = false;
	bool rawSide_ = false;
	unsigned int pixIndex_ = 0;
	Transform combinedTransform_ = Transform::Identity;
};

class PipelineHandlerCamss : public PipelineHandler
{
public:
	PipelineHandlerCamss(CameraManager *manager)
		: PipelineHandler(manager, kInternalBufferCount)
	{
	}

	std::unique_ptr<CameraConfiguration>
	generateConfiguration(Camera *camera, Span<const StreamRole> roles) override;
	int configure(Camera *camera, CameraConfiguration *config) override;

	int exportFrameBuffers(Camera *camera, Stream *stream,
			       std::vector<std::unique_ptr<FrameBuffer>> *buffers) override;

	int start(Camera *camera, const ControlList *controls) override;

	bool match(DeviceEnumerator *enumerator) override;

protected:
	int queueRequestDevice(Camera *camera, Request *request) override;
	void stopDevice(Camera *camera) override;

	bool acquireDevice(Camera *camera) override;
	void releaseDevice(Camera *camera) override;

private:
	CamssCameraData *cameraData(Camera *camera)
	{
		return static_cast<CamssCameraData *>(camera->_d());
	}
};

CameraConfiguration::Status CamssCameraConfiguration::validate()
{
	Status status = Valid;

	if (config_.empty())
		return Invalid;

	Orientation requestedOrientation = orientation;
	combinedTransform_ = data_->sensor_->computeTransform(&orientation);
	if (orientation != requestedOrientation)
		status = Adjusted;

	auto bayer = [](const StreamConfiguration &cfg) {
		return BayerFormat::fromPixelFormat(cfg.pixelFormat).isValid();
	};

	if (config_.size() > 2) {
		config_.resize(2);
		status = Adjusted;
	}

	/*
	 * Two streams are the PIX stream and a raw one beside it, with the
	 * IPA, whose metadata of the PIX frame also describes the raw frame.
	 */
	rawSide_ = config_.size() == 2 && data_->rawVideo_ && data_->ipa_ &&
		   bayer(config_[0]) != bayer(config_[1]);
	pixIndex_ = rawSide_ && bayer(config_[0]) ? 1 : 0;
	if (config_.size() > 1 && !rawSide_) {
		config_.resize(1);
		status = Adjusted;
	}

	auto adjustRaw = [&](StreamConfiguration &cfg, unsigned int bufferCount) {
		PixelFormat format = data_->rawFormat(combinedTransform_);
		if (cfg.pixelFormat != format) {
			cfg.pixelFormat = format;
			status = Adjusted;
		}

		if (cfg.size != data_->rawSize_) {
			LOG(Camss, Debug)
				<< "Adjusting raw size from " << cfg.size
				<< " to " << data_->rawSize_;
			cfg.size = data_->rawSize_;
			status = Adjusted;
		}

		if (cfg.colorSpace != ColorSpace::Raw) {
			if (cfg.colorSpace)
				status = Adjusted;
			cfg.colorSpace = ColorSpace::Raw;
		}

		if (!cfg.bufferCount) {
			cfg.bufferCount = bufferCount;
			status = Adjusted;
		}

		unsigned int bits = BayerFormat::fromPixelFormat(format).bitDepth;
		cfg.stride = camss::rawStride(cfg.size.width, bits);
		cfg.frameSize = cfg.stride * cfg.size.height;
	};

	/* The side stream keeps as many requests in flight as the PIX one. */
	if (rawSide_)
		adjustRaw(config_[1 - pixIndex_], kBufferCount);

	StreamConfiguration &cfg = config_[pixIndex_];

	/* A Bayer format alone selects the raw route, if there is one. */
	raw_ = !rawSide_ && data_->rawVideo_ && bayer(cfg);
	if (raw_) {
		adjustRaw(cfg, kRawBufferCount);
		return status;
	}

	if (cfg.pixelFormat != formats::NV12) {
		cfg.pixelFormat = formats::NV12;
		status = Adjusted;
	}
	const bool padded = camss::pixPadded(cfg.size, cfg.stride);

	/*
	 * Beside a raw stream, PIX takes the raw stream's full sensor mode, and
	 * may scale it down.
	 */
	if (rawSide_) {
		auto full = std::find_if(data_->modes_.begin(), data_->modes_.end(),
					 [&](const camss::PixMode &mode) {
						 return mode.sensorSize == data_->rawSize_;
					 });
		if (full == data_->modes_.end())
			return Invalid;
		mode_ = camss::sidePixMode(data_->modes_, *full, cfg.size);
	} else {
		mode_ = *camss::selectPixMode(data_->modes_, cfg.size);
	}
	if (cfg.size != mode_.outputSize) {
		LOG(Camss, Debug)
			<< "Adjusting size from " << cfg.size
			<< " to " << mode_.outputSize;
		cfg.size = mode_.outputSize;
		status = Adjusted;
	}

	if (cfg.colorSpace != kPixColorSpace) {
		if (cfg.colorSpace)
			status = Adjusted;
		cfg.colorSpace = kPixColorSpace;
	}

	if (!cfg.bufferCount) {
		cfg.bufferCount = kBufferCount;
		status = Adjusted;
	}
	if (mode_.fast)
		cfg.bufferCount = std::max(cfg.bufferCount, kFastBufferCount);

	cfg.stride = camss::pixStride(cfg.size.width, padded);
	cfg.frameSize = cfg.stride * cfg.size.height * 3 / 2;

	return status;
}

int CamssCameraData::init(MediaDevice *media, MediaEntity *sensor,
			  const camss::SensorProfile &profile)
{
	ife_ = profile.ife;
	gainModel_ = profile.gainModel;
	fixedDiagnostic_ = profile.fixedDiagnostic;
	rawProfile_ = profile.raw;

	MediaEntity *vfe = media->getEntityByName(camss::vfePixEntityName(ife_));
	MediaEntity *csid = media->getEntityByName(camss::csidEntityName(ife_));
	if (!vfe || !csid || vfe->pads().size() <= kVfePadSource)
		return -ENODEV;

	if (fixedDiagnostic_) {
		/* The AWB grid and current IPA tuning are main-camera-specific. */
		if (vfe->pads().size() > kVfePadParams) {
			LOG(Camss, Error) << "Experimental fixed PIX needs titan170_bhist=0"
					 << " and titan170_awbbg=0 (no statistics/parameters node)";
			return -ENOTSUP;
		}
		LOG(Camss, Warning) << "Experimental " << sensor->name()
				   << " fixed NV12: no IPA or calibrated tuning";
	}

	auto route = findSensorRoute(sensor, csid, vfe);
	if (!route) {
		LOG(Camss, Error) << "Unexpected PIX route for " << sensor->name();
		return -ENODEV;
	}
	links_ = route->links;

	/* The PIX capture node exists with titan170_pix=1 only. */
	MediaLink *link = padLink(vfe->pads()[kVfePadSource]);
	if (!link)
		return -ENODEV;

	video_ = std::make_unique<V4L2VideoDevice>(link->sink()->entity());
	int ret = video_->open();
	if (ret)
		return ret;
	bool nv12 = video_->toV4L2PixelFormat(formats::NV12).isValid();
	/* Keep the node closed while idle so CAMSS can runtime suspend. */
	video_->close();
	if (!nv12) {
		LOG(Camss, Info)
			<< video_->deviceNode()
			<< " has no NV12 output, PIX path disabled";
		return -ENODEV;
	}
	video_->bufferReady.connect(this, &CamssCameraData::imageBufferReady);
	video_->dequeueTimeout.connect(this, &CamssCameraData::captureStalled);

	if (vfe->pads().size() > kVfePadParams) {
		link = padLink(vfe->pads()[kVfePadParams]);
		if (!link)
			return -ENODEV;
		params_ = std::make_unique<V4L2VideoDevice>(link->source()->entity());
		params_->bufferReady.connect(this, &CamssCameraData::paramsBufferReady);
	} else {
		LOG(Camss, Warning)
			<< "No ISP parameters node, using the"
			<< " driver's linear gamma";
	}

	/* Statistics are optional; startup parameters also work without BHIST. */
	if (params_ && vfe->pads().size() > kVfePadStats) {
		link = padLink(vfe->pads()[kVfePadStats]);
		if (link)
			stats_ = std::make_unique<V4L2VideoDevice>(link->sink()->entity());
	}
	LOG(Camss, Debug) << sensor->name() << " PIX nodes: capture "
			  << video_->deviceNode() << ", params "
			  << (params_ ? params_->deviceNode() : "none") << ", stats "
			  << (stats_ ? stats_->deviceNode() : "none");

	if (route->mux) {
		mux_ = std::make_unique<V4L2Subdevice>(route->mux);
		ret = mux_->open();
		if (ret)
			return ret;
	}
	csiphy_ = std::make_unique<V4L2Subdevice>(route->csiphy);
	csid_ = std::make_unique<V4L2Subdevice>(csid);
	vfe_ = std::make_unique<V4L2Subdevice>(vfe);
	for (V4L2Subdevice *subdev : { csiphy_.get(), csid_.get(), vfe_.get() }) {
		ret = subdev->open();
		if (ret)
			return ret;
	}

	sensor_ = CameraSensorFactoryBase::create(sensor);
	if (!sensor_)
		return -ENODEV;

	const auto &sensorControls = sensor_->controls();
	auto gain = sensorControls.find(V4L2_CID_ANALOGUE_GAIN);
	if (gain == sensorControls.end() ||
	    !camss::sensorGainRangeValid(gainModel_, gain->second.min().get<int32_t>(),
					gain->second.max().get<int32_t>())) {
		LOG(Camss, Error) << "Unsupported sensor analogue-gain range; IMX363 requires codes 0..448";
		return -EINVAL;
	}

	/* Pick the first sensor bus format that the PIX sink decodes. */
	V4L2Subdevice::Formats sinkFormats = vfe_->formats(kVfePadSink);
	for (unsigned int code : sensor_->mbusCodes()) {
		auto it = sinkFormats.find(code);
		if (it == sinkFormats.end() || it->second.empty())
			continue;

		sensorCode_ = code;
		modes_ = camss::pixModes(sensor_->sizes(code), it->second.back().max);
		break;
	}
	if (modes_.empty()) {
		LOG(Camss, Error) << "No sensor mode fits the PIX path";
		return -ENODEV;
	}

	camss::addWideMode(modes_);

	/* Only for a program that asks: others would take it for a small viewfinder. */
	const char *hfr = utils::secure_getenv("LIBCAMERA_CAMSS_HFR");
	auto linkFreq = sensorControls.find(V4L2_CID_LINK_FREQ);
	if (hfr && !strcmp(hfr, "1") && linkFreq != sensorControls.end() &&
	    linkFreq->second.values().size() > 1)
		camss::addFastMode(modes_);

	/* Fixed routes and unqualified profiles are NV12 only until their RAW paths are qualified. */
	if (!fixedDiagnostic_ && rawProfile_)
		initRaw(media);

	if (!dmaHeap_.isValid())
		LOG(Camss, Warning) << "No DMA heap, only imported buffers work";

	if (stats_ && initIpa()) {
		LOG(Camss, Warning) << "No AE/AWB IPA, using fixed ISP parameters";
		stats_.reset();
		delayedCtrls_.reset();
		ipa_.reset();
	}

	if (ipa_)
		initIpe();
	if (ipa_)
		initPd(media);

	if (fixedTiming()) {
		if (!vfe_->supportsFrameStartEvent())
			return -ENOTSUP;
		vfe_->frameStart.connect(this, &CamssCameraData::fixedFrameStarted);
	}

	properties_ = sensor_->properties();
	updateControlInfo();

	return 0;
}

/*
 * Find the raw route: the PIX route's sensor and CSIPHY links, then CSID to
 * VFE RDI0 and its capture node, for the largest sensor mode. Without it only
 * the PIX stream is offered.
 */
void CamssCameraData::initRaw(MediaDevice *media)
{
	MediaEntity *rdi = media->getEntityByName(camss::vfeRdiEntityName(ife_));
	if (!rdi || rdi->pads().size() <= kRdiPadSource)
		return;

	MediaLink *link = findLink(csid_->entity(), rdi);
	MediaLink *output = padLink(rdi->pads()[kRdiPadSource]);
	if (!link || link->sink()->index() != kRdiPadSink || !output)
		return;

	auto video = std::make_unique<V4L2VideoDevice>(output->sink()->entity());
	auto subdev = std::make_unique<V4L2Subdevice>(rdi);
	if (video->open() || subdev->open())
		return;
	bool packed = video->toV4L2PixelFormat(rawFormat(Transform::Identity)).isValid();
	/* As the PIX node, closed while idle. */
	video->close();
	if (!packed) {
		LOG(Camss, Info)
			<< video->deviceNode() << " has no packed Bayer output, no raw stream";
		return;
	}

	std::vector<Size> sizes = sensor_->sizes(sensorCode_);
	rawSize_ = *std::max_element(sizes.begin(), sizes.end());
	rawLinks_ = links_;
	rawLinks_.back() = link;
	rdi_ = std::move(subdev);
	rawVideo_ = std::move(video);
	rawVideo_->bufferReady.connect(this, &CamssCameraData::rawBufferReady);
	rawVideo_->dequeueTimeout.connect(this, &CamssCameraData::captureStalled);
}

/* Find the phase-detect route, CSID port 1 to VFE RDI1 and its node. */
void CamssCameraData::initPd(MediaDevice *media)
{
	const char *enable = utils::secure_getenv("LIBCAMERA_CAMSS_PDAF");
	forcePd_ = enable && !strcmp(enable, "1");
	if (enable && !forcePd_)
		return;

	/*
	 * Only the imx363 driver describes a PD stream: without a frame
	 * descriptor CSID port 1 carries the image again.
	 */
	if (sensor_->model() != "imx363")
		return;
	bafAvailable_ = moduleEnabled("/sys/module/qcom_camss/parameters/titan170_baf") &&
			moduleEnabled("/sys/module/qcom_camss/parameters/titan170_bhist");
	bafLive_ = moduleEnabled("/sys/module/qcom_camss/parameters/titan170_baf_live") &&
		   moduleEnabled(kParamsLiveOption);
	bafWindowLive_ = bafLive_ &&
			 moduleEnabled("/sys/module/qcom_camss/parameters/titan170_baf_window");
	if (!forcePd_ && !bafAvailable_)
		return;

	MediaEntity *rdi = media->getEntityByName("msm_vfe" + std::to_string(ife_) + "_rdi1");
	MediaLink *link = rdi ? findLink(csid_->entity(), rdi) : nullptr;
	MediaLink *output = rdi && rdi->pads().size() > kRdiPadSource
				    ? padLink(rdi->pads()[kRdiPadSource]) : nullptr;
	if (!link || link->source()->index() != kCsidPadPd ||
	    link->sink()->index() != kRdiPadSink || !output) {
		LOG(Camss, Warning) << "No phase-detect route";
		return;
	}

	auto video = std::make_unique<V4L2VideoDevice>(output->sink()->entity());
	auto subdev = std::make_unique<V4L2Subdevice>(rdi);
	if (video->open() || subdev->open())
		return;
	bool packed = video->toV4L2PixelFormat(rawFormat(Transform::Identity)).isValid();
	/* Opened at each start, as it runs only with the PIX stream. */
	video->close();
	if (!packed)
		return;

	pdLink_ = link;
	pdRdi_ = std::move(subdev);
	pdVideo_ = std::move(video);
	pdVideo_->bufferReady.connect(this, &CamssCameraData::pdBufferReady);
	LOG(Camss, Info) << sensor_->model() << " phase-detect data on "
			 << pdVideo_->deviceNode();
}

/* The packed Bayer format of the sensor's code, with the given flips */
PixelFormat CamssCameraData::rawFormat(Transform transform) const
{
	BayerFormat format = BayerFormat::fromMbusCode(sensorCode_);
	format.order = sensor_->bayerOrder(transform);
	format.packing = BayerFormat::Packing::CSI2;

	return format.toPixelFormat();
}

/*
 * Create the AE/AWB IPA. Its sensor controls are written at frame start
 * events, so the frame they apply to is known.
 */
int CamssCameraData::initIpa()
{
	if (!vfe_->supportsFrameStartEvent()) {
		LOG(Camss, Warning) << vfe_->entity()->name() << " has no frame start events";
		return -ENOTSUP;
	}

	ipa_ = pipe()->createIPA<ipa::camss::IPAProxyCamss>(1, 1);
	if (!ipa_)
		return -ENOENT;

	ipa::camss::IPAConfigInfo config;
	int ret = sensor_->sensorInfo(&config.sensorInfo);
	if (ret)
		return ret;
	config.useBaf = false;
	config.liveBaf = false;
	config.liveHistogram = false;
	config.liveBafWindow = false;
	config.requirePdafCalibration = false;
	config.sensorControls = sensor_->controls();
	if (config.sensorControls.count(V4L2_CID_VBLANK)) {
		const std::array<uint32_t, 1> id{ V4L2_CID_VBLANK };
		ControlList current = sensor_->getControls(id);
		if (current.contains(V4L2_CID_VBLANK))
			config.sensorControls = camss::atDefaultVblank(
				sensor_->controls(), current.get(V4L2_CID_VBLANK).get<int32_t>());
	}
	if (sensor_->focusLens())
		config.lensControls = sensor_->focusLens()->controls();

	std::string tuning = ipa_->configurationFile(sensor_->model() + ".yaml");
	ret = ipa_->init({ tuning, sensor_->model() }, config, &ipaControls_);
	if (ret)
		return ret;

	ipa_->setSensorControls.connect(this, &CamssCameraData::setSensorControls);
	ipa_->statsProcessed.connect(this, &CamssCameraData::statsProcessed);
	ipa_->metadataReady.connect(this, &CamssCameraData::metadataReady);
	ipa_->pdProcessed.connect(this, &CamssCameraData::pdProcessed);
	ipa_->paramsFilled.connect(this, &CamssCameraData::paramsFilled);
	ipa_->focusUpdated.connect(this, &CamssCameraData::focusUpdated);

	unsigned int exposureDelay = kExposureDelay;
	unsigned int gainDelay = kGainDelay;
	const char *delays = utils::secure_getenv("LIBCAMERA_CAMSS_SENSOR_DELAYS");
	if (delays && (sscanf(delays, "%u,%u", &exposureDelay, &gainDelay) != 2 ||
		       exposureDelay > 4 || gainDelay > 4)) {
		LOG(Camss, Error) << "Invalid LIBCAMERA_CAMSS_SENSOR_DELAYS " << delays;
		return -EINVAL;
	}
	LOG(Camss, Info)
		<< "Sensor delays: exposure " << exposureDelay
		<< ", gain " << gainDelay << " frames";

	/*
	 * The IPA lengthens the frame for long exposures. A new frame length
	 * takes effect a frame after an exposure written with it: on hardware
	 * (IMX363 and IMX355) a shorter frame showed one frame late, a longer
	 * exposure stretched the frame before it. VBLANK therefore goes one
	 * frame ahead of the exposure, as libcamera has it for the IMX477,
	 * IMX519 and IMX708 (camera_sensor_properties.cpp), and is written
	 * first, as the sensor bounds the exposure by the frame length.
	 */
	std::unordered_map<uint32_t, DelayedControls::ControlParams> delayParams{
		{ V4L2_CID_EXPOSURE, { exposureDelay, false } },
		{ V4L2_CID_ANALOGUE_GAIN, { gainDelay, false } },
	};
	if (sensor_->controls().count(V4L2_CID_VBLANK))
		delayParams[V4L2_CID_VBLANK] = { exposureDelay + 1, true };
	delayedCtrls_ = std::make_unique<DelayedControls>(sensor_->device(), delayParams);
	vfe_->frameStart.connect(this, &CamssCameraData::frameStarted);

	File live(kParamsLiveOption);
	char value = 'N';
	if (live.open(File::OpenModeFlag::ReadOnly))
		live.read({ reinterpret_cast<uint8_t *>(&value), 1 });
	paramsLive_ = value == 'Y';
	if (!paramsLive_)
		LOG(Camss, Warning)
			<< "No titan170_params_live: white balance changes apply"
			<< " at the next start only";

	stats_->bufferReady.connect(this, &CamssCameraData::statsBufferReady);
	gcamTimer_.timeout.connect(this, &CamssCameraData::gcamWaitExpired);
	ipeDrain_.timeout.connect(this, &CamssCameraData::ipeStop);

	return 0;
}

/*
 * The IPE colour stage needs the qcom-icp-ipe node and the generated stage
 * tables: LIBCAMERA_CAMSS_IPE_TUNING_FILE, or <sensor>-ipe.yaml found as the
 * IPA tuning is (findIpeTuning()). LIBCAMERA_CAMSS_IPE=0 keeps the colour in
 * the VFE; LIBCAMERA_CAMSS_IPE_STAGES overrides the stage mask.
 */
void CamssCameraData::initIpe()
{
	const char *enable = utils::secure_getenv("LIBCAMERA_CAMSS_IPE");
	if (enable && !strcmp(enable, "0"))
		return;

	std::string node = camss::Ipe::findDevice();
	if (node.empty())
		return;

	std::string path;
	if (const char *file = utils::secure_getenv("LIBCAMERA_CAMSS_IPE_TUNING_FILE")) {
		path = file;
		ipeTuningFixed_ = true;
	} else {
		path = camss::findIpeTuning(pipe()->cameraManager()->_d()->configuration(),
					    sensor_->model() + "-ipe.yaml");
	}
	if (path.empty())
		return;

	int ret = camss::parseIpeTuning(path, &ipeTuning_);
	if (ret) {
		LOG(Camss, Warning) << "Invalid IPE tuning " << path << ": " << strerror(-ret);
		return;
	}
	ipeTuningOptions(&ipeTuning_);

	ipe_ = std::make_unique<camss::Ipe>(node);
	ipe_->inputDone.connect(this, &CamssCameraData::ipeInputDone);
	ipe_->outputDone.connect(this, &CamssCameraData::ipeOutputDone);
	ipe_->stalled.connect(this, &CamssCameraData::ipeStalled);
	LOG(Camss, Info) << "IPE colour stage " << node << ", stages "
			 << utils::hex(ipeTuning_.stages) << ", tuning " << path;

	const char *bps = utils::secure_getenv("LIBCAMERA_CAMSS_BPS");
	node = camss::Ipe::findDevice("qcom-icp-bps");
	path = camss::findIpeTuning(pipe()->cameraManager()->_d()->configuration(),
				    sensor_->model() + "-bps.txt");
	if ((bps && !strcmp(bps, "0")) || node.empty() || path.empty())
		return;

	camss::BpsParams tables;
	if (!tables.load(path)) {
		LOG(Camss, Warning) << "Invalid BPS tables " << path;
		return;
	}
	bps_ = std::make_unique<camss::Bps>(node, std::move(tables));
	bps_->inputDone.connect(this, &CamssCameraData::bpsInputDone);
	bps_->imageDone.connect(this, &CamssCameraData::bpsImageDone);
	bps_->stalled.connect(this, &CamssCameraData::ipeStalled);
	LOG(Camss, Info) << "BPS still stage " << node;
}

/*
 * What the environment changes in a tuning file. The HDR+ preview: the IPE LTM
 * shows the tone of the merged photo, with the IPA exposing as for the capture.
 * Off unless asked for.
 */
void CamssCameraData::ipeTuningOptions(camss::IpeTuning *tuning)
{
	if (const char *stages = utils::secure_getenv("LIBCAMERA_CAMSS_IPE_STAGES"))
		tuning->stages = strtol(stages, nullptr, 0);

	const char *hdr = utils::secure_getenv("LIBCAMERA_CAMSS_HDR_PREVIEW");
	if (hdr && !strcmp(hdr, "1") && tuning->ltm) {
		tuning->stages |= 1 << 6;
		LOG(Camss, Info) << "HDR+ preview: IPE LTM from the gATM gains";
	} else
		camss::ipeLtmNeutral(tuning);
}

/*
 * The IPE tuning for a processed stream of \a mode: the file of the sensor
 * mode (camss::findIpeSizeTuning()), as stock keys the tuning, or of the output
 * size, unless LIBCAMERA_CAMSS_IPE_TUNING_FILE names one file for all; else the
 * sensor's.
 */
const camss::IpeTuning &CamssCameraData::ipeTuning(const camss::PixMode &mode, bool still)
{
	if (ipeTuningFixed_)
		return ipeTuning_;

	for (const Size &size : { mode.sensorSize, mode.outputSize }) {
		auto [it, added] = ipeSizeTunings_.try_emplace({ size, still });
		if (added) {
			it->second = camss::findIpeSizeTuning(pipe()->cameraManager()->_d()->configuration(),
							      sensor_->model(), size, still);
			if (it->second)
				ipeTuningOptions(&*it->second);
		}
		if (it->second)
			return *it->second;
	}

	return ipeTuning_;
}

/*
 * The tuning of stock's video mode for the size of the processed picture, or
 * null: it needs the small images of the VFE too.
 */
const camss::IpeTuning *CamssCameraData::ipeVideoTuning()
{
	if (ipeTuningFixed_ ||
	    !moduleEnabled("/sys/module/qcom_camss/parameters/titan170_ds"))
		return nullptr;

	auto [it, added] = ipeVideoTunings_.try_emplace(mode_.outputSize);
	if (added) {
		it->second = camss::findIpeVideoTuning(pipe()->cameraManager()->_d()->configuration(),
						       sensor_->model(), mode_.outputSize);
		if (it->second)
			ipeTuningOptions(&*it->second);
	}

	return it->second && it->second->pyramid ? &*it->second : nullptr;
}

int CamssCameraData::configureIpe(const camss::IpeTuning &tuning, bool still)
{
	int ret = ipe_->open(tuning.pyramid);
	if (ret)
		return ret;
	ret = ipe_->configure(mode_.outputSize, stride_, tuning, still);
	if (ret || !tuning.pyramid)
		return ret;

	return setupPixVideo(ipe_->inputSize());
}

/*
 * The metadata of the latest parameters applied at or before a frame, else of
 * the oldest known.
 */
const ControlList &CamssCameraData::appliedParams(uint32_t sequence) const
{
	const ControlList *params = &paramsMetadata_;
	for (auto it = appliedParams_.rbegin(); it != appliedParams_.rend(); ++it) {
		params = &it->second;
		if (it->first <= sequence)
			break;
	}
	return *params;
}

/*
 * Is it still open which parameters the finished frame \a sequence had?
 *
 * The driver completes parameters at the start of the first frame that uses
 * them. A frame at its end had them only if they are complete by now, and then
 * they wait for their turn in the event loop, and the frame waits for them.
 * Otherwise they missed it.
 */
bool CamssCameraData::paramsLate(uint32_t sequence)
{
	if (!paramsQueued_ || paramsFrame_ > sequence)
		return false;

	if (params_->bufferCompleted())
		return true;

	LOG(Camss, Debug) << "ISP parameters missed frame " << sequence;
	paramsFrame_ = sequence + 1;
	return false;
}

/*
 * Run the oldest waiting frame with the colour matrix of the latest
 * parameters applied at or before it, which its request reports.
 */
void CamssCameraData::ipeRun()
{
	if (ipeBusy_ || ipeJobs_.empty() || !running_)
		return;

	IpeJob &job = ipeJobs_.front();
	if (job.rawDue || paramsLate(job.sequence))
		return;
	const ControlList *params = &appliedParams(job.sequence);

	std::array<float, 9> ccm = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
	if (auto matrix = params->get(controls::ColourCorrectionMatrix))
		std::copy(matrix->begin(), matrix->end(), ccm.begin());

	/* The total gain: the sensor's for the frame, times the ISP digital gain. */
	ControlList sensorCtrls = delayedCtrls_->get(job.sequence);
	int32_t code = sensorCtrls.get(V4L2_CID_ANALOGUE_GAIN).get<int32_t>();
	double gain = camss::sensorGain(gainModel_, code) *
		      params->get(controls::debug::IspDigitalGain).value_or(1.0f);

	int32_t lines = sensorCtrls.get(V4L2_CID_EXPOSURE).get<int32_t>();

	if (job.raw && bpsRun(std::exchange(job.raw, nullptr), job.sequence, *params, gain)) {
		ipeBusy_ = true;
		return;
	}
	/* A raw frame that cannot go back to its node ends the capture. */
	if (!running_)
		return;

	int ret = ipe_->setTriggers(params->get(controls::debug::LuxIndex),
				    params->get(controls::ColourTemperature).value_or(0));

	/* The LTM follows the latest statistics at or before this frame. */
	for (auto it = statsMetadata_.rbegin(); !ret && it != statsMetadata_.rend(); ++it) {
		auto ltm = it->second.get(controls::debug::GcamLtmGain);
		if (it->first > job.sequence || !ltm || ltm->size() != 65)
			continue;
		std::array<float, 65> curve;
		std::copy(ltm->begin(), ltm->end(), curve.begin());
		ret = ipe_->setLtm(curve, it->second.get(controls::debug::GcamLtmDarkGain).value_or(1.0f));
		break;
	}

	if (!ret)
		ret = ipe_->queue(job.input, job.output, ccm, gain, lines);
	if (ret) {
		LOG(Camss, Error) << "IPE frame " << job.sequence << " not queued: "
				  << strerror(-ret);
		fail();
		return;
	}
	ipeBusy_ = true;
	ipeCcms_[job.request] = ccm;
	LOG(Camss, Debug) << "IPE frame " << job.sequence << " temperature "
			  << params->get(controls::ColourTemperature).value_or(0)
			  << " ccm " << ccm[0] << " " << ccm[1] << " " << ccm[2]
			  << " " << ccm[3] << " " << ccm[4] << " " << ccm[5]
			  << " " << ccm[6] << " " << ccm[7] << " " << ccm[8];
}

/*
 * Process the raw frame of the front job in the BPS, with the parameters of
 * its PIX frame. Returns false, with the raw frame back at its node, when the
 * PIX image is to be used.
 */
bool CamssCameraData::bpsRun(FrameBuffer *raw, uint32_t sequence, const ControlList &params,
			     double gain)
{
	int ret = -ECANCELED;

	if (bpsActive_) {
		const auto wb = params.get(controls::ColourGains);
		const auto map = params.get(controls::debug::LensShadingMap);
		const auto grid = params.get(controls::debug::LensShadingGrid);
		/* The nodes of the BPS mesh in a frame of 4032x3024 */
		constexpr std::array<int32_t, 4> kGrid{ -32, -24, 256, 256 };

		camss::BpsShot shot{};
		shot.gain = gain;
		shot.digitalGain = params.get(controls::debug::IspDigitalGain).value_or(1.0f);
		shot.cct = params.get(controls::ColourTemperature).value_or(5000);
		if (wb)
			shot.wb = { (*wb)[0], 1.0, (*wb)[1] };
		if (map && grid && std::equal(grid->begin(), grid->end(), kGrid.begin()))
			shot.shading = *map;

		/* Without the mesh its corners would be dark. */
		ret = shot.shading.empty() ? -ENODATA : bps_->queue(raw, shot);
		if (!ret)
			return true;
		LOG(Camss, Warning) << "BPS frame " << sequence << " not queued: " << strerror(-ret);
	}

	requeueRaw(raw);
	return false;
}

/* The BPS read a raw frame. */
void CamssCameraData::bpsInputDone(FrameBuffer *buffer)
{
	if (running_)
		requeueRaw(buffer);
}

/* The IPE takes the image of the BPS in the place of the PIX image. */
void CamssCameraData::bpsImageDone(bool success)
{
	if (!running_ || ipeJobs_.empty())
		return;

	IpeJob &job = ipeJobs_.front();
	if (success) {
		requeueImage(job.input);
		job.input = bps_->image();
	} else {
		LOG(Camss, Error) << "BPS frame " << job.sequence
				  << " failed, stills from the VFE until the next configuration";
		bpsActive_ = false;
	}
	ipeBusy_ = false;
	ipeRun();
}

/* The IPE read a PIX buffer: return it to the PIX node. */
void CamssCameraData::ipeInputDone(FrameBuffer *buffer)
{
	if (!running_ || (bps_ && buffer == bps_->image()))
		return;

	requeueImage(buffer);
}

void CamssCameraData::ipeOutputDone(FrameBuffer *buffer)
{
	if (ipeJobs_.empty() || ipeJobs_.front().output != buffer) {
		LOG(Camss, Error) << "Unexpected IPE output buffer";
		return;
	}

	IpeJob job = ipeJobs_.front();
	ipeJobs_.pop_front();
	ipeBusy_ = false;
	ipeFinish(job, buffer->metadata().status);
	ipeRun();
}

/* Complete the request of a frame, as imageBufferReady() does without the IPE. */
void CamssCameraData::ipeFinish(IpeJob &job, FrameMetadata::Status status)
{
	FrameMetadata &metadata = job.output->_d()->metadata();
	metadata.sequence = job.sequence;
	metadata.timestamp = job.timestamp;
	metadata.status = status;
	/* STREAMOFF synchronously returns in-flight buffers as cancelled.
	 * Keep their status for the client and distinguish actual IPE faults.
	 */
	if (status == FrameMetadata::FrameCancelled && !running_)
		LOG(Camss, Debug) << "IPE frame " << job.sequence << " cancelled during stop";
	else if (status != FrameMetadata::FrameSuccess)
		LOG(Camss, Error) << "IPE frame " << job.sequence << " failed";

	ControlList &requestMetadata = job.request->_d()->metadata();
	if (digitalGainUnity_)
		requestMetadata.set(controls::DigitalGain, 1.0f);
	pipe()->completeBuffer(job.request, job.output);
	addMetadata(job.sequence, &requestMetadata);
	heldRequests_.emplace_back(job.request, job.sequence);
	completeHeldRequests();
}

/*
 * The running frame did not complete: its DMA may go on, and the driver will
 * not return its buffers. End the stream and stop the IPE now, which cancels
 * the frames and stops polling the queues in error. The running frame's PIX
 * buffer is not requeued (running_ is false) and is freed only by stop().
 */
void CamssCameraData::ipeStalled()
{
	if (!running_ || ipeJobs_.empty())
		return;

	LOG(Camss, Error) << "IPE frame " << ipeJobs_.front().sequence
			  << " did not complete; capture stopped";
	fail();
	ipeStop();
}

/* After the PIX stream stopped: cancel the queued frames and the waiting ones. */
void CamssCameraData::ipeStop()
{
	ipeDrain_.stop();
	if (!ipeActive_)
		return;

	ipe_->stop();
	if (bps_)
		bps_->stop();
	while (!ipeJobs_.empty()) {
		IpeJob job = ipeJobs_.front();
		ipeJobs_.pop_front();
		ipeFinish(job, FrameMetadata::FrameCancelled);
	}
	ipeBusy_ = false;
	ipeCcms_.clear();
}

/*
 * Enable the route and set its formats. Siblings sharing the media device may
 * have reconfigured it since configure(), so start() repeats this. Only links
 * of the route's own entities are changed, as the simple pipeline does.
 */
int CamssCameraData::setupRoute()
{
	const std::vector<MediaLink *> &links = raw_ ? rawLinks_ : links_;
	int ret;

	/*
	 * Another process (the simple pipeline of the other camera, cam) may
	 * have changed the shared media graph since this one cached the link
	 * flags, so set every link again instead of trusting them. The kernel
	 * ignores a link that already has the requested flags.
	 */
	for (MediaLink *link : links) {
		for (const MediaPad *pad : link->sink()->entity()->pads()) {
			for (MediaLink *other : pad->links()) {
				if (std::find(links.begin(), links.end(), other) != links.end())
					continue;
				if (other->flags() & MEDIA_LNK_FL_IMMUTABLE)
					continue;

				ret = other->setEnabled(false);
				if (ret)
					return ret;
			}
		}

		ret = link->setEnabledWithMuxRecovery();
		if (ret)
			return ret;
	}

	V4L2SubdeviceFormat format;
	format.code = sensorCode_;
	format.size = mode_.sensorSize;
	ret = sensor_->setFormat(&format, transform_);
	if (ret)
		return ret;
	if (format.size != mode_.sensorSize) {
		LOG(Camss, Error) << "Sensor adjusted its size to " << format.size;
		return -EINVAL;
	}

	/* The format chose the slowest link, the faster ones have other timings. */
	std::optional<int32_t> linkFreq;
	const auto linkFreqs = sensor_->controls().find(V4L2_CID_LINK_FREQ);
	if (linkFreqs != sensor_->controls().end())
		linkFreq = camss::sensorLink(mode_, linkFreqs->second.values());
	if (linkFreq) {
		ControlList link(sensor_->controls());
		link.set(V4L2_CID_LINK_FREQ, *linkFreq);
		ret = sensor_->setControls(&link);
		if (ret)
			return ret;
		sensor_->device()->updateControlInfo();
	}

	if (mux_) {
		V4L2SubdeviceFormat expected = format;
		ret = propagateFormat(mux_.get(), links[1]->source()->index(), &format,
				      links.front()->sink()->index());
		if (ret)
			return ret;
		if (format.code != expected.code || format.size != expected.size) {
			LOG(Camss, Error) << "Video mux adjusted its output to " << format;
			return -EINVAL;
		}
	}
	ret = propagateFormat(csiphy_.get(), 1, &format);
	if (ret)
		return ret;
	ret = propagateFormat(csid_.get(), links.back()->source()->index(), &format);
	if (ret)
		return ret;

	if (raw_)
		return setupRdi(format, stride_);

	/*
	 * The raw stream beside PIX: CSID to VFE RDI0 again, which the loop
	 * above disabled with the other CSID links, with the CSID format.
	 */
	if (rawSide_) {
		MediaLink *link = rawLinks_.back();
		ret = link->setEnabled(true);
		if (ret)
			return ret;
		V4L2SubdeviceFormat csidFormat;
		ret = csid_->getFormat(link->source()->index(), &csidFormat);
		if (ret)
			return ret;
		ret = setupRdi(csidFormat, rawStride_);
		if (ret)
			return ret;
	}

	/* The PIX line converts to NV12, scaling down to its source size. */
	V4L2SubdeviceFormat sink = format;
	ret = vfe_->setFormat(kVfePadSink, &sink);
	if (ret)
		return ret;
	if (sink.code != format.code || sink.size != format.size) {
		LOG(Camss, Error) << "VFE PIX adjusted its sink to " << sink;
		return -EINVAL;
	}

	format.code = MEDIA_BUS_FMT_YUYV8_1_5X8;
	format.size = mode_.outputSize;
	ret = vfe_->setFormat(kVfePadSource, &format);
	if (ret)
		return ret;
	if (format.size != mode_.outputSize) {
		LOG(Camss, Error) << "VFE PIX output is " << format.size;
		return -EINVAL;
	}

	ret = setupPixVideo(ipeActive_ ? ipe_->inputSize() : 0);
	if (ret)
		return ret;

	return pdActive_ ? setupPd() : 0;
}

/*
 * The PIX capture format, with buffers of at least \a size bytes: the VFE
 * writes its quarter and sixteenth images where there is room for them.
 */
int CamssCameraData::setupPixVideo(unsigned int size)
{
	V4L2DeviceFormat videoFormat;
	videoFormat.fourcc = video_->toV4L2PixelFormat(formats::NV12);
	videoFormat.size = mode_.outputSize;
	videoFormat.planesCount = 1;
	videoFormat.planes[0].bpl = stride_;
	videoFormat.planes[0].size = size;
	int ret = video_->setFormat(&videoFormat);
	if (ret)
		return ret;
	if (videoFormat.fourcc != video_->toV4L2PixelFormat(formats::NV12) ||
	    videoFormat.size != mode_.outputSize ||
	    videoFormat.planesCount != 1 ||
	    videoFormat.planes[0].bpl != stride_ ||
	    videoFormat.planes[0].size < size) {
		LOG(Camss, Error) << "Unexpected PIX capture format " << videoFormat;
		return -EINVAL;
	}

	return 0;
}

/* The RDI line writes the Bayer data unchanged. */
int CamssCameraData::setupRdi(const V4L2SubdeviceFormat &format, unsigned int stride)
{
	V4L2SubdeviceFormat sink = format;
	int ret = rdi_->setFormat(kRdiPadSink, &sink);
	if (ret)
		return ret;
	if (sink.code != format.code || sink.size != format.size) {
		LOG(Camss, Error) << "VFE RDI adjusted its sink to " << sink;
		return -EINVAL;
	}

	V4L2PixelFormat fourcc = rawVideo_->toV4L2PixelFormat(rawFormat_);
	V4L2DeviceFormat videoFormat;
	videoFormat.fourcc = fourcc;
	videoFormat.size = format.size;
	ret = rawVideo_->setFormat(&videoFormat);
	if (ret)
		return ret;
	if (videoFormat.fourcc != fourcc || videoFormat.size != format.size ||
	    videoFormat.planesCount != 1 ||
	    videoFormat.planes[0].bpl != stride) {
		LOG(Camss, Error) << "Unexpected RDI capture format " << videoFormat;
		return -EINVAL;
	}

	return 0;
}

/*
 * Enable the phase-detect route, which the loop of setupRoute() disabled
 * with the other CSID links, and give RDI1 the CSID's sensor format. The PD
 * frame is the first quarter of the rows of each buffer.
 */
int CamssCameraData::setupPd()
{
	int ret = pdLink_->setEnabled(true);
	if (ret)
		return ret;

	V4L2SubdeviceFormat format;
	ret = csid_->getFormat(kCsidPadPd, &format);
	if (ret)
		return ret;
	V4L2SubdeviceFormat sink = format;
	ret = pdRdi_->setFormat(kRdiPadSink, &sink);
	if (ret)
		return ret;
	if (sink.code != format.code || sink.size != format.size) {
		LOG(Camss, Error) << "VFE RDI1 adjusted its sink to " << sink;
		return -EINVAL;
	}

	V4L2PixelFormat fourcc = pdVideo_->toV4L2PixelFormat(rawFormat(transform_));
	V4L2DeviceFormat videoFormat;
	videoFormat.fourcc = fourcc;
	videoFormat.size = format.size;
	ret = pdVideo_->setFormat(&videoFormat);
	if (ret)
		return ret;
	if (videoFormat.fourcc != fourcc || videoFormat.size != format.size ||
	    videoFormat.planesCount != 1) {
		LOG(Camss, Error) << "Unexpected phase-detect format " << videoFormat;
		return -EINVAL;
	}
	pdStride_ = videoFormat.planes[0].bpl;
	if (!camss::pdCaptureValid(mode_.sensorSize, format.size, videoFormat.size,
				   pdStride_, videoFormat.planes[0].size)) {
		LOG(Camss, Warning) << "Unexpected phase-detect layout " << videoFormat << " for "
				    << mode_.sensorSize << ", autofocus goes without";
		pdVideo_->close();
		pdActive_ = false;
		return pdLink_->setEnabled(false);
	}

	return 0;
}

int CamssCameraData::propagateFormat(V4L2Subdevice *subdev, unsigned int sourcePad,
				     V4L2SubdeviceFormat *format, unsigned int sinkPad)
{
	V4L2SubdeviceFormat sink = *format;
	int ret = subdev->setFormat(sinkPad, &sink);
	if (ret)
		return ret;

	if (sink.code != format->code || sink.size != format->size) {
		LOG(Camss, Error)
			<< subdev->entity()->name() << " adjusted its sink to " << sink;
		return -EINVAL;
	}

	return subdev->getFormat(sourcePad, format);
}

void CamssCameraData::updateControlInfo()
{
	ControlInfoMap::Map ctrls;
	const ControlInfoMap &sensorControls = sensor_->controls();

	IPACameraSensorInfo info;
	if (!sensor_->sensorInfo(&info) && info.pixelRate)
		lineDuration_ = info.minLineLength * 1.0s / info.pixelRate;
	else
		lineDuration_ = {};

	/* The IPA owns the exposure, gain, colour and autofocus controls. */
	if (ipa_)
		ctrls.insert(ipaControls_.begin(), ipaControls_.end());
	/* The raw route holds the lens and provides no focus measurements. */
	if (raw_) {
		ctrls.erase(&controls::AfMode);
		ctrls.erase(&controls::AfTrigger);
		ctrls.erase(&controls::AfWindows);
		ctrls.erase(&controls::AfMetering);
		ctrls.erase(&controls::LensPosition);
	}

	afEnabled_ = ipa_ && !raw_ && sensor_->focusLens() &&
		     ipaControls_.find(&controls::AfMode) != ipaControls_.end();
	if (ctrls.count(&controls::AfWindows))
		properties_.set(properties::ScalerCropMaximum, info.analogCrop);

	auto exposure = sensorControls.find(V4L2_CID_EXPOSURE);
	if (!ipa_ && exposure != sensorControls.end() && lineDuration_ > 0s) {
		auto toTime = [&](const ControlValue &lines) {
			utils::Duration time = lines.get<int32_t>() * lineDuration_;
			return static_cast<int32_t>(time.get<std::micro>());
		};
		ctrls[&controls::ExposureTime] =
			ControlInfo(toTime(exposure->second.min()),
				    toTime(exposure->second.max()),
				    toTime(exposure->second.def()));
	}

	auto gain = sensorControls.find(V4L2_CID_ANALOGUE_GAIN);
	if (!ipa_ && gain != sensorControls.end()) {
		auto toGain = [&](const ControlValue &code) {
			return static_cast<float>(camss::sensorGain(gainModel_, code.get<int32_t>()));
		};
		ctrls[&controls::AnalogueGain] =
			ControlInfo(toGain(gain->second.min()),
				    toGain(gain->second.max()),
				    toGain(gain->second.def()));
	}

	std::vector<ControlValue> patterns;
	for (controls::draft::TestPatternModeEnum mode : sensor_->testPatternModes())
		patterns.emplace_back(static_cast<int32_t>(mode));
	if (!patterns.empty())
		ctrls[&controls::draft::TestPatternMode] = ControlInfo(patterns);

	controlInfo_ = ControlInfoMap(std::move(ctrls), controls::controls);
}

/*
 * Start controls are written before streaming. For fixed-path requests,
 * return the converted controls to the SOF scheduler instead of writing them
 * at arbitrary queue time. The IPA retains its existing DelayedControls path.
 */
int CamssCameraData::applyControls(const ControlList &controls, ControlList *queued)
{
	const ControlInfoMap &sensorControls = sensor_->controls();
	ControlList sensorCtrls(sensorControls);

	const auto exposureTime = controls.get(controls::ExposureTime);
	auto exposure = sensorControls.find(V4L2_CID_EXPOSURE);
	if (!ipa_ && exposureTime && exposure != sensorControls.end() &&
	    lineDuration_ > 0s) {
		/* Clamp in floating point before rounding for every fixed profile.
		 * Numeric conversion does not depend on sensor timing qualification.
		 */
		auto lines = camss::FixedControls::exposureLines(*exposureTime,
				lineDuration_.get<std::nano>(), exposure->second.min().get<int32_t>(),
				exposure->second.max().get<int32_t>());
		if (!lines)
			return -EINVAL;
		sensorCtrls.set(V4L2_CID_EXPOSURE, *lines);
	}

	const auto analogueGain = controls.get(controls::AnalogueGain);
	auto gain = sensorControls.find(V4L2_CID_ANALOGUE_GAIN);
	if (!ipa_ && analogueGain && gain != sensorControls.end() &&
	    std::isfinite(*analogueGain)) {
		auto code = camss::sensorGainCode(gainModel_, *analogueGain,
						gain->second.min().get<int32_t>(),
						gain->second.max().get<int32_t>());
		if (!code)
			return -EINVAL;
		sensorCtrls.set(V4L2_CID_ANALOGUE_GAIN, *code);
	}

	if (queued) {
		*queued = sensorCtrls;
	} else if (!sensorCtrls.empty()) {
		int ret = sensor_->setControls(&sensorCtrls);
		if (ret)
			return ret;
	}

	const auto pattern = controls.get(controls::draft::TestPatternMode);
	if (pattern)
		return sensor_->setTestPatternMode(
			static_cast<controls::draft::TestPatternModeEnum>(*pattern));

	return 0;
}

/*
 * The IMX363 and IMX355 use the VFE for digital gain. Reset persistent Q8.8
 * digital gain at every start, including raw and no-IPA captures.
 */
int CamssCameraData::startSensorControls()
{
	digitalGainUnity_ = false;
	if (sensor_->model() != "imx363" && sensor_->model() != "imx355")
		return 0;

	const auto &sensorControls = sensor_->controls();
	auto digital = sensorControls.find(V4L2_CID_DIGITAL_GAIN);
	if (digital == sensorControls.end() || digital->second.min().get<int32_t>() > 256 ||
	    digital->second.max().get<int32_t>() < 256) {
		LOG(Camss, Error) << sensor_->model() << " requires sensor digital-gain unity code 256";
		return -EINVAL;
	}

	ControlList controls(sensorControls);
	controls.set(V4L2_CID_DIGITAL_GAIN, 256);
	int ret = sensor_->setControls(&controls);
	if (ret)
		return ret;

	const std::array<uint32_t, 1> ids{ V4L2_CID_DIGITAL_GAIN };
	ControlList current = sensor_->device()->getControls(ids);
	if (!current.contains(V4L2_CID_DIGITAL_GAIN) ||
	    current.get(V4L2_CID_DIGITAL_GAIN).get<int32_t>() != 256)
		return -EIO;

	digitalGainUnity_ = true;
	return 0;
}

/*
 * Allocate and queue the capture and parameter buffers, in the tool's order.
 * With the IPA, also allocate the statistics buffers and start the IPA, which
 * fills the startup parameters and returns the sensor controls to start with.
 */
int CamssCameraData::allocateStream(const ControlList *controls)
{
	int ret = capture()->allocateBuffers(mode_.fast ? kFastInternalBufferCount : kInternalBufferCount,
					     &imageBuffers_);
	if (ret < 0)
		return ret;

	for (const std::unique_ptr<FrameBuffer> &buffer : imageBuffers_) {
		auto map = std::make_unique<MappedFrameBuffer>(buffer.get(),
								MappedFrameBuffer::MapFlag::Read);
		if (!map->isValid())
			return -ENOMEM;
		imageMaps_[buffer.get()] = std::move(map);

		ret = capture()->queueBuffer(buffer.get());
		if (ret)
			return ret;
	}

	if (rawImport_) {
		rawGuard_.reset();
		ret = rawVideo_->importBuffers(rawStream_.configuration().bufferCount);
		if (ret < 0)
			return ret;
	}

	/* The side stream's raw frames are copied as the PIX ones. */
	if (rawSide_ && !rawImport_) {
		ret = rawVideo_->allocateBuffers(bpsActive_ ? kBpsRawBufferCount : kRawSideBufferCount,
						 &rawBuffers_);
		if (ret < 0)
			return ret;

		for (const std::unique_ptr<FrameBuffer> &buffer : rawBuffers_) {
			auto map = std::make_unique<MappedFrameBuffer>(buffer.get(),
									MappedFrameBuffer::MapFlag::Read);
			if (!map->isValid())
				return -ENOMEM;
			imageMaps_[buffer.get()] = std::move(map);

			ret = rawVideo_->queueBuffer(buffer.get());
			if (ret)
				return ret;
		}
	}

	if (ipeActive_) {
		/* One more for the image of the BPS */
		ret = ipe_->start(kInternalBufferCount + bpsActive_, kIpeOutputSlots);
		if (ret)
			return ret;
	}

	if (ipeActive_ && bpsActive_) {
		ret = bps_->start(kBpsRawBufferCount);
		if (ret)
			return ret;
	}

	/*
	 * A raw stream has no ISP parameters: the IPA returns the sensor
	 * controls and the colour metadata of all its frames.
	 */
	if (raw_ && ipa_) {
		ControlList sensorCtrls;
		uint32_t bytesused = 0;
		ControlList metadata(controls::controls);
		ipa_->start(controls ? *controls : ControlList(controls::controls),
			    0, pdActive_, &sensorCtrls, &bytesused, &metadata);
		/* A RAW start normally returns zero bytes. Check the reply itself. */
		if (!camss::hasStartControls(sensorCtrls))
			return -EIO;
		appliedParams_.emplace_back(0, std::move(metadata));

		return camss::setVblankFirst(sensor_.get(), &sensorCtrls);
	}

	if (!params_ || raw_)
		return 0;

	/*
	 * Without titan170_params_live the driver accepts one parameters
	 * buffer, which must be queued and streaming before the image
	 * STREAMON. It applies from the first frame. With it, live updates
	 * reuse the buffer once the driver returns it, one at a time as the
	 * driver applies them.
	 */
	ret = params_->allocateBuffers(1, &paramsBuffers_);
	if (ret < 0)
		return ret;

	FrameBuffer *params = paramsBuffers_[0].get();
	if (ipa_) {
		ret = stats_->allocateBuffers(kStatsBufferCount, &statsBuffers_);
		if (ret < 0)
			return ret;

		ret = statsObserver_.start(utils::secure_getenv("LIBCAMERA_CAMSS_STATS_OBSERVER"));
		if (ret)
			return ret;
		if (statsObserver_.enabled()) {
			for (const auto &buffer : statsBuffers_) {
				auto map = std::make_unique<MappedFrameBuffer>(buffer.get(), MappedFrameBuffer::MapFlag::Read);
				if (!map->isValid() || map->planes().size() != 1)
					return -EINVAL;
				statsObserverMaps_.emplace(buffer.get(), std::move(map));
			}
		}

		unsigned int id = 1;
		std::vector<IPABuffer> paramsIpa;
		std::vector<IPABuffer> statsIpa;
		auto ipaBuffer = [&](FrameBuffer *buffer) {
			buffer->setCookie(id++);
			Span<const FrameBuffer::Plane> planes = buffer->planes();
			return IPABuffer(buffer->cookie(),
					 std::vector<FrameBuffer::Plane>{ planes.begin(),
									  planes.end() });
		};
		paramsIpa.push_back(ipaBuffer(params));
		for (const std::unique_ptr<FrameBuffer> &buffer : statsBuffers_)
			statsIpa.push_back(ipaBuffer(buffer.get()));
		ipa_->mapBuffers(paramsIpa, false);
		ipa_->mapBuffers(statsIpa, true);

		if (pdActive_) {
			ret = pdVideo_->allocateBuffers(kPdBufferCount, &pdBuffers_);
			if (ret < 0)
				return ret;

			std::vector<IPABuffer> pdIpa;
			for (const std::unique_ptr<FrameBuffer> &buffer : pdBuffers_)
				pdIpa.push_back(ipaBuffer(buffer.get()));
			ipa_->mapBuffers(pdIpa, true);

			for (const std::unique_ptr<FrameBuffer> &buffer : pdBuffers_) {
				ret = pdVideo_->queueBuffer(buffer.get());
				if (ret)
					return ret;
			}
		}

		ControlList sensorCtrls;
		uint32_t bytesused = 0;
		paramsMetadata_ = ControlList(controls::controls);
		ipa_->start(controls ? *controls : ControlList(controls::controls),
			    params->cookie(), pdActive_, &sensorCtrls, &bytesused,
			    &paramsMetadata_);
		if (!camss::hasStartControls(sensorCtrls))
			return -EIO;
		if (!bytesused)
			return -EINVAL;
		params->_d()->metadata().planes()[0].bytesused = bytesused;

		ret = camss::setVblankFirst(sensor_.get(), &sensorCtrls);
		if (ret)
			return ret;
	} else {
		ret = fillParams(params);
		if (ret)
			return ret;
	}

	ret = params_->queueBuffer(params);
	if (ret)
		return ret;
	paramsBusy_ = ipa_ != nullptr;
	paramsQueued_ = paramsBusy_;
	paramsFrame_ = 0;

	ret = params_->streamOn();
	LOG(Camss, Debug) << sensor_->model() << " " << params_->deviceNode()
			  << " streamOn: " << ret;
	return ret;
}

/*
 * Queue the statistics buffers and start the frame start events and the
 * statistics node, before the image stream starts.
 */
int CamssCameraData::startStatistics()
{
	delayedCtrls_->reset();
	ControlList initial = delayedCtrls_->get(0);
	if (!initial.contains(V4L2_CID_EXPOSURE) ||
	    !initial.contains(V4L2_CID_ANALOGUE_GAIN))
		return -EIO;
	vblankHold_.reset(initial);
	pendingDigital_.reset();
	digitalSchedule_.clear();
	nextFrame_ = 0;
	frameStartTime_ = 0;
	scheduledDigital_ = 0; /* Use the IPA startup value until the first update. */

	/*
	 * imageBufferReady() stands in for the frame start events from frame
	 * 1 on, to keep the DelayedControls history of every frame, which
	 * holds the start() sensor controls throughout.
	 */
	if (raw_) {
		frameStarted(0);
		return failed_ ? -EIO : 0;
	}

	for (const std::unique_ptr<FrameBuffer> &buffer : statsBuffers_) {
		int ret = stats_->queueBuffer(buffer.get());
		if (ret)
			return ret;
	}

	int ret = vfe_->setFrameStartEnabled(true);
	if (ret)
		return ret;

	ret = stats_->streamOn();
	LOG(Camss, Debug) << sensor_->model() << " " << stats_->deviceNode()
			  << " streamOn: " << ret;
	return ret;
}

/* Seed the fixed scheduler from accepted sensor values before STREAMON. */
int CamssCameraData::startFixedControls()
{
	/* RDI has no timed PIX frame-start events; its IPA path is unchanged. */
	if (raw_)
		return -ENOTSUP;
	const std::array<uint32_t, 3> ids{
		V4L2_CID_EXPOSURE, V4L2_CID_ANALOGUE_GAIN, V4L2_CID_VBLANK
	};
	ControlList current = sensor_->device()->getControls(ids);
	for (uint32_t id : ids)
		if (!current.contains(id))
			return -EIO;
	/* Never turn the legacy sensor API's unverified fallback into metadata. */
	const CameraSensorProperties *properties = CameraSensorProperties::get(sensor_->model());
	if (!properties || properties->sensorDelays.exposureDelay != 2 ||
	    properties->sensorDelays.gainDelay != 2) {
		LOG(Camss, Error) << "IMX616 fixed timestamps require the declared 2/2 sensor delays";
		return -ENOTSUP;
	}
	const auto &delays = properties->sensorDelays;
	camss::FixedControls::Values initial{
		current.get(V4L2_CID_EXPOSURE).get<int32_t>(),
		current.get(V4L2_CID_ANALOGUE_GAIN).get<int32_t>()
	};
	int32_t vblank = current.get(V4L2_CID_VBLANK).get<int32_t>();
	double period = (mode_.sensorSize.height + static_cast<int64_t>(vblank)) *
			lineDuration_.get<std::nano>();
	if (vblank < 0 || !std::isfinite(period) || period < 2 ||
	    period >= static_cast<double>(std::numeric_limits<uint64_t>::max()) ||
	    !fixedControls_.reset(initial, delays.exposureDelay, delays.gainDelay))
		return -EINVAL;
	fixedFramePeriod_ = static_cast<uint64_t>(period);
	LOG(Camss, Info) << "Fixed sensor delays: exposure " << delays.exposureDelay
			 << ", gain " << delays.gainDelay << " frames";
	return vfe_->setFrameStartEnabled(true);
}

void CamssCameraData::fixedFrameStarted(uint32_t sequence)
{
	if (!running_ || !fixedTiming())
		return;
	auto now = []() -> uint64_t {
		struct timespec time;
		if (clock_gettime(CLOCK_MONOTONIC, &time))
			return 0;
		return time.tv_sec * 1000000000ULL + time.tv_nsec;
	};
	auto write = fixedControls_.begin(sequence, vfe_->frameStartTimestamp(sequence),
					 now(), fixedFramePeriod_);
	if (write) {
		ControlList controls(sensor_->controls());
		if (write->changes.exposure)
			controls.set(V4L2_CID_EXPOSURE, *write->changes.exposure);
		if (write->changes.gain)
			controls.set(V4L2_CID_ANALOGUE_GAIN, *write->changes.gain);
		int ret = sensor_->setControls(&controls);
		const std::array<uint32_t, 2> ids{ V4L2_CID_EXPOSURE, V4L2_CID_ANALOGUE_GAIN };
		ControlList readback = sensor_->device()->getControls(ids);
		if (ret || !readback.contains(ids[0]) || !readback.contains(ids[1])) {
			fixedControls_.invalidate();
		} else {
			fixedControls_.commit({ readback.get(ids[0]).get<int32_t>(),
						readback.get(ids[1]).get<int32_t>() }, now());
		}
	}
	if (!fixedControls_.valid()) {
		LOG(Camss, Error) << "Fixed sensor control timing/readback lost; capture stopped";
		fail();
	}
}

/* Write the fixed ISP parameters of the path without the IPA. */
int CamssCameraData::fillParams(FrameBuffer *buffer)
{
	std::vector<uint8_t> payload =
		camss::serializeIspParams(camss::sensorIspParams(sensor_->model()));

	MappedFrameBuffer map(buffer, MappedFrameBuffer::MapFlag::Write);
	if (!map.isValid() || payload.empty() ||
	    map.planes()[0].size() < payload.size())
		return -EINVAL;

	memcpy(map.planes()[0].data(), payload.data(), payload.size());
	buffer->_d()->metadata().planes()[0].bytesused = payload.size();

	return 0;
}

/* Stop the nodes and free all buffers, in the reverse order of start. */
void CamssCameraData::releaseStream()
{
	running_ = false;
	detectFaces_ = false;
	faceDetector_.reset();
	digitalGainUnity_ = false;

	/*
	 * An RDI that stops while PIX streams first fills the buffers it has
	 * and waits for one more frame boundary: seconds with night exposures.
	 * Then stop PIX first. That resets the VFE, and the RDIs have nothing
	 * left to wait for.
	 */
	if (framePeriod_ > 100'000'000)
		capture()->streamOff();
	/* Else before PIX: a PIX stop resets the VFE, the RDI with it. */
	if (pdActive_)
		pdVideo_->streamOff();
	/* Before the PIX frames' requests complete: their raw frames will not come. */
	if (rawSide_) {
		rawVideo_->streamOff();
		rawReady_.clear();
		rawDone_.clear();
		pixReady_.clear();
		while (!rawWaits_.empty())
			endRawWait(rawWaits_.begin(), FrameMetadata::FrameCancelled);
	}
	/* Cancelled image buffers are not requeued by imageBufferReady(). */
	capture()->streamOff();
	ipeStop();
	if (stats_)
		stats_->streamOff();
	if (params_)
		params_->streamOff();

	if (fixedTiming()) {
		vfe_->setFrameStartEnabled(false);
		fixedControls_.invalidate();
	}
	if (ipa_) {
		vfe_->setFrameStartEnabled(false);
		/* Events pending at stop are delivered now, and ignored. */
		ipa_->stop();

		std::vector<uint32_t> ids;
		for (const std::unique_ptr<FrameBuffer> &buffer : paramsBuffers_)
			ids.push_back(buffer->cookie());
		for (const std::unique_ptr<FrameBuffer> &buffer : statsBuffers_)
			ids.push_back(buffer->cookie());
		for (const std::unique_ptr<FrameBuffer> &buffer : pdBuffers_)
			ids.push_back(buffer->cookie());
		ipa_->unmapBuffers(ids);

		/* Stop DMA and the IPA before releasing mappings or writing diagnostics. */
		int observerRet = statsObserver_.finish();
		if (observerRet)
			LOG(Camss, Error) << "Statistics observer failed: " << strerror(-observerRet);
		statsObserverMaps_.clear();
		lateStats_ = nullptr;
		statsBuffers_.clear();
		stats_->releaseBuffers();
		lastStatsSequence_.reset();
		framePeriod_ = 0;
		sensorControls_.reset();
		/* The lens stays; the IPA sends its code again at start. */
		pendingLens_.reset();
		lensHistory_.clear();
		afState_ = controls::AfStateIdle;
		afRegion_ = camss::AfRegion(afRegion_.crop());
		afWindow_ = {};
		afMeasured_ = true;
		afPaused_ = false;
	}
	paramsBusy_ = false;
	paramsQueued_ = false;
	paramsUpdates_ = false;

	if (pdActive_) {
		pdBuffers_.clear();
		pdVideo_->releaseBuffers();
		pdVideo_->close();
		pdActive_ = false;
	}

	/* The focus worker reads the PIX buffers; its results are ignored now. */
	if (focusWorker_)
		focusWorker_->flush();
	focusWaits_.clear();
	imageMaps_.clear();
	imageBuffers_.clear();
	capture()->releaseBuffers();
	if (rawSide_) {
		rawBuffers_.clear();
		rawVideo_->releaseBuffers();
	}

	if (params_) {
		paramsBuffers_.clear();
		params_->releaseBuffers();
	}
}

void CamssCameraData::cancelPendingRequests()
{
	while (!pendingRequests_.empty()) {
		Request *request = pendingRequests_.front();
		pendingRequests_.pop_front();
		pipe()->cancelRequest(request);
	}
}

/*
 * A driver fault errors the queues without returning their buffers: the only
 * sign can be that frames stop. The longest frame is about 1 s.
 */
void CamssCameraData::captureStalled()
{
	if (!running_)
		return;

	LOG(Camss, Error) << "Frames stay away, stopping";
	fail();
}

/* Stop capturing into requests after an unrecoverable error, until stop(). */
void CamssCameraData::fail()
{
	failed_ = true;
	running_ = false;
	sensorControls_.reset();
	/* The requests below give the buffers back that the line writes to. */
	if (rawImport_)
		rawVideo_->streamOff();
	while (!rawWaits_.empty())
		endRawWait(rawWaits_.begin(), FrameMetadata::FrameCancelled);
	while (!heldRequests_.empty()) {
		Request *request = heldRequests_.front().first;
		heldRequests_.pop_front();
		pipe()->cancelRequest(request);
	}
	/*
	 * Even an unsubmitted job blocks the base class completion FIFO.
	 * STREAMOFF can synchronously pop the front job. Defer that work
	 * as callers such as bpsImageDone() still hold a reference to it.
	 * A synchronous stop (including ipeStalled) disarms this timer.
	 */
	if (ipeActive_)
		ipeDrain_.start(0ms);
	cancelPendingRequests();
}

int CamssCameraData::copyFrame(const FrameBuffer *source, FrameBuffer *output)
{
	auto it = imageMaps_.find(source);
	if (it == imageMaps_.end())
		return -EINVAL;
	const MappedFrameBuffer &in = *it->second;

	MappedFrameBuffer out(output, MappedFrameBuffer::MapFlag::Write);
	if (!out.isValid() || out.planes().size() != in.planes().size())
		return -EINVAL;

	std::vector<DmaSyncer> syncers;
	syncers.reserve(output->planes().size());
	for (const FrameBuffer::Plane &plane : output->planes()) {
		if (syncers.empty() || plane.fd != output->planes()[0].fd)
			syncers.emplace_back(plane.fd, DmaSyncer::SyncType::Write);
	}

	FrameMetadata &metadata = output->_d()->metadata();
	for (unsigned int i = 0; i < in.planes().size(); i++) {
		size_t size = in.planes()[i].size();
		if (out.planes()[i].size() < size)
			return -EINVAL;

		memcpy(out.planes()[i].data(), in.planes()[i].data(), size);
		metadata.planes()[i].bytesused = size;
	}

	return 0;
}

/*
 * The PIX node runs continuously on the internal buffers. Each frame fills the
 * oldest pending request, or is dropped when none is pending.
 */
void CamssCameraData::imageBufferReady(FrameBuffer *buffer)
{
	const FrameMetadata &metadata = buffer->metadata();

	/* Stop and failure handling own the pending requests. */
	if (metadata.status == FrameMetadata::FrameCancelled || !running_)
		return;

	latestPix_ = metadata.sequence;

	/* A stalled raw line must not hold back every later request. */
	if (rawSide_) {
		for (size_t n = camss::rawWaitsExpired(rawWaits_, metadata.timestamp); n; n--) {
			LOG(Camss, Warning) << "No raw frame for PIX frame "
					    << rawWaits_.front().sequence;
			endRawWait(rawWaits_.begin(), FrameMetadata::FrameError);
		}
		completeHeldRequests();
	}

	/*
	 * A raw frame that is not there by the next PIX frame is lost. Jobs
	 * from before a failure of the BPS still wait for theirs.
	 */
	if (!ipeJobs_.empty()) {
		for (IpeJob &job : ipeJobs_)
			job.rawDue = false;
		ipeRun();
	}

	if (metadata.sequence < 2)
		LOG(Camss, Debug) << sensor_->model() << " image completion "
				  << metadata.sequence << ", status " << metadata.status
				  << ", pending requests " << pendingRequests_.size();

	/*
	 * The RDI line has no frame start events: the end of a frame stands
	 * for the start of the next. Buffer completion can lag the sensor by
	 * any number of frames, so the frame a sensor write lands in would be
	 * unknown: raw streams take the sensor controls at start() only (see
	 * queueRequestDevice()), and this just advances DelayedControls.
	 */
	if (raw_ && ipa_) {
		frameStarted(metadata.sequence + 1);
		if (!running_)
			return;
	}

	if (faceDetector_ && metadata.status == FrameMetadata::FrameSuccess) {
		const auto &y = imageMaps_.at(buffer)->planes()[0];
		size_t used = metadata.planes().empty() ? 0 : metadata.planes()[0].bytesused;
		int ret = used > y.size() ? -EINVAL : faceDetector_->submit(metadata.sequence, y.first(used));
		if (ret) {
			LOG(Camss, Warning) << "Disabling face detector: " << strerror(-ret);
			faceDetector_.reset();
		}
	}

	if (afEnabled_ && metadata.status == FrameMetadata::FrameSuccess)
		startFocus(buffer);

	if (rawImport_) {
		pixReady_.push_back(buffer);
		matchRaw();
		return;
	}

	deliverImage(buffer);
}

/* Give a PIX frame to the oldest pending request. */
void CamssCameraData::deliverImage(FrameBuffer *buffer)
{
	const FrameMetadata &metadata = buffer->metadata();

	std::optional<camss::FixedControls::Values> fixed;
	if (fixedTiming() && !pendingRequests_.empty()) {
		fixed = fixedControls_.take(metadata.sequence);
		if (!fixedControls_.valid()) {
			LOG(Camss, Error) << "Fixed request/frame association lost; capture stopped";
			fail();
			return;
		}
	}

	/*
	 * A raw-only request beside the PIX stream (ZSL-like): its PIX frame
	 * only matches the raw frame and labels the metadata; no IPE job.
	 */
	if (rawSide_ && !pendingRequests_.empty() &&
	    !pendingRequests_.front()->findBuffer(&stream_)) {
		Request *request = pendingRequests_.front();
		pendingRequests_.pop_front();
		bindRaw(request, metadata.sequence, metadata.timestamp);
		if (digitalGainUnity_)
			request->_d()->metadata().set(controls::DigitalGain, 1.0f);
		addMetadata(metadata.sequence, &request->_d()->metadata());
		focusRequest(buffer, request);
		heldRequests_.emplace_back(request, metadata.sequence);
		completeHeldRequests();
		if (!running_)
			return;
		requeueImage(buffer);
		return;
	}

	/* Without a free IPE slot the frame is dropped, as without a request. */
	if (ipeActive_ && metadata.status == FrameMetadata::FrameSuccess) {
		if (!pendingRequests_.empty() && ipeJobs_.size() < camss::kIpeQueueDepth) {
			Request *request = pendingRequests_.front();
			pendingRequests_.pop_front();
			bindRaw(request, metadata.sequence, metadata.timestamp);
			focusRequest(buffer, request);
			ipeJobs_.push_back({ buffer, request, request->findBuffer(&stream_),
					     metadata.sequence, metadata.timestamp });
			if (bpsActive_) {
				ipeJobs_.back().raw = takeRaw(metadata.timestamp);
				ipeJobs_.back().rawDue = !ipeJobs_.back().raw;
			}
			ipe_->prepare(buffer);
			ipeRun();
			return;
		}

		LOG(Camss, Debug) << "Dropping frame " << metadata.sequence
				  << (pendingRequests_.empty() ? ": no pending request"
							       : ": IPE busy");
		requeueImage(buffer);
		return;
	}

	if (!pendingRequests_.empty() && (!fixedTiming() || fixed)) {
		Request *request = pendingRequests_.front();
		pendingRequests_.pop_front();
		bindRaw(request, metadata.sequence, metadata.timestamp);

		FrameBuffer *output = request->findBuffer(&stream_);
		FrameMetadata &outputMetadata = output->_d()->metadata();
		outputMetadata.sequence = metadata.sequence;
		outputMetadata.timestamp = metadata.timestamp;
		outputMetadata.status = FrameMetadata::FrameError;

		if (metadata.status == FrameMetadata::FrameSuccess) {
			int ret = copyFrame(buffer, output);
			if (ret)
				LOG(Camss, Error)
					<< "Failed to copy frame " << metadata.sequence
					<< ": " << strerror(-ret);
			else
				outputMetadata.status = FrameMetadata::FrameSuccess;
		}

		/*
		 * The matched driver timestamps DMA completion (EOF), not exposure
		 * start. Preserve FrameMetadata::timestamp without manufacturing a
		 * SensorTimestamp by subtracting exposure from an EOF timestamp.
		 * A future SOF/sensor-delay mapping needs hardware validation.
		 */
		if (fixedTiming()) {
			utils::Duration exposure = fixed->exposure * lineDuration_;
			request->_d()->metadata().set(controls::ExposureTime,
					static_cast<int32_t>(exposure.get<std::micro>()));
			request->_d()->metadata().set(controls::AnalogueGain,
					static_cast<float>(camss::sensorGain(gainModel_, fixed->gain)));
		}
		if (digitalGainUnity_)
			request->_d()->metadata().set(controls::DigitalGain, 1.0f);
		pipe()->completeBuffer(request, output);
		if (ipa_) {
			addMetadata(metadata.sequence, &request->_d()->metadata());
			focusRequest(buffer, request);
			heldRequests_.emplace_back(request, metadata.sequence);
			completeHeldRequests();
		} else {
			pipe()->completeRequest(request);
		}
	} else {
		LOG(Camss, Debug)
			<< "Dropping frame " << metadata.sequence
			<< ": no pending request";
	}

	requeueImage(buffer);
}

/*
 * Give a request the raw frame of its PIX frame: a waiting one that completed
 * within the tolerance, else the next one to complete. Raw frames complete in
 * order, so a waiting frame older than this PIX frame matches no later
 * request, and a newer one means this frame's raw frame was lost.
 */
void CamssCameraData::bindRaw(Request *request, uint32_t sequence, uint64_t timestamp)
{
	if (!rawSide_ || !request->findBuffer(&rawStream_))
		return;

	if (rawImport_) {
		FrameBuffer *raw = request->findBuffer(&rawStream_);
		FrameMetadata &metadata = raw->_d()->metadata();
		metadata.status = rawDone_.front().valid ? FrameMetadata::FrameSuccess
							 : FrameMetadata::FrameError;
		metadata.sequence = sequence;
		metadata.timestamp = timestamp;
		rawDone_.pop_front();
		pipe()->completeBuffer(request, raw);
		return;
	}

	rawWaits_.push_back({ request, sequence, timestamp });
	auto wait = std::prev(rawWaits_.end());

	FrameBuffer *raw = takeRaw(timestamp);
	/* A failure ended the waits, this one too. */
	if (!running_)
		return;

	if (raw) {
		finishRaw(wait, raw);
	} else if (!rawReady_.empty()) {
		LOG(Camss, Warning) << "No raw frame for PIX frame " << sequence;
		endRawWait(wait, FrameMetadata::FrameError);
	}
}

/* The waiting raw frame that ended at \a timestamp, if any. Older ones go back. */
FrameBuffer *CamssCameraData::takeRaw(uint64_t timestamp)
{
	while (running_ && !rawReady_.empty()) {
		FrameBuffer *raw = rawReady_.front();
		if (raw->metadata().timestamp > timestamp + kRawSideToleranceNs)
			break;

		rawReady_.pop_front();
		if (raw->metadata().timestamp + kRawSideToleranceNs >= timestamp)
			return raw;
		requeueRaw(raw);
	}

	return nullptr;
}

/* Let RDI0 write into the buffer of a request. */
int CamssCameraData::queueRaw(Request *request)
{
	FrameBuffer *raw = request->findBuffer(&rawStream_);
	if (!raw)
		return 0;

	int ret = rawVideo_->queueBuffer(raw);
	if (!ret)
		rawGuard_.queued(std::chrono::nanoseconds(
			std::chrono::steady_clock::now().time_since_epoch()).count());
	return ret;
}

/*
 * Pair the waiting PIX frames with the pending requests, whose raw frames
 * complete in request order. A request whose raw frame is not usable gets its
 * PIX frame all the same. One whose PIX frame is lost is cancelled: with the
 * next PIX frame, all later raw frames would be one behind.
 */
void CamssCameraData::matchRaw()
{
	while (running_ && !pixReady_.empty()) {
		FrameBuffer *pix = pixReady_.front();
		const bool pending = !pendingRequests_.empty();
		const bool raw = pending && pendingRequests_.front()->findBuffer(&rawStream_);

		/* An IPE behind by its whole queue loses the frame, the raw one too. */
		switch (camss::rawStep(pending, raw,
				       rawDone_.empty() ? 0 : rawDone_.front().timestamp,
				       pix->metadata().timestamp, kRawSideToleranceNs,
				       pixReady_.size() <= kRawSideHeld,
				       ipeActive_ && ipeJobs_.size() >= camss::kIpeQueueDepth)) {
		case camss::RawStep::Wait:
			return;
		case camss::RawStep::CancelRequest: {
			LOG(Camss, Debug) << "No picture for a raw frame around "
					  << pix->metadata().sequence;
			Request *request = pendingRequests_.front();
			pendingRequests_.pop_front();
			rawDone_.pop_front();
			pipe()->cancelRequest(request);
			break;
		}
		case camss::RawStep::DropPix:
			LOG(Camss, Debug) << "Dropping frame " << pix->metadata().sequence
					  << " beside the raw stream";
			pixReady_.pop_front();
			requeueImage(pix);
			break;
		case camss::RawStep::Deliver:
			pixReady_.pop_front();
			deliverImage(pix);
			break;
		}
	}
}

/*
 * A raw frame completes the oldest waiting request within the tolerance.
 * Waiting requests older than it lost their raw frame. Without a match the
 * frame waits for its PIX frame, the oldest one going back to the node.
 */
void CamssCameraData::rawBufferReady(FrameBuffer *buffer)
{
	if (!rawSide_) {
		imageBufferReady(buffer);
		return;
	}

	const FrameMetadata &metadata = buffer->metadata();
	if (metadata.status == FrameMetadata::FrameCancelled || !running_)
		return;
	if (rawImport_) {
		bool valid = rawGuard_.completed(metadata.timestamp) &&
			     metadata.status == FrameMetadata::FrameSuccess;
		if (!valid)
			LOG(Camss, Debug) << "Raw frame " << metadata.sequence << " is not usable";
		rawDone_.push_back({ buffer->request(), metadata.timestamp, valid });
		matchRaw();
		return;
	}
	if (metadata.status != FrameMetadata::FrameSuccess) {
		requeueRaw(buffer);
		return;
	}

	uint64_t timestamp = metadata.timestamp;
	for (IpeJob &job : ipeJobs_) {
		if (job.rawDue && timestamp + kRawSideToleranceNs >= job.timestamp &&
		    timestamp <= job.timestamp + kRawSideToleranceNs) {
			job.raw = buffer;
			job.rawDue = false;
			ipeRun();
			return;
		}
	}

	bool matched = false;
	while (!rawWaits_.empty()) {
		auto wait = rawWaits_.begin();
		if (wait->timestamp + kRawSideToleranceNs < timestamp) {
			LOG(Camss, Warning) << "No raw frame for PIX frame " << wait->sequence;
			endRawWait(wait, FrameMetadata::FrameError);
			continue;
		}
		if (wait->timestamp <= timestamp + kRawSideToleranceNs) {
			finishRaw(wait, buffer);
			matched = true;
		}
		break;
	}

	if (!matched && running_) {
		rawReady_.push_back(buffer);
		if (rawReady_.size() > kRawSideHeld) {
			FrameBuffer *oldest = rawReady_.front();
			rawReady_.pop_front();
			requeueRaw(oldest);
		}
	}

	completeHeldRequests();
}

/* Copy a raw frame into the request buffer of its PIX frame. */
void CamssCameraData::finishRaw(std::deque<RawWait>::iterator wait, FrameBuffer *raw)
{
	const FrameMetadata &metadata = raw->metadata();
	int ret = copyFrame(raw, wait->request->findBuffer(&rawStream_));
	if (ret)
		LOG(Camss, Error) << "Failed to copy the raw frame of PIX frame "
				  << wait->sequence << ": " << strerror(-ret);
	LOG(Camss, Debug) << "Raw frame " << metadata.sequence << " for PIX frame "
			  << wait->sequence << ", completion skew "
			  << (static_cast<int64_t>(metadata.timestamp) -
			      static_cast<int64_t>(wait->timestamp)) / 1000 << " us";

	endRawWait(wait, ret ? FrameMetadata::FrameError : FrameMetadata::FrameSuccess);
	requeueRaw(raw);
}

/* Complete a request's raw buffer, numbered and timed as its PIX frame. */
void CamssCameraData::endRawWait(std::deque<RawWait>::iterator wait,
				 FrameMetadata::Status status)
{
	Request *request = wait->request;
	FrameBuffer *output = request->findBuffer(&rawStream_);
	FrameMetadata &metadata = output->_d()->metadata();
	metadata.sequence = wait->sequence;
	metadata.timestamp = wait->timestamp;
	metadata.status = status;

	rawWaits_.erase(wait);
	pipe()->completeBuffer(request, output);
}

void CamssCameraData::requeueRaw(FrameBuffer *raw)
{
	if (!running_)
		return;

	int ret = rawVideo_->queueBuffer(raw);
	if (ret) {
		LOG(Camss, Error) << "Failed to requeue raw buffer: " << strerror(-ret);
		fail();
	}
}

void CamssCameraData::paramsBufferReady(FrameBuffer *buffer)
{
	const FrameMetadata &metadata = buffer->metadata();

	switch (metadata.status) {
	case FrameMetadata::FrameSuccess:
		LOG(Camss, Debug)
			<< "ISP parameters applied from frame " << metadata.sequence
			<< " digital " << paramsMetadata_.get(controls::debug::IspDigitalGain).value_or(1.0f);
		if (auto gains = paramsMetadata_.get(controls::ColourGains))
			LOG(Camss, Debug) << "ISP acknowledged WB frame " << metadata.sequence
				<< " gains=" << (*gains)[0] << "," << (*gains)[1];
		break;
	case FrameMetadata::FrameError:
		LOG(Camss, Error) << "ISP parameters failed";
		break;
	default:
		break;
	}

	/* Stop owns cancelled buffers and resets the state. */
	if (!ipa_ || metadata.status == FrameMetadata::FrameCancelled || !running_)
		return;

	paramsBusy_ = false;
	paramsQueued_ = false;
	if (metadata.status == FrameMetadata::FrameSuccess) {
		if (metadata.sequence < paramsFrame_)
			LOG(Camss, Warning) << "ISP parameters from frame " << metadata.sequence
					    << ", expected from " << paramsFrame_ << " on";
		appliedParams_.emplace_back(metadata.sequence, std::move(paramsMetadata_));
		if (appliedParams_.size() > kParamsHistory)
			appliedParams_.pop_front();
	}

	if (lateStats_)
		processStats(std::exchange(lateStats_, nullptr));
	ipeRun();
	completeHeldRequests();
	if (!digitalSchedule_.empty() && digitalSchedule_.begin()->first <= nextFrame_)
		queueParams();
}

/*
 * Complete the held requests, in order, with the colour metadata of the
 * latest parameters whose first frame is not after theirs. While that is open
 * they wait, unless the stream stopped.
 */
void CamssCameraData::completeHeldRequests()
{
	while (!heldRequests_.empty()) {
		auto [request, sequence] = heldRequests_.front();
		if (running_ && paramsLate(sequence))
			break;
		/* A raw stream buffer completes with its own frame. */
		if (request->hasPendingBuffers())
			break;
		/* Nor before its focus measure (focusMeasured()). */
		if (running_ && std::any_of(focusWaits_.begin(), focusWaits_.end(),
					    [request = request](const auto &wait) {
						    return wait.second.request == request;
					    }))
			break;
		/* A picture from the IPE needs its statistics for LiveTone only. */
		if (running_ && (ipeActive_ ? liveTone_ : rawSide_ && request->findBuffer(&rawStream_)) &&
		    gcamExpired_ != sequence &&
		    camss::awaitGcam(sequence, latestPix_, statsMetadata_, request->_d()->metadata())) {
			LOG(Camss, Debug) << "Waiting for same-frame AE on PIX " << sequence;
			if (!gcamTimer_.isRunning())
				gcamTimer_.start(std::chrono::seconds(1));
			break;
		}
		gcamTimer_.stop();
		heldRequests_.pop_front();

		for (auto it = appliedParams_.rbegin(); it != appliedParams_.rend(); ++it) {
			if (it->first <= sequence) {
				request->_d()->metadata().merge(it->second);
				break;
			}
		}
		/*
		 * The sensor digital gain is unity: the total is the ISP's. A
		 * raw-only request has no ISP output and keeps 1.0.
		 */
		ControlList &metadata = request->_d()->metadata();
		if (running_)
			camss::reportGcam(sequence, statsMetadata_, &metadata);
		if (digitalGainUnity_ && request->findBuffer(&stream_))
			metadata.set(controls::DigitalGain,
				     metadata.get(controls::debug::IspDigitalGain).value_or(1.0f));
		auto ccm = ipeCcms_.extract(request);
		if (!ccm.empty())
			request->_d()->metadata().set(controls::ColourCorrectionMatrix,
						      Span<const float, 9>(ccm.mapped()));

		pipe()->completeRequest(request);
	}
}

void CamssCameraData::gcamWaitExpired()
{
	if (!running_ || heldRequests_.empty())
		return;

	gcamExpired_ = heldRequests_.front().second;
	LOG(Camss, Warning) << "No statistics for PIX frame " << *gcamExpired_;
	completeHeldRequests();
}

/*
 * Update the AE/AWB modes from request controls, as the IPA does, and report
 * them in \a metadata if given. A request reports the modes in force from it
 * on.
 */
void CamssCameraData::reportModes(const ControlList &controls, ControlList *metadata)
{
	const auto aeEnable = controls.get(controls::AeEnable);
	const auto exposureMode = controls.get(controls::ExposureTimeMode);
	const auto gainMode = controls.get(controls::AnalogueGainMode);
	const auto awbEnable = controls.get(controls::AwbEnable);

	if (exposureMode)
		exposureAuto_ = *exposureMode == controls::ExposureTimeModeAuto;
	else if (aeEnable)
		exposureAuto_ = *aeEnable;
	if (gainMode)
		gainAuto_ = *gainMode == controls::AnalogueGainModeAuto;
	else if (aeEnable)
		gainAuto_ = *aeEnable;
	if (awbEnable)
		awbAuto_ = *awbEnable;
	liveTone_ = controls.get(controls::debug::LiveTone).value_or(liveTone_);
	const auto afMode = controls.get(controls::AfMode);
	if (afEnabled_ && afMode &&
	    (*afMode == controls::AfModeAuto || *afMode == controls::AfModeContinuous ||
	     (*afMode == controls::AfModeManual && ipaControls_.count(&controls::LensPosition))))
		afMode_ = *afMode;
	const auto afPause = controls.get(controls::AfPause);
	if (afMode_ != controls::AfModeContinuous)
		afPaused_ = false;
	else if (afPause)
		afPaused_ = *afPause != controls::AfPauseResume;
	if (afEnabled_ && afRegion_.update(controls)) {
		afWindow_ = {};
		/* A worker measuring the old window still owns its buffer. */
		for (auto &[buffer, wait] : focusWaits_)
			wait.lens.reset();
	}

	if (!metadata)
		return;

	metadata->set(controls::ExposureTimeMode,
		      exposureAuto_ ? controls::ExposureTimeModeAuto
				    : controls::ExposureTimeModeManual);
	metadata->set(controls::AnalogueGainMode,
		      gainAuto_ ? controls::AnalogueGainModeAuto
				: controls::AnalogueGainModeManual);
	metadata->set(controls::AwbEnable, awbAuto_);
	if (afEnabled_) {
		metadata->set(controls::AfMode, afMode_);
		afRegion_.report(metadata);
	}
}

/* Report the sensor settings in effect for a frame. */
void CamssCameraData::addMetadata(uint32_t sequence, ControlList *metadata)
{
	ControlList sensorCtrls = delayedCtrls_->get(sequence);
	int32_t lines = sensorCtrls.get(V4L2_CID_EXPOSURE).get<int32_t>();
	int32_t code = sensorCtrls.get(V4L2_CID_ANALOGUE_GAIN).get<int32_t>();
	utils::Duration exposureTime = lines * lineDuration_;

	metadata->set(controls::ExposureTime,
		      static_cast<int32_t>(exposureTime.get<std::micro>()));
	metadata->set(controls::AnalogueGain,
		      static_cast<float>(camss::sensorGain(gainModel_, code)));
	/* For the stabiliser, which follows the hand from row to row. */
	metadata->set(controls::draft::SensorRollingShutterSkew,
		      static_cast<int64_t>((mode_.sensorSize.height - 1) * lineDuration_.get<std::nano>()));
	if (sensorCtrls.contains(V4L2_CID_VBLANK)) {
		int32_t vblank = sensorCtrls.get(V4L2_CID_VBLANK).get<int32_t>();
		utils::Duration frameDuration = (mode_.sensorSize.height + vblank) * lineDuration_;
		metadata->set(controls::FrameDuration,
			      static_cast<int64_t>(frameDuration.get<std::micro>()));
	}

	/* Face rectangles can be held. Google AE guidance is frame-specific. */
	for (auto it = statsMetadata_.rbegin(); it != statsMetadata_.rend(); ++it) {
		if (it->first <= sequence) {
			if (auto faces = it->second.get(controls::draft::FaceDetectFaceRectangles))
				metadata->set(controls::draft::FaceDetectFaceRectangles, *faces);
			if (auto changes = it->second.get(controls::debug::AfSceneChanges))
				metadata->set(controls::debug::AfSceneChanges, *changes);
			break;
		}
	}

	if (!afEnabled_)
		return;

	/* The IPA state as of the latest frame it processed, not this one. */
	metadata->set(controls::AfState, afState_);
	if (ipaControls_.count(&controls::AfPause))
		metadata->set(controls::AfPauseState, camss::afPauseState(afPaused_, afState_));
	if (auto lens = lensAt(sequence)) {
		metadata->set(controls::debug::LensCode, lens->second.code);
		if (!std::isnan(lens->second.position))
			metadata->set(controls::LensPosition, lens->second.position);
	}
}

/* The lens place written last at or before a frame start, with the time of the write */
const std::pair<double, CamssCameraData::Lens> *CamssCameraData::lensAt(uint32_t sequence) const
{
	for (auto it = lensHistory_.rbegin(); it != lensHistory_.rend(); ++it) {
		if (it->first <= sequence)
			return &*it;
	}

	return nullptr;
}

/*
 * Measure the focus of a captured frame on the worker thread, in its internal
 * buffer as the request buffer may be uncached, with the lens code the frame
 * was exposed with (focusMeasured()).
 */
void CamssCameraData::startFocus(FrameBuffer *buffer)
{
	auto it = imageMaps_.find(buffer);
	if (it == imageMaps_.end())
		return;

	uint32_t sequence = buffer->metadata().sequence;
	/* What the BF statistics do not measure is measured on PIX. */
	Rectangle roi = afRegion_.mapped(mode_.outputSize);
	if (afBaf_ && afMeasured_) {
		if (auto lens = lensAt(sequence))
			ipa_->processFocus(sequence, NAN, lens->second.code, sequence - lens->first);
		return;
	}
	if (!roi.isNull() && !afWindow_.isNull())
		roi = afWindow_;

	/*
	 * One measure at a time, so that measures cannot hold more PIX buffers
	 * when they fall behind: the IPA gets fewer values, and the
	 * request of a skipped frame has no FocusMeasure.
	 */
	if (!focusWaits_.empty()) {
		LOG(Camss, Debug) << "Focus measure of frame " << sequence << " skipped";
		return;
	}


	if (!focusWorker_) {
		focusWorker_ = std::make_unique<camss::FocusWorker>();
		focusWorker_->measured.connect(this, &CamssCameraData::focusMeasured);
	}

	FocusWait wait{ sequence, std::nullopt, nullptr, false };
	if (auto lens = lensAt(sequence))
		wait.lens = { lens->second.code, sequence - lens->first };
	focusWaits_[buffer] = wait;
	focusWorker_->measure(sequence, buffer, it->second->planes()[0],
			      mode_.outputSize, stride_, roi);
}

/*
 * Pass a frame's focus measure to the IPA and to the request that took the
 * frame, then release what waited for it.
 */
void CamssCameraData::focusMeasured(uint32_t sequence, FrameBuffer *buffer,
				    double measure)
{
	auto it = focusWaits_.find(buffer);
	if (it == focusWaits_.end() || it->second.sequence != sequence)
		return;
	FocusWait wait = it->second;
	focusWaits_.erase(it);
	/* Stop and failure handling own the buffers and requests. */
	if (!running_)
		return;

	if (wait.lens)
		ipa_->processFocus(sequence, measure, wait.lens->first, wait.lens->second);
	if (wait.request)
		wait.request->_d()->metadata().set(controls::debug::FocusMeasure,
						   static_cast<float>(measure));
	if (wait.requeue)
		requeueImage(buffer);
	completeHeldRequests();
}

/* Report a frame's focus measure in the request that took the frame. */
void CamssCameraData::focusRequest(FrameBuffer *buffer, Request *request)
{
	auto it = focusWaits_.find(buffer);
	if (it != focusWaits_.end())
		it->second.request = request;
}

/* Return a PIX buffer to the PIX node, after its focus measure read it. */
void CamssCameraData::requeueImage(FrameBuffer *buffer)
{
	auto it = focusWaits_.find(buffer);
	if (it != focusWaits_.end()) {
		it->second.requeue = true;
		return;
	}

	int ret = capture()->queueBuffer(buffer);
	if (ret) {
		LOG(Camss, Error) << "Failed to requeue capture buffer: " << strerror(-ret);
		fail();
	}
}

/*
 * Pass each frame's statistics to the IPA with the sensor controls in effect
 * for that frame. Failed or out of order statistics are skipped, holding the
 * current settings.
 */
void CamssCameraData::statsBufferReady(FrameBuffer *buffer)
{
	const FrameMetadata &metadata = buffer->metadata();

	if (metadata.status == FrameMetadata::FrameCancelled || !running_)
		return;

	if (metadata.status != FrameMetadata::FrameSuccess ||
	    (lastStatsSequence_ && metadata.sequence <= *lastStatsSequence_)) {
		LOG(Camss, Debug)
			<< "Skipping statistics of frame " << metadata.sequence;
		statsProcessed(buffer->cookie());
		return;
	}

	if (statsObserver_.enabled()) {
		auto it = statsObserverMaps_.find(buffer);
		if (it != statsObserverMaps_.end() && metadata.planes().size() == 1) {
			const auto &plane = it->second->planes()[0];
			size_t bytes = metadata.planes()[0].bytesused;
			statsObserver_.record(metadata.sequence, buffer->cookie(), metadata.timestamp,
					      bytes <= plane.size() ? plane.data() : nullptr, bytes);
		} else {
			statsObserver_.record(metadata.sequence, buffer->cookie(), metadata.timestamp,
					      nullptr, 0);
		}
	}
	/* A malformed completion cannot be submitted as a valid IPA plane. */
	if (metadata.planes().size() != 1) {
		statsProcessed(buffer->cookie());
		return;
	}
	if (lastStatsSequence_ && metadata.timestamp > lastStatsTime_)
		framePeriod_ = (metadata.timestamp - lastStatsTime_) /
			       (metadata.sequence - *lastStatsSequence_);
	lastStatsSequence_ = metadata.sequence;
	lastStatsTime_ = metadata.timestamp;
	/*
	 * Submit immediately before the corresponding statistics, in IPA FIFO
	 * order. Even after an FD fault send empty lists to clear stale faces.
	 */
	if (detectFaces_) {
		std::vector<Rectangle> faces;
		if (faceDetector_)
			faces = faceDetector_->faces(metadata.sequence);
		LOG(Camss, Debug) << "FD faces for statistics " << metadata.sequence
				  << ": " << faces.size();
		ipa_->setDetectedFaces(faces);
	}
	/* One frame at a time: the next one ends the wait. */
	if (lateStats_)
		processStats(std::exchange(lateStats_, nullptr));
	if (paramsLate(metadata.sequence)) {
		LOG(Camss, Debug) << "Statistics of frame " << metadata.sequence
				  << " wait for the parameters";
		lateStats_ = buffer;
		return;
	}
	processStats(buffer);
}

/* Pass statistics to the IPA with the exposure and the gains of their frame. */
void CamssCameraData::processStats(FrameBuffer *buffer)
{
	const FrameMetadata &metadata = buffer->metadata();

	ipa_->processStats(metadata.sequence, buffer->cookie(),
			   metadata.planes()[0].bytesused,
			   delayedCtrls_->get(metadata.sequence), metadata.timestamp,
			   appliedParams(metadata.sequence)
				   .get(controls::debug::IspDigitalGain)
				   .value_or(1.0f),
			   gyro_.rate(), gyro_.gravity());
}

/*
 * Pass a phase-detect frame to the IPA, under the number of the image frame it
 * belongs to and with the lens code of that.
 */
void CamssCameraData::pdBufferReady(FrameBuffer *buffer)
{
	const FrameMetadata &metadata = buffer->metadata();

	if (metadata.status == FrameMetadata::FrameCancelled || !running_)
		return;

	if (metadata.status != FrameMetadata::FrameSuccess) {
		pdProcessed(buffer->cookie());
		return;
	}

	std::optional<uint32_t> frame;
	if (lastStatsSequence_)
		frame = camss::pdFrame(metadata.timestamp, *lastStatsSequence_,
				       lastStatsTime_, framePeriod_);
	if (!frame || metadata.planes().size() != 1) {
		pdProcessed(buffer->cookie());
		return;
	}
	LOG(Camss, Debug)
		<< "PD buffer " << metadata.sequence << " is of frame " << *frame << ", "
		<< static_cast<int64_t>(metadata.timestamp - lastStatsTime_) / 1000
		<< " us after statistics " << *lastStatsSequence_;

	const auto lens = lensAt(*frame);
	ipa_->processPd(*frame, buffer->cookie(), metadata.planes()[0].bytesused, pdStride_,
			lens ? lens->second.code : -1, lens ? *frame - lens->first : 0);
}

void CamssCameraData::pdProcessed(uint32_t bufferId)
{
	if (!running_)
		return;

	auto it = std::find_if(pdBuffers_.begin(), pdBuffers_.end(),
			       [&](const std::unique_ptr<FrameBuffer> &buffer) {
				       return buffer->cookie() == bufferId;
			       });
	if (it == pdBuffers_.end())
		return;

	int ret = pdVideo_->queueBuffer(it->get());
	if (ret)
		LOG(Camss, Error)
			<< "Failed to requeue phase-detect buffer: " << strerror(-ret);
}

void CamssCameraData::statsProcessed(uint32_t bufferId)
{
	if (!running_)
		return;

	auto it = std::find_if(statsBuffers_.begin(), statsBuffers_.end(),
			       [&](const std::unique_ptr<FrameBuffer> &buffer) {
				       return buffer->cookie() == bufferId;
			       });
	if (it == statsBuffers_.end())
		return;

	/*
	 * Without statistics AE and AWB hold, the capture continues. Not after
	 * -EIO: the driver errors this queue only with the capture queues.
	 */
	int ret = stats_->queueBuffer(it->get());
	if (ret) {
		LOG(Camss, Error)
			<< "Failed to requeue statistics buffer: " << strerror(-ret);
		if (ret == -EIO) {
			fail();
			return;
		}
	}

	queueParams();
}

void CamssCameraData::metadataReady(uint32_t frame, const ControlList &metadata)
{
	if (!running_)
		return;

	statsMetadata_.emplace_back(frame, metadata);
	if (statsMetadata_.size() > kParamsHistory)
		statsMetadata_.pop_front();

	if (ipeActive_ ? liveTone_ : rawSide_)
		completeHeldRequests();
}

/*
 * Keep only the latest IPA sensor controls until the next frame start, so
 * DelayedControls gets at most one update per frame and its history ring
 * cannot overflow with requests queued ahead.
 */
void CamssCameraData::setSensorControls(const ControlList &sensorControls, double digital, bool changed)
{
	if (!running_)
		return;

	pendingDigital_ = digital;
	if (!changed)
		return;

	if (sensorControls_)
		sensorControls_->merge(sensorControls, ControlList::MergePolicy::OverwriteExisting);
	else
		sensorControls_ = sensorControls;
}

void CamssCameraData::frameStarted(uint32_t sequence)
{
	if (failed_)
		return;

	const bool sensorUpdate = sensorControls_ && sensorControls_->contains(V4L2_CID_ANALOGUE_GAIN);
	if (sensorControls_) {
		/* A shorter frame waits one push, see camss::VblankHold. */
		std::optional<int32_t> later = vblankHold_.hold(&*sensorControls_);
		/*
		 * Controls that keep the frame length go into the last push,
		 * whose exposure and gain are still to be written: they take
		 * effect after the sensor's exposure delay, not the VBLANK one,
		 * as the stock AE expects (GABC N_pipe 4, statistics to
		 * exposure). A new frame length still delays all of them.
		 */
		if (!delayedCtrls_->amend(*sensorControls_) &&
		    !delayedCtrls_->push(*sensorControls_)) {
			LOG(Camss, Error) << "Sensor control queue rejected an update";
			fail();
			return;
		}
		sensorControls_.reset();
		if (later) {
			sensorControls_ = ControlList(sensor_->controls());
			sensorControls_->set(V4L2_CID_VBLANK, *later);
		}
	}

	nextFrame_ = sequence + 1;
	frameStartTime_ = vfe_->frameStartTimestamp(sequence);
	if (pendingDigital_) {
		/*
		 * A VBLANK change may force a new slot instead of an amendment.
		 * Pair the ISP multiplier with the actual slot chosen above.
		 * Digital-only changes follow any outstanding sensor change.
		 */
		uint32_t target = digitalSchedule_.empty() ? nextFrame_ : digitalSchedule_.rbegin()->first;
		if (sensorUpdate)
			target = delayedCtrls_->lastEffectiveSequence();
		digitalSchedule_[target] = *pendingDigital_;
		pendingDigital_.reset();
	}
	camss::trimDigitalSchedule(digitalSchedule_, nextFrame_, paramsUpdates_);

	int status = delayedCtrls_->applyControlsWithStatus(sequence);
	if (status) {
		LOG(Camss, Error) << "Sensor control write failed: " << strerror(-status);
		fail();
		return;
	}

	/* The VFE commits at frame end and acknowledges at the next SOF. */
	if (!digitalSchedule_.empty() && digitalSchedule_.begin()->first <= nextFrame_)
		queueParams();

	writeLens();
}

/* Write the lens place the IPA asked for, or leave it to the next frame start. */
void CamssCameraData::writeLens()
{
	/* Rewriting the same code would restart the settle time. */
	if (pendingLens_ && !lensHistory_.empty() &&
	    lensHistory_.back().second.code == pendingLens_->code)
		pendingLens_.reset();
	if (!pendingLens_)
		return;

	double time = nextFrame_ - 1;
	if (!lensHistory_.empty()) {
		const uint64_t now = std::chrono::duration_cast<std::chrono::nanoseconds>(
			utils::clock::now().time_since_epoch()).count();
		auto free = camss::lensWriteTime(lensHistory_.back().first, nextFrame_ - 1,
						 frameStartTime_, now, framePeriod_);
		if (!free)
			return;
		time = *free;
	}

	int ret = sensor_->focusLens()->setFocusPosition(pendingLens_->code);
	if (ret) {
		/* Retried at the next frame start, the IPA waits for it. */
		LOG(Camss, Warning)
			<< "Failed to set the lens to " << pendingLens_->code
			<< ": " << strerror(-ret);
		return;
	}

	LOG(Camss, Debug) << "Lens to " << pendingLens_->code << " at frame " << time;
	lensHistory_.emplace_back(time, *pendingLens_);
	if (lensHistory_.size() > kLensHistory)
		lensHistory_.pop_front();
	pendingLens_.reset();
}

/*
 * Not gated on running_: an isolated IPA's start() update may arrive before
 * start() returns. Stop resets what arrives while it flushes the IPA.
 */
void CamssCameraData::focusUpdated(int32_t afState, int32_t lensCode, float lensPosition,
				   const Rectangle &window, bool measured)
{
	/* Raw streams have no focus measure: the lens holds. */
	if (!afEnabled_)
		return;

	afState_ = afState;
	/* The IPA has it in the sensor mode, the measured picture may be smaller. */
	afWindow_ = camss::rescaled(window, Rectangle(mode_.sensorSize), mode_.outputSize);
	afMeasured_ = measured;
	if (lensCode < 0)
		return;
	pendingLens_ = { lensCode, lensPosition };

	/*
	 * At once, as stock (CAM_ACTUATOR_PACKET_AUTO_MOVE_LENS), but for the first
	 * place of a session and before the time of a write can be told.
	 */
	if (running_ && !lensHistory_.empty() && frameStartTime_ && framePeriod_)
		writeLens();
}

/* Ask the IPA for a live update once the parameters buffer is back. */
void CamssCameraData::queueParams()
{
	if (!paramsUpdates_ || paramsBusy_)
		return;

	paramsBusy_ = true;
	while (!digitalSchedule_.empty() && digitalSchedule_.begin()->first <= nextFrame_) {
		scheduledDigital_ = digitalSchedule_.begin()->second;
		digitalSchedule_.erase(digitalSchedule_.begin());
	}
	const ControlList sensor = delayedCtrls_->get(nextFrame_);
	ipa_->fillParams(paramsBuffers_[0]->cookie(), scheduledDigital_,
			 sensor.get(V4L2_CID_ANALOGUE_GAIN).get<int32_t>(),
			 sensor.get(V4L2_CID_EXPOSURE).get<int32_t>());
}

void CamssCameraData::paramsFilled(uint32_t bufferId, uint32_t bytesused,
				   const ControlList &metadata)
{
	if (!running_ || !paramsBusy_ || bufferId != paramsBuffers_[0]->cookie())
		return;

	/* Nothing changed. */
	if (!bytesused) {
		paramsBusy_ = false;
		return;
	}

	FrameBuffer *buffer = paramsBuffers_[0].get();
	buffer->_d()->metadata().planes()[0].bytesused = bytesused;
	int ret = params_->queueBuffer(buffer);
	if (ret) {
		LOG(Camss, Error)
			<< "Failed to queue ISP parameters, keeping the current ones: "
			<< strerror(-ret);
		paramsUpdates_ = false;
		paramsBusy_ = false;
		return;
	}

	paramsQueued_ = true;
	paramsFrame_ = nextFrame_;
	paramsMetadata_ = metadata;
}

std::unique_ptr<CameraConfiguration>
PipelineHandlerCamss::generateConfiguration(Camera *camera,
					    Span<const StreamRole> roles)
{
	CamssCameraData *data = cameraData(camera);
	std::unique_ptr<CamssCameraConfiguration> config =
		std::make_unique<CamssCameraConfiguration>(data);

	if (roles.empty())
		return config;

	unsigned int raws = std::count(roles.begin(), roles.end(), StreamRole::Raw);
	if (!camss::supportsRoles(roles.size(), raws, data->rawVideo_ != nullptr,
				  data->ipa_ != nullptr)) {
		LOG(Camss, Error) << "Unsupported combination of processed and raw streams";
		return nullptr;
	}

	for (StreamRole role : roles) {
		if (role == StreamRole::Raw) {
			PixelFormat format = data->rawFormat(Transform::Identity);
			std::map<PixelFormat, std::vector<SizeRange>> streamFormats{
				{ format, { SizeRange(data->rawSize_) } },
			};
			StreamConfiguration cfg(streamFormats);
			cfg.pixelFormat = format;
			cfg.size = data->rawSize_;
			cfg.bufferCount = roles.size() == 1 ? kRawBufferCount : kBufferCount;
			cfg.colorSpace = ColorSpace::Raw;
			config->addConfiguration(cfg);
			continue;
		}

		std::vector<SizeRange> sizes;
		for (const camss::PixMode &mode : data->modes_)
			sizes.emplace_back(mode.outputSize);

		std::map<PixelFormat, std::vector<SizeRange>> streamFormats{
			{ formats::NV12, sizes },
		};
		StreamConfiguration cfg(streamFormats);
		cfg.pixelFormat = formats::NV12;
		cfg.size = raws ? data->modes_.back().outputSize
				: data->modes_.front().outputSize;
		cfg.bufferCount = kBufferCount;
		cfg.colorSpace = kPixColorSpace;
		config->addConfiguration(cfg);
		config->still = role == StreamRole::StillCapture;
	}

	if (config->validate() == CameraConfiguration::Invalid)
		return nullptr;

	return config;
}

int PipelineHandlerCamss::configure(Camera *camera, CameraConfiguration *c)
{
	CamssCameraConfiguration *config = static_cast<CamssCameraConfiguration *>(c);
	CamssCameraData *data = cameraData(camera);
	StreamConfiguration &cfg = config->at(config->pixIndex());
	StreamConfiguration *rawCfg = config->rawSide() ? &config->at(1 - config->pixIndex())
							: nullptr;

	data->raw_ = config->raw();
	data->rawSide_ = config->rawSide();
	data->rawImport_ = config->rawSide() && config->mode().scaled();
	data->rawFormat_ = rawCfg ? rawCfg->pixelFormat : cfg.pixelFormat;
	data->rawStride_ = rawCfg ? rawCfg->stride : 0;
	data->mode_ = data->raw_ ? camss::PixMode{ data->rawSize_, data->rawSize_ }
				 : config->mode();
	data->transform_ = config->combinedTransform();
	data->stride_ = cfg.stride;
	data->ipeActive_ = false;
	data->ipeConfigured_ = false;

	int ret = data->setupRoute();
	if (ret)
		return ret;

	/*
	 * Start from the nominal frame duration of the mode, as sensor drivers
	 * keep VBLANK across mode changes and it bounds the exposure range.
	 */
	const ControlInfoMap &sensorControls = data->sensor_->controls();
	auto vblank = sensorControls.find(V4L2_CID_VBLANK);
	if (vblank != sensorControls.end()) {
		ControlList ctrls(sensorControls);
		ctrls.set(V4L2_CID_VBLANK, vblank->second.def());
		ret = data->sensor_->setControls(&ctrls);
		if (ret)
			return ret;
		data->sensor_->device()->updateControlInfo();
	}

	/* The IPE takes the processed stream at the sizes it supports. */
	if (data->ipe_ && !data->raw_ && !data->mode_.fast) {
		/* Without the IPE the stream would lose its colour processing. */
		ret = data->ipe_->recover();
		if (ret)
			return ret;
		const camss::IpeTuning *video = config->still ? nullptr : data->ipeVideoTuning();
		ret = video ? data->configureIpe(*video, false) : -ENOENT;
		if (video && ret)
			LOG(Camss, Warning) << "IPE filters in one size only: " << strerror(-ret);
		if (ret)
			ret = data->configureIpe(data->ipeTuning(data->mode_, config->still),
						 config->still);
		data->ipeActive_ = data->ipeConfigured_ = !ret;
		if (ret) {
			LOG(Camss, Info) << "No IPE colour stage for " << cfg.size
					 << ": " << strerror(-ret);
			data->ipe_->close();
		}
	}

	/* A full size still comes from its raw frame, as in stock. */
	data->bpsActive_ = false;
	if (data->bps_) {
		data->bps_->close();
		if (config->still && data->ipeActive_ && data->ipa_ && !rawCfg &&
		    cfg.size == data->rawSize_ && data->mode_.sensorSize == data->rawSize_ &&
		    data->rawFormat(data->transform_) == formats::SRGGB10_CSI2P &&
		    !data->ipe_->inputGamma().empty()) {
			const unsigned int stride = camss::rawStride(cfg.size.width, 10);
			ret = data->bps_->open(cfg.size, stride);
			if (ret) {
				LOG(Camss, Warning) << "No BPS still stage: " << strerror(-ret);
			} else {
				data->bpsActive_ = data->rawSide_ = true;
				data->rawFormat_ = formats::SRGGB10_CSI2P;
				data->rawStride_ = stride;
			}
		}
	}

	if (data->ipa_) {
		ipa::camss::IPAConfigInfo ipaConfig;
		ret = data->sensor_->sensorInfo(&ipaConfig.sensorInfo);
		if (ret)
			return ret;
		data->faceCrop_ = ipaConfig.sensorInfo.analogCrop;
		ipaConfig.sensorControls = data->sensor_->controls();
		if (data->sensor_->focusLens())
			ipaConfig.lensControls = data->sensor_->focusLens()->controls();
		ipaConfig.ipeColour = data->ipeActive_;
		if (data->ipeActive_)
			ipaConfig.ipeGamma = data->ipe_->inputGamma();
		const char *baf = utils::secure_getenv("LIBCAMERA_CAMSS_BAF");
		/* The fast sensor mode has no phase-detect data. */
		bool hybrid = data->bafAvailable_ && data->pdVideo_ && !data->mode_.fast &&
			      camss::hybridFocusMode(data->sensor_->model(), data->mode_.sensorSize, data->raw_,
						     data->mode_.scaled());
		ipaConfig.useBaf = !data->raw_ && !ipaConfig.lensControls.empty() &&
				    (baf ? !strcmp(baf, "1") : hybrid);
		ipaConfig.liveBaf = data->bafLive_;
		ipaConfig.liveHistogram =
			moduleEnabled("/sys/module/qcom_camss/parameters/titan170_bhist_live") &&
			moduleEnabled(kParamsLiveOption);
		ipaConfig.liveBafWindow = data->bafWindowLive_;
		ipaConfig.requirePdafCalibration = ipaConfig.useBaf && !baf;

		ret = data->ipa_->configure(ipaConfig, &data->ipaControls_);
		if (ret == -ENODATA && ipaConfig.useBaf && !baf) {
			ipaConfig.useBaf = false;
			ipaConfig.requirePdafCalibration = false;
			ret = data->ipa_->configure(ipaConfig, &data->ipaControls_);
		}
		if (ret)
			return ret;
		data->ipaConfig_ = ipaConfig;
		data->afBaf_ = ipaConfig.useBaf;
		data->afRegion_ = camss::AfRegion(data->ipaControls_.count(&controls::AfWindows)
						 ? ipaConfig.sensorInfo.analogCrop : Rectangle{});
	}

	data->updateControlInfo();

	cfg.setStream(&data->stream_);
	if (rawCfg)
		rawCfg->setStream(&data->rawStream_);

	return 0;
}

int PipelineHandlerCamss::exportFrameBuffers(Camera *camera, Stream *stream,
					     std::vector<std::unique_ptr<FrameBuffer>> *buffers)
{
	CamssCameraData *data = cameraData(camera);
	const StreamConfiguration &cfg = stream->configuration();

	if (!data->dmaHeap_.isValid())
		return -ENODEV;

	if (data->raw_ || stream == &data->rawStream_)
		return data->dmaHeap_.exportBuffers(cfg.bufferCount, { cfg.frameSize }, buffers);

	unsigned int lumaSize = cfg.stride * cfg.size.height;
	return data->dmaHeap_.exportBuffers(cfg.bufferCount,
					    { lumaSize, lumaSize / 2 }, buffers);
}

int PipelineHandlerCamss::start(Camera *camera, const ControlList *controls)
{
	CamssCameraData *data = cameraData(camera);
	data->failed_ = false;

	/*
	 * PipeWire starts the camera with a ControlList that has no ID map.
	 * Serialized to the isolated IPA, such a list reads as V4L2 controls
	 * and aborts the worker, so rebuild it on the libcamera controls.
	 */
	ControlList startControls(controls::controls);
	if (controls) {
		for (const auto &[id, value] : *controls)
			startControls.set(id, value);
		controls = &startControls;
	}

	/*
	 * A stream faster than the IPE keeps its colour and tone in the VFE and
	 * loses the IPE's noise reduction. The limit is only known here.
	 */
	bool ipe = data->ipeConfigured_;
	if (ipe && controls) {
		const auto limits = controls->get(controls::FrameDurationLimits);
		if (limits && (*limits)[0] > 0 && (*limits)[0] < kIpeMinFrameDuration) {
			LOG(Camss, Info) << "IPE bypassed: frames of " << (*limits)[0]
					 << " us are too fast for it";
			ipe = false;
		}
	}
	if (ipe != data->ipeActive_) {
		data->ipeActive_ = ipe;
		if (data->ipa_) {
			data->ipaConfig_.ipeColour = ipe;
			int status = data->ipa_->configure(data->ipaConfig_, &data->ipaControls_);
			if (status)
				return status;
		}
	}

	/* The FD input and the statistics grid must have the same orientation. */
	const char *fdNode = utils::secure_getenv("LIBCAMERA_CAMSS_FD_DEVICE");
	if (fdNode && !data->raw_) {
		if (!data->ipa_ || data->transform_ != Transform::Identity ||
		    data->ipaControls_.find(&controls::draft::FaceDetectFaceRectangles) == data->ipaControls_.end())
			return -ENOTSUP;
		auto fd = std::make_unique<camss::FaceDetector>();
		int ret = fd->start(fdNode, data->mode_.outputSize, data->stride_, data->faceCrop_);
		if (ret) {
			LOG(Camss, Error) << "Face detector " << fdNode << ": " << strerror(-ret);
			return ret;
		}
		data->detectFaces_ = true;
		data->faceDetector_ = std::move(fd);
	}

	/* The phase-detect data follows the PIX stream with the IPA only. */
	if (data->pdVideo_ && data->ipa_ && !data->raw_ && !data->mode_.fast &&
	    (data->forcePd_ || (data->afBaf_ && camss::hybridFocusMode(data->sensor_->model(),
								       data->mode_.sensorSize, false,
								       data->mode_.scaled())))) {
		data->pdActive_ = !data->pdVideo_->open();
		if (!data->pdActive_)
			LOG(Camss, Warning) << "No phase-detect data: cannot open "
					    << data->pdVideo_->deviceNode();
	}

	int ret = data->setupRoute();
	if (!ret)
		ret = data->startSensorControls();
	if (!ret)
		ret = data->allocateStream(controls);
	if (!ret && controls)
		ret = data->applyControls(*controls);
	if (!ret && data->ipa_)
		ret = data->startStatistics();
	if (!ret && data->fixedTiming())
		ret = data->startFixedControls();
	if (!ret && data->failed_)
		ret = -EIO;
	LOG(Camss, Info) << "Capture timestamps refer to completion;"
			<< " exposure-start SensorTimestamp is unavailable";
	if (!ret) {
		data->capture()->setDequeueTimeout(std::chrono::seconds(5));
		ret = data->capture()->streamOn();
		LOG(Camss, Debug) << data->sensor_->model() << " "
				  << data->capture()->deviceNode() << " streamOn: " << ret;
	}
	/* The PD RDI starts after PIX and stops before it (releaseStream()). */
	if (!ret && data->pdActive_)
		ret = data->pdVideo_->streamOn();
	/* So does the raw side stream's RDI. */
	if (!ret && data->rawSide_) {
		if (data->rawImport_)
			/* A viewfinder's: it stands still while a raw frame is due. */
			data->rawVideo_->setDequeueTimeout(std::chrono::seconds(2));
		ret = data->rawVideo_->streamOn();
	}
	if (!ret && data->failed_)
		ret = -EIO;

	if (ret) {
		LOG(Camss, Error) << "Failed to start: " << strerror(-ret);
		data->releaseStream();
		return ret;
	}

	data->paramsUpdates_ = data->ipa_ && data->paramsLive_ && !data->raw_;
	data->rawControlsIgnored_ = false;
	data->liveTone_ = false;
	/* As the IPA has it, also without start controls. */
	data->exposureAuto_ = data->gainAuto_ = data->awbAuto_ = true;
	if (data->ipa_ && controls)
		data->reportModes(*controls, nullptr);
	/* For the exposure too: a camera without a focus lens takes it as well, as in stock. */
	if (data->ipa_ && !data->raw_) {
		const char *program = utils::secure_getenv("LIBCAMERA_CAMSS_GYRO");
		if (!(program ? data->gyro_.start(program) : data->gyro_.start()))
			LOG(Camss, Info) << "No motion sensors for the exposure and the autofocus";
	}
	data->running_ = true;
	return 0;
}

void PipelineHandlerCamss::stopDevice(Camera *camera)
{
	CamssCameraData *data = cameraData(camera);

	data->gyro_.stop();
	data->releaseStream();
	/* Their images completed; stop ends the wait for parameters. */
	data->completeHeldRequests();
	data->appliedParams_.clear();
	data->statsMetadata_.clear();
	data->gcamTimer_.stop();
	data->gcamExpired_.reset();
	data->cancelPendingRequests();
}

int PipelineHandlerCamss::queueRequestDevice(Camera *camera, Request *request)
{
	CamssCameraData *data = cameraData(camera);

	/* The base class cancels the request on error. */
	if (!data->running_)
		return -EIO;

	/* Beside the PIX stream, a request may carry the raw buffer alone. */
	if (!request->findBuffer(&data->stream_) &&
	    !(data->rawSide_ && request->findBuffer(&data->rawStream_)))
		return -ENOENT;

	int ret;
	if (!data->fixedTiming()) {
		ret = data->applyControls(request->controls());
	} else {
		ControlList fixed(data->sensor_->controls());
		ret = data->applyControls(request->controls(), &fixed);
		if (!ret) {
			camss::FixedControls::Changes changes;
			if (fixed.contains(V4L2_CID_EXPOSURE))
				changes.exposure = fixed.get(V4L2_CID_EXPOSURE).get<int32_t>();
			if (fixed.contains(V4L2_CID_ANALOGUE_GAIN))
				changes.gain = fixed.get(V4L2_CID_ANALOGUE_GAIN).get<int32_t>();
			if (!data->fixedControls_.queue(changes))
				return -ENOSPC;
		}
	}
	if (ret)
		return ret;

	/*
	 * A raw stream takes the exposure, gain, AE/AWB modes and colour at
	 * start() only: without frame start events the frame a sensor write
	 * lands in is unknown (see imageBufferReady()), and every raw frame
	 * reports the start() colour metadata. Request IPA controls would
	 * make that metadata false, so they are ignored.
	 */
	if (data->ipa_ && data->raw_) {
		const ControlList &controls = request->controls();
		if (!data->rawControlsIgnored_ &&
		    std::any_of(controls.begin(), controls.end(), [&](const auto &ctrl) {
			    return data->ipaControls_.find(ctrl.first) != data->ipaControls_.end();
		    })) {
			LOG(Camss, Warning)
				<< "Raw streams ignore request AE, AWB, colour and focus controls;"
				<< " pass them to start()";
			data->rawControlsIgnored_ = true;
		}
		data->reportModes(ControlList(), &request->_d()->metadata());
	} else if (data->ipa_) {
		data->ipa_->queueRequest(request->controls());
		data->reportModes(request->controls(), &request->_d()->metadata());
	}

	if (data->rawImport_) {
		ret = data->queueRaw(request);
		if (ret)
			return ret;
	}

	data->pendingRequests_.push_back(request);
	return 0;
}

bool PipelineHandlerCamss::acquireDevice(Camera *camera)
{
	CamssCameraData *data = cameraData(camera);

	if (data->video_->open())
		return false;

	if (data->params_ && data->params_->open()) {
		data->video_->close();
		return false;
	}

	if (data->stats_ && data->stats_->open()) {
		data->params_->close();
		data->video_->close();
		return false;
	}

	if (data->rawVideo_ && data->rawVideo_->open()) {
		if (data->stats_)
			data->stats_->close();
		if (data->params_)
			data->params_->close();
		data->video_->close();
		return false;
	}

	return true;
}

void PipelineHandlerCamss::releaseDevice(Camera *camera)
{
	CamssCameraData *data = cameraData(camera);

	if (data->ipe_)
		data->ipe_->close();
	if (data->bps_)
		data->bps_->close();
	if (data->rawVideo_)
		data->rawVideo_->close();
	if (data->stats_)
		data->stats_->close();
	if (data->params_)
		data->params_->close();
	data->video_->close();
}

bool PipelineHandlerCamss::match(DeviceEnumerator *enumerator)
{
	DeviceMatch dm("qcom-camss");
	dm.add("msm_csid0");
	dm.add("msm_vfe0_pix");

	std::shared_ptr<MediaDevice> media = acquireMediaDevice(enumerator, dm);
	if (!media)
		return false;

	/* An earlier instance already registered the cameras and shared it. */
	if (media->shared())
		return false;

	const char *experimental = utils::secure_getenv("LIBCAMERA_CAMSS_EXPERIMENTAL_SENSOR");
	const std::string selection = experimental ? experimental : "";
	std::set<unsigned int> claimedIfe;
	bool registered = false;
	for (MediaEntity *entity : media->entities()) {
		if (entity->function() != MEDIA_ENT_F_CAM_SENSOR)
			continue;

		std::string model = entity->name().substr(0, entity->name().find(' '));
		auto profile = camss::selectSensorProfile(model, selection);
		if (!profile)
			continue;
		if (!claimedIfe.insert(profile->ife).second) {
			LOG(Camss, Warning) << "Not sharing IFE" << profile->ife
					   << " with another supported sensor: " << entity->name();
			continue;
		}

		std::unique_ptr<CamssCameraData> data =
			std::make_unique<CamssCameraData>(this);
		int ret = data->init(media.get(), entity, *profile);
		if (ret) {
			LOG(Camss, Debug) << "No IFE" << profile->ife << " PIX route for "
					  << entity->name() << ": " << strerror(-ret);
			claimedIfe.erase(profile->ife);
			continue;
		}

		const std::string id = data->sensor_->id();
		std::set<Stream *> streams{ &data->stream_ };
		if (data->rawVideo_ && data->ipa_)
			streams.insert(&data->rawStream_);
		std::shared_ptr<Camera> camera =
			Camera::create(std::move(data), id, streams);
		registerCamera(std::move(camera));
		registered = true;
		LOG(Camss, Info) << "Registered " << id << " on CSID" << profile->ife
				 << " and VFE" << profile->ife << " PIX";
	}

	if (!registered)
		return false;

	/* Leave unsupported sensors and unavailable PIX routes to simple. */
	media->share();

	return true;
}

REGISTER_PIPELINE_HANDLER(PipelineHandlerCamss, "camss")

} /* namespace libcamera */
