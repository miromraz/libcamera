/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Pipeline handler for the Qualcomm CAMSS Titan 170 inline ISP (VFE PIX)
 */

#include <algorithm>
#include <fstream>
#include <iomanip>
#include <array>
#include <chrono>
#include <fcntl.h>
#include <cmath>
#include <deque>
#include <map>
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <stdio.h>
#include <string.h>
#include <string>
#include <time.h>
#include <unistd.h>
#include <utility>
#include <vector>

#include <linux/media-bus-format.h>
#include <linux/media.h>
#include <linux/v4l2-controls.h>

#include <libcamera/base/file.h>
#include <libcamera/base/event_notifier.h>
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
#include "libcamera/internal/shared_mem_object.h"
#include "libcamera/internal/v4l2_subdevice.h"
#include "libcamera/internal/v4l2_videodevice.h"

#include "../../../ipa/camss/stock3a_client.h"
#include "camss_faces.h"
#include "camss_full.h"
#include "camss_ipe_preview.h"
#include "camss_isp.h"
#include "camss_fixed_controls.h"
#include "camss_mfnr.h"
#include "camss_multiframe.h"
#include "camss_stats_observer.h"
#include "ife_stock.h"
/* The hardware still backend is shared with the simple pipeline handler. */
#include "../simple/camss_still.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(Camss)

using namespace std::literals::chrono_literals;

namespace {

/*
 * The validated Titan 170 route: CSID0 IPP into the VFE0 PIX line, with the
 * NV12 capture node on the PIX source pad and, with titan170_bhist=1, the
 * QCIS statistics and QCIP parameters nodes on the PIX statistics and
 * parameters pads (camss-vfe.h).
 */
constexpr const char *kCsidEntity = "msm_csid0";
constexpr const char *kVfeEntity = "msm_vfe0_pix";
constexpr unsigned int kVfePadSink = 0;
constexpr unsigned int kVfePadSource = 1;
constexpr unsigned int kVfePadStats = 2;
constexpr unsigned int kVfePadParams = 3;

/*
 * Raw streams take the sensor's largest mode through CSID0 RDI0 into VFE0
 * RDI0, whose node writes MIPI packed Bayer as received. That line has no
 * statistics or frame start events, and the PIX stream needs another sensor
 * mode, so a raw stream runs alone.
 */
constexpr const char *kRdiEntity = "msm_vfe0_rdi0";
constexpr unsigned int kRdiPadSink = 0;
constexpr unsigned int kRdiPadSource = 1;

/*
 * Without titan170_params_live=1 the driver applies parameters at stream
 * start only. The option is read-only once the module is loaded.
 */
constexpr const char *kParamsLiveOption =
	"/sys/module/qcom_camss/parameters/titan170_params_live";

/*
 * With titan170_bf=1 the statistics have stock's AF windows, and
 * titan170_bf_params says the parameters can move them: stock AF can run. Its
 * PD frames come from the sensor's VC1 through CSID0 RDI1 into VFE0 RDI1.
 */
constexpr const char *kBfOption =
	"/sys/module/qcom_camss/parameters/titan170_bf";
constexpr const char *kBfParamsOption =
	"/sys/module/qcom_camss/parameters/titan170_bf_params";
constexpr const char *kPdEntity = "msm_vfe0_rdi1";
/* The parameters take a zoom window for the VFE scaler and crop */
constexpr const char *kCropOption =
	"/sys/module/qcom_camss/parameters/titan170_crop_params";
constexpr Size kPdSize{ 472, 3456 };
constexpr unsigned int kPdBufferCount = 4;
/* PD and statistics of one exposure are stamped closer than this. */
constexpr int64_t kPdMatchNs = 15000000;

/*
 * With titan170_3a=1 the PIX statistics are those stock 3A runs on. The driver
 * then only takes a sensor's full mode, as stock does for its preview and its
 * 1080p video. The video sizes are those of camss::pixModes(), scaled and
 * cropped by the VFE instead of coming from a 16:9 sensor mode. Newer drivers
 * also have them for the main sensor's kWideSensorSize, where Samsung's app
 * records: hasWideStatistics().
 */
constexpr const char *kStock3aOption =
	"/sys/module/qcom_camss/parameters/titan170_3a";
/* The driver has the statistics of all of the phone's sensors, not one. */
constexpr const char *kSensorsOption =
	"/sys/module/qcom_camss/parameters/titan170_sensors";
constexpr Size kStock3aOutputSize{ 1440, 1080 };
constexpr Size kWideSensorSize{ 4624, 2604 };
/* That mode's name in the daemons' sockets */
constexpr const char *kWideCamera = "wide";

std::vector<camss::PixMode> stock3aModes(const Size &sensor)
{
	std::vector<camss::PixMode> modes;
	for (const Size &output : { kStock3aOutputSize, Size{ 1920, 1088 }, Size{ 3840, 2176 } }) {
		if (output.width <= sensor.width && output.height <= sensor.height)
			modes.push_back({ sensor, output });
	}
	return modes;
}

/*
 * Frames captured but not handed out until AE and AWB converge, at most this
 * many (LIBCAMERA_CAMSS_WARMUP, 0 disables), and more while an AF sweep runs.
 */
constexpr unsigned int kWarmupFrames = 45;
constexpr unsigned int kWarmupAfFrames = 90;
/* A still this soon after a converged stream takes its values as they are. */
constexpr std::chrono::seconds kConvergedFor{ 5 };

/*
 * LIBCAMERA_CAMSS_PHOTO=auto takes stills as the Samsung app does (tuning
 * variant samsung): of one raw or merged from several, by the light, see
 * camssmf::PhotoRule. The control HdrMode is the app's setting then. A type in
 * stock's numbers instead is taken in any light, for tests: 0x53 and 0x55 are
 * MFNR of 3 and 5 raws, 0x63 and 0xa2 HDR of 4 and 3 pictures, 0xbc is night.
 *
 * A photo then has the exposure stock's AEC gives one, not the viewfinder's:
 * the same in good light, up to 250 ms in the dark.
 *
 * Night merges 12 raws. Our own: 6 when there is no memory for 12, or if asked.
 */
constexpr unsigned int kNightFrames = 12;
constexpr unsigned int kNightMinFrames = 6;
/* The whole burst has this long, merge apart. */
constexpr std::chrono::seconds kBurstTimeout{ 10 };

/* ISO 100 in sensor gain, measured with stock's manual mode */
constexpr float kIso100Gain = 3.797f;

uint64_t monotonicNow()
{
	struct timespec now;
	clock_gettime(CLOCK_MONOTONIC, &now);
	return now.tv_sec * 1000000000ULL + now.tv_nsec;
}

bool moduleOption(const char *path)
{
	File file(path);
	char value = 'N';
	if (file.open(File::OpenModeFlag::ReadOnly))
		file.read({ reinterpret_cast<uint8_t *>(&value), 1 });
	return value == 'Y';
}

/*
 * With titan170_pix_direct=1 the PIX node imports the request buffers and the
 * hardware writes them: no CPU copy. Otherwise it does not import DMABUFs,
 * the kernel copies each PIX frame into one of these MMAP buffers, and this
 * handler copies it into the request buffer.
 */
constexpr const char *kPixDirectOption =
	"/sys/module/qcom_camss/parameters/titan170_pix_direct";
constexpr unsigned int kInternalBufferCount = 4;

/*
 * LIBCAMERA_CAMSS_CAMERAS=front,uw,macro,depth: those cameras through the PIX
 * path too, with stock's settings and 3A, instead of the simple pipeline
 * handler. Each needs its tuning tree (kIpeTuning-NAME.tree).
 *
 * LIBCAMERA_CAMSS_IPE_PREVIEW=1 runs the preview through IFE full + DS4 + DS16
 * and the persistent IPE session (camss_ipe_preview.h). It needs
 * titan170_pix_direct=1, a driver that writes DS4/DS16 into the room of the
 * format's sizeimage, and the tuning tree that cameras/ipe/n10b-video.py
 * --export writes. The qcom-lrme node, if there, adds the temporal filter.
 */
constexpr const char *kPixDsOption =
	"/sys/module/qcom_camss/parameters/titan170_ds_sizeimage";
constexpr const char *kIpeTuning = "/var/lib/a52q-camera/ipe-video";
/* linux/samsung-ois-mcu.h: a menu on the lens, 0 still, 1 movie */
constexpr uint32_t kCidOisMode = V4L2_CID_USER_BASE + 0x1380;
constexpr const char *kIpeNodeName = "qcom-icp-ipe-video";
constexpr const char *kLrmeNodeName = "qcom-lrme";
/* With the 4 DS and up to 6 request buffers as many as the node keeps mapped */
constexpr unsigned int kIpeIfeBufferCount = 6;
/*
 * LIBCAMERA_CAMSS_FACE_DETECT=1, or the socket's path: as on stock, its face
 * detector sees every viewfinder and video frame it has the time for, whether
 * or not the app asks for the faces (FaceDetectMode), and its result goes to
 * stock's exposure, white balance and focus. Off, nothing of this runs.
 */
constexpr const char *kFaceSocket = "/run/a52q-3a/face.sock";
/* Frames it may take for one before it is given up; the first includes its start. */
constexpr unsigned int kFaceStuckFrames = 150;
/* Stock decisions kept to find the one in force for a frame */
constexpr unsigned int kDecisionHistory = 16;
/* Two slots in the hardware and one retiring, plus what an encoder holds */
constexpr unsigned int kDirectBufferCount = 8;
constexpr unsigned int kBufferCount = 4;
/* A full mode RAW10 frame takes 20 MB. */
constexpr unsigned int kRawBufferCount = 2;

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

std::string findVideoNode(const char *card)
{
	for (unsigned int i = 0; i < 64; i++) {
		std::ifstream f("/sys/class/video4linux/video" + std::to_string(i) + "/name");
		std::string name;
		if (std::getline(f, name) && name == card)
			return "/dev/video" + std::to_string(i);
	}
	return {};
}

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

/* CLOCK_BOOTTIME - CLOCK_MONOTONIC in ns, the time spent suspended */
int64_t bootTimeOffset()
{
	struct timespec mono1, boot, mono2;

	clock_gettime(CLOCK_MONOTONIC, &mono1);
	clock_gettime(CLOCK_BOOTTIME, &boot);
	clock_gettime(CLOCK_MONOTONIC, &mono2);

	int64_t mono = (mono1.tv_sec + mono2.tv_sec) * 500000000LL +
		       (mono1.tv_nsec + mono2.tv_nsec) / 2;
	return boot.tv_sec * 1000000000LL + boot.tv_nsec - mono;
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
		burstTimer_.timeout.connect(this, &CamssCameraData::burstTimeout);
	}

	bool videoUse() const;
	void setOisMode();
	int ipaConfigInfo(ipa::camss::IPAConfigInfo *config);
	int init(MediaDevice *media, MediaEntity *sensor, const camss::SensorProfile &profile);
	void initRaw(MediaDevice *media);
	void initPd(MediaDevice *media);
	int setupPd();
	void pdBufferReady(FrameBuffer *buffer);
	void matchPd();
	void sendStats(FrameBuffer *stats, FrameBuffer *pd);
	int setupRoute();
	bool hasWideStatistics();
	void updateControlInfo();
	int applyControls(const ControlList &controls, ControlList *queued = nullptr);
	bool fixedTiming() const
	{
		return !ipa_ && camss::FixedControls::supportsSensor(sensor_->model());
	}
	int startFixedControls();
	void fixedFrameStarted(uint32_t sequence);
	camss::FixedControls fixedControls_;
	uint64_t fixedFramePeriod_ = 0;
	int allocateStream(const ControlList *controls);
	/* Route, buffers and everything but STREAMON */
	int prepareStream(const ControlList *controls);
	int streamOn();
	int setSensor(ControlList &controls);
	void aeState(bool converged, const std::vector<uint8_t> &decision);
	void warmupFrame();
	void startStill();
	int startStatistics();
	void releaseStream();
	void cancelPendingRequests();

	void imageBufferReady(FrameBuffer *buffer);
	void imageReady(FrameBuffer *buffer);
	void requeueImage(FrameBuffer *buffer);
	void paramsBufferReady(FrameBuffer *buffer);
	void statsBufferReady(FrameBuffer *buffer);
	std::optional<double> processFocus(const FrameBuffer *buffer);
	PixelFormat rawFormat(Transform transform) const;
	/*
	 * Hardware still: a raw_ configuration whose RDI frames go through
	 * BPS -> IPE into an NV12 request buffer.
	 */
	camssstill::Still still_;
	const camssstill::Sensor *stillSensor_ = nullptr;
	bool stillMode_ = false;
	bool enlargeStill_ = false;
	/* Shared PIX warm-up and full sensor RDI for raw and processed shots. */
	bool fullStill_ = false;
	camssbps::BpsParams fullBps_;
	bool wantsFullStill() const
	{
		const char *option = utils::secure_getenv("LIBCAMERA_CAMSS_FULL_SIZE");
		return option && std::string(option) == "native";
	}
	bool nativeRaw_ = false;
	Size nativeSize_;
	utils::Duration previewLine_;
	int applyNativeExposure(ControlList &controls);
	bool wantsEnlargement() const
	{
		const char *option = utils::secure_getenv("LIBCAMERA_CAMSS_FULL_SIZE");
		return option && std::string(option) == "enlarge" &&
		       (stillSensor_ == &camssstill::kMainSensor || stillSensor_ == &camssstill::kFrontSensor);
	}
	bool canEnlarge() const
	{
		if (wantsFullStill())
			return ipa_ && !nativeSize_.isNull() &&
			       camssstill::enlargementAvailable(*stillSensor_, true);
		return wantsEnlargement() && camssstill::enlargementAvailable(*stillSensor_);
	}

	bool stock3a_ = false;
	/*
	 * LIBCAMERA_CAMSS_WIDE=1 with stock 3A: the 16:9 sizes come from the
	 * 4624x2604 mode. Asked for, there, and in use by the current stream.
	 */
	bool wideWanted_ = false;
	std::optional<bool> wideStatistics_;
	bool wide_ = false;
	/* The stock daemon's latest decision, for the still processing */
	std::optional<ipa::camss::Stock3aDecision> decision_;
	bool warming_ = false;
	/* Warming up on the PIX route for a still */
	bool stillPending_ = false;
	bool converged_ = false;
	std::optional<std::chrono::steady_clock::time_point> convergedAt_;
	unsigned int warmFrames_ = 0;
	unsigned int warmLimit_ = 0;
	ControlList startControls_{ controls::controls };

	bool stillCapable() const;
	int processStill(const FrameBuffer *raw, FrameBuffer *output, uint32_t sequence);
	std::optional<camssbps::Shot> stillShot(uint32_t sequence, camssmf::Night *night = nullptr,
						std::optional<unsigned int> taken = {});

	/*
	 * What stock's AEC takes a photo with, as of the end of the viewfinder:
	 * without an EV, then the pictures of an HDR photo but for the last,
	 * which is as bright as the first. Empty without photo types.
	 */
	std::vector<ipa::camss::StockPhoto> exposures_;
	/* The one the sensor has in this raw stream, if any of them */
	std::optional<unsigned int> exposure_;
	void askExposures();
	ControlList photoControls(const ipa::camss::StockPhoto &photo) const;
	bool takeExposure(unsigned int index);

	/*
	 * A still merged from several raws: by the helper before the ICP
	 * (night), or in the ICP, aligned by the helper (MFNR). The first one
	 * is kept: it is the photo when anything goes wrong.
	 */
	camssmf::Helper mergeHelper_;
	camssmf::Mfnr mfnr_{ [this](int first, int next, camssmf::Mfnr::Warp *warp, std::string *error) {
		if (mergeHelper_.align(first, next, camssipe::Photo::kRegWidth,
				       camssipe::Photo::kRegHeight, warp))
			return true;
		*error = mergeHelper_.error();
		return false;
	} };
	/* The ICP failed at it, or its node or tables are missing: no more of them */
	bool mfnrBroken_ = false;
	camssmf::PhotoRule photoRule_;
	/* The control HdrMode, if the app set it */
	std::optional<int32_t> hdrMode_;
	bool mfnrBurst_ = false;
	/*
	 * An HDR photo in the making. Its first raw is the first picture, the
	 * next ones are merged to the last one, then each of the others has
	 * one. Stock takes the last picture last; this way the exposure
	 * changes once less.
	 */
	struct Hdr {
		unsigned int type;
		std::vector<int32_t> evs;
		/* The last picture is an MFNR of so many raws. */
		unsigned int raws;
		std::vector<uint8_t> raw;
		std::vector<uint16_t> lsc;
		double level = 0;
		/* NV12: the pictures, then the merged one */
		std::vector<SharedMem> pictures;
		/* The one that is the photo, as soon as there is any */
		std::optional<unsigned int> result;
	};
	std::optional<Hdr> hdr_;
	FrameBuffer *burstFirst_ = nullptr;
	unsigned int burstFrames_ = 0;
	unsigned int burstCount_ = 0;
	Timer burstTimer_;
	std::chrono::steady_clock::time_point burstStart_;
	unsigned int burstMs() const
	{
		return std::chrono::duration_cast<std::chrono::milliseconds>(
			std::chrono::steady_clock::now() - burstStart_).count();
	}
	/* Frames from before the end of the last merge are too old for the next */
	uint64_t burstAfter_ = 0;
	/* and so many after it have an exposure from before a change */
	unsigned int burstSkip_ = 0;
	bool staleFrame(uint64_t timestamp);
	bool photoTypes() const;
	static unsigned int forcedType();
	void loadMfnr();
	unsigned int photoType(bool log) const;
	bool startBurst(FrameBuffer *buffer, unsigned int type);
	bool startHdr(FrameBuffer *buffer, unsigned int type);
	bool addToHdr(FrameBuffer *buffer);
	FrameBuffer *burstFrame(FrameBuffer *buffer);
	bool addToMfnr(FrameBuffer *buffer);
	void mfnrFailed(const std::string &error);
	void burstTimeout();
	/* PIX and RDI exclude each other on one VFE */
	int disableCsidLinks(const std::vector<MediaLink *> &keep);

	/* The capture node of the configured stream */
	V4L2VideoDevice *capture() const { return raw_ ? rawVideo_.get() : video_.get(); }

	std::unique_ptr<CameraSensor> sensor_;
	camss::SensorProfile profile_;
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
	/* titan170_pix_direct, and whether the current stream uses it */
	bool pixDirect_ = false;
	bool direct_ = false;
	/* Sensor, optional video mux, CSIPHY, CSID, VFE PIX */
	std::vector<MediaLink *> links_;
	std::vector<camss::PixMode> modes_;
	Stream stream_;

	/* The raw route, as links_ but CSID to VFE RDI0, or none */
	std::unique_ptr<V4L2Subdevice> rdi_;
	std::unique_ptr<V4L2VideoDevice> rawVideo_;
	std::vector<MediaLink *> rawLinks_;
	Size rawSize_;

	/* Configuration, a raw one with the full sensor mode in mode_ */
	bool raw_ = false;
	PixelFormat rawFormat_;
	/* A raw stream ignored request IPA controls, logged once per start */
	bool rawControlsIgnored_ = false;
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

	/*
	 * Stock AF, and the PD stream it reads: VFE RDI1 beside the PIX line,
	 * or none. Statistics wait for the PD frame of their exposure.
	 */
	bool stockAf_ = false;
	std::unique_ptr<V4L2Subdevice> pdSubdev_;
	std::unique_ptr<V4L2VideoDevice> pdVideo_;
	MediaLink *pdLink_ = nullptr;
	bool pdRunning_ = false;
	std::vector<std::unique_ptr<FrameBuffer>> pdBuffers_;
	std::deque<FrameBuffer *> pdReady_;
	FrameBuffer *heldStats_ = nullptr;
	/* The PD buffer the IPA holds with a statistics buffer */
	std::map<uint32_t, FrameBuffer *> statsPd_;
	std::optional<float> lensPosition_;

	/*
	 * The single parameters buffer is busy from the IPA fill until its
	 * completion names the first frame using it. Completed metadata is kept
	 * per effective sequence.
	 */
	bool paramsBusy_ = false;
	bool paramsQueued_ = false;
	bool paramsUpdates_ = false;
	ControlList paramsMetadata_;
	std::deque<std::pair<uint32_t, ControlList>> appliedParams_;
	std::optional<uint32_t> lastStatsSequence_;

	/* Direct PIX: map the next request ordinal to its sensor sequence. */
	uint64_t delivered_ = 0;
	uint32_t nextImage_ = 0;
	std::deque<std::pair<uint64_t, ControlList>> pendingWb_;
	std::optional<uint32_t> deferredWbStats_;
	/* AE/AWB modes as of the latest queued request, reported per request */
	camss::AeModes aeModes_;
	bool awbAuto_ = true;
	void reportModes(const ControlList &controls, ControlList *metadata);
	camss::SensorUpdates sensorControls_;
	unsigned int sensorDelay_ = kExposureDelay;

	/*
	 * Autofocus, with a focus lens and the IPA: the latest IPA state, the
	 * lens code to move to and the frames the lens codes were written in.
	 */
	bool afEnabled_ = false;
	bool measureFocus_ = true;	/* what the IPA wants */
	int32_t afState_ = controls::AfStateIdle;
	std::optional<int32_t> pendingLens_;
	/* The frame that started last */
	uint32_t startedFrame_ = 0;
	void moveLens();
	std::deque<std::pair<uint32_t, int32_t>> lensHistory_;
	std::optional<std::pair<int32_t, uint32_t>> lensAt(uint32_t sequence) const;

	/*
	 * Requests whose image completed while a parameters buffer was queued.
	 * Its completion may name their frames, and the poll loop may service
	 * the image node first, so they wait for it.
	 */
	std::deque<std::pair<Request *, uint32_t>> heldRequests_;
	void completeHeldRequests();

	/*
	 * Digital zoom, in pixels of the sensor image: what the application
	 * asked for last, the window in the parameters buffer under way, null
	 * for the whole image, and those in force from a frame on. The CPU
	 * upscales the region in the window.
	 */
	bool cropParams_ = false;
	Rectangle analogCrop_;
	Rectangle zoom_;
	Rectangle paramsWindow_;
	std::deque<std::pair<uint32_t, Rectangle>> windows_;
	Rectangle ipeWindow_;
	Rectangle defaultZoom() const;
	void setZoom(const ControlList &controls);
	Rectangle hardwareWindow() const;
	Rectangle windowAt(uint32_t sequence) const;
	void zoomFrame(uint32_t sequence, FrameBuffer *output, ControlList *metadata);

	/*
	 * The IPE preview, opted in: ipePreview_ for the camera, ipe_ for the
	 * stream running now.
	 */
	bool ipePreview_ = false;
	bool ipe_ = false;
	std::string ipeNode_;
	std::string lrmeNode_;
	/* The camera's tuning tree: stock's IFE settings and those of the IPE */
	std::string tuningName_;
	std::vector<uint8_t> ipeTuning_;
	/* The same for a recording without the IPE, read on first use */
	std::optional<std::vector<uint8_t>> videoTuning_;
	std::unique_ptr<camssipe::Preview> preview_;
	std::unique_ptr<EventNotifier> ipeNotifier_;
	std::unique_ptr<EventNotifier> lrmeNotifier_;
	/* The request a captured IFE buffer in the IPE belongs to */
	struct IpeFrame {
		Request *request;
		uint32_t sequence;
		std::optional<double> measure;
	};
	std::map<FrameBuffer *, IpeFrame> ipeFrames_;
	std::deque<ipa::camss::Stock3aDecision> decisions_;

	std::vector<uint8_t> readTuning(const std::string &name) const;
	bool loadTuning();
	const std::vector<uint8_t> &ifeTuning();
	void initIpePreview();
	int startIpePreview();
	void submitIpe(Request *request, FrameBuffer *ife, int64_t timestamp,
		       std::optional<double> measure);
	void ipeValues(uint32_t sequence, camssipe::Preview::Job *job);
	void ipeReady();
	void ipeDone(void *cookie, bool success);
	void armIpe();
	void deliver(Request *request, FrameBuffer *output, uint32_t sequence,
		     std::optional<double> measure);

	/* The face detector's socket, empty without, and its last result */
	std::string faceSocket_;
	camss::FaceDetector faceDetector_;
	std::unique_ptr<EventNotifier> faceNotifier_;
	camss::Faces faces_;
	unsigned int faceSkipped_ = 0;
	/* The sensor mode's part of the active pixel array */
	Rectangle faceCrop_;
	/* FaceDetectMode as of the latest queued request */
	bool faceReport_ = false;
	void startFaces();
	void submitFaces(const FrameBuffer *buffer);
	void facesReady();
	void dropFaces(const char *reason);
	void reportFaces(ControlList *metadata) const;
	DmaBufAllocator dmaHeap_;

private:
	int initIpa();
	int fillParams(FrameBuffer *buffer);
	void queueParams(uint32_t statsFrame);
	void retryWhiteBalance();
	void paramsFilled(uint32_t bufferId, uint32_t bytesused,
			  const ControlList &metadata);
	void statsProcessed(uint32_t bufferId);
	void setSensorControls(const ControlList &sensorControls, uint32_t applyFrame);
	void focusUpdated(int32_t afState, int32_t lensCode, float lensPosition);
	void frameStarted(uint32_t sequence);
	void addMetadata(uint32_t sequence, ControlList *metadata);
	Span<const uint8_t> readLuma(const FrameBuffer *buffer, std::optional<DmaSyncer> *sync);
	int copyFrame(const FrameBuffer *source, FrameBuffer *output);
	void queuePending();
	int propagateFormat(V4L2Subdevice *subdev, unsigned int sourcePad,
			    V4L2SubdeviceFormat *format, unsigned int sinkPad = 0);
	void fail();
};

class CamssCameraConfiguration : public CameraConfiguration
{
public:
	CamssCameraConfiguration(CamssCameraData *data)
		: data_(data)
	{
	}

	Status validate() override;

	const camss::PixMode *mode() const { return mode_; }
	bool raw() const { return raw_; }
	bool still() const { return still_; }
	Transform combinedTransform() const { return combinedTransform_; }

private:
	const CamssCameraData *data_;
	const camss::PixMode *mode_ = nullptr;
	bool raw_ = false;
	bool still_ = false;
	Transform combinedTransform_ = Transform::Identity;
};

class PipelineHandlerCamss : public PipelineHandler
{
public:
	void finishWarmup(CamssCameraData *data);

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
	/* The cameras share the VFE, its nodes and the ICP: one at a time. */
	Camera *acquired_ = nullptr;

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

	if (config_.size() > 1) {
		config_.resize(1);
		status = Adjusted;
	}

	StreamConfiguration &cfg = config_[0];

	/* NV12 at full resolution is the hardware still, over the raw route. */
	const Size twice{ data_->rawSize_.width * 2, data_->rawSize_.height * 2 };
	still_ = cfg.pixelFormat == formats::NV12 &&
		 (cfg.size == data_->rawSize_ || (cfg.size == twice && data_->canEnlarge())) &&
		 data_->stillCapable() &&
		 data_->rawFormat(combinedTransform_) == data_->rawFormat(Transform::Identity);
	if (cfg.pixelFormat == formats::NV12 && cfg.size == twice &&
	    ((!still_ && (data_->wantsEnlargement() || data_->wantsFullStill())) ||
	     (data_->wantsFullStill() && combinedTransform_ != Transform::Identity)))
		return Invalid;
	if (still_) {
		raw_ = true;
		if (cfg.colorSpace != ColorSpace::Sycc) {
			if (cfg.colorSpace)
				status = Adjusted;
			cfg.colorSpace = ColorSpace::Sycc;
		}
		if (cfg.size == twice)
			cfg.bufferCount = 1;
		else if (!cfg.bufferCount)
			cfg.bufferCount = kBufferCount;
		cfg.stride = cfg.size.width;
		cfg.frameSize = cfg.stride * cfg.size.height * 3 / 2;

		return status;
	}

	/* A Bayer format selects the raw route, if there is one. */
	raw_ = data_->rawVideo_ && BayerFormat::fromPixelFormat(cfg.pixelFormat).isValid();
	if (raw_) {
		PixelFormat format = data_->rawFormat(combinedTransform_);
		if (cfg.pixelFormat != format) {
			cfg.pixelFormat = format;
			status = Adjusted;
		}

		const bool native = !data_->nativeSize_.isNull() && cfg.size == data_->nativeSize_;
		if (native && (!data_->ipa_ || combinedTransform_ != Transform::Identity))
			return Invalid;
		if (native)
			cfg.bufferCount = 1;
		else if (cfg.size != data_->rawSize_) {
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
			cfg.bufferCount = kRawBufferCount;
			status = Adjusted;
		}

		unsigned int bits = BayerFormat::fromPixelFormat(format).bitDepth;
		cfg.stride = camss::rawStride(cfg.size.width, bits);
		cfg.frameSize = cfg.stride * cfg.size.height;

		return status;
	}

	if (cfg.pixelFormat != formats::NV12) {
		cfg.pixelFormat = formats::NV12;
		status = Adjusted;
	}

	mode_ = camss::selectPixMode(data_->modes_, cfg.size);
	if (cfg.size != mode_->outputSize) {
		LOG(Camss, Debug)
			<< "Adjusting size from " << cfg.size
			<< " to " << mode_->outputSize;
		cfg.size = mode_->outputSize;
		status = Adjusted;
	}

	/* IPE output is display referred full range BT.601, as stock. */
	const ColorSpace colorSpace = data_->ipePreview_ ? ColorSpace::Sycc : kPixColorSpace;
	if (cfg.colorSpace != colorSpace) {
		if (cfg.colorSpace)
			status = Adjusted;
		cfg.colorSpace = colorSpace;
	}

	if (!cfg.bufferCount) {
		cfg.bufferCount = data_->pixDirect_ && !data_->ipePreview_ ? kDirectBufferCount
									  : kBufferCount;
		status = Adjusted;
	}

	/* The PIX node aligns NV12 lines to 16 bytes (vfe_bpl_align_pix()). */
	cfg.stride = utils::alignUp(cfg.size.width, camss::kPixWidthAlignment);
	cfg.frameSize = cfg.stride * cfg.size.height * 3 / 2;

	/* The IPE's output layout: chroma after 1088 lines. */
	if (data_->ipePreview_) {
		cfg.stride = camssipe::Preview::kOutStride;
		cfg.frameSize = camssipe::Preview::kOutSize;
	}

	return status;
}

int CamssCameraData::init(MediaDevice *media, MediaEntity *sensor,
			  const camss::SensorProfile &profile)
{
	profile_ = profile;
	MediaEntity *vfe = media->getEntityByName(kVfeEntity);
	MediaEntity *csid = media->getEntityByName(kCsidEntity);
	if (!vfe || !csid || vfe->pads().size() <= kVfePadSource)
		return -ENODEV;

	/* The other cameras come with everything of stock's, or not at all. */
	if (!profile_.name.empty() && !profile_.fixedDiagnostic &&
	    (!moduleOption(kStock3aOption) || !moduleOption(kSensorsOption) || !loadTuning())) {
		LOG(Camss, Error) << "No stock tuning tree, or a driver without its statistics";
		return -ENOTSUP;
	}
	if (profile_.fixedDiagnostic) {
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

	if (vfe->pads().size() > kVfePadParams) {
		link = padLink(vfe->pads()[kVfePadParams]);
		if (!link)
			return -ENODEV;
		params_ = std::make_unique<V4L2VideoDevice>(link->source()->entity());
		params_->bufferReady.connect(this, &CamssCameraData::paramsBufferReady);
	} else {
		LOG(Camss, Warning)
			<< "No ISP parameters node (titan170_bhist=0), using the"
			<< " driver's linear gamma";
	}

	/* The statistics node exists with titan170_bhist=1, as the parameters. */
	if (params_ && vfe->pads().size() > kVfePadStats) {
		link = padLink(vfe->pads()[kVfePadStats]);
		if (link)
			stats_ = std::make_unique<V4L2VideoDevice>(link->sink()->entity());
	}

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

	stillSensor_ = camssstill::findSensor(sensor_->model());

	/* Pick the first sensor bus format that the PIX sink decodes. */
	V4L2Subdevice::Formats sinkFormats = vfe_->formats(kVfePadSink);
	for (unsigned int code : sensor_->mbusCodes()) {
		auto it = sinkFormats.find(code);
		if (it == sinkFormats.end() || it->second.empty())
			continue;

		sensorCode_ = code;
		std::vector<Size> sizes = sensor_->sizes(code);
		/*
		 * Viewfinder and 1080p from the main sensor's 4624x2604 mode, as
		 * Samsung's app takes video, instead of the binned 2000x1128: the
		 * full width at the same sensitivity. With stock 3A below, video
		 * only, and configure() asks the driver first.
		 */
		const char *env = utils::secure_getenv("LIBCAMERA_CAMSS_WIDE");
		const bool wide = env && std::string(env) == "1" &&
				  std::find(sizes.begin(), sizes.end(), kWideSensorSize) != sizes.end();
		if (wide)
			sizes.erase(std::remove_if(sizes.begin(), sizes.end(),
						   [](const Size &size) {
							   return size.width < kWideSensorSize.width;
						   }),
				    sizes.end());
		modes_ = camss::pixModes(sizes, it->second.back().max);

		stock3a_ = !profile_.fixedDiagnostic && moduleOption(kStock3aOption) &&
			   std::find(sizes.begin(), sizes.end(), profile_.size) != sizes.end();
		if (stock3a_)
			modes_ = stock3aModes(profile_.size);
		const char *native = utils::secure_getenv("LIBCAMERA_CAMSS_NATIVE_RAW");
		const Size full{ profile_.size.width * 2, profile_.size.height * 2 };
		if (stock3a_ && (wantsFullStill() || (native && std::string(native) == "1")) &&
		    (stillSensor_ == &camssstill::kMainSensor || stillSensor_ == &camssstill::kFrontSensor) &&
		    std::find(sizes.begin(), sizes.end(), full) != sizes.end())
			nativeSize_ = full;
		wideWanted_ = stock3a_ && wide;
		break;
	}
	if (modes_.empty()) {
		LOG(Camss, Error) << "No sensor mode fits the PIX path";
		return -ENODEV;
	}

	initIpePreview();

	/* Experimental fixed routes are NV12 only until their RAW paths are qualified. */
	if (!profile_.fixedDiagnostic)
		initRaw(media);
	if (camss::kCalibratedLens && stock3a_ && sensor_->focusLens() && moduleOption(kBfOption) &&
	    moduleOption(kBfParamsOption)) {
		stockAf_ = true;
		/*
		 * Off until PIX and PD have run together on the phone: up to
		 * review23 the PD link lowers the IFE clock and PIX gets no frames
		 * (kernel-r7/REVIEW24.md). Without PD stock AF works from the BF
		 * statistics.
		 */
		const char *pd = utils::secure_getenv("LIBCAMERA_CAMSS_PD");
		if (pd && std::string(pd) == "1")
			initPd(media);
	}

	if (!dmaHeap_.isValid())
		LOG(Camss, Warning) << "No DMA heap, only imported buffers work";

	if (stats_ && initIpa()) {
		LOG(Camss, Warning) << "No AE/AWB IPA, using fixed ISP parameters";
		stats_.reset();
		delayedCtrls_.reset();
		ipa_.reset();
	}

	if ((!ipa_ || !stock3a_) && !profile_.name.empty() && !profile_.fixedDiagnostic)
		return -ENOTSUP;

	if (ipePreview_ && !ipa_) {
		LOG(Camss, Error) << "No IPA, no 3A values: IPE preview disabled";
		ipePreview_ = false;
	}

	if (fixedTiming()) {
		if (!vfe_->supportsFrameStartEvent())
			return -ENOTSUP;
		vfe_->frameStart.connect(this, &CamssCameraData::fixedFrameStarted);
	}

	properties_ = sensor_->properties();
	updateControlInfo();

	return 0;
}

/* The sensor in its full mode and the colour order of stock, 3A, the ICP nodes and the tuning file. */
bool CamssCameraData::stillCapable() const
{
	return ipa_ && rawVideo_ && stillSensor_ &&
	       rawSize_ == Size{ stillSensor_->width, stillSensor_->height } &&
	       rawFormat(Transform::Identity) == (stillSensor_->rggb ? formats::SRGGB10_CSI2P
								     : formats::SGRBG10_CSI2P) &&
	       camssstill::available(*stillSensor_);
}

/*
 * The kernel refuses (-EBUSY) a CSID with both its PIX and an RDI source link
 * enabled, and siblings on the shared media device leave theirs enabled.
 */
int CamssCameraData::disableCsidLinks(const std::vector<MediaLink *> &keep)
{
	for (const MediaPad *pad : csid_->entity()->pads()) {
		if (!(pad->flags() & MEDIA_PAD_FL_SOURCE))
			continue;

		for (MediaLink *link : pad->links()) {
			if (std::find(keep.begin(), keep.end(), link) != keep.end() ||
			    !(link->flags() & MEDIA_LNK_FL_ENABLED) ||
			    link->flags() & MEDIA_LNK_FL_IMMUTABLE)
				continue;

			int ret = link->setEnabled(false);
			if (ret)
				return ret;
		}
	}

	return 0;
}

/*
 * The sensor settings and the 3A values of a raw frame, for the still's blocks
 * and for the merge of several.
 */
std::optional<camssbps::Shot> CamssCameraData::stillShot(uint32_t sequence,
							       camssmf::Night *night,
							       std::optional<unsigned int> taken)
{
	if (!taken)
		taken = exposure_;
	ControlList metadata(controls::controls);
	addMetadata(sequence, &metadata);
	if (appliedParams_.empty())
		return std::nullopt;
	const ControlList &colour = appliedParams_.back().second;
	const auto gains = colour.get(controls::ColourGains);
	auto again = metadata.get(controls::AnalogueGain);
	if (again)
		*again *= metadata.get(controls::DigitalGain).value_or(1.0f);
	const auto exposure = metadata.get(controls::ExposureTime);
	if (!gains || !again || !exposure)
		return std::nullopt;

	camssbps::Shot shot;
	shot.gain = *again;
	shot.lux = camssstill::luxIndex(*exposure, *again);
	shot.cct = colour.get(controls::ColourTemperature).value_or(5000);
	shot.wb[0] = (*gains)[0];
	shot.wb[1] = 1.0;
	shot.wb[2] = (*gains)[1];
	if (decision_)
		shot.lux = std::clamp<double>(decision_->lux, 1.0, 999.0);
	/* With a manual exposure stock's three exposures are one: DRC 1, no ISP gain. */
	if (decision_ && aeModes_.stock()) {
		float safeGain = decision_->safeGain;
		float ratio = decision_->drc;
		float ispGain = decision_->ispGain;
		if (taken) {
			const ipa::camss::StockPhoto &photo = exposures_[*taken];
			safeGain = photo.safeGain;
			ratio = photo.drc;
			ispGain = photo.ispGain;
		}
		/* The sensor runs SHORT; stock sets the noise blocks by SAFE. */
		shot.gain = std::max<double>(safeGain, 1.0);
		shot.drcGain = std::max<double>(decision_->drc, 1.0);
		shot.expRatio = std::max<double>(ratio, 1.0);
		shot.digitalGain = std::max<double>(static_cast<double>(decision_->predictiveGain) *
						    ispGain, 1.0);
	}

	if (night) {
		night->shutter = *exposure / 1e6f;
		night->iso = *again * 100 / kIso100Gain;
		night->wbR = (*gains)[0];
		night->wbB = (*gains)[1];
		night->lux = static_cast<uint32_t>(shot.lux);
	}

	return shot;
}

/*
 * RDI RAW to NV12 through the ICP, with the sensor settings of the frame and
 * the white balance the IPA held from the preview. There is no soft ISP here:
 * a failure fails the frame.
 */
int CamssCameraData::processStill(const FrameBuffer *raw, FrameBuffer *output,
				  uint32_t sequence)
{
	auto in = imageMaps_.find(raw);
	if (in == imageMaps_.end() ||
	    in->second->planes()[0].size() < stillSensor_->rawSize())
		return -EINVAL;
	std::optional<camssbps::Shot> values = stillShot(sequence);
	if (!values)
		return -EINVAL;
	camssbps::Shot &shot = *values;

	const size_t luma = stillSensor_->ySize() * (enlargeStill_ || fullStill_ ? 4 : 1);
	MappedFrameBuffer out(output, MappedFrameBuffer::MapFlag::Write);
	if (!out.isValid() || out.planes().size() != 2 ||
	    out.planes()[0].size() < luma || out.planes()[1].size() < luma / 2)
		return -EINVAL;
	DmaSyncer sync(output->planes()[0].fd, DmaSyncer::SyncType::Write);

	std::string error;
	if (fullStill_) {
		auto planes = raw->metadata().planes();
		if (planes.size() != 1 || planes[0].bytesused > in->second->planes()[0].size() ||
		    !camssstill::processFullSize(*stillSensor_, fullBps_, shot,
						 in->second->planes()[0].data(), planes[0].bytesused,
						 out.planes()[0].data(), out.planes()[0].size(),
						 out.planes()[1].data(), out.planes()[1].size(), &error)) {
			LOG(Camss, Error) << "Native ICP still failed: " << error;
			return -EIO;
		}
		output->_d()->metadata().planes()[0].bytesused = luma;
		output->_d()->metadata().planes()[1].bytesused = luma / 2;
		return 0;
	}
	if (hdr_) {
		if (enlargeStill_)
			return -EINVAL;
		const Hdr hdr = std::move(*hdr_);
		hdr_.reset();
		if (hdr.result) {
			const uint8_t *picture = hdr.pictures[*hdr.result].mem().data();
			memcpy(out.planes()[0].data(), picture, camssstill::kYSize);
			memcpy(out.planes()[1].data(), picture + camssstill::kYSize, camssstill::kYSize / 2);
			LOG(Camss, Info) << "HDR photo: finished " << burstMs()
					 << " ms after its first frame";
			output->_d()->metadata().planes()[0].bytesused = camssstill::kYSize;
			output->_d()->metadata().planes()[1].bytesused = camssstill::kYSize / 2;
			return 0;
		}
	}
	if (mfnr_.merged()) {
		const bool ok = mfnr_.finish(out.planes()[0].data(), out.planes()[1].data(), &error);
		if (ok) {
			mergeHelper_.close();
			mfnr_.close();
			LOG(Camss, Info) << "MFNR photo: finished " << burstMs()
					 << " ms after its first frame";
			output->_d()->metadata().planes()[0].bytesused = luma;
			output->_d()->metadata().planes()[1].bytesused = luma / 2;
			return 0;
		}
		mfnrFailed(error);
	}

	/* The mesh of the sensor's own picture, not of the frame a smaller one is placed in. */
	if (stillSensor_ == &camssstill::kMainSensor || still_.native())
		ipa_->stillShading(shot.lux, &shot.lsc);

	LOG(Camss, Info) << "ICP still: gain " << shot.gain << " lux " << shot.lux
			 << " cct " << shot.cct << " wb " << shot.wb[0]
			 << " 1 " << shot.wb[2] << (shot.lsc.empty() ? "" : " tintless");

	const uint8_t *data = in->second->planes()[0].data();

	/* Private debugging aid: inputs for a52q-still-replay. */
	/* The replay tool takes no DRC or ISP gain: it matches without stock only. */
	const char *dump = utils::secure_getenv("LIBCAMERA_A52Q_STILL_DUMP");
	if (dump) {
		const std::string base = std::string(dump) + "/still-" +
					 std::to_string(sequence);
		std::ofstream(base + ".raw", std::ios::binary)
			.write(reinterpret_cast<const char *>(data), stillSensor_->rawSize());
		std::ofstream(base + ".args")
			<< std::setprecision(17) << shot.gain << " " << shot.lux << " "
			<< shot.cct << " " << shot.wb[0] << " 1 " << shot.wb[2] << "\n";
	}

	if (!still_.process(data, shot, out.planes()[0].data(),
			    out.planes()[1].data(), &error, enlargeStill_)) {
		LOG(Camss, Error) << "ICP still failed: " << error;
		return -EIO;
	}

	if (dump) {
		std::ofstream nv12(std::string(dump) + "/still-" +
				   std::to_string(sequence) + ".nv12", std::ios::binary);
		nv12.write(reinterpret_cast<const char *>(out.planes()[0].data()),
			   luma);
		nv12.write(reinterpret_cast<const char *>(out.planes()[1].data()),
			   luma / 2);
	}

	output->_d()->metadata().planes()[0].bytesused = luma;
	output->_d()->metadata().planes()[1].bytesused = luma / 2;

	return 0;
}

/*
 * Find the raw route: the PIX route's sensor and CSIPHY links, then CSID to
 * VFE RDI0 and its capture node, for the largest sensor mode. Without it only
 * the PIX stream is offered.
 */
void CamssCameraData::initRaw(MediaDevice *media)
{
	MediaEntity *rdi = media->getEntityByName(kRdiEntity);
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

	/*
	 * The largest mode the PIX path takes. A larger one is a remosaic mode
	 * (s5kgw1p 9248x6936, quad Bayer) which is not supported.
	 */
	rawSize_ = modes_.back().sensorSize;
	rawLinks_ = links_;
	rawLinks_.back() = link;
	rdi_ = std::move(subdev);
	rawVideo_ = std::move(video);
	rawVideo_->bufferReady.connect(this, &CamssCameraData::imageBufferReady);
}

/*
 * The PD route: CSID0 RDI1 into VFE0 RDI1 and its capture node. Without it
 * stock AF has the BF statistics only.
 */
void CamssCameraData::initPd(MediaDevice *media)
{
	MediaEntity *rdi = media->getEntityByName(kPdEntity);
	if (!rdi || rdi->pads().size() <= kRdiPadSource)
		return;

	MediaLink *link = findLink(csid_->entity(), rdi);
	MediaLink *output = padLink(rdi->pads()[kRdiPadSource]);
	if (!link || !output)
		return;

	auto video = std::make_unique<V4L2VideoDevice>(output->sink()->entity());
	auto subdev = std::make_unique<V4L2Subdevice>(rdi);
	if (video->open() || subdev->open())
		return;
	video->close();

	pdLink_ = link;
	pdSubdev_ = std::move(subdev);
	pdVideo_ = std::move(video);
	pdVideo_->bufferReady.connect(this, &CamssCameraData::pdBufferReady);
}

/* After the CSID sink format, which the VC of the source pad follows. */
int CamssCameraData::setupPd()
{
	V4L2SubdeviceFormat format;
	format.code = MEDIA_BUS_FMT_Y10_1X10;
	format.size = kPdSize;
	const unsigned int pad = pdLink_->source()->index();
	int ret = csid_->setFormat(pad, &format);
	if (!ret)
		ret = pdSubdev_->setFormat(kRdiPadSink, &format);
	if (ret)
		return ret;
	if (format.code != MEDIA_BUS_FMT_Y10_1X10 || format.size != kPdSize)
		return -EINVAL;

	V4L2DeviceFormat video;
	video.fourcc = V4L2PixelFormat(V4L2_PIX_FMT_Y10P);
	video.size = kPdSize;
	ret = pdVideo_->setFormat(&video);
	if (ret)
		return ret;
	if (video.fourcc != V4L2PixelFormat(V4L2_PIX_FMT_Y10P) || video.size != kPdSize ||
	    video.planesCount != 1 ||
	    video.planes[0].bpl != ipa::camss::kPdStride)
		return -EINVAL;

	return 0;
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
 * Whether the stream records a video, which stock tunes and stabilises unlike
 * a viewfinder. libcamera applications do not say, so LIBCAMERA_CAMSS_USE does:
 * "video", or "auto" for the 16:9 sizes stock records in. That size rule is
 * ours. Unset, every stream is a viewfinder.
 */
bool CamssCameraData::videoUse() const
{
	const char *env = utils::secure_getenv("LIBCAMERA_CAMSS_USE");
	const std::string use = env ? env : "";
	if (raw_ || stillMode_)
		return false;
	return use == "video" ||
	       (use == "auto" && (mode_.outputSize == Size{ 1920, 1088 } ||
				  mode_.outputSize == Size{ 3840, 2176 }));
}

/*
 * Stock runs the stabiliser in its still mode for the viewfinder and photos
 * and in its movie mode while recording. Still is the kernel's default.
 */
void CamssCameraData::setOisMode()
{
	CameraLens *lens = sensor_->focusLens();
	const bool movie = videoUse();

	if (!lens || !lens->controls().count(kCidOisMode)) {
		if (movie)
			LOG(Camss, Warning)
				<< "No OIS mode control on the lens, a video is stabilised as a photo";
		return;
	}

	if (lens->setControl(kCidOisMode, movie))
		LOG(Camss, Warning) << "Failed to set the OIS mode";
	else
		LOG(Camss, Debug) << "OIS mode " << (movie ? "movie" : "still");
}

/* What init() and every configure() tell the IPA. */
int CamssCameraData::ipaConfigInfo(ipa::camss::IPAConfigInfo *config)
{
	int ret = sensor_->sensorInfo(&config->sensorInfo);
	if (ret)
		return ret;
	config->sensorControls = sensor_->controls();
	if (camss::kCalibratedLens && sensor_->focusLens())
		config->lensControls = sensor_->focusLens()->controls();
	config->stock3a = stock3a_;
	config->stockAf = stockAf_;
	config->pdStride = pdVideo_ ? ipa::camss::kPdStride : 0;
	if (ipePreview_ || !profile_.name.empty())
		config->ifeTuning = ifeTuning();
	config->ifeOnly = !ipePreview_;
	config->stockSize = wide_ ? kWideSensorSize : profile_.size;
	config->camera = wide_ ? kWideCamera : profile_.name;
	config->video = videoUse();
	return 0;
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
	int ret = ipaConfigInfo(&config);
	if (ret)
		return ret;

	std::string tuning = ipa_->configurationFile(sensor_->model() + ".yaml");
	ret = ipa_->init({ tuning, sensor_->model() }, config, &ipaControls_);
	if (ret)
		return ret;

	ipa_->setSensorControls.connect(this, &CamssCameraData::setSensorControls);
	ipa_->statsProcessed.connect(this, &CamssCameraData::statsProcessed);
	ipa_->paramsFilled.connect(this, &CamssCameraData::paramsFilled);
	ipa_->focusUpdated.connect(this, &CamssCameraData::focusUpdated);
	ipa_->measureFocus.connect(this, [this](bool wanted) { measureFocus_ = wanted; });
	ipa_->aeState.connect(this, &CamssCameraData::aeState);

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

	std::unordered_map<uint32_t, DelayedControls::ControlParams> delayed{
		{ V4L2_CID_EXPOSURE, { exposureDelay, false } },
		{ V4L2_CID_ANALOGUE_GAIN, { gainDelay, false } },
	};
	/* Stock also drives the digital gain and, for long exposures, VBLANK. */
	if (stock3a_) {
		if (sensor_->controls().count(V4L2_CID_DIGITAL_GAIN))
			delayed[V4L2_CID_DIGITAL_GAIN] = { gainDelay, false };
		/* Written first: it bounds the exposure. */
		if (sensor_->controls().count(V4L2_CID_VBLANK))
			delayed[V4L2_CID_VBLANK] = { exposureDelay, true };
	}
	delayedCtrls_ = std::make_unique<DelayedControls>(sensor_->device(), delayed);
	sensorDelay_ = std::max(exposureDelay, gainDelay);
	vfe_->frameStart.connect(this, &CamssCameraData::frameStarted);

	pixDirect_ = moduleOption(kPixDirectOption);
	paramsLive_ = moduleOption(kParamsLiveOption);
	cropParams_ = paramsLive_ && moduleOption(kCropOption);
	if (!paramsLive_)
		LOG(Camss, Warning)
			<< "No titan170_params_live: white balance changes apply"
			<< " at the next start only";

	stats_->bufferReady.connect(this, &CamssCameraData::statsBufferReady);

	return 0;
}

/*
 * Enable the route and set its formats. Siblings sharing the media device may
 * have reconfigured it since configure(), so start() repeats this. Only links
 * of the route's own entities are changed, as the simple pipeline does.
 */
int CamssCameraData::setupRoute()
{
	std::vector<MediaLink *> links = raw_ ? rawLinks_ : links_;
	/*
	 * The PD link beside PIX: not with a flip, which the PD pattern does
	 * not follow, and not in the 4624x2604 mode, whose PD frames are
	 * smaller. It goes last, as the route's own links are by position.
	 */
	const bool pd = !raw_ && !wide_ && pdLink_ && transform_ == Transform::Identity;
	std::vector<MediaLink *> keep = links;
	if (pd)
		keep.push_back(pdLink_);
	int ret = disableCsidLinks(keep);
	if (ret)
		return ret;
	if (pd && !(pdLink_->flags() & MEDIA_LNK_FL_ENABLED)) {
		ret = pdLink_->setEnabled(true);
		if (ret)
			return ret;
	}

	for (MediaLink *link : links) {
		for (const MediaPad *pad : link->sink()->entity()->pads()) {
			for (MediaLink *other : pad->links()) {
				if (std::find(keep.begin(), keep.end(), other) != keep.end())
					continue;
				if (!(other->flags() & MEDIA_LNK_FL_ENABLED) ||
				    other->flags() & MEDIA_LNK_FL_IMMUTABLE)
					continue;

				ret = other->setEnabled(false);
				if (ret)
					return ret;
			}
		}

		if (!(link->flags() & MEDIA_LNK_FL_ENABLED)) {
			ret = link->setEnabledWithMuxRecovery();
			if (ret)
				return ret;
		}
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
	if (pd) {
		ret = setupPd();
		if (ret)
			return ret;
	}

	/* The RDI line writes the Bayer data unchanged. */
	if (raw_) {
		V4L2SubdeviceFormat sink = format;
		ret = rdi_->setFormat(kRdiPadSink, &sink);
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
		    videoFormat.planes[0].bpl != stride_) {
			LOG(Camss, Error) << "Unexpected RDI capture format " << videoFormat;
			return -EINVAL;
		}

		return 0;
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

	V4L2DeviceFormat videoFormat;
	videoFormat.fourcc = video_->toV4L2PixelFormat(formats::NV12);
	videoFormat.size = mode_.outputSize;
	/* Room for DS4/DS16: the driver takes a size only with its stride. */
	if (ipePreview_) {
		videoFormat.planesCount = 1;
		videoFormat.planes[0].bpl = stride_;
		videoFormat.planes[0].size = camssipe::Preview::kIfeSize;
	}
	ret = video_->setFormat(&videoFormat);
	if (ret)
		return ret;
	if (videoFormat.fourcc != video_->toV4L2PixelFormat(formats::NV12) ||
	    videoFormat.size != mode_.outputSize ||
	    videoFormat.planesCount != 1 ||
	    videoFormat.planes[0].bpl != stride_ ||
	    (ipePreview_ && videoFormat.planes[0].size < camssipe::Preview::kIfeSize)) {
		LOG(Camss, Error) << "Unexpected PIX capture format " << videoFormat;
		return -EINVAL;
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
	afEnabled_ = camss::kCalibratedLens && ipa_ && sensor_->focusLens() &&
		     ipaControls_.find(&controls::AfMode) != ipaControls_.end();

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
			return static_cast<float>(camss::sensorGain(profile_.gainModel, code.get<int32_t>()));
		};
		ctrls[&controls::AnalogueGain] =
			ControlInfo(toGain(gain->second.min()),
				    toGain(gain->second.max()),
				    toGain(gain->second.def()));
	}

	const char *faces = utils::secure_getenv("LIBCAMERA_CAMSS_FACE_DETECT");
	faceSocket_ = ipa_ && faces ? faces : "";
	if (faceSocket_ == "0")
		faceSocket_.clear();
	else if (faceSocket_ == "1")
		faceSocket_ = kFaceSocket;
	if (!faceSocket_.empty()) {
		const std::array<ControlValue, 2> modes{
			static_cast<int32_t>(controls::draft::FaceDetectModeOff),
			static_cast<int32_t>(controls::draft::FaceDetectModeSimple),
		};
		ctrls[&controls::draft::FaceDetectMode] = ControlInfo(modes, modes[0]);
	}

	if (photoTypes()) {
		const std::array<ControlValue, 3> modes = {
			static_cast<int32_t>(controls::HdrModeOff),
			static_cast<int32_t>(controls::HdrModeMultiExposure),
			static_cast<int32_t>(controls::HdrModeNight),
		};
		ctrls[&controls::HdrMode] = ControlInfo(modes);
	}

	std::vector<ControlValue> patterns;
	for (controls::draft::TestPatternModeEnum mode : sensor_->testPatternModes())
		patterns.emplace_back(static_cast<int32_t>(mode));
	if (!patterns.empty())
		ctrls[&controls::draft::TestPatternMode] = ControlInfo(patterns);

	/*
	 * A Bayer stream has no scaler. The coordinates are those of the
	 * sensor's pixel array, which binned modes share.
	 */
	analogCrop_ = info.analogCrop;
	if (!analogCrop_.isNull() && (!raw_ || stillMode_)) {
		properties_.set(properties::ScalerCropMaximum, analogCrop_);
		/* Without the IFE the CPU would have to do all of the zoom. */
		if (moduleOption(kParamsLiveOption) && moduleOption(kCropOption)) {
			const Size smallest{ analogCrop_.width / camss::kMaxZoom,
					     analogCrop_.height / camss::kMaxZoom };
			ctrls[&controls::ScalerCrop] =
				ControlInfo(Rectangle(analogCrop_.x, analogCrop_.y, smallest),
					    analogCrop_, analogCrop_);
		}
	}

	controlInfo_ = ControlInfoMap(std::move(ctrls), controls::controls);
}

/* The largest centred region of the stream's shape, as without a crop */
Rectangle CamssCameraData::defaultZoom() const
{
	return camss::zoomRegion(Rectangle(mode_.sensorSize), mode_.sensorSize,
				 stream_.configuration().size);
}

void CamssCameraData::setZoom(const ControlList &controls)
{
	const auto crop = controls.get(controls::ScalerCrop);
	if (crop && !analogCrop_.isNull())
		zoom_ = camss::zoomRegion(crop->transformedBetween(analogCrop_,
								   Rectangle(mode_.sensorSize)),
					  mode_.sensorSize, stream_.configuration().size);
}

/* The window to ask of the IFE next, null for the whole image */
Rectangle CamssCameraData::hardwareWindow() const
{
	if (!cropParams_ || raw_ || zoom_ == defaultZoom())
		return {};
	return camss::zoomWindow(zoom_, mode_.sensorSize, mode_.outputSize);
}

/* What the buffer of a frame holds: the window of the latest parameters */
Rectangle CamssCameraData::windowAt(uint32_t sequence) const
{
	for (auto it = windows_.rbegin(); it != windows_.rend(); ++it) {
		if (it->first <= sequence && !it->second.isNull())
			return it->second;
		if (it->first <= sequence)
			break;
	}
	return defaultZoom();
}

/*
 * Cut the zoom region out of a finished frame, if the IFE has not done so: it
 * follows two or three frames later, and ends at 2.8x (1440x1080) or 2.1x
 * (1920x1088). A still has the whole image.
 *
 * ponytail: the CPU cannot do this at 30 fps for 3840x2176, where the IFE ends
 * at 1.07x; stock's IPE scales there, so let ours do when it takes video.
 */
void CamssCameraData::zoomFrame(uint32_t sequence, FrameBuffer *output,
				ControlList *metadata)
{
	if ((raw_ && !stillMode_) || analogCrop_.isNull())
		return;

	const Rectangle window = windowAt(sequence);
	Rectangle region = camss::zoomShown(zoom_, window);
	if (region != window && output->metadata().status == FrameMetadata::FrameSuccess) {
		const StreamConfiguration &cfg = stream_.configuration();
		MappedFrameBuffer map(output, MappedFrameBuffer::MapFlag::ReadWrite);
		DmaSyncer sync(output->planes()[0].fd, DmaSyncer::SyncType::ReadWrite);
		if (map.isValid() && map.planes().size() == 2 &&
		    map.planes()[0].size() >= cfg.stride * (cfg.size.height - 1) + cfg.size.width &&
		    map.planes()[1].size() >= cfg.stride * (cfg.size.height / 2 - 1) + cfg.size.width) {
			const std::array<double, 4> part{
				static_cast<double>(region.x - window.x) / window.width,
				static_cast<double>(region.y - window.y) / window.height,
				static_cast<double>(region.width) / window.width,
				static_cast<double>(region.height) / window.height,
			};
			camss::zoomPlane(map.planes()[0].data(), cfg.stride, cfg.size, 1, part);
			camss::zoomPlane(map.planes()[1].data(), cfg.stride,
					 { cfg.size.width / 2, cfg.size.height / 2 }, 2, part);
		} else {
			LOG(Camss, Error) << "Cannot zoom frame " << sequence;
			region = window;
		}
	}

	metadata->set(controls::ScalerCrop,
		      region.transformedBetween(Rectangle(mode_.sensorSize), analogCrop_));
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
		auto code = camss::sensorGainCode(profile_.gainModel, *analogueGain,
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
 * Whether driver and daemons have stock's 3A for the 4624x2604 mode, whose
 * route is set. A driver with statistics for it holds the focus windows of a
 * parameters buffer against the format set on PIX, one without against the
 * full mode's: a window below this picture tells, and nothing streams.
 */
bool CamssCameraData::hasWideStatistics()
{
	if (wideStatistics_)
		return *wideStatistics_;

	int ret = -ENODEV;
	std::vector<std::unique_ptr<FrameBuffer>> buffers;
	if (params_ && ipa_ && params_->allocateBuffers(1, &buffers) == 1) {
		camss::IspParams params = camss::defaultIspParams();
		params.bf.emplace();
		params.bf->windows.fill({ 0, static_cast<uint16_t>(profile_.size.height - 210), 276, 210 });
		const std::vector<uint8_t> data = camss::serializeIspParams(params);
		MappedFrameBuffer map(buffers[0].get(), MappedFrameBuffer::MapFlag::Write);
		if (map.isValid() && map.planes()[0].size() >= data.size()) {
			memcpy(map.planes()[0].data(), data.data(), data.size());
			buffers[0]->_d()->metadata().planes()[0].bytesused = data.size();
			ret = params_->queueBuffer(buffers[0].get());
		}
		params_->streamOff();
	}
	buffers.clear();
	if (params_)
		params_->releaseBuffers();

	const std::string sockets = "/run/a52q-3a/";
	const std::string name = std::string("-") + kWideCamera + ".sock";
	const bool daemon = !access((sockets + "3a" + name).c_str(), W_OK) &&
			    (!stockAf_ || !access((sockets + "af" + name).c_str(), W_OK));

	wideStatistics_ = ret == -ERANGE && daemon;
	if (*wideStatistics_)
		LOG(Camss, Info) << "16:9 sizes from sensor mode " << kWideSensorSize;
	else
		LOG(Camss, Warning)
			<< (ret == -ERANGE ? "The stock 3A daemons do not know"
					   : "The driver has no 3A statistics for")
			<< " sensor mode " << kWideSensorSize << ", 16:9 sizes from "
			<< profile_.size;
	return *wideStatistics_;
}

/*
 * Allocate and queue the capture and parameter buffers, in the tool's order.
 * With the IPA, also allocate the statistics buffers and start the IPA, which
 * fills the startup parameters and returns the sensor controls to start with.
 */
int CamssCameraData::allocateStream(const ControlList *controls)
{
	zoom_ = defaultZoom();
	if (controls)
		setZoom(*controls);
	windows_.clear();
	paramsWindow_ = hardwareWindow();

	/* The fixed-timing diagnostic drops frames under a pending request. */
	ipe_ = ipePreview_ && !raw_ && !stillMode_;
	direct_ = pixDirect_ && !raw_ && !stillMode_ && !fixedTiming() && !ipe_;

	/*
	 * Direct: the request buffers are queued as they come, after a warm-up
	 * on buffers of ours. IPE preview: the hardware writes DMA-BUFs of
	 * ours, which the IPE then reads.
	 */
	int ret;
	if (ipe_) {
		ret = capture()->importBuffers(kIpeIfeBufferCount);
		if (!ret)
			ret = dmaHeap_.exportBuffers(kIpeIfeBufferCount,
						     { camssipe::Preview::kIfeSize },
						     &imageBuffers_);
		if (ret >= 0)
			ret = startIpePreview();
	} else {
		ret = direct_ ? capture()->importBuffers(VIDEO_MAX_FRAME)
			      : capture()->allocateBuffers(nativeRaw_ && raw_ ? 2 : kInternalBufferCount,
								   &imageBuffers_);
		if (!ret && direct_ && warming_) {
			const unsigned int luma = stride_ * mode_.outputSize.height;
			if (dmaHeap_.exportBuffers(kInternalBufferCount, { luma, luma / 2 },
						   &imageBuffers_) < 0) {
				LOG(Camss, Warning) << "No memory for warm-up frames, starting without";
				imageBuffers_.clear();
				warming_ = false;
			}
		}
	}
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

	/*
	 * A raw stream has no ISP parameters: the IPA returns the sensor
	 * controls and the colour metadata of all its frames.
	 */
	if (raw_ && ipa_) {
		ControlList sensorCtrls;
		uint32_t bytesused = 0;
		ControlList metadata(controls::controls);
		ipa_->start(controls ? *controls : ControlList(controls::controls),
			    0, {}, &sensorCtrls, &bytesused, &metadata);
		appliedParams_.emplace_back(0, std::move(metadata));

		if (nativeRaw_)
			return applyNativeExposure(sensorCtrls);
		if (!exposures_.empty() && exposures_[0].exposureLines && aeModes_.stock()) {
			exposure_ = camssmf::PhotoRule::hdr(photoType(false)) ? 1 : 0;
			sensorCtrls = photoControls(exposures_[*exposure_]);
		}
		return setSensor(sensorCtrls);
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

		if (pdLink_ && pdLink_->flags() & MEDIA_LNK_FL_ENABLED) {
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
			    params->cookie(), paramsWindow_, &sensorCtrls,
			    &bytesused, &paramsMetadata_);
		if (!bytesused)
			return -EINVAL;
		params->_d()->metadata().planes()[0].bytesused = bytesused;

		ret = setSensor(sensorCtrls);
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

	return params_->streamOn();
}

int CamssCameraData::applyNativeExposure(ControlList &controls)
{
	/* The IPA is configured for the metering mode. Only its exposure
	 * and frame length are in the old units. Keep both gain codes. */
	IPACameraSensorInfo info;
	if (sensor_->sensorInfo(&info) || info.outputSize != nativeSize_ ||
	    !info.minLineLength || !info.pixelRate || !controls.contains(V4L2_CID_EXPOSURE))
		return -EINVAL;
	const auto &limits = sensor_->controls();
	const auto vb = limits.find(V4L2_CID_VBLANK);
	const auto ex = limits.find(V4L2_CID_EXPOSURE);
	if (vb == limits.end() || ex == limits.end() || !controls.contains(V4L2_CID_VBLANK))
		return -EINVAL;

	const int32_t lines = controls.get(V4L2_CID_EXPOSURE).get<int32_t>();
	const int32_t frame = rawSize_.height + controls.get(V4L2_CID_VBLANK).get<int32_t>();
	const int32_t height = nativeSize_.height;
	const int32_t minimum = height + vb->second.min().get<int32_t>();
	const int32_t maximum = height + vb->second.max().get<int32_t>();
	const int32_t margin = stillSensor_ == &camssstill::kFrontSensor ? 48 : 4;
	const utils::Duration line = info.minLineLength * 1.0s / info.pixelRate;
	auto converted = camss::fullTiming(lines, frame, previewLine_.get<std::nano>(),
					   line.get<std::nano>(), minimum, maximum,
					   ex->second.min().get<int32_t>(), margin);
	if (!converted)
		return -ERANGE;

	ControlList dest(limits);
	for (const auto &[id, value] : controls)
		dest.set(id, value);
	dest.set(V4L2_CID_VBLANK, converted->frame - height);
	dest.set(V4L2_CID_EXPOSURE, converted->exposure);
	int ret = setSensor(dest);
	if (ret)
		return ret;
	lineDuration_ = line;
	LOG(Camss, Info) << "Native RAW " << nativeSize_ << " exposure " << lines
			 << " -> " << converted->exposure << " lines, frame " << converted->frame
			 << ", line ns " << previewLine_.get<std::nano>() << " -> " << line.get<std::nano>();
	return 0;
}

/* The frame length bounds the exposure: write VBLANK on its own first. */
int CamssCameraData::setSensor(ControlList &controls)
{
	if (controls.contains(V4L2_CID_VBLANK)) {
		ControlList vblank(sensor_->controls());
		vblank.set(V4L2_CID_VBLANK, controls.get(V4L2_CID_VBLANK));
		int ret = sensor_->setControls(&vblank);
		if (ret)
			return ret;
		sensor_->device()->updateControlInfo();
	}

	return sensor_->setControls(&controls);
}

/* Ask stock's AEC for the exposures of a photo, before its session ends. */
void CamssCameraData::askExposures()
{
	exposures_.clear();
	/* The full mode's photo from the 16:9 mode's lines would be wrong. */
	if (wide_ || !stock3a_ || !photoTypes())
		return;

	const unsigned int type = forcedType();
	std::vector<int32_t> evs =
		camssmf::PhotoRule::evs(type ? type : photoRule_.type(camssmf::PhotoRule::AlwaysHdr));
	if (!evs.empty())
		evs.pop_back();
	evs.insert(evs.begin(), ipa::camss::Stock3aClient::kNoEv);

	std::vector<uint8_t> photos;
	ipa_->stillExposures(evs, &photos);
	exposures_.resize(photos.size() / sizeof(ipa::camss::StockPhoto));
	memcpy(exposures_.data(), photos.data(), exposures_.size() * sizeof(ipa::camss::StockPhoto));
}

ControlList CamssCameraData::photoControls(const ipa::camss::StockPhoto &photo) const
{
	const ControlInfoMap &info = sensor_->controls();
	ControlList controls(info);
	auto set = [&](uint32_t id, int64_t value) {
		const auto it = info.find(id);
		if (it != info.end())
			controls.set(id, static_cast<int32_t>(std::clamp<int64_t>(value, it->second.min().get<int32_t>(),
										  it->second.max().get<int32_t>())));
	};
	set(V4L2_CID_VBLANK, static_cast<int64_t>(photo.frameLines) - mode_.sensorSize.height);
	set(V4L2_CID_ANALOGUE_GAIN, photo.analogueGainCode);
	set(V4L2_CID_DIGITAL_GAIN, photo.digitalGainCode);
	/* Its limits are those of the frame length before. */
	controls.set(V4L2_CID_EXPOSURE, static_cast<int32_t>(photo.exposureLines));
	return controls;
}

/*
 * Another of the exposures_ for a raw stream that runs. A write during frame n
 * is in effect from frame n + sensorDelay_ on: frames that began before now
 * are too old, and those that follow but for the delay.
 */
bool CamssCameraData::takeExposure(unsigned int index)
{
	ControlList controls = photoControls(exposures_[index]);
	const int ret = setSensor(controls);
	if (ret)
		LOG(Camss, Error) << "Cannot change the exposure: " << strerror(-ret);
	/* All frames report it from here on. */
	delayedCtrls_->reset();
	delayedCtrls_->applyControls(startedFrame_);
	exposure_ = index;
	burstAfter_ = monotonicNow();
	burstSkip_ = std::max(sensorDelay_, 1U) - 1;
	return !ret;
}

int CamssCameraData::prepareStream(const ControlList *controls)
{
	int ret = setupRoute();
	if (!ret)
		ret = allocateStream(controls);
	if (!ret && controls)
		ret = applyControls(*controls);
	if (!ret && ipa_)
		ret = startStatistics();
	return ret;
}

int CamssCameraData::streamOn()
{
	/* The PD node first: the PIX node starts the CSID and the sensor. */
	if (!pdBuffers_.empty()) {
		int ret = pdVideo_->streamOn();
		if (ret)
			return ret;
		pdRunning_ = true;
	}

	int ret = capture()->streamOn();
	if (ret)
		return ret;

	paramsUpdates_ = ipa_ && paramsLive_ && !raw_;
	running_ = true;
	startFaces();
	return 0;
}

void CamssCameraData::aeState(bool converged, const std::vector<uint8_t> &decision)
{
	if (!running_)
		return;

	converged_ = converged;
	if (converged)
		convergedAt_ = std::chrono::steady_clock::now();

	decision_.reset();
	if (decision.size() == sizeof(ipa::camss::Stock3aDecision))
		memcpy(&decision_.emplace(), decision.data(), decision.size());

	if (!decision_)
		decisions_.clear();
	else if (decisions_.empty() || decisions_.back().sequence != decision_->sequence) {
		decisions_.push_back(*decision_);
		photoRule_.frame(decision_->lux, decision_->drc, decision_->brightCells,
				 decision_->brightAverage, decision_->measured,
				 hdrMode_ == controls::HdrModeNight);
	}
	if (decisions_.size() > kDecisionHistory)
		decisions_.pop_front();
}

/* A frame of the warm-up: end it once 3A converged, or it took too long. */
void CamssCameraData::warmupFrame()
{
	warmFrames_++;

	const bool scanning = afEnabled_ && afState_ == controls::AfStateScanning;
	const unsigned int limit = scanning ? std::max(warmLimit_, kWarmupAfFrames)
					    : warmLimit_;
	if ((!converged_ || scanning) && warmFrames_ < limit)
		return;

	LOG(Camss, Info)
		<< "3A " << (converged_ ? "converged" : "not converged")
		<< " after " << warmFrames_ << " warm-up frames";
	warming_ = false;
}

/*
 * The raw line has no statistics: a cold still first ran on the PIX route, up
 * to here. Stop it and start the RDI line with the converged values, which the
 * IPA holds.
 */
void CamssCameraData::startStill()
{
	releaseStream();
	appliedParams_.clear();

	raw_ = true;
	const Size size = nativeRaw_ ? nativeSize_ : rawSize_;
	mode_ = { size, size };
	stride_ = nativeRaw_ ? camss::rawStride(size.width, 10) : stillSensor_->rawStride;

	int ret = prepareStream(&startControls_);
	if (!ret)
		ret = streamOn();
	if (ret) {
		LOG(Camss, Error) << "Failed to start the still: " << strerror(-ret);
		fail();
	}
}

/*
 * Queue the statistics buffers and start the frame start events and the
 * statistics node, before the image stream starts.
 */
int CamssCameraData::startStatistics()
{
	delayedCtrls_->reset();

	/*
	 * imageBufferReady() stands in for the frame start events from frame
	 * 1 on, to keep the DelayedControls history of every frame, which
	 * holds the start() sensor controls throughout.
	 */
	if (raw_) {
		frameStarted(0);
		return 0;
	}

	for (const std::unique_ptr<FrameBuffer> &buffer : statsBuffers_) {
		int ret = stats_->queueBuffer(buffer.get());
		if (ret)
			return ret;
	}

	int ret = vfe_->setFrameStartEnabled(true);
	if (ret)
		return ret;

	return stats_->streamOn();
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
		camss::serializeIspParams(camss::defaultIspParams());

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
	const bool viewfinder = running_ && !raw_;
	running_ = false;
	warming_ = false;
	stillPending_ = false;
	burstTimer_.stop();
	burstFirst_ = nullptr;
	burstFrames_ = 0;
	mfnrBurst_ = false;
	mergeHelper_.close();
	mfnr_.close();
	hdr_.reset();
	exposure_.reset();
	burstSkip_ = 0;

	/* Before the IFE buffers go: the IPE reads them. Cancels its requests. */
	if (preview_) {
		ipeNotifier_.reset();
		lrmeNotifier_.reset();
		preview_->close();
		preview_.reset();
	}
	decisions_.clear();
	faceNotifier_.reset();
	faceDetector_.close();

	/* Cancelled image buffers are not requeued by imageBufferReady(). */
	capture()->streamOff();
	if (pdRunning_)
		pdVideo_->streamOff();
	pdRunning_ = false;
	pdReady_.clear();
	heldStats_ = nullptr;
	statsPd_.clear();
	lensPosition_.reset();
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
		if (viewfinder && !nativeRaw_)
			askExposures();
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
		statsBuffers_.clear();
		stats_->releaseBuffers();
		lastStatsSequence_.reset();
		sensorControls_.clear();
		if (!pdBuffers_.empty()) {
			pdBuffers_.clear();
			pdVideo_->releaseBuffers();
		}
		/* A CSID drives an RDI only while it is captured. */
		if (pdLink_ && pdLink_->flags() & MEDIA_LNK_FL_ENABLED)
			pdLink_->setEnabled(false);
		/* The lens stays; the IPA sends its code again at start. */
		pendingLens_.reset();
		lensHistory_.clear();
		startedFrame_ = 0;
		afState_ = controls::AfStateIdle;
		measureFocus_ = true;
	}
	paramsBusy_ = false;
	paramsQueued_ = false;
	paramsUpdates_ = false;
	delivered_ = 0;
	nextImage_ = 0;
	pendingWb_.clear();
	deferredWbStats_.reset();

	imageMaps_.clear();
	imageBuffers_.clear();
	capture()->releaseBuffers();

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

/* Stop capturing into requests after an unrecoverable error, until stop(). */
void CamssCameraData::fail()
{
	running_ = false;
	/* The hardware must be done with the request buffers first. */
	if (direct_)
		capture()->streamOff();
	if (preview_) {
		if (ipeNotifier_)
			ipeNotifier_->setEnabled(false);
		if (lrmeNotifier_)
			lrmeNotifier_->setEnabled(false);
		preview_->close();
	}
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

/* A direct stream's warm-up is over: capture into the requests from here on. */
void CamssCameraData::queuePending()
{
	for (Request *request : pendingRequests_) {
		int ret = capture()->queueBuffer(request->findBuffer(&stream_));
		if (ret) {
			LOG(Camss, Error)
				<< "Failed to queue a request buffer: " << strerror(-ret);
			fail();
			return;
		}
	}
}

/* Whether stills of several raws are wanted. All of them are the main camera's. */
bool CamssCameraData::photoTypes() const
{
	const char *env = utils::secure_getenv("LIBCAMERA_CAMSS_PHOTO");
	return env && *env && sensor_->model() == "s5kgw1p";
}

/* Read the tables of the photos merged in the ICP, if they are asked for. */
void CamssCameraData::loadMfnr()
{
	if (!photoTypes() || mfnr_.loaded() || mfnrBroken_)
		return;

	/* No other app gets such a photo from stock. */
	const char *variant = utils::secure_getenv("A52Q_TUNING_VARIANT");
	std::string base, error;
	std::vector<uint8_t> lsc;
	if (!variant || std::string(variant) != "samsung")
		error = "A52Q_TUNING_VARIANT is not samsung";
	else if (camssstill::findNode("qcom-icp-ipe-mfnr").empty())
		error = "the kernel has no node for them";
	else if (camssstill::photoTables(&base, &lsc, &error) && mfnr_.load(base, lsc, &error))
		return;

	LOG(Camss, Warning) << "No photos merged in the ICP: " << error;
	mfnrBroken_ = true;
}

/* The type for any light, 0 for stock's choice */
unsigned int CamssCameraData::forcedType()
{
	return strtoul(utils::secure_getenv("LIBCAMERA_CAMSS_PHOTO"), nullptr, 0);
}

/* The type of a photo of now, in stock's numbers; 0 is a photo of one raw */
unsigned int CamssCameraData::photoType(bool log) const
{
	using camssmf::PhotoRule;

	/* A manual exposure is a photo of one raw. */
	if (!photoTypes() || !decision_ || !aeModes_.stock())
		return 0;

	const bool forced = forcedType();
	unsigned int type = forcedType();
	if (!forced) {
		PhotoRule::Setting setting = PhotoRule::Auto;
		if (hdrMode_ == controls::HdrModeOff)
			setting = PhotoRule::NoHdr;
		else if (hdrMode_ == controls::HdrModeMultiExposure)
			setting = PhotoRule::AlwaysHdr;
		else if (hdrMode_ == controls::HdrModeNight)
			setting = PhotoRule::NightMode;
		type = photoRule_.type(setting);
		if (log)
			LOG(Camss, Info) << "Photo type " << utils::hex(type, 3) << " at lux " << decision_->lux
					 << ", DRC gain " << decision_->drc << ", " << decision_->brightCells
					 << " bright cells of " << decision_->brightAverage
					 << (decision_->measured ? "" : " (not measured)");
	}

	if (enlargeStill_ && PhotoRule::hdr(type)) {
		/* The HDR helper only deals in binned NV12 images. */
		if (log)
			LOG(Camss, Warning) << "No HDR for enlarged output";
		type = photoRule_.type(PhotoRule::NoHdr);
	}
	/* Without the merge node take one raw, except for a forced Night test. */
	const bool night = PhotoRule::kind(type) == PhotoRule::Night;
	if (!type || ((!mfnr_.loaded() || mfnrBroken_) && !(night && forced)))
		return 0;

	/* Stock wants 200 MB free for its merges. */
	const unsigned int available = camssmf::memoryAvailable();
	auto enough = [&](unsigned int need) { return available >= 200 + need; };

	if (PhotoRule::hdr(type)) {
		/* The pictures and a raw, and at its end the merge's peak: 200 to 240 MB under emulation */
		const std::vector<int32_t> evs = PhotoRule::evs(type);
		const char *missing = nullptr;
		if (exposures_.size() != evs.size() ||
		    !std::all_of(exposures_.begin(), exposures_.end(), [](const auto &e) { return e.exposureLines; }))
			missing = "no exposures from stock's AEC";
		else if (!enough(20 + 24 * (evs.size() + 1) + 240))
			missing = "too little free memory";
		if (!missing)
			return type;
		if (log)
			LOG(Camss, Warning) << "HDR photo: " << missing << ", taking one without";
		type = photoRule_.type(PhotoRule::NoHdr);
		if (!type)
			return 0;
	}

	/* The night helper's peak with 6 and 12 frames under emulation: 450 and 650 MB */
	if (!night) {
		if (enough(enlargeStill_ ? camssmf::Mfnr::kEnlargedMemory : camssmf::Mfnr::kMemory))
			return type;
	} else {
		for (unsigned int n : { std::clamp(PhotoRule::frames(type), kNightMinFrames, kNightFrames),
					kNightMinFrames }) {
			if (enough(250 + 34 * n))
				return PhotoRule::Night << 4 | n;
		}
	}
	if (log)
		LOG(Camss, Warning) << "Photo type " << utils::hex(type, 3) << ": only "
				    << available << " MB free, taking one frame";
	return 0;
}

/* Begin a merged photo with this raw. Without one, it is a photo of its own. */
bool CamssCameraData::startBurst(FrameBuffer *buffer, const unsigned int type)
{
	const unsigned int frames = camssmf::PhotoRule::frames(type);
	if (!frames)
		return false;
	if (camssmf::PhotoRule::hdr(type))
		return startHdr(buffer, type);
	camssmf::Night night = {};
	night.frames = frames;
	night.width = camssstill::kWidth;
	night.height = camssstill::kHeight;
	night.stride = camssstill::kRawStride;
	mfnrBurst_ = camssmf::PhotoRule::kind(type) != camssmf::PhotoRule::Night;
	const char *name = mfnrBurst_ ? "MFNR photo: " : "Night photo: ";
	burstCount_ = 0;
	/* All raws of the burst have the settings of the first. */
	std::optional<camssbps::Shot> shot = stillShot(buffer->metadata().sequence, &night);
	if (!shot)
		return false;

	if (!mergeHelper_.connect() || (!mfnrBurst_ && !mergeHelper_.nightBegin(night))) {
		LOG(Camss, Error) << name << mergeHelper_.error() << ", taking one frame";
		return false;
	}
	if (mfnrBurst_) {
		/* The nodes a single still left open */
		still_.close();
		ipa_->stillShading(shot->lux, &shot->lsc);
		std::string error;
		if (!mfnr_.begin(frames, *shot, &error, enlargeStill_)) {
			mfnrFailed(error);
			return false;
		}
	}
	LOG(Camss, Info) << name << frames << " frames of "
			 << night.shutter * 1000 << " ms, ISO " << night.iso
			 << ", lux " << night.lux;

	burstFirst_ = buffer;
	burstFrames_ = frames;
	burstStart_ = std::chrono::steady_clock::now();
	burstTimer_.start(kBurstTimeout);
	return true;
}

/* Begin an HDR photo with this raw. */
bool CamssCameraData::startHdr(FrameBuffer *buffer, const unsigned int type)
{
	using camssmf::PhotoRule;

	std::optional<camssbps::Shot> shot = stillShot(buffer->metadata().sequence);
	if (!shot)
		return false;

	Hdr hdr;
	hdr.type = type;
	hdr.evs = PhotoRule::evs(type);
	hdr.raws = PhotoRule::frames(type);
	hdr.raw.resize(camssstill::kRawSize);
	ipa_->stillShading(shot->lux, &hdr.lsc);

	std::string error;
	for (unsigned int i = 0; i <= hdr.evs.size(); i++) {
		hdr.pictures.emplace_back("camss-hdr", camssstill::kNv12Size);
		if (!hdr.pictures.back())
			error = "no memory";
	}
	if (error.empty() && !mergeHelper_.connect())
		error = mergeHelper_.error();
	if (!error.empty()) {
		LOG(Camss, Error) << "HDR photo: " << error << ", taking one frame";
		return false;
	}
	burstCount_ = 0;
	/* The nodes a single still left open */
	still_.close();
	shot->lsc = hdr.lsc;
	if (!mfnr_.begin(hdr.raws, *shot, &error)) {
		mfnrFailed(error);
		return false;
	}

	std::ostringstream pictures;
	for (unsigned int i = 0; i + 1 < hdr.evs.size(); i++)
		pictures << ", EV " << hdr.evs[i] / 10 << " of "
			 << exposures_[1 + i].exposureLines * lineDuration_.get<std::milli>() << " ms, gain "
			 << exposures_[1 + i].totalGain;
	LOG(Camss, Info) << "HDR photo: type " << utils::hex(type, 3) << pictures.str()
			 << ", EV 0 of " << hdr.raws << " raws";

	hdr_ = std::move(hdr);
	burstFrames_ = 1 + hdr_->raws + hdr_->evs.size() - 2;
	burstFirst_ = buffer;
	burstStart_ = std::chrono::steady_clock::now();
	burstTimer_.start(kBurstTimeout);
	return true;
}

/* The mean of a raw above black, in 8 bits, from every 16th pair of lines */
static double rawLevel(const uint8_t *raw)
{
	uint64_t sum = 0;
	unsigned int count = 0;
	for (unsigned int y = 0; y + 1 < camssstill::kHeight; y += y % 2 ? 31 : 1) {
		const uint8_t *line = raw + static_cast<size_t>(y) * camssstill::kRawStride;
		for (unsigned int x = 0; x < camssstill::kWidth / 4 * 5; x += 5, count += 4)
			sum += line[x] + line[x + 1] + line[x + 2] + line[x + 3];
	}
	return static_cast<double>(sum) / count - 16;
}

/*
 * A raw of an HDR photo: make its picture, and after the last one merge them.
 * False when that failed: the photo is the picture that is there by then, or
 * made from the first raw.
 */
bool CamssCameraData::addToHdr(FrameBuffer *buffer)
{
	const unsigned int sequence = buffer->metadata().sequence;
	const unsigned int last = hdr_->evs.size() - 1;
	auto pictureOf = [&](unsigned int raw) {
		return !raw ? 0 : raw <= hdr_->raws ? last : raw - hdr_->raws;
	};
	auto exposureOf = [&](unsigned int picture) { return 1 + picture % last; };
	auto rawOf = [&](FrameBuffer *b) -> const uint8_t * {
		const auto map = imageMaps_.find(b);
		return map != imageMaps_.end() && map->second->planes()[0].size() >= camssstill::kRawSize
			       ? map->second->planes()[0].data() : nullptr;
	};

	std::string error = "no raw";
	auto make = [&](const uint8_t *raw, unsigned int picture) {
		std::optional<camssbps::Shot> shot = stillShot(sequence, nullptr, exposureOf(picture));
		if (!shot || !raw)
			return false;
		shot->lsc = hdr_->lsc;
		uint8_t *out = hdr_->pictures[picture].mem().data();
		return still_.process(raw, *shot, out, out + camssstill::kYSize, &error);
	};
	bool mine = burstCount_;
	auto failed = [&]() {
		if (mine)
			requeueImage(buffer);
		LOG(Camss, Error) << "HDR photo: " << error << " after " << burstCount_ + 1 << " raws, taking "
				  << (hdr_->result ? "the picture without HDR" : "the first");
		mergeHelper_.close();
		mfnr_.close();
		return false;
	};

	const unsigned int n = burstCount_;
	const unsigned int picture = pictureOf(n);
	/* First of all, as it takes effect some frames later. */
	if (n + 1 < burstFrames_ && exposureOf(pictureOf(n + 1)) != exposure_ &&
	    !takeExposure(exposureOf(pictureOf(n + 1)))) {
		error = "sensor";
		return failed();
	}

	const uint8_t *data = rawOf(buffer);
	if (!data)
		return failed();
	const double level = rawLevel(data);
	if (!n)
		hdr_->level = level;
	LOG(Camss, Info) << "HDR photo: raw " << n << ", frame " << sequence << ", EV "
			 << hdr_->evs[picture] / 10 << ": " << burstMs() << " ms, level " << level
			 << ", " << level / hdr_->level << " of the first";
	if (!n)
		return true;

	const bool mfnr = picture == last;
	uint8_t *raw = mfnr ? mfnr_.input() : hdr_->raw.data();
	memcpy(raw, data, camssstill::kRawSize);
	requeueImage(buffer);
	mine = false;

	if (mfnr) {
		uint8_t *out = hdr_->pictures[last].mem().data();
		if (!mfnr_.add(&error) ||
		    (mfnr_.merged() && !mfnr_.finish(out, out + camssstill::kYSize, &error))) {
			mfnrFailed(error);
			return failed();
		}
	} else if (!make(raw, picture)) {
		return failed();
	}

	if (n == hdr_->raws) {
		mfnr_.close();
		hdr_->result = last;
		if (!make(rawOf(burstFirst_), 0))
			return failed();
	}
	if (n + 1 < burstFrames_)
		return true;

	const auto start = std::chrono::steady_clock::now();
	std::vector<int> files;
	for (const SharedMem &p : hdr_->pictures)
		files.push_back(p.fd().get());
	if (!mergeHelper_.hdr(static_cast<camssmf::PhotoRule::Kind>(camssmf::PhotoRule::kind(hdr_->type)), files,
			      hdr_->evs, exposures_[1].totalGain * 100 / kIso100Gain, camssstill::kWidth,
			      camssstill::kHeight)) {
		error = mergeHelper_.error();
		return failed();
	}
	hdr_->result = last + 1;
	LOG(Camss, Info) << "HDR photo: merged in "
			 << std::chrono::duration_cast<std::chrono::milliseconds>(
				    std::chrono::steady_clock::now() - start).count()
			 << " ms";
	return true;
}

/* Whether the frame that began at \a timestamp is from before a photo or an exposure change */
bool CamssCameraData::staleFrame(uint64_t timestamp)
{
	if (timestamp < burstAfter_)
		return true;
	if (!burstSkip_)
		return false;
	burstSkip_--;
	return true;
}

/* The photo will be made from the first raw. */
void CamssCameraData::mfnrFailed(const std::string &error)
{
	/* A failure of the helper closed its connection; the ICP is fine then. */
	mfnrBroken_ = mergeHelper_.connected();
	mergeHelper_.close();
	mfnr_.close();
	LOG(Camss, Error) << "MFNR photo: " << error << " after " << burstCount_
			  << " frames, taking the first"
			  << (mfnrBroken_ ? "; no more of them" : "");
}

/* The raw goes through its jobs; false when the photo is lost. */
bool CamssCameraData::addToMfnr(FrameBuffer *buffer)
{
	const unsigned int sequence = buffer->metadata().sequence;
	auto map = imageMaps_.find(buffer);
	std::string error = "no raw";
	const bool ok = map != imageMaps_.end() &&
			map->second->planes()[0].size() >= camssstill::kRawSize;
	if (ok)
		memcpy(mfnr_.input(), map->second->planes()[0].data(), camssstill::kRawSize);
	/* The jobs have a copy: the next frame can go here. */
	if (buffer != burstFirst_)
		requeueImage(buffer);
	if (ok && mfnr_.add(&error)) {
		LOG(Camss, Debug) << "MFNR photo: frame " << sequence << " merged, " << burstMs() << " ms";
		return true;
	}
	mfnrFailed(error);
	return false;
}

/*
 * A raw of a still. Returns the buffer the photo is to be made from, or
 * nullptr as long as there is none; the others are queued again.
 */
FrameBuffer *CamssCameraData::burstFrame(FrameBuffer *buffer)
{
	const FrameMetadata &metadata = buffer->metadata();
	const bool success = metadata.status == FrameMetadata::FrameSuccess;
	const bool stale = success && staleFrame(metadata.timestamp);

	if (!burstFirst_) {
		if (pendingRequests_.empty() || !success)
			return buffer;
		if (stale) {
			requeueImage(buffer);
			return nullptr;
		}
		const unsigned int type = photoType(true);
		const unsigned int exposure = camssmf::PhotoRule::hdr(type) ? 1 : 0;
		if (exposure_ && *exposure_ != exposure) {
			takeExposure(exposure);
			requeueImage(buffer);
			return nullptr;
		}
		if (!startBurst(buffer, type))
			return buffer;
	} else if (!success || stale) {
		requeueImage(buffer);
		return nullptr;
	}

	if (hdr_) {
		if (addToHdr(buffer) && ++burstCount_ < burstFrames_)
			return nullptr;
		burstTimer_.stop();
		/* The photo's metadata are the first raw's. */
		takeExposure(1);
		/* processStill() hands out the result, or takes this raw. */
		return std::exchange(burstFirst_, nullptr);
	}

	if (mfnrBurst_) {
		if (addToMfnr(buffer) && ++burstCount_ < burstFrames_)
			return nullptr;
		burstTimer_.stop();
		/* processStill() finishes the merged picture, or takes this raw. */
		return std::exchange(burstFirst_, nullptr);
	}

	const int raw = buffer->planes()[0].fd.get();
	bool ok = mergeHelper_.nightAdd(raw);
	if (ok && ++burstCount_ < burstFrames_) {
		if (buffer != burstFirst_)
			requeueImage(buffer);
		return nullptr;
	}

	burstTimer_.stop();
	/* The merged raw takes the place of the last one. */
	const auto start = std::chrono::steady_clock::now();
	ok = ok && mergeHelper_.nightEnd(raw);
	FrameBuffer *first = std::exchange(burstFirst_, nullptr);
	if (!ok) {
		LOG(Camss, Error) << "Night photo: " << mergeHelper_.error() << " after "
				  << burstCount_ << " frames, taking the first";
		std::swap(first, buffer);
	} else {
		LOG(Camss, Info) << "Night photo: merged in "
				 << std::chrono::duration_cast<std::chrono::milliseconds>(
					    std::chrono::steady_clock::now() - start).count()
				 << " ms";
	}
	if (first != buffer)
		requeueImage(first);
	return buffer;
}

/* The raws stopped coming: make the photo from the first. */
void CamssCameraData::burstTimeout()
{
	FrameBuffer *first = std::exchange(burstFirst_, nullptr);
	if (!first || !running_)
		return;

	mergeHelper_.close();
	mfnr_.close();
	LOG(Camss, Error) << (hdr_ ? "HDR" : mfnrBurst_ ? "MFNR" : "Night") << " photo: time-out after "
			  << burstCount_ << " frames, taking "
			  << (hdr_ && hdr_->result ? "the picture without HDR" : "the first");
	if (hdr_)
		takeExposure(1);
	imageReady(first);
}

/*
 * The PIX node runs continuously on the internal buffers. Each frame fills the
 * oldest pending request, or is dropped when none is pending.
 */
void CamssCameraData::imageBufferReady(FrameBuffer *buffer)
{
	/* Stop and failure handling own the pending requests. */
	if (buffer->metadata().status == FrameMetadata::FrameCancelled || !running_)
		return;

	/*
	 * The RDI line has no frame start events: the end of a frame stands
	 * for the start of the next. Buffer completion can lag the sensor by
	 * any number of frames, so the frame a sensor write lands in would be
	 * unknown: raw streams take the sensor controls at start() only (see
	 * queueRequestDevice()), and this just advances DelayedControls.
	 */
	if (raw_ && ipa_)
		frameStarted(buffer->metadata().sequence + 1);

	if (raw_ && stillMode_ && !nativeRaw_)
		buffer = burstFrame(buffer);
	if (buffer)
		imageReady(buffer);
}

void CamssCameraData::imageReady(FrameBuffer *buffer)
{
	const FrameMetadata &metadata = buffer->metadata();

	std::optional<double> measure;
	if (afEnabled_ && measureFocus_ && !raw_ && metadata.status == FrameMetadata::FrameSuccess)
		measure = processFocus(buffer);
	if (faceDetector_.connected() && metadata.status == FrameMetadata::FrameSuccess)
		submitFaces(buffer);

	if (warming_) {
		warmupFrame();
		if (!warming_ && stillPending_) {
			/* Not from this video node's own signal. */
			stillPending_ = false;
			static_cast<PipelineHandlerCamss *>(pipe())->invokeMethod(
				&PipelineHandlerCamss::finishWarmup, ConnectionTypeQueued, this);
			return;
		}
		if (warming_ || stillMode_) {
			requeueImage(buffer);
			return;
		}
		/* A preview keeps this frame: it is the converged one. */
		if (direct_) {
			/* The remaining internal buffers precede the first request. */
			nextImage_ = metadata.sequence + imageBuffers_.size();
			queuePending();
		}
	}

	/* The last ones of a direct stream's warm-up belong to no request. */
	if (direct_ && !buffer->request())
		return;

	std::optional<camss::FixedControls::Values> fixed;
	if (fixedTiming() && !pendingRequests_.empty()) {
		fixed = fixedControls_.take(metadata.sequence);
		if (!fixedControls_.valid()) {
			LOG(Camss, Error) << "Fixed request/frame association lost; capture stopped";
			fail();
			return;
		}
	}

	if (!pendingRequests_.empty() && (!fixedTiming() || fixed)) {
		Request *request = pendingRequests_.front();
		pendingRequests_.pop_front();

		FrameBuffer *output = request->findBuffer(&stream_);
		/* Direct: pairing relies on the node completing in queue order. */
		if (direct_ && output != buffer) {
			LOG(Camss, Error)
				<< "Frame " << metadata.sequence
				<< " completed out of request order; capture stopped";
			pendingRequests_.push_front(request);
			fail();
			return;
		}
		if (direct_) {
			/*
			 * If statistics stalled, keep the latest colour state
			 * for recovery. Never retain a completed request.
			 */
			while (!pendingWb_.empty() && pendingWb_.front().first <= delivered_) {
				ipa_->queueWhiteBalance(pendingWb_.front().second);
				pendingWb_.pop_front();
			}
			++delivered_;
			nextImage_ = metadata.sequence + 1;
		}
		FrameMetadata &outputMetadata = output->_d()->metadata();
		if (!direct_) {
			outputMetadata.sequence = metadata.sequence;
			outputMetadata.timestamp = metadata.timestamp;
			outputMetadata.status = FrameMetadata::FrameError;
		}

		/* Direct: the captured buffer is the request's, filled in place. */
		if (!direct_ && !ipe_ && metadata.status == FrameMetadata::FrameSuccess) {
			int ret = stillMode_ && (!nativeRaw_ || fullStill_) ? processStill(buffer, output, metadata.sequence)
					     : copyFrame(buffer, output);
			if (ret)
				LOG(Camss, Error)
					<< "Failed to produce frame " << metadata.sequence
					<< ": " << strerror(-ret);
			else
				outputMetadata.status = FrameMetadata::FrameSuccess;
		}

		/*
		 * The kernel stamps the buffer with its frame's start of frame
		 * IRQ time, CLOCK_MONOTONIC (PIX: CAMIF SOF, raw: VFE RDI SOF).
		 * SOF follows the CSI-2 frame start packet, which the sensor
		 * sends as it starts reading out the first row, i.e. when that
		 * row's exposure ends (plus IRQ latency and a few line times of
		 * crop or embedded data). SensorTimestamp is the start of that
		 * exposure, CLOCK_BOOTTIME: subtract the frame's exposure time,
		 * known with the IPA or the fixed manual-control schedule.
		 */
		int64_t timestamp = metadata.timestamp + bootTimeOffset();
		if (ipa_) {
			int32_t lines = delayedCtrls_->get(metadata.sequence)
						.get(V4L2_CID_EXPOSURE).get<int32_t>();
			utils::Duration exposureTime = lines * lineDuration_;
			timestamp -= static_cast<int64_t>(exposureTime.get<std::nano>());
		} else if (fixedTiming()) {
			auto start = camss::FixedControls::exposureStart(metadata.timestamp,
					bootTimeOffset(), fixed->exposure, lineDuration_.get<std::nano>());
			if (!start) {
				LOG(Camss, Error) << "Invalid fixed exposure timestamp";
				pipe()->cancelRequest(request);
				fail();
				return;
			}
			timestamp = *start;
			utils::Duration exposure = fixed->exposure * lineDuration_;
			request->_d()->metadata().set(controls::ExposureTime,
					static_cast<int32_t>(exposure.get<std::micro>()));
			request->_d()->metadata().set(controls::AnalogueGain,
					static_cast<float>(camss::sensorGain(profile_.gainModel, fixed->gain)));
		}
		request->_d()->metadata().set(controls::SensorTimestamp, timestamp);
		if (ipe_) {
			/* The IPE holds the buffer until ipeDone(). */
			submitIpe(request, buffer, timestamp, measure);
			return;
		}
		deliver(request, output, metadata.sequence, measure);
	} else {
		LOG(Camss, Debug)
			<< "Dropping frame " << metadata.sequence
			<< ": no pending request";
	}

	if (direct_)
		return;

	requeueImage(buffer);
	if (burstFrames_) {
		burstAfter_ = monotonicNow();
		burstFrames_ = 0;
	}
}

void CamssCameraData::requeueImage(FrameBuffer *buffer)
{
	int ret = capture()->queueBuffer(buffer);
	if (ret) {
		LOG(Camss, Error)
			<< "Failed to requeue capture buffer: " << strerror(-ret);
		fail();
	}
}

/* The image of a request is in its buffer: report and complete it. */
void CamssCameraData::deliver(Request *request, FrameBuffer *output, uint32_t sequence,
			      std::optional<double> measure)
{
	if (!ipa_) {
		zoomFrame(sequence, output, &request->_d()->metadata());
		pipe()->completeBuffer(request, output);
		pipe()->completeRequest(request);
		return;
	}

	addMetadata(sequence, &request->_d()->metadata());
	if (measure)
		request->_d()->metadata().set(controls::debug::FocusMeasure,
					      static_cast<float>(*measure));
	reportFaces(&request->_d()->metadata());
	heldRequests_.emplace_back(request, sequence);
	completeHeldRequests();
}

/* A tuning tree for this sensor, else empty with a log line. */
std::vector<uint8_t> CamssCameraData::readTuning(const std::string &name) const
{
	std::ifstream file(name, std::ios::binary);
	std::vector<uint8_t> tuning(std::istreambuf_iterator<char>(file), {});

	/* A tree of an older export has no IFE part: half of stock is no use. */
	try {
		camssipe::StockIfe ife(tuning);
		if (Size(ife.width(), ife.height()) != profile_.size)
			throw std::runtime_error("the tuning of another sensor");
	} catch (const std::exception &e) {
		LOG(Camss, Error) << name << ": " << e.what();
		return {};
	}

	return tuning;
}

/*
 * The tree of this stream's IFE settings. Stock has other noise, defect and
 * gamma settings for a recording; its first frames still have the viewfinder's,
 * ours do not. The IPE settings here are the viewfinder's only.
 */
const std::vector<uint8_t> &CamssCameraData::ifeTuning()
{
	if (!videoUse() || ipePreview_)
		return ipeTuning_;

	if (!videoTuning_) {
		const std::string name =
			tuningName_.substr(0, tuningName_.rfind('.')) + "-video.tree";
		videoTuning_ = File::exists(name) ? readTuning(name) : std::vector<uint8_t>{};
		LOG(Camss, Info) << (videoTuning_->empty() ? "No " : "Recording with ") << name;
	}
	return videoTuning_->empty() ? ipeTuning_ : *videoTuning_;
}

/* Read the camera's tuning tree, unless it was before. */
bool CamssCameraData::loadTuning()
{
	if (!ipeTuning_.empty())
		return true;

	/* One file per tuning variant (A52Q_TUNING_VARIANT, as for the stills) */
	const std::string base = std::string(kIpeTuning) +
				 (profile_.name.empty() ? "" : "-" + profile_.name);
	const char *path = profile_.name.empty()
			 ? utils::secure_getenv("LIBCAMERA_CAMSS_IPE_TUNING") : nullptr;
	const char *variant = utils::secure_getenv("A52Q_TUNING_VARIANT");
	tuningName_ = path ? path : base + ".tree";
	if (!path && variant && std::string(variant) == "samsung") {
		const std::string samsung = base + "-samsung.tree";
		if (File::exists(samsung))
			tuningName_ = samsung;
		else
			LOG(Camss, Warning)
				<< "No " << samsung << ", using the ordinary tuning";
	}

	ipeTuning_ = readTuning(tuningName_);
	return !ipeTuning_.empty();
}

/* Opt in to the IPE preview, if the sensor, the modules and the files allow. */
void CamssCameraData::initIpePreview()
{
	const char *env = utils::secure_getenv("LIBCAMERA_CAMSS_IPE_PREVIEW");
	if (!env || std::string(env) != "1" || profile_.fixedDiagnostic)
		return;

	ipeNode_ = findVideoNode(kIpeNodeName);
	lrmeNode_ = findVideoNode(kLrmeNodeName);

	if (!moduleOption(kPixDsOption) || !moduleOption(kPixDirectOption) || !stock3a_ ||
	    ipeNode_.empty() || !loadTuning() || !dmaHeap_.isValid()) {
		LOG(Camss, Error)
			<< "IPE preview needs a camss with per-stream DS outputs, "
			<< "titan170_pix_direct=1, the "
			<< kIpeNodeName << " node, a DMA heap and the tuning tree: disabled";
		return;
	}

	ipePreview_ = true;
	modes_ = { { profile_.size, kStock3aOutputSize } };
	LOG(Camss, Info) << "IPE preview through " << ipeNode_ << " with " << tuningName_
			 << ", temporal filter "
			 << (lrmeNode_.empty() ? "off" : "with " + lrmeNode_);
}

int CamssCameraData::startIpePreview()
{
	preview_ = std::make_unique<camssipe::Preview>(
		[this](void *cookie, bool success) { ipeDone(cookie, success); },
		[this](size_t size) { return dmaHeap_.alloc("ipe-ds", size); });

	auto openNode = [](const std::string &node) {
		if (node.empty())
			return UniqueFD();
		return UniqueFD(::open(node.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC));
	};
	std::string error;
	if (!preview_->open(openNode(ipeNode_), openNode(lrmeNode_), ipeTuning_, &error)) {
		LOG(Camss, Error) << "IPE preview: " << error;
		return -EIO;
	}

	ipeNotifier_ = std::make_unique<EventNotifier>(preview_->fd(), EventNotifier::Read);
	ipeNotifier_->setEnabled(false);
	ipeNotifier_->activated.connect(this, &CamssCameraData::ipeReady);
	if (preview_->motionFd() >= 0) {
		lrmeNotifier_ = std::make_unique<EventNotifier>(preview_->motionFd(),
								EventNotifier::Read);
		lrmeNotifier_->setEnabled(false);
		lrmeNotifier_->activated.connect(this, &CamssCameraData::ipeReady);
	}

	return 0;
}

/*
 * The 3A values of a frame: the stock daemon's decision in force for it, else
 * the IPA's (sensor settings, AWB temperature, estimated lux, no DRC).
 */
void CamssCameraData::ipeValues(uint32_t sequence, camssipe::Preview::Job *job)
{
	const ipa::camss::Stock3aDecision *decision = nullptr;
	for (auto it = decisions_.rbegin(); it != decisions_.rend(); ++it) {
		if (it->applySequence <= sequence) {
			decision = &*it;
			break;
		}
	}

	job->cct = 5000;
	for (auto it = appliedParams_.rbegin(); it != appliedParams_.rend(); ++it) {
		if (it->first <= sequence) {
			job->cct = it->second.get(controls::ColourTemperature).value_or(5000);
			break;
		}
	}

	if (decision && awbAuto_)
		job->cct = decision->cct;
	if (decision && aeModes_.stock()) {
		job->lux = decision->lux;
		const float drc = decision->drc; /* packed */
		job->exposures = camssipe::Preview::exposures(decision->exposureNs,
							      decision->totalGain,
							      decision->safeGain,
							      std::max(drc, 1.0f));
		return;
	}

	ControlList sensor(controls::controls);
	addMetadata(sequence, &sensor);
	const float gain = sensor.get(controls::AnalogueGain).value_or(1.0f) *
			   sensor.get(controls::DigitalGain).value_or(1.0f);
	const int32_t us = sensor.get(controls::ExposureTime).value_or(0);
	job->lux = camssstill::luxIndex(us, gain);
	job->exposures = camssipe::Preview::exposures(us * 1000ULL, gain, gain, 1.0f);
}

/* Pair a captured IFE frame with its request and queue it on the IPE. */
void CamssCameraData::submitIpe(Request *request, FrameBuffer *ife, int64_t timestamp,
				std::optional<double> measure)
{
	const FrameMetadata &metadata = ife->metadata();
	FrameBuffer *output = request->findBuffer(&stream_);

	ipeFrames_[ife] = { request, metadata.sequence, measure };

	camssipe::Preview::Job job;
	job.cookie = ife;
	job.failed = metadata.status != FrameMetadata::FrameSuccess;
	job.ifeFd = ife->planes()[0].fd.get();
	job.ife = imageMaps_.at(ife)->planes()[0];
	job.outFd = output->planes()[0].fd.get();
	job.timestamp = timestamp;
	ipeValues(metadata.sequence, &job);
	const Rectangle window = windowAt(metadata.sequence);
	job.cut = window != ipeWindow_;
	ipeWindow_ = window;

	preview_->queue(std::move(job));
	/* A job that could not run has failed the stream already, if it must. */
	armIpe();
}

/* m2m nodes report POLLERR when idle: poll only those holding a job. */
void CamssCameraData::armIpe()
{
	if (ipeNotifier_)
		ipeNotifier_->setEnabled(preview_->ipeBusy());
	if (lrmeNotifier_)
		lrmeNotifier_->setEnabled(preview_->motionBusy());
}

void CamssCameraData::ipeReady()
{
	preview_->process();
	armIpe();
	if (running_ && !preview_->isOpen()) {
		LOG(Camss, Error) << "IPE session lost; capture stopped";
		fail();
	}
}

void CamssCameraData::ipeDone(void *cookie, bool success)
{
	FrameBuffer *ife = static_cast<FrameBuffer *>(cookie);
	auto node = ipeFrames_.extract(ife);
	if (node.empty())
		return;
	const IpeFrame &frame = node.mapped();

	/* Stop and failure close the session with jobs queued. */
	if (!running_) {
		pipe()->cancelRequest(frame.request);
		return;
	}

	FrameBuffer *output = frame.request->findBuffer(&stream_);
	FrameMetadata &metadata = output->_d()->metadata();
	metadata.status = success ? FrameMetadata::FrameSuccess : FrameMetadata::FrameError;
	for (unsigned int i = 0; i < output->planes().size(); i++)
		metadata.planes()[i].bytesused = output->planes()[i].length;
	deliver(frame.request, output, frame.sequence, frame.measure);

	int ret = capture()->queueBuffer(ife);
	if (ret) {
		LOG(Camss, Error)
			<< "Failed to requeue capture buffer: " << strerror(-ret);
		fail();
	}
}

/* Without the detector the stream goes on as with FACE_DETECT off. */
void CamssCameraData::startFaces()
{
	faces_ = {};
	faceSkipped_ = 0;
	if (faceSocket_.empty() || raw_)
		return;

	IPACameraSensorInfo info;
	faceCrop_ = sensor_->sensorInfo(&info) ? Rectangle(mode_.sensorSize) : info.analogCrop;

	if (!faceDetector_.connect(faceSocket_)) {
		LOG(Camss, Warning) << "No face detector at " << faceSocket_;
		return;
	}
	faceNotifier_ = std::make_unique<EventNotifier>(faceDetector_.fd(), EventNotifier::Read);
	faceNotifier_->activated.connect(this, &CamssCameraData::facesReady);
	LOG(Camss, Info) << "Stock face detector";
}

/* Hand a captured frame to the detector, unless it still has an earlier one. */
void CamssCameraData::submitFaces(const FrameBuffer *buffer)
{
	if (faceDetector_.busy()) {
		if (++faceSkipped_ > kFaceStuckFrames)
			dropFaces("stopped replying");
		return;
	}

	faceSkipped_ = 0;
	/* The part of the sensor's picture in the frame; not known while the zoom changes */
	const Rectangle applied = windows_.empty() ? Rectangle{} : windows_.back().second;
	if (paramsQueued_ && paramsWindow_ != applied)
		return;
	const uint32_t sequence = buffer->metadata().sequence;
	const Rectangle window = windowAt(sequence);
	const Rectangle area = window == defaultZoom()
				     ? camss::faceArea(mode_.outputSize, mode_.sensorSize)
				     : window;

	std::optional<DmaSyncer> sync;
	const Span<const uint8_t> luma = readLuma(buffer, &sync);
	if (!luma.empty() &&
	    !faceDetector_.submit(sequence, luma, mode_.outputSize, stride_,
				  mode_.sensorSize, area))
		dropFaces("failed");
}

void CamssCameraData::facesReady()
{
	std::optional<camss::Faces> faces = faceDetector_.receive();
	if (!faceDetector_.connected()) {
		dropFaces("failed");
		return;
	}
	if (!faces || !running_)
		return;

	faces_ = std::move(*faces);
	LOG(Camss, Debug) << "Faces of frame " << faces_.frame << ": " << faces_.rectangles.size()
			  << " in " << faces_.microseconds << " us";
	ipa_->setFaces(faces_.stock);
	for (Rectangle &face : faces_.rectangles)
		face = face.scaledBy(faceCrop_.size(), mode_.sensorSize)
			       .translatedBy(faceCrop_.topLeft());
}

/* No detector is no faces, rather than the last ones for good. */
void CamssCameraData::dropFaces(const char *reason)
{
	LOG(Camss, Warning) << "Face detector " << reason << ", going on without faces";
	faceNotifier_->setEnabled(false);
	faceDetector_.close();
	faces_ = {};
	if (running_)
		ipa_->setFaces(faces_.stock);
}

/* The last result, as on stock: that of an earlier frame */
void CamssCameraData::reportFaces(ControlList *metadata) const
{
	if (!metadata->get(controls::draft::FaceDetectMode).value_or(0))
		return;

	if (!faceDetector_.connected()) {
		metadata->set(controls::draft::FaceDetectMode, controls::draft::FaceDetectModeOff);
		return;
	}
	metadata->set(controls::draft::FaceDetectFaceRectangles, faces_.rectangles);
	metadata->set(controls::draft::FaceDetectFaceScores, faces_.scores);
}

void CamssCameraData::paramsBufferReady(FrameBuffer *buffer)
{
	const FrameMetadata &metadata = buffer->metadata();

	switch (metadata.status) {
	case FrameMetadata::FrameSuccess:
		LOG(Camss, Debug)
			<< "ISP parameters applied from frame " << metadata.sequence;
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
		appliedParams_.emplace_back(metadata.sequence, std::move(paramsMetadata_));
		if (appliedParams_.size() > kParamsHistory)
			appliedParams_.pop_front();
		windows_.emplace_back(metadata.sequence, paramsWindow_);
		if (windows_.size() > kParamsHistory)
			windows_.pop_front();
	}

	completeHeldRequests();
	retryWhiteBalance();
}

/*
 * Statistics may precede the previous transaction's SOF acknowledgement.
 * Use the newly free buffer before this frame ends. Waiting for the next
 * statistics would merge adjacent manual requests.
 */
void CamssCameraData::retryWhiteBalance()
{
	if (!deferredWbStats_)
		return;

	uint32_t frame = *deferredWbStats_;
	deferredWbStats_.reset();
	if (running_ && !pendingWb_.empty())
		queueParams(frame);
}

/*
 * Complete the held requests, in order, with the colour metadata of the
 * latest parameters whose first frame is not after theirs. While a buffer is
 * queued they wait, unless the stream stopped.
 */
void CamssCameraData::completeHeldRequests()
{
	while (!heldRequests_.empty() && (!paramsQueued_ || !running_)) {
		auto [request, sequence] = heldRequests_.front();
		heldRequests_.pop_front();

		for (auto it = appliedParams_.rbegin(); it != appliedParams_.rend(); ++it) {
			if (it->first <= sequence) {
				request->_d()->metadata().merge(it->second);
				break;
			}
		}

		FrameBuffer *output = request->findBuffer(&stream_);
		zoomFrame(sequence, output, &request->_d()->metadata());
		pipe()->completeBuffer(request, output);
		pipe()->completeRequest(request);
	}
}

/*
 * Update the AE/AWB modes from request controls, as the IPA does, and report
 * them in \a metadata if given. A request reports the modes in force from it
 * on.
 */
void CamssCameraData::reportModes(const ControlList &controls, ControlList *metadata)
{
	const auto awbEnable = controls.get(controls::AwbEnable);

	aeModes_.update(controls);
	if (awbEnable)
		awbAuto_ = *awbEnable;
	if (const auto faces = controls.get(controls::draft::FaceDetectMode))
		faceReport_ = *faces != controls::draft::FaceDetectModeOff;

	if (!metadata)
		return;

	metadata->set(controls::ExposureTimeMode,
		      aeModes_.exposureAuto ? controls::ExposureTimeModeAuto
				    : controls::ExposureTimeModeManual);
	metadata->set(controls::AnalogueGainMode,
		      aeModes_.gainAuto ? controls::AnalogueGainModeAuto
				: controls::AnalogueGainModeManual);
	metadata->set(controls::AwbEnable, awbAuto_);
	if (!faceSocket_.empty())
		metadata->set(controls::draft::FaceDetectMode,
			      faceReport_ ? controls::draft::FaceDetectModeSimple
					  : controls::draft::FaceDetectModeOff);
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
		      static_cast<float>(camss::sensorGain(profile_.gainModel, code)));
	if (sensorCtrls.contains(V4L2_CID_DIGITAL_GAIN)) {
		const ControlInfo &digital =
			sensor_->controls().find(V4L2_CID_DIGITAL_GAIN)->second;
		metadata->set(controls::DigitalGain,
			      static_cast<float>(sensorCtrls.get(V4L2_CID_DIGITAL_GAIN).get<int32_t>()) /
			      digital.def().get<int32_t>());
	}

	if (!afEnabled_ || raw_)
		return;

	/* The IPA state as of the latest frame it processed, not this one. */
	metadata->set(controls::AfState, afState_);
	if (lensPosition_)
		metadata->set(controls::LensPosition, *lensPosition_);
	if (auto lens = lensAt(sequence))
		metadata->set(controls::debug::LensCode, lens->first);
}

/* The lens code written last at or before a frame start, and its age */
std::optional<std::pair<int32_t, uint32_t>> CamssCameraData::lensAt(uint32_t sequence) const
{
	for (auto it = lensHistory_.rbegin(); it != lensHistory_.rend(); ++it) {
		if (it->first <= sequence)
			return std::make_pair(it->second, sequence - it->first);
	}

	return std::nullopt;
}

/*
 * The luma of a captured frame while \a sync lives, or empty. The frame is read
 * in the internal buffer, as the request buffer may be uncached; with a direct
 * stream there is only the request buffer.
 */
Span<const uint8_t> CamssCameraData::readLuma(const FrameBuffer *buffer,
					      std::optional<DmaSyncer> *sync)
{
	auto it = imageMaps_.find(buffer);
	if (direct_ || ipe_) {
		sync->emplace(buffer->planes()[0].fd, DmaSyncer::SyncType::Read);
		if (it == imageMaps_.end()) {
			auto map = std::make_unique<MappedFrameBuffer>(buffer,
								       MappedFrameBuffer::MapFlag::Read);
			if (map->isValid())
				it = imageMaps_.emplace(buffer, std::move(map)).first;
		}
	}
	return it == imageMaps_.end() ? Span<const uint8_t>{} : it->second->planes()[0];
}

/*
 * Measure the focus of a captured frame and pass it to the IPA with the lens
 * code the frame was exposed with.
 */
std::optional<double> CamssCameraData::processFocus(const FrameBuffer *buffer)
{
	auto start = std::chrono::steady_clock::now();
	std::optional<DmaSyncer> sync;
	const Span<const uint8_t> luma = readLuma(buffer, &sync);
	if (luma.empty())
		return std::nullopt;

	uint32_t sequence = buffer->metadata().sequence;
	double measure = camss::focusMeasure(luma, mode_.outputSize, stride_);
	auto time = std::chrono::steady_clock::now() - start;
	LOG(Camss, Debug)
		<< "Focus measure of frame " << sequence << ": " << measure << " in "
		<< std::chrono::duration_cast<std::chrono::microseconds>(time).count()
		<< " us";

	if (auto lens = lensAt(sequence))
		ipa_->processFocus(sequence, measure, lens->first, lens->second);

	return measure;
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
	lastStatsSequence_ = metadata.sequence;

	if (!pdRunning_) {
		sendStats(buffer, nullptr);
		return;
	}

	/* Still waiting: its PD frame was lost. */
	if (heldStats_)
		sendStats(std::exchange(heldStats_, nullptr), nullptr);
	heldStats_ = buffer;
	matchPd();
}

void CamssCameraData::pdBufferReady(FrameBuffer *buffer)
{
	if (buffer->metadata().status == FrameMetadata::FrameCancelled || !running_)
		return;

	if (buffer->metadata().status != FrameMetadata::FrameSuccess) {
		pdVideo_->queueBuffer(buffer);
		return;
	}

	pdReady_.push_back(buffer);
	matchPd();

	/* Keep the hardware fed when no statistics come. */
	while (pdReady_.size() > kPdBufferCount / 2) {
		pdVideo_->queueBuffer(pdReady_.front());
		pdReady_.pop_front();
	}
}

/* Hand the waiting statistics to the IPA with the PD frame of its exposure. */
void CamssCameraData::matchPd()
{
	while (heldStats_ && !pdReady_.empty()) {
		FrameBuffer *pd = pdReady_.front();
		const int64_t delta = static_cast<int64_t>(pd->metadata().timestamp) -
				      static_cast<int64_t>(heldStats_->metadata().timestamp);
		if (delta < -kPdMatchNs) {
			pdVideo_->queueBuffer(pd);
			pdReady_.pop_front();
			continue;
		}
		/* A later PD frame: the one of these statistics was dropped. */
		if (delta > kPdMatchNs) {
			pd = nullptr;
		} else {
			pdReady_.pop_front();
		}
		sendStats(std::exchange(heldStats_, nullptr), pd);
	}
}

void CamssCameraData::sendStats(FrameBuffer *stats, FrameBuffer *pd)
{
	if (pd)
		statsPd_[stats->cookie()] = pd;
	ipa_->processStats(stats->metadata().sequence, stats->cookie(),
			   stats->metadata().planes()[0].bytesused,
			   delayedCtrls_->get(stats->metadata().sequence),
			   pd ? pd->cookie() : 0);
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

	auto pd = statsPd_.find(bufferId);
	if (pd != statsPd_.end()) {
		pdVideo_->queueBuffer(pd->second);
		statsPd_.erase(pd);
	}

	/* Without statistics AE and AWB hold, the capture continues. */
	const uint32_t statsFrame = (*it)->metadata().sequence;
	int ret = stats_->queueBuffer(it->get());
	if (ret)
		LOG(Camss, Error)
			<< "Failed to requeue statistics buffer: " << strerror(-ret);

	queueParams(statsFrame);
}

void CamssCameraData::setSensorControls(const ControlList &sensorControls,
					uint32_t applyFrame)
{
	if (running_)
		sensorControls_.queue(applyFrame, sensorControls);
}

void CamssCameraData::frameStarted(uint32_t sequence)
{
	const std::optional<ControlList> update = sensorControls_.take(sequence, sensorDelay_);
	if (update && !delayedCtrls_->push(*update))
		LOG(Camss, Error) << "Sensor controls refused at frame " << sequence;

	delayedCtrls_->applyControls(sequence);

	startedFrame_ = sequence;
	moveLens();
}

/*
 * Move the lens towards the code asked for, one step a frame as stock. The
 * first step does not wait for a frame start: the next statistics have to show
 * it, or stock's contrast sweep stops a step past the sharpest code.
 */
void CamssCameraData::moveLens()
{
	if (!camss::kCalibratedLens)
		return;
	if (!pendingLens_ ||
	    (!lensHistory_.empty() && lensHistory_.back().first == startedFrame_))
		return;

	/* The driver moved the lens to the code it holds when it was opened. */
	const int32_t from = lensHistory_.empty() ? sensor_->focusLens()->focusPosition()
						  : lensHistory_.back().second;
	const int32_t code = camss::lensStep(from, *pendingLens_);
	/* Rewriting the same code would restart the settle time. */
	if (code != from || lensHistory_.empty()) {
		int ret = sensor_->focusLens()->setFocusPosition(code);
		if (ret) {
			/* Retried at the next frame start, the IPA waits for it. */
			LOG(Camss, Warning)
				<< "Failed to set the lens to " << code
				<< ": " << strerror(-ret);
			return;
		}
		LOG(Camss, Debug) << "Lens to " << code << " in frame " << startedFrame_;
		lensHistory_.emplace_back(startedFrame_, code);
		if (lensHistory_.size() > kLensHistory)
			lensHistory_.pop_front();
	}
	/* A longer move goes on at the next frame start. */
	if (code == std::clamp(*pendingLens_, camss::kLensMin, camss::kLensMax))
		pendingLens_.reset();
}

/*
 * Not gated on running_: an isolated IPA's start() update may arrive before
 * start() returns. Stop resets what arrives while it flushes the IPA.
 */
void CamssCameraData::focusUpdated(int32_t afState, int32_t lensCode,
				   float lensPosition)
{
	/* Raw streams have no focus measure: the lens holds. */
	if (!afEnabled_ || raw_)
		return;

	afState_ = afState;
	if (lensCode >= 0) {
		pendingLens_ = lensCode;
		moveLens();
	}
	if (lensPosition >= 0)
		lensPosition_ = lensPosition;
}

/* Ask the IPA for a live update once the parameters buffer is back. */
void CamssCameraData::queueParams(uint32_t statsFrame)
{
	if (!paramsUpdates_)
		return;
	if (paramsBusy_) {
		if (!pendingWb_.empty())
			deferredWbStats_ = statsFrame;
		return;
	}

	/*
	 * Statistics for N are available after its completion. The next
	 * commit window is the end of N+1, with RUP at the start of N+2.
	 * Use the image queue, not the number of buffers the client owns.
	 * A late stats completion must never rewind a newer request.
	 */
	while (!warming_ && !pendingWb_.empty()) {
		const auto &[ordinal, wb] = pendingWb_.front();
		const int32_t lookahead = static_cast<int32_t>(statsFrame + 2 - nextImage_);
		if (ordinal >= delivered_ &&
		    (lookahead < 0 || ordinal - delivered_ > static_cast<uint32_t>(lookahead)))
			break;
		LOG(Camss, Debug) << "WB request " << ordinal << " at stats " << statsFrame
				  << " SOF " << startedFrame_ << " next image " << nextImage_;
		ipa_->queueWhiteBalance(wb);
		pendingWb_.pop_front();
	}

	paramsBusy_ = true;
	paramsWindow_ = hardwareWindow();
	/* The kernel takes them at the end of the frame in progress. */
	ipa_->fillParams(paramsBuffers_[0]->cookie(), startedFrame_ + 1, paramsWindow_);
}

void CamssCameraData::paramsFilled(uint32_t bufferId, uint32_t bytesused,
				   const ControlList &metadata)
{
	if (!running_ || !paramsBusy_ || bufferId != paramsBuffers_[0]->cookie())
		return;

	/* Nothing changed. */
	if (!bytesused) {
		paramsBusy_ = false;
		retryWhiteBalance();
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
	paramsMetadata_ = metadata;
}

std::unique_ptr<CameraConfiguration>
PipelineHandlerCamss::generateConfiguration(Camera *camera,
					    Span<const StreamRole> roles)
{
	CamssCameraData *data = cameraData(camera);
	std::unique_ptr<CameraConfiguration> config =
		std::make_unique<CamssCameraConfiguration>(data);

	if (roles.empty())
		return config;

	if (std::find(roles.begin(), roles.end(), StreamRole::Raw) != roles.end()) {
		if (!data->rawVideo_ || roles.size() > 1) {
			LOG(Camss, Error)
				<< "Raw streams need the RDI route and run alone";
			return nullptr;
		}

		PixelFormat format = data->rawFormat(Transform::Identity);
		std::vector<SizeRange> rawSizes{ SizeRange(data->rawSize_) };
		if (data->ipa_ && !data->nativeSize_.isNull())
			rawSizes.emplace_back(data->nativeSize_);
		std::map<PixelFormat, std::vector<SizeRange>> streamFormats{
			{ format, rawSizes },
		};
		StreamConfiguration cfg(streamFormats);
		cfg.pixelFormat = format;
		cfg.size = data->rawSize_;
		cfg.bufferCount = kRawBufferCount;
		cfg.colorSpace = ColorSpace::Raw;
		config->addConfiguration(cfg);

		if (config->validate() == CameraConfiguration::Invalid)
			return nullptr;

		return config;
	}

	std::vector<SizeRange> sizes;
	for (const camss::PixMode &mode : data->modes_)
		sizes.emplace_back(mode.outputSize);

	const Size stillSize = data->rawSize_;
	bool still = false;
	if (data->stillCapable()) {
		sizes.emplace_back(stillSize);
		if (data->canEnlarge())
			sizes.emplace_back(Size{ stillSize.width * 2, stillSize.height * 2 });
		still = roles.size() == 1 && roles[0] == StreamRole::StillCapture;
	}

	std::map<PixelFormat, std::vector<SizeRange>> streamFormats{
		{ formats::NV12, sizes },
	};
	StreamConfiguration cfg(streamFormats);
	cfg.pixelFormat = formats::NV12;
	cfg.size = still ? stillSize : data->modes_.front().outputSize;
	cfg.bufferCount = !still && data->pixDirect_ && !data->ipePreview_ ? kDirectBufferCount
									  : kBufferCount;
	cfg.colorSpace = still || data->ipePreview_ ? ColorSpace::Sycc : kPixColorSpace;
	config->addConfiguration(cfg);

	if (config->validate() == CameraConfiguration::Invalid)
		return nullptr;

	return config;
}

int PipelineHandlerCamss::configure(Camera *camera, CameraConfiguration *c)
{
	CamssCameraConfiguration *config = static_cast<CamssCameraConfiguration *>(c);
	CamssCameraData *data = cameraData(camera);
	StreamConfiguration &cfg = config->at(0);

	data->raw_ = config->raw();
	data->fullStill_ = config->still() && cfg.size != data->rawSize_ && data->wantsFullStill();
	data->nativeRaw_ = data->raw_ && (!config->still() || data->fullStill_) &&
			   !data->nativeSize_.isNull() && cfg.size == data->nativeSize_;
	data->stillMode_ = config->still() || data->nativeRaw_;
	data->enlargeStill_ = config->still() && !data->fullStill_ && cfg.size != data->rawSize_;
	if (data->enlargeStill_)
		LOG(Camss, Info) << "IPE enlargement from " << data->rawSize_ << " to " << cfg.size;
	data->rawFormat_ = data->stillMode_ ? data->rawFormat(Transform::Identity) : cfg.pixelFormat;
	data->mode_ = data->raw_ ? camss::PixMode{ data->rawSize_, data->rawSize_ }
				 : *config->mode();
	data->transform_ = config->combinedTransform();
	data->stride_ = data->stillMode_ ? data->stillSensor_->rawStride : cfg.stride;
	/* The IFE stride: the IPE preview's request buffers have their own. */
	if (data->ipePreview_ && !data->raw_)
		data->stride_ = camssipe::Preview::kWidth;

	/* Converts the vendor tuning on first use. */
	std::string error;
	if (data->fullStill_) {
		if (!data->nativeRaw_ ||
		    !camssstill::loadFullSizeBps(*data->stillSensor_, &data->fullBps_, &error)) {
			LOG(Camss, Error) << "Native BPS unavailable: " << error;
			return -EINVAL;
		}
	} else if (config->still() && !data->still_.load(&error, *data->stillSensor_, true)) {
		LOG(Camss, Error) << "No ICP stills: " << error;
		return -EINVAL;
	}
	if (data->enlargeStill_ && data->stillSensor_ == &camssstill::kFrontSensor &&
	    !data->still_.native())
		return -ENOTSUP;
	if (config->still() && !data->fullStill_)
		data->loadMfnr();

	data->wide_ = data->wideWanted_ && data->wideStatistics_.value_or(true) &&
		      !data->raw_ && !data->stillMode_ && !data->ipePreview_ &&
		      data->mode_.outputSize != kStock3aOutputSize;
	if (data->wide_)
		data->mode_.sensorSize = kWideSensorSize;

	int ret = data->setupRoute();
	if (data->wide_ && (ret || !data->hasWideStatistics())) {
		data->wide_ = false;
		data->mode_ = *config->mode();
		ret = data->setupRoute();
	}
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

	if (data->ipa_) {
		ipa::camss::IPAConfigInfo ipaConfig;
		ret = data->ipaConfigInfo(&ipaConfig);
		if (ret)
			return ret;

		ret = data->ipa_->configure(ipaConfig, &data->ipaControls_);
		if (ret)
			return ret;
	}

	data->updateControlInfo();
	data->previewLine_ = data->lineDuration_;

	cfg.setStream(&data->stream_);

	return 0;
}

int PipelineHandlerCamss::exportFrameBuffers(Camera *camera, Stream *stream,
					     std::vector<std::unique_ptr<FrameBuffer>> *buffers)
{
	CamssCameraData *data = cameraData(camera);
	const StreamConfiguration &cfg = stream->configuration();

	if (!data->dmaHeap_.isValid())
		return -ENODEV;

	if ((data->nativeRaw_ && !data->fullStill_) || (data->raw_ && !data->stillMode_))
		return data->dmaHeap_.exportBuffers(cfg.bufferCount, { cfg.frameSize }, buffers);

	if (data->ipePreview_ && !data->raw_)
		return data->dmaHeap_.exportBuffers(cfg.bufferCount,
						    { camssipe::Preview::kOutChromaOffset,
						      camssipe::Preview::kOutSize -
							      camssipe::Preview::kOutChromaOffset },
						    buffers);

	unsigned int lumaSize = cfg.stride * cfg.size.height;
	return data->dmaHeap_.exportBuffers(cfg.bufferCount,
					    { lumaSize, lumaSize / 2 }, buffers);
}

int PipelineHandlerCamss::start(Camera *camera, const ControlList *controls)
{
	CamssCameraData *data = cameraData(camera);

	const char *env = utils::secure_getenv("LIBCAMERA_CAMSS_WARMUP");
	data->warmLimit_ = env ? strtoul(env, nullptr, 10) : kWarmupFrames;
	data->warmFrames_ = 0;
	if (data->nativeRaw_)
		data->lineDuration_ = data->previewLine_;
	data->converged_ = false;
	data->startControls_ = controls ? *controls : ControlList(controls::controls);

	const bool recent = data->convergedAt_ &&
			    std::chrono::steady_clock::now() - *data->convergedAt_ < kConvergedFor;
	/* Stock 3A only: without titan170_3a frames are handed out at once. */
	const bool warm = data->stock3a_ && data->ipa_ && data->warmLimit_ && (!recent || data->nativeRaw_);

	/* A cold still warms up on the PIX route of the raw stream's mode. */
	bool still = false;
	if (warm && data->stillMode_) {
		for (const camss::PixMode &mode : data->modes_) {
			if (mode.sensorSize != data->rawSize_)
				continue;

			data->raw_ = false;
			data->mode_ = mode;
			data->stride_ = utils::alignUp(mode.outputSize.width,
						       camss::kPixWidthAlignment);
			still = true;
			break;
		}
	}

	if (data->nativeRaw_ && !still)
		return -ENOTSUP;
	if (!data->stillMode_ || still) {
		data->decision_.reset();
		data->photoRule_ = {};
		data->exposures_.clear();
	}

	/* The photo's type and exposure depend on these. */
	if (data->ipa_ && controls)
		data->reportModes(*controls, nullptr);
	data->hdrMode_ = controls ? controls->get(controls::HdrMode) : std::nullopt;

	/* releaseStream() below clears these. */
	data->warming_ = warm && !data->raw_;
	data->stillPending_ = still;
	int ret = data->prepareStream(controls);
	if (!ret && data->fixedTiming())
		ret = data->startFixedControls();
	if (!data->ipa_ && !data->fixedTiming())
		LOG(Camss, Warning) << "Unqualified fixed diagnostic: SensorTimestamp remains"
				     " legacy SOF/end of exposure, not exposure start";
	if (!ret) {
		data->setOisMode();
		ret = data->streamOn();
	}

	if (ret) {
		LOG(Camss, Error) << "Failed to start: " << strerror(-ret);
		data->releaseStream();
		return ret;
	}

	data->rawControlsIgnored_ = false;
	return 0;
}

void PipelineHandlerCamss::finishWarmup(CamssCameraData *data)
{
	/* stop() clears running_. */
	if (data->running_ && !data->raw_ && data->stillMode_)
		data->startStill();
}

void PipelineHandlerCamss::stopDevice(Camera *camera)
{
	CamssCameraData *data = cameraData(camera);

	data->releaseStream();
	/* Closing the ICP nodes lets the ICP suspend. */
	data->still_.close();
	/* Their images completed; stop ends the wait for parameters. */
	data->completeHeldRequests();
	data->appliedParams_.clear();
	data->cancelPendingRequests();
}

int PipelineHandlerCamss::queueRequestDevice(Camera *camera, Request *request)
{
	CamssCameraData *data = cameraData(camera);

	/* The base class cancels the request on error. */
	if (!data->running_)
		return -EIO;

	const FrameBuffer *output = request->findBuffer(&data->stream_);
	if (!output)
		return -ENOENT;

	if (data->ipe_) {
		Span<const FrameBuffer::Plane> planes = output->planes();
		if (planes.size() != 2 || planes[0].fd.get() != planes[1].fd.get() ||
		    planes[0].offset ||
		    planes[1].offset != camssipe::Preview::kOutChromaOffset ||
		    planes[1].offset + planes[1].length < camssipe::Preview::kOutSize) {
			LOG(Camss, Error) << "IPE preview needs NV12 with chroma after 1088 lines";
			return -EINVAL;
		}
	}

	if (const auto mode = request->controls().get(controls::HdrMode))
		data->hdrMode_ = *mode;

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
	data->setZoom(request->controls());

	/*
	 * The node completes buffers in queue order, as pendingRequests_.
	 * During a warm-up they wait for queuePending().
	 */
	if (data->direct_ && !data->warming_) {
		ret = data->capture()->queueBuffer(request->findBuffer(&data->stream_));
		if (ret)
			return ret;
	}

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
		const ControlList &requested = request->controls();
		const uint64_t ordinal = data->delivered_ + data->pendingRequests_.size();
		/* Seed the first request during warm-up. Later requests can
		 * already be queued while earlier frames are being exposed. */
		if (data->direct_ && data->paramsUpdates_ && ordinal &&
		    (requested.contains(controls::AwbEnable.id()) ||
		     requested.contains(controls::ColourGains.id()))) {
			ControlList immediate(controls::controls);
			ControlList wb(controls::controls);
			for (const auto &[id, value] : requested) {
				if (id == controls::AwbEnable.id() || id == controls::ColourGains.id())
					wb.set(id, value);
				else
					immediate.set(id, value);
			}
			data->pendingWb_.emplace_back(ordinal, std::move(wb));
			data->ipa_->queueRequest(immediate);
		} else {
			data->ipa_->queueRequest(requested);
		}
		data->reportModes(requested, &request->_d()->metadata());
	}

	data->pendingRequests_.push_back(request);
	return 0;
}

bool PipelineHandlerCamss::acquireDevice(Camera *camera)
{
	CamssCameraData *data = cameraData(camera);

	if (acquired_) {
		LOG(Camss, Error) << acquired_->id() << " is in use, " << camera->id()
				  << " shares its image processor";
		return false;
	}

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

	if (data->pdVideo_ && data->pdVideo_->open()) {
		if (data->stats_)
			data->stats_->close();
		if (data->params_)
			data->params_->close();
		data->video_->close();
		return false;
	}

	if (data->rawVideo_ && data->rawVideo_->open()) {
		if (data->pdVideo_)
			data->pdVideo_->close();
		if (data->stats_)
			data->stats_->close();
		if (data->params_)
			data->params_->close();
		data->video_->close();
		return false;
	}

	acquired_ = camera;
	return true;
}

void PipelineHandlerCamss::releaseDevice(Camera *camera)
{
	CamssCameraData *data = cameraData(camera);

	/* Leave the CSID to the simple pipeline handler's cameras. */
	if (data->pdLink_ && data->pdLink_->flags() & MEDIA_LNK_FL_ENABLED)
		data->pdLink_->setEnabled(false);
	for (const std::vector<MediaLink *> *links : { &data->links_, &data->rawLinks_ }) {
		if (!links->empty() && links->back()->flags() & MEDIA_LNK_FL_ENABLED)
			links->back()->setEnabled(false);
	}

	if (data->rawVideo_)
		data->rawVideo_->close();
	if (data->pdVideo_)
		data->pdVideo_->close();
	if (data->stats_)
		data->stats_->close();
	if (data->params_)
		data->params_->close();
	data->video_->close();
	acquired_ = nullptr;
}

bool PipelineHandlerCamss::match(DeviceEnumerator *enumerator)
{
	DeviceMatch dm("qcom-camss");
	dm.add(kCsidEntity);
	dm.add(kVfeEntity);

	std::shared_ptr<MediaDevice> media = acquireMediaDevice(enumerator, dm);
	if (!media)
		return false;

	/* An earlier instance already registered the camera and shared it. */
	if (media->shared())
		return false;

	const char *experimental = utils::secure_getenv("LIBCAMERA_CAMSS_EXPERIMENTAL_SENSOR");
	const char *cameras = utils::secure_getenv("LIBCAMERA_CAMSS_CAMERAS");
	unsigned int registered = 0;
	for (MediaEntity *entity : media->entities()) {
		if (entity->function() != MEDIA_ENT_F_CAM_SENSOR)
			continue;

		const std::string model = entity->name().substr(0, entity->name().find(' '));
		const auto profile = camss::selectSensorProfile(model,
								experimental ? experimental : "",
								cameras ? cameras : "");
		if (!profile)
			continue;

		std::unique_ptr<CamssCameraData> data =
			std::make_unique<CamssCameraData>(this);
		if (data->init(media.get(), entity, *profile)) {
			LOG(Camss, Warning) << "No PIX path for " << entity->name()
					    << ", left to the simple pipeline handler";
			continue;
		}

		const std::string id = data->sensor_->id();
		std::set<Stream *> streams{ &data->stream_ };
		std::shared_ptr<Camera> camera =
			Camera::create(std::move(data), id, streams);
		registerCamera(std::move(camera));
		registered++;
	}
	if (!registered)
		return false;

	/* Leave the other sensors to the simple pipeline handler. */
	media->share();

	return true;
}

REGISTER_PIPELINE_HANDLER(PipelineHandlerCamss, "camss")

} /* namespace libcamera */
