/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2019, Collabora Ltd.
 *     Author: Nicolas Dufresne <nicolas.dufresne@collabora.com>
 *
 * GStreamer Capture Element
 */

/**
 * \todo The following is a list of items that needs implementation in the GStreamer plugin
 *  - Implement GstElement::send_event
 *    + Allowing application to use FLUSH/FLUSH_STOP
 *    + Prevent the main thread from accessing streaming thread
 *  - Add application driven request (snapshot)
 *  - Add buffer importation support
 *    + Evaluate the feasibility of memory:DMAbuf support
 *
 *  Requires new libcamera API:
 *  - Add timestamp support
 */

#include "gstlibcamerasrc.h"
#include "gstlibcamera-timestamp.h"

#include <algorithm>
#include <atomic>
#include <queue>
#include <time.h>
#include <tuple>
#include <utility>
#include <vector>

#include <libcamera/camera.h>
#include <libcamera/camera_manager.h>
#include <libcamera/control_ids.h>

#include <gst/base/base.h>

#include "gstlibcamera-controls.h"
#include "gstlibcamera-raw-ring.h"
#include "gstlibcamera-utils.h"
#include "gstlibcameraallocator.h"
#include "gstlibcamerapad.h"
#include "gstlibcamerapool.h"

using namespace libcamera;

GST_DEBUG_CATEGORY_STATIC(source_debug);
#define GST_CAT_DEFAULT source_debug

struct RequestWrap {
	RequestWrap(std::unique_ptr<Request> request);
	~RequestWrap();

	void attachBuffer(GstPad *srcpad, GstBuffer *buffer);
	GstBuffer *detachBuffer(GstPad *srcpad);

	std::unique_ptr<Request> request_;
	bool liveTone_ = false; /* of the property, when it was queued */

	GstClockTime latency_;
	GstClockTime pts_;
	GstClockTime readout_; /* CLOCK_BOOTTIME */
	GstClockTime exposure_;
};

RequestWrap::RequestWrap(std::unique_ptr<Request> request)
	: request_(std::move(request)), latency_(0), pts_(GST_CLOCK_TIME_NONE),
	  readout_(GST_CLOCK_TIME_NONE), exposure_(GST_CLOCK_TIME_NONE)
{
}

RequestWrap::~RequestWrap()
{
	if (!request_)
		return;

	for (const auto &[stream, fb] : request_->buffers()) {
		auto *buffer = reinterpret_cast<GstBuffer *>(fb->cookie());
		if (buffer)
			gst_buffer_unref(buffer);

		fb->setCookie(0);
	}
}

void RequestWrap::attachBuffer(GstPad *srcpad, GstBuffer *buffer)
{
	FrameBuffer *fb = gst_libcamera_buffer_get_frame_buffer(buffer);
	Stream *stream = gst_libcamera_pad_get_stream(srcpad);

	request_->addBuffer(stream, fb);
	fb->setCookie(reinterpret_cast<uint64_t>(buffer));
}

GstBuffer *RequestWrap::detachBuffer(GstPad *srcpad)
{
	const Stream *stream = gst_libcamera_pad_get_stream(srcpad);
	FrameBuffer *fb = request_->findBuffer(stream);
	if (!fb)
		return nullptr;

	auto *buffer = reinterpret_cast<GstBuffer *>(fb->cookie());

	fb->setCookie(0);

	g_assert(!buffer || fb == gst_libcamera_buffer_get_frame_buffer(buffer));

	return buffer;
}

/*
 * With raw frames beside the viewfinder: the requests in the camera, each with
 * one of the large raw buffers, two of them for the sensor's frames to come and
 * one for the processing.
 */
constexpr unsigned int kRawRequests = 4;
/*
 * The buffers of a pad, which downstream holds too. A display and an encoder
 * that both start up hold four for longer than a frame: the camera then has
 * none for the next one, which is lost.
 */
constexpr unsigned int kPadBuffers = 8;

constexpr const char *kMeteringMeta = "SunfishMetering";

/*
 * What the camera measured on this frame, for the tone mapping of the
 * viewfinder: exposure time in ms times gain of the sensor frame, its digital
 * gain, the short and the long target, the share of the picture that needs the
 * long one and the brightness that one aims at.
 */
static void addMetering(GstBuffer *buffer, const ControlList &metadata)
{
	const auto frame = metadata.get(controls::debug::GcamFrameTet);
	const auto digital = metadata.get(controls::debug::IspDigitalGain);
	const auto shortTet = metadata.get(controls::debug::GcamShortTet);
	const auto longTet = metadata.get(controls::debug::GcamLongTet);
	const auto share = metadata.get(controls::debug::GcamPureFraction);
	const auto level = metadata.get(controls::debug::GcamTargetLong);
	if (!frame || !digital || !shortTet || !longTet || !share || !level)
		return;

	GstCustomMeta *meta = gst_buffer_add_custom_meta(buffer, kMeteringMeta);
	if (meta)
		gst_structure_set(gst_custom_meta_get_structure(meta),
				  "frame", G_TYPE_DOUBLE, static_cast<double>(*frame),
				  "digital", G_TYPE_DOUBLE, static_cast<double>(*digital),
				  "short", G_TYPE_DOUBLE, static_cast<double>(*shortTet),
				  "long", G_TYPE_DOUBLE, static_cast<double>(*longTet),
				  "share", G_TYPE_DOUBLE, static_cast<double>(*share),
				  "level", G_TYPE_DOUBLE, static_cast<double>(*level),
				  nullptr);
}

/* Used for C++ object with destructors. */
struct GstLibcameraSrcState {
	GstLibcameraSrc *src_;

	std::shared_ptr<CameraManager> cm_;
	std::shared_ptr<Camera> cam_;
	std::unique_ptr<CameraConfiguration> config_;

	std::vector<GstPad *> srcpads_; /* Protected by stream_lock */

	/*
	 * Contention on this lock_ must be minimized, as it has to be taken in
	 * the realtime-sensitive requestCompleted() handler to protect
	 * queuedRequests_ and completedRequests_.
	 *
	 * stream_lock must be taken before lock_ in contexts where both locks
	 * need to be taken. In particular, this means that the lock_ must not
	 * be held while calling into other graph elements (e.g. when calling
	 * gst_pad_query()).
	 */
	GMutex lock_;
	std::queue<std::unique_ptr<RequestWrap>> queuedRequests_;
	std::queue<std::unique_ptr<RequestWrap>> completedRequests_;

	/* Cancellations in a row that no stop() of ours asked for. */
	std::atomic<bool> stopping_ = false;
	unsigned int cancelled_ = 0;

	ControlList initControls_{ controls::controls };
	/*
	 * The raw frames beside the pads' streams, or no rawStream_. ring_ is
	 * protected by lock_.
	 */
	Stream *rawStream_ = nullptr;
	libcamera::gst::RawRing ring_;

	guint group_id_;
	/* Shared with the property handlers, protected by GST_OBJECT_LOCK(src_). */
	GstCameraControls controls_;

	int queueRequest();
	void requestCompleted(Request *request);
	int processRequest();
	void clearRequests();
	void clearRing();
	int takeRaw(int socket, unsigned int count);
	ControlList initialControls();
};

struct _GstLibcameraSrc {
	GstElement parent;

	GRecMutex stream_lock;
	GstTask *task;

	gchar *camera_name;
	GstStructure *sensor_config;
	guint raw_ring;
	gboolean live_tone;
	gboolean torch;
	gfloat zoom_ratio;

	std::atomic<GstEvent *> pending_eos;

	GstLibcameraSrcState *state;
	GstLibcameraAllocator *allocator;
	GstFlowCombiner *flow_combiner;
};

enum {
	PROP_0,
	PROP_CAMERA_NAME,
	PROP_SENSOR_CONFIG,
	PROP_RAW_RING,
	PROP_LIVE_TONE,
	PROP_TORCH,
	PROP_ZOOM_RATIO,
	PROP_LAST
};

enum {
	SIGNAL_TAKE_RAW,
	SIGNAL_LAST
};

static guint gst_libcamera_src_signals[SIGNAL_LAST];

static void gst_libcamera_src_child_proxy_init(gpointer g_iface,
					       gpointer iface_data);

G_DEFINE_TYPE_WITH_CODE(GstLibcameraSrc, gst_libcamera_src, GST_TYPE_ELEMENT,
			G_IMPLEMENT_INTERFACE(GST_TYPE_CHILD_PROXY,
					      gst_libcamera_src_child_proxy_init)
			GST_DEBUG_CATEGORY_INIT(source_debug, "libcamerasrc", 0,
						"libcamera Source"))

#define TEMPLATE_CAPS GST_STATIC_CAPS("video/x-raw; image/jpeg; video/x-bayer")

/* For the simple case, we have a src pad that is always present. */
GstStaticPadTemplate src_template = {
	"src", GST_PAD_SRC, GST_PAD_ALWAYS, TEMPLATE_CAPS
};

/* More pads can be requested in state < PAUSED */
GstStaticPadTemplate request_src_template = {
	"src_%u", GST_PAD_SRC, GST_PAD_REQUEST, TEMPLATE_CAPS
};

/* Must be called with stream_lock held. */
int GstLibcameraSrcState::queueRequest()
{
	{
		GLibLocker locker(&lock_);
		if (rawStream_ && queuedRequests_.size() >= kRawRequests)
			return -ENOBUFS;
	}

	std::unique_ptr<Request> request = cam_->createRequest();
	if (!request)
		return -ENOMEM;

	std::unique_ptr<RequestWrap> wrap =
		std::make_unique<RequestWrap>(std::move(request));

	for (GstPad *srcpad : srcpads_) {
		GstLibcameraPool *pool = gst_libcamera_pad_get_pool(srcpad);
		GstBuffer *buffer;
		GstFlowReturn ret;

		ret = gst_buffer_pool_acquire_buffer(GST_BUFFER_POOL(pool),
						     &buffer, nullptr);
		if (ret != GST_FLOW_OK) {
			/*
			 * RequestWrap has ownership of the request, and we
			 * won't be queueing this one due to lack of buffers.
			 */
			return -ENOBUFS;
		}

		wrap->attachBuffer(srcpad, buffer);
	}

	/*
	 * Request creation is speculative until all pads have a buffer.
	 * applyControls() consumes pending settings. Leave them queued
	 * when the pool is temporarily exhausted.
	 */
	{
		GLibLocker locker(GST_OBJECT(src_));
		controls_.applyControls(wrap->request_->controls());
		wrap->liveTone_ = src_->live_tone;
		if (cam_->controls().count(&controls::debug::LiveTone))
			wrap->request_->controls().set(controls::debug::LiveTone,
						       wrap->liveTone_);
		if (cam_->controls().count(&controls::debug::Torch))
			wrap->request_->controls().set(controls::debug::Torch, !!src_->torch);
		if (cam_->controls().count(&controls::debug::ZoomRatio))
			wrap->request_->controls().set(controls::debug::ZoomRatio, src_->zoom_ratio);
	}

	GST_TRACE_OBJECT(src_, "Requesting buffers");

	{
		GLibLocker locker(&lock_);
		FrameBuffer *raw = nullptr;
		if (rawStream_) {
			/* Without a free buffer the viewfinder goes on alone. */
			raw = ring_.acquire();
			if (raw && wrap->request_->addBuffer(rawStream_, raw)) {
				ring_.put(raw, nullptr);
				raw = nullptr;
			}
		}
		int ret = cam_->queueRequest(wrap->request_.get());
		if (ret) {
			/* No completion will bring the buffers back. */
			if (raw)
				ring_.put(raw, nullptr);
			return ret;
		}
		queuedRequests_.push(std::move(wrap));
	}

	/* The RequestWrap will be deleted in the completion handler. */
	return 0;
}

void
GstLibcameraSrcState::requestCompleted(Request *request)
{
	GST_DEBUG_OBJECT(src_, "buffers are ready");

	std::unique_ptr<RequestWrap> wrap;

	{
		GLibLocker locker(&lock_);

		{
			GLibLocker controlsLocker(GST_OBJECT(src_));
			controls_.readMetadata(request->metadata());
		}

		wrap = std::move(queuedRequests_.front());
		queuedRequests_.pop();

		FrameBuffer *raw = rawStream_ ? request->findBuffer(rawStream_) : nullptr;
		if (raw)
			ring_.put(raw, request->status() == Request::RequestComplete
					       ? &request->metadata() : nullptr);
	}

	g_return_if_fail(wrap->request_.get() == request);

	if ((request->status() == Request::RequestCancelled)) {
		GST_DEBUG_OBJECT(src_, "Request was cancelled");
		/*
		 * A pipeline handler that gives up cancels every request from
		 * then on. A few are only lost frames, up to all of those in the
		 * camera; the task has to go on and queue others then.
		 */
		if (stopping_)
			return;
		if (++cancelled_ > kRawRequests) {
			GST_ELEMENT_ERROR(src_, RESOURCE, FAILED,
					  ("Camera capture failed."),
					  ("The camera cancels all requests"));
			gst_task_stop(src_->task);
		} else {
			gst_task_resume(src_->task);
		}
		return;
	}
	cancelled_ = 0;

	if (GST_ELEMENT_CLOCK(src_)) {
		GstClockTime gst_base_time = GST_ELEMENT(src_)->base_time;
		GstClockTime gst_now = gst_clock_get_time(GST_ELEMENT_CLOCK(src_));
		uint64_t mono_now = g_get_monotonic_time() * 1000;
		struct timespec boot;
		uint64_t boot_now = 0;
		if (!clock_gettime(CLOCK_BOOTTIME, &boot))
			boot_now = boot.tv_sec * 1000000000ULL + boot.tv_nsec;

		std::optional<uint64_t> capture;
		for (const auto &item : request->buffers()) {
			const FrameMetadata &frame = item.second->metadata();
			if (frame.status == FrameMetadata::FrameSuccess &&
			    frame.timestamp && frame.timestamp <= mono_now &&
			    (!capture || frame.timestamp < *capture))
				capture = frame.timestamp;
		}
		auto timing = libcamera::gst::frameTiming(
			request->metadata().get(controls::SensorTimestamp), capture,
			boot_now, mono_now, gst_now, gst_base_time);
		if (timing) {
			wrap->pts_ = timing->pts;
			wrap->latency_ = timing->latency;
		}

		if (capture && boot_now) {
			wrap->readout_ = boot_now - (mono_now - *capture);
			const auto exposure = request->metadata().get(controls::ExposureTime);
			if (exposure && *exposure > 0)
				wrap->exposure_ = *exposure * GST_USECOND;
		}
	}

	{
		GLibLocker locker(&lock_);
		completedRequests_.push(std::move(wrap));
	}

	gst_task_resume(src_->task);
}

static void
gst_libcamera_extrapolate_info(GstVideoInfo *info, guint32 stride)
{
	guint i, estride;
	gsize offset = 0;

	/* This should be updated if tiled formats get added in the future. */
	for (i = 0; i < GST_VIDEO_INFO_N_PLANES(info); i++) {
		estride = gst_video_format_info_extrapolate_stride(info->finfo, i, stride);
		info->stride[i] = estride;
		info->offset[i] = offset;
		offset += estride * GST_VIDEO_FORMAT_INFO_SCALE_HEIGHT(info->finfo, i,
								       GST_VIDEO_INFO_HEIGHT(info));
	}
}

static GstFlowReturn
gst_libcamera_video_frame_copy(GstBuffer *src, GstBuffer *dest,
			       const GstVideoInfo *dest_info, guint32 stride)
{
	/*
	 * When dropping support for versions earlier than v1.22.0, use
	 *
	 * g_auto (GstVideoFrame) src_frame = GST_VIDEO_FRAME_INIT;
	 * g_auto (GstVideoFrame) dest_frame = GST_VIDEO_FRAME_INIT;
	 *
	 * and drop the gst_video_frame_unmap() calls.
	 */
	GstVideoFrame src_frame, dest_frame;
	GstVideoInfo src_info = *dest_info;

	gst_libcamera_extrapolate_info(&src_info, stride);
	src_info.size = gst_buffer_get_size(src);

	if (!gst_video_frame_map(&src_frame, &src_info, src, GST_MAP_READ)) {
		GST_ERROR("Could not map src buffer");
		return GST_FLOW_ERROR;
	}

	/*
	 * When dropping support for versions earlier than 1.20.0, drop the
	 * const_cast<>().
	 */
	if (!gst_video_frame_map(&dest_frame, const_cast<GstVideoInfo *>(dest_info),
				 dest, GST_MAP_WRITE)) {
		GST_ERROR("Could not map dest buffer");
		gst_video_frame_unmap(&src_frame);
		return GST_FLOW_ERROR;
	}

	if (!gst_video_frame_copy(&dest_frame, &src_frame)) {
		GST_ERROR("Could not copy frame");
		gst_video_frame_unmap(&src_frame);
		gst_video_frame_unmap(&dest_frame);
		return GST_FLOW_ERROR;
	}

	gst_video_frame_unmap(&src_frame);
	gst_video_frame_unmap(&dest_frame);

	return GST_FLOW_OK;
}

/* Must be called with stream_lock held. */
int GstLibcameraSrcState::processRequest()
{
	std::unique_ptr<RequestWrap> wrap;
	int err = 0;

	{
		GLibLocker locker(&lock_);

		if (!completedRequests_.empty()) {
			wrap = std::move(completedRequests_.front());
			completedRequests_.pop();
		}

		if (completedRequests_.empty())
			err = -ENOBUFS;
	}

	if (!wrap)
		return -ENOBUFS;

	GstFlowReturn ret = GST_FLOW_OK;
	gst_flow_combiner_reset(src_->flow_combiner);

	for (gsize i = 0; i < srcpads_.size(); i++) {
		GstPad *srcpad = srcpads_[i];
		Stream *stream = gst_libcamera_pad_get_stream(srcpad);
		GstBuffer *buffer = wrap->detachBuffer(srcpad);

		FrameBuffer *fb = gst_libcamera_buffer_get_frame_buffer(buffer);
		const StreamConfiguration &stream_cfg = stream->configuration();
		GstBufferPool *video_pool = gst_libcamera_pad_get_video_pool(srcpad);

		if (video_pool) {
			/* Only set video pool when a copy is needed. */
			GstBuffer *copy = nullptr;
			const GstVideoInfo info = gst_libcamera_pad_get_video_info(srcpad);

			ret = gst_buffer_pool_acquire_buffer(video_pool, &copy, nullptr);
			if (ret != GST_FLOW_OK) {
				gst_buffer_unref(buffer);
				GST_ELEMENT_ERROR(src_, RESOURCE, SETTINGS,
						  ("Failed to acquire buffer"),
						  ("GstLibcameraSrcState::processRequest() failed: %s", g_strerror(-ret)));
				return -EPIPE;
			}

			ret = gst_libcamera_video_frame_copy(buffer, copy, &info, stream_cfg.stride);
			gst_buffer_unref(buffer);
			if (ret != GST_FLOW_OK) {
				gst_buffer_unref(copy);
				GST_ELEMENT_ERROR(src_, RESOURCE, SETTINGS,
						  ("Failed to copy buffer"),
						  ("GstLibcameraSrcState::processRequest() failed: %s", g_strerror(-ret)));
				return -EPIPE;
			}

			buffer = copy;
		}

		if (GST_CLOCK_TIME_IS_VALID(wrap->pts_)) {
			GST_BUFFER_PTS(buffer) = wrap->pts_;
			gst_libcamera_pad_set_latency(srcpad, wrap->latency_);
		} else {
			GST_BUFFER_PTS(buffer) = 0;
		}

		/*
		 * The PTS is running time and loses the capture clock. A video
		 * stabiliser has to match the frame with gyroscope samples: end
		 * of readout in CLOCK_BOOTTIME, exposure time as the duration,
		 * and the time from the first to the last row in ns.
		 */
		if (GST_CLOCK_TIME_IS_VALID(wrap->readout_)) {
			g_autoptr(GstCaps) reference =
				gst_caps_new_empty_simple("timestamp/x-camera-readout");
			const auto rows = wrap->request_->metadata()
						  .get(controls::draft::SensorRollingShutterSkew);
			if (rows)
				gst_caps_set_simple(reference, "rows", G_TYPE_INT64,
						    gint64{ *rows }, nullptr);
			gst_buffer_add_reference_timestamp_meta(buffer, reference,
								wrap->readout_, wrap->exposure_);
		}

		if (wrap->liveTone_)
			addMetering(buffer, wrap->request_->metadata());

		GST_BUFFER_OFFSET(buffer) = fb->metadata().sequence;
		GST_BUFFER_OFFSET_END(buffer) = fb->metadata().sequence;

		ret = gst_pad_push(srcpad, buffer);
		ret = gst_flow_combiner_update_pad_flow(src_->flow_combiner,
							srcpad, ret);
	}

	switch (ret) {
	case GST_FLOW_OK:
		break;

	case GST_FLOW_NOT_NEGOTIATED: {
		bool reconfigure = false;
		for (GstPad *srcpad : srcpads_) {
			if (gst_pad_needs_reconfigure(srcpad)) {
				reconfigure = true;
				break;
			}
		}

		/* If no pads need a reconfiguration something went wrong. */
		if (!reconfigure)
			err = -EPIPE;

		break;
	}

	case GST_FLOW_EOS: {
		g_autoptr(GstEvent) eos = gst_event_new_eos();
		guint32 seqnum = gst_util_seqnum_next();
		gst_event_set_seqnum(eos, seqnum);
		for (GstPad *srcpad : srcpads_)
			gst_pad_push_event(srcpad, gst_event_ref(eos));

		err = -EPIPE;
		break;
	}

	case GST_FLOW_FLUSHING:
		err = -EPIPE;
		break;

	default:
		GST_ELEMENT_FLOW_ERROR(src_, ret);

		err = -EPIPE;
		break;
	}

	return err;
}

void GstLibcameraSrcState::clearRequests()
{
	GLibLocker locker(&lock_);
	completedRequests_ = {};
}

/* The buffers go with the allocator. */
void GstLibcameraSrcState::clearRing()
{
	GLibLocker locker(&lock_);
	ring_.clear();
	rawStream_ = nullptr;
}

/* Hand the raw frames over, see gstlibcamera-raw-ring.h. */
int GstLibcameraSrcState::takeRaw(int socket, unsigned int count)
{
	GLibLocker locker(&lock_);
	return ring_.take(socket, count);
}

ControlList GstLibcameraSrcState::initialControls()
{
	GLibLocker locker(GST_OBJECT(src_));
	return controls_.initialControls(initControls_);
}

static bool
gst_libcamera_src_open(GstLibcameraSrc *self)
{
	std::shared_ptr<CameraManager> cm;
	std::shared_ptr<Camera> cam;
	gint ret;

	GST_DEBUG_OBJECT(self, "Opening camera device ...");

	cm = gst_libcamera_get_camera_manager(ret);
	if (ret) {
		GST_ELEMENT_ERROR(self, LIBRARY, INIT,
				  ("Failed listing cameras."),
				  ("libcamera::CameraMananger::start() failed: %s", g_strerror(-ret)));
		return false;
	}

	g_autofree gchar *camera_name = nullptr;
	{
		GLibLocker lock(GST_OBJECT(self));
		if (self->camera_name)
			camera_name = g_strdup(self->camera_name);
	}

	if (camera_name) {
		cam = cm->get(camera_name);
		if (!cam) {
			GST_ELEMENT_ERROR(self, RESOURCE, NOT_FOUND,
					  ("Could not find a camera named '%s'.", camera_name),
					  ("libcamera::CameraMananger::get() returned nullptr"));
			return false;
		}
	} else {
		auto cameras = cm->cameras();
		if (cameras.empty()) {
			GST_ELEMENT_ERROR(self, RESOURCE, NOT_FOUND,
					  ("Could not find any supported camera on this system."),
					  ("libcamera::CameraMananger::cameras() is empty"));
			return false;
		}
		cam = cameras[0];
	}

	GST_INFO_OBJECT(self, "Using camera '%s'", cam->id().c_str());

	ret = cam->acquire();
	if (ret) {
		GST_ELEMENT_ERROR(self, RESOURCE, BUSY,
				  ("Camera '%s' is already in use.", cam->id().c_str()),
				  ("libcamera::Camera::acquire() failed: %s", g_strerror(ret)));
		return false;
	}

	{
		GLibLocker lock(GST_OBJECT(self));
		self->state->controls_.setCamera(cam);
	}

	cam->requestCompleted.connect(self->state, &GstLibcameraSrcState::requestCompleted);

	/* No need to lock here, we didn't start our threads yet. */
	self->state->cm_ = cm;
	self->state->cam_ = cam;

	return true;
}

/**
 * \brief Create a video pool for a pad
 * \param[in] self The libcamerasrc instance
 * \param[in] srcpad The pad
 * \param[in] caps The pad caps
 * \param[in] info The video info for the pad
 *
 * This function creates and returns a video buffer pool for the given pad if
 * needed to accommodate stride mismatch. If the peer element supports stride
 * negotiation through the meta API, no pool is needed and the function will
 * return a null pool.
 *
 * \return A tuple containing the video buffers pool pointer and an error code
 */
static std::tuple<GstBufferPool *, int>
gst_libcamera_create_video_pool(GstLibcameraSrc *self, GstPad *srcpad,
				GstCaps *caps, const GstVideoInfo *info)
{
	g_autoptr(GstQuery) query = nullptr;
	g_autoptr(GstBufferPool) pool = nullptr;
	const gboolean need_pool = true;

	/*
	 * Get the peer allocation hints to check if it supports the meta API.
	 * If so, the stride will be negotiated, and there's no need to create a
	 * video pool.
	 */
	query = gst_query_new_allocation(caps, need_pool);

	/*
	 * No answer is not a refusal: a tee gives none while a valve behind it
	 * is shut. Our buffers carry the stride in their GstVideoMeta, so only
	 * copy for an element that answers without knowing that.
	 */
	if (!gst_pad_peer_query(srcpad, query)) {
		GST_DEBUG_OBJECT(self, "Didn't get downstream ALLOCATION hints");
		return { nullptr, 0 };
	}
	if (gst_query_find_allocation_meta(query, GST_VIDEO_META_API_TYPE, nullptr))
		return { nullptr, 0 };

	GST_WARNING_OBJECT(self, "Downstream doesn't support video meta, need to copy frame.");

	/*
	 * If the allocation query has pools, use the first one. Otherwise,
	 * create a new pool.
	 */
	if (gst_query_get_n_allocation_pools(query) > 0)
		gst_query_parse_nth_allocation_pool(query, 0, &pool, nullptr,
						    nullptr, nullptr);

	if (!pool) {
		GstStructure *config;
		guint min_buffers = 3;

		pool = gst_video_buffer_pool_new();
		config = gst_buffer_pool_get_config(pool);
		gst_buffer_pool_config_set_params(config, caps, info->size, min_buffers, 0);

		GST_DEBUG_OBJECT(self, "Own pool config is %" GST_PTR_FORMAT, config);

		gst_buffer_pool_set_config(GST_BUFFER_POOL_CAST(pool), config);
	}

	if (!gst_buffer_pool_set_active(pool, true))
		return { nullptr, -EINVAL };

	return { std::exchange(pool, nullptr), 0 };
}

/* Must be called with stream_lock held. */
static bool
gst_libcamera_src_negotiate(GstLibcameraSrc *self)
{
	GstLibcameraSrcState *state = self->state;
	/* A new negotiation may omit the previous frame-duration constraint. */
	state->initControls_.clear();
	std::vector<GstVideoTransferFunction> transfer(state->srcpads_.size(),
						       GST_VIDEO_TRANSFER_UNKNOWN);

	g_autoptr(GstStructure) element_caps = gst_structure_new_empty("caps");

	for (gsize i = 0; i < state->srcpads_.size(); i++) {
		GstPad *srcpad = state->srcpads_[i];
		StreamConfiguration &stream_cfg = state->config_->at(i);

		/* Retrieve the supported caps. */
		g_autoptr(GstCaps) filter = gst_libcamera_stream_formats_to_caps(stream_cfg.formats());
		g_autoptr(GstCaps) caps = gst_pad_peer_query_caps(srcpad, filter);
		if (gst_caps_is_empty(caps))
			return false;

		/* Fixate caps and configure the stream. */
		caps = gst_caps_make_writable(caps);
		gst_libcamera_configure_stream_from_caps(stream_cfg, caps, &transfer[i]);
		/* Lines the GPU can import, if the pipeline handler has them. */
		stream_cfg.stride = GST_ROUND_UP_64(stream_cfg.size.width);
		gst_libcamera_get_framerate_from_caps(caps, element_caps);
	}

	/* Validate the configuration. */
	CameraConfiguration::Status status = state->config_->validate();
	if (status == CameraConfiguration::Invalid)
		return false;
	else if (status == CameraConfiguration::Adjusted)
		GST_ELEMENT_INFO(self, RESOURCE, SETTINGS,
				 ("Configuration was adjusted"),
				 ("CameraConfiguration::validate() returned CameraConfiguration::Adjusted"));

	int ret = state->cam_->configure(state->config_.get());
	if (ret) {
		GST_ELEMENT_ERROR(self, RESOURCE, SETTINGS,
				  ("Failed to configure camera: %s", g_strerror(-ret)),
				  ("Camera::configure() failed with error code %i", ret));
		return false;
	}

	/* Check frame duration bounds within controls::FrameDurationLimits */
	gst_libcamera_clamp_and_set_frameduration(state->initControls_,
						  state->cam_->controls(), element_caps);

	/*
	 * Regardless if it has been modified, create clean caps and push the
	 * caps event. Downstream will decide if the caps are acceptable.
	 */
	for (gsize i = 0; i < state->srcpads_.size(); i++) {
		GstPad *srcpad = state->srcpads_[i];
		const StreamConfiguration &stream_cfg = state->config_->at(i);

		g_autoptr(GstCaps) caps = gst_libcamera_stream_configuration_to_caps(stream_cfg, transfer[i]);
		gst_libcamera_framerate_to_caps(caps, element_caps);

		if (status == CameraConfiguration::Adjusted &&
		    !gst_pad_peer_query_accept_caps(srcpad, caps))
			return false;

		if (!gst_pad_push_event(srcpad, gst_event_new_caps(caps)))
			return false;
	}

	state->clearRing();
	if (self->allocator)
		g_clear_object(&self->allocator);

	self->allocator = gst_libcamera_allocator_new(state->cam_, state->config_.get());
	if (!self->allocator) {
		GST_ELEMENT_ERROR(self, RESOURCE, NO_SPACE_LEFT,
				  ("Failed to allocate memory"),
				  ("gst_libcamera_allocator_new() failed."));
		return false;
	}

	if (state->config_->size() > state->srcpads_.size()) {
		const StreamConfiguration &raw = state->config_->at(state->srcpads_.size());
		libcamera::gst::RawRingHeader format = {};
		format.width = raw.size.width;
		format.height = raw.size.height;
		format.stride = raw.stride;
		format.fourcc = raw.pixelFormat.fourcc();

		GLibLocker locker(&state->lock_);
		state->rawStream_ = raw.stream();
		state->ring_.reset(gst_libcamera_allocator_get_frame_buffers(self->allocator, raw.stream()),
				   format);
		state->initControls_.set(controls::debug::ShotExposure, true);
	}
	{
		GLibLocker locker(GST_OBJECT(self));
		if (self->live_tone)
			state->initControls_.set(controls::debug::LiveTone, true);
	}

	for (gsize i = 0; i < state->srcpads_.size(); i++) {
		GstPad *srcpad = state->srcpads_[i];
		const StreamConfiguration &stream_cfg = state->config_->at(i);
		GstBufferPool *video_pool = nullptr;
		GstVideoInfo info;

		g_autoptr(GstCaps) caps = gst_libcamera_stream_configuration_to_caps(stream_cfg, transfer[i]);

		gst_video_info_from_caps(&info, caps);
		gst_libcamera_pad_set_video_info(srcpad, &info);

		/* Stride mismatch between camera stride and that calculated by video-info. */
		if (static_cast<unsigned int>(info.stride[0]) != stream_cfg.stride &&
		    GST_VIDEO_INFO_FORMAT(&info) != GST_VIDEO_FORMAT_ENCODED) {
			gst_libcamera_extrapolate_info(&info, stream_cfg.stride);

			std::tie(video_pool, ret) =
				gst_libcamera_create_video_pool(self, srcpad,
								caps, &info);
			if (ret) {
				GST_ELEMENT_ERROR(self, RESOURCE, SETTINGS,
						  ("Failed to create video pool: %s", g_strerror(-ret)),
						  ("gst_libcamera_src_negotiate() failed."));
				return false;
			}
		}

		GstLibcameraPool *pool = gst_libcamera_pool_new(self->allocator,
								stream_cfg.stream(), &info);
		g_signal_connect_swapped(pool, "buffer-notify",
					 G_CALLBACK(gst_task_resume), self->task);

		gst_libcamera_pad_set_pool(srcpad, pool);
		gst_libcamera_pad_set_video_pool(srcpad, video_pool);

		/* Associate the configured stream with the source pad. */
		gst_libcamera_pad_set_stream(srcpad, stream_cfg.stream());

		/* Clear all reconfigure flags. */
		gst_pad_check_reconfigure(srcpad);
	}

	return true;
}

static void
gst_libcamera_src_task_run(gpointer user_data)
{
	GstLibcameraSrc *self = GST_LIBCAMERA_SRC(user_data);
	GstLibcameraSrcState *state = self->state;

	/*
	 * Start by pausing the task. The task may also get resumed by the
	 * buffer-notify signal when new buffers are queued back to the pool,
	 * or by the request completion handler when a new request has
	 * completed.  Both will resume the task after adding the buffers or
	 * request to their respective lists, which are checked below to decide
	 * if the task needs to be resumed for another iteration. This is thus
	 * guaranteed to be race-free, the lock taken by gst_task_pause() and
	 * gst_task_resume() serves as a memory barrier.
	 */
	gst_task_pause(self->task);

	bool doResume = false;

	g_autoptr(GstEvent) event = self->pending_eos.exchange(nullptr);
	if (event) {
		for (GstPad *srcpad : state->srcpads_)
			gst_pad_push_event(srcpad, gst_event_ref(event));

		return;
	}

	/* Check if a srcpad requested a renegotiation. */
	bool reconfigure = false;
	for (GstPad *srcpad : state->srcpads_) {
		if (gst_pad_check_reconfigure(srcpad)) {
			/* Check if the caps even need changing. */
			g_autoptr(GstCaps) caps = gst_pad_get_current_caps(srcpad);
			g_autoptr(GstCaps) peercaps = gst_pad_peer_query_caps(srcpad, caps);
			if (gst_caps_is_empty(peercaps)) {
				reconfigure = true;
				break;
			}
		}
	}

	if (reconfigure) {
		state->stopping_ = true;
		state->cam_->stop();
		state->clearRequests();
		state->stopping_ = false;

		if (!gst_libcamera_src_negotiate(self)) {
			GST_ELEMENT_FLOW_ERROR(self, GST_FLOW_NOT_NEGOTIATED);
			gst_task_stop(self->task);
			return;
		}

		ControlList controls = state->initialControls();
		state->cam_->start(&controls);
	}

	/*
	 * Create and queue one request. If no buffers are available the
	 * function returns -ENOBUFS, which we ignore here as that's not a
	 * fatal error.
	 */
	int ret = state->queueRequest();
	switch (ret) {
	case 0:
		/*
		 * The request was successfully queued, there may be enough
		 * buffers to create a new one. Don't pause the task to give it
		 * another try.
		 */
		doResume = true;
		break;

	case -ENOMEM:
		GST_ELEMENT_ERROR(self, RESOURCE, NO_SPACE_LEFT,
				  ("Failed to allocate request for camera '%s'.",
				   state->cam_->id().c_str()),
				  ("libcamera::Camera::createRequest() failed"));
		gst_task_stop(self->task);
		return;

	case -ENOBUFS:
	default:
		break;
	}

	/*
	 * Process one completed request, if available, and record if further
	 * requests are ready for processing.
	 */
	ret = state->processRequest();
	switch (ret) {
	case 0:
		/* Another completed request is available, resume the task. */
		doResume = true;
		break;

	case -EPIPE:
		gst_task_stop(self->task);
		return;

	case -ENOBUFS:
	default:
		break;
	}

	/* Resume the task for another iteration if needed. */
	if (doResume)
		gst_task_resume(self->task);
}

static void
gst_libcamera_src_task_enter(GstTask *task, [[maybe_unused]] GThread *thread,
			     gpointer user_data)
{
	GstLibcameraSrc *self = GST_LIBCAMERA_SRC(user_data);
	GLibRecLocker lock(&self->stream_lock);
	GstLibcameraSrcState *state = self->state;
	gint ret;

	GST_DEBUG_OBJECT(self, "Streaming thread has started");

	gint stream_id_num = 0;
	std::vector<StreamRole> roles;
	for (GstPad *srcpad : state->srcpads_) {
		/* Create stream-id and push stream-start. */
		g_autofree gchar *stream_id_intermediate = g_strdup_printf("%i%i", state->group_id_, stream_id_num++);
		g_autofree gchar *stream_id = gst_pad_create_stream_id(srcpad, GST_ELEMENT(self), stream_id_intermediate);
		GstEvent *event = gst_event_new_stream_start(stream_id);
		gst_event_set_group_id(event, state->group_id_);
		gst_pad_push_event(srcpad, event);

		/* Collect the streams roles for the next iteration. */
		roles.push_back(gst_libcamera_pad_get_role(srcpad));
	}

	/*
	 * Generate the stream configurations, there should be one per pad, and
	 * the raw one last. A camera without raw streams beside others goes
	 * without the ring.
	 */
	state->config_.reset();
	if (self->raw_ring) {
		std::vector<StreamRole> withRaw = roles;
		withRaw.push_back(StreamRole::Raw);
		state->config_ = state->cam_->generateConfiguration(withRaw);
		if (state->config_ && state->config_->size() == withRaw.size()) {
			state->config_->at(roles.size()).bufferCount = self->raw_ring;
		} else {
			state->config_.reset();
		}
		if (!state->config_)
			GST_WARNING_OBJECT(self, "No raw frames beside the viewfinder");
	}
	if (!state->config_)
		state->config_ = state->cam_->generateConfiguration(roles);
	if (state->config_ == nullptr) {
		GST_ELEMENT_ERROR(self, RESOURCE, SETTINGS,
				  ("Failed to generate camera configuration from roles"),
				  ("Camera::generateConfiguration() returned nullptr"));
		gst_task_stop(task);
		return;
	}
	g_assert(state->config_->size() >= state->srcpads_.size());

	for (gsize i = 0; i < state->srcpads_.size(); i++) {
		StreamConfiguration &cfg = state->config_->at(i);
		cfg.bufferCount = std::max(cfg.bufferCount, kPadBuffers);
	}

	/* Apply optional sensor configuration. */
	if (self->sensor_config) {
		gint w = 0, h = 0, depth = 0;
		if (!gst_structure_get_int(self->sensor_config, "width", &w) ||
		    !gst_structure_get_int(self->sensor_config, "height", &h) ||
		    !gst_structure_get_int(self->sensor_config, "depth", &depth) ||
		    w <= 0 || h <= 0 || depth <= 0) {
			GST_ELEMENT_WARNING(self, RESOURCE, SETTINGS,
					    ("sensor-config requires non-zero width, height and depth"
					     " fields, ignoring"),
					    (nullptr));
		} else {
			SensorConfiguration sensorCfg;
			sensorCfg.outputSize = Size(w, h);
			sensorCfg.bitDepth = depth;

			/* Optional binning (defaults to 1x1). */
			gint binX, binY;
			if (gst_structure_get_int(self->sensor_config, "bin-x", &binX) && binX > 0)
				sensorCfg.binning.binX = binX;
			if (gst_structure_get_int(self->sensor_config, "bin-y", &binY) && binY > 0)
				sensorCfg.binning.binY = binY;

			/* Optional skipping (defaults to 1 for all increments). */
			gint xOddInc, xEvenInc, yOddInc, yEvenInc;
			if (gst_structure_get_int(self->sensor_config, "x-odd-inc", &xOddInc) && xOddInc > 0)
				sensorCfg.skipping.xOddInc = xOddInc;
			if (gst_structure_get_int(self->sensor_config, "x-even-inc", &xEvenInc) && xEvenInc > 0)
				sensorCfg.skipping.xEvenInc = xEvenInc;
			if (gst_structure_get_int(self->sensor_config, "y-odd-inc", &yOddInc) && yOddInc > 0)
				sensorCfg.skipping.yOddInc = yOddInc;
			if (gst_structure_get_int(self->sensor_config, "y-even-inc", &yEvenInc) && yEvenInc > 0)
				sensorCfg.skipping.yEvenInc = yEvenInc;

			/* Optional analog crop (defaults to "unset"). */
			gint cropX, cropY, cropW, cropH;
			if (gst_structure_get_int(self->sensor_config, "analog-crop-x", &cropX) &&
			    gst_structure_get_int(self->sensor_config, "analog-crop-y", &cropY) &&
			    gst_structure_get_int(self->sensor_config, "analog-crop-width", &cropW) &&
			    gst_structure_get_int(self->sensor_config, "analog-crop-height", &cropH) &&
			    cropX >= 0 && cropY >= 0 && cropW > 0 && cropH > 0)
				sensorCfg.analogCrop = Rectangle(cropX, cropY,
								 static_cast<unsigned int>(cropW),
								 static_cast<unsigned int>(cropH));

			state->config_->sensorConfig = sensorCfg;
		}
	}

	if (!gst_libcamera_src_negotiate(self)) {
		state->initControls_.clear();
		GST_ELEMENT_FLOW_ERROR(self, GST_FLOW_NOT_NEGOTIATED);
		gst_task_stop(task);
		return;
	}

	self->flow_combiner = gst_flow_combiner_new();
	for (GstPad *srcpad : state->srcpads_) {
		gst_flow_combiner_add_pad(self->flow_combiner, srcpad);

		/* Send an open segment event with time format. */
		GstSegment segment;
		gst_segment_init(&segment, GST_FORMAT_TIME);
		gst_pad_push_event(srcpad, gst_event_new_segment(&segment));
	}

	ControlList controls = state->initialControls();
	ret = state->cam_->start(&controls);
	if (ret) {
		GST_ELEMENT_ERROR(self, RESOURCE, SETTINGS,
				  ("Failed to start the camera: %s", g_strerror(-ret)),
				  ("Camera.start() failed with error code %i", ret));
		gst_task_stop(task);
		return;
	}
}

static void
gst_libcamera_src_task_leave([[maybe_unused]] GstTask *task,
			     [[maybe_unused]] GThread *thread,
			     gpointer user_data)
{
	GstLibcameraSrc *self = GST_LIBCAMERA_SRC(user_data);
	GstLibcameraSrcState *state = self->state;

	GST_DEBUG_OBJECT(self, "Streaming thread is about to stop");

	state->stopping_ = true;
	state->cam_->stop();
	state->clearRequests();
	state->stopping_ = false;
	state->cancelled_ = 0;

	{
		GLibRecLocker locker(&self->stream_lock);
		for (GstPad *srcpad : state->srcpads_) {
			gst_libcamera_pad_set_latency(srcpad, GST_CLOCK_TIME_NONE);
			gst_libcamera_pad_set_pool(srcpad, nullptr);
			gst_libcamera_pad_set_stream(srcpad, nullptr);
		}
	}

	state->clearRing();
	g_clear_object(&self->allocator);
	g_clear_pointer(&self->flow_combiner,
			(GDestroyNotify)gst_flow_combiner_free);
}

static void
gst_libcamera_src_close(GstLibcameraSrc *self)
{
	GstLibcameraSrcState *state = self->state;
	gint ret;

	GST_DEBUG_OBJECT(self, "Releasing resources");

	state->config_.reset();

	/* Buffers still in use downstream keep the camera, but not this element. */
	state->cam_->requestCompleted.disconnect(state);

	ret = state->cam_->release();
	if (ret) {
		GST_ELEMENT_WARNING(self, RESOURCE, BUSY,
				    ("Camera '%s' is still in use.", state->cam_->id().c_str()),
				    ("libcamera::Camera.release() failed: %s", g_strerror(-ret)));
	}

	state->cam_.reset();
	state->cm_.reset();
}

static void
gst_libcamera_src_set_property(GObject *object, guint prop_id,
			       const GValue *value, GParamSpec *pspec)
{
	GLibLocker lock(GST_OBJECT(object));
	GstLibcameraSrc *self = GST_LIBCAMERA_SRC(object);
	GstLibcameraSrcState *state = self->state;

	switch (prop_id) {
	case PROP_CAMERA_NAME:
		g_free(self->camera_name);
		self->camera_name = g_value_dup_string(value);
		break;
	case PROP_SENSOR_CONFIG:
		g_clear_pointer(&self->sensor_config, gst_structure_free);
		self->sensor_config = (GstStructure *)g_value_dup_boxed(value);
		break;
	case PROP_RAW_RING:
		self->raw_ring = g_value_get_uint(value);
		break;
	case PROP_LIVE_TONE:
		self->live_tone = g_value_get_boolean(value);
		break;
	case PROP_TORCH:
		self->torch = g_value_get_boolean(value);
		break;
	case PROP_ZOOM_RATIO:
		self->zoom_ratio = g_value_get_float(value);
		break;
	default:
		if (!state->controls_.setProperty(prop_id - PROP_LAST, value, pspec))
			G_OBJECT_WARN_INVALID_PROPERTY_ID(object, prop_id, pspec);
		break;
	}
}

static void
gst_libcamera_src_get_property(GObject *object, guint prop_id, GValue *value,
			       GParamSpec *pspec)
{
	GLibLocker lock(GST_OBJECT(object));
	GstLibcameraSrc *self = GST_LIBCAMERA_SRC(object);
	GstLibcameraSrcState *state = self->state;

	switch (prop_id) {
	case PROP_CAMERA_NAME:
		g_value_set_string(value, self->camera_name);
		break;
	case PROP_SENSOR_CONFIG:
		g_value_set_boxed(value, self->sensor_config);
		break;
	case PROP_RAW_RING:
		g_value_set_uint(value, self->raw_ring);
		break;
	case PROP_LIVE_TONE:
		g_value_set_boolean(value, self->live_tone);
		break;
	case PROP_TORCH:
		g_value_set_boolean(value, self->torch);
		break;
	case PROP_ZOOM_RATIO:
		g_value_set_float(value, self->zoom_ratio);
		break;
	default:
		if (!state->controls_.getProperty(prop_id - PROP_LAST, value, pspec))
			G_OBJECT_WARN_INVALID_PROPERTY_ID(object, prop_id, pspec);
		break;
	}
}

static GstStateChangeReturn
gst_libcamera_src_change_state(GstElement *element, GstStateChange transition)
{
	GstLibcameraSrc *self = GST_LIBCAMERA_SRC(element);
	GstStateChangeReturn ret = GST_STATE_CHANGE_SUCCESS;
	GstElementClass *klass = GST_ELEMENT_CLASS(gst_libcamera_src_parent_class);

	ret = klass->change_state(element, transition);
	if (ret == GST_STATE_CHANGE_FAILURE)
		return ret;

	switch (transition) {
	case GST_STATE_CHANGE_NULL_TO_READY:
		if (!gst_libcamera_src_open(self))
			return GST_STATE_CHANGE_FAILURE;
		break;
	case GST_STATE_CHANGE_READY_TO_PAUSED:
		/* This needs to be called after pads activation.*/
		self->state->group_id_ = gst_util_group_id_next();
		if (!gst_task_pause(self->task))
			return GST_STATE_CHANGE_FAILURE;
		ret = GST_STATE_CHANGE_NO_PREROLL;
		break;
	case GST_STATE_CHANGE_PAUSED_TO_PLAYING:
		gst_task_start(self->task);
		break;
	case GST_STATE_CHANGE_PLAYING_TO_PAUSED:
		ret = GST_STATE_CHANGE_NO_PREROLL;
		break;
	case GST_STATE_CHANGE_PAUSED_TO_READY:
		/*
		 * \todo this might require some thread unblocking in the future
		 * if the streaming thread starts doing any kind of blocking
		 * operations. If this was the case, we would need to do so
		 * before pad deactivation, so before chaining to the parent
		 * change_state function.
		 */
		gst_task_join(self->task);
		break;
	case GST_STATE_CHANGE_READY_TO_NULL:
		gst_libcamera_src_close(self);
		break;
	default:
		break;
	}

	return ret;
}

static gboolean
gst_libcamera_src_send_event(GstElement *element, GstEvent *event)
{
	GstLibcameraSrc *self = GST_LIBCAMERA_SRC(element);
	gboolean ret = FALSE;

	switch (GST_EVENT_TYPE(event)) {
	case GST_EVENT_EOS: {
		GstEvent *oldEvent = self->pending_eos.exchange(event);
		gst_clear_event(&oldEvent);
		ret = TRUE;
		break;
	}
	default:
		gst_event_unref(event);
		break;
	}

	return ret;
}

static gint
gst_libcamera_src_take_raw(GstLibcameraSrc *self, gint socket, guint count)
{
	return self->state->takeRaw(socket, count);
}

static void
gst_libcamera_src_finalize(GObject *object)
{
	GObjectClass *klass = G_OBJECT_CLASS(gst_libcamera_src_parent_class);
	GstLibcameraSrc *self = GST_LIBCAMERA_SRC(object);

	g_rec_mutex_clear(&self->stream_lock);
	g_clear_object(&self->task);
	g_mutex_clear(&self->state->lock_);
	g_free(self->camera_name);
	g_clear_pointer(&self->sensor_config, gst_structure_free);
	delete self->state;

	return klass->finalize(object);
}

static void
gst_libcamera_src_init(GstLibcameraSrc *self)
{
	GstLibcameraSrcState *state = new GstLibcameraSrcState();
	GstPadTemplate *templ = gst_element_get_pad_template(GST_ELEMENT(self), "src");

	g_rec_mutex_init(&self->stream_lock);
	self->task = gst_task_new(gst_libcamera_src_task_run, self, nullptr);
	gst_task_set_enter_callback(self->task, gst_libcamera_src_task_enter, self, nullptr);
	gst_task_set_leave_callback(self->task, gst_libcamera_src_task_leave, self, nullptr);
	gst_task_set_lock(self->task, &self->stream_lock);

	g_mutex_init(&state->lock_);

	GstPad *pad = gst_pad_new_from_template(templ, "src");
	state->srcpads_.push_back(pad);
	gst_element_add_pad(GST_ELEMENT(self), pad);
	gst_child_proxy_child_added(GST_CHILD_PROXY(self), G_OBJECT(pad), GST_OBJECT_NAME(pad));

	GST_OBJECT_FLAG_SET(self, GST_ELEMENT_FLAG_SOURCE);

	/* C-style friend. */
	state->src_ = self;
	self->state = state;
}

static GstPad *
gst_libcamera_src_request_new_pad(GstElement *element, GstPadTemplate *templ,
				  const gchar *name, [[maybe_unused]] const GstCaps *caps)
{
	GstLibcameraSrc *self = GST_LIBCAMERA_SRC(element);
	g_autoptr(GstPad) pad = nullptr;

	GST_DEBUG_OBJECT(self, "new request pad created");

	pad = gst_pad_new_from_template(templ, name);
	g_object_ref_sink(pad);

	if (gst_element_add_pad(element, pad)) {
		GLibRecLocker lock(&self->stream_lock);
		self->state->srcpads_.push_back(reinterpret_cast<GstPad *>(g_object_ref(pad)));
	} else {
		GST_ELEMENT_ERROR(element, STREAM, FAILED,
				  ("Internal data stream error."),
				  ("Could not add pad to element"));
		return nullptr;
	}

	gst_child_proxy_child_added(GST_CHILD_PROXY(self), G_OBJECT(pad), GST_OBJECT_NAME(pad));

	return std::exchange(pad, nullptr);
}

static void
gst_libcamera_src_release_pad(GstElement *element, GstPad *pad)
{
	GstLibcameraSrc *self = GST_LIBCAMERA_SRC(element);

	gst_child_proxy_child_removed(GST_CHILD_PROXY(self), G_OBJECT(pad), GST_OBJECT_NAME(pad));

	GST_DEBUG_OBJECT(self, "Pad %" GST_PTR_FORMAT " being released", pad);

	{
		GLibRecLocker lock(&self->stream_lock);
		std::vector<GstPad *> &pads = self->state->srcpads_;
		auto begin_iterator = pads.begin();
		auto end_iterator = pads.end();
		auto pad_iterator = std::find(begin_iterator, end_iterator, pad);

		GstBufferPool *video_pool = gst_libcamera_pad_get_video_pool(pad);
		if (video_pool) {
			gst_buffer_pool_set_active(video_pool, false);
			gst_object_unref(video_pool);
		}

		if (pad_iterator != end_iterator) {
			g_object_unref(*pad_iterator);
			pads.erase(pad_iterator);
		}
	}
	gst_element_remove_pad(element, pad);
}

static void
gst_libcamera_src_class_init(GstLibcameraSrcClass *klass)
{
	GstElementClass *element_class = GST_ELEMENT_CLASS(klass);
	GObjectClass *object_class = G_OBJECT_CLASS(klass);

	object_class->set_property = gst_libcamera_src_set_property;
	object_class->get_property = gst_libcamera_src_get_property;
	object_class->finalize = gst_libcamera_src_finalize;

	element_class->request_new_pad = gst_libcamera_src_request_new_pad;
	element_class->release_pad = gst_libcamera_src_release_pad;
	element_class->change_state = gst_libcamera_src_change_state;
	element_class->send_event = gst_libcamera_src_send_event;

	gst_element_class_set_metadata(element_class,
				       "libcamera Source", "Source/Video",
				       "Linux Camera source using libcamera",
				       "Nicolas Dufresne <nicolas.dufresne@collabora.com>");
	gst_element_class_add_static_pad_template_with_gtype(element_class,
							     &src_template,
							     GST_TYPE_LIBCAMERA_PAD);
	gst_element_class_add_static_pad_template_with_gtype(element_class,
							     &request_src_template,
							     GST_TYPE_LIBCAMERA_PAD);

	GParamSpec *spec = g_param_spec_string("camera-name", "Camera Name",
					       "Select by name which camera to use.", nullptr,
					       (GParamFlags)(GST_PARAM_MUTABLE_READY
							     | G_PARAM_CONSTRUCT
							     | G_PARAM_READWRITE
							     | G_PARAM_STATIC_STRINGS));
	g_object_class_install_property(object_class, PROP_CAMERA_NAME, spec);

	spec = g_param_spec_boxed("sensor-config", "Sensor Config",
				  "Desired sensor configuration as a GstStructure with mandatory "
				  "fields width, height and depth, and optional fields bin-x, bin-y, "
				  "x-odd-inc, x-even-inc, y-odd-inc, y-even-inc, "
				  "analog-crop-x, analog-crop-y, analog-crop-width, analog-crop-height "
				  "(e.g. \"sensor/config,width=2304,height=1296,depth=10\"). "
				  "Leave unset to let the pipeline negotiate the sensor mode automatically.",
				  GST_TYPE_STRUCTURE,
				  (GParamFlags)(GST_PARAM_MUTABLE_READY
						| G_PARAM_CONSTRUCT
						| G_PARAM_READWRITE
						| G_PARAM_STATIC_STRINGS));
	g_object_class_install_property(object_class, PROP_SENSOR_CONFIG, spec);

	spec = g_param_spec_uint("raw-ring", "Raw Ring",
				 "Number of full size raw buffers beside the viewfinder, whose latest "
				 "frames take-raw hands over. 0 for none.",
				 0, 32, 0,
				 (GParamFlags)(GST_PARAM_MUTABLE_READY
					       | G_PARAM_READWRITE
					       | G_PARAM_STATIC_STRINGS));
	g_object_class_install_property(object_class, PROP_RAW_RING, spec);

	spec = g_param_spec_boolean("live-tone", "Live Tone",
				    "Expose the viewfinder as a photo is before its tone mapping, and "
				    "give every buffer a SunfishMetering meta for the element that does it.",
				    FALSE,
				    (GParamFlags)(GST_PARAM_MUTABLE_PLAYING
						  | G_PARAM_CONSTRUCT
						  | G_PARAM_READWRITE
						  | G_PARAM_STATIC_STRINGS));
	g_object_class_install_property(object_class, PROP_LIVE_TONE, spec);
	static const gchar *noTags[] = { nullptr };
	if (!gst_meta_get_info(kMeteringMeta))
		gst_meta_register_custom(kMeteringMeta, noTags, nullptr, nullptr, nullptr);

	spec = g_param_spec_boolean("torch", "Torch",
				    "The torch or the flash lights the scene. The element does not switch "
				    "it, but the camera corrects its lens shading.",
				    FALSE,
				    (GParamFlags)(GST_PARAM_MUTABLE_PLAYING
						  | G_PARAM_CONSTRUCT
						  | G_PARAM_READWRITE
						  | G_PARAM_STATIC_STRINGS));
	g_object_class_install_property(object_class, PROP_TORCH, spec);

	spec = g_param_spec_float("zoom-ratio", "Zoom ratio",
				  "How much the application enlarges the picture. The element does not "
				  "do it: the exposure meters what it shows",
				  1.0f, 100.0f, 1.0f,
				  (GParamFlags)(GST_PARAM_MUTABLE_PLAYING | G_PARAM_CONSTRUCT | G_PARAM_READWRITE |
						G_PARAM_STATIC_STRINGS));
	g_object_class_install_property(object_class, PROP_ZOOM_RATIO, spec);

	/**
	 * GstLibcameraSrc::take-raw:
	 * \@socket: a SOCK_SEQPACKET socket, which the element duplicates
	 * \@count: the most frames to send
	 *
	 * Send the latest raw frames of the ring to the other end of \@socket.
	 * They go back to the camera once that end is closed.
	 *
	 * Returns: the number of frames, or a negative error code
	 */
	gst_libcamera_src_signals[SIGNAL_TAKE_RAW] =
		g_signal_new_class_handler("take-raw", G_TYPE_FROM_CLASS(klass),
					   (GSignalFlags)(G_SIGNAL_RUN_LAST | G_SIGNAL_ACTION),
					   G_CALLBACK(gst_libcamera_src_take_raw),
					   nullptr, nullptr, nullptr, G_TYPE_INT, 2,
					   G_TYPE_INT, G_TYPE_UINT);

	GstCameraControls::installProperties(object_class, PROP_LAST);
}

/* GstChildProxy implementation */
static GObject *
gst_libcamera_src_child_proxy_get_child_by_index(GstChildProxy *child_proxy,
						 guint index)
{
	GLibLocker lock(GST_OBJECT(child_proxy));
	GObject *obj = nullptr;

	obj = reinterpret_cast<GObject *>(g_list_nth_data(GST_ELEMENT(child_proxy)->srcpads, index));
	if (obj)
		gst_object_ref(obj);

	return obj;
}

static guint
gst_libcamera_src_child_proxy_get_children_count(GstChildProxy *child_proxy)
{
	GLibLocker lock(GST_OBJECT(child_proxy));
	return GST_ELEMENT_CAST(child_proxy)->numsrcpads;
}

static void
gst_libcamera_src_child_proxy_init(gpointer g_iface, [[maybe_unused]] gpointer iface_data)
{
	GstChildProxyInterface *iface = reinterpret_cast<GstChildProxyInterface *>(g_iface);
	iface->get_child_by_index = gst_libcamera_src_child_proxy_get_child_by_index;
	iface->get_children_count = gst_libcamera_src_child_proxy_get_children_count;
}
