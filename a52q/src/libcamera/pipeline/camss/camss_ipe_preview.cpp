/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "camss_ipe_preview.h"

#include <algorithm>
#include <errno.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>

#include <linux/dma-buf.h>
#include <linux/videodev2.h>

#include <libcamera/base/log.h>

namespace libcamera {

LOG_DEFINE_CATEGORY(CamssIpe)

namespace camssipe {

namespace {

/* linux/qcom-icp-ipe.h */
constexpr uint32_t kCid = 0x00980900 + 0x1300;
constexpr uint32_t kCidStages = kCid;
constexpr uint32_t kCidTfReset = kCid + 15;

constexpr uint32_t kOut = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
constexpr uint32_t kCap = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
constexpr std::array<size_t, 3> kInSizes{ Preview::kNv12Size, Preview::kDs4Size,
					  Preview::kDs16Size };

} /* namespace */

std::array<Video::Exposure, 3> Preview::exposures(uint64_t ns, float gain, float safeGain,
						    float drc)
{
	/*
	 * The sensor runs SHORT, LONG is DRC times it, and every noise block
	 * takes the gain of SAFE. Only ratios of the sensitivities matter.
	 */
	return { { { ns, gain, 1.0f }, { ns, gain * drc, drc },
		   { ns, safeGain, safeGain / gain } } };
}

Preview::Preview(Done done, Alloc alloc, Ioctl ioctl)
	: done_(std::move(done)), alloc_(std::move(alloc)), ioctl_(std::move(ioctl))
{
	if (!ioctl_)
		ioctl_ = [](int fd, unsigned long request, void *arg) {
			int ret;
			do
				ret = ::ioctl(fd, request, arg);
			while (ret < 0 && errno == EINTR);
			return ret;
		};
}

bool Preview::open(UniqueFD fd, UniqueFD lrme, const std::vector<uint8_t> &tuning,
		   std::string *error)
{
	auto fail = [&](const std::string &what) {
		*error = what;
		close();
		return false;
	};

	close();
	fd_ = std::move(fd);
	lrme_ = std::move(lrme);
	if (!fd_.isValid())
		return fail("no IPE video node");

	try {
		video_ = std::make_unique<Video>(tuning);
	} catch (const std::exception &e) {
		return fail(e.what());
	}

	/* The node's formats are fixed: only check them. */
	for (uint32_t type : { kOut, kCap }) {
		v4l2_format f = {};
		f.type = type;
		if (ioctl_(fd_.get(), VIDIOC_G_FMT, &f))
			return fail("G_FMT");
		const v4l2_pix_format_mplane &pix = f.fmt.pix_mp;
		bool ok = pix.width == kWidth;
		if (type == kOut) {
			ok &= pix.height == kHeight && pix.num_planes == 3 &&
			      pix.plane_fmt[0].bytesperline == kWidth;
			for (unsigned int i = 0; ok && i < 3; i++)
				ok = pix.plane_fmt[i].sizeimage == kInSizes[i];
		} else {
			ok &= pix.num_planes == 1 &&
			      pix.plane_fmt[0].bytesperline == kOutStride &&
			      pix.plane_fmt[0].sizeimage == kOutSize;
		}
		if (!ok)
			return fail("unexpected IPE video format");

		v4l2_requestbuffers req = {};
		req.count = kSlots;
		req.type = type;
		req.memory = V4L2_MEMORY_DMABUF;
		if (ioctl_(fd_.get(), VIDIOC_REQBUFS, &req) || req.count < kSlots)
			return fail("REQBUFS");
	}

	for (DsPlane &ds : ds_) {
		ds.ds4 = alloc_(kDs4Size);
		if (!ds.ds4.isValid())
			return fail("no DMA-BUF for the DS planes");
		ds.ds4Map = mmap(nullptr, kDs4Size, PROT_WRITE, MAP_SHARED, ds.ds4.get(), 0);
		if (ds.ds4Map == MAP_FAILED)
			return fail("mmap of the DS planes");
	}
	ds16_ = alloc_(kDs16Size);
	if (!ds16_.isValid())
		return fail("no DMA-BUF for the DS planes");
	ds16Map_ = mmap(nullptr, kDs16Size, PROT_WRITE, MAP_SHARED, ds16_.get(), 0);
	if (ds16Map_ == MAP_FAILED)
		return fail("mmap of the DS planes");

	std::string motionError;
	if (lrme_.isValid() && !openMotion(&motionError))
		return fail(motionError);

	for (int type : { static_cast<int>(kOut), static_cast<int>(kCap) })
		if (ioctl_(fd_.get(), VIDIOC_STREAMON, &type))
			return fail("STREAMON");
	streaming_ = true;

	return true;
}

bool Preview::openMotion(std::string *error)
{
	for (uint32_t type : { kOut, kCap }) {
		v4l2_format f = {};
		f.type = type;
		if (ioctl_(lrme_.get(), VIDIOC_G_FMT, &f)) {
			*error = "LRME G_FMT";
			return false;
		}
		const v4l2_pix_format_mplane &pix = f.fmt.pix_mp;
		const bool ok = type == kOut
				      ? pix.num_planes == 2 &&
						pix.plane_fmt[0].sizeimage == kDs4Size &&
						pix.plane_fmt[1].sizeimage == kDs4Size
				      : pix.num_planes == 1 &&
						pix.plane_fmt[0].sizeimage == kVectorSize;
		if (!ok) {
			*error = "unexpected LRME format";
			return false;
		}

		/* One TAR/REF pair per OUTPUT slot, so no buffer is remapped. */
		const unsigned int count = type == kOut ? kRing : 1;
		v4l2_requestbuffers req = {};
		req.count = count;
		req.type = type;
		req.memory = type == kOut ? V4L2_MEMORY_DMABUF : V4L2_MEMORY_MMAP;
		if (ioctl_(lrme_.get(), VIDIOC_REQBUFS, &req) || req.count < count) {
			*error = "LRME REQBUFS";
			return false;
		}
	}

	v4l2_plane plane = {};
	v4l2_buffer buffer = {};
	buffer.type = kCap;
	buffer.memory = V4L2_MEMORY_MMAP;
	buffer.length = 1;
	buffer.m.planes = &plane;
	if (ioctl_(lrme_.get(), VIDIOC_QUERYBUF, &buffer)) {
		*error = "LRME QUERYBUF";
		return false;
	}
	vectorMap_ = mmap(nullptr, kVectorSize, PROT_READ, MAP_SHARED, lrme_.get(),
			  plane.m.mem_offset);
	if (vectorMap_ == MAP_FAILED) {
		*error = "mmap of the LRME vectors";
		return false;
	}

	for (int type : { static_cast<int>(kOut), static_cast<int>(kCap) })
		if (ioctl_(lrme_.get(), VIDIOC_STREAMON, &type)) {
			*error = "LRME STREAMON";
			return false;
		}
	motionStreaming_ = true;

	return true;
}

void Preview::close()
{
	if (motionStreaming_) {
		for (int type : { static_cast<int>(kOut), static_cast<int>(kCap) })
			ioctl_(lrme_.get(), VIDIOC_STREAMOFF, &type);
		motionStreaming_ = false;
	}
	if (streaming_) {
		/* Waits for the job in flight, as above. */
		for (int type : { static_cast<int>(kOut), static_cast<int>(kCap) })
			ioctl_(fd_.get(), VIDIOC_STREAMOFF, &type);
		streaming_ = false;
	}
	ipeBusy_ = motionBusy_ = false;
	while (!jobs_.empty())
		finish(false);

	for (DsPlane &ds : ds_) {
		if (ds.ds4Map && ds.ds4Map != MAP_FAILED)
			munmap(ds.ds4Map, kDs4Size);
		ds = {};
	}
	if (ds16Map_ && ds16Map_ != MAP_FAILED)
		munmap(ds16Map_, kDs16Size);
	ds16Map_ = nullptr;
	ds16_.reset();
	if (vectorMap_ && vectorMap_ != MAP_FAILED)
		munmap(vectorMap_, kVectorSize);
	vectorMap_ = nullptr;
	lrme_.reset();
	serial_ = held_ = 0;
	/* Closing destroys the session and lets the ICP suspend. */
	fd_.reset();
	video_.reset();
	frames_ = 0;
	outSlots_.clear();
	capSlots_.clear();
}

void Preview::queue(Job job)
{
	jobs_.push_back(std::move(job));
	dispatch();
}

void Preview::finish(bool success)
{
	void *cookie = jobs_.front().cookie;
	jobs_.pop_front();
	done_(cookie, success);
}

/* Start what can run; every pass moves one job on. */
void Preview::dispatch()
{
	while (startIpe() || startMotion())
		;
}

/* Start the oldest job on the IPE, or complete it if it cannot run. */
bool Preview::startIpe()
{
	if (ipeBusy_ || jobs_.empty())
		return false;

	const Entry &job = jobs_.front();
	/* A failed IFE frame leaves the reference as it is. */
	if (job.failed) {
		finish(false);
		return true;
	}
	if (!job.serial || job.inMotion)
		return false;

	if (!submitIpe(job)) {
		held_ = 0;
		finish(false);
	}
	return true;
}

/* Place the DS4 plane of the next frame and start LRME, if it has a reference. */
bool Preview::startMotion()
{
	if (motionBusy_)
		return false;

	unsigned int placed = 0;
	Entry *next = nullptr;
	for (Entry &job : jobs_) {
		if (job.failed)
			continue;
		if (!job.serial) {
			next = &job;
			break;
		}
		placed++;
	}
	/*
	 * A frame's plane is free once its IPE job and the LRME job of the
	 * frame after it are done; the latter is, as LRME is idle.
	 */
	if (!next || placed == kRing)
		return false;

	const unsigned int serial = serial_ + 1;
	const DsPlane &ds4 = ds_[serial % kRing];
	if (!streaming_ || !place(*next, kDs4Offset, kDs4Size, ds4.ds4, ds4.ds4Map)) {
		next->failed = true;
		return true;
	}
	/*
	 * ponytail: no temporal filter in a frame whose zoom changed. Stock
	 * scales the reference; do that if the noise shows while zooming.
	 */
	const bool hasRef = !next->cut && (placed || (held_ && held_ == serial_));
	next->serial = serial_ = serial;
	next->inMotion = motionBusy_ = motionStreaming_ && hasRef && submitMotion(serial);

	return true;
}

/*
 * A DMA-BUF keeps its V4L2 slot, so that the node does not map it again for
 * every frame. One job is in flight: reusing a slot after that is safe.
 */
unsigned int Preview::slot(std::map<int, unsigned int> &slots, int fd)
{
	return slots.try_emplace(fd, slots.size() % kSlots).first->second;
}

int Preview::sync(int fd, uint64_t flags)
{
	dma_buf_sync s = { flags };
	return ioctl_(fd, DMA_BUF_IOCTL_SYNC, &s);
}

/*
 * ponytail: the nodes take each plane from the start of its buffer, so the DS
 * planes are copied (223 kB a frame). data_offset support in the kernel would
 * avoid it.
 */
bool Preview::place(const Job &job, size_t offset, size_t size, const UniqueFD &fd, void *map)
{
	if (job.ife.size() < kIfeSize ||
	    sync(job.ifeFd, DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ) ||
	    sync(fd.get(), DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE))
		return false;
	memcpy(map, job.ife.data() + offset, size);
	return !sync(fd.get(), DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE) &&
	       !sync(job.ifeFd, DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ);
}

/* TAR is the DS4 of frame \a serial, REF that of the frame before. */
bool Preview::submitMotion(unsigned int serial)
{
	v4l2_plane capPlane = {};
	v4l2_buffer cap = {};
	cap.type = kCap;
	cap.memory = V4L2_MEMORY_MMAP;
	cap.length = 1;
	cap.m.planes = &capPlane;

	std::array<v4l2_plane, 2> outPlanes = {};
	for (unsigned int i = 0; i < 2; i++) {
		outPlanes[i].m.fd = ds_[(serial - i) % kRing].ds4.get();
		outPlanes[i].bytesused = kDs4Size;
		outPlanes[i].length = kDs4Size;
	}
	v4l2_buffer out = {};
	out.index = serial % kRing;
	out.type = kOut;
	out.memory = V4L2_MEMORY_DMABUF;
	out.length = 2;
	out.m.planes = outPlanes.data();
	out.field = V4L2_FIELD_NONE;

	if (ioctl_(lrme_.get(), VIDIOC_QBUF, &cap) || ioctl_(lrme_.get(), VIDIOC_QBUF, &out)) {
		LOG(CamssIpe, Error) << "LRME QBUF: " << strerror(errno);
		for (int type : { static_cast<int>(kOut), static_cast<int>(kCap) }) {
			ioctl_(lrme_.get(), VIDIOC_STREAMOFF, &type);
			ioctl_(lrme_.get(), VIDIOC_STREAMON, &type);
		}
		return false;
	}

	return true;
}

/*
 * Without vectors against the frame the IPE holds, this is stock's no-reference
 * program (temporal filter off).
 */
bool Preview::submitIpe(const Entry &job)
{
	/* The IPE is idle: the last job's DS16 is done with. */
	if (!place(job, kDs16Offset, kDs16Size, ds16_, ds16Map_))
		return false;

	const uint8_t *vectors = nullptr;
	if (!job.vectors.empty() && held_ == job.serial - 1)
		vectors = job.vectors.data();

	Video::Frame frame;
	frame.id = frames_ + 1;
	frame.lux = job.lux;
	frame.cct = job.cct;
	frame.exposures = job.exposures;
	frame.vectors = vectors;

	Video::Controls controls;
	try {
		controls = video_->controls(frame);
	} catch (const std::exception &e) {
		LOG(CamssIpe, Error) << e.what();
		return false;
	}
	frames_++;

	std::vector<v4l2_ext_control> list;
	for (const auto &[id, data] : controls) {
		v4l2_ext_control c = {};
		c.id = id;
		if (id == kCidStages) {
			memcpy(&c.value, data.data(), sizeof(c.value));
		} else {
			c.size = data.size();
			c.ptr = const_cast<uint8_t *>(data.data());
		}
		list.push_back(c);
	}
	/* Without motion vectors the session must not use its reference. */
	if (!vectors) {
		v4l2_ext_control c = {};
		c.id = kCidTfReset;
		list.push_back(c);
	}
	v4l2_ext_controls set = {};
	set.count = list.size();
	set.controls = list.data();
	if (ioctl_(fd_.get(), VIDIOC_S_EXT_CTRLS, &set)) {
		LOG(CamssIpe, Error) << "IPE controls refused at " << set.error_idx
				     << ": " << strerror(errno);
		return false;
	}

	v4l2_plane capPlane = {};
	capPlane.m.fd = job.outFd;
	capPlane.length = kOutSize;
	v4l2_buffer cap = {};
	cap.index = slot(capSlots_, job.outFd);
	cap.type = kCap;
	cap.memory = V4L2_MEMORY_DMABUF;
	cap.length = 1;
	cap.m.planes = &capPlane;

	const std::array<int, 3> fds{ job.ifeFd, ds_[job.serial % kRing].ds4.get(), ds16_.get() };
	std::array<v4l2_plane, 3> outPlanes = {};
	for (unsigned int i = 0; i < 3; i++) {
		outPlanes[i].m.fd = fds[i];
		outPlanes[i].bytesused = kInSizes[i];
		outPlanes[i].length = i ? kInSizes[i] : job.ife.size();
	}
	v4l2_buffer out = {};
	out.index = slot(outSlots_, job.ifeFd);
	out.type = kOut;
	out.memory = V4L2_MEMORY_DMABUF;
	out.length = 3;
	out.m.planes = outPlanes.data();
	out.field = V4L2_FIELD_NONE;
	out.timestamp.tv_sec = job.timestamp / 1000000000;
	out.timestamp.tv_usec = job.timestamp / 1000 % 1000000;
	if (ioctl_(fd_.get(), VIDIOC_QBUF, &cap) || ioctl_(fd_.get(), VIDIOC_QBUF, &out)) {
		LOG(CamssIpe, Error) << "IPE QBUF: " << strerror(errno);
		/* A lone capture buffer would take the next job's output. */
		for (int type : { static_cast<int>(kOut), static_cast<int>(kCap) }) {
			ioctl_(fd_.get(), VIDIOC_STREAMOFF, &type);
			ioctl_(fd_.get(), VIDIOC_STREAMON, &type);
		}
		return false;
	}
	ipeBusy_ = true;

	return true;
}

void Preview::process()
{
	if (motionBusy_)
		processMotion();
	if (ipeBusy_)
		processIpe();
	dispatch();
}

void Preview::processMotion()
{
	v4l2_plane capPlane = {};
	v4l2_buffer cap = {};
	cap.type = kCap;
	cap.memory = V4L2_MEMORY_MMAP;
	cap.length = 1;
	cap.m.planes = &capPlane;
	std::array<v4l2_plane, 2> outPlanes = {};
	v4l2_buffer out = {};
	out.type = kOut;
	out.memory = V4L2_MEMORY_DMABUF;
	out.length = 2;
	out.m.planes = outPlanes.data();

	if (ioctl_(lrme_.get(), VIDIOC_DQBUF, &cap)) {
		if (errno == EAGAIN)
			return;
		LOG(CamssIpe, Error) << "LRME DQBUF: " << strerror(errno);
		close();
		return;
	}
	const bool ok = !ioctl_(lrme_.get(), VIDIOC_DQBUF, &out) &&
			!(cap.flags & V4L2_BUF_FLAG_ERROR);
	motionBusy_ = false;

	Entry &job = *std::find_if(jobs_.begin(), jobs_.end(),
				   [](const Entry &e) { return e.inMotion; });
	job.inMotion = false;
	const uint8_t *vectors = static_cast<const uint8_t *>(vectorMap_);
	if (ok)
		job.vectors.assign(vectors, vectors + kVectorSize);
	else
		LOG(CamssIpe, Warning) << "LRME frame failed";
}

void Preview::processIpe()
{
	v4l2_plane capPlane = {};
	v4l2_buffer cap = {};
	cap.type = kCap;
	cap.memory = V4L2_MEMORY_DMABUF;
	cap.length = 1;
	cap.m.planes = &capPlane;
	std::array<v4l2_plane, 3> outPlanes = {};
	v4l2_buffer out = {};
	out.type = kOut;
	out.memory = V4L2_MEMORY_DMABUF;
	out.length = 3;
	out.m.planes = outPlanes.data();

	if (ioctl_(fd_.get(), VIDIOC_DQBUF, &cap)) {
		if (errno == EAGAIN)
			return;
		LOG(CamssIpe, Error) << "IPE DQBUF: " << strerror(errno);
		/* vb2 queue error: the session is lost. */
		close();
		return;
	}
	const bool ok = !ioctl_(fd_.get(), VIDIOC_DQBUF, &out) &&
			!(cap.flags & V4L2_BUF_FLAG_ERROR);

	ipeBusy_ = false;
	/* The IPE keeps this frame as reference. */
	held_ = ok ? jobs_.front().serial : 0;
	finish(ok);
}

} /* namespace camssipe */

} /* namespace libcamera */
