/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * The stock 1440x1080 preview program on the qcom-icp-ipe-video node: each
 * IFE frame (NV12 with the DS4/DS16 pyramid appended, which the driver writes
 * when the format's sizeimage has room for it) goes, with the controls
 * generated for it, into one persistent IPE session. One job is in flight, as
 * the node takes its controls at job run time.
 *
 * With the qcom-lrme node, the DS4 image of each frame is first matched against
 * that of the frame before; the vectors give the warp and the confidence of the
 * temporal filter. Without, the filter is off.
 *
 * As stock schedules them: LRME of a frame starts as soon as the frame is there
 * and LRME is free, also during the IPE job of the frame before; the IPE job
 * waits for its own vectors and for the IPE job before it.
 */
#pragma once

#include <array>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <stdint.h>
#include <string>
#include <vector>

#include <libcamera/base/span.h>
#include <libcamera/base/unique_fd.h>

#include "ipe_video.h"

namespace libcamera::camssipe {

class Preview
{
public:
	static constexpr unsigned int kWidth = 1440;
	static constexpr unsigned int kHeight = 1080;

	/* IFE buffer: NV12, then the page aligned PD10 DS4 and DS16 planes */
	static constexpr size_t kNv12Size = kWidth * kHeight * 3 / 2;
	static constexpr size_t kDs4Size = 1536 * 136;
	static constexpr size_t kDs16Size = 384 * 36;
	static constexpr size_t kDs4Offset = (kNv12Size + 4095) / 4096 * 4096;
	static constexpr size_t kDs16Offset = (kDs4Offset + kDs4Size + 4095) / 4096 * 4096;
	static constexpr size_t kIfeSize = kDs16Offset + kDs16Size;

	/* IPE output: NV12, stride 1536, chroma after 1088 lines */
	static constexpr unsigned int kOutStride = 1536;
	static constexpr size_t kOutChromaOffset = kOutStride * 1088;
	static constexpr size_t kOutSize = kOutChromaOffset * 3 / 2;

	/* LRME output of one frame pair */
	static constexpr size_t kVectorSize = Video::kVectorBytes;

	/* Output buffers the node holds, one in flight */
	static constexpr unsigned int kSlots = 16;

	using Ioctl = std::function<int(int fd, unsigned long request, void *arg)>;
	/* A DMA-BUF of \a size for the DS planes */
	using Alloc = std::function<UniqueFD(size_t size)>;
	/* In queue order, once per queued job */
	using Done = std::function<void(void *cookie, bool success)>;

	struct Job {
		void *cookie = nullptr;
		/* The IFE frame failed: only complete it, in order */
		bool failed = false;
		/* It shows another part of the scene than the frame before: zoom */
		bool cut = false;
		int ifeFd = -1;
		Span<const uint8_t> ife;	/* its CPU mapping */
		int outFd = -1;
		uint64_t timestamp = 0;		/* ns */
		/* The 3A values of this frame */
		float lux = 0;
		unsigned int cct = 0;
		std::array<Video::Exposure, 3> exposures = {};
	};

	/* Short, long and safe exposure of a decision with only the DRC ratio */
	static std::array<Video::Exposure, 3> exposures(uint64_t ns, float gain, float safeGain,
							 float drc);

	Preview(Done done, Alloc alloc, Ioctl ioctl = {});
	~Preview() { close(); }

	/*
	 * \a fd is the opened video node, taken over, \a lrme that of qcom-lrme
	 * or invalid. \a tuning is the file of cameras/a52q12/export-tree.py.
	 */
	bool open(UniqueFD fd, UniqueFD lrme, const std::vector<uint8_t> &tuning,
		  std::string *error);
	int fd() const { return fd_.get(); }
	/* -1 without motion estimation */
	int motionFd() const { return lrme_.get(); }
	bool isOpen() const { return fd_.isValid(); }

	/*
	 * A job is in the node of fd(), of motionFd(). Poll each only while it
	 * is, and call process() when one is readable.
	 */
	bool ipeBusy() const { return ipeBusy_; }
	bool motionBusy() const { return motionBusy_; }
	bool busy() const { return ipeBusy_ || motionBusy_; }

	void queue(Job job);
	void process();
	/* Stop the node and fail every job not completed */
	void close();

private:
	/* DS4 planes kept: of the IPE's job, the next one and the one after. */
	static constexpr unsigned int kRing = 3;

	struct DsPlane {
		UniqueFD ds4;
		void *ds4Map = nullptr;
	};

	struct Entry : Job {
		Entry(Job job)
			: Job(std::move(job)) {}

		/*
		 * Counts the frames placed in ds_[serial % kRing], 0 before
		 * that. LRME matches each against the one before.
		 */
		unsigned int serial = 0;
		bool inMotion = false;
		std::vector<uint8_t> vectors;	/* empty: none */
	};

	bool openMotion(std::string *error);
	void dispatch();
	bool startMotion();
	bool startIpe();
	bool place(const Job &job, size_t offset, size_t size, const UniqueFD &fd, void *map);
	bool submitMotion(unsigned int serial);
	bool submitIpe(const Entry &job);
	void processMotion();
	void processIpe();
	int sync(int fd, uint64_t flags);
	static unsigned int slot(std::map<int, unsigned int> &slots, int fd);
	void finish(bool success);

	Done done_;
	Alloc alloc_;
	Ioctl ioctl_;
	UniqueFD fd_;
	std::unique_ptr<Video> video_;
	UniqueFD lrme_;
	std::array<DsPlane, kRing> ds_;
	UniqueFD ds16_;
	void *ds16Map_ = nullptr;
	void *vectorMap_ = nullptr;
	std::deque<Entry> jobs_;
	/* Last frame placed, and the one the IPE holds as reference (0: none) */
	unsigned int serial_ = 0;
	unsigned int held_ = 0;
	bool ipeBusy_ = false;
	bool motionBusy_ = false;
	bool streaming_ = false;
	bool motionStreaming_ = false;
	unsigned int frames_ = 0;
	std::map<int, unsigned int> outSlots_, capSlots_;
};

} /* namespace libcamera::camssipe */
