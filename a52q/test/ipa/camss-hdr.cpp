/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * The capture sequence of an HDR photo in camss.cpp, from start() to the
 * completed request, on a kernel that only pretends: the calls to the nodes
 * end in this file. The sensor runs by the clock. What is written to it during
 * frame n is in effect from frame n + 2 on, and every raw says in its first
 * bytes which frame it is and with what exposure. The ICP nodes and the helper
 * pass that text on, so the photo tells what it was made of.
 *
 * Everything between the nodes and the request is the real code; the IPA, the
 * sensor class and the libraries in the helper are not. The tables come from
 * the stock tuning, so the test runs only with LIBCAMERA_A52Q_TUNING and
 * LIBCAMERA_A52Q_TOOLS. With CAMSS_HDR_TRACE=1 it prints every step.
 *
 * On a busy host the frames come faster than the code under test gets to run.
 * CAMSS_HDR_SLOW=N makes everything that waits N times as long: the frames,
 * the jobs, and all time-outs, those of the code under test too.
 */

/* Built with -fno-access-control. */
#include "../../src/libcamera/pipeline/camss/camss.cpp"

#include <condition_variable>
#include <dlfcn.h>
#include <filesystem>
#include <iostream>
#include <mutex>
#include <poll.h>
#include <stdarg.h>
#include <sys/eventfd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <sys/un.h>
#include <thread>

#include <linux/dma-buf.h>
#include <linux/v4l2-subdev.h>
#include <linux/version.h>
#include <linux/videodev2.h>

#include <libcamera/base/event_dispatcher.h>
#include <libcamera/base/thread.h>
#include <libcamera/logging.h>

#include "libcamera/internal/camera_manager.h"

using namespace libcamera;
using namespace std::chrono_literals;
using camssmf::PhotoRule;

namespace {

const std::string kDir = "/tmp/camss-hdr-" + std::to_string(getpid());
const int kSlow = std::max(1, atoi(getenv("CAMSS_HDR_SLOW") ?: "1"));

/* libcamera's */
std::ostringstream messages;

[[noreturn]] void bad(const std::string &what)
{
	std::cerr << messages.str() << "FAIL " << what << std::endl;
	std::filesystem::remove_all(kDir);
	_exit(1);
}

#define CHECK(cond)                                                             \
	do {                                                                    \
		if (!(cond))                                                    \
			bad(std::to_string(__LINE__) + ": " #cond);             \
	} while (0)

constexpr size_t kTag = 256;

long (*sys())(long, ...)
{
	static auto f = reinterpret_cast<long (*)(long, ...)>(dlsym(RTLD_NEXT, "syscall"));
	return f;
}

std::string readTag(int fd)
{
	char text[kTag + 1] = {};
	if (pread(fd, text, kTag, 0) != static_cast<ssize_t>(kTag))
		bad("no picture");
	return text;
}

void writeTag(int fd, const std::string &tag)
{
	char text[kTag] = {};
	if (tag.size() >= kTag)
		bad("long tag");
	memcpy(text, tag.data(), tag.size());
	if (pwrite(fd, text, kTag, 0) != static_cast<ssize_t>(kTag))
		bad("write");
}

int memory(size_t size)
{
	const int fd = memfd_create("mock", MFD_CLOEXEC);
	if (fd < 0 || ftruncate(fd, size))
		bad("memory");
	return fd;
}

/* What happened, in ms from the start of the photo */
struct Trace {
	std::mutex lock;
	uint64_t start = 0;
	std::vector<std::string> lines;

	void operator()(const std::string &line)
	{
		static const bool print = getenv("CAMSS_HDR_TRACE");
		std::lock_guard<std::mutex> guard(lock);
		std::ostringstream s;
		s << std::setw(6) << static_cast<int64_t>(monotonicNow() - start) / 1000000 << " " << line;
		lines.push_back(line);
		if (print)
			std::cout << s.str() << std::endl;
	}
	/* The lines that begin with \a what, without it */
	std::vector<std::string> of(const std::string &what)
	{
		std::lock_guard<std::mutex> guard(lock);
		std::vector<std::string> found;
		for (const std::string &l : lines)
			if (!l.compare(0, what.size(), what))
				found.push_back(l.substr(what.size()));
		return found;
	}
} trace;

/* What goes wrong in a photo; numbers of frames count from the stream's start. */
struct Faults {
	std::set<unsigned int> lost = {};	/* the hardware misses them */
	std::set<unsigned int> broken = {};	/* buffer with the error flag */
	unsigned int stall = ~0U;	/* no frame from here on */
	int refused = 0;		/* the sensor does not take this exposure */
	unsigned int jobMs = 3;
	int job = -1;			/* ICP job with the error flag, from 0 */
	enum { None, Absent, HangAlign, HangHdr, GivesUp, DiesAtHdr } helper = None;
} faults;

/* ---- the sensor and the raw node ---- */

struct SensorNode {
	std::mutex lock;
	std::map<uint32_t, int32_t> regs{
		{ V4L2_CID_EXPOSURE, 3000 }, { V4L2_CID_VBLANK, 44 }, { V4L2_CID_HBLANK, 100 },
		{ V4L2_CID_ANALOGUE_GAIN, 32 }, { V4L2_CID_DIGITAL_GAIN, 256 },
	};

	std::pair<int32_t, int32_t> range(uint32_t id)
	{
		switch (id) {
		case V4L2_CID_EXPOSURE:
			return { 4, 3468 + regs[V4L2_CID_VBLANK] - 8 };
		case V4L2_CID_VBLANK:
			return { 44, 60000 };
		case V4L2_CID_HBLANK:
			return { 100, 100 };
		case V4L2_CID_ANALOGUE_GAIN:
			return { 32, 2048 };
		default:
			return { 256, 4096 };
		}
	}

	int query(v4l2_query_ext_ctrl *q)
	{
		std::lock_guard<std::mutex> guard(lock);
		constexpr uint32_t next = V4L2_CTRL_FLAG_NEXT_CTRL | V4L2_CTRL_FLAG_NEXT_COMPOUND;
		const auto it = q->id & next ? regs.upper_bound(q->id & ~next) : regs.find(q->id);
		if (it == regs.end()) {
			errno = EINVAL;
			return -1;
		}
		*q = {};
		q->id = it->first;
		q->type = V4L2_CTRL_TYPE_INTEGER;
		snprintf(q->name, sizeof(q->name), "%x", q->id);
		std::tie(q->minimum, q->maximum) = range(q->id);
		q->default_value = q->minimum;
		q->step = q->elems = 1;
		q->elem_size = 4;
		return 0;
	}

	int access(v4l2_ext_controls *c, bool set)
	{
		std::lock_guard<std::mutex> guard(lock);
		std::string text;
		for (unsigned int i = 0; i < c->count; i++) {
			v4l2_ext_control &v = c->controls[i];
			if (set && v.id == V4L2_CID_EXPOSURE && v.value == faults.refused) {
				trace("sensor refuses " + std::to_string(v.value));
				c->error_idx = i;
				errno = EIO;
				return -1;
			}
			if (set) {
				const auto [low, high] = range(v.id);
				regs.at(v.id) = std::clamp(v.value, low, high);
				/* Its range depends on that. */
				regs[V4L2_CID_EXPOSURE] = std::min(regs[V4L2_CID_EXPOSURE],
								   range(V4L2_CID_EXPOSURE).second);
				if (v.id == V4L2_CID_EXPOSURE)
					text = std::to_string(regs[v.id]);
			}
			v.value = regs.at(v.id);
		}
		if (!text.empty())
			trace("sensor exposure " + text);
		return 0;
	}
} sensor;

constexpr unsigned int kLineNs = 10000;

class RawNode
{
public:
	int fd = -1;

	void done(unsigned int index, uint32_t sequence, uint64_t time, bool error)
	{
		done_.push_back({ index, sequence, time, error });
		eventfd_write(fd, 1);
	}

	int ioctl(unsigned long request, void *arg)
	{
		std::unique_lock<std::mutex> guard(lock_);
		switch (request) {
		case VIDIOC_QUERYCAP: {
			auto *c = static_cast<v4l2_capability *>(arg);
			c->version = KERNEL_VERSION(6, 18, 0);
			c->device_caps = V4L2_CAP_VIDEO_CAPTURE_MPLANE | V4L2_CAP_STREAMING;
			c->capabilities = c->device_caps | V4L2_CAP_DEVICE_CAPS;
			return 0;
		}
		case VIDIOC_ENUM_FMT: {
			auto *f = static_cast<v4l2_fmtdesc *>(arg);
			if (f->index)
				break;
			f->pixelformat = V4L2_PIX_FMT_SGRBG10P;
			return 0;
		}
		case VIDIOC_G_FMT:
		case VIDIOC_S_FMT: {
			v4l2_pix_format_mplane &p = static_cast<v4l2_format *>(arg)->fmt.pix_mp;
			p = {};
			p.width = camssstill::kWidth;
			p.height = camssstill::kHeight;
			p.pixelformat = V4L2_PIX_FMT_SGRBG10P;
			p.num_planes = 1;
			p.plane_fmt[0].bytesperline = camssstill::kRawStride;
			p.plane_fmt[0].sizeimage = camssstill::kRawSize;
			return 0;
		}
		case VIDIOC_REQBUFS: {
			CHECK(!on_);
			for (Memory &m : memory_)
				::close(m.fd);
			memory_.clear();
			const auto *r = static_cast<v4l2_requestbuffers *>(arg);
			for (unsigned int i = 0; r->memory == V4L2_MEMORY_MMAP && i < r->count; i++)
				memory_.push_back({ memory(camssstill::kRawSize), -1 });
			return 0;
		}
		case VIDIOC_QUERYBUF: {
			auto *b = static_cast<v4l2_buffer *>(arg);
			b->length = 1;
			b->m.planes[0].length = camssstill::kRawSize;
			return 0;
		}
		case VIDIOC_EXPBUF: {
			auto *e = static_cast<v4l2_exportbuffer *>(arg);
			e->fd = fcntl(memory_.at(e->index).fd, F_DUPFD_CLOEXEC, 0);
			return 0;
		}
		case VIDIOC_QBUF: {
			const unsigned int i = static_cast<v4l2_buffer *>(arg)->index;
			CHECK(i < memory_.size() && !owned(i));
			queued_.push_back(i);
			return 0;
		}
		case VIDIOC_DQBUF: {
			if (done_.empty()) {
				errno = EAGAIN;
				return -1;
			}
			eventfd_t v;
			eventfd_read(fd, &v);
			auto *b = static_cast<v4l2_buffer *>(arg);
			const Done d = done_.front();
			done_.pop_front();
			b->index = d.index;
			b->sequence = d.sequence;
			b->flags = d.error ? V4L2_BUF_FLAG_ERROR : 0;
			b->timestamp.tv_sec = d.time / 1000000000;
			b->timestamp.tv_usec = d.time / 1000 % 1000000;
			b->length = 1;
			b->m.planes[0].bytesused = camssstill::kRawSize;
			trace("raw buffer " + std::to_string(d.index) + " dequeued: frame " +
			      std::to_string(d.sequence));
			return 0;
		}
		case VIDIOC_STREAMON:
			on_ = true;
			trace("raw stream on");
			thread_ = std::thread([this] { run(); });
			return 0;
		case VIDIOC_STREAMOFF: {
			const bool was = std::exchange(on_, false);
			stop_.notify_all();
			guard.unlock();
			if (thread_.joinable())
				thread_.join();
			guard.lock();
			for (eventfd_t v; !done_.empty(); done_.pop_front())
				eventfd_read(fd, &v);
			queued_.clear();
			if (was)
				trace("raw stream off");
			return 0;
		}
		}
		errno = EINVAL;
		return -1;
	}

	/* The buffers the driver has, as of now */
	unsigned int held()
	{
		std::lock_guard<std::mutex> guard(lock_);
		return queued_.size() + done_.size() + (now_ ? 1 : 0) + (next_ ? 1 : 0);
	}
	size_t buffers() const { return memory_.size(); }

private:
	struct Done {
		unsigned int index;
		uint32_t sequence;
		uint64_t time;
		bool error;
	};
	struct Memory {
		int fd;
		int level;
	};

	bool owned(unsigned int i) const
	{
		return std::find(queued_.begin(), queued_.end(), i) != queued_.end() || now_ == i || next_ == i ||
		       std::any_of(done_.begin(), done_.end(), [i](const Done &d) { return d.index == i; });
	}

	void run()
	{
		std::unique_lock<std::mutex> guard(lock_);
		auto registers = [] {
			std::lock_guard<std::mutex> g(sensor.lock);
			return sensor.regs;
		};
		auto take = [this]() -> std::optional<unsigned int> {
			if (queued_.empty())
				return {};
			const unsigned int i = queued_.front();
			queued_.pop_front();
			return i;
		};
		auto latched = registers();
		auto time = std::chrono::steady_clock::now();
		next_ = take();
		for (unsigned int n = 0; on_ && n < faults.stall; n++) {
			/* Start of frame: the hardware has had the buffer since the last one. */
			const auto regs = std::exchange(latched, registers());
			now_ = std::exchange(next_, take());
			const int lines = regs.at(V4L2_CID_EXPOSURE);
			const uint64_t start = monotonicNow();
			const auto length = std::chrono::nanoseconds(kLineNs) * (3468 + regs.at(V4L2_CID_VBLANK)) * kSlow;
			const std::string tag = "s" + std::to_string(n) + ":e" + std::to_string(lines);
			trace("frame " + std::to_string(n) + " exposure " + std::to_string(lines) +
			      (now_ ? "" : ", no buffer") + (faults.lost.count(n) ? ", lost" : "") +
			      (faults.broken.count(n) ? ", broken" : ""));
			if (stop_.wait_until(guard, time + length * 9 / 10, [this] { return !on_; }))
				break;
			if (now_ && faults.lost.count(n)) {
				queued_.push_front(*now_);
				now_.reset();
			} else if (now_) {
				/* 40 above the black level for 4000 lines */
				const int level = std::min(255, 16 + lines / 100);
				Memory &m = memory_[*now_];
				if (m.level != level) {
					void *p = mmap(nullptr, camssstill::kRawSize, PROT_WRITE, MAP_SHARED, m.fd, 0);
					memset(p, level, camssstill::kRawSize);
					munmap(p, camssstill::kRawSize);
					m.level = level;
				}
				writeTag(m.fd, tag);
				done(*std::exchange(now_, std::nullopt), n, start, faults.broken.count(n));
			}
			time += length;
			if (stop_.wait_until(guard, time, [this] { return !on_; }))
				break;
		}
		now_.reset();
		next_.reset();
	}

	std::mutex lock_;
	std::condition_variable stop_;
	std::thread thread_;
	bool on_ = false;
	std::vector<Memory> memory_;
	std::deque<unsigned int> queued_;
	std::optional<unsigned int> now_, next_;
	std::deque<Done> done_;
};

/* ---- the ICP nodes ---- */

const char *const kIcpNames[] = { "qcom-icp-bps", "qcom-icp-ipe", "qcom-icp-ipe-mfnr", "qcom-icp-ipe-still" };

struct IcpNode {
	struct Queue {
		std::string format;
		std::vector<std::pair<uint32_t, uint32_t>> layout;	/* stride, size */
		uint32_t memory = 0;
		std::vector<std::vector<int>> buffers;
		std::optional<std::pair<unsigned int, std::vector<int>>> queued;
		bool on = false, done = false;
	};
	std::string name;
	std::map<uint32_t, Queue> queues;
	bool failed = false;
	static inline int jobs = 0;
	static inline bool oldKernel = false;
	static inline bool badStride = false;
	static inline bool shortPhoto = false;
	unsigned int sourceWidth = 0;

	~IcpNode()
	{
		for (auto &[type, q] : queues)
			for (std::vector<int> &planes : q.buffers)
				for (int plane : planes)
					::close(plane);
	}

	static const std::vector<std::pair<uint32_t, uint32_t>> &layout(const std::string &format)
	{
		using L = std::vector<std::pair<uint32_t, uint32_t>>;
		/* linux-a52q kernel-r7/REVIEW25.md, section 1.5, as in camss-photo.cpp */
		const std::pair<uint32_t, uint32_t> full{ 4624, 24054048 }, ds4{ 4800, 2092800 }, ds16{ 1344, 150528 },
			ds64{ 384, 10752 }, reg{ 1600, 2918400 }, average{ 6400, 33554432 };
		static const std::map<std::string, L> l{
			{ "pgAA", { { 5792, 20086656 } } }, { "QBPY", { full, ds4, ds16, ds64 } },
			{ "QBPR", { full, ds4, ds16, ds64, reg } }, { "QMAV", { average, ds4 } }, { "QMD4", { ds4 } },
			{ "QMDS", { ds16, ds64 } }, { "QMPA", { average, ds4, ds16, ds64, full, ds4, ds16, ds64 } },
			{ "QMMG", { { 18624, 32331264 } } }, { "NM12", { full } }, { "NV12", { full } },
		};
		return l.at(format);
	}

	int ioctl(int fd, unsigned long request, void *arg)
	{
		switch (request) {
		case VIDIOC_QUERY_EXT_CTRL:
			static_cast<v4l2_query_ext_ctrl *>(arg)->maximum = camssbps::kGicNoiseOff;
			return 0;
		case VIDIOC_S_EXT_CTRLS:
			return 0;
		case VIDIOC_G_FMT:
		case VIDIOC_TRY_FMT:
		case VIDIOC_S_FMT: {
			auto *f = static_cast<v4l2_format *>(arg);
			v4l2_pix_format_mplane &p = f->fmt.pix_mp;
			Queue &q = queues[f->type];
			if (request == VIDIOC_G_FMT) {
				CHECK(name == "qcom-icp-ipe-still" && q.format.empty());
				p.pixelformat = v4l2_fourcc('Q', 'B', 'P', 'Y');
				p.width = camssstill::kWidth;
				p.height = camssstill::kHeight;
			}
			q.format.assign(reinterpret_cast<char *>(&p.pixelformat), 4);
			if (p.width == 9248 && q.format == "pgAA") {
				CHECK(p.height == 6936);
				q.layout = { { 11568, 80235648 } };
			} else if (p.width == 6528 && q.format == "pRAA") {
				CHECK(p.height == 4896);
				q.layout = { { 8160, 39951360 } };
			} else if (p.width == 9248 && q.format == "QBPY") {
				q.layout = { { 9248, 96216192 }, { 9408, 8166144 },
					     { 2496, 549120 }, { 768, 43008 } };
			} else if (p.width == 6528 && q.format == "QBPY") {
				q.layout = { { 6528, 47941632 }, { 6528, 3995136 },
					     { 1728, 269568 }, { 576, 23040 } };
			} else if (q.format == "pRAA") {
				CHECK(p.width == 3264 && p.height == 2448);
				q.layout = { { 4080, 4080 * 2448 } };
			} else if (p.width == 3264 && q.format == "QBPY") {
				q.layout = { { 3264, 11985408 }, { 3264, 3264 * 308 },
					     { 960, 960 * 80 }, { 384, 384 * 20 } };
			} else {
				q.layout = layout(q.format);
			}
			if (name == "qcom-icp-ipe-still") {
				if (q.format == "QBPY") {
					sourceWidth = p.width;
				} else if (q.format == "NV12") {
					CHECK(sourceWidth == 4624 || sourceWidth == 3264 ||
					      sourceWidth == 9248 || sourceWidth == 6528);
					if (oldKernel || p.width != 2 * sourceWidth)
						p.width = sourceWidth;
					p.height = p.width * 3 / 4;
					q.layout = { { p.width + (badStride ? 32 : 0), p.width * p.height * 3 / 2 } };
				}
			}
			p.num_planes = q.layout.size();
			for (unsigned int i = 0; i < q.layout.size(); i++) {
				p.plane_fmt[i].bytesperline = q.layout[i].first;
				p.plane_fmt[i].sizeimage = q.layout[i].second;
			}
			return 0;
		}
		case VIDIOC_REQBUFS: {
			const auto *r = static_cast<v4l2_requestbuffers *>(arg);
			Queue &q = queues.at(r->type);
			CHECK(!q.memory && r->count);
			q.memory = r->memory;
			for (unsigned int i = 0; q.memory == V4L2_MEMORY_MMAP && i < r->count; i++) {
				q.buffers.emplace_back();
				for (const auto &[stride, size] : q.layout)
					q.buffers.back().push_back(memory((size + 4095) & ~4095));
			}
			return 0;
		}
		case VIDIOC_QUERYBUF: {
			auto *b = static_cast<v4l2_buffer *>(arg);
			const Queue &q = queues.at(b->type);
			for (unsigned int i = 0; i < q.layout.size(); i++) {
				b->m.planes[i].length = (q.layout[i].second + 4095) & ~4095;
				b->m.planes[i].m.mem_offset =
					(b->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) << 20 | b->index << 16 | i << 12;
			}
			return 0;
		}
		case VIDIOC_EXPBUF: {
			auto *e = static_cast<v4l2_exportbuffer *>(arg);
			e->fd = fcntl(queues.at(e->type).buffers.at(e->index).at(e->plane), F_DUPFD_CLOEXEC, 0);
			return 0;
		}
		case VIDIOC_STREAMON:
			queues.at(*static_cast<int *>(arg)).on = true;
			return 0;
		case VIDIOC_QBUF: {
			const auto *b = static_cast<v4l2_buffer *>(arg);
			Queue &q = queues.at(b->type);
			CHECK(q.on && !q.queued && b->memory == q.memory && b->length == q.layout.size());
			std::vector<int> planes;
			for (unsigned int i = 0; i < q.layout.size(); i++)
				planes.push_back(q.memory == V4L2_MEMORY_MMAP ? q.buffers.at(b->index)[i]
									       : b->m.planes[i].m.fd);
			q.queued = { b->index, planes };
			Queue &in = queues.at(V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
			Queue &out = queues.at(V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
			if (in.queued && out.queued)
				run(fd, in, out);
			return 0;
		}
		case VIDIOC_DQBUF: {
			auto *b = static_cast<v4l2_buffer *>(arg);
			Queue &q = queues.at(b->type);
			if (!q.done) {
				errno = EAGAIN;
				return -1;
			}
			q.done = false;
			b->index = q.queued->first;
			if (q.format == "NV12")
				b->m.planes[0].bytesused = q.layout[0].second - shortPhoto;
			b->flags = failed ? V4L2_BUF_FLAG_ERROR : 0;
			q.queued.reset();
			if (b->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
				eventfd_t v;
				eventfd_read(fd, &v);
			}
			return 0;
		}
		}
		errno = EINVAL;
		return -1;
	}

	void run(int fd, Queue &in, Queue &out)
	{
		const int n = jobs++;
		std::this_thread::sleep_for(std::chrono::milliseconds(faults.jobMs) * kSlow);
		failed = n == faults.job;
		const std::vector<int> &from = in.queued->second, &to = out.queued->second;
		if (in.format != "QMD4") {
			std::string tag = readTag(from[0]);
			if (in.format == "QMPA")
				tag += "+" + readTag(from[4]);
			writeTag(to[0], tag);
			if (out.format == "NV12" && out.layout[0].second == 47941632) {
				CHECK(pwrite(to[0], "uv", 2, 31961088) == 2);
				CHECK(pwrite(to[0], "end", 3, 47941632 - 3) == 3);
			}
			if (out.format == "NV12" && out.layout[0].second == 96216192) {
				CHECK(pwrite(to[0], "uv", 2, 64144128) == 2);
				CHECK(pwrite(to[0], "end", 3, 96216192 - 3) == 3);
			}
			if (out.format == "QBPR")
				writeTag(to[4], tag);
			trace("job " + std::to_string(n) + " " + in.format + " to " + out.format + ": " + tag +
			      (failed ? ", failed" : ""));
		}
		in.done = out.done = true;
		eventfd_write(fd, 1);
	}
};

/* ---- the calls ---- */

std::recursive_mutex nodesLock;
RawNode raw, pix, stats;
std::map<int, std::unique_ptr<IcpNode>> icp;
std::map<int, RawNode *> video;
std::set<int> subdevs;
int sensorFd = -1;
std::map<int, v4l2_subdev_format> formats;
bool lowMemory = false;

std::string moved(const char *path)
{
	const std::string p = path;
	if (!p.compare(0, 28, "/sys/class/video4linux/video"))
		return kDir + "/" + p.substr(28, p.find('/', 28) - 28);
	if (lowMemory && p == "/proc/meminfo")
		return kDir + "/meminfo";
	return p;
}

int openNode(const std::string &path)
{
	std::lock_guard<std::recursive_mutex> guard(nodesLock);
	const int fd = eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK | EFD_SEMAPHORE);
	const auto [name, number] = std::pair{ path.substr(0, 10), std::stoi(path.substr(path.find_last_not_of("0123456789") + 1)) };
	if (name == "/dev/v4l-s") {
		subdevs.insert(fd);
		if (!number)
			sensorFd = fd;
	} else if (number < 3) {
		RawNode *node = std::array{ &raw, &pix, &stats }[number];
		node->fd = fd;
		video[fd] = node;
	} else {
		icp[fd] = std::make_unique<IcpNode>();
		icp[fd]->name = kIcpNames[number - 20];
	}
	return fd;
}

bool isNode(const char *path)
{
	return !strncmp(path, "/dev/video", 10) || !strncmp(path, "/dev/v4l-subdev", 15);
}

int subdevIoctl(int fd, unsigned long request, void *arg)
{
	if (fd == sensorFd && request == VIDIOC_QUERY_EXT_CTRL)
		return sensor.query(static_cast<v4l2_query_ext_ctrl *>(arg));
	if (fd == sensorFd && (request == VIDIOC_S_EXT_CTRLS || request == VIDIOC_G_EXT_CTRLS))
		return sensor.access(static_cast<v4l2_ext_controls *>(arg), request == VIDIOC_S_EXT_CTRLS);
	switch (request) {
	case VIDIOC_SUBDEV_QUERYCAP:
	case VIDIOC_SUBSCRIBE_EVENT:
	case VIDIOC_UNSUBSCRIBE_EVENT:
		return 0;
	case VIDIOC_SUBDEV_S_FMT:
		formats[fd] = *static_cast<v4l2_subdev_format *>(arg);
		return 0;
	case VIDIOC_SUBDEV_G_FMT:
		static_cast<v4l2_subdev_format *>(arg)->format = formats[fd].format;
		return 0;
	}
	errno = EINVAL;
	return -1;
}

} /* namespace */

/* The code under test gives its timers a length, never a point in time. */
void libcamera::Timer::start(std::chrono::milliseconds duration)
{
	start(utils::clock::now() + duration * kSlow);
}

extern "C" {

int poll(pollfd *fds, nfds_t count, int ms)
{
	static auto real = reinterpret_cast<int (*)(pollfd *, nfds_t, int)>(dlsym(RTLD_NEXT, "poll"));

	return real(fds, count, ms > 0 ? ms * kSlow : ms);
}

int setsockopt(int fd, int level, int name, const void *value, socklen_t size) noexcept
{
	static auto real = reinterpret_cast<int (*)(int, int, int, const void *, socklen_t)>(dlsym(RTLD_NEXT, "setsockopt"));
	timeval time;

	if (level == SOL_SOCKET && (name == SO_RCVTIMEO || name == SO_SNDTIMEO)) {
		memcpy(&time, value, sizeof(time));
		const int64_t us = (time.tv_sec * 1000000LL + time.tv_usec) * kSlow;
		time = { us / 1000000, us % 1000000 };
		value = &time;
	}
	return real(fd, level, name, value, size);
}

/* With _FILE_OFFSET_BITS=64 these are open64(), fopen64() and mmap64(), as in the library. */
int open(const char *path, int flags, ...)
{
	va_list list;
	va_start(list, flags);
	const int mode = va_arg(list, int);
	va_end(list);
	return isNode(path) ? openNode(path) : sys()(SYS_openat, AT_FDCWD, moved(path).c_str(), flags, mode);
}

long syscall(long number, ...)
{
	long a[6];
	va_list list;
	va_start(list, number);
	for (long &v : a)
		v = va_arg(list, long);
	va_end(list);
	if (number == SYS_openat && isNode(reinterpret_cast<const char *>(a[1])))
		return openNode(reinterpret_cast<const char *>(a[1]));
	return sys()(number, a[0], a[1], a[2], a[3], a[4], a[5]);
}

FILE *fopen(const char *path, const char *mode)
{
	static auto real = reinterpret_cast<FILE *(*)(const char *, const char *)>(dlsym(RTLD_NEXT, "fopen64"));
	return real(moved(path).c_str(), mode);
}

/* The one libstdc++ uses for its streams */
FILE *plainFopen(const char *path, const char *mode) __asm__("fopen");
FILE *plainFopen(const char *path, const char *mode)
{
	return fopen(path, mode);
}

int access(const char *path, int mode) noexcept
{
	if (!strcmp(path, "/lib/firmware/qcom/sm7125/a52q-ipe-still.bin"))
		return 0;
	return sys()(SYS_faccessat, AT_FDCWD, path, mode);
}

int close(int fd)
{
	std::unique_ptr<IcpNode> node;
	{
		std::lock_guard<std::recursive_mutex> guard(nodesLock);
		if (const auto it = icp.find(fd); it != icp.end()) {
			node = std::move(it->second);
			icp.erase(it);
		}
		video.erase(fd);
		subdevs.erase(fd);
	}
	return sys()(SYS_close, fd);
}

int ioctl(int fd, unsigned long request, ...) noexcept
{
	va_list list;
	va_start(list, request);
	void *arg = va_arg(list, void *);
	va_end(list);
	if (request == DMA_BUF_IOCTL_SYNC)
		return 0;
	IcpNode *node = nullptr;
	RawNode *capture = nullptr;
	{
		std::lock_guard<std::recursive_mutex> guard(nodesLock);
		if (const auto it = icp.find(fd); it != icp.end())
			node = it->second.get();
		if (const auto it = video.find(fd); it != video.end())
			capture = it->second;
	}
	if (node)
		return node->ioctl(fd, request, arg);
	if (capture)
		return capture->ioctl(request, arg);
	if (subdevs.count(fd))
		return subdevIoctl(fd, request, arg);
	return sys()(SYS_ioctl, fd, request, arg);
}

void *mmap(void *at, size_t length, int prot, int flags, int fd, off_t offset) noexcept
{
	{
		std::lock_guard<std::recursive_mutex> guard(nodesLock);
		if (const auto it = icp.find(fd); it != icp.end()) {
			const auto &q = it->second->queues.at(offset >> 20 ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
									     : V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
			fd = q.buffers.at(offset >> 16 & 15).at(offset >> 12 & 15);
			offset = 0;
		}
	}
	return reinterpret_cast<void *>(sys()(SYS_mmap, at, length, prot, flags, fd, offset));
}

int connect(int fd, const sockaddr *to, socklen_t size)
{
	sockaddr_un addr = {};
	memcpy(&addr, to, std::min<size_t>(size, sizeof(addr)));
	if (addr.sun_family == AF_UNIX && !strcmp(addr.sun_path, "/run/a52q-3a/mf.sock"))
		strcpy(addr.sun_path, (kDir + "/mf.sock").c_str());
	return sys()(SYS_connect, fd, &addr, sizeof(addr));
}

} /* extern "C" */

namespace {

/* The helper: a process of its own per photo, here a thread */
class Helper
{
public:
	Helper()
	{
		sockaddr_un addr = {};
		addr.sun_family = AF_UNIX;
		strcpy(addr.sun_path, (kDir + "/mf.sock").c_str());
		fd_ = socket(AF_UNIX, SOCK_STREAM, 0);
		if (bind(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) || listen(fd_, 4))
			bad("helper socket");
		thread_ = std::thread([this] {
			for (int s; (s = accept(fd_, nullptr, nullptr)) >= 0;) {
				serving++;
				if (faults.helper != Faults::Absent)
					serve(s);
				::close(s);
				serving--;
			}
		});
	}

	~Helper()
	{
		shutdown(fd_, SHUT_RDWR);
		thread_.join();
		::close(fd_);
	}

	static inline std::atomic<int> serving = 0;

private:
	static void serve(int s)
	{
		uint32_t request[16];
		while (true) {
			iovec iov = { request, sizeof(request) };
			alignas(cmsghdr) char control[CMSG_SPACE(5 * sizeof(int))];
			msghdr m = {};
			m.msg_iov = &iov;
			m.msg_iovlen = 1;
			m.msg_control = control;
			m.msg_controllen = sizeof(control);
			if (recvmsg(s, &m, 0) != sizeof(request))
				return;
			cmsghdr *c = CMSG_FIRSTHDR(&m);
			CHECK(c);
			std::vector<int> fds((c->cmsg_len - CMSG_LEN(0)) / sizeof(int));
			memcpy(fds.data(), CMSG_DATA(c), fds.size() * sizeof(int));

			int32_t reply[16] = {};
			bool hang = false, die = false;
			if (request[0] == 'R') {
				CHECK(fds.size() == 2);
				trace("helper align " + readTag(fds[0]) + " with " + readTag(fds[1]));
				hang = faults.helper == Faults::HangAlign;
				const float one = 1;
				for (unsigned int i : { 7, 11, 15 })
					memcpy(&reply[i], &one, sizeof(one));
			} else {
				CHECK(request[0] == 'H' && fds.size() == request[1] + 1);
				std::string text = "HDR" + std::to_string(request[10]) + "(";
				for (unsigned int i = 0; i < request[1]; i++)
					text += (i ? "|" : "") + readTag(fds[i]);
				trace("helper merge " + text + ")");
				hang = faults.helper == Faults::HangHdr;
				die = faults.helper == Faults::DiesAtHdr;
				/* What the low-light library returns after its 2 s */
				if (faults.helper == Faults::GivesUp) {
					std::this_thread::sleep_for(2s * kSlow);
					reply[0] = 24;
				}
				writeTag(fds.back(), text + ")");
			}
			for (int f : fds)
				::close(f);
			if (die)
				return;
			if (hang) {
				/* Until the other side has had enough */
				pollfd p = { s, POLLRDHUP, 0 };
				poll(&p, 1, 20000);
				trace("helper let go");
				return;
			}
			if (send(s, reply, sizeof(reply), MSG_NOSIGNAL) != sizeof(reply))
				return;
			trace("helper answered " + std::to_string(reply[0]));
		}
	}

	int fd_;
	std::thread thread_;
};

/* ---- what the pipeline handler finds ---- */

struct FakeSensor : CameraSensor {
	explicit FakeSensor(MediaEntity *e) : entity_(e), device_(e)
	{
		CHECK(!device_.open());
	}
	const std::string &model() const override { return model_; }
	const std::string &id() const override { return model_; }
	const MediaEntity *entity() const override { return entity_; }
	V4L2Subdevice *device() override { return &device_; }
	CameraLens *focusLens() override { return nullptr; }
	const std::vector<unsigned int> &mbusCodes() const override { return codes_; }
	std::vector<Size> sizes(unsigned int) const override { return {}; }
	Size resolution() const override { return {}; }
	V4L2SubdeviceFormat getFormat(Span<const unsigned int>, const Size &, const Size) const override { return {}; }
	int setFormat(V4L2SubdeviceFormat *, Transform) override { return 0; }
	int tryFormat(V4L2SubdeviceFormat *) const override { return 0; }
	int applyConfiguration(const SensorConfiguration &, Transform, V4L2SubdeviceFormat *) override { return 0; }
	const ControlList &properties() const override { return properties_; }
	int sensorInfo(IPACameraSensorInfo *) const override { return -1; }
	Transform computeTransform(Orientation *) const override { return Transform::Identity; }
	BayerFormat::Order bayerOrder(Transform) const override { return BayerFormat::GRBG; }
	Orientation mountingOrientation() const override { return Orientation::Rotate0; }
	const ControlInfoMap &controls() const override { return device_.controls(); }
	ControlList getControls(Span<const uint32_t> ids) override { return device_.getControls(ids); }
	int setControls(ControlList *c) override { return device_.setControls(c); }
	const std::vector<controls::draft::TestPatternModeEnum> &testPatternModes() const override { return patterns_; }
	int setTestPatternMode(controls::draft::TestPatternModeEnum) override { return 0; }
	const CameraSensorProperties::SensorDelays &sensorDelays() override { return delays_; }

	MediaEntity *entity_;
	V4L2Subdevice device_;
	std::string model_ = "s5kgw1p";
	std::vector<unsigned int> codes_;
	ControlList properties_;
	std::vector<controls::draft::TestPatternModeEnum> patterns_;
	CameraSensorProperties::SensorDelays delays_ = {};
};

/* Lines of a photo of EV 0 and of one without an EV */
constexpr unsigned int kLines = 4000, kPlainLines = 5000;

struct FakeIpa : ipa::camss::IPAProxyCamss {
	explicit FakeIpa(const CameraManager &cm) : IPAProxyCamss(nullptr, cm) {}
	int32_t init(const IPASettings &, const ipa::camss::IPAConfigInfo &, ControlInfoMap *) override { return 0; }
	int32_t configure(const ipa::camss::IPAConfigInfo &, ControlInfoMap *) override { return 0; }
	void start(const ControlList &, const uint32_t, const Rectangle &, ControlList *, uint32_t *, ControlList *metadata) override
	{
		metadata->set(controls::ColourGains, Span<const float, 2>({ 2.0f, 1.5f }));
		metadata->set(controls::ColourTemperature, 4000);
	}
	void stop() override {}
	void mapBuffers(const std::vector<IPABuffer> &, const bool) override {}
	void unmapBuffers(const std::vector<uint32_t> &) override {}
	void queueRequest(const ControlList &) override {}
	void queueWhiteBalance(const ControlList &) override {}
	void fillParams(const uint32_t, const uint32_t, const Rectangle &) override {}
	void processStats(const uint32_t, const uint32_t, const uint32_t, const ControlList &, const uint32_t) override {}
	void processFocus(const uint32_t, const double, const int32_t, const uint32_t) override {}
	void setFaces(const std::vector<uint8_t> &) override {}
	void stillShading(const double, std::vector<uint16_t> *gains) override { gains->assign(884, 1024); }
	void stillExposures(const std::vector<int32_t> &evs, std::vector<uint8_t> *photos) override
	{
		std::vector<ipa::camss::StockPhoto> found;
		for (int32_t ev : evs) {
			ipa::camss::StockPhoto p = {};
			p.exposureLines = ev == ipa::camss::Stock3aClient::kNoEv ? kPlainLines
										 : std::lround(kLines * pow(2, ev / 10.0));
			p.frameLines = std::max(3512U, p.exposureLines + 20);
			p.analogueGainCode = 320;
			p.digitalGainCode = 256;
			p.totalGain = p.safeGain = 10;
			p.ispGain = p.drc = 1;
			found.push_back(p);
		}
		trace("asked for " + std::to_string(evs.size()) + " exposures");
		const uint8_t *data = reinterpret_cast<const uint8_t *>(found.data());
		photos->assign(data, data + found.size() * sizeof(found[0]));
	}
};

MediaEntity *entity(unsigned int number, const char *node)
{
	media_v2_entity e = {};
	e.id = number;
	strcpy(e.name, node);
	MediaEntity *made = new MediaEntity(nullptr, &e, nullptr);
	made->deviceNode_ = node;
	return made;
}

/* ---- the photos ---- */

struct Photo {
	Request::Status status = Request::RequestPending;
	bool ok = false;		/* there is a picture */
	std::string tag;		/* what it was made of */
	int32_t exposure = 0;		/* us, from the metadata */
	uint32_t sequence = 0;
	double ms = 0;
};

struct Rig {
	CameraManager manager;
	std::shared_ptr<PipelineHandlerCamss> pipe = std::make_shared<PipelineHandlerCamss>(&manager);
	CamssCameraData *data;
	std::shared_ptr<Camera> camera;
	std::map<const Request *, Photo> photos;
	std::vector<std::unique_ptr<Request>> requests;
	std::vector<std::unique_ptr<FrameBuffer>> outputs;
	Helper helper;
	unsigned int files = 0;

	Rig()
	{
		pipe->name_ = "camss";
		auto made = std::make_unique<CamssCameraData>(pipe.get());
		data = made.get();
		camera = Camera::create(std::move(made), "mock", { &data->stream_ });
		camera->requestCompleted.connect(this, &Rig::completed);
		logSetStream(&messages);

		CamssCameraData &d = *data;
		d.sensor_ = std::make_unique<FakeSensor>(entity(1, "/dev/v4l-subdev0"));
		MediaEntity *csid = entity(3, "/dev/v4l-subdev2"), *rdi = entity(5, "/dev/v4l-subdev4");
		d.csiphy_ = std::make_unique<V4L2Subdevice>(entity(2, "/dev/v4l-subdev1"));
		d.csid_ = std::make_unique<V4L2Subdevice>(csid);
		d.vfe_ = std::make_unique<V4L2Subdevice>(entity(4, "/dev/v4l-subdev3"));
		d.rdi_ = std::make_unique<V4L2Subdevice>(rdi);
		for (V4L2Subdevice *s : { d.csiphy_.get(), d.csid_.get(), d.vfe_.get(), d.rdi_.get() })
			CHECK(!s->open());
		const media_v2_pad out = { 10, 3, MEDIA_PAD_FL_SOURCE, 1, {} }, in = { 11, 5, MEDIA_PAD_FL_SINK, 0, {} };
		const media_v2_link link = { 12, 10, 11, MEDIA_LNK_FL_ENABLED | MEDIA_LNK_FL_IMMUTABLE, {} };
		d.rawLinks_ = { new MediaLink(&link, new MediaPad(&out, csid), new MediaPad(&in, rdi)) };
		d.rawVideo_ = std::make_unique<V4L2VideoDevice>("/dev/video0");
		d.video_ = std::make_unique<V4L2VideoDevice>("/dev/video1");
		d.stats_ = std::make_unique<V4L2VideoDevice>("/dev/video2");
		for (V4L2VideoDevice *v : { d.rawVideo_.get(), d.video_.get(), d.stats_.get() })
			CHECK(!v->open());
		d.rawVideo_->bufferReady.connect(data, &CamssCameraData::imageBufferReady);
		d.ipa_ = std::make_unique<FakeIpa>(manager);
		/* as initIpa() */
		d.delayedCtrls_ = std::make_unique<DelayedControls>(
			d.sensor_->device(), std::unordered_map<uint32_t, DelayedControls::ControlParams>{
						     { V4L2_CID_EXPOSURE, { kExposureDelay, false } },
						     { V4L2_CID_ANALOGUE_GAIN, { kGainDelay, false } },
						     { V4L2_CID_DIGITAL_GAIN, { kGainDelay, false } },
						     { V4L2_CID_VBLANK, { kExposureDelay, true } } });
		setenv("LIBCAMERA_CAMSS_PHOTO", "auto", 1);
		d.updateControlInfo();
		d.lineDuration_ = std::chrono::nanoseconds(kLineNs);
		d.stock3a_ = d.stillMode_ = true;
		d.rawSize_ = { camssstill::kWidth, camssstill::kHeight };
		/* as configure(): the zoom window has the shape of the stream */
		d.stream_.configuration_.size = d.rawSize_;
		d.rawFormat_ = formats::SGRBG10_CSI2P;
		d.stride_ = camssstill::kRawStride;
		d.stillSensor_ = &camssstill::kMainSensor;
		d.sensorCode_ = MEDIA_BUS_FMT_SGRBG10_1X10;

		std::string error;
		CHECK(d.still_.load(&error));
		d.loadMfnr();
		if (!d.mfnr_.loaded())
			bad("tables");
	}

	static unsigned int openFiles()
	{
		unsigned int n = 0;
		for (int fd = 0; fd < 1024; fd++)
			n += fcntl(fd, F_GETFD) >= 0;
		return n;
	}

	void completed(Request *request)
	{
		Photo &p = photos[request];
		p.status = request->status();
		p.ms = (monotonicNow() - trace.start) / 1e6;
		const FrameBuffer *buffer = request->findBuffer(&data->stream_);
		p.ok = p.status == Request::RequestComplete &&
		       buffer->metadata().status == FrameMetadata::FrameSuccess;
		if (p.ok) {
			p.tag = readTag(buffer->planes()[0].fd.get());
			if (data->enlargeStill_) {
				char check[3];
				int fd = buffer->planes()[0].fd.get();
				CHECK(buffer->metadata().planes()[0].bytesused == 64144128);
				CHECK(buffer->metadata().planes()[1].bytesused == 32072064);
				CHECK(pread(fd, check, 2, 64144128) == 2 && !memcmp(check, "uv", 2));
				CHECK(pread(fd, check, 3, 96216192 - 3) == 3 && !memcmp(check, "end", 3));
			}
			p.exposure = request->metadata().get(controls::ExposureTime).value_or(0);
			p.sequence = buffer->metadata().sequence;
		}
		trace("request " + std::string(p.ok ? "completed: " : p.status == Request::RequestComplete ? "without a picture" : "cancelled") + p.tag);
	}

	/* The end of the viewfinder and the start of a photo right after it */
	void start(const char *type, float lux, unsigned int count = 1, const ControlList &controls = {},
		   const ControlList &first = {})
	{
		setenv("LIBCAMERA_CAMSS_PHOTO", type, 1);
		messages.str("");
		trace.lines.clear();
		trace.start = monotonicNow();
		IcpNode::jobs = 0;
		photos.clear();
		requests.clear();
		outputs.clear();
		files = openFiles();

		data->mfnrBroken_ = data->still_.broken_ = false;
		data->hdrMode_.reset();
		data->raw_ = false;
		data->running_ = true;
		data->photoRule_ = {};
		data->photoRule_.frame(lux, 1.0, 0, 0, true);
		auto &decision = data->decision_.emplace();
		decision = {};
		decision.lux = lux;
		decision.drc = decision.predictiveGain = decision.ispGain = 1;
		decision.safeGain = decision.totalGain = 10;
		decision.measured = 1;
		data->releaseStream();

		data->raw_ = true;
		data->mode_ = { data->rawSize_, data->rawSize_ };
		data->appliedParams_.clear();
		data->convergedAt_ = std::chrono::steady_clock::now();
		camera->_d()->setState(Camera::Private::CameraRunning);
		CHECK(!pipe->start(camera.get(), &first));
		for (unsigned int i = 0; i < count; i++) {
			const size_t luma = camssstill::kYSize * (data->enlargeStill_ ? 4 : 1);
			const SharedFD fd(memory(luma * 3 / 2));
			std::vector<FrameBuffer::Plane> planes(2);
			planes[0].fd = planes[1].fd = fd;
			planes[0].offset = 0;
			planes[0].length = planes[1].offset = luma;
			planes[1].length = luma / 2;
			outputs.push_back(std::make_unique<FrameBuffer>(planes));
			requests.push_back(std::make_unique<Request>(camera.get(), i));
			Request *r = requests.back().get();
			r->controls().merge(controls);
			CHECK(!r->addBuffer(&data->stream_, outputs.back().get()));
			data->queuedRequests_.push_back(r);
			CHECK(!pipe->queueRequestDevice(camera.get(), r));
		}
	}

	bool wait(const std::function<bool()> &until, std::chrono::seconds limit = 40s)
	{
		const auto end = std::chrono::steady_clock::now() + limit * kSlow;
		while (!until() && std::chrono::steady_clock::now() < end) {
			Timer timer;
			timer.start(5ms);
			Thread::current()->eventDispatcher()->processEvents();
		}
		return until();
	}

	bool finished() const { return photos.size() == requests.size(); }

	/* stop(), and nothing may be left of the photo. */
	void stop()
	{
		pipe->stopDevice(camera.get());
		CHECK(finished() && !data->hdr_ && !data->burstFirst_ && !data->mfnr_.merged());
		camera->_d()->setState(Camera::Private::CameraConfigured);
		CHECK(icp.empty() && !raw.buffers() && data->imageBuffers_.empty());
		CHECK(wait([] { return !Helper::serving; }, 1s));
		CHECK(openFiles() == files + outputs.size());
	}

	/* Photos from start to stop, all of their raw buffers back at the node */
	Photo take(const char *type, float lux, const Faults &f = {}, unsigned int count = 1,
		   const ControlList &controls = {}, const ControlList &first = {})
	{
		faults = f;
		start(type, lux, count, controls, first);
		if (!wait([this] { return finished(); }))
			bad("no photo");
		CHECK(wait([] { return raw.held() == raw.buffers(); }, 1s) || f.stall != ~0U);
		stop();
		const Photo p = photos.at(requests.back().get());
		CHECK(p.status == Request::RequestComplete);
		if (getenv("CAMSS_HDR_TRACE"))
			std::cout << messages.str();
		return p;
	}

	bool said(const std::string &text) const { return messages.str().find(text) != std::string::npos; }
};

struct Part {
	unsigned int frame, lines;
	bool operator==(const Part &o) const { return frame == o.frame && lines == o.lines; }
};

/* "HDR6(s0:e4000|s6:e1000|...|s2:e4000+s3:e4000)" -> the raws of each picture */
std::vector<std::vector<Part>> parts(std::string tag)
{
	std::vector<std::vector<Part>> pictures;
	if (const size_t at = tag.find('('); at != std::string::npos)
		tag = tag.substr(at + 1, tag.size() - at - 2);
	std::istringstream s(tag);
	for (std::string picture; std::getline(s, picture, '|');) {
		std::istringstream p(picture);
		pictures.emplace_back();
		for (std::string one; std::getline(p, one, '+');) {
			Part part;
			if (sscanf(one.c_str(), "s%u:e%u", &part.frame, &part.lines) != 2)
				bad("tag " + tag);
			pictures.back().push_back(part);
		}
	}
	return pictures;
}

/* A whole HDR photo: which exposure each picture has, and that no raw is in two */
void checkHdr(const Rig &rig, const Photo &p, unsigned int type)
{
	CHECK(p.ok);
	const std::vector<int32_t> evs = PhotoRule::evs(type);
	if (p.tag.compare(0, 3, "HDR"))
		bad("not an HDR photo: " + p.tag);
	const auto pictures = parts(p.tag);
	CHECK(pictures.size() == evs.size());
	std::set<unsigned int> frames;
	size_t raws = 0;
	for (unsigned int i = 0; i < evs.size(); i++) {
		CHECK(pictures[i].size() == (i + 1 == evs.size() ? PhotoRule::frames(type) : 1));
		for (const Part &part : pictures[i]) {
			if (part.lines != static_cast<unsigned int>(std::lround(kLines * pow(2, evs[i] / 10.0))))
				bad("picture " + std::to_string(i) + ": " + p.tag);
			CHECK(!faults.broken.count(part.frame));
			frames.insert(part.frame);
			raws++;
		}
	}
	CHECK(frames.size() == raws);
	/* The photo is reported as its first raw. */
	CHECK(p.exposure == static_cast<int32_t>(kLines * kLineNs / 1000));
	CHECK(rig.said("HDR photo: merged in") && !rig.said("ERROR"));
}

std::string exposuresWritten()
{
	std::string all, last;
	for (const std::string &e : trace.of("sensor exposure "))
		if (e != last)
			all += (all.empty() ? "" : " ") + (last = e);
	return all;
}

} /* namespace */

int main()
{
	if (!getenv("LIBCAMERA_A52Q_TUNING") || !getenv("LIBCAMERA_A52Q_TOOLS"))
		return 77;
	setenv("A52Q_TUNING_VARIANT", "samsung", 1);
	setenv("LIBCAMERA_A52Q_IPE", "multi", 1);
	mkdir(kDir.c_str(), 0700);
	setenv("LIBCAMERA_A52Q_CACHE", kDir.c_str(), 1);
	for (unsigned int i = 0; i < std::size(kIcpNames); i++)
		std::ofstream(kDir + "/" + std::to_string(20 + i)) << kIcpNames[i] << "\n";
	std::ofstream(kDir + "/meminfo") << "MemAvailable: 500000 kB\n";

	Rig rig;
	unsigned int photos = 0;
	auto step = [](const std::string &text) { std::cout << "== " << text << std::endl; };

	if (getenv("CAMSS_TEST_FULL_ICP")) {
		if (!getenv("LIBCAMERA_A52Q_TUNING_FRONT"))
			return 77;
		for (auto *sensor : { &camssstill::kMainSensor, &camssstill::kFrontSensor }) {
			const bool main = sensor == &camssstill::kMainSensor;
			camssbps::BpsParams params;
			camssbps::Shot shot{};
			shot.gain = 1.5;
			shot.lux = 310;
			shot.cct = 4300;
			shot.wb[0] = 2;
			shot.wb[1] = 1;
			shot.wb[2] = 1.5;
			std::string error;
			CHECK(camssstill::enlargementAvailable(*sensor, true));
			IcpNode::badStride = true;
			CHECK(!camssstill::enlargementAvailable(*sensor, true));
			IcpNode::badStride = false;
			std::vector<uint8_t> raw(main ? 80235648 : 39951360);
			memcpy(raw.data(), "mode0", 5);
			std::vector<uint8_t> y(sensor->ySize() * 4), uv(y.size() / 2);
			auto run = [&](size_t bytes, size_t chroma) {
				return camssstill::processFullSize(*sensor, params, shot, raw.data(), bytes,
								  y.data(), y.size(), uv.data(), chroma, &error);
			};
			CHECK(!run(raw.size(), uv.size()));
			if (!camssstill::loadFullSizeBps(*sensor, &params, &error))
				bad(error);
			CHECK(!run(raw.size() - 1, uv.size()));
			CHECK(!run(raw.size(), uv.size() - 1));
			shot.lsc.resize(884);
			CHECK(!run(raw.size(), uv.size()));
			shot.lsc.clear();
			IcpNode::shortPhoto = true;
			CHECK(!run(raw.size(), uv.size()) && error.find("short full-size") != std::string::npos);
			IcpNode::shortPhoto = false;
			CHECK(!y.front() && !uv.back());
			if (!run(raw.size(), uv.size()))
				bad(error);
			CHECK(!memcmp(y.data(), "mode0", 5) && !memcmp(uv.data(), "uv", 2) &&
			      !memcmp(&uv[uv.size() - 3], "end", 3));
			CHECK(icp.empty());
			std::cout << sensor->model << " native BPS + IPE passed" << std::endl;
		}
		std::filesystem::remove_all(kDir);
		return 0;
	}

	if (getenv("CAMSS_TEST_FRONT_ENLARGE")) {
		if (!getenv("LIBCAMERA_A52Q_TUNING_FRONT"))
			return 77;
		const auto &sensor = camssstill::kFrontSensor;
		camssstill::Still still;
		std::string error;
		if (!still.load(&error, sensor, true))
			bad(error);
		CHECK(still.native());
		camssbps::Shot shot{};
		shot.gain = 4;
		shot.lux = 410;
		shot.cct = 4000;
		shot.wb[0] = 2;
		shot.wb[1] = 1;
		shot.wb[2] = 1.5;
		std::vector<uint8_t> bayer(sensor.rawSize()), y(31961088), uv(15980544);
		memcpy(bayer.data(), "front", 5);
		/* Reuse one Still, including a change back to the binned output. */
		for (bool twice : { false, true, false }) {
			std::fill(y.begin(), y.end(), 0);
			std::fill(uv.begin(), uv.end(), 0);
			if (!still.process(bayer.data(), shot, y.data(), uv.data(), &error, twice))
				bad(error);
			CHECK(!memcmp(y.data(), "front", 5));
			if (twice)
				CHECK(!memcmp(uv.data(), "uv", 2) && !memcmp(&uv[15980541], "end", 3));
			else
				CHECK(uv[0] == 0 && uv.back() == 0);
		}
		still.close();
		CHECK(icp.empty());
		std::cout << "front 3264 -> 6528 -> 3264 passed" << std::endl;
		std::filesystem::remove_all(kDir);
		return 0;
	}

	if (getenv("CAMSS_TEST_ENLARGE")) {
		auto &data = *rig.data;
		CHECK(!data.canEnlarge());
		setenv("LIBCAMERA_CAMSS_FULL_SIZE", "enlarge", 1);
		CHECK(data.canEnlarge());
		CamssCameraConfiguration config(&data);
		StreamConfiguration stream;
		stream.pixelFormat = formats::NV12;
		stream.size = { 9248, 6936 };
		stream.bufferCount = 4;
		config.addConfiguration(stream);
		CHECK(config.validate() == CameraConfiguration::Valid && config.still());
		CHECK(config.at(0).frameSize == 96216192 && config.at(0).stride == 9248 &&
		      config.at(0).bufferCount == 1);
		CHECK(camssstill::enlargementAvailable(camssstill::kFrontSensor));
		CHECK(!camssstill::enlargementAvailable(camssstill::kUwSensor));
		IcpNode::oldKernel = true;
		CHECK(!data.canEnlarge());
		CHECK(config.validate() == CameraConfiguration::Invalid);
		IcpNode::oldKernel = false;
		IcpNode::badStride = true;
		CHECK(!data.canEnlarge());
		IcpNode::badStride = false;
		CHECK(icp.empty());
		data.enlargeStill_ = true;
		data.stream_.configuration_.size = { 9248, 6936 };
		for (unsigned int frames : { 3, 5 }) {
			const Photo p = rig.take(frames == 3 ? "0x53" : "0x55", 410);
			CHECK(p.ok && parts(p.tag).size() == 1 && parts(p.tag).front().size() == frames);
			std::cout << frames << " raws, enlarged MFNR" << std::endl;
		}
		const Photo fallback = rig.take("0x53", 410, { .helper = Faults::Absent });
		CHECK(fallback.ok && parts(fallback.tag).front().size() == 1);
		std::cout << "single-frame fallback enlarged" << std::endl;
		const Photo hdr = rig.take("0x63", 410);
		CHECK(hdr.ok && rig.said("No HDR for enlarged output") && parts(hdr.tag).size() == 1);
		IcpNode::oldKernel = true;
		CHECK(!rig.take("0x53", 410).ok);
		IcpNode::oldKernel = false;
		IcpNode::badStride = true;
		CHECK(!rig.take("0x53", 410).ok);
		IcpNode::badStride = false;
		IcpNode::shortPhoto = true;
		CHECK(!rig.take("0x53", 410).ok);
		IcpNode::shortPhoto = false;
		CHECK(rig.take("0x53", 410).ok);
		std::cout << "HDR excluded, size, stride and short payload refused, recovery passed" << std::endl;
		std::filesystem::remove_all(kDir);
		return 0;
	}

	step("both kinds");
	for (const auto &[type, lux, writes] : { std::tuple{ "0x63", 350.0f, "4000 1000 8000 4000" },
						 { "0xa2", 500.0f, "4000 500 4000" } }) {
		const Photo p = rig.take(type, lux);
		std::cout << p.tag << ", " << p.ms << " ms; sensor " << exposuresWritten() << std::endl;
		checkHdr(rig, p, strtoul(type, nullptr, 0));
		CHECK(exposuresWritten() == writes);
		photos++;
	}

	/* The picture without HDR: the last one, all of EV 0 */
	auto withoutHdr = [&](const Photo &p, unsigned int raws) {
		CHECK(p.ok && rig.said("taking the picture without HDR"));
		const auto pictures = parts(p.tag);
		CHECK(pictures.size() == 1 && pictures[0].size() == raws);
		for (const Part &part : pictures[0])
			CHECK(part.lines == kLines);
	};
	/* One raw, the first of the photo */
	auto single = [&](const Photo &p, unsigned int lines = kLines) {
		CHECK(p.ok);
		const auto pictures = parts(p.tag);
		CHECK(pictures.size() == 1 && pictures[0].size() == 1 && pictures[0][0].lines == lines);
		CHECK(p.exposure == static_cast<int32_t>(lines * kLineNs / 1000));
	};
	auto type = [](unsigned int i) { return i % 2 ? "0xa2" : "0x63"; };
	auto kind = [](unsigned int i) { return i % 2 ? 0xa2 : 0x63; };
	auto light = [](unsigned int i) { return i % 2 ? 500.0f : 350.0f; };

	/*
	 * A flag on the very first raw is the end of any photo, of one raw too.
	 * (The camss driver of the kernel never sets it while it streams.)
	 */
	auto checkFaulty = [&](const Photo &q, unsigned int t) {
		unsigned int first = 0;
		while (faults.lost.count(first))
			first++;
		if (faults.broken.count(first))
			CHECK(!q.ok);
		else
			checkHdr(rig, q, t);
	};

	step("a frame lost, or with the error flag, at every place");
	for (unsigned int n = 0; n < 24; n++, photos++) {
		Faults f;
		(n % 4 < 2 ? f.lost : f.broken).insert(n / 4 * 2 + n % 2);
		checkFaulty(rig.take(type(n / 2), light(n / 2), f), kind(n / 2));
	}

	step("a third of the frames lost or broken");
	srand(1);
	for (unsigned int n = 0; n < 8; n++, photos++) {
		Faults f;
		for (unsigned int i = 0; i < 400; i++)
			if (const int dice = rand() % 6; dice < 2)
				(dice ? f.lost : f.broken).insert(i);
		checkFaulty(rig.take(type(n), light(n), f), kind(n));
	}

	step("a slow ICP: the node runs out of buffers");
	for (unsigned int n = 0; n < 2; n++, photos++)
		checkHdr(rig, rig.take(type(n), light(n), { .jobMs = 90 }), kind(n));

	step("good light");
	checkHdr(rig, rig.take("0x63", 200), 0x63);

	step("three photos in a row");
	rig.take("0x63", 350, {}, 3);
	for (unsigned int i = 0, last = 0; i < 3; i++, photos++) {
		const Photo &p = rig.photos.at(rig.requests[i].get());
		checkHdr(rig, p, 0x63);
		CHECK(!i || p.sequence > last);
		last = p.sequence;
		std::cout << p.tag << "\n";
	}

	step("the setting comes with the request: the exposure changes before the first raw");
	ControlList with(controls::controls), without(controls::controls);
	with.set(controls::HdrMode, controls::HdrModeMultiExposure);
	without.set(controls::HdrMode, controls::HdrModeOff);
	Photo p = rig.take("auto", 350, {}, 1, with);
	std::cout << p.tag << "; sensor " << exposuresWritten() << std::endl;
	checkHdr(rig, p, 0x63);
	CHECK(exposuresWritten() == "5000 4000 1000 8000 4000");
	p = rig.take("auto", 350, {}, 1, without, with);
	std::cout << p.tag << "; sensor " << exposuresWritten() << std::endl;
	CHECK(p.ok && exposuresWritten() == "4000 5000" && p.exposure == kPlainLines * kLineNs / 1000);
	for (const std::vector<Part> &picture : parts(p.tag))
		for (const Part &part : picture)
			CHECK(part.lines == kPlainLines);

	step("stop after every raw, then a photo");
	for (unsigned int n = 0; n < 13; n++, photos++) {
		const unsigned int raws = n / 2;
		faults = {};
		rig.start(type(n), light(n));
		CHECK(rig.wait([&] { return rig.said("raw " + std::to_string(raws) + ", frame") || rig.finished(); }));
		const bool done = rig.finished();
		rig.stop();
		CHECK(rig.photos.begin()->second.status ==
		      (done ? Request::RequestComplete : Request::RequestCancelled));
		checkHdr(rig, rig.take(type(n), light(n)), kind(n));
	}

	step("the helper hangs, gives up, ends");
	for (unsigned int n = 0; n < 2; n++, photos += 5) {
		const unsigned int raws = PhotoRule::frames(kind(n));
		p = rig.take(type(n), light(n), { .helper = Faults::HangAlign });
		CHECK(rig.said("request R: time-out"));
		single(p);
		std::cout << "hangs in R: " << p.tag << ", " << p.ms << " ms\n";
		p = rig.take(type(n), light(n), { .helper = Faults::HangHdr });
		CHECK(rig.said("request H: time-out"));
		withoutHdr(p, raws);
		std::cout << "hangs in H: " << p.tag << ", " << p.ms << " ms\n";
		p = rig.take(type(n), light(n), { .helper = Faults::GivesUp });
		CHECK(rig.said("library error 24"));
		withoutHdr(p, raws);
		std::cout << "gives up after 2 s: " << p.tag << ", " << p.ms << " ms\n";
		withoutHdr(rig.take(type(n), light(n), { .helper = Faults::DiesAtHdr }), raws);
		single(rig.take(type(n), light(n), { .helper = Faults::Absent }));
	}
	checkHdr(rig, rig.take("0x63", 350), 0x63);

	step("the sensor refuses an exposure");
	single(rig.take("0x63", 350, { .refused = 1000 }));
	withoutHdr(rig.take("0x63", 350, { .refused = 8000 }), 3);
	photos += 2;

	step("the frames stop coming");
	for (unsigned int stall : { 2, 6 }) {
		p = rig.take("0x63", 350, { .stall = stall });
		CHECK(rig.said("time-out after"));
		std::cout << "after frame " << stall - 1 << ": " << p.tag << ", " << p.ms << " ms\n";
		stall == 2 ? single(p) : withoutHdr(p, 3);
		photos++;
	}

	step("an ICP job fails");
	for (int job = 0; job < 21; job++, photos++) {
		p = rig.take(type(job), light(job), { .job = job });
		std::cout << "job " << job << ": " << (p.ok ? p.tag : "no picture") << std::endl;
		const bool hdr = rig.said("HDR photo: merged in");
		if (IcpNode::jobs <= job)
			CHECK(hdr);
		if (!p.ok || parts(p.tag).size() > 1)
			CHECK(!p.ok || hdr);
		else if (parts(p.tag)[0].size() > 1)
			withoutHdr(p, PhotoRule::frames(kind(job)));
		else
			single(p);
	}

	step("no memory, no node");
	lowMemory = true;
	p = rig.take("0x63", 350);
	std::cout << p.tag << std::endl;
	CHECK(p.ok && rig.said("too little free memory") && parts(p.tag).size() == 1);
	lowMemory = false;

	std::cout << photos << " photos\n";
	std::filesystem::remove_all(kDir);
	return 0;
}
