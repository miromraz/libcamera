/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "camss_mfnr.h"

#include <algorithm>
#include <errno.h>
#include <fcntl.h>
#include <fstream>
#include <iterator>
#include <map>
#include <poll.h>
#include <stdexcept>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <utility>

#include <linux/videodev2.h>

#include <libcamera/base/unique_fd.h>

#include "../simple/camss_still.h"

using libcamera::UniqueFD;
using libcamera::camssipe::Controls;
using libcamera::camssipe::Photo;

namespace camssmf {

namespace {

/* linux/qcom-icp-bps.h, linux/qcom-icp-ipe.h */
constexpr uint32_t kRaw = V4L2_PIX_FMT_SGRBG10P;
constexpr uint32_t kPyramid = v4l2_fourcc('Q', 'B', 'P', 'Y');
constexpr uint32_t kPyramidReg = v4l2_fourcc('Q', 'B', 'P', 'R');
constexpr uint32_t kAverage = v4l2_fourcc('Q', 'M', 'A', 'V');
constexpr uint32_t kAverageDs4 = v4l2_fourcc('Q', 'M', 'D', '4');
constexpr uint32_t kAverageDs = v4l2_fourcc('Q', 'M', 'D', 'S');
constexpr uint32_t kPair = v4l2_fourcc('Q', 'M', 'P', 'A');
constexpr uint32_t kMerged = v4l2_fourcc('Q', 'M', 'M', 'G');

constexpr uint32_t kBps = V4L2_CID_USER_BASE + 0x1340;
constexpr uint32_t kBpsModulesOff = kBps + 17;
constexpr uint32_t kHnr = 1U << 13;

/*
 * Control number and place in icp_bps_params of the blocks; the bit in BLOCKS
 * is the control number less one.
 */
constexpr struct {
	unsigned int at, size;
} kBlocks[] = {
	{ 4, 8 }, { 12, 12 }, { 24, 12 }, { 36, 28 }, { 64, 44 }, { 108, 208 },
	{ 316, 392 }, { 708, 1768 }, { 2476, 16 }, { 2492, 512 }, { 3004, 512 },
	{ 3516, 40 }, { 3556, 140 }, { 3696, 284 }, { 3980, 8 },
};

/* The kernel gives a job up after 1 s, and starts the firmware again then. */
constexpr int kJobTimeoutMs = 5000;

constexpr uint32_t kOutput = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
constexpr uint32_t kCapture = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;

bool fail(std::string *error, const std::string &what, int code = errno)
{
	*error = what + ": " + strerror(code);
	return false;
}

std::vector<uint8_t> scalar(uint32_t v)
{
	return libcamera::camssipe::bytes(&v, 1);
}

/* The blocks \a mask names of a payload of BpsParams */
Controls bpsControls(const std::vector<uint8_t> &payload, uint32_t mask, uint32_t off)
{
	uint32_t blocks;
	memcpy(&blocks, payload.data(), sizeof(blocks));
	blocks &= mask;

	Controls c;
	for (unsigned int i = 0; i < std::size(kBlocks); i++)
		if (blocks >> i & 1)
			c[kBps + 1 + i].assign(payload.begin() + kBlocks[i].at,
					       payload.begin() + kBlocks[i].at + kBlocks[i].size);
	c[kBps] = scalar(blocks);
	c[kBpsModulesOff] = scalar(off);
	return c;
}

struct Plane {
	UniqueFD fd;
	uint32_t stride = 0, length = 0;
	uint8_t *mem = nullptr;

	Plane() = default;
	Plane(Plane &&other) noexcept
		: fd(std::move(other.fd)), stride(other.stride), length(other.length),
		  mem(std::exchange(other.mem, nullptr))
	{
	}
	~Plane()
	{
		if (mem)
			munmap(mem, length);
	}

	bool map()
	{
		void *p = mmap(nullptr, length, PROT_READ | PROT_WRITE, MAP_SHARED, fd.get(), 0);
		mem = p == MAP_FAILED ? nullptr : static_cast<uint8_t *>(p);
		return mem;
	}
};

using Planes = std::vector<const Plane *>;

/* One file handle: a kind of job is a session of its own, as in stock. */
class Node
{
public:
	Node(const char *name, const Mfnr::Ioctl &ioctl)
		: name_(name), ioctl_(ioctl) {}

	/* The format of the output queue decides the job, so it goes first. */
	bool open(UniqueFD fd, uint32_t in, unsigned int inPlanes, uint32_t out,
		  unsigned int outPlanes, std::string *error, bool twice = false);
	/* Have the buffers from the driver, every plane a DMA-BUF of its own. */
	bool allocate(uint32_t type, unsigned int count, std::vector<Plane> *planes,
		      std::string *error);
	/* The buffers are other nodes'. */
	bool import(uint32_t type, unsigned int count, std::string *error);
	bool stream(std::string *error);

	/* Buffer \a index of both queues; an \a in or \a out of our own may be empty. */
	bool queue(const Controls &controls, unsigned int index, const Planes &in,
		   const Planes &out, std::string *error);
	bool wait(std::string *error);

private:
	struct Queue {
		uint32_t memory = 0;
		std::vector<v4l2_plane_pix_format> layout;
	};

	bool io(unsigned long request, void *arg, const char *what, std::string *error)
	{
		return !ioctl_(fd_.get(), request, arg) || fail(error, name_ + " " + what);
	}
	bool format(uint32_t type, uint32_t fourcc, unsigned int planes, std::string *error, unsigned int scale = 1);
	bool control(const Controls &controls, std::string *error);
	bool queue(uint32_t type, unsigned int index, const Planes &planes, std::string *error);

	std::string name_;
	const Mfnr::Ioctl &ioctl_;
	UniqueFD fd_;
	std::map<uint32_t, Queue> queues_;
	bool enlarged_ = false;
};

bool Node::open(UniqueFD fd, uint32_t in, unsigned int inPlanes, uint32_t out,
		unsigned int outPlanes, std::string *error, bool twice)
{
	if (!fd.isValid())
		return fail(error, name_ + " node");
	fd_ = std::move(fd);
	return format(kOutput, in, inPlanes, error) &&
	       format(kCapture, out, outPlanes, error, twice ? 2 : 1);
}

bool Node::format(uint32_t type, uint32_t fourcc, unsigned int planes, std::string *error,
		  unsigned int scale)
{
	v4l2_format f = {};
	f.type = type;
	v4l2_pix_format_mplane &pix = f.fmt.pix_mp;
	pix.width = camssstill::kWidth * scale;
	pix.height = camssstill::kHeight * scale;
	pix.pixelformat = fourcc;
	if (!io(VIDIOC_S_FMT, &f, "S_FMT", error))
		return false;
	if (pix.width != camssstill::kWidth * scale || pix.height != camssstill::kHeight * scale ||
	    pix.pixelformat != fourcc || pix.num_planes != planes ||
	    (scale == 2 && (pix.plane_fmt[0].sizeimage != camssstill::kNv12Size * 4 ||
			    pix.plane_fmt[0].bytesperline != camssstill::kWidth * 2)))
		return fail(error, name_ + " format refused", EINVAL);
	if (type == kCapture)
		enlarged_ = scale == 2;
	queues_[type].layout.assign(pix.plane_fmt, pix.plane_fmt + planes);
	return true;
}

bool Node::import(uint32_t type, unsigned int count, std::string *error)
{
	Queue &queue = queues_.at(type);
	if (!queue.memory)
		queue.memory = V4L2_MEMORY_DMABUF;
	v4l2_requestbuffers req = {};
	req.count = count;
	req.type = type;
	req.memory = queue.memory;
	if (!io(VIDIOC_REQBUFS, &req, "REQBUFS", error))
		return false;
	return req.count >= count || fail(error, name_ + " buffers", ENOMEM);
}

bool Node::allocate(uint32_t type, unsigned int count, std::vector<Plane> *planes,
		    std::string *error)
{
	Queue &queue = queues_.at(type);
	queue.memory = V4L2_MEMORY_MMAP;
	if (!import(type, count, error))
		return false;

	for (unsigned int index = 0; index < count; index++) {
		v4l2_plane p[VIDEO_MAX_PLANES] = {};
		v4l2_buffer b = {};
		b.index = index;
		b.type = type;
		b.memory = V4L2_MEMORY_MMAP;
		b.length = queue.layout.size();
		b.m.planes = p;
		if (!io(VIDIOC_QUERYBUF, &b, "QUERYBUF", error))
			return false;
		for (unsigned int i = 0; i < queue.layout.size(); i++) {
			v4l2_exportbuffer exp = {};
			exp.type = type;
			exp.index = index;
			exp.plane = i;
			exp.flags = O_CLOEXEC | O_RDWR;
			if (!io(VIDIOC_EXPBUF, &exp, "EXPBUF", error))
				return false;
			Plane &plane = planes->emplace_back();
			plane.fd = UniqueFD(exp.fd);
			plane.stride = queue.layout[i].bytesperline;
			plane.length = p[i].length;
		}
	}
	return true;
}

bool Node::stream(std::string *error)
{
	for (int type : { int{ kOutput }, int{ kCapture } })
		if (!io(VIDIOC_STREAMON, &type, "STREAMON", error))
			return false;
	return true;
}

bool Node::control(const Controls &controls, std::string *error)
{
	std::vector<v4l2_ext_control> list;
	for (const auto &[id, data] : controls) {
		v4l2_ext_control c = {};
		c.id = id;
		if (id == libcamera::camssipe::STAGES || id == kBps || id == kBpsModulesOff) {
			memcpy(&c.value, data.data(), sizeof(c.value));
		} else {
			c.size = data.size();
			c.ptr = const_cast<uint8_t *>(data.data());
		}
		list.push_back(c);
	}
	v4l2_ext_controls set = {};
	set.count = list.size();
	set.controls = list.data();
	return list.empty() || io(VIDIOC_S_EXT_CTRLS, &set, "controls", error);
}

bool Node::queue(uint32_t type, unsigned int index, const Planes &planes, std::string *error)
{
	const Queue &queue = queues_.at(type);
	v4l2_plane p[VIDEO_MAX_PLANES] = {};
	v4l2_buffer b = {};
	b.type = type;
	b.index = index;
	b.memory = queue.memory;
	b.length = queue.layout.size();
	b.m.planes = p;

	if (planes.size() != (queue.memory == V4L2_MEMORY_MMAP ? 0 : queue.layout.size()))
		return fail(error, name_ + " planes", EINVAL);
	for (unsigned int i = 0; i < queue.layout.size(); i++) {
		const v4l2_plane_pix_format &want = queue.layout[i];
		if (type == kOutput)
			p[i].bytesused = want.sizeimage;
		if (planes.empty())
			continue;
		/* What one node writes the next has to read the same way. */
		if (planes[i]->stride != want.bytesperline || planes[i]->length < want.sizeimage)
			return fail(error, name_ + " layout of plane " + std::to_string(i), EINVAL);
		p[i].m.fd = planes[i]->fd.get();
		p[i].length = planes[i]->length;
	}
	return io(VIDIOC_QBUF, &b, "QBUF", error);
}

bool Node::queue(const Controls &controls, unsigned int index, const Planes &in,
		 const Planes &out, std::string *error)
{
	return control(controls, error) && queue(kCapture, index, out, error) &&
	       queue(kOutput, index, in, error);
}

bool Node::wait(std::string *error)
{
	pollfd p = { fd_.get(), POLLIN, 0 };
	int ret;
	do
		ret = poll(&p, 1, kJobTimeoutMs);
	while (ret < 0 && errno == EINTR);
	if (ret <= 0)
		return fail(error, name_, ret ? errno : ETIMEDOUT);

	uint32_t flags = 0;
	for (uint32_t type : { kOutput, kCapture }) {
		v4l2_plane planes[VIDEO_MAX_PLANES] = {};
		v4l2_buffer b = {};
		b.type = type;
		b.memory = queues_.at(type).memory;
		b.length = VIDEO_MAX_PLANES;
		b.m.planes = planes;
		if (!io(VIDIOC_DQBUF, &b, "DQBUF", error))
			return false;
		if (type == kCapture && enlarged_ &&
		    (planes[0].bytesused != queues_.at(type).layout[0].sizeimage || planes[0].data_offset))
			return fail(error, "short enlarged picture", EIO);
		flags |= b.flags;
	}
	return !(flags & V4L2_BUF_FLAG_ERROR) || fail(error, name_ + " job", EIO);
}

/* The luma of raw 0's registration image; its buffer is used again for raw 1. */
constexpr size_t kRegSize = size_t{ Photo::kRegWidth } * Photo::kRegHeight;

} /* namespace */

/*
 * The buffers, each owned by the node that writes it first:
 *
 *	raw		20 MB	bps
 *	pyramid, reg	29 MB	bps; bps merged writes the pyramid once more
 *	averages A, B	71 MB	prefilter; written in turn
 *	average's DS	0.2 MB	scale
 *	merged		32 MB	last merge
 *	photo		24 MB	final
 */
struct Mfnr::Session {
	Session(const Ioctl &ioctl)
		: bps("bps", ioctl), prefilter("prefilter", ioctl), scale("scale", ioctl),
		  merge("merge", ioctl), last("last merge", ioctl), clean("bps merged", ioctl),
		  final("final", ioctl)
	{
	}

	size_t luma = camssstill::kYSize;
	bool open(const Open &open, std::string *error, bool twice);
	/* Full and DS4 */
	Planes average(unsigned int set) const
	{
		return { &averages[2 * set], &averages[2 * set + 1] };
	}
	Planes pyramid() const
	{
		return { &frame[0], &frame[1], &frame[2], &frame[3] };
	}
	/* What the merge of raw \a i reads; its average is that of raw i - 1. */
	Planes pair(unsigned int i) const
	{
		Planes p = average((i - 1) % 2);
		for (const Plane *more : { &ds[0], &ds[1], &frame[0], &frame[1], &frame[2], &frame[3] })
			p.push_back(more);
		return p;
	}

	std::vector<Plane> raw, frame, averages, ds, merged, photo;
	Plane first;
	/* After the buffers: the drivers let go of them first. */
	Node bps, prefilter, scale, merge, last, clean, final;
};

bool Mfnr::Session::open(const Open &open, std::string *error, bool twice)
{
	luma = camssstill::kYSize * (twice ? 4 : 1);
	const char *bpsNode = "qcom-icp-bps", *mfnrNode = "qcom-icp-ipe-mfnr";
	auto node = [&](const char *name) { return UniqueFD(open(name)); };

	/* The node only newer kernels have goes first. */
	if (!prefilter.open(node(mfnrNode), kPyramid, 4, kAverage, 2, error) ||
	    !scale.open(node(mfnrNode), kAverageDs4, 1, kAverageDs, 2, error) ||
	    !merge.open(node(mfnrNode), kPair, 8, kAverage, 2, error) ||
	    !last.open(node(mfnrNode), kPair, 8, kMerged, 1, error) ||
	    !bps.open(node(bpsNode), kRaw, 1, kPyramidReg, 5, error) ||
	    !clean.open(node(bpsNode), kMerged, 1, kPyramid, 4, error) ||
	    !final.open(node("qcom-icp-ipe-still"), kPyramid, 4, V4L2_PIX_FMT_NV12, 1, error, twice))
		return false;

	if (!bps.allocate(kOutput, 1, &raw, error) || !bps.allocate(kCapture, 1, &frame, error) ||
	    !prefilter.import(kOutput, 1, error) || !prefilter.allocate(kCapture, 2, &averages, error) ||
	    !scale.import(kOutput, 1, error) || !scale.allocate(kCapture, 1, &ds, error) ||
	    !merge.import(kOutput, 2, error) || !merge.import(kCapture, 2, error) ||
	    !last.import(kOutput, 1, error) || !last.allocate(kCapture, 1, &merged, error) ||
	    !clean.import(kOutput, 1, error) || !clean.import(kCapture, 1, error) ||
	    !final.import(kOutput, 1, error) || !final.allocate(kCapture, 1, &photo, error))
		return false;

	/* The CPU's planes have to be as it takes them. */
	if (raw[0].stride != camssstill::kRawStride || raw[0].length < camssstill::kRawSize ||
	    frame[4].stride != Photo::kRegWidth || frame[4].length < kRegSize ||
	    photo[0].stride != camssstill::kWidth * (twice ? 2 : 1) || photo[0].length < luma * 3 / 2)
		return fail(error, "layout", EINVAL);
	first.fd = UniqueFD(memfd_create("a52q-reg", MFD_CLOEXEC));
	first.length = kRegSize;
	if (!first.fd.isValid() || ftruncate(first.fd.get(), kRegSize) || !raw[0].map() ||
	    !frame[4].map() || !photo[0].map() || !first.map())
		return fail(error, "map");

	for (Node *n : { &bps, &prefilter, &scale, &merge, &last, &clean, &final })
		if (!n->stream(error))
			return false;
	return true;
}

Mfnr::Mfnr(Align align, Open open, Ioctl ioctl)
	: align_(std::move(align)), open_(std::move(open)), ioctl_(std::move(ioctl))
{
	if (!open_)
		open_ = [](const std::string &name) {
			const std::string node = camssstill::findNode(name.c_str());
			errno = ENODEV;
			return node.empty() ? -1 : ::open(node.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
		};
	if (!ioctl_)
		ioctl_ = [](int fd, unsigned long request, void *arg) {
			int ret;
			do
				ret = ::ioctl(fd, request, arg);
			while (ret < 0 && errno == EINTR);
			return ret;
		};
}

Mfnr::~Mfnr() = default;

bool Mfnr::load(const std::string &base, const std::vector<uint8_t> &lsc, std::string *error)
{
	auto read = [&](const char *name) {
		std::ifstream f(base + name, std::ios::binary);
		return std::vector<uint8_t>(std::istreambuf_iterator<char>(f), {});
	};
	const std::vector<uint8_t> raws = read(".raws"), merged = read(".merged");

	photo_.reset();
	if (!raws_.loadTuning({ raws.begin(), raws.end() }) ||
	    !mergedParams_.loadTuning({ merged.begin(), merged.end() }) ||
	    (!lsc.empty() && !raws_.loadQcLsc(lsc))) {
		*error = "bad tables " + base;
		return false;
	}
	try {
		photo_ = std::make_unique<Photo>(read(".ipe"));
	} catch (const std::runtime_error &e) {
		*error = base + ".ipe: " + e.what();
	}
	return loaded();
}

bool Mfnr::begin(unsigned int frames, const camssbps::Shot &shot, std::string *error, bool twice)
{
	close();
	/* The generators' limits; stock takes 3 or 5. */
	if (!loaded() || frames < 3 || frames > 5) {
		*error = "not a photo of several raws";
		return false;
	}
	shot_ = shot;
	frames_ = frames;
	count_ = 0;
	session_ = std::make_unique<Session>(ioctl_);
	if (session_->open(open_, error, twice))
		return true;
	close();
	return false;
}

uint8_t *Mfnr::input()
{
	return session_ ? session_->raw[0].mem : nullptr;
}

namespace {

Photo::Shot photoShot(unsigned int frames, const camssbps::Shot &shot)
{
	/* Stock's jobs count from 1 in every photo. */
	return { frames, shot.gain, shot.lux, shot.cct, shot.drcGain, 1 };
}

} /* namespace */

bool Mfnr::add(std::string *error)
{
	if (!session_ || count_ >= frames_) {
		*error = "no photo";
		return false;
	}
	Session &s = *session_;
	const unsigned int i = count_, set = i % 2;
	const Photo::Shot shot = photoShot(frames_, shot_);

	const std::vector<uint8_t> payload = raws_.payload(shot_);
	if (payload.size() != camssbps::kParamsSize) {
		*error = "no BPS parameters for this shot";
		return false;
	}
	/* The noise reduction waits for the merged picture. */
	const Controls blocks = bpsControls(payload, ~kHnr, kHnr | raws_.modulesOff(shot_));

	try {
		if (!i) {
			if (!s.bps.queue(blocks, 0, {}, {}, error) || !s.bps.wait(error))
				return false;
			memcpy(s.first.mem, s.frame[4].mem, kRegSize);
			if (!s.prefilter.queue(photo_->prefilter(shot), 0, s.pyramid(), {}, error) ||
			    !s.prefilter.wait(error))
				return false;
			count_++;
			return true;
		}

		/* Independent of each other */
		if (!s.scale.queue({}, 0, { s.average(!set)[1] }, {}, error) ||
		    !s.bps.queue(blocks, 0, {}, {}, error) || !s.scale.wait(error) ||
		    !s.bps.wait(error))
			return false;

		Warp warp;
		if (!align_(s.first.fd.get(), s.frame[4].fd.get(), &warp, error))
			return false;
		const Controls controls = photo_->merge(shot, i, warp);
		const bool last = i + 1 == frames_;
		Node &node = last ? s.last : s.merge;
		if (!node.queue(controls, last ? 0 : set, s.pair(i),
				last ? Planes{} : s.average(set), error) ||
		    !node.wait(error))
			return false;
	} catch (const std::exception &e) {
		*error = e.what();
		return false;
	}
	count_++;
	return true;
}

bool Mfnr::finish(uint8_t *y, uint8_t *uv, std::string *error)
{
	if (!merged()) {
		*error = "no merged picture";
		return false;
	}
	Session &s = *session_;
	const std::vector<uint8_t> payload = mergedParams_.payload(shot_);
	if (payload.size() != camssbps::kParamsSize) {
		*error = "no BPS parameters for this shot";
		return false;
	}
	try {
		if (!s.clean.queue(bpsControls(payload, kHnr, 0), 0, { &s.merged[0] }, s.pyramid(),
				   error) ||
		    !s.clean.wait(error) ||
		    !s.final.queue(photo_->final(photoShot(frames_, shot_)), 0, s.pyramid(), {},
				   error) ||
		    !s.final.wait(error))
			return false;
	} catch (const std::exception &e) {
		*error = e.what();
		return false;
	}
	memcpy(y, s.photo[0].mem, s.luma);
	memcpy(uv, s.photo[0].mem + s.luma, s.luma / 2);
	return true;
}

void Mfnr::close()
{
	session_.reset();
}

} /* namespace camssmf */
