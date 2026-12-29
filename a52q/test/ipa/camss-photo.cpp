/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * The photo merged from several raws, on nodes that only pretend: every job
 * has to come in the order and with the buffers cameras/multiframe/mf_params.py
 * of linux-a52q lists, and with its controls byte for byte. That list is
 * checked against the recording of the stock photo.
 *
 * The data is stock-derived, so the test runs only with CAMSS_PHOTO_TEST_DATA
 * naming a directory mf_golden.py wrote. With CAMSS_PHOTO_DUMP=FILE the
 * controls go there as sent, for mf_replay.py, which holds them against the
 * recording itself.
 */

#include <algorithm>
#include <cstring>
#include <dirent.h>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <iterator>
#include <map>
#include <optional>
#include <poll.h>
#include <sstream>
#include <stdexcept>
#include <stdlib.h>
#include <sys/eventfd.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <linux/videodev2.h>

#include "../../src/libcamera/pipeline/camss/camss_mfnr.h"
#include "../../src/libcamera/pipeline/camss/camss_mfnr_replay.h"

using camssmf::Mfnr;

namespace {

constexpr uint32_t kBps = V4L2_CID_USER_BASE + 0x1340;
constexpr uint32_t kIpeStages = V4L2_CID_USER_BASE + 0x1300;
constexpr uint32_t kHnr = 1U << 13;
constexpr size_t kReg = 1600 * 1216, kLuma = 4624 * 3468;

/* The blocks of icp_bps_params by control number, as in camss_still.cpp */
constexpr unsigned int kBlocks[][2] = {
	{ 4, 8 }, { 12, 12 }, { 24, 12 }, { 36, 28 }, { 64, 44 }, { 108, 208 },
	{ 316, 392 }, { 708, 1768 }, { 2476, 16 }, { 2492, 512 }, { 3004, 512 },
	{ 3516, 40 }, { 3556, 140 }, { 3696, 284 }, { 3980, 8 },
};
/* The shading's numbers come from elsewhere. */
constexpr unsigned int kLscBlock = 7;

[[noreturn]] void bad(const std::string &what)
{
	throw std::runtime_error(what);
}

class Reader
{
public:
	Reader(const std::string &path)
	{
		std::ifstream f(path, std::ios::binary);
		if (!f)
			bad("cannot read " + path);
		data_.assign(std::istreambuf_iterator<char>(f), {});
	}

	const std::vector<uint8_t> &data() const { return data_; }
	bool done() const { return at_ == data_.size(); }

	const uint8_t *take(size_t size)
	{
		if (data_.size() - at_ < size)
			bad("truncated test data");
		at_ += size;
		return data_.data() + at_ - size;
	}

	template<typename T>
	T get()
	{
		T v;
		memcpy(&v, take(sizeof(v)), sizeof(v));
		return v;
	}

private:
	std::vector<uint8_t> data_;
	size_t at_ = 0;
};

struct Bps {
	uint32_t mask;	/* the blocks this node has numbers of its own for */
	std::vector<uint8_t> params;
};

struct Case {
	unsigned int frames;
	camssbps::Shot shot = {};
	std::array<Mfnr::Warp, 4> warps;
	/* The controls by job name; none: none are to be sent */
	std::map<std::string, std::map<uint32_t, std::vector<uint8_t>>> ipe;
	Bps raws, merged;
};

struct Job {
	std::string name;
	std::vector<std::string> in, out;
};
using Jobs = std::map<unsigned int, std::vector<Job>>;

std::map<uint32_t, std::vector<uint8_t>> records(Reader &golden)
{
	std::map<uint32_t, std::vector<uint8_t>> c;
	const uint32_t total = golden.get<uint32_t>();
	for (uint32_t at = 0; at < total;) {
		const uint32_t id = golden.get<uint32_t>(), size = golden.get<uint32_t>();
		const uint8_t *p = golden.take(size);
		c[id].assign(p, p + size);
		at += 8 + size;
	}
	return c;
}

Bps bps(Reader &golden)
{
	const uint32_t mask = golden.get<uint32_t>();
	const uint8_t *p = golden.take(camssbps::kParamsSize);
	return { mask, { p, p + camssbps::kParamsSize } };
}

Case next(Reader &shots, Reader &golden)
{
	Case c;
	c.frames = shots.get<uint32_t>();
	c.shot.gain = shots.get<double>();
	c.shot.lux = shots.get<double>();
	c.shot.cct = shots.get<double>();
	c.shot.drcGain = shots.get<double>();
	c.shot.expRatio = shots.get<double>();
	c.shot.digitalGain = shots.get<double>();
	for (double &v : c.shot.wb)
		v = shots.get<double>();
	c.warps = shots.get<std::array<Mfnr::Warp, 4>>();
	c.ipe["prefilter"] = records(golden);
	for (unsigned int i = 1; i < c.frames; i++)
		c.ipe["merge " + std::to_string(i)] = records(golden);
	c.ipe["final"] = records(golden);
	c.raws = bps(golden);
	c.merged = bps(golden);
	return c;
}

Jobs readJobs(const std::string &path)
{
	std::ifstream file(path);
	Jobs jobs;
	std::string line;
	auto split = [](const std::string &text, char by) {
		std::vector<std::string> parts;
		std::istringstream s(text);
		for (std::string part; std::getline(s, part, by);)
			parts.push_back(part);
		return parts;
	};
	while (std::getline(file, line)) {
		const std::vector<std::string> f = split(line, '|');
		if (f.size() != 4)
			bad("jobs.txt");
		jobs[std::stoul(f[0])].push_back({ f[1], split(f[2], ' '), split(f[3], ' ') });
	}
	return jobs;
}

struct Fault {
	enum Kind { None, NoNode, Refuse, Layout, Controls, ErrorFlag, Hang, Align } kind = None;
	unsigned int job = 0;
};

struct Layout {
	uint32_t stride, size;
};

const std::map<std::string, std::vector<Layout>> &layouts()
{
	/* linux-a52q kernel-r7/REVIEW25.md, section 1.5 */
	constexpr Layout full{ 4624, 24054048 }, ds4{ 4800, 2092800 }, ds16{ 1344, 150528 },
		ds64{ 384, 10752 }, reg{ 1600, 2918400 }, average{ 6400, 33554432 };
	static const std::map<std::string, std::vector<Layout>> l{
		{ "pgAA", { { 5792, 20086656 } } },
		{ "QBPY", { full, ds4, ds16, ds64 } },
		{ "QBPR", { full, ds4, ds16, ds64, reg } },
		{ "QMAV", { average, ds4 } },
		{ "QMD4", { ds4 } },
		{ "QMDS", { ds16, ds64 } },
		{ "QMPA", { average, ds4, ds16, ds64, full, ds4, ds16, ds64 } },
		{ "QMMG", { { 18624, 32331264 } } },
		{ "NM12", { full } },
		{ "NV12", { full } },
	};
	return l;
}

ino_t inode(int fd)
{
	struct stat st;
	if (fstat(fd, &st))
		bad("not a buffer");
	return st.st_ino;
}

/* The kernel's side: three video nodes that accept only what the list says. */
class Mock
{
public:
	Mock(const Case &c, const std::vector<Job> &jobs, Fault fault)
		: case_(c), jobs_(jobs), fault_(fault) {}

	int open(const std::string &node)
	{
		if (fault_.kind == Fault::NoNode && node == "qcom-icp-ipe-mfnr") {
			errno = ENODEV;
			return -1;
		}
		const int fd = eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK);
		devices_[fd] = {};
		devices_[fd].node = node;
		return fd;
	}

	int ioctl(int fd, unsigned long request, void *arg)
	{
		Device &d = devices_.at(fd);
		switch (request) {
		case VIDIOC_S_FMT:
			return setFormat(d, static_cast<v4l2_format *>(arg));
		case VIDIOC_REQBUFS:
			return requestBuffers(d, static_cast<v4l2_requestbuffers *>(arg));
		case VIDIOC_QUERYBUF: {
			auto *b = static_cast<v4l2_buffer *>(arg);
			const Queue &q = d.queues.at(b->type);
			for (unsigned int i = 0; i < q.layout.size(); i++)
				b->m.planes[i].length = (q.layout[i].size + 4095) & ~4095;
			return 0;
		}
		case VIDIOC_EXPBUF: {
			auto *e = static_cast<v4l2_exportbuffer *>(arg);
			e->fd = fcntl(d.queues.at(e->type).buffers.at(e->index).at(e->plane),
				      F_DUPFD_CLOEXEC, 0);
			return 0;
		}
		case VIDIOC_STREAMON:
			d.queues.at(*static_cast<int *>(arg)).on = true;
			return 0;
		case VIDIOC_S_EXT_CTRLS:
			return setControls(d, static_cast<v4l2_ext_controls *>(arg));
		case VIDIOC_QBUF:
			return queueBuffer(fd, d, static_cast<v4l2_buffer *>(arg));
		case VIDIOC_DQBUF: {
			auto *b = static_cast<v4l2_buffer *>(arg);
			Queue &q = d.queues.at(b->type);
			if (!q.done || b->memory != q.memory || b->length < q.layout.size()) {
				errno = q.done ? EINVAL : EAGAIN;
				return -1;
			}
			b->index = q.queued->index;
			b->flags = d.failed ? V4L2_BUF_FLAG_ERROR : 0;
			q.queued.reset();
			q.done = false;
			if (b->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
				eventfd_t v;
				eventfd_read(fd, &v);
			}
			return 0;
		}
		}
		bad("ioctl");
	}

	/* The nodes are closed; true if they all were open. */
	void close()
	{
		for (auto &[fd, d] : devices_)
			for (auto &[type, q] : d.queues)
				for (std::vector<int> &planes : q.buffers)
					for (int plane : planes)
						::close(plane);
		devices_.clear();
	}

	unsigned int done() const { return done_; }
	size_t memory() const { return memory_; }
	void dump(std::ostream *out) { dump_ = out; }
	using Controls = std::map<uint32_t, std::vector<uint8_t>>;
	/* Of every job that has some */
	const std::vector<Controls> &controls() const { return sent_; }

private:
	struct Buffer {
		unsigned int index;
		std::vector<int> planes;	/* the caller's or our own */
	};
	struct Queue {
		std::string format;
		std::vector<Layout> layout;
		uint32_t memory = 0, count = 0;
		bool on = false, done = false;
		std::vector<std::vector<int>> buffers;
		std::optional<Buffer> queued;
	};
	struct Device {
		std::string node;
		std::map<uint32_t, Queue> queues;
		Controls controls;
		bool failed = false;
	};

	int setFormat(Device &d, v4l2_format *f)
	{
		v4l2_pix_format_mplane &pix = f->fmt.pix_mp;
		std::string format(reinterpret_cast<char *>(&pix.pixelformat), 4);
		const bool output = f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
		if (fault_.kind == Fault::Refuse && format == "QBPR") {
			format = "QBPY";	/* an older BPS node */
			memcpy(&pix.pixelformat, "QBPY", 4);
		}
		if (!output && !d.queues.count(V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE))
			bad("the output format comes first");
		Queue &q = d.queues[f->type];
		q.format = format;
		q.layout = layouts().at(format);
		if (fault_.kind == Fault::Layout && format == "QMPA")
			q.layout[0].stride += 256;
		pix.num_planes = q.layout.size();
		for (unsigned int i = 0; i < q.layout.size(); i++) {
			pix.plane_fmt[i].bytesperline = q.layout[i].stride;
			pix.plane_fmt[i].sizeimage = q.layout[i].size;
		}
		return 0;
	}

	int requestBuffers(Device &d, v4l2_requestbuffers *req)
	{
		Queue &q = d.queues.at(req->type);
		if (q.memory || !req->count)
			bad("REQBUFS");
		q.memory = req->memory;
		q.count = req->count;
		for (unsigned int i = 0; req->memory == V4L2_MEMORY_MMAP && i < req->count; i++) {
			q.buffers.emplace_back();
			for (const Layout &l : q.layout) {
				const int plane = memfd_create("plane", MFD_CLOEXEC);
				if (ftruncate(plane, (l.size + 4095) & ~4095))
					bad("ftruncate");
				q.buffers.back().push_back(plane);
				memory_ += l.size;
			}
		}
		return 0;
	}

	int setControls(Device &d, v4l2_ext_controls *set)
	{
		if (fault_.kind == Fault::Controls && done_ == fault_.job) {
			errno = EINVAL;
			return -1;
		}
		d.controls.clear();
		for (unsigned int i = 0; i < set->count; i++) {
			const v4l2_ext_control &c = set->controls[i];
			const uint8_t *p = c.size ? static_cast<const uint8_t *>(c.ptr)
						  : reinterpret_cast<const uint8_t *>(&c.value);
			if (!c.size && c.id != kIpeStages && c.id != kBps && c.id != kBps + 17)
				bad("a control without a payload");
			d.controls[c.id].assign(p, p + (c.size ? c.size : 4));
		}
		return 0;
	}

	int queueBuffer(int fd, Device &d, const v4l2_buffer *b)
	{
		Queue &q = d.queues.at(b->type);
		if (q.queued || !q.on || b->memory != q.memory || b->index >= q.count ||
		    b->length != q.layout.size())
			bad("QBUF " + q.format);
		q.queued = Buffer{ b->index, {} };
		for (unsigned int i = 0; i < q.layout.size(); i++) {
			const v4l2_plane &p = b->m.planes[i];
			if (b->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE &&
			    p.bytesused != q.layout[i].size)
				bad("bytesused of " + q.format);
			if (b->memory == V4L2_MEMORY_MMAP) {
				q.queued->planes.push_back(q.buffers.at(b->index)[i]);
				continue;
			}
			if (p.data_offset || p.length < q.layout[i].size)
				bad("plane of " + q.format);
			q.queued->planes.push_back(p.m.fd);
		}
		Queue &in = d.queues.at(V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
		Queue &out = d.queues.at(V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
		if (in.queued && out.queued)
			run(fd, d, in, out);
		return 0;
	}

	void run(int fd, Device &d, Queue &in, Queue &out)
	{
		if (done_ == jobs_.size())
			bad("a job too many");
		const Job &job = jobs_[done_];
		if (fault_.kind == Fault::Hang && done_ == fault_.job)
			return;

		/* The last one writes one picture, stock's two. */
		if (job.in.size() != in.layout.size() ||
		    (job.name != "final" && job.out.size() != out.layout.size()))
			bad(job.name + ": planes");
		const std::string node = job.name.substr(0, 3) == "bps" ? "qcom-icp-bps"
				       : job.name == "final" ? "qcom-icp-ipe-still"
							     : "qcom-icp-ipe-mfnr";
		if (d.node != node)
			bad(job.name + " on " + d.node);

		for (unsigned int i = 0; i < in.layout.size(); i++) {
			std::string have = content_[inode(in.queued->planes[i])];
			if (in.format == "pgAA") {
				char raw[8] = {};
				if (pread(in.queued->planes[i], raw, 6, 0) == 6)
					have = raw;
			}
			if (have != job.in[i])
				bad(job.name + ": input " + std::to_string(i) + " is " + have +
				    ", not " + job.in[i]);
		}
		check(job, d.controls);
		if (dump_) {
			*dump_ << job.name << "\n";
			for (const auto &[id, data] : d.controls) {
				*dump_ << std::dec << id << std::hex;
				for (uint8_t v : data)
					*dump_ << " " << unsigned{ v };
				*dump_ << "\n";
			}
		}
		if (!d.controls.empty())
			sent_.push_back(std::move(d.controls));
		d.controls.clear();

		for (unsigned int i = 0; i < out.layout.size(); i++) {
			content_[inode(out.queued->planes[i])] = job.out[i];
			if (pwrite(out.queued->planes[i], job.out[i].data(), job.out[i].size(), 0) < 0 ||
			    pwrite(out.queued->planes[i], "end", 3, out.layout[i].size - 3) != 3)
				bad("write");
		}
		d.failed = fault_.kind == Fault::ErrorFlag && done_ == fault_.job;
		in.done = out.done = true;
		eventfd_write(fd, 1);
		done_++;
	}

	void check(const Job &job, const Controls &got)
	{
		if (job.name.substr(0, 3) == "bps") {
			const bool merged = job.name == "bps merged";
			const Bps &want = merged ? case_.merged : case_.raws;
			uint32_t mask, off;
			memcpy(&mask, got.at(kBps).data(), 4);
			memcpy(&off, got.at(kBps + 17).data(), 4);
			/*
			 * Every block for a raw, the shading only with a calibration; the
			 * noise reduction alone for the merged picture
			 */
			const uint32_t every = 0x7fff & ~kHnr;
			/* Below this gain the tuning has no noise filter in the green balance. */
			const uint32_t noise = case_.shot.gain < 2.4 ? camssbps::kGicNoiseOff : 0;
			if (off != (merged ? 0 : kHnr | noise) ||
			    (merged ? mask != kHnr : (mask | 1U << kLscBlock) != every) ||
			    (want.mask & ~mask) || got.size() != 2U + __builtin_popcount(mask))
				bad(job.name + ": blocks");
			for (unsigned int i = 0; i < std::size(kBlocks); i++)
				if (mask >> i & 1 && i != kLscBlock &&
				    (got.at(kBps + 1 + i).size() != kBlocks[i][1] ||
				     memcmp(got.at(kBps + 1 + i).data(), &want.params[kBlocks[i][0]],
					    kBlocks[i][1])))
					bad(job.name + ": block " + std::to_string(i + 1) + " differs");
			return;
		}
		const auto it = case_.ipe.find(job.name);
		if (it == case_.ipe.end()) {
			if (!got.empty())
				bad(job.name + ": controls");
			return;
		}
		for (const auto &[id, want] : it->second)
			if (!got.count(id) || got.at(id) != want)
				bad(job.name + ": control " + std::to_string(id - kIpeStages) + " differs");
		if (got.size() != it->second.size())
			bad(job.name + ": more controls");
	}

	const Case &case_;
	const std::vector<Job> &jobs_;
	const Fault fault_;
	std::map<int, Device> devices_;
	std::map<ino_t, std::string> content_;
	unsigned int done_ = 0;
	size_t memory_ = 0;
	std::ostream *dump_ = nullptr;
	std::vector<Controls> sent_;
};

unsigned int openFiles()
{
	DIR *dir = opendir("/proc/self/fd");
	unsigned int n = 0;
	while (readdir(dir))
		n++;
	closedir(dir);
	return n;
}

struct Test {
	Mfnr mfnr;
	Mock *mock = nullptr;
	std::string begin;
	const Case *current = nullptr;
	unsigned int aligned = 0;
	bool noAlign = false;
	std::optional<camssmf::Replay> replay;

	Test()
		: mfnr([this](int first, int next, Mfnr::Warp *warp, std::string *error) {
			       return align(first, next, warp, error);
		       },
		       [this](const std::string &node) { return mock->open(node); },
		       [this](int fd, unsigned long request, void *arg) {
			       auto node = [this](int f, unsigned long r, void *a) { return mock->ioctl(f, r, a); };
			       return replay ? (*replay)(node, fd, request, arg) : node(fd, request, arg);
		       })
	{
	}

	bool align(int first, int next, Mfnr::Warp *warp, std::string *error)
	{
		char a[8] = {}, b[8] = {};
		if (pread(first, a, 6, 0) != 6 || pread(next, b, 6, 0) != 6 || strcmp(a, "f0.reg") ||
		    b != "f" + std::to_string(aligned + 1) + ".reg")
			bad(std::string("aligned ") + a + " and " + b);
		if (noAlign) {
			*error = "no alignment";
			return false;
		}
		*warp = current->warps[aligned++];
		return true;
	}

	/* One photo; the error text or nothing */
	std::string photo(const Case &c, Mock &m, bool withoutAlign = false)
	{
		mock = &m;
		current = &c;
		aligned = 0;
		noAlign = withoutAlign;
		std::vector<uint8_t> y(kLuma), uv(kLuma / 2);
		std::string error, tooMany;
		bool ok = mfnr.begin(c.frames, c.shot, &error);
		for (unsigned int i = 0; ok && i < c.frames; i++) {
			const std::string raw = "f" + std::to_string(i) + ".raw";
			memcpy(mfnr.input(), raw.data(), raw.size());
			if (mfnr.merged())
				bad("merged too early");
			ok = mfnr.add(&error);
		}
		if (ok && (!mfnr.merged() || mfnr.add(&tooMany)))
			bad("not merged");
		ok = ok && mfnr.finish(y.data(), uv.data(), &error);
		if (ok && (memcmp(y.data(), "out.yuv", 7) || memcmp(&uv[kLuma / 2 - 3], "end", 3)))
			bad("not the photo");
		mfnr.close();
		m.close();
		if (ok != error.empty())
			bad("error text: " + error);
		return error;
	}
};

/*
 * a52q-mfnr-replay's part between runner and nodes: a photo with the settings
 * of \a other has to go out with the controls of \a c, and to leave all
 * pictures but the compressed ones.
 */
void replay(Test &test, const Case &c, const Case &other, const std::vector<Job> &jobs)
{
	Mock first(c, jobs, {});
	std::string error = test.photo(c, first);
	char base[] = "/tmp/camss-photo-XXXXXX";
	if (!error.empty() || !mkdtemp(base))
		bad("replay: " + error);
	const std::filesystem::path dir(base), out(dir / "out");
	std::filesystem::create_directory(out);
	unsigned int files = 0;
	for (const Mock::Controls &controls : first.controls()) {
		std::ofstream f(dir / (std::to_string(files++) + ".ctl"));
		for (const auto &[id, data] : controls) {
			const uint32_t head[2] = { id, static_cast<uint32_t>(data.size()) };
			f.write(reinterpret_cast<const char *>(head), sizeof(head));
			f.write(reinterpret_cast<const char *>(data.data()), data.size());
		}
	}

	Case mixed = c;
	mixed.shot = other.shot;
	auto run = [&](bool alone, Fault fault) {
		Mock mock(c, jobs, fault);
		test.replay.emplace(dir, out, alone);
		std::string text;
		try {
			text = test.photo(mixed, mock);
		} catch (const std::exception &e) {
			text = e.what();
		}
		test.mfnr.close();
		mock.close();
		test.replay.reset();
		return text;
	};

	if (error = run(false, {}); !error.empty())
		bad("replay: " + error);
	for (unsigned int j = 0; j < jobs.size(); j++) {
		const unsigned int planes = jobs[j].name == "final" ? 1 : jobs[j].out.size();
		for (unsigned int i = 0; i < planes; i++) {
			const std::filesystem::path name = out / (std::to_string(j) + "-" + std::to_string(i));
			std::string have(jobs[j].out[i].size(), 0);
			std::ifstream f(name);
			const bool compressed = !i && planes == 2 && jobs[j].name.substr(0, 5) != "scale";
			if (f.read(have.data(), have.size()) ? compressed || have != jobs[j].out[i] : !compressed)
				bad("replay: picture " + name.string() + " of " + jobs[j].name);
		}
	}

	/* A failed job ends the photo, but not when every job runs by itself. */
	const Fault fault{ Fault::ErrorFlag, 4 };
	if (run(false, fault).empty() || !run(true, fault).empty())
		bad("replay: a failed job");
	/* Then a job gets the picture of the file, not what the one before wrote. */
	std::ofstream(dir / "3-4") << "f9.reg";
	if (error = run(true, {}); error != "aligned f0.reg and f9.reg")
		bad("replay: not the picture of the file: " + error);
	std::filesystem::remove(dir / "3-4");
	/* One file short */
	std::filesystem::remove(dir / (std::to_string(files - 1) + ".ctl"));
	if (run(false, {}).empty())
		bad("replay: controls out of nothing");
	std::filesystem::remove_all(dir);
}

int compare(const std::string &dir)
{
	Reader shots(dir + "/shots.bin"), golden(dir + "/golden.bin");
	const Jobs jobs = readJobs(dir + "/jobs.txt");
	Test test;
	std::string error;

	if (test.mfnr.load("/nonexistent/mf", {}, &error) || error.empty())
		bad("loaded nothing");
	/* Any calibration will do: the shading is not compared. */
	std::vector<uint8_t> lsc;
	if (const char *path = getenv("CAMSS_PHOTO_TEST_LSC"))
		lsc = Reader(path).data();
	if (!test.mfnr.load(dir + "/mf", lsc, &error))
		bad(error);

	std::ofstream dump;
	if (const char *path = getenv("CAMSS_PHOTO_DUMP"))
		dump.open(path);

	const unsigned int files = openFiles();
	std::vector<Case> cases;
	unsigned int n = 0;
	for (; !shots.done(); n++) {
		Case c = next(shots, golden);
		c.shot.lsc.assign(884, 1024);
		Mock mock(c, jobs.at(c.frames), {});
		if (dump.is_open()) {
			dump << "photo\n";
			mock.dump(&dump);
		}
		error = test.photo(c, mock);
		if (!error.empty() || mock.done() != jobs.at(c.frames).size())
			bad("photo " + std::to_string(n) + ": " + error);
		if (!n)
			std::cout << "buffers of a photo: " << mock.memory() / 1000000 << " MB\n";
		if (mock.memory() > Mfnr::kMemory * 1000000UL)
			bad("more memory than announced");
		if (cases.size() < 8)
			cases.push_back(std::move(c));
	}
	if (!n || !golden.done())
		bad("test data");

	/* Every job can fail in three ways; after each the next photo works. */
	const Case &c = cases[0];
	const std::vector<Job> &list = jobs.at(c.frames);
	std::vector<Fault> faults{ { Fault::NoNode }, { Fault::Refuse }, { Fault::Layout }, { Fault::Align },
				   { Fault::Hang, 0 }, { Fault::Hang, 4 } };
	for (unsigned int i = 0; i < list.size(); i++) {
		faults.push_back({ Fault::ErrorFlag, i });
		if (list[i].name.substr(0, 5) != "scale")
			faults.push_back({ Fault::Controls, i });
	}
	for (const Fault &fault : faults) {
		Mock broken(c, list, fault), good(c, list, {});
		error = test.photo(c, broken, fault.kind == Fault::Align);
		if (error.empty())
			bad("no error from fault " + std::to_string(fault.kind));
		std::cout << "fault " << fault.kind << " at " << fault.job << ": " << error << "\n";
		if (std::string second = test.photo(c, good); !second.empty())
			bad("after a fault: " + second);
	}

	/* What the generators do not cover */
	for (unsigned int i = 0; i < 4; i++) {
		Case no = c;
		Mock mock(no, list, {});
		(i == 0 ? no.shot.gain : i == 1 ? no.shot.lux : no.shot.cct) = 1;
		no.frames = i == 2 ? 2 : i == 3 ? 6 : 3;
		if (test.photo(no, mock).empty() || mock.done())
			bad("took case " + std::to_string(i));
	}
	for (const Case &other : cases)
		if (cases.size() > 1 && &other != &c && other.shot.gain != c.shot.gain) {
			replay(test, c, other, list);
			std::cout << "replay\n";
			break;
		}
	if (openFiles() != files)
		bad("files left open");

	std::cout << n << " photos, " << faults.size() << " faults\n";
	return EXIT_SUCCESS;
}

} /* namespace */

int main()
{
	const char *dir = getenv("CAMSS_PHOTO_TEST_DATA");
	if (!dir)
		return 77;
	try {
		return compare(dir);
	} catch (const std::exception &e) {
		std::cerr << e.what() << "\n";
		return EXIT_FAILURE;
	}
}
