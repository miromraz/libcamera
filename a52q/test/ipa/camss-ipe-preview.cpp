/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * The pipeline's IPE preview path (camss_ipe_preview.h) against fake
 * qcom-icp-ipe-video and qcom-lrme nodes: formats, pairing, timestamps, DS
 * slicing, TAR/REF order, overlap of the two nodes, errors. With CAMSS_IPE_TEST_DATA (tuning.tree,
 * frames.bin, golden.bin, in.raw: the s3a5 IFE outputs and LRME vectors), the
 * submitted programs are compared with stock and with the generator.
 */

#include <array>
#include <errno.h>
#include <fstream>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

#include <linux/dma-buf.h>
#include <linux/videodev2.h>

#include "camss_ipe_preview.h"
#include "test.h"

using namespace libcamera;
using namespace libcamera::camssipe;

namespace {

constexpr uint32_t kCid = 0x00980900 + 0x1300;
constexpr uint32_t kStages = kCid, kTfReset = kCid + 15, kIca2 = kCid + 25;
constexpr size_t kInNv12 = Preview::kNv12Size, kDs4 = Preview::kDs4Size, kDs16 = Preview::kDs16Size;

UniqueFD memFd(size_t size)
{
	UniqueFD fd(memfd_create("ipe", MFD_CLOEXEC));
	if (!fd.isValid() || ftruncate(fd.get(), size))
		throw std::runtime_error("memfd");
	return fd;
}

struct Map {
	uint8_t *data;
	size_t size;
	Map(int fd, size_t n)
		: size(n)
	{
		data = static_cast<uint8_t *>(mmap(nullptr, n, PROT_READ | PROT_WRITE, MAP_SHARED,
						   fd, 0));
		if (data == MAP_FAILED)
			throw std::runtime_error("mmap");
	}
	~Map() { munmap(data, size); }
};

/*
 * The qcom-lrme node: it keeps the DS4 pair of each job and answers with what
 * \a estimate returns for it (empty: the job fails).
 */
struct FakeLrme {
	using Estimate = std::function<std::vector<uint8_t>(const std::vector<uint8_t> &tar,
							     const std::vector<uint8_t> &ref)>;
	UniqueFD node = memFd(Preview::kVectorSize);
	Map vectors{ node.get(), Preview::kVectorSize };
	Estimate estimate;
	std::vector<uint8_t> tar, ref;
	bool capQueued = false, outQueued = false, failed = false, hold = false;
	unsigned int jobs = 0;
	int streaming = 0;

	int operator()(unsigned long request, void *arg)
	{
		switch (request) {
		case VIDIOC_G_FMT: {
			auto *f = static_cast<v4l2_format *>(arg);
			v4l2_pix_format_mplane &pix = f->fmt.pix_mp;
			const bool out = f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
			pix.num_planes = out ? 2 : 1;
			pix.plane_fmt[0].sizeimage = out ? kDs4 : Preview::kVectorSize;
			pix.plane_fmt[1].sizeimage = out ? kDs4 : 0;
			return 0;
		}
		case VIDIOC_REQBUFS:
			return 0;
		case VIDIOC_QUERYBUF:
			static_cast<v4l2_buffer *>(arg)->m.planes[0].m.mem_offset = 0;
			return 0;
		case VIDIOC_STREAMON:
			streaming++;
			return 0;
		case VIDIOC_STREAMOFF:
			streaming--;
			capQueued = outQueued = false;
			return 0;
		case VIDIOC_QBUF: {
			auto *b = static_cast<v4l2_buffer *>(arg);
			if (b->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
				capQueued = b->memory == V4L2_MEMORY_MMAP && !b->index;
				return capQueued ? 0 : -1;
			}
			if (b->memory != V4L2_MEMORY_DMABUF || b->length != 2 || b->index > 2 ||
			    !capQueued || outQueued)
				return -1;
			for (unsigned int i = 0; i < 2; i++) {
				if (b->m.planes[i].bytesused != kDs4)
					return -1;
				Map in(b->m.planes[i].m.fd, kDs4);
				(i ? ref : tar).assign(in.data, in.data + kDs4);
			}
			outQueued = true;
			jobs++;
			return 0;
		}
		case VIDIOC_DQBUF: {
			auto *b = static_cast<v4l2_buffer *>(arg);
			const bool cap = b->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
			bool &queued = cap ? capQueued : outQueued;
			if (!queued || hold) {
				errno = EAGAIN;
				return -1;
			}
			queued = false;
			if (cap) {
				const std::vector<uint8_t> v = estimate(tar, ref);
				failed = v.size() != Preview::kVectorSize;
				if (!failed)
					memcpy(vectors.data, v.data(), v.size());
				b->flags = failed ? V4L2_BUF_FLAG_ERROR : 0;
			}
			return 0;
		}
		}
		return -1;
	}
};

/* One job of the node, as the kernel would snapshot it at run time. */
struct Submitted {
	Video::Controls controls;
	bool tfReset = false;
	std::vector<uint8_t> in;	/* the 3 input planes */
	uint64_t timestamp = 0;
	int outFd = -1;
};

struct FakeNode {
	std::vector<Submitted> jobs;
	Submitted next;
	bool capQueued = false, outQueued = false, fail = false, refuse = false, hold = false;
	int streaming = 0;
	int syncDepth = 0;
	/* LRME jobs started during an IPE job */
	unsigned int overlaps = 0;

	FakeLrme lrme;
	int lrmeFd = lrme.node.get();

	int operator()(int fd, unsigned long request, void *arg)
	{
		if (fd == lrmeFd) {
			overlaps += request == VIDIOC_QBUF && lrme.capQueued && outQueued;
			return lrme(request, arg);
		}

		switch (request) {
		case VIDIOC_G_FMT: {
			auto *f = static_cast<v4l2_format *>(arg);
			v4l2_pix_format_mplane &pix = f->fmt.pix_mp;
			pix.width = 1440;
			if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
				pix.height = 1080;
				pix.num_planes = 3;
				pix.plane_fmt[0].bytesperline = 1440;
				pix.plane_fmt[0].sizeimage = kInNv12;
				pix.plane_fmt[1].sizeimage = kDs4;
				pix.plane_fmt[2].sizeimage = kDs16;
			} else {
				pix.height = 1088;
				pix.num_planes = 1;
				pix.plane_fmt[0].bytesperline = 1536;
				pix.plane_fmt[0].sizeimage = Preview::kOutSize;
			}
			return 0;
		}
		case VIDIOC_REQBUFS:
			return 0;
		case VIDIOC_STREAMON:
			streaming++;
			return 0;
		case VIDIOC_STREAMOFF:
			streaming--;
			capQueued = outQueued = false;
			return 0;
		case VIDIOC_S_EXT_CTRLS: {
			auto *set = static_cast<v4l2_ext_controls *>(arg);
			if (refuse) {
				errno = ERANGE;
				return -1;
			}
			next = {};
			for (unsigned int i = 0; i < set->count; i++) {
				const v4l2_ext_control &c = set->controls[i];
				if (c.id == kTfReset) {
					next.tfReset = true;
					continue;
				}
				const uint8_t *p = c.id == kStages
							   ? reinterpret_cast<const uint8_t *>(&c.value)
							   : static_cast<const uint8_t *>(c.ptr);
				const size_t n = c.id == kStages ? 4 : c.size;
				next.controls[c.id] = { p, p + n };
			}
			return 0;
		}
		case VIDIOC_QBUF: {
			auto *b = static_cast<v4l2_buffer *>(arg);
			if (b->memory != V4L2_MEMORY_DMABUF || b->index >= Preview::kSlots)
				return -1;
			if (b->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
				if (b->length != 1 || b->m.planes[0].length != Preview::kOutSize)
					return -1;
				next.outFd = b->m.planes[0].m.fd;
				capQueued = true;
				return 0;
			}
			if (b->length != 3 || !capQueued || syncDepth)
				return -1;
			for (unsigned int i = 0; i < 3; i++) {
				const size_t n = b->m.planes[i].bytesused;
				/* __verify_length() of videobuf2-v4l2.c */
				if (!n || n > b->m.planes[i].length)
					return -1;
				Map in(b->m.planes[i].m.fd, n);
				next.in.insert(next.in.end(), in.data, in.data + n);
			}
			next.timestamp = b->timestamp.tv_sec * 1000000000ULL +
					 b->timestamp.tv_usec * 1000ULL;
			jobs.push_back(std::move(next));
			outQueued = true;
			return 0;
		}
		case VIDIOC_DQBUF: {
			auto *b = static_cast<v4l2_buffer *>(arg);
			const bool cap = b->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
			bool &queued = cap ? capQueued : outQueued;
			if (!queued || hold) {
				errno = EAGAIN;
				return -1;
			}
			queued = false;
			b->flags = fail ? V4L2_BUF_FLAG_ERROR : 0;
			return 0;
		}
		case DMA_BUF_IOCTL_SYNC:
			syncDepth += static_cast<dma_buf_sync *>(arg)->flags & DMA_BUF_SYNC_END ? -1 : 1;
			return 0;
		}
		return -1;
	}
};

struct Reader {
	explicit Reader(const std::string &path)
	{
		std::ifstream f(path, std::ios::binary);
		data_.assign(std::istreambuf_iterator<char>(f), {});
		if (data_.empty())
			throw std::runtime_error("cannot read " + path);
	}
	const uint8_t *take(size_t n)
	{
		if (at_ + n > data_.size())
			throw std::runtime_error("short test data");
		at_ += n;
		return data_.data() + at_ - n;
	}
	template<typename T>
	T get()
	{
		T v;
		memcpy(&v, take(sizeof(v)), sizeof(v));
		return v;
	}
	bool done() const { return at_ == data_.size(); }
	std::vector<uint8_t> data_;
	size_t at_ = 0;
};

/* One recorded request: its IFE output, 3A values, vectors and stock program */
struct Request {
	Video::Frame frame;
	std::vector<uint8_t> vectors, ife;
	Video::Controls stock;
};

/* An IFE buffer of the pipeline: a DMA-BUF and its mapping */
struct Ife {
	UniqueFD fd = memFd(Preview::kIfeSize);
	Map map{ fd.get(), Preview::kIfeSize };

	void fill(const std::vector<uint8_t> &planes)
	{
		memcpy(map.data, planes.data(), kInNv12);
		memcpy(map.data + Preview::kDs4Offset, planes.data() + kInNv12, kDs4);
		memcpy(map.data + Preview::kDs16Offset, planes.data() + kInNv12 + kDs4, kDs16);
	}
};

} /* namespace */

class CamssIpePreviewTest : public Test
{
protected:
	int run()
	{
		/* IFE layout of titan170_ds=1 at 1440x1080, camss-vfe-17x.c */
		static_assert(Preview::kDs4Offset == 2334720 && Preview::kDs16Offset == 2543616 &&
			      Preview::kIfeSize == 2557440);

		const auto d = Preview::exposures(10, 2.0f, 2.5f, 1.5f);
		if (d[0].gain != 2.0f || d[1].gain != 3.0f || d[2].gain != 2.5f ||
		    d[1].sensitivity != 1.5f || d[2].time != 10)
			return TestFail;

		const char *dir = std::getenv("CAMSS_IPE_TEST_DATA");
		if (!dir)
			return TestSkip;
		try {
			load(dir);
			/* As recorded: the motion vectors and 3A of stock. */
			if (replay(Mode::Recorded) || replay(Mode::Derived) ||
			    replay(Mode::NoMotion) || errors() || motionErrors() || overlap())
				return TestFail;
		} catch (const std::exception &e) {
			std::cerr << e.what() << std::endl;
			return TestFail;
		}
		return TestPass;
	}

private:
	enum class Mode { Recorded, Derived, NoMotion };

	void load(const std::string &dir)
	{
		tuning_ = Reader(dir + "/tuning.tree").data_;
		Reader frames(dir + "/frames.bin"), golden(dir + "/golden.bin"), in(dir + "/in.raw");

		while (!frames.done()) {
			Request r;
			r.frame.id = frames.get<uint32_t>();
			r.frame.lux = frames.get<float>();
			r.frame.cct = frames.get<uint32_t>();
			for (Video::Exposure &x : r.frame.exposures) {
				x.time = frames.get<uint64_t>();
				x.gain = frames.get<float>();
				x.sensitivity = frames.get<float>();
			}
			const uint32_t size = frames.get<uint32_t>();
			const uint8_t *v = frames.take(size);
			r.vectors.assign(v, v + size);
			const uint8_t *p = in.take(kInNv12 + kDs4 + kDs16);
			r.ife.assign(p, p + kInNv12 + kDs4 + kDs16);
			const uint32_t total = golden.get<uint32_t>();
			for (size_t at = 0; at < total;) {
				const uint32_t id = golden.get<uint32_t>();
				const uint32_t n = golden.get<uint32_t>();
				const uint8_t *d = golden.take(n);
				r.stock[id] = { d, d + n };
				at += 8 + n;
			}
			requests_.push_back(std::move(r));
		}
		if (!golden.done() || !in.done() || requests_.empty())
			throw std::runtime_error("test data do not match");
	}

	/*
	 * The IFE runs ahead of the IPE: up to 4 frames are queued before the
	 * node finishes one, and the nodes finish in any order.
	 */
	int replay(Mode mode)
	{
		FakeNode node;
		std::vector<std::pair<uintptr_t, bool>> done;
		Preview preview([&](void *c, bool ok) { done.emplace_back(reinterpret_cast<uintptr_t>(c), ok); },
				memFd, [&](int fd, unsigned long r, void *a) { return node(fd, r, a); });
		const bool motion = mode != Mode::NoMotion;
		const size_t n = requests_.size();
		auto ds4 = [&](size_t i) {
			const uint8_t *p = requests_[i].ife.data() + kInNv12;
			return std::vector<uint8_t>(p, p + kDs4);
		};
		/* Job k is request k + 2's: TAR its DS4, REF the one before. */
		unsigned int badPairs = 0;
		node.lrme.estimate = [&](const std::vector<uint8_t> &tar,
					 const std::vector<uint8_t> &ref) {
			const size_t i = node.lrme.jobs;
			if (i >= n || tar != ds4(i) || ref != ds4(i - 1)) {
				badPairs++;
				return std::vector<uint8_t>();
			}
			return requests_[i].vectors;
		};
		std::string error;
		UniqueFD lrme;
		if (motion)
			lrme = UniqueFD(dup(node.lrmeFd));
		if (motion)
			node.lrmeFd = lrme.get();
		if (!preview.open(memFd(1), std::move(lrme), tuning_, &error)) {
			std::cerr << error << std::endl;
			return 1;
		}

		std::array<Ife, 6> ife;
		std::array<UniqueFD, 4> out{ memFd(1), memFd(1), memFd(1), memFd(1) };
		Video generator(tuning_);
		std::vector<Video::Controls> expected;
		unsigned int random = 1;
		auto step = [&]() {
			random = random * 1103515245 + 12345;
			node.hold = random >> 16 & 1;
			node.lrme.hold = random >> 17 & 1;
			preview.process();
		};

		for (size_t i = 0; i < n; i++) {
			const Request &r = requests_[i];
			Ife &buffer = ife[i % ife.size()];
			buffer.fill(r.ife);

			Preview::Job job;
			job.cookie = reinterpret_cast<void *>(i);
			job.ifeFd = buffer.fd.get();
			job.ife = { buffer.map.data, buffer.map.size };
			job.outFd = out[i % out.size()].get();
			job.timestamp = 5000000000ULL + i * 33333000;
			job.lux = r.frame.lux;
			job.cct = r.frame.cct;
			job.exposures = r.frame.exposures;
			if (mode == Mode::Derived)
				job.exposures = Preview::exposures(
					r.frame.exposures[2].time, r.frame.exposures[0].gain,
					r.frame.exposures[2].gain,
					r.frame.exposures[1].sensitivity / r.frame.exposures[0].sensitivity);
			Video::Frame f = r.frame;
			f.exposures = job.exposures;
			f.vectors = motion && i ? r.vectors.data() : nullptr;
			expected.push_back(generator.controls(f));

			preview.queue(std::move(job));
			while (preview.busy() && i >= done.size() + 3)
				step();
		}
		while (preview.busy())
			step();
		preview.close();

		if (done.size() != n || node.jobs.size() != n || node.streaming ||
		    node.lrme.streaming || node.lrme.jobs != (motion ? n - 1 : 0))
			return fail("job count");
		if (badPairs)
			return fail("TAR/REF pairing");
		if (motion && node.overlaps < n / 2)
			return fail("no overlap");

		unsigned int stock = 0, gen = 0;
		for (size_t i = 0; i < n; i++) {
			const Submitted &s = node.jobs[i];
			if (done[i] != std::make_pair(uintptr_t(i), true) ||
			    s.outFd != out[i % out.size()].get() ||
			    s.timestamp != 5000000000ULL + i * 33333000 || s.in != requests_[i].ife)
				return fail("pairing of frame " + std::to_string(i + 1));
			if (s.tfReset != (!motion || !i))
				return fail("TF reset of frame " + std::to_string(i + 1));
			gen += s.controls == expected[i];
			stock += s.controls == requests_[i].stock;
			if (mode == Mode::NoMotion) {
				const auto lut = ica2Lut({ 1, 0, 0, 0, 1, 0, 0, 0, 1 });
				if (memcmp(s.controls.at(kIca2).data(), lut.data(), sizeof(lut)))
					return fail("ICA2 not identity");
			}
		}
		static const char *const names[] = { "recorded", "derived exposures", "no motion" };
		std::cout << names[static_cast<int>(mode)] << ": " << n << " frames, " << gen
			  << " equal the generator, " << stock << " equal stock" << std::endl;
		if (gen != n || (mode != Mode::NoMotion && stock != n))
			return fail("programs differ");
		return 0;
	}

	/* Failed frames, refused controls, node errors and close(), all in order */
	int errors()
	{
		FakeNode node;
		std::vector<std::pair<uintptr_t, bool>> done;
		Preview preview([&](void *c, bool ok) { done.emplace_back(reinterpret_cast<uintptr_t>(c), ok); },
				memFd, [&](int fd, unsigned long r, void *a) { return node(fd, r, a); });
		std::string error;
		if (!preview.open(memFd(1), {}, tuning_, &error))
			return fail(error);

		Ife buffer;
		buffer.fill(requests_[0].ife);
		UniqueFD out = memFd(1);
		auto job = [&](uintptr_t id, bool failed = false) {
			Preview::Job j;
			j.cookie = reinterpret_cast<void *>(id);
			j.failed = failed;
			j.ifeFd = buffer.fd.get();
			j.ife = { buffer.map.data, buffer.map.size };
			j.outFd = out.get();
			j.lux = requests_[0].frame.lux;
			j.cct = requests_[0].frame.cct;
			j.exposures = requests_[0].frame.exposures;
			return j;
		};

		/* A failed IFE frame waits for the one before it. */
		preview.queue(job(1));
		preview.queue(job(2, true));
		if (!done.empty())
			return fail("completed out of order");
		node.fail = true;
		preview.process();
		node.fail = false;
		node.refuse = true;
		preview.queue(job(3));
		node.refuse = false;
		preview.queue(job(4));
		preview.queue(job(5));
		preview.close();

		const std::vector<std::pair<uintptr_t, bool>> want = {
			{ 1, false }, { 2, false }, { 3, false }, { 4, false }, { 5, false },
		};
		if (done != want || node.streaming || preview.isOpen())
			return fail("error handling");
		return 0;
	}

	/*
	 * A failed LRME job drops the reference for that frame only; a failed
	 * IPE job means the next frame has none. A failed IFE frame keeps it.
	 */
	int motionErrors()
	{
		FakeNode node;
		unsigned int done = 0;
		bool lrmeFails = false;
		Preview preview([&](void *, bool) { done++; }, memFd,
				[&](int fd, unsigned long r, void *a) { return node(fd, r, a); });
		node.lrme.estimate = [&](const std::vector<uint8_t> &, const std::vector<uint8_t> &) {
			return lrmeFails ? std::vector<uint8_t>() : requests_[1].vectors;
		};
		std::string error;
		UniqueFD lrme(dup(node.lrmeFd));
		node.lrmeFd = lrme.get();
		if (!preview.open(memFd(1), std::move(lrme), tuning_, &error))
			return fail(error);

		Ife buffer;
		buffer.fill(requests_[0].ife);
		UniqueFD out = memFd(1);
		auto run = [&](bool ifeFailed = false) {
			Preview::Job j;
			j.failed = ifeFailed;
			j.ifeFd = buffer.fd.get();
			j.ife = { buffer.map.data, buffer.map.size };
			j.outFd = out.get();
			j.lux = requests_[0].frame.lux;
			j.cct = requests_[0].frame.cct;
			j.exposures = requests_[0].frame.exposures;
			preview.queue(std::move(j));
			while (preview.busy())
				preview.process();
		};

		run();			/* 1: no reference yet */
		run();			/* 2: LRME */
		lrmeFails = true;
		run();			/* 3: LRME fails */
		lrmeFails = false;
		run();			/* 4: LRME against frame 3 */
		run(true);		/* 5: IFE failed */
		run();			/* 6: LRME */
		node.fail = true;
		run();			/* 7: LRME, IPE fails */
		node.fail = false;
		run();			/* 8: no reference */
		run();			/* 9: LRME */
		preview.close();

		std::vector<bool> reset;
		for (const Submitted &s : node.jobs)
			reset.push_back(s.tfReset);
		const std::vector<bool> want = { true, false, true, false, false, false, true, false };
		if (done != 9 || reset != want || node.lrme.jobs != 6 || node.lrme.streaming)
			return fail("motion error handling");
		return 0;
	}

	/*
	 * LRME of the next frames runs during a long IPE job, as far as the DS
	 * planes go; if that job then fails, only its successor loses its
	 * vectors. A close() with both nodes busy fails all jobs in order.
	 */
	int overlap()
	{
		FakeNode node;
		std::vector<std::pair<uintptr_t, bool>> done;
		Preview preview([&](void *c, bool ok) { done.emplace_back(reinterpret_cast<uintptr_t>(c), ok); },
				memFd, [&](int fd, unsigned long r, void *a) { return node(fd, r, a); });
		node.lrme.estimate = [&](const std::vector<uint8_t> &, const std::vector<uint8_t> &) {
			return requests_[1].vectors;
		};
		std::string error;
		UniqueFD lrme(dup(node.lrmeFd));
		node.lrmeFd = lrme.get();
		if (!preview.open(memFd(1), std::move(lrme), tuning_, &error))
			return fail(error);

		Ife buffer;
		buffer.fill(requests_[0].ife);
		UniqueFD out = memFd(1);
		auto queue = [&](uintptr_t id) {
			Preview::Job j;
			j.cookie = reinterpret_cast<void *>(id);
			j.ifeFd = buffer.fd.get();
			j.ife = { buffer.map.data, buffer.map.size };
			j.outFd = out.get();
			j.lux = requests_[0].frame.lux;
			j.cct = requests_[0].frame.cct;
			j.exposures = requests_[0].frame.exposures;
			preview.queue(std::move(j));
		};

		node.hold = node.lrme.hold = true;
		for (uintptr_t id = 1; id <= 5; id++)
			queue(id);
		if (!preview.ipeBusy() || !preview.motionBusy() || node.lrme.jobs != 1)
			return fail("overlap: frame 2 not in LRME");
		node.lrme.hold = false;
		preview.process();
		preview.process();
		preview.process();
		/* 2 and 3 are matched; 4 waits for the planes of 1. */
		if (!preview.ipeBusy() || preview.motionBusy() || node.lrme.jobs != 2 || !done.empty())
			return fail("overlap: LRME waits for the IPE");
		node.fail = true;
		node.hold = false;
		node.lrme.hold = true;
		preview.process();	/* 1 fails, 2 starts, LRME of 4 starts */
		node.fail = false;
		preview.process();	/* 2 done, 3 starts */
		if (!preview.ipeBusy() || !preview.motionBusy() || node.lrme.jobs != 3)
			return fail("overlap: order");
		preview.close();

		const std::vector<std::pair<uintptr_t, bool>> want = {
			{ 1, false }, { 2, true }, { 3, false }, { 4, false }, { 5, false },
		};
		if (done != want || node.jobs.size() != 3 || !node.jobs[0].tfReset ||
		    !node.jobs[1].tfReset || node.jobs[2].tfReset || node.streaming ||
		    node.lrme.streaming)
			return fail("overlap: completion");
		return 0;
	}

	int fail(const std::string &what)
	{
		std::cerr << what << std::endl;
		return 1;
	}

	std::vector<uint8_t> tuning_;
	std::vector<Request> requests_;
};

TEST_REGISTER(CamssIpePreviewTest)
