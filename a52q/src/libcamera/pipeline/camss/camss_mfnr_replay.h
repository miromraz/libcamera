/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Between Mfnr and the nodes: send the controls of files in place of its own
 * and save every picture the jobs write. So a recorded photo can be repeated
 * and compared stage by stage.
 */
#pragma once

#include <chrono>
#include <errno.h>
#include <fstream>
#include <iostream>
#include <iterator>
#include <map>
#include <stdint.h>
#include <string.h>
#include <string>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <utility>
#include <vector>

#include <linux/videodev2.h>

namespace camssmf {

class Replay
{
public:
	/*
	 * \a dir/N.ctl: what the N-th job that has controls gets, as records of
	 * number, size and data. \a out/J-P: plane P of what job J wrote.
	 *
	 * With \a alone the next jobs do not read that but the recorded picture
	 * \a dir/J-P where there is one, and a job that failed does not end the
	 * photo: one run judges every job by itself.
	 */
	Replay(std::string dir, std::string out, bool alone = false)
		: dir_(std::move(dir)), out_(std::move(out)), alone_(alone) {}

	/* \a ioctl as Mfnr::Ioctl */
	template<typename Ioctl>
	int operator()(const Ioctl &ioctl, int fd, unsigned long request, void *arg)
	{
		if (request == VIDIOC_S_EXT_CTRLS && !replace(static_cast<v4l2_ext_controls *>(arg))) {
			errno = EINVAL;
			return -1;
		}
		if (int ret = ioctl(fd, request, arg))
			return ret;

		Capture &c = captures_[fd];
		if (request == VIDIOC_S_FMT) {
			const auto *f = static_cast<const v4l2_format *>(arg);
			if (f->type == kCapture)
				c = { f->fmt.pix_mp, {}, {} };
		} else if (request == VIDIOC_EXPBUF) {
			const auto *e = static_cast<const v4l2_exportbuffer *>(arg);
			if (e->type == kCapture)
				c.buffers[e->index].push_back(e->fd);
		} else if (request == VIDIOC_QBUF) {
			const auto *b = static_cast<const v4l2_buffer *>(arg);
			c.start = std::chrono::steady_clock::now();
			if (b->type == kCapture && b->memory == V4L2_MEMORY_DMABUF) {
				c.buffers[b->index].clear();
				for (unsigned int i = 0; i < b->length; i++)
					c.buffers[b->index].push_back(b->m.planes[i].m.fd);
			}
		} else if (request == VIDIOC_DQBUF) {
			auto *b = static_cast<v4l2_buffer *>(arg);
			if (alone_ && b->flags & V4L2_BUF_FLAG_ERROR) {
				b->flags &= ~V4L2_BUF_FLAG_ERROR;
				std::cout << "job " << jobs_ << " failed" << std::endl;
			}
			if (b->type == kCapture && !save(c, b->index))
				return -1;
		}
		return 0;
	}

private:
	static constexpr uint32_t kCapture = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;

	struct Capture {
		v4l2_pix_format_mplane format;
		std::map<unsigned int, std::vector<int>> buffers;
		std::chrono::steady_clock::time_point start;
	};

	bool replace(v4l2_ext_controls *set)
	{
		const std::string path = dir_ + "/" + std::to_string(sent_++) + ".ctl";
		std::ifstream f(path, std::ios::binary);
		std::map<uint32_t, std::vector<char>> records;
		for (uint32_t head[2]; f.read(reinterpret_cast<char *>(head), sizeof(head));) {
			std::vector<char> &data = records[head[0]];
			data.resize(head[1]);
			f.read(data.data(), data.size());
		}
		bool ok = records.size() == set->count;
		for (unsigned int i = 0; ok && i < set->count; i++) {
			v4l2_ext_control &c = set->controls[i];
			const std::vector<char> &data = records[c.id];
			ok = data.size() == (c.size ? c.size : sizeof(c.value));
			if (ok)
				memcpy(c.size ? c.ptr : &c.value, data.data(), data.size());
		}
		if (!ok)
			std::cerr << path << " has other controls than the job\n";
		return ok;
	}

	/*
	 * What the CPU's caches hold of a buffer goes to the memory and out of
	 * the caches. The kernel does that per frame only for a node's own
	 * buffers, not for those of others.
	 */
	static void flush([[maybe_unused]] void *mem, [[maybe_unused]] size_t size)
	{
#ifdef __aarch64__
		uint64_t ctr;
		asm volatile("mrs %0, ctr_el0" : "=r"(ctr));
		const uintptr_t line = 4UL << (ctr >> 16 & 15), end = reinterpret_cast<uintptr_t>(mem) + size;
		for (uintptr_t p = reinterpret_cast<uintptr_t>(mem); p < end; p += line)
			asm volatile("dc civac, %0" : : "r"(p) : "memory");
		asm volatile("dsb sy" : : : "memory");
#endif
	}

	bool save(const Capture &c, unsigned int index)
	{
		const std::chrono::duration<double, std::milli> ms =
			std::chrono::steady_clock::now() - c.start;
		const std::vector<int> &fds = c.buffers.at(index);
		for (unsigned int i = 0; i < fds.size(); i++) {
			const v4l2_plane_pix_format &plane = c.format.plane_fmt[i];
			std::cout << "job " << jobs_ << " plane " << i << " stride " << plane.bytesperline
				  << " size " << plane.sizeimage << " ms " << ms.count() << std::endl;
			void *p = mmap(nullptr, plane.sizeimage, PROT_READ | PROT_WRITE, MAP_SHARED, fds[i], 0);
			if (p == MAP_FAILED)
				return false;
			flush(p, plane.sizeimage);
			const std::string name = "/" + std::to_string(jobs_) + "-" + std::to_string(i);
			bool ok = true;
			/* The full average is compressed, of use to the hardware alone. */
			if (c.format.pixelformat != v4l2_fourcc('Q', 'M', 'A', 'V') || i) {
				std::ofstream f(out_ + name, std::ios::binary);
				f.write(static_cast<const char *>(p), plane.sizeimage);
				ok = static_cast<bool>(f.flush());
			}
			if (std::ifstream f(dir_ + name, std::ios::binary); alone_ && f) {
				f.read(static_cast<char *>(p), plane.sizeimage);
				flush(p, plane.sizeimage);
			}
			munmap(p, plane.sizeimage);
			if (!ok) {
				errno = EIO;
				return false;
			}
		}
		jobs_++;
		return true;
	}

	std::string dir_, out_;
	bool alone_;
	std::map<int, Capture> captures_;
	unsigned int sent_ = 0, jobs_ = 0;
};

} /* namespace camssmf */
