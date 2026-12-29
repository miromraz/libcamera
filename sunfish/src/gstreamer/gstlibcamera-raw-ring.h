/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Raw frames kept beside the viewfinder (libcamerasrc raw-ring)
 *
 * take-raw sends each frame as one message of a SOCK_SEQPACKET socket: a
 * RawRingHeader and \a controlBytes of the frame's metadata, with the DMABUF of
 * the frame in the ancillary data. The receiver may read the frames until it
 * closes the socket.
 */

#pragma once

#include <algorithm>
#include <deque>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdint.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>
#include <utility>
#include <vector>

#include <libcamera/control_ids.h>
#include <libcamera/controls.h>
#include <libcamera/framebuffer.h>

namespace libcamera::gst {

/* Bump the last digit with any change of the layout. */
constexpr uint32_t kRawRingMagic = 0x315a5253; /* "SRZ1" */

struct RawRingHeader {
	uint32_t magic;
	uint32_t index;
	uint32_t count;
	uint32_t width;
	uint32_t height;
	uint32_t stride;
	uint32_t fourcc;
	uint32_t bytesused;
	uint32_t offset;
	uint32_t sequence;
	uint64_t timestamp; /* end of the readout, CLOCK_MONOTONIC in ns */
	uint32_t controlBytes;
	uint32_t reserved;
};
static_assert(sizeof(RawRingHeader) == 56);

/* A control, followed by its data padded to 8 bytes */
struct RawRingControl {
	uint32_t id;
	uint16_t type;
	uint16_t isArray;
	uint32_t elements;
	uint32_t bytes;
};
static_assert(sizeof(RawRingControl) == 16);

inline std::vector<uint8_t> packControls(const ControlList &controls)
{
	std::vector<uint8_t> data;

	for (const auto &[id, value] : controls) {
		Span<const uint8_t> bytes = value.data();
		const RawRingControl control{ id, static_cast<uint16_t>(value.type()),
					      value.isArray(),
					      static_cast<uint32_t>(value.numElements()),
					      static_cast<uint32_t>(bytes.size()) };
		const auto *raw = reinterpret_cast<const uint8_t *>(&control);
		data.insert(data.end(), raw, raw + sizeof(control));
		data.insert(data.end(), bytes.begin(), bytes.end());
		data.resize((data.size() + 7) & ~size_t{ 7 });
	}

	return data;
}

/*
 * The buffers of the ring: free ones, the latest frames, and the frames sent to
 * a receiver, which come back when it closes its end of the socket. A request
 * takes a free buffer, or the oldest frame.
 */
class RawRing
{
public:
	struct Frame {
		FrameBuffer *buffer;
		uint32_t sequence;
		uint64_t timestamp;
		uint32_t bytesused;
		ControlList metadata;
	};

	~RawRing() { clear(); }

	void reset(std::vector<FrameBuffer *> buffers, RawRingHeader format)
	{
		clear();
		free_ = { buffers.begin(), buffers.end() };
		format_ = format;
	}

	/* Forget all buffers. A receiver's frames live on with its descriptors. */
	void clear()
	{
		for (const Take &take : takes_)
			close(take.socket);
		takes_.clear();
		frames_.clear();
		free_.clear();
		measured_.clear();
	}

	/* The buffer for the next request, or nullptr while receivers hold all */
	FrameBuffer *acquire()
	{
		release();
		if (free_.empty() && !frames_.empty()) {
			free_.push_back(frames_.front().buffer);
			frames_.pop_front();
		}
		if (free_.empty())
			return nullptr;
		FrameBuffer *buffer = free_.front();
		free_.pop_front();
		return buffer;
	}

	/*
	 * A buffer back from its request, with a frame in it or without. A frame
	 * the exposure was not fully measured on gets what it lacks from the
	 * latest one that was: a short take may have no other.
	 */
	void put(FrameBuffer *buffer, const ControlList *metadata)
	{
		const FrameMetadata &frame = buffer->metadata();
		if (!metadata || frame.status != FrameMetadata::FrameSuccess) {
			free_.push_back(buffer);
			return;
		}
		frames_.push_back({ buffer, frame.sequence, frame.timestamp,
				    frame.planes().empty() ? 0 : frame.planes()[0].bytesused,
				    *metadata });

		ControlList &controls = frames_.back().metadata;
		if (controls.contains(controls::debug::GcamClampedLongTet.id())) {
			measured_ = ControlList(controls::controls);
			for (unsigned int id : kMeasurement)
				if (controls.contains(id))
					measured_.set(id, controls.get(id));
		} else if (!measured_.empty()) {
			controls.merge(measured_);
		}
	}

	/*
	 * Send the latest \a count frames, oldest first. Returns their number, or
	 * a negative error; frames sent before it are lent as well. The frames from
	 * before the sent ones are dropped: they are too old for the next take.
	 */
	int take(int socket, unsigned int count)
	{
		count = std::min<size_t>(count, frames_.size());
		if (!count)
			return 0;

		int peer = fcntl(socket, F_DUPFD_CLOEXEC, 0);
		if (peer < 0)
			return -errno;

		int error = 0;
		const auto first = frames_.end() - count;
		Take take{ peer, {} };
		for (auto frame = first; frame != frames_.end(); ++frame) {
			int ret = send(peer, *frame, take.buffers.size(), count);
			if (ret) {
				/*
				 * The receiver has the frames before this one, and
				 * finds fewer than the count: hang up, they come
				 * back when it does so too.
				 */
				shutdown(peer, SHUT_WR);
				error = ret;
				break;
			}
			take.buffers.push_back(frame->buffer);
		}

		const int result = error ? error : static_cast<int>(count);
		for (auto frame = frames_.begin(); frame != first; ++frame)
			free_.push_back(frame->buffer);
		frames_.erase(frames_.begin(), first + take.buffers.size());
		if (take.buffers.empty())
			close(peer);
		else
			takes_.push_back(std::move(take));
		return result;
	}

private:
	static constexpr unsigned int kMeasurement[] = {
		controls::debug::GCAM_FRAME_TET,
		controls::debug::GCAM_SHORT_TET,
		controls::debug::GCAM_LONG_TET,
		controls::debug::GCAM_PURE_FRACTION,
		controls::debug::GCAM_CLAMPED_LONG_TET,
		controls::debug::GCAM_TARGET_LONG,
		controls::debug::GCAM_DRC_GAIN,
		controls::debug::GCAM_CAPTURE_TET,
		controls::debug::GCAM_CAPTURE_TIME,
		controls::debug::GCAM_CAPPED_SHORT_TET,
	};

	struct Take {
		int socket;
		std::vector<FrameBuffer *> buffers;
	};

	/* Take back the frames of the receivers that are gone. */
	void release()
	{
		for (auto take = takes_.begin(); take != takes_.end();) {
			struct pollfd fd = { take->socket, 0, 0 };
			if (poll(&fd, 1, 0) <= 0 || !(fd.revents & (POLLHUP | POLLERR))) {
				++take;
				continue;
			}
			close(take->socket);
			free_.insert(free_.end(), take->buffers.begin(), take->buffers.end());
			take = takes_.erase(take);
		}
	}

	int send(int socket, const Frame &frame, uint32_t index, uint32_t count) const
	{
		const FrameBuffer::Plane &plane = frame.buffer->planes()[0];
		std::vector<uint8_t> controls = packControls(frame.metadata);

		RawRingHeader header = format_;
		header.magic = kRawRingMagic;
		header.index = index;
		header.count = count;
		header.bytesused = frame.bytesused;
		header.offset = plane.offset;
		header.sequence = frame.sequence;
		header.timestamp = frame.timestamp;
		header.controlBytes = controls.size();

		struct iovec iov[] = {
			{ &header, sizeof(header) },
			{ controls.data(), controls.size() },
		};
		alignas(struct cmsghdr) char ancillary[CMSG_SPACE(sizeof(int))] = {};
		struct msghdr message = {};
		message.msg_iov = iov;
		message.msg_iovlen = 2;
		message.msg_control = ancillary;
		message.msg_controllen = sizeof(ancillary);
		struct cmsghdr *cmsg = CMSG_FIRSTHDR(&message);
		cmsg->cmsg_level = SOL_SOCKET;
		cmsg->cmsg_type = SCM_RIGHTS;
		cmsg->cmsg_len = CMSG_LEN(sizeof(int));
		const int fd = plane.fd.get();
		memcpy(CMSG_DATA(cmsg), &fd, sizeof(fd));

		/* Never wait: the caller may be the user interface. */
		if (sendmsg(socket, &message, MSG_NOSIGNAL | MSG_DONTWAIT) < 0)
			return -errno;
		return 0;
	}

	RawRingHeader format_ = {};
	std::deque<FrameBuffer *> free_;
	std::deque<Frame> frames_;
	std::vector<Take> takes_;
	ControlList measured_{ controls::controls };
};

} /* namespace libcamera::gst */
