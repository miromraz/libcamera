/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The raw frame ring of libcamerasrc, with plain memory files as DMABUFs */

#include <iostream>
#include <memory>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include <libcamera/control_ids.h>

#include "libcamera/internal/framebuffer.h"

#include "gstlibcamera-raw-ring.h"

using namespace libcamera;
using namespace libcamera::gst;

#define CHECK(c) do { if (!(c)) { std::cerr << "line " << __LINE__ << ": " << #c << std::endl; return 1; } } while (0)

namespace {

struct Received {
	RawRingHeader header;
	uint32_t id;
	uint32_t exposure;
	unsigned int controls;
	ino_t inode;
};

bool receive(int socket, Received *out)
{
	alignas(struct cmsghdr) char ancillary[CMSG_SPACE(sizeof(int))];
	std::vector<uint8_t> controls(65536);
	struct iovec iov[] = { { &out->header, sizeof(out->header) },
			       { controls.data(), controls.size() } };
	struct msghdr message = {};
	message.msg_iov = iov;
	message.msg_iovlen = 2;
	message.msg_control = ancillary;
	message.msg_controllen = sizeof(ancillary);
	ssize_t size = recvmsg(socket, &message, MSG_DONTWAIT);
	if (size < 0 || static_cast<size_t>(size) != sizeof(out->header) + out->header.controlBytes)
		return false;
	int fd;
	memcpy(&fd, CMSG_DATA(CMSG_FIRSTHDR(&message)), sizeof(fd));
	struct stat stat;
	fstat(fd, &stat);
	close(fd);
	out->inode = stat.st_ino;
	RawRingControl control;
	memcpy(&control, controls.data(), sizeof(control));
	out->id = control.id;
	memcpy(&out->exposure, controls.data() + sizeof(control), 4);
	/* Those of the test have four bytes, padded to eight. */
	out->controls = out->header.controlBytes / (sizeof(control) + 8);
	return control.type == ControlTypeInteger32 && control.elements == 1 && control.bytes == 4;
}

} /* namespace */

int main()
{
	std::vector<std::unique_ptr<FrameBuffer>> buffers;
	std::vector<FrameBuffer *> pointers;
	std::vector<ino_t> inodes;
	for (unsigned int i = 0; i < 6; i++) {
		UniqueFD fd(memfd_create("raw", MFD_CLOEXEC));
		struct stat stat;
		fstat(fd.get(), &stat);
		inodes.push_back(stat.st_ino);
		FrameBuffer::Plane plane;
		plane.fd = SharedFD(std::move(fd));
		plane.offset = 0;
		plane.length = 4096;
		buffers.push_back(std::make_unique<FrameBuffer>(std::vector{ plane }));
		pointers.push_back(buffers.back().get());
	}

	RawRing ring;
	RawRingHeader format = {};
	format.width = 4032;
	format.stride = 5040;
	ring.reset(pointers, format);

	uint32_t sequence = 0;
	std::vector<ino_t> written;
	auto frame = [&](bool good) {
		FrameBuffer *buffer = ring.acquire();
		if (!buffer)
			return false;
		FrameMetadata &metadata = buffer->_d()->metadata();
		metadata.sequence = sequence;
		metadata.timestamp = 1000 + sequence;
		metadata.status = good ? FrameMetadata::FrameSuccess : FrameMetadata::FrameError;
		metadata.planes()[0].bytesused = 4000;
		ControlList controls(controls::controls);
		controls.set(controls::ExposureTime, 100 + sequence);
		sequence++;
		written.push_back(inodes[std::find(pointers.begin(), pointers.end(), buffer) - pointers.begin()]);
		ring.put(buffer, &controls);
		return true;
	};
	/* A frame with one control and its own measurement of the exposure, or none */
	auto measured = [&](bool own) {
		FrameBuffer *buffer = ring.acquire();
		buffer->_d()->metadata().status = FrameMetadata::FrameSuccess;
		ControlList controls(controls::controls);
		if (own) {
			controls.set(controls::debug::GcamClampedLongTet, 5.0f);
			controls.set(controls::debug::GcamDrcGain, 2.0f);
		} else {
			controls.set(controls::ExposureTime, 7);
		}
		ring.put(buffer, &controls);
	};
	auto pair = [](int fds[2]) { return !socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, fds); };

	int fds[2];
	CHECK(pair(fds));
	CHECK(ring.take(fds[0], 4) == 0);

	/* The oldest frames make room; a failed frame is not kept. */
	for (unsigned int i = 0; i < 20; i++)
		CHECK(frame(i != 18));
	CHECK(ring.take(fds[0], 4) == 4);
	close(fds[0]);
	std::vector<ino_t> lent;
	for (uint32_t i = 0; i < 4; i++) {
		static const uint32_t expected[] = { 15, 16, 17, 19 };
		Received got;
		CHECK(receive(fds[1], &got));
		CHECK(got.header.magic == kRawRingMagic && got.header.index == i && got.header.count == 4);
		CHECK(got.header.width == 4032 && got.header.stride == 5040 && got.header.bytesused == 4000);
		CHECK(got.header.sequence == expected[i] && got.header.timestamp == 1000 + expected[i]);
		CHECK(got.id == controls::EXPOSURE_TIME && got.exposure == 100 + expected[i]);
		CHECK(got.inode == written[expected[i]]);
		lent.push_back(got.inode);
	}

	/* The receiver holds four of six buffers until it closes the socket. */
	FrameBuffer *a = ring.acquire(), *b = ring.acquire();
	CHECK(a && b && a != b && !ring.acquire());
	for (FrameBuffer *buffer : { a, b }) {
		const ino_t inode = inodes[std::find(pointers.begin(), pointers.end(), buffer) - pointers.begin()];
		CHECK(std::find(lent.begin(), lent.end(), inode) == lent.end());
	}
	int second[2];
	CHECK(pair(second));
	CHECK(ring.take(second[0], 4) == 0); /* those from before are gone */
	close(fds[1]);
	FrameBuffer *c = ring.acquire();
	CHECK(c && c != a && c != b);

	/* Without a receiver the frames stay in the ring. */
	ControlList none(controls::controls);
	c->_d()->metadata().status = FrameMetadata::FrameSuccess;
	ring.put(c, &none);
	close(second[1]);
	CHECK(ring.take(second[0], 4) < 0);
	CHECK(ring.take(-1, 4) < 0);
	close(second[0]);
	CHECK(pair(second));
	CHECK(ring.take(second[0], 4) == 1);

	/* A take leaves nothing older than its frames for the next one. */
	ring.reset(pointers, format);
	for (unsigned int i = 0; i < 6; i++)
		CHECK(frame(true));
	int late[2];
	CHECK(pair(late));
	CHECK(ring.take(late[0], 2) == 2);
	CHECK(frame(true));
	CHECK(ring.take(late[0], 6) == 1);
	close(late[0]);
	close(late[1]);

	/* The socket takes only a part: what was sent is lent, the rest stays. */
	ring.reset(pointers, format);
	int narrow[2];
	CHECK(pair(narrow));
	const int small = 1;
	CHECK(!setsockopt(narrow[0], SOL_SOCKET, SO_SNDBUF, &small, sizeof(small)));
	char filler[sizeof(RawRingHeader) + 24] = {};
	unsigned int full = 0;
	while (send(narrow[0], filler, sizeof(filler), MSG_DONTWAIT) > 0)
		full++;
	CHECK(full > 2);
	for (unsigned int i = 0; i < 2; i++)
		CHECK(recv(narrow[1], filler, sizeof(filler), 0) > 0);
	for (unsigned int i = 0; i < 6; i++)
		CHECK(frame(true));
	CHECK(ring.take(narrow[0], 6) == -EAGAIN);
	close(narrow[0]);
	for (unsigned int i = 2; i < full; i++)
		CHECK(recv(narrow[1], filler, sizeof(filler), 0) > 0);
	unsigned int sent = 0;
	Received part;
	while (receive(narrow[1], &part))
		sent++;
	CHECK(sent > 0 && sent < 6);
	std::vector<FrameBuffer *> left;
	while (FrameBuffer *buffer = ring.acquire())
		left.push_back(buffer);
	CHECK(left.size() == 6 - sent);
	close(narrow[1]);
	for (unsigned int i = 0; i < sent; i++)
		CHECK(ring.acquire());
	CHECK(!ring.acquire());

	/* A frame without a measurement gets the latest, and a stop forgets it. */
	ring.reset(pointers, format);
	measured(false);
	measured(true);
	measured(false);
	measured(false);
	int third[2];
	CHECK(pair(third));
	CHECK(ring.take(third[0], 4) == 4);
	for (unsigned int count : { 1, 2, 3, 3 }) {
		Received got;
		receive(third[1], &got);
		CHECK(got.controls == count);
	}
	close(third[0]);
	close(third[1]);
	ring.reset(pointers, format);
	measured(false);
	CHECK(pair(third));
	CHECK(ring.take(third[0], 1) == 1);
	Received alone;
	receive(third[1], &alone);
	CHECK(alone.controls == 1);
	close(third[0]);
	close(third[1]);

	/* A stop forgets the buffers and hangs up. */
	ring.clear();
	CHECK(!ring.acquire());
	close(second[0]);
	close(second[1]);

	return 0;
}
