/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "camss_multiframe.h"

#include <algorithm>
#include <errno.h>
#include <fstream>
#include <iterator>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/un.h>
#include <unistd.h>

namespace camssmf {

/* struct mf_request and struct mf_reply of mfhelper.c */
struct Helper::Request {
	uint32_t op = 0, count = 0, width = 0, height = 0, stride = 0;
	float shutter = 0, iso = 0, wbR = 0, wbB = 0;
	uint32_t lux = 0, kind = 0;
	float evs[4] = {};
	uint32_t reserved = 0;
};

struct Helper::Reply {
	int32_t status;
	uint32_t ms, confidence;
	int32_t crop[4];
	float matrix[9];
};

void PhotoRule::frame(float lux, float drc, unsigned int brightCells,
		      unsigned int brightAverage, bool measured, bool nightMode)
{
	lux_ = lux;
	if (!measured || (nightMode && type(NightMode) == 0xbc))
		return;

	const float gain = lux < 320 ? 1.2f : lux < 380 ? 2.5f : lux < 999 ? 1.8f : 5.0f;
	/* 60 cells at an average of 120, down to 20 at 150, and at least 5 */
	int cells = lux < 999 ? std::max(5, (180 - 4 * (static_cast<int>(brightAverage) - 120)) / 3)
			      : 20;
	if (!hdr_)
		cells += 5;
	hdr_ = drc > gain || static_cast<int>(brightCells) > cells;
}

unsigned int PhotoRule::type(Setting setting) const
{
	if (lux_ >= 999)
		return 0;
	if (setting == NightMode && lux_ >= 374)
		return 0xbc;
	if (setting == AlwaysHdr || (setting != NoHdr && hdr_))
		return lux_ < 420 ? 0x63 : 0xa2;
	return lux_ < 320 ? 0 : lux_ < 420 ? 0x53 : 0x55;
}

std::vector<int32_t> PhotoRule::evs(unsigned int type)
{
	if (kind(type) == Mfhdr)
		return { 0, -20, 10, 0 };
	if (kind(type) == Llhdr)
		return { 0, -30, 0 };
	return {};
}

unsigned int memoryAvailable()
{
	std::ifstream file("/proc/meminfo");
	std::string name;
	unsigned long kb;
	while (file >> name >> kb) {
		if (name == "MemAvailable:")
			return kb / 1024;
		file.ignore(64, '\n');
	}
	return 0;
}

bool Helper::connect(const char *path)
{
	close();

	sockaddr_un addr = {};
	addr.sun_family = AF_UNIX;
	if (strlen(path) >= sizeof(addr.sun_path))
		return fail("socket path");
	strcpy(addr.sun_path, path);

	fd_ = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
	if (fd_ < 0 || ::connect(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)))
		return fail(std::string(path) + ": " + strerror(errno));
	return true;
}

void Helper::close()
{
	/* The helper notices and ends, whatever it is doing. */
	if (fd_ >= 0)
		::close(fd_);
	fd_ = -1;
}

bool Helper::fail(const std::string &what)
{
	error_ = what;
	close();
	return false;
}

Helper::Request Helper::nightRequest(uint32_t op) const
{
	Request request;
	request.op = op;
	request.count = night_.frames;
	request.width = night_.width;
	request.height = night_.height;
	request.stride = night_.stride;
	request.shutter = night_.shutter;
	request.iso = night_.iso;
	request.wbR = night_.wbR;
	request.wbB = night_.wbB;
	request.lux = night_.lux;
	return request;
}

bool Helper::call(Request request, const std::vector<int> &fds, int timeoutMs, Reply *reply)
{
	constexpr size_t kMaxFds = 5;
	if (fd_ < 0)
		return fail("not connected");
	if (fds.size() > kMaxFds)
		return fail("too many buffers");

	iovec iov = { &request, sizeof(request) };
	alignas(cmsghdr) char control[CMSG_SPACE(kMaxFds * sizeof(int))] = {};
	msghdr message = {};
	message.msg_iov = &iov;
	message.msg_iovlen = 1;
	if (fds.size()) {
		message.msg_control = control;
		message.msg_controllen = CMSG_SPACE(fds.size() * sizeof(int));
		cmsghdr *c = CMSG_FIRSTHDR(&message);
		c->cmsg_level = SOL_SOCKET;
		c->cmsg_type = SCM_RIGHTS;
		c->cmsg_len = CMSG_LEN(fds.size() * sizeof(int));
		std::copy(fds.begin(), fds.end(), reinterpret_cast<int *>(CMSG_DATA(c)));
	}

	const std::string name(1, static_cast<char>(request.op));
	const timeval timeout = { timeoutMs / 1000, timeoutMs % 1000 * 1000 };
	if (setsockopt(fd_, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout)) ||
	    setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) ||
	    sendmsg(fd_, &message, MSG_NOSIGNAL) != sizeof(request))
		return fail("request " + name + ": " + strerror(errno));

	ssize_t n;
	do
		n = recv(fd_, reply, sizeof(*reply), MSG_WAITALL);
	while (n < 0 && errno == EINTR);
	if (n != sizeof(*reply))
		return fail("request " + name + ": " +
			    (n >= 0 ? "the helper ended" : errno == EAGAIN ? "time-out" : strerror(errno)));
	if (reply->status)
		return fail("request " + name + ": library error " + std::to_string(reply->status));
	return true;
}

/*
 * Times under emulation on a PC: 0.3 s to start, 0.1 s a frame, 4 to 5 s to
 * merge. The phone's are not known yet; these limits are ours.
 */
bool Helper::nightBegin(const Night &night)
{
	Reply reply;
	night_ = night;
	return call(nightRequest('N'), {}, 3000, &reply);
}

bool Helper::nightAdd(int raw)
{
	Reply reply;
	return call(nightRequest('F'), { raw }, 2000, &reply);
}

bool Helper::nightEnd(int raw)
{
	Reply reply;
	const bool ok = call(nightRequest('E'), { raw }, 20000, &reply);
	close();
	return ok;
}

bool Helper::align(int first, int next, unsigned int width, unsigned int height,
		   std::array<double, 9> *matrix)
{
	Reply reply;
	Request request;
	request.op = 'R';
	request.width = request.stride = width;
	request.height = height;
	if (!call(request, { first, next }, 2000, &reply))
		return false;
	std::copy(std::begin(reply.matrix), std::end(reply.matrix), matrix->begin());
	return true;
}

/*
 * The low-light library gives up after 2 s by itself. MFHDR took 2 s for half
 * of the picture under emulation; the limit is ours.
 */
bool Helper::hdr(PhotoRule::Kind kind, const std::vector<int> &files, const std::vector<int32_t> &evs,
		 float iso, unsigned int width, unsigned int height)
{
	Reply reply;
	Request request;
	request.op = 'H';
	request.kind = kind;
	request.count = evs.size();
	request.width = request.stride = width;
	request.height = height;
	request.iso = iso;
	if (evs.size() > std::size(request.evs) || files.size() != evs.size() + 1)
		return fail("bad HDR photo");
	for (unsigned int i = 0; i < evs.size(); i++)
		request.evs[i] = evs[i] / 10.0f;
	const bool ok = call(request, files, 8000, &reply);
	close();
	return ok;
}

} /* namespace camssmf */
