/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "camss_faces.h"

#include <algorithm>
#include <cmath>
#include <errno.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>

namespace libcamera {

namespace camss {

namespace {

constexpr Size kLargest{ 320, 240 };
constexpr uint32_t kMaxFaces = 10;

/* cameras/face/helper/face-stock.c; the picture follows the request. */
struct Request {
	char magic[4] = { 'A', '3', 'D', '1' };
	uint32_t frame, width, height;
	/* No orientation of the phone, as on stock: it finds all four. */
	int32_t turn = -1;
	uint32_t sensor[2];
	int32_t area[4];
	/* Where the rectangles are to be: in the sensor mode, too */
	uint32_t active[2];
};

struct Reply {
	char magic[4];
	uint32_t frame, skipped, us;
	struct {
		uint32_t request[2], count;
		struct {
			uint32_t id, confidence, left, top, width, height;
		} faces[2][kMaxFaces];
		uint32_t reserved;
	} stock;
	uint32_t count;
	int32_t rectangles[kMaxFaces][4];
	uint8_t scores[kMaxFaces], padding[2];
};

static_assert(sizeof(Request) == 52 && sizeof(Reply) == 688 && sizeof(Reply::stock) == 496);

/* The 3A daemon closes on a list it cannot take: such a one is no faces. */
bool valid(const Reply &reply)
{
	if (reply.stock.count > kMaxFaces || reply.count > kMaxFaces)
		return false;

	for (const auto &list : reply.stock.faces) {
		for (unsigned int i = 0; i < reply.stock.count; i++) {
			const auto &face = list[i];
			if (std::max({ face.left, face.top, face.width, face.height }) > 16384)
				return false;
		}
	}
	return true;
}

} /* namespace */

bool FaceDetector::connect(const std::string &path)
{
	close();

	sockaddr_un addr = {};
	addr.sun_family = AF_UNIX;
	if (path.size() >= sizeof(addr.sun_path))
		return false;
	strcpy(addr.sun_path, path.c_str());

	/* A request fits the buffer, so that send() takes it whole. */
	const int size = 4 * (sizeof(Request) + kLargest.width * kLargest.height);
	UniqueFD fd(socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0));
	if (!fd.isValid() ||
	    setsockopt(fd.get(), SOL_SOCKET, SO_SNDBUF, &size, sizeof(size)) ||
	    ::connect(fd.get(), reinterpret_cast<sockaddr *>(&addr), sizeof(addr)))
		return false;

	fd_ = std::move(fd);
	return true;
}

bool FaceDetector::submit(uint32_t frame, Span<const uint8_t> luma, const Size &size,
			  unsigned int stride, const Size &sensor, const Rectangle &area)
{
	if (!connected() || busy_)
		return false;

	const Size small = faceSize(size);
	Request request;
	request.frame = frame;
	request.width = small.width;
	request.height = small.height;
	request.sensor[0] = request.active[0] = sensor.width;
	request.sensor[1] = request.active[1] = sensor.height;
	request.area[0] = area.x;
	request.area[1] = area.y;
	request.area[2] = area.width;
	request.area[3] = area.height;

	std::vector<uint8_t> message(sizeof(request) + small.width * small.height);
	memcpy(message.data(), &request, sizeof(request));
	if (!shrinkLuma(luma, size, stride, &message[sizeof(request)], small) ||
	    send(fd_.get(), message.data(), message.size(), MSG_NOSIGNAL) !=
		    static_cast<ssize_t>(message.size())) {
		close();
		return false;
	}

	frame_ = frame;
	busy_ = true;
	return true;
}

std::optional<Faces> FaceDetector::receive()
{
	if (!connected())
		return std::nullopt;

	const ssize_t n = recv(fd_.get(), &reply_[received_], reply_.size() - received_, 0);
	if (n < 0 && (errno == EAGAIN || errno == EINTR))
		return std::nullopt;
	/* End of stream, or a reply that was not asked for. */
	if (n <= 0 || !busy_) {
		close();
		return std::nullopt;
	}

	received_ += n;
	if (received_ != reply_.size())
		return std::nullopt;

	Reply reply;
	memcpy(&reply, reply_.data(), sizeof(reply));
	if (memcmp(reply.magic, "A3D2", 4) || reply.frame != frame_) {
		close();
		return std::nullopt;
	}
	received_ = 0;
	busy_ = false;

	Faces faces;
	faces.frame = reply.frame;
	faces.microseconds = reply.us;
	if (!valid(reply))
		return faces;

	memcpy(faces.stock.data(), &reply.stock, sizeof(reply.stock));
	for (unsigned int i = 0; i < reply.count; i++) {
		const int32_t *r = reply.rectangles[i];
		faces.rectangles.emplace_back(Point(r[0], r[1]), Point(r[2], r[3]));
		faces.scores.push_back(reply.scores[i]);
	}
	return faces;
}

void FaceDetector::close()
{
	fd_.reset();
	received_ = 0;
	busy_ = false;
}

Size faceSize(const Size &size)
{
	return { kLargest.width,
		 std::min(kLargest.width * size.height / size.width / 4 * 4, kLargest.height) };
}

Rectangle faceArea(const Size &size, const Size &sensor)
{
	/* One ratio for both directions, and the centre of what is larger */
	const double ratio = std::min(static_cast<double>(sensor.width) / size.width,
				      static_cast<double>(sensor.height) / size.height);
	return Size(std::lround(size.width * ratio), std::lround(size.height * ratio))
		.centeredTo(Rectangle(sensor).center());
}

bool shrinkLuma(Span<const uint8_t> in, const Size &size, unsigned int stride,
		uint8_t *out, const Size &outSize)
{
	if (size.width < outSize.width || size.height < outSize.height || outSize.isNull() ||
	    stride < size.width || in.size() < static_cast<size_t>(stride) * size.height)
		return false;

	/* All lines of a preview, four for each line of the result in 4K */
	const unsigned int step = std::max(size.height / outSize.height / 4, 1U);
	std::vector<uint16_t> sums(size.width);

	for (unsigned int y = 0; y < outSize.height; y++) {
		const unsigned int end = (y + 1) * size.height / outSize.height;
		unsigned int lines = 0;

		std::fill(sums.begin(), sums.end(), 0);
		for (unsigned int row = y * size.height / outSize.height; row < end; row += step) {
			const uint8_t *line = &in[static_cast<size_t>(row) * stride];
			for (unsigned int x = 0; x < size.width; x++)
				sums[x] += line[x];
			lines++;
		}

		for (unsigned int x = 0; x < outSize.width; x++) {
			const unsigned int first = x * size.width / outSize.width;
			const unsigned int last = (x + 1) * size.width / outSize.width;
			unsigned int sum = 0;
			for (unsigned int i = first; i < last; i++)
				sum += sums[i];
			const unsigned int count = lines * (last - first);
			*out++ = (sum + count / 2) / count;
		}
	}

	return true;
}

} /* namespace camss */

} /* namespace libcamera */
