/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * The client of stock's face detector: a mark in the picture of each PIX mode
 * keeps its place in the sensor mode, and a detector that answers, errs, hangs
 * or dies.
 *
 * With a running detector and a grey picture (CAMSS_FACE_SOCKET, _PICTURE, and
 * its size and that of the sensor mode in _GEOMETRY, "W H SENSORW SENSORH"):
 * prints the faces found, and writes stock's result to CAMSS_FACE_RESULT.
 */

#include <fstream>
#include <iostream>
#include <iterator>
#include <sstream>
#include <math.h>
#include <poll.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include "camss_faces.h"
#include "test.h"

using namespace libcamera;
using namespace libcamera::camss;

#define CHECK(condition) do { if (!(condition)) { \
	std::cerr << __LINE__ << ": " << #condition << std::endl; return TestFail; \
} } while (0)

class CamssFacesTest : public Test
{
protected:
	/* A bright mark at a place of the sensor, through the VFE and shrinkLuma() */
	int place(const Size &sensor, const Size &output, const Rectangle &expected)
	{
		const Rectangle area = faceArea(output, sensor);
		CHECK(area == expected);

		const Rectangle mark(sensor.width / 2 + 300, sensor.height / 2 - 500, 400, 300);
		const unsigned int stride = output.width + 64;
		const double ratio = static_cast<double>(area.width) / output.width;
		std::vector<uint8_t> luma(stride * output.height, 20);
		for (unsigned int y = 0; y < output.height; y++) {
			for (unsigned int x = 0; x < output.width; x++) {
				const double sx = area.x + x * ratio, sy = area.y + y * ratio;
				if (sx >= mark.x && sx < mark.x + 400 &&
				    sy >= mark.y && sy < mark.y + 300)
					luma[y * stride + x] = 220;
			}
		}

		const Size small = faceSize(output);
		CHECK(small == Size(320, output == Size(1440, 1080) ? 240 : 180));
		std::vector<uint8_t> out(small.width * small.height);
		CHECK(shrinkLuma(luma, output, stride, out.data(), small));
		CHECK(out[0] == 20 && out.back() == 20);

		/* The centre of the mark, as the detector would place it */
		double sum = 0, cx = 0, cy = 0;
		for (unsigned int y = 0; y < small.height; y++) {
			for (unsigned int x = 0; x < small.width; x++) {
				const double v = out[y * small.width + x] - 20;
				sum += v;
				cx += v * (x + 0.5);
				cy += v * (y + 0.5);
			}
		}
		cx = area.x + cx / sum * area.width / small.width;
		cy = area.y + cy / sum * area.height / small.height;
		std::cout << output << " of " << sensor << ": mark at " << cx << "," << cy
			  << ", put at " << mark.center() << std::endl;
		CHECK(fabs(cx - mark.center().x) < 6 && fabs(cy - mark.center().y) < 8);
		CHECK(!shrinkLuma(Span<uint8_t>(luma).first(luma.size() - 1), output, stride,
				  out.data(), small));
		return TestPass;
	}

	bool take(size_t size)
	{
		message_.resize(size);
		return recv(peer_, message_.data(), size, MSG_WAITALL) == static_cast<ssize_t>(size);
	}

	int connect(FaceDetector &detector)
	{
		if (peer_ >= 0)
			::close(peer_);
		CHECK(detector.connect(path_) && detector.connected() && !detector.busy());
		peer_ = accept(server_, nullptr, nullptr);
		CHECK(peer_ >= 0);
		return TestPass;
	}

	int client()
	{
		const Size size(1440, 1080), sensor(4624, 3468);
		const Rectangle area(100, 200, 4000, 3000);
		std::vector<uint8_t> luma(1440 * 1080, 7);
		uint32_t head[13];

		sockaddr_un addr = {};
		addr.sun_family = AF_UNIX;
		strncpy(addr.sun_path, path_.c_str(), sizeof(addr.sun_path) - 1);
		unlink(path_.c_str());
		FaceDetector detector;
		CHECK(!detector.connect(path_) && !detector.connected());
		CHECK(!detector.submit(0, luma, size, 1440, sensor, area) && !detector.receive());

		server_ = socket(AF_UNIX, SOCK_STREAM, 0);
		CHECK(!bind(server_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) &&
		      !listen(server_, 1));
		CHECK(connect(detector) == TestPass);

		/* An answer, in two parts */
		CHECK(detector.submit(41, luma, size, 1440, sensor, area) && detector.busy());
		CHECK(!detector.submit(42, luma, size, 1440, sensor, area) && detector.connected());
		CHECK(!detector.receive() && detector.connected());
		CHECK(take(sizeof(head) + 320 * 240));
		memcpy(head, message_.data(), sizeof(head));
		const uint32_t expected[13] = { 0x31443341, 41, 320, 240, 0xffffffff, 4624, 3468,
						100, 200, 4000, 3000, 4624, 3468 };
		CHECK(!memcmp(head, expected, sizeof(head)));
		CHECK(message_[sizeof(head)] == 7 && message_.back() == 7);

		uint32_t reply[172] = { 0x32443341, 41, 0, 5600 };
		uint32_t *stock = &reply[4], *android = &reply[128];
		stock[2] = 1;
		const uint32_t face[6] = { 9, 700, 100, 200, 300, 400 };
		memcpy(&stock[3], face, sizeof(face));
		memcpy(&stock[63], face, sizeof(face));
		android[0] = 1;
		const uint32_t box[4] = { 101, 202, 401, 602 };
		memcpy(&android[1], box, sizeof(box));
		reinterpret_cast<uint8_t *>(&android[41])[0] = 70;
		CHECK(write(peer_, reply, 100) == 100);
		CHECK(!detector.receive() && detector.busy() && detector.connected());
		CHECK(write(peer_, &reply[25], 588) == 588);
		std::optional<Faces> faces = detector.receive();
		CHECK(faces && !detector.busy());
		CHECK(faces->frame == 41 && faces->microseconds == 5600);
		CHECK(faces->stock.size() == 496 && !memcmp(faces->stock.data(), stock, 496));
		CHECK(faces->rectangles == std::vector<Rectangle>{ Rectangle(101, 202, 300, 400) });
		CHECK(faces->scores == std::vector<uint8_t>{ 70 });

		/* What the 3A daemon would close on is no faces. */
		for (const auto &[at, value] : { std::pair{ 6, 11 }, std::pair{ 128, 11 },
						 std::pair{ 9, 16385 }, std::pair{ 69, -1 } }) {
			uint32_t bad[172];
			memcpy(bad, reply, sizeof(bad));
			bad[at] = value;
			CHECK(detector.submit(41, luma, size, 1440, sensor, area));
			CHECK(take(sizeof(head) + 320 * 240));
			CHECK(write(peer_, bad, sizeof(bad)) == sizeof(bad));
			faces = detector.receive();
			CHECK(faces && faces->rectangles.empty() && faces->scores.empty());
			CHECK(faces->stock == std::vector<uint8_t>(496));
		}

		/* The answer to another frame, one not asked for, and its end */
		CHECK(detector.submit(43, luma, size, 1440, sensor, area));
		CHECK(write(peer_, reply, sizeof(reply)) == sizeof(reply));
		CHECK(!detector.receive() && !detector.connected());
		CHECK(connect(detector) == TestPass);
		CHECK(write(peer_, reply, sizeof(reply)) == sizeof(reply));
		CHECK(!detector.receive() && !detector.connected());
		CHECK(connect(detector) == TestPass);
		CHECK(detector.submit(44, luma, size, 1440, sensor, area));
		::close(peer_);
		peer_ = -1;
		CHECK(!detector.receive() && !detector.connected() && !detector.busy());

		/* A frame that is too short */
		CHECK(connect(detector) == TestPass);
		CHECK(!detector.submit(45, Span<uint8_t>(luma).first(1000), size, 1440, sensor, area));
		CHECK(!detector.connected());
		return TestPass;
	}

	int live(const char *path, const char *picture)
	{
		std::ifstream file(picture, std::ios::binary);
		const std::vector<uint8_t> luma(std::istreambuf_iterator<char>(file), {});
		const char *geometry = getenv("CAMSS_FACE_GEOMETRY");
		std::istringstream numbers(geometry ? geometry : "1440 1080 4624 3468");
		Size size, sensor;
		CHECK(numbers >> size.width >> size.height >> sensor.width >> sensor.height);
		FaceDetector detector;
		CHECK(luma.size() == size.width * size.height && detector.connect(path));
		std::optional<Faces> faces;
		for (unsigned int frame = 0; frame < 8; frame++) {
			CHECK(detector.submit(frame, luma, size, size.width, sensor,
					      faceArea(size, sensor)));
			while (!(faces = detector.receive())) {
				CHECK(detector.connected());
				pollfd p{ detector.fd(), POLLIN, 0 };
				CHECK(poll(&p, 1, 60000) == 1);
			}
			usleep(40000);
		}
		std::cout << faces->rectangles.size() << " faces";
		for (unsigned int i = 0; i < faces->rectangles.size(); i++)
			std::cout << " " << faces->rectangles[i] << " score "
				  << static_cast<unsigned int>(faces->scores[i]);
		std::cout << std::endl;
		if (const char *result = getenv("CAMSS_FACE_RESULT"))
			std::ofstream(result, std::ios::binary)
				.write(reinterpret_cast<const char *>(faces->stock.data()),
				       faces->stock.size());
		return faces->rectangles.empty() ? TestFail : TestPass;
	}

	int run() override
	{
		const char *path = getenv("CAMSS_FACE_SOCKET");
		const char *picture = getenv("CAMSS_FACE_PICTURE");
		if (path && picture)
			return live(path, picture);

		const Size main(4624, 3468), front(3264, 2448);
		CHECK(place(main, { 1440, 1080 }, Rectangle(main)) == TestPass);
		CHECK(place(main, { 1920, 1088 }, { 0, 424, 4624, 2620 }) == TestPass);
		CHECK(place(main, { 3840, 2176 }, { 0, 424, 4624, 2620 }) == TestPass);
		CHECK(place({ 4624, 2604 }, { 1920, 1080 }, { 0, 2, 4624, 2601 }) == TestPass);
		CHECK(place(front, { 1440, 1080 }, Rectangle(front)) == TestPass);
		CHECK(place(front, { 1920, 1088 }, { 0, 299, 3264, 1850 }) == TestPass);
		return client();
	}

	void cleanup() override
	{
		close(peer_);
		close(server_);
		unlink(path_.c_str());
	}

private:
	const std::string path_ = "/tmp/camss-faces-" + std::to_string(getpid());
	int server_ = -1, peer_ = -1;
	std::vector<uint8_t> message_;
};

TEST_REGISTER(CamssFacesTest)
