/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * The V4L2 sequence is that of cameras/bps/still/still_capture.py, which ran
 * on the kernel nodes first.
 *
 * Files (environment overrides in parentheses):
 *  tuning  /var/lib/a52q-camera/com.samsung.tuned.lsi_s5kgw1p.bin (LIBCAMERA_A52Q_TUNING)
 *  LSC     /var/lib/a52q-camera/sec2qc-lsc.bin, optional (LIBCAMERA_A52Q_QC_LSC);
 *          sec2qc-lsc-MODEL.bin beside the tuning file for the other sensors
 *  cache   ~/.cache/libcamera-a52q/tuning-SIZE-MTIME.txt (LIBCAMERA_A52Q_CACHE)
 *  tools   $datadir/libcamera/a52q-bps (LIBCAMERA_A52Q_TOOLS)
 * The IPE controls of each shot come from the same tools (cameras/ipe/
 * ipe_params.py over the vendor tuning); LIBCAMERA_A52Q_IPE=0 leaves the IPE
 * a passthrough. LIBCAMERA_A52Q_IPE=multi runs stock's multi-pass IPE still over
 * the BPS pyramid, with the qcom-icp-ipe-still node and its private firmware
 * file qcom/sm7125/a52q-ipe-still.bin in /lib/firmware or /var/lib/firmware. It
 * is not the default: kernels before a52q-review25 lose the ICP over it.
 * LIBCAMERA_A52Q_NATIVE=1 or 0 turns the smaller sensors' photos in their own
 * size on or off (camss_still.h); they always use the still node.
 * LIBCAMERA_A52Q_HW=0 disables the path. The tuning file and everything derived
 * from it are private and never shipped.
 */
#include "camss_still.h"

#include <algorithm>
#include <cmath>
#include <errno.h>
#include <fcntl.h>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <iterator>
#include <locale>
#include <poll.h>
#include <spawn.h>
#include <sstream>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>

#include <linux/videodev2.h>

#ifndef A52Q_TOOLS_DIR
#define A52Q_TOOLS_DIR "/usr/share/libcamera/a52q-bps"
#endif

extern char **environ;

namespace camssstill {

std::string findNode(const char *card)
{
	for (unsigned int i = 0; i < 64; i++) {
		std::ifstream f("/sys/class/video4linux/video" + std::to_string(i) + "/name");
		std::string name;
		if (std::getline(f, name) && name == card)
			return "/dev/video" + std::to_string(i);
	}
	return {};
}

namespace {

constexpr uint32_t kCidBase = V4L2_CID_USER_BASE + 0x1340;
/* From review25 on */
constexpr uint32_t kGicScale = kCidBase + 15;
/* From review26 on, like the smaller sizes */
constexpr uint32_t kGicRadius = kCidBase + 16;
/* From review27 on */
constexpr uint32_t kModulesOff = kCidBase + 17;
constexpr uint32_t kBpsPyr = v4l2_fourcc('Q', 'B', 'P', 'Y');
/* BPS capture planes: full, DS4, DS16, DS64 */
constexpr uint32_t kCapSizes[4] = { kNv12Size, 4800 * 436, 1344 * 112, 384 * 28 };
constexpr uint32_t kCapStrides[4] = { kWidth, 4800, 1344, 384 };

constexpr char kStillName[] = "qcom-icp-ipe-still";
constexpr const char *kStillFirmware[] = {
	"/lib/firmware/qcom/sm7125/a52q-ipe-still.bin",
	"/var/lib/firmware/qcom/sm7125/a52q-ipe-still.bin",
};

/* qcom-icp-ipe.h: STAGES, and the 2D LUT control only IQ-capable nodes have. */
constexpr uint32_t kIpeStages = V4L2_CID_USER_BASE + 0x1300;
constexpr uint32_t kIpeTdl = kIpeStages + 18;
/* Control offset from kCidBase = index + 1: offset and size in icp_bps_params. */
constexpr struct {
	unsigned int at, size;
} kBlocks[14] = {
	{ 4, 8 }, { 12, 12 }, { 24, 12 }, { 36, 28 }, { 64, 44 }, { 108, 208 },
	{ 316, 392 }, { 708, 1768 }, { 2476, 16 }, { 2492, 512 }, { 3004, 512 },
	{ 3516, 40 }, { 3556, 140 }, { 3696, 284 },
};
constexpr unsigned int kGicScaleAt = 3980;
static_assert(kGicScaleAt + 8 == camssbps::kParamsSize);

std::string env(const char *name, const std::string &def)
{
	const char *v = secure_getenv(name);
	return v ? v : def;
}

std::string tuningPath(const Sensor &sensor)
{
	return env(sensor.tuningEnv,
		   std::string("/var/lib/a52q-camera/") + sensor.tuning);
}

struct Fd {
	int fd = -1;
	~Fd()
	{
		if (fd >= 0)
			close(fd);
	}
};

struct Map {
	void *mem = MAP_FAILED;
	size_t len = 0;
	~Map()
	{
		if (mem != MAP_FAILED)
			munmap(mem, len);
	}
	bool map(int fd, size_t length, off_t offset)
	{
		len = length;
		mem = mmap(nullptr, len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, offset);
		return mem != MAP_FAILED;
	}
	uint8_t *data() const { return static_cast<uint8_t *>(mem); }
};

int xioctl(int fd, unsigned long req, void *arg)
{
	int ret;
	do
		ret = ioctl(fd, req, arg);
	while (ret < 0 && errno == EINTR);
	return ret;
}

#define CHECK(cond, what)                                          \
	do {                                                       \
		if (!(cond)) {                                     \
			*error = std::string(what) + ": " + strerror(errno); \
			return false;                              \
		}                                                  \
	} while (0)

bool setControl(int fd, uint32_t id, int32_t value, const uint8_t *data, uint32_t size)
{
	v4l2_ext_control c = {};
	c.id = id;
	c.size = size;
	if (data)
		c.ptr = const_cast<uint8_t *>(data);
	else
		c.value = value;
	v4l2_ext_controls cs = {};
	cs.count = 1;
	cs.controls = &c;
	return !xioctl(fd, VIDIOC_S_EXT_CTRLS, &cs);
}

/* A queue of one MMAP buffer on a multiplanar node. */
struct MpBuffer {
	v4l2_plane planes[4] = {};
	v4l2_buffer buf = {};
	Map maps[4];
	/* What the driver set */
	uint32_t strides[4] = {}, sizes[4] = {};

	/* \a wantStrides, \a wantSizes: the layout it must be, if known */
	bool setup(int fd, uint32_t type, unsigned int width, unsigned int height,
		   uint32_t fourcc, unsigned int n, const uint32_t *wantStrides,
		   const uint32_t *wantSizes, std::string *error)
	{
		v4l2_format f = {};
		f.type = type;
		f.fmt.pix_mp.width = width;
		f.fmt.pix_mp.height = height;
		f.fmt.pix_mp.pixelformat = fourcc;
		CHECK(!xioctl(fd, VIDIOC_S_FMT, &f), "ICP S_FMT");
		errno = EINVAL;
		CHECK(f.fmt.pix_mp.width == width && f.fmt.pix_mp.height == height &&
			      f.fmt.pix_mp.pixelformat == fourcc && f.fmt.pix_mp.num_planes == n,
		      "ICP format refused");
		for (unsigned int i = 0; i < n; i++) {
			strides[i] = f.fmt.pix_mp.plane_fmt[i].bytesperline;
			sizes[i] = f.fmt.pix_mp.plane_fmt[i].sizeimage;
			CHECK(!wantStrides ||
				      (strides[i] == wantStrides[i] && sizes[i] == wantSizes[i]),
			      "ICP plane layout");
		}
		v4l2_requestbuffers req = {};
		req.count = 1;
		req.type = type;
		req.memory = V4L2_MEMORY_MMAP;
		CHECK(!xioctl(fd, VIDIOC_REQBUFS, &req), "ICP REQBUFS");
		buf.type = type;
		buf.memory = V4L2_MEMORY_MMAP;
		buf.length = n;
		buf.m.planes = planes;
		CHECK(!xioctl(fd, VIDIOC_QUERYBUF, &buf), "ICP QUERYBUF");
		for (unsigned int i = 0; i < n; i++) {
			errno = EINVAL;
			CHECK(planes[i].length >= sizes[i], "ICP plane length");
			CHECK(maps[i].map(fd, planes[i].length, planes[i].m.mem_offset),
			      "ICP mmap");
		}
		return true;
	}
};

/* QBUF the capture then the output buffer, wait, DQBUF both. */
bool runOne(int fd, v4l2_buffer *cap, v4l2_buffer *out, std::string *error)
{
	CHECK(!xioctl(fd, VIDIOC_QBUF, cap), "QBUF capture");
	CHECK(!xioctl(fd, VIDIOC_QBUF, out), "QBUF output");
	pollfd p = { fd, POLLIN, 0 };
	int ret = poll(&p, 1, 5000);
	if (!ret)
		errno = ETIMEDOUT;
	CHECK(ret == 1, "ICP frame");
	CHECK(!xioctl(fd, VIDIOC_DQBUF, out), "DQBUF output");
	CHECK(!xioctl(fd, VIDIOC_DQBUF, cap), "DQBUF capture");
	errno = EIO;
	CHECK(!((out->flags | cap->flags) & V4L2_BUF_FLAG_ERROR), "ICP error buffer");
	return true;
}

bool streamOn(int fd, uint32_t output, uint32_t capture, std::string *error)
{
	int type = output;
	CHECK(!xioctl(fd, VIDIOC_STREAMON, &type), "STREAMON output");
	type = capture;
	CHECK(!xioctl(fd, VIDIOC_STREAMON, &type), "STREAMON capture");
	return true;
}

} /* namespace */

/*
 * Both nodes, open and streaming with one buffer per queue. The kernel keeps
 * the firmware sessions (and the ICP powered) until the nodes are closed.
 */
struct Session {
	bool twice = false;
	uint32_t outputYSize() const { return ySize() * (twice ? 4 : 1); }

	/* The picture in the ICP: the full frame or a smaller sensor's own size */
	unsigned int width = kWidth, height = kHeight;
	uint32_t rawStride = kRawStride, rawFormat = V4L2_PIX_FMT_SGRBG10P;

	Fd bps, ipe, dmabuf[4];
	MpBuffer src, dst;
	/* The multi-pass node: its input is the BPS capture buffer. */
	MpBuffer stillIn, stillOut;
	bool multipass = false;
	Map srcMap, dstMap;
	v4l2_buffer in = {}, out = {};
	uint32_t stride = kWidth, size = 0;
	bool zeroCopy = true;
	bool ipeIq = true;
	bool gicScale = false;
	bool gicNoise = false;	/* its noise filter can be off */

	bool open(std::string *error);
	bool openStill(std::string *error);
	bool setIpe(const std::vector<uint8_t> &records, std::string *error);
	bool run(const uint8_t *raw, std::vector<uint8_t> payload, uint32_t modulesOff,
		 const std::vector<uint8_t> &ipeRecords, uint8_t *y, uint8_t *uv,
		 std::string *error);

	bool native() const { return width != kWidth; }
	bool full() const
	{
		return (width == 9248 && height == 6936) || (width == 6528 && height == 4896);
	}
	uint32_t rawSize() const { return rawStride * height; }
	uint32_t ySize() const { return width * height; }
};

bool Session::open(std::string *error)
{
	const std::string bpsNode = findNode("qcom-icp-bps");
	const std::string ipeNode = findNode(multipass ? kStillName : "qcom-icp-ipe");
	errno = ENODEV;
	CHECK(!bpsNode.empty() && !ipeNode.empty(), "ICP nodes");

	bps.fd = ::open(bpsNode.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
	CHECK(bps.fd >= 0, "open BPS");
	v4l2_query_ext_ctrl scale = {};
	scale.id = kGicScale;
	gicScale = !xioctl(bps.fd, VIDIOC_QUERY_EXT_CTRL, &scale);
	/* Both full-resolution layouts also have a -nopnr counterpart. */
	v4l2_query_ext_ctrl off = {};
	off.id = kModulesOff;
	gicNoise = (width == kWidth || width == 4000 || full()) &&
		   !xioctl(bps.fd, VIDIOC_QUERY_EXT_CTRL, &off) &&
		   (off.maximum & camssbps::kGicNoiseOff);

	if (full() && (!gicScale || !gicNoise)) {
		*error = "missing full-resolution BPS controls";
		return false;
	}
	const uint32_t inSize = rawSize();
	if (!src.setup(bps.fd, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, width, height, rawFormat,
		       1, &rawStride, &inSize, error) ||
	    !dst.setup(bps.fd, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, width, height, kBpsPyr, 4,
		       native() ? nullptr : kCapStrides, native() ? nullptr : kCapSizes,
		       error) ||
	    !streamOn(bps.fd, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
		      V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, error))
		return false;

	/* One IPE frame per BPS capture plane 0. */
	ipe.fd = ::open(ipeNode.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
	CHECK(ipe.fd >= 0, "open IPE");
	if (multipass)
		return openStill(error);

	v4l2_query_ext_ctrl tdl = {};
	tdl.id = kIpeTdl;
	ipeIq = !xioctl(ipe.fd, VIDIOC_QUERY_EXT_CTRL, &tdl);

	for (uint32_t type : { V4L2_BUF_TYPE_VIDEO_OUTPUT, V4L2_BUF_TYPE_VIDEO_CAPTURE }) {
		v4l2_format f = {};
		f.type = type;
		f.fmt.pix.width = kWidth;
		f.fmt.pix.height = kHeight;
		f.fmt.pix.pixelformat = V4L2_PIX_FMT_NV12;
		f.fmt.pix.field = V4L2_FIELD_NONE;
		f.fmt.pix.bytesperline = stride;
		CHECK(!xioctl(ipe.fd, VIDIOC_S_FMT, &f), "IPE S_FMT");
		errno = EINVAL;
		CHECK(f.fmt.pix.width == kWidth && f.fmt.pix.height == kHeight &&
			      f.fmt.pix.bytesperline >= kWidth,
		      "IPE format refused");
		stride = f.fmt.pix.bytesperline;
		size = f.fmt.pix.sizeimage;
	}
	errno = EINVAL;
	CHECK(size >= size_t{ stride } * kHeight * 3 / 2, "IPE size");

	/* K2c imports the BPS stride; older modules round it up, so copy. */
	zeroCopy = stride == kWidth;
	for (v4l2_buffer *b : { &in, &out }) {
		b->type = b == &in ? V4L2_BUF_TYPE_VIDEO_OUTPUT : V4L2_BUF_TYPE_VIDEO_CAPTURE;
		b->memory = b == &in && zeroCopy ? V4L2_MEMORY_DMABUF : V4L2_MEMORY_MMAP;
		v4l2_requestbuffers req = {};
		req.count = 1;
		req.type = b->type;
		req.memory = b->memory;
		CHECK(!xioctl(ipe.fd, VIDIOC_REQBUFS, &req), "IPE REQBUFS");
		CHECK(!xioctl(ipe.fd, VIDIOC_QUERYBUF, b), "IPE QUERYBUF");
	}
	CHECK(dstMap.map(ipe.fd, out.length, out.m.offset), "IPE mmap");
	if (zeroCopy) {
		v4l2_exportbuffer exp = {};
		exp.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
		exp.flags = O_CLOEXEC;
		CHECK(!xioctl(bps.fd, VIDIOC_EXPBUF, &exp), "BPS EXPBUF");
		dmabuf[0].fd = exp.fd;
		in.m.fd = exp.fd;
		in.length = kNv12Size;
	} else {
		CHECK(srcMap.map(ipe.fd, in.length, in.m.offset), "IPE mmap");
	}
	return streamOn(ipe.fd, V4L2_BUF_TYPE_VIDEO_OUTPUT, V4L2_BUF_TYPE_VIDEO_CAPTURE,
			error);
}

/* The BPS capture planes go in as they are; the output is one NV12 buffer. */
bool Session::openStill(std::string *error)
{
	const uint32_t scale = twice ? 2 : 1;
	const uint32_t nv12Stride = width * scale, nv12Size = outputYSize() * 3 / 2;
	v4l2_format f = {};
	f.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	f.fmt.pix_mp.width = width;
	f.fmt.pix_mp.height = height;
	f.fmt.pix_mp.pixelformat = kBpsPyr;
	/* Kernels before the smaller sizes have the one format. */
	CHECK(!xioctl(ipe.fd, native() ? VIDIOC_S_FMT : VIDIOC_G_FMT, &f), "IPE format");
	errno = EINVAL;
	CHECK(f.fmt.pix_mp.width == width && f.fmt.pix_mp.height == height &&
		      f.fmt.pix_mp.pixelformat == kBpsPyr && f.fmt.pix_mp.num_planes == 4,
	      "IPE still format");
	for (unsigned int i = 0; i < 4; i++)
		CHECK(f.fmt.pix_mp.plane_fmt[i].bytesperline == dst.strides[i] &&
			      f.fmt.pix_mp.plane_fmt[i].sizeimage == dst.sizes[i],
		      "IPE plane layout");
	if (!stillOut.setup(ipe.fd, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, width * scale, height * scale,
			    V4L2_PIX_FMT_NV12, 1, &nv12Stride, &nv12Size, error))
		return false;

	v4l2_requestbuffers req = {};
	req.count = 1;
	req.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	req.memory = V4L2_MEMORY_DMABUF;
	CHECK(!xioctl(ipe.fd, VIDIOC_REQBUFS, &req), "IPE REQBUFS");
	stillIn.buf.type = req.type;
	stillIn.buf.memory = req.memory;
	stillIn.buf.length = 4;
	stillIn.buf.m.planes = stillIn.planes;
	for (unsigned int i = 0; i < 4; i++) {
		v4l2_exportbuffer exp = {};
		exp.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
		exp.plane = i;
		exp.flags = O_CLOEXEC;
		CHECK(!xioctl(bps.fd, VIDIOC_EXPBUF, &exp), "BPS EXPBUF");
		dmabuf[i].fd = exp.fd;
		stillIn.planes[i].m.fd = exp.fd;
		stillIn.planes[i].length = dst.planes[i].length;
	}
	return streamOn(ipe.fd, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
			V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, error);
}

/* Records of ipe_params.py: u32 control id, u32 size, payload. */
bool Session::setIpe(const std::vector<uint8_t> &records, std::string *error)
{
	errno = EINVAL;
	for (size_t at = 0; at < records.size();) {
		uint32_t head[2];
		CHECK(records.size() - at >= sizeof(head), "IPE records");
		memcpy(head, records.data() + at, sizeof(head));
		at += sizeof(head);
		CHECK(head[1] >= 4 && head[1] <= records.size() - at, "IPE record size");
		int32_t value = 0;
		const uint8_t *data = records.data() + at;
		if (head[0] == kIpeStages) {
			memcpy(&value, data, sizeof(value));
			data = nullptr;
		}
		CHECK(setControl(ipe.fd, head[0], value, data, data ? head[1] : 0),
		      "IPE control " + std::to_string(head[0]));
		at += head[1];
	}
	return true;
}

bool Session::run(const uint8_t *raw, std::vector<uint8_t> payload, uint32_t modulesOff,
		  const std::vector<uint8_t> &ipeRecords, uint8_t *y, uint8_t *uv,
		  std::string *error)
{
	if (payload.size() != camssbps::kParamsSize + (native() ? camssbps::kGicRadiusSize : 0)) {
		*error = "wrong BPS payload size";
		return false;
	}
	if (!ipeIq && !ipeRecords.empty())
		std::cerr << "a52q still: IPE node without IQ controls, passthrough\n";
	else if (!setIpe(ipeRecords, error))
		return false;

	if (gicNoise)
		CHECK(setControl(bps.fd, kModulesOff, modulesOff, nullptr, 0), "BPS MODULES_OFF control");
	else if (modulesOff & camssbps::kGicNoiseOff)
		memset(payload.data() + camssbps::kGicNoiseStrengthAt, 0, sizeof(uint16_t));

	uint32_t mask;
	memcpy(&mask, payload.data(), sizeof(mask));
	for (unsigned int i = 0; i < 14; i++)
		CHECK(setControl(bps.fd, kCidBase + 1 + i, 0, payload.data() + kBlocks[i].at,
				 kBlocks[i].size),
		      "BPS block control " + std::to_string(i + 1));
	if (gicScale)
		CHECK(setControl(bps.fd, kGicScale, 0, payload.data() + kGicScaleAt, 8),
		      "BPS GIC scale control");
	else
		mask &= ~camssbps::kGicScaleBlock;
	if (mask & camssbps::kGicRadiusBlock)
		CHECK(setControl(bps.fd, kGicRadius, 0, payload.data() + camssbps::kParamsSize,
				 camssbps::kGicRadiusSize),
		      "BPS GIC radius control");
	CHECK(setControl(bps.fd, kCidBase, mask, nullptr, 0), "BPS BLOCKS control");

	memcpy(src.maps[0].data(), raw, rawSize());
	src.planes[0].bytesused = rawSize();
	if (!runOne(bps.fd, &dst.buf, &src.buf, error))
		return false;

	if (multipass) {
		for (unsigned int i = 0; i < 4; i++)
			stillIn.planes[i].bytesused = dst.sizes[i];
		if (!runOne(ipe.fd, &stillOut.buf, &stillIn.buf, error))
			return false;
		errno = EIO;
		CHECK((!twice && !full()) || (stillOut.planes[0].bytesused == stillOut.sizes[0] &&
				 !stillOut.planes[0].data_offset), "short full-size picture");
		memcpy(y, stillOut.maps[0].data(), outputYSize());
		memcpy(uv, stillOut.maps[0].data() + outputYSize(), outputYSize() / 2);
		return true;
	}

	if (!zeroCopy)
		for (unsigned int row = 0; row < kHeight * 3 / 2; row++)
			memcpy(srcMap.data() + size_t{ row } * stride,
			       dst.maps[0].data() + size_t{ row } * kWidth, kWidth);
	in.bytesused = size;
	if (!runOne(ipe.fd, &out, &in, error))
		return false;

	for (unsigned int row = 0; row < kHeight * 3 / 2; row++) {
		uint8_t *to = row < kHeight ? y + size_t{ row } * kWidth
					    : uv + size_t{ row - kHeight } * kWidth;
		memcpy(to, dstMap.data() + size_t{ row } * stride, kWidth);
	}
	return true;
}

namespace {

bool readFile(const std::string &path, std::vector<uint8_t> *out)
{
	std::ifstream f(path, std::ios::binary);
	if (!f)
		return false;
	out->assign(std::istreambuf_iterator<char>(f), {});
	return true;
}

std::string cacheDir(std::string *error)
{
	std::string dir = env("LIBCAMERA_A52Q_CACHE", "");
	if (dir.empty()) {
		std::string base = env("XDG_CACHE_HOME", "");
		if (base.empty()) {
			base = env("HOME", "");
			if (base.empty()) {
				*error = "no HOME for the tuning cache";
				return {};
			}
			base += "/.cache";
			mkdir(base.c_str(), 0700);
		}
		dir = base + "/libcamera-a52q";
	}
	mkdir(dir.c_str(), 0700);
	return dir;
}

/* python3 -B <tools>/SCRIPT ARGS; the caller judges success by the output file. */
bool runPython(const std::string &script, std::vector<std::string> args, std::string *error)
{
	args.insert(args.begin(), { "python3", "-B",
				    env("LIBCAMERA_A52Q_TOOLS", A52Q_TOOLS_DIR) + "/" + script });
	std::vector<char *> argv;
	for (std::string &a : args)
		argv.push_back(a.data());
	argv.push_back(nullptr);

	pid_t pid;
	int status = 0;
	int ret = posix_spawnp(&pid, "python3", nullptr, nullptr, argv.data(), environ);
	if (ret) {
		*error = std::string("python3: ") + strerror(ret);
		return false;
	}
	/* ECHILD: the application reaps children; the output file decides. */
	while (waitpid(pid, &status, 0) < 0 && errno == EINTR)
		;
	if (!WIFEXITED(status) || WEXITSTATUS(status)) {
		*error = script + " failed";
		return false;
	}
	return true;
}

/* The cache file \a version of the sensor's tuning file, by its size and time. */
std::string cachePath(const Sensor &sensor, const std::string &version, std::string *error)
{
	const std::string tuning = tuningPath(sensor);
	struct stat st;
	if (stat(tuning.c_str(), &st)) {
		*error = tuning + ": " + strerror(errno);
		return {};
	}
	const std::string dir = cacheDir(error);
	if (dir.empty())
		return {};
	return dir + "/tuning-" + sensor.model + "-" + std::to_string(st.st_size) + "-" +
	       std::to_string(st.st_mtime) + "-" + version;
}

/*
 * Cached tables for the tuning file, converted on first use. The scripts read
 * A52Q_TUNING_VARIANT (cameras/samsung/nodes.py) to choose the tuning nodes. For
 * the other sensors the module's shading record is part of the tables.
 */
std::string tables(const Sensor &sensor, std::string *error)
{
	const std::string tuning = tuningPath(sensor);
	std::string cache =
		cachePath(sensor, "v5-" + env("A52Q_TUNING_VARIANT", "thirdparty"), error);
	if (cache.empty())
		return {};
	std::vector<std::string> args = { tuning };
	std::string record;
	if (&sensor != &kMainSensor) {
		struct stat module;
		args.insert(args.begin(), "tables");
		record = tuning.substr(0, tuning.rfind('/') + 1) + "sec2qc-lsc-" +
			 sensor.model + ".bin";
		if (!access(record.c_str(), R_OK) && !stat(record.c_str(), &module))
			cache += "-module-" + std::to_string(module.st_mtime);
		else
			record.clear();
	}
	cache += ".txt";
	if (!access(cache.c_str(), R_OK))
		return cache;

	std::string tmp = cache + "." + std::to_string(getpid());
	args.push_back(tmp);
	if (!record.empty())
		args.push_back(record);
	if (!runPython(sensor.converter, args, error) ||
	    rename(tmp.c_str(), cache.c_str())) {
		unlink(tmp.c_str());
		*error = "tuning conversion failed: " + *error;
		return {};
	}
	return cache;
}

/* The main module's lens shading calibration, empty without one */
std::vector<uint8_t> moduleShading()
{
	const std::string path = env("LIBCAMERA_A52Q_QC_LSC", "/var/lib/a52q-camera/sec2qc-lsc.bin");
	std::vector<uint8_t> lsc;
	if (!readFile(path, &lsc))
		std::cerr << "a52q still: no " << path
			  << ", lens shading without the module's calibration\n";
	return lsc;
}

} /* namespace */

bool loadFullSizeBps(const Sensor &sensor, camssbps::BpsParams *params, std::string *error)
{
	const bool main = &sensor == &kMainSensor;
	const std::string variant = env("A52Q_TUNING_VARIANT", "thirdparty");
	*params = {};
	if ((!main && &sensor != &kFrontSensor) || (variant != "thirdparty" && variant != "samsung")) {
		*error = "unsupported full-size sensor or tuning variant";
		return false;
	}
	const std::string tuning = tuningPath(sensor);
	const std::string cache = cachePath(sensor, "full-v3-" + variant + ".txt", error);
	if (cache.empty())
		return false;

	camssbps::BpsParams next;
	auto load = [&](const std::string &path) {
		std::vector<uint8_t> text;
		return readFile(path, &text) && next.loadTuning(std::string(text.begin(), text.end())) &&
		       next.matchesFullSize(sensor.width * 2, sensor.height * 2);
	};
	if (!load(cache)) {
		/* Keep concurrent conversions separate. Publish only validated tables. */
		std::string dir = cache + ".XXXXXX";
		if (!mkdtemp(dir.data())) {
			*error = "full-size tuning cache unavailable";
			return false;
		}
		const std::string tmp = dir + "/tables";
		const bool ok = runPython("cameras/cams4/still.py", { "full-tables", tuning, tmp }, error) &&
				load(tmp) && !rename(tmp.c_str(), cache.c_str());
		unlink(tmp.c_str());
		rmdir(dir.c_str());
		if (!ok) {
			*error = "full-size tuning conversion failed";
			return false;
		}
	}

	/* Both tables are independent of calibration. Read the unit's own
	 * record on each load, retaining the tuning-only path if absent. */
	const std::string record = main ? env("LIBCAMERA_A52Q_QC_LSC", "/var/lib/a52q-camera/sec2qc-lsc.bin")
					: tuning.substr(0, tuning.rfind('/') + 1) + "sec2qc-lsc-imx616.bin";
	if (!access(record.c_str(), F_OK) || errno != ENOENT) {
		std::vector<uint8_t> block;
		if (!readFile(record, &block) || !next.loadQcLsc(block)) {
			*error = "invalid full-size QC LSC block";
			return false;
		}
	}
	*params = std::move(next);
	return true;
}

bool enlargementAvailable(const Sensor &sensor, bool fullInput)
{
	if (&sensor != &kMainSensor && &sensor != &kFrontSensor)
		return false;

	/* The output queue selects the input mode, per file handle. No streaming. */
	Fd ipe;
	const std::string node = findNode(kStillName);
	if (node.empty())
		return false;
	ipe.fd = ::open(node.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
	if (ipe.fd < 0)
		return false;
	v4l2_format f = {};
	f.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	auto &pix = f.fmt.pix_mp;
	const unsigned int width = sensor.width * (fullInput ? 2 : 1);
	const unsigned int height = sensor.height * (fullInput ? 2 : 1);
	pix.width = width;
	pix.height = height;
	pix.pixelformat = kBpsPyr;
	if (xioctl(ipe.fd, VIDIOC_S_FMT, &f) || pix.width != width ||
	    pix.height != height || pix.pixelformat != kBpsPyr || pix.num_planes != 4)
		return false;

	f = {};
	f.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	pix.width = sensor.width * 2;
	pix.height = sensor.height * 2;
	pix.pixelformat = V4L2_PIX_FMT_NV12;
	return !xioctl(ipe.fd, VIDIOC_TRY_FMT, &f) &&
	       pix.width == sensor.width * 2 && pix.height == sensor.height * 2 &&
	       pix.num_planes == 1 && pix.pixelformat == V4L2_PIX_FMT_NV12 &&
	       pix.plane_fmt[0].bytesperline == sensor.width * 2 &&
	       pix.plane_fmt[0].sizeimage == sensor.nv12Size() * 4;
}

bool photoTables(std::string *base, std::vector<uint8_t> *lsc, std::string *error)
{
	/* mf3 can contain the single gamma curve from an older exporter. */
	*base = cachePath(kMainSensor, "mf4", error);
	if (base->empty())
		return false;
	*lsc = moduleShading();

	const char *const names[] = { ".raws", ".merged", ".ipe" };
	auto complete = [&names](const std::string &prefix) {
		for (const char *name : names) {
			const std::string path = prefix + name;
			struct stat st;
			if (lstat(path.c_str(), &st) || !S_ISREG(st.st_mode) ||
			    !st.st_size || access(path.c_str(), R_OK))
				return false;
		}
		return true;
	};
	if (complete(*base))
		return true;

	/* Separate concurrent jobs, including those in the same process. */
	std::string dir = *base + ".XXXXXX";
	if (!mkdtemp(dir.data())) {
		*error = "tuning cache: " + std::string(strerror(errno));
		return false;
	}
	const std::string tmp = dir + "/photo";
	bool ok = runPython("cameras/multiframe/mf_export.py",
			    { "--lux-rows", tuningPath(kMainSensor), tmp }, error);
	if (ok && !complete(tmp)) {
		*error = "incomplete photo tables";
		ok = false;
	}
	for (const char *name : names) {
		if (ok && rename((tmp + name).c_str(), (*base + name).c_str())) {
			*error = strerror(errno);
			ok = false;
		}
		unlink((tmp + name).c_str());
	}
	rmdir(dir.c_str());
	if (!ok)
		*error = "tuning conversion failed: " + *error;
	return ok;
}

static void appendIpeTriggers(std::vector<std::string> &args, const camssbps::Shot &shot)
{
	for (double v : { shot.gain, shot.lux, shot.cct, shot.drcGain }) {
		std::ostringstream s;
		s.imbue(std::locale::classic());
		s << std::setprecision(17) << v;
		args.push_back(s.str());
	}
}

bool fullSizeIpeControls(const Sensor &sensor, const camssbps::Shot &shot,
			 std::vector<uint8_t> *records, std::string *error)
{
	records->clear();
	if (&sensor != &kMainSensor && &sensor != &kFrontSensor) {
		*error = "unsupported full-size IPE sensor";
		return false;
	}

	std::string dir = cacheDir(error);
	if (dir.empty())
		return false;

	/* Several shots may be converting in the same process. */
	dir += "/ipe-full.XXXXXX";
	if (!mkdtemp(dir.data())) {
		*error = "full-size IPE temporary directory unavailable";
		return false;
	}
	const std::string out = dir + "/controls";
	std::vector<std::string> args = { "full-ipe", tuningPath(sensor), out, sensor.model };
	appendIpeTriggers(args, shot);
	bool ok = runPython("cameras/cams4/still.py", args, error) &&
		  readFile(out, records) && records->size() >= 12;
	if (ok) {
		/* STAGES must end the stream even if a reaper hid a child failure.
		 * 21 records, or 18 without TF_PARAMS, TF_REGS and TF_REFINEMENT. */
		uint32_t tail[3];
		memcpy(tail, records->data() + records->size() - sizeof(tail), sizeof(tail));
		const bool tf = tail[2] & 0x80;
		ok = tail[0] == kIpeStages && tail[1] == sizeof(uint32_t) &&
		     (tf ? records->size() == 20582
			 : &sensor == &kFrontSensor && records->size() == 19726);
	}
	unlink(out.c_str());
	rmdir(dir.c_str());
	if (!ok) {
		records->clear();
		if (error->empty())
			*error = "missing or incomplete full-size IPE controls";
	}
	return ok;
}

bool ipeControls(const camssbps::Shot &shot, std::vector<uint8_t> *records,
		 std::string *error, bool multipass, const Sensor &sensor)
{
	const bool main = &sensor == &kMainSensor;
	const std::string dir = cacheDir(error);
	if (dir.empty())
		return false;

	const std::string out = dir + "/ipe." + std::to_string(getpid());
	std::vector<std::string> args = { tuningPath(sensor), out };
	if (!main || multipass)
		args.insert(args.begin(), main ? "--still" : "ipe");
	appendIpeTriggers(args, shot);
	const bool ok = runPython(main ? "cameras/ipe/ipe_params.py" : sensor.converter,
				  args, error) &&
			readFile(out, records) && !records->empty();
	unlink(out.c_str());
	if (!ok && error->empty())
		*error = "no IPE controls";
	return ok;
}

const Sensor kMainSensor = {
	"s5kgw1p", "com.samsung.tuned.lsi_s5kgw1p.bin", "LIBCAMERA_A52Q_TUNING",
	"cameras/bps/still/ipa/convert_tuning.py", kWidth, kHeight, kRawStride, false,
};

#define A52Q_CONVERTER "cameras/cams4/still.py"

const Sensor kUwSensor = {
	"s5k3l6xx", "com.samsung.tuned.lsi_s5k3l6.bin", "LIBCAMERA_A52Q_TUNING_UW",
	A52Q_CONVERTER, 4000, 3000, 5008, false,
};

const Sensor kFrontSensor = {
	"imx616", "com.samsung.tuned.sony_imx616.bin", "LIBCAMERA_A52Q_TUNING_FRONT",
	A52Q_CONVERTER, 3264, 2448, 4080, true,
};

/* Both are GC5035s: the DT label names the macro one "gc5035_macro". */
const Sensor kDepthSensor = {
	"gc5035", "com.samsung.tuned.lsi_gc5035.bin", "LIBCAMERA_A52Q_TUNING_DEPTH",
	A52Q_CONVERTER, 2576, 1932, 3232, false,
};

const Sensor kMacroSensor = {
	"gc5035_macro", "com.samsung.tuned.lsi_gc5035_macro.bin", "LIBCAMERA_A52Q_TUNING_MACRO",
	A52Q_CONVERTER, 2576, 1932, 3232, false,
};

const Sensor *findSensor(const std::string &model)
{
	for (const Sensor *s : { &kMainSensor, &kUwSensor, &kFrontSensor,
				 &kDepthSensor, &kMacroSensor })
		if (model == s->model)
			return s;
	return nullptr;
}

void padRaw(const Sensor &sensor, const uint8_t *raw, uint8_t *frame)
{
	const int w = sensor.width, h = sensor.height;
	const int padX = sensor.padX(), padY = sensor.padY();
	/* about the edge pixel: keeps the CFA phase */
	auto mirror = [](int i, int n) { return i < 0 ? -i : i >= n ? 2 * (n - 1) - i : i; };
	std::vector<uint8_t> line(w * 5 / 4);
	std::vector<uint16_t> px(w);

	for (int y = 0; y < static_cast<int>(kHeight); y++) {
		/* The source is often uncached: copy each line once. */
		memcpy(line.data(), raw + size_t{ sensor.rawStride } * mirror(y - padY, h),
		       line.size());
		for (int x = 0; x < w; x++)
			px[x] = line[x / 4 * 5 + x % 4] << 2 |
				(line[x / 4 * 5 + 4] >> 2 * (x % 4) & 3);
		uint8_t *to = frame + size_t{ kRawStride } * y;
		for (int x = 0; x < static_cast<int>(kWidth); x += 4, to += 5) {
			to[4] = 0;
			for (int i = 0; i < 4; i++) {
				const uint16_t v = px[mirror(x + i - padX, w)];
				to[i] = v >> 2;
				to[4] |= (v & 3) << 2 * i;
			}
		}
	}
}

void cropNv12(const Sensor &sensor, const uint8_t *nv12, uint8_t *y, uint8_t *uv)
{
	/* NV12 crops at even columns: rggb keeps one mirrored column. */
	const size_t left = sensor.padX() & ~1U, top = sensor.padY();
	for (size_t row = 0; row < sensor.height; row++)
		memcpy(y + row * sensor.width,
		       &nv12[(top + row) * kWidth + left], sensor.width);
	for (size_t row = 0; row < sensor.height / 2; row++)
		memcpy(uv + row * sensor.width,
		       &nv12[kYSize + (top / 2 + row) * kWidth + left], sensor.width);
}

bool available(const Sensor &sensor)
{
	if (env("LIBCAMERA_A52Q_HW", "1") == "0" || findNode("qcom-icp-bps").empty() ||
	    findNode("qcom-icp-ipe").empty())
		return false;

	const std::string tuning = tuningPath(sensor);
	if (!access(tuning.c_str(), R_OK))
		return true;

	/* Asked at every configuration */
	static std::string told;
	if (told != tuning)
		std::cerr << "a52q still: no " << tuning << ", photos without BPS and IPE\n";
	told = tuning;
	return false;
}

double luxIndex(double exposureUs, double gain)
{
	const double index = std::log(exposureUs * 1000.0 * gain) / std::log(1.03) - 285.0;
	return std::clamp(index, 1.0, 999.0);
}

void rgbToNv12(const uint8_t *src, size_t srcStride, unsigned int srcWidth,
	       unsigned int srcHeight, bool bgr, uint8_t *y, uint8_t *uv,
	       unsigned int width, unsigned int height)
{
	const unsigned int ri = bgr ? 0 : 2, bi = 2 - ri;
	std::vector<uint8_t> line(size_t{ srcWidth } * 4);
	/* ponytail: scalar CPU loop, only the fallback when the ICP fails */
	for (unsigned int row = 0; row < height; row++) {
		/* The source is often uncached: copy each line once. */
		memcpy(line.data(), src + size_t{ std::min(row, srcHeight - 1) } * srcStride,
		       line.size());
		uint8_t *yOut = y + size_t{ row } * width;
		uint8_t *uvOut = uv + size_t{ row / 2 } * width;
		for (unsigned int col = 0; col < width; col++) {
			const uint8_t *p = &line[size_t{ std::min(col, srcWidth - 1) } * 4];
			const int r = p[ri], g = p[1], b = p[bi];
			yOut[col] = (77 * r + 150 * g + 29 * b + 128) >> 8;
			if (row & 1 || col & 1)
				continue;
			uvOut[col] = std::clamp(((-43 * r - 85 * g + 128 * b + 128) >> 8) + 128, 0, 255);
			uvOut[col + 1] = std::clamp(((128 * r - 107 * g - 21 * b + 128) >> 8) + 128, 0, 255);
		}
	}
}

Still::Still() = default;
Still::~Still() = default;

void Still::close()
{
	session_.reset();
}

bool processFullSize(const Sensor &sensor, const camssbps::BpsParams &params,
		     const camssbps::Shot &shot, const uint8_t *raw, size_t rawBytes,
		     uint8_t *y, size_t yBytes, uint8_t *uv, size_t uvBytes,
		     std::string *error)
{
	Session frame;
	frame.width = sensor.width * 2;
	frame.height = sensor.height * 2;
	frame.rawStride = (frame.width * 10 / 8 + 15) & ~15U;
	frame.rawFormat = sensor.rggb ? V4L2_PIX_FMT_SRGGB10P : V4L2_PIX_FMT_SGRBG10P;
	frame.multipass = true;
	if ((&sensor != &kMainSensor && &sensor != &kFrontSensor) ||
	    !params.matchesFullSize(frame.width, frame.height) || !shot.lsc.empty() ||
	    !raw || !y || !uv || rawBytes != frame.rawSize() ||
	    yBytes < frame.ySize() || uvBytes < frame.ySize() / 2) {
		*error = "native still needs matching mode-0 tables and full-size planes";
		return false;
	}
	auto payload = params.payload(shot, true);
	if (payload.empty()) {
		*error = "no native BPS parameters";
		return false;
	}
	std::vector<uint8_t> records;
	return fullSizeIpeControls(sensor, shot, &records, error) && !records.empty() &&
	       frame.open(error) &&
	       frame.run(raw, std::move(payload), params.modulesOff(shot), records, y, uv, error);
}

bool Still::load(std::string *error, const Sensor &sensor, bool native)
{
	if (loaded_ && sensor_ == &sensor)
		return true;
	loaded_ = false;
	sensor_ = &sensor;

	const std::string cache = tables(sensor, error);
	std::vector<uint8_t> text;
	if (cache.empty())
		return false;
	if (!readFile(cache, &text) ||
	    !params_.loadTuning(std::string(text.begin(), text.end()))) {
		*error = "bad tuning tables " + cache;
		unlink(cache.c_str());
		return false;
	}
	/* The QC LSC block is the main module's calibration. */
	if (&sensor == &kMainSensor) {
		const std::vector<uint8_t> lsc = moduleShading();
		if (!lsc.empty() && !params_.loadQcLsc(lsc)) {
			*error = "bad QC LSC block";
			return false;
		}
	}
	native_ = params_.hasNative() &&
		  env("LIBCAMERA_A52Q_NATIVE", native ? "1" : "0") != "0";
	loaded_ = true;
	return true;
}

/* One frame through the nodes, which are opened in its size when they are not. */
bool Still::run(const uint8_t *raw, const std::vector<uint8_t> &payload, uint32_t modulesOff,
		const std::vector<uint8_t> &ipe, bool multipass, uint8_t *y,
		uint8_t *uv, std::string *error, bool twice)
{
	if (session_ && (session_->twice != twice || session_->multipass != multipass))
		close();
	bool ok = true;
	if (!session_) {
		session_ = std::make_unique<Session>();
		session_->multipass = multipass;
		session_->twice = twice;
		if (native_) {
			session_->width = sensor_->width;
			session_->height = sensor_->height;
			session_->rawStride = sensor_->rawStride;
			if (sensor_->rggb)
				session_->rawFormat = V4L2_PIX_FMT_SRGGB10P;
		}
		ok = session_->open(error);
	}
	ok = ok && session_->run(raw, payload, modulesOff, ipe, y, uv, error);
	if (!ok)
		session_.reset();
	return ok;
}

bool Still::process(const uint8_t *raw, const camssbps::Shot &shot, uint8_t *y,
		    uint8_t *uv, std::string *error, bool twice)
{
	if (broken_) {
		*error = "ICP disabled after an earlier failure";
		return false;
	}
	if (!load(error, *sensor_))
		return false;

	const std::vector<uint8_t> payload = params_.payload(shot);
	if (payload.empty()) {
		*error = "no BPS parameters for this shot";
		return false;
	}
	const uint32_t modulesOff = params_.modulesOff(shot);

	std::vector<uint8_t> ipe;
	if (twice) {
		/* A padded fallback or a one-pass IPE would leave part of the output empty. */
		if (sensor_ != &kMainSensor && !(sensor_ == &kFrontSensor && native_)) {
			*error = "no enlargement for this sensor layout";
			return false;
		}
		return ipeControls(shot, &ipe, error, true, *sensor_) &&
		       run(raw, native_ ? params_.payload(shot, true) : payload,
			   modulesOff, ipe, true, y, uv, error, true);
	}
	if (native_) {
		if (!session_)
			std::cerr << "a52q still: " << sensor_->model << " " << sensor_->width
				  << "x" << sensor_->height << ", multi-pass IPE\n";
		if (ipeControls(shot, &ipe, error, true, *sensor_) &&
		    run(raw, params_.payload(shot, true), modulesOff, ipe, true, y, uv, error))
			return true;
		std::cerr << "a52q still: " << *error
			  << ", back to the padded frame without IPE settings\n";
		session_.reset();
		native_ = false;
		ipe.clear();
		error->clear();
	}

	/*
	 * Not a device failure: the caller falls back, the ICP stays usable.
	 * Main sensor only: a padded picture has the wrong size for the others'
	 * settings, they keep the IPE passthrough.
	 */
	const std::string mode = env("LIBCAMERA_A52Q_IPE", "1");
	const bool iq = sensor_ == &kMainSensor && mode != "0";
	const char *const *const firmware =
		std::find_if(std::begin(kStillFirmware), std::end(kStillFirmware),
			     [](const char *path) { return !access(path, R_OK); });
	const bool multipass = iq && mode == "multi" && !findNode(kStillName).empty() &&
			       firmware != std::end(kStillFirmware);
	if (!session_)
		std::cerr << "a52q still: "
			  << (multipass ? std::string("multi-pass IPE, ") + *firmware
			      : mode == "multi" ? "one-pass IPE, no multi-pass node or template"
						: "one-pass IPE") << "\n";
	if (iq && !ipeControls(shot, &ipe, error, multipass))
		return false;

	/* A smaller sensor goes through a padded frame and a cropped NV12. */
	const bool padded = sensor_->width != kWidth;
	std::vector<uint8_t> frame(padded ? kRawSize : 0), nv12(padded ? kNv12Size : 0);
	if (padded)
		padRaw(*sensor_, raw, frame.data());

	if (!run(padded ? frame.data() : raw, payload, modulesOff, ipe, multipass,
		 padded ? nv12.data() : y, padded ? nv12.data() + kYSize : uv, error)) {
		broken_ = true;
		return false;
	}
	if (!padded)
		return true;
	cropNv12(*sensor_, nv12.data(), y, uv);
	return true;
}

} /* namespace camssstill */
