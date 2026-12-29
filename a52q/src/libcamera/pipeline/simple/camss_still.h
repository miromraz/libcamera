/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Galaxy A52 4G hardware still path: RAW10 4624x3468 -> qcom-icp-bps ->
 * qcom-icp-ipe -> NV12. No libcamera dependency (shared with a52q-still-replay).
 */
#pragma once

#include <memory>
#include <stddef.h>
#include <stdint.h>
#include <string>
#include <vector>

#include "camss_bps.h"

namespace camssstill {

constexpr unsigned int kWidth = 4624;
constexpr unsigned int kHeight = 3468;
constexpr unsigned int kRawStride = 5792; /* SGRBG10P */
constexpr size_t kRawSize = size_t{ kRawStride } * kHeight;
constexpr size_t kYSize = size_t{ kWidth } * kHeight;
constexpr size_t kNv12Size = kYSize * 3 / 2;

/*
 * A sensor with a hardware still path. The ICP frame is kWidth x kHeight
 * SGRBG10P; a smaller sensor goes through in its own size where the kernel has
 * it (a52q-review26), else it is placed in that frame (rggb: one column off, so
 * that its colours fall on GRBG) and the NV12 cropped back.
 */
struct Sensor {
	const char *model;	/* CameraSensor::model(), matched exactly */
	const char *tuning;	/* file name below /var/lib/a52q-camera */
	const char *tuningEnv;
	const char *converter;	/* below the tools directory */
	unsigned int width, height, rawStride;
	bool rggb;		/* else GRBG */

	size_t rawSize() const { return size_t{ rawStride } * height; }
	size_t ySize() const { return size_t{ width } * height; }
	size_t nv12Size() const { return ySize() * 3 / 2; }
	/* Frame position of sensor pixel (0, 0). */
	unsigned int padX() const { return (kWidth - width) / 4 * 2 + rggb; }
	unsigned int padY() const { return (kHeight - height) / 4 * 2; }
};

extern const Sensor kMainSensor, kUwSensor, kFrontSensor, kDepthSensor, kMacroSensor;

/* nullptr for a camera without a hardware still path. */
const Sensor *findSensor(const std::string &model);

/* \a raw (sensor size) -> kRawSize frame, borders mirrored. */
void padRaw(const Sensor &sensor, const uint8_t *raw, uint8_t *frame);

/* The sensor's picture out of the kNv12Size ICP output. */
void cropNv12(const Sensor &sensor, const uint8_t *nv12, uint8_t *y, uint8_t *uv);

/* /dev/videoN by the name of the video device, or nothing */
std::string findNode(const char *card);

/* Both ICP nodes and the vendor tuning file are there. */
bool available(const Sensor &sensor = kMainSensor);

/* Mode 0 only. Pass kMainSensor or kFrontSensor, then payload(shot, true).
 * Keep this producer separate from the ordinary Still and MFNR instances. */
bool loadFullSizeBps(const Sensor &sensor, camssbps::BpsParams *params, std::string *error);

/* The still IPE accepts an exact 2x NV12 output for this input. */
bool enlargementAvailable(const Sensor &sensor, bool fullInput = false);

/* A single native RAW10 frame. No binned calibration, padding or resize fallback. */
bool processFullSize(const Sensor &sensor, const camssbps::BpsParams &params,
		     const camssbps::Shot &shot, const uint8_t *raw, size_t rawBytes,
		     uint8_t *y, size_t yBytes, uint8_t *uv, size_t uvBytes,
		     std::string *error);

/* Stock AEC lux index estimate, +-18 (cameras/isp/tools/still_iq.py). */
double luxIndex(double exposureUs, double gain);

/*
 * RGB32 (little endian XRGB8888, or XBGR8888 when \a bgr) to full-range BT.601
 * NV12 of kWidth x kHeight. A smaller source has its last column/row repeated.
 */
void rgbToNv12(const uint8_t *src, size_t srcStride, unsigned int srcWidth,
	       unsigned int srcHeight, bool bgr, uint8_t *y, uint8_t *uv,
	       unsigned int width = kWidth, unsigned int height = kHeight);

/*
 * The IPE control records of one shot, from the tuning file (python3). Needs no
 * device; used by Still::process and the replay tool. With \a multipass they are
 * those of the still node (stock multi-pass ANR and TF), the only ones there are
 * for the other sensors.
 */
bool ipeControls(const camssbps::Shot &shot, std::vector<uint8_t> *records,
		 std::string *error, bool multipass = false,
		 const Sensor &sensor = kMainSensor);

/* Sensor mode 0 only, single frame, same-size multi-pass output.
 * Pass the original kMainSensor or kFrontSensor, as for loadFullSizeBps(). */
bool fullSizeIpeControls(const Sensor &sensor, const camssbps::Shot &shot,
			 std::vector<uint8_t> *records, std::string *error);

/*
 * What a photo merged from several raws of the main sensor needs: \a base of
 * the files cameras/multiframe/mf_export.py makes of the tuning file (python3,
 * once, then cached), and the QC LSC block or nothing.
 */
bool photoTables(std::string *base, std::vector<uint8_t> *lsc, std::string *error);

struct Session;

class Still
{
public:
	Still();
	~Still();

	/*
	 * Load the tables converted from the vendor tuning file, converting
	 * them first (python3, once) when the cache file is missing. With
	 * \a native a smaller sensor's frames go through the ICP in their own size;
	 * LIBCAMERA_A52Q_NATIVE=0 or 1 overrides that.
	 */
	bool load(std::string *error, const Sensor &sensor = kMainSensor, bool native = false);

	/* Frames go through in the sensor's own size, until that fails once. */
	bool native() const { return native_; }

	/*
	 * One frame: raw (sensor rawSize) -> y (ySize) + uv (ySize / 2).
	 * With twice, both output planes must have four times that space. The
	 * first frame opens and starts the two ICP nodes, later frames reuse
	 * them. A device failure disables the hardware path for the life of the
	 * process.
	 */
	bool process(const uint8_t *raw, const camssbps::Shot &shot, uint8_t *y,
		     uint8_t *uv, std::string *error, bool twice = false);

	/* Close the ICP nodes, so that the ICP can suspend. */
	void close();

private:
	bool run(const uint8_t *raw, const std::vector<uint8_t> &payload, uint32_t modulesOff,
		 const std::vector<uint8_t> &ipe, bool multipass, uint8_t *y,
		 uint8_t *uv, std::string *error, bool twice = false);

	camssbps::BpsParams params_;
	std::unique_ptr<Session> session_;
	const Sensor *sensor_ = &kMainSensor;
	bool loaded_ = false;
	bool native_ = false;
	bool broken_ = false;
};

} /* namespace camssstill */
