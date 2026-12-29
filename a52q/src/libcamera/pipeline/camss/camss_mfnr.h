/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * A photo merged from 3 or 5 raws of the same exposure in the ICP, as the
 * Samsung app makes it in low light (stock: MFNR). The jobs, their order and
 * their buffers are those of the recorded stock photo (linux-a52q
 * cameras/multiframe/README.md, section 2), the nodes those of
 * kernel-r7/REVIEW25.md, section 1.5:
 *
 *	raw i -> BPS -> pyramid i, registration image i
 *	pyramid 0 -> IPE prefilter -> average
 *	average, pyramid i warped onto raw 0 -> IPE merge -> average (last: merged)
 *	merged -> BPS -> pyramid -> IPE final -> NV12
 *
 * Every call blocks for its jobs. After an error only close() and begin() are
 * of use; the caller makes the photo from raw 0.
 */
#pragma once

#include <array>
#include <functional>
#include <memory>
#include <stdint.h>
#include <string>
#include <vector>

#include "../simple/camss_bps.h"
#include "ipe_photo.h"

namespace camssmf {

class Mfnr
{
public:
	using Warp = std::array<double, 9>;
	/*
	 * register_mf() on the luma of two registration images: where a
	 * position in that of raw 0 lies in that of the new raw.
	 */
	using Align = std::function<bool(int first, int next, Warp *warp, std::string *error)>;
	/* For the test: the video node by its name, and ioctl() */
	using Open = std::function<int(const std::string &name)>;
	using Ioctl = std::function<int(int fd, unsigned long request, void *arg)>;

	/* What begin() takes, in MB */
	static constexpr unsigned int kMemory = 180;
	/* One output buffer grows from 24.05 to 96.22 MB. */
	static constexpr unsigned int kEnlargedMemory = kMemory + 73;

	explicit Mfnr(Align align, Open open = {}, Ioctl ioctl = {});
	~Mfnr();

	/* The files of mf_export.py and the module's shading calibration or nothing */
	bool load(const std::string &base, const std::vector<uint8_t> &lsc, std::string *error);
	bool loaded() const { return photo_ != nullptr; }

	/* Open the nodes and allocate everything the photo needs. */
	bool begin(unsigned int frames, const camssbps::Shot &shot, std::string *error, bool twice = false);
	/* Where to write the next raw (SGRBG10P, stride 5792) before add() */
	uint8_t *input();
	/* One raw more. After the last one the merged picture is there. */
	bool add(std::string *error);
	bool merged() const { return session_ && count_ == frames_; }
	/* The photo, 4624 x 3468 or 9248 x 6936 if begin requested twice. */
	bool finish(uint8_t *y, uint8_t *uv, std::string *error);
	/* Close the nodes and free the buffers. */
	void close();

private:
	struct Session;

	Align align_;
	Open open_;
	Ioctl ioctl_;
	camssbps::BpsParams raws_, mergedParams_;
	std::unique_ptr<libcamera::camssipe::Photo> photo_;
	std::unique_ptr<Session> session_;
	camssbps::Shot shot_ = {};
	unsigned int frames_ = 0;
	unsigned int count_ = 0;
};

} /* namespace camssmf */
