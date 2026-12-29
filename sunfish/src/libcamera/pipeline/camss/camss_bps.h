/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * CAMSS BPS still stage: the qcom-icp-bps mem2mem node, raw frames to the IPE
 */

#pragma once

#include <memory>
#include <string>
#include <vector>

#include <libcamera/base/signal.h>
#include <libcamera/base/utils.h>

#include <libcamera/geometry.h>

#include "camss_bps_params.h"

namespace libcamera {

class FrameBuffer;
class V4L2M2MDevice;

namespace camss {

class Bps
{
public:
	Bps(const std::string &deviceNode, BpsParams &&params);
	~Bps();

	/* Open the node for raw frames of \a size and \a stride, -EINVAL if it takes others */
	int open(const Size &size, unsigned int stride);
	void close();

	int start(unsigned int inputCount);
	void stop();

	/*
	 * Process one raw frame into image(). The caller queues the next one
	 * when it is done with the image.
	 */
	int queue(FrameBuffer *raw, const BpsShot &shot);

	/* The gamma encoded NV12 image of the last frame, without row padding */
	FrameBuffer *image() const { return image_.get(); }

	Signal<FrameBuffer *> inputDone;
	/* The image is complete, or not usable */
	Signal<bool> imageDone;
	Signal<> stalled;

private:
	std::string deviceNode_;
	BpsParams params_;
	Size size_;
	std::unique_ptr<V4L2M2MDevice> m2m_;
	std::vector<std::unique_ptr<FrameBuffer>> buffers_;
	std::unique_ptr<FrameBuffer> image_;
	/* For the log */
	utils::time_point queued_;
	unsigned int frames_ = 0;
	utils::Duration maxLatency_;
	utils::Duration totalLatency_;
};

} /* namespace camss */

} /* namespace libcamera */
