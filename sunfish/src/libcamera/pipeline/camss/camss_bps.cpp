/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * CAMSS BPS still stage: the qcom-icp-bps mem2mem node, raw frames to the IPE
 */

#include "camss_bps.h"

#include <algorithm>
#include <chrono>
#include <errno.h>
#include <string.h>
#include <utility>

#include <linux/v4l2-controls.h>

#include <libcamera/base/log.h>

#include <libcamera/controls.h>
#include <libcamera/formats.h>
#include <libcamera/framebuffer.h>

#include "libcamera/internal/framebuffer.h"
#include "libcamera/internal/v4l2_videodevice.h"

namespace libcamera {

LOG_DECLARE_CATEGORY(Camss)

namespace camss {

namespace {

/* include/uapi/linux/qcom-icp-bps.h of the kernel */
constexpr uint32_t kBlocks = V4L2_CID_USER_BASE + 0x1340;
const V4L2PixelFormat kPyramid(v4l2_fourcc('Q', 'B', 'P', 'Y'));

/* The block structs in the order of their controls, which follow kBlocks */
constexpr size_t kBlockSizes[] = {
	8, 12, 12, 28, 44, 208, 392, 1768, 16, 512, 512, 40, 140, 284,
};

/* The first frame may boot the ICP, and the driver recovers a failed one itself. */
constexpr std::chrono::seconds kTimeout{ 10 };

} /* namespace */

Bps::Bps(const std::string &deviceNode, BpsParams &&params)
	: deviceNode_(deviceNode), params_(std::move(params))
{
}

Bps::~Bps()
{
	close();
}

int Bps::open(const Size &size, unsigned int stride)
{
	auto m2m = std::make_unique<V4L2M2MDevice>(deviceNode_);
	int ret = m2m->open();
	if (ret)
		return ret;

	V4L2DeviceFormat raw;
	raw.fourcc = V4L2PixelFormat(V4L2_PIX_FMT_SRGGB10P);
	raw.size = size;
	raw.planesCount = 1;
	raw.planes[0].bpl = stride;
	V4L2DeviceFormat pyramid;
	pyramid.fourcc = kPyramid;
	pyramid.size = size;
	pyramid.planesCount = 4;
	ret = m2m->output()->setFormat(&raw);
	if (!ret)
		ret = m2m->capture()->setFormat(&pyramid);
	if (ret)
		return ret;
	if (raw.fourcc != V4L2PixelFormat(V4L2_PIX_FMT_SRGGB10P) || raw.size != size ||
	    raw.planes[0].bpl != stride || pyramid.fourcc != kPyramid || pyramid.size != size ||
	    pyramid.planesCount != 4 || pyramid.planes[0].bpl != size.width)
		return -EINVAL;

	m2m->output()->bufferReady.connect(this, [this](FrameBuffer *buffer) {
		inputDone.emit(buffer);
	});
	m2m->capture()->bufferReady.connect(this, [this](FrameBuffer *buffer) {
		bool success = buffer->metadata().status == FrameMetadata::FrameSuccess;
		if (success) {
			utils::Duration latency = utils::clock::now() - queued_;
			frames_++;
			maxLatency_ = std::max(maxLatency_, latency);
			totalLatency_ += latency;
		}
		imageDone.emit(success);
	});
	m2m->output()->dequeueTimeout.connect(this, [this]() { stalled.emit(); });
	m2m->output()->setDequeueTimeout(kTimeout);
	size_ = size;
	m2m_ = std::move(m2m);

	return 0;
}

void Bps::close()
{
	image_.reset();
	buffers_.clear();
	m2m_.reset();
}

int Bps::start(unsigned int inputCount)
{
	frames_ = 0;
	maxLatency_ = {};
	totalLatency_ = {};
	int ret = m2m_->output()->importBuffers(inputCount);
	if (ret)
		return ret;
	/* One: the IPE is done with the image before the next frame starts. */
	ret = m2m_->capture()->allocateBuffers(1, &buffers_);
	if (ret < 0)
		return ret;

	const FrameBuffer::Plane &full = buffers_[0]->planes()[0];
	const unsigned int luma = size_.width * size_.height;
	if (full.length < luma * 3 / 2)
		return -EINVAL;
	const std::vector<FrameBuffer::Plane> planes{
		{ full.fd, 0, luma },
		{ full.fd, luma, luma / 2 },
	};
	image_ = std::make_unique<FrameBuffer>(planes);
	Span<FrameMetadata::Plane> metadata = image_->_d()->metadata().planes();
	metadata[0].bytesused = luma;
	metadata[1].bytesused = luma / 2;

	ret = m2m_->output()->streamOn();
	if (ret)
		return ret;

	return m2m_->capture()->streamOn();
}

/* Returns the queued buffers through inputDone and imageDone. */
void Bps::stop()
{
	if (!m2m_)
		return;

	m2m_->capture()->streamOff();
	m2m_->output()->streamOff();
	image_.reset();
	buffers_.clear();
	m2m_->capture()->releaseBuffers();
	m2m_->output()->releaseBuffers();

	if (frames_)
		LOG(Camss, Info) << "BPS frames " << frames_ << ": mean "
				 << totalLatency_.get<std::milli>() / frames_ << " ms, max "
				 << maxLatency_.get<std::milli>() << " ms";
	frames_ = 0;
}

int Bps::queue(FrameBuffer *raw, const BpsShot &shot)
{
	const std::vector<uint8_t> payload = params_.payload(shot);
	if (payload.empty())
		return -EINVAL;

	V4L2VideoDevice *output = m2m_->output();
	const ControlInfoMap &info = output->controls();
	ControlList controls(info);
	uint32_t blocks;
	memcpy(&blocks, payload.data(), sizeof(blocks));
	controls.set(kBlocks, static_cast<int32_t>(blocks));

	size_t at = sizeof(blocks);
	uint32_t id = kBlocks;
	std::vector<uint16_t> values;
	for (size_t size : kBlockSizes) {
		if (info.find(++id) == info.end())
			return -EINVAL;
		values.resize(size / 2);
		memcpy(values.data(), payload.data() + at, size);
		controls.set(id, ControlValue(Span<const uint16_t>(values)));
		at += size;
	}
	static_assert(sizeof(blocks) + 8 + 12 + 12 + 28 + 44 + 208 + 392 + 1768 + 16 + 512 + 512 +
			      40 + 140 + 284 == kBpsParamsSize);

	queued_ = utils::clock::now();
	int ret = output->setControls(&controls);
	if (ret)
		return ret;
	ret = m2m_->capture()->queueBuffer(buffers_[0].get());
	if (ret)
		return ret;

	return output->queueBuffer(raw);
}

} /* namespace camss */

} /* namespace libcamera */
