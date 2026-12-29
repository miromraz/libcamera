/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * The camss VBLANK start order and hold, through the real DelayedControls,
 * against a mock sensor that clamps the exposure to the frame like the
 * IMX363 and IMX355 drivers (VBLANK write -> exposure range update), and the
 * init() controls with a VBLANK left long.
 */
#include <algorithm>
#include <cerrno>
#include <cstdarg>
#include <cstring>
#include <iostream>
#include <map>
#include <optional>
#include <sys/ioctl.h>
#include <sys/syscall.h>
#include <unistd.h>
#include <vector>

#include <linux/v4l2-controls.h>
#include <linux/videodev2.h>

#include "libcamera/internal/delayed_controls.h"
#include "libcamera/internal/v4l2_device.h"

#include "camss_vblank.h"
#include "test.h"

using namespace libcamera;

namespace {

constexpr int32_t kHeight = 3000;
constexpr int32_t kMargin = 10;
constexpr int32_t kVblankDefault = 100;

int mockFd = -1;
/* Driver control values, and the values last written to them */
std::map<uint32_t, int32_t> values;
std::map<uint32_t, int32_t> requested;

/* The IPA's frame for an exposure: the shortest that holds it (sensorCodes()). */
int32_t frameFor(int32_t exposure)
{
	return std::max(kVblankDefault, exposure + kMargin - kHeight);
}

class MockSensor : public V4L2Device
{
public:
	MockSensor() : V4L2Device("memfd-vblank-hold") {}
	~MockSensor() { close(); mockFd = -1; }
	int init()
	{
		UniqueFD file = test::createTemporaryFile();
		if (!file.isValid())
			return -ENOMEM;
		mockFd = file.get();
		values = { { V4L2_CID_EXPOSURE, 1000 }, { V4L2_CID_VBLANK, kVblankDefault } };
		requested = values;
		return setFd(std::move(file));
	}

protected:
	std::string logPrefix() const override { return "MockVblankSensor"; }
};

} /* namespace */

extern "C" int ioctl(int fd, unsigned long request, ...) noexcept
{
	va_list args;
	va_start(args, request);
	void *argument = va_arg(args, void *);
	va_end(args);
	if (fd != mockFd)
		return syscall(SYS_ioctl, fd, request, argument);
	if (request == VIDIOC_QUERY_EXT_CTRL) {
		auto *control = static_cast<v4l2_query_ext_ctrl *>(argument);
		uint32_t previous = control->id & ~(V4L2_CTRL_FLAG_NEXT_CTRL |
						    V4L2_CTRL_FLAG_NEXT_COMPOUND);
		for (const auto &[id, value] : values) {
			if (id <= previous)
				continue;
			*control = {};
			control->id = id;
			control->type = V4L2_CTRL_TYPE_INTEGER;
			std::strcpy(reinterpret_cast<char *>(control->name), "Mock scalar");
			control->minimum = 1;
			control->maximum = 65535;
			control->step = 1;
			control->default_value = value;
			control->elem_size = sizeof(int32_t);
			control->elems = 1;
			return 0;
		}
		errno = EINVAL;
		return -1;
	}
	if (request == VIDIOC_G_EXT_CTRLS) {
		auto *controls = static_cast<v4l2_ext_controls *>(argument);
		for (unsigned int i = 0; i < controls->count; i++)
			controls->controls[i].value = values[controls->controls[i].id];
		return 0;
	}
	if (request == VIDIOC_S_EXT_CTRLS) {
		/*
		 * In control ID order, as the V4L2 control framework: every
		 * write leaves the exposure clamped to the frame.
		 */
		auto *controls = static_cast<v4l2_ext_controls *>(argument);
		std::map<uint32_t, int32_t> batch;
		for (unsigned int i = 0; i < controls->count; i++)
			batch[controls->controls[i].id] = controls->controls[i].value;
		for (const auto &[id, value] : batch) {
			values[id] = requested[id] = value;
			values[V4L2_CID_EXPOSURE] = std::min(values[V4L2_CID_EXPOSURE],
							     kHeight + values[V4L2_CID_VBLANK] - kMargin);
		}
		return 0;
	}
	errno = ENOTTY;
	return -1;
}

/*
 * The VBLANKs pushed for the IPA's (none: no update), merged as
 * frameStarted() does, without a start value.
 */
static std::vector<int32_t> pushes(const std::vector<std::optional<int32_t>> &ipa)
{
	camss::VblankHold hold;
	std::optional<int32_t> pending;
	std::vector<int32_t> out;
	for (const std::optional<int32_t> &vblank : ipa) {
		if (vblank)
			pending = vblank;
		if (!pending)
			continue;
		ControlList push;
		push.set(V4L2_CID_VBLANK, *pending);
		pending = hold.hold(&push);
		out.push_back(push.get(V4L2_CID_VBLANK).get<int32_t>());
	}
	return out;
}

#define CHECK(c) do { if (!(c)) { std::cerr << "line " << __LINE__ << ": " << #c << std::endl; return TestFail; } } while (0)

class CamssVblankHoldTest : public Test
{
	int run() override
	{
		std::map<uint32_t, double> schedule;
		for (uint32_t frame = 0; frame < 108000; ++frame) {
			schedule[frame + 2] = 1.0 + frame % 4;
			camss::trimDigitalSchedule(schedule, frame, true);
			CHECK(schedule.size() <= 3);
			if (frame >= 2)
				CHECK(schedule.at(frame) == 1.0 + (frame - 2) % 4);
		}
		camss::trimDigitalSchedule(schedule, 108000, false);
		CHECK(schedule.empty());

		MockSensor sensor;
		CHECK(!sensor.init());

		ControlList reply;
		CHECK(!camss::hasStartControls(reply));
		reply.set(V4L2_CID_EXPOSURE, 1000);
		CHECK(!camss::hasStartControls(reply));
		reply.set(V4L2_CID_ANALOGUE_GAIN, 0);
		CHECK(camss::hasStartControls(reply));

		/* Start: a long exposure from the default frame (setVblankFirst()). */
		ControlList start(sensor.controls());
		start.set(V4L2_CID_EXPOSURE, 5000);
		start.set(V4L2_CID_VBLANK, frameFor(5000));
		CHECK(!camss::setVblankFirst(&sensor, &start));
		CHECK(values == requested);
		CHECK(values[V4L2_CID_EXPOSURE] == 5000);

		/* Streaming, as startStatistics() and frameStarted(), pipeline delays. */
		DelayedControls delayed(&sensor, {
			{ V4L2_CID_EXPOSURE, { 2, false } },
			{ V4L2_CID_VBLANK, { 3, true } },
		});
		delayed.reset();
		camss::VblankHold hold;
		hold.reset(delayed.get(0));

		/*
		 * IPA exposure per frame start (none: no update). The first drops
		 * below the start exposure (the hold needs the start VBLANK),
		 * then rises, falls with and without updates after the fall,
		 * and settles short.
		 */
		const std::vector<std::optional<int32_t>> ipa{
			1000, 1000, 5000, 5000, 6000, 1000, {}, {}, 4000, 2000,
			6000, 1500, 1500, 1000, {}, {}, {}, {}
		};
		std::optional<ControlList> pending;
		std::vector<std::pair<int32_t, int32_t>> state;
		for (uint32_t sequence = 0; sequence < ipa.size(); sequence++) {
			if (ipa[sequence]) {
				ControlList update(sensor.controls());
				update.set(V4L2_CID_EXPOSURE, *ipa[sequence]);
				update.set(V4L2_CID_VBLANK, frameFor(*ipa[sequence]));
				if (pending)
					pending->merge(update, ControlList::MergePolicy::OverwriteExisting);
				else
					pending = update;
			}
			if (pending) {
				std::optional<int32_t> later = hold.hold(&*pending);
				CHECK(delayed.push(*pending));
				pending.reset();
				if (later) {
					pending = ControlList(sensor.controls());
					pending->set(V4L2_CID_VBLANK, *later);
				}
			}
			CHECK(!delayed.applyControlsWithStatus(sequence));
			/*
			 * After each frame start the sensor holds the exposure
			 * last written, not cut by a frame written with or after
			 * it. A cut within one frame start that the exposure
			 * write then replaces is harmless.
			 */
			if (values != requested) {
				std::cerr << "frame " << sequence << ": exposure "
					  << values[V4L2_CID_EXPOSURE] << ", written "
					  << requested[V4L2_CID_EXPOSURE] << std::endl;
				return TestFail;
			}
			state.emplace_back(values[V4L2_CID_EXPOSURE], values[V4L2_CID_VBLANK]);
		}

		/*
		 * VBLANK goes a frame ahead of the exposure: after each frame
		 * start it holds the exposure in effect and the one written at
		 * the next, and no more. So a shorter frame comes exactly one
		 * frame after the last long exposure, and does not stick.
		 */
		for (size_t i = 0; i + 1 < state.size(); i++) {
			int32_t want = std::max(frameFor(state[i].first),
						frameFor(state[i + 1].first));
			if (state[i].second != want) {
				std::cerr << "frame " << i << ": exposure " << state[i].first
					  << " then " << state[i + 1].first << ", VBLANK "
					  << state[i].second << ", expected " << want << std::endl;
				return TestFail;
			}
		}
		CHECK(state.back() == std::make_pair(1000, kVblankDefault));

		/* Falling ramps lag one frame and do not stick. */
		CHECK(pushes({ 100, 50, 80 }) == std::vector<int32_t>({ 100, 100, 80 }));
		CHECK(pushes({ 100, 80, 60, {} }) == std::vector<int32_t>({ 100, 100, 80, 60 }));

		return initControls();
	}

	/* atDefaultVblank(): init() controls with a VBLANK left long. */
	int initControls()
	{
		const ControlId exposure(V4L2_CID_EXPOSURE, "Exposure", "sensor",
					 ControlTypeInteger32, ControlId::Direction::In);
		const ControlId vblank(V4L2_CID_VBLANK, "Vertical Blanking", "sensor",
				       ControlTypeInteger32, ControlId::Direction::In);
		ControlIdMap ids = { { exposure.id(), &exposure }, { vblank.id(), &vblank } };
		/* 66.67 ms frame left by an earlier process: VBLANK 3600, default 100 */
		ControlInfoMap stale({
			{ &exposure, ControlInfo(4, kHeight + 3600 - kMargin, 1600) },
			{ &vblank, ControlInfo(20, 60000, kVblankDefault) },
		}, ids);

		ControlInfoMap fixed = camss::atDefaultVblank(stale, 3600);
		const ControlInfo &info = fixed.at(V4L2_CID_EXPOSURE);
		CHECK(info.min().get<int32_t>() == 4 && info.def().get<int32_t>() == 1600);
		CHECK(kHeight + kVblankDefault - info.max().get<int32_t>() == kMargin);
		CHECK(fixed.at(V4L2_CID_VBLANK).max().get<int32_t>() == 60000);
		CHECK(&fixed.idmap() == &ids);

		/* At the default VBLANK, or without VBLANK, nothing changes. */
		CHECK(camss::atDefaultVblank(fixed, kVblankDefault).at(V4L2_CID_EXPOSURE).max() == info.max());
		ControlInfoMap noVblank({ { &exposure, ControlInfo(4, 5000, 1600) } }, ids);
		CHECK(camss::atDefaultVblank(noVblank, 3600).at(V4L2_CID_EXPOSURE).max().get<int32_t>() == 5000);

		return TestPass;
	}
};

TEST_REGISTER(CamssVblankHoldTest)
