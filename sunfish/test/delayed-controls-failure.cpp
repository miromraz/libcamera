/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Exercise the real V4L2Device/DelayedControls path without a sensor device. */
#include <array>
#include <cerrno>
#include <cstdarg>
#include <cstring>
#include <deque>
#include <iostream>
#include <map>
#include <sys/ioctl.h>
#include <sys/syscall.h>
#include <unistd.h>
#include <vector>

#include <linux/videodev2.h>

#include <libcamera/base/signal.h>
#include "libcamera/internal/delayed_controls.h"
#include "libcamera/internal/v4l2_device.h"
#include "test.h"

using namespace libcamera;

namespace {
int mockFd = -1;
std::map<uint32_t, int32_t> values;
std::deque<int> faults;
std::vector<std::vector<uint32_t>> writes;
bool getFailure;
constexpr std::array<uint32_t, 3> ids{
	V4L2_CID_BRIGHTNESS, V4L2_CID_CONTRAST, V4L2_CID_SATURATION
};

class MockDevice : public V4L2Device
{
public:
	MockDevice() : V4L2Device("memfd-delayed-controls") {}
	~MockDevice() { close(); mockFd = -1; }
	int init()
	{
		UniqueFD file = test::createTemporaryFile();
		if (!file.isValid())
			return -ENOMEM;
		mockFd = file.get();
		values = { { ids[0], 10 }, { ids[1], 20 }, { ids[2], 30 } };
		faults.clear();
		writes.clear();
		getFailure = false;
		return setFd(std::move(file));
	}

protected:
	std::string logPrefix() const override { return "MockDelayedControls"; }
};

ControlList update(const MockDevice &device)
{
	ControlList controls(device.controls());
	controls.set(ids[0], 100);
	controls.set(ids[1], 110);
	return controls;
}

std::unordered_map<uint32_t, DelayedControls::ControlParams> delays(bool priority)
{
	/* Zero delay tests host I/O/error handling, not physical sensor latency. */
	return { { ids[0], { 0, priority } }, { ids[1], { 0, false } } };
}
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
		for (uint32_t id : ids) {
			if (id <= previous)
				continue;
			*control = {};
			control->id = id;
			control->type = V4L2_CTRL_TYPE_INTEGER;
			std::strcpy(reinterpret_cast<char *>(control->name), "Mock scalar");
			control->minimum = 0;
			control->maximum = 255;
			control->step = 1;
			control->default_value = values[id];
			control->elem_size = sizeof(int32_t);
			control->elems = 1;
			return 0;
		}
		errno = EINVAL;
		return -1;
	}
	if (request == VIDIOC_G_EXT_CTRLS) {
		auto *controls = static_cast<v4l2_ext_controls *>(argument);
		if (getFailure) {
			controls->error_idx = controls->count;
			errno = EIO;
			return -1;
		}
		for (unsigned int i = 0; i < controls->count; i++)
			controls->controls[i].value = values[controls->controls[i].id];
		return 0;
	}
	if (request == VIDIOC_S_EXT_CTRLS) {
		auto *controls = static_cast<v4l2_ext_controls *>(argument);
		std::vector<uint32_t> batch;
		for (unsigned int i = 0; i < controls->count; i++)
			batch.push_back(controls->controls[i].id);
		writes.push_back(batch);
		int fault = 0;
		if (!faults.empty()) {
			fault = faults.front();
			faults.pop_front();
		}
		unsigned int applied = fault == -EIO ? controls->count / 2
				    : fault ? 0 : controls->count;
		for (unsigned int i = 0; i < applied; i++)
			values[controls->controls[i].id] = controls->controls[i].value;
		if (!fault)
			return 0;
		controls->error_idx = fault == -EIO ? applied : controls->count;
		errno = -fault;
		return -1;
	}
	errno = ENOTTY;
	return -1;
}

#define CHECK(condition) do { if (!(condition)) { \
	std::cerr << __LINE__ << ": " << #condition << std::endl; return TestFail; \
} } while (0)

class DelayedControlsFailureTest : public Test
{
	int run() override
	{
		/* Batch success, generic rejection and a partially applied batch. */
		for (int fault : { 0, -EINVAL, -EIO }) {
			MockDevice device;
			CHECK(!device.init());
			DelayedControls controls(&device, delays(false));
			CHECK(!controls.applyControlsWithStatus(0));
			CHECK(writes.empty());
			CHECK(controls.push(update(device)));
			faults.push_back(fault);
			CHECK(controls.applyControlsWithStatus(1) == fault);
			CHECK(writes.size() == 1 && writes[0].size() == 2);
			unsigned int changed = (values[ids[0]] != 10) + (values[ids[1]] != 20);
			CHECK(changed == (fault == -EIO ? 1u : fault ? 0u : 2u));
			/* Failed requested history must not be called applied metadata. */
			CHECK(controls.get(1).get(ids[0]).get<int32_t>() == 100);
			controls.reset();
			CHECK(controls.get(0).get(ids[0]).get<int32_t>() == values[ids[0]]);
			CHECK(controls.get(0).get(ids[1]).get<int32_t>() == values[ids[1]]);
		}

		/* Preserve the first error when a later independent write succeeds. */
		for (auto errors : { std::array<int, 2>{ -EINVAL, 0 },
				    std::array<int, 2>{ 0, -EIO },
				    std::array<int, 2>{ -EINVAL, -EIO } }) {
			MockDevice device;
			CHECK(!device.init());
			DelayedControls controls(&device, delays(true));
			CHECK(!controls.applyControlsWithStatus(0));
			CHECK(controls.push(update(device)));
			faults.assign(errors.begin(), errors.end());
			CHECK(controls.applyControlsWithStatus(1) == (errors[0] ? errors[0] : errors[1]));
			CHECK(writes.size() == 2);
			CHECK(writes[0] == std::vector<uint32_t>{ ids[0] });
			CHECK(writes[1] == std::vector<uint32_t>{ ids[1] });
		}

		/*
		 * amend(): with an exposure-like delay 2 and a VBLANK-like delay
		 * 3, the exposure of the last push is written a frame after it
		 * and takes a new value until then, which applies with that push.
		 */
		{
			MockDevice device;
			CHECK(!device.init());
			DelayedControls controls(&device, { { ids[0], { 2, false } },
							    { ids[1], { 3, true } } });
			ControlList exposure(device.controls());
			exposure.set(ids[0], 100);
			CHECK(!controls.amend(exposure));
			CHECK(!controls.applyControlsWithStatus(0));
			ControlList first(device.controls());
			first.set(ids[0], 50);
			first.set(ids[1], 20);
			CHECK(controls.push(first));
			CHECK(!controls.applyControlsWithStatus(1));
			CHECK(values[ids[0]] == 10);
			/* The frame length of the last push is out: only its value. */
			ControlList longer(device.controls());
			longer.set(ids[0], 120);
			longer.set(ids[1], 40);
			CHECK(!controls.amend(longer));
			exposure.set(ids[1], 20);
			CHECK(controls.amend(exposure));
			CHECK(!controls.applyControlsWithStatus(2));
			CHECK(values[ids[0]] == 100);
			CHECK(controls.get(3).get(ids[0]).get<int32_t>() == 10);
			CHECK(controls.get(4).get(ids[0]).get<int32_t>() == 100);
			CHECK(controls.get(4).get(ids[1]).get<int32_t>() == 20);
		}

		MockDevice device;
		CHECK(!device.init());
		DelayedControls controls(&device, delays(false));
		ControlList untracked(device.controls());
		untracked.set(ids[2], 50);
		CHECK(!controls.push(untracked));
		getFailure = true;
		controls.reset();
		CHECK(!controls.get(0).contains(ids[0]));
		getFailure = false;
		controls.reset();
		CHECK(controls.get(0).get(ids[0]).get<int32_t>() == 10);

		/* Keep the original void signal connection source-compatible. */
		Signal<uint32_t> frame;
		frame.connect(&controls, &DelayedControls::applyControls);
		CHECK(controls.push(update(device)));
		frame.emit(0);
		frame.emit(1);
		CHECK(values[ids[0]] == 100 && values[ids[1]] == 110);
		std::cout << "PASS: real delayed-control writes, partial failures, reset and void signal" << std::endl;
		return TestPass;
	}
};
TEST_REGISTER(DelayedControlsFailureTest)
