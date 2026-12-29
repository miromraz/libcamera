/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Sensor frame length (VBLANK) writes against the exposure
 */

#pragma once

#include <algorithm>
#include <iterator>
#include <map>
#include <optional>
#include <stdint.h>

#include <linux/v4l2-controls.h>

#include <libcamera/controls.h>

namespace libcamera::camss {

/*
 * queueParams() consumes only the last overdue gain. Keep it even
 * while the previous update is busy, along with all future changes.
 */
inline void trimDigitalSchedule(std::map<uint32_t, double> &schedule,
				uint32_t nextFrame, bool live)
{
	if (!live) {
		schedule.clear();
		return;
	}

	auto future = schedule.upper_bound(nextFrame);
	if (future != schedule.begin())
		schedule.erase(schedule.begin(), std::prev(future));
}

/*
 * The sensor \a controls as at the default VBLANK, from the \a vblank in
 * effect. The drivers bound the exposure maximum by the current frame, which
 * an earlier process may have left long. Resetting VBLANK instead would
 * disturb a camera that another process is streaming.
 */
inline ControlInfoMap atDefaultVblank(const ControlInfoMap &controls, int32_t vblank)
{
	auto blank = controls.find(V4L2_CID_VBLANK);
	auto exposure = controls.find(V4L2_CID_EXPOSURE);
	if (blank == controls.end() || exposure == controls.end())
		return controls;

	const ControlInfo &info = exposure->second;
	int32_t max = info.max().get<int32_t>() + blank->second.def().get<int32_t>() - vblank;
	ControlInfoMap::Map map(controls.begin(), controls.end());
	map[exposure->first] = ControlInfo(info.min(),
					   ControlValue(std::max(max, info.min().get<int32_t>())),
					   info.def());
	return ControlInfoMap(std::move(map), controls.idmap());
}

/* A failed void IPA IPC call leaves its output list untouched. */
inline bool hasStartControls(const ControlList &list)
{
	return list.contains(V4L2_CID_EXPOSURE) && list.contains(V4L2_CID_ANALOGUE_GAIN);
}

/*
 * Write the start sensor controls \a ctrls, VBLANK first: the sensor bounds
 * the exposure by the frame length, a longer exposure needs the longer frame.
 */
template<typename Sensor>
int setVblankFirst(Sensor *sensor, ControlList *ctrls)
{
	if (ctrls->contains(V4L2_CID_VBLANK)) {
		ControlList vblank(sensor->controls());
		vblank.set(V4L2_CID_VBLANK, ctrls->get(V4L2_CID_VBLANK));
		int ret = sensor->setControls(&vblank);
		if (ret)
			return ret;
	}

	return sensor->setControls(ctrls);
}

/*
 * DelayedControls writes the VBLANK of a push, first, with the exposure of
 * the previous push. A VBLANK write clamps the exposure to the new frame
 * (IMX363 and IMX355 drivers), so a shorter frame would cut that exposure: on
 * hardware the last long frame before a decrease came out at the short
 * frame's exposure. Keep the frame of the last push for one more frame.
 */
class VblankHold
{
public:
	/* Start from \a initial, the sensor controls in effect (DelayedControls::get(0)) */
	void reset(const ControlList &initial)
	{
		last_.reset();
		if (initial.contains(V4L2_CID_VBLANK))
			last_ = initial.get(V4L2_CID_VBLANK).get<int32_t>();
	}

	/*
	 * Give \a push the VBLANK of the last push if its own is shorter, and
	 * return the shorter one, to push at the next frame start.
	 */
	std::optional<int32_t> hold(ControlList *push)
	{
		if (!push->contains(V4L2_CID_VBLANK))
			return std::nullopt;

		int32_t vblank = push->get(V4L2_CID_VBLANK).get<int32_t>();
		std::optional<int32_t> later;
		if (last_ && vblank < *last_) {
			push->set(V4L2_CID_VBLANK, *last_);
			later = vblank;
		}
		last_ = vblank;
		return later;
	}

private:
	std::optional<int32_t> last_;
};

} /* namespace libcamera::camss */
