/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * CAMSS AF window selection shared by the pipeline and the IPA
 */

#pragma once

#include <algorithm>
#include <stdint.h>
#include <utility>

#include <libcamera/control_ids.h>
#include <libcamera/controls.h>
#include <libcamera/geometry.h>

namespace libcamera::camss {

/*
 * A window of \a from in the pixels of a picture of all of it, rounding out to
 * whole ones. PIX and the IPE only scale, so this holds for every mode.
 */
inline Rectangle rescaled(const Rectangle &r, const Rectangle &from, const Size &size)
{
	if (r.isNull() || from.isNull())
		return {};

	auto scale = [](int pos, unsigned int length, unsigned int src, unsigned int dst) {
		uint64_t begin = static_cast<uint64_t>(pos) * dst;
		uint64_t end = begin + static_cast<uint64_t>(length) * dst;
		unsigned int left = begin / src;
		unsigned int right = (end + src - 1) / src;
		return std::pair{ static_cast<int>(left), right - left };
	};
	auto [x, w] = scale(r.x - from.x, r.width, from.width, size.width);
	auto [y, h] = scale(r.y - from.y, r.height, from.height, size.height);
	return { x, y, w, h };
}

class AfRegion
{
public:
	explicit AfRegion(const Rectangle &crop = {})
		: crop_(crop)
	{
	}

	Rectangle crop() const { return crop_; }
	bool supported() const { return crop_.width && crop_.height; }
	Rectangle window() const { return enabled_ ? window_ : Rectangle{}; }

	/* AfWindows and AfMetering may arrive separately. One ROI per scan. */
	bool update(const ControlList &list)
	{
		if (!supported())
			return false;

		Rectangle previous = window();
		if (auto mode = list.get(controls::AfMetering)) {
			if (*mode == controls::AfMeteringAuto || *mode == controls::AfMeteringWindows)
				enabled_ = *mode == controls::AfMeteringWindows;
		}
		/* cam gives one rectangle as a scalar, including for AfWindows. */
		if (list.contains(controls::AfWindows.id())) {
			const ControlValue &value = list.get(controls::AfWindows.id());
			if (value.type() == ControlTypeRectangle && value.isArray()) {
				window_ = {};
				for (const Rectangle &rect : value.get<Span<const Rectangle>>()) {
					window_ = intersect(rect);
					if (!window_.isNull())
						break;
				}
			} else if (value.type() == ControlTypeRectangle) {
				window_ = intersect(value.get<Rectangle>());
			}
		}

		return previous != window();
	}

	void report(ControlList *metadata) const
	{
		if (!supported())
			return;

		Rectangle roi = window();
		metadata->set(controls::AfMetering, roi.isNull() ? controls::AfMeteringAuto
							       : controls::AfMeteringWindows);
		metadata->set(controls::AfWindows, Span<const Rectangle>(&roi, roi.isNull() ? 0 : 1));
	}

	/* Pixel coordinates in the current mode */
	Rectangle mapped(const Size &size) const
	{
		return rescaled(window(), crop_, size);
	}

private:
	/* Clip untrusted signed origins and unsigned extents without overflow. */
	Rectangle intersect(const Rectangle &r) const
	{
		int x = std::max(r.x, crop_.x);
		int y = std::max(r.y, crop_.y);
		int64_t right = std::min(int64_t(r.x) + r.width, int64_t(crop_.x) + crop_.width);
		int64_t bottom = std::min(int64_t(r.y) + r.height, int64_t(crop_.y) + crop_.height);
		if (right <= x || bottom <= y)
			return {};

		return { x, y, static_cast<unsigned int>(right - x),
			 static_cast<unsigned int>(bottom - y) };
	}

	Rectangle crop_;
	Rectangle window_;
	bool enabled_ = false;
};

} /* namespace libcamera::camss */
