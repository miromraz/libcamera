/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Lens shading correction for the software ISP
 */

#include "lsc.h"

#include <algorithm>

#include <libcamera/base/log.h>

namespace libcamera {

namespace ipa::soft::algorithms {

LOG_DEFINE_CATEGORY(IPASoftLsc)

/**
 * \class Lsc
 * \brief Static lens shading correction mesh
 *
 * Tuning data:
 *   grid: [ columns, rows ]    mesh size, nodes span the sensor active area
 *                              (the full field of view); modes that crop
 *                              get the matching part of the mesh
 *   r, g, b: [ ... ]           columns * rows gains each, row-major, in the
 *                              orientation of the raw frame
 *   fadeGain: [ start, end ]   optional: fade the correction out between
 *                              these analogue gains (less corner noise in
 *                              low light, like the vendor tuning does)
 */
int Lsc::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	auto grid = tuningData["grid"].get<std::vector<uint32_t>>();
	if (!grid || grid->size() != 2 || (*grid)[0] < 2 || (*grid)[1] < 2 ||
	    uint64_t((*grid)[0]) * (*grid)[1] > DebayerParams::kLscMaxNodes) {
		LOG(IPASoftLsc, Error) << "Invalid 'grid'";
		return -EINVAL;
	}
	width_ = (*grid)[0];
	height_ = (*grid)[1];

	const char *names[] = { "r", "g", "b" };
	std::vector<std::vector<double>> tables;
	for (const char *name : names) {
		auto t = tuningData[name].get<std::vector<double>>();
		if (!t || t->size() != width_ * height_) {
			LOG(IPASoftLsc, Error)
				<< "'" << name << "' needs " << width_ * height_
				<< " gains";
			return -EINVAL;
		}
		tables.push_back(std::move(*t));
	}

	gains_.resize(width_ * height_);
	for (unsigned int i = 0; i < gains_.size(); i++)
		gains_[i] = RGB<float>({ static_cast<float>(tables[0][i]),
					 static_cast<float>(tables[1][i]),
					 static_cast<float>(tables[2][i]) });

	auto fade = tuningData["fadeGain"].get<std::vector<double>>();
	if (fade) {
		if (fade->size() != 2 || (*fade)[0] >= (*fade)[1]) {
			LOG(IPASoftLsc, Error) << "Invalid 'fadeGain'";
			return -EINVAL;
		}
		fadeStart_ = (*fade)[0];
		fadeEnd_ = (*fade)[1];
	}

	return 0;
}

int Lsc::configure(IPAContext &context,
		   [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	/*
	 * The tuning mesh covers the active area, the frame covers the
	 * analogue crop of the configured mode. Resample the mesh over the
	 * crop so that its nodes span the frame again (bilinear, same node
	 * count). Binning does not matter, both rectangles are in pixel
	 * array units.
	 */
	const IPACameraSensorInfo &info = context.sensorInfo;
	const Size &area = info.activeAreaSize;
	const Rectangle &crop = info.analogCrop;
	double x0 = 0.0, y0 = 0.0, sx = 1.0, sy = 1.0;

	if (!area.isNull() && !crop.isNull() &&
	    crop.x >= 0 && crop.y >= 0 &&
	    static_cast<unsigned int>(crop.x) + crop.width <= area.width &&
	    static_cast<unsigned int>(crop.y) + crop.height <= area.height) {
		x0 = static_cast<double>(crop.x) / area.width;
		y0 = static_cast<double>(crop.y) / area.height;
		sx = static_cast<double>(crop.width) / area.width;
		sy = static_cast<double>(crop.height) / area.height;
	}

	LOG(IPASoftLsc, Debug)
		<< "Mesh window " << crop << " of " << area << ": x "
		<< x0 << "+" << sx << " y " << y0 << "+" << sy;

	mesh_.resize(gains_.size());
	for (unsigned int j = 0; j < height_; j++) {
		double v = (y0 + sy * j / (height_ - 1)) * (height_ - 1);
		unsigned int r = std::min(static_cast<unsigned int>(v), height_ - 2);
		double fy = v - r;

		for (unsigned int i = 0; i < width_; i++) {
			double u = (x0 + sx * i / (width_ - 1)) * (width_ - 1);
			unsigned int c = std::min(static_cast<unsigned int>(u), width_ - 2);
			double fx = u - c;
			RGB<float> &out = mesh_[j * width_ + i];

			for (unsigned int k = 0; k < 3; k++) {
				double top = gains_[r * width_ + c][k] * (1 - fx) +
					     gains_[r * width_ + c + 1][k] * fx;
				double bot = gains_[(r + 1) * width_ + c][k] * (1 - fx) +
					     gains_[(r + 1) * width_ + c + 1][k] * fx;
				out[k] = top * (1 - fy) + bot * fy;
			}
		}
	}

	uploaded_ = false;
	return 0;
}

void Lsc::prepare(IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  [[maybe_unused]] IPAFrameContext &frameContext,
		  DebayerParams *params)
{
	/* The mesh persists in private IPA parameters; write it after configure. */
	if (!uploaded_) {
		std::copy(mesh_.begin(), mesh_.end(), params->lscGains.begin());
		params->lscWidth = width_;
		params->lscHeight = height_;
		params->lscSeq = ++seq_;
		uploaded_ = true;
	}

	float strength = 1.0f;
	if (fadeEnd_ > 0.0)
		strength = std::clamp((fadeEnd_ - context.activeState.agc.again) /
				      (fadeEnd_ - fadeStart_), 0.0, 1.0);
	params->lscStrength = strength;
}

REGISTER_IPA_ALGORITHM(Lsc, "Lsc")

} /* namespace ipa::soft::algorithms */

} /* namespace libcamera */
