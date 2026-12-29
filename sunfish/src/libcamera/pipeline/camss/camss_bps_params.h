/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * CAMSS BPS still stage: the control payloads of a frame
 *
 * The settings of the qcom-icp-bps controls (struct qcom_icp_bps_*) from the
 * stock tuning of the sensor. Port of BengalOS cameras/bps (still_capture.py),
 * which is the test reference. The tuning text is made from private vendor
 * data and is never shipped.
 */
#pragma once

#include <array>
#include <map>
#include <stddef.h>
#include <stdint.h>
#include <string>
#include <vector>

#include <libcamera/base/span.h>

namespace libcamera {

namespace camss {

/* The BLOCKS control, then the 14 block structs in the order of their controls */
constexpr size_t kBpsParamsSize = 3980;

struct BpsShot {
	double gain;	/* sensor gain times ISP digital gain */
	double digitalGain;
	double cct;
	std::array<double, 3> wb;	/* R, G, B */
	/* R, Gr, Gb, B meshes of 13 rows by 17 columns, or empty */
	Span<const float> shading;
};

class BpsParams
{
public:
	/* One trigger level: intervals over children, or a vector of values */
	struct Node {
		struct Edge;
		std::vector<Edge> edges;
		std::vector<double> values;
	};

	bool load(const std::string &path);
	bool loaded() const { return !tables_.empty(); }

	/* kBpsParamsSize bytes, or empty on bad input */
	std::vector<uint8_t> payload(const BpsShot &shot) const;

private:
	static constexpr size_t kShadingGains = 4 * 17 * 13;

	std::map<std::string, Node> tables_;
};

struct BpsParams::Node::Edge {
	double lo, hi;
	Node child;
};

} /* namespace camss */

} /* namespace libcamera */
