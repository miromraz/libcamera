/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Stock's per-frame IFE settings of a sensor's full mode, which feed the IPE:
 * the part "ife" of the tuning tree (cameras/a52q12/export-tree.py, for the
 * other cameras cameras/cams4/export-tree.py).
 * Ports of the Python generators cameras/ife/ife_modules.py calls, which
 * reproduce the recorded IFE programs of the stock viewfinder from the 3A
 * values of the same request.
 */

#pragma once

#include <array>
#include <stdint.h>
#include <vector>

#include "../camss_isp.h"
#include "ipe_tree.h"

namespace libcamera::camssipe {

class StockIfe
{
public:
	/* Stock's 3A values of the frame the settings are for */
	struct Shot {
		double gain = 1.0;	/* of the SAFE exposure */
		double lux = 300.0;	/* index */
		double cct = 5000.0;
		double drc = 1.0;	/* LONG / SHORT sensitivity */
		/* The part of the SHORT exposure the sensor could not do */
		double digitalGain = 1.0;
		double predictiveGain = 1.0;
		std::array<double, 3> wb{ 1.0, 1.0, 1.0 };	/* R, G, B */
	};

	/* Throws std::runtime_error if \a tuning is no tree with IFE tables. */
	explicit StockIfe(const std::vector<uint8_t> &tuning);

	/*
	 * All blocks but the lens shading. Throws on values stock rejects.
	 * With \a alone there is no IPE behind the IFE: its colour correction and
	 * final curve go into the IFE's blocks of the same kind. Stock's own IFE
	 * curve is one the IPE's tone mapping undoes.
	 */
	camss::IspParams params(const Shot &shot, bool alone = false) const;

	/* The full picture of the sensor the tuning is for */
	unsigned int width() const { return size_.at(0); }
	unsigned int height() const { return size_.at(1); }

private:
	Tree tree_;
	/* The main camera's: picture, and the noise filter's radii */
	std::vector<double> size_{ 4624, 3468 };
	std::vector<double> radii_{ 0.0f, 0.4f, 0.6f, 0.8f, 1.0f };
};

} /* namespace libcamera::camssipe */
