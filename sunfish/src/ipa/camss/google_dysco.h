/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Dynamic shading colour (DysCo) of the stock Pixel camera, as a float32 port
 *
 * Re-estimates the colour part of the lens shading mesh every frame from the
 * 24x32 tintless statistics: the statistics are turned into log(R/G) and
 * log(B/G) maps, the base shading table is added, the gradients are fitted to
 * two learned tint fields and integrated to a smooth log tint map, which
 * rewrites the R and B planes of the 13x17 mesh. The parameter block comes
 * from the owner's phone (gen-private-google-3a.py); it is not in the tree.
 *
 * Standard C++ only, so that the host tests build it without libcamera.
 */

#pragma once

#include <array>
#include <optional>
#include <stddef.h>
#include <stdint.h>

namespace libcamera::ipa::camss::google {

constexpr unsigned int kDyscoParamsSize = 0x3550;
constexpr unsigned int kDyscoRows = 24;
constexpr unsigned int kDyscoCols = 32;
constexpr unsigned int kDyscoNodes = 13 * 17;

/* One cell of the tintless statistics, in the layout the IFE writes (0x20 bytes) */
struct DyscoCell {
	uint32_t sum[4];	/* R, Gr, Gb, B */
	uint16_t count[4];
	uint16_t saturated[4];
};
static_assert(sizeof(DyscoCell) == 0x20, "unexpected statistics cell size");

/* The frame's view of the sensor: full size, then offset and size of the crop */
struct DyscoCrop {
	float fullWidth, fullHeight;
	float x, y;
	float width, height;
};

/* Mesh planes in the stock order R, Gr, Gb, B; unity is 1.0 */
using DyscoMesh = std::array<std::array<float, kDyscoNodes>, 4>;

class Dysco
{
public:
	/*
	 * \a params is the 0x3550 byte block of the sensor, \a crop the frame's.
	 * \a turned: the sensor is read out half a turn from the stock readout,
	 * which the learned fields belong to.
	 */
	bool configure(const uint8_t *params, const DyscoCrop &crop, bool turned = false);
	void reset();

	/*
	 * Compute the mesh for \a base from \a cells. Returns false, and leaves
	 * \a out and the filters alone, if the result is not finite.
	 */
	bool process(const DyscoCell *cells, const DyscoMesh &base, DyscoMesh *out);

	/*
	 * What the stock LSC module writes for the tuning mesh \a mesh: the
	 * result of process(), the tuning mesh if that fails, and without
	 * \a cells (white balance locked) the tuning mesh times the last
	 * correction.
	 */
	void apply(const DyscoCell *cells, DyscoMesh *mesh);

private:
	static constexpr unsigned int kFit = 24 * 31 + 23 * 32;

	struct Params {
		float lo, hi, saturation, gradientScale, clamp;
		uint32_t gauss;
		float changeScale, baseGain;
		uint32_t temporal;
		float utab[kDyscoNodes], vtab[kDyscoNodes];
	};

	Params p_ = {};
	float basisU_[kFit] = {};
	float basisV_[kFit] = {};
	bool configured_ = false;
	bool turned_ = false;

	/* Filter state */
	float filtU_ = 0, filtV_ = 0;
	float stateU_[kDyscoNodes] = {}, stateV_[kDyscoNodes] = {};
	/* The last result over its tuning mesh */
	std::optional<DyscoMesh> correction_;
};

} /* namespace libcamera::ipa::camss::google */
