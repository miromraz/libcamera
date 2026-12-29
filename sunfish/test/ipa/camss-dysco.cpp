/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Self-check of the DysCo port with a synthetic parameter block. The
 * bit-level checks against the stock library run on the private vectors
 * (docs/camera/dysco-impl-20261217.md).
 */

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iostream>
#include <vector>

#include "google_dysco.h"

using namespace libcamera::ipa::camss::google;

int main()
{
	std::vector<uint8_t> block(kDyscoParamsSize, 0);
	auto put = [&](unsigned int off, float v) { memcpy(&block[off], &v, 4); };
	put(0x4, 0.01f);	/* low */
	put(0x8, 0.99f);	/* high */
	put(0xc, 1.0f);		/* saturation ratio */
	put(0x10, 1.0f);	/* gradient weight scale */
	put(0x14, 0.5f);	/* residue clamp */
	put(0x1c, 1.0f);	/* change scale */
	put(0x20, 1.0f);	/* base temporal gain */

	Dysco dysco;
	if (!dysco.configure(block.data(), { 4032, 3024, 0, 0, 4032, 3024 })) {
		std::cerr << "configure failed" << std::endl;
		return 1;
	}

	/* A uniform grey frame has no tint to remove: unity in, unity out. */
	std::vector<DyscoCell> cells(kDyscoRows * kDyscoCols);
	for (DyscoCell &cell : cells) {
		for (unsigned int c = 0; c < 4; c++) {
			cell.sum[c] = 1000 * 100;
			cell.count[c] = 100;
		}
	}

	DyscoMesh base, out;
	for (auto &plane : base)
		plane.fill(1.0f);

	if (!dysco.process(cells.data(), base, &out)) {
		std::cerr << "process rejected a uniform frame" << std::endl;
		return 1;
	}
	for (const auto &plane : out)
		for (float v : plane)
			if (!(std::fabs(v - 1.0f) < 1e-4f)) {
				std::cerr << "uniform frame changed the mesh: " << v << std::endl;
				return 1;
			}

	/* One side redder than the other, on a mesh with a slope */
	for (unsigned int i = 0; i < cells.size(); i++) {
		cells[i].sum[0] = 100 * (1000 + 20 * (i % kDyscoCols) + 3 * (i / kDyscoCols));
		cells[i].sum[3] = 100 * (1400 - 5 * (i % kDyscoCols));
	}
	for (unsigned int n = 0; n < kDyscoNodes; n++)
		base[0][n] = 1.5f + 0.01f * (n % 17);
	dysco.reset();
	DyscoMesh mesh = base;
	dysco.apply(cells.data(), &mesh);
	dysco.reset();
	if (!dysco.process(cells.data(), base, &out) || mesh != out || mesh == base) {
		std::cerr << "apply is not the result of the frame" << std::endl;
		return 1;
	}

	/* Without a grid the last correction goes onto the present tuning mesh. */
	dysco.reset();
	mesh = base;
	dysco.apply(nullptr, &mesh);
	if (mesh != base) {
		std::cerr << "a correction before the first grid" << std::endl;
		return 1;
	}
	dysco.apply(cells.data(), &mesh);
	mesh = base;
	for (auto &plane : mesh)
		for (float &v : plane)
			v *= 2;
	dysco.apply(nullptr, &mesh);
	for (unsigned int p = 0; p < 4; p++)
		for (unsigned int n = 0; n < kDyscoNodes; n++)
			if (std::fabs(mesh[p][n] - 2 * out[p][n]) > 1e-5f) {
				std::cerr << "the last correction is not kept" << std::endl;
				return 1;
			}

	/* A sensor read out half a turn round: the same, half a turn round. */
	Dysco turned;
	if (!turned.configure(block.data(), { 4032, 3024, 0, 0, 4032, 3024 }, true))
		return 1;
	std::vector<DyscoCell> other(cells.rbegin(), cells.rend());
	mesh = base;
	for (auto &plane : mesh)
		std::reverse(plane.begin(), plane.end());
	turned.apply(other.data(), &mesh);
	for (auto &plane : mesh)
		std::reverse(plane.begin(), plane.end());
	if (mesh != out) {
		std::cerr << "a turned sensor gets another mesh" << std::endl;
		return 1;
	}

	/* No result: the tuning mesh as it is, and no correction from before after it */
	mesh = base;
	mesh[1][0] = NAN;
	dysco.apply(cells.data(), &mesh);
	mesh = base;
	dysco.apply(nullptr, &mesh);
	if (mesh != base) {
		std::cerr << "a correction from before the frame without a result" << std::endl;
		return 1;
	}
	Dysco none;
	mesh = base;
	none.apply(cells.data(), &mesh);
	if (mesh != base) {
		std::cerr << "no result, but not the tuning mesh" << std::endl;
		return 1;
	}

	for (auto &plane : base)
		plane.fill(1.0f);
	/* A frame without samples is refused or gives a finite mesh, never NaN. */
	for (DyscoCell &cell : cells)
		memset(&cell, 0, sizeof(cell));
	if (dysco.process(cells.data(), base, &out))
		for (const auto &plane : out)
			for (float v : plane)
				if (!std::isfinite(v)) {
					std::cerr << "empty frame gave a non-finite mesh" << std::endl;
					return 1;
				}

	return 0;
}
