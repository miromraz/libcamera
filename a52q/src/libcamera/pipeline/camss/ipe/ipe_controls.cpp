/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "ipe_controls.h"

#include "ipe_colour.h"

namespace libcamera::camssipe {

void colourControls(const Tree &tuning, double gain, double lux, double cct, double drc,
		    const Picture &picture, Controls &c)
{
	c[CST] = bytes(tuning["cst"].nums<uint32_t>());
	c[CV] = bytes(tuning["cv"].nums<uint32_t>());
	c[CCM] = bytes(cc13(tuning["cc13"], cct, lux, gain));
	c[GAMMA] = bytes(gamma15(tuning["gamma15"], cct, lux, gain));
	const std::vector<uint32_t> cs = cs20(tuning["cs20"], lux, gain);
	std::vector<uint16_t> halves;
	for (size_t i = 0; i < 40; i++) {
		halves.push_back(cs[i]);
		halves.push_back(cs[i] >> 16);
	}
	c[CS] = bytes(halves);
	const std::vector<uint8_t> q = bytes(&cs[40], 2);
	c[CS].insert(c[CS].end(), q.begin(), q.end());
	c[TDL] = bytes(tdl10(tuning["tdl10"], cct, lux, gain));

	const Asf30 asf = asf30(tuning["asf30"], gain, lux, drc, picture);
	c[ASF_REGS] = bytes(asf.regs);
	c[ASF_PARAMS] = bytes(asf.iq);
	/* The 18 byte rows of the control from the 9 DMI tables' byte lanes. */
	static constexpr unsigned int kRows[9] = { 4, 1, 1, 4, 1, 1, 2, 2, 2 };
	std::vector<uint8_t> lut(18 * 256);
	size_t row = 0;
	for (size_t t = 0; t < 9; t++) {
		for (size_t i = 0; i < asf.tables[t].size(); i++)
			for (size_t k = 0; k < kRows[t]; k++)
				lut.at((row + k) * 256 + i) = asf.tables[t][i] >> (8 * k);
		row += kRows[t];
	}
	c[ASF_LUT] = std::move(lut);
}

void anrControls(const Anr10 &anr, Controls &c)
{
	c[ANR_PARAMS] = bytes(anr.iq.data(), 14);
	c[ANR_DC_PARAMS] = bytes(anr.iq.data() + 14, 42);
	c[ANR_REGS] = bytes(anr.regs[0]);
	c[ANR_DC_REGS] = bytes(anr.regs[1].data(), 3 * anr.regs[1].size());
}

void tfControls(const Tf10 &tf, unsigned int dcPasses, Controls &c)
{
	c[TF_PARAMS] = bytes(tf.iq.data(), 86);
	c[TF_REGS] = bytes(tf.regs[0]);
	c[TF_REFINEMENT] = bytes(tf.refinement);
	if (!dcPasses)
		return;
	c[TF_DC_PARAMS] = bytes(tf.iq.data() + 86, 172);
	c[TF_DC_REGS] = bytes(tf.regs[1].data(), 2 * tf.regs[1].size());
}

void ltmControls(const Ltm13::Result &ltm, Controls &c)
{
	c[LTM_PARAMS] = bytes(ltm.iq);
	std::vector<uint32_t> tables;
	for (const auto &t : ltm.tables)
		tables.insert(tables.end(), t.begin(), t.end());
	c[LTM_LUTS] = bytes(tables);
}

} /* namespace libcamera::camssipe */
