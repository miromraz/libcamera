/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * The decision of the stock white balance (libg3a_ghawb.so, ghawb::GHAWBCore):
 * which cells of the frame count as grey, outdoors, sky or green, how far each
 * of these is to be trusted at a brightness, and the colour matrix.
 *
 * All values come from the tuning block of the stock camera, in the private
 * table file as it is, but with its illuminants moved to the module in the
 * phone (gen-private-unit.py). Standard C++ only, as google_blob.h.
 */

#pragma once

#include <array>
#include <optional>
#include <stddef.h>
#include <stdint.h>
#include <vector>

namespace libcamera::ipa::camss::google {

class CctLut;

class Ghawb
{
public:
	/* A block of the stock tuning: basic, outdoor, matrices, features */
	static constexpr size_t kSize = 0x6460;

	/* An illuminant (R/G, B/G) and how far to trust it; none: no trust */
	struct Decision {
		float rg = 0, bg = 0, trust = 0;
	};

	/* The means of a cell without its saturated pixels, 14 bits */
	struct Cell {
		float r, g, b;
	};

	/* How many frames the temporal filters average */
	struct Windows {
		size_t bv;
		int bvKept;
		size_t decision, cct;
	};

	/* False without a block that fits, which is then unused */
	bool init(const std::vector<uint8_t> &block);
	bool valid() const { return !block_.empty(); }

	/* The brightness value as the tables count it */
	static float key(float bv) { return static_cast<int>(bv > -32 ? (bv + 32) * 32 : 0); }
	Windows windows(bool lamp) const;
	/* ConvergeGain: at the start, else, with a lamp, after a switch; and of the matrix */
	std::array<float, 5> ratios() const;
	/* CheckRgBgConverged */
	float threshold(int key, bool lamp) const;
	/* The AdaptivePreference part, for Preference */
	std::vector<uint8_t> preference() const;

	/* Trust of the FFCC; the rest decides alone where it is 0 */
	float ffccTrust(int key, bool lamp) const;
	/* FrameAnalysis; none: the gains in use stay */
	std::optional<std::array<float, 2>> decide(int key, const std::vector<Cell> &cells,
						   const CctLut &lut, const Decision &ffcc) const;
	/*
	 * SelectCCM. Of its six sets of matrices, by flash and the like, only the
	 * first: all are the same for the rear camera, and the front has no flash.
	 */
	std::array<float, 9> ccm(int key, int cct) const;

private:
	/* Two rows of a table and the part of the first */
	struct Blend {
		size_t a, b;
		float t;
		float of(float x, float y) const { return a == b ? x : y + t * (x - y); }
	};
	/* CCT and tint limits of a region at a brightness */
	struct Range {
		int hi, lo, tintLo, tintHi;
	};
	struct Summary {
		void add(const std::array<float, 2> &c, float w)
		{
			count++;
			weight += w;
			for (unsigned int i = 0; i < 2; i++) {
				plain[i] += c[i];
				sum[i] += w * c[i];
			}
		}
		unsigned int count = 0;
		double weight = 0;
		std::array<double, 2> plain{}, sum{};
	};

	int num(size_t o) const;
	float real(size_t o) const;

	template<typename T, typename F>
	static Blend find(size_t rows, T x, F key);
	Blend byKey(size_t o, size_t stride, size_t rows, int key) const;
	/* FindIndexInOverlapRange over rows {hi, lo, ...}, the last is the lowest */
	Blend overlap(size_t o, size_t stride, size_t rows, int x) const;

	std::vector<Range> region(size_t o, size_t stride, int key, bool ends) const;
	static bool inside(const std::vector<Range> &region, int cct, int tint);

	float brightnessTrust(size_t o, int key, bool ends) const;
	float trust(size_t o, int key, bool ends, unsigned int count, size_t cells) const;
	Decision point(size_t o, int key) const;

	std::vector<uint8_t> block_;
};

} /* namespace libcamera::ipa::camss::google */
