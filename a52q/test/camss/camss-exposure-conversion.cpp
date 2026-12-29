/* SPDX-License-Identifier: GPL-2.0-or-later */
#include <cmath>
#include <iostream>
#include <limits>

#include "test.h"
#include "camss_fixed_controls.h"

using namespace libcamera;
using camss::FixedControls;

#define CHECK(c) do { if (!(c)) { std::cerr << "line " << __LINE__ << ": " << #c << std::endl; return TestFail; } } while (0)

class CamssExposureConversionTest : public Test
{
	int run() override
	{
		/* Call the exact production conversion used by all no-IPA profiles.
		 * ExposureTime is int32 microseconds, hence every request is finite.
		 */
		constexpr int32_t minimum = 4, maximum = 65530;
		for (double lineNs : { 10000.0, 1000.0, 1.0, 0.000001,
				       std::numeric_limits<double>::min(),
				       std::numeric_limits<double>::denorm_min() }) {
			CHECK(FixedControls::exposureLines(INT32_MAX, lineNs, minimum, maximum) == maximum);
			CHECK(FixedControls::exposureLines(INT32_MIN, lineNs, minimum, maximum) == minimum);
			CHECK(FixedControls::exposureLines(-1, lineNs, minimum, maximum) == minimum);
			CHECK(FixedControls::exposureLines(0, lineNs, minimum, maximum) == minimum);
		}
		/* The maximum legal int32 sensor code must remain representable. */
		CHECK(FixedControls::exposureLines(INT32_MAX, 1, 1, INT32_MAX) == INT32_MAX);
		CHECK(FixedControls::exposureLines(INT32_MIN, 1, 1, INT32_MAX) == 1);
		CHECK(FixedControls::exposureLines(1, 1000, 27, 27) == 27);

		/* Exact half-lines round up; neighboring representable line times
		 * exercise each side of the rounding boundary without an epsilon.
		 */
		CHECK(FixedControls::exposureLines(3, 2000.0, 1, 100) == 2);
		CHECK(FixedControls::exposureLines(3, std::nextafter(2000.0, 0.0), 1, 100) == 2);
		CHECK(FixedControls::exposureLines(3, std::nextafter(2000.0, INFINITY), 1, 100) == 1);
		CHECK(FixedControls::exposureLines(1999, 2000.0, 4, 1000) == 1000);
		CHECK(FixedControls::exposureLines(1997, 2000.0, 4, 1000) == 999);
		CHECK(FixedControls::exposureLines(2001, 2000.0, 4, 1000) == 1000);
		CHECK(FixedControls::exposureLines(5, 2000.0, 4, 1000) == 4);

		/* An independent long-double reference covers ordinary requests,
		 * quantization boundaries and both clamps across distinct line times.
		 */
		unsigned int cases = 0;
		for (double lineNs : { 0.25, 2.0, 1000.0, 2000.0, 10000.0, 12345.0 }) {
			for (int32_t us = -2; us <= 20000; us++) {
				long double lines = static_cast<long double>(us) * 1000 / lineNs;
				int32_t expected;
				if (lines <= minimum)
					expected = minimum;
				else if (lines >= maximum)
					expected = maximum;
				else
					expected = static_cast<int32_t>(std::floor(lines + 0.5L));
				CHECK(FixedControls::exposureLines(us, lineNs, minimum, maximum) == expected);
				cases++;
			}
		}

		for (double lineNs : { 0.0, -1.0, std::numeric_limits<double>::infinity(),
				       -std::numeric_limits<double>::infinity(),
				       std::numeric_limits<double>::quiet_NaN() })
			CHECK(!FixedControls::exposureLines(1000, lineNs, minimum, maximum));
		CHECK(!FixedControls::exposureLines(1000, 1000, 0, maximum));
		CHECK(!FixedControls::exposureLines(1000, 1000, -1, maximum));
		CHECK(!FixedControls::exposureLines(1000, 1000, 10, 9));
		std::cout << "Exposure conversion: " << cases
			  << " reference cases plus int32 extremes, short lines, bounds and half-line neighbors pass" << std::endl;
		return TestPass;
	}
};

TEST_REGISTER(CamssExposureConversionTest)
