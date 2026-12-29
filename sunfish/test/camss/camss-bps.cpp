/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * CAMSS BPS still stage: table loading, and the payloads against those of the
 * Python reference. The reference is made from private vendor data
 * (bps_tables.py vectors), in the directory CAMSS_BPS_VECTORS.
 */

#include <fstream>
#include <iostream>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <unistd.h>
#include <vector>

#include "camss_bps_params.h"
#include "test.h"

using namespace libcamera;
using namespace libcamera::camss;

#define CHECK(condition) do { if (!(condition)) { \
	std::cerr << __LINE__ << ": " << #condition << std::endl; return TestFail; \
} } while (0)

class CamssBpsTest : public Test
{
protected:
	int run() override
	{
		BpsParams params;
		char path[] = "/tmp/camss-bps-XXXXXX";
		int fd = mkstemp(path);
		CHECK(fd >= 0);
		close(fd);
		CHECK(!params.load("/nonexistent"));
		for (const char *text : { "", "camss-bps-tuning 2\n", "camss-bps-tuning 1\n",
					  "camss-bps-tuning 1\nreserve L 4 1 1 1\n",
					  "camss-bps-tuning 1\nreserve L 9999999 1\n" }) {
			std::ofstream(path) << text;
			CHECK(!params.load(path));
			CHECK(params.payload({ 1, 1, 5000, { 2, 1, 2 }, {} }).empty());
		}
		unlink(path);

		const char *dir = getenv("CAMSS_BPS_VECTORS");
		if (!dir)
			return TestSkip;

		CHECK(params.load(std::string(dir) + "/tables.txt"));
		std::ifstream in(std::string(dir) + "/vectors.bin", std::ios::binary);
		/* gain, digital gain, cct, R, G, B, 884 shading gains, the payload */
		std::vector<double> shot(6);
		std::vector<float> shading(884);
		std::vector<uint8_t> want(kBpsParamsSize);
		unsigned int count = 0;
		auto read = [&](auto &v) {
			return !!in.read(reinterpret_cast<char *>(v.data()), v.size() * sizeof(v[0]));
		};
		while (read(shot) && read(shading) && read(want)) {
			std::vector<uint8_t> got = params.payload({ shot[0], shot[1], shot[2],
								    { shot[3], shot[4], shot[5] },
								    shading });
			CHECK(got.size() == want.size());
			for (size_t i = 0; i < want.size(); i++) {
				if (got[i] == want[i])
					continue;
				std::cerr << "vector " << count << " gain " << shot[0] << ": byte " << i
					  << " is " << +got[i] << ", not " << +want[i] << std::endl;
				return TestFail;
			}
			count++;
		}
		std::cout << count << " vectors" << std::endl;
		CHECK(count >= 100);
		CHECK(params.payload({ 0.5, 1, 5000, { 2, 1, 2 }, {} }).empty());
		CHECK(params.payload({ 2, 1, 5000, { 2, 0, 2 }, {} }).empty());

		return TestPass;
	}
};

TEST_REGISTER(CamssBpsTest)
