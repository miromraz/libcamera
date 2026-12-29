/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * A synthetic gATM table, for the tests of the CAMSS IPA
 */

#pragma once

#include <fstream>
#include <stdint.h>
#include <string.h>
#include <string>
#include <unistd.h>
#include <vector>

#include "google_gatm.h"

namespace libcamera::ipa::camss::google {

/* Table file of the private format (google_blob.h) with the gATM table \a index, all values invented */
class SyntheticTable
{
public:
	SyntheticTable(bool positions = true, int index = 1)
	{
		std::vector<uint8_t> table(0x10e0, 0);
		auto put = [&](size_t offset, const void *p, size_t n) { memcpy(&table[offset], p, n); };
		const float triggers[4] = { 4.0f, 3.0f, -2.0f, -3.0f };
		put(4, triggers, sizeof(triggers));
		for (unsigned int i = 0; i < 3; i++) {
			GatmTuning t{};
			t.enable = 1;
			t.midTone = 0.7f;
			t.midIndex = 300;
			t.lowTone = 0.4f;
			t.lowIndex = 200;
			t.highTone = 1.0f;
			t.highIndex = 500;
			t.maxGain = 1.0f + i;
			t.minSlope = 0.5f;
			t.maxSlope = 3.0f;
			t.temporal = 0.5f;
			t.ltmMax = 8.0f;
			t.clip = 4.0f;
			t.lowBoost = 0.5f;
			put(0x14 + 0x44 * i, &t, sizeof(t));
		}
		for (int32_t i = 0; i < 1024; i++)
			put(0xe0 + 4 * i, &i, 4);

		int32_t pos[64];
		for (int k = 0; k < 64; k++)
			pos[k] = k == 63 ? 16383 : static_cast<int32_t>(16383.0 * (k + 1) * (k + 1) / 4096.0) + k;

		section(("gatm.t" + std::to_string(index)).c_str(), 4, table.size(), table.data());
		if (positions)
			section("gatm.hwpos", 1, 64, pos);
		data_.insert(data_.begin(), { 'G', '3', 'A', 'T', 1, 0, 0, 0 });
		const uint32_t count = positions ? 2 : 1;
		data_.insert(data_.begin() + 8, reinterpret_cast<const uint8_t *>(&count),
			     reinterpret_cast<const uint8_t *>(&count) + 4);
		path_ = "/tmp/camss-gatm-" + std::to_string(getpid()) + (positions ? "" : "-nopos") + ".bin";
		std::ofstream(path_, std::ios::binary).write(reinterpret_cast<const char *>(data_.data()),
							     data_.size());
	}
	~SyntheticTable() { unlink(path_.c_str()); }
	const std::string &path() const { return path_; }

private:
	void section(const char *name, uint32_t type, uint32_t count, const void *p)
	{
		char n[24] = {};
		strncpy(n, name, sizeof(n) - 1);
		data_.insert(data_.end(), n, n + 24);
		const uint32_t head[2] = { type == 4 ? 4u : 1u, count };
		data_.insert(data_.end(), reinterpret_cast<const uint8_t *>(head),
			     reinterpret_cast<const uint8_t *>(head) + 8);
		const size_t bytes = type == 4 ? count : count * 4;
		data_.insert(data_.end(), static_cast<const uint8_t *>(p),
			     static_cast<const uint8_t *>(p) + bytes);
		data_.resize((data_.size() + 3) & ~size_t(3));
	}

	std::vector<uint8_t> data_;
	std::string path_;
};

} /* namespace libcamera::ipa::camss::google */
