/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Tuning of the stock autofocus core with invented values */

#pragma once

#include <fstream>
#include <initializer_list>
#include <stdint.h>
#include <string.h>
#include <string>
#include <vector>

#include "google_af.h"
#include "google_blob.h"
#include "google_pdaf.h"

namespace synthetic {

/* The focus tuning of photos or of videos */
inline std::vector<uint8_t> afTuning(bool video)
{
	std::vector<uint8_t> b(libcamera::ipa::camss::google::AfTuning::kSize);
	auto put = [&]<typename T>(size_t offset, std::initializer_list<T> values) {
		for (T v : values) {
			memcpy(&b[offset], &v, sizeof(v));
			offset += sizeof(v);
		}
	};
	auto bins = [&](size_t offset, float v) { put(offset, { v, v, v, v, v, v, v, v }); };

	put(0x04, { int16_t{ 0 }, int16_t{ 280 } });
	put(0x0c, { 0.2f, 0.2f, 0.3f, 0.3f, 0.2f, 0.2f, 0.2f, 0.2f, 0.05f, 0.05f, 0.1f, 0.1f, 0.3f, 0.3f });
	put(0x6c, { uint16_t{ 250 } });
	put(0x70, { uint16_t{ 240 }, uint16_t{ 2500 } });
	put(0x74, { 0.8f });
	put(0x1f84, { 1 });
	put(0x1fc0, { 0.5f });
	put(0x1fc8, { 0.15f });
	put(0x1fcc, { 3, 3 });
	put(0x1fd4, { 0.1f });
	put(0x1fec, { 0.03f, 0.15f, 0.4f, 1.0f });
	put(0x2004, { 200.f, 400.f, 500.f });
	put(0x2014, { 0.6f, 0.9f });
	put(0x2034, { 4 });
	put(0x203c, { 4 });
	put(0x2040, { 10.f, 4.f, 50.f, 10.f, 4.f, 2.f, 3.f, 1.f });
	put(0x20a8, { 100.f });
	put(0x20b8, { 10.f, 10.f });
	put(0x20c8, { 2, 25 });
	put(0x20d4, { 4 });
	put(0x20d8, { 70.f, 40.f });
	/* gain, lo, hi, noise scale, lo and hi of tracked, lo and hi of a tap, side windows */
	put(0x20e8, { 1 });
	put(0x20ec, { 1.f, 200.f, 400.f, 1.f, 200.f, 400.f, 200.f, 400.f, 300.f, 0.f });
	put(0x227c, { 1, 0 });
	put(0x2284, { 1.f });
	b[0x22d1] = video;
	put(0x22d4, { 0.6f });
	put(0x2308, { 40, 80, 120, 180, 240 });
	for (size_t offset : { 0x231c, 0x2330, 0x2344, 0x2358 })
		put(offset, { 12, 12, 12, 12, 12 });
	put(0x236c, { -20.f, -4.f, -2.f, 0.f, 2.f, 4.f, 6.f, 8.f });
	bins(0x238c, 1.01f);
	bins(0x23ac, 0.99f);
	bins(0x23cc, 0.85f);
	bins(0x23ec, 0.93f);
	bins(0x240c, 0.95f);
	bins(0x246c, 1.1f);
	put(0x248c, { 140 });
	put(0x2498, { 6.f });
	put(0x24a0, { 1, 10 });
	put(0x24a8, { video ? 0.6f : 0.8f });
	put(0x2504, { 500.f });
	put(0x2508, { 3 });
	b[0x250d] = 2;
	put(0x2510, { 900.f, 1.f, 300.f, 1.4f });
	put(0x253c, { 1 });
	put(0x2544, { 5, 5 });
	put(0x2550, { 2 });
	put(0x2554, { 0.05f });
	put(0x2558, { 1 });
	put(0x2564, { 60, 30 });
	put(0x2030, { 0.2f });
	put(0x2038, { 40.f });
	/* On in both stock files */
	for (size_t offset : { 0x1fb0, 0x1fb4, 0x2000, 0x2060, 0x20b4, 0x20b5 })
		b[offset] = 1;
	return b;
}

/* The calibration of its lens (pdaf.eeprom), without a map for the phase */
inline std::vector<uint8_t> afEeprom()
{
	/* Big endian fields in words of reversed bytes */
	std::vector<uint8_t> eeprom(libcamera::ipa::camss::google::kPdafEepromSize);
	auto put = [&](size_t offset, uint16_t value) {
		eeprom[offset ^ 3] = value >> 8;
		eeprom[(offset + 1) ^ 3] = value;
	};
	auto sum = [&](size_t start, size_t end) {
		uint16_t total = 0;
		for (size_t i = start; i < end; i++)
			total += eeprom[i ^ 3];
		put(end, total);
	};
	put(0x762, -200), put(0x768, 560); /* infinity and macro */
	sum(0x760, 0x76c);
	put(0xaea, 4), put(0xaec, 8), put(0xaee, 6);
	sum(0x770, 0xb50);
	return eeprom;
}

/* A table file with that tuning, a lens and its calibration, without phase detection */
inline bool writeAfTables(const std::string &path)
{
	using libcamera::ipa::camss::google::TableFile;

	std::vector<uint8_t> data{ 'G', '3', 'A', 'T', 1, 0, 0, 0, 4, 0, 0, 0 };
	auto section = [&](const char *name, uint32_t type, uint32_t n, const void *p, size_t bytes) {
		char id[24] = {};
		strncpy(id, name, sizeof(id) - 1);
		const uint32_t head[2] = { type, n };
		data.insert(data.end(), id, id + sizeof(id));
		data.insert(data.end(), reinterpret_cast<const uint8_t *>(head),
			    reinterpret_cast<const uint8_t *>(head) + sizeof(head));
		data.insert(data.end(), static_cast<const uint8_t *>(p), static_cast<const uint8_t *>(p) + bytes);
		data.resize((data.size() + 3) & ~size_t(3));
	};
	const std::vector<uint8_t> photo = afTuning(false), video = afTuning(true);
	const float module[4] = { 300, 0.1f, 0.1f, 4 };
	section("af.photo", TableFile::Uint8, photo.size(), photo.data(), photo.size());
	section("af.video", TableFile::Uint8, video.size(), video.data(), video.size());
	section("af.module", TableFile::Float32, 4, module, sizeof(module));
	const std::vector<uint8_t> eeprom = afEeprom();
	section("pdaf.eeprom", TableFile::Uint8, eeprom.size(), eeprom.data(), eeprom.size());

	std::ofstream file(path, std::ios::binary);
	file.write(reinterpret_cast<const char *>(data.data()), data.size());
	return file.good();
}

} /* namespace synthetic */
