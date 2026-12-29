/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * The C++ IPE preview generator against the Python one. The tuning and the
 * frames are stock-derived, so the comparison runs only with
 * CAMSS_IPE_TEST_DATA naming a directory with the files n10b-video.py --export
 * and n10b-check.py write: tuning.tree, frames.bin and golden.bin.
 */

#include <stdlib.h>
#include <fstream>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <string.h>

#include "ipe_video.h"
#include "test.h"

using namespace libcamera::camssipe;

namespace {

class Reader
{
public:
	Reader(const std::string &path)
	{
		std::ifstream f(path, std::ios::binary);
		if (!f)
			throw std::runtime_error("cannot read " + path);
		data_.assign(std::istreambuf_iterator<char>(f), {});
	}

	const std::vector<uint8_t> &data() const { return data_; }
	bool done() const { return at_ == data_.size(); }

	const uint8_t *take(size_t size)
	{
		if (data_.size() - at_ < size)
			throw std::runtime_error("truncated test data");
		at_ += size;
		return data_.data() + at_ - size;
	}

	template<typename T>
	T get()
	{
		T v;
		memcpy(&v, take(sizeof(v)), sizeof(v));
		return v;
	}

private:
	std::vector<uint8_t> data_;
	size_t at_ = 0;
};

} /* namespace */

class CamssIpeVideoTest : public Test
{
protected:
	int run()
	{
		/* The identity warp, and tuning that is not one. */
		const auto lut = ica2Lut({ 1, 0, 0, 0, 1, 0, 0, 0, 1 });
		if (lut[0] != 0x14000 || lut[1] || lut[4] != 0x14000 || lut[8])
			return TestFail;
		try {
			Video video({ 'd', 1, 0, 0, 0 });
			return TestFail;
		} catch (const std::runtime_error &) {
		}

		const char *dir = std::getenv("CAMSS_IPE_TEST_DATA");
		if (!dir)
			return TestSkip;
		try {
			return compare(dir);
		} catch (const std::exception &e) {
			std::cerr << e.what() << std::endl;
			return TestFail;
		}
	}

private:
	int compare(const std::string &dir)
	{
		Video video(Reader(dir + "/tuning.tree").data());
		Reader frames(dir + "/frames.bin"), golden(dir + "/golden.bin");
		unsigned int n = 0, bad = 0;

		while (!frames.done()) {
			Video::Frame f;
			f.id = frames.get<uint32_t>();
			f.lux = frames.get<float>();
			f.cct = frames.get<uint32_t>();
			for (Video::Exposure &e : f.exposures) {
				e.time = frames.get<uint64_t>();
				e.gain = frames.get<float>();
				e.sensitivity = frames.get<float>();
			}
			const uint32_t size = frames.get<uint32_t>();
			f.vectors = size ? frames.take(size) : nullptr;

			const Video::Controls got = video.controls(f);
			const uint32_t total = golden.get<uint32_t>();
			size_t records = 0;
			for (size_t at = 0; at < total;) {
				const uint32_t id = golden.get<uint32_t>();
				const uint32_t bytes = golden.get<uint32_t>();
				const uint8_t *want = golden.take(bytes);
				auto it = got.find(id);
				if (it == got.end() || it->second.size() != bytes ||
				    memcmp(it->second.data(), want, bytes)) {
					std::cerr << "frame " << n + 1 << " control 0x" << std::hex << id
						  << std::dec << " differs" << std::endl;
					bad++;
				}
				records++;
				at += 8 + bytes;
			}
			if (records != got.size())
				bad++;
			n++;
		}
		std::cout << n << " frames, " << bad << " controls differ" << std::endl;
		return n && !bad && golden.done() ? TestPass : TestFail;
	}
};

TEST_REGISTER(CamssIpeVideoTest)
