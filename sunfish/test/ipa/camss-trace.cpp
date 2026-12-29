/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * CAMSS IPA per-frame trace
 */

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <signal.h>
#include <stdlib.h>
#include <sys/resource.h>
#include <string>
#include <vector>

#include "camss_trace.h"
#include "test.h"

using namespace libcamera::ipa::camss;

#define CHECK(condition) \
	do { \
		if (!(condition)) { \
			std::cerr << __LINE__ << ": " << #condition << std::endl; \
			return TestFail; \
		} \
	} while (0)

class CamssTraceTest : public Test
{
	std::string directory_;

	std::vector<std::vector<std::string>> files() const
	{
		std::vector<std::string> paths;
		for (const auto &entry : std::filesystem::directory_iterator(directory_))
			paths.push_back(entry.path());
		std::sort(paths.begin(), paths.end());

		std::vector<std::vector<std::string>> files;
		for (const std::string &path : paths) {
			std::ifstream file(path);
			files.emplace_back();
			for (std::string line; std::getline(file, line);)
				files.back().push_back(line);
		}
		return files;
	}

	int init() override
	{
		char name[] = "/tmp/camss-trace-XXXXXX";
		if (!mkdtemp(name))
			return TestFail;
		directory_ = name;
		return TestPass;
	}

	void cleanup() override
	{
		std::filesystem::remove_all(directory_);
	}

	int run() override
	{
		/* Closed, or without its directory: nothing to fill in. */
		Trace trace;
		CHECK(!trace.enabled() && !trace.row(0));
		CHECK(!trace.open(directory_ + "/missing", "imx363") && !trace.row(0));
		CHECK(files().empty());

		/* The parts of a frame arrive out of order and end up on its line. */
		CHECK(trace.open(directory_, "imx363"));
		for (uint32_t frame = 0; frame < 20; frame++) {
			Trace::Row *row = trace.row(frame);
			CHECK(row);
			row->timestamp = 1000000000000000001 + frame;
			row->values[Trace::Exposure] = 9995.5;
			row->values[Trace::Lens] = 2027;
			row->reason = "window";
			if (frame == 19) {
				row->gravityZ = -9.81;
				row->focus = { 1093.5, 300, 3.5, true };
			}
			if (frame >= 3)
				trace.row(frame - 3)->values[Trace::Contrast] = frame - 3;
		}
		/* Too late */
		CHECK(!trace.row(5));
		trace.close();
		CHECK(files().size() == 1);
		const std::vector<std::string> lines = files()[0];
		CHECK(lines.size() == 21);
		CHECK(std::count(lines[0].begin(), lines[0].end(), ',') == 25);
		CHECK(lines[0].rfind("frame,timestamp_ns,exposure_us,", 0) == 0);
		CHECK(lines[8] == "7,1000000000000000008,9995.5,,,,,,,,2027,,,7,,,,,,,window,,,,,");
		CHECK(lines[20] == "19,1000000000000000020,9995.5,,,,,,,,2027,,,,,,,,,,window,-9.81,1093.5,300,3.5,1");

		/* A second session gets its own files, none above the limit. */
		CHECK(trace.open(directory_, "imx363", 4096));
		for (uint32_t frame = 0; frame < 200; frame++)
			trace.row(frame)->reason = "start";
		trace.close();
		size_t count = 0;
		for (const auto &entry : std::filesystem::directory_iterator(directory_))
			CHECK(entry.file_size() <= 4096);
		for (const auto &file : files())
			count += file.size() - 1;
		CHECK(files().size() > 2 && count == 220);

		/* The size of a session is limited. */
		const size_t before = files().size();
		CHECK(trace.open(directory_, "limit", 4096, 3 * 4096));
		for (uint32_t frame = 0; frame < 2000; frame++)
			trace.row(frame);
		CHECK(!trace.enabled() && files().size() == before + 3);

		/* The first failed write ends it. */
		signal(SIGXFSZ, SIG_IGN);
		const struct rlimit limit = { 100 * 1000, 100 * 1000 };
		CHECK(!setrlimit(RLIMIT_FSIZE, &limit));
		CHECK(trace.open(directory_, "full"));
		for (uint32_t frame = 0; frame < 20000; frame++)
			trace.row(frame);
		CHECK(!trace.enabled());

		return TestPass;
	}
};

TEST_REGISTER(CamssTraceTest)
