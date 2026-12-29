/* SPDX-License-Identifier: GPL-2.0-or-later */
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdlib.h>
#include <sys/stat.h>
#include <thread>

#include "camss_gyro.h"
#include "test.h"

using namespace libcamera;
using namespace std::chrono_literals;

#define CHECK(c) do { if (!(c)) { std::cerr << "line " << __LINE__ << ": " << #c << std::endl; return TestFail; } } while (0)

class CamssGyroTest : public Test
{
	std::string dir_;

	std::string script(const char *name, const std::string &body)
	{
		std::string path = dir_ + "/" + name;
		std::ofstream(path) << "#!/bin/sh\n" << body;
		chmod(path.c_str(), 0700);
		return path;
	}

	/* The rate once it is \a wanted (NaN: once it has none), or what it was after 5 s */
	static float wait(camss::Gyro &gyro, float wanted)
	{
		float rate = 0;
		for (int i = 0; i < 500; i++) {
			rate = gyro.rate();
			if (std::isnan(wanted) ? std::isnan(rate) : std::abs(rate - wanted) < 1e-5)
				break;
			std::this_thread::sleep_for(10ms);
		}
		return rate;
	}

	int run() override
	{
		char dir[] = "/tmp/camss-gyro-XXXXXX";
		CHECK(mkdtemp(dir));
		dir_ = dir;

		camss::Gyro gyro;
		CHECK(std::isnan(gyro.rate()) && std::isnan(gyro.gravity()));
		CHECK(!gyro.start((dir_ + "/none").c_str()));
		CHECK(std::isnan(gyro.rate()) && std::isnan(gyro.gravity()));

		/* The newest whole line counts, the header does not. Its arguments are checked too. */
		std::string path = script("two",
					  "[ \"$*\" = '--rate 50' ] || exit 1\n"
					  "trap 'echo off > " + dir_ + "/off; exit' TERM\n"
					  "echo '# sunfish-imu 1'; echo 'g 100 9 9 9'\n"
					  "printf 'g 123456789012 0.3 -4e-1 1.2\\ng 2 7'\n"
					  "while :; do sleep .01; done\n");
		CHECK(gyro.start(path.c_str()));
		CHECK(std::abs(wait(gyro, 1.3f) - 1.3f) < 1e-5);
		/* Nothing new: the last one stands, as in stock. */
		CHECK(std::abs(gyro.rate() - 1.3f) < 1e-5);
		/* Only turns so far: no gravity */
		CHECK(std::isnan(gyro.gravity()));
		/* Stopped, the program had its chance to switch the sensors off. */
		gyro.stop();
		CHECK(std::isnan(gyro.rate()));
		CHECK(!access((dir_ + "/off").c_str(), F_OK));

		/* The newest of each sensor, in whatever order they come */
		path = script("both", "echo 'a 1 0 0 9'; echo 'g 2 0 0 7'; echo 'g 3 0 0 3'\n"
				      "echo 'a 4 5 5 -9.75'; echo 'a 5 1 2'; echo 'a 6 0 0 nan'; echo 'a 7 0 0 1e39'\n"
				      "echo 'g 8 0 0 4'; while :; do sleep .01; done\n");
		CHECK(gyro.start(path.c_str()));
		CHECK(wait(gyro, 4) == 4 && gyro.gravity() == -9.75f);
		gyro.stop();
		CHECK(std::isnan(gyro.gravity()));

		/* A program that ends by itself leaves no value behind. */
		path = script("ends", "echo 'g 1 0 0 2'; echo 'a 1 0 0 2'; sleep .3\n");
		CHECK(gyro.start(path.c_str()));
		CHECK(wait(gyro, 2) == 2);
		CHECK(std::isnan(wait(gyro, NAN)) && std::isnan(gyro.gravity()));

		/* Nor does one that does not want to end hold up the camera. */
		path = script("stays", "trap '' TERM\necho \"g 1 0 0 $$\"\nwhile :; do sleep .01; done\n");
		CHECK(gyro.start(path.c_str()));
		float pid = NAN;
		for (int i = 0; i < 500 && std::isnan(pid); i++) {
			std::this_thread::sleep_for(10ms);
			pid = gyro.rate();
		}
		CHECK(pid > 1 && !kill(pid, 0));
		const auto start = std::chrono::steady_clock::now();
		gyro.stop();
		CHECK(std::chrono::steady_clock::now() - start < 2s);
		CHECK(kill(pid, 0));

		return TestPass;
	}

	void cleanup() override
	{
		for (const char *name : { "two", "both", "ends", "stays", "off" })
			unlink((dir_ + "/" + name).c_str());
		rmdir(dir_.c_str());
	}
};

TEST_REGISTER(CamssGyroTest)
