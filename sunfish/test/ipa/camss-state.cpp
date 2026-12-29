/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * The state of the CAMSS 3A between two sessions: the list of numbers and the
 * file, which reads as no state unless it is just what was written
 */

#include <errno.h>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <sys/stat.h>

#include "camss_state.h"
#include "google_state.h"

using namespace libcamera::ipa::camss;
using google::State;

namespace {

unsigned int failures = 0;

#define CHECK(condition) \
	do { \
		if (!(condition)) { \
			std::cerr << __LINE__ << ": " << #condition << std::endl; \
			failures++; \
		} \
	} while (0)

struct Part {
	float f = 0;
	bool b = false;
	void state(State &s) { s(f, b); }
};

struct Whole {
	double d = 0;
	uint32_t u = 0;
	std::array<int, 3> a{};
	std::optional<std::array<double, 2>> set, unset{ { 1, 2 } };
	std::deque<float> history{ 9 };
	std::array<Part, 2> parts;
	void state(State &s) { s(d, u, a, set, unset, history, parts); }
};

void testNumbers()
{
	Whole in, out;
	in.d = 1.0 / 3;
	in.u = 0xffffffff;
	in.a = { -1, 0, 7 };
	in.set = { 0.1, 1e-300 };
	in.unset.reset();
	in.history = { 0.1f, 2, 3 };
	in.parts[1] = { 0.7f, true };
	State writer;
	in.state(writer);
	State reader(writer.values());
	out.state(reader);
	CHECK(reader.done() && out.d == in.d && out.u == in.u && out.a == in.a && out.set == in.set &&
	      !out.unset && out.history == in.history && out.parts[1].f == 0.7f && out.parts[1].b);

	/* Too few, too many, and numbers that do not fit their type */
	std::vector<double> values = writer.values();
	values.pop_back();
	State few(values);
	out.state(few);
	CHECK(!few.ok());
	values = writer.values();
	values.push_back(0);
	State many(values);
	out.state(many);
	CHECK(many.ok() && !many.done());
	for (double bad : { double(NAN), double(INFINITY), -1.0, 4294967296.0, 1e300 }) {
		values = writer.values();
		values[1] = bad;
		State misfit(values);
		out.state(misfit);
		CHECK(!misfit.ok());
	}
	/* What could not be read back does not count as written. */
	State writable;
	in.d = -INFINITY;
	in.state(writable);
	CHECK(writer.ok() && !writable.ok());
	/* The AWB may average 120 decisions. */
	std::deque<float> longest(120, 1), copy;
	State history120;
	history120(longest);
	State back(history120.values());
	back(copy);
	CHECK(back.done() && copy == longest);
	/* A length nobody wrote allocates nothing. */
	std::deque<float> history;
	State lengthy({ 4e9, 1, 2 });
	lengthy(history);
	CHECK(!lengthy.ok() && history.empty());
}

void testFile(const std::string &dir)
{
	const std::string path = dir + "/state";
	const std::vector<double> values{ 1, -2.5, 1.0 / 3, NAN };
	CHECK(!loadState(path, "imx363"));
	CHECK(!saveState(dir + "/missing/state", "imx363", values));
	CHECK(saveState(path, "imx363", { 5 }));
	CHECK(saveState(path, "imx363", values));
	auto read = loadState(path, "imx363");
	CHECK(read && read->size() == 4 && !memcmp(read->data(), values.data(), 32));
	/* The front camera's is not the rear one's. */
	CHECK(!loadState(path, "imx355"));
	/* It is replaced as a whole, with nothing left beside it. */
	CHECK(std::distance(std::filesystem::directory_iterator(dir), {}) == 1);
	CHECK(!saveState(path, "imx363", std::vector<double>(kMaxStateValues + 1)));

	std::ifstream file(path, std::ios::binary);
	const std::string good{ std::istreambuf_iterator<char>(file), {} };
	auto rejected = [&](const std::string &data) {
		std::ofstream(path, std::ios::binary | std::ios::trunc) << data;
		return !loadState(path, "imx363");
	};
	CHECK(good.size() == sizeof(StateHeader) + 32 && !rejected(good));
	/* Any damaged byte, the format among them, and any other length */
	for (size_t i = 0; i < good.size(); i++) {
		std::string bad = good;
		bad[i] ^= 1;
		CHECK(rejected(bad));
		CHECK(rejected(good.substr(0, i)));
	}
	CHECK(rejected(good + "x"));
	CHECK(rejected(std::string(100000, '\xff')));

	/* Not a file of the user's own */
	CHECK(!rejected(good));
	chmod(path.c_str(), 0620);
	CHECK(!loadState(path, "imx363"));
	chmod(path.c_str(), 0600);
	const std::string link = dir + "/link";
	CHECK(!symlink(path.c_str(), link.c_str()) && !loadState(link, "imx363"));
	unlink(path.c_str());
	CHECK(!mkfifo(path.c_str(), 0600) && !loadState(path, "imx363"));
	CHECK(!loadState(dir, "imx363"));
}

} /* namespace */

int main()
{
	char dir[] = "/tmp/camss-state-XXXXXX";
	if (!mkdtemp(dir))
		return 1;
	testNumbers();
	testFile(dir);
	std::filesystem::remove_all(dir);
	return failures ? 1 : 0;
}
