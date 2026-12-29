/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Replay of the stock focus library's test vectors through AfCore.
 *
 * The vectors and the tuning are private (values of the vendor's files), so
 * the test skips unless CAMSS_AF_VECTORS names the directory with *.csv and
 * *.txt and CAMSS_AF_TUNING the private table file with the focus tuning. The
 * vectors are closed loop: a scenario ends at its first difference.
 *
 * camss-google-af [-v] [scenario...]
 */

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <math.h>
#include <sstream>
#include <stdio.h>
#include <stdlib.h>
#include <string>
#include <vector>

#include "google_af.h"

using namespace libcamera::ipa::camss::google;

namespace {

using Row = std::map<std::string, double>;

/* Script keys that are not in the csv */
struct Extra {
	double gz = 0, led = 0, manual = 0, munit = 0, zoom = 1, faces = 0;
	double delay = 3, d58 = 0, d78 = 0;
};

std::vector<Extra> readScript(const std::string &path)
{
	std::ifstream file(path);
	std::vector<Extra> frames;
	std::string line;
	Extra now;
	std::map<std::string, double *> keys = {
		{ "gz", &now.gz }, { "led", &now.led }, { "manual", &now.manual },
		{ "munit", &now.munit }, { "zoom", &now.zoom }, { "faces", &now.faces },
		{ "delay", &now.delay }, { "d58", &now.d58 }, { "d78", &now.d78 },
	};
	while (std::getline(file, line)) {
		if (line.empty() || line[0] == '#')
			continue;
		std::istringstream words(line);
		std::string word;
		long run = 0;
		while (words >> word) {
			size_t eq = word.find('=');
			std::string key = word.substr(0, eq);
			double value = atof(word.c_str() + eq + 1);
			if (key == "run")
				run = value;
			else if (keys.count(key))
				*keys[key] = value;
		}
		frames.insert(frames.end(), run, now);
	}
	return frames;
}

std::vector<Row> readVector(const std::string &path)
{
	std::ifstream file(path);
	std::vector<Row> rows;
	std::vector<std::string> names;
	std::string line, cell;
	while (std::getline(file, line)) {
		std::istringstream cells(line);
		if (names.empty()) {
			while (std::getline(cells, cell, ','))
				names.push_back(cell);
			continue;
		}
		Row row;
		for (const std::string &name : names) {
			std::getline(cells, cell, ',');
			row[name] = strtod(cell.c_str(), nullptr);
		}
		rows.push_back(row);
	}
	return rows;
}

} /* namespace */

int main(int argc, char **argv)
{
	const char *vectors = getenv("CAMSS_AF_VECTORS");
	const char *table = getenv("CAMSS_AF_TUNING");
	if (!vectors || !table) {
		std::cerr << "private vectors not given, skipped" << std::endl;
		return 77;
	}

	TableFile file;
	std::vector<uint8_t> photo, video;
	AfCore core;
	if (!file.load(table) || !file.get("af.photo", TableFile::Uint8, AfTuning::kSize, &photo) ||
	    !file.get("af.video", TableFile::Uint8, AfTuning::kSize, &video) ||
	    !core.init(photo, video)) {
		std::cerr << "no focus tuning in " << table << std::endl;
		return 1;
	}

	bool verbose = false;
	std::vector<std::string> names;
	for (int i = 1; i < argc; i++) {
		if (std::string(argv[i]) == "-v")
			verbose = true;
		else
			names.push_back(argv[i]);
	}
	if (names.empty()) {
		for (const auto &entry : std::filesystem::directory_iterator(vectors)) {
			if (entry.path().extension() == ".csv")
				names.push_back(entry.path().stem());
		}
		std::sort(names.begin(), names.end());
	}

	size_t windows = 0, wrong = 0, total = 0, matched = 0, whole = 0;
	for (const std::string &name : names) {
		const std::string base = std::string(vectors) + "/" + name;
		std::vector<Row> rows = readVector(base + ".csv");
		std::vector<Extra> extra = readScript(base + ".txt");
		if (rows.empty() || extra.size() != rows.size()) {
			std::cerr << name << ": unreadable" << std::endl;
			return 1;
		}

		core.reset();
		size_t same = 0;
		std::string difference;
		for (size_t i = 0; i < rows.size(); i++) {
			Row &r = rows[i];
			AfCore::Input in;
			in.video = r["op"] == 2;
			in.mode = static_cast<AfCore::Mode>(r["focus"]);
			in.command = static_cast<AfCore::Command>(r["cmd"]);
			in.width = r["w"];
			in.fps = r["fps"];
			in.position = r["lens_pos"];
			in.sensitivity = 0.45;
			in.focal = 4.38;
			in.manual = extra[i].munit ? core.dioptrePosition(in, extra[i].manual)
						   : extra[i].manual;
			in.zoom = extra[i].zoom;
			in.region = { static_cast<AfCore::RegionType>(r["roi_type"]),
				      static_cast<int>(r["roi_x"]), static_cast<int>(r["roi_y"]),
				      static_cast<int>(r["roi_w"]), static_cast<int>(r["roi_h"]) };
			in.delay = extra[i].delay;
			in.aeSettled = r["ae_settled"];
			in.aeIndex = extra[i].d58;
			in.aeError = extra[i].d78;
			in.pictureMatch = r["zmncc"];
			in.light = r["light"];
			/* The column the library takes its brightness from has another name. */
			in.bv = r["flat"];
			in.gain = r["gain"];
			in.exposure = r["exposure_ms"];
			in.face = extra[i].faces;
			in.torch = extra[i].led;
			in.gyro = r["gyro"];
			in.gravityZ = extra[i].gz;
			in.contrastRaw = r["fv_raw"];
			in.contrastNorm = r["fv_norm"];
			in.afLuma = r["af_luma"] / 64;
			in.phase = r["pd_valid"];
			in.defocus = r["pd_defocus"];
			in.confidence = r["pd_conf"];
			in.vcmStd = r["vcm_std"];

			AfCore::Output out = core.process(in);
			if (verbose)
				printf("%3zu %d%d%d tgt %d avg conf %d%d %.2f | %3d %d%d%d%s%s | %3g %g%g%g\n",
				       i, out.trigger, out.changed, out.stable, out.target,
				       out.confident, out.consistent, out.confidence,
				       out.position, out.state, out.status, out.search,
				       out.reconfigure ? "R" : "", out.completed ? "C" : "",
				       r["out_pos"], r["scan_state"], r["status"], r["search_type"]);
			/* Frames where the library sets the statistics window */
			if (int(r["out_mask"]) & 0x20) {
				const std::array<int, 4> window =
					AfCore::window(core.tuning(in.video), out.region, r["w"],
						       r["h"], out.dark);
				const std::array<int, 4> stock = { int(r["out_roi_x"]), int(r["out_roi_y"]),
								   int(r["out_roi_w"]), int(r["out_roi_h"]) };
				windows++;
				wrong += window != stock;
				if (verbose && window != stock)
					printf("window %d %d %d %d type %d dark %d, stock %d %d %d %d\n", window[0], window[1],
					       window[2], window[3], out.region.type, out.dark, stock[0], stock[1], stock[2], stock[3]);
			}
			/*
			 * Of a vector that has it: what the library reports as scene change.
			 * With one scan at a time the library blinks where this one stays on.
			 */
			if ((r.count("scene") && in.mode == AfCore::Continuous &&
			     out.changed != (r["scene"] != 0)) ||
			    out.position != r["out_pos"] || int(out.state) != r["scan_state"] ||
			    int(out.status) != r["status"] || int(out.search) != r["search_type"] ||
			    out.reconfigure != r["reconfig_hw"] ||
			    (r.count("gamma") && out.holdExposure != r["gamma"]) ||
			    out.completed != r["completed"]) {
				char text[160];
				snprintf(text, sizeof(text), "frame %zu: %d %d%d%d, stock %g %g%g%g",
					 i, out.position, out.state, out.status, out.search,
					 r["out_pos"], r["scan_state"], r["status"], r["search_type"]);
				difference = text;
				if (!verbose || i > same + 12)
					break;
				continue;
			}
			if (difference.empty())
				same++;
		}
		total += rows.size();
		matched += same;
		whole += same == rows.size();
		printf("%-44s %4zu / %4zu %s\n", name.c_str(), same, rows.size(),
		       difference.c_str());
	}
	printf("%zu of %zu scenarios, %zu of %zu frames, %zu of %zu windows\n", whole,
	       names.size(), matched, total, windows - wrong, windows);
	/* A light change in the frame that sets the window can go either way. */
	return whole == names.size() && wrong * 500 <= windows ? 0 : 1;
}
