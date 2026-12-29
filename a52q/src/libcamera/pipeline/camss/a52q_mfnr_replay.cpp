/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Repeat the recorded photo of three raws on the ICP's nodes, no camera needed:
 *   a52q-mfnr-replay DIR OUT [alone]
 * DIR as mf_replay.py of linux-a52q writes it: 0.raw to 2.raw, 0.ctl to 7.ctl,
 * warps.txt, and stock's pictures. OUT: every picture on the way. alone: every
 * job reads stock's pictures, not what the job before made of them
 * (camss_mfnr_replay.h).
 */
#include "camss_mfnr_replay.h"

#include "../simple/camss_still.h"
#include "camss_mfnr.h"

using camssmf::Mfnr;

int main(int argc, char **argv)
{
	const bool alone = argc == 4 && std::string(argv[3]) == "alone";
	if (argc != 3 && !alone) {
		std::cerr << "usage: " << argv[0] << " DIR OUT [alone]\n";
		return 2;
	}
	const std::string dir = argv[1];
	std::ifstream warps(dir + "/warps.txt");
	camssmf::Replay replay(dir, argv[2], alone);
	Mfnr mfnr(
		[&](int, int, Mfnr::Warp *warp, std::string *error) {
			for (double &v : *warp)
				warps >> v;
			if (!warps)
				*error = "warps.txt";
			return static_cast<bool>(warps);
		},
		{},
		[&](int fd, unsigned long request, void *arg) {
			return replay([](int f, unsigned long r, void *a) { return ioctl(f, r, a); },
				      fd, request, arg);
		});

	std::string base, error;
	std::vector<uint8_t> lsc, y(camssstill::kYSize), uv(camssstill::kYSize / 2);
	/* Any photo of three raws will do: the controls come from the files. */
	camssbps::Shot shot;
	shot.gain = 29.9;
	shot.lux = 408;
	shot.cct = 2632;
	shot.wb[0] = shot.wb[1] = shot.wb[2] = 1;
	shot.lsc.assign(884, 1024);
	bool ok = camssstill::photoTables(&base, &lsc, &error) && mfnr.load(base, lsc, &error) &&
		  mfnr.begin(3, shot, &error);
	for (unsigned int i = 0; ok && i < 3; i++) {
		std::ifstream raw(dir + "/" + std::to_string(i) + ".raw", std::ios::binary);
		ok = static_cast<bool>(raw.read(reinterpret_cast<char *>(mfnr.input()), camssstill::kRawSize));
		if (!ok)
			error = "raw " + std::to_string(i);
		ok = ok && mfnr.add(&error);
	}
	ok = ok && mfnr.finish(y.data(), uv.data(), &error);
	std::cout << (ok ? "done" : "failed: " + error) << std::endl;
	return !ok;
}
