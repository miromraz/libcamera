/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Client of mfhelper (cameras/multiframe/mfhelper.c, unit a52q-mf@.service):
 * the stock libraries that align and merge the raws of one photo, in a bionic
 * process of their own. A connection is one photo; any error closes it, and
 * the caller makes the photo from a single raw.
 */
#pragma once

#include <array>
#include <stdint.h>
#include <string>
#include <vector>

namespace camssmf {

struct Night {
	unsigned int frames;
	unsigned int width, height, stride;	/* MIPI packed 10-bit GRBG */
	float shutter;				/* seconds */
	float iso;
	float wbR, wbB;
	uint32_t lux;
};

/*
 * Which photo stock takes: its 3A picks the type for every preview frame, and
 * a still has the type of the last one (QcAecProcess() of
 * com.wrapper.stats.aec.so; linux-a52q cameras/multiframe/mf_choice.py has all
 * of the rule). This is the part for the main camera in the Samsung app's photo
 * mode, without zoom and flash. Motion plays no role on this phone.
 *
 * A type is stock's number for it: its kind, times 16, plus the raws it merges.
 */
class PhotoRule
{
public:
	enum Kind { Single = 0, Mfnr = 5, Mfhdr = 6, Llhdr = 10, Night = 11 };
	/* The app's setting: stock's liveHdrMode 0 to 2, and its night mode */
	enum Setting { NoHdr, AlwaysHdr, Auto, NightMode };

	static constexpr unsigned int kind(unsigned int type) { return type >> 4; }
	static constexpr bool hdr(unsigned int type) { return kind(type) == Mfhdr || kind(type) == Llhdr; }
	/* The raws; for HDR those of the last picture, itself an MFNR */
	static constexpr unsigned int frames(unsigned int type)
	{
		return kind(type) == Llhdr ? 5 : type & 15;
	}
	/* The EVs of an HDR photo's pictures, in tenths and in the library's order */
	static std::vector<int32_t> evs(unsigned int type);

	/*
	 * A preview frame: stock's lux index (higher is darker) and DRC gain,
	 * and the cells above 120 of the 16x16 brightness grid with their
	 * average, if \a measured. Stock's night mode does not look for HDR
	 * where it takes night photos.
	 */
	void frame(float lux, float drc, unsigned int brightCells,
		   unsigned int brightAverage, bool measured, bool nightMode = false);
	unsigned int type(Setting setting) const;

private:
	float lux_ = 0;
	/* More range than one exposure has */
	bool hdr_ = false;
};

/* What the kernel can hand out without swapping, in MB; 0 if unknown */
unsigned int memoryAvailable();

class Helper
{
public:
	~Helper() { close(); }

	bool connect(const char *path = "/run/a52q-3a/mf.sock");

	/* The frames may be reused after add(); end() writes the merged raw. */
	bool nightBegin(const Night &night);
	bool nightAdd(int raw);
	bool nightEnd(int raw);

	/*
	 * register_mf() on the luma, without padding, of the two images: the
	 * matrix from a position in \a first to that in \a next. More calls
	 * may follow.
	 */
	bool align(int first, int next, unsigned int width, unsigned int height,
		   std::array<double, 9> *matrix);

	/*
	 * Merge the pictures of an HDR photo into the last one of \a files.
	 * All are NV12 of width x height, chroma right behind the luma, and
	 * \a evs are the pictures' EVs in tenths. Ends the connection.
	 */
	bool hdr(PhotoRule::Kind kind, const std::vector<int> &files, const std::vector<int32_t> &evs,
		 float iso, unsigned int width, unsigned int height);

	void close();
	bool connected() const { return fd_ >= 0; }
	const std::string &error() const { return error_; }

private:
	struct Request;
	struct Reply;
	bool call(Request request, const std::vector<int> &fds, int timeoutMs, Reply *reply);
	Request nightRequest(uint32_t op) const;
	bool fail(const std::string &what);

	int fd_ = -1;
	Night night_ = {};
	std::string error_;
};

} /* namespace camssmf */
