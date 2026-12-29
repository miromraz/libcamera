/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Per-frame log of the CAMSS IPA's exposure, white balance and focus
 */

#pragma once

#include <array>
#include <map>
#include <optional>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string>

namespace libcamera::ipa::camss {

/*
 * LIBCAMERA_CAMSS_TRACE=<existing directory> writes one CSV line per frame to
 * <directory>/3a-<sensor>-<unix start time>.csv. Numbers only, no image data.
 * The parts of a line arrive at different times: a line is written a few
 * frames later, and lacks what had not arrived by then.
 */
class Trace
{
public:
	static constexpr size_t kFileSize = 20 * 1000 * 1000;
	/* All files of an open(): more than an hour at 60 fps */
	static constexpr size_t kTotalSize = 60 * 1000 * 1000;

	/* The columns between the frame with its time and the reason */
	enum Column {
		Exposure,
		AnalogueGain,
		DigitalGain,
		Luma,
		Target,
		RedGain,
		BlueGain,
		Temperature,
		Lens,
		AfState,
		AfMode,
		Contrast,
		Phase,
		PhaseConfidence,
		CoreState,
		PhaseTarget,
		CoreConfidence,
		Gyro,
		Columns,
	};

	struct Row {
		std::optional<uint64_t> timestamp;
		std::array<std::optional<double>, Columns> values;
		std::string reason;
		/* Behind the reason, for readers that count the columns */
		std::optional<double> gravityZ;
		std::array<std::optional<double>, 4> focus;
	};

	~Trace() { close(); }

	bool open(const std::string &directory, const std::string &sensor,
		  size_t fileSize = kFileSize, size_t totalSize = kTotalSize);
	void close();
	bool enabled() const { return file_; }

	/* The line of a frame, to be filled in, or null if already written */
	Row *row(uint32_t frame);

private:
	bool openFile();
	bool closeFile();
	void write(uint32_t frame, const Row &row);

	std::string prefix_;
	size_t fileSize_ = kFileSize;
	size_t written_ = 0;
	/* What the coming files of this session may still take */
	size_t left_ = 0;
	FILE *file_ = nullptr;
	std::map<uint32_t, Row> rows_;
	std::optional<uint32_t> last_;
};

} /* namespace libcamera::ipa::camss */
