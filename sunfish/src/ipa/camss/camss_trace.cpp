/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Per-frame log of the CAMSS IPA's exposure, white balance and focus
 */

#include "camss_trace.h"

#include <errno.h>
#include <inttypes.h>
#include <string.h>
#include <time.h>

#include <libcamera/base/log.h>

namespace libcamera {

LOG_DEFINE_CATEGORY(IPACamssTrace)

namespace ipa::camss {

namespace {

constexpr char kHeader[] =
	"frame,timestamp_ns,exposure_us,analogue_gain,digital_gain,mean_luma,"
	"target_luma,red_gain,blue_gain,colour_temperature,lens_code,af_state,"
	"af_mode,contrast,phase_disparity,phase_confidence,"
	"core_state,phase_target,core_confidence,gyro,af_reason,gravity_z,"
	"core_contrast,core_light,af_luma,core_dark\n";

/* The frames a line waits for the contrast and phase measured on the CPU */
constexpr size_t kJoinFrames = 8;

/* More than the longest line */
constexpr size_t kLineSize = 512;

} /* namespace */

bool Trace::open(const std::string &directory, const std::string &sensor, size_t fileSize,
		 size_t totalSize)
{
	close();

	std::string name = sensor;
	for (char &c : name)
		if (c == '/' || c == ' ')
			c = '_';
	prefix_ = directory + "/3a-" + name + "-";
	fileSize_ = fileSize;
	left_ = totalSize;
	last_.reset();
	return openFile();
}

bool Trace::openFile()
{
	if (left_ < fileSize_) {
		LOG(IPACamssTrace, Warning) << "The trace reached its size limit and ends";
		return false;
	}
	left_ -= fileSize_;

	/* The next free second, when the last file is as young. */
	const time_t now = time(nullptr);
	std::string path;
	for (time_t start = now; start < now + 60 && !file_; start++) {
		path = prefix_ + std::to_string(start) + ".csv";
		file_ = fopen(path.c_str(), "wxe");
		if (!file_ && errno != EEXIST)
			break;
	}
	if (!file_) {
		const int ret = errno;
		LOG(IPACamssTrace, Error) << "Failed to create " << path << ": " << strerror(ret);
		return false;
	}

	setvbuf(file_, nullptr, _IOFBF, 64 * 1024);
	fputs(kHeader, file_);
	written_ = sizeof(kHeader) - 1;
	LOG(IPACamssTrace, Info) << "Writing " << path;
	return true;
}

/* Close the file, and say so once if anything of it was not written. */
bool Trace::closeFile()
{
	if (!file_)
		return true;

	const bool failed = ferror(file_);
	const int ret = fclose(file_);
	file_ = nullptr;
	if (failed || ret)
		LOG(IPACamssTrace, Error) << "The trace is incomplete and ends: " << strerror(errno);
	return !failed && !ret;
}

void Trace::close()
{
	for (const auto &[frame, row] : rows_)
		write(frame, row);
	rows_.clear();
	closeFile();
}

Trace::Row *Trace::row(uint32_t frame)
{
	if (!file_ || (last_ && frame <= *last_))
		return nullptr;

	Row &row = rows_[frame];
	while (rows_.size() > kJoinFrames && rows_.begin()->first < frame) {
		auto oldest = rows_.begin();
		write(oldest->first, oldest->second);
		last_ = oldest->first;
		rows_.erase(oldest);
	}
	return &row;
}

void Trace::write(uint32_t frame, const Row &row)
{
	if (!file_)
		return;

	if (written_ + kLineSize > fileSize_) {
		if (!closeFile() || !openFile())
			return;
	}

	char line[kLineSize];
	size_t length = snprintf(line, sizeof(line), "%" PRIu32 ",", frame);
	if (row.timestamp)
		length += snprintf(line + length, sizeof(line) - length, "%" PRIu64, *row.timestamp);
	for (const std::optional<double> &value : row.values)
		length += value ? snprintf(line + length, sizeof(line) - length, ",%.8g", *value)
				: snprintf(line + length, sizeof(line) - length, ",");
	length += snprintf(line + length, sizeof(line) - length, ",%.32s,", row.reason.c_str());
	if (row.gravityZ)
		length += snprintf(line + length, sizeof(line) - length, "%.8g", *row.gravityZ);
	for (const std::optional<double> &value : row.focus)
		length += value ? snprintf(line + length, sizeof(line) - length, ",%.8g", *value)
				: snprintf(line + length, sizeof(line) - length, ",");
	line[length++] = '\n';
	if (fwrite(line, 1, length, file_) != length)
		closeFile();
	written_ += length;
}

} /* namespace ipa::camss */

} /* namespace libcamera */
