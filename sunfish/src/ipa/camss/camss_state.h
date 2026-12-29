/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * The file with the state of the 3A between two sessions of a camera
 */

#pragma once

#include <fcntl.h>
#include <optional>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <sys/stat.h>
#include <unistd.h>
#include <vector>

#include <libcamera/base/unique_fd.h>

namespace libcamera::ipa::camss {

/*
 * The stock camera keeps this state in the memory of its provider, which runs
 * from boot on, for each camera and without an age limit, and nothing of it on
 * storage. A file in XDG_RUNTIME_DIR lasts as long: until the reboot or logout.
 *
 * Anything but a file saveState() wrote for the same sensor and layout reads
 * as no state.
 */
struct StateHeader {
	/* Change the last character with what the state holds */
	char magic[8] = { 'C', 'A', 'M', 'S', 'S', '3', 'A', '3' };
	char model[32] = {};
	uint32_t count = 0;
	uint32_t check = 0;
};
static_assert(sizeof(StateHeader) == 48);

inline constexpr uint32_t kMaxStateValues = 8192;

inline StateHeader stateHeader(const std::string &model, const std::vector<double> &values)
{
	StateHeader header;
	strncpy(header.model, model.c_str(), sizeof(header.model) - 1);
	header.count = values.size();
	/* FNV-1a, against damage only */
	uint32_t hash = 2166136261u;
	const uint8_t *data = reinterpret_cast<const uint8_t *>(values.data());
	for (size_t i = 0; i < values.size() * sizeof(double); i++)
		hash = (hash ^ data[i]) * 16777619u;
	header.check = hash;
	return header;
}

inline std::optional<std::vector<double>> loadState(const std::string &path, const std::string &model)
{
	UniqueFD fd(open(path.c_str(), O_RDONLY | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC));
	struct stat st;
	if (!fd.isValid() || fstat(fd.get(), &st) || !S_ISREG(st.st_mode) ||
	    st.st_uid != geteuid() || st.st_mode & 022)
		return std::nullopt;

	StateHeader header;
	if (read(fd.get(), &header, sizeof(header)) != sizeof(header) ||
	    header.count > kMaxStateValues)
		return std::nullopt;

	std::vector<double> values(header.count);
	const size_t size = values.size() * sizeof(double);
	if (st.st_size != static_cast<off_t>(sizeof(header) + size) ||
	    read(fd.get(), values.data(), size) != static_cast<ssize_t>(size))
		return std::nullopt;

	const StateHeader expected = stateHeader(model, values);
	if (memcmp(&header, &expected, sizeof(header)))
		return std::nullopt;
	return values;
}

/* Replace the file as a whole: a reader finds the last state or this one */
inline bool saveState(const std::string &path, const std::string &model,
		      const std::vector<double> &values)
{
	if (values.size() > kMaxStateValues)
		return false;

	std::string temporary = path + ".XXXXXX";
	UniqueFD fd(mkostemp(temporary.data(), O_CLOEXEC));
	if (!fd.isValid())
		return false;

	const StateHeader header = stateHeader(model, values);
	const ssize_t size = values.size() * sizeof(double);
	if (write(fd.get(), &header, sizeof(header)) == sizeof(header) &&
	    write(fd.get(), values.data(), size) == size &&
	    !rename(temporary.c_str(), path.c_str()))
		return true;

	unlink(temporary.c_str());
	return false;
}

} /* namespace libcamera::ipa::camss */
