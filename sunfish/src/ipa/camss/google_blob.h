/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Reader of the private Google 3A table file (gen-private-google-3a.py)
 *
 * Layout, little endian: "G3AT", u32 version 1, u32 section count, then per
 * section a 24-byte name (NUL padded), u32 element type (0 float32, 1 int32,
 * 2 uint16, 3 int16, 4 uint8), u32 element count and the data, padded to 4
 * bytes. The file carries values taken from the owner's own phone; it is
 * never part of the source tree.
 *
 * Standard C++ only, so that the host tests build it without libcamera.
 */

#pragma once

#include <fstream>
#include <map>
#include <stdint.h>
#include <string.h>
#include <string>
#include <vector>

namespace libcamera::ipa::camss::google {

class TableFile
{
public:
	enum Type { Float32 = 0, Int32 = 1, Uint16 = 2, Int16 = 3, Uint8 = 4 };

	bool load(const std::string &path)
	{
		std::ifstream file(path, std::ios::binary);
		if (!file)
			return false;
		data_.assign(std::istreambuf_iterator<char>(file), {});
		sections_.clear();

		if (data_.size() < 12 || memcmp(data_.data(), "G3AT", 4) ||
		    read32(4) != 1)
			return false;

		uint32_t count = read32(8);
		size_t offset = 12;
		for (uint32_t i = 0; i < count; i++) {
			if (data_.size() - offset < 32)
				return false;
			std::string name(reinterpret_cast<const char *>(&data_[offset]),
					 strnlen(reinterpret_cast<const char *>(&data_[offset]), 24));
			uint32_t type = read32(offset + 24);
			uint32_t n = read32(offset + 28);
			static constexpr size_t kSizes[] = { 4, 4, 2, 2, 1 };
			if (type > Uint8)
				return false;
			size_t bytes = static_cast<size_t>(n) * kSizes[type];
			offset += 32;
			if (data_.size() - offset < bytes)
				return false;
			sections_[name] = { static_cast<Type>(type), n, offset };
			offset += (bytes + 3) & ~size_t(3);
		}
		return true;
	}

	bool has(const std::string &name) const { return sections_.count(name); }

	/* Copy section \a name, which must have \a type and \a count elements (0: any). */
	template<typename T>
	bool get(const std::string &name, Type type, size_t count, std::vector<T> *out) const
	{
		auto it = sections_.find(name);
		if (it == sections_.end() || it->second.type != type ||
		    (count && it->second.count != count))
			return false;
		out->resize(it->second.count);
		memcpy(out->data(), &data_[it->second.offset], it->second.count * sizeof(T));
		return true;
	}

private:
	struct Section {
		Type type;
		uint32_t count;
		size_t offset;
	};

	uint32_t read32(size_t offset) const
	{
		uint32_t v;
		memcpy(&v, &data_[offset], 4);
		return v;
	}

	std::vector<uint8_t> data_;
	std::map<std::string, Section> sections_;
};

} /* namespace libcamera::ipa::camss::google */
