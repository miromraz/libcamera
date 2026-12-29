/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * The IPE preview tuning as a tree, read from the file cameras/ipe/n10b-video.py
 * --export writes: the entries the Python generators take, unchanged. Each node
 * is one type byte: 'f' f64, 'i' s64, 's' u32 length and bytes, 'l' u32 count
 * and nodes, 'd' u32 count and (string, node) pairs, 'n' none.
 */

#pragma once

#include <stdint.h>
#include <string.h>
#include <map>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace libcamera::camssipe {

class Tree
{
public:
	/* Throws std::runtime_error on a truncated or unknown node. */
	static Tree parse(const uint8_t *&p, const uint8_t *end, unsigned int depth = 0)
	{
		Tree t;
		auto take = [&](void *out, size_t size) {
			if (static_cast<size_t>(end - p) < size)
				throw std::runtime_error("IPE tuning truncated");
			memcpy(out, p, size);
			p += size;
		};
		auto text = [&]() {
			uint32_t n;
			take(&n, 4);
			if (static_cast<size_t>(end - p) < n)
				throw std::runtime_error("IPE tuning truncated");
			std::string s(reinterpret_cast<const char *>(p), n);
			p += n;
			return s;
		};

		if (depth > 32)
			throw std::runtime_error("IPE tuning too deep");
		take(&t.type_, 1);
		switch (t.type_) {
		case 'f':
			take(&t.num_, 8);
			break;
		case 'i': {
			int64_t v;
			take(&v, 8);
			t.num_ = v;
			break;
		}
		case 's':
			t.str_ = text();
			break;
		case 'l':
		case 'd': {
			uint32_t n;
			take(&n, 4);
			for (uint32_t i = 0; i < n; i++) {
				if (t.type_ == 'd')
					t.keys_.emplace(text(), t.items_.size());
				t.items_.push_back(parse(p, end, depth + 1));
			}
			break;
		}
		case 'n':
			break;
		default:
			throw std::runtime_error("IPE tuning node unknown");
		}
		return t;
	}

	/* Object member; throws if missing. */
	const Tree &operator[](const std::string &key) const
	{
		auto it = keys_.find(key);
		if (it == keys_.end())
			throw std::runtime_error("IPE tuning lacks " + key);
		return items_[it->second];
	}
	/* List element (or object value, in file order). */
	const Tree &operator[](size_t i) const { return items_.at(i); }
	const Tree &operator[](int i) const { return items_.at(i); }
	size_t size() const { return items_.size(); }
	auto begin() const { return items_.begin(); }
	auto end() const { return items_.end(); }
	bool contains(const std::string &key) const { return keys_.count(key); }
	bool isNull() const { return type_ == 'n'; }

	double num() const
	{
		if (type_ != 'f' && type_ != 'i')
			throw std::runtime_error("IPE tuning: not a number");
		return num_;
	}
	const std::string &str() const { return str_; }
	/* A list of numbers. */
	template<typename T = double>
	std::vector<T> nums() const
	{
		std::vector<T> out;
		for (const Tree &item : items_)
			out.push_back(static_cast<T>(item.num()));
		return out;
	}

private:
	char type_ = 'n';
	double num_ = 0;
	std::string str_;
	std::vector<Tree> items_;
	std::map<std::string, size_t> keys_;
};

} /* namespace libcamera::camssipe */
