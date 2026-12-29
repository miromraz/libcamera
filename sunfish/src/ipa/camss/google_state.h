/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * What the 3A keep from one session to the next. The stock algorithms stay in
 * the memory of the camera provider: their instances outlive the session
 * (com.google.stats.gabc.so AECDestroy 0x10d22c and CreateAECAlgoHandler
 * 0x10d900, com.google.stats.ghawb.so GHAWBDestroy 0x106818). An IPA process
 * ends with its application, so their state has to go through a list of numbers.
 *
 * Standard C++ only, as google_blob.h.
 */

#pragma once

#include <array>
#include <cmath>
#include <deque>
#include <limits>
#include <optional>
#include <stddef.h>
#include <type_traits>
#include <utility>
#include <vector>

namespace libcamera::ipa::camss::google {

class State
{
public:
	/* To write the state */
	State() = default;
	/* To read it from \a values */
	explicit State(std::vector<double> values)
		: values_(std::move(values)), reading_(true)
	{
	}

	/* Write or read \a v: numbers, arrays, optional ones, deques, and classes with state() */
	template<typename... T>
	void operator()(T &...v)
	{
		(item(v), ...);
	}

	bool reading() const { return reading_; }
	/* All that was read was there and fits its type, or could be written so */
	bool ok() const { return ok_; }
	/* and nothing is left */
	bool done() const { return ok_ && next_ == values_.size(); }
	const std::vector<double> &values() const { return values_; }

private:
	/* More than any history: the AWB averages up to 120 decisions */
	static constexpr size_t kMaxDeque = 128;

	template<typename T>
	void item(T &v)
	{
		if constexpr (std::is_arithmetic_v<T>) {
			if (!reading_) {
				values_.push_back(v);
				ok_ = ok_ && std::isfinite(values_.back());
				return;
			}
			const double x = next_ < values_.size() ? values_[next_++] : NAN;
			if (x >= std::numeric_limits<T>::lowest() && x <= std::numeric_limits<T>::max())
				v = static_cast<T>(x);
			else
				ok_ = false;
		} else if constexpr (requires { v.state(*this); }) {
			v.state(*this);
		} else {
			list(v);
		}
	}

	template<typename T, size_t N>
	void list(std::array<T, N> &v)
	{
		for (T &x : v)
			item(x);
	}

	template<typename T>
	void list(std::optional<T> &v)
	{
		bool has = v.has_value();
		item(has);
		if (reading_)
			v = has && ok_ ? std::optional<T>(T{}) : std::nullopt;
		if (v)
			item(*v);
	}

	template<typename T>
	void list(std::deque<T> &v)
	{
		unsigned int size = v.size();
		item(size);
		if (reading_) {
			ok_ = ok_ && size <= kMaxDeque;
			v.assign(ok_ ? size : 0, T{});
		}
		for (T &x : v)
			item(x);
	}

	std::vector<double> values_;
	size_t next_ = 0;
	bool reading_ = false;
	bool ok_ = true;
};

} /* namespace libcamera::ipa::camss::google */
