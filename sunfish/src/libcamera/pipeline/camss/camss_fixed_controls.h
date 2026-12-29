/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <stdint.h>
#include <string_view>
#include <utility>

namespace libcamera::camss {

/* Fixed/manual requests scheduled by actual SOF sequence, independently of IPA.
 * Sensor delays are a declared hardware contract, not derived by this model.
 */
class FixedControls
{
public:
	/* Timing policy is deliberately narrower than fixed transport support.
	 * IMX616 declares 2/2 in the static sensor database; other diagnostic
	 * profiles need independent timing qualification before opting in.
	 */
	static bool supportsSensor(std::string_view model) { return model == "imx616"; }

	struct Values {
		int32_t exposure;
		int32_t gain;
		bool operator==(const Values &) const = default;
	};
	struct Changes {
		std::optional<int32_t> exposure;
		std::optional<int32_t> gain;
	};
	struct Write {
		uint32_t sequence;
		uint64_t deadline;
		Changes changes;
		Values expected;
	};

	bool reset(Values initial, unsigned int exposureDelay, unsigned int gainDelay)
	{
		*this = FixedControls();
		if (initial.exposure <= 0 || initial.gain < 0 ||
		    !exposureDelay || !gainDelay || exposureDelay > 4 || gainDelay > 4)
			return false;
		queued_ = planned_ = programmed_ = initial;
		exposureDelay_ = exposureDelay;
		gainDelay_ = gainDelay;
		valid_ = true;
		return true;
	}

	bool queue(Changes changes)
	{
		if (!valid_ || pending_.size() + plans_.size() >= kCapacity ||
		    (changes.exposure && *changes.exposure <= 0) ||
		    (changes.gain && *changes.gain < 0))
			return false;
		if (changes.exposure)
			queued_.exposure = *changes.exposure;
		if (changes.gain)
			queued_.gain = *changes.gain;
		pending_.push_back(queued_);
		return true;
	}

	std::optional<Write> begin(uint32_t sequence, uint64_t sof,
				   uint64_t now, uint64_t period)
	{
		if (!valid_)
			return {};
		if (inflight_ || (lastSequence_ && sequence <= *lastSequence_) ||
		    (!due_.empty() && due_.begin()->first < sequence)) {
			invalidate();
			return {};
		}
		lastSequence_ = sequence;
		/* Do not write from a stale event. Already-scheduled writes cannot
		 * be delayed without losing their request/frame association.
		 */
		if (sof > std::numeric_limits<uint64_t>::max() - period / 2) {
			invalidate();
			return {};
		}
		if (!sof || period < 2 || now < sof || now - sof >= period / 2) {
			if (due_.contains(sequence))
				invalidate();
			return {};
		}
		if (!pending_.empty()) {
			unsigned int delay = std::max(exposureDelay_, gainDelay_);
			if (sequence > std::numeric_limits<uint32_t>::max() - delay) {
				invalidate();
				return {};
			}
			Plan plan{ sequence + delay, pending_.front(), {} };
			pending_.pop_front();
			unplannedDrops_ = 0;
			if (plan.values.exposure != planned_.exposure) {
				uint32_t write = plan.target - exposureDelay_;
				due_[write].exposure = plan.values.exposure;
				plan.outstanding.insert(write);
			}
			if (plan.values.gain != planned_.gain) {
				uint32_t write = plan.target - gainDelay_;
				due_[write].gain = plan.values.gain;
				plan.outstanding.insert(write);
			}
			planned_ = plan.values;
			plans_.push_back(std::move(plan));
		}
		auto due = due_.find(sequence);
		if (due == due_.end())
			return {};
		Values expected = programmed_;
		if (due->second.exposure)
			expected.exposure = *due->second.exposure;
		if (due->second.gain)
			expected.gain = *due->second.gain;
		writeStarted_ = now;
		inflight_ = Write{ sequence, sof + period / 2, due->second, expected };
		return inflight_;
	}

	bool commit(Values readback, uint64_t finished)
	{
		if (!valid_ || !inflight_ || finished < writeStarted_ ||
		    finished >= inflight_->deadline ||
		    readback != inflight_->expected) {
			invalidate();
			return false;
		}
		programmed_ = readback;
		due_.erase(inflight_->sequence);
		for (Plan &plan : plans_)
			plan.outstanding.erase(inflight_->sequence);
		inflight_.reset();
		return true;
	}

	std::optional<Values> take(uint32_t sequence)
	{
		if (!valid_)
			return {};
		if (plans_.empty()) {
			if (!pending_.empty() && ++unplannedDrops_ > 8)
				invalidate();
			return {};
		}
		if (sequence < plans_.front().target)
			return {}; /* Warm-up frames are not paired with a request. */
		if (sequence != plans_.front().target ||
		    !plans_.front().outstanding.empty()) {
			invalidate();
			return {};
		}
		Values result = plans_.front().values;
		plans_.pop_front();
		return result;
	}

	bool valid() const { return valid_; }
	void invalidate() { valid_ = false; }

	static std::optional<int32_t> exposureLines(int32_t microseconds, double lineNs,
						   int32_t minimum, int32_t maximum)
	{
		if (!(lineNs > 0) || !std::isfinite(lineNs) || minimum <= 0 || maximum < minimum)
			return {};
		double lines = microseconds * 1000.0 / lineNs;
		lines = std::clamp(lines, static_cast<double>(minimum), static_cast<double>(maximum));
		return static_cast<int32_t>(std::lround(lines));
	}

	static std::optional<int64_t> exposureStart(uint64_t sof, int64_t bootOffset,
						   int32_t lines, double lineNs)
	{
		if (lines <= 0 || !(lineNs > 0) || !std::isfinite(lineNs))
			return {};
		long double duration = static_cast<long double>(lines) * lineNs;
		if (duration > std::numeric_limits<int64_t>::max())
			return {};
		long double timestamp = static_cast<long double>(sof) + bootOffset -
					static_cast<int64_t>(duration);
		if (timestamp < 0 || timestamp > std::numeric_limits<int64_t>::max())
			return {};
		return static_cast<int64_t>(timestamp);
	}

private:
	struct Plan {
		uint32_t target;
		Values values;
		std::set<uint32_t> outstanding;
	};
	static constexpr size_t kCapacity = 64;
	bool valid_ = false;
	uint64_t writeStarted_ = 0;
	unsigned int exposureDelay_ = 0, gainDelay_ = 0;
	unsigned int unplannedDrops_ = 0;
	Values queued_{}, planned_{}, programmed_{};
	std::deque<Values> pending_;
	std::deque<Plan> plans_;
	std::map<uint32_t, Changes> due_;
	std::optional<uint32_t> lastSequence_;
	std::optional<Write> inflight_;
};

} /* namespace libcamera::camss */
