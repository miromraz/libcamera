/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Raw side stream: when a request stops waiting for its raw frame
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <utility>

namespace libcamera::camss {

/* A single PIX stream, a single RAW stream, or both with IPA pairing. */
constexpr bool supportsRoles(size_t count, size_t raw, bool hasRaw, bool hasIpa)
{
	return raw <= count && raw <= 1 && count - raw <= 1 &&
	       (!raw || (hasRaw && (count == 1 || hasIpa)));
}

/*
 * A raw frame completes about 1-2 ms before its PIX frame. A request still
 * waiting for it when a PIX frame more than 70 ms later arrives lost it (a
 * stalled raw line), and would hold back every later request. 70 ms is two
 * frames at 30 fps and one frame for frames up to 70 ms; longer frames need
 * the raw frame before the next PIX frame, which holds unless the kernel
 * delays the RDI line by a whole frame.
 */
/* ponytail: fixed; use max(70 ms, 2 x frame duration) if that ever bites */
constexpr uint64_t kRawSideExpiryNs = 70000000;

/* The number of oldest \a waits (PIX frame .timestamp each) a PIX frame at \a now expires */
template<typename Wait>
size_t rawWaitsExpired(const std::deque<Wait> &waits, uint64_t now)
{
	size_t n = 0;
	while (n < waits.size() && waits[n].timestamp + kRawSideExpiryNs < now)
		n++;
	return n;
}

/*
 * Raw frames written into the request buffers themselves. The RDI write master
 * holds two addresses. When the queue runs dry at the end of a frame, the next
 * one overwrites it, and the buffer queued after that completes with the end of
 * a frame it did not get (vfe_isr_wm_done(), camss-vfe-17x.c). This finds both.
 */
class RawQueueGuard
{
public:
	/* The first frame may have started before the line did. */
	void reset()
	{
		queued_.clear();
		dry_ = true;
	}

	/* A buffer is in the driver's queue since \a time at the latest */
	void queued(uint64_t time) { queued_.push_back(time); }

	/* The oldest buffer completed at \a time. Whether it holds its frame. */
	bool completed(uint64_t time)
	{
		if (!queued_.empty())
			queued_.pop_front();
		const bool last = queued_.empty() || queued_.front() >= time;
		return !std::exchange(dry_, last) && !last;
	}

private:
	std::deque<uint64_t> queued_;
	bool dry_ = true;
};

/* What to do next with the oldest waiting PIX frame and the oldest request */
enum class RawStep {
	/* The raw frame of the PIX frame may still come */
	Wait,
	/* No request, or no raw frame will come for it */
	DropPix,
	/* The request has its raw frame, but its PIX frame is lost */
	CancelRequest,
	/* The PIX frame is the request's */
	Deliver,
};

/*
 * \a pending: there is a request, \a wantsRaw: with a raw buffer. \a raw: the end
 * of the oldest completed raw frame, which belongs to that buffer, or 0. \a pix:
 * the end of the PIX frame. \a hold: there is room to keep the PIX frame. \a full:
 * the processing takes no other frame.
 */
inline RawStep rawStep(bool pending, bool wantsRaw, uint64_t raw, uint64_t pix,
		       uint64_t tolerance, bool hold, bool full)
{
	if (!pending)
		return RawStep::DropPix;
	if (!wantsRaw)
		return full ? RawStep::DropPix : RawStep::Deliver;
	if (!raw)
		return hold ? RawStep::Wait : RawStep::DropPix;
	if (pix + tolerance < raw)
		return RawStep::DropPix;
	return full || pix > raw + tolerance ? RawStep::CancelRequest : RawStep::Deliver;
}

} /* namespace libcamera::camss */
