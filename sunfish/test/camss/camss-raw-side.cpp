/* SPDX-License-Identifier: GPL-2.0-or-later */
#include <deque>
#include <iostream>

#include "test.h"
#include "camss_gcam.h"
#include "camss_raw_side.h"

using namespace libcamera;

#define CHECK(c) do { if (!(c)) { std::cerr << "line " << __LINE__ << ": " << #c << std::endl; return TestFail; } } while (0)

struct Wait {
	uint64_t timestamp;
};

class CamssRawSideTest : public Test
{
	int run() override
	{
		CHECK(camss::supportsRoles(1, 0, false, false));
		CHECK(!camss::supportsRoles(2, 0, true, true));
		CHECK(!camss::supportsRoles(2, 2, true, true));
		CHECK(!camss::supportsRoles(2, 1, true, false));
		CHECK(camss::supportsRoles(2, 1, true, true));
		CHECK(camss::supportsRoles(1, 1, true, false));

		constexpr uint64_t frame = 33333333;
		std::deque<Wait> waits;

		/* A raw frame that is merely late (next PIX frame) is still awaited. */
		waits.push_back({ 1000 * frame });
		CHECK(camss::rawWaitsExpired(waits, 1001 * frame) == 0);
		CHECK(camss::rawWaitsExpired(waits, 1002 * frame) == 0);

		/*
		 * The raw line stalls while PIX runs: every PIX frame binds a new
		 * wait. The waits stay bounded and expire oldest first, so
		 * requests keep completing.
		 */
		waits.clear();
		unsigned int expired = 0;
		for (uint64_t i = 0; i < 100; i++) {
			uint64_t now = (1000 + i) * frame;
			for (size_t n = camss::rawWaitsExpired(waits, now); n; n--) {
				CHECK(waits.front().timestamp + 2 * frame < now);
				waits.pop_front();
				expired++;
			}
			waits.push_back({ now });
			CHECK(waits.size() <= 3);
		}
		CHECK(expired == 100 - waits.size());

		/* A queue that ran dry spoils the last frame and the next one. */
		camss::RawQueueGuard guard;
		guard.reset();
		for (uint64_t time : { 1, 2, 3, 4 })
			guard.queued(time);
		CHECK(!guard.completed(100)); /* the first */
		CHECK(guard.completed(200));
		CHECK(guard.completed(300));
		CHECK(!guard.completed(400)); /* none queued behind it */
		guard.queued(450);
		guard.queued(460);
		CHECK(!guard.completed(500));
		guard.queued(600); /* queued too late for the end of frame 600 */
		CHECK(!guard.completed(600));
		guard.queued(610);
		CHECK(!guard.completed(700));
		guard.queued(710);
		guard.queued(720);
		CHECK(guard.completed(800));

		/*
		 * PIX and raw frames of requests in order, the raw one a bit
		 * earlier. PIX frame 10 is lost, the processing is full at 20, raw
		 * frame 30 is missing: that one request ends without a picture or
		 * waits for the next frame, and all others keep their pairs.
		 */
		using camss::RawStep;
		constexpr uint64_t tolerance = 8000000;
		std::deque<uint64_t> raws, pixes;
		unsigned int cancelled = 0, dropped = 0, delivered = 0;
		for (uint64_t i = 1; i <= 40; i++) {
			if (i != 30)
				raws.push_back(i * frame);
			if (i != 10)
				pixes.push_back(i * frame + 1500000);
			while (!pixes.empty()) {
				const RawStep step = camss::rawStep(true, true, raws.empty() ? 0 : raws.front(),
								    pixes.front(), tolerance,
								    pixes.size() <= 2, i == 20);
				if (step == RawStep::Wait)
					break;
				if (step == RawStep::CancelRequest) {
					raws.pop_front();
					cancelled++;
					continue;
				}
				if (step == RawStep::Deliver) {
					CHECK(pixes.front() - raws.front() == 1500000);
					raws.pop_front();
					delivered++;
				} else {
					dropped++;
				}
				pixes.pop_front();
			}
		}
		CHECK(cancelled == 2 && dropped == 2 && delivered == 37);
		CHECK(raws.empty() && pixes.empty());
		/* Without a raw frame at all PIX goes on being taken from its node. */
		CHECK(camss::rawStep(true, true, 0, frame, tolerance, false, false) == RawStep::DropPix);
		CHECK(camss::rawStep(false, false, 0, frame, tolerance, true, false) == RawStep::DropPix);
		CHECK(camss::rawStep(true, false, 0, frame, tolerance, true, false) == RawStep::Deliver);
		CHECK(camss::rawStep(true, false, 0, frame, tolerance, true, true) == RawStep::DropPix);

		/* The only eligible AE guidance is for the same statistics frame. */
		ControlList stats(controls::controls);
		stats.set(controls::ExposureValue, -1.0f);
		stats.set(controls::debug::GcamFrameTet, 20.001f);
		stats.set(controls::debug::GcamShortTet, 5.0f);
		stats.set(controls::debug::GcamLongTet, 12.0f);
		stats.set(controls::debug::GcamDrcGain, 1.5f);
		stats.set(controls::debug::GcamCaptureTet, 9.0f);
		stats.set(controls::debug::GcamCappedShortTet, 7.0f);
		stats.set(controls::debug::GcamCaptureTime, 6.0f);
		ControlList request(controls::controls);
		request.set(controls::ExposureTimeMode, controls::ExposureTimeModeAuto);
		request.set(controls::AnalogueGainMode, controls::AnalogueGainModeAuto);
		request.set(controls::ExposureTime, 10000);
		request.set(controls::AnalogueGain, 2.0f);
		request.set(controls::DigitalGain, 3.0f);
		CHECK(camss::awaitGcam(0, 0, {}, request));
		CHECK(camss::awaitGcam(9, 9, { { 8, stats } }, request));
		CHECK(camss::awaitGcam(9, 10, { { 8, stats } }, request));
		/* Late statistics: six further PIX frames, while the IPA answers. */
		CHECK(camss::awaitGcam(9, 15, { { 8, stats } }, request));
		CHECK(!camss::awaitGcam(9, 16, { { 8, stats } }, request));
		CHECK(camss::awaitGcam(9, 10, { { 2, stats } }, request));
		CHECK(!camss::awaitGcam(9, 10, { { 1, stats } }, request));
		CHECK(camss::awaitGcam(9, 9, { { 1, stats } }, request));
		CHECK(!camss::awaitGcam(9, 10, { { 9, stats } }, request));
		CHECK(!camss::awaitGcam(9, 9, { { 9, stats } }, request));
		CHECK(!camss::awaitGcam(9, 9, { { 10, stats } }, request));
		CHECK(!camss::awaitGcam(9, 10, {}, request));
		CHECK(!camss::awaitGcam(UINT32_MAX, 0, {}, request));
		auto expect = [&](uint32_t seq, bool valid) {
			ControlList metadata = request;
			camss::reportGcam(seq, { { 1, stats }, { 3, stats } }, &metadata);
			return metadata.size() == request.size() + (valid ? 8 : 0) &&
			       (!valid || (metadata.get(controls::ExposureValue) == -1.0f &&
					   metadata.get(controls::debug::GcamCaptureTet) == 9.0f &&
					   metadata.get(controls::debug::GcamCappedShortTet) == 7.0f &&
					   metadata.get(controls::debug::GcamCaptureTime) == 6.0f &&
					   metadata.get(controls::debug::GcamFrameTet) == 20.001f &&
					   metadata.get(controls::debug::GcamShortTet) == 5.0f &&
					   metadata.get(controls::debug::GcamLongTet) == 12.0f &&
					   metadata.get(controls::debug::GcamDrcGain) == 1.5f));
		};
		CHECK(expect(0, false) && expect(2, false) && expect(4, false));
		CHECK(expect(1, true) && expect(3, true));
		stats.set(controls::debug::GcamPureFraction, 0.f);
		stats.set(controls::debug::GcamTargetLong, 0.62f);
		CHECK(expect(3, true));
		stats.set(controls::debug::GcamClampedLongTet, 20.f);
		CHECK(expect(2, false));
		ControlList rendered = request;
		ControlList dark = stats;
		dark.set(controls::debug::GcamSceneBrightness, -2.86f);
		camss::reportGcam(3, { { 3, dark } }, &rendered);
		CHECK(rendered.get(controls::debug::GcamPureFraction) == 0.f);
		CHECK(rendered.get(controls::debug::GcamTargetLong) == 0.62f);
		CHECK(rendered.get(controls::debug::GcamSceneBrightness) == -2.86f);
		CHECK(rendered.get(controls::debug::GcamClampedLongTet) == 20.f);
		stats.set(controls::debug::GcamPureFraction, NAN);
		CHECK(expect(3, true));
		request.set(controls::ExposureTimeMode, controls::ExposureTimeModeManual);
		CHECK(expect(3, false));
		CHECK(!camss::awaitGcam(3, 3, {}, request));
		request.set(controls::ExposureTimeMode, controls::ExposureTimeModeAuto);
		request.set(controls::AnalogueGainMode, controls::AnalogueGainModeManual);
		CHECK(expect(3, false));
		CHECK(!camss::awaitGcam(3, 3, {}, request));
		request.set(controls::AnalogueGainMode, controls::AnalogueGainModeAuto);
		request.set(controls::ExposureTime, 9000);
		CHECK(expect(3, false));
		request.set(controls::ExposureTime, 10000);
		stats.set(controls::debug::GcamDrcGain, NAN);
		CHECK(expect(3, false));
		stats.clear();
		stats.set(controls::debug::GcamShortTet, 1.0f);
		CHECK(expect(3, false));

		return TestPass;
	}
};

TEST_REGISTER(CamssRawSideTest)
