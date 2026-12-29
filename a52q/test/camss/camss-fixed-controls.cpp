/* SPDX-License-Identifier: GPL-2.0-or-later */
#include <iostream>
#include <limits>

#include "test.h"
#include "camss_fixed_controls.h"

using namespace libcamera;
using camss::FixedControls;

#define CHECK(c) do { if (!(c)) { std::cerr << "line " << __LINE__ << ": " << #c << std::endl; return TestFail; } } while (0)

class CamssFixedControlsTest : public Test
{
	int run() override
	{
		CHECK(FixedControls::supportsSensor("imx616"));
		CHECK(!FixedControls::supportsSensor("s5k3l6xx"));
		CHECK(!FixedControls::supportsSensor("s5kgw1p"));
		CHECK(!FixedControls::supportsSensor("unknown"));
		FixedControls s;
		CHECK(s.reset({ 10, 32 }, 2, 2));
		CHECK(s.queue({ 100, 64 }));
		CHECK(s.queue({ 200, 96 }));
		auto w = s.begin(0, 1000, 1001, 100);
		CHECK(w && w->expected == (FixedControls::Values{ 100, 64 }));
		CHECK(s.commit({ 100, 64 }, 1002));
		CHECK(!s.take(0));
		w = s.begin(1, 1100, 1101, 100);
		CHECK(w && w->expected == (FixedControls::Values{ 200, 96 }));
		CHECK(s.commit({ 200, 96 }, 1102));
		CHECK(!s.take(1));
		CHECK(s.take(2) == (FixedControls::Values{ 100, 64 }));
		CHECK(s.take(3) == (FixedControls::Values{ 200, 96 }));

		/* Different delays still bind both controls to one request frame. */
		CHECK(s.reset({ 10, 32 }, 3, 1));
		CHECK(s.queue({ 101, 64 }));
		CHECK(s.queue({ 202, 96 }));
		w = s.begin(0, 1000, 1001, 100);
		CHECK(w && w->changes.exposure == 101 && !w->changes.gain);
		CHECK(s.commit({ 101, 32 }, 1002));
		w = s.begin(1, 1100, 1101, 100);
		CHECK(w && w->changes.exposure == 202 && !w->changes.gain);
		CHECK(s.commit({ 202, 32 }, 1102));
		w = s.begin(2, 1200, 1201, 100);
		CHECK(w && !w->changes.exposure && w->changes.gain == 64);
		CHECK(s.commit({ 202, 64 }, 1202));
		w = s.begin(3, 1300, 1301, 100);
		CHECK(w && !w->changes.exposure && w->changes.gain == 96);
		CHECK(s.commit({ 202, 96 }, 1302));
		CHECK(s.take(3) == (FixedControls::Values{ 101, 64 }));
		CHECK(s.take(4) == (FixedControls::Values{ 202, 96 }));

		/* Independent phase oracle for every declared delay pair (1..4).
		 * Request i must use both desired values at frame i+max(delay).
		 */
		for (unsigned int ed = 1; ed <= 4; ed++) {
			for (unsigned int gd = 1; gd <= 4; gd++) {
				CHECK(s.reset({ 10, 32 }, ed, gd));
				for (int i = 0; i < 12; i++)
					CHECK(s.queue({ 100 + 3 * i, 64 + 7 * i }));
				unsigned int delay = std::max(ed, gd);
				FixedControls::Values regs{ 10, 32 };
				for (uint32_t frame = 0; frame < 12 + delay; frame++) {
					int e = static_cast<int>(frame + ed) - static_cast<int>(delay);
					int g = static_cast<int>(frame + gd) - static_cast<int>(delay);
					bool writeE = e >= 0 && e < 12;
					bool writeG = g >= 0 && g < 12;
					auto batch = s.begin(frame, 1000 + 100 * frame,
							     1001 + 100 * frame, 100);
					CHECK(static_cast<bool>(batch) == (writeE || writeG));
					if (batch) {
						CHECK(batch->changes.exposure.has_value() == writeE);
						CHECK(batch->changes.gain.has_value() == writeG);
						if (writeE) regs.exposure = 100 + 3 * e;
						if (writeG) regs.gain = 64 + 7 * g;
						CHECK(batch->expected == regs);
						CHECK(s.commit(regs, 1002 + 100 * frame));
					}
					auto effective = s.take(frame);
					int request = static_cast<int>(frame) - static_cast<int>(delay);
					if (request < 0) {
						CHECK(!effective);
					} else {
						CHECK(effective == (FixedControls::Values{
							100 + 3 * request, 64 + 7 * request }));
					}
				}
			}
		}

		/* Unchanged and partial controls carry the planned state, not readback. */
		CHECK(s.reset({ 10, 32 }, 2, 2));
		CHECK(s.queue({ 100, {} }));
		CHECK(s.queue({ {}, 64 }));
		w = s.begin(0, 1000, 1001, 100);
		CHECK(w && s.commit({ 100, 32 }, 1002));
		w = s.begin(1, 1100, 1101, 100);
		CHECK(w && !w->changes.exposure && s.commit({ 100, 64 }, 1102));
		CHECK(s.take(2) == (FixedControls::Values{ 100, 32 }));
		CHECK(s.take(3) == (FixedControls::Values{ 100, 64 }));

		/* Stale unused events defer new work; already-due writes cannot move. */
		CHECK(s.reset({ 10, 32 }, 2, 2));
		CHECK(s.queue({ 100, {} }));
		CHECK(!s.begin(0, 1000, 1050, 100) && s.valid());
		w = s.begin(1, 1100, 1101, 100);
		CHECK(w && s.commit({ 100, 32 }, 1102));
		CHECK(!s.take(2));
		CHECK(s.take(3) == (FixedControls::Values{ 100, 32 }));
		CHECK(s.reset({ 10, 32 }, 3, 1));
		CHECK(s.queue({ 100, 64 }));
		w = s.begin(0, 1000, 1001, 100);
		CHECK(w && s.commit({ 100, 32 }, 1002));
		CHECK(!s.begin(2, 1200, 1250, 100) && !s.valid());
		CHECK(!s.take(3));

		/* Lost write event, late/failed write/readback, backward clock. */
		CHECK(s.reset({ 10, 32 }, 3, 1));
		CHECK(s.queue({ 100, 64 }));
		w = s.begin(0, 1000, 1001, 100);
		CHECK(w && s.commit({ 100, 32 }, 1002));
		CHECK(!s.begin(3, 1300, 1301, 100) && !s.valid());
		for (int failure = 0; failure < 3; failure++) {
			CHECK(s.reset({ 10, 32 }, 2, 2));
			CHECK(s.queue({ 100, 64 }));
			CHECK(s.begin(0, 1000, 1001, 100));
			CHECK(!s.commit({ failure == 0 ? 99 : 100, 64 },
					failure == 1 ? 1050 : failure == 2 ? 0 : 1002));
			CHECK(!s.valid() && !s.take(2));
		}

		/* A missing image is never paired with the next request's settings. */
		CHECK(s.reset({ 10, 32 }, 2, 2));
		CHECK(s.queue({}));
		CHECK(!s.begin(0, 1000, 1001, 100) && s.valid());
		CHECK(!s.take(3) && !s.valid());

		CHECK(!s.reset({ 0, 32 }, 2, 2));
		CHECK(!s.reset({ 10, 32 }, 0, 2));
		CHECK(!s.reset({ 10, 32 }, 2, 5));
		CHECK(s.reset({ 10, 32 }, 2, 2));
		CHECK(!s.queue({ 0, {} }));
		for (unsigned int i = 0; i < 64; i++)
			CHECK(s.queue({}));
		CHECK(!s.queue({}));
		CHECK(!s.begin(0, 1000, 1001, 100));
		CHECK(s.take(2) == (FixedControls::Values{ 10, 32 }));
		CHECK(s.queue({}));

		/* No events cannot silently starve all queued requests forever. */
		CHECK(s.reset({ 10, 32 }, 2, 2));
		CHECK(s.queue({}));
		for (uint32_t i = 0; i < 9; i++)
			CHECK(!s.take(i));
		CHECK(!s.valid());
		CHECK(s.reset({ 10, 32 }, 2, 2));
		CHECK(s.queue({}));
		CHECK(!s.begin(UINT32_MAX, 1000, 1001, 100) && !s.valid());
		CHECK(s.reset({ 10, 32 }, 2, 2));
		CHECK(!s.begin(0, UINT64_MAX-2, UINT64_MAX-1, 100) && !s.valid());

		CHECK(FixedControls::exposureLines(1234, 10000, 4, 1000) == 123);
		CHECK(FixedControls::exposureLines(INT32_MAX, 10000, 4, 1000) == 1000);
		CHECK(FixedControls::exposureLines(-1, 10000, 4, 1000) == 4);
		CHECK(!FixedControls::exposureLines(1000, 0, 4, 1000));
		CHECK(!FixedControls::exposureLines(1000, 1000, 0, 1000));
		CHECK(FixedControls::exposureStart(1000000000, 50000000, 1000, 10000) == 1040000000);
		CHECK(FixedControls::exposureStart(1000000000, -1000, 7, 10.5) == 999998927);
		CHECK(!FixedControls::exposureStart(1, 0, 1000, 10000));
		CHECK(!FixedControls::exposureStart(UINT64_MAX, 0, 1, 1));
		CHECK(!FixedControls::exposureStart(1000, 0, 0, 10));
		CHECK(!FixedControls::exposureStart(1000, 0, 1, INFINITY));
		std::cout << "Fixed controls: FIFO frames, unequal delays, late/missing events, readback, bounds and BOOTTIME exposure starts pass" << std::endl;
		return TestPass;
	}
};

TEST_REGISTER(CamssFixedControlsTest)
