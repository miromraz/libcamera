/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Client of the a52q stock 3A daemon (cameras/3a-daemon/README.md).
 *
 * Asynchronous, as a decision takes about a frame: submit() a statistics
 * block, receive() its decision when fd() is readable, and skip the frames
 * that arrive while busy(). Any error closes the session for good (until the
 * next connect()), so a missing or broken daemon can never leave a stale
 * decision in place.
 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace libcamera::ipa::camss {

struct Stock3aDecision {
	uint32_t sequence;	/* statistics frame this answers */
	uint32_t applySequence;	/* first frame it is meant for */
	uint32_t frameLines, exposureLines, analogueGainCode, digitalGainCode;
	uint64_t exposureNs;
	float totalGain, ispGain, predictiveGain;
	float wbRed, wbGreen, wbBlue;
	uint32_t cct;
	float lux, drc;		/* lux is the stock lux index */
	uint32_t settled;
	float safeGain;		/* of the SAFE exposure: what stock's noise blocks take */
	/*
	 * What stock's Auto HDR goes by: the cells above 120 of the AEC's 16x16
	 * brightness grid, and their average, valid if measured. All zero from
	 * a daemon that does not know them.
	 */
	uint32_t brightCells, brightAverage, measured;
} __attribute__((packed));

/* Exposure compensation, AE lock and the touched region (left, top, width,
 * height) in parts of the sensor image, all 0 without one */
struct Stock3aControls {
	float exposureValue = 0;
	uint32_t lock = 0;
	std::array<float, 4> touch{};

	bool operator==(const Stock3aControls &o) const
	{
		return exposureValue == o.exposureValue && lock == o.lock && touch == o.touch;
	}
} __attribute__((packed));

/* The zoom's crop window and the touched region with its weight (0: none), in
 * sensor pixels */
struct StockAfView {
	std::array<uint32_t, 4> crop{};
	std::array<uint32_t, 5> touch{};

	bool operator==(const StockAfView &o) const
	{
		return crop == o.crop && touch == o.touch;
	}
} __attribute__((packed));

/*
 * What stock takes a photo with, see Stock3aDecision for the units. All zero
 * if the sensor cannot do it.
 */
struct StockPhoto {
	uint32_t frameLines, exposureLines, analogueGainCode, digitalGainCode;
	float totalGain, ispGain, safeGain;
	float drc;		/* of its long exposure to its short one */
} __attribute__((packed));

/* A3F1 request head, N4-AF.md; 1000 B of BF and the PD buffer follow. */
struct StockAfRequest {
	uint32_t sequence, flags, lens;
	float lux;
	uint32_t expIndex;
	float gain;
	uint32_t fps;
	float bv;
	uint64_t exposureNs;
	float earlyGain;
	uint32_t earlyFps, earlyLines;
	float normalGain;
	uint32_t normalFps;
} __attribute__((packed));

/* StockAfRequest::flags: the statistics present, and the AF mode and command */
constexpr uint32_t kStockAfBf = 1;
constexpr uint32_t kStockAfPd = 2;
/* With kStockAfPd: the frame is in pdBuffer(), not behind the request */
constexpr uint32_t kStockAfPdShared = 4;
constexpr uint32_t kStockAfMode = 0x100;
constexpr uint32_t kStockAfNoCommand = 7;

constexpr uint32_t stockAfControl(uint32_t focusMode, uint32_t command)
{
	return kStockAfMode | focusMode << 4 | command << 12;
}

struct StockAfReply {
	uint32_t status, sequence, position, code;
	int32_t defocus;
	uint32_t confidence;
	float phase;
	uint32_t focusDone;
	int32_t focusStatus;	/* stock AFAlgoStatusType */
	uint16_t windows[25][4];
	uint32_t registers[12];
} __attribute__((packed));

constexpr size_t kStockBfSize = 25 * (4 * 8 + 2 * 4);
/* Stock PD layout: 472x3456 PLAIN16_10, stride 944, then 2048 zero bytes */
constexpr size_t kStockPdSize = 3264512;
/* camss Y10P of the same frame: 590 bytes a line, the line stride 592 */
constexpr unsigned int kPdWidth = 472;
constexpr unsigned int kPdHeight = 3456;
constexpr unsigned int kPdStride = 592;

/*
 * The daemon's BF input of the kernel's QCIS BF block (regions of four 64-bit
 * words), false unless all 25 regions are there.
 */
bool stockBf(const uint8_t *block, size_t size, uint8_t *out);
/* The daemon's PD layout of a camss Y10P frame, false if it is too short. */
bool stockPd(const uint8_t *frame, size_t size, unsigned int stride, uint8_t *out);

class Stock3aClient
{
public:
	/*
	 * The QCIS of titan170_3a=1, the only statistics geometry the stock
	 * libraries are qualified for: sensor mode 4624x3468.
	 */
	static constexpr size_t kStatsSize = 302216;

	~Stock3aClient() { close(); }

	/* Starts a new stock 3A session; call at configure/start time. */
	bool connect(const char *path = "/run/a52q-3a/3a.sock", int startTimeoutMs = 5000);
	bool connected() const { return fd_ >= 0; }
	int fd() const { return fd_; }
	uint32_t pipelineDelay() const { return delay_; }
	/*
	 * What stock starts the sensor with, for the pipelineDelay() frames
	 * before the first decision applies; all zero in an AF session.
	 */
	const Stock3aDecision &startDecision() const { return start_; }

	/* A decision is outstanding: do not submit. */
	bool busy() const { return busy_; }
	/* False with the session closed, or nothing done when busy(). */
	bool submit(uint32_t sequence, uint64_t timestampUs, uint32_t exposureLines,
		    uint32_t analogueGainCode, const void *stats, size_t size);
	/* The app's frame rate range, for stock's exposure from the next submit() on */
	bool limitFrameRate(float lowest, float highest);
	/* As that, what the user set. False with the session closed. */
	bool setControls(const Stock3aControls &controls);
	bool setAfView(const StockAfView &view);
	/*
	 * The exposures of a photo stock would take now, for each of up to
	 * four EVs in tenths, or without one (kNoEv). For the end of the
	 * viewfinder: it waits for the daemon, a decision not received yet is
	 * lost, and stock's AEC leaves out the statistics of a frame for it.
	 * Empty from a daemon that does not know it, and on errors.
	 */
	static constexpr int32_t kNoEv = -128;
	std::vector<StockPhoto> photo(const std::vector<int32_t> &evs);
	/* The decision, once it has arrived whole. Does not block. */
	std::optional<Stock3aDecision> receive();
	/*
	 * As submit() and receive(), for the AF requests of a session of their
	 * own. \a pd may be null without kStockAfPd.
	 */
	bool submitAf(const StockAfRequest &head, const uint8_t *bf, const uint8_t *pd);
	/*
	 * The daemon's PD buffer (kStockPdSize) in this process, to be written
	 * while not busy(), or null: a daemon without one takes the 3 MB
	 * through the socket, which blocks the caller for many milliseconds.
	 */
	uint8_t *pdBuffer() const { return pd_; }
	std::optional<StockAfReply> receiveAf();
	/*
	 * Stock's face detection result (OEMFDResults) for this session's
	 * requests from the next one on, until another. Also with busy().
	 */
	static constexpr size_t kFacesSize = 496;
	bool setFaces(const void *result, size_t size);
	void close();

private:
	static constexpr size_t kReplySize = 4 + sizeof(StockAfReply);

	bool receiveReply(size_t size);
	bool transfer(void *data, size_t size, bool write);
	bool tell(const void *message, size_t size);
	bool receiveHello(void *data, size_t size);

	int fd_ = -1;
	uint8_t *pd_ = nullptr;
	uint32_t delay_ = 0;
	Stock3aDecision start_ = {};
	/* The daemon knows A3Q2, whose reply has the brightness fields, and A3B1. */
	bool brightness_ = false;
	uint32_t sequence_ = 0;
	bool busy_ = false;
	uint8_t reply_[kReplySize];
	size_t received_ = 0;
};

} /* namespace libcamera::ipa::camss */
