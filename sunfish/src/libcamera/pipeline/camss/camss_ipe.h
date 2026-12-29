/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * CAMSS IPE colour stage: the qcom-icp-ipe mem2mem node after the VFE PIX
 */

#pragma once

#include <array>
#include <chrono>
#include <map>
#include <memory>
#include <optional>
#include <stdint.h>
#include <string>
#include <vector>

#include <libcamera/base/signal.h>
#include <libcamera/base/span.h>
#include <libcamera/base/utils.h>

#include <libcamera/geometry.h>

#include "camss_lrme.h"
#include "camss_motion.h"

namespace libcamera {

class FrameBuffer;
class GlobalConfiguration;
class V4L2M2MDevice;

namespace camss {

/*
 * Integer payloads of the qcom-icp-ipe controls, from a generated tuning
 * file: the STAGES bitmask, the static stage controls (offset from the
 * driver's control base, values in the control's element order) and the
 * colour correction offsets. The matrix itself follows the IPA per frame.
 * Optional gain nodes, by ascending total gain, carry controls that follow
 * the gain of each frame (the stock ANR payload). ccmScale follows the input
 * ICA control: 1 when it aligns 8-bit input to the 10-bit MSB as stock, or in
 * the video mode, else 4.
 */
struct IpeTuning {
	struct Control {
		unsigned int offset;
		std::vector<int32_t> values;
	};

	struct GainNode {
		double gain;
		std::vector<Control> controls;
		/* Replaces some of them for a frame without a previous one. */
		std::vector<Control> first{};
	};

	/* Per-word replacements from the first inclusive float32 gain. */
	struct AnrWord {
		unsigned int index;
		struct Step {
			float gain;
			int32_t value;
		};
		std::vector<Step> steps;
	};

	/*
	 * A control that follows the brightness index and the colour
	 * temperature: the value inside a region, blended between two.
	 */
	struct Trigger {
		struct Cct {
			std::array<double, 2> range;
			std::vector<double> values;
		};
		struct Lux {
			std::array<double, 2> range;
			std::vector<Cct> ccts;
		};
		unsigned int offset;
		std::vector<Lux> lux;
	};

	int32_t stages = 0;
	std::array<int32_t, 3> ccmOffset{};
	std::vector<Control> controls;
	std::vector<GainNode> anrGains;
	std::vector<AnrWord> anrSteps;
	std::vector<Trigger> triggers;
	unsigned int ccmScale = 4;
	/*
	 * Stock's video mode: the noise and temporal filters run on the image
	 * and on the quarter and sixteenth images that the VFE writes behind
	 * it. The driver has its own node for this.
	 */
	bool pyramid = false;
	/*
	 * The local tone map (LTM13): the payload for unit gains and the stock
	 * data ipeLtmLut() needs to make the gain dependent tables.
	 */
	struct Ltm {
		std::vector<int32_t> params; /* 23 words */
		std::vector<int32_t> lut; /* 684 words */
		std::array<float, 65> gamma; /* the IPE gamma at 65 points */
		std::array<int32_t, 65> curve; /* reserve ltm_curve */
		std::array<int32_t, 65> scale; /* region LTM scale, strengths applied */
		bool neutral = false; /* does not follow the gains */
	};
	std::optional<Ltm> ltm;
	/*
	 * The VFE gamma in front of the IPE, 65 knots, as stock: the noise
	 * filters are tuned for it, and it keeps more of the shadows in 8 bits.
	 * The reverse gamma of the LTM tables undoes it, so the LTM always runs.
	 * Empty: the input is linear.
	 */
	std::vector<uint16_t> inputGamma;
	/* Radial anchors of the stock ASF tuning: they make words 27-30 of the frame size. */
	std::optional<std::array<float, 3>> asfRadialAnchor;
	/* From this total gain on the correction of colour fringes (CAC) is off, as in stock. */
	std::optional<double> cacMaxGain;
};

int parseIpeTuning(const std::string &path, IpeTuning *tuning);

/*
 * The radial ASF registers 27-30 (rSquare table, shift and scale) of a frame
 * size, as stock's CalculateRNRSetting derives them from the stream size. All
 * other ASF registers do not depend on the size.
 */
std::array<int32_t, 4> ipeAsfRadial(const Size &size, const std::array<float, 3> &anchor);

/*
 * The IPE tuning file \a name, or empty: searched like the IPA tuning
 * (IPAProxy::configurationFile()), in the camss subdirectory of the IPA
 * configuration paths (LIBCAMERA_IPA_CONFIG_PATH) first, then the source
 * tree when libcamera is not installed, else IPA_CONFIG_DIR.
 */
std::string findIpeTuning(const GlobalConfiguration &configuration,
			  const std::string &name);

/*
 * The tuning of a processed stream of \a size: <model>-ipe-<W>x<H>-still.yaml
 * for a still, else or when there is none <model>-ipe-<W>x<H>.yaml. Stock has
 * its own records for each sensor mode, and the lens noise reduction geometry
 * depends on the frame. Empty when there is none or it is invalid; the caller
 * then uses <model>-ipe.yaml.
 */
std::optional<IpeTuning> findIpeSizeTuning(const GlobalConfiguration &configuration,
					   const std::string &model, const Size &size,
					   bool still);

/* The tuning for stock's video mode, <model>-ipe-<W>x<H>-video.yaml, if there is one. */
std::optional<IpeTuning> findIpeVideoTuning(const GlobalConfiguration &configuration,
					    const std::string &model, const Size &size);

/*
 * The CCM control of a 3x3 row-major colour matrix (R, G, B), as the stock
 * IPE takes cc13 at q_factor 0 (round(c * 128)), times \a scale: 4 lifts
 * LSB-aligned 8-bit input to the 10-bit range, 1 when the ICA aligned it.
 */
std::array<int32_t, 12> ipeCcm(Span<const float, 9> ccm,
			       const std::array<int32_t, 3> &offset, unsigned int scale);

/*
 * IPE frames the pipeline holds: the one running and two waiting. Stock
 * keeps up to CAM_ICP_CTX_REQ_MAX (40) frames per ICP context in flight and
 * only raises the clock when more than one is queued in the firmware; here
 * the PIX buffers bound the queue. A single waiting slot dropped PIX frame 2
 * of every 12 MP stream: the first focus measure and IPE job are slow, and
 * the event loop sees frame 2 before job 0 completes.
 */
constexpr unsigned int kIpeQueueDepth = 3;

/*
 * The STAGES of \a tuning for a stream of \a size: without the temporal
 * filter for a still above 1920x1440, as stock CamX bypasses TF in ZSL
 * noise reduction above that size (camxipetf10.cpp, IsZSLNRLowResolution).
 */
int32_t ipeStages(const IpeTuning &tuning, bool still, const Size &size);

/* What is left of \a stages for a frame with the total gain \a gain */
int32_t ipeGainStages(const IpeTuning &tuning, int32_t stages, double gain);

/* The node nearest to \a gain in log2 gain, of a non-empty list */
unsigned int ipeAnrIndex(const std::vector<IpeTuning::GainNode> &nodes, double gain);

bool ipeAnrUpdate(const std::vector<IpeTuning::AnrWord> &words, float gain,
		  Span<int32_t> registers);

/* The control of \a trigger at a brightness index and colour temperature */
std::vector<int32_t> ipeTriggerValues(const IpeTuning::Trigger &trigger, double lux, double cct);

bool ipeExposureJump(double previous, double current);

/*
 * The stock preview and video ANR module configuration, for the static and
 * the gain node controls: CamX bypasses the RNF and filter 2 of the full pass
 * in a realtime IPE (camxipeanr10.cpp,
 * ValidateAndCorrectPreviewsAndvideoParameters; stills keep the tuning's).
 */
void ipeAnrRealtime(IpeTuning *tuning);

/*
 * No tone mapping: the LTM only undoes the input gamma, and without one it is
 * dropped.
 */
void ipeLtmNeutral(IpeTuning *tuning);

/*
 * gATM's LTM gains are over gamma domain luma. A linear IPE input, whose
 * gamma stage follows the LTM, needs the gains at the 65 linear
 * positions, through \a gamma (the GAMMA control, 257 knots of 10 bit per
 * channel; empty: no gamma).
 */
std::array<float, 65> ipeLtmLinearGain(const std::array<float, 65> &gain,
				       Span<const int32_t> gamma);

/*
 * The LTM tables for the gATM LTM \a gain curve: stock's ADRC curves
 * (BengalOS/tools/camera-isp/ltm13/ltm13_gen.py, bit for bit) replace the tone
 * curve and the scale table of the base payload. \a darkGain is the gATM dark
 * DRC gain.
 */
std::vector<int32_t> ipeLtmLut(const IpeTuning::Ltm &ltm,
			       const std::array<float, 65> &gain, float darkGain);

class Ipe
{
public:
	/* The device node of the video device \a name, or empty */
	static std::string findDevice(const std::string &name = "qcom-icp-ipe");

	Ipe(const std::string &deviceNode);
	~Ipe();

	int open(bool pyramid = false);
	void close();
	bool isOpen() const { return m2m_ != nullptr; }

	/* After a stall: 0 if the IPE runs frames again, -EIO if not */
	int recover();
	const std::vector<uint16_t> &inputGamma() const { return tuning_.inputGamma; }
	int configure(const Size &size, unsigned int stride, const IpeTuning &tuning,
		      bool still = false);
	int start(unsigned int inputCount, unsigned int outputCount);
	void stop();
	/* The bytes of an input buffer of the configured format */
	unsigned int inputSize() const { return inputSize_; }

	/*
	 * A frame for queue() is there. Its motion is searched while the IPE still
	 * works on the one before. Both take the frames in the same order.
	 */
	void prepare(const FrameBuffer *input);
	int queue(FrameBuffer *input, FrameBuffer *output, Span<const float, 9> ccm,
		  double gain, int32_t exposureLines = 0);

	int setTriggers(std::optional<float> lux, double cct);

	/*
	 * The LTM gains for the next frames, smoothed over time. Does nothing
	 * unless the tuning has an LTM. At unit gains the LTM only collects
	 * data, so the image is left as it is.
	 */
	int setLtm(const std::array<float, 65> &gain, float darkGain);

	Signal<FrameBuffer *> inputDone;
	Signal<FrameBuffer *> outputDone;
	/*
	 * A frame did not complete in time. The driver keeps the buffers of a
	 * frame whose DMA may still run and puts both queues in error, so they
	 * never dequeue: the frame's input must not go back to the PIX node
	 * before the IPE is stopped. The next configuration checks with
	 * recover() that the IPE runs frames again.
	 */
	Signal<> stalled;

private:
	/*
	 * Input buffers are queued only while a frame runs. The driver waits
	 * up to 1 s for each firmware reply; a frame takes about 30 ms. The
	 * first frame of a stream also opens the IPE session, which can power
	 * the ICP up and boot its firmware (several replies), and can wait for
	 * the other camera's first frame in the shared device.
	 */
	static constexpr std::chrono::milliseconds kFrameTimeout{ 3000 };
	static constexpr std::chrono::milliseconds kFirstFrameTimeout{ 10000 };

	int setControl(unsigned int offset, Span<const int32_t> values);
	int setNodeControl(const IpeTuning::Control &control);
	void startMotion();
	Span<const uint8_t> smallPicture(const FrameBuffer *input);
	int followMotion();
	void frameDone();
	int probe();

	std::string deviceNode_;
	std::unique_ptr<V4L2M2MDevice> m2m_;
	bool pyramid_ = false;
	unsigned int inputSize_ = 0;
	/* The driver has the previous frame for the temporal filter. */
	bool reference_ = false;
	/* Time from queue() to the input's completion, for the log */
	utils::time_point queued_;
	unsigned int frames_ = 0;
	utils::Duration firstLatency_;
	utils::Duration maxLatency_;
	utils::Duration totalLatency_;
	bool stalled_ = false;
	IpeTuning tuning_;
	std::optional<std::array<int32_t, 12>> ccm_;
	/*
	 * The motion for the temporal filter in three sizes: the settings of the
	 * filter for full trust, and what the driver has.
	 */
	std::optional<MotionSearch> search_;
	Motion motion_;
	Size size_;
	size_t smallOffset_ = 0, smallBytes_ = 0;
	std::map<const FrameBuffer *, void *> maps_;
	std::vector<int32_t> tfParams_, tfRegs_;
	bool tfChanged_ = false;
	unsigned int confidence_ = 256;
	std::optional<std::array<int32_t, 72>> referenceLut_;
	unsigned int searches_ = 0, trusted_ = 0, moved_ = 0;
	/* What the motion adds to the time of a frame */
	utils::Duration searchTime_, maxSearchTime_;
	std::optional<unsigned int> anrNode_;
	int32_t stages_ = 0; /* of the stream */
	int32_t gainStages_ = 0; /* as set for the last frame */
	std::vector<int32_t> anrRegs_;
	std::vector<std::vector<int32_t>> triggerValues_;
	std::vector<int32_t> gamma_;
	std::optional<std::array<float, 66>> ltmState_;
	std::vector<int32_t> ltmLut_;
	bool ltmActive_ = false;
	int setLtmActive(bool active);
	bool resetTfOnJump_ = false;
	double previousExposure_ = 0;
};

} /* namespace camss */

} /* namespace libcamera */
