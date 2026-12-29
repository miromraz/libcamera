/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * The stock autofocus core (google_af.h) behind the interface of Af: libcamera
 * controls, the lens actuator, and the pairing of statistics and lens moves
 */

#pragma once

#include <array>
#include <cmath>
#include <deque>
#include <map>
#include <optional>
#include <stdint.h>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "camss_3a.h"
#include "google_af.h"

namespace libcamera {

namespace ipa::camss {

class StockAf : public Af
{
public:
	/* The camera's state when the statistics of a frame arrive */
	struct Scene {
		/* Exposure time in ms */
		double exposure = 0;
		/* With the digital gain, which the statistics have as well */
		double gain = 1;
		/* Light index of the white balance, and the AE's brightness value */
		float light = 0, bv = 0;
		bool settled = true;
		/* How far it is from that, in stops */
		double error = 0;
		/* Turn rate of the phone in rad/s, NaN if not known */
		float gyro = NAN;
		/* Gravity along the optical axis in m/s2, below 0 looking up, NaN if not known */
		float gravityZ = NAN;
	};

	/* Steps, macro margin, infinity margin and focal length of the module */
	using Module = std::array<float, 4>;
	bool init(const std::vector<uint8_t> &photo, const std::vector<uint8_t> &video,
		  const Module &module, int macroDac, int infinityDac);

	/*
	 * For the coming start(): the sensor mode, its readout time in ms, whether
	 * phase data comes, and whether it goes on from a session just ended.
	 */
	void session(const Size &size, bool video, double readout, bool phase, bool warm);

	void controls(ControlInfoMap::Map *ctrls) const override;
	void start(const ControlList &controls) override;
	bool queueRequest(const ControlList &controls) override;
	void resume(const Af &last) override;
	void setTarget(int32_t code) override;
	bool expire(Clock::time_point now = Clock::now()) override;

	/* The statistics of a frame, before its process() */
	void picture(uint32_t frame, uint64_t timestamp, const BgGrid &grid,
		     const SignalLevels &levels, const Scene &scene);
	/*
	 * The BF filter to measure the next frames with: the set of a fine or a
	 * phase search, or that of a contrast scan
	 */
	bool precise() const { return precise_; }
	/* The stock set of BF filters for the window (GenerateBafConfig, 0x135444) */
	unsigned int windowType() const;
	/* Another number for each new precise(), and window() and windowType() if they matter */
	unsigned int setup() const { return setup_; }
	void followWindow(bool follow) { followWindow_ = follow; }
	/*
	 * The exposure the next frames shall have for the BF statistics: that of
	 * the frame a scan began with, or their own
	 */
	bool holdExposure() const { return out_.holdExposure; }
	/* Hold another one from now on; once per request of the core */
	bool takeRebase() { return std::exchange(rebase_, false); }

	/*
	 * The luma of the focus window in the last picture (8 bit) and its
	 * exposure (ms x gain). Of the statistics grid: a scan scales what the
	 * BF block measures.
	 */
	const std::optional<std::pair<double, double>> &luma() const { return luma_; }

	/*
	 * \a sums: the BF statistics, or nothing for a focusMeasure().
	 * \a setup: the setup() they were measured with, if they follow it
	 */
	void amplitude(std::optional<FocusSums> sums,
		       std::optional<unsigned int> setup = std::nullopt)
	{
		sums_ = sums;
		measured_ = setup;
	}
	void process(uint32_t frame, double measure, int32_t lensCode,
		     double lensAge) override;
	/* Phase of a frame: defocus in lens codes, confidence in 1/1000 */
	void phase(uint32_t frame, std::optional<int32_t> defocus, int32_t confidence);

	/* The window to measure phase and contrast in, in pixels of the mode */
	Rectangle window() const;

	/* The last frame the core ran on, and what it said */
	std::optional<uint32_t> frame() const { return ran_; }
	const google::AfCore::Output &core() const { return out_; }
	/* Frames so far with something changed since the last scan (debug::AfSceneChanges) */
	int32_t sceneChanges() const { return sceneChanges_; }
	/* The lens code phase asks for */
	int32_t phaseTarget() const { return code(out_.target); }
	std::optional<float> lensPosition() const override;

private:
	struct Phase {
		std::optional<int32_t> defocus;
		int32_t confidence;
	};

	/* What arrived of a frame, in any order */
	struct Sample {
		std::optional<Scene> scene;
		/* The mean of the window and the match with the picture before */
		double luma = 0;
		float match = 1;
		/* The measure, and what amplitude() said about it */
		std::optional<double> contrast;
		std::optional<FocusSums> sums;
		std::optional<unsigned int> setup;
		std::optional<Phase> phase;
	};

	google::AfCore::Input distanceInput() const;
	google::AfCore::Region coreRegion() const;
	int32_t code(int position) const;
	double middle() const;
	double exposedCode(uint32_t frame) const;
	bool settled(uint32_t frame) const;
	Sample *sample(uint32_t frame);
	void join();
	void run(uint32_t frame, const Sample &sample);
	void updateSetup();

	google::AfCore core_;
	google::AfLens lens_;
	double focal_ = 0;

	Size size_;
	bool video_ = false;
	double readout_ = 0;
	bool phaseActive_ = false;
	bool warm_ = false;
	std::optional<FocusSums> sums_;
	std::optional<unsigned int> measured_;
	bool precise_ = true;
	bool followWindow_ = false;
	unsigned int setup_ = 0;
	std::tuple<Rectangle, unsigned int, bool> setupNow_;
	bool rebase_ = false;

	google::AfCore::Output out_;
	int32_t sceneChanges_ = 0;
	int position_ = google::AfCore::kStartPosition;
	/* AfPause: deferred and immediate */
	bool paused_ = false;
	bool stopped_ = false;
	/* A trigger in Auto mode, and whether its result is still to come */
	bool searching_ = false;
	/* A continuous scan that Auto mode lets end before it holds */
	bool finishing_ = false;
	/* Events still to be told the core, one a frame, and the last command */
	std::deque<google::AfCore::Command> commands_;
	google::AfCore::Command command_ = google::AfCore::None;
	std::string reasons_;

	/* Time in frames and code of the latest lens writes */
	std::deque<std::pair<double, int32_t>> writes_;

	Scene scene_;
	/* Frame interval in ms */
	double interval_ = 1000 / 30.0;
	std::optional<std::pair<uint32_t, uint64_t>> time_;
	std::optional<google::AfCore::Grid> grid_;
	std::optional<std::pair<double, double>> luma_;
	/* The least picture match since the core ran */
	float match_ = 1;

	/* The frames the core has not seen, and the last it was offered and ran on */
	std::map<uint32_t, Sample> samples_;
	std::optional<uint32_t> taken_;
	std::optional<uint32_t> ran_;
};

} /* namespace ipa::camss */

} /* namespace libcamera */
