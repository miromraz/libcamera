/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Titan 170 inline ISP image processing algorithms
 */

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <numeric>
#include <optional>
#include <string.h>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include <linux/v4l2-controls.h>

#include <libcamera/base/file.h>
#include <libcamera/base/log.h>
#include <libcamera/base/span.h>
#include <libcamera/base/utils.h>

#include <libcamera/control_ids.h>
#include <libcamera/framebuffer.h>
#include <libcamera/ipa/camss_ipa_interface.h>
#include <libcamera/ipa/ipa_interface.h>
#include <libcamera/ipa/ipa_module_info.h>

#include "libcamera/internal/mapped_framebuffer.h"
#include "libcamera/internal/matrix.h"
#include "libcamera/internal/yaml_parser.h"

#include "libipa/awb_grey.h"
#include "libipa/camera_sensor_helper.h"
#include "libipa/colours.h"
#include "libipa/interpolator.h"

#include "camss_3a.h"
#include "google_dysco.h"
#include "camss_isp.h"
#include "camss_state.h"
#include "camss_stock_af.h"
#include "camss_trace.h"
#include "google_ae.h"
#include "google_awb.h"
#include "google_gatm.h"
#include "google_pdaf.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(IPACamss)
/* One line per phase-detect frame, at Debug */
LOG_DEFINE_CATEGORY(IPACamssPdaf)

using namespace std::literals::chrono_literals;

namespace ipa::camss {

namespace {

/*
 * White balance gain limits and smoothing. The grey-world estimate is filtered
 * and only replaces the applied gains after a 1% change, as each live update
 * costs a parameter transaction of about two frames.
 */
constexpr double kMinColourGain = 0.25;
constexpr double kMaxColourGain = 8.0;
constexpr double kAwbSpeed = 0.25;
constexpr double kAwbDeadband = 0.01;

/* Change the colour correction on bigger temperature changes, as the soft IPA */
constexpr unsigned int kCcmTemperatureStep = 100;
/* The Google CCM also follows the brightness: change it on a bigger element step */
constexpr float kCcmStep = 0.005f;

/*
 * The digital gain, in the demux. A tuning without one has it in the white
 * balance gains, which hold 32 with the AWB gain of the channel. With the
 * AE off it is the DigitalGain control, else the last AE value, as stock
 * applies the post-raw sensitivity boost or else the sensor's ISP gain.
 */
constexpr double kMaxDigitalGain = 16.0;
/* 15 bits, Q10: the largest the kernel driver takes */
constexpr uint16_t kMaxDemuxGain = 32767;
/*
 * A restart this soon after a stop with the Google AE converged is a photo:
 * it keeps the focus of the preview. ponytail: a fixed window, no
 * scene-change check.
 */
constexpr auto kWarmStart = std::chrono::seconds(5);
constexpr double kMaxWbGain = 31.9;

/* Stock sensor mode indices of the gATM tables: 0 is the full size, 8 the 60 fps mode */
constexpr unsigned int kGatmFullMode = 0;
constexpr unsigned int kGatmHalfMode = 8;

/* Lens shading before the first white balance estimate */
constexpr unsigned int kLscDefaultTemperature = 5000;

/* The stock sensor id of the Google tunings: 0 rear, 1 front, -1 none */
int googleSensorId(const std::string &model)
{
	return model == "imx363" ? 0 : model == "imx355" ? 1 : -1;
}

uint32_t ratioQ12(double numerator, double denominator)
{
	return std::clamp<long>(std::lround(numerator / denominator * 4096), 128, 131071);
}

/* Non-cryptographic table identity for diagnostic logs; table words stay private. */
std::string gtmTableId(const libcamera::camss::GtmParams &params)
{
	uint64_t hash = 1469598103934665603ULL;
	auto add = [&](uint32_t word) {
		for (unsigned int i = 0; i < 4; i++) {
			hash ^= (word >> (8 * i)) & 0xff;
			hash *= 1099511628211ULL;
		}
	};
	for (uint32_t word : params.base)
		add(word);
	for (int32_t word : params.slope)
		add(static_cast<uint32_t>(word));
	char text[17];
	std::snprintf(text, sizeof(text), "%016llx",
		      static_cast<unsigned long long>(hash));
	return text;
}

/* BafParams::frameTag, which the statistics repeat: this with StockAf::setup() above it */
constexpr uint64_t kBafTag = 0xbaf;
constexpr unsigned int kBafSetupShift = 16;

/*
 * BF v2.4 autofocus statistics from the private Google AF preview tuning
 * (gen-private-google-3a.py baf.*): the contrast AF filters and the default
 * ROI, a centred fraction of the CAMIF frame as GenerateRoiConfig makes it,
 * with odd sizes as CamX programs them. Only the G channel input is
 * supported; the tuning selects it.
 */
bool bafFilter(const std::vector<float> &iir, const std::vector<int32_t> &core,
	       libcamera::camss::BafFilter *out)
{
	/* AFBAFIIRFilterConfig order b10 b11 b12 a11 a12 b20 b21 b22 a21 a22 */
	constexpr std::array<unsigned int, 10> order{ 0, 1, 2, 7, 3, 4, 5, 6, 8, 9 };
	for (unsigned int i = 0; i < order.size(); i++) {
		const long q14 = std::lround(iir[order[i]] * 16384.0f);
		if (q14 < INT16_MIN || q14 > INT16_MAX)
			return false;
		out->coefficients[i] = q14;
	}
	/* shift, threshold, gain, then 17 coring LUT entries */
	if (core[0] < 0 || core[0] > 15 || core[1] < 0 || core[1] > 0x1ffff ||
	    core[2] < 0 || core[2] > 0x3ff)
		return false;
	out->shift = core[0];
	out->threshold = core[1];
	out->gain = core[2];
	for (unsigned int i = 0; i < out->coring.size(); i++) {
		if (core[3 + i] < 0 || core[3 + i] > 31)
			return false;
		out->coring[i] = core[3 + i];
	}
	return true;
}

std::optional<libcamera::camss::BafParams> bafParams(const google::TableFile &tables,
						     const Size &size)
{
	std::vector<uint8_t> input;
	std::vector<float> roi, hIir, vIir;
	std::vector<int32_t> hCore, vCore;
	if (!tables.get("baf.input", google::TableFile::Uint8, 2, &input) ||
	    !tables.get("baf.roi", google::TableFile::Float32, 2, &roi) ||
	    !tables.get("baf.h.iir", google::TableFile::Float32, 10, &hIir) ||
	    !tables.get("baf.v.iir", google::TableFile::Float32, 10, &vIir) ||
	    !tables.get("baf.h.core", google::TableFile::Int32, 20, &hCore) ||
	    !tables.get("baf.v.core", google::TableFile::Int32, 20, &vCore))
		return std::nullopt;
	/* G2Q_BAF_Config: channel Y when input[0] is 1, Gr when input[1] is 1. */
	if (input[0] == 1 || !(roi[0] > 0.0f && roi[0] <= 0.5f) ||
	    !(roi[1] > 0.0f && roi[1] <= 0.5f))
		return std::nullopt;

	libcamera::camss::BafParams baf{};
	baf.frameTag = kBafTag;
	baf.gb = input[1] == 0;
	const unsigned int w = static_cast<unsigned int>(roi[0] * size.width) & ~1u;
	const unsigned int h = static_cast<unsigned int>(roi[1] * size.height) & ~1u;
	baf.left = ((size.width - w) / 2) & ~1u;
	baf.top = ((size.height - h) / 2) & ~1u;
	baf.width = w - 1;
	baf.height = h - 1;

	if (!bafFilter(hIir, hCore, &baf.horizontal) || !bafFilter(vIir, vCore, &baf.vertical))
		return std::nullopt;

	return baf;
}

/* The window type of baf.*, that of weak light */
constexpr unsigned int kBafType = 1;

/*
 * Put the filters for a window of \a type into \a baf, as the stock autofocus
 * does (GenerateBafConfig, libg3a_gaf_v2 0x135444). It has a bank of sets for
 * coarse contrast scans and a "Precise" one for fine and phase searches. The
 * photo and the video tuning have the same.
 */
bool bafFilters(const std::vector<uint8_t> &tuning, bool precise, unsigned int type,
		libcamera::camss::BafParams *baf)
{
	auto filter = [&](size_t offset, libcamera::camss::BafFilter *out) {
		const uint8_t *set = &tuning[(precise ? 0x1004 : 0x84) + type * 0x1f0 + offset];
		std::vector<float> iir(10);
		std::vector<int32_t> core(20);
		uint16_t shift;
		memcpy(iir.data(), set, 40);
		memcpy(&shift, set + 0x28, 2);
		core[0] = shift;
		memcpy(&core[1], set + 0x2c, 76);
		return bafFilter(iir, core, out);
	};
	return filter(0xcc, &baf->horizontal) && filter(0x178, &baf->vertical);
}

/* The sets of the types StockAf::windowType() has, or nothing if one is not valid */
std::vector<uint8_t> bafSets(const google::TableFile &tables)
{
	std::vector<uint8_t> tuning;
	if (!tables.get("af.photo", google::TableFile::Uint8, google::AfTuning::kSize, &tuning))
		return {};

	libcamera::camss::BafParams baf;
	for (bool precise : { false, true })
		for (unsigned int type : { 0, 1, 4 })
			if (!bafFilters(tuning, precise, type, &baf))
				return {};
	return tuning;
}

} /* namespace */

class IPACamss : public IPACamssInterface
{
public:
	int init(const IPASettings &settings, const IPAConfigInfo &configInfo,
		 ControlInfoMap *ipaControls) override;
	int configure(const IPAConfigInfo &configInfo,
		      ControlInfoMap *ipaControls) override;
	void start(const ControlList &controls, const uint32_t paramsBufferId, const bool pdActive,
		   ControlList *sensorControls, uint32_t *paramsBytesused,
		   ControlList *paramsMetadata) override;
	void stop() override
	{
		stopTime_ = std::chrono::steady_clock::now();
		if (aeRan_ && googleAe_)
			saveSession();
		/* A start that fails later stops without one of its own */
		aeRan_ = false;
		trace_.close();
	}

	void mapBuffers(const std::vector<IPABuffer> &buffers, bool readOnly) override;
	void unmapBuffers(const std::vector<uint32_t> &ids) override;

	void queueRequest(const ControlList &controls) override;
	void setDetectedFaces(const std::vector<Rectangle> &faces) override
	{
		if (faceAe_)
			faces_ = faces;
	}
	void fillParams(const uint32_t bufferId, const double digitalGain,
			const int32_t gainCode, const int32_t exposure) override;
	void processStats(const uint32_t frame, const uint32_t bufferId,
			  const uint32_t bytesused,
			  const ControlList &sensorControls,
			  const uint64_t timestamp,
			  const double digitalGain, const float gyro,
			  const float gravityZ) override;
	void processFocus(const uint32_t frame, const double measure,
			  const int32_t lensCode, const double lensAge) override;
	void processPd(const uint32_t frame, const uint32_t bufferId,
		       const uint32_t bytesused, const uint32_t stride,
		       const int32_t lensCode, const double lensAge) override;

private:
	/* Exposure lines, gain code and VBLANK (-1: the sensor has none) */
	struct SensorCodes {
		int32_t exposure;
		int32_t gain;
		int32_t vblank;
		bool operator==(const SensorCodes &other) const
		{
			return exposure == other.exposure && gain == other.gain &&
			       vblank == other.vblank;
		}
	};

	void setLiveTone(const ControlList &controls);
	void handleControls(const ControlList &controls);
	void setGoogleExposure(double time, double gain, double shown = 0);
	void setFrameLengthLimits(int32_t min, int32_t max);
	void selectAbf();
	SensorCodes sensorCodes() const;
	ControlList sensorControlList(const SensorCodes &codes) const;
	void queueSensorControls();
	void updateAwb(const RGB<double> &means);
	void initGoogle(const ValueNode &tuning, const std::string &tuningFile);
	void updateGatm(const Statistics &stats, const google::AeResult &ae,
			ControlList *metadata);
	void updateTintless(const BgGrid &grid);
	void applyDysco(libcamera::camss::LscParams *lsc);
	void updateGoogleAwb(const BgGrid &grid, utils::Duration exposureTime,
			     double gain);
	void colourParams(libcamera::camss::IspParams *params, ControlList *metadata);
	uint32_t writeParams(uint32_t bufferId, ControlList *metadata, double requested,
			     double sensorGain, int32_t exposure);
	void updateFocus();
	void traceFocus();
	void processBafFocus(uint32_t frame);
	/* Whether the BF setup follows the search, and the one for it now */
	bool bafSwitched() const { return !bafSets_.empty() && !bafTag_.lost; }
	const std::optional<libcamera::camss::BafParams> &bafWanted();
	bool bafMeasures();

	std::unique_ptr<CameraSensorHelper> camHelper_;
	std::map<uint32_t, MappedFrameBuffer> buffers_;
	ControlInfoMap sensorInfoMap_;

	utils::Duration lineDuration_;
	utils::Duration minExposureTime_;
	/* The AE's: at the longest frame the limits and aeFrameLength_ allow */
	utils::Duration maxExposureTime_;
	/*
	 * Frame length in lines, the sensor height plus VBLANK: the exposure
	 * margin below it, the range FrameDurationLimits may ask for (the mode
	 * default up to the sensor maximum) and the active limits. Without a
	 * VBLANK control the frame length is the exposure and the range is
	 * the exposure maximum.
	 */
	bool vblank_ = false;
	int32_t exposureMargin_ = 0;
	std::pair<int32_t, int32_t> frameLengthRange_;
	std::pair<int32_t, int32_t> frameLengthLimits_;
	int32_t defaultFrameLength_ = 0;
	/* The longest frame the AE may ask for */
	int32_t aeFrameLength_ = 0;
	double minGain_ = 1.0;
	double maxGain_ = 1.0;

	Agc agc_;
	AwbGrey awb_;
	/*
	 * Our own autofocus, and the stock one if its private tuning is there.
	 * configure() points af_ at one of them, stockAf_ only at the latter.
	 */
	Af ownAf_;
	std::unique_ptr<StockAf> stock_;
	Af *af_ = &ownAf_;
	StockAf *stockAf_ = nullptr;
	/*
	 * Google AWB (GoogleAwb tuning with the private tables of
	 * gen-private-google-3a.py), in place of grey world, and its last result
	 */
	std::optional<google::GoogleAwb> googleAwb_;
	std::optional<google::AwbResult> googleAwbResult_;
	/*
	 * Google AE (GoogleAgc tuning) in place of the libipa AGC, for sensor
	 * modes with a table and frames with an AWB grid
	 */
	std::optional<google::TableFile> googleTables_;
	std::unique_ptr<google::GoogleAe> googleAe_;
	/*
	 * Experimental, opt-in (LIBCAMERA_CAMSS_FACE_AE): face rectangles in
	 * the sensor's pixel array, set by the application as the request
	 * control FaceDetectFaceRectangles, meter the Google AE as stock face
	 * detection does. The last list received holds until the next one
	 * (empty: no face) or the next start; each statistics frame meters
	 * the list as it is then. When the automatic detector is enabled,
	 * setDetectedFaces() replaces this list before every processStats().
	 * metadataReady() reports the faces metered on each frame.
	 * faceCrop_ is the mode's crop. The Google AWB weighs the same faces
	 * as the stock AWB does.
	 */
	bool faceAe_ = false;
	/*
	 * debug::ZoomRatio, and the area the histogram was last told to count. The
	 * exposure sees what the zoom shows, as in stock, if the driver can move
	 * the histogram; the white balance sees the whole picture.
	 */
	bool liveHistogram_ = false;
	float zoom_ = 1;
	std::array<int, 4> histogramArea_{};
	std::vector<Rectangle> faces_;
	Rectangle faceCrop_;
	/* faces_ as (x, y, width, height) */
	std::vector<std::array<float, 4>> faceRects(const std::optional<Rectangle> &seen = {}) const;
	/*
	 * Google gATM (GoogleGatm tuning): the tone curve it computes from the
	 * AE result and the histogram, written to the IFE GTM, and the rest of
	 * its output (the LTM gains, for a later IPE stage)
	 */
	std::optional<google::TableFile> gatmTables_;
	std::unique_ptr<google::GoogleGatm> googleGatm_;
	int gatmTable_ = -1;
	std::string sensorModel_;
	std::optional<libcamera::camss::GtmParams> gtm_;
	std::optional<libcamera::camss::GtmParams> lastGtm_;
	/*
	 * BF v2.4 statistics (LIBCAMERA_CAMSS_BAF): the setup for a whole stream,
	 * and if the driver can change it in one the stock sets of filters, whether
	 * it takes another window too, the setup for StockAf::setup() and whether
	 * the block can measure in that window
	 */
	std::optional<libcamera::camss::BafParams> baf_;
	std::vector<uint8_t> bafSets_;
	bool bafWindow_ = false;
	std::optional<libcamera::camss::BafParams> bafNow_;
	std::optional<unsigned int> bafSetup_;
	bool bafFits_ = false;
	SetupTag bafTag_;
	/*
	 * With BF statistics, autofocus takes their focus value in place of
	 * the pipeline's: the lens code of a frame (processFocus()) and its BF
	 * value (processStats()), joined on the frame. The image and statistics
	 * buffers complete independently, so either side may lead by a few
	 * frames.
	 */
	struct FocusLens {
		int32_t code;
		double age;
	};
	static constexpr size_t kFocusJoinFrames = 8;
	std::map<uint32_t, FocusLens> focusLens_;
	struct BafFocus {
		double value;
		FocusSums sums;
		uint64_t tag;
	};
	std::map<uint32_t, BafFocus> bafFocus_;
	/* The total exposure the contrast is held at, and the table last sent */
	double bafExposure_ = 0;
	std::optional<std::array<uint32_t, 32>> bafGamma_;
	google::GatmOutput gatmOutput_;
	/*
	 * The part (exponent) of the AE's DRC gain handed to gATM. The sensor
	 * follows the mid loop here, not the stock short exposure the DRC gain
	 * makes up for, so the default hands none: a curve of unity. 1 is the
	 * stock behaviour, for an exposure that follows the low loop.
	 */
	double gatmDrcShare_ = 0.0;
	/* HDR+ preview: expose as for the capture, tone map with the gATM */
	bool hdrPreview_ = false;
	/* The digital gain has to be in the statistics, see processStats() */
	bool shotExposure_ = false;
	/* The viewfinder is tone mapped as the photo, see debug::LiveTone */
	bool liveTone_ = false;
	/* Opt-in diagnostic AE pair; no effect unless its environment is set. */
	unsigned int gatmInjectionFrame_ = 0;
	/*
	 * Google dynamic shading colour (GoogleDysco tuning): the lens shading
	 * mesh of the tuning, re-estimated from the tintless grid of each frame
	 */
	std::vector<uint8_t> dyscoParams_;
	std::optional<google::Dysco> dysco_;
	/* The tintless grid the next mesh is estimated from */
	std::optional<std::array<google::DyscoCell, google::kDyscoRows * google::kDyscoCols>> dyscoCells_;
	/* Brightness value of the last Google AE estimate */
	std::optional<double> bv_;
	std::optional<double> lux_;
	/* AfState and lens code last sent to the pipeline handler */
	std::optional<std::tuple<int32_t, int32_t, Rectangle, bool>> focus_;
	std::optional<Interpolator<Matrix<float, 3, 3>>> ccms_;

	/* Bayer-stage blocks, and the statistics levels they result in */
	IspTuning tuning_;
	bool lscActive_ = false;
	SignalLevels levels_;

	/* Exposure requested from the sensor, by AE or manually */
	bool exposureAuto_ = true;
	bool gainAuto_ = true;
	utils::Duration exposureTime_;
	double gain_ = 0.0;
	bool started_ = false;
	/* What the Google AE asks for beyond the sensor's gain, in the demux gain */
	double digitalGain_ = 1.0;
	double queuedDigital_ = 1.0;
	double startDigital_ = 1.0;
	double requestedDigital() const
	{
		return ((googleAe_ && exposureAuto_ && gainAuto_) ||
			(!exposureAuto_ && !gainAuto_)) ? digitalGain_ : 1.0;
	}
	/* What the Google AE last set: time (s), gain, and time x gain shown */
	std::array<double, 3> aeShown_{};
	/* That is for LiveTone, as bright as the photo */
	bool aeLive_ = false;
	bool aeConverged_ = false;
	/* It had statistics in this session */
	bool aeRan_ = false;
	/*
	 * The state the last session with the Google AE left (google::State), and
	 * the file it is in for the other processes that use the camera. No file
	 * without XDG_RUNTIME_DIR.
	 */
	std::vector<double> session_;
	std::string sessionFile_;
	bool sessionState(google::State &s, bool all = true);
	void saveSession();
	bool resumeSession(bool still);
	/* Target over luma, in stops */
	double aeError_ = INFINITY;
	float evRequested_ = 0;
	float evApplied_ = 0;
	/*
	 * A 16:9 mode. Stock takes the ghawb video tuning in these sensor modes
	 * for every use case, and the photo one in the 4:3 modes (GetTuning).
	 */
	bool video_ = false;
	unsigned int baselineFrames_ = 0;
	std::chrono::steady_clock::time_point stopTime_;
	SensorCodes queuedCodes_{};

	/* Applied grey-world gains, and the filtered estimate */
	bool awbAuto_ = true;
	/* Off without gains of the client's own, as Android's AWB lock */
	bool awbLocked_ = false;
	/* The scene is lit by the torch, see debug::Torch */
	bool torch_ = false;
	std::optional<RGB<double>> awbGains_;
	std::optional<RGB<double>> awbFiltered_;
	RGB<double> manualGains_{ 1.0 };
	std::optional<Matrix<float, 3, 3>> ccm_;
	unsigned int ccmTemperature_ = 0;
	/* The IPE applies the CCM and gamma; the VFE keeps identity and linear. */
	bool ipeColour_ = false;
	std::vector<uint16_t> ipeGamma_;

	/* White balance, CCM and BPC blocks last written, empty before startup */
	std::vector<uint8_t> lastParams_;
	/* Demux gain, noise filter, lens shading gains and linearization last written */
	std::array<uint16_t, 4> demuxGain_{};
	std::optional<libcamera::camss::AbfParams> abf_;
	/* The stock noise filter table in use */
	std::string abfTable_;
	std::array<std::array<uint16_t, libcamera::camss::kLscNodes>, 4> lscGains_{};
	std::optional<libcamera::camss::LinearizationParams> linearization_;

	/*
	 * PDAF (GooglePdaf tuning, sections of its tables): pdaf.eeprom, the
	 * rear module calibration; pdaf.core, the PD core tuning; pdaf.conf,
	 * the stock AF's confidence thresholds as rows of (analogue gain,
	 * low, high). Then the sensor output size the phase-detect frames
	 * derive from, and the result of the latest one for the AF. defocus
	 * is the measured correction in lens control units.
	 */
	std::optional<google::PdafCalibration> pdafCalibration_;
	std::optional<google::PdafCoreTuning> pdafCore_;
	std::vector<float> pdafConf_;
	/* Counted afresh for each stream and AF scan (the Af scans() it counted in) */
	google::PdafConfidence pdafConfidence_;
	uint32_t pdafScans_ = 0;
	Size sensorSize_;
	struct PdafResult {
		uint32_t frame;
		int32_t lensCode;
		double lensAge;
		std::optional<google::PdafWindow> window;
		std::optional<int32_t> defocus;
		bool confident;
	};
	std::optional<PdafResult> pdaf_;

	void traceFrame(uint32_t frame, uint64_t timestamp, const ControlList &sensorControls);
	Trace trace_;
};

int IPACamss::init(const IPASettings &settings, const IPAConfigInfo &configInfo,
		   ControlInfoMap *ipaControls)
{
	sensorModel_ = settings.sensorModel;
	const char *directory = utils::secure_getenv("XDG_RUNTIME_DIR");
	if (directory && directory[0] == '/')
		sessionFile_ = std::string(directory) + "/libcamera-camss-" + sensorModel_ + ".3a";
	camHelper_ = CameraSensorHelperFactoryBase::create(settings.sensorModel);
	if (!camHelper_) {
		LOG(IPACamss, Error)
			<< "No camera sensor helper for " << settings.sensorModel;
		return -ENODEV;
	}

	/* Without a tuning file, use the libipa defaults and no CCM. */
	std::unique_ptr<ValueNode> tuning = std::make_unique<ValueNode>();
	if (!settings.configurationFile.empty()) {
		File file(settings.configurationFile);
		if (!file.open(File::OpenModeFlag::ReadOnly)) {
			LOG(IPACamss, Error)
				<< "Failed to open " << settings.configurationFile;
			return file.error();
		}

		tuning = YamlParser::parse(file);
		if (!tuning)
			return -EINVAL;
	}

	int ret = agc_.parseTuningData(algorithmTuning(*tuning, "Agc"));
	if (ret)
		return ret;
	if (!agc_.exposureModeHelpers().count(controls::ExposureNormal)) {
		LOG(IPACamss, Error) << "Tuning lacks ExposureNormal";
		return -EINVAL;
	}

	/*
	 * Grey-world gains need no tuning. AwbGrey::init() only reads the
	 * optional Kelvin-to-gain curve, unused by this gains-only IPA.
	 * Still diagnose a malformed curve if the tuning supplies one.
	 */
	const ValueNode &awb = algorithmTuning(*tuning, "Awb");
	if (awb.contains("colourGains")) {
		ret = awb_.init(awb);
		if (ret)
			return ret;
	}

	initGoogle(*tuning, settings.configurationFile);

	Interpolator<Matrix<float, 3, 3>> ccms;
	ret = ccms.readYaml(algorithmTuning(*tuning, "Ccm")["ccms"], "ct", "ccm");
	if (!ret)
		ccms_ = std::move(ccms);
	else if (ret != -ENOENT)
		return ret;
	else
		LOG(IPACamss, Warning) << "No CCM in the tuning file, using identity";

	ret = ownAf_.parseTuningData(algorithmTuning(*tuning, "Af"));
	if (ret)
		return ret;

	ret = tuning_.parse(*tuning);
	if (ret)
		return ret;

	levels_ = tuning_.signalLevels();
	if (levels_.white <= levels_.black) {
		LOG(IPACamss, Error) << "Black processing leaves no signal range";
		return -EINVAL;
	}
	agc_.setBlackLevel(levels_.black);
	LOG(IPACamss, Debug)
		<< "Statistics black " << levels_.black << ", white " << levels_.white;

	return configure(configInfo, ipaControls);
}

int IPACamss::configure(const IPAConfigInfo &configInfo,
			ControlInfoMap *ipaControls)
{
	const IPACameraSensorInfo &info = configInfo.sensorInfo;
	const ControlInfoMap &sensorControls = configInfo.sensorControls;

	auto exposure = sensorControls.find(V4L2_CID_EXPOSURE);
	auto gain = sensorControls.find(V4L2_CID_ANALOGUE_GAIN);
	if (exposure == sensorControls.end() || gain == sensorControls.end() ||
	    !info.pixelRate) {
		LOG(IPACamss, Error) << "Sensor lacks exposure or gain controls";
		return -EINVAL;
	}

	sensorInfoMap_ = sensorControls;
	sensorSize_ = info.outputSize;
	video_ = info.outputSize.width * 10 > info.outputSize.height * 16;
	pdafConfidence_.reset();
	lineDuration_ = info.minLineLength * 1.0s / info.pixelRate;
	ipeColour_ = configInfo.ipeColour;
	ipeGamma_ = configInfo.ipeGamma;

	/*
	 * The sensor bounds the exposure by the current frame length. The
	 * pipeline handler configures the mode at its default VBLANK, so the
	 * exposure maximum gives the margin the sensor keeps below the frame
	 * length. Shorter and longer frames are down and up to the sensor's
	 * VBLANK limits, for FrameDurationLimits to ask; the default frame
	 * stays the default.
	 */
	minExposureTime_ = exposure->second.min().get<int32_t>() * lineDuration_;
	const int32_t exposureMax = exposure->second.max().get<int32_t>();
	auto vblank = sensorControls.find(V4L2_CID_VBLANK);
	vblank_ = false;
	int32_t defFrameLength = exposureMax;
	if (vblank != sensorControls.end()) {
		const int32_t height = info.outputSize.height;
		frameLengthRange_ = { height + vblank->second.min().get<int32_t>(),
				      height + vblank->second.max().get<int32_t>() };
		defFrameLength = height + vblank->second.def().get<int32_t>();
		exposureMargin_ = defFrameLength - exposureMax;
		vblank_ = exposureMargin_ >= 0 &&
			  frameLengthRange_.first <= defFrameLength &&
			  frameLengthRange_.second >= defFrameLength;
	}
	if (!vblank_) {
		exposureMargin_ = 0;
		defFrameLength = exposureMax;
		frameLengthRange_ = { exposureMax, exposureMax };
	}
	minGain_ = camHelper_->gain(gain->second.min().get<int32_t>());
	maxGain_ = camHelper_->gain(gain->second.max().get<int32_t>());
	if (!std::isfinite(minGain_) || !std::isfinite(maxGain_) ||
	    minGain_ <= 0 || maxGain_ < minGain_) {
		LOG(IPACamss, Error) << "Invalid sensor analogue-gain bounds from the helper";
		return -EINVAL;
	}

	utils::Duration defExposureTime = exposure->second.def().get<int32_t>() * lineDuration_;
	double defGain = camHelper_->gain(gain->second.def().get<int32_t>());

	agc_.configure(lineDuration_, camHelper_.get());

	googleAe_.reset();
	digitalGain_ = 1.0;
	faceAe_ = false;
	if (googleTables_) {
		googleAe_ = std::make_unique<google::GoogleAe>();
		/*
		 * The stock photo viewfinder runs the rear sensor at 4032x3024,
		 * and we run it binned to 2016x1512. The stock table of that
		 * size is for 60 fps: its staircase ends at a sixtieth of a
		 * second and only raises the gain from there. Nothing else in
		 * the two tables differs but the frame rate, so take the photo
		 * one. A shorter frame still caps the exposure.
		 */
		Size aeSize = info.outputSize == Size(2016, 1512) ? Size(4032, 3024)
								  : info.outputSize;
		/* Stock never runs this mode of the front camera, browsers do. */
		if (info.outputSize == Size(1280, 720))
			aeSize = Size(3264, 2448);
		if (!googleAe_->init(*googleTables_, aeSize.width, aeSize.height)) {
			LOG(IPACamss, Warning)
				<< "No Google AE table for " << aeSize
				<< ", using the libipa AGC";
			googleAe_.reset();
		}
	}
	liveHistogram_ = googleAe_ && configInfo.liveHistogram;
	faceCrop_ = info.analogCrop;
	if (googleAe_ && utils::secure_getenv("LIBCAMERA_CAMSS_FACE_AE")) {
		faceAe_ = true;
		LOG(IPACamss, Info) << "Face-priority AE over " << faceCrop_;
	}

	/*
	 * The stock AE's longest exposure (CalculateMaxExposureTime) is the
	 * last exposure time of its staircase, capped by the frame rate range
	 * the app asks for. With the stock tables AE stops at that frame,
	 * otherwise at the longest frame the limits allow. That cap is the
	 * minimum of the frame rate range: CamX hands the range over as maximum,
	 * minimum, and the stock AE divides by the second. The stock app asks
	 * for 15 to 30 fps in photo mode. The limits here default to the mode's
	 * default frame (30 fps); an app that allows longer frames in
	 * FrameDurationLimits gets the longer exposures.
	 */
	aeFrameLength_ = frameLengthRange_.second;
	if (googleAe_ && vblank_) {
		const int32_t lines = static_cast<int32_t>(
			std::ceil(googleAe_->maxStairExposure() * 1.0s / lineDuration_));
		aeFrameLength_ = std::clamp(lines + exposureMargin_, defFrameLength,
					    frameLengthRange_.second);
	}
	/* The front camera's small modes default to 60 and 120 fps, too short to expose indoors. */
	if (vblank_ && defFrameLength * lineDuration_ < 1.0s / 31)
		defFrameLength = std::min<int32_t>(std::lround(1.0s / 30 / lineDuration_),
						   frameLengthRange_.second);
	defaultFrameLength_ = defFrameLength;
	setFrameLengthLimits(defFrameLength, defFrameLength);
	if (vblank_)
		LOG(IPACamss, Info)
			<< "Frame length " << frameLengthRange_.first << " to "
			<< frameLengthRange_.second << " lines, AE up to "
			<< aeFrameLength_ << " (" << utils::Duration(aeFrameLength_ * lineDuration_)
			<< ") within FrameDurationLimits";

	/*
	 * Keep the exposure across sessions, as exposure time x gain within
	 * the new limits: a raw still in the full mode starts from the last
	 * preview AE result. Before the first start the sensor default holds:
	 * at init() the sensor may still have the frame length of an earlier
	 * process, which the exposure default follows.
	 */
	if (!started_) {
		exposureTime_ = defExposureTime;
		gain_ = defGain;
	}
	std::tie(exposureTime_, gain_) =
		clampExposure(exposureTime_, gain_, minExposureTime_, maxExposureTime_,
			      minGain_, maxGain_);

	/*
	 * A mode with the same table keeps the gATM state for a warm start (see
	 * start()), as the stock still inside the preview session does.
	 */
	int table = -1;
	if (googleAe_ && gatmTables_) {
		const int sensorId = googleSensorId(sensorModel_);
		const unsigned int mode = info.outputSize.width == 2016 ? kGatmHalfMode : kGatmFullMode;
		table = sensorId < 0 ? -1 : google::GoogleGatm::selectTable(sensorId, mode, false);
	}
	if (!googleGatm_ || table != gatmTable_) {
		googleGatm_.reset();
		gtm_.reset();
		gatmTable_ = table;
	}
	if (!googleGatm_ && table >= 0) {
		googleGatm_ = std::make_unique<google::GoogleGatm>();
		if (!googleGatm_->init(*gatmTables_, table))
			googleGatm_.reset();
	}
	if (!googleGatm_ && googleAe_ && gatmTables_)
		LOG(IPACamss, Warning)
			<< "No usable gATM table for " << sensorModel_ << " "
			<< info.outputSize << ", identity GTM";

	/*
	 * BF statistics need the camss titan170_baf=1
	 * module parameter and the private AF tables.
	 */
	baf_.reset();
	bafSets_.clear();
	bafWindow_ = false;
	bafNow_.reset();
	bafSetup_.reset();
	/* Only a camera with a focus lens uses them. */
	if (configInfo.useBaf && !configInfo.lensControls.empty()) {
		if (configInfo.requirePdafCalibration && (!pdafCalibration_ || !pdafCore_)) {
			LOG(IPACamss, Warning) << "Missing PD calibration, falling back to contrast";
			return -ENODATA;
		}
		if (googleTables_)
			baf_ = bafParams(*googleTables_, info.outputSize);
		if (!baf_) {
			LOG(IPACamss, Warning) << "Missing or invalid Google BF tuning";
			return -ENODATA;
		}
		LOG(IPACamss, Info)
			<< "BF statistics ROI (" << baf_->left << ", " << baf_->top << ") "
			<< baf_->width << "x" << baf_->height << " of " << info.outputSize;
	}

	/* The lens shading mesh covers one sensor mode. */
	lscActive_ = tuning_.selectLsc(info.outputSize);
	if (tuning_.params.lsc && !lscActive_)
		LOG(IPACamss, Warning)
			<< "No lens shading tables for " << info.outputSize;

	/* The statistics grid covers the whole field of view of the mode. */
	dysco_.reset();
	dyscoCells_.reset();
	if (lscActive_ && !dyscoParams_.empty()) {
		/* Stock SetSensorCrop: the pixel array, then the mode's crop in it */
		const google::DyscoCrop crop = {
			static_cast<float>(info.activeAreaSize.width),
			static_cast<float>(info.activeAreaSize.height),
			static_cast<float>(info.analogCrop.x),
			static_cast<float>(info.analogCrop.y),
			static_cast<float>(info.analogCrop.width),
			static_cast<float>(info.analogCrop.height),
		};
		dysco_.emplace();
		/* Stock flips the front sensor both ways, here it reads out unflipped. */
		if (!dysco_->configure(dyscoParams_.data(), crop, googleSensorId(sensorModel_) == 1))
			dysco_.reset();
		else
			LOG(IPACamss, Info)
				<< "DysCo over " << info.analogCrop << " of "
				<< info.activeAreaSize;
	}

	abfTable_.clear();
	selectAbf();
	/* The noise filter's radial origin is the image centre (stock ABF34). */
	std::optional<libcamera::camss::AbfParams> &abf = tuning_.params.abf;
	if (abf) {
		int32_t bx = std::clamp<int32_t>(-static_cast<int32_t>(info.outputSize.width / 2),
						 -3120, 3110);
		int32_t by = std::clamp<int32_t>(-static_cast<int32_t>(info.outputSize.height / 2),
						 -8192, -5);
		uint32_t rSquare = std::min<uint32_t>(0x4948900, bx * bx + by * by);
		uint8_t shift = 0;
		while (shift < 15 && rSquare >> shift >= 8192)
			shift++;

		abf->bx = bx;
		abf->by = by;
		abf->rSquareInit = rSquare;
		abf->rSquareShift = shift;
	}

	ControlInfoMap::Map ctrls;
	ctrls[&controls::AeEnable] = ControlInfo(false, true, true);
	ctrls[&controls::ExposureTimeMode] =
		ControlInfo({ { ControlValue(controls::ExposureTimeModeAuto),
				ControlValue(controls::ExposureTimeModeManual) } },
			    ControlValue(controls::ExposureTimeModeAuto));
	ctrls[&controls::AnalogueGainMode] =
		ControlInfo({ { ControlValue(controls::AnalogueGainModeAuto),
				ControlValue(controls::AnalogueGainModeManual) } },
			    ControlValue(controls::AnalogueGainModeAuto));
	const utils::Duration longestExposure =
		(frameLengthRange_.second - exposureMargin_) * lineDuration_;
	ctrls[&controls::ExposureTime] =
		ControlInfo(static_cast<int32_t>(minExposureTime_.get<std::micro>()),
			    static_cast<int32_t>(longestExposure.get<std::micro>()),
			    static_cast<int32_t>(defExposureTime.get<std::micro>()));
	if (vblank_) {
		auto duration = [&](int32_t lines) {
			return static_cast<int64_t>(utils::Duration(lines * lineDuration_).get<std::micro>());
		};
		const std::array<int64_t, 2> limits{ duration(frameLengthLimits_.first),
						     duration(frameLengthLimits_.second) };
		ctrls[&controls::FrameDurationLimits] =
			ControlInfo(duration(frameLengthRange_.first),
				    duration(frameLengthRange_.second),
				    ControlValue(Span<const int64_t, 2>(limits)));
	}
	ctrls[&controls::AnalogueGain] =
		ControlInfo(static_cast<float>(minGain_), static_cast<float>(maxGain_),
			    static_cast<float>(defGain));
	if (googleAe_) {
		ctrls[&controls::ExposureValue] = ControlInfo(-2.f, 2.f, 0.f);
		ctrls[&controls::debug::LiveTone] = ControlInfo(false, true, false);
	}
	if (liveHistogram_)
		ctrls[&controls::debug::ZoomRatio] = ControlInfo(1.0f, 100.0f, 1.0f);
	ctrls[&controls::DigitalGain] =
		ControlInfo(1.0f, static_cast<float>(kMaxDigitalGain), 1.0f);
	ctrls[&controls::AwbEnable] = ControlInfo(false, true, true);
	ctrls[&controls::debug::Torch] = ControlInfo(false, true, false);
	ctrls[&controls::ColourGains] =
		ControlInfo(static_cast<float>(kMinColourGain),
			    static_cast<float>(kMaxColourGain), 1.0f);
	/*
	 * Non-stock: a video in another mode, without phase data, keeps our own
	 * autofocus. The stock core without phase looks again only when the picture
	 * changes, and lost the subject in the simulation (camss-af-loop).
	 * LIBCAMERA_CAMSS_STOCK_AF=1 takes the stock core there too, 0 nowhere.
	 */
	const char *choice = utils::secure_getenv("LIBCAMERA_CAMSS_STOCK_AF");
	const bool useStock = choice ? std::string_view(choice) != "0"
				     : !video_ || google::pdafLayout(info.outputSize.width,
								     info.outputSize.height);
	const Af *last = af_;
	stockAf_ = useStock ? stock_.get() : nullptr;
	af_ = stockAf_ ? stockAf_ : &ownAf_;
	if (stock_ && !configInfo.lensControls.empty())
		LOG(IPACamss, Info) << (stockAf_ ? "Stock" : "Generic") << " autofocus";
	if (baf_ && configInfo.liveBaf && stockAf_) {
		bafSets_ = bafSets(*googleTables_);
		bafWindow_ = configInfo.liveBafWindow && !bafSets_.empty();
	}
	if (stockAf_)
		stockAf_->followWindow(bafWindow_);

	if (af_->configure(configInfo.lensControls,
			  sensorModel_ == "imx363" ? info.analogCrop : Rectangle{})) {
		af_->controls(&ctrls);
		if (af_ != last)
			af_->resume(*last);
	}
	if (faceAe_)
		ctrls[&controls::draft::FaceDetectFaceRectangles] =
			ControlInfo(Rectangle{}, Rectangle(info.activeAreaSize));

	*ipaControls = ControlInfoMap(std::move(ctrls), controls::controls);

	return 0;
}

void IPACamss::start(const ControlList &controls, const uint32_t paramsBufferId, const bool pdActive,
		     ControlList *sensorControls, uint32_t *paramsBytesused,
		     ControlList *paramsMetadata)
{
	started_ = true;
	faces_.clear();
	if (const char *directory = utils::secure_getenv("LIBCAMERA_CAMSS_TRACE"))
		trace_.open(directory, sensorModel_);
	/* A start list without AE or AWB controls is auto, not the last session's mode. */
	exposureAuto_ = gainAuto_ = true;
	awbAuto_ = true;
	awbLocked_ = false;
	torch_ = false;
	zoom_ = 1;
	evRequested_ = 0;
	baselineFrames_ = 0;
	shotExposure_ = tuning_.params.demux &&
			controls.get(controls::debug::ShotExposure).value_or(false);
	/* start() can follow stop() without a new configure(). */
	if (vblank_ && !controls.contains(controls::FrameDurationLimits.id())) {
		setFrameLengthLimits(defaultFrameLength_, defaultFrameLength_);
		selectAbf();
	}
	handleControls(controls);

	/*
	 * Like the stock HAL, a processed stream under the Google AE goes on from
	 * the last session, whatever the time since. The first one starts at the
	 * AE's start exposure (AECGetParam StartExposure), which its reset() state
	 * assumes.
	 */
	const bool googleAuto = googleAe_ && exposureAuto_ && gainAuto_ && paramsBufferId;
	/* Android takes a still after the preview without a restart. */
	const bool still = googleAuto && evApplied_ == 0 && aeConverged_ &&
			   std::chrono::steady_clock::now() - stopTime_ < kWarmStart;
	const bool warm = resumeSession(still);
	evApplied_ = 0;
	aeConverged_ = false;
	aeRan_ = false;
	aeError_ = INFINITY;
	/* The light of the last session does for the first frame only. */
	if (!googleAuto) {
		bv_.reset();
		lux_.reset();
	}
	agc_.resetFrameCount();
	/*
	 * Non-stock: a still from another process goes on from the preview too. It
	 * gives the exposure of that, which the automatic modes ignore otherwise.
	 */
	double startTes = 0;
	const auto startTime = controls.get(controls::ExposureTime);
	const auto startGain = controls.get(controls::AnalogueGain);
	if (googleAuto && startTime && startGain && *startTime > 0 && std::isfinite(*startGain)) {
		const float digital = controls.get(controls::DigitalGain).value_or(1.0f);
		startTes = std::min(*startTime / 1000.0 * std::max(*startGain, 1.0f) *
					    (std::isfinite(digital) ? std::max(digital, 1.0f) : 1.0f),
				    1e5);
	}
	if (googleAe_ && (!warm || startTes > 0))
		googleAe_->reset(startTes);
	/* No tone curve of another light or for another exposure */
	if (!warm || !googleAuto ||
	    (aeLive_ && !controls.get(controls::debug::LiveTone).value_or(false))) {
		if (googleGatm_)
			googleGatm_->reset();
		gtm_.reset();
	}
	liveTone_ = false;
	if (googleAe_)
		googleAe_->setPhotoMeter(false);
	setLiveTone(controls);
	gatmInjectionFrame_ = 0;
	if (dysco_) {
		dysco_->reset();
		dyscoCells_.reset();
	}
	std::optional<int32_t> phaseStart;
	if (pdActive && pdafCalibration_ && pdafCore_ &&
	    google::pdafLayout(sensorSize_.width, sensorSize_.height))
		phaseStart = 2047 - (pdafCalibration_->infinityDac + pdafCalibration_->macroDac) / 2;
	af_->setPhaseStart(phaseStart);
	if (stockAf_) {
		stockAf_->session(sensorSize_, video_,
				  sensorSize_.height * lineDuration_.get<std::milli>(),
				  phaseStart.has_value(), still);
	}
	af_->start(controls);
	pdafConfidence_.reset();
	pdafScans_ = af_->scans();
	focusLens_.clear();
	bafFocus_.clear();
	bafTag_ = {};
	bafExposure_ = 0;
	bafGamma_.reset();
	focus_.reset();
	updateFocus();

	if (googleAuto && warm && !(startTes > 0) && aeLive_ == liveTone_) {
		setGoogleExposure(aeShown_[0], aeShown_[1], aeShown_[2]);
	} else if (googleAuto) {
		const auto [time, gain] = googleAe_->exposure(startTes > 0 ? startTes
							      : warm ? googleAe_->tes()
								     : googleAe_->startTes());
		setGoogleExposure(time, gain);
	}

	/* Until its first result, the stock AWB's start gains (CreateGHAWBAlgorithmHandler) */
	if (googleAwb_ && !awbGains_ && googleAwb_->startGains) {
		const std::array<double, 3> &g = *googleAwb_->startGains;
		awbGains_ = RGB<double>({ g[0], g[1], g[2] }).clamp(kMinColourGain, kMaxColourGain);
	}

	queuedCodes_ = sensorCodes();
	startDigital_ = queuedDigital_ = requestedDigital();
	*sensorControls = sensorControlList(queuedCodes_);

	/* The isolated worker default-constructs output control lists. */
	*paramsMetadata = ControlList(controls::controls);

	/*
	 * A raw capture has no statistics and no parameters buffer: report
	 * the white balance it would get and the sensor black level, for
	 * processing it elsewhere.
	 */
	if (!paramsBufferId) {
		libcamera::camss::IspParams params = libcamera::camss::defaultIspParams();
		colourParams(&params, paramsMetadata);
		if (std::optional<int16_t> black = camHelper_->blackLevel()) {
			std::array<int32_t, 4> levels;
			levels.fill(*black);
			paramsMetadata->set(controls::SensorBlackLevels,
					    Span<const int32_t, 4>(levels));
		}
		*paramsBytesused = 0;
		return;
	}

	/* The startup buffer carries gamma, GTM and the black processing, live updates do not. */
	lastParams_.clear();
	lastGtm_.reset();
	*paramsBytesused = writeParams(paramsBufferId, paramsMetadata, startDigital_, gain_,
				       sensorCodes().exposure);
}

/*
 * What the next session goes on with besides the state of the AE: the exposure,
 * light, tone curve, white balance and lens position. Written, or read and put
 * to use, the last two only with \a all. False: not usable.
 */
bool IPACamss::sessionState(google::State &s, bool all)
{
	s(aeShown_, aeLive_, bv_, lux_);

	/* The modes of a camera may differ in their gATM table. */
	int table = gatmTable_;
	s(table);
	google::GoogleGatm other;
	other.reset();
	(googleGatm_ && table == gatmTable_ ? *googleGatm_ : other).state(s);

	std::optional<std::array<double, 3>> gains;
	if (awbGains_)
		gains = { awbGains_->r(), awbGains_->g(), awbGains_->b() };
	std::optional<int32_t> lens = af_->target();
	if (all) {
		s(gains, lens, googleAwbResult_);
		if (googleAwb_)
			googleAwb_->state(s);
	}
	if (!s.reading())
		return s.ok();
	if (!(all ? s.done() : s.ok()) ||
	    !std::all_of(aeShown_.begin(), aeShown_.end(), [](double x) { return x > 0; }))
		return false;

	gtm_.reset();
	if (googleGatm_ && googleGatm_->output().enable) {
		const google::GtmTable curve = googleGatm_->table();
		gtm_ = libcamera::camss::GtmParams{};
		gtm_->base = curve.base;
		gtm_->slope = curve.slope;
	}
	if (all && gains) {
		awbGains_ = RGB<double>({ (*gains)[0], (*gains)[1], (*gains)[2] })
				    .clamp(kMinColourGain, kMaxColourGain);
		/* The start asked to keep the white balance: this one */
		if (awbLocked_)
			manualGains_ = *awbGains_;
	}
	if (all && lens && af_->enabled())
		af_->setTarget(*lens);
	return true;
}

void IPACamss::saveSession()
{
	google::State s;
	googleAe_->state(s);
	/* The one before is better than none. */
	if (!sessionState(s))
		return;
	session_ = s.values();
	if (!sessionFile_.empty() && !saveState(sessionFile_, sensorModel_, session_))
		LOG(IPACamss, Warning) << "Failed to write " << sessionFile_ << ": " << strerror(errno);
}

/* Go on from the last session of any process, if there is one, or as a \a still from the preview just before */
bool IPACamss::resumeSession(bool still)
{
	if (!googleAe_)
		return false;

	/* The white balance and lens of this process are its own until another used the camera. */
	bool other = false;
	if (!sessionFile_.empty()) {
		auto values = loadState(sessionFile_, sensorModel_);
		other = values && *values != session_;
		if (other)
			session_ = std::move(*values);
	}
	if (session_.empty())
		return false;

	google::State s(session_);
	/*
	 * The motion rule is for photos, see processStats(). Stock starts it anew
	 * in each session (GcamAeAdapter's constructor), and it waits for the
	 * autofocus: that searches at the long exposure from the first frame on.
	 * At the short one after it the noise hides the slope of the contrast.
	 */
	if (googleAe_->resume(s, !video_ && still) && sessionState(s, other)) {
		if (!still)
			std::tie(aeShown_[0], aeShown_[1]) =
				googleAe_->restingExposure(aeShown_[0] * aeShown_[1] * 1000);
		LOG(IPACamss, Info) << "Starting at the last session's " << aeShown_[2] * 1000
				    << " ms x gain";
		return true;
	}

	LOG(IPACamss, Warning) << "The state of the last session is not usable";
	session_.clear();
	bv_.reset();
	lux_.reset();
	if (other && googleAwb_) {
		googleAwbResult_.reset();
		googleAwb_->reset();
	}
	return false;
}

void IPACamss::mapBuffers(const std::vector<IPABuffer> &buffers, bool readOnly)
{
	for (const IPABuffer &buffer : buffers) {
		const FrameBuffer fb(buffer.planes);
		MappedFrameBuffer map(&fb, readOnly ? MappedFrameBuffer::MapFlag::Read
						    : MappedFrameBuffer::MapFlag::ReadWrite);
		/* An unmapped buffer is unknown: its stats and params are rejected. */
		if (!map.isValid() || map.planes().empty()) {
			LOG(IPACamss, Error) << "Failed to map buffer " << buffer.id;
			continue;
		}

		buffers_.emplace(buffer.id, std::move(map));
	}
}

void IPACamss::unmapBuffers(const std::vector<uint32_t> &ids)
{
	for (uint32_t id : ids)
		buffers_.erase(id);
}

/*
 * Set the sensor exposure and the digital gain for \a time (s) x \a gain
 * from the Google AE, the gain beyond the sensor's in the digital gain. The
 * digital gain raises the picture to \a shown, time x gain, if that is more.
 */
void IPACamss::setGoogleExposure(double time, double gain, double shown)
{
	double total;
	std::tie(exposureTime_, total) =
		clampExposure(time * 1.0s, gain, minExposureTime_, maxExposureTime_,
			      minGain_, maxGain_ * kMaxDigitalGain);
	gain_ = splitGain(total, maxGain_, kMaxDigitalGain).first;

	/* What the sensor codes leave of the exposure time x gain asked for */
	const SensorCodes codes = sensorCodes();
	const double sensorTes = codes.exposure * lineDuration_.get<std::ratio<1>>() *
				 camHelper_->gain(codes.gain);
	if (!(shown > 0))
		shown = exposureTime_.get<std::ratio<1>>() * total;
	digitalGain_ = std::clamp(shown / sensorTes, 1.0, kMaxDigitalGain);
	/* What the AE wants: the exposure a restart begins with, no feedback. */
	aeShown_ = { time, gain, shown };
	aeLive_ = liveTone_;
}

/* Apply the AE and AWB mode and manual value controls. */
void IPACamss::setLiveTone(const ControlList &controls)
{
	const auto live = controls.get(controls::debug::LiveTone);
	/* Without the metering or a curve to go back to the picture stays as it is */
	if (!live || !tuning_.params.demux || !googleAe_ || !googleGatm_ || *live == liveTone_)
		return;

	liveTone_ = *live;
	googleAe_->setPhotoMeter(liveTone_);
	/*
	 * The stock HDRnet node undoes the global curve of the frame. Here the
	 * frame gets a neutral one instead, there is nothing to undo then.
	 * Afterwards updateGatm() gives the next one.
	 */
	if (liveTone_) {
		libcamera::camss::GtmParams &neutral = gtm_.emplace();
		neutral.base.fill(4096);
		neutral.slope.fill(0);
	}
}

void IPACamss::handleControls(const ControlList &controls)
{
	const auto ev = controls.get(controls::ExposureValue);
	if (ev && std::isfinite(*ev))
		evRequested_ = std::clamp(*ev, -2.f, 2.f);

	const auto aeEnable = controls.get(controls::AeEnable);
	const auto exposureMode = controls.get(controls::ExposureTimeMode);
	const auto gainMode = controls.get(controls::AnalogueGainMode);

	if (exposureMode)
		exposureAuto_ = *exposureMode == controls::ExposureTimeModeAuto;
	else if (aeEnable)
		exposureAuto_ = *aeEnable;

	if (gainMode)
		gainAuto_ = *gainMode == controls::AnalogueGainModeAuto;
	else if (aeEnable)
		gainAuto_ = *aeEnable;

	/*
	 * The frame length range in lines, rounded inward and clamped to the
	 * sensor's. A range that holds no whole line, as a fixed frame rate
	 * (30 fps: 33333 us both) mostly does, takes the line nearest to it:
	 * rounding the minimum up would run every such rate slightly slow.
	 * The nearest line may be a few microseconds under the requested
	 * minimum (IMX355 at 30 fps: 2614 lines, 33328.5 us for 33333 us,
	 * the stock full-resolution rate). That is preferred: 2615 lines
	 * (29.993 fps) drop a frame about every 2.4 minutes of 30 fps video.
	 */
	const auto frameDurations = controls.get(controls::FrameDurationLimits);
	if (vblank_ && frameDurations && !(*frameDurations)[0] && !(*frameDurations)[1]) {
		setFrameLengthLimits(defaultFrameLength_, defaultFrameLength_);
		selectAbf();
	} else if (vblank_ && frameDurations) {
		auto lines = [&](int64_t us, double (*round)(double)) {
			return static_cast<int32_t>(std::clamp<double>(round(us * 1.0us / lineDuration_),
								       frameLengthRange_.first,
								       frameLengthRange_.second));
		};
		const int32_t min = lines((*frameDurations)[0], [](double l) { return std::ceil(l); });
		const int32_t max = lines((*frameDurations)[1], [](double l) { return std::floor(l); });
		if (min <= max) {
			setFrameLengthLimits(min, max);
		} else {
			const int32_t nearest = lines(((*frameDurations)[0] + (*frameDurations)[1]) / 2,
						      [](double l) { return std::round(l); });
			setFrameLengthLimits(nearest, nearest);
		}
		selectAbf();
	}

	/* Manual values persist; without one the last AE value is kept. */
	const auto exposureTime = controls.get(controls::ExposureTime);
	if (!exposureAuto_ && exposureTime)
		exposureTime_ = std::clamp<utils::Duration>(*exposureTime * 1.0us,
							     minExposureTime_,
							     (frameLengthLimits_.second - exposureMargin_) *
								     lineDuration_);

	const auto gain = controls.get(controls::AnalogueGain);
	if (!gainAuto_ && gain && std::isfinite(*gain))
		gain_ = std::clamp<double>(*gain, minGain_, maxGain_);

	const auto digital = controls.get(controls::DigitalGain);
	if (!exposureAuto_ && !gainAuto_ && digital && std::isfinite(*digital))
		digitalGain_ = std::clamp<double>(*digital, 1.0, kMaxDigitalGain);

	torch_ = controls.get(controls::debug::Torch).value_or(torch_);
	const float zoom = controls.get(controls::debug::ZoomRatio).value_or(zoom_);
	if (std::isfinite(zoom))
		zoom_ = zoom;

	const auto awbEnable = controls.get(controls::AwbEnable);
	if (awbEnable && *awbEnable != awbAuto_) {
		awbAuto_ = *awbEnable;
		awbLocked_ = !awbAuto_;
		if (!awbAuto_ && awbGains_)
			manualGains_ = *awbGains_;
	}

	/*
	 * Read the raw value: an application may send one Rectangle instead
	 * of an array (cam does for a single entry), and the typed get()
	 * asserts on the array-ness. Any other type is ignored.
	 */
	const unsigned int faceId = controls::draft::FACE_DETECT_FACE_RECTANGLES;
	if (faceAe_ && controls.contains(faceId)) {
		const ControlValue &faces = controls.get(faceId);
		if (faces.type() == ControlTypeRectangle && faces.isArray()) {
			const auto rects = faces.get<Span<const Rectangle>>();
			faces_.assign(rects.begin(), rects.end());
		} else if (faces.type() == ControlTypeRectangle) {
			faces_.assign(1, faces.get<Rectangle>());
		}
	}

	const auto colourGains = controls.get(controls::ColourGains);
	if (!awbAuto_ && colourGains) {
		RGB<double> gains({ (*colourGains)[0], 1.0, (*colourGains)[1] });
		if (std::isfinite(gains.r()) && std::isfinite(gains.b())) {
			manualGains_ = gains.clamp(kMinColourGain, kMaxColourGain);
			awbLocked_ = false;
		}
	}
}

/*
 * Set the frame length limits, in lines within frameLengthRange_, and the AE
 * exposure limits they result in.
 */
void IPACamss::setFrameLengthLimits(int32_t min, int32_t max)
{
	frameLengthLimits_ = { min, max };
	const int32_t aeMax = std::min(max, aeFrameLength_);
	maxExposureTime_ = (aeMax - exposureMargin_) * lineDuration_;
	if (!googleAe_)
		return;

	/*
	 * The stock AE's frame rate limit: the longest frame, the exposure
	 * time it leaves (GetMaxExposureTimebyFPS, CalculateMaxExposureTime)
	 */
	googleAe_->setLimits({ minExposureTime_.get<std::ratio<1>>(),
			       maxExposureTime_.get<std::ratio<1>>(),
			       minGain_, maxGain_,
			       utils::Duration(aeMax * lineDuration_).get<std::ratio<1>>(),
			       kMaxDigitalGain });
}

/*
 * Take the stock noise filter table of the sensor mode. The stock camera has
 * another mode, with its own table, for more than 60 fps in the same size.
 */
void IPACamss::selectAbf()
{
	std::string name = "abf." + sensorSize_.toString();
	if (frameLengthLimits_.first * lineDuration_ < 1.0s / 61 &&
	    googleTables_ && googleTables_->has(name + ".fast"))
		name += ".fast";
	if (name == abfTable_)
		return;

	abfTable_ = name;
	std::vector<float> table;
	const bool stock = googleTables_ &&
			   googleTables_->get(name, google::TableFile::Float32, 0, &table);
	if (!tuning_.setStockAbf(table) || !stock)
		LOG(IPACamss, Warning)
			<< "No valid " << name << " in the Google 3A tables, "
			<< (tuning_.params.abf ? "using the default noise filter" : "no noise filter");
	else
		LOG(IPACamss, Info) << "Noise filter table " << name;
}

/*
 * The sensor codes of the exposure and gain asked for, and the VBLANK of the
 * shortest frame within the limits that holds the exposure. The sensor writes
 * VBLANK first (a priority write), so the exposure always fits the frame.
 */
IPACamss::SensorCodes IPACamss::sensorCodes() const
{
	const ControlInfo &exposure = sensorInfoMap_.find(V4L2_CID_EXPOSURE)->second;
	const ControlInfo &gain = sensorInfoMap_.find(V4L2_CID_ANALOGUE_GAIN)->second;

	int32_t lines = std::lround(exposureTime_ / lineDuration_);
	int32_t code = camHelper_->gainCode(gain_);

	/*
	 * gainCode truncates. A reported reciprocal gain rounded to float
	 * can land one code low on replay. Restore only an exact float
	 * match, preserving the normal floor for intermediate requests.
	 */
	if (!gainAuto_ && code < gain.max().get<int32_t>() &&
	    static_cast<float>(camHelper_->gain(code + 1)) == gain_)
		++code;

	lines = std::clamp(lines, exposure.min().get<int32_t>(),
			   frameLengthLimits_.second - exposureMargin_);
	int32_t vblank = -1;
	if (vblank_)
		vblank = std::max(frameLengthLimits_.first, lines + exposureMargin_) -
			 static_cast<int32_t>(sensorSize_.height);

	return { lines, std::clamp(code, gain.min().get<int32_t>(), gain.max().get<int32_t>()),
		 vblank };
}

ControlList IPACamss::sensorControlList(const SensorCodes &codes) const
{
	ControlList ctrls(sensorInfoMap_);
	ctrls.set(V4L2_CID_EXPOSURE, codes.exposure);
	ctrls.set(V4L2_CID_ANALOGUE_GAIN, codes.gain);
	if (vblank_)
		ctrls.set(V4L2_CID_VBLANK, codes.vblank);
	return ctrls;
}

/* Send the sensor controls when they changed. */
void IPACamss::queueSensorControls()
{
	SensorCodes codes = sensorCodes();
	const bool changed = !(codes == queuedCodes_);
	const double digital = requestedDigital();
	if (!changed && digital == queuedDigital_)
		return;

	queuedCodes_ = codes;
	queuedDigital_ = digital;
	setSensorControls.emit(sensorControlList(codes), digital, changed);
}

void IPACamss::queueRequest(const ControlList &controls)
{
	handleControls(controls);
	setLiveTone(controls);
	queueSensorControls();
	af_->expire();
	if (af_->queueRequest(controls)) {
		focusLens_.clear();
		bafFocus_.clear();
		pdafConfidence_.reset();
		pdaf_.reset();
		LOG(IPACamss, Debug) << "AF window " << af_->region().window();
	}
	updateFocus();
}

void IPACamss::processFocus(const uint32_t frame, const double measure,
			    const int32_t lensCode, const double lensAge)
{
	if (bafMeasures()) {
		focusLens_[frame] = FocusLens{ lensCode, lensAge };
		processBafFocus(frame);
		return;
	}
	/* The pipeline does not know yet that it has to measure. */
	if (std::isnan(measure))
		return;

	if (Trace::Row *row = trace_.row(frame)) {
		row->values[Trace::Contrast] = measure;
		row->values[Trace::Lens] = lensCode;
	}
	if (stockAf_)
		stockAf_->amplitude(std::nullopt);
	af_->process(frame, measure, lensCode, lensAge);
	updateFocus();
}

void IPACamss::processBafFocus(uint32_t frame)
{
	auto lens = focusLens_.find(frame);
	auto value = bafFocus_.find(frame);
	if (lens == focusLens_.end() || value == bafFocus_.end()) {
		/* Drop the oldest unmatched samples, e.g. of a failed buffer. */
		while (focusLens_.size() > kFocusJoinFrames)
			focusLens_.erase(focusLens_.begin());
		while (bafFocus_.size() > kFocusJoinFrames)
			bafFocus_.erase(bafFocus_.begin());
		return;
	}

	LOG(IPACamss, Debug)
		<< "BF focus value of frame " << frame << ": " << value->second.value
		<< ", setup " << (value->second.tag >> kBafSetupShift)
		<< " at lens code " << lens->second.code << ", age "
		<< lens->second.age;
	if (Trace::Row *row = trace_.row(frame)) {
		row->values[Trace::Contrast] = value->second.value;
		row->values[Trace::Lens] = lens->second.code;
	}
	if (stockAf_)
		stockAf_->amplitude(value->second.sums,
				    bafSwitched() ? std::optional<unsigned int>(value->second.tag >> kBafSetupShift)
						  : std::nullopt);
	af_->process(frame, value->second.value, lens->second.code, lens->second.age);
	/* Older unmatched samples can no longer be used in order. */
	focusLens_.erase(focusLens_.begin(), std::next(lens));
	bafFocus_.erase(bafFocus_.begin(), std::next(value));
	updateFocus();
}

/* The BF setup for the search and the window of the stock core, else the fixed one */
const std::optional<libcamera::camss::BafParams> &IPACamss::bafWanted()
{
	if (!bafSwitched())
		return baf_;
	if (bafSetup_ == stockAf_->setup())
		return bafNow_;

	bafSetup_ = stockAf_->setup();
	if (!bafNow_)
		bafNow_ = baf_;
	if (bafWindow_) {
		const auto roi = bafRoi(stockAf_->window(), sensorSize_);
		bafFits_ = roi.has_value();
		if (roi) {
			bafNow_->left = roi->x;
			bafNow_->top = roi->y;
			bafNow_->width = roi->width;
			bafNow_->height = roi->height;
		}
	}
	bafFilters(bafSets_, stockAf_->precise(), bafWindow_ ? stockAf_->windowType() : kBafType,
		   &*bafNow_);
	bafNow_->frameTag = kBafTag | uint64_t{ *bafSetup_ } << kBafSetupShift;
	return bafNow_;
}

/* Whether the BF statistics measure in the focus window. If not, the pipeline does. */
bool IPACamss::bafMeasures()
{
	if (!baf_ || !bafWindow_)
		return baf_ && af_->region().window().isNull();
	/* A driver that stopped to take setups measures who knows where. */
	if (bafTag_.lost)
		return false;
	bafWanted();
	return bafFits_;
}

/*
 * Measure phase in the selected window (the centre ninth by default)
 * with the Google PD core port, and convert it to
 * defocus with the module's DCC.
 */
void IPACamss::processPd(const uint32_t frame, const uint32_t bufferId,
			 const uint32_t bytesused, const uint32_t stride, const int32_t lensCode,
			 const double lensAge)
{
	auto it = buffers_.find(bufferId);
	/* The core needs the lens position (-1 before the first statistics frame). */
	const auto layout = google::pdafLayout(sensorSize_.width, sensorSize_.height);
	std::optional<float> fraction;
	if (pdafCalibration_)
		fraction = google::pdafLensFraction(lensCode, *pdafCalibration_);
	if (it != buffers_.end() && pdafCore_ && fraction && layout) {
		/* The payload only, not the bytes of an earlier frame after it */
		Span<uint8_t> plane = it->second.planes()[0];
		plane = plane.first(std::min<size_t>(bytesused, plane.size()));
		const google::PdafCalibration &calibration = *pdafCalibration_;
		Rectangle region = stockAf_ ? stockAf_->window()
					    : af_->region().mapped(sensorSize_);
		google::PdafRoi roi{ 1 / 3.0f, 1 / 3.0f, 2 / 3.0f, 2 / 3.0f };
		if (!region.isNull()) {
			float w = sensorSize_.width;
			float h = sensorSize_.height;
			roi = { region.x / w, region.y / h,
				(region.x + region.width) / w, (region.y + region.height) / h };
		}
		roi = google::pdafWindow(roi, *layout);
		roi.mask = frameLengthLimits_.first * lineDuration_ > 1.0s / 31;
		auto windows = google::pdafProcess(plane.data(), plane.size(), stride,
						   *layout, roi, 1,
						   *fraction, *pdafCore_);

		/* A new AF scan counts afresh */
		if (af_->scans() != pdafScans_) {
			pdafConfidence_.reset();
			pdafScans_ = af_->scans();
		}

		PdafResult result{ frame, lensCode, lensAge, {}, {}, false };
		if (windows) {
			const google::PdafWindow &window = windows->front();
			result.window = window;
			result.defocus = calibration.defocus(window.phase, window.x,
							     window.y, *layout);

			/* The stock thresholds at the analogue gain (INFERRED unit) */
			const auto [low, high] = google::pdafThresholds(pdafConf_, gain_);
			result.confident = pdafConfidence_.update(
				static_cast<int32_t>(window.confidence * 1000.0f), low, high);
		} else {
			pdafConfidence_.reset();
		}
		pdaf_ = result;
		if (Trace::Row *row = windows ? trace_.row(frame) : nullptr) {
			row->values[Trace::Phase] = result.window->phase;
			row->values[Trace::PhaseConfidence] = result.window->confidence;
		}

		LOG(IPACamssPdaf, Debug)
			<< "frame " << frame << " lens " << lensCode << " age " << lensAge
			<< " phase "
			<< (result.window ? std::to_string(result.window->phase) : "none")
			<< " confidence "
			<< (result.window ? std::to_string(result.window->confidence) : "0")
			<< (result.confident ? " (confident)" : "")
			<< " defocus "
			<< (result.defocus ? std::to_string(*result.defocus) : "none");

		/*
		 * Outside the calibrated travel even a saturated phase response
		 * can score as confident. Keep sweeping until inside that span.
		 */
		if (stockAf_) {
			stockAf_->phase(frame, result.defocus,
					windows ? static_cast<int32_t>(windows->front().confidence * 1000.0f)
						: 0);
			updateFocus();
		} else if (result.defocus && result.confident &&
		    lensAge >= af_->settleFrames() && *fraction >= 0 && *fraction <= 1) {
			af_->pdafEstimate(frame, google::pdafLensTarget(lensCode, *result.defocus, 1.0f));
			updateFocus();
		}
	}

	pdProcessed.emit(bufferId);
}

/*
 * Log the settings a frame was taken with, and the state the algorithms are in
 * when its statistics arrive. The digital and colour gains are the current
 * ones, which reach the frames a few later.
 */
void IPACamss::traceFrame(uint32_t frame, uint64_t timestamp, const ControlList &sensorControls)
{
	Trace::Row *row = trace_.row(frame);
	if (!row)
		return;

	row->timestamp = timestamp;
	if (sensorControls.contains(V4L2_CID_EXPOSURE))
		row->values[Trace::Exposure] =
			sensorControls.get(V4L2_CID_EXPOSURE).get<int32_t>() * lineDuration_.get<std::micro>();
	if (sensorControls.contains(V4L2_CID_ANALOGUE_GAIN))
		row->values[Trace::AnalogueGain] =
			camHelper_->gain(sensorControls.get(V4L2_CID_ANALOGUE_GAIN).get<int32_t>());
	row->values[Trace::DigitalGain] = digitalGain_;
	if (const auto &gains = awbAuto_ ? awbGains_ : manualGains_; gains) {
		row->values[Trace::RedGain] = gains->r() / gains->g();
		row->values[Trace::BlueGain] = gains->b() / gains->g();
	}
	if (ccmTemperature_)
		row->values[Trace::Temperature] = ccmTemperature_;
	if (af_->enabled()) {
		row->values[Trace::AfState] = af_->state();
		row->values[Trace::AfMode] = af_->mode();
		row->reason = af_->reason();
	}
}

/* Send the autofocus state and lens target when they changed. */
void IPACamss::updateFocus()
{
	if (!af_->enabled())
		return;

	traceFocus();
	/* A tap is measured in the stock window around it, not in the app's. */
	const Rectangle window = stockAf_ && !af_->region().window().isNull() ? stockAf_->window()
									  : Rectangle{};
	const bool measured = bafMeasures();
	std::tuple<int32_t, int32_t, Rectangle, bool> focus{ af_->state(),
							     af_->target().value_or(-1),
							     window, measured };
	if (focus == focus_)
		return;

	focus_ = focus;
	focusUpdated.emit(af_->state(), af_->target().value_or(-1),
			  af_->lensPosition().value_or(NAN), window, measured);
}

/* Log what the stock core made of the frame it ran on; none for a skipped one. */
void IPACamss::traceFocus()
{
	const auto frame = stockAf_ ? stockAf_->frame() : std::nullopt;
	Trace::Row *row = frame ? trace_.row(*frame) : nullptr;
	if (!row)
		return;

	row->values[Trace::AfState] = af_->state();
	row->values[Trace::CoreState] = stockAf_->core().state;
	row->values[Trace::PhaseTarget] = stockAf_->phaseTarget();
	row->values[Trace::CoreConfidence] = stockAf_->core().confidence;
	row->focus = { stockAf_->core().contrast, stockAf_->core().light, stockAf_->core().luma,
		       stockAf_->core().raw };
	row->reason = af_->reason();
}

/*
 * Load the Google algorithms the tuning names. Their tables are private
 * and installed separately: without them the IPA keeps the libipa ones.
 */
void IPACamss::initGoogle(const ValueNode &tuning, const std::string &tuningFile)
{
	auto load = [&](const char *algorithm) -> std::optional<google::TableFile> {
		std::optional<std::string> name =
			algorithmTuning(tuning, algorithm)["tables"].get<std::string>();
		if (!name)
			return std::nullopt;

		std::string path = name->front() == '/' ? *name
							: utils::dirname(tuningFile) + "/" + *name;
		google::TableFile tables;
		if (!tables.load(path)) {
			LOG(IPACamss, Warning)
				<< "No Google 3A tables at " << path << " for " << algorithm;
			return std::nullopt;
		}
		LOG(IPACamss, Info) << algorithm << " with the tables of " << path;
		return tables;
	};

	std::optional<google::TableFile> tables = load("GoogleAwb");
	if (tables) {
		googleAwb_.emplace();
		if (!googleAwb_->init(*tables)) {
			LOG(IPACamss, Warning) << "Invalid Google AWB tables, using grey world";
			googleAwb_.reset();
		} else if (!googleAwb_->hasVideoTuning()) {
			LOG(IPACamss, Warning)
				<< "No valid awb.video in the Google 3A tables: video uses the photo white balance."
				<< " Make them again with gen-private-google-3a.py";
		}
	}

	/* The AE table depends on the sensor mode, chosen in configure(). */
	googleTables_ = load("GoogleAgc");
	/* gATM follows the AE, with its tables from the same file or another */
	gatmTables_ = load("GoogleGatm");
	const char *hdr = utils::secure_getenv("LIBCAMERA_CAMSS_HDR_PREVIEW");
	hdrPreview_ = hdr && !strcmp(hdr, "1");
	if (hdrPreview_)
		LOG(IPACamss, Info) << "HDR+ preview: capture exposure and gATM LTM gains";
	gatmDrcShare_ = std::clamp(algorithmTuning(tuning, "GoogleGatm")["drcShare"]
					   .get<double>().value_or(0.0),
				   0.0, 1.0);

	tables = load("GooglePdaf");
	if (tables) {
		std::vector<uint8_t> eeprom;
		google::PdafCalibration calibration;
		if (tables->get("pdaf.eeprom", google::TableFile::Uint8,
				google::kPdafEepromSize, &eeprom) &&
		    calibration.parse(eeprom))
			pdafCalibration_ = std::move(calibration);
		else
			LOG(IPACamss, Warning) << "Invalid PDAF calibration, no defocus";

		std::vector<float> core;
		if (tables->get("pdaf.core", google::TableFile::Float32, 6, &core) &&
		    tables->get("pdaf.conf", google::TableFile::Float32, 15, &pdafConf_) &&
		    google::pdafTuningValid({ core[0], core[1], core[2], core[3], core[4], core[5] },
					    pdafConf_))
			pdafCore_ = google::PdafCoreTuning{ core[0], core[1], core[2],
							    core[3], core[4], core[5] };
		else
			LOG(IPACamss, Warning) << "No PD core tuning, PDAF off";

		std::vector<uint8_t> photo, video;
		std::vector<float> module;
		auto stock = std::make_unique<StockAf>();
		if (pdafCalibration_ &&
		    tables->get("af.photo", google::TableFile::Uint8,
				google::AfTuning::kSize, &photo) &&
		    tables->get("af.video", google::TableFile::Uint8,
				google::AfTuning::kSize, &video) &&
		    tables->get("af.module", google::TableFile::Float32, 4, &module) &&
		    stock->init(photo, video, { module[0], module[1], module[2], module[3] },
				pdafCalibration_->macroDac, pdafCalibration_->infinityDac) &&
		    !stock->parseTuningData(algorithmTuning(tuning, "Af"))) {
			stock_ = std::move(stock);
		} else {
			LOG(IPACamss, Warning)
				<< "No valid stock focus tuning (af.photo, af.video, af.module) in the"
				<< " Google 3A tables: using the generic autofocus."
				<< " Make them again with gen-private-google-3a.py";
		}
	}

	/* The stock wrapper takes the front block for sensor 1, else the rear one. */
	tables = load("GoogleDysco");
	const char *dysco = googleSensorId(sensorModel_) == 1 ? "dysco.p1" : "dysco.p0";
	if (tables && !tables->get(dysco, google::TableFile::Uint8,
				   google::kDyscoParamsSize, &dyscoParams_))
		LOG(IPACamss, Warning) << "Invalid Google DysCo tables";
}

/*
 * Run the gATM on the statistics of a frame and the AE result for it. The
 * histogram is rebinned to the black-subtracted 10 bit range the stock
 * statistics have. The digital gain the AE asked for is applied by the IFE
 * after the histogram, which is what the stock fast AE gain and IFE gain are:
 * it moves the histogram up before the curve is made. The 65 point curve
 * becomes the GTM table of the next parameters; with the HDR+ preview the LTM
 * gains go to the pipeline's IPE LTM stage in the metadata.
 */
void IPACamss::updateGatm(const Statistics &stats, const google::AeResult &ae,
			  ControlList *metadata)
{
	const size_t bins = stats.histogram.size();
	const double range = levels_.white - levels_.black;
	if (bins != google::GoogleGatm::kBins || !(range > 0))
		return;

	std::array<uint32_t, google::GoogleGatm::kBins> histogram{};
	uint64_t total = 0;
	for (size_t i = 0; i < bins; i++) {
		const double v = std::clamp((i * (16384.0 / bins) - levels_.black) * 1023.0 / range,
					    0.0, 1023.0);
		histogram[static_cast<unsigned int>(v)] += stats.histogram[i];
		total += stats.histogram[i];
	}

	/*
	 * The low, mid and high TES of the AE: DRC gain mid/low, dark gain
	 * high/mid, as the stock exposure blocks give them
	 */
	google::GatmInput input;
	input.histogram = histogram.data();
	input.numPixels = std::min<uint64_t>(total, UINT32_MAX);
	input.drcGain = ae.tes[1] > 0 ? std::pow(ae.tes[0] / ae.tes[1], gatmDrcShare_) : 1.0;
	input.drcGainDark = ae.tes[0] > 0 ? std::pow(ae.tes[3] / ae.tes[0], gatmDrcShare_) : 1.0;
	/*
	 * The DRC gain sunfish-shot renders the merged photo with
	 * (GcamDrcGain, same bounds), and the full dark ratio.
	 */
	if (hdrPreview_) {
		input.drcGain = std::clamp(ae.gcam.drcGain, 1.0, 8.0);
		input.drcGainDark = ae.tes[0] > 0 ? std::max(ae.tes[3] / ae.tes[0], 1.0) : 1.0;
	}
	/* With a demux block the histogram has the digital gain already. */
	input.fastAeGain = input.ispGain = tuning_.params.demux ? 1.0 : digitalGain_;
	input.bv = ae.bv;

	/*
	 * Diagnostic hardware qualification only. Replace the two DRC inputs with
	 * a bounded stock-valid pair, never the table, serial, bank or frame event.
	 * Example: LIBCAMERA_CAMSS_GATM_AE_INJECT=2,4,8 alternates every 8 frames.
	 */
	const char *injection = utils::secure_getenv("LIBCAMERA_CAMSS_GATM_AE_INJECT");
	if (injection) {
		float first, second;
		unsigned int period;
		if (std::sscanf(injection, "%f,%f,%u", &first, &second, &period) == 3 &&
		    std::isfinite(first) && std::isfinite(second) &&
		    first >= 1.0f && first <= 8.0f && second >= 1.0f && second <= 8.0f &&
		    period && period <= 120) {
			const float drc = (gatmInjectionFrame_ / period) & 1 ? second : first;
			input.drcGain = input.drcGainDark = drc;
			if (!gatmInjectionFrame_)
				LOG(IPACamss, Warning)
					<< "gATM controlled AE injection is active (diagnostic only)";
			gatmInjectionFrame_++;
		}
	}

	const int ret = googleGatm_->process(input);
	if (ret) {
		LOG(IPACamss, Debug) << "gATM rejected the frame: " << ret;
		return;
	}
	const google::GatmOutput &output = googleGatm_->output();
	if (!output.enable)
		return;

	gatmOutput_ = output;
	if (hdrPreview_) {
		metadata->set(controls::debug::GcamLtmGain,
			      Span<const float, 65>(gatmOutput_.ltm));
		metadata->set(controls::debug::GcamLtmDarkGain, input.drcGainDark);
	}
	const google::GtmTable table = googleGatm_->table();
	libcamera::camss::GtmParams params;
	params.base = table.base;
	params.slope = table.slope;
	gtm_ = params;

	LOG(IPACamss, Debug)
		<< "gATM drc " << input.drcGain << " dark " << input.drcGainDark
		<< " bv " << input.bv << " gain at 1/4 " << output.gtm[16] / 4096.0
		<< " ltm max " << output.yRatioMax << " gain "
		<< *std::max_element(output.ltm.begin(), output.ltm.end());
}

std::vector<std::array<float, 4>> IPACamss::faceRects(const std::optional<Rectangle> &seen) const
{
	std::vector<std::array<float, 4>> rects;
	for (const Rectangle &face : faces_) {
		const Rectangle r = seen ? face.boundedTo(*seen) : face;
		rects.push_back({ static_cast<float>(r.x), static_cast<float>(r.y),
				  static_cast<float>(r.width), static_cast<float>(r.height) });
	}
	return rects;
}

/*
 * Estimate the white balance, CCT and CCM with the Google AWB. The gains
 * replace the applied ones after a change beyond the deadband, as grey world.
 */
void IPACamss::updateGoogleAwb(const BgGrid &grid, utils::Duration exposureTime,
			       double gain)
{
	if (!grid.columns() || grid.size() % grid.columns())
		return;

	google::AwbStats awbStats{ grid.data().data(), grid.columns(),
				   grid.size() / grid.columns(), levels_.black,
				   levels_.white, exposureTime.get<std::ratio<1>>(),
				   gain, bv_ };
	awbStats.luxIndex = lux_;
	awbStats.video = video_;
	/* Only with a mesh that does not follow the result, see hasTorchLsc() */
	awbStats.torch = torch_ && tuning_.hasTorchLsc();
	if (faceAe_)
		awbStats.faces = google::awbFaces(faceRects(),
						  { static_cast<float>(faceCrop_.x),
						    static_cast<float>(faceCrop_.y),
						    static_cast<float>(faceCrop_.width),
						    static_cast<float>(faceCrop_.height) });
	std::optional<google::AwbResult> result = googleAwb_->process(awbStats);
	if (!result)
		return;

	googleAwbResult_ = result;
	RGB<double> target = RGB<double>({ result->gains[0], result->gains[1],
					   result->gains[2] })
				     .clamp(kMinColourGain, kMaxColourGain);
	if (awbGains_) {
		RGB<double> change = target / *awbGains_ - 1.0;
		if (std::abs(change.r()) <= kAwbDeadband &&
		    std::abs(change.g()) <= kAwbDeadband &&
		    std::abs(change.b()) <= kAwbDeadband)
			return;
	}
	awbGains_ = target;

	LOG(IPACamss, Debug)
		<< "Google AWB gains " << target.r() << "," << target.g() << ","
		<< target.b() << " CCT " << result->cct << " BV " << result->bv
		<< " lux index " << result->luxIndex << " FFCC trust " << result->trust;
}

void IPACamss::updateAwb(const RGB<double> &means)
{
	AwbResult result = awb_.calculateAwb(AwbMeans(means), 0);
	RGB<double> target = result.gains.clamp(kMinColourGain, kMaxColourGain);

	if (!awbFiltered_) {
		awbFiltered_ = target;
		awbGains_ = target;
		return;
	}

	*awbFiltered_ = target * kAwbSpeed + *awbFiltered_ * (1.0 - kAwbSpeed);

	RGB<double> change = *awbFiltered_ / *awbGains_ - 1.0;
	if (std::abs(change.r()) > kAwbDeadband || std::abs(change.b()) > kAwbDeadband)
		awbGains_ = awbFiltered_;
}

void IPACamss::processStats(const uint32_t frame, const uint32_t bufferId,
			    const uint32_t bytesused,
			    const ControlList &sensorControls,
			    const uint64_t timestamp,
			    const double digitalGain, const float gyro,
			    const float gravityZ)
{
	/*
	 * The digital gain is in the demux, before all statistics: they are
	 * those of an exposure with the total gain, but for highlights clipped.
	 */
	const double digital = tuning_.params.demux ? digitalGain : 1.0;
	if (trace_.enabled()) {
		traceFrame(frame, timestamp, sensorControls);
		if (Trace::Row *row = trace_.row(frame)) {
			if (!std::isnan(gyro))
				row->values[Trace::Gyro] = gyro;
			if (!std::isnan(gravityZ))
				row->gravityZ = gravityZ;
		}
	}
	if (af_->expire())
		updateFocus();

	auto it = buffers_.find(bufferId);
	Statistics stats;

	/*
	 * The faces the AE metered on this frame, in pixel array
	 * coordinates: those it kept (the first ten, cut to the crop), when
	 * they weighed in; none when the Google AE did not run.
	 */
	std::vector<Rectangle> metered;
	ControlList metadata(controls::controls);
	auto done = [&]() {
		if (faceAe_)
			metadata.set(controls::draft::FaceDetectFaceRectangles,
				     Span<const Rectangle>(metered));
		if (stockAf_)
			metadata.set(controls::debug::AfSceneChanges, stockAf_->sceneChanges());
		if (!metadata.empty())
			metadataReady.emit(frame, metadata);
		statsProcessed.emit(bufferId);
	};

	/* Parse the dequeued payload only, not stale bytes after it. */
	if (it == buffers_.end() || bytesused > it->second.planes()[0].size() ||
	    parseStatistics(it->second.planes()[0].first(bytesused), &stats)) {
		LOG(IPACamss, Warning) << "Invalid statistics for frame " << frame;
		done();
		return;
	}

	const bool sensorKnown = sensorControls.contains(V4L2_CID_EXPOSURE) &&
				 sensorControls.contains(V4L2_CID_ANALOGUE_GAIN);
	if (googleAe_ && exposureAuto_ && gainAuto_ && stats.grid &&
	    stats.grid->columns() && !(stats.grid->size() % stats.grid->columns()) &&
	    !stats.histogram.empty() && sensorKnown) {
		utils::Duration exposureTime =
			sensorControls.get(V4L2_CID_EXPOSURE).get<int32_t>() * lineDuration_;
		double gain = camHelper_->gain(
			sensorControls.get(V4L2_CID_ANALOGUE_GAIN).get<int32_t>());

		/*
		 * The grid is in 14-bit levels, the histogram has RAW10 bins.
		 */
		const unsigned int cols = stats.grid->columns(), rows = stats.grid->size() / cols;
		std::array<float, 4> crop{ static_cast<float>(faceCrop_.x),
					   static_cast<float>(faceCrop_.y),
					   static_cast<float>(faceCrop_.width),
					   static_cast<float>(faceCrop_.height) };
		/*
		 * The histogram itself tells which area it counted, so the grid and
		 * the faces always are of the same one, also while the zoom moves.
		 * Non-stock: the hardware grid is that of the white balance, which
		 * stays on the whole picture, so it is cut here; stock has a second.
		 */
		std::vector<uint8_t> cut;
		std::optional<Rectangle> visible;
		const std::array<int, 4> seen =
			google::countedArea(sensorSize_.width, sensorSize_.height,
					    std::accumulate(stats.histogram.begin(),
							    stats.histogram.end(), uint64_t{ 0 }));
		if (liveHistogram_)
			LOG(IPACamss, Debug) << "Metering " << seen[2] << "x" << seen[3]
					     << " of frame " << frame;
		if (liveHistogram_ && seen[2] < static_cast<int>(sensorSize_.width)) {
			const Rectangle &first = stats.grid->first();
			cut = google::cutGrid(stats.grid->data().data(), cols, rows,
					      { first.x, first.y, static_cast<int>(first.width),
						static_cast<int>(first.height) },
					      google::stockWindow(seen, cols, rows));
			const float sx = crop[2] / sensorSize_.width, sy = crop[3] / sensorSize_.height;
			crop = { crop[0] + seen[0] * sx, crop[1] + seen[1] * sy, seen[2] * sx, seen[3] * sy };
			/* Stock looks for faces in the picture that shows, so it has none beside it. */
			visible = Rectangle(crop[0], crop[1], crop[2], crop[3]);
		}
		google::AeStats aeStats{ cut.empty() ? stats.grid->data().data() : cut.data(), cols, rows,
					 levels_.black, levels_.white,
					 { stats.histogram.begin(), stats.histogram.end() },
					 exposureTime.get<std::ratio<1>>(), gain * digital,
					 16384.0 / stats.histogram.size() };
		aeStats.timestamp = timestamp / 1e6;
		const auto &gains = awbAuto_ ? awbGains_ : manualGains_;
		if (gains && ccm_) {
			aeStats.colour.wb[0] = gains->r();
			aeStats.colour.wb[1] = gains->g();
			aeStats.colour.wb[2] = gains->b();
			std::copy(ccm_->data().begin(), ccm_->data().end(), aeStats.colour.ccm);
		}
		std::vector<google::AeRoi> rois;
		if (faceAe_) {
			rois = google::faceRois(faceRects(visible), crop);
			googleAe_->setFaces(rois);
		}
		/*
		 * Nonzero GABC compensation locks each loop to its last
		 * unadjusted baseline. Meter the scene before engaging it,
		 * even if a recording or a still starts with EV already set.
		 */
		if (evRequested_ == 0 || evApplied_ != 0 ||
		    (baselineFrames_ >= 12 && (aeConverged_ || baselineFrames_ >= 32)))
			evApplied_ = evRequested_;
		googleAe_->setEv(evApplied_);
		google::AeAuxInputs aux;
		/*
		 * As of the last frame the autofocus ran on: it has yet to see this
		 * one. In a fine search it runs every few frames. One that waits for a
		 * lens that does not answer must not hold the exposure.
		 */
		aux.fineSearch = stockAf_ && stockAf_->core().state == google::AfCore::Fine &&
				 stockAf_->frame() && frame - *stockAf_->frame() <= 10;
		aux.gyro = std::isnan(gyro) ? 0 : gyro;
		if (stockAf_ && stockAf_->luma())
			std::tie(aux.afLuma, aux.afTes) = *stockAf_->luma();
		/*
		 * The motion rule belongs to the Gcam AE, which stock runs in
		 * its photo sessions only. A scan the client started is
		 * Android's active one, a lens position it set a lock. Stock
		 * does not wait for a camera without a lens, state -1 there.
		 */
		if (!video_) {
			aux.afState = !af_->enabled() || af_->mode() == controls::AfModeManual ? 4
				    : af_->state() == controls::AfStateScanning &&
				      af_->mode() != controls::AfModeContinuous ? 3 : af_->state();
			/*
			 * Stock weights the motion to the metering area of a tap. Here
			 * that is the focus window, which with faces may be one of them.
			 */
			const Rectangle window = af_->region().window();
			if (!window.isNull() && rois.empty()) {
				const float x = (window.x - crop[0]) / crop[2], y = (window.y - crop[1]) / crop[3];
				aux.tap = { x, x + window.width / crop[2], y, y + window.height / crop[3] };
				if (!cut.empty())
					for (float &edge : aux.tap)
						edge = std::clamp(edge, 0.0f, 1.0f);
			}
		}
		googleAe_->setAuxInputs(aux);
		google::AeResult result = googleAe_->process(aeStats);
		if (result.roiWeight > 0)
			for (const google::AeRoi &roi : rois)
				metered.emplace_back(std::lround(crop[0] + roi.x * crop[2]),
						     std::lround(crop[1] + roi.y * crop[3]),
						     std::lround(roi.width * crop[2]),
						     std::lround(roi.height * crop[3]));
		if (result.exposureTime > 0) {
			aeRan_ = true;
			if (evApplied_ == 0 && baselineFrames_ < 32)
				++baselineFrames_;
			metadata.set(controls::ExposureValue, evApplied_);
			/* Guidance from this grid, before queuing the next exposure. */
			const auto &gcam = result.gcam;
			if (gcam.shortTet > 0 && gcam.longTet >= gcam.shortTet &&
			    gcam.drcGain > 0 && result.tes[2] > 0 && gcam.cappedShortTet > 0) {
				/* Of the RAW frame, which has no digital gain */
				metadata.set(controls::debug::GcamFrameTet,
					     static_cast<float>(aeStats.exposureTime * 1000 * gain));
				metadata.set(controls::debug::GcamShortTet, static_cast<float>(gcam.shortTet));
				metadata.set(controls::debug::GcamLongTet, static_cast<float>(gcam.longTet));
				if (gcam.pureFraction >= 0 && gcam.pureFraction <= 1 && gcam.clampedLong > 0) {
					metadata.set(controls::debug::GcamPureFraction, static_cast<float>(gcam.pureFraction));
					metadata.set(controls::debug::GcamClampedLongTet, static_cast<float>(gcam.clampedLong));
					if (std::isfinite(gcam.targetLong) && gcam.targetLong > 0)
						metadata.set(controls::debug::GcamTargetLong, static_cast<float>(gcam.targetLong));
				}
				metadata.set(controls::debug::GcamDrcGain, static_cast<float>(gcam.drcGain));
				metadata.set(controls::debug::GcamCaptureTet, static_cast<float>(result.tes[2]));
				metadata.set(controls::debug::GcamCaptureTime,
					     static_cast<float>(result.captureTime * 1000));
				metadata.set(controls::debug::GcamSceneBrightness,
					     static_cast<float>(gcam.sceneBrightness));
				metadata.set(controls::debug::GcamCappedShortTet,
					     static_cast<float>(gcam.cappedShortTet));
			}
			/*
			 * The HDR+ preview runs the sensor at the capture
			 * exposure, as stock does with Gcam (the AE scales the
			 * statistics back to the mid loop), and leaves the DRC
			 * gain to the tone mapping.
			 */
			if (hdrPreview_ && googleGatm_ && result.tes[2] > 0) {
				setGoogleExposure(result.captureTime, result.captureGain);
			} else if (liveTone_ && result.tes[2] > 0 && gcam.shortTet > 0) {
				/*
				 * The frame of a photo, as bright as the photo
				 * makes it before its tone mapping.
				 */
				setGoogleExposure(result.captureTime, result.captureGain,
						  gcam.shortTet / 1000);
			} else if (shotExposure_ && result.tes[2] > 0 &&
				   result.captureTime * result.captureGain <
					   result.exposureTime * result.gain) {
				setGoogleExposure(result.captureTime, result.captureGain,
						  result.exposureTime * result.gain);
			} else {
				setGoogleExposure(result.exposureTime, result.gain);
			}
			if (Trace::Row *row = trace_.row(frame)) {
				row->values[Trace::Luma] = result.luma;
				row->values[Trace::Target] = result.target;
			}
			aeConverged_ = result.converged;
			aeError_ = result.luma > 0 && result.target > 0
					   ? std::log2(result.target / result.luma)
					   : INFINITY;
			bv_ = result.bv;
			lux_ = result.luxIndex;
			if (googleGatm_ && !liveTone_)
				updateGatm(stats, result, &metadata);
		}

		LOG(IPACamss, Debug)
			<< "Frame " << frame << ": " << exposureTime << " x" << gain
			<< " luma " << result.luma << " target " << result.target
			<< " bv " << result.bv << " -> " << exposureTime_ << " x" << gain_
			<< " digital " << digitalGain_ << " tes " << result.tes[0] << " "
			<< result.tes[1] << " drc " << result.drcGain
			<< " ev " << evApplied_ << " face " << result.roiLuma << " w " << result.roiWeight
			<< " gcam short " << result.gcam.shortTet << " long " << result.gcam.longTet
			<< " drc " << result.gcam.drcGain
			<< " motion " << result.motion << " shot " << result.captureTime * 1000
			<< " ms x" << result.captureGain;

		queueSensorControls();
	} else if ((exposureAuto_ || gainAuto_) && !stats.histogram.empty() && sensorKnown) {
		/* Evaluate the frame with the exposure in effect for it. */
		utils::Duration exposureTime =
			sensorControls.get(V4L2_CID_EXPOSURE).get<int32_t>() * lineDuration_;
		double gain = camHelper_->gain(
			sensorControls.get(V4L2_CID_ANALOGUE_GAIN).get<int32_t>());

		agc_.setLimits(exposureAuto_ ? minExposureTime_ : exposureTime_,
			       exposureAuto_ ? maxExposureTime_ : exposureTime_,
			       gainAuto_ ? minGain_ : gain_,
			       gainAuto_ ? maxGain_ : gain_, {});

		auto result = agc_.process(stats.histogram, exposureTime, gain);
		if (result) {
			exposureTime_ = result->first;
			gain_ = result->second;
			/* For the focus, which waits for the exposure: how far this one goes */
			aeConverged_ = false;
			aeError_ = std::log2(exposureTime_ * gain_ / (exposureTime * gain));
		}

		LOG(IPACamss, Debug)
			<< "Frame " << frame << ": " << exposureTime << " x" << gain
			<< " -> " << exposureTime_ << " x" << gain_;

		queueSensorControls();
	}

	LOG(IPACamss, Debug) << "AWB consumer frame " << frame
		<< " auto=" << awbAuto_ << " grid=" << stats.grid.has_value();
	if (awbAuto_ && stats.grid && googleAwb_) {
		if (sensorControls.contains(V4L2_CID_EXPOSURE) &&
		    sensorControls.contains(V4L2_CID_ANALOGUE_GAIN))
			updateGoogleAwb(*stats.grid,
					sensorControls.get(V4L2_CID_EXPOSURE).get<int32_t>() * lineDuration_,
					camHelper_->gain(sensorControls.get(V4L2_CID_ANALOGUE_GAIN).get<int32_t>()) *
						digital);
	} else if (awbAuto_ && stats.grid) {
		std::optional<RGB<double>> means = greyWorldMeans(*stats.grid, levels_);
		LOG(IPACamss, Debug) << "AWB means frame " << frame << " usable=" << means.has_value();
		if (means) {
			const bool beforeKnown = awbGains_.has_value();
			const RGB<double> before = awbGains_.value_or(RGB<double>(1.0));
			updateAwb(*means);
			LOG(IPACamss, Debug) << "AWB update frame " << frame
				<< " means=" << means->r() << "," << means->g() << "," << means->b()
				<< " before_known=" << beforeKnown << " before=" << before.r() << "," << before.b()
				<< " after=" << awbGains_->r() << "," << awbGains_->b();
		}
	}

	if (dysco_ && stats.tintless)
		updateTintless(*stats.tintless);

	if (stockAf_ && sensorKnown && stats.grid) {
		StockAf::Scene scene;
		scene.exposure = sensorControls.get(V4L2_CID_EXPOSURE).get<int32_t>() *
				 lineDuration_.get<std::milli>();
		scene.gain = camHelper_->gain(sensorControls.get(V4L2_CID_ANALOGUE_GAIN).get<int32_t>()) *
			     digital;
		scene.light = googleAwbResult_ ? googleAwbResult_->luxIndex : 0;
		scene.bv = bv_.value_or(0);
		scene.settled = aeConverged_ || !(exposureAuto_ || gainAuto_);
		scene.error = aeError_;
		scene.gyro = gyro;
		scene.gravityZ = gravityZ;
		stockAf_->picture(frame, timestamp, *stats.grid, levels_, scene);
	} else if (af_->enabled() && sensorKnown && !stats.histogram.empty()) {
		/* Its scale does not matter: the AF looks for changes only. */
		uint64_t sum = 0, count = 0;
		for (size_t i = 0; i < stats.histogram.size(); i++) {
			sum += i * uint64_t{ stats.histogram[i] };
			count += stats.histogram[i];
		}
		af_->brightness(sensorControls.get(V4L2_CID_EXPOSURE).get<int32_t>() *
				       camHelper_->gain(sensorControls.get(V4L2_CID_ANALOGUE_GAIN).get<int32_t>()) *
				       digital,
			       static_cast<double>(sum) / std::max<uint64_t>(count, 1));
	}

	if (bafMeasures() && stats.focusValue) {
		if (bafSwitched()) {
			bafTag_.measured(stats.focusTag, bafWanted()->frameTag);
			if (bafTag_.lost) {
				LOG(IPACamss, Warning) << "The BF setup does not change, "
						       << (bafWindow_ ? "not used" : "one for all scans");
				/* The pipeline may have to measure from now on. */
				updateFocus();
			}
		}
		/* A setup nobody asked for says nothing about the focus. */
		if (bafMeasures() &&
		    (!bafSwitched() || (stats.focusTag & ((1u << kBafSetupShift) - 1)) == kBafTag)) {
			bafFocus_[frame] = { *stats.focusValue, stats.focusSums, stats.focusTag };
			processBafFocus(frame);
		}
	}

	done();
}

/*
 * Keep the tintless grid of a frame for the next mesh. The grid has the levels
 * before the lens shading, whatever mesh the frame had.
 */
void IPACamss::updateTintless(const BgGrid &grid)
{
	if (grid.size() != google::kDyscoRows * google::kDyscoCols)
		return;

	/* The grid is in R, B, Gr, Gb order, DysCo wants R, Gr, Gb, B. */
	auto &cells = dyscoCells_.emplace();
	for (unsigned int i = 0; i < cells.size(); i++) {
		BgGrid::Region r = grid.region(i);
		static constexpr unsigned int kOrder[4] = { 0, 2, 3, 1 };
		for (unsigned int c = 0; c < 4; c++) {
			/* Stock works on black subtracted levels. */
			double black = levels_.black * r.count[kOrder[c]];
			cells[i].sum[c] = std::max(r.sum[kOrder[c]] - black, 0.0);
			cells[i].count[c] = r.count[kOrder[c]];
		}
	}
}

/*
 * Re-estimate the colour of the tuning's mesh \a lsc, as stock for every frame
 * in every mode. With the white balance locked, or before the grid of the next
 * frame came, the last correction stays.
 */
void IPACamss::applyDysco(libcamera::camss::LscParams *lsc)
{
	if (!dysco_)
		return;

	google::DyscoMesh mesh;
	for (unsigned int p = 0; p < 4; p++)
		for (unsigned int n = 0; n < google::kDyscoNodes; n++)
			mesh[p][n] = lsc->gains[p][n] / 1024.0f;

	dysco_->apply(dyscoCells_ && !awbLocked_ ? dyscoCells_->data() : nullptr, &mesh);
	dyscoCells_.reset();

	for (unsigned int p = 0; p < 4; p++)
		for (unsigned int n = 0; n < google::kDyscoNodes; n++)
			lsc->gains[p][n] = std::clamp<long>(std::lround(mesh[p][n] * 1024.0f), 1024, 8191);
}

/* The mesh of the frame, for the raw frame beside it, which has none applied */
static void shadingMetadata(const libcamera::camss::LscParams &lsc, ControlList *metadata)
{
	std::array<float, 4 * libcamera::camss::kLscNodes> map;
	for (unsigned int p = 0; p < 4; p++)
		for (unsigned int n = 0; n < libcamera::camss::kLscNodes; n++)
			map[p * libcamera::camss::kLscNodes + n] = lsc.gains[p][n] / 1024.0f;
	metadata->set(controls::debug::LensShadingMap, Span<const float, map.size()>(map));

	/* Subgrids and offsets count Bayer cells */
	const std::array<int32_t, 4> grid{
		-2 * lsc.offsetX, -2 * lsc.offsetY,
		2 * (lsc.subgridWidth << lsc.interpolationFactor),
		2 * (lsc.subgridHeight << lsc.interpolationFactor),
	};
	metadata->set(controls::debug::LensShadingGrid, Span<const int32_t, 4>(grid));
}

void IPACamss::fillParams(const uint32_t bufferId, const double digitalGain, const int32_t gainCode,
			  const int32_t exposure)
{
	ControlList metadata(controls::controls);
	uint32_t bytesused = writeParams(bufferId, &metadata, digitalGain > 0 ? digitalGain : startDigital_,
					 camHelper_->gain(gainCode), exposure);

	paramsFilled.emit(bufferId, bytesused, metadata);
}

/*
 * Write the parameters to a buffer: all of them at startup, then the white
 * balance, colour correction and BPC with the noise filter, lens shading and
 * linearization when they changed, or nothing when none did. \a requested is
 * the digital gain, \a sensorGain the sensor's and \a exposure its lines, all of
 * the same frame.
 *
 * \return The bytes written
 */
uint32_t IPACamss::writeParams(uint32_t bufferId, ControlList *metadata, double requested,
			       double sensorGain, int32_t exposure)
{
	auto it = buffers_.find(bufferId);
	if (it == buffers_.end()) {
		LOG(IPACamss, Error) << "Unknown parameters buffer " << bufferId;
		return 0;
	}

	libcamera::camss::IspParams params = libcamera::camss::defaultIspParams();
	params.gamma = tuning_.params.gamma;
	if (ipeColour_)
		for (std::array<uint16_t, 65> &curve : params.gamma)
			for (unsigned int i = 0; i < curve.size(); i++)
				curve[i] = i < ipeGamma_.size() ? ipeGamma_[i]
								: std::min(i * 16, 1023u);
	colourParams(&params, metadata);

	/*
	 * The digital gain rides on the demux gain, as in stock: the noise and
	 * defect filters and all statistics come after it, and their tuning
	 * follows the total gain. A tuning without a demux block has it in the
	 * white balance gains, after them.
	 */
	std::optional<libcamera::camss::DemuxParams> demux = tuning_.params.demux;
	double digital = 1.0;
	if (demux) {
		/* Report what the rounding leaves. */
		const uint16_t unit = demux->gainQ10[0];
		const uint16_t most = *std::max_element(demux->gainQ10.begin(), demux->gainQ10.end());
		if (unit) {
			/* One multiplier for all channels, or the colour would change. */
			const double gain = std::clamp(std::min(requested, double{ kMaxDemuxGain } / most),
						       1.0, kMaxDigitalGain);
			for (uint16_t &q10 : demux->gainQ10)
				q10 = std::min<long>(std::lround(q10 * gain), kMaxDemuxGain);
			digital = static_cast<double>(demux->gainQ10[0]) / unit;
		}
	}
	const double totalGain = sensorGain * digital;

	/* BPC compares the channels in white balanced ratios. */
	if (tuning_.params.bpc) {
		const std::array<double, 3> &wb = params.wbGains;
		params.bpc = tuning_.bpcParams(totalGain);
		params.bpc->ratioQ12 = { ratioQ12(wb[0], wb[1]), ratioQ12(wb[2], wb[1]),
					 ratioQ12(wb[1], wb[0]), ratioQ12(wb[1], wb[2]) };
	}

	/* The partly manual AE has no digital gain. */
	if (!demux && requested > 1.0) {
		const double wbMax = *std::max_element(params.wbGains.begin(), params.wbGains.end());
		digital = std::min(requested, kMaxWbGain / wbMax);
		for (double &wb : params.wbGains)
			wb *= digital;
		/*
		 * Report the actual multiplier on the unity channel:
		 * serializeIspParams() rounds to Q10, then the VFE driver to
		 * U12Q7. Rounding straight to Q7 would miss ties created by Q10.
		 */
		digital = ((std::lround(digital * 1024) + 4) / 8) / 128.0;
	}
	/* ANR selects its register settings from this frame's total gain. */
	metadata->set(controls::debug::IspDigitalGain, static_cast<float>(digital));
	/*
	 * An AE held at its exposure and gain limit in the dark is converged:
	 * libcamera has no FlashRequired state (Android reports
	 * CONTROL_AE_STATE_FLASH_REQUIRED there), and a client waiting for
	 * Converged must not wait forever.
	 */
	if (googleAe_ && exposureAuto_ && gainAuto_)
		metadata->set(controls::AeState, aeConverged_ ? controls::AeStateConverged
							      : controls::AeStateSearching);

	/* Live updates leave the startup gamma in place. */
	bool startup = lastParams_.empty();
	std::vector<uint8_t> colour = libcamera::camss::serializeIspParams(params, false);
	if (colour.empty()) {
		LOG(IPACamss, Error) << "ISP parameters out of range";
		return 0;
	}

	/*
	 * The noise filter and linearization follow the total gain, lens
	 * shading the analogue gain and the CCM temperature, a default one
	 * before the first estimate.
	 */
	std::optional<libcamera::camss::AbfParams> abf;
	if (tuning_.params.abf)
		abf = tuning_.abf(totalGain);
	std::optional<libcamera::camss::LscParams> lsc;
	if (lscActive_)
		lsc = tuning_.lscParams(ccmTemperature_ ? ccmTemperature_
							: kLscDefaultTemperature,
					sensorGain,
					lux_ ? lux_ : awbAuto_ && googleAwbResult_
						? std::optional(googleAwbResult_->luxIndex) : std::nullopt,
					torch_);
	std::optional<libcamera::camss::LinearizationParams> linearization =
		tuning_.linearizationParams(totalGain);
	if (lsc) {
		applyDysco(&*lsc);
		shadingMetadata(*lsc, metadata);
	}
	bool demuxChanged = demux && (startup || demux->gainQ10 != demuxGain_);
	bool abfChanged = abf && (startup || abf != abf_);
	bool lscChanged = lsc && (startup || lsc->gains != lscGains_);
	bool linearizationChanged =
		linearization && (startup || linearization->knee != linearization_->knee ||
				  linearization->base != linearization_->base ||
				  linearization->slopeQ11 != linearization_->slopeQ11);
	/* The gATM curve changes every frame; the tuning's own GTM is startup only. */
	bool gtmChanged = gtm_ && (!lastGtm_ || gtm_->base != lastGtm_->base ||
				   gtm_->slope != lastGtm_->slope);
	std::optional<libcamera::camss::BafParams> baf = bafWanted();
	if (baf && bafSwitched()) {
		/* The contrast of a scan must not follow the exposure (0x373fa0). */
		const double total = exposure * totalGain;
		const bool rebase = stockAf_->takeRebase();
		if (!stockAf_->holdExposure() || rebase || !(bafExposure_ > 0))
			bafExposure_ = total;
		baf->gamma = bafGamma(stockAf_->holdExposure() ? bafExposure_ / total : 1.0);
	}
	bool bafChanged = baf && (startup || (bafSwitched() && (baf->frameTag != bafTag_.sent ||
							       baf->gamma != bafGamma_)));
	/* A stream starts with the histogram of the whole picture. */
	if (startup)
		histogramArea_ = google::zoomArea(sensorSize_.width, sensorSize_.height, 1);
	const std::array<int, 4> area =
		google::zoomArea(sensorSize_.width, sensorSize_.height, liveHistogram_ ? zoom_ : 1);
	const bool areaChanged = area != histogramArea_;
	if (!startup && colour == lastParams_ && !demuxChanged && !abfChanged && !lscChanged &&
	    !linearizationChanged && !gtmChanged && !bafChanged && !areaChanged)
		return 0;

	if (demuxChanged)
		params.demux = demux;
	if (abfChanged)
		params.abf = abf;
	if (lscChanged)
		params.lsc = lsc;
	if (linearizationChanged)
		params.linearization = linearization;
	if (startup) {
		params.bls = tuning_.params.bls;
		params.gtm = tuning_.params.gtm;
	}
	if (bafChanged)
		params.baf = baf;
	if (areaChanged)
		params.histogramArea = area;
	if (gtmChanged) {
		params.gtm = gtm_;
		LOG(IPACamss, Debug) << "GTM queue table " << gtmTableId(*gtm_);
	}

	std::vector<uint8_t> data = libcamera::camss::serializeIspParams(params, startup);
	if (data.empty()) {
		LOG(IPACamss, Error) << "ISP parameters out of range";
		return 0;
	}
	Span<uint8_t> plane = it->second.planes()[0];
	if (plane.size() < data.size()) {
		LOG(IPACamss, Error) << "Parameters buffer too small";
		return 0;
	}

	memcpy(plane.data(), data.data(), data.size());
	lastParams_ = std::move(colour);
	if (params.gtm)
		lastGtm_ = params.gtm;
	if (demux)
		demuxGain_ = demux->gainQ10;
	histogramArea_ = area;
	if (bafChanged) {
		bafTag_.sent = baf->frameTag;
		bafGamma_ = baf->gamma;
	}
	abf_ = abf;
	if (lsc)
		lscGains_ = lsc->gains;
	if (linearization)
		linearization_ = linearization;

	return data.size();
}

/*
 * Set the white balance gains and colour correction of \a params, from the
 * AWB or the manual gains, and report them in \a metadata with the colour
 * temperature. Until the first grey-world estimate, keep the fixed phase 1
 * colour: unity gains and identity CCM.
 */
void IPACamss::colourParams(libcamera::camss::IspParams *params, ControlList *metadata)
{
	std::optional<RGB<double>> gains = awbAuto_ ? awbGains_ : manualGains_;
	if (gains) {
		params->wbGains = { gains->r(), gains->g(), gains->b() };

		/*
		 * The Google AWB's CCT and its brightness and CCT blended CCM,
		 * else the soft IPA's estimate, which keys the stock-derived CCMs.
		 * GHAWBCore::Process sends the last result again while the white
		 * balance is locked, and with manual gains the CCM of that result.
		 */
		const bool google = (awbAuto_ || awbLocked_) && googleAwbResult_;
		unsigned int temperature;
		if (google) {
			temperature = googleAwbResult_->cct;
		} else if (!awbAuto_ && googleAwb_) {
			/*
			 * GHAWBCore::SetManualWhiteBalance: the sensor LUT takes
			 * G/R and G/B of the applied gains, divided in float.
			 * The core has no inverse manual Kelvin operation.
			 */
			float green = gains->g();
			temperature = googleAwb_->lut.lookup(green / static_cast<float>(gains->r()),
							     green / static_cast<float>(gains->b())).first;
		} else {
			temperature = estimateCCT(RGB<double>(1.0) / *gains);
		}
		metadata->set(controls::ColourTemperature, static_cast<int32_t>(temperature));
		if (googleAwbResult_)
			metadata->set(controls::debug::LuxIndex,
				      static_cast<float>(googleAwbResult_->luxIndex));

		if (googleAwbResult_) {
			std::array<float, 9> m;
			std::copy(googleAwbResult_->ccm.begin(), googleAwbResult_->ccm.end(),
				  m.begin());
			Matrix<float, 3, 3> ccm(m);
			bool changed = !ccm_;
			for (unsigned int i = 0; !changed && i < 9; i++)
				changed = std::abs(ccm.data()[i] - ccm_->data()[i]) > kCcmStep;
			if (changed || !ccmTemperature_ ||
			    utils::abs_diff(temperature, ccmTemperature_) >= kCcmTemperatureStep) {
				ccmTemperature_ = temperature;
				ccm_ = ccm;
			}
		} else if (!ccmTemperature_ || (!awbAuto_ && googleAwb_) ||
			   utils::abs_diff(temperature, ccmTemperature_) >= kCcmTemperatureStep) {
			ccmTemperature_ = temperature;
			if (ccms_)
				ccm_ = ccms_->getInterpolated(temperature);
		}
		if (ccm_)
			std::copy(ccm_->data().begin(), ccm_->data().end(),
				  params->ccm.begin());
	}

	metadata->set(controls::ColourGains,
		      { static_cast<float>(params->wbGains[0]),
			static_cast<float>(params->wbGains[2]) });
	std::array<float, 9> ccm;
	std::copy(params->ccm.begin(), params->ccm.end(), ccm.begin());
	metadata->set(controls::ColourCorrectionMatrix, Span<const float, 9>(ccm));

	/* The IPE applies the matrix the metadata reports, the VFE an identity. */
	if (ipeColour_)
		params->ccm = libcamera::camss::defaultIspParams().ccm;
}

} /* namespace ipa::camss */

/*
 * External IPA module interface
 */
extern "C" {
const struct IPAModuleInfo ipaModuleInfo = {
	IPA_MODULE_API_VERSION,
	1,
	"camss",
	"camss",
};

IPAInterface *ipaCreate()
{
	return new ipa::camss::IPACamss();
}

} /* extern "C" */

} /* namespace libcamera */
