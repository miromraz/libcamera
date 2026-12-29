/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * What the metering of a photo makes of the statistics: the exposures the
 * short and the long picture want.
 *
 * The camera app meters a photo with its own copy of the Gcam AE. Its scene
 * descriptor and its brightness of a preview are known and checked against
 * the stock library (docs/camera/stock-night-spec-20261222.md, section 3).
 * Those of the copy in the camera HAL are not, GoogleAe::describe() stands in
 * for them. In the stock camera the live HDR viewfinder and the photo share
 * their exposures, so the live viewfinder is metered as the photo. The tables
 * are private: the "ae.gcam.photo" section is the metering file of the photo.
 *
 * Standard C++ only, so the host tests build it without libcamera.
 */
#pragma once

#include <array>

#include "google_ae_render.h"
#include "google_blob.h"
#include "google_motion.h"

namespace libcamera::ipa::camss::google {

class PhotoMeter
{
public:
	struct Result {
		double tet[2]; /* ms x gain wanted for the short and the long picture */
		float target[2]; /* their brightness, 0..255 */
		float similarity; /* best one of the short picture, 0: no example */
	};

	bool init(const TableFile &tables)
	{
		std::vector<uint8_t> raw;
		available_ = false;
		if (!tables.get("ae.gcam.photo", TableFile::Uint8, 0, &raw) || raw.size() < sizeof(head_))
			return false;
		memcpy(&head_, raw.data(), sizeof(head_));
		const Header &h = head_;
		if (memcmp(h.magic, "SNA1", 4) || !h.records[0] || !h.records[1] ||
		    h.records[0] > 0x8000 || h.records[1] > 0x8000 ||
		    raw.size() != sizeof(h) + (h.records[0] + h.records[1]) * sizeof(Record))
			return false;
		const uint8_t *data = raw.data() + sizeof(h);
		for (unsigned int k = 0; k < 2; k++) {
			records_[k].resize(h.records[k]);
			memcpy(records_[k].data(), data, h.records[k] * sizeof(Record));
			data += h.records[k] * sizeof(Record);
			for (const Record &r : records_[k])
				if (!std::isfinite(r.target) || !std::isfinite(r.brightness) || !std::isfinite(r.clipped))
					return false;
			if (!std::is_sorted(records_[k].begin(), records_[k].end(),
					    [](const Record &a, const Record &b) { return a.brightness < b.brightness; }) ||
			    !(h.window[k] > 0) || !(h.keep[k] >= 0 && h.keep[k] < 1) || !std::isfinite(h.bias[k]) ||
			    !(h.centre[k][1] > h.centre[k][0]) || !(h.centre[k][2] > 0) || !(h.centre[k][3] > 0))
				return false;
			weights_[k] = meterWeights(k, {});
			for (float v : weights_[k].weight)
				if (!(v > 0 && v <= 1)) /* also NaN */
					return false;
		}
		for (unsigned int i = 0; i < 4096; i++)
			if (h.render.punch[i] < 0 || h.render.punch[i] > 4095 ||
			    h.render.saturation[i] < 0 || h.render.saturation[i] > 4095)
				return false;
		return available_ = h.minTet > 0 && h.maxTet > h.minTet && h.sensitivity > 0 && h.knee > 0;
	}

	/* \a clipped is the share of the picture at white */
	bool measure(const render::ExposureGrid &grid, float clipped, const float (&wb)[3],
		     const float (&ccm)[9], const std::vector<GcamMotion::Face> &faces, Result *result) const
	{
		if (!available_ || grid.mask.size() != kCells)
			return false;

		/* The grid with the white balance and the colour matrix applied */
		std::vector<uint16_t> colour[2];
		for (unsigned int half = 0; half < 2; half++) {
			const std::vector<uint16_t> &in = half ? grid.second : grid.first;
			colour[half].resize(in.size());
			for (size_t i = 0; i < in.size(); i += 3)
				for (unsigned int c = 0; c < 3; c++) {
					float v = 0;
					for (unsigned int j = 0; j < 3; j++)
						v += ccm[c * 3 + j] * wb[j] * in[i + j];
					colour[half][i + c] = static_cast<uint16_t>(std::clamp(v, 0.0f, kFull));
				}
		}

		for (unsigned int purpose = 0; purpose < 2; purpose++) {
			const Weights weights = faces.empty() ? weights_[purpose] : meterWeights(purpose, faces);
			Record scene = describe(grid, colour, weights.weight, clipped);
			scene.tag = !faces.empty();
			float best;
			const float target = rate(scene, purpose, &best);
			if (!purpose)
				result->similarity = best;
			result->target[purpose] = target;
			auto value = [&](double tet) {
				return brightness(grid, tet, wb, ccm, scene, weights, purpose);
			};
			result->tet[purpose] = search(std::min(target, 254.99f), value);
			if (!(result->tet[purpose] > 0) || !std::isfinite(result->tet[purpose]))
				return false;
		}
		result->tet[0] = std::min(result->tet[0], result->tet[1]);
		return true;
	}

	bool available() const { return available_; }

private:
	static constexpr unsigned int kWidth = 32, kHeight = 24, kCells = kWidth * kHeight;
	static constexpr unsigned int kBins = 256;
	static constexpr float kFull = 32767;

	struct Header {
		char magic[4];
		uint32_t records[2];
		float sensitivity, minTet, maxTet, maxRatio;
		float highlightSaturation, shadowSaturation;
		float window[2], keep[2], mismatch[2], bias[2], knee;
		float centre[2][4]; /* inner and outer radius, inner and outer weight */
		float night[11][2];
		uint16_t weight[2][28];
		render::ExposureTables render;
	};
	static_assert(sizeof(Header) == 16944);

	/* An example. The curves are the slices of the peak, of the luma and of the blurred peak. */
	struct Record {
		float target, brightness, mean, clipped;
		uint32_t tag;
		int16_t curve[28];
	};
	static_assert(sizeof(Record) == 76);

	struct Bin {
		float value, weight;
	};

	struct Weights {
		std::vector<float> weight;
		std::vector<float> face; /* 1 in a face to 0 around it; empty without one */
	};

	/*
	 * GenerateWeightMap of the stock app (libgcastartup.so 0x14fa11c): heavier
	 * in the middle. A face counts many times as much, a small one more: in
	 * full to half the radius of its square, not at all beyond 3/4.
	 */
	Weights meterWeights(unsigned int purpose, const std::vector<GcamMotion::Face> &faces) const
	{
		static constexpr float heavy[2] = { 47, 100 };
		const float (&p)[4] = head_.centre[purpose];
		Weights out{ std::vector<float>(kCells), std::vector<float>(faces.empty() ? 0 : kCells) };
		std::vector<float> times(kCells, 1.0f);
		const float cx = kWidth * 0.5f - 0.5f, cy = kHeight * 0.5f - 0.5f;
		const float sx = 2.0f / kWidth, sy = 2.0f / kHeight;
		const float corner = std::hypot(cx * sx, cy * sy);
		for (unsigned int y = 0; y < kHeight; y++)
			for (unsigned int x = 0; x < kWidth; x++) {
				const float r = std::hypot((x - cx) * sx, (y - cy) * sy) / corner;
				out.weight[y * kWidth + x] = p[2] + std::clamp((r - p[0]) / (p[1] - p[0]), 0.0f, 1.0f) * (p[3] - p[2]);
			}
		for (const GcamMotion::Face &f : faces) {
			if (!(f.size > 0))
				continue;
			const float most = heavy[purpose] * (0.0064f / (f.size * f.size) * 0.25f + 0.75f);
			const float u = f.size * 0.5f, v = u * kWidth / kHeight;
			const float x0 = std::clamp(f.x - u, 0.0f, 1.0f) * kWidth, x1 = std::clamp(f.x + u, 0.0f, 1.0f) * kWidth;
			const float y0 = std::clamp(f.y - v, 0.0f, 1.0f) * kHeight, y1 = std::clamp(f.y + v, 0.0f, 1.0f) * kHeight;
			const float a = (x1 - x0) * 0.5f, b = (y1 - y0) * 0.5f;
			const float unit = 1 / std::max(1.0f, a * a + b * b);
			for (unsigned int y = y0; y < std::ceil(y1); y++)
				for (unsigned int x = x0; x < std::ceil(x1); x++) {
					const float dx = x + 0.5f - (x0 + x1) * 0.5f, dy = y + 0.5f - (y0 + y1) * 0.5f;
					const float at = 1 - std::clamp((unit * (dx * dx + dy * dy) - 0.25f) / (0.5625f - 0.25f), 0.0f, 1.0f);
					const unsigned int i = y * kWidth + x;
					out.face[i] = std::max(out.face[i], at);
					times[i] = std::max(times[i], most * at);
				}
		}
		for (unsigned int i = 0; i < kCells; i++)
			out.weight[i] *= times[i];
		const float peak = std::min(250.0f, *std::max_element(out.weight.begin(), out.weight.end()));
		for (float &v : out.weight)
			v = std::min(1.0f, v / peak);
		return out;
	}

	/* The stock polynomial for the natural logarithm */
	static float fastLog(float v)
	{
		uint32_t bits;
		memcpy(&bits, &v, 4);
		const uint32_t mantissa = (bits & 0x807fffff) | 0x3f800000;
		float m;
		memcpy(&m, &mantissa, 4);
		return ((((0.66381276f - m * 0.08329503f) * m - 2.1817007f) * m + 4.147838f) * m - 1.5466553f +
			static_cast<float>(static_cast<int>(bits >> 23 & 0xff) - 0x80)) * 0.6931472f;
	}

	static std::vector<Bin> histogram(const std::vector<Bin> &samples)
	{
		float lo = 10.397482f, hi = 2.3029034f; /* ln(full scale + 10), ln 10 */
		for (const Bin &s : samples) {
			lo = std::min(lo, s.value);
			hi = std::max(hi, s.value);
		}
		const float scale = hi != lo ? kBins / (hi - lo) : 0;
		std::vector<Bin> bins(kBins, Bin{ 0, 0 }), out;
		for (const Bin &s : samples) {
			Bin &b = bins[std::clamp<int>(scale * (s.value - lo), 0, kBins - 1)];
			b.value += s.value * s.weight;
			b.weight += s.weight;
		}
		for (const Bin &b : bins)
			if (b.weight > 0)
				out.push_back({ b.value / b.weight, b.weight });
		return out;
	}

	/* Mean of \a n consecutive slices of the sorted samples; the first 3/4 of them are thick */
	static void slices(const std::vector<Bin> &bins, int n, int16_t *out)
	{
		const int thick = n * 12 / 16;
		const float unit = 1.0f / ((n - thick) * 0.14f + thick);
		float total = 0, sum = 0;
		for (const Bin &b : bins)
			total += b.weight;
		auto size = [&](int k) { return total * (k < thick ? unit : unit * 0.14f); };
		int k = 0;
		float room = size(0), whole = room;
		for (const Bin &b : bins) {
			float left = b.weight;
			while (room < left) {
				out[k] = static_cast<int16_t>((sum + b.value * room) * (1 / whole) * 1024.0f);
				if (++k == n)
					return;
				left -= room;
				room = whole = size(k);
				sum = 0;
			}
			sum += b.value * left;
			room -= left;
		}
		out[k] = static_cast<int16_t>(1 / whole * 1024.0f * sum);
	}

	Record describe(const render::ExposureGrid &grid, const std::vector<uint16_t> (&colour)[2],
			const std::vector<float> &weights, float clipped) const
	{
		std::vector<Bin> samples[3];
		std::vector<uint16_t> both(3 * kCells), row(3 * kCells);
		for (unsigned int i = 0; i < kCells; i++) {
			const unsigned int mask = grid.mask[i];
			for (unsigned int half = 0; half < 2; half++) {
				const uint16_t *p = &colour[half][3 * i];
				const float mass = weights[i] * (half ? 255 - mask : mask);
				samples[0].push_back({ fastLog(std::max({ p[0], p[1], p[2] }) + 10.0f), mass });
				samples[1].push_back({ fastLog(((p[0] * 77 + p[1] * 150 + p[2] * 29) >> 8) + 10.0f), mass });
			}
			for (unsigned int c = 3 * i; c < 3 * i + 3; c++)
				both[c] = (colour[0][c] * mask + colour[1][c] * (256 - mask) + 128) >> 8;
		}
		auto blur = [](const uint16_t *in, uint16_t *out, int count, int step) { /* 3 samples */
			for (int i = 0; i < count; i++) {
				const int a = std::max(0, i - 1), b = std::min(count - 1, i + 1);
				int sum = 0;
				for (int j = a; j <= b; j++)
					sum += in[j * step];
				out[i * step] = (sum + (b - a + 1) / 2) / (b - a + 1);
			}
		};
		for (unsigned int y = 0; y < kHeight; y++)
			for (unsigned int c = 0; c < 3; c++)
				blur(&both[y * kWidth * 3 + c], &row[y * kWidth * 3 + c], kWidth, 3);
		for (unsigned int i = 0; i < 3 * kWidth; i++)
			blur(&row[i], &both[i], kHeight, 3 * kWidth);
		for (unsigned int i = 0; i < kCells; i++)
			samples[2].push_back({ fastLog(std::max({ both[3 * i], both[3 * i + 1], both[3 * i + 2] }) + 10.0f),
					       weights[i] });

		Record r{};
		std::vector<Bin> sets[3] = { histogram(samples[0]), histogram(samples[1]), histogram(samples[2]) };
		float sum = 0, mass = 0;
		for (const Bin &b : sets[0]) {
			sum += b.value * b.weight;
			mass += b.weight;
		}
		r.mean = sum / std::max(0.1f, mass);
		r.clipped = clipped;
		r.brightness = std::log((std::exp(r.mean) / kFull - 0.0003051851f) /
						(head_.sensitivity / 14.6f * grid.referenceTet * 0.001f) +
					0.0001f);
		static constexpr int offset[3] = { 0, 14, 22 }, count[3] = { 14, 8, 6 };
		for (unsigned int k = 0; k < 3; k++) {
			for (Bin &b : sets[k])
				b.value -= r.mean;
			slices(sets[k], count[k], r.curve + offset[k]);
		}
		return r;
	}

	float similarity(const Record &a, const Record &b, unsigned int purpose) const
	{
		/* Slices that would be clipped in either picture say nothing */
		const float clipped = std::clamp(std::max(a.clipped, b.clipped), 0.0f, 1.0f);
		const int last = std::max(1, static_cast<int>(std::round((1 - clipped) * 13)));
		int shift = 0;
		if (!purpose) {
			const int i = std::min(13, static_cast<int>((last + 1) * 0.95f));
			shift = static_cast<int16_t>(a.curve[i] - b.curve[i]);
		}
		const int ends[3][2] = { { 0, last }, { 14, 14 + last * 4 / 7 }, { 22, 22 + last * 3 / 7 } };
		uint64_t sum = 0, mass = 0;
		for (const auto &e : ends)
			for (int i = e[0]; i <= std::min(27, e[1]); i++) {
				sum += uint64_t(std::abs(a.curve[i] - b.curve[i] - shift)) * head_.weight[purpose][i];
				mass += head_.weight[purpose][i];
			}
		const float distance = mass ? static_cast<float>(double(sum) / double(mass)) : 0;
		const float out = 1 / (distance / 1024 + 1 / head_.knee);
		return a.tag != b.tag ? out * head_.mismatch[purpose] : out;
	}

	/* The rated brightness of the nearest examples */
	float rate(const Record &scene, unsigned int purpose, float *best) const
	{
		const float window = head_.window[purpose], keep = head_.keep[purpose];
		*best = 0;
		if (!std::isfinite(scene.brightness))
			return 128;
		const auto &all = records_[purpose];
		const auto from = std::lower_bound(all.begin(), all.end(), scene.brightness - window,
						   [](const Record &a, float b) { return a.brightness < b; });
		std::vector<float> like;
		for (auto i = from; i != all.end() && i->brightness <= scene.brightness + window; ++i) {
			like.push_back(similarity(scene, *i, purpose));
			*best = std::max(*best, like.back());
		}
		if (!*best)
			return 128; /* stock: no example */
		float sum = 0, mass = 0;
		for (size_t i = 0; i < like.size(); i++) {
			if (like[i] < *best * keep)
				continue;
			float w = std::max(0.0f, (like[i] / (*best + 0.001f) - keep) / (1 - keep));
			w *= w * std::clamp((window - std::fabs(scene.brightness - from[i].brightness)) / (window * 0.2f),
					    0.0001f, 1.0f);
			sum += w * from[i].target;
			mass += w;
		}
		return mass > 0 ? sum / mass : 128;
	}

	/* How much the blurred curve differs from the plain one: fine structure and noise */
	static float fineness(const int16_t *c)
	{
		float sum = 0;
		for (int i = 0; i < 6; i++) {
			const float at = i * 2.6f;
			const int j = std::min(static_cast<int>(at + 1e-3f), 12);
			sum += std::fabs(c[22 + i] - (c[j] * (j + 1 - at) + c[j + 1] * (at - j)));
		}
		return sum / 6 / 32767;
	}

	/* Brightness of the preview at \a tet in the terms of the rated examples */
	float brightness(const render::ExposureGrid &grid, double tet, const float (&wb)[3],
			 const float (&ccm)[9], const Record &scene, const Weights &weights, unsigned int purpose) const
	{
		render::ExposureParams p{};
		p.white = kFull;
		p.highlightSaturation = head_.highlightSaturation;
		p.shadowSaturation = head_.shadowSaturation;
		for (unsigned int c = 0; c < 3; c++)
			p.scale[c] = wb[c] * (static_cast<float>(tet) / grid.referenceTet);
		std::copy(std::begin(ccm), std::end(ccm), p.ccm);

		std::array<uint8_t, 3 * kCells> image;
		float sum = 0, mass = 0;
		for (unsigned int half = 0; half < 2; half++) {
			render::renderExposure(kCells, (half ? grid.second : grid.first).data(), image.data(), p,
					       head_.render.punch, head_.render.saturation);
			for (unsigned int i = 0; i < kCells; i++) {
				const int r = image[3 * i], g = image[3 * i + 1], b = image[3 * i + 2];
				float v = std::max({ r, g, b }) + (std::max(0, g - std::max(r, b)) * 120 -
								   100 * std::max(0, b - std::max(2 * r, g))) / 256.0f;
				if (purpose && !weights.face.empty())
					v -= 31 * weights.face[i]; /* stock: so that faces become brighter */
				v = std::clamp(v, 0.0f, 255.0f);
				if (purpose)
					v = 255 - v;
				const float a = grid.mask[i] * 0.003921569f;
				const float w = weights.weight[i] * (half ? 1 - a : a);
				sum += w * v * v;
				mass += w;
			}
		}
		float v = std::sqrt(sum / std::max(1.0f, mass));
		if (purpose)
			v = 255 - v;
		v -= std::min(scene.brightness, 0.0f) * head_.bias[purpose]; /* in the dark only: 0 is 174.5 lux */
		if (purpose)
			v += (2 * std::clamp(fineness(scene.curve) * 90.90909f, 0.0f, 1.0f) - 1) * 8.5f;
		return std::clamp(v, 0.0f, 255.0f);
	}

	template<typename F>
	double search(float target, const F &value) const
	{
		float a = head_.minTet, b = head_.maxTet;
		float va = value(a), vb = value(b);
		if (va > target)
			return a;
		if (vb < target)
			return b;
		float tet = a;
		for (unsigned int i = 0; i < 32 && vb > va; i++) {
			const float k = (target - va) / (vb - va);
			tet = std::exp(k * std::log(b) + (1 - k) * std::log(a));
			const float v = value(tet);
			if (std::fabs(v - target) < 0.5f)
				break;
			if (v <= target) {
				a = tet;
				va = v;
			} else {
				b = tet;
				vb = v;
			}
		}
		return tet;
	}

	bool available_ = false;
	Header head_{};
	std::vector<Record> records_[2];
	Weights weights_[2]; /* without a face */
};

} /* namespace libcamera::ipa::camss::google */
