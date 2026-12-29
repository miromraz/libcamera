/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Scene motion of the Pixel 4a Gcam AE, and the exposure time it allows. The
 * inputs are the statistics grids of two frames, their exposures and their
 * timestamps. A small network turns the two grids into a map of motion in
 * pixels; its mean, weighted to the centre, the faces and a tap, over the time
 * between the frames, filtered over three frames, is the speed. The longest exposure without visible blur
 * then sets how an exposure is split into time and gain.
 *
 * Weights and tuning come from the private table file. Without them there is
 * no motion rule.
 */
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <stdint.h>
#include <string.h>
#include <utility>
#include <vector>

#include "google_blob.h"

namespace libcamera::ipa::camss::google {

class GcamMotion
{
public:
	/* The only grid the network takes */
	static constexpr unsigned int kCols = 64, kRows = 48;
	static constexpr unsigned int kStaticPoints = 6;
	/* Filters and biases of the 6 to 8, 8 to 8 and 8 to 1 channel 3x3 convolutions */
	static constexpr size_t kWeights = 9 * (6 * 8 + 8 * 8 + 8) + 8 + 8 + 1;

	struct Tuning {
		/* Centre weighting: radii as fractions of the corner's, weights within and beyond them */
		float inner, outer, centre, edge;
		float minMotion; /* px, least value of a cell */
		float filter[3]; /* over the last three speeds */
		float blur; /* px allowed in an exposure */
		float limitGain; /* raised to this before exceeding the blur limit */
		float maxTimeGain; /* and to this before the longest exposure */
		float maxExposure; /* ms */
		/* The rule fades in over this range of the TES (ms x gain) */
		float fadeStart, fadeWidth;
		/* Time (ms) and gain points for an unknown speed */
		float fixed[kStaticPoints][2];
	};

	/* More weight for the faces and a tapped area */
	struct Regions {
		/* Of a face, at its corners as a fraction, and the parts that do not and do grow as it gets smaller than size */
		float face, edge, fixed, size;
		/* Added in a tap area, which is enlarged by tapScale unless it covers tapLimit of the picture */
		float tap, tapScale, tapLimit;
	};

	/* Fractions of the picture: the centre of a face, and its size of the picture's longer side */
	struct Face {
		float x, y, size;
	};
	struct Rect {
		float left, right, top, bottom;
	};

	bool init(const TableFile &tables)
	{
		std::vector<float> t;
		ready_ = tables.get("ae.gcam.motion", TableFile::Float32, sizeof(Tuning) / 4, &t) &&
			 tables.get("ae.gcam.motion.net", TableFile::Float32, kWeights, &net_);
		if (ready_) {
			memcpy(&tuning_, t.data(), sizeof(tuning_));
			ready_ = tuning_.outer > tuning_.inner && tuning_.blur > 0 &&
				 tuning_.limitGain >= 1 && tuning_.maxTimeGain >= tuning_.limitGain &&
				 tuning_.maxExposure > 0 && tuning_.fadeWidth > 0;
		}
		weighted_ = tables.get("ae.gcam.motion.regions", TableFile::Float32, sizeof(Regions) / 4, &t);
		if (weighted_)
			memcpy(&regions_, t.data(), sizeof(regions_));
		reset();
		return ready_;
	}

	void reset()
	{
		previous_.clear();
		count_ = 0;
		speed_ = -1;
	}

	bool ready() const { return ready_; }
	const Tuning &tuning() const { return tuning_; }
	/* Speed of the scene in px/ms, negative if unknown */
	double speed() const { return speed_; }

	/* What the next frames are weighted to, \a tap null for none */
	void setRegions(std::vector<Face> faces, const Rect *tap)
	{
		faces_ = std::move(faces);
		tap_ = tap ? *tap : Rect{};
	}

	/*
	 * The grid of the next frame in 48-byte cells: the sums of R, B, Gr and
	 * Gb and their counts, then the same of the clipped pixels. \a tet is
	 * its exposure in ms x gain, \a time its timestamp in ms.
	 */
	void update(const uint8_t *cells, unsigned int cols, unsigned int rows,
		    double black, double white, double tet, double time)
	{
		if (!ready_ || cols != kCols || rows != kRows || !(white > black) || !(tet > 0)) {
			reset();
			return;
		}

		std::vector<float> image(kCols * kRows * 3);
		for (size_t i = 0; i < kCols * kRows; i++, cells += 48) {
			static constexpr unsigned int kPlane[4] = { 0, 2, 1, 1 };
			std::array<double, 3> sum{}, n{};
			for (unsigned int k = 0; k < 8; k++) {
				const uint8_t *half = cells + k / 4 * 24;
				uint32_t s;
				uint16_t c;
				memcpy(&s, half + 4 * (k % 4), 4);
				memcpy(&c, half + 16 + 2 * (k % 4), 2);
				sum[kPlane[k % 4]] += s;
				n[kPlane[k % 4]] += c;
			}
			for (unsigned int c = 0; c < 3; c++) {
				const double level = sum[c] / std::max(1.0, n[c]) - black;
				image[i * 3 + c] = std::clamp(std::floor(level * 32767 / (white - black) + 0.5),
							      0.0, 32767.0) / 32767;
			}
		}

		const double interval = time - time_;
		if (!previous_.empty() && interval > 0 && interval < 1000) {
			const float raw = motion(image, tet) / interval;
			history_[count_++ % 3] = raw;
			/* The filter is symmetric, so the order does not matter but for the middle */
			speed_ = count_ < 3 ? raw
					    : tuning_.filter[0] * history_[count_ % 3] +
						      tuning_.filter[1] * history_[(count_ + 1) % 3] +
						      tuning_.filter[2] * history_[(count_ + 2) % 3];
		} else {
			reset();
		}
		previous_ = std::move(image);
		previousTet_ = tet;
		time_ = time;
	}

	/*
	 * The exposure time in ms for \a tet (ms x gain) within \a min and
	 * \a max, with \a longTet the long exposure of the scene, which has to
	 * stay within \a maxGain at that time.
	 */
	double exposure(double tet, double longTet, double min, double max, double maxGain) const
	{
		std::array<std::pair<double, double>, kStaticPoints> points;
		if (speed_ < 0) {
			for (unsigned int i = 0; i < points.size(); i++)
				points[i] = { tuning_.fixed[i][0], tuning_.fixed[i][1] };
		} else {
			const double limit = speed_ > 0 ? std::clamp(tuning_.blur / speed_, min, max) : max;
			points = { { { 0, 1 }, { limit, 1 }, { limit, tuning_.limitGain },
				     { max, tuning_.maxTimeGain }, { max, maxGain }, { max, maxGain } } };
		}

		const double own = split(points, tet, min, max, maxGain / std::max(1.0, longTet / tet));
		const double both = split(points, longTet, min, max, maxGain);
		return both < own ? own : std::min(both, std::clamp(tet, min, max * maxGain));
	}

private:
	using Points = std::array<std::pair<double, double>, kStaticPoints>;

	/* The time at which the points reach \a tet, log-linear between two of them */
	static double split(Points points, double tet, double min, double max, double maxGain)
	{
		for (auto &[time, gain] : points) {
			time = std::clamp(time, min, max);
			gain = std::min(gain, maxGain);
		}
		for (size_t i = 1; i < points.size(); i++) {
			const double a = points[i - 1].first * points[i - 1].second;
			const double b = points[i].first * points[i].second;
			if (tet > b)
				continue;
			const double f = b > a ? std::clamp(std::log(tet / a) / std::log(b / a), 0.0, 1.0) : 0;
			return std::clamp(points[i - 1].first *
						  std::pow(points[i].first / points[i - 1].first, f),
					  min, max);
		}
		return max;
	}

	/* 3x3 convolution, zero-padded to the size of the input */
	static std::vector<float> convolve(const std::vector<float> &in, unsigned int cols,
					   unsigned int rows, unsigned int depth,
					   const float *filters, unsigned int outputs)
	{
		const float *bias = filters + 9 * depth * outputs;
		std::vector<float> out(cols * rows * outputs);
		for (unsigned int y = 0; y < rows; y++) {
			for (unsigned int x = 0; x < cols; x++) {
				for (unsigned int o = 0; o < outputs; o++) {
					float sum = bias[o];
					for (unsigned int k = 0; k < 9; k++) {
						const unsigned int u = x + k % 3, v = y + k / 3;
						if (!u || !v || u > cols || v > rows)
							continue;
						const float *a = &in[((v - 1) * cols + u - 1) * depth];
						const float *b = filters + (9 * o + k) * depth;
						for (unsigned int d = 0; d < depth; d++)
							sum += a[d] * b[d];
					}
					out[(y * cols + x) * outputs + o] = sum;
				}
			}
		}
		return out;
	}

	/* Rectify, and take the maximum of each 2x2 cells */
	static std::vector<float> pool(const std::vector<float> &in, unsigned int cols, unsigned int depth)
	{
		std::vector<float> out(in.size() / 4, 0.0f);
		for (size_t i = 0; i < in.size(); i++) {
			const size_t cell = i / depth;
			float &o = out[(cell / cols / 2 * (cols / 2) + cell % cols / 2) * depth + i % depth];
			o = std::max(o, in[i]);
		}
		return out;
	}

	/* What the faces and the tap make of the weight of a cell */
	float regionWeight(int x, int y, int cols, int rows) const
	{
		if (!weighted_)
			return 1;

		auto unit = [](float v) { return std::clamp(v, 0.0f, 1.0f); };
		float weight = 1;
		for (const Face &face : faces_) {
			if (!(face.size > 0))
				continue;
			const float width = face.size * 0.5f, height = width * cols / rows;
			const float left = unit(face.x - width) * cols, right = unit(face.x + width) * cols;
			const float top = unit(face.y - height) * rows, bottom = unit(face.y + height) * rows;
			if (x < std::floor(left) || x > std::ceil(right) || y < std::floor(top) ||
			    y > std::ceil(bottom))
				continue;
			const float dx = x + 0.5f - (left + right) / 2, dy = y + 0.5f - (top + bottom) / 2;
			const float w = (right - left) / 2, h = (bottom - top) / 2;
			const float distance = unit((dx * dx + dy * dy) / std::max(w * w + h * h, 1.0f));
			const float small = regions_.size * regions_.size / (face.size * face.size);
			weight = std::max(weight, regions_.face *
							  (regions_.fixed + (1 - regions_.fixed) * small) *
							  (1 + distance * (regions_.edge - 1)));
		}

		const float w = tap_.right - tap_.left, h = tap_.bottom - tap_.top;
		if (w > 0 && h > 0 && w * h < regions_.tapLimit) {
			const float mx = (tap_.left + tap_.right) / 2, my = (tap_.top + tap_.bottom) / 2;
			const float dx = w * regions_.tapScale / 2, dy = h * regions_.tapScale / 2;
			auto cell = [&](float v, int count) {
				return std::min(static_cast<int>(unit(v) * count + 0.5f), count - 1);
			};
			if (x >= cell(mx - dx, cols) && x <= cell(mx + dx, cols) &&
			    y >= cell(my - dy, rows) && y <= cell(my + dy, rows))
				weight *= 1 + regions_.tap;
		}
		return weight;
	}

	/* Mean motion in px from the previous frame to \a image */
	float motion(const std::vector<float> &image, double tet) const
	{
		const float top = std::max(tet, previousTet_);
		std::vector<float> in(image.size() * 2);
		for (size_t i = 0; i < image.size(); i++) {
			const size_t cell = i / 3 * 6 + i % 3;
			in[cell] = previous_[i] * (top / static_cast<float>(previousTet_));
			in[cell + 3] = image[i] * (top / static_cast<float>(tet));
		}
		const float *second = net_.data() + 9 * 6 * 8 + 8;
		const float *third = second + 9 * 8 * 8 + 8;
		std::vector<float> map = pool(convolve(in, kCols, kRows, 6, net_.data(), 8), kCols, 8);
		map = pool(convolve(map, kCols / 2, kRows / 2, 8, second, 8), kCols / 2, 8);
		constexpr unsigned int cols = kCols / 4, rows = kRows / 4;
		map = convolve(map, cols, rows, 8, third, 1);

		constexpr float right = 1 - 1.0f / cols, bottom = 1 - 1.0f / rows;
		const float corner = std::hypot(right, bottom);
		float sum = 0, weights = 0;
		for (unsigned int i = 0; i < map.size(); i++) {
			const float r = std::hypot((i % cols + 0.5f) / (cols * 0.5f) - 1,
						   (i / cols + 0.5f) / (rows * 0.5f) - 1) / corner;
			const float ramp = std::clamp((r - tuning_.inner) / (tuning_.outer - tuning_.inner),
						      0.0f, 1.0f);
			const float weight = (tuning_.centre + ramp * (tuning_.edge - tuning_.centre)) *
					     regionWeight(i % cols, i / cols, cols, rows);
			sum += weight * std::max(map[i], tuning_.minMotion);
			weights += weight;
		}
		return weights > 0 ? sum / weights : tuning_.minMotion;
	}

	bool ready_ = false;
	Tuning tuning_{};
	bool weighted_ = false;
	Regions regions_{};
	std::vector<Face> faces_;
	Rect tap_{};
	std::vector<float> net_;
	std::vector<float> previous_; /* RGB of the previous grid, 0 to 1 */
	double previousTet_ = 0;
	double time_ = 0;
	std::array<float, 3> history_{};
	unsigned int count_ = 0;
	double speed_ = -1;
};

} /* namespace libcamera::ipa::camss::google */
