/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Client of the original stock tintless library: cameras/isp/android/3a/
 * probe-still-tintless.c, with the connection as its standard input and output
 * (a52q-3a-tintless@.service). It takes the shading mesh of the tuning and the
 * tintless statistics of a frame, and returns the mesh with the colour cast of
 * the lens for this light removed.
 *
 * A connection is one instance of the algorithm. As with Stock3aClient, any
 * error closes it.
 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace libcamera::ipa::camss {

class TintlessClient
{
public:
	static constexpr unsigned int kNodes = 221;
	/* R, Gr, Gb and B gains */
	using Mesh = std::array<std::array<float, kNodes>, 4>;

	/* The tuning's lens shading of a sensor mode, in the sensor's pixels */
	struct Shading {
		Mesh mesh;
		std::array<uint32_t, 2> size, subgrid, offset;
		uint32_t scale;
		/* Stock takes statistics from a level of 1 up to the first lux index, 4 from the second */
		std::array<double, 2> lux;
	};

	~TintlessClient() { close(); }

	bool connect(const char *path = "/run/a52q-3a/tintless.sock");
	bool connected() const { return fd_ >= 0; }
	int fd() const { return fd_; }
	bool busy() const { return busy_; }

	/*
	 * \a stats is what tintlessStats() returns. With \a history the results
	 * change smoothly from frame to frame, as in stock's viewfinder; stock
	 * makes a photo's table in one call without.
	 */
	bool submit(double lux, const std::vector<uint8_t> &stats, bool history,
		    const Shading &shading);
	/* The mesh, once it has arrived whole. Does not block. */
	std::optional<Mesh> receive();
	/* As receive(), but waits. */
	std::optional<Mesh> wait(int timeoutMs);
	void close();

private:
	bool send(const void *data, size_t size);

	int fd_ = -1;
	bool busy_ = false;
	std::array<uint8_t, 4 + sizeof(Mesh)> reply_;
	size_t received_ = 0;
};

/* The regions of the kernel's tintless BG block (0x8005), empty if it is not one */
std::vector<uint8_t> tintlessStats(const uint8_t *block, size_t size);

} /* namespace libcamera::ipa::camss */
