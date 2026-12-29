/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Controls at camera start and at the first request, without camera hardware. */

#include <array>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#include <gst/gst.h>

#include <libcamera/control_ids.h>
#include <libcamera/controls.h>

#include "libcamera/internal/byte_stream_buffer.h"
#include "libcamera/internal/control_serializer.h"

#include "gstlibcamera-controls.h"

using namespace libcamera;

static bool setBoolean(GstCameraControls &controls, unsigned int id, bool value)
{
	GValue property = G_VALUE_INIT;
	g_value_init(&property, G_TYPE_BOOLEAN);
	g_value_set_boolean(&property, value);
	bool ok = controls.setProperty(id, &property, nullptr);
	g_value_unset(&property);
	return ok;
}

static bool setExposure(GstCameraControls &controls, int exposure)
{
	GValue property = G_VALUE_INIT;
	g_value_init(&property, G_TYPE_INT);
	g_value_set_int(&property, exposure);
	bool ok = controls.setProperty(controls::EXPOSURE_TIME, &property, nullptr);
	g_value_unset(&property);
	return ok;
}

static bool setGains(GstCameraControls &controls, float red, float blue)
{
	GValue property = G_VALUE_INIT;
	g_value_init(&property, GST_TYPE_ARRAY);
	for (float gain : { red, blue }) {
		GValue entry = G_VALUE_INIT;
		g_value_init(&entry, G_TYPE_FLOAT);
		g_value_set_float(&entry, gain);
		gst_value_array_append_value(&property, &entry);
		g_value_unset(&entry);
	}
	bool ok = controls.setProperty(controls::COLOUR_GAINS, &property, nullptr);
	g_value_unset(&property);
	return ok;
}

static bool hasGains(const ControlList &controls, float red, float blue)
{
	auto gains = controls.get(controls::ColourGains);
	return gains && (*gains)[0] == red && (*gains)[1] == blue;
}

static bool check(bool condition, const char *message)
{
	if (!condition)
		std::cerr << message << std::endl;
	return condition;
}

static bool roundTrip(const ControlList &input, ControlList *output)
{
	ControlSerializer proxy(ControlSerializer::Role::Proxy);
	ControlSerializer worker(ControlSerializer::Role::Worker);
	std::vector<uint8_t> data(ControlSerializer::binarySize(input));
	ByteStreamBuffer writer(data.data(), data.size());
	if (proxy.serialize(input, writer) || writer.overflow())
		return false;
	ByteStreamBuffer reader(static_cast<const uint8_t *>(data.data()), data.size());
	*output = worker.deserialize<ControlList>(reader);
	return !reader.overflow();
}

/* Dynamic Rectangle arrays must stay nested on both sides of the property. */
static bool focusWindows()
{
	GstCameraControls properties;
	GValue value = G_VALUE_INIT;
	g_value_init(&value, GST_TYPE_ARRAY);
	const std::array<Rectangle, 2> rects{ Rectangle(0, 376, 1008, 568),
					      Rectangle(3024, 2080, 1008, 568) };
	for (const Rectangle &rect : rects) {
		GValue window = G_VALUE_INIT;
		g_value_init(&window, GST_TYPE_ARRAY);
		for (int pixel : { rect.x, rect.y, int(rect.width), int(rect.height) }) {
			GValue component = G_VALUE_INIT;
			g_value_init(&component, G_TYPE_INT);
			g_value_set_int(&component, pixel);
			gst_value_array_append_and_take_value(&window, &component);
		}
		gst_value_array_append_and_take_value(&value, &window);
	}

	bool ok = properties.setProperty(controls::AF_WINDOWS, &value, nullptr);
	ControlList request(controls::controls), decoded;
	properties.applyControls(request);
	ok = ok && roundTrip(request, &decoded);
	auto windows = decoded.get(controls::AfWindows);
	ok = ok && windows && windows->size() == 2 &&
	     (*windows)[0] == rects[0] && (*windows)[1] == rects[1];
	GValue reported = G_VALUE_INIT;
	g_value_init(&reported, GST_TYPE_ARRAY);
	ok = ok && properties.getProperty(controls::AF_WINDOWS, &reported, nullptr) &&
	     gst_value_array_get_size(&reported) == 2 &&
	     GST_VALUE_HOLDS_ARRAY(gst_value_array_get_value(&reported, 0)) &&
	     gst_value_compare(&reported, &value) == GST_VALUE_EQUAL;
	g_value_unset(&reported);
	g_value_unset(&value);
	if (!ok)
		return false;

	/* Empty arrays, used to clear AF windows, must also survive the IPA. */
	g_value_init(&value, GST_TYPE_ARRAY);
	ok = properties.setProperty(controls::AF_WINDOWS, &value, nullptr);
	g_value_unset(&value);
	request.clear();
	properties.applyControls(request);
	ok = ok && roundTrip(request, &decoded);
	windows = decoded.get(controls::AfWindows);
	return ok && windows && windows->empty();
}

int main(int argc, char **argv)
{
	/* Run separately: the production decoder must reject the old untyped list. */
	if (argc == 2 && std::string(argv[1]) == "--untyped-negative") {
		ControlList untyped;
		const std::array<float, 2> gains{ 2.0f, 2.0f };
		untyped.set(controls::AwbEnable, false);
		untyped.set(controls::ColourGains, Span<const float, 2>(gains));
		const std::array<int64_t, 2> duration{ 33333, 33333 };
		untyped.set(controls::FrameDurationLimits, Span<const int64_t, 2>(duration));
		ControlList output;
		roundTrip(untyped, &output);
		return EXIT_FAILURE;
	}

	gst_init(&argc, &argv);
	if (!check(focusWindows(), "AfWindows property or IPA round trip failed"))
		return EXIT_FAILURE;
	GstCameraControls properties;
	ControlList empty(controls::controls);
	if (!check(properties.initialControls(empty).empty(),
		   "No explicit properties must produce no initial controls"))
		return EXIT_FAILURE;

	ControlList defaults(controls::controls);
	const std::array<int64_t, 2> duration{ 33333, 33333 };
	defaults.set(controls::FrameDurationLimits, Span<const int64_t, 2>(duration));
	defaults.set(controls::ExposureTime, 10000);

	if (!setBoolean(properties, controls::AWB_ENABLE, false) ||
	    !setGains(properties, 1.75f, 1.5f) || !setExposure(properties, 3500))
		return EXIT_FAILURE;

	ControlList initial = properties.initialControls(defaults);
	if (!check(initial.get(controls::AwbEnable) == false &&
		   hasGains(initial, 1.75f, 1.5f),
		   "Manual colour properties did not reach initial controls") ||
	    !check(initial.get(controls::ExposureTime) == 3500,
		   "Explicit properties must override negotiated defaults") ||
	    !check(initial.get(controls::FrameDurationLimits) &&
		   (*initial.get(controls::FrameDurationLimits))[0] == duration[0] &&
		   (*initial.get(controls::FrameDurationLimits))[1] == duration[1],
		   "Frame-duration negotiation was lost") ||
	    !check(defaults.get(controls::ExposureTime) == 10000 &&
		   !defaults.contains(controls::COLOUR_GAINS),
		   "The negotiated defaults were modified"))
		return EXIT_FAILURE;

	ControlList decoded;
	if (!check(initial.idMap() == &controls::controls && roundTrip(initial, &decoded),
		   "Initial controls did not survive the production IPA serializer") ||
	    !check(decoded.idMap() == &controls::controls &&
		   decoded.get(controls::AwbEnable) == false &&
		   hasGains(decoded, 1.75f, 1.5f) &&
		   decoded.get(controls::FrameDurationLimits) &&
		   (*decoded.get(controls::FrameDurationLimits))[0] == duration[0] &&
		   (*decoded.get(controls::FrameDurationLimits))[1] == duration[1],
		   "Serialized manual colour or frame duration was lost"))
		return EXIT_FAILURE;

	/* Taking another snapshot must not consume the first request's controls. */
	if (!check(hasGains(properties.initialControls(defaults), 1.75f, 1.5f),
		   "An initial snapshot consumed the pending controls"))
		return EXIT_FAILURE;

	ControlList firstRequest(controls::controls);
	firstRequest.set(controls::ExposureTime, 2500);
	properties.applyControls(firstRequest);
	if (!check(firstRequest.get(controls::AwbEnable) == false &&
		   hasGains(firstRequest, 1.75f, 1.5f),
		   "Manual colour properties did not reach the first request") ||
	    !check(firstRequest.get(controls::ExposureTime) == 2500,
		   "Existing first-request controls must retain their merge policy") ||
	    !check(hasGains(properties.initialControls(empty), 1.75f, 1.5f),
		   "Explicit controls were lost after the first request"))
		return EXIT_FAILURE;
	ControlList nextRequest(controls::controls);
	properties.applyControls(nextRequest);
	if (!check(nextRequest.empty(), "Pending controls were not consumed"))
		return EXIT_FAILURE;

	/* Metadata is readable, but is never used as an explicit startup value. */
	GstCameraControls colourOnly;
	if (!setBoolean(colourOnly, controls::AWB_ENABLE, false) ||
	    !setGains(colourOnly, 1.75f, 1.5f))
		return EXIT_FAILURE;
	ControlList colourRequest(controls::controls);
	colourOnly.applyControls(colourRequest);
	ControlList metadata(controls::controls);
	const std::array<float, 2> reportedGains{ 9.0f, 9.0f };
	metadata.set(controls::ColourGains, Span<const float, 2>(reportedGains));
	metadata.set(controls::ExposureTime, 88000);
	colourOnly.readMetadata(metadata);
	GValue reported = G_VALUE_INIT;
	g_value_init(&reported, G_TYPE_INT);
	bool readable = colourOnly.getProperty(controls::EXPOSURE_TIME, &reported, nullptr);
	bool reportedExposure = readable && g_value_get_int(&reported) == 88000;
	g_value_unset(&reported);
	ControlList afterMetadata = colourOnly.initialControls(empty);
	if (!check(reportedExposure && hasGains(afterMetadata, 1.75f, 1.5f) &&
		   !afterMetadata.contains(controls::EXPOSURE_TIME),
		   "Metadata was replayed as explicit startup controls"))
		return EXIT_FAILURE;

	/* A later property change must be available to a renegotiated start. */
	if (!setBoolean(properties, controls::AWB_ENABLE, false) ||
	    !setGains(properties, 2.0f, 1.25f))
		return EXIT_FAILURE;
	ControlList renegotiated = properties.initialControls(defaults);
	ControlList restartedRequest(controls::controls);
	properties.applyControls(restartedRequest);
	if (!check(hasGains(renegotiated, 2.0f, 1.25f) &&
		   hasGains(restartedRequest, 2.0f, 1.25f),
		   "Updated properties did not reach restart and its first request") ||
	    !check(hasGains(initial, 1.75f, 1.5f),
		   "A later property changed an earlier snapshot"))
		return EXIT_FAILURE;

	std::cout << "Initial controls, production serialization and first-request controls passed" << std::endl;
	return EXIT_SUCCESS;
}
