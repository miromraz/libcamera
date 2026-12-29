/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2023, Collabora Ltd.
 *     Author: Nicolas Dufresne <nicolas.dufresne@collabora.com>
 *
 * GStreamer Camera Controls
 */

#pragma once

#include <memory>

#include <libcamera/camera.h>
#include <libcamera/controls.h>

#include "gstlibcamerasrc.h"

namespace libcamera {

class GstCameraControls
{
public:
	static void installProperties(GObjectClass *klass, int lastProp);

	bool getProperty(guint propId, GValue *value, GParamSpec *pspec);
	bool setProperty(guint propId, const GValue *value, GParamSpec *pspec);

	void setCamera(const std::shared_ptr<libcamera::Camera> &cam);

	libcamera::ControlList initialControls(const libcamera::ControlList &defaults) const;
	void applyControls(libcamera::ControlList &controls);
	void readMetadata(const libcamera::ControlList &metadata);

private:
	/* Supported controls and limits of camera. */
	ControlInfoMap capabilities_;
	/* Pending user controls, consumed by the first request. */
	ControlList controls_;
	/* Explicit properties persist across starts; metadata never changes them. */
	ControlList explicit_;
	/* Accumulator of all controls ever set and metadata returned by camera */
	ControlList controls_acc_;
};

} /* namespace libcamera */
