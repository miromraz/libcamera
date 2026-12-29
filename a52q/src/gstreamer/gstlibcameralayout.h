/* SPDX-License-Identifier: LGPL-2.1-or-later */
/* Plane layout of a FrameBuffer as GStreamer sees it */

#pragma once

#include <libcamera/base/span.h>

#include <libcamera/framebuffer.h>

#include <gst/video/video.h>

/*
 * The GstBuffer of a frame holds its planes back to back (see FrameWrap), so
 * a video plane starts after the lengths of the planes before it. That is not
 * always stride * height: a producer may pad the lines of a plane (NV12
 * 1440x1080 with chroma after 1088 lines). Formats whose video planes are not
 * the FrameBuffer's keep the offsets of \a info.
 */
static inline void
gst_libcamera_apply_plane_offsets(GstVideoInfo *info,
				  libcamera::Span<const libcamera::FrameBuffer::Plane> planes)
{
	if (planes.size() != GST_VIDEO_INFO_N_PLANES(info))
		return;

	gsize offset = 0;
	for (guint i = 0; i < planes.size(); i++) {
		info->offset[i] = offset;
		offset += planes[i].length;
	}
}
