/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * NV12 frames whose chroma does not start at stride * height are described to
 * GStreamer by their FrameBuffer planes (gstlibcameralayout.h).
 */

#include <iostream>
#include <string.h>
#include <vector>

#include "gstlibcameralayout.h"
#include "test.h"

using namespace libcamera;

class GstPlaneLayoutTest : public Test
{
protected:
	int init() override
	{
		gst_init(nullptr, nullptr);
		return TestPass;
	}

	int run() override
	{
		/* IPE preview: 1440x1080, stride 1536, chroma after 1088 lines */
		if (check(1440, 1080, 1536, 1536 * 1088, 1536 * 544))
			return TestFail;
		/* 1920x1080 in 1088 lines, as Venus lays it out */
		if (check(1920, 1080, 1920, 1920 * 1088, 1920 * 544))
			return TestFail;
		/* N9's 1920x1088: unpadded */
		if (check(1920, 1088, 1920, 1920 * 1088, 1920 * 544))
			return TestFail;

		/* One FrameBuffer plane for two video planes: left alone */
		GstVideoInfo info;
		gst_video_info_set_format(&info, GST_VIDEO_FORMAT_NV12, 640, 480);
		std::vector<FrameBuffer::Plane> one(1);
		one[0].length = 640 * 720;
		gst_libcamera_apply_plane_offsets(&info, one);
		if (GST_VIDEO_INFO_PLANE_OFFSET(&info, 1) != 640 * 480)
			return TestFail;

		return TestPass;
	}

private:
	/* Read the first chroma line back through the video meta. */
	int check(guint width, guint height, gint stride, gsize lumaSize, gsize chromaSize)
	{
		GstVideoInfo info;
		gst_video_info_set_format(&info, GST_VIDEO_FORMAT_NV12, width, height);
		info.stride[0] = stride;
		info.stride[1] = stride;
		info.offset[1] = stride * height;

		std::vector<FrameBuffer::Plane> planes(2);
		planes[0].offset = 0;
		planes[0].length = lumaSize;
		planes[1].offset = lumaSize;
		planes[1].length = chromaSize;
		gst_libcamera_apply_plane_offsets(&info, planes);

		GstBuffer *buffer = gst_buffer_new_allocate(nullptr, lumaSize + chromaSize, nullptr);
		gst_buffer_memset(buffer, 0, 0x10, lumaSize);
		gst_buffer_memset(buffer, lumaSize, 0x80, chromaSize);
		gst_buffer_add_video_meta_full(buffer, GST_VIDEO_FRAME_FLAG_NONE,
					       GST_VIDEO_FORMAT_NV12, width, height, 2,
					       info.offset, info.stride);

		GstVideoFrame frame;
		bool ok = gst_video_frame_map(&frame, &info, buffer, GST_MAP_READ);
		if (ok) {
			const guint8 *c = static_cast<const guint8 *>(
				GST_VIDEO_FRAME_PLANE_DATA(&frame, 1));
			const guint8 *y = static_cast<const guint8 *>(
				GST_VIDEO_FRAME_PLANE_DATA(&frame, 0));
			ok = c - y == static_cast<ptrdiff_t>(lumaSize) && c[0] == 0x80 &&
			     c[width - 1] == 0x80 && GST_VIDEO_FRAME_PLANE_STRIDE(&frame, 1) == stride;
			gst_video_frame_unmap(&frame);
		}
		gst_buffer_unref(buffer);

		if (!ok)
			std::cerr << "layout " << width << "x" << height << " wrong" << std::endl;
		return ok ? 0 : 1;
	}
};

TEST_REGISTER(GstPlaneLayoutTest)
