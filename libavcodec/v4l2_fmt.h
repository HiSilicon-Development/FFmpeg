/*
 * V4L2 format helper functions
 *
 * Copyright (C) 2017 Alexis Ballier <aballier@gentoo.org>
 * Copyright (C) 2017 Jorge Ramirez <jorge.ramirez-ortiz@linaro.org>
 *
 * This file is part of FFmpeg.
 *
 * FFmpeg is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * FFmpeg is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with FFmpeg; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA
 */

#ifndef AVCODEC_V4L2_FMT_H
#define AVCODEC_V4L2_FMT_H

#include <stdint.h>
#include <linux/videodev2.h>
#include "libavutil/pixfmt.h"
#include "codec_id.h"

/* Private compressed OUTPUT ABI; usable with older userspace headers. */
#ifndef V4L2_PIX_FMT_HISTB_RV30
#define V4L2_PIX_FMT_HISTB_RV30 v4l2_fourcc('H', 'R', '3', '0')
#endif

/* Transfer-function extension shared with the MSO9385 kernel UAPI. */
#ifndef V4L2_XFER_FUNC_ARIB_STD_B67
#define V4L2_XFER_FUNC_ARIB_STD_B67 8
#endif

static inline uint32_t v4l2_format_fourcc(const struct v4l2_format *fmt)
{
    return V4L2_TYPE_IS_MULTIPLANAR(fmt->type) ?
           fmt->fmt.pix_mp.pixelformat : fmt->fmt.pix.pixelformat;
}

enum AVPixelFormat ff_v4l2_format_v4l2_to_avfmt(uint32_t v4l2_fmt, enum AVCodecID avcodec);
enum AVCodecID ff_v4l2_format_v4l2_to_avcodec(uint32_t v4l2_fmt);
uint32_t ff_v4l2_format_avfmt_to_v4l2(enum AVPixelFormat avfmt);

#endif /* AVCODEC_V4L2_FMT_H*/
