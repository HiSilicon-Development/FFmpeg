/*
 * V4L2 mem2mem encoders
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

#include "config.h"

#include <stdlib.h>
#include <linux/videodev2.h>
#if HAVE_LINUX_HISTB_VENC_H
#include <linux/histb-venc.h>
#endif
#include <sys/ioctl.h>
#include <search.h>
#include "encode.h"
#include "libavcodec/avcodec.h"
#include "libavutil/pixdesc.h"
#include "libavutil/pixfmt.h"
#include "libavutil/opt.h"
#include "libavutil/hwcontext_v4l2request.h"
#include "codec_internal.h"
#include "profiles.h"
#include "hwconfig.h"
#include "v4l2_context.h"
#include "v4l2_m2m.h"
#include "v4l2_fmt.h"

#define MPEG_CID(x) V4L2_CID_MPEG_VIDEO_##x
#define MPEG_VIDEO(x) V4L2_MPEG_VIDEO_##x

static inline int v4l2_set_timeperframe(V4L2m2mContext *s, unsigned int num, unsigned int den)
{
    struct v4l2_streamparm parm = { 0 };

    parm.type = V4L2_TYPE_IS_MULTIPLANAR(s->output.type) ? V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE : V4L2_BUF_TYPE_VIDEO_OUTPUT;
    parm.parm.output.timeperframe.denominator = den;
    parm.parm.output.timeperframe.numerator = num;

    if (ioctl(s->fd, VIDIOC_S_PARM, &parm) < 0) {
        int ret = AVERROR(errno);

        av_log(s->avctx, AV_LOG_ERROR,
               "Failed to set timeperframe: %s\n", strerror(errno));
        return ret;
    }

    return 0;
}

static int v4l2_set_ext_ctrls(V4L2m2mContext *s, struct v4l2_ext_control *controls,
                              unsigned int count, const char *name, int log_warning)
{
    struct v4l2_ext_controls ctrls = {
        .ctrl_class = V4L2_CTRL_CLASS_MPEG,
        .controls = controls,
        .count = count,
    };

    if (ioctl(s->fd, VIDIOC_S_EXT_CTRLS, &ctrls) < 0) {
        int ret = AVERROR(errno);

        av_log(s->avctx, log_warning || ret != AVERROR(EINVAL) ? AV_LOG_WARNING : AV_LOG_DEBUG,
               "Failed to set %s: %s\n", name, av_err2str(ret));
        return ret;
    }
    if (count == 1)
        av_log(s->avctx, AV_LOG_DEBUG, "Encoder: %s = %d\n", name, controls[0].value);
    else
        av_log(s->avctx, AV_LOG_DEBUG, "Encoder: set %s\n", name);
    return 0;
}

static inline int v4l2_set_ext_ctrl(V4L2m2mContext *s, unsigned int id, int value,
                                   const char *name, int log_warning)
{
    struct v4l2_ext_control control = { .id = id, .value = value };

    return v4l2_set_ext_ctrls(s, &control, 1, name, log_warning);
}

static inline int v4l2_get_ext_ctrl(V4L2m2mContext *s, unsigned int id, signed int *value, const char *name, int log_warning)
{
    struct v4l2_ext_controls ctrls = { { 0 } };
    struct v4l2_ext_control ctrl = { 0 };
    int ret;

    /* set ctrls */
    ctrls.ctrl_class = V4L2_CTRL_CLASS_MPEG;
    ctrls.controls = &ctrl;
    ctrls.count = 1;

    /* set ctrl*/
    ctrl.id = id ;

    ret = ioctl(s->fd, VIDIOC_G_EXT_CTRLS, &ctrls);
    if (ret < 0) {
        av_log(s->avctx, log_warning || errno != EINVAL ? AV_LOG_WARNING : AV_LOG_DEBUG,
               "Failed to get %s\n", name);
        return ret;
    }

    *value = ctrl.value;

    return 0;
}

static int v4l2_h264_profile_from_ff(int p)
{
    static const struct h264_profile  {
        unsigned int ffmpeg_val;
        unsigned int v4l2_val;
    } profile[] = {
        { AV_PROFILE_H264_CONSTRAINED_BASELINE, MPEG_VIDEO(H264_PROFILE_CONSTRAINED_BASELINE) },
        { AV_PROFILE_H264_HIGH_444_PREDICTIVE, MPEG_VIDEO(H264_PROFILE_HIGH_444_PREDICTIVE) },
        { AV_PROFILE_H264_HIGH_422_INTRA, MPEG_VIDEO(H264_PROFILE_HIGH_422_INTRA) },
        { AV_PROFILE_H264_HIGH_444_INTRA, MPEG_VIDEO(H264_PROFILE_HIGH_444_INTRA) },
        { AV_PROFILE_H264_HIGH_10_INTRA, MPEG_VIDEO(H264_PROFILE_HIGH_10_INTRA) },
        { AV_PROFILE_H264_HIGH_422, MPEG_VIDEO(H264_PROFILE_HIGH_422) },
        { AV_PROFILE_H264_BASELINE, MPEG_VIDEO(H264_PROFILE_BASELINE) },
        { AV_PROFILE_H264_EXTENDED, MPEG_VIDEO(H264_PROFILE_EXTENDED) },
        { AV_PROFILE_H264_HIGH_10, MPEG_VIDEO(H264_PROFILE_HIGH_10) },
        { AV_PROFILE_H264_MAIN, MPEG_VIDEO(H264_PROFILE_MAIN) },
        { AV_PROFILE_H264_HIGH, MPEG_VIDEO(H264_PROFILE_HIGH) },
    };
    int i;

    for (i = 0; i < FF_ARRAY_ELEMS(profile); i++) {
        if (profile[i].ffmpeg_val == p)
            return profile[i].v4l2_val;
    }
    return AVERROR(EINVAL);
}

static int v4l2_set_level(V4L2m2mContext *s, unsigned int id, const char *name,
                          const uint8_t *level_idcs, unsigned int count)
{
    int level = s->avctx->level;

    if (level == AV_LEVEL_UNKNOWN)
        return 0;

    for (unsigned int i = 0; i < count; i++)
        if (level == level_idcs[i])
            return v4l2_set_ext_ctrl(s, id, i, name, 1);

    av_log(s->avctx, AV_LOG_ERROR, "Invalid %s %d\n", name, level);
    return AVERROR(EINVAL);
}

static int v4l2_set_h264_codec_controls(V4L2m2mContext *s)
{
    static const uint8_t level_idcs[] = {
        [MPEG_VIDEO(H264_LEVEL_1_0)] = 10,
        [MPEG_VIDEO(H264_LEVEL_1B)]  = 9,
        [MPEG_VIDEO(H264_LEVEL_1_1)] = 11,
        [MPEG_VIDEO(H264_LEVEL_1_2)] = 12,
        [MPEG_VIDEO(H264_LEVEL_1_3)] = 13,
        [MPEG_VIDEO(H264_LEVEL_2_0)] = 20,
        [MPEG_VIDEO(H264_LEVEL_2_1)] = 21,
        [MPEG_VIDEO(H264_LEVEL_2_2)] = 22,
        [MPEG_VIDEO(H264_LEVEL_3_0)] = 30,
        [MPEG_VIDEO(H264_LEVEL_3_1)] = 31,
        [MPEG_VIDEO(H264_LEVEL_3_2)] = 32,
        [MPEG_VIDEO(H264_LEVEL_4_0)] = 40,
        [MPEG_VIDEO(H264_LEVEL_4_1)] = 41,
        [MPEG_VIDEO(H264_LEVEL_4_2)] = 42,
        [MPEG_VIDEO(H264_LEVEL_5_0)] = 50,
        [MPEG_VIDEO(H264_LEVEL_5_1)] = 51,
        [MPEG_VIDEO(H264_LEVEL_5_2)] = 52,
        [MPEG_VIDEO(H264_LEVEL_6_0)] = 60,
        [MPEG_VIDEO(H264_LEVEL_6_1)] = 61,
        [MPEG_VIDEO(H264_LEVEL_6_2)] = 62,
    };
    AVCodecContext *avctx = s->avctx;
    const V4L2m2mPriv *priv = s->priv;
    struct v4l2_ext_control controls[2] = { 0 };
    unsigned int count = 0;
    const char *name = "H.264 profile";
    int ret;

    if (avctx->profile != AV_PROFILE_UNKNOWN) {
        int profile = v4l2_h264_profile_from_ff(avctx->profile);

        if (profile < 0) {
            av_log(avctx, AV_LOG_ERROR, "Invalid or unmapped H.264 profile %d\n", avctx->profile);
            return profile;
        }
        controls[count++] = (struct v4l2_ext_control) {
            .id = MPEG_CID(H264_PROFILE), .value = profile,
        };
    }

    /* MFE validates profile and entropy together and picks a default coder
     * when the profile changes by itself. */
    if (priv->coder >= 0) {
        name = count ? "H.264 profile and entropy coder" : "H.264 entropy coder";
        controls[count++] = (struct v4l2_ext_control) {
            .id = MPEG_CID(H264_ENTROPY_MODE), .value = priv->coder,
        };
    }
    if (count) {
        ret = v4l2_set_ext_ctrls(s, controls, count, name, 1);
        if (ret < 0)
            return ret;
    }

    return v4l2_set_level(s, MPEG_CID(H264_LEVEL), "H.264 level",
                          level_idcs, FF_ARRAY_ELEMS(level_idcs));
}

static int v4l2_set_hevc_codec_controls(V4L2m2mContext *s)
{
    AVCodecContext *avctx = s->avctx;
#if defined(V4L2_CID_MPEG_VIDEO_HEVC_PROFILE) && defined(V4L2_CID_MPEG_VIDEO_HEVC_LEVEL)
    static const uint8_t level_idcs[] = {
        [MPEG_VIDEO(HEVC_LEVEL_1)]   = 30,
        [MPEG_VIDEO(HEVC_LEVEL_2)]   = 60,
        [MPEG_VIDEO(HEVC_LEVEL_2_1)] = 63,
        [MPEG_VIDEO(HEVC_LEVEL_3)]   = 90,
        [MPEG_VIDEO(HEVC_LEVEL_3_1)] = 93,
        [MPEG_VIDEO(HEVC_LEVEL_4)]   = 120,
        [MPEG_VIDEO(HEVC_LEVEL_4_1)] = 123,
        [MPEG_VIDEO(HEVC_LEVEL_5)]   = 150,
        [MPEG_VIDEO(HEVC_LEVEL_5_1)] = 153,
        [MPEG_VIDEO(HEVC_LEVEL_5_2)] = 156,
        [MPEG_VIDEO(HEVC_LEVEL_6)]   = 180,
        [MPEG_VIDEO(HEVC_LEVEL_6_1)] = 183,
        [MPEG_VIDEO(HEVC_LEVEL_6_2)] = 186,
    };

    if (avctx->profile != AV_PROFILE_UNKNOWN) {
        int profile, ret;

        switch (avctx->profile) {
        case AV_PROFILE_HEVC_MAIN:               profile = MPEG_VIDEO(HEVC_PROFILE_MAIN);               break;
        case AV_PROFILE_HEVC_MAIN_10:            profile = MPEG_VIDEO(HEVC_PROFILE_MAIN_10);            break;
        case AV_PROFILE_HEVC_MAIN_STILL_PICTURE: profile = MPEG_VIDEO(HEVC_PROFILE_MAIN_STILL_PICTURE); break;
        default:
            av_log(avctx, AV_LOG_ERROR, "Invalid or unmapped HEVC profile %d\n", avctx->profile);
            return AVERROR(EINVAL);
        }
        ret = v4l2_set_ext_ctrl(s, MPEG_CID(HEVC_PROFILE), profile, "HEVC profile", 1);
        if (ret < 0)
            return ret;
    }

    return v4l2_set_level(s, MPEG_CID(HEVC_LEVEL), "HEVC level",
                          level_idcs, FF_ARRAY_ELEMS(level_idcs));
#else
    if (avctx->profile != AV_PROFILE_UNKNOWN || avctx->level != AV_LEVEL_UNKNOWN) {
        av_log(avctx, AV_LOG_ERROR, "V4L2 headers lack HEVC profile and level controls\n");
        return AVERROR(ENOSYS);
    }
    return 0;
#endif
}

static inline int v4l2_mpeg4_profile_from_ff(int p)
{
    static const struct mpeg4_profile {
        unsigned int ffmpeg_val;
        unsigned int v4l2_val;
    } profile[] = {
        { AV_PROFILE_MPEG4_ADVANCED_CODING, MPEG_VIDEO(MPEG4_PROFILE_ADVANCED_CODING_EFFICIENCY) },
        { AV_PROFILE_MPEG4_ADVANCED_SIMPLE, MPEG_VIDEO(MPEG4_PROFILE_ADVANCED_SIMPLE) },
        { AV_PROFILE_MPEG4_SIMPLE_SCALABLE, MPEG_VIDEO(MPEG4_PROFILE_SIMPLE_SCALABLE) },
        { AV_PROFILE_MPEG4_SIMPLE, MPEG_VIDEO(MPEG4_PROFILE_SIMPLE) },
        { AV_PROFILE_MPEG4_CORE, MPEG_VIDEO(MPEG4_PROFILE_CORE) },
    };
    int i;

    for (i = 0; i < FF_ARRAY_ELEMS(profile); i++) {
        if (profile[i].ffmpeg_val == p)
            return profile[i].v4l2_val;
    }
    return AVERROR(ENOENT);
}

static int v4l2_check_b_frame_support(V4L2m2mContext *s)
{
    if (s->avctx->max_b_frames)
        av_log(s->avctx, AV_LOG_WARNING, "Encoder does not support b-frames yet\n");

    v4l2_set_ext_ctrl(s, MPEG_CID(B_FRAMES), 0, "number of B-frames", 0);
    v4l2_get_ext_ctrl(s, MPEG_CID(B_FRAMES), &s->avctx->max_b_frames, "number of B-frames", 0);
    if (s->avctx->max_b_frames == 0)
        return 0;

    avpriv_report_missing_feature(s->avctx, "DTS/PTS calculation for V4L2 encoding");

    return AVERROR_PATCHWELCOME;
}

static inline void v4l2_subscribe_eos_event(V4L2m2mContext *s)
{
    struct v4l2_event_subscription sub;

    memset(&sub, 0, sizeof(sub));
    sub.type = V4L2_EVENT_EOS;
    if (ioctl(s->fd, VIDIOC_SUBSCRIBE_EVENT, &sub) < 0)
        av_log(s->avctx, AV_LOG_WARNING,
               "the v4l2 driver does not support end of stream VIDIOC_SUBSCRIBE_EVENT\n");
}

static void v4l2_get_encoded_size(const V4L2m2mContext *s, int *width, int *height)
{
    const struct v4l2_format *fmt = &s->capture.format;

    if (V4L2_TYPE_IS_MULTIPLANAR(fmt->type)) {
        *width  = fmt->fmt.pix_mp.width;
        *height = fmt->fmt.pix_mp.height;
    } else {
        *width  = fmt->fmt.pix.width;
        *height = fmt->fmt.pix.height;
    }
    if (!*width)
        *width = s->avctx->width;
    if (!*height)
        *height = s->avctx->height;
}

static int v4l2_set_slices(V4L2m2mContext *s, int max_bytes)
{
    AVCodecContext *avctx = s->avctx;
    struct v4l2_ext_control controls[2] = {
        { .id = MPEG_CID(MULTI_SLICE_MODE) },
    };

    if (max_bytes > 0) {
        struct v4l2_querymenu menu = {
            .id    = MPEG_CID(MULTI_SLICE_MODE),
            .index = MPEG_VIDEO(MULTI_SLICE_MODE_MAX_BYTES),
        };

        if (avctx->slices > 1) {
            av_log(avctx, AV_LOG_ERROR, "Set either slices or slice_max_bytes, not both\n");
            return AVERROR(EINVAL);
        }
        if (ioctl(s->fd, VIDIOC_QUERYMENU, &menu) < 0) {
            int ret = AVERROR(errno);

            if (ret == AVERROR(EINVAL) || ret == AVERROR(ENOTTY)) {
                av_log(avctx, AV_LOG_ERROR, "Encoder does not support byte-limited slices\n");
                return AVERROR(ENOSYS);
            }
            return ret;
        }
        controls[0].value = menu.index;
        controls[1].id = MPEG_CID(MULTI_SLICE_MAX_BYTES);
        controls[1].value = max_bytes;
    } else if (avctx->slices > 1) {
        int width, height, rows;
        int row_shift = avctx->codec_id == AV_CODEC_ID_HEVC ? 5 : 4;

        v4l2_get_encoded_size(s, &width, &height);
        rows = AV_CEIL_RSHIFT(height, row_shift);

        /* V4L2 counts all 16x16 macroblocks in each encoded MB/CTU row. */
        controls[0].value = MPEG_VIDEO(MULTI_SLICE_MODE_MAX_MB);
        controls[1].id = MPEG_CID(MULTI_SLICE_MAX_MB);
        controls[1].value = (1 + (rows - 1) / avctx->slices) *
                            (1 << (row_shift - 4)) * AV_CEIL_RSHIFT(width, 4);
    } else {
        return 0;
    }

    return v4l2_set_ext_ctrls(s, controls, FF_ARRAY_ELEMS(controls),
                              "slice limits", 1);
}

static int v4l2_set_sar(V4L2m2mContext *s)
{
    AVRational sar = s->avctx->sample_aspect_ratio;
    struct v4l2_queryctrl query = { .id = MPEG_CID(H264_VUI_SAR_ENABLE) };
    struct v4l2_ext_control controls[4] = {
        { .id = MPEG_CID(H264_VUI_EXT_SAR_WIDTH) },
        { .id = MPEG_CID(H264_VUI_EXT_SAR_HEIGHT) },
        { .id = MPEG_CID(H264_VUI_SAR_IDC),
          .value = MPEG_VIDEO(H264_VUI_SAR_IDC_EXTENDED) },
        { .id = MPEG_CID(H264_VUI_SAR_ENABLE), .value = 1 },
    };

    if (sar.num <= 0 || sar.den <= 0)
        return 0;
    if (s->avctx->codec_id == AV_CODEC_ID_HEVC) {
        struct v4l2_capability cap;

        /* These H.264 control IDs also configure HEVC on HiSTB. */
        if (ioctl(s->fd, VIDIOC_QUERYCAP, &cap) < 0)
            return AVERROR(errno);
        if (strcmp((const char *)cap.driver, "histb-venc"))
            return 0;
    } else {
        if (ioctl(s->fd, VIDIOC_QUERYCTRL, &query) < 0) {
            if (errno == EINVAL || errno == ENOTTY)
                return 0;
            return AVERROR(errno);
        }
        if (query.flags & V4L2_CTRL_FLAG_DISABLED)
            return 0;
    }
    if (!av_reduce(&sar.num, &sar.den, sar.num, sar.den, UINT16_MAX)) {
        av_log(s->avctx, AV_LOG_ERROR, "Sample aspect ratio does not fit in VUI SAR\n");
        return AVERROR(ERANGE);
    }
    controls[0].value = sar.num;
    controls[1].value = sar.den;
    return v4l2_set_ext_ctrls(s, controls, FF_ARRAY_ELEMS(controls), "VUI SAR", 1);
}

#if HAVE_LINUX_HISTB_VENC_H
static int v4l2_parse_roi(const char *p, struct histb_venc_roi_region *regions)
{
    for (int i = 0; *p; i++) {
        long value[HISTB_VENC_ROI_WORDS];

        if (i == HISTB_VENC_ROI_COUNT)
            return AVERROR(EINVAL);
        for (int field = 0; field < HISTB_VENC_ROI_WORDS; field++) {
            char *end;

            errno = 0;
            value[field] = strtol(p, &end, 10);
            if (end == p || errno ||
                (field < 4 && (value[field] < 0 || value[field] > INT_MAX)) ||
                (field == 4 && (!value[field] || value[field] < -30 || value[field] > 30)))
                return AVERROR(EINVAL);
            p = end;
            if (field < 4 && *p++ != ':')
                return AVERROR(EINVAL);
        }
        regions[i] = (struct histb_venc_roi_region) {
            .x = value[0], .y = value[1], .width = value[2],
            .height = value[3], .qp_delta = value[4],
        };
        if (*p && (*p++ != ';' || !*p))
            return AVERROR(EINVAL);
    }
    return 0;
}

static int v4l2_configure_hivxe_roi(V4L2m2mContext *s)
{
    AVCodecContext *avctx = s->avctx;
    V4L2m2mPriv *priv = s->priv;
    struct histb_venc_roi_region regions[HISTB_VENC_ROI_COUNT] = { 0 };
    struct v4l2_query_ext_ctrl query = { .id = V4L2_CID_HISTB_VENC_ROI_REGIONS };
    struct v4l2_ext_control control = {
        .id = V4L2_CID_HISTB_VENC_ROI_REGIONS,
        .size = sizeof(regions),
        .ptr = regions,
    };
    struct v4l2_ext_controls controls = {
        .which = V4L2_CTRL_WHICH_CUR_VAL,
        .controls = &control,
        .count = 1,
    };

    if (!priv->roi && !priv->roi_regions)
        return 0;
    if ((priv->roi && priv->roi_regions) ||
        (priv->roi_regions && (!*priv->roi_regions || v4l2_parse_roi(priv->roi_regions, regions) < 0))) {
        av_log(avctx, AV_LOG_ERROR, "Use either roi or roi_regions=x:y:w:h:delta[;...]\n");
        return AVERROR(EINVAL);
    }
    if (ioctl(s->fd, VIDIOC_QUERY_EXT_CTRL, &query) < 0) {
        int ret = AVERROR(errno);

        if (ret == AVERROR(EINVAL) || ret == AVERROR(ENOTTY)) {
            av_log(avctx, AV_LOG_ERROR, "Encoder does not support HiVXE ROI regions\n");
            return AVERROR(ENOSYS);
        }
        return ret;
    }
    if (query.flags & V4L2_CTRL_FLAG_DISABLED) {
        av_log(avctx, AV_LOG_ERROR, "Encoder does not support HiVXE ROI regions\n");
        return AVERROR(ENOSYS);
    }
    if (priv->roi) {
        int width, height;

        v4l2_get_encoded_size(s, &width, &height);
        width = AV_CEIL_RSHIFT(width, 4);
        height = AV_CEIL_RSHIFT(height, 4);
        regions[0] = (struct histb_venc_roi_region) {
            .x = width / 4, .y = height / 4,
            .width = FFMAX(width / 2, 1), .height = FFMAX(height / 2, 1),
            .qp_delta = priv->roi,
        };
    }
    if (ioctl(s->fd, VIDIOC_S_EXT_CTRLS, &controls) < 0) {
        int ret = AVERROR(errno);

        av_log(avctx, AV_LOG_ERROR, "Could not set HiVXE ROI regions: %s\n", av_err2str(ret));
        return ret;
    }
    return 0;
}
#endif

static int v4l2_prepare_encoder(V4L2m2mContext *s)
{
    AVCodecContext *avctx = s->avctx;
    V4L2m2mPriv *priv = s->priv;
    int qmin_cid, qmax_cid, qmin, qmax;
    int ret, val;

    /**
     * requirements
     */
    v4l2_subscribe_eos_event(s);

    ret = v4l2_check_b_frame_support(s);
    if (ret)
        return ret;

#if HAVE_LINUX_HISTB_VENC_H
    ret = v4l2_configure_hivxe_roi(s);
    if (ret < 0)
        return ret;
#endif

    /**
     * settings
     */
    if (avctx->framerate.num || avctx->framerate.den) {
        ret = v4l2_set_timeperframe(s, avctx->framerate.den,
                                    avctx->framerate.num);
        if (ret < 0)
            return ret;
    }
    if (avctx->codec_id == AV_CODEC_ID_H264 || avctx->codec_id == AV_CODEC_ID_HEVC) {
        ret = v4l2_set_sar(s);
        if (ret < 0)
            return ret;
        if (priv->intra_refresh > 0) {
            ret = v4l2_set_ext_ctrl(s, MPEG_CID(INTRA_REFRESH_PERIOD),
                                   priv->intra_refresh, "intra refresh period", 1);
            if (ret < 0)
                return ret;
        }
    }

    /* set ext ctrls */
    v4l2_set_ext_ctrl(s, MPEG_CID(HEADER_MODE), MPEG_VIDEO(HEADER_MODE_SEPARATE), "header mode", 0);
    v4l2_set_ext_ctrl(s, MPEG_CID(BITRATE) , avctx->bit_rate, "bit rate", 1);
    if (avctx->flags & AV_CODEC_FLAG_QSCALE) {
        int qp = avctx->global_quality / FF_QP2LAMBDA;
        if (qp <= 0)
            qp = 26;
        v4l2_set_ext_ctrl(s, MPEG_CID(FRAME_RC_ENABLE), 0, "frame level rate control", 0);
        if (avctx->codec_id == AV_CODEC_ID_HEVC) {
#ifdef V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_QP
            v4l2_set_ext_ctrl(s, MPEG_CID(HEVC_I_FRAME_QP), qp, "hevc i frame qp", 0);
            v4l2_set_ext_ctrl(s, MPEG_CID(HEVC_P_FRAME_QP), qp, "hevc p frame qp", 0);
#endif
        } else {
            v4l2_set_ext_ctrl(s, MPEG_CID(H264_I_FRAME_QP), qp, "i frame qp", 0);
            v4l2_set_ext_ctrl(s, MPEG_CID(H264_P_FRAME_QP), qp, "p frame qp", 0);
        }
    } else {
        int bmode = (avctx->rc_max_rate > 0 && avctx->rc_max_rate != avctx->bit_rate) ?
            V4L2_MPEG_VIDEO_BITRATE_MODE_VBR : V4L2_MPEG_VIDEO_BITRATE_MODE_CBR;
        v4l2_set_ext_ctrl(s, MPEG_CID(FRAME_RC_ENABLE), 1, "frame level rate control", 0);
        v4l2_set_ext_ctrl(s, MPEG_CID(BITRATE_MODE), bmode, "bitrate mode", 0);
        if (bmode == V4L2_MPEG_VIDEO_BITRATE_MODE_VBR && avctx->rc_max_rate > 0)
            v4l2_set_ext_ctrl(s, MPEG_CID(BITRATE_PEAK), avctx->rc_max_rate, "peak bit rate", 0);
    }
    v4l2_set_ext_ctrl(s, MPEG_CID(GOP_SIZE), avctx->gop_size,"gop size", 1);

    av_log(avctx, AV_LOG_DEBUG,
        "Encoder Context: id (%d), profile (%d), frame rate(%d/%d), number b-frames (%d), "
        "gop size (%d), bit rate (%"PRId64"), qmin (%d), qmax (%d)\n",
        avctx->codec_id, avctx->profile, avctx->framerate.num, avctx->framerate.den,
        avctx->max_b_frames, avctx->gop_size, avctx->bit_rate, avctx->qmin, avctx->qmax);

    switch (avctx->codec_id) {
    case AV_CODEC_ID_H264:
        ret = v4l2_set_h264_codec_controls(s);
        if (ret < 0)
            return ret;
        ret = v4l2_set_slices(s, priv->slice_max_bytes);
        if (ret < 0)
            return ret;
        qmin_cid = MPEG_CID(H264_MIN_QP);
        qmax_cid = MPEG_CID(H264_MAX_QP);
        qmin = 0;
        qmax = 51;
        break;
    case AV_CODEC_ID_HEVC:
        ret = v4l2_set_hevc_codec_controls(s);
        if (ret < 0)
            return ret;
        ret = v4l2_set_slices(s, priv->slice_max_bytes);
        if (ret < 0)
            return ret;
#ifdef V4L2_CID_MPEG_VIDEO_HEVC_MIN_QP
        qmin_cid = MPEG_CID(HEVC_MIN_QP);
        qmax_cid = MPEG_CID(HEVC_MAX_QP);
        qmin = 0;
        qmax = 51;
#else
        return 0;
#endif
        break;
    case AV_CODEC_ID_MPEG4:
        if (avctx->profile != AV_PROFILE_UNKNOWN) {
            val = v4l2_mpeg4_profile_from_ff(avctx->profile);
            if (val < 0)
                av_log(avctx, AV_LOG_WARNING, "mpeg4 profile not found\n");
            else
                v4l2_set_ext_ctrl(s, MPEG_CID(MPEG4_PROFILE), val, "mpeg4 profile", 1);
        }
        qmin_cid = MPEG_CID(MPEG4_MIN_QP);
        qmax_cid = MPEG_CID(MPEG4_MAX_QP);
        if (avctx->flags & AV_CODEC_FLAG_QPEL)
            v4l2_set_ext_ctrl(s, MPEG_CID(MPEG4_QPEL), 1, "qpel", 1);
        qmin = 1;
        qmax = 31;
        break;
    case AV_CODEC_ID_H263:
        qmin_cid = MPEG_CID(H263_MIN_QP);
        qmax_cid = MPEG_CID(H263_MAX_QP);
        qmin = 1;
        qmax = 31;
        break;
    case AV_CODEC_ID_VP8:
        qmin_cid = MPEG_CID(VPX_MIN_QP);
        qmax_cid = MPEG_CID(VPX_MAX_QP);
        qmin = 0;
        qmax = 127;
        break;
    case AV_CODEC_ID_VP9:
        qmin_cid = MPEG_CID(VPX_MIN_QP);
        qmax_cid = MPEG_CID(VPX_MAX_QP);
        qmin = 0;
        qmax = 255;
        break;
    default:
        return 0;
    }

    if (avctx->qmin >= 0 && avctx->qmax >= 0 && avctx->qmin > avctx->qmax) {
        av_log(avctx, AV_LOG_WARNING, "Invalid qmin:%d qmax:%d. qmin should not "
                                      "exceed qmax\n", avctx->qmin, avctx->qmax);
    } else {
        qmin = avctx->qmin >= 0 ? avctx->qmin : qmin;
        qmax = avctx->qmax >= 0 ? avctx->qmax : qmax;
    }

    v4l2_set_ext_ctrl(s, qmin_cid, qmin, "minimum video quantizer scale",
                      avctx->qmin >= 0);
    v4l2_set_ext_ctrl(s, qmax_cid, qmax, "maximum video quantizer scale",
                      avctx->qmax >= 0);

    return 0;
}

static int v4l2_send_frame(AVCodecContext *avctx, const AVFrame *frame)
{
    V4L2m2mContext *s = ((V4L2m2mPriv*)avctx->priv_data)->context;
    V4L2Context *const output = &s->output;

    if (frame && (avctx->codec_id == AV_CODEC_ID_H264 || avctx->codec_id == AV_CODEC_ID_HEVC) &&
        ((frame->color_range != AVCOL_RANGE_UNSPECIFIED &&
          (frame->color_range == AVCOL_RANGE_JPEG) != (avctx->color_range == AVCOL_RANGE_JPEG)) ||
         (frame->color_primaries != AVCOL_PRI_UNSPECIFIED &&
          avctx->color_primaries != AVCOL_PRI_UNSPECIFIED &&
          frame->color_primaries != avctx->color_primaries) ||
         (frame->color_trc != AVCOL_TRC_UNSPECIFIED &&
          avctx->color_trc != AVCOL_TRC_UNSPECIFIED && frame->color_trc != avctx->color_trc) ||
         (frame->colorspace != AVCOL_SPC_UNSPECIFIED &&
          avctx->colorspace != AVCOL_SPC_UNSPECIFIED && frame->colorspace != avctx->colorspace))) {
        av_log(avctx, AV_LOG_ERROR, "V4L2 encoder input colorimetry changed after negotiation\n");
        return AVERROR(EINVAL);
    }

#ifdef V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME
    if (frame && frame->pict_type == AV_PICTURE_TYPE_I)
        v4l2_set_ext_ctrl(s, MPEG_CID(FORCE_KEY_FRAME), 0, "force key frame", 1);
#endif

    return ff_v4l2_context_enqueue_frame(output, frame);
}

static int v4l2_receive_packet(AVCodecContext *avctx, AVPacket *avpkt)
{
    V4L2m2mContext *s = ((V4L2m2mPriv*)avctx->priv_data)->context;
    V4L2Context *const capture = &s->capture;
    V4L2Context *const output = &s->output;
    AVFrame *frame = s->frame;
    int ret;

    if (s->draining)
        goto dequeue;

    if (!frame->buf[0]) {
        ret = ff_encode_get_frame(avctx, frame);
        if (ret < 0 && ret != AVERROR_EOF)
            return ret;

        if (ret == AVERROR_EOF)
            frame = NULL;
    }

    ret = v4l2_send_frame(avctx, frame);
    if (ret != AVERROR(EAGAIN))
        av_frame_unref(frame);

    if (frame && ret == AVERROR_INVALIDDATA) {
        av_log(avctx, AV_LOG_WARNING,
               "Dropping corrupted hardware input frame\n");
        return AVERROR(EAGAIN);
    }

    if (ret < 0 && ret != AVERROR(EAGAIN))
        return ret;

    if (!output->streamon) {
        ret = ff_v4l2_context_set_status(output, VIDIOC_STREAMON);
        if (ret) {
            av_log(avctx, AV_LOG_ERROR, "VIDIOC_STREAMON failed on output context\n");
            return ret;
        }
    }

    if (!capture->streamon) {
        ret = ff_v4l2_context_set_status(capture, VIDIOC_STREAMON);
        if (ret) {
            av_log(avctx, AV_LOG_ERROR, "VIDIOC_STREAMON failed on capture context\n");
            return ret;
        }
    }

dequeue:
    return ff_v4l2_context_dequeue_packet(capture, avpkt);
}

static av_cold int v4l2_encode_init(AVCodecContext *avctx)
{
    V4L2Context *capture, *output;
    V4L2m2mContext *s;
    V4L2m2mPriv *priv = avctx->priv_data;
    enum AVPixelFormat pix_fmt_output;
    uint32_t v4l2_fmt_output;
    int ret;

    ret = ff_v4l2_m2m_create_context(priv, &s);
    if (ret < 0)
        return ret;

    capture = &s->capture;
    output  = &s->output;

    /* common settings output/capture */
    output->height = capture->height = avctx->height;
    output->width = capture->width = avctx->width;

    /* output context */
    output->av_codec_id = AV_CODEC_ID_RAWVIDEO;
    if (avctx->pix_fmt == AV_PIX_FMT_DRM_PRIME) {
        AVHWFramesContext *frames;

        if (!avctx->hw_frames_ctx)
            return AVERROR(EINVAL);
        frames = (AVHWFramesContext *)avctx->hw_frames_ctx->data;
        if (frames->sw_format != AV_PIX_FMT_NV12 &&
            frames->sw_format != AV_PIX_FMT_NV21 &&
            frames->sw_format != AV_PIX_FMT_YUYV422 &&
            frames->sw_format != AV_PIX_FMT_YVYU422)
            return AVERROR(EINVAL);
        output->av_pix_fmt = frames->sw_format;
        output->memory = V4L2_MEMORY_DMABUF;
        if (frames->device_ctx->type == AV_HWDEVICE_TYPE_V4L2REQUEST) {
            const AVV4L2RequestFramesContext *request = frames->hwctx;

            output->bytesperline = request->bytesperline;
        }
    } else {
        output->av_pix_fmt = avctx->pix_fmt;
    }

    /* capture context */
    capture->av_codec_id = avctx->codec_id;
    capture->av_pix_fmt = AV_PIX_FMT_NONE;

    s->avctx = avctx;
    ret = ff_v4l2_m2m_codec_init(priv);
    if (ret) {
        av_log(avctx, AV_LOG_ERROR, "can't configure encoder\n");
        return ret;
    }

    if (V4L2_TYPE_IS_MULTIPLANAR(output->type))
        v4l2_fmt_output = output->format.fmt.pix_mp.pixelformat;
    else
        v4l2_fmt_output = output->format.fmt.pix.pixelformat;

    pix_fmt_output = ff_v4l2_format_v4l2_to_avfmt(v4l2_fmt_output, AV_CODEC_ID_RAWVIDEO);
    if (pix_fmt_output != output->av_pix_fmt) {
        const AVPixFmtDescriptor *desc = av_pix_fmt_desc_get(pix_fmt_output);
        av_log(avctx, AV_LOG_ERROR, "Encoder requires %s pixel format.\n", desc->name);
        return AVERROR(EINVAL);
    }

    return v4l2_prepare_encoder(s);
}

static av_cold int v4l2_encode_close(AVCodecContext *avctx)
{
    return ff_v4l2_m2m_codec_end(avctx->priv_data);
}

#define OFFSET(x) offsetof(V4L2m2mPriv, x)
#define FLAGS AV_OPT_FLAG_VIDEO_PARAM | AV_OPT_FLAG_ENCODING_PARAM

#if HAVE_LINUX_HISTB_VENC_H
#define V4L_M2M_HIVXE_ROI_OPTS \
    { "roi", "HiVXE center region delta QP", \
        OFFSET(roi), AV_OPT_TYPE_INT, { .i64 = 0 }, -30, 30, FLAGS }, \
    { "roi_regions", "HiVXE non-overlapping x:y:w:h:delta rectangles in macroblocks, separated by ;", \
        OFFSET(roi_regions), AV_OPT_TYPE_STRING, { .str = NULL }, 0, 0, FLAGS },
#else
#define V4L_M2M_HIVXE_ROI_OPTS
#endif

#define V4L_M2M_CAPTURE_OPTS \
    V4L_M2M_DEFAULT_OPTS,\
    { "num_capture_buffers", "Number of buffers in the capture context", \
        OFFSET(num_capture_buffers), AV_OPT_TYPE_INT, {.i64 = 4 }, 4, INT_MAX, FLAGS }

#define V4L_M2M_H26X_OPTS \
    V4L_M2M_CAPTURE_OPTS, \
    V4L_M2M_HIVXE_ROI_OPTS \
    { "intra_refresh", "Request the driver's intra refresh period in frames (0=disabled)", \
        OFFSET(intra_refresh), AV_OPT_TYPE_INT, {.i64 = 0 }, 0, 1000, FLAGS }, \
    { "slice_max_bytes", "Maximum bytes per slice (0=disabled)", \
        OFFSET(slice_max_bytes), AV_OPT_TYPE_INT, {.i64 = 0 }, 0, INT_MAX, FLAGS }

static const AVOption mpeg4_options[] = {
    V4L_M2M_CAPTURE_OPTS,
    FF_MPEG4_PROFILE_OPTS
    { NULL },
};

static const AVOption h264_options[] = {
    V4L_M2M_H26X_OPTS,
    FF_AVCTX_PROFILE_OPTION("baseline",             NULL, VIDEO, AV_PROFILE_H264_BASELINE)
    FF_AVCTX_PROFILE_OPTION("constrained_baseline", NULL, VIDEO, AV_PROFILE_H264_CONSTRAINED_BASELINE)
    FF_AVCTX_PROFILE_OPTION("main",                 NULL, VIDEO, AV_PROFILE_H264_MAIN)
    FF_AVCTX_PROFILE_OPTION("extended",             NULL, VIDEO, AV_PROFILE_H264_EXTENDED)
    FF_AVCTX_PROFILE_OPTION("high",                 NULL, VIDEO, AV_PROFILE_H264_HIGH)
    FF_AVCTX_PROFILE_OPTION("high10",               NULL, VIDEO, AV_PROFILE_H264_HIGH_10)
    FF_AVCTX_PROFILE_OPTION("high422",              NULL, VIDEO, AV_PROFILE_H264_HIGH_422)
    FF_AVCTX_PROFILE_OPTION("high444p",             NULL, VIDEO, AV_PROFILE_H264_HIGH_444_PREDICTIVE)
    { "coder", "Entropy coder type", OFFSET(coder), AV_OPT_TYPE_INT, { .i64 = -1 },
      -1, MPEG_VIDEO(H264_ENTROPY_MODE_CABAC), FLAGS, .unit = "coder" },
    { "default", NULL, 0, AV_OPT_TYPE_CONST, { .i64 = -1 }, 0, 0, FLAGS, .unit = "coder" },
    { "cavlc", NULL, 0, AV_OPT_TYPE_CONST, { .i64 = MPEG_VIDEO(H264_ENTROPY_MODE_CAVLC) },
      0, 0, FLAGS, .unit = "coder" },
    { "cabac", NULL, 0, AV_OPT_TYPE_CONST, { .i64 = MPEG_VIDEO(H264_ENTROPY_MODE_CABAC) },
      0, 0, FLAGS, .unit = "coder" },
    { NULL },
};

static const AVOption hevc_options[] = {
    V4L_M2M_H26X_OPTS,
    FF_AVCTX_PROFILE_OPTION("main",           NULL, VIDEO, AV_PROFILE_HEVC_MAIN)
    FF_AVCTX_PROFILE_OPTION("main10",         NULL, VIDEO, AV_PROFILE_HEVC_MAIN_10)
    FF_AVCTX_PROFILE_OPTION("main_still_picture", NULL, VIDEO, AV_PROFILE_HEVC_MAIN_STILL_PICTURE)
    { NULL },
};

static const AVOption options[] = {
    V4L_M2M_CAPTURE_OPTS,
    { NULL },
};

static const FFCodecDefault v4l2_m2m_defaults[] = {
    { "qmin", "-1" },
    { "qmax", "-1" },
    { NULL },
};


static const AVCodecHWConfigInternal *const v4l2_m2m_hw_configs[] = {
    HW_CONFIG_ENCODER_FRAMES(DRM_PRIME, V4L2REQUEST),
    HW_CONFIG_ENCODER_FRAMES(DRM_PRIME, DRM),
    NULL,
};

#define M2MENC_CLASS(NAME, OPTIONS_NAME) \
    static const AVClass v4l2_m2m_ ## NAME ## _enc_class = { \
        .class_name = #NAME "_v4l2m2m_encoder", \
        .item_name  = av_default_item_name, \
        .option     = OPTIONS_NAME, \
        .version    = LIBAVUTIL_VERSION_INT, \
    };

#define M2MENC(NAME, LONGNAME, OPTIONS_NAME, CODEC) \
    M2MENC_CLASS(NAME, OPTIONS_NAME) \
    const FFCodec ff_ ## NAME ## _v4l2m2m_encoder = { \
        .p.name         = #NAME "_v4l2m2m" , \
        CODEC_LONG_NAME("V4L2 mem2mem " LONGNAME " encoder wrapper"), \
        .p.type         = AVMEDIA_TYPE_VIDEO, \
        .p.id           = CODEC , \
        .priv_data_size = sizeof(V4L2m2mPriv), \
        .p.priv_class   = &v4l2_m2m_ ## NAME ##_enc_class, \
        .init           = v4l2_encode_init, \
        FF_CODEC_RECEIVE_PACKET_CB(v4l2_receive_packet), \
        .close          = v4l2_encode_close, \
        .defaults       = v4l2_m2m_defaults, \
        .p.capabilities = AV_CODEC_CAP_HARDWARE | AV_CODEC_CAP_DELAY, \
        .color_ranges   = AVCOL_RANGE_MPEG | \
                          (((CODEC) == AV_CODEC_ID_H264 || (CODEC) == AV_CODEC_ID_HEVC) ? AVCOL_RANGE_JPEG : 0), \
        .caps_internal  = FF_CODEC_CAP_NOT_INIT_THREADSAFE | \
                          FF_CODEC_CAP_INIT_CLEANUP, \
        .p.wrapper_name = "v4l2m2m", \
        .hw_configs     = v4l2_m2m_hw_configs, \
    }

M2MENC(mpeg4,"MPEG4", mpeg4_options, AV_CODEC_ID_MPEG4);
M2MENC(h263, "H.263", options,       AV_CODEC_ID_H263);
M2MENC(h264, "H.264", h264_options,  AV_CODEC_ID_H264);
M2MENC(hevc, "HEVC",  hevc_options,  AV_CODEC_ID_HEVC);
M2MENC(vp8,  "VP8",   options,       AV_CODEC_ID_VP8);
