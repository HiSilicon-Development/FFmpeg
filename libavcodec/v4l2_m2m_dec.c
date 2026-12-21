/*
 * V4L2 mem2mem decoders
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

#include <errno.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <stdlib.h>
#include <sys/ioctl.h>
#include "config_components.h"
#include "libavutil/intreadwrite.h"
#include "libavutil/pixfmt.h"
#include "libavutil/pixdesc.h"
#include "libavutil/hwcontext.h"
#include "libavutil/hwcontext_drm.h"
#include "libavutil/opt.h"
#include "libavcodec/avcodec.h"
#include "codec_internal.h"
#include "libavcodec/decode.h"
#include "hwconfig.h"

#include "v4l2_context.h"
#include "v4l2_m2m.h"
#include "v4l2_fmt.h"
#if CONFIG_MPEG1_V4L2M2M_DECODER
#include "mpeg1_cv200.h"
#endif

static int v4l2_init_drm_hw_frames(V4L2m2mContext *s, enum AVPixelFormat sw_pix_fmt)
{
    AVBufferRef *dev_ref = NULL, *frames_ref;
    AVHWFramesContext *hwfc;
    int ret;

    if (s->avctx->hw_device_ctx) {
        AVHWDeviceContext *dev = (AVHWDeviceContext *)s->avctx->hw_device_ctx->data;
        if (dev->type == AV_HWDEVICE_TYPE_DRM)
            dev_ref = av_buffer_ref(s->avctx->hw_device_ctx);
    }
    if (!dev_ref) {
        AVHWDeviceContext *dev;
        AVDRMDeviceContext *drm_ctx;

        dev_ref = av_hwdevice_ctx_alloc(AV_HWDEVICE_TYPE_DRM);
        if (!dev_ref)
            return AVERROR(ENOMEM);
        dev = (AVHWDeviceContext *)dev_ref->data;
        drm_ctx = dev->hwctx;
        drm_ctx->fd = -1;
        ret = av_hwdevice_ctx_init(dev_ref);
        if (ret < 0) {
            av_buffer_unref(&dev_ref);
            return ret;
        }
    }

    frames_ref = av_hwframe_ctx_alloc(dev_ref);
    av_buffer_unref(&dev_ref);
    if (!frames_ref)
        return AVERROR(ENOMEM);

    hwfc = (AVHWFramesContext *)frames_ref->data;
    hwfc->format    = AV_PIX_FMT_DRM_PRIME;
    hwfc->sw_format = sw_pix_fmt;
    hwfc->width     = s->capture.width;
    hwfc->height    = s->capture.height;

    ret = av_hwframe_ctx_init(frames_ref);
    if (ret < 0) {
        av_buffer_unref(&frames_ref);
        return ret;
    }

    av_buffer_unref(&s->avctx->hw_frames_ctx);
    s->avctx->hw_frames_ctx = frames_ref;
    return 0;
}

static int v4l2_try_start(AVCodecContext *avctx)
{
    V4L2m2mContext *s = ((V4L2m2mPriv*)avctx->priv_data)->context;
    V4L2Context *const capture = &s->capture;
    V4L2Context *const output = &s->output;
    struct v4l2_selection selection = { 0 };
    int ret;

    /* 1. start the output process */
    if (!output->streamon) {
        ret = ff_v4l2_context_set_status(output, VIDIOC_STREAMON);
        if (ret < 0) {
            av_log(avctx, AV_LOG_DEBUG, "VIDIOC_STREAMON on output context\n");
            return ret;
        }
    }

    if (capture->streamon)
        return 0;

#if CONFIG_VP6_V4L2M2M_DECODER || CONFIG_VP6F_V4L2M2M_DECODER || \
    CONFIG_AVS2_V4L2M2M_DECODER || CONFIG_CAVS_V4L2M2M_DECODER || \
    CONFIG_MPEG4_V4L2M2M_DECODER
    if (avctx->codec_id == AV_CODEC_ID_VP6 || avctx->codec_id == AV_CODEC_ID_VP6F ||
        avctx->codec_id == AV_CODEC_ID_AVS2 || avctx->codec_id == AV_CODEC_ID_CAVS ||
        avctx->codec_id == AV_CODEC_ID_MPEG4) {
        struct pollfd pfd = { .fd = s->fd, .events = POLLPRI };
        struct v4l2_event event = { 0 };

        /* CAPTURE geometry/bit-depth comes from the first OUTPUT sequence/keyframe.
         * Multi-packet / reordering decoders may need several packets before emitting
         * SOURCE_CHANGE, so return EAGAIN while feeding and only wait longer on drain. */
        ret = poll(&pfd, 1, s->draining ? 1000 : 50);
        if (ret < 0)
            return AVERROR(errno);
        if (!ret)
            return s->draining ? AVERROR_EOF : AVERROR(EAGAIN);
        if (!(pfd.revents & POLLPRI))
            return AVERROR(EIO);
        if (ioctl(s->fd, VIDIOC_DQEVENT, &event) < 0)
            return AVERROR(errno);
        if (event.type == V4L2_EVENT_EOS)
            return AVERROR_EOF;
        if (event.type != V4L2_EVENT_SOURCE_CHANGE ||
            !(event.u.src_change.changes & V4L2_EVENT_SRC_CH_RESOLUTION))
            return AVERROR_INVALIDDATA;
    }
#endif

    /* 2. get the capture format */
    capture->format.type = capture->type;
    ret = ioctl(s->fd, VIDIOC_G_FMT, &capture->format);
    if (ret) {
        av_log(avctx, AV_LOG_WARNING, "VIDIOC_G_FMT ioctl\n");
        return ret;
    }

    /* Optional single-pass CAPTURE scale / NV12 override (matching v4l2request). */
    {
        const char *size_env = getenv("HISTB_V4L2M2M_CAPTURE_SIZE");
        const char *nv12_env = getenv("HISTB_V4L2M2M_NV12");
        unsigned int req_w = 0, req_h = 0;
        int force_nv12 = nv12_env && *nv12_env && strcmp(nv12_env, "0") != 0;

        if (!size_env)
            size_env = getenv("HISTB_V4L2REQUEST_CAPTURE_SIZE");

        if (size_env && *size_env) {
            char *end = NULL;
            unsigned long w, h;

            errno = 0;
            w = strtoul(size_env, &end, 10);
            if (!errno && end != size_env && (*end == 'x' || *end == 'X')) {
                const char *hs = end + 1;

                errno = 0;
                h = strtoul(hs, &end, 10);
                if (!errno && end != hs && !*end && w > 0 && h > 0 &&
                    w <= UINT32_MAX && h <= UINT32_MAX) {
                    req_w = (unsigned int)w;
                    req_h = (unsigned int)h;
                }
            }
        }

        if (req_w || force_nv12) {
            struct v4l2_format try_fmt = capture->format;
            int mp = V4L2_TYPE_IS_MULTIPLANAR(capture->type);
            uint32_t cur_w = mp ? try_fmt.fmt.pix_mp.width : try_fmt.fmt.pix.width;
            uint32_t cur_h = mp ? try_fmt.fmt.pix_mp.height : try_fmt.fmt.pix.height;
            int changed = 0;

            if (req_w && req_h && (req_w < cur_w || req_h < cur_h)) {
                if (mp) {
                    try_fmt.fmt.pix_mp.width  = req_w;
                    try_fmt.fmt.pix_mp.height = req_h;
                } else {
                    try_fmt.fmt.pix.width  = req_w;
                    try_fmt.fmt.pix.height = req_h;
                }
                changed = 1;
            }
            if (force_nv12 || changed) {
                uint32_t cur_pf = mp ? try_fmt.fmt.pix_mp.pixelformat :
                                       try_fmt.fmt.pix.pixelformat;
                if (cur_pf != V4L2_PIX_FMT_NV12) {
                    if (mp)
                        try_fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12;
                    else
                        try_fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_NV12;
                    changed = 1;
                }
            }
            if (changed) {
                if (mp) {
                    try_fmt.fmt.pix_mp.plane_fmt[0].bytesperline = 0;
                    try_fmt.fmt.pix_mp.plane_fmt[0].sizeimage = 0;
                } else {
                    try_fmt.fmt.pix.bytesperline = 0;
                    try_fmt.fmt.pix.sizeimage = 0;
                }
                if (!ioctl(s->fd, VIDIOC_S_FMT, &try_fmt))
                    capture->format = try_fmt;
                else
                    ioctl(s->fd, VIDIOC_G_FMT, &capture->format);
            }
        }
    }

    /* 2.1 update the AVCodecContext */
    {
        uint32_t v4l2_pixfmt = V4L2_TYPE_IS_MULTIPLANAR(capture->type) ?
                               capture->format.fmt.pix_mp.pixelformat :
                               capture->format.fmt.pix.pixelformat;
        enum AVPixelFormat sw_pix_fmt =
            ff_v4l2_format_v4l2_to_avfmt(v4l2_pixfmt, AV_CODEC_ID_RAWVIDEO);
        enum AVPixelFormat pix_fmts[3];
        int n = 0;

        capture->av_pix_fmt = sw_pix_fmt;
        avctx->sw_pix_fmt = sw_pix_fmt;
        if (avctx->codec_id != AV_CODEC_ID_VP6 &&
            avctx->codec_id != AV_CODEC_ID_VP6F &&
            ff_v4l2_buffer_can_export_drm(sw_pix_fmt))
            pix_fmts[n++] = AV_PIX_FMT_DRM_PRIME;
        pix_fmts[n++] = sw_pix_fmt;
        pix_fmts[n]   = AV_PIX_FMT_NONE;

        ret = ff_get_format(avctx, pix_fmts);
        if (ret < 0)
            return ret;
        avctx->pix_fmt = ret;
    }
#if CONFIG_AVS2_V4L2M2M_DECODER || CONFIG_CAVS_V4L2M2M_DECODER
    if (avctx->codec_id == AV_CODEC_ID_AVS2 || avctx->codec_id == AV_CODEC_ID_CAVS) {
        capture->width  = V4L2_TYPE_IS_MULTIPLANAR(capture->type) ?
                          capture->format.fmt.pix_mp.width :
                          capture->format.fmt.pix.width;
        capture->height = V4L2_TYPE_IS_MULTIPLANAR(capture->type) ?
                          capture->format.fmt.pix_mp.height :
                          capture->format.fmt.pix.height;
        selection.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        selection.target = V4L2_SEL_TGT_COMPOSE;
        if (!ioctl(s->fd, VIDIOC_G_SELECTION, &selection) &&
            selection.r.width > 0 && selection.r.height > 0 &&
            selection.r.width <= capture->width &&
            selection.r.height <= capture->height) {
            capture->width  = selection.r.width;
            capture->height = selection.r.height;
        }
        ret = ff_set_dimensions(avctx, capture->width, capture->height);
        if (ret < 0)
            return ret;
    }
#endif

#if CONFIG_VP6_V4L2M2M_DECODER || CONFIG_VP6F_V4L2M2M_DECODER
    if (avctx->codec_id == AV_CODEC_ID_VP6 || avctx->codec_id == AV_CODEC_ID_VP6F) {
        /* Keep the coded row range until the VP6 presentation step. */
        capture->width  = capture->format.fmt.pix.width;
        capture->height = capture->format.fmt.pix.height;
        ret = ff_set_dimensions(avctx, capture->width, capture->height);
        if (ret < 0)
            return ret;
        goto alloc_capture;
    }
#endif
    /* 3. set the crop parameters */
    selection.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    selection.r.height = avctx->coded_height;
    selection.r.width = avctx->coded_width;
    ret = ioctl(s->fd, VIDIOC_S_SELECTION, &selection);
    if (!ret) {
        ret = ioctl(s->fd, VIDIOC_G_SELECTION, &selection);
        if (ret) {
            av_log(avctx, AV_LOG_WARNING, "VIDIOC_G_SELECTION ioctl\n");
        } else {
            av_log(avctx, AV_LOG_DEBUG, "crop output %dx%d\n", selection.r.width, selection.r.height);
            /* update the size of the resulting frame */
            capture->height = selection.r.height;
            capture->width  = selection.r.width;
        }
    }

#if CONFIG_VP6_V4L2M2M_DECODER || CONFIG_VP6F_V4L2M2M_DECODER
alloc_capture:
#endif
    /* 4. init the capture context now that we have the capture format */
    if (avctx->pix_fmt == AV_PIX_FMT_DRM_PRIME) {
        ret = v4l2_init_drm_hw_frames(s, capture->av_pix_fmt);
        if (ret < 0)
            return ret;
    }

    if (!capture->buffers) {
        ret = ff_v4l2_context_init(capture);
        if (ret) {
            av_log(avctx, AV_LOG_ERROR, "can't request capture buffers\n");
            return AVERROR(ENOMEM);
        }
    }

    /* 5. start the capture process */
    ret = ff_v4l2_context_set_status(capture, VIDIOC_STREAMON);
    if (ret) {
        av_log(avctx, AV_LOG_DEBUG, "VIDIOC_STREAMON, on capture context\n");
        return ret;
    }

    return 0;
}

static int v4l2_prepare_decoder(V4L2m2mContext *s)
{
    struct v4l2_event_subscription sub;
    V4L2Context *output = &s->output;
    int ret;

    /**
     * requirements
     */
    memset(&sub, 0, sizeof(sub));
    sub.type = V4L2_EVENT_SOURCE_CHANGE;
    ret = ioctl(s->fd, VIDIOC_SUBSCRIBE_EVENT, &sub);
    if ( ret < 0) {
        if (output->height == 0 || output->width == 0) {
            av_log(s->avctx, AV_LOG_ERROR,
                "the v4l2 driver does not support VIDIOC_SUBSCRIBE_EVENT\n"
                "you must provide codec_height and codec_width on input\n");
            return ret;
        }
    }

    memset(&sub, 0, sizeof(sub));
    sub.type = V4L2_EVENT_EOS;
    ret = ioctl(s->fd, VIDIOC_SUBSCRIBE_EVENT, &sub);
    if (ret < 0)
        av_log(s->avctx, AV_LOG_WARNING,
               "the v4l2 driver does not support end of stream VIDIOC_SUBSCRIBE_EVENT\n");

    return 0;
}

static int v4l2_mpeg4_set_packet_pts(AVCodecContext *avctx,
                                     V4L2m2mPriv *priv, AVPacket *pkt)
{
    static const AVRational parser_timebase = { 1, 1200000 };
    AVRational packet_timebase = avctx->pkt_timebase.num ?
                                 avctx->pkt_timebase : avctx->time_base;
    uint8_t *parsed_data;
    int parsed_size;
    int ret;

    if (avctx->codec_id != AV_CODEC_ID_MPEG4 || !pkt->size)
        return 0;
    if (!priv->mpeg4_parser || !avctx->framerate.num ||
        !packet_timebase.num || !packet_timebase.den)
        return AVERROR_INVALIDDATA;

    ret = av_parser_parse2(priv->mpeg4_parser, avctx,
                           &parsed_data, &parsed_size,
                           pkt->data, pkt->size,
                           AV_NOPTS_VALUE, AV_NOPTS_VALUE, pkt->pos);
    if (ret < 0)
        return ret;
    if (!parsed_size || priv->mpeg4_parser->pts == AV_NOPTS_VALUE)
        return AVERROR_INVALIDDATA;

    /* Stateful V4L2 copies this timestamp to the reordered CAPTURE frame. */
    pkt->pts = av_rescale_q(priv->mpeg4_parser->pts,
                            parser_timebase, packet_timebase);
    return 0;
}

static int v4l2_wmv3_queue_sequence(AVCodecContext *avctx,
                                    V4L2m2mPriv *priv,
                                    V4L2Context *output)
{
    AVPacket sequence = { 0 };
    int ret;

    if (avctx->codec_id != AV_CODEC_ID_WMV3 || priv->wmv3_sequence_queued)
        return 0;
    if (!avctx->extradata || avctx->extradata_size != 4) {
        av_log(avctx, AV_LOG_ERROR,
               "WMV3 V4L2 requires a 4-byte Annex L sequence header\n");
        return AVERROR_INVALIDDATA;
    }

    sequence.data = avctx->extradata;
    sequence.size = avctx->extradata_size;
    sequence.pts = AV_NOPTS_VALUE;
    sequence.dts = AV_NOPTS_VALUE;
    ret = ff_v4l2_context_enqueue_packet(output, &sequence);
    if (ret < 0)
        return ret;

    priv->wmv3_sequence_queued = 1;
    return 0;
}

/*
 * The driver parses MPEG-4 itself and needs a visual object sequence and VOL
 * before a VOP.  Container demuxers provide those headers in avctx->extradata,
 * so queue them ahead of packets that start at the VOP.  Raw m4v input has no
 * codec extradata; its first packet carries the headers and is passed through
 * unchanged for the driver's parser to consume.
 */
static int v4l2_mpeg4_queue_headers(AVCodecContext *avctx,
                                    V4L2m2mPriv *priv,
                                    V4L2Context *output)
{
    AVPacket headers = { 0 };
    int ret;

    if (avctx->codec_id != AV_CODEC_ID_MPEG4 || priv->mpeg4_headers_queued)
        return 0;
    if (!avctx->extradata || !avctx->extradata_size)
        return 0;

    headers.data = avctx->extradata;
    headers.size = avctx->extradata_size;
    headers.pts = AV_NOPTS_VALUE;
    headers.dts = AV_NOPTS_VALUE;
    ret = ff_v4l2_context_enqueue_packet(output, &headers);
    if (ret < 0)
        return ret;

    priv->mpeg4_headers_queued = 1;
    return 0;
}

#if CONFIG_MPEG1_V4L2M2M_DECODER
static int v4l2_mpeg1_starts_sequence(const AVPacket *pkt)
{
    int pos = 0;

    while (pos <= pkt->size - 4 && !(pkt->data[pos] | pkt->data[pos + 1] |
                                     pkt->data[pos + 2]))
        pos++;
    return pos <= pkt->size - 4 && AV_RB32(pkt->data + pos) == 0x000001b3;
}

static int v4l2_mpeg1_prepare_packet(V4L2m2mContext *s)
{
    AVCodecContext *avctx = s->avctx;
    AVPacket normalized = { 0 };
    int width = s->mpeg1.width, height = s->mpeg1.height;
    int ret;

    if (!s->mpeg1.started && avctx->extradata_size &&
        !v4l2_mpeg1_starts_sequence(&s->buf_pkt)) {
        AVPacket sequence = {
            .data = avctx->extradata,
            .size = avctx->extradata_size,
            .pts  = AV_NOPTS_VALUE,
            .dts  = AV_NOPTS_VALUE,
        };

        ret = ff_mpeg1_cv200_normalize(&sequence, &normalized, &width, &height);
        if (ret < 0)
            return ret;
        if (ret || !width || !height) {
            av_packet_unref(&normalized);
            return AVERROR_INVALIDDATA;
        }
        ret = ff_v4l2_context_enqueue_packet(&s->output, &sequence);
        if (ret < 0)
            return ret;
        s->mpeg1.started = 1;
        s->mpeg1.width = width;
        s->mpeg1.height = height;
    }

    ret = ff_mpeg1_cv200_normalize(&s->buf_pkt, &normalized, &width, &height);
    if (ret < 0)
        return ret;
    if (ret) {
        av_packet_unref(&s->buf_pkt);
        av_packet_move_ref(&s->buf_pkt, &normalized);
    }
    s->mpeg1.next_width = width;
    s->mpeg1.next_height = height;
    s->mpeg1.prepared = 1;
    return 0;
}
#endif

static inline int v4l2_dequeue_frame(V4L2m2mContext *s, AVFrame *frame, int timeout)
{
    int ret = ff_v4l2_context_dequeue_frame(&s->capture, frame, timeout);

#if CONFIG_VP6_V4L2M2M_DECODER || CONFIG_VP6F_V4L2M2M_DECODER
    AVCodecContext *avctx = s->avctx;
    V4L2m2mPriv *priv = s->priv;
    int crop_x = 0, crop_y = 0;

    if (ret < 0 || (avctx->codec_id != AV_CODEC_ID_VP6 &&
                    avctx->codec_id != AV_CODEC_ID_VP6F))
        return ret;

    if (avctx->extradata_size == 1) {
        crop_x = avctx->extradata[0] >> 4;
        crop_y = avctx->extradata[0] & 0xf;
    } else if (!avctx->extradata_size && priv->vp6_visible_width > 0 &&
               priv->vp6_visible_height > 0 &&
               FFALIGN(priv->vp6_visible_width, 16) == frame->width &&
               FFALIGN(priv->vp6_visible_height, 16) == frame->height) {
        crop_x = frame->width - priv->vp6_visible_width;
        crop_y = frame->height - priv->vp6_visible_height;
    }
    if ((frame->format != AV_PIX_FMT_NV21 && frame->format != AV_PIX_FMT_NV12) ||
        !frame->data[0] || !frame->data[1] || frame->linesize[0] < frame->width ||
        frame->linesize[1] < frame->width || frame->width <= crop_x ||
        frame->height <= crop_y || ((frame->width | frame->height) & 15)) {
        av_frame_unref(frame);
        return AVERROR_INVALIDDATA;
    }

    if (avctx->codec_id == AV_CODEC_ID_VP6) {
        /* VP60 is bottom-up. Flip the view, not the capture allocation. */
        frame->data[0] += (ptrdiff_t)(frame->height - 1) * frame->linesize[0];
        frame->data[1] += (ptrdiff_t)(frame->height / 2 - 1) * frame->linesize[1];
        frame->linesize[0] = -frame->linesize[0];
        frame->linesize[1] = -frame->linesize[1];
    }
    frame->width -= crop_x;
    frame->height -= crop_y;
#endif
    return ret;
}

static int v4l2_receive_frame(AVCodecContext *avctx, AVFrame *frame)
{
    V4L2m2mPriv *priv = avctx->priv_data;
    V4L2m2mContext *s = priv->context;
    V4L2Context *const output = &s->output;
    int ret;

    ret = v4l2_wmv3_queue_sequence(avctx, priv, output);
    if (ret < 0)
        return ret;

    ret = v4l2_mpeg4_queue_headers(avctx, priv, output);
    if (ret < 0)
        return ret;

    if (!s->buf_pkt.size) {
        ret = ff_decode_get_packet(avctx, &s->buf_pkt);
        if (ret < 0) {
            if (ret == AVERROR(EAGAIN))
                return v4l2_dequeue_frame(s, frame, 0);
            else if (ret != AVERROR_EOF)
                return ret;
        }
        ret = v4l2_mpeg4_set_packet_pts(avctx, priv, &s->buf_pkt);
        if (ret < 0)
            return ret;
    }

    if (s->draining)
        goto dequeue;

#if CONFIG_MPEG1_V4L2M2M_DECODER
    if (s->mpeg1.enabled && s->buf_pkt.size && !s->mpeg1.prepared) {
        ret = v4l2_mpeg1_prepare_packet(s);
        if (ret == AVERROR(EAGAIN))
            return ret;
        if (ret < 0)
            goto fail;
    }
#endif

    ret = ff_v4l2_context_enqueue_packet(output, &s->buf_pkt);
    if (ret < 0 && ret != AVERROR(EAGAIN))
        goto fail;

    /* if EAGAIN don't unref packet and try to enqueue in the next iteration */
    if (ret != AVERROR(EAGAIN)) {
#if CONFIG_MPEG1_V4L2M2M_DECODER
        if (s->mpeg1.prepared) {
            s->mpeg1.started = 1;
            s->mpeg1.width = s->mpeg1.next_width;
            s->mpeg1.height = s->mpeg1.next_height;
            s->mpeg1.prepared = 0;
        }
#endif
        av_packet_unref(&s->buf_pkt);
    }

    if (!s->capture.streamon) {
        ret = v4l2_try_start(avctx);
        if (ret)
            goto fail;
    }

dequeue:
    return v4l2_dequeue_frame(s, frame, -1);
fail:
#if CONFIG_MPEG1_V4L2M2M_DECODER
    s->mpeg1.prepared = 0;
#endif
    av_packet_unref(&s->buf_pkt);
    return ret;
}

static av_cold int v4l2_decode_init(AVCodecContext *avctx)
{
    V4L2Context *capture, *output;
    V4L2m2mContext *s;
    V4L2m2mPriv *priv = avctx->priv_data;
    int ret;

    ret = ff_v4l2_m2m_create_context(priv, &s);
    if (ret < 0)
        return ret;

    capture = &s->capture;
    output = &s->output;

    /* if these dimensions are invalid (ie, 0 or too small) an event will be raised
     * by the v4l2 driver; this event will trigger a full pipeline reconfig and
     * the proper values will be retrieved from the kernel driver.
     */
    output->height = capture->height = avctx->coded_height;
    output->width = capture->width = avctx->coded_width;

    output->av_codec_id = avctx->codec_id;
    output->av_pix_fmt  = AV_PIX_FMT_NONE;

    capture->av_codec_id = AV_CODEC_ID_RAWVIDEO;
    capture->av_pix_fmt = avctx->pix_fmt == AV_PIX_FMT_DRM_PRIME ?
                          AV_PIX_FMT_NONE : avctx->pix_fmt;

    s->avctx = avctx;
#if CONFIG_VP6_V4L2M2M_DECODER || CONFIG_VP6F_V4L2M2M_DECODER
    if (avctx->codec_id == AV_CODEC_ID_VP6 || avctx->codec_id == AV_CODEC_ID_VP6F) {
        priv->vp6_visible_width = avctx->width;
        priv->vp6_visible_height = avctx->height;
    }
#endif
    if (avctx->codec_id == AV_CODEC_ID_RV30 || avctx->codec_id == AV_CODEC_ID_RV40)
        avctx->has_b_frames = 1;
    if (avctx->codec_id == AV_CODEC_ID_MPEG4) {
        priv->mpeg4_parser = av_parser_init(AV_CODEC_ID_MPEG4);
        if (!priv->mpeg4_parser)
            return AVERROR(ENOMEM);
        priv->mpeg4_parser->flags |= PARSER_FLAG_COMPLETE_FRAMES |
                                     PARSER_FLAG_USE_CODEC_TS;
    }
    ret = ff_v4l2_m2m_codec_init(priv);
    if (ret) {
        av_log(avctx, AV_LOG_ERROR, "can't configure decoder\n");
        return ret;
    }

    return v4l2_prepare_decoder(s);
}

static void v4l2_decode_flush(AVCodecContext *avctx)
{
    V4L2m2mPriv *priv = avctx->priv_data;
    V4L2m2mContext *s = priv->context;

    if (!s)
        return;

    av_packet_unref(&s->buf_pkt);
    priv->wmv3_sequence_queued = 0;
    priv->mpeg4_headers_queued = 0;

    if (s->draining || s->output.done || s->capture.done) {
        struct v4l2_decoder_cmd cmd = {
            .cmd = V4L2_DEC_CMD_START,
        };
        int ret = ioctl(s->fd, VIDIOC_DECODER_CMD, &cmd);

        if (!ret || errno == ENOTTY) {
            s->draining = 0;
            s->output.done = 0;
            s->capture.done = 0;
        } else {
            av_log(avctx, AV_LOG_WARNING,
                   "V4L2_DEC_CMD_START failed during flush: %s (%d)\n",
                   strerror(errno), errno);
        }
    }
}

static av_cold int v4l2_decode_close(AVCodecContext *avctx)
{
    V4L2m2mPriv *priv = avctx->priv_data;

    av_parser_close(priv->mpeg4_parser);
    priv->mpeg4_parser = NULL;
    return ff_v4l2_m2m_codec_end(priv);
}

#define OFFSET(x) offsetof(V4L2m2mPriv, x)
#define FLAGS AV_OPT_FLAG_VIDEO_PARAM | AV_OPT_FLAG_DECODING_PARAM

static const AVOption options[] = {
    V4L_M2M_DEFAULT_OPTS,
    { "num_capture_buffers", "Number of buffers in the capture context",
        OFFSET(num_capture_buffers), AV_OPT_TYPE_INT, {.i64 = 20}, 2, INT_MAX, FLAGS },
    { NULL},
};

#define M2MDEC_CLASS(NAME) \
    static const AVClass v4l2_m2m_ ## NAME ## _dec_class = { \
        .class_name = #NAME "_v4l2m2m_decoder", \
        .item_name  = av_default_item_name, \
        .option     = options, \
        .version    = LIBAVUTIL_VERSION_INT, \
    };

static const AVCodecHWConfigInternal *const v4l2_m2m_dec_hw_configs[] = {
    HW_CONFIG_INTERNAL(DRM_PRIME),
    NULL
};

#define M2MDEC(NAME, LONGNAME, CODEC, bsf_name) \
    M2MDEC_CLASS(NAME) \
    const FFCodec ff_ ## NAME ## _v4l2m2m_decoder = { \
        .p.name         = #NAME "_v4l2m2m" , \
        CODEC_LONG_NAME("V4L2 mem2mem " LONGNAME " decoder wrapper"), \
        .p.type         = AVMEDIA_TYPE_VIDEO, \
        .p.id           = CODEC , \
        .priv_data_size = sizeof(V4L2m2mPriv), \
        .p.priv_class   = &v4l2_m2m_ ## NAME ## _dec_class, \
        .init           = v4l2_decode_init, \
        FF_CODEC_RECEIVE_FRAME_CB(v4l2_receive_frame), \
        .flush          = v4l2_decode_flush, \
        .close          = v4l2_decode_close, \
        .bsfs           = bsf_name, \
        .hw_configs     = v4l2_m2m_dec_hw_configs, \
        .p.capabilities = AV_CODEC_CAP_HARDWARE | AV_CODEC_CAP_DELAY | AV_CODEC_CAP_AVOID_PROBING, \
        .caps_internal  = FF_CODEC_CAP_NOT_INIT_THREADSAFE | \
                          FF_CODEC_CAP_INIT_CLEANUP, \
        .p.wrapper_name = "v4l2m2m", \
    }

M2MDEC(h264,  "H.264", AV_CODEC_ID_H264,       "h264_mp4toannexb");
M2MDEC(hevc,  "HEVC",  AV_CODEC_ID_HEVC,       "hevc_mp4toannexb");
M2MDEC(mpeg1, "MPEG1", AV_CODEC_ID_MPEG1VIDEO, NULL);
M2MDEC(mpeg2, "MPEG2", AV_CODEC_ID_MPEG2VIDEO, NULL);
M2MDEC(mpeg4, "MPEG4", AV_CODEC_ID_MPEG4,      "mpeg4_unpack_bframes");
M2MDEC(h263,  "H.263", AV_CODEC_ID_H263,       NULL);
M2MDEC(vc1 ,  "VC1",   AV_CODEC_ID_VC1,        NULL);
M2MDEC(wmv3,  "WMV3",  AV_CODEC_ID_WMV3,       NULL);
M2MDEC(vp6,   "VP6",   AV_CODEC_ID_VP6,        NULL);
M2MDEC(vp6f,  "VP6F",  AV_CODEC_ID_VP6F,       NULL);
M2MDEC(vp8,   "VP8",   AV_CODEC_ID_VP8,        NULL);
M2MDEC(vp9,   "VP9",   AV_CODEC_ID_VP9,        NULL);
M2MDEC(rv30,  "RealVideo 3.0", AV_CODEC_ID_RV30, NULL);
M2MDEC(rv40,  "RealVideo 4.0", AV_CODEC_ID_RV40, NULL);
M2MDEC(cavs,  "AVS/AVS+", AV_CODEC_ID_CAVS,     NULL);
M2MDEC(avs2,  "AVS2",  AV_CODEC_ID_AVS2,       NULL);
