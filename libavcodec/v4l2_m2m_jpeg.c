/*
 * V4L2 mem2mem JPEG codec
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

#include <linux/videodev2.h>
#include <string.h>
#include <sys/ioctl.h>
#include "libavutil/pixfmt.h"
#include "libavutil/pixdesc.h"
#include "libavutil/opt.h"
#include "libavcodec/avcodec.h"
#include "codec_internal.h"
#include "libavcodec/decode.h"
#include "encode.h"
#include "hwconfig.h"

#include "v4l2_context.h"
#include "v4l2_buffers.h"
#include "v4l2_m2m.h"
#include "v4l2_fmt.h"

/*
 * JPEG and MJPEG coded fourccs share AV_CODEC_ID_MJPEG. The context selects
 * one actually enumerated by the device; the raw format is negotiated separately.
 */

typedef struct V4L2JpegDecContext {
    V4L2m2mPriv v4l2;
    int picture_pending;
    enum AVPixelFormat output_format;
    int downscale;
} V4L2JpegDecContext;

/******************************************************************************
 *
 *                  Encoder
 *
 ******************************************************************************/

static inline void v4l2_subscribe_eos_event(V4L2m2mContext *s)
{
    struct v4l2_event_subscription sub;

    memset(&sub, 0, sizeof(sub));
    sub.type = V4L2_EVENT_EOS;
    if (ioctl(s->fd, VIDIOC_SUBSCRIBE_EVENT, &sub) < 0)
        av_log(s->avctx, AV_LOG_WARNING,
               "the v4l2 driver does not support end of stream VIDIOC_SUBSCRIBE_EVENT\n");
}

/*
 * The block carries a single control: the libjpeg compression quality, 1-100,
 * default 75.  global_quality holds it exactly as it does for the VAAPI JPEG
 * encoder, with FF_QP2LAMBDA applied when the caller used a quantizer scale.
 * Nothing is written when the caller left it unset, so the block's own
 * default (75) stands.
 */
static inline void v4l2_set_jpeg_quality(V4L2m2mContext *s)
{
    AVCodecContext *avctx = s->avctx;
    struct v4l2_ext_controls ctrls = { { 0 } };
    struct v4l2_ext_control ctrl = { 0 };
    int quality = avctx->global_quality;

    if (quality <= 0)
        return;

    if (avctx->flags & AV_CODEC_FLAG_QSCALE)
        quality /= FF_QP2LAMBDA;

    if (quality < 1 || quality > 100) {
        av_log(avctx, AV_LOG_WARNING,
               "Invalid JPEG quality %d (must be 1-100), using the driver default\n",
               quality);
        return;
    }

    ctrls.ctrl_class = V4L2_CTRL_CLASS_JPEG;
    ctrls.controls = &ctrl;
    ctrls.count = 1;

    ctrl.id = V4L2_CID_JPEG_COMPRESSION_QUALITY;
    ctrl.value = quality;

    if (ioctl(s->fd, VIDIOC_S_EXT_CTRLS, &ctrls) < 0)
        av_log(avctx, AV_LOG_WARNING, "Failed to set JPEG compression quality: %s\n",
               strerror(errno));
    else
        av_log(avctx, AV_LOG_DEBUG, "Encoder: JPEG compression quality = %d\n", quality);
}

static int v4l2_set_jpeg_rotation(V4L2m2mContext *s)
{
    AVCodecContext *avctx = s->avctx;
    V4L2m2mPriv *priv = avctx->priv_data;
    struct v4l2_control ctrl = { 0 };

    if (!priv || !priv->rotate)
        return 0;

    ctrl.id = V4L2_CID_ROTATE;
    ctrl.value = priv->rotate;

    if (ioctl(s->fd, VIDIOC_S_CTRL, &ctrl) < 0) {
        int err = errno;

        av_log(avctx, AV_LOG_ERROR, "Failed to set JPEG rotation to %d: %s\n",
               priv->rotate, strerror(err));
        return AVERROR(err);
    }
    if (((int64_t)ctrl.value - priv->rotate) % 360) {
        av_log(avctx, AV_LOG_ERROR, "Driver changed JPEG rotation from %d to %d\n",
               priv->rotate, ctrl.value);
        return AVERROR(EINVAL);
    }
    av_log(avctx, AV_LOG_DEBUG, "Encoder: JPEG rotation = %d\n", ctrl.value);
    return 0;
}

static int v4l2_prepare_encoder(V4L2m2mContext *s)
{
    /**
     * requirements
     */
    v4l2_subscribe_eos_event(s);

    /**
     * settings
     */
    v4l2_set_jpeg_quality(s);
    return v4l2_set_jpeg_rotation(s);
}

static int v4l2_send_frame(AVCodecContext *avctx, const AVFrame *frame)
{
    V4L2m2mContext *s = ((V4L2m2mPriv*)avctx->priv_data)->context;
    V4L2Context *const output = &s->output;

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
    output->av_pix_fmt = avctx->pix_fmt;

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
    if (pix_fmt_output != avctx->pix_fmt) {
        av_log(avctx, AV_LOG_ERROR, "Encoder requires %s pixel format.\n",
               av_get_pix_fmt_name(pix_fmt_output) ?: "an unknown");
        return AVERROR(EINVAL);
    }
    if (V4L2_TYPE_IS_MULTIPLANAR(output->type) ?
        output->format.fmt.pix_mp.width != avctx->width ||
        output->format.fmt.pix_mp.height != avctx->height :
        output->format.fmt.pix.width != avctx->width ||
        output->format.fmt.pix.height != avctx->height) {
        av_log(avctx, AV_LOG_ERROR, "Encoder cannot represent the requested dimensions.\n");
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

static const AVOption mjpeg_enc_options[] = {
    V4L_M2M_DEFAULT_OPTS,
    { "num_capture_buffers", "Number of buffers in the capture context",
        OFFSET(num_capture_buffers), AV_OPT_TYPE_INT, {.i64 = 4 }, 4, INT_MAX, FLAGS },
    { "rotate", "Rotate in degrees (nonzero angles require driver support)",
        OFFSET(rotate), AV_OPT_TYPE_INT, {.i64 = 0 }, 0, 270, FLAGS },
    { NULL },
};

static const FFCodecDefault v4l2_m2m_defaults[] = {
    { "qmin", "-1" },
    { "qmax", "-1" },
    { NULL },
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
        CODEC_PIXFMTS(AV_PIX_FMT_NV12, AV_PIX_FMT_NV21, AV_PIX_FMT_YUV420P, \
                      AV_PIX_FMT_NV16, AV_PIX_FMT_NV24, AV_PIX_FMT_YUYV422, \
                      AV_PIX_FMT_YVYU422, AV_PIX_FMT_UYVY422), \
        .p.capabilities = AV_CODEC_CAP_HARDWARE | AV_CODEC_CAP_DELAY, \
        .color_ranges   = AVCOL_RANGE_MPEG, \
        .caps_internal  = FF_CODEC_CAP_NOT_INIT_THREADSAFE | \
                          FF_CODEC_CAP_INIT_CLEANUP, \
        .p.wrapper_name = "v4l2m2m", \
    }

M2MENC(mjpeg, "MJPEG", mjpeg_enc_options, AV_CODEC_ID_MJPEG);

/******************************************************************************
 *
 *                  Decoder
 *
 ******************************************************************************/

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

    /* 2. get the capture format */
    capture->format.type = capture->type;
    ret = ioctl(s->fd, VIDIOC_G_FMT, &capture->format);
    if (ret) {
        av_log(avctx, AV_LOG_WARNING, "VIDIOC_G_FMT ioctl\n");
        return ret;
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

        if (sw_pix_fmt == AV_PIX_FMT_NONE)
            return AVERROR(EINVAL);
        capture->av_pix_fmt = sw_pix_fmt;
        avctx->sw_pix_fmt = sw_pix_fmt;
        if (ff_v4l2_buffer_can_export_drm(sw_pix_fmt))
            pix_fmts[n++] = AV_PIX_FMT_DRM_PRIME;
        pix_fmts[n++] = sw_pix_fmt;
        pix_fmts[n]   = AV_PIX_FMT_NONE;

        ret = ff_get_format(avctx, pix_fmts);
        if (ret < 0)
            return ret;
        avctx->pix_fmt = ret;
    }

    /* 3. set the crop parameters */
    selection.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    selection.r.height = capture->height ? capture->height : avctx->coded_height;
    selection.r.width = capture->width ? capture->width : avctx->coded_width;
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

    /* 4. init the capture context now that we have the capture format */
    if (avctx->pix_fmt == AV_PIX_FMT_DRM_PRIME) {
        ret = ff_v4l2_m2m_init_drm_hw_frames(s, capture->av_pix_fmt);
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

static int v4l2_receive_frame(AVCodecContext *avctx, AVFrame *frame)
{
    V4L2JpegDecContext *priv = avctx->priv_data;
    V4L2m2mContext *s = priv->v4l2.context;
    V4L2Context *const capture = &s->capture;
    V4L2Context *const output = &s->output;
    int ret;

    if (!priv->picture_pending) {
        if (!s->buf_pkt.size) {
            ret = ff_decode_get_packet(avctx, &s->buf_pkt);
            if (ret < 0)
                return ret;
        }

        ret = ff_v4l2_context_enqueue_packet(output, &s->buf_pkt);
        if (ret == AVERROR(EAGAIN))
            return ret;
        av_packet_unref(&s->buf_pkt);
        if (ret < 0)
            return ret;

        priv->picture_pending = 1;
        ret = v4l2_try_start(avctx);
        if (ret < 0)
            return ret;
    }

    /* JPEG has exactly one completion per picture and no delayed frames.
     * Do not issue DECODER_CMD_STOP: simple image devices need not implement
     * it, and STREAMOFF would discard pictures rather than drain them. */
    ret = ff_v4l2_context_dequeue_frame(capture, frame, -1);
    if (ret != AVERROR(EAGAIN))
        priv->picture_pending = 0;
    return ret;
}

static av_cold int v4l2_decode_init(AVCodecContext *avctx)
{
    V4L2Context *capture, *output;
    V4L2m2mContext *s;
    V4L2JpegDecContext *dec = avctx->priv_data;
    V4L2m2mPriv *priv = &dec->v4l2;
    int width, height;
    int ret;

    if (dec->downscale != 1 && dec->downscale != 2 &&
        dec->downscale != 4 && dec->downscale != 8) {
        av_log(avctx, AV_LOG_ERROR,
               "Invalid JPEG downscale factor %d (must be 1, 2, 4, or 8)\n",
               dec->downscale);
        return AVERROR(EINVAL);
    }

    ret = ff_v4l2_m2m_create_context(priv, &s);
    if (ret < 0)
        return ret;

    capture = &s->capture;
    output = &s->output;

    width  = avctx->coded_width  ? avctx->coded_width  : avctx->width;
    height = avctx->coded_height ? avctx->coded_height : avctx->height;

    /* if these dimensions are invalid (ie, 0 or too small) an event will be raised
     * by the v4l2 driver; this event will trigger a full pipeline reconfig and
     * the proper values will be retrieved from the kernel driver.
     */
    output->width  = width;
    output->height = height;
    if (dec->downscale > 1 && width > 0 && height > 0) {
        capture->width  = (width  + dec->downscale - 1) / dec->downscale;
        capture->height = (height + dec->downscale - 1) / dec->downscale;
    } else {
        capture->width  = width;
        capture->height = height;
    }

    output->av_codec_id = avctx->codec_id;
    output->av_pix_fmt  = AV_PIX_FMT_NONE;

    capture->av_codec_id = AV_CODEC_ID_RAWVIDEO;
    /* The parser's planar JPEG format describes the compressed sampling,
     * not the hardware's raw memory layout. Preserve gray; honor explicit
     * output_format if requested; otherwise negotiate NV21 (or YUYV422 on
     * mso9385-njpd via v4l2_prepare_contexts). */
    if (dec->output_format != AV_PIX_FMT_NONE)
        capture->av_pix_fmt = dec->output_format;
    else
        capture->av_pix_fmt = avctx->pix_fmt == AV_PIX_FMT_GRAY8 ?
                              AV_PIX_FMT_GRAY8 : AV_PIX_FMT_NV21;

    s->avctx = avctx;
    ret = ff_v4l2_m2m_codec_init(priv);
    if (ret) {
        av_log(avctx, AV_LOG_ERROR, "can't configure decoder\n");
        return ret;
    }

    if (dec->output_format != AV_PIX_FMT_NONE &&
        capture->av_pix_fmt != dec->output_format) {
        av_log(avctx, AV_LOG_WARNING,
               "Requested JPEG capture format %s unavailable; driver selected %s\n",
               av_get_pix_fmt_name(dec->output_format) ?: "unknown",
               av_get_pix_fmt_name(capture->av_pix_fmt) ?: "unknown");
    }

    if (dec->downscale > 1 && capture->width > 0 && capture->height > 0) {
        ret = ff_set_dimensions(avctx, capture->width, capture->height);
        if (ret < 0)
            return ret;
    }

    return v4l2_prepare_decoder(s);
}

static av_cold int v4l2_decode_close(AVCodecContext *avctx)
{
    return ff_v4l2_m2m_codec_end(avctx->priv_data);
}

#undef FLAGS
#define FLAGS AV_OPT_FLAG_VIDEO_PARAM | AV_OPT_FLAG_DECODING_PARAM
#define DEC_OFFSET(x) offsetof(V4L2JpegDecContext, x)

static const AVOption mjpeg_dec_options[] = {
    V4L_M2M_DEFAULT_OPTS,
    { "num_capture_buffers", "Number of buffers in the capture context",
        OFFSET(num_capture_buffers), AV_OPT_TYPE_INT, {.i64 = 20}, 2, INT_MAX, FLAGS },
    { "output_format", "Requested capture pixel format (e.g. nv21, gray, bgra, rgba, rgb565le, rgb24, bgr24, yuyv422)",
        DEC_OFFSET(output_format), AV_OPT_TYPE_PIXEL_FMT, {.i64 = AV_PIX_FMT_NONE}, AV_PIX_FMT_NONE, INT_MAX, FLAGS },
    { "pix_fmt", "Alias for output_format",
        DEC_OFFSET(output_format), AV_OPT_TYPE_PIXEL_FMT, {.i64 = AV_PIX_FMT_NONE}, AV_PIX_FMT_NONE, INT_MAX, FLAGS },
    { "downscale", "Hardware JPEG output downscale factor (1, 2, 4, or 8)",
        DEC_OFFSET(downscale), AV_OPT_TYPE_INT, {.i64 = 1}, 1, 8, FLAGS },
    { "scale", "Alias for downscale (1, 2, 4, or 8)",
        DEC_OFFSET(downscale), AV_OPT_TYPE_INT, {.i64 = 1}, 1, 8, FLAGS },
    { NULL},
};

static const AVCodecHWConfigInternal *const v4l2_m2m_jpeg_dec_hw_configs[] = {
    HW_CONFIG_INTERNAL(DRM_PRIME),
    NULL
};

#define M2MDEC_CLASS(NAME, OPTIONS_NAME) \
    static const AVClass v4l2_m2m_ ## NAME ## _dec_class = { \
        .class_name = #NAME "_v4l2m2m_decoder", \
        .item_name  = av_default_item_name, \
        .option     = OPTIONS_NAME, \
        .version    = LIBAVUTIL_VERSION_INT, \
    };

#define M2MDEC(NAME, LONGNAME, OPTIONS_NAME, CODEC, bsf_name) \
    M2MDEC_CLASS(NAME, OPTIONS_NAME) \
    const FFCodec ff_ ## NAME ## _v4l2m2m_decoder = { \
        .p.name         = #NAME "_v4l2m2m" , \
        CODEC_LONG_NAME("V4L2 mem2mem " LONGNAME " decoder wrapper"), \
        .p.type         = AVMEDIA_TYPE_VIDEO, \
        .p.id           = CODEC , \
        .priv_data_size = sizeof(V4L2JpegDecContext), \
        .p.priv_class   = &v4l2_m2m_ ## NAME ## _dec_class, \
        .init           = v4l2_decode_init, \
        FF_CODEC_RECEIVE_FRAME_CB(v4l2_receive_frame), \
        .close          = v4l2_decode_close, \
        .bsfs           = bsf_name, \
        .hw_configs     = v4l2_m2m_jpeg_dec_hw_configs, \
        .p.capabilities = AV_CODEC_CAP_HARDWARE | AV_CODEC_CAP_DELAY | AV_CODEC_CAP_AVOID_PROBING, \
        .caps_internal  = FF_CODEC_CAP_NOT_INIT_THREADSAFE | \
                          FF_CODEC_CAP_INIT_CLEANUP, \
        .p.wrapper_name = "v4l2m2m", \
    }

M2MDEC(mjpeg, "MJPEG", mjpeg_dec_options, AV_CODEC_ID_MJPEG, NULL);

#undef DEC_OFFSET
#undef OFFSET
#undef FLAGS
