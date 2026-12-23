/*
 * V4L mem2mem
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
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <dirent.h>
#include <fcntl.h>
#include <stdbool.h>
#include "config_components.h"
#include "libavcodec/avcodec.h"
#include "libavutil/mem.h"
#include "libavutil/hwcontext.h"
#include "libavutil/hwcontext_drm.h"
#include "libavutil/pixdesc.h"
#include "libavutil/imgutils.h"
#include "libavutil/pixfmt.h"
#include "libavutil/refstruct.h"
#include "v4l2_context.h"
#include "v4l2_fmt.h"
#include "v4l2_m2m.h"

static inline int v4l2_splane_video(struct v4l2_capability *cap)
{
    if (cap->capabilities & (V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_VIDEO_OUTPUT) &&
        cap->capabilities & V4L2_CAP_STREAMING)
        return 1;

    if (cap->capabilities & V4L2_CAP_VIDEO_M2M)
        return 1;

    return 0;
}

static inline int v4l2_mplane_video(struct v4l2_capability *cap)
{
    if (cap->capabilities & (V4L2_CAP_VIDEO_CAPTURE_MPLANE | V4L2_CAP_VIDEO_OUTPUT_MPLANE) &&
        cap->capabilities & V4L2_CAP_STREAMING)
        return 1;

    if (cap->capabilities & V4L2_CAP_VIDEO_M2M_MPLANE)
        return 1;

    return 0;
}

static bool v4l2_encoder_full_range(const V4L2m2mContext *s)
{
    return s->avctx && s->output.av_codec_id == AV_CODEC_ID_RAWVIDEO &&
           (s->capture.av_codec_id == AV_CODEC_ID_H264 ||
            s->capture.av_codec_id == AV_CODEC_ID_HEVC) &&
           s->avctx->color_range == AVCOL_RANGE_JPEG;
}

static bool v4l2_encoder_color_matches(const struct v4l2_format *requested,
                                      const struct v4l2_format *actual)
{
    const bool mplane = V4L2_TYPE_IS_MULTIPLANAR(requested->type);
#define COLOR_FIELD(f, member) (mplane ? (f)->fmt.pix_mp.member : (f)->fmt.pix.member)
    const unsigned int colorspace = COLOR_FIELD(actual, colorspace);
    unsigned int ycbcr = COLOR_FIELD(actual, ycbcr_enc);
    unsigned int xfer = COLOR_FIELD(actual, xfer_func);

    /* A driver can report the colorspace's standard matrix and transfer
     * implicitly. An unspecified colorspace is not enough to resolve them. */
    if (colorspace != V4L2_COLORSPACE_DEFAULT) {
        if (ycbcr == V4L2_YCBCR_ENC_DEFAULT)
            ycbcr = V4L2_MAP_YCBCR_ENC_DEFAULT(colorspace);
        if (xfer == V4L2_XFER_FUNC_DEFAULT)
            xfer = V4L2_MAP_XFER_FUNC_DEFAULT(colorspace);
    }

    return (!COLOR_FIELD(requested, colorspace) ||
            COLOR_FIELD(requested, colorspace) == colorspace) &&
           (!COLOR_FIELD(requested, ycbcr_enc) ||
            COLOR_FIELD(requested, ycbcr_enc) == ycbcr) &&
           (!COLOR_FIELD(requested, xfer_func) ||
            COLOR_FIELD(requested, xfer_func) == xfer) &&
           (!COLOR_FIELD(requested, quantization) ||
            COLOR_FIELD(requested, quantization) == COLOR_FIELD(actual, quantization));
#undef COLOR_FIELD
}

static void v4l2_set_encoder_color(V4L2m2mContext *s)
{
    static const enum v4l2_colorspace primaries[] = {
        [AVCOL_PRI_BT709]     = V4L2_COLORSPACE_REC709,
        [AVCOL_PRI_BT470M]    = V4L2_COLORSPACE_470_SYSTEM_M,
        [AVCOL_PRI_BT470BG]   = V4L2_COLORSPACE_470_SYSTEM_BG,
        [AVCOL_PRI_SMPTE170M] = V4L2_COLORSPACE_SMPTE170M,
        [AVCOL_PRI_SMPTE240M] = V4L2_COLORSPACE_SMPTE240M,
        [AVCOL_PRI_BT2020]    = V4L2_COLORSPACE_BT2020,
        [AVCOL_PRI_SMPTE431]  = V4L2_COLORSPACE_DCI_P3,
    };
    static const struct {
        enum v4l2_ycbcr_encoding ycbcr;
        enum v4l2_colorspace nominal_colorspace;
    } matrices[] = {
        [AVCOL_SPC_BT709]      = { V4L2_YCBCR_ENC_709,            V4L2_COLORSPACE_REC709 },
        [AVCOL_SPC_BT470BG]    = { V4L2_YCBCR_ENC_601,            V4L2_COLORSPACE_470_SYSTEM_BG },
        [AVCOL_SPC_SMPTE170M]  = { V4L2_YCBCR_ENC_601,            V4L2_COLORSPACE_SMPTE170M },
        [AVCOL_SPC_SMPTE240M]  = { V4L2_YCBCR_ENC_SMPTE240M,       V4L2_COLORSPACE_SMPTE240M },
        [AVCOL_SPC_BT2020_NCL] = { V4L2_YCBCR_ENC_BT2020,          V4L2_COLORSPACE_BT2020 },
        [AVCOL_SPC_BT2020_CL]  = { V4L2_YCBCR_ENC_BT2020_CONST_LUM, V4L2_COLORSPACE_BT2020 },
    };
    static const struct {
        enum v4l2_xfer_func xfer;
        enum v4l2_colorspace nominal_colorspace;
    } transfers[] = {
        [AVCOL_TRC_BT709]        = { V4L2_XFER_FUNC_709,       V4L2_COLORSPACE_REC709 },
        [AVCOL_TRC_SMPTE170M]    = { V4L2_XFER_FUNC_709,       V4L2_COLORSPACE_SMPTE170M },
        [AVCOL_TRC_SMPTE240M]    = { V4L2_XFER_FUNC_SMPTE240M, V4L2_COLORSPACE_SMPTE240M },
        [AVCOL_TRC_BT2020_10]    = { V4L2_XFER_FUNC_709,       V4L2_COLORSPACE_BT2020 },
        [AVCOL_TRC_BT2020_12]    = { V4L2_XFER_FUNC_709,       V4L2_COLORSPACE_BT2020 },
        [AVCOL_TRC_IEC61966_2_1] = { V4L2_XFER_FUNC_SRGB,      V4L2_COLORSPACE_SRGB },
        [AVCOL_TRC_LINEAR]      = { .xfer = V4L2_XFER_FUNC_NONE },
        [AVCOL_TRC_SMPTE2084]   = { .xfer = V4L2_XFER_FUNC_SMPTE2084 },
        [AVCOL_TRC_ARIB_STD_B67] = { .xfer = V4L2_XFER_FUNC_ARIB_STD_B67 },
    };
    const AVCodecContext *avctx = s->avctx;
    struct v4l2_format *fmt = &s->output.format;
    enum v4l2_colorspace colorspace = V4L2_COLORSPACE_DEFAULT;
    enum v4l2_ycbcr_encoding ycbcr = V4L2_YCBCR_ENC_DEFAULT;
    enum v4l2_quantization quantization = V4L2_QUANTIZATION_DEFAULT;
    enum v4l2_xfer_func xfer = V4L2_XFER_FUNC_DEFAULT;

    if (!avctx || s->output.av_codec_id != AV_CODEC_ID_RAWVIDEO ||
        (s->capture.av_codec_id != AV_CODEC_ID_H264 &&
         s->capture.av_codec_id != AV_CODEC_ID_HEVC))
        return;

    if ((unsigned)avctx->color_primaries < FF_ARRAY_ELEMS(primaries))
        colorspace = primaries[avctx->color_primaries];

    /* Use the nominal colorspace when only the matrix or transfer is set. */
    if ((unsigned)avctx->colorspace < FF_ARRAY_ELEMS(matrices)) {
        ycbcr = matrices[avctx->colorspace].ycbcr;
        if (colorspace == V4L2_COLORSPACE_DEFAULT)
            colorspace = matrices[avctx->colorspace].nominal_colorspace;
    }
    if ((unsigned)avctx->color_trc < FF_ARRAY_ELEMS(transfers)) {
        xfer = transfers[avctx->color_trc].xfer;
        if (colorspace == V4L2_COLORSPACE_DEFAULT)
            colorspace = transfers[avctx->color_trc].nominal_colorspace;
    }
    if (colorspace != V4L2_COLORSPACE_DEFAULT) {
        if (ycbcr == V4L2_YCBCR_ENC_DEFAULT)
            ycbcr = V4L2_MAP_YCBCR_ENC_DEFAULT(colorspace);
        if (xfer == V4L2_XFER_FUNC_DEFAULT)
            xfer = V4L2_MAP_XFER_FUNC_DEFAULT(colorspace);
    }

    if (avctx->color_range == AVCOL_RANGE_JPEG)
        quantization = V4L2_QUANTIZATION_FULL_RANGE;
    else if (avctx->color_range == AVCOL_RANGE_MPEG)
        quantization = V4L2_QUANTIZATION_LIM_RANGE;

    if (colorspace == V4L2_COLORSPACE_DEFAULT && ycbcr == V4L2_YCBCR_ENC_DEFAULT &&
        xfer == V4L2_XFER_FUNC_DEFAULT && quantization == V4L2_QUANTIZATION_DEFAULT)
        return;

    if (V4L2_TYPE_IS_MULTIPLANAR(s->output.type)) {
        fmt->fmt.pix_mp.colorspace = colorspace;
        fmt->fmt.pix_mp.ycbcr_enc = ycbcr;
        fmt->fmt.pix_mp.quantization = quantization;
        fmt->fmt.pix_mp.xfer_func = xfer;
    } else {
        fmt->fmt.pix.colorspace = colorspace;
        fmt->fmt.pix.priv = V4L2_PIX_FMT_PRIV_MAGIC;
        fmt->fmt.pix.ycbcr_enc = ycbcr;
        fmt->fmt.pix.quantization = quantization;
        fmt->fmt.pix.xfer_func = xfer;
    }
}

static int v4l2_prepare_contexts(V4L2m2mContext *s, int probe)
{
    struct v4l2_capability cap;
    void *log_ctx = s->avctx;
    int ret;

    s->capture.done = s->output.done = 0;
    s->capture.name = "capture";
    s->output.name = "output";

    memset(&cap, 0, sizeof(cap));
    ret = ioctl(s->fd, VIDIOC_QUERYCAP, &cap);
    if (ret < 0)
        return ret;
    if (s->output.av_codec_id == AV_CODEC_ID_MJPEG) {
        const char *driver = (const char *)cap.driver;

        if (!strcmp(driver, "mso9385-njpd"))
            s->capture.av_pix_fmt = AV_PIX_FMT_YUYV422;
        /* histb-jpgd keeps s->capture.av_pix_fmt as configured by v4l2_decode_init. */
    }
    if (s->output.av_codec_id == AV_CODEC_ID_PNG) {
        const char *driver = (const char *)cap.driver;

        if (!strcmp(driver, "histb-png"))
            s->capture.av_pix_fmt = AV_PIX_FMT_RGBA;
        else if (!strcmp(driver, "mso9385-gpd"))
            s->capture.av_pix_fmt = AV_PIX_FMT_BGRA;
        else
            return AVERROR(ENODEV);
    }
    if (v4l2_encoder_full_range(s)) {
        const char *driver = (const char *)cap.driver;

        if (s->capture.av_codec_id == AV_CODEC_ID_H264) {
            if (strcmp(driver, "mso9385-mfe") &&
                (strcmp(driver, "histb-venc") || !v4l2_mplane_video(&cap)))
                return AVERROR(ENODEV);
        } else if (strcmp(driver, "mso9385-mhe")) {
            return AVERROR(ENODEV);
        }
    }
#if CONFIG_MPEG1_V4L2M2M_DECODER
    if (!probe && s->output.av_codec_id == AV_CODEC_ID_MPEG1VIDEO)
        s->mpeg1.enabled = (!strcmp((const char *)cap.driver, "histb-vdec") &&
                            !strncmp((const char *)cap.card,
                                     "HiSilicon Hi3798CV200 VDH",
                                     sizeof("HiSilicon Hi3798CV200 VDH") - 1)) ||
                           (!strcmp((const char *)cap.driver, "gk-vdec") &&
                            !strncmp((const char *)cap.card,
                                     "Goke GK6323V100C VDH decoder",
                                     sizeof("Goke GK6323V100C VDH decoder") - 1));
#endif
#if CONFIG_VP6_V4L2M2M_DECODER || CONFIG_VP6F_V4L2M2M_DECODER
    if ((s->output.av_codec_id == AV_CODEC_ID_VP6 ||
         s->output.av_codec_id == AV_CODEC_ID_VP6F) &&
        ((strcmp((const char *)cap.driver, "histb-vdec") ||
          strncmp((const char *)cap.card, "HiSilicon Hi3798CV200 VDH",
                  sizeof("HiSilicon Hi3798CV200 VDH") - 1)) &&
         strcmp((const char *)cap.driver, "gk-vdec")))
        return AVERROR(ENODEV);
#endif

    av_log(log_ctx, probe ? AV_LOG_DEBUG : AV_LOG_INFO,
                     "driver '%s' on card '%s' in %s mode\n", cap.driver, cap.card,
                     v4l2_mplane_video(&cap) ? "mplane" :
                     v4l2_splane_video(&cap) ? "splane" : "unknown");

    if (v4l2_mplane_video(&cap)) {
        s->capture.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        s->output.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
        return 0;
    }

    if (v4l2_splane_video(&cap)) {
        s->capture.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        s->output.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
        return 0;
    }

    return AVERROR(EINVAL);
}

static int v4l2_probe_driver(V4L2m2mContext *s)
{
    void *log_ctx = s->avctx;
    int ret;

    s->fd = open(s->devname, O_RDWR | O_NONBLOCK, 0);
    if (s->fd < 0)
        return AVERROR(errno);

    ret = v4l2_prepare_contexts(s, 1);
    if (ret < 0)
        goto done;

    ret = ff_v4l2_context_get_format(&s->output, 1);
    if (ret) {
        av_log(log_ctx, AV_LOG_DEBUG, "v4l2 output format not supported\n");
        goto done;
    }

    ret = ff_v4l2_context_get_format(&s->capture, 1);
    if (ret) {
        av_log(log_ctx, AV_LOG_DEBUG, "v4l2 capture format not supported\n");
        goto done;
    }

done:
    if (close(s->fd) < 0) {
        ret = AVERROR(errno);
        av_log(log_ctx, AV_LOG_ERROR, "failure closing %s (%s)\n", s->devname, av_err2str(AVERROR(errno)));
    }

    s->fd = -1;

    return ret;
}

static av_cold int v4l2_configure_contexts(V4L2m2mContext *s)
{
    void *log_ctx = s->avctx;
    int ret;
    struct v4l2_format ofmt, cfmt;

    s->fd = open(s->devname, O_RDWR | O_NONBLOCK, 0);
    if (s->fd < 0)
        return AVERROR(errno);

    ret = v4l2_prepare_contexts(s, 0);
    if (ret < 0)
        goto error;

    ofmt = s->output.format;
    cfmt = s->capture.format;
    av_log(log_ctx, AV_LOG_INFO, "requesting formats: output=%s/%s capture=%s/%s\n",
                                 av_fourcc2str(V4L2_TYPE_IS_MULTIPLANAR(ofmt.type) ?
                                               ofmt.fmt.pix_mp.pixelformat :
                                               ofmt.fmt.pix.pixelformat),
                                 av_get_pix_fmt_name(s->output.av_pix_fmt) ?: "none",
                                 av_fourcc2str(V4L2_TYPE_IS_MULTIPLANAR(cfmt.type) ?
                                               cfmt.fmt.pix_mp.pixelformat :
                                               cfmt.fmt.pix.pixelformat),
                                 av_get_pix_fmt_name(s->capture.av_pix_fmt) ?: "none");

    v4l2_set_encoder_color(s);
    ofmt = s->output.format;
    ret = ff_v4l2_context_set_format(&s->output);
    if (ret) {
        av_log(log_ctx, AV_LOG_ERROR, "can't set v4l2 output format\n");
        goto error;
    }

    ret = ff_v4l2_context_set_format(&s->capture);
    if (ret) {
        av_log(log_ctx, AV_LOG_ERROR, "can't to set v4l2 capture format\n");
        goto error;
    }

    if (s->output.av_codec_id == AV_CODEC_ID_RAWVIDEO &&
        (s->capture.av_codec_id == AV_CODEC_ID_H264 ||
         s->capture.av_codec_id == AV_CODEC_ID_HEVC) &&
        (!v4l2_encoder_color_matches(&ofmt, &s->output.format) ||
         !v4l2_encoder_color_matches(&ofmt, &s->capture.format))) {
        av_log(log_ctx, AV_LOG_ERROR, "V4L2 encoder did not preserve requested colorimetry\n");
        ret = AVERROR(ENOTSUP);
        goto error;
    }
    if (s->output.av_codec_id == AV_CODEC_ID_PNG) {
        const struct v4l2_pix_format *out = &s->output.format.fmt.pix;
        const struct v4l2_pix_format *cap = &s->capture.format.fmt.pix;
        unsigned int align = s->capture.av_pix_fmt == AV_PIX_FMT_BGRA ? 8 : 16;
        unsigned int stride = FFALIGN(s->capture.width * 4, align);

        if (s->output.type != V4L2_BUF_TYPE_VIDEO_OUTPUT ||
            s->capture.type != V4L2_BUF_TYPE_VIDEO_CAPTURE ||
            ff_v4l2_format_v4l2_to_avcodec(out->pixelformat) != AV_CODEC_ID_PNG ||
            ff_v4l2_format_v4l2_to_avfmt(cap->pixelformat, AV_CODEC_ID_RAWVIDEO) != s->capture.av_pix_fmt ||
            out->width != s->output.width || out->height != s->output.height ||
            cap->width != s->capture.width || cap->height != s->capture.height ||
            cap->bytesperline != stride ||
            cap->sizeimage != stride * cap->height) {
            av_log(log_ctx, AV_LOG_ERROR, "Unsupported V4L2 PNG queue format\n");
            ret = AVERROR(EINVAL);
            goto error;
        }
    }

    ret = ff_v4l2_context_init(&s->output);
    if (ret) {
        av_log(log_ctx, AV_LOG_ERROR, "no v4l2 output context's buffers\n");
        goto error;
    }

    /* decoder's buffers need to be updated at a later stage */
    if (s->avctx && !av_codec_is_decoder(s->avctx->codec)) {
        ret = ff_v4l2_context_init(&s->capture);
        if (ret) {
            av_log(log_ctx, AV_LOG_ERROR, "no v4l2 capture context's buffers\n");
            goto error;
        }
    }

    return 0;

error:
    if (close(s->fd) < 0) {
        ret = AVERROR(errno);
        av_log(log_ctx, AV_LOG_ERROR, "error closing %s (%s)\n",
            s->devname, av_err2str(AVERROR(errno)));
    }
    s->fd = -1;

    return ret;
}

/******************************************************************************
 *
 *                  V4L2 M2M Interface
 *
 ******************************************************************************/
int ff_v4l2_m2m_codec_reinit(V4L2m2mContext *s)
{
    void *log_ctx = s->avctx;
    int ret;

    av_log(log_ctx, AV_LOG_DEBUG, "reinit context\n");

    /* 1. streamoff */
    ret = ff_v4l2_context_set_status(&s->capture, VIDIOC_STREAMOFF);
    if (ret)
        av_log(log_ctx, AV_LOG_ERROR, "capture VIDIOC_STREAMOFF\n");

    /* 2. unmap the capture buffers (v4l2 and ffmpeg):
     *    we must wait for all references to be released before being allowed
     *    to queue new buffers.
     */
    av_log(log_ctx, AV_LOG_DEBUG, "waiting for user to release AVBufferRefs\n");
    if (atomic_load(&s->refcount))
        while(sem_wait(&s->refsync) == -1 && errno == EINTR);

    ff_v4l2_context_release(&s->capture);

    /* 3. get the new capture format */
    ret = ff_v4l2_context_get_format(&s->capture, 0);
    if (ret) {
        av_log(log_ctx, AV_LOG_ERROR, "query the new capture format\n");
        return ret;
    }

    /* 4. set the capture format */
    ret = ff_v4l2_context_set_format(&s->capture);
    if (ret) {
        av_log(log_ctx, AV_LOG_ERROR, "setting capture format\n");
        return ret;
    }

    if (s->avctx && s->avctx->pix_fmt == AV_PIX_FMT_DRM_PRIME) {
        ff_v4l2_context_select_drm_tiled_format(&s->capture);
        ret = ff_v4l2_m2m_init_drm_hw_frames(s, s->capture.av_pix_fmt);
        if (ret < 0)
            return ret;
    }

    /* 5. complete reinit */
    s->draining = 0;
    s->reinit = 0;

    return 0;
}

static void v4l2_m2m_destroy_context(AVRefStructOpaque unused, void *context)
{
    V4L2m2mContext *s = context;

    ff_v4l2_context_release(&s->capture);
    if (s->refsync_initialized)
        sem_destroy(&s->refsync);

    if (s->fd >= 0)
        close(s->fd);
    av_frame_free(&s->frame);
    av_packet_unref(&s->buf_pkt);
}

av_cold int ff_v4l2_m2m_codec_end(V4L2m2mPriv *priv)
{
    V4L2m2mContext *s = priv->context;
    int ret;

    if (!s)
        return 0;

    if (s->fd >= 0) {
        ret = ff_v4l2_context_set_status(&s->output, VIDIOC_STREAMOFF);
        if (ret)
            av_log(s->avctx, AV_LOG_ERROR, "VIDIOC_STREAMOFF %s\n", s->output.name);

        ret = ff_v4l2_context_set_status(&s->capture, VIDIOC_STREAMOFF);
        if (ret)
            av_log(s->avctx, AV_LOG_ERROR, "VIDIOC_STREAMOFF %s\n", s->capture.name);
    }

    ff_v4l2_context_release(&s->output);
    if (s->capture.defer_requeue)
        s->avctx = NULL;

    s->self_ref = NULL;
    av_refstruct_unref(&priv->context);

    return 0;
}

av_cold int ff_v4l2_m2m_codec_init(V4L2m2mPriv *priv)
{
    int ret = AVERROR(EINVAL);
    struct dirent *entry;
    DIR *dirp;

    V4L2m2mContext *s = priv->context;

    if (s->avctx && av_codec_is_encoder(s->avctx->codec) && !s->frame) {
        s->frame = av_frame_alloc();
        if (!s->frame)
            return AVERROR(ENOMEM);
    }

    dirp = opendir("/dev");
    if (!dirp)
        return AVERROR(errno);

    for (entry = readdir(dirp); entry; entry = readdir(dirp)) {

        if (strncmp(entry->d_name, "video", 5))
            continue;

        snprintf(s->devname, sizeof(s->devname), "/dev/%s", entry->d_name);
        av_log(s->avctx, AV_LOG_DEBUG, "probing device %s\n", s->devname);
        ret = v4l2_probe_driver(s);
        if (!ret)
            break;
    }

    closedir(dirp);

    if (ret) {
        av_log(s->avctx, AV_LOG_ERROR, "Could not find a valid device\n");
        memset(s->devname, 0, sizeof(s->devname));

        return ret;
    }

    av_log(s->avctx, AV_LOG_INFO, "Using device %s\n", s->devname);

    return v4l2_configure_contexts(s);
}

int ff_v4l2_m2m_create_context(V4L2m2mPriv *priv, V4L2m2mContext **s)
{
    *s = av_refstruct_alloc_ext(sizeof(**s), 0, NULL,
                                &v4l2_m2m_destroy_context);
    if (!*s)
        return AVERROR(ENOMEM);

    /* assign the context */
    priv->context = *s;
    (*s)->priv = priv;

    /* populate it */
    priv->context->capture.num_buffers = priv->num_capture_buffers;
    priv->context->output.num_buffers  = priv->num_output_buffers;
    priv->context->self_ref = priv->context;
    priv->context->fd = -1;

    atomic_init(&(*s)->refcount, 0);
    if (sem_init(&(*s)->refsync, 0, 0) < 0) {
        int ret = AVERROR(errno);

        av_refstruct_unref(&priv->context);
        *s = NULL;
        return ret;
    }
    (*s)->refsync_initialized = 1;

    return 0;
}

int ff_v4l2_m2m_init_drm_hw_frames(V4L2m2mContext *s, enum AVPixelFormat sw_pix_fmt)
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
