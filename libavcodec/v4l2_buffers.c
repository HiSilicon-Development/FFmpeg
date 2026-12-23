/*
 * V4L2 buffer helper functions.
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
#include <stdbool.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <fcntl.h>
#include <poll.h>
#include "libavcodec/avcodec.h"
#include "libavutil/attributes.h"
#include "libavutil/macros.h"
#include "libavutil/hwcontext.h"
#include "libavutil/hwcontext_drm.h"
#include "libavutil/hwcontext_v4l2request.h"
#include "libavutil/imgutils.h"
#include "libavutil/intreadwrite.h"
#include "libavutil/mastering_display_metadata.h"
#include "libavutil/mem.h"
#include "libavutil/pixdesc.h"
#include "libavutil/refstruct.h"
#include "decode.h"
#include "v4l2_context.h"
#include "v4l2_buffers.h"
#include "v4l2_fmt.h"
#include "v4l2_m2m.h"

#ifndef USEC_PER_SEC
#define USEC_PER_SEC 1000000
#endif

static AVRational v4l2_timebase = { 1, USEC_PER_SEC };

static inline V4L2m2mContext *buf_to_m2mctx(V4L2Buffer *buf)
{
    return V4L2_TYPE_IS_OUTPUT(buf->context->type) ?
        container_of(buf->context, V4L2m2mContext, output) :
        container_of(buf->context, V4L2m2mContext, capture);
}

static inline AVCodecContext *logger(V4L2Buffer *buf)
{
    return buf_to_m2mctx(buf)->avctx;
}

static enum v4l2_memory v4l2_context_memory(const V4L2Context *ctx)
{
    return ctx->memory ? ctx->memory : V4L2_MEMORY_MMAP;
}

static inline AVRational v4l2_get_timebase(V4L2Buffer *avbuf)
{
    V4L2m2mContext *s = buf_to_m2mctx(avbuf);

    if (s->avctx->pkt_timebase.num)
        return s->avctx->pkt_timebase;
    return s->avctx->time_base.num ? s->avctx->time_base : v4l2_timebase;
}

static inline void v4l2_set_pts(V4L2Buffer *out, int64_t pts)
{
    int64_t v4l2_pts;

    if (pts == AV_NOPTS_VALUE)
        pts = 0;

    /* convert pts to v4l2 timebase */
    v4l2_pts = av_rescale_q(pts, v4l2_get_timebase(out), v4l2_timebase);
    out->buf.timestamp.tv_usec = v4l2_pts % USEC_PER_SEC;
    out->buf.timestamp.tv_sec = v4l2_pts / USEC_PER_SEC;
}

static inline int64_t v4l2_get_pts(V4L2Buffer *avbuf)
{
    int64_t v4l2_pts;

    /* convert pts back to encoder timebase */
    v4l2_pts = (int64_t)avbuf->buf.timestamp.tv_sec * USEC_PER_SEC +
                        avbuf->buf.timestamp.tv_usec;

    return av_rescale_q(v4l2_pts, v4l2_timebase, v4l2_get_timebase(avbuf));
}

static enum AVColorPrimaries v4l2_get_color_primaries(V4L2Buffer *buf)
{
    enum v4l2_colorspace cs;

    cs = V4L2_TYPE_IS_MULTIPLANAR(buf->buf.type) ?
        buf->context->format.fmt.pix_mp.colorspace :
        buf->context->format.fmt.pix.colorspace;

    switch(cs) {
    case V4L2_COLORSPACE_REC709:
    case V4L2_COLORSPACE_SRGB:
    case V4L2_COLORSPACE_JPEG: return AVCOL_PRI_BT709;
    case V4L2_COLORSPACE_470_SYSTEM_M: return AVCOL_PRI_BT470M;
    case V4L2_COLORSPACE_470_SYSTEM_BG: return AVCOL_PRI_BT470BG;
    case V4L2_COLORSPACE_SMPTE170M: return AVCOL_PRI_SMPTE170M;
    case V4L2_COLORSPACE_SMPTE240M: return AVCOL_PRI_SMPTE240M;
    case V4L2_COLORSPACE_BT2020: return AVCOL_PRI_BT2020;
    case V4L2_COLORSPACE_DCI_P3: return AVCOL_PRI_SMPTE431;
    default:
        break;
    }

    return AVCOL_PRI_UNSPECIFIED;
}

static enum AVColorRange v4l2_get_color_range(V4L2Buffer *buf)
{
    enum v4l2_quantization qt;

    qt = V4L2_TYPE_IS_MULTIPLANAR(buf->buf.type) ?
        buf->context->format.fmt.pix_mp.quantization :
        buf->context->format.fmt.pix.quantization;

    if (qt == V4L2_QUANTIZATION_DEFAULT) {
        const struct v4l2_format *fmt = &buf->context->format;
        enum v4l2_colorspace cs = V4L2_TYPE_IS_MULTIPLANAR(fmt->type) ?
            fmt->fmt.pix_mp.colorspace : fmt->fmt.pix.colorspace;
        const AVPixFmtDescriptor *desc = av_pix_fmt_desc_get(buf->context->av_pix_fmt);

        if (cs != V4L2_COLORSPACE_DEFAULT)
            qt = V4L2_MAP_QUANTIZATION_DEFAULT(desc && (desc->flags & AV_PIX_FMT_FLAG_RGB),
                                             cs, 0);
    }
    switch (qt) {
    case V4L2_QUANTIZATION_LIM_RANGE: return AVCOL_RANGE_MPEG;
    case V4L2_QUANTIZATION_FULL_RANGE: return AVCOL_RANGE_JPEG;
    default:
        break;
    }

     return AVCOL_RANGE_UNSPECIFIED;
}

static enum AVColorSpace v4l2_get_color_space(V4L2Buffer *buf)
{
    enum v4l2_ycbcr_encoding ycbcr;
    enum v4l2_colorspace cs;

    cs = V4L2_TYPE_IS_MULTIPLANAR(buf->buf.type) ?
        buf->context->format.fmt.pix_mp.colorspace :
        buf->context->format.fmt.pix.colorspace;

    ycbcr = V4L2_TYPE_IS_MULTIPLANAR(buf->buf.type) ?
        buf->context->format.fmt.pix_mp.ycbcr_enc:
        buf->context->format.fmt.pix.ycbcr_enc;

    if (ycbcr == V4L2_YCBCR_ENC_DEFAULT && cs != V4L2_COLORSPACE_DEFAULT)
        ycbcr = V4L2_MAP_YCBCR_ENC_DEFAULT(cs);

    if (buf->context->av_pix_fmt != AV_PIX_FMT_NONE) {
        const AVPixFmtDescriptor *desc = av_pix_fmt_desc_get(buf->context->av_pix_fmt);

        if (desc && (desc->flags & AV_PIX_FMT_FLAG_RGB))
            return AVCOL_SPC_RGB;
    }
    switch (ycbcr) {
    case V4L2_YCBCR_ENC_709:
    case V4L2_YCBCR_ENC_XV709: return AVCOL_SPC_BT709;
    case V4L2_YCBCR_ENC_601:
    case V4L2_YCBCR_ENC_XV601:
        return cs == V4L2_COLORSPACE_SMPTE170M ? AVCOL_SPC_SMPTE170M : AVCOL_SPC_BT470BG;
    case V4L2_YCBCR_ENC_SMPTE240M: return AVCOL_SPC_SMPTE240M;
    case V4L2_YCBCR_ENC_BT2020: return AVCOL_SPC_BT2020_NCL;
    case V4L2_YCBCR_ENC_BT2020_CONST_LUM: return AVCOL_SPC_BT2020_CL;
    default: break;
    }

    return AVCOL_SPC_UNSPECIFIED;
}

static enum AVColorTransferCharacteristic v4l2_get_color_trc(V4L2Buffer *buf)
{
    enum v4l2_xfer_func xfer;
    enum v4l2_colorspace cs;

    cs = V4L2_TYPE_IS_MULTIPLANAR(buf->buf.type) ?
        buf->context->format.fmt.pix_mp.colorspace :
        buf->context->format.fmt.pix.colorspace;

    xfer = V4L2_TYPE_IS_MULTIPLANAR(buf->buf.type) ?
        buf->context->format.fmt.pix_mp.xfer_func:
        buf->context->format.fmt.pix.xfer_func;
    if (xfer == V4L2_XFER_FUNC_DEFAULT && cs != V4L2_COLORSPACE_DEFAULT)
        xfer = V4L2_MAP_XFER_FUNC_DEFAULT(cs);

    switch (xfer) {
    case V4L2_XFER_FUNC_709:
        return cs == V4L2_COLORSPACE_SMPTE170M ? AVCOL_TRC_SMPTE170M : AVCOL_TRC_BT709;
    case V4L2_XFER_FUNC_SRGB: return AVCOL_TRC_IEC61966_2_1;
    case V4L2_XFER_FUNC_SMPTE240M: return AVCOL_TRC_SMPTE240M;
    case V4L2_XFER_FUNC_NONE: return AVCOL_TRC_LINEAR;
    case V4L2_XFER_FUNC_SMPTE2084: return AVCOL_TRC_SMPTE2084;
    case V4L2_XFER_FUNC_ARIB_STD_B67: return AVCOL_TRC_ARIB_STD_B67;
    case V4L2_XFER_FUNC_DCI_P3: return AVCOL_TRC_SMPTE428;
    default:
        break;
    }

    return AVCOL_TRC_UNSPECIFIED;
}

static void v4l2_get_interlacing(AVFrame *frame, V4L2Buffer *buf)
{
    enum v4l2_field field = V4L2_TYPE_IS_MULTIPLANAR(buf->buf.type) ?
        buf->context->format.fmt.pix_mp.field :
        buf->context->format.fmt.pix.field;

    /* Prefer the per-buffer field reported by the driver: the scan type
     * can change mid-stream (e.g. PAFF/MBAFF and progressive switching). */
    if (buf->buf.field != V4L2_FIELD_ANY)
        field = buf->buf.field;

    switch (field) {
    case V4L2_FIELD_INTERLACED:
    case V4L2_FIELD_INTERLACED_TB:
        frame->flags |=  AV_FRAME_FLAG_TOP_FIELD_FIRST;
        av_fallthrough;
    case V4L2_FIELD_INTERLACED_BT:
        frame->flags |=  AV_FRAME_FLAG_INTERLACED;
        break;
    }
}

#if defined(V4L2_CID_COLORIMETRY_HDR10_MASTERING_DISPLAY) || defined(V4L2_CID_COLORIMETRY_HDR10_CLL_INFO)
static int v4l2_get_hdr_control(V4L2Buffer *buf, uint32_t id, void *data, size_t size)
{
    struct v4l2_ext_control ctrl = { .id = id, .size = size, .ptr = data };
    struct v4l2_ext_controls ctrls = { .count = 1, .controls = &ctrl };

    if (ioctl(buf_to_m2mctx(buf)->fd, VIDIOC_G_EXT_CTRLS, &ctrls) < 0) {
        if (errno == EINVAL || errno == ENOTTY || errno == ENODATA)
            return 0;
        return AVERROR(errno);
    }
    return 1;
}
#endif

static int v4l2_get_hdr_metadata(AVFrame *frame, V4L2Buffer *buf)
{
#ifdef V4L2_CID_COLORIMETRY_HDR10_MASTERING_DISPLAY
    struct v4l2_ctrl_hdr10_mastering_display mastering = { 0 };
    int has_primaries;
    int has_luminance;
    int ret;

    ret = v4l2_get_hdr_control(buf, V4L2_CID_COLORIMETRY_HDR10_MASTERING_DISPLAY,
                             &mastering, sizeof(mastering));
    if (ret < 0)
        return ret;
    has_primaries = mastering.white_point_x && mastering.white_point_y;
    for (int i = 0; i < 3; i++)
        has_primaries &= mastering.display_primaries_x[i] && mastering.display_primaries_y[i];
    has_luminance = mastering.max_display_mastering_luminance ||
                    mastering.min_display_mastering_luminance;
    if (ret && (has_primaries || has_luminance)) {
        AVMasteringDisplayMetadata *metadata;

        ret = ff_decode_mastering_display_new(logger(buf), frame, &metadata);
        if (ret < 0)
            return ret;
        if (metadata) {
            /* V4L2/SEI use G, B, R; AVFrame uses R, G, B. */
            static const uint8_t primary_order[3] = { 2, 0, 1 };

            for (int i = 0; i < 3; i++) {
                int p = primary_order[i];
                metadata->display_primaries[i][0] = (AVRational) { mastering.display_primaries_x[p], 50000 };
                metadata->display_primaries[i][1] = (AVRational) { mastering.display_primaries_y[p], 50000 };
            }
            metadata->white_point[0] = (AVRational) { mastering.white_point_x, 50000 };
            metadata->white_point[1] = (AVRational) { mastering.white_point_y, 50000 };
            metadata->max_luminance = av_make_q(mastering.max_display_mastering_luminance, 10000);
            metadata->min_luminance = av_make_q(mastering.min_display_mastering_luminance, 10000);
            metadata->has_primaries = has_primaries;
            metadata->has_luminance = has_luminance;
        }
    }
#endif
#ifdef V4L2_CID_COLORIMETRY_HDR10_CLL_INFO
    {
        struct v4l2_ctrl_hdr10_cll_info cll = { 0 };
        int ret = v4l2_get_hdr_control(buf, V4L2_CID_COLORIMETRY_HDR10_CLL_INFO,
                                     &cll, sizeof(cll));

        if (ret < 0)
            return ret;
        if (ret && (cll.max_content_light_level || cll.max_pic_average_light_level)) {
            AVContentLightMetadata *metadata;

            ret = ff_decode_content_light_new(logger(buf), frame, &metadata);
            if (ret < 0)
                return ret;
            if (metadata) {
                metadata->MaxCLL = cll.max_content_light_level;
                metadata->MaxFALL = cll.max_pic_average_light_level;
            }
        }
    }
#endif
    return 0;
}

static void v4l2_free_buffer(void *opaque, uint8_t *unused)
{
    V4L2Buffer* avbuf = opaque;
    V4L2m2mContext *s = buf_to_m2mctx(avbuf);

    if (atomic_fetch_sub(&avbuf->context_refcount, 1) == 1) {
        atomic_fetch_sub_explicit(&s->refcount, 1, memory_order_acq_rel);

        if (avbuf->context->defer_requeue) {
            const V4L2m2mContext *ref = avbuf->context_ref;

            avbuf->context_ref = NULL;
            atomic_store_explicit(&avbuf->status, V4L2BUF_AVAILABLE,
                                  memory_order_release);
            av_refstruct_unref(&ref);
            return;
        }

        if (s->reinit) {
            if (!atomic_load(&s->refcount))
                sem_post(&s->refsync);
        } else {
            if (s->draining && V4L2_TYPE_IS_OUTPUT(avbuf->context->type)) {
                /* no need to queue more buffers to the driver */
                avbuf->status = V4L2BUF_AVAILABLE;
            }
            else if (avbuf->context->streamon)
                ff_v4l2_buffer_enqueue(avbuf);
        }

        av_refstruct_unref(&avbuf->context_ref);
    }
}

static int v4l2_buf_increase_ref(V4L2Buffer *in)
{
    V4L2m2mContext *s = buf_to_m2mctx(in);

    if (in->context_ref)
        atomic_fetch_add(&in->context_refcount, 1);
    else {
        in->context_ref = av_refstruct_ref(s->self_ref);

        in->context_refcount = 1;
        atomic_fetch_add_explicit(&s->refcount, 1, memory_order_relaxed);
    }

    in->status = V4L2BUF_RET_USER;

    return 0;
}

static int v4l2_buf_to_bufref(V4L2Buffer *in, int plane, AVBufferRef **buf)
{
    int ret;

    if (plane >= in->num_planes)
        return AVERROR(EINVAL);

    /* even though most encoders return 0 in data_offset encoding vp8 does require this value */
    *buf = av_buffer_create((char *)in->plane_info[plane].mm_addr + in->planes[plane].data_offset,
                            in->plane_info[plane].length, v4l2_free_buffer, in, 0);
    if (!*buf)
        return AVERROR(ENOMEM);

    ret = v4l2_buf_increase_ref(in);
    if (ret)
        av_buffer_unref(buf);

    return ret;
}

static int v4l2_bufref_to_buf(V4L2Buffer *out, int plane, const uint8_t *data,
                              size_t size, size_t offset)
{
    size_t length;

    if (plane < 0 || plane >= out->num_planes || (!data && size))
        return AVERROR(EINVAL);

    length = out->plane_info[plane].length;
    if (length > UINT32_MAX)
        return AVERROR(EINVAL);
    if (offset > length || size > length - offset)
        return AVERROR(ENOSPC);
    if (size)
        memcpy((uint8_t *)out->plane_info[plane].mm_addr + offset, data, size);

    if (V4L2_TYPE_IS_MULTIPLANAR(out->buf.type)) {
        out->planes[plane].bytesused = offset + size;
        out->planes[plane].length = length;
    } else {
        out->buf.bytesused = offset + size;
        out->buf.length = length;
    }

    return 0;
}

static int v4l2_frame_plane_bounds(const AVFrame *frame, int plane,
                                   size_t row_bytes, unsigned int rows)
{
    const AVBufferRef *buf;
    uintptr_t buf_addr, data_addr, first_addr;
    size_t abs_stride, back, offset, span;
    int stride;

    if (plane < 0 || plane >= AV_NUM_DATA_POINTERS || !rows || !row_bytes ||
        !frame->data[plane])
        return AVERROR(EINVAL);

    stride = frame->linesize[plane];
    abs_stride = stride < 0 ? -(int64_t)stride : stride;
    if (abs_stride < row_bytes || rows - 1 > (SIZE_MAX - row_bytes) / abs_stride)
        return AVERROR(EINVAL);

    back = (size_t)(rows - 1) * abs_stride;
    span = back + row_bytes;
    if (back > PTRDIFF_MAX || span > PTRDIFF_MAX)
        return AVERROR(EINVAL);

    buf = av_frame_get_plane_buffer(frame, plane);
    if (!buf)
        return AVERROR(EINVAL);

    data_addr = (uintptr_t)frame->data[plane];
    if (stride < 0 && back > data_addr)
        return AVERROR(EINVAL);
    first_addr = stride < 0 ? data_addr - back : data_addr;
    buf_addr = (uintptr_t)buf->data;
    if (first_addr < buf_addr)
        return AVERROR(EINVAL);

    offset = first_addr - buf_addr;
    if (offset > buf->size || span > buf->size - offset)
        return AVERROR(EINVAL);

    return 0;
}

static int v4l2_buffer_swframe_nv12_to_buf(const AVFrame *frame,
                                            V4L2Buffer *out,
                                            uint32_t pixel_format)
{
    const struct v4l2_format *fmt = &out->context->format;
    const int is_mplane = V4L2_TYPE_IS_MULTIPLANAR(fmt->type);
    uint8_t *dst = out->plane_info[0].mm_addr;
    unsigned int src_width, src_height, src_chroma_rows;
    unsigned int dst_width = is_mplane ? fmt->fmt.pix_mp.width : fmt->fmt.pix.width;
    unsigned int dst_height = is_mplane ? fmt->fmt.pix_mp.height : fmt->fmt.pix.height;
    uint32_t dst_sizeimage = is_mplane ? fmt->fmt.pix_mp.plane_fmt[0].sizeimage : fmt->fmt.pix.sizeimage;
    unsigned int dst_chroma_rows;
    size_t src_chroma_width, dst_chroma_width;
    size_t dst_stride, luma_size, image_size;
    unsigned int y;
    int ret;

    if (out->num_planes != 1 ||
        frame->format != (pixel_format == V4L2_PIX_FMT_NV12 ?
                         AV_PIX_FMT_NV12 : AV_PIX_FMT_NV21) ||
        frame->width <= 0 || frame->height <= 0 ||
        frame->width != out->context->width ||
        frame->height != out->context->height)
        return AVERROR(EINVAL);

    src_width = frame->width;
    src_height = frame->height;
    if (!dst_width || !dst_height || src_width > dst_width ||
        src_height > dst_height)
        return AVERROR(EINVAL);

    src_chroma_width = (size_t)src_width + (src_width & 1);
    dst_chroma_width = (size_t)dst_width + (dst_width & 1);
    src_chroma_rows = (src_height >> 1) + (src_height & 1);
    dst_chroma_rows = (dst_height >> 1) + (dst_height & 1);
    if (!dst || out->plane_info[0].bytesperline <= 0)
        return AVERROR(EINVAL);
    dst_stride = out->plane_info[0].bytesperline;
    if (dst_stride < dst_width || dst_stride < dst_chroma_width ||
        dst_height > SIZE_MAX / dst_stride)
        return AVERROR(EINVAL);

    luma_size = dst_stride * dst_height;
    if (dst_chroma_rows > (SIZE_MAX - luma_size) / dst_stride)
        return AVERROR(EINVAL);
    image_size = luma_size + dst_stride * dst_chroma_rows;
    if (out->plane_info[0].length > UINT32_MAX)
        return AVERROR(EINVAL);
    if (dst_sizeimage < image_size ||
        dst_sizeimage > out->plane_info[0].length)
        return AVERROR(ENOSPC);

    ret = v4l2_frame_plane_bounds(frame, 0, src_width, src_height);
    if (ret < 0)
        return ret;
    ret = v4l2_frame_plane_bounds(frame, 1, src_chroma_width,
                                  src_chroma_rows);
    if (ret < 0)
        return ret;

    memset(dst, 0, dst_sizeimage);
    for (y = 0; y < src_height; y++)
        memcpy(dst + y * dst_stride,
               frame->data[0] + (ptrdiff_t)y * frame->linesize[0],
               src_width);
    dst += luma_size;
    for (y = 0; y < src_chroma_rows; y++)
        memcpy(dst + y * dst_stride,
               frame->data[1] + (ptrdiff_t)y * frame->linesize[1],
               src_chroma_width);

    if (is_mplane) {
        out->planes[0].data_offset = 0;
        out->planes[0].bytesused = dst_sizeimage;
        out->planes[0].length = out->plane_info[0].length;
    } else {
        out->buf.bytesused = dst_sizeimage;
        out->buf.length = out->plane_info[0].length;
    }
    return 0;
}

static int v4l2_buffer_swframe_yuv420_to_buf(const AVFrame *frame,
                                              V4L2Buffer *out,
                                              uint32_t pixel_format)
{
    const struct v4l2_format *fmt = &out->context->format;
    const int is_mplane = V4L2_TYPE_IS_MULTIPLANAR(fmt->type);
    uint8_t *dst = out->plane_info[0].mm_addr;
    unsigned int src_width, src_height, src_chroma_width, src_chroma_rows;
    unsigned int dst_width = is_mplane ? fmt->fmt.pix_mp.width : fmt->fmt.pix.width;
    unsigned int dst_height = is_mplane ? fmt->fmt.pix_mp.height : fmt->fmt.pix.height;
    uint32_t dst_sizeimage = is_mplane ? fmt->fmt.pix_mp.plane_fmt[0].sizeimage :
                                         fmt->fmt.pix.sizeimage;
    unsigned int dst_chroma_rows;
    size_t dst_stride, dst_c_stride, luma_size, chroma_size, image_size;
    int p1 = (pixel_format == V4L2_PIX_FMT_YVU420) ? 2 : 1;
    int p2 = (pixel_format == V4L2_PIX_FMT_YVU420) ? 1 : 2;
    unsigned int y;
    int ret;

    if (out->num_planes != 1 || frame->format != AV_PIX_FMT_YUV420P ||
        frame->width <= 0 || frame->height <= 0 ||
        frame->width != out->context->width ||
        frame->height != out->context->height)
        return AVERROR(EINVAL);

    src_width = frame->width;
    src_height = frame->height;
    if (!dst_width || !dst_height || src_width > dst_width ||
        src_height > dst_height)
        return AVERROR(EINVAL);

    src_chroma_width = (src_width + 1) >> 1;
    src_chroma_rows = (src_height + 1) >> 1;
    dst_chroma_rows = (dst_height + 1) >> 1;
    if (!dst || out->plane_info[0].bytesperline <= 0)
        return AVERROR(EINVAL);
    dst_stride = out->plane_info[0].bytesperline;
    if (dst_stride & 1)
        return AVERROR(EINVAL);
    dst_c_stride = dst_stride >> 1;
    if (dst_stride < dst_width || dst_c_stride < ((dst_width + 1) >> 1) ||
        dst_height > SIZE_MAX / dst_stride ||
        dst_chroma_rows > SIZE_MAX / dst_c_stride)
        return AVERROR(EINVAL);

    luma_size = dst_stride * dst_height;
    chroma_size = dst_c_stride * dst_chroma_rows;
    if (chroma_size > (SIZE_MAX - luma_size) / 2)
        return AVERROR(EINVAL);
    image_size = luma_size + chroma_size * 2;
    if (out->plane_info[0].length > UINT32_MAX)
        return AVERROR(EINVAL);
    if (dst_sizeimage < image_size ||
        dst_sizeimage > out->plane_info[0].length)
        return AVERROR(ENOSPC);

    ret = v4l2_frame_plane_bounds(frame, 0, src_width, src_height);
    if (ret < 0)
        return ret;
    ret = v4l2_frame_plane_bounds(frame, p1, src_chroma_width, src_chroma_rows);
    if (ret < 0)
        return ret;
    ret = v4l2_frame_plane_bounds(frame, p2, src_chroma_width, src_chroma_rows);
    if (ret < 0)
        return ret;

    if (dst_stride != src_width || dst_height != src_height ||
        dst_sizeimage != image_size)
        memset(dst, 0, dst_sizeimage);
    for (y = 0; y < src_height; y++)
        memcpy(dst + y * dst_stride,
               frame->data[0] + (ptrdiff_t)y * frame->linesize[0],
               src_width);
    dst += luma_size;
    for (y = 0; y < src_chroma_rows; y++)
        memcpy(dst + y * dst_c_stride,
               frame->data[p1] + (ptrdiff_t)y * frame->linesize[p1],
               src_chroma_width);
    dst += chroma_size;
    for (y = 0; y < src_chroma_rows; y++)
        memcpy(dst + y * dst_c_stride,
               frame->data[p2] + (ptrdiff_t)y * frame->linesize[p2],
               src_chroma_width);

    if (is_mplane) {
        out->planes[0].data_offset = 0;
        out->planes[0].bytesused = dst_sizeimage;
        out->planes[0].length = out->plane_info[0].length;
    } else {
        out->buf.bytesused = dst_sizeimage;
        out->buf.length = out->plane_info[0].length;
    }
    return 0;
}

static int v4l2_buffer_buf_to_swframe(AVFrame *frame, V4L2Buffer *avbuf)
{
    int i, ret;

    frame->format = avbuf->context->av_pix_fmt;

    for (i = 0; i < avbuf->num_planes; i++) {
        ret = v4l2_buf_to_bufref(avbuf, i, &frame->buf[i]);
        if (ret)
            return ret;

        frame->linesize[i] = avbuf->plane_info[i].bytesperline;
        frame->data[i] = frame->buf[i]->data;
    }

    /* fixup special cases */
    switch (avbuf->context->av_pix_fmt) {
    case AV_PIX_FMT_NV12:
    case AV_PIX_FMT_NV21:
    case AV_PIX_FMT_NV16:
    case AV_PIX_FMT_P010LE:
        if (avbuf->num_planes > 1)
            break;
        frame->linesize[1] = avbuf->plane_info[0].bytesperline;
        frame->data[1] = frame->buf[0]->data + avbuf->plane_info[0].bytesperline * avbuf->context->format.fmt.pix_mp.height;
        break;

    case AV_PIX_FMT_YUV420P:
        if (avbuf->num_planes > 1)
            break;
        frame->linesize[1] = avbuf->plane_info[0].bytesperline >> 1;
        frame->linesize[2] = avbuf->plane_info[0].bytesperline >> 1;
        frame->data[1] = frame->buf[0]->data + avbuf->plane_info[0].bytesperline * avbuf->context->format.fmt.pix_mp.height;
        frame->data[2] = frame->data[1] + ((avbuf->plane_info[0].bytesperline * avbuf->context->format.fmt.pix_mp.height) >> 2);
        break;

    default:
        break;
    }

    return 0;
}

/* JPEG's single-plane queues contain all image planes at the negotiated
 * pitch. AVFrame padding and separate plane allocations are not DMA layout. */
static int v4l2_buffer_jpeg_swframe_to_buf(const AVFrame *frame, V4L2Buffer *out)
{
    const struct v4l2_pix_format *pix = &out->context->format.fmt.pix;
    int row_bytes[4];
    ptrdiff_t src_stride[4], dst_stride[4];
    size_t src_size[4], dst_size[4], size = 0, offset = 0;
    uint8_t *dst = out->plane_info[0].mm_addr;
    int i, ret, padded = 0;

    if (out->num_planes != 1 || !dst || frame->format != out->context->av_pix_fmt ||
        frame->width != pix->width || frame->height != pix->height ||
        frame->width <= 0 || frame->height <= 0 || !pix->bytesperline)
        return AVERROR(EINVAL);

    ret = av_image_fill_linesizes(row_bytes, frame->format, frame->width);
    if (ret < 0)
        return ret;
    if (row_bytes[0] <= 0)
        return AVERROR(EINVAL);
    for (i = 0; i < 4; i++) {
        uint64_t stride = (uint64_t)row_bytes[i] * pix->bytesperline;

        if (stride % row_bytes[0] || stride / row_bytes[0] > PTRDIFF_MAX)
            return AVERROR(EINVAL);
        src_stride[i] = row_bytes[i];
        dst_stride[i] = stride / row_bytes[0];
    }
    ret = av_image_fill_plane_sizes(src_size, frame->format, frame->height, src_stride);
    if (ret < 0)
        return ret;
    ret = av_image_fill_plane_sizes(dst_size, frame->format, pix->height, dst_stride);
    if (ret < 0)
        return ret;
    for (i = 0; i < 4 && row_bytes[i]; i++) {
        unsigned int rows = src_size[i] / row_bytes[i];

        if (dst_stride[i] < row_bytes[i] || dst_size[i] > SIZE_MAX - size)
            return AVERROR(EINVAL);
        ret = v4l2_frame_plane_bounds(frame, i, row_bytes[i], rows);
        if (ret < 0)
            return ret;
        size += dst_size[i];
        padded |= dst_stride[i] != row_bytes[i];
    }
    if (size > pix->sizeimage || pix->sizeimage > out->plane_info[0].length)
        return AVERROR(ENOSPC);
    if (padded || size != pix->sizeimage)
        memset(dst, 0, pix->sizeimage);
    for (i = 0; i < 4 && row_bytes[i]; i++) {
        unsigned int rows = src_size[i] / row_bytes[i];

        for (unsigned int row = 0; row < rows; row++)
            memcpy(dst + offset + (size_t)row * dst_stride[i],
                   frame->data[i] + (ptrdiff_t)row * frame->linesize[i], row_bytes[i]);
        offset += dst_size[i];
    }
    out->buf.bytesused = pix->sizeimage;
    out->buf.length = out->plane_info[0].length;
    return 0;
}

static int v4l2_buffer_swframe_packed422_to_buf(const AVFrame *frame, V4L2Buffer *out,
                                             uint32_t pixel_format)
{
    const struct v4l2_format *fmt = &out->context->format;
    const bool mplane = V4L2_TYPE_IS_MULTIPLANAR(fmt->type);
    unsigned int width = mplane ? fmt->fmt.pix_mp.width : fmt->fmt.pix.width;
    unsigned int height = mplane ? fmt->fmt.pix_mp.height : fmt->fmt.pix.height;
    unsigned int stride = mplane ? fmt->fmt.pix_mp.plane_fmt[0].bytesperline :
                                  fmt->fmt.pix.bytesperline;
    size_t capacity = mplane ? fmt->fmt.pix_mp.plane_fmt[0].sizeimage :
                              fmt->fmt.pix.sizeimage;
    size_t size = (size_t)stride * height;
    uint8_t *dst = out->plane_info[0].mm_addr;
    int row_bytes, ret;

    if (out->num_planes != 1 || frame->width <= 0 || frame->height <= 0 ||
        frame->width > width || frame->height > height ||
        frame->format != ff_v4l2_format_v4l2_to_avfmt(pixel_format, AV_CODEC_ID_RAWVIDEO))
        return AVERROR(EINVAL);
    row_bytes = av_image_get_linesize(frame->format, frame->width, 0);
    if (row_bytes < 0)
        return row_bytes;
    ret = v4l2_frame_plane_bounds(frame, 0, row_bytes, frame->height);
    if (ret < 0)
        return ret;
    if (!dst || stride < row_bytes || size > capacity ||
        size > out->plane_info[0].length)
        return AVERROR(ENOSPC);
    if (stride != row_bytes || height != frame->height)
        memset(dst, 0, size);
    for (unsigned int row = 0; row < frame->height; row++)
        memcpy(dst + (size_t)row * stride,
               frame->data[0] + (ptrdiff_t)row * frame->linesize[0], row_bytes);
    if (mplane) {
        out->planes[0].data_offset = 0;
        out->planes[0].bytesused = size;
    } else {
        out->buf.bytesused = size;
    }
    return 0;
}

static int v4l2_buffer_swframe_to_buf(const AVFrame *frame, V4L2Buffer *out)
{
    int i, ret;
    struct v4l2_format fmt = out->context->format;
    uint32_t pixel_format = V4L2_TYPE_IS_MULTIPLANAR(fmt.type) ?
                            fmt.fmt.pix_mp.pixelformat : fmt.fmt.pix.pixelformat;
    int height       = V4L2_TYPE_IS_MULTIPLANAR(fmt.type) ?
                       fmt.fmt.pix_mp.height : fmt.fmt.pix.height;
    int is_planar_format = 0;

    if (!V4L2_TYPE_IS_MULTIPLANAR(fmt.type) &&
        buf_to_m2mctx(out)->avctx->codec_id == AV_CODEC_ID_MJPEG)
        return v4l2_buffer_jpeg_swframe_to_buf(frame, out);

    if (pixel_format == V4L2_PIX_FMT_YUYV || pixel_format == V4L2_PIX_FMT_YVYU ||
        pixel_format == V4L2_PIX_FMT_UYVY)
        return v4l2_buffer_swframe_packed422_to_buf(frame, out, pixel_format);

    if ((pixel_format == V4L2_PIX_FMT_NV12 ||
         pixel_format == V4L2_PIX_FMT_NV21) &&
        out->num_planes == 1)
        return v4l2_buffer_swframe_nv12_to_buf(frame, out, pixel_format);
    if ((pixel_format == V4L2_PIX_FMT_YUV420 ||
         pixel_format == V4L2_PIX_FMT_YVU420) &&
        out->num_planes == 1)
        return v4l2_buffer_swframe_yuv420_to_buf(frame, out, pixel_format);
    if (pixel_format == V4L2_PIX_FMT_NV12M ||
        pixel_format == V4L2_PIX_FMT_NV21M) {
        const struct v4l2_pix_format_mplane *pix = &fmt.fmt.pix_mp;

        if (out->num_planes != 2 || frame->width <= 0 || frame->height <= 0 ||
            frame->width > pix->width || frame->height > pix->height ||
            frame->format != (pixel_format == V4L2_PIX_FMT_NV12M ?
                              AV_PIX_FMT_NV12 : AV_PIX_FMT_NV21))
            return AVERROR(EINVAL);
        for (i = 0; i < 2; i++) {
            unsigned int rows = i ? AV_CEIL_RSHIFT(frame->height, 1) : frame->height;
            unsigned int dst_rows = i ? AV_CEIL_RSHIFT(pix->height, 1) : pix->height;
            unsigned int width = i ? FFALIGN(frame->width, 2) : frame->width;
            unsigned int stride = pix->plane_fmt[i].bytesperline;
            size_t size = (size_t)stride * dst_rows;
            uint8_t *dst = out->plane_info[i].mm_addr;

            ret = v4l2_frame_plane_bounds(frame, i, width, rows);
            if (ret < 0)
                return ret;
            if (!dst || stride < width || size > out->plane_info[i].length ||
                size > pix->plane_fmt[i].sizeimage)
                return AVERROR(ENOSPC);
            if (stride != width || dst_rows != rows)
                memset(dst, 0, size);
            for (unsigned int row = 0; row < rows; row++)
                memcpy(dst + (size_t)row * stride,
                       frame->data[i] + (ptrdiff_t)row * frame->linesize[i], width);
            out->planes[i].data_offset = 0;
            out->planes[i].bytesused = size;
        }
        return 0;
    }

    switch (pixel_format) {
    case V4L2_PIX_FMT_YUV420M:
    case V4L2_PIX_FMT_YVU420M:
#ifdef V4L2_PIX_FMT_YUV422M
    case V4L2_PIX_FMT_YUV422M:
#endif
#ifdef V4L2_PIX_FMT_YVU422M
    case V4L2_PIX_FMT_YVU422M:
#endif
#ifdef V4L2_PIX_FMT_YUV444M
    case V4L2_PIX_FMT_YUV444M:
#endif
#ifdef V4L2_PIX_FMT_YVU444M
    case V4L2_PIX_FMT_YVU444M:
#endif
    case V4L2_PIX_FMT_NV12M:
    case V4L2_PIX_FMT_NV21M:
    case V4L2_PIX_FMT_NV12MT_16X16:
    case V4L2_PIX_FMT_NV12MT:
    case V4L2_PIX_FMT_NV16M:
    case V4L2_PIX_FMT_NV61M:
        is_planar_format = 1;
    }

    if (!is_planar_format) {
        const AVPixFmtDescriptor *desc = av_pix_fmt_desc_get(frame->format);
        int planes_nb = 0;
        size_t offset = 0;

        if (!desc || height <= 0)
            return AVERROR(EINVAL);

        for (i = 0; i < desc->nb_components; i++)
            planes_nb = FFMAX(planes_nb, desc->comp[i].plane + 1);

        for (i = 0; i < planes_nb; i++) {
            size_t size;
            int h = height;
            if (i == 1 || i == 2) {
                h = AV_CEIL_RSHIFT(h, desc->log2_chroma_h);
            }
            if (!frame->data[i] || frame->linesize[i] <= 0 ||
                h > SIZE_MAX / frame->linesize[i])
                return AVERROR(EINVAL);
            size = (size_t)frame->linesize[i] * h;
            if (size > SIZE_MAX - offset)
                return AVERROR(EINVAL);
            ret = v4l2_bufref_to_buf(out, 0, frame->data[i], size, offset);
            if (ret)
                return ret;
            offset += size;
        }
        return 0;
    }

    for (i = 0; i < out->num_planes; i++) {
        ret = v4l2_bufref_to_buf(out, i, frame->buf[i]->data, frame->buf[i]->size, 0);
        if (ret)
            return ret;
    }

    return 0;
}

static int v4l2_buffer_drmframe_to_buf(const AVFrame *frame, V4L2Buffer *out)
{
    const AVDRMFrameDescriptor *desc;
    const AVDRMLayerDescriptor *layer;
    const AVDRMObjectDescriptor *object;
    const struct v4l2_pix_format *pix = NULL;
    const struct v4l2_pix_format_mplane *pix_mp = NULL;
    AVFrame *hold;
    size_t y_size, c_size;
    unsigned int i;
    int ret;
    bool mplane = V4L2_TYPE_IS_MULTIPLANAR(out->buf.type);
    const uint32_t fourcc = v4l2_format_fourcc(&out->context->format);
    const bool nv21 = fourcc == V4L2_PIX_FMT_NV21 || fourcc == V4L2_PIX_FMT_NV21M;
    const bool yuyv = fourcc == V4L2_PIX_FMT_YUYV;
    const bool yvyu = fourcc == V4L2_PIX_FMT_YVYU;
    const bool packed_422 = yuyv || yvyu;
    const uint32_t expected_drm_fmt = yuyv ? MKTAG('Y', 'U', 'Y', 'V') :
                                      yvyu ? MKTAG('Y', 'V', 'Y', 'U') :
                                      nv21 ? MKTAG('N', 'V', '2', '1') :
                                             MKTAG('N', 'V', '1', '2');

    if (frame->format != AV_PIX_FMT_DRM_PRIME ||
        v4l2_context_memory(out->context) != V4L2_MEMORY_DMABUF ||
        !frame->data[0]) {
        av_log(logger(out), AV_LOG_DEBUG,
               "v4l2: DRM import rejected by frame/memory precondition\n");
        return AVERROR(EINVAL);
    }

    if (frame->hw_frames_ctx) {
        AVHWFramesContext *frames =
            (AVHWFramesContext *)frame->hw_frames_ctx->data;

        if (frames->device_ctx &&
            frames->device_ctx->type == AV_HWDEVICE_TYPE_V4L2REQUEST) {
            const AVV4L2RequestFrameDescriptor *request_desc =
                (const AVV4L2RequestFrameDescriptor *)frame->data[0];

            if (request_desc->wait) {
                ret = request_desc->wait(request_desc->wait_opaque);
                if (ret < 0)
                    return ret;
            }
        }
    }

    desc = (const AVDRMFrameDescriptor *)frame->data[0];
    if (desc->nb_objects != 1 || desc->nb_layers != 1)
        return AVERROR(EINVAL);
    layer = &desc->layers[0];
    object = &desc->objects[0];
    if (packed_422) {
        if (layer->format != expected_drm_fmt ||
            layer->nb_planes != 1 ||
            object->fd < 0 || object->format_modifier != 0 ||
            layer->planes[0].object_index != 0) {
            av_log(logger(out), AV_LOG_DEBUG,
                   "v4l2: packed 422 DRM descriptor layout rejected\n");
            return AVERROR(EINVAL);
        }
    } else if (layer->format != expected_drm_fmt ||
        layer->nb_planes != 2 ||
        object->fd < 0 || object->format_modifier != 0 ||
        layer->planes[0].object_index != 0 ||
        layer->planes[1].object_index != 0 ||
        layer->planes[0].pitch != layer->planes[1].pitch) {
        av_log(logger(out), AV_LOG_DEBUG,
               "v4l2: DRM descriptor layout rejected\n");
        return AVERROR(EINVAL);
    }

    if (packed_422) {
        if (mplane) {
            if (out->num_planes != 1)
                return AVERROR(EINVAL);
            pix_mp = &out->context->format.fmt.pix_mp;
            y_size = pix_mp->plane_fmt[0].sizeimage;
            c_size = 0;
            if (pix_mp->plane_fmt[0].bytesperline <= 0 ||
                layer->planes[0].pitch != pix_mp->plane_fmt[0].bytesperline ||
                object->size > UINT32_MAX ||
                object->size < y_size ||
                layer->planes[0].offset > object->size - y_size)
                return AVERROR(EINVAL);
        } else {
            if (out->num_planes != 1)
                return AVERROR(EINVAL);
            pix = &out->context->format.fmt.pix;
            y_size = (size_t)pix->bytesperline * pix->height;
            c_size = 0;
            if (layer->planes[0].offset != 0 ||
                layer->planes[0].pitch != (unsigned int)pix->bytesperline ||
                object->size < y_size ||
                object->size > UINT32_MAX)
                return AVERROR(EINVAL);
        }

        hold = av_frame_clone(frame);
        if (!hold)
            return AVERROR(ENOMEM);
        av_frame_free(&out->imported_frame);
        out->imported_frame = hold;

        if (mplane) {
            out->planes[0].m.fd = object->fd;
            out->planes[0].data_offset = layer->planes[0].offset;
            out->planes[0].bytesused = layer->planes[0].offset + y_size;
            out->planes[0].length = object->size;
            out->buf.length = 1;
            out->buf.m.planes = out->planes;
        } else {
            out->buf.m.fd = object->fd;
            out->buf.length = object->size;
            out->buf.bytesused = y_size;
        }
        return 0;
    }

    if (mplane) {
        if (out->num_planes != 2) {
            av_log(logger(out), AV_LOG_ERROR,
                   "DRM fail: out->num_planes=%d != 2\n", out->num_planes);
            return AVERROR(EINVAL);
        }
        if (fourcc != (nv21 ? V4L2_PIX_FMT_NV21M : V4L2_PIX_FMT_NV12M)) {
            av_log(logger(out), AV_LOG_ERROR,
                   "DRM import requires matching NV12M/NV21M queues\n");
            return AVERROR(EINVAL);
        }
        pix_mp = &out->context->format.fmt.pix_mp;
        if (pix_mp->plane_fmt[0].bytesperline <= 0 ||
            pix_mp->plane_fmt[1].bytesperline != pix_mp->plane_fmt[0].bytesperline) {
            av_log(logger(out), AV_LOG_ERROR,
                   "DRM fail: plane bytesperline %d / %d\n",
                   pix_mp->plane_fmt[0].bytesperline,
                   pix_mp->plane_fmt[1].bytesperline);
            return AVERROR(EINVAL);
        }
        y_size = pix_mp->plane_fmt[0].sizeimage;
        c_size = pix_mp->plane_fmt[1].sizeimage;
        if (layer->planes[0].pitch != pix_mp->plane_fmt[0].bytesperline ||
            layer->planes[1].pitch != pix_mp->plane_fmt[1].bytesperline ||
            object->size > UINT32_MAX) {
            av_log(logger(out), AV_LOG_ERROR,
                   "DRM fail: pitch layer %td/%td vs v4l %d/%d or size %zu\n",
                   layer->planes[0].pitch, layer->planes[1].pitch,
                   pix_mp->plane_fmt[0].bytesperline,
                   pix_mp->plane_fmt[1].bytesperline, object->size);
            return AVERROR(EINVAL);
        }
    } else {
        if (out->num_planes != 1)
            return AVERROR(EINVAL);
        pix = &out->context->format.fmt.pix;
        if (fourcc != (nv21 ? V4L2_PIX_FMT_NV21 : V4L2_PIX_FMT_NV12))
            return AVERROR(EINVAL);
        y_size = (size_t)pix->bytesperline * pix->height;
        c_size = (size_t)pix->bytesperline * ((pix->height + 1) / 2);
        if (layer->planes[0].offset != 0 ||
            layer->planes[1].offset !=
                (uint64_t)pix->bytesperline * pix->height ||
            layer->planes[0].pitch != (unsigned int)pix->bytesperline ||
            layer->planes[1].pitch != (unsigned int)pix->bytesperline ||
            object->size < y_size + c_size ||
            object->size > UINT32_MAX)
            return AVERROR(EINVAL);
    }

    if (object->size < y_size || object->size < c_size ||
        layer->planes[0].offset > object->size - y_size ||
        layer->planes[1].offset > object->size - c_size) {
        av_log(logger(out), AV_LOG_ERROR,
               "DRM fail: bounds obj_size=%zu y_size=%zu c_size=%zu y_off=%#"PRIx64" c_off=%#"PRIx64"\n",
               object->size, y_size, c_size, layer->planes[0].offset, layer->planes[1].offset);
        return AVERROR(EINVAL);
    }

    hold = av_frame_clone(frame);
    if (!hold)
        return AVERROR(ENOMEM);
    av_frame_free(&out->imported_frame);
    out->imported_frame = hold;

    if (mplane) {
        for (i = 0; i < 2; i++) {
            out->planes[i].m.fd = object->fd;
            out->planes[i].data_offset = layer->planes[i].offset;
            out->planes[i].bytesused = layer->planes[i].offset + (i ? c_size : y_size);
            out->planes[i].length = object->size;
        }
        out->buf.length = 2;
        out->buf.m.planes = out->planes;
    } else {
        out->buf.m.fd = object->fd;
        out->buf.length = object->size;
        out->buf.bytesused = y_size + c_size;
    }
    return 0;
}

/******************************************************************************
 *
 *              V4L2Buffer interface
 *
 ******************************************************************************/

int ff_v4l2_buffer_avframe_to_buf(const AVFrame *frame, V4L2Buffer *out)
{
    v4l2_set_pts(out, frame->pts);

    if (frame->format == AV_PIX_FMT_DRM_PRIME)
        return v4l2_buffer_drmframe_to_buf(frame, out);

    return v4l2_buffer_swframe_to_buf(frame, out);
}

static uint32_t v4l2_avfmt_to_drm_fourcc(enum AVPixelFormat pix_fmt)
{
    switch (pix_fmt) {
    case AV_PIX_FMT_NV12:     return MKTAG('N', 'V', '1', '2');
    case AV_PIX_FMT_NV21:     return MKTAG('N', 'V', '2', '1');
    case AV_PIX_FMT_NV16:     return MKTAG('N', 'V', '1', '6');
    case AV_PIX_FMT_YUV420P:  return MKTAG('Y', 'U', '1', '2');
    case AV_PIX_FMT_P010LE:   return MKTAG('P', '0', '1', '0');
    case AV_PIX_FMT_YUYV422:  return MKTAG('Y', 'U', 'Y', 'V');
    case AV_PIX_FMT_GRAY8:    return MKTAG('R', '8', ' ', ' ');
    case AV_PIX_FMT_BGRA:     return MKTAG('A', 'R', '2', '4');
    case AV_PIX_FMT_RGBA:     return MKTAG('A', 'B', '2', '4');
    case AV_PIX_FMT_RGB565LE: return MKTAG('R', 'G', '1', '6');
    case AV_PIX_FMT_RGB24:    return MKTAG('B', 'G', '2', '4');
    case AV_PIX_FMT_BGR24:    return MKTAG('R', 'G', '2', '4');
    default:                  return 0;
    }
}

int ff_v4l2_buffer_can_export_drm(enum AVPixelFormat pix_fmt)
{
    return v4l2_avfmt_to_drm_fourcc(pix_fmt) != 0;
}

static int v4l2_buffer_export_dmabuf(V4L2Buffer *avbuf, int plane)
{
    struct v4l2_exportbuffer expbuf = { 0 };

    if (plane < 0 || plane >= avbuf->num_planes)
        return AVERROR(EINVAL);

    if (avbuf->plane_info[plane].export_fd >= 0)
        return avbuf->plane_info[plane].export_fd;

    expbuf.type  = avbuf->buf.type;
    expbuf.index = avbuf->buf.index;
    expbuf.plane = plane;
    expbuf.flags = O_RDONLY;
#ifdef O_CLOEXEC
    expbuf.flags |= O_CLOEXEC;
#endif

    if (ioctl(buf_to_m2mctx(avbuf)->fd, VIDIOC_EXPBUF, &expbuf) < 0)
        return AVERROR(errno);
#ifndef O_CLOEXEC
    fcntl(expbuf.fd, F_SETFD, FD_CLOEXEC);
#endif

    avbuf->plane_info[plane].export_fd = expbuf.fd;
    return expbuf.fd;
}

static void v4l2_buffer_drm_desc_free(void *opaque, uint8_t *data)
{
    av_free(data);
    v4l2_free_buffer(opaque, NULL);
}

static int v4l2_buffer_buf_to_drmframe(AVFrame *frame, V4L2Buffer *avbuf)
{
    V4L2Context *ctx = avbuf->context;
    const int is_mplane = V4L2_TYPE_IS_MULTIPLANAR(ctx->type);
    const uint32_t v4l2_pixfmt = is_mplane ? ctx->format.fmt.pix_mp.pixelformat
                                           : ctx->format.fmt.pix.pixelformat;
    const uint32_t drm_fourcc = v4l2_avfmt_to_drm_fourcc(ctx->av_pix_fmt);
    const unsigned int pix_h = is_mplane ? ctx->format.fmt.pix_mp.height
                                         : ctx->format.fmt.pix.height;
    uint64_t drm_mod = 0;
    AVDRMFrameDescriptor *desc;
    AVDRMLayerDescriptor *layer;
    int i, ret;

    if (v4l2_pixfmt == v4l2_fourcc('N', 'T', '3', '2'))
        drm_mod = ((uint64_t)0x0d << 56) | 1ULL; /* DRM_FORMAT_MOD_MSTAR_16X32 */
    else if (v4l2_pixfmt == v4l2_fourcc('N', 'T', '1', '6') ||
             v4l2_pixfmt == v4l2_fourcc('P', 'T', '1', '6'))
        drm_mod = ((uint64_t)0x0d << 56) | 2ULL; /* DRM_FORMAT_MOD_MSTAR_32X16 */

    if (!drm_fourcc || avbuf->num_planes <= 0 ||
        avbuf->num_planes > AV_DRM_MAX_PLANES)
        return AVERROR(EINVAL);

    desc = av_mallocz(sizeof(*desc));
    if (!desc)
        return AVERROR(ENOMEM);

    desc->nb_objects = avbuf->num_planes;
    for (i = 0; i < avbuf->num_planes; i++) {
        ret = v4l2_buffer_export_dmabuf(avbuf, i);
        if (ret < 0) {
            av_free(desc);
            return ret;
        }
        desc->objects[i].fd = ret;
        desc->objects[i].size = avbuf->plane_info[i].length;
        desc->objects[i].format_modifier = drm_mod;
    }

    desc->nb_layers = 1;
    layer = &desc->layers[0];
    layer->format = drm_fourcc;

    switch (ctx->av_pix_fmt) {
    case AV_PIX_FMT_NV12:
    case AV_PIX_FMT_NV21:
    case AV_PIX_FMT_NV16:
    case AV_PIX_FMT_P010LE:
        layer->nb_planes = 2;
        if (avbuf->num_planes == 1) {
            ptrdiff_t base_off = is_mplane ? avbuf->planes[0].data_offset : 0;
            ptrdiff_t stride = avbuf->plane_info[0].bytesperline;
            ptrdiff_t uv_off;

            if (v4l2_pixfmt == v4l2_fourcc('N', 'T', '3', '2')) {
                uv_off = base_off + stride * (ptrdiff_t)FFALIGN(pix_h, 32);
            } else if (v4l2_pixfmt == v4l2_fourcc('N', 'T', '1', '6')) {
                uv_off = base_off + stride * (ptrdiff_t)FFALIGN(pix_h, 16);
            } else if (v4l2_pixfmt == v4l2_fourcc('P', 'T', '1', '6')) {
                ptrdiff_t ms = stride >> 1;
                ptrdiff_t y_msb_sz = FFALIGN(ms * (ptrdiff_t)FFALIGN(pix_h, 16), 256);
                ptrdiff_t y_lsb_sz = (ptrdiff_t)FFALIGN(ms, 128) * FFALIGN(pix_h, 64) / 4;

                uv_off = base_off + y_msb_sz + y_lsb_sz;
            } else {
                uv_off = base_off + stride * (ptrdiff_t)pix_h;
            }

            layer->planes[0].object_index = 0;
            layer->planes[0].offset = base_off;
            layer->planes[0].pitch = stride;
            layer->planes[1].object_index = 0;
            layer->planes[1].offset = uv_off;
            layer->planes[1].pitch = stride;
        } else if (avbuf->num_planes >= 2) {
            layer->planes[0].object_index = 0;
            layer->planes[0].offset = avbuf->planes[0].data_offset;
            layer->planes[0].pitch = avbuf->plane_info[0].bytesperline;
            layer->planes[1].object_index = 1;
            layer->planes[1].offset = avbuf->planes[1].data_offset;
            layer->planes[1].pitch = avbuf->plane_info[1].bytesperline;
        } else {
            av_free(desc);
            return AVERROR(EINVAL);
        }
        break;
    case AV_PIX_FMT_YUV420P:
        layer->nb_planes = 3;
        if (avbuf->num_planes == 1) {
            ptrdiff_t base_off = is_mplane ? avbuf->planes[0].data_offset : 0;
            ptrdiff_t stride = avbuf->plane_info[0].bytesperline;
            ptrdiff_t y_size = stride * (ptrdiff_t)pix_h;

            layer->planes[0].object_index = 0;
            layer->planes[0].offset = base_off;
            layer->planes[0].pitch = stride;
            layer->planes[1].object_index = 0;
            layer->planes[1].offset = base_off + y_size;
            layer->planes[1].pitch = stride >> 1;
            layer->planes[2].object_index = 0;
            layer->planes[2].offset = base_off + y_size + (y_size >> 2);
            layer->planes[2].pitch = stride >> 1;
        } else if (avbuf->num_planes >= 3) {
            for (i = 0; i < 3; i++) {
                layer->planes[i].object_index = i;
                layer->planes[i].offset = avbuf->planes[i].data_offset;
                layer->planes[i].pitch = avbuf->plane_info[i].bytesperline;
            }
        } else {
            av_free(desc);
            return AVERROR(EINVAL);
        }
        break;
    case AV_PIX_FMT_YUYV422:
    case AV_PIX_FMT_GRAY8:
    case AV_PIX_FMT_BGRA:
    case AV_PIX_FMT_RGBA:
    case AV_PIX_FMT_RGB565LE:
    case AV_PIX_FMT_RGB24:
    case AV_PIX_FMT_BGR24:
        layer->nb_planes = 1;
        layer->planes[0].object_index = 0;
        layer->planes[0].offset = is_mplane ? avbuf->planes[0].data_offset : 0;
        layer->planes[0].pitch = avbuf->plane_info[0].bytesperline;
        break;
    default:
        av_free(desc);
        return AVERROR(EINVAL);
    }

    frame->buf[0] = av_buffer_create((uint8_t *)desc, sizeof(*desc),
                                     v4l2_buffer_drm_desc_free, avbuf,
                                     AV_BUFFER_FLAG_READONLY);
    if (!frame->buf[0]) {
        av_free(desc);
        return AVERROR(ENOMEM);
    }

    ret = v4l2_buf_increase_ref(avbuf);
    if (ret < 0) {
        av_buffer_unref(&frame->buf[0]);
        return ret;
    }

    {
        V4L2m2mContext *s = buf_to_m2mctx(avbuf);
        if (s->avctx && s->avctx->hw_frames_ctx) {
            frame->hw_frames_ctx = av_buffer_ref(s->avctx->hw_frames_ctx);
            if (!frame->hw_frames_ctx) {
                av_buffer_unref(&frame->buf[0]);
                return AVERROR(ENOMEM);
            }
        }
    }

    frame->data[0] = (uint8_t *)desc;
    frame->format = AV_PIX_FMT_DRM_PRIME;
    return 0;
}

int ff_v4l2_buffer_buf_to_avframe(AVFrame *frame, V4L2Buffer *avbuf)
{
    V4L2m2mContext *s = buf_to_m2mctx(avbuf);
    int ret;

    av_frame_unref(frame);

    /* 1. get references to the actual data */
    if (s->avctx && s->avctx->pix_fmt == AV_PIX_FMT_DRM_PRIME &&
        avbuf->context == &s->capture &&
        avbuf->context->av_codec_id == AV_CODEC_ID_RAWVIDEO)
        ret = v4l2_buffer_buf_to_drmframe(frame, avbuf);
    else
        ret = v4l2_buffer_buf_to_swframe(frame, avbuf);
    if (ret)
        return ret;

    /* 2. get frame information */
    if (avbuf->buf.flags & V4L2_BUF_FLAG_KEYFRAME)
        frame->flags |= AV_FRAME_FLAG_KEY;
    frame->color_primaries = v4l2_get_color_primaries(avbuf);
    frame->colorspace = v4l2_get_color_space(avbuf);
    frame->color_range = v4l2_get_color_range(avbuf);
    frame->color_trc = v4l2_get_color_trc(avbuf);
    frame->pts = v4l2_get_pts(avbuf);
    frame->pkt_dts = AV_NOPTS_VALUE;
    v4l2_get_interlacing(frame, avbuf);

    /* these values are updated also during re-init in v4l2_process_driver_event */
    frame->height = avbuf->context->height;
    frame->width = avbuf->context->width;
    frame->sample_aspect_ratio = avbuf->context->sample_aspect_ratio;
    /* Read current decoder controls after source changes; never cache them. */
    if (avbuf->context == &buf_to_m2mctx(avbuf)->capture &&
        avbuf->context->av_codec_id == AV_CODEC_ID_RAWVIDEO &&
        buf_to_m2mctx(avbuf)->output.av_codec_id != AV_CODEC_ID_RAWVIDEO) {
        ret = v4l2_get_hdr_metadata(frame, avbuf);
        if (ret < 0) {
            av_frame_unref(frame);
            return ret;
        }
    }

    /* 3. report errors upstream */
    if (avbuf->buf.flags & V4L2_BUF_FLAG_ERROR) {
        av_log(logger(avbuf), AV_LOG_ERROR, "%s: driver decode error\n", avbuf->context->name);
        frame->decode_error_flags |= FF_DECODE_ERROR_INVALID_BITSTREAM;
    }

    return 0;
}

int ff_v4l2_buffer_buf_to_avpkt(AVPacket *pkt, V4L2Buffer *avbuf)
{
    const uint8_t *data = avbuf->plane_info[0].mm_addr;
    unsigned int bytesused = V4L2_TYPE_IS_MULTIPLANAR(avbuf->buf.type) ?
                             avbuf->planes[0].bytesused : avbuf->buf.bytesused;
    unsigned int offset = avbuf->planes[0].data_offset;
    int ret;

    av_packet_unref(pkt);
    if (offset > bytesused ||
        bytesused > avbuf->plane_info[0].length) {
        ret = AVERROR_INVALIDDATA;
        goto done;
    }

    /*
     * A muxer can retain packets longer than this finite CAPTURE queue.
     * Own the compressed payload and promptly recycle its DMA buffer;
     * raw pixel DMA-BUF ownership is unchanged.
     */
    ret = av_new_packet(pkt, bytesused - offset);
    if (ret < 0)
        goto done;
    memcpy(pkt->data, data + offset, pkt->size);
    if (avbuf->buf.flags & V4L2_BUF_FLAG_KEYFRAME)
        pkt->flags |= AV_PKT_FLAG_KEY;
    if (avbuf->buf.flags & V4L2_BUF_FLAG_ERROR) {
        av_log(logger(avbuf), AV_LOG_ERROR, "%s driver encode error\n",
               avbuf->context->name);
        pkt->flags |= AV_PKT_FLAG_CORRUPT;
    }
    pkt->dts = pkt->pts = v4l2_get_pts(avbuf);
done:
    if (avbuf->context->streamon && !avbuf->context->done) {
        int queued = ff_v4l2_buffer_enqueue(avbuf);

        if (!ret && queued < 0) {
            av_packet_unref(pkt);
            ret = queued;
        }
    }
    return ret;
}

static int v4l2_buffer_histb_rv30_to_buf(const AVPacket *pkt, V4L2Buffer *out)
{
    enum { RV30_PREFIX_SIZE = 1 + 8 * 8, RV30_MAX_PACKET = 0x2fffff };
    const V4L2Context *ctx = out->context;
    AVCodecContext *avctx = logger(out);
    const uint8_t *extra = avctx->extradata;
    uint8_t *dst = out->plane_info[0].mm_addr;
    uint32_t sizeimage = V4L2_TYPE_IS_MULTIPLANAR(ctx->type) ?
                         ctx->format.fmt.pix_mp.plane_fmt[0].sizeimage :
                         ctx->format.fmt.pix.sizeimage;
    unsigned int width = ctx->width, height = ctx->height;
    unsigned int max_rpr;
    size_t bytes;

    if (!pkt->data || pkt->size < 10)
        return AVERROR_INVALIDDATA;

    bytes = (size_t)pkt->size + RV30_PREFIX_SIZE;
    if (bytes > RV30_MAX_PACKET || bytes > sizeimage ||
        bytes > out->plane_info[0].length) {
        av_log(avctx, AV_LOG_ERROR,
               "HR30 packet with prefix (%zu bytes) exceeds OUTPUT capacity\n",
               bytes);
        return AVERROR(ENOSPC);
    }
    if (!out->num_planes || !dst)
        return AVERROR(EINVAL);

    if (!extra || avctx->extradata_size < 8)
        goto invalid_metadata;
    max_rpr = extra[1] & 7;
    if (avctx->extradata_size < 8 + 2 * (int)max_rpr ||
        width < 48 || width > 8192 || height < 48 || height > 8192)
        goto invalid_metadata;

    /* Use the initial coded dimensions, not the changing CAPTURE geometry. */
    dst[0] = max_rpr + 1;
    AV_WL32(dst + 1, width);
    AV_WL32(dst + 5, height);
    for (unsigned int i = 1; i <= max_rpr; i++) {
        width  = 4 * extra[6 + 2 * i];
        height = 4 * extra[7 + 2 * i];
        if (width < 48 || height < 48)
            goto invalid_metadata;
        AV_WL32(dst + 1 + 8 * i, width);
        AV_WL32(dst + 5 + 8 * i, height);
    }
    memset(dst + 1 + 8 * (max_rpr + 1), 0, 8 * (7 - max_rpr));

    /* The slice table and payload are consumed as-is by the driver. */
    return v4l2_bufref_to_buf(out, 0, pkt->data, pkt->size, RV30_PREFIX_SIZE);

invalid_metadata:
    av_log(avctx, AV_LOG_ERROR, "Invalid HR30 size table metadata\n");
    return AVERROR_INVALIDDATA;
}

int ff_v4l2_buffer_avpkt_to_buf(const AVPacket *pkt, V4L2Buffer *out)
{
    int ret;

    if (out->context->av_codec_id == AV_CODEC_ID_RV30 &&
        V4L2_TYPE_IS_OUTPUT(out->context->type) &&
        v4l2_format_fourcc(&out->context->format) == V4L2_PIX_FMT_HISTB_RV30) {
        ret = v4l2_buffer_histb_rv30_to_buf(pkt, out);
    } else {
        if (pkt->size < 0 || pkt->size > out->plane_info[0].length) {
            av_log(logger(out), AV_LOG_ERROR,
                   "compressed packet size %d exceeds output buffer size %zu\n",
                   pkt->size, out->plane_info[0].length);
            return AVERROR(ENOSPC);
        }
        ret = v4l2_bufref_to_buf(out, 0, pkt->data, pkt->size, 0);
    }
    if (ret)
        return ret;

    v4l2_set_pts(out, pkt->pts);

    if (pkt->flags & AV_PKT_FLAG_KEY)
        out->flags = V4L2_BUF_FLAG_KEYFRAME;

    return 0;
}

int ff_v4l2_buffer_initialize(V4L2Buffer* avbuf, int index)
{
    V4L2Context *ctx = avbuf->context;
    int ret, i;

    for (i = 0; i < VIDEO_MAX_PLANES; i++)
        avbuf->plane_info[i].export_fd = -1;

    atomic_init(&avbuf->status, V4L2BUF_AVAILABLE);
    avbuf->buf.memory = v4l2_context_memory(ctx);
    avbuf->buf.type = ctx->type;
    avbuf->buf.index = index;

    if (V4L2_TYPE_IS_MULTIPLANAR(ctx->type)) {
        avbuf->buf.length = VIDEO_MAX_PLANES;
        avbuf->buf.m.planes = avbuf->planes;
    }

    if (avbuf->buf.memory == V4L2_MEMORY_DMABUF) {
        if (!V4L2_TYPE_IS_OUTPUT(ctx->type))
            return AVERROR(EINVAL);
        if (V4L2_TYPE_IS_MULTIPLANAR(ctx->type)) {
            avbuf->num_planes = ctx->format.fmt.pix_mp.num_planes;
            avbuf->buf.length = avbuf->num_planes;
            avbuf->buf.m.planes = avbuf->planes;
        } else {
            avbuf->num_planes = 1;
        }
        avbuf->status = V4L2BUF_AVAILABLE;
        return 0;
    }

    ret = ioctl(buf_to_m2mctx(avbuf)->fd, VIDIOC_QUERYBUF, &avbuf->buf);
    if (ret < 0)
        return AVERROR(errno);

    if (V4L2_TYPE_IS_MULTIPLANAR(ctx->type)) {
        avbuf->num_planes = 0;
        /* in MP, the V4L2 API states that buf.length means num_planes */
        for (i = 0; i < avbuf->buf.length; i++) {
            if (avbuf->buf.m.planes[i].length)
                avbuf->num_planes++;
        }
    } else
        avbuf->num_planes = 1;

    for (i = 0; i < avbuf->num_planes; i++) {

        avbuf->plane_info[i].bytesperline = V4L2_TYPE_IS_MULTIPLANAR(ctx->type) ?
            ctx->format.fmt.pix_mp.plane_fmt[i].bytesperline :
            ctx->format.fmt.pix.bytesperline;

        if (V4L2_TYPE_IS_MULTIPLANAR(ctx->type)) {
            avbuf->plane_info[i].length = avbuf->buf.m.planes[i].length;
            avbuf->plane_info[i].mm_addr = mmap(NULL, avbuf->buf.m.planes[i].length,
                                           PROT_READ | PROT_WRITE, MAP_SHARED,
                                           buf_to_m2mctx(avbuf)->fd, avbuf->buf.m.planes[i].m.mem_offset);
        } else {
            avbuf->plane_info[i].length = avbuf->buf.length;
            avbuf->plane_info[i].mm_addr = mmap(NULL, avbuf->buf.length,
                                          PROT_READ | PROT_WRITE, MAP_SHARED,
                                          buf_to_m2mctx(avbuf)->fd, avbuf->buf.m.offset);
        }

        if (avbuf->plane_info[i].mm_addr == MAP_FAILED) {
            avbuf->plane_info[i].mm_addr = NULL;
            return AVERROR(ENOMEM);
        }
    }

    avbuf->status = V4L2BUF_AVAILABLE;

    if (V4L2_TYPE_IS_OUTPUT(ctx->type))
        return 0;

    if (V4L2_TYPE_IS_MULTIPLANAR(ctx->type)) {
        avbuf->buf.m.planes = avbuf->planes;
        avbuf->buf.length   = avbuf->num_planes;

    } else {
        avbuf->buf.bytesused = 0;
    }

    return ff_v4l2_buffer_enqueue(avbuf);
}

int ff_v4l2_buffer_enqueue(V4L2Buffer* avbuf)
{
    int ret;

    avbuf->buf.flags = avbuf->flags;
    ret = ioctl(buf_to_m2mctx(avbuf)->fd, VIDIOC_QBUF, &avbuf->buf);
    if (ret < 0) {
        av_log(logger(avbuf), AV_LOG_ERROR,
               "VIDIOC_QBUF failed: errno=%d (%s)\n", errno, av_err2str(AVERROR(errno)));
        return AVERROR(errno);
    }
    avbuf->status = V4L2BUF_IN_DRIVER;

    return 0;
}
