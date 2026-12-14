/*
 * V4L2 mem2mem PNG decoder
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

#include "libavutil/intreadwrite.h"
#include "libavutil/macros.h"
#include "libavutil/opt.h"

#include "avcodec.h"
#include "codec_internal.h"
#include "decode.h"
#include "png.h"
#include "v4l2_m2m.h"

#define PNG_MAX_DIM    8191U
#define PNG_MAX_STREAM (272U * 1024 * 1024)
#define PNG_WAIT_MS    30000

/* The kernel validates chunk CRCs and PNG semantics. Here we establish
 * dimensions and require exactly one whole, supported PNG before QBUF. */
static int png_packet_dimensions(const AVPacket *pkt, int *width, int *height)
{
    const uint8_t *p = pkt->data;
    unsigned int w, h;
    size_t pos, size;
    int have_data = 0;

    if (pkt->size < 33 || pkt->size > (int)PNG_MAX_STREAM || !p ||
        AV_RB64(p) != PNGSIG || AV_RB32(p + 8) != 13 ||
        AV_RB32(p + 12) != MKBETAG('I', 'H', 'D', 'R'))
        return AVERROR_INVALIDDATA;

    w = AV_RB32(p + 16);
    h = AV_RB32(p + 20);
    if (!w || w > PNG_MAX_DIM || !h || h > PNG_MAX_DIM)
        return AVERROR_INVALIDDATA;
    if (p[26] || p[27] || p[28])
        return AVERROR(ENOSYS);
    switch (p[25]) {
    case PNG_COLOR_TYPE_GRAY:
        if (p[24] != 1 && p[24] != 2 && p[24] != 4 && p[24] != 8 && p[24] != 16)
            return AVERROR(ENOSYS);
        break;
    case PNG_COLOR_TYPE_RGB:
    case PNG_COLOR_TYPE_GRAY_ALPHA:
    case PNG_COLOR_TYPE_RGB_ALPHA:
        if (p[24] != 8 && p[24] != 16)
            return AVERROR(ENOSYS);
        break;
    default:
        return AVERROR(ENOSYS);
    }

    size = pkt->size;
    for (pos = 33; size - pos >= 12; ) {
        unsigned int len = AV_RB32(p + pos);
        uint32_t type = AV_RB32(p + pos + 4);

        if (len > size - pos - 12)
            return AVERROR_INVALIDDATA;
        pos += len + 12;
        switch (type) {
        case MKBETAG('I', 'D', 'A', 'T'):
            have_data |= len != 0;
            break;
        case MKBETAG('I', 'E', 'N', 'D'):
            if (len || pos != size || !have_data)
                return AVERROR_INVALIDDATA;
            *width = w;
            *height = h;
            return 0;
        case MKBETAG('I', 'H', 'D', 'R'):
            return AVERROR_INVALIDDATA;
        case MKBETAG('a', 'c', 'T', 'L'):
        case MKBETAG('f', 'c', 'T', 'L'):
        case MKBETAG('f', 'd', 'A', 'T'):
            return AVERROR(ENOSYS);
        }
    }
    return AVERROR_INVALIDDATA;
}

static int png_open_queues(AVCodecContext *avctx, int width, int height,
                           unsigned int size)
{
    V4L2m2mPriv *priv = avctx->priv_data;
    V4L2m2mContext *s;
    int ret;

    ret = ff_set_dimensions(avctx, width, height);
    if (ret < 0)
        return ret;
    ret = ff_v4l2_m2m_create_context(priv, &s);
    if (ret < 0)
        return ret;

    s->avctx = avctx;
    s->output.width = s->capture.width = width;
    s->output.height = s->capture.height = height;
    s->output.av_codec_id = AV_CODEC_ID_PNG;
    s->output.av_pix_fmt = AV_PIX_FMT_NONE;
    /* Page-size granularity avoids reallocating for small byte-count changes.
     * The packet limit is already page aligned and bounds this addition. */
    s->output.sizeimage = FFALIGN(size, 4096);
    s->capture.av_codec_id = AV_CODEC_ID_RAWVIDEO;
    s->capture.defer_requeue = 1;

    ret = ff_v4l2_m2m_codec_init(priv);
    if (ret < 0)
        return ret;
    if (size > s->output.format.fmt.pix.sizeimage)
        return AVERROR(ENOSPC);
    avctx->pix_fmt = s->capture.av_pix_fmt;
    ret = ff_v4l2_context_init(&s->capture);
    if (ret < 0)
        return ret;
    ret = ff_v4l2_context_set_status(&s->capture, VIDIOC_STREAMON);
    if (ret < 0)
        return ret;
    return ff_v4l2_context_set_status(&s->output, VIDIOC_STREAMON);
}

/* 0: ready, 1: all CAPTURE slots retained by downstream, <0: QBUF error. */
static int png_ready_capture(V4L2Context *capture)
{
    V4L2Buffer *available = NULL;

    for (int i = 0; i < capture->num_buffers; i++) {
        V4L2Buffer *buf = &capture->buffers[i];
        int status = atomic_load_explicit(&buf->status, memory_order_acquire);

        if (status == V4L2BUF_IN_DRIVER)
            return 0;
        if (!available && status == V4L2BUF_AVAILABLE)
            available = buf;
    }
    if (!available)
        return 1;

    available->buf.bytesused = 0;
    return ff_v4l2_buffer_enqueue(available);
}

static int png_receive_frame(AVCodecContext *avctx, AVFrame *frame)
{
    V4L2m2mPriv *priv = avctx->priv_data;
    V4L2m2mContext *s = priv->context;
    V4L2Buffer *src, *dst, *completed;
    AVPacket pkt = { 0 };
    int width, height, ret;

    /* With no pending asynchronous work, input EOF is also output EOF. */
    ret = ff_decode_get_packet(avctx, &pkt);
    if (ret < 0)
        return ret;
    ret = png_packet_dimensions(&pkt, &width, &height);
    if (ret < 0) {
        av_log(avctx, AV_LOG_ERROR, "Invalid or unsupported V4L2 PNG packet\n");
        goto done;
    }

    if (s) {
        if (width != s->output.width || height != s->output.height ||
            (unsigned int)pkt.size > s->output.format.fmt.pix.sizeimage)
            ret = 1;
        else
            ret = png_ready_capture(&s->capture);
        if (ret < 0)
            goto io_error;
        if (ret > 0) {
            /* No outstanding job. Give new formats, larger input or exhausted
             * capture slots fresh queues without invalidating retained frames. */
            ff_v4l2_m2m_codec_end(priv);
            s = NULL;
        }
    }
    if (!s) {
        ret = png_open_queues(avctx, width, height, pkt.size);
        if (ret < 0)
            goto io_error;
        s = priv->context;
    }

    src = &s->output.buffers[0];
    ret = ff_v4l2_buffer_avpkt_to_buf(&pkt, src);
    if (ret < 0)
        goto done;
    ret = ff_v4l2_buffer_enqueue(src);
    if (ret < 0)
        goto io_error;

    ret = ff_v4l2_context_wait_buffer(&s->capture, &dst, PNG_WAIT_MS);
    if (ret < 0)
        goto io_error;
    /* The driver marks CAPTURE done first; don't assume OUTPUT is done yet. */
    ret = ff_v4l2_context_wait_buffer(&s->output, &completed, PNG_WAIT_MS);
    if (ret < 0)
        goto io_error;
    if (src != completed) {
        ret = AVERROR(EIO);
        goto io_error;
    }
    if ((src->buf.flags | dst->buf.flags) & V4L2_BUF_FLAG_ERROR) {
        av_log(avctx, AV_LOG_ERROR, "PNG hardware rejected the picture\n");
        ret = AVERROR_INVALIDDATA;
        goto done;
    }
    if (dst->num_planes != 1 || !dst->plane_info[0].mm_addr ||
        dst->buf.bytesused != s->capture.format.fmt.pix.sizeimage ||
        dst->buf.bytesused > dst->plane_info[0].length) {
        ret = AVERROR(EIO);
        goto io_error;
    }

    ret = ff_v4l2_buffer_buf_to_avframe(frame, dst);
    if (ret < 0)
        goto done;
    frame->flags |= AV_FRAME_FLAG_KEY;
    frame->pict_type = AV_PICTURE_TYPE_I;
    frame->alpha_mode = AVALPHA_MODE_STRAIGHT;
    frame->pkt_dts = pkt.dts;
    ret = ff_decode_frame_props(avctx, frame);
    if (ret < 0)
        av_frame_unref(frame);
    goto done;

io_error:
    /* A queue failure can strand a submitted job. STREAMOFF cancels it;
     * the next packet starts clean instead of spinning or reporting EOF. */
    if (ret == AVERROR(EAGAIN) || ret == AVERROR_EOF)
        ret = AVERROR(EIO);
    av_log(avctx, AV_LOG_ERROR, "V4L2 PNG queue failure: %s\n", av_err2str(ret));
    ff_v4l2_m2m_codec_end(priv);
done:
    av_packet_unref(&pkt);
    return ret;
}

static av_cold int png_init(AVCodecContext *avctx)
{
    V4L2m2mPriv *priv = avctx->priv_data;

    priv->num_output_buffers = 1;
    avctx->pix_fmt = AV_PIX_FMT_RGBA;
    avctx->alpha_mode = AVALPHA_MODE_STRAIGHT;
    return 0;
}

static av_cold int png_close(AVCodecContext *avctx)
{
    return ff_v4l2_m2m_codec_end(avctx->priv_data);
}

static void png_flush(AVCodecContext *avctx)
{
    png_close(avctx);
}

static const AVOption png_options[] = {
    { "num_capture_buffers", "Number of mapped capture buffers",
      offsetof(V4L2m2mPriv, num_capture_buffers), AV_OPT_TYPE_INT,
      { .i64 = 4 }, 2, INT_MAX, AV_OPT_FLAG_VIDEO_PARAM | AV_OPT_FLAG_DECODING_PARAM },
    { NULL },
};

static const AVClass png_class = {
    .class_name = "png_v4l2m2m_decoder",
    .item_name  = av_default_item_name,
    .option     = png_options,
    .version    = LIBAVUTIL_VERSION_INT,
};

const FFCodec ff_png_v4l2m2m_decoder = {
    .p.name         = "png_v4l2m2m",
    CODEC_LONG_NAME("V4L2 mem2mem PNG decoder wrapper"),
    .p.type         = AVMEDIA_TYPE_VIDEO,
    .p.id           = AV_CODEC_ID_PNG,
    .p.capabilities = AV_CODEC_CAP_HARDWARE | AV_CODEC_CAP_AVOID_PROBING,
    .p.priv_class   = &png_class,
    .p.wrapper_name = "v4l2m2m",
    .priv_data_size = sizeof(V4L2m2mPriv),
    .init           = png_init,
    .close          = png_close,
    .flush          = png_flush,
    FF_CODEC_RECEIVE_FRAME_CB(png_receive_frame),
    CODEC_PIXFMTS(AV_PIX_FMT_RGBA, AV_PIX_FMT_BGRA),
};
