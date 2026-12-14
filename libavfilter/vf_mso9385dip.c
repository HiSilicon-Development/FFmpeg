/*
 * MSO9385 DIP video filter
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
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
 * Lesser General Public License for more details.
 */

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#include <linux/videodev2.h>

#include "libavutil/common.h"
#include "libavutil/file_open.h"
#include "libavutil/imgutils.h"
#include "libavutil/mathematics.h"
#include "libavutil/opt.h"
#include "libavutil/pixdesc.h"
#include "libavutil/time.h"

#include "avfilter.h"
#include "filters.h"
#include "formats.h"
#include "video.h"

/* The deployment kernel may be newer than the build machine's UAPI. */
#ifndef V4L2_CID_USER_MSO9385_DIP_BASE
#define V4L2_CID_USER_MSO9385_DIP_BASE (V4L2_CID_USER_BASE + 0x1240)
#endif

#define DIP_DRIVER "mso9385-dip"
#define DIP_TIMEOUT_US 2000000
#define DIP_TEMPORAL_WIDTH 1920
#define DIP_TEMPORAL_MAX_HEIGHT 1080

/* Only one pair is in flight. Reusing the queues keeps temporal history. */
typedef struct DIPQueue {
    enum v4l2_buf_type type;
    struct v4l2_pix_format fmt;
    uint8_t *data;
    unsigned int length;
    int streaming;
} DIPQueue;

typedef struct DIPContext {
    const AVClass *class;
    int width, height;
    char *device;
    int deinterlace, dnr;
    enum AVPixelFormat format;

    int fd;
    DIPQueue output, capture;
} DIPContext;

static const struct DIPFormat {
    enum AVPixelFormat av;
    uint32_t v4l2;
    int cpp;
    int min_width;
} dip_formats[] = {
    { AV_PIX_FMT_YUYV422, V4L2_PIX_FMT_YUYV,   2, 64 },
    { AV_PIX_FMT_UYVY422, V4L2_PIX_FMT_UYVY,   2, 64 },
    { AV_PIX_FMT_YVYU422, V4L2_PIX_FMT_YVYU,   2, 64 },
    { AV_PIX_FMT_RGB565LE, V4L2_PIX_FMT_RGB565, 2, 64 },
    { AV_PIX_FMT_BGR0,    V4L2_PIX_FMT_XBGR32, 4, 32 },
    { AV_PIX_FMT_BGRA,    V4L2_PIX_FMT_ABGR32, 4, 32 },
    { AV_PIX_FMT_NV12,    V4L2_PIX_FMT_NV12,   1, 128 },
    { AV_PIX_FMT_NV21,    V4L2_PIX_FMT_NV21,   1, 128 },
};

static const struct DIPFormat *dip_format(enum AVPixelFormat format)
{
    for (int i = 0; i < FF_ARRAY_ELEMS(dip_formats); i++)
        if (dip_formats[i].av == format)
            return &dip_formats[i];
    return NULL;
}

static int dip_rgb(enum AVPixelFormat format)
{
    return !!(av_pix_fmt_desc_get(format)->flags & AV_PIX_FMT_FLAG_RGB);
}

static const struct {
    enum AVColorSpace av;
    enum v4l2_colorspace v4l2;
    enum v4l2_ycbcr_encoding encoding;
} dip_colorspaces[] = {
    { AVCOL_SPC_BT709,        V4L2_COLORSPACE_REC709,        V4L2_YCBCR_ENC_709 },
    { AVCOL_SPC_BT470BG,      V4L2_COLORSPACE_470_SYSTEM_BG, V4L2_YCBCR_ENC_601 },
    { AVCOL_SPC_SMPTE170M,    V4L2_COLORSPACE_SMPTE170M,     V4L2_YCBCR_ENC_601 },
    { AVCOL_SPC_SMPTE240M,    V4L2_COLORSPACE_SMPTE240M,     V4L2_YCBCR_ENC_SMPTE240M },
    { AVCOL_SPC_BT2020_NCL,   V4L2_COLORSPACE_BT2020,        V4L2_YCBCR_ENC_BT2020 },
    { AVCOL_SPC_BT2020_CL,    V4L2_COLORSPACE_BT2020,        V4L2_YCBCR_ENC_BT2020_CONST_LUM },
};

static int dip_ioctl(int fd, unsigned long request, void *arg)
{
    int ret;

    do {
        ret = ioctl(fd, request, arg);
    } while (ret < 0 && errno == EINTR);

    return ret < 0 ? AVERROR(errno) : 0;
}

static int open_device(const char *path)
{
    const unsigned int required = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
    struct v4l2_capability cap = { 0 };
    unsigned int caps;
    int fd, ret;

    fd = avpriv_open(path, O_RDWR | O_NONBLOCK);
    if (fd < 0)
        return AVERROR(errno);

    ret = dip_ioctl(fd, VIDIOC_QUERYCAP, &cap);
    if (ret >= 0) {
        caps = cap.capabilities & V4L2_CAP_DEVICE_CAPS ? cap.device_caps : cap.capabilities;
        if (strncmp((const char *)cap.driver, DIP_DRIVER, sizeof(cap.driver)) ||
            (caps & required) != required)
            ret = AVERROR(ENODEV);
    }
    if (ret < 0) {
        close(fd);
        return ret;
    }

    return fd;
}

static int find_device(AVFilterContext *ctx)
{
    DIPContext *s = ctx->priv;
    struct dirent *entry;
    char path[64];
    DIR *dir;
    int fd = AVERROR(ENODEV);

    if (s->device) {
        fd = open_device(s->device);
        if (fd < 0)
            av_log(ctx, AV_LOG_ERROR, "%s is not an accessible %s M2M device: %s\n",
                   s->device, DIP_DRIVER, av_err2str(fd));
        return fd;
    }

    dir = opendir("/dev");
    if (!dir) {
        int ret = AVERROR(errno);

        av_log(ctx, AV_LOG_ERROR, "Cannot scan /dev for %s: %s\n", DIP_DRIVER, av_err2str(ret));
        return ret;
    }
    while ((entry = readdir(dir))) {
        const char *name = entry->d_name;

        if (strncmp(name, "video", 5) || !name[5] ||
            name[5 + strspn(name + 5, "0123456789")])
            continue;
        if (snprintf(path, sizeof(path), "/dev/%s", name) >= sizeof(path))
            continue;
        fd = open_device(path);
        if (fd >= 0) {
            av_log(ctx, AV_LOG_VERBOSE, "Using %s\n", path);
            break;
        }
        fd = AVERROR(ENODEV);
    }
    closedir(dir);
    if (fd < 0)
        av_log(ctx, AV_LOG_ERROR, "No accessible %s M2M device found under /dev\n", DIP_DRIVER);
    return fd;
}

static void close_device(DIPContext *s)
{
    if (s->fd >= 0) {
        if (s->output.streaming)
            dip_ioctl(s->fd, VIDIOC_STREAMOFF, &s->output.type);
        if (s->capture.streaming)
            dip_ioctl(s->fd, VIDIOC_STREAMOFF, &s->capture.type);
        /* Close also cancels a partly queued pair or failed STREAMON. */
        close(s->fd);
        s->fd = -1;
    }
    if (s->output.length)
        munmap(s->output.data, s->output.length);
    if (s->capture.length)
        munmap(s->capture.data, s->capture.length);
    s->output.length = s->capture.length = 0;
    s->output.streaming = s->capture.streaming = 0;
}

static int query_formats(const AVFilterContext *ctx,
                         AVFilterFormatsConfig **cfg_in,
                         AVFilterFormatsConfig **cfg_out)
{
    const DIPContext *s = ctx->priv;
    static const enum AVPixelFormat inputs[] = {
        AV_PIX_FMT_YUYV422, AV_PIX_FMT_RGB565LE, AV_PIX_FMT_BGR0,
        AV_PIX_FMT_BGRA, AV_PIX_FMT_NONE,
    };
    int ret;

    if (s->deinterlace || s->dnr || dip_format(s->format)->cpp == 1)
        ret = ff_formats_ref(ff_make_formats_list_singleton(dip_format(s->format)->cpp == 1 ?
                             AV_PIX_FMT_NV12 : AV_PIX_FMT_YUYV422), &cfg_in[0]->formats);
    else
        ret = ff_formats_ref(ff_make_format_list(inputs), &cfg_in[0]->formats);
    if (ret < 0)
        return ret;
    ret = ff_formats_ref(ff_make_formats_list_singleton(s->format),
                         &cfg_out[0]->formats);
    if (ret < 0)
        return ret;

    /* Validate unsupported CSC explicitly, instead of requesting auto-conversion. */
    ret = ff_formats_ref(ff_all_color_spaces(), &cfg_in[0]->color_spaces);
    if (ret < 0)
        return ret;
    if (dip_rgb(s->format)) {
        ret = ff_formats_ref(ff_make_formats_list_singleton(AVCOL_SPC_RGB),
                             &cfg_out[0]->color_spaces);
        if (ret < 0)
            return ret;
        ret = ff_formats_ref(ff_make_formats_list_singleton(AVCOL_RANGE_JPEG),
                             &cfg_out[0]->color_ranges);
    } else {
        ret = ff_formats_ref(ff_all_color_spaces(), &cfg_out[0]->color_spaces);
        if (ret < 0)
            return ret;
        ret = ff_formats_ref(ff_all_color_ranges(), &cfg_out[0]->color_ranges);
    }
    if (ret < 0)
        return ret;
    ret = ff_formats_ref(ff_all_color_ranges(), &cfg_in[0]->color_ranges);
    if (ret < 0)
        return ret;
    return ff_set_common_chroma_locations2(ctx, cfg_in, cfg_out, ff_all_chroma_locations());
}

static int check_colorimetry(AVFilterContext *ctx, enum AVPixelFormat format,
                             enum AVColorSpace space, enum AVColorRange range)
{
    const DIPContext *s = ctx->priv;

    if (dip_rgb(format)) {
        if (range == AVCOL_RANGE_MPEG) {
            av_log(ctx, AV_LOG_ERROR, "DIP RGB input requires full-range frames\n");
            return AVERROR(EINVAL);
        }
    } else if (dip_rgb(s->format) &&
               ((space != AVCOL_SPC_UNSPECIFIED && space != AVCOL_SPC_SMPTE170M &&
                 space != AVCOL_SPC_BT470BG) || range == AVCOL_RANGE_JPEG)) {
        av_log(ctx, AV_LOG_ERROR,
               "DIP RGB conversion requires BT.601 limited-range YUV frames\n");
        return AVERROR(EINVAL);
    }
    return 0;
}

static int set_input_colorimetry(AVFilterLink *inlink, struct v4l2_pix_format *pix)
{
    int ret = check_colorimetry(inlink->dst, inlink->format,
                               inlink->colorspace, inlink->color_range);

    if (ret < 0)
        return ret;
    if (dip_rgb(inlink->format)) {
        pix->colorspace = V4L2_COLORSPACE_SRGB;
        pix->ycbcr_enc = V4L2_YCBCR_ENC_601;
        pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
        return 0;
    }

    if (inlink->colorspace != AVCOL_SPC_UNSPECIFIED) {
        for (int i = 0; i < FF_ARRAY_ELEMS(dip_colorspaces); i++) {
            if (dip_colorspaces[i].av == inlink->colorspace) {
                pix->colorspace = dip_colorspaces[i].v4l2;
                pix->ycbcr_enc = dip_colorspaces[i].encoding;
                break;
            }
        }
        if (!pix->colorspace) {
            av_log(inlink->dst, AV_LOG_ERROR, "Unsupported input YUV color space %s\n",
                   av_color_space_name(inlink->colorspace));
            return AVERROR(EINVAL);
        }
    }

    if (inlink->color_range == AVCOL_RANGE_MPEG)
        pix->quantization = V4L2_QUANTIZATION_LIM_RANGE;
    else if (inlink->color_range == AVCOL_RANGE_JPEG)
        pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
    return 0;
}

static int set_capture_colorimetry(AVFilterLink *outlink, const struct v4l2_pix_format *pix)
{
    if (pix->quantization == V4L2_QUANTIZATION_LIM_RANGE)
        outlink->color_range = AVCOL_RANGE_MPEG;
    else if (pix->quantization == V4L2_QUANTIZATION_FULL_RANGE)
        outlink->color_range = AVCOL_RANGE_JPEG;
    else
        return AVERROR(EIO);

    if (dip_rgb(outlink->format)) {
        outlink->colorspace = AVCOL_SPC_RGB;
        outlink->chroma_location = AVCHROMA_LOC_UNSPECIFIED;
        return outlink->color_range == AVCOL_RANGE_JPEG ? 0 : AVERROR(EIO);
    }

    for (int i = 0; i < FF_ARRAY_ELEMS(dip_colorspaces); i++) {
        if (dip_colorspaces[i].v4l2 == pix->colorspace &&
            dip_colorspaces[i].encoding == pix->ycbcr_enc) {
            outlink->colorspace = dip_colorspaces[i].av;
            return 0;
        }
    }
    return AVERROR(EIO);
}

static unsigned int payload_size(const DIPQueue *q)
{
    unsigned int size = q->fmt.bytesperline * q->fmt.height;

    return q->fmt.pixelformat == V4L2_PIX_FMT_NV12 || q->fmt.pixelformat == V4L2_PIX_FMT_NV21 ?
           size * 3 / 2 : size;
}

static int set_format(AVFilterContext *ctx, DIPQueue *q, struct v4l2_pix_format requested)
{
    const DIPContext *s = ctx->priv;
    const char *name = V4L2_TYPE_IS_OUTPUT(q->type) ? "OUTPUT" : "CAPTURE";
    const struct DIPFormat *fmt = dip_format(V4L2_TYPE_IS_OUTPUT(q->type) ?
                                            ctx->inputs[0]->format : s->format);
    const unsigned int stride = requested.width * fmt->cpp;
    const unsigned int payload = stride * requested.height * (fmt->cpp == 1 ? 3 : 2) / 2;
    struct v4l2_format f = { .type = q->type, .fmt.pix = requested };
    int ret;

    ret = dip_ioctl(s->fd, VIDIOC_S_FMT, &f);
    if (ret >= 0)
        ret = dip_ioctl(s->fd, VIDIOC_G_FMT, &f);
    if (ret < 0) {
        av_log(ctx, AV_LOG_ERROR, "Cannot set and read back the DIP %s format: %s\n",
               name, av_err2str(ret));
        return ret;
    }

    q->fmt = f.fmt.pix;
    if (q->fmt.width != requested.width || q->fmt.height != requested.height ||
        q->fmt.pixelformat != requested.pixelformat || q->fmt.field != requested.field ||
        q->fmt.bytesperline != stride || q->fmt.sizeimage < payload ||
        (V4L2_TYPE_IS_OUTPUT(q->type) && q->fmt.sizeimage != payload)) {
        av_log(ctx, AV_LOG_ERROR,
               "DIP %s returned %ux%u format 0x%x field %u stride %u size %u "
               "for requested %ux%u format 0x%x field %u\n",
               name, q->fmt.width, q->fmt.height, q->fmt.pixelformat, q->fmt.field,
               q->fmt.bytesperline, q->fmt.sizeimage, requested.width, requested.height,
               requested.pixelformat, requested.field);
        return AVERROR(EINVAL);
    }
    return 0;
}

static int map_buffer(int fd, DIPQueue *q)
{
    struct v4l2_requestbuffers req = { .type = q->type, .memory = V4L2_MEMORY_MMAP, .count = 1 };
    struct v4l2_buffer buf = { .type = q->type, .memory = V4L2_MEMORY_MMAP };
    void *data;
    int ret;

    ret = dip_ioctl(fd, VIDIOC_REQBUFS, &req);
    if (ret < 0)
        return ret;
    if (!req.count)
        return AVERROR(ENOMEM);
    ret = dip_ioctl(fd, VIDIOC_QUERYBUF, &buf);
    if (ret < 0)
        return ret;
    if (buf.index || buf.length < q->fmt.sizeimage)
        return AVERROR(EIO);

    data = mmap(NULL, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, buf.m.offset);
    if (data == MAP_FAILED)
        return AVERROR(errno);
    q->data = data;
    q->length = buf.length;
    return 0;
}

static int check_geometry(AVFilterContext *ctx)
{
    const DIPContext *s = ctx->priv;
    const AVFilterLink *inlink = ctx->inputs[0];
    const int w = inlink->w, h = inlink->h;

    const struct DIPFormat *fmt = dip_format(inlink->format);
    const int max_width = inlink->format == AV_PIX_FMT_YUYV422 ? 3840 : 1920;
    const int max_height = inlink->format == AV_PIX_FMT_YUYV422 ? 2160 : 1088;

    if (w < fmt->min_width || w > max_width || (w & 31) || h < 16 || h > max_height ||
        (fmt->cpp == 1 && (h & 63))) {
        av_log(ctx, AV_LOG_ERROR, "Invalid DIP %s input size %dx%d\n",
               av_get_pix_fmt_name(inlink->format), w, h);
        return AVERROR(EINVAL);
    }
    if (fmt->cpp == 1 && (w != s->width || h != s->height)) {
        av_log(ctx, AV_LOG_ERROR, "Linear NV12 input requires an unscaled NV12/NV21 output\n");
        return AVERROR(EINVAL);
    }
    if (s->deinterlace || s->dnr) {
        if (w != DIP_TEMPORAL_WIDTH || s->width != w || s->height != h ||
            h > DIP_TEMPORAL_MAX_HEIGHT || (s->deinterlace && (h < 32 || (h & 3)))) {
            av_log(ctx, AV_LOG_ERROR,
                   "DIP %s requires matching 1920-wide input and output, with %s; got %dx%d to %dx%d\n",
                   s->deinterlace ? "3D deinterlacing" : "DNR",
                   s->deinterlace ? "height 32..1080 in multiples of four" : "height 16..1080",
                   w, h, s->width, s->height);
            return AVERROR(EINVAL);
        }
    } else if (w > 2 * s->width || s->width > 2 * w || h > 2 * s->height || s->height > 2 * h) {
        av_log(ctx, AV_LOG_ERROR, "DIP scale ratio exceeds 2:1 on an axis (%dx%d to %dx%d)\n",
               w, h, s->width, s->height);
        return AVERROR(EINVAL);
    }
    return 0;
}

static int config_output(AVFilterLink *outlink)
{
    AVFilterContext *ctx = outlink->src;
    DIPContext *s = ctx->priv;
    AVFilterLink *inlink = ctx->inputs[0];
    struct v4l2_pix_format input = {
        .width = inlink->w, .height = inlink->h / (s->deinterlace ? 2 : 1),
        .pixelformat = dip_format(inlink->format)->v4l2,
        .field = s->deinterlace ? V4L2_FIELD_ALTERNATE : V4L2_FIELD_NONE,
        .priv = V4L2_PIX_FMT_PRIV_MAGIC,
    };
    const struct v4l2_pix_format capture = {
        .width = s->width, .height = s->height,
        .pixelformat = dip_format(s->format)->v4l2,
        .field = V4L2_FIELD_NONE,
        .priv = V4L2_PIX_FMT_PRIV_MAGIC,
    };
    int ret;

    ret = check_geometry(ctx);
    if (ret < 0)
        return ret;
    ret = set_input_colorimetry(inlink, &input);
    if (ret < 0)
        return ret;
    ret = find_device(ctx);
    if (ret < 0)
        return ret;
    s->fd = ret;

    ret = set_format(ctx, &s->output, input);
    if (ret < 0)
        goto fail;
    if ((input.colorspace && input.colorspace != s->output.fmt.colorspace) ||
        (input.ycbcr_enc && input.ycbcr_enc != s->output.fmt.ycbcr_enc) ||
        (input.quantization && input.quantization != s->output.fmt.quantization)) {
        av_log(ctx, AV_LOG_ERROR, "DIP OUTPUT changed the requested colorimetry\n");
        ret = AVERROR(EINVAL);
        goto fail;
    }
    if (dip_rgb(s->format) && !dip_rgb(inlink->format) &&
        (s->output.fmt.ycbcr_enc != V4L2_YCBCR_ENC_601 ||
         s->output.fmt.quantization != V4L2_QUANTIZATION_LIM_RANGE)) {
        av_log(ctx, AV_LOG_ERROR, "DIP RGB conversion requires BT.601 limited-range YUV input\n");
        ret = AVERROR(EINVAL);
        goto fail;
    }
    ret = set_format(ctx, &s->capture, capture);
    if (ret < 0)
        goto fail;
    ret = set_capture_colorimetry(outlink, &s->capture.fmt);
    if (ret < 0) {
        av_log(ctx, AV_LOG_ERROR, "Unexpected DIP CAPTURE colorimetry\n");
        goto fail;
    }

    if (s->dnr) {
        struct v4l2_control control = { .id = V4L2_CID_USER_MSO9385_DIP_BASE, .value = 1 };

        ret = dip_ioctl(s->fd, VIDIOC_S_CTRL, &control);
        if (ret < 0) {
            av_log(ctx, AV_LOG_ERROR, "Cannot enable DIP temporal noise reduction: %s\n", av_err2str(ret));
            goto fail;
        }
    }
    ret = map_buffer(s->fd, &s->output);
    if (ret >= 0)
        ret = map_buffer(s->fd, &s->capture);
    if (ret < 0) {
        av_log(ctx, AV_LOG_ERROR, "Cannot map DIP buffers: %s\n", av_err2str(ret));
        goto fail;
    }

    outlink->w = s->width;
    outlink->h = s->height;
    av_reduce(&outlink->sample_aspect_ratio.num, &outlink->sample_aspect_ratio.den,
              (int64_t)inlink->sample_aspect_ratio.num * inlink->w * outlink->h,
              (int64_t)inlink->sample_aspect_ratio.den * inlink->h * outlink->w, INT_MAX);
    outlink->time_base = inlink->time_base;
    ff_filter_link(outlink)->frame_rate = ff_filter_link(inlink)->frame_rate;
    if (s->deinterlace) {
        outlink->time_base = av_mul_q(inlink->time_base, (AVRational){ 1, 2 });
        ff_filter_link(outlink)->frame_rate = av_mul_q(ff_filter_link(inlink)->frame_rate,
                                                       (AVRational){ 2, 1 });
    }
    return 0;

fail:
    close_device(s);
    return ret;
}

static int start_queue(int fd, DIPQueue *q)
{
    int ret = dip_ioctl(fd, VIDIOC_STREAMON, &q->type);

    if (ret >= 0)
        q->streaming = 1;
    return ret;
}

static int dequeue(AVFilterContext *ctx, int fd, const DIPQueue *q, struct v4l2_buffer *buf,
                   enum v4l2_field field, int64_t deadline)
{
    struct pollfd pfd = {
        .fd = fd,
        .events = V4L2_TYPE_IS_OUTPUT(q->type) ? POLLOUT : POLLIN,
    };

    for (;;) {
        int64_t remaining = deadline - av_gettime_relative();
        int ret;

        if (remaining <= 0)
            return AVERROR(ETIMEDOUT);
        ret = ioctl(fd, VIDIOC_DQBUF, buf);
        if (ret >= 0)
            break;
        if (errno == EINTR)
            continue;
        if (errno != EAGAIN)
            return AVERROR(errno);
        ret = poll(&pfd, 1, (remaining + 999) / 1000);
        if (ret < 0 && errno != EINTR)
            return AVERROR(errno);
        if (ret > 0 && (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)))
            return AVERROR(EIO);
    }

    if (buf->type != q->type || buf->memory != V4L2_MEMORY_MMAP || buf->index ||
        (buf->flags & (V4L2_BUF_FLAG_ERROR | V4L2_BUF_FLAG_QUEUED)) ||
        buf->field != field || buf->length != q->length || buf->bytesused != payload_size(q)) {
        av_log(ctx, AV_LOG_ERROR,
               "Invalid DIP %s buffer: index %u flags 0x%x field %u length %u bytesused %u\n",
               V4L2_TYPE_IS_OUTPUT(q->type) ? "OUTPUT" : "CAPTURE",
               buf->index, buf->flags, buf->field, buf->length, buf->bytesused);
        return AVERROR(EIO);
    }
    return 0;
}

static int run_dip(AVFilterContext *ctx, const AVFrame *in, AVFrame *out, enum v4l2_field field)
{
    DIPContext *s = ctx->priv;
    const DIPQueue *src = &s->output, *dst = &s->capture;
    struct v4l2_buffer capture = { .type = dst->type, .memory = V4L2_MEMORY_MMAP };
    struct v4l2_buffer output = {
        .type = src->type, .memory = V4L2_MEMORY_MMAP, .field = field,
        .bytesused = src->fmt.sizeimage,
    };
    const int src_stride = in->linesize[0];
    const uint8_t *src_data = in->data[0] + (field == V4L2_FIELD_BOTTOM ? src_stride : 0);
    int64_t deadline;
    int ret;

    av_image_copy_plane(src->data, src->fmt.bytesperline, src_data,
                        s->deinterlace ? 2 * src_stride : src_stride,
                        src->fmt.bytesperline, src->fmt.height);
    if (src->fmt.pixelformat == V4L2_PIX_FMT_NV12)
        av_image_copy_plane(src->data + src->fmt.bytesperline * src->fmt.height,
                            src->fmt.bytesperline, in->data[1], in->linesize[1],
                            src->fmt.bytesperline, src->fmt.height / 2);

    ret = dip_ioctl(s->fd, VIDIOC_QBUF, &capture);
    if (ret >= 0)
        ret = dip_ioctl(s->fd, VIDIOC_QBUF, &output);
    if (ret < 0) {
        av_log(ctx, AV_LOG_ERROR, "Cannot queue DIP buffers: %s\n", av_err2str(ret));
        return ret;
    }
    if (!s->output.streaming) {
        ret = start_queue(s->fd, &s->capture);
        if (ret >= 0)
            ret = start_queue(s->fd, &s->output);
        if (ret < 0) {
            av_log(ctx, AV_LOG_ERROR, "Cannot start DIP queues: %s\n", av_err2str(ret));
            return ret;
        }
    }

    deadline = av_gettime_relative() + DIP_TIMEOUT_US;
    ret = dequeue(ctx, s->fd, dst, &capture, V4L2_FIELD_NONE, deadline);
    if (ret >= 0)
        ret = dequeue(ctx, s->fd, src, &output, field, deadline);
    if (ret >= 0 && capture.sequence != output.sequence)
        ret = AVERROR(EIO);
    if (ret < 0) {
        av_log(ctx, AV_LOG_ERROR, "DIP buffer completion failed: %s\n", av_err2str(ret));
        return ret;
    }

    av_image_copy_plane(out->data[0], out->linesize[0], dst->data, dst->fmt.bytesperline,
                        dst->fmt.bytesperline, dst->fmt.height);
    if (dst->fmt.pixelformat == V4L2_PIX_FMT_NV12 || dst->fmt.pixelformat == V4L2_PIX_FMT_NV21)
        av_image_copy_plane(out->data[1], out->linesize[1],
                            dst->data + dst->fmt.bytesperline * dst->fmt.height,
                            dst->fmt.bytesperline, dst->fmt.bytesperline, dst->fmt.height / 2);
    return 0;
}


static int filter_frame(AVFilterLink *inlink, AVFrame *in)
{
    AVFilterContext *ctx = inlink->dst;
    DIPContext *s = ctx->priv;
    AVFilterLink *outlink = ctx->outputs[0];
    AVFrame *out = NULL;
    int64_t pts = in->pts, duration = in->duration;
    enum v4l2_field field = V4L2_FIELD_NONE;
    int ret;

    if (s->fd < 0) {
        ret = AVERROR(EIO);
        goto end;
    }
    ret = check_colorimetry(ctx, inlink->format,
                           in->colorspace == AVCOL_SPC_UNSPECIFIED ?
                           inlink->colorspace : in->colorspace,
                           in->color_range == AVCOL_RANGE_UNSPECIFIED ?
                           inlink->color_range : in->color_range);
    if (ret < 0)
        goto end;
    if (s->dnr && (in->flags & AV_FRAME_FLAG_INTERLACED)) {
        av_log(ctx, AV_LOG_ERROR, "DIP DNR requires progressive input frames\n");
        ret = AVERROR(EINVAL);
        goto end;
    }
    if (s->deinterlace) {
        AVRational rate = ff_filter_link(outlink)->frame_rate;

        field = !(in->flags & AV_FRAME_FLAG_INTERLACED) ||
                (in->flags & AV_FRAME_FLAG_TOP_FIELD_FIRST) ? V4L2_FIELD_TOP : V4L2_FIELD_BOTTOM;
        if (pts != AV_NOPTS_VALUE)
            pts = av_rescale_q(pts, inlink->time_base, outlink->time_base);
        if (duration > 0)
            duration = av_rescale_q(duration, av_mul_q(inlink->time_base, (AVRational){ 1, 2 }),
                                    outlink->time_base);
        else if (rate.num > 0 && rate.den > 0)
            duration = av_rescale_q(1, av_inv_q(rate), outlink->time_base);
    }

    for (int i = 0; i < 1 + s->deinterlace; i++) {
        out = ff_get_video_buffer(outlink, outlink->w, outlink->h);
        if (!out) {
            ret = AVERROR(ENOMEM);
            goto end;
        }
        ret = av_frame_copy_props(out, in);
        if (ret < 0)
            goto end;

        av_reduce(&out->sample_aspect_ratio.num, &out->sample_aspect_ratio.den,
                  (int64_t)in->sample_aspect_ratio.num * in->width * out->height,
                  (int64_t)in->sample_aspect_ratio.den * in->height * out->width, INT_MAX);
        /* YUV packing and scaling preserve per-frame matrix/range metadata. */
        if (dip_rgb(inlink->format) || dip_rgb(s->format)) {
            out->colorspace = outlink->colorspace;
            out->color_range = outlink->color_range;
            out->chroma_location = outlink->chroma_location;
        }
        if (out->width != in->width || out->height != in->height)
            av_frame_side_data_remove_by_props(&out->side_data, &out->nb_side_data,
                                               AV_SIDE_DATA_PROP_SIZE_DEPENDENT);
        if (s->deinterlace) {
            out->flags &= ~(AV_FRAME_FLAG_INTERLACED | AV_FRAME_FLAG_TOP_FIELD_FIRST);
            out->repeat_pict = 0;
            out->duration = duration;
            out->pts = pts;
            out->time_base = outlink->time_base;
            if (i)
                av_frame_remove_side_data(out, AV_FRAME_DATA_A53_CC);
        }

        ret = run_dip(ctx, in, out, field);
        if (ret < 0)
            goto end;
        ret = ff_filter_frame(outlink, out);
        out = NULL;
        if (ret < 0)
            goto end;
        if (s->deinterlace && !i) {
            field = field == V4L2_FIELD_TOP ? V4L2_FIELD_BOTTOM : V4L2_FIELD_TOP;
            pts = pts != AV_NOPTS_VALUE && duration > 0 ? av_sat_add64(pts, duration) : AV_NOPTS_VALUE;
        }
    }

end:
    if (ret < 0)
        close_device(s);
    av_frame_free(&out);
    av_frame_free(&in);
    return ret;
}

static av_cold int preinit(AVFilterContext *ctx)
{
    DIPContext *s = ctx->priv;

    s->fd = -1;
    s->output.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    s->capture.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    return 0;
}

static av_cold int init(AVFilterContext *ctx)
{
    DIPContext *s = ctx->priv;
    const struct DIPFormat *fmt = dip_format(s->format);

    if (!fmt) {
        av_log(ctx, AV_LOG_ERROR, "Unsupported DIP output pixel format\n");
        return AVERROR(EINVAL);
    }
    if (s->width < fmt->min_width || (s->width & 31) || s->height < 16 ||
        (fmt->cpp == 1 && (s->height & 63))) {
        av_log(ctx, AV_LOG_ERROR,
               "DIP requires w=%d..1920 in multiples of 32 and h=16..1088%s\n",
               fmt->min_width, fmt->cpp == 1 ? " in multiples of 64" : "");
        return AVERROR(EINVAL);
    }
    if ((s->deinterlace && s->dnr) || ((s->deinterlace || s->dnr) && s->format != AV_PIX_FMT_YUYV422)) {
        av_log(ctx, AV_LOG_ERROR, "DIP deinterlace and dnr are mutually exclusive and require yuyv422 output\n");
        return AVERROR(EINVAL);
    }
    return 0;
}

static av_cold void uninit(AVFilterContext *ctx)
{
    close_device(ctx->priv);
}

#define OFFSET(x) offsetof(DIPContext, x)
#define FLAGS (AV_OPT_FLAG_FILTERING_PARAM | AV_OPT_FLAG_VIDEO_PARAM)
static const AVOption mso9385dip_options[] = {
    { "w", "Output width", OFFSET(width), AV_OPT_TYPE_INT, { .i64 = 0 }, 0, 1920, FLAGS },
    { "h", "Output height", OFFSET(height), AV_OPT_TYPE_INT, { .i64 = 0 }, 0, 1088, FLAGS },
    { "device", "V4L2 device path", OFFSET(device), AV_OPT_TYPE_STRING, { .str = NULL }, .flags = FLAGS },
    { "deinterlace", "Enable 3D deinterlacing", OFFSET(deinterlace), AV_OPT_TYPE_BOOL, { .i64 = 0 }, 0, 1, FLAGS },
    { "dnr", "Enable temporal noise reduction", OFFSET(dnr), AV_OPT_TYPE_BOOL, { .i64 = 0 }, 0, 1, FLAGS },
    { "format", "Output pixel format", OFFSET(format), AV_OPT_TYPE_PIXEL_FMT, { .i64 = AV_PIX_FMT_YUYV422 },
      AV_PIX_FMT_NONE, INT_MAX, FLAGS },
    { NULL }
};

AVFILTER_DEFINE_CLASS(mso9385dip);

static const AVFilterPad inputs[] = {
    { .name = "default", .type = AVMEDIA_TYPE_VIDEO, .filter_frame = filter_frame },
};

static const AVFilterPad outputs[] = {
    { .name = "default", .type = AVMEDIA_TYPE_VIDEO, .config_props = config_output },
};

const FFFilter ff_vf_mso9385dip = {
    .p.name        = "mso9385dip",
    .p.description = NULL_IF_CONFIG_SMALL("Scale, convert, deinterlace or denoise using the MSO9385 DIP."),
    .p.priv_class  = &mso9385dip_class,
    .priv_size     = sizeof(DIPContext),
    .preinit       = preinit,
    .init          = init,
    .uninit        = uninit,
    FILTER_INPUTS(inputs),
    FILTER_OUTPUTS(outputs),
    FILTER_QUERY_FUNC2(query_formats),
};
