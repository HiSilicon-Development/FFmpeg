/*
 * MSO9385 2D Graphics Engine (GE) video filter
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

#include <linux/mso9385-ge.h>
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

#define GE_DRIVER "mso9385-ge"
#define GE_MAX_DIM 4096
#define GE_MAX_DOWNSCALE 32
#define GE_TIMEOUT_US 2000000

typedef struct GEQueue {
    enum v4l2_buf_type type;
    struct v4l2_pix_format fmt;
    uint8_t *data;
    unsigned int length;
    int streaming;
} GEQueue;

typedef struct GEContext {
    const AVClass *class;
    int width, height;
    enum AVPixelFormat format;
    int rotate;
    int crop_x, crop_y, crop_w, crop_h;
    int op;
    int bg_color;
    char *device;

    int eff_crop_x, eff_crop_y, eff_crop_w, eff_crop_h;
    int out_w, out_h;
    enum AVPixelFormat out_fmt;

    int fd;
    GEQueue output, capture;
} GEContext;

static const struct GEFormat {
    enum AVPixelFormat av;
    uint32_t v4l2;
    int bpp;
    int yuv;
    int has_alpha;
} ge_formats[] = {
    { AV_PIX_FMT_BGRA,     V4L2_PIX_FMT_ABGR32, 4, 0, 1 },
    { AV_PIX_FMT_BGR0,     V4L2_PIX_FMT_XBGR32, 4, 0, 0 },
    { AV_PIX_FMT_RGBA,     V4L2_PIX_FMT_RGBA32, 4, 0, 1 },
    { AV_PIX_FMT_RGB565LE, V4L2_PIX_FMT_RGB565, 2, 0, 0 },
    { AV_PIX_FMT_YUYV422,  V4L2_PIX_FMT_YUYV,   2, 1, 0 },
};

static const struct GEFormat *ge_find_format(enum AVPixelFormat av)
{
    for (int i = 0; i < FF_ARRAY_ELEMS(ge_formats); i++)
        if (ge_formats[i].av == av)
            return &ge_formats[i];
    return NULL;
}

static int ge_ioctl(int fd, unsigned long request, void *arg)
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

    ret = ge_ioctl(fd, VIDIOC_QUERYCAP, &cap);
    if (ret >= 0) {
        caps = cap.capabilities & V4L2_CAP_DEVICE_CAPS ? cap.device_caps : cap.capabilities;
        if (strncmp((const char *)cap.driver, GE_DRIVER, sizeof(cap.driver)) ||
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
    GEContext *s = ctx->priv;
    struct dirent *entry;
    char path[64];
    DIR *dir;
    int fd = AVERROR(ENODEV);

    if (s->device && *s->device) {
        fd = open_device(s->device);
        if (fd < 0)
            av_log(ctx, AV_LOG_ERROR, "%s is not an accessible %s M2M device: %s\n",
                   s->device, GE_DRIVER, av_err2str(fd));
        return fd;
    }

    dir = opendir("/dev");
    if (!dir) {
        int ret = AVERROR(errno);

        av_log(ctx, AV_LOG_ERROR, "Cannot scan /dev for %s: %s\n", GE_DRIVER, av_err2str(ret));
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
        av_log(ctx, AV_LOG_ERROR, "No accessible %s M2M device found under /dev\n", GE_DRIVER);
    return fd;
}

static void close_device(GEContext *s)
{
    if (s->fd >= 0) {
        if (s->output.streaming)
            ge_ioctl(s->fd, VIDIOC_STREAMOFF, &s->output.type);
        if (s->capture.streaming)
            ge_ioctl(s->fd, VIDIOC_STREAMOFF, &s->capture.type);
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
    const GEContext *s = ctx->priv;
    static const enum AVPixelFormat all_fmts[] = {
        AV_PIX_FMT_BGRA, AV_PIX_FMT_BGR0, AV_PIX_FMT_RGBA,
        AV_PIX_FMT_RGB565LE, AV_PIX_FMT_YUYV422, AV_PIX_FMT_NONE,
    };
    static const enum AVPixelFormat rgb_fmts[] = {
        AV_PIX_FMT_BGRA, AV_PIX_FMT_BGR0, AV_PIX_FMT_RGBA,
        AV_PIX_FMT_RGB565LE, AV_PIX_FMT_NONE,
    };
    static const enum AVPixelFormat alpha_fmts[] = {
        AV_PIX_FMT_BGRA, AV_PIX_FMT_RGBA, AV_PIX_FMT_NONE,
    };
    const enum AVPixelFormat *in_list = s->op == V4L2_MSO9385_GE_ALPHA_BLEND ? alpha_fmts :
                                        s->op == V4L2_MSO9385_GE_SOLID_FILL  ? rgb_fmts :
                                                                               all_fmts;
    int ret;

    if (s->format == AV_PIX_FMT_NONE) {
        ret = ff_set_common_formats2(ctx, cfg_in, cfg_out, ff_make_format_list(in_list));
    } else {
        ret = ff_formats_ref(ff_make_format_list(in_list), &cfg_in[0]->formats);
        if (ret < 0)
            return ret;
        ret = ff_formats_ref(ff_make_formats_list_singleton(s->format), &cfg_out[0]->formats);
    }
    if (ret < 0)
        return ret;

    ret = ff_formats_ref(ff_all_color_spaces(), &cfg_in[0]->color_spaces);
    if (ret < 0)
        return ret;
    ret = ff_formats_ref(ff_all_color_ranges(), &cfg_in[0]->color_ranges);
    if (ret < 0)
        return ret;
    ret = ff_formats_ref(ff_all_color_spaces(), &cfg_out[0]->color_spaces);
    if (ret < 0)
        return ret;
    ret = ff_formats_ref(ff_all_color_ranges(), &cfg_out[0]->color_ranges);
    if (ret < 0)
        return ret;
    return ff_set_common_chroma_locations2(ctx, cfg_in, cfg_out, ff_all_chroma_locations());
}

static int set_format(AVFilterContext *ctx, GEQueue *q, struct v4l2_pix_format requested, int bpp)
{
    const GEContext *s = ctx->priv;
    const char *name = V4L2_TYPE_IS_OUTPUT(q->type) ? "OUTPUT" : "CAPTURE";
    const unsigned int stride = requested.width * bpp;
    const unsigned int size = stride * requested.height;
    struct v4l2_format f = { .type = q->type, .fmt.pix = requested };
    int ret;

    ret = ge_ioctl(s->fd, VIDIOC_S_FMT, &f);
    if (ret >= 0)
        ret = ge_ioctl(s->fd, VIDIOC_G_FMT, &f);
    if (ret < 0) {
        av_log(ctx, AV_LOG_ERROR, "Cannot set GE %s format: %s\n", name, av_err2str(ret));
        return ret;
    }
    q->fmt = f.fmt.pix;
    if (q->fmt.width != requested.width || q->fmt.height != requested.height ||
        q->fmt.pixelformat != requested.pixelformat || q->fmt.bytesperline != stride ||
        q->fmt.sizeimage < size) {
        av_log(ctx, AV_LOG_ERROR,
               "GE %s returned %ux%u fmt 0x%x stride %u size %u (wanted %ux%u fmt 0x%x)\n",
               name, q->fmt.width, q->fmt.height, q->fmt.pixelformat,
               q->fmt.bytesperline, q->fmt.sizeimage,
               requested.width, requested.height, requested.pixelformat);
        return AVERROR(EINVAL);
    }
    return 0;
}

static int map_buffer(int fd, GEQueue *q)
{
    struct v4l2_requestbuffers req = { .type = q->type, .memory = V4L2_MEMORY_MMAP, .count = 1 };
    struct v4l2_buffer buf = { .type = q->type, .memory = V4L2_MEMORY_MMAP };
    void *data;
    int ret;

    ret = ge_ioctl(fd, VIDIOC_REQBUFS, &req);
    if (ret < 0)
        return ret;
    if (!req.count)
        return AVERROR(ENOMEM);
    ret = ge_ioctl(fd, VIDIOC_QUERYBUF, &buf);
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

static int set_ctrl(int fd, uint32_t id, int value)
{
    struct v4l2_control ctrl = { .id = id, .value = value };

    return ge_ioctl(fd, VIDIOC_S_CTRL, &ctrl);
}

static int config_output(AVFilterLink *outlink)
{
    AVFilterContext *ctx = outlink->src;
    GEContext *s = ctx->priv;
    AVFilterLink *inlink = ctx->inputs[0];
    const struct GEFormat *in_fmt = ge_find_format(inlink->format);
    const struct GEFormat *out_fmt = ge_find_format(outlink->format);
    int rot90 = s->op != V4L2_MSO9385_GE_SOLID_FILL && (s->rotate == 90 || s->rotate == 270);
    int eff_x, eff_y, eff_w, eff_h;
    int dst_w, dst_h;
    struct v4l2_pix_format src_pix = { 0 }, dst_pix = { 0 };
    int ret;

    if (!in_fmt || !out_fmt)
        return AVERROR(EINVAL);

    if (s->op != V4L2_MSO9385_GE_COPY_OR_SCALE && (in_fmt->yuv || out_fmt->yuv)) {
        av_log(ctx, AV_LOG_ERROR, "GE fill and blend operations require RGB formats\n");
        return AVERROR(EINVAL);
    }
    if (s->op == V4L2_MSO9385_GE_ALPHA_BLEND && !in_fmt->has_alpha) {
        av_log(ctx, AV_LOG_ERROR, "GE blend requires an alpha-bearing input format (bgra/rgba)\n");
        return AVERROR(EINVAL);
    }

    eff_x = s->crop_x;
    eff_y = s->crop_y;
    eff_w = s->crop_w ? s->crop_w : inlink->w - eff_x;
    eff_h = s->crop_h ? s->crop_h : inlink->h - eff_y;
    if (eff_x < 0 || eff_y < 0 || eff_w <= 0 || eff_h <= 0 ||
        eff_x > inlink->w - eff_w || eff_y > inlink->h - eff_h ||
        (in_fmt->yuv && ((eff_x | eff_w) & 1))) {
        av_log(ctx, AV_LOG_ERROR, "Invalid GE crop %dx%d+%d+%d for %dx%d\n",
               eff_w, eff_h, eff_x, eff_y, inlink->w, inlink->h);
        return AVERROR(EINVAL);
    }
    s->eff_crop_x = eff_x;
    s->eff_crop_y = eff_y;
    s->eff_crop_w = eff_w;
    s->eff_crop_h = eff_h;

    s->out_w = s->width  ? s->width  : (rot90 ? eff_h : eff_w);
    s->out_h = s->height ? s->height : (rot90 ? eff_w : eff_h);
    if (inlink->w < (in_fmt->yuv ? 2 : 1) || inlink->w > GE_MAX_DIM ||
        inlink->h < 1 || inlink->h > GE_MAX_DIM || (in_fmt->yuv && (inlink->w & 1)) ||
        s->out_w < (out_fmt->yuv ? 2 : 1) || s->out_w > GE_MAX_DIM ||
        s->out_h < 1 || s->out_h > GE_MAX_DIM || (out_fmt->yuv && (s->out_w & 1))) {
        av_log(ctx, AV_LOG_ERROR, "Invalid GE dimensions %dx%d -> %dx%d\n",
               inlink->w, inlink->h, s->out_w, s->out_h);
        return AVERROR(EINVAL);
    }

    dst_w = rot90 ? s->out_h : s->out_w;
    dst_h = rot90 ? s->out_w : s->out_h;
    if (s->op != V4L2_MSO9385_GE_SOLID_FILL &&
        (eff_w > dst_w * GE_MAX_DOWNSCALE || eff_h > dst_h * GE_MAX_DOWNSCALE)) {
        av_log(ctx, AV_LOG_ERROR, "GE downscale ratio exceeds 32:1 (%dx%d -> %dx%d)\n",
               eff_w, eff_h, dst_w, dst_h);
        return AVERROR(EINVAL);
    }

    ret = find_device(ctx);
    if (ret < 0)
        return ret;
    s->fd = ret;

    src_pix.width = inlink->w;
    src_pix.height = inlink->h;
    src_pix.pixelformat = in_fmt->v4l2;
    src_pix.field = V4L2_FIELD_NONE;
    if (in_fmt->yuv) {
        src_pix.colorspace = V4L2_COLORSPACE_SMPTE170M;
        src_pix.ycbcr_enc = V4L2_YCBCR_ENC_601;
        src_pix.quantization = (inlink->color_range == AVCOL_RANGE_JPEG && out_fmt->yuv) ?
                               V4L2_QUANTIZATION_FULL_RANGE : V4L2_QUANTIZATION_LIM_RANGE;
    } else {
        src_pix.colorspace = V4L2_COLORSPACE_SRGB;
        src_pix.quantization = V4L2_QUANTIZATION_FULL_RANGE;
    }
    ret = set_format(ctx, &s->output, src_pix, in_fmt->bpp);
    if (ret < 0)
        goto fail;

    if (eff_x || eff_y || eff_w != inlink->w || eff_h != inlink->h) {
        struct v4l2_selection sel = {
            .type = V4L2_BUF_TYPE_VIDEO_OUTPUT,
            .target = V4L2_SEL_TGT_CROP,
            .r = { .left = eff_x, .top = eff_y, .width = eff_w, .height = eff_h },
        };
        ret = ge_ioctl(s->fd, VIDIOC_S_SELECTION, &sel);
        if (ret < 0) {
            av_log(ctx, AV_LOG_ERROR, "Cannot set GE crop: %s\n", av_err2str(ret));
            goto fail;
        }
    }

    dst_pix.width = s->out_w;
    dst_pix.height = s->out_h;
    dst_pix.pixelformat = out_fmt->v4l2;
    dst_pix.field = V4L2_FIELD_NONE;
    if (out_fmt->yuv) {
        if (in_fmt->yuv) {
            dst_pix.colorspace = s->output.fmt.colorspace;
            dst_pix.ycbcr_enc = s->output.fmt.ycbcr_enc;
            dst_pix.quantization = s->output.fmt.quantization;
            dst_pix.xfer_func = s->output.fmt.xfer_func;
        } else {
            dst_pix.colorspace = V4L2_COLORSPACE_SMPTE170M;
            dst_pix.ycbcr_enc = V4L2_YCBCR_ENC_601;
            dst_pix.quantization = V4L2_QUANTIZATION_LIM_RANGE;
        }
    } else {
        dst_pix.colorspace = V4L2_COLORSPACE_SRGB;
        dst_pix.quantization = V4L2_QUANTIZATION_FULL_RANGE;
    }
    ret = set_format(ctx, &s->capture, dst_pix, out_fmt->bpp);
    if (ret < 0)
        goto fail;

    ret = set_ctrl(s->fd, V4L2_CID_MSO9385_GE_OPERATION, s->op);
    if (ret >= 0)
        ret = set_ctrl(s->fd, V4L2_CID_BG_COLOR, s->bg_color);
    if (ret >= 0)
        ret = set_ctrl(s->fd, V4L2_CID_ROTATE, s->rotate);
    if (ret < 0) {
        av_log(ctx, AV_LOG_ERROR, "Cannot configure GE controls: %s\n", av_err2str(ret));
        goto fail;
    }

    ret = map_buffer(s->fd, &s->output);
    if (ret >= 0)
        ret = map_buffer(s->fd, &s->capture);
    if (ret < 0) {
        av_log(ctx, AV_LOG_ERROR, "Cannot map GE buffers: %s\n", av_err2str(ret));
        goto fail;
    }

    s->out_fmt = outlink->format;
    outlink->w = s->out_w;
    outlink->h = s->out_h;
    if (out_fmt->yuv) {
        outlink->colorspace = AVCOL_SPC_SMPTE170M;
        outlink->color_range = s->capture.fmt.quantization == V4L2_QUANTIZATION_FULL_RANGE ?
                               AVCOL_RANGE_JPEG : AVCOL_RANGE_MPEG;
    } else {
        outlink->colorspace = AVCOL_SPC_RGB;
        outlink->color_range = AVCOL_RANGE_JPEG;
    }
    if (inlink->sample_aspect_ratio.num > 0 && inlink->sample_aspect_ratio.den > 0) {
        if (rot90)
            av_reduce(&outlink->sample_aspect_ratio.num, &outlink->sample_aspect_ratio.den,
                      (int64_t)inlink->sample_aspect_ratio.den * eff_h * outlink->h,
                      (int64_t)inlink->sample_aspect_ratio.num * eff_w * outlink->w, INT_MAX);
        else
            av_reduce(&outlink->sample_aspect_ratio.num, &outlink->sample_aspect_ratio.den,
                      (int64_t)inlink->sample_aspect_ratio.num * eff_w * outlink->h,
                      (int64_t)inlink->sample_aspect_ratio.den * eff_h * outlink->w, INT_MAX);
    }
    outlink->time_base = inlink->time_base;
    ff_filter_link(outlink)->frame_rate = ff_filter_link(inlink)->frame_rate;
    return 0;

fail:
    close_device(s);
    return ret;
}

static int start_queue(int fd, GEQueue *q)
{
    int ret = ge_ioctl(fd, VIDIOC_STREAMON, &q->type);

    if (ret >= 0)
        q->streaming = 1;
    return ret;
}

static int dequeue(AVFilterContext *ctx, int fd, const GEQueue *q, struct v4l2_buffer *buf,
                   int64_t deadline)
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
        buf->bytesused < q->fmt.sizeimage) {
        av_log(ctx, AV_LOG_ERROR,
               "Invalid GE %s buffer: index %u flags 0x%x bytesused %u (expected %u)\n",
               V4L2_TYPE_IS_OUTPUT(q->type) ? "OUTPUT" : "CAPTURE",
               buf->index, buf->flags, buf->bytesused, q->fmt.sizeimage);
        return AVERROR(EIO);
    }
    return 0;
}

static int run_ge(AVFilterContext *ctx, const AVFrame *in, AVFrame *out)
{
    GEContext *s = ctx->priv;
    const GEQueue *src = &s->output, *dst = &s->capture;
    struct v4l2_buffer capture = { .type = dst->type, .memory = V4L2_MEMORY_MMAP };
    struct v4l2_buffer output = {
        .type = src->type, .memory = V4L2_MEMORY_MMAP,
        .field = V4L2_FIELD_NONE, .bytesused = src->fmt.sizeimage,
    };
    int64_t deadline;
    int ret;

    if (s->op != V4L2_MSO9385_GE_SOLID_FILL)
        av_image_copy_plane(src->data, src->fmt.bytesperline,
                            in->data[0], in->linesize[0],
                            src->fmt.bytesperline, src->fmt.height);

    ret = ge_ioctl(s->fd, VIDIOC_QBUF, &capture);
    if (ret >= 0)
        ret = ge_ioctl(s->fd, VIDIOC_QBUF, &output);
    if (ret < 0) {
        av_log(ctx, AV_LOG_ERROR, "Cannot queue GE buffers: %s\n", av_err2str(ret));
        return ret;
    }
    if (!s->output.streaming) {
        ret = start_queue(s->fd, &s->capture);
        if (ret >= 0)
            ret = start_queue(s->fd, &s->output);
        if (ret < 0) {
            av_log(ctx, AV_LOG_ERROR, "Cannot start GE queues: %s\n", av_err2str(ret));
            return ret;
        }
    }

    deadline = av_gettime_relative() + GE_TIMEOUT_US;
    ret = dequeue(ctx, s->fd, dst, &capture, deadline);
    if (ret >= 0)
        ret = dequeue(ctx, s->fd, src, &output, deadline);
    if (ret < 0) {
        av_log(ctx, AV_LOG_ERROR, "GE completion failed: %s\n", av_err2str(ret));
        return ret;
    }

    av_image_copy_plane(out->data[0], out->linesize[0],
                        dst->data, dst->fmt.bytesperline,
                        dst->fmt.bytesperline, dst->fmt.height);
    return 0;
}

static int filter_frame(AVFilterLink *inlink, AVFrame *in)
{
    AVFilterContext *ctx = inlink->dst;
    GEContext *s = ctx->priv;
    AVFilterLink *outlink = ctx->outputs[0];
    AVFrame *out = NULL;
    int ret;

    if (s->fd < 0) {
        ret = AVERROR(EIO);
        goto end;
    }

    out = ff_get_video_buffer(outlink, outlink->w, outlink->h);
    if (!out) {
        ret = AVERROR(ENOMEM);
        goto end;
    }
    ret = av_frame_copy_props(out, in);
    if (ret < 0)
        goto end;

    out->sample_aspect_ratio = outlink->sample_aspect_ratio;
    out->colorspace = outlink->colorspace;
    out->color_range = outlink->color_range;
    if (out->width != in->width || out->height != in->height || s->rotate ||
        s->op == V4L2_MSO9385_GE_SOLID_FILL ||
        s->eff_crop_x || s->eff_crop_y ||
        s->eff_crop_w != inlink->w || s->eff_crop_h != inlink->h)
        av_frame_side_data_remove_by_props(&out->side_data, &out->nb_side_data,
                                           AV_SIDE_DATA_PROP_SIZE_DEPENDENT);

    ret = run_ge(ctx, in, out);
    if (ret < 0)
        goto end;
    ret = ff_filter_frame(outlink, out);
    out = NULL;

end:
    if (ret < 0)
        close_device(s);
    av_frame_free(&out);
    av_frame_free(&in);
    return ret;
}

static av_cold int preinit(AVFilterContext *ctx)
{
    GEContext *s = ctx->priv;

    s->fd = -1;
    s->output.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    s->capture.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    return 0;
}

static av_cold int init(AVFilterContext *ctx)
{
    GEContext *s = ctx->priv;

    if (s->rotate != 0 && s->rotate != 90 && s->rotate != 180 && s->rotate != 270) {
        av_log(ctx, AV_LOG_ERROR, "GE rotate must be 0, 90, 180, or 270 (got %d)\n", s->rotate);
        return AVERROR(EINVAL);
    }
    if (s->format != AV_PIX_FMT_NONE && !ge_find_format(s->format)) {
        av_log(ctx, AV_LOG_ERROR, "Unsupported GE output pixel format\n");
        return AVERROR(EINVAL);
    }
    return 0;
}

static av_cold void uninit(AVFilterContext *ctx)
{
    close_device(ctx->priv);
}

#define OFFSET(x) offsetof(GEContext, x)
#define FLAGS (AV_OPT_FLAG_FILTERING_PARAM | AV_OPT_FLAG_VIDEO_PARAM)
static const AVOption mso9385ge_options[] = {
    { "w", "Output width (0 keeps input/crop width)", OFFSET(width), AV_OPT_TYPE_INT, { .i64 = 0 }, 0, GE_MAX_DIM, FLAGS },
    { "h", "Output height (0 keeps input/crop height)", OFFSET(height), AV_OPT_TYPE_INT, { .i64 = 0 }, 0, GE_MAX_DIM, FLAGS },
    { "format", "Output pixel format (rgb565le, bgra, bgr0, rgba, yuyv422; none keeps input)",
      OFFSET(format), AV_OPT_TYPE_PIXEL_FMT, { .i64 = AV_PIX_FMT_NONE }, AV_PIX_FMT_NONE, INT_MAX, FLAGS },
    { "rotate", "Rotation in degrees (0, 90, 180, 270)", OFFSET(rotate), AV_OPT_TYPE_INT, { .i64 = 0 }, 0, 270, FLAGS },
    { "crop_x", "Input crop left offset", OFFSET(crop_x), AV_OPT_TYPE_INT, { .i64 = 0 }, 0, GE_MAX_DIM, FLAGS },
    { "crop_y", "Input crop top offset", OFFSET(crop_y), AV_OPT_TYPE_INT, { .i64 = 0 }, 0, GE_MAX_DIM, FLAGS },
    { "crop_w", "Input crop width (0 uses remaining width)", OFFSET(crop_w), AV_OPT_TYPE_INT, { .i64 = 0 }, 0, GE_MAX_DIM, FLAGS },
    { "crop_h", "Input crop height (0 uses remaining height)", OFFSET(crop_h), AV_OPT_TYPE_INT, { .i64 = 0 }, 0, GE_MAX_DIM, FLAGS },
    { "op", "GE operation (blit, fill, blend)", OFFSET(op), AV_OPT_TYPE_INT, { .i64 = V4L2_MSO9385_GE_COPY_OR_SCALE },
      V4L2_MSO9385_GE_COPY_OR_SCALE, V4L2_MSO9385_GE_ALPHA_BLEND, FLAGS, .unit = "op" },
    { "blit",  "Copy or scale", 0, AV_OPT_TYPE_CONST, { .i64 = V4L2_MSO9385_GE_COPY_OR_SCALE }, 0, 0, FLAGS, .unit = "op" },
    { "fill",  "Solid fill with bg_color", 0, AV_OPT_TYPE_CONST, { .i64 = V4L2_MSO9385_GE_SOLID_FILL }, 0, 0, FLAGS, .unit = "op" },
    { "blend", "Alpha blend over bg_color", 0, AV_OPT_TYPE_CONST, { .i64 = V4L2_MSO9385_GE_ALPHA_BLEND }, 0, 0, FLAGS, .unit = "op" },
    { "bg_color", "Background fill/blend color (0x00BBGGRR)", OFFSET(bg_color), AV_OPT_TYPE_INT, { .i64 = 0 }, 0, 0xffffff, FLAGS },
    { "device", "V4L2 device path", OFFSET(device), AV_OPT_TYPE_STRING, { .str = NULL }, .flags = FLAGS },
    { NULL }
};

AVFILTER_DEFINE_CLASS(mso9385ge);

static const AVFilterPad inputs[] = {
    { .name = "default", .type = AVMEDIA_TYPE_VIDEO, .filter_frame = filter_frame },
};

static const AVFilterPad outputs[] = {
    { .name = "default", .type = AVMEDIA_TYPE_VIDEO, .config_props = config_output },
};

const FFFilter ff_vf_mso9385ge = {
    .p.name        = "mso9385ge",
    .p.description = NULL_IF_CONFIG_SMALL("2D blit, scale, crop, rotate, fill and convert using the MSO9385 GE."),
    .p.priv_class  = &mso9385ge_class,
    .priv_size     = sizeof(GEContext),
    .preinit       = preinit,
    .init          = init,
    .uninit        = uninit,
    FILTER_INPUTS(inputs),
    FILTER_OUTPUTS(outputs),
    FILTER_QUERY_FUNC2(query_formats),
};
