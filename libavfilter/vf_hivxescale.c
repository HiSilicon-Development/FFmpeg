/*
 * HiSilicon CV200/MV310/GK6323 VPSS DMA-BUF scaler/transformer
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

#define _GNU_SOURCE

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <strings.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <linux/histb-vpss.h>
#include <linux/videodev2.h>

#include "libavutil/common.h"
#include "libavutil/hwcontext.h"
#include "libavutil/hwcontext_v4l2request.h"
#include "libavutil/mem.h"
#include "libavutil/opt.h"
#include "libavutil/time.h"

#include "avfilter.h"
#include "filters.h"

#ifndef V4L2_PIX_FMT_NV15
#define V4L2_PIX_FMT_NV15 v4l2_fourcc('N', 'V', '1', '5')
#endif
#ifndef V4L2_PIX_FMT_P010
#define V4L2_PIX_FMT_P010 v4l2_fourcc('P', '0', '1', '0')
#endif

#define VPSS_MIN_DIM 64
#define VPSS_MAX_WIDTH 1920
#define VPSS_MAX_HEIGHT 1088
#define VPSS_OPT_MAX_WIDTH 4096
#define VPSS_OPT_MAX_HEIGHT 2304
#define VPSS_INPUT_PITCH_ALIGN 16
#define VPSS_UHD_INPUT_PITCH_ALIGN 64
#define VPSS_OUTPUT_PITCH_ALIGN 64
#define VPSS_ROTATE_ALIGN 16

typedef struct VPSSFormat {
    const char *name;
    const char *alias;
    uint32_t v4l2;
    uint32_t drm;
    enum AVPixelFormat sw_fmt;
    int nb_planes;
    int sp422;
    int packed;
    int nv15;
    int p010;
    int can_output;
    int can_capture;
} VPSSFormat;

static const VPSSFormat vpss_formats[] = {
    { "nv12",    NULL,     V4L2_PIX_FMT_NV12, MKTAG('N', 'V', '1', '2'), AV_PIX_FMT_NV12,    2, 0, 0, 0, 0, 1, 1 },
    { "nv21",    NULL,     V4L2_PIX_FMT_NV21, MKTAG('N', 'V', '2', '1'), AV_PIX_FMT_NV21,    2, 0, 0, 0, 0, 1, 1 },
    { "nv16",    NULL,     V4L2_PIX_FMT_NV16, MKTAG('N', 'V', '1', '6'), AV_PIX_FMT_NV16,    2, 1, 0, 0, 0, 1, 1 },
    { "nv61",    NULL,     V4L2_PIX_FMT_NV61, MKTAG('N', 'V', '6', '1'), AV_PIX_FMT_NV16,    2, 1, 0, 0, 0, 1, 1 },
    { "p010",    "p010le", V4L2_PIX_FMT_P010, MKTAG('P', '0', '1', '0'), AV_PIX_FMT_P010LE,  2, 0, 0, 0, 1, 0, 1 },
    { "nv15",    NULL,     V4L2_PIX_FMT_NV15, MKTAG('N', 'V', '1', '5'), AV_PIX_FMT_NV15,    2, 0, 0, 1, 0, 1, 1 },
    { "yuyv422", "yuyv",   V4L2_PIX_FMT_YUYV, MKTAG('Y', 'U', 'Y', 'V'), AV_PIX_FMT_YUYV422, 1, 0, 1, 0, 0, 1, 0 },
    { "yvyu422", "yvyu",   V4L2_PIX_FMT_YVYU, MKTAG('Y', 'V', 'Y', 'U'), AV_PIX_FMT_YVYU422, 1, 0, 1, 0, 0, 1, 0 },
    { "uyvy422", "uyvy",   V4L2_PIX_FMT_UYVY, MKTAG('U', 'Y', 'V', 'Y'), AV_PIX_FMT_UYVY422, 1, 0, 1, 0, 0, 1, 0 },
};

static const VPSSFormat *vpss_find_capture_format(const char *name)
{
    if (!name || !*name)
        return &vpss_formats[0];
    for (unsigned int i = 0; i < FF_ARRAY_ELEMS(vpss_formats); i++) {
        if (!vpss_formats[i].can_capture)
            continue;
        if (!strcasecmp(name, vpss_formats[i].name) ||
            (vpss_formats[i].alias && !strcasecmp(name, vpss_formats[i].alias)))
            return &vpss_formats[i];
    }
    return NULL;
}

static const VPSSFormat *vpss_find_input_drm_format(uint32_t drm_fmt)
{
    for (unsigned int i = 0; i < FF_ARRAY_ELEMS(vpss_formats); i++) {
        if (vpss_formats[i].can_output && vpss_formats[i].drm == drm_fmt)
            return &vpss_formats[i];
    }
    return NULL;
}

static unsigned int vpss_min_pitch(const VPSSFormat *fmt, unsigned int width)
{
    if (fmt->nv15)
        return ((width + 3) / 4) * 5;
    if (fmt->p010 || fmt->packed)
        return width * 2;
    return width;
}

static unsigned int vpss_pitch_align(const VPSSFormat *fmt, unsigned int width, int is_output)
{
    if (width > VPSS_MAX_WIDTH || fmt->nv15 || fmt->p010)
        return VPSS_UHD_INPUT_PITCH_ALIGN;
    return is_output ? VPSS_INPUT_PITCH_ALIGN : VPSS_OUTPUT_PITCH_ALIGN;
}

static unsigned int vpss_image_size(const VPSSFormat *fmt, unsigned int pitch, unsigned int height)
{
    if (fmt->packed)
        return pitch * height;
    if (fmt->sp422)
        return pitch * height * 2;
    return pitch * (height + height / 2);
}

typedef struct VPSSSurface {
    AVV4L2RequestFrameDescriptor desc;
    unsigned int index;
} VPSSSurface;

typedef struct VPSSPool {
    unsigned int count, next;
    VPSSSurface surfaces[];
} VPSSPool;

typedef struct HiVXEScaleContext {
    const AVClass *class;
    char *device;
    char discovered_device[32];
    int width, height;
    int tnr;
    int rotate;
    int hflip, vflip;
    int crop_x, crop_y, crop_w, crop_h;
    char *format_str;
    int buffers, timeout_ms;

    const VPSSFormat *out_fmt;
    const VPSSFormat *in_fmt;
    int eff_crop_x, eff_crop_y, eff_crop_w, eff_crop_h;

    int fd;
    int capture_streaming, output_streaming;
    unsigned int input_pitch;
    unsigned int input_height;
    unsigned int output_size;
} HiVXEScaleContext;

static int vpss_ioctl(int fd, unsigned long request, void *arg)
{
    int ret;

    do {
        ret = ioctl(fd, request, arg);
    } while (ret < 0 && errno == EINTR);
    return ret < 0 ? AVERROR(errno) : 0;
}

static int check_node(int fd);

static const char *active_device(const HiVXEScaleContext *s)
{
    return (s->device && *s->device) ? s->device : s->discovered_device;
}

static int open_node(AVFilterContext *ctx)
{
    HiVXEScaleContext *s = ctx->priv;
    const char *path = active_device(s);
    int fd, ret;

    if (path && *path) {
        fd = open(path, O_RDWR | O_NONBLOCK | O_CLOEXEC);
        if (fd >= 0)
            return fd;
        ret = AVERROR(errno);
        av_log(ctx, AV_LOG_ERROR, "Cannot open %s: %s\n", path, av_err2str(ret));
        return ret;
    }

    for (unsigned int i = 0; i < 32; i++) {
        char candidate[32];

        snprintf(candidate, sizeof(candidate), "/dev/video%u", i);
        fd = open(candidate, O_RDWR | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0)
            continue;
        if (check_node(fd) == 0) {
            snprintf(s->discovered_device, sizeof(s->discovered_device), "%s", candidate);
            av_log(ctx, AV_LOG_VERBOSE, "Auto-discovered histb-vpss at %s\n", candidate);
            return fd;
        }
        close(fd);
    }

    av_log(ctx, AV_LOG_ERROR, "Cannot find a supported histb-vpss video node\n");
    return AVERROR(ENODEV);
}

static int check_node(int fd)
{
    struct v4l2_capability cap = { 0 };
    struct v4l2_fmtdesc fmt = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .index = 1 };
    unsigned int caps;
    const unsigned int required = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
    int ret = vpss_ioctl(fd, VIDIOC_QUERYCAP, &cap);

    if (ret < 0)
        return ret;
    caps = cap.capabilities & V4L2_CAP_DEVICE_CAPS ? cap.device_caps : cap.capabilities;
    if (strncmp((const char *)cap.driver, "histb-vpss", sizeof(cap.driver)) ||
        (caps & required) != required)
        return AVERROR(ENODEV);

    /* CV200, MV310, and GK6323 M2M VPSS nodes all enumerate NV21 on CAPTURE. */
    ret = vpss_ioctl(fd, VIDIOC_ENUM_FMT, &fmt);
    if (ret < 0)
        return ret;
    return fmt.pixelformat == V4L2_PIX_FMT_NV21 ? 0 : AVERROR(ENODEV);
}

static int set_ctrl(int fd, uint32_t id, int value)
{
    struct v4l2_control ctrl = { .id = id, .value = value };

    return vpss_ioctl(fd, VIDIOC_S_CTRL, &ctrl);
}

static int set_format(int fd, enum v4l2_buf_type type, const VPSSFormat *vfmt,
                      unsigned int width, unsigned int height, unsigned int pitch)
{
    struct v4l2_format fmt = {
        .type = type,
        .fmt.pix = {
            .width = width, .height = height,
            .pixelformat = vfmt->v4l2, .field = V4L2_FIELD_NONE,
            .bytesperline = pitch,
        },
    };
    const struct v4l2_pix_format *pix = &fmt.fmt.pix;
    int ret = vpss_ioctl(fd, VIDIOC_S_FMT, &fmt);

    if (ret < 0)
        return ret;
    if (pix->pixelformat != vfmt->v4l2 || pix->field != V4L2_FIELD_NONE ||
        pix->width != width || pix->height != height || pix->bytesperline != pitch ||
        pix->sizeimage != vpss_image_size(vfmt, pitch, height))
        return AVERROR(EINVAL);
    return 0;
}

static int request_buffers(int fd, enum v4l2_buf_type type,
                           enum v4l2_memory memory, unsigned int count)
{
    struct v4l2_requestbuffers req = { .count = count, .type = type, .memory = memory };
    int ret = vpss_ioctl(fd, VIDIOC_REQBUFS, &req);

    if (ret < 0)
        return ret;
    return req.count < count ? AVERROR(ENOMEM) : 0;
}

static void free_surface(void *opaque, uint8_t *data)
{
    VPSSSurface *surface = (VPSSSurface *)data;

    close(surface->desc.drm.objects[0].fd);
}

static void free_pool(void *opaque)
{
    VPSSPool *pool = opaque;

    /* The AVBufferPool has already destroyed all issued entries. */
    for (unsigned int i = pool->next; i < pool->count; i++)
        close(pool->surfaces[i].desc.drm.objects[0].fd);
    av_free(pool);
}

static AVBufferRef *alloc_surface(void *opaque, size_t size)
{
    VPSSPool *pool = opaque;
    VPSSSurface *surface;
    AVBufferRef *ref;

    /* The AVBufferPool lock serializes calls to this allocator. */
    if (pool->next == pool->count)
        return NULL;
    surface = &pool->surfaces[pool->next];
    ref = av_buffer_create((uint8_t *)surface, size, free_surface, NULL, 0);
    if (ref)
        pool->next++;
    return ref;
}

static void free_frames(AVHWFramesContext *frames)
{
    av_buffer_pool_uninit(&frames->pool);
}

static int export_surface(VPSSSurface *surface, int fd, unsigned int index,
                          const VPSSFormat *vfmt, unsigned int pitch, unsigned int height)
{
    struct v4l2_exportbuffer exp = {
        .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .index = index,
        .flags = O_RDWR | O_CLOEXEC,
    };
    AVDRMFrameDescriptor *drm = &surface->desc.drm;
    off_t size;
    int ret = vpss_ioctl(fd, VIDIOC_EXPBUF, &exp);

    if (ret < 0)
        return ret;

    /* The exporter can round up the DMA-BUF extent beyond sizeimage. */
    size = lseek(exp.fd, 0, SEEK_END);
    if (size < 0 || size < vpss_image_size(vfmt, pitch, height) || (uint64_t)size > UINT32_MAX) {
        ret = size < 0 ? AVERROR(errno) : AVERROR(EINVAL);
        close(exp.fd);
        return ret;
    }
    surface->index = index;
    drm->nb_objects = 1;
    drm->objects[0] = (AVDRMObjectDescriptor) {
        .fd = exp.fd, .size = size, .format_modifier = 0, /* DRM_FORMAT_MOD_LINEAR */
    };
    drm->nb_layers = 1;
    drm->layers[0] = (AVDRMLayerDescriptor) {
        .format = vfmt->drm, .nb_planes = vfmt->nb_planes,
        .planes = {
            { .object_index = 0, .offset = 0, .pitch = pitch },
            { .object_index = 0, .offset = pitch * height, .pitch = pitch },
        },
    };
    return 0;
}

static int init_frames(AVFilterLink *outlink, unsigned int pitch)
{
    AVFilterContext *ctx = outlink->src;
    HiVXEScaleContext *s = ctx->priv;
    FilterLink *outl = ff_filter_link(outlink);
    AVBufferRef *device = NULL, *frames = NULL;
    AVHWFramesContext *hwframes;
    AVV4L2RequestFramesContext *request;
    VPSSPool *pool = NULL;
    struct stat processing, allocator;
    int ret, fd;

    /* Match the board probe: a second file handle allocates CAPTURE MMAP
     * buffers for EXPBUF; both queues on the processing handle import DMA-BUFs.
     * No userspace mapping is needed. */
    fd = open_node(ctx);
    if (fd < 0)
        return fd;
    if (fstat(s->fd, &processing) < 0 || fstat(fd, &allocator) < 0) {
        ret = AVERROR(errno);
        goto end;
    }
    if (!S_ISCHR(allocator.st_mode) || allocator.st_rdev != processing.st_rdev) {
        ret = AVERROR(ENODEV);
        goto end;
    }
    if (s->rotate == 90 || s->rotate == 270) {
        ret = set_ctrl(fd, V4L2_CID_ROTATE, s->rotate);
        if (ret < 0)
            goto end;
    }
    ret = set_format(fd, V4L2_BUF_TYPE_VIDEO_CAPTURE, s->out_fmt, outlink->w, outlink->h, pitch);
    if (ret < 0)
        goto end;
    ret = request_buffers(fd, V4L2_BUF_TYPE_VIDEO_CAPTURE, V4L2_MEMORY_MMAP, s->buffers);
    if (ret < 0)
        goto end;

    pool = av_mallocz(sizeof(*pool) + s->buffers * sizeof(*pool->surfaces));
    if (!pool) {
        ret = AVERROR(ENOMEM);
        goto end;
    }
    while (pool->count < (unsigned int)s->buffers) {
        ret = export_surface(&pool->surfaces[pool->count], fd, pool->count,
                             s->out_fmt, pitch, outlink->h);
        if (ret < 0)
            goto end;
        pool->count++;
    }

    /* The V4L2REQUEST frames ABI carries the exact pitch into VENC's S_FMT.
     * No media request is created: CAPTURE DQBUF completes each output. */
    ret = av_hwdevice_ctx_create(&device, AV_HWDEVICE_TYPE_V4L2REQUEST, NULL, NULL, 0);
    if (ret < 0)
        goto end;
    frames = av_hwframe_ctx_alloc(device);
    if (!frames) {
        ret = AVERROR(ENOMEM);
        goto end;
    }
    hwframes = (AVHWFramesContext *)frames->data;
    hwframes->format = AV_PIX_FMT_DRM_PRIME;
    hwframes->sw_format = s->out_fmt->sw_fmt;
    hwframes->width = outlink->w;
    hwframes->height = outlink->h;
    request = hwframes->hwctx;
    request->bytesperline = pitch;
    request->frame_rate = outl->frame_rate;
    request->coded_width = outlink->w;
    request->coded_height = outlink->h;
    hwframes->pool = av_buffer_pool_init2(sizeof(VPSSSurface), pool, alloc_surface, free_pool);
    if (!hwframes->pool) {
        ret = AVERROR(ENOMEM);
        goto end;
    }
    hwframes->free = free_frames;
    pool = NULL;
    ret = av_hwframe_ctx_init(frames);
    if (ret < 0)
        goto end;
    outl->hw_frames_ctx = frames;
    frames = NULL;

end:
    /* Exported descriptors retain vb2 storage after the allocator closes. */
    close(fd);
    av_buffer_unref(&frames);
    av_buffer_unref(&device);
    if (pool)
        free_pool(pool);
    return ret;
}

static void stop_device(AVFilterContext *ctx)
{
    HiVXEScaleContext *s = ctx->priv;
    enum v4l2_buf_type output = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    enum v4l2_buf_type capture = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    int ret;

    if (s->fd < 0)
        return;
    if (s->output_streaming) {
        ret = vpss_ioctl(s->fd, VIDIOC_STREAMOFF, &output);
        if (ret < 0)
            av_log(ctx, AV_LOG_WARNING, "VPSS OUTPUT STREAMOFF: %s\n", av_err2str(ret));
    }
    if (s->capture_streaming) {
        ret = vpss_ioctl(s->fd, VIDIOC_STREAMOFF, &capture);
        if (ret < 0)
            av_log(ctx, AV_LOG_WARNING, "VPSS CAPTURE STREAMOFF: %s\n", av_err2str(ret));
    }
    /* Close cancels/tears down the private queues even if STREAMOFF failed. */
    close(s->fd);
    s->fd = -1;
    s->output_streaming = s->capture_streaming = 0;
}

static av_cold int preinit(AVFilterContext *ctx)
{
    HiVXEScaleContext *s = ctx->priv;

    s->fd = -1;
    return 0;
}

static av_cold int init(AVFilterContext *ctx)
{
    HiVXEScaleContext *s = ctx->priv;

    if (s->rotate != 0 && s->rotate != 90 && s->rotate != 180 && s->rotate != 270) {
        av_log(ctx, AV_LOG_ERROR, "Unsupported rotate angle %d (must be 0, 90, 180, or 270)\n",
               s->rotate);
        return AVERROR(EINVAL);
    }
    s->out_fmt = vpss_find_capture_format(s->format_str);
    if (!s->out_fmt) {
        av_log(ctx, AV_LOG_ERROR,
               "Unsupported histb-vpss output format '%s' (supported: nv12, nv21, nv16, nv61, p010, nv15)\n",
               s->format_str ? s->format_str : "");
        return AVERROR(EINVAL);
    }
    return 0;
}

static av_cold void uninit(AVFilterContext *ctx)
{
    stop_device(ctx);
}

static int valid_hd_dimensions(int w, int h)
{
    return w >= VPSS_MIN_DIM && w <= VPSS_MAX_WIDTH && !(w & 3) &&
           h >= VPSS_MIN_DIM && h <= VPSS_MAX_HEIGHT && !(h & 1);
}

static int valid_dimensions(int w, int h, int max_w, int max_h, int w_align, int h_align)
{
    return w >= VPSS_MIN_DIM && w <= max_w && !(w % w_align) &&
           h >= VPSS_MIN_DIM && h <= max_h && !(h % h_align);
}

static AVRational scale_sar(AVRational sar, int src_w, int src_h,
                            int dst_w, int dst_h, int rot90)
{
    if (sar.num > 0 && sar.den > 0) {
        if (rot90)
            return av_mul_q((AVRational) { sar.den, sar.num },
                            (AVRational) { src_h * dst_h, src_w * dst_w });
        return av_mul_q(sar, (AVRational) { src_w * dst_h, src_h * dst_w });
    }
    return sar;
}

static int config_output(AVFilterLink *outlink)
{
    AVFilterContext *ctx = outlink->src;
    HiVXEScaleContext *s = ctx->priv;
    const AVFilterLink *inlink = ctx->inputs[0];
    int rot90 = s->rotate == 90 || s->rotate == 270;
    int eff_x, eff_y, eff_w, eff_h;
    int out_max_w, out_max_h, out_w_align, out_h_align;
    unsigned int pitch;
    int ret;

    eff_x = s->crop_x;
    eff_y = s->crop_y;
    eff_w = s->crop_w ? s->crop_w : inlink->w - eff_x;
    eff_h = s->crop_h ? s->crop_h : inlink->h - eff_y;
    if (eff_x < 0 || eff_y < 0 || eff_w < VPSS_MIN_DIM || eff_h < VPSS_MIN_DIM ||
        eff_x > inlink->w - eff_w || eff_y > inlink->h - eff_h ||
        (eff_x & 3) || (eff_w & 3) || (eff_y & 1) || (eff_h & 1)) {
        av_log(ctx, AV_LOG_ERROR,
               "Unsupported histb-vpss crop %dx%d+%d+%d for input %dx%d\n",
               eff_w, eff_h, eff_x, eff_y, inlink->w, inlink->h);
        return AVERROR(EINVAL);
    }
    s->eff_crop_x = eff_x;
    s->eff_crop_y = eff_y;
    s->eff_crop_w = eff_w;
    s->eff_crop_h = eff_h;

    if (rot90) {
        outlink->w = s->width  ? s->width  : eff_h;
        outlink->h = s->height ? s->height : eff_w;
        out_max_w = VPSS_MAX_HEIGHT;
        out_max_h = VPSS_MAX_WIDTH;
        out_w_align = VPSS_ROTATE_ALIGN;
        out_h_align = VPSS_ROTATE_ALIGN;
        if (s->hflip || s->vflip || s->tnr ||
            eff_x || eff_y || eff_w != inlink->w || eff_h != inlink->h ||
            !valid_dimensions(inlink->w, inlink->h, VPSS_MAX_WIDTH, VPSS_MAX_HEIGHT,
                              VPSS_ROTATE_ALIGN, VPSS_ROTATE_ALIGN) ||
            outlink->w != inlink->h || outlink->h != inlink->w) {
            av_log(ctx, AV_LOG_ERROR,
                   "histb-vpss 90/270 rotation requires uncropped HD 16-aligned input, no flip/TNR, and swapped output %dx%d\n",
                   inlink->h, inlink->w);
            return AVERROR(EINVAL);
        }
    } else {
        outlink->w = s->width  ? s->width  : eff_w;
        outlink->h = s->height ? s->height : eff_h;
        out_max_w = VPSS_OPT_MAX_WIDTH;
        out_max_h = VPSS_OPT_MAX_HEIGHT;
        out_w_align = 4;
        out_h_align = (s->out_fmt->sp422 || s->out_fmt->nv15 || s->out_fmt->p010 ||
                       outlink->w > VPSS_MAX_WIDTH) ? 4 : 2;
        if (!valid_dimensions(inlink->w, inlink->h, VPSS_OPT_MAX_WIDTH, VPSS_OPT_MAX_HEIGHT, 4, 2) ||
            !valid_dimensions(outlink->w, outlink->h, out_max_w, out_max_h, out_w_align, out_h_align) ||
            eff_w >= 16 * outlink->w || eff_h >= 16 * outlink->h) {
            av_log(ctx, AV_LOG_ERROR, "Unsupported histb-vpss geometry %dx%d (crop %dx%d) -> %dx%d\n",
                   inlink->w, inlink->h, eff_w, eff_h, outlink->w, outlink->h);
            return AVERROR(EINVAL);
        }
    }
    if (s->tnr && !valid_hd_dimensions(inlink->w, inlink->h)) {
        av_log(ctx, AV_LOG_ERROR, "CV200 VPSS TNR requires HD linear input\n");
        return AVERROR(EINVAL);
    }
    outlink->time_base = inlink->time_base;
    outlink->sample_aspect_ratio = scale_sar(inlink->sample_aspect_ratio,
                                             eff_w, eff_h, outlink->w, outlink->h, rot90);
    ff_filter_link(outlink)->frame_rate = ff_filter_link(ctx->inputs[0])->frame_rate;
    if (inlink->w != outlink->w || inlink->h != outlink->h || rot90 || s->hflip || s->vflip ||
        s->rotate || eff_x || eff_y || eff_w != inlink->w || eff_h != inlink->h)
        av_frame_side_data_remove_by_props(&outlink->side_data, &outlink->nb_side_data,
                                           AV_SIDE_DATA_PROP_SIZE_DEPENDENT);

    ret = open_node(ctx);
    if (ret < 0)
        return ret;
    s->fd = ret;
    ret = check_node(s->fd);
    if (ret < 0) {
        av_log(ctx, AV_LOG_ERROR, "%s is not a supported histb-vpss M2M node: %s\n",
               active_device(s), av_err2str(ret));
        goto fail;
    }
    if (s->tnr) {
        ret = set_ctrl(s->fd, V4L2_CID_HISTB_VPSS_TNR, 1);
        if (ret < 0) {
            av_log(ctx, AV_LOG_ERROR, "Cannot enable CV200 VPSS TNR: %s\n", av_err2str(ret));
            goto fail;
        }
    }
    if (s->rotate) {
        ret = set_ctrl(s->fd, V4L2_CID_ROTATE, s->rotate);
        if (ret < 0) {
            av_log(ctx, AV_LOG_ERROR, "Cannot set VPSS rotate=%d: %s\n", s->rotate, av_err2str(ret));
            goto fail;
        }
    }
    if (s->hflip) {
        ret = set_ctrl(s->fd, V4L2_CID_HFLIP, 1);
        if (ret < 0) {
            av_log(ctx, AV_LOG_ERROR, "Cannot enable VPSS hflip: %s\n", av_err2str(ret));
            goto fail;
        }
    }
    if (s->vflip) {
        ret = set_ctrl(s->fd, V4L2_CID_VFLIP, 1);
        if (ret < 0) {
            av_log(ctx, AV_LOG_ERROR, "Cannot enable VPSS vflip: %s\n", av_err2str(ret));
            goto fail;
        }
    }

    pitch = FFALIGN(vpss_min_pitch(s->out_fmt, outlink->w),
                    vpss_pitch_align(s->out_fmt, outlink->w, 0));
    ret = set_format(s->fd, V4L2_BUF_TYPE_VIDEO_CAPTURE, s->out_fmt, outlink->w, outlink->h, pitch);
    if (ret < 0)
        goto fail;
    ret = request_buffers(s->fd, V4L2_BUF_TYPE_VIDEO_CAPTURE, V4L2_MEMORY_DMABUF, s->buffers);
    if (ret < 0)
        goto fail;
    ret = init_frames(outlink, pitch);
    if (ret < 0)
        goto fail;
    s->output_size = vpss_image_size(s->out_fmt, pitch, outlink->h);
    return 0;

fail:
    av_log(ctx, AV_LOG_ERROR, "Cannot configure VPSS CAPTURE on %s: %s\n",
           active_device(s), av_err2str(ret));
    stop_device(ctx);
    return ret;
}

static int source_layout(const AVFilterLink *inlink, const AVFrame *frame,
                         const VPSSFormat **in_fmt_out,
                         const AVDRMObjectDescriptor **object, unsigned int *pitch,
                         unsigned int *coded_height,
                         const AVV4L2RequestFrameDescriptor **request)
{
    const AVDRMFrameDescriptor *drm;
    const AVDRMLayerDescriptor *layer;
    const AVBufferRef *storage;
    const VPSSFormat *vfmt;
    ptrdiff_t stride;
    uintptr_t offset;
    unsigned int max_h = inlink->w > VPSS_MAX_WIDTH ? VPSS_OPT_MAX_HEIGHT : VPSS_MAX_HEIGHT;
    unsigned int ch, min_pitch, pitch_align;
    int from_request = 0;

    if (frame->format != AV_PIX_FMT_DRM_PRIME || !frame->data[0] ||
        frame->width != inlink->w || frame->height != inlink->h ||
        (frame->flags & AV_FRAME_FLAG_INTERLACED) ||
        frame->crop_left || frame->crop_right || frame->crop_top || frame->crop_bottom)
        return AVERROR(EINVAL);

    if (frame->hw_frames_ctx) {
        const AVHWFramesContext *frames = (const AVHWFramesContext *)frame->hw_frames_ctx->data;

        from_request = frames->device_ctx && frames->device_ctx->type == AV_HWDEVICE_TYPE_V4L2REQUEST;
    }
    storage = av_frame_get_plane_buffer(frame, 0);
    if (!storage)
        return AVERROR(EINVAL);
    offset = (uintptr_t)frame->data[0] - (uintptr_t)storage->data;
    if (offset >= storage->size || storage->size - offset <
        (from_request ? sizeof(**request) : sizeof(*drm)))
        return AVERROR(EINVAL);

    drm = (const AVDRMFrameDescriptor *)frame->data[0];
    if (drm->nb_objects != 1 || drm->nb_layers != 1)
        return AVERROR(EINVAL);
    layer = &drm->layers[0];
    *object = &drm->objects[0];
    vfmt = vpss_find_input_drm_format(layer->format);
    if (!vfmt || layer->nb_planes != vfmt->nb_planes ||
        (*object)->fd < 0 || (*object)->format_modifier)
        return AVERROR(EINVAL);

    stride = layer->planes[0].pitch;
    min_pitch = vpss_min_pitch(vfmt, frame->width);
    pitch_align = vpss_pitch_align(vfmt, inlink->w, 1);
    if (stride < min_pitch || stride > UINT16_MAX || stride % pitch_align ||
        layer->planes[0].object_index != 0 || layer->planes[0].offset != 0)
        return AVERROR(EINVAL);

    if (vfmt->nb_planes == 2) {
        if (layer->planes[1].pitch != stride || layer->planes[1].object_index != 0 ||
            layer->planes[1].offset <= 0 || layer->planes[1].offset % stride)
            return AVERROR(EINVAL);
        ch = layer->planes[1].offset / stride;
    } else {
        ch = frame->height;
    }
    if (vfmt->nv15 || vfmt->sp422)
        max_h = VPSS_OPT_MAX_HEIGHT;
    if (ch < frame->height || (ch & 1) || ch > max_h ||
        (*object)->size < vpss_image_size(vfmt, stride, ch) || (*object)->size > UINT32_MAX)
        return AVERROR(EINVAL);

    *in_fmt_out = vfmt;
    *pitch = stride;
    *coded_height = ch;
    *request = from_request ? (const AVV4L2RequestFrameDescriptor *)frame->data[0] : NULL;
    return 0;
}

static int start_device(HiVXEScaleContext *s, const AVFilterLink *inlink,
                        const VPSSFormat *in_fmt,
                        unsigned int pitch, unsigned int coded_height)
{
    enum v4l2_buf_type output = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    enum v4l2_buf_type capture = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    int need_crop = s->eff_crop_x != 0 || s->eff_crop_y != 0 ||
                    s->eff_crop_w != inlink->w || s->eff_crop_h != coded_height;
    int ret;

    /* A generic DRM link need not advertise the pitch or coded height. Latch
     * the actual descriptor's layout once, then require it on every frame. */
    ret = set_format(s->fd, output, in_fmt, inlink->w, coded_height, pitch);
    if (ret < 0)
        return ret;
    if (need_crop) {
        struct v4l2_selection sel = {
            .type = output,
            .target = V4L2_SEL_TGT_CROP,
            .r = {
                .left = s->eff_crop_x, .top = s->eff_crop_y,
                .width = s->eff_crop_w, .height = s->eff_crop_h,
            },
        };
        ret = vpss_ioctl(s->fd, VIDIOC_S_SELECTION, &sel);
        if (ret < 0)
            return ret;
    }
    ret = request_buffers(s->fd, output, V4L2_MEMORY_DMABUF, 1);
    if (ret < 0)
        return ret;
    ret = vpss_ioctl(s->fd, VIDIOC_STREAMON, &capture);
    if (ret < 0)
        return ret;
    s->capture_streaming = 1;
    ret = vpss_ioctl(s->fd, VIDIOC_STREAMON, &output);
    if (ret < 0)
        return ret;
    s->output_streaming = 1;
    s->in_fmt = in_fmt;
    s->input_pitch = pitch;
    s->input_height = coded_height;
    return 0;
}

static int wait_ready(int fd, short events, int64_t deadline)
{
    struct pollfd pfd = { .fd = fd, .events = events };

    for (;;) {
        const int64_t left = deadline - av_gettime_relative();
        int ret;

        if (left <= 0)
            return AVERROR(ETIMEDOUT);
        ret = poll(&pfd, 1, (left + 999) / 1000);
        if (ret < 0 && errno == EINTR)
            continue;
        if (ret < 0)
            return AVERROR(errno);
        if (!ret)
            return AVERROR(ETIMEDOUT);
        if (pfd.revents & POLLNVAL)
            return AVERROR(EBADF);
        if (pfd.revents & (POLLERR | POLLHUP))
            return AVERROR(EIO);
        if (pfd.revents & events)
            return pfd.revents & events;
    }
}

static int dequeue(int fd, const struct v4l2_buffer *queued, unsigned int bytesused)
{
    struct v4l2_buffer buf = { .type = queued->type, .memory = queued->memory };
    int ret = vpss_ioctl(fd, VIDIOC_DQBUF, &buf);

    if (ret < 0)
        return ret;
    if (buf.index != queued->index || buf.m.fd != queued->m.fd ||
        (buf.flags & V4L2_BUF_FLAG_ERROR) || buf.field != V4L2_FIELD_NONE ||
        buf.bytesused != bytesused)
        return AVERROR(EIO);
    return 0;
}

static int run_job(HiVXEScaleContext *s, const AVDRMObjectDescriptor *src,
                   unsigned int input_size, const VPSSSurface *dst, int64_t deadline)
{
    const AVDRMObjectDescriptor *object = &dst->desc.drm.objects[0];
    struct v4l2_buffer output = {
        .type = V4L2_BUF_TYPE_VIDEO_OUTPUT, .memory = V4L2_MEMORY_DMABUF,
        .m.fd = src->fd, .length = src->size,
        .field = V4L2_FIELD_NONE, .bytesused = input_size,
    };
    struct v4l2_buffer capture = {
        .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_DMABUF,
        .index = dst->index, .m.fd = object->fd, .length = object->size,
    };
    short pending = POLLIN | POLLOUT;
    int ret;

    ret = vpss_ioctl(s->fd, VIDIOC_QBUF, &capture);
    if (ret < 0)
        return ret;
    ret = vpss_ioctl(s->fd, VIDIOC_QBUF, &output);
    if (ret < 0)
        return ret;

    while (pending) {
        int ready = wait_ready(s->fd, pending, deadline);

        if (ready < 0)
            return ready;
        if (ready & POLLIN) {
            ret = dequeue(s->fd, &capture, s->output_size);
            if (ret < 0 && ret != AVERROR(EAGAIN))
                return ret;
            if (ret == 0)
                pending &= ~POLLIN;
        }
        if (ready & POLLOUT) {
            ret = dequeue(s->fd, &output, input_size);
            if (ret < 0 && ret != AVERROR(EAGAIN))
                return ret;
            if (ret == 0)
                pending &= ~POLLOUT;
        }
    }
    return 0;
}

static int filter_frame(AVFilterLink *inlink, AVFrame *input)
{
    AVFilterContext *ctx = inlink->dst;
    HiVXEScaleContext *s = ctx->priv;
    AVFilterLink *outlink = ctx->outputs[0];
    const AVV4L2RequestFrameDescriptor *request;
    const AVDRMObjectDescriptor *src;
    const VPSSFormat *in_fmt = NULL;
    const VPSSSurface *dst;
    AVFrame *output = NULL;
    unsigned int pitch, coded_height = 0;
    int rot90 = s->rotate == 90 || s->rotate == 270;
    int64_t deadline;
    int ret = AVERROR(EIO);

    if (s->fd < 0)
        goto fail;
    ret = source_layout(inlink, input, &in_fmt, &src, &pitch, &coded_height, &request);
    if (ret < 0 || (s->input_pitch &&
        (s->in_fmt != in_fmt || s->input_pitch != pitch || s->input_height != coded_height))) {
        const AVDRMFrameDescriptor *d = (input->format == AV_PIX_FMT_DRM_PRIME && input->data[0]) ?
                                        (const AVDRMFrameDescriptor *)input->data[0] : NULL;
        av_log(ctx, AV_LOG_ERROR,
               "VPSS rejected input: fmt=%d %dx%d (link %dx%d) flags=0x%x crop=%zu/%zu/%zu/%zu "
               "nb_obj=%d nb_lay=%d nb_pl=%d drm_fmt=0x%x mod=0x%"PRIx64" "
               "p0=%td/%td p1=%td/%td obj_size=%zu latched_pitch=%u\n",
               input->format, input->width, input->height, inlink->w, inlink->h,
               input->flags, input->crop_left, input->crop_right, input->crop_top, input->crop_bottom,
               d ? d->nb_objects : -1, d ? d->nb_layers : -1,
               d && d->nb_layers > 0 ? d->layers[0].nb_planes : -1,
               d && d->nb_layers > 0 ? d->layers[0].format : 0,
               d && d->nb_objects > 0 ? d->objects[0].format_modifier : 0,
               d && d->nb_layers > 0 ? d->layers[0].planes[0].pitch : -1,
               d && d->nb_layers > 0 ? d->layers[0].planes[0].offset : -1,
               d && d->nb_layers > 0 && d->layers[0].nb_planes > 1 ? d->layers[0].planes[1].pitch : -1,
               d && d->nb_layers > 0 && d->layers[0].nb_planes > 1 ? d->layers[0].planes[1].offset : -1,
               d && d->nb_objects > 0 ? d->objects[0].size : 0,
               s->input_pitch);
        ret = AVERROR(EINVAL);
        goto fail;
    }
    if (request && request->wait) {
        ret = request->wait(request->wait_opaque);
        if (ret < 0) {
            av_log(ctx, AV_LOG_ERROR, "VPSS source completion: %s\n", av_err2str(ret));
            goto fail;
        }
    }

    if (!s->input_pitch) {
        ret = start_device(s, inlink, in_fmt, pitch, coded_height);
        if (ret < 0) {
            av_log(ctx, AV_LOG_ERROR,
                   "Cannot start VPSS with input %s pitch %u height %u: %s\n",
                   in_fmt->name, pitch, coded_height, av_err2str(ret));
            goto fail_device;
        }
    }
    output = av_frame_alloc();
    if (!output) {
        ret = AVERROR(ENOMEM);
        goto fail;
    }
    ret = av_hwframe_get_buffer(ff_filter_link(outlink)->hw_frames_ctx, output, 0);
    if (ret < 0) {
        av_log(ctx, AV_LOG_ERROR,
               "Cannot acquire a VPSS CAPTURE surface (%d buffers; increase buffers if downstream retains them): %s\n",
               s->buffers, av_err2str(ret));
        goto fail;
    }
    ret = av_frame_copy_props(output, input);
    if (ret < 0)
        goto fail;
    output->sample_aspect_ratio = scale_sar(input->sample_aspect_ratio,
                                            s->eff_crop_w, s->eff_crop_h,
                                            outlink->w, outlink->h, rot90);
    output->flags &= ~AV_FRAME_FLAG_TOP_FIELD_FIRST;
    if (output->width != input->width || output->height != input->height ||
        rot90 || s->hflip || s->vflip || s->rotate ||
        s->eff_crop_x || s->eff_crop_y ||
        s->eff_crop_w != inlink->w || s->eff_crop_h != inlink->h)
        av_frame_side_data_remove_by_props(&output->side_data, &output->nb_side_data,
                                           AV_SIDE_DATA_PROP_SIZE_DEPENDENT);

    dst = (const VPSSSurface *)output->data[0];
    deadline = av_gettime_relative() + (int64_t)s->timeout_ms * 1000;
    /* A non-Request producer must already be finished or publish an implicit
     * write fence. The Request callback above also covers unfenced producers
     * of that ABI. No pixel mapping or CPU-access sync is involved. */
    ret = wait_ready(src->fd, POLLIN, deadline);
    if (ret >= 0)
        ret = wait_ready(dst->desc.drm.objects[0].fd, POLLOUT, deadline);
    if (ret < 0) {
        av_log(ctx, AV_LOG_ERROR, "VPSS DMA-BUF fence wait: %s\n", av_err2str(ret));
        goto fail;
    }
    ret = run_job(s, src, vpss_image_size(s->in_fmt, pitch, s->input_height), dst, deadline);
    if (ret < 0) {
        av_log(ctx, AV_LOG_ERROR, "VPSS DMA-BUF job: %s\n", av_err2str(ret));
        goto fail_device;
    }
    av_frame_free(&input);
    return ff_filter_frame(outlink, output);

fail_device:
    /* On a partly queued or timed-out job, return ownership to the driver
     * and tear down before releasing either of the userspace frame refs. */
    stop_device(ctx);
fail:
    av_frame_free(&output);
    av_frame_free(&input);
    return ret;
}

#define OFFSET(x) offsetof(HiVXEScaleContext, x)
#define FLAGS (AV_OPT_FLAG_VIDEO_PARAM | AV_OPT_FLAG_FILTERING_PARAM)
static const AVOption hivxescale_options[] = {
    { "device", "Explicit histb-vpss video node", OFFSET(device), AV_OPT_TYPE_STRING, { .str = NULL }, 0, 0, FLAGS },
    { "w", "Output width (0 keeps input/crop width)", OFFSET(width), AV_OPT_TYPE_INT, { .i64 = 0 }, 0, VPSS_OPT_MAX_WIDTH, FLAGS },
    { "h", "Output height (0 keeps input/crop height)", OFFSET(height), AV_OPT_TYPE_INT, { .i64 = 0 }, 0, VPSS_OPT_MAX_HEIGHT, FLAGS },
    { "format", "Output format (nv12, nv21, nv16, nv61, p010, nv15)", OFFSET(format_str), AV_OPT_TYPE_STRING, { .str = "nv12" }, 0, 0, FLAGS },
    { "rotate", "Rotation angle in degrees (0, 90, 180, 270)", OFFSET(rotate), AV_OPT_TYPE_INT, { .i64 = 0 }, 0, 270, FLAGS },
    { "hflip", "Horizontal mirror", OFFSET(hflip), AV_OPT_TYPE_BOOL, { .i64 = 0 }, 0, 1, FLAGS },
    { "vflip", "Vertical flip", OFFSET(vflip), AV_OPT_TYPE_BOOL, { .i64 = 0 }, 0, 1, FLAGS },
    { "crop_x", "Input crop left offset", OFFSET(crop_x), AV_OPT_TYPE_INT, { .i64 = 0 }, 0, VPSS_OPT_MAX_WIDTH, FLAGS },
    { "crop_y", "Input crop top offset", OFFSET(crop_y), AV_OPT_TYPE_INT, { .i64 = 0 }, 0, VPSS_OPT_MAX_HEIGHT, FLAGS },
    { "crop_w", "Input crop width (0 uses remaining width)", OFFSET(crop_w), AV_OPT_TYPE_INT, { .i64 = 0 }, 0, VPSS_OPT_MAX_WIDTH, FLAGS },
    { "crop_h", "Input crop height (0 uses remaining height)", OFFSET(crop_h), AV_OPT_TYPE_INT, { .i64 = 0 }, 0, VPSS_OPT_MAX_HEIGHT, FLAGS },
    { "tnr", "Enable temporal noise reduction on HD input (where supported)", OFFSET(tnr), AV_OPT_TYPE_BOOL, { .i64 = 0 }, 0, 1, FLAGS },
    { "buffers", "Number of exported CAPTURE surfaces", OFFSET(buffers), AV_OPT_TYPE_INT, { .i64 = 20 }, 2, VIDEO_MAX_FRAME, FLAGS },
    { "timeout", "DMA-BUF fence and VPSS polling timeout in milliseconds", OFFSET(timeout_ms), AV_OPT_TYPE_INT, { .i64 = 2000 }, 1, 60000, FLAGS },
    { NULL },
};

AVFILTER_DEFINE_CLASS(hivxescale);

static const AVFilterPad inputs[] = {
    { .name = "default", .type = AVMEDIA_TYPE_VIDEO, .filter_frame = filter_frame },
};

static const AVFilterPad outputs[] = {
    { .name = "default", .type = AVMEDIA_TYPE_VIDEO, .config_props = config_output },
};

const FFFilter ff_vf_hivxescale = {
    .p.name = "hivxescale",
    .p.description = NULL_IF_CONFIG_SMALL("Scale, crop, rotate/flip and convert DRM PRIME using HiSilicon histb-vpss"),
    .p.priv_class = &hivxescale_class,
    .priv_size = sizeof(HiVXEScaleContext),
    .preinit = preinit,
    .init = init,
    .uninit = uninit,
    FILTER_INPUTS(inputs),
    FILTER_OUTPUTS(outputs),
    FILTER_SINGLE_PIXFMT(AV_PIX_FMT_DRM_PRIME),
    .flags_internal = FF_FILTER_FLAG_HWFRAME_AWARE,
};
