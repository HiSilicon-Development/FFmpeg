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

#define _GNU_SOURCE

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <linux/videodev2.h>

#include "libavutil/common.h"
#include "libavutil/file_open.h"
#include "libavutil/hwcontext.h"
#include "libavutil/hwcontext_drm.h"
#include "libavutil/imgutils.h"
#include "libavutil/mathematics.h"
#include "libavutil/mem.h"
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
#ifndef V4L2_PIX_FMT_NV12_16L32
#define V4L2_PIX_FMT_NV12_16L32 v4l2_fourcc('N', 'T', '3', '2')
#endif
#ifndef DRM_FORMAT_MOD_MSTAR_16X32
#define DRM_FORMAT_MOD_VENDOR_MSTAR 0x0d
#define DRM_FORMAT_MOD_MSTAR_16X32 (((uint64_t)DRM_FORMAT_MOD_VENDOR_MSTAR << 56) | 1ULL)
#endif
#ifndef DRM_FORMAT_MOD_MTK_16L_32S_TILE
#define DRM_FORMAT_MOD_MTK_16L_32S_TILE (((uint64_t)0x09 << 56) | 1ULL)
#endif

#define DIP_DRIVER "mso9385-dip"
#define DIP_TIMEOUT_US 2000000
#define DIP_TEMPORAL_WIDTH 1920
#define DIP_TEMPORAL_MAX_HEIGHT 1080

typedef struct DIPSurface {
    AVDRMFrameDescriptor drm;
    unsigned int index;
} DIPSurface;

typedef struct DIPPool {
    unsigned int count, next;
    DIPSurface surfaces[];
} DIPPool;

/* Only one pair is in flight. Reusing the queues keeps temporal history. */
typedef struct DIPQueue {
    enum v4l2_buf_type type;
    enum v4l2_memory memory;
    struct v4l2_pix_format fmt;
    uint8_t *data;
    unsigned int length;
    int streaming;
    int configured;
} DIPQueue;

typedef struct DIPContext {
    const AVClass *class;
    int width, height;
    char *device;
    char discovered_device[64];
    int deinterlace, dnr;
    int hflip, vflip, rotate;
    int crop_x, crop_y, crop_w, crop_h;
    int drm_prime;
    int buffers;
    enum AVPixelFormat format;

    int out_w, out_h;
    int eff_crop_x, eff_crop_y, eff_crop_w, eff_crop_h;
    int in_is_drm;
    int in_is_rgb;
    uint32_t in_drm_fourcc;
    uint64_t in_drm_mod;
    unsigned int in_pitch;
    unsigned int in_coded_h;

    int fd;
    DIPQueue output, capture;
} DIPContext;

static const struct DIPFormat {
    enum AVPixelFormat av;
    uint32_t v4l2;
    uint32_t drm;
    int cpp;
    int min_width;
    int rgb;
} dip_formats[] = {
    { AV_PIX_FMT_YUYV422,  V4L2_PIX_FMT_YUYV,       MKTAG('Y', 'U', 'Y', 'V'), 2,  64, 0 },
    { AV_PIX_FMT_UYVY422,  V4L2_PIX_FMT_UYVY,       MKTAG('U', 'Y', 'V', 'Y'), 2,  64, 0 },
    { AV_PIX_FMT_YVYU422,  V4L2_PIX_FMT_YVYU,       MKTAG('Y', 'V', 'Y', 'U'), 2,  64, 0 },
    { AV_PIX_FMT_RGB565LE, V4L2_PIX_FMT_RGB565,     MKTAG('R', 'G', '1', '6'), 2,  64, 1 },
    { AV_PIX_FMT_BGR0,     V4L2_PIX_FMT_XBGR32,     MKTAG('X', 'R', '2', '4'), 4,  32, 1 },
    { AV_PIX_FMT_BGRA,     V4L2_PIX_FMT_ABGR32,     MKTAG('A', 'R', '2', '4'), 4,  32, 1 },
    { AV_PIX_FMT_NV12,     V4L2_PIX_FMT_NV12,       MKTAG('N', 'V', '1', '2'), 1, 128, 0 },
    { AV_PIX_FMT_NV21,     V4L2_PIX_FMT_NV21,       MKTAG('N', 'V', '2', '1'), 1, 128, 0 },
    { AV_PIX_FMT_NONE,     V4L2_PIX_FMT_NV12_16L32, MKTAG('N', 'T', '3', '2'), 1, 128, 0 },
};

static const struct DIPFormat *dip_format(enum AVPixelFormat format)
{
    for (int i = 0; i < FF_ARRAY_ELEMS(dip_formats); i++)
        if (dip_formats[i].av != AV_PIX_FMT_NONE && dip_formats[i].av == format)
            return &dip_formats[i];
    return NULL;
}

static const struct DIPFormat *dip_format_by_v4l2(uint32_t v4l2)
{
    for (int i = 0; i < FF_ARRAY_ELEMS(dip_formats); i++)
        if (dip_formats[i].v4l2 == v4l2)
            return &dip_formats[i];
    return NULL;
}

static const struct DIPFormat *dip_format_by_drm(uint32_t drm_fmt, uint64_t mod)
{
    if ((drm_fmt == MKTAG('N', 'V', '1', '2') &&
         (mod == DRM_FORMAT_MOD_MSTAR_16X32 || mod == DRM_FORMAT_MOD_MTK_16L_32S_TILE)) ||
        drm_fmt == MKTAG('N', 'T', '3', '2'))
        return dip_format_by_v4l2(V4L2_PIX_FMT_NV12_16L32);
    if (mod != 0)
        return NULL;
    for (int i = 0; i < FF_ARRAY_ELEMS(dip_formats); i++) {
        if (dip_formats[i].drm == drm_fmt &&
            dip_formats[i].v4l2 != V4L2_PIX_FMT_UYVY &&
            dip_formats[i].v4l2 != V4L2_PIX_FMT_YVYU &&
            dip_formats[i].v4l2 != V4L2_PIX_FMT_NV21)
            return &dip_formats[i];
    }
    return NULL;
}

static int dip_rgb(enum AVPixelFormat format)
{
    const AVPixFmtDescriptor *desc = av_pix_fmt_desc_get(format);

    return desc && !!(desc->flags & AV_PIX_FMT_FLAG_RGB);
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

static const char *active_device(const DIPContext *s)
{
    return (s->device && *s->device) ? s->device : s->discovered_device;
}

static int find_device(AVFilterContext *ctx)
{
    DIPContext *s = ctx->priv;
    const char *explicit_dev = active_device(s);
    struct dirent *entry;
    char path[64];
    DIR *dir;
    int fd = AVERROR(ENODEV);

    if (explicit_dev && *explicit_dev) {
        fd = open_device(explicit_dev);
        if (fd < 0)
            av_log(ctx, AV_LOG_ERROR, "%s is not an accessible %s M2M device: %s\n",
                   explicit_dev, DIP_DRIVER, av_err2str(fd));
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
            snprintf(s->discovered_device, sizeof(s->discovered_device), "%s", path);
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
    s->output.configured = s->capture.configured = 0;
}

static int query_formats(const AVFilterContext *ctx,
                         AVFilterFormatsConfig **cfg_in,
                         AVFilterFormatsConfig **cfg_out)
{
    const DIPContext *s = ctx->priv;
    static const enum AVPixelFormat all_inputs[] = {
        AV_PIX_FMT_YUYV422, AV_PIX_FMT_RGB565LE, AV_PIX_FMT_BGR0,
        AV_PIX_FMT_BGRA, AV_PIX_FMT_DRM_PRIME, AV_PIX_FMT_NONE,
    };
    static const enum AVPixelFormat temporal_inputs[] = {
        AV_PIX_FMT_YUYV422, AV_PIX_FMT_DRM_PRIME, AV_PIX_FMT_NONE,
    };
    static const enum AVPixelFormat nv12_inputs[] = {
        AV_PIX_FMT_NV12, AV_PIX_FMT_DRM_PRIME, AV_PIX_FMT_NONE,
    };
    int ret;

    if (s->deinterlace || s->dnr)
        ret = ff_formats_ref(ff_make_format_list(temporal_inputs), &cfg_in[0]->formats);
    else if (dip_format(s->format)->cpp == 1)
        ret = ff_formats_ref(ff_make_format_list(nv12_inputs), &cfg_in[0]->formats);
    else
        ret = ff_formats_ref(ff_make_format_list(all_inputs), &cfg_in[0]->formats);
    if (ret < 0)
        return ret;
    ret = ff_formats_ref(ff_make_formats_list_singleton(s->drm_prime ? AV_PIX_FMT_DRM_PRIME : s->format),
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

static int check_colorimetry(AVFilterContext *ctx, int in_is_rgb,
                             enum AVColorSpace space, enum AVColorRange range)
{
    const DIPContext *s = ctx->priv;

    if (in_is_rgb) {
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

static int set_input_colorimetry(AVFilterContext *ctx, int in_is_rgb,
                                 enum AVColorSpace space, enum AVColorRange range,
                                 struct v4l2_pix_format *pix)
{
    int ret = check_colorimetry(ctx, in_is_rgb, space, range);

    if (ret < 0)
        return ret;
    if (in_is_rgb) {
        pix->colorspace = V4L2_COLORSPACE_SRGB;
        pix->ycbcr_enc = V4L2_YCBCR_ENC_601;
        pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
        return 0;
    }

    if (space != AVCOL_SPC_UNSPECIFIED) {
        for (int i = 0; i < FF_ARRAY_ELEMS(dip_colorspaces); i++) {
            if (dip_colorspaces[i].av == space) {
                pix->colorspace = dip_colorspaces[i].v4l2;
                pix->ycbcr_enc = dip_colorspaces[i].encoding;
                break;
            }
        }
        if (!pix->colorspace) {
            av_log(ctx, AV_LOG_ERROR, "Unsupported input YUV color space %s\n",
                   av_color_space_name(space));
            return AVERROR(EINVAL);
        }
    }

    if (range == AVCOL_RANGE_MPEG)
        pix->quantization = V4L2_QUANTIZATION_LIM_RANGE;
    else if (range == AVCOL_RANGE_JPEG)
        pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
    return 0;
}

static int set_capture_colorimetry(AVFilterLink *outlink, enum AVPixelFormat out_fmt,
                                   const struct v4l2_pix_format *pix)
{
    if (pix->quantization == V4L2_QUANTIZATION_LIM_RANGE)
        outlink->color_range = AVCOL_RANGE_MPEG;
    else if (pix->quantization == V4L2_QUANTIZATION_FULL_RANGE)
        outlink->color_range = AVCOL_RANGE_JPEG;
    else
        return AVERROR(EIO);

    if (dip_rgb(out_fmt)) {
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
    const struct DIPFormat *fmt = dip_format_by_v4l2(q->fmt.pixelformat);
    unsigned int size = q->fmt.bytesperline * q->fmt.height;

    return fmt && fmt->cpp == 1 ? size * 3 / 2 : size;
}

static int set_format(AVFilterContext *ctx, int fd, DIPQueue *q, struct v4l2_pix_format requested)
{
    const char *name = V4L2_TYPE_IS_OUTPUT(q->type) ? "OUTPUT" : "CAPTURE";
    const struct DIPFormat *fmt = dip_format_by_v4l2(requested.pixelformat);
    const unsigned int stride = requested.width * fmt->cpp;
    const unsigned int payload = stride * requested.height * (fmt->cpp == 1 ? 3 : 2) / 2;
    struct v4l2_format f = { .type = q->type, .fmt.pix = requested };
    int ret;

    ret = dip_ioctl(fd, VIDIOC_S_FMT, &f);
    if (ret >= 0)
        ret = dip_ioctl(fd, VIDIOC_G_FMT, &f);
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
    q->memory = V4L2_MEMORY_MMAP;
    q->data = data;
    q->length = buf.length;
    return 0;
}

static int request_dmabuf(int fd, DIPQueue *q, unsigned int count)
{
    struct v4l2_requestbuffers req = {
        .type = q->type, .memory = V4L2_MEMORY_DMABUF, .count = count,
    };
    int ret = dip_ioctl(fd, VIDIOC_REQBUFS, &req);

    if (ret < 0)
        return ret;
    if (req.count < count)
        return AVERROR(ENOMEM);
    q->memory = V4L2_MEMORY_DMABUF;
    return 0;
}

static void free_surface(void *opaque, uint8_t *data)
{
    DIPSurface *surface = (DIPSurface *)data;

    close(surface->drm.objects[0].fd);
}

static void free_pool(void *opaque)
{
    DIPPool *pool = opaque;

    for (unsigned int i = pool->next; i < pool->count; i++)
        close(pool->surfaces[i].drm.objects[0].fd);
    av_free(pool);
}

static AVBufferRef *alloc_surface(void *opaque, size_t size)
{
    DIPPool *pool = opaque;
    DIPSurface *surface;
    AVBufferRef *ref;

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

static int export_surface(DIPSurface *surface, int fd, unsigned int index,
                          const struct DIPFormat *dfmt, const struct v4l2_pix_format *pix)
{
    struct v4l2_exportbuffer exp = {
        .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .index = index,
        .flags = O_RDWR | O_CLOEXEC,
    };
    AVDRMFrameDescriptor *drm = &surface->drm;
    off_t size;
    int ret = dip_ioctl(fd, VIDIOC_EXPBUF, &exp);

    if (ret < 0)
        return ret;

    size = lseek(exp.fd, 0, SEEK_END);
    if (size < 0 || size < pix->sizeimage || (uint64_t)size > UINT32_MAX) {
        ret = size < 0 ? AVERROR(errno) : AVERROR(EINVAL);
        close(exp.fd);
        return ret;
    }
    surface->index = index;
    drm->nb_objects = 1;
    drm->objects[0] = (AVDRMObjectDescriptor) {
        .fd = exp.fd, .size = size, .format_modifier = 0,
    };
    drm->nb_layers = 1;
    drm->layers[0] = (AVDRMLayerDescriptor) {
        .format = dfmt->drm,
        .nb_planes = dfmt->cpp == 1 ? 2 : 1,
        .planes = {
            { .object_index = 0, .offset = 0, .pitch = pix->bytesperline },
            { .object_index = 0, .offset = pix->bytesperline * pix->height, .pitch = pix->bytesperline },
        },
    };
    return 0;
}

static int init_drm_frames(AVFilterLink *outlink)
{
    AVFilterContext *ctx = outlink->src;
    DIPContext *s = ctx->priv;
    FilterLink *outl = ff_filter_link(outlink);
    const struct DIPFormat *dfmt = dip_format(s->format);
    AVBufferRef *device = NULL, *frames = NULL;
    AVHWFramesContext *hwframes;
    AVDRMDeviceContext *drm_dev;
    DIPPool *pool = NULL;
    DIPQueue alloc_q = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE };
    struct v4l2_requestbuffers req = {
        .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP, .count = s->buffers,
    };
    struct stat processing, allocator;
    int ret, fd;

    fd = find_device(ctx);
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
    ret = set_format(ctx, fd, &alloc_q, s->capture.fmt);
    if (ret < 0)
        goto end;
    ret = dip_ioctl(fd, VIDIOC_REQBUFS, &req);
    if (ret < 0)
        goto end;
    if (req.count < (unsigned int)s->buffers) {
        ret = AVERROR(ENOMEM);
        goto end;
    }

    pool = av_mallocz(sizeof(*pool) + s->buffers * sizeof(*pool->surfaces));
    if (!pool) {
        ret = AVERROR(ENOMEM);
        goto end;
    }
    while (pool->count < (unsigned int)s->buffers) {
        ret = export_surface(&pool->surfaces[pool->count], fd, pool->count, dfmt, &alloc_q.fmt);
        if (ret < 0)
            goto end;
        pool->count++;
    }

    device = av_hwdevice_ctx_alloc(AV_HWDEVICE_TYPE_DRM);
    if (!device) {
        ret = AVERROR(ENOMEM);
        goto end;
    }
    drm_dev = ((AVHWDeviceContext *)device->data)->hwctx;
    drm_dev->fd = -1;
    ret = av_hwdevice_ctx_init(device);
    if (ret < 0)
        goto end;

    frames = av_hwframe_ctx_alloc(device);
    if (!frames) {
        ret = AVERROR(ENOMEM);
        goto end;
    }
    hwframes = (AVHWFramesContext *)frames->data;
    hwframes->format = AV_PIX_FMT_DRM_PRIME;
    hwframes->sw_format = s->format;
    hwframes->width = s->out_w;
    hwframes->height = s->out_h;
    hwframes->pool = av_buffer_pool_init2(sizeof(DIPSurface), pool, alloc_surface, free_pool);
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
    close(fd);
    av_buffer_unref(&frames);
    av_buffer_unref(&device);
    if (pool)
        free_pool(pool);
    return ret;
}

static int apply_controls(AVFilterContext *ctx)
{
    DIPContext *s = ctx->priv;
    int ret;

    if (s->dnr) {
        struct v4l2_control control = { .id = V4L2_CID_USER_MSO9385_DIP_BASE, .value = 1 };

        ret = dip_ioctl(s->fd, VIDIOC_S_CTRL, &control);
        if (ret < 0) {
            av_log(ctx, AV_LOG_ERROR, "Cannot enable DIP temporal noise reduction: %s\n", av_err2str(ret));
            return ret;
        }
    }
    if (s->hflip) {
        struct v4l2_control control = { .id = V4L2_CID_HFLIP, .value = 1 };

        ret = dip_ioctl(s->fd, VIDIOC_S_CTRL, &control);
        if (ret < 0) {
            av_log(ctx, AV_LOG_ERROR, "Cannot enable DIP hflip: %s\n", av_err2str(ret));
            return ret;
        }
    }
    if (s->vflip) {
        struct v4l2_control control = { .id = V4L2_CID_VFLIP, .value = 1 };

        ret = dip_ioctl(s->fd, VIDIOC_S_CTRL, &control);
        if (ret < 0) {
            av_log(ctx, AV_LOG_ERROR, "Cannot enable DIP vflip: %s\n", av_err2str(ret));
            return ret;
        }
    }
    if (s->rotate) {
        struct v4l2_control control = { .id = V4L2_CID_ROTATE, .value = s->rotate };

        ret = dip_ioctl(s->fd, VIDIOC_S_CTRL, &control);
        if (ret < 0) {
            av_log(ctx, AV_LOG_ERROR, "Cannot set DIP rotate=%d: %s\n", s->rotate, av_err2str(ret));
            return ret;
        }
    }
    return 0;
}

static int check_geometry(AVFilterContext *ctx, const struct DIPFormat *fmt,
                          int coded_w, int coded_h, int crop_w, int crop_h)
{
    const DIPContext *s = ctx->priv;
    const int max_width = fmt->v4l2 == V4L2_PIX_FMT_YUYV ? 3840 : 1920;
    const int max_height = fmt->v4l2 == V4L2_PIX_FMT_YUYV ? 2160 : 1088;

    if (coded_w < fmt->min_width || coded_w > max_width || (coded_w & 31) ||
        coded_h < 16 || coded_h > max_height ||
        (fmt->cpp == 1 && (coded_h & 63))) {
        av_log(ctx, AV_LOG_ERROR, "Invalid DIP input size %dx%d\n", coded_w, coded_h);
        return AVERROR(EINVAL);
    }
    if (fmt->v4l2 == V4L2_PIX_FMT_NV12 &&
        (coded_w != s->out_w || coded_h != s->out_h ||
         crop_w != coded_w || crop_h != coded_h || s->hflip || s->vflip || s->rotate)) {
        av_log(ctx, AV_LOG_ERROR, "Linear NV12 input requires unscaled, uncropped, unflipped NV12/NV21 output\n");
        return AVERROR(EINVAL);
    }
    if (s->deinterlace || s->dnr) {
        if (coded_w != DIP_TEMPORAL_WIDTH || s->out_w != coded_w || s->out_h != coded_h ||
            coded_h > DIP_TEMPORAL_MAX_HEIGHT || (s->deinterlace && (coded_h < 32 || (coded_h & 3))) ||
            crop_w != coded_w || crop_h != coded_h || s->hflip || s->vflip || s->rotate) {
            av_log(ctx, AV_LOG_ERROR,
                   "DIP %s requires matching 1920-wide uncropped unflipped input and output; got %dx%d to %dx%d\n",
                   s->deinterlace ? "3D deinterlacing" : "DNR",
                   coded_w, coded_h, s->out_w, s->out_h);
            return AVERROR(EINVAL);
        }
    } else if (crop_w > 2 * s->out_w || s->out_w > 2 * crop_w ||
               crop_h > 2 * s->out_h || s->out_h > 2 * crop_h) {
        av_log(ctx, AV_LOG_ERROR, "DIP scale ratio exceeds 2:1 on an axis (%dx%d to %dx%d)\n",
               crop_w, crop_h, s->out_w, s->out_h);
        return AVERROR(EINVAL);
    }
    return 0;
}

static int apply_crop(AVFilterContext *ctx, int coded_w, int coded_h,
                      int crop_x, int crop_y, int crop_w, int crop_h)
{
    DIPContext *s = ctx->priv;

    if (!crop_x && !crop_y && crop_w == coded_w && crop_h == coded_h)
        return 0;

    {
        struct v4l2_selection sel = {
            .type = V4L2_BUF_TYPE_VIDEO_OUTPUT,
            .target = V4L2_SEL_TGT_CROP,
            .r = { .left = crop_x, .top = crop_y, .width = crop_w, .height = crop_h },
        };
        int ret = dip_ioctl(s->fd, VIDIOC_S_SELECTION, &sel);

        if (ret < 0)
            av_log(ctx, AV_LOG_ERROR,
                   "Cannot set DIP crop %dx%d+%d+%d on %dx%d: %s\n",
                   crop_w, crop_h, crop_x, crop_y, coded_w, coded_h, av_err2str(ret));
        return ret;
    }
}

static int config_output(AVFilterLink *outlink)
{
    AVFilterContext *ctx = outlink->src;
    DIPContext *s = ctx->priv;
    AVFilterLink *inlink = ctx->inputs[0];
    const struct DIPFormat *out_fmt = dip_format(s->format);
    int eff_x, eff_y, eff_w, eff_h;
    struct v4l2_pix_format capture;
    int ret;

    eff_x = s->crop_x;
    eff_y = s->crop_y;
    eff_w = s->crop_w ? s->crop_w : inlink->w - eff_x;
    eff_h = s->crop_h ? s->crop_h : inlink->h - eff_y;
    if (eff_x < 0 || eff_y < 0 || eff_w <= 0 || eff_h <= 0 ||
        eff_x > inlink->w - eff_w || eff_y > inlink->h - eff_h) {
        av_log(ctx, AV_LOG_ERROR, "Invalid DIP crop %dx%d+%d+%d for %dx%d\n",
               eff_w, eff_h, eff_x, eff_y, inlink->w, inlink->h);
        return AVERROR(EINVAL);
    }
    s->eff_crop_x = eff_x;
    s->eff_crop_y = eff_y;
    s->eff_crop_w = eff_w;
    s->eff_crop_h = eff_h;

    s->out_w = s->width  ? s->width  : eff_w;
    s->out_h = s->height ? s->height : eff_h;
    if (s->out_w < out_fmt->min_width || s->out_w > 3840 || (s->out_w & 31) ||
        s->out_h < 16 || s->out_h > 2160 || (out_fmt->cpp == 1 && (s->out_h & 63))) {
        av_log(ctx, AV_LOG_ERROR,
               "DIP requires w=%d..3840 in multiples of 32 and h=16..2160%s (got %dx%d)\n",
               out_fmt->min_width, out_fmt->cpp == 1 ? " in multiples of 64" : "",
               s->out_w, s->out_h);
        return AVERROR(EINVAL);
    }

    s->in_is_drm = (inlink->format == AV_PIX_FMT_DRM_PRIME);
    capture = (struct v4l2_pix_format) {
        .width = s->out_w, .height = s->out_h,
        .pixelformat = out_fmt->v4l2,
        .field = V4L2_FIELD_NONE,
        .priv = V4L2_PIX_FMT_PRIV_MAGIC,
    };

    ret = find_device(ctx);
    if (ret < 0)
        return ret;
    s->fd = ret;

    ret = apply_controls(ctx);
    if (ret < 0)
        goto fail;

    if (!s->in_is_drm) {
        const struct DIPFormat *in_fmt = dip_format(inlink->format);
        struct v4l2_pix_format input = {
            .width = inlink->w, .height = inlink->h / (s->deinterlace ? 2 : 1),
            .pixelformat = in_fmt->v4l2,
            .field = s->deinterlace ? V4L2_FIELD_ALTERNATE : V4L2_FIELD_NONE,
            .priv = V4L2_PIX_FMT_PRIV_MAGIC,
        };

        s->in_is_rgb = dip_rgb(inlink->format);
        ret = check_geometry(ctx, in_fmt, inlink->w, inlink->h, eff_w, eff_h);
        if (ret < 0)
            goto fail;
        ret = set_input_colorimetry(ctx, s->in_is_rgb, inlink->colorspace, inlink->color_range, &input);
        if (ret < 0)
            goto fail;
        ret = set_format(ctx, s->fd, &s->output, input);
        if (ret < 0)
            goto fail;
        if ((input.colorspace && input.colorspace != s->output.fmt.colorspace) ||
            (input.ycbcr_enc && input.ycbcr_enc != s->output.fmt.ycbcr_enc) ||
            (input.quantization && input.quantization != s->output.fmt.quantization)) {
            av_log(ctx, AV_LOG_ERROR, "DIP OUTPUT changed the requested colorimetry\n");
            ret = AVERROR(EINVAL);
            goto fail;
        }
        if (dip_rgb(s->format) && !s->in_is_rgb &&
            (s->output.fmt.ycbcr_enc != V4L2_YCBCR_ENC_601 ||
             s->output.fmt.quantization != V4L2_QUANTIZATION_LIM_RANGE)) {
            av_log(ctx, AV_LOG_ERROR, "DIP RGB conversion requires BT.601 limited-range YUV input\n");
            ret = AVERROR(EINVAL);
            goto fail;
        }
        ret = apply_crop(ctx, inlink->w, inlink->h / (s->deinterlace ? 2 : 1),
                         eff_x, eff_y, eff_w, eff_h / (s->deinterlace ? 2 : 1));
        if (ret < 0)
            goto fail;
        ret = map_buffer(s->fd, &s->output);
        if (ret < 0) {
            av_log(ctx, AV_LOG_ERROR, "Cannot map DIP OUTPUT buffer: %s\n", av_err2str(ret));
            goto fail;
        }
        s->output.configured = 1;
    }

    ret = set_format(ctx, s->fd, &s->capture, capture);
    if (ret < 0)
        goto fail;
    ret = set_capture_colorimetry(outlink, s->format, &s->capture.fmt);
    if (ret < 0) {
        av_log(ctx, AV_LOG_ERROR, "Unexpected DIP CAPTURE colorimetry\n");
        goto fail;
    }

    if (s->drm_prime) {
        ret = request_dmabuf(s->fd, &s->capture, s->buffers);
        if (ret < 0)
            goto fail;
        ret = init_drm_frames(outlink);
        if (ret < 0)
            goto fail;
    } else {
        ret = map_buffer(s->fd, &s->capture);
        if (ret < 0) {
            av_log(ctx, AV_LOG_ERROR, "Cannot map DIP CAPTURE buffer: %s\n", av_err2str(ret));
            goto fail;
        }
    }
    s->capture.configured = 1;

    outlink->w = s->out_w;
    outlink->h = s->out_h;
    av_reduce(&outlink->sample_aspect_ratio.num, &outlink->sample_aspect_ratio.den,
              (int64_t)inlink->sample_aspect_ratio.num * eff_w * outlink->h,
              (int64_t)inlink->sample_aspect_ratio.den * eff_h * outlink->w, INT_MAX);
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
                   enum v4l2_field field, unsigned int expected_index, int64_t deadline)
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

    if (buf->type != q->type || buf->memory != q->memory || buf->index != expected_index ||
        (buf->flags & (V4L2_BUF_FLAG_ERROR | V4L2_BUF_FLAG_QUEUED)) ||
        buf->field != field ||
        (q->memory == V4L2_MEMORY_MMAP && buf->length != q->length) ||
        buf->bytesused != payload_size(q)) {
        av_log(ctx, AV_LOG_ERROR,
               "Invalid DIP %s buffer: index %u flags 0x%x field %u length %u bytesused %u (expected %u)\n",
               V4L2_TYPE_IS_OUTPUT(q->type) ? "OUTPUT" : "CAPTURE",
               buf->index, buf->flags, buf->field, buf->length, buf->bytesused, payload_size(q));
        return AVERROR(EIO);
    }
    return 0;
}

static int inspect_drm_input(AVFilterContext *ctx, const AVFrame *in,
                             const struct DIPFormat **fmt_out,
                             const AVDRMObjectDescriptor **obj_out,
                             unsigned int *coded_w_out, unsigned int *coded_h_out,
                             unsigned int *pitch_out)
{
    const AVDRMFrameDescriptor *drm;
    const AVDRMLayerDescriptor *layer;
    const AVDRMObjectDescriptor *obj;
    const struct DIPFormat *dfmt;
    unsigned int pitch, coded_w, coded_h;

    if (in->format != AV_PIX_FMT_DRM_PRIME || !in->data[0])
        return AVERROR(EINVAL);

    drm = (const AVDRMFrameDescriptor *)in->data[0];
    if (drm->nb_objects != 1 || drm->nb_layers != 1)
        return AVERROR(EINVAL);
    layer = &drm->layers[0];
    obj = &drm->objects[0];
    dfmt = dip_format_by_drm(layer->format, obj->format_modifier);
    if (!dfmt || obj->fd < 0 || layer->planes[0].object_index != 0 || layer->planes[0].offset != 0)
        return AVERROR(EINVAL);

    pitch = layer->planes[0].pitch;
    if (pitch < (unsigned int)in->width * dfmt->cpp || pitch % dfmt->cpp)
        return AVERROR(EINVAL);
    coded_w = pitch / dfmt->cpp;

    if (dfmt->cpp == 1) {
        if (layer->nb_planes >= 2 && layer->planes[1].pitch == pitch &&
            layer->planes[1].object_index == 0 && layer->planes[1].offset > 0 &&
            !(layer->planes[1].offset % pitch))
            coded_h = layer->planes[1].offset / pitch;
        else
            coded_h = FFALIGN(in->height, 64);
    } else {
        coded_h = in->height;
    }

    if (coded_h < (unsigned int)in->height ||
        obj->size < (size_t)pitch * coded_h * (dfmt->cpp == 1 ? 3 : 2) / 2 ||
        obj->size > UINT32_MAX)
        return AVERROR(EINVAL);

    *fmt_out = dfmt;
    *obj_out = obj;
    *coded_w_out = coded_w;
    *coded_h_out = coded_h;
    *pitch_out = pitch;
    return 0;
}

static int configure_drm_input(AVFilterContext *ctx, const AVFilterLink *inlink, const AVFrame *in,
                               const struct DIPFormat *dfmt, unsigned int coded_w, unsigned int coded_h,
                               unsigned int pitch)
{
    DIPContext *s = ctx->priv;
    int full_interlaced = s->deinterlace && dfmt->v4l2 == V4L2_PIX_FMT_YUYV;
    struct v4l2_pix_format input = {
        .width = coded_w,
        .height = (s->deinterlace && !full_interlaced) ? coded_h / 2 : coded_h,
        .pixelformat = dfmt->v4l2,
        .field = full_interlaced ? V4L2_FIELD_INTERLACED :
                 s->deinterlace ? V4L2_FIELD_ALTERNATE : V4L2_FIELD_NONE,
        .priv = V4L2_PIX_FMT_PRIV_MAGIC,
    };
    enum AVColorSpace space = in->colorspace == AVCOL_SPC_UNSPECIFIED ? inlink->colorspace : in->colorspace;
    enum AVColorRange range = in->color_range == AVCOL_RANGE_UNSPECIFIED ? inlink->color_range : in->color_range;
    int ret;

    s->in_is_rgb = dfmt->rgb;
    ret = check_geometry(ctx, dfmt, coded_w, coded_h, s->eff_crop_w, s->eff_crop_h);
    if (ret < 0)
        return ret;
    ret = set_input_colorimetry(ctx, s->in_is_rgb, space, range, &input);
    if (ret < 0)
        return ret;
    ret = set_format(ctx, s->fd, &s->output, input);
    if (ret < 0)
        return ret;
    ret = apply_crop(ctx, coded_w, (s->deinterlace && !full_interlaced) ? coded_h / 2 : coded_h,
                     s->eff_crop_x, s->eff_crop_y,
                     s->eff_crop_w, (s->deinterlace && !full_interlaced) ? s->eff_crop_h / 2 : s->eff_crop_h);
    if (ret < 0)
        return ret;
    ret = request_dmabuf(s->fd, &s->output, 1);
    if (ret < 0)
        return ret;

    s->in_drm_fourcc = ((const AVDRMFrameDescriptor *)in->data[0])->layers[0].format;
    s->in_drm_mod = ((const AVDRMFrameDescriptor *)in->data[0])->objects[0].format_modifier;
    s->in_pitch = pitch;
    s->in_coded_h = coded_h;
    s->output.configured = 1;
    return 0;
}

static int run_dip(AVFilterContext *ctx, const AVFrame *in, const AVDRMObjectDescriptor *src_obj,
                   AVFrame *out, const DIPSurface *dst_surf, enum v4l2_field field)
{
    DIPContext *s = ctx->priv;
    const DIPQueue *src = &s->output, *dst = &s->capture;
    struct v4l2_buffer capture = {
        .type = dst->type,
        .memory = dst->memory,
        .index = dst_surf ? dst_surf->index : 0,
    };
    struct v4l2_buffer output = {
        .type = src->type,
        .memory = src->memory,
        .index = 0,
        .field = field,
        .bytesused = src->fmt.sizeimage,
    };
    int64_t deadline;
    int ret;

    if (src->memory == V4L2_MEMORY_DMABUF) {
        output.m.fd = src_obj->fd;
        output.length = src_obj->size;
    } else {
        const int src_stride = in->linesize[0];
        const uint8_t *src_data = in->data[0] + (field == V4L2_FIELD_BOTTOM ? src_stride : 0);

        av_image_copy_plane(src->data, src->fmt.bytesperline, src_data,
                            s->deinterlace ? 2 * src_stride : src_stride,
                            src->fmt.bytesperline, src->fmt.height);
        if (src->fmt.pixelformat == V4L2_PIX_FMT_NV12)
            av_image_copy_plane(src->data + src->fmt.bytesperline * src->fmt.height,
                                src->fmt.bytesperline, in->data[1], in->linesize[1],
                                src->fmt.bytesperline, src->fmt.height / 2);
    }

    if (dst->memory == V4L2_MEMORY_DMABUF) {
        capture.m.fd = dst_surf->drm.objects[0].fd;
        capture.length = dst_surf->drm.objects[0].size;
    }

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
    ret = dequeue(ctx, s->fd, dst, &capture, V4L2_FIELD_NONE, dst_surf ? dst_surf->index : 0, deadline);
    if (ret >= 0)
        ret = dequeue(ctx, s->fd, src, &output, field, 0, deadline);
    if (ret >= 0 && capture.sequence != output.sequence)
        ret = AVERROR(EIO);
    if (ret < 0) {
        av_log(ctx, AV_LOG_ERROR, "DIP buffer completion failed: %s\n", av_err2str(ret));
        return ret;
    }

    if (dst->memory == V4L2_MEMORY_MMAP) {
        av_image_copy_plane(out->data[0], out->linesize[0], dst->data, dst->fmt.bytesperline,
                            dst->fmt.bytesperline, dst->fmt.height);
        if (dst->fmt.pixelformat == V4L2_PIX_FMT_NV12 || dst->fmt.pixelformat == V4L2_PIX_FMT_NV21)
            av_image_copy_plane(out->data[1], out->linesize[1],
                                dst->data + dst->fmt.bytesperline * dst->fmt.height,
                                dst->fmt.bytesperline, dst->fmt.bytesperline, dst->fmt.height / 2);
    }
    return 0;
}

static int filter_frame(AVFilterLink *inlink, AVFrame *in)
{
    AVFilterContext *ctx = inlink->dst;
    DIPContext *s = ctx->priv;
    AVFilterLink *outlink = ctx->outputs[0];
    const AVDRMObjectDescriptor *src_obj = NULL;
    AVFrame *out = NULL;
    int64_t pts = in->pts, duration = in->duration;
    enum v4l2_field field = V4L2_FIELD_NONE;
    int ret;

    if (s->fd < 0) {
        ret = AVERROR(EIO);
        goto end;
    }

    if (s->in_is_drm) {
        const struct DIPFormat *dfmt = NULL;
        unsigned int coded_w = 0, coded_h = 0, pitch = 0;

        ret = inspect_drm_input(ctx, in, &dfmt, &src_obj, &coded_w, &coded_h, &pitch);
        if (ret < 0) {
            av_log(ctx, AV_LOG_ERROR, "Unsupported DIP DRM_PRIME input layout\n");
            goto end;
        }
        if (!s->output.configured) {
            ret = configure_drm_input(ctx, inlink, in, dfmt, coded_w, coded_h, pitch);
            if (ret < 0)
                goto end;
        } else {
            const AVDRMFrameDescriptor *drm = (const AVDRMFrameDescriptor *)in->data[0];

            if (drm->layers[0].format != s->in_drm_fourcc ||
                drm->objects[0].format_modifier != s->in_drm_mod ||
                pitch != s->in_pitch || coded_h != s->in_coded_h) {
                av_log(ctx, AV_LOG_ERROR, "DIP DRM_PRIME input layout changed mid-stream\n");
                ret = AVERROR(EINVAL);
                goto end;
            }
        }
    }

    ret = check_colorimetry(ctx, s->in_is_rgb,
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
        const DIPSurface *dst_surf = NULL;

        if (s->drm_prime) {
            out = av_frame_alloc();
            if (!out) {
                ret = AVERROR(ENOMEM);
                goto end;
            }
            for (int tries = 0; tries < 500; tries++) {
                ret = av_hwframe_get_buffer(ff_filter_link(outlink)->hw_frames_ctx, out, 0);
                if (ret != AVERROR(ENOMEM))
                    break;
                if (ff_outlink_get_status(outlink)) {
                    ret = AVERROR_EOF;
                    break;
                }
                av_usleep(2000);
            }
            if (ret < 0)
                goto end;
            dst_surf = (const DIPSurface *)out->data[0];
        } else {
            out = ff_get_video_buffer(outlink, outlink->w, outlink->h);
            if (!out) {
                ret = AVERROR(ENOMEM);
                goto end;
            }
        }
        ret = av_frame_copy_props(out, in);
        if (ret < 0)
            goto end;

        av_reduce(&out->sample_aspect_ratio.num, &out->sample_aspect_ratio.den,
                  (int64_t)in->sample_aspect_ratio.num * s->eff_crop_w * out->height,
                  (int64_t)in->sample_aspect_ratio.den * s->eff_crop_h * out->width, INT_MAX);
        /* YUV packing and scaling preserve per-frame matrix/range metadata. */
        if (s->in_is_rgb || dip_rgb(s->format)) {
            out->colorspace = outlink->colorspace;
            out->color_range = outlink->color_range;
            out->chroma_location = outlink->chroma_location;
        }
        if (out->width != in->width || out->height != in->height ||
            s->hflip || s->vflip || s->rotate ||
            s->eff_crop_x || s->eff_crop_y ||
            s->eff_crop_w != inlink->w || s->eff_crop_h != inlink->h)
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

        ret = run_dip(ctx, in, src_obj, out, dst_surf, field);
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
    if (s->rotate != 0 && s->rotate != 180) {
        av_log(ctx, AV_LOG_ERROR, "DIP rotate must be 0 or 180 (got %d)\n", s->rotate);
        return AVERROR(EINVAL);
    }
    if (s->width && (s->width < fmt->min_width || (s->width & 31))) {
        av_log(ctx, AV_LOG_ERROR,
               "DIP requires w=%d..3840 in multiples of 32\n", fmt->min_width);
        return AVERROR(EINVAL);
    }
    if (s->height && (s->height < 16 || (fmt->cpp == 1 && (s->height & 63)))) {
        av_log(ctx, AV_LOG_ERROR,
               "DIP requires h=16..2160%s\n", fmt->cpp == 1 ? " in multiples of 64" : "");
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
    { "w", "Output width (0 keeps input/crop width)", OFFSET(width), AV_OPT_TYPE_INT, { .i64 = 0 }, 0, 3840, FLAGS },
    { "h", "Output height (0 keeps input/crop height)", OFFSET(height), AV_OPT_TYPE_INT, { .i64 = 0 }, 0, 2160, FLAGS },
    { "device", "V4L2 device path", OFFSET(device), AV_OPT_TYPE_STRING, { .str = NULL }, .flags = FLAGS },
    { "deinterlace", "Enable 3D deinterlacing", OFFSET(deinterlace), AV_OPT_TYPE_BOOL, { .i64 = 0 }, 0, 1, FLAGS },
    { "dnr", "Enable temporal noise reduction", OFFSET(dnr), AV_OPT_TYPE_BOOL, { .i64 = 0 }, 0, 1, FLAGS },
    { "hflip", "Horizontal mirror", OFFSET(hflip), AV_OPT_TYPE_BOOL, { .i64 = 0 }, 0, 1, FLAGS },
    { "vflip", "Vertical flip", OFFSET(vflip), AV_OPT_TYPE_BOOL, { .i64 = 0 }, 0, 1, FLAGS },
    { "rotate", "Rotation in degrees (0 or 180)", OFFSET(rotate), AV_OPT_TYPE_INT, { .i64 = 0 }, 0, 180, FLAGS },
    { "crop_x", "Input crop left offset", OFFSET(crop_x), AV_OPT_TYPE_INT, { .i64 = 0 }, 0, 3840, FLAGS },
    { "crop_y", "Input crop top offset", OFFSET(crop_y), AV_OPT_TYPE_INT, { .i64 = 0 }, 0, 2160, FLAGS },
    { "crop_w", "Input crop width (0 uses remaining width)", OFFSET(crop_w), AV_OPT_TYPE_INT, { .i64 = 0 }, 0, 3840, FLAGS },
    { "crop_h", "Input crop height (0 uses remaining height)", OFFSET(crop_h), AV_OPT_TYPE_INT, { .i64 = 0 }, 0, 2160, FLAGS },
    { "format", "Output pixel format", OFFSET(format), AV_OPT_TYPE_PIXEL_FMT, { .i64 = AV_PIX_FMT_YUYV422 },
      AV_PIX_FMT_NONE, INT_MAX, FLAGS },
    { "drm_prime", "Export zero-copy DRM_PRIME output surfaces", OFFSET(drm_prime), AV_OPT_TYPE_BOOL, { .i64 = 0 }, 0, 1, FLAGS },
    { "buffers", "Number of exported CAPTURE surfaces when drm_prime=1", OFFSET(buffers), AV_OPT_TYPE_INT, { .i64 = 8 }, 1, VIDEO_MAX_FRAME, FLAGS },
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
    .p.name         = "mso9385dip",
    .p.description  = NULL_IF_CONFIG_SMALL("Scale, crop, flip, convert, deinterlace or denoise using the MSO9385 DIP."),
    .p.priv_class   = &mso9385dip_class,
    .priv_size      = sizeof(DIPContext),
    .preinit        = preinit,
    .init           = init,
    .uninit         = uninit,
    FILTER_INPUTS(inputs),
    FILTER_OUTPUTS(outputs),
    FILTER_QUERY_FUNC2(query_formats),
    .flags_internal = FF_FILTER_FLAG_HWFRAME_AWARE,
};
