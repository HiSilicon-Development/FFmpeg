/*
 * HiSilicon CV200 VPSS DMA-BUF scaler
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

#define VPSS_MIN_DIM 64
#define VPSS_MAX_WIDTH 1920
#define VPSS_MAX_HEIGHT 1088
#define VPSS_UHD_WIDTH 3840
#define VPSS_UHD_HEIGHT 2160
#define VPSS_INPUT_PITCH_ALIGN 16
#define VPSS_UHD_INPUT_PITCH_ALIGN 64
#define VPSS_OUTPUT_PITCH_ALIGN 64
#define VPSS_DRM_NV12 MKTAG('N', 'V', '1', '2')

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
    int width, height;
    int tnr;
    int buffers, timeout_ms;

    int fd;
    int capture_streaming, output_streaming;
    unsigned int input_pitch;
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

static int open_node(AVFilterContext *ctx)
{
    HiVXEScaleContext *s = ctx->priv;
    int fd = open(s->device, O_RDWR | O_NONBLOCK | O_CLOEXEC);
    int ret;

    if (fd >= 0)
        return fd;
    ret = AVERROR(errno);
    av_log(ctx, AV_LOG_ERROR, "Cannot open %s: %s\n", s->device, av_err2str(ret));
    return ret;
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

    /* The CV200 node enumerates NV21 on CAPTURE; the MV310 node does not. */
    ret = vpss_ioctl(fd, VIDIOC_ENUM_FMT, &fmt);
    if (ret < 0)
        return ret;
    return fmt.pixelformat == V4L2_PIX_FMT_NV21 ? 0 : AVERROR(ENODEV);
}

static unsigned int image_size(unsigned int pitch, unsigned int height)
{
    return pitch * (height + height / 2);
}

static int set_format(int fd, enum v4l2_buf_type type,
                      unsigned int width, unsigned int height, unsigned int pitch)
{
    struct v4l2_format fmt = {
        .type = type,
        .fmt.pix = {
            .width = width, .height = height,
            .pixelformat = V4L2_PIX_FMT_NV12, .field = V4L2_FIELD_NONE,
            .bytesperline = pitch,
        },
    };
    const struct v4l2_pix_format *pix = &fmt.fmt.pix;
    int ret = vpss_ioctl(fd, VIDIOC_S_FMT, &fmt);

    if (ret < 0)
        return ret;
    if (pix->pixelformat != V4L2_PIX_FMT_NV12 || pix->field != V4L2_FIELD_NONE ||
        pix->width != width || pix->height != height || pix->bytesperline != pitch ||
        pix->sizeimage != image_size(pitch, height))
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
                          unsigned int pitch, unsigned int height)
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
    if (size < 0 || size < image_size(pitch, height) || (uint64_t)size > UINT32_MAX) {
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
        .format = VPSS_DRM_NV12, .nb_planes = 2,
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
    ret = set_format(fd, V4L2_BUF_TYPE_VIDEO_CAPTURE, outlink->w, outlink->h, pitch);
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
                             pitch, outlink->h);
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
    hwframes->sw_format = AV_PIX_FMT_NV12;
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

    if (!s->device || !*s->device) {
        av_log(ctx, AV_LOG_ERROR, "Set device to the CV200 histb-vpss video node\n");
        return AVERROR(EINVAL);
    }
    return 0;
}

static av_cold void uninit(AVFilterContext *ctx)
{
    stop_device(ctx);
}

static int valid_dimensions(int w, int h)
{
    return w >= VPSS_MIN_DIM && w <= VPSS_MAX_WIDTH && !(w & 3) &&
           h >= VPSS_MIN_DIM && h <= VPSS_MAX_HEIGHT && !(h & 1);
}

static AVRational scale_sar(AVRational sar, const AVFilterLink *inlink,
                            const AVFilterLink *outlink)
{
    if (sar.num > 0 && sar.den > 0)
        return av_mul_q(sar, (AVRational) { inlink->w * outlink->h,
                                           inlink->h * outlink->w });
    return sar;
}

static int config_output(AVFilterLink *outlink)
{
    AVFilterContext *ctx = outlink->src;
    HiVXEScaleContext *s = ctx->priv;
    const AVFilterLink *inlink = ctx->inputs[0];
    unsigned int pitch;
    int ret;

    outlink->w = s->width ? s->width : inlink->w;
    outlink->h = s->height ? s->height : inlink->h;
    if ((!valid_dimensions(inlink->w, inlink->h) &&
         (inlink->w != VPSS_UHD_WIDTH || inlink->h != VPSS_UHD_HEIGHT)) ||
        !valid_dimensions(outlink->w, outlink->h) ||
        inlink->w >= 16 * outlink->w || inlink->h >= 16 * outlink->h) {
        av_log(ctx, AV_LOG_ERROR, "Unsupported CV200 VPSS geometry %dx%d -> %dx%d\n",
               inlink->w, inlink->h, outlink->w, outlink->h);
        return AVERROR(EINVAL);
    }
    if (s->tnr && !valid_dimensions(inlink->w, inlink->h)) {
        av_log(ctx, AV_LOG_ERROR, "CV200 VPSS TNR requires HD linear input\n");
        return AVERROR(EINVAL);
    }
    outlink->time_base = inlink->time_base;
    outlink->sample_aspect_ratio = scale_sar(inlink->sample_aspect_ratio, inlink, outlink);
    ff_filter_link(outlink)->frame_rate = ff_filter_link(ctx->inputs[0])->frame_rate;
    if (inlink->w != outlink->w || inlink->h != outlink->h)
        av_frame_side_data_remove_by_props(&outlink->side_data, &outlink->nb_side_data,
                                           AV_SIDE_DATA_PROP_SIZE_DEPENDENT);

    ret = open_node(ctx);
    if (ret < 0)
        return ret;
    s->fd = ret;
    ret = check_node(s->fd);
    if (ret < 0) {
        av_log(ctx, AV_LOG_ERROR, "%s is not the CV200 histb-vpss M2M node: %s\n",
               s->device, av_err2str(ret));
        goto fail;
    }
    if (s->tnr) {
        struct v4l2_control ctrl = { .id = V4L2_CID_HISTB_VPSS_TNR, .value = 1 };

        ret = vpss_ioctl(s->fd, VIDIOC_S_CTRL, &ctrl);
        if (ret < 0) {
            av_log(ctx, AV_LOG_ERROR, "Cannot enable CV200 VPSS TNR: %s\n", av_err2str(ret));
            goto fail;
        }
    }
    pitch = FFALIGN(outlink->w, VPSS_OUTPUT_PITCH_ALIGN);
    ret = set_format(s->fd, V4L2_BUF_TYPE_VIDEO_CAPTURE, outlink->w, outlink->h, pitch);
    if (ret < 0)
        goto fail;
    ret = request_buffers(s->fd, V4L2_BUF_TYPE_VIDEO_CAPTURE, V4L2_MEMORY_DMABUF, s->buffers);
    if (ret < 0)
        goto fail;
    ret = init_frames(outlink, pitch);
    if (ret < 0)
        goto fail;
    s->output_size = image_size(pitch, outlink->h);
    return 0;

fail:
    av_log(ctx, AV_LOG_ERROR, "Cannot configure VPSS CAPTURE on %s: %s\n",
           s->device, av_err2str(ret));
    stop_device(ctx);
    return ret;
}

static int source_layout(const AVFilterLink *inlink, const AVFrame *frame,
                         const AVDRMObjectDescriptor **object, unsigned int *pitch,
                         const AVV4L2RequestFrameDescriptor **request)
{
    const AVDRMFrameDescriptor *drm;
    const AVDRMLayerDescriptor *layer;
    const AVBufferRef *storage;
    ptrdiff_t stride;
    uintptr_t offset;
    const int pitch_align = inlink->w == VPSS_UHD_WIDTH ?
                           VPSS_UHD_INPUT_PITCH_ALIGN : VPSS_INPUT_PITCH_ALIGN;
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
    layer = &drm->layers[0];
    *object = &drm->objects[0];
    stride = layer->planes[0].pitch;
    if (drm->nb_objects != 1 || drm->nb_layers != 1 || layer->nb_planes != 2 ||
        layer->format != VPSS_DRM_NV12 || (*object)->fd < 0 || (*object)->format_modifier ||
        stride < frame->width || stride > UINT16_MAX || stride % pitch_align ||
        layer->planes[1].pitch != stride || layer->planes[0].object_index != 0 ||
        layer->planes[1].object_index != 0 || layer->planes[0].offset != 0 ||
        layer->planes[1].offset != stride * frame->height ||
        (*object)->size < image_size(stride, frame->height) || (*object)->size > UINT32_MAX)
        return AVERROR(EINVAL);
    *pitch = stride;
    *request = from_request ? (const AVV4L2RequestFrameDescriptor *)frame->data[0] : NULL;
    return 0;
}

static int start_device(HiVXEScaleContext *s, const AVFilterLink *inlink, unsigned int pitch)
{
    enum v4l2_buf_type output = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    enum v4l2_buf_type capture = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    int ret;

    /* A generic DRM link need not advertise the pitch. Latch the actual
     * descriptor's pitch once, then require it on every subsequent frame. */
    ret = set_format(s->fd, output, inlink->w, inlink->h, pitch);
    if (ret < 0)
        return ret;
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
    s->input_pitch = pitch;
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
    const VPSSSurface *dst;
    AVFrame *output = NULL;
    unsigned int pitch;
    int64_t deadline;
    int ret = AVERROR(EIO);

    if (s->fd < 0)
        goto fail;
    ret = source_layout(inlink, input, &src, &pitch, &request);
    if (ret < 0 || (s->input_pitch && s->input_pitch != pitch)) {
        av_log(ctx, AV_LOG_ERROR,
               "VPSS requires uncropped progressive DRM PRIME NV12 with a stable linear single-object layout\n");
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
        ret = start_device(s, inlink, pitch);
        if (ret < 0) {
            av_log(ctx, AV_LOG_ERROR, "Cannot start VPSS with input pitch %u: %s\n",
                   pitch, av_err2str(ret));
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
    output->sample_aspect_ratio = scale_sar(input->sample_aspect_ratio, inlink, outlink);
    output->flags &= ~AV_FRAME_FLAG_TOP_FIELD_FIRST;
    if (output->width != input->width || output->height != input->height)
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
    ret = run_job(s, src, image_size(pitch, input->height), dst, deadline);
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
    { "device", "Explicit CV200 histb-vpss video node", OFFSET(device), AV_OPT_TYPE_STRING, { .str = NULL }, 0, 0, FLAGS },
    { "w", "Output width (0 keeps input width)", OFFSET(width), AV_OPT_TYPE_INT, { .i64 = 0 }, 0, VPSS_MAX_WIDTH, FLAGS },
    { "h", "Output height (0 keeps input height)", OFFSET(height), AV_OPT_TYPE_INT, { .i64 = 0 }, 0, VPSS_MAX_HEIGHT, FLAGS },
    { "tnr", "Enable CV200 temporal noise reduction on HD input", OFFSET(tnr), AV_OPT_TYPE_BOOL, { .i64 = 0 }, 0, 1, FLAGS },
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
    .p.description = NULL_IF_CONFIG_SMALL("Scale progressive NV12 DRM PRIME using HiSilicon CV200 VPSS"),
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
