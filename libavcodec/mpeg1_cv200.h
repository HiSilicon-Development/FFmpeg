/*
 * MPEG-1 full-pel normalization for the HiSilicon CV200 V4L2 decoder.
 *
 * This file is part of FFmpeg.
 *
 * FFmpeg is free software; you can redistribute it and/or modify it
 * under the terms of the GNU Lesser General Public License as published by
 * the Free Software Foundation; either version 2.1 of the License, or
 * (at your option) any later version.
 *
 * FFmpeg is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with FFmpeg; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.
 */

#ifndef AVCODEC_MPEG1_CV200_H
#define AVCODEC_MPEG1_CV200_H

#include "packet.h"

/**
 * Normalize one complete MPEG-1 elementary picture packet, or a header-only
 * packet. src must have AV_INPUT_BUFFER_PADDING_SIZE readable zero bytes
 * beyond its payload; src and the initialized, empty dst must be distinct.
 * width/height are provisional MPEG-1 sample dimensions in/out. Seed from
 * sequence extradata or known stream dimensions, or zero if unknown. An
 * in-band sequence overrides them; sequence_end clears them. Commit the
 * result only when the caller successfully queues this packet.
 *
 * Only full-pel pictures require parsing the macroblock layer. Return 0 to
 * queue src as-is (dst untouched; drain is a no-op), 1 to queue dst instead,
 * or a negative AVERROR. src is never consumed or modified. On error dst is
 * still empty and the dimensions are unchanged.
 */
int ff_mpeg1_cv200_normalize(const AVPacket *src, AVPacket *dst,
                           int *width, int *height);

#endif /* AVCODEC_MPEG1_CV200_H */
