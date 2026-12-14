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
 * FFmpeg is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public License
 * along with FFmpeg; if not, write to the Free Software Foundation, Inc.,
 * 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.
 */

#include <limits.h>
#include <stdint.h>

#include "libavutil/error.h"
#include "libavutil/intmath.h"
#include "libavutil/intreadwrite.h"

#include "get_bits.h"
#include "mpeg1_cv200.h"
#include "mpeg12dec.h"
#include "mpeg12vlc.h"
#include "mpegutils.h"
#include "put_bits.h"
#include "startcode.h"

/* Leave headroom for GetBitContext's padding arithmetic and int bit counts. */
#define MPEG1_MAX_PACKET ((INT_MAX - AV_INPUT_BUFFER_PADDING_SIZE * 8 - 1) / 8)

#define PICTURE_START  0x00
#define SLICE_MIN      0x01
#define SLICE_MAX      0xaf
#define USER_DATA      0xb2
#define SEQUENCE_START 0xb3
#define SEQUENCE_END   0xb7
#define GOP_START      0xb8

#define MPEG1_I 1
#define MPEG1_P 2
#define MPEG1_B 3
#define MPEG1_D 4

typedef struct Mpeg1Picture {
    int type;
    int f_code[2];
    unsigned full_pel;
} Mpeg1Picture;

typedef struct SliceCopy {
    const uint8_t *data;
    PutBitContext *pb;
    int copied;
    int added;
} SliceCopy;

static int read_field(GetBitContext *gb, int n)
{
    return get_bits_left(gb) >= n ? get_bits(gb, n) : -1;
}

static int skip_field(GetBitContext *gb, int n)
{
    if (get_bits_left(gb) < n)
        return AVERROR_INVALIDDATA;
    skip_bits_long(gb, n);
    return 0;
}

static unsigned peek_vlc(GetBitContext *gb, int n)
{
    int avail = FFMIN(n, get_bits_left(gb));
    return avail > 0 ? show_bits(gb, avail) << (n - avail) : 0;
}

/* Look up a VLC using the normal decoder's tables, but never consume bits
 * beyond this unit. Prefix peeks are zero-extended at the unit boundary. */
static int read_vlc(GetBitContext *gb, const VLCElem *table, int bits)
{
    VLCElem v = table[peek_vlc(gb, bits)];

    if (v.len < 0) {
        if (skip_field(gb, bits) < 0)
            return AVERROR_INVALIDDATA;
        v = table[v.sym + peek_vlc(gb, -v.len)];
    }
    if (v.len <= 0 || skip_field(gb, v.len) < 0)
        return AVERROR_INVALIDDATA;
    return v.sym;
}

static int extra_information(GetBitContext *gb)
{
    int flag;

    while ((flag = read_field(gb, 1)) == 1)
        if (skip_field(gb, 8) < 0)
            return AVERROR_INVALIDDATA;
    return flag < 0 ? AVERROR_INVALIDDATA : 0;
}

/* Position just past the final 1 bit (or zero for an all-zero range). */
static int last_one(const uint8_t *data, int size)
{
    while (size && !data[size - 1])
        size--;
    return size ? size * 8 - ff_ctz(data[size - 1]) : 0;
}

static const uint8_t *next_start(const uint8_t *data, const uint8_t *end)
{
    uint32_t state = UINT32_MAX;
    const uint8_t *p = avpriv_find_start_code(data, end, &state);

    if (state >> 8 == 1)
        return p - 4;
    if (end - data >= 3 && AV_RB24(end - 3) == 1)
        return end - 3; /* A truncated start code is not slice padding. */
    return end;
}

/* The source AVPacket is padded; the 32-bit unaligned reads below can peek
 * past the range being copied. Only bits in the range are ever written. */
static void copy_span(PutBitContext *pb, const uint8_t *data, int from, int to)
{
    const uint8_t *p = data + (from >> 3);
    int shift = from & 7;
    int len = to - from;

    if (!shift) {
        ff_copy_bits(pb, p, len);
        return;
    }
    while (len >= 24) {
        put_bits(pb, 24, (AV_RB32(p) << shift) >> 8);
        p += 3;
        len -= 24;
    }
    if (len)
        put_bits(pb, len, (AV_RB32(p) << shift) >> (32 - len));
}

static int read_sequence(GetBitContext *gb, int *w, int *h)
{
    int width   = read_field(gb, 12);
    int height  = read_field(gb, 12);
    int aspect  = read_field(gb, 4);
    int rate    = read_field(gb, 4);
    int bitrate = read_field(gb, 18);

    if (width <= 0 || height <= 0 || height > 16 * SLICE_MAX ||
        aspect <= 0 || aspect == 15 || rate <= 0 || rate > 8 || bitrate <= 0 ||
        read_field(gb, 1) != 1 || skip_field(gb, 11) < 0)
        return AVERROR_INVALIDDATA;

    for (int matrix = 0; matrix < 2; matrix++) {
        int present = read_field(gb, 1);
        if (present < 0)
            return AVERROR_INVALIDDATA;
        if (present)
            for (int i = 0; i < 64; i++) {
                int v = read_field(gb, 8);
                if (v <= 0 || (!matrix && !i && v != 8))
                    return AVERROR_INVALIDDATA;
            }
    }
    *w = width;
    *h = height;
    return 0;
}

static int read_gop(GetBitContext *gb)
{
    int hours, minutes, marker, seconds, pictures;

    if (get_bits_left(gb) < 27)
        return AVERROR_INVALIDDATA;
    skip_bits1(gb); /* drop_frame_flag */
    hours    = get_bits(gb, 5);
    minutes  = get_bits(gb, 6);
    marker   = get_bits1(gb);
    seconds  = get_bits(gb, 6);
    pictures = get_bits(gb, 6);
    skip_bits(gb, 2); /* closed_gop, broken_link */
    return hours <= 23 && minutes <= 59 && marker && seconds <= 59 &&
           pictures <= 59 ? 0 : AVERROR_INVALIDDATA;
}

static int read_picture(GetBitContext *gb, Mpeg1Picture *pic)
{
    if (skip_field(gb, 10) < 0)
        return AVERROR_INVALIDDATA;
    pic->type = read_field(gb, 3);
    if (pic->type < MPEG1_I || pic->type > MPEG1_D || skip_field(gb, 16) < 0)
        return AVERROR_INVALIDDATA;
    if (pic->type == MPEG1_P || pic->type == MPEG1_B) {
        int dirs = pic->type == MPEG1_B ? 2 : 1;
        for (int d = 0; d < dirs; d++) {
            int field = read_field(gb, 4);
            if (field < 0 || !(field & 7))
                return AVERROR_INVALIDDATA;
            pic->f_code[d] = field & 7;
            if (field & 8) {
                if (pic->f_code[d] == 7)
                    return AVERROR(ENOSYS);
                pic->full_pel |= 1U << d;
            }
        }
    }
    return extra_information(gb);
}

static void copy_picture(PutBitContext *pb, const uint8_t *data, int size,
                         const Mpeg1Picture *pic)
{
    int from = 0;

    for (int d = 0; d < 2; d++) {
        if (pic->full_pel & (1U << d)) {
            int pos = 10 + 3 + 16 + 4 * d;
            copy_span(pb, data, from, pos);
            put_bits(pb, 4, pic->f_code[d] + 1); /* full_pel=0 */
            from = pos + 4;
        }
    }
    copy_span(pb, data, from, size * 8);
}

static int read_increment(GetBitContext *gb, int max)
{
    int inc = 0, escaped = 0;

    for (;;) {
        int code = read_vlc(gb, ff_mbincr_vlc, MBINCR_VLC_BITS);
        if (code < 0 || code > 34)
            return AVERROR_INVALIDDATA;
        if (code == 34) { /* macroblock_stuffing precedes any escapes */
            if (escaped)
                return AVERROR_INVALIDDATA;
        } else if (code == 33) {
            inc += 33;
            if (inc >= max)
                return AVERROR_INVALIDDATA;
            escaped = 1;
        } else {
            inc += code + 1;
            return inc <= max ? inc : AVERROR_INVALIDDATA;
        }
    }
}

static int read_motion(GetBitContext *gb, SliceCopy *copy,
                       const Mpeg1Picture *pic, int dir)
{
    for (int axis = 0; axis < 2; axis++) {
        int code = read_vlc(gb, ff_mv_vlc, MV_VLC_BITS);
        if (code < 0)
            return AVERROR_INVALIDDATA;
        if (!code)
            continue;
        if (skip_field(gb, pic->f_code[dir]) < 0) /* sign + f_code - 1 */
            return AVERROR_INVALIDDATA;
        if (pic->full_pel & (1U << dir)) {
            /* For F = 1 << (f_code - 1), the nonzero magnitude is
             * (code - 1)*F + residual + 1. F' = 2*F and residual' =
             * 2*residual + 1 double it and the predictor's wrap range. */
            if (copy->pb) {
                int pos = get_bits_count(gb);
                copy_span(copy->pb, copy->data, copy->copied, pos);
                put_bits(copy->pb, 1, 1);
                copy->copied = pos;
            }
            copy->added++;
        }
    }
    return 0;
}

static int read_block(GetBitContext *gb, int intra, int dc_only, int block)
{
    int pos = -1;

    if (intra) {
        int size = read_vlc(gb, block < 4 ? ff_dc_lum_vlc : ff_dc_chroma_vlc,
                            DC_VLC_BITS);
        if (size < 0 || size > 8 || skip_field(gb, size) < 0)
            return AVERROR_INVALIDDATA;
        if (dc_only)
            return 0;
        pos = 0;
    } else if (peek_vlc(gb, 1)) {
        /* Non-intra first coefficient: '1s' is (run=0, level=+/-1),
         * not the '10' EOB or '11s' code used for subsequent symbols. */
        if (skip_field(gb, 2) < 0)
            return AVERROR_INVALIDDATA;
        pos = 0;
    }

    for (;;) {
        const RL_VLC_ELEM *v = &ff_mpeg1_rl_vlc[peek_vlc(gb, TEX_VLC_BITS)];
        int run;

        if (v->len8 < 0) {
            if (skip_field(gb, TEX_VLC_BITS) < 0)
                return AVERROR_INVALIDDATA;
            v = &ff_mpeg1_rl_vlc[v->level + peek_vlc(gb, -v->len8)];
        }
        if (v->len8 <= 0 || skip_field(gb, v->len8) < 0)
            return AVERROR_INVALIDDATA;
        run = v->run;
        if (v->level == 127 && run == 0) /* EOB */
            return pos < 0 ? AVERROR_INVALIDDATA : 0;
        if (v->level == 0) { /* MPEG-1 escape */
            int zeros = read_field(gb, 6);
            int level = read_field(gb, 8);
            if (zeros < 0 || level < 0)
                return AVERROR_INVALIDDATA;
            run = zeros + 1;
            if (!level || level == 128) {
                int ext = read_field(gb, 8);
                if ((!level && ext < 128) || (level && (ext <= 0 || ext > 128)))
                    return AVERROR_INVALIDDATA;
            }
        } else if (skip_field(gb, 1) < 0) { /* sign */
            return AVERROR_INVALIDDATA;
        }
        pos += run;
        if (pos > 63)
            return AVERROR_INVALIDDATA;
    }
}

static int read_mb(GetBitContext *gb, SliceCopy *copy,
                   const Mpeg1Picture *pic, int *mb_type)
{
    int type, cbp, bit;

    switch (pic->type) {
    case MPEG1_P:
        type = read_vlc(gb, ff_mb_ptype_vlc, MB_PTYPE_VLC_BITS);
        break;
    case MPEG1_B:
        type = read_vlc(gb, ff_mb_btype_vlc, MB_BTYPE_VLC_BITS);
        break;
    default: /* I and D */
        bit = read_field(gb, 1);
        if (bit == 1)
            type = MB_TYPE_INTRA;
        else if (bit == 0 && pic->type == MPEG1_I && read_field(gb, 1) == 1)
            type = MB_TYPE_INTRA | MB_TYPE_QUANT;
        else
            return AVERROR_INVALIDDATA;
        break;
    }
    if (type < 0 || (IS_QUANT(type) && read_field(gb, 5) <= 0))
        return AVERROR_INVALIDDATA;
    if (!(type & MB_TYPE_ZERO_MV)) {
        for (int d = 0; d < 2; d++)
            if (HAS_MV(type, d) && read_motion(gb, copy, pic, d) < 0)
                return AVERROR_INVALIDDATA;
    }
    cbp = IS_INTRA(type) ? 63 : 0;
    if (HAS_CBP(type)) {
        cbp = read_vlc(gb, ff_mb_pat_vlc, MB_PAT_VLC_BITS);
        if (cbp <= 0)
            return AVERROR_INVALIDDATA;
    }
    for (int i = 0; i < 6; i++)
        if ((cbp & (32 >> i)) && read_block(gb, IS_INTRA(type), pic->type == MPEG1_D, i) < 0)
            return AVERROR_INVALIDDATA;
    if (pic->type == MPEG1_D && read_field(gb, 1) != 1)
        return AVERROR_INVALIDDATA;
    *mb_type = type;
    return 0;
}

/* Return the number of bytes added by this slice, or a negative error. */
static int read_slice(GetBitContext *gb, const uint8_t *data, int size,
                      PutBitContext *pb, const Mpeg1Picture *pic,
                      int row, int mb_width, int mb_height, int *next_mb)
{
    SliceCopy copy = { .data = data, .pb = pb };
    const int last = last_one(data, size);
    const int count = mb_width * mb_height;
    int addr = row * mb_width - 1;
    int prev_type = 0;
    int bits;

    if (row >= mb_height || read_field(gb, 5) <= 0 || extra_information(gb) < 0)
        return AVERROR_INVALIDDATA;
    do {
        int limit = prev_type ? count : (row + 1) * mb_width;
        int inc = read_increment(gb, limit - 1 - addr);

        if (inc < 0)
            return inc;
        addr += inc;
        if (!prev_type) {
            if (addr != *next_mb)
                return AVERROR_INVALIDDATA;
        } else if (inc > 1 && (pic->type == MPEG1_I || pic->type == MPEG1_D ||
                              (pic->type == MPEG1_B && IS_INTRA(prev_type)))) {
            return AVERROR_INVALIDDATA;
        }
        /* P skips reset the predictor; B skips reuse the previous vectors.
         * Scaling preserves both, without writing any skipped macroblocks. */
        if (read_mb(gb, &copy, pic, &prev_type) < 0)
            return AVERROR_INVALIDDATA;
    } while (get_bits_count(gb) < last);

    bits = get_bits_count(gb);
    if (pb) {
        copy_span(pb, data, copy.copied, bits);
        align_put_bits(pb);
        /* Recompute only sub-byte alignment; retain whole zero stuffing bytes. */
        copy_span(pb, data, FFALIGN(bits, 8), size * 8);
    }
    *next_mb = addr + 1;
    return ((bits + (int64_t)copy.added + 7) >> 3) - ((bits + 7) >> 3);
}

/* A dry run validates before allocation and computes the exact output size.
 * The second pass copies untouched spans in bulk around residual insertions. */
static int walk_packet(const AVPacket *pkt, PutBitContext *pb, int *width,
                       int *height, int *changed)
{
    const uint8_t *end = pkt->data + pkt->size;
    const uint8_t *start = next_start(pkt->data, end);
    Mpeg1Picture pic = { 0 };
    int previous = -1, saw_gop = 0, saw_end = 0;
    int saw_slice = 0;
    int mb_width = 0, mb_height = 0, next_mb = 0;
    int64_t size_out = pkt->size;

    if (start == end || last_one(pkt->data, start - pkt->data))
        return AVERROR_INVALIDDATA;
    if (pb)
        copy_span(pb, pkt->data, 0, (start - pkt->data) * 8);
    while (start < end) {
        GetBitContext gb;
        const uint8_t *data, *next;
        int code, size, ret = 0;

        if (saw_end || end - start < 4)
            return AVERROR_INVALIDDATA;
        code = start[3];
        data = start + 4;
        next = next_start(data, end);
        size = next - data;
        if (init_get_bits8(&gb, data, size) < 0)
            return AVERROR_INVALIDDATA;
        if (pb)
            put_bits32(pb, AV_RB32(start));

        if (code >= SLICE_MIN && code <= SLICE_MAX) {
            if (!pic.type || !size)
                return AVERROR_INVALIDDATA;
            if (pic.full_pel) {
                if (!saw_slice && !pb)
                    ff_mpeg12_init_vlcs();
                ret = read_slice(&gb, data, size, pb, &pic, code - 1,
                                 mb_width, mb_height, &next_mb);
                if (ret < 0)
                    return ret;
                size_out += ret;
            }
            saw_slice = 1;
        } else {
            switch (code) {
            case SEQUENCE_START:
                if (previous != -1)
                    return AVERROR_INVALIDDATA;
                ret = read_sequence(&gb, width, height);
                break;
            case GOP_START:
                if (saw_gop || pic.type)
                    return AVERROR_INVALIDDATA;
                saw_gop = 1;
                ret = read_gop(&gb);
                break;
            case PICTURE_START:
                if (pic.type || *width <= 0 || *width > 4095 ||
                    *height <= 0 || *height > 16 * SLICE_MAX)
                    return AVERROR_INVALIDDATA;
                mb_width  = (*width + 15) >> 4;
                mb_height = (*height + 15) >> 4;
                ret = read_picture(&gb, &pic);
                break;
            case USER_DATA:
                if (previous != SEQUENCE_START && previous != GOP_START &&
                    previous != PICTURE_START)
                    return AVERROR_INVALIDDATA;
                break;
            case SEQUENCE_END:
                saw_end = 1;
                *width = *height = 0;
                break;
            default:
                /* Includes 0xb5: MPEG-2 and reserved MPEG-1 extensions
                 * are outside this MPEG-1 elementary packet contract. */
                return AVERROR_INVALIDDATA;
            }
            if (ret < 0)
                return ret;
            if (code != USER_DATA && get_bits_count(&gb) < last_one(data, size))
                return AVERROR_INVALIDDATA;
            if (pb) {
                if (code == PICTURE_START && pic.full_pel)
                    copy_picture(pb, data, size, &pic);
                else
                    copy_span(pb, data, 0, size * 8);
            }
        }
        previous = code;
        start = next;
    }
    if ((pic.type && !saw_slice) ||
        (pic.full_pel && next_mb != mb_width * mb_height))
        return AVERROR_INVALIDDATA;
    if (size_out > MPEG1_MAX_PACKET)
        return AVERROR(ERANGE);
    *changed = !!pic.full_pel;
    return size_out;
}

int ff_mpeg1_cv200_normalize(const AVPacket *src, AVPacket *dst,
                           int *width, int *height)
{
    int w = *width, h = *height, changed, size;
    int ret;

    if (!src->size)
        return 0;
    if (!src->data || src->size < 0 || src->size > MPEG1_MAX_PACKET)
        return AVERROR_INVALIDDATA;
    size = walk_packet(src, NULL, &w, &h, &changed);
    if (size < 0)
        return size;
    if (changed) {
        PutBitContext pb;
        int w2 = *width, h2 = *height;

        ret = av_new_packet(dst, size);
        if (ret < 0)
            return ret;
        init_put_bits(&pb, dst->data, dst->size);
        ret = walk_packet(src, &pb, &w2, &h2, &changed);
        if (ret < 0)
            goto fail;
        flush_put_bits(&pb);
        if (ret != size || put_bytes_output(&pb) != size) {
            ret = AVERROR_INVALIDDATA;
            goto fail;
        }
        ret = av_packet_copy_props(dst, src);
        if (ret < 0)
            goto fail;
    }
    *width  = w;
    *height = h;
    return changed;

fail:
    av_packet_unref(dst);
    return ret;
}
