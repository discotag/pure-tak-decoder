/*
Copyright 2026, liilliil <haiku@liilliil.net>
All rights reserved. Distributed under the terms of the LGPL license

Standalone TAK (Tom's lossless Audio Kompressor) decoder, portable C.
Based on FFmpeg libavcodec (tak.c, takdec.c, takdsp.c) by Paul B Mahol

This library is free software; you can redistribute it and/or
modify it under the terms of the GNU Lesser General Public
License as published by the Free Software Foundation; either
version 2.1 of the License, or (at your option) any later version*/
#include "takdec.h"
#include <stdlib.h>
#include <string.h>

#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define ARRAY_ELEMS(a) (sizeof(a) / sizeof((a)[0]))

#define MAX_SUBFRAMES 8
#define MAX_PREDICTORS 256

#define FORMAT_DATA_TYPE_BITS 3
#define FORMAT_SAMPLE_RATE_BITS 18
#define FORMAT_BPS_BITS 5
#define FORMAT_CHANNEL_BITS 4
#define FORMAT_VALID_BITS 5
#define FORMAT_CH_LAYOUT_BITS 6
#define SIZE_FRAME_DURATION_BITS 4
#define SIZE_SAMPLES_NUM_BITS 35
#define ENCODER_CODEC_BITS 6
#define ENCODER_PROFILE_BITS 4
#define SAMPLE_RATE_MIN 6000
#define CHANNELS_MIN 1
#define BPS_MIN 8
#define FRAME_HEADER_FLAGS_BITS 3
#define FRAME_HEADER_SYNC_ID 0xA0FF
#define FRAME_HEADER_SYNC_ID_BITS 16
#define FRAME_HEADER_SAMPLE_COUNT_BITS 14
#define FRAME_HEADER_NO_BITS 21
#define FRAME_DURATION_QUANT_SHIFT 5

#define FRAME_FLAG_IS_LAST 0x1
#define FRAME_FLAG_HAS_INFO 0x2
#define FRAME_FLAG_HAS_METADATA 0x4

/* ------------------------------------------------------------------ */
/* little-endian bit reader (replaces get_bits.h, BITSTREAM_READER_LE) */

typedef struct GB {
    const uint8_t *buf;
    int64_t size_bits;
    int64_t pos;
} GB;

static void gb_init(GB *g, const uint8_t *buf, size_t size) { g->buf = buf; g->size_bits = (int64_t)size * 8; g->pos = 0; }

static uint32_t gb_get(GB *g, int n) {
    uint64_t v = 0;
    size_t i = (size_t)(g->pos >> 3), nbytes = (size_t)(g->size_bits >> 3);
    if (i + 8 <= nbytes) {
        const uint8_t *p = g->buf + i;
        v = (uint64_t)p[0] | (uint64_t)p[1] << 8 | (uint64_t)p[2] << 16 | (uint64_t)p[3] << 24 |
            (uint64_t)p[4] << 32 | (uint64_t)p[5] << 40 | (uint64_t)p[6] << 48 | (uint64_t)p[7] << 56;
    } else {
        for (size_t k = 0; k < 8 && i + k < nbytes; k++) v |= (uint64_t)g->buf[i + k] << (8 * k);
    }
    v >>= (g->pos & 7);
    g->pos+= n;
    return (uint32_t)(v & ((1ULL << n) - 1));      /* n <= 32 */
}

static uint32_t gb_get1(GB *g) { return gb_get(g, 1); }
static void gb_skip(GB *g, int n) { g->pos+= n; }
static void gb_align(GB *g) { g->pos = (g->pos + 7) & ~(int64_t)7; }
static int64_t gb_left(const GB *g) { return g->size_bits - g->pos; }

static uint64_t gb_get64(GB *g, int n) {         /* n <= 64 */
    uint64_t lo = gb_get(g, n > 32 ? 32 : n);
    return n > 32 ? lo | (uint64_t)gb_get(g, n - 32) << 32 : lo;
}

static int32_t gb_sget(GB *g, int n) {
    int64_t m;
    uint32_t v;
    if (n <= 0) return 0;
    v = gb_get(g, n);
    m = 1LL << (n - 1);
    return (int32_t)((int64_t)(v ^ (uint64_t)m) - m);
}

static int gb_unary(GB *g, int stop, int len) {
    int i;
    for (i= 0; i< len && (int)gb_get1(g) != stop; i++);
    return i;
}

/* ------------------------------------------------------------------ */
/* CRC-24 (poly 0x864CFB, init 0xB704CE, MSB first, stored little-endian) */

static const uint32_t crc24_nib[16] = {
    0x000000, 0x864CFB, 0x8AD50D, 0x0C99F6, 0x93E6E1, 0x15AA1A, 0x1933EC, 0x9F7F17,
    0xA18139, 0x27CDC2, 0x2B5434, 0xAD18CF, 0x3267D8, 0xB42B23, 0xB8B2D5, 0x3EFE2E,
};

int tak_check_crc(const uint8_t *buf, size_t size) {
    uint32_t r = 0xB704CE, stored;
    size_t i;
    if (size < 4) return TAK_ERR_INVALID;
    size -= 3;
    for (i= 0; i < size; i++) {
        r ^= (uint32_t)buf[i] << 16;
        r = ((r << 4) & 0xFFFFFF) ^ crc24_nib[r >> 20];
        r = ((r << 4) & 0xFFFFFF) ^ crc24_nib[r >> 20];
    }
    stored = (uint32_t)buf[size] | (uint32_t)buf[size + 1] << 8 | (uint32_t)buf[size + 2] << 16;
    return stored == r ? 0 : TAK_ERR_INVALID;
}

/* ------------------------------------------------------------------ */
/* stream info / frame header (tak.c) */

static const uint16_t frame_duration_type_quants[] = { 3, 4, 6, 8, 4096, 8192, 16384, 512, 1024, 2048 };

static int tak_get_nb_samples(int sample_rate, int type) {
    int nb_samples, max_nb_samples;
    if (type <= 3) {
        nb_samples = sample_rate * frame_duration_type_quants[type] >> FRAME_DURATION_QUANT_SHIFT;
        max_nb_samples = 16384;
    } else if ((size_t)type < ARRAY_ELEMS(frame_duration_type_quants)) {
        nb_samples = frame_duration_type_quants[type];
        max_nb_samples = sample_rate * frame_duration_type_quants[3] >> FRAME_DURATION_QUANT_SHIFT;
    } else return TAK_ERR_INVALID;
    if (nb_samples <= 0 || nb_samples > max_nb_samples) return TAK_ERR_INVALID;
    return nb_samples;
}

static int parse_streaminfo(TAKStreamInfo *s, GB *gb) {
    uint32_t mask = 0;
    int frame_type, i, ret;

    s->codec = (int)gb_get(gb, ENCODER_CODEC_BITS);
    gb_skip(gb, ENCODER_PROFILE_BITS);
    frame_type = (int)gb_get(gb, SIZE_FRAME_DURATION_BITS);
    s->samples = (int64_t)gb_get64(gb, SIZE_SAMPLES_NUM_BITS);
    s->data_type = (int)gb_get(gb, FORMAT_DATA_TYPE_BITS);
    s->sample_rate = (int)gb_get(gb, FORMAT_SAMPLE_RATE_BITS) + SAMPLE_RATE_MIN;
    s->bps = (int)gb_get(gb, FORMAT_BPS_BITS) + BPS_MIN;
    s->channels = (int)gb_get(gb, FORMAT_CHANNEL_BITS) + CHANNELS_MIN;

    if (gb_get1(gb)) {
        gb_skip(gb, FORMAT_VALID_BITS);
        if (gb_get1(gb)) {
            for (i= 0; i < s->channels; i++) {
                int v = (int)gb_get(gb, FORMAT_CH_LAYOUT_BITS);
                if (v >= 1 && v <= 18) mask |= 1u << (v - 1);   /* TAK ids map 1:1 to WAV speaker bits */
            }
        }
    }
    s->ch_mask = mask;

    ret = tak_get_nb_samples(s->sample_rate, frame_type);
    if (ret < 0) return ret;
    s->frame_samples = ret;
    return 0;
}

int tak_parse_streaminfo(TAKStreamInfo *si, const uint8_t *buf, size_t size) {
    GB gb;
    if (!size) return TAK_ERR_INVALID;
    gb_init(&gb, buf, size);
    return parse_streaminfo(si, &gb);
}

static int decode_frame_header(GB *gb, TAKStreamInfo *ti) {
    if (gb_get(gb, FRAME_HEADER_SYNC_ID_BITS) != FRAME_HEADER_SYNC_ID) return TAK_ERR_INVALID;

    ti->flags = (int)gb_get(gb, FRAME_HEADER_FLAGS_BITS);
    ti->frame_num = (int)gb_get(gb, FRAME_HEADER_NO_BITS);

    if (ti->flags & FRAME_FLAG_IS_LAST) {
        ti->last_frame_samples = (int)gb_get(gb, FRAME_HEADER_SAMPLE_COUNT_BITS) + 1;
        gb_skip(gb, 2);
    } else ti->last_frame_samples = 0;

    if (ti->flags & FRAME_FLAG_HAS_INFO) {
        int ret = parse_streaminfo(ti, gb);
        if (ret < 0) return ret;
        if (gb_get(gb, 6)) gb_skip(gb, 25);
        gb_align(gb);
    }

    if (ti->flags & FRAME_FLAG_HAS_METADATA) return TAK_ERR_INVALID;
    if (gb_left(gb) < 24) return TAK_ERR_INVALID;
    gb_skip(gb, 24);
    return 0;
}

long tak_find_frame_header(const uint8_t *buf, size_t size) {
    size_t i;
    for (i= 0; i + TAK_MIN_FRAME_HEADER_BYTES <= size; i++) {
        GB gb;
        TAKStreamInfo ti;
        if (buf[i] != 0xFF || buf[i + 1] != 0xA0) continue;
        memset(&ti, 0, sizeof(ti));
        gb_init(&gb, buf + i, size - i);
        if (!decode_frame_header(&gb, &ti) && !tak_check_crc(buf + i, (size_t)(gb.pos / 8))) return (long)i;
    }
    return -1;
}

/* ------------------------------------------------------------------ */
/* DSP (takdsp.c, C versions only) */

static void decorrelate_ls(const int32_t *p1, int32_t *p2, int length) {
    for (int i= 0; i < length; i++) { uint32_t a = (uint32_t)p1[i], b = (uint32_t)p2[i]; p2[i] = (int32_t)(a + b); }
}

static void decorrelate_sr(int32_t *p1, const int32_t *p2, int length) {
    for (int i= 0; i < length; i++) { uint32_t a = (uint32_t)p1[i], b = (uint32_t)p2[i]; p1[i] = (int32_t)(b - a); }
}

static void decorrelate_sm(int32_t *p1, int32_t *p2, int length) {
    for (int i= 0; i < length; i++) {
        uint32_t a = (uint32_t)p1[i];
        int32_t b = p2[i];
        a -= (uint32_t)(b >> 1);
        p1[i] = (int32_t)a;
        p2[i] = (int32_t)(a + (uint32_t)b);
    }
}

static void decorrelate_sf(int32_t *p1, const int32_t *p2, int length, int dshift, int dfactor) {
    for (int i= 0; i < length; i++) {
        uint32_t a = (uint32_t)p1[i];
        int32_t b = p2[i];
        b = (int32_t)((unsigned)((int)(dfactor * (unsigned)(b >> dshift) + 128) >> 8) << dshift);
        p1[i] = (int32_t)((uint32_t)b - a);
    }
}

static int32_t scalarproduct_int16(const int16_t *v1, const int16_t *v2, int order) {
    unsigned res = 0;
    while (order--) res+= (unsigned)(*v1++ * *v2++);
    return (int32_t)res;
}

static int clip_intp2(int a, int p) {
    if (((unsigned)a + (1u << p)) & ~((2u << p) - 1)) return (a >> 31) ^ ((1 << p) - 1);
    return a;
}

/* ------------------------------------------------------------------ */
/* decoder (takdec.c) */

typedef struct MCDParam {
    int8_t present, index, chan1, chan2;
} MCDParam;

struct TAKDecoder {
    TAKStreamInfo ti;
    GB gb;
    int bps;
    int uval, subframe_scale;
    int nb_samples;
    int32_t *decode_buffer;
    size_t decode_buffer_size;                    /* in int32_t */
    int32_t *decoded[TAK_MAX_CHANNELS];
    int8_t lpc_mode[TAK_MAX_CHANNELS];
    int8_t sample_shift[TAK_MAX_CHANNELS];
    int16_t predictors[MAX_PREDICTORS];
    int nb_subframes;
    int subframe_len[MAX_SUBFRAMES];
    int8_t dmode;
    MCDParam mcdparams[TAK_MAX_CHANNELS];
    int8_t coding_mode[128];
    int16_t filter[MAX_PREDICTORS];
    int16_t residues[544];
};

static const int8_t mc_dmodes[] = { 1, 3, 4, 6 };

static const uint16_t predictor_sizes[] = { 4, 8, 12, 16, 24, 32, 48, 64, 80, 96, 128, 160, 192, 224, 256, 0 };

static const struct CParam {
    int init, escape, scale, aescape, bias;
} xcodes[50] = {
    { 0x01, 0x0000001, 0x0000001, 0x0000003, 0x0000008 }, { 0x02, 0x0000003, 0x0000001, 0x0000007, 0x0000006 },
    { 0x03, 0x0000005, 0x0000002, 0x000000E, 0x000000D }, { 0x03, 0x0000003, 0x0000003, 0x000000D, 0x0000018 },
    { 0x04, 0x000000B, 0x0000004, 0x000001C, 0x0000019 }, { 0x04, 0x0000006, 0x0000006, 0x000001A, 0x0000030 },
    { 0x05, 0x0000016, 0x0000008, 0x0000038, 0x0000032 }, { 0x05, 0x000000C, 0x000000C, 0x0000034, 0x0000060 },
    { 0x06, 0x000002C, 0x0000010, 0x0000070, 0x0000064 }, { 0x06, 0x0000018, 0x0000018, 0x0000068, 0x00000C0 },
    { 0x07, 0x0000058, 0x0000020, 0x00000E0, 0x00000C8 }, { 0x07, 0x0000030, 0x0000030, 0x00000D0, 0x0000180 },
    { 0x08, 0x00000B0, 0x0000040, 0x00001C0, 0x0000190 }, { 0x08, 0x0000060, 0x0000060, 0x00001A0, 0x0000300 },
    { 0x09, 0x0000160, 0x0000080, 0x0000380, 0x0000320 }, { 0x09, 0x00000C0, 0x00000C0, 0x0000340, 0x0000600 },
    { 0x0A, 0x00002C0, 0x0000100, 0x0000700, 0x0000640 }, { 0x0A, 0x0000180, 0x0000180, 0x0000680, 0x0000C00 },
    { 0x0B, 0x0000580, 0x0000200, 0x0000E00, 0x0000C80 }, { 0x0B, 0x0000300, 0x0000300, 0x0000D00, 0x0001800 },
    { 0x0C, 0x0000B00, 0x0000400, 0x0001C00, 0x0001900 }, { 0x0C, 0x0000600, 0x0000600, 0x0001A00, 0x0003000 },
    { 0x0D, 0x0001600, 0x0000800, 0x0003800, 0x0003200 }, { 0x0D, 0x0000C00, 0x0000C00, 0x0003400, 0x0006000 },
    { 0x0E, 0x0002C00, 0x0001000, 0x0007000, 0x0006400 }, { 0x0E, 0x0001800, 0x0001800, 0x0006800, 0x000C000 },
    { 0x0F, 0x0005800, 0x0002000, 0x000E000, 0x000C800 }, { 0x0F, 0x0003000, 0x0003000, 0x000D000, 0x0018000 },
    { 0x10, 0x000B000, 0x0004000, 0x001C000, 0x0019000 }, { 0x10, 0x0006000, 0x0006000, 0x001A000, 0x0030000 },
    { 0x11, 0x0016000, 0x0008000, 0x0038000, 0x0032000 }, { 0x11, 0x000C000, 0x000C000, 0x0034000, 0x0060000 },
    { 0x12, 0x002C000, 0x0010000, 0x0070000, 0x0064000 }, { 0x12, 0x0018000, 0x0018000, 0x0068000, 0x00C0000 },
    { 0x13, 0x0058000, 0x0020000, 0x00E0000, 0x00C8000 }, { 0x13, 0x0030000, 0x0030000, 0x00D0000, 0x0180000 },
    { 0x14, 0x00B0000, 0x0040000, 0x01C0000, 0x0190000 }, { 0x14, 0x0060000, 0x0060000, 0x01A0000, 0x0300000 },
    { 0x15, 0x0160000, 0x0080000, 0x0380000, 0x0320000 }, { 0x15, 0x00C0000, 0x00C0000, 0x0340000, 0x0600000 },
    { 0x16, 0x02C0000, 0x0100000, 0x0700000, 0x0640000 }, { 0x16, 0x0180000, 0x0180000, 0x0680000, 0x0C00000 },
    { 0x17, 0x0580000, 0x0200000, 0x0E00000, 0x0C80000 }, { 0x17, 0x0300000, 0x0300000, 0x0D00000, 0x1800000 },
    { 0x18, 0x0B00000, 0x0400000, 0x1C00000, 0x1900000 }, { 0x18, 0x0600000, 0x0600000, 0x1A00000, 0x3000000 },
    { 0x19, 0x1600000, 0x0800000, 0x3800000, 0x3200000 }, { 0x19, 0x0C00000, 0x0C00000, 0x3400000, 0x6000000 },
    { 0x1A, 0x2C00000, 0x1000000, 0x7000000, 0x6400000 }, { 0x1A, 0x1800000, 0x1800000, 0x6800000, 0xC000000 },
};

static void set_sample_rate_params(TAKDecoder *s, int sample_rate) {
    int shift = sample_rate < 11025 ? 3 : sample_rate < 22050 ? 2 : sample_rate < 44100 ? 1 : 0;
    int q = (int)(((sample_rate + 511LL) >> 9) + 3) & ~3;          /* FFALIGN(.., 4) */
    s->uval = q << shift;
    s->subframe_scale = q << 1;
}

static void decode_lpc(int32_t *coeffs, int mode, int length) {
    int i;
    if (length < 2) return;

    if (mode == 1) {
        unsigned a1 = (unsigned)*coeffs++;
        for (i= 0; i < ((length - 1) >> 1); i++) {
            *coeffs+= a1;
            coeffs[1]+= (unsigned)*coeffs;
            a1 = (unsigned)coeffs[1];
            coeffs+= 2;
        }
        if ((length - 1) & 1) *coeffs+= a1;
    } else if (mode == 2) {
        unsigned a1 = (unsigned)coeffs[1];
        unsigned a2 = a1 + (unsigned)*coeffs;
        coeffs[1] = (int32_t)a2;
        if (length > 2) {
            coeffs+= 2;
            for (i= 0; i < ((length - 2) >> 1); i++) {
                unsigned a3 = (unsigned)*coeffs + a1;
                unsigned a4 = a3 + a2;
                *coeffs = (int32_t)a4;
                a1 = (unsigned)coeffs[1] + a3;
                a2 = a1 + a4;
                coeffs[1] = (int32_t)a2;
                coeffs+= 2;
            }
            if (length & 1) *coeffs+= a1 + a2;
        }
    } else if (mode == 3) {
        unsigned a1 = (unsigned)coeffs[1];
        unsigned a2 = a1 + (unsigned)*coeffs;
        coeffs[1] = (int32_t)a2;
        if (length > 2) {
            unsigned a3 = (unsigned)coeffs[2];
            unsigned a4 = a3 + a1;
            unsigned a5 = a4 + a2;
            coeffs[2] = (int32_t)a5;
            coeffs+= 3;
            for (i= 0; i < length - 3; i++) {
                a3+= (unsigned)*coeffs;
                a4+= a3;
                a5+= a4;
                *coeffs = (int32_t)a5;
                coeffs++;
            }
        }
    }
}

static int decode_segment(TAKDecoder *s, int mode, int32_t *decoded, int len) {
    struct CParam code;
    GB *gb = &s->gb;
    int i;

    if (!mode) { memset(decoded, 0, (size_t)len * sizeof(*decoded)); return 0; }
    if (mode < 0 || mode > (int)ARRAY_ELEMS(xcodes)) return TAK_ERR_INVALID;
    code = xcodes[mode - 1];

    for (i= 0; i < len; i++) {
        unsigned x = gb_get(gb, code.init);
        if (x >= (unsigned)code.escape && gb_get1(gb)) {
            x |= 1u << code.init;
            if (x >= (unsigned)code.aescape) {
                unsigned scale = (unsigned)gb_unary(gb, 1, 9);
                if (scale == 9) {
                    int scale_bits = (int)gb_get(gb, 3);
                    if (scale_bits > 0) {
                        if (scale_bits == 7) {
                            scale_bits+= (int)gb_get(gb, 5);
                            if (scale_bits > 29) return TAK_ERR_INVALID;
                        }
                        scale = gb_get(gb, scale_bits) + 1;
                        x+= (unsigned)code.scale * scale;
                    }
                    x+= (unsigned)code.bias;
                } else x+= (unsigned)code.scale * scale - (unsigned)code.escape;
            } else x -= (unsigned)code.escape;
        }
        decoded[i] = (int32_t)((x >> 1) ^ -(x & 1));
    }
    return 0;
}

static int decode_residues(TAKDecoder *s, int32_t *decoded, int length) {
    GB *gb = &s->gb;
    int i, mode, ret;

    if (length > s->nb_samples) return TAK_ERR_INVALID;

    if (gb_get1(gb)) {
        int wlength = length / s->uval;
        int rval = length - wlength * s->uval;

        if (rval < s->uval / 2) rval+= s->uval;
        else wlength++;
        if (wlength <= 1 || wlength > 128) return TAK_ERR_INVALID;

        s->coding_mode[0] = (int8_t)(mode = (int)gb_get(gb, 6));

        for (i = 1; i < wlength; i++) {
            int c = gb_unary(gb, 1, 6);
            switch (c) {
            case 6: mode = (int)gb_get(gb, 6); break;
            case 5:
            case 4:
            case 3: {
                int sign = (int)gb_get1(gb);          /* mode+= sign ? (1 - c) : (c - 1) */
                mode+= (-sign ^ (c - 1)) + sign;
                break;
            }
            case 2: mode++; break;
            case 1: mode--; break;
            }
            s->coding_mode[i] = (int8_t)mode;
        }

        i= 0;
        while (i < wlength) {
            int len = 0;
            mode = s->coding_mode[i];
            do {
                len+= i >= wlength - 1 ? rval : s->uval;
                i++;
                if (i == wlength) break;
            } while (s->coding_mode[i] == mode);

            if ((ret = decode_segment(s, mode, decoded, len)) < 0) return ret;
            decoded+= len;
        }
    } else {
        mode = (int)gb_get(gb, 6);
        if ((ret = decode_segment(s, mode, decoded, length)) < 0) return ret;
    }
    return 0;
}

static int get_bits_esc4(GB *gb) { return gb_get1(gb) ? (int)gb_get(gb, 4) + 1 : 0; }

static int decode_subframe(TAKDecoder *s, int32_t *decoded, int subframe_size, int prev_subframe_size) {
    GB *gb = &s->gb;
    int x = 0, y, i, j, ret = 0;
    int dshift, size, filter_quant, filter_order;
    int tfilter[MAX_PREDICTORS];

    if (!gb_get1(gb)) return decode_residues(s, decoded, subframe_size);

    filter_order = predictor_sizes[gb_get(gb, 4)];

    if (prev_subframe_size > 0 && gb_get1(gb)) {
        if (filter_order > prev_subframe_size) return TAK_ERR_INVALID;
        decoded -= filter_order;
        subframe_size+= filter_order;
        if (filter_order > subframe_size) return TAK_ERR_INVALID;
    } else {
        int lpc_mode;
        if (filter_order > subframe_size) return TAK_ERR_INVALID;
        lpc_mode = (int)gb_get(gb, 2);
        if (lpc_mode > 2) return TAK_ERR_INVALID;
        if ((ret = decode_residues(s, decoded, filter_order)) < 0) return ret;
        if (lpc_mode) decode_lpc(decoded, lpc_mode, filter_order);
    }

    dshift = get_bits_esc4(gb);
    size = (int)gb_get1(gb) + 6;

    filter_quant = 10;
    if (gb_get1(gb)) {
        filter_quant -= (int)gb_get(gb, 3) + 1;
        if (filter_quant < 3) return TAK_ERR_INVALID;
    }

    if (gb_left(gb) < 2 * 10 + 2 * size) return TAK_ERR_INVALID;

    s->predictors[0] = (int16_t)gb_sget(gb, 10);
    s->predictors[1] = (int16_t)gb_sget(gb, 10);
    s->predictors[2] = (int16_t)(gb_sget(gb, size) * (1 << (10 - size)));
    s->predictors[3] = (int16_t)(gb_sget(gb, size) * (1 << (10 - size)));
    if (filter_order > 4) {
        int tmp = size - (int)gb_get1(gb);
        for (i = 4; i < filter_order; i++) {
            if (!(i & 3)) x = tmp - (int)gb_get(gb, 2);
            s->predictors[i] = (int16_t)(gb_sget(gb, x) * (1 << (10 - size)));
        }
    }

    tfilter[0] = s->predictors[0] * 64;
    for (i = 1; i < filter_order; i++) {
        uint32_t *p1 = (uint32_t *)&tfilter[0];
        uint32_t *p2 = (uint32_t *)&tfilter[i - 1];
        for (j = 0; j < (i + 1) / 2; j++) {
            x = (int)(*p1 + (uint32_t)((int32_t)(s->predictors[i] * *p2 + 256) >> 9));
            *p2+= (uint32_t)((int32_t)(s->predictors[i] * *p1 + 256) >> 9);
            *p1++ = (uint32_t)x;
            p2--;
        }
        tfilter[i] = s->predictors[i] * 64;
    }

    x = 1 << (32 - (15 - filter_quant));
    y = 1 << ((15 - filter_quant) - 1);
    for (i= 0, j = filter_order - 1; i < filter_order / 2; i++, j--) {
        s->filter[j] = (int16_t)(x - ((tfilter[i] + y) >> (15 - filter_quant)));
        s->filter[i] = (int16_t)(x - ((tfilter[j] + y) >> (15 - filter_quant)));
    }

    if ((ret = decode_residues(s, &decoded[filter_order], subframe_size - filter_order)) < 0) return ret;

    for (i= 0; i < filter_order; i++) s->residues[i] = (int16_t)(*decoded++ >> dshift);

    y = (int)ARRAY_ELEMS(s->residues) - filter_order;
    x = subframe_size - filter_order;
    while (x > 0) {
        int tmp = MIN(y, x);

        for (i= 0; i < tmp; i++) {
            int v = 1 << (filter_quant - 1);

            if (filter_order & -16) v+= (unsigned)scalarproduct_int16(&s->residues[i], s->filter, filter_order & -16);
            for (j = filter_order & -16; j < filter_order; j+= 4) {
                v+= s->residues[i + j + 3] * (unsigned)s->filter[j + 3] +
                     s->residues[i + j + 2] * (unsigned)s->filter[j + 2] +
                     s->residues[i + j + 1] * (unsigned)s->filter[j + 1] +
                     s->residues[i + j    ] * (unsigned)s->filter[j    ];
            }
            v = (int)((unsigned)(clip_intp2(v >> filter_quant, 13) * (1 << dshift)) - (unsigned)*decoded);
            *decoded++ = v;
            s->residues[filter_order + i] = (int16_t)(v >> dshift);
        }

        x -= tmp;
        if (x > 0) memcpy(s->residues, &s->residues[y], 2 * filter_order);
    }
    return 0;
}

static int decode_channel(TAKDecoder *s, int chan) {
    GB *gb = &s->gb;
    int32_t *decoded = s->decoded[chan];
    int left = s->nb_samples - 1;
    int i= 0, ret, prev = 0;

    s->sample_shift[chan] = (int8_t)get_bits_esc4(gb);
    if (s->sample_shift[chan] >= s->bps) return TAK_ERR_INVALID;

    *decoded++ = gb_sget(gb, s->bps - s->sample_shift[chan]);
    s->lpc_mode[chan] = (int8_t)gb_get(gb, 2);
    s->nb_subframes = (int)gb_get(gb, 3) + 1;

    if (s->nb_subframes > 1) {
        if (gb_left(gb) < (s->nb_subframes - 1) * 6) return TAK_ERR_INVALID;

        for (; i < s->nb_subframes - 1; i++) {
            int v= (int)gb_get(gb, 6);
            s->subframe_len[i] = (v - prev) * s->subframe_scale;
            if (s->subframe_len[i] <= 0) return TAK_ERR_INVALID;
            left -= s->subframe_len[i];
            prev= v;
        }
        if (left<= 0) return TAK_ERR_INVALID;
    }
    s->subframe_len[i] = left;

    prev = 0;
    for (i= 0; i < s->nb_subframes; i++) {
        if ((ret = decode_subframe(s, decoded, s->subframe_len[i], prev)) < 0) return ret;
        decoded+= s->subframe_len[i];
        prev = s->subframe_len[i];
    }
    return 0;
}

static int decorrelate(TAKDecoder *s, int c1, int c2, int length) {
    GB *gb = &s->gb;
    int32_t *p1 = s->decoded[c1] + (s->dmode > 5);
    int32_t *p2 = s->decoded[c2] + (s->dmode > 5);
    int32_t bp1 = p1[0], bp2 = p2[0], *tp;
    int32_t tb;
    int i, dshift, dfactor;

    length+= s->dmode < 6;

    switch (s->dmode) {
    case 1: decorrelate_ls(p1, p2, length); break;      /* left/side */
    case 2: decorrelate_sr(p1, p2, length); break;      /* side/right */
    case 3: decorrelate_sm(p1, p2, length); break;      /* side/mid */
    case 4:                                             /* side/left with scale factor */
        tp = p1; p1 = p2; p2 = tp;
        tb = bp1; bp1 = bp2; bp2 = tb;
        /* fallthrough */
    case 5:                                             /* side/right with scale factor */
        dshift = get_bits_esc4(gb);
        dfactor = gb_sget(gb, 10);
        decorrelate_sf(p1, p2, length, dshift, dfactor);
        break;
    case 6:
        tp = p1; p1 = p2; p2 = tp;
        /* fallthrough */
    case 7: {
        int length2, order_half, filter_order, dval1, dval2;
        int tmp, x, code_size = 0;

        if (length < 256) return TAK_ERR_INVALID;

        dshift = get_bits_esc4(gb);
        filter_order = 8 << gb_get1(gb);
        dval1 = (int)gb_get1(gb);
        dval2 = (int)gb_get1(gb);

        for (i= 0; i < filter_order; i++) {
            if (!(i & 3)) code_size = 14 - (int)gb_get(gb, 3);
            s->filter[i] = (int16_t)gb_sget(gb, code_size);
        }

        order_half = filter_order / 2;
        length2 = length - (filter_order - 1);

        if (dval1) for (i= 0; i < order_half; i++) p1[i] = (int32_t)((uint32_t)p1[i] + (uint32_t)p2[i]);          /* beginning samples */
        if (dval2) for (i = length2 + order_half; i < length; i++) p1[i] = (int32_t)((uint32_t)p1[i] + (uint32_t)p2[i]);  /* ending samples */

        for (i= 0; i < filter_order; i++) s->residues[i] = (int16_t)(*p2++ >> dshift);

        p1+= order_half;
        x = (int)ARRAY_ELEMS(s->residues) - filter_order;
        for (; length2 > 0; length2 -= tmp) {
            tmp = MIN(length2, x);

            for (i= 0; i < tmp - (tmp == length2); i++) s->residues[filter_order + i] = (int16_t)(*p2++ >> dshift);

            for (i= 0; i < tmp; i++) {
                int v = 1 << 9;

                if (filter_order == 16) {
                    v+= scalarproduct_int16(&s->residues[i], s->filter, filter_order);
                } else {
                    v+= s->residues[i + 7] * s->filter[7] + s->residues[i + 6] * s->filter[6] +
                         s->residues[i + 5] * s->filter[5] + s->residues[i + 4] * s->filter[4] +
                         s->residues[i + 3] * s->filter[3] + s->residues[i + 2] * s->filter[2] +
                         s->residues[i + 1] * s->filter[1] + s->residues[i    ] * s->filter[0];
                }

                v = (int)((unsigned)clip_intp2(v >> 10, 13) * (1U << dshift) - (unsigned)*p1);
                *p1++ = v;
            }

            memmove(s->residues, &s->residues[tmp], 2 * filter_order);
        }
        break;
    }
    }

    if (s->dmode > 0 && s->dmode < 6) { p1[0] = bp1; p2[0] = bp2; }
    return 0;
}

TAKDecoder *tak_decoder_new(void) {
    TAKDecoder *d = (TAKDecoder *)calloc(1, sizeof(*d));
    return d;
}

void tak_decoder_free(TAKDecoder *d) {
    if (!d) return;
    free(d->decode_buffer);
    free(d);
}

void tak_decoder_set_streaminfo(TAKDecoder *d, const TAKStreamInfo *si) { d->ti = *si; }

int tak_decode_frame(TAKDecoder *s, const uint8_t *buf, size_t size, int flags, TAKFrame *out) {
    GB *gb = &s->gb;
    int chan, i, ret, hsize, channels;
    size_t need, stride;

    if (size < TAK_MIN_FRAME_HEADER_BYTES) return TAK_ERR_INVALID;
    gb_init(gb, buf, size);

    if ((ret = decode_frame_header(gb, &s->ti)) < 0) return ret;

    hsize = (int)(gb->pos / 8);
    if ((flags & TAK_FLAG_CHECK_CRC) && tak_check_crc(buf, (size_t)hsize)) return TAK_ERR_CRC;

    if (s->ti.codec != TAK_CODEC_MONO_STEREO && s->ti.codec != TAK_CODEC_MULTICHANNEL) return TAK_ERR_UNSUPPORTED;
    if (s->ti.data_type) return TAK_ERR_UNSUPPORTED;
    if (s->ti.codec == TAK_CODEC_MONO_STEREO && s->ti.channels > 2) return TAK_ERR_INVALID;
    if (s->ti.channels > 6) return TAK_ERR_UNSUPPORTED;
    if (s->ti.frame_samples <= 0) return TAK_ERR_INVALID;
    if (s->ti.bps != 8 && s->ti.bps != 16 && s->ti.bps != 24) return TAK_ERR_UNSUPPORTED;

    s->bps = s->ti.bps;
    set_sample_rate_params(s, s->ti.sample_rate);
    channels = s->ti.channels;
    s->nb_samples = s->ti.last_frame_samples ? s->ti.last_frame_samples : s->ti.frame_samples;

    stride = (size_t)s->nb_samples + 16;
    need = stride * (size_t)channels;
    if (need > s->decode_buffer_size) {
        free(s->decode_buffer);
        s->decode_buffer = (int32_t *)calloc(need, sizeof(int32_t));
        if (!s->decode_buffer) { s->decode_buffer_size = 0; return TAK_ERR_NOMEM; }
        s->decode_buffer_size = need;
    }
    for (chan = 0; chan < channels; chan++) s->decoded[chan] = s->decode_buffer + stride * (size_t)chan;

    if (s->nb_samples < 16) {
        for (chan = 0; chan < channels; chan++) {
            int32_t *decoded = s->decoded[chan];
            for (i= 0; i < s->nb_samples; i++) decoded[i] = gb_sget(gb, s->bps);
        }
    } else {
        if (s->ti.codec == TAK_CODEC_MONO_STEREO) {
            for (chan = 0; chan < channels; chan++) if ((ret = decode_channel(s, chan))) return ret;

            if (channels == 2) {
                s->nb_subframes = (int)gb_get1(gb) + 1;
                if (s->nb_subframes > 1) s->subframe_len[1] = (int)gb_get(gb, 6);

                s->dmode = (int8_t)gb_get(gb, 3);
                if ((ret = decorrelate(s, 0, 1, s->nb_samples - 1))) return ret;
            }
        } else {
            if (gb_get1(gb)) {
                int ch_mask = 0;

                chan = (int)gb_get(gb, 4) + 1;
                if (chan > channels) return TAK_ERR_INVALID;

                for (i= 0; i < chan; i++) {
                    int nbit = (int)gb_get(gb, 4);

                    if (nbit >= channels) return TAK_ERR_INVALID;
                    if (ch_mask & 1 << nbit) return TAK_ERR_INVALID;

                    s->mcdparams[i].present = (int8_t)gb_get1(gb);
                    if (s->mcdparams[i].present) {
                        s->mcdparams[i].index = (int8_t)gb_get(gb, 2);
                        s->mcdparams[i].chan2 = (int8_t)gb_get(gb, 4);
                        if (s->mcdparams[i].chan2 >= channels) return TAK_ERR_INVALID;
                        if (s->mcdparams[i].index == 1) {
                            if (nbit == s->mcdparams[i].chan2 || (ch_mask & 1 << s->mcdparams[i].chan2)) return TAK_ERR_INVALID;
                            ch_mask |= 1 << s->mcdparams[i].chan2;
                        } else if (!(ch_mask & 1 << s->mcdparams[i].chan2)) return TAK_ERR_INVALID;
                    }
                    s->mcdparams[i].chan1 = (int8_t)nbit;
                    ch_mask |= 1 << nbit;
                }
                if (ch_mask != (1 << channels) - 1) return TAK_ERR_UNSUPPORTED;   /* channel list not covering all channels */
            } else {
                chan = channels;
                for (i= 0; i < chan; i++) { s->mcdparams[i].present = 0; s->mcdparams[i].chan1 = (int8_t)i; }
            }

            for (i= 0; i < chan; i++) {
                if (s->mcdparams[i].present && s->mcdparams[i].index == 1)
                    if ((ret = decode_channel(s, s->mcdparams[i].chan2))) return ret;

                if ((ret = decode_channel(s, s->mcdparams[i].chan1))) return ret;

                if (s->mcdparams[i].present) {
                    s->dmode = mc_dmodes[s->mcdparams[i].index];
                    if ((ret = decorrelate(s, s->mcdparams[i].chan2, s->mcdparams[i].chan1, s->nb_samples - 1))) return ret;
                }
            }
        }

        for (chan = 0; chan < channels; chan++) {
            int32_t *decoded = s->decoded[chan];

            if (s->lpc_mode[chan]) decode_lpc(decoded, s->lpc_mode[chan], s->nb_samples);
            if (s->sample_shift[chan] > 0)
                for (i= 0; i < s->nb_samples; i++) decoded[i] = (int32_t)((uint32_t)decoded[i] * (1U << s->sample_shift[chan]));
        }
    }

    gb_align(gb);
    gb_skip(gb, 24);
    if (gb_left(gb) < 0) return TAK_ERR_INVALID;       /* truncated frame */

    ret = (int)(gb->pos / 8);
    if ((flags & TAK_FLAG_CHECK_CRC) && tak_check_crc(buf + hsize, (size_t)(ret - hsize))) return TAK_ERR_CRC;

    if (out) {
        int pc = 0;
        for (i= 0; i < 18; i++) pc+= (s->ti.ch_mask >> i) & 1;
        out->nb_samples = s->nb_samples;
        out->channels = channels;
        out->bps = s->bps;
        out->sample_rate = s->ti.sample_rate;
        out->ch_mask = pc == channels ? s->ti.ch_mask : 0;
        for (chan = 0; chan < TAK_MAX_CHANNELS; chan++) out->planes[chan] = chan < channels ? s->decoded[chan] : NULL;
    }
    return ret;
}

/* ------------------------------------------------------------------ */

size_t tak_pcm_size(const TAKFrame *f) { return (size_t)f->nb_samples * (size_t)f->channels * (size_t)(f->bps / 8); }

void tak_frame_to_pcm(const TAKFrame *f, uint8_t *out) {
    int i, c;
    for (i= 0; i < f->nb_samples; i++) {
        for (c = 0; c < f->channels; c++) {
            uint32_t v = (uint32_t)f->planes[c][i];
            if (f->bps == 8) *out++ = (uint8_t)(v + 0x80u);
            else {
                *out++ = (uint8_t)v;
                *out++ = (uint8_t)(v >> 8);
                if (f->bps == 24) *out++ = (uint8_t)(v >> 16);
            }
        }
    }
}
