/*
 * Standalone TAK (Tom's lossless Audio Kompressor) decoder, portable C.
 * Based on FFmpeg libavcodec (tak.c, takdec.c, takdsp.c) by Paul B Mahol.
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 */
#ifndef TAKDEC_H
#define TAKDEC_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TAK_MAX_CHANNELS          16
#define TAK_MIN_FRAME_HEADER_BYTES 8

enum { TAK_ERR_INVALID = -1, TAK_ERR_UNSUPPORTED = -2, TAK_ERR_NOMEM = -3, TAK_ERR_CRC = -4 };
enum { TAK_FLAG_CHECK_CRC = 1 };   /* verify header and frame CRC24 */

enum TAKCodecType { TAK_CODEC_MONO_STEREO = 2, TAK_CODEC_MULTICHANNEL = 4 };

typedef struct TAKStreamInfo {
    int      flags;
    int      codec;               /* enum TAKCodecType */
    int      data_type;
    int      sample_rate;
    int      channels;
    int      bps;                 /* 8, 16 or 24 */
    int      frame_num;
    int      frame_samples;
    int      last_frame_samples;
    uint32_t ch_mask;             /* WAVE_FORMAT_EXTENSIBLE speaker mask, 0 = unknown */
    int64_t  samples;             /* total samples per channel (streaminfo only) */
} TAKStreamInfo;

/* Decoded frame. Planar samples, signed, native bps (8-bit is NOT biased).
 * Valid until the next tak_decode_frame() or tak_decoder_free(). */
typedef struct TAKFrame {
    int      nb_samples;
    int      channels;
    int      bps;
    int      sample_rate;
    uint32_t ch_mask;
    int32_t *planes[TAK_MAX_CHANNELS];
} TAKFrame;

typedef struct TAKDecoder TAKDecoder;

TAKDecoder *tak_decoder_new(void);
void        tak_decoder_free(TAKDecoder *d);

/* Parse the STREAMINFO metadata payload (without block header and CRC). */
int tak_parse_streaminfo(TAKStreamInfo *si, const uint8_t *buf, size_t size);

/* Optional: seed the decoder with container streaminfo so frames without
 * an embedded header info block can be decoded. */
void tak_decoder_set_streaminfo(TAKDecoder *d, const TAKStreamInfo *si);

/* Decode one frame. Returns the number of bytes consumed (the frame size)
 * or a negative TAK_ERR_*. */
int tak_decode_frame(TAKDecoder *d, const uint8_t *buf, size_t size, int flags, TAKFrame *out);

/* Offset of the next valid frame header (sync + header + header CRC) or -1. */
long tak_find_frame_header(const uint8_t *buf, size_t size);

/* CRC24 check: last 3 bytes of buf are the CRC. Returns 0 if OK. */
int tak_check_crc(const uint8_t *buf, size_t size);

/* Interleaved little-endian PCM: 8-bit unsigned, 16-bit, 24-bit packed. */
size_t tak_pcm_size(const TAKFrame *f);
void   tak_frame_to_pcm(const TAKFrame *f, uint8_t *out);

#ifdef __cplusplus
}
#endif

#endif /* TAKDEC_H */
