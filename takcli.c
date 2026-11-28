/*
Copyright 2026, liilliil <haiku@liilliil.net>
All rights reserved. Distributed under the terms of the LGPL license.
takcli: decode a .tak file to WAV using the standalone TAK decoder.
usage: takcli [-c] input.tak output.wav
 -c   verify header/frame CRC24*/
#include "takdec.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint32_t rl24(const uint8_t *p) { return p[0] | p[1] << 8 | (uint32_t)p[2] << 16; }
static uint32_t rl32(const uint8_t *p) { return rl24(p) | (uint32_t)p[3] << 24; }
static void wl16(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void wl32(uint8_t *p, uint32_t v) { wl16(p, v); wl16(p + 2, v >> 16); }

static uint8_t *read_file(const char *name, size_t *size) {
    FILE *f = fopen(name, "rb");
    uint8_t *buf;
    long n;
    if (!f) return NULL;
    if (fseek(f, 0, SEEK_END) || (n = ftell(f)) < 0 || fseek(f, 0, SEEK_SET)) { fclose(f); return NULL; }
    buf = (uint8_t *)malloc((size_t)n + 1);
    if (!buf || fread(buf, 1, (size_t)n, f) != (size_t)n) { free(buf); fclose(f); return NULL; }
    fclose(f);
    *size = (size_t)n;
    return buf;
}

/* WAV header: RIFF/WAVE, fmt (PCM or EXTENSIBLE), data. Returns header size. */
static size_t wav_header(uint8_t *h, const TAKFrame *f, uint32_t data_bytes) {
    int ext = f->channels > 2 || f->bps > 16;
    uint32_t fmt_len = ext ? 40 : 16, ba = (uint32_t)(f->channels * (f->bps / 8));
    uint8_t *p = h;

    memcpy(p, "RIFF", 4); wl32(p + 4, 4 + 8 + fmt_len + 8 + data_bytes); memcpy(p + 8, "WAVEfmt ", 8); wl32(p + 16, fmt_len);
    p += 20;
    wl16(p, ext ? 0xFFFE : 1); wl16(p + 2, (uint32_t)f->channels);
    wl32(p + 4, (uint32_t)f->sample_rate); wl32(p + 8, (uint32_t)f->sample_rate * ba);
    wl16(p + 12, ba); wl16(p + 14, (uint32_t)f->bps);
    p += 16;
    if (ext) {
        static const uint8_t pcm_guid[16] = { 1, 0, 0, 0, 0, 0, 0x10, 0, 0x80, 0, 0, 0xAA, 0, 0x38, 0x9B, 0x71 };
        wl16(p, 22); wl16(p + 2, (uint32_t)f->bps); wl32(p + 4, f->ch_mask);
        memcpy(p + 8, pcm_guid, 16);
        p += 24;
    }
    memcpy(p, "data", 4); wl32(p + 4, data_bytes);
    return (size_t)(p + 8 - h);
}

int main(int argc, char **argv) {
    int flags = 0, argi = 1, have_info = 0, wrote_hdr = 0;
    const uint8_t *buf;
    uint8_t *file, *pcm = NULL, hdr[80];
    size_t size, pos = 4, end, pcm_cap = 0, hdr_len = 0;
    uint64_t data_bytes = 0;
    TAKStreamInfo si;
    TAKDecoder *dec;
    TAKFrame fr;
    FILE *out;
    long frames = 0, skipped = 0;

    if (argc > 1 && !strcmp(argv[1], "-c")) { flags |= TAK_FLAG_CHECK_CRC; argi++; }
    if (argc - argi != 2) { fprintf(stderr, "usage: %s [-c] input.tak output.wav\n", argv[0]); return 2; }

    file = read_file(argv[argi], &size);
    if (!file) { fprintf(stderr, "cannot read %s\n", argv[argi]); return 1; }
    buf = file;
    if (size < 8 || memcmp(buf, "tBaK", 4)) { fprintf(stderr, "not a TAK file\n"); return 1; }

    /* metadata blocks: type(1) size(3, includes the 3 CRC bytes) payload */
    for (;;) {
        unsigned type;
        size_t bsize;
        if (pos + 4 > size) { fprintf(stderr, "no END metadata block\n"); return 1; }
        type = buf[pos] & 0x7F;
        bsize = rl24(buf + pos + 1);
        pos += 4;
        if (type == 0) break;                                     /* END: frames follow */
        if (bsize > size - pos) { fprintf(stderr, "truncated metadata\n"); return 1; }
        if (type == 1 && bsize > 3 && !tak_parse_streaminfo(&si, buf + pos, bsize - 3)) have_info = 1;
        pos += bsize;
    }

    /* data ends before an APEv2 tag, if any */
    end = size;
    if (size - pos >= 32 && !memcmp(buf + size - 32, "APETAGEX", 8)) {
        size_t tag = rl32(buf + size - 32 + 12) + (rl32(buf + size - 32 + 20) & 0x80000000u ? 32 : 0);
        if (tag >= 32 && tag <= size - pos) end = size - tag;
    }

    dec = tak_decoder_new();
    out = fopen(argv[argi + 1], "wb");
    if (!dec || !out) { fprintf(stderr, "cannot open output\n"); return 1; }
    if (have_info) tak_decoder_set_streaminfo(dec, &si);

    while (pos + TAK_MIN_FRAME_HEADER_BYTES <= end) {
        int n;
        size_t psize;
        if (buf[pos] != 0xFF || buf[pos + 1] != 0xA0) {
            long off = tak_find_frame_header(buf + pos, end - pos);
            if (off < 0) break;
            skipped += off;
            pos += (size_t)off;
        }
        n = tak_decode_frame(dec, buf + pos, end - pos, flags, &fr);
        if (n < 0) {
            long off = tak_find_frame_header(buf + pos + 1, end - pos - 1);
            fprintf(stderr, "frame at %lu: error %d, resync\n", (unsigned long)pos, n);
            if (off < 0) break;
            skipped += off + 1;
            pos += (size_t)off + 1;
            continue;
        }
        if (!wrote_hdr) {
            hdr_len = wav_header(hdr, &fr, 0);
            fwrite(hdr, 1, hdr_len, out);
            wrote_hdr = 1;
        }
        psize = tak_pcm_size(&fr);
        if (psize > pcm_cap) { free(pcm); pcm = (uint8_t *)malloc(psize); pcm_cap = psize; if (!pcm) return 1; }
        tak_frame_to_pcm(&fr, pcm);
        fwrite(pcm, 1, psize, out);
        data_bytes += psize;
        frames++;
        pos += (size_t)n;
    }

    if (wrote_hdr) {                                              /* patch sizes */
        uint32_t d = data_bytes > 0xFFFFFFFFu - 100 ? 0xFFFFFFFFu - 100 : (uint32_t)data_bytes;
        wav_header(hdr, &fr, d);
        fseek(out, 0, SEEK_SET);
        fwrite(hdr, 1, hdr_len, out);
    }
    fclose(out);
    fprintf(stderr, "%ld frames, %llu bytes of PCM%s\n", frames, (unsigned long long)data_bytes, skipped ? " (some data skipped)" : "");
    tak_decoder_free(dec);
    free(pcm);
    free(file);
    return wrote_hdr ? 0 : 1;
}
