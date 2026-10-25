// SPDX-License-Identifier: Apache-2.0
#include "drm_audio.h"
#include "../../dab/src/aac_enc.h"
#include "drm_text.h"
#include <stdlib.h>
#include <string.h>

struct drm_audio {
    aacenc *enc;
    int super, mono;
};

drm_audio *drm_audio_open(int super_bytes, int bandwidth_hz, int mono){ return drm_audio_open_sr(super_bytes, bandwidth_hz, mono, 48000); }

drm_audio *drm_audio_open_sr(int super_bytes, int bandwidth_hz, int mono, int sample_rate){
    if (super_bytes < DRMA_OVERHEAD + DRMA_FRAMES * 20) return NULL;
    drm_audio *a = calloc(1, sizeof *a);
    if (!a) return NULL;
    a->mono = mono != 0;
    a->enc = aacenc_open(sample_rate, mono ? 1 : 2, bandwidth_hz);
    if (!a->enc){
        free(a);
        return NULL;
    }
    aacenc_set_drm(a->enc);
    a->super = super_bytes;
    return a;
}

void drm_audio_close(drm_audio *a){
    if (!a) return;
    aacenc_close(a->enc);
    free(a);
}

int drm_audio_superframe(drm_audio *a, const float *pcm, uint8_t *out){
    static uint8_t frames[DRMA_FRAMES][DRMA_MAXF];
    int len[DRMA_FRAMES];
    uint8_t crc[DRMA_FRAMES];
    const int avail = a->super - DRMA_OVERHEAD;
    int used = 0;
    for (int f = 0; f < DRMA_FRAMES; f++){
        const int left = DRMA_FRAMES - f, remaining = avail - used;
        int target = remaining / left, maxb = remaining - (left - 1) * 24; // an empty frame is about 13 bytes
        if (maxb > 900) maxb = 900;
        if (f < DRMA_FRAMES - 1){ // the borders have 12 bits: the first nine frames together must stay below 4096 bytes
            const int cap = DRMA_MAXBORDER - used - (DRMA_FRAMES - 2 - f) * 24;
            if (maxb > cap) maxb = cap;
        }
        if (target > maxb) target = maxb;
        const float *in = pcm + (size_t)f * DRMA_SAMPLES * 2;
        if (a->mono){
            static float m[DRMA_SAMPLES];
            for (int i = 0; i < DRMA_SAMPLES; i++) m[i] = 0.5f * (in[2 * i] + in[2 * i + 1]);
            in = m;
        }
        int n = aacenc_frame_drm(a->enc, in, target, maxb, frames[f], &crc[f]);
        if (n < 0 || n > maxb) return -1;
        len[f] = n;
        used += n;
    }
    // what is left over goes as zero bytes behind the data of the frames (a decoder reads only what the frame itself says)
    // (all of it behind the last frame, whose end needs no border)
    const int pad = avail - used;
    if (len[DRMA_FRAMES - 1] + pad > DRMA_MAXF) return -1;
    memset(frames[DRMA_FRAMES - 1] + len[DRMA_FRAMES - 1], 0, (size_t)pad);
    len[DRMA_FRAMES - 1] += pad;
    // header: the frame borders (cumulative bytes) of frames 0..8, 12 bits each, then 4 spare bits
    memset(out, 0, (size_t)a->super);
    int bit = 0, border = 0;
    for (int f = 0; f < DRMA_FRAMES - 1; f++){
        border += len[f];
        for (int i = 11; i >= 0; i--, bit++)
            if ((border >> i) & 1) out[bit >> 3] |= (uint8_t)(0x80u >> (bit & 7));
    }
    int pos = DRMA_HEADER;
    for (int f = 0; f < DRMA_FRAMES; f++) out[pos++] = crc[f];
    for (int f = 0; f < DRMA_FRAMES; f++){
        memcpy(out + pos, frames[f], (size_t)len[f]);
        pos += len[f];
    }
    return pos == a->super ? 0 : -1;
}

void drm_audio_logical(const uint8_t *super, int pb, struct drm_text *text, uint8_t *lf0, uint8_t *lf1){
    if (!text){
        memcpy(lf0, super, (size_t)pb);
        memcpy(lf1, super + pb, (size_t)pb);
        return;
    }
    const int n = pb - DRMT_PIECE;
    memcpy(lf0, super, (size_t)n);
    drm_text_next(text, lf0 + n);
    memcpy(lf1, super + n, (size_t)n);
    drm_text_next(text, lf1 + n);
}

int drm_audio_parse(const uint8_t *super, int super_bytes, uint8_t frames[DRMA_FRAMES][DRMA_MAXF], int len[DRMA_FRAMES]){
    const int avail = super_bytes - DRMA_OVERHEAD;
    int border[DRMA_FRAMES + 1] = { 0 };
    for (int f = 0; f < DRMA_FRAMES - 1; f++){
        int v = 0;
        for (int i = 0; i < 12; i++){
            const int bit = f * 12 + i;
            v = (v << 1) | ((super[bit >> 3] >> (7 - (bit & 7))) & 1);
        }
        border[f + 1] = v;
    }
    border[DRMA_FRAMES] = avail;
    for (int f = 0; f < DRMA_FRAMES; f++){
        len[f] = border[f + 1] - border[f];
        if (len[f] < 0 || len[f] > DRMA_MAXF - 1) return -1;
        frames[f][0] = super[DRMA_HEADER + f];
        memcpy(frames[f] + 1, super + DRMA_OVERHEAD + border[f], (size_t)len[f]);
        len[f]++; // the CRC byte in front
    }
    return DRMA_FRAMES;
}
