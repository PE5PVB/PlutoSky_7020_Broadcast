// SPDX-License-Identifier: Apache-2.0
#include "heaac_audio.h"
#include "sbr_enc.h"
#include "../../dab/src/aac_enc.h"
#include "../../drm/src/drm_audio.h"
#include <stdlib.h>
#include <string.h>

struct heaac_audio {
    aacenc *enc;
    sbr_enc *sbr;
    int super, mono;
};

heaac_audio *heaac_audio_open(int super_bytes, int mono, int start_freq, int stop_freq){
    if (super_bytes < DRMA_OVERHEAD + DRMA_FRAMES * 30) return NULL;
    heaac_audio *a = calloc(1, sizeof *a);
    if (!a) return NULL;
    a->mono = mono != 0;
    a->super = super_bytes;
    sbr_cfg cfg = { a->mono ? 1 : 2, start_freq, stop_freq, 1, 8 };
    a->sbr = sbr_enc_open(&cfg);
    if (a->sbr) a->enc = aacenc_open(24000, a->mono ? 1 : 2, sbr_enc_crossover_hz(a->sbr));
    if (!a->sbr || !a->enc){
        heaac_audio_close(a);
        return NULL;
    }
    aacenc_set_drm(a->enc);
    return a;
}

void heaac_audio_close(heaac_audio *a){
    if (!a) return;
    if (a->enc) aacenc_close(a->enc);
    if (a->sbr) sbr_enc_close(a->sbr);
    free(a);
}

int heaac_audio_crossover_hz(const heaac_audio *a) { return sbr_enc_crossover_hz(a->sbr); }

int heaac_audio_superframe(heaac_audio *a, const float *pcm, uint8_t *out){
    static uint8_t frames[DRMA_FRAMES][DRMA_MAXF];
    static float in[SBR_OUT_SAMPLES * 2], core[SBR_CORE_SAMPLES * 2];
    static uint8_t sb[SBR_MAX_BITS];
    int len[DRMA_FRAMES];
    uint8_t crc[DRMA_FRAMES];
    const int avail = a->super - DRMA_OVERHEAD, ch = a->mono ? 1 : 2;
    int used = 0;
    for (int f = 0; f < DRMA_FRAMES; f++){
        const float *src = pcm + (size_t)f * SBR_OUT_SAMPLES * 2;
        if (a->mono)
            for (int i = 0; i < SBR_OUT_SAMPLES; i++) in[i] = 0.5f * (src[2 * i] + src[2 * i + 1]);
        else
            memcpy(in, src, sizeof(float) * SBR_OUT_SAMPLES * 2);
        int nb = 0;
        sbr_enc_frame(a->sbr, in, core, sb, &nb, f == 0);
        const int sbytes = (nb + 7) / 8;
        const int left = DRMA_FRAMES - f, remaining = avail - used;
        int target = remaining / left, maxb = remaining - (left - 1) * 40; // a frame is at least about 40 bytes with its SBR data
        if (maxb > 900) maxb = 900;
        if (f < DRMA_FRAMES - 1){ // the borders have 12 bits: the first nine frames together stay below 4096 bytes
            const int cap = DRMA_MAXBORDER - used - (DRMA_FRAMES - 2 - f) * 40;
            if (maxb > cap) maxb = cap;
        }
        if (target > maxb) target = maxb;
        uint8_t aac[DRMA_MAXF];
        const int n = aacenc_frame_drm(a->enc, core, target - sbytes, maxb - sbytes, aac, &crc[f]);
        if (n < 0 || n + sbytes > maxb) return -1;
        int flen = n + sbytes;
        if (f == DRMA_FRAMES - 1) flen = avail - used; // what is left over: zero bytes between the AAC data and the SBR data
        if (flen > DRMA_MAXF || flen < n + sbytes) return -1;
        memset(frames[f], 0, (size_t)flen);
        memcpy(frames[f], aac, (size_t)n);
        for (int i = 0; i < nb; i++) // the first SBR bit is the last bit of the frame
            if (sb[i]){
                const int pos = flen * 8 - 1 - i;
                frames[f][pos >> 3] |= (uint8_t)(1u << (7 - (pos & 7)));
            }
        len[f] = flen;
        used += flen;
    }
    (void)ch;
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
