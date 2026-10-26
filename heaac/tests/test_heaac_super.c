// SPDX-License-Identifier: Apache-2.0
// Test tool (not part of the product): audio super frames with AAC + SBR through a DRM-capable fdk-aac decoder.
//   test_heaac_super <in.f32 stereo 48 kHz> <out.f32 stereo 48 kHz> <super bytes> <start_freq> <stop_freq> [mono=0]
#include "../src/heaac_audio.h"
#include "../../drm/src/drm_audio.h"
#include <aacdecoder_lib.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int main(int argc, char **argv){
    if (argc < 6) return 2;
    FILE *fi = fopen(argv[1], "rb"), *fo = fopen(argv[2], "wb");
    const int sb = atoi(argv[3]), mono = argc > 6 && atoi(argv[6]);
    heaac_audio *a = heaac_audio_open(sb, mono, atoi(argv[4]), atoi(argv[5]));
    if (!fi || !fo || !a){ fprintf(stderr, "open\n"); return 2; }
    HANDLE_AACDECODER d = aacDecoder_Open(TT_DRM, 3);
    UCHAR t9[2] = { (UCHAR)(mono ? 0x23 : 0x33), 0x80 }, *p9 = t9; UINT l9 = 2;
    printf("config 0x%X, crossover %d Hz\n", aacDecoder_ConfigRaw(d, &p9, &l9), heaac_audio_crossover_hz(a));
    static float pcm[HEAAC_SUPER_SAMPLES * 2];
    static uint8_t super[8000], fr[DRMA_FRAMES][DRMA_MAXF];
    static INT_PCM out[8192];
    int len[DRMA_FRAMES];
    long nsf = 0, bad = 0;
    while (fread(pcm, sizeof(float), HEAAC_SUPER_SAMPLES * 2, fi) == HEAAC_SUPER_SAMPLES * 2){
        if (heaac_audio_superframe(a, pcm, super)){ fprintf(stderr, "super frame %ld: encoder failed\n", nsf); return 1; }
        if (drm_audio_parse(super, sb, fr, len) != DRMA_FRAMES){ fprintf(stderr, "parse failed\n"); return 1; }
        for (int f = 0; f < DRMA_FRAMES; f++){
            UCHAR *p = fr[f]; UINT sz = (UINT)len[f], valid = sz;
            AAC_DECODER_ERROR r = aacDecoder_Fill(d, &p, &sz, &valid);
            if (r == AAC_DEC_OK) r = aacDecoder_DecodeFrame(d, out, 8192, 0);
            if (r != AAC_DEC_OK){ bad++; if (bad < 6) fprintf(stderr, "super %ld frame %d (len %d): decoder 0x%X\n", nsf, f, len[f], r); memset(out, 0, sizeof out); }
            CStreamInfo *si = aacDecoder_GetStreamInfo(d);
            const int ns = si->frameSize * si->numChannels;
            for (int i = 0; i < ns; i++){
                float v = out[i] / 32768.0f;
                fwrite(&v, 4, 1, fo);
                if (si->numChannels == 1) fwrite(&v, 4, 1, fo);
            }
        }
        nsf++;
    }
    {
        CStreamInfo *si = aacDecoder_GetStreamInfo(d);
        printf("stream: aot %d ext aot %d, flags 0x%X (SBR present %d), %d Hz, core %d Hz\n", si->aot, si->extAot, si->flags,
               (si->flags & AC_SBR_PRESENT) != 0, si->sampleRate, si->aacSampleRate);
    }
    printf("%ld super frames, %ld decode errors\n", nsf, bad);
    return bad != 0;
}
