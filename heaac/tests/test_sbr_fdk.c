// SPDX-License-Identifier: Apache-2.0
// Test tool (not part of the product): our AAC core + SBR in DRM frames through a DRM-capable fdk-aac decoder (a local test tool only).
//   test_sbr_fdk <in.f32 stereo 48 kHz> <out.f32 stereo 48 kHz> <start_freq> <stop_freq> <frame bytes> [lo_res=1] [noise=8] [gain steps=0]
// Every frame: SBR payload, AAC core encoded with what is left of the byte budget, the SBR bits written backwards into the end of the
// frame, the CRC byte in front; the decoder gets [crc][frame].
#include "../../dab/src/aac_enc.h"
#include "../src/sbr_enc.h"
#include <aacdecoder_lib.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int main(int argc, char **argv){
    if (argc < 6) return 2;
    FILE *fi = fopen(argv[1], "rb"), *fo = fopen(argv[2], "wb");
    sbr_cfg cfg = { 2, atoi(argv[3]), atoi(argv[4]), argc > 6 ? atoi(argv[6]) : 1, argc > 7 ? atoi(argv[7]) : 8 };
    const int fbytes = atoi(argv[5]);
    sbr_enc *se = sbr_enc_open(&cfg);
    if (!fi || !fo || !se){ fprintf(stderr, "open\n"); return 2; }
    if (argc > 8) sbr_enc_set_gain_steps(se, atoi(argv[8]));
    aacenc *ae = aacenc_open(24000, 2, sbr_enc_crossover_hz(se));
    aacenc_set_drm(ae);
    HANDLE_AACDECODER d = aacDecoder_Open(TT_DRM, 3);
    UCHAR t9[2] = { 0x33, 0x00 }, *p9 = t9; UINT l9 = 2; // AAC, SBR, stereo, 24 kHz core
    printf("config 0x%X, k0 %d (%d Hz)\n", aacDecoder_ConfigRaw(d, &p9, &l9), sbr_enc_k0(se), sbr_enc_crossover_hz(se));
    static float in[SBR_OUT_SAMPLES * 2], core[SBR_CORE_SAMPLES * 2];
    static uint8_t sb[SBR_MAX_BITS], aac[4000], frame[4000];
    static INT_PCM out[8192];
    long nf = 0, bad = 0, sbits = 0, abytes = 0;
    while (fread(in, sizeof(float), SBR_OUT_SAMPLES * 2, fi) == SBR_OUT_SAMPLES * 2){
        int nb = 0;
        sbr_enc_frame(se, in, core, sb, &nb, nf % 10 == 0);
        const int sbytes = (nb + 7) / 8;
        uint8_t crc = 0;
        int n = aacenc_frame_drm(ae, core, fbytes - sbytes, fbytes - sbytes, aac, &crc);
        if (n < 0 || n + sbytes > fbytes){ fprintf(stderr, "frame %ld: core %d + sbr %d > %d\n", nf, n, sbytes, fbytes); return 1; }
        const int len = fbytes;
        memset(frame + 1, 0, (size_t)len);
        memcpy(frame + 1, aac, (size_t)n);
        for (int i = 0; i < nb; i++)
            if (sb[i]){
                const int pos = len * 8 - 1 - i;
                frame[1 + (pos >> 3)] |= (uint8_t)(1u << (7 - (pos & 7)));
            }
        frame[0] = crc;
        UCHAR *p = frame; UINT sz = (UINT)len + 1, valid = sz;
        AAC_DECODER_ERROR r = aacDecoder_Fill(d, &p, &sz, &valid);
        if (r == AAC_DEC_OK) r = aacDecoder_DecodeFrame(d, out, 8192, 0);
        if (r != AAC_DEC_OK){ bad++; if (bad < 6) fprintf(stderr, "frame %ld: decoder 0x%X\n", nf, r); memset(out, 0, sizeof out); }
        CStreamInfo *si = aacDecoder_GetStreamInfo(d);
        const int ns = si->frameSize * si->numChannels;
        for (int i = 0; i < ns; i++){ float v = out[i] / 32768.0f; fwrite(&v, 4, 1, fo); }
        if (nf == 5) printf("decoder: %d Hz, %d channels, %d samples per frame\n", si->sampleRate, si->numChannels, si->frameSize);
        sbits += nb; abytes += n;
        nf++;
    }
    printf("%ld frames, %ld decode errors; SBR %.1f bits per frame (%.2f kbit/s), AAC %.1f bytes per frame\n", nf, bad, (double)sbits / nf,
           (double)sbits / nf / 0.04 / 1000, (double)abytes / nf);
    return bad != 0;
}
