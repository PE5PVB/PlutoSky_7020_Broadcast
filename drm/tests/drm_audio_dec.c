// SPDX-License-Identifier: Apache-2.0
// Test tool: decodes logical frames of stream 0 (two per audio super frame) with a DRM-capable libfaad (local test tool only)
// to raw float32 stereo 48 kHz, and compares with the original audio.
//   drm_audio_dec <logical.bin> <bytes per logical frame> <original.f32> [first logical frame=0]
#include "../src/drm_audio.h"
#include <math.h>
#include <neaacdec.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int main(int argc, char **argv){
    if (argc < 4) return 2;
    const int pb = atoi(argv[2]), first = argc > 4 ? atoi(argv[4]) : 0;
    FILE *fl = fopen(argv[1], "rb"), *fo = fopen(argv[3], "rb");
    if (!fl || !fo) return 2;
    fseek(fl, 0, SEEK_END);
    const long nl = ftell(fl) / pb;
    fseek(fl, 0, SEEK_SET);
    uint8_t *lg = malloc((size_t)nl * pb);
    if (fread(lg, 1, (size_t)nl * pb, fl) != (size_t)nl * pb) return 2;
    fseek(fo, 0, SEEK_END);
    const long nin = ftell(fo) / (long)sizeof(float);
    fseek(fo, 0, SEEK_SET);
    float *in = malloc((size_t)nin * sizeof(float)), *dec = calloc((size_t)nin + 20000, sizeof(float));
    if (fread(in, sizeof(float), (size_t)nin, fo) != (size_t)nin) return 2;
    const int mono = getenv("DRM_MONO") != NULL;   // the transmitter sent the average of both channels as mono audio
    if (mono)
        for (long i = 0; i + 1 < nin; i += 2) in[i] = in[i + 1] = 0.5f * (in[i] + in[i + 1]);
    NeAACDecHandle h = NeAACDecOpen();
    if (NeAACDecInitDRM(&h, getenv("DRM_SR") ? (unsigned long)atol(getenv("DRM_SR")) : 48000, mono ? DRMCH_MONO : DRMCH_STEREO)) return 2;
    long nout = 0;
    int errs = 0, nsuper = 0;
    const int per = getenv("DRM_SR") && atol(getenv("DRM_SR")) == 24000 ? 1 : 2;   // logical frames per audio super frame: 1 in modes A..D, 2 in mode E
    for (long l = first; l + per - 1 < nl; l += per){
        uint8_t frames[DRMA_FRAMES][DRMA_MAXF];
        int len[DRMA_FRAMES];
        if (drm_audio_parse(lg + (size_t)l * pb, per * pb, frames, len) != DRMA_FRAMES){ errs++; continue; }
        for (int f = 0; f < DRMA_FRAMES; f++){
            NeAACDecFrameInfo info;
            static int16_t obuf[4 * 960 * 2];
            void *sb = obuf;
            void *pcm = NeAACDecDecode2(h, &info, frames[f], (unsigned long)len[f], &sb, sizeof obuf);
            if (info.error){
                if (errs < 5) fprintf(stderr, "super frame %d frame %d: decoder error %d (%s)\n", nsuper, f, info.error,
                                      NeAACDecGetErrorMessage(info.error));
                errs++;
                continue;
            }
            if (pcm && info.samples)
                for (unsigned i = 0; i < info.samples && nout < nin + 20000; i++) dec[nout++] = ((int16_t *)pcm)[i] / 32768.0f;
        }
        nsuper++;
    }
    printf("%d audio super frames, %d errors, %ld decoded samples\n", nsuper, errs, nout);
    // SNR against the original: the decoder output starts where the logical frames start (first/2 super frames in)
    const long off0 = (long)(first / 2) * 9600 * 2;
    double best = -1e9;
    long bestd = 0;
    for (long d = 0; d < 6000; d += 2){
        double sg = 0, er = 0;
        for (long i = nout / 3; i < nout - 4000; i += 2){
            const long j = off0 + i - d;
            if (j < 0 || j >= nin) continue;
            sg += (double)in[j] * in[j];
            er += (double)(in[j] - dec[i]) * (in[j] - dec[i]);
        }
        const double snr = 10 * log10(sg / (er + 1e-12));
        if (snr > best){ best = snr; bestd = d; }
    }
    printf("best alignment: delay %ld samples per channel, SNR %.1f dB\n", bestd / 2, best);
    printf("%s\n", errs == 0 && best > 15 ? "PASS" : "FAIL");
    return errs != 0 || best <= 15;
}
