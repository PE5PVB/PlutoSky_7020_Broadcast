// SPDX-License-Identifier: Apache-2.0
// DRM AAC frames (aacenc_frame_drm) decoded by a DRM-capable AAC decoder (libfaad built with DRM support, local test tool only):
// two tones at 48 kHz stereo are coded frame by frame, the frames [CRC byte][frame] go to NeAACDecInitDRM/NeAACDecDecode2, and the
// decoded signal is compared with the input (best delay, signal to noise ratio).
//   drm_aac_test [bytes per frame] [frames] [mono]
#include "../src/aac_enc.h"
#include <math.h>
#include <neaacdec.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int main(int argc, char **argv){
    const int bytes = argc > 1 ? atoi(argv[1]) : 180, nfr = argc > 2 ? atoi(argv[2]) : 100, mono = argc > 3;
    const int ch = mono ? 1 : 2;
    const int sr = getenv("SR") ? atoi(getenv("SR")) : 48000;   // 48000 (DRM+) or 24000 (DRM30)
    aacenc *e = aacenc_open(sr, ch, 15000);
    if (!e) return 2;
    aacenc_set_drm(e);
    NeAACDecHandle h = NeAACDecOpen();
    if (NeAACDecInitDRM(&h, sr, ch == 2 ? DRMCH_STEREO : DRMCH_MONO)){
        fprintf(stderr, "NeAACDecInitDRM failed\n");
        return 2;
    }
    float *in = malloc(sizeof(float) * 960 * ch * (size_t)(nfr + 4)), *dec = calloc((size_t)(nfr + 4) * 960 * ch, sizeof(float));
    for (int n = 0; n < 960 * (nfr + 4); n++)
        for (int c = 0; c < ch; c++){
            const double t = n / 48000.0;
            double v = 0.2 * sin(2 * M_PI * (440.0 + 110 * c) * t) + 0.1 * sin(2 * M_PI * (sr == 24000 ? 2000.0 + 400 * c : 3000.0 + 700 * c) * t) +
                       0.05 * sin(2 * M_PI * (sr == 24000 ? 6100.0 : 9100.0) * t);
            // a decaying burst every 0.25 s (short blocks)
            const int ph = n % 12000;
            if (!getenv("NOBURST") && ph < 600) v += 0.5 * exp(-ph / 150.0) * sin(2 * M_PI * 5200.0 * t);
            if (getenv("NOISE")){ // loud broadband noise: the worst case for a tight bit budget
                static unsigned long long x = 88172645463325252ull;
                x ^= x << 13, x ^= x >> 7, x ^= x << 17;
                v += atof(getenv("NOISE")) * ((double)(x >> 11) / 9007199254740992.0 - 0.5);
            }
            in[n * ch + c] = (float)v;
        }
    int errs = 0, total_bytes = 0, nout = 0;
    for (int f = 0; f < nfr + 2; f++){
        uint8_t frame[1500], crc;
        int n = aacenc_frame_drm(e, in + (size_t)f * 960 * ch, bytes, bytes + 60, frame, &crc);
        if (n < 0){
            fprintf(stderr, "frame %d: encoder failed\n", f);
            errs++;
            continue;
        }
        total_bytes += n;
        uint8_t buf[1500];
        buf[0] = crc;
        memcpy(buf + 1, frame, (size_t)n);
        NeAACDecFrameInfo info;
        static int16_t obuf[4 * 960 * 2];
        void *sb = obuf;
        void *pcm = NeAACDecDecode2(h, &info, buf, (unsigned long)n + 1, &sb, sizeof obuf);
        if (info.error){
            if (errs < 5) fprintf(stderr, "frame %d: decoder error %d (%s), %d bytes\n", f, info.error,
                                  NeAACDecGetErrorMessage(info.error), n);
            errs++;
            continue;
        }
        if (f == 3) fprintf(stderr, "decoder: %d channels, %lu samples\n", info.channels, info.samples);
        if (pcm && info.samples){
            const int16_t *s = pcm;
            // the decoder returns a mono frame as two identical channels
            const unsigned step = (unsigned)info.channels / (unsigned)ch;
            for (unsigned i = 0; i < info.samples && nout < (nfr + 4) * 960 * ch; i += step) dec[nout++] = s[i] / 32768.0f;
        }
    }
    printf("frames %d, average %.1f bytes (%.1f kbit/s for %d channels), encoder/decoder errors %d, decoded samples %d\n", nfr + 2,
           total_bytes / (double)(nfr + 2), total_bytes / (double)(nfr + 2) * 8 * 48000.0 / 960 / 1000.0, ch, errs, nout);
    // best delay in samples (frames) and the SNR over the last 60 %
    double best = -1e9;
    int bestd = 0;
    for (int d = 0; d < 4000; d++){
        double sig = 0, err = 0;
        for (int i = nout / 3; i < nout - 4000; i += ch){
            const double a = in[i - d * ch >= 0 ? i - d * ch : 0], b = dec[i];
            sig += a * a;
            err += (a - b) * (a - b);
        }
        const double snr = 10 * log10(sig / (err + 1e-12));
        if (snr > best){ best = snr; bestd = d; }
    }
    printf("best alignment: delay %d samples, SNR %.1f dB\n", bestd, best);
    printf("%s\n", errs == 0 && best > 10 ? "PASS" : "FAIL");
    NeAACDecClose(h);
    aacenc_close(e);
    return errs != 0 || best <= 10;
}
