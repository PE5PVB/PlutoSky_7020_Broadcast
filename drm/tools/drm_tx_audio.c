// SPDX-License-Identifier: Apache-2.0
// DRM+ signal with audio: raw float32 stereo 48 kHz in, complex float32 I/Q at 3.072 MS/s out.
//   drm_tx_audio <audio.f32> <out.cf32> [qam=4|16] [prot=0..3] [bandwidth_hz] [logical.bin]
// logical.bin gets the logical frames of stream 0 as transmitted (for the checks).
#include "../src/drm_audio.h"
#include "../src/drm_e.h"
#include "../src/drm_text.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static double now_s(void){
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
}

int main(int argc, char **argv){
    if (argc < 3){
        fprintf(stderr, "usage: %s <audio.f32 stereo 48k> <out.cf32> [qam] [prot] [bandwidth_hz] [logical.bin]\n", argv[0]);
        return 2;
    }
    drm_e_cfg cfg = { .service_id = 0xE01234, .prog_type = 10, .language = 4, .msc_qam = argc > 3 ? atoi(argv[3]) : 4,
                      .prot = argc > 4 ? atoi(argv[4]) : 3, .sdc_mode = 0, .audio = 1, .mono = getenv("DRM_MONO") != NULL, .text = getenv("DRM_TEXT") != NULL };
    snprintf(cfg.label, sizeof cfg.label, "PlutoSky");
    drm_e *e = drm_e_open(&cfg);
    if (!e){ fprintf(stderr, "bad configuration\n"); return 1; }
    const int pb = drm_e_payload_bytes(e);
    drm_audio *au = drm_audio_open(2 * (pb - (cfg.text ? DRMT_PIECE : 0)), argc > 5 ? atoi(argv[5]) : 15000, getenv("DRM_MONO") != NULL);
    if (!au){ fprintf(stderr, "audio\n"); return 1; }
    FILE *fi = fopen(argv[1], "rb"), *fo = fopen(argv[2], "wb"), *fl = argc > 6 ? fopen(argv[6], "wb") : NULL;
    if (!fi || !fo){ perror("open"); return 1; }
    static float pcm[2][DRMA_FRAMES * DRMA_SAMPLES * 2];
    static drm_cf cells[DRME_SYMS][DRME_NK], sym[DRME_NSYM];
    uint8_t *sf[2], *lf[4];
    static drm_text txt;
    drm_text_init(&txt);
    if (cfg.text) drm_text_set(&txt, getenv("DRM_TEXT"));
    for (int i = 0; i < 2; i++) sf[i] = malloc((size_t)2 * pb);
    for (int i = 0; i < 4; i++) lf[i] = malloc((size_t)pb);
    int nsf = 0;
    double t_audio = 0, t_cells = 0, t_ofdm = 0, t_write = 0;
    const float scale = 0.25f / 14.6f;
    for (;;){
        int got = 1;
        for (int i = 0; i < 2 && got; i++) got = fread(pcm[i], sizeof(float), DRMA_FRAMES * DRMA_SAMPLES * 2, fi) == DRMA_FRAMES * DRMA_SAMPLES * 2;
        if (!got) break;
        double t0 = now_s();
        for (int i = 0; i < 2; i++){
            if (drm_audio_superframe(au, pcm[i], sf[i]) != 0){ fprintf(stderr, "audio super frame failed\n"); return 1; }
            drm_audio_logical(sf[i], pb, cfg.text ? &txt : NULL, lf[2 * i], lf[2 * i + 1]);
        }
        if (fl) for (int i = 0; i < 4; i++) fwrite(lf[i], 1, (size_t)pb, fl);
        double t1 = now_s();
        drm_e_cells(e, (const uint8_t *const *)lf, cells);
        double t2 = now_s();
        for (int s = 0; s < DRME_SYMS; s++){
            double ta = now_s();
            drm_e_ofdm(cells[s], sym);
            t_ofdm += now_s() - ta;
            for (int i = 0; i < DRME_NSYM; i++){
                float v[2] = { sym[i].re * scale, sym[i].im * scale };
                fwrite(v, sizeof v[0], 2, fo);
            }
        }
        t_audio += t1 - t0;
        t_cells += t2 - t1;
        t_write += now_s() - t2;
        nsf++;
    }
    fclose(fo);
    if (fl) fclose(fl);
    fprintf(stderr, "%d super frames (%.1f s), %d bytes per logical frame\n", nsf, nsf * 0.4, pb);
    fprintf(stderr, "time: audio encoder %.2f s, channel coding %.2f s, OFDM %.2f s, OFDM and file writes %.2f s, for %.1f s of signal\n",
            t_audio, t_cells, t_ofdm, t_write, nsf * 0.4);
    return 0;
}
