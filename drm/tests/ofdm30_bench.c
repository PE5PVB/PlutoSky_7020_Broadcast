// SPDX-License-Identifier: Apache-2.0
// Speed of the DRM30 OFDM block with the cells of a real super frame: ofdm30_bench <mode A..D> <occupancy> [super frames] [qam] [prot]
#include "../src/drm30_mod.h"
#include "../src/drm30_ofdm.h"
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

static double now(void){
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
}

struct job { drm30_ofdm *o; drm_cf (*cells)[DRM30_MAXCAR]; int16_t *iq; int n, ns; };
static void *run_job(void *arg){
    struct job *j = arg;
    for (int r = 0; r < j->n; r++)
        for (int s = 0; s < 3 * j->ns; s++) drm30_ofdm_symbol_i16(j->o, j->cells[s], j->iq, 0.08f * 32768.0f);
    return NULL;
}

int main(int argc, char **argv){
    if (argc < 3) return 2;
    drm30_cfg cfg = { .mode = argv[1][0] - 'A', .occ = atoi(argv[2]), .msc_qam = argc > 4 ? atoi(argv[4]) : 16, .prot = argc > 5 ? atoi(argv[5]) : 0,
                      .sdc_qam = 4, .service_id = 0xE01234, .prog_type = 10, .language = 4, .audio = 1 };
    snprintf(cfg.label, sizeof cfg.label, "Bench");
    drm30 *m = drm30_open(&cfg);
    if (!m) return 1;
    const drm30_grid *g = drm30_grid_of(m);
    const int n = argc > 3 ? atoi(argv[3]) : 3, pb = drm30_payload_bytes(m);
    static drm_cf cells[3 * DRM30_MAXNS][DRM30_MAXCAR];
    uint8_t *lf[3];
    unsigned long long x = 88172645463325252ull;
    for (int f = 0; f < 3; f++){
        lf[f] = malloc((size_t)pb);
        for (int i = 0; i < pb; i++){
            x ^= x << 13, x ^= x >> 7, x ^= x << 17;
            lf[f][i] = (uint8_t)(x >> 24);
        }
    }
    drm30_cells(m, (const uint8_t *const *)lf, cells);
    drm30_ofdm *o = drm30_ofdm_open(g);
    const int ns = drm30_ofdm_symbol_samples(o);
    int16_t *iq = malloc((size_t)ns * 2 * sizeof *iq);
    struct job job = { o, cells, iq, n, g->ns };
    double t0 = now();
    if (getenv("BENCH_THREAD")){          // the same work in a thread, as the programs do it
        pthread_t th;
        pthread_create(&th, NULL, run_job, &job);
        pthread_join(th, NULL);
    } else run_job(&job);
    double t1 = now();
    const double sf_s = 3 * g->ns * ns / 3.072e6;
    printf("mode %s occupancy %s: %.0f ms per super frame of %.0f ms (%.0f%% of real time)\n", argv[1], argv[2], (t1 - t0) / n * 1e3, sf_s * 1e3,
           100 * (t1 - t0) / n / sf_s);
    return 0;
}
