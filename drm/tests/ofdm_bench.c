// SPDX-License-Identifier: Apache-2.0
// Times the OFDM synthesis: ofdm_bench [symbols]
#include "../src/drm_e.h"
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

static double now_s(void){
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
}

int main(int argc, char **argv){
    const int n = argc > 1 ? atoi(argv[1]) : 200;
    static drm_cf cells[DRME_NK], out[DRME_NSYM];
    for (int i = 0; i < DRME_NK; i++){ cells[i].re = (float)(i % 5) - 2; cells[i].im = (float)(i % 3) - 1; }
    drm_e_ofdm(cells, out);
    const double t0 = now_s();
    for (int i = 0; i < n; i++) drm_e_ofdm(cells, out);
    printf("OFDM: %.3f ms per symbol (the real-time budget is 2.5 ms for one symbol)\n", (now_s() - t0) / n * 1e3);
    return 0;
}
