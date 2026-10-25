// SPDX-License-Identifier: Apache-2.0
// DRM30 cells without the OFDM stage, for the independent checker (tests/check_drm30.py):
//   drm30_tx_cells <mode A..D> <occupancy 0..5> <msc qam 16|64> <prot> <sdc qam 4|16> <long 0|1> <super frames> <cells.cf32> <payload.bin> [signal.cf32]
// A random payload (fixed seed) fills every logical frame; payload.bin gets the logical frames, cells.cf32 the cells of every transmission
// frame as [symbol][carrier kmin..kmax] complex float32; with signal.cf32 the OFDM signal at 3.072 MS/s (rms 1) as well.
#include "../src/drm30_mod.h"
#include "../src/drm30_ofdm.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int main(int argc, char **argv){
    if (argc < 10){
        fprintf(stderr, "usage: %s mode occ qam prot sdc_qam long nsf cells.cf32 payload.bin\n", argv[0]);
        return 2;
    }
    drm30_cfg cfg = { .mode = argv[1][0] - 'A', .occ = atoi(argv[2]), .msc_qam = atoi(argv[3]), .prot = atoi(argv[4]),
                      .sdc_qam = atoi(argv[5]), .long_il = atoi(argv[6]), .service_id = 0xE01234, .prog_type = 10, .language = 4,
                      .audio = 1 };
    snprintf(cfg.label, sizeof cfg.label, "PlutoSky");
    drm30 *m = drm30_open(&cfg);
    if (!m){ fprintf(stderr, "this combination does not exist\n"); return 1; }
    const drm30_grid *g = drm30_grid_of(m);
    const int nsf = atoi(argv[7]), pb = drm30_payload_bytes(m);
    FILE *fc = fopen(argv[8], "wb"), *fp = fopen(argv[9], "wb"), *fs = argc > 10 ? fopen(argv[10], "wb") : NULL;
    drm30_ofdm *ofdm = fs ? drm30_ofdm_open(g) : NULL;
    drm_cf *sym = ofdm ? malloc((size_t)drm30_ofdm_symbol_samples(ofdm) * sizeof *sym) : NULL;
    if (!fc || !fp){ perror("open"); return 1; }
    fprintf(stderr, "mode %c occupancy %d: %d carriers, %d MSC cells per multiplex frame, %d bytes per logical frame (%.1f kbit/s)\n",
            'A' + cfg.mode, cfg.occ, g->nk, drm30_nmux(m), pb, pb * 8 / 0.4 / 1000.0);
    static drm_cf cells[3 * DRM30_MAXNS][DRM30_MAXCAR];
    uint8_t *lf[3];
    for (int i = 0; i < 3; i++) lf[i] = malloc((size_t)pb);
    unsigned long long x = 0x9E3779B97F4A7C15ull;
    for (int sf = 0; sf < nsf; sf++){
        for (int f = 0; f < 3; f++){
            for (int i = 0; i < pb; i++){
                x ^= x << 13, x ^= x >> 7, x ^= x << 17;
                lf[f][i] = (uint8_t)(x >> 24);
            }
            fwrite(lf[f], 1, (size_t)pb, fp);
        }
        drm30_cells(m, (const uint8_t *const *)lf, cells);
        for (int s = 0; s < 3 * g->ns; s++){
            fwrite(cells[s], sizeof(drm_cf), (size_t)g->nk, fc);
            if (ofdm){
                drm30_ofdm_symbol(ofdm, cells[s], sym);
                fwrite(sym, sizeof(drm_cf), (size_t)drm30_ofdm_symbol_samples(ofdm), fs);
            }
        }
    }
    fclose(fc);
    fclose(fp);
    if (fs) fclose(fs);
    return 0;
}
