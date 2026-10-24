// SPDX-License-Identifier: Apache-2.0
// Writes a DRM+ (mode E) signal to a file: complex float32 I/Q at 3.072 MS/s, the logical frames of stream 0 carry
// pseudo-random test bytes (also written, for tests/check_drm.py).
//   drm_tx_file <out.cf32> <super frames> [payload.bin] [qam=4|16] [prot=0..3] [sdc=0|1]
#include "../src/drm_e.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int main(int argc, char **argv){
    if (argc < 3){
        fprintf(stderr, "usage: %s <out.cf32> <super frames> [payload.bin] [qam] [prot] [sdc]\n", argv[0]);
        return 2;
    }
    const int nsf = atoi(argv[2]);
    drm_e_cfg cfg = { .service_id = 0xE01234, .prog_type = 10, .language = 4, .msc_qam = argc > 4 ? atoi(argv[4]) : 4,
                      .prot = argc > 5 ? atoi(argv[5]) : 3, .sdc_mode = argc > 6 ? atoi(argv[6]) : 0 };
    snprintf(cfg.label, sizeof cfg.label, "PlutoSky");
    drm_e *e = drm_e_open(&cfg);
    if (!e){ fprintf(stderr, "bad configuration\n"); return 1; }
    const int nb = drm_e_payload_bytes(e);
    FILE *fo = fopen(argv[1], "wb"), *fp = argc > 3 ? fopen(argv[3], "wb") : NULL;
    if (!fo){ perror(argv[1]); return 1; }
    static drm_cf cells[DRME_SYMS][DRME_NK], sym[DRME_NSYM];
    uint8_t *pl[4];
    for (int f = 0; f < 4; f++) pl[f] = malloc((size_t)nb);
    unsigned long seed = 12345;
    const float scale = 0.25f / 14.6f;                     // rms of the time signal about 0.25
    for (int sf = 0; sf < nsf; sf++){
        for (int f = 0; f < 4; f++){
            for (int i = 0; i < nb; i++){
                seed = seed * 6364136223846793005UL + 1442695040888963407UL;
                pl[f][i] = (uint8_t)(seed >> 33);
            }
            if (fp) fwrite(pl[f], 1, (size_t)nb, fp);
        }
        drm_e_cells(e, (const uint8_t *const *)pl, cells);
        for (int s = 0; s < DRME_SYMS; s++){
            drm_e_ofdm(cells[s], sym);
            for (int i = 0; i < DRME_NSYM; i++){
                float v[2] = { sym[i].re * scale, sym[i].im * scale };
                fwrite(v, sizeof v[0], 2, fo);
            }
        }
    }
    fclose(fo);
    if (fp) fclose(fp);
    fprintf(stderr, "%d super frames (%.1f s), %d bytes per logical frame\n", nsf, nsf * 0.4, nb);
    drm_e_close(e);
    return 0;
}
