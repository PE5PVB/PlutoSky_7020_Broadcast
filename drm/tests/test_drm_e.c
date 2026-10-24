// SPDX-License-Identifier: Apache-2.0
// DRM+ mode E: the PRBS against table 26 of ES 201 980, the CRC properties, the grid against the counts of the standard,
// the MSC payload size against table H.3 / J.5, and a super frame through the whole chain.
#include "../src/drm_e.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int fails;
static void check(int ok, const char *what){
    printf("%s %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok) fails++;
}

int main(void){
    // table 26: the first 16 bits of the PRBS
    static const uint8_t t26[16] = { 0,0,0,0,0,1,1,1,1,0,1,1,1,1,1,0 };
    uint8_t z[16] = { 0 };
    drm_prbs(z, 16);
    check(!memcmp(z, t26, 16), "PRBS: the first 16 bits are those of table 26");

    // CRC: appending the (inverted) CRC to the data gives a register that is the same constant for every message
    uint8_t m1[40], m2[40];
    for (int i = 0; i < 24; i++) m1[i] = m2[i] = (uint8_t)((i * 7 + 3) & 1);
    for (int i = 8; i < 16; i++) m2[i] ^= 1;
    uint32_t c1 = drm_crc(m1, 24, 8, 0x1D), c2 = drm_crc(m2, 24, 8, 0x1D);
    for (int b = 0; b < 8; b++){ m1[24 + b] = (c1 >> (7 - b)) & 1; m2[24 + b] = (c2 >> (7 - b)) & 1; }
    check(c1 != c2 && drm_crc(m1, 32, 8, 0x1D) == drm_crc(m2, 32, 8, 0x1D), "CRC-8: a message with its CRC appended gives a constant");
    uint8_t m3[48], m4[48];
    for (int i = 0; i < 32; i++) m3[i] = m4[i] = (uint8_t)((i * 5 + 1) & 1);
    m4[3] ^= 1;
    c1 = drm_crc(m3, 32, 16, 0x1021), c2 = drm_crc(m4, 32, 16, 0x1021);
    for (int b = 0; b < 16; b++){ m3[32 + b] = (c1 >> (15 - b)) & 1; m4[32 + b] = (c2 >> (15 - b)) & 1; }
    check(c1 != c2 && drm_crc(m3, 48, 16, 0x1021) == drm_crc(m4, 48, 16, 0x1021), "CRC-16: a message with its CRC appended gives a constant");

    char msg[300];
    int r = drm_e_selfcheck(msg, sizeof msg);
    printf("     %s\n", msg);
    check(r == 0, "grid: FAC, SDC and MSC cell counts, pilots, AFS references");

    // net bit rate of the MSC (table J.5): 4-QAM 0,25 / 0,33 / 0,4 / 0,5 = 3727 / 4969 / 5962 / 7454 bits per multiplex frame;
    // 16-QAM 0,33 / 0,41 / 0,5 / 0,62 = 9938 / 12243 / 14907 / 18635
    static const int j5_4[4] = { 3727, 4969, 5962, 7454 }, j5_16[4] = { 9938, 12243, 14907, 18635 };
    for (int q = 0; q < 2; q++)
        for (int p = 0; p < 4; p++){
            drm_e_cfg cfg = { .service_id = 0xE01234, .prog_type = 10, .language = 4, .msc_qam = q ? 16 : 4, .prot = p, .sdc_mode = 0 };
            snprintf(cfg.label, sizeof cfg.label, "Test");
            drm_e *e = drm_e_open(&cfg);
            char w[80];
            snprintf(w, sizeof w, "MSC %d-QAM protection %d: %d bits per multiplex frame (table J.5)", cfg.msc_qam, p, q ? j5_16[p] : j5_4[p]);
            check(e && drm_e_payload_bytes(e) == (q ? j5_16[p] : j5_4[p]) / 8, w);
            drm_e_close(e);
        }

    // a super frame through the chain
    drm_e_cfg cfg = { .service_id = 0xE01234, .prog_type = 10, .language = 4, .msc_qam = 4, .prot = 3, .sdc_mode = 0 };
    snprintf(cfg.label, sizeof cfg.label, "PlutoSky");
    drm_e *e = drm_e_open(&cfg);
    const int nb = drm_e_payload_bytes(e);
    uint8_t *pl[4];
    for (int f = 0; f < 4; f++){
        pl[f] = malloc((size_t)nb);
        for (int i = 0; i < nb; i++) pl[f][i] = (uint8_t)(rand() >> 7);
    }
    static drm_cf cells[DRME_SYMS][DRME_NK];
    for (int sf = 0; sf < 3; sf++)                         // the convolutional interleaver (6 multiplex frames) starts empty
        drm_e_cells(e, (const uint8_t *const *)pl, cells);
    double pw = 0;
    int nz = 0;
    for (int s = 0; s < DRME_SYMS; s++)
        for (int k = 0; k < DRME_NK; k++){
            pw += (double)cells[s][k].re * cells[s][k].re + (double)cells[s][k].im * cells[s][k].im;
            nz += cells[s][k].re == 0 && cells[s][k].im == 0;
        }
    printf("     mean cell power %.3f, empty cells %d of %d\n", pw / (DRME_SYMS * DRME_NK), nz, DRME_SYMS * DRME_NK);
    check(nz == 0 && pw / (DRME_SYMS * DRME_NK) > 0.5 && pw / (DRME_SYMS * DRME_NK) < 2.0, "a super frame: every cell has a value, power near 1");
    static drm_cf sym[DRME_NSYM];
    drm_e_ofdm(cells[0], sym);
    double e1 = 0, e2 = 0;
    for (int i = 0; i < DRME_NG; i++) e1 += sym[i].re * (double)sym[i].re + sym[i].im * (double)sym[i].im;
    for (int i = 0; i < DRME_NG; i++){ // the guard interval is the end of the useful part
        double dr = sym[i].re - sym[DRME_NU + i].re, di = sym[i].im - sym[DRME_NU + i].im;
        e2 += dr * dr + di * di;
    }
    check(e2 < 1e-6 * e1, "OFDM: the guard interval is a copy of the end of the useful part");
    drm_e_close(e);
    printf("%s\n", fails ? "FAILED" : "all ok");
    return fails != 0;
}
