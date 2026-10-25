// SPDX-License-Identifier: Apache-2.0
#include "drm30_mod.h"
#include "drm_code.h"
#include <stdlib.h>
#include <string.h>

#define MAXNMUX 6200
#define DEPTH   5              // long interleaving: D = 5 multiplex frames (clause 7.6)

struct drm30 {
    drm30_cfg cfg;
    drm30_grid grid;
    int levels, rate[3][2];    // MSC
    int nmux, nl, msc_len, pbytes;
    int sdc_levels, sdc_rate[2][2], sdc_len, sdc_bytes;
    drm_cf hist[DEPTH][MAXNMUX];
    int hist_pos;
    int perm[MAXNMUX];
    unsigned superframe;
};

typedef struct { uint8_t *b; int n; } bitw;
static void put(bitw *w, unsigned v, int nbits){ for (int i = nbits - 1; i >= 0; i--) w->b[w->n++] = (uint8_t)((v >> i) & 1u); }

// tables 30 and 32: code rates of the levels by protection level
static int msc_rates(int qam, int prot, int rate[3][2]){
    static const int r16[2][2][2] = { { {1,3}, {2,3} }, { {1,2}, {3,4} } };
    static const int r64[4][3][2] = { { {1,4}, {1,2}, {3,4} }, { {1,3}, {2,3}, {4,5} }, { {1,2}, {3,4}, {7,8} }, { {2,3}, {4,5}, {8,9} } };
    if (qam == 16){
        if (prot < 0 || prot > 1) return -1;
        for (int p = 0; p < 2; p++){ rate[p][0] = r16[prot][p][0]; rate[p][1] = r16[prot][p][1]; }
        return 2;
    }
    if (qam == 64){
        if (prot < 0 || prot > 3) return -1;
        for (int p = 0; p < 3; p++){ rate[p][0] = r64[prot][p][0]; rate[p][1] = r64[prot][p][1]; }
        return 3;
    }
    return -1;
}

drm30 *drm30_open(const drm30_cfg *cfg){
    drm30 *m = calloc(1, sizeof *m);
    if (!m) return NULL;
    m->cfg = *cfg;
    if (drm30_grid_make(&m->grid, cfg->mode, cfg->occ) != 0) goto bad;
    if ((m->levels = msc_rates(cfg->msc_qam, cfg->prot, m->rate)) < 0) goto bad;
    if (cfg->sdc_qam == 4){
        m->sdc_levels = 1;
        m->sdc_rate[0][0] = 1, m->sdc_rate[0][1] = 2;
    } else if (cfg->sdc_qam == 16){
        m->sdc_levels = 2;
        m->sdc_rate[0][0] = 1, m->sdc_rate[0][1] = 3, m->sdc_rate[1][0] = 2, m->sdc_rate[1][1] = 3;
    } else goto bad;
    const int nsfa = drm30_nsfa(&m->grid);
    m->nmux = nsfa / 3;
    m->nl = nsfa - 3 * m->nmux;
    if (m->nmux > MAXNMUX) goto bad;
    const int avail = 2 * m->nmux - 12;
    for (int p = 0; p < m->levels; p++) m->msc_len += m->rate[p][0] * (avail / m->rate[p][1]);
    m->pbytes = m->msc_len / 8;
    const int savail = 2 * m->grid.nsdc - 12;
    for (int p = 0; p < m->sdc_levels; p++) m->sdc_len += m->sdc_rate[p][0] * (savail / m->sdc_rate[p][1]);
    m->sdc_bytes = (m->sdc_len - 4 - 16) / 8;
    drm_make_perm(m->perm, m->nmux, 5);
    return m;
bad:
    free(m);
    return NULL;
}
void drm30_close(drm30 *m){ free(m); }
int drm30_payload_bytes(const drm30 *m){ return m->pbytes; }
const drm30_grid *drm30_grid_of(const drm30 *m){ return &m->grid; }
int drm30_nmux(const drm30 *m){ return m->nmux; }

// FAC block of transmission frame f (clause 6.3): 72 bits, 65 cells
static void fac_cells(const drm30 *m, int f, drm_cf *cells){
    uint8_t bits[80];
    bitw w = { bits, 0 };
    put(&w, 0, 1);                                         // base layer
    put(&w, f == 0 ? 3 : f == DRM30_NFR - 1 ? 2 : 1, 2);   // identity: first (AFS index invalid), intermediate, last
    put(&w, 0, 1);                                         // RM flag: robustness modes A..D
    put(&w, (unsigned)m->cfg.occ, 3);                      // spectrum occupancy
    put(&w, m->cfg.long_il ? 0 : 1, 1);                    // interleaver depth: 0 = 2 s, 1 = 400 ms
    put(&w, m->cfg.msc_qam == 64 ? 0 : 3, 2);              // MSC mode
    put(&w, m->cfg.sdc_qam == 16 ? 0 : 1, 1);              // SDC mode
    put(&w, m->cfg.audio ? 4 : 1, 4);                      // number of services: 1 audio (0100), else 1 data (0001)
    put(&w, 0, 3);                                         // reconfiguration index
    put(&w, 0, 1);                                         // toggle flag (fixed to zero for A..D)
    put(&w, 0, 1);                                         // rfu
    put(&w, m->cfg.service_id & 0xFFFFFF, 24);
    put(&w, 0, 2);                                         // short id
    put(&w, 0, 1);                                         // audio CA
    put(&w, (unsigned)m->cfg.language & 15, 4);
    put(&w, m->cfg.audio ? 0 : 1, 1);                      // audio / data
    put(&w, (unsigned)m->cfg.prog_type & 31, 5);
    put(&w, 0, 1);                                         // data CA
    put(&w, 0, 6);                                         // rfa
    const uint32_t crc = drm_crc(bits, 64, 8, 0x1D);       // 64 bits, a whole number of bytes: no padding
    put(&w, crc, 8);
    drm_prbs(bits, 72);
    static const int rate[1][2] = { { 3, 5 } };
    drm_encode_block(bits, 72, m->grid.nfac, 1, rate, 1, cells);
}

// SDC block (clause 6.4)
static void sdc_cells(const drm30 *m, drm_cf *cells){
    static uint8_t bits[8192], data[8192];
    const int nbytes = m->sdc_bytes;
    memset(bits, 0, sizeof bits);
    bitw d = { data, 0 };
    // type 0 multiplex description: protection levels A and B (2+2 bits), stream 0: length A 0, length B (12 + 12 bits)
    put(&d, 3, 7);
    put(&d, 0, 1);
    put(&d, 0, 4);
    put(&d, 0, 2);
    put(&d, (unsigned)m->cfg.prot, 2);
    put(&d, 0, 12);
    put(&d, (unsigned)m->pbytes, 12);
    // type 1 label: as much of it as fits next to the audio entity (the SDC of a narrow channel is only 13..37 bytes)
    int ll = (int)strlen(m->cfg.label);
    const int reserve = m->cfg.audio ? 12 + 24 : 0;                    // the audio entity (type 9) follows the label
    const int room = nbytes * 8 - d.n - reserve - 12 - 4;              // bits left for the characters of the label
    if (ll * 8 > room){
        ll = room / 8 > 0 ? room / 8 : 0;
        while (ll > 0 && (((unsigned char)m->cfg.label[ll]) & 0xC0) == 0x80) ll--;   // not in the middle of a character
    }
    if (ll > 0 && ll <= 64){
        put(&d, (unsigned)ll, 7);
        put(&d, 0, 1);
        put(&d, 1, 4);
        put(&d, 0, 2);
        put(&d, 0, 2);
        for (int i = 0; i < ll; i++) put(&d, (uint8_t)m->cfg.label[i], 8);
    }
    if (m->cfg.audio){                                     // type 9 audio information: AAC, 24 kHz
        put(&d, 2, 7);
        put(&d, 0, 1);
        put(&d, 9, 4);
        put(&d, 0, 2);                                     // short id
        put(&d, 0, 2);                                     // stream id
        put(&d, 0, 2);                                     // AAC
        put(&d, 0, 1);                                     // no SBR
        put(&d, m->cfg.mono ? 0 : 2, 2);                   // mono or stereo
        put(&d, 3, 3);                                     // 24 kHz
        put(&d, m->cfg.text ? 1 : 0, 1);                   // text message
        put(&d, 0, 1);                                     // no enhancement
        put(&d, 0, 3);                                     // MPEG Surround: none
        put(&d, 0, 2);                                     // rfa
        put(&d, 0, 1);                                     // rfa
    }
    if (d.n > nbytes * 8){ memset(cells, 0, (size_t)m->grid.nsdc * sizeof *cells); return; } // does not fit
    bitw w = { bits, 0 };
    put(&w, 0, 4);                                         // AFS index 0
    memcpy(bits + 4, data, (size_t)d.n);
    w.n = 4 + nbytes * 8;
    static uint8_t crcin[8 + 4096 * 8];
    memset(crcin, 0, sizeof crcin);
    memcpy(crcin + 8, bits + 4, (size_t)nbytes * 8);
    const uint32_t crc = drm_crc(crcin, 8 + nbytes * 8, 16, 0x1021);
    put(&w, crc, 16);
    while (w.n < m->sdc_len) bits[w.n++] = 0;
    drm_prbs(bits, m->sdc_len);
    drm_encode_block(bits, m->sdc_len, m->grid.nsdc, m->sdc_levels, m->sdc_rate, 0, cells);
}

// one multiplex frame: the logical frame of stream 0, scrambled, coded, cell interleaved (short: 7.6 block, long: D = 5)
static void msc_frame(drm30 *m, const uint8_t *logical, drm_cf *out){
    static uint8_t bits[16384 * 8];
    static drm_cf z[MAXNMUX];
    memset(bits, 0, sizeof bits);
    for (int i = 0; i < m->pbytes; i++)
        for (int b = 0; b < 8; b++) bits[8 * i + b] = (logical[i] >> (7 - b)) & 1u;
    drm_prbs(bits, m->msc_len);
    drm_encode_block(bits, m->msc_len, m->nmux, m->levels, m->rate, 0, z);
    memcpy(m->hist[m->hist_pos], z, (size_t)m->nmux * sizeof z[0]);
    for (int i = 0; i < m->nmux; i++){
        const int back = m->cfg.long_il ? i % DEPTH : 0;   // Gamma(i) = i mod D
        out[i] = m->hist[(m->hist_pos - back + DEPTH) % DEPTH][m->perm[i]];
    }
    m->hist_pos = (m->hist_pos + 1) % DEPTH;
}

void drm30_cells(drm30 *m, const uint8_t *const logical[3], drm_cf (*cells)[DRM30_MAXCAR]){
    static drm_cf msc[3 * MAXNMUX + 2], sdc[8192], fac[80];
    const drm30_grid *g = &m->grid;
    for (int f = 0; f < DRM30_NFR; f++) msc_frame(m, logical[f], msc + f * m->nmux);
    // dummy cells (table 46): a (1 + j) and a (1 - j)
    const float ad = m->cfg.msc_qam == 64 ? 0.15430335f : 0.31622777f;
    msc[3 * m->nmux].re = ad, msc[3 * m->nmux].im = ad;
    msc[3 * m->nmux + 1].re = ad, msc[3 * m->nmux + 1].im = -ad;
    sdc_cells(m, sdc);
    const int nsfu = 3 * m->nmux;
    int im = 0, is = 0;
    for (int f = 0; f < DRM30_NFR; f++){
        fac_cells(m, f, fac);
        int ifc = 0;
        for (int s = 0; s < g->ns; s++)
            for (int ki = 0; ki < g->nk; ki++){
                drm_cf c = { 0, 0 };
                switch (g->kind[f][s][ki]){
                case DRM30_DATA: c = msc[im < nsfu + m->nl ? im : nsfu + m->nl - 1]; im++; break;
                case DRM30_SDC:  c = sdc[is < g->nsdc ? is : g->nsdc - 1]; is++; break;
                case DRM30_FAC:  c = fac[ifc < g->nfac ? ifc : g->nfac - 1]; ifc++; break;
                case DRM30_UNUSED: break;
                default: c = g->val[s][ki];
                }
                cells[f * g->ns + s][ki] = c;
            }
    }
    m->superframe++;
}
