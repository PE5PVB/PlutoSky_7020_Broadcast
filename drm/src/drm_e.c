// SPDX-License-Identifier: Apache-2.0
// DRM+ (robustness mode E) transmitter, see drm_e.h. Clause numbers refer to ETSI ES 201 980 V4.3.1.
#include "drm_e.h"
#include "drm_tables.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef __ARM_NEON
#include <arm_neon.h>
#endif

#define PI 3.14159265358979323846

// ---------------------------------------------------------------------------------------------------------------------
// CRC (annex D) and energy dispersal (clause 7.2.2)

// register b0..b(degree-1) all ones, data bit by bit MSb first, the register shifts towards the MSb; the result is inverted
uint32_t drm_crc(const uint8_t *bits, int nbits, int degree, uint32_t poly){
    const uint32_t mask = (degree >= 32) ? 0xFFFFFFFFu : ((1u << degree) - 1u);
    uint32_t reg = mask;
    for (int i = 0; i < nbits; i++){
        uint32_t fb = (bits[i] & 1u) ^ ((reg >> (degree - 1)) & 1u);
        reg = (reg << 1) & mask;
        if (fb) reg ^= poly;
    }
    return ~reg & mask;
}

// P(X) = X^9 + X^5 + 1, all stages start at 1; the first bit is obtained with all stages at 1 (table 26)
void drm_prbs(uint8_t *bits, int n){
    unsigned r = 0x1FF;                  // bit i = stage i (stage 0 receives the output)
    for (int i = 0; i < n; i++){
        unsigned out = ((r >> 8) ^ (r >> 4)) & 1u;
        r = ((r << 1) | out) & 0x1FF;
        bits[i] ^= (uint8_t)out;
    }
}

// ---------------------------------------------------------------------------------------------------------------------
// Multilevel coding (clause 7.3): convolutional mother code of rate 1/6, puncturing, bit interleaver, QAM mapping

typedef struct { int rx, ry, cols; uint8_t pat[6][4]; } rate_t;

// table 27 (only the rates mode E uses)
static const rate_t RATES[] = {
    { 1, 6, 1, { {1}, {1}, {1}, {1}, {1}, {1} } },
    { 1, 4, 1, { {1}, {1}, {1}, {1}, {0}, {0} } },
    { 1, 3, 1, { {1}, {1}, {1}, {0}, {0}, {0} } },
    { 2, 5, 2, { {1, 1}, {1, 1}, {1, 0}, {0, 0}, {0, 0}, {0, 0} } },
    { 1, 2, 1, { {1}, {1}, {0}, {0}, {0}, {0} } },
    { 4, 7, 4, { {1, 1, 1, 1}, {1, 0, 1, 0}, {0, 1, 0, 0}, {0}, {0}, {0} } },
    { 2, 3, 2, { {1, 1}, {1, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0} } },
    { 3, 4, 3, { {1, 1, 1}, {1, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0} } },
};
static const rate_t *rate_of(int rx, int ry){
    for (unsigned i = 0; i < sizeof RATES / sizeof RATES[0]; i++)
        if (RATES[i].rx == rx && RATES[i].ry == ry) return &RATES[i];
    return NULL;
}

// table 28: puncturing of the 36 tail bits (6 steps x 6 outputs) by the index rp; rows B2 and B3 (B0, B1 are always all ones)
static const uint8_t TAIL_B2[12][6] = {
    {0,0,0,0,0,0}, {1,0,0,0,0,0}, {1,0,0,1,0,0}, {1,1,0,1,0,0}, {1,1,0,1,1,0}, {1,1,1,1,1,0},
    {1,1,1,1,1,1}, {1,1,1,1,1,1}, {1,1,1,1,1,1}, {1,1,1,1,1,1}, {1,1,1,1,1,1}, {1,1,1,1,1,1} };
static const uint8_t TAIL_B3[12][6] = {
    {0,0,0,0,0,0}, {0,0,0,0,0,0}, {0,0,0,0,0,0}, {0,0,0,0,0,0}, {0,0,0,0,0,0}, {0,0,0,0,0,0},
    {0,0,0,0,0,0}, {1,0,0,0,0,0}, {1,0,0,1,0,0}, {1,1,0,1,0,0}, {1,1,0,1,0,1}, {1,1,1,1,0,1} };

// generator polynomials 133, 171, 145, 133, 171, 145 (octal); bit d of a mask = the tap at delay d, the octal MSb is delay 0
static const unsigned GEN[6] = { 0133, 0171, 0145, 0133, 0171, 0145 };

static unsigned par7(unsigned v){ v ^= v >> 4; v ^= v >> 2; v ^= v >> 1; return v & 1u; }

// Encodes the M bits x of one level with the mother code and the puncturing of rate rx/ry. tail28 = 1: the 6 tail steps
// use table 28 with the index rp (MSC and SDC); 0: they continue the pattern of table 27 (FAC). Returns the number of bits.
static int code_level(const uint8_t *x, int M, const rate_t *rt, int tail28, int rp, uint8_t *v){
    unsigned win = 0;                    // bit d = a(i-d)
    int n = 0;
    for (int i = 0; i < M + 6; i++){
        win = ((win << 1) | (i < M ? (x[i] & 1u) : 0u)) & 0x7F;
        uint8_t b[6];
        for (int j = 0; j < 6; j++){
            unsigned m = 0;
            for (int d = 0; d < 7; d++)
                if ((GEN[j] >> (6 - d)) & 1u) m |= 1u << d;
            b[j] = (uint8_t)par7(win & m);
        }
        if (i < M || !tail28){
            const int c = i % rt->rx;
            for (int j = 0; j < 6; j++)
                if (rt->pat[j][c]) v[n++] = b[j];
        } else {
            const int c = i - M;
            for (int j = 0; j < 6; j++){
                int keep = j < 2 ? 1 : j == 2 ? TAIL_B2[rp][c] : j == 3 ? TAIL_B3[rp][c] : 0;
                if (keep) v[n++] = b[j];
            }
        }
    }
    return n;
}

// the permutation of clauses 7.3.3 and 7.6: pi[0..n-1]
static void make_perm(int *pi, int n, int t){
    int s = 1;
    while (s < n) s <<= 1;
    const int q = s / 4 - 1;
    pi[0] = 0;
    for (int i = 1; i < n; i++){
        int v = (t * pi[i - 1] + q) % s;
        while (v >= n) v = (t * v + q) % s;
        pi[i] = v;
    }
}

// 4-QAM and 16-QAM (figures 29 and 30)
static drm_cf map_cell(int pmax, const uint8_t *y0, const uint8_t *y1, int n){
    drm_cf z;
    if (pmax == 1){
        const float a = 0.70710678118654752f;
        z.re = y0[2 * n] ? -a : a;
        z.im = y0[2 * n + 1] ? -a : a;
    } else {
        const float a = 0.31622776601683794f;
        const int i0 = y0[2 * n], i1 = y1[2 * n], q0 = y0[2 * n + 1], q1 = y1[2 * n + 1];
        z.re = a * (i0 ? (i1 ? -3 : 1) : (i1 ? -1 : 3));
        z.im = a * (q0 ? (q1 ? -3 : 1) : (q1 ? -1 : 3));
    }
    return z;
}

// One channel block: u (the bits after energy dispersal) -> ncells cells. levels: 1 (4-QAM) or 2 (16-QAM) with the code rates
// rate[p] = {rx, ry}. fac = 1: the FAC (L = nu bits on the single level, no tail table).
static int encode_block(const uint8_t *u, int nu, int ncells, int levels, const int rate[2][2], int fac, drm_cf *cells){
    static uint8_t v[2][8 * 8192], y[2][8 * 8192];
    static int pi[8 * 8192];
    int off = 0;
    for (int p = 0; p < levels; p++){
        const rate_t *rt = rate_of(rate[p][0], rate[p][1]);
        if (!rt) return -1;
        int M, rp = 0;
        if (fac){
            M = nu;
        } else {
            const int avail = 2 * ncells - 12;
            M = rt->rx * (avail / rt->ry);
            rp = avail - rt->ry * (avail / rt->ry);
        }
        if (off + M > nu) return -2;
        const int nv = code_level(u + off, M, rt, !fac, rp, v[p]);
        if (nv != 2 * ncells) return -3;
        off += M;
        make_perm(pi, 2 * ncells, levels == 1 ? 21 : (p == 0 ? 13 : 21));
        for (int i = 0; i < 2 * ncells; i++) y[p][i] = v[p][pi[i]];
    }
    if (off != nu) return -4;
    for (int n = 0; n < ncells; n++) cells[n] = map_cell(levels, y[0], y[1], n);
    return 0;
}

// ---------------------------------------------------------------------------------------------------------------------
// The grid of one transmission super frame (clause 8)

static uint8_t g_kind[DRME_NFR][DRME_NS][DRME_NK];
static uint16_t g_phase[DRME_NFR][DRME_NS][DRME_NK]; // pilot phase 1/1024 cycle
static float g_amp[DRME_NFR][DRME_NS][DRME_NK];
static int g_ready, g_err;

static const signed char FAC_SET[4][12] = { // by s mod 4 (symbols 5..26): carriers of table 66
    { -82, -66, -50, -34, -18, -2, 14, 30, 46, 62, 78, 0 },     // s mod 4 = 0 (11 cells)
    { -78, -62, -46, -30, -14, 2, 18, 34, 50, 66, 82, 0 },      // 1 (11)
    { -90, -74, -58, -42, -26, -10, 6, 22, 38, 54, 70, 86 },    // 2 (12)
    { -86, -70, -54, -38, -22, -6, 10, 26, 42, 58, 74, 90 } };  // 3 (12)

static int pmod(int a, int m){ int r = a % m; return r < 0 ? r + m : r; }

static void grid_init(void){
    if (g_ready) return;
    const float A2 = 1.41421356f;
    for (int f = 0; f < DRME_NFR; f++)
        for (int s = 0; s < DRME_NS; s++){
            for (int k = DRME_KMIN; k <= DRME_KMAX; k++){
                const int ki = k - DRME_KMIN, n = s % 4, m = s / 4;
                // gain references (table 58, 59, clause 8.4.4.3.1)
                if (pmod(k - 2 - 4 * n, 16) == 0){
                    const int p = (k - 2 - 4 * n) / 16;
                    g_kind[f][s][ki] = DRME_GAIN;
                    g_phase[f][s][ki] = (uint16_t)pmod(p * p * DRM_R1024[n][m] + p * DRM_Z1024[n][m] + DRM_Q1024[n][m], 1024);
                    g_amp[f][s][ki] = (abs(k) >= 102) ? 2.0f : A2;
                }
            }
            if (s == 0)                                        // time references (table 57), they take precedence
                for (int i = 0; i < DRM_NTIME; i++){
                    const int ki = DRM_TIME_K[i] - DRME_KMIN;
                    g_kind[f][s][ki] = DRME_TIME;
                    g_phase[f][s][ki] = (uint16_t)DRM_TIME_PH[i];
                    g_amp[f][s][ki] = A2;
                }
            if ((f == 0 && s == 4) || (f == DRME_NFR - 1 && s == DRME_NS - 1)){ // AFS references (table 61)
                const short *ph = f == 0 ? DRM_AFS_PH4 : DRM_AFS_PH39;
                const unsigned char *gn = f == 0 ? DRM_AFS_GAIN4 : DRM_AFS_GAIN39;
                for (int i = 0; i < DRM_NAFS; i++){
                    const int ki = (-106 + 4 * i) - DRME_KMIN;
                    if (gn[i]) continue;                       // also a gain reference: the gain reference stays
                    g_kind[f][s][ki] = DRME_AFS;
                    g_phase[f][s][ki] = (uint16_t)ph[i];
                    g_amp[f][s][ki] = 1.0f;
                }
            }
            if (s >= 5 && s <= 26){                            // FAC (table 66): 244 cells in symbols 5..26
                const signed char *set = FAC_SET[s % 4];
                for (int i = 0; i < 12; i++){
                    if (i == 11 && (s % 4) < 2) break;
                    if (s == 26 && i >= 3) break;              // symbol 26 holds only -90, -74, -58
                    const int k = (s == 26) ? FAC_SET[2][i] : set[i];
                    if (g_kind[f][s][k - DRME_KMIN] != DRME_DATA) g_err++; // a FAC cell on a pilot: the table would be wrong
                    g_kind[f][s][k - DRME_KMIN] = DRME_FAC;
                }
            }
            if (f == 0 && s <= 4)                              // SDC: every other cell of the symbols 0..4 of the super frame
                for (int ki = 0; ki < DRME_NK; ki++)
                    if (g_kind[f][s][ki] == DRME_DATA) g_kind[f][s][ki] = DRME_SDC;
        }
    g_ready = 1;
}

int drm_e_cell_kind(int f, int s, int k){ grid_init(); return g_kind[f][s][k - DRME_KMIN]; }

// Checks the grid against the numbers of the standard: 244 FAC cells per frame (clause 8.5.2), 936 SDC cells (table 25),
// 29842 available MSC cells per super frame (table 45), the AFS reference cells that are also gain references with the
// phase of the gain reference formula (table 61), no FAC cell on a pilot. Returns 0 when all agree.
int drm_e_selfcheck(char *msg, size_t n){
    grid_init();
    int fac = 0, sdc = 0, data = 0, bad = 0;
    for (int f = 0; f < DRME_NFR; f++){
        int fc = 0;
        for (int s = 0; s < DRME_NS; s++)
            for (int ki = 0; ki < DRME_NK; ki++)
                switch (g_kind[f][s][ki]){
                case DRME_FAC: fc++; break;
                case DRME_SDC: sdc++; break;
                case DRME_DATA: data++; break;
                }
        if (fc != DRME_NFAC) bad++;
        fac += fc;
    }
    int afs_bad = 0;
    for (int w = 0; w < 2; w++){
        const int f = w ? DRME_NFR - 1 : 0, s = w ? DRME_NS - 1 : 4;
        const short *ph = w ? DRM_AFS_PH39 : DRM_AFS_PH4;
        const unsigned char *gn = w ? DRM_AFS_GAIN39 : DRM_AFS_GAIN4;
        for (int i = 0; i < DRM_NAFS; i++)
            if (gn[i] && (g_kind[f][s][-106 + 4 * i - DRME_KMIN] != DRME_GAIN || g_phase[f][s][-106 + 4 * i - DRME_KMIN] != ph[i]))
                afs_bad++;
    }
    snprintf(msg, n, "FAC %d (4 x %d), SDC %d (%d), MSC %d (%d), per-frame errors %d, FAC on pilot %d, AFS/gain phase differences %d",
             fac, DRME_NFAC, sdc, DRME_NSDC, data, DRME_NSFU + 2, bad, g_err, afs_bad);
    return !(fac == 4 * DRME_NFAC && sdc == DRME_NSDC && data == DRME_NSFU + 2 && !bad && !g_err && !afs_bad);
}

// ---------------------------------------------------------------------------------------------------------------------
// FAC and SDC contents (clauses 6.3 and 6.4)

typedef struct { uint8_t *b; int n; } bitw;
static void put(bitw *w, unsigned v, int nbits){ for (int i = nbits - 1; i >= 0; i--) w->b[w->n++] = (uint8_t)((v >> i) & 1u); }

struct drm_e {
    drm_e_cfg cfg;
    int pbytes;                          // bytes of one logical frame
    int levels, rate[2][2];              // MSC coding
    int msc_len;                         // L: bits of the multiplex frame
    drm_cf hist[6][DRME_NMUX];           // interleaved history: the last 6 multiplex frames before the cell interleaver
    int hist_pos;
    int perm[DRME_NMUX];
    unsigned superframe;
};

// protection level -> code rates of the levels (tables 29 and 31)
static void prot_rates(int qam, int prot, int rate[2][2]){
    static const int r4[4][2] = { {1,4}, {1,3}, {2,5}, {1,2} };
    static const int r16[4][2][2] = { { {1,6}, {1,2} }, { {1,4}, {4,7} }, { {1,3}, {2,3} }, { {1,2}, {3,4} } };
    if (qam == 4){ rate[0][0] = r4[prot][0]; rate[0][1] = r4[prot][1]; }
    else for (int p = 0; p < 2; p++){ rate[p][0] = r16[prot][p][0]; rate[p][1] = r16[prot][p][1]; }
}

drm_e *drm_e_open(const drm_e_cfg *cfg){
    if ((cfg->msc_qam != 4 && cfg->msc_qam != 16) || cfg->prot < 0 || cfg->prot > 3) return NULL;
    grid_init();
    drm_e *e = calloc(1, sizeof *e);
    if (!e) return NULL;
    e->cfg = *cfg;
    e->levels = cfg->msc_qam == 4 ? 1 : 2;
    prot_rates(cfg->msc_qam, cfg->prot, e->rate);
    const int avail = 2 * DRME_NMUX - 12;
    e->msc_len = 0;
    for (int p = 0; p < e->levels; p++) e->msc_len += e->rate[p][0] * (avail / e->rate[p][1]);
    e->pbytes = e->msc_len / 8;
    make_perm(e->perm, DRME_NMUX, 5);
    return e;
}
void drm_e_close(drm_e *e){ free(e); }
int  drm_e_payload_bytes(const drm_e *e){ return e->pbytes; }

// FAC block of transmission frame f of the super frame: 116 bits (clause 6.3), coded to 244 cells
static void fac_cells(const drm_e *e, int f, drm_cf *cells){
    uint8_t bits[120];
    bitw w = { bits, 0 };
    put(&w, 0, 1);                                         // base layer
    put(&w, f == 0 ? 3 : f == DRME_NFR - 1 ? 2 : 1, 2);    // identity: first (AFS index invalid), intermediate, last
    put(&w, 1, 1);                                         // robustness mode E
    put(&w, 0, 3);                                         // spectrum occupancy 100 kHz
    put(&w, 0, 1);                                         // interleaver depth 600 ms
    put(&w, e->cfg.msc_qam == 4 ? 3 : 0, 2);               // MSC mode
    put(&w, e->cfg.sdc_mode, 1);                           // SDC mode
    put(&w, e->cfg.audio ? 4 : 1, 4);                      // number of services: 1 audio service (0100), else 1 data service (0001)
    put(&w, 0, 3);                                         // reconfiguration index
    put(&w, (f & 1), 1);                                   // toggle flag: 0 for the first and third, 1 for the second and fourth
    put(&w, 0, 1);                                         // rfu
    for (int i = 0; i < 2; i++){                           // two sets of service parameters (identical for one service)
        put(&w, e->cfg.service_id & 0xFFFFFF, 24);
        put(&w, 0, 2);                                     // short id
        put(&w, 0, 1);                                     // audio CA
        put(&w, (unsigned)e->cfg.language & 15, 4);
        put(&w, e->cfg.audio ? 0 : 1, 1);                  // audio / data
        put(&w, (unsigned)e->cfg.prog_type & 31, 5);
        put(&w, 0, 1);                                     // data CA
        put(&w, 0, 6);                                     // rfa
    }
    // CRC-8 (x^8 + x^4 + x^3 + x^2 + 1) over the 108 bits plus 4 zero bits that are not transmitted
    uint8_t crcin[112];
    memcpy(crcin, bits, 108);
    memset(crcin + 108, 0, 4);
    const uint32_t crc = drm_crc(crcin, 112, 8, 0x1D);
    w.n = 108;
    put(&w, crc, 8);
    drm_prbs(bits, 116);
    static const int rate[2][2] = { {1, 4}, {0, 0} };
    encode_block(bits, 116, DRME_NFAC, 1, rate, 1, cells);
}

// SDC block (clause 6.4): AFS index, data entities, CRC-16, padding; L = 930 (rate 0,5) or 465 (rate 0,25) bits
static void sdc_cells(const drm_e *e, drm_cf *cells){
    uint8_t bits[960], data[960];
    const int lsdc = e->cfg.sdc_mode ? 465 : 930, nbytes = e->cfg.sdc_mode ? 55 : 113;
    memset(bits, 0, sizeof bits);
    bitw d = { data, 0 };
    // type 0 multiplex description: protection levels A and B (2+2 bits), stream 0: length A 0, length B (12 + 12 bits)
    put(&d, 3, 7);                                         // length of the body less 4 bits: (4 + 24 bits - 4) / 8
    put(&d, 0, 1);
    put(&d, 0, 4);
    put(&d, 0, 2);
    put(&d, (unsigned)e->cfg.prot, 2);
    put(&d, 0, 12);
    put(&d, (unsigned)e->pbytes, 12);
    // type 1 label: short id, rfu, the label as UTF-8
    const int ll = (int)strlen(e->cfg.label);
    if (ll > 0 && ll <= 64){
        put(&d, (unsigned)ll, 7);
        put(&d, 0, 1);
        put(&d, 1, 4);
        put(&d, 0, 2);
        put(&d, 0, 2);
        for (int i = 0; i < ll; i++) put(&d, (uint8_t)e->cfg.label[i], 8);
    }
    if (e->cfg.audio){                                     // type 9 audio information: AAC, stereo, 48 kHz
        put(&d, 2, 7);
        put(&d, 0, 1);
        put(&d, 9, 4);
        put(&d, 0, 2);                                     // short id
        put(&d, 0, 2);                                     // stream id
        put(&d, 0, 2);                                     // AAC
        put(&d, 0, 1);                                     // no SBR
        put(&d, e->cfg.mono ? 0 : 2, 2);                   // mono or stereo
        put(&d, 5, 3);                                     // 48 kHz
        put(&d, 0, 1);                                     // no text message
        put(&d, 0, 1);                                     // no enhancement
        put(&d, 0, 3);                                     // MPEG Surround mode: none
        put(&d, 0, 2);                                     // rfa
        put(&d, 0, 1);                                     // rfa
    }
    if (d.n > nbytes * 8){ memset(cells, 0, DRME_NSDC * sizeof *cells); return; } // does not fit: should not happen
    // AFS index 0 (the FAC says it is invalid), the data field padded with zero bytes, then the CRC-16
    bitw w = { bits, 0 };
    put(&w, 0, 4);
    memcpy(bits + 4, data, (size_t)d.n);
    w.n = 4 + nbytes * 8;
    uint8_t crcin[8 + 113 * 8];
    memset(crcin, 0, sizeof crcin);
    memcpy(crcin + 8, bits + 4, (size_t)nbytes * 8);
    const uint32_t crc = drm_crc(crcin, 8 + nbytes * 8, 16, 0x1021);
    put(&w, crc, 16);
    while (w.n < lsdc) bits[w.n++] = 0;
    drm_prbs(bits, lsdc);
    const int rate[2][2] = { { 1, e->cfg.sdc_mode ? 4 : 2 }, {0, 0} };
    encode_block(bits, lsdc, DRME_NSDC, 1, rate, 0, cells);
}

// ---------------------------------------------------------------------------------------------------------------------
// MSC and the super frame

// one multiplex frame: the logical frame of stream 0 in part B, the rest zeros, scrambled, coded; then the cell interleaver
// with the convolutional part (D = 6, clause 7.6); the result goes to out[DRME_NMUX]
static void msc_frame(drm_e *e, const uint8_t *logical, drm_cf *out){
    static uint8_t bits[16384];
    static drm_cf z[DRME_NMUX];
    memset(bits, 0, sizeof bits);
    for (int i = 0; i < e->pbytes; i++)
        for (int b = 0; b < 8; b++) bits[8 * i + b] = (logical[i] >> (7 - b)) & 1u;
    drm_prbs(bits, e->msc_len);
    encode_block(bits, e->msc_len, DRME_NMUX, e->levels, e->rate, 0, z);
    memcpy(e->hist[e->hist_pos], z, sizeof z);
    for (int i = 0; i < DRME_NMUX; i++){
        const int back = i % 6;                            // Gamma(i) = i mod D
        out[i] = e->hist[(e->hist_pos - back + 6) % 6][e->perm[i]];
    }
    e->hist_pos = (e->hist_pos + 1) % 6;
}

void drm_e_cells(drm_e *e, const uint8_t *const logical[4], drm_cf (*cells)[DRME_NK]){
    static drm_cf msc[DRME_NSFU + 2], sdc[DRME_NSDC], fac[DRME_NFAC];
    for (int f = 0; f < DRME_NFR; f++) msc_frame(e, logical[f], msc + f * DRME_NMUX);
    // the dummy cells that fill the cells lost to the super frame (clause 7.7, table 46): a (1 + j), a (1 - j)
    const float ad = e->levels == 1 ? 0.70710678f : 0.31622777f;
    msc[DRME_NSFU].re = ad, msc[DRME_NSFU].im = ad;
    msc[DRME_NSFU + 1].re = ad, msc[DRME_NSFU + 1].im = -ad;
    sdc_cells(e, sdc);
    int im = 0, is = 0;
    for (int f = 0; f < DRME_NFR; f++){
        fac_cells(e, f, fac);
        int ifc = 0;
        for (int s = 0; s < DRME_NS; s++)
            for (int ki = 0; ki < DRME_NK; ki++){
                drm_cf c = { 0, 0 };
                switch (g_kind[f][s][ki]){
                case DRME_DATA: c = msc[im < DRME_NSFU + 2 ? im : DRME_NSFU + 1]; im++; break;
                case DRME_SDC:  c = sdc[is < DRME_NSDC ? is : DRME_NSDC - 1]; is++; break;
                case DRME_FAC:  c = fac[ifc < DRME_NFAC ? ifc : DRME_NFAC - 1]; ifc++; break;
                default: {
                    const double ph = 2.0 * PI * g_phase[f][s][ki] / 1024.0;
                    c.re = (float)(g_amp[f][s][ki] * cos(ph));
                    c.im = (float)(g_amp[f][s][ki] * sin(ph));
                }
                }
                cells[f * DRME_NS + s][ki] = c;
            }
    }
    e->superframe++;
}

// ---------------------------------------------------------------------------------------------------------------------
// OFDM: the 6912-point inverse DFT of the 213 carriers (6912 = 27 x 256) as 27 inverse DFTs of 256 points. With n = 27 b + a:
//   x[27 b + a] = sum_r d_a[r] e^{+j 2 pi r b / 256},  d_a[k mod 256] = c_k e^{+j 2 pi k a / 6912}
// (the carriers -106..106 are less than 256 apart, so every residue r holds at most one carrier). The 27 transforms run side by
// side: the data is laid out [r][a] (a padded to 28 = 7 vectors of 4) so that every butterfly works on all of them at once with
// one twiddle factor, which the compiler turns into NEON. The guard interval is the end of the useful part.

#define NG8 8              // lanes per group: 256 rows x 8 lanes x (re, im) x 4 bytes = 16 kB stays in the first-level cache
#define NGRP 4             // 4 groups of 8 lanes carry the 27 transforms (32 lanes)

static float g_tkr[DRME_NK][NGRP * NG8] __attribute__((aligned(16))), g_tki[DRME_NK][NGRP * NG8] __attribute__((aligned(16)));
static unsigned char g_rev4[256];          // base-4 digit reversal of 0..255 (the input order of the radix-4 transform)
static float g_t1r[4][64], g_t1i[4][64];  // radix-4 twiddles W_L^k, W_L^2k, W_L^3k per stage (k < L/4 <= 64)
static float g_dre[256][NG8] __attribute__((aligned(16))), g_dim[256][NG8] __attribute__((aligned(16)));
static float g_w1r[4][64], g_w1i[4][64], g_w2r[4][64], g_w2i[4][64], g_w3r[4][64], g_w3i[4][64];

static void ofdm_init(void){
    static int init;
    if (init) return;
    for (int ki = 0; ki < DRME_NK; ki++)
        for (int a = 0; a < NGRP * NG8; a++){
            const double ph = a < 27 ? 2.0 * PI * (double)(((ki + DRME_KMIN) * a) % DRME_NU) / DRME_NU : 0.0;
            g_tkr[ki][a] = (float)cos(ph);
            g_tki[ki][a] = (float)sin(ph);
        }
    for (int i = 0; i < 256; i++){
        int r = 0;
        for (int d = 0; d < 4; d++) r |= ((i >> (2 * d)) & 3) << (2 * (3 - d));
        g_rev4[i] = (unsigned char)r;
    }
    for (int st = 0; st < 4; st++){
        const int L = 4 << (2 * st), q = L / 4;      // 4, 16, 64, 256
        for (int k = 0; k < q; k++){
            g_w1r[st][k] = (float)cos(2.0 * PI * k / L);
            g_w1i[st][k] = (float)sin(2.0 * PI * k / L);
            g_w2r[st][k] = (float)cos(2.0 * PI * 2 * k / L);
            g_w2i[st][k] = (float)sin(2.0 * PI * 2 * k / L);
            g_w3r[st][k] = (float)cos(2.0 * PI * 3 * k / L);
            g_w3i[st][k] = (float)sin(2.0 * PI * 3 * k / L);
        }
    }
    (void)g_t1r;
    (void)g_t1i;
    init = 1;
}

// radix-4 butterfly (positive exponent) on the 8 lanes of four rows: a1..a3 get the twiddles first
static inline void bfly4(float *restrict r0, float *restrict i0, float *restrict r1, float *restrict i1, float *restrict r2,
                         float *restrict i2, float *restrict r3, float *restrict i3, float w1r, float w1i, float w2r, float w2i, float w3r,
                         float w3i){
#ifdef __ARM_NEON
    const float32x4_t c1r = vdupq_n_f32(w1r), c1i = vdupq_n_f32(w1i), c2r = vdupq_n_f32(w2r), c2i = vdupq_n_f32(w2i),
                      c3r = vdupq_n_f32(w3r), c3i = vdupq_n_f32(w3i);
    for (int a = 0; a < NG8; a += 4){
        const float32x4_t x0r = vld1q_f32(r0 + a), x0i = vld1q_f32(i0 + a);
        float32x4_t x1r = vld1q_f32(r1 + a), x1i = vld1q_f32(i1 + a), x2r = vld1q_f32(r2 + a), x2i = vld1q_f32(i2 + a),
                    x3r = vld1q_f32(r3 + a), x3i = vld1q_f32(i3 + a);
        float32x4_t t;
        t = vmlsq_f32(vmulq_f32(x1r, c1r), x1i, c1i); x1i = vmlaq_f32(vmulq_f32(x1r, c1i), x1i, c1r); x1r = t;
        t = vmlsq_f32(vmulq_f32(x2r, c2r), x2i, c2i); x2i = vmlaq_f32(vmulq_f32(x2r, c2i), x2i, c2r); x2r = t;
        t = vmlsq_f32(vmulq_f32(x3r, c3r), x3i, c3i); x3i = vmlaq_f32(vmulq_f32(x3r, c3i), x3i, c3r); x3r = t;
        const float32x4_t s02r = vaddq_f32(x0r, x2r), s02i = vaddq_f32(x0i, x2i), d02r = vsubq_f32(x0r, x2r), d02i = vsubq_f32(x0i, x2i);
        const float32x4_t s13r = vaddq_f32(x1r, x3r), s13i = vaddq_f32(x1i, x3i), d13r = vsubq_f32(x1r, x3r), d13i = vsubq_f32(x1i, x3i);
        vst1q_f32(r0 + a, vaddq_f32(s02r, s13r));
        vst1q_f32(i0 + a, vaddq_f32(s02i, s13i));
        vst1q_f32(r1 + a, vsubq_f32(d02r, d13i));     // a0 + j a1 - a2 - j a3
        vst1q_f32(i1 + a, vaddq_f32(d02i, d13r));
        vst1q_f32(r2 + a, vsubq_f32(s02r, s13r));
        vst1q_f32(i2 + a, vsubq_f32(s02i, s13i));
        vst1q_f32(r3 + a, vaddq_f32(d02r, d13i));     // a0 - j a1 - a2 + j a3
        vst1q_f32(i3 + a, vsubq_f32(d02i, d13r));
    }
#else
    for (int a = 0; a < NG8; a++){
        const float x0r = r0[a], x0i = i0[a];
        const float x1r = r1[a] * w1r - i1[a] * w1i, x1i = r1[a] * w1i + i1[a] * w1r;
        const float x2r = r2[a] * w2r - i2[a] * w2i, x2i = r2[a] * w2i + i2[a] * w2r;
        const float x3r = r3[a] * w3r - i3[a] * w3i, x3i = r3[a] * w3i + i3[a] * w3r;
        const float s02r = x0r + x2r, s02i = x0i + x2i, d02r = x0r - x2r, d02i = x0i - x2i;
        const float s13r = x1r + x3r, s13i = x1i + x3i, d13r = x1r - x3r, d13i = x1i - x3i;
        r0[a] = s02r + s13r;
        i0[a] = s02i + s13i;
        r1[a] = d02r - d13i;
        i1[a] = d02i + d13r;
        r2[a] = s02r - s13r;
        i2[a] = s02i - s13i;
        r3[a] = d02r + d13i;
        i3[a] = d02i - d13r;
    }
#endif
}

void drm_e_ofdm(const drm_cf *cells, drm_cf *out){
    static drm_cf tmp[DRME_NU];
    ofdm_init();
    for (int g = 0; g < NGRP; g++){
        memset(g_dre, 0, sizeof g_dre);
        memset(g_dim, 0, sizeof g_dim);
        for (int ki = 0; ki < DRME_NK; ki++){
            const float cr = cells[ki].re, ci = cells[ki].im;
            const int row = g_rev4[(ki + DRME_KMIN) & 255];
            const float *wr = &g_tkr[ki][g * NG8], *wi = &g_tki[ki][g * NG8];
            for (int a = 0; a < NG8; a++){
                g_dre[row][a] = cr * wr[a] - ci * wi[a];
                g_dim[row][a] = cr * wi[a] + ci * wr[a];
            }
        }
        for (int st = 0; st < 4; st++){
            const int L = 4 << (2 * st), q = L / 4;
            for (int blk = 0; blk < 256; blk += L)
                for (int k = 0; k < q; k++){
                    const int i0 = blk + k;
                    bfly4(g_dre[i0], g_dim[i0], g_dre[i0 + q], g_dim[i0 + q], g_dre[i0 + 2 * q], g_dim[i0 + 2 * q], g_dre[i0 + 3 * q],
                          g_dim[i0 + 3 * q], g_w1r[st][k], g_w1i[st][k], g_w2r[st][k], g_w2i[st][k], g_w3r[st][k], g_w3i[st][k]);
                }
        }
        for (int b = 0; b < 256; b++)
            for (int a = 0; a < NG8 && g * NG8 + a < 27; a++){
                tmp[27 * b + g * NG8 + a].re = g_dre[b][a];
                tmp[27 * b + g * NG8 + a].im = g_dim[b][a];
            }
    }
    memcpy(out, tmp + DRME_NU - DRME_NG, DRME_NG * sizeof *out);
    memcpy(out + DRME_NG, tmp, DRME_NU * sizeof *out);
    // symbol windowing: the first DRME_WIN samples of the guard cross-fade (raised cosine) with the cyclic continuation of the
    // previous symbol, which steepens the skirts of the spectrum; the useful part (and so every receiver's FFT window) is untouched
    static drm_cf ext[DRME_WIN];
    static float ramp[DRME_WIN];
    static int have;
    if (!have){
        for (int i = 0; i < DRME_WIN; i++) ramp[i] = 0.5f * (1.0f - cosf((float)M_PI * (i + 0.5f) / DRME_WIN));
        have = 1;
    }
    for (int i = 0; i < DRME_WIN; i++){
        out[i].re = ramp[i] * out[i].re + (1.0f - ramp[i]) * ext[i].re;
        out[i].im = ramp[i] * out[i].im + (1.0f - ramp[i]) * ext[i].im;
    }
    memcpy(ext, tmp, sizeof ext);
}
