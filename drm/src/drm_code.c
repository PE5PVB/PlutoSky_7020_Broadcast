// SPDX-License-Identifier: Apache-2.0
// Multilevel coding of ETSI ES 201 980 clause 7.3 for all robustness modes: convolutional mother code of rate 1/6, puncturing
// (tables 27 and 28), bit interleaver (7.3.3) and the 4-, 16- and 64-QAM mapping (7.4).
#include "drm_code.h"
#include <string.h>

typedef struct { int rx, ry, cols; uint8_t pat[6][8]; } rate_t;

// table 27 (the rates of tables 29..32, 36..39 and of the FAC)
static const rate_t RATES[] = {
    { 1, 6, 1, { {1}, {1}, {1}, {1}, {1}, {1} } },
    { 1, 4, 1, { {1}, {1}, {1}, {1}, {0}, {0} } },
    { 1, 3, 1, { {1}, {1}, {1}, {0}, {0}, {0} } },
    { 2, 5, 2, { {1, 1}, {1, 1}, {1, 0}, {0, 0}, {0, 0}, {0, 0} } },
    { 1, 2, 1, { {1}, {1}, {0}, {0}, {0}, {0} } },
    { 4, 7, 4, { {1, 1, 1, 1}, {1, 0, 1, 0}, {0, 1, 0, 0}, {0}, {0}, {0} } },
    { 3, 5, 3, { {1, 1, 1}, {1, 0, 1}, {0}, {0}, {0}, {0} } },
    { 2, 3, 2, { {1, 1}, {1, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0} } },
    { 3, 4, 3, { {1, 1, 1}, {1, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0} } },
    { 4, 5, 4, { {1, 1, 1, 1}, {1, 0, 0, 0}, {0}, {0}, {0}, {0} } },
    { 7, 8, 7, { {1, 1, 1, 1, 1, 1, 1}, {1, 0, 0, 0, 0, 0, 0}, {0}, {0}, {0}, {0} } },
    { 8, 9, 8, { {1, 1, 1, 1, 1, 1, 1, 1}, {1, 0, 0, 0, 0, 0, 0, 0}, {0}, {0}, {0}, {0} } },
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
__attribute__((optimize("O3"))) // the programs are built with -O2 for size; this inner loop is twice as fast with -O3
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
void drm_make_perm(int *pi, int n, int t){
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

// 4-QAM, 16-QAM and 64-QAM (figures 30, 29 and 26): the bits of cell n are y[p][2n] for the real axis and y[p][2n + 1] for the
// imaginary axis, level p = 0 first
static drm_cf map_cell(int pmax, uint8_t y[3][DRM_BLOCKMAX], int n){
    drm_cf z;
    if (pmax == 1){
        const float a = 0.70710678118654752f;
        z.re = y[0][2 * n] ? -a : a;
        z.im = y[0][2 * n + 1] ? -a : a;
    } else if (pmax == 2){
        const float a = 0.31622776601683794f;
        const int i0 = y[0][2 * n], i1 = y[1][2 * n], q0 = y[0][2 * n + 1], q1 = y[1][2 * n + 1];
        z.re = a * (i0 ? (i1 ? -3 : 1) : (i1 ? -1 : 3));
        z.im = a * (q0 ? (q1 ? -3 : 1) : (q1 ? -1 : 3));
    } else {
        const float a = 0.15430334996209191f;  // 1 / sqrt(42)
        const int i0 = y[0][2 * n], i1 = y[1][2 * n], i2 = y[2][2 * n];
        const int q0 = y[0][2 * n + 1], q1 = y[1][2 * n + 1], q2 = y[2][2 * n + 1];
        // real axis, (i0 i1 i2): -7a 111, -5a 011, -3a 101, -1a 001, 1a 110, 3a 010, 5a 100, 7a 000
        // imaginary axis, (q0 q1 q2): 7a 000, 5a 100, 3a 010, 1a 110, -1a 001, -3a 101, -5a 011, -7a 111
        const int re = i2 ? (i1 ? (i0 ? -7 : -5) : (i0 ? -3 : -1)) : (i1 ? (i0 ? 1 : 3) : (i0 ? 5 : 7));
        const int im = q2 ? (q1 ? (q0 ? -7 : -5) : (q0 ? -3 : -1)) : (q1 ? (q0 ? 1 : 3) : (q0 ? 5 : 7));
        z.re = a * (float)re;
        z.im = a * (float)im;
    }
    return z;
}

// One channel block: u (the bits after energy dispersal) -> ncells cells. levels: 1 (4-QAM), 2 (16-QAM) or 3 (64-QAM) with the code rates
// rate[p] = {rx, ry}. fac = 1: the FAC (L = nu bits on the single level, no tail table). EEP only (no higher protected part).
int drm_encode_block(const uint8_t *u, int nu, int ncells, int levels, const int rate[][2], int fac, drm_cf *cells){
    static uint8_t v[3][DRM_BLOCKMAX], y[3][DRM_BLOCKMAX];
    static int pi[DRM_BLOCKMAX];
    if (2 * ncells > DRM_BLOCKMAX || levels < 1 || levels > 3) return -5;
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
        // bit interleavers (7.3.3): 4-QAM t0 = 21; 16-QAM t0 = 13, t1 = 21; 64-QAM only levels 1 and 2 with t1 = 13, t2 = 21
        const int t = levels == 1 ? 21 : levels == 2 ? (p == 0 ? 13 : 21) : (p == 0 ? 0 : p == 1 ? 13 : 21);
        if (t == 0){
            memcpy(y[p], v[p], (size_t)(2 * ncells));
        } else {
            drm_make_perm(pi, 2 * ncells, t);
            for (int i = 0; i < 2 * ncells; i++) y[p][i] = v[p][pi[i]];
        }
    }
    if (off != nu) return -4;
    for (int n = 0; n < ncells; n++) cells[n] = map_cell(levels, y, n);
    return 0;
}
