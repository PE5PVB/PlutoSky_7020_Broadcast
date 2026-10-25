// SPDX-License-Identifier: Apache-2.0
#include "drm30.h"
#include "drm30_tables.h"
#include <math.h>
#include <string.h>

// table 49: carrier range per mode and spectrum occupancy (0 0 = not defined)
static const short KRANGE[4][6][2] = {
    { { 2, 102 }, { 2, 114 }, { -102, 102 }, { -114, 114 }, { -98, 314 }, { -110, 350 } },
    { { 1, 91 }, { 1, 103 }, { -91, 91 }, { -103, 103 }, { -87, 279 }, { -99, 311 } },
    { { 0, 0 }, { 0, 0 }, { 0, 0 }, { -69, 69 }, { 0, 0 }, { -67, 213 } },
    { { 0, 0 }, { 0, 0 }, { 0, 0 }, { -44, 44 }, { 0, 0 }, { -43, 135 } },
};
static const int NS[4] = { 15, 15, 20, 24 };                 // table 47
static const int NU[4] = { 1152, 1024, 704, 448 };           // Tu at 48 kHz
static const int NG[4] = { 128, 256, 256, 352 };             // Tg at 48 kHz (2,67 / 5,33 / 5,33 / 7,33 ms)
static const int SDCSYM[4] = { 2, 2, 3, 3 };                 // clause 8.5.3.1
// table 60 (x, y, k0) and the distance of the boosted gain references to the edges (table 59)
static const int GX[4] = { 4, 2, 2, 1 }, GY[4] = { 5, 3, 2, 3 }, GK0[4] = { 2, 1, 1, 1 }, GBOOST[4] = { 4, 2, 2, 1 };

static int pmod(long a, long m){ long r = a % m; return (int)(r < 0 ? r + m : r); }

static drm30_cf unit(double amp, int theta1024){
    const double a = 2.0 * M_PI * theta1024 / 1024.0;
    drm30_cf c = { (float)(amp * cos(a)), (float)(amp * sin(a)) };
    return c;
}

int drm30_grid_make(drm30_grid *g, int mode, int occ){
    if (mode < 0 || mode > 3 || occ < 0 || occ > 5 || KRANGE[mode][occ][1] == 0) return -1;
    memset(g, 0, sizeof *g);
    g->mode = mode;
    g->occ = occ;
    g->kmin = KRANGE[mode][occ][0];
    g->kmax = KRANGE[mode][occ][1];
    g->nk = g->kmax - g->kmin + 1;
    g->ns = NS[mode];
    g->nsdc_sym = SDCSYM[mode];
    g->nu = NU[mode];
    g->ng = NG[mode];
    const int x = GX[mode], y = GY[mode], k0 = GK0[mode];
    const double r2 = sqrt(2.0);
    for (int s = 0; s < g->ns; s++){
        const int n = s % y, m = s / y;
        for (int k = g->kmin; k <= g->kmax; k++){
            const int ki = k - g->kmin;
            uint8_t kind = DRM30_DATA;
            drm30_cf v = { 0, 0 };
            if (mode == DRM30_A ? (k >= -1 && k <= 1) : k == 0) kind = DRM30_UNUSED;
            // gain references (table 58), boosted near the edges (table 59)
            else if (pmod(k - k0 - n * x, x * y) == 0){
                const int p = (k - k0 - n * x) / (x * y);
                const int th = pmod(4L * DRM30_Z256[mode][n][m] + (long)p * DRM30_W1024[mode][n][m] +
                                        (long)p * p * (1 + s) * DRM30_Q1024[mode], 1024);
                const int boost = k == g->kmin || k == g->kmin + GBOOST[mode] || k == g->kmax || k == g->kmax - GBOOST[mode];
                kind = DRM30_GAIN;
                v = unit(boost ? 2.0 : r2, th);
            }
            // time references (symbol 0) and frequency references (all symbols) take precedence
            if (kind != DRM30_UNUSED){
                if (s == 0)
                    for (int i = 0; i < DRM30_NTIME[mode]; i++)
                        if (DRM30_TIME_K[mode][i] == k){
                            kind = DRM30_TIME;
                            v = unit(r2, DRM30_TIME_PH[mode][i]);
                        }
                for (int i = 0; i < 3; i++)
                    if (DRM30_FREQ_K[mode][i] == k){
                        const int odd = (s & 1) && mode == DRM30_D && k != 28;
                        kind = DRM30_FREQ;
                        v = unit(r2, (DRM30_FREQ_PH[mode][i] + (odd ? 512 : 0)) & 1023);
                    }
            }
            for (int f = 0; f < DRM30_NFR; f++) g->kind[f][s][ki] = kind;
            g->val[s][ki] = v;
        }
    }
    // FAC (tables 62..65), every frame
    g->nfac = DRM30_NFAC;
    for (int i = 0; i < DRM30_NFAC; i++){
        const int s = DRM30_FAC_S[mode][i], k = DRM30_FAC_K[mode][i];
        if (k < g->kmin || k > g->kmax) return -2;
        for (int f = 0; f < DRM30_NFR; f++){
            if (g->kind[f][s][k - g->kmin] != DRM30_DATA) return -3;       // would collide with a pilot
            g->kind[f][s][k - g->kmin] = DRM30_FAC;
        }
    }
    // SDC: the first symbols of the first frame
    for (int s = 0; s < g->nsdc_sym; s++)
        for (int ki = 0; ki < g->nk; ki++)
            if (g->kind[0][s][ki] == DRM30_DATA){
                g->kind[0][s][ki] = DRM30_SDC;
                g->nsdc++;
            }
    for (int f = 0; f < DRM30_NFR; f++)
        for (int s = 0; s < g->ns; s++)
            for (int ki = 0; ki < g->nk; ki++)
                if (g->kind[f][s][ki] == DRM30_DATA) g->ndata[f]++;
    return 0;
}

int drm30_nsfa(const drm30_grid *g){ return g->ndata[0] + g->ndata[1] + g->ndata[2]; }
