// SPDX-License-Identifier: Apache-2.0
#include "drm30_ofdm.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define STAGES 3
#define MAXTAPS 64

// one polyphase interpolation stage by 4
typedef struct {
    int L, P;                      // interpolation factor, taps per phase
    float h[MAXTAPS];              // the prototype, L * P taps, gain L
    drm_cf hist[MAXTAPS];          // the last P input samples, newest at [0]
} stage_t;

struct drm30_ofdm {
    const drm30_grid *g;
    int nu, ng, win;               // samples at 48 kHz, cross-fade length
    drm_cf *tw;                    // e^{j 2 pi n / nu}
    drm_cf *u, *sym;               // the useful part, the symbol
    drm_cf *ext;                   // the first `win` samples of the previous useful part (its cyclic continuation)
    int have;
    float *ramp;
    stage_t st[STAGES];
    float scale;
};

static double bessel_i0(double x){
    double s = 1, t = 1;
    for (int k = 1; k < 40; k++){
        t *= (x / (2.0 * k)) * (x / (2.0 * k));
        s += t;
    }
    return s;
}

// lowpass prototype of L * P taps (Kaiser window), cutoff fc, sample rate fs, gain L
static void design(stage_t *s, int L, int P, double fc, double fs, double beta){
    const int N = L * P;
    double sum = 0;
    for (int n = 0; n < N; n++){
        const double x = n - (N - 1) / 2.0;
        const double sinc = x == 0 ? 2 * fc / fs : sin(2 * M_PI * fc / fs * x) / (M_PI * x);
        const double r = 2.0 * n / (N - 1) - 1.0;
        const double w = bessel_i0(beta * sqrt(1 - r * r)) / bessel_i0(beta);
        s->h[n] = (float)(sinc * w);
        sum += s->h[n];
    }
    for (int n = 0; n < N; n++) s->h[n] = (float)(s->h[n] * L / sum);
    s->L = L;
    s->P = P;
    memset(s->hist, 0, sizeof s->hist);
}

// one input sample -> L output samples
static void stage_run(stage_t *s, drm_cf x, drm_cf *y){
    memmove(s->hist + 1, s->hist, (size_t)(s->P - 1) * sizeof s->hist[0]);
    s->hist[0] = x;
    for (int m = 0; m < s->L; m++){
        float re = 0, im = 0;
        for (int j = 0; j < s->P; j++){
            const float h = s->h[j * s->L + m];
            re += h * s->hist[j].re;
            im += h * s->hist[j].im;
        }
        y[m].re = re;
        y[m].im = im;
    }
}

drm30_ofdm *drm30_ofdm_open(const drm30_grid *g){
    drm30_ofdm *o = calloc(1, sizeof *o);
    if (!o) return NULL;
    o->g = g;
    o->nu = g->nu;
    o->ng = g->ng;
    o->win = g->ng / 8 < 16 ? g->ng / 8 : 16;   // a short cross-fade: the guard interval stays almost entirely a clean cyclic prefix
    o->tw = malloc((size_t)o->nu * sizeof *o->tw);
    o->u = malloc((size_t)o->nu * sizeof *o->u);
    o->sym = malloc((size_t)(o->nu + o->ng) * sizeof *o->sym);
    o->ext = calloc((size_t)o->win, sizeof *o->ext);
    o->ramp = malloc((size_t)o->win * sizeof *o->ramp);
    if (!o->tw || !o->u || !o->sym || !o->ext || !o->ramp){ drm30_ofdm_close(o); return NULL; }
    for (int n = 0; n < o->nu; n++){
        o->tw[n].re = (float)cos(2 * M_PI * n / o->nu);
        o->tw[n].im = (float)sin(2 * M_PI * n / o->nu);
    }
    for (int i = 0; i < o->win; i++) o->ramp[i] = 0.5f * (1.0f - cosf((float)M_PI * (i + 0.5f) / o->win));
    // 48 -> 192 kHz: pass 16 kHz, stop 32 kHz; 192 -> 768: stop 160; 768 -> 3072: stop 750 (all about 75 dB)
    design(&o->st[0], 4, 15, 24000.0, 192000.0, 7.0);
    design(&o->st[1], 4, 8, 88000.0, 768000.0, 7.0);
    design(&o->st[2], 4, 6, 380000.0, 3072000.0, 7.0);
    // the rms of the useful part is about sqrt(used carriers x 1.1): scaled to 1
    int used = 0;
    for (int ki = 0; ki < g->nk; ki++) used += g->kind[1][1][ki] != DRM30_UNUSED;
    o->scale = 1.0f / sqrtf(1.1f * (float)used);
    return o;
}

void drm30_ofdm_close(drm30_ofdm *o){
    if (!o) return;
    free(o->tw);
    free(o->u);
    free(o->sym);
    free(o->ext);
    free(o->ramp);
    free(o);
}

int drm30_ofdm_symbol_samples(const drm30_ofdm *o){ return 64 * (o->nu + o->ng); }

void drm30_ofdm_symbol(drm30_ofdm *o, const drm_cf *cells, drm_cf *out){
    const int nu = o->nu, ng = o->ng, kmin = o->g->kmin, nk = o->g->nk;
    memset(o->u, 0, (size_t)nu * sizeof *o->u);
    for (int ki = 0; ki < nk; ki++){
        const float cr = cells[ki].re, ci = cells[ki].im;
        if (cr == 0 && ci == 0) continue;
        int kk = (kmin + ki) % nu;
        if (kk < 0) kk += nu;
        int idx = 0;
        for (int n = 0; n < nu; n++){
            const drm_cf t = o->tw[idx];
            o->u[n].re += cr * t.re - ci * t.im;
            o->u[n].im += cr * t.im + ci * t.re;
            idx += kk;
            if (idx >= nu) idx -= nu;
        }
    }
    // guard interval + useful part; the first `win` samples cross-fade with the cyclic continuation of the previous symbol
    memcpy(o->sym, o->u + (nu - ng), (size_t)ng * sizeof *o->sym);
    memcpy(o->sym + ng, o->u, (size_t)nu * sizeof *o->sym);
    for (int i = 0; i < o->win; i++){
        const float a = o->ramp[i];
        o->sym[i].re = a * o->sym[i].re + (1.0f - a) * o->ext[i].re;
        o->sym[i].im = a * o->sym[i].im + (1.0f - a) * o->ext[i].im;
    }
    memcpy(o->ext, o->u, (size_t)o->win * sizeof *o->ext);
    // 48 kHz -> 3.072 MS/s
    int n = 0;
    for (int i = 0; i < nu + ng; i++){
        drm_cf x = o->sym[i], a[4], b[16];
        x.re *= o->scale;
        x.im *= o->scale;
        stage_run(&o->st[0], x, a);
        for (int p = 0; p < 4; p++){
            stage_run(&o->st[1], a[p], b);                       // 4 outputs per input
            for (int q = 0; q < 4; q++){
                drm_cf c[4];
                stage_run(&o->st[2], b[q], c);
                for (int r = 0; r < 4; r++) out[n++] = c[r];
            }
        }
    }
}
