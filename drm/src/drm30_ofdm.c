// SPDX-License-Identifier: Apache-2.0
#include "drm30_ofdm.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#ifdef __ARM_NEON
#include <arm_neon.h>
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define STAGES  3
#define MAXTAPS 16                 // taps per phase of any stage (15, 8 and 6)
#define MAXIN   1280               // samples of the longest symbol at 48 kHz (modes A and B)
#define CHUNK   32                 // inputs of the second stage per block: the three stages work on L1-sized blocks (32 -> 128 -> 512 -> 2048)

// ---- mixed radix FFT (positive exponent, no scaling) --------------------------------------------------------------------------
#define MAXFAC 12
typedef struct { int n, nfac, fac[MAXFAC]; drm_cf *tw; drm_cf *tmp; } fft_t;

static int fft_init(fft_t *f, int n){
    f->n = n;
    f->nfac = 0;
    int m = n;
    while (m > 1){
        int p = 2;
        while (m % p) p++;
        f->fac[f->nfac++] = p;
        m /= p;
    }
    f->tw = malloc((size_t)n * sizeof *f->tw);
    f->tmp = malloc((size_t)n * sizeof *f->tmp);
    if (!f->tw || !f->tmp) return -1;
    for (int k = 0; k < n; k++){
        f->tw[k].re = (float)cos(2 * M_PI * k / n);
        f->tw[k].im = (float)sin(2 * M_PI * k / n);
    }
    return 0;
}

// out[0..n) = DFT of in[0], in[stride], ... (n points), the factors fac[0..] left: n = p * m
static void fft_rec(const fft_t *f, const drm_cf *in, drm_cf *out, int n, int stride, int level){
    if (n == 1){
        out[0] = in[0];
        return;
    }
    const int p = f->fac[level], m = n / p;
    for (int q = 0; q < p; q++) fft_rec(f, in + (size_t)q * stride, out + (size_t)q * m, m, stride * p, level + 1);
    const int step = f->n / n;                       // W_n^x = tw[x * step]
    if (p == 2){
        for (int k = 0; k < m; k++){
            const drm_cf w = f->tw[k * step], a = out[k], b = out[k + m];
            const float tr = b.re * w.re - b.im * w.im, ti = b.re * w.im + b.im * w.re;
            out[k].re = a.re + tr;
            out[k].im = a.im + ti;
            out[k + m].re = a.re - tr;
            out[k + m].im = a.im - ti;
        }
        return;
    }
    drm_cf t[16], y[16];
    for (int k = 0; k < m; k++){
        for (int q = 0; q < p; q++){
            const drm_cf w = f->tw[(size_t)(q * k % n) * step], v = out[q * m + k];
            t[q].re = v.re * w.re - v.im * w.im;
            t[q].im = v.re * w.im + v.im * w.re;
        }
        for (int r = 0; r < p; r++){
            float re = 0, im = 0;
            for (int q = 0; q < p; q++){
                const drm_cf w = f->tw[(size_t)((q * r % p) * (n / p)) * step];   // W_p^{q r}
                re += t[q].re * w.re - t[q].im * w.im;
                im += t[q].re * w.im + t[q].im * w.re;
            }
            y[r].re = re;
            y[r].im = im;
        }
        for (int r = 0; r < p; r++) out[r * m + k] = y[r];
    }
}

// ---- polyphase interpolation stage by 4 ----------------------------------------------------------------------------------------
typedef struct {
    int P;
    float h[MAXTAPS][4] __attribute__((aligned(16)));   // h[j][m]: tap j of phase m
    float xr[MAXTAPS - 1 + MAXIN], xi[MAXTAPS - 1 + MAXIN];   // history (P - 1) + the current block (the first stage takes a whole symbol)
} stage_t;

struct drm30_ofdm {
    const drm30_grid *g;
    int nu, ng, win;               // samples at 48 kHz, cross-fade length
    fft_t fft;
    drm_cf *spec, *u;              // the carriers, the useful part
    float *sr, *si;                // guard interval and useful part, scaled, as separate real and imaginary arrays
    float *ext_r, *ext_i;          // the first `win` samples of the previous useful part (its cyclic continuation)
    float *ramp;
    float b1r[4 * MAXIN], b1i[4 * MAXIN];       // output of the first stage (192 kHz) for a whole symbol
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

// lowpass prototype of 4 * P taps (Kaiser window), cutoff fc, sample rate fs (the output rate of the stage), gain 4
static void stage_init(stage_t *s, int P, double fc, double fs, double beta){
    const int L = 4, N = L * P;
    double h[4 * MAXTAPS], sum = 0;
    for (int n = 0; n < N; n++){
        const double x = n - (N - 1) / 2.0;
        const double sinc = x == 0 ? 2 * fc / fs : sin(2 * M_PI * fc / fs * x) / (M_PI * x);
        const double r = 2.0 * n / (N - 1) - 1.0;
        h[n] = sinc * bessel_i0(beta * sqrt(1 - r * r)) / bessel_i0(beta);
        sum += h[n];
    }
    s->P = P;
    for (int j = 0; j < P; j++)
        for (int m = 0; m < L; m++) s->h[j][m] = (float)(h[j * L + m] * L / sum);
    memset(s->xr, 0, sizeof s->xr);
    memset(s->xi, 0, sizeof s->xi);
}

// n inputs (sr, si) -> 4 n outputs (yr, yi)
static void stage_run(stage_t *s, const float *sr, const float *si, int n, float *yr, float *yi){
    const int P = s->P;
    memcpy(s->xr + P - 1, sr, (size_t)n * sizeof(float));
    memcpy(s->xi + P - 1, si, (size_t)n * sizeof(float));
    const float *xr = s->xr + P - 1, *xi = s->xi + P - 1;
#ifdef __ARM_NEON
    float32x4_t hv[MAXTAPS];
    for (int j = 0; j < P; j++) hv[j] = vld1q_f32(s->h[j]);
    for (int i = 0; i < n; i++){
        float32x4_t ar = vdupq_n_f32(0), ai = vdupq_n_f32(0);
        for (int j = 0; j < P; j++){
            ar = vmlaq_n_f32(ar, hv[j], xr[i - j]);
            ai = vmlaq_n_f32(ai, hv[j], xi[i - j]);
        }
        vst1q_f32(yr + 4 * i, ar);
        vst1q_f32(yi + 4 * i, ai);
    }
#else
    for (int i = 0; i < n; i++)
        for (int m = 0; m < 4; m++){
            float ar = 0, ai = 0;
            for (int j = 0; j < P; j++){
                ar += s->h[j][m] * xr[i - j];
                ai += s->h[j][m] * xi[i - j];
            }
            yr[4 * i + m] = ar;
            yi[4 * i + m] = ai;
        }
#endif
    memmove(s->xr, s->xr + n, (size_t)(P - 1) * sizeof(float));   // the last P - 1 inputs become the history
    memmove(s->xi, s->xi + n, (size_t)(P - 1) * sizeof(float));
}

drm30_ofdm *drm30_ofdm_open(const drm30_grid *g){
    drm30_ofdm *o = calloc(1, sizeof *o);
    if (!o) return NULL;
    o->g = g;
    o->nu = g->nu;
    o->ng = g->ng;
    o->win = g->ng / 8 < 16 ? g->ng / 8 : 16;   // a short cross-fade: the guard interval stays almost entirely a clean cyclic prefix
    const int S = o->nu + o->ng;
    o->spec = malloc((size_t)o->nu * sizeof *o->spec);
    o->u = malloc((size_t)o->nu * sizeof *o->u);
    o->sr = malloc((size_t)(S + 8) * sizeof(float));
    o->si = malloc((size_t)(S + 8) * sizeof(float));
    o->ext_r = calloc((size_t)o->win, sizeof(float));
    o->ext_i = calloc((size_t)o->win, sizeof(float));
    o->ramp = malloc((size_t)o->win * sizeof(float));
    if (!o->spec || !o->u || !o->sr || !o->si || !o->ext_r || !o->ext_i || !o->ramp || fft_init(&o->fft, o->nu) != 0){
        drm30_ofdm_close(o);
        return NULL;
    }
    // 48 -> 192 kHz: pass 16 kHz, stop 32 kHz; 192 -> 768: stop 160; 768 -> 3072: stop 750 (all about 75 dB)
    stage_init(&o->st[0], 15, 24000.0, 192000.0, 7.0);
    stage_init(&o->st[1], 8, 88000.0, 768000.0, 7.0);
    stage_init(&o->st[2], 6, 380000.0, 3072000.0, 7.0);
    for (int i = 0; i < o->win; i++) o->ramp[i] = 0.5f * (1.0f - cosf((float)M_PI * (i + 0.5f) / o->win));
    // the rms of the useful part is about sqrt(used carriers x 1.1): scaled to 1
    int used = 0;
    for (int ki = 0; ki < g->nk; ki++) used += g->kind[1][1][ki] != DRM30_UNUSED;
    o->scale = 1.0f / sqrtf(1.1f * (float)used);
    return o;
}

void drm30_ofdm_close(drm30_ofdm *o){
    if (!o) return;
    free(o->fft.tw); free(o->fft.tmp); free(o->spec); free(o->u); free(o->sr); free(o->si); free(o->ext_r); free(o->ext_i); free(o->ramp);
    free(o);
}

int drm30_ofdm_symbol_samples(const drm30_ofdm *o){ return 64 * (o->nu + o->ng); }

// the symbol at 48 kHz (guard interval + useful part) in o->sr / o->si, scaled
static void make_symbol(drm30_ofdm *o, const drm_cf *cells){
    const int nu = o->nu, ng = o->ng, kmin = o->g->kmin, nk = o->g->nk;
    memset(o->spec, 0, (size_t)nu * sizeof *o->spec);
    for (int ki = 0; ki < nk; ki++){
        int kk = (kmin + ki) % nu;
        if (kk < 0) kk += nu;
        o->spec[kk] = cells[ki];
    }
    fft_rec(&o->fft, o->spec, o->u, nu, 1, 0);
    float *ur = o->sr + ng, *ui = o->si + ng;       // the useful part sits behind the guard interval
    for (int n = 0; n < nu; n++){
        ur[n] = o->u[n].re;
        ui[n] = o->u[n].im;
    }
    // guard interval = the end of the useful part; its first `win` samples cross-fade with the cyclic continuation of the previous symbol
    memcpy(o->sr, ur + (nu - ng), (size_t)ng * sizeof(float));
    memcpy(o->si, ui + (nu - ng), (size_t)ng * sizeof(float));
    for (int i = 0; i < o->win; i++){
        const float a = o->ramp[i];
        o->sr[i] = a * o->sr[i] + (1.0f - a) * o->ext_r[i];
        o->si[i] = a * o->si[i] + (1.0f - a) * o->ext_i[i];
    }
    memcpy(o->ext_r, ur, (size_t)o->win * sizeof(float));
    memcpy(o->ext_i, ui, (size_t)o->win * sizeof(float));
    for (int i = 0; i < nu + ng; i++){
        o->sr[i] *= o->scale;
        o->si[i] *= o->scale;
    }
}

// 48 kHz -> 192 kHz for the whole symbol, then 192 -> 768 -> 3072 kHz in small blocks; `emit` gets 16 x CHUNK x 4 = 2048 samples at a time
typedef void (*emit_t)(void *ctx, const float *re, const float *im, int n);
static void run_stages(drm30_ofdm *o, emit_t emit, void *ctx){
    const int S = o->nu + o->ng;
    stage_run(&o->st[0], o->sr, o->si, S, o->b1r, o->b1i);
    float b2r[4 * CHUNK], b2i[4 * CHUNK], b3r[16 * CHUNK], b3i[16 * CHUNK];
    for (int c = 0; c < 4 * S; c += CHUNK){
        const int n = 4 * S - c < CHUNK ? 4 * S - c : CHUNK;
        stage_run(&o->st[1], o->b1r + c, o->b1i + c, n, b2r, b2i);          // n -> 4 n
        stage_run(&o->st[2], b2r, b2i, 4 * n, b3r, b3i);                    // 4 n -> 16 n
        emit(ctx, b3r, b3i, 16 * n);
    }
}

static void emit_float(void *ctx, const float *re, const float *im, int n){
    drm_cf **p = ctx;
    for (int i = 0; i < n; i++){
        (*p)[i].re = re[i];
        (*p)[i].im = im[i];
    }
    *p += n;
}

void drm30_ofdm_symbol(drm30_ofdm *o, const drm_cf *cells, drm_cf *out){
    make_symbol(o, cells);
    drm_cf *p = out;
    run_stages(o, emit_float, &p);
}

typedef struct { int16_t *p; float gain; } i16ctx;
static void emit_i16(void *ctx, const float *re, const float *im, int n){
    i16ctx *c = ctx;
    int i = 0;
#ifdef __ARM_NEON
    const float32x4_t g = vdupq_n_f32(c->gain);
    for (; i + 4 <= n; i += 4){
        int16x4x2_t v;
        v.val[0] = vqmovn_s32(vcvtq_s32_f32(vmulq_f32(vld1q_f32(re + i), g)));
        v.val[1] = vqmovn_s32(vcvtq_s32_f32(vmulq_f32(vld1q_f32(im + i), g)));
        vst2_s16(c->p + 2 * i, v);
    }
#endif
    for (; i < n; i++){
        float a = re[i] * c->gain, b = im[i] * c->gain;
        c->p[2 * i] = (int16_t)(a > 32767 ? 32767 : a < -32768 ? -32768 : a);
        c->p[2 * i + 1] = (int16_t)(b > 32767 ? 32767 : b < -32768 ? -32768 : b);
    }
    c->p += 2 * n;
}

void drm30_ofdm_symbol_i16(drm30_ofdm *o, const drm_cf *cells, int16_t *iq, float gain){
    make_symbol(o, cells);
    i16ctx c = { iq, gain };
    run_stages(o, emit_i16, &c);
}
