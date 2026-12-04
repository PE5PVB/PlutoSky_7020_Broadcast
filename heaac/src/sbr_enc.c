// SPDX-License-Identifier: Apache-2.0
// SBR encoder for DRM, see sbr_enc.h. The frequency band tables follow ISO/IEC 14496-3 (4.6.18.3); the Huffman tables come from
// sbr_huff.h (generated from the Apache-2.0 opencore decoder, see NOTICE). The analysis filter bank is our own 64-band complex
// modulated filter with a Kaiser window prototype: the encoder only needs band energies, not a bit-exact QMF.
#include "sbr_enc.h"
#include "sbr_huff.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

// the SBR envelopes are analysed on the input delayed by HF_DELAY samples: the AAC core reaches the decoder
// about 95 ms (4560 samples) after the SBR data of the same frame, so without it the HF leads the LF (a burst
// came out 105 ms early in the HF); with it LF and HF burst onsets agree within a block
#define HF_DELAY 4560
#define NB       64   // QMF bands
#define PROTO    640  // prototype length
#define SLOTS    30   // QMF slots per frame (1920 / 64)
#define DEC_TAPS 103

static const int V_OFFSET_48K[16] = { -4, -2, -1, 0, 1, 2, 3, 4, 5, 6, 7, 9, 11, 13, 16, 20 }; // table for 48 kHz and above
static const int K0_MIN_48K = 11;
static const int STOPFREQ_48K[13] = { 21, 23, 25, 27, 29, 32, 35, 38, 41, 45, 49, 54, 59 };

struct sbr_enc {
    sbr_cfg cfg;
    int k0, k2;                      // first and last (exclusive) SBR QMF band
    int nmaster, master[64];
    int nhi, hi[64], nlo, lo[64];    // band edges
    int nnoise, noise[8];
    float proto[PROTO];
    float hist[2][PROTO];            // QMF input history (newest first)
    float dec_h[DEC_TAPS], dec_x[2][DEC_TAPS];
    int dec_phase;
    int gain_steps;
    float *dly;   // HF analysis: delayed input, HF_DELAY frames x channels
};

// ---------------------------------------------------------------------------------------------------------------------------------
// FFT (128 points)

static float tw_re[64], tw_im[64];     // e^{-2 pi i k / 128}
static float pre_re[128], pre_im[128]; // e^{-i pi m / 128}
static int tables_done;
static void init_trig(void){
    if (tables_done) return;
    for (int k = 0; k < 64; k++){
        tw_re[k] = (float)cos(-2 * M_PI * k / 128.0);
        tw_im[k] = (float)sin(-2 * M_PI * k / 128.0);
    }
    for (int m = 0; m < 128; m++){
        pre_re[m] = (float)cos(-M_PI * m / 128.0);
        pre_im[m] = (float)sin(-M_PI * m / 128.0);
    }
    tables_done = 1;
}

static void fft128(float *re, float *im){
    const int n = 128;
    for (int i = 1, j = 0; i < n; i++){
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j){
            float t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }
    for (int len = 2; len <= n; len <<= 1){
        const int step = n / len;
        for (int i = 0; i < n; i += len)
            for (int k = 0; k < len / 2; k++){
                const float wr = tw_re[k * step], wi = tw_im[k * step];
                const int a = i + k, b = i + k + len / 2;
                const float xr = re[b] * wr - im[b] * wi, xi = re[b] * wi + im[b] * wr;
                re[b] = re[a] - xr; im[b] = im[a] - xi;
                re[a] += xr; im[a] += xi;
            }
    }
}

static double bessel_i0(double x){
    double s = 1, t = 1;
    for (int k = 1; k < 40; k++){
        t *= (x / (2 * k)) * (x / (2 * k));
        s += t;
    }
    return s;
}

// ---------------------------------------------------------------------------------------------------------------------------------
// frequency band tables (ISO/IEC 14496-3, 4.6.18.3.2)

static int round_i(double x) { return (int)floor(x + 0.5); }

// the bands of one region as band widths: current(i) = round(start * (stop/start)^(i/n)), width = difference
static void calc_bands(int *diff, int start, int stop, int n){
    int prev = start;
    for (int i = 1; i <= n; i++){
        const int cur = round_i(start * pow((double)stop / start, (double)i / n));
        diff[i - 1] = cur - prev;
        prev = cur;
    }
}
static int cmp_int(const void *a, const void *b) { return *(const int *)a - *(const int *)b; }

// master frequency band table (freq_scale 2 = 10 bands per octave, alter_scale 1), returns its number of bands
static int make_master(int *v, int k0, int k2, int freq_scale, int alter_scale){
    int nb = 0;
    if (freq_scale > 0){
        const int bpo = freq_scale == 1 ? 12 : freq_scale == 2 ? 10 : 8;
        const double w1 = alter_scale == 0 ? 0.5 : 0.384615384615386;
        int k[3] = { k0, k2, k2 }, regions = 1;
        if (k2 > (int)(k0 * 2.2449)){
            regions = 2;
            k[1] = 2 * k0;
        }
        int d[64], d2[64], n1 = 0, n2 = 0;
        v[0] = k0;
        for (int reg = 0; reg < regions; reg++){
            if (reg == 0){
                n1 = 2 * round_i(bpo * log2((double)k[1] / k[0]) / 2.0);
                calc_bands(d, k[0], k[1], n1);
                qsort(d, (size_t)n1, sizeof(int), cmp_int);
                for (int i = 0; i < n1; i++) v[i + 1] = v[i] + d[i];
                nb = n1;
            } else {
                n2 = 2 * round_i(bpo * w1 * log2((double)k[2] / k[1]) / 2.0);
                calc_bands(d2, k[1], k[2], n2);
                qsort(d2, (size_t)n2, sizeof(int), cmp_int);
                if (d[n1 - 1] > d2[0]){
                    int change = d[n1 - 1] - d2[0];
                    if (change > (d2[n2 - 1] - d2[0]) / 2) change = (d2[n2 - 1] - d2[0]) / 2;
                    d2[0] += change;
                    d2[n2 - 1] -= change;
                    qsort(d2, (size_t)n2, sizeof(int), cmp_int);
                }
                for (int i = 0; i < n2; i++) v[nb + i + 1] = v[nb + i] + d2[i];
                nb += n2;
            }
        }
    } else { // linear
        int n, dk, k2a;
        if (alter_scale){
            n = (k2 - k0) / 2;
            dk = 1;
            k2a = k0 + n;
        } else {
            n = k2 - k0;
            if (n & 1) n--;
            dk = 2;
            k2a = k0 + n * 2;
        }
        int diff[64], k2d = k2 - k2a;
        for (int i = 0; i < n; i++) diff[i] = dk;
        int incr = 0, i = 0;
        if (k2d < 0){ incr = 1; i = 0; }
        if (k2d > 0){ incr = -1; i = n - 1; }
        while (k2d != 0){
            diff[i] -= incr;
            i += incr;
            k2d += incr;
        }
        v[0] = k0;
        for (int j = 0; j < n; j++) v[j + 1] = v[j] + diff[j];
        nb = n;
    }
    return nb;
}

// the noise band table: the low resolution table cut down to n bands
static void downsample_lo(int *out, int nout, const int *ref, int nref){
    int idx[16], org = nref, res = nout, i = 0;
    idx[0] = 0;
    while (org > 0){
        i++;
        const int step = org / res;
        org -= step;
        res--;
        idx[i] = idx[i - 1] + step;
    }
    for (int j = 0; j <= i; j++) out[j] = ref[idx[j]];
}

static void make_tables(sbr_enc *e){
    int k0 = K0_MIN_48K + V_OFFSET_48K[e->cfg.start_freq], k2 = e->cfg.stop_freq < 13 ? STOPFREQ_48K[e->cfg.stop_freq] : 64;
    if (k2 > 64) k2 = 64;
    if (k2 - k0 > 32) k2 = k0 + 32; // fs >= 48 kHz: at most 32 bands
    e->k0 = k0;
    e->k2 = k2;
    e->nmaster = make_master(e->master, k0, k2, 2, 1);
    e->nhi = e->nmaster; // xover_band = 0
    memcpy(e->hi, e->master, sizeof(int) * (size_t)(e->nmaster + 1));
    if (e->nhi % 2 == 0){
        e->nlo = e->nhi / 2;
        for (int i = 0; i <= e->nlo; i++) e->lo[i] = e->hi[2 * i];
    } else {
        e->nlo = (e->nhi + 1) / 2;
        e->lo[0] = e->hi[0];
        for (int i = 1; i <= e->nlo; i++) e->lo[i] = e->hi[2 * i - 1];
    }
    const int lsb = e->lo[0], usb = e->lo[e->nlo];
    e->nnoise = (int)floor(2 * log2((double)usb / lsb) + 0.5); // noise_bands = 2 per octave
    if (e->nnoise < 1) e->nnoise = 1;
    downsample_lo(e->noise, e->nnoise, e->lo, e->nlo);
}

// ---------------------------------------------------------------------------------------------------------------------------------

sbr_enc *sbr_enc_open(const sbr_cfg *cfg){
    if (cfg->channels < 1 || cfg->channels > 2 || cfg->start_freq < 0 || cfg->start_freq > 15 || cfg->stop_freq < 0 ||
        cfg->stop_freq > 13)
        return NULL;
    init_trig();
    sbr_enc *e = calloc(1, sizeof *e);
    e->dly = calloc((size_t)HF_DELAY * 2, sizeof(float));
    if (!e) return NULL;
    e->cfg = *cfg;
    make_tables(e);
    if (e->nhi < 1 || e->nhi > 48 || e->nnoise > 5){
        free(e);
        return NULL;
    }
    // analysis prototype: Kaiser windowed sinc, cut-off = half a band (fs/256)
    const double beta = 9.0;
    double sum = 0;
    for (int n = 0; n < PROTO; n++){
        const double t = n - (PROTO - 1) / 2.0, r = 2.0 * n / (PROTO - 1) - 1.0;
        const double s = t == 0 ? 1.0 : sin(M_PI * t / 128.0) / (M_PI * t / 128.0);
        e->proto[n] = (float)(s * bessel_i0(beta * sqrt(1 - r * r)) / bessel_i0(beta));
        sum += e->proto[n];
    }
    for (int n = 0; n < PROTO; n++) e->proto[n] = (float)(e->proto[n] / sum);
    // decimation filter 48 -> 24 kHz: low pass at the crossover (a little above it) so that the core carries what the SBR does not
    {
        const double fc = (e->k0 * 375.0 + 250.0) / 48000.0; // cycles per sample, edge of the pass band
        double s2 = 0;
        for (int n = 0; n < DEC_TAPS; n++){
            const double t = n - (DEC_TAPS - 1) / 2.0, r = 2.0 * n / (DEC_TAPS - 1) - 1.0;
            const double sn = t == 0 ? 2 * fc : sin(2 * M_PI * fc * t) / (M_PI * t);
            e->dec_h[n] = (float)(sn * bessel_i0(8.0 * sqrt(1 - r * r)) / bessel_i0(8.0));
            s2 += e->dec_h[n];
        }
        for (int n = 0; n < DEC_TAPS; n++) e->dec_h[n] = (float)(e->dec_h[n] / s2);
    }
    return e;
}

void sbr_enc_close(sbr_enc *e) { free(e->dly); free(e); }
int  sbr_enc_k0(const sbr_enc *e) { return e->k0; }
int  sbr_enc_crossover_hz(const sbr_enc *e) { return e->k0 * 375; }
void sbr_enc_set_gain_steps(sbr_enc *e, int steps) { e->gain_steps = steps; }

// ---------------------------------------------------------------------------------------------------------------------------------
// bit writer: one bit per byte

typedef struct { uint8_t *b; int n; } bits;
static void put(bits *w, unsigned v, int n){
    for (int i = n - 1; i >= 0; i--) w->b[w->n++] = (uint8_t)((v >> i) & 1u);
}
static void put_huff(bits *w, const sbr_huff *h, int delta){
    if (delta > h->lav) delta = h->lav;
    if (delta < -h->lav) delta = -h->lav;
    const int s = delta + h->lav;
    put(w, h->code[s], h->len[s]);
}

// CRC-8, x^8 + x^4 + x^3 + x^2 + 1, register all ones, result inverted (ES 201 980 annex D)
static uint8_t crc8_bits(const uint8_t *b, int n){
    unsigned r = 0xFF;
    for (int i = 0; i < n; i++){
        const unsigned fb = ((b[i] & 1u) ^ (r >> 7)) & 1u;
        r = (r << 1) & 0xFF;
        if (fb) r ^= 0x1D;
    }
    return (uint8_t)~r;
}

// ---------------------------------------------------------------------------------------------------------------------------------
// analysis

// 30 slots of 64 samples -> |X|^2 per slot and band (re, im kept only as power)
static void analyse(sbr_enc *e, int ch, const float *x, int stride, float pow_out[SLOTS][NB]){
    float *h = e->hist[ch];
    for (int t = 0; t < SLOTS; t++){
        memmove(h + 64, h, sizeof(float) * (PROTO - 64));
        for (int i = 0; i < 64; i++) h[i] = x[(t * 64 + 63 - i) * stride]; // newest first
        float u[128];
        for (int m = 0; m < 128; m++){
            float s = 0;
            for (int j = 0; j < 5; j++) s += ((j & 1) ? -1.0f : 1.0f) * h[m + 128 * j] * e->proto[m + 128 * j];
            u[m] = s;
        }
        float re[128], im[128];
        for (int m = 0; m < 128; m++){
            re[m] = u[m] * pre_re[m];
            im[m] = u[m] * pre_im[m];
        }
        fft128(re, im);
        for (int k = 0; k < NB; k++) pow_out[t][k] = re[k] * re[k] + im[k] * im[k];
    }
}

// energy of the bands [edge[b], edge[b+1]) over the whole frame
static void band_energy(float pw[SLOTS][NB], const int *edge, int nb, double *out){
    for (int b = 0; b < nb; b++){
        double s = 0;
        for (int t = 0; t < SLOTS; t++)
            for (int k = edge[b]; k < edge[b + 1]; k++) s += pw[t][k];
        out[b] = s / ((double)SLOTS * (edge[b + 1] - edge[b]));
    }
}

// ---------------------------------------------------------------------------------------------------------------------------------
// one channel's envelope and noise floor values for the single envelope of the frame

typedef struct { int nenv, env[48]; int nnoise, noise[8]; } chan_data;

static void channel_values(sbr_enc *e, float pw[SLOTS][NB], chan_data *c){
    const int *edge = e->cfg.lo_res ? e->lo : e->hi;
    const int nb = e->cfg.lo_res ? e->nlo : e->nhi;
    double en[48];
    band_energy(pw, edge, nb, en);
    c->nenv = nb;
    for (int b = 0; b < nb; b++){
        // the decoder's unit: E = 64 * 2^(sf / 2) for the 1.5 dB resolution; the input is scaled to 16 bit sample values
        const double e16 = en[b] * 32768.0 * 32768.0;
        // + 27 steps (40.5 dB): measured against a DRM decoder, the scale of its QMF against ours (white noise in 9..16 kHz decodes
        // at the level of the input)
        int sf = round_i(2.0 * log2((e16 + 1e-9) / 64.0)) + 27 + e->gain_steps;
        if (sf < 0) sf = 0;
        if (sf > 127) sf = 127;
        c->env[b] = sf;
    }
    c->nnoise = e->nnoise;
    for (int j = 0; j < e->nnoise; j++) c->noise[j] = e->cfg.noise_index;
}

static void write_frame_info(bits *w, int lo_res){
    put(w, 0, 2);          // FIXFIX
    put(w, 0, 2);          // one envelope (log2 of the number of envelopes)
    put(w, lo_res ? 0 : 1, 1); // frequency resolution of the envelope: 1 = high
}

static void write_env(bits *w, const chan_data *c){
    put(w, (unsigned)c->env[0], 7); // 1.5 dB: one envelope in a FIXFIX frame is always coded with this resolution
    for (int b = 1; b < c->nenv; b++) put_huff(w, &SBR_SBRENVLEVEL10F, c->env[b] - c->env[b - 1]);
}
static void write_noise(bits *w, const chan_data *c){
    put(w, (unsigned)c->noise[0], 5);
    for (int j = 1; j < c->nnoise; j++) put_huff(w, &SBR_SBRENVLEVEL11F, c->noise[j] - c->noise[j - 1]);
}

int sbr_enc_frame(sbr_enc *e, const float *in, float *core, uint8_t *out, int *nbits, int send_header){
    const int ch = e->cfg.channels;
    // core signal: low pass and decimation by 2
    for (int c = 0; c < ch; c++)
        for (int i = 0; i < SBR_CORE_SAMPLES; i++){
            for (int s = 0; s < 2; s++){
                memmove(e->dec_x[c] + 1, e->dec_x[c], (DEC_TAPS - 1) * sizeof(float));
                e->dec_x[c][0] = in[(2 * i + s) * ch + c];
            }
            float a = 0;
            for (int n = 0; n < DEC_TAPS; n++) a += e->dec_h[n] * e->dec_x[c][n];
            core[i * ch + c] = a;
        }
    // envelope and noise floor values
    static float pw[2][SLOTS][NB];
    chan_data cd[2];
    // the analysis input: this frame delayed by HF_DELAY samples (see HF_DELAY)
    static float *allbuf = NULL;
    if (!allbuf) allbuf = malloc(sizeof(float) * (HF_DELAY + SBR_CORE_SAMPLES * 2) * 2);
    const int nseg = SBR_CORE_SAMPLES * 2 * ch;
    memcpy(allbuf, e->dly, sizeof(float) * HF_DELAY * ch);
    memcpy(allbuf + HF_DELAY * ch, in, sizeof(float) * nseg);
    const float *seg = allbuf;
    memcpy(e->dly, allbuf + nseg, sizeof(float) * HF_DELAY * ch);
    for (int c = 0; c < ch; c++){
        analyse(e, c, seg + c, ch, pw[c]);
        channel_values(e, pw[c], &cd[c]);
    }
    // the bit stream after the CRC byte: header flag, header, data
    static uint8_t buf[SBR_MAX_BITS];
    bits w = { buf, 0 };
    put(&w, send_header ? 1 : 0, 1);
    if (send_header){
        put(&w, 0, 1);                       // bs_amp_res (1.5 dB; a single envelope is always coded so)
        put(&w, (unsigned)e->cfg.start_freq, 4);
        put(&w, (unsigned)e->cfg.stop_freq, 4);
        put(&w, 0, 3);                       // bs_xover_band
        put(&w, 0, 2);                       // reserved
        put(&w, 0, 1);                       // bs_header_extra_1: freq_scale 2, alter_scale 1, noise_bands 2 (defaults)
        put(&w, 0, 1);                       // bs_header_extra_2: limiter defaults
    }
    put(&w, 0, 1);                           // bs_data_extra
    if (ch == 1){
        put(&w, 0, 1);                       // bs_coupling: in the DRM (scalable) syntax a mono element has it too, always 0
        write_frame_info(&w, e->cfg.lo_res);
        put(&w, 0, 1);                       // envelope coded in frequency direction
        put(&w, 0, 1);                       // noise floor in frequency direction
        for (int i = 0; i < e->nnoise; i++) put(&w, 0, 2); // inverse filtering off
        write_env(&w, &cd[0]);
        write_noise(&w, &cd[0]);
        put(&w, 0, 1);                       // no additional harmonics
        put(&w, 0, 1);                       // no extended data
    } else {
        put(&w, 0, 1);                       // bs_coupling = 0: left and right independent
        write_frame_info(&w, e->cfg.lo_res);
        write_frame_info(&w, e->cfg.lo_res);
        for (int c = 0; c < 2; c++){ put(&w, 0, 1); put(&w, 0, 1); }
        for (int c = 0; c < 2; c++)
            for (int i = 0; i < e->nnoise; i++) put(&w, 0, 2);
        write_env(&w, &cd[0]);
        write_env(&w, &cd[1]);
        write_noise(&w, &cd[0]);
        write_noise(&w, &cd[1]);
        put(&w, 0, 1);
        put(&w, 0, 1);
        put(&w, 0, 1);                       // no extended data
    }
    // CRC over these bits, in front of them
    const uint8_t crc = crc8_bits(buf, w.n);
    for (int i = 0; i < 8; i++) out[i] = (uint8_t)((crc >> (7 - i)) & 1u);
    memcpy(out + 8, buf, (size_t)w.n);
    *nbits = w.n + 8;
    return 0;
}
