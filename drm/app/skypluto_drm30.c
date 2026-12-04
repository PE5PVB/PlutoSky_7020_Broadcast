// SPDX-License-Identifier: Apache-2.0
// skypluto-drm30: real-time DRM30 (robustness modes A, B, C, D) transmitter for the Pluto, the counterpart of skypluto-drm (mode E).
//
//   I2S input (48 kHz stereo, read from the FPGA's audio FIFO) -> decimation to 24 kHz -> resampler with rate control -> AAC at 24 kHz
//   (DRM format) -> audio super frames (400 ms) -> MSC/SDC/FAC coding -> OFDM at 48 kHz, interpolated to 3.072 MS/s -> 16-bit I/Q
//   through `iio_writedev` into the stock DMA path, which the FPGA (bitstream B1D00027 and later, control register 0x64 bit 4) takes
//   instead of its own OFDM block.
//
// Threads: I/O (audio FIFO -> ring), encoder (audio -> coded cells), modulator (cells -> OFDM -> pipe, blocking: the DMA sets the
// pace). The audio clock of the source differs from the transmitter's (the PicoAudio runs about 977 ppm fast): the resampler
// ratio follows the audio latency (a PI loop, as in skypluto-dab).
//
//   skypluto-drm30 [-M A|B|C|D] [-O spectrum occupancy 0..5] [-q 16|64] [-p protection 0..3] [-d sdc 4|16] [-L long interleaving] [-m mono]
//                  [-S status file] [-T test tone Hz] [-s label] [-i service id hex] [-t programme type] [-l language] [-x text file]
//                  [-b audio bandwidth Hz] [-g gain 0..3] [-N dry run: no hardware, paced to real time and discarded] [-v]
#define _GNU_SOURCE
#include "../src/drm_audio.h"
#include "../src/drm_text.h"
#include "../src/drm30_mod.h"
#include "../src/drm30_ofdm.h"
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <pthread.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#define WFM_BASE 0x7C440000UL
#define MAP_LEN  0x1000
#define R_DAB    0x64
#define R_AUDIO  0x6C
#define R_AUDCNT 0x70
#define DAB_DRM  0x10            // 0x64 bit 4: I/Q from the DMA path
#define DDS      "cf-ad9361-dds-core-lpc"

#define FS          48000                            // the rate of the audio FIFO of the FPGA
// The audio ring runs at the AAC core rate (24 kHz, clause 5.4.1: 24 kHz for robustness modes A..D); with the HE-AAC add-on (-H) it runs
// at the 48 kHz of the FIFO and the add-on does the decimation, the SBR and the AAC.
static int g_he = 0, g_fa = 24000, g_sfs = DRMA_FRAMES * DRMA_SAMPLES;
#define FA          g_fa
#define SF_SAMPLES  g_sfs                            // 9600 at 24 kHz, 19200 at 48 kHz: one audio super frame of 400 ms
#define SF_MAX      (4 * DRMA_FRAMES * DRMA_SAMPLES)             // floats (stereo) of one audio super frame at 48 kHz
#define NSUP        3                                // audio super frames in a transmission super frame (1200 ms)
#define AUD_RING    262144                           // stereo samples (5.5 s at 48 kHz)
#define AUD_TARGET  (g_he ? 9600 : 4800)             // the audio buffer the loop starts with (200 ms)
#define DEC_TAPS    103                              // the decimation by 2 from 48 to 24 kHz: pass 11 kHz, stop 13 kHz
#define DRM30_FS    3072000
#define RS_TAPS     16
#define RS_PH       256
#define RC_KP       (0.5 * 24000.0 / g_fa)           // ppm per sample of latency error
#define RC_KI       (2.0e-4 * 24000.0 / g_fa)        // ppm per sample per super frame (1200 ms)
#define RC_MAX      2000.0                           // ppm: the Pico's I2S clock is +977 ppm (48.047 kHz)
#define RC_TRIM     0.002                            // ppm per sample of slow latency error (the trim after the start, ~40 s time constant)
#define RC_TRIM_MAX 30.0                             // ppm: the trim never moves the rate more than this
#define OUT_RMS     0.08                             // rms of the output signal (full scale 1.0), like the DAB signal
#define CELLQ       3                                // coded super frames waiting for the modulator

static volatile sig_atomic_t g_stop = 0;
static volatile uint32_t *g_reg = NULL;
static int o_mode = 1, o_occ = 3, o_sdc = 4, o_long = 0, o_verbose = 0, o_gain = 0, o_qam = 16, o_prot = 0, o_bw = 11000, o_dry = 0, o_mono = 0, o_pty = 10, o_lang = 4;
static const char *o_pfile = NULL;      // -P: test source: raw float32 stereo 48 kHz played in a loop instead of the I2S input
static const char *o_he = NULL;         // -H: the HE-AAC add-on (skypluto-heaac); without it the built-in AAC-LC encoder is used
static const char *o_textfile = NULL;   // -x: the text message is read from this file (UTF-8, changes are picked up)
static double o_tone = 0.0;
static unsigned o_sid = 0xE01234;
static const char *o_label = "PlutoSky", *o_status = NULL;

static float aud_ring[AUD_RING][2];
static atomic_uint aud_w, aud_r;
static unsigned aud_fill(void){ return atomic_load(&aud_w) - atomic_load(&aud_r); }
static atomic_ullong g_in_total, g_enc_samples, g_ofdm_symbols;
static atomic_uint st_underflow, st_silence, st_resync, st_ovf, st_sf;
static atomic_ullong t_enc_us, t_ofdm_us, t_write_us, t_aac_us, t_code_us; // thread CPU and wall time spent, in us (status line)
static double g_ppm_now = 0.0;
static atomic_int g_ppm_x10;          // for the status line
static atomic_int g_lead_ms;          // how far the modulator is ahead of real time

static uint32_t rd(unsigned off){ return g_reg[off / 4]; }
static void wr(unsigned off, uint32_t v){ g_reg[off / 4] = v; }
static double cpu_s(void){ // CPU time of the calling thread
    struct timespec t;
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
}
static double now_s(void){
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
}
static void on_signal(int sig){ (void)sig; g_stop = 1; }

// ---- polyphase resampler (Kaiser windowed sinc, 16 taps, 256 phases, linear between phases) as in skypluto-dab -------------
static float rs_h[RS_PH + 1][RS_TAPS];
static double rs_pos = 0.0;
static double bessel_i0(double x){
    double s = 1, t = 1;
    for (int k = 1; k < 30; k++){
        t *= (x / (2 * k)) * (x / (2 * k));
        s += t;
    }
    return s;
}
static void rs_init(void){
    const double beta = 8.0, fc = 0.92;
    for (int p = 0; p <= RS_PH; p++){
        double sum = 0, frac = (double)p / RS_PH;
        for (int k = 0; k < RS_TAPS; k++){
            double t = (k - (RS_TAPS / 2 - 1)) - frac;
            double w = fabs(t) >= RS_TAPS / 2
                               ? 0
                               : bessel_i0(beta * sqrt(1 - (t / (RS_TAPS / 2)) * (t / (RS_TAPS / 2)))) / bessel_i0(beta);
            double s = t == 0 ? fc : sin(M_PI * fc * t) / (M_PI * t);
            rs_h[p][k] = (float)(s * w);
            sum += s * w;
        }
        for (int k = 0; k < RS_TAPS; k++) rs_h[p][k] /= (float)sum;
    }
}
static void rs_run(float *out, int n, double ratio){
    unsigned base = atomic_load(&aud_r);
    for (int i = 0; i < n; i++){
        int ip = (int)rs_pos;
        double fr = (rs_pos - ip) * RS_PH;
        int ph = (int)fr;
        float a = (float)(fr - ph), l = 0, r = 0;
        for (int k = 0; k < RS_TAPS; k++){
            float h = rs_h[ph][k] + a * (rs_h[ph + 1][k] - rs_h[ph][k]);
            const float *x = aud_ring[(base + ip + k) % AUD_RING];
            l += h * x[0];
            r += h * x[1];
        }
        out[2 * i] = l;
        out[2 * i + 1] = r;
        rs_pos += ratio;
    }
    int adv = (int)rs_pos;
    rs_pos -= adv;
    atomic_store(&aud_r, base + adv);
}

// ---- decimation 48 -> 24 kHz (Kaiser lowpass, 103 taps), on the way into the ring ----------------------------------------------
static float dec_h[DEC_TAPS];
static float dec_x[2][DEC_TAPS];          // the last inputs of both channels, newest at [0]
static int dec_phase;
static void dec_init(void){
    const double fc = 12000.0 / FS, beta = 7.0;
    double sum = 0;
    for (int n = 0; n < DEC_TAPS; n++){
        const double x = n - (DEC_TAPS - 1) / 2.0;
        const double sinc = x == 0 ? 2 * fc : sin(2 * M_PI * fc * x) / (M_PI * x);
        const double rr = 2.0 * n / (DEC_TAPS - 1) - 1.0;
        dec_h[n] = (float)(sinc * bessel_i0(beta * sqrt(1 - rr * rr)) / bessel_i0(beta));
        sum += dec_h[n];
    }
    for (int n = 0; n < DEC_TAPS; n++) dec_h[n] = (float)(dec_h[n] / sum);
}
// one input pair; returns 1 and the output pair on every second call
static int dec_push(float l, float r, float *ol, float *orr){
    memmove(dec_x[0] + 1, dec_x[0], (DEC_TAPS - 1) * sizeof(float));
    memmove(dec_x[1] + 1, dec_x[1], (DEC_TAPS - 1) * sizeof(float));
    dec_x[0][0] = l;
    dec_x[1][0] = r;
    if (dec_phase ^= 1) return 0;
    float a = 0, b = 0;
    for (int n = 0; n < DEC_TAPS; n++){
        a += dec_h[n] * dec_x[0][n];
        b += dec_h[n] * dec_x[1][n];
    }
    *ol = a;
    *orr = b;
    return 1;
}

// ---- I/O thread: the FPGA's audio FIFO into the ring -----------------------------------------------------------------------
static void *io_thread(void *arg){
    (void)arg;
    double t_prev = 0.0;
    static int lim_run = 0;
    // test source from a file (-P): paced by the clock, delivered like the FIFO would
    static float *pbuf = NULL;
    static long pn = 0, ppos = 0;
    double p_t0 = 0, p_done = 0;
    if (o_pfile){
        FILE *pf = fopen(o_pfile, "rb");
        if (pf){
            fseek(pf, 0, SEEK_END);
            pn = ftell(pf) / (long)(2 * sizeof(float));
            fseek(pf, 0, SEEK_SET);
            pbuf = malloc((size_t)pn * 2 * sizeof(float));
            if (pbuf && fread(pbuf, 2 * sizeof(float), (size_t)pn, pf) != (size_t)pn) pn = 0;
            fclose(pf);
        }
        if (!pbuf || pn < 48000){ fprintf(stderr, "test source %s unusable\n", o_pfile); g_stop = 1; }
        p_t0 = now_s();
    }
    while (!g_stop){
        if (o_dry){ usleep(20000); continue; }
        if (o_pfile){
            const double due = (now_s() - p_t0) * FS - p_done;
            unsigned w = atomic_load(&aud_w), room = AUD_RING - RS_TAPS - aud_fill(), kept = 0;
            for (long i = 0; i < (long)due; i++){
                float ol, orr;
                const float xl = pbuf[2 * ppos], xr = pbuf[2 * ppos + 1];
                if (++ppos >= pn) ppos = 0;
                if (g_he ? (ol = xl, orr = xr, 1) : dec_push(xl, xr, &ol, &orr)){
                    if (kept == room) continue;
                    aud_ring[(w + kept) % AUD_RING][0] = ol;
                    aud_ring[(w + kept) % AUD_RING][1] = orr;
                    kept++;
                }
            }
            p_done += (double)(long)due;
            atomic_store(&aud_w, w + kept);
            atomic_fetch_add(&g_in_total, (unsigned long long)(long)due);
            usleep(2000);
            continue;
        }
        unsigned n = rd(R_AUDCNT);
        const double t_now = now_s();
        if (n >= 1023 && t_prev > 0){ // the FIFO count of some bitstreams reads 1024 while a pointer wraps: never more than arrived
            unsigned est = (unsigned)((t_now - t_prev) * FS * 0.98);
            // a count of 1024 for a few ms is the pointer-wrap bug of old bitstreams; when it lasts the FIFO really is full (the thread was
            // held up): then read it all, or it stays full and every later read of 98 % of the arrivals loses 2 % of the audio for good
            if (est < n && ++lim_run <= 10) n = est;
            else {
                lim_run = 0;
                atomic_fetch_add(&st_ovf, 1);
            }
        }
        else lim_run = 0;
        t_prev = t_now;
        unsigned w = atomic_load(&aud_w), room = AUD_RING - RS_TAPS - aud_fill(), kept = 0;
        for (unsigned i = 0; i < n; i++){
            uint32_t v = rd(R_AUDIO);
            if (o_tone > 0) continue;
            float ol, orr;
            const float xl = (float)(int16_t)(v >> 16) * (1.0f / 32768.0f), xr = (float)(int16_t)(v & 0xFFFF) * (1.0f / 32768.0f);
            if (g_he ? (ol = xl, orr = xr, 1) : dec_push(xl, xr, &ol, &orr)){
                if (kept == room) continue;
                aud_ring[(w + kept) % AUD_RING][0] = ol;
                aud_ring[(w + kept) % AUD_RING][1] = orr;
                kept++;
            }
        }
        atomic_store(&aud_w, w + kept);
        atomic_fetch_add(&g_in_total, n);
        usleep(2000);
    }
    return NULL;
}

// ---- encoder thread: audio -> coded cells ----------------------------------------------------------------------------------
static drm30 *g_m;
static const drm30_grid *g_g;
static drm_audio *g_au;
static int g_pb, g_symaud;               // bytes of a logical frame; audio samples (24 kHz) per OFDM symbol
static drm_cf (*g_cells[CELLQ])[DRM30_MAXCAR];
static atomic_uint cq_w, cq_r;
static double g_lat_target = 0.0, g_integ = 0.0, g_seed_ppm = 0.0, g_eavg = 0.0;
static int g_primed = 0, g_seeded = 0, g_steady = 0, g_retarget = 0;
static double g_seed_t0 = 0.0;
static unsigned long long g_seed_in0 = 0;

// ---- the HE-AAC add-on (skypluto-heaac): audio in on a pipe, audio super frames out ------------------------------------------
static int he_in = -1, he_out = -1, he_bytes = 0;
static pid_t he_pid = -1;
static int he_params(int kbps, int *ks, int *kf){ // SBR start and stop band from the bit rate of the channel (crossover 6.4 .. 10 kHz)
    *ks = kbps < 14 ? 9 : kbps < 20 ? 11 : kbps < 28 ? 12 : kbps < 40 ? 13 : 14;
    *kf = 8;
    return 0;
}
static int he_start(const char *path, int super_bytes, int mono){
    int a[2], b[2];
    if (pipe(a) != 0 || pipe(b) != 0) return -1;
    char sb[16], ks[8], kf[8];
    int k0, k1;
    he_params((int)(super_bytes * 8 / 0.4 / 1000), &k0, &k1);
    snprintf(sb, sizeof sb, "%d", super_bytes);
    snprintf(ks, sizeof ks, "%d", k0);
    snprintf(kf, sizeof kf, "%d", k1);
    pid_t p = fork();
    if (p < 0) return -1;
    if (p == 0){
        dup2(a[0], 0);
        dup2(b[1], 1);
        close(a[0]); close(a[1]); close(b[0]); close(b[1]);
        if (mono) execl(path, path, "-S", sb, "-k", ks, "-K", kf, "-m", (char *)NULL);
        else execl(path, path, "-S", sb, "-k", ks, "-K", kf, (char *)NULL);
        _exit(127);
    }
    close(a[0]);
    close(b[1]);
    he_in = a[1];
    he_out = b[0];
    he_pid = p;
    he_bytes = super_bytes;
    return 0;
}
static int he_superframe(const float *pcm, uint8_t *out){
    const size_t n = sizeof(float) * (size_t)SF_SAMPLES * 2;
    for (size_t put = 0; put < n;){
        ssize_t r = write(he_in, (const char *)pcm + put, n - put);
        if (r <= 0) return -1;
        put += (size_t)r;
    }
    for (int got = 0; got < he_bytes;){
        ssize_t r = read(he_out, out + got, (size_t)(he_bytes - got));
        if (r <= 0) return -1;
        got += (int)r;
    }
    return 0;
}

static double latency(void){
    // audio waiting + audio coded but not yet sent (at g_symaud audio samples per OFDM symbol): moves only with the clock difference
    const long long coded = (long long)atomic_load(&g_enc_samples) - (long long)atomic_load(&g_ofdm_symbols) * g_symaud;
    return (double)aud_fill() + (double)coded;
}

static void *enc_thread(void *arg){
    (void)arg;
    static float pcm[NSUP * SF_MAX];
    static uint8_t sf[NSUP][4200];
    static double tone_l = 0, tone_r = 0;
    static uint8_t lbuf[NSUP][4200];
    static drm_text txt;
    static time_t txt_mtime = 0;
    drm_text_init(&txt);
    while (!g_stop){
        if (atomic_load(&cq_w) - atomic_load(&cq_r) >= CELLQ - 1){
            if (!g_steady){ // the queue is full for the first time: from here the latency includes the queued super frames
                g_steady = 1;
                g_retarget = 1;
            }
            usleep(5000);
            continue;
        }
        const double ratio = 1.0 + g_ppm_now * 1e-6;
        int was_primed = g_primed;
        if (o_tone > 0){
            for (int i = 0; i < NSUP * SF_SAMPLES; i++){
                pcm[2 * i] = 0.25f * (float)sin(tone_l);
                pcm[2 * i + 1] = 0.25f * (float)sin(tone_r);
                tone_l = fmod(tone_l + 2 * M_PI * o_tone / FA, 2 * M_PI);
                tone_r = fmod(tone_r + 2 * M_PI * 1.5 * o_tone / FA, 2 * M_PI);
            }
        } else {
            const unsigned need = (unsigned)ceil(NSUP * SF_SAMPLES * ratio + rs_pos) + RS_TAPS;
            if (!g_primed && aud_fill() >= AUD_TARGET + need) g_primed = 1;
            if (g_primed && aud_fill() < need) g_primed = 0;
            if (g_primed){
                // a long stall: skip what piled up instead of slewing it away
                double excess = was_primed ? latency() - g_lat_target : (double)aud_fill() - (double)(AUD_TARGET + need);
                if ((excess > (g_he ? 4800 : 2400) && !g_retarget) || aud_fill() > AUD_RING - RS_TAPS - 2 * NSUP * SF_SAMPLES){
                    unsigned room = aud_fill() - need, skip = excess > 0 ? (unsigned)excess : 0;
                    if (skip > room) skip = room;
                    atomic_fetch_add(&aud_r, skip);
                    atomic_fetch_add(&st_resync, 1); if (o_verbose && atomic_load(&st_resync) < 12) fprintf(stderr, "resync: excess %.0f fill %u need %u was_primed %d lat %.0f target %.0f\n", excess, aud_fill(), need, was_primed, latency(), g_lat_target);
                    was_primed = 0;
                }
                rs_run(pcm, NSUP * SF_SAMPLES, ratio);
            } else {
                memset(pcm, 0, sizeof pcm);
                atomic_fetch_add(&st_silence, 1);
            }
        }
        const double c0 = g_he ? now_s() : cpu_s(); // with the add-on: wall time (its CPU time is in another process)
        for (int i = 0; i < NSUP; i++)
            if ((g_he ? he_superframe(pcm + (size_t)i * SF_SAMPLES * 2, sf[i]) : drm_audio_superframe(g_au, pcm + (size_t)i * SF_SAMPLES * 2, sf[i])) != 0){
                fprintf(stderr, "audio super frame failed\n");
                g_stop = 1;
                return NULL;
            }
        if (o_textfile){ // the text message: the file is read again when it changed
            struct stat st;
            if (stat(o_textfile, &st) == 0 && st.st_mtime != txt_mtime){
                txt_mtime = st.st_mtime;
                char buf[DRMT_MAXTEXT + 2] = { 0 };
                FILE *tf = fopen(o_textfile, "r");
                if (tf){
                    size_t n = fread(buf, 1, DRMT_MAXTEXT + 1, tf);
                    fclose(tf);
                    while (n > 0 && (buf[n - 1] == '\n' || buf[n - 1] == '\r')) n--;
                    buf[n] = 0;
                    drm_text_set(&txt, buf);
                }
            }
        }
        for (int i = 0; i < NSUP; i++){ // one logical frame per audio super frame; the text message in the last four bytes
            memcpy(lbuf[i], sf[i], (size_t)(g_pb - (o_textfile ? DRMT_PIECE : 0)));
            if (o_textfile) drm_text_next(&txt, lbuf[i] + g_pb - DRMT_PIECE);
        }
        const uint8_t *lf[3] = { lbuf[0], lbuf[1], lbuf[2] };
        const double c1 = g_he ? now_s() : cpu_s();
        drm30_cells(g_m, lf, g_cells[atomic_load(&cq_w) % CELLQ]);
        const double c2 = g_he ? now_s() : cpu_s();
        atomic_fetch_add(&t_aac_us, (unsigned long long)((c1 - c0) * 1e6));
        atomic_fetch_add(&t_code_us, (unsigned long long)((c2 - c1) * 1e6));
        atomic_fetch_add(&g_enc_samples, NSUP * SF_SAMPLES);
        atomic_fetch_add(&cq_w, 1);
        // rate control (PI): hold the latency where it was at the start; positive error = audio piling up = consume faster
        if (o_tone <= 0 && g_primed){
            const double L = latency();
            if (!was_primed){
                g_lat_target = L;
                g_seeded = 0;
                g_steady = 0;
                g_retarget = 0;
            } else if (g_retarget){
                g_lat_target = L;
                g_retarget = 0;
            }
            // the source's clock offset, measured over the first seconds after the start
            if (!g_seeded){
                const double t = now_s();
                if (g_seed_t0 == 0.0 || !was_primed){
                    g_seed_t0 = t;
                    g_seed_in0 = atomic_load(&g_in_total);
                } else if (t - g_seed_t0 > 8.0){
                    g_seed_ppm = ((atomic_load(&g_in_total) - g_seed_in0) / (t - g_seed_t0) / FS - 1.0) * 1e6;
                    if (g_seed_ppm > RC_MAX) g_seed_ppm = RC_MAX;
                    if (g_seed_ppm < -RC_MAX) g_seed_ppm = -RC_MAX;
                    g_integ = g_seed_ppm / RC_KI;
                    g_seeded = 1;
                }
            }
            const double e = L - g_lat_target;
            // The latency has a sawtooth of one super frame (1.2 s) in it: a proportional or fast integral term moved the rate with
            // every block and warbled the audio. So the rate is the clock offset measured at the start (constant) plus a slow trim
            // on a long average of the error.
            g_eavg += (e - g_eavg) / 40.0;
            double trim = RC_TRIM * g_eavg;
            if (trim > RC_TRIM_MAX) trim = RC_TRIM_MAX;
            if (trim < -RC_TRIM_MAX) trim = -RC_TRIM_MAX;
            g_ppm_now = g_seed_ppm + trim;
            if (g_ppm_now > RC_MAX) g_ppm_now = RC_MAX;
            if (g_ppm_now < -RC_MAX) g_ppm_now = -RC_MAX;
            atomic_store(&g_ppm_x10, (int)(g_ppm_now * 10));
        }
    }
    return NULL;
}

// ---- modulator thread: cells -> OFDM -> int16 I/Q into the pipe of iio_writedev ---------------------------------------------
static FILE *g_pipe;
static pid_t g_wr_pid = -1;

static void stock_tx_buffer(void){ // the cyclic buffer of zeros that keeps the DMA alive in FM and DAB mode
    int r = system("nohup sh -c \"iio_writedev -c -b 8192 '" DDS "' voltage0 voltage1 < /dev/zero\" >/tmp/wfm_tx.log 2>&1 &");
    (void)r;
}

// ends every iio_writedev of the DMA device (the stock cyclic buffer of zeros) and waits until they are gone: the new writer
// cannot allocate its buffer while the old one holds the device
static void kill_writers(void){
    for (int round = 0; round < 40; round++){
        int found = 0;
        DIR *d = opendir("/proc");
        struct dirent *de;
        while (d && (de = readdir(d))){
            const int pid = atoi(de->d_name);
            if (pid <= 1 || pid == (int)getpid()) continue;
            char path[64], cmd[512];
            snprintf(path, sizeof path, "/proc/%d/cmdline", pid);
            FILE *f = fopen(path, "r");
            if (!f) continue;
            const size_t n = fread(cmd, 1, sizeof cmd - 1, f);
            fclose(f);
            for (size_t i = 0; i < n; i++)
                if (cmd[i] == 0) cmd[i] = ' ';
            cmd[n] = 0;
            if (strstr(cmd, "iio_writedev") && strstr(cmd, DDS) && !strstr(cmd, "skypluto-drm")){
                kill(pid, SIGKILL);
                found++;
            }
        }
        if (d) closedir(d);
        if (!found) return;
        usleep(100000);
    }
}

static int start_writer(void){
    kill_writers();
    int pfd[2];
    if (pipe(pfd) != 0) return -1;
    fcntl(pfd[1], F_SETPIPE_SZ, 1 << 20);
    pid_t p = fork();
    if (p == 0){
        dup2(pfd[0], 0);
        close(pfd[0]);
        close(pfd[1]);
        execlp("iio_writedev", "iio_writedev", "-b", "61440", DDS, "voltage0", "voltage1", (char *)NULL);
        _exit(127);
    }
    close(pfd[0]);
    if (p < 0) return -1;
    g_wr_pid = p;
    g_pipe = fdopen(pfd[1], "w");
    setvbuf(g_pipe, NULL, _IOFBF, 1 << 16);
    return 0;
}

static void *ofdm_thread(void *arg){
    (void)arg;
    drm30_ofdm *ofdm = drm30_ofdm_open(g_g);
    const int nsym = drm30_ofdm_symbol_samples(ofdm);
    int16_t *iq = malloc((size_t)nsym * 2 * sizeof *iq);
    if (!ofdm || !iq){ fprintf(stderr, "out of memory\n"); g_stop = 1; return NULL; }
    const float scale = (float)(OUT_RMS * 32768.0);       // the OFDM block gives the signal an rms of 1
    double t0 = 0.0;
    unsigned long long written = 0;
    int started = 0, rebased = 0;
    while (!g_stop){
        if (atomic_load(&cq_w) == atomic_load(&cq_r)){
            usleep(2000);
            continue;
        }
        if (!started){ // start the DMA when a whole super frame is ready: no gap at the start
            if (!o_dry && start_writer() != 0){
                fprintf(stderr, "cannot start iio_writedev\n");
                g_stop = 1;
                break;
            }
            started = 1;
            t0 = now_s();
        }
        drm_cf (*cells)[DRM30_MAXCAR] = g_cells[atomic_load(&cq_r) % CELLQ];
        for (int s = 0; s < 3 * g_g->ns && !g_stop; s++){
            const double q0 = cpu_s();
            drm30_ofdm_symbol_i16(ofdm, cells[s], iq, scale);
            const double q1 = cpu_s();
            atomic_fetch_add(&t_ofdm_us, (unsigned long long)((q1 - q0) * 1e6));
            if (o_dry){ // paced to real time, nothing written
                const double ahead = (double)(written + nsym) / DRM30_FS - (now_s() - t0) - 0.5;
                if (ahead > 0) usleep((useconds_t)(ahead * 1e6));
            } else if (fwrite(iq, sizeof iq[0], (size_t)nsym * 2, g_pipe) != (size_t)nsym * 2){
                if (!g_stop) fprintf(stderr, "write to iio_writedev failed: %s\n", strerror(errno));
                g_stop = 1;
                break;
            }
            written += (unsigned long long)nsym;
            atomic_fetch_add(&g_ofdm_symbols, 1);
            // how far ahead of real time the signal is (negative: the DMA has starved)
            double lead = (double)written / DRM30_FS - (now_s() - t0);
            if (!rebased && written > (unsigned long long)DRM30_FS * 2){
                // the start of iio_writedev can take seconds on a busy board: from here the DMA is the clock, so measure from now
                if (lead < 0.06) t0 = now_s() - (double)written / DRM30_FS + 0.06;
                rebased = 1;
                lead = (double)written / DRM30_FS - (now_s() - t0);
            }
            atomic_store(&g_lead_ms, (int)(lead * 1000));
            if (rebased && lead < -0.1) atomic_fetch_add(&st_underflow, 1);
        }
        atomic_fetch_add(&cq_r, 1);
        atomic_fetch_add(&st_sf, 1);
        if (g_pipe) fflush(g_pipe);
    }
    free(iq);
    drm30_ofdm_close(ofdm);
    return NULL;
}

// ---- status ----------------------------------------------------------------------------------------------------------------
static void write_status(void){
    static double cpu_t0 = 0, wall0 = 0;
    struct timespec ct;
    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ct);
    const double cpu = ct.tv_sec + ct.tv_nsec * 1e-9, wall = now_s();
    int pct = wall > wall0 && wall0 > 0 ? (int)lround(100.0 * (cpu - cpu_t0) / (wall - wall0)) : 0;
    cpu_t0 = cpu;
    wall0 = wall;
    // the rate at which the I2S input delivers samples, over the last ~10 s
    static double in_t0 = 0, in_rate = 0;
    static unsigned long long in_n0 = 0;
    if (in_t0 == 0 || wall - in_t0 >= 10.0){
        const unsigned long long n = atomic_load(&g_in_total);
        if (in_t0 > 0) in_rate = (double)(n - in_n0) / (wall - in_t0);
        in_t0 = wall;
        in_n0 = n;
    }
    char line[400];
    snprintf(line, sizeof line,
             "mode=drm30 run=1 rs=0 uf=%u rst=0 aud=%u ppm=%+.1f sil=%u resync=%u sf=%u lead=%d q=%u ovf=%u cpu=%d svc=1 m=%c occ=%d qam=%d prot=%d "
             "t_aac=%llu t_code=%llu t_ofdm=%llu ms/sf he=%d inhz=%.0f",
             atomic_load(&st_underflow), aud_fill(), atomic_load(&g_ppm_x10) / 10.0, atomic_load(&st_silence),
             atomic_load(&st_resync), atomic_load(&st_sf), atomic_load(&g_lead_ms), atomic_load(&cq_w) - atomic_load(&cq_r),
             atomic_load(&st_ovf), pct, 'A' + o_mode - 1, o_occ, o_qam, o_prot, atomic_load(&st_sf) ? atomic_load(&t_aac_us) / 1000 / atomic_load(&st_sf) : 0ULL,
             atomic_load(&st_sf) ? atomic_load(&t_code_us) / 1000 / atomic_load(&st_sf) : 0ULL,
             atomic_load(&st_sf) ? atomic_load(&t_ofdm_us) / 1000 / atomic_load(&st_sf) : 0ULL, g_he, in_rate);
    if (o_status){
        char tmp[300];
        snprintf(tmp, sizeof tmp, "%s.tmp", o_status);
        FILE *f = fopen(tmp, "w");
        if (f){
            fprintf(f, "%s\n", line);
            fclose(f);
            rename(tmp, o_status);
        }
    }
    if (o_verbose) fprintf(stderr, "%s\n", line);
}

int main(int argc, char **argv){
    int c;
    while ((c = getopt(argc, argv, "M:O:S:T:q:p:d:Ls:i:b:g:t:l:x:H:P:mNvh")) != -1){
        switch (c){
        case 'M': o_mode = optarg[0] - 'A' + 1; break;
        case 'O': o_occ = atoi(optarg); break;
        case 'd': o_sdc = atoi(optarg); break;
        case 'L': o_long = 1; break;
        case 'S': o_status = optarg; break;
        case 'T': o_tone = atof(optarg); break;
        case 'q': o_qam = atoi(optarg); break;
        case 'p': o_prot = atoi(optarg); break;
        case 's': o_label = optarg; break;
        case 'i': o_sid = (unsigned)strtoul(optarg, NULL, 16) & 0xFFFFFF; break;
        case 'b': o_bw = atoi(optarg); break;
        case 'g': o_gain = atoi(optarg) & 3; break;
        case 't': o_pty = atoi(optarg) & 31; break;
        case 'l': o_lang = atoi(optarg) & 15; break;
        case 'm': o_mono = 1; break;
        case 'x': o_textfile = optarg; break;
        case 'H': o_he = optarg; break;
        case 'P': o_pfile = optarg; break;
        case 'N': o_dry = 1; o_tone = o_tone > 0 ? o_tone : 1000.0; break;
        case 'v': o_verbose = 1; break;
        default:
            fprintf(stderr, "skypluto-drm30 [-M A..D] [-O 0..5] [-q 16|64] [-p 0..3] [-d 4|16] [-L] [-m] [-S status] [-T tone Hz] [-s label] [-i sid hex] [-b bandwidth] [-g gain] [-v]\n");
            return 2;
        }
    }
    drm30_cfg cfg = { .mode = o_mode - 1, .occ = o_occ, .msc_qam = o_qam, .prot = o_prot, .sdc_qam = o_sdc, .long_il = o_long, .service_id = o_sid,
                      .prog_type = o_pty, .language = o_lang, .audio = 1, .mono = o_mono, .text = o_textfile != NULL, .sbr = 0 };
    if (o_he && access(o_he, X_OK) == 0){
        g_he = 1;
        g_fa = 48000;
        g_sfs = 2 * DRMA_FRAMES * DRMA_SAMPLES;
        cfg.sbr = 1;
    }
    snprintf(cfg.label, sizeof cfg.label, "%.16s", o_label);
    g_m = drm30_open(&cfg);
    if (!g_m){ fprintf(stderr, "bad configuration (mode %c, occupancy %d, qam %d, protection %d)\n", 'A' + o_mode - 1, o_occ, o_qam, o_prot); return 2; }
    g_g = drm30_grid_of(g_m);
    g_pb = drm30_payload_bytes(g_m);
    g_symaud = (g_g->nu + g_g->ng) / 2 * (g_he ? 2 : 1);
    if (g_he){
        if (he_start(o_he, g_pb - (o_textfile ? DRMT_PIECE : 0), o_mono) != 0){ fprintf(stderr, "cannot start %s\n", o_he); return 2; }
    } else {
        g_au = drm_audio_open_sr(g_pb - (o_textfile ? DRMT_PIECE : 0), o_bw, o_mono, FA);
        if (!g_au){ fprintf(stderr, "audio encoder (%d bytes per super frame)\n", g_pb); return 2; }
    }
    for (int i = 0; i < CELLQ; i++) g_cells[i] = malloc(sizeof(drm_cf) * 3 * g_g->ns * DRM30_MAXCAR);
    rs_init();
    dec_init();
    signal(SIGTERM, on_signal);
    signal(SIGINT, on_signal);
    signal(SIGPIPE, SIG_IGN);
    if (!o_dry){
        int fd = open("/dev/mem", O_RDWR | O_SYNC);
        if (fd < 0){ perror("/dev/mem"); return 1; }
        g_reg = mmap(NULL, MAP_LEN, PROT_READ | PROT_WRITE, MAP_SHARED, fd, WFM_BASE);
        if (g_reg == MAP_FAILED){ perror("mmap"); return 1; }
        // the exciter in digital mode (audio FIFO on), its OFDM block held in reset (not used), the I/Q from the DMA path
        wr(R_DAB, (uint32_t)(0x3 | DAB_DRM | (o_gain << 2)));
    }
    fprintf(stderr, "skypluto-drm30: mode %c, occupancy %d, %d-QAM, protection %d, %s interleaving, %d bytes per logical frame (%.1f kbit/s), service %06X \"%s\"%s\n",
            'A' + o_mode - 1, o_occ, o_qam, o_prot, o_long ? "long" : "short", g_pb, g_pb * 8 / 0.4 / 1000.0, o_sid, cfg.label, o_tone > 0 ? ", test tone" : "");
    pthread_t t_io, t_enc, t_ofdm;
    pthread_create(&t_io, NULL, io_thread, NULL);
    pthread_create(&t_enc, NULL, enc_thread, NULL);
    pthread_create(&t_ofdm, NULL, ofdm_thread, NULL);
    while (!g_stop){
        sleep(1);
        write_status();
    }
    pthread_join(t_enc, NULL);
    pthread_join(t_ofdm, NULL);
    pthread_join(t_io, NULL);
    // leave the exciter as FM (the daemon sets what it wants) and give the DMA its cyclic buffer of zeros back
    if (g_pipe) fclose(g_pipe);
    if (g_wr_pid > 0){
        kill(g_wr_pid, SIGTERM);
        waitpid(g_wr_pid, NULL, 0);
    }
    if (!o_dry){
        wr(R_DAB, 0x2);
        usleep(20);
        wr(R_DAB, 0x0);
        stock_tx_buffer();
    }
    if (o_status) unlink(o_status);
    return 0;
}
