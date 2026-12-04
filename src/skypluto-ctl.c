#define _GNU_SOURCE
// =============================================================================
// skypluto-ctl.c - SkyPluto WFM control/telemetry daemon (Pluto side), protocol v2
// -----------------------------------------------------------------------------
// Half-duplex single-wire UART on U9 (fabric UART @ 0x7C450000) <-> PicoAudio (master). The core of the protocol:
//     E 0|1        transmitter on/off      (off = RF really off the air)
//     F <Hz>       frequency
//     P <dBm>      output level (setpoint)
//     ?T           temperature
// plus many setup and measurement commands and queries; the full list is in docs/serial-protocol.md (and at each command in
// handle() below). The same commands are accepted on a TCP console (localhost:5555) and through the web interface (port 80).
// Runs automatically on the Pluto: TX calibration (LO leakage, image) after every tune and when the die temperature has
// drifted (with the output muted), LO/image nulling, the mask monitor (SM.1268) with its guard on the FPGA limiter, and the
// automatic level control (ALC) via TX_MONITOR.
// Obsolete commands (L O PT PB PE CE C) are answered with OK and ignored, so that an older Pico firmware does not keep
// repeating them. A is treated as an alias of P (with the level as attenuation).
//
// ALC: a child process (--measure) sets the RX to TX_MONITOR1, measures the power (two
// floor measurements are subtracted) and reports the level in dB. The daemon takes a
// REFERENCE as soon as a setpoint is set and then trims drift away via the TX attenuation
// (max +-3 dB, 0.25 dB steps: smooth, no carrier interruption). It is a RELATIVE
// control loop: the absolute dBm rests on DBM_AT_0DB (an estimate, may be off by a few dB
// until measured once).
//
// File layout: register map and settings, global state, helpers (UART, sysfs/iio), FPGA limiter, AD9361 attenuation and
// I/Q corrections, stored calibrations and LO nulling, ALC and mask monitor (child processes), DAB+ multiplex and
// slideshow, the command handler handle(), web interface, client/boot-message modes, main loop.
//
// Build: scripts/build/build_daemon.sh (buildroot cross compiler; also compiles dab/src/mux_conf.c, epg_plan.c and dab_spi.c,
// links -lm).
// =============================================================================
#include <ctype.h>
#include "mux_conf.h"
#include "dab_label.h"
#include "epg_plan.h"
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <signal.h>
#include <time.h>
#include <sched.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/wait.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <pthread.h>
#include <stdatomic.h>
#include <sys/statvfs.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

// =============================================================================
// Register map and fixed settings
// =============================================================================
#define SELF       "/mnt/jffs2/skypluto-ctl"
#define SW_VERSION "1.10"  // software version of this release (also in ?V, the SD-card image and the README)
#define TCP_PORT   5555    // TCP console (localhost)

// ---- physical addresses -------------------------------------------------------
#define WFM_BASE 0x7C440000UL
#define MAP_BASE WFM_BASE
#define MAP_LEN  0x11000UL  // covers WFM (0..0x64) and UART (0x10000..0x1000C)

// WFM modulator registers, relative to WFM_BASE
#define R_CTRL   0x00
#define R_OFFSET 0x04  // NCO offset (24-bit phase increment, low-IF)
#define R_LEVEL  0x08  // digital carrier level
#define R_KDEV   0x0C  // deviation factor (18 bit)
#define R_STATUS 0x10  // [1] underflow [0] overflow
#define R_MAGIC  0x14
#define R_DCI    0x18  // digital DC offset on I (signed 12 bit, 16-bit sample LSBs): LO-leakage nulling
#define R_DCQ    0x1C  // digital DC offset on Q

// Conditioner in the FPGA (limiter + soft fade-in/out)
#define R_LCEIL 0x20  // peak ceiling in counts (full scale 2^23)
#define R_LCTRL 0x24  // [0] limiter on [1] fade on [2] clear statistics (pulse)
#define R_LGMIN 0x28  // smallest g_req since clear (Q16, 65536 = no limiting)
#define R_LEVT  0x2C  // samples with limiting (counter)
#define R_LPEAK 0x30  // largest |x| since clear (counts)
#define R_LSTAT 0x34  // [1:0] state (1 = RUN), [31:15] fade Q16
#define R_LUF   0x38  // number of times I2S dropped out (counter)
// write: select diagnostic word 0..31; read: that word (only in bitstreams with a 6-bit register address)
#define R_DBG   0x3C
#define R_IMPC  0x40  // impulse measurement: [0]=on (RX1 channels carry timestamps)
#define R_IMPT  0x44  // detection threshold (counts)
// 0x48: l_clk counter at the last impulse (ro, not used here)
#define R_IMPN  0x4C  // number of impulses (ro)
// I2S format (ro): [17:16] alignment (0 I2S, 1 LJ, 2 RJ), [15:8] slot length (BCLKs per WS half period), [7:0] word width
#define R_FMT   0x50
// 0x54: manual I2S format (rw, not used here): [0] on, [2:1] alignment, [15:8] word width; 0 = automatic
#define R_QGAIN 0x58  // Q gain correction (signed 18 bit, units 2^-18) - bitstream B1D00019 and later
#define R_QSKEW 0x5C  // I/Q phase correction (signed 18 bit, 2^-18 rad)
// channel filter on the FM signal: 0 off, 1..7 = -6 dB at +-130/125/120/135/140/150/160 kHz - 1..3 from bitstream
// B1D0001C, 4..7 from B1D0001D
#define R_CHF   0x60
// mask control (bitstream B1D00026 and later; B1D00023..25 lost the block numbering on the hardware): 0x74 [0] on [1] clear statistics (read:
// diagnostics), 0x78 write = threshold [27:0] of skirt bin
// [31:28] / read = blocks limited, 0x7C status {misses[31:24], overruns[23:16], largest step[9:5], last step[4:0]}
#define R_MCTL  0x74
#define R_MTHR  0x78
#define R_MSTAT 0x7C
// 0x64: DAB control ([0] DAB mode, [1] OFDM reset), written directly as wr(0x64, ...) in the DAB section

// fabric UART (U9) to the PicoAudio
#define U_TX  0x10000
#define U_RX  0x10004  // [8] data valid, [7:0] byte
#define U_ST  0x10008  // [1] TX FIFO full, [3] RX overflow (cleared by writing 1 to U_CLR)
#define U_CLR 0x1000C

// ---- fixed settings -----------------------------------------------------
// deviation = kdev x 750 Hz at full scale: 100 = +-75 kHz at 0 dBFS; the most without a conditioner in the bitstream
#define KDEV_FIXED 100
// default (without conf, until the encoder sends K): 0 dBFS = 99.75 kHz - the deviation follows the input, the channel
// filter guards the mask (PicoAudio: 100 % deviation = full scale). With -6 dB headroom on the Pico side
// (100 % = -6 dBFS), kdev 200 = +-75 kHz.
#define KDEV_DEFAULT 133
#define LIMCONF      "/mnt/jffs2/skypluto-lim.conf"  // kdev=, ceil_khz=, ceil_max_khz=, guard=0|1
#define LIM_POLL     10.0                            // s between readouts (and clears) of the limiter statistics
#define DBM_AT_0DB   5.0                             // ESTIMATE: output power at 0 dB attenuation
// Maximum settable level. Measured externally (2026-09-30): the spectral shoulder in the skirts grows ~1 dB per dB
// with RF power (the AD9361 RF output becomes non-linear at high drive): +5 dBm does NOT meet the
// SM.1268 mask, -5 dBm does. Anything above P_MAX_DBM gives `ERR range`. The value follows from the measurements (see
// docs/measurements). Fixed at -5 dBm (user, 2026-09-30): +5.8 dB margin to the mask measured.
#define P_MAX_DBM    -5.0
#define ATTEN_FLOOR  (DBM_AT_0DB - P_MAX_DBM)  // 10 dB: the ALC trim may NEVER go below this either
#define ATTEN_MAX    89.75
#define ATTEN_MUTE   89.75  // E 0: maximum attenuation = off the air
#define ALC_MAX_TRIM 3.0    // dB, max correction relative to the setpoint
#define ALC_DEADBAND 0.3    // dB, smaller deviations leave the ALC alone
#define ALC_PERIOD   20.0   // s between measurements (relaxed, hold)
#define ALC_SETTLE   2.5    // s to wait after a change before (re)measuring

// FPGA registers through /dev/mem (mapped in main() / bootmsg_main())
static volatile uint8_t *g_map;
static inline uint32_t rd(unsigned off){
    return *(volatile uint32_t *)(g_map + off);
}
static inline void wr(unsigned off, uint32_t v){
    *(volatile uint32_t *)(g_map + off) = v;
}

static double mono(void){
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

// =============================================================================
// Global state
// =============================================================================
static long long last_f = -1;  // the carrier frequency of the last tune (Hz); the TX LO sits lowif_khz below it
// Low-IF: the TX LO is programmed lowif_khz BELOW the carrier and the modulator's NCO is offset by the same amount, so the
// carrier stays on the tuned frequency while the LO leakage (and the I/Q image) move away from it. 0 = zero-IF. dc/gain/skew:
// digital I/Q corrections for the analog LO leakage and I/Q imbalance (gain/skew need bitstream B1D00019+). Kept in IQ_CONF.
#define IQ_CONF "/mnt/jffs2/skypluto-iq.conf"
static double lowif_khz = 0.0;
static int iq_dc_i = 0, iq_dc_q = 0, iq_gain_ppm = 0, iq_skew_ppm = 0, has_iq = 0;
// DAB+ mode (see M); the FM TX bandwidth while DAB runs with its own (that one is never stored)
static int dab_mode = 0, dab_tb_fm = 0;
// CF: channel filter after the modulator (0 = off, or the -6 dB width in kHz); has_chf: 0 none, 1 = 3 widths, 2 = 7
static int chf_khz = 0, has_chf = 0;
static const int chf_tab[8] = { 0, 130, 125, 120, 135, 140, 150, 160 };  // register value -> width
// MG: mask control margin in dB below the SM.1268 mask (0 = off); has_mask: the bitstream has the mask controller
static double mg_db = 0.0;
static int has_mask = 0;
// TB: analog TX baseband bandwidth of the AD9361 (out_voltage_rf_bandwidth, kHz). The driver's default is 18 MHz, which lets the
// DAC's quantisation noise and images through up to many MHz from the carrier; 1.6 MHz (filter corner ~0.8 MHz) passes the FM
// signal flat and cuts that noise by >45 dB at 5 MHz. A change shifts the I/Q balance, so it recalibrates (and stored
// calibrations only apply to the bandwidth they were made with).
static int tx_bw_khz = 1600;
static int phy_write(const char *attr, const char *val);
static void txbw_apply(void){
    char v[16];
    snprintf(v, sizeof v, "%d", tx_bw_khz * 1000);
    if (phy_write("out_voltage_rf_bandwidth", v) != 0){
        fprintf(stderr, "   !! TX bandwidth %d kHz not set\n", tx_bw_khz);
        fflush(stderr);
    }
}
static int chf_mode(int khz){
    for (int m = 1; m < 8; m++)
        if (chf_tab[m] == khz)
            return m;
    return 0;
}
// CT: recalibrate on a die temperature drift of 8 degC (default off: it interrupts the programme while the board warms up)
static int cal_temp_auto = 0;
// Digital carrier level in dBFS. Full scale drives the DAC and the analog baseband of the AD9361 into their non-linear range: at
// zero-IF the distortion products land ON the carrier and sound like a second station underneath a quiet programme (gone at -6
// dB). The attenuation is lowered by the same amount, so the output power is unchanged: all attenuation values in the daemon
// (applied_a, nom_a, ATTEN_FLOOR, ?S att=) stay 'full-scale equivalent' and only the value written to the chip is dig_db lower.
// -6 dB made it inaudible, -9 dB leaves margin; the noise floor is the same down to -12 dB (measured), and -9 dB still reaches
// P_MAX.
static double dig_db = -9.0;
// LO/image nulling (NULL): the meter tool measures the LO leakage and the image of TX1 through the directional coupler TX1 -> RX2
// (or, with NULLRX 1, a cable TX1 -> RX1) and sets the DC offset and the gain/skew correction. null_active keeps kdev at 0
// meanwhile; null_auto runs it after every TX calibration. null_rx: 2 = RX2 through a coupler on TX1 (no level limit), 1 = a
// cable TX1 -> RX1 (at most -15 dBm)
static int null_active = 0, null_auto = 1, null_pending = 0, null_rx = 2;
static long long null_f = 0;          // carrier frequency the running nulling was started at
static char null_last[256] = "nl=idle";  // result of the last nulling (?NL)
static double applied_a = -1.0;  // attenuation that is on the chip NOW (dB)
static double want_dbm = 0.0;    // requested setpoint
static double nom_a = 0.0;       // nominal attenuation for that setpoint
static double trim = 0.0;        // ALC correction (dB, positive = more attenuation)
// transmitter closed (RF off). After boot always 1 until the Pico sends a tune (F); afterwards = !(want_on && tuned)
static int tx_off = 1;
static int want_on = 1;  // last E request from the Pico (default on)
static int tuned = 0;    // 1 once the Pico has sent a valid F (tune) since daemon start

// ALC
static int ref_valid = 0, ref_g = 0;
static double ref_lvl = 0.0, last_lvl = 0.0;
static const char *alc_state = "wait";
static double m_next = 0.0;
static int m_pid = -1, m_fd = -1, m_len = 0, m_big = 0;
// room for several MASK/SPEC/FLOOR blocks (continuous mode delivers one every second)
static char m_buf[4096];
static double m_started = 0.0;

// Mask monitor (skypluto-mask): periodic measurement of the skirt shoulder; report only (log),
// no direct intervention. Config: /mnt/jffs2/skypluto-mask.conf with lines  enable=1  rx=1|2  port=A_BALANCED
#define MASKBIN     "/mnt/jffs2/skypluto-mask"
#define MASKCONF    "/mnt/jffs2/skypluto-mask.conf"
#define MASK_PERIOD 1.0  // s pause between measurements
// s: the max-hold covers all measurements of the last 5 minutes (SM.1268), time-based
#define MASK_WINDOW 300.0
#define MASK_KEEP   1400  // ring size (300 s at 4 spectra per second = 1200, with margin)
// only every 120th spectrum goes to the log (= every ~30 s; saves /tmp), or always when margin < +3 dB
#define MASK_LOG_EVERY 120
// continuous mask mode: one spectrum per this many seconds (max-hold over exactly that interval)
#define MASK_STREAM_INT "0.25"
// and this many seconds per process, after which the ALC gets its turn (gain + noise floor are set anew per process)
#define MASK_STREAM_DUR "25"
#define GRID            57  // grid k = -28..+28 -> -168..+168 kHz in steps of 6 kHz
// Stored measurements (spectrum and floor in dB relative to the peak) + the combined max-hold over the window
static struct {
    double t, margin, sho, flo, dev;
    int conc;
    double sp[GRID], fl[GRID];
} mk[MASK_KEEP];
static int mk_n = 0, mk_i = 0;
static unsigned long mk_seq = 0;  // count of accepted spectra since daemon start (q= in ?L, seq= in ?M)
static double cmb_sp[GRID], cmb_fl[GRID], cmb_margin = 0, cmb_sho = 0, cmb_flo = 0, cmb_dev = 0;
static double mk_last_t = 0, mk_last_margin = 0;
static int cmb_conc = 0, cmb_n = 0;  // cmb_n = number of measurements in the 5-minute window
// s since the last spectrum below the mask (-1 = none in the window), % of spectra below it, offset (kHz) of the worst bin
static double cmb_hit = -1.0, cmb_under = 0.0, cmb_wf = 0.0;
// Twin: via the FPGA, TX2 gets the same modulator output as TX1 and follows the TX1 attenuation; the mask monitor
// measures TX2 on RX2, so TX1 stays completely free of a measurement coupling. Config: twin=1 in MASKCONF.
// TX2 is connected DIRECTLY to RX2 (no attenuator): hence never louder than -15 dBm (TX2_MIN_ATTEN), and muted on E 0.
#define TX2_MIN_ATTEN 20.0
// simultaneous measurement at -15 dBm: TX2 has on average 1.4 dB LESS shoulder than TX1
#define TWIN_OFFSET_DB 1.4
static int twin_enable = 0, twin_sel_done = 0, mask_rx_cfg = 1;
static double applied_a2 = -1.0;  // attenuation that is on TX2 NOW
static int m_kind = 0;            // 0 = ALC measurement, 1 = mask measurement (kind of the active child process)
static double mask_next = 0.0;

// Limiter/conditioner: configuration and status
static int lim_present = 0;  // 1 if the bitstream has the conditioner (register readback matches)
static int lim_bypass = 0;   // 1 if present but bypassed (then it counts as absent)
// 1 if the bitstream has the register block with 6-bit address (diagnostics at 0x3C)
static int has_dbg = 0;
// peak deviation at the modulator input (after limiter and interpolator), measured in the FPGA over windows of 0.25 s (diagnostic
// words 19/21)
static uint32_t dev_seq_u = 0xFFFFFFFFu;
// largest peak deviation (kHz) of the last ~minute (maintained by dev_poll)
static double dev_hold = 0.0, dev_hold_t = 0.0;
static int dev_ok = 0;
static double dev_pk_khz = 0.0, dev_last_t = 0.0;
static unsigned long dev_seq = 0;
// 1 once the Pico has sent an 'H <kHz>': then that value applies and the daemon ignores ceil_khz/adapt from the conf file
static int ceil_from_pico = 0;
// 1 once the Pico has sent a 'K <n>': then that value applies and the daemon ignores kdev= from the conf file
static int kdev_from_pico = 0;
// chosen by the Pico with 'B 0/1': limiter on (1) or off (0, default: the channel filter guards the mask); the soft fade is
// always on
static int lim_user = 0;
static int kdev_cfg = KDEV_DEFAULT;  // desired kdev (from LIMCONF)
static double ceil_khz = 67.0;       // peak deviation ceiling that the FPGA limiter enforces NOW (kHz)
static double ceil_max_khz = 67.5;   // upper bound for ceil_khz (also for the adaptive control)
// Mask protection (guard): the limit chosen by the Pico/conf is the MAXIMUM (ceil_user). ceil_khz is the limit the FPGA enforces
// now and is lowered by the protection as soon as the 5-minute mask margin drops below GUARD_LOW (and slowly restored when there
// is ample margin). Without mask data (loop missing, transmitter closed, no twin) or with guard off (G 0), ceil_khz stays =
// ceil_user.
// guard_low (dB): below this margin the limit is lowered (requirement: >= +3 dB); conf: guard_low= (test: set higher)
static double guard_low = 3.5;
#define GUARD_TARGET (guard_low + 1.0)  // dB: the reduction aims at this margin
// dB: above this (over at least GUARD_UP_N spectra since the last change) the limit goes back up
#define GUARD_HIGH (guard_low + 3.0)
// spectra (~30 s at 4 per second) since the last change before the limit may be raised
#define GUARD_UP_N 120
#define GUARD_LOW  guard_low
#define GUARD_MIN  35.0          // kHz: never lower
static double ceil_user = 67.0;  // maximum chosen by the user/Pico (kHz)
// guard_act = 1: ceil_khz is below ceil_user because of the protection
static int guard_on = 0, guard_from_pico = 0, guard_act = 0;
static double guard_t = 0.0;  // time of the last change by the protection
// 1 = initialising: the mask window holds too little data (after start, TX open, mask reset or guard on) for the guard to act
static int guard_init = 1;
// spectra (~60 s at 4 per second) needed before the guard takes its first decision
#define GUARD_INIT_N 240
// desired limit: ceil_khz ramps gradually (0.5 kHz per 100 ms) towards it, so that a change does not cause a gain jump (splatter)
// in the transmission
static double ceil_tgt = 67.0;
static double lim_gr_db = 0.0;            // max gain reduction in the last window (dB, positive)
static unsigned lim_evt = 0, lim_uf = 0;  // counters (since FPGA start)
static int lim_in_pct = 0;                // largest input peak in the last window, in % of full scale
static double lim_next = 0.0;

static double t_start = 0.0;  // daemon start time (for up= in ?S: restart detection)
static double h_max = 0.0;    // longest processing time of a command (s)

// temperature (sysfs, cached)
static int temp_mC = 0;
static double temp_last = -100.0;
static char temp_path[128] = "";

// =============================================================================
// UART output and boot status
// =============================================================================
static void tx_byte(uint8_t c){
    unsigned guard = 2000000;
    while ((rd(U_ST) & 0x2) && --guard){
        // spin while the TX FIFO is full (bounded)
    }
    wr(U_TX, c);
}
// Replies go to the source of the command: the UART (Pico) or, during a command from the TCP console, that connection
// (out_fd >= 0), or, for the web interface (out_fd == -2), the capture buffer cap_buf.
static int out_fd = -1;
static char cap_buf[2048];
static int cap_len = 0;
static void tx_str(const char *s){
    if (out_fd == -2){
        int n = (int)strlen(s);
        if (cap_len + n < (int)sizeof cap_buf){
            memcpy(cap_buf + cap_len, s, (size_t)n);
            cap_len += n;
            cap_buf[cap_len] = 0;
        }
        return;
    }
    if (out_fd >= 0){
        size_t n = strlen(s);
        while (n){
            ssize_t w = send(out_fd, s, n, MSG_NOSIGNAL);
            if (w <= 0)
                break;
            s += w;
            n -= (size_t)w;
        }
        return;
    }
    while (*s)
        tx_byte((uint8_t)*s++);
}
// ---- RX2 measurement loop (cable TX2 -> RX2, or the coupler on TX1) -------------------------------------------
// The mask monitor measures its own transmission via the twin. If the cable is missing, RX2 sees (almost) nothing: the mask
// tool reports 'geen_signaal' (its error text, matched here) or the RX gain runs into the maximum. Two consecutive failed
// measurements or a gain >= 55 dB = 'missing' (?R, web interface).
static int lp_fail = 0, lp_g = -1, lp_jrun = 0;
static double lp_t = -100.0;
static void lp_ok(int g){
    lp_fail = 0;
    lp_g = g;
    lp_t = mono();
}
static void lp_err(const char *line){
    if (strstr(line, "geen_signaal")){
        lp_fail++;
        lp_t = mono();
    }
}
// =============================================================================
// Power meter: RX1 as measuring bridge (measurement only, no control)
// =============================================================================
// The transmitter output goes through an EXTERNAL attenuator (value entered by the user, Q <dB>) to RX1. RX1 is on the
// transmit frequency (RX-LO = TX-LO - 504 kHz); from the average AC power of the capture (counts^2) and the RX1 gain G
// follows: P_in(dBm) = 10 log10(p) - G + PW_K0 + cal, P_out = P_in + attenuation. PW_K0 is derived from the own loop
// (TX2 -15 dBm -> RX2, G = 11 dB, p = 3e5 counts^2); QK <dBm> (calibrate on a known power) sets 'cal'.
// The RX1 gain is chosen automatically from a ladder of 10 dB steps (27, 37, 47, 57, 67 dB) so that p stays between 1e4 and
// 1.6e6 counts^2: below that the receiver noise biases the reading, above it the ADC starts to compress (clipping from about
// 6e6). The AD9361 gain steps are not exactly 1 dB per dB: pw_ladc lists the measured deviation of the reading per ladder
// gain (dB, interpolated in between), which is subtracted. NOTE: the AD9361 input may receive at most about +2.5 dBm
// (damage); P_in > -10 dBm gives 'high'.
#define PWRCONF "/mnt/jffs2/skypluto-pwr.conf"  // enable=, atten_db=, cal_db=
#define PW_K0   (-58.8)
static int pw_en = 0, pw_gain = 37, pw_skip = 0, pw_ring_n = 0, pw_inited = 0;
static double pw_att = 0.0, pw_cal = 0.0, pw_p = 0.0, pw_t = -100.0, pw_ring[5], pw_spread = 0.0;
static const int pw_lad[5] = { 27, 37, 47, 57, 67 };  // RX1 gain ladder (dB)
// measured excess of the uncorrected reading at each ladder gain (dB, vs. the reference at 27..30 dB)
static const double pw_ladc[5] = { 0.0, 1.30, 1.17, -0.70, -1.40 };
// correction (dB) to ADD to the reading: -excess, linear between the ladder gains, flat outside
static double pw_gcorr(int g){
    if (g <= pw_lad[0])
        return 0.0;
    if (g >= pw_lad[4])
        return -pw_ladc[4];
    if (g <= 30)
        return 0.0;  // the gain table is flat between 22 and 30 dB
    int k = 0;
    while (k < 3 && g > pw_lad[k + 1])
        k++;
    double f = (double)(g - pw_lad[k]) / (double)(pw_lad[k + 1] - pw_lad[k]);
    return -(pw_ladc[k] + f * (pw_ladc[k + 1] - pw_ladc[k]));
}
// >= 0: RX1 gain held manually (QG), no automatic range switching; -1 = automatic
static int pw_man = -1;
static pid_t pw_pid = -1;
static int pw_fd = -1;
static double pw_next = 0.0, pw_started = 0.0;
static char pw_buf[160];
static int pw_blen = 0;
static void pw_conf_read(void){
    FILE *f = fopen(PWRCONF, "r");
    if (!f)
        return;
    char ln[96];
    while (fgets(ln, sizeof ln, f)){
        if (!strncmp(ln, "enable=", 7))
            pw_en = atoi(ln + 7) ? 1 : 0;
        else if (!strncmp(ln, "atten_db=", 9)){
            double v = atof(ln + 9);
            if (isfinite(v) && v >= 0.0 && v <= 120.0)
                pw_att = v;
        } else if (!strncmp(ln, "cal_db=", 7)){
            double v = atof(ln + 7);
            if (isfinite(v) && fabs(v) <= 40.0)
                pw_cal = v;
        }
    }
    fclose(f);
}
static void pw_conf_write(void){
    FILE *f = fopen(PWRCONF, "w");
    if (!f)
        return;
    fprintf(f, "enable=%d\natten_db=%.2f\ncal_db=%.2f\n", pw_en, pw_att, pw_cal);
    fclose(f);
}
static int phy_write(const char *attr, const char *val);  // direct sysfs write (defined further down)
static void pw_set_gain(int g){
    if (g < 0)
        g = 0;
    if (g > 70)
        g = 70;
    char v[16];
    snprintf(v, sizeof v, "%d", g);
    char c[160];
    snprintf(c, sizeof c, "iio_attr -q -i -c ad9361-phy voltage0 hardwaregain %d >/dev/null 2>&1", g);
    // sysfs (~1 ms) first: a system() call blocks the main loop for ~100 ms
    if (phy_write("in_voltage0_hardwaregain", v) == 0 || system(c) == 0){
        pw_gain = g;
        pw_ring_n = 0;
        pw_skip = 2;
    }
}
static void pw_rx1_init(void){  // RX1: port A, manual gain
    if ((phy_write("in_voltage0_rf_port_select", "A_BALANCED") == 0 &&
         phy_write("in_voltage0_gain_control_mode", "manual") == 0) ||
        system("iio_attr -q -i -c ad9361-phy voltage0 rf_port_select A_BALANCED >/dev/null 2>&1; "
               "iio_attr -q -i -c ad9361-phy voltage0 gain_control_mode manual >/dev/null 2>&1") == 0)
        pw_inited = 1;
    pw_set_gain(pw_gain);
}
// process an incoming measurement (counts^2): average over ~1 s and adjust the gain (the peak pk is not used)
static void pw_feed(double p, double pk){
    pw_t = mono();
    if (pw_skip > 0){
        pw_skip--;
        return;
    }
    pw_ring[pw_ring_n % 5] = p;
    if (pw_ring_n < 1000)
        pw_ring_n++;
    int n = pw_ring_n < 5 ? pw_ring_n : 5;
    double srt[5];
    for (int i = 0; i < n; i++)
        srt[i] = pw_ring[i];
    for (int i = 1; i < n; i++){
        double v = srt[i];
        int j = i - 1;
        while (j >= 0 && srt[j] > v){
            srt[j + 1] = srt[j];
            j--;
        }
        srt[j + 1] = v;
    }
    // median: single outliers (bursts in the capture) do not disturb the reading
    pw_p = srt[n / 2];
    // spread (dB) of the middle values: stable reading = small
    pw_spread = (n >= 3 && srt[0] > 0.0) ? 10.0 * log10(srt[n - 2] / srt[1]) : 99.0;
    if (pw_man >= 0)
        return;  // manual gain: no range switching
    int gi = 0;
    for (int k = 0; k < 5; k++)
        if (pw_lad[k] <= pw_gain)
            gi = k;
    if (p > 1.6e6 && gi > 0)
        pw_set_gain(pw_lad[gi - 1]);
    else if (p > 0 && p < 1.0e4 && gi < 4){
        // too weak: the ladder gain that brings p closest to ~3e5 (54.8 dB)
        int best = gi + 1;
        double bd = 1.0e9;
        for (int k = gi + 1; k < 5; k++){
            double d = fabs(10.0 * log10(p) + (double)(pw_lad[k] - pw_gain) - 54.8);
            if (d < bd){
                bd = d;
                best = k;
            }
        }
        pw_set_gain(pw_lad[best]);
    } else if (p <= 0 && gi < 4)
        pw_set_gain(pw_lad[gi + 1]);
}
static double pw_in_dbm(void){
    return pw_p > 0 ? 10.0 * log10(pw_p) - pw_gain + PW_K0 + pw_cal + pw_gcorr(pw_gain) : -200.0;
}
// last byte from the Pico (for the web interface) and number of commands
static double pico_last_rx = -1.0;
static unsigned long pico_cmds = 0;

// ---- boot status (Pluto -> Pico, unsolicited during startup) ---------------------------------------------------
// Lines '#B <pct 0-100> <text>' for the status bar of the Pico splash screen. The daemon repeats the last line every second
// until the Pico itself sends a byte (the Pico is master); anyone already using the line should not need these lines.
// '?B' returns the current step. The step texts (here and in scripts/autorun.sh) are shown as-is on the Pico's display,
// which is why they are in Dutch.
static int bs_pct = 0;
static char bs_txt[32] = "";
static int bs_active = 1;  // 1 = no byte seen from the Pico yet: transmit unsolicited
static double bs_next = 0.0, bs_t0 = 0.0;
static int bs_phase = 0;
static void bs_send(void){
    char b[64];
    snprintf(b, sizeof b, "#B %d %s\n", bs_pct, bs_txt);
    tx_str(b);
}
static void bs_set(int pct, const char *txt){
    bs_pct = pct;
    snprintf(bs_txt, sizeof bs_txt, "%s", txt);
}
// The UART's receive FIFO in the FPGA holds 16 bytes = 1.4 ms at 115200 baud, and the main loop can be busy longer than that
// (a calibration step, the mask monitor, file I/O), so characters of a long line were lost. A thread empties the FIFO every
// 0.2 ms into a ring of its own; the main loop takes the bytes from the ring (rx_byte). The thread also clears a hardware
// overflow and counts it (uart_ovf; logged at most once a minute when it moved).
static uint8_t rx_ring[4096];
static atomic_uint rx_wp, rx_rp, uart_ovf;
static void *rx_thread(void *arg){
    (void)arg;
    for (;;){
        uint32_t r;
        while ((r = rd(U_RX)) & 0x100){
            unsigned w = atomic_load(&rx_wp);
            if (w - atomic_load(&rx_rp) < sizeof rx_ring){
                rx_ring[w % sizeof rx_ring] = (uint8_t)r;
                atomic_store(&rx_wp, w + 1);
            }
        }
        if (rd(U_ST) & 0x8){
            wr(U_CLR, 1);  // clear an RX overflow
            atomic_fetch_add(&uart_ovf, 1);
        }
        usleep(200);
    }
    return NULL;
}
static int rx_byte(void){
    unsigned rp = atomic_load(&rx_rp);
    if (rp == atomic_load(&rx_wp))
        return -1;
    int b = rx_ring[rp % sizeof rx_ring];
    atomic_store(&rx_rp, rp + 1);
    return b;
}

// =============================================================================
// Small helpers: shell commands, temperature, sysfs access to the AD9361
// =============================================================================
// first line of a command's output (without trailing whitespace); 0 = success
static int read_cmd_line(const char *cmd, char *out, size_t n){
    FILE *p = popen(cmd, "r");
    if (!p)
        return -1;
    out[0] = 0;
    if (fgets(out, (int)n, p) == NULL){
        pclose(p);
        return -1;
    }
    size_t l = strlen(out);
    while (l && (out[l - 1] == '\n' || out[l - 1] == '\r' || out[l - 1] == ' ' || out[l - 1] == '\t'))
        out[--l] = 0;
    return pclose(p) == 0 ? 0 : 1;
}
static double quant(double db){  // 0.25 dB grid, clamped
    if (db < 0.0)
        db = 0.0;
    if (db > ATTEN_MAX)
        db = ATTEN_MAX;
    return floor(db * 4.0 + 0.5) / 4.0;
}
static void find_temp_path(void){
    for (int i = 0; i < 8; i++){
        char p[128];
        snprintf(p, sizeof p, "/sys/bus/iio/devices/iio:device%d/in_temp0_input", i);
        if (access(p, R_OK) == 0){
            snprintf(temp_path, sizeof temp_path, "%s", p);
            return;
        }
    }
}
static void refresh_temp(void){
    if (!temp_path[0])
        return;
    FILE *f = fopen(temp_path, "r");
    if (!f)
        return;
    int v;
    if (fscanf(f, "%d", &v) == 1)
        temp_mC = v;
    fclose(f);
}

// Direct sysfs access to the ad9361-phy IIO device. An iio_attr process takes ~100 ms, a sysfs write ~1 ms: the mute that starts
// a tune and the retune + calibration use it, so the carrier that still leaks through the maximum attenuation is on the air for
// as short a time as possible.
static char phy_dir[80] = "";
static const char *phy_find(void){
    if (phy_dir[0])
        return phy_dir;
    for (int i = 0; i < 8; i++){
        char pth[96], nm[32] = "";
        snprintf(pth, sizeof pth, "/sys/bus/iio/devices/iio:device%d/name", i);
        FILE *f = fopen(pth, "r");
        if (!f)
            continue;
        if (fgets(nm, sizeof nm, f))
            nm[strcspn(nm, "\r\n")] = 0;
        fclose(f);
        if (!strcmp(nm, "ad9361-phy")){
            snprintf(phy_dir, sizeof phy_dir, "/sys/bus/iio/devices/iio:device%d", i);
            break;
        }
    }
    return phy_dir;
}
static int phy_write(const char *attr, const char *val){
    if (!phy_find()[0])
        return -1;
    char pth[140];
    snprintf(pth, sizeof pth, "%s/%s", phy_dir, attr);
    FILE *f = fopen(pth, "w");
    if (!f)
        return -1;
    int rc = (fputs(val, f) < 0) ? -1 : 0;
    if (fclose(f) != 0)
        rc = -1;
    return rc;
}
// ---- TX attenuation on the chip (NB: 'iio_attr -q' suppresses output; fine for writes) -------
// full-scale-equivalent attenuation -> the value on the chip (mute stays mute)
static double chip_atten(double db){
    if (db >= ATTEN_MUTE - 0.01)
        return ATTEN_MUTE;
    double c = db + dig_db;
    if (c < 0.0)
        c = 0.0;
    if (c > ATTEN_MUTE)
        c = ATTEN_MUTE;
    return floor(c * 4.0 + 0.5) / 4.0;
}
static int hw_set_atten(double db){
    db = chip_atten(db);
    char v[16];
    snprintf(v, sizeof v, "-%.2f", db);
    // sysfs: ~1 ms, checked; the iio_attr process below is the fallback
    if (phy_write("out_voltage0_hardwaregain", v) == 0)
        return 1;
    char c[160];
    snprintf(c, sizeof c, "iio_attr -q -o -c ad9361-phy voltage0 hardwaregain -- -%.2f >/dev/null 2>&1", db);
    return system(c) == 0;
}
// =============================================================================
// FPGA limiter / conditioner and the deviation meter
// =============================================================================
// LIMCONF; kdev= and ceil_khz= are only the fallback until the Pico sends its K / H
static void lim_conf_read(void){
    FILE *f = fopen(LIMCONF, "r");
    if (!f)
        return;
    char ln[96];
    while (fgets(ln, sizeof ln, f)){
        if (!strncmp(ln, "kdev=", 5)){
            if (!kdev_from_pico)
                kdev_cfg = atoi(ln + 5);
        } else if (!strncmp(ln, "ceil_khz=", 9)){
            if (!ceil_from_pico)
                ceil_user = atof(ln + 9);
        } else if (!strncmp(ln, "ceil_max_khz=", 13))
            ceil_max_khz = atof(ln + 13);
        else if (!strncmp(ln, "guard_low=", 10)){
            double v = atof(ln + 10);
            if (v >= 3.0 && v <= 12.0)
                guard_low = v;
        } else if (!strncmp(ln, "guard=", 6)){
            if (!guard_from_pico)
                guard_on = atoi(ln + 6) ? 1 : 0;
        }
    }
    fclose(f);
    if (!isfinite(ceil_user))
        ceil_user = 67.0;
    if (!isfinite(ceil_max_khz))
        ceil_max_khz = 70.0;
    // hard upper bound for conf values (the Pico H may go up to 150)
    if (ceil_max_khz > 70.0)
        ceil_max_khz = 70.0;
    if (!ceil_from_pico){
        if (ceil_user > ceil_max_khz)
            ceil_user = ceil_max_khz;
        if (ceil_user < 30.0)
            ceil_user = 30.0;
        if (!guard_act || ceil_khz > ceil_user){
            ceil_khz = ceil_user;
            ceil_tgt = ceil_user;
        }
    }
    if (kdev_cfg < 10)
        kdev_cfg = 10;
    if (kdev_cfg > 250)
        kdev_cfg = 250;
}
// Does the conditioner exist in the bitstream? NEVER write to detect it: a bitstream without conditioner has a 5-bit
// register address, so 0x20 folds back to 0x00 (CTRL) and 0x24 to 0x04 (OFFSET); a test write could
// switch the modulation off. READ only: in such a bitstream 0x20/0x24 return the same value as 0x00/0x04 (alias); with
// the conditioner they are separate registers (LIM_CEIL has its own default 0x733333, LIM_CTRL default 3).
static void lim_probe(void){
    uint32_t a = rd(R_LCEIL), b = rd(R_CTRL), c = rd(R_LCTRL), d = rd(R_OFFSET);
    lim_present = (a != b) || (c != d);
    // register block with 6-bit address (also if the conditioner is bypassed): 0x3C is then safe to use
    has_dbg = lim_present;
    // Bitstream with bypassed conditioner (USE_SC=0): SC_STATE[1:0] reads 3 -> NO limiter active (but saturation in the
    // interpolator).
    if (lim_present && (rd(R_LSTAT) & 3u) == 3u){
        lim_present = 0;
        lim_bypass = 1;
    }
}
// diagnostic word sel (12 = bitstream build id, 19/21/24..31 = deviation meter)
static uint32_t dbg_rd(int sel){
    wr(R_DBG, (uint32_t)sel);
    return rd(R_DBG);
}
#define GR_N 64  // swing meter ring: last 64 windows of 20 ms (1.28 s)
static double gr[GR_N];
static int gr_cnt = 0, gr_head = 0;  // gr_head = next write position; gr_cnt = number of valid values
static int gr_mode = 0;  // 1 = bitstream with 20 ms windows + peak history (id >= B1D0000E)
static void gr_push(double v){
    gr[gr_head] = v;
    gr_head = (gr_head + 1) % GR_N;
    if (gr_cnt < GR_N)
        gr_cnt++;
}
// Peak deviation meter (?D) and swing meter (?G): every closed 20 ms window (peak |comp| at the modulator input, after
// limiter + interpolator) as kHz.
// Bitstreams from B1D0000E on deliver the last 8 window maxima (words 24..31, 24 = newest) + sequence number (word 21); the
// daemon reads this at least every 100 ms (8 x 20 ms = 160 ms history) and builds the ring with absolute window position
// (missed = ring cleared). Bitstreams B1D00009..0D deliver one window of 0.25 s instead (word 19 = peak, word 21 = window
// sequence number), gr_mode = 0. Only in bitstreams with build id >= B1D00009 (word 12); otherwise dev_ok = 0 (?D then
// answers d=na).
static void dev_poll(void){
    if (!has_dbg){
        dev_ok = 0;
        return;
    }
    {
        uint32_t id = dbg_rd(12);
        if (id < 0xB1D00009u || id > 0xB1D000FFu){
            dev_ok = 0;
            return;
        }
        gr_mode = (id >= 0xB1D0000Eu);
    }
    int k = (int)(rd(R_KDEV) & 0x3FFFF);
    double f = 0.75 * (double)k / 8388608.0;
    uint32_t s1 = 0, s2 = 1, a = 0, w[8] = { 0 };
    if (!gr_mode){
        // sequence number before and after: avoids counter tearing
        for (int t = 0; t < 3 && s1 != s2; t++){
            s1 = dbg_rd(21);
            a = dbg_rd(19) & 0xFFFFFFu;
            s2 = dbg_rd(21);
        }
        dev_pk_khz = (double)a * f;
    } else {
        for (int t = 0; t < 4 && s1 != s2; t++){
            s1 = dbg_rd(21);
            for (int i = 0; i < 8; i++)
                w[i] = dbg_rd(24 + i) & 0xFFFFFFu;
            s2 = dbg_rd(21);
        }
        uint32_t n = s1 - dev_seq_u;  // windows since the previous poll
        // first poll or missed: restart the ring
        if (dev_seq_u == 0xFFFFFFFFu || n > 8){
            gr_cnt = 0;
            gr_head = 0;
            n = (n > 8) ? 8 : n;
        }
        if (s1 != s2)
            n = 0;  // tearing: skip this poll
        else
            for (int i = (int)n - 1; i >= 0; i--)
                gr_push((double)w[i] * f);  // oldest first
        if (s1 == s2)
            dev_seq_u = s1;
        // ?D = largest of the last 12 windows (~0.25 s)
        double m = 0.0;
        int nn = gr_cnt < 12 ? gr_cnt : 12;
        for (int i = 1; i <= nn; i++){
            double v = gr[(gr_head + GR_N - i) % GR_N];
            if (v > m)
                m = v;
        }
        dev_pk_khz = m;
        if (m >= dev_hold || mono() - dev_hold_t > 60.0){
            dev_hold = m;
            dev_hold_t = mono();
        }
        s1 = dev_seq_u;
    }
    if (s1 != dev_seq){
        dev_seq = s1;
        dev_last_t = mono();
    }
    dev_ok = 1;
}
// kdev + limiter ceiling to the FPGA. Without conditioner never kdev > KDEV_FIXED (an excessive drive could then pass unchecked).
static void lim_apply(void){
    int k = kdev_cfg;
    if (!lim_present && k > KDEV_FIXED)
        k = KDEV_FIXED;
    if ((uint32_t)k != (rd(R_KDEV) & 0x3FFFF))
        fprintf(stderr, "   -> kdev %d (conf %d, limiter %s)\n", k, kdev_cfg, lim_present ? "present" : "MISSING");
    if (!null_active)
        wr(R_KDEV, (uint32_t)k);  // a running LO nulling needs a silent carrier
    if (lim_present){
        // deviation = comp/2^23 x kdev x 750 Hz  =>  comp_ceil = dev_ceil / (kdev x 750) x 2^23,
        // with 1 % margin (interpolation overshoot)
        double c = ceil_khz * 1000.0 / ((double)k * 750.0) * 8388608.0 * 0.99;
        if (c > 8388607.0)
            c = 8388607.0;
        if (c < 0.0)
            c = 0.0;
        wr(R_LCEIL, (uint32_t)c);
        // limiter (bit 0, by 'B') + soft fade (bit 1, always) on
        wr(R_LCTRL, (lim_user ? 0x1u : 0x0u) | 0x2u);
    }
}
// Read out statistics (every LIM_POLL s) and clear; read counters twice against 'tearing' from the clock-domain crossing
static void lim_poll(void){
    if (!lim_present)
        return;
    uint32_t gmin, evt, pk, st, uf, a;
    do {
        a = rd(R_LEVT);
        evt = rd(R_LEVT);
    } while (a != evt);
    do {
        a = rd(R_LUF);
        uf = rd(R_LUF);
    } while (a != uf);
    gmin = rd(R_LGMIN) & 0x1FFFF;
    pk = rd(R_LPEAK) & 0xFFFFFF;
    st = rd(R_LSTAT);
    // clear statistics (window starts anew); keeps the B choice
    wr(R_LCTRL, (lim_user ? 0x1u : 0x0u) | 0x2u | 0x4u);
    lim_gr_db = (gmin > 0 && gmin < 65536) ? -20.0 * log10((double)gmin / 65536.0) : 0.0;
    lim_in_pct = (int)(100.0 * pk / 8388608.0 + 0.5);
    if (uf != lim_uf)
        fprintf(stderr, "   !! I2S dropped out %u time(s) (fade active, state %u)\n", uf - lim_uf, st & 3);
    if (gmin < 65536)
        fprintf(stderr, "   .. limiter acted: max %.1f dB gain reduction, input peak %d %%, %u samples\n", lim_gr_db,
                lim_in_pct, evt - lim_evt);
    lim_evt = evt;
    lim_uf = uf;
}

// =============================================================================
// TX output: attenuation of TX1/TX2, low-IF, I/Q corrections, TX LO
// =============================================================================
// Read config (MASKCONF): enable=, rx=, port=, twin=. Also sets the globals twin_enable/mask_rx_cfg.
static void read_conf(int *en, int *rx, char *port, size_t pn){
    *en = 0;
    *rx = 1;
    snprintf(port, pn, "A_BALANCED");
    twin_enable = 0;
    FILE *f = fopen(MASKCONF, "r");
    // no conf (a new Pluto): the standard setup, a directional coupler on TX1 into RX2
    if (!f){
        *en = 1;
        *rx = 2;
        mask_rx_cfg = 2;
        return;
    }
    char ln[96];
    while (fgets(ln, sizeof ln, f)){
        if (!strncmp(ln, "enable=", 7))
            *en = atoi(ln + 7);
        else if (!strncmp(ln, "rx=", 3))
            *rx = atoi(ln + 3);
        else if (!strncmp(ln, "twin=", 5))
            twin_enable = atoi(ln + 5);
        else if (!strncmp(ln, "port=", 5)){
            snprintf(port, pn, "%s", ln + 5);
            char *e = strpbrk(port, "\r\n ");
            if (e)
                *e = 0;
        }
    }
    fclose(f);
    mask_rx_cfg = (*rx == 2) ? 2 : 1;
}
// cal_hold: the output stays muted (maximum attenuation, TX1 and TX2) while the transmitter retunes and the AD9361 calibrates for
// the new LO frequency, and is released afterwards.
static int cal_hold = 0;
static double cal_hold_t = 0.0;
// TX2 (twin) follows TX1: same attenuation, never lower than TX2_MIN_ATTEN, and fully closed on E 0.
static void twin_apply(void){
    // TX2 not used (e.g. the mask monitor measures TX1 through a coupler): keep it off
    if (!twin_enable){
        if (fabs(applied_a2 - ATTEN_MUTE) > 0.01){
            char v2m[16];
            snprintf(v2m, sizeof v2m, "-%.2f", ATTEN_MUTE);
            if (phy_write("out_voltage1_hardwaregain", v2m) == 0)
                applied_a2 = ATTEN_MUTE;
        }
        return;
    }
    static double twin_next_try = 0.0;
    // have channel 2 (TX2) select 'external data' = the modulator (DATA_SEL=2)
    if (!twin_sel_done && mono() >= twin_next_try){
        if (system("iio_reg cf-ad9361-dds-core-lpc 0x0498 0x2 >/dev/null 2>&1; "
                   "iio_reg cf-ad9361-dds-core-lpc 0x04D8 0x2 >/dev/null 2>&1") == 0)
            twin_sel_done = 1;
        else
            twin_next_try = mono() + 30.0;  // a system() call blocks the main loop: do not retry every second
    }
    // With the transmitter on, TX2 is always at -15 dBm (attenuation TX2_MIN_ATTEN), even if TX1 is lower: the mask shoulder
    // grows with power, so TX2 at -15 dBm is conservative for lower TX1 levels, and the measurement keeps a good signal-to-noise
    // ratio. Mute on E 0.
    double a2 = (tx_off || cal_hold) ? ATTEN_MUTE : TX2_MIN_ATTEN;
    a2 = quant(a2);
    if (fabs(a2 - applied_a2) < 0.01)
        return;
    char v2[16];
    snprintf(v2, sizeof v2, "-%.2f", chip_atten(a2));
    if (phy_write("out_voltage1_hardwaregain", v2) == 0){
        applied_a2 = a2;
        return;
    }
    char c[170];
    snprintf(c, sizeof c, "iio_attr -q -o -c ad9361-phy voltage1 hardwaregain -- -%.2f >/dev/null 2>&1", chip_atten(a2));
    if (system(c) == 0)
        applied_a2 = a2;
}
static void apply_atten(double total){  // idempotent + smooth
    if (total < ATTEN_FLOOR)
        total = ATTEN_FLOOR;  // never more power than P_MAX_DBM (not even through ALC trim)
    // a retune/calibration holds the output muted: no level change may release it
    if (cal_hold)
        total = ATTEN_MUTE;
    total = quant(total);
    if (fabs(total - applied_a) < 0.01){
        twin_apply();
        return;
    }
    if (hw_set_atten(total))
        applied_a = total;
    twin_apply();
}
static void apply_current(void){  // what should be on the chip now
    apply_atten((tx_off || cal_hold) ? ATTEN_MUTE : nom_a + trim);
}
static long long lowif_hz(void){
    return (long long)llround(lowif_khz * 1000.0);
}
// what the TX LO has to be programmed to
static long long lo_freq(void){
    return last_f - lowif_hz();
}
// the NCO runs at 12.288 MHz with a 24-bit phase: inc = Hz * 2^24 / 12288000
static void nco_offset_apply(void){
    long long inc = (long long)llround(lowif_khz * 1000.0 * 16777216.0 / 12288000.0);
    wr(R_OFFSET, (uint32_t)(inc & 0xFFFFFF));
}
// headroom for the corrections (a clipped constant-envelope carrier would make harmonics)
static uint32_t iq_level(void){
    double mag = (double)(abs(iq_dc_i) > abs(iq_dc_q) ? abs(iq_dc_i) : abs(iq_dc_q)) / 32767.0 +
                 fabs((double)iq_gain_ppm) * 1e-6 + fabs((double)iq_skew_ppm) * 1e-6;
    double fs = 65535.0 * pow(10.0, dig_db / 20.0);
    if (mag == 0.0)
        return (uint32_t)fs;
    double lv = fs * (1.0 - 1.05 * mag - 0.002);
    if (lv > 65535.0)
        lv = 65535.0;
    if (lv < 50000.0 * fs / 65535.0)
        lv = 50000.0 * fs / 65535.0;
    return (uint32_t)lv;
}
static void chf_apply(void){
    int m = chf_mode(chf_khz);
    if (has_chf)
        wr(R_CHF, (has_chf >= 2 || m <= 3) ? (uint32_t)m : 0u);
}
// Mask control: the FPGA tests every block of 64 composite samples (FM at the deviation scale kdev, 64-point FFT at
// 384 kHz with a Hann window, 6 kHz bins) against the SM.1268 mask minus mg_db and lowers the gain where needed (see
// skypluto_maskctl.v). The 16 thresholds are the power of a whole carrier in one bin times the mask level at 78..168 kHz
// (bin |k| = 13..28), >> 10 - computed exactly as in sim/maskctl_model.py.
static void mask_apply(void){
    if (!has_mask)
        return;
    if (mg_db <= 0.0){
        wr(R_MCTL, 0);
        return;
    }
    static const double mf[6] = { 0, 74, 107.5, 124, 152.5, 170 }, md[6] = { 0, 0, -15, -30, -40, -40 };
    double s = 0.0;
    for (int t = 0; t < 64; t++){
        long w = lround(32767.0 * 0.5 * (1.0 - cos(2.0 * M_PI * t / 64.0)));
        s += (double)((w * 8191) >> 13);
    }
    double pref = s * s;
    for (int k = 0; k < 16; k++){
        double f = (13 + k) * 6.0, d = md[5];
        for (int i = 0; i < 5; i++)
            if (f >= mf[i] && f <= mf[i + 1]){
                d = md[i] + (md[i + 1] - md[i]) * (f - mf[i]) / (mf[i + 1] - mf[i]);
                break;
            }
        long long v = (long long)(pref * pow(10.0, (d - mg_db) / 10.0)) >> 10;
        if (v > 0x0FFFFFFF)
            v = 0x0FFFFFFF;
        wr(R_MTHR, ((uint32_t)k << 28) | (uint32_t)v);
    }
    wr(R_MCTL, 1);
}
static void iq_apply(void){
    wr(R_DCI, (uint32_t)(iq_dc_i & 0xFFF));
    wr(R_DCQ, (uint32_t)(iq_dc_q & 0xFFF));
    if (has_iq){
        long long g = (long long)llround(iq_gain_ppm * 262144.0 / 1e6), q = (long long)llround(iq_skew_ppm * 262144.0 / 1e6);
        wr(R_QGAIN, (uint32_t)(g & 0x3FFFF));
        wr(R_QSKEW, (uint32_t)(q & 0x3FFFF));
    }
    wr(R_LEVEL, iq_level());
}
static void iq_conf_write(void){
    FILE *f = fopen(IQ_CONF ".new", "w");
    if (!f)
        return;
    fprintf(f, "# digital I/Q corrections and low-IF offset (written by the DC / IQ / OFS commands)\n");
    // the FM bandwidth is stored, not the temporary one of DAB mode
    fprintf(f,
            "dc_i=%d\ndc_q=%d\nqgain_ppm=%d\nqskew_ppm=%d\nlowif_khz=%.3f\nlevel_db=%.1f\n"
            "null_auto=%d\nnull_rx=%d\ncal_temp=%d\nchf_khz=%d\ntx_bw_khz=%d\nmask_db=%.1f\n",
            iq_dc_i, iq_dc_q, iq_gain_ppm, iq_skew_ppm, lowif_khz, dig_db, null_auto, null_rx, cal_temp_auto, chf_khz,
            (dab_mode && dab_tb_fm > 0) ? dab_tb_fm : tx_bw_khz, mg_db);
    if (fclose(f) == 0)  // a failed write (flash full) must not replace the good file
        rename(IQ_CONF ".new", IQ_CONF);
}
static void iq_conf_read(void){
    FILE *f = fopen(IQ_CONF, "r");
    if (!f)
        return;
    char ln[96];
    while (fgets(ln, sizeof ln, f)){
        int v;
        double d;
        if (!strncmp(ln, "dc_i=", 5)){
            v = atoi(ln + 5);
            if (v >= -2047 && v <= 2047)
                iq_dc_i = v;
        } else if (!strncmp(ln, "dc_q=", 5)){
            v = atoi(ln + 5);
            if (v >= -2047 && v <= 2047)
                iq_dc_q = v;
        } else if (!strncmp(ln, "qgain_ppm=", 10)){
            v = atoi(ln + 10);
            if (abs(v) <= 400000)
                iq_gain_ppm = v;
        } else if (!strncmp(ln, "qskew_ppm=", 10)){
            v = atoi(ln + 10);
            if (abs(v) <= 400000)
                iq_skew_ppm = v;
        } else if (!strncmp(ln, "lowif_khz=", 10)){
            d = atof(ln + 10);
            if (isfinite(d) && fabs(d) <= 250.0)
                lowif_khz = d;
        } else if (!strncmp(ln, "null_auto=", 10))
            null_auto = atoi(ln + 10) ? 1 : 0;
        else if (!strncmp(ln, "null_rx=", 8))
            null_rx = (atoi(ln + 8) == 1) ? 1 : 2;
        else if (!strncmp(ln, "cal_temp=", 9))
            cal_temp_auto = atoi(ln + 9) ? 1 : 0;
        else if (!strncmp(ln, "chf_khz=", 8)){
            v = atoi(ln + 8);
            chf_khz = chf_mode(v) ? v : 0;
        } else if (!strncmp(ln, "mask_db=", 8)){
            d = atof(ln + 8);
            mg_db = (isfinite(d) && d >= 0.5 && d <= 12.0) ? d : 0.0;
        } else if (!strncmp(ln, "tx_bw_khz=", 10)){
            v = atoi(ln + 10);
            if (v >= 600 && v <= 18000)
                tx_bw_khz = v;
        } else if (!strncmp(ln, "level_db=", 9)){
            d = atof(ln + 9);
            if (isfinite(d) && d >= -20.0 && d <= 0.0)
                dig_db = d;
        }
    }
    fclose(f);
}
// TX-LO (altvoltage1) of the AD9361 off/on: E 0 = really switch the synthesizer off (no carrier leakage; maximum attenuation
// alone still let a weak carrier through). TX1 and TX2 share the same TX-LO.  On: switch the LO on and reprogram the frequency
// (lets the PLL lock); the attenuation is then still at maximum and is only restored afterwards.
static int lo_pd = 0;
static void tx_lo_power(int on){
    if (on){
        if (phy_write("out_altvoltage1_TX_LO_powerdown", "0") == 0 ||
            system("iio_attr -q -o -c ad9361-phy altvoltage1 powerdown 0 >/dev/null 2>&1") == 0)
            lo_pd = 0;
        if (last_f > 0){
            char c[160], fv[24];
            snprintf(fv, sizeof fv, "%lld", lo_freq());
            snprintf(c, sizeof c, "iio_attr -q -o -c ad9361-phy altvoltage1 frequency %lld >/dev/null 2>&1", lo_freq());
            if (phy_write("out_altvoltage1_TX_LO_frequency", fv) != 0 && system(c) != 0){
                fprintf(stderr, "   !! TX LO retune after E 1 FAILED (%lld)\n", lo_freq());
                fflush(stderr);
            }
        }
    } else {
        if (lo_pd)
            return;
        if (phy_write("out_altvoltage1_TX_LO_powerdown", "1") == 0 ||
            system("iio_attr -q -o -c ad9361-phy altvoltage1 powerdown 1 >/dev/null 2>&1") == 0)
            lo_pd = 1;
    }
}
// time of the last level/frequency/on-off change (the mask monitor waits a moment afterwards)
static double lvl_change_t = 0.0;
static void alc_reset(double delay){
    ref_valid = 0;
    alc_state = "wait";
    m_big = 0;
    m_next = mono() + delay;
    lvl_change_t = mono();
}

// =============================================================================
// Measurements that own the RX path (J, Y, Z, LO nulling), calibration, stored calibrations
// =============================================================================
// Impulse measurement (end-to-end group delay): 'J <secs> [pct]' starts skypluto-mask --ir; output /tmp/pluto_ir.csv.
// Y (LO/fine spectrum), Z (MPX recording) and the LO nulling use the same child-process slot (ir_pid).
static void cs_store(long long lo);
// ir_kind: 1 = impulse measurement (J), 2 = LO/fine spectrum (Y), 3 = MPX recording (Z), 4 = LO/image nulling
static pid_t ir_pid = -1;
static double ir_t0 = 0.0, ir_secs = 0.0;
static int ir_rc = -1;
static int ir_kind = 0;
// the J/Y/Z/nulling child has ended (or could not be started): undo what was set for it
static void ir_finish(void){
    if (ir_kind == 1)
        wr(R_IMPC, 0);  // RX1 back to pass-through
    // LO nulling: take the new DC offset (unless the frequency changed meanwhile), restore the rest
    if (ir_kind == 4){
        null_active = 0;
        char ln[256] = "";
        FILE *f = fopen("/tmp/pluto_null.txt", "r");
        if (f){
            if (!fgets(ln, sizeof ln, f))
                ln[0] = 0;
            fclose(f);
        }
        for (char *q = ln; *q; q++)
            if (*q == '\n' || *q == '\r')
                *q = 0;
        int a, b, qg, qs;
        char iqs[8] = "";
        int nf = (last_f == null_f) ? sscanf(ln, "NULL ok dci=%d dcq=%d qg=%d qs=%d iq=%7s", &a, &b, &qg, &qs, iqs) : 0;
        if (nf >= 2 && a >= -2047 && a <= 2047 && b >= -2047 && b <= 2047){
            iq_dc_i = a;
            iq_dc_q = b;
            // the image nulling: register units 2^-18 -> ppm
            if (nf == 5 && has_iq && !strcmp(iqs, "ok") && abs(qg) <= 100000 && abs(qs) <= 100000){
                iq_gain_ppm = (int)llround(qg * 1e6 / 262144.0);
                iq_skew_ppm = (int)llround(qs * 1e6 / 262144.0);
            }
            iq_conf_write();
        } else if (last_f != null_f && ln[0])
            snprintf(ln, sizeof ln, "NULL err=retuned");
        // the daemon's DC (new or old), the level, the NCO and kdev back into the registers
        iq_apply();
        nco_offset_apply();
        lim_apply();
        applied_a2 = -1.0;
        twin_apply();  // TX2 back on
        if (pw_en)
            pw_rx1_init();
        snprintf(null_last, sizeof null_last, "%s", ln[0] ? ln : "NULL err=noresult");
        fprintf(stderr, "   -> LO nulling: %s\n", null_last);
        fflush(stderr);
        // the calibration + nulling that is on the air now, for the next opening on this frequency
        if (last_f == null_f && !tx_off)
            cs_store(lo_freq());
    }
    unlink("/tmp/skypluto.hold");
}
// TX calibration of the AD9361: tx_quad (TX LO leakage and image, ~0.1 s). rf_dc_offs is the RX RF DC offset calibration
// (~1.7 s): it does nothing for the output and only runs after a boot and when the LO moved by more than 100 MHz since it
// last ran (the RX2 measurement path follows the carrier). The chip's calibration is only valid for the LO frequency it ran
// at, so it is repeated in a child process (started and reaped in the main loop) after every tune and every time the
// transmitter opens and when the die temperature has drifted by 8 degC (the output is muted during all of them).
static double cal_failed_t = 0.0;  // when the calibration gave up: it is tried again after 30 s
// cal_fail: consecutive failed attempts; cal_failed: gave up (the output stays muted until the next F/E); cal_try: fork failures
static int cal_fail = 0, cal_failed = 0, cal_try = 0;
// LO frequency the running child has to reach (0 = no retune)
static long long cal_expect_f = 0;
// die temperature (m degC) at the last calibration; consecutive 15 s checks with a drift
static int cal_temp_ref = 0, cal_drift = 0;
static double cal_last_end = 0.0, cal_temp_chk = 0.0;
// cal_retune: the calibration child also retunes the TX-LO to last_f (a tune while the transmitter is open)
static int cal_pending = 0, cal_retune = 0;
static pid_t cal_pid = -1;
static double cal_due = 0.0, cal_t0 = 0.0;
static void measure_finish(void);
// ---- stored calibrations: the result of the last calibration per TX LO frequency -------------------------------
// After every calibration (and its nulling) the AD9361's own TX calibration result (registers 0x08E..0x09D: phase, gain and
// LO-leak offsets of TX1/TX2, read through debugfs) and the digital corrections (DC, gain/skew) are stored per TX LO
// frequency in CALSTORE. When the transmitter opens on a frequency that has a stored set and that is not a frequency change
// (the first opening after a boot, or reopening on the same frequency), the set is written back instead of calibrating: no
// chip calibration and no nulling. A frequency change, CAL, a failed calibration and a temperature recalibration always
// calibrate.
#define CALSTORE "/mnt/jffs2/skypluto-cal.conf"
#define CS_N     16  // frequencies kept (most recent first)
#define CS_R0    0x08E
#define CS_NR    16
// force bits: 0xFF = use 0x08E..0x09D as written (restore), 0x00 = the chip's own calibration result
#define CS_FORCE 0x09F
// TX LO frequency of the last calibration (or restore) in this session; 0 = none yet (after a boot)
static long long cal_last_lo = 0;
// LO frequency of the last RX RF DC offset calibration (rf_dc_offs); 0 = none yet
static long long rfdc_lo = 0;
// cal_force: the next calibration must be a real one; cal_restoring: the running child only tunes (restore)
static int cal_force = 0, cal_restoring = 0;
static char cs_dbg[96] = "";
static const char *cs_dbgfile(void){  // debugfs direct_reg_access of ad9361-phy
    if (!cs_dbg[0] && phy_find()[0]){
        const char *b = strrchr(phy_dir, '/');
        if (b)
            snprintf(cs_dbg, sizeof cs_dbg, "/sys/kernel/debug/iio%s/direct_reg_access", b);
        if (access(cs_dbg, R_OK | W_OK) != 0)
            cs_dbg[0] = 0;
    }
    return cs_dbg;
}
static int cs_reg_rd(int reg, int *v){
    const char *fn = cs_dbgfile();
    if (!fn[0])
        return -1;
    FILE *f = fopen(fn, "w");
    if (!f)
        return -1;
    fprintf(f, "0x%X", reg);
    if (fclose(f) != 0)
        return -1;
    f = fopen(fn, "r");
    if (!f)
        return -1;
    char b[32] = "";
    int ok = fgets(b, sizeof b, f) != NULL;
    fclose(f);
    if (!ok)
        return -1;
    *v = (int)strtol(b, NULL, 0) & 0xFF;
    return 0;
}
static int cs_reg_wr(int reg, int v){
    const char *fn = cs_dbgfile();
    if (!fn[0])
        return -1;
    FILE *f = fopen(fn, "w");
    if (!f)
        return -1;
    fprintf(f, "0x%X 0x%X", reg, v & 0xFF);
    return fclose(f) == 0 ? 0 : -1;
}
// one stored set: LO frequency, die temperature, chip registers, digital corrections; bw: TX analog bandwidth (kHz) it was
// made with
typedef struct {
    long long f;
    int t_mC, r[CS_NR], dci, dcq, qg, qs, bw;
} CalSet;
static int cs_load(CalSet *a){
    int n = 0;
    FILE *f = fopen(CALSTORE, "r");
    if (!f)
        return 0;
    char ln[400];
    while (n < CS_N && fgets(ln, sizeof ln, f)){
        CalSet c;
        char rh[CS_NR * 2 + 4] = "";
        if (sscanf(ln, "f=%lld t=%d r=%34s dci=%d dcq=%d qg=%d qs=%d", &c.f, &c.t_mC, rh, &c.dci, &c.dcq, &c.qg, &c.qs) != 7 ||
            strlen(rh) != CS_NR * 2)
            continue;
        // sets from before TB: the driver's 18 MHz
        {
            const char *b = strstr(ln, " bw=");
            c.bw = b ? atoi(b + 4) : 18000;
        }
        int ok = 1;
        for (int i = 0; i < CS_NR; i++){
            unsigned v;
            if (sscanf(rh + 2 * i, "%2x", &v) != 1){
                ok = 0;
                break;
            }
            c.r[i] = (int)v;
        }
        if (ok)
            a[n++] = c;
    }
    fclose(f);
    return n;
}
static int cs_find(long long lo, CalSet *out){
    CalSet a[CS_N];
    int n = cs_load(a);
    // another TX bandwidth shifts the I/Q balance: calibrate
    for (int i = 0; i < n; i++)
        if (a[i].f == lo && a[i].bw == tx_bw_khz){
            *out = a[i];
            return 1;
        }
    return 0;
}
// store the set that is on the air now for TX LO frequency lo (the chip registers as they are, the daemon's digital corrections)
static void cs_store(long long lo){
    if (lo <= 0 || fabs(lowif_khz) > 0.0005)
        return;
    CalSet c;
    c.f = lo;
    c.t_mC = temp_mC;
    c.dci = iq_dc_i;
    c.dcq = iq_dc_q;
    c.qg = iq_gain_ppm;
    c.qs = iq_skew_ppm;
    c.bw = tx_bw_khz;
    for (int i = 0; i < CS_NR; i++)
        if (cs_reg_rd(CS_R0 + i, &c.r[i]) != 0)
            return;
    CalSet a[CS_N];
    int n = cs_load(a);
    FILE *f = fopen(CALSTORE ".tmp", "w");
    if (!f)
        return;
    char rh[CS_NR * 2 + 1];
    for (int i = 0; i < CS_NR; i++)
        snprintf(rh + 2 * i, 3, "%02x", c.r[i]);
    fprintf(f, "f=%lld t=%d r=%s dci=%d dcq=%d qg=%d qs=%d bw=%d\n", c.f, c.t_mC, rh, c.dci, c.dcq, c.qg, c.qs, c.bw);
    for (int i = 0, k = 1; i < n && k < CS_N; i++){
        if (a[i].f == lo)
            continue;
        for (int j = 0; j < CS_NR; j++)
            snprintf(rh + 2 * j, 3, "%02x", a[i].r[j]);
        fprintf(f, "f=%lld t=%d r=%s dci=%d dcq=%d qg=%d qs=%d bw=%d\n", a[i].f, a[i].t_mC, rh, a[i].dci, a[i].dcq, a[i].qg,
                a[i].qs, a[i].bw);
        k++;
    }
    if (fclose(f) == 0)
        rename(CALSTORE ".tmp", CALSTORE);
    fprintf(stderr, "   -> calibration stored for %lld Hz (%.1f C)\n", lo, temp_mC / 1000.0);
    fflush(stderr);
}
// write a stored set back (chip registers + digital corrections); 0 = done
static int cs_restore(const CalSet *c){
    // 0x09F (force bits) FIRST: only with these set does the chip use (and read back) the values written to 0x08E..0x09D instead
    // of its own last result
    {
        int fv = -1;
        if (cs_reg_wr(CS_FORCE, 0xFF) != 0 || cs_reg_rd(CS_FORCE, &fv) != 0 || fv != 0xFF){
            fprintf(stderr, "   !! force register 0x09F not set (%d)\n", fv);
            return -1;
        }
    }
    for (int i = 0; i < CS_NR; i++)
        if (cs_reg_wr(CS_R0 + i, c->r[i]) != 0){
            fprintf(stderr, "   !! writing 0x%03X failed (%s)\n", CS_R0 + i, cs_dbgfile());
            cs_reg_wr(CS_FORCE, 0);
            return -1;
        }
    for (int i = 0; i < CS_NR; i++){
        int v = -1;  // read back
        if (cs_reg_rd(CS_R0 + i, &v) != 0 || v != c->r[i]){
            fprintf(stderr, "   !! read-back error 0x%03X: %d, expected %d\n", CS_R0 + i, v, c->r[i]);
            cs_reg_wr(CS_FORCE, 0);
            return -1;
        }
    }
    iq_dc_i = c->dci;
    iq_dc_q = c->dcq;
    iq_gain_ppm = c->qg;
    iq_skew_ppm = c->qs;
    iq_apply();
    iq_conf_write();
    return 0;
}
// Starts the LO nulling (meter tool --null on RX2 or RX1, see null_rx). 0 = started, else the reason: 1 off, 2 busy,
// 3 level above -15 dBm, 4 low-IF offset set, 5 no tool, 6 fork.
static int null_start(void){
    if (tx_off || last_f <= 0)
        return 1;
    if (ir_pid > 0 || cal_hold || cal_pending || cal_pid > 0)
        return 2;
    // a cable straight into RX1: at most -15 dBm (the tool also stops on a too high level)
    if (null_rx == 1 && want_dbm > -15.0 + 0.001)
        return 3;
    if (fabs(lowif_khz) > 0.0005)
        return 4;
    if (access(MASKBIN, X_OK) != 0)
        return 5;
    {
        FILE *hf = fopen("/tmp/skypluto.hold", "w");
        if (hf){
            fputs("null\n", hf);
            fclose(hf);
        }
    }
    if (m_pid > 0)
        measure_finish();
    // TX2 off: its crosstalk would bias the measurement
    {
        char mv[16];
        snprintf(mv, sizeof mv, "-%.2f", ATTEN_MUTE);
        if (phy_write("out_voltage1_hardwaregain", mv) == 0)
            applied_a2 = ATTEN_MUTE;
    }
    null_active = 1;
    null_f = last_f;
    ir_kind = 4;
    wr(R_KDEV, 0);
    unlink("/tmp/pluto_null.txt");
    char a1[32];
    snprintf(a1, sizeof a1, "%lld", last_f);
    pid_t p = fork();
    // iq: also null the image with the gain/skew correction
    if (p == 0){
        execl(MASKBIN, MASKBIN, "--null", a1, null_rx == 1 ? "1" : "2", "A_BALANCED", "/tmp/pluto_null.txt", has_iq ? "iq" : "dc",
              (char *)NULL);
        _exit(127);
    }
    if (p < 0){
        ir_finish();
        ir_rc = 99;
        return 6;
    }
    ir_pid = p;
    ir_t0 = mono();
    ir_secs = 30.0;
    ir_rc = -1;
    snprintf(null_last, sizeof null_last, "nl=run");
    fprintf(stderr, "   -> LO nulling started (TX1 -> RX%d)\n", null_rx);
    fflush(stderr);
    return 0;
}

// =============================================================================
// Transmitter open/closed
// =============================================================================
// Transmitter open (off = 0) / closed (off = 1). Opening mutes and hands the LO power-up, tune and calibration to the
// calibration child (the output is released when it is done); closing sets the attenuation to maximum first, then the LO off.
static void tx_set_state(int off){
    if (off == tx_off)
        return;
    tx_off = off;
    if (!tx_off){
        cal_hold = 1;
        cal_hold_t = mono();
        guard_init = 1;
        cal_pending = 1;
        cal_due = mono();
        cal_failed = 0;
        cal_fail = 0;
        if (phy_find()[0])
            cal_retune = 2;  // the child powers the LO up, tunes it and calibrates in one go
        else {
            tx_lo_power(1);
            cal_retune = 0;
        }
    } else {  // closing: stop a running calibration and measurement, nothing is held any more
        if (m_pid > 0)
            measure_finish();
        lp_fail = 0;
        if (cal_pid > 0){
            int stc;
            kill(cal_pid, SIGKILL);
            waitpid(cal_pid, &stc, 0);
            cal_pid = -1;
        }
        cal_pending = 0;
        cal_retune = 0;
        cal_hold = 0;
        cal_failed = 0;
        cal_fail = 0;
    }
    apply_current();
    if (tx_off)
        tx_lo_power(0);
    // Remember whether the transmitter is open (in /tmp = RAM: gone after a power loss, so a cold start stays CLOSED until the
    // tune); a restart of the daemon alone (update, crash) then takes over the state and leaves the RF on.
    if (!tx_off && last_f > 0){
        FILE *tf = fopen("/tmp/skypluto-tuned", "w");
        if (tf){
            fprintf(tf, "%lld\n", last_f);
            fclose(tf);
        }
    } else
        unlink("/tmp/skypluto-tuned");
    if (!tx_off)
        alc_reset(ALC_SETTLE);
    else
        alc_state = "off";
    fprintf(stderr, "   -> transmitter %s (atten TX1 %.2f dB, TX2 %.2f dB, TX LO %s)\n", tx_off ? "CLOSED" : "OPEN", applied_a,
            applied_a2, lo_pd ? "OFF" : "on");
    fflush(stderr);
}

// =============================================================================
// ALC and mask monitor: measurements in a child process (one at a time, m_pid)
// =============================================================================
// ALC measurement: this program itself with --measure (measure_main below), reading its stdout through a pipe
static void measure_start(void){
    if (m_pid > 0 || last_f <= 0)
        return;
    // An external RX measurement (e.g. the mask capture) is using the RX path: do not disturb it, and
    // re-reference afterwards (that measurement changes RX gain/LO, so a reference taken before it is unusable).
    {
        struct stat hs;
        if (stat("/tmp/skypluto.hold", &hs) == 0 && time(NULL) - hs.st_mtime < 600){
            alc_reset(ALC_SETTLE);
            return;
        }
    }
    int pf[2];
    if (pipe(pf) != 0)
        return;
    char a1[32], a2[16];
    snprintf(a1, sizeof a1, "%lld", last_f);
    snprintf(a2, sizeof a2, "%d", ref_valid ? ref_g : 0);
    pid_t p = fork();
    if (p < 0){
        close(pf[0]);
        close(pf[1]);
        return;
    }
    if (p == 0){
        dup2(pf[1], 1);
        close(pf[0]);
        close(pf[1]);
        execl(SELF, SELF, "--measure", a1, a2, (char *)NULL);
        _exit(127);
    }
    close(pf[1]);
    fcntl(pf[0], F_SETFL, O_NONBLOCK);
    m_pid = p;
    m_fd = pf[0];
    m_len = 0;
    m_started = mono();
    m_kind = 0;
}
// start a mask measurement if the config enables it (enable=1); return 1 if a child was started
static int mask_start(void){
    if (m_pid > 0 || last_f <= 0)
        return 0;
    int en, rx;
    char port[40];
    read_conf(&en, &rx, port, sizeof port);
    twin_apply();  // (config may have changed) keep TX2 in step
    if (!en || access(MASKBIN, X_OK) != 0)
        return 0;
    {
        struct stat hs;
        if (stat("/tmp/skypluto.hold", &hs) == 0 && time(NULL) - hs.st_mtime < 600)
            return 0;
    }
    int pf[2];
    if (pipe(pf) != 0)
        return 0;
    char a1[32], a2[8];
    snprintf(a1, sizeof a1, "%lld", last_f);
    snprintf(a2, sizeof a2, "%d", rx == 2 ? 2 : 1);
    pid_t p = fork();
    if (p < 0){
        close(pf[0]);
        close(pf[1]);
        return 0;
    }
    if (p == 0){
        dup2(pf[1], 1);
        close(pf[0]);
        close(pf[1]);
        // 0.5 s for gain/noise floor, then continuous
        execl(MASKBIN, MASKBIN, a1, a2, port, "0", "0.5", MASK_STREAM_INT, MASK_STREAM_DUR, (pw_en && rx == 2) ? "1" : "0",
              (char *)NULL);
        _exit(127);
    }
    close(pf[1]);
    fcntl(pf[0], F_SETFL, O_NONBLOCK);
    m_pid = p;
    m_fd = pf[0];
    m_len = 0;
    m_started = mono();
    m_kind = 1;
    return 1;
}
// SM.1268-5 mask (0 dB @74, -15 @107.5, -30 @124, -40 @152.5 kHz), d in kHz
static double mask_lvl(double d){
    d = fabs(d);
    if (d <= 74.0)
        return 0.0;
    if (d <= 107.5)
        return -15.0 * (d - 74.0) / 33.5;
    if (d <= 124.0)
        return -15.0 - 15.0 * (d - 107.5) / 16.5;
    if (d <= 152.5)
        return -30.0 - 10.0 * (d - 124.0) / 28.5;
    return -40.0;
}
// 1 character per grid point: index v = round(-dB/1.25) clamped 0..61; 'A'..'Z' 0..25, 'a'..'z' 26..51, '0'..'9' 52..61
static char mk_enc(double db){
    int v = (int)floor(-db / 1.25 + 0.5);
    if (v < 0)
        v = 0;
    if (v > 61)
        v = 61;
    return v < 26 ? 'A' + v : v < 52 ? 'a' + (v - 26) : '0' + (v - 52);
}
static int mk_dec(char c, double *db){
    int v;
    if (c >= 'A' && c <= 'Z')
        v = c - 'A';
    else if (c >= 'a' && c <= 'z')
        v = 26 + c - 'a';
    else if (c >= '0' && c <= '9')
        v = 52 + c - '0';
    else
        return 0;
    *db = -1.25 * v;
    return 1;
}
// Combine the stored measurements into a running max-hold (spectrum), max-hold floor and the margin derived from them
static void mask_combine(void){
    for (int k = 0; k < GRID; k++){
        cmb_sp[k] = -99.0;
        cmb_fl[k] = -99.0;
    }
    cmb_dev = 0.0;
    cmb_n = 0;
    double tnow = mono(), t_hit = -1.0;
    int n_under = 0;
    for (int i = 0; i < mk_n; i++){
        if (tnow - mk[i].t > MASK_WINDOW)
            continue;  // older than 5 minutes: excluded
        cmb_n++;
        if (mk[i].margin < 0.0){
            n_under++;
            if (mk[i].t > t_hit)
                t_hit = mk[i].t;
        }
        for (int k = 0; k < GRID; k++){
            if (mk[i].sp[k] > cmb_sp[k])
                cmb_sp[k] = mk[i].sp[k];
            if (mk[i].fl[k] > cmb_fl[k])
                cmb_fl[k] = mk[i].fl[k];
        }
        if (mk[i].dev > cmb_dev)
            cmb_dev = mk[i].dev;
    }
    double margin = 1e9, sh = 0, fl = 0;
    int n = 0;
    for (int k = 0; k < GRID; k++){
        double off = (k - GRID / 2) * 6.0, ad = fabs(off);
        if (ad < 80.0)
            continue;
        double m = mask_lvl(off) - cmb_sp[k];
        if (m < margin){
            margin = m;
            cmb_wf = off;
        }
        if (ad >= 130.0){
            sh += cmb_sp[k];
            fl += cmb_fl[k];
            n++;
        }
    }
    cmb_hit = (t_hit >= 0.0) ? tnow - t_hit : -1.0;
    cmb_under = cmb_n ? 100.0 * n_under / cmb_n : 0.0;
    cmb_margin = margin;
    cmb_sho = n ? sh / n : 0;
    cmb_flo = n ? fl / n : 0;
    cmb_conc = ((cmb_sho - cmb_flo) >= 6.0);
}
// Mask protection: evaluate every ~1 s (after mask_combine). The 5-minute window is cleared after every change, so the
// margin below is the one SINCE the change.
//  - margin < GUARD_LOW (after at least 20 s of data): lower the limit so that the expected margin becomes GUARD_TARGET
//    (the margin grows ~0.9 dB per dB lower peak). The basis is the actually transmitted peak (dev_hold, last minute) if
//    that is below the limit: a limit above the real peak does nothing.
//  - margin > GUARD_HIGH over at least ~30 s: raise the limit as far as the margin allows (back to GUARD_TARGET), at most
//    25 % per step and up to the chosen maximum, so that after a loud passage the limit is back at its maximum within a few
//    minutes (the limiter catches the peaks; the guard is only the safety net above it).
static void guard_step(void){
    if (!guard_on || !lim_present || !lim_user || tx_off)
        return;
    if (fabs(ceil_khz - ceil_tgt) > 0.01)
        return;  // limit is still ramping to its target
    if (guard_init && cmb_n >= GUARD_INIT_N)
        guard_init = 0;
    // no reliable measurement (while initialising: wait for enough data)
    if (lp_fail >= 2 || !cmb_conc || cmb_n < (guard_init ? GUARD_INIT_N : 80))
        return;
    double now = mono();
    if (now - guard_t < 15.0)
        return;
    double w = cmb_margin, nc = ceil_khz;
    if (w < GUARD_LOW){
        double need = (GUARD_TARGET - w) / 0.9;  // dB peak reduction
        double base = (dev_hold > 5.0 && dev_hold < ceil_khz) ? dev_hold : ceil_khz;
        nc = base * pow(10.0, -need / 20.0);
        if (nc > ceil_khz - 0.5)
            nc = ceil_khz - 0.5;
        if (nc < ceil_khz * 0.75)
            nc = ceil_khz * 0.75;  // at most 25 % per step
        if (nc < GUARD_MIN)
            nc = GUARD_MIN;
    } else if (guard_act && w > GUARD_HIGH && cmb_n >= GUARD_UP_N){
        double room = (w - GUARD_TARGET) / 0.9;  // dB more peak the margin allows
        nc = ceil_khz * pow(10.0, room / 20.0);
        if (nc > ceil_khz * 1.25)
            nc = ceil_khz * 1.25;  // at most 25 % per step
        if (nc < ceil_khz + 0.5)
            nc = ceil_khz + 0.5;
        if (nc > ceil_user)
            nc = ceil_user;
    }
    if (fabs(nc - ceil_khz) < 0.01)
        return;
    fprintf(stderr, "   -> mask protection: limiter ceiling %.1f -> %.1f kHz (margin %+.1f dB, max %.1f kHz)\n", ceil_khz, nc, w,
            ceil_user);
    fflush(stderr);
    // ceil_ramp() applies the change gradually and then clears the window
    ceil_tgt = nc;
    guard_act = (nc < ceil_user - 0.01);
    guard_t = now;
}
// Gradual change of the limiter ceiling (called from the main loop): 0.5 kHz per 100 ms. Afterwards clear the mask window
// (the margin then counts only the resulting state).
static void ceil_ramp(void){
    static double t_r = 0.0;
    double now = mono();
    if (now - t_r < 0.1 || fabs(ceil_khz - ceil_tgt) < 0.01)
        return;
    t_r = now;
    double d = ceil_tgt - ceil_khz;
    ceil_khz += (d > 0.5) ? 0.5 : (d < -0.5) ? -0.5 : d;
    lim_apply();
    if (fabs(ceil_khz - ceil_tgt) < 0.01){
        ceil_khz = ceil_tgt;
        guard_t = mono();
        mk_n = 0;
        mk_i = 0;
        cmb_conc = 0;
        cmb_n = 0;
    }
}
// processes a complete MASK/SPEC/FLOOR block (NUL-terminated)
static void mask_done_blk(const char *mb){
    int conc, g;
    double margin, at, sho, flo, dev;
    if (sscanf(mb, "MASK conclusive=%d margin=%lf at=%lf shoulder=%lf floor=%lf dev=%lf g=%d", &conc, &margin, &at, &sho, &flo,
               &dev, &g) != 7){
        lp_err(mb);
        fprintf(stderr, "   .. mask: %.90s\n", mb);
        fflush(stderr);
        return;
    }
    lp_g = g;
    // A capture with phase jumps (dropped/corrupted samples in the RX capture itself; the transmitter cannot cause this) is
    // not counted
    {
        const char *jp = strstr(mb, "jumps=");
        long jumps = jp ? atol(jp + 6) : 0;
        static long n_bad = 0, n_all = 0;
        n_all++;
        // noise instead of signal (impossible deviation) in several consecutive windows = no loop
        if (jumps >= 1000){
            if (++lp_jrun >= 4){
                lp_fail = 2;
                lp_t = mono();
            }
        } else
            lp_jrun = 0;
        if (jumps > 0){
            n_bad++;
            fprintf(stderr,
                    "   .. mask: capture disturbed (%ld phase jumps, the measurement had margin %+.1f dB @%+.0f kHz)"
                    " -> ignored [%ld of %ld]\n",
                    jumps, margin, at, n_bad, n_all);
            fflush(stderr);
            return;
        }
    }
    lp_ok(lp_g);  // window accepted: the loop carries signal
    const char *sp = strstr(mb, "SPEC "), *fp = strstr(mb, "FLOOR ");
    // Via the twin (RX2/TX2), TX2 counts slightly more favourably than TX1: the skirts (|d| >= 80 kHz) get the measured
    // offset added
    int viatwin = (mask_rx_cfg == 2 && twin_enable);
    double off = viatwin ? TWIN_OFFSET_DB : 0.0;
    margin -= off;
    mk_last_margin = margin;
    mk_last_t = mono();
    // decoded first: a bad block must not touch the ring
    double tsp[GRID], tfl[GRID];
    int okspec = 0;
    if (sp && fp){
        sp += 5;
        fp += 6;
        okspec = 1;
        for (int k = 0; k < GRID; k++){
            double a, b;
            if (!mk_dec(sp[k], &a) || !mk_dec(fp[k], &b)){
                okspec = 0;
                break;
            }
            double ad = fabs((k - GRID / 2) * 6.0);
            // only the skirts are shifted; the peak stays at 0 dB
            if (ad >= 80.0){
                a += off;
                if (a > 0.0)
                    a = 0.0;
            }
            tsp[k] = a;
            tfl[k] = b;
        }
    }
    if (!okspec){  // no usable spectrum: do not count this block
        fprintf(stderr, "   .. mask: no SPEC/FLOOR in the output\n");
        fflush(stderr);
        return;
    }
    int slot = mk_i;
    mk_i = (mk_i + 1) % MASK_KEEP;
    if (mk_n < MASK_KEEP)
        mk_n++;
    mk[slot].t = mk_last_t;
    mk[slot].margin = margin;
    mk[slot].sho = sho + off;
    mk[slot].flo = flo;
    mk[slot].dev = dev;
    mk[slot].conc = conc;
    for (int k = 0; k < GRID; k++){
        mk[slot].sp[k] = tsp[k];
        mk[slot].fl[k] = tfl[k];
    }
    mk_seq++;  // an accepted spectrum (?L: q=, ?M: seq=)
    // the combination over the 5-min window takes a few ms at 4 spectra per second (1200 entries): compute at most once
    // per second
    static double last_cmb = 0.0;
    static int lg = 0;
    int fresh_cmb = 0;
    if (mono() - last_cmb >= 1.0){
        last_cmb = mono();
        mask_combine();
        fresh_cmb = 1;
    }
    {  // log line: every MASK_LOG_EVERY-th spectrum, or always when the margin is small
        if (fresh_cmb && (lg++ % (MASK_LOG_EVERY / 4) == 0 || cmb_margin < 3.0)){
            // coverage of the FFT windows (1.00 = gapless)
            const char *cp = strstr(mb, "cov=");
            double covv = cp ? atof(cp + 4) : 1.0;
            {
                const char *sk = strstr(mb, "skipped=");
                static long sk_prev = 0;
                long skv = sk ? atol(sk + 8) : 0;
                if (skv > sk_prev + 0){
                    fprintf(stderr,
                            "   !! mask measurement: %ld window(s) skipped (processing too slow):"
                            " the 5-minute margin misses those intervals\n",
                            skv - sk_prev);
                    fflush(stderr);
                }
                sk_prev = skv;
            }
            fprintf(stderr,
                    "   .. mask%s: margin %+.1f dB @%+.0f kHz | 5-min max-hold (%d measurements): margin %+.1f,"
                    " shoulder %.1f, floor %.1f, dev %.0f kHz%s  cov=%.2f\n",
                    viatwin ? "[TX2, -1.4 dB]" : "", margin, at, cmb_n, cmb_margin, cmb_sho, cmb_flo, cmb_dev,
                    cmb_conc ? "" : "  [floor-limited]", covv);
            fflush(stderr);
        }
    }

    if (fresh_cmb)
        guard_step();
}
// stop (kill + reap) the running ALC/mask child
static void measure_finish(void){
    int st;
    kill(m_pid, SIGKILL);
    waitpid(m_pid, &st, 0);
    close(m_fd);
    m_pid = -1;
    m_fd = -1;
    // the ALC measurement left RX1 on TX_MONITOR1 with its own gain: restore port, manual mode and the meter's gain
    if (pw_en && (m_kind == 0 || mask_rx_cfg == 1))
        pw_rx1_init();
}
// the ALC child has ended: evaluate its 'OK g= on= off= lvl=' line and trim the attenuation
static void measure_done(void){
    m_buf[m_len] = 0;
    int g;
    double on, off, lvl;
    if (sscanf(m_buf, "OK g=%d on=%lf off=%lf lvl=%lf", &g, &on, &off, &lvl) != 4){
        if (!strncmp(m_buf, "LOW", 3))
            alc_state = "low";  // signal too weak relative to the floor
        m_next = mono() + ALC_PERIOD;
        return;
    }
    last_lvl = lvl;
    if (!ref_valid){
        ref_g = g;
        ref_lvl = lvl;
        ref_valid = 1;
        trim = 0.0;
        alc_state = "hold";
        m_next = mono() + ALC_PERIOD;
        m_big = 0;
        fprintf(stderr, "   -> ALC reference: g=%d lvl=%.2f dB (setpoint %.2f dBm)\n", g, lvl, want_dbm);
        fflush(stderr);
        return;
    }
    double err = lvl - ref_lvl;  // + = too loud
    if (fabs(err) > 6.0){       // improbable: re-reference
        if (++m_big >= 3){
            alc_reset(1.0);
            return;
        }
        m_next = mono() + 5.0;
        return;
    }
    m_big = 0;
    if (fabs(err) <= ALC_DEADBAND){
        alc_state = (fabs(trim) >= ALC_MAX_TRIM - 0.01) ? "limit" : "hold";
        m_next = mono() + ALC_PERIOD;
        return;
    }
    // err > 0 = too loud -> MORE attenuation (trim positive); err < 0 = too soft -> less
    double step = err;
    if (step > 1.0)
        step = 1.0;
    if (step < -1.0)
        step = -1.0;
    step = floor(fabs(step) * 4.0 + 0.5) / 4.0 * (step < 0 ? -1.0 : 1.0);
    if (step == 0.0)
        step = (err > 0) ? 0.25 : -0.25;
    double nt = trim + step;
    if (nt > ALC_MAX_TRIM)
        nt = ALC_MAX_TRIM;
    if (nt < -ALC_MAX_TRIM)
        nt = -ALC_MAX_TRIM;
    if (nom_a + nt < ATTEN_FLOOR)
        nt = ATTEN_FLOOR - nom_a;  // below the floor the trim has no effect: no wind-up
    if (nt > ALC_MAX_TRIM)
        nt = ALC_MAX_TRIM;
    if (nt != trim){
        trim = nt;
        if (!tx_off && !cal_hold)
            apply_atten(nom_a + trim);
        fprintf(stderr, "   -> ALC: error %+.2f dB, trim now %+.2f dB (atten %.2f)\n", err, trim, applied_a);
        fflush(stderr);
        alc_state = (fabs(trim) >= ALC_MAX_TRIM - 0.01) ? "limit" : "adj";
        m_next = mono() + ALC_SETTLE + 1.0;  // follow quickly until within the deadband
    } else {
        alc_state = "limit";
        m_next = mono() + ALC_PERIOD;
    }
}
// ---- side measurements delivered by the mask monitor's output stream ----
// tone measurement (audio linearity): the mask monitor delivers 'TONE f=<Hz> dev=<kHz>' before each MASK block as long as
// /tmp/skypluto.tone is fresh ('?A' touches that file)
static double tone_f = 0.0, tone_dev = 0.0, tone_t = -100.0;
static unsigned long tone_seq = 0;
// stereo alignment (?SA): the mask monitor delivers 'SA f= m= sm= th= pil=' (or 'SA na') per 0.25 s window as long as
// /tmp/skypluto.sa is fresh
#define SA_N 4
static struct {
    double t, f, m, sm, th, pil;
} sa_r[SA_N];
static int sa_i = 0, sa_cnt = 0;
// composite DC (?SD): 'SD dc=<Hz>' per window as long as /tmp/skypluto.sd is fresh; the last (up to) 8 are averaged
#define SD_N 8
static struct {
    double t, dc;
} sd_r[SD_N];
static int sd_i = 0, sd_cnt = 0;
// RDS (?RD): the mask monitor decodes the RDS groups of the own transmission ('RDSG A B C D') while /tmp/skypluto.rds is
// fresh; the decoded fields are kept here
static int rds_pi = -1, rds_pty = 0, rds_tp = 0, rds_ta = 0, rds_ms = 0, rds_rtab = -1;
static char rds_ps[9] = "        ", rds_rt[65] = "", rds_ct[32] = "";
static double rds_t = -100.0, rds_rate_t0 = 0.0;
static unsigned long rds_n = 0, rds_rate_n0 = 0;
static double rds_rate = 0.0;
static char rds_chr(int c){
    return (c >= 32 && c < 127 && c != '"') ? (char)c : (c == '"' ? '\'' : '?');
}
static void rds_group(unsigned A, unsigned B, unsigned C, unsigned D){
    double now = mono();
    rds_t = now;
    rds_n++;
    if (now - rds_rate_t0 >= 10.0){
        if (rds_rate_t0 > 0)
            rds_rate = (rds_n - rds_rate_n0) / (now - rds_rate_t0);
        rds_rate_t0 = now;
        rds_rate_n0 = rds_n;
    }
    rds_pi = (int)A;
    rds_tp = (B >> 10) & 1;
    rds_pty = (B >> 5) & 31;
    unsigned gt = B >> 12, ver = (B >> 11) & 1;
    if (gt == 0){  // 0A/0B: PS, TA, M/S
        int seg = B & 3;
        rds_ta = (B >> 4) & 1;
        rds_ms = (B >> 3) & 1;
        rds_ps[2 * seg] = rds_chr(D >> 8);
        rds_ps[2 * seg + 1] = rds_chr(D & 0xFF);
        rds_ps[8] = 0;
    } else if (gt == 2){  // 2A (64 chars) / 2B (32 chars): RadioText; the A/B flag clears it
        int ab = (B >> 4) & 1, seg = B & 15;
        if (ab != rds_rtab){
            memset(rds_rt, 0, sizeof rds_rt);
            rds_rtab = ab;
        }
        unsigned ch[4] = { C >> 8, C & 0xFF, D >> 8, D & 0xFF };
        int n = ver ? 2 : 4, base = ver ? 2 * seg : 4 * seg;
        for (int i = 0; i < n; i++){
            unsigned c = ver ? ch[2 + i] : ch[i];
            if (base + i < 64){
                if (c == 0x0D){
                    rds_rt[base + i] = 0;
                    break;
                }
                rds_rt[base + i] = rds_chr((int)c);
            }
        }
        // segments not received yet show as spaces, up to the last character received
        for (int i = 0; i < 64; i++)
            if (!rds_rt[i]){
                int more = 0;
                for (int j = i + 1; j < 64; j++)
                    if (rds_rt[j])
                        more = 1;
                if (more)
                    rds_rt[i] = ' ';
                else
                    break;
            }
    } else if (gt == 4 && !ver){  // 4A: clock time (UTC + local offset); MJD -> date as in the RDS standard, annex G
        long mjd = ((long)(B & 3) << 15) | (C >> 1);
        int hh = (int)(((C & 1) << 4) | (D >> 12)), mm = (int)((D >> 6) & 63), off = (int)(D & 31), sg = (D >> 5) & 1;
        long y = (long)((mjd - 15078.2) / 365.25), mo = (long)((mjd - 14956.1 - (long)(y * 365.25)) / 30.6001);
        long dd = mjd - 14956 - (long)(y * 365.25) - (long)(mo * 30.6001), k = (mo == 14 || mo == 15) ? 1 : 0;
        y += k;
        mo = mo - 1 - k * 12;
        snprintf(rds_ct, sizeof rds_ct, "%04ld-%02ld-%02ldT%02d:%02dZ%c%d.%d", 1900 + y, mo, dd, hh, mm, sg ? '-' : '+', off / 2,
                 (off & 1) * 5);
    }
}
// Continuous mask mode: the child delivers a MASK/SPEC/FLOOR block every 0.25 s, with single-line side results
// (PWR, RDSG, SD, SA, TONE) in between; process each complete line/block at the start of m_buf immediately
static void mask_drain(void){
    for (;;){
        m_buf[m_len] = 0;
        if (!strncmp(m_buf, "PWR ", 4)){
            char *e1 = strchr(m_buf, '\n');
            if (!e1)
                break;
            double pp, kk;
            if (sscanf(m_buf, "PWR p=%lf pk=%lf", &pp, &kk) == 2 && pw_en)
                pw_feed(pp, kk);
            int rest1 = m_len - (int)(e1 + 1 - m_buf);
            memmove(m_buf, e1 + 1, (size_t)rest1);
            m_len = rest1;
            continue;
        }
        if (!strncmp(m_buf, "RDSG ", 5)){
            char *e4 = strchr(m_buf, '\n');
            if (!e4)
                break;
            unsigned a1, b1, c1, d1;
            if (sscanf(m_buf, "RDSG %x %x %x %x", &a1, &b1, &c1, &d1) == 4)
                rds_group(a1, b1, c1, d1);
            int rest4 = m_len - (int)(e4 + 1 - m_buf);
            memmove(m_buf, e4 + 1, (size_t)rest4);
            m_len = rest4;
            continue;
        }
        if (!strncmp(m_buf, "SD ", 3)){
            char *e3 = strchr(m_buf, '\n');
            if (!e3)
                break;
            double d1;
            if (sscanf(m_buf, "SD dc=%lf", &d1) == 1){
                sd_r[sd_i].t = mono();
                sd_r[sd_i].dc = d1;
                sd_i = (sd_i + 1) % SD_N;
                if (sd_cnt < SD_N)
                    sd_cnt++;
            }
            int rest3 = m_len - (int)(e3 + 1 - m_buf);
            memmove(m_buf, e3 + 1, (size_t)rest3);
            m_len = rest3;
            continue;
        }
        if (!strncmp(m_buf, "SA ", 3)){
            char *e2 = strchr(m_buf, '\n');
            if (!e2)
                break;
            double f1, m1, s1, t1, p1;
            if (sscanf(m_buf, "SA f=%lf m=%lf sm=%lf th=%lf pil=%lf", &f1, &m1, &s1, &t1, &p1) == 5){
                sa_r[sa_i].t = mono();
                sa_r[sa_i].f = f1;
                sa_r[sa_i].m = m1;
                sa_r[sa_i].sm = s1;
                sa_r[sa_i].th = t1;
                sa_r[sa_i].pil = p1;
                sa_i = (sa_i + 1) % SA_N;
                if (sa_cnt < SA_N)
                    sa_cnt++;
            }
            int rest2 = m_len - (int)(e2 + 1 - m_buf);
            memmove(m_buf, e2 + 1, (size_t)rest2);
            m_len = rest2;
            continue;
        }
        if (!strncmp(m_buf, "TONE ", 5)){
            char *e0 = strchr(m_buf, '\n');
            if (!e0)
                break;  // line not complete yet
            double tf, td;
            if (sscanf(m_buf, "TONE f=%lf dev=%lf", &tf, &td) == 2){
                tone_f = tf;
                tone_dev = td;
                tone_t = mono();
                tone_seq++;
            }
            int rest0 = m_len - (int)(e0 + 1 - m_buf);
            memmove(m_buf, e0 + 1, (size_t)rest0);
            m_len = rest0;
            continue;
        }
        char *f = strstr(m_buf, "FLOOR ");
        char *e = f ? strchr(f, '\n') : NULL;
        if (e){
            char sv = e[1];
            e[1] = 0;
            mask_done_blk(m_buf);
            e[1] = sv;
            int rest = m_len - (int)(e + 1 - m_buf);
            memmove(m_buf, e + 1, (size_t)rest);
            m_len = rest;
            continue;
        }
        if (!strncmp(m_buf, "MASK error", 10)){  // error line without block: log and discard
            char *e2 = strchr(m_buf, '\n');
            if (e2){
                *e2 = 0;
                lp_err(m_buf);
                fprintf(stderr, "   .. mask: %.90s\n", m_buf);
                fflush(stderr);
                int rest = m_len - (int)(e2 + 1 - m_buf);
                memmove(m_buf, e2 + 1, (size_t)rest);
                m_len = rest;
                continue;
            }
        }
        break;
    }
}
// Green LED (led0:green): off = transmitter closed, blinking (2 Hz) = tuning / calibrating (output muted), on = really on the
// air. The kernel's 'tx-active' trigger is switched off at the first call so that the daemon owns the LED.
static void led_poll(double now){
    static int fd = -2, last = -1;
    if (fd == -2){
        int tf = open("/sys/class/leds/led0:green/trigger", O_WRONLY);
        if (tf >= 0){
            if (write(tf, "none", 4) < 0){
                // ignored: the LED is cosmetic
            }
            close(tf);
        }
        fd = open("/sys/class/leds/led0:green/brightness", O_WRONLY);
    }
    if (fd < 0)
        return;
    // the nulling (silent carrier) belongs to the calibration
    int busy = cal_hold || cal_pending || cal_pid > 0 || null_active || null_pending;
    int on;
    if (tx_off)
        on = 0;
    else if (busy)
        on = ((long)(now * 4.0)) & 1;
    else if (cal_failed || applied_a >= ATTEN_MUTE - 0.1)
        on = 0;  // the output stays muted: not on the air
    else
        on = 1;
    if (on != last){
        if (write(fd, on ? "1" : "0", 1) < 0){
            // ignored: the LED is cosmetic
        }
        last = on;
    }
}

// main loop: read the running ALC/mask child's output (non-blocking), handle its end or a hang
static void measure_poll(void){
    if (m_pid <= 0)
        return;
    for (;;){
        ssize_t n = read(m_fd, m_buf + m_len, sizeof m_buf - 1 - m_len);
        if (n > 0){
            m_len += (int)n;
            if (m_kind == 1){
                mask_drain();
                if (m_len >= (int)sizeof m_buf - 1)
                    m_len = 0;  // buffer full without a block: discard
            } else if (m_len >= (int)sizeof m_buf - 1)
                break;
            continue;
        }
        if (n == 0){  // EOF: done
            int kind = m_kind;
            if (kind == 1)
                mask_drain();
            measure_finish();
            // after a mask process (25 s continuous) the ALC quickly gets its turn; the next mask process then starts immediately
            if (kind == 1){
                mask_next = mono() + MASK_PERIOD;
                if (m_next < mono() + 1.0)
                    m_next = mono() + 1.0;
            } else
                measure_done();
            return;
        }
        if (errno == EAGAIN)
            break;
        measure_finish();
        m_next = mono() + ALC_PERIOD;
        return;
    }
    if (mono() - m_started > (m_kind == 1 ? 70.0 : 15.0)){  // hung: give up
        int kind = m_kind;
        measure_finish();
        if (kind == 1)
            mask_next = mono() + MASK_PERIOD;
        else
            m_next = mono() + ALC_PERIOD;
    }
}

// ---- child process (skypluto-ctl --measure): TX_MONITOR measurement for the ALC ----------------------------------
// Prints one line on stdout: 'OK g= on= off= lvl=', 'LOW ...' or 'ERR capture'.
// mean power (counts^2) of an 8192-sample I/Q capture on RX1; -1 = failed
static double cap_power(void){
    FILE *p = popen("iio_readdev -s 8192 cf-ad9361-lpc voltage0 voltage1 2>/dev/null", "r");
    if (!p)
        return -1.0;
    static int16_t b[16384];
    size_t n = fread(b, sizeof(int16_t), 16384, p);
    pclose(p);
    if (n < 16384)
        return -1.0;
    double s = 0.0;
    for (int i = 0; i < 8192; i++)
        s += (double)b[2 * i] * b[2 * i] + (double)b[2 * i + 1] * b[2 * i + 1];
    return s / 8192.0;
}
static void set_rxlo(long long hz){
    char c[128];
    snprintf(c, sizeof c, "iio_attr -o -c ad9361-phy altvoltage0 frequency %lld >/dev/null 2>&1", hz);
    system(c);
    usleep(40000);
}
static void set_rxgain(int g){
    char c[128];
    snprintf(c, sizeof c, "iio_attr -i -c ad9361-phy voltage0 hardwaregain %d >/dev/null 2>&1", g);
    system(c);
}
static int measure_main(long long txlo, int gain){
    struct sched_param sp;
    sp.sched_priority = 0;
    sched_setscheduler(0, SCHED_OTHER, &sp);
    system("iio_attr -i -c ad9361-phy voltage0 rf_port_select TX_MONITOR1 >/dev/null 2>&1");
    system("iio_attr -i -c ad9361-phy voltage0 gain_control_mode manual >/dev/null 2>&1");
    int g = gain ? gain : 65;
    double on = -1.0;
    for (int it = 0; it < 3; it++){
        set_rxgain(g);
        // the RX LO has a 70 MHz lower limit
        set_rxlo((txlo - 300000LL >= 70500000LL) ? txlo - 300000LL : txlo + 300000LL);
        on = cap_power();
        if (on < 0){
            break;
        }
        if (!gain){
            if (on > 1.0e6 && g > 25){  // close to ADC clipping
                g -= 20;
                continue;
            }
            if (on < 1500.0 && g < 70){  // too weak relative to the ADC resolution
                g += 8;
                continue;
            }
        }
        break;
    }
    double f1 = -1.0, f2 = -1.0;
    if (on >= 0){
        // carrier outside the RX filter (below it when +30 MHz would pass 6 GHz)
        set_rxlo((txlo + 30000000LL <= 5950000000LL) ? txlo + 30000000LL : txlo - 30000000LL);
        f1 = cap_power();
        set_rxlo((txlo - 30000000LL >= 75000000LL) ? txlo - 30000000LL
                                                   : (txlo + 45000000LL <= 5950000000LL ? txlo + 45000000LL : txlo + 30000000LL));
        f2 = cap_power();
    }
    system("iio_attr -i -c ad9361-phy voltage0 rf_port_select A_BALANCED >/dev/null 2>&1");
    if (on < 0 || f1 < 0 || f2 < 0){
        printf("ERR capture\n");
        return 1;
    }
    double fl = 0.5 * (f1 + f2), sig = on - fl;
    if (sig < 1.5 * fl || sig <= 1.0){
        printf("LOW g=%d on=%.1f off=%.1f\n", g, on, fl);
        return 0;
    }
    printf("OK g=%d on=%.1f off=%.1f lvl=%.2f\n", g, on, fl, 10.0 * log10(sig));
    return 0;
}

// new output level setpoint (P): nominal attenuation, ALC trim reset
static void set_level(double dbm){
    if (dbm > P_MAX_DBM)
        dbm = P_MAX_DBM;
    want_dbm = dbm;
    nom_a = quant(DBM_AT_0DB - dbm);
    trim = 0.0;
    if (!tx_off && !cal_hold)
        apply_atten(nom_a);
    alc_reset(ALC_SETTLE);
    fprintf(stderr, "   -> level %.2f dBm  (atten %.2f dB)\n", want_dbm, nom_a);
    fflush(stderr);
}

// =============================================================================
// DAB+ (bitstream B1D0001E and later): the exciter takes OFDM from skypluto-dab instead of the FM modulator
// =============================================================================
// M DAB starts skypluto-dab and keeps it running; M FM stops it (the program puts the exciter back in FM when it ends). In
// DAB mode the TX bandwidth is at least 3 MHz (the ensemble is 1.536 MHz wide), and the mask monitor and the ALC pause: both
// measure an FM carrier. What goes on the air is one multiplex layout, kept here (DAB_MUX, dab/src/mux_conf.h): up to 8
// services, at most one encoded on the Pluto from the I2S input (or a test tone), the others DAB+ streams from ODR-AudioEnc
// over ZeroMQ. The web interface edits the whole layout; the encoder's commands (DBR, DSV, DSI) change the service encoded
// here, DEN the ensemble label. The running program re-reads the file: labels at once, everything else through an announced
// multiplex reconfiguration.
// The DAB/DRM programs come with the release in the ramdisk (/usr/share/skypluto, in RAM, always the version of the release;
// too large to install next to the daemon in the 896 kB flash partition) and run from there; a copy in /mnt/jffs2 is the
// fallback for a ramdisk without them.
#define PROG_RAM   "/usr/share/skypluto/"
static const char *prog_path(const char *ram, const char *jffs2){
    return access(ram, X_OK) == 0 ? ram : jffs2;
}
#define DAB_BIN    prog_path(PROG_RAM "skypluto-dab", "/mnt/jffs2/skypluto-dab")
#define DAB_MUX   "/mnt/jffs2/dab-mux.conf"
#define DAB_EXT    "/mnt/jffs2/dab-ext.conf"  // older form of one outside service: taken into the layout once, then renamed
#define DAB_DLS    "/tmp/dab_dls.txt"
#define DAB_SLS    "/mnt/jffs2/sls"  // the slideshow of the service encoded here
#define DAB_STATUS "/tmp/dab_status"
#define DAB_LOG    "/tmp/dab.log"
#define DAB_TB_KHZ 3000
// dab_tone: test tone in Hz for the service encoded here (0 = its own source)
static int has_dab = 0, dab_restarts = 0, dab_tone = 0;
// DRM+ (bitstream B1D00027 and later): the same program slot runs skypluto-drm instead of skypluto-dab (dab_drm), 70..6000 MHz
#define DRM_BIN    prog_path(PROG_RAM "skypluto-drm", "/mnt/jffs2/skypluto-drm")
static int has_drm = 0, dab_drm = 0, dab_run_drm = 0;   // dab_drm: 0 = DAB, 1 = DRM+, 2 = DRM30 (the program slot runs the other program)
// DRM30 (robustness modes A..D): its own program and settings (mode, spectrum occupancy, MSC constellation 16|64, protection, SDC 4|16, long interleaving)
#define DRM30_BIN  prog_path(PROG_RAM "skypluto-drm30", "/mnt/jffs2/skypluto-drm30")
#define DRM30_CONF "/mnt/jffs2/drm30.conf"
static int d3_mode = 1, d3_occ = 3, d3_q = 64, d3_p = 2, d3_s = 4, d3_l = 0;   // mode 0..3 = A..D
// does the combination exist: A and B have all six occupancies, C and D only 3 (10 kHz) and 5 (20 kHz); 16-QAM has two protection levels, 64-QAM four
static int d3_valid(int mode, int occ, int q, int p, int sq){
    if (mode < 0 || mode > 3 || occ < 0 || occ > 5 || (mode >= 2 && occ != 3 && occ != 5)) return 0;
    if (q != 16 && q != 64) return 0;
    if (p < 0 || p > (q == 16 ? 1 : 3)) return 0;
    return sq == 4 || sq == 16;
}
static void d3_conf_load(void){
    FILE *f = fopen(DRM30_CONF, "r");
    if (!f)
        return;
    int m, o, q, p, sq, l;
    if (fscanf(f, "%d %d %d %d %d %d", &m, &o, &q, &p, &sq, &l) == 6 && d3_valid(m, o, q, p, sq) && (l == 0 || l == 1)){
        d3_mode = m; d3_occ = o; d3_q = q; d3_p = p; d3_s = sq; d3_l = l;
    }
    fclose(f);
}
static int d3_conf_save(void){
    FILE *f = fopen(DRM30_CONF ".new", "w");
    if (!f)
        return -1;
    fprintf(f, "%d %d %d %d %d %d\n", d3_mode, d3_occ, d3_q, d3_p, d3_s, d3_l);
    if (fclose(f) != 0)
        return -1;
    return rename(DRM30_CONF ".new", DRM30_CONF);
}
// DRM+ settings (stored): MSC constellation (4 or 16), protection level 0..3, audio channels (1 or 2), language 0..15
#define DRM_CONF   "/mnt/jffs2/drm.conf"
static int drm_q = 4, drm_p = 3, drm_ch = 2, drm_lang = 4;
static void drm_conf_load(void){
    FILE *f = fopen(DRM_CONF, "r");
    if (!f)
        return;
    int q, p, c, l;
    if (fscanf(f, "%d %d %d %d", &q, &p, &c, &l) == 4 && (q == 4 || q == 16) && p >= 0 && p <= 3 && (c == 1 || c == 2) && l >= 0 &&
        l <= 15){
        drm_q = q;
        drm_p = p;
        drm_ch = c;
        drm_lang = l;
    }
    fclose(f);
}
static int drm_conf_save(void){
    FILE *f = fopen(DRM_CONF ".new", "w");
    if (!f)
        return -1;
    fprintf(f, "%d %d %d %d\n", drm_q, drm_p, drm_ch, drm_lang);
    if (fclose(f) != 0)
        return -1;
    return rename(DRM_CONF ".new", DRM_CONF);
}
// EDI input for DAB (skypluto-dab -I): an external multiplexer supplies the whole ensemble; "" = off (the layout above is used).
// "tcp://host:port" connects to the multiplexer, "tcp://:port" or a bare port waits for it.
#define DAB_EDI_CONF "/mnt/jffs2/dab-edi.conf"
static char dab_edi[96] = "";
static void dab_edi_load(void){
    FILE *f = fopen(DAB_EDI_CONF, "r");
    if (!f)
        return;
    char b[96] = "";
    if (fgets(b, sizeof b, f)){
        b[strcspn(b, "\r\n")] = 0;
        snprintf(dab_edi, sizeof dab_edi, "%s", b);
    }
    fclose(f);
}
static int dab_edi_save(void){
    FILE *f = fopen(DAB_EDI_CONF ".new", "w");
    if (!f)
        return -1;
    fprintf(f, "%s\n", dab_edi);
    if (fclose(f) != 0)
        return -1;
    return rename(DAB_EDI_CONF ".new", DAB_EDI_CONF);
}
// only what an address needs; the program is started without a shell, but the file is read back
static int dab_edi_valid(const char *a){
    if (!*a || strlen(a) > 80)
        return 0;
    for (const char *c = a; *c; c++)
        if (!((*c >= '0' && *c <= '9') || (*c >= 'a' && *c <= 'z') || (*c >= 'A' && *c <= 'Z') || strchr(".:/-_", *c)))
            return 0;
    return 1;
}
// HE-AAC add-on for DRM30 (skypluto-heaac, a separate program: AAC + SBR instead of the built-in AAC-LC). Looked for in the ramdisk (comes
// with the release), in /mnt/jffs2, then on the SD card (FAT partition, copied to RAM); D3H 0 switches it off. Without it, or when it fails,
// the built-in encoder is used.
#define D3H_CONF   "/mnt/jffs2/drm30-he.conf"
#define HE_SHARE   PROG_RAM "skypluto-heaac"
#define HE_JFFS2   "/mnt/jffs2/skypluto-heaac"
#define HE_RAM     "/tmp/skypluto-heaac"
static int d3_he = 1;
static void d3h_load(void){
    FILE *f = fopen(D3H_CONF, "r");
    if (!f)
        return;
    int v;
    if (fscanf(f, "%d", &v) == 1 && (v == 0 || v == 1))
        d3_he = v;
    fclose(f);
}
static int d3h_save(void){
    FILE *f = fopen(D3H_CONF ".new", "w");
    if (!f)
        return -1;
    fprintf(f, "%d\n", d3_he);
    if (fclose(f) != 0)
        return -1;
    return rename(D3H_CONF ".new", D3H_CONF);
}
// the path of the add-on to use, or NULL
static const char *he_addon(void){
    if (!d3_he)
        return NULL;
    if (access(HE_SHARE, X_OK) == 0)
        return HE_SHARE;
    if (access(HE_JFFS2, X_OK) == 0)
        return HE_JFFS2;
    if (access(HE_RAM, X_OK) != 0){
        // the SD card's FAT partition for a moment (it is the boot medium and not in use afterwards)
        if (system("mkdir -p /tmp/sdhe && mount -t vfat -o ro /dev/mmcblk0p1 /tmp/sdhe 2>/dev/null && { [ -f /tmp/sdhe/skypluto-heaac ] && "
                   "cp /tmp/sdhe/skypluto-heaac " HE_RAM ".new && chmod +x " HE_RAM ".new && mv " HE_RAM ".new " HE_RAM "; umount /tmp/sdhe; } 2>/dev/null") != 0){
            /* no card or no add-on on it */
        }
    }
    return access(HE_RAM, X_OK) == 0 ? HE_RAM : NULL;
}
static mux_conf dmux;  // the layout (as in DAB_MUX)
static pid_t dab_pid = -1;
static double dab_next = 0.0;  // earliest (re)start of the program

// the layout at start: the file, or a default (one I2S service) plus an outside service from the older dab-ext.conf
static void dab_mux_load(void){
    char err[160];
    if (mux_read(DAB_MUX, &dmux, err, sizeof err) == 0)
        return;
    if (access(DAB_MUX, F_OK) == 0){
        fprintf(stderr, "   !! %s: %s - default layout\n", DAB_MUX, err);
        fflush(stderr);
    }
    mux_default(&dmux);
    FILE *f = fopen(DAB_EXT, "r");
    if (f){
        mux_service *s = &dmux.s[1];
        char ln[160];
        s->src = MUX_SRC_ZMQ;
        s->port = 2491;
        s->kbps = 128;
        s->prot = 3;
        s->sls = 1;
        s->sid = 0x8F02;
        snprintf(s->label, sizeof s->label, "Extern");
        while (fgets(ln, sizeof ln, f)){
            ln[strcspn(ln, "\r\n")] = 0;
            if (!strncmp(ln, "port=", 5))
                s->port = atoi(ln + 5);
            else if (!strncmp(ln, "br=", 3))
                s->kbps = atoi(ln + 3);
            else if (!strncmp(ln, "sid=", 4))
                s->sid = (unsigned)strtoul(ln + 4, NULL, 16) & 0xFFFF;
            else if (!strncmp(ln, "sls=", 4))
                s->sls = atoi(ln + 4) ? 1 : 0;
            else if (!strncmp(ln, "label=", 6))
                snprintf(s->label, sizeof s->label, "%.16s", ln + 6);
        }
        fclose(f);
        dmux.n = 2;
        rename(DAB_EXT, DAB_EXT ".taken");
    }
    if (mux_write(DAB_MUX, &dmux) == 0){
        fprintf(stderr, "   -> multiplex layout created: %s\n", DAB_MUX);
        fflush(stderr);
    }
}
// the layout changed (encoder command or web interface): written whole; the program takes it up within a super frame
static int dab_mux_store(const mux_conf *c){
    if (mux_write(DAB_MUX, c))
        return -1;
    dmux = *c;
    if (dab_mode){
        fprintf(stderr, "   -> multiplex layout to the program (%d services, %d CU)\n", dmux.n, mux_cu_total(&dmux));
        fflush(stderr);
    }
    return 0;
}

// A ZeroMQ service's bitrate is the sender's (ODR-AudioEnc -b): the program reports what arrives (z<n>=.../<kbit/s>) and a
// different bitrate is taken into the layout, which the program then puts on the air through the announced reconfiguration.
// EEP-B needs a multiple of 32: otherwise the same level of EEP-A. When it no longer fits the 864 CU it stays and is reported.
static void dab_follow_streams(double now){
    static double next = 0.0;
    static int refused_port = 0, refused_kbps = 0;
    if (!dab_mode || dab_pid <= 0 || now < next)
        return;
    next = now + 2.0;
    char sl[700] = "";
    FILE *sf = fopen(DAB_STATUS, "r");
    if (!sf)
        return;
    if (!fgets(sl, sizeof sl, sf))
        sl[0] = 0;
    fclose(sf);
    if (strstr(sl, " chg="))
        return;  // a reconfiguration is under way: wait for it
    for (char *t = strstr(sl, " z"); t; t = strstr(t + 2, " z")){
        int idx = atoi(t + 2), port = 0;
        char *colon = strchr(t, ':'), *end = strchr(t + 1, ' ');
        if (idx < 1 || idx > dmux.n || !colon || (end && colon > end))
            continue;
        char *eq = strchr(t, '=');
        if (!eq || eq > colon)
            continue;  // not a 'z<n>=<port>:...' field
        port = atoi(eq + 1);
        char *slash = NULL;
        for (char *p = colon; *p && (!end || p < end); p++)
            if (*p == '/')
                slash = p;
        int kin = slash ? atoi(slash + 1) : 0;
        mux_service *s = &dmux.s[idx - 1];
        if (s->src != MUX_SRC_ZMQ || s->port != port || kin <= 0 || kin == s->kbps)
            continue;
        mux_conf c = dmux;
        mux_service *n = &c.s[idx - 1];
        char err[160], txt[4096];
        n->kbps = kin;
        if (n->prot > 4 && kin % 32)
            n->prot -= 4;
        if (mux_format(&c, txt, sizeof txt) < 0 || mux_parse(txt, &c, err, sizeof err)){
            if (refused_port != port || refused_kbps != kin){
                fprintf(stderr, "   !! port %d now sends %d kbit/s: does not fit (%s)\n", port, kin, err);
                fflush(stderr);
                refused_port = port;
                refused_kbps = kin;
            }
            continue;
        }
        fprintf(stderr, "   -> port %d now sends %d kbit/s (was %d): taken into the layout\n", port, kin, s->kbps);
        fflush(stderr);
        refused_port = refused_kbps = 0;
        dab_mux_store(&c);
        return;  // one change at a time
    }
}

// the TX bandwidth for this session only (not stored): recalibrates like TB when the transmitter is open
static void tb_set_now(int khz){
    if (khz == tx_bw_khz)
        return;
    tx_bw_khz = khz;
    txbw_apply();
    fprintf(stderr, "   -> TX bandwidth %d kHz%s\n", khz, !tx_off ? ", recalibrating" : "");
    fflush(stderr);
    if (!tx_off && last_f > 0 && !cal_pending && cal_pid <= 0){
        if (!cal_hold)
            cal_hold_t = mono();
        cal_hold = 1;
        cal_pending = 1;
        cal_due = mono();
        cal_failed = 0;
        cal_fail = 0;
        cal_force = 1;
    }
}
// ---- DAB slideshow of the service encoded here ----------------------------------------------------------------
// Images 1..8 in DAB_SLS (<n>.jpg or <n>.png), sent in turn by skypluto-dab -P. The web interface scales and compresses
// before uploading (320 x 240 JPEG); here only the type, the size and the room in the jffs2 are checked: at most SLS_ONE per
// slide and SLS_ALL together, and SLS_KEEP must stay free for the settings files.
#define SLS_ONE  (48 * 1024)
#define SLS_ALL  (200 * 1024)
#define SLS_KEEP (96 * 1024)
// size of slide n (0 = none); *ext (optional) gets its file type
static long sls_size(int n, const char **ext){
    static const char *const ex[2] = { "jpg", "png" };
    for (int k = 0; k < 2; k++){
        char fn[64];
        struct stat st;
        snprintf(fn, sizeof fn, "%s/%d.%s", DAB_SLS, n, ex[k]);
        if (!stat(fn, &st)){
            if (ext)
                *ext = ex[k];
            return (long)st.st_size;
        }
    }
    return 0;
}
static long fs_free(const char *path){
    struct statvfs v;
    return statvfs(path, &v) ? -1 : (long)v.f_bavail * (long)v.f_frsize;
}
static int sls_interval(void){
    int v = 20;
    FILE *f = fopen(DAB_SLS "/sls.conf", "r");
    if (f){
        char l[64];
        while (fgets(l, sizeof l, f))
            if (!strncmp(l, "int=", 4))
                v = atoi(l + 4);
        fclose(f);
    }
    return v;
}
// GET /api/sls -> {"size":[8 sizes, 0 = empty],"type":["jpg",...],"int":<s>,"free":<bytes jffs2>,
//                  "all":<bytes allowed together>,"one":<per slide>}
static int sls_json(char *o, int cap){
    int n = snprintf(o, (size_t)cap, "{\"size\":[");
    for (int i = 1; i <= 8; i++)
        n += snprintf(o + n, (size_t)(cap - n), "%s%ld", i > 1 ? "," : "", sls_size(i, NULL));
    n += snprintf(o + n, (size_t)(cap - n), "],\"type\":[");
    for (int i = 1; i <= 8; i++){
        const char *e = "";
        sls_size(i, &e);
        n += snprintf(o + n, (size_t)(cap - n), "%s\"%s\"", i > 1 ? "," : "", e);
    }
    n += snprintf(o + n, (size_t)(cap - n), "],\"int\":%d,\"free\":%ld,\"all\":%d,\"one\":%d}", sls_interval(),
                  fs_free("/mnt/jffs2"), SLS_ALL, SLS_ONE);
    return n;
}
static void sls_bump(void);
// store slide n (1..8) from an upload; returns NULL or the reason it was refused
static const char *sls_store(int n, const uint8_t *d, int len){
    if (n < 1 || n > 8)
        return "slide 1..8";
    int png = len > 8 && !memcmp(d, "\x89PNG\r\n\x1a\n", 8), jpg = len > 3 && d[0] == 0xFF && d[1] == 0xD8 && d[2] == 0xFF;
    if (!png && !jpg)
        return "not a JPEG or PNG image";
    if (len > SLS_ONE)
        return "larger than 48 kB";
    long others = 0;
    for (int i = 1; i <= 8; i++)
        if (i != n)
            others += sls_size(i, NULL);
    if (others + len > SLS_ALL)
        return "the slides together would exceed 200 kB";
    long fr = fs_free("/mnt/jffs2");
    if (fr >= 0 && fr + sls_size(n, NULL) - len < SLS_KEEP)
        return "not enough room in the Pluto's flash";
    mkdir(DAB_SLS, 0755);
    char tmp[64], fn[64], old[64];
    snprintf(tmp, sizeof tmp, "%s/.new", DAB_SLS);
    snprintf(fn, sizeof fn, "%s/%d.%s", DAB_SLS, n, png ? "png" : "jpg");
    snprintf(old, sizeof old, "%s/%d.%s", DAB_SLS, n, png ? "jpg" : "png");
    FILE *f = fopen(tmp, "wb");
    if (!f)
        return "could not be written";
    int ok = fwrite(d, 1, (size_t)len, f) == (size_t)len;
    ok &= fclose(f) == 0;
    if (!ok || rename(tmp, fn)){
        unlink(tmp);
        return "could not be written";
    }
    unlink(old);  // the same slide in the other format
    sls_bump();
    return NULL;
}
static void sls_delete(int n){
    char fn[64];
    int had = sls_size(n, NULL) > 0;
    snprintf(fn, sizeof fn, "%s/%d.jpg", DAB_SLS, n);
    unlink(fn);
    snprintf(fn, sizeof fn, "%s/%d.png", DAB_SLS, n);
    unlink(fn);
    if (had)
        sls_bump();
}
// Generation counter and store id (DAB_SLS/sls.meta), for the encoder that keeps a copy of the slides: the generation goes up
// with every store or delete (web interface or serial line); the id is chosen afresh whenever the store starts empty (a new
// installation or a lost jffs2), so the encoder knows to put its copies back.
static unsigned sls_gen = 0, sls_id = 0;
static int sls_meta_loaded = 0;
static void sls_meta_save(void){
    mkdir(DAB_SLS, 0755);
    FILE *f = fopen(DAB_SLS "/sls.meta.new", "w");
    if (!f)
        return;
    fprintf(f, "gen=%u\nid=%08X\n", sls_gen, sls_id);
    if (fclose(f) == 0)
        rename(DAB_SLS "/sls.meta.new", DAB_SLS "/sls.meta");
}
static void sls_meta_load(void){
    if (sls_meta_loaded)
        return;
    sls_meta_loaded = 1;
    FILE *f = fopen(DAB_SLS "/sls.meta", "r");
    if (f){
        char l[64];
        while (fgets(l, sizeof l, f)){
            if (!strncmp(l, "gen=", 4))
                sls_gen = (unsigned)strtoul(l + 4, NULL, 10);
            else if (!strncmp(l, "id=", 3))
                sls_id = (unsigned)strtoul(l + 3, NULL, 16);
        }
        fclose(f);
    }
    if (!sls_id){  // no meta file: a new store
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        sls_id = ((unsigned)getpid() * 2654435761u) ^ (unsigned)ts.tv_nsec ^ ((unsigned)ts.tv_sec << 16);
        if (!sls_id)
            sls_id = 1;
        sls_meta_save();
    }
}
static void sls_bump(void){
    sls_meta_load();
    sls_gen++;
    sls_meta_save();
}
// CRC-32 (IEEE 802.3, as zlib's crc32) of a buffer, continued from c (start with 0)
static unsigned crc32_buf(unsigned c, const uint8_t *d, size_t n){
    static unsigned tab[256];
    if (!tab[1])
        for (unsigned i = 0; i < 256; i++){
            unsigned v = i;
            for (int k = 0; k < 8; k++)
                v = (v & 1) ? 0xEDB88320u ^ (v >> 1) : v >> 1;
            tab[i] = v;
        }
    c = ~c;
    while (n--)
        c = tab[(c ^ *d++) & 0xFF] ^ (c >> 8);
    return ~c;
}
// CRC-32 of slide n, 0 when the slot is empty. Kept per slot and computed again only when the file changed (size or
// modification time): reading all slides at every ?SLS blocked the main loop for tens of ms, longer than the 16-byte receive
// FIFO of the UART lasts, and characters of the encoder's lines were lost.
static unsigned sls_crc(int n){
    static unsigned c_crc[9];
    static long c_size[9];
    static struct timespec c_mt[9];
    const char *e = NULL;
    long sz = sls_size(n, &e);
    if (sz <= 0 || n < 1 || n > 8)
        return 0;
    char fn[64];
    snprintf(fn, sizeof fn, "%s/%d.%s", DAB_SLS, n, e);
    struct stat st;
    if (stat(fn, &st) == 0 && st.st_size == c_size[n] && st.st_mtim.tv_sec == c_mt[n].tv_sec &&
        st.st_mtim.tv_nsec == c_mt[n].tv_nsec && c_crc[n])
        return c_crc[n];
    FILE *f = fopen(fn, "rb");
    if (!f)
        return 0;
    uint8_t b[4096];
    unsigned c = 0;
    size_t m;
    while ((m = fread(b, 1, sizeof b, f)) > 0)
        c = crc32_buf(c, b, m);
    fclose(f);
    if (stat(fn, &st) == 0){
        c_size[n] = (long)st.st_size;
        c_mt[n] = st.st_mtim;
        c_crc[n] = c;
    }
    return c;
}
static const char *sls_set_interval(int s){
    if (s < 5 || s > 3600)
        return "interval 5..3600 s";
    mkdir(DAB_SLS, 0755);
    FILE *f = fopen(DAB_SLS "/sls.conf.new", "w");
    if (!f)
        return "could not be written";
    fprintf(f, "int=%d\n", s);
    if (fclose(f) != 0)
        return "could not be written";
    return rename(DAB_SLS "/sls.conf.new", DAB_SLS "/sls.conf") ? "could not be written" : NULL;
}

// ---- EPG (SPI, basic profile) of the ensemble: planner and generation (dab/src/epg_plan.h) ----
// The planner (EPG_CONF) holds programme rules per service; from them the SPI objects of today and tomorrow (local days:
// UTC + the layout's LTO, dmux.lto half hours) are built into EPG_DIR (RAM) with an index, which skypluto-dab (-E) sends as a
// MOT carousel in the PAD of the service encoded here. Generated again after every edit, at local midnight, when the layout
// or the clock changes, and at start; every generation has a new version, so receivers fetch it anew. Only with a valid clock
// (2025 or later, set by the encoder with TM), as for FIG 0/10. There is no time zone database: the local time follows the
// offset the encoder sends (TM <utc> <offset>), also across a change of daylight saving time.
#define EPG_CONF "/mnt/jffs2/epg.conf"
#define EPG_DIR  "/tmp/epg"
static epg_plan eplan;                // the planner as stored
static int epg_dirty = 1, epg_nobj = 0;
static unsigned epg_version = 0;
static long long epg_day_done = -1;   // local day of the last generation
static int epg_clock_done = -1;
static mux_conf epg_mux_done;         // the layout of the last generation
static char epg_msg[200] = "not generated yet";
static void epg_load(void){
    char err[160];
    if (epg_read(EPG_CONF, &eplan, err, sizeof err)){
        if (access(EPG_CONF, F_OK) == 0){
            fprintf(stderr, "   !! %s: %s - empty planner\n", EPG_CONF, err);
            fflush(stderr);
        }
        memset(&eplan, 0, sizeof eplan);
        eplan.on = 1;
    }
    epg_version = (unsigned)time(NULL) / 60; // a restart continues with a version the receivers have not seen
    epg_dirty = 1;
}
// main loop (about once a second): generate when something it depends on changed
static void epg_poll(double now_mono){
    static double next = 0.0;
    if (now_mono < next && !epg_dirty)
        return;
    next = now_mono + 1.0;
    const long long now = (long long)time(NULL);
    const int clock_ok = now >= EPG_CLOCK_VALID;
    const long long day = clock_ok ? (now + (long long)dmux.lto * 1800) / 86400 : -1; // the local day (the clock is >= 2025)
    if (!epg_dirty && clock_ok == epg_clock_done && day == epg_day_done && !memcmp(&dmux, &epg_mux_done, sizeof dmux))
        return;
    epg_dirty = 0;
    epg_clock_done = clock_ok;
    epg_day_done = day;
    epg_mux_done = dmux;
    epg_version = (epg_version + 1) & 0xFFFF;
    epg_nobj = epg_generate(&eplan, &dmux, now, epg_version, EPG_DIR, epg_msg, sizeof epg_msg);
    fprintf(stderr, "   -> EPG %s\n", epg_msg);
    fflush(stderr);
}

// ---- the DAB program (skypluto-dab) as a child process ----
static void dab_start(void){
    char tone[12];
    snprintf(tone, sizeof tone, "%d", dab_tone);
    // the program reads the DLS from this file (empty = none)
    {
        FILE *df = fopen(DAB_DLS, "a");
        if (df)
            fclose(df);
    }
    if (access(DAB_MUX, R_OK) != 0)
        mux_write(DAB_MUX, &dmux);
    unlink(DAB_STATUS);
    pid_t p = fork();
    if (p == 0){
        // the daemon ends: the program ends too and leaves the exciter in FM
        prctl(PR_SET_PDEATHSIG, SIGTERM);
        // not the daemon's real-time class
        struct sched_param sp;
        sp.sched_priority = 0;
        sched_setscheduler(0, SCHED_OTHER, &sp);
        int lf = open(DAB_LOG, O_WRONLY | O_CREAT | O_TRUNC, 0644);
        if (lf >= 0){
            dup2(lf, 2);
            close(lf);
        }
        if (dab_drm){
            // the service encoded here: its label and identifier (24 bit, 0xE0 in front)
            const int li = mux_local(&dmux);
            char sid[12], bw[12], aq[8], ap[8], al[8], at[8];
            snprintf(sid, sizeof sid, "%06X", 0xE00000u | (li >= 0 ? dmux.s[li].sid & 0xFFFFu : 0x8F01u));
            snprintf(bw, sizeof bw, "%d", 15000);
            snprintf(aq, sizeof aq, "%d", drm_q);
            snprintf(ap, sizeof ap, "%d", drm_p);
            snprintf(al, sizeof al, "%d", drm_lang);
            snprintf(at, sizeof at, "%d", li >= 0 ? dmux.s[li].pty : 0);  // the programme type of the layout (DPT)
            char *av[40];
            int n = 0;
            char d3m[4], d3o[4], d3q[4], d3p[4], d3s[4];
            const char *he_path = dab_drm == 2 ? he_addon() : NULL;
            if (dab_drm == 2){   // DRM30: the options of its own program in front
                snprintf(d3m, sizeof d3m, "%c", 'A' + d3_mode);
                snprintf(d3o, sizeof d3o, "%d", d3_occ);
                snprintf(d3q, sizeof d3q, "%d", d3_q);
                snprintf(d3p, sizeof d3p, "%d", d3_p);
                snprintf(d3s, sizeof d3s, "%d", d3_s);
                aq[0] = ap[0] = 0;
                snprintf(aq, sizeof aq, "%s", d3q);
                snprintf(ap, sizeof ap, "%s", d3p);
            }
            av[n++] = dab_drm == 2 ? DRM30_BIN : DRM_BIN;
            av[n++] = "-v";
            av[n++] = "-S";
            av[n++] = DAB_STATUS;
            av[n++] = "-s";
            av[n++] = li >= 0 ? dmux.s[li].label : "PlutoSky";
            av[n++] = "-i";
            av[n++] = sid;
            av[n++] = "-b";
            av[n++] = bw;
            av[n++] = "-q";
            av[n++] = aq;
            av[n++] = "-p";
            av[n++] = ap;
            av[n++] = "-l";
            av[n++] = al;
            av[n++] = "-t";
            av[n++] = at;
            if (dab_drm == 2){
                av[n++] = "-M";
                av[n++] = d3m;
                av[n++] = "-O";
                av[n++] = d3o;
                av[n++] = "-d";
                av[n++] = d3s;
                if (d3_l)
                    av[n++] = "-L";
            }
            if (drm_ch == 1)
                av[n++] = "-m";
            if (he_path){
                av[n++] = "-H";
                av[n++] = (char *)he_path;
            }
            if (dab_drm == 2 && access("/tmp/skypluto-testaudio.f32", R_OK) == 0){  // diagnostics: a file (float32 stereo 48 kHz) instead of the I2S input
                av[n++] = "-P";
                av[n++] = "/tmp/skypluto-testaudio.f32";
            }
            av[n++] = "-x";  // the text message: the same text as the DAB dynamic label (DLS)
            av[n++] = DAB_DLS;
            if (dab_tone){
                av[n++] = "-T";
                av[n++] = tone;
            }
            av[n] = NULL;
            execv(av[0], av);
            _exit(127);
        }
        if (dab_edi[0])  // the multiplexer sends the ensemble, the layout, DLS, slides and EPG of ours do not apply
            execl(DAB_BIN, DAB_BIN, "-v", "-I", dab_edi, "-S", DAB_STATUS, (char *)NULL);
        execl(DAB_BIN, DAB_BIN, "-v", "-m", DAB_MUX, "-t", DAB_DLS, "-P", DAB_SLS, "-E", EPG_DIR, "-S", DAB_STATUS, "-T", tone,
              (char *)NULL);
        _exit(127);
    }
    if (p < 0){
        dab_next = mono() + 2.0;
        return;
    }
    dab_pid = p;
    dab_run_drm = dab_drm;
    if (dab_edi[0] && !dab_drm)
        fprintf(stderr, "   -> DAB started (EDI input %s)\n", dab_edi);
    else
    fprintf(stderr, "   -> DAB started (%d services, %d CU, \"%s\"%s)\n", dmux.n, mux_cu_total(&dmux), dmux.label,
            dab_tone ? ", test tone" : "");
    fflush(stderr);
}
// The DMA path of the AD9361 DAC core: while a writer holds the buffer of cf-ad9361-dds-core-lpc, the data source of the TX channels (register 0x418,
// 0x458 of the core) is the DMA (2), through which the FPGA exciter's signal reaches the DAC; without an active writer the core falls back to its
// DDS (0, amplitude zero) and only the unmodulated carrier is sent. The stock writer is a cyclic buffer of zeros.
static void dab_stop(void);
static void tx_buffer_restart(void){
    // in the background: end every writer, wait a second until the device is free, start the stock writer. (The Pluto's busybox has
    // killall but no pkill: with pkill the old writer stayed, the new one found the device busy and sat there without a buffer,
    // and the DAC source stayed 0 = an unmodulated carrier until a reboot.)
    // (The first second lets a writer that the program just started in its own shutdown appear, so that it is ended too.)
    if (system("(sleep 1; killall -9 iio_writedev 2>/dev/null; sleep 1; nohup sh -c \"iio_writedev -c -b 8192 "
               "'cf-ad9361-dds-core-lpc' voltage0 voltage1 < /dev/zero\" >/tmp/wfm_tx.log 2>&1 &) >/dev/null 2>&1 &") != 0)
        fprintf(stderr, "   !! the TX buffer could not be restarted\n");
}
static int dds_sel_read(void){  // data source of TX channel 0 (2 = DMA), -1 = not readable
    static int fd = -2;
    if (fd == -2){
        fd = -1;
        for (int n = 0; n < 8 && fd < 0; n++){
            char path[96], name[64] = { 0 };
            snprintf(path, sizeof path, "/sys/bus/iio/devices/iio:device%d/name", n);
            FILE *f = fopen(path, "r");
            if (!f)
                continue;
            if (fgets(name, sizeof name, f) && !strncmp(name, "cf-ad9361-dds-core-lpc", 22)){
                snprintf(path, sizeof path, "/sys/kernel/debug/iio/iio:device%d/direct_reg_access", n);
                fd = open(path, O_RDWR);
            }
            fclose(f);
        }
    }
    if (fd < 0)
        return -1;
    char b[32];
    if (pwrite(fd, "0x418", 5, 0) != 5)
        return -1;
    ssize_t k = pread(fd, b, sizeof b - 1, 0);
    if (k <= 0)
        return -1;
    b[k] = 0;
    return (int)strtol(b, NULL, 0) & 0xF;
}
// every 3 s: if the data source is not the DMA for 12 s in a row while the transmitter is open, the writer is restarted (or the digital program
// that owns it); at most once in 30 s. A real fault was an unmodulated carrier after a hand-over between two writers.
static void dds_watch(double now){
    static double next = 0, bad_since = 0, last_fix = -100;
    if (now < next)
        return;
    next = now + 3.0;
    const int sel = dds_sel_read();
    if (sel < 0 || sel == 2){
        bad_since = 0;
        return;
    }
    if (bad_since == 0)
        bad_since = now;
    if (now - bad_since < 12.0 || now - last_fix < 30.0)
        return;
    last_fix = now;
    bad_since = 0;
    fprintf(stderr, "   !! DAC data source is %d, not the DMA: %s\n", sel,
            dab_pid > 0 && dab_run_drm ? "restarting the digital program" : "restarting the TX buffer writer");
    fflush(stderr);
    if (dab_pid > 0 && dab_run_drm){
        dab_stop();            // gives the stock writer back; dab_poll starts the program again
        dab_next = now + 2.0;
    } else
        tx_buffer_restart();
}
static void dab_stop(void){
    if (dab_pid <= 0)
        return;
    int st;
    kill(dab_pid, SIGTERM);
    for (int i = 0; i < 40 && waitpid(dab_pid, &st, WNOHANG) == 0; i++)
        usleep(50000);
    if (waitpid(dab_pid, &st, WNOHANG) == 0){
        kill(dab_pid, SIGKILL);
        waitpid(dab_pid, &st, 0);
    }
    dab_pid = -1;
    if (dab_run_drm){  // skypluto-drm gives the DMA its cyclic buffer of zeros back itself; after a kill it is done here
        dab_run_drm = 0;
        tx_buffer_restart();
    }
    if (dab_mode)
        wr(0x64, 0x3);  // a restart: no output until the program runs again
    else {              // the exciter in FM, also when the program was killed
        wr(0x64, 0x2);
        usleep(20);
        wr(0x64, 0x0);
    }
    unlink(DAB_STATUS);
}
// main loop: keep the program running while DAB is chosen (restart after a crash, at most every 2 s)
static void dab_poll(double now){
    if (dab_pid > 0){
        int st;
        if (waitpid(dab_pid, &st, WNOHANG) == dab_pid){
            dab_pid = -1;
            // in DAB mode: the OFDM block held in reset (no output) until the restart, not an FM carrier in Band III
            wr(0x64, dab_mode ? 0x3 : 0x0);
            if (dab_mode){
                dab_restarts++;
                dab_next = now + 2.0;
                fprintf(stderr, "   !! DAB program stopped (status %d): restart in 2 s\n", st);
                fflush(stderr);
            }
        }
    } else if (dab_mode && now >= dab_next)
        dab_start();
}
// the test tone changed: restart the program (receivers lose the ensemble for about 2 s)
static void dab_restart(void){
    if (dab_mode){
        dab_stop();
        dab_next = mono() + 0.2;
    }
}
// a DAB label: 1..16 printable ASCII characters, no ';' or '|' (the separators of the layout file and of ?MUX)
static int dab_label_ok(const char *s){
    size_t n = strlen(s);
    if (n < 1 || n > 16)
        return 0;
    for (; *s; s++)
        if (*s < 0x20 || *s > 0x7E || *s == ';' || *s == '|')
            return 0;
    return 1;
}

// =============================================================================
// Command handler: one line of the protocol (docs/serial-protocol.md) from the UART, the TCP console or the web interface
// =============================================================================
// CRC-8/SMBUS (poly 0x07, init 0x00, not reflected, no final XOR) of a line's characters: the '#hh' check sum
static unsigned crc8_line(const char *s, const char *end){
    unsigned c = 0;
    for (; s < end; s++){
        c ^= (unsigned char)*s;
        for (int b = 0; b < 8; b++)
            c = (c & 0x80) ? ((c << 1) ^ 0x07) & 0xFF : (c << 1) & 0xFF;
    }
    return c;
}
// Executes one command line (modified in place). The reply goes through tx_str() to the line's source (see out_fd).
// While the file /tmp/skypluto.nouart exists (and is less than 10 minutes old) the lines from the UART are ignored: a developer
// test through the console (DRM+, measurements) is not undone by an encoder that restores what it believes the state should be.
static int uart_muted(void){
    static double next = 0.0;
    static int muted = 0;
    const double now = mono();
    if (now >= next){
        struct stat st;
        next = now + 1.0;
        muted = stat("/tmp/skypluto.nouart", &st) == 0 && time(NULL) - st.st_mtime < 600;
    }
    return muted;
}

static void handle(char *line){
    while (*line == ' ' || *line == '\t')
        line++;
    if (*line == 0)
        return;
    // Optional check sum: "<command>*hh", hh = XOR of all characters before the '*' in hex (as in NMEA), or "<command>#hh",
    // hh = CRC-8/SMBUS of those characters (catches what the XOR misses: the same bit flipped in two characters, as cross-talk
    // on the line does). A line that carries one and does not match is refused (ERR crc): a bit error in a text (a label,
    // DLS) or a digit cannot be seen otherwise.
    // Once the encoder has sent one line with a valid sum on the UART, its lines without one are refused as well: those are
    // pieces of damaged lines (a lone "E" or "D"). The TCP console (out_fd >= 0) and the web interface (-2) never need a sum.
    static int uart_sums = 0;
    int summed = 0;
    {
        size_t n = strlen(line);
        char *star = n >= 3 ? line + n - 3 : NULL;
        if (star && (*star == '*' || *star == '#') && isxdigit((unsigned char)star[1]) && isxdigit((unsigned char)star[2])){
            unsigned want = (unsigned)strtoul(star + 1, NULL, 16), x = 0;
            if (*star == '#')
                x = crc8_line(line, star);
            else
                for (const char *c = line; c < star; c++)
                    x ^= (unsigned char)*c;
            if (x != want){
                fprintf(stderr, "   !! line '%s': check sum does not match, ignored\n", line);
                fflush(stderr);
                tx_str("ERR crc\n");
                return;
            }
            *star = 0;
            while (star > line && (star[-1] == ' ' || star[-1] == '\t'))
                *--star = 0;
            summed = 1;
            if (out_fd == -1 && !uart_sums){
                uart_sums = 1;
                fprintf(stderr, "   -> the encoder sends check sums: lines without one are refused from now on\n");
                fflush(stderr);
            }
        } else if (out_fd == -1 && uart_sums){
            fprintf(stderr, "   !! line '%s' without check sum: ignored\n", line);
            fflush(stderr);
            tx_str("ERR crc\n");
            return;
        }
    }
    // queries and F repeat every poll cycle: do not log (ramdisk log)
    if (line[0] != '?' && line[0] != 'F' && strncmp(line, "SLW ", 4) && strncmp(line, "SLR ", 4)){
        // with the UTC time, so that a run can be read off exactly afterwards
        struct timeval tv;
        gettimeofday(&tv, NULL);
        struct tm tmu;
        gmtime_r(&tv.tv_sec, &tmu);
        fprintf(stderr, "rx %02d:%02d:%02d.%03ld: %s%s\n", tmu.tm_hour, tmu.tm_min, tmu.tm_sec, (long)(tv.tv_usec / 1000), line,
                summed ? " [*]" : "");
        fflush(stderr);
    }

    char *cmd = line, *arg = line;
    while (*arg && *arg != ' ' && *arg != '\t')
        arg++;
    if (*arg){
        *arg = 0;
        arg++;
        while (*arg == ' ' || *arg == '\t')
            arg++;
    }
    char buf[320];

    // A line damaged on the serial link must not act: "E 1" that arrives as "E" would read as E 0 (transmitter off), "P -15"
    // as "P" as P 0 (+15 dB). The commands the encoder sends all the time take only a well-formed value; anything else is
    // refused (ERR range, nothing changes) and the encoder sends it again.
    {
        static const char *const onoff[] = { "E", "B", "G", "CT", "NULLAUTO", NULL };
        static const char *const number[] = { "F", "P", "A", "K", "H", "CF", "TB", "LVL", "OFS", "NULLRX", "DBR", "DTN", NULL };
        int bad = 0;
        for (int i = 0; onoff[i]; i++)
            if (!strcmp(cmd, onoff[i]))
                bad = strcmp(arg, "0") && strcmp(arg, "1");
        for (int i = 0; number[i]; i++)
            if (!strcmp(cmd, number[i])){
                bad = !*arg;
                for (const char *c = arg; *c; c++)
                    if (!strchr("0123456789+-.,", *c)){
                        bad = 1;
                        break;
                    }
            }
        if (bad){
            tx_str("ERR range\n");
            fprintf(stderr, "   !! line '%s %s' incomplete or damaged: ignored\n", cmd, arg);
            fflush(stderr);
            return;
        }
    }

    // ---------- queries (replies are parsed by the encoder and the web interface: keep their format) ----------
    if (cmd[0] == '?'){
        // ?MUX: the layout on one line, fields separated by '|':
        //   eid=<hex>|lab=<ensemble label>|cu=<used>|n=<services>|1=<service 1>|2=...
        // with each service as in the layout file: source;SId;label;kbit/s;protection;slideshow;codec;pty (codec aac or mp2,
        // pty = programme type 0..31, 0 = none). The short labels are not in it (the encoder's memory for this line is
        // small): ?DSH gives the one of the service encoded here.
        if (!strcmp(cmd, "?DSH")){
            int li = mux_local(&dmux);
            char rb2[24];
            if (li < 0)
                tx_str("ERR nolocal\n");
            else {
                snprintf(rb2, sizeof rb2, "sh=%s\n", dmux.s[li].sname);
                tx_str(rb2);
            }
            return;
        }
        // ?MXH: the short labels of all services in the order of ?MUX, one entry per service separated by ';', an empty
        // entry for an automatic one (mh=;MPB R1: two services, the first automatic)
        if (!strcmp(cmd, "?MXH")){
            char rb3[100];
            int n = snprintf(rb3, sizeof rb3, "mh=");
            for (int i = 0; i < dmux.n; i++)
                n += snprintf(rb3 + n, sizeof rb3 - (size_t)n, "%s%s", i ? ";" : "", dmux.s[i].sname);
            snprintf(rb3 + n, sizeof rb3 - (size_t)n, "\n");
            tx_str(rb3);
            return;
        }
        if (!strcmp(cmd, "?MUX")){
            static const char *const pr[9] = { "", "1A", "2A", "3A", "4A", "1B", "2B", "3B", "4B" };
            static char rb[900];
            int n = snprintf(rb, sizeof rb, "eid=%04X|lab=%s|cu=%d|n=%d", dmux.eid, dmux.label, mux_cu_total(&dmux), dmux.n);
            for (int i = 0; i < dmux.n && n < (int)sizeof rb - 80; i++){
                const mux_service *s = &dmux.s[i];
                char src[24];
                if (s->src == MUX_SRC_ZMQ)
                    snprintf(src, sizeof src, "zmq:%d", s->port);
                else if (s->src == MUX_SRC_TONE)
                    snprintf(src, sizeof src, "tone:%d", s->tone_hz);
                else
                    snprintf(src, sizeof src, "i2s");
                n += snprintf(rb + n, sizeof rb - (size_t)n, "|%d=%s;%04X;%s;%d;%s;%d;%s;%d", i + 1, src, s->sid, s->label,
                              s->kbps, pr[(s->prot >= 1 && s->prot <= 8) ? s->prot : 3], s->sls, s->mp2 ? "mp2" : "aac", s->pty);
            }
            snprintf(rb + n, sizeof rb - (size_t)n, "\n");
            tx_str(rb);
            return;
        }
        // ?SLS: the slideshow of the service encoded here: on=<flag in the layout> n=<slides> int=<s> kb=<kB together>
        // g=<generation: up with every store or delete> id=<store id, new when the store starts empty> c=<CRC-32 of slide 1..8>
        // free=<kB in the flash> s=<size of slide 1..8 in bytes, 0 = empty, comma-separated>
        if (!strcmp(cmd, "?SLS")){
            int li = mux_local(&dmux), cnt = 0;
            long tot = 0;
            char sz[120];
            int k = 0;
            for (int i = 1; i <= 8; i++){
                long v = sls_size(i, NULL);
                cnt += v > 0;
                tot += v;
                k += snprintf(sz + k, sizeof sz - (size_t)k, "%s%ld", i > 1 ? "," : "", v);
            }
            char rb[400], cs[80];
            int kc = 0;
            for (int i = 1; i <= 8; i++)
                kc += snprintf(cs + kc, sizeof cs - (size_t)kc, "%s%08X", i > 1 ? "," : "", sls_crc(i));
            sls_meta_load();
            snprintf(rb, sizeof rb, "on=%d n=%d int=%d kb=%ld free=%ld s=%s g=%u id=%08X c=%s\n", li >= 0 && dmux.s[li].sls, cnt,
                     sls_interval(), (tot + 512) / 1024, fs_free("/mnt/jffs2") / 1024, sz, sls_gen, sls_id, cs);
            tx_str(rb);
            return;
        }
        if (!strcmp(cmd, "?D3H")){
            char rb[64];
            snprintf(rb, sizeof rb, "h=%d addon=%d\n", d3_he, d3_he && he_addon() ? 1 : 0);
            tx_str(rb);
            return;
        }
        if (!strcmp(cmd, "?D3")){
            char rb[64];
            snprintf(rb, sizeof rb, "m=%c o=%d q=%d p=%d s=%d l=%d\n", 'A' + d3_mode, d3_occ, d3_q, d3_p, d3_s, d3_l);
            tx_str(rb);
            return;
        }
        if (!strcmp(cmd, "?DEDI")){
            char rb[120];
            snprintf(rb, sizeof rb, "src=%s\n", dab_edi[0] ? dab_edi : "off");
            tx_str(rb);
            return;
        }
        if (!strcmp(cmd, "?DRM")){
            const int li = mux_local(&dmux);
            char rb[96];
            snprintf(rb, sizeof rb, "q=%d p=%d a=%d l=%d pt=%d sid=%06X\n", drm_q, drm_p, drm_ch, drm_lang, li >= 0 ? dmux.s[li].pty : 0,
                     0xE00000u | (li >= 0 ? dmux.s[li].sid & 0xFFFFu : 0x8F01u));
            tx_str(rb);
            return;
        }
        // ?DAB: m=FM [br= cod=], or m=DAB br= cod= src= run=<program running> rs=<restarts by the daemon> + the program's
        // status line (fifo= OFDM FIFO words, uf= underflows, rst= OFDM restarts, aud= audio buffer, ppm= clock correction,
        // sil= silent super frames, cpu= %, svc= services, cu= capacity units in use, chg= CIF of an announced
        // reconfiguration, z<n>=<port>:<buffered>/<received>/<silent>/<dropped>/<unusable>/<sender> per outside service)
        if (!strcmp(cmd, "?DAB")){
            // FM: the layout's bitrate and codec of the service encoded here, for the encoder's menus
            if (!dab_mode){
                int li = mux_local(&dmux);
                char rb[64];
                if (li < 0)
                    snprintf(rb, sizeof rb, "m=FM\n");
                else
                    snprintf(rb, sizeof rb, "m=FM br=%d cod=%s\n", dmux.s[li].kbps, dmux.s[li].mp2 ? "mp2" : "aac");
                tx_str(rb);
                return;
            }
            char sl[700] = "";
            FILE *sf = fopen(DAB_STATUS, "r");
            if (sf){
                if (!fgets(sl, sizeof sl, sf))
                    sl[0] = 0;
                fclose(sf);
            }
            sl[strcspn(sl, "\r\n")] = 0;
            int li = mux_local(&dmux);
            static char rb[800];
            snprintf(rb, sizeof rb, "m=%s br=%d cod=%s src=%s run=%d rs=%d%s%s\n", dab_drm == 2 ? "DRM30" : dab_drm ? "DRM" : "DAB", li >= 0 ? dmux.s[li].kbps : 0,
                     li >= 0 && dmux.s[li].mp2 ? "mp2" : "aac",
                     li < 0                                         ? "none"
                     : (dab_tone || dmux.s[li].src == MUX_SRC_TONE) ? "tone"
                                                                    : "i2s",
                     dab_pid > 0 && sl[0] ? 1 : 0, dab_restarts, sl[0] ? " " : "", sl);
            tx_str(rb);
            return;
        }
        // ?RD = RDS of the own transmission, decoded from the RX2 measurement path (one 0.25 s window per second):
        //   rd=ok pi= pty= tp= ta= ms= gps=<groups/s> ams=<age of the last group> ct=<clock time> ps="<8>" rt="<text>"
        // The first ?RD enables the decoder (10 s; ask again within 10 s). rd=na without groups.
        if (!strcmp(cmd, "?RD")){
            {
                FILE *rf = fopen("/tmp/skypluto.rds", "w");
                if (rf){
                    fputs("1\n", rf);
                    fclose(rf);
                }
            }
            // collect the groups the decoder appended since the last call (renamed first, so the decoder starts a new file)
            {
                if (rename("/tmp/skypluto.rdsg", "/tmp/skypluto.rdsg.r") == 0){
                    FILE *gf = fopen("/tmp/skypluto.rdsg.r", "r");
                    char gl[64];
                    unsigned a1, b1, c1, d1;
                    if (gf){
                        while (fgets(gl, sizeof gl, gf))
                            if (sscanf(gl, "RDSG %x %x %x %x", &a1, &b1, &c1, &d1) == 4)
                                rds_group(a1, b1, c1, d1);
                        fclose(gf);
                    }
                    unlink("/tmp/skypluto.rdsg.r");
                }
            }
            double age = mono() - rds_t;
            if (rds_pi < 0 || age > 30.0){
                tx_str("rd=na\n");
                return;
            }
            snprintf(buf, sizeof buf, "rd=ok pi=%04X pty=%d tp=%d ta=%d ms=%d gps=%.1f ams=%d ct=%s ps=\"%s\" rt=\"%s\"\n",
                     rds_pi, rds_pty, rds_tp, rds_ta, rds_ms, rds_rate, (int)(age * 1000.0), rds_ct[0] ? rds_ct : "-", rds_ps,
                     rds_rt);
            tx_str(buf);
            return;
        }
        // ?MG -> mg=<margin dB, 0 = off> hw=<0|1> lim=<blocks limited since the last clear> q=<last step> qmax=<largest step>
        //        db=<largest reduction, dB> ov=<blocks the FPGA could not evaluate in time> miss=<blocks without a result>
        if (!strcmp(cmd, "?MG")){
            uint32_t st = has_mask ? rd(R_MSTAT) : 0, nl = has_mask ? rd(R_MTHR) : 0;
            // B1D00025 and later: 0x78 reads {block under evaluation, newest block, limited[15:0]}, 0x7C [15:10] = resyncs
            snprintf(buf, sizeof buf, "mg=%.1f hw=%d lim=%u q=%u qmax=%u db=%.1f ov=%u miss=%u rs=%u\n", mg_db, has_mask,
                     nl & 0xFFFFu, st & 31u, (st >> 5) & 31u, 0.375 * ((st >> 5) & 31u), (st >> 16) & 255u, st >> 24,
                     (st >> 10) & 63u);
            tx_str(buf);
            return;
        }
        // ?TM -> tm=<UTC, seconds since 1970> set=<1 when the clock has been set (TM), else 0> lto=<local time offset in the
        //        layout, minutes>
        if (!strcmp(cmd, "?TM")){
            time_t now = time(NULL);
            snprintf(buf, sizeof buf, "tm=%lld set=%d lto=%d\n", (long long)now, now >= 1735689600 ? 1 : 0, dmux.lto * 30);
            tx_str(buf);
            return;
        }
        if (!strcmp(cmd, "?CF")){
            snprintf(buf, sizeof buf, "cf=%d hw=%d\n", chf_khz, has_chf);
            tx_str(buf);
            return;
        }
        // ?TB -> tb=<set TX analog bandwidth, kHz> hw=<the driver's value, kHz; -1 = unreadable>
        if (!strcmp(cmd, "?TB")){
            char hv[32] = "";
            int hw = -1;
            {
                char pth[160];
                FILE *hf;
                snprintf(pth, sizeof pth, "%s/out_voltage_rf_bandwidth", phy_find());
                if ((hf = fopen(pth, "r")) != NULL){
                    if (fgets(hv, sizeof hv, hf))
                        hw = atoi(hv) / 1000;
                    fclose(hf);
                }
            }
            snprintf(buf, sizeof buf, "tb=%d hw=%d\n", tx_bw_khz, hw);
            tx_str(buf);
            return;
        }
        if (!strcmp(cmd, "?CT")){
            int dT = temp_mC - cal_temp_ref;
            snprintf(buf, sizeof buf, "ct=%d dt=%+.1f\n", cal_temp_auto, cal_temp_ref ? dT / 1000.0 : 0.0);
            tx_str(buf);
            return;
        }
        if (!strcmp(cmd, "?NL")){
            snprintf(buf, sizeof buf, "%s auto=%d rx=%d\n", null_last, null_auto, null_rx);
            tx_str(buf);
            return;
        }
        if (!strcmp(cmd, "?IQ")){
            snprintf(buf, sizeof buf, "dci=%d dcq=%d gain=%d skew=%d ofs=%.3f lvl=%.2f lo=%lld hw=%d cf=%d cfhw=%d tb=%d\n",
                     iq_dc_i, iq_dc_q, iq_gain_ppm, iq_skew_ppm, lowif_khz, dig_db, lo_freq(), has_iq, chf_khz, has_chf,
                     tx_bw_khz);
            tx_str(buf);
            return;
        }
        if (!strcmp(cmd, "?V")){
            char bid[16] = "-";
            if (has_dbg)
                snprintf(bid, sizeof bid, "%08X", dbg_rd(12));
            snprintf(buf, sizeof buf, "magic=%08X fw=PlutoSky_7020_Broadcast-" SW_VERSION " proto=2 ver=" SW_VERSION " bit=%s\n",
                     rd(R_MAGIC), bid);
            tx_str(buf);
            return;
        }
        if (!strcmp(cmd, "?S")){
            // kdev = the value that is in the FPGA NOW (deviation at full scale = 0.75 kHz x kdev), for the deviation meter
            // on the Pico
            snprintf(buf, sizeof buf, "en=%d f=%lld p=%.2f att=%.2f tx=%s up=%d kdev=%d\n", tx_off ? 0 : 1,
                     last_f > 0 ? last_f : 0, want_dbm, applied_a >= 0 ? applied_a : 0.0, tx_off ? "off" : "on",
                     (int)(mono() - t_start), (int)(rd(R_KDEV) & 0x3FFFF));
            tx_str(buf);
            return;
        }
        if (!strcmp(cmd, "?T")){
            snprintf(buf, sizeof buf, "temp=%.1f\n", temp_mC / 1000.0);
            tx_str(buf);
            return;
        }
        if (!strcmp(cmd, "?P")){
            double out = ref_valid ? want_dbm + (last_lvl - ref_lvl) : want_dbm;
            snprintf(buf, sizeof buf, "set=%.2f out=%.2f att=%.2f trim=%.2f alc=%s\n", want_dbm, tx_off ? -99.0 : out,
                     applied_a >= 0 ? applied_a : 0.0, trim, tx_off ? "off" : alc_state);
            tx_str(buf);
            return;
        }
        if (!strcmp(cmd, "?E")){
            uint32_t st = rd(R_STATUS);
            // unf/ovf = FPGA status flags; lim = max gain reduction (dB) of the limiter in the last ~10 s, limn = number of
            // samples with limiting since start, uf = number of times the I2S dropped out (soft fade), pk = input peak in % of
            // full scale (last ~10 s); bg = FPGA limiter; ceil = limit now (kHz, or off); cmax = chosen maximum (H);
            // gd = mask protection off (also shown while the limiter is off: the guard then has no effect) / init (waiting
            // for enough mask data) / on / act (lowering); i2s = word width/slot length, al = alignment; cal = calibration
            // state (the LO/image nulling after a calibration counts as part of it)
            char cb[16];
            if (lim_present && lim_user)
                snprintf(cb, sizeof cb, "%.1f", ceil_khz);
            else
                snprintf(cb, sizeof cb, "off");
            uint32_t fm = rd(R_FMT) & 0x3FFFF;
            static const char *const fm_nm[4] = { "i2s", "lj", "rj", "?" };
            const char *fm_al = fm_nm[(fm >> 16) & 3];
            int fm_slot = (int)((fm >> 8) & 0xFF), fm_bits = (int)(fm & 0xFF);
            snprintf(buf, sizeof buf,
                     "unf=%d ovf=%d lim=%.1f limn=%u uf=%u pk=%d bg=%s ceil=%s cmax=%.1f gd=%s i2s=%d/%d al=%s cal=%s\n",
                     (st >> 1) & 1, st & 1, lim_gr_db, lim_evt, lim_uf, lim_in_pct,
                     lim_present ? (lim_user ? "on" : "off") : "na", cb, ceil_user,
                     (guard_on && lim_present && lim_user) ? ((guard_init && !tx_off) ? "init"
                                                              : guard_act             ? "act"
                                                                                      : "on")
                                                           : "off",
                     fm_bits, fm_slot, fm_al,
                     cal_failed                                                    ? "fail"
                     : (cal_pid > 0 || cal_pending || null_active || null_pending) ? "run"
                                                                                   : "ok");
            tx_str(buf);
            return;
        }
        if (!strcmp(cmd, "?C")){
            tx_str("cal=auto\n");
            return;
        }
        // ?A = tone measurement of the own transmission (TX2 twin -> RX2, FM demodulation, 16384-point FFT): frequency (Hz)
        // and deviation amplitude (kHz) of the strongest audio tone (100 Hz-25 kHz), updated every ~0.25 s (q = sequence
        // number, ams = age). The first '?A' enables the measurement (valid for 10 s; ask at least every 10 s). 'a=na' as long
        // as there is no (fresh) measurement or the mask monitor is not running.
        if (!strcmp(cmd, "?A")){
            {
                FILE *tf = fopen("/tmp/skypluto.tone", "w");
                if (tf){
                    fputs("1\n", tf);
                    fclose(tf);
                }
            }
            double age = mono() - tone_t;
            if (age > 2.0){
                tx_str("a=na\n");
                return;
            }
            snprintf(buf, sizeof buf, "a=%.1f %.3f q=%lu ams=%d\n", tone_f, tone_dev, tone_seq, (int)(age * 1000.0));
            tx_str(buf);
            return;
        }
        // ?SA = stereo alignment, for a tone on ONE channel (e.g. -18 dBFS on L): the average of the last (up to) 4 valid 0.25 s
        // windows of the same tone frequency, the newest at most 2 s old. sm = S/M (dB), th = deviation of the 38 kHz subcarrier
        // from 2x pilot (degrees at 38 kHz, positive = subcarrier leads), sep = separation (dB) from sm and th, pil = pilot (kHz
        // deviation), m = M (kHz), n = windows averaged, ams = age of the newest. The first '?SA' enables the measurement (valid
        // for 10 s; ask at least every 10 s). 'sa=na' while there is no (fresh, valid) measurement.
        if (!strcmp(cmd, "?SA")){
            {
                FILE *sf = fopen("/tmp/skypluto.sa", "w");
                if (sf){
                    fputs("1\n", sf);
                    fclose(sf);
                }
            }
            double now = mono();
            int newest = -1;
            for (int k = 0; k < sa_cnt; k++)
                if (newest < 0 || sa_r[k].t > sa_r[newest].t)
                    newest = k;
            if (newest < 0 || now - sa_r[newest].t > 2.0){
                tx_str("sa=na\n");
                return;
            }
            double m = 0, sm = 0, th = 0, pil = 0;
            int n = 0;
            for (int k = 0; k < sa_cnt; k++){
                if (now - sa_r[k].t > 2.0 || fabs(sa_r[k].f - sa_r[newest].f) > 0.5)
                    continue;
                m += sa_r[k].m;
                sm += sa_r[k].sm;
                th += sa_r[k].th;
                pil += sa_r[k].pil;
                n++;
            }
            m /= n;
            sm /= n;
            th /= n;
            pil /= n;
            double r = pow(10.0, sm / 20.0) * cos(th * M_PI / 180.0), sep = -20.0 * log10(fabs((1.0 - r) / (1.0 + r)) + 1e-9);
            snprintf(buf, sizeof buf, "sa=ok f=%.0f m=%.2f sm=%+.3f th=%+.2f sep=%.1f pil=%.2f n=%d ams=%d\n", sa_r[newest].f, m,
                     sm, th, sep, pil, n, (int)((now - sa_r[newest].t) * 1000.0));
            tx_str(buf);
            return;
        }
        // ?SD = composite DC: mean instantaneous frequency of the carrier relative to the tuned frequency in Hz (positive =
        // carrier too high), with the fractional-N steps of the TX and RX synthesizers removed; average of the last (up to) 8
        // windows of at most 4 s old (n), ams = age of the newest. Works with silence, pilot or programme (the Hann window
        // suppresses tones). The absolute error of the 40 MHz reference is not visible (TX and RX share it). The first '?SD'
        // enables the measurement (valid for 10 s). 'sd=na' while there is no fresh measurement.
        if (!strcmp(cmd, "?SD")){
            {
                FILE *sf = fopen("/tmp/skypluto.sd", "w");
                if (sf){
                    fputs("1\n", sf);
                    fclose(sf);
                }
            }
            double now = mono(), dc = 0.0, tn = -1e9;
            int n = 0;
            for (int k = 0; k < sd_cnt; k++){
                if (now - sd_r[k].t > 4.0)
                    continue;
                dc += sd_r[k].dc;
                n++;
                if (sd_r[k].t > tn)
                    tn = sd_r[k].t;
            }
            if (n == 0){
                tx_str("sd=na\n");
                return;
            }
            snprintf(buf, sizeof buf, "sd=ok dc=%+.2f n=%d ams=%d\n", dc / n, n, (int)((now - tn) * 1000.0));
            tx_str(buf);
            return;
        }
        // ?J = status of the impulse measurement: j=idle | j=run <s> | j=ok / j=err <rc>, n = number of detected impulses
        // (FPGA counter)
        if (!strcmp(cmd, "?J")){
            if (ir_kind == 2 && ir_pid > 0){
                tx_str("j=busy\n");
                return;
            }
            uint32_t n1 = rd(R_IMPN), n2 = rd(R_IMPN);
            if (n1 != n2)
                n1 = rd(R_IMPN);
            if (ir_pid > 0)
                snprintf(buf, sizeof buf, "j=run %d n=%u\n", (int)(mono() - ir_t0), n1);
            else if (ir_rc < 0)
                snprintf(buf, sizeof buf, "j=idle n=%u\n", n1);
            else
                snprintf(buf, sizeof buf, "j=%s %d n=%u\n", ir_rc == 0 ? "ok" : "err", ir_rc, n1);
            tx_str(buf);
            return;
        }
        // ?O = power meter (RX1): o=<dBm at the transmitter output> w=<watt> in=<dBm at RX1> att=<attenuator dB> cal=<dB>
        // g=<RX1 gain dB> st=ok|low|high|nosig|off
        if (!strcmp(cmd, "?O")){
            const char *st = "off";
            double pin = -200.0, pout = -200.0, w = 0.0;
            if (pw_en){
                pin = pw_in_dbm();
                pout = pin + pw_att;
                w = pow(10.0, (pout - 30.0) / 10.0);
                if (tx_off || last_f <= 0 || mono() - pw_t > 5.0 || pw_p <= 0.0)
                    st = "nosig";
                else if (pin > -10.0)
                    st = "high";
                else if (pw_p < 1.0e4 || pin < -70.5)
                    st = "low";  // below -70.5 dBm at RX1 the board's own crosstalk/noise floor (about -71.5 dBm) dominates
                else if (pw_p > 1.6e6)
                    st = "high";
                else
                    st = "ok";
            }
            if (pout < -150.0)
                snprintf(buf, sizeof buf, "o=na w=0 in=na att=%.2f cal=%.2f g=%d st=%s\n", pw_att, pw_cal, pw_gain, st);
            else
                snprintf(buf, sizeof buf, "o=%.2f w=%.6g in=%.2f att=%.2f cal=%.2f g=%d st=%s\n", pout, w, pin, pw_att, pw_cal,
                         pw_gain, st);
            tx_str(buf);
            return;
        }
        // ?R = the RX2 measurement path, the directional coupler on TX1 (or the TX2 -> RX2 cable with twin=1), needed for
        // the mask monitor: r=ok / r=missing / r=na (transmitter closed, mask monitor not on RX2, or no measurement yet);
        // g = RX2 gain (dB), fail = number of consecutive failed measurements
        if (!strcmp(cmd, "?R")){
            const char *st = "na";
            if (!tx_off && mask_rx_cfg == 2){
                // twin: TX2 at a fixed -15 dBm, so a high RX2 gain means no cable; coupler on TX1: the gain follows the TX1
                // level, only the maximum counts
                if (lp_fail >= 2 || (lp_g >= (twin_enable ? 55 : 70) && mono() - lp_t < 30.0))
                    st = "missing";
                else if (lp_fail == 0 && mono() - lp_t < 30.0)
                    st = "ok";
            }
            snprintf(buf, sizeof buf, "r=%s g=%d fail=%d\n", st, lp_g, lp_fail);
            tx_str(buf);
            return;
        }
        // ?Z / ?Y = status of the MPX recording / the LO measurement: run <s> | idle | ok | err <rc>
        if (!strcmp(cmd, "?Z")){
            if (ir_kind == 3 && ir_pid > 0)
                snprintf(buf, sizeof buf, "z=run %d\n", (int)(mono() - ir_t0));
            else if (ir_kind != 3 || ir_rc < 0)
                snprintf(buf, sizeof buf, "z=idle\n");
            else
                snprintf(buf, sizeof buf, "z=%s %d\n", ir_rc == 0 ? "ok" : "err", ir_rc);
            tx_str(buf);
            return;
        }
        if (!strcmp(cmd, "?Y")){
            if (ir_kind == 2 && ir_pid > 0)
                snprintf(buf, sizeof buf, "y=run %d\n", (int)(mono() - ir_t0));
            else if (ir_kind != 2 || ir_rc < 0)
                snprintf(buf, sizeof buf, "y=idle\n");
            else
                snprintf(buf, sizeof buf, "y=%s %d\n", ir_rc == 0 ? "ok" : "err", ir_rc);
            tx_str(buf);
            return;
        }
        if (!strcmp(cmd, "?B")){
            snprintf(buf, sizeof buf, "b=%d %s\n", bs_pct, bs_txt[0] ? bs_txt : "-");
            tx_str(buf);
            return;
        }
        // ?G = swing meter: peak deviation (kHz) per 20 ms window, the last 25 windows (0.5 s), OLDEST FIRST, same
        // measurement as ?D; q = window sequence number (equal to the previous reply = repeat). 'g=na' without a bitstream
        // with 20 ms windows (from B1D0000E).
        if (!strcmp(cmd, "?G")){
            if (!dev_ok || !gr_mode || gr_cnt <= 0){
                tx_str("g=na\n");
                return;
            }
            int nn = gr_cnt < 25 ? gr_cnt : 25;
            int o = 0;
            o += snprintf(buf + o, sizeof buf - o, "g=");
            for (int i = nn; i >= 1; i--)
                o += snprintf(buf + o, sizeof buf - o, i == nn ? "%.1f" : " %.1f", gr[(gr_head + GR_N - i) % GR_N]);
            o += snprintf(buf + o, sizeof buf - o, " q=%lu\n", dev_seq);
            tx_str(buf);
            return;
        }
        // ?D = actually transmitted peak deviation (kHz) over the last 0.25 s window, measured in the FPGA at the modulator
        // input (after limiter + interpolator, so incl. FIR overshoot); ceil = current limiter ceiling (kHz) or 'off';
        // q = window sequence number
        if (!strcmp(cmd, "?D")){
            if (!dev_ok){
                tx_str("d=na\n");
                return;
            }
            char cb[16];
            if (lim_present && lim_user)
                snprintf(cb, sizeof cb, "%.1f", ceil_khz);
            else
                snprintf(cb, sizeof cb, "off");
            snprintf(buf, sizeof buf, "d=%.1f ceil=%s q=%lu ams=%d\n", dev_pk_khz, cb, dev_seq,
                     (int)((mono() - dev_last_t) * 1000.0));
            tx_str(buf);
            return;
        }
        // mask monitor (SM.1268-5), live for the Pico web interface
        if (!strcmp(cmd, "?M")){
            if (mk_n <= 0){
                tx_str("m=na n=0\n");
                return;
            }
            // hit = s since the last single spectrum below the mask (-1 = none in the 5-minute window), under = % of the
            // window's spectra below it, wf = offset (kHz) of the worst bin of the 5-minute max-hold
            snprintf(
                buf, sizeof buf,
                "m=%+.1f w=%+.1f sh=%.1f fl=%.1f dev=%.0f n=%d age=%d tw=%d c=%d seq=%lu ams=%d hit=%d under=%.1f wf=%+.0f\n",
                mk_last_margin, cmb_margin, cmb_sho, cmb_flo, cmb_dev, cmb_n, (int)(mono() - mk_last_t),
                (mask_rx_cfg == 2 && twin_enable) ? 1 : 0, cmb_conc, mk_seq, (int)((mono() - mk_last_t) * 1000.0),
                cmb_hit < 0.0 ? -1 : (int)cmb_hit, cmb_under, cmb_wf);
            tx_str(buf);
            return;
        }
        // ?W / ?N = 5-minute max-hold spectrum / floor, one character per grid point (see mk_enc)
        if (!strcmp(cmd, "?W") || !strcmp(cmd, "?N")){
            if (mk_n <= 0){
                tx_str(cmd[1] == 'W' ? "s=na\n" : "f=na\n");
                return;
            }
            const double *a = (cmd[1] == 'W') ? cmb_sp : cmb_fl;
            char out[GRID + 4];
            int o = 0;
            out[o++] = (cmd[1] == 'W') ? 's' : 'f';
            out[o++] = '=';
            for (int k = 0; k < GRID; k++)
                out[o++] = mk_enc(a[k]);
            out[o++] = '\n';
            out[o] = 0;
            tx_str(out);
            return;
        }
        // ?L = spectrum of the LAST single measurement (same encoding and grid as ?W, prefixed with 'l='), fresh every ~6-8 s
        if (!strcmp(cmd, "?L")){
            if (mk_n <= 0){
                tx_str("l=na\n");
                return;
            }
            const double *a = mk[(mk_i + MASK_KEEP - 1) % MASK_KEEP].sp;
            char out[GRID + 24];
            int o = 0;
            out[o++] = 'l';
            out[o++] = '=';
            for (int k = 0; k < GRID; k++)
                out[o++] = mk_enc(a[k]);
            // sequence number of this spectrum: equal to the previous reply = repeat
            o += snprintf(out + o, sizeof out - o, " q=%lu", mk_seq);
            out[o++] = '\n';
            out[o] = 0;
            tx_str(out);
            return;
        }
        tx_str("ERR query\n");
        return;
    }

    // ---------- the three core control commands: E (on/off), F (frequency), P (level, further down) ----------
    if (!strcmp(cmd, "E")){
        want_on = atoi(arg) ? 1 : 0;
        wr(R_CTRL, (rd(R_CTRL) & ~1u) | 1u);  // fabric stays on; off = via atten
        // reply FIRST (the iio_attr call takes ~140 ms under high CPU load)
        tx_str("OK\n");
        // without a tune (F) the transmitter stays closed, even after E 1
        tx_set_state(want_on && tuned ? 0 : 1);
        return;
    }
    if (!strcmp(cmd, "F")){
        long long hz = atoll(arg);
        if (hz < 70000000LL || hz > 6000000000LL){
            tx_str("ERR range\n");
            return;
        }
        // DAB only in Band III, DRM+ anywhere in the range of the AD9361 (70..6000 MHz, already checked): an encoder that knows
        // no M (or forgot it) gets FM
        if (dab_mode && !dab_drm && (hz < 174000000LL || hz > 240000000LL)){
            dab_drm = 0;
            dab_mode = 0;
            dab_stop();
            if (dab_tb_fm > 0)
                tb_set_now(dab_tb_fm);
            alc_reset(ALC_SETTLE);
            mask_next = mono() + 4.0;
            rfdc_lo = 0;  // back to FM: redo the RX DC offset calibration at the next tune (see M FM)
            fprintf(stderr, "   -> F %lld outside Band III: FM mode\n", hz);
            fflush(stderr);
        }
        long long d = hz - last_f;
        if (d < 0)
            d = -d;
        if (tuned && last_f > 0 && d <= 10){  // unchanged (PLL rounds to ~2 Hz)
            tx_str("OK\n");
            return;
        }
        char c[160];
        snprintf(c, sizeof c, "iio_attr -q -o -c ad9361-phy altvoltage1 frequency %lld >/dev/null 2>&1", hz - lowif_hz());
        // transmitter closed (TX-LO off): remember; the tune opens the transmitter if the Pico wants E 1
        if (tx_off){
            last_f = hz;
            tuned = 1;
            tx_str("OK\n");
            fprintf(stderr, "   -> F stored %lld (tune received)\n", hz);
            fflush(stderr);
            tx_set_state(want_on ? 0 : 1);  // tx_lo_power(1) programs last_f into the LO
            return;
        }
        // reply first; the retune is done by the calibration child (below), so this command stays fast
        tx_str("OK\n");
        // a J/Y measurement owns the RX path: retune directly, without muting and calibrating
        if (ir_pid > 0){
            if (system(c) == 0){
                last_f = hz;
                alc_reset(3.0);
                fprintf(stderr, "   -> F applied (LO retune) %lld\n", hz);
                fflush(stderr);
            } else {
                fprintf(stderr, "   !! F %lld FAILED (iio_attr)\n", hz);
                fflush(stderr);
            }
            return;
        }
        last_f = hz;
        alc_reset(3.0);
        if (!cal_hold)
            cal_hold_t = mono();
        cal_hold = 1;
        cal_pending = 1;
        if (cal_retune < 1)
            cal_retune = 1;
        cal_due = mono();
        cal_failed = 0;
        cal_fail = 0;
        // a restart of the daemon adopts the CURRENT frequency
        {
            FILE *tf = fopen("/tmp/skypluto-tuned", "w");
            if (tf){
                fprintf(tf, "%lld\n", last_f);
                fclose(tf);
            }
        }
        {
            char mv[16];
            snprintf(mv, sizeof mv, "-%.2f", ATTEN_MUTE);
            // mute at once
            if (phy_write("out_voltage0_hardwaregain", mv) == 0){
                applied_a = ATTEN_MUTE;
                phy_write("out_voltage1_hardwaregain", mv);
                applied_a2 = ATTEN_MUTE;
            }
        }
        fprintf(stderr, "   -> F %lld received: output muted, retune + calibration, then open again\n", hz);
        fflush(stderr);
        return;
    }
    // OFS <kHz>: low-IF offset (-250..250, 0 = zero-IF): the TX LO sits <kHz> below the carrier and the modulator's NCO is offset
    // by the same amount, so the carrier stays where it is while the LO leakage and the I/Q image move away from it. While the
    // transmitter is open the output is muted, the NCO and the LO are shifted and the TX is calibrated at the new LO (like a
    // tune). Stored in the iq conf.
    if (!strcmp(cmd, "OFS")){
        char *e;
        double v = strtod(arg, &e);
        if (e == arg || !isfinite(v) || v < -250.0 || v > 250.0){
            tx_str("ERR range\n");
            return;
        }
        if (fabs(v - lowif_khz) < 0.0005){
            tx_str("OK\n");
            return;
        }
        if (!tx_off && (ir_pid > 0 || cal_pid > 0)){
            tx_str("ERR busy\n");
            return;
        }
        tx_str("OK\n");
        if (!tx_off){
            char mv[16];
            snprintf(mv, sizeof mv, "-%.2f", ATTEN_MUTE);
            // mute at once
            if (phy_write("out_voltage0_hardwaregain", mv) == 0){
                applied_a = ATTEN_MUTE;
                phy_write("out_voltage1_hardwaregain", mv);
                applied_a2 = ATTEN_MUTE;
            }
        }
        lowif_khz = v;
        nco_offset_apply();
        iq_conf_write();
        if (!tx_off){
            alc_reset(3.0);
            if (!cal_hold)
                cal_hold_t = mono();
            cal_hold = 1;
            cal_pending = 1;
            if (cal_retune < 1)
                cal_retune = 1;
            cal_due = mono();
            cal_failed = 0;
            cal_fail = 0;
        }
        fprintf(stderr, "   -> low-IF offset %.3f kHz (TX LO %lld Hz, carrier %lld Hz)\n", lowif_khz, lo_freq(), last_f);
        fflush(stderr);
        return;
    }
    // LVL <dB>: digital carrier level in dBFS (-20..0, default -9). The attenuation follows, so the output power stays the same;
    // lower = less distortion of the DAC/baseband (which at zero-IF lands on the carrier), higher = a little more DAC
    // signal-to-noise ratio. Stored.
    if (!strcmp(cmd, "LVL")){
        char *e;
        double v = strtod(arg, &e);
        if (e == arg || !isfinite(v) || v < -20.0 || v > 0.0){
            tx_str("ERR range\n");
            return;
        }
        tx_str("OK\n");
        double old = dig_db;
        dig_db = floor(v * 4.0 + 0.5) / 4.0;
        if (fabs(old - dig_db) > 0.001){
            // applied_a = -1 forces apply_atten()/twin_apply() to rewrite the chip value for the new dig_db
            if (dig_db < old){  // lower level first, then less attenuation
                iq_apply();
                double a = applied_a;
                applied_a = -1.0;
                apply_atten(a);
                applied_a2 = -1.0;
                twin_apply();
            } else {  // more attenuation first
                double a = applied_a;
                applied_a = -1.0;
                apply_atten(a);
                applied_a2 = -1.0;
                twin_apply();
                iq_apply();
            }
            iq_conf_write();
            fprintf(stderr, "   -> digital level %.2f dBFS (attenuation on the chip %.2f dB)\n", dig_db, chip_atten(applied_a));
            fflush(stderr);
        }
        return;
    }
    // DC <i> <q>: digital DC offset on I and Q in 16-bit sample LSBs (-2047..2047) to cancel the analog LO leakage. Kept in the
    // iq conf.
    if (!strcmp(cmd, "DC")){
        int a, b;
        if (sscanf(arg, "%d %d", &a, &b) != 2 || a < -2047 || a > 2047 || b < -2047 || b > 2047){
            tx_str("ERR range\n");
            return;
        }
        iq_dc_i = a;
        iq_dc_q = b;
        iq_apply();
        iq_conf_write();
        tx_str("OK\n");
        return;
    }
    // IQ <gain_ppm> <skew_ppm>: cancel the analog I/Q imbalance digitally: Q gets <gain> (parts per million, a gain error) of
    // itself and <skew> (parts per million of a radian: the phase error) of I added. -400000..400000; needs a bitstream with the
    // correction (B1D00019 and later, else ERR nobit). Kept in the iq conf.
    if (!strcmp(cmd, "IQ")){
        int g, k;
        if (sscanf(arg, "%d %d", &g, &k) != 2 || abs(g) > 400000 || abs(k) > 400000){
            tx_str("ERR range\n");
            return;
        }
        if (!has_iq){
            tx_str("ERR nobit\n");
            return;
        }
        iq_gain_ppm = g;
        iq_skew_ppm = k;
        iq_apply();
        iq_conf_write();
        tx_str("OK\n");
        return;
    }
    // NULL: LO/image nulling now, through the coupler TX1 -> RX2 (NULLRX 2, default) or a cable TX1 -> RX1 (NULLRX 1, output at
    // most -15 dBm). About 4 s with a silent carrier 100 kHz off the LO; the result goes into DC (and gain/skew) and is kept.
    // NULLAUTO <0|1>: run it automatically after every TX calibration. Stored.
    if (!strcmp(cmd, "NULL")){
        int e = null_start();
        if (e == 0)
            tx_str("OK\n");
        else
            tx_str(e == 1   ? "ERR off\n"
                   : e == 2 ? "ERR busy\n"
                   : e == 3 ? "ERR level\n"
                   : e == 4 ? "ERR ofs\n"
                   : e == 5 ? "ERR nomask\n"
                            : "ERR fork\n");
        return;
    }
    // CF <0|120|125|130|135|140|150|160>: channel filter on the FM signal itself (after the modulator): -6 dB at that many
    // kHz from the carrier, or 0 = off (default). Cuts the skirts that set the SM.1268 mask margin; costs some stereo
    // separation at full deviation. 120/125/130 need bitstream B1D0001C or later, 135..160 B1D0001D or later (ERR nobit).
    // Stored.
    if (!strcmp(cmd, "CF")){
        int v = atoi(arg), m = chf_mode(v);
        if (v != 0 && !m){
            tx_str("ERR range\n");
            return;
        }
        if (!has_chf || (m > 3 && has_chf < 2)){
            tx_str("ERR nobit\n");
            return;
        }
        chf_khz = v;
        chf_apply();
        iq_conf_write();
        tx_str("OK\n");
        if (v)
            fprintf(stderr, "   -> channel filter +-%d kHz\n", v);
        else
            fprintf(stderr, "   -> channel filter off\n");
        fflush(stderr);
        return;
    }
    // MG <dB>: mask control - the FPGA keeps the FM signal this many dB below the SM.1268 mask by lowering the gain of the
    // composite for a moment where it would not fit (look-ahead, smooth); 0 = off. 0.5 .. 12 dB, stored. Needs bitstream
    // B1D00023 or later (ERR nobit). MG with a negative value clears the statistics of ?MG.
    if (!strcmp(cmd, "MG")){
        double v = atof(arg);
        if (!has_mask){
            tx_str("ERR nobit\n");
            return;
        }
        if (v < 0.0){
            wr(R_MCTL, (mg_db > 0.0 ? 1u : 0u) | 2u);
            tx_str("OK\n");
            return;
        }
        if (!isfinite(v) || (v != 0.0 && (v < 0.5 || v > 12.0))){
            tx_str("ERR range\n");
            return;
        }
        mg_db = v;
        mask_apply();
        iq_conf_write();
        tx_str("OK\n");
        if (v > 0.0)
            fprintf(stderr, "   -> mask control on, %.1f dB below the mask\n", v);
        else
            fprintf(stderr, "   -> mask control off\n");
        fflush(stderr);
        return;
    }
    // TM <UTC seconds since 1970>[ <local time offset, minutes>]: the date and time. The Pluto has no clock of its own; with a
    // valid time (2025..2099) the DAB transmitter sends it to the radios (FIG 0/10, once a second), without one nothing. The
    // offset (-720..840, a multiple of 30) goes into the DAB layout (FIG 0/9; the radios show UTC + offset): send it with
    // every TM, it changes at the summer/winter time switch. Answers OK or ERR range. Send it after a start and then e.g.
    // once an hour (the Pluto's clock drifts a few seconds a day).
    if (!strcmp(cmd, "TM")){
        char *e;
        long long s = strtoll(arg, &e, 10);
        if (e == arg || s < 1735689600LL || s > 4102444800LL){
            tx_str("ERR range\n");
            return;
        }
        int has_lto = 0;
        long lto = 0;
        if (*e == ' '){
            char *e2;
            lto = strtol(e + 1, &e2, 10);
            if (e2 == e + 1 || *e2 || lto < -720 || lto > 840 || lto % 30){
                tx_str("ERR range\n");
                return;
            }
            has_lto = 1;
        } else if (*e){
            tx_str("ERR range\n");
            return;
        }
        struct timeval tv = { .tv_sec = (time_t)s, .tv_usec = 0 };
        time_t before = time(NULL);
        if (settimeofday(&tv, NULL) != 0){
            tx_str("ERR io\n");
            return;
        }
        if (llabs((long long)before - s) > 2){
            fprintf(stderr, "   -> clock set to %lld (was %lld)\n", s, (long long)before);
            fflush(stderr);
        }
        if (has_lto && lto / 30 != dmux.lto){
            mux_conf c = dmux;
            c.lto = (int)(lto / 30);
            if (dab_mux_store(&c)){
                tx_str("ERR io\n");
                return;
            }
        }
        tx_str("OK\n");
        return;
    }
    // CT <0|1>: recalibrate (and null) automatically when the die temperature has drifted by 8 degC since the last
    // calibration. Default 0: calibration only on a tune, on opening the transmitter and on CAL. Stored.
    // ?CT -> ct=<0|1> dt=<drift since the last calibration, degC>.
    if (!strcmp(cmd, "CT")){
        cal_temp_auto = atoi(arg) ? 1 : 0;
        cal_drift = 0;
        iq_conf_write();
        tx_str("OK\n");
        return;
    }
    // NULLRX <1|2>: the receiver of the nulling (2 = coupler on TX1 into RX2, 1 = cable TX1 -> RX1)
    if (!strcmp(cmd, "NULLRX")){
        int v = atoi(arg);
        if (v != 1 && v != 2){
            tx_str("ERR range\n");
            return;
        }
        null_rx = v;
        iq_conf_write();
        tx_str("OK\n");
        return;
    }
    if (!strcmp(cmd, "NULLAUTO")){
        null_auto = atoi(arg) ? 1 : 0;
        iq_conf_write();
        tx_str("OK\n");
        return;
    }
    // J <secs> [pct]: start an impulse measurement (the mask monitor is paused). Meanwhile the Pico puts one impulse per
    // second in the I2S stream (silence or pilot only around it, impulse above <pct> % of full scale, default 12 %).
    // Duration 5..600 s. Result: /tmp/pluto_ir.csv.
    if (!strcmp(cmd, "J")){
        double secs = atof(arg);
        double pct = 12.0;
        {
            const char *sp = strchr(arg, ' ');
            if (sp)
                pct = atof(sp + 1);
        }
        if (secs < 5.0 || secs > 600.0 || pct < 1.0 || pct > 90.0 || !isfinite(secs) || !isfinite(pct)){
            tx_str("ERR range\n");
            return;
        }
        if (tx_off || last_f <= 0){
            tx_str("ERR off\n");
            return;
        }
        if (ir_pid > 0 || cal_hold || cal_pending || cal_pid > 0){
            tx_str("ERR busy\n");
            return;
        }
        if (access(MASKBIN, X_OK) != 0){
            tx_str("ERR nomask\n");
            return;
        }
        tx_str("OK\n");
        ir_kind = 1;
        {
            FILE *hf = fopen("/tmp/skypluto.hold", "w");
            if (hf){
                fputs("ir\n", hf);
                fclose(hf);
            }
        }
        // stop a running mask measurement: the RX chain is for the impulse measurement
        if (m_pid > 0)
            measure_finish();
        wr(R_IMPT, (uint32_t)(pct / 100.0 * 8388608.0));
        wr(R_IMPC, 1);
        char a1[32], a2[16];
        snprintf(a1, sizeof a1, "%lld", last_f);
        snprintf(a2, sizeof a2, "%.1f", secs + 3.0);
        unlink("/tmp/pluto_ir.csv");
        pid_t p = fork();
        if (p == 0){
            execl(MASKBIN, MASKBIN, "--ir", a1, "2", "A_BALANCED", a2, "/tmp/pluto_ir.csv", (char *)NULL);
            _exit(127);
        }
        if (p < 0){
            ir_finish();
            ir_rc = 99;
            return;
        }
        ir_pid = p;
        ir_t0 = mono();
        ir_secs = secs;
        ir_rc = -1;
        fprintf(stderr, "   -> impulse measurement started (%.0f s, threshold %.0f %%)\n", secs, pct);
        fflush(stderr);
        return;
    }
    // Y <secs>: LO leakage / fine spectrum of the own transmission (TX2 twin -> RX2): per 0.5 s window the strongest tone, the
    // level of the carrier bin (dBc) and absolute levels; fine spectrum (+-150 kHz, RBW 94 Hz) of the window with the deepest
    // carrier and of the first window. Duration 5..600 s. Files: /tmp/pluto_lo_sweep.csv, _null.csv, _ref.csv. Status: ?Y.
    if (!strcmp(cmd, "Y")){
        double secs = atof(arg);
        if (secs < 5.0 || secs > 600.0 || !isfinite(secs)){
            tx_str("ERR range\n");
            return;
        }
        if (tx_off || last_f <= 0){
            tx_str("ERR off\n");
            return;
        }
        if (ir_pid > 0 || cal_hold || cal_pending || cal_pid > 0){
            tx_str("ERR busy\n");
            return;
        }
        if (access(MASKBIN, X_OK) != 0){
            tx_str("ERR nomask\n");
            return;
        }
        tx_str("OK\n");
        ir_kind = 2;
        {
            FILE *hf = fopen("/tmp/skypluto.hold", "w");
            if (hf){
                fputs("lo\n", hf);
                fclose(hf);
            }
        }
        if (m_pid > 0)
            measure_finish();
        char a1[32], a2[16];
        snprintf(a1, sizeof a1, "%lld", last_f);
        snprintf(a2, sizeof a2, "%.1f", secs);
        unlink("/tmp/pluto_lo_sweep.csv");
        pid_t p = fork();
        if (p == 0){
            execl(MASKBIN, MASKBIN, "--lo", a1, "2", "A_BALANCED", a2, "/tmp/pluto_lo", (char *)NULL);
            _exit(127);
        }
        if (p < 0){
            ir_finish();
            ir_rc = 99;
            return;
        }
        ir_pid = p;
        ir_t0 = mono();
        ir_secs = secs;
        ir_rc = -1;
        fprintf(stderr, "   -> LO/spectrum measurement started (%.0f s)\n", secs);
        fflush(stderr);
        return;
    }
    // Z <secs>: write out the demodulated MPX (192 kHz, float32 kHz deviation) of the own transmission (TX2 twin -> RX2), windows
    // of 0.5 s with a tone label per window (for stereo linearity: the Pico decodes the 38 kHz subcarrier itself). 5..300 s.
    // Files /tmp/pluto_mpx.f32 + _index.csv. Status: ?Z.
    if (!strcmp(cmd, "Z")){
        double secs = atof(arg);
        if (secs < 5.0 || secs > 300.0 || !isfinite(secs)){
            tx_str("ERR range\n");
            return;
        }
        if (tx_off || last_f <= 0){
            tx_str("ERR off\n");
            return;
        }
        if (ir_pid > 0 || cal_hold || cal_pending || cal_pid > 0){
            tx_str("ERR busy\n");
            return;
        }
        if (access(MASKBIN, X_OK) != 0){
            tx_str("ERR nomask\n");
            return;
        }
        tx_str("OK\n");
        ir_kind = 3;
        {
            FILE *hf = fopen("/tmp/skypluto.hold", "w");
            if (hf){
                fputs("mpx\n", hf);
                fclose(hf);
            }
        }
        if (m_pid > 0)
            measure_finish();
        char a1[32], a2[16];
        snprintf(a1, sizeof a1, "%lld", last_f);
        snprintf(a2, sizeof a2, "%.1f", secs);
        unlink("/tmp/pluto_mpx.f32");
        unlink("/tmp/pluto_mpx_index.csv");
        pid_t p = fork();
        if (p == 0){
            execl(MASKBIN, MASKBIN, "--mpx", a1, "2", "A_BALANCED", a2, "/tmp/pluto_mpx", (char *)NULL);
            _exit(127);
        }
        if (p < 0){
            ir_finish();
            ir_rc = 99;
            return;
        }
        ir_pid = p;
        ir_t0 = mono();
        ir_secs = secs;
        ir_rc = -1;
        fprintf(stderr, "   -> MPX recording started (%.0f s)\n", secs);
        fflush(stderr);
        return;
    }
    // Q <dB>: attenuation of the external attenuator between the transmitter output and RX1 (0..120 dB, stored).
    // QK <dBm>: calibrate: the power at the transmitter output is NOW <dBm> (-60..+60) -> cal is set so that the meter shows
    // that (requires a valid measurement). QM <0|1>: power meter off / on (stored). ?O returns the measurement.
    // Measurement only: nothing is controlled with it.
    if (!strcmp(cmd, "Q")){
        char *e;
        double v = strtod(arg, &e);
        if (e == arg || !isfinite(v) || v < 0.0 || v > 120.0){
            tx_str("ERR range\n");
            return;
        }
        pw_att = v;
        pw_conf_write();
        tx_str("OK\n");
        return;
    }
    // QG <gain|A>: hold the RX1 gain at <gain> dB (0..70), or A = automatic range switching again (not stored).
    if (!strcmp(cmd, "QG")){
        if (arg[0] == 'A' || arg[0] == 'a'){
            pw_man = -1;
            tx_str("OK\n");
            return;
        }
        char *e;
        double v = strtod(arg, &e);
        if (e == arg || !isfinite(v) || v < 0.0 || v > 70.0){
            tx_str("ERR range\n");
            return;
        }
        pw_man = (int)(v + 0.5);
        pw_set_gain(pw_man);
        tx_str("OK\n");
        return;
    }
    if (!strcmp(cmd, "QM")){
        int on = atoi(arg) ? 1 : 0;
        pw_en = on;
        pw_conf_write();
        pw_inited = 0;
        pw_ring_n = 0;
        tx_str("OK\n");
        return;
    }
    if (!strcmp(cmd, "QK")){
        char *e;
        double known = strtod(arg, &e);
        if (e == arg || !isfinite(known) || known < -60.0 || known > 60.0){
            tx_str("ERR range\n");
            return;
        }
        if (!pw_en || pw_p <= 0.0 || mono() - pw_t > 3.0 || pw_p < 1.0e4 || pw_p > 1.6e6){
            tx_str("ERR nosig\n");
            return;
        }
        // calibrate only on a settled reading (5 captures at this gain, spread <= 0.5 dB)
        if (pw_ring_n < 5 || pw_spread > 0.5){
            tx_str("ERR unstable\n");
            return;
        }
        // measurement without cal, at the transmitter output
        double base = pw_in_dbm() - pw_cal + pw_att;
        pw_cal = known - base;
        pw_conf_write();
        tx_str("OK\n");
        fprintf(stderr, "   -> power meter calibrated: cal %.2f dB (known %.2f dBm)\n", pw_cal, known);
        fflush(stderr);
        return;
    }
    // TB <kHz>: analog TX bandwidth of the AD9361, 600..18000 (default 1600; 18000 = the driver's own default). Stored;
    // recalibrates when the transmitter is open (the I/Q balance depends on it). ?TB: see the queries.
    if (!strcmp(cmd, "TB")){
        int v = atoi(arg);
        if (v < 600 || v > 18000){
            tx_str("ERR range\n");
            return;
        }
        if (ir_pid > 0){
            tx_str("ERR busy\n");
            return;
        }
        int changed = (v != tx_bw_khz);
        tx_bw_khz = v;
        txbw_apply();
        iq_conf_write();
        tx_str("OK\n");
        fprintf(stderr, "   -> TX bandwidth %d kHz%s\n", v, changed && !tx_off ? ", recalibrating" : "");
        fflush(stderr);
        if (changed && !tx_off && last_f > 0 && !cal_pending && cal_pid <= 0){
            if (!cal_hold)
                cal_hold_t = mono();
            cal_hold = 1;
            cal_pending = 1;
            cal_due = mono();
            cal_failed = 0;
            cal_fail = 0;
            cal_force = 1;
        }
        return;
    }
    // M FM | M DAB: the mode (see DAB above). ERR nobit = bitstream without DAB, ERR nodab = the program is missing.
    if (!strcmp(cmd, "M")){
        if (!strcmp(arg, "FM")){
            if (dab_mode){
                dab_mode = 0;
                dab_stop();
                dab_drm = 0;
                if (dab_tb_fm > 0)
                    tb_set_now(dab_tb_fm);
                alc_reset(ALC_SETTLE);
                mask_next = mono() + 4.0;
                // the mask monitor measures on RX2 again: redo its RF DC offset calibration at the next tune even when the
                // LO moved less than 100 MHz (Band III -> Band II is ~70 MHz; the stale DC offset rejected every capture)
                rfdc_lo = 0;
                fprintf(stderr, "   -> FM mode\n");
                fflush(stderr);
            }
            tx_str("OK\n");
            return;
        }
        if (!strcmp(arg, "DAB")){
            if (!has_dab){
                tx_str("ERR nobit\n");
                return;
            }
            if (access(DAB_BIN, X_OK) != 0){
                tx_str("ERR nodab\n");
                return;
            }
            // DAB only in Band III: F <channel> first
            if ((!dab_mode || dab_drm) && (last_f < 174000000LL || last_f > 240000000LL)){
                tx_str("ERR band\n");
                return;
            }
            tx_str("OK\n");
            if (dab_mode && dab_drm){  // from DRM+ to DAB: the other program
                dab_drm = 0;
                dab_stop();
                dab_restarts = 0;
                dab_next = mono();
                fprintf(stderr, "   -> DAB mode (from DRM+)\n");
                fflush(stderr);
                return;
            }
            if (dab_mode)
                return;
            dab_mode = 1;
            dab_restarts = 0;
            dab_next = mono();
            if (m_pid > 0)
                measure_finish();  // the running mask/ALC measurement assumes FM
            dab_tb_fm = tx_bw_khz;
            if (tx_bw_khz < DAB_TB_KHZ)
                tb_set_now(DAB_TB_KHZ);
            fprintf(stderr, "   -> DAB mode\n");
            fflush(stderr);
            return;
        }
        // M DRM: DRM+ (robustness mode E, 100 kHz) from the same I2S audio; carrier 70..6000 MHz (F first), program skypluto-drm.
        // ERR nobit = bitstream without the DMA source (before B1D00027), ERR nodab = the program is missing.
        if (!strcmp(arg, "DRM")){
            if (!has_drm){
                tx_str("ERR nobit\n");
                return;
            }
            if (access(DRM_BIN, X_OK) != 0){
                tx_str("ERR nodab\n");
                return;
            }
            if (last_f < 70000000LL || last_f > 6000000000LL){
                tx_str("ERR band\n");
                return;
            }
            tx_str("OK\n");
            if (dab_mode && dab_drm == 1)
                return;
            if (dab_mode){  // from DAB (or DRM30) to DRM+
                dab_drm = 1;
                dab_stop();
                dab_restarts = 0;
                dab_next = mono();
                fprintf(stderr, "   -> DRM+ mode (from DAB)\n");
                fflush(stderr);
                return;
            }
            dab_drm = 1;
            dab_mode = 1;
            dab_restarts = 0;
            dab_next = mono();
            if (m_pid > 0)
                measure_finish();  // the running mask/ALC measurement assumes FM
            dab_tb_fm = tx_bw_khz;
            if (tx_bw_khz < DAB_TB_KHZ)
                tb_set_now(DAB_TB_KHZ);
            fprintf(stderr, "   -> DRM+ mode\n");
            fflush(stderr);
            return;
        }
        // M DRM30: DRM30 (robustness modes A..D, settings D3M D3O D3Q D3P D3S D3L), program skypluto-drm30; carrier (the DC reference) 70..6000 MHz
        if (!strcmp(arg, "DRM30")){
            if (!has_drm){
                tx_str("ERR nobit\n");
                return;
            }
            if (access(DRM30_BIN, X_OK) != 0){
                tx_str("ERR nodab\n");
                return;
            }
            if (last_f < 70000000LL || last_f > 6000000000LL){
                tx_str("ERR band\n");
                return;
            }
            tx_str("OK\n");
            if (dab_mode && dab_drm == 2)
                return;
            if (dab_mode){  // from DAB or DRM+ to DRM30
                dab_drm = 2;
                dab_stop();
                dab_restarts = 0;
                dab_next = mono();
                fprintf(stderr, "   -> DRM30 mode (from DAB/DRM+)\n");
                fflush(stderr);
                return;
            }
            dab_drm = 2;
            dab_mode = 1;
            dab_restarts = 0;
            dab_next = mono();
            if (m_pid > 0)
                measure_finish();  // the running mask/ALC measurement assumes FM
            dab_tb_fm = tx_bw_khz;
            if (tx_bw_khz < DAB_TB_KHZ)
                tb_set_now(DAB_TB_KHZ);
            fprintf(stderr, "   -> DRM30 mode\n");
            fflush(stderr);
            return;
        }
        tx_str("ERR range\n");
        return;
    }
    // DBR <kbit/s> (32..192, multiple of 8, a multiple of 32 with EEP-B), DSV <service label>, DSI <service id, 4 hex
    // digits>: the service encoded here (ERR nolocal when the layout has none); DEN <ensemble label> (1..16 ASCII
    // characters). They change the layout (stored): labels at once, bitrate and SId through an announced reconfiguration.
    // DCO aac|mp2: its codec, DAB+ (AAC) or DAB (MPEG-1 Layer II, 112/128/160/192 kbit/s; ERR range when the bitrate does
    // not suit it). DLS <text> (up to 128 bytes, UTF-8, further down): its dynamic label.
    // DSH <short label> (1..8 characters of the service label in the same order, '-' = the label's first 8 characters): its
    // short label; send it after DSV, a new DSV label that no longer holds the short label's characters clears it.
    if (!strcmp(cmd, "DBR") || !strcmp(cmd, "DSV") || !strcmp(cmd, "DSI") || !strcmp(cmd, "DEN") || !strcmp(cmd, "DCO") ||
        !strcmp(cmd, "DSH")){
        mux_conf c = dmux;
        int li = mux_local(&c);
        char err[160];
        if (!strcmp(cmd, "DEN")){
            if (!dab_label_ok(arg)){
                tx_str("ERR range\n");
                return;
            }
            snprintf(c.label, sizeof c.label, "%s", arg);
        } else {
            if (li < 0){
                tx_str("ERR nolocal\n");
                return;
            }
            if (!strcmp(cmd, "DBR")){
                int v = atoi(arg);
                if (v < 32 || v > 192 || v % 8){
                    tx_str("ERR range\n");
                    return;
                }
                c.s[li].kbps = v;
            } else if (!strcmp(cmd, "DCO")){
                if (strcmp(arg, "aac") && strcmp(arg, "mp2")){
                    tx_str("ERR range\n");
                    return;
                }
                c.s[li].mp2 = !strcmp(arg, "mp2");
            } else if (!strcmp(cmd, "DSV")){
                if (!dab_label_ok(arg)){
                    tx_str("ERR range\n");
                    return;
                }
                snprintf(c.s[li].label, sizeof c.s[li].label, "%s", arg);
                if (dab_short_flags(c.s[li].label, c.s[li].sname) < 0)
                    c.s[li].sname[0] = 0;  // the old short label does not fit the new label: back to the first 8 characters
            } else if (!strcmp(cmd, "DSH")){
                if (strlen(arg) > DAB_SHORT_MAX){
                    tx_str("ERR range\n");
                    return;
                }
                snprintf(c.s[li].sname, sizeof c.s[li].sname, "%s", strcmp(arg, "-") ? arg : "");
            } else {
                char *e;
                unsigned long v = strtoul(arg, &e, 16);
                if (e == arg || *e || strlen(arg) != 4 || v == 0){
                    tx_str("ERR range\n");
                    return;
                }
                c.s[li].sid = (unsigned)v;
            }
        }
        // e.g. the bitrate no longer fits (CU) or the SId is taken
        char txt[4096];
        if (mux_format(&c, txt, sizeof txt) < 0 || mux_parse(txt, &c, err, sizeof err)){
            tx_str("ERR range\n");
            return;
        }
        if (!memcmp(&c, &dmux, sizeof c)){
            tx_str("OK\n");
            return;
        }
        tx_str(dab_mux_store(&c) ? "ERR io\n" : "OK\n");
        return;
    }
    // The rest of the layout over the serial line (the web interface edits the same file):
    //   DSS 0|1              slideshow flag (FIG 0/13) of the service encoded here
    //   DPR <1A..4A|1B..4B>  its protection
    //   DEI <hex>            ensemble identifier
    //   DSN <s>              seconds between two slides (5..3600)
    //   MXA <svc>            add a service
    //   MXS <n> <svc>        replace service n
    //   MXD <n>              remove service n
    //   DPT <0..31>          programme type (FIG 0/17) of the service encoded here, 0 = none; on the air without a reconfiguration
    // <svc> = source;SId;label;kbit/s;protection;slideshow[;codec[;pty[;short]]] as in ?MUX (source i2s, tone:<Hz> or zmq:<port>).
    // A ZeroMQ service keeps the bitrate its sender uses; for zmq: the kbit/s and codec may be '-' (from the stream: until
    // data arrives the stored bitrate of that port, or 96 for a new port; the codec of a ZeroMQ service is always DAB+).
    // A change of only labels, slideshow flags or programme types goes on the air without a reconfiguration.
    // Answers OK, or ERR range when the result would not be a valid layout (CU, SId taken, two local services,
    // bitrate/codec ...).
    // Slides over the serial line (the encoder keeps a copy and puts it back; works in FM and DAB mode):
    //   SLR <n> <off> [<max>]              -> d=<base64 of up to max (192) bytes of slide n from off>#hh (CRC-8 as the lines
    //                                         from the encoder); d=#hh (no data) at the end
    //   SLB <n> <size> <crc32 hex> <jpg|png> start writing slide n -> OK / ERR full (no room) / ERR size / ERR range
    //   SLW <off> <base64, up to 192 bytes>  the next piece -> OK / ERR off (wrong offset, too long, or no transfer)
    //   SLE                                 -> OK when all bytes are there and the CRC-32 matches (then the slide is stored
    //                                          as a whole, with a new generation) / ERR crc / ERR size / ERR off
    //   SLD <n>                             -> OK (slide n removed)
    // A transfer without SLW for 10 s is dropped.
    if (!strcmp(cmd, "SLR") || !strcmp(cmd, "SLB") || !strcmp(cmd, "SLW") || !strcmp(cmd, "SLE") || !strcmp(cmd, "SLD")){
        static uint8_t xb[SLS_ONE];
        static int x_n = 0, x_size = 0, x_got = 0, x_png = 0;
        static unsigned x_crc = 0;
        static double x_t = 0;
        static const char b64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
        if (x_n && mono() - x_t > 10.0)
            x_n = 0;  // abandoned
        if (!strcmp(cmd, "SLR")){
            int n = 0, mx = 192;
            long off = -1;
            int na = sscanf(arg, "%d %ld %d", &n, &off, &mx);
            if (na < 2 || n < 1 || n > 8 || off < 0 || mx < 1 || mx > 192){
                tx_str("ERR range\n");
                return;
            }
            const char *e = NULL;
            long sz = sls_size(n, &e);
            uint8_t d[192];
            size_t m = 0;
            if (sz > 0 && off < sz){
                char fn[64];
                snprintf(fn, sizeof fn, "%s/%d.%s", DAB_SLS, n, e);
                FILE *f = fopen(fn, "rb");
                if (f){
                    if (fseek(f, off, SEEK_SET) == 0)
                        m = fread(d, 1, (size_t)mx, f);
                    fclose(f);
                }
            }
            char o[2 + 256 + 5];
            int k = 0;
            o[k++] = 'd';
            o[k++] = '=';
            for (size_t i = 0; i < m; i += 3){
                unsigned v = (unsigned)d[i] << 16 | (i + 1 < m ? (unsigned)d[i + 1] << 8 : 0) | (i + 2 < m ? d[i + 2] : 0);
                o[k++] = b64[(v >> 18) & 63];
                o[k++] = b64[(v >> 12) & 63];
                o[k++] = i + 1 < m ? b64[(v >> 6) & 63] : '=';
                o[k++] = i + 2 < m ? b64[v & 63] : '=';
            }
            // with the same check sum as the encoder's lines: #hh = CRC-8/SMBUS of everything before the '#'
            o[k] = 0;
            snprintf(o + k, sizeof o - (size_t)k, "#%02X\n", crc8_line(o, o + k));
            tx_str(o);
            return;
        }
        if (!strcmp(cmd, "SLD")){
            char *e;
            long n = strtol(arg, &e, 10);
            if (e == arg || *e || n < 1 || n > 8){
                tx_str("ERR range\n");
                return;
            }
            sls_delete((int)n);
            tx_str("OK\n");
            return;
        }
        if (!strcmp(cmd, "SLB")){
            int n = 0, size = 0;
            char crcs[16] = "", ty[8] = "";
            if (sscanf(arg, "%d %d %15s %7s", &n, &size, crcs, ty) != 4 || n < 1 || n > 8 ||
                (strcmp(ty, "jpg") && strcmp(ty, "png"))){
                tx_str("ERR range\n");
                return;
            }
            if (size < 8 || size > SLS_ONE){
                tx_str("ERR size\n");
                return;
            }
            long others = 0;
            for (int i = 1; i <= 8; i++)
                if (i != n)
                    others += sls_size(i, NULL);
            long fr = fs_free("/mnt/jffs2");
            if (others + size > SLS_ALL || (fr >= 0 && fr + sls_size(n, NULL) - size < SLS_KEEP)){
                tx_str("ERR full\n");
                return;
            }
            x_n = n;
            x_size = size;
            x_got = 0;
            x_png = !strcmp(ty, "png");
            x_crc = (unsigned)strtoul(crcs, NULL, 16);
            x_t = mono();
            tx_str("OK\n");
            return;
        }
        if (!strcmp(cmd, "SLW")){
            char *e;
            long off = strtol(arg, &e, 10);
            if (!x_n || e == arg || *e != ' ' || off != x_got){
                tx_str("ERR off\n");
                return;
            }
            const char *s = e + 1;
            uint8_t d[192];
            int m = 0, bits = 0;
            unsigned acc = 0;
            for (; *s && *s != '='; s++){
                const char *q = strchr(b64, *s);
                if (!q || m >= (int)sizeof d){
                    tx_str("ERR off\n");
                    return;
                }
                acc = (acc << 6) | (unsigned)(q - b64);
                bits += 6;
                if (bits >= 8){
                    bits -= 8;
                    d[m++] = (uint8_t)(acc >> bits);
                }
            }
            if (x_got + m > x_size){
                tx_str("ERR off\n");
                return;
            }
            memcpy(xb + x_got, d, (size_t)m);
            x_got += m;
            x_t = mono();
            tx_str("OK\n");
            return;
        }
        // SLE
        if (!x_n){
            tx_str("ERR off\n");
            return;
        }
        int n = x_n;
        x_n = 0;
        if (x_got != x_size){
            tx_str("ERR size\n");
            return;
        }
        if (crc32_buf(0, xb, (size_t)x_size) != x_crc){
            tx_str("ERR crc\n");
            return;
        }
        int png = x_size > 8 && !memcmp(xb, "\x89PNG\r\n\x1a\n", 8);
        if (png != x_png){
            tx_str("ERR range\n");
            return;
        }
        const char *why = sls_store(n, xb, x_size);
        if (why){
            fprintf(stderr, "   !! slide %d over the serial line: %s\n", n, why);
            fflush(stderr);
            tx_str(strstr(why, "room") || strstr(why, "exceed") ? "ERR full\n" : "ERR range\n");
            return;
        }
        fprintf(stderr, "   -> slide %d stored over the serial line (%d bytes)\n", n, x_size);
        fflush(stderr);
        tx_str("OK\n");
        return;
    }
    if (!strcmp(cmd, "DSN")){
        int v = atoi(arg);
        const char *r = (v >= 5 && v <= 3600) ? sls_set_interval(v) : "range";
        tx_str(r ? "ERR range\n" : "OK\n");
        return;
    }
    if (!strcmp(cmd, "DSS") || !strcmp(cmd, "DPR") || !strcmp(cmd, "DEI") || !strcmp(cmd, "DPT") || !strcmp(cmd, "MXA") ||
        !strcmp(cmd, "MXS") || !strcmp(cmd, "MXD")){
        char txt[4096], nt[4300], err[160];
        mux_conf c;
        if (mux_format(&dmux, txt, sizeof txt) < 0){
            tx_str("ERR range\n");
            return;
        }
        if (!strcmp(cmd, "DSS") || !strcmp(cmd, "DPR") || !strcmp(cmd, "DEI") || !strcmp(cmd, "DPT")){
            c = dmux;
            int li = mux_local(&c);
            if (!strcmp(cmd, "DEI")){
                char *e;
                unsigned long v = strtoul(arg, &e, 16);
                if (e == arg || *e || strlen(arg) != 4 || !v){
                    tx_str("ERR range\n");
                    return;
                }
                c.eid = (unsigned)v;
            } else if (li < 0){
                tx_str("ERR nolocal\n");
                return;
            } else if (!strcmp(cmd, "DSS")){
                if (strcmp(arg, "0") && strcmp(arg, "1")){
                    tx_str("ERR range\n");
                    return;
                }
                c.s[li].sls = arg[0] == '1';
            } else if (!strcmp(cmd, "DPT")){
                char *e;
                long v = strtol(arg, &e, 10);
                if (e == arg || *e || v < 0 || v > 31){
                    tx_str("ERR range\n");
                    return;
                }
                c.s[li].pty = (int)v;
            } else {
                static const char *const pr[9] = { "", "1A", "2A", "3A", "4A", "1B", "2B", "3B", "4B" };
                int p = 0;
                for (int k = 1; k <= 8; k++)
                    if (!strcasecmp(arg, pr[k]))
                        p = k;
                if (!p){
                    tx_str("ERR range\n");
                    return;
                }
                c.s[li].prot = p;
            }
            if (mux_format(&c, nt, sizeof nt) < 0){
                tx_str("ERR range\n");
                return;
            }
        } else {
            // edit the layout text: the service lines are numbered from 1
            int n = 0;
            const char *spec = arg;
            if (strcmp(cmd, "MXA")){
                n = atoi(arg);
                spec = strchr(arg, ' ');
                spec = spec ? spec + 1 : "";
                if (n < 1 || n > dmux.n){
                    tx_str("ERR range\n");
                    return;
                }
            }
            if (strcmp(cmd, "MXD") && (!*spec || strchr(spec, '\n') || strchr(spec, '|'))){
                tx_str("ERR range\n");
                return;
            }
            // zmq:<port> with kbit/s '-' or empty: the bitrate stored for that port, or 96 for a new one (the stream's own
            // bitrate takes over when its data arrives, see dab_follow_streams)
            char spec2[200];
            if (strcmp(cmd, "MXD") && !strncmp(spec, "zmq:", 4) && strlen(spec) < sizeof spec2 - 8){
                const char *f3 = spec;
                for (int f = 0; f < 3 && f3; f++){
                    f3 = strchr(f3, ';');
                    if (f3)
                        f3++;
                }
                if (f3 && (*f3 == ';' || (f3[0] == '-' && (f3[1] == ';' || !f3[1])))){
                    int port = atoi(spec + 4), kb = 96;
                    for (int j = 0; j < dmux.n; j++)
                        if (dmux.s[j].src == MUX_SRC_ZMQ && dmux.s[j].port == port)
                            kb = dmux.s[j].kbps;
                    const char *rest = (*f3 == '-') ? f3 + 1 : f3;
                    snprintf(spec2, sizeof spec2, "%.*s%d%s", (int)(f3 - spec), spec, kb, rest);
                    spec = spec2;
                }
            }
            int k = 0, svc = 0;
            nt[0] = 0;
            for (const char *p = txt; *p;){
                const char *e = strchr(p, '\n');
                size_t len = e ? (size_t)(e - p) + 1 : strlen(p);
                int is_svc = !strncmp(p, "svc=", 4);
                if (is_svc)
                    svc++;
                if (is_svc && svc == n && !strcmp(cmd, "MXS"))
                    k += snprintf(nt + k, sizeof nt - (size_t)k, "svc=%s\n", spec);
                else if (!(is_svc && svc == n && !strcmp(cmd, "MXD")))
                    k += snprintf(nt + k, sizeof nt - (size_t)k, "%.*s", (int)len, p);
                p += len;
            }
            if (!strcmp(cmd, "MXA"))
                k += snprintf(nt + k, sizeof nt - (size_t)k, "svc=%s\n", spec);
        }
        if (mux_parse(nt, &c, err, sizeof err)){
            fprintf(stderr, "   !! %s %s: %s\n", cmd, arg, err);
            fflush(stderr);
            tx_str("ERR range\n");
            return;
        }
        // MXS without the short field keeps the short label of the replaced service as long as the new label still holds it
        // ('-' in the field means automatic)
        if (!strcmp(cmd, "MXS")){
            const char *sp = strchr(arg, ' ');
            int semis = 0;
            for (const char *q = sp ? sp : ""; *q; q++)
                semis += *q == ';';
            int n = atoi(arg);
            if (semis < 8 && n >= 1 && n <= c.n && n <= dmux.n && !c.s[n - 1].sname[0] &&
                dab_short_flags(c.s[n - 1].label, dmux.s[n - 1].sname) >= 0)
                snprintf(c.s[n - 1].sname, sizeof c.s[n - 1].sname, "%s", dmux.s[n - 1].sname);
        }
        // a ZeroMQ service keeps the bitrate its sender uses (as stored); a new port starts with the given one
        for (int i = 0; i < c.n; i++)
            if (c.s[i].src == MUX_SRC_ZMQ)
                for (int j = 0; j < dmux.n; j++)
                    if (dmux.s[j].src == MUX_SRC_ZMQ && dmux.s[j].port == c.s[i].port){
                        c.s[i].kbps = dmux.s[j].kbps;
                        if (c.s[i].prot > 4 && c.s[i].kbps % 32)
                            c.s[i].prot -= 4;
                    }
        if (mux_format(&c, txt, sizeof txt) < 0 || mux_parse(txt, &c, err, sizeof err)){
            tx_str("ERR range\n");
            return;
        }
        if (!memcmp(&c, &dmux, sizeof c)){
            tx_str("OK\n");
            return;
        }
        tx_str(dab_mux_store(&c) ? "ERR io\n" : "OK\n");
        return;
    }
    // DTN <Hz>: test tone (left Hz, right 1.5 x Hz, -12 dBFS) instead of the I2S input, 0 = I2S (default); restarts the
    // multiplex
    if (!strcmp(cmd, "DTN")){
        int v = atoi(arg);
        if (v < 0 || v > 10000){
            tx_str("ERR range\n");
            return;
        }
        tx_str("OK\n");
        if (v != dab_tone){
            dab_tone = v;
            dab_restart();
        }
        return;
    }
    // DEDI <address>|off: DAB from an external multiplexer over EDI/TCP (ETSI TS 102 693) instead of the layout, stored in DAB_EDI_CONF;
    // the running DAB program restarts for a change. tcp://host:port connects to the multiplexer (ODR-DabMux listens), tcp://:port or
    // just a port waits for it. While it is on, the layout, DLS, slides and EPG commands have no effect on the air. ?DEDI: src=<address>|off;
    // the program's status line (?DAB) then has edi=<connected>/<frames>/<waiting>/<dropped>/<repeated>/<empty>/<bad CRC>/<jumps>/<peer>
    if (!strcmp(cmd, "DEDI")){
        if (!has_dab){
            tx_str("ERR nobit\n");
            return;
        }
        char v[96];
        snprintf(v, sizeof v, "%s", arg);
        if (!strcmp(v, "off"))
            v[0] = 0;
        else if (!dab_edi_valid(v)){
            tx_str("ERR range\n");
            return;
        }
        if (!strcmp(v, dab_edi)){
            tx_str("OK\n");
            return;
        }
        char old[96];
        snprintf(old, sizeof old, "%s", dab_edi);
        snprintf(dab_edi, sizeof dab_edi, "%s", v);
        if (dab_edi_save() != 0){
            snprintf(dab_edi, sizeof dab_edi, "%s", old);
            tx_str("ERR io\n");
            return;
        }
        tx_str("OK\n");
        if (dab_mode && !dab_drm)
            dab_restart();
        return;
    }
    // DRM+ settings (bitstream B1D00027 and later), stored in DRM_CONF; the running program restarts for a change:
    //   DRQ 4|16     MSC constellation          DRP 0..3   protection level (more robust, less capacity, at 0)
    //   DRA 1|2      audio mono or stereo       DRL 0..15  language of the service (table 18)
    // The programme type is the layout's (DPT), the label DSV, the service identifier 0xE0 + DSI. ?DRM: q= p= a= l= pt= sid= kbps=
    if (!strcmp(cmd, "DRQ") || !strcmp(cmd, "DRP") || !strcmp(cmd, "DRA") || !strcmp(cmd, "DRL")){
        if (!has_drm){
            tx_str("ERR nobit\n");
            return;
        }
        char *e;
        long v = strtol(arg, &e, 10);
        const int bad = e == arg || *e || (!strcmp(cmd, "DRQ") && v != 4 && v != 16) || (!strcmp(cmd, "DRP") && (v < 0 || v > 3)) ||
                        (!strcmp(cmd, "DRA") && v != 1 && v != 2) || (!strcmp(cmd, "DRL") && (v < 0 || v > 15));
        if (bad){
            tx_str("ERR range\n");
            return;
        }
        int *dst = !strcmp(cmd, "DRQ") ? &drm_q : !strcmp(cmd, "DRP") ? &drm_p : !strcmp(cmd, "DRA") ? &drm_ch : &drm_lang;
        if (*dst == (int)v){
            tx_str("OK\n");
            return;
        }
        *dst = (int)v;
        if (drm_conf_save() != 0){
            tx_str("ERR io\n");
            return;
        }
        tx_str("OK\n");
        if (dab_mode && dab_drm)
            dab_restart();
        return;
    }
    // D3H 0|1: use the HE-AAC add-on (AAC + SBR) for DRM30 when it is installed (default 1); the running program restarts for a change.
    // ?D3H: h=<setting> addon=<1 if the add-on is there>. The ?DAB status line of DRM30 has he=1 while it runs.
    if (!strcmp(cmd, "D3H")){
        if (!has_drm){
            tx_str("ERR nobit\n");
            return;
        }
        if (strcmp(arg, "0") && strcmp(arg, "1")){
            tx_str("ERR range\n");
            return;
        }
        const int v = arg[0] - '0';
        if (v == d3_he){
            tx_str("OK\n");
            return;
        }
        d3_he = v;
        if (d3h_save() != 0){
            tx_str("ERR io\n");
            return;
        }
        tx_str("OK\n");
        if (dab_mode && dab_drm == 2)
            dab_restart();
        return;
    }
    // DRM30 settings, stored in DRM30_CONF; the running program restarts for a change:
    //   D3M A|B|C|D  robustness mode      D3O 0..5  spectrum occupancy (4,5 5 9 10 18 20 kHz; C and D only 3 and 5)
    //   D3Q 16|64    MSC constellation    D3P 0..3  protection level (0..1 for 16-QAM)   D3S 4|16  SDC constellation   D3L 0|1  long interleaving (2 s)
    // The audio (mono or stereo DRA, language DRL, text from DLS, label DSV, programme type DPT) is shared with DRM+. ?D3: m= o= q= p= s= l=
    if (!strcmp(cmd, "D3M") || !strcmp(cmd, "D3O") || !strcmp(cmd, "D3Q") || !strcmp(cmd, "D3P") || !strcmp(cmd, "D3S") || !strcmp(cmd, "D3L")){
        if (!has_drm){
            tx_str("ERR nobit\n");
            return;
        }
        int m = d3_mode, o = d3_occ, q = d3_q, p = d3_p, sq = d3_s, l = d3_l;
        char *e;
        long v = cmd[2] == 'M' ? (arg[0] >= 'A' && arg[0] <= 'D' && !arg[1] ? arg[0] - 'A' : -1) : strtol(arg, &e, 10);
        if (cmd[2] != 'M' && (e == arg || *e))
            v = -1;
        if (v < 0){
            tx_str("ERR range\n");
            return;
        }
        switch (cmd[2]){
        case 'M': m = (int)v; break;
        case 'O': o = (int)v; break;
        case 'Q': q = (int)v; if (q == 16 && p > 1) p = 1; break;
        case 'P': p = (int)v; break;
        case 'S': sq = (int)v; break;
        default: l = (int)v; break;
        }
        if (!d3_valid(m, o, q, p, sq) || l > 1){
            tx_str("ERR range\n");
            return;
        }
        if (m == d3_mode && o == d3_occ && q == d3_q && p == d3_p && sq == d3_s && l == d3_l){
            tx_str("OK\n");
            return;
        }
        d3_mode = m; d3_occ = o; d3_q = q; d3_p = p; d3_s = sq; d3_l = l;
        if (d3_conf_save() != 0){
            tx_str("ERR io\n");
            return;
        }
        tx_str("OK\n");
        if (dab_mode && dab_drm == 2)
            dab_restart();
        return;
    }
    // DLS <text>: dynamic label of the service encoded here (the program reads DAB_DLS)
    if (!strcmp(cmd, "DLS")){
        if (strlen(arg) > 128){
            tx_str("ERR range\n");
            return;
        }
        FILE *df = fopen(DAB_DLS ".new", "w");
        if (!df){
            tx_str("ERR io\n");
            return;
        }
        fprintf(df, "%s\n", arg);
        fclose(df);
        rename(DAB_DLS ".new", DAB_DLS);
        tx_str("OK\n");
        return;
    }
    // CAL: run the TX calibration (LO leakage, image) now, with the output muted (~2 s). Needs an open transmitter (ERR off
    // otherwise) and no J/Y/Z measurement (ERR busy).
    if (!strcmp(cmd, "CAL")){
        if (tx_off || last_f <= 0){
            tx_str("ERR off\n");
            return;
        }
        if (ir_pid > 0){
            tx_str("ERR busy\n");
            return;
        }
        tx_str("OK\n");
        // a calibration is already pending or running: it does exactly this
        if (cal_pending || cal_pid > 0)
            return;
        if (!cal_hold)
            cal_hold_t = mono();
        if (cal_failed && cal_retune < 1)
            cal_retune = 1;  // after a failure the LO may be wrong: retune it as well
        cal_hold = 1;
        cal_pending = 1;
        cal_due = mono();
        cal_failed = 0;
        cal_fail = 0;
        cal_force = 1;
        fprintf(stderr, "   -> CAL: TX calibration on request\n");
        fflush(stderr);
        return;
    }
    // X: restart the mask monitor (clear the 5-min max-hold and statistics: ?W/?N empty, ?M counts from zero).
    if (!strcmp(cmd, "X")){
        mk_n = 0;
        mk_i = 0;
        cmb_conc = 0;
        cmb_n = 0;
        cmb_margin = 0;
        cmb_sho = 0;
        cmb_flo = 0;
        cmb_dev = 0;
        guard_init = 1;
        tx_str("OK\n");
        fprintf(stderr, "   -> mask monitor reset (on request of the Pico)\n");
        fflush(stderr);
        return;
    }
    // P <dBm>: output level setpoint (up to P_MAX_DBM)
    if (!strcmp(cmd, "P") || !strcmp(cmd, "A")){
        double v = atof(arg);
        double dbm = (cmd[0] == 'A') ? DBM_AT_0DB - v : v;  // A = deprecated alias (atten in dB)
        if (!isfinite(dbm) || dbm < DBM_AT_0DB - ATTEN_MAX || dbm > P_MAX_DBM){
            tx_str("ERR range\n");
            return;
        }
        if (fabs(dbm - want_dbm) < 0.01 && applied_a >= 0){  // unchanged
            tx_str("OK\n");
            return;
        }
        tx_str("OK\n");  // reply first, then perform the (slow) atten change
        set_level(dbm);
        return;
    }

    // K <n>: deviation range (kdev): 0 dBFS on the I2S = 0.75 kHz x n (100 = 75 kHz). The Pico is in charge (sends K at
    // every link resync); the conf file only applies as fallback until the first K. Range 10..250. Above 100 only with an
    // active limiter in the bitstream (otherwise ERR nolim: without a limiter an excessive drive could pass unchecked). The
    // limiter ceiling in kHz (ceil_khz) is recomputed at every K, so the FPGA limiter follows kdev automatically.
    if (!strcmp(cmd, "K")){
        int k = atoi(arg);
        if (k < 10 || k > 250){
            tx_str("ERR range\n");
            return;
        }
        if (k > KDEV_FIXED && !lim_present){
            tx_str("ERR nolim\n");
            return;
        }
        tx_str("OK\n");
        if (!kdev_from_pico || k != kdev_cfg){
            kdev_from_pico = 1;
            kdev_cfg = k;
            lim_apply();
            fprintf(stderr, "   -> kdev %d (on request of the Pico; 0 dBFS = %.1f kHz)\n", k, 0.75 * k);
            fflush(stderr);
        }
        return;
    }
    // H <kHz>: ceiling of the FPGA limiter (peak deviation in kHz, dot or comma as decimal), 20..150 (chosen by the user:
    // the menu may also go above the 70 kHz limit of the conf file). The Pico is in charge (sends H at every link resync);
    // ceil_khz from the conf file is only the fallback until the first H. Not stored in the conf file. It is the maximum
    // for the mask protection (guard), which may lower the ceiling below it. ?E ceil= / cmax= return the values.
    if (!strcmp(cmd, "H")){
        char hb[32];
        snprintf(hb, sizeof hb, "%s", arg);
        for (char *c = hb; *c; c++)
            if (*c == ',')
                *c = '.';
        char *e;
        double h = strtod(hb, &e);
        if (e == hb || !isfinite(h) || h < 20.0 || h > 150.0){
            tx_str("ERR range\n");
            return;
        }
        if (!lim_present){
            tx_str("ERR nolim\n");
            return;
        }
        tx_str("OK\n");
        // the same maximum again (a resync) changes nothing: the guard keeps its ceiling
        if (fabs(h - ceil_user) > 0.005 || !ceil_from_pico){
            int first = !ceil_from_pico;
            ceil_from_pico = 1;
            ceil_user = h;
            ceil_tgt = h;
            guard_act = 0;
            guard_t = mono();
            if (ceil_max_khz < h)
                ceil_max_khz = h;
            // lower: at once; higher: ceil_ramp() follows in steps of 0.5 kHz (no gain step)
            if (first || h < ceil_khz){
                ceil_khz = h;
                lim_apply();
            }
            fprintf(stderr, "   -> limiter ceiling %.2f kHz (on request of the Pico)\n", h);
            fflush(stderr);
        }
        return;
    }
    // G <0|1>: mask protection (guard) off / on. On: the daemon lowers the limiter ceiling (H = maximum) as soon as the
    // 5-minute mask margin drops below +3.5 dB and slowly restores it when the margin is ample. Off: the ceiling stays
    // exactly H. ?E shows ceil= (current), cmax= (H) and gd= (on/off/act).
    if (!strcmp(cmd, "G")){
        int on = atoi(arg) ? 1 : 0;
        tx_str("OK\n");
        guard_from_pico = 1;
        if (on != guard_on){
            guard_on = on;
            guard_t = mono();
            if (on)
                guard_init = 1;
            if (!guard_on && guard_act){
                ceil_khz = ceil_user;
                ceil_tgt = ceil_user;
                guard_act = 0;
                lim_apply();
            }
            fprintf(stderr, "   -> mask protection %s (on request)\n", guard_on ? "ON" : "OFF");
            fflush(stderr);
        }
        return;
    }
    // B <0|1>: the FPGA limiter (peak limiting at the mask-derived limit) off / on. The soft fade-in/out on I2S loss stays
    // always on. Without an active limiter in the bitstream (bypassed) -> ERR nolim, so that the Pico can grey out the menu.
    // Off means the Pluto itself has NO mask protection: the Pico limiter (and your ceiling) are then the only ones.
    if (!strcmp(cmd, "B")){
        int on = atoi(arg) ? 1 : 0;
        if (!lim_present){
            tx_str("ERR nolim\n");
            return;
        }
        tx_str("OK\n");
        if (on != lim_user){
            lim_user = on;
            wr(R_LCTRL, (lim_user ? 0x1u : 0x0u) | 0x2u);
            fprintf(stderr, "   -> FPGA limiter %s (on request of the Pico)\n", lim_user ? "ON" : "OFF");
            fflush(stderr);
        }
        return;
    }

    // ---------- obsolete commands: fixed or automatic, so OK and ignore ----------
    if (!strcmp(cmd, "O") || !strcmp(cmd, "L") || !strcmp(cmd, "PT") || !strcmp(cmd, "PB") || !strcmp(cmd, "PE") ||
        !strcmp(cmd, "CE") || !strcmp(cmd, "C")){
        tx_str("OK\n");
        return;
    }
    tx_str("ERR parse\n");
}

// =============================================================================
// Web interface (HTTP on port WEB_PORT): page + JSON API; commands go through the same handle() as the UART
// =============================================================================
#include "web_index.h"
#define WEB_PORT 80
// optional: password=<password>; without file/password the interface is open (like the Pluto itself)
#define WEB_CONF "/mnt/jffs2/skypluto-web.conf"
// one client connection: the request is collected in buf (room for a slide upload) until it is complete
struct wconn {
    int fd;
    double t;  // accept time (a connection is dropped after 5 s)
    int len;
    char buf[SLS_ONE + 4096];
};
static struct wconn wc[4];
static int wfd = -1;  // listening socket
static double w_retry = 0.0;
static char wpass[64] = "";
static char wtok[4][33];  // session tokens of the last 4 logins (cookie plauth=)
static int wtn = 0;
static double wconf_t = -100.0;
static void web_conf_read(void){
    wconf_t = mono();
    wpass[0] = 0;
    FILE *f = fopen(WEB_CONF, "r");
    if (!f)
        return;
    char ln[128];
    while (fgets(ln, sizeof ln, f)){
        if (!strncmp(ln, "password=", 9)){
            snprintf(wpass, sizeof wpass, "%s", ln + 9);
            size_t l = strlen(wpass);
            while (l && (wpass[l - 1] == '\n' || wpass[l - 1] == '\r'))
                wpass[--l] = 0;
        }
    }
    fclose(f);
}
static void web_send(int fd, int code, const char *ctype, const char *body, size_t n, const char *extra){
    char h[320];
    const char *st = code == 200   ? "OK"
                     : code == 400 ? "Bad Request"
                     : code == 401 ? "Unauthorized"
                     : code == 403 ? "Forbidden"
                                   : "Not Found";
    int hl = snprintf(h, sizeof h,
                      "HTTP/1.1 %d %s\r\nContent-Type: %s\r\nContent-Length: %zu\r\n"
                      "Cache-Control: no-store\r\nConnection: close\r\n%s\r\n",
                      code, st, ctype, n, extra ? extra : "");
    // a client that does not read must not stall the main loop (UART replies) for long
    struct timeval tv;
    tv.tv_sec = 0;
    tv.tv_usec = 250000;
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
    int fl = fcntl(fd, F_GETFL);
    fcntl(fd, F_SETFL, fl & ~O_NONBLOCK);
    // SO_SNDTIMEO bounds one send(), not the response: stop after 0.6 s in total
    double t0 = mono();
    send(fd, h, (size_t)hl, MSG_NOSIGNAL);
    size_t o = 0;
    while (o < n && mono() - t0 < 0.6){
        ssize_t w = send(fd, body + o, n - o, MSG_NOSIGNAL);
        if (w <= 0)
            break;
        o += (size_t)w;
    }
}
// execute a command as the UART does and fetch the reply
static const char *web_cmd(const char *c){
    char line[192];
    snprintf(line, sizeof line, "%s", c);
    for (char *p = line; *p; p++)
        if (*p == '\r' || *p == '\n')
            *p = 0;
    cap_len = 0;
    cap_buf[0] = 0;
    out_fd = -2;
    handle(line);
    out_fd = -1;
    while (cap_len && (cap_buf[cap_len - 1] == '\n' || cap_buf[cap_len - 1] == '\r'))
        cap_buf[--cap_len] = 0;
    return cap_buf;
}
static int jadd(char *o, int n, int cap, const char *k, const char *v){  // "k":"v" with escaping
    n += snprintf(o + n, (size_t)(cap - n), "\"%s\":\"", k);
    for (; *v && n < cap - 8; v++){
        if (*v == '"' || *v == '\\')
            o[n++] = '\\';
        if ((unsigned char)*v >= 32)
            o[n++] = *v;
    }
    n += snprintf(o + n, (size_t)(cap - n), "\"");
    return n;
}
static int web_authed(const char *cookie){
    if (!wpass[0])
        return 1;
    if (!cookie)
        return 0;
    const char *p = strstr(cookie, "plauth=");
    if (!p)
        return 0;
    p += 7;
    for (int i = 0; i < wtn; i++)
        if (!strncmp(p, wtok[i], 32))
            return 1;
    return 0;
}
// A request has (partly) arrived: once the headers and body are complete, answer it and close the connection.
static void web_handle(struct wconn *c){
    c->buf[c->len] = 0;
    char *hend = strstr(c->buf, "\r\n\r\n");
    if (!hend){
        return;
    }
    char method[8] = "", path[96] = "";
    sscanf(c->buf, "%7s %95s", method, path);
    int clen = 0;
    {
        const char *p = strcasestr(c->buf, "Content-Length:");
        if (p)
            clen = atoi(p + 15);
    }
    if (clen < 0){
        web_send(c->fd, 400, "text/plain", "bad request", 11, NULL);
        close(c->fd);
        c->fd = -1;
        return;
    }
    char *body = hend + 4;
    int have = c->len - (int)(body - c->buf);
    // the large bodies: a slide upload and the EPG planner
    const int up = !strncmp(path, "/api/sls/", 9) || !strcmp(path, "/api/epg");
    if (up && clen > SLS_ONE){
        web_send(c->fd, 200, "text/plain", "ERR larger than 48 kB", 21, NULL);
        close(c->fd);
        c->fd = -1;
        return;
    }
    if (clen > have)
        return;  // body not complete yet
    if (!up && clen > 1500)
        clen = 1500;  // otherwise a multiplex layout (/api/mux) is the largest body
    body[clen] = 0;
    char cookie[512] = "";
    {
        const char *p = strcasestr(c->buf, "Cookie:");
        if (p){
            p += 7;
            while (*p == ' ')
                p++;
            size_t i = 0;
            while (*p && *p != '\r' && i < sizeof cookie - 1)
                cookie[i++] = *p++;
            cookie[i] = 0;
        }
    }
    int xrw = strcasestr(c->buf, "X-Requested-With: skypluto") != NULL;
    int post = !strcmp(method, "POST");
    if (mono() - wconf_t > 30.0)
        web_conf_read();
    static char out[8192];
    if (!strcmp(method, "GET") && !strcmp(path, "/")){
        web_send(c->fd, 200, "text/html; charset=utf-8", WEB_INDEX, WEB_INDEX_LEN, NULL);
    } else if (post && !strcmp(path, "/login")){
        if (!xrw){
            web_send(c->fd, 403, "text/plain", "no", 2, NULL);
        } else if (!wpass[0] || !strcmp(body, wpass)){
            char tok[33] = "";
            unsigned char r[16];
            memset(r, 0, sizeof r);
            int rok = 0;
            FILE *u = fopen("/dev/urandom", "r");
            if (u){
                rok = fread(r, 1, 16, u) == 16;
                fclose(u);
            }
            if (!rok){  // no entropy: no session
                web_send(c->fd, 403, "text/plain", "no", 2, NULL);
                close(c->fd);
                c->fd = -1;
                return;
            }
            for (int i = 0; i < 16; i++)
                snprintf(tok + 2 * i, 3, "%02x", r[i]);
            if (wtn < 4)
                wtn++;
            for (int i = wtn - 1; i > 0; i--)
                memcpy(wtok[i], wtok[i - 1], 33);
            memcpy(wtok[0], tok, 33);
            char ex[128];
            snprintf(ex, sizeof ex, "Set-Cookie: plauth=%s; Path=/; Max-Age=2592000; HttpOnly; SameSite=Strict\r\n", tok);
            web_send(c->fd, 200, "text/plain", "ok", 2, ex);
        } else
            web_send(c->fd, 403, "text/plain", "no", 2, NULL);
    } else if (!strncmp(path, "/api/", 5)){
        if (!web_authed(cookie)){
            web_send(c->fd, 401, "text/plain", "login", 5, NULL);
        } else if (post && !strcmp(path, "/api/cmd")){
            if (!xrw){
                web_send(c->fd, 403, "text/plain", "no", 2, NULL);
            } else {
                const char *r = web_cmd(body);
                web_send(c->fd, 200, "text/plain; charset=utf-8", r, strlen(r), NULL);
            }
        } else if (!post && !strcmp(path, "/api/state")){
            // the replies of the main queries as one JSON object (keys = query without '?'), plus the bitstream id and the
            // state of the link to the Pico
            static const char *k[] = { "S", "T", "P", "E", "V", "M", "D", "B", "J", "R", "O", "IQ", "NL", "RD", "DAB", "MG" };
            static const char *q[] = { "?S", "?T", "?P", "?E",  "?V",  "?M",  "?D",  "?B",
                                       "?J", "?R", "?O", "?IQ", "?NL", "?RD", "?DAB", "?MG" };
            int n = 0;
            out[n++] = '{';
            for (int i = 0; i < 16; i++){
                n = jadd(out, n, (int)sizeof out, k[i], web_cmd(q[i]));
                out[n++] = ',';
            }
            char idb[16] = "-";
            if (has_dbg){
                snprintf(idb, sizeof idb, "%08X", dbg_rd(12));
            }
            n = jadd(out, n, (int)sizeof out, "id", idb);
            out[n++] = ',';
            n += snprintf(out + n, sizeof out - (size_t)n,
                          "\"link\":{\"age\":%.1f,\"cmds\":%lu,\"boot\":", pico_last_rx < 0 ? -1.0 : mono() - pico_last_rx,
                          pico_cmds);
            {
                char bb[48];
                snprintf(bb, sizeof bb, "%d %s", bs_pct, bs_txt);
                out[n++] = '"';
                for (const char *p = bb; *p && n < (int)sizeof out - 8; p++){
                    if (*p == '"' || *p == '\\')
                        out[n++] = '\\';
                    out[n++] = *p;
                }
                out[n++] = '"';
            }
            n += snprintf(out + n, sizeof out - (size_t)n, "}}");
            web_send(c->fd, 200, "application/json", out, (size_t)n, NULL);
        } else if (!post && !strcmp(path, "/api/mask")){
            int n = 0;
            out[n++] = '{';
            n = jadd(out, n, (int)sizeof out, "L", web_cmd("?L"));
            out[n++] = ',';
            n = jadd(out, n, (int)sizeof out, "W", web_cmd("?W"));
            out[n++] = ',';
            n = jadd(out, n, (int)sizeof out, "N", web_cmd("?N"));
            out[n++] = '}';
            web_send(c->fd, 200, "application/json", out, (size_t)n, NULL);
        } else if (!post && !strcmp(path, "/api/g")){
            int n = 0;
            out[n++] = '{';
            n = jadd(out, n, (int)sizeof out, "G", web_cmd("?G"));
            out[n++] = '}';
            web_send(c->fd, 200, "application/json", out, (size_t)n, NULL);
        } else if (!post && !strcmp(path, "/api/tone")){
            int n = 0;
            out[n++] = '{';
            n = jadd(out, n, (int)sizeof out, "A", web_cmd("?A"));
            out[n++] = '}';
            web_send(c->fd, 200, "application/json", out, (size_t)n, NULL);
        } else if (!post && !strcmp(path, "/api/mux")){
            // the DAB multiplex: GET -> {"mux":"<layout file text>","dab":"<?DAB reply>","has":<0|1>};
            // POST <layout text> -> "OK ..." or "ERR <reason>"
            char txt[4096];
            if (mux_format(&dmux, txt, sizeof txt) < 0)
                txt[0] = 0;
            int n = 0;
            n += snprintf(out + n, sizeof out - (size_t)n, "{\"mux\":\"");
            for (const char *p = txt; *p && n < (int)sizeof out - 600; p++){
                if (*p == '\n'){
                    out[n++] = '\\';
                    out[n++] = 'n';
                } else {
                    if (*p == '"' || *p == '\\')
                        out[n++] = '\\';
                    out[n++] = *p;
                }
            }
            n += snprintf(out + n, sizeof out - (size_t)n, "\",");
            n = jadd(out, n, (int)sizeof out, "dab", web_cmd("?DAB"));
            n += snprintf(out + n, sizeof out - (size_t)n, ",\"has\":%d}", has_dab);
            web_send(c->fd, 200, "application/json", out, (size_t)n, NULL);
        } else if (post && !strcmp(path, "/api/mux")){
            if (!xrw){
                web_send(c->fd, 403, "text/plain", "no", 2, NULL);
            } else {
                mux_conf nc;
                char err[160], r[200];
                int bad = !has_dab;
                if (bad)
                    snprintf(r, sizeof r, "ERR this bitstream has no DAB");
                else if ((bad = mux_parse(body, &nc, err, sizeof err)))
                    snprintf(r, sizeof r, "ERR %s", err);
                else {
                    // a ZeroMQ service keeps the bitrate its sender uses (as in the stored layout); a new port starts with
                    // what was sent
                    for (int i = 0; i < nc.n; i++)
                        if (nc.s[i].src == MUX_SRC_ZMQ)
                            for (int j = 0; j < dmux.n; j++)
                                if (dmux.s[j].src == MUX_SRC_ZMQ && dmux.s[j].port == nc.s[i].port){
                                    nc.s[i].kbps = dmux.s[j].kbps;
                                    if (nc.s[i].prot > 4 && nc.s[i].kbps % 32)
                                        nc.s[i].prot -= 4;
                                }
                    char t2[4096];
                    if ((bad = mux_format(&nc, t2, sizeof t2) < 0 || mux_parse(t2, &nc, err, sizeof err)))
                        snprintf(r, sizeof r, "ERR %s", err);
                }
                if (!bad){
                    if (dab_mux_store(&nc))
                        snprintf(r, sizeof r, "ERR the layout could not be written");
                    else
                        snprintf(r, sizeof r, "OK %d services, %d of 864 CU%s", nc.n, mux_cu_total(&nc),
                                 dab_mode ? "" : " (DAB is off: takes effect with M DAB)");
                }
                web_send(c->fd, 200, "text/plain; charset=utf-8", r, strlen(r), NULL);
            }
        } else if (!post && !strcmp(path, "/api/epg")){
            // the EPG planner: GET -> {"on","lto" (minutes),"clock","today","max","e":[entries],"pv":[programmes of today and
            // tomorrow per service], "msg" (last generation), "nobj", "ver", "has", "dab", "air" (skypluto-dab: spi=...)}
            static char ej[160 * 1024];
            int n = epg_json(&eplan, &dmux, (long long)time(NULL), ej, (int)sizeof ej - 600);
            if (n < 2)
                n = snprintf(ej, sizeof ej, "{\"e\":[],\"pv\":[]}");
            n--;  // the closing brace: the state follows
            char air[48] = "";
            {
                FILE *sf = dab_mode && dab_pid > 0 ? fopen(DAB_STATUS, "r") : NULL;
                char sl[700] = "";
                if (sf){
                    if (!fgets(sl, sizeof sl, sf))
                        sl[0] = 0;
                    fclose(sf);
                }
                const char *s = strstr(sl, " spi=");
                if (s)
                    sscanf(s + 5, "%47s", air);
            }
            n += snprintf(ej + n, sizeof ej - (size_t)n, ",\"nobj\":%d,\"ver\":%u,\"has\":%d,\"dab\":%d,\"air\":\"%s\",", epg_nobj,
                          epg_version, has_dab, dab_mode ? 1 : 0, air);
            n = jadd(ej, n, (int)sizeof ej, "msg", epg_msg);
            ej[n++] = '}';
            web_send(c->fd, 200, "application/json; charset=utf-8", ej, (size_t)n, NULL);
        } else if (post && !strcmp(path, "/api/epg")){
            // POST <planner file text> (dab/src/epg_plan.h) -> "OK ..." or "ERR <reason>"
            if (!xrw){
                web_send(c->fd, 403, "text/plain", "no", 2, NULL);
            } else {
                static epg_plan np;
                char err[200], r[320];
                if (!has_dab)
                    snprintf(r, sizeof r, "ERR this bitstream has no DAB");
                else if (epg_parse(body, &np, err, sizeof err))
                    snprintf(r, sizeof r, "ERR %s", err);
                else if (epg_write(EPG_CONF, &np))
                    snprintf(r, sizeof r, "ERR the planner could not be written");
                else {
                    eplan = np;
                    epg_dirty = 1;
                    epg_poll(mono());
                    snprintf(r, sizeof r, "OK %d programme rules stored; EPG %s", eplan.n, epg_msg);
                }
                web_send(c->fd, 200, "text/plain; charset=utf-8", r, strlen(r), NULL);
            }
        } else if (!strcmp(path, "/api/sls") && !post){
            // the slideshow of the service encoded here: GET /api/sls (list), GET /api/sls/<n> (the image),
            // POST /api/sls/<n> <image> (store), POST /api/sls/<n>/del, POST /api/sls/int <seconds>
            int n = sls_json(out, (int)sizeof out);
            web_send(c->fd, 200, "application/json", out, (size_t)n, NULL);
        } else if (!strncmp(path, "/api/sls/", 9)){
            const char *a = path + 9;
            int n = atoi(a);
            const char *r = NULL;
            char rb[160];
            if (!post && n >= 1 && n <= 8){
                const char *e = NULL;
                long sz = sls_size(n, &e);
                char fn[64];
                snprintf(fn, sizeof fn, "%s/%d.%s", DAB_SLS, n, e ? e : "jpg");
                FILE *f = sz > 0 && sz <= SLS_ONE ? fopen(fn, "rb") : NULL;
                if (!f)
                    web_send(c->fd, 404, "text/plain", "no slide", 8, NULL);
                else {
                    static char ib[SLS_ONE];
                    size_t m = fread(ib, 1, sizeof ib, f);
                    fclose(f);
                    web_send(c->fd, 200, e && !strcmp(e, "png") ? "image/png" : "image/jpeg", ib, m, NULL);
                }
            } else if (!post || !xrw)
                web_send(c->fd, 403, "text/plain", "no", 2, NULL);
            else {
                if (!strncmp(a, "int", 3))
                    r = sls_set_interval(atoi(body));
                else if (n >= 1 && n <= 8 && strstr(a, "/del"))
                    sls_delete(n);
                else
                    r = sls_store(n, (const uint8_t *)body, clen);
                if (r)
                    snprintf(rb, sizeof rb, "ERR %s", r);
                else
                    snprintf(rb, sizeof rb, "OK");
                web_send(c->fd, 200, "text/plain; charset=utf-8", rb, strlen(rb), NULL);
            }
        } else if (!post && !strcmp(path, "/api/ir.csv")){
            FILE *fi = fopen("/tmp/pluto_ir.csv", "r");
            if (!fi)
                web_send(c->fd, 404, "text/plain", "no result", 9, NULL);
            else {
                static char fb[65536];
                size_t m = fread(fb, 1, sizeof fb, fi);
                fclose(fi);
                web_send(c->fd, 200, "text/csv; charset=utf-8", fb, m, NULL);
            }
        } else
            web_send(c->fd, 404, "text/plain", "not found", 9, NULL);
    } else
        web_send(c->fd, 404, "text/plain", "not found", 9, NULL);
    close(c->fd);
    c->fd = -1;
}
// every main loop round: accept new connections and keep reading pending requests (non-blocking)
static void web_poll(void){
    double now = mono();
    if (wfd < 0 && now >= w_retry){
        w_retry = now + 5.0;
        int l = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
        if (l >= 0){
            int one = 1;
            setsockopt(l, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
            struct sockaddr_in sa;
            memset(&sa, 0, sizeof sa);
            sa.sin_family = AF_INET;
            sa.sin_port = htons(WEB_PORT);
            sa.sin_addr.s_addr = htonl(INADDR_ANY);
            if (bind(l, (struct sockaddr *)&sa, sizeof sa) == 0 && listen(l, 4) == 0){
                fcntl(l, F_SETFL, O_NONBLOCK);
                wfd = l;
                web_conf_read();
            } else
                close(l);
        }
    }
    if (wfd < 0)
        return;
    int nc;
    while ((nc = accept4(wfd, NULL, NULL, SOCK_CLOEXEC)) >= 0){
        int slot = -1;
        for (int i = 0; i < 4; i++)
            if (wc[i].fd < 0 || now - wc[i].t > 5.0){
                if (wc[i].fd >= 0)
                    close(wc[i].fd);
                slot = i;
                break;
            }
        if (slot < 0){
            close(nc);
            continue;
        }
        fcntl(nc, F_SETFL, O_NONBLOCK);
        wc[slot].fd = nc;
        wc[slot].t = now;
        wc[slot].len = 0;
    }
    for (int i = 0; i < 4; i++){
        if (wc[i].fd < 0)
            continue;
        ssize_t r = recv(wc[i].fd, wc[i].buf + wc[i].len, sizeof wc[i].buf - 1 - (size_t)wc[i].len, 0);
        if (r > 0){
            wc[i].len += (int)r;
            web_handle(&wc[i]);
        } else if (r == 0 || (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK) || now - wc[i].t > 5.0){
            close(wc[i].fd);
            wc[i].fd = -1;
        } else if (wc[i].len >= (int)sizeof wc[i].buf - 1){
            close(wc[i].fd);
            wc[i].fd = -1;
        }
    }
}

// =============================================================================
// Command-line modes and main loop
// =============================================================================
// Client mode: skypluto-ctl -c "<command>" sends a line to the TCP console of the running daemon and shows the reply (the
// Pluto has no nc).
static int cli_main(const char *cmd){
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    struct sockaddr_in sa;
    memset(&sa, 0, sizeof sa);
    sa.sin_family = AF_INET;
    sa.sin_port = htons(TCP_PORT);
    sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (fd < 0 || connect(fd, (struct sockaddr *)&sa, sizeof sa) != 0){
        fprintf(stderr, "no connection to the daemon (port %d)\n", TCP_PORT);
        return 1;
    }
    char out[256];
    int n = snprintf(out, sizeof out, "%s\n", cmd);
    if (send(fd, out, (size_t)n, MSG_NOSIGNAL) != n)
        return 1;
    struct timeval tv;
    tv.tv_sec = 3;
    tv.tv_usec = 0;
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    char buf[512];
    int o = 0;
    ssize_t r;
    while (o < (int)sizeof buf - 1 && (r = recv(fd, buf + o, sizeof buf - 1 - (size_t)o, 0)) > 0){
        o += (int)r;
        if (buf[o - 1] == '\n')
            break;
    }
    buf[o] = 0;
    fputs(buf, stdout);
    close(fd);
    return o > 0 ? 0 : 2;
}

// Send a one-off boot line without a daemon (from autorun.sh): skypluto-ctl -b "10 Linux gestart"
static int bootmsg_main(const char *arg){
    int pct = atoi(arg);
    const char *t = arg;
    while (*t && *t != ' ')
        t++;
    while (*t == ' ')
        t++;
    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0)
        return 1;
    g_map = mmap(NULL, MAP_LEN, PROT_READ | PROT_WRITE, MAP_SHARED, fd, MAP_BASE);
    if (g_map == MAP_FAILED)
        return 1;
    bs_set(pct < 0 ? 0 : pct > 100 ? 100 : pct, t);
    bs_send();
    return 0;
}

// diagnosis: SIGUSR2 logs 12 s of UART traffic with CLOCK_MONOTONIC times to /tmp/uart_ts.txt ("R <t>" when a line starts
// arriving, "T <t0> <t1> <head>" while the reply is sent), to lay next to skypluto-dab's I2S recording (SIGUSR1).
// The handler only sets a flag; the main loop opens the file.
static volatile sig_atomic_t uts_req = 0;
static FILE *uts = NULL;
static double uts_end = 0;
static void on_usr2(int s){
    (void)s;
    uts_req = 1;
}
int main(int argc, char **argv){
    if (argc >= 3 && !strcmp(argv[1], "-c"))
        return cli_main(argv[2]);
    if (argc >= 3 && !strcmp(argv[1], "-b"))
        return bootmsg_main(argv[2]);
    if (argc >= 4 && !strcmp(argv[1], "--measure"))
        return measure_main(atoll(argv[2]), atoi(argv[3]));

    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0){
        perror("open /dev/mem");
        return 1;
    }
    g_map = mmap(NULL, MAP_LEN, PROT_READ | PROT_WRITE, MAP_SHARED, fd, MAP_BASE);
    if (g_map == MAP_FAILED){
        perror("mmap");
        return 1;
    }
    fprintf(stderr, "skypluto-ctl " SW_VERSION ": WFM magic=%08X (expected 57464D32)\n", rd(R_MAGIC));

    // ---- bitstream features and fixed modulation settings ----
    // the NCO offset a running transmitter has (the register survives a restart of the daemon)
    uint32_t off_hw = rd(R_OFFSET) & 0xFFFFFF;
    lim_probe();  // read-only: has_dbg must be known before the build id is read
    {
        uint32_t id = has_dbg ? dbg_rd(12) : 0;
        has_iq = (id >= 0xB1D00019u && id <= 0xB1D000FFu);
        has_chf = (id >= 0xB1D0001Du && id <= 0xB1D000FFu) ? 2 : (id == 0xB1D0001Cu) ? 1 : 0;
        has_dab = (id >= 0xB1D0001Eu && id <= 0xB1D000FFu);
        has_mask = (id >= 0xB1D00026u && id <= 0xB1D000FFu);
        has_drm = (id >= 0xB1D00027u && id <= 0xB1D000FFu);
    }
    if (has_drm){
        drm_conf_load();
        d3_conf_load();
        d3h_load();
    }
    if (has_dab){
        dab_mux_load();
        epg_load();
        dab_edi_load();
    }
    if (has_dab){  // start in FM (a DAB program of an earlier daemon has ended with it)
        wr(0x64, 0x2);
        usleep(20);
        wr(0x64, 0x0);
    }
    iq_conf_read();
    iq_apply();
    chf_apply();
    mask_apply();
    txbw_apply();  // the TX bandwidth before the first calibration
    pw_conf_read();
    // kdev (from conf, without limiter never > 100) + limiter ceiling
    lim_conf_read();
    lim_probe();
    lim_apply();
    fprintf(stderr, "skypluto-ctl: limiter %s, kdev %d, ceiling %.1f kHz (max %.1f), guard %d\n",
            lim_present ? "present" : (lim_bypass ? "MISSING (bypassed)" : "MISSING"), kdev_cfg, ceil_khz, ceil_max_khz,
            guard_on);
    lim_next = mono() + LIM_POLL;

    // ---- adopt the current chip state (without -q, because -q suppresses output) ----
    // The transmitter starts CLOSED (tx_off = 1): attenuation at maximum and TX-LO off, until the Pico sends a tune (F) (and
    // E is not 0), unless a daemon restart takes over an open transmitter (below).
    {
        char t[64];
        if (read_cmd_line("iio_attr -o -c ad9361-phy voltage0 hardwaregain 2>/dev/null", t, sizeof t) == 0 && t[0]){
            double chip = -atof(t);
            applied_a = (chip >= ATTEN_MUTE - 0.01) ? ATTEN_MUTE : quant(chip - dig_db);  // back to full-scale equivalent
        }
    }
    if (applied_a >= 0){
        nom_a = applied_a;
        want_dbm = DBM_AT_0DB - applied_a;
    }
    if (applied_a >= 0 && applied_a < ATTEN_FLOOR - 0.01){  // chip is (still) above the maximum: bring back
        fprintf(stderr, "skypluto-ctl: atten %.2f < %.2f (P_MAX %.1f dBm) -> begrensd\n", applied_a, ATTEN_FLOOR, P_MAX_DBM);
        nom_a = ATTEN_FLOOR;
        want_dbm = P_MAX_DBM;
        apply_atten(ATTEN_FLOOR);
    }
    // restart of the daemon alone (the file still exists then): take over the open transmitter instead of closing it,
    // otherwise the RF drops out for ~5 s on every update
    {
        long long ff = 0;
        FILE *tf = fopen("/tmp/skypluto-tuned", "r");
        if (tf){
            if (fscanf(tf, "%lld", &ff) != 1)
                ff = 0;
            fclose(tf);
        }
        if (ff >= 70000000LL && applied_a >= 0 && applied_a < ATTEN_MUTE - 1.0){
            last_f = ff;
            tuned = 1;
            want_on = 1;
            tx_off = 0;
            lo_pd = 0;
            {  // the LO is where the running NCO offset says it is
                int32_t inc = (off_hw & 0x800000) ? (int32_t)(off_hw | 0xFF000000u) : (int32_t)off_hw;
                lowif_khz = (double)inc * 12288000.0 / 16777216.0 / 1000.0;
                if (fabs(lowif_khz) < 0.0005)
                    lowif_khz = 0.0;
            }
            fprintf(stderr, "skypluto-ctl: restart: transmitter stays OPEN (f=%lld, atten %.2f dB)\n", ff, applied_a);
            fflush(stderr);
            apply_current();
        } else {
            // cold start: transmitter closed: atten max + TX-LO off (no RF until the first F from the Pico); the stored
            // low-IF offset applies
            nco_offset_apply();
            apply_current();
            tx_lo_power(0);
        }
    }
    find_temp_path();
    refresh_temp();
    temp_last = mono();
    fprintf(stderr, "skypluto-ctl: transmitter %s; f=%lld atten=%.2f temp=%.1f (%s)\n",
            tx_off ? "CLOSED until a tune (F) from the Pico" : "OPEN (taken over)", last_f, applied_a, temp_mC / 1000.0,
            temp_path[0] ? temp_path : "sysfs path not found");

    // real-time: a reply must never be scheduled away halfway (TX FIFO underrun)
    {
        struct sched_param sp;
        sp.sched_priority = 10;
        if (sched_setscheduler(0, SCHED_FIFO, &sp) != 0)
            perror("sched_setscheduler (continuing without RT)");
        mlockall(MCL_CURRENT | MCL_FUTURE);
    }

    signal(SIGPIPE, SIG_IGN);
    signal(SIGUSR2, on_usr2);
    t_start = mono();
    wr(U_CLR, 1);
    {
        pthread_t th;
        if (pthread_create(&th, NULL, rx_thread, NULL) == 0)
            pthread_detach(th);
        else {
            perror("uart thread");
            return 1;
        }
    }
    while (rx_byte() >= 0){
        // drain the UART
    }
    m_next = mono() + 10.0;     // first ALC measurement only once the Pico has set its setpoint
    mask_next = mono() + 10.0;  // first mask measurement once the ALC has a reference
    {                           // twin=, rx=, ...
        int en, rx;
        char port[40];
        read_conf(&en, &rx, port, sizeof port);
    }
    twin_apply();  // twin: TX2 at the attenuation of TX1 (>= TX2_MIN_ATTEN) or closed

    // TCP console (localhost only, port TCP_PORT): same command protocol as the UART (docs/serial-protocol.md), for manual
    // use and tests without a Pico: echo "?M" | nc 127.0.0.1 5555  (or skypluto-cmd.sh). One client at a time; replies go
    // only to that client. SOCK_CLOEXEC: the children (iio_readdev, mask tool) must not inherit the listening port,
    // otherwise the port stays busy after a daemon restart. If bind fails (e.g. still busy), it is retried every 5 s.
    int lfd = -1, cfd = -1;
    char cline[400];
    int cidx = 0;
    double lfd_retry = 0.0;

    bs_t0 = mono();
    bs_next = bs_t0 + 0.4;
    bs_phase = 0;
    bs_set(55, "Besturing v" SW_VERSION);
    for (int i = 0; i < 4; i++)
        wc[i].fd = -1;
    char line[400];
    int idx = 0;
    // ---- main loop: everything is polled, nothing blocks for long (sleeps 1 ms when nothing arrived) ----
    for (;;){
        int got = 0, b;
        // TCP console
        if (lfd < 0 && mono() >= lfd_retry){
            lfd_retry = mono() + 5.0;
            int l = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
            if (l >= 0){
                int one = 1;
                setsockopt(l, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
                struct sockaddr_in sa;
                memset(&sa, 0, sizeof sa);
                sa.sin_family = AF_INET;
                sa.sin_port = htons(TCP_PORT);
                sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
                if (bind(l, (struct sockaddr *)&sa, sizeof sa) == 0 && listen(l, 1) == 0){
                    fcntl(l, F_SETFL, O_NONBLOCK);
                    lfd = l;
                } else
                    close(l);
            }
        }
        if (lfd >= 0){
            if (cfd < 0){
                cfd = accept4(lfd, NULL, NULL, SOCK_CLOEXEC);
                if (cfd >= 0){
                    fcntl(cfd, F_SETFL, O_NONBLOCK);
                    cidx = 0;
                }
            } else {
                char ch;
                ssize_t r;
                while ((r = recv(cfd, &ch, 1, 0)) > 0){
                    got = 1;
                    if (ch == '\r')
                        continue;
                    if (ch == '\n'){
                        cline[cidx] = 0;
                        out_fd = cfd;
                        handle(cline);
                        out_fd = -1;
                        cidx = 0;
                    } else if (cidx < (int)sizeof cline - 1)
                        cline[cidx++] = ch;
                    else
                        cidx = 0;
                }
                if (r == 0 || (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK)){
                    close(cfd);
                    cfd = -1;
                }
            }
        }
        if (uts_req){
            uts_req = 0;
            if (!uts){
                uts = fopen("/tmp/uart_ts.txt", "w");
                uts_end = mono() + 12.0;
            }
        }
        if (uts && mono() > uts_end){
            fclose(uts);
            uts = NULL;
        }
        // UART from the Pico
        while ((b = rx_byte()) >= 0){
            got = 1;
            bs_active = 0;  // the Pico is speaking: no more unsolicited boot lines
            pico_last_rx = mono();
            if (uts && idx == 0 && b != 13 && b != 10)
                fprintf(uts, "R %.6f\n", pico_last_rx);
            if (b == '\r')
                continue;
            if (b == '\n'){
                line[idx] = 0;
                if (uart_muted()){  // a test through the console: the encoder's lines are not answered for at most 10 minutes
                    idx = 0;
                    continue;
                }
                char head[12];
                snprintf(head, sizeof head, "%s", line);
                double t0 = mono();
                pico_cmds++;
                handle(line);
                if (uts)
                    fprintf(uts, "T %.6f %.6f %s\n", t0, mono(), head);
                double dt = mono() - t0;  // line in -> reply sent
                if (dt > h_max)
                    h_max = dt;
                if (dt > 0.1){
                    fprintf(stderr, "   !! slow: '%s' %.0f ms\n", head, dt * 1000.0);
                    fflush(stderr);
                }
                idx = 0;
            } else if (idx < (int)sizeof(line) - 1)
                line[idx++] = (char)b;
            else
                idx = 0;
        }
        {  // hardware receive overflows (the thread clears them): log when the count moved, at most once a minute
            static unsigned ovf_logged = 0;
            static double ovf_t = 0;
            unsigned o = atomic_load(&uart_ovf);
            if (o != ovf_logged && mono() - ovf_t > 60.0){
                fprintf(stderr, "   !! UART receive overflow (%u in total)\n", o);
                fflush(stderr);
                ovf_logged = o;
                ovf_t = mono();
            }
        }
        double now = mono();
        // boot status steps for the Pico splash screen
        if (bs_phase < 3 && now - bs_t0 >= (bs_phase == 0 ? 0.4 : bs_phase == 1 ? 1.4 : 2.4)){
            bs_phase++;
            if (bs_phase == 2)
                bs_set(60, "Wacht op tune");
            if (bs_phase == 3)
                bs_set(100, "Gereed v" SW_VERSION);
            bs_next = 0.0;  // step change: send immediately
        }
        if (bs_active && bs_phase >= 1 && now >= bs_next){
            bs_next = now + 1.0;
            bs_send();
        }
        if (now - temp_last >= 5.0){
            refresh_temp();
            temp_last = now;
        }
        {
            static double h_log = 0.0;  // log the longest processing time every 60 s
            if (now - h_log >= 60.0){
                h_log = now;
                fprintf(stderr, "   .. longest processing time so far: %.1f ms\n", h_max * 1000.0);
                fflush(stderr);
            }
        }
        measure_poll();
        web_poll();
        led_poll(now);
        ceil_ramp();
        // power meter: initialise RX1; without a mask stream a short capture of its own
        if (pw_en){
            if (!pw_inited && now >= pw_next){
                pw_next = now + 5.0;
                pw_rx1_init();
            }
            if (pw_pid > 0){
                char tmpb[96];
                ssize_t r = read(pw_fd, tmpb, sizeof tmpb - 1);
                if (r > 0 && pw_blen + r < (int)sizeof pw_buf - 1){
                    memcpy(pw_buf + pw_blen, tmpb, (size_t)r);
                    pw_blen += (int)r;
                    pw_buf[pw_blen] = 0;
                }
                int stw;
                pid_t w = waitpid(pw_pid, &stw, WNOHANG);
                if (w == pw_pid || now - pw_started > 8.0){
                    if (w != pw_pid){
                        kill(pw_pid, SIGKILL);
                        waitpid(pw_pid, &stw, 0);
                    }
                    double pp, kk;
                    if (sscanf(pw_buf, "PWR p=%lf pk=%lf", &pp, &kk) == 2)
                        pw_feed(pp, kk);
                    close(pw_fd);
                    pw_fd = -1;
                    pw_pid = -1;
                    pw_blen = 0;
                    pw_next = now + 0.5;
                }
            } else if (pw_inited && !tx_off && last_f > 0 && m_pid <= 0 && cal_pid <= 0 && !cal_pending && ir_pid <= 0 &&
                       now >= pw_next && now - lvl_change_t > 1.0){
                int pf[2];
                if (pipe(pf) == 0){
                    char a1[32];
                    snprintf(a1, sizeof a1, "%lld", last_f);
                    pid_t p = fork();
                    if (p == 0){
                        dup2(pf[1], 1);
                        close(pf[0]);
                        close(pf[1]);
                        execl(MASKBIN, MASKBIN, "--pwr", a1, "0.1", (char *)NULL);
                        _exit(127);
                    }
                    close(pf[1]);
                    if (p < 0){
                        close(pf[0]);
                        pw_next = now + 2.0;
                    } else {
                        fcntl(pf[0], F_SETFL, O_NONBLOCK);
                        pw_pid = p;
                        pw_fd = pf[0];
                        pw_started = now;
                        pw_blen = 0;
                        pw_buf[0] = 0;
                    }
                } else
                    pw_next = now + 2.0;
            }
        }
        if (null_pending && !cal_hold && cal_pid <= 0 && !cal_pending && ir_pid <= 0){
            null_pending = 0;
            if (null_start() != 0){
                fprintf(stderr, "   .. automatic LO nulling skipped\n");
                fflush(stderr);
            }
        }
        if (ir_pid > 0){
            int st;
            if (waitpid(ir_pid, &st, WNOHANG) == ir_pid){
                ir_rc = WIFEXITED(st) ? WEXITSTATUS(st) : 98;
                ir_pid = -1;
                ir_finish();
                fprintf(stderr, "   -> measurement (J/Y/Z/nulling) finished (rc %d)\n", ir_rc);
                fflush(stderr);
            } else if (mono() - ir_t0 > ir_secs * 1.5 + 120.0){
                kill(ir_pid, SIGKILL);
            }
        }
        if (now >= lim_next){
            lim_next = now + LIM_POLL;
            lim_conf_read();
            lim_apply();
            lim_poll();
        }
        {  // fetch the peak-deviation windows ~12x per second (8 x 20 ms history)
            static double dev_next = 0.0;
            if (has_dbg && now >= dev_next){
                dev_next = now + 0.08;
                dev_poll();
            }
        }
        // ---- TX calibration: reap the child (and check its result), or start a pending one ----
        if (cal_pid > 0){
            int stc;
            pid_t cw = waitpid(cal_pid, &stc, WNOHANG);
            if (cw == cal_pid || now - cal_t0 > 15.0){
                int cok = (cw == cal_pid && WIFEXITED(stc) && WEXITSTATUS(stc) == 0);
                if (cw != cal_pid){
                    kill(cal_pid, SIGKILL);
                    waitpid(cal_pid, &stc, 0);
                }
                cal_pid = -1;
                // the LO must really be on the requested frequency
                if (cok && cal_expect_f > 0 && phy_dir[0]){
                    char lp[140], fb[32] = "";
                    snprintf(lp, sizeof lp, "%s/out_altvoltage1_TX_LO_frequency", phy_dir);
                    FILE *lf = fopen(lp, "r");
                    long long got = 0;
                    if (lf){
                        if (fgets(fb, sizeof fb, lf))
                            got = atoll(fb);
                        fclose(lf);
                    }
                    long long dd = got - cal_expect_f;
                    if (dd < 0)
                        dd = -dd;
                    if (dd > 1000){
                        cok = 0;
                        fprintf(stderr, "   !! TX LO is at %lld Hz, expected %lld Hz\n", got, cal_expect_f);
                        fflush(stderr);
                    }
                }
                fprintf(stderr, "   -> TX calibration (LO leakage, image) %s after %.1f s\n", cok ? "done" : "FAILED",
                        now - cal_t0);
                fflush(stderr);
                if (!cok && !tx_off){
                    if (++cal_fail < 3){  // try again (a real calibration), still muted
                        cal_pending = 1;
                        cal_retune = 1;
                        cal_due = now + 0.5;
                        cal_force = 1;
                    } else {
                        cal_failed = 1;
                        cal_failed_t = now;
                        cal_pending = 0;
                        fprintf(stderr, "   !! TX calibration failed: the output stays muted, next attempt in 30 s"
                                        " (or earlier with F, E or CAL)\n");
                        fflush(stderr);
                    }
                }
                if (cok && cal_restoring){  // the child only tuned: write the stored set back
                    CalSet cs;
                    long long lo = lo_freq();
                    if (cs_find(lo, &cs) && cs_restore(&cs) == 0){
                        fprintf(stderr,
                                "   -> calibration restored for %lld Hz (measured at %.1f C, now %.1f C), no new calibration\n",
                                lo, cs.t_mC / 1000.0, temp_mC / 1000.0);
                        fflush(stderr);
                        snprintf(null_last, sizeof null_last, "NULL restored dci=%d dcq=%d t=%.1f", cs.dci, cs.dcq,
                                 cs.t_mC / 1000.0);
                    } else {  // could not restore: calibrate for real, still muted
                        cok = 0;
                        cal_pending = 1;
                        cal_retune = 0;
                        cal_due = now;
                        cal_force = 1;
                        fprintf(stderr, "   !! restore failed: real calibration\n");
                        fflush(stderr);
                    }
                }
                if (cok){
                    cal_fail = 0;
                    cal_failed = 0;
                    cal_last_end = now;
                    cal_temp_ref = temp_mC;
                    cal_last_lo = lo_freq();
                }
                {  // LO still powered down: power it up
                    char lp[140] = "";
                    FILE *lf;
                    if (phy_dir[0])
                        snprintf(lp, sizeof lp, "%s/out_altvoltage1_TX_LO_powerdown", phy_dir);
                    if (!tx_off && lp[0] && (lf = fopen(lp, "r")) != NULL){
                        int pdv = 0;
                        if (fscanf(lf, "%d", &pdv) != 1)
                            pdv = 0;
                        fclose(lf);
                        if (pdv)
                            tx_lo_power(1);
                    }
                }
                if (cok && !cal_pending && !cal_restoring && null_auto && !dab_mode &&
                    (null_rx == 2 || want_dbm <= -15.0 + 0.001) && fabs(lowif_khz) < 0.0005)
                    null_pending = 1;
                if (cok && !cal_pending && !cal_restoring && !null_pending)
                    cs_store(lo_freq());  // no nulling follows: store the calibration as it is
                cal_restoring = 0;
                if (cok && !cal_pending){
                    cal_hold = 0;
                    apply_current();
                    alc_reset(ALC_SETTLE);
                    fprintf(stderr, "   -> transmitter open again (atten TX1 %.2f dB, TX2 %.2f dB)\n", applied_a, applied_a2);
                    fflush(stderr);
                }
            }
        } else if (cal_pending && !tx_off && last_f > 0 && now >= cal_due){
            if (ir_pid > 0){  // a J/Y measurement is running: skip the calibration, release the output
                if (cal_retune == 2)
                    tx_lo_power(1);
                cal_pending = 0;
                cal_retune = 0;
                cal_hold = 0;
                apply_current();
            } else {
                // the running mask/ALC measurement uses the RX path and would see the calibration: stop it, it restarts
                // afterwards
                if (m_pid > 0)
                    measure_finish();
                if (pw_pid > 0)
                    kill(pw_pid, SIGKILL);  // one-shot power capture on RX1: reaped by the power-meter code
                // The child is one shell command line: mute TX1/TX2, [power the LO up,] [tune,] calibrate or (restore) nothing.
                char cs[900], mt[160] = "";
                // a real calibration first clears the force bits (0x09F), otherwise the chip would keep using a restored set
                // and ignore the new result
                char cs_unforce[300];
                int rfdc = (rfdc_lo == 0 || llabs(lo_freq() - rfdc_lo) > 100000000LL);
                if (cs_dbgfile()[0])
                    snprintf(cs_unforce, sizeof cs_unforce, "echo '0x%X 0x0' > %s && %secho tx_quad > $D/calib_mode", CS_FORCE,
                             cs_dbgfile(), rfdc ? "echo rf_dc_offs > $D/calib_mode && " : "");
                else
                    snprintf(cs_unforce, sizeof cs_unforce, "%secho tx_quad > $D/calib_mode",
                             rfdc ? "echo rf_dc_offs > $D/calib_mode && " : "");
                // restore instead of calibrate: not forced, no frequency change (first opening after a boot, or the same LO
                // as the last calibration), zero-IF, a stored set
                {
                    CalSet tmp;
                    long long lo = lo_freq();
                    cal_restoring = (!cal_force && (cal_last_lo == 0 || cal_last_lo == lo) && fabs(lowif_khz) < 0.0005 &&
                                     phy_find()[0] && cs_dbgfile()[0] && cs_find(lo, &tmp))
                                        ? 1
                                        : 0;
                }
                cal_force = 0;
                // direct sysfs writes: no gap between the retune and the calibration; && chain: any failure shows in the
                // exit status
                if (phy_find()[0]){
                    if (cal_retune == 2)
                        snprintf(mt, sizeof mt, "echo 0 > $D/out_altvoltage1_TX_LO_powerdown && ");
                    char fq[96] = "";
                    if (cal_retune || cal_restoring)
                        snprintf(fq, sizeof fq, "echo %lld > $D/out_altvoltage1_TX_LO_frequency && ", lo_freq());
                    snprintf(cs, sizeof cs,
                             "D=%s; echo -%.2f > $D/out_voltage0_hardwaregain && "
                             "echo -%.2f > $D/out_voltage1_hardwaregain && %s%s%s",
                             phy_dir, ATTEN_MUTE, ATTEN_MUTE, mt, fq, cal_restoring ? "true" : cs_unforce);
                } else {
                    if (cal_retune)
                        snprintf(mt, sizeof mt, "iio_attr -q -o -c ad9361-phy altvoltage1 frequency %lld >/dev/null 2>&1 && ",
                                 lo_freq());
                    snprintf(cs, sizeof cs,
                             "iio_attr -q -o -c ad9361-phy voltage0 hardwaregain -- -%.2f >/dev/null 2>&1 && "
                             "iio_attr -q -o -c ad9361-phy voltage1 hardwaregain -- -%.2f >/dev/null 2>&1 && "
                             "%siio_attr -d -q ad9361-phy calib_mode rf_dc_offs >/dev/null 2>&1 && "
                             "iio_attr -d -q ad9361-phy calib_mode tx_quad >/dev/null 2>&1",
                             ATTEN_MUTE, ATTEN_MUTE, mt);
                }
                pid_t cp = fork();
                if (cp == 0){
                    prctl(PR_SET_PDEATHSIG, SIGKILL);
                    execl("/bin/sh", "sh", "-c", cs, (char *)NULL);
                    _exit(127);
                }
                if (cp > 0){
                    // (a failed calibration is retried with cal_force, rf_dc_offs included then only if still due)
                    if (!cal_restoring && phy_dir[0] && rfdc)
                        rfdc_lo = lo_freq();
                    cal_pid = cp;
                    cal_t0 = now;
                    cal_pending = 0;
                    cal_try = 0;
                    cal_expect_f = (cal_retune || cal_restoring) ? lo_freq() : 0;
                    if (cal_retune == 2)
                        lo_pd = 0;
                    cal_retune = 0;
                    applied_a = ATTEN_MUTE;
                    applied_a2 = ATTEN_MUTE;  // the child mutes TX1 and TX2 first
                    fprintf(stderr,
                            cal_restoring ? "   -> restoring the stored calibration (f=%lld, output muted)\n"
                                          : "   -> TX calibration started (f=%lld, output muted)\n",
                            last_f);
                    fflush(stderr);
                } else if (++cal_try <= 3)
                    cal_due = now + 2.0;
                else {
                    cal_pending = 0;
                    if (cal_retune == 2)
                        tx_lo_power(1);
                    cal_retune = 0;
                    cal_hold = 0;
                    apply_current();
                    cal_try = 0;
                    fprintf(stderr, "   !! TX calibration could not start (fork), output released without calibration\n");
                    fflush(stderr);
                }
            }
        }
        // after a failed calibration retry every 30 s: a muted transmitter must not stay muted for good
        if (cal_failed && !tx_off && cal_pid <= 0 && !cal_pending && now - cal_failed_t >= 30.0){
            cal_failed = 0;
            cal_fail = 0;
            cal_hold = 1;
            cal_hold_t = now;
            cal_pending = 1;
            cal_retune = 1;
            cal_due = now;
            cal_force = 1;
            fprintf(stderr, "   .. TX calibration tried again\n");
            fflush(stderr);
        }
        // safety net: do not stay muted for ever (not after a failed calibration)
        if (cal_hold && cal_pid <= 0 && !cal_pending && !cal_failed && now - cal_hold_t > 30.0){
            cal_hold = 0;
            apply_current();
        }
        // temperature-driven recalibration (done here, muted, instead of by a separate script): the chip's LO-leak/image
        // calibration drifts with the die temperature
        if (now - cal_temp_chk >= 15.0){
            cal_temp_chk = now;
            int dT = temp_mC - cal_temp_ref;
            if (dT < 0)
                dT = -dT;
            if (cal_temp_auto && !tx_off && cal_pid <= 0 && !cal_pending && !cal_hold && cal_temp_ref != 0 && dT >= 8000 &&
                now - cal_last_end > 300.0)
                cal_drift++;
            else
                cal_drift = 0;
            if (cal_drift >= 4 && ir_pid <= 0){
                cal_drift = 0;
                cal_hold = 1;
                cal_hold_t = now;
                cal_pending = 1;
                cal_retune = 0;
                cal_due = now;
                cal_force = 1;
                fprintf(stderr, "   -> temperature drift %.1f C: TX calibration\n", dT / 1000.0);
                fflush(stderr);
            }
            if (cal_temp_ref == 0 && temp_mC != 0 && !tx_off)
                cal_temp_ref = temp_mC;
        }
        // while the transmitter is closed the output must really be off: verify the TX attenuation and the TX-LO about once
        // a second and repair them (a failed write is otherwise never retried)
        {
            static double rc_t = 0.0;
            if (tx_off && phy_dir[0] && now - rc_t >= 1.0){
                rc_t = now;
                char pth[140], buf[40];
                FILE *rf;
                double a0 = 0.0;
                snprintf(pth, sizeof pth, "%s/out_voltage0_hardwaregain", phy_dir);
                if ((rf = fopen(pth, "r")) != NULL){
                    if (fgets(buf, sizeof buf, rf))
                        a0 = atof(buf);
                    fclose(rf);
                    if (a0 > -89.5){
                        char mv[16];
                        snprintf(mv, sizeof mv, "-%.2f", ATTEN_MUTE);
                        phy_write("out_voltage0_hardwaregain", mv);
                        phy_write("out_voltage1_hardwaregain", mv);
                        applied_a = ATTEN_MUTE;
                        applied_a2 = ATTEN_MUTE;
                        fprintf(stderr, "   !! transmitter closed but the attenuation was %.2f dB: repaired\n", a0);
                        fflush(stderr);
                    }
                }
                snprintf(pth, sizeof pth, "%s/out_altvoltage1_TX_LO_powerdown", phy_dir);
                if ((rf = fopen(pth, "r")) != NULL){
                    int pd = 1;
                    if (fscanf(rf, "%d", &pd) != 1)
                        pd = 1;
                    fclose(rf);
                    if (pd == 0 && cal_pid <= 0){
                        phy_write("out_altvoltage1_TX_LO_powerdown", "1");
                        lo_pd = 1;
                        fprintf(stderr, "   !! transmitter closed but the TX LO was on: switched off\n");
                        fflush(stderr);
                    }
                }
            }
        }
        dab_poll(now);
        dds_watch(now);
        if (has_dab)
            epg_poll(now);
        dab_follow_streams(now);
        // ALC measurement when due (FM only)
        if (!dab_mode && m_pid <= 0 && cal_pid <= 0 && !cal_pending && !tx_off && last_f > 0 && now >= m_next)
            measure_start();
        // mask monitor: only if no ALC measurement is running and the level/frequency has been stable for ~4 s. NOT dependent
        // on an ALC reference: at low TX levels (high attenuation) the TX_MONITOR is too weak for the ALC, and the mask
        // monitor would otherwise never start.
        if (!dab_mode && m_pid <= 0 && cal_pid <= 0 && !cal_pending && !tx_off && last_f > 0 && now - lvl_change_t >= 4.0 &&
            now >= mask_next){
            if (!mask_start())
                mask_next = now + MASK_PERIOD;
        }
        if (!got)
            usleep(1000);
    }
    return 0;
}
