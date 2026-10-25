// SPDX-License-Identifier: Apache-2.0
// DAB transmission (ETSI EN 300 401), mode I: FIC generation, MSC sub-channels with EEP-A or EEP-B protection, energy
// dispersal, convolutional coding with puncturing, time and frequency interleaving, DQPSK and OFDM at 2.048 MS/s.
// The OFDM can also be left to the FPGA: dab_mod_phase_words() then gives the frame as carrier phases.
#ifndef DAB_MOD_H
#define DAB_MOD_H

#include <stdint.h>

#define DAB_MAX_SVC        8
#define DAB_FRAME_SAMPLES  196608          // 96 ms at 2.048 MS/s (null symbol + 76 OFDM symbols)

typedef struct {
    uint16_t sid;                          // service identifier (programme: 16 bit, country code in the top nibble)
    char     label[17];                    // up to 16 characters
    int      bitrate;                      // kbit/s, multiple of 8, 8..192
    int      prot_level;                   // 1..4 = EEP-1A..4A (3A = rate 1/2, the usual one),
                                           // 5..8 = EEP-1B..4B (bitrate a multiple of 32)
    int      sls;                          // 1: the PAD carries a MOT slideshow (signalled in FIG 0/13, else radios do not
                                           // show it)
    int      mp2;                          // 1: MPEG-1 Layer II audio (DAB, ASCTy 0) instead of DAB+ (ASCTy 63)
    int      pty;                          // programme type 0..31 (FIG 0/17, international table), 0 = none
    char     sname[9];                     // short label: up to 8 characters of the label in order, empty = its first 8
    int      spi;                          // 1: the PAD carries the SPI (EPG, basic profile) on X-PAD application types 16/17
                                           // (signalled in FIG 0/13 next to the slideshow)
} dab_service;

typedef struct {
    uint16_t eid;                          // ensemble identifier
    char     label[17];
    uint8_t  ecc;                          // extended country code (Netherlands: 0xE3)
    int      lto_halfhours;                // local time offset in half hours (+2 = UTC+1)
    int      nsvc;
    dab_service svc[DAB_MAX_SVC];          // one audio sub-channel per service (DAB+ or DAB), sub-channel id = index
} dab_ensemble;

typedef struct { float re, im; } dab_cf;

typedef struct dab_mod dab_mod;

dab_mod *dab_mod_open(const dab_ensemble *ens);
void     dab_mod_close(dab_mod *m);
// bytes of one 24 ms logical frame of service i (= 3 * bitrate)
int      dab_mod_lf_bytes(const dab_mod *m, int i);
// Push one CIF (24 ms): lf[i] = the next logical frame of service i. Returns 1 when a transmission frame (4 CIFs) is
// complete; then dab_mod_frame() gives its DAB_FRAME_SAMPLES complex samples (RMS amplitude about 1).
int      dab_mod_push_cif(dab_mod *m, const uint8_t *const lf[]);
const dab_cf *dab_mod_frame(const dab_mod *m);
// the same frame in the form the FPGA takes: 76 symbols x 96 words, each word 16 carriers x 2-bit phase index p
// (carrier a: phase 45 degrees x (l + 2p) in symbol l; carrier order +1..+768, -768..-1); the null symbol is not included
const uint32_t *dab_mod_phase_words(const dab_mod *m);
#define DAB_PHASE_WORDS (76 * 96)
// 1: build only the phase words (dab_mod_frame() is then not filled); saves the IFFTs when the FPGA does the OFDM
void     dab_mod_set_phases_only(dab_mod *m, int on);
// Multiplex reconfiguration (EN 300 401, 6.5): the next ensemble (services added, removed or changed: bitrates, protection,
// service identifiers, codec; a service that keeps SId, bitrate and protection runs on without a gap) is announced in
// FIG 0/0 (change flags, occurrence change) and FIG 0/1 / 0/2 with C/N = next, and takes effect with the CIF whose count is
// at_cif (0..4999; at most 6 s = 250 CIFs ahead). From then on dab_mod_lf_bytes() gives the new sizes.
// Returns 0, or -1: a change is still pending, or nothing changes, or it does not fit.
int      dab_mod_reconfigure(dab_mod *m, const dab_ensemble *next, int at_cif);
int      dab_mod_cif_count(const dab_mod *m);                 // the count of the next CIF pushed (0..4999)
// labels, short labels, slideshow flags and programme types of the same services (same order and SIds): at once, no reconfiguration
int      dab_mod_set_meta(dab_mod *m, const dab_ensemble *e);
// Date and time (FIG 0/10, long form, UTC, once a second): utc_ms = the UTC time in milliseconds since 1970 at which the next
// transmission frame begins on the air (the start of its null symbol, EN 300 401 14.3.3). Call before every dab_mod_push_cif();
// 0 = no valid time (nothing is sent: a receiver would otherwise set its clock to 1970).
void     dab_mod_set_time(dab_mod *m, long long utc_ms);
// capacity units used by the sub-channels (of 864)
int      dab_mod_cu_used(const dab_mod *m);
// the 96 bytes of FIBs (3 FIBs, CRC included) that went into the last CIF pushed (test and EDI conversion)
int      dab_mod_last_fic(const dab_mod *m, uint8_t out[96]);

// ---- EDI input: an external multiplexer (ETSI TS 102 693 / ETS 300 799) supplies the FIC and the sub-channels ----------------
#define DAB_EDI_MAX_SUB 64
typedef struct {
    int scid;     // sub-channel id 0..63
    int sad;      // start address in capacity units 0..863
    int tpl;      // type and protection level (ETS 300 799, 5.4.1.3): 0x20 | option << 2 | level - 1 (EEP), 0x10 | level - 1 (UEP)
    int stl;      // length of the logical frame in 64-bit words (= kbit/s x 3/8)
} dab_edi_sub;
// a modulator without an ensemble of its own
dab_mod *dab_mod_open_edi(void);
// One CIF (24 ms) from the multiplexer: fic = the 96 bytes of FIBs, sub[i] described and mst[i] = its logical frame (8 x stl bytes).
// A sub-channel with a changed description starts with an empty time interleaver; one that is no longer listed is dropped.
// Returns 1 when a transmission frame (4 CIFs) is complete. The first CIF pushed must be the first of a transmission frame
// (frame count modulo 4 = 0): dab_mod_edi_cif_phase() tells how many CIFs of the frame under construction there are.
int      dab_mod_push_eti(dab_mod *m, const uint8_t fic[96], int nsub, const dab_edi_sub sub[], const uint8_t *const mst[]);
int      dab_mod_edi_cif_phase(const dab_mod *m);
void     dab_mod_edi_restart(dab_mod *m);   // forget the transmission frame under construction (frames were lost)
unsigned long dab_mod_edi_unusable(const dab_mod *m); // descriptions that could not be used (unknown protection, no room)

#endif
