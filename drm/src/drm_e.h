// SPDX-License-Identifier: Apache-2.0
// DRM+ (robustness mode E) transmitter, written from ETSI ES 201 980 V4.3.1: channel coding of the MSC, SDC and FAC,
// the cell structure of the transmission super frame (pilots, FAC, SDC, data cells) and the OFDM signal at 3.072 MS/s.
//
// One transmission super frame is 400 ms: 4 transmission frames of 40 OFDM symbols. The MSC carries 4 multiplex frames per
// super frame (100 ms each, 7460 cells); stream 0 (audio or test data) fills the part B of every multiplex frame.
#ifndef DRM_E_H
#define DRM_E_H

#include <stddef.h>
#include <stdint.h>

#define DRME_KMIN   (-106)
#define DRME_KMAX   106
#define DRME_NK     213          // carriers
#define DRME_NS     40           // OFDM symbols per transmission frame
#define DRME_NFR    4            // transmission frames per super frame
#define DRME_NMUX   7460         // MSC cells per multiplex frame (table 45)
#define DRME_NSFU   (4 * DRME_NMUX) // useful MSC cells per super frame
#define DRME_NFAC   244          // FAC cells per transmission frame
#define DRME_NSDC   936          // SDC cells per super frame (table 25)
#define DRME_FS     3072000      // sample rate of the output signal
#define DRME_NU     6912         // samples of the useful part of a symbol (2,25 ms)
#define DRME_NG     768          // samples of the guard interval (0,25 ms)
#define DRME_NSYM   (DRME_NU + DRME_NG)
#define DRME_WIN    128          // samples of the raised-cosine cross-fade between two symbols (inside the guard)
#define DRME_SYMS   (DRME_NFR * DRME_NS) // OFDM symbols per super frame

typedef struct { float re, im; } drm_cf;

// cell kinds of the time-frequency grid
enum { DRME_DATA = 0, DRME_TIME, DRME_GAIN, DRME_AFS, DRME_FAC, DRME_SDC };

typedef struct {
    unsigned service_id;      // 24 bit service identifier
    int      prog_type;       // programme type 0..31 (table 19)
    int      language;        // language 0..15 (table 18)
    char     label[17];       // service label (up to 16 characters, UTF-8 up to 64 bytes)
    int      msc_qam;         // 4 or 16
    int      prot;            // MSC protection level 0..3 (table 29: 4-QAM 0,25 0,33 0,4 0,5; table 31: 16-QAM 0,33 0,41 0,5 0,62)
    int      sdc_mode;        // 0: 4-QAM code rate 0,5, 1: 4-QAM code rate 0,25
    int      audio;           // 1: the SDC describes AAC audio at 48 kHz; 0: no audio entity (test data)
    int      mono;            // 1: the audio is mono (the SDC says so), 0: stereo
    int      text;            // 1: the last four bytes of every logical frame are the text message (clause 6.5)
} drm_e_cfg;

typedef struct drm_e drm_e;

drm_e *drm_e_open(const drm_e_cfg *cfg);
void   drm_e_close(drm_e *e);
// bytes of one logical frame of stream 0 (100 ms)
int    drm_e_payload_bytes(const drm_e *e);
// kind of cell (carrier k, symbol s of transmission frame f)
int    drm_e_cell_kind(int f, int s, int k);

// Encodes one super frame from 4 logical frames (drm_e_payload_bytes() bytes each). Writes the cells of the grid
// cells[symbol 0..159][carrier k - KMIN] (values before the IFFT).
void   drm_e_cells(drm_e *e, const uint8_t *const logical[4], drm_cf (*cells)[DRME_NK]);
// One OFDM symbol (guard interval + useful part, DRME_NSYM samples) from the cells of its 213 carriers.
void   drm_e_ofdm(const drm_cf *cells, drm_cf *out);

int      drm_e_selfcheck(char *msg, size_t n);   // the grid against the counts of the standard; 0 = ok

// the building blocks (also used by the tests)
uint32_t drm_crc(const uint8_t *bits, int nbits, int degree, uint32_t poly); // bits one per byte, init all ones, inverted
void     drm_prbs(uint8_t *bits, int n);                                     // scrambles bits in place
#endif
