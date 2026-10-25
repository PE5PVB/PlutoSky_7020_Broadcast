// SPDX-License-Identifier: Apache-2.0
// DRM30 transmitter (ETSI ES 201 980 V4.3.1, robustness modes A, B, C, D): channel coding of the FAC, SDC and MSC and the cells of a
// transmission super frame (3 transmission frames of 400 ms; the MSC carries one multiplex frame of 400 ms in each).
#ifndef DRM30_MOD_H
#define DRM30_MOD_H

#include "drm30.h"

typedef struct {
    int      mode, occ;       // robustness mode DRM30_A..D, spectrum occupancy 0..5 (4,5 5 9 10 18 20 kHz)
    int      msc_qam;         // 16 or 64
    int      prot;            // protection level 0..3 (tables 30 and 32)
    int      sdc_qam;         // 4 (code rate 1/2) or 16 (rates 1/3 and 2/3)
    int      long_il;         // 1: long time interleaving (2 s, D = 5), 0: short (400 ms)
    unsigned service_id;      // 24 bit
    int      prog_type, language;
    char     label[17];
    int      audio;           // 1: the SDC describes AAC audio (24 kHz); 0: no audio entity (test data)
    int      mono;            // audio mode
    int      text;            // the text message flag of the audio entity
    int      sbr;             // the SBR flag of the audio entity (AAC + SBR: core at 24 kHz, output 48 kHz)
} drm30_cfg;

typedef struct drm30 drm30;

drm30 *drm30_open(const drm30_cfg *cfg);          // NULL for a combination that does not exist
void   drm30_close(drm30 *m);
int    drm30_payload_bytes(const drm30 *m);       // bytes of one logical frame (400 ms) of stream 0
const drm30_grid *drm30_grid_of(const drm30 *m);
int    drm30_nmux(const drm30 *m);                // MSC cells per multiplex frame
// Encodes one transmission super frame from 3 logical frames. cells[f * ns + s][ki] with ki = k - kmin, row length DRM30_MAXCAR.
void   drm30_cells(drm30 *m, const uint8_t *const logical[3], drm_cf (*cells)[DRM30_MAXCAR]);

#endif
