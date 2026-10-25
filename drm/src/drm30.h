// SPDX-License-Identifier: Apache-2.0
// DRM30 (ETSI ES 201 980 V4.3.1, robustness modes A, B, C and D): parameters and the time-frequency grid of a transmission
// frame (pilot cells, FAC, SDC, data cells), for every spectrum occupancy of the standard.
#ifndef DRM30_H
#define DRM30_H

#include <stdint.h>

#include "drm_e.h"
typedef drm_cf drm30_cf;

enum { DRM30_A = 0, DRM30_B, DRM30_C, DRM30_D };
// cell kinds
enum { DRM30_DATA = 0, DRM30_UNUSED, DRM30_FREQ, DRM30_TIME, DRM30_GAIN, DRM30_FAC, DRM30_SDC };

#define DRM30_MAXK   352            // carriers at most (mode A, occupancy 5: -110..350 is 461 values, but only kmax-kmin+1 = 461)
#define DRM30_MAXNS  24             // symbols per frame at most (mode D)
#define DRM30_NFR    3              // transmission frames per super frame
#define DRM30_MAXCAR 461

typedef struct {
    int mode, occ;                  // robustness mode A..D, spectrum occupancy 0..5
    int kmin, kmax, nk;             // carrier range and count (the unused carriers are inside it)
    int ns;                         // OFDM symbols per transmission frame
    int nsdc_sym;                   // symbols that carry the SDC (first ones of the first frame)
    int nu, ng;                     // useful and guard samples at 48 kHz (Tu, Tg)
    // the grid of one transmission frame; frame 0 additionally holds the SDC cells
    uint8_t kind[DRM30_NFR][DRM30_MAXNS][DRM30_MAXCAR];
    drm30_cf val[DRM30_MAXNS][DRM30_MAXCAR];   // pilot values (the same in every frame)
    int nfac, nsdc, ndata[DRM30_NFR];          // FAC cells per frame, SDC cells per super frame, MSC cells per frame
} drm30_grid;

// 0 on success; -1 when the mode does not exist for this occupancy (C and D only have 3 and 5)
int drm30_grid_make(drm30_grid *g, int mode, int occ);
// MSC cells in a super frame (NSFA of tables 41..44)
int drm30_nsfa(const drm30_grid *g);

#endif
