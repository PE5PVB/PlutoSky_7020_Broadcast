// SPDX-License-Identifier: Apache-2.0
// OFDM of the DRM30 modes (ETSI ES 201 980 clause 8.2): the symbols are made at 48 kHz (Tu = 1152, 1024, 704, 448 samples for A..D) with
// a mixed radix FFT and interpolated by 64 to the 3.072 MS/s of the DMA path with three polyphase stages (4 x 4 x 4).
#ifndef DRM30_OFDM_H
#define DRM30_OFDM_H

#include "drm30.h"
#include <stdint.h>

typedef struct drm30_ofdm drm30_ofdm;

drm30_ofdm *drm30_ofdm_open(const drm30_grid *g);
void        drm30_ofdm_close(drm30_ofdm *o);
// samples per OFDM symbol (guard interval and useful part) at 3.072 MS/s
int         drm30_ofdm_symbol_samples(const drm30_ofdm *o);
// One symbol from its cells (cells[k - kmin], g->nk values): out[drm30_ofdm_symbol_samples()] complex float at 3.072 MS/s, rms close to 1.
void        drm30_ofdm_symbol(drm30_ofdm *o, const drm_cf *cells, drm_cf *out);
// The same, converted to 16-bit I/Q (interleaved I, Q; 2 x drm30_ofdm_symbol_samples() values) with a gain: saturating, for the DMA path.
void        drm30_ofdm_symbol_i16(drm30_ofdm *o, const drm_cf *cells, int16_t *iq, float gain);

#endif
