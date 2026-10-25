// SPDX-License-Identifier: Apache-2.0
// Channel coding shared by the DRM modulators (robustness modes A..E): ETSI ES 201 980 clauses 7.3 and 7.4.
#ifndef DRM_CODE_H
#define DRM_CODE_H

#include "drm_e.h"
#include <stdint.h>

#define DRM_BLOCKMAX (8 * 8192)       // coded bits of one block at most (2 x cells)

// the permutation of clauses 7.3.3 and 7.6, pi[0..n-1], parameter t
void drm_make_perm(int *pi, int n, int t);
// One channel block: the bits u (after energy dispersal) -> ncells QAM cells. levels 1/2/3 = 4/16/64-QAM, rate[p] = {rx, ry} of level p.
// fac = 1: FAC block (nu bits, no tail table). Returns 0, or a negative code.
int drm_encode_block(const uint8_t *u, int nu, int ncells, int levels, const int rate[][2], int fac, drm_cf *cells);

#endif
