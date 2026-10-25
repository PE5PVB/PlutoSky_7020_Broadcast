// SPDX-License-Identifier: Apache-2.0
// The grid of every DRM30 mode and spectrum occupancy against the number of available MSC cells per super frame (NSFA) of
// tables 41..44 of ETSI ES 201 980.
#include "../src/drm30.h"
#include <stdio.h>
#include <stdlib.h>

static const int NSFA[4][6] = {
    { 3778, 4268, 7897, 8877, 16394, 18354 },
    { 2900, 3330, 6153, 7013, 12747, 14323 },
    { 0, 0, 0, 5532, 0, 11603 },
    { 0, 0, 0, 3679, 0, 7819 },
};

int main(void){
    drm30_grid *g = malloc(sizeof *g);
    int bad = 0, n = 0;
    for (int mode = 0; mode < 4; mode++)
        for (int occ = 0; occ < 6; occ++){
            const int r = drm30_grid_make(g, mode, occ);
            if (NSFA[mode][occ] == 0){
                if (r != -1){ printf("mode %c occupancy %d: should not exist\n", 'A' + mode, occ); bad++; }
                continue;
            }
            n++;
            if (r){ printf("mode %c occupancy %d: grid error %d\n", 'A' + mode, occ, r); bad++; continue; }
            const int got = drm30_nsfa(g);
            printf("mode %c occupancy %d: carriers %d..%d, SDC cells %d, MSC cells %d (%d %d %d), standard %d %s\n", 'A' + mode, occ,
                   g->kmin, g->kmax, g->nsdc, got, g->ndata[0], g->ndata[1], g->ndata[2], NSFA[mode][occ],
                   got == NSFA[mode][occ] ? "ok" : "DIFFERENT");
            bad += got != NSFA[mode][occ];
        }
    printf("%d configurations, %d wrong\n%s\n", n, bad, bad ? "FAIL" : "PASS");
    free(g);
    return bad != 0;
}
