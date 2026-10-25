// SPDX-License-Identifier: Apache-2.0
// DRM text message application (ETSI ES 201 980 clause 6.5): up to 8 segments of 16 bytes of UTF-8 text, sent as four-byte pieces,
// one piece in the last four bytes of every logical frame of the audio stream.
#ifndef DRM_TEXT_H
#define DRM_TEXT_H

#include <stdint.h>

#define DRMT_PIECE    4                      // bytes of text message per logical frame
#define DRMT_MAXTEXT  128                    // bytes of text (8 segments of 16)
#define DRMT_MAXPIECE (8 * (1 + (2 + 16 + 2 + 3) / 4))

typedef struct drm_text {
    uint8_t piece[DRMT_MAXPIECE][DRMT_PIECE];  // the cycle: for every segment a marker (0xFF x 4) and its pieces
    int n, pos;                                // pieces in the cycle (0: no text, then zeros are sent), next piece
    int toggle;                                // toggles for every new text
    char text[DRMT_MAXTEXT + 1];
} drm_text;

void drm_text_init(drm_text *t);
// sets the text (UTF-8, cut at 128 bytes); the same text again changes nothing, another one toggles the toggle bit
void drm_text_set(drm_text *t, const char *utf8);
// the four bytes for the next logical frame
void drm_text_next(drm_text *t, uint8_t out[DRMT_PIECE]);

#endif
