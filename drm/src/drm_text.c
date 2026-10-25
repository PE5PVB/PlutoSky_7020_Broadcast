// SPDX-License-Identifier: Apache-2.0
#include "drm_text.h"
#include <string.h>

extern uint32_t drm_crc(const uint8_t *bits, int nbits, int degree, uint32_t poly);

void drm_text_init(drm_text *t){ memset(t, 0, sizeof *t); }

void drm_text_set(drm_text *t, const char *utf8){
    if (!utf8) utf8 = "";
    char cut[DRMT_MAXTEXT + 1];
    size_t len = strlen(utf8);
    if (len > DRMT_MAXTEXT){ // not in the middle of a multibyte character
        len = DRMT_MAXTEXT;
        while (len > 0 && (((unsigned char)utf8[len]) & 0xC0) == 0x80) len--;
    }
    memcpy(cut, utf8, len);
    cut[len] = 0;
    if (!strcmp(cut, t->text) && t->n > 0) return;
    if (!strcmp(cut, t->text) && len == 0) return;
    memcpy(t->text, cut, len + 1);
    t->toggle ^= 1;
    t->n = 0;
    t->pos = 0;
    if (len == 0) return;
    const int nseg = ((int)len + 15) / 16;
    for (int sg = 0; sg < nseg; sg++){
        const int off = sg * 16, n = (int)len - off > 16 ? 16 : (int)len - off;
        const int first = sg == 0, last = sg == nseg - 1;
        // header: toggle, first, last, command (0), field 1 = length - 1, field 2 = 1111 (first) or the segment number, field 3 = text control (0)
        const unsigned hdr = ((unsigned)t->toggle << 15) | ((unsigned)first << 14) | ((unsigned)last << 13) | ((unsigned)(n - 1) << 8) |
                             (unsigned)((first ? 0xF : sg) << 4);
        uint8_t seg[2 + 16 + 2 + 3], bits[(2 + 16) * 8];
        int sl = 0;
        seg[sl++] = (uint8_t)(hdr >> 8);
        seg[sl++] = (uint8_t)hdr;
        memcpy(seg + sl, cut + off, (size_t)n);
        sl += n;
        for (int i = 0; i < sl * 8; i++) bits[i] = (uint8_t)((seg[i >> 3] >> (7 - (i & 7))) & 1u);
        const uint32_t crc = drm_crc(bits, sl * 8, 16, 0x1021);
        seg[sl++] = (uint8_t)(crc >> 8);
        seg[sl++] = (uint8_t)crc;
        while (sl % DRMT_PIECE) seg[sl++] = 0;
        memset(t->piece[t->n++], 0xFF, DRMT_PIECE);          // the start of a segment
        for (int i = 0; i < sl; i += DRMT_PIECE) memcpy(t->piece[t->n++], seg + i, DRMT_PIECE);
    }
}

void drm_text_next(drm_text *t, uint8_t out[DRMT_PIECE]){
    if (t->n == 0){
        memset(out, 0, DRMT_PIECE);
        return;
    }
    memcpy(out, t->piece[t->pos], DRMT_PIECE);
    t->pos = (t->pos + 1) % t->n;
}
