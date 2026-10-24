// SPDX-License-Identifier: Apache-2.0
// The short label of a DAB label (EN 300 401 5.2.2.2): at most 8 of the label's characters, chosen by a 16-bit flag field
// in the FIG 1 (bit 15 = the label's first character). A short label that is not made of characters of the label, in the
// same order, cannot be sent.
#ifndef DAB_LABEL_H
#define DAB_LABEL_H

#include <string.h>

#define DAB_SHORT_MAX 8

// The flag field for 'sname' (at most 8 characters) inside 'label' (at most 16): the characters of one occurrence in the
// label when there is one (label "PE5PVB Radio", short "Radio"), else the first characters that follow each other in
// order ("PE5PVB Radio" -> "PERadio" is possible, "RadioPE" is not). An empty 'sname' gives the first 8 characters. Returns
// the flags, or -1 when 'sname' is longer than 8 characters or cannot be made from the label.
static inline int dab_short_flags(const char *label, const char *sname){
    const size_t ln = strlen(label), sn = strlen(sname);
    if (sn == 0) return 0xFF00;
    if (sn > DAB_SHORT_MAX || sn > ln) return -1;
    int flags = 0;
    for (size_t i = 0; i + sn <= ln; i++){
        if (memcmp(label + i, sname, sn)) continue;
        for (size_t k = 0; k < sn; k++) flags |= 0x8000 >> (i + k);
        return flags;
    }
    size_t j = 0;
    for (size_t i = 0; i < ln && j < sn; i++)
        if (label[i] == sname[j]){
            flags |= 0x8000 >> i;
            j++;
        }
    return j == sn ? flags : -1;
}

#endif
