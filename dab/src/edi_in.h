// SPDX-License-Identifier: Apache-2.0
// EDI input over TCP (ETSI TS 102 693 with the AF layer of TS 102 821): an external DAB multiplexer (ODR-DabMux or any other
// that speaks EDI) delivers the ensemble transport interface frame by frame: the FIC and the sub-channels of every 24 ms CIF.
// Over TCP there is no PFT layer (no fragmentation, no FEC); the AF packets follow each other in the byte stream.
//
// Understood: AF packets (CRC checked when the CF flag is set) with the TAG items *ptr ("DETI"), deti (frame count, ETI
// header, FIC of 96 bytes = mode I) and est<n> (sub-channel id, start address, protection and the stream). Everything else
// (info, nasc, frpd, *dmy, other protocols) is skipped. The time stamp of the frame is ignored: this is one transmitter,
// not a single frequency network.
//
// The connection: "tcp://host:port" connects to a multiplexer that listens (ODR-DabMux does), "tcp://:port" listens for a
// multiplexer that connects; a bare "port" listens. A lost connection is taken up again (connect: every 2 s; listen: the next
// one replaces the old).
#ifndef EDI_IN_H
#define EDI_IN_H

#include "dab_mod.h"
#include <stddef.h>
#include <stdint.h>

#define EDI_DATA_MAX 6144 // bytes of sub-channel data in one frame (at most 864 CU at code rate 1/4 = 1728 bytes)

typedef struct {
    unsigned dlfc;             // frame count 0..4999 (one per 24 ms)
    int      gap;              // 1: not the frame that follows the one before (lost frames, new connection)
    int      nsub;
    dab_edi_sub sub[DAB_EDI_MAX_SUB];
    uint32_t off[DAB_EDI_MAX_SUB]; // offset of the stream of sub-channel i in data[]
    uint8_t  fic[96];
    uint8_t  data[EDI_DATA_MAX];
} edi_frame;

typedef struct {
    int           connected;
    char          peer[48];
    unsigned      fill;        // frames waiting
    unsigned long frames;      // frames accepted
    unsigned long bad_crc;     // AF packets with a wrong CRC
    unsigned long bad_frame;   // frames that could not be used (no FIC, a mode other than I, too much data)
    unsigned long resync;      // bytes skipped to find the next AF packet
    unsigned long dup;         // frame counts seen twice
    unsigned long gaps;        // jumps in the frame count
    unsigned long dropped;     // frames thrown away because the queue was full
    unsigned long bytes;       // bytes received
} edi_stats;

typedef struct edi_in edi_in;

edi_in  *edi_open(const char *spec);            // NULL: bad spec; the connection is made in the background
void     edi_close(edi_in *e);
// the oldest frame waiting, copied to *f (and removed): 1, or 0 if there is none
int      edi_pop(edi_in *e, edi_frame *f);
unsigned edi_fill(edi_in *e);
// throw away the n oldest frames
void     edi_drop(edi_in *e, unsigned n);
void     edi_get_stats(edi_in *e, edi_stats *s);

// Feed a frame to the modulator (dab_mod_open_edi) keeping to the transmission frame: it starts with a frame whose count is a
// multiple of 4, and after lost frames the unfinished transmission frame is dropped. Returns 1 when a transmission frame is
// complete (dab_mod_phase_words / dab_mod_frame), 0 when more are needed, -1 when the frame was skipped (waiting for the start
// of a transmission frame).
int      edi_feed(dab_mod *m, const edi_frame *f);

// parsing, exported for the tests: feed bytes of the stream; each complete frame found goes to the callback
typedef void (*edi_frame_cb)(void *ctx, const edi_frame *f);
typedef struct edi_parser edi_parser;
edi_parser *edi_parser_new(edi_frame_cb cb, void *ctx);
void        edi_parser_free(edi_parser *p);
void        edi_parser_feed(edi_parser *p, const uint8_t *buf, size_t n);
void        edi_parser_stats(const edi_parser *p, edi_stats *s);

#endif
