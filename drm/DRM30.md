# DRM30 (robustness modes A, B, C, D) next to DRM+ (mode E)

Same standard (ETSI ES 201 980 V4.3.1), other waveform: 4.5..20 kHz channels, 400 ms transmission frames, three frames per
super frame, 4-QAM FAC (65 cells) and SDC, MSC with 16-QAM or 64-QAM (multilevel coding). The AD9361 cannot go below 70 MHz,
so this is a DRM30 signal on VHF and higher: for SDR receivers and tests, not a broadcast band of the standard.

## What is shared with mode E (drm_e.c)

Energy dispersal, CRCs, the mother code and puncturing, bit interleaver, QAM mapping, the MSC cell interleaver (short, or long
with D = 5 for A..D), the audio super frame container.  What differs:

| | A | B | C | D |
|---|---|---|---|---|
| Tu / Tg | 24 / 2,67 ms | 21,33 / 5,33 ms | 14,67 / 5,33 ms | 9,33 / 7,33 ms |
| symbols per frame | 15 | 15 | 20 | 24 |
| samples per useful part at 48 kHz | 1152 | 1024 | 704 | 448 |
| gain reference pattern (table 58) | 2+4(s mod 5)+20p | 1+2(s mod 3)+6p | 1+2(s mod 2)+4p | 1+(s mod 3)+3p |
| SDC symbols | 0, 1 | 0, 1 | 0, 1, 2 | 0, 1, 2 |

## Stages

1. **Tables** (done): `tools/gen_drm30_tables.py` -> `src/drm30_tables.h` (frequency, time and FAC cell positions, gain reference
   matrices), read from the text of the standard.
2. **Grid of A..D** (done): `src/drm30.[ch]`, carriers per spectrum occupancy 0..5, unused carriers, power boosts, pilot phases, FAC and
   SDC cells. `tests/test_drm30_grid.c`: the number of MSC cells per super frame is equal to tables 41..44 for all 16
   configurations of the standard.
3. **Coding** (done, equal error protection): `src/drm_code.[ch]` (shared with mode E: mother code 1/6, all code rates of tables 29..32, 36..39,
   64-QAM with three levels), `src/drm30_mod.[ch]` (FAC of 72 bits with rate 3/5, SDC with 4- or 16-QAM, MSC with 16- or 64-QAM, short
   or long (D = 5) cell interleaving, dummy cells). `tools/drm30_tx_cells.c` writes the cells; `tests/check_drm30.py` builds the grid itself
   and decodes FAC, SDC and every multiplex frame: all 320 combinations of mode, occupancy, constellation, protection, SDC mode and
   interleaving depth are bit-exact. Not done: unequal error protection (part A), the label of the SDC is cut to what fits in a narrow channel.
4. Content: FAC and SDC for A..D (spectrum occupancy, interleaver depth, audio at 24 kHz without SBR).
5. OFDM at 48 kHz and an interpolator to the 3.072 MS/s of the DMA path, and the check with the independent receiver
   (`tests/check_drm.py` extended to A..D).
6. Real-time program and daemon (`M DRM30`), measured over the air.
