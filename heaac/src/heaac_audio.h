// SPDX-License-Identifier: Apache-2.0
// DRM audio super frame with AAC + SBR (ETSI ES 201 980 clauses 5.3.1 and 5.4.2) for the robustness modes A..D: 10 frames of 960 core
// samples at 24 kHz (output 48 kHz, 400 ms). The layout is that of drm/src/drm_audio.h (drm_audio_parse() and drm_audio_logical()
// split it): 9 frame borders of 12 bits and 4 spare bits, 10 CRC bytes of the AAC parts, then the frames; each frame is the AAC
// data, zero bytes, and the SBR data (its own CRC byte first) written backwards into the last bytes.
#ifndef HEAAC_AUDIO_H
#define HEAAC_AUDIO_H

#include <stdint.h>

#define HEAAC_SUPER_SAMPLES 19200 // output samples per channel in a super frame (48 kHz, 400 ms)

typedef struct heaac_audio heaac_audio;

// super_bytes: size of the audio super frame; mono: one channel; start_freq / stop_freq: SBR band limits (see sbr_enc.h)
heaac_audio *heaac_audio_open(int super_bytes, int mono, int start_freq, int stop_freq);
void         heaac_audio_close(heaac_audio *a);
// pcm: HEAAC_SUPER_SAMPLES stereo samples interleaved (also for mono: the channels are averaged); out: super_bytes bytes
int          heaac_audio_superframe(heaac_audio *a, const float *pcm, uint8_t *out);
// the audio coding bytes for the SDC (type 9, ES 201 980 clause 6.4.3.9) are the same as without SBR but for the SBR flag
int          heaac_audio_crossover_hz(const heaac_audio *a);

#endif
