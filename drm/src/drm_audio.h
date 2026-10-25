// SPDX-License-Identifier: Apache-2.0
// DRM audio super frame (ETSI ES 201 980 clause 5.2 and 5.4.1, tables 10 and 11) for robustness mode E: 10 AAC frames of 960 samples at
// 48 kHz (200 ms) with the frame borders and CRC bytes, carried by two logical frames of the MSC.
#ifndef DRM_AUDIO_H
#define DRM_AUDIO_H

#include <stdint.h>

#define DRMA_FRAMES   10                       // AAC frames per audio super frame (48 kHz)
#define DRMA_SAMPLES  960                      // samples per channel per AAC frame
#define DRMA_HEADER   14                       // bytes: 9 borders of 12 bits and 4 spare bits
#define DRMA_OVERHEAD (DRMA_HEADER + DRMA_FRAMES) // header and the CRC bytes
#define DRMA_MAXF     5000                     // bytes of a frame at most (the last one carries what is left over)
#define DRMA_MAXBORDER 4095                    // the frame borders have 12 bits

typedef struct drm_audio drm_audio;

// super_bytes: size of the audio super frame = 2 x the bytes of a logical frame; bandwidth_hz of the audio
drm_audio *drm_audio_open(int super_bytes, int bandwidth_hz, int mono);   // mono: the stereo input is averaged
// the same at another core sampling rate: 48000 (mode E, 200 ms per super frame) or 24000 (modes A..D, 400 ms), 10 frames of 960 samples
drm_audio *drm_audio_open_sr(int super_bytes, int bandwidth_hz, int mono, int sample_rate);
void       drm_audio_close(drm_audio *a);
// pcm: 10 x 960 stereo samples interleaved (also for mono) (+-1.0, 200 ms); out: super_bytes bytes. Returns 0, or -1.
int        drm_audio_superframe(drm_audio *a, const float *pcm, uint8_t *out);
// Splits a super frame into its frames (as the decoder gets them: CRC byte first). Returns the number of frames (10) or -1.
int        drm_audio_parse(const uint8_t *super, int super_bytes, uint8_t frames[DRMA_FRAMES][DRMA_MAXF], int len[DRMA_FRAMES]);

// Splits an audio super frame of 2 x (pb - text) bytes over the two logical frames of pb bytes; with text != 0 the last four bytes of
// each logical frame are the next pieces of the text message.
struct drm_text;
void       drm_audio_logical(const uint8_t *super, int pb, struct drm_text *text, uint8_t *lf0, uint8_t *lf1);

#endif
