// SPDX-License-Identifier: Apache-2.0
// SBR (spectral band replication) encoder for DRM (ETSI ES 201 980 clause 5.4.2, the SBR tool of ISO/IEC 14496-3): the AAC core runs
// at half the output rate (24 kHz core, 48 kHz output; frames of 960 core samples = 1920 output samples = 30 QMF slots = 15 SBR time
// slots). Per frame this makes the SBR data of one single envelope (frame class FIXFIX), without coupling, inverse filtering or
// added harmonics. The bit stream is returned as one bit per byte in the order of the syntax; the DRM frame packer writes it
// reversed into the end of the frame.
#ifndef SBR_ENC_H
#define SBR_ENC_H

#include <stdint.h>

#define SBR_OUT_SAMPLES  1920 // output samples per channel and frame (48 kHz)
#define SBR_CORE_SAMPLES 960  // core samples per channel and frame (24 kHz)
#define SBR_MAX_BITS     2048 // largest SBR payload of a frame, bits

typedef struct sbr_enc sbr_enc;

typedef struct {
    int channels;    // 1 or 2
    int start_freq;  // bs_start_freq 0..15: the first SBR QMF band k0 = 11 + offset (48 kHz): 24 kHz output of 64 bands = 375 Hz each
    int stop_freq;   // bs_stop_freq 0..13
    int lo_res;      // 1: the envelope uses the low frequency resolution (fewer bits)
    int noise_index; // noise floor level index 0..30 (0 = strong noise, 30 = none), fixed
} sbr_cfg;

sbr_enc *sbr_enc_open(const sbr_cfg *cfg);
void     sbr_enc_close(sbr_enc *e);
// the first SBR band (k0) and the crossover frequency in Hz: the core must code up to there
int      sbr_enc_k0(const sbr_enc *e);
int      sbr_enc_crossover_hz(const sbr_enc *e);
// One frame. in: SBR_OUT_SAMPLES samples per channel, interleaved if stereo (full scale +-1.0). core: SBR_CORE_SAMPLES samples per
// channel (interleaved), the input low-pass filtered and decimated by 2 for the AAC core. bits: the SBR payload (CRC byte,
// header flag, header, data), one bit per byte; *nbits its length. With send_header the SBR header is included.
int      sbr_enc_frame(sbr_enc *e, const float *in, float *core, uint8_t *bits, int *nbits, int send_header);
// calibration and diagnostics (tests): the energy offset in 1.5 dB steps added to every envelope value
void     sbr_enc_set_gain_steps(sbr_enc *e, int steps);

#endif
