# DRM+ (robustness mode E) transmitter

An own DRM+ modulator, written from ETSI ES 201 980 V4.3.1 (no code of other DRM projects is used). It is the first step towards
a DRM+ mode of the exciter: a signal generator that produces the complex baseband at 3.072 MS/s, which is the sample rate of the
PlutoSky's AD9361 path.

Status: **offline modulator and an independent checker; not yet on the Pluto and never received by a real DRM+ receiver.**

| | |
|---|---|
| `src/drm_e.[ch]` | channel coding (energy dispersal, convolutional mother code 1/6 with the punctured rates of tables 27/28, bit interleavers, 4-QAM and 16-QAM), FAC and SDC content, MSC cell interleaver (convolutional, D = 6), the time-frequency grid with all pilots (time, gain, AFS), OFDM (6912-point IDFT, guard interval 768 samples) |
| `src/drm_tables.h` | the pilot tables of the standard, **generated** by `tools/gen_drm_tables.py` from the text of the standard |
| `tools/drm_tx_file.c` | writes a signal file (float32 I/Q) with test bytes in stream 0 |
| `tests/test_drm_e.c` | PRBS against table 26, CRC property, the cell counts of the standard (244 FAC cells per frame, 936 SDC cells, 29842 MSC cells per super frame), payload size per protection level against table J.5, guard interval |
| `tests/check_drm.py` | independent receiver (numpy): FFT demodulation, pilot comparison, FAC and SDC with their CRC, MSC decoded with a Viterbi decoder to the transmitted bytes |

```
make test                                      # unit tests
build/drm_tx_file tx.cf32 4 pay.bin 4 3 0      # 4 super frames, 4-QAM, protection 3 (rate 1/2), SDC mode 0
python3 tests/check_drm.py tx.cf32 pay.bin 4 3 0
```

Checked so far: all 8 MSC protection levels give the payload of table J.5; the checker decodes FAC, SDC and every multiplex frame
bit-exact for 4-QAM protection 0..3 and 16-QAM protection 0..3 and both SDC modes. The checker shares no code with the
transmitter but is written by the same reading of the standard: a real receiver is still needed to rule out a common
misreading.

Status: the audio super frame, the SDC audio entity, the FPGA path (bitstream B1D00027, I/Q from the stock DMA path) and a
real-time program (`app/skypluto_drm.c`, started by the daemon with `M DRM`) exist. On the Pluto the program runs in real time
(about 0.4 s of CPU per 0.4 s super frame, no underflows). Received over the air through the TX1 -> RX2 coupler (capture at
3.072 MS/s, guard-interval timing, frame sync on the time references, pilot equalisation), the FAC and SDC of every frame pass
their CRC and the audio super frames decode without errors in a DRM-capable faad2 (test tool only).

Not yet: a check with a real DRM receiver, the spectrum mask, mono audio, and a menu entry in the encoder.

Spectrum mask: ETSI EN 302 245 V2.2.1 clause 4.2.5.2.2 (table 4, transmitters between 30 and 300 MHz: 0 dBc up to +-50 kHz, -30 dBc at 70, 
-50 at 100, -60 at 200, -65 at 300 and 500 kHz, in 1 kHz). `tools/mask_check.py` measures a signal against it. The modulator output 
passes with at least 15.7 dB margin (the tightest point is 70 kHz). Over the air, only the first 62 kHz can be judged: the 8-bit capture 
has a floor at -42 dBc, and the receiver has its own spur at 229 kHz in the capture (also with the transmitter off). A real test of 
the mask beyond 70 kHz needs a receiver with more dynamic range.
