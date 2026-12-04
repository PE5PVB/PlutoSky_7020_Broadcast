# Changelog

## v1.10 — December 2026

The big one: the exciter is no longer FM only. It can now also be a **DAB+ / DAB transmitter** and a **DRM+ / DRM30 transmitter**,
and it starts reliably from cold, with or without an SD card.

FPGA bitstream: **B1D00027** (v1.02 had B1D0001A).

### Highlights

- **DAB+ and DAB in Band III**: a complete multiplex of up to 8 services, with text (DLS), slideshow, programme guide (EPG) and clock time.
- **DRM+ and DRM30** (experimental): digital radio in a 100 kHz channel (DRM+) or 4.5–20 kHz (DRM30, with HE-AAC).
- **No more hangs at a cold start**: the memory now runs at 400 MHz, the SD card at 25 MHz, and every boot step is checked.
- **Boot without the SD card**: after one start from the card the firmware is also in the board's flash; flip the BOOT switch and the card is no longer needed.
- **Better FM**: a channel filter, mask control on the real spectrum, a narrower TX filter, an RDS decoder of your own signal, and faster calibration.

### Before you upgrade — things that behave differently

- **Copy all files of the `sdcard` folder, including the `qspi` folder**, to the SD card. Your settings in the Pluto's flash (`/mnt/jffs2`) are kept.
- **The deviation now simply follows the input.** The FPGA limiter is **off** by default (`B 0`) and the scale is fixed at `K 133` (0 dBFS = 99.75 kHz deviation).
  Switch the limiter on with `B 1` if your encoder does not limit itself.
- **The mask guard is off by default** (`G 1` to switch it on). When it is on and has lowered the deviation, it now comes back up within minutes instead of hours.
- **Recalibration on temperature is off by default** (`CT 1` to switch it on). Calibration still happens on every tune, at every start of the transmitter and with `CAL`.
- **Check sums on the serial line**: the encoder may now add a check sum to each line. Once the Pluto has seen one valid check sum, it refuses lines without one
  (this protects against damaged lines on a noisy wire). The PicoAudio encoder supports this.
- The directional coupler from TX1 to RX2 is still needed (as in v1.02). Do not use TX2.

### New: DAB+ and DAB

- **Modes**: choose FM or DAB+ in the web interface (Control) or with `M FM` / `M DAB`. DAB only transmits in Band III (174–240 MHz); a frequency outside Band III switches back to FM.
- **The service from the I2S input** (stereo, 48 kHz) is encoded on the Pluto with an own AAC encoder (DAB+) or MPEG-1 Layer II (classic DAB, 112–192 kbit/s).
- **A multiplex of up to 8 services**. Besides the service from the I2S input:
  - DAB+ streams from **ODR-AudioEnc over ZeroMQ** (the bitrate is followed automatically; a broken connection is replaced);
  - or the **whole ensemble from an external multiplexer** (ODR-DabMux) over **EDI**.
- **Per service**: label and short label, programme type, protection level, **DLS text**, a **MOT slideshow** (upload slides in the web interface or over the serial line)
  and a **programme guide (EPG)** that you plan in the web interface (daily, weekdays, weekend, weekly or one-off).
- **Date and time** are sent (once the Pluto knows the time).
- **Changing the layout does not interrupt the broadcast**: new services, bitrates or IDs are announced and switched over cleanly (multiplex reconfiguration).
- The DAB settings can also be read and set from the encoder over the serial line (`?MUX`, `DBR`, `DSV`, `DSH`, `DPT` and more; see `docs/serial-protocol.md`).
- Tested with welle.io, AbracaDABra and hardware DAB radios. Tip: some receivers refuse a sub-channel larger than 240 CU (for example 192 kbit/s at protection 1A);
  the web interface warns about this.

### New: DRM+ and DRM30 (experimental)

- **DRM+** (`M DRM`): 100 kHz wide, 4-QAM or 16-QAM, mono or stereo AAC, text messages. The carrier can be anywhere from 70 MHz to 6 GHz.
- **DRM30** (`M DRM30`): robustness modes A–D, 4.5 to 20 kHz wide, 16- or 64-QAM, with **HE-AAC** (an own SBR encoder; better sound at low bitrates) or plain AAC-LC.
- Checked with our own receiver tools and a DRM-capable decoder, both on files and over the air through the coupler.
  **Not yet tested with a hardware DRM receiver** — feedback is welcome.

### Start-up and reliability

- **Cold-start hangs fixed.** The PlutoSky 7020 could hang at a random point when switched on cold (silent, in U-Boot, at `Starting kernel`, or a kernel panic);
  a reset on a warm board always worked. Two causes were found and fixed:
  - the **DDR memory lost writes at 533 MHz** on a cold board with this FPGA design: it now runs at **400 MHz** (still far more bandwidth than needed);
  - the **SD bus was marginal at 50 MHz**: U-Boot and Linux now use **25 MHz**.
- **Every boot step is checked**: the bitstream and U-Boot carry a checksum, and the kernel, device tree and file system are verified after loading; on a read error U-Boot tries again (up to 5 times).
- **No countdown at start-up** any more: a stray character on the debug console can no longer stop the Pluto at the `Pluto>` prompt.
- **Boot without the SD card (QSPI flash)**: at every start from the SD card, the firmware is written into the board's flash when it is not there yet (takes about a minute,
  the log is in `/mnt/jffs2/qspi.log`). Then set the BOOT switch to QSPI (`SW1 1`, `SW2 0`) and the card can come out. To update: switch back to SD, start once with the new card, switch to QSPI again.
- **Watchdog for the transmitter signal**: if the radio chip falls back to an unmodulated carrier, the daemon restarts the signal source within about 15 seconds.
- **Fixed**: after DAB or DRM the FM carrier could stay unmodulated until a reboot.

### FM exciter

- **Channel filter on the FM signal** (`CF`): cuts the RF skirts at ±120…160 kHz (seven widths, off by default), so the mask is kept without limiting the deviation.
- **Mask control** (`MG <dB>`): the FPGA now limits on the predicted SM.1268 spectrum, block by block, instead of on the deviation alone: louder audio at the same mask margin.
- **TX analog bandwidth** of the radio chip set to **1.6 MHz** (`TB`; was 18 MHz): less DAC noise and fewer images far from the carrier.
- **RDS decoder of your own transmission** (`?RD`, shown in the web interface): PI, PTY, PS, RadioText and clock time, decoded from the coupler path.
- **Carrier S/N** is measured during the automatic nulling (residual FM, typically ≥ 95 dB) and shown in the web interface.
- **Faster calibration** and **stored calibrations**: on the same frequency after a reboot the last calibration is restored instead of measured again.
- Limiter ceiling (`H`) up to 150 kHz; more measurements (`?SA` stereo alignment, `?SD` carrier offset, extra fields in `?M`).
- I2S input: format detection is more robust (a low bass tone could flip it), and the I2S pins are filtered against glitches.

### Control, serial line and web interface

- The web interface follows the mode: FM-only parts are hidden in DAB+/DRM, and the multiplex settings open from the Control tab.
- Serial line: optional check sums (`*hh` XOR or `#hh` CRC-8), damaged commands are refused instead of acted on (a stray `E` no longer switches the transmitter off),
  and no characters are lost on long lines any more.
- The boot screen on the encoder shows `v1.10`; `?V` reports `ver=1.10 bit=B1D00027`.
- Smaller programs, so everything fits in the Pluto's small flash partition.

### For developers

- `scripts/build/make_sdcard.sh` builds the complete SD-card set (including the `qspi` folder and the DAB/DRM programs) from the devkit output in one step,
  and refuses an FSBL that does not run the memory at 400 MHz.
- The DAB/DRM programs (`skypluto-dab`, `skypluto-drm`, `skypluto-drm30`, `skypluto-heaac`) are in the ramdisk and run from there (`/usr/share/skypluto`);
  copies in `/mnt/jffs2` are only a fallback and can be removed to free flash.
- After a change to `system_bd.tcl`, build the FPGA project from scratch (see the README, *Building from source*).

---

## v1.02 — 4 October 2026

- Automatic LO and image nulling through a directional coupler from TX1 to RX2; I/Q gain and skew correction in the FPGA (B1D0001A).

## v1.00 — 1 October 2026

- First release: FM broadcast exciter on the SD card.
