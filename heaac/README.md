# HE-AAC add-on for DRM30

AAC + SBR (ETSI ES 201 980 clauses 5.3.1 and 5.4.2) for the robustness modes A..D: the AAC core runs at 24 kHz, the SBR doubles the
output to 48 kHz, so the audio band reaches about 16 kHz at 25..31 kbit/s where plain AAC-LC stops at about 9..12 kHz.

* `skypluto-heaac` is a separate program (build: `tools/build_arm.sh`, about 46 kB). `skypluto-drm30` starts it when it finds it
  (first `/mnt/jffs2/skypluto-heaac`, then `skypluto-heaac` in the root of the FAT partition of the SD card, which the daemon mounts
  read-only for a moment and copies to `/tmp`) and feeds it 48 kHz audio; without it the built-in AAC-LC encoder is used.
* `D3H 0|1` switches the use of the add-on off or on (default on), `?D3H` shows `h=` and `addon=`; the status line of
  `?DAB` has `he=1` while it runs.
* `src/sbr_enc.*`: the SBR encoder (QMF analysis, band tables, one envelope per frame, noise floor, bit stream and CRC),
  `src/heaac_audio.*`: the audio super frame (AAC frames from `../dab/src/aac_enc.c`, SBR data written backwards at the end of each
  frame), `app/skypluto_heaac.c`: the program (stdin: 19200 stereo float samples per super frame, stdout: the super frame).
* Tests: `tests/test_sbr_fdk.c` and `tests/test_heaac_super.c` decode our frames with a DRM-capable fdk-aac (a local test tool, build
  `make build/test_heaac_super FDK=<fdk-aac source dir with build/libfdk-aac.a>`); the long-term spectrum of the decoded signal
  matches the input within about 1 dB up to the SBR stop frequency.
* Licences and patents: see NOTICE.
