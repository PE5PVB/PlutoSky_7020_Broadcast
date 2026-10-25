#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Cross build of the DRM+ software for the Pluto's ARM (Cortex-A9, NEON) with the buildroot toolchain of the devkit. Output in build-arm/.
set -e
DK="${DK:-$HOME/fishball7020-fpga-devkit}"
GCC="$DK/firmware/src/buildroot/output/host/bin/arm-linux-gnueabihf-gcc"
[ -x "$GCC" ] || { echo "cross compiler not found: $GCC"; exit 1; }
cd "$(dirname "$0")/.."
mkdir -p build-arm
$GCC -O2 -ffunction-sections -fdata-sections -Wl,--gc-sections -mcpu=cortex-a9 -mfpu=neon -mfloat-abi=hard -ffast-math -Wall -Wextra -std=gnu11 -s app/skypluto_drm.c src/drm_audio.c src/drm_e.c src/drm_code.c src/drm_text.c \
    ../dab/src/aac_enc.c ../dab/src/aac_mdct.c ../dab/src/aac_huff_tab.c -o build-arm/skypluto-drm -lm -lpthread
$GCC -O2 -ffunction-sections -fdata-sections -Wl,--gc-sections -mcpu=cortex-a9 -mfpu=neon -mfloat-abi=hard -ffast-math -Wall -Wextra -std=gnu11 -s app/skypluto_drm30.c src/drm_audio.c src/drm30.c src/drm30_mod.c src/drm30_ofdm.c src/drm_e.c src/drm_code.c src/drm_text.c     ../dab/src/aac_enc.c ../dab/src/aac_mdct.c ../dab/src/aac_huff_tab.c -o build-arm/skypluto-drm30 -lm -lpthread
ls -l build-arm/skypluto-drm build-arm/skypluto-drm30
