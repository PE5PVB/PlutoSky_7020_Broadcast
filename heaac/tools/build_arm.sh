#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Cross build of the HE-AAC add-on for the Pluto's ARM (Cortex-A9, NEON) with the buildroot toolchain of the devkit: build-arm/skypluto-heaac.
set -e
DK="${DK:-$HOME/fishball7020-fpga-devkit}"
GCC="$DK/firmware/src/buildroot/output/host/bin/arm-linux-gnueabihf-gcc"
[ -x "$GCC" ] || { echo "cross compiler not found: $GCC"; exit 1; }
cd "$(dirname "$0")/.."
make -s BUILD=build-arm CC="$GCC" LDFLAGS="-s -Wl,--gc-sections" CFLAGS="-O2 -ffunction-sections -fdata-sections -mcpu=cortex-a9 -mfpu=neon -mfloat-abi=hard -ffast-math -Wall -Wextra -std=gnu11" all
ls -la build-arm/skypluto-heaac
