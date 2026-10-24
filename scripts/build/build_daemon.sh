#!/bin/bash
# Builds the control daemon (skypluto-ctl) and the mask tool (skypluto-mask) for the Pluto's ARM CPU with the devkit's cross compiler.
# The mask tool is built with -O3 -ffast-math (Cortex-A9, NEON/VFP).
#
#   DK    the fishball7020-fpga-devkit checkout (default: ~/fishball7020-fpga-devkit)
#   OUT   where the sources are staged and the binaries are written (default: <repository>/out/build)
set -e
HERE="$(cd "$(dirname "$0")/../.." && pwd)"
DK="${DK:-$HOME/fishball7020-fpga-devkit}"
OUT="${OUT:-$HERE/out/build}"
GCC="$DK/firmware/src/buildroot/output/host/bin/arm-linux-gnueabihf-gcc"
[ -x "$GCC" ] || { echo "cross compiler not found: $GCC (set DK to your devkit checkout)"; exit 1; }
mkdir -p "$OUT"
# stage the sources with Unix line endings (a Windows checkout may have CRLF)
for f in skypluto-ctl.c skypluto-mask.c web_index.h; do tr -d '\r' < "$HERE/src/$f" > "$OUT/$f"; done
# the DAB multiplex layout and the EPG planner + SPI encoder, shared with skypluto-dab
for f in mux_conf.c mux_conf.h dab_label.h epg_plan.c epg_plan.h dab_spi.c dab_spi.h; do tr -d '\r' < "$HERE/dab/src/$f" > "$OUT/$f"; done
$GCC -O2 -s -Wall -Wno-unused-variable -o "$OUT/skypluto-ctl" "$OUT/skypluto-ctl.c" "$OUT/mux_conf.c" "$OUT/epg_plan.c" "$OUT/dab_spi.c" -lm -lpthread
$GCC -O3 -s -mcpu=cortex-a9 -mfpu=neon -ffast-math -Wall -o "$OUT/skypluto-mask" "$OUT/skypluto-mask.c" -lm -lpthread
ls -l "$OUT/skypluto-ctl" "$OUT/skypluto-mask"
md5sum "$OUT/skypluto-ctl" "$OUT/skypluto-mask"
