#!/bin/bash
# Assembles the SD-card set of a release from the devkit build (firmware/output) and this repository, with the protections
# against SD-card read errors at a cold start:
#   BOOT.bin           FSBL with the DDR at 400 MHz (checked: at 533 MHz a cold board loses DDR writes), rebuilt from the devkit's own ingredients (FSBL, the bitstream of the platform the output was built
#                      from, U-Boot) with an MD5 checksum on the bitstream and on U-Boot (boot_checksum.bif); before that the
#                      same ingredients are packed without checksums and must give exactly the devkit's BOOT.bin, so the
#                      release cannot pick up a different bitstream or U-Boot by accident
#   uEnv.txt           bootdelay=-2, the SD bus at 25 MHz instead of 50 MHz high speed, and an sdboot that verifies what it
#                      loaded and retries (patch_uenv.py)
#   devicetree.dtb     the devkit's, with the SD controller limited to 25 MHz for Linux too (patch_dtb.py)
#   uramdisk.image.gz  the devkit ramdisk with the control software of this repository (build_daemon.sh + make_ramdisk.py) and
#                      the DAB/DRM programs (dab/, drm/, heaac/ tools/build_arm.sh), which run from the ramdisk
#   uImage             as built by the devkit
#   MD5SUMS.txt
#   qspi/              boot.img + skypluto.itb + MD5SUMS: written into the QSPI flash by the ramdisk at an SD boot, so the
#                      Pluto can then boot from the flash (BOOT switch on QSPI) without the card (make_qspi.py)
#
#   DK    the fishball7020-fpga-devkit checkout (default: ~/fishball7020-fpga-devkit)
#   OUT   the folder to write the set to (default: <repository>/out/release/sdcard); only the six files of the set are
#         replaced in it, nothing else is removed
set -e
HERE="$(cd "$(dirname "$0")/../.." && pwd)"
DK="${DK:-$HOME/fishball7020-fpga-devkit}"
OUT="${OUT:-$HERE/out/release/sdcard}"
FW="$DK/firmware"
DKOUT="$FW/output"
BG="$FW/src/bootgen/bootgen"
[ -x "$BG" ] || { echo "bootgen not found: $BG"; exit 1; }
for f in BOOT.bin uImage devicetree.dtb uEnv.txt uramdisk.image.gz xsa-provenance.txt; do
  [ -f "$DKOUT/$f" ] || { echo "missing in the devkit output: $DKOUT/$f"; exit 1; }
done
WORK="$(mktemp -d)"; trap 'rm -rf "$WORK"' EXIT

# 1. BOOT.bin with checksums, from the ingredients of the devkit output
XSA=$(sed -n 's/^source: *//p' "$DKOUT/xsa-provenance.txt")
BITMD5=$(sed -n 's/^bitstream_md5: *//p' "$DKOUT/xsa-provenance.txt")
[ -f "$XSA" ] || { echo "the platform the devkit output was built from is gone: $XSA"; exit 1; }
# the FSBL must run the DDR at 400 MHz (DDR_CLK_CTRL 0x18400003; 533 MHz = 0x0C200003): at 533 MHz a cold board with this
# design in the FPGA loses DDR writes. The value comes from the hardware platform (system_bd.tcl of this repository).
grep -q '0x18400003U' "$FW/src/hdl/fsbl/build/app/src/ps7_init.c" || {
  echo "the devkit FSBL does not set the DDR to 400 MHz: build the bitstream with this repository's system_bd.tcl"; exit 1; }
cp "$FW/src/hdl/fsbl/build/app/Debug/fsbl.elf" "$WORK/fsbl.elf"
python3 -c 'import sys, zipfile; sys.stdout.buffer.write(zipfile.ZipFile(sys.argv[1]).read("system_top.bit"))' "$XSA" > "$WORK/system_top.bit"
cp "$FW/src/u-boot-xlnx/u-boot" "$WORK/u-boot.elf"
[ "$(md5sum < "$WORK/system_top.bit" | cut -d' ' -f1)" = "$BITMD5" ] || { echo "the bitstream in $XSA is not the one of the devkit output"; exit 1; }
printf 'img : {\n  [bootloader] fsbl.elf\n  system_top.bit\n  u-boot.elf\n}\n' > "$WORK/plain.bif"
cp "$HERE/scripts/build/boot_checksum.bif" "$WORK/checksum.bif"
(cd "$WORK" && "$BG" -image plain.bif -arch zynq -o BOOT.plain.bin -w >/dev/null && "$BG" -image checksum.bif -arch zynq -o BOOT.bin -w >/dev/null)
cmp -s "$WORK/BOOT.plain.bin" "$DKOUT/BOOT.bin" || { echo "the ingredients do not reproduce the devkit's BOOT.bin (was something rebuilt since?)"; exit 1; }
python3 - "$WORK/BOOT.plain.bin" "$WORK/BOOT.bin" <<'EOF'
# the checksummed image must hold exactly the same partition contents, with the checksum flag on partitions 1 and 2
import struct, sys
def parts(p):
    b = open(p, 'rb').read(); t = struct.unpack_from('<I', b, 0x9C)[0]; r = []
    for i in range(3):
        h = struct.unpack_from('<16I', b, t + 64 * i); r.append((b[h[5] * 4:h[5] * 4 + h[2] * 4], h[6]))
    return r
a, b = parts(sys.argv[1]), parts(sys.argv[2])
assert all(x[0] == y[0] for x, y in zip(a, b)), 'partition contents differ'
assert b[1][1] & 0x7000 and b[2][1] & 0x7000 and not b[0][1] & 0x7000, 'checksum flags not as expected'
print('BOOT.bin: same FSBL, bitstream and U-Boot as the devkit output; MD5 checksums on bitstream and U-Boot')
EOF

# 2. the control software and the ramdisk
OUT_BUILD="$WORK/build"; mkdir -p "$OUT_BUILD" "$WORK/ctl"
DK="$DK" OUT="$OUT_BUILD" bash "$HERE/scripts/build/build_daemon.sh" | tail -2
cp "$OUT_BUILD/skypluto-ctl" "$OUT_BUILD/skypluto-mask" "$WORK/ctl/"
for m in dab drm heaac; do DK="$DK" bash "$HERE/$m/tools/build_arm.sh" > /dev/null; done
cp "$HERE/dab/build-arm/skypluto-dab" "$HERE/drm/build-arm/skypluto-drm" "$HERE/drm/build-arm/skypluto-drm30" "$HERE/heaac/build-arm/skypluto-heaac" "$WORK/ctl/"
(cd "$WORK/ctl" && md5sum skypluto-dab skypluto-drm skypluto-drm30 skypluto-heaac)
for f in autorun.sh skypluto-supervise.sh skypluto-wfm.sh skypluto-cmd.sh; do tr -d '\r' < "$HERE/scripts/$f" > "$WORK/ctl/$f"; chmod 755 "$WORK/ctl/$f"; done

# 3. the set
mkdir -p "$OUT"
rm -f "$OUT/BOOT.bin" "$OUT/uImage" "$OUT/devicetree.dtb" "$OUT/uEnv.txt" "$OUT/uramdisk.image.gz" "$OUT/MD5SUMS.txt"
cp "$WORK/BOOT.bin" "$OUT/BOOT.bin"
cp "$DKOUT/uImage" "$OUT/"
python3 "$HERE/scripts/build/patch_dtb.py" "$FW/src/linux/scripts/dtc/dtc" "$DKOUT/devicetree.dtb" "$OUT/devicetree.dtb"
python3 "$HERE/scripts/build/patch_uenv.py" "$DKOUT/uEnv.txt" "$OUT/uEnv.txt"
python3 "$HERE/scripts/build/make_ramdisk.py" "$DKOUT/uramdisk.image.gz" "$WORK/ctl" "$OUT/uramdisk.image.gz"
(cd "$OUT" && md5sum BOOT.bin uImage devicetree.dtb uEnv.txt uramdisk.image.gz > MD5SUMS.txt && cat MD5SUMS.txt)

# 4. the QSPI images (folder qspi): the ramdisk writes them into the flash when the Pluto boots from this card, after which it can
#    boot from the flash without the card (make_qspi.py). FSBL + U-Boot without the bitstream (U-Boot loads it from the FIT).
printf 'img : {\n  [bootloader] fsbl.elf\n  [checksum=md5] u-boot.elf\n}\n' > "$WORK/qspi.bif"
(cd "$WORK" && "$BG" -image qspi.bif -arch zynq -o boot-qspi.bin -w >/dev/null)
cp "$OUT/uImage" "$OUT/devicetree.dtb" "$OUT/uramdisk.image.gz" "$WORK/"
rm -rf "$OUT/qspi"
python3 "$HERE/scripts/build/make_qspi.py" "$WORK" "$OUT/qspi" "$FW/src/u-boot-xlnx/tools/mkimage" "$FW/src/linux/scripts/dtc"
cat "$OUT/qspi/MD5SUMS"
echo "SD-card set in $OUT"
