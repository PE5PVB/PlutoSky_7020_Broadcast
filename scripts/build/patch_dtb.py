#!/usr/bin/env python3
"""Limit the SD controller of the Linux device tree to 25 MHz.

    patch_dtb.py <dtc> <devicetree.dtb in> <devicetree.dtb out>

The SD bus of the PlutoSky 7020 is marginal at 50 MHz high speed (see patch_uenv.py); Linux reads and writes the card too
(installs, updates), so its controller gets max-frequency = <25000000>, which also keeps it out of high-speed mode.
The tree is decompiled with dtc, the property is added to the node mmc@e0100000 (or sdhci@e0100000) and it is compiled again.
An existing max-frequency in that node is replaced, so the result is the same when the input was already patched.
"""
import re, subprocess, sys

dtc, src, dst = sys.argv[1:4]
dts = subprocess.run([dtc, '-I', 'dtb', '-O', 'dts', '-q', src], check=True, capture_output=True, text=True).stdout
m = re.search(r'\n(\s*)(mmc|sdhci)@e0100000 \{\n(.*?)\n\1\};', dts, re.S)
if not m:
    raise SystemExit('patch_dtb: node mmc@e0100000 not found')
indent = m.group(1) + '\t'
body = re.sub(r'\n\s*max-frequency = <[^>]*>;', '', '\n' + m.group(3))[1:]
body += f'\n{indent}max-frequency = <25000000>;'
dts = dts[:m.start(3)] + body + dts[m.end(3):]
out = subprocess.run([dtc, '-I', 'dts', '-O', 'dtb', '-q', '-o', dst, '-'], input=dts, check=True, capture_output=True, text=True)
check = subprocess.run([dtc, '-I', 'dtb', '-O', 'dts', '-q', dst], check=True, capture_output=True, text=True).stdout
assert re.search(r'@e0100000 \{[^}]*max-frequency = <0x17d7840>;', check), 'patch_dtb: property missing after compiling'
print(f'{dst}: SD controller limited to 25 MHz (max-frequency)')
