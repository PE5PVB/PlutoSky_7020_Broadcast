#!/usr/bin/env python3
"""Make the U-Boot environment of the SD card (uEnv.txt) robust against SD-card read errors at a cold start.

    patch_uenv.py <uEnv.txt in> <uEnv.txt out>

Some SD cards (seen with old SD 2.0 cards: 'APPSD' 120 MB, 'SD02G' 2 GB) return corrupt data on the first reads after a cold
power-on. U-Boot then stopped with 'Bad Data CRC', or booted a corrupt device tree and the kernel hung. Two changes:

  bootdelay=-2   boot at once and ignore keys: a stray character on the debug console during the countdown no longer leaves
                 the Pluto at the Pluto> prompt (re-enable the prompt by setting it back to 3 on the card)
  sdboot         after loading, the kernel and the ramdisk are checked (iminfo verifies their checksum) and the device tree is
                 read twice and compared; on any error the card is re-initialised (mmc rescan) and everything is loaded again,
                 up to 5 times

The input may already be patched: the result is the same.
"""
import sys

SDBOOT = ('sdboot=if mmcinfo; then run uenvboot; for t in 1 2 3 4 5; do echo Copying Linux from SD to RAM...; '
          'if load mmc 0 ${fit_load_address} ${kernel_image} && iminfo ${fit_load_address} && '
          'load mmc 0 ${devicetree_load_address} ${devicetree_image} && load mmc 0 0x3000000 ${devicetree_image} && '
          'cmp.b ${devicetree_load_address} 0x3000000 ${filesize} && '
          'load mmc 0 ${ramdisk_load_address} ${ramdisk_image} && iminfo ${ramdisk_load_address}; '
          'then bootm ${fit_load_address} ${ramdisk_load_address} ${devicetree_load_address}; fi; '
          'echo Read error, trying again; mmc rescan; done; fi')


def patch(text):
    lines = text.replace('\r\n', '\n').split('\n')
    seen = {'bootdelay': 0, 'sdboot': 0}
    for i, l in enumerate(lines):
        if l.startswith('bootdelay='):
            lines[i] = 'bootdelay=-2'
            seen['bootdelay'] += 1
        elif l.startswith('sdboot='):
            lines[i] = SDBOOT
            seen['sdboot'] += 1
    for k, n in seen.items():
        if n != 1:
            raise SystemExit(f'patch_uenv: expected one {k}= line, found {n}')
    # the device tree is loaded a second time at 0x3000000 for the comparison: that must not overlap the other images
    env = dict(l.split('=', 1) for l in lines if '=' in l and not l.startswith('#'))
    for k in ('devicetree_load_address', 'fit_load_address', 'ramdisk_load_address'):
        if k not in env:
            raise SystemExit(f'patch_uenv: {k} missing')
    if not (int(env['fit_load_address'], 16) + 0x900000 <= 0x3000000 < int(env['ramdisk_load_address'], 16) - 0x40000):
        raise SystemExit('patch_uenv: 0x3000000 overlaps the kernel or the ramdisk area')
    return '\n'.join(lines)


if __name__ == '__main__':
    src, dst = sys.argv[1], sys.argv[2]
    out = patch(open(src, 'rb').read().decode('ascii'))
    open(dst, 'wb').write(out.encode('ascii'))
    print(f'{dst}: bootdelay=-2, sdboot with checks and up to 5 retries')
