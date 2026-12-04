#!/usr/bin/env python3
"""Build the images for booting the Pluto from its QSPI flash, so the SD card is only needed once.

    make_qspi.py <work dir> <out dir> <mkimage> <dtc dir>

The work dir must hold: boot-qspi.bin (FSBL + U-Boot, made by bootgen without the bitstream), system_top.bit, uImage,
devicetree.dtb and uramdisk.image.gz of the SD set. Written to the out dir:

  boot.img      the whole 1 MB partition mtd0 (qspi-fsbl-uboot): boot-qspi.bin at offset 0, and at 0xFF000 the 4 kB
                environment block that U-Boot imports on a QSPI boot (qspiboot_extraenv: env import -c, so CRC32 + entries).
                It sets fit_size to the size of the FIT, so U-Boot reads exactly that much from the flash.
  skypluto.itb  the FIT image for mtd3 (qspi-linux, from flash offset 0x200000): the bitstream (loaded by U-Boot into the
                FPGA), the kernel (the zImage inside the SD card's uImage), the device tree and the ramdisk (the gzip cpio
                inside uramdisk.image.gz, so the bundled control software is the same as on the SD card), with the
                configurations config@0 .. config@10 all pointing at these images
  MD5SUMS       md5 of both, read by the installer in the ramdisk

U-Boot's QSPI path (qspiboot) programs the FPGA from the FIT, loads the rest and boots with clk_ignore_unused and the
bootargs it builds itself.
"""
import hashlib, os, struct, subprocess, sys, zlib

MTD0 = 0x100000          # qspi-fsbl-uboot
MTD3 = 0xE00000          # qspi-linux
ENV_OFF, ENV_SIZE = 0xFF000, 0x1000

ITS = """/dts-v1/;
/ {
	description = "PlutoSky 7020 Broadcast";
	#address-cells = <1>;
	images {
		fdt@1 {
			description = "devicetree";
			data = /incbin/("devicetree.dtb");
			type = "flat_dt";
			arch = "arm";
			compression = "none";
			hash@1 { algo = "md5"; };
		};
		fpga@1 {
			description = "FPGA";
			data = /incbin/("system_top.bit");
			type = "fpga";
			arch = "arm";
			compression = "none";
			load = <0xF000000>;
			hash@1 { algo = "md5"; };
		};
		linux_kernel@1 {
			description = "Linux";
			data = /incbin/("zImage");
			type = "kernel";
			arch = "arm";
			os = "linux";
			compression = "none";
			load = <0x8000>;
			entry = <0x8000>;
			hash@1 { algo = "md5"; };
		};
		ramdisk@1 {
			description = "Ramdisk with the PlutoSky 7020 Broadcast control software";
			data = /incbin/("rootfs.cpio.gz");
			type = "ramdisk";
			arch = "arm";
			os = "linux";
			compression = "gzip";
			hash@1 { algo = "md5"; };
		};
	};
	configurations {
		default = "config@0";
%s	};
};
"""
# U-Boot's adi_hwref sets fit_config from the board revision it detects (config@1 on this board), so every configuration
# the stock Pluto FIT has (config@0 .. config@10) points at the same images
CONFIG = """		config@%d {
			description = "PlutoSky 7020 Broadcast";
			fdt = "fdt@1";
			kernel = "linux_kernel@1";
			ramdisk = "ramdisk@1";
			fpga = "fpga@1";
		};
"""


def uimage_data(path):
    b = open(path, 'rb').read()
    magic, hcrc, tm, size, load, ep, dcrc = struct.unpack('>IIIIIII', b[:28])
    assert magic == 0x27051956, f'{path}: not a u-boot legacy image'
    data = b[64:64 + size]
    assert zlib.crc32(data) & 0xffffffff == dcrc, f'{path}: data CRC mismatch'
    return data


def env_block(entries):
    data = b''.join(f'{k}={v}'.encode() + b'\0' for k, v in entries) + b'\0'
    data += b'\0' * (ENV_SIZE - 4 - len(data))
    assert len(data) == ENV_SIZE - 4
    return struct.pack('<I', zlib.crc32(data) & 0xffffffff) + data


def main():
    work, out, mkimage, dtcdir = sys.argv[1:5]
    os.makedirs(out, exist_ok=True)
    w = lambda n: os.path.join(work, n)
    open(w('zImage'), 'wb').write(uimage_data(w('uImage')))
    open(w('rootfs.cpio.gz'), 'wb').write(uimage_data(w('uramdisk.image.gz')))
    open(w('skypluto.its'), 'w').write(ITS % ''.join(CONFIG % i for i in range(11)))
    env = dict(os.environ, PATH=dtcdir + os.pathsep + os.environ['PATH'])
    subprocess.run([mkimage, '-f', 'skypluto.its', 'skypluto.itb'], cwd=work, env=env, check=True, capture_output=True)
    itb = open(w('skypluto.itb'), 'rb').read()
    if len(itb) > MTD3:
        raise SystemExit(f'make_qspi: the FIT is {len(itb)} bytes, the partition only {MTD3}')
    boot = open(w('boot-qspi.bin'), 'rb').read()
    if len(boot) > ENV_OFF - 0x10000:          # the last 64 kB erase block holds the environment
        raise SystemExit(f'make_qspi: boot-qspi.bin is {len(boot)} bytes, too large for mtd0 with the environment')
    img = bytearray(b'\xff' * MTD0)
    img[:len(boot)] = boot
    fit_size = (len(itb) + 0xFFF) & ~0xFFF
    # imported by read_sf after adi_hwref, so these win over the environment in mtd1 (which may still be that of the
    # board's original firmware: fit_config=config@1, maxcpus=1)
    img[ENV_OFF:ENV_OFF + ENV_SIZE] = env_block([('fit_size', '0x%X' % fit_size), ('fit_config', 'config@0'), ('maxcpus', '2')])
    open(os.path.join(out, 'boot.img'), 'wb').write(img)
    open(os.path.join(out, 'skypluto.itb'), 'wb').write(itb)
    with open(os.path.join(out, 'MD5SUMS'), 'w', newline='\n') as f:
        for n, b in (('boot.img', bytes(img)), ('skypluto.itb', itb)):
            f.write(f'{hashlib.md5(b).hexdigest()}  {n}\n')
    print(f'qspi: boot.img {len(img)} bytes (boot {len(boot)}, env at 0x{ENV_OFF:X}: fit_size=0x{fit_size:X}), '
          f'skypluto.itb {len(itb)} bytes of {MTD3} ({MTD3 - len(itb)} free)')


if __name__ == '__main__':
    main()
