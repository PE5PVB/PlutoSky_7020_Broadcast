#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Reads the DRM text message (ES 201 980 clause 6.5) from the logical frames that check_drm.py writes: check_text.py <logical.bin> <bytes per logical frame>
import sys
pb = int(sys.argv[2])
d = open(sys.argv[1], 'rb').read()
n = len(d) // pb
pieces = [d[i * pb + pb - 4:(i + 1) * pb] for i in range(n)]
def crc16(b):
    reg = 0xFFFF
    for byte in b:
        for i in range(7, -1, -1):
            fb = ((byte >> i) & 1) ^ (reg >> 15)
            reg = (reg << 1) & 0xFFFF
            if fb:
                reg ^= 0x1021
    return ~reg & 0xFFFF
i = 0
msgs = {}
cur = None
while i < n:
    if pieces[i] == b'\xff\xff\xff\xff':
        # a segment: collect pieces up to the next marker or until the segment is complete
        j = i + 1
        buf = b''
        h = pieces[j] if j < n else b''
        if len(h) == 4:
            hdr = (h[0] << 8) | h[1]
            ln = ((hdr >> 8) & 15) + 1
            need = 2 + ln + 2
            while len(buf) < need and j < n:
                buf += pieces[j]
                j += 1
            seg = buf[:need]
            ok = len(seg) == need and crc16(seg[:-2]) == (seg[-2] << 8 | seg[-1])
            toggle, first, last = (hdr >> 15) & 1, (hdr >> 14) & 1, (hdr >> 13) & 1
            print('segment: toggle %d first %d last %d len %d crc %s text %r' % (toggle, first, last, ln, 'ok' if ok else 'BAD', seg[2:-2]))
            if ok:
                if first:
                    cur = b''
                cur = (cur or b'') + seg[2:-2]
                if last:
                    msgs[toggle] = cur
                    print('message complete:', cur.decode('utf-8', 'replace'))
            i = j
            continue
    i += 1
print('pieces', n)
