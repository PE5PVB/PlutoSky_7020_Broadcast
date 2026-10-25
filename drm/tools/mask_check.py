#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Checks a DRM+ signal against the out-of-band emission mask of ETSI EN 302 245 V2.2.1 clause 4.2.5.2.2 (table 4, transmitters
between 30 MHz and 300 MHz; 0 dBc up to +-50 kHz, -30 at 70, -50 at 100, -60 at 200, -65 at 300 and 500 kHz), measured in a
reference bandwidth of 1 kHz.

  mask_check.py <signal.cf32>                                  complex float32 at 3.072 MS/s, the channel centre at 0 Hz
  mask_check.py <capture.u8> --u8 [--lo-offset 504e3]          the capture of rf_rx.py (unsigned 8 bit I/Q, centre found automatically)

The level at an offset is the power density in 1 kHz relative to the mean density inside +-45 kHz.  A capture has a measurement
floor (8 bits, receiver noise): offsets where the level is within 6 dB of the floor, taken far outside the channel, are marked.
"""
import argparse
import numpy as np

# table 4 of the standard: offset (kHz), limit (dBc); the mask is symmetric and linear in dB between the break points
BREAK = [(50, 0), (70, -30), (100, -50), (200, -60), (300, -65), (500, -65)]


def limit(off_khz):
    a = abs(off_khz)
    if a <= 50:
        return 0.0
    for (f0, l0), (f1, l1) in zip(BREAK, BREAK[1:]):
        if f0 <= a <= f1:
            return l0 + (l1 - l0) * (a - f0) / (f1 - f0)
    return -65.0


def psd(x, fs, rbw=1000.0):
    n = int(round(fs / rbw))                 # 3072 bins of 1 kHz at 3.072 MS/s
    w = np.hanning(n)
    acc = np.zeros(n)
    k = 0
    for i in range(0, len(x) - n, n // 2):
        acc += np.abs(np.fft.fft(x[i:i + n] * w)) ** 2
        k += 1
    return np.fft.fftshift(acc / k), np.fft.fftshift(np.fft.fftfreq(n, 1 / fs))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('signal')
    ap.add_argument('--u8', action='store_true')
    ap.add_argument('--lo-offset', type=float, default=504e3)
    ap.add_argument('--skip', type=float, default=1.0)
    ap.add_argument('--seconds', type=float, default=10.0)
    ap.add_argument('--rx-spur', type=float, nargs='*', default=[229e3],
                    help='spurs of the receiver in the capture (Hz in the baseband of the capture); measured with the transmitter off: 229 kHz')
    a = ap.parse_args()
    fs = 3.072e6
    if a.u8:
        raw = np.fromfile(a.signal, np.uint8)
        x = (raw[0::2].astype(np.float32) - 127.5) + 1j * (raw[1::2].astype(np.float32) - 127.5)
        x = x[int(a.skip * fs):int((a.skip + a.seconds) * fs)]
        p0, fr0 = psd(x, fs, 375.0)
        m = np.abs(fr0 - a.lo_offset) < 100e3
        pw = p0[m] - np.median(p0)
        pw[pw < 0] = 0
        fc = float(np.sum(fr0[m] * pw) / np.sum(pw))
        x = x * np.exp(-2j * np.pi * fc / fs * np.arange(len(x))).astype(np.complex64)
        print('channel centre at %.1f kHz' % (fc / 1e3))
        spurs = [(f - fc) / 1e3 for f in a.rx_spur]      # where the receiver spurs lie relative to the channel centre
    else:
        x = np.fromfile(a.signal, np.complex64)[7680 * 40:]
        spurs = []
    p, fr = psd(x, fs)
    ref = p[np.abs(fr) <= 45e3].mean()
    db = 10 * np.log10(p / ref)
    off = fr / 1e3
    sel = (np.abs(off) > 50) & (np.abs(off) <= 500)
    lim = np.array([limit(o) for o in off])
    # the measurement floor: the median density far outside (700..1400 kHz)
    floor = 10 * np.log10(np.median(p[(np.abs(off) > 700) & (np.abs(off) < 1400)]) / ref)
    margin = lim - db
    print('measurement floor %.1f dBc; worst margin %.1f dB at %.0f kHz (margin = limit - level, positive = within the mask)' %
          (floor, margin[sel].min(), off[sel][np.argmin(margin[sel])]))
    print('offset kHz   level dBc   limit dBc   margin dB')
    for o in (55, 60, 65, 70, 80, 90, 100, 150, 200, 250, 300, 400, 500):
        i = np.argmin(np.abs(off - o))
        lv = 0.5 * (db[i] + db[np.argmin(np.abs(off + o))])
        note = '  (at the measurement floor)' if lv < floor + 6 else ''
        print('%8d   %9.1f   %9.1f   %9.1f%s' % (o, lv, limit(o), limit(o) - lv, note))
    # only offsets clearly above the measurement floor can fail; the others are not conclusive
    valid = sel & (db > floor + 6)
    for sp in spurs:
        valid &= np.abs(off - sp) > 3.0
    ok = margin[valid].min() >= 0
    blind = sel & ~valid
    if blind.any():
        print('not conclusive: %d of %d bins between 50 and 500 kHz lie at the measurement floor (from %.0f kHz)' %
              (blind.sum(), sel.sum(), np.abs(off[blind]).min()))
    print('PASS' if ok else 'FAIL')
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
