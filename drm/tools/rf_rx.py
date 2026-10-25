#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Receiver for a capture of the DRM+ (mode E) signal, made through the TX1 -> RX2 coupler (skypluto-drm running).

  rf_rx.py <capture.u8> [--lo-offset 504e3] [--rate 3.072e6] [--seconds 3] [--skip 1] [--out DIR]

The capture is interleaved unsigned 8-bit I/Q (iio_readdev ... | i16to8 4) at the AD9361 rate (3.072 MS/s) with the RX LO
504 kHz below the carrier.  Steps: mix to baseband, filter to the 100 kHz channel, symbol timing and carrier offset from the
guard interval, frame sync on the time-reference cells, per-symbol equalisation on the pilots, and a signal aligned to the
super frame (DIR/rf_aligned.cf32) for check_drm.py:

  check_drm.py DIR/rf_aligned.cf32 - 4 3 0 DIR/rf_logical.bin      (qam prot sdc; '-' = no reference payload)
"""
import argparse
import os
import sys
import numpy as np
from scipy.signal import firwin

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'tests'))
import check_drm as C

TU, TG, TS = C.NU, C.NG, C.NSYM


def load(path, fs, skip_s, seconds):
    raw = np.fromfile(path, np.uint8)
    x = (raw[0::2].astype(np.float32) - 127.5) + 1j * (raw[1::2].astype(np.float32) - 127.5)
    a = int(skip_s * fs)
    return x[a:a + int(seconds * fs)].astype(np.complex64)


def centre(x, fs, lo):
    """the carrier near +lo: power centroid of the spectrum within +-100 kHz of it"""
    n = 1 << 14
    acc = np.zeros(n)
    for i in range(0, len(x) - n, n):
        acc += np.abs(np.fft.fft(x[i:i + n] * np.hanning(n))) ** 2
    fr = np.fft.fftfreq(n, 1 / fs)
    m = np.abs(fr - lo) < 100e3
    pw = acc[m] - np.median(acc)
    pw[pw < 0] = 0
    return float(np.sum(fr[m] * pw) / np.sum(pw))


def guard_sync(y):
    """symbol start and carrier offset from the cyclic prefix (the offset has the sign of -angle)"""
    n = len(y) - TU
    cs = np.concatenate(([0], np.cumsum(y[:n] * np.conj(y[TU:TU + n]))))
    g = cs[TG:] - cs[:-TG]
    nsym = len(g) // TS
    fold = np.abs(g[:nsym * TS].reshape(nsym, TS).sum(axis=0))
    pw = np.convolve(np.abs(y) ** 2, np.ones(TG), mode='valid')[:nsym * TS].reshape(nsym, TS).sum(axis=0) + 1e-9
    metric = fold / pw
    k = int(np.argmax(metric))
    return k, -float(np.angle(g[k::TS][:nsym]).mean()) / (2 * np.pi), float(metric[k]), float(np.median(metric))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('capture')
    ap.add_argument('--lo-offset', type=float, default=504e3)
    ap.add_argument('--rate', type=float, default=3.072e6)
    ap.add_argument('--seconds', type=float, default=3.0)
    ap.add_argument('--skip', type=float, default=1.0)
    ap.add_argument('--out', default='.')
    a = ap.parse_args()
    fs = a.rate
    x = load(a.capture, fs, a.skip, a.seconds + 0.5)
    fc = centre(x, fs, a.lo_offset)
    print('carrier at %.1f kHz' % (fc / 1e3))
    n = np.arange(len(x))
    x = x * np.exp(-2j * np.pi * fc / fs * n).astype(np.complex64)
    y = np.convolve(x, firwin(401, 62e3, fs=fs).astype(np.float32), mode='same').astype(np.complex64)
    k0, cfo, peak, med = guard_sync(y)
    print('guard correlation %.3f (median %.3f), symbol start %d, carrier offset %.1f Hz' % (peak, med, k0, cfo))
    y = y * np.exp(-2j * np.pi * cfo / fs * np.arange(len(y))).astype(np.complex64)

    tab = C.read_tables(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'drm_tables.h'))
    kind, pil = C.grid(tab)
    ks = np.arange(C.KMIN, C.KMAX + 1)
    nsym = (len(y) - k0 - TS) // TS
    X = np.zeros((nsym, C.NK), complex)
    for j in range(nsym):
        i0 = k0 + j * TS + TG
        F = np.fft.fft(y[i0:i0 + TU].astype(complex)) / TU
        X[j] = F[ks % TU]
    slopes = np.linspace(-0.08, 0.08, 81)       # phase slope per carrier = timing error

    def fit(Xj, mask, P):
        h = Xj[mask] * np.conj(P[mask])
        best = (0.0, 0.0, 0j)
        for b in slopes:
            v = np.sum(h * np.exp(-1j * b * ks[mask]))
            if abs(v) > best[0]:
                best = (abs(v), b, v)
        return best

    def norm(Xj, mask, P, v):
        return v / (np.sqrt(np.sum(np.abs(Xj[mask]) ** 2)) * np.sqrt(np.sum(np.abs(P[mask]) ** 2)))

    mt = kind[0, 0] == 1
    T = np.array([norm(X[j], mt, pil[0, 0], fit(X[j], mt, pil[0, 0])[0]) for j in range(nsym)])
    sc = np.array([T[m::40].mean() for m in range(40)])
    m40 = int(np.argmax(sc))
    print('time-reference score %.3f at offset %d (next %.3f)' % (sc[m40], m40, np.sort(sc)[-2]))
    if sc[m40] < 1.3 * np.sort(sc)[-2]:
        sys.exit('no frame sync')
    best = None
    for off in range(4):                         # which frame is frame 0: the AFS reference cells differ
        m = m40 + 40 * off
        tot = 0.0
        cnt = 0
        for j in range(m, min(nsym, m + 480)):
            f, s = divmod((j - m) % 160, 40)
            mk = (kind[f, s] >= 1) & (kind[f, s] <= 3)
            tot += norm(X[j], mk, pil[f, s], fit(X[j], mk, pil[f, s])[0])
            cnt += 1
        if best is None or tot / cnt > best[0]:
            best = (tot / cnt, m)
    m0 = best[1]
    nsf = (nsym - m0) // 160
    out = np.zeros((nsf * 160, C.NK), complex)
    ev = []
    for j in range(nsf * 160):
        f, s = divmod(j % 160, 40)
        mk = (kind[f, s] >= 1) & (kind[f, s] <= 3)
        v = fit(X[m0 + j], mk, pil[f, s])
        h = v[2] / np.sum(np.abs(pil[f, s][mk]) ** 2) * np.exp(1j * v[1] * ks)
        out[j] = X[m0 + j] / h
        ev.append(np.sqrt(np.mean(np.abs(out[j][mk] - pil[f, s][mk]) ** 2) / np.mean(np.abs(pil[f, s][mk]) ** 2)))
    print('%d super frames; pilot EVM median %.3f (SNR about %.1f dB)' % (nsf, np.median(ev), -20 * np.log10(np.median(ev))))
    sig = np.zeros(nsf * 160 * TS, np.complex64)
    for j in range(nsf * 160):
        Xb = np.zeros(TU, complex)
        Xb[ks % TU] = out[j] * TU * C.SCALE
        u = np.fft.ifft(Xb)
        sig[j * TS:(j + 1) * TS] = np.concatenate([u[-TG:], u])
    path = os.path.join(a.out, 'rf_aligned.cf32')
    sig.tofile(path)
    print('wrote', path)


if __name__ == '__main__':
    main()
