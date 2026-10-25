#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""OFDM receiver for the DRM30 signal (robustness modes A..D) at 3.072 MS/s: decimation to 48 kHz, symbol timing and carrier offset from the
guard interval, frame sync on the time references, per-symbol equalisation on the pilots. It writes the equalised cells of whole transmission
super frames for tests/check_drm30.py.

  drm30_rx.py <signal.cf32|capture.u8> <mode A..D> <occupancy> <out cells.cf32> [--u8] [--lo-offset 504e3] [--seconds 14] [--skip 1]

A capture (--u8) is unsigned 8-bit I/Q at 3.072 MS/s with the RX LO below the carrier (DC reference); the centre of the signal is found
from the spectrum.
"""
import argparse
import os
import sys
import numpy as np
from scipy.signal import resample_poly

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'tests'))
import check_drm30 as K

NU = {'A': 1152, 'B': 1024, 'C': 704, 'D': 448}
NG = {'A': 128, 'B': 256, 'C': 256, 'D': 352}
FS = 48000.0


def pilots(mode, occ, tab):
    """pilot values [symbol][carrier] (clause 8.4), written separately from the transmitter"""
    mi = 'ABCD'.index(mode)
    kmin, kmax = K.KR[mode][occ]
    ns = K.NSYM[mode]
    x, y, k0 = K.XYK[mode]
    W = np.array(tab['w']).reshape(4, 5, 10)[mi]
    Z = np.array(tab['z']).reshape(4, 5, 10)[mi]
    Q = tab['q'][mi]
    fk = tab['fk'][mi * 3:mi * 3 + 3]
    fp = tab['fp'][mi * 3:mi * 3 + 3]
    nt = tab['nt'][mi]
    tk = tab['tk'][mi * 21:mi * 21 + nt]
    tp = tab['tp'][mi * 21:mi * 21 + nt]
    P = np.zeros((ns, kmax - kmin + 1), complex)
    isp = np.zeros(P.shape, bool)
    r2 = np.sqrt(2)
    for s in range(ns):
        n, m = s % y, s // y
        for k in range(kmin, kmax + 1):
            ki = k - kmin
            if k in K.UNUSED[mode]:
                continue
            if (k - k0 - n * x) % (x * y) == 0:
                p = (k - k0 - n * x) // (x * y)
                th = (4 * Z[n][m] + p * W[n][m] + p * p * (1 + s) * Q) % 1024
                amp = 2.0 if k in (kmin, kmin + K.EDGE[mode], kmax, kmax - K.EDGE[mode]) else r2
                P[s, ki] = amp * np.exp(2j * np.pi * th / 1024)
                isp[s, ki] = True
            if s == 0 and k in tk:
                P[s, ki] = r2 * np.exp(2j * np.pi * tp[tk.index(k)] / 1024)
                isp[s, ki] = True
            if k in fk:
                th = fp[fk.index(k)] + (512 if (s & 1) and mode == 'D' and k != 28 else 0)
                P[s, ki] = r2 * np.exp(2j * np.pi * (th % 1024) / 1024)
                isp[s, ki] = True
    return P, isp


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('signal')
    ap.add_argument('mode')
    ap.add_argument('occ', type=int)
    ap.add_argument('out')
    ap.add_argument('--u8', action='store_true')
    ap.add_argument('--lo-offset', type=float, default=504e3)
    ap.add_argument('--seconds', type=float, default=14.0)
    ap.add_argument('--skip', type=float, default=1.0)
    a = ap.parse_args()
    mode, occ = a.mode, a.occ
    nu, ng = NU[mode], NG[mode]
    S = nu + ng
    EARLY = int(os.environ.get('DRM30_EARLY', ng // 4))                    # the FFT window starts this far inside the guard interval (a known time shift, corrected below)
    fs0 = 3.072e6
    tab = K.read_c_tables()
    kmin, kmax = K.KR[mode][occ]
    nk = kmax - kmin + 1
    ns = K.NSYM[mode]
    if a.u8:
        raw = np.fromfile(a.signal, np.uint8)
        x = (raw[0::2].astype(np.float32) - 127.5) + 1j * (raw[1::2].astype(np.float32) - 127.5)
        x = x[int(a.skip * fs0):int((a.skip + a.seconds) * fs0)].astype(np.complex64)
        # centre of the signal: the power centroid of the spectrum around the expected place (above the receiver's own DC peak)
        nfft = 1 << 14
        acc = np.zeros(nfft)
        for i in range(0, len(x) - nfft, nfft):
            acc += np.abs(np.fft.fft(x[i:i + nfft] * np.hanning(nfft))) ** 2
        fr = np.fft.fftfreq(nfft, 1 / fs0)
        m = np.abs(fr - a.lo_offset - 0.5 * (kmin + kmax) * FS / nu) < 40e3
        pw = acc[m] - np.median(acc)
        pw[pw < 0] = 0
        fc = float(np.sum(fr[m] * pw) / np.sum(pw))
        fc -= 0.5 * (kmin + kmax) * FS / nu              # the carriers are not centred on the reference (DC) carrier: -110..350 in mode A, 20 kHz
        x = x * np.exp(-2j * np.pi * fc / fs0 * np.arange(len(x))).astype(np.complex64)
    else:
        x = np.fromfile(a.signal, np.complex64)
    y = resample_poly(x.astype(np.complex64), 1, 64, window=('kaiser', 8.0)).astype(np.complex64)
    print('%d samples at 48 kHz (%.1f s)' % (len(y), len(y) / FS))
    # symbol start and carrier offset from the guard interval
    n = len(y) - nu
    cs = np.concatenate(([0], np.cumsum(y[:n] * np.conj(y[nu:nu + n]))))
    g = cs[ng:] - cs[:-ng]
    nsym_all = len(g) // S
    fold = np.abs(g[:nsym_all * S].reshape(nsym_all, S).sum(axis=0))
    pwr = np.convolve(np.abs(y) ** 2, np.ones(ng), mode='valid')[:nsym_all * S].reshape(nsym_all, S).sum(axis=0) + 1e-9
    metric = fold / pwr
    k0 = int(np.argmax(metric))                  # the start of the guard interval (to within the cross-fade of the transmitter)
    mpk = metric[k0]
    cfo = -float(np.angle(g[k0::S][:nsym_all]).mean()) / (2 * np.pi) * FS / nu
    print('guard correlation %.3f (median %.3f), guard starts at %d, carrier offset %.2f Hz (carrier spacing %.2f Hz)' %
          (mpk, np.median(metric), k0, cfo, FS / nu))
    y = y * np.exp(-2j * np.pi * cfo / FS * np.arange(len(y))).astype(np.complex64)
    ks = np.arange(kmin, kmax + 1)
    nsym = (len(y) - k0 - S - 8) // S
    Fall = np.zeros((nsym, nu), complex)
    for j in range(nsym):
        i0 = k0 + j * S + ng - EARLY                  # a few samples early: inside the guard interval, a known time shift
        Fall[j] = np.fft.fft(y[i0:i0 + nu].astype(complex)) / nu

    def carriers(d):
        """the cells if the whole signal is d carriers higher than assumed (an integer part of the carrier offset)"""
        return Fall[:, (ks + d) % nu] * np.exp(2j * np.pi * (ks + d) * EARLY / nu)
    X = carriers(0)
    P, isp = pilots(mode, occ, tab)
    slopes = np.linspace(-0.45, 0.45, 91)

    fine = np.linspace(-1.0, 1.0, 21)

    def fit(Xj, mask, Pj):
        # gain and phase slope (a time shift) of the channel from the pilots: a coarse search, then a fine one around the best slope
        h = Xj[mask] * np.conj(Pj[mask])
        kk = ks[mask]
        best = (0.0, 0.0, 0j)
        for b in slopes:
            v = np.sum(h * np.exp(-1j * b * kk))
            if abs(v) > best[0]:
                best = (abs(v), b, v)
        step = slopes[1] - slopes[0]
        b0 = best[1]
        for d in fine:
            b = b0 + d * step
            v = np.sum(h * np.exp(-1j * b * kk))
            if abs(v) > best[0]:
                best = (abs(v), b, v)
        return best

    def score(j, s):
        mk = isp[s]
        v = fit(X[j], mk, P[s])
        return v[0] / (np.sqrt(np.sum(np.abs(X[j][mk]) ** 2)) * np.sqrt(np.sum(np.abs(P[s][mk]) ** 2)) + 1e-12)

    # the integer part of the carrier offset: the shift of the carriers with the best time-reference score
    mt0 = np.zeros(nk, bool)
    for k in tab['tk'][('ABCD'.index(mode)) * 21:('ABCD'.index(mode)) * 21 + tab['nt'][('ABCD'.index(mode))]]:
        mt0[k - kmin] = True
    best_d = (-1.0, 0)
    for d in range(-12, 13):
        Xd = carriers(d)
        sc_d = []
        for j in range(min(nsym, 3 * ns)):
            h = Xd[j][mt0] * np.conj(P[0][mt0])
            kk = ks[mt0]
            v = max(abs(np.sum(h * np.exp(-1j * b * kk))) for b in slopes[::3])
            sc_d.append(v / (np.sqrt(np.sum(np.abs(Xd[j][mt0]) ** 2)) * np.sqrt(np.sum(np.abs(P[0][mt0]) ** 2)) + 1e-12))
        if max(sc_d) > best_d[0]:
            best_d = (max(sc_d), d)
    if best_d[1]:
        print('integer carrier offset: %+d carriers (%+.1f Hz), time-reference score %.3f' % (best_d[1], best_d[1] * FS / nu, best_d[0]))
        X = carriers(best_d[1])

    # frame start: the symbols with time references (s = 0) have the most pilots
    mt = np.zeros(nk, bool)
    mi = 'ABCD'.index(mode)
    for k in tab['tk'][mi * 21:mi * 21 + tab['nt'][mi]]:
        mt[k - kmin] = True
    T = np.array([fit(X[j], mt, P[0])[0] / (np.sqrt(np.sum(np.abs(X[j][mt]) ** 2)) * np.sqrt(np.sum(np.abs(P[0][mt]) ** 2)) + 1e-12)
                  for j in range(nsym)])
    sc = np.array([T[m::ns].mean() for m in range(ns)])
    m0 = int(np.argmax(sc))
    print('time-reference score %.3f at symbol %d (next %.3f)' % (sc[m0], m0, np.sort(sc)[-2]))
    if sc[m0] < 1.3 * np.sort(sc)[-2]:
        sys.exit('no frame sync')
    # which frame of the super frame: the one whose first symbols carry the SDC (a CRC of the SDC decides)
    kmin_, kmax_, ns_, kind = K.grid(mode, occ, tab)
    best = None
    for off in range(3):
        j0 = m0 + off * ns
        if j0 + 3 * ns > nsym:
            continue
        # the SDC cells with the pilots equalised, decoded with the CRC
        eq = np.zeros((3 * ns, nk), complex)
        for q in range(3 * ns):
            f, s = divmod(q, ns)
            v = fit(X[j0 + q], isp[s], P[s])
            eq[q] = X[j0 + q] / ((v[2] / np.sum(np.abs(P[s][isp[s]]) ** 2)) * np.exp(1j * v[1] * ks))
        zc = np.array([eq[s, ki] for s in range(ns) for ki in range(nk) if kind[0, s, ki] == 5])
        sdcq = 4  # try both SDC modes
        for sq, rates in ((4, [(1, 2)]), (16, [(1, 3), (2, 3)])):
            nsdc = len(zc)
            savail = 2 * nsdc - 12
            lsdc = sum(rx * (savail // ry) for rx, ry in rates)
            nbytes = (lsdc - 20) // 8
            bits = K.decode_block(zc, lsdc, 1 if sq == 4 else 2, rates, False) ^ K.C.prbs(lsdc)
            dat = bits[4:4 + nbytes * 8]
            if K.C.crc([0] * 8 + list(dat), 16, 0x1021) == int(''.join(map(str, bits[4 + nbytes * 8:20 + nbytes * 8])), 2):
                best = (off, sq)
                break
        if best:
            break
    if not best:
        sys.exit('no SDC with a correct CRC: super frame sync failed')
    first = m0 + best[0] * ns
    print('super frame starts at symbol %d (SDC mode %s)' % (first, '4-QAM' if best[1] == 4 else '16-QAM'))
    nsf = (nsym - first) // (3 * ns)
    out = np.zeros((nsf * 3 * ns, nk), np.complex64)
    ev = []
    for q in range(nsf * 3 * ns):
        s = q % ns
        v = fit(X[first + q], isp[s], P[s])
        h = (v[2] / np.sum(np.abs(P[s][isp[s]]) ** 2)) * np.exp(1j * v[1] * ks)
        out[q] = X[first + q] / h
        ev.append(np.sqrt(np.mean(np.abs(out[q][isp[s]] - P[s][isp[s]]) ** 2) / np.mean(np.abs(P[s][isp[s]]) ** 2)))
    ev = np.array(ev)
    print('%d super frames; pilot EVM median %.3f (SNR about %.1f dB)' % (nsf, np.median(ev), -20 * np.log10(np.median(ev))))
    out.tofile(a.out)
    print('wrote', a.out)


if __name__ == '__main__':
    main()
