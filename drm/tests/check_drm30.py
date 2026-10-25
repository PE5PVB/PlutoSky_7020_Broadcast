#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Independent checker for the DRM30 cells (robustness modes A..D) of drm30_tx_cells, written from ETSI ES 201 980 V4.3.1: it builds the
time-frequency grid itself (only the pilot and FAC tables of drm30_tables.h are read), takes the FAC, SDC and MSC cells out of it and decodes
them (CRCs, and the MSC to the bytes of the logical frames, which must be equal to the payload).

  check_drm30.py <cells.cf32> <payload.bin|-> <mode A..D> <occupancy> <msc qam 16|64> <prot> <sdc qam 4|16> <long 0|1> [logical.bin]
with '-' as payload (a capture) the frames are not compared, only the CRCs are checked and the decoded logical frames go to logical.bin.
"""
import os
import re
import sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import check_drm as C

KR = {'A': [(2, 102), (2, 114), (-102, 102), (-114, 114), (-98, 314), (-110, 350)],
      'B': [(1, 91), (1, 103), (-91, 91), (-103, 103), (-87, 279), (-99, 311)],
      'C': {3: (-69, 69), 5: (-67, 213)}, 'D': {3: (-44, 44), 5: (-43, 135)}}
NSYM = {'A': 15, 'B': 15, 'C': 20, 'D': 24}
SDCSYM = {'A': 2, 'B': 2, 'C': 3, 'D': 3}
XYK = {'A': (4, 5, 2), 'B': (2, 3, 1), 'C': (2, 2, 1), 'D': (1, 3, 1)}
EDGE = {'A': 4, 'B': 2, 'C': 2, 'D': 1}                 # the boosted gain references: the outer two of each edge
UNUSED = {'A': (-1, 0, 1), 'B': (0,), 'C': (0,), 'D': (0,)}
NSFA = {'A': [3778, 4268, 7897, 8877, 16394, 18354], 'B': [2900, 3330, 6153, 7013, 12747, 14323],
        'C': {3: 5532, 5: 11603}, 'D': {3: 3679, 5: 7819}}
R16 = [[(1, 3), (2, 3)], [(1, 2), (3, 4)]]
R64 = [[(1, 4), (1, 2), (3, 4)], [(1, 3), (2, 3), (4, 5)], [(1, 2), (3, 4), (7, 8)], [(2, 3), (4, 5), (8, 9)]]
C.PAT[(3, 5)] = [[1, 1, 1], [1, 0, 1]] + [[0, 0, 0]] * 4
C.PAT[(4, 5)] = [[1, 1, 1, 1], [1, 0, 0, 0]] + [[0, 0, 0, 0]] * 4
C.PAT[(7, 8)] = [[1] * 7, [1] + [0] * 6] + [[0] * 7] * 4
C.PAT[(8, 9)] = [[1] * 8, [1] + [0] * 7] + [[0] * 8] * 4


def read_c_tables():
    t = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'drm30_tables.h')).read()
    def arr(name):
        m = re.search(name + r'\[[^=]*\]\s*=\s*\{(.*?)\n\};', t, re.S)
        return [int(x) for x in re.findall(r'-?\d+', m.group(1))]
    return dict(fk=arr('DRM30_FREQ_K'), fp=arr('DRM30_FREQ_PH'), nt=arr('DRM30_NTIME'), tk=arr('DRM30_TIME_K'), tp=arr('DRM30_TIME_PH'),
                q=arr('DRM30_Q1024'), w=arr('DRM30_W1024'), z=arr('DRM30_Z256'), fs=arr('DRM30_FAC_S'), fkk=arr('DRM30_FAC_K'))


def grid(mode, occ, tab):
    mi = 'ABCD'.index(mode)
    kmin, kmax = KR[mode][occ] if mode in 'AB' else KR[mode][occ]
    ns = NSYM[mode]
    x, y, k0 = XYK[mode]
    W = np.array(tab['w']).reshape(4, 5, 10)[mi]
    Z = np.array(tab['z']).reshape(4, 5, 10)[mi]
    kind = np.zeros((3, ns, kmax - kmin + 1), int)      # 0 data, 1 unused, 2 pilot, 4 FAC, 5 SDC
    for s in range(ns):
        n, m = s % y, s // y
        for k in range(kmin, kmax + 1):
            ki = k - kmin
            if k in UNUSED[mode]:
                kind[:, s, ki] = 1
                continue
            if (k - k0 - n * x) % (x * y) == 0:
                kind[:, s, ki] = 2
            if s == 0 and k in tab['tk'][mi * 21:mi * 21 + tab['nt'][mi]]:
                kind[:, s, ki] = 2
            if k in tab['fk'][mi * 3:mi * 3 + 3]:
                kind[:, s, ki] = 2
    fs = tab['fs'][mi * 65:(mi + 1) * 65]
    fk = tab['fkk'][mi * 65:(mi + 1) * 65]
    for s, k in zip(fs, fk):
        assert kind[0, s, k - kmin] == 0
        kind[:, s, k - kmin] = 4
    for s in range(SDCSYM[mode]):
        kind[0, s][kind[0, s] == 0] = 5
    return kmin, kmax, ns, kind


def demap64(cells):
    n = len(cells)
    y = [np.zeros(2 * n, np.uint8) for _ in range(3)]
    a = 1 / np.sqrt(42)
    L = np.array([-7, -5, -3, -1, 1, 3, 5, 7])
    re = {-7: (1, 1, 1), -5: (0, 1, 1), -3: (1, 0, 1), -1: (0, 0, 1), 1: (1, 1, 0), 3: (0, 1, 0), 5: (1, 0, 0), 7: (0, 0, 0)}
    im = {7: (0, 0, 0), 5: (1, 0, 0), 3: (0, 1, 0), 1: (1, 1, 0), -1: (0, 0, 1), -3: (1, 0, 1), -5: (0, 1, 1), -7: (1, 1, 1)}
    lr = L[np.abs(cells.real[:, None] / a - L).argmin(axis=1)]
    li = L[np.abs(cells.imag[:, None] / a - L).argmin(axis=1)]
    for p in range(3):
        y[p][0::2] = [re[v][p] for v in lr]
        y[p][1::2] = [im[v][p] for v in li]
    return y


def decode_block(cells, nu_hint, levels, rates, fac):
    ncells = len(cells)
    y = C.demap(cells, levels) if levels < 3 else demap64(cells)
    xs = []
    for p in range(levels):
        t = 21 if levels == 1 else (13 if p == 0 else 21) if levels == 2 else (None if p == 0 else 13 if p == 1 else 21)
        if t is None:
            v = y[p]
        else:
            pi = C.perm(2 * ncells, t)
            v = np.zeros(2 * ncells, np.uint8)
            v[pi] = y[p]
        llr = 1.0 - 2.0 * v
        rx, ry = rates[p]
        if fac:
            M, rp = nu_hint, 0
        else:
            avail = 2 * ncells - 12
            M = rx * (avail // ry)
            rp = avail - ry * (avail // ry)
        xs.append(C.viterbi(C.depuncture(llr, M, rx, ry, not fac, rp), M))
    return np.concatenate(xs)


def main():
    cells_f, pay_f, mode, occ, qam, prot, sdcq, longi = sys.argv[1:9]
    occ, qam, prot, sdcq, longi = int(occ), int(qam), int(prot), int(sdcq), int(longi)
    tab = read_c_tables()
    kmin, kmax, ns, kind = grid(mode, occ, tab)
    nk = kmax - kmin + 1
    data = np.fromfile(cells_f, np.complex64).reshape(-1, 3 * ns, nk)
    nsf = len(data)
    pay = np.fromfile(pay_f, np.uint8) if pay_f != '-' else None
    outf = open(sys.argv[9], 'wb') if len(sys.argv) > 9 else None
    nsfa = NSFA[mode][occ]
    nmux, nl = nsfa // 3, nsfa % 3
    levels = 2 if qam == 16 else 3
    rates = (R16 if qam == 16 else R64)[prot]
    avail = 2 * nmux - 12
    L = sum(rx * (avail // ry) for rx, ry in rates)
    pb = L // 8
    if pay is not None:
        pay = pay[:nsf * 3 * pb]             # a receiver may lose the last super frame
        assert len(pay) == nsf * 3 * pb, (len(pay), nsf, pb)
    ok = True
    # grid consistency: the number of data cells per super frame is the one of tables 41..44
    ndata = int((kind == 0).sum())
    print('grid: %d MSC cells per super frame (table: %d) %s' % (ndata, nsfa, 'ok' if ndata == nsfa else 'DIFFERENT'))
    ok &= ndata == nsfa

    # FAC
    nfac_ok = 0
    for sf in range(nsf):
        for f in range(3):
            zc = np.array([data[sf, f * ns + s, ki] for s in range(ns) for ki in range(nk) if kind[f, s, ki] == 4])
            assert len(zc) == 65
            bits = decode_block(zc, 72, 1, [(3, 5)], True) ^ C.prbs(72)
            good = C.crc(list(bits[:64]), 8, 0x1D) == int(''.join(map(str, bits[64:72])), 2)
            nfac_ok += good
            if sf == 0 and f == 0:
                fld = lambda a, n: int(''.join(map(str, bits[a:a + n])), 2)
                print('FAC 0: base %d identity %d RM %d occupancy %d interleaver %d MSC mode %d SDC mode %d services %d service id %06X language %d '
                      'programme type %d, CRC %s' % (fld(0, 1), fld(1, 2), fld(3, 1), fld(4, 3), fld(7, 1), fld(8, 2), fld(10, 1), fld(11, 4),
                                                       fld(20, 24), fld(47, 4), fld(52, 5), 'ok' if good else 'BAD'))
    print('FAC blocks with a correct CRC: %d of %d' % (nfac_ok, nsf * 3))
    ok &= nfac_ok == nsf * 3

    # SDC
    sdcr = [(1, 2)] if sdcq == 4 else [(1, 3), (2, 3)]
    nsdc = int((kind[0] == 5).sum())
    savail = 2 * nsdc - 12
    lsdc = sum(rx * (savail // ry) for rx, ry in sdcr)
    nbytes = (lsdc - 20) // 8
    nsdc_ok = 0
    for sf in range(nsf):
        zc = np.array([data[sf, s, ki] for s in range(ns) for ki in range(nk) if kind[0, s, ki] == 5])
        bits = decode_block(zc, lsdc, 1 if sdcq == 4 else 2, sdcr, False) ^ C.prbs(lsdc)
        dat = bits[4:4 + nbytes * 8]
        crc16 = C.crc([0] * 8 + list(dat), 16, 0x1021)
        good = crc16 == int(''.join(map(str, bits[4 + nbytes * 8:20 + nbytes * 8])), 2)
        nsdc_ok += good
        if sf == 0:
            print('SDC 0: %d cells, %d bits, %d data bytes, CRC %s' % (nsdc, lsdc, nbytes, 'ok' if good else 'BAD'))
    print('SDC blocks with a correct CRC: %d of %d' % (nsdc_ok, nsf))
    ok &= nsdc_ok == nsf

    # MSC: the data cells of each super frame in order, then the inverse of the interleavers
    zhat = []
    for sf in range(nsf):
        zc = [data[sf, f * ns + s, ki] for f in range(3) for s in range(ns) for ki in range(nk) if kind[f, s, ki] == 0]
        assert len(zc) == 3 * nmux + nl
        zc = np.array(zc[:3 * nmux])
        zhat += [zc[i * nmux:(i + 1) * nmux] for i in range(3)]
    pi = C.perm(nmux, 5)
    inv = np.zeros(nmux, int)
    inv[pi] = np.arange(nmux)
    D = 5 if longi else 1
    nok = ntot = 0
    for n in range(len(zhat) - (D - 1)):
        z = np.zeros(nmux, complex)
        for j in range(nmux):
            i = int(inv[j])
            z[j] = zhat[n + (i % D)][i]
        x = decode_block(z, L, levels, rates, False)
        by = np.packbits(x ^ C.prbs(L))
        ntot += 1
        if outf:
            outf.write(by[:pb].tobytes())
        nok += True if pay is None else np.array_equal(by[:pb], pay[n * pb:(n + 1) * pb])
    print('multiplex frames decoded equal to the payload: %d of %d' % (nok, ntot))
    ok &= nok == ntot and ntot > 0
    print('PASS' if ok else 'FAIL')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
