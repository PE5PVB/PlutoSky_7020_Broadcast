#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Independent receiver for the DRM+ (mode E) signal of drm_tx_file, written from ETSI ES 201 980 V4.3.1 and sharing no code
with the transmitter (only the pilot tables of drm_tables.h are read).

  check_drm.py <signal.cf32> <payload.bin> [qam=4|16] [prot=0..3] [sdc=0|1]

The OFDM symbols are demodulated with a 6912-point FFT, the pilot cells are compared with their defined values (error vector
magnitude), the FAC of every frame and the SDC of every super frame are decoded (CRC), and the MSC is decoded to the bytes of
the logical frames, which must be equal to the payload.
"""
import re
import sys
import numpy as np

NU, NG, NSYM, KMIN, KMAX, NK = 6912, 768, 7680, -106, 106, 213
NS, NFR, NMUX, NFAC, NSDC = 40, 4, 7460, 244, 936
SCALE = 0.25 / 14.6


def read_tables(path):
    t = open(path).read()
    def arr(name):
        m = re.search(name + r'\[[^\]]*\](\[\d+\])?\s*=\s*\{(.*?)\};', t, re.S)
        return [int(x) for x in re.findall(r'-?\d+', m.group(2))]
    return dict(time_k=arr('DRM_TIME_K'), time_ph=arr('DRM_TIME_PH'), ph4=arr('DRM_AFS_PH4'), ph39=arr('DRM_AFS_PH39'),
                g4=arr('DRM_AFS_GAIN4'), g39=arr('DRM_AFS_GAIN39'), R=arr('DRM_R1024'), Z=arr('DRM_Z1024'), Q=arr('DRM_Q1024'))


# ---- the grid (clause 8)
def grid(tab):
    """kind[f][s][k - KMIN]: 0 data, 1 time, 2 gain, 3 afs, 4 fac, 5 sdc; and the pilot values"""
    R, Z, Q = (np.array(tab[x]).reshape(4, 10) for x in 'RZQ')
    kind = np.zeros((NFR, NS, NK), int)
    val = np.zeros((NFR, NS, NK), complex)
    for f in range(NFR):
        for s in range(NS):
            n, m = s % 4, s // 4
            for k in range(KMIN, KMAX + 1):
                if (k - 2 - 4 * n) % 16 == 0:
                    p = (k - 2 - 4 * n) // 16
                    ph = (p * p * R[n][m] + p * Z[n][m] + Q[n][m]) % 1024
                    amp = 2.0 if abs(k) >= 102 else np.sqrt(2)
                    kind[f, s, k - KMIN] = 2
                    val[f, s, k - KMIN] = amp * np.exp(2j * np.pi * ph / 1024)
            if s == 0:
                for k, ph in zip(tab['time_k'], tab['time_ph']):
                    kind[f, s, k - KMIN] = 1
                    val[f, s, k - KMIN] = np.sqrt(2) * np.exp(2j * np.pi * ph / 1024)
            if (f, s) in ((0, 4), (3, 39)):
                ph, gn = (tab['ph4'], tab['g4']) if f == 0 else (tab['ph39'], tab['g39'])
                for i in range(54):
                    k = -106 + 4 * i
                    if not gn[i]:
                        kind[f, s, k - KMIN] = 3
                        val[f, s, k - KMIN] = np.exp(2j * np.pi * ph[i] / 1024)
            if 5 <= s <= 26:
                a = list(range(-78, 83, 16)); b = list(range(-90, 87, 16)); c = list(range(-86, 91, 16)); d = list(range(-82, 79, 16))
                ks = {1: a, 2: b, 3: c, 0: d}[s % 4]
                if s == 26:
                    ks = b[:3]
                for k in ks:
                    assert kind[f, s, k - KMIN] == 0
                    kind[f, s, k - KMIN] = 4
            if f == 0 and s <= 4:
                for ki in range(NK):
                    if kind[f, s, ki] == 0:
                        kind[f, s, ki] = 5
    return kind, val


# ---- channel decoding (clause 7)
def crc(bits, deg, poly):
    reg = (1 << deg) - 1
    for b in bits:
        fb = (b ^ (reg >> (deg - 1))) & 1
        reg = (reg << 1) & ((1 << deg) - 1)
        if fb:
            reg ^= poly
    return (~reg) & ((1 << deg) - 1)


def prbs(n):
    r, out = 0x1FF, []
    for _ in range(n):
        o = ((r >> 8) ^ (r >> 4)) & 1
        r = ((r << 1) | o) & 0x1FF
        out.append(o)
    return np.array(out, np.uint8)


def perm(n, t):
    s = 1
    while s < n:
        s *= 2
    q = s // 4 - 1
    p = [0]
    for i in range(1, n):
        v = (t * p[-1] + q) % s
        while v >= n:
            v = (t * v + q) % s
        p.append(v)
    return np.array(p)


PAT = {  # table 27: rows B0..B5 per column
    (1, 6): [[1]] * 6, (1, 4): [[1]] * 4 + [[0]] * 2, (1, 3): [[1]] * 3 + [[0]] * 3,
    (2, 5): [[1, 1], [1, 1], [1, 0], [0, 0], [0, 0], [0, 0]], (1, 2): [[1]] * 2 + [[0]] * 4,
    (4, 7): [[1, 1, 1, 1], [1, 0, 1, 0], [0, 1, 0, 0], [0] * 4, [0] * 4, [0] * 4],
    (2, 3): [[1, 1], [1, 0]] + [[0, 0]] * 4, (3, 4): [[1, 1, 1], [1, 0, 0]] + [[0, 0, 0]] * 4}
TAIL = [  # table 28: B2 and B3 rows per rp
    ('000000', '000000'), ('100000', '000000'), ('100100', '000000'), ('110100', '000000'), ('110110', '000000'),
    ('111110', '000000'), ('111111', '000000'), ('111111', '100000'), ('111111', '100100'), ('111111', '110100'),
    ('111111', '110101'), ('111111', '111101')]
GEN = [0o133, 0o171, 0o145, 0o133, 0o171, 0o145]


def depuncture(llr, M, rx, ry, tail28, rp):
    """soft values of the mother code (M + 6 steps x 6), erasures = 0"""
    out = np.zeros((M + 6, 6))
    pos = 0
    pat = PAT[(rx, ry)]
    for i in range(M + 6):
        if i < M or not tail28:
            c = i % rx
            for j in range(6):
                if pat[j][c]:
                    out[i, j] = llr[pos]; pos += 1
        else:
            c = i - M
            for j in range(6):
                keep = 1 if j < 2 else (int(TAIL[rp][0][c]) if j == 2 else int(TAIL[rp][1][c]) if j == 3 else 0)
                if keep:
                    out[i, j] = llr[pos]; pos += 1
    assert pos == len(llr), (pos, len(llr))
    return out


# trellis: state = the last 6 inputs (bit d = a(i-1-d)); a step with input u forms the window (state << 1) | u
_OUT = np.zeros((64, 2, 6), np.int8)
_NEXT = np.zeros((64, 2), int)
for st in range(64):
    for u in (0, 1):
        w = ((st << 1) | u) & 0x7F
        for j in range(6):
            mask = sum(1 << d for d in range(7) if (GEN[j] >> (6 - d)) & 1)
            _OUT[st, u, j] = bin(w & mask).count('1') & 1
        _NEXT[st, u] = w & 0x3F
_SGN = 1 - 2 * _OUT.astype(float)          # bit 0 -> +1, bit 1 -> -1 (llr positive = bit 0)


def viterbi(soft, M):
    T = M + 6
    metric = np.full(64, -1e18); metric[0] = 0
    back = np.zeros((T, 64), np.int8)
    prev = np.zeros((T, 64), np.int16)
    # predecessor table: for next state ns, the two (state, input) that lead to it
    pre = [[] for _ in range(64)]
    for st in range(64):
        for u in (0, 1):
            pre[_NEXT[st, u]].append((st, u))
    ps = np.array([[p[0][0], p[1][0]] for p in pre]); pu = np.array([[p[0][1], p[1][1]] for p in pre])
    for i in range(T):
        # branch metric of every (state, input)
        bm = (_SGN * soft[i]).sum(axis=2)    # 64 x 2
        cand = metric[ps] + bm[ps, pu]       # 64 x 2
        sel = cand.argmax(axis=1)
        metric = cand[np.arange(64), sel]
        prev[i] = ps[np.arange(64), sel]
        back[i] = pu[np.arange(64), sel]
    st = 0
    bits = np.zeros(T, np.uint8)
    for i in range(T - 1, -1, -1):
        bits[i] = back[i, st]
        st = prev[i, st]
    return bits[:M]


def demap(cells, levels):
    """hard decisions of the bit streams y_p (4-QAM: y0; 16-QAM: y0, y1 with the figures 29 and 30)"""
    n = len(cells)
    y = [np.zeros(2 * n, np.uint8) for _ in range(levels)]
    if levels == 1:
        y[0][0::2] = cells.real < 0
        y[0][1::2] = cells.imag < 0
    else:
        a = 1 / np.sqrt(10)
        L = np.array([-3, -1, 1, 3])
        lr = L[np.abs(cells.real[:, None] / a - L).argmin(axis=1)]
        li = L[np.abs(cells.imag[:, None] / a - L).argmin(axis=1)]
        i0 = {-3: 1, -1: 0, 1: 1, 3: 0}; i1 = {-3: 1, -1: 1, 1: 0, 3: 0}
        q0 = {3: 0, 1: 1, -1: 0, -3: 1}; q1 = {3: 0, 1: 0, -1: 1, -3: 1}
        y[0][0::2] = [i0[v] for v in lr]; y[1][0::2] = [i1[v] for v in lr]
        y[0][1::2] = [q0[v] for v in li]; y[1][1::2] = [q1[v] for v in li]
    return y


def decode_block(cells, nu_hint, levels, rates, fac):
    ncells = len(cells)
    y = demap(cells, levels)
    xs = []
    for p in range(levels):
        t = 21 if levels == 1 else (13 if p == 0 else 21)
        pi = perm(2 * ncells, t)
        v = np.zeros(2 * ncells, np.uint8)
        v[pi] = y[p]                            # y[i] = v[pi[i]]
        llr = 1.0 - 2.0 * v
        rx, ry = rates[p]
        if fac:
            M = nu_hint
            rp = 0
        else:
            avail = 2 * ncells - 12
            M = rx * (avail // ry)
            rp = avail - ry * (avail // ry)
        soft = depuncture(llr, M, rx, ry, not fac, rp)
        xs.append(viterbi(soft, M))
    return np.concatenate(xs)


def main():
    sig = np.fromfile(sys.argv[1], np.complex64)
    pay = np.fromfile(sys.argv[2], np.uint8) if sys.argv[2] != '-' else None   # '-': no reference payload (a capture)
    outf = open(sys.argv[6], 'wb') if len(sys.argv) > 6 else None            # the decoded logical frames
    qam = int(sys.argv[3]) if len(sys.argv) > 3 else 4
    prot = int(sys.argv[4]) if len(sys.argv) > 4 else 3
    sdc_mode = int(sys.argv[5]) if len(sys.argv) > 5 else 0
    levels = 1 if qam == 4 else 2
    rates = ([(1, 4), (1, 3), (2, 5), (1, 2)][prot],) if qam == 4 else \
        [((1, 6), (1, 2)), ((1, 4), (4, 7)), ((1, 3), (2, 3)), ((1, 2), (3, 4))][prot]
    avail = 2 * NMUX - 12
    L = sum(rx * (avail // ry) for rx, ry in rates)
    pb = L // 8
    nsf = len(sig) // (NSYM * NS * NFR)
    tab = read_tables(__file__.replace('tests/check_drm.py', 'src/drm_tables.h'))
    kind, pilots = grid(tab)
    ok = True

    # demodulation
    cells = np.zeros((nsf, NFR, NS, NK), complex)
    for sf in range(nsf):
        for f in range(NFR):
            for s in range(NS):
                i0 = ((sf * NFR + f) * NS + s) * NSYM + NG
                X = np.fft.fft(sig[i0:i0 + NU].astype(complex)) / NU / SCALE
                cells[sf, f, s] = np.concatenate([X[KMIN % NU:], X[:KMAX + 1]]) if False else \
                    np.array([X[k % NU] for k in range(KMIN, KMAX + 1)])
    # pilots
    pm = kind[None] >= 0
    mask = (kind >= 1) & (kind <= 3)
    err = np.abs(cells[:, mask] - pilots[mask][None]).max()
    print('pilot cells: largest deviation from the defined value %.2e' % err)
    ok &= err < 1e-3

    # FAC
    nfac_ok = 0
    for sf in range(nsf):
        for f in range(NFR):
            zc = np.array([cells[sf, f, s, ki] for s in range(NS) for ki in range(NK) if kind[f, s, ki] == 4])
            assert len(zc) == NFAC
            bits = decode_block(zc, 116, 1, [(1, 4)], True)
            bits = bits ^ prbs(116)
            chk = list(bits[:108]) + [0, 0, 0, 0]
            crc8 = crc(chk, 8, 0x1D)
            rx = int(''.join(map(str, bits[108:116])), 2)
            good = crc8 == rx
            nfac_ok += good
            if sf == 0 and f == 0:
                fld = lambda a, n: int(''.join(map(str, bits[a:a + n])), 2)
                print('FAC 0: identity %d, RM %d, spectrum %d, interleaver %d, MSC mode %d, SDC mode %d, services %d, '
                      'service id %06X, language %d, audio/data %d, programme type %d, CRC %s' %
                      (fld(1, 2), fld(3, 1), fld(4, 3), fld(7, 1), fld(8, 2), fld(10, 1), fld(11, 4), fld(20 + 0, 24),
                       fld(20 + 24 + 2 + 1, 4), fld(20 + 24 + 2 + 1 + 4, 1), fld(20 + 24 + 2 + 1 + 4 + 1, 5), 'ok' if good else 'BAD'))
    print('FAC blocks with a correct CRC: %d of %d' % (nfac_ok, nsf * NFR))
    ok &= nfac_ok == nsf * NFR

    # SDC
    lsdc = 465 if sdc_mode else 930
    nbytes = 55 if sdc_mode else 113
    nsdc_ok = 0
    for sf in range(nsf):
        zc = np.array([cells[sf, 0, s, ki] for s in range(NS) for ki in range(NK) if kind[0, s, ki] == 5])
        assert len(zc) == NSDC
        bits = decode_block(zc, lsdc, 1, [(1, 4 if sdc_mode else 2)], False)
        bits = bits ^ prbs(lsdc)
        dat = bits[4:4 + nbytes * 8]
        crc16 = crc([0] * 8 + list(dat), 16, 0x1021)
        rx = int(''.join(map(str, bits[4 + nbytes * 8:20 + nbytes * 8])), 2)
        nsdc_ok += crc16 == rx
        if sf == 0:
            by = bytes(int(''.join(map(str, dat[8 * i:8 * i + 8])), 2) for i in range(nbytes))
            i, ents = 0, []
            while i + 1 < len(by) and by[i:i + 2] != b'\0\0':
                ln = by[i] >> 1; typ = by[i + 1] >> 4 if False else (by[i] & 1, 0)
                hdr = int.from_bytes(by[i:i + 2], 'big')
                ln = (hdr >> 9) & 0x7F; ver = (hdr >> 8) & 1; typ = (hdr >> 4) & 0xF
                body = by[i + 1:i + 2 + ln]
                ents.append((typ, ln))
                i += 2 + ln if False else 1 + 1 + ln
            print('SDC 0: AFS index %d, entities (type, body length) %s, CRC %s' %
                  (int(''.join(map(str, bits[:4])), 2), ents, 'ok' if crc16 == rx else 'BAD'))
    print('SDC blocks with a correct CRC: %d of %d' % (nsdc_ok, nsf))
    ok &= nsdc_ok == nsf

    # MSC: the cells of each super frame in the order of clause 8.6.2, then the inverse of the interleavers
    S = []
    for sf in range(nsf):
        zc = [cells[sf, f, s, ki] for f in range(NFR) for s in range(NS) for ki in range(NK) if kind[f, s, ki] == 0]
        assert len(zc) == NMUX * 4 + 2, len(zc)
        S.append(np.array(zc[:NMUX * 4]))
    zhat = [S[sf][i * NMUX:(i + 1) * NMUX] for sf in range(nsf) for i in range(4)]    # interleaved multiplex frames
    pi = perm(NMUX, 5)
    inv = np.zeros(NMUX, int); inv[pi] = np.arange(NMUX)
    bad_bytes, nfr_ok, nfr_tot = 0, 0, 0
    for n in range(len(zhat) - 5):                                # needs the frames n .. n + 5
        z = np.zeros(NMUX, complex)
        for j in range(NMUX):                                     # z_n[j] sits in zhat_{n + d}[i], i = inv[j], d = i mod 6
            i = int(inv[j]); z[j] = zhat[n + i % 6][i]
        if n < 0:
            continue
        x = decode_block(z, L, levels, rates, False)
        bits = x ^ prbs(L)
        by = np.packbits(bits[:pb * 8])
        if outf:
            outf.write(by.tobytes())
        nfr_tot += 1
        if pay is None:
            nfr_ok += 1
            continue
        want = pay[n * pb:(n + 1) * pb]
        if len(want) == pb and np.array_equal(by, want):
            nfr_ok += 1
        else:
            bad_bytes += int((by != want[:len(by)]).sum()) if len(want) == pb else -1
    print('multiplex frames decoded equal to the payload: %d of %d' % (nfr_ok, nfr_tot))
    ok &= nfr_ok == nfr_tot and nfr_tot > 0
    print('PASS' if ok else 'FAIL')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
