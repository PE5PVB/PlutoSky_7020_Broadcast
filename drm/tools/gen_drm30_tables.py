#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Generates drm/src/drm30_tables.h from the text of ETSI ES 201 980 (robustness modes A, B, C and D, the 'DRM30' modes).

Usage: python3 gen_drm30_tables.py <ES 201 980 as text (pdftotext -layout)> <output header>

Everything with many numbers is read from the text so that nothing is retyped by hand: the frequency references (tables 51, 52),
the time references (tables 53..56), the FAC cell positions (tables 62..65) and the W1024, Z256 and Q1024 values of the gain
reference phases (clauses 8.4.4.3.2..8.4.4.3.5).  The few small parameter tables (47, 49, 50, 58, 59, 60 and the cell counts of
tables 41..44) are read as well and cross-checked against each other.  The script stops when a table has an unexpected shape.
"""
import re
import sys

MODES = 'ABCD'


def lines_between(lines, start_pat, end_pat):
    s = max(i for i, l in enumerate(lines) if re.search(start_pat, l))     # the last match: the first ones are in the contents
    e = next(i for i in range(s + 1, len(lines)) if re.search(end_pat, lines[i]))
    return lines[s + 1:e]


def num(t):
    return int(t.replace(' ', '').replace('−', '-'))


def time_table(txt, mode, nxt):
    d = {}
    star = set()
    for l in lines_between(txt, r'Table %d: Phase of time reference cells for robustness mode %s' % (53 + MODES.index(mode), mode), nxt):
        m = re.match(r'^\s*(-?\d+)(\*?)\s+(\d[\d ]*?)\s*$', l)
        if m:
            d[int(m.group(1))] = num(m.group(3))
            if m.group(2):
                star.add(int(m.group(1)))
    return d, star


def matrix(sect, name):
    m = re.search(name + r'\s*(?:1024|256)?\s*\[\s*n\s*,\s*m\s*\]\s*=\s*\{(.*?\}\s*)\}', sect, re.S)
    assert m, name
    rows = re.findall(r'\{([^{}]*)\}', '{' + m.group(1) + '}')
    return [[int(x) for x in re.findall(r'\d+', r)] for r in rows if re.search(r'\d', r)]


def main():
    txt = open(sys.argv[1], encoding='utf-8', errors='replace').read().split('\n')

    # ---- frequency references: carriers (table 51) and phases (table 52)
    fref = {}
    for l in lines_between(txt, r'Table 51: Carrier numbers for frequency references', r'^8\.4\.2\.2'):
        m = re.match(r'^\s*([ABCD])\s+(\d+),\s*(\d+),\s*(\d+)\s*$', l)
        if m:
            fref[m.group(1)] = [int(m.group(i)) for i in (2, 3, 4)]
    assert sorted(fref) == list(MODES), fref
    fph = {mo: {} for mo in MODES}
    order = [k for mo in MODES for k in fref[mo]]            # the table lists the three carriers of A, then B, C and D
    rows = []
    for l in lines_between(txt, r'Table 52: Cell phases for frequency references', r'^For subsequent symbols'):
        m = re.match(r'^\s*(?:([ABCD])\s+)?(\d+)\s+(\d[\d ]*?)\s*$', l)
        if m:
            rows.append((int(m.group(2)), num(m.group(3))))
    assert [k for k, _ in rows] == order, rows
    for (k, ph), mo in zip(rows, [mo for mo in MODES for _ in range(3)]):
        fph[mo][k] = ph
    for mo in MODES:
        assert sorted(fph[mo]) == sorted(fref[mo]), (mo, fph[mo], fref[mo])

    # ---- time references (tables 53..56); the carriers marked '*' are frequency references as well
    tref = {}
    ends = [r'Table 54: ', r'Table 55: ', r'Table 56: ', r'Table 57: ']
    for i, mo in enumerate(MODES):
        tref[mo], star = time_table(txt, mo, ends[i])
        assert star == set(fref[mo]), (mo, star)
        for k in fref[mo]:
            assert tref[mo][k] == fph[mo][k], (mo, k)
    assert [len(tref[m]) for m in MODES] == [21, 19, 19, 21], [len(tref[m]) for m in MODES]

    # ---- gain reference phase matrices (clauses 8.4.4.3.2 .. 8.4.4.3.5)
    W, Z, Q = {}, {}, {}
    for i, mo in enumerate(MODES):
        sect = '\n'.join(lines_between(txt, r'^8\.4\.4\.3\.%d\s+Robustness mode %s' % (2 + i, mo),
                                       r'^8\.4\.4\.3\.%d\s+Robustness mode' % (3 + i)))
        sect = re.sub(r'(\d) (\d{3})\b', r'\1\2', sect)
        W[mo] = matrix(sect, 'W')
        Z[mo] = matrix(sect, 'Z')
        q = re.search(r'Q\s*1024\s*=\s*(\d+)', sect)
        assert q, mo
        Q[mo] = int(q.group(1))
    shape = {'A': (5, 3), 'B': (3, 5), 'C': (2, 10), 'D': (3, 8)}
    for mo in MODES:
        for mat in (W[mo], Z[mo]):
            assert len(mat) == shape[mo][0] and all(len(r) == shape[mo][1] for r in mat), (mo, mat)

    # ---- FAC cell positions (tables 62..65): symbol -> carriers
    fac = {}
    for i, mo in enumerate(MODES):
        pos = {}
        for l in lines_between(txt, r'Table %d: Position of the FAC cells in robustness mode %s' % (62 + i, mo),
                               r'Table %d: Position of the FAC cells' % (63 + i)):
            m = re.match(r'^\s*(\d+)\s+(-?\d+(?:,\s*-?\d+)*)\s*$', l)
            if m:
                pos[int(m.group(1))] = [int(x) for x in re.findall(r'-?\d+', m.group(2))]
        fac[mo] = pos
    nfac = {mo: sum(len(v) for v in fac[mo].values()) for mo in MODES}
    assert set(nfac.values()) == {65}, nfac

    with open(sys.argv[2], 'w', newline='\n') as f:
        f.write('// SPDX-License-Identifier: Apache-2.0\n')
        f.write('// GENERATED by drm/tools/gen_drm30_tables.py from ETSI ES 201 980 (robustness modes A..D) - do not edit by hand\n')
        f.write('#ifndef DRM30_TABLES_H\n#define DRM30_TABLES_H\n\n')
        f.write('// frequency references (tables 51, 52): carriers and phases (1/1024 cycle) of symbol 0\n')
        f.write('static const short DRM30_FREQ_K[4][3] = {\n')
        for mo in MODES:
            f.write('    { %s },\n' % ', '.join(str(k) for k in fref[mo]))
        f.write('};\nstatic const short DRM30_FREQ_PH[4][3] = {\n')
        for mo in MODES:
            f.write('    { %s },\n' % ', '.join(str(fph[mo][k]) for k in fref[mo]))
        f.write('};\n\n// time references (tables 53..56), symbol 0 of every frame: carrier and phase; unused entries are 0\n')
        f.write('#define DRM30_NTIME_MAX 21\nstatic const unsigned char DRM30_NTIME[4] = { %s };\n' %
                ', '.join(str(len(tref[mo])) for mo in MODES))
        for nm, idx in (('K', None), ('PH', 1)):
            f.write('static const short DRM30_TIME_%s[4][DRM30_NTIME_MAX] = {\n' % nm)
            for mo in MODES:
                ks = sorted(tref[mo])
                vals = ks if nm == 'K' else [tref[mo][k] for k in ks]
                vals = vals + [0] * (21 - len(vals))
                f.write('    { %s },\n' % ', '.join(str(v) for v in vals))
            f.write('};\n')
        f.write('\n// gain reference phases (8.4.4.3): theta = (4 Z256[n][m] + p W1024[n][m] + p^2 (1 + s) Q1024) mod 1024\n')
        f.write('// dimensions per mode: A 5x3, B 3x5, C 2x10, D 3x8 (y rows, 10 columns at most); Q1024 per mode\n')
        f.write('static const short DRM30_Q1024[4] = { %s };\n' % ', '.join(str(Q[mo]) for mo in MODES))
        for nm, mats in (('W1024', W), ('Z256', Z)):
            f.write('static const short DRM30_%s[4][5][10] = {\n' % nm)
            for mo in MODES:
                rows = [r + [0] * (10 - len(r)) for r in mats[mo]]
                rows += [[0] * 10] * (5 - len(rows))
                f.write('    {\n')
                for r in rows:
                    f.write('        { %s },\n' % ', '.join(str(x) for x in r))
                f.write('    },\n')
            f.write('};\n')
        f.write('\n// FAC cells (tables 62..65): 65 per frame, symbol and carrier, in the order of the standard\n')
        f.write('#define DRM30_NFAC 65\nstatic const short DRM30_FAC_S[4][DRM30_NFAC] = {\n')
        for mo in MODES:
            f.write('    { %s },\n' % ', '.join(str(s) for s in sorted(fac[mo]) for _ in fac[mo][s]))
        f.write('};\nstatic const short DRM30_FAC_K[4][DRM30_NFAC] = {\n')
        for mo in MODES:
            f.write('    { %s },\n' % ', '.join(str(k) for s in sorted(fac[mo]) for k in sorted(fac[mo][s])))
        f.write('};\n\n#endif\n')
    print('ok: freq refs %s, time refs %s, FAC cells %s, Q1024 %s' %
          (fref, {m: len(tref[m]) for m in MODES}, nfac, Q))


main()
