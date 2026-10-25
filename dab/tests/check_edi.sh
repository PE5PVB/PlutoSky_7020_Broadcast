#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# EDI input against independent software: ODR-DabMux (any build with the EDI TCP output) multiplexes two MPEG-1 Layer II services
# with unequal error protection (UEP, 64 kbit/s level 3 and 128 kbit/s level 2) and a PRBS data sub-channel (EEP-A), serves EDI
# over TCP; build/edi_file reads it like skypluto-dab and modulates; welle-cli (welle.io) decodes the signal and the audio of
# both services is compared with the input.
#   tests/check_edi.sh
# Needs odr-dabmux (ODRMUX=<path>), welle-cli (WELLE=<path>, LD_LIBRARY_PATH for its libraries) and numpy. Run `make` first.
set -e
HERE=$(cd "$(dirname "$0")/.." && pwd)
ODRMUX=${ODRMUX:-odr-dabmux}
WELLE=${WELLE:-welle-cli}
W=$(mktemp -d)
trap 'kill $MUXPID 2>/dev/null; [ -n "$KEEP" ] || rm -rf "$W"' EXIT
python3 - "$W" <<'PY'
import sys, numpy as np
# a signal that never repeats (random-walk tones with random envelopes), so the alignment with the decoded audio is unique
fs = 48000; n = fs * 14
def voice(seed):
    r = np.random.RandomState(seed); y = np.zeros(n)
    for k in range(5):
        f = 200 + 150 * k + np.cumsum(r.randn(n)) * 0.02; f = np.clip(f, 100, 4000)
        env = np.convolve(r.randn(n), np.ones(4800) / 4800, 'same'); env = env / np.abs(env).max()
        y += 0.15 * np.abs(env) * np.sin(2 * np.pi * np.cumsum(f) / fs)
    return y
np.stack([voice(1), voice(2)], 1).astype(np.float32).tofile(sys.argv[1] + '/a.f32')
np.stack([voice(3), voice(4)], 1).astype(np.float32).tofile(sys.argv[1] + '/b.f32')
PY
"$HERE/build/mp2_file" "$W/a.f32" 64 "$W/a.mp2"
"$HERE/build/mp2_file" "$W/b.f32" 128 "$W/b.mp2"
cat > "$W/mux.conf" <<CONF
general { dabmode 1
 nbframes 0
 syslog false
 tist false
 managementport 0 }
remotecontrol { telnetport 0 }
ensemble { id 0x4fff
 ecc 0xe1
 label "EDI test"
 shortlabel "EDI" }
services {
 srv-a { id 0x4daa
  label "Service A" }
 srv-b { id 0x4dab
  label "Service B" }
 srv-d { id 0x4dac
  label "PRBS data" }
}
subchannels {
 sub-a { type audio
  bitrate 64
  id 1
  protection-profile UEP
  protection 3
  inputproto file
  inputuri "$W/a.mp2" }
 sub-b { type audio
  bitrate 128
  id 2
  protection-profile UEP
  protection 2
  inputproto file
  inputuri "$W/b.mp2" }
 sub-d { type data
  bitrate 16
  id 3
  protection 3
  inputproto prbs
  inputuri "prbs://" }
}
components {
 comp-a { service srv-a
  subchannel sub-a }
 comp-b { service srv-b
  subchannel sub-b }
 comp-d { service srv-d
  subchannel sub-d }
}
outputs {
 throttle "simul://"
 edi { destinations { tcp1 { protocol tcp
   listenport 13977 } }
  enable_pft false }
}
CONF
"$ODRMUX" "$W/mux.conf" > "$W/mux.log" 2>&1 &
MUXPID=$!
sleep 2
"$HERE/build/edi_file" tcp://127.0.0.1:13977 9 "$W/tx.cf32.iq"
kill $MUXPID 2>/dev/null || true
( cd "$W" && timeout 40 stdbuf -oL -eL "$WELLE" -f tx.cf32.iq -D 2>&1 | tr -s '\r' '\n' | sed -e "s/\*\*\*\* Enter '.' to quit.//g" \
    | grep -v '^[[:space:]]*$' | head -600 > welle.log ) || true
grep -E "Ensemble|Service|label|SubCh|UEP|EEP|protection|bitrate" "$W/welle.log" | sort -u | head -20
ls "$W"/*.wav 2>/dev/null
[ -z "$KEEP" ] || echo "kept: $W"
python3 - "$W" <<'PY'
import sys, glob, numpy as np
fs = 48000; w = sys.argv[1]
ok = True
for name, ref in (('Service A', 'a'), ('Service B', 'b')):
    f = glob.glob('%s/%s*.wav' % (w, name))
    if not f:
        print(name, ': no audio decoded'); ok = False; continue
    x = np.fromfile('%s/%s.f32' % (w, ref), np.float32).reshape(-1, 2).astype(float)
    raw = open(f[0], 'rb').read()[44:]
    y = np.frombuffer(raw[:len(raw) // 4 * 4], np.int16).reshape(-1, 2).astype(float) / 32768
    res = []
    for s in range(fs, len(y) - fs, fs):
        seg = y[s:s + fs // 2, 0]
        c = np.fft.irfft(np.fft.rfft(x[:, 0]) * np.conj(np.fft.rfft(seg, len(x))), len(x))
        k = int(np.argmax(c[:len(x) - len(seg)]))
        r = x[k:k + fs // 2]; d = y[s:s + fs // 2]
        res.append(10 * np.log10(np.sum(r ** 2) / np.sum((d - r) ** 2)))
    print('%s: decoded %.1f s, SNR per second (dB): %s' % (name, len(y) / fs, ' '.join('%.1f' % v for v in res)))
    # welle-cli plays the file in a loop: one second around the wrap is wrong, the rest must be good
    ok &= len(y) > 2 * fs and len(res) > 3 and sum(v > 15 for v in res) >= len(res) - 1
print('PASS' if ok else 'FAIL')
PY
