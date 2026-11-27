"""
Bit-exact model of rtl/note_finder.v (octave check + parabolic interpolation +
note lookup), checked against max_freq() in fft_golden.py.

  python note_hw_model.py          -> writes mem/log2_lut.mem, mem/note_bounds.mem,
                                      vectors/note_tests.txt + vectors/note_<case>_pow.txt
                                      and prints model-vs-golden agreement

Hardware arithmetic (everything integer, P = re^2 + im^2 of the unscaled FFT):

  octave check : c = j>>1; while c-2 >= MIN_BIN:
                   k = first argmax P[c-2..c+2]
                   if P[k] >= P[k-1] and P[k] >= P[k+1] and R*P[k] > P[j]: j = k
                   else stop
                 R = 10, 20, 50, 100  for sub_ratio 0.1, 0.05, 0.02, 0.01 (SW5:SW4)
  log2         : L(P) = e*65536 + LUT[10 mantissa bits after the leading one]
                 e = floor(log2 P);  LUT[i] = round(65536*log2(1 + i/1024));  L(0) = 0
  interpolation: if P[j]>=P[j-1] and P[j]>=P[j+1] and den = 2Lc-Ln-Lp > 0:
                   pos = (2j-1)*2048 + floor(4096*(Lc-Lp)/den)    (Q12 bins)
                 else pos = j*4096
                 (log2 instead of ln: the ratio is the same)
  note         : midi = largest m in 24..127 with BOUND[m] <= pos,
                 BOUND[m] = ceil(4096 * f(m - 0.5) / (fs/N))   (= round(midi) in golden)
"""
import math
import os
import sys
import types

import numpy as np

try:
    import sounddevice  # noqa: F401
except (ImportError, OSError):
    sys.modules["sounddevice"] = types.ModuleType("sounddevice")

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fft_golden as g  # noqa: E402

FS, N = 48000, 4096
BIN = FS / N
MIN_BIN = 4
THRESH = 107367628900                 # 100 * 32767^2, as in power_peak.v
RATIO = (10, 20, 50, 100)             # sub_sel 0..3
SUB_RATIO = (0.1, 0.05, 0.02, 0.01)
MIDI_LO, MIDI_HI = 24, 127
LUT_BITS = 10

LUT = [round(65536 * math.log2(1 + i / 2**LUT_BITS)) for i in range(2**LUT_BITS)]
LUT = [min(v, 65535) for v in LUT]
BOUND = [math.ceil(4096 * 440 * 2 ** ((m - 0.5 - 69) / 12) / BIN) for m in range(MIDI_LO, MIDI_HI + 1)]


def log2q(p):
    if p == 0:
        return 0
    e = p.bit_length() - 1
    norm = (p << (63 - e)) & ((1 << 64) - 1)
    idx = (norm >> (63 - LUT_BITS)) & (2**LUT_BITS - 1)
    return (e << 16) | LUT[idx]


def divq12(num, den):
    """Restoring division, 13 quotient bits: floor(num * 4096 / den), num <= den."""
    r, q = num, 0
    for b in range(12, -1, -1):
        if r >= den:
            q |= 1 << b
            r -= den
        r <<= 1
    return q


def hw_note(P, sub_sel=0):
    """P: list of 2048 python ints. Returns (ok, j_raw, j, pos_q12, midi)."""
    j = MIN_BIN
    for k in range(MIN_BIN, N // 2 - 1):          # bins 4..2046, first max
        if P[k] > P[j]:
            j = k
    j_raw = j
    if P[j] < THRESH:
        return (0, j_raw, j, 0, 0)
    R = RATIO[sub_sel]
    while (j >> 1) - 2 >= MIN_BIN:
        c = j >> 1
        k = c - 2
        for t in range(c - 1, c + 3):
            if P[t] > P[k]:
                k = t
        if P[k] >= P[k - 1] and P[k] >= P[k + 1] and R * P[k] > P[j]:
            j = k
        else:
            break
    pp, pc, pn = P[j - 1], P[j], P[j + 1]
    Lp, Lc, Ln = log2q(pp), log2q(pc), log2q(pn)
    den = 2 * Lc - Ln - Lp
    if pc >= pp and pc >= pn and den > 0:
        pos = (2 * j - 1) * 2048 + divq12(Lc - Lp, den)
    else:
        pos = j * 4096
    midi = 0
    for i in range(len(BOUND) - 1, -1, -1):
        if BOUND[i] <= pos:
            midi = MIDI_LO + i
            break
    return (1 if midi else 0, j_raw, j, pos, midi)


# ------------------------------------------------------------------ signals
t = np.arange(N) / FS


def power_of(sig):
    """Fixed-point path the hardware computes: quantize, Q15 window, FFT, re^2+im^2."""
    xw = g.window_fixed(g.quantize(sig)).astype(np.float64)
    y = np.fft.fft(xw)
    re, im = np.round(y.real).astype(np.int64), np.round(y.imag).astype(np.int64)
    P = [int(a) * int(a) + int(b) * int(b) for a, b in zip(re[:N // 2], im[:N // 2])]
    return P, y


def golden(y, sub_sel):
    r = g.max_freq(y / 32767.0, sub_ratio=SUB_RATIO[sub_sel])
    return 0 if r is None else r[1]


def harmonic(f0, amps, phase=0.3, noise=0.0, rng=None):
    s = sum(a * np.sin(2 * np.pi * f0 * (h + 1) * t + phase * (h + 1)) for h, a in enumerate(amps))
    s = s / max(1.0, np.max(np.abs(s)) / 0.7)
    if noise and rng is not None:
        s = s + noise * rng.standard_normal(N)
    return s


def build_cases():
    rng = np.random.default_rng(1)
    cases = []
    # 1. golden sweep: E2..C6, -30/0/+30 cents, pure sine (same as sweep_test.py)
    for m in range(40, 85):
        for d in (-30, 0, 30):
            f = 440 * 2 ** ((m - 69 + d / 100) / 12)
            cases.append((f"sine_m{m}_{d:+d}", 0.5 * np.sin(2 * np.pi * f * t + 0.3), (0,)))
    # 2. harmonic-rich notes: 2nd harmonic louder than the fundamental
    for m in range(40, 72, 3):
        f = 440 * 2 ** ((m - 69) / 12)
        for rel in (0.6, 0.4, 0.25, 0.15):           # fundamental amplitude vs H2 = 1
            amps = [rel, 1.0, 0.3, 0.15]
            cases.append((f"harm_m{m}_r{int(rel*100)}", harmonic(f, amps, noise=1e-3, rng=rng), (0, 1, 2, 3)))
    # 3. dominant 4th harmonic (guard has to step down twice)
    for m in (45, 50, 55, 59):
        f = 440 * 2 ** ((m - 69) / 12)
        cases.append((f"h4_m{m}", harmonic(f, [0.5, 0.6, 0.3, 1.0], noise=1e-3, rng=rng), (0, 1)))
    # 4. the test vectors and silence
    cases.append(("a440", 0.8 * np.sin(2 * np.pi * 440 * t), (0,)))
    cases.append(("e2", 0.8 * np.sin(2 * np.pi * 82.41 * t), (0,)))
    cases.append(("mix3", 0.5 * g.x, (0,)))
    cases.append(("silence", np.zeros(N), (0,)))
    cases.append(("noise", 2e-4 * rng.standard_normal(N), (0,)))
    return cases


def main():
    mem = os.path.join(HERE, "..", "mem")
    vec = os.path.join(HERE, "..", "vectors")
    os.makedirs(mem, exist_ok=True)
    os.makedirs(vec, exist_ok=True)

    with open(os.path.join(mem, "log2_lut.mem"), "w") as f:
        f.writelines(f"{v:04x}\n" for v in LUT)
    with open(os.path.join(mem, "note_bounds.mem"), "w") as f:
        f.writelines(f"{v:06x}\n" for v in BOUND)

    tests, n_cmp, n_same, diffs = [], 0, 0, []
    for name, sig, subs in build_cases():
        P, y = power_of(sig)
        for s in subs:
            ok, j_raw, j, pos, midi = hw_note(P, s)
            gm = golden(y, s)
            n_cmp += 1
            if gm == midi:
                n_same += 1
            else:
                diffs.append((name, s, gm, midi, pos / 4096 * BIN))
            tests.append((name, s, j_raw, P[j_raw], 1 if P[j_raw] < THRESH else 0, j, pos, midi))
        with open(os.path.join(vec, f"note_{name}_pow.txt"), "w") as f:
            f.writelines(f"{p:016x}\n" for p in P)

    with open(os.path.join(vec, "note_tests.txt"), "w") as f:
        f.write(f"{len(tests)}\n")
        for name, s, jr, pj, sil, j, pos, midi in tests:
            f.write(f"{name} {s} {jr} {pj:016x} {sil} {j} {pos} {midi}\n")

    names = ['C', 'C#', 'D', 'D#', 'E', 'F', 'F#', 'G', 'G#', 'A', 'A#', 'B']
    nn = lambda m: f"{names[m % 12]}{m // 12 - 1}" if m else "none"   # noqa: E731
    print(f"model vs golden max_freq(): {n_same}/{n_cmp} same note")
    for d in diffs:
        print(f"  DIFF {d[0]} sub_sel={d[1]}: golden {nn(d[2])}, hw {nn(d[3])} ({d[4]:.2f} Hz)")
    print(f"wrote {len(tests)} tests to vectors/note_tests.txt")
    return tests


if __name__ == "__main__":
    main()
