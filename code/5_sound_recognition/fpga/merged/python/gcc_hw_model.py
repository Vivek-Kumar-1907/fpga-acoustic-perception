"""
Bit-exact model of rtl/gcc_dir.v -- GCC-PHAT direction finding on the shared FFT.

Same algorithm as gcc_phat() in 3_direction_gcc_phat/real_audio_test._v2.py,
rearranged for hardware:

  Python (float)                         Hardware (this model = gcc_dir.v)
  ------------------------------------   ------------------------------------------
  a, b = +-25 ms (2400 samples) around   dual_framer: per 4096-sample frame, finds the
  the detected clap, rfft zero-padded    loudest sample (max of |mic2|, |mic3|, first one),
                                         takes 2400 samples centred on it (shifted to stay
                                         inside the frame), zeros elsewhere, rectangular
                                         window (x*32767>>15), and runs them through the
                                         shared 4096-point FFT as two extra frames
                                         (frame order: note frame, mic2 dir, mic3 dir)
  A = rfft(a), B = rfft(b)               the shared FFT (zero-padded to 4096)
  G = B * conj(A);  G / |G|              PHAT keeps only the phase:  phase(B) - phase(A)
                                         phases from a 16-step CORDIC (no multipliers),
                                         16-bit turns (65536 = 360 deg)
  irfft(G/|G|), lags -kmax..kmax         direct inverse DFT at the lags we need:
                                         R[k] = sum_{f=1}^{2047} cos(dphi_f + 2*pi*f*k/N)
                                         (1024-entry Q14 cosine table, 193 lags +-96)
  argmax |R| in |k| <= kmax              same, first maximum
  (none)                                 quality check: nothing outside +-kmax (over +-96
                                         lags) may be > 1.25x the in-range peak (else "OUT")
  (none)                                 peak-sharpness test (the paper's plan for clap 3):
                                         y2 = best OTHER local maximum of |R| in range;
                                         if 4*y0 < 5*y2 (peak < 1.25x) -> "AMB"
  rect window, all bins equal            sub mode: Hann-tapered segment, and only bins
                                         within 40 dB of the strongest count (masked PHAT),
                                         so notes and tones work; < 8 such bins -> "FEW"
  (none)                                 parabolic interpolation on |R| (k-1, k, k+1)
  theta = asin(c*k/(fs*d))               table indexed by the lag in 1/16 sample

  sw[6] = 1 ("int" mode): rectangular segment, every bin, whole-sample lag, no
  quality checks -- exactly the Python. Status: INV or OK.
  sub mode status precedence: FEW, LOW (peak < 0.15), OUT, AMB, INV, OK.

  python gcc_hw_model.py            -> mem/dir_cos.mem, mem/dir_angle.mem,
                                       vectors/dir_tests.txt + vectors/dir_<case>_fft.txt,
                                       and a validation report vs the Python gcc_phat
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

# ------------------------------------------------------------------ parameters
FS = 48000
N = 4096
C_SOUND = 343.0
MIC_D = 0.08                                   # measured mic spacing (m)
KMAX = math.ceil(MIC_D * FS / C_SOUND)         # 12 for 8 cm (same rule as the Python)
LAGX = 96                                      # lags searched for the quality check
MIN_BIN = 4
SEG = 2400                                     # +-25 ms, as the Python script
CORDIC_IT = 16
COS_BITS = 10
COS_AMP = 16383                                # Q14
# loudness gate: same level as the note branch silence threshold (P >= 100*32767^2)
# expressed on the CORDIC magnitude (gain K): |X| >= 10*32767  ->  x_cordic >= K*327670
CORDIC_K = math.prod(math.sqrt(1 + 2.0 ** (-2 * i)) for i in range(CORDIC_IT))
MAG_TH = int(round(CORDIC_K * 10 * 32767))
PK_MUL, PK_SH = 125, 22                         # pk_milli = |R|*125 >> 22  (~1000 * |R|/(2047*16383))

ATAN = [int(round(math.atan(2.0 ** -i) / (2 * math.pi) * 65536)) for i in range(CORDIC_IT)]
COS = [int(round(COS_AMP * math.cos(2 * math.pi * i / 2 ** COS_BITS))) for i in range(2 ** COS_BITS)]

ANG_INVALID = -2048                            # 12-bit 0x800
ANG_LEN = 32 * KMAX + 1                        # lag_q4 = -16*KMAX .. +16*KMAX


def angle_table(d=MIC_D, kmax=KMAX):
    t = []
    for i in range(32 * kmax + 1):
        lag = (i - 16 * kmax) / 16.0
        r = C_SOUND * lag / (FS * d)
        t.append(ANG_INVALID if abs(r) > 1 else int(round(10 * math.degrees(math.asin(r)))))
    return t


ANG = angle_table()

ST_OK, ST_OUT, ST_INV, ST_AMB, ST_FEW, ST_LOW = 0, 1, 2, 3, 4, 5
ST_NAME = {ST_OK: "OK", ST_OUT: "OUT", ST_INV: "INV", ST_AMB: "AMB", ST_FEW: "FEW", ST_LOW: "LOW"}
PK_MIN = 150                                   # PHAT peak height < 0.15 -> "LOW" (no real correlation)

# sub mode: Hann taper over the 2400-sample segment, and masked PHAT
HSEG = [int(round(32767 * (0.5 - 0.5 * math.cos(2 * math.pi * j / SEG)))) for j in range(SEG)]
MASK_LG = 53                                   # 40 dB in lg8 units (8 per octave: 8*log2(100) = 53.2)
MIN_NB = 8                                     # fewer strong bins than this -> "FEW"
SHARP_NUM, SHARP_DEN = 5, 4                    # AMB if y0 < 1.25 * y2  (4*y0 < 5*y2)


# ------------------------------------------------------------------ CORDIC
def cordic(re, im):
    """Vectoring CORDIC on int64 arrays. Returns (phase 0..65535, magnitude*K)."""
    x = np.asarray(re, dtype=np.int64).copy()
    y = np.asarray(im, dtype=np.int64).copy()
    z = np.zeros_like(x)
    neg = x < 0
    x[neg], y[neg] = -x[neg], -y[neg]
    z[neg] = 32768
    for i in range(CORDIC_IT):
        dx, dy = y >> i, x >> i                 # arithmetic shift (floor), like >>> in RTL
        pos = y >= 0
        x, y, z = (np.where(pos, x + dx, x - dx),
                   np.where(pos, y - dy, y + dy),
                   np.where(pos, z + ATAN[i], z - ATAN[i]))
    return z & 0xFFFF, x


def lg8(m):
    """8*log2 approximation: 8*e + 3 mantissa bits after the leading one (0 for m <= 0)."""
    out = np.zeros(len(m), dtype=np.int64)
    for i, v in enumerate(np.asarray(m, dtype=np.int64)):
        v = int(v)
        if v > 0:
            e = v.bit_length() - 1
            mant = (v >> (e - 3)) & 7 if e >= 3 else (v << (3 - e)) & 7
            out[i] = 8 * e + mant
    return out


# ------------------------------------------------------------------ the hardware
def hw_dir(re0, im0, re1, im1, int_mode=False, kmax=KMAX, lagx=LAGX, ang=None):
    """re*/im*: 4096 ints (FFT output of the mic2 and mic3 frames).
    Returns dict, or None if either channel is below the loudness gate."""
    ang = ANG if ang is None else ang
    ph0, m0 = cordic(re0[:N // 2], im0[:N // 2])
    ph1, m1 = cordic(re1[:N // 2], im1[:N // 2])
    rng = slice(MIN_BIN, N // 2 - 1)
    if m0[rng].max() < MAG_TH or m1[rng].max() < MAG_TH:
        return None
    f = np.arange(1, N // 2, dtype=np.int64)
    dphi = (ph1[1:] - ph0[1:]) & 0xFFFF
    cos = np.array(COS, dtype=np.int64)
    if int_mode:                               # like the Python: every bin counts
        mask = np.ones(len(f), dtype=bool)
    else:                                      # masked PHAT: bins within 40 dB of the strongest
        ml = np.minimum(lg8(m0[1:]), lg8(m1[1:]))
        mask = ml >= int(ml.max()) - MASK_LG
    nb = int(mask.sum())
    lags = np.arange(-lagx, lagx + 1)
    R = np.empty(len(lags), dtype=np.int64)
    for i, k in enumerate(lags):
        step = (16 * k) & 0xFFFF
        th = (dphi + ((f * step) & 0xFFFF) + 32) & 0xFFFF
        R[i] = int(cos[th >> (16 - COS_BITS)][mask].sum())
    A = np.abs(R)
    # strongest in physical range (first max, lowest lag first) and over all lags
    kin, kw = None, None
    for i, k in enumerate(lags):
        if abs(k) <= kmax and (kin is None or A[i] > A[kin + lagx]):
            kin = k
        if kw is None or A[i] > A[kw + lagx]:
            kw = k
    i0 = kin + lagx
    y0, ym, yp = int(A[i0]), int(A[i0 - 1]), int(A[i0 + 1])
    # best competing peak: another local maximum of |R| inside +-kmax
    y2 = 0
    for k in range(-kmax, kmax + 1):
        i = k + lagx
        if k != kin and A[i] >= A[i - 1] and A[i] >= A[i + 1] and A[i] > y2:
            y2 = int(A[i])
    # strongest |R| outside the physical range
    yo = max(int(A[i]) for i, k in enumerate(lags) if abs(k) > kmax)
    dq8 = 0
    if not int_mode:
        den2 = 2 * (2 * y0 - ym - yp)
        if y0 >= ym and y0 >= yp and den2 > 0:
            q = (abs(yp - ym) * 256) // den2
            dq8 = q if yp > ym else -q
    lag_q8 = kin * 256 + dq8
    lag_q4 = (lag_q8 + 8) >> 4
    a = ang[lag_q4 + 16 * kmax] if abs(lag_q4) <= 16 * kmax else ANG_INVALID
    pk = (1000 * y0) // (COS_AMP * nb) if nb else 0      # PHAT peak height x1000 (0..1000)
    if not int_mode and nb < MIN_NB:
        st = ST_FEW
    elif not int_mode and pk < PK_MIN:
        st = ST_LOW
    elif not int_mode and SHARP_DEN * yo > SHARP_NUM * y0:
        st = ST_OUT
    elif not int_mode and SHARP_DEN * y0 < SHARP_NUM * y2:
        st = ST_AMB
    elif a == ANG_INVALID:
        st = ST_INV
    else:
        st = ST_OK
    return dict(status=st, lag_q8=lag_q8, ang_d10=a, pk=pk, kin=kin, kw=kw, y2=y2, yo=yo, nb=nb, R=R)


# ------------------------------------------------------------------ signal path
def fft_frame(x16):
    """16-bit frame -> Hann (Q15, as window_stage) -> FFT rounded like the unscaled IP."""
    xw = g.window_fixed(np.asarray(x16, dtype=np.int64)).astype(np.float64)
    y = np.fft.fft(xw)
    return np.round(y.real).astype(np.int64), np.round(y.imag).astype(np.int64)


def framer_segment(a16, b16):
    """dual_framer.v: first loudest sample over both mics -> 2400-sample segment start."""
    mag = np.maximum(np.abs(np.asarray(a16)), np.abs(np.asarray(b16)))
    c = int(np.argmax(mag))
    return min(max(c - SEG // 2, 0), N - SEG)


def seg_frame(x16, s, int_mode=False):
    """Segment s..s+2399 kept, rest zero; window_stage multiplies by the coefficient the
    framer sends: 32767 (rectangular, int mode) or HSEG[j] (Hann taper, sub mode)."""
    f = np.zeros(N, dtype=np.int64)
    c = np.full(SEG, 32767, dtype=np.int64) if int_mode else np.array(HSEG, dtype=np.int64)
    f[s:s + SEG] = (np.asarray(x16, dtype=np.int64)[s:s + SEG] * c) >> 15
    return f


def fft_raw(xw):
    y = np.fft.fft(np.asarray(xw, dtype=np.float64))
    return np.round(y.real).astype(np.int64), np.round(y.imag).astype(np.int64)


def dir_ffts(a16, b16, int_mode=False):
    """What gcc_dir sees: FFTs of the two direction frames, plus the segment start."""
    s = framer_segment(a16, b16)
    return fft_raw(seg_frame(a16, s, int_mode)), fft_raw(seg_frame(b16, s, int_mode)), s


def to16(x, gain=1.0):
    return np.clip(np.round(x * gain * 32767), -32768, 32767).astype(np.int64)


def frac_delay(s, delay):
    """Delay s by a fractional number of samples (frequency-domain, circular on a long buffer)."""
    n = len(s)
    S = np.fft.rfft(s)
    fr = np.fft.rfftfreq(n)
    return np.fft.irfft(S * np.exp(-2j * np.pi * fr * delay), n)


# ---- copy of gcc_phat() from real_audio_test._v2.py (float reference) ----
def py_gcc_phat(a, b, max_lag_samples):
    a = a - np.mean(a)
    b = b - np.mean(b)
    if np.std(a) < 1e-8 or np.std(b) < 1e-8:
        return None, None
    nfft = 2 ** int(np.ceil(np.log2(len(a) + len(b) - 1)))
    A = np.fft.rfft(a, n=nfft)
    B = np.fft.rfft(b, n=nfft)
    cross = B * np.conj(A)
    cross_phat = cross / (np.abs(cross) + 1e-12)
    cc = np.fft.irfft(cross_phat, n=nfft)
    half = nfft // 2
    cc = np.concatenate((cc[-half:], cc[:half]))
    lags = np.arange(-half, half)
    valid = np.abs(lags) <= max_lag_samples
    index = np.argmax(np.abs(cc[valid]))
    return int(lags[valid][index]), float(cc[valid][index])


def py_angle(lag, d=MIC_D):
    r = C_SOUND * lag / FS / d
    return float("nan") if abs(r) > 1 else math.degrees(math.asin(r))


def read_wav(p):
    from scipy.io import wavfile
    fs, x = wavfile.read(p)
    x = x.astype(np.float64) / 32768.0 if x.dtype == np.int16 else x.astype(np.float64)
    return fs, (x.mean(axis=1) if x.ndim > 1 else x)


# ------------------------------------------------------------------ tests
def clap_source(rng, wav_dir):
    """Real clap waveforms from the recordings, else a decaying noise burst."""
    srcs = []
    p = os.path.join(wav_dir, "clap_phone1.wav")
    if os.path.exists(p):
        from scipy.signal import find_peaks
        fs, x = read_wav(p)
        hop = 240
        n = len(x) // hop
        e = np.abs(x[:n * hop].reshape(n, hop)).max(1)
        pk, _ = find_peaks(e, height=0.2 * e.max(), distance=160)
        for fr in pk[:6]:
            c = fr * hop + hop // 2
            srcs.append(x[max(0, c - 6000):c + 6000])
    if not srcs:
        t = np.arange(12000) / FS
        for _ in range(3):
            s = rng.standard_normal(12000) * np.exp(-np.maximum(t - 0.125, 0) / 0.004) * (t >= 0.125)
            srcs.append(s)
    return [s / np.max(np.abs(s)) for s in srcs]


def synth_pair(src, angle_deg, pos, rng, snr_db=30, d=MIC_D, tau=None):
    """mic2/mic3 frames (16-bit) with the clap centred at 'pos' in the 4096 frame.
    Convention (as the Python): cross = B*conj(A), A = mic2, B = mic3; positive lag =
    mic3 hears it later = source on the mic2 side; theta = asin(c*tau/d)."""
    if tau is None:
        tau = d * math.sin(math.radians(angle_deg)) / C_SOUND * FS  # samples, mic3 late by tau
    buf = np.zeros(16384)
    c = len(src) // 2
    buf[8192 - c:8192 - c + len(src)] = src            # clap centre at sample 8192
    a = buf
    b = frac_delay(buf, tau)
    noise = 10 ** (-snr_db / 20)
    a = a + noise * rng.standard_normal(len(a)) * 0.05
    b = b + noise * rng.standard_normal(len(b)) * 0.05
    start = 8192 - pos                                 # frame start -> clap at 'pos'
    fa = to16(a[start:start + N], 0.5)
    fb = to16(b[start:start + N], 0.5)
    return fa, fb, tau, a, b, start


def main():
    rng = np.random.default_rng(7)
    root = os.path.join(HERE, "..")
    wav_dir = os.environ.get("GCC_WAV_DIR", os.path.join(root, "..", "3_direction_gcc_phat"))
    for cand in (wav_dir, os.path.join(root, "audio")):
        if os.path.exists(os.path.join(cand, "clap_phone1.wav")):
            wav_dir = cand
            break

    # ---- ROM contents
    os.makedirs(os.path.join(root, "mem"), exist_ok=True)
    with open(os.path.join(root, "mem", "dir_cos.mem"), "w") as fh:
        fh.writelines(f"{v & 0xFFFF:04x}\n" for v in COS)
    with open(os.path.join(root, "mem", "dir_angle.mem"), "w") as fh:
        fh.writelines(f"{v & 0xFFF:03x}\n" for v in ANG)
    with open(os.path.join(root, "mem", "dir_hseg.mem"), "w") as fh:
        fh.writelines(f"{v:04x}\n" for v in HSEG)

    srcs = clap_source(rng, wav_dir)
    print(f"d = {MIC_D*100:.1f} cm, kmax = {KMAX}, {LAGX*2+1} lags, MAG_TH = {MAG_TH}, "
          f"sources: {len(srcs)} {'real claps' if os.path.exists(os.path.join(wav_dir,'clap_phone1.wav')) else 'synthetic bursts'}")

    vec_dir = os.path.join(root, "vectors")
    for old in os.listdir(vec_dir):
        if old.startswith("dir_") and old.endswith("_fft.txt"):
            os.remove(os.path.join(vec_dir, old))
    tests = []

    def both_modes(name, fa, fb):
        """Run int and sub mode (different windows), save both FFT files, record tests."""
        res = {}
        for im in (1, 0):
            X0, X1, _ = dir_ffts(fa, fb, int_mode=bool(im))
            nm = f"{name}_{'i' if im else 's'}"
            save_case(vec_dir, nm, X0, X1)
            r = hw_dir(*X0, *X1, int_mode=bool(im))
            tests.append((nm, im, r))
            res[im] = r
        return res[1], res[0]

    # ---- 1. claps at known angles: hardware model vs Python gcc_phat
    err_sub, err_int, err_py, n_same_int, n_cmp = [], [], [], 0, 0
    print("\nangle  pos | true lag | Python lag | hw int lag | hw sub lag  status | angle err: py  int  sub")
    case = 0
    for ang in list(range(-60, 61, 10)) + [-90, -80, 80, 90]:
        for pos in (2048, 1200, 3100):
            src = srcs[case % len(srcs)]
            fa, fb, tau, a, b, start = synth_pair(src, ang, pos, rng)
            name = f"syn_a{ang:+d}_p{pos}".replace("+", "p").replace("-", "m")
            ri, rs = both_modes(name, fa, fb)
            cpos = start + pos                       # Python: +-25 ms around the clap
            plag, _ = py_gcc_phat(a[cpos - 1200:cpos + 1200], b[cpos - 1200:cpos + 1200], KMAX)
            n_cmp += 1
            if ri and ri["lag_q8"] // 256 == plag:
                n_same_int += 1
            elif ri:
                print(f"   int-lag differs: angle {ang} pos {pos}: Python {plag}, hw {ri['lag_q8'] // 256}")
            ta = float(ang)
            e_py = py_angle(plag) - ta
            e_i = (ri["ang_d10"] / 10 - ta) if ri and ri["status"] == ST_OK else float("nan")
            e_s = (rs["ang_d10"] / 10 - ta) if rs and rs["status"] == ST_OK else float("nan")
            if abs(ang) <= 60:
                err_py.append(e_py); err_int.append(e_i); err_sub.append(e_s)
            if pos == 2048:
                print(f"{ang:+4d} {pos:5d} | {tau:+8.3f} | {plag:+10d} | {ri['lag_q8']/256:+10.2f} | "
                      f"{rs['lag_q8']/256:+10.3f} {ST_NAME[rs['status']]:>5} | "
                      f"{e_py:+6.1f} {e_i:+5.1f} {e_s:+5.1f}")
            case += 1

    def stats(e):
        e = np.array([v for v in e if np.isfinite(v)])
        if len(e) == 0:
            return "no OK results"
        return f"mean |err| {np.mean(np.abs(e)):.2f} deg, max {np.max(np.abs(e)):.2f} deg, n={len(e)}"
    print("\nclap angle error over the paper's +-60 deg range (3 clap positions in the frame):")
    print(f"Python gcc_phat (int lag): {stats(err_py)}")
    print(f"hw model, int mode       : {stats(err_int)}")
    print(f"hw model, sub mode       : {stats(err_sub)}")
    print(f"integer lag hw == Python: {n_same_int}/{n_cmp}")

    # ---- 1a. notes and tones at known angles (the reason for masked PHAT)
    t = np.arange(16384) / FS
    print("\nnotes / tones, -60..60 deg:   Python err | int err | sub err (OK only)  sub status")
    sounds = [("sine220", 220, [1]), ("sine880", 880, [1]), ("sine2500", 2500, [1]),
              ("note110", 110, [1, .8, .6, .5, .4, .3, .25, .2]),
              ("note440", 440, [1, .5, .3, .2])]
    for label, f0, harm in sounds:
        ep, ei, es, sts = [], [], [], []
        for ang in (-60, -30, 0, 20, 45):
            ph = rng.uniform(0, 2 * np.pi)
            x = sum(a_ * np.sin(2 * np.pi * f0 * (h + 1) * t + ph * (h + 1)) for h, a_ in enumerate(harm)) / sum(harm)
            tau = MIC_D * math.sin(math.radians(ang)) / C_SOUND * FS
            y = frac_delay(x, tau)
            x = x + 0.003 * rng.standard_normal(len(x)); y = y + 0.003 * rng.standard_normal(len(y))
            fa, fb = to16(x[6000:6000 + N], 0.5), to16(y[6000:6000 + N], 0.5)
            name = f"{label}_a{ang:+d}".replace("+", "p").replace("-", "m")
            ri, rs = both_modes(name, fa, fb)
            s0 = framer_segment(fa, fb)
            plag, _ = py_gcc_phat(fa[s0:s0 + SEG].astype(float), fb[s0:s0 + SEG].astype(float), KMAX)
            ep.append(abs(py_angle(plag) - ang))
            if ri["status"] == ST_OK: ei.append(abs(ri["ang_d10"] / 10 - ang))
            if rs["status"] == ST_OK: es.append(abs(rs["ang_d10"] / 10 - ang))
            sts.append(ST_NAME[rs["status"]])
        f = lambda e: f"{np.mean(e):6.1f}" if e else "    --"  # noqa: E731
        print(f"  {label:9s}                {f(ep)} | {f(ei)} | {f(es)}              {' '.join(sts)}")

    # ---- 1b. delays the 8 cm geometry cannot produce: exercise INV and OUT
    print("\nimpossible delays (status paths):")
    for tau in (12.0, -11.6, 40.0, -70.0):
        fa, fb, _, a, b, start = synth_pair(srcs[0], 0, 2048, rng, tau=tau)
        name = f"tau_{tau:+.1f}".replace("+", "p").replace("-", "m").replace(".", "_")
        ri, rs = both_modes(name, fa, fb)
        for im, r in ((1, ri), (0, rs)):
            print(f"  tau {tau:+6.1f}  {'int' if im else 'sub'}: lag {r['lag_q8']/256:+7.2f} "
                  f"kw {r['kw']:+4d}  status {ST_NAME[r['status']]}")

    # ---- 1c. two competing in-range paths (mic3 hears the clap at +3 and -6): AMB
    for w2 in (1.0, 0.8):
        buf = np.zeros(16384)
        src = srcs[1 % len(srcs)]
        c = len(src) // 2
        buf[8192 - c:8192 - c + len(src)] = src
        b = 0.6 * frac_delay(buf, 3.0) + 0.6 * w2 * frac_delay(buf, -6.0)
        fa, fb = to16(buf[6144:6144 + N], 0.5), to16(b[6144:6144 + N], 0.5)
        ri, rs = both_modes(f"twopath_{int(w2 * 10)}", fa, fb)
        for im, r in ((1, ri), (0, rs)):
            print(f"  two paths (+3, -6 x{w2}) {'int' if im else 'sub'}: lag {r['lag_q8']/256:+7.2f} "
                  f"status {ST_NAME[r['status']]}")

    # ---- 1d. a stronger path outside the physical range (+40) than inside (+3): OUT
    buf = np.zeros(16384)
    src = srcs[2 % len(srcs)]
    c = len(src) // 2
    buf[8192 - c:8192 - c + len(src)] = src
    b = 0.45 * frac_delay(buf, 3.0) + 0.9 * frac_delay(buf, 40.0)
    ri, rs = both_modes("outpath", to16(buf[6144:6144 + N], 0.5), to16(b[6144:6144 + N], 0.5))
    print(f"  in-range +3 weaker than +40: sub lag {rs['lag_q8']/256:+.2f} pk {rs['pk']} "
          f"status {ST_NAME[rs['status']]}")

    # ---- 1e. only 5 loud bins (crafted FFT input, as gcc_dir sees it): FEW
    X0r, X0i = np.zeros(N, dtype=np.int64), np.zeros(N, dtype=np.int64)
    X1r, X1i = np.zeros(N, dtype=np.int64), np.zeros(N, dtype=np.int64)
    for fb_ in range(300, 305):
        ph0 = rng.uniform(0, 2 * np.pi)
        ph1 = ph0 - 2 * np.pi * fb_ * 3.0 / N            # mic3 three samples later
        X0r[fb_], X0i[fb_] = int(4e7 * np.cos(ph0)), int(4e7 * np.sin(ph0))
        X1r[fb_], X1i[fb_] = int(4e7 * np.cos(ph1)), int(4e7 * np.sin(ph1))
    save_case(vec_dir, "fewbins_s", (X0r, X0i), (X1r, X1i))
    r = hw_dir(X0r, X0i, X1r, X1i)
    tests.append(("fewbins_s", 0, r))
    print(f"  5 loud bins only: sub lag {r['lag_q8']/256:+.2f} bins {r['nb']} status {ST_NAME[r['status']]}")

    # ---- 2. the two-phone recordings, through the Python's own alignment / clap detection
    rec = recordings_check(wav_dir, rng, vec_dir, tests)

    # ---- 3. edge cases
    z = np.zeros(N, dtype=np.int64)
    X, _, _ = dir_ffts(z, z)
    save_case(vec_dir, "silence_s", X, X)
    tests.append(("silence_s", 0, hw_dir(*X, *X)))
    print("\nuncorrelated noise (sub mode):", end=" ")
    for n in range(6):
        noise0, noise1 = to16(0.3 * rng.standard_normal(N)), to16(0.3 * rng.standard_normal(N))
        ri, rs = both_modes(f"uncorrelated{n}", noise0, noise1)
        print(ST_NAME[rs["status"]], end=" ")
    print()

    with open(os.path.join(vec_dir, "dir_tests.txt"), "w") as fh:
        fh.write(f"{len(tests)}\n")
        for name, im, r in tests:
            if r is None:
                fh.write(f"{name} {im} 0 0 0 0 0\n")
            else:
                fh.write(f"{name} {im} 1 {r['status']} {r['lag_q8']} {r['ang_d10']} {r['pk']}\n")
    cnt = {}
    for _, im, r in tests:
        if r is not None:
            k = f"{'int' if im else 'sub'} {ST_NAME[r['status']]}"
            cnt[k] = cnt.get(k, 0) + 1
    print(f"\nwrote {len(tests)} RTL tests to vectors/dir_tests.txt  {cnt}")
    return rec


def save_case(vec_dir, name, X0, X1):
    with open(os.path.join(vec_dir, f"dir_{name}_fft.txt"), "w") as fh:
        for ch in (X0, X1):
            for re, im in zip(ch[0], ch[1]):
                fh.write(f"{int(re) & 0x1FFFFFFF:08x} {int(im) & 0x1FFFFFFF:08x}\n")


def recordings_check(wav_dir, rng, vec_dir, tests):
    p1, p2 = os.path.join(wav_dir, "clap_phone1.wav"), os.path.join(wav_dir, "clap_phone2.wav")
    if not (os.path.exists(p1) and os.path.exists(p2)):
        print("\n(recordings not found, skipped; set GCC_WAV_DIR)")
        return None
    from scipy.signal import correlate, correlation_lags, find_peaks
    fs, x = read_wav(p1)
    _, y = read_wav(p2)
    hop = int(0.005 * fs)

    def env(s):
        n = len(s) // hop
        return np.sqrt(np.mean(s[:n * hop].reshape(n, hop) ** 2, axis=1))
    ex, ey = env(x), env(y)
    ex = (ex - ex.mean()) / (ex.std() + 1e-12)
    ey = (ey - ey.mean()) / (ey.std() + 1e-12)
    cc = correlate(ey, ex, "full", "fft")
    off = int(correlation_lags(len(ey), len(ex), "full")[np.argmax(cc)] * hop)
    xs, ys = (0, off) if off >= 0 else (-off, 0)
    L = min(len(x) - xs, len(y) - ys)
    xa, ya = x[xs:xs + L], y[ys:ys + L]
    n = L // hop
    e = np.maximum(np.abs(xa[:n * hop].reshape(n, hop)).max(1), np.abs(ya[:n * hop].reshape(n, hop)).max(1))
    e = np.convolve(e, np.ones(3) / 3, "same")
    pk, _ = find_peaks(e, height=0.2 * e.max(), distance=int(0.8 * fs / hop), prominence=0.1 * e.max())
    d_ph = 0.055
    kmax_ph = math.ceil(d_ph * FS / C_SOUND)
    ang_ph = angle_table(d_ph, kmax_ph)
    print(f"\nTwo-phone recordings (d = 5.5 cm, kmax = {kmax_ph}): Python lag vs hardware model "
          f"(framer picks the segment), clap at frame centre / at 1/4 frame")
    print("clap | Python lag | hw int (centre) | hw sub (centre) status | hw int (1/4)")
    same = 0
    for i, fr in enumerate(pk, 1):
        ctr = int(fr * hop + hop // 2)
        a = xa[max(0, ctr - 1200):ctr + 1200]
        b = ya[max(0, ctr - 1200):ctr + 1200]
        plag, _ = py_gcc_phat(a, b, kmax_ph)
        res = []
        for pos, im in ((2048, True), (2048, False), (1024, True)):
            s = ctr - pos
            if s < 0 or s + N > L:
                res.append(None)
                continue
            X0, X1, _ = dir_ffts(to16(xa[s:s + N], 0.9), to16(ya[s:s + N], 0.9), int_mode=im)
            res.append(hw_dir(*X0, *X1, int_mode=im, kmax=kmax_ph, ang=ang_ph))
        ri, rs, rq = res
        if ri and ri["lag_q8"] // 256 == plag:
            same += 1
        fmt = lambda r, frac=False: "  quiet" if r is None else (  # noqa: E731
            f"{r['lag_q8']/256:+7.2f} {ST_NAME[r['status']]:>3}" if frac else f"{r['lag_q8']//256:+4d}")
        print(f"{i:4d} | {plag:+10d} | {fmt(ri):>15} | {fmt(rs, True):>22} | {fmt(rq):>12}")
    print(f"integer lag, clap centred: hw == Python in {same}/{len(pk)} claps")
    return same, len(pk)


if __name__ == "__main__":
    main()
