"""
Peak-quality check for the GCC-PHAT clap experiment (real_audio_test._v2.py).

Repeats the same pipeline (RMS-envelope coarse alignment, clap detection,
+-25 ms windows, GCC-PHAT) and, for every clap, reports:
  * the lag chosen inside the physical range |k| <= ceil(d*fs/c)   (as in the script)
  * the PHAT peak height there and the second-highest value in that range
  * the lag of the strongest peak over +-300 samples (no physical restriction)
A clap whose strongest peak lies outside the physical range is flagged:
its in-range lag is then the best of a set of weak values, not a real delay.

Usage:  python gcc_peak_check.py [clap_phone1.wav clap_phone2.wav [spacing_m]]
        (defaults to the recordings in ../3_direction_gcc_phat)
"""
import sys
import numpy as np
import soundfile as sf
from scipy.signal import correlate, correlation_lags, find_peaks

import os
_here = os.path.dirname(os.path.abspath(__file__))
_d = os.path.join(_here, "..", "3_direction_gcc_phat")
f1 = sys.argv[1] if len(sys.argv) > 2 else os.path.join(_d, "clap_phone1.wav")
f2 = sys.argv[2] if len(sys.argv) > 2 else os.path.join(_d, "clap_phone2.wav")
d = float(sys.argv[3]) if len(sys.argv) > 3 else 0.055
c = 343.0
x, fs = sf.read(f1); y, fs2 = sf.read(f2)
x = x.mean(1) if x.ndim > 1 else x
y = y.mean(1) if y.ndim > 1 else y
assert fs == fs2
hop = int(0.005 * fs)

def env(s):
    n = len(s) // hop
    return np.sqrt(np.mean(s[:n * hop].reshape(n, hop) ** 2, axis=1))

ex, ey = env(x), env(y)
ex = (ex - ex.mean()) / (ex.std() + 1e-12); ey = (ey - ey.mean()) / (ey.std() + 1e-12)
cc = correlate(ey, ex, "full", "fft"); lg = correlation_lags(len(ey), len(ex), "full")
off = int(lg[np.argmax(cc)] * hop)
xs, ys = (0, off) if off >= 0 else (-off, 0)
L = min(len(x) - xs, len(y) - ys)
xa, ya = x[xs:xs + L], y[ys:ys + L]
n = L // hop
e = np.maximum(np.abs(xa[:n * hop].reshape(n, hop)).max(1), np.abs(ya[:n * hop].reshape(n, hop)).max(1))
e = np.convolve(e, np.ones(3) / 3, "same")
pk, _ = find_peaks(e, height=0.2 * e.max(), distance=int(0.8 * fs / hop), prominence=0.1 * e.max())

kmax = int(np.ceil(d / c * fs)); hw = int(0.025 * fs)
print(f"coarse offset {off/fs:+.4f} s, {len(pk)} claps, physical range |k| <= {kmax}")
print("clap  t(s)   lag_in  peak_in  2nd_in | lag_300  peak_300  flag")
rows = []
for i, fr in enumerate(pk, 1):
    ctr = int(fr * hop + hop // 2)
    a = xa[max(0, ctr - hw):min(L, ctr + hw)]; b = ya[max(0, ctr - hw):min(L, ctr + hw)]
    a = a - a.mean(); b = b - b.mean()
    nf = 2 ** int(np.ceil(np.log2(len(a) + len(b) - 1)))
    A = np.fft.rfft(a, nf); B = np.fft.rfft(b, nf)
    G = B * np.conj(A); r = np.fft.irfft(G / (np.abs(G) + 1e-12), nf)
    h = nf // 2; r = np.concatenate((r[-h:], r[:h])); lags = np.arange(-h, h)
    vin = np.abs(lags) <= kmax; w = np.abs(lags) <= 300
    ri = np.abs(r[vin]); j = np.argmax(ri); srt = np.sort(ri)[::-1]
    rw = np.abs(r[w]); jw = np.argmax(rw)
    flag = "OUTSIDE" if abs(lags[w][jw]) > kmax else "ok"
    rows.append((i, lags[vin][j], ri[j], flag == "ok"))
    print(f"{i:4d} {ctr/fs:6.3f} {lags[vin][j]:7d} {ri[j]:8.3f} {srt[1]:7.3f} | "
          f"{lags[w][jw]:7d} {rw[jw]:9.3f}  {flag}")

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    rows = np.array(rows, dtype=float)
    fig, ax = plt.subplots(figsize=(3.4, 1.8))
    ok = rows[:, 3] == 1
    ax.axhspan(-kmax, kmax, color="#1f77b4", alpha=0.07, lw=0)
    ax.axhline(0, lw=0.6, color="k", ls="--")
    ax.plot(rows[ok, 0], rows[ok, 1], "o", ms=4, color="#1f77b4", label="strongest peak in range")
    ax.plot(rows[~ok, 0], rows[~ok, 1], "o", ms=4, mfc="white", color="#d62728",
            label="strongest peak outside range")
    ax.set_ylim(-kmax - 0.5, kmax + 0.5); ax.set_yticks(range(-kmax, kmax + 1, 2))
    ax.set_xlabel("Clap number", fontsize=7); ax.set_ylabel("Lag (samples)", fontsize=7)
    ax.tick_params(labelsize=6); ax.grid(True, lw=0.3, alpha=0.5)
    ax.legend(fontsize=5.5, frameon=False, loc="lower right")
    fig.tight_layout(pad=0.3); fig.savefig("gcc_lags.pdf"); print("saved gcc_lags.pdf")
except ImportError:
    pass
