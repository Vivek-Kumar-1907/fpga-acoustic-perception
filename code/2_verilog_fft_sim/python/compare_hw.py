"""
Run the golden detector (max_freq: octave guard + parabolic interpolation +
note mapping) on the spectrum the Verilog simulation produced, and compare it
with the golden float/fixed results.

Reads  ../vectors/hw_<case>_fft.txt          (written by the testbench)
       ../vectors/vec_<case>_fft_expected.txt

Usage:  python compare_hw.py            (all cases found)
        python compare_hw.py a440 e2
"""
import glob
import os
import sys
import types

import numpy as np

try:
    import sounddevice  # noqa: F401
except (ImportError, OSError):
    sys.modules["sounddevice"] = types.ModuleType("sounddevice")

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fft_golden as g  # noqa: E402

VEC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "vectors")
SCALE = 32767.0   # integer FFT -> float-domain FFT (so silence_thresh means the same thing)


def load(path):
    a = np.loadtxt(path)
    return a[:, 0] + 1j * a[:, 1]


def fmt(r):
    if r is None:
        return "None (silence)"
    f, n, c = r
    return f"{f:9.3f} Hz  {g.note_name(n):>4}  {c:+6.2f} cents"


def main(cases):
    if not cases:
        cases = sorted(os.path.basename(p)[3:-8] for p in glob.glob(os.path.join(VEC, "hw_*_fft.txt")))
    for name in cases:
        hw_path = os.path.join(VEC, f"hw_{name}_fft.txt")
        if not os.path.exists(hw_path):
            print(f"{name}: no {hw_path} (run the simulation first)")
            continue
        hw = load(hw_path)
        exp_path = os.path.join(VEC, f"vec_{name}_fft_expected.txt")
        exp = load(exp_path) if os.path.exists(exp_path) else np.zeros_like(hw)

        err = hw - exp
        sig, noise = np.sum(np.abs(exp) ** 2), np.sum(np.abs(err) ** 2)
        sqnr = np.inf if noise == 0 else 10 * np.log10(sig / noise) if sig > 0 else -np.inf

        r_exp = g.max_freq(exp / SCALE)
        r_hw = g.max_freq(hw / SCALE)

        print(f"--- {name} ---")
        print(f"  spectrum : max|err| = {np.max(np.abs(err)):.1f}   SQNR = {sqnr:.1f} dB")
        print(f"  golden   : {fmt(r_exp)}")
        print(f"  hardware : {fmt(r_hw)}")
        if r_exp and r_hw:
            print(f"  diff     : {r_hw[0] - r_exp[0]:+.4f} Hz, {r_hw[2] - r_exp[2]:+.3f} cents, "
                  f"note {'same' if r_hw[1] == r_exp[1] else 'DIFFERENT'}")


if __name__ == "__main__":
    main(sys.argv[1:])
