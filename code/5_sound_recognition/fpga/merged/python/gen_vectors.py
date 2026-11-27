"""
Generate test vectors + window ROM for the Verilog testbench, using the
golden model in fft_golden.py (same folder).

Writes into ../vectors and ../mem:
  vectors/vec_<case>_mic_in.txt        16-bit mic samples (decimal, 1/line)
  vectors/vec_<case>_windowed.txt      expected window-stage output (decimal)
  vectors/vec_<case>_fft_expected.txt  expected unscaled FFT "re im" (all N bins)
  vectors/golden_summary.txt           golden freq/note/cents per case
  mem/hann_q15.mem                     Q15 Hann window, hex, for $readmemh

Usage:  python gen_vectors.py
"""
import os
import sys
import types

import numpy as np

# fft_golden imports sounddevice at module level. Vector generation never
# touches the mic, so stub it if it is not installed.
try:
    import sounddevice  # noqa: F401
except (ImportError, OSError):
    sys.modules["sounddevice"] = types.ModuleType("sounddevice")

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fft_golden as g  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
VEC_DIR = os.path.join(HERE, "..", "vectors")
MEM_DIR = os.path.join(HERE, "..", "mem")

# Test cases. Amplitudes kept below 1.0 so quantize() never clips.
CASES = {
    "a440": 0.8 * np.sin(2 * np.pi * 440 * g.t),
    "e2":   0.8 * np.sin(2 * np.pi * 82.41 * g.t),
    # three on-bin tones (bins 38, 22, 65), scaled by 0.5 so the sum stays < 1
    "mix3": 0.5 * g.x,
}


def write_window_rom():
    wq = np.round(g.WINDOW * 32767).astype(np.int64)
    with open(os.path.join(MEM_DIR, "hann_q15.mem"), "w") as f:
        for v in wq:
            f.write(f"{int(v) & 0xFFFF:04x}\n")


def main():
    os.makedirs(VEC_DIR, exist_ok=True)
    os.makedirs(MEM_DIR, exist_ok=True)
    write_window_rom()

    lines = []
    for name, sig in CASES.items():
        prefix = os.path.join(VEC_DIR, f"vec_{name}")
        g.export_vectors(sig, prefix)

        # Golden result in float (what the Python detector reports) ...
        rf = g.process_frame(sig)
        # ... and from the fixed-point path the hardware actually computes.
        xw = g.window_fixed(g.quantize(sig)).astype(np.float64)
        rq = g.max_freq(g.fft(xw) / 32767.0)
        for tag, r in (("float", rf), ("fixed", rq)):
            if r is None:
                lines.append(f"{name:5s} {tag}: None")
            else:
                f, n, c = r
                lines.append(f"{name:5s} {tag}: {f:9.3f} Hz  {g.note_name(n):>4}  {c:+6.2f} cents")
        print(lines[-2]); print(lines[-1])

    with open(os.path.join(VEC_DIR, "golden_summary.txt"), "w") as f:
        f.write("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
