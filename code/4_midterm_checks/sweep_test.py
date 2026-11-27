"""
Synthetic note sweep for the golden model (fft_golden.py).

Plays every equal-tempered note from E2 (MIDI 40) to C6 (MIDI 84), each detuned
by -30, 0 and +30 cents, through process_frame() and checks:
  * the note name reported is the intended note
  * |cents error| = |1200*log2(f_est / f_true)|
Sine amplitude 0.5, phase 0.3 rad, one 4096-sample frame at 48 kHz.

Usage:  python sweep_test.py [path/to/folder/with/fft_golden.py]
"""
import os, sys, types
import numpy as np

try:
    import sounddevice  # noqa: F401
except (ImportError, OSError):
    sys.modules["sounddevice"] = types.ModuleType("sounddevice")

gdir = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "..", "2_verilog_fft_sim", "python")
sys.path.insert(0, os.path.abspath(gdir))
import fft_golden as g  # noqa: E402

DETUNES = (-30, 0, 30)
rows = []
for m in range(40, 85):
    f0 = 440.0 * 2 ** ((m - 69) / 12)
    for d in DETUNES:
        f = f0 * 2 ** (d / 1200)
        r = g.process_frame(0.5 * np.sin(2 * np.pi * f * g.t + 0.3))
        if r is None:
            rows.append((m, d, f, np.nan, -1, np.nan)); continue
        fe, n, c = r
        rows.append((m, d, f, fe, n, 1200 * np.log2(fe / f)))

rows = np.array(rows, dtype=float)
wrong = int(np.sum(rows[:, 4] != rows[:, 0]))
err = np.abs(rows[:, 5])
print(f"tones: {len(rows)}  wrong note: {wrong}")
print(f"|cents error|: max {np.nanmax(err):.2f}, mean {np.nanmean(err):.2f}")
np.savetxt("sweep_results.csv", rows, delimiter=",", fmt="%.4f",
           header="midi_true,detune_cents,f_true_hz,f_est_hz,midi_est,cents_error")

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(3.4, 1.9))
    for d, mk, col in zip(DETUNES, ("v", "o", "^"), ("#1f77b4", "#555555", "#d62728")):
        s = rows[rows[:, 1] == d]
        ax.plot(s[:, 2], s[:, 5], mk, ms=2.6, color=col, label=f"{d:+d} cents" if d else "0 cents")
    ax.set_xscale("log")
    ax.axhline(0, lw=0.6, color="k")
    ax.set_xlabel("True frequency (Hz)", fontsize=7)
    ax.set_ylabel("Error (cents)", fontsize=7)
    ax.tick_params(labelsize=6)
    ax.grid(True, which="both", lw=0.3, alpha=0.5)
    ax.legend(fontsize=5.5, frameon=False, ncol=3, loc="upper right")
    fig.tight_layout(pad=0.3)
    fig.savefig("sweep_error.pdf")
    print("saved sweep_error.pdf")
except ImportError:
    pass
