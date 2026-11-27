"""
Dataset checks and template plot for the sound-recognition code (../5_sound_recognition).

1. Lists byte-identical WAV files between the test_*.wav files, the training
   folders and the GCC-PHAT recordings (train/test leakage check).
2. Plots the mean band power of each class over its training windows
   (16 log-spaced bands, 20 Hz - 20 kHz), i.e. the spectral part of the
   class templates before z-scoring.

Usage:  python sound_dataset_checks.py
"""
import glob, hashlib, os, sys, warnings
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SR = os.path.join(HERE, "..", "5_sound_recognition")
sys.path.insert(0, os.path.abspath(SR))
warnings.filterwarnings("ignore")
import feature_vector as fv  # noqa: E402
import wav_pipeline as wp    # noqa: E402

files = (glob.glob(os.path.join(SR, "test_*.wav")) + glob.glob(os.path.join(SR, "data", "*", "*.wav"))
         + glob.glob(os.path.join(HERE, "..", "3_direction_gcc_phat", "*.wav")))
by_hash = {}
for f in files:
    with open(f, "rb") as fh:
        by_hash.setdefault(hashlib.md5(fh.read()).hexdigest(), []).append(os.path.relpath(f, os.path.join(HERE, "..")))
print("Byte-identical WAV files:")
for group in by_hash.values():
    if len(group) > 1:
        print("  " + "  ==  ".join(sorted(group)))

data = wp.build_dataset(os.path.join(SR, "data"), log_compress=False)
edges = np.geomspace(fv.F_MIN, fv.F_MAX, fv.N_BANDS + 1)
centres = np.sqrt(edges[:-1] * edges[1:])

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
fig, ax = plt.subplots(figsize=(3.4, 1.9))
style = {"clap": ("o", "#1f77b4"), "tap_water": ("s", "#2ca02c"), "glass_break": ("^", "#d62728")}
for c in fv.TARGET_CLASSES:
    if c not in data:
        continue
    z = np.stack(wp.flat(data[c]))[:, :16]
    m, col = style[c]
    ax.plot(centres, 10 * np.log10(z.mean(axis=0) + 1e-20), m + "-", ms=3, lw=0.8, color=col,
            label=f"{c} ({len(z)} win.)")
ax.set_xscale("log")
ax.set_xlabel("Band centre frequency (Hz)", fontsize=7)
ax.set_ylabel("Mean band power (dB)", fontsize=7)
ax.tick_params(labelsize=6); ax.grid(True, which="both", lw=0.3, alpha=0.5)
ax.legend(fontsize=5.5, frameon=False)
fig.tight_layout(pad=0.3)
fig.savefig("class_templates.pdf"); print("saved class_templates.pdf")
