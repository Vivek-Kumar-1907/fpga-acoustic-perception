"""
Plot the Vivado FFT-IP spectrum against the golden model for the e2 and a440 cases.
Reads vectors/hw_<case>_fft.txt (testbench dump) and vectors/vec_<case>_fft_expected.txt.

Usage:  python plot_hw_spectrum.py path/to/vectors
"""
import sys, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

V = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "2_verilog_fft_sim", "vectors")
N, fs = 4096, 48000
load = lambda p: (lambda a: a[:, 0] + 1j * a[:, 1])(np.loadtxt(p))
db = lambda z: 20 * np.log10(np.abs(z) + 1e-3)

fig, axs = plt.subplots(1, 2, figsize=(3.4, 1.75), sharey=True)
for ax, c in zip(axs, ("e2", "a440")):
    hw = load(os.path.join(V, f"hw_{c}_fft.txt")); ex = load(os.path.join(V, f"vec_{c}_fft_expected.txt"))
    k = np.arange(0, 96); f = k * fs / N
    ax.plot(f, db(ex[k]), "-", lw=1.6, color="#9ecae1", label="golden")
    ax.plot(f, db(hw[k]), ":", lw=0.9, color="#08519c", label="Vivado IP")
    ax.plot(f, db(hw[k] - ex[k]), "-", lw=0.6, color="#d62728", label="|error|")
    ax.set_title(c, fontsize=7, pad=2); ax.set_xlabel("Frequency (Hz)", fontsize=6.5)
    ax.tick_params(labelsize=5.5); ax.grid(True, lw=0.3, alpha=0.5); ax.set_xlim(0, f[-1])
axs[0].set_ylabel("Magnitude (dB)", fontsize=6.5)
axs[1].legend(fontsize=5, frameon=False, loc="upper right")
fig.tight_layout(pad=0.3, w_pad=0.4)
fig.savefig("hw_spectrum.pdf"); print("saved hw_spectrum.pdf")
