
import numpy as np
import soundfile as sf
import matplotlib.pyplot as plt
from pathlib import Path
from scipy.signal import correlate, correlation_lags, find_peaks

# ==================================================
# 1. PROJECT PARAMETERS
# ==================================================
FS_EXPECTED = 48000
SPEED_OF_SOUND = 343.0  # m/s

# Your current phone-microphone spacing: approximately 5.5 cm.
# For the project's Pmod MIC3 setup, change this to 0.15 m.
MIC_SPACING = 0.055

PHONE1_FILE = "clap_phone1.wav"
PHONE2_FILE = "clap_phone2.wav"

# Save generated plots in the images folder beside this script
OUTPUT_DIR = Path(__file__).resolve().parent / "images"
OUTPUT_DIR.mkdir(exist_ok=True)

# ==================================================
# 2. LOAD AUDIO
# ==================================================
x, fs1 = sf.read(PHONE1_FILE)
y, fs2 = sf.read(PHONE2_FILE)

if x.ndim > 1:
    x = x.mean(axis=1)
if y.ndim > 1:
    y = y.mean(axis=1)

if fs1 != fs2:
    raise ValueError("Both recordings must have the same sample rate.")

fs = fs1

if fs != FS_EXPECTED:
    print(f"Warning: expected {FS_EXPECTED} Hz, got {fs} Hz.")

print(f"Sample rate: {fs} Hz")
print(f"Phone 1 duration: {len(x)/fs:.3f} s")
print(f"Phone 2 duration: {len(y)/fs:.3f} s")
print(f"Microphone spacing used: {MIC_SPACING*100:.1f} cm")

# ==================================================
# 3. ESTIMATE COARSE RECORDING OFFSET
#    Using short-time RMS envelopes
# ==================================================
hop = int(0.005 * fs)  # 5 ms

def rms_envelope(signal, hop):
    n = len(signal) // hop
    frames = signal[:n * hop].reshape(n, hop)
    return np.sqrt(np.mean(frames**2, axis=1))

ex = rms_envelope(x, hop)
ey = rms_envelope(y, hop)

ex = (ex - np.mean(ex)) / (np.std(ex) + 1e-12)
ey = (ey - np.mean(ey)) / (np.std(ey) + 1e-12)

env_corr = correlate(ey, ex, mode="full", method="fft")
env_lags = correlation_lags(len(ey), len(ex), mode="full")

coarse_lag = env_lags[np.argmax(env_corr)]
offset = int(coarse_lag * hop)

print(f"\nEstimated coarse recording offset: {offset/fs:.4f} s")

# Align the approximate recording starts
if offset >= 0:
    x_start = 0
    y_start = offset
else:
    x_start = -offset
    y_start = 0

length = min(len(x) - x_start, len(y) - y_start)

if length <= 0:
    raise ValueError("No overlapping audio found.")

xa = x[x_start:x_start + length].copy()
ya = y[y_start:y_start + length].copy()

print(f"Overlapping duration: {length/fs:.3f} s")

# ==================================================
# 4. DETECT CLAP EVENTS
# ==================================================
detect_hop = int(0.005 * fs)
n_frames = length // detect_hop

xf = xa[:n_frames * detect_hop].reshape(n_frames, detect_hop)
yf = ya[:n_frames * detect_hop].reshape(n_frames, detect_hop)

envelope = np.maximum(
    np.max(np.abs(xf), axis=1),
    np.max(np.abs(yf), axis=1)
)

# Smooth slightly to reduce multiple detections per clap
envelope = np.convolve(
    envelope, np.ones(3) / 3, mode="same"
)

threshold = 0.20 * np.max(envelope)
min_distance = int(0.8 * fs / detect_hop)

clap_frames, _ = find_peaks(
    envelope,
    height=threshold,
    distance=min_distance,
    prominence=0.10 * np.max(envelope)
)

print(f"Detected clap events: {len(clap_frames)}")

# ==================================================
# 5. GCC-PHAT DELAY ESTIMATION
# ==================================================
def gcc_phat(a, b, fs, max_lag_samples):
    a = a - np.mean(a)
    b = b - np.mean(b)

    if np.std(a) < 1e-8 or np.std(b) < 1e-8:
        return None, None

    nfft = 2 ** int(
        np.ceil(np.log2(len(a) + len(b) - 1))
    )

    A = np.fft.rfft(a, n=nfft)
    B = np.fft.rfft(b, n=nfft)

    # Cross-spectrum and PHAT weighting
    cross = B * np.conj(A)
    cross_phat = cross / (np.abs(cross) + 1e-12)

    cc = np.fft.irfft(cross_phat, n=nfft)

    # Convert circular correlation to signed lags
    half = nfft // 2
    cc = np.concatenate((cc[-half:], cc[:half]))
    lags = np.arange(-half, half)

    valid = np.abs(lags) <= max_lag_samples
    cc_valid = cc[valid]
    lags_valid = lags[valid]

    # Absolute peak permits polarity-inverted signals,
    # but the selected peak must be checked for reliability.
    index = np.argmax(np.abs(cc_valid))

    return int(lags_valid[index]), float(cc_valid[index])

# Physical maximum delay plus a small allowance.
# The allowance is for diagnostics, not extra physical range.
physical_max_delay = MIC_SPACING / SPEED_OF_SOUND
max_lag_samples = int(np.ceil(physical_max_delay * fs))

# Analyze 25 ms before and after each detected clap
half_window = int(0.025 * fs)

results = []

print("\nClap | Time(s) | Lag(samples) | Delay(us) | Angle(deg)")

for frame in clap_frames:
    center = int(frame * detect_hop + detect_hop // 2)

    start = max(0, center - half_window)
    end = min(length, center + half_window)

    a = xa[start:end]
    b = ya[start:end]

    lag, peak = gcc_phat(a, b, fs, max_lag_samples)

    if lag is None:
        continue

    tau = lag / fs
    ratio = SPEED_OF_SOUND * tau / MIC_SPACING

    # Reject physically impossible angles
    if abs(ratio) > 1:
        angle = np.nan
    else:
        angle = np.degrees(np.arcsin(ratio))

    results.append((center/fs, lag, tau, angle, peak))

    angle_text = f"{angle:.2f}" if np.isfinite(angle) else "invalid"

    print(
        f"{len(results):4d} | {center/fs:6.3f} | "
        f"{lag:12d} | {tau*1e6:9.2f} | {angle_text}"
    )

# ==================================================
# 6. SUMMARY
# ==================================================
if results:
    lags_found = np.array([r[1] for r in results])
    delays = lags_found / fs
    ratios = SPEED_OF_SOUND * delays / MIC_SPACING

    valid = np.abs(ratios) <= 1
    angles = np.degrees(np.arcsin(ratios[valid]))

    print("\n========== SUMMARY ==========")
    print(f"Claps analyzed: {len(results)}")
    print(f"Median lag: {np.median(lags_found):.2f} samples")
    print(f"Median delay: {np.median(delays)*1e6:.2f} us")

    if len(angles):
        print(f"Median angle estimate: {np.median(angles):.2f} degrees")
        print("This is an approximate estimate, not yet validated.")

    # Plot lag estimates for each clap
    plt.figure(figsize=(9, 4))
    plt.plot(
        np.arange(1, len(lags_found)+1),
        lags_found, "o-"
    )
    plt.axhline(0, linestyle="--")
    plt.xlabel("Clap number")
    plt.ylabel("Estimated lag (samples)")
    plt.title("GCC-PHAT delay estimates")
    plt.grid(True)
    plt.tight_layout()
    plt.savefig(OUTPUT_DIR / "gcc_phat_delay_estimates.png", dpi=160, bbox_inches="tight")
    print(f"Saved plot: {OUTPUT_DIR / 'gcc_phat_delay_estimates.png'}")
    plt.show()

    # Plot estimated angles
    plt.figure(figsize=(9, 4))
    plt.plot(
        np.arange(1, len(angles)+1),
        angles, "o-"
    )
    plt.axhline(0, linestyle="--")
    plt.xlabel("Valid clap number")
    plt.ylabel("Calculated angle (degrees)")
    plt.title("Approximate angle estimates")
    plt.grid(True)
    plt.tight_layout()
    plt.savefig(OUTPUT_DIR / "approximate_angle_estimates.png", dpi=160, bbox_inches="tight")
    print(f"Saved plot: {OUTPUT_DIR / 'approximate_angle_estimates.png'}")
    plt.show()

else:
    print("No usable clap events detected.")
    print("Try lowering the clap-detection threshold.")
