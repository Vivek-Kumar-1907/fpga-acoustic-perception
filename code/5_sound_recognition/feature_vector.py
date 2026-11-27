"""Feature extraction and nearest-class-mean helpers for the three-class sound project.

Target labels: clap, water_flow, paper_crumble.

A one-second input window produces 35 features:
  * mean power in 16 logarithmically spaced frequency bands (16)
  * variance of power in those bands (16)
  * mean zero-crossing rate (1)
  * relative RMS variability (1)
  * maximum relative frame-to-frame RMS change (1)

This is a compact project-specific model inspired by sound-texture statistics;
it is not a complete reproduction of McDermott & Simoncelli's auditory model.
"""

import numpy as np

FS = 48_000
FRAME_SIZE = 4096
HOP_SIZE = 2048
N_BANDS = 16
F_MIN = 20.0
F_MAX = 20_000.0
EPS = 1e-12
TARGET_CLASSES = ("clap", "water_flow", "paper_crumble")


def frame_signal(x, frame_len=FRAME_SIZE, hop=HOP_SIZE):
    """Split a 1-D signal into complete overlapping frames."""
    x = np.asarray(x, dtype=np.float64).reshape(-1)
    if len(x) < frame_len:
        raise ValueError(
            f"signal has {len(x)} samples, but at least {frame_len} are needed "
            "for one FFT frame; pad it to a one-second analysis window first"
        )
    n_frames = 1 + (len(x) - frame_len) // hop
    idx = np.arange(frame_len)[None, :] + hop * np.arange(n_frames)[:, None]
    return x[idx]


def band_power_over_time(x, fs=FS, log_compress=False):
    """Return (frames, 16) Parseval-normalized power summed into log-spaced bands."""
    frames = frame_signal(x)
    window = np.hanning(FRAME_SIZE)
    window_energy = np.sum(window ** 2)

    spectrum = np.fft.rfft(frames * window[None, :], axis=1)
    frequencies = np.fft.rfftfreq(FRAME_SIZE, d=1.0 / fs)

    bin_power = (np.abs(spectrum) ** 2) / (FRAME_SIZE * window_energy)
    if bin_power.shape[1] > 2:
        bin_power[:, 1:-1] *= 2.0  # one-sided spectrum; don't double DC/Nyquist

    band_edges = np.geomspace(F_MIN, min(F_MAX, fs / 2), N_BANDS + 1)
    energies = np.zeros((frames.shape[0], N_BANDS), dtype=np.float64)
    for b in range(N_BANDS):
        mask = (frequencies >= band_edges[b]) & (frequencies < band_edges[b + 1])
        if b == N_BANDS - 1:
            mask |= frequencies == band_edges[b + 1]
        if np.any(mask):
            energies[:, b] = bin_power[:, mask].sum(axis=1)

    if log_compress:
        energies = np.log(energies + 1e-8)
    return energies, frames


def feature_vector(x, fs=FS, log_compress=False):
    """Build a 35-value fingerprint for one one-second audio window."""
    x = np.asarray(x, dtype=np.float64).reshape(-1)
    if len(x) < FS:
        x = np.pad(x, (0, FS - len(x)))
    elif len(x) > FS:
        x = x[:FS]

    band_power, frames = band_power_over_time(x, fs, log_compress)
    band_mean = band_power.mean(axis=0)
    band_var = band_power.var(axis=0)

    sign_changes = np.signbit(frames[:, 1:]) != np.signbit(frames[:, :-1])
    mean_zcr = float(np.mean(sign_changes))

    rms = np.sqrt(np.mean(frames ** 2, axis=1))
    mean_rms = float(rms.mean()) + EPS
    relative_rms_variability = float(rms.std() / mean_rms)
    max_relative_rms_change = (
        float(np.max(np.abs(np.diff(rms))) / mean_rms) if len(rms) > 1 else 0.0
    )

    return np.concatenate(
        [band_mean, band_var,
         [mean_zcr, relative_rms_variability, max_relative_rms_change]]
    )


def feature_names(log_compress=False):
    prefix = "log_" if log_compress else ""
    names = [f"{prefix}mean_band_{i:02d}_power" for i in range(1, N_BANDS + 1)]
    names += [f"{prefix}variance_band_{i:02d}_power" for i in range(1, N_BANDS + 1)]
    names += ["mean_zero_crossing_rate", "relative_rms_variability", "max_relative_rms_change"]
    return names


class FeatureScaler:
    """Per-feature z-score standardization fitted on training data only."""

    def fit(self, all_vectors):
        arr = np.stack(all_vectors)
        self.mean = arr.mean(axis=0)
        self.std = arr.std(axis=0) + 1e-8
        return self

    def transform(self, z):
        return (np.asarray(z) - self.mean) / self.std


def train_class_means(examples_by_class, scaler):
    """Calculate one standardized mean vector for each class."""
    return {
        c: np.mean(np.stack([scaler.transform(z) for z in vectors]), axis=0)
        for c, vectors in examples_by_class.items()
    }


def classify(z, class_means, threshold, scaler):
    """Nearest-class-mean classification with an 'unknown' rejection threshold."""
    z_scaled = scaler.transform(z)
    distances = {c: float(np.sum(np.abs(z_scaled - mu))) for c, mu in class_means.items()}
    best = min(distances, key=distances.get)
    return (best if distances[best] <= threshold else "unknown"), distances


def make_transient(fs=FS, dur=1.0, decay=0.05, seed=0):
    """Synthetic decaying noise burst for a pipeline self-test (not real sound data)."""
    rng = np.random.default_rng(seed)
    n = int(fs * dur)
    t = np.arange(n) / fs
    noise = rng.normal(size=n)
    envelope = np.exp(-t / decay)
    envelope[t > 0.3] = 0.0
    return noise * envelope


def make_texture(fs=FS, dur=1.0, cutoff_hz=2500, seed=0):
    """Synthetic filtered noise for a pipeline self-test (not an actual tap recording)."""
    rng = np.random.default_rng(seed)
    n = int(fs * dur)
    noise = rng.normal(size=n)
    k = max(1, int(fs / cutoff_hz))
    return np.convolve(noise, np.ones(k) / k, mode="same")


def print_feature_vector(label, z, names):
    print(f"\n--- feature vector: {label} ---")
    for name, value in zip(names, z):
        print(f"  {name:32s} {value:.6g}")


if __name__ == "__main__":
    # Quick synthetic smoke test only; use real WAV files for accuracy testing.
    examples = {
        "clap": [make_transient(decay=0.035, seed=s) for s in range(5)],
        "paper_crumble": [make_transient(decay=0.09, seed=s + 10) for s in range(5)],
        "water_flow": [make_texture(cutoff_hz=2500, seed=s + 20) for s in range(5)],
    }
    feats = {c: [feature_vector(x) for x in xs] for c, xs in examples.items()}
    scaler = FeatureScaler().fit([z for vectors in feats.values() for z in vectors])
    means = train_class_means(feats, scaler)
    print("Target classes:", ", ".join(TARGET_CLASSES))
    print("Feature vector length:", len(feature_names()))
    for label, x in examples.items():
        z = feature_vector(x[0])
        pred, distances = classify(z, means, threshold=30.0, scaler=scaler)
        print(f"synthetic={label:12s} predicted={pred:12s} distances={distances}")
