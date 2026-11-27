"""WAV loading, event-window extraction, and offline evaluation for this project.

The only accepted classes are:
  clap        : short, individual events; a long recording may contain many claps
  paper_crumble : continuous paper-crumpling sound
  water_flow    : continuous water flowing from one bottle to another

Folder layout:
    data/clap/*.wav
    data/paper_crumble/*.wav
    data/water_flow/*.wav

Examples:
    python wav_pipeline.py --one data/clap/clap01.wav --class clap
    python wav_pipeline.py data/
"""

import argparse
import itertools
import os
from math import gcd

import numpy as np
from scipy.io import wavfile
from scipy.signal import resample_poly

import feature_vector as fv

FS = fv.FS
WIN = FS                         # one-second feature window
TARGET_CLASSES = fv.TARGET_CLASSES
EVENT_CLASSES = {"clap"}
rng = np.random.default_rng(0)


def load_wav(path, target_fs=FS):
    """Load WAV as mono float64, resample to target_fs, and remove DC offset."""
    try:
        fs, x = wavfile.read(path)
    except Exception as exc:
        raise ValueError(f"could not read WAV file {path!r}: {exc}") from exc
    if len(x) == 0:
        raise ValueError(f"WAV file is empty: {path}")

    if np.issubdtype(x.dtype, np.integer):
        info = np.iinfo(x.dtype)
        if x.dtype == np.uint8:
            x = (x.astype(np.float64) - 128.0) / 128.0
        else:
            x = x.astype(np.float64) / float(max(abs(info.min), info.max))
    else:
        x = x.astype(np.float64)

    if x.ndim == 2:
        x = x.mean(axis=1)
    elif x.ndim != 1:
        raise ValueError(f"unsupported WAV shape {x.shape}; expected mono or stereo audio")

    if fs != target_fs:
        g = gcd(int(fs), int(target_fs))
        x = resample_poly(x, target_fs // g, int(fs) // g)
    x = np.nan_to_num(x, nan=0.0, posinf=0.0, neginf=0.0)
    return x - x.mean()


def pad_or_crop_window(x, start, window_len=WIN):
    """Return a fixed-length window; pad with zeros if the clip ends early."""
    start = max(0, int(start))
    w = np.asarray(x[start:start + window_len], dtype=np.float64)
    if len(w) < window_len:
        w = np.pad(w, (0, window_len - len(w)))
    if len(w) > window_len:
        w = w[:window_len]
    return w


def sliding_windows(x, hop=WIN // 2, min_rms=1e-3):
    """Overlapping 1-second windows for continuous sounds such as water or paper crumpling."""
    x = np.asarray(x, dtype=np.float64).reshape(-1)
    if len(x) == 0:
        return []
    if len(x) <= WIN:
        w = pad_or_crop_window(x, 0)
        return [w] if float(np.sqrt(np.mean(w ** 2))) > min_rms else []

    out = []
    for start in range(0, len(x) - WIN + 1, hop):
        w = x[start:start + WIN]
        if float(np.sqrt(np.mean(w ** 2))) > min_rms:
            out.append(w)
    return out


def detect_event_starts(x, event_class, block_ms=10.0):
    """Find event onsets from short-time RMS; returns onset positions in samples.

    For clap recordings this finds repeated bursts in one long file.
    """
    x = np.asarray(x, dtype=np.float64).reshape(-1)
    if len(x) == 0:
        return []

    block = max(1, int(FS * block_ms / 1000.0))
    n_blocks = int(np.ceil(len(x) / block))
    padded = np.pad(x, (0, n_blocks * block - len(x)))
    rms = np.sqrt(np.mean(padded.reshape(n_blocks, block) ** 2, axis=1))
    peak = float(np.max(rms))
    if not np.isfinite(peak) or peak < 0.001:
        return []  # probably silence or an unusably quiet file

    # Use a low percentile as a robust estimate of the background/noise floor.
    floor = float(np.percentile(rms, 20))
    threshold = max(floor * 6.0, peak * 0.08, 0.0015)
    # If a clip has little silence, ensure at least the strongest blocks are candidates.
    threshold = min(threshold, peak * 0.85)
    active = rms >= threshold
    indices = np.flatnonzero(active)
    if len(indices) == 0:
        indices = np.array([int(np.argmax(rms))])

    merge_gap_seconds = 0.45 if event_class == "paper_crumble" else 0.12
    merge_gap_blocks = int(merge_gap_seconds * FS / block)
    groups = []
    group_start = previous = int(indices[0])
    for idx in indices[1:]:
        idx = int(idx)
        if idx - previous > merge_gap_blocks + 1:
            groups.append((group_start, previous))
            group_start = idx
        previous = idx
    groups.append((group_start, previous))

    # Do not interpret reverberation/fragmentation as multiple events when they
    # start very close together. Claps spaced around one second apart remain separate.
    min_separation_seconds = 0.75 if event_class == "paper_crumble" else 0.70
    candidates = []
    for first, last in groups:
        local_peak = float(np.max(rms[first:last + 1]))
        if local_peak < threshold:
            continue
        onset = first * block
        if not candidates or (onset - candidates[-1]) / FS >= min_separation_seconds:
            candidates.append(onset)
        else:
            # Keep the earlier onset for a burst cluster; this retains pre-event audio.
            continue

    return candidates


def event_windows(x, event_class, event_offset_seconds=0.25):
    """Create one-second event windows with the onset about 250 ms into each window.

    Keeping the event at a consistent position makes training examples better match
    the rolling live buffer, which advances in 250 ms steps.
    """
    x = np.asarray(x, dtype=np.float64).reshape(-1)
    if len(x) == 0:
        return []
    starts = detect_event_starts(x, event_class)
    if not starts:
        print(f"  [warning] no clear {event_class} onset found; using the loudest 1-second region")
        # Graceful fallback for tightly cropped/downloaded clips with no clean onset.
        block = max(1, int(0.01 * FS))
        n = int(np.ceil(len(x) / block))
        xp = np.pad(x, (0, n * block - len(x)))
        rms = np.sqrt(np.mean(xp.reshape(n, block) ** 2, axis=1))
        starts = [int(np.argmax(rms)) * block]

    offset = int(event_offset_seconds * FS)
    windows = []
    for onset in starts:
        # Align the event at a consistent position within the analysis window.
        # Negative starts are left-padded so events near the beginning of short
        # downloaded clips can still be represented without changing the window size.
        start = int(onset) - offset
        if start >= 0:
            windows.append(pad_or_crop_window(x, start))
        else:
            left_pad = -start
            take = max(0, WIN - left_pad)
            segment = np.asarray(x[:take], dtype=np.float64)
            window = np.pad(segment, (left_pad, max(0, WIN - left_pad - len(segment))))
            windows.append(window[:WIN])
    return windows


def windows_for_class(x, class_name):
    if class_name in EVENT_CLASSES:
        return event_windows(x, class_name)
    if class_name in TARGET_CLASSES:
        return sliding_windows(x)
    raise ValueError(f"unsupported class {class_name!r}; use one of {TARGET_CLASSES}")


def build_dataset(root, log_compress=False):
    """Return {class: {filename: [feature vectors]}} for only the three target classes."""
    if not root or not os.path.isdir(root):
        raise SystemExit(f"Dataset folder not found: {root!r}")

    all_data = {}
    for class_name in TARGET_CLASSES:
        class_dir = os.path.join(root, class_name)
        if not os.path.isdir(class_dir):
            print(f"[warning] missing class folder: {class_dir}")
            continue

        file_data = {}
        for filename in sorted(os.listdir(class_dir)):
            if not filename.lower().endswith(".wav"):
                continue
            path = os.path.join(class_dir, filename)
            try:
                x = load_wav(path)
                windows = windows_for_class(x, class_name)
            except Exception as exc:
                print(f"  [warning] skipping {class_name}/{filename}: {exc}")
                continue

            if not windows:
                print(f"  [warning] no usable window in {class_name}/{filename}")
                continue
            vectors = [fv.feature_vector(w, FS, log_compress) for w in windows]
            file_data[filename] = vectors
            print(f"  {class_name}/{filename}: {len(windows)} window(s)")

        if len(file_data) >= 2:
            all_data[class_name] = file_data
        elif file_data:
            print(f"[warning] {class_name}: need at least 2 usable WAV files; this class is not included yet")
        else:
            print(f"[warning] {class_name}: no usable WAV files found")

    # Warn users if they have old/unwanted folder names. Ignore them completely.
    try:
        for name in sorted(os.listdir(root)):
            path = os.path.join(root, name)
            if os.path.isdir(path) and name not in TARGET_CLASSES:
                print(f"[info] ignoring non-target folder: {name}")
    except OSError:
        pass
    return all_data


def flat(files):
    return [z for vectors in files.values() for z in vectors]


def split(data, k):
    """Split by FILE, so windows from one recording cannot leak into train and test."""
    train, test = {}, {}
    for class_name, files in data.items():
        names = list(files)
        rng.shuffle(names)
        n_train = min(k, len(names) - 1)
        train[class_name] = {name: files[name] for name in names[:n_train]}
        test[class_name] = {name: files[name] for name in names[n_train:]}
    return train, test


def fit(train, mask):
    scaler = fv.FeatureScaler().fit([z[mask] for c in train for z in flat(train[c])])
    means = {
        c: np.mean([scaler.transform(z[mask]) for z in flat(train[c])], axis=0)
        for c in train
    }
    return scaler, means


def dists_to_means(z, scaler, means, mask):
    zs = scaler.transform(z[mask])
    return {c: float(np.sum(np.abs(zs - mu))) for c, mu in means.items()}


def accuracy_vs_k(data, mask, ks=(1, 2, 3, 5), trials=10):
    result = {}
    max_k = min(len(files) - 1 for files in data.values())
    for k in ks:
        if k > max_k:
            continue
        accuracies = []
        for _ in range(trials):
            train, test = split(data, k)
            scaler, means = fit(train, mask)
            correct = total = 0
            for c in test:
                for z in flat(test[c]):
                    distances = dists_to_means(z, scaler, means, mask)
                    correct += (min(distances, key=distances.get) == c)
                    total += 1
            accuracies.append(correct / total if total else 0.0)
        result[k] = (float(np.mean(accuracies)), float(np.std(accuracies)))
    return result


def confusion(data, mask, k=5, trials=10):
    classes = list(data)
    matrix = np.zeros((len(classes), len(classes)), dtype=int)
    actual_k = min(k, min(len(files) - 1 for files in data.values()))
    for _ in range(trials):
        train, test = split(data, actual_k)
        scaler, means = fit(train, mask)
        for i, c in enumerate(classes):
            for z in flat(test[c]):
                distances = dists_to_means(z, scaler, means, mask)
                matrix[i, classes.index(min(distances, key=distances.get))] += 1
    return classes, matrix, actual_k


def unknown_sweep(data, mask, k=5, scales=(1.0, 1.25, 1.5, 2.0, 3.0), trials=5):
    """Approximate unknown-sound rejection by holding one known class out in turn."""
    result = {s: [0, 0, 0, 0] for s in scales}  # known_correct, known_n, unknown_rejected, unknown_n
    for held in list(data):
        known = {c: v for c, v in data.items() if c != held}
        if len(known) == 0 or any(len(v) < 2 for v in known.values()):
            continue
        for _ in range(trials):
            actual_k = min(k, min(len(files) - 1 for files in known.values()))
            train, test = split(known, actual_k)
            scaler, means = fit(train, mask)
            own = [dists_to_means(z, scaler, means, mask)[c]
                   for c in train for z in flat(train[c])]
            base = float(np.percentile(own, 95)) if own else 1.0
            for scale in scales:
                threshold = max(scale * base, 1e-6)
                for c in test:
                    for z in flat(test[c]):
                        distances = dists_to_means(z, scaler, means, mask)
                        best = min(distances, key=distances.get)
                        result[scale][1] += 1
                        result[scale][0] += (distances[best] <= threshold and best == c)
                for windows in data[held].values():
                    for z in windows:
                        distances = dists_to_means(z, scaler, means, mask)
                        result[scale][3] += 1
                        result[scale][2] += (min(distances.values()) > threshold)
    return {
        scale: (counts[0] / max(counts[1], 1), counts[2] / max(counts[3], 1))
        for scale, counts in result.items()
    }


MASKS = {
    "means only (16)": np.r_[0:16],
    "means+variances (32)": np.r_[0:32],
    "all 35": np.r_[0:35],
}


def print_one(path, class_name, log_compress=False):
    x = load_wav(path)
    if class_name:
        windows = windows_for_class(x, class_name)
    else:
        print("[info] no --class specified; treating this as a continuous texture (water_flow)")
        windows = sliding_windows(x)
    if not windows:
        raise SystemExit("No usable audio window found in the WAV file.")
    names = fv.feature_names(log_compress)
    for i, w in enumerate(windows, start=1):
        z = fv.feature_vector(w, FS, log_compress)
        print(f"\nWindow {i}/{len(windows)} — {class_name or 'water_flow'}")
        for name, value in zip(names, z):
            print(f"{name:32s} {value:.6g}")


def run_evaluation(root):
    data_linear = build_dataset(root, log_compress=False)
    if len(data_linear) < 2:
        raise SystemExit("Need at least 2 target classes, each with >= 2 usable WAV files, to evaluate.")

    min_files = min(len(files) for files in data_linear.values())
    valid_ks = tuple(k for k in (1, 2, 3, 5) if k < min_files)
    if not valid_ks:
        valid_ks = (1,)

    print("\n=== Feature-set ablation (linear band power) ===")
    for name, mask in MASKS.items():
        results = accuracy_vs_k(data_linear, mask, ks=valid_ks)
        for k, (mean, std) in results.items():
            print(f"{name:22s} K={k}: accuracy={mean:.3f} +/- {std:.3f}")

    for log_compress in (False, True):
        data = data_linear if not log_compress else build_dataset(root, log_compress=True)
        if len(data) < 2:
            continue
        print(f"\n=== log_compress={log_compress}; classes: {list(data)} ===")
        print("Accuracy versus number of training files K (all 35 features):")
        for k, (mean, std) in accuracy_vs_k(data, MASKS["all 35"], ks=valid_ks).items():
            print(f"  K={k}: {mean:.3f} +/- {std:.3f}")
        classes, matrix, actual_k = confusion(data, MASKS["all 35"], k=min(5, min_files - 1))
        print(f"Confusion matrix at K={actual_k} (rows=true, columns=predicted): {classes}")
        print(matrix)
        print("Unknown-threshold sweep (scale, known-correct rate, unknown-rejection rate):")
        for scale, (known_correct, unknown_rejected) in unknown_sweep(data, MASKS["all 35"]).items():
            print(f"  scale={scale:4.2f}: known-correct={known_correct:.3f}, unknown-rejected={unknown_rejected:.3f}")


def main():
    ap = argparse.ArgumentParser(description="Extract/evaluate features for clap, water_flow, paper_crumble only")
    ap.add_argument("root", nargs="?", help="dataset root folder containing the three class folders")
    ap.add_argument("--one", help="print feature vectors from one WAV file")
    ap.add_argument("--class", dest="label", choices=TARGET_CLASSES,
                    help="class label for --one; clap uses event windows, other classes use continuous windows")
    ap.add_argument("--log", action="store_true", help="use log-compressed band power for --one")
    args = ap.parse_args()

    if args.one:
        print_one(args.one, args.label, args.log)
        return
    if not args.root:
        ap.error("provide a dataset root, or use --one FILE.wav")
    run_evaluation(args.root)


if __name__ == "__main__":
    main()
