"""Train and run a recognizer for only three sound classes:
  clap, water_flow, paper_crumble.

Recommended folder layout:
    data/clap/*.wav         # one or more claps per recording; 15 s recordings are okay
    data/water_flow/*.wav    # continuous water flowing from one bottle to another
    data/paper_crumble/*.wav  # paper-crumpling event recordings

Commands:
    python sound_monitor.py train data/ --out model.npz
    python sound_monitor.py file some_test.wav --model model.npz
    python sound_monitor.py live --model model.npz

Event recordings are automatically split into one-second event windows during training.
Tap-water recordings are split into overlapping one-second texture windows.
"""

import argparse
import queue
import time
from collections import Counter, deque

import numpy as np

import feature_vector as fv
import wav_pipeline as wp

FS, WIN = wp.FS, wp.WIN
HOP = 0.25
CLAP_REPEAT_SUPPRESSION_SECONDS = 0.8
# After a clap, the next windows still hold its echo/tail but no longer its sharp onset.
# Those windows look like a quiet texture (often water_flow) or "unknown", so for this
# long after the last clap only a new clap is reported.
CLAP_HOLD_SECONDS = 1.25
# Non-clap labels must win a majority of the last VOTE_LENGTH decisions (0.25 s apart)
# before they are reported. Removes one-off flickers when a sound starts or stops.
VOTE_LENGTH = 3


def train(root, log_compress, tau_scale, out, class_tau_scales=None):
    class_tau_scales = class_tau_scales or {}
    tau_scales = {
        c: class_tau_scales.get(c) if class_tau_scales.get(c) is not None else tau_scale
        for c in fv.TARGET_CLASSES
    }
    invalid = {c: scale for c, scale in tau_scales.items() if scale <= 0}
    if invalid:
        detail = ", ".join(f"{c}={scale}" for c, scale in invalid.items())
        raise SystemExit(f"Threshold scales must be greater than zero: {detail}")

    data = wp.build_dataset(root, log_compress)
    missing = [c for c in fv.TARGET_CLASSES if c not in data]
    if missing:
        expected = ", ".join(f"data/{c}/ (at least 2 usable WAV files)" for c in missing)
        raise SystemExit(
            "Training stopped because these target classes are missing or do not yet have "
            f"enough usable recordings: {expected}\n"
            "The recognizer is fixed to clap, water_flow, and paper_crumble."
        )

    vecs = {c: wp.flat(data[c]) for c in fv.TARGET_CLASSES}
    scaler = fv.FeatureScaler().fit([z for c in fv.TARGET_CLASSES for z in vecs[c]])
    classes = list(fv.TARGET_CLASSES)
    means = np.stack([
        np.mean([scaler.transform(z) for z in vecs[c]], axis=0)
        for c in classes
    ])

    thresholds = []
    for i, c in enumerate(classes):
        own_distances = [
            float(np.sum(np.abs(scaler.transform(z) - means[i])))
            for z in vecs[c]
        ]
        thresholds.append(max(tau_scales[c] * float(np.percentile(own_distances, 95)), 1e-6))

    np.savez(
        out,
        classes=np.array(classes),
        mean=scaler.mean,
        std=scaler.std,
        means=means,
        tau=np.array(thresholds),
        log=bool(log_compress),
    )

    print(f"\nTrained on {sum(len(v) for v in vecs.values())} feature windows:")
    for c, threshold in zip(classes, thresholds):
        print(
            f"  {c:12s}: {len(data[c])} WAV file(s), {len(vecs[c])} event/window vectors, "
            f"threshold={threshold:.3f} (scale={tau_scales[c]:.3g})"
        )
    print("Saved model:", out)
    print("Next step: python sound_monitor.py file your_test.wav --model", out)


def load_model(path):
    try:
        m = np.load(path, allow_pickle=False)
    except Exception as exc:
        raise SystemExit(f"Could not load model {path!r}: {exc}") from exc
    sc = fv.FeatureScaler()
    sc.mean, sc.std = m["mean"], m["std"]
    classes = list(m["classes"])
    if set(classes) != set(fv.TARGET_CLASSES):
        raise SystemExit(
            f"This model contains classes {classes}; retrain it with the updated scripts for "
            f"{list(fv.TARGET_CLASSES)}."
        )
    return {"classes": classes, "scaler": sc, "means": m["means"],
            "tau": m["tau"], "log": bool(m["log"])}


class Monitor:
    """Maintain a rolling 1-second buffer and classify every 0.25 seconds."""

    def __init__(self, model, gate):
        self.model = model
        self.gate = float(gate)
        self.buf = np.zeros(WIN, dtype=np.float64)
        self.filled = 0

    def push(self, chunk):
        chunk = np.asarray(chunk, dtype=np.float64).reshape(-1)
        if len(chunk) == 0:
            return None
        if len(chunk) >= WIN:
            self.buf = chunk[-WIN:].copy()
            self.filled = WIN
        else:
            self.buf = np.concatenate([self.buf[len(chunk):], chunk])
            self.filled = min(WIN, self.filled + len(chunk))
        if self.filled < WIN:
            return None

        window = self.buf - self.buf.mean()
        rms = float(np.sqrt(np.mean(window ** 2)))
        if rms < self.gate:
            return "silence", 0.0, 0.0, rms

        z = self.model["scaler"].transform(
            fv.feature_vector(window, FS, self.model["log"])
        )
        distances = np.sum(np.abs(self.model["means"] - z), axis=1)
        best_idx = int(np.argmin(distances))
        distance = float(distances[best_idx])
        threshold = float(self.model["tau"][best_idx])
        label = self.model["classes"][best_idx] if distance <= threshold else "unknown"
        return label, distance, threshold, rms


def report(monitor, chunks, verbose=False, t0=0.0,
           clap_hold=CLAP_HOLD_SECONDS, vote=VOTE_LENGTH):
    """Print decisions: clap events at once, other labels after clap-hold and voting.

    Raw decisions come from the classifier every HOP seconds. Then:
      * clap: reported immediately (at most once per CLAP_REPEAT_SUPPRESSION_SECONDS);
      * any other label within `clap_hold` s of the last clap is treated as that
        clap's tail and ignored;
      * other labels are reported only when they hold a majority of the last
        `vote` decisions (vote <= 1 disables voting).
    With verbose, every decision is printed with its raw label.
    """
    last_label = None              # last label shown (after hold and vote)
    last_clap_time = -np.inf       # time of the last raw clap decision
    last_clap_print_time = -np.inf
    history = deque(maxlen=max(1, int(vote)))
    need = max(1, int(vote)) // 2 + 1
    for k, chunk in enumerate(chunks):
        result = monitor.push(chunk)
        if result is None:
            continue
        raw, distance, threshold, rms = result
        t = t0 + (k + 1) * HOP
        info = f"dist={distance:7.2f}  tau={threshold:7.2f}  rms={rms:.4f}"

        if raw == "clap":
            # The same clap is present in several overlapping rolling windows.
            # Suppress near-duplicate decisions, while still allowing later claps.
            if t - last_clap_print_time >= CLAP_REPEAT_SUPPRESSION_SECONDS:
                print(f"[{t:6.2f}s] clap EVENT    {info}")
                last_clap_print_time = t
            elif verbose:
                print(f"[{t:6.2f}s] (same clap)   {info}")
            last_clap_time = t
            last_label = "clap"
            history.clear()
            continue

        if t - last_clap_time <= clap_hold:
            if verbose:
                print(f"[{t:6.2f}s] (clap tail)   {info}  raw={raw}")
            continue

        history.append(raw)
        best, count = Counter(history).most_common(1)[0]
        # Switch only on a majority; otherwise keep showing the previous label.
        label = best if count >= need else last_label
        if label is None:
            if verbose:
                print(f"[{t:6.2f}s] (waiting)     {info}  raw={raw}")
            continue

        if verbose:
            print(f"[{t:6.2f}s] {label:12s} {info}  raw={raw}")
        elif label != last_label:
            print(f"[{t:6.2f}s] {label:12s} {info}")
        last_label = label


def run_file(path, model, gate, verbose, clap_hold=CLAP_HOLD_SECONDS, vote=VOTE_LENGTH):
    try:
        x = wp.load_wav(path)
    except ValueError as exc:
        raise SystemExit(str(exc)) from exc
    if len(x) == 0:
        raise SystemExit("Input WAV has no samples.")
    hop_samples = int(HOP * FS)
    # Pad a short WAV to one second so a single-event sample can still be tested.
    if len(x) < WIN:
        x = np.pad(x, (0, WIN - len(x)))
    chunks = [x[i:i + hop_samples] for i in range(0, len(x), hop_samples)]
    if chunks and len(chunks[-1]) < hop_samples:
        chunks[-1] = np.pad(chunks[-1], (0, hop_samples - len(chunks[-1])))
    report(Monitor(model, gate), chunks, verbose, clap_hold=clap_hold, vote=vote)


def run_live(model, gate, verbose, device, clap_hold=CLAP_HOLD_SECONDS, vote=VOTE_LENGTH):
    try:
        import sounddevice as sd
    except ImportError as exc:
        raise SystemExit(
            "Live microphone mode requires sounddevice. Install it with: "
            "python -m pip install sounddevice"
        ) from exc

    q = queue.Queue()

    def callback(indata, frames, time_info, status):
        if status:
            print("audio status:", status)
        q.put(indata[:, 0].astype(np.float64).copy())

    def chunks():
        while True:
            yield q.get()

    print("Listening for clap, water_flow, and paper_crumble. Press Ctrl+C to stop.")
    print("'silence' means the input RMS is below --gate; adjust --gate if needed.")
    try:
        with sd.InputStream(
            samplerate=FS,
            channels=1,
            dtype="float32",
            blocksize=int(HOP * FS),
            callback=callback,
            device=device,
        ):
            report(Monitor(model, gate), chunks(), verbose, clap_hold=clap_hold, vote=vote)
    except KeyboardInterrupt:
        print("\nStopped.")
    except Exception as exc:
        raise SystemExit(f"Could not open microphone stream: {exc}") from exc


def main():
    parser = argparse.ArgumentParser(
        description="Recognize only clap, water_flow, and paper_crumble sounds"
    )
    sub = parser.add_subparsers(dest="cmd", required=True)

    train_parser = sub.add_parser("train", help="train from WAV recordings in class folders")
    train_parser.add_argument("root", help="dataset root, e.g. data/")
    train_parser.add_argument("--log", action="store_true", help="log-compress band powers")
    train_parser.add_argument("--tau-scale", type=float, default=2.0,
                              help="default multiplier for all class rejection thresholds (default: 2.0)")
    for class_name in fv.TARGET_CLASSES:
        option_name = class_name.replace("_", "-")
        train_parser.add_argument(
            f"--tau-scale-{option_name}",
            dest=f"tau_scale_{class_name}",
            type=float,
            default=None,
            help=f"override the rejection-threshold scale for {class_name}; lower is stricter",
        )
    train_parser.add_argument("--out", default="model.npz", help="output model filename")

    file_parser = sub.add_parser("file", help="classify an existing WAV recording")
    file_parser.add_argument("wav")
    file_parser.add_argument("--model", default="model.npz")
    file_parser.add_argument("--gate", type=float, default=0.005,
                             help="RMS below this is treated as silence")
    file_parser.add_argument("--verbose", action="store_true", help="print every state decision")
    file_parser.add_argument("--clap-hold", type=float, default=CLAP_HOLD_SECONDS,
                             help=f"seconds after a clap in which other labels are ignored (default: {CLAP_HOLD_SECONDS}; 0 = off)")
    file_parser.add_argument("--vote", type=int, default=VOTE_LENGTH,
                             help=f"majority vote over this many decisions (default: {VOTE_LENGTH}; 1 = off)")

    live_parser = sub.add_parser("live", help="classify live microphone input")
    live_parser.add_argument("--model", default="model.npz")
    live_parser.add_argument("--gate", type=float, default=0.005,
                             help="RMS below this is treated as silence")
    live_parser.add_argument("--verbose", action="store_true", help="print every state decision")
    live_parser.add_argument("--clap-hold", type=float, default=CLAP_HOLD_SECONDS,
                             help=f"seconds after a clap in which other labels are ignored (default: {CLAP_HOLD_SECONDS}; 0 = off)")
    live_parser.add_argument("--vote", type=int, default=VOTE_LENGTH,
                             help=f"majority vote over this many decisions (default: {VOTE_LENGTH}; 1 = off)")
    live_parser.add_argument("--device", default=None, help="optional sounddevice input device index/name")

    args = parser.parse_args()
    if args.cmd == "train":
        class_tau_scales = {
            c: getattr(args, f"tau_scale_{c}")
            for c in fv.TARGET_CLASSES
        }
        train(args.root, args.log, args.tau_scale, args.out, class_tau_scales)
    elif args.cmd == "file":
        run_file(args.wav, load_model(args.model), args.gate, args.verbose, args.clap_hold, args.vote)
    else:
        run_live(load_model(args.model), args.gate, args.verbose, args.device, args.clap_hold, args.vote)


if __name__ == "__main__":
    main()
