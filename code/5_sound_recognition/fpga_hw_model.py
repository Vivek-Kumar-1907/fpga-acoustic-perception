"""Fixed-point model of the on-FPGA sound classifier (the 'golden model' for the RTL).

Everything the FPGA computes is defined here with integer arithmetic, so the model
is trained on exactly the features the hardware produces, exported into the
bitstream, and compared against the RTL simulation.

It is built to share the note/direction design's FFT (one 16-bit 4096-point FFT,
periodic Hann window from the same ROM): the classifier gets its own FFT passes of
the note mic with NO gain, i.e. the top 16 bits of the 24-bit sample
(s16 = s24 >> 8). Tested on the board recordings: same accuracy as full 24-bit.
Frames overlap by 50% (one every 2048 samples) so a short clap is never hidden at
a frame edge by the window; in the shared design that is two classifier passes
per 4096-sample bank (the overlap frame and the bank itself).

Mic samples come from the same I2S receiver the training data was recorded with
(inmp441_i2s_master_rx, 100 MHz); the 12.288 MHz reader of the note design produced much
more sub-30 Hz noise, which the silence gate (total energy) is sensitive to. hp16() below
is an optional DC-blocking filter, NOT used by the model.

Per frame k (samples k*2048 .. k*2048+4095 of s16):
  xw   = (s16 * hann_q15) >> 15            (window_stage.v)
  P[f] = re^2 + im^2                       (4096-pt unscaled FFT, Xilinx IP)
  L_b  = max(log2q8(sum of P over band b), L_FLOOR)   16 log-spaced bands
  L_e  = max(log2q8(sum s16^2 over the frame), L_FLOOR)
  zc   = sign changes between consecutive samples inside the frame (4095 pairs)
  log2q8 = log2 in 1/256 steps (leading one + 10-bit table). L_FLOOR = 2^25
  plays the role of the +1e-8 in feature_vector.py's log(E + 1e-8): near-silent
  frames all read the same value instead of adding noisy variance.

Decision every 6 frames (0.256 s) over the last 22 frames (47104 samples, 0.98 s):
  f[0..15]  = S1_b = sum_k L_b[k]
  f[16..31] = V_b  = 22 * sum_k L_b[k]^2 - S1_b^2       (22^2 x variance)
  f[32]     = sum of zc
  f[33]     = V_e  = 22 * sum L_e^2 - (sum L_e)^2       (loudness variability)
  f[34]     = M_e  = max_k |L_e[k] - L_e[k-1]|          (largest loudness jump)
  E_win     = sum of the 22 frame energies             (silence gate)

Classifier (integers only):
  zq_i = (f_i * A_i) >> SH_i         z-score in 1/4096 (mean folded into D)
  d_c  = sum_i |zq_i - D_ci|         L1 distance to class mean c
  silence if E_win < GATE_E; else best class if d_best <= TAU_best, else unknown.
Then clap hold / repeat suppression / majority vote, counted in decisions.

Commands:
  python fpga_hw_model.py train data_board/ --tau-scale 2.0 --tau-scale-water-flow 1.5 --gate 0.012
        -> model_fpga.npz, fpga/classifier/model_params.vh, fpga/classifier/mem/*.mem,
           and fpga/merged/rtl/model_params.vh (merged design)
  python fpga_hw_model.py file test_board/clap07.wav [--verbose]
  python fpga_hw_model.py eval test_board/
  python fpga_hw_model.py vectors test_board/clap07.wav --seconds 3   (simulation input + expected)
  python fpga_hw_model.py compare                                     (simulation vs model)
"""

import argparse
from collections import Counter, deque
from pathlib import Path

import numpy as np
from scipy.io import wavfile

import feature_vector as fv
import wav_pipeline as wp

FS = 48_000
N = 4096
HOP = 2048                     # 50% overlap
NFR = 22                       # frames per decision window
WIN_SAMPLES = (NFR - 1) * HOP + N    # 47104
DECISION_FRAMES = 6            # 6 x 2048 = 12288 samples = 0.256 s
N_FEAT = 35
LOG_Q = 8                      # log2 values have 8 fractional bits
LUT_BITS = 10
L_FLOOR = 25 << LOG_Q          # floor for every log2 value (see docstring)
Z_Q = 12                       # z-scores in 1/4096
A_BITS = 18                    # signed coefficient width in the RTL
FULL16 = 1 << 15

CLASSES = list(fv.TARGET_CLASSES)          # clap, water_flow, paper_crumble
LABELS = CLASSES + ["unknown", "silence"]  # raw label codes 0..4
CLAP, UNKNOWN, SILENCE = 0, 3, 4

REPEAT_HOPS = 4    # a new clap is reported only >= 4 decisions (1.02 s) after the last
HOLD_HOPS = 5      # other labels ignored for 5 decisions (1.28 s) after a clap
VOTE = 3           # majority of the last 3 decisions

ROOT = Path(__file__).resolve().parent
HW_DIR = ROOT / "fpga" / "classifier"

# periodic Hann, identical to hann_q15.mem of the note/direction design
HANN_Q15 = np.round((0.5 - 0.5 * np.cos(2 * np.pi * np.arange(N) / N)) * 32767).astype(np.int64)
LOG2_LUT = np.array([round((1 << LOG_Q) * np.log2(1 + i / (1 << LUT_BITS)))
                     for i in range(1 << LUT_BITS)], dtype=np.int64)


def band_bins():
    """[lo, hi) FFT bin ranges of the 16 bands, same rule as feature_vector.py."""
    freqs = np.arange(N // 2 + 1) * FS / N
    edges = np.geomspace(fv.F_MIN, min(fv.F_MAX, FS / 2), fv.N_BANDS + 1)
    out = []
    for b in range(fv.N_BANDS):
        mask = (freqs >= edges[b]) & (freqs < edges[b + 1])
        if b == fv.N_BANDS - 1:
            mask |= freqs == edges[b + 1]
        idx = np.nonzero(mask)[0]
        out.append((int(idx[0]), int(idx[-1]) + 1))
    return out


BANDS = band_bins()


def log2q8(v):
    """log2 of a non-negative integer in 1/256 steps; log2q8(0) = 0.

    msb = position of the leading one, idx = the next 10 bits below it,
    result = msb*256 + LUT[idx],  LUT[i] = round(256*log2(1 + i/1024)).
    """
    v = int(v)
    if v <= 0:
        return 0
    msb = v.bit_length() - 1
    if msb >= LUT_BITS:
        idx = (v >> (msb - LUT_BITS)) & ((1 << LUT_BITS) - 1)
    else:
        idx = (v << (LUT_BITS - msb)) & ((1 << LUT_BITS) - 1)
    return (msb << LOG_Q) + int(LOG2_LUT[idx])


HP_K = 8          # pole 1 - 2^-8  -> -3 dB at ~30 Hz
HP_F = 8          # fractional bits of the filter state


def hp16(s24):
    """Classifier input, bit-exact with sc_hp16.v: DC-blocking high-pass on the
    24-bit samples, then the top 16 bits (saturated). No gain."""
    x = [int(v) for v in np.asarray(s24, dtype=np.int64)]
    out = np.empty(len(x), dtype=np.int64)
    acc = 0
    xp = 0
    for i, xv in enumerate(x):
        acc = acc - (acc >> HP_K) + ((xv - xp) << HP_F)
        xp = xv
        y = acc >> (HP_F + 8)
        out[i] = 32767 if y > 32767 else (-32768 if y < -32768 else y)
    return out


def to16(s24):
    """Classifier input: top 16 bits of the 24-bit mic word, no gain."""
    return np.asarray(s24, dtype=np.int64) >> 8


# --------------------------------------------------------------------------- features
def frame_values(fr):
    """One 4096-sample s16 frame -> (16 band logs, energy log, zc, energy)."""
    fr = np.asarray(fr, dtype=np.int64)
    xw = (fr * HANN_Q15) >> 15
    spec = np.fft.rfft(xw.astype(np.float64))
    p = spec.real ** 2 + spec.imag ** 2
    lb = [max(log2q8(int(round(float(p[lo:hi].sum())))), L_FLOOR) for lo, hi in BANDS]
    ef = int(np.dot(fr, fr))
    zc = int(np.count_nonzero((fr[1:] < 0) != (fr[:-1] < 0)))
    return lb, max(log2q8(ef), L_FLOOR), zc, ef


def features_from_frames(lbs, les, zcs):
    s1 = [sum(lb[b] for lb in lbs) for b in range(16)]
    s2 = [sum(lb[b] * lb[b] for lb in lbs) for b in range(16)]
    e1 = sum(les)
    e2 = sum(v * v for v in les)
    return (s1 + [NFR * s2[b] - s1[b] * s1[b] for b in range(16)]
            + [sum(zcs), NFR * e2 - e1 * e1,
               max(abs(les[k] - les[k - 1]) for k in range(1, len(les)))])


def window_features(s16):
    """Features + E_win of one decision window (first 47104 samples of s16 = to16(s24))."""
    s = np.asarray(s16, dtype=np.int64)[:WIN_SAMPLES]
    if len(s) < WIN_SAMPLES:
        s = np.pad(s, (0, WIN_SAMPLES - len(s)))
    vals = [frame_values(s[k * HOP:k * HOP + N]) for k in range(NFR)]
    lbs, les, zcs, efs = zip(*vals)
    return features_from_frames(lbs, les, zcs), sum(efs)


def stream(s24, frames_out=None):
    """Emulate the FPGA on a continuous 24-bit sample stream.

    Yields (decision_index, end_sample, features, e_win) every 6 frames once
    22 frames exist. Frame k covers samples [k*2048, k*2048+4096).
    If frames_out is a list, per-frame values are appended to it.
    """
    s = to16(s24)
    hist = deque(maxlen=NFR)
    n_dec = 0
    for k in range(max(0, (len(s) - N) // HOP + 1)):
        v = frame_values(s[k * HOP:k * HOP + N])
        hist.append(v)
        if frames_out is not None:
            frames_out.append(v)
        if k >= NFR - 1 and (k + 1) % DECISION_FRAMES == 0:
            lbs, les, zcs, efs = zip(*hist)
            yield n_dec, k * HOP + N, features_from_frames(lbs, les, zcs), sum(efs)
            n_dec += 1


# --------------------------------------------------------------------------- classifier
def classify(f, e_win, m):
    """Integer classifier exactly as the RTL: returns (raw_label_code, distances)."""
    zq = [(int(f[i]) * int(m["A"][i])) >> int(m["SH"][i]) for i in range(N_FEAT)]
    d = [sum(abs(zq[i] - int(m["D"][c][i])) for i in range(N_FEAT)) for c in range(3)]
    if e_win < int(m["GATE_E"]):
        return SILENCE, d
    best = min(range(3), key=lambda c: (d[c], c))
    return (best if d[best] <= int(m["TAU"][best]) else UNKNOWN), d


class Decider:
    """Clap hold, clap repeat suppression and majority vote, counted in decisions."""

    def __init__(self, hold=HOLD_HOPS, repeat=REPEAT_HOPS, vote=VOTE):
        self.hold, self.repeat, self.vote = hold, repeat, vote
        self.since_clap = 255
        self.since_event = 255
        self.label = None                 # displayed label code, None = nothing yet
        self.hist = deque(maxlen=vote)

    def push(self, raw):
        """Returns (displayed label or None, clap_event, state) for one decision."""
        sc = min(self.since_clap + 1, 255)
        se = min(self.since_event + 1, 255)
        if raw == CLAP:
            event = se >= self.repeat
            self.since_event = 0 if event else se
            self.since_clap = 0
            self.label = CLAP
            self.hist.clear()
            return self.label, event, "clap"
        self.since_clap, self.since_event = sc, se
        if sc <= self.hold:
            return self.label, False, "tail"
        self.hist.append(raw)
        best, count = Counter(self.hist).most_common(1)[0]
        if count >= self.vote // 2 + 1:
            self.label = best
        return self.label, False, "vote"


# --------------------------------------------------------------------------- data / training
def load_int(path):
    """WAV -> int64 24-bit samples (board recordings are int32 with the low byte 0)."""
    fs, x = wavfile.read(path)
    if x.ndim == 2:
        x = x[:, 0]
    if fs != FS:
        raise ValueError(f"{path}: {fs} Hz, expected {FS} (record with fpga_audio.py)")
    if x.dtype == np.int32:
        return x.astype(np.int64) >> 8
    if x.dtype == np.int16:
        return x.astype(np.int64) << 8
    raise ValueError(f"{path}: unsupported sample type {x.dtype}")


def training_windows(s16, cls):
    """Same window choice as wav_pipeline (clap onsets / sliding texture windows),
    taken from s16 = to16(s24) of the whole file."""
    x = s16.astype(np.float64) / float(FULL16)
    return [np.round(w * FULL16).astype(np.int64) for w in wp.windows_for_class(x, cls)]


def build_features(root, quiet=False):
    data = {}
    for cls in CLASSES:
        per_file = {}
        for p in sorted((Path(root) / cls).glob("*.wav")):
            ws = training_windows(to16(load_int(p)), cls)
            per_file[p.name] = [window_features(w)[0] for w in ws]
            if not quiet:
                print(f"  {cls}/{p.name}: {len(ws)} window(s)")
        data[cls] = per_file
    return data


def quantize(mean, std, means, tau, gate):
    a = 1.0 / std
    A, SH = [], []
    for ai in a:
        sh = max(0, int(np.floor(np.log2(((1 << (A_BITS - 1)) - 1) / ai))) - Z_Q)
        A.append(int(round(ai * 2.0 ** (Z_Q + sh))))
        SH.append(sh)
    D = [[int(round((mean[i] * a[i] + means[c][i]) * 2 ** Z_Q)) for i in range(N_FEAT)]
         for c in range(3)]
    TAU = [int(round(t * 2 ** Z_Q)) for t in tau]
    GATE_E = int(round((gate * FULL16) ** 2 * NFR * N))     # E_win sums 22 overlapping frames
    return {"A": A, "SH": SH, "D": D, "TAU": TAU, "GATE_E": GATE_E}


def train(root, tau_scales, gate):
    data = build_features(root)
    vecs = {c: np.array([f for fs in data[c].values() for f in fs], dtype=np.float64)
            for c in CLASSES}
    allv = np.concatenate([vecs[c] for c in CLASSES])
    mean = allv.mean(axis=0)
    std = np.maximum(allv.std(axis=0), 1.0)
    means = np.stack([((vecs[c] - mean) / std).mean(axis=0) for c in CLASSES])
    tau = []
    for i, c in enumerate(CLASSES):
        d = np.abs((vecs[c] - mean) / std - means[i]).sum(axis=1)
        tau.append(tau_scales[c] * float(np.percentile(d, 95)))
    print(f"\nTrained on {len(allv)} windows:")
    for i, c in enumerate(CLASSES):
        print(f"  {c:14s}: {len(data[c])} files, {len(vecs[c])} windows, "
              f"tau={tau[i]:.2f} (scale {tau_scales[c]})")
    return {"mean": mean, "std": std, "means": means, "tau": np.array(tau), "gate": gate,
            "tau_scales": np.array([tau_scales[c] for c in CLASSES]),
            **quantize(mean, std, means, tau, gate)}


def save_model(model, path):
    np.savez(path, **{k: np.array(v) for k, v in model.items()})


def load_model(path):
    z = np.load(path, allow_pickle=False)
    m = {k: z[k] for k in z.files}
    m["A"] = [int(v) for v in m["A"]]
    m["SH"] = [int(v) for v in m["SH"]]
    m["D"] = [[int(v) for v in row] for row in m["D"]]
    m["TAU"] = [int(v) for v in m["TAU"]]
    m["GATE_E"] = int(m["GATE_E"])
    return m


# --------------------------------------------------------------------------- RTL files
def export_hw(m, model_name, out_dir=HW_DIR):
    """model_params.vh (model as Verilog functions) + mem/*.mem tables."""
    out_dir = Path(out_dir)
    (out_dir / "mem").mkdir(parents=True, exist_ok=True)

    def sv(width, v):
        return f"-{width}'sd{-v}" if v < 0 else f"{width}'sd{v}"

    lines = [
        "// Generated by fpga_hw_model.py -- do not edit by hand.",
        f"// model: {model_name}   gate={float(m['gate'])}   "
        f"tau_scales={[float(x) for x in np.round(m['tau_scales'], 3)]}",
        f"localparam [63:0] GATE_E = 64'd{m['GATE_E']};",
    ]
    for c in range(3):
        lines.append(f"localparam [31:0] TAU_{c} = 32'd{m['TAU'][c]};")
    lines.append("function signed [17:0] coef_a(input [5:0] i);\n  case (i)")
    lines += [f"    6'd{i}: coef_a = {sv(18, m['A'][i])};" for i in range(N_FEAT)]
    lines.append("    default: coef_a = 18'sd0;\n  endcase\nendfunction")
    lines.append("function [5:0] coef_sh(input [5:0] i);\n  case (i)")
    lines += [f"    6'd{i}: coef_sh = 6'd{m['SH'][i]};" for i in range(N_FEAT)]
    lines.append("    default: coef_sh = 6'd0;\n  endcase\nendfunction")
    lines.append("function signed [31:0] coef_d(input [1:0] c, input [5:0] i);\n  case ({c, i})")
    lines += [f"    {{2'd{c}, 6'd{i}}}: coef_d = {sv(32, m['D'][c][i])};"
              for c in range(3) for i in range(N_FEAT)]
    lines.append("    default: coef_d = 32'sd0;\n  endcase\nendfunction")
    (out_dir / "model_params.vh").write_text("\n".join(lines) + "\n")
    merged = ROOT / "fpga" / "merged" / "rtl"
    if merged.is_dir():                      # merged design uses the same model
        (merged / "model_params.vh").write_text("\n".join(lines) + "\n")
        print(f"exported {merged / 'model_params.vh'}")

    (out_dir / "mem" / "sc_hann_q15.mem").write_text("".join(f"{v:04x}\n" for v in HANN_Q15))
    (out_dir / "mem" / "sc_log2_q8.mem").write_text("".join(f"{v:03x}\n" for v in LOG2_LUT))
    print(f"exported {out_dir / 'model_params.vh'} and {out_dir / 'mem'}/*.mem")


def write_vectors(wav, seconds, m, out_dir):
    """Simulation input (24-bit samples) and the model's expected outputs."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    s = load_int(wav)[: int(seconds * FS) // HOP * HOP]
    (out_dir / "samples24.hex").write_text("".join(f"{int(v) & 0xFFFFFF:06x}\n" for v in s))
    frames = []
    dec = Decider()
    with open(out_dir / "decisions_model.txt", "w") as fd:
        for n, end, f, e_win in stream(s, frames):
            raw, d = classify(f, e_win, m)
            label, event, _ = dec.push(raw)
            disp = 7 if label is None else label
            fd.write(f"{n} {raw} {disp} {int(event)} {d[0]} {d[1]} {d[2]} {e_win} "
                     + " ".join(str(v) for v in f) + "\n")
    with open(out_dir / "frames_model.txt", "w") as ff:
        for k, (lb, le, zc, ef) in enumerate(frames):
            ff.write(f"{k} " + " ".join(str(v) for v in lb) + f" {le} {zc} {ef}\n")
    (out_dir / "n_samples.vh").write_text(f"localparam integer NSAMP = {len(s)};\n")
    print(f"{len(s)} samples ({len(s) / FS:.2f} s), {len(frames)} frames -> {out_dir}")


def compare(out_dir):
    out_dir = Path(out_dir)

    def rows(name):
        p = out_dir / name
        if not p.exists():
            raise SystemExit(f"missing {p} (run the simulation first)")
        return [list(map(int, line.split())) for line in p.read_text().split("\n") if line.strip()]

    fm, fr = rows("frames_model.txt"), rows("frames_rtl.txt")
    dm, dr = rows("decisions_model.txt"), rows("decisions_rtl.txt")
    print(f"frames: model {len(fm)}, rtl {len(fr)}; decisions: model {len(dm)}, rtl {len(dr)}")
    n = min(len(fm), len(fr))
    lb = np.array([abs(a - b) for x, y in zip(fm[:n], fr[:n]) for a, b in zip(x[1:17], y[1:17])])
    exact = [x[17:20] == y[17:20] for x, y in zip(fm[:n], fr[:n])]
    print(f"band logs: max |diff| = {lb.max() if len(lb) else 0} (1/256 octave), "
          f"{np.count_nonzero(lb)} of {len(lb)} differ (FFT IP rounding vs numpy)")
    print(f"energy log / zc / energy: {sum(exact)}/{n} frames exact")
    ok = True
    for x, y in zip(dm, dr):
        same = x[1:4] == y[1:4]
        dd = [abs(a - b) / 4096 for a, b in zip(x[4:7], y[4:7])]
        print(f"  decision {x[0]:3d}: raw {LABELS[x[1]]:13s}/{LABELS[y[1]] if y[1] < 5 else y[1]!s:13s} "
              f"disp {x[2]}/{y[2]} event {x[3]}/{y[3]}  |d diff| max {max(dd):.3f}  "
              f"{'OK' if same else 'MISMATCH'}")
        ok &= same and x[7] == y[7]
    if len(dm) != len(dr):
        ok = False
    print("RESULT:", "PASS (labels match)" if ok else "CHECK (see above)")


# --------------------------------------------------------------------------- reporting
def run_file(path, m, verbose=False):
    dec = Decider()
    shown = []
    last = None
    for n, end, f, e_win in stream(load_int(path)):
        raw, d = classify(f, e_win, m)
        label, event, state = dec.push(raw)
        t = end / FS
        rms = np.sqrt(e_win / (NFR * N)) / FULL16
        dd = " ".join(f"{v / 4096:6.2f}" for v in d)
        name = LABELS[label] if label is not None else "-"
        line = None
        if raw == CLAP and event:
            line = f"[{t:6.2f}s] clap EVENT    d=[{dd}] rms={rms:.4f}"
        elif verbose:
            line = f"[{t:6.2f}s] {name:12s} d=[{dd}] rms={rms:.4f} raw={LABELS[raw]} ({state})"
        elif label != last and raw != CLAP and label is not None:
            line = f"[{t:6.2f}s] {name:12s} d=[{dd}] rms={rms:.4f}"
        if line:
            print(line)
            shown.append("clap" if (raw == CLAP and event) else name)
        last = label
    return shown


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("train", help="train on data_board/ and export the RTL files")
    p.add_argument("root")
    p.add_argument("--tau-scale", type=float, default=2.0)
    for c in CLASSES:
        p.add_argument(f"--tau-scale-{c.replace('_', '-')}", dest=f"ts_{c}", type=float, default=None)
    p.add_argument("--gate", type=float, default=0.012, help="silence gate, RMS fraction of full scale")
    p.add_argument("--out", default="model_fpga.npz")
    p.add_argument("--hw-dir", default=str(HW_DIR))
    p = sub.add_parser("file", help="run the hardware model on one WAV")
    p.add_argument("wav")
    p.add_argument("--model", default="model_fpga.npz")
    p.add_argument("--verbose", action="store_true")
    p = sub.add_parser("eval", help="run the hardware model on every WAV in a folder")
    p.add_argument("folder")
    p.add_argument("--model", default="model_fpga.npz")
    p = sub.add_parser("vectors", help="write simulation input + expected output")
    p.add_argument("wav")
    p.add_argument("--seconds", type=float, default=3.0)
    p.add_argument("--model", default="model_fpga.npz")
    p.add_argument("--out", default=str(HW_DIR / "sim"))
    p = sub.add_parser("compare", help="compare simulation output with the model")
    p.add_argument("--dir", default=str(HW_DIR / "sim"))
    a = ap.parse_args()

    if a.cmd == "train":
        ts = {c: (getattr(a, f"ts_{c}") if getattr(a, f"ts_{c}") is not None else a.tau_scale)
              for c in CLASSES}
        m = train(a.root, ts, a.gate)
        save_model(m, a.out)
        print(f"saved {a.out}")
        export_hw(m, a.out, a.hw_dir)
    elif a.cmd == "file":
        run_file(a.wav, load_model(a.model), a.verbose)
    elif a.cmd == "eval":
        m = load_model(a.model)
        for p in sorted(Path(a.folder).rglob("*.wav")):
            print(f"== {p}")
            print(f"   -> {dict(Counter(run_file(p, m)))}")
    elif a.cmd == "vectors":
        write_vectors(a.wav, a.seconds, load_model(a.model), a.out)
    elif a.cmd == "compare":
        compare(a.dir)


if __name__ == "__main__":
    main()
