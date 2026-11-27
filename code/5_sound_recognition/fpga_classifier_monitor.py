"""Show what the FPGA decides: sound classifier, and (merged design) notes + direction.

The board does ALL the computation. This script only reads its UART text
(115200 baud) and prints it like sound_monitor.py does:

    CLS <disp> <raw> <event> <d0> <d1> <d2> <ewin>     every 0.256 s (classifier)
    FEA <35 features in hex>                          (standalone classifier only)
    "  445.3 Hz  bin   38  pow ... [SILENT]"          (merged: note line, every 85 ms)
    "DIR lag +03.25 ang +16.8 pk 0.431 OK  sub"       (merged: direction line)

Works with both bitstreams: fpga/classifier (standalone) and fpga/merged.

Usage:
    python fpga_classifier_monitor.py                 label changes and clap events
    python fpga_classifier_monitor.py --verbose       every decision with distances
    python fpga_classifier_monitor.py --check-model   also re-run the classifier on the
                                                      board's features in Python and
                                                      flag any disagreement
    python fpga_classifier_monitor.py --log run.csv   save every decision
    python fpga_classifier_monitor.py --no-notes --no-dir   classifier only (merged design)
    python fpga_classifier_monitor.py --all-notes     print every note line, not only changes
Add --port /dev/ttyUSB1 if the port is not found automatically.
"""

import argparse
import time

LABELS = ["clap", "water_flow", "paper_crumble", "unknown", "silence"]
NOTE_NAMES = ["C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"]


def note_of(freq):
    import math
    midi = 69 + 12 * math.log2(freq / 440.0)
    n = round(midi)
    return f"{NOTE_NAMES[n % 12]}{n // 12 - 1}"


def find_port():
    from serial.tools import list_ports

    ports = list(list_ports.comports())
    for p in ports:
        if p.vid == 0x0403 and p.location and p.location.endswith(".1"):
            return p.device
    usb = sorted(p.device for p in ports if p.vid is not None)
    if usb:
        return usb[-1]
    raise SystemExit("No USB serial port found. Is the board connected? Use --port.")


def parse_cls(parts):
    disp = None if parts[1] == "-" else int(parts[1])
    return {
        "disp": disp, "raw": int(parts[2]), "event": parts[3] == "1",
        "d": [int(x, 16) / 4096 for x in parts[4:7]],
        "ewin": int(parts[7], 16),
    }


def to_signed48(v):
    return v - (1 << 48) if v & (1 << 47) else v


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=None)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--verbose", action="store_true")
    ap.add_argument("--check-model", action="store_true",
                    help="re-run classify() on the board's features (needs model_fpga.npz)")
    ap.add_argument("--model", default="model_fpga.npz")
    ap.add_argument("--log", default=None, help="CSV file for every decision")
    ap.add_argument("--no-notes", action="store_true", help="hide note lines (merged design)")
    ap.add_argument("--all-notes", action="store_true", help="print every note line")
    ap.add_argument("--no-dir", action="store_true", help="hide DIR lines (merged design)")
    a = ap.parse_args()

    import serial

    model = None
    if a.check_model:
        import fpga_hw_model as hm
        model = hm.load_model(a.model)

    port = a.port or find_port()
    ser = serial.Serial(port, a.baud, timeout=1)
    log = open(a.log, "w") if a.log else None
    if log:
        log.write("time_s,raw,shown,event,d_clap,d_water,d_paper,rms\n")
    print(f"Reading {port} at {a.baud} baud. The FPGA classifies; this only displays. Ctrl+C to stop.")

    t0 = time.time()
    last_shown = "start"
    last_note = None
    pending = None
    try:
        while True:
            line = ser.readline().decode("ascii", errors="replace").strip()
            if not line:
                continue
            parts = line.split()
            if parts[0] == "CLS" and len(parts) == 8:
                try:
                    pending = parse_cls(parts)
                except ValueError:
                    continue
                c = pending
                t = time.time() - t0
                rms = (c["ewin"] / (22 * 4096)) ** 0.5 / 32768
                shown = LABELS[c["disp"]] if c["disp"] is not None else "-"
                dd = " ".join(f"{x:6.2f}" for x in c["d"])
                if c["event"]:
                    print(f"[{t:7.2f}s] clap EVENT    d=[{dd}] rms={rms:.4f}")
                elif a.verbose:
                    print(f"[{t:7.2f}s] {shown:13s} d=[{dd}] rms={rms:.4f}  raw={LABELS[c['raw']]}")
                elif shown != last_shown and c["raw"] != 0 and c["disp"] is not None:
                    print(f"[{t:7.2f}s] {shown:13s} d=[{dd}] rms={rms:.4f}")
                last_shown = shown
                if log:
                    log.write(f"{t:.3f},{LABELS[c['raw']]},{shown},{int(c['event'])},"
                              f"{c['d'][0]:.3f},{c['d'][1]:.3f},{c['d'][2]:.3f},{rms:.5f}\n")
            elif parts[0] == "DIR":
                if not a.no_dir:
                    print(f"[{time.time() - t0:7.2f}s] {line}")
            elif len(parts) >= 2 and parts[1] == "Hz":
                if a.no_notes:
                    continue
                silent = parts[-1] == "SILENT"
                try:
                    name = "-" if silent else note_of(float(parts[0]))
                except ValueError:
                    continue
                if a.all_notes:
                    print(f"[{time.time() - t0:7.2f}s] note {name:4s} {line}")
                elif name != last_note:
                    if name != "-":
                        print(f"[{time.time() - t0:7.2f}s] note {name:4s} ({parts[0]} Hz)")
                    last_note = name
            elif parts[0] == "FEA" and len(parts) == 36 and model is not None and pending:
                f = [to_signed48(int(x, 16)) for x in parts[1:]]
                raw, d = hm.classify(f, pending["ewin"], model)
                hw = [round(x * 4096) for x in pending["d"]]
                if raw != pending["raw"] or d != hw:
                    print(f"  !! Python classify() gives {LABELS[raw]} d={d}, board {LABELS[pending['raw']]} d={hw}"
                          " (different model loaded on the board?)")
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        ser.close()
        if log:
            log.close()


if __name__ == "__main__":
    main()
