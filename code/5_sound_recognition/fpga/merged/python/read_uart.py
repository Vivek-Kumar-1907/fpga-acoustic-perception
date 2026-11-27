"""
Live view of the FPGA peak detector.

    pip install pyserial
    python read_uart.py COM5          (Windows; check Device Manager for the port)
    python read_uart.py /dev/ttyUSB1  (Linux)

Each FPGA line looks like
      445.3 Hz  bin   38  pow 00000063A1F2C4E8
and ends with SILENT when the peak power is below the threshold.
This script just adds the nearest note name and the power in dB so you can
tune the gain switches (sw[3:1]).

Direction lines (gcc_dir, only for loud frames) look like
    DIR lag +03.25 ang +16.8 pk 0.431 OK  sub
and are printed as they are, with a running median of the OK angles, which
is what the paper's known-angle test needs:  python read_uart.py COM5 --log run.csv
writes every DIR line to a CSV file as well.
"""
import math
import sys

import serial

NOTE_NAMES = ['C', 'C#', 'D', 'D#', 'E', 'F', 'F#', 'G', 'G#', 'A', 'A#', 'B']


def note_of(freq):
    midi = 69 + 12 * math.log2(freq / 440.0)
    n = round(midi)
    return f"{NOTE_NAMES[n % 12]}{n // 12 - 1}", 100 * (midi - n)


def parse_dir(raw):
    """'DIR lag +03.25 ang +16.8 pk 0.431 OK  sub' -> dict (angle None if invalid)."""
    p = raw.split()
    i = p.index
    ang = p[i("ang") + 1]
    return dict(lag=float(p[i("lag") + 1]),
                ang=None if "--" in ang else float(ang),
                pk=float(p[i("pk") + 1]),
                status=p[i("pk") + 2], mode=p[i("pk") + 3])


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    port = args[0] if args else "COM5"
    log = None
    if "--log" in sys.argv:
        log = open(sys.argv[sys.argv.index("--log") + 1], "w")
        log.write("lag,angle,pk,status,mode\n")
    oks = []
    with serial.Serial(port, 115200, timeout=1) as ser:
        print(f"listening on {port} ...")
        while True:
            raw = ser.readline().decode("ascii", errors="replace").rstrip()
            if not raw:
                continue
            if raw.startswith("DIR"):
                try:
                    d = parse_dir(raw)
                except (ValueError, IndexError):
                    print("?", raw)
                    continue
                if d["status"] == "OK" and d["ang"] is not None:
                    oks = (oks + [d["ang"]])[-9:]
                med = f"  (median of last {len(oks)} OK: {sorted(oks)[len(oks)//2]:+.1f} deg)" if oks else ""
                print(f"    {raw}{med}")
                if log:
                    log.write(f"{d['lag']},{'' if d['ang'] is None else d['ang']},{d['pk']},"
                              f"{d['status']},{d['mode']}\n")
                    log.flush()
                continue
            try:
                parts = raw.split()
                freq = float(parts[0])
                pw = int(parts[parts.index("pow") + 1], 16)
            except (ValueError, IndexError):
                print("?", raw)
                continue
            db = 10 * math.log10(pw) if pw > 0 else 0.0
            if raw.endswith("SILENT") or freq <= 0:
                print(f"{'(silent)':>10}            pow {db:5.1f} dB")
            else:
                name, cents = note_of(freq)
                print(f"{freq:8.1f} Hz  {name:>4} {cents:+5.0f} c   pow {db:5.1f} dB")


if __name__ == "__main__":
    main()
