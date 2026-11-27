"""Read raw INMP441 audio streamed by the Boolean board (audio_stream_top.bit).

Packet format (sent continuously at 2 Mbaud, 8N1):
    0xA5 0x5A seq  then 128 samples x {lo, mid, hi}   24-bit signed, little endian
seq counts packets mod 256, so dropped packets are detected and reported.

Commands:
    python fpga_audio.py ports                         list serial ports
    python fpga_audio.py level                         live level meter (check the mic)
    python fpga_audio.py record out.wav --seconds 10   save a WAV file
    python fpga_audio.py record-class clap --seconds 15 [--root data_board]
                                                       save data_board/clap/clapNN.wav
    python fpga_audio.py live --model model_log.npz    classify on the PC (baseline)

Add --port /dev/ttyUSB1 if the board's UART is not found automatically.
"""

import argparse
import sys
import time
from pathlib import Path

import numpy as np

FS = 48_000
BAUD = 2_000_000
SAMPLES_PER_PKT = 128
PKT_LEN = 3 + 3 * SAMPLES_PER_PKT
HEADER = b"\xA5\x5A"
FULL_SCALE = float(1 << 23)
WARMUP_SECONDS = 0.2          # INMP441 output is not valid for ~85 ms after start


def find_port():
    """Pick the board's UART: FTDI interface 1 if present, otherwise the last ttyUSB."""
    from serial.tools import list_ports

    ports = list(list_ports.comports())
    ftdi = [p for p in ports if p.vid == 0x0403]
    for p in ftdi:
        if p.location and p.location.endswith(".1"):   # FT2232: if0 = JTAG, if1 = UART
            return p.device
    if ftdi:
        return sorted(p.device for p in ftdi)[-1]
    usb = sorted(p.device for p in ports if "USB" in p.device or "ACM" in p.device)
    if usb:
        return usb[-1]
    raise SystemExit("No serial port found. Is the board connected and switched on? Use --port.")


class BoardAudio:
    """Iterate over float64 sample blocks (full scale = 1.0) from the board."""

    def __init__(self, port=None, baud=BAUD):
        import serial

        self.port = port or find_port()
        try:
            self.ser = serial.Serial(self.port, baud, timeout=0.5)
        except serial.SerialException as exc:
            raise SystemExit(f"Could not open {self.port}: {exc}") from exc
        self.buf = bytearray()
        self.synced = False
        self.last_seq = None
        self.dropped_packets = 0
        self.resyncs = 0
        self.ser.reset_input_buffer()

    def close(self):
        self.ser.close()

    def _fill(self, n):
        while len(self.buf) < n:
            chunk = self.ser.read(max(4096, self.ser.in_waiting))
            if not chunk:
                raise SystemExit(
                    f"No data from {self.port}. Is audio_stream_top.bit programmed, "
                    "and is this the UART port (not JTAG)?"
                )
            self.buf += chunk

    def _sync(self):
        """Find a header that is followed by another header one packet later."""
        while True:
            self._fill(2 * PKT_LEN + 2)
            i = self.buf.find(HEADER)
            if i < 0:
                del self.buf[:-1]
                continue
            self._fill(i + PKT_LEN + 2)
            if self.buf[i + PKT_LEN:i + PKT_LEN + 2] == HEADER:
                del self.buf[:i]
                self.synced = True
                self.last_seq = None
                return
            del self.buf[:i + 1]

    def packets(self):
        while True:
            if not self.synced:
                self._sync()
            self._fill(PKT_LEN)
            if self.buf[:2] != HEADER:
                self.synced = False
                self.resyncs += 1
                continue
            seq = self.buf[2]
            if self.last_seq is not None:
                gap = (seq - self.last_seq - 1) % 256
                self.dropped_packets += gap
            self.last_seq = seq
            raw = np.frombuffer(bytes(self.buf[3:PKT_LEN]), dtype=np.uint8).reshape(-1, 3)
            del self.buf[:PKT_LEN]
            v = (raw[:, 0].astype(np.int32)
                 | (raw[:, 1].astype(np.int32) << 8)
                 | (raw[:, 2].astype(np.int32) << 16))
            v = np.where(v & 0x800000, v - (1 << 24), v)
            yield v

    def blocks(self, block_len):
        """Yield int32 sample blocks of exactly block_len, after the mic warm-up."""
        pending = []
        have = 0
        skip = int(WARMUP_SECONDS * FS)
        for pkt in self.packets():
            if skip > 0:
                drop = min(skip, len(pkt))
                pkt = pkt[drop:]
                skip -= drop
                if len(pkt) == 0:
                    continue
            pending.append(pkt)
            have += len(pkt)
            while have >= block_len:
                allv = np.concatenate(pending)
                yield allv[:block_len]
                rest = allv[block_len:]
                pending = [rest] if len(rest) else []
                have = len(rest)

    def status(self):
        return f"dropped packets={self.dropped_packets}  resyncs={self.resyncs}"


def to_float(v):
    return v.astype(np.float64) / FULL_SCALE


# --------------------------------------------------------------------------- commands
def cmd_ports(_args):
    from serial.tools import list_ports

    for p in list_ports.comports():
        if p.vid is None:          # skip the motherboard's /dev/ttyS* entries
            continue
        vid = f"{p.vid:04x}:{p.pid:04x}" if p.vid is not None else "-"
        print(f"{p.device:16s} {vid:10s} loc={p.location}  {p.description}")
    try:
        print("auto-selected:", find_port())
    except SystemExit as exc:
        print(exc)


def cmd_level(args):
    board = BoardAudio(args.port)
    print(f"Reading {board.port} at {BAUD} baud. Ctrl+C to stop.")
    try:
        for block in board.blocks(FS // 10):
            x = to_float(block)
            x = x - x.mean()
            rms = float(np.sqrt(np.mean(x ** 2))) + 1e-12
            peak = float(np.max(np.abs(x))) + 1e-12
            db = 20 * np.log10(rms)
            bar = "#" * int(max(0, (db + 90) / 2))
            print(f"\rrms {db:6.1f} dBFS  peak {20*np.log10(peak):6.1f} dBFS  "
                  f"{bar:<45s} {board.status()}", end="", flush=True)
    except KeyboardInterrupt:
        print()
    finally:
        board.close()


def record(port, seconds):
    board = BoardAudio(port)
    n = int(seconds * FS)
    print(f"Recording {seconds:g} s from {board.port} ...", flush=True)
    t0 = time.time()
    try:
        block = next(board.blocks(n))
    finally:
        board.close()
    print(f"done in {time.time() - t0:.1f} s, {board.status()}")
    if board.dropped_packets:
        print("WARNING: packets were dropped; the WAV has gaps. Close other programs "
              "using the port and try again.")
    return block


def write_wav(path, samples):
    from scipy.io import wavfile

    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    wavfile.write(str(path), FS, (samples.astype(np.int32) << 8))   # 24-bit in int32
    x = to_float(samples)
    x = x - x.mean()
    print(f"saved {path}  ({len(samples)/FS:.2f} s, rms {20*np.log10(np.sqrt(np.mean(x**2))+1e-12):.1f} dBFS, "
          f"peak {20*np.log10(np.max(np.abs(x))+1e-12):.1f} dBFS)")


def cmd_record(args):
    write_wav(args.out, record(args.port, args.seconds))


def cmd_record_class(args):
    folder = Path(args.root) / args.cls
    folder.mkdir(parents=True, exist_ok=True)
    k = 1
    while (folder / f"{args.cls}{k:02d}.wav").exists():
        k += 1
    out = folder / f"{args.cls}{k:02d}.wav"
    if args.countdown:
        for s in range(args.countdown, 0, -1):
            print(f"starting in {s} ...", flush=True)
            time.sleep(1)
    write_wav(out, record(args.port, args.seconds))


def cmd_live(args):
    import sound_monitor as sm

    model = sm.load_model(args.model)
    board = BoardAudio(args.port)
    hop = int(sm.HOP * FS)
    print(f"Classifying audio from {board.port} with {args.model}. Ctrl+C to stop.")

    def chunks():
        for block in board.blocks(hop):
            yield to_float(block)

    try:
        sm.report(sm.Monitor(model, args.gate), chunks(), args.verbose,
                  clap_hold=args.clap_hold, vote=args.vote)
    except KeyboardInterrupt:
        print(f"\nStopped. {board.status()}")
    finally:
        board.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--port", default=None, help="serial port, e.g. /dev/ttyUSB1")
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("ports", help="list serial ports")
    sub.add_parser("level", parents=[common], help="live level meter")

    p = sub.add_parser("record", parents=[common], help="record a WAV file")
    p.add_argument("out")
    p.add_argument("--seconds", type=float, default=10.0)

    p = sub.add_parser("record-class", parents=[common], help="record the next numbered WAV for a class")
    p.add_argument("cls", metavar="class")
    p.add_argument("--seconds", type=float, default=15.0)
    p.add_argument("--root", default="data_board")
    p.add_argument("--countdown", type=int, default=3)

    p = sub.add_parser("live", parents=[common], help="classify board audio on the PC")
    p.add_argument("--model", default="model_log.npz")
    p.add_argument("--gate", type=float, default=0.005)
    p.add_argument("--verbose", action="store_true")
    p.add_argument("--clap-hold", type=float, default=1.5,
                   help="seconds after a clap in which other labels are ignored (0 = off)")
    p.add_argument("--vote", type=int, default=3, help="majority vote length (1 = off)")

    args = ap.parse_args()
    {"ports": cmd_ports, "level": cmd_level, "record": cmd_record,
     "record-class": cmd_record_class, "live": cmd_live}[args.cmd](args)


if __name__ == "__main__":
    main()
