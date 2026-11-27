"""Desktop dashboard for the merged FPGA design (a window, no browser).

Shows the same information as `python fpga_classifier_monitor.py --verbose`, organised:
  * current sound class (+ raw label, clap events, clap counter)
  * current musical note (+ frequency, recent notes)
  * direction (dial with the angle, lag, peak, status, mode)
  * classifier detail: distance to each class vs its threshold, loudness vs the silence gate
  * tables: every classifier decision (time, shown, raw, distances, rms, event),
    note changes + direction lines, and the raw UART text

The board does all the computation; this only reads its UART text (115200 baud):
    "  445.3 Hz  bin   38  pow 00000063A1F2C4E8"          note line
    "DIR lag +03.25 ang +16.8 pk 0.431 OK  sub"            direction line
    "CLS <disp> <raw> <event> <d0> <d1> <d2> <ewin>"       classifier decision (0.256 s)

Needs: pyserial (already used by the monitor) and Tkinter (part of Python; on Ubuntu,
if "No module named tkinter": sudo apt install python3-tk).

Usage (from 5_sound_recognition/, close fpga_classifier_monitor.py first - one program per port):
    python fpga_dashboard.py                        auto-detect the board (like the monitor)
    python fpga_dashboard.py --port /dev/ttyUSB1
    python fpga_dashboard.py --demo                 synthetic data, no board
    python fpga_dashboard.py --replay dashboard_logs/<session>/uart_raw.txt

Logs go to dashboard_logs/<date_time>/: uart_raw.txt (every UART line, replayable with --replay)
and decisions.csv (same columns as the monitor's --log).
"""

import argparse
import math
import queue
import random
import sys
import threading
import time
from collections import deque
from pathlib import Path

HERE = Path(__file__).resolve().parent

LABELS = ["clap", "water_flow", "paper_crumble", "unknown", "silence"]
NICE = {"clap": "CLAP", "water_flow": "WATER FLOW", "paper_crumble": "PAPER", "unknown": "UNKNOWN",
        "silence": "SILENCE", "other": "OTHER", "-": "—"}
SHORT = {"clap": "Clap", "water_flow": "Water", "paper_crumble": "Paper", "unknown": "Unknown",
         "silence": "Silence", "other": "Other", "-": "—"}
NOTE_NAMES = ["C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"]
DIR_STATUS = {"OK": "valid", "OUT": "peak outside range", "INV": "lag too long",
              "AMB": "two similar peaks", "FEW": "too few strong bins", "LOW": "weak correlation"}

# colours (dark theme)
BG, PANEL, PANEL2, LINE = "#101318", "#181c23", "#20262f", "#2c333e"
TEXT, MUTED, ACCENT = "#e8ecf1", "#8a94a3", "#4fb3ff"
OK_C, WARN_C, BAD_C = "#3ccf8e", "#f5b54a", "#ff6b6b"
CLASS_C = {"clap": "#ff8a3d", "water_flow": "#3aa0ff", "paper_crumble": "#47c97a",
           "unknown": "#b07cff", "silence": "#6b7480", "other": "#b07cff", "-": "#6b7480"}


# --------------------------------------------------------------------------- parsing
def note_of(freq):
    midi = 69 + 12 * math.log2(freq / 440.0)
    n = round(midi)
    return f"{NOTE_NAMES[n % 12]}{n // 12 - 1}", 100 * (midi - n)


def parse_line(line):
    """One UART line -> dict, or None if it is not one of the three line types."""
    p = line.split()
    if not p:
        return None
    if p[0] == "CLS" and len(p) == 8:
        try:
            disp = None if p[1] == "-" else int(p[1])
            raw = int(p[2])
            d = [int(x, 16) / 4096 for x in p[4:7]]
            ewin = int(p[7], 16)
        except ValueError:
            return None
        if raw > 4 or (disp is not None and disp > 4):
            return None
        return {"type": "cls", "shown": LABELS[disp] if disp is not None else "-",
                "raw": LABELS[raw], "event": p[3] == "1", "d": d,
                "rms": (ewin / (22 * 4096)) ** 0.5 / 32768}
    if p[0] == "DIR":
        try:
            i = p.index
            ang = p[i("ang") + 1]
            k = i("pk")
            return {"type": "dir", "lag": float(p[i("lag") + 1]),
                    "ang": None if "--" in ang else float(ang), "pk": float(p[k + 1]),
                    "status": p[k + 2], "mode": p[k + 3] if len(p) > k + 3 else ""}
        except (ValueError, IndexError):
            return None
    if len(p) >= 2 and p[1] == "Hz":
        try:
            freq = float(p[0])
            pw = int(p[p.index("pow") + 1], 16)
        except (ValueError, IndexError):
            return None
        silent = p[-1] == "SILENT" or freq <= 0
        ev = {"type": "note", "freq": freq, "silent": silent, "name": None, "cents": 0.0,
              "db": 10 * math.log10(pw) if pw > 0 else 0.0}
        if not silent:
            ev["name"], ev["cents"] = note_of(freq)
        return ev
    return None


def load_thresholds(path):
    tau, gate = [76.03, 23.94, 44.68], 0.012
    try:
        import numpy as np
        z = np.load(path)
        tau, gate = [float(x) for x in z["tau"]], float(z["gate"])
    except Exception:
        pass
    return tau, gate


# --------------------------------------------------------------------------- line sources
def find_port():
    from serial.tools import list_ports
    ports = list(list_ports.comports())
    for p in ports:
        if p.vid == 0x0403 and p.location and p.location.endswith(".1"):
            return p.device
    usb = sorted(p.device for p in ports if p.vid is not None)
    return usb[-1] if usb else None


def src_serial(q, port, baud):
    try:
        import serial
    except ImportError:
        q.put(("status", "pyserial missing: pip install pyserial", False))
        return
    while True:
        dev = port or find_port()
        if not dev:
            q.put(("status", "No USB serial port found - board connected? (use --port)", False))
            time.sleep(2)
            continue
        try:
            ser = serial.Serial(dev, baud, timeout=0.5)
        except Exception as e:
            q.put(("status", f"Cannot open {dev}: {e}", False))
            time.sleep(2)
            continue
        q.put(("status", f"{dev} @ {baud} baud", True))
        try:
            while True:
                b = ser.readline()
                if b:
                    q.put(("line", b.decode("ascii", errors="replace").strip()))
        except Exception as e:
            q.put(("status", f"{dev} lost ({e}) - retrying", False))
            try:
                ser.close()
            except Exception:
                pass
            time.sleep(1)


def src_replay(q, path, speed):
    lines = Path(path).read_text(errors="replace").splitlines()
    q.put(("status", f"Replay: {Path(path).name}", True))
    prev = None
    for l in lines:
        if "\t" in l:
            ts, l = l.split("\t", 1)
            try:
                ts = float(ts)
                if prev is not None:
                    time.sleep(max(0.0, (ts - prev) / speed))
                prev = ts
            except ValueError:
                pass
        else:
            time.sleep(0.03 / speed)
        q.put(("line", l.strip()))
    q.put(("status", f"Replay finished: {Path(path).name}", False))


def demo_lines():
    """Endless synthetic UART text in the board's formats (for trying the window without a board)."""
    melody = [440.0, 493.9, 523.3, 587.3, 659.3, 587.3, 523.3, 493.9, 392.0, 329.6, 261.6, 0, 0]
    scene = ["silence", "clap", "silence", "paper_crumble", "water_flow", "silence", "clap", "unknown"]
    t, si, s_left, last_cls, since_event, disp = 0.0, 0, 0, -1, 99, 4
    while True:
        t += 0.085
        out = []
        f = melody[int(t / 0.7) % len(melody)]
        if f:
            fb = round(f * 4096 / 48000)
            out.append(f"{(fb * 3750 + 16) // 32 / 10:7.1f} Hz  bin {fb:4d}  pow {random.randint(2**34, 2**38):016X}")
            ang = max(-75, min(75, 40 * math.sin(t / 6) + random.gauss(0, 3)))
            lag = 0.08 * 48000 / 343 * math.sin(math.radians(ang))
            st = random.choice(["OK", "OK", "OK", "LOW", "AMB"])
            out.append(f"DIR lag {lag:+06.2f} ang {ang:+05.1f} pk {random.uniform(0.3, 0.8):.3f} {st:3s} sub")
        else:
            out.append(f"   82.0 Hz  bin    7  pow {random.randint(2**20, 2**24):016X}  SILENT")
        if int(t / 0.256) != last_cls:
            last_cls = int(t / 0.256)
            if s_left <= 0:
                si = (si + 1) % len(scene)
                s_left = {"clap": 3, "silence": 10, "unknown": 5}.get(scene[si], 14)
            s_left -= 1
            raw = LABELS.index(scene[si])
            if random.random() < 0.12:
                raw = random.choice([1, 2, 3, 4])
            since_event += 1
            ev = 0
            if raw == 0 and since_event >= 4:
                ev, since_event = 1, 0
            disp = raw if raw in (0, 4) or disp == raw or random.random() < 0.5 else disp
            d = [random.uniform(10, 120) for _ in range(3)]
            if raw < 3:
                d[raw] = random.uniform(5, [70, 22, 40][raw])
            e = int((0.004 if raw == 4 else random.uniform(0.015, 0.2)) ** 2 * 32768 ** 2 * 22 * 4096)
            out.append(f"CLS {disp} {raw} {ev} " + " ".join(f"{int(x * 4096):08X}" for x in d) + f" {e:016X}")
        yield 0.085, out


def src_demo(q):
    q.put(("status", "DEMO - synthetic data, no board", True))
    for dt, lines in demo_lines():
        time.sleep(dt)
        for l in lines:
            q.put(("line", l))


def median(xs):
    if not xs:
        return None
    s = sorted(xs)
    return s[len(s) // 2] if len(s) % 2 else 0.5 * (s[len(s) // 2 - 1] + s[len(s) // 2])


# --------------------------------------------------------------------------- the window
class App:
    MAX_ROWS = 800

    def __init__(self, tk, ttk, q, out_dir, tau, gate):
        self.tk, self.ttk, self.q = tk, ttk, q
        self.out_dir, self.tau, self.gate = out_dir, tau, gate
        self.t0 = time.time()
        self.claps = 0
        self.last_note = None
        self.last_cls_t = 0.0
        self.last_note_t = 0.0
        self.last_dir_t = 0.0
        self.oks = deque(maxlen=9)
        self.notes_recent = deque(maxlen=12)
        self.n_lines = 0
        self.rate_t, self.rate_n = time.time(), 0
        self.raw_f = open(out_dir / "uart_raw.txt", "w", buffering=1)
        self.dec_f = open(out_dir / "decisions.csv", "w", buffering=1)
        self.dec_f.write("time_s,raw,shown,event,d_clap,d_water,d_paper,rms\n")
        self.flash_until = 0.0

        r = self.root = tk.Tk()
        r.title("FPGA Acoustic Perception - Team 12")
        r.configure(bg=BG)
        sw, sh = r.winfo_screenwidth(), r.winfo_screenheight()
        r.geometry(f"{max(1000, min(1320, sw - 40))}x{max(680, min(860, sh - 80))}")
        r.minsize(1000, 700)
        self.f_big = ("Helvetica", 44, "bold")
        self.f_mid = ("Helvetica", 16, "bold")
        self.f_txt = ("Helvetica", 11)
        self.f_small = ("Helvetica", 10)
        self.f_head = ("Helvetica", 10, "bold")
        self.f_mono = ("DejaVu Sans Mono", 10) if sys.platform.startswith("linux") else ("Consolas", 10)

        st = ttk.Style(r)
        st.theme_use("clam")
        st.configure("Treeview", background=PANEL, fieldbackground=PANEL, foreground=TEXT,
                     rowheight=22, borderwidth=0, font=self.f_mono)
        st.configure("Treeview.Heading", background=PANEL2, foreground=MUTED, relief="flat", font=self.f_head)
        st.map("Treeview", background=[("selected", "#2b4560")])
        st.map("Treeview.Heading", background=[("active", LINE)])
        st.configure("TNotebook", background=BG, borderwidth=0)
        st.configure("TNotebook.Tab", background=PANEL2, foreground=MUTED, padding=(14, 6), font=self.f_head)
        st.map("TNotebook.Tab", background=[("selected", PANEL)], foreground=[("selected", TEXT)])
        st.configure("Vertical.TScrollbar", background=PANEL2, troughcolor=PANEL, bordercolor=PANEL, arrowcolor=MUTED)

        self._build_header()
        top = tk.Frame(r, bg=BG)
        top.pack(fill="x", padx=12, pady=(4, 6))
        for i in range(3):
            top.columnconfigure(i, weight=1, uniform="c")
        self._build_class_card(top).grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        self._build_note_card(top).grid(row=0, column=1, sticky="nsew", padx=6)
        self._build_dir_card(top).grid(row=0, column=2, sticky="nsew", padx=(6, 0))
        self._build_tabs()

        r.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.after(50, self.poll)

    # ---------------- layout helpers
    def card(self, parent, title):
        tk = self.tk
        f = tk.Frame(parent, bg=PANEL, highlightbackground=LINE, highlightthickness=1)
        h = tk.Frame(f, bg=PANEL)
        h.pack(fill="x", padx=14, pady=(10, 0))
        tk.Label(h, text=title.upper(), bg=PANEL, fg=MUTED, font=self.f_head).pack(side="left")
        f.head = h
        return f

    def lbl(self, parent, text="", fg=TEXT, font=None, bg=PANEL, **kw):
        return self.tk.Label(parent, text=text, fg=fg, bg=bg, font=font or self.f_txt, **kw)

    def btn(self, parent, text, cmd, bg=PANEL2, fg=TEXT, **kw):
        return self.tk.Button(parent, text=text, command=cmd, bg=bg, fg=fg, activebackground=LINE,
                              activeforeground=TEXT, relief="flat", bd=0, padx=12, pady=6,
                              highlightthickness=0, takefocus=0, font=self.f_txt, cursor="hand2", **kw)

    def _build_header(self):
        tk = self.tk
        h = tk.Frame(self.root, bg=BG)
        h.pack(fill="x", padx=14, pady=(10, 4))
        tk.Label(h, text="FPGA Acoustic Perception", bg=BG, fg=TEXT, font=("Helvetica", 15, "bold")).pack(side="left")
        tk.Label(h, text="   Boolean Board · note · sound class · direction", bg=BG, fg=MUTED,
                 font=self.f_txt).pack(side="left")
        self.rate_l = tk.Label(h, text="", bg=BG, fg=MUTED, font=self.f_small)
        self.rate_l.pack(side="right")
        self.clock_l = tk.Label(h, text="0.0 s", bg=BG, fg=MUTED, font=self.f_small)
        self.clock_l.pack(side="right", padx=14)
        self.status_l = tk.Label(h, text="connecting…", bg=BG, fg=MUTED, font=self.f_small)
        self.status_l.pack(side="right")
        self.dot = tk.Canvas(h, width=12, height=12, bg=BG, highlightthickness=0)
        self.dot_id = self.dot.create_oval(2, 2, 11, 11, fill=BAD_C, outline="")
        self.dot.pack(side="right", padx=6)

    def _build_class_card(self, parent):
        tk = self.tk
        f = self.card(parent, "Sound class")
        self.claps_l = self.lbl(f.head, "claps 0", fg=MUTED, font=self.f_head)
        self.claps_l.pack(side="right")
        self.cls_big = self.lbl(f, "—", fg=MUTED, font=self.f_big)
        self.cls_big.pack(anchor="w", padx=14)
        self.cls_sub = self.lbl(f, "raw: –", fg=MUTED)
        self.cls_sub.pack(anchor="w", padx=14)
        self.cv_cls = tk.Canvas(f, width=380, height=118, bg=PANEL, highlightthickness=0)
        self.cv_cls.pack(fill="x", padx=14, pady=(8, 12))
        c = self.cv_cls
        c.create_text(0, 6, text="distance / threshold   (bar inside the line = match)", anchor="w",
                      fill=MUTED, font=self.f_small)
        self.bars = []
        x0, x1 = 66, 320
        for i, lab in enumerate(["clap", "water_flow", "paper_crumble"]):
            y = 24 + i * 22
            c.create_text(0, y + 6, text=SHORT[lab], anchor="w", fill=TEXT, font=self.f_small)
            c.create_rectangle(x0, y, x1, y + 12, fill=PANEL2, outline="")
            bar = c.create_rectangle(x0, y, x0, y + 12, fill=CLASS_C[lab], outline="")
            mid = x0 + (x1 - x0) / 2
            c.create_line(mid, y - 3, mid, y + 15, fill=TEXT)
            val = c.create_text(x1 + 8, y + 6, text="–", anchor="w", fill=TEXT, font=self.f_mono)
            self.bars.append((bar, val))
        y = 24 + 3 * 22 + 6
        c.create_text(0, y + 6, text="RMS", anchor="w", fill=TEXT, font=self.f_small)
        c.create_rectangle(x0, y, x1, y + 12, fill=PANEL2, outline="")
        self.rms_bar = c.create_rectangle(x0, y, x0, y + 12, fill=OK_C, outline="")
        gx = x0 + (x1 - x0) * self._rms_frac(self.gate)
        c.create_line(gx, y - 3, gx, y + 15, fill=TEXT)
        c.create_text(gx, y + 22, text=f"gate {self.gate}", fill=MUTED, font=self.f_small)
        self.rms_val = c.create_text(x1 + 8, y + 6, text="–", anchor="w", fill=TEXT, font=self.f_mono)
        self.bar_x = (x0, x1)
        self.cls_card = f
        return f

    @staticmethod
    def _rms_frac(v):
        return min(1.0, math.sqrt(max(v, 0) / 0.1))       # sqrt scale, full bar = rms 0.1

    def _build_note_card(self, parent):
        tk = self.tk
        f = self.card(parent, "Musical note")
        self.note_big = self.lbl(f, "—", fg=MUTED, font=self.f_big)
        self.note_big.pack(anchor="w", padx=14)
        self.note_sub = self.lbl(f, "waiting for note lines…", fg=MUTED)
        self.note_sub.pack(anchor="w", padx=14)
        self.cv_cents = tk.Canvas(f, width=380, height=40, bg=PANEL, highlightthickness=0)
        self.cv_cents.pack(fill="x", padx=14, pady=(10, 0))
        c = self.cv_cents
        c.create_rectangle(0, 8, 340, 20, fill=PANEL2, outline="")
        c.create_line(170, 4, 170, 24, fill=MUTED)
        c.create_text(0, 32, text="−50 ¢", anchor="w", fill=MUTED, font=self.f_small)
        c.create_text(340, 32, text="+50 ¢", anchor="e", fill=MUTED, font=self.f_small)
        self.cents_dot = c.create_oval(164, 8, 176, 20, fill=MUTED, outline="")
        self.cents_txt = c.create_text(170, 32, text="", fill=MUTED, font=self.f_small)
        self.lbl(f, "recent notes", fg=MUTED, font=self.f_small).pack(anchor="w", padx=14, pady=(6, 0))
        self.note_hist = self.lbl(f, "", fg=TEXT, font=self.f_mono, justify="left", wraplength=360)
        self.note_hist.pack(anchor="w", padx=14, pady=(0, 12))
        self.note_card = f
        return f

    def _build_dir_card(self, parent):
        tk = self.tk
        f = self.card(parent, "Direction")
        self.dir_mode = self.lbl(f.head, "", fg=MUTED, font=self.f_head)
        self.dir_mode.pack(side="right")
        W, H = 380, 170
        self.cv_dir = c = tk.Canvas(f, width=W, height=H, bg=PANEL, highlightthickness=0)
        c.pack(padx=14, pady=(4, 0))
        self.dcx, self.dcy, self.dr = W / 2, H - 22, 120
        cx, cy, r = self.dcx, self.dcy, self.dr
        c.create_arc(cx - r, cy - r, cx + r, cy + r, start=0, extent=180, style="arc", outline=LINE, width=12)
        for a in range(-90, 91, 15):
            big = a % 45 == 0
            x1, y1 = self._pt(a, r - 10)
            x2, y2 = self._pt(a, r - (22 if big else 16))
            c.create_line(x1, y1, x2, y2, fill=MUTED, width=2 if big else 1)
            if big:
                tx, ty = self._pt(a, r + 12)
                c.create_text(tx, ty, text=f"{a:+d}°" if a else "0°", fill=MUTED, font=self.f_small)
        c.create_text(cx - r, cy + 14, text="mic3 side", fill=MUTED, font=self.f_small)
        c.create_text(cx + r, cy + 14, text="mic2 side", fill=MUTED, font=self.f_small)
        c.create_rectangle(cx - 22, cy - 5, cx + 22, cy + 5, fill=PANEL2, outline=LINE)
        self.trail = [c.create_oval(0, 0, 0, 0, fill=ACCENT, outline="", state="hidden") for _ in range(12)]
        self.needle = c.create_line(cx, cy, cx, cy - r + 26, fill=WARN_C, width=4, capstyle="round", state="hidden")
        c.create_oval(cx - 6, cy - 6, cx + 6, cy + 6, fill=WARN_C, outline="")
        row = tk.Frame(f, bg=PANEL)
        row.pack(fill="x", padx=14, pady=(2, 12))
        self.dir_big = self.lbl(row, "—°", fg=MUTED, font=("Helvetica", 30, "bold"))
        self.dir_big.pack(side="left")
        self.dir_info = self.lbl(row, "status –\nmedian (9 OK) –\nlag – · peak –", fg=MUTED,
                                 font=self.f_small, justify="right")
        self.dir_info.pack(side="right")
        self.dir_card = f
        return f

    def _pt(self, a, r):
        t = math.radians(a)
        return self.dcx + r * math.sin(t), self.dcy - r * math.cos(t)

    def _table(self, parent, cols):
        tk, ttk = self.tk, self.ttk
        fr = tk.Frame(parent, bg=PANEL)
        ids = [f"c{i}" for i in range(len(cols))]
        tv = ttk.Treeview(fr, columns=ids, show="headings")
        for cid, (name, width, anchor) in zip(ids, cols):
            tv.heading(cid, text=name)
            tv.column(cid, width=width, anchor=anchor, stretch=True)
        sb = ttk.Scrollbar(fr, orient="vertical", command=tv.yview)
        tv.configure(yscrollcommand=sb.set)
        tv.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")
        for lab, col in CLASS_C.items():
            tv.tag_configure(lab, foreground=col)
        tv.tag_configure("event", foreground="#ffffff", background="#5a3216")
        tv.tag_configure("muted", foreground=MUTED)
        tv.tag_configure("ok", foreground=ACCENT)
        tv.tag_configure("warn", foreground=WARN_C)
        tv.tag_configure("note", foreground=OK_C)
        return fr, tv

    def _build_tabs(self):
        tk, ttk = self.tk, self.ttk
        nb = ttk.Notebook(self.root)
        nb.pack(fill="both", expand=True, padx=12, pady=(0, 6))

        # decisions table (what --verbose prints)
        fr, self.tv_dec = self._table(nb, [("Time (s)", 80, "e"), ("Shown", 120, "w"), ("Raw", 120, "w"),
                                           ("d clap", 80, "e"), ("d water", 80, "e"), ("d paper", 80, "e"),
                                           ("RMS", 80, "e"), ("Event", 110, "w")])
        nb.add(fr, text="Classifier decisions")
        # notes + direction
        fr, self.tv_ev = self._table(nb, [("Time (s)", 80, "e"), ("Type", 90, "w"), ("Value", 120, "w"),
                                          ("Details", 520, "w")])
        nb.add(fr, text="Notes & direction")
        # raw text
        fr = tk.Frame(nb, bg=PANEL)
        self.raw_txt = tk.Text(fr, bg=PANEL, fg="#b8c2cf", font=self.f_mono, relief="flat", bd=0,
                               insertbackground=TEXT, wrap="none", height=10)
        sb = ttk.Scrollbar(fr, orient="vertical", command=self.raw_txt.yview)
        self.raw_txt.configure(yscrollcommand=sb.set)
        self.raw_txt.pack(side="left", fill="both", expand=True, padx=(8, 0), pady=6)
        sb.pack(side="right", fill="y")
        self.raw_txt.tag_configure("c", foreground=CLASS_C["clap"])
        self.raw_txt.tag_configure("d", foreground=ACCENT)
        self.raw_txt.tag_configure("n", foreground=MUTED)
        nb.add(fr, text="Raw UART")

        bar = tk.Frame(self.root, bg=BG)
        bar.pack(fill="x", padx=12, pady=(0, 10))
        self.autoscroll = tk.BooleanVar(value=True)
        tk.Checkbutton(bar, text="Auto-scroll", variable=self.autoscroll, bg=BG, fg=MUTED, selectcolor=PANEL2,
                       activebackground=BG, activeforeground=TEXT, highlightthickness=0, takefocus=0,
                       font=self.f_small).pack(side="left")
        self.only_changes = tk.BooleanVar(value=False)
        tk.Checkbutton(bar, text="Only label changes", variable=self.only_changes, bg=BG, fg=MUTED,
                       selectcolor=PANEL2, activebackground=BG, activeforeground=TEXT, highlightthickness=0,
                       takefocus=0, font=self.f_small).pack(side="left", padx=10)
        self.btn(bar, "Clear tables", self.clear_tables).pack(side="left", padx=6)
        self.lbl(bar, f"logging to {self.out_dir}", fg=MUTED, bg=BG, font=self.f_small).pack(side="right")

    # ---------------- data in
    def now(self):
        return time.time() - self.t0

    def poll(self):
        n = 0
        try:
            while n < 400:
                item = self.q.get_nowait()
                n += 1
                if item[0] == "status":
                    self.status_l.configure(text=item[1], fg=TEXT if item[2] else BAD_C)
                    self.dot.itemconfigure(self.dot_id, fill=OK_C if item[2] else BAD_C)
                else:
                    self.handle(item[1])
        except queue.Empty:
            pass
        self.tick()
        self.root.after(50, self.poll)

    def handle(self, line):
        if not line:
            return
        t = self.now()
        self.n_lines += 1
        self.rate_n += 1
        self.raw_f.write(f"{t:.3f}\t{line}\n")
        ev = parse_line(line)
        self.raw_append(line, ev)
        if ev is None:
            return
        if ev["type"] == "cls":
            self.on_cls(t, ev)
        elif ev["type"] == "note":
            self.on_note(t, ev)
        else:
            self.on_dir(t, ev)

    def add_row(self, tv, values, tags=()):
        tv.insert("", "end", values=values, tags=tags)
        kids = tv.get_children()
        if len(kids) > self.MAX_ROWS:
            tv.delete(*kids[:len(kids) - self.MAX_ROWS])
        if self.autoscroll.get():
            tv.yview_moveto(1.0)

    def raw_append(self, line, ev):
        tag = "n"
        if ev and ev["type"] == "cls":
            tag = "c"
        elif ev and ev["type"] == "dir":
            tag = "d"
        self.raw_txt.insert("end", line + "\n", tag)
        if int(self.raw_txt.index("end-1c").split(".")[0]) > 1500:
            self.raw_txt.delete("1.0", "500.0")
        if self.autoscroll.get():
            self.raw_txt.see("end")

    def on_cls(self, t, ev):
        self.last_cls_t = t
        shown, raw = ev["shown"], ev["raw"]
        d = ev["d"]
        self.dec_f.write(f"{t:.3f},{raw},{shown},{int(ev['event'])},{d[0]:.3f},{d[1]:.3f},{d[2]:.3f},{ev['rms']:.5f}\n")
        if ev["event"]:
            self.claps += 1
            self.flash_until = time.time() + 0.6
        # card
        self.cls_big.configure(text=NICE[shown], fg=CLASS_C[shown])
        self.cls_sub.configure(text=f"raw: {raw}" + ("     ● CLAP EVENT" if ev["event"] else ""))
        self.claps_l.configure(text=f"claps {self.claps}")
        x0, x1 = self.bar_x
        for i, (bar, val) in enumerate(self.bars):
            ratio = d[i] / self.tau[i]
            self.cv_cls.coords(bar, x0, 24 + i * 22, x0 + (x1 - x0) * min(1.0, ratio / 2), 36 + i * 22)
            self.cv_cls.itemconfigure(val, text=f"{d[i]:6.2f}", fill=TEXT if ratio <= 1 else MUTED)
        y = 24 + 3 * 22 + 6
        self.cv_cls.coords(self.rms_bar, x0, y, x0 + (x1 - x0) * self._rms_frac(ev["rms"]), y + 12)
        self.cv_cls.itemconfigure(self.rms_bar, fill=OK_C if ev["rms"] >= self.gate else CLASS_C["silence"])
        self.cv_cls.itemconfigure(self.rms_val, text=f"{ev['rms']:.4f}")
        # table row (same content as the --verbose monitor)
        prev = getattr(self, "_prev_shown", None)
        self._prev_shown = shown
        if self.only_changes.get() and shown == prev and not ev["event"]:
            pass
        else:
            vals = (f"{t:8.2f}", SHORT[shown], raw, f"{d[0]:.2f}", f"{d[1]:.2f}", f"{d[2]:.2f}",
                    f"{ev['rms']:.4f}", "● CLAP EVENT" if ev["event"] else "")
            self.add_row(self.tv_dec, vals, ("event",) if ev["event"] else (shown,))

    def on_note(self, t, ev):
        self.last_note_t = t
        if ev["silent"]:
            self.note_big.configure(text="—", fg=MUTED)
            self.note_sub.configure(text=f"silent   ({ev['freq']:.1f} Hz peak, {ev['db']:.0f} dB)")
            self.cv_cents.coords(self.cents_dot, 164, 8, 176, 20)
            self.cv_cents.itemconfigure(self.cents_dot, fill=MUTED)
            self.cv_cents.itemconfigure(self.cents_txt, text="")
            name = "-"
        else:
            name = ev["name"]
            self.note_big.configure(text=name, fg=TEXT)
            self.note_sub.configure(text=f"{ev['freq']:.1f} Hz     power {ev['db']:.0f} dB")
            c = max(-50.0, min(50.0, ev["cents"]))
            x = 170 + c * 3.4
            self.cv_cents.coords(self.cents_dot, x - 6, 8, x + 6, 20)
            self.cv_cents.itemconfigure(self.cents_dot,
                                        fill=OK_C if abs(c) < 15 else WARN_C if abs(c) < 30 else BAD_C)
            self.cv_cents.itemconfigure(self.cents_txt, text=f"{c:+.0f} ¢ (FFT bin centre)")
        if name != self.last_note:              # like the monitor: only note changes are listed
            self.last_note = name
            if name != "-":
                self.notes_recent.append(name)
                self.note_hist.configure(text="  ".join(self.notes_recent))
                self.add_row(self.tv_ev, (f"{t:8.2f}", "note", name, f"{ev['freq']:.1f} Hz"), ("note",))

    def on_dir(self, t, ev):
        self.last_dir_t = t
        ok = ev["status"] == "OK" and ev["ang"] is not None
        self.dir_mode.configure(text=f"mode {ev['mode']}" if ev["mode"] else "")
        if ok:
            self.oks.append(ev["ang"])
            self.dir_big.configure(text=f"{ev['ang']:+.1f}°", fg=TEXT)
            x, y = self._pt(ev["ang"], self.dr - 26)
            self.cv_dir.coords(self.needle, self.dcx, self.dcy, x, y)
            self.cv_dir.itemconfigure(self.needle, state="normal", fill=WARN_C)
            for i, item in enumerate(self.trail):
                hist = list(self.oks)
                if i < len(hist):
                    px, py = self._pt(hist[i], self.dr)
                    self.cv_dir.coords(item, px - 4, py - 4, px + 4, py + 4)
                    self.cv_dir.itemconfigure(item, state="normal")
                else:
                    self.cv_dir.itemconfigure(item, state="hidden")
        else:
            self.dir_big.configure(fg=MUTED)
            self.cv_dir.itemconfigure(self.needle, fill=MUTED)
        med = median(list(self.oks))
        self.dir_info.configure(
            text=f"status {ev['status']} ({DIR_STATUS.get(ev['status'], '?')})\n"
                 f"median (9 OK) {'–' if med is None else f'{med:+.1f}°'}\n"
                 f"lag {ev['lag']:+.2f} · peak {ev['pk']:.3f}",
            fg=OK_C if ok else WARN_C)
        ang = "----" if ev["ang"] is None else f"{ev['ang']:+.1f}°"
        self.add_row(self.tv_ev, (f"{t:8.2f}", "direction", ang,
                                  f"lag {ev['lag']:+.2f}   peak {ev['pk']:.3f}   {ev['status']} "
                                  f"({DIR_STATUS.get(ev['status'], '?')})   {ev['mode']}"),
                     ("ok",) if ok else ("warn",))

    def tick(self):
        now = self.now()
        self.clock_l.configure(text=f"{now:7.1f} s")
        if time.time() - self.rate_t > 2:
            self.rate_l.configure(text=f"{self.rate_n / (time.time() - self.rate_t):.0f} lines/s")
            self.rate_t, self.rate_n = time.time(), 0
        flash = time.time() < self.flash_until
        if flash != getattr(self, "_flashing", None):
            self._flashing = flash
            self.cls_card.configure(highlightbackground=CLASS_C["clap"] if flash else LINE,
                                    highlightthickness=3 if flash else 1)

    def clear_tables(self):
        for tv in (self.tv_dec, self.tv_ev):
            tv.delete(*tv.get_children())
        self.raw_txt.delete("1.0", "end")

    def on_close(self):
        try:
            self.raw_f.close()
            self.dec_f.close()
        finally:
            self.root.destroy()


# --------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--port", default=None, help="serial port (default: auto-detect the board)")
    g.add_argument("--demo", action="store_true", help="synthetic data, no board needed")
    g.add_argument("--replay", default=None, help="replay a saved uart_raw.txt")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed factor")
    ap.add_argument("--model", default=str(HERE / "model_fpga.npz"), help="for the thresholds and the gate")
    ap.add_argument("--out", default=str(HERE / "dashboard_logs"), help="folder for the logs")
    a = ap.parse_args()

    try:
        import tkinter as tk
        from tkinter import ttk
    except ImportError:
        raise SystemExit("Tkinter is missing. On Ubuntu: sudo apt install python3-tk  (then run again)")

    out_dir = Path(a.out) / time.strftime("%Y%m%d_%H%M%S")
    out_dir.mkdir(parents=True, exist_ok=True)
    tau, gate = load_thresholds(a.model)
    q = queue.Queue()
    if a.demo:
        target, args = src_demo, (q,)
    elif a.replay:
        target, args = src_replay, (q, a.replay, a.speed)
    else:
        target, args = src_serial, (q, a.port, a.baud)
    threading.Thread(target=target, args=args, daemon=True).start()

    app = App(tk, ttk, q, out_dir, tau, gate)
    print(f"Dashboard window open. Logging to {out_dir}")
    try:
        app.root.mainloop()
    except KeyboardInterrupt:
        app.on_close()


if __name__ == "__main__":
    main()
