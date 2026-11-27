# FPGA Acoustic Perception System

**Note detection, sound recognition and direction finding running together on one Spartan-7 FPGA — sharing a single 4096-point FFT.**

<p>
<img alt="Board" src="https://img.shields.io/badge/board-Boolean%20Board%20(xc7s50)-0b7285">
<img alt="RTL" src="https://img.shields.io/badge/RTL-Verilog%20%2F%20SystemVerilog-1f6feb">
<img alt="Tools" src="https://img.shields.io/badge/tools-Vivado%20%7C%20Python%203-6f42c1">
<img alt="Mics" src="https://img.shields.io/badge/mics-2%C3%97%20INMP441%20I%C2%B2S-c2255c">
</p>

EE2000 Signal Processing — Team 12 — final project. A Real Digital **Boolean Board**
(Spartan-7 `xc7s50csga324-1`) with two INMP441 I²S microphones listens to the room and, in real time:

| | What it answers | Shown on |
|---|---|---|
|  **P1 — Note detection** | *Which musical note is playing?* (`A4`, `C#3`, …) | 7-seg display 0 + UART |
|  **P2 — Sound recognition** | *What kind of sound is this?* clap / running water / crumpling paper / unknown | 7-seg display 1 + UART |
|  **P4 — Direction finding** | *Where did that clap come from?* (GCC-PHAT TDOA, ±60°) | UART + desktop dial |

Everything — framing, windowing, FFT, feature extraction, classification, peak picking,
cross-correlation — runs **on the FPGA**. The PC only draws the dashboard.

---

## The trick: one FFT, five passes

A 4096-point FFT is the most expensive block in the design, so the merged design runs
**one** `xfft_0` instance and time-multiplexes five different frames through it every
85 ms. The FFT is busy for only ~5 ms of that.

```
                       ┌─ pass 0 · note frame      (SW0 mic, SW3:1 gain, Hann) ─► note_finder ──► display 0
mic2 ─┐                ├─ pass 1 · mic2 segment ───┐
      ├─► dual_framer ─┤                           ├─► gcc_dir ──────────────────► "DIR …" (UART)
mic3 ─┘  (every 4096   ├─ pass 2 · mic3 segment ───┘
          samples)     ├─ pass 3 · classifier overlap frame ─┐ (SW0 mic, no gain, Hann)
                       └─ pass 4 · classifier bank frame ────┴─► sc_core ─► sc_classify ─► display 1
                            ▲                                                               + "CLS …"
                            └──── all five share ONE window_stage + xfft_0 (4096-pt, 16-bit) ────┘
```

The classifier path inside `sc_core`: 16 log band energies + log frame energy + zero-crossing
count per frame → every 6 frames (0.256 s) the last 22 frames (0.98 s) are pooled into a
**35-value feature vector** → nearest-class-mean classifier (`sc_classify`, fixed point) →
clap hold (1.28 s) and a 2-of-3 vote (`sc_decider`).

---

## Results

Measured live on the board (`code/5_sound_recognition/board_tests/`):

| Test | Result |
|---|---|
| Clap | **96.5 %** of non-silent decisions correct |
| Running water | **87.5 %** correct |
| Crumpling paper | **84.0 %** correct |
| Silence | **97.8 %** correctly reported as silent |
| Other sounds (speech, knocks, …) | **82.5 %** correctly rejected as `UnKn` |
| Note detection | correct from **A2 to C6** (except E3) with a phone speaker |
| Direction finding | **18 of 20** clap readings valid over ±60° |

Hardware vs. model: the Verilog FFT path matches the Python golden model at **SQNR ≥ 60 dB**
over all 4096 bins, with bit-exact window output and identical peak bins; the classifier's
fixed-point arithmetic was checked on the board against `fpga_hw_model.py`
(`fpga_classifier_monitor.py --check-model`: no differences).

📄 Full write-up: **[`fpr-12.pdf`](fpr-12.pdf)** (new text in blue, mid-term text in black).

---

## Hardware

- Real Digital **Boolean Board**, Spartan-7 `xc7s50csga324-1`
- **2 × INMP441** I²S MEMS microphones on the Pmod header
  (`SCK` T6, `WS` T5, `SD` T4 / R7 — see the XDC), ~8 cm apart for direction finding
- UART TX on U11 (115200 baud for decisions, 2 Mbaud for raw audio capture)
- Mic reader runs at **100 MHz** (`inmp441_rx100_dual.v`) — the 12.288 MHz receiver had a
  ~6× higher low-frequency noise floor, which broke the classifier's silence gate

### Board controls

| Control / output | Function |
|---|---|
| `SW0` | mic select for notes **and** classifier: 0 = mic2 (pin 4), 1 = mic3 (pin 7) |
| `SW3:1` | input gain — notes/direction only (the classifier always runs ungained) |
| `SW5:4` | octave-check strength (note detection) |
| `SW6` | direction mode: 0 = subtract, 1 = integer |
| Display 0 | note — `A4`, `C.3` (= C#3), `----` |
| Display 1 | sound class — `CLAP`, `H2O`, `PAPr`, `UnKn`, `----` |
| LEDs | silent / frame toggle / framer overflow / FFT error / MMCM locked |

---

## Quick start

### 1. Build and program the merged design

```bash
cd code/5_sound_recognition/fpga/merged
vivado -mode batch -source scripts/create_merged_project.tcl   # once
vivado -mode batch -source scripts/build_merged.tcl            # -> build/mic_fft_board_top.bit
```

Then program the board from the Vivado Hardware Manager (a prebuilt `.bit` is already in
`merged/build/` if you just want to try it).

### 2. Watch it from the PC

```bash
pip install numpy scipy pyserial          # + tkinter for the dashboard
cd code/5_sound_recognition

python fpga_classifier_monitor.py         # text: classes + direction + note changes
python fpga_dashboard.py                  # desktop dashboard (class, note, direction dial,
                                          #   per-class distances vs thresholds, live tables)
python fpga_dashboard.py --demo           # no board needed — replays canned data
python fpga_dashboard.py --replay dashboard_logs/<run>/uart_raw.txt   # replay a session
```

### 3. Retrain the classifier

Recording → training → export → rebuild is one loop. The trained model is written straight
into both FPGA designs as `model_params.vh`:

```bash
python fpga_audio.py record-class clap --seconds 15     # capture board-mic audio over UART
python fpga_hw_model.py train data_board/ --tau-scale 2.0 --tau-scale-water-flow 1.5 --gate 0.012
python fpga_hw_model.py eval  test_board/
# then: vivado -mode batch -source fpga/merged/scripts/build_merged.tcl
```

`fpga_hw_model.py` is deliberately a **fixed-point** model: it is simultaneously the training
code and the golden model for the Verilog, so the board and the PC agree bit for bit.

---

## Repository layout

```
fpr-12.pdf                       final report
code/
  1_note_detection_python/       golden note detector: own radix-2 FFT, octave check,
                                 parabolic interpolation, cents — and the test-vector exporter
  2_verilog_fft_sim/             window_stage + Xilinx FFT IP + power_peak, simulated against
                                 the golden model (Vivado xsim, or Icarus with a stand-in model)
  3_direction_gcc_phat/          offline GCC-PHAT study on two-phone clap recordings (+ maths notes)
  4_midterm_checks/              scripts behind the mid-term figures and tables
  5_sound_recognition/           the sound recogniser, from Python to silicon — and the FINAL
                                 MERGED DESIGN
```

### Inside `code/5_sound_recognition/`

| Path | What |
|---|---|
| `feature_vector.py`, `wav_pipeline.py` | the 35-value feature vector and dataset windowing |
| `sound_monitor.py` | PC recogniser: train / classify a file / live mic (`--clap-hold`, `--vote`) |
| `fpga_audio.py` | records board audio over UART (`level`, `record`, `record-class`, `live`) |
| `fpga_hw_model.py` | **fixed-point model of the FPGA classifier** = training + golden model; exports `model_params.vh` |
| `fpga_classifier_monitor.py` | PC viewer for the board's UART (`CLS`, `DIR`, note lines; `--check-model`) |
| `fpga_dashboard.py` | Tkinter dashboard; logs to `dashboard_logs/`, `--replay`, `--demo` |
| `model_fpga.npz` | the trained model (tau scale 2.0, water 1.5, silence gate 0.012) |
| `data/` | laptop-mic recordings (mid-term) |
| `data_board/`, `test_board/` | **board-mic** recordings used for the final model (train / held-out) |
| `board_tests/` | logs of the final live tests — `cls_<test>.csv` decisions, `uart_<test>.txt` raw lines |
| `fpga/rtl`, `fpga/tb`, `fpga/constraints`, `fpga/scripts`, `fpga/build` | board bring-up: `mic_level_top` (mic alive + LED level bar), `audio_stream_top` (raw audio to PC at 2 Mbaud) |
| `fpga/classifier/` | **standalone on-FPGA classifier** — its own framer + FFT + `sc_core`, testbench, bitstream |
| `fpga/merged/` | **the final design**: note + direction + classifier on the shared FFT |

Sub-READMEs worth reading: [`fpga/merged/MERGED_README.md`](code/5_sound_recognition/fpga/merged/MERGED_README.md)
(every change made for the merge, and why), [`fpga/classifier/README.md`](code/5_sound_recognition/fpga/classifier/README.md),
[`fpga/README_fpga.md`](code/5_sound_recognition/fpga/README_fpga.md),
[`2_verilog_fft_sim/README.md`](code/2_verilog_fft_sim/README.md),
[`3_direction_gcc_phat/README.md`](code/3_direction_gcc_phat/README.md).

---

## Honest limitations

- **Water is under-reported.** Only ~2–3 s of a 5 s pour is shown; the quieter parts fall below
  the 0.012 silence gate even though they match the water class well.
- **Short paper bursts** are sometimes classified as water.
- **Low notes are weak.** Below A2 the board often locks onto a harmonic — mostly because the
  phone speaker used for testing barely produces those fundamentals.
- **Silence can flicker.** Silent-room RMS on the merged design is ~0.011 (vs 0.004 on the
  dedicated streaming design), so silence usually reads `----` but can flip to `UnKn`.
- **No end-to-end simulation after the merge** — the FFT IP simulation model was far too slow.
  The merged design was verified block-by-block in simulation and then on the board against the
  Python model.
- **P3 (learning a new sound on the board)** was dropped from the project scope.
- Vivado project folders and the Python virtualenv are **not** committed; the Tcl scripts and
  `pip install` regenerate them.

---

## License

Code (Python, Verilog, Tcl, build scripts) is released under the
**[MIT License](LICENSE)** — © 2026 Team 12, EE2000 Signal Processing, IIT Hyderabad.

The report (`fpr-12.pdf`), the figures and the audio recordings under `data/`, `data_board/`,
`test_board/` and `board_tests/` are shared under
**[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)**.

If you are taking this course: please read it, don't submit it.
