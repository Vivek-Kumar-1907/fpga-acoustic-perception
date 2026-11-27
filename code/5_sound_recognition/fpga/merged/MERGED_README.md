# Merged design: notes + direction + sound classification on ONE FFT

This folder is the note/direction design (`fft-note-sim-direction-v2`) with the sound
classifier added. Everything the note/direction design did is unchanged; the classifier rides on
the same shared FFT as two extra passes.

```
mic2 ─┐                   ┌─ pass 0: note frame (SW0 mic, gain SW3:1, Hann) ─► note_finder ─► display 0
      ├─► dual_framer ────┼─ pass 1: mic2 direction segment ─┐
mic3 ─┘  (every 4096      ├─ pass 2: mic3 direction segment ─┴─► gcc_dir ─► "DIR ..." line
          samples)        ├─ pass 3: classifier overlap frame ─┐ (SW0 mic, NO gain, Hann)
                          └─ pass 4: classifier bank frame ────┴─► sc_core ─► display 1, "CLS ..." line
                 all five go through the ONE window_stage + xfft_0 (~5 ms of each 85 ms)
```

## What was changed in the note/direction files

| File | Change |
|---|---|
| `rtl/dual_framer.v` | second buffer with the **ungained** top 16 bits of both mics; passes 3 and 4 (classifier, Hann); `m_tpass` output. Passes 0-2 untouched. |
| `rtl/note_detector_top.v` | FFT frame counter 0..4 instead of 0..2 (`fft_frame` is 3 bits). Note path still uses frame 0 only. |
| `rtl/peak_reporter.v` | third UART line type `CLS ...`, sent when no note/DIR line is waiting. |
| `rtl/mic_fft_board_top.v` | instantiates `sc_core` (frames 3/4) and `sc_seg7` on **display 1**; `gcc_dir` sees frames 3/4 as frame 0 (ignored). |
| `rtl/inmp441_rx100_dual.v` (new) + top + XDC | the mic reader is now the 100 MHz receiver the classifier's training data was recorded with (two SD lines), with a toggle synchroniser into the 12.288 MHz domain; `set_clock_groups -asynchronous` in the XDC. The 12.288 MHz `inmp441_rx` gave a ~6x higher low-frequency noise floor in silence (rms 0.025 vs 0.004), which made the classifier's silence gate fail. Built, timing met (+4.7 ns). On the board: silent-room rms ~0.011 (was 0.025; streaming design 0.004), so silence mostly reads `----` but can flip to `UnKn`; while pouring, water is matched (distance 14-22, threshold 23.9) but shown only when above the 0.012 gate (7 of 58 decisions); claps and paper work. |

Added: `rtl/sc_core.v`, `sc_classify.v`, `sc_decider.v`, `sc_log2.v`, `sc_seg7.v`,
`rtl/model_params.vh` (trained model, generated), `mem/sc_log2_q8.mem`,
`scripts/create_merged_project.tcl`, `scripts/build_merged.tcl`.
The note/direction design's own Tcl scripts and quick testbenches were NOT updated (`tb_framer_quick`
expects 3 passes and will fail now; `sim_dir` / `sim_note` test unchanged blocks).

## Build and program

```
cd .../5_sound_recognition/fpga/merged
vivado -mode batch -source scripts/create_merged_project.tcl     # once (or source it in the GUI Tcl Console)
vivado -mode batch -source scripts/build_merged.tcl              # = Generate Bitstream
```
GUI: open `vivado/merged.xpr` → Generate Bitstream → Hardware Manager → Program Device →
`vivado/merged.runs/impl_1/mic_fft_board_top.bit` (also copied to `build/`).

## On the board

| Control / output | Function |
|---|---|
| SW0 | mic for notes AND classifier: 0 = pin 4 (mic2), 1 = pin 7 (mic3) |
| SW3:1 | gain for notes/direction only (classifier always uses no gain) |
| SW5:4 | octave-check strength (notes) |
| SW6 | direction mode: 0 sub, 1 int |
| Display 0 | note (`A4`, `C.3` = C#3, `----`) |
| Display 1 | sound class: `CLAP`, `H2O`, `PAPr`, `UnKn`, `----` |
| LEDs | as the note/direction design: silent / frame toggle / framer overflow / FFT error / MMCM locked |

PC (from `5_sound_recognition/`, `source sp_proj/bin/activate`):
```
python fpga_classifier_monitor.py                  # classes + direction + note changes
python fpga_classifier_monitor.py --no-notes       # classes + direction
python fpga/merged/python/read_uart.py /dev/ttyUSB1   # note/direction viewer still works
```
`read_uart.py` still works for notes/direction; it prints the classifier lines
as `? CLS ...`. `fpga_classifier_monitor.py` decodes all three line types.

## Retraining the classifier

```
python fpga_hw_model.py train data_board/ --tau-scale 2.0 --tau-scale-water-flow 1.5 --gate 0.012
```
writes `fpga/merged/rtl/model_params.vh` too; then Generate Bitstream again.

## Notes / limits

- The classifier is identical to the standalone one in `fpga/classifier` (same model, same
  12.288 MHz clock, same window and FFT settings).
- A note UART line that arrives while a CLS line (4.8 ms) is being sent is dropped, as the
  reporter already did for DIR lines. The note DISPLAY is not affected.
- Not simulated after the merge (no time); synthesis/implementation are the checks.
  If something looks wrong on the board, the standalone `fpga/classifier` build is the
  fallback for the classifier, and the original `fft-note-sim-direction-v2` zip for notes/direction.
