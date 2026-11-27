# Standalone on-FPGA sound classifier (Boolean Board)

Everything runs on the FPGA: mic → FFT → 35 features → nearest-class-mean classifier →
clap hold + vote → **7-segment display 1** and LEDs. The PC only displays the UART text.

```
INMP441 ─► inmp441_rx (12.288 MHz, 24-bit) ─► SW0 mic select ─► top 16 bits (no gain)
   ─► sc_framer (4096-sample frames, new frame every 2048 = 50% overlap)
   ─► window_stage (periodic Hann) ─► xfft_0 (4096-pt, 16-bit, unscaled)
   ─► sc_core: 16 band logs + energy log + zero crossings per frame
               every 6 frames (0.256 s), last 22 frames (0.98 s): 35 features
               ─► sc_classify (model_params.vh) ─► sc_decider (clap hold 1.28 s, vote 2 of 3)
   ─► sc_seg7 (display 1)   LEDs   sc_uart_report (115200 baud)
```

Same clock (12.288 MHz), window ROM, FFT IP settings and mic reader as the note/direction
design, so it can be merged onto that design's shared FFT later.

## Files

| | |
|---|---|
| `rtl/sound_classifier_top.v` | board top: clock, mic, display, LEDs, UART |
| `rtl/sc_dsp.v` | framer + window + FFT + core (the simulated part) |
| `rtl/sc_core.v` | frame stats, band energies, features |
| `rtl/sc_classify.v`, `rtl/sc_decider.v` | classifier, clap hold / vote |
| `rtl/sc_framer.v`, `rtl/sc_log2.v`, `rtl/sc_seg7.v`, `rtl/sc_uart_report.v`, `rtl/uart_tx.v` | helpers |
| `rtl/inmp441_rx.v`, `rtl/window_stage.v` | copied unchanged from the note/direction design |
| `model_params.vh`, `mem/*.mem` | **generated** by `fpga_hw_model.py train` (the trained model) |
| `constraints/sound_classifier_boolean.xdc` | pins (from the note/direction design's XDC) |
| `tb/tb_sc_dsp.v` | testbench: real recording in, compares with the Python model |
| `scripts/create_project.tcl`, `build.tcl`, `run_sim.tcl` | Vivado |

The Python side lives in `5_sound_recognition/`:
`fpga_hw_model.py` (fixed-point model = what the FPGA computes; training; export) and
`fpga_classifier_monitor.py` (reads the board's UART).

## Workflow

All Python commands from `5_sound_recognition/` with `source sp_proj/bin/activate`.

1. **Train** on the board recordings and export the model into the RTL:
   ```
   python fpga_hw_model.py train data_board/ --tau-scale 2.0 --tau-scale-water-flow 1.5 --gate 0.012
   python fpga_hw_model.py eval test_board/          # check on held-out files
   ```
2. **Vivado project** (once): in the Vivado Tcl Console
   `cd .../5_sound_recognition/fpga/classifier` then `source scripts/create_project.tcl`,
   or open `vivado/sound_classifier.xpr` if it already exists.
3. **Generate Bitstream** (GUI), or `vivado -mode batch -source scripts/build.tcl`.
   After retraining (step 1), just generate the bitstream again.
4. **Program**: Hardware Manager → Program Device →
   `vivado/sound_classifier.runs/impl_1/sound_classifier_top.bit`
   (`build.tcl` also copies it to `build/sound_classifier_top.bit`).
5. **Watch**: the display and LEDs, and on the PC
   ```
   python fpga_classifier_monitor.py               # or --verbose, --check-model
   ```

## On the board

| | |
|---|---|
| Display 1 | `CLAP`, `H2O`, `PAPr`, `UnKn`, `----` (silence / starting up) |
| LED0 | lit for 1 s on each new clap |
| LED1 / LED2 / LED3 | water_flow / paper_crumble / unknown is shown |
| LED4 | blinks every decision (0.256 s) = running; steady on = internal error |
| SW0 | 0 = mic on header pin 4, 1 = mic on pin 7 |
| button | reset |

The first label appears about 1.2 s after reset (22 frames are needed).

## Changing settings

| Setting | Where | Rebuild? |
|---|---|---|
| tau per class | `train ... --tau-scale-<class>` | yes (Generate Bitstream) |
| silence gate | `train ... --gate 0.012` | yes |
| clap hold / repeat | `sc_decider.v` `HOLD` (5 = 1.28 s) / `REPEAT` (4); mirror in `fpga_hw_model.py` `HOLD_HOPS` / `REPEAT_HOPS` | yes |
| vote | fixed 2 of 3 in `sc_decider.v` / `VOTE` | yes |

## Simulation (optional)

```
python fpga_hw_model.py vectors test_board/clap07.wav --seconds 3
cd fpga/classifier && vivado -mode batch -source scripts/run_sim.tcl     # slow: FFT IP model
cd ../.. && python fpga_hw_model.py compare
```
`compare` prints the band-log differences (FFT IP rounding vs numpy) and whether every
decision's raw label, shown label and clap event match the model.
