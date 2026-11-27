#!/usr/bin/env bash
# Quick check WITHOUT Vivado: uses the behavioural xfft_0 stand-in
# (ideal double-precision FFT), so it validates the testbench, window stage,
# AXIS handshakes and peak search, not the real IP's numerics.
set -e
cd "$(dirname "$0")/.."
ROOT="$(pwd)"
mkdir -p build && cp mem/*.mem build/
iverilog -g2012 -o build/tb.vvp -DVEC_DIR=\"$ROOT/vectors/\" \
  tb/tb_note_detector.sv rtl/note_detector_top.v rtl/window_stage.v \
  rtl/power_peak.v rtl/note_finder.v sim_model/xfft_0_model.v
cd build && vvp -n tb.vvp
