# Non-project Vivado build for audio_stream_top (raw audio over UART, 2 Mbaud).
# Run from the fpga/ folder:
#   vivado -mode batch -source scripts/build_audio_stream.tcl
# Program with:
#   vivado -mode batch -source scripts/program_board.tcl -tclargs build/audio_stream/audio_stream_top.bit
set here [file normalize [file dirname [info script]]/..]
set out  $here/build/audio_stream
file mkdir $out

read_verilog $here/rtl/inmp441_i2s_master_rx.v
read_verilog $here/rtl/uart_tx.v
read_verilog $here/rtl/sync_fifo.v
read_verilog $here/rtl/audio_stream_top.v
read_xdc     $here/constraints/mic_level_boolean.xdc

synth_design -top audio_stream_top -part xc7s50csga324-1
opt_design
place_design
route_design

report_utilization    -file $out/utilization.rpt
report_timing_summary -file $out/timing.rpt
write_bitstream -force $out/audio_stream_top.bit
puts "BITSTREAM: $out/audio_stream_top.bit"
