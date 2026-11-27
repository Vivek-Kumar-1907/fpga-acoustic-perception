# Non-project Vivado build for mic_level_top.
# Run from the fpga/ folder:
#   vivado -mode batch -source scripts/build_mic_level.tcl
set here [file normalize [file dirname [info script]]/..]
set out  $here/build/mic_level
file mkdir $out

read_verilog $here/rtl/inmp441_i2s_master_rx.v
read_verilog $here/rtl/mic_level_top.v
read_xdc     $here/constraints/mic_level_boolean.xdc

synth_design -top mic_level_top -part xc7s50csga324-1
opt_design
place_design
route_design

report_utilization    -file $out/utilization.rpt
report_timing_summary -file $out/timing.rpt
write_bitstream -force $out/mic_level_top.bit
puts "BITSTREAM: $out/mic_level_top.bit"
