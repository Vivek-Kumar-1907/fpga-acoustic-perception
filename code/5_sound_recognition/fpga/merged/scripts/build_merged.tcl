# Synthesis + implementation + bitstream for the merged design (= Generate Bitstream).
# Re-run after retraining the classifier (copy the new model_params.vh into rtl/ first).
set here [file normalize [file dirname [info script]]/..]
open_project $here/vivado/merged.xpr
# reset every run, including the IP runs (clears leftovers of an interrupted build)
foreach r [get_runs] { reset_run $r }
launch_runs impl_1 -to_step write_bitstream -jobs 8
wait_on_run impl_1
file mkdir $here/build
set bit [glob $here/vivado/merged.runs/impl_1/*.bit]
file copy -force $bit $here/build/mic_fft_board_top.bit
open_run impl_1
report_utilization    -file $here/build/utilization.rpt
report_timing_summary -file $here/build/timing.rpt
puts "BITSTREAM: $here/build/mic_fft_board_top.bit"
close_project
