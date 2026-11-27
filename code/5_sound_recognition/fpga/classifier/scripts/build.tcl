# Synthesis + implementation + bitstream for the standalone sound classifier.
#   cd <...>/fpga/classifier ; vivado -mode batch -source scripts/build.tcl
# (same as clicking Generate Bitstream in the GUI). Re-run after retraining:
# model_params.vh is part of the design.
set here [file normalize [file dirname [info script]]/..]
open_project $here/vivado/sound_classifier.xpr
# reset every run, including the IP runs (clears leftovers of an interrupted build)
foreach r [get_runs] { reset_run $r }
launch_runs impl_1 -to_step write_bitstream -jobs 8
wait_on_run impl_1
file mkdir $here/build
set bit [glob $here/vivado/sound_classifier.runs/impl_1/*.bit]
file copy -force $bit $here/build/sound_classifier_top.bit
open_run impl_1
report_utilization    -file $here/build/utilization.rpt
report_timing_summary -file $here/build/timing.rpt
puts "BITSTREAM: $here/build/sound_classifier_top.bit"
close_project
