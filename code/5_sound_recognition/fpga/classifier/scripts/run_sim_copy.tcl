# Same as run_sim.tcl but on vivado_simcopy/ (lets a build run in vivado/ at the same time).
set here [file normalize [file dirname [info script]]/..]
open_project $here/vivado_simcopy/sound_classifier.xpr
launch_simulation -simset sim_1 -mode behavioral
close_sim
close_project
