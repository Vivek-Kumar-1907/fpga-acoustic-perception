# Runs the testbench (tb_sc_dsp) on the vectors in fpga/classifier/sim.
#   cd <...>/5_sound_recognition
#   python fpga_hw_model.py vectors test_board/clap07.wav --seconds 3
#   cd fpga/classifier ; vivado -mode batch -source scripts/run_sim.tcl
#   cd ../.. ; python fpga_hw_model.py compare
set here [file normalize [file dirname [info script]]/..]
open_project $here/vivado/sound_classifier.xpr
launch_simulation -simset sim_1 -mode behavioral
close_sim
close_project
