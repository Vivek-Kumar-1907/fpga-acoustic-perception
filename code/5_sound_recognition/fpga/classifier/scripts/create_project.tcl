# Creates the standalone sound-classifier Vivado project:
#   fpga/classifier/vivado/sound_classifier.xpr
# GUI:   Tcl Console ->  cd <...>/fpga/classifier ; source scripts/create_project.tcl
# Batch: vivado -mode batch -source scripts/create_project.tcl   (run from fpga/classifier)
#
# Then: Generate Bitstream (GUI) or `vivado -mode batch -source scripts/build.tcl`.
# Simulation: Flow Navigator -> Run Simulation (after `python fpga_hw_model.py vectors ...`),
# or `vivado -mode batch -source scripts/run_sim.tcl`.

set here [file normalize [file dirname [info script]]/..]
create_project sound_classifier $here/vivado -part xc7s50csga324-1 -force
set_property target_language    Verilog [current_project]
set_property simulator_language Mixed   [current_project]

# ---------------- design sources ----------------
add_files -norecurse [glob $here/rtl/*.v]
add_files -norecurse $here/model_params.vh
set_property file_type {Verilog Header} [get_files model_params.vh]
add_files -norecurse [list $here/mem/sc_hann_q15.mem $here/mem/sc_log2_q8.mem]
set_property include_dirs [list $here] [get_filesets sources_1]
add_files -fileset constrs_1 -norecurse $here/constraints/sound_classifier_boolean.xdc
set_property top sound_classifier_top [get_filesets sources_1]

# ---------------- IP: same configuration as the note/direction design ----------------
create_ip -name xfft -vendor xilinx.com -library ip -module_name xfft_0
set_property -dict [list \
    CONFIG.transform_length                       {4096} \
    CONFIG.implementation_options                 {pipelined_streaming_io} \
    CONFIG.run_time_configurable_transform_length {false} \
    CONFIG.target_clock_frequency                 {100} \
    CONFIG.data_format                            {fixed_point} \
    CONFIG.input_width                            {16} \
    CONFIG.phase_factor_width                     {16} \
    CONFIG.scaling_options                        {unscaled} \
    CONFIG.rounding_modes                         {convergent_rounding} \
    CONFIG.output_ordering                        {natural_order} \
    CONFIG.xk_index                               {true} \
    CONFIG.throttle_scheme                        {nonrealtime} \
    CONFIG.aresetn                                {true} \
] [get_ips xfft_0]

create_ip -name clk_wiz -vendor xilinx.com -library ip -module_name clk_wiz_0
set_property -dict [list \
    CONFIG.PRIMITIVE                  {MMCM} \
    CONFIG.PRIM_IN_FREQ               {100.000} \
    CONFIG.CLKOUT1_REQUESTED_OUT_FREQ {12.288} \
    CONFIG.USE_RESET                  {false} \
    CONFIG.USE_LOCKED                 {true} \
] [get_ips clk_wiz_0]

generate_target all [get_ips]

# ---------------- simulation ----------------
file mkdir $here/sim
set fh [open $here/sim/sim_paths.vh w]
puts $fh "localparam SIM_DIR = \"$here/sim\";"
close $fh
if {![file exists $here/sim/n_samples.vh]} {
    set fh [open $here/sim/n_samples.vh w]
    puts $fh "localparam integer NSAMP = 4096;   // run fpga_hw_model.py vectors first"
    close $fh
}
add_files -fileset sim_1 -norecurse $here/tb/tb_sc_dsp.v
set_property include_dirs [list $here $here/sim] [get_filesets sim_1]
set_property top     tb_sc_dsp      [get_filesets sim_1]
set_property top_lib xil_defaultlib [get_filesets sim_1]
set_property -name {xsim.simulate.runtime} -value {all} -objects [get_filesets sim_1]

puts "PROJECT: $here/vivado/sound_classifier.xpr"
