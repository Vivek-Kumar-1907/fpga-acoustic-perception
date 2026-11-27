# Merged design: note detection + direction finding + sound classifier on ONE shared FFT.
# Creates fpga/merged/vivado/merged.xpr
#   GUI Tcl Console:  cd <...>/fpga/merged ; source scripts/create_merged_project.tcl
#   Batch:            cd fpga/merged ; vivado -mode batch -source scripts/create_merged_project.tcl
# Then Generate Bitstream (GUI) or: vivado -mode batch -source scripts/build_merged.tcl
set here [file normalize [file dirname [info script]]/..]
create_project merged $here/vivado -part xc7s50csga324-1 -force
set_property target_language    Verilog [current_project]
set_property simulator_language Mixed   [current_project]

add_files -norecurse [glob $here/rtl/*.v]
add_files -norecurse $here/rtl/model_params.vh
set_property file_type {Verilog Header} [get_files model_params.vh]
set_property include_dirs [list $here/rtl] [get_filesets sources_1]
add_files -norecurse [glob $here/mem/*.mem]
add_files -fileset constrs_1 -norecurse $here/constraints/mic_fft_boolean.xdc
set_property top mic_fft_board_top [get_filesets sources_1]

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
puts "PROJECT: $here/vivado/merged.xpr"
