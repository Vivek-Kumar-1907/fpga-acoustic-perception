# -----------------------------------------------------------------------------
# Adds the INMP441 mic reader + UART reporter to the existing project
# (run create_project.tcl first).
#
#   cd C:/fpga/fft_note_sim
#   source scripts/add_mic_reader.tcl
#
# What it does (each step is also something you can do by hand in the GUI):
#   1. adds rtl/inmp441_rx.v, uart_tx.v, peak_reporter.v, mic_fft_board_top.v
#   2. adds constraints/mic_fft_boolean.xdc
#   3. creates clk_wiz_0 : 100 MHz in -> 12.288 MHz out, locked, no reset
#   4. sets mic_fft_board_top as the synthesis top
#   5. creates simulation set "sim_mic" with tb/tb_mic_reader.sv
#      (the original sim_1 / tb_note_detector is left untouched)
# -----------------------------------------------------------------------------
set root [file normalize [file join [file dirname [info script]] ..]]
if {[catch {current_project}]} {
    open_project [file join $root vivado fft_note_sim.xpr]
}

# 1. RTL
add_files -norecurse [list \
    [file join $root rtl inmp441_rx.v] \
    [file join $root rtl uart_tx.v] \
    [file join $root rtl peak_reporter.v] \
    [file join $root rtl mic_fft_board_top.v] ]

# 2. constraints
add_files -fileset constrs_1 -norecurse [file join $root constraints mic_fft_boolean.xdc]

# 3. Clocking Wizard (MMCM). 100 * 48 / 5 / 78.125 = 12.288 MHz exactly.
create_ip -name clk_wiz -vendor xilinx.com -library ip -module_name clk_wiz_0
set_property -dict [list \
    CONFIG.PRIMITIVE                  {MMCM} \
    CONFIG.PRIM_IN_FREQ               {100.000} \
    CONFIG.CLKOUT1_REQUESTED_OUT_FREQ {12.288} \
    CONFIG.USE_RESET                  {false} \
    CONFIG.USE_LOCKED                 {true} \
] [get_ips clk_wiz_0]
generate_target {instantiation_template simulation synthesis} [get_ips clk_wiz_0]
set ip [get_ips clk_wiz_0]
puts "clk_wiz_0: D=[get_property CONFIG.MMCM_DIVCLK_DIVIDE $ip]\
 M=[get_property CONFIG.MMCM_CLKFBOUT_MULT_F $ip]\
 O=[get_property CONFIG.MMCM_CLKOUT0_DIVIDE_F $ip]   (want 100*M/D/O = 12.288)"

# 4. synthesis top
set_property top mic_fft_board_top [get_filesets sources_1]
update_compile_order -fileset sources_1

# 5. board-level simulation
if {[llength [get_filesets -quiet sim_mic]] == 0} {
    create_fileset -simset sim_mic
}
add_files -fileset sim_mic -norecurse [file join $root tb tb_mic_reader.sv]
set_property top     tb_mic_reader  [get_filesets sim_mic]
set_property top_lib xil_defaultlib [get_filesets sim_mic]
set_property -name {xsim.simulate.runtime} -value {all} -objects [get_filesets sim_mic]
update_compile_order -fileset sim_mic

puts "Done."
puts "  Simulate : launch_simulation -simset sim_mic ; run all"
puts "  Build    : fill the ?? pins in constraints/mic_fft_boolean.xdc, then Generate Bitstream"
