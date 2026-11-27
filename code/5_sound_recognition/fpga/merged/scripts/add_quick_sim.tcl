# Creates simulation set "sim_quick" (tb_mic_quick: I2S receiver + UART
# reporter only, runs in seconds) and runs it.
#   source scripts/add_quick_sim.tcl
set root [file normalize [file join [file dirname [info script]] ..]]
if {[catch {current_project}]} {
    open_project [file join $root vivado fft_note_sim.xpr]
}
if {[llength [get_filesets -quiet sim_quick]] == 0} {
    create_fileset -simset sim_quick
    add_files -fileset sim_quick -norecurse [file join $root tb tb_mic_quick.sv]
}
set_property top     tb_mic_quick   [get_filesets sim_quick]
set_property top_lib xil_defaultlib [get_filesets sim_quick]
set_property -name {xsim.simulate.runtime} -value {all} -objects [get_filesets sim_quick]
update_compile_order -fileset sim_quick
close_sim -quiet
launch_simulation -simset sim_quick
