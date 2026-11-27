# Program the Boolean Board over USB (volatile; lost at power-off).
# Run from the fpga/ folder with the board plugged in and switched on:
#   vivado -mode batch -source scripts/program_board.tcl
# Optional: -tclargs path/to/other.bit
set here [file normalize [file dirname [info script]]/..]
set bit  $here/build/mic_level/mic_level_top.bit
if {[llength $argv] > 0} { set bit [lindex $argv 0] }

open_hw_manager
connect_hw_server
open_hw_target
set dev [lindex [get_hw_devices xc7s50*] 0]
current_hw_device $dev
set_property PROGRAM.FILE $bit $dev
program_hw_devices $dev
puts "PROGRAMMED: $bit"
close_hw_manager
