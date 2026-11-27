## -----------------------------------------------------------------------------
## mic_fft_boolean.xdc  --  constraints for mic_fft_board_top on the Boolean Board
##
## FILL IN EVERY "??" BELOW with the PACKAGE_PIN from the Boolean Board master
## XDC (Real Digital, "Boolean_Board.xdc" / board reference manual).
## Vivado will refuse to run implementation until they are all real pins.
##
##   clk_100mhz : the 100 MHz oscillator pin
##   btn_rst    : any push button (active high)
##   sw[3:0]    : slide switches SW0..SW3
##   uart_txd   : FPGA pin that goes INTO the USB-UART bridge (the bridge's RX;
##                in master XDCs it is often named uart_rxd_out or similar --
##                pick the one whose direction is FPGA -> PC)
##   i2s_*/sd_* : the header the mics are on, pins 1, 2, 4, 7
##   led[4:0]   : LED0..LED4
## -----------------------------------------------------------------------------

## ---- 100 MHz clock ----
set_property -dict {PACKAGE_PIN F14 IOSTANDARD LVCMOS33} [get_ports clk_100mhz]
create_clock -period 10.000 -name sys_clk_100 [get_ports clk_100mhz]
## clk_wiz_0 creates the 12.288 MHz generated clock automatically.

## ---- reset button ----
set_property -dict {PACKAGE_PIN J2 IOSTANDARD LVCMOS33} [get_ports btn_rst]

## ---- switches ----
set_property -dict {PACKAGE_PIN V2 IOSTANDARD LVCMOS33} [get_ports {sw[0]}]
set_property -dict {PACKAGE_PIN U2 IOSTANDARD LVCMOS33} [get_ports {sw[1]}]
set_property -dict {PACKAGE_PIN U1 IOSTANDARD LVCMOS33} [get_ports {sw[2]}]
set_property -dict {PACKAGE_PIN T2 IOSTANDARD LVCMOS33} [get_ports {sw[3]}]

## ---- INMP441 header ----
set_property -dict {PACKAGE_PIN T6 IOSTANDARD LVCMOS33}          [get_ports i2s_sck]   ;# header pin 1
set_property -dict {PACKAGE_PIN T5 IOSTANDARD LVCMOS33}          [get_ports i2s_ws]    ;# header pin 2
set_property -dict {PACKAGE_PIN T4 IOSTANDARD LVCMOS33 PULLDOWN TRUE} [get_ports sd_mic2] ;# header pin 4
set_property -dict {PACKAGE_PIN R7 IOSTANDARD LVCMOS33 PULLDOWN TRUE} [get_ports sd_mic3] ;# header pin 7
## PULLDOWN: the mic tri-states SD for half of every frame; the datasheet
## recommends a 100k pull-down. The internal one is fine for this use.

## ---- USB-UART (FPGA -> PC) ----
set_property -dict {PACKAGE_PIN U11 IOSTANDARD LVCMOS33} [get_ports uart_txd]

## ---- LEDs ----
set_property -dict {PACKAGE_PIN G1 IOSTANDARD LVCMOS33} [get_ports {led[0]}]
set_property -dict {PACKAGE_PIN G2 IOSTANDARD LVCMOS33} [get_ports {led[1]}]
set_property -dict {PACKAGE_PIN F1 IOSTANDARD LVCMOS33} [get_ports {led[2]}]
set_property -dict {PACKAGE_PIN F2 IOSTANDARD LVCMOS33} [get_ports {led[3]}]
set_property -dict {PACKAGE_PIN E1 IOSTANDARD LVCMOS33} [get_ports {led[4]}]

## ---- timing exceptions for slow I/O ----
## The I2S timing is guaranteed by the sampling phase chosen in inmp441_rx.v
## (SCK = clk/4, data captured 1 clk after the SCK rising edge, IOB flops),
## not by static timing. Buttons/switches are asynchronous and synchronised
## in RTL. LEDs and UART are slow.
set_false_path -from [get_ports {btn_rst sw[*] sd_mic2 sd_mic3}]
set_false_path -to   [get_ports {i2s_sck i2s_ws uart_txd led[*]}]

## ---- bitstream ----
set_property CFGBVS VCCO        [current_design]
set_property CONFIG_VOLTAGE 3.3 [current_design]

## =============================================================================
## ADDED for the note display (note_finder + seg7_note). Pins from the Boolean
## master XDC. Nothing above this block was changed.
## =============================================================================

## ---- octave-check strength: SW5:SW4 = 00 -> 0.1 (golden), 01 -> 0.05, 10 -> 0.02, 11 -> 0.01
set_property -dict {PACKAGE_PIN T1 IOSTANDARD LVCMOS33} [get_ports {sw[4]}]
set_property -dict {PACKAGE_PIN R2 IOSTANDARD LVCMOS33} [get_ports {sw[5]}]

## ---- 7-segment display 0 (shows the note) ----
set_property -dict {PACKAGE_PIN D5 IOSTANDARD LVCMOS33} [get_ports {D0_AN[0]}]
set_property -dict {PACKAGE_PIN C4 IOSTANDARD LVCMOS33} [get_ports {D0_AN[1]}]
set_property -dict {PACKAGE_PIN C7 IOSTANDARD LVCMOS33} [get_ports {D0_AN[2]}]
set_property -dict {PACKAGE_PIN A8 IOSTANDARD LVCMOS33} [get_ports {D0_AN[3]}]
set_property -dict {PACKAGE_PIN D7 IOSTANDARD LVCMOS33} [get_ports {D0_SEG[0]}]
set_property -dict {PACKAGE_PIN C5 IOSTANDARD LVCMOS33} [get_ports {D0_SEG[1]}]
set_property -dict {PACKAGE_PIN A5 IOSTANDARD LVCMOS33} [get_ports {D0_SEG[2]}]
set_property -dict {PACKAGE_PIN B7 IOSTANDARD LVCMOS33} [get_ports {D0_SEG[3]}]
set_property -dict {PACKAGE_PIN A7 IOSTANDARD LVCMOS33} [get_ports {D0_SEG[4]}]
set_property -dict {PACKAGE_PIN D6 IOSTANDARD LVCMOS33} [get_ports {D0_SEG[5]}]
set_property -dict {PACKAGE_PIN B5 IOSTANDARD LVCMOS33} [get_ports {D0_SEG[6]}]
set_property -dict {PACKAGE_PIN A6 IOSTANDARD LVCMOS33} [get_ports {D0_SEG[7]}]

## ---- 7-segment display 1 (driven dark; if left unconstrained its pins
##      would float and could light random segments) ----
set_property -dict {PACKAGE_PIN H3 IOSTANDARD LVCMOS33} [get_ports {D1_AN[0]}]
set_property -dict {PACKAGE_PIN J4 IOSTANDARD LVCMOS33} [get_ports {D1_AN[1]}]
set_property -dict {PACKAGE_PIN F3 IOSTANDARD LVCMOS33} [get_ports {D1_AN[2]}]
set_property -dict {PACKAGE_PIN E4 IOSTANDARD LVCMOS33} [get_ports {D1_AN[3]}]
set_property -dict {PACKAGE_PIN F4 IOSTANDARD LVCMOS33} [get_ports {D1_SEG[0]}]
set_property -dict {PACKAGE_PIN J3 IOSTANDARD LVCMOS33} [get_ports {D1_SEG[1]}]
set_property -dict {PACKAGE_PIN D2 IOSTANDARD LVCMOS33} [get_ports {D1_SEG[2]}]
set_property -dict {PACKAGE_PIN C2 IOSTANDARD LVCMOS33} [get_ports {D1_SEG[3]}]
set_property -dict {PACKAGE_PIN B1 IOSTANDARD LVCMOS33} [get_ports {D1_SEG[4]}]
set_property -dict {PACKAGE_PIN H4 IOSTANDARD LVCMOS33} [get_ports {D1_SEG[5]}]
set_property -dict {PACKAGE_PIN D1 IOSTANDARD LVCMOS33} [get_ports {D1_SEG[6]}]
set_property -dict {PACKAGE_PIN C1 IOSTANDARD LVCMOS33} [get_ports {D1_SEG[7]}]

## ---- 7-seg outputs are slow (multiplexed at ~750 Hz) ----
set_false_path -to [get_ports {D0_AN[*] D0_SEG[*] D1_AN[*] D1_SEG[*]}]

## =============================================================================
## ADDED for direction finding (gcc_dir). Nothing above this block was changed.
## =============================================================================
## SW6: 0 = "sub" (quality check + sub-sample interpolation), 1 = "int" (like the Python)
set_property -dict {PACKAGE_PIN R1 IOSTANDARD LVCMOS33} [get_ports {sw[6]}]

## =============================================================================
## ADDED for the merge: the mic receiver (inmp441_rx100_dual) runs on the 100 MHz
## input clock and hands samples to the 12.288 MHz domain through a toggle
## synchroniser. The two clocks are treated as asynchronous.
## =============================================================================
set_clock_groups -asynchronous -group [get_clocks sys_clk_100] -group [get_clocks -of_objects [get_pins u_clk/clk_out1]]
