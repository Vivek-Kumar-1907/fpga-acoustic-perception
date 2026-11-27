## -----------------------------------------------------------------------------
## mic_level_boolean.xdc  --  constraints for mic_level_top on the Boolean Board
## Pins taken from the user's mic_fft_boolean.xdc (Boolean Board, xc7s50csga324-1).
## No clock wizard here: the I2S receiver runs directly on the 100 MHz clock.
## -----------------------------------------------------------------------------

## ---- 100 MHz clock ----
set_property -dict {PACKAGE_PIN F14 IOSTANDARD LVCMOS33} [get_ports clk_100mhz]
create_clock -period 10.000 -name sys_clk_100 [get_ports clk_100mhz]

## ---- reset button (active high) ----
set_property -dict {PACKAGE_PIN J2 IOSTANDARD LVCMOS33} [get_ports btn_rst]

## ---- switches ----
set_property -dict {PACKAGE_PIN V2 IOSTANDARD LVCMOS33} [get_ports {sw[0]}]
set_property -dict {PACKAGE_PIN U2 IOSTANDARD LVCMOS33} [get_ports {sw[1]}]
set_property -dict {PACKAGE_PIN U1 IOSTANDARD LVCMOS33} [get_ports {sw[2]}]
set_property -dict {PACKAGE_PIN T2 IOSTANDARD LVCMOS33} [get_ports {sw[3]}]

## ---- INMP441 header ----
set_property -dict {PACKAGE_PIN T6 IOSTANDARD LVCMOS33}               [get_ports i2s_sck]  ;# header pin 1
set_property -dict {PACKAGE_PIN T5 IOSTANDARD LVCMOS33}               [get_ports i2s_ws]   ;# header pin 2
set_property -dict {PACKAGE_PIN T4 IOSTANDARD LVCMOS33 PULLDOWN TRUE} [get_ports sd_mic2]  ;# header pin 4 (sw3 = 0)
set_property -dict {PACKAGE_PIN R7 IOSTANDARD LVCMOS33 PULLDOWN TRUE} [get_ports sd_mic3]  ;# header pin 7 (sw3 = 1)
## PULLDOWN: the mic tri-states SD for half of every frame.

## ---- USB-UART (FPGA -> PC), held idle for now ----
set_property -dict {PACKAGE_PIN U11 IOSTANDARD LVCMOS33} [get_ports uart_txd]

## ---- LEDs ----
set_property -dict {PACKAGE_PIN G1 IOSTANDARD LVCMOS33} [get_ports {led[0]}]
set_property -dict {PACKAGE_PIN G2 IOSTANDARD LVCMOS33} [get_ports {led[1]}]
set_property -dict {PACKAGE_PIN F1 IOSTANDARD LVCMOS33} [get_ports {led[2]}]
set_property -dict {PACKAGE_PIN F2 IOSTANDARD LVCMOS33} [get_ports {led[3]}]
set_property -dict {PACKAGE_PIN E1 IOSTANDARD LVCMOS33} [get_ports {led[4]}]

## ---- timing exceptions for slow / asynchronous I/O ----
## SD is double-flopped inside inmp441_i2s_master_rx and sampled ~130 ns after
## the mic changes it, so I2S timing is set by the RTL, not static timing.
set_false_path -from [get_ports {btn_rst sw[*] sd_mic2 sd_mic3}]
set_false_path -to   [get_ports {i2s_sck i2s_ws uart_txd led[*]}]

## ---- bitstream ----
set_property CFGBVS VCCO        [current_design]
set_property CONFIG_VOLTAGE 3.3 [current_design]
