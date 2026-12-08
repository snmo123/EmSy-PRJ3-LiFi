## zybo_z7_lifi.xdc - Zybo Z7-20 pin assignment (from Digilent Zybo-Z7-Master.xdc)
## Port names match the block design wrapper (lifi_wrapper).

## ---------- Pmod JA : XADC auxiliary channel 14 (optical input, 0..1.0 V) ----------
## JA1 = AD14P (N15), JA7 = AD14N (N16). Tie JA7 to the receiver circuit GND.
set_property -dict { PACKAGE_PIN N15 IOSTANDARD LVCMOS33 } [get_ports vauxp14]
set_property -dict { PACKAGE_PIN N16 IOSTANDARD LVCMOS33 } [get_ports vauxn14]
## vp_in / vn_in go to the dedicated XADC pins (VP_0/VN_0) automatically; unused on the board.

## ---------- Pmod JE : AXI UART Lite (Nucleo USART1, 115200 8N1) ----------
## JE1 (V12) = Zybo TX -> Nucleo PA10 (RX), JE2 (W16) = Zybo RX <- Nucleo PA9 (TX)
set_property -dict { PACKAGE_PIN V12 IOSTANDARD LVCMOS33 } [get_ports uart_txd]
set_property -dict { PACKAGE_PIN W16 IOSTANDARD LVCMOS33 PULLUP true } [get_ports uart_rxd]

## ---------- Pmod JB : oscilloscope debug outputs ----------
## JB1 dbg[0] = slicer output, JB2 dbg[1] = toggles every decoded bit (recovered clock / 2)
## JB3 dbg[2] = inside a frame, JB4 dbg[3] = clock recovery locked
set_property -dict { PACKAGE_PIN V8 IOSTANDARD LVCMOS33 } [get_ports {dbg[0]}]
set_property -dict { PACKAGE_PIN W8 IOSTANDARD LVCMOS33 } [get_ports {dbg[1]}]
set_property -dict { PACKAGE_PIN U7 IOSTANDARD LVCMOS33 } [get_ports {dbg[2]}]
set_property -dict { PACKAGE_PIN V7 IOSTANDARD LVCMOS33 } [get_ports {dbg[3]}]

## ---------- board LEDs (AXI GPIO channel 1) ----------
set_property -dict { PACKAGE_PIN M14 IOSTANDARD LVCMOS33 } [get_ports {led_tri_o[0]}]
set_property -dict { PACKAGE_PIN M15 IOSTANDARD LVCMOS33 } [get_ports {led_tri_o[1]}]
set_property -dict { PACKAGE_PIN G14 IOSTANDARD LVCMOS33 } [get_ports {led_tri_o[2]}]
set_property -dict { PACKAGE_PIN D18 IOSTANDARD LVCMOS33 } [get_ports {led_tri_o[3]}]

## ---------- switches SW0..3 + buttons BTN0..3 (AXI GPIO channel 2) ----------
set_property -dict { PACKAGE_PIN G15 IOSTANDARD LVCMOS33 } [get_ports {sw_btn_tri_i[0]}]
set_property -dict { PACKAGE_PIN P15 IOSTANDARD LVCMOS33 } [get_ports {sw_btn_tri_i[1]}]
set_property -dict { PACKAGE_PIN W13 IOSTANDARD LVCMOS33 } [get_ports {sw_btn_tri_i[2]}]
set_property -dict { PACKAGE_PIN T16 IOSTANDARD LVCMOS33 } [get_ports {sw_btn_tri_i[3]}]
set_property -dict { PACKAGE_PIN K18 IOSTANDARD LVCMOS33 } [get_ports {sw_btn_tri_i[4]}]
set_property -dict { PACKAGE_PIN P16 IOSTANDARD LVCMOS33 } [get_ports {sw_btn_tri_i[5]}]
set_property -dict { PACKAGE_PIN K19 IOSTANDARD LVCMOS33 } [get_ports {sw_btn_tri_i[6]}]
set_property -dict { PACKAGE_PIN Y16 IOSTANDARD LVCMOS33 } [get_ports {sw_btn_tri_i[7]}]

## ---------- HDMI TX (J11): hdmi_scan_out, 640x480 60 Hz DVI ----------
set_property -dict { PACKAGE_PIN H16 IOSTANDARD TMDS_33 } [get_ports hdmi_tx_clk_p]
set_property -dict { PACKAGE_PIN H17 IOSTANDARD TMDS_33 } [get_ports hdmi_tx_clk_n]
set_property -dict { PACKAGE_PIN D19 IOSTANDARD TMDS_33 } [get_ports {hdmi_tx_p[0]}]
set_property -dict { PACKAGE_PIN D20 IOSTANDARD TMDS_33 } [get_ports {hdmi_tx_n[0]}]
set_property -dict { PACKAGE_PIN C20 IOSTANDARD TMDS_33 } [get_ports {hdmi_tx_p[1]}]
set_property -dict { PACKAGE_PIN B20 IOSTANDARD TMDS_33 } [get_ports {hdmi_tx_n[1]}]
set_property -dict { PACKAGE_PIN B19 IOSTANDARD TMDS_33 } [get_ports {hdmi_tx_p[2]}]
set_property -dict { PACKAGE_PIN A20 IOSTANDARD TMDS_33 } [get_ports {hdmi_tx_n[2]}]
set_property -dict { PACKAGE_PIN E18 IOSTANDARD LVCMOS33 } [get_ports hdmi_tx_hpd]
set_false_path -from [get_ports hdmi_tx_hpd]

## debug / LED / switch signals are slow and asynchronous
set_false_path -to [get_ports {dbg[*] led_tri_o[*]}]
set_false_path -from [get_ports {sw_btn_tri_i[*] uart_rxd}]
