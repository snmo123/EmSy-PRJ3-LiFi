# run_jtag.tcl - run over JTAG without the SD card (fast development loop)
#   boot jumper JP5 = JTAG, USB (PROG/UART) connected, then:
#   xsct zybo/vitis/run_jtag.tcl
set script_dir [file dirname [file normalize [info script]]]
set out_dir    [file normalize "$script_dir/../build"]
set ws         "$out_dir/vitis_ws"
set elf        [lindex [glob -nocomplain "$ws/lifi_rx/Release/lifi_rx.elf" "$ws/lifi_rx/Debug/lifi_rx.elf"] 0]
set init       [lindex [glob -nocomplain "$ws/lifi_plat/hw/ps7_init.tcl" "$ws/lifi_plat/export/lifi_plat/hw/ps7_init.tcl"] 0]

connect
targets -set -nocase -filter {name =~ "APU*"}
rst -system
after 1000
targets -set -nocase -filter {name =~ "xc7z*"}
fpga -file "$out_dir/lifi_zybo.bit"
targets -set -nocase -filter {name =~ "APU*"}
source $init
ps7_init
ps7_post_config
targets -set -nocase -filter {name =~ "*A9*#0"}
dow $elf
con
puts "running: connect the PC viewer at 921600 bps"
