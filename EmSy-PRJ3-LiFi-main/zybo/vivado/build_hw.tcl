# build_hw.tcl - Vivado 2022.2 batch: project -> block design -> bitstream -> XSA
#
#   (Windows)  called by zybo\build_all.bat
#   (direct)   vivado -mode batch -source zybo/vivado/build_hw.tcl -tclargs [jobs]
#
# Outputs (zybo/build/)
#   lifi_zybo.xsa     hardware for the Vitis platform (bitstream included)
#   lifi_zybo.bit     bitstream for BOOT.BIN
#   lifi_addrmap.h    assigned base addresses / IRQ ids (copied into the app)
#   reports/          utilization + timing (headroom for future accelerators)

set script_dir [file dirname [file normalize [info script]]]
set zroot      [file normalize "$script_dir/.."]
set out_dir    "$zroot/build"
set proj_dir   "$out_dir/vivado_proj"
set proj_name  lifi_zybo
set part       xc7z020clg400-1
set jobs       4
if {[info exists argc] && $argc > 0 && [string is integer -strict [lindex $argv 0]]} { set jobs [lindex $argv 0] }

# build_all.bat/.sh set LIFI_BATCH=1 -> exit when done. When sourced from the
# Vivado Tcl Console / Vitis XSCT Console, never exit (keeps the GUI open).
set lifi_batch [info exists ::env(LIFI_BATCH)]
proc die {msg} {
    puts "\n*** ERROR: $msg\n"
    if {$::lifi_batch} { exit 1 }
    error $msg
}

# Vivado often fails on paths with spaces or non-ASCII characters
if {[regexp {[^\x21-\x7E/:\\]} $zroot]} {
    puts "WARNING: path contains spaces/non-ASCII characters: $zroot"
    puts "         if the build fails, move the repository to a short path such as C:/lifi"
}

proc ipdef {name} {
    set defs [lsort [get_ipdefs -all "xilinx.com:ip:${name}:*"]]
    if {[llength $defs] == 0} { die "IP definition not found: $name" }
    return [lindex $defs end]
}

file mkdir $out_dir
file mkdir "$out_dir/reports"

# ------------------------------------------------------------ project
# Board files: Vivado install dir, Xilinx Board Store (xhub), or a local copy at
# zybo/boards/ (put Digilent's zybo-z7-20 folder there - no admin rights needed).
if {[file isdirectory "$zroot/boards"]} {
    set rp [get_param board.repoPaths]
    set_param board.repoPaths [concat [list [file normalize "$zroot/boards"]] $rp]
    puts "INFO: board repo added: $zroot/boards"
}
create_project $proj_name $proj_dir -part $part -force
set bp [lindex [lsort [get_board_parts -quiet -latest_file_version "*zybo-z7-20*"]] end]
if {$bp eq ""} {
    die "Zybo Z7-20 board files are not installed. Either
    (a) in this Tcl Console (internet needed):
          xhub::refresh_catalog \[xhub::get_xstores xilinx_board_store\]
          xhub::install \[xhub::get_xitems *zybo-z7-20*\]
    (b) copy new/board_files/zybo-z7-20 from github.com/Digilent/vivado-boards to
          <repo>/zybo/boards/zybo-z7-20   or   <Vivado>/2022.2/data/boards/board_files/
    then run this script again (docs/BUILD_RUN.md 1.1)."
}
set_property board_part $bp [current_project]
puts "INFO: board_part = $bp"

add_files -norecurse [glob "$zroot/rtl/*.v"]
add_files -fileset constrs_1 -norecurse "$zroot/constraints/zybo_z7_lifi.xdc"
update_compile_order -fileset sources_1

# ------------------------------------------------------------ block design
create_bd_design lifi

set ps7 [create_bd_cell -type ip -vlnv [ipdef processing_system7] ps7]
apply_bd_automation -rule xilinx.com:bd_rule:processing_system7 \
    -config {make_external "FIXED_IO, DDR" apply_board_preset "1" Master "Disable" Slave "Disable"} $ps7
# On top of the board preset (DDR3, UART1=MIO48/49, SD0=MIO40..47, USB, ENET)
set_property -dict [list \
    CONFIG.PCW_FPGA0_PERIPHERAL_FREQMHZ {100} \
    CONFIG.PCW_USE_M_AXI_GP0 {1} \
    CONFIG.PCW_USE_FABRIC_INTERRUPT {1} \
    CONFIG.PCW_IRQ_F2P_INTR {1} \
    CONFIG.PCW_UART1_PERIPHERAL_ENABLE {1} \
    CONFIG.PCW_UART1_BAUD_RATE {115200} \
    CONFIG.PCW_SD0_PERIPHERAL_ENABLE {1} \
    CONFIG.PCW_TTC0_PERIPHERAL_ENABLE {1} \
] $ps7

# Optical receiver (RTL module reference)
set rx [create_bd_cell -type module -reference lifi_rx_top lifi_rx_0]

# HDMI TX output: scan map / picture / class (RTL module reference, own MMCM 25/125 MHz)
set hd [create_bd_cell -type module -reference hdmi_scan_out hdmi_0]

# ACK/NAK channel to the Nucleo
set ul [create_bd_cell -type ip -vlnv [ipdef axi_uartlite] axi_uartlite_0]
set_property -dict [list CONFIG.C_BAUDRATE {115200} CONFIG.C_DATA_BITS {8} CONFIG.C_USE_PARITY {0}] $ul

# Board LEDs (4) / switches + buttons (8)
set gp [create_bd_cell -type ip -vlnv [ipdef axi_gpio] axi_gpio_0]
set_property -dict [list \
    CONFIG.C_GPIO_WIDTH {4} CONFIG.C_ALL_OUTPUTS {1} \
    CONFIG.C_IS_DUAL {1} CONFIG.C_GPIO2_WIDTH {8} CONFIG.C_ALL_INPUTS_2 {1} \
    CONFIG.C_INTERRUPT_PRESENT {1} \
] $gp

# AXI connections (interconnect + reset are created automatically)
foreach slv [list lifi_rx_0/s_axi hdmi_0/s_axi axi_uartlite_0/S_AXI axi_gpio_0/S_AXI] {
    apply_bd_automation -rule xilinx.com:bd_rule:axi4 \
        -config [list Master {/ps7/M_AXI_GP0} Clk_master {Auto} Clk_slave {Auto} Clk_xbar {Auto} \
                     intc_ip {Auto} master_apm {0}] \
        [get_bd_intf_pins $slv]
}

# Interrupts: IRQ_F2P[0]=61 receiver, [1]=62 UART Lite, [2]=63 GPIO, [3]=64 spare (expansion)
set cc [create_bd_cell -type ip -vlnv [ipdef xlconcat] irq_concat]
set_property CONFIG.NUM_PORTS {4} $cc
set k0 [create_bd_cell -type ip -vlnv [ipdef xlconstant] irq_spare]
set_property -dict [list CONFIG.CONST_WIDTH {1} CONFIG.CONST_VAL {0}] $k0
connect_bd_net [get_bd_pins lifi_rx_0/irq]            [get_bd_pins irq_concat/In0]
connect_bd_net [get_bd_pins axi_uartlite_0/interrupt] [get_bd_pins irq_concat/In1]
connect_bd_net [get_bd_pins axi_gpio_0/ip2intc_irpt]  [get_bd_pins irq_concat/In2]
connect_bd_net [get_bd_pins irq_spare/dout]           [get_bd_pins irq_concat/In3]
connect_bd_net [get_bd_pins irq_concat/dout]          [get_bd_pins ps7/IRQ_F2P]

# External ports
foreach p {vauxp14 vauxn14 vp_in vn_in} {
    create_bd_port -dir I $p
    connect_bd_net [get_bd_ports $p] [get_bd_pins lifi_rx_0/$p]
}
create_bd_port -dir O -from 3 -to 0 dbg
connect_bd_net [get_bd_ports dbg] [get_bd_pins lifi_rx_0/dbg]

# HDMI TX (Zybo HDMI TX connector J11)
create_bd_port -dir I hdmi_tx_hpd
connect_bd_net [get_bd_ports hdmi_tx_hpd] [get_bd_pins hdmi_0/hdmi_hpd]
create_bd_port -dir O hdmi_tx_clk_p
create_bd_port -dir O hdmi_tx_clk_n
connect_bd_net [get_bd_ports hdmi_tx_clk_p] [get_bd_pins hdmi_0/hdmi_clk_p]
connect_bd_net [get_bd_ports hdmi_tx_clk_n] [get_bd_pins hdmi_0/hdmi_clk_n]
create_bd_port -dir O -from 2 -to 0 hdmi_tx_p
create_bd_port -dir O -from 2 -to 0 hdmi_tx_n
connect_bd_net [get_bd_ports hdmi_tx_p] [get_bd_pins hdmi_0/hdmi_d_p]
connect_bd_net [get_bd_ports hdmi_tx_n] [get_bd_pins hdmi_0/hdmi_d_n]

create_bd_intf_port -mode Master -vlnv xilinx.com:interface:uart_rtl:1.0 uart
connect_bd_intf_net [get_bd_intf_pins axi_uartlite_0/UART] [get_bd_intf_ports uart]
create_bd_intf_port -mode Master -vlnv xilinx.com:interface:gpio_rtl:1.0 led
connect_bd_intf_net [get_bd_intf_pins axi_gpio_0/GPIO] [get_bd_intf_ports led]
create_bd_intf_port -mode Master -vlnv xilinx.com:interface:gpio_rtl:1.0 sw_btn
connect_bd_intf_net [get_bd_intf_pins axi_gpio_0/GPIO2] [get_bd_intf_ports sw_btn]

# Fixed addresses (same as the defaults in sw/src/lifi_regs.h)
assign_bd_address
array set want {
    lifi_rx_0      {0x43C00000 64K}
    hdmi_0         {0x43C10000 64K}
    axi_uartlite_0 {0x42C00000 64K}
    axi_gpio_0     {0x41200000 64K}
}
foreach seg [get_bd_addr_segs -of_objects [get_bd_addr_spaces ps7/Data]] {
    foreach key [array names want] {
        if {[string match "*${key}*" [get_property NAME $seg]]} {
            set_property range  [lindex $want($key) 1] $seg
            set_property offset [lindex $want($key) 0] $seg
        }
    }
}

regenerate_bd_layout
validate_bd_design
save_bd_design

# Address map header
set fh [open "$out_dir/lifi_addrmap.h" w]
puts $fh "/* generated by zybo/vivado/build_hw.tcl - do not edit */"
puts $fh "#ifndef LIFI_ADDRMAP_H\n#define LIFI_ADDRMAP_H"
foreach seg [get_bd_addr_segs -of_objects [get_bd_addr_spaces ps7/Data]] {
    set n [get_property NAME $seg]
    foreach {key macro} {lifi_rx_0 LIFI_RX_BASE hdmi_0 LIFI_HDMI_BASE axi_uartlite_0 LIFI_UARTLITE_BASE axi_gpio_0 LIFI_GPIO_BASE} {
        if {[string match "*${key}*" $n]} {
            puts $fh [format "#define %-20s 0x%08XU" $macro [get_property OFFSET $seg]]
        }
    }
}
puts $fh "#define LIFI_IRQ_RX           61U  /* IRQ_F2P\[0\] */"
puts $fh "#define LIFI_IRQ_UARTLITE     62U  /* IRQ_F2P\[1\] */"
puts $fh "#define LIFI_IRQ_GPIO         63U  /* IRQ_F2P\[2\] */"
puts $fh "#define LIFI_IRQ_SPARE        64U  /* IRQ_F2P\[3\] spare */"
puts $fh "#endif"
close $fh

# ------------------------------------------------------------ synthesis / implementation
set bd_file [get_files lifi.bd]
generate_target all $bd_file
set wrapper [make_wrapper -files $bd_file -top]
add_files -norecurse $wrapper
set_property top lifi_wrapper [current_fileset]
update_compile_order -fileset sources_1

# The dedicated XADC pins (vp/vn) need no IOSTANDARD: lower these DRCs to warnings
set pre "$out_dir/pre_bitstream.tcl"
set fh [open $pre w]
puts $fh "set_property SEVERITY {Warning} \[get_drc_checks NSTD-1\]"
puts $fh "set_property SEVERITY {Warning} \[get_drc_checks UCIO-1\]"
close $fh
set_property STEPS.WRITE_BITSTREAM.TCL.PRE $pre [get_runs impl_1]

launch_runs impl_1 -to_step write_bitstream -jobs $jobs
wait_on_run impl_1
if {[get_property PROGRESS [get_runs impl_1]] ne "100%"} {
    die "implementation failed: see $proj_dir/$proj_name.runs/impl_1/runme.log"
}

open_run impl_1
report_utilization    -file "$out_dir/reports/utilization.txt"
report_utilization    -hierarchical -file "$out_dir/reports/utilization_hier.txt"
report_timing_summary -file "$out_dir/reports/timing.txt"
set wns [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
puts "INFO: worst setup slack (WNS) = $wns ns"
if {$wns < 0} { puts "WARNING: timing not met (WNS < 0), see reports/timing.txt" }

set bit [lindex [glob -nocomplain "$proj_dir/$proj_name.runs/impl_1/*.bit"] 0]
if {$bit eq ""} { die "bitstream not found" }
file copy -force $bit "$out_dir/lifi_zybo.bit"
write_hw_platform -fixed -include_bit -force -file "$out_dir/lifi_zybo.xsa"

puts "\n================================================================"
puts " Vivado done"
puts "   XSA : $out_dir/lifi_zybo.xsa"
puts "   BIT : $out_dir/lifi_zybo.bit"
puts "   UTIL: $out_dir/reports/utilization.txt"
puts "================================================================\n"
if {$lifi_batch} { exit 0 }
