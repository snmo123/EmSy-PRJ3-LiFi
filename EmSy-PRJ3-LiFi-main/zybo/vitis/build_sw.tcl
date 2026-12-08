# build_sw.tcl - Vitis 2022.2 (XSCT) batch
#   platform (FSBL + FreeRTOS BSP) -> app -> BOOT.BIN (SD boot)
#
#   (Windows)  called by zybo\build_all.bat
#   (direct)   xsct zybo/vitis/build_sw.tcl
#
# Inputs : zybo/build/lifi_zybo.xsa, lifi_zybo.bit, lifi_addrmap.h (from build_hw.tcl)
# Output : zybo/build/sd/BOOT.BIN  -> copy to the SD card root (FAT32)

set script_dir [file dirname [file normalize [info script]]]
set zroot      [file normalize "$script_dir/.."]
set proot      [file normalize "$zroot/.."]
set out_dir    "$zroot/build"
set ws         "$out_dir/vitis_ws"
set xsa        "$out_dir/lifi_zybo.xsa"
set bit        "$out_dir/lifi_zybo.bit"
set plat       lifi_plat
set app        lifi_rx

# build_all.bat/.sh set LIFI_BATCH=1 -> exit when done. When sourced from the
# Vivado Tcl Console / Vitis XSCT Console, never exit (keeps the GUI open).
set lifi_batch [info exists ::env(LIFI_BATCH)]
proc die {msg} {
    puts "\n*** ERROR: $msg\n"
    if {$::lifi_batch} { exit 1 }
    error $msg
}

# shared protocol code: <repo>/common (normal) or zybo/common (zybo folder copied alone)
set common_dir ""
foreach d [list "$proot/common" "$zroot/common"] {
    if {[file exists "$d/lifi_mdec.h"]} { set common_dir $d; break }
}
if {$common_dir eq ""} {
    die "common/ folder not found. Keep the repository layout (common/ next to zybo/),
    or copy the repository's common folder into $zroot/common"
}
foreach f [list $xsa $bit "$out_dir/lifi_addrmap.h"] {
    if {![file exists $f]} { die "$f not found. Run the Vivado script first." }
}

file delete -force $ws
file mkdir $ws
setws $ws

# ------------------------------------------------------------ platform (FSBL included)
platform create -name $plat -hw $xsa -proc ps7_cortexa9_0 -os freertos10_xilinx -out $ws
platform active $plat
set dom [domain active]
puts "INFO: FreeRTOS domain = $dom"

# FreeRTOS kernel options (names differ slightly between releases: failures are ignored)
set bsp_cfg {
    stdin                    ps7_uart_1
    stdout                   ps7_uart_1
    tick_rate                1000
    max_priorities           8
    minimal_stack_size       256
    total_heap_size          1048576
    use_preemption           true
    use_mutexes              true
    use_recursive_mutexes    true
    use_counting_semaphores  true
    use_queue_sets           true
    use_timers               true
    timer_task_priority      6
    timer_command_queue_length 32
    timer_task_stack_depth   1024
    use_task_notifications   true
    check_for_stack_overflow 2
    use_idle_hook            true
    use_malloc_failed_hook   true
    use_trace_facility       true
}
foreach {k v} $bsp_cfg {
    if {[catch {bsp config $k $v} err]} {
        puts "WARNING: bsp config $k $v failed (ignored): $err"
    }
}
platform generate

# ------------------------------------------------------------ application
set made 0
foreach tmpl {{Empty Application(C)} {FreeRTOS Hello World}} {
    if {![catch {app create -name $app -platform $plat -domain $dom -template $tmpl -lang c} err]} {
        puts "INFO: template = $tmpl"
        set made 1
        break
    }
    puts "WARNING: template '$tmpl' failed: $err"
}
if {!$made} { die "app create failed" }

set app_src "$ws/$app/src"
# remove the template's example source
foreach f [glob -nocomplain "$app_src/freertos_hello_world.c" "$app_src/helloworld.c"] {
    file delete -force $f
}
# copy sources: app + common protocol + address map
foreach f [glob "$zroot/sw/src/*.c" "$zroot/sw/src/*.h" "$common_dir/*.c" "$common_dir/*.h"] {
    file copy -force $f $app_src
}
file copy -force "$out_dir/lifi_addrmap.h" $app_src

# Some freertos10_xilinx BSP releases build libfreertos.a without stream_buffer.c
# (stream/message buffers -> undefined xStreamBuffer*). Add the kernel file only then.
set frlib [lindex [glob -nocomplain "$ws/$plat/export/$plat/sw/$plat/*/bsplib/lib/libfreertos.a"] 0]
set has_sb 0
if {$frlib ne ""} {
    set fh [open $frlib r]; fconfigure $fh -translation binary
    set has_sb [expr {[string first "xStreamBufferGenericCreate" [read $fh]] >= 0}]
    close $fh
}
if {!$has_sb} {
    puts "INFO: BSP libfreertos.a has no stream buffer -> adding sw/freertos_extra/stream_buffer.c"
    file copy -force "$zroot/sw/freertos_extra/stream_buffer.c" $app_src
}

catch {app config -name $app -add compiler-misc {-std=gnu11}}
catch {app config -name $app -add define-compiler-symbols {LIFI_ZYBO=1}}
app config -name $app build-config release
app build -name $app

set elf [lindex [glob -nocomplain "$ws/$app/Release/$app.elf" "$ws/$app/Debug/$app.elf"] 0]
if {$elf eq ""} {
    # app build hides compiler messages: rerun make to show them
    foreach cfg {Release Debug} {
        if {[file exists "$ws/$app/$cfg/makefile"]} {
            set here [pwd]
            cd "$ws/$app/$cfg"
            catch {exec make all 2>@1} out
            cd $here
            puts "\n---------------- compiler output ($cfg) ----------------"
            foreach line [split $out "\n"] {
                if {[regexp -nocase {error|undefined reference|no such file|warning: implicit} $line]} { puts $line }
            }
            puts "---------------------------------------------------------"
            break
        }
    }
    die "app build failed: see the compiler output above"
}

# ------------------------------------------------------------ find the FSBL
set fsbl ""
foreach pat [list \
        "$ws/$plat/export/$plat/sw/$plat/boot/fsbl.elf" \
        "$ws/$plat/zynq_fsbl/fsbl.elf" \
        "$ws/$plat/zynq_fsbl/Release/zynq_fsbl.elf"] {
    if {[file exists $pat]} { set fsbl $pat; break }
}
if {$fsbl eq ""} {
    set cand [glob -nocomplain -directory "$ws/$plat" -types f -tails */*fsbl*.elf */*/*fsbl*.elf */*/*/*/*/fsbl.elf]
    if {[llength $cand]} { set fsbl "$ws/$plat/[lindex $cand 0]" }
}
if {$fsbl eq ""} { die "fsbl.elf not found" }
puts "INFO: FSBL = $fsbl"

# ------------------------------------------------------------ BOOT.BIN
set sd "$out_dir/sd"
file mkdir $sd
set bif "$out_dir/boot.bif"
set fh [open $bif w]
puts $fh "the_ROM_image:"
puts $fh "\{"
puts $fh "  \[bootloader\] $fsbl"
puts $fh "  $bit"
puts $fh "  $elf"
puts $fh "\}"
close $fh

set bootgen_ok 0
foreach cmd [list bootgen bootgen.bat] {
    if {![catch {exec $cmd -arch zynq -image $bif -o "$sd/BOOT.BIN" -w on} msg]} {
        set bootgen_ok 1
        break
    }
    puts "WARNING: $cmd failed: $msg"
}
if {!$bootgen_ok && [info exists ::env(XILINX_VITIS)]} {
    set bg [file join $::env(XILINX_VITIS) bin bootgen]
    if {![catch {exec $bg -arch zynq -image $bif -o "$sd/BOOT.BIN" -w on} msg]} { set bootgen_ok 1 }
}
if {!$bootgen_ok} { die "bootgen failed. Run it by hand in a Vitis shell: bootgen -arch zynq -image $bif -o $sd/BOOT.BIN -w on" }
file copy -force $elf "$sd/lifi_rx.elf"

puts "\n================================================================"
puts " Vitis done"
puts "   BOOT.BIN : $sd/BOOT.BIN   (copy to the SD card root, FAT32)"
puts "   ELF      : $elf"
puts "================================================================\n"
if {$lifi_batch} { exit 0 }
