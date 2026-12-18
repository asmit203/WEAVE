# SPDX-License-Identifier: Apache-2.0
# WEAVE timing constraints: LibreLane's base.sdc (3.1.0rc1) with one change.
#
# Clock uncertainty is split: 0.25 ns for setup (as the template), 0.05 ns
# for hold. Jitter does not reach hold checks: launch and capture use the
# same clock edge. The hold value covers residual clock-tree error on top of
# propagated (real) clock latencies, the 5% early/late derate and CRPR.
# In M2 the shared 0.25 ns cost ~2,300 hold buffers (~2% utilization);
# see docs/architecture.md D12.

set clock_name [lindex $::env(CLOCK_PORT) 0]
set clk_input [get_port $clock_name]
set clk_indx [lsearch [all_inputs] $clk_input]
set all_inputs_wo_clk [lreplace [all_inputs] $clk_indx $clk_indx ""]

if { ![info exists ::env(SYNTH_CLK_DRIVING_CELL)] } {
    set ::env(SYNTH_CLK_DRIVING_CELL) $::env(SYNTH_DRIVING_CELL)
}
set_driving_cell \
    -lib_cell [lindex [split $::env(SYNTH_CLK_DRIVING_CELL) "/"] 0] \
    -pin [lindex [split $::env(SYNTH_CLK_DRIVING_CELL) "/"] 1] \
    $clk_input

create_clock $clk_input -name $clock_name -period $::env(CLOCK_PERIOD)
set clocks [get_clocks $clock_name]

set io_delay [expr $::env(CLOCK_PERIOD) * $::env(IO_DELAY_CONSTRAINT) / 100]
set_input_delay $io_delay -clock $clocks $all_inputs_wo_clk
set_output_delay $io_delay -clock $clocks [all_outputs]

set_max_fanout $::env(MAX_FANOUT_CONSTRAINT) [current_design]
if { [info exists ::env(MAX_TRANSITION_CONSTRAINT)] } {
    set_max_transition $::env(MAX_TRANSITION_CONSTRAINT) [current_design]
}
if { [info exists ::env(MAX_CAPACITANCE_CONSTRAINT)] } {
    set_max_capacitance $::env(MAX_CAPACITANCE_CONSTRAINT) [current_design]
}

set_driving_cell \
    -lib_cell [lindex [split $::env(SYNTH_DRIVING_CELL) "/"] 0] \
    -pin [lindex [split $::env(SYNTH_DRIVING_CELL) "/"] 1] \
    $all_inputs_wo_clk
set_load [expr $::env(OUTPUT_CAP_LOAD) / 1000.0] [all_outputs]

set_clock_uncertainty -setup $::env(CLOCK_UNCERTAINTY_CONSTRAINT) $clocks
set_clock_uncertainty -hold 0.05 $clocks
set_clock_transition $::env(CLOCK_TRANSITION_CONSTRAINT) $clocks

set_timing_derate -early [expr 1 - $::env(TIME_DERATING_CONSTRAINT) / 100.0]
set_timing_derate -late  [expr 1 + $::env(TIME_DERATING_CONSTRAINT) / 100.0]

if { [info exists ::env(OPENLANE_SDC_IDEAL_CLOCKS)] && $::env(OPENLANE_SDC_IDEAL_CLOCKS) } {
    unset_propagated_clock [all_clocks]
} else {
    set_propagated_clock [all_clocks]
}

# Placement and routing fanout target. Final STA uses weave.sdc.
set_max_fanout 8 [current_design]
