# ==============================================================================
# SDC Timing Constraints for Topic 10: AHB-Lite to APB Subsystem
# Target: Altera Cyclone IV E EP4CE115F29C7 (Terasic DE2-115)
# Clock: 50 MHz (20.000 ns period)
# ==============================================================================

# 50 MHz Board Oscillator Clock
create_clock -name {CLOCK_50} -period 20.000 -waveform { 0.000 10.000 } [get_ports {CLOCK_50}]

# Automatically derive clock uncertainty
derive_clock_uncertainty

# False Paths for Asynchronous / Static Inputs
set_false_path -from [get_ports {KEY[*]}] -to [all_clocks]
set_false_path -from [get_ports {SW[*]}]  -to [all_clocks]
set_false_path -from [get_ports {UART_RXD}] -to [all_clocks]

# False Paths for Slow Board Peripherals Outputs
set_false_path -from [all_clocks] -to [get_ports {LEDR[*]}]
set_false_path -from [all_clocks] -to [get_ports {LEDG[*]}]
set_false_path -from [all_clocks] -to [get_ports {HEX0[*]}]
set_false_path -from [all_clocks] -to [get_ports {HEX1[*]}]
set_false_path -from [all_clocks] -to [get_ports {HEX2[*]}]
set_false_path -from [all_clocks] -to [get_ports {HEX3[*]}]
set_false_path -from [all_clocks] -to [get_ports {HEX4[*]}]
set_false_path -from [all_clocks] -to [get_ports {HEX5[*]}]
set_false_path -from [all_clocks] -to [get_ports {HEX6[*]}]
set_false_path -from [all_clocks] -to [get_ports {HEX7[*]}]
set_false_path -from [all_clocks] -to [get_ports {UART_TXD}]
