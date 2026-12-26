# =============================================================================
# Quartus Prime TimeQuest Timing Constraints — DE10-Nano (5CSEBA6U23I7)
# Top-Level Entity: itch_bbo_top (50 MHz PIN_V11 -> 100 MHz Cyclone V PLL)
# =============================================================================

# External clocks arriving at FPGA pins:
#   wclk : Raspberry Pi 4B source-synchronous GPIO clock (constrained up to 40 MHz / 25.0 ns)
#   rclk : DE10-Nano onboard 50.0 MHz crystal oscillator on PIN_V11 (20.000 ns)
create_clock -name wclk        -period 25.000 [get_ports {wclk}]
create_clock -name ref_clk_50m -period 20.000 [get_ports {rclk}]

# Automatically derives the 100.0 MHz (10.000 ns) output clock of u_core_pll
derive_pll_clocks
derive_clock_uncertainty

# Asynchronous clock domains: RPi wclk vs FPGA 50 MHz ref + 100 MHz PLL core_clk
set_clock_groups -asynchronous \
    -group [get_clocks {wclk}] \
    -group [get_clocks {ref_clk_50m *u_core_pll*}]

# Asynchronous external push-button reset & diagnostic status LEDs
set_false_path -from [get_ports {ext_rst_n}]
set_false_path -to   [get_ports {led[*]}]
