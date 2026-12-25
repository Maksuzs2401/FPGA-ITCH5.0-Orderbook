# =============================================================================
# Quartus Prime TimeQuest Timing Constraints — DE10-Nano (5CSEBA6U23I7)
# Top-Level Entity: itch_bbo_top
# =============================================================================

# Primary clocks:
#   wclk : Raspberry Pi 4B source-synchronous GPIO clock (constrained at 40 MHz / 25.0 ns)
#   rclk : FPGA core clock (constrained at 100 MHz / 10.0 ns; use 20.000 if wired directly to 50 MHz FPGA_CLK1_50)
create_clock -name wclk -period 25.000 [get_ports {wclk}]
create_clock -name rclk -period 10.000 [get_ports {rclk}]

derive_pll_clocks
derive_clock_uncertainty

# Asynchronous clock domains (bridged safely via Gray-coded 2-FF sync in async_fifo)
set_clock_groups -asynchronous -group [get_clocks {wclk}] -group [get_clocks {rclk}]

# Asynchronous external push-button reset & diagnostic status LEDs
set_false_path -from [get_ports {ext_rst_n}]
set_false_path -to   [get_ports {led[*]}]
