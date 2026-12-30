create_clock -name wclk        -period 25.000 [get_ports {wclk}]
create_clock -name ref_clk_50m -period 20.000 [get_ports {rclk}]

derive_pll_clocks
derive_clock_uncertainty

set_clock_groups -asynchronous \
    -group [get_clocks {wclk}] \
    -group [get_clocks {ref_clk_50m *u_core_pll*}]

set_false_path -from [get_ports {ext_rst_n}]
set_false_path -to   [get_ports {led[*]}]
