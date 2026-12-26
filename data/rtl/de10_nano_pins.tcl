# =============================================================================
# Terasic DE10-Nano (5CSEBA6U23I7) Quartus Pin Assignment Script
# Top-Level Entity: itch_bbo_top (36 pins total, 3.3-V LVTTL)
#
# How to apply in Quartus Prime:
#   1. Tools -> Tcl Scripts... -> Add / Select this file -> click Run
#   2. Open Assignments -> Pin Planner to visually verify all 36 locations
#   3. Processing -> Start Compilation (generates final .sof bitstream)
# =============================================================================

# -----------------------------------------------------------------------------
# 1. Onboard 50 MHz FPGA Clock & Push-Button Reset (KEY[0], active-low)
# -----------------------------------------------------------------------------
set_location_assignment PIN_V11  -to rclk
set_location_assignment PIN_AH17 -to ext_rst_n

set_instance_assignment -name IO_STANDARD "3.3-V LVTTL" -to rclk
set_instance_assignment -name IO_STANDARD "3.3-V LVTTL" -to ext_rst_n

# -----------------------------------------------------------------------------
# 2. Onboard User Status LEDs (LED[7:0])
# -----------------------------------------------------------------------------
set_location_assignment PIN_W15  -to led[0]
set_location_assignment PIN_AA24 -to led[1]
set_location_assignment PIN_V16  -to led[2]
set_location_assignment PIN_V15  -to led[3]
set_location_assignment PIN_AF26 -to led[4]
set_location_assignment PIN_AE26 -to led[5]
set_location_assignment PIN_Y16  -to led[6]
set_location_assignment PIN_AA23 -to led[7]

set_instance_assignment -name IO_STANDARD "3.3-V LVTTL" -to led[0]
set_instance_assignment -name IO_STANDARD "3.3-V LVTTL" -to led[1]
set_instance_assignment -name IO_STANDARD "3.3-V LVTTL" -to led[2]
set_instance_assignment -name IO_STANDARD "3.3-V LVTTL" -to led[3]
set_instance_assignment -name IO_STANDARD "3.3-V LVTTL" -to led[4]
set_instance_assignment -name IO_STANDARD "3.3-V LVTTL" -to led[5]
set_instance_assignment -name IO_STANDARD "3.3-V LVTTL" -to led[6]
set_instance_assignment -name IO_STANDARD "3.3-V LVTTL" -to led[7]

# -----------------------------------------------------------------------------
# 3. DE10-Nano GPIO_0 Header (JP1) <-> Raspberry Pi 4B 40-Pin Header
#    (JP1 Pin 11 = 5V and JP1 Pin 29 = 3.3V are skipped; JP1 Pins 12 & 30 = GND)
# -----------------------------------------------------------------------------

# JP1 Pins 1..8: 8-bit ITCH Data Bus (RPi BCM 4..11 -> FPGA)
set_location_assignment PIN_V12  -to gpio_w_data[0]
set_location_assignment PIN_E8   -to gpio_w_data[1]
set_location_assignment PIN_W12  -to gpio_w_data[2]
set_location_assignment PIN_D11  -to gpio_w_data[3]
set_location_assignment PIN_D8   -to gpio_w_data[4]
set_location_assignment PIN_AH13 -to gpio_w_data[5]
set_location_assignment PIN_AF7  -to gpio_w_data[6]
set_location_assignment PIN_AH14 -to gpio_w_data[7]

# JP1 Pins 9..10 & 13..14: Write Enable, Flow Control & Source-Sync Clock
# (JP1 Pin 14 = wclk sits directly adjacent to JP1 Pin 12 = GND)
set_location_assignment PIN_AF4  -to gpio_w_en
set_location_assignment PIN_AH3  -to gpio_w_almost_full
set_location_assignment PIN_AD5  -to gpio_w_full
set_location_assignment PIN_AG14 -to wclk

# JP1 Pins 15..16: 1-Cycle Hardware Latency & Tight-Spread Trigger Pulses
set_location_assignment PIN_AE23 -to bbo_strobe
set_location_assignment PIN_AE6  -to trade_trigger

# JP1 Pins 17..20: BBO Byte-Slice Selector [0..15] (RPi -> FPGA)
set_location_assignment PIN_AD23 -to bbo_sel[0]
set_location_assignment PIN_AE24 -to bbo_sel[1]
set_location_assignment PIN_D12  -to bbo_sel[2]
set_location_assignment PIN_AD20 -to bbo_sel[3]

# JP1 Pins 21..28: BBO Byte-Slice Readout (FPGA -> RPi BCM 20..27)
set_location_assignment PIN_C12  -to bbo_byte[0]
set_location_assignment PIN_AD17 -to bbo_byte[1]
set_location_assignment PIN_AC23 -to bbo_byte[2]
set_location_assignment PIN_AC22 -to bbo_byte[3]
set_location_assignment PIN_Y19  -to bbo_byte[4]
set_location_assignment PIN_AB23 -to bbo_byte[5]
set_location_assignment PIN_AA19 -to bbo_byte[6]
set_location_assignment PIN_W11  -to bbo_byte[7]

foreach port {
    gpio_w_data[0] gpio_w_data[1] gpio_w_data[2] gpio_w_data[3]
    gpio_w_data[4] gpio_w_data[5] gpio_w_data[6] gpio_w_data[7]
    gpio_w_en gpio_w_almost_full gpio_w_full wclk
    bbo_strobe trade_trigger
    bbo_sel[0] bbo_sel[1] bbo_sel[2] bbo_sel[3]
    bbo_byte[0] bbo_byte[1] bbo_byte[2] bbo_byte[3]
    bbo_byte[4] bbo_byte[5] bbo_byte[6] bbo_byte[7]
} {
    set_instance_assignment -name IO_STANDARD "3.3-V LVTTL" -to $port
}

# -----------------------------------------------------------------------------
# 4. ASIC-Style Physical Synthesis & High-Fmax Timing Closure (120+ MHz)
#    - Register Retiming    : slides FFs across LUT stages (Leiserson-Saxe)
#    - Register Duplication : clones high-fanout M10K addr/we FFs per quadrant
#    - High Performance     : aggressive timing-driven synthesis & router effort
# -----------------------------------------------------------------------------
set_global_assignment -name OPTIMIZATION_MODE "HIGH PERFORMANCE EFFORT"
set_global_assignment -name SYNTH_TIMING_DRIVEN_SYNTHESIS ON
set_global_assignment -name PHYSICAL_SYNTHESIS_COMBO_LOGIC ON
set_global_assignment -name PHYSICAL_SYNTHESIS_REGISTER_DUPLICATION ON
set_global_assignment -name PHYSICAL_SYNTHESIS_REGISTER_RETIMING ON
set_global_assignment -name ROUTER_TIMING_OPTIMIZATION_LEVEL MAXIMUM

export_assignments
post_message "Applied all 36 DE10-Nano pins + ASIC-style Physical Synthesis Retiming/Cloning."
