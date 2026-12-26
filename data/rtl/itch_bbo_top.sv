`timescale 1ns/1ps

import itch_pkg::*;

// =============================================================================
// Quartus Prime Top-Level Entity for Terasic DE10-Nano (5CSEBA6U23I7)
//
// Connects the complete hardware pipeline at 133.33 MHz (via Cyclone V PLL):
//   PIN_V11 (50 MHz) -> altera_pll (133.333333 MHz core_clk)
//   fifo_parser_top (async_fifo + itch_parser) -> layer_1 (Level-1 BBO Engine)
//source C:/Users/sujal/ITCH5/ITCH5/data/rtl/de10_nano_pins.tcl
// Features (36 total physical pins — fits DE10-Nano 2x40 GPIO + LEDs/KEY0):
//   1. On-chip Cyclone V Fractional PLL multiplying 50 MHz PIN_V11 -> 100 MHz
//   2. Per-domain 2-FF async-assert / sync-deassert reset synchronizers
//      (held in reset until both KEY[0] is released and 100 MHz PLL is locked)
//   3. Registered 128-bit BBO capture + 16-byte muxed GPIO readout (bbo_sel)
//   4. 1-cycle hardware bbo_strobe & tight-spread trade_trigger pulse pins
// =============================================================================
module itch_bbo_top #(
    parameter int          ADDR_WIDTH         = 9,       // 512-byte M10K CDC FIFO
    parameter int          ALMOST_FULL_MARGIN = 16,      // RPi GPIO stop headroom
    parameter logic [15:0] TARGET_LOCATE      = 16'd13,  // AAPL
    parameter int          ORD_IDX_BITS       = 15,      // 32,768 live orders
    parameter int          BID_IDX_BITS       = 13,      //  8,192 bid levels
    parameter int          ASK_IDX_BITS       = 12,      //  4,096 ask levels
    parameter int          ORD_SHARES_W       = 24,
    parameter int          TOP_K              = 16,
    parameter logic [31:0] TRIGGER_MAX_SPREAD = 32'd200  // $0.0200 tight-spread trigger
) (
    // Clocks & Push-Button Reset (rclk -> PIN_V11 50 MHz, ext_rst_n -> KEY[0])
    input  logic       wclk,
    input  logic       rclk,
    input  logic       ext_rst_n,

    // Raspberry Pi 4B Source-Synchronous Ingress Bus (wclk domain)
    input  logic       gpio_w_en,
    input  logic [7:0] gpio_w_data,
    output logic       gpio_w_full,
    output logic       gpio_w_almost_full,

    // BBO Byte-Slice Readout & Wire-to-Wire Latency Pins (100 MHz core_clk domain)
    input  logic [3:0] bbo_sel,            // Selects byte 0..15 of {ask_qty, ask_px, bid_qty, bid_px}
    output logic [7:0] bbo_byte,           // Selected byte of latest BBO snapshot
    output logic       bbo_strobe,         // 1-cycle pulse on every BBO update
    output logic       trade_trigger,      // 1-cycle tick-to-trade tight-spread pulse

    // DE10-Nano Onboard Status LEDs (LED[7:0])
    output logic [7:0] led
);

    // =========================================================================
    // 0. Cyclone V Hardware PLL: 50.0 MHz (PIN_V11) -> 133.333333 MHz (core_clk)
    //    Integer VCO: 50 MHz * 16 = 800 MHz VCO, / 6 = 133.333333 MHz (7.500 ns)
    // =========================================================================
    logic core_clk;
    logic pll_locked;

`ifdef __ICARUS__
    assign core_clk   = rclk;
    assign pll_locked = 1'b1;
`else
    altera_pll #(
        .fractional_vco_multiplier ("false"),
        .reference_clock_frequency ("50.0 MHz"),
        .operation_mode            ("direct"),
        .number_of_clocks          (1),
        .output_clock_frequency0   ("133.333333 MHz"),
        .phase_shift0              ("0 ps"),
        .duty_cycle0               (50),
        .pll_type                  ("General"),
        .pll_subtype               ("General")
    ) u_core_pll (
        .rst      (1'b0),
        .outclk   ({core_clk}),
        .locked   (pll_locked),
        .fboutclk (),
        .fbclk    (1'b0),
        .refclk   (rclk)
    );
`endif

    wire sys_arst_n = ext_rst_n & pll_locked;

    // =========================================================================
    // 1. Per-Domain 2-FF Reset Synchronizers (Async Assert, Sync Deassert)
    // =========================================================================
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic wrst_meta_n, wrst_n;

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic rrst_meta_n, rrst_n;

    always_ff @(posedge wclk or negedge sys_arst_n) begin
        if (!sys_arst_n) begin
            wrst_meta_n <= 1'b0;
            wrst_n      <= 1'b0;
        end else begin
            wrst_meta_n <= 1'b1;
            wrst_n      <= wrst_meta_n;
        end
    end

    always_ff @(posedge core_clk or negedge sys_arst_n) begin
        if (!sys_arst_n) begin
            rrst_meta_n <= 1'b0;
            rrst_n      <= 1'b0;
        end else begin
            rrst_meta_n <= 1'b1;
            rrst_n      <= rrst_meta_n;
        end
    end

    // =========================================================================
    // 2. Registered GPIO Ingress Boundary (wclk domain)
    // =========================================================================
    logic       w_en_r;
    logic [7:0] w_data_r;

    always_ff @(posedge wclk or negedge wrst_n) begin
        if (!wrst_n) begin
            w_en_r   <= 1'b0;
            w_data_r <= 8'h00;
        end else begin
            w_en_r   <= gpio_w_en;
            w_data_r <= gpio_w_data;
        end
    end

    // =========================================================================
    // 3. Stage 1: CDC FWFT Async FIFO + ITCH 5.0 Hardware Parser (100 MHz)
    // =========================================================================
    logic        ev_valid;
    itch_event_t ev_data;
    logic        ev_ready;

    fifo_parser_top #(
        .ADDR_WIDTH         (ADDR_WIDTH),
        .ALMOST_FULL_MARGIN (ALMOST_FULL_MARGIN),
        .TARGET_LOCATE      (TARGET_LOCATE)
    ) u_fifo_parser_top (
        .wclk          (wclk),
        .wrst_n        (wrst_n),
        .w_en          (w_en_r),
        .w_data        (w_data_r),
        .w_full        (gpio_w_full),
        .w_almost_full (gpio_w_almost_full),
        .rclk          (core_clk),
        .rrst_n        (rrst_n),
        .ev_valid      (ev_valid),
        .ev_data       (ev_data),
        .ev_ready      (ev_ready)
    );

    // =========================================================================
    // 4. Stage 2: Hardware Level-1 Order Book & BBO Engine (100 MHz)
    // =========================================================================
    logic        bbo_valid;
    logic        bid_valid;
    logic [31:0] bid_px;
    logic [31:0] bid_qty;
    logic        ask_valid;
    logic [31:0] ask_px;
    logic [31:0] ask_qty;
    logic        init_done;

    layer_1 #(
        .ORD_IDX_BITS (ORD_IDX_BITS),
        .BID_IDX_BITS (BID_IDX_BITS),
        .ASK_IDX_BITS (ASK_IDX_BITS),
        .ORD_SHARES_W (ORD_SHARES_W),
        .TOP_K        (TOP_K)
    ) u_layer_1 (
        .clk       (core_clk),
        .rst_n     (rrst_n),
        .ev_valid  (ev_valid),
        .ev_data   (ev_data),
        .ev_ready  (ev_ready),
        .bbo_valid (bbo_valid),
        .bbo_ready (1'b1),
        .bid_valid (bid_valid),
        .bid_px    (bid_px),
        .bid_qty   (bid_qty),
        .ask_valid (ask_valid),
        .ask_px    (ask_px),
        .ask_qty   (ask_qty),
        .init_done (init_done)
    );

    // =========================================================================
    // 5. 1-Cycle Latency Trigger, BBO Readout Mux & DE10-Nano Telemetry LEDs
    // =========================================================================
    logic [127:0] bbo_latched;
    logic [3:0]   bbo_sel_r;
    logic [1:0]   bbo_upd_cnt;
    logic         trig_sticky;

    wire tight_spread_hit = bbo_valid && bid_valid && ask_valid &&
                            (ask_px > bid_px) &&
                            ((ask_px - bid_px) <= TRIGGER_MAX_SPREAD);

    always_ff @(posedge core_clk or negedge rrst_n) begin
        if (!rrst_n) begin
            bbo_latched   <= 128'd0;
            bbo_sel_r     <= 4'd0;
            bbo_byte      <= 8'h00;
            bbo_strobe    <= 1'b0;
            trade_trigger <= 1'b0;
            bbo_upd_cnt   <= 2'd0;
            trig_sticky   <= 1'b0;
        end else begin
            bbo_sel_r     <= bbo_sel;
            bbo_strobe    <= bbo_valid;
            trade_trigger <= tight_spread_hit;

            if (bbo_valid) begin
                // Byte map: [3:0]=bid_px, [7:4]=bid_qty, [11:8]=ask_px, [15:12]=ask_qty
                bbo_latched <= {ask_qty, ask_px, bid_qty, bid_px};
                bbo_upd_cnt <= bbo_upd_cnt + 2'd1;
            end

            if (tight_spread_hit) begin
                trig_sticky <= 1'b1;
            end

            bbo_byte <= bbo_latched[bbo_sel_r * 8 +: 8];
        end
    end

    // Synchronize wclk status flags into core_clk for glitch-free LED display
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic afull_s1, afull_s2, full_s1, full_s2;

    always_ff @(posedge core_clk or negedge rrst_n) begin
        if (!rrst_n) begin
            afull_s1 <= 1'b0; afull_s2 <= 1'b0;
            full_s1  <= 1'b0; full_s2  <= 1'b0;
        end else begin
            afull_s1 <= gpio_w_almost_full; afull_s2 <= afull_s1;
            full_s1  <= gpio_w_full;        full_s2  <= full_s1;
        end
    end

    assign led = {
        bbo_upd_cnt,  // LED[7:6]: Toggles on live AAPL BBO updates
        trig_sticky,  // LED[5]  : Latches high once tight-spread trigger fires
        full_s2,      // LED[4]  : FIFO full indicator
        afull_s2,     // LED[3]  : FIFO almost-full backpressure active
        ask_valid,    // LED[2]  : Live AAPL Ask present in book
        bid_valid,    // LED[1]  : Live AAPL Bid present in book
        init_done     // LED[0]  : Solid ON once 100 MHz PLL locks & 32K M10K clear finishes
    };

endmodule
