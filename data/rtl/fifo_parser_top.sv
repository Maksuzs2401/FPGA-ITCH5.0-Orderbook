`timescale 1ns/1ps

import itch_pkg::*;

// =============================================================================
// Stage 1 Wrapper: Ingress CDC Async FIFO + NASDAQ TotalView-ITCH 5.0 Parser
//
// Bridges raw 8-bit source-synchronous ITCH byte streams from the Raspberry Pi
// write clock domain (wclk) across a 512x8 Gray-coded FWFT M10K Async FIFO into
// the 100 MHz FPGA core clock domain (rclk), emitting normalized 195-bit
// itch_event_t book micro-ops with valid/ready backpressure.
// =============================================================================
module fifo_parser_top #(
    parameter int          ADDR_WIDTH         = 9,      // 2^9 = 512-byte M10K FIFO
    parameter int          ALMOST_FULL_MARGIN = 16,     // Headroom for RPi GPIO backpressure
    parameter logic [15:0] TARGET_LOCATE      = 16'd13  // AAPL in 12302019.NASDAQ_ITCH50
) (
    // Write Clock Domain (Raspberry Pi 4B 8-bit parallel GPIO bus)
    input  logic        wclk,
    input  logic        wrst_n,
    input  logic        w_en,
    input  logic [7:0]  w_data,
    output logic        w_full,
    output logic        w_almost_full,

    // Read / Core Clock Domain (normalized 195-bit order-book micro-op output)
    input  logic        rclk,
    input  logic        rrst_n,
    output logic        ev_valid,
    output itch_event_t ev_data,
    input  logic        ev_ready
);

    // Internal FWFT FIFO <-> ITCH Parser byte-stream handshake (rclk domain)
    logic       fifo_r_en;
    logic [7:0] fifo_r_data;
    logic       fifo_r_empty;
    logic       parser_s_valid;
    logic       parser_s_ready;

    assign parser_s_valid = ~fifo_r_empty;
    assign fifo_r_en      = ~fifo_r_empty & parser_s_ready;

    // -------------------------------------------------------------------------
    // Stage 1A: 512x8 Gray-Coded 2-FF CDC FWFT Async FIFO (M10K BRAM)
    // -------------------------------------------------------------------------
    async_fifo #(
        .DATA_WIDTH         (8),
        .ADDR_WIDTH         (ADDR_WIDTH),
        .ALMOST_FULL_MARGIN (ALMOST_FULL_MARGIN)
    ) u_async_fifo (
        .wclk          (wclk),
        .wrst_n        (wrst_n),
        .w_en          (w_en),
        .w_data        (w_data),
        .w_full        (w_full),
        .w_almost_full (w_almost_full),
        .rclk          (rclk),
        .rrst_n        (rrst_n),
        .r_en          (fifo_r_en),
        .r_data        (fifo_r_data),
        .r_empty       (fifo_r_empty)
    );

    // -------------------------------------------------------------------------
    // Stage 1B: ITCH 5.0 Framing, Locate Filter & Micro-Op Extractor
    // -------------------------------------------------------------------------
    itch_parser #(
        .TARGET_LOCATE (TARGET_LOCATE)
    ) u_itch_parser (
        .clk      (rclk),
        .rst_n    (rrst_n),
        .s_valid  (parser_s_valid),
        .s_data   (fifo_r_data),
        .s_ready  (parser_s_ready),
        .ev_valid (ev_valid),
        .ev_data  (ev_data),
        .ev_ready (ev_ready)
    );

endmodule
