`timescale 1ns/1ps

import itch_pkg::*;

// =============================================================================
// Full End-to-End Pipeline Verification:
//   Raspberry Pi GPIO (wclk) -> fifo_parser_top (async_fifo + itch_parser)
//                            -> layer_1 (DE10-Nano Hardware Level-1 BBO Engine)
//
// Streams 100% of data/filtered_stimulus.itch ("rb", no MAX_EVENTS cap) across
// asynchronous clock domains and compares every single emitted BBO tuple
// (bid_px, bid_qty, ask_px, ask_qty) on-the-fly against data/golden_bbo.csv
// across all 200,000 AAPL book updates.
// =============================================================================
module tb_full_pipeline #(
    parameter int MAX_SIM_EVENTS = 0  // 0 = full 200,000-event run; >0 = fast regression cap
);

    localparam int          ADDR_WIDTH         = 9;
    localparam int          ALMOST_FULL_MARGIN = 16;
    localparam logic [15:0] TARGET_LOCATE      = 16'd13; // AAPL

    // Asynchronous clocks & resets
    logic wclk = 1'b0;
    logic rclk = 1'b0;
    logic wrst_n;
    logic rrst_n;

    // Non-harmonic CDC ratio: ~44.25 MHz GPIO write clock -> 100.0 MHz FPGA core clock
    real w_half_period = 11.3; // 22.6 ns period
    real r_half_period = 5.0;  // 10.0 ns period (100 MHz)

    always #(w_half_period) wclk = ~wclk;
    always #(r_half_period) rclk = ~rclk;

    // Stage 1 Ingress (wclk domain)
    logic        w_en;
    logic [7:0]  w_data;
    logic        w_full;
    logic        w_almost_full;

    // Stage 1 -> Stage 2 Normalized Event Bus (rclk domain)
    logic        ev_valid;
    itch_event_t ev_data;
    logic        ev_ready;

    // Stage 2 Level-1 BBO Output (rclk domain)
    logic        bbo_valid;
    logic        bbo_ready;
    logic        bid_valid;
    logic [31:0] bid_px;
    logic [31:0] bid_qty;
    logic        ask_valid;
    logic [31:0] ask_px;
    logic [31:0] ask_qty;
    logic        init_done;

    // -------------------------------------------------------------------------
    // Stage 1: CDC Async FWFT FIFO + ITCH 5.0 Hardware Parser
    // -------------------------------------------------------------------------
    fifo_parser_top #(
        .ADDR_WIDTH         (ADDR_WIDTH),
        .ALMOST_FULL_MARGIN (ALMOST_FULL_MARGIN),
        .TARGET_LOCATE      (TARGET_LOCATE)
    ) u_fifo_parser (
        .wclk          (wclk),
        .wrst_n        (wrst_n),
        .w_en          (w_en),
        .w_data        (w_data),
        .w_full        (w_full),
        .w_almost_full (w_almost_full),
        .rclk          (rclk),
        .rrst_n        (rrst_n),
        .ev_valid      (ev_valid),
        .ev_data       (ev_data),
        .ev_ready      (ev_ready)
    );

    // -------------------------------------------------------------------------
    // Stage 2: DE10-Nano (5CSEBA6U23I7) Hardware Level-1 Order Book & BBO Engine
    // -------------------------------------------------------------------------
    layer_1 #(
        .ORD_IDX_BITS (15), // 32,768 orders     (~360 M10Ks)
        .BID_IDX_BITS (13), //  8,192 bid levels ( ~65 M10Ks)
        .ASK_IDX_BITS (12), //  4,096 ask levels ( ~33 M10Ks)
        .ORD_SHARES_W (24),
        .TOP_K        (16)
    ) u_layer_1 (
        .clk       (rclk),
        .rst_n     (rrst_n),
        .ev_valid  (ev_valid),
        .ev_data   (ev_data),
        .ev_ready  (ev_ready),
        .bbo_valid (bbo_valid),
        .bbo_ready (bbo_ready),
        .bid_valid (bid_valid),
        .bid_px    (bid_px),
        .bid_qty   (bid_qty),
        .ask_valid (ask_valid),
        .ask_px    (ask_px),
        .ask_qty   (ask_qty),
        .init_done (init_done)
    );

    // -------------------------------------------------------------------------
    // Clocked Write-Domain Streamer (Raspberry Pi 4B GPIO + w_almost_full stop)
    // -------------------------------------------------------------------------
    integer itch_fd;
    integer csv_fd;
    logic   stream_enable;
    logic   stream_started;
    logic   stream_eof;
    integer afull_inflight;
    integer bytes_pushed;
    logic   saw_afull;

    always @(posedge wclk or negedge wrst_n) begin : pi_gpio_writer
        integer ch;
        if (!wrst_n) begin
            w_en           <= 1'b0;
            w_data         <= 8'h00;
            stream_started <= 1'b0;
            stream_eof     <= 1'b0;
            afull_inflight <= 0;
            bytes_pushed   <= 0;
            saw_afull      <= 1'b0;
        end else if (stream_enable && !stream_eof) begin
            if (w_almost_full) begin
                saw_afull <= 1'b1;
            end

            if (!stream_started) begin
                stream_started <= 1'b1;
                ch = $fgetc(itch_fd);
                if (ch == -1) begin
                    w_en       <= 1'b0;
                    stream_eof <= 1'b1;
                end else begin
                    w_en   <= 1'b1;
                    w_data <= ch[7:0];
                end
            end else if (w_en) begin
                if (!w_full) begin
                    bytes_pushed <= bytes_pushed + 1;

                    if (w_almost_full) begin
                        // Simulate up to 3 in-flight RPi GPIO bytes after w_almost_full rises
                        if (afull_inflight < 3) begin
                            ch = $fgetc(itch_fd);
                            afull_inflight <= afull_inflight + 1;
                            if (ch == -1) begin
                                w_en       <= 1'b0;
                                stream_eof <= 1'b1;
                            end else begin
                                w_en   <= 1'b1;
                                w_data <= ch[7:0];
                            end
                        end else begin
                            w_en <= 1'b0;
                        end
                    end else begin
                        afull_inflight <= 0;
                        ch = $fgetc(itch_fd);
                        if (ch == -1) begin
                            w_en       <= 1'b0;
                            stream_eof <= 1'b1;
                        end else begin
                            w_en   <= 1'b1;
                            w_data <= ch[7:0];
                        end
                    end
                end
            end else begin
                if (!w_almost_full) begin
                    afull_inflight <= 0;
                    ch = $fgetc(itch_fd);
                    if (ch == -1) begin
                        w_en       <= 1'b0;
                        stream_eof <= 1'b1;
                    end else begin
                        w_en   <= 1'b1;
                        w_data <= ch[7:0];
                    end
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // On-the-Fly Golden CSV Scoreboard & Cycle-Latency Tracker (rclk domain)
    // -------------------------------------------------------------------------
    integer rx_count;
    integer mismatches;
    integer idle_drain_cycles;

    integer cycle_cnt;
    integer ev_accept_cycle;
    real    total_lat_cycles;
    integer min_lat_cycles;
    integer max_lat_cycles;

    assign bbo_ready = 1'b1;

    always @(posedge rclk or negedge rrst_n) begin : csv_on_the_fly_checker
        integer    scan_rc;
        integer    lat;
        reg [63:0] c_seq, c_ref, c_bpx, c_bqty, c_apx, c_aqty;
        reg [7:0]  c_type;
        logic      row_err;

        if (!rrst_n) begin
            rx_count         <= 0;
            mismatches       <= 0;
            cycle_cnt        <= 0;
            ev_accept_cycle  <= 0;
            total_lat_cycles <= 0.0;
            min_lat_cycles   <= 999999;
            max_lat_cycles   <= 0;
        end else begin
            cycle_cnt <= cycle_cnt + 1;

            if (ev_valid && ev_ready) begin
                ev_accept_cycle <= cycle_cnt;
            end

            if (bbo_valid && bbo_ready) begin
                lat = cycle_cnt - ev_accept_cycle;
                total_lat_cycles = total_lat_cycles + lat;
                if (lat < min_lat_cycles) min_lat_cycles <= lat;
                if (lat > max_lat_cycles) max_lat_cycles <= lat;

                scan_rc = $fscanf(csv_fd, "%d,%c,%d,%d,%d,%d,%d",
                                  c_seq, c_type, c_ref, c_bpx, c_bqty, c_apx, c_aqty);

                if (scan_rc != 7) begin
                    if (mismatches < 20) begin
                        $display("[EXTRA BBO ERROR] Emitted BBO #%0d past EOF of golden_bbo.csv!",
                                 rx_count + 1);
                    end
                    mismatches <= mismatches + 1;
                    if (mismatches + 1 >= 20) begin
                        $display("[ABORT] Reached 20 errors; terminating simulation.");
                        $finish;
                    end
                end else begin
                    row_err = 1'b0;
                    if (bid_px    !== c_bpx[31:0])          row_err = 1'b1;
                    if (bid_qty   !== c_bqty[31:0])         row_err = 1'b1;
                    if (ask_px    !== c_apx[31:0])          row_err = 1'b1;
                    if (ask_qty   !== c_aqty[31:0])         row_err = 1'b1;
                    if (bid_valid !== (c_bqty[31:0] != 0))  row_err = 1'b1;
                    if (ask_valid !== (c_aqty[31:0] != 0))  row_err = 1'b1;

                    if (row_err) begin
                        if (mismatches < 20) begin
                            $display("[BBO MISMATCH] seq=%0d ('%c' ref=%0d) | GOT bid=%0d x %0d, ask=%0d x %0d | EXP bid=%0d x %0d, ask=%0d x %0d",
                                     c_seq, c_type, c_ref,
                                     bid_px, bid_qty, ask_px, ask_qty,
                                     c_bpx[31:0], c_bqty[31:0], c_apx[31:0], c_aqty[31:0]);
                        end
                        mismatches <= mismatches + 1;
                        if (mismatches + 1 >= 20) begin
                            $display("[ABORT] Reached 20 BBO mismatches; terminating simulation.");
                            $finish;
                        end
                    end else if (rx_count < 10) begin
                        $display("  [Seq %0d | '%c' ref=%0d | %0d clks] Bid: %0d x %0d | Ask: %0d x %0d",
                                 c_seq, c_type, c_ref, lat, bid_px, bid_qty, ask_px, ask_qty);
                    end
                end

                // Bounded VCD capture (first 50 post-init events only)
                if (rx_count == 50) begin
                    $dumpoff;
                end

                if (((rx_count + 1) % 25000) == 0) begin
                    $display("  [PROGRESS] Verified %0d AAPL BBO events | Mismatches: %0d | Avg OB Latency: %0.2f clks",
                             rx_count + 1, mismatches, total_lat_cycles / (rx_count + 1));
                end

                rx_count <= rx_count + 1;

                if (MAX_SIM_EVENTS > 0 && (rx_count + 1) >= MAX_SIM_EVENTS) begin
                    $display("----------------------------------------------------------------");
                    $display("[FAST REGRESSION RESULT: %0d / %0d events | Mismatches: %0d | Avg Latency: %0.2f clks]",
                             rx_count + 1, MAX_SIM_EVENTS, mismatches, total_lat_cycles / (rx_count + 1));
                    $display("  STATUS: %s", (mismatches == 0) ? "PASS" : "FAIL");
                    $display("----------------------------------------------------------------");
                    $finish;
                end
            end
        end
    end

    reg [8*128-1:0] hdr_line;
    integer         hdr_rc;
    integer         rem_rc;
    reg [63:0]      rem_seq, rem_ref, rem_bpx, rem_bqty, rem_apx, rem_aqty;
    reg [7:0]       rem_type;

    initial begin
        $dumpfile("tb_full_pipeline.vcd");
        $dumpvars(0, tb_full_pipeline);
        $dumpoff; // Keep VCD off during 32,768-cycle M10K clear sweep

        itch_fd = $fopen("data/filtered_stimulus.itch", "rb");
        if (itch_fd == 0) begin
            $display("[FATAL] Could not open data/filtered_stimulus.itch");
            $finish;
        end

        csv_fd = $fopen("data/golden_bbo.csv", "r");
        if (csv_fd == 0) begin
            $display("[FATAL] Could not open data/golden_bbo.csv");
            $finish;
        end
        hdr_rc = $fgets(hdr_line, csv_fd); // Skip CSV header line

        stream_enable = 1'b0;
        wrst_n        = 1'b0;
        rrst_n        = 1'b0;
        repeat (6) @(posedge wclk);
        repeat (6) @(posedge rclk);
        wrst_n = 1'b1;
        rrst_n = 1'b1;

        $display("[INIT] Waiting for DE10-Nano M10K hardware clear sweep (32,768 rclk cycles)...");
        wait (init_done === 1'b1);
        $dumpon; // Capture first 50 real book events in VCD
        $display("[INIT] M10K tables ready. Streaming entire data/filtered_stimulus.itch...");

        @(posedge wclk);
        stream_enable <= 1'b1;

        // Wait until entire binary ITCH file has been pushed into async_fifo
        wait (stream_eof === 1'b1);

        // Drain FIFO, Parser, and Order Book (wait for 20,000 idle rclk cycles after last BBO)
        idle_drain_cycles = 0;
        while (idle_drain_cycles < 20000) begin
            @(posedge rclk);
            if (ev_valid || bbo_valid || !ev_ready) begin
                idle_drain_cycles = 0;
            end else begin
                idle_drain_cycles = idle_drain_cycles + 1;
            end
        end

        stream_enable = 1'b0;
        $fclose(itch_fd);

        // Verify no unconsumed rows remain in golden_bbo.csv
        rem_rc = $fscanf(csv_fd, "%d,%c,%d,%d,%d,%d,%d",
                         rem_seq, rem_type, rem_ref, rem_bpx, rem_bqty, rem_apx, rem_aqty);
        if (rem_rc == 7) begin
            $display("[MISSING EVENTS ERROR] Stimulus ended at %0d events, but golden_bbo.csv still has row seq=%0d!",
                     rx_count, rem_seq);
            mismatches = mismatches + 1;
        end
        $fclose(csv_fd);

        $display("----------------------------------------------------------------");
        $display("[FULL PIPELINE RESULT: async_fifo -> itch_parser -> layer_1]");
        $display("  Total Bytes Streamed : %0d (w_almost_full backpressure exercised: %0b)",
                 bytes_pushed, saw_afull);
        $display("  Total BBO Verified   : %0d", rx_count);
        if (rx_count > 0) begin
            $display("  Order-Book Latency   : avg = %0.2f clks (%0.1f ns @ 100MHz) | min = %0d clks | max = %0d clks",
                     total_lat_cycles / rx_count,
                     (10.0 * total_lat_cycles) / rx_count,
                     min_lat_cycles, max_lat_cycles);
        end
        $display("  Golden CSV Mismatches: %0d", mismatches);
        if (mismatches == 0 && rx_count > 0) begin
            $display("  STATUS               : PASS");
        end else begin
            $display("  STATUS               : FAIL");
        end
        $display("----------------------------------------------------------------");
        $finish;
    end

endmodule
