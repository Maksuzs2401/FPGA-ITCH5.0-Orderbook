`timescale 1ns/1ps

import itch_pkg::*;

module tb_fifo_parser;

    localparam int          DATA_WIDTH         = 8;
    localparam int          ADDR_WIDTH         = 9;
    localparam int          ALMOST_FULL_MARGIN = 16;
    localparam logic [15:0] TARGET_LOCATE      = 16'd13;
    localparam int          MAX_EVENTS         = 5000; // Cap for fast iverilog sim (stimulus has 200k events)

    // Clocks & resets
    logic wclk = 1'b0;
    logic rclk = 1'b0;
    logic wrst_n;
    logic rrst_n;

    real w_half_period = 23.7; // 47.4 ns (~21.1 MHz nominal Pi GPIO rate)
    real r_half_period = 5.0;  // 10.0 ns (100 MHz FPGA core clock)

    always #(w_half_period) wclk = ~wclk;
    always #(r_half_period) rclk = ~rclk;

    // Layer 1 I/O signals
    logic        w_en;
    logic [7:0]  w_data;
    logic        w_full;
    logic        w_almost_full;

    logic        ev_valid;
    itch_event_t ev_data;
    logic        ev_ready;

    // -------------------------------------------------------------------------
    // DUT: Stage 1 Wrapper (Async FIFO + NASDAQ ITCH 5.0 Hardware Parser)
    // -------------------------------------------------------------------------
    fifo_parser_top #(
        .ADDR_WIDTH         (ADDR_WIDTH),
        .ALMOST_FULL_MARGIN (ALMOST_FULL_MARGIN),
        .TARGET_LOCATE      (TARGET_LOCATE)
    ) dut (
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
    // Golden Reference Tables (populated from filtered_stimulus.itch & CSV)
    // -------------------------------------------------------------------------
    logic [7:0]  exp_raw_type [0:MAX_EVENTS-1];
    logic [1:0]  exp_op       [0:MAX_EVENTS-1];
    logic        exp_side     [0:MAX_EVENTS-1];
    logic [63:0] exp_ref      [0:MAX_EVENTS-1];
    logic [63:0] exp_new_ref  [0:MAX_EVENTS-1];
    logic [31:0] exp_shares   [0:MAX_EVENTS-1];
    logic [31:0] exp_price    [0:MAX_EVENTS-1];

    integer num_exp_events;
    integer total_file_bytes;
    integer csv_mismatches;

    // -------------------------------------------------------------------------
    // Clocked Write-Domain Streamer (simulates Pi GPIO + in-flight burst stop)
    // -------------------------------------------------------------------------
    integer itch_fd;
    logic   stream_enable;
    logic   respect_afull;
    logic   stream_started;
    logic   stream_eof;
    integer afull_inflight;
    integer bytes_read;
    integer bytes_pushed;
    logic   saw_afull_pass2;

    always @(posedge wclk or negedge wrst_n) begin : pi_writer
        integer ch;
        if (!wrst_n) begin
            w_en           <= 1'b0;
            w_data         <= 8'h00;
            stream_started <= 1'b0;
            stream_eof     <= 1'b0;
            afull_inflight <= 0;
            bytes_read     <= 0;
            bytes_pushed   <= 0;
        end else if (stream_enable && !stream_eof) begin
            if (w_almost_full && respect_afull) begin
                saw_afull_pass2 <= 1'b1;
            end

            if (!stream_started) begin
                stream_started <= 1'b1;
                if (bytes_read >= total_file_bytes) begin
                    w_en       <= 1'b0;
                    stream_eof <= 1'b1;
                end else begin
                    ch = $fgetc(itch_fd);
                    if (ch == -1) begin
                        w_en       <= 1'b0;
                        stream_eof <= 1'b1;
                    end else begin
                        w_en       <= 1'b1;
                        w_data     <= ch[7:0];
                        bytes_read <= bytes_read + 1;
                    end
                end
            end else if (w_en) begin
                if (!w_full) begin
                    // Current byte accepted by async_fifo on this wclk edge
                    bytes_pushed <= bytes_pushed + 1;

                    if (bytes_read >= total_file_bytes) begin
                        w_en       <= 1'b0;
                        stream_eof <= 1'b1;
                    end else if (respect_afull && w_almost_full) begin
                        // Simulate up to 4 in-flight GPIO bytes after w_almost_full rises
                        if (afull_inflight < 3) begin
                            ch = $fgetc(itch_fd);
                            afull_inflight <= afull_inflight + 1;
                            if (ch == -1) begin
                                w_en       <= 1'b0;
                                stream_eof <= 1'b1;
                            end else begin
                                w_en       <= 1'b1;
                                w_data     <= ch[7:0];
                                bytes_read <= bytes_read + 1;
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
                            w_en       <= 1'b1;
                            w_data     <= ch[7:0];
                            bytes_read <= bytes_read + 1;
                        end
                    end
                end
            end else begin
                // Paused due to w_almost_full; resume once FIFO drains below threshold
                if (!w_almost_full) begin
                    afull_inflight <= 0;
                    if (bytes_read >= total_file_bytes) begin
                        w_en       <= 1'b0;
                        stream_eof <= 1'b1;
                    end else begin
                        ch = $fgetc(itch_fd);
                        if (ch == -1) begin
                            w_en       <= 1'b0;
                            stream_eof <= 1'b1;
                        end else begin
                            w_en       <= 1'b1;
                            w_data     <= ch[7:0];
                            bytes_read <= bytes_read + 1;
                        end
                    end
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Read-Domain Downstream Backpressure Generator & Event Scoreboard
    // -------------------------------------------------------------------------
    logic                     stall_mode;
    integer                   stall_cnt;
    integer                   pass_id;
    integer                   rx_idx;
    integer                   mismatches;
    logic                     holding_ev;
    logic [ITCH_EV_WIDTH-1:0] held_ev_bits;
    logic [ITCH_EV_WIDTH-1:0] cur_ev_bits;

    assign cur_ev_bits = {
        ev_data.op,
        ev_data.side,
        ev_data.order_ref,
        ev_data.new_order_ref,
        ev_data.shares,
        ev_data.price
    };

    // Downstream ev_ready driver (always ready in Pass 1; multi-cycle stalls in Pass 2)
    always @(posedge rclk or negedge rrst_n) begin
        if (!rrst_n) begin
            ev_ready  <= 1'b1;
            stall_cnt <= 0;
        end else if (!stall_mode) begin
            ev_ready  <= 1'b1;
            stall_cnt <= 0;
        end else begin
            if (stall_cnt > 0) begin
                ev_ready  <= 1'b0;
                stall_cnt <= stall_cnt - 1;
            end else if (ev_valid && ev_ready) begin
                // After accepting an event, stall 20..60 cycles so FIFO builds up to w_almost_full
                if (($random & 32'h3) != 0) begin
                    ev_ready  <= 1'b0;
                    stall_cnt <= ($unsigned($random) % 41) + 20;
                end else begin
                    ev_ready <= 1'b1;
                end
            end else begin
                ev_ready <= 1'b1;
            end
        end
    end

    function [8*7-1:0] op_name(input logic [1:0] op_code);
        begin
            case (op_code)
                OP_ADD:     op_name = "ADD    ";
                OP_REDUCE:  op_name = "REDUCE ";
                OP_DELETE:  op_name = "DELETE ";
                OP_REPLACE: op_name = "REPLACE";
                default:    op_name = "UNKNOWN";
            endcase
        end
    endfunction

    // Scoreboard & AXI-Stream stall-hold stability checker
    always @(posedge rclk or negedge rrst_n) begin : event_checker
        logic ev_err;
        if (!rrst_n) begin
            rx_idx       <= 0;
            holding_ev   <= 1'b0;
            held_ev_bits <= {ITCH_EV_WIDTH{1'b0}};
        end else begin
            // Check that ev_data never mutates while waiting on ev_ready == 0
            if (ev_valid && !ev_ready) begin
                if (!holding_ev) begin
                    holding_ev   <= 1'b1;
                    held_ev_bits <= cur_ev_bits;
                end else if (cur_ev_bits !== held_ev_bits) begin
                    $display("[STALL HOLD ERROR] Pass %0d @ %0t ns | ev_data changed while ev_ready=0!",
                             pass_id, $time);
                    mismatches <= mismatches + 1;
                end
            end

            if (ev_valid && ev_ready) begin
                if (holding_ev && (cur_ev_bits !== held_ev_bits)) begin
                    $display("[STALL RELEASE ERROR] Pass %0d @ %0t ns | ev_data changed on handshake edge!",
                             pass_id, $time);
                    mismatches <= mismatches + 1;
                end
                holding_ev <= 1'b0;

                if (rx_idx >= num_exp_events) begin
                    $display("[EXTRA EVENT ERROR] Pass %0d @ %0t ns | unexpected event #%0d",
                             pass_id, $time, rx_idx + 1);
                    mismatches <= mismatches + 1;
                end else begin
                    ev_err = 1'b0;
                    if (ev_data.op !== exp_op[rx_idx])       ev_err = 1'b1;
                    if (ev_data.order_ref !== exp_ref[rx_idx]) ev_err = 1'b1;

                    case (exp_op[rx_idx])
                        OP_ADD: begin
                            if (ev_data.side   !== exp_side[rx_idx])   ev_err = 1'b1;
                            if (ev_data.shares !== exp_shares[rx_idx]) ev_err = 1'b1;
                            if (ev_data.price  !== exp_price[rx_idx])  ev_err = 1'b1;
                        end
                        OP_REDUCE: begin
                            if (ev_data.shares !== exp_shares[rx_idx]) ev_err = 1'b1;
                        end
                        OP_DELETE: begin
                            // Only op and order_ref are active on Delete
                        end
                        OP_REPLACE: begin
                            if (ev_data.new_order_ref !== exp_new_ref[rx_idx]) ev_err = 1'b1;
                            if (ev_data.shares        !== exp_shares[rx_idx])  ev_err = 1'b1;
                            if (ev_data.price         !== exp_price[rx_idx])   ev_err = 1'b1;
                        end
                    endcase

                    if (ev_err) begin
                        if (mismatches < 20) begin
                            $display("[MISMATCH] Pass %0d seq=%0d | got (op=%0d side=%0b ref=%0d new=%0d sh=%0d px=%0d) != exp (op=%0d side=%0b ref=%0d new=%0d sh=%0d px=%0d)",
                                     pass_id, rx_idx + 1,
                                     ev_data.op, ev_data.side, ev_data.order_ref, ev_data.new_order_ref, ev_data.shares, ev_data.price,
                                     exp_op[rx_idx], exp_side[rx_idx], exp_ref[rx_idx], exp_new_ref[rx_idx], exp_shares[rx_idx], exp_price[rx_idx]);
                        end
                        mismatches <= mismatches + 1;
                        if (mismatches + 1 >= 20) begin
                            $display("[ABORT] Reached 20 mismatches in tb_fifo_parser; stopping.");
                            $finish;
                        end
                    end else if (pass_id == 1 && rx_idx < 10) begin
                        $display("  [Event %0d] type='%c' OP=%s | side=%s | ref=%0d | shares=%0d | price=%0d",
                                 rx_idx + 1,
                                 exp_raw_type[rx_idx],
                                 op_name(ev_data.op),
                                 ev_data.side ? "SELL" : "BUY ",
                                 ev_data.order_ref,
                                 ev_data.shares,
                                 ev_data.price);
                    end

                    // Keep VCD compact (~first 50 events) so GTKWave loads fast
                    if (pass_id == 1 && rx_idx == 50) begin
                        $dumpoff;
                    end
                end
                rx_idx <= rx_idx + 1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Pre-Load Reference Model & Execute Both Passes
    // -------------------------------------------------------------------------
    task preload_golden_reference;
        integer pre_fd, csv_fd;
        integer b_hi, b_lo, ch, k;
        integer pkt_len;
        integer csv_rows, scan_rc;
        reg [7:0]       pkt_buf [0:255];
        reg [15:0]      pkt_locate;
        reg [8*128-1:0] hdr_line;
        reg [63:0]      c_seq, c_ref, c_bpx, c_bqty, c_apx, c_aqty;
        reg [7:0]       c_type;
        begin
            num_exp_events   = 0;
            total_file_bytes = 0;
            csv_mismatches   = 0;

            pre_fd = $fopen("data/filtered_stimulus.itch", "rb");
            if (pre_fd == 0) begin
                $display("[FATAL] Could not open data/filtered_stimulus.itch (run vvp from project root)");
                $finish;
            end

            b_hi = $fgetc(pre_fd);
            while (b_hi != -1 && num_exp_events < MAX_EVENTS) begin
                b_lo = $fgetc(pre_fd);
                if (b_lo == -1) begin
                    $display("[FATAL] Truncated 2-byte length header in stimulus file");
                    $finish;
                end
                total_file_bytes = total_file_bytes + 2;
                pkt_len = ((b_hi & 32'hFF) << 8) | (b_lo & 32'hFF);

                for (k = 0; k < pkt_len; k = k + 1) begin
                    ch = $fgetc(pre_fd);
                    if (ch == -1) begin
                        $display("[FATAL] Truncated ITCH payload inside stimulus file");
                        $finish;
                    end
                    total_file_bytes = total_file_bytes + 1;
                    if (k < 256) pkt_buf[k] = ch[7:0];
                end

                pkt_locate = {pkt_buf[1], pkt_buf[2]};
                if (pkt_locate == TARGET_LOCATE) begin
                    case (pkt_buf[0])
                        "A", "F": begin
                            exp_raw_type[num_exp_events] = pkt_buf[0];
                            exp_op[num_exp_events]       = OP_ADD;
                            exp_side[num_exp_events]     = (pkt_buf[19] == "S") ? 1'b1 : 1'b0;
                            exp_ref[num_exp_events]      = {pkt_buf[11], pkt_buf[12], pkt_buf[13], pkt_buf[14],
                                                            pkt_buf[15], pkt_buf[16], pkt_buf[17], pkt_buf[18]};
                            exp_new_ref[num_exp_events]  = 64'd0;
                            exp_shares[num_exp_events]   = {pkt_buf[20], pkt_buf[21], pkt_buf[22], pkt_buf[23]};
                            exp_price[num_exp_events]    = {pkt_buf[32], pkt_buf[33], pkt_buf[34], pkt_buf[35]};
                            num_exp_events               = num_exp_events + 1;
                        end
                        "E", "C", "X": begin
                            exp_raw_type[num_exp_events] = pkt_buf[0];
                            exp_op[num_exp_events]       = OP_REDUCE;
                            exp_side[num_exp_events]     = 1'b0;
                            exp_ref[num_exp_events]      = {pkt_buf[11], pkt_buf[12], pkt_buf[13], pkt_buf[14],
                                                            pkt_buf[15], pkt_buf[16], pkt_buf[17], pkt_buf[18]};
                            exp_new_ref[num_exp_events]  = 64'd0;
                            exp_shares[num_exp_events]   = {pkt_buf[19], pkt_buf[20], pkt_buf[21], pkt_buf[22]};
                            exp_price[num_exp_events]    = 32'd0;
                            num_exp_events               = num_exp_events + 1;
                        end
                        "D": begin
                            exp_raw_type[num_exp_events] = pkt_buf[0];
                            exp_op[num_exp_events]       = OP_DELETE;
                            exp_side[num_exp_events]     = 1'b0;
                            exp_ref[num_exp_events]      = {pkt_buf[11], pkt_buf[12], pkt_buf[13], pkt_buf[14],
                                                            pkt_buf[15], pkt_buf[16], pkt_buf[17], pkt_buf[18]};
                            exp_new_ref[num_exp_events]  = 64'd0;
                            exp_shares[num_exp_events]   = 32'd0;
                            exp_price[num_exp_events]    = 32'd0;
                            num_exp_events               = num_exp_events + 1;
                        end
                        "U": begin
                            exp_raw_type[num_exp_events] = pkt_buf[0];
                            exp_op[num_exp_events]       = OP_REPLACE;
                            exp_side[num_exp_events]     = 1'b0;
                            exp_ref[num_exp_events]      = {pkt_buf[11], pkt_buf[12], pkt_buf[13], pkt_buf[14],
                                                            pkt_buf[15], pkt_buf[16], pkt_buf[17], pkt_buf[18]};
                            exp_new_ref[num_exp_events]  = {pkt_buf[19], pkt_buf[20], pkt_buf[21], pkt_buf[22],
                                                            pkt_buf[23], pkt_buf[24], pkt_buf[25], pkt_buf[26]};
                            exp_shares[num_exp_events]   = {pkt_buf[27], pkt_buf[28], pkt_buf[29], pkt_buf[30]};
                            exp_price[num_exp_events]    = {pkt_buf[31], pkt_buf[32], pkt_buf[33], pkt_buf[34]};
                            num_exp_events               = num_exp_events + 1;
                        end
                        default: begin
                            // Non-book messages ('R', 'S', 'H', 'P', etc.) produce no parser event
                        end
                    endcase
                end
                if (num_exp_events < MAX_EVENTS) begin
                    b_hi = $fgetc(pre_fd);
                end
            end
            $fclose(pre_fd);

            // Cross-check binary expectation table against data/golden_bbo.csv
            csv_fd   = $fopen("data/golden_bbo.csv", "r");
            csv_rows = 0;
            if (csv_fd == 0) begin
                $display("[WARN] Could not open data/golden_bbo.csv; skipping CSV cross-check");
            end else begin
                scan_rc = $fgets(hdr_line, csv_fd);
                while (!$feof(csv_fd) && csv_rows < num_exp_events) begin
                    scan_rc = $fscanf(csv_fd, "%d,%c,%d,%d,%d,%d,%d",
                                      c_seq, c_type, c_ref, c_bpx, c_bqty, c_apx, c_aqty);
                    if (scan_rc == 7) begin
                        if (csv_rows < num_exp_events) begin
                            if (c_type !== exp_raw_type[csv_rows]) begin
                                $display("[CSV TYPE MISMATCH] row %0d: csv='%c' vs itch='%c'",
                                         csv_rows + 1, c_type, exp_raw_type[csv_rows]);
                                csv_mismatches = csv_mismatches + 1;
                            end
                            if ((c_ref !== exp_ref[csv_rows]) &&
                                !(c_type == "U" && c_ref === exp_new_ref[csv_rows])) begin
                                $display("[CSV REF MISMATCH] row %0d: csv=%0d vs itch=%0d",
                                         csv_rows + 1, c_ref, exp_ref[csv_rows]);
                                csv_mismatches = csv_mismatches + 1;
                            end
                        end
                        csv_rows = csv_rows + 1;
                    end
                end
                $fclose(csv_fd);
                if (csv_rows != num_exp_events) begin
                    $display("[CSV COUNT MISMATCH] golden_bbo.csv rows=%0d vs ITCH book events=%0d",
                             csv_rows, num_exp_events);
                    csv_mismatches = csv_mismatches + 1;
                end
            end

            $display("[SETUP] Stimulus bytes: %0d | Expected AAPL book events: %0d | CSV rows: %0d (CSV mismatches: %0d)",
                     total_file_bytes, num_exp_events, csv_rows, csv_mismatches);
        end
    endtask

    integer watchdog;
    integer pass1_events;
    integer pass2_events;

    initial begin
        $dumpfile("tb_fifo_parser.vcd");
        $dumpvars(0, tb_fifo_parser);

        preload_golden_reference();

        mismatches      = 0;
        saw_afull_pass2 = 1'b0;
        stream_enable   = 1'b0;
        respect_afull   = 1'b0;
        stall_mode      = 1'b0;
        pass_id         = 1;

        // ---------------------------------------------------------------------
        // PASS 1: Nominal Pi GPIO (~21.1 MHz) -> FPGA Core (100 MHz), No Stalls
        // ---------------------------------------------------------------------
        $display("\n[PASS 1] Nominal CDC Stream (wclk=21.1 MHz, rclk=100 MHz, ev_ready=1)...");
        w_half_period = 23.7;
        r_half_period = 5.0;

        itch_fd = $fopen("data/filtered_stimulus.itch", "rb");
        wrst_n  = 1'b0;
        rrst_n  = 1'b0;
        repeat (6) @(posedge wclk);
        repeat (6) @(posedge rclk);
        wrst_n = 1'b1;
        rrst_n = 1'b1;
        repeat (4) @(posedge wclk);

        @(posedge wclk);
        stream_enable <= 1'b1;

        watchdog = 0;
        while ((!stream_eof || (rx_idx < num_exp_events)) && watchdog < 5000000) begin
            @(posedge rclk);
            watchdog = watchdog + 1;
        end
        repeat (20) @(posedge rclk);
        stream_enable = 1'b0;
        $fclose(itch_fd);
        pass1_events = rx_idx;

        if (bytes_pushed != total_file_bytes) begin
            $display("[PASS 1 BYTE COUNT ERROR] pushed=%0d vs file=%0d", bytes_pushed, total_file_bytes);
            mismatches = mismatches + 1;
        end
        $display("[PASS 1 DONE] Bytes pushed: %0d | Events decoded: %0d/%0d | Mismatches: %0d",
                 bytes_pushed, pass1_events, num_exp_events, mismatches);

        // ---------------------------------------------------------------------
        // PASS 2: Fast Writer + Downstream Order-Book Stalls + w_almost_full
        // ---------------------------------------------------------------------
        $display("\n[PASS 2] Backpressure Stress (wclk=79.4 MHz, rclk=100 MHz, random ev_ready stalls)...");
        pass_id       = 2;
        w_half_period = 6.3;  // 12.6 ns (~79.4 MHz)
        r_half_period = 5.0;  // 10.0 ns (100 MHz)
        respect_afull = 1'b1;
        stall_mode    = 1'b1;

        itch_fd = $fopen("data/filtered_stimulus.itch", "rb");
        wrst_n  = 1'b0;
        rrst_n  = 1'b0;
        repeat (8) @(posedge wclk);
        repeat (8) @(posedge rclk);
        wrst_n = 1'b1;
        rrst_n = 1'b1;
        repeat (4) @(posedge wclk);

        @(posedge wclk);
        stream_enable <= 1'b1;

        watchdog = 0;
        while ((!stream_eof || (rx_idx < num_exp_events)) && watchdog < 8000000) begin
            @(posedge rclk);
            watchdog = watchdog + 1;
        end
        repeat (20) @(posedge rclk);
        stream_enable = 1'b0;
        $fclose(itch_fd);
        pass2_events = rx_idx;

        if (bytes_pushed != total_file_bytes) begin
            $display("[PASS 2 BYTE COUNT ERROR] pushed=%0d vs file=%0d", bytes_pushed, total_file_bytes);
            mismatches = mismatches + 1;
        end
        $display("[PASS 2 DONE] Bytes pushed: %0d | Events decoded: %0d/%0d | w_almost_full triggered: %0b | Mismatches: %0d",
                 bytes_pushed, pass2_events, num_exp_events, saw_afull_pass2, mismatches);

        // ---------------------------------------------------------------------
        // Final Integration Verdict
        // ---------------------------------------------------------------------
        $display("----------------------------------------------------------------");
        $display("[CDC + ITCH PARSER RESULT] Pass 1: %0d/%0d | Pass 2: %0d/%0d",
                 pass1_events, num_exp_events, pass2_events, num_exp_events);
        $display("                           CSV Errors: %0d | Event Mismatches: %0d | Backpressure Exercised: %0b",
                 csv_mismatches, mismatches, saw_afull_pass2);
        if (mismatches == 0 && csv_mismatches == 0 &&
            pass1_events == num_exp_events && pass2_events == num_exp_events &&
            num_exp_events > 0 && saw_afull_pass2) begin
            $display("                           STATUS: PASS");
        end else begin
            $display("                           STATUS: FAIL");
        end
        $display("----------------------------------------------------------------");
        $finish;
    end

endmodule
