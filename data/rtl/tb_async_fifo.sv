`timescale 1ns/1ps

module tb_async_fifo;

    localparam int DATA_WIDTH         = 8;
    localparam int ADDR_WIDTH         = 9;
    localparam int DEPTH              = 1 << ADDR_WIDTH;
    localparam int ALMOST_FULL_MARGIN = 16;

    // Clocks & resets
    logic                  wclk = 1'b0;
    logic                  rclk = 1'b0;
    logic                  wrst_n;
    logic                  rrst_n;

    // Dynamic half-periods (ns) so one run covers all clock-ratio regimes
    real w_half_period = 5.0;   // 10.0 ns (100 MHz)
    real r_half_period = 18.5;  // 37.0 ns (~27 MHz)

    always #(w_half_period) wclk = ~wclk;
    always #(r_half_period) rclk = ~rclk;

    // DUT signals
    logic                  w_en;
    logic [DATA_WIDTH-1:0] w_data;
    logic                  w_full;
    logic                  w_almost_full;

    logic                  r_en;
    logic [DATA_WIDTH-1:0] r_data;
    logic                  r_empty;

    async_fifo #(
        .DATA_WIDTH         (DATA_WIDTH),
        .ADDR_WIDTH         (ADDR_WIDTH),
        .ALMOST_FULL_MARGIN (ALMOST_FULL_MARGIN)
    ) dut (
        .wclk          (wclk),
        .wrst_n        (wrst_n),
        .w_en          (w_en),
        .w_data        (w_data),
        .w_full        (w_full),
        .w_almost_full (w_almost_full),
        .rclk          (rclk),
        .rrst_n        (rrst_n),
        .r_en          (r_en),
        .r_data        (r_data),
        .r_empty       (r_empty)
    );

    // -------------------------------------------------------------------------
    // Golden Reference Scoreboard (fixed array for iverilog -g2012 reliability)
    // -------------------------------------------------------------------------
    logic [DATA_WIDTH-1:0] ref_mem [0:8191];
    logic [DATA_WIDTH-1:0] data_salt;
    integer                ref_tail;
    integer                ref_head;
    integer                total_written;
    integer                total_read;
    integer                total_checked;
    integer                fwft_checks;
    integer                data_errors;
    integer                gray_errors;
    logic                  saw_afull;
    logic                  saw_full;

    // Deterministic byte pattern + salt (flipped after mid-stream reset to catch stale BRAM leaks)
    assign w_data = (total_written[7:0] ^ total_written[15:8]) ^ data_salt;

    // Write-side monitor (flushes epoch pointers on wrst_n, keeps sticky flags intact)
    always @(posedge wclk or negedge wrst_n) begin
        if (!wrst_n) begin
            ref_tail      <= 0;
            total_written <= 0;
        end else begin
            if (w_almost_full) saw_afull <= 1'b1;
            if (w_full)        saw_full  <= 1'b1;

            if (w_en && !w_full) begin
                ref_mem[ref_tail[12:0]] <= w_data;
                ref_tail                <= ref_tail + 1;
                total_written           <= total_written + 1;
            end
        end
    end

    // Read-side monitor & continuous FWFT lookahead checker (checks r_data even when r_en == 0)
    always @(posedge rclk or negedge rrst_n) begin
        if (!rrst_n) begin
            ref_head   <= 0;
            total_read <= 0;
        end else if (!r_empty) begin
            fwft_checks <= fwft_checks + 1;
            if ((^r_data === 1'bx) || (r_data !== ref_mem[ref_head[12:0]])) begin
                $display("[FWFT/DATA ERROR] @ %0t ns | r_en=%0b byte #%0d: got 0x%02h, expected 0x%02h",
                         $time, r_en, total_read, r_data, ref_mem[ref_head[12:0]]);
                data_errors <= data_errors + 1;
            end
            if (r_en) begin
                ref_head      <= ref_head + 1;
                total_read    <= total_read + 1;
                total_checked <= total_checked + 1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // 1-Bit Gray-Code Invariant Checkers: (diff & (diff - 1)) == 0
    // -------------------------------------------------------------------------
    logic [ADDR_WIDTH:0] prev_g_wptr, prev_g_rptr;
    logic [ADDR_WIDTH:0] diff_w, diff_r;

    always @(posedge wclk or negedge wrst_n) begin
        if (!wrst_n) begin
            prev_g_wptr <= {(ADDR_WIDTH+1){1'b0}};
        end else begin
            diff_w = dut.g_wptr ^ prev_g_wptr;
            if ((diff_w & (diff_w - 1'b1)) != {(ADDR_WIDTH+1){1'b0}}) begin
                $display("[GRAY ERROR] wclk @ %0t ns: g_wptr jumped %b -> %b",
                         $time, prev_g_wptr, dut.g_wptr);
                gray_errors <= gray_errors + 1;
            end
            prev_g_wptr <= dut.g_wptr;
        end
    end

    always @(posedge rclk or negedge rrst_n) begin
        if (!rrst_n) begin
            prev_g_rptr <= {(ADDR_WIDTH+1){1'b0}};
        end else begin
            diff_r = dut.g_rptr ^ prev_g_rptr;
            if ((diff_r & (diff_r - 1'b1)) != {(ADDR_WIDTH+1){1'b0}}) begin
                $display("[GRAY ERROR] rclk @ %0t ns: g_rptr jumped %b -> %b",
                         $time, prev_g_rptr, dut.g_rptr);
                gray_errors <= gray_errors + 1;
            end
            prev_g_rptr <= dut.g_rptr;
        end
    end

    // -------------------------------------------------------------------------
    // Test Sequence
    // -------------------------------------------------------------------------
    integer timeout;
    integer target_wr;
    integer pre_test4_wr;
    integer burst_start;

    initial begin
        $dumpfile("tb_async_fifo.vcd");
        $dumpvars(0, tb_async_fifo);

        // Cumulative run-wide trackers (not cleared by mid-stream reset)
        data_salt     = 8'h00;
        total_checked = 0;
        fwft_checks   = 0;
        data_errors   = 0;
        gray_errors   = 0;
        saw_afull     = 1'b0;
        saw_full      = 1'b0;

        wrst_n = 1'b0;
        rrst_n = 1'b0;
        w_en   = 1'b0;
        r_en   = 1'b0;

        repeat (5) @(posedge rclk);
        wrst_n = 1'b1;
        rrst_n = 1'b1;
        repeat (3) @(posedge rclk);

        // ---------------------------------------------------------------------
        // TEST 1: Fast Write (10 ns) / Slow Read (37 ns) — Full & Overflow Test
        // ---------------------------------------------------------------------
        $display("[TEST 1] Fast Write / Slow Read: filling to w_almost_full and w_full...");
        w_half_period = 5.0;
        r_half_period = 18.5;

        @(posedge wclk);
        w_en <= 1'b1;
        timeout = 0;
        while (!w_full && timeout < 600) begin
            @(posedge wclk);
            timeout = timeout + 1;
        end
        // Deliberately push 10 extra cycles while w_full == 1 (overflow check)
        repeat (10) @(posedge wclk);
        w_en <= 1'b0;

        // Drain everything and keep r_en = 1 for 10 extra cycles while empty (underflow check)
        @(posedge rclk);
        r_en <= 1'b1;
        while (total_read < total_written) @(posedge rclk);
        repeat (10) @(posedge rclk);
        r_en <= 1'b0;
        $display("         Done (written=%0d, read=%0d, saw_afull=%0b, saw_full=%0b)",
                 total_written, total_read, saw_afull, saw_full);

        // ---------------------------------------------------------------------
        // TEST 2: Slow Write (47 ns) / Fast Read (10 ns) — Constant Empty Test
        // ---------------------------------------------------------------------
        $display("[TEST 2] Slow Write / Fast Read: continuous reads against slow writer...");
        w_half_period = 23.5;
        r_half_period = 5.0;
        target_wr     = total_written + 100;

        @(posedge rclk);
        r_en <= 1'b1;

        @(posedge wclk);
        w_en <= 1'b1;
        while (total_written < target_wr) @(posedge wclk);
        w_en <= 1'b0;

        while (total_read < total_written) @(posedge rclk);
        repeat (5) @(posedge rclk);
        r_en <= 1'b0;
        $display("         Done (written=%0d, read=%0d)", total_written, total_read);

        // ---------------------------------------------------------------------
        // TEST 3: Sliding Phase (10.0 ns vs 13.7 ns) + 2,500-Byte Wrap-Around
        // ---------------------------------------------------------------------
        $display("[TEST 3] Sliding Phase + Pointer Wrap-Around (2500 bytes, random stalls)...");
        w_half_period = 5.0;
        r_half_period = 6.85;
        target_wr     = total_written + 2500;

        fork
            begin
                while (total_written < target_wr) begin
                    @(posedge wclk);
                    w_en <= (($random & 32'h3) != 0);
                end
                @(posedge wclk);
                w_en <= 1'b0;
            end
            begin
                while (total_written < target_wr) begin
                    @(posedge rclk);
                    r_en <= (($random & 32'h3) != 0);
                end
            end
        join

        // Wait for final write pointer to cross 2-FF sync, then drain remaining bytes
        @(posedge wclk);
        repeat (5) @(posedge rclk);
        r_en <= 1'b1;
        while (total_read < total_written) @(posedge rclk);
        repeat (5) @(posedge rclk);
        r_en <= 1'b0;
        $display("         Done (written=%0d, read=%0d)", total_written, total_read);

        // ---------------------------------------------------------------------
        // TEST 4: 16-Byte w_almost_full Headroom Burst + Staggered Mid-Stream Reset
        // ---------------------------------------------------------------------
        $display("[TEST 4] Checking %0d-byte post-w_almost_full burst & staggered mid-stream reset...",
                 ALMOST_FULL_MARGIN);
        w_half_period = 5.00;
        r_half_period = 5.01;
        repeat (6) @(posedge wclk);
        pre_test4_wr  = total_written;

        // Fill until w_almost_full rises, then blast ALMOST_FULL_MARGIN in-flight bytes
        @(posedge wclk);
        w_en <= 1'b1;
        timeout = 0;
        while (!w_almost_full && timeout < 600) begin
            @(posedge wclk);
            timeout = timeout + 1;
        end
        burst_start = total_written; // First wclk edge where w_almost_full is observed high
        repeat (ALMOST_FULL_MARGIN - 1) @(posedge wclk);
        w_en <= 1'b0;
        @(posedge wclk);

        if ((burst_start - pre_test4_wr) < (DEPTH - ALMOST_FULL_MARGIN - 4)) begin
            $display("[AFULL EARLY ERROR] w_almost_full tripped too early after only %0d writes",
                     burst_start - pre_test4_wr);
            data_errors = data_errors + 1;
        end
        if ((total_written - burst_start) != ALMOST_FULL_MARGIN) begin
            $display("[AFULL HEADROOM ERROR] Accepted %0d/%0d post-afull burst bytes",
                     total_written - burst_start, ALMOST_FULL_MARGIN);
            data_errors = data_errors + 1;
        end

        // Read 100 bytes so ~413 bytes remain inside M10K and out_valid == 1, then reset mid-stream
        @(posedge rclk);
        r_en <= 1'b1;
        repeat (100) @(posedge rclk);
        r_en <= 1'b0;
        @(posedge rclk);

        #1;
        wrst_n    = 1'b0;
        rrst_n    = 1'b0;
        data_salt = 8'hA5; // Invert post-reset byte pattern so stale M10K/ram_dout bytes cannot match
        repeat (4) @(posedge wclk);
        repeat (4) @(posedge rclk);

        if (r_empty !== 1'b1 || w_full !== 1'b0 || w_almost_full !== 1'b0) begin
            $display("[RESET ERROR] Flags failed to clear during mid-stream reset (empty=%0b full=%0b afull=%0b)",
                     r_empty, w_full, w_almost_full);
            data_errors = data_errors + 1;
        end

        // Staggered release: wake write domain early and push 12 salted bytes while rrst_n is still low
        @(posedge wclk);
        #1;
        wrst_n = 1'b1;
        @(posedge wclk);
        w_en <= 1'b1;
        repeat (12) @(posedge wclk);
        w_en <= 1'b0;
        @(posedge wclk);

        // Wake read domain late; hold r_en = 0 for 5 cycles once r_empty drops to test FWFT lookahead hold
        @(posedge rclk);
        #1;
        rrst_n = 1'b1;
        timeout = 0;
        while (r_empty && timeout < 50) begin
            @(posedge rclk);
            timeout = timeout + 1;
        end
        repeat (5) @(posedge rclk);

        r_en <= 1'b1;
        timeout = 0;
        while (total_read < total_written && timeout < 100) begin
            @(posedge rclk);
            timeout = timeout + 1;
        end
        @(posedge rclk);
        r_en <= 1'b0;
        @(posedge rclk);
        $display("         Done (post-reset written=%0d, read=%0d, errors=%0d)",
                 total_written, total_read, data_errors);

        // ---------------------------------------------------------------------
        // TEST 5: Near-Matched Clocks (10.00 ns vs 10.02 ns) 0/1-Byte Boundary Thrash
        // ---------------------------------------------------------------------
        $display("[TEST 5] Near-matched clocks sweeping phase across 0/1-byte FWFT boundary (800 bytes)...");
        w_half_period = 5.00; // 10.00 ns
        r_half_period = 5.01; // 10.02 ns (20 ps phase drift per cycle)
        target_wr     = total_written + 800;

        @(posedge rclk);
        r_en <= 1'b1;

        while (total_written < target_wr) begin
            @(posedge wclk);
            w_en <= ~w_en; // 50% duty cycle keeps FIFO oscillating across empty <-> 1 byte
        end
        w_en <= 1'b0;

        repeat (6) @(posedge rclk);
        timeout = 0;
        while (total_read < total_written && timeout < 200) begin
            @(posedge rclk);
            timeout = timeout + 1;
        end
        repeat (5) @(posedge rclk);
        r_en <= 1'b0;
        @(posedge rclk);
        $display("         Done (epoch written=%0d, epoch read=%0d)", total_written, total_read);

        // ---------------------------------------------------------------------
        // Final Verdict
        // ---------------------------------------------------------------------
        $display("----------------------------------------------------------------");
        $display("[CDC FIFO RESULT] Bytes Checked: %0d | FWFT Lookahead Checks: %0d",
                 total_checked, fwft_checks);
        $display("                  Data Errors: %0d | Gray Errors: %0d",
                 data_errors, gray_errors);
        $display("                  Flags Triggered: w_almost_full=%0b | w_full=%0b | r_empty=%0b",
                 saw_afull, saw_full, r_empty);
        if (data_errors == 0 && gray_errors == 0 &&
            total_written == total_read && total_checked >= 3500 &&
            saw_afull && saw_full && r_empty) begin
            $display("                  STATUS: PASS");
        end else begin
            $display("                  STATUS: FAIL");
        end
        $display("----------------------------------------------------------------");
        $finish;
    end

endmodule
