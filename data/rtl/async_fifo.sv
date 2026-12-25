`timescale 1ns/1ps

module async_fifo #(
    parameter int DATA_WIDTH         = 8,
    parameter int ADDR_WIDTH         = 9,   // 2^9 = 512-byte buffer (1 Cyclone V M10K block)
    parameter int ALMOST_FULL_MARGIN = 16   // Headroom for RPi GPIO backpressure
) (
    // Write Clock Domain (Raspberry Pi source-synchronous GPIO clock)
    input  logic                  wclk,
    input  logic                  wrst_n,
    input  logic                  w_en,
    input  logic [DATA_WIDTH-1:0] w_data,
    output logic                  w_full,
    output logic                  w_almost_full,

    // Read Clock Domain (FPGA internal core clock)
    input  logic                  rclk,
    input  logic                  rrst_n,
    input  logic                  r_en,
    output logic [DATA_WIDTH-1:0] r_data,
    output logic                  r_empty
);

    localparam integer DEPTH = 1 << ADDR_WIDTH;
    localparam [ADDR_WIDTH:0] AFULL_THRESH = DEPTH - ALMOST_FULL_MARGIN;

    // Dual-port memory inferred as Cyclone V M10K Block RAM
    (* ramstyle = "M10K" *) logic [DATA_WIDTH-1:0] mem [0:DEPTH-1];

    // (ADDR_WIDTH+1)-bit pointers: extra MSB distinguishes full wrap-around from empty
    logic [ADDR_WIDTH:0] b_wptr, b_wptr_next;
    logic [ADDR_WIDTH:0] g_wptr, g_wptr_next;
    logic [ADDR_WIDTH:0] b_rptr, b_rptr_next;
    logic [ADDR_WIDTH:0] g_rptr, g_rptr_next;
    
    // 2-FF Gray pointer synchronizers (orange flip-flop pairs in diagram)
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic [ADDR_WIDTH:0] g_rptr_sync1, g_rptr_sync;

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic [ADDR_WIDTH:0] g_wptr_sync1, g_wptr_sync;

    // Helper: Gray-to-binary conversion (used only on already-synchronized pointer)
    function automatic logic [ADDR_WIDTH:0] gray2bin(input logic [ADDR_WIDTH:0] gray);
        integer i;
        gray2bin[ADDR_WIDTH] = gray[ADDR_WIDTH];
        for (i = ADDR_WIDTH - 1; i >= 0; i = i - 1) begin
            gray2bin[i] = gray2bin[i + 1] ^ gray[i];
        end
    endfunction

    // =========================================================================
    // 1. Write Pointer Handler & Read-Pointer Synchronizer (wclk domain)
    // =========================================================================
    logic                w_push;
    logic                w_full_next;
    logic [ADDR_WIDTH:0] b_rptr_sync;
    logic [ADDR_WIDTH:0] w_fill_next;

    assign w_push      = w_en && !w_full;
    assign b_wptr_next = b_wptr + {{ADDR_WIDTH{1'b0}}, w_push};
    assign g_wptr_next = (b_wptr_next >> 1) ^ b_wptr_next;

    // Full when next Gray write pointer laps synced Gray read pointer (top 2 MSBs inverted)
    assign w_full_next = (g_wptr_next == {~g_rptr_sync[ADDR_WIDTH:ADDR_WIDTH-1],
                                           g_rptr_sync[ADDR_WIDTH-2:0]});

    assign b_rptr_sync = gray2bin(g_rptr_sync);
    assign w_fill_next = b_wptr_next - b_rptr_sync;

    // Synchronous M10K write port (kept without async reset so Quartus infers BRAM)
    always_ff @(posedge wclk) begin
        if (w_push) begin
            mem[b_wptr[ADDR_WIDTH-1:0]] <= w_data;
        end
    end

    always_ff @(posedge wclk or negedge wrst_n) begin
        if (!wrst_n) begin
            b_wptr        <= {(ADDR_WIDTH+1){1'b0}};
            g_wptr        <= {(ADDR_WIDTH+1){1'b0}};
            w_full        <= 1'b0;
            w_almost_full <= 1'b0;
            g_rptr_sync1  <= {(ADDR_WIDTH+1){1'b0}};
            g_rptr_sync   <= {(ADDR_WIDTH+1){1'b0}};
        end else begin
            b_wptr        <= b_wptr_next;
            g_wptr        <= g_wptr_next;
            w_full        <= w_full_next;
            w_almost_full <= (w_fill_next >= AFULL_THRESH);

            // 2-FF sync: rclk Gray read pointer -> wclk domain
            g_rptr_sync1  <= g_rptr;
            g_rptr_sync   <= g_rptr_sync1;
        end
    end

    // =========================================================================
    // 2. Read Pointer Handler, Write-Pointer Sync & FWFT Prefetch (rclk domain)
    // =========================================================================
    logic                  ram_empty;
    logic                  ram_pop;
    logic                  out_valid;
    logic                  r_fire;
    logic [DATA_WIDTH-1:0] ram_dout;

    // Internal RAM is empty when Gray read pointer equals synced Gray write pointer
    assign ram_empty   = (g_rptr == g_wptr_sync);

    // FWFT prefetch: automatically pop M10K into ram_dout whenever output stage is free or consumed
    assign r_fire      = r_en && out_valid;
    assign ram_pop     = !ram_empty && (!out_valid || r_fire);
    assign b_rptr_next = b_rptr + {{ADDR_WIDTH{1'b0}}, ram_pop};
    assign g_rptr_next = (b_rptr_next >> 1) ^ b_rptr_next;

    // Synchronous M10K read port (no async reset so Quartus uses dedicated M10K RAM)
    always_ff @(posedge rclk) begin
        if (ram_pop) begin
            ram_dout <= mem[b_rptr[ADDR_WIDTH-1:0]];
        end
    end

    always_ff @(posedge rclk or negedge rrst_n) begin
        if (!rrst_n) begin
            b_rptr       <= {(ADDR_WIDTH+1){1'b0}};
            g_rptr       <= {(ADDR_WIDTH+1){1'b0}};
            out_valid    <= 1'b0;
            g_wptr_sync1 <= {(ADDR_WIDTH+1){1'b0}};
            g_wptr_sync  <= {(ADDR_WIDTH+1){1'b0}};
        end else begin
            b_rptr       <= b_rptr_next;
            g_rptr       <= g_rptr_next;

            // 2-FF sync: wclk Gray write pointer -> rclk domain
            g_wptr_sync1 <= g_wptr;
            g_wptr_sync  <= g_wptr_sync1;

            if (ram_pop) begin
                out_valid <= 1'b1;
            end else if (r_fire) begin
                out_valid <= 1'b0;
            end
        end
    end

    assign r_data  = ram_dout;
    assign r_empty = ~out_valid;

endmodule
