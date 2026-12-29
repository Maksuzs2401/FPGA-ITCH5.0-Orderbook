`timescale 1ns/1ps

import itch_pkg::*;

// =============================================================================
// Order Table Submodule (order_table.sv)
//
// Stores all currently open orders in Cyclone V M10K BRAM (32,768 x 90 bits):
//   Row layout: { valid(1), side(1), tag(32), price(32), shares(SHARES_W) }
//
// Features:
//   - Zero-DSP XOR-shift hashing (fold_order_ref + hash_ord)
//   - Linear probing for collision handling
//   - Tombstone-free Knuth Algorithm R backward-shift deletion
//   - Registered M10K inputs/outputs (ram_q -> rdata) for high-Fmax timing
// =============================================================================
module order_table #(
    parameter int IDX_BITS = 15,  // 2^15 = 32,768 concurrent live orders
    parameter int SHARES_W = 24   // 24-bit per-order shares (up to 16,777,215)
) (
    input  logic                clk,
    input  logic                rst_n,

    // High once post-reset hardware M10K clear sweep finishes
    output logic                init_done,

    // Command interface (1-cycle cmd_valid pulse when idle)
    input  logic                cmd_valid,
    input  logic [1:0]          cmd_op,
    input  logic                cmd_side,
    input  logic [63:0]         cmd_order_ref,
    input  logic [31:0]         cmd_px,
    input  logic [31:0]         cmd_shares,

    // Completion outputs (done pulses 1 cycle; res_* held until next command)
    output logic                done,
    output logic                found,
    output logic                res_side,
    output logic [31:0]         res_px,
    output logic [31:0]         res_removed_sh
);

    localparam int DEPTH   = 1 << IDX_BITS;
    localparam int ENTRY_W = 2 + 32 + 32 + SHARES_W; // {valid, side, tag32, px32, sh24}

    // =========================================================================
    // Zero-DSP Hash & Clamp Helpers
    // =========================================================================
    function automatic logic [31:0] fold_order_ref(input logic [63:0] ref64);
        fold_order_ref = ref64[31:0] ^ ref64[63:32];
    endfunction

    function automatic logic [IDX_BITS-1:0] hash_ord(input logic [31:0] tag);
        logic [31:0] x, y;
        begin
            x = tag ^ (tag >> 15) ^ (tag >> 7) ^ {17'd0, tag[12:0], 2'b00};
            y = x ^ (x >> 11);
            hash_ord = y[IDX_BITS-1:0];
        end
    endfunction

    function automatic logic [SHARES_W-1:0] clamp_shares(input logic [31:0] sh32);
        if (SHARES_W >= 32) begin
            clamp_shares = sh32[SHARES_W-1:0];
        end else if (|sh32[31:SHARES_W]) begin
            clamp_shares = {SHARES_W{1'b1}};
        end else begin
            clamp_shares = sh32[SHARES_W-1:0];
        end
    endfunction

    // =========================================================================
    // Cyclone V M10K Simple Dual-Port RAM with 2-Stage Read Pipeline
    // =========================================================================
    (* ramstyle = "M10K, no_rw_check" *) logic [ENTRY_W-1:0] mem [0:DEPTH-1];

    logic                we_r;
    logic [IDX_BITS-1:0] waddr_r, raddr_r;
    logic [ENTRY_W-1:0]  wdata_r, ram_q, rdata;
    logic [IDX_BITS-1:0] r_home_r;

    always_ff @(posedge clk) begin
        if (we_r) mem[waddr_r] <= wdata_r;
        ram_q <= mem[raddr_r];
    end

    always_ff @(posedge clk) begin
        rdata    <= ram_q;
        r_home_r <= hash_ord(ram_q[SHARES_W + 32 +: 32]);
    end

    // Unpacked read fields
    logic                r_val;
    logic                r_side;
    logic [31:0]         r_tag;
    logic [31:0]         r_px;
    logic [SHARES_W-1:0] r_sh;
    assign {r_val, r_side, r_tag, r_px, r_sh} = rdata;

    // =========================================================================
    // FSM States & Registers
    // =========================================================================
    typedef enum logic [2:0] {
        S_INIT       = 3'd0,
        S_INIT_FLUSH = 3'd1,
        S_IDLE       = 3'd2,
        S_W1         = 3'd3,
        S_W2         = 3'd4,
        S_ADD_PROBE  = 3'd5,
        S_MOD_PROBE  = 3'd6,
        S_DEL        = 3'd7
    } state_e;

    state_e              state;
    logic [IDX_BITS-1:0] init_idx;
    logic [IDX_BITS-1:0] idx, hole, probes;

    logic [1:0]          op_r;
    logic                side_r;
    logic [31:0]         tag_r;
    logic [31:0]         px_r;
    logic [SHARES_W-1:0] sh_r;

    assign init_done = (state != S_INIT) && (state != S_INIT_FLUSH);

    // Local combinational helpers
    logic                is_partial_reduce;
    logic [SHARES_W-1:0] partial_rem_sh;
    logic [SHARES_W-1:0] removed_sh;
    logic [IDX_BITS-1:0] d_home, d_hole;

    assign is_partial_reduce = (op_r == OP_REDUCE) && (r_sh > sh_r);
    assign partial_rem_sh    = r_sh - sh_r;
    assign removed_sh        = is_partial_reduce ? sh_r : r_sh;
    assign d_home            = idx - r_home_r;
    assign d_hole            = idx - hole;

    // =========================================================================
    // Sequential FSM
    // =========================================================================
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= S_INIT;
            init_idx       <= {IDX_BITS{1'b0}};
            we_r           <= 1'b0;
            waddr_r        <= {IDX_BITS{1'b0}};
            raddr_r        <= {IDX_BITS{1'b0}};
            wdata_r        <= {ENTRY_W{1'b0}};
            idx            <= {IDX_BITS{1'b0}};
            hole           <= {IDX_BITS{1'b0}};
            probes         <= {IDX_BITS{1'b0}};
            op_r           <= OP_ADD;
            side_r         <= 1'b0;
            tag_r          <= 32'd0;
            px_r           <= 32'd0;
            sh_r           <= {SHARES_W{1'b0}};
            done           <= 1'b0;
            found          <= 1'b0;
            res_side       <= 1'b0;
            res_px         <= 32'd0;
            res_removed_sh <= 32'd0;
        end else begin
            we_r <= 1'b0;
            done <= 1'b0;

            case (state)
                // Clear all BRAM rows after reset
                S_INIT: begin
                    we_r    <= 1'b1;
                    waddr_r <= init_idx;
                    wdata_r <= {ENTRY_W{1'b0}};
                    if (init_idx == {IDX_BITS{1'b1}}) begin
                        state <= S_INIT_FLUSH;
                    end else begin
                        init_idx <= init_idx + 1'b1;
                    end
                end

                S_INIT_FLUSH: begin
                    state <= S_IDLE;
                end

                // Accept a new order lookup / insert / modify command
                S_IDLE: begin
                    if (cmd_valid) begin
                        op_r    <= cmd_op;
                        side_r  <= cmd_side;
                        tag_r   <= fold_order_ref(cmd_order_ref);
                        px_r    <= cmd_px;
                        sh_r    <= clamp_shares(cmd_shares);
                        idx     <= hash_ord(fold_order_ref(cmd_order_ref));
                        raddr_r <= hash_ord(fold_order_ref(cmd_order_ref));
                        probes  <= {IDX_BITS{1'b0}};
                        state   <= S_W1;
                    end
                end

                // 2-cycle M10K read pipeline prime
                S_W1: begin
                    raddr_r <= raddr_r + 1'b1;
                    state   <= S_W2;
                end

                S_W2: begin
                    raddr_r <= raddr_r + 1'b1;
                    state   <= (op_r == OP_ADD) ? S_ADD_PROBE : S_MOD_PROBE;
                end

                // Insert or overwrite order (OP_ADD / OP_REPLACE Phase-B)
                S_ADD_PROBE: begin
                    waddr_r <= idx;
                    wdata_r <= {1'b1, side_r, tag_r, px_r, sh_r};
                    if (!r_val || (r_tag == tag_r)) begin
                        we_r  <= 1'b1;
                        found <= 1'b1;
                        done  <= 1'b1;
                        state <= S_IDLE;
                    end else if (probes == {IDX_BITS{1'b1}}) begin
                        found <= 1'b0;
                        done  <= 1'b1;
                        state <= S_IDLE;
                    end else begin
                        idx     <= idx + 1'b1;
                        raddr_r <= raddr_r + 1'b1;
                        probes  <= probes + 1'b1;
                    end
                end

                // Find existing order for REDUCE / DELETE / REPLACE Phase-A
                S_MOD_PROBE: begin
                    res_side       <= r_side;
                    res_px         <= r_px;
                    res_removed_sh <= {{(32-SHARES_W){1'b0}}, removed_sh};
                    waddr_r        <= idx;
                    wdata_r        <= {1'b1, r_side, r_tag, r_px, partial_rem_sh};

                    if (!r_val) begin
                        found <= 1'b0;
                        done  <= 1'b1;
                        state <= S_IDLE;
                    end else if (r_tag == tag_r) begin
                        found <= 1'b1;
                        if (is_partial_reduce) begin
                            we_r  <= 1'b1;
                            done  <= 1'b1;
                            state <= S_IDLE;
                        end else begin
                            hole    <= idx;
                            idx     <= idx + 1'b1;
                            raddr_r <= raddr_r + 1'b1;
                            probes  <= {IDX_BITS{1'b0}};
                            state   <= S_DEL;
                        end
                    end else if (probes == {IDX_BITS{1'b1}}) begin
                        found <= 1'b0;
                        done  <= 1'b1;
                        state <= S_IDLE;
                    end else begin
                        idx     <= idx + 1'b1;
                        raddr_r <= raddr_r + 1'b1;
                        probes  <= probes + 1'b1;
                    end
                end

                // Knuth Algorithm R backward-shift deletion (tombstone-free)
                S_DEL: begin
                    waddr_r <= hole;
                    if (!r_val || (probes == ({IDX_BITS{1'b1}} - 2'd3))) begin
                        we_r    <= 1'b1;
                        wdata_r <= {ENTRY_W{1'b0}};
                        done    <= 1'b1;
                        state   <= S_IDLE;
                    end else begin
                        wdata_r <= rdata;
                        if (d_home >= d_hole) begin
                            we_r <= 1'b1;
                            hole <= idx;
                        end
                        idx     <= idx + 1'b1;
                        raddr_r <= raddr_r + 1'b1;
                        probes  <= probes + 1'b1;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
