`timescale 1ns/1ps

// =============================================================================
// Price-Level Table Submodule (price_table.sv)
//
// Instantiated TWICE inside layer_1:
//   - u_bid_table (IDX_BITS = 13, IS_ASK = 0) -> 8,192 x 65-bit Bid levels
//   - u_ask_table (IDX_BITS = 12, IS_ASK = 1) -> 4,096 x 65-bit Ask levels
//
// Row layout: { valid(1), price(32), total_qty(32) }
//
// Features:
//   - Zero-DSP XOR-shift hashing
//   - Linear probing + Knuth Algorithm R backward-shift deletion
//   - Full-table scan mode to refill top_k_ladder when uncached levels surface
// =============================================================================
module price_table #(
    parameter int IDX_BITS = 13,  // 13 = 8,192 (Bid), 12 = 4,096 (Ask)
    parameter bit IS_ASK   = 1'b0
) (
    input  logic                clk,
    input  logic                rst_n,

    // High once post-reset hardware M10K clear sweep finishes
    output logic                init_done,

    // Normal price-level add/subtract command (1-cycle cmd_valid pulse)
    input  logic                cmd_valid,
    input  logic                cmd_is_add,
    input  logic [31:0]         cmd_px,
    input  logic [31:0]         cmd_delta,

    output logic                done,
    output logic                found,
    output logic [31:0]         res_qty,
    output logic [IDX_BITS:0]   lvl_cnt,

    // Full-table refill scan interface (drives top_k_ladder during rare refills)
    input  logic                scan_start,
    output logic                scan_item_valid,
    output logic [31:0]         scan_item_px,
    output logic [31:0]         scan_item_qty,
    input  logic                scan_item_ack,
    output logic                scan_done
);

    localparam int DEPTH   = 1 << IDX_BITS;
    localparam int ENTRY_W = 1 + 32 + 32; // {valid, px32, qty32}

    // =========================================================================
    // Zero-DSP Hash Function (tuned per Bid/Ask table width)
    // =========================================================================
    function automatic logic [IDX_BITS-1:0] hash_px(input logic [31:0] px);
        logic [31:0] x;
        begin
            if (!IS_ASK) begin
                x = px ^ (px >> 7) ^ (px >> 13) ^ (px >> 20) ^ {19'd0, px[6:0], 6'd0};
            end else begin
                x = px ^ (px >> 7) ^ (px >> 12) ^ (px >> 19) ^ {20'd0, px[5:0], 6'd0};
            end
            hash_px = x[IDX_BITS-1:0];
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
        r_home_r <= hash_px(ram_q[63:32]);
    end

    // Unpacked read fields
    logic        r_val;
    logic [31:0] r_px;
    logic [31:0] r_qty;
    assign {r_val, r_px, r_qty} = rdata;

    // =========================================================================
    // FSM States & Registers
    // =========================================================================
    typedef enum logic [3:0] {
        S_INIT       = 4'd0,
        S_INIT_FLUSH = 4'd1,
        S_IDLE       = 4'd2,
        S_W1         = 4'd3,
        S_W2         = 4'd4,
        S_PROBE      = 4'd5,
        S_DEL        = 4'd6,
        S_SCAN_W1    = 4'd7,
        S_SCAN_W2    = 4'd8,
        S_SCAN_RUN   = 4'd9,
        S_SCAN_WAIT  = 4'd10
    } state_e;

    state_e              state;
    logic [IDX_BITS-1:0] init_idx;
    logic [IDX_BITS-1:0] idx, hole, probes;

    logic                is_add_r;
    logic [31:0]         px_r;
    logic [31:0]         delta_r;

    assign init_done = (state != S_INIT) && (state != S_INIT_FLUSH);

    // Local combinational helpers (decoupled from 32-bit price equality compare)
    logic [31:0]         add_qty, sub_qty;
    logic [IDX_BITS-1:0] d_home, d_hole;

    assign add_qty = (r_val ? r_qty : 32'd0) + delta_r;
    assign sub_qty = (r_qty > delta_r) ? (r_qty - delta_r) : 32'd0;
    assign d_home  = idx - r_home_r;
    assign d_hole  = idx - hole;

    // =========================================================================
    // Sequential FSM
    // =========================================================================
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state           <= S_INIT;
            init_idx        <= {IDX_BITS{1'b0}};
            we_r            <= 1'b0;
            waddr_r         <= {IDX_BITS{1'b0}};
            raddr_r         <= {IDX_BITS{1'b0}};
            wdata_r         <= {ENTRY_W{1'b0}};
            idx             <= {IDX_BITS{1'b0}};
            hole            <= {IDX_BITS{1'b0}};
            probes          <= {IDX_BITS{1'b0}};
            is_add_r        <= 1'b0;
            px_r            <= 32'd0;
            delta_r         <= 32'd0;
            lvl_cnt         <= {(IDX_BITS+1){1'b0}};
            done            <= 1'b0;
            found           <= 1'b0;
            res_qty         <= 32'd0;
            scan_item_valid <= 1'b0;
            scan_item_px    <= 32'd0;
            scan_item_qty   <= 32'd0;
            scan_done       <= 1'b0;
        end else begin
            we_r            <= 1'b0;
            done            <= 1'b0;
            scan_item_valid <= 1'b0;
            scan_done       <= 1'b0;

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

                // Wait for update command or refill scan request
                S_IDLE: begin
                    if (cmd_valid) begin
                        is_add_r <= cmd_is_add;
                        px_r     <= cmd_px;
                        delta_r  <= cmd_delta;
                        idx      <= hash_px(cmd_px);
                        raddr_r  <= hash_px(cmd_px);
                        probes   <= {IDX_BITS{1'b0}};
                        state    <= S_W1;
                    end else if (scan_start) begin
                        idx     <= {IDX_BITS{1'b0}};
                        raddr_r <= {IDX_BITS{1'b0}};
                        state   <= S_SCAN_W1;
                    end
                end

                // 2-cycle M10K read pipeline prime
                S_W1: begin
                    raddr_r <= raddr_r + 1'b1;
                    state   <= S_W2;
                end

                S_W2: begin
                    raddr_r <= raddr_r + 1'b1;
                    state   <= S_PROBE;
                end

                // Linear-probing price-level update
                S_PROBE: begin
                    res_qty <= is_add_r ? add_qty : sub_qty;
                    waddr_r <= idx;
                    wdata_r <= {1'b1, px_r, is_add_r ? add_qty : sub_qty};

                    if (is_add_r) begin
                        if (!r_val) begin
                            we_r    <= 1'b1;
                            lvl_cnt <= lvl_cnt + 1'b1;
                            found   <= 1'b1;
                            done    <= 1'b1;
                            state   <= S_IDLE;
                        end else if (r_px == px_r) begin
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
                    end else begin
                        if (!r_val) begin
                            found <= 1'b0;
                            done  <= 1'b1;
                            state <= S_IDLE;
                        end else if (r_px == px_r) begin
                            if (r_qty > delta_r) begin
                                we_r  <= 1'b1;
                                found <= 1'b1;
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
                end

                // Knuth Algorithm R backward-shift deletion (tombstone-free)
                S_DEL: begin
                    waddr_r <= hole;
                    if (!r_val || (probes == ({IDX_BITS{1'b1}} - 2'd3))) begin
                        we_r    <= 1'b1;
                        wdata_r <= {ENTRY_W{1'b0}};
                        lvl_cnt <= lvl_cnt - 1'b1;
                        found   <= 1'b1;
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

                // -------------------------------------------------------------
                // Rare Full-Table Scan (streams valid rows to top_k_ladder)
                // -------------------------------------------------------------
                S_SCAN_W1: begin
                    raddr_r <= raddr_r + 1'b1;
                    state   <= S_SCAN_W2;
                end

                S_SCAN_W2: begin
                    raddr_r <= raddr_r + 1'b1;
                    state   <= S_SCAN_RUN;
                end

                S_SCAN_RUN: begin
                    if (r_val) begin
                        scan_item_valid <= 1'b1;
                        scan_item_px    <= r_px;
                        scan_item_qty   <= r_qty;
                        state           <= S_SCAN_WAIT;
                    end else if (idx == {IDX_BITS{1'b1}}) begin
                        scan_done <= 1'b1;
                        state     <= S_IDLE;
                    end else begin
                        idx     <= idx + 1'b1;
                        raddr_r <= raddr_r + 1'b1;
                    end
                end

                S_SCAN_WAIT: begin
                    if (scan_item_ack) begin
                        if (idx == {IDX_BITS{1'b1}}) begin
                            scan_done <= 1'b1;
                            state     <= S_IDLE;
                        end else begin
                            idx     <= idx + 1'b1;
                            raddr_r <= idx + 1'b1;
                            state   <= S_SCAN_W1;
                        end
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
