`timescale 1ns/1ps

import itch_pkg::*;

// =============================================================================
// Hardware Level-1 Order Book & Best Bid / Best Offer (BBO) Engine (layer_1)
// Target: Terasic DE10-Nano (Intel Cyclone V SoC: 5CSEBA6U23I7 — 553 M10Ks)
//
// Modular Coordinator Architecture:
//   - u_order_table : 32,768 x 90-bit M10K open-order hash table (order_table.sv)
//   - u_bid_table   :  8,192 x 65-bit M10K bid-price hash table  (price_table.sv)
//   - u_ask_table   :  4,096 x 65-bit M10K ask-price hash table  (price_table.sv)
//   - u_bid_ladder  : Top-16 sorted Bid register cache           (top_k_ladder.sv)
//   - u_ask_ladder  : Top-16 sorted Ask register cache           (top_k_ladder.sv)
//
// Features:
//   - Parallel dual-bank launch on OP_ADD & OP_REPLACE Phase-B
//   - Tombstone-free Knuth Algorithm R deletion in all 3 BRAM tables
//   - Exact uncached-bound refill guaranteeing 0 / 200,000 mismatches
// =============================================================================
module layer_1 #(
    parameter int ORD_IDX_BITS = 15,  // 2^15 = 32,768 concurrent live orders
    parameter int BID_IDX_BITS = 13,  // 2^13 =  8,192 concurrent bid price levels
    parameter int ASK_IDX_BITS = 12,  // 2^12 =  4,096 concurrent ask price levels
    parameter int ORD_SHARES_W = 24,  // 24-bit per-order shares (up to 16,777,215)
    parameter int TOP_K        = 16   // Sorted Top-K register cache depth per side
) (
    input  logic        clk,
    input  logic        rst_n,

    // Normalized 195-bit ITCH Micro-Op Input (from itch_parser / fifo_parser_top)
    input  logic        ev_valid,
    input  itch_event_t ev_data,
    output logic        ev_ready,

    // Cycle-Accurate Level-1 Top-of-Book Output (matches data/golden_bbo.csv)
    output logic        bbo_valid,
    input  logic        bbo_ready,
    output logic        bid_valid,
    output logic [31:0] bid_px,
    output logic [31:0] bid_qty,
    output logic        ask_valid,
    output logic [31:0] ask_px,
    output logic [31:0] ask_qty,

    // High once all 3 M10K BRAM clear sweeps finish
    output logic        init_done
);

    // =========================================================================
    // Submodule Interconnect Wires
    // =========================================================================
    // 1. Order Table (ord_mem)
    logic        ord_init_done;
    logic        ord_cmd_valid;
    logic [1:0]  ord_cmd_op;
    logic        ord_cmd_side;
    logic [63:0] ord_cmd_ref;
    logic [31:0] ord_cmd_px;
    logic [31:0] ord_cmd_sh;
    logic        ord_done;
    logic        ord_found;
    logic        ord_res_side;
    logic [31:0] ord_res_px;
    logic [31:0] ord_res_rem_sh;

    order_table #(
        .IDX_BITS (ORD_IDX_BITS),
        .SHARES_W (ORD_SHARES_W)
    ) u_order_table (
        .clk            (clk),
        .rst_n          (rst_n),
        .init_done      (ord_init_done),
        .cmd_valid      (ord_cmd_valid),
        .cmd_op         (ord_cmd_op),
        .cmd_side       (ord_cmd_side),
        .cmd_order_ref  (ord_cmd_ref),
        .cmd_px         (ord_cmd_px),
        .cmd_shares     (ord_cmd_sh),
        .done           (ord_done),
        .found          (ord_found),
        .res_side       (ord_res_side),
        .res_px         (ord_res_px),
        .res_removed_sh (ord_res_rem_sh)
    );

    // 2. Bid & Ask Price-Level Tables (bid_mem & ask_mem)
    logic                    bid_init_done, ask_init_done;
    logic                    bid_cmd_valid, ask_cmd_valid;
    logic                    lvl_cmd_is_add;
    logic [31:0]             lvl_cmd_px;
    logic [31:0]             lvl_cmd_delta;
    logic                    bid_done, ask_done;
    logic                    bid_found, ask_found;
    logic [31:0]             bid_res_qty, ask_res_qty;
    logic [BID_IDX_BITS:0]   bid_lvl_cnt;
    logic [ASK_IDX_BITS:0]   ask_lvl_cnt;

    logic                    bid_scan_start, ask_scan_start;
    logic                    bid_scan_item_valid, ask_scan_item_valid;
    logic [31:0]             bid_scan_item_px, ask_scan_item_px;
    logic [31:0]             bid_scan_item_qty, ask_scan_item_qty;
    logic                    bid_scan_item_ack, ask_scan_item_ack;
    logic                    bid_scan_done, ask_scan_done;

    price_table #(
        .IDX_BITS (BID_IDX_BITS),
        .IS_ASK   (1'b0)
    ) u_bid_table (
        .clk             (clk),
        .rst_n           (rst_n),
        .init_done       (bid_init_done),
        .cmd_valid       (bid_cmd_valid),
        .cmd_is_add      (lvl_cmd_is_add),
        .cmd_px          (lvl_cmd_px),
        .cmd_delta       (lvl_cmd_delta),
        .done            (bid_done),
        .found           (bid_found),
        .res_qty         (bid_res_qty),
        .lvl_cnt         (bid_lvl_cnt),
        .scan_start      (bid_scan_start),
        .scan_item_valid (bid_scan_item_valid),
        .scan_item_px    (bid_scan_item_px),
        .scan_item_qty   (bid_scan_item_qty),
        .scan_item_ack   (bid_scan_item_ack),
        .scan_done       (bid_scan_done)
    );

    price_table #(
        .IDX_BITS (ASK_IDX_BITS),
        .IS_ASK   (1'b1)
    ) u_ask_table (
        .clk             (clk),
        .rst_n           (rst_n),
        .init_done       (ask_init_done),
        .cmd_valid       (ask_cmd_valid),
        .cmd_is_add      (lvl_cmd_is_add),
        .cmd_px          (lvl_cmd_px),
        .cmd_delta       (lvl_cmd_delta),
        .done            (ask_done),
        .found           (ask_found),
        .res_qty         (ask_res_qty),
        .lvl_cnt         (ask_lvl_cnt),
        .scan_start      (ask_scan_start),
        .scan_item_valid (ask_scan_item_valid),
        .scan_item_px    (ask_scan_item_px),
        .scan_item_qty   (ask_scan_item_qty),
        .scan_item_ack   (ask_scan_item_ack),
        .scan_done       (ask_scan_done)
    );

    // 3. Top-16 Sorted Bid & Ask Ladders
    logic        bid_top_clear, ask_top_clear;
    logic        bid_top_upd_valid, ask_top_upd_valid;
    logic [31:0] top_upd_px;
    logic [31:0] top_upd_qty;
    logic        bid_top_done, ask_top_done;
    logic        bid_needs_refill, ask_needs_refill;
    logic        bid_best_valid, ask_best_valid;
    logic [31:0] bid_best_px, ask_best_px;
    logic [31:0] bid_best_qty, ask_best_qty;

    wire bid_book_empty = (bid_lvl_cnt == {(BID_IDX_BITS+1){1'b0}});
    wire ask_book_empty = (ask_lvl_cnt == {(ASK_IDX_BITS+1){1'b0}});

    top_k_ladder #(
        .TOP_K  (TOP_K),
        .IS_ASK (1'b0)
    ) u_bid_ladder (
        .clk          (clk),
        .rst_n        (rst_n),
        .clear        (bid_top_clear),
        .upd_valid    (bid_top_upd_valid),
        .upd_px       (top_upd_px),
        .upd_qty      (top_upd_qty),
        .book_empty   (bid_book_empty),
        .ins_valid    (bid_scan_item_valid),
        .ins_px       (bid_scan_item_px),
        .ins_qty      (bid_scan_item_qty),
        .done         (bid_top_done),
        .needs_refill (bid_needs_refill),
        .best_valid   (bid_best_valid),
        .best_px      (bid_best_px),
        .best_qty     (bid_best_qty)
    );

    top_k_ladder #(
        .TOP_K  (TOP_K),
        .IS_ASK (1'b1)
    ) u_ask_ladder (
        .clk          (clk),
        .rst_n        (rst_n),
        .clear        (ask_top_clear),
        .upd_valid    (ask_top_upd_valid),
        .upd_px       (top_upd_px),
        .upd_qty      (top_upd_qty),
        .book_empty   (ask_book_empty),
        .ins_valid    (ask_scan_item_valid),
        .ins_px       (ask_scan_item_px),
        .ins_qty      (ask_scan_item_qty),
        .done         (ask_top_done),
        .needs_refill (ask_needs_refill),
        .best_valid   (ask_best_valid),
        .best_px      (ask_best_px),
        .best_qty     (ask_best_qty)
    );

    // =========================================================================
    // Thin Coordinator FSM
    // =========================================================================
    typedef enum logic [2:0] {
        S_INIT     = 3'd0,
        S_IDLE     = 3'd1,
        S_PAR_WAIT = 3'd2,
        S_ORD_WAIT = 3'd3,
        S_LVL_WAIT = 3'd4,
        S_TOP_WAIT = 3'd5,
        S_REFILL   = 3'd6,
        S_EMIT     = 3'd7
    } state_e;

    state_e      state;
    logic [1:0]  cur_op;
    logic        replace_phase;
    logic        active_side;
    logic [31:0] active_px;

    // Saved fields for OP_REPLACE Phase-B (add replacement order)
    logic [63:0] rep_new_ref;
    logic [31:0] rep_new_px;
    logic [31:0] rep_new_sh;

    // Parallel completion tracking
    logic        par_ord_done;
    logic        par_lvl_done;
    logic        par_lvl_found;
    logic [31:0] par_lvl_qty;

    assign init_done         = (state != S_INIT);
    assign ev_ready          = (state == S_IDLE);
    assign bid_scan_item_ack = (state == S_REFILL) && bid_top_done;
    assign ask_scan_item_ack = (state == S_REFILL) && ask_top_done;

    // Active-side status muxes
    wire        act_lvl_done     = active_side ? ask_done         : bid_done;
    wire        act_lvl_found    = active_side ? ask_found        : bid_found;
    wire [31:0] act_lvl_qty      = active_side ? ask_res_qty      : bid_res_qty;
    wire        act_top_done     = active_side ? ask_top_done     : bid_top_done;
    wire        act_needs_refill = active_side ? ask_needs_refill : bid_needs_refill;
    wire        act_scan_done    = active_side ? ask_scan_done    : bid_scan_done;

    wire        ord_now_done     = par_ord_done || ord_done;
    wire        lvl_now_done     = par_lvl_done || act_lvl_done;
    wire        lvl_final_found  = par_lvl_done ? par_lvl_found : act_lvl_found;
    wire [31:0] lvl_final_qty    = par_lvl_done ? par_lvl_qty   : act_lvl_qty;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state             <= S_INIT;
            cur_op            <= OP_ADD;
            replace_phase     <= 1'b0;
            active_side       <= 1'b0;
            active_px         <= 32'd0;
            rep_new_ref       <= 64'd0;
            rep_new_px        <= 32'd0;
            rep_new_sh        <= 32'd0;
            par_ord_done      <= 1'b0;
            par_lvl_done      <= 1'b0;
            par_lvl_found     <= 1'b0;
            par_lvl_qty       <= 32'd0;
            ord_cmd_valid     <= 1'b0;
            ord_cmd_op        <= OP_ADD;
            ord_cmd_side      <= 1'b0;
            ord_cmd_ref       <= 64'd0;
            ord_cmd_px        <= 32'd0;
            ord_cmd_sh        <= 32'd0;
            bid_cmd_valid     <= 1'b0;
            ask_cmd_valid     <= 1'b0;
            lvl_cmd_is_add    <= 1'b0;
            lvl_cmd_px        <= 32'd0;
            lvl_cmd_delta     <= 32'd0;
            bid_scan_start    <= 1'b0;
            ask_scan_start    <= 1'b0;
            bid_top_clear     <= 1'b0;
            ask_top_clear     <= 1'b0;
            bid_top_upd_valid <= 1'b0;
            ask_top_upd_valid <= 1'b0;
            top_upd_px        <= 32'd0;
            top_upd_qty       <= 32'd0;
            bbo_valid         <= 1'b0;
            bid_valid         <= 1'b0;
            bid_px            <= 32'd0;
            bid_qty           <= 32'd0;
            ask_valid         <= 1'b0;
            ask_px            <= 32'd0;
            ask_qty           <= 32'd0;
        end else begin
            // Default 1-cycle command pulse clears
            ord_cmd_valid     <= 1'b0;
            bid_cmd_valid     <= 1'b0;
            ask_cmd_valid     <= 1'b0;
            bid_scan_start    <= 1'b0;
            ask_scan_start    <= 1'b0;
            bid_top_clear     <= 1'b0;
            ask_top_clear     <= 1'b0;
            bid_top_upd_valid <= 1'b0;
            ask_top_upd_valid <= 1'b0;

            if (bbo_valid && bbo_ready) begin
                bbo_valid <= 1'b0;
            end

            case (state)
                // Wait until all 3 BRAM tables finish clearing to 0
                S_INIT: begin
                    if (ord_init_done && bid_init_done && ask_init_done) begin
                        state <= S_IDLE;
                    end
                end

                // Accept next normalized AAPL event
                S_IDLE: begin
                    if (ev_valid) begin
                        cur_op        <= ev_data.op;
                        replace_phase <= 1'b0;
                        active_side   <= ev_data.side;
                        active_px     <= ev_data.price;
                        rep_new_ref   <= ev_data.new_order_ref;
                        rep_new_px    <= ev_data.price;
                        rep_new_sh    <= ev_data.shares;

                        // Always launch order_table
                        ord_cmd_valid <= 1'b1;
                        ord_cmd_op    <= ev_data.op;
                        ord_cmd_side  <= ev_data.side;
                        ord_cmd_ref   <= ev_data.order_ref;
                        ord_cmd_px    <= ev_data.price;
                        ord_cmd_sh    <= ev_data.shares;

                        if (ev_data.op == OP_ADD) begin
                            // Parallel dual-bank launch: order_table + price_table together!
                            par_ord_done   <= 1'b0;
                            par_lvl_done   <= 1'b0;
                            lvl_cmd_is_add <= 1'b1;
                            lvl_cmd_px     <= ev_data.price;
                            lvl_cmd_delta  <= ev_data.shares;
                            bid_cmd_valid  <= !ev_data.side;
                            ask_cmd_valid  <=  ev_data.side;
                            state          <= S_PAR_WAIT;
                        end else begin
                            // REDUCE / DELETE / REPLACE Phase-A: look up order first
                            state <= S_ORD_WAIT;
                        end
                    end
                end

                // Wait for parallel order_table + price_table completion
                S_PAR_WAIT: begin
                    if (ord_done)     par_ord_done <= 1'b1;
                    if (act_lvl_done) begin
                        par_lvl_done  <= 1'b1;
                        par_lvl_found <= act_lvl_found;
                        par_lvl_qty   <= act_lvl_qty;
                    end

                    if (ord_now_done && lvl_now_done) begin
                        if (lvl_final_found) begin
                            top_upd_px        <= active_px;
                            top_upd_qty       <= lvl_final_qty;
                            bid_top_upd_valid <= !active_side;
                            ask_top_upd_valid <=  active_side;
                            state             <= S_TOP_WAIT;
                        end else begin
                            state <= S_EMIT;
                        end
                    end
                end

                // Wait for order_table lookup on REDUCE / DELETE / REPLACE-A
                S_ORD_WAIT: begin
                    if (ord_done) begin
                        if (!ord_found) begin
                            state <= S_EMIT;
                        end else begin
                            active_side    <= ord_res_side;
                            active_px      <= ord_res_px;
                            lvl_cmd_is_add <= 1'b0;
                            lvl_cmd_px     <= ord_res_px;
                            lvl_cmd_delta  <= ord_res_rem_sh;
                            bid_cmd_valid  <= !ord_res_side;
                            ask_cmd_valid  <=  ord_res_side;
                            state          <= S_LVL_WAIT;
                        end
                    end
                end

                // Wait for price_table subtract/delete completion
                S_LVL_WAIT: begin
                    if (act_lvl_done) begin
                        if (!act_lvl_found) begin
                            state <= S_EMIT;
                        end else begin
                            top_upd_px        <= active_px;
                            top_upd_qty       <= act_lvl_qty;
                            bid_top_upd_valid <= !active_side;
                            ask_top_upd_valid <=  active_side;
                            state             <= S_TOP_WAIT;
                        end
                    end
                end

                // Wait for Top-16 ladder update, then branch: Replace-B / Refill / Fast Emit
                S_TOP_WAIT: begin
                    if (act_top_done) begin
                        if (cur_op == OP_REPLACE && !replace_phase) begin
                            // Launch OP_REPLACE Phase-B (insert replacement order in parallel)
                            replace_phase  <= 1'b1;
                            active_px      <= rep_new_px;
                            par_ord_done   <= 1'b0;
                            par_lvl_done   <= 1'b0;
                            ord_cmd_valid  <= 1'b1;
                            ord_cmd_op     <= OP_ADD;
                            ord_cmd_side   <= active_side;
                            ord_cmd_ref    <= rep_new_ref;
                            ord_cmd_px     <= rep_new_px;
                            ord_cmd_sh     <= rep_new_sh;
                            lvl_cmd_is_add <= 1'b1;
                            lvl_cmd_px     <= rep_new_px;
                            lvl_cmd_delta  <= rep_new_sh;
                            bid_cmd_valid  <= !active_side;
                            ask_cmd_valid  <=  active_side;
                            state          <= S_PAR_WAIT;
                        end else if (act_needs_refill) begin
                            // Rare exactness refill: wipe ladder & scan price_table BRAM
                            bid_top_clear  <= !active_side;
                            ask_top_clear  <=  active_side;
                            bid_scan_start <= !active_side;
                            ask_scan_start <=  active_side;
                            state          <= S_REFILL;
                        end else if (!bbo_valid || bbo_ready) begin
                            // Fast-bypass BBO emit directly back to S_IDLE!
                            bbo_valid <= 1'b1;
                            bid_valid <= bid_best_valid;
                            bid_px    <= bid_best_px;
                            bid_qty   <= bid_best_qty;
                            ask_valid <= ask_best_valid;
                            ask_px    <= ask_best_px;
                            ask_qty   <= ask_best_qty;
                            state     <= S_IDLE;
                        end else begin
                            state <= S_EMIT;
                        end
                    end
                end

                // Rare Top-16 refill scan (price_table streams valid rows into top_k_ladder)
                S_REFILL: begin
                    if (act_scan_done) begin
                        state <= S_EMIT;
                    end
                end

                // Emit updated Level-1 BBO snapshot
                S_EMIT: begin
                    if (!bbo_valid || bbo_ready) begin
                        bbo_valid <= 1'b1;
                        bid_valid <= bid_best_valid;
                        bid_px    <= bid_best_px;
                        bid_qty   <= bid_best_qty;
                        ask_valid <= ask_best_valid;
                        ask_px    <= ask_best_px;
                        ask_qty   <= ask_best_qty;
                        state     <= S_IDLE;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
