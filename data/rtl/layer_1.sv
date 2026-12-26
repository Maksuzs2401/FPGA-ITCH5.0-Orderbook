`timescale 1ns/1ps

import itch_pkg::*;

// =============================================================================
// Hardware Level-1 Order Book & Best Bid / Best Offer (BBO) Engine (layer_1)
// Target: Terasic DE10-Nano (Intel Cyclone V SoC: 5CSEBA6U23I7 — 553 M10Ks)
//
// High-Fmax (>100 MHz) Pipelined Micro-Architecture:
//   1. Registered M10K Input & Output Boundaries:
//      - Dedicated write-command registers (*_we_r, *_waddr_r, *_wdata_r) and
//        read-address registers (*_raddr_r) with 0 combinational LUTs on RAM pins.
//      - Two-stage read capture (*_ram_q packed into M10K hard output register +
//        *_rdata fabric pipeline register) isolating cross-die M10K routing from
//        FSM arithmetic and comparators.
//   2. Three-Stage Pipelined Top-16 Ladder Update:
//      - PREP  : 16 parallel 32-bit comparators -> 1-bit flag registers
//      - APPLY : 1-bit boolean muxing -> Top-16 price/qty registers (0 32b cmps)
//      - CHECK : Registered BBO vs uncached bound check -> next state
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

    // High once post-reset hardware M10K clear sweep finishes
    output logic        init_done
);

    localparam int         ORD_DEPTH   = 1 << ORD_IDX_BITS;
    localparam int         BID_DEPTH   = 1 << BID_IDX_BITS;
    localparam int         ASK_DEPTH   = 1 << ASK_IDX_BITS;
    localparam int         ORD_ENTRY_W = 2 + 32 + 32 + ORD_SHARES_W; // {valid, side, tag32, px32, sh24}
    localparam int         LVL_ENTRY_W = 1 + 32 + 32;                // {valid, px32, qty32}
    localparam logic [5:0] TOP_K_CNT   = TOP_K;

    localparam int INIT_BITS = (ORD_IDX_BITS >= BID_IDX_BITS && ORD_IDX_BITS >= ASK_IDX_BITS) ? ORD_IDX_BITS :
                               (BID_IDX_BITS >= ASK_IDX_BITS) ? BID_IDX_BITS : ASK_IDX_BITS;

    // =========================================================================
    // Zero-DSP Combinational Hash Functions (2 LUT levels)
    // =========================================================================
    function automatic logic [31:0] fold_order_ref(input logic [63:0] ref64);
        fold_order_ref = ref64[31:0] ^ ref64[63:32];
    endfunction

    function automatic logic [ORD_IDX_BITS-1:0] hash_ord(input logic [31:0] tag);
        logic [31:0] x, y;
        begin
            x = tag ^ (tag >> 15) ^ (tag >> 7) ^ {17'd0, tag[12:0], 2'b00};
            y = x ^ (x >> 11);
            hash_ord = y[ORD_IDX_BITS-1:0];
        end
    endfunction

    function automatic logic [BID_IDX_BITS-1:0] hash_bid(input logic [31:0] px);
        logic [31:0] x;
        begin
            x = px ^ (px >> 7) ^ (px >> 13) ^ (px >> 20) ^ {19'd0, px[6:0], 6'd0};
            hash_bid = x[BID_IDX_BITS-1:0];
        end
    endfunction

    function automatic logic [ASK_IDX_BITS-1:0] hash_ask(input logic [31:0] px);
        logic [31:0] x;
        begin
            x = px ^ (px >> 7) ^ (px >> 12) ^ (px >> 19) ^ {20'd0, px[5:0], 6'd0};
            hash_ask = x[ASK_IDX_BITS-1:0];
        end
    endfunction

    function automatic logic [ORD_SHARES_W-1:0] clamp_shares(input logic [31:0] sh32);
        if (ORD_SHARES_W >= 32) begin
            clamp_shares = sh32[ORD_SHARES_W-1:0];
        end else if (|sh32[31:ORD_SHARES_W]) begin
            clamp_shares = {ORD_SHARES_W{1'b1}};
        end else begin
            clamp_shares = sh32[ORD_SHARES_W-1:0];
        end
    endfunction

    // =========================================================================
    // Cyclone V M10K Simple Dual-Port RAMs with Registered Inputs & Outputs
    //   - *_ram_q packs into M10K hard PORT_B_DATA_OUT_REG
    //   - *_rdata sits in fabric FFs next to FSM logic (breaks cross-die paths)
    // =========================================================================
    (* ramstyle = "M10K, no_rw_check" *) logic [ORD_ENTRY_W-1:0] ord_mem [0:ORD_DEPTH-1];
    (* ramstyle = "M10K, no_rw_check" *) logic [LVL_ENTRY_W-1:0] bid_mem [0:BID_DEPTH-1];
    (* ramstyle = "M10K, no_rw_check" *) logic [LVL_ENTRY_W-1:0] ask_mem [0:ASK_DEPTH-1];

    logic                    ord_we_r;
    logic [ORD_IDX_BITS-1:0] ord_waddr_r, ord_raddr_r;
    logic [ORD_ENTRY_W-1:0]  ord_wdata_r, ord_ram_q, ord_rdata;

    logic                    bid_we_r;
    logic [BID_IDX_BITS-1:0] bid_waddr_r, bid_raddr_r;
    logic [LVL_ENTRY_W-1:0]  bid_wdata_r, bid_ram_q, bid_rdata;

    logic                    ask_we_r;
    logic [ASK_IDX_BITS-1:0] ask_waddr_r, ask_raddr_r;
    logic [LVL_ENTRY_W-1:0]  ask_wdata_r, ask_ram_q, ask_rdata;

    // Pre-computed Knuth-R home-bucket pipeline registers (computed 1 cycle early from *_ram_q!)
    logic [ORD_IDX_BITS-1:0] ord_r_home_r;
    logic [BID_IDX_BITS-1:0] bid_r_home_r;
    logic [ASK_IDX_BITS-1:0] ask_r_home_r;

    always_ff @(posedge clk) begin
        if (ord_we_r) ord_mem[ord_waddr_r] <= ord_wdata_r;
        ord_ram_q <= ord_mem[ord_raddr_r];
    end
    always_ff @(posedge clk) begin
        ord_rdata    <= ord_ram_q;
        ord_r_home_r <= hash_ord(ord_ram_q[ORD_SHARES_W + 32 +: 32]);
    end

    always_ff @(posedge clk) begin
        if (bid_we_r) bid_mem[bid_waddr_r] <= bid_wdata_r;
        bid_ram_q <= bid_mem[bid_raddr_r];
    end
    always_ff @(posedge clk) begin
        bid_rdata    <= bid_ram_q;
        bid_r_home_r <= hash_bid(bid_ram_q[63:32]);
    end

    always_ff @(posedge clk) begin
        if (ask_we_r) ask_mem[ask_waddr_r] <= ask_wdata_r;
        ask_ram_q <= ask_mem[ask_raddr_r];
    end
    always_ff @(posedge clk) begin
        ask_rdata    <= ask_ram_q;
        ask_r_home_r <= hash_ask(ask_ram_q[63:32]);
    end

    // Unpacked fabric pipeline read fields
    logic                    ord_r_val;
    logic                    ord_r_side;
    logic [31:0]             ord_r_tag;
    logic [31:0]             ord_r_px;
    logic [ORD_SHARES_W-1:0] ord_r_sh;
    assign {ord_r_val, ord_r_side, ord_r_tag, ord_r_px, ord_r_sh} = ord_rdata;

    logic        bid_r_val, ask_r_val;
    logic [31:0] bid_r_px,  ask_r_px;
    logic [31:0] bid_r_qty, ask_r_qty;
    assign {bid_r_val, bid_r_px, bid_r_qty} = bid_rdata;
    assign {ask_r_val, ask_r_px, ask_r_qty} = ask_rdata;

    // =========================================================================
    // Pipelined FSM States
    // =========================================================================
    typedef enum logic [4:0] {
        S_INIT          = 5'd0,
        S_INIT_FLUSH    = 5'd1,
        S_IDLE          = 5'd2,
        S_ORD_W1        = 5'd3,
        S_ORD_W2        = 5'd4,
        S_ORD_PROBE     = 5'd5,
        S_ORD_DEL       = 5'd6,
        S_LVL_W1        = 5'd7,
        S_LVL_W2        = 5'd8,
        S_LVL_PROBE     = 5'd9,
        S_LVL_DEL       = 5'd10,
        S_TOP_PREP      = 5'd11,
        S_TOP_APPLY     = 5'd12,
        S_TOP_CHECK     = 5'd13,
        S_REFILL_CLEAR  = 5'd14,
        S_REFILL_W1     = 5'd15,
        S_REFILL_W2     = 5'd16,
        S_REFILL_SCAN   = 5'd17,
        S_REFILL_APPLY  = 5'd18,
        S_EMIT          = 5'd19,
        S_PAR_W1        = 5'd20,
        S_PAR_W2        = 5'd21,
        S_PAR_PROBE     = 5'd22
    } state_e;

    state_e                  state;
    logic [INIT_BITS-1:0]    init_idx;

    // Transaction registers
    logic [1:0]              cur_op;
    logic                    replace_phase;
    logic                    par_ord_done;
    logic                    par_lvl_done;
    logic                    req_side;
    logic [31:0]             req_tag;
    logic [31:0]             req_px;
    logic [ORD_SHARES_W-1:0] req_sh;

    logic [31:0]             rep_new_tag;
    logic [31:0]             rep_new_px;
    logic [ORD_SHARES_W-1:0] rep_new_sh;

    // Table traversal indices
    logic [ORD_IDX_BITS-1:0] ord_idx, ord_hole, ord_probes;
    logic [BID_IDX_BITS-1:0] bid_idx, bid_hole, bid_probes;
    logic [ASK_IDX_BITS-1:0] ask_idx, ask_hole, ask_probes;

    // Active price-level mutation registers
    logic                    lvl_side;
    logic                    lvl_is_add;
    logic [31:0]             lvl_px;
    logic [31:0]             lvl_delta;
    logic [31:0]             upd_lvl_qty;

    logic [BID_IDX_BITS:0]   bid_lvl_cnt;
    logic [ASK_IDX_BITS:0]   ask_lvl_cnt;

    // Top-K sorted register ladders
    logic [31:0]             bid_top_px       [0:TOP_K-1];
    logic [31:0]             bid_top_qty      [0:TOP_K-1];
    logic [5:0]              bid_top_cnt;
    logic [31:0]             max_uncached_bid;

    logic [31:0]             ask_top_px       [0:TOP_K-1];
    logic [31:0]             ask_top_qty      [0:TOP_K-1];
    logic [5:0]              ask_top_cnt;
    logic [31:0]             min_uncached_ask;

    // Stage-1 -> Stage-2 Top-K pipeline registers (breaks 32b cmp -> mux cascade)
    logic [TOP_K-1:0]        top_valid_r;
    logic [TOP_K-1:0]        top_eq_r;
    logic [TOP_K-1:0]        top_better_r;
    logic                    top_any_hit_r;
    logic                    top_qual_r;
    logic                    top_qty_nz_r;
    logic [31:0]             top_px_r;
    logic [31:0]             top_qty_r;

    assign init_done = (state != S_INIT) && (state != S_INIT_FLUSH);
    assign ev_ready  = (state == S_IDLE);

    // =========================================================================
    // Short Local Combinational Helpers (all driven from fabric FFs!)
    // =========================================================================
    logic                    is_partial_reduce;
    logic [ORD_SHARES_W-1:0] partial_rem_sh;
    logic [ORD_SHARES_W-1:0] removed_ord_sh;

    assign is_partial_reduce = (cur_op == OP_REDUCE) && (ord_r_sh > req_sh);
    assign partial_rem_sh    = ord_r_sh - req_sh;
    assign removed_ord_sh    = is_partial_reduce ? req_sh : ord_r_sh;

    logic [ORD_IDX_BITS-1:0] ord_d_home, ord_d_hole;
    logic [BID_IDX_BITS-1:0] bid_d_home, bid_d_hole;
    logic [ASK_IDX_BITS-1:0] ask_d_home, ask_d_hole;

    assign ord_d_home = ord_idx - ord_r_home_r;
    assign ord_d_hole = ord_idx - ord_hole;

    assign bid_d_home = bid_idx - bid_r_home_r;
    assign bid_d_hole = bid_idx - bid_hole;

    assign ask_d_home = ask_idx - ask_r_home_r;
    assign ask_d_hole = ask_idx - ask_hole;

    // Pre-computed level quantities (independent of 32-bit price-equality compares!)
    logic [31:0] bid_add_qty, ask_add_qty, bid_sub_qty, ask_sub_qty;
    assign bid_add_qty = (bid_r_val ? bid_r_qty : 32'd0) + lvl_delta;
    assign ask_add_qty = (ask_r_val ? ask_r_qty : 32'd0) + lvl_delta;
    assign bid_sub_qty = (bid_r_qty > lvl_delta) ? (bid_r_qty - lvl_delta) : 32'd0;
    assign ask_sub_qty = (ask_r_qty > lvl_delta) ? (ask_r_qty - lvl_delta) : 32'd0;

    // Parallel OP_ADD / OP_REPLACE-Phase-B completion flags
    logic par_ord_hit, par_lvl_hit;
    assign par_ord_hit = par_ord_done || !ord_r_val || (ord_r_tag == req_tag) ||
                         (ord_probes == {ORD_IDX_BITS{1'b1}});
    assign par_lvl_hit = par_lvl_done ||
                         (!lvl_side ? (!bid_r_val || (bid_r_px == lvl_px) || (bid_probes == {BID_IDX_BITS{1'b1}}))
                                    : (!ask_r_val || (ask_r_px == lvl_px) || (ask_probes == {ASK_IDX_BITS{1'b1}})));

    // Local 1-LUT per-slot shift flag (replaces 16-stage serial ripple-OR chain!)
    // Because Top-K ladders are strictly sorted, slot k is >= hit_idx iff (eq[k] | better[k]).
    logic [TOP_K-1:0] top_hit_ge;
    assign top_hit_ge = top_eq_r | top_better_r;

    // Combinational hit detect in S_TOP_PREP -> registered into 1-bit top_any_hit_r
    logic prep_any_hit;
    always_comb begin : prep_hit_comb
        integer k;
        prep_any_hit = 1'b0;
        for (k = 0; k < TOP_K; k = k + 1) begin
            if (!lvl_side) begin
                if ((k < bid_top_cnt) && (bid_top_px[k] == lvl_px)) prep_any_hit = 1'b1;
            end else begin
                if ((k < ask_top_cnt) && (ask_top_px[k] == lvl_px)) prep_any_hit = 1'b1;
            end
        end
    end

    // =========================================================================
    // Main Sequential Pipelined FSM
    // =========================================================================
    always_ff @(posedge clk or negedge rst_n) begin : main_fsm
        integer k;
        if (!rst_n) begin
            state            <= S_INIT;
            init_idx         <= {INIT_BITS{1'b0}};
            ord_we_r         <= 1'b0;
            ord_waddr_r      <= {ORD_IDX_BITS{1'b0}};
            ord_raddr_r      <= {ORD_IDX_BITS{1'b0}};
            ord_wdata_r      <= {ORD_ENTRY_W{1'b0}};
            bid_we_r         <= 1'b0;
            bid_waddr_r      <= {BID_IDX_BITS{1'b0}};
            bid_raddr_r      <= {BID_IDX_BITS{1'b0}};
            bid_wdata_r      <= {LVL_ENTRY_W{1'b0}};
            ask_we_r         <= 1'b0;
            ask_waddr_r      <= {ASK_IDX_BITS{1'b0}};
            ask_raddr_r      <= {ASK_IDX_BITS{1'b0}};
            ask_wdata_r      <= {LVL_ENTRY_W{1'b0}};
            cur_op           <= OP_ADD;
            replace_phase    <= 1'b0;
            par_ord_done     <= 1'b0;
            par_lvl_done     <= 1'b0;
            req_side         <= 1'b0;
            req_tag          <= 32'd0;
            req_px           <= 32'd0;
            req_sh           <= {ORD_SHARES_W{1'b0}};
            rep_new_tag      <= 32'd0;
            rep_new_px       <= 32'd0;
            rep_new_sh       <= {ORD_SHARES_W{1'b0}};
            ord_idx          <= {ORD_IDX_BITS{1'b0}};
            ord_hole         <= {ORD_IDX_BITS{1'b0}};
            ord_probes       <= {ORD_IDX_BITS{1'b0}};
            bid_idx          <= {BID_IDX_BITS{1'b0}};
            bid_hole         <= {BID_IDX_BITS{1'b0}};
            bid_probes       <= {BID_IDX_BITS{1'b0}};
            ask_idx          <= {ASK_IDX_BITS{1'b0}};
            ask_hole         <= {ASK_IDX_BITS{1'b0}};
            ask_probes       <= {ASK_IDX_BITS{1'b0}};
            lvl_side         <= 1'b0;
            lvl_is_add       <= 1'b0;
            lvl_px           <= 32'd0;
            lvl_delta        <= 32'd0;
            upd_lvl_qty      <= 32'd0;
            bid_lvl_cnt      <= {(BID_IDX_BITS+1){1'b0}};
            ask_lvl_cnt      <= {(ASK_IDX_BITS+1){1'b0}};
            bid_top_cnt      <= 6'd0;
            max_uncached_bid <= 32'd0;
            ask_top_cnt      <= 6'd0;
            min_uncached_ask <= 32'hFFFF_FFFF;
            for (k = 0; k < TOP_K; k = k + 1) begin
                bid_top_px[k]  <= 32'd0;
                bid_top_qty[k] <= 32'd0;
                ask_top_px[k]  <= 32'd0;
                ask_top_qty[k] <= 32'd0;
            end
            top_valid_r      <= {TOP_K{1'b0}};
            top_eq_r         <= {TOP_K{1'b0}};
            top_better_r     <= {TOP_K{1'b0}};
            top_any_hit_r    <= 1'b0;
            top_qual_r       <= 1'b0;
            top_qty_nz_r     <= 1'b0;
            top_px_r         <= 32'd0;
            top_qty_r        <= 32'd0;
            bbo_valid        <= 1'b0;
            bid_valid        <= 1'b0;
            bid_px           <= 32'd0;
            bid_qty          <= 32'd0;
            ask_valid        <= 1'b0;
            ask_px           <= 32'd0;
            ask_qty          <= 32'd0;
        end else begin
            // Default single-cycle pulse clears for registered RAM write enables
            ord_we_r <= 1'b0;
            bid_we_r <= 1'b0;
            ask_we_r <= 1'b0;

            if (bbo_valid && bbo_ready) begin
                bbo_valid <= 1'b0;
            end

            case (state)
                // -------------------------------------------------------------
                // Hardware M10K Clear Sweep (registered write commands)
                // -------------------------------------------------------------
                S_INIT: begin
                    if ({1'b0, init_idx} < ORD_DEPTH) begin
                        ord_we_r    <= 1'b1;
                        ord_waddr_r <= init_idx[ORD_IDX_BITS-1:0];
                        ord_wdata_r <= {ORD_ENTRY_W{1'b0}};
                    end
                    if ({1'b0, init_idx} < BID_DEPTH) begin
                        bid_we_r    <= 1'b1;
                        bid_waddr_r <= init_idx[BID_IDX_BITS-1:0];
                        bid_wdata_r <= {LVL_ENTRY_W{1'b0}};
                    end
                    if ({1'b0, init_idx} < ASK_DEPTH) begin
                        ask_we_r    <= 1'b1;
                        ask_waddr_r <= init_idx[ASK_IDX_BITS-1:0];
                        ask_wdata_r <= {LVL_ENTRY_W{1'b0}};
                    end

                    if (init_idx == {INIT_BITS{1'b1}}) begin
                        state <= S_INIT_FLUSH;
                    end else begin
                        init_idx <= init_idx + 1'b1;
                    end
                end

                S_INIT_FLUSH: begin
                    // Wait 1 cycle for final registered M10K clear write to commit
                    state <= S_IDLE;
                end

                // -------------------------------------------------------------
                // Accept Normalized ITCH Micro-Op
                //   OP_ADD launches Order + Price-Level M10K banks IN PARALLEL
                //   (8-clock fast path vs 11-clock serial path!)
                // -------------------------------------------------------------
                S_IDLE: begin
                    if (ev_valid) begin
                        cur_op        <= ev_data.op;
                        replace_phase <= 1'b0;
                        req_tag       <= fold_order_ref(ev_data.order_ref);
                        req_side      <= ev_data.side;
                        req_px        <= ev_data.price;
                        req_sh        <= clamp_shares(ev_data.shares);

                        rep_new_tag   <= fold_order_ref(ev_data.new_order_ref);
                        rep_new_px    <= ev_data.price;
                        rep_new_sh    <= clamp_shares(ev_data.shares);

                        ord_idx       <= hash_ord(fold_order_ref(ev_data.order_ref));
                        ord_raddr_r   <= hash_ord(fold_order_ref(ev_data.order_ref));
                        ord_probes    <= {ORD_IDX_BITS{1'b0}};

                        if (ev_data.op == OP_ADD) begin
                            par_ord_done <= 1'b0;
                            par_lvl_done <= 1'b0;
                            lvl_side     <= ev_data.side;
                            lvl_is_add   <= 1'b1;
                            lvl_px       <= ev_data.price;
                            lvl_delta    <= {{(32-ORD_SHARES_W){1'b0}}, clamp_shares(ev_data.shares)};
                            if (!ev_data.side) begin
                                bid_idx     <= hash_bid(ev_data.price);
                                bid_raddr_r <= hash_bid(ev_data.price);
                                bid_probes  <= {BID_IDX_BITS{1'b0}};
                            end else begin
                                ask_idx     <= hash_ask(ev_data.price);
                                ask_raddr_r <= hash_ask(ev_data.price);
                                ask_probes  <= {ASK_IDX_BITS{1'b0}};
                            end
                            state <= S_PAR_W1;
                        end else begin
                            state <= S_ORD_W1;
                        end
                    end
                end

                // -------------------------------------------------------------
                // Parallel Dual-Bank M10K Lookup & Upsert (OP_ADD & REPLACE B)
                // -------------------------------------------------------------
                S_PAR_W1: begin
                    ord_raddr_r <= ord_raddr_r + 1'b1;
                    if (!lvl_side) bid_raddr_r <= bid_raddr_r + 1'b1;
                    else           ask_raddr_r <= ask_raddr_r + 1'b1;
                    state <= S_PAR_W2;
                end

                S_PAR_W2: begin
                    ord_raddr_r <= ord_raddr_r + 1'b1;
                    if (!lvl_side) bid_raddr_r <= bid_raddr_r + 1'b1;
                    else           ask_raddr_r <= ask_raddr_r + 1'b1;
                    state <= S_PAR_PROBE;
                end

                S_PAR_PROBE: begin
                    // Arm 1: Order M10K Bank (decouple 32b tag-compare from 105-FF waddr/wdata enable!)
                    if (!par_ord_done) begin
                        ord_waddr_r <= ord_idx;
                        ord_wdata_r <= {1'b1, req_side, req_tag, req_px, req_sh};
                        if (!ord_r_val || (ord_r_tag == req_tag)) begin
                            ord_we_r     <= 1'b1;
                            par_ord_done <= 1'b1;
                        end else if (ord_probes == {ORD_IDX_BITS{1'b1}}) begin
                            par_ord_done <= 1'b1;
                        end else begin
                            ord_idx     <= ord_idx + 1'b1;
                            ord_raddr_r <= ord_raddr_r + 1'b1;
                            ord_probes  <= ord_probes + 1'b1;
                        end
                    end

                    // Arm 2: Price-Level M10K Bank (decouple 32b px-compare from upd_lvl_qty/wdata enable!)
                    if (!par_lvl_done) begin
                        upd_lvl_qty <= !lvl_side ? bid_add_qty : ask_add_qty;
                        if (!lvl_side) begin
                            bid_waddr_r <= bid_idx;
                            bid_wdata_r <= {1'b1, lvl_px, bid_add_qty};
                            if (!bid_r_val) begin
                                bid_we_r     <= 1'b1;
                                bid_lvl_cnt  <= bid_lvl_cnt + 1'b1;
                                par_lvl_done <= 1'b1;
                            end else if (bid_r_px == lvl_px) begin
                                bid_we_r     <= 1'b1;
                                par_lvl_done <= 1'b1;
                            end else if (bid_probes == {BID_IDX_BITS{1'b1}}) begin
                                par_lvl_done <= 1'b1;
                            end else begin
                                bid_idx     <= bid_idx + 1'b1;
                                bid_raddr_r <= bid_raddr_r + 1'b1;
                                bid_probes  <= bid_probes + 1'b1;
                            end
                        end else begin
                            ask_waddr_r <= ask_idx;
                            ask_wdata_r <= {1'b1, lvl_px, ask_add_qty};
                            if (!ask_r_val) begin
                                ask_we_r     <= 1'b1;
                                ask_lvl_cnt  <= ask_lvl_cnt + 1'b1;
                                par_lvl_done <= 1'b1;
                            end else if (ask_r_px == lvl_px) begin
                                ask_we_r     <= 1'b1;
                                par_lvl_done <= 1'b1;
                            end else if (ask_probes == {ASK_IDX_BITS{1'b1}}) begin
                                par_lvl_done <= 1'b1;
                            end else begin
                                ask_idx     <= ask_idx + 1'b1;
                                ask_raddr_r <= ask_raddr_r + 1'b1;
                                ask_probes  <= ask_probes + 1'b1;
                            end
                        end
                    end

                    if (par_ord_hit && par_lvl_hit) begin
                        state <= S_TOP_PREP;
                    end
                end

                // -------------------------------------------------------------
                // 2-Cycle M10K Read Pipeline Prime (ord_raddr_r -> ord_ram_q -> ord_rdata)
                // -------------------------------------------------------------
                S_ORD_W1: begin
                    ord_raddr_r <= ord_raddr_r + 1'b1;
                    state       <= S_ORD_W2;
                end

                S_ORD_W2: begin
                    ord_raddr_r <= ord_raddr_r + 1'b1;
                    state       <= S_ORD_PROBE;
                end

                // -------------------------------------------------------------
                // Order Table Lookup for REDUCE / DELETE / REPLACE-Phase-A
                //   Pre-loads downstream level-lookup & write registers
                //   unconditionally so (ord_r_tag == req_tag) has tiny fanout!
                // -------------------------------------------------------------
                S_ORD_PROBE: begin
                    req_side    <= ord_r_side;
                    lvl_side    <= ord_r_side;
                    lvl_is_add  <= 1'b0;
                    lvl_px      <= ord_r_px;
                    lvl_delta   <= {{(32-ORD_SHARES_W){1'b0}}, removed_ord_sh};
                    bid_idx     <= hash_bid(ord_r_px);
                    bid_raddr_r <= hash_bid(ord_r_px);
                    bid_probes  <= {BID_IDX_BITS{1'b0}};
                    ask_idx     <= hash_ask(ord_r_px);
                    ask_raddr_r <= hash_ask(ord_r_px);
                    ask_probes  <= {ASK_IDX_BITS{1'b0}};
                    ord_waddr_r <= ord_idx;
                    ord_wdata_r <= {1'b1, ord_r_side, ord_r_tag, ord_r_px, partial_rem_sh};

                    if (!ord_r_val) begin
                        state <= S_EMIT;
                    end else if (ord_r_tag == req_tag) begin
                        if (is_partial_reduce) begin
                            ord_we_r <= 1'b1;
                            state    <= S_LVL_W1;
                        end else begin
                            // Pipeline already holds ord_mem[ord_idx+1] in ord_ram_q!
                            ord_hole    <= ord_idx;
                            ord_idx     <= ord_idx + 1'b1;
                            ord_raddr_r <= ord_raddr_r + 1'b1;
                            ord_probes  <= {ORD_IDX_BITS{1'b0}};
                            state       <= S_ORD_DEL;
                        end
                    end else if (ord_probes == {ORD_IDX_BITS{1'b1}}) begin
                        state <= S_EMIT;
                    end else begin
                        ord_idx     <= ord_idx + 1'b1;
                        ord_raddr_r <= ord_raddr_r + 1'b1;
                        ord_probes  <= ord_probes + 1'b1;
                    end
                end

                // -------------------------------------------------------------
                // Order Table Knuth Algorithm R Compaction (decoupled waddr/wdata)
                // -------------------------------------------------------------
                S_ORD_DEL: begin
                    ord_waddr_r <= ord_hole;
                    if (!ord_r_val || (ord_probes == ({ORD_IDX_BITS{1'b1}} - 2'd3))) begin
                        ord_we_r    <= 1'b1;
                        ord_wdata_r <= {ORD_ENTRY_W{1'b0}};
                        state       <= S_LVL_W1;
                    end else begin
                        ord_wdata_r <= ord_rdata;
                        if (ord_d_home >= ord_d_hole) begin
                            ord_we_r <= 1'b1;
                            ord_hole <= ord_idx;
                        end
                        ord_idx     <= ord_idx + 1'b1;
                        ord_raddr_r <= ord_raddr_r + 1'b1;
                        ord_probes  <= ord_probes + 1'b1;
                    end
                end

                // -------------------------------------------------------------
                // 2-Cycle M10K Read Pipeline Prime for Active Price-Level Table
                // -------------------------------------------------------------
                S_LVL_W1: begin
                    if (!lvl_side) bid_raddr_r <= bid_raddr_r + 1'b1;
                    else           ask_raddr_r <= ask_raddr_r + 1'b1;
                    state <= S_LVL_W2;
                end

                S_LVL_W2: begin
                    if (!lvl_side) bid_raddr_r <= bid_raddr_r + 1'b1;
                    else           ask_raddr_r <= ask_raddr_r + 1'b1;
                    state <= S_LVL_PROBE;
                end

                // -------------------------------------------------------------
                // Price-Level Table Probing (decoupled upd_lvl_qty/wdata enable)
                // -------------------------------------------------------------
                S_LVL_PROBE: begin
                    upd_lvl_qty <= !lvl_side ? (lvl_is_add ? bid_add_qty : bid_sub_qty)
                                             : (lvl_is_add ? ask_add_qty : ask_sub_qty);
                    bid_waddr_r <= bid_idx;
                    bid_wdata_r <= {1'b1, lvl_px, lvl_is_add ? bid_add_qty : bid_sub_qty};
                    ask_waddr_r <= ask_idx;
                    ask_wdata_r <= {1'b1, lvl_px, lvl_is_add ? ask_add_qty : ask_sub_qty};

                    if (!lvl_side) begin
                        if (lvl_is_add) begin
                            if (!bid_r_val) begin
                                bid_we_r    <= 1'b1;
                                bid_lvl_cnt <= bid_lvl_cnt + 1'b1;
                                state       <= S_TOP_PREP;
                            end else if (bid_r_px == lvl_px) begin
                                bid_we_r <= 1'b1;
                                state    <= S_TOP_PREP;
                            end else if (bid_probes == {BID_IDX_BITS{1'b1}}) begin
                                state <= S_EMIT;
                            end else begin
                                bid_idx     <= bid_idx + 1'b1;
                                bid_raddr_r <= bid_raddr_r + 1'b1;
                                bid_probes  <= bid_probes + 1'b1;
                            end
                        end else begin
                            if (!bid_r_val) begin
                                state <= S_EMIT;
                            end else if (bid_r_px == lvl_px) begin
                                if (bid_r_qty > lvl_delta) begin
                                    bid_we_r <= 1'b1;
                                    state    <= S_TOP_PREP;
                                end else begin
                                    // Decrement bid_lvl_cnt at end of S_LVL_DEL so 32b px/qty compares don't drive cnt!
                                    bid_hole    <= bid_idx;
                                    bid_idx     <= bid_idx + 1'b1;
                                    bid_raddr_r <= bid_raddr_r + 1'b1;
                                    bid_probes  <= {BID_IDX_BITS{1'b0}};
                                    state       <= S_LVL_DEL;
                                end
                            end else if (bid_probes == {BID_IDX_BITS{1'b1}}) begin
                                state <= S_EMIT;
                            end else begin
                                bid_idx     <= bid_idx + 1'b1;
                                bid_raddr_r <= bid_raddr_r + 1'b1;
                                bid_probes  <= bid_probes + 1'b1;
                            end
                        end
                    end else begin
                        if (lvl_is_add) begin
                            if (!ask_r_val) begin
                                ask_we_r    <= 1'b1;
                                ask_lvl_cnt <= ask_lvl_cnt + 1'b1;
                                state       <= S_TOP_PREP;
                            end else if (ask_r_px == lvl_px) begin
                                ask_we_r <= 1'b1;
                                state    <= S_TOP_PREP;
                            end else if (ask_probes == {ASK_IDX_BITS{1'b1}}) begin
                                state <= S_EMIT;
                            end else begin
                                ask_idx     <= ask_idx + 1'b1;
                                ask_raddr_r <= ask_raddr_r + 1'b1;
                                ask_probes  <= ask_probes + 1'b1;
                            end
                        end else begin
                            if (!ask_r_val) begin
                                state <= S_EMIT;
                            end else if (ask_r_px == lvl_px) begin
                                if (ask_r_qty > lvl_delta) begin
                                    ask_we_r <= 1'b1;
                                    state    <= S_TOP_PREP;
                                end else begin
                                    // Decrement ask_lvl_cnt at end of S_LVL_DEL so 32b px/qty compares don't drive cnt!
                                    ask_hole    <= ask_idx;
                                    ask_idx     <= ask_idx + 1'b1;
                                    ask_raddr_r <= ask_raddr_r + 1'b1;
                                    ask_probes  <= {ASK_IDX_BITS{1'b0}};
                                    state       <= S_LVL_DEL;
                                end
                            end else if (ask_probes == {ASK_IDX_BITS{1'b1}}) begin
                                state <= S_EMIT;
                            end else begin
                                ask_idx     <= ask_idx + 1'b1;
                                ask_raddr_r <= ask_raddr_r + 1'b1;
                                ask_probes  <= ask_probes + 1'b1;
                            end
                        end
                    end
                end

                // -------------------------------------------------------------
                // Price-Level Table Knuth Algorithm R Compaction (decoupled wdata)
                // -------------------------------------------------------------
                S_LVL_DEL: begin
                    bid_waddr_r <= bid_hole;
                    ask_waddr_r <= ask_hole;
                    if (!lvl_side) begin
                        if (!bid_r_val || (bid_probes == ({BID_IDX_BITS{1'b1}} - 2'd3))) begin
                            bid_we_r    <= 1'b1;
                            bid_wdata_r <= {LVL_ENTRY_W{1'b0}};
                            bid_lvl_cnt <= bid_lvl_cnt - 1'b1;
                            state       <= S_TOP_PREP;
                        end else begin
                            bid_wdata_r <= bid_rdata;
                            if (bid_d_home >= bid_d_hole) begin
                                bid_we_r <= 1'b1;
                                bid_hole <= bid_idx;
                            end
                            bid_idx     <= bid_idx + 1'b1;
                            bid_raddr_r <= bid_raddr_r + 1'b1;
                            bid_probes  <= bid_probes + 1'b1;
                        end
                    end else begin
                        if (!ask_r_val || (ask_probes == ({ASK_IDX_BITS{1'b1}} - 2'd3))) begin
                            ask_we_r    <= 1'b1;
                            ask_wdata_r <= {LVL_ENTRY_W{1'b0}};
                            ask_lvl_cnt <= ask_lvl_cnt - 1'b1;
                            state       <= S_TOP_PREP;
                        end else begin
                            ask_wdata_r <= ask_rdata;
                            if (ask_d_home >= ask_d_hole) begin
                                ask_we_r <= 1'b1;
                                ask_hole <= ask_idx;
                            end
                            ask_idx     <= ask_idx + 1'b1;
                            ask_raddr_r <= ask_raddr_r + 1'b1;
                            ask_probes  <= ask_probes + 1'b1;
                        end
                    end
                end

                // -------------------------------------------------------------
                // Top-K Stage 1: Parallel 32-Bit Comparators -> 1-Bit Flag FFs
                // -------------------------------------------------------------
                S_TOP_PREP: begin
                    top_px_r      <= lvl_px;
                    top_qty_r     <= upd_lvl_qty;
                    top_qty_nz_r  <= (upd_lvl_qty != 32'd0);
                    top_any_hit_r <= prep_any_hit;
                    if (!lvl_side) begin
                        for (k = 0; k < TOP_K; k = k + 1) begin
                            top_valid_r[k]  <= (k < bid_top_cnt);
                            top_eq_r[k]     <= (k < bid_top_cnt) && (bid_top_px[k] == lvl_px);
                            top_better_r[k] <= (k < bid_top_cnt) && (lvl_px > bid_top_px[k]);
                        end
                        top_qual_r <= (bid_top_cnt < TOP_K_CNT) || (lvl_px > bid_top_px[TOP_K - 1]);
                    end else begin
                        for (k = 0; k < TOP_K; k = k + 1) begin
                            top_valid_r[k]  <= (k < ask_top_cnt);
                            top_eq_r[k]     <= (k < ask_top_cnt) && (ask_top_px[k] == lvl_px);
                            top_better_r[k] <= (k < ask_top_cnt) && (lvl_px < ask_top_px[k]);
                        end
                        top_qual_r <= (ask_top_cnt < TOP_K_CNT) || (lvl_px < ask_top_px[TOP_K - 1]);
                    end
                    state <= S_TOP_APPLY;
                end

                // -------------------------------------------------------------
                // Top-K Stage 2: Pure 1-Bit Boolean Shift Mux -> Top-K FFs
                // -------------------------------------------------------------
                S_TOP_APPLY: begin
                    if (!lvl_side) begin
                        if (bid_lvl_cnt == {(BID_IDX_BITS+1){1'b0}}) begin
                            for (k = 0; k < TOP_K; k = k + 1) begin
                                bid_top_px[k]  <= 32'd0;
                                bid_top_qty[k] <= 32'd0;
                            end
                            bid_top_cnt      <= 6'd0;
                            max_uncached_bid <= 32'd0;
                        end else if (top_any_hit_r) begin
                            if (top_qty_nz_r) begin
                                for (k = 0; k < TOP_K; k = k + 1) begin
                                    if (top_eq_r[k]) bid_top_qty[k] <= top_qty_r;
                                end
                            end else begin
                                for (k = 0; k < TOP_K - 1; k = k + 1) begin
                                    if (!top_hit_ge[k]) begin
                                        bid_top_px[k]  <= bid_top_px[k];
                                        bid_top_qty[k] <= bid_top_qty[k];
                                    end else if (top_valid_r[k + 1]) begin
                                        bid_top_px[k]  <= bid_top_px[k + 1];
                                        bid_top_qty[k] <= bid_top_qty[k + 1];
                                    end else begin
                                        bid_top_px[k]  <= 32'd0;
                                        bid_top_qty[k] <= 32'd0;
                                    end
                                end
                                bid_top_px[TOP_K - 1]  <= 32'd0;
                                bid_top_qty[TOP_K - 1] <= 32'd0;
                                bid_top_cnt            <= bid_top_cnt - 6'd1;
                            end
                        end else if (top_qty_nz_r) begin
                            if (top_qual_r) begin
                                if (!top_valid_r[0] || top_better_r[0]) begin
                                    bid_top_px[0]  <= top_px_r;
                                    bid_top_qty[0] <= top_qty_r;
                                end
                                for (k = 1; k < TOP_K; k = k + 1) begin
                                    if (top_valid_r[k] && !top_better_r[k]) begin
                                        bid_top_px[k]  <= bid_top_px[k];
                                        bid_top_qty[k] <= bid_top_qty[k];
                                    end else if (top_valid_r[k - 1] && !top_better_r[k - 1]) begin
                                        bid_top_px[k]  <= top_px_r;
                                        bid_top_qty[k] <= top_qty_r;
                                    end else if (top_valid_r[k - 1]) begin
                                        bid_top_px[k]  <= bid_top_px[k - 1];
                                        bid_top_qty[k] <= bid_top_qty[k - 1];
                                    end
                                end
                                if (bid_top_cnt < TOP_K_CNT) begin
                                    bid_top_cnt <= bid_top_cnt + 6'd1;
                                end else if (bid_top_px[TOP_K - 1] > max_uncached_bid) begin
                                    max_uncached_bid <= bid_top_px[TOP_K - 1];
                                end
                            end else if (top_px_r > max_uncached_bid) begin
                                max_uncached_bid <= top_px_r;
                            end
                        end
                    end else begin
                        if (ask_lvl_cnt == {(ASK_IDX_BITS+1){1'b0}}) begin
                            for (k = 0; k < TOP_K; k = k + 1) begin
                                ask_top_px[k]  <= 32'd0;
                                ask_top_qty[k] <= 32'd0;
                            end
                            ask_top_cnt      <= 6'd0;
                            min_uncached_ask <= 32'hFFFF_FFFF;
                        end else if (top_any_hit_r) begin
                            if (top_qty_nz_r) begin
                                for (k = 0; k < TOP_K; k = k + 1) begin
                                    if (top_eq_r[k]) ask_top_qty[k] <= top_qty_r;
                                end
                            end else begin
                                for (k = 0; k < TOP_K - 1; k = k + 1) begin
                                    if (!top_hit_ge[k]) begin
                                        ask_top_px[k]  <= ask_top_px[k];
                                        ask_top_qty[k] <= ask_top_qty[k];
                                    end else if (top_valid_r[k + 1]) begin
                                        ask_top_px[k]  <= ask_top_px[k + 1];
                                        ask_top_qty[k] <= ask_top_qty[k + 1];
                                    end else begin
                                        ask_top_px[k]  <= 32'd0;
                                        ask_top_qty[k] <= 32'd0;
                                    end
                                end
                                ask_top_px[TOP_K - 1]  <= 32'd0;
                                ask_top_qty[TOP_K - 1] <= 32'd0;
                                ask_top_cnt            <= ask_top_cnt - 6'd1;
                            end
                        end else if (top_qty_nz_r) begin
                            if (top_qual_r) begin
                                if (!top_valid_r[0] || top_better_r[0]) begin
                                    ask_top_px[0]  <= top_px_r;
                                    ask_top_qty[0] <= top_qty_r;
                                end
                                for (k = 1; k < TOP_K; k = k + 1) begin
                                    if (top_valid_r[k] && !top_better_r[k]) begin
                                        ask_top_px[k]  <= ask_top_px[k];
                                        ask_top_qty[k] <= ask_top_qty[k];
                                    end else if (top_valid_r[k - 1] && !top_better_r[k - 1]) begin
                                        ask_top_px[k]  <= top_px_r;
                                        ask_top_qty[k] <= top_qty_r;
                                    end else if (top_valid_r[k - 1]) begin
                                        ask_top_px[k]  <= ask_top_px[k - 1];
                                        ask_top_qty[k] <= ask_top_qty[k - 1];
                                    end
                                end
                                if (ask_top_cnt < TOP_K_CNT) begin
                                    ask_top_cnt <= ask_top_cnt + 6'd1;
                                end else if (ask_top_px[TOP_K - 1] < min_uncached_ask) begin
                                    min_uncached_ask <= ask_top_px[TOP_K - 1];
                                end
                            end else if (top_px_r < min_uncached_ask) begin
                                min_uncached_ask <= top_px_r;
                            end
                        end
                    end
                    state <= S_TOP_CHECK;
                end

                // -------------------------------------------------------------
                // Top-K Stage 3: Fast-Bypass BBO Emit (7-clock fast path!)
                //   Pre-loads BBO output data registers on (!bbo_valid || bbo_ready)
                //   so 32b uncached-bound compare only drives 1-bit bbo_valid + state!
                // -------------------------------------------------------------
                S_TOP_CHECK: begin
                    if (!bbo_valid || bbo_ready) begin
                        bid_valid <= (bid_top_cnt != 6'd0);
                        bid_px    <= (bid_top_cnt != 6'd0) ? bid_top_px[0]  : 32'd0;
                        bid_qty   <= (bid_top_cnt != 6'd0) ? bid_top_qty[0] : 32'd0;
                        ask_valid <= (ask_top_cnt != 6'd0);
                        ask_px    <= (ask_top_cnt != 6'd0) ? ask_top_px[0]  : 32'd0;
                        ask_qty   <= (ask_top_cnt != 6'd0) ? ask_top_qty[0] : 32'd0;
                    end

                    if (cur_op == OP_REPLACE && !replace_phase) begin
                        // Launch Phase B of OP_REPLACE using parallel dual-bank upsert!
                        replace_phase <= 1'b1;
                        par_ord_done  <= 1'b0;
                        par_lvl_done  <= 1'b0;
                        req_tag       <= rep_new_tag;
                        req_px        <= rep_new_px;
                        req_sh        <= rep_new_sh;
                        ord_idx       <= hash_ord(rep_new_tag);
                        ord_raddr_r   <= hash_ord(rep_new_tag);
                        ord_probes    <= {ORD_IDX_BITS{1'b0}};
                        lvl_side      <= req_side;
                        lvl_is_add    <= 1'b1;
                        lvl_px        <= rep_new_px;
                        lvl_delta     <= {{(32-ORD_SHARES_W){1'b0}}, rep_new_sh};
                        if (!req_side) begin
                            bid_idx     <= hash_bid(rep_new_px);
                            bid_raddr_r <= hash_bid(rep_new_px);
                            bid_probes  <= {BID_IDX_BITS{1'b0}};
                        end else begin
                            ask_idx     <= hash_ask(rep_new_px);
                            ask_raddr_r <= hash_ask(rep_new_px);
                            ask_probes  <= {ASK_IDX_BITS{1'b0}};
                        end
                        state         <= S_PAR_W1;
                    end else if (!lvl_side && (bid_lvl_cnt != {(BID_IDX_BITS+1){1'b0}}) &&
                                 ((bid_top_cnt == 6'd0) || (bid_top_px[0] <= max_uncached_bid))) begin
                        state <= S_REFILL_CLEAR;
                    end else if (lvl_side && (ask_lvl_cnt != {(ASK_IDX_BITS+1){1'b0}}) &&
                                 ((ask_top_cnt == 6'd0) || (ask_top_px[0] >= min_uncached_ask))) begin
                        state <= S_REFILL_CLEAR;
                    end else if (!bbo_valid || bbo_ready) begin
                        bbo_valid <= 1'b1;
                        state     <= S_IDLE;
                    end else begin
                        state <= S_EMIT;
                    end
                end

                // -------------------------------------------------------------
                // Rare Top-K Refill Sweep (Pipelined M10K Scan -> PREP -> APPLY)
                // -------------------------------------------------------------
                S_REFILL_CLEAR: begin
                    if (!lvl_side) begin
                        for (k = 0; k < TOP_K; k = k + 1) begin
                            bid_top_px[k]  <= 32'd0;
                            bid_top_qty[k] <= 32'd0;
                        end
                        bid_top_cnt      <= 6'd0;
                        max_uncached_bid <= 32'd0;
                        bid_idx          <= {BID_IDX_BITS{1'b0}};
                        bid_raddr_r      <= {BID_IDX_BITS{1'b0}};
                    end else begin
                        for (k = 0; k < TOP_K; k = k + 1) begin
                            ask_top_px[k]  <= 32'd0;
                            ask_top_qty[k] <= 32'd0;
                        end
                        ask_top_cnt      <= 6'd0;
                        min_uncached_ask <= 32'hFFFF_FFFF;
                        ask_idx          <= {ASK_IDX_BITS{1'b0}};
                        ask_raddr_r      <= {ASK_IDX_BITS{1'b0}};
                    end
                    state <= S_REFILL_W1;
                end

                S_REFILL_W1: begin
                    if (!lvl_side) bid_raddr_r <= bid_raddr_r + 1'b1;
                    else           ask_raddr_r <= ask_raddr_r + 1'b1;
                    state <= S_REFILL_W2;
                end

                S_REFILL_W2: begin
                    if (!lvl_side) bid_raddr_r <= bid_raddr_r + 1'b1;
                    else           ask_raddr_r <= ask_raddr_r + 1'b1;
                    state <= S_REFILL_SCAN;
                end

                S_REFILL_SCAN: begin
                    if (!lvl_side) begin
                        if (bid_r_val) begin
                            top_px_r  <= bid_r_px;
                            top_qty_r <= bid_r_qty;
                            for (k = 0; k < TOP_K; k = k + 1) begin
                                top_valid_r[k]  <= (k < bid_top_cnt);
                                top_eq_r[k]     <= 1'b0;
                                top_better_r[k] <= (k < bid_top_cnt) && (bid_r_px > bid_top_px[k]);
                            end
                            top_qual_r <= (bid_top_cnt < TOP_K_CNT) || (bid_r_px > bid_top_px[TOP_K - 1]);
                            state      <= S_REFILL_APPLY;
                        end else if (bid_idx == {BID_IDX_BITS{1'b1}}) begin
                            state <= S_EMIT;
                        end else begin
                            bid_idx     <= bid_idx + 1'b1;
                            bid_raddr_r <= bid_raddr_r + 1'b1;
                        end
                    end else begin
                        if (ask_r_val) begin
                            top_px_r  <= ask_r_px;
                            top_qty_r <= ask_r_qty;
                            for (k = 0; k < TOP_K; k = k + 1) begin
                                top_valid_r[k]  <= (k < ask_top_cnt);
                                top_eq_r[k]     <= 1'b0;
                                top_better_r[k] <= (k < ask_top_cnt) && (ask_r_px < ask_top_px[k]);
                            end
                            top_qual_r <= (ask_top_cnt < TOP_K_CNT) || (ask_r_px < ask_top_px[TOP_K - 1]);
                            state      <= S_REFILL_APPLY;
                        end else if (ask_idx == {ASK_IDX_BITS{1'b1}}) begin
                            state <= S_EMIT;
                        end else begin
                            ask_idx     <= ask_idx + 1'b1;
                            ask_raddr_r <= ask_raddr_r + 1'b1;
                        end
                    end
                end

                S_REFILL_APPLY: begin
                    if (!lvl_side) begin
                        if (top_qual_r) begin
                            if (!top_valid_r[0] || top_better_r[0]) begin
                                bid_top_px[0]  <= top_px_r;
                                bid_top_qty[0] <= top_qty_r;
                            end
                            for (k = 1; k < TOP_K; k = k + 1) begin
                                if (top_valid_r[k] && !top_better_r[k]) begin
                                    bid_top_px[k]  <= bid_top_px[k];
                                    bid_top_qty[k] <= bid_top_qty[k];
                                end else if (top_valid_r[k - 1] && !top_better_r[k - 1]) begin
                                    bid_top_px[k]  <= top_px_r;
                                    bid_top_qty[k] <= top_qty_r;
                                end else if (top_valid_r[k - 1]) begin
                                    bid_top_px[k]  <= bid_top_px[k - 1];
                                    bid_top_qty[k] <= bid_top_qty[k - 1];
                                end
                            end
                            if (bid_top_cnt < TOP_K_CNT) begin
                                bid_top_cnt <= bid_top_cnt + 6'd1;
                            end else if (bid_top_px[TOP_K - 1] > max_uncached_bid) begin
                                max_uncached_bid <= bid_top_px[TOP_K - 1];
                            end
                        end else if (top_px_r > max_uncached_bid) begin
                            max_uncached_bid <= top_px_r;
                        end

                        if (bid_idx == {BID_IDX_BITS{1'b1}}) begin
                            state <= S_EMIT;
                        end else begin
                            bid_idx     <= bid_idx + 1'b1;
                            bid_raddr_r <= bid_idx + 1'b1;
                            state       <= S_REFILL_W1;
                        end
                    end else begin
                        if (top_qual_r) begin
                            if (!top_valid_r[0] || top_better_r[0]) begin
                                ask_top_px[0]  <= top_px_r;
                                ask_top_qty[0] <= top_qty_r;
                            end
                            for (k = 1; k < TOP_K; k = k + 1) begin
                                if (top_valid_r[k] && !top_better_r[k]) begin
                                    ask_top_px[k]  <= ask_top_px[k];
                                    ask_top_qty[k] <= ask_top_qty[k];
                                end else if (top_valid_r[k - 1] && !top_better_r[k - 1]) begin
                                    ask_top_px[k]  <= top_px_r;
                                    ask_top_qty[k] <= top_qty_r;
                                end else if (top_valid_r[k - 1]) begin
                                    ask_top_px[k]  <= ask_top_px[k - 1];
                                    ask_top_qty[k] <= ask_top_qty[k - 1];
                                end
                            end
                            if (ask_top_cnt < TOP_K_CNT) begin
                                ask_top_cnt <= ask_top_cnt + 6'd1;
                            end else if (ask_top_px[TOP_K - 1] < min_uncached_ask) begin
                                min_uncached_ask <= ask_top_px[TOP_K - 1];
                            end
                        end else if (top_px_r < min_uncached_ask) begin
                            min_uncached_ask <= top_px_r;
                        end

                        if (ask_idx == {ASK_IDX_BITS{1'b1}}) begin
                            state <= S_EMIT;
                        end else begin
                            ask_idx     <= ask_idx + 1'b1;
                            ask_raddr_r <= ask_idx + 1'b1;
                            state       <= S_REFILL_W1;
                        end
                    end
                end

                // -------------------------------------------------------------
                // Emit Updated Top-of-Book Snapshot
                // -------------------------------------------------------------
                S_EMIT: begin
                    if (!bbo_valid || bbo_ready) begin
                        bbo_valid <= 1'b1;
                        bid_valid <= (bid_top_cnt != 6'd0);
                        bid_px    <= (bid_top_cnt != 6'd0) ? bid_top_px[0]  : 32'd0;
                        bid_qty   <= (bid_top_cnt != 6'd0) ? bid_top_qty[0] : 32'd0;
                        ask_valid <= (ask_top_cnt != 6'd0);
                        ask_px    <= (ask_top_cnt != 6'd0) ? ask_top_px[0]  : 32'd0;
                        ask_qty   <= (ask_top_cnt != 6'd0) ? ask_top_qty[0] : 32'd0;
                        state     <= S_IDLE;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
