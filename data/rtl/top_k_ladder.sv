`timescale 1ns/1ps

// =============================================================================
// Sorted Top-K Price Ladder Cache (top_k_ladder.sv)
//
// Instantiated TWICE inside layer_1:
//   - u_bid_ladder (IS_ASK = 0) -> Top-16 highest Buy prices  (slot 0 = Best Bid)
//   - u_ask_ladder (IS_ASK = 1) -> Top-16 lowest  Sell prices (slot 0 = Best Ask)
//
// Features:
//   - 2-stage pipelined update (S_PREP -> S_APPLY) for 133.33 MHz timing:
//       PREP  : 16 parallel 32-bit comparators -> 1-bit flag FFs
//       APPLY : 1-bit boolean shift mux -> Top-16 price/qty FFs
//   - Tracks uncached_bound (max_uncached_bid / min_uncached_ask) so it knows
//     the exact moment a BRAM refill scan is required (guarantees 0 mismatches!)
// =============================================================================
module top_k_ladder #(
    parameter int TOP_K  = 16,
    parameter bit IS_ASK = 1'b0
) (
    input  logic        clk,
    input  logic        rst_n,

    // Clear shelf & uncached bound before a BRAM refill scan
    input  logic        clear,

    // Normal price-level update (upd_qty == 0 removes price from shelf)
    input  logic        upd_valid,
    input  logic [31:0] upd_px,
    input  logic [31:0] upd_qty,
    input  logic        book_empty,

    // Refill-scan insert (price is guaranteed unique and non-zero)
    input  logic        ins_valid,
    input  logic [31:0] ins_px,
    input  logic [31:0] ins_qty,

    // Completion & refill status
    output logic        done,
    output logic        needs_refill,

    // Live Top-of-Book outputs (always reflects slot 0)
    output logic        best_valid,
    output logic [31:0] best_px,
    output logic [31:0] best_qty
);

    localparam logic [5:0]  TOP_K_CNT     = TOP_K;
    localparam logic [31:0] BOUND_INIT    = IS_ASK ? 32'hFFFF_FFFF : 32'd0;

    // Sorted Top-K registers (slot 0 is always the best price)
    logic [31:0] top_px  [0:TOP_K-1];
    logic [31:0] top_qty [0:TOP_K-1];
    logic [5:0]  top_cnt;
    logic [31:0] uncached_bound;

    // Stage 1 -> Stage 2 pipeline flag registers
    logic [TOP_K-1:0] top_valid_r;
    logic [TOP_K-1:0] top_eq_r;
    logic [TOP_K-1:0] top_better_r;
    logic             top_any_hit_r;
    logic             top_qual_r;
    logic             top_qty_nz_r;
    logic             book_empty_r;
    logic             is_refill_r;
    logic [31:0]      top_px_r;
    logic [31:0]      top_qty_r;

    // Live Top-of-Book outputs
    assign best_valid = (top_cnt != 6'd0);
    assign best_px    = best_valid ? top_px[0]  : 32'd0;
    assign best_qty   = best_valid ? top_qty[0] : 32'd0;

    // Exactness check: refill if book has prices and slot 0 could be beaten by BRAM
    assign needs_refill = !book_empty &&
                          ((top_cnt == 6'd0) ||
                           (IS_ASK ? (top_px[0] >= uncached_bound)
                                   : (top_px[0] <= uncached_bound)));

    // 1-LUT per-slot shift flag (strictly sorted => k >= hit_idx iff eq | better)
    logic [TOP_K-1:0] top_hit_ge;
    assign top_hit_ge = top_eq_r | top_better_r;

    // Combinational hit check during PREP
    logic prep_any_hit;
    always_comb begin : prep_hit_comb
        integer k;
        prep_any_hit = 1'b0;
        for (k = 0; k < TOP_K; k = k + 1) begin
            if ((k < top_cnt) && (top_px[k] == upd_px)) begin
                prep_any_hit = 1'b1;
            end
        end
    end

    // Helper: is price a strictly better than price b?
    function automatic logic is_better(input logic [31:0] a, input logic [31:0] b);
        is_better = IS_ASK ? (a < b) : (a > b);
    endfunction

    typedef enum logic [1:0] {
        S_IDLE  = 2'd0,
        S_APPLY = 2'd1
    } state_e;

    state_e state;

    always_ff @(posedge clk or negedge rst_n) begin : ladder_fsm
        integer k;
        if (!rst_n) begin
            state          <= S_IDLE;
            top_cnt        <= 6'd0;
            uncached_bound <= BOUND_INIT;
            for (k = 0; k < TOP_K; k = k + 1) begin
                top_px[k]  <= 32'd0;
                top_qty[k] <= 32'd0;
            end
            top_valid_r    <= {TOP_K{1'b0}};
            top_eq_r       <= {TOP_K{1'b0}};
            top_better_r   <= {TOP_K{1'b0}};
            top_any_hit_r  <= 1'b0;
            top_qual_r     <= 1'b0;
            top_qty_nz_r   <= 1'b0;
            book_empty_r   <= 1'b0;
            is_refill_r    <= 1'b0;
            top_px_r       <= 32'd0;
            top_qty_r      <= 32'd0;
            done           <= 1'b0;
        end else begin
            done <= 1'b0;

            if (clear) begin
                state          <= S_IDLE;
                top_cnt        <= 6'd0;
                uncached_bound <= BOUND_INIT;
                for (k = 0; k < TOP_K; k = k + 1) begin
                    top_px[k]  <= 32'd0;
                    top_qty[k] <= 32'd0;
                end
            end else begin
                case (state)
                    // Stage 1 (PREP): Run 16 parallel 32-bit comparators -> flag FFs
                    S_IDLE: begin
                        if (upd_valid) begin
                            top_px_r      <= upd_px;
                            top_qty_r     <= upd_qty;
                            top_qty_nz_r  <= (upd_qty != 32'd0);
                            top_any_hit_r <= prep_any_hit;
                            book_empty_r  <= book_empty;
                            is_refill_r   <= 1'b0;
                            for (k = 0; k < TOP_K; k = k + 1) begin
                                top_valid_r[k]  <= (k < top_cnt);
                                top_eq_r[k]     <= (k < top_cnt) && (top_px[k] == upd_px);
                                top_better_r[k] <= (k < top_cnt) && is_better(upd_px, top_px[k]);
                            end
                            top_qual_r <= (top_cnt < TOP_K_CNT) || is_better(upd_px, top_px[TOP_K - 1]);
                            state      <= S_APPLY;
                        end else if (ins_valid) begin
                            top_px_r      <= ins_px;
                            top_qty_r     <= ins_qty;
                            top_qty_nz_r  <= 1'b1;
                            top_any_hit_r <= 1'b0;
                            book_empty_r  <= 1'b0;
                            is_refill_r   <= 1'b1;
                            for (k = 0; k < TOP_K; k = k + 1) begin
                                top_valid_r[k]  <= (k < top_cnt);
                                top_eq_r[k]     <= 1'b0;
                                top_better_r[k] <= (k < top_cnt) && is_better(ins_px, top_px[k]);
                            end
                            top_qual_r <= (top_cnt < TOP_K_CNT) || is_better(ins_px, top_px[TOP_K - 1]);
                            state      <= S_APPLY;
                        end
                    end

                    // Stage 2 (APPLY): Pure 1-bit boolean shift mux -> Top-16 FFs
                    S_APPLY: begin
                        if (!is_refill_r && book_empty_r) begin
                            for (k = 0; k < TOP_K; k = k + 1) begin
                                top_px[k]  <= 32'd0;
                                top_qty[k] <= 32'd0;
                            end
                            top_cnt        <= 6'd0;
                            uncached_bound <= BOUND_INIT;
                        end else if (top_any_hit_r) begin
                            if (top_qty_nz_r) begin
                                // Price already on shelf: update its share total in place
                                for (k = 0; k < TOP_K; k = k + 1) begin
                                    if (top_eq_r[k]) top_qty[k] <= top_qty_r;
                                end
                            end else begin
                                // Price emptied: remove it and shift lower slots up by 1
                                for (k = 0; k < TOP_K - 1; k = k + 1) begin
                                    if (!top_hit_ge[k]) begin
                                        top_px[k]  <= top_px[k];
                                        top_qty[k] <= top_qty[k];
                                    end else if (top_valid_r[k + 1]) begin
                                        top_px[k]  <= top_px[k + 1];
                                        top_qty[k] <= top_qty[k + 1];
                                    end else begin
                                        top_px[k]  <= 32'd0;
                                        top_qty[k] <= 32'd0;
                                    end
                                end
                                top_px[TOP_K - 1]  <= 32'd0;
                                top_qty[TOP_K - 1] <= 32'd0;
                                top_cnt            <= top_cnt - 6'd1;
                            end
                        end else if (top_qty_nz_r) begin
                            if (top_qual_r) begin
                                // Insert new price into sorted position and shift worse slots down
                                if (!top_valid_r[0] || top_better_r[0]) begin
                                    top_px[0]  <= top_px_r;
                                    top_qty[0] <= top_qty_r;
                                end
                                for (k = 1; k < TOP_K; k = k + 1) begin
                                    if (top_valid_r[k] && !top_better_r[k]) begin
                                        top_px[k]  <= top_px[k];
                                        top_qty[k] <= top_qty[k];
                                    end else if (top_valid_r[k - 1] && !top_better_r[k - 1]) begin
                                        top_px[k]  <= top_px_r;
                                        top_qty[k] <= top_qty_r;
                                    end else if (top_valid_r[k - 1]) begin
                                        top_px[k]  <= top_px[k - 1];
                                        top_qty[k] <= top_qty[k - 1];
                                    end
                                end
                                if (top_cnt < TOP_K_CNT) begin
                                    top_cnt <= top_cnt + 6'd1;
                                end else if (is_better(top_px[TOP_K - 1], uncached_bound)) begin
                                    // Record evicted tail price in uncached_bound
                                    uncached_bound <= top_px[TOP_K - 1];
                                end
                            end else if (is_better(top_px_r, uncached_bound)) begin
                                // Price didn't make Top-16: record it in uncached_bound
                                uncached_bound <= top_px_r;
                            end
                        end

                        done  <= 1'b1;
                        state <= S_IDLE;
                    end

                    default: state <= S_IDLE;
                endcase
            end
        end
    end

endmodule
