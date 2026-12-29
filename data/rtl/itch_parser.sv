`timescale 1ns/1ps

import itch_pkg::*;

module itch_parser #(
    parameter logic [15:0] TARGET_LOCATE = 16'd13  // AAPL in 12302019.NASDAQ_ITCH50
) (
    input  logic        clk,
    input  logic        rst_n,

    // Byte stream from Async FIFO (connect s_valid = ~r_empty, r_en = ~r_empty & s_ready)
    input  logic        s_valid,
    input  logic [7:0]  s_data,
    output logic        s_ready,

    // Normalized 195-bit micro-op out to Order Book
    output logic        ev_valid,
    output itch_event_t ev_data,
    input  logic        ev_ready
);

    typedef enum logic [1:0] {
        S_LEN_HI  = 2'd0,
        S_LEN_LO  = 2'd1,
        S_PAYLOAD = 2'd2
    } state_e;

    state_e      state;
    logic [7:0]  len_hi;
    logic [15:0] msg_len;
    logic [15:0] byte_idx;

    logic [7:0]  locate_hi;
    logic        locate_match;
    logic        is_book_msg;

    // Working field registers (drive ev_data directly)
    logic [1:0]  op_reg;
    logic        side_reg;
    logic [63:0] order_ref_reg;
    logic [63:0] new_order_ref_reg;
    logic [31:0] shares_reg;
    logic [31:0] price_reg;

    // Hold upstream bytes only if a finished event is waiting on downstream backpressure
    assign s_ready = !ev_valid || ev_ready;

    assign ev_data.op            = op_reg;
    assign ev_data.side          = side_reg;
    assign ev_data.order_ref     = order_ref_reg;
    assign ev_data.new_order_ref = new_order_ref_reg;
    assign ev_data.shares        = shares_reg;
    assign ev_data.price         = price_reg;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state             <= S_LEN_HI;
            len_hi            <= 8'd0;
            msg_len           <= 16'd0;
            byte_idx          <= 16'd0;
            locate_hi         <= 8'd0;
            locate_match      <= 1'b0;
            is_book_msg       <= 1'b0;
            op_reg            <= OP_ADD;
            side_reg          <= 1'b0;
            order_ref_reg     <= 64'd0;
            new_order_ref_reg <= 64'd0;
            shares_reg        <= 32'd0;
            price_reg         <= 32'd0;
            ev_valid          <= 1'b0;
        end else begin
            // Drop ev_valid once downstream accepts the event
            if (ev_valid && ev_ready) begin
                ev_valid <= 1'b0;
            end

            if (s_valid && s_ready) begin
                case (state)
                    // ---------------------------------------------------------
                    // 2-Byte Big-Endian Framing Header
                    // ---------------------------------------------------------
                    S_LEN_HI: begin
                        len_hi <= s_data;
                        state  <= S_LEN_LO;
                    end

                    S_LEN_LO: begin
                        msg_len           <= {len_hi, s_data};
                        byte_idx          <= 16'd0;
                        is_book_msg       <= 1'b0;
                        locate_match      <= 1'b0;
                        side_reg          <= 1'b0;
                        order_ref_reg     <= 64'd0;
                        new_order_ref_reg <= 64'd0;
                        shares_reg        <= 32'd0;
                        price_reg         <= 32'd0;

                        if ({len_hi, s_data} == 16'd0) begin
                            state <= S_LEN_HI;  // Guard against empty 0-length frames
                        end else begin
                            state <= S_PAYLOAD;
                        end
                    end

                    // ---------------------------------------------------------
                    // Variable-Length ITCH 5.0 Payload
                    // ---------------------------------------------------------
                    S_PAYLOAD: begin
                        // Byte 0: Opcode decode + strict protocol length check
                        if (byte_idx == 16'd0) begin
                            case (s_data)
                                "A": begin op_reg <= OP_ADD;     is_book_msg <= (msg_len == 16'd36); end
                                "F": begin op_reg <= OP_ADD;     is_book_msg <= (msg_len == 16'd40); end
                                "E": begin op_reg <= OP_REDUCE;  is_book_msg <= (msg_len == 16'd31); end
                                "C": begin op_reg <= OP_REDUCE;  is_book_msg <= (msg_len == 16'd36); end
                                "X": begin op_reg <= OP_REDUCE;  is_book_msg <= (msg_len == 16'd23); end
                                "D": begin op_reg <= OP_DELETE;  is_book_msg <= (msg_len == 16'd19); end
                                "U": begin op_reg <= OP_REPLACE; is_book_msg <= (msg_len == 16'd35); end
                                default: is_book_msg <= 1'b0;
                            endcase
                        end

                        // Bytes 1..2: see what is stock at the byte 1 and 2.
                        // This helps in identifying the specific stock for the message.
                        if (byte_idx == 16'd1) begin
                            locate_hi <= s_data;
                        end else if (byte_idx == 16'd2) begin
                            locate_match <= ({locate_hi, s_data} == TARGET_LOCATE);
                        end

                        // Bytes 11:18 Shift fields only for matching book messages
                        if (is_book_msg && locate_match) begin
                            // Bytes 11..18: Primary Order ID (shared across all 4 formats)
                            if (byte_idx >= 16'd11 && byte_idx <= 16'd18) begin
                                order_ref_reg <= {order_ref_reg[55:0], s_data};
                            end

                            // Bytes 19, 20:23, 32:35: Format-specific fields
                            case (op_reg)
                                OP_ADD: begin
                                    if (byte_idx == 16'd19) begin
                                        side_reg <= (s_data == "S");
                                    end else if (byte_idx >= 16'd20 && byte_idx <= 16'd23) begin
                                        shares_reg <= {shares_reg[23:0], s_data};
                                    end else if (byte_idx >= 16'd32 && byte_idx <= 16'd35) begin
                                        price_reg <= {price_reg[23:0], s_data};
                                    end
                                end

                                OP_REDUCE: begin
                                    if (byte_idx >= 16'd19 && byte_idx <= 16'd22) begin
                                        shares_reg <= {shares_reg[23:0], s_data};
                                    end
                                end

                                OP_REPLACE: begin
                                    if (byte_idx >= 16'd19 && byte_idx <= 16'd26) begin
                                        new_order_ref_reg <= {new_order_ref_reg[55:0], s_data};
                                    end else if (byte_idx >= 16'd27 && byte_idx <= 16'd30) begin
                                        shares_reg <= {shares_reg[23:0], s_data};
                                    end else if (byte_idx >= 16'd31 && byte_idx <= 16'd34) begin
                                        price_reg <= {price_reg[23:0], s_data};
                                    end
                                end

                                default: ; // OP_DELETE has no fields after byte 18
                            endcase
                        end

                        // End-of-message check
                        if (byte_idx == (msg_len - 16'd1)) begin
                            state <= S_LEN_HI;
                            if (is_book_msg && locate_match) begin
                                ev_valid <= 1'b1;
                            end
                        end else begin
                            byte_idx <= byte_idx + 16'd1;
                        end
                    end

                    default: state <= S_LEN_HI;
                endcase
            end
        end
    end

endmodule
