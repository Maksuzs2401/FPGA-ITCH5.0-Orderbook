`timescale 1ns/1ps

package itch_pkg;

    localparam int ITCH_EV_WIDTH = 195;

    typedef enum logic [1:0] {
        OP_ADD     = 2'b00,  // 'A', 'F'
        OP_REDUCE  = 2'b01,  // 'E', 'C', 'X'
        OP_DELETE  = 2'b10,  // 'D'
        OP_REPLACE = 2'b11   // 'U'
    } itch_op_e;

    // Normalized internal FPGA bus (195 bits)
    typedef struct packed {
        logic [1:0]  op;             // [194:193] itch_op_e opcode
        logic        side;           // [192]     0 = Buy ('B'), 1 = Sell ('S')
        logic [63:0] order_ref;      // [191:128] Order ID (or Old ID on Replace)
        logic [63:0] new_order_ref;  // [127:64]  New Order ID (Replace only)
        logic [31:0] shares;         // [63:32]   Share quantity
        logic [31:0] price;          // [31:0]    Fixed-point price ($0.0001 units)
    } itch_event_t;

endpackage

