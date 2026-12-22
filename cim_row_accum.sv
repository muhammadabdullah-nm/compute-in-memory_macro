// =============================================================================
// cim_row_accum.sv
// Per-row Accumulator with sign processing (paper Fig. 8, equations 3-4).
//
// Input bits arrive MSB first, one per cycle.  For every cycle the row delivers
// s_row = number of 1b x 1b products that are 1 (0..COLS).  The accumulator
// builds   acc = sum_m 2^m * (+/- s_row(m))   with Horner's rule:
//
//     acc_next = (start ? 0 : acc << 1) + (neg ? -s_row : s_row)
//
//   start : first (MSB / IN_SIGN) bit of a new input word -> drop the old value
//   neg   : SN = IN_SIGN xor W_SIGN (signed mode only).  The partial MAC is
//           inverted and +1 is added through the carry-in, i.e. it is negated.
//
// s_accu is the combinational adder output (the value the register will hold
// after this cycle); the register itself is only used for the feedback path.
// =============================================================================
module cim_row_accum #(
    parameter S_W   = 7,
    parameter ACC_W = 16
)(
    input  wire                     clk,
    input  wire                     rst_n,
    input  wire                     en,       // a valid input bit is being accumulated
    input  wire                     start,    // IN_SIGN: first bit of a word
    input  wire                     neg,      // SN
    input  wire [S_W-1:0]           s_row,
    output wire signed [ACC_W-1:0]  s_accu
);
    reg  signed [ACC_W-1:0] acc_q;

    wire signed [ACC_W-1:0] s_ext    = {{(ACC_W-S_W){1'b0}}, s_row};
    wire signed [ACC_W-1:0] term_inv = neg ? ~s_ext : s_ext;          // sign processing mux
    wire signed [ACC_W-1:0] fb       = start ? {ACC_W{1'b0}} : (acc_q <<< 1);

    assign s_accu = fb + term_inv + {{(ACC_W-1){1'b0}}, neg};         // +SN as carry-in

    always @(posedge clk) begin
        if (!rst_n)  acc_q <= {ACC_W{1'b0}};
        else if (en) acc_q <= s_accu;
    end
endmodule