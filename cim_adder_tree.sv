// =============================================================================
// cim_adder_tree.sv
// Per-row adder tree: adds the COLS 1-bit products of one CIM row
// (paper Section III-C, Fig. 12).  Output range 0..COLS.
//
// Written behaviourally: the synthesis tool builds the tree.  The paper's
// 4-2-compressor structure is a circuit-level power/delay optimisation and does
// not change the function, so it is not modelled here.
// =============================================================================
module cim_adder_tree #(
    parameter COLS = 64,
    parameter SUM_W = 7                  // must hold COLS  (64 -> 7 bits)
)(
    input  wire [COLS-1:0]  bits,
    output reg  [SUM_W-1:0] sum
);
    integer i;
    always @* begin
        sum = {SUM_W{1'b0}};
        for (i = 0; i < COLS; i = i + 1)
            sum = sum + bits[i];
    end
endmodule