// =============================================================================
// cim_post_sum.sv
// Post-Sum unit (paper Fig. 9): the N rows that hold the N bit-planes of one
// weight are shifted (row j by j bits), sign-extended and added.
//
//   OUT_k = sum_{j=0}^{N-1}  S_Accu[k*N + j] << j          k = 0 .. floor(ROWS/N)-1
//
// Row j of a set holds weight bit j (row 0 = LSB, row N-1 = MSB / sign bit).
// The S_Accu registers load when `capture` is high (last input bit of a word).
// Sets that do not exist for the chosen N (k >= floor(ROWS/N)) read as 0.
// =============================================================================
module cim_post_sum #(
    parameter ROWS  = 64,
    parameter ACC_W = 16,
    parameter OUT_W = 24,
    parameter MAXB  = 8
)(
    input  wire                     clk,
    input  wire                     rst_n,
    input  wire                     capture,
    input  wire [3:0]               w_bits,        // N = weight bit width (1..MAXB)
    input  wire [ROWS*ACC_W-1:0]    s_accu_flat,
    output reg  [ROWS*OUT_W-1:0]    out_flat
);
    reg [ROWS*ACC_W-1:0] sacc_q;

    always @(posedge clk) begin
        if (!rst_n)       sacc_q <= {ROWS*ACC_W{1'b0}};
        else if (capture) sacc_q <= s_accu_flat;
    end

    integer k, j, nsets, idx;
    reg signed [OUT_W-1:0] acc;
    reg signed [ACC_W-1:0] one;

    always @* begin
        nsets = ROWS / ((w_bits == 0) ? 1 : w_bits);
        for (k = 0; k < ROWS; k = k + 1) begin
            acc = {OUT_W{1'b0}};
            if (k < nsets) begin
                for (j = 0; j < MAXB; j = j + 1) begin
                    if (j < w_bits) begin
                        idx = k * w_bits + j;
                        one = sacc_q[idx*ACC_W +: ACC_W];
                        acc = acc + (($signed({{(OUT_W-ACC_W){one[ACC_W-1]}}, one})) <<< j);   // sign extend, shift
                    end
                end
            end
            out_flat[k*OUT_W +: OUT_W] = acc;
        end
    end
endmodule