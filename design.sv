// Code your design here
// =============================================================================
// cim_macro.sv
// 1-8b reconfigurable digital SRAM compute-in-memory macro
// Based on: H. You et al., "A 1-8b Reconfigurable Digital SRAM Compute-in-Memory
//           Macro for Processing Neural Networks", IEEE TCAS-I, vol. 71, no. 4, 2024.
// (Behavioural RTL written from the paper; not the authors' code.)
//
// ARRAY    ROWS x COLS bit cells (64 x 64 = 4 Kb).  Each row has COLS bitwise
//          multipliers and one adder tree.  Written / read like an SRAM row.
//
// WEIGHT   An N-bit weight is spread over N rows of one "set": row k*N+j holds
// LAYOUT   bit j of the weights (j = 0 LSB ... N-1 MSB / sign).  Column i of every
//          row of set k belongs to input i, so each set gives one output OUT_k
//          and there are floor(ROWS/N) sets:
//              OUT_k = sum_i  IN_i[M-1:0] * W_k,i[N-1:0]
//
// INPUT    One bit of each of the COLS inputs per cycle, MSB first (bit-serial).
//          in_sign = 1 on the first (MSB) cycle of every input word.
//
// MODES    cfg_in_bits = M, cfg_w_bits = N (1..8), cfg_signed (1 = two's complement)
//            M = N = 1 : XNOR multipliers, adder tree only (BNN mode)
//            otherwise : AND multipliers, accumulator + post-sum, signed or unsigned
//          Configuration must be static while an operation is in flight, and
//          weights must not be written while a MAC is running.
//
// LATENCY  (c = cycle in which the last input bit is applied)
//            1b/1b mode  : out_valid in cycle c+1       (input latch, 1 stage)
//            multi-bit   : out_valid in cycle c+3       (3-stage pipeline:
//                          tree -> S_Row reg -> accumulate -> S_Accu reg/post-sum)
//          A new input word can start in the cycle after the previous one ends.
//
// OUTPUT   out_data holds OUT_0 .. OUT_{ROWS-1}, OUT_W bits each, two's complement
//          (zero-extended unsigned counts in 1b/1b mode).  Entries for sets that do
//          not exist (k >= floor(ROWS/N)) are 0.
// =============================================================================
`include "cim_adder_tree.sv"
`include "cim_row_accum.sv"
`include "cim_post_sum.sv"


module cim_macro #(
    parameter ROWS  = 64,
    parameter COLS  = 64,
    parameter S_W   = 7,      // adder-tree result width: holds COLS (64 -> 7)
    parameter ACC_W = 16,     // accumulator / S_Accu width (worst case 64 * 255)
    parameter OUT_W = 24,     // result width (worst case 64 * 2^14 .. 8b x 8b signed)
    parameter MAXB  = 8,
    parameter RESET_WEIGHTS = 1   // 1: clear the array on reset (simulation convenience)
)(
    input  wire                       clk,
    input  wire                       rst_n,        // active low

    // ---- configuration -----------------------------------------------------
    input  wire [3:0]                 cfg_in_bits,  // M : 1..8
    input  wire [3:0]                 cfg_w_bits,   // N : 1..8
    input  wire                       cfg_signed,   // 1 = signed (2's complement)

    // ---- weight (SRAM) port: row write + row read ---------------------------
    input  wire                       wr_en,
    input  wire [$clog2(ROWS)-1:0]    wr_row,
    input  wire [COLS-1:0]            wr_data,
    input  wire [$clog2(ROWS)-1:0]    rd_row,
    output wire [COLS-1:0]            rd_data,

    // ---- compute inputs -----------------------------------------------------
    input  wire                       in_valid,
    input  wire [COLS-1:0]            in_bits,      // bit m of each of the COLS inputs
    input  wire                       in_sign,      // first (MSB) bit of a word

    // ---- results ------------------------------------------------------------
    output wire                       out_valid,
    output wire [ROWS*OUT_W-1:0]      out_data
);

    // ------------------------------------------------------------------------
    // Storage array (6T-cell behaviour: plain SRAM row access)
    // ------------------------------------------------------------------------
    reg [COLS-1:0] weights [0:ROWS-1];
    integer ri;

    always @(posedge clk) begin
        if (!rst_n) begin
            if (RESET_WEIGHTS)
                for (ri = 0; ri < ROWS; ri = ri + 1) weights[ri] <= {COLS{1'b0}};
        end else if (wr_en) begin
            weights[wr_row] <= wr_data;
        end
    end
    assign rd_data = weights[rd_row];

    // ------------------------------------------------------------------------
    // Mode decode
    // ------------------------------------------------------------------------
    wire mode_1b = (cfg_in_bits == 4'd1) && (cfg_w_bits == 4'd1);   // XNOR / BNN mode
    wire ctrl    = ~mode_1b;                                        // Ctrl: 1 = AND, 0 = XNOR

    // W_SIGN per row: the MSB row of every existing set is the weight sign row
    reg [ROWS-1:0] wsign;
    integer r, nsets_i;
    always @* begin
        nsets_i = ROWS / ((cfg_w_bits == 0) ? 1 : cfg_w_bits);
        for (r = 0; r < ROWS; r = r + 1)
            wsign[r] = cfg_signed && (cfg_w_bits != 0) &&
                       (r < nsets_i * cfg_w_bits) &&
                       ((r % cfg_w_bits) == (cfg_w_bits - 1));
    end

    // ------------------------------------------------------------------------
    // Stage 0: input latch
    // ------------------------------------------------------------------------
    reg [COLS-1:0] in_r;
    reg            in_sign_r, in_valid_r;

    always @(posedge clk) begin
        if (!rst_n) begin
            in_r       <= {COLS{1'b0}};
            in_sign_r  <= 1'b0;
            in_valid_r <= 1'b0;
        end else begin
            in_r       <= in_bits;
            in_sign_r  <= in_sign;
            in_valid_r <= in_valid;
        end
    end

    // ------------------------------------------------------------------------
    // Bitwise multipliers + adder trees (one per row)  -> S_Row
    // ------------------------------------------------------------------------
    wire [ROWS*S_W-1:0] s_row_flat;

    genvar g;
    generate
        for (g = 0; g < ROWS; g = g + 1) begin : ROW
            wire [COLS-1:0] prod = ctrl ? (in_r &  weights[g])      // AND
                                        : ~(in_r ^ weights[g]);     // XNOR
            cim_adder_tree #(.COLS(COLS), .SUM_W(S_W)) tree (
                .bits(prod),
                .sum (s_row_flat[g*S_W +: S_W])
            );
        end
    endgenerate

    // ------------------------------------------------------------------------
    // Stage 1: S_Row register (+ IN_SIGN / valid synchronisation registers)
    // ------------------------------------------------------------------------
    reg [ROWS*S_W-1:0] s_row_q;
    reg                in_sign_q, in_valid_q;

    always @(posedge clk) begin
        if (!rst_n) begin
            s_row_q    <= {ROWS*S_W{1'b0}};
            in_sign_q  <= 1'b0;
            in_valid_q <= 1'b0;
        end else begin
            s_row_q    <= s_row_flat;
            in_sign_q  <= in_sign_r;
            in_valid_q <= in_valid_r;
        end
    end

    // ------------------------------------------------------------------------
    // Stage 2: accumulators (one per row)
    // ------------------------------------------------------------------------
    wire en2    = in_valid_q & ~mode_1b;
    wire start2 = in_sign_q;

    reg  [3:0] bit_idx_q;                                  // bits already accumulated in this word
    wire [3:0] idx2  = start2 ? 4'd0 : bit_idx_q;
    wire       last2 = en2 && (idx2 == (cfg_in_bits - 4'd1));

    always @(posedge clk) begin
        if (!rst_n)    bit_idx_q <= 4'd0;
        else if (en2)  bit_idx_q <= last2 ? 4'd0 : (idx2 + 4'd1);
    end

    wire [ROWS*ACC_W-1:0] s_accu_flat;

    generate
        for (g = 0; g < ROWS; g = g + 1) begin : ACC
            wire sn = cfg_signed & (in_sign_q ^ wsign[g]);          // SN = IN_SIGN xor W_SIGN
            cim_row_accum #(.S_W(S_W), .ACC_W(ACC_W)) accum (
                .clk   (clk),
                .rst_n (rst_n),
                .en    (en2),
                .start (start2),
                .neg   (sn),
                .s_row (s_row_q[g*S_W +: S_W]),
                .s_accu(s_accu_flat[g*ACC_W +: ACC_W])
            );
        end
    endgenerate

    // ------------------------------------------------------------------------
    // Stage 3: post-sum (S_Accu registers load on the last bit of a word)
    // ------------------------------------------------------------------------
    wire [ROWS*OUT_W-1:0] post_flat;
    reg                   out_valid_ms;

    cim_post_sum #(.ROWS(ROWS), .ACC_W(ACC_W), .OUT_W(OUT_W), .MAXB(MAXB)) post (
        .clk        (clk),
        .rst_n      (rst_n),
        .capture    (last2),
        .w_bits     (cfg_w_bits),
        .s_accu_flat(s_accu_flat),
        .out_flat   (post_flat)
    );

    always @(posedge clk) begin
        if (!rst_n) out_valid_ms <= 1'b0;
        else        out_valid_ms <= last2;
    end

    // ------------------------------------------------------------------------
    // 1b/1b bypass: S_Row straight from the latched input (accumulator and
    // post-sum unused, "clock gated" in the paper)
    // ------------------------------------------------------------------------
    reg [ROWS*OUT_W-1:0] bnn_flat;
    integer b;
    always @* begin
        for (b = 0; b < ROWS; b = b + 1)
            bnn_flat[b*OUT_W +: OUT_W] = {{(OUT_W-S_W){1'b0}}, s_row_flat[b*S_W +: S_W]};
    end

    assign out_data  = mode_1b ? bnn_flat   : post_flat;
    assign out_valid = mode_1b ? in_valid_r : out_valid_ms;

endmodule