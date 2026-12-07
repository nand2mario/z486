//
// DSP Multiplier
// 32x32 signed/unsigned multiplier built from FPGA DSP blocks
//
module dsp_mul (
    input               clk,
    input               reset_n,

    // Control
    input               start,          // Start multiplication
    input        [1:0]  op_size,        // 0=byte, 1=word, 2=dword
    input               is_signed,      // IMUL vs MUL

    // Operands
    input        [31:0] multiplicand,   // MULTMP
    input        [31:0] multiplier,     // TMPB

    // Result - positioned for z486 compatibility
    output reg   [63:0] product,        // Full 64-bit result
    output              done,           // Result valid for this cycle
    output reg          active          // Multiplication in progress (only for 32-bit)
);

    // Unified 17x17 partial-product decomposition across 8-, 16-, and 32-bit
    // signed/unsigned multiplies:
    //   - 8/16-bit signed/unsigned and 32-bit unsigned low half share a_lo17 * b_lo17
    //     (eliminating separate 8-bit and 16-bit DSP multipliers).
    //   - Cross terms a_lo17 * Bhi_s + Ahi_s * b_lo17 map to one Cyclone V
    //     sum-of-two-18x18 DSP block; p_lo_r and p_hi_r pack into a second
    //     dual-18x18 DSP block (2-3 DSP blocks total vs 6 previously).
    logic signed [16:0] a_lo17;
    logic signed [16:0] b_lo17;
    always_comb begin
        case (op_size)
            2'd0: begin
                a_lo17 = is_signed ? {{9{multiplicand[7]}}, multiplicand[7:0]}
                                   : {9'b0, multiplicand[7:0]};
                b_lo17 = is_signed ? {{9{multiplier[7]}}, multiplier[7:0]}
                                   : {9'b0, multiplier[7:0]};
            end
            2'd1: begin
                a_lo17 = is_signed ? {multiplicand[15], multiplicand[15:0]}
                                   : {1'b0, multiplicand[15:0]};
                b_lo17 = is_signed ? {multiplier[15], multiplier[15:0]}
                                   : {1'b0, multiplier[15:0]};
            end
            default: begin
                a_lo17 = {1'b0, multiplicand[15:0]};
                b_lo17 = {1'b0, multiplier[15:0]};
            end
        endcase
    end

    wire signed [16:0] Ahi_s = is_signed ? {multiplicand[31], multiplicand[31:16]}
                                         : {1'b0, multiplicand[31:16]};
    wire signed [16:0] Bhi_s = is_signed ? {multiplier[31], multiplier[31:16]}
                                         : {1'b0, multiplier[31:16]};

    wire signed [33:0] p_lo_comb = a_lo17 * b_lo17;
    wire signed [33:0] p_hi_comb = Ahi_s * Bhi_s;
    wire signed [34:0] mid_comb  = (a_lo17 * Bhi_s) + (Ahi_s * b_lo17);

    reg                cycle_count;
    reg signed [33:0]  p_lo_r;
    reg signed [33:0]  p_hi_r;
    reg signed [34:0]  mid_r;
    reg        [63:0]  acc;

    wire load_partials = start && !cycle_count;

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            p_lo_r <= 34'sd0;
            p_hi_r <= 34'sd0;
            mid_r  <= 35'sd0;
        end else if (load_partials) begin
            p_lo_r <= p_lo_comb;
            p_hi_r <= p_hi_comb;
            mid_r  <= mid_comb;
        end
    end

    // Because 32-bit p_lo_r[31:0] is unsigned in [0, 0xFFFE0001],
    // (p_hi_r << 32) + p_lo_r has zero carry across bit 32 and is pure
    // concatenation {p_hi_r[31:0], p_lo_r[31:0]}; only bits [63:16] need one
    // 48-bit addition with sign-extended mid_r.
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            cycle_count <= 1'b0;
            acc         <= 64'd0;
            active      <= 1'b0;
        end else if (load_partials && op_size == 2'd2) begin
            cycle_count <= 1'b1;
            active      <= 1'b1;
        end else if (cycle_count) begin
            acc         <= {{p_hi_r[31:0], p_lo_r[31:16]} + {{13{mid_r[34]}}, mid_r}, p_lo_r[15:0]};
            cycle_count <= 1'b0;
            active      <= 1'b0;
        end
    end

    reg done_r;
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            done_r <= 1'b0;
        end else begin
            // Done pulses high when:
            // - 8/16-bit: one cycle after start (p_lo_r valid)
            // - 32-bit: one cycle after partial sums are added into acc
            done_r <= (load_partials && op_size != 2'd2) || cycle_count;
        end
    end

    assign done = done_r;

    // The original shift-and-add positions results as:
    //   8-bit:  bits [39:24] contain the 16-bit product (upper in [39:32], lower in [31:24])
    //   16-bit: bits [47:16] contain the 32-bit product (upper in [47:32], lower in [31:16])
    //   32-bit: bits [63:0] contain the 64-bit product (upper in [63:32], lower in [31:0])
    always_comb begin
        case (op_size)
            2'd0:    product = {24'b0, p_lo_r[15:0], 24'b0};
            2'd1:    product = {16'b0, p_lo_r[31:0], 16'b0};
            default: product = acc;
        endcase
    end

endmodule
