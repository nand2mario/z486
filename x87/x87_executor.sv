//
// x87 Executor
// Add, multiply and divide/square root datapaths with shared rounding; transcendental
// operands are classified here and computed by x87_control's programs
//
(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE AREA; -name QII_AUTO_PACKED_REGISTERS NORMAL" *)
module x87_executor
    import x87_pkg::*, x87_ucode_pkg::*;
(
    input  logic                 clk,                // Core/system clock.
    input  logic                 reset,              // Synchronous active-high reset.
    input  logic                 start,              // Launch the selected operation.
    input  x87_exec_op_t         exec_op,            // Conversion/arithmetic operation.
    input  logic           [1:0] integer_size,       // Integer transfer width selector.
    input  logic           [1:0] precision_control,  // x87 PC rounding precision.
    input  logic           [1:0] rounding_mode,      // x87 RC rounding direction.
    input  logic                 quiet_compare,      // Suppress QNaN invalid exception.
    input  logic                 trans_cosine,       // Select cosine instead of sine.
    input  logic                 trans_atan2,        // Select two-operand arctangent.
    input  x87_reg_t             operand,            // Primary numeric operand.
    input  x87_reg_t             operand_b,          // Secondary numeric operand.
    input  logic          [63:0] transfer_in,        // Raw load/conversion input bits.
    output logic                 busy,               // Microsequence is active.
    output logic                 done,               // Operation completed this cycle.
    output logic           [2:0] commit_action,      // Stack/transfer retirement action.
    output x87_reg_t             result,             // Primary numeric result.
    output logic          [63:0] transfer_out,       // Raw store/conversion output bits.
    output logic                 invalid,            // Invalid-operation exception result.
    output logic                 inexact,            // Precision exception result.
    output logic                 divide_by_zero,     // Divide-by-zero exception result.
    output logic                 overflow,           // Overflow exception result.
    output logic                 underflow,          // Underflow exception result.
    output logic                 denormal_operand,   // Denormal-operand exception result.
    output logic                 range_incomplete,   // Transcendental range reduction failed.
    output logic                 rounded_up,         // C1-style rounding-direction result.
    output logic                 compare_unordered,  // Compare result is unordered.
    output logic                 compare_less,       // Primary operand is less.
    output logic                 compare_equal,      // Operands compare equal.
    output logic           [7:0] debug_uaddr         // Current x87 microcode address.
);

logic [7:0] entry;          // Numeric microprogram entry selected by exec_op.
logic [31:0] conditions;    // Registered-state predicates visible to the sequencer.
logic seq_active;           // Numeric microprogram is executing.
logic seq_exec_valid;       // Current control-store word may update executor state.
logic seq_done;             // FINISH pulse, aligned with commit_action.
logic [7:0] uaddr;          // Current numeric microcode address.
x87_uop_t uop;              // Current 64-bit horizontal control word.
x87_uop_t uop_rom;

x87_reg_t result_r;         // Provisional numeric result; never writes stack directly.
logic [63:0] transfer_r;    // Provisional integer/IEEE store payload.
logic [67:0] work_r;        // Shared significand, normalization, and rounding lane.
logic [55:0] add_small_r;   // Exponent-aligned smaller add/sub operand with sticky bit.
logic [5:0] count_r;        // Shared conversion/alignment/iteration counter.
logic [5:0] restore_count_r;
logic guard_r;
logic round_r;
logic sticky_r;
logic input_sign_r;
logic special_r;
logic integral_r;
logic subunit_r;
logic zero_r;
logic shift_left_r;
logic invalid_r;
logic direct_ready_r;
logic shift_right_r;
logic signed [16:0] unbiased_r;
logic signed [16:0] format_exp_r;
logic [14:0] add_exp_r;
logic add_result_sign_r;
logic add_small_sign_r;
logic format_m32;
logic arithmetic_op;
logic effective_b_sign;
logic round_sign;
logic addsub_normalize_more;
logic round_discarded;
logic round_increment;
logic [53:0] rounded_work;
logic [67:0] arithmetic_lhs;
logic [67:0] arithmetic_rhs;
logic arithmetic_subtract;
logic [67:0] arithmetic_result;
logic [1:0] operand_magnitude;
// Keep the raw m80 operand's G/R/S tail until the product is rounded. Dropping
// it first biases BASIC's decimal scaling constants (VAL("5") becomes < 5).
// Binary64 operands have a zero tail and retain their previous result/latency.
logic [55:0] mul_sig_a, mul_sig_b;
logic [111:0] mul_product;  // Assembled 56-by-56 product, including operand GRS.
logic [53:0] mul_p00;
logic [55:0] mul_p01;
logic [55:0] mul_p10;
logic [57:0] mul_p11;
logic [52:0] mul_p01_core, mul_p10_core;
logic [51:0] mul_p11_core;
(* multstyle = "dsp" *) logic [29:0] mul_p01_tail, mul_p10_tail;
(* multstyle = "dsp" *) logic [28:0] mul_p11_cross_a, mul_p11_cross_b;
logic [29:0] mul_p11_cross;
logic [5:0] mul_p11_top;
logic [57:0] mul_p11_r;
logic [28:0] mul_limb1_r;
logic [30:0] mul_limb2_r;
logic [28:0] mul_limb1_sum;
logic [30:0] mul_limb2_sum;
logic [31:0] mul_top_sum;
logic [14:0] mul_exp_r;
logic mul_result_sign_r;
logic mul_low54_nz_r;
// Divide and square root are non-restoring loops on the shared adder: WORK
// holds the partial remainder P, pre-shifted for the next step (2P for divide,
// 4P + the next radicand pair for square root). After a non-negative P the
// adder subtracts the divisor or the trial root {Q, 01}, after a negative one
// it adds the divisor or {Q, 11}; the result bit (P >= 0) is the restoring
// bit and shifts into the add/subtract alignment register (idle during these
// operations). The remainder is never restored: a flag tracks whether the
// restoring remainder is zero.
logic signed [16:0] divsqrt_exp_r;
logic divsqrt_result_sign_r;
logic divsqrt_lead_r;               // Divide: the dividend's significand >= the divisor's.
logic divsqrt_active_r;             // Between prepare and round: the adder subtracts
                                    // the divisor or trial root (a register, not a
                                    // control-store decode, selects it).
logic divsqrt_neg_r;                // The last partial remainder was negative.
logic divsqrt_zero_r;               // The restoring remainder is zero.
logic divsqrt_pair_zero_r;          // The radicand pair in WORK is zero (always, for divide).
logic divsqrt_iterate;
logic divsqrt_next_bit;
logic [1:0] sqrt_next_pair;         // Radicand bits for the next remainder.
logic divsqrt_remainder_nonzero;

assign busy = seq_active;
assign done = seq_done;
assign result = result_r;
assign transfer_out = transfer_r;
assign arithmetic_op = (exec_op == X87_ARITH_ADD) ||
                       (exec_op == X87_ARITH_SUB);
assign effective_b_sign = operand_b.sign ^
                          (exec_op == X87_ARITH_SUB);
assign round_sign = ((exec_op == X87_ARITH_DIV) ||
                     (exec_op == X87_ARITH_SQRT))
                  ? divsqrt_result_sign_r
                  : (exec_op == X87_ARITH_MUL) ? mul_result_sign_r
                  : arithmetic_op ? add_result_sign_r : operand.sign;
// -----------------------------------------------------------------------------
// Stage 2B/3: Fast 3-Stage 56-bit Barrel Shifters (Right & Pure-FF Left + CLZ56)
// -----------------------------------------------------------------------------
// Dedicated 1-Cycle 56-bit DSP-Assisted Barrel Shifters (4 free 18x18 DSP blocks)
// Uses 1 coarse 4:1 mux (0/16/32/48) + 3x 18x16 DSP multipliers per shifter so
// left normalize stays 100% decoupled from uop while reclaiming ~350-450 ALUTs!
// -----------------------------------------------------------------------------
wire        dsp_rsh_is_addsub = (uop.engine == X87_ENGINE_ADDSUB_ALIGN);
wire        dsp_rsh_is_fist   = (exec_op == X87_CONVERT_FIST) && (uop.shift_route == X87_SHIFT_RIGHT) && (uop.count == X87_COUNT_DEC);
wire [55:0] dsp_rsh_in56      = dsp_rsh_is_addsub ? add_small_r : work_r[55:0];
wire [5:0]  dsp_rsh_amt       = (count_r > 6'd55) ? 6'd55 : count_r;

logic [55:0] rsh_s0;
logic        rsh_g0, rsh_st0;
always_comb begin
    case (dsp_rsh_amt[5:4])
        2'd0:    begin rsh_s0 = dsp_rsh_in56;                  rsh_g0 = 1'b0;             rsh_st0 = 1'b0; end
        2'd1:    begin rsh_s0 = {16'd0, dsp_rsh_in56[55:16]};  rsh_g0 = dsp_rsh_in56[15]; rsh_st0 = |dsp_rsh_in56[14:0]; end
        2'd2:    begin rsh_s0 = {32'd0, dsp_rsh_in56[55:32]};  rsh_g0 = dsp_rsh_in56[31]; rsh_st0 = |dsp_rsh_in56[30:0]; end
        default: begin rsh_s0 = {48'd0, dsp_rsh_in56[55:48]};  rsh_g0 = dsp_rsh_in56[47]; rsh_st0 = |dsp_rsh_in56[46:0]; end
    endcase
end
wire [3:0]  rsh_fl4  = 4'd15 - dsp_rsh_amt[3:0];
wire [15:0] rsh_pow2 = 16'd1 << rsh_fl4;
(* multstyle = "dsp" *) wire [33:0] rsh_p0 = rsh_s0[17:0]  * rsh_pow2;
(* multstyle = "dsp" *) wire [33:0] rsh_p1 = rsh_s0[35:18] * rsh_pow2;
(* multstyle = "dsp" *) wire [33:0] rsh_p2 = rsh_s0[53:36] * rsh_pow2;
wire [17:0] rsh_p3 = rsh_s0[55:54] * rsh_pow2;
wire [70:0] rsh_v71 = {rsh_p3[16:0], 54'd0} | {1'b0, rsh_p2, 36'd0} | {19'd0, rsh_p1, 18'd0} | {37'd0, rsh_p0};
wire [55:0] dsp_rsh_res56 = rsh_v71[70:15];
wire        dsp_rsh_guard = (dsp_rsh_amt[3:0] == 4'd0) ? rsh_g0 : rsh_v71[14];
wire        dsp_rsh_stick = (dsp_rsh_amt[3:0] == 4'd0) ? rsh_st0 : ((|rsh_v71[13:0]) || rsh_g0 || rsh_st0);

// Parallel-16b CLZ56 + 3-stage LUT barrel left-shift (avoids slow 7.8ns CLZ->DSP path!)
function automatic logic [3:0] clz16_fn(input logic [15:0] w);
    logic [3:0] c3, c2, c1, c0;
    logic       n3, n2, n1;
    begin
        n3 = |w[15:12]; n2 = |w[11:8]; n1 = |w[7:4];
        c3 = w[15] ? 4'd0  : w[14] ? 4'd1  : w[13] ? 4'd2  : 4'd3;
        c2 = w[11] ? 4'd4  : w[10] ? 4'd5  : w[9]  ? 4'd6  : 4'd7;
        c1 = w[7]  ? 4'd8  : w[6]  ? 4'd9  : w[5]  ? 4'd10 : 4'd11;
        c0 = w[3]  ? 4'd12 : w[2]  ? 4'd13 : w[1]  ? 4'd14 : 4'd15;
        clz16_fn = n3 ? c3 : n2 ? c2 : n1 ? c1 : c0;
    end
endfunction

function automatic logic [5:0] clz56_fn(input logic [55:0] v);
    logic       nz3, nz2, nz1, nz0;
    logic [3:0] c3, c2, c1, c0;
    begin
        nz3 = |v[55:40];
        nz2 = |v[39:24];
        nz1 = |v[23:8];
        nz0 = |v[7:0];
        c3  = clz16_fn(v[55:40]);
        c2  = clz16_fn(v[39:24]);
        c1  = clz16_fn(v[23:8]);
        c0  = clz16_fn({v[7:0], 8'd0});
        if (nz3)      clz56_fn = {2'd0, c3};
        else if (nz2) clz56_fn = {2'd1, c2};
        else if (nz1) clz56_fn = {2'd2, c1};
        else if (nz0) clz56_fn = {2'd3, c0};
        else          clz56_fn = 6'd63;
    end
endfunction

wire        dsp_lsh_is_addsub = (uop.alu_route == X87_ALU_NORMALIZE_ADDSUB);
wire        dsp_lsh_is_fild   = (exec_op == X87_CONVERT_FILD) && (uop.shift_route == X87_SHIFT_LEFT);
wire [5:0]  clz56_work        = clz56_fn(work_r[55:0]);
wire [5:0]  dsp_lsh_amt       = dsp_lsh_is_addsub ? clz56_work : (clz56_work - 6'd3);
logic [55:0] lsh_s0;
always_comb begin
    case (clz56_work[5:4])
        2'd0:    lsh_s0 = work_r[55:0];
        2'd1:    lsh_s0 = {work_r[39:0], 16'd0};
        2'd2:    lsh_s0 = {work_r[23:0], 32'd0};
        default: lsh_s0 = {work_r[7:0],  48'd0};
    endcase
end
wire [15:0] lsh_pow2 = 16'd1 << clz56_work[3:0];
(* multstyle = "dsp" *) wire [33:0] lsh_p0 = lsh_s0[17:0]  * lsh_pow2;
(* multstyle = "dsp" *) wire [33:0] lsh_p1 = lsh_s0[35:18] * lsh_pow2;
(* multstyle = "dsp" *) wire [33:0] lsh_p2 = lsh_s0[53:36] * lsh_pow2;
wire [17:0] lsh_p3 = lsh_s0[55:54] * lsh_pow2;
wire [55:0] dsp_lsh_res56 = {lsh_p3[1:0], 54'd0} | {lsh_p2[19:0], 36'd0} | {5'd0, lsh_p1[32:0], 18'd0} | {23'd0, lsh_p0[32:0]};

assign addsub_normalize_more = 1'b0; // 1-cycle DSP normalize always finishes in 1 cycle!
assign format_m32 = (exec_op == X87_CONVERT_FLD_M32) ||
                    (exec_op == X87_CONVERT_FST_M32);

// pi/4 (0), pi/2 (1), pi (2), 3pi/4 (3), nearest at 53 bits, for FPATAN's
// special operands.
function automatic x87_reg_t trans_pi_multiple(input logic sign, input logic [1:0] which);
    x87_reg_t value;
    value = '0;
    value.sign = sign;
    value.class_id = X87_NORMAL;
    case (which)
        2'd0: begin value.exp = 15'h3ffe; value.sig = 53'h1921fb54442d18; end
        2'd1: begin value.exp = 15'h3fff; value.sig = 53'h1921fb54442d18; end
        2'd2: begin value.exp = 15'h4000; value.sig = 53'h1921fb54442d18; end
        default: begin value.exp = 15'h4000; value.sig = 53'h12d97c7f3321d2; end
    endcase
    return value;
endfunction
assign round_discarded = guard_r || sticky_r;
always_comb begin
    case (rounding_mode)
        2'b00: round_increment = guard_r && (sticky_r || work_r[0]);
        2'b01: round_increment = round_sign && round_discarded;
        2'b10: round_increment = !round_sign && round_discarded;
        default: round_increment = 1'b0;
    endcase
end
logic [52:0] prep_work_c;
logic        prep_guard_c, prep_sticky_c, prep_inc_c;
logic        pack_use_rup_r;
wire         is_prep_round_mul = (uop.alu_route == X87_ALU_PREP_ROUND_MUL);
always_comb begin
    logic [52:0] norm_sig;
    logic        norm_g, norm_r, norm_s, p_sign;
    if (mul_product[111]) begin
        norm_sig = mul_product[111:59];
        norm_g   = mul_product[58];
        norm_r   = mul_product[57];
        norm_s   = (|mul_limb2_r[2:0]) || mul_low54_nz_r;
    end else begin
        norm_sig = mul_product[110:58];
        norm_g   = mul_product[57];
        norm_r   = mul_product[56];
        norm_s   = (|mul_limb2_r[1:0]) || mul_low54_nz_r;
    end
    if (is_prep_round_mul) begin
        p_sign = mul_result_sign_r;
        if (precision_control == 2'b00) begin
            prep_work_c   = {29'h0, norm_sig[52:29]};
            prep_guard_c  = norm_sig[28];
            prep_sticky_c = |norm_sig[27:0] || norm_g || norm_r || norm_s;
        end else begin
            prep_work_c   = norm_sig;
            prep_guard_c  = norm_g;
            prep_sticky_c = norm_r || norm_s;
        end
    end else begin
        p_sign = add_result_sign_r;
        if (precision_control == 2'b00) begin
            prep_work_c   = {29'h0, work_r[55:32]};
            prep_guard_c  = work_r[31];
            prep_sticky_c = |work_r[30:0];
        end else begin
            prep_work_c   = work_r[55:3];
            prep_guard_c  = work_r[2];
            prep_sticky_c = |work_r[1:0];
        end
    end
    case (rounding_mode)
        2'b00:   prep_inc_c = prep_guard_c && (prep_sticky_c || prep_work_c[0]);
        2'b01:   prep_inc_c = p_sign && (prep_guard_c || prep_sticky_c);
        2'b10:   prep_inc_c = !p_sign && (prep_guard_c || prep_sticky_c);
        default: prep_inc_c = 1'b0;
    endcase
end

always_comb begin
    arithmetic_lhs = work_r;
    arithmetic_rhs = {{67{1'b0}}, round_increment};
    arithmetic_subtract = 1'b0;
    if (uop.alu_route == X87_ALU_CALCULATE_ADDSUB) begin
        arithmetic_lhs = {11'h0, 1'b0, work_r[55:0]};
        arithmetic_rhs = {11'h0, 1'b0, add_small_r};
        arithmetic_subtract = add_result_sign_r != add_small_sign_r;
    end
    if (divsqrt_active_r) begin
        arithmetic_rhs = (exec_op == X87_ARITH_SQRT)
                       ? {10'h0, add_small_r, divsqrt_neg_r, 1'b1}
                       : {15'h0, operand_b.sig};
        arithmetic_subtract = !divsqrt_neg_r;
    end
end
assign arithmetic_result = arithmetic_subtract
                         ? arithmetic_lhs - arithmetic_rhs
                         : arithmetic_lhs + arithmetic_rhs;
assign rounded_work = work_r[53:0] + {53'd0, pack_use_rup_r ? rounded_up : round_increment};

assign mul_sig_a = {operand.sig, operand.guard_bit, operand.round_bit, operand.sticky_bit};
assign mul_sig_b = {operand_b.sig, operand_b.guard_bit, operand_b.round_bit, operand_b.sticky_bit};
assign mul_p00 = mul_sig_a[26:0] * mul_sig_b[26:0];
assign mul_p01_core = mul_sig_a[26:0] * mul_sig_b[52:27];
assign mul_p10_core = mul_sig_a[52:27] * mul_sig_b[26:0];
assign mul_p11_core = mul_sig_a[52:27] * mul_sig_b[52:27];
assign mul_p01_tail = mul_sig_a[26:0] * mul_sig_b[55:53];
assign mul_p10_tail = mul_sig_b[26:0] * mul_sig_a[55:53];
assign mul_p11_cross_a = mul_sig_a[52:27] * mul_sig_b[55:53];
assign mul_p11_cross_b = mul_sig_b[52:27] * mul_sig_a[55:53];
assign mul_p11_cross = {1'b0, mul_p11_cross_a} + {1'b0, mul_p11_cross_b};
assign mul_p11_top = mul_sig_a[55:53] * mul_sig_b[55:53];
assign mul_p01 = {3'd0, mul_p01_core} + {mul_p01_tail, 26'd0};
assign mul_p10 = {3'd0, mul_p10_core} + {mul_p10_tail, 26'd0};
assign mul_p11 = {6'd0, mul_p11_core} + {2'd0, mul_p11_cross, 26'd0} +
                  {mul_p11_top, 52'd0};
assign mul_limb1_sum = {2'b0, mul_p00[53:27]} +
                       {2'b0, mul_p01[26:0]} +
                       {2'b0, mul_p10[26:0]};
assign mul_limb2_sum = {2'b0, mul_p01[55:27]} +
                       {2'b0, mul_p10[55:27]} +
                       {4'b0, mul_p11_r[26:0]} +
                       {{29{1'b0}}, mul_limb1_r[28:27]};
assign mul_top_sum = {1'b0, mul_p11_r[57:27]} +
                     {{28{1'b0}}, mul_limb2_r[30:27]};
assign mul_product = {mul_top_sum[30:0],
                      mul_limb2_r[26:0],
                      mul_limb1_r[26:0],
                      mul_p00[26:0]};

assign divsqrt_iterate = (uop.engine == X87_ENGINE_DIV_ITERATE) ||
                         (uop.engine == X87_ENGINE_SQRT_ITERATE);
assign divsqrt_next_bit = !arithmetic_result[67];
// Square root: iteration j (count_r = 56 - j) brings in radicand pair j + 1.
// The radicand is {0, sig} for an odd biased exponent, else {sig, 0}.
always_comb begin
    logic [53:0] radicand;
    logic [5:0] pair;
    radicand = operand.exp[0] ? {1'b0, operand.sig} : {operand.sig, 1'b0};
    pair = 6'd57 - count_r;
    sqrt_next_pair = (pair < 6'd27) ? radicand[6'd53 - {pair[4:0], 1'b0} -: 2] : 2'b00;
end
assign divsqrt_remainder_nonzero = !divsqrt_zero_r;

always_comb begin
    case (exec_op)
        X87_CONVERT_FLD_M32: entry = X87_ENTRY_FLD_M32;
        X87_CONVERT_FLD_M64: entry = X87_ENTRY_FLD_M64;
        X87_CONVERT_FILD:    entry = X87_ENTRY_FILD;
        X87_CONVERT_FST_M32: entry = X87_ENTRY_FST_M32;
        X87_CONVERT_FST_M64: entry = X87_ENTRY_FST_M64;
        X87_CONVERT_FIST:    entry = X87_ENTRY_FIST;
        X87_ARITH_ADD,
        X87_ARITH_SUB:       entry = X87_ENTRY_ADDSUB;
        X87_ARITH_COMPARE:   entry = X87_ENTRY_COMPARE;
        X87_ARITH_MUL:       entry = X87_ENTRY_MUL;
        X87_ARITH_DIV:       entry = X87_ENTRY_DIV;
        X87_ARITH_SQRT:      entry = X87_ENTRY_SQRT;
        X87_ARITH_TRANS:     entry = X87_ENTRY_TRANS;
        default:                entry = X87_ENTRY_FRNDINT;
    endcase

    conditions = '0;
    conditions[X87_COND_TRUE] = 1'b1;
    conditions[X87_COND_SPECIAL] = special_r;
    conditions[X87_COND_INTEGRAL] = integral_r;
    conditions[X87_COND_SUBUNIT] = subunit_r;
    // A divide whose first quotient bit is set has its quotient bits one step early.
    // FIST right-shift and ADDSUB_ALIGN finish in 1 single cycle via 2-DSP barrel shifter!
    conditions[X87_COND_COUNT_MORE] =
        ((uop.engine == X87_ENGINE_DIV_ITERATE) && divsqrt_lead_r)
        ? (count_r > 6'd2) :
        (dsp_rsh_is_fist || dsp_rsh_is_addsub)
        ? 1'b0 : (count_r > 6'd1);
    conditions[X87_COND_TRANSFER_READY] = 1'b1;
    conditions[X87_COND_ZERO] = zero_r;
    conditions[X87_COND_SHIFT_LEFT] = shift_left_r;
    conditions[X87_COND_COUNT_ZERO] = count_r == 6'd0;
    conditions[X87_COND_INVALID] = invalid_r;
    conditions[X87_COND_DIRECT_READY] = direct_ready_r;
    conditions[X87_COND_NORMALIZE_MORE] = dsp_lsh_is_fild ? 1'b0 : !work_r[51];
    conditions[X87_COND_SHIFT_RIGHT] = shift_right_r;
    conditions[X87_COND_SHIFT_RIGHT_MORE] = |work_r[63:54];
    conditions[X87_COND_ADDSUB_NORMALIZE_MORE] =
        addsub_normalize_more;
    conditions[X87_COND_ARITH_DIRECT] =
        is_nan(operand) || is_nan(operand_b) ||
        is_infinity(operand) || is_infinity(operand_b) ||
        is_zero(operand) || is_zero(operand_b);
end

`ifdef X87_ABLATE
// Area measurement only (see x87_control): microcode fields owned by an
// ablated feature decode as HOLD, so synthesis prunes their datapath.
localparam int X87_ABLATE_MASK = `X87_ABLATE;
always_comb begin
    uop = uop_rom;
    if (X87_ABLATE_MASK[4]) begin   // Transcendentals: classification (programs run in x87_control).
        if (uop_rom.classify == X87_CLASSIFY_TRANS) uop.classify = X87_CLASSIFY_HOLD;
    end
    if (X87_ABLATE_MASK[6]) begin   // Divide and square root.
        if (((uop_rom.engine == X87_ENGINE_DIV_ITERATE) || (uop_rom.engine == X87_ENGINE_SQRT_ITERATE)))
            uop.engine = X87_ENGINE_HOLD;
        if (((uop_rom.prepare == X87_PREPARE_DIV) || (uop_rom.prepare == X87_PREPARE_SQRT))) uop.prepare = X87_PREPARE_HOLD;
        if (uop_rom.classify == X87_CLASSIFY_DIVSQRT) uop.classify = X87_CLASSIFY_HOLD;
        if (uop_rom.pack == X87_PACK_PACK_DIVSQRT) uop.pack = X87_PACK_HOLD;
        if (uop_rom.alu_route == X87_ALU_PREP_ROUND_DIVSQRT) uop.alu_route = X87_ALU_HOLD;
    end
    if (X87_ABLATE_MASK[7]) begin   // Multiply.
        if (((uop_rom.engine == X87_ENGINE_MUL_ISSUE) || (uop_rom.engine == X87_ENGINE_MUL_ACCUMULATE)))
            uop.engine = X87_ENGINE_HOLD;
        if (uop_rom.prepare == X87_PREPARE_MUL) uop.prepare = X87_PREPARE_HOLD;
        if (uop_rom.classify == X87_CLASSIFY_MUL) uop.classify = X87_CLASSIFY_HOLD;
        if (uop_rom.pack == X87_PACK_PACK_MUL) uop.pack = X87_PACK_HOLD;
        if (uop_rom.alu_route == X87_ALU_PREP_ROUND_MUL) uop.alu_route = X87_ALU_HOLD;
    end
    if (X87_ABLATE_MASK[8]) begin   // Integer load/store (FILD/FIST).
        if (((uop_rom.prepare == X87_PREPARE_LOAD_FIST) || (uop_rom.prepare == X87_PREPARE_FILD))) uop.prepare = X87_PREPARE_HOLD;
        if (((uop_rom.classify == X87_CLASSIFY_FIST) || (uop_rom.classify == X87_CLASSIFY_FIST_RANGE))) uop.classify = X87_CLASSIFY_HOLD;
        if (((uop_rom.pack == X87_PACK_PACK_FIST) || (uop_rom.pack == X87_PACK_FIST_INVALID) || (uop_rom.pack == X87_PACK_PACK_FILD)))
            uop.pack = X87_PACK_HOLD;
    end
    if (X87_ABLATE_MASK[9]) begin   // m32/m64 real load/store.
        if (((uop_rom.prepare == X87_PREPARE_FST) || (uop_rom.prepare == X87_PREPARE_FLD))) uop.prepare = X87_PREPARE_HOLD;
        if (((uop_rom.pack == X87_PACK_ROUND_PACK_FST) || (uop_rom.pack == X87_PACK_PACK_FST_SPECIAL) || (uop_rom.pack == X87_PACK_PACK_FLD_DENORMAL)))
            uop.pack = X87_PACK_HOLD;
    end
    if (X87_ABLATE_MASK[10]) begin  // FRNDINT.
        if (uop_rom.prepare == X87_PREPARE_LOAD_ROUNDINT) uop.prepare = X87_PREPARE_HOLD;
        if (uop_rom.classify == X87_CLASSIFY_ROUNDINT) uop.classify = X87_CLASSIFY_HOLD;
        if (((uop_rom.pack == X87_PACK_ROUNDINT_SPECIAL) || (uop_rom.pack == X87_PACK_ROUNDINT_SUBUNIT)))
            uop.pack = X87_PACK_HOLD;
    end
    if (X87_ABLATE_MASK[11]) begin  // Add/subtract.
        if (uop_rom.engine == X87_ENGINE_ADDSUB_ALIGN) uop.engine = X87_ENGINE_HOLD;
        if (uop_rom.prepare == X87_PREPARE_ADDSUB) uop.prepare = X87_PREPARE_HOLD;
        if (uop_rom.classify == X87_CLASSIFY_ADDSUB) uop.classify = X87_CLASSIFY_HOLD;
        if (uop_rom.pack == X87_PACK_PACK_ADDSUB) uop.pack = X87_PACK_HOLD;
        if (((uop_rom.alu_route == X87_ALU_CALCULATE_ADDSUB) || (uop_rom.alu_route == X87_ALU_NORMALIZE_ADDSUB) || (uop_rom.alu_route == X87_ALU_PREP_ROUND_ADDSUB)))
            uop.alu_route = X87_ALU_HOLD;
    end
end
`else
assign uop = uop_rom;
`endif

wire [14:0] addsub_exp_diff_c = (operand.exp >= operand_b.exp)
                              ? (operand.exp - operand_b.exp)
                              : (operand_b.exp - operand.exp);
wire seq_skip_next =
    ((uop.prepare == X87_PREPARE_ADDSUB) &&
     ((addsub_exp_diff_c == 15'd0) || (addsub_exp_diff_c >= 15'd56))) ||
    ((uop.alu_route == X87_ALU_NORMALIZE_ADDSUB) &&
     (work_r[56:0] != 57'h0)) ||
    ((uop.prepare == X87_PREPARE_DIV) && !conditions[X87_COND_ARITH_DIRECT]);

x87_sequencer sequencer (
    .clk(clk),
    .reset(reset),
    .start(start),
    .entry(entry),
    .conditions(conditions),
    .skip_next(seq_skip_next),
    .active(seq_active),
    .exec_valid(seq_exec_valid),
    .done(seq_done),
    .uaddr(uaddr),
    .uop(uop_rom)
);

assign debug_uaddr = uaddr;

function automatic logic is_signaling_nan(input x87_reg_t value);
    return (value.class_id == X87_NAN) && !value.sig[51];
endfunction

function automatic x87_reg_t quiet_nan(input x87_reg_t value);
    x87_reg_t quiet;
    begin
        quiet = value;
        quiet.exp = 15'h7fff;
        quiet.sig[52:51] = 2'b11;
        quiet.class_id = X87_NAN;
        return quiet;
    end
endfunction

function automatic logic is_nan(input x87_reg_t value);
    return value.class_id == X87_NAN;
endfunction

function automatic logic is_infinity(input x87_reg_t value);
    return value.class_id == X87_INFINITY;
endfunction

function automatic logic is_zero(input x87_reg_t value);
    return value.class_id == X87_ZERO;
endfunction

function automatic logic is_finite(input x87_reg_t value);
    return (value.class_id == X87_NORMAL) ||
           (value.class_id == X87_DENORMAL);
endfunction

function automatic logic overflow_to_infinity(
    input logic sign,
    input logic [1:0] mode
);
    case (mode)
        2'b00: return 1'b1;
        2'b01: return sign;
        2'b10: return !sign;
        default: return 1'b0;
    endcase
endfunction

// Return 0 for equal magnitudes, 1 for |a| < |b|, and 2 for |a| > |b|.
function automatic logic [1:0] magnitude_relation(
    input x87_reg_t a,
    input x87_reg_t b
);
    logic [55:0] a_ext;
    logic [55:0] b_ext;
    begin
        a_ext = {a.sig, a.guard_bit, a.round_bit, a.sticky_bit};
        b_ext = {b.sig, b.guard_bit, b.round_bit, b.sticky_bit};
        if (is_infinity(a) && !is_infinity(b))
            return 2'd2;
        if (!is_infinity(a) && is_infinity(b))
            return 2'd1;
        if (is_zero(a) && is_zero(b))
            return 2'd0;
        if (a.exp < b.exp)
            return 2'd1;
        if (a.exp > b.exp)
            return 2'd2;
        if (a_ext < b_ext)
            return 2'd1;
        if (a_ext > b_ext)
            return 2'd2;
        return 2'd0;
    end
endfunction

// {unordered, less, equal}; greater is represented by zero.
function automatic logic [2:0] compare_relation(
    input x87_reg_t a,
    input x87_reg_t b,
    input logic [1:0] magnitude
);
    begin
        if (is_nan(a) || is_nan(b) ||
            (a.class_id == X87_EMPTY) || (b.class_id == X87_EMPTY))
            return 3'b100;
        if (is_zero(a) && is_zero(b))
            return 3'b001;
        if (a.sign != b.sign)
            return a.sign ? 3'b010 : 3'b000;
        if (magnitude == 2'd0)
            return 3'b001;
        if (!a.sign)
            return (magnitude == 2'd1) ? 3'b010 : 3'b000;
        return (magnitude == 2'd2) ? 3'b010 : 3'b000;
    end
endfunction

assign operand_magnitude = magnitude_relation(operand, operand_b);

function automatic logic directed_increment(
    input logic sign,
    input logic [1:0] mode,
    input logic discarded
);
    case (mode)
        2'b01: return sign && discarded;
        2'b10: return !sign && discarded;
        default: return 1'b0;
    endcase
endfunction

function automatic logic signed [63:0] sized_integer(
    input logic [63:0] raw,
    input logic [1:0] size
);
    case (size)
        2'd0: return {{48{raw[15]}}, raw[15:0]};
        2'd1: return {{32{raw[31]}}, raw[31:0]};
        default: return raw;
    endcase
endfunction

function automatic logic [63:0] integer_indefinite(input logic [1:0] size);
    case (size)
        2'd0: return 64'h0000_0000_0000_8000;
        2'd1: return 64'h0000_0000_8000_0000;
        default: return 64'h8000_0000_0000_0000;
    endcase
endfunction

// Shared mantissa, format, and retirement bank. This owns the 68-bit work
// register and GRS bits, conversion/normalization state, final result and
// transfer registers, exception outputs, comparisons, and commit action.
always_ff @(posedge clk) begin
    if (reset) begin
        result_r <= x87_empty();
        transfer_r <= 64'h0;
        work_r <= 68'h0;
        count_r <= 6'd0;
        restore_count_r <= 6'd0;
        guard_r <= 1'b0;
        round_r <= 1'b0;
        sticky_r <= 1'b0;
        pack_use_rup_r <= 1'b0;
        input_sign_r <= 1'b0;
        special_r <= 1'b0;
        integral_r <= 1'b0;
        subunit_r <= 1'b0;
        zero_r <= 1'b0;
        shift_left_r <= 1'b0;
        invalid_r <= 1'b0;
        direct_ready_r <= 1'b0;
        shift_right_r <= 1'b0;
        unbiased_r <= 17'sd0;
        format_exp_r <= 17'sd0;
        invalid <= 1'b0;
        inexact <= 1'b0;
        divide_by_zero <= 1'b0;
        overflow <= 1'b0;
        underflow <= 1'b0;
        denormal_operand <= 1'b0;
        range_incomplete <= 1'b0;
        rounded_up <= 1'b0;
        compare_unordered <= 1'b0;
        compare_less <= 1'b0;
        compare_equal <= 1'b0;
        commit_action <= X87_COMMIT_NONE;
    end else begin
        if (start) begin
            invalid <= 1'b0;
            inexact <= 1'b0;
            divide_by_zero <= 1'b0;
            overflow <= 1'b0;
            underflow <= 1'b0;
            denormal_operand <=
                ((exec_op == X87_ARITH_DIV) ||
                 (exec_op == X87_ARITH_SQRT) ||
                 (exec_op == X87_ARITH_TRANS)) &&
                ((operand.class_id == X87_DENORMAL) ||
                 (((exec_op == X87_ARITH_DIV) ||
                   ((exec_op == X87_ARITH_TRANS) && trans_atan2)) &&
                  (operand_b.class_id == X87_DENORMAL)));
            range_incomplete <= 1'b0;
            rounded_up <= 1'b0;
            round_r <= 1'b0;
            pack_use_rup_r <= 1'b0;
            special_r <= 1'b0;
            integral_r <= 1'b0;
            subunit_r <= 1'b0;
            zero_r <= 1'b0;
            shift_left_r <= 1'b0;
            invalid_r <= 1'b0;
            direct_ready_r <= 1'b0;
            shift_right_r <= 1'b0;
            compare_unordered <= 1'b0;
            compare_less <= 1'b0;
            compare_equal <= 1'b0;
                commit_action <= X87_COMMIT_NONE;
        end

        if (seq_exec_valid) begin
            logic [3:0]  work_sel, res_sel;
            logic        res_sign;
            logic [1:0]  res_pi_k;
            x87_reg_t    res_custom;
            logic [63:0] fild_mag_v;

            work_sel   = 4'd0;
            res_sel    = 4'd0;
            res_sign   = 1'b0;
            res_pi_k   = 2'd0;
            res_custom = '0;
            fild_mag_v = 64'd0;

            if (uop.flow == X87_FLOW_FINISH)
                commit_action <= uop.commit;

            // Horizontal resource controls update independently of the
            // remaining legacy operation lane. The generator guarantees that
            // no operation selected in the same word also writes this state.
            case (uop.shift_route)
                X87_SHIFT_LEFT:  work_sel = 4'd1;
                X87_SHIFT_RIGHT: work_sel = 4'd2;
                default: ;
            endcase

            if ((uop.count == X87_COUNT_DEC) &&
                (count_r != 6'd0))
                count_r <= (dsp_rsh_is_fist || dsp_rsh_is_addsub) ? 6'd0 : (count_r - 6'd1);

            if ((uop.grs == X87_GRS_SHIFT) &&
                (uop.shift_route == X87_SHIFT_RIGHT)) begin
                if (uop.count == X87_COUNT_DEC) begin
                    if (dsp_rsh_is_fist) begin
                        guard_r  <= dsp_rsh_guard;
                        sticky_r <= sticky_r || dsp_rsh_stick;
                    end else if (count_r == 6'd1)
                        guard_r <= work_r[0];
                    else
                        sticky_r <= sticky_r || work_r[0];
                end else begin
                    guard_r <= work_r[0];
                    round_r <= guard_r;
                    sticky_r <= sticky_r || round_r;
                end
            end

            case (uop.classify)
                X87_CLASSIFY_ROUNDINT: begin
                    logic signed [16:0] unbiased;
                    unbiased = $signed({2'b00, operand.exp}) - 17'sd16383;
                    unbiased_r <= unbiased;
                    special_r <= (operand.class_id != X87_NORMAL) &&
                                 (operand.class_id != X87_DENORMAL);
                    integral_r <= unbiased >= 17'sd52;
                    subunit_r <= unbiased < 0;
                end

                X87_CLASSIFY_FIST: begin
                    logic signed [16:0] unbiased;
                    unbiased = $signed({2'b00, operand.exp}) - 17'sd16383;
                    unbiased_r <= unbiased;
                    zero_r <= operand.class_id == X87_ZERO;
                    invalid_r <= ((operand.class_id != X87_ZERO) &&
                                  (operand.class_id != X87_NORMAL) &&
                                  (operand.class_id != X87_DENORMAL)) ||
                                 (((operand.class_id == X87_NORMAL) ||
                                   (operand.class_id == X87_DENORMAL)) &&
                                  (unbiased > 17'sd63));
                    shift_left_r <= unbiased > 17'sd52;
                    if (operand.class_id == X87_ZERO)
                        work_sel = 4'd3;
                end

                X87_CLASSIFY_FIST_RANGE: begin
                    logic upper_nonzero;
                    logic range_overflow;
                    upper_nonzero = |work_r[67:64];
                    case (integer_size)
                        2'd0:
                            range_overflow = |work_r[67:16] ||
                                (operand.sign ? work_r[15]
                                                  ? |work_r[14:0]
                                                  : 1'b0
                                                  : work_r[15]);
                        2'd1:
                            range_overflow = |work_r[67:32] ||
                                (operand.sign ? work_r[31]
                                                  ? |work_r[30:0]
                                                  : 1'b0
                                                  : work_r[31]);
                        default:
                            range_overflow = upper_nonzero ||
                                (operand.sign ? work_r[63]
                                                  ? |work_r[62:0]
                                                  : 1'b0
                                                  : work_r[63]);
                    endcase
                    invalid_r <= range_overflow;
                end

                X87_CLASSIFY_ADDSUB: begin
                    logic [2:0] relation;

                    direct_ready_r <= 1'b1;
                    if (exec_op == X87_ARITH_COMPARE) begin
                        relation = compare_relation(operand, operand_b,
                                                    operand_magnitude);
                        compare_unordered <= relation[2];
                        compare_less <= relation[1];
                        compare_equal <= relation[0];
                        invalid <= relation[2] &&
                                   (!quiet_compare ||
                                    is_signaling_nan(operand) ||
                                    is_signaling_nan(operand_b));
                    end else if (is_nan(operand) || is_nan(operand_b)) begin
                        res_sel = is_nan(operand) ? 4'd6 : 4'd8;
                        invalid <= is_signaling_nan(operand) ||
                                   is_signaling_nan(operand_b);
                    end else if (is_infinity(operand) &&
                                 is_infinity(operand_b) &&
                                 (operand.sign != effective_b_sign)) begin
                        res_sel = 4'd1;
                        invalid <= 1'b1;
                    end else if (is_infinity(operand)) begin
                        res_sel = 4'd5;
                    end else if (is_infinity(operand_b)) begin
                        res_sel = 4'd7;
                    end else if (is_zero(operand) && is_zero(operand_b)) begin
                        res_sel  = 4'd2;
                        res_sign = (operand.sign == effective_b_sign)
                                 ? operand.sign : (rounding_mode == 2'b01);
                    end else if (is_zero(operand)) begin
                        res_sel = 4'd7;
                    end else if (is_zero(operand_b)) begin
                        res_sel = 4'd5;
                    end else begin
                        direct_ready_r <= 1'b0;
                    end
                end

                X87_CLASSIFY_MUL: begin
                    direct_ready_r <= 1'b1;
                    if (is_nan(operand) || is_nan(operand_b)) begin
                        res_sel = is_nan(operand) ? 4'd6 : 4'd8;
                        invalid <= is_signaling_nan(operand) ||
                                   is_signaling_nan(operand_b);
                    end else if ((is_infinity(operand) && is_zero(operand_b)) ||
                                 (is_zero(operand) && is_infinity(operand_b))) begin
                        res_sel = 4'd1;
                        invalid <= 1'b1;
                    end else if (is_infinity(operand) ||
                                 is_infinity(operand_b)) begin
                        res_sel  = 4'd3;
                        res_sign = operand.sign ^ operand_b.sign;
                    end else if (is_zero(operand) || is_zero(operand_b)) begin
                        res_sel  = 4'd2;
                        res_sign = operand.sign ^ operand_b.sign;
                    end else begin
                        direct_ready_r <= 1'b0;
                    end
                end

                X87_CLASSIFY_DIVSQRT: begin
                    logic square_root;

                    square_root = exec_op == X87_ARITH_SQRT;
                    direct_ready_r <= 1'b1;
                    if (is_nan(operand) ||
                        (!square_root && is_nan(operand_b))) begin
                        res_sel = is_nan(operand) ? 4'd6 : 4'd8;
                        invalid <= is_signaling_nan(operand) ||
                                   (!square_root &&
                                    is_signaling_nan(operand_b));
                    end else if (square_root) begin
                        if (operand.sign && !is_zero(operand)) begin
                            res_sel = 4'd1;
                            invalid <= 1'b1;
                        end else if (is_infinity(operand) ||
                                     is_zero(operand)) begin
                            res_sel = 4'd5;
                        end else begin
                            direct_ready_r <= 1'b0;
                        end
                    end else if ((is_zero(operand) && is_zero(operand_b)) ||
                                 (is_infinity(operand) &&
                                  is_infinity(operand_b))) begin
                        res_sel = 4'd1;
                        invalid <= 1'b1;
                    end else if (is_zero(operand_b)) begin
                        res_sel  = 4'd3;
                        res_sign = operand.sign ^ operand_b.sign;
                        divide_by_zero <= is_finite(operand);
                    end else if (is_infinity(operand)) begin
                        res_sel  = 4'd3;
                        res_sign = operand.sign ^ operand_b.sign;
                    end else if (is_zero(operand) ||
                                 is_infinity(operand_b)) begin
                        res_sel  = 4'd2;
                        res_sign = operand.sign ^ operand_b.sign;
                    end else begin
                        direct_ready_r <= 1'b0;
                    end
                end

                X87_CLASSIFY_TRANS: begin
                    logic signed [16:0] unbiased_exp;

                    // Special and out-of-range operands commit directly; a
                    // finite operand finishes with no commit and x87_control
                    // runs its program (x87_poly_rom.svh).
                    unbiased_exp = $signed({2'b00, operand.exp}) -
                                   17'sd16383;
                    direct_ready_r <= 1'b1;

                    // FPATAN's special results (multiples of pi/4) are the
                    // nearest 53-bit values; y's sign.
                    if (trans_atan2 &&
                        (is_nan(operand) || is_nan(operand_b))) begin
                        res_sel = is_nan(operand) ? 4'd6 : 4'd8;
                        invalid <= is_signaling_nan(operand) ||
                                   is_signaling_nan(operand_b);
                    end else if (trans_atan2 &&
                                 ((operand.class_id == X87_EMPTY) ||
                                  (operand_b.class_id == X87_EMPTY))) begin
                        res_sel = 4'd1;
                        invalid <= 1'b1;
                    end else if (trans_atan2 && is_zero(operand)) begin
                        if (operand_b.sign) begin
                            inexact  <= 1'b1;
                            res_sel  = 4'd9;
                            res_sign = operand.sign;
                            res_pi_k = 2'd2;
                        end else begin
                            res_sel  = 4'd2;
                            res_sign = operand.sign;
                        end
                    end else if (trans_atan2 && is_zero(operand_b)) begin
                        inexact  <= 1'b1;
                        res_sel  = 4'd9;
                        res_sign = operand.sign;
                        res_pi_k = 2'd1;
                    end else if (trans_atan2 && is_infinity(operand) &&
                                 is_infinity(operand_b)) begin
                        inexact  <= 1'b1;
                        res_sel  = 4'd9;
                        res_sign = operand.sign;
                        res_pi_k = operand_b.sign ? 2'd3 : 2'd0;
                    end else if (trans_atan2 && is_infinity(operand)) begin
                        inexact  <= 1'b1;
                        res_sel  = 4'd9;
                        res_sign = operand.sign;
                        res_pi_k = 2'd1;
                    end else if (trans_atan2 && is_infinity(operand_b)) begin
                        if (operand_b.sign) begin
                            inexact  <= 1'b1;
                            res_sel  = 4'd9;
                            res_sign = operand.sign;
                            res_pi_k = 2'd2;
                        end else begin
                            res_sel  = 4'd2;
                            res_sign = operand.sign;
                        end
                    end else if (trans_atan2) begin
                        direct_ready_r <= 1'b0;
                    end else if (is_nan(operand)) begin
                        res_sel = 4'd6;
                        invalid <= is_signaling_nan(operand);
                    end else if (is_infinity(operand) ||
                                 (operand.class_id == X87_EMPTY)) begin
                        res_sel = 4'd1;
                        invalid <= 1'b1;
                    end else if (is_zero(operand)) begin
                        res_sel = trans_cosine ? 4'd4 : 4'd5;
                    end else if (unbiased_exp >= 17'sd63) begin
                        res_sel = 4'd5;
                        range_incomplete <= 1'b1;
                    end else if (unbiased_exp <= -17'sd27) begin
                        res_sel = trans_cosine ? 4'd4 : 4'd5;
                        inexact <= 1'b1;
                    end else begin
                        direct_ready_r <= 1'b0;
                    end
                end

                default: ;
            endcase

            case (uop.engine)
                X87_ENGINE_DIV_ITERATE,
                X87_ENGINE_SQRT_ITERATE:
                    work_sel = 4'd4;
                default: ;
            endcase

            case (uop.alu_route)
                X87_ALU_ROUND: begin
                    work_sel = 4'd5;
                    inexact <= round_discarded;
                    rounded_up <= round_increment;
                    pack_use_rup_r <= 1'b0;
                end

                X87_ALU_CALCULATE_ADDSUB:
                    work_sel = 4'd5;

                X87_ALU_NORMALIZE_ADDSUB: begin
                    if (work_r[56:0] == 57'h0) begin
                        res_sel  = 4'd2;
                        res_sign = (rounding_mode == 2'b01);
                        direct_ready_r <= 1'b1;
                    end else if (work_r[56]) begin
                        work_sel = 4'd6;
                    end else if (!work_r[55]) begin
                        work_sel = 4'd1;
                    end
                end

                X87_ALU_PREP_ROUND_ADDSUB,
                X87_ALU_PREP_ROUND_MUL: begin
                    if (uop.alu_route == X87_ALU_PREP_ROUND_MUL) round_r <= 1'b0;
                    work_sel       = 4'd14;
                    guard_r        <= prep_guard_c;
                    sticky_r       <= prep_sticky_c;
                    inexact        <= prep_guard_c || prep_sticky_c;
                    rounded_up     <= prep_inc_c;
                    pack_use_rup_r <= 1'b1;
                end

                X87_ALU_PREP_ROUND_DIVSQRT: begin
                    round_r        <= 1'b0;
                    pack_use_rup_r <= 1'b0;
                    work_sel = 4'd7;
                    if (precision_control == 2'b00) begin
                        if (exec_op == X87_ARITH_DIV) begin
                            guard_r <= add_small_r[0];
                            sticky_r <= divsqrt_remainder_nonzero;
                        end else begin
                            guard_r <= add_small_r[31];
                            sticky_r <= |add_small_r[30:0] ||
                                        divsqrt_remainder_nonzero;
                        end
                    end else begin
                        guard_r <= add_small_r[2];
                        sticky_r <= |add_small_r[1:0] ||
                                    divsqrt_remainder_nonzero;
                    end
                end

                default: ;
            endcase

            case (uop.pack)
                X87_PACK_PACK_INTERNAL: begin
                    res_sel             = 4'd10;
                    res_custom.sign     = operand.sign;
                    res_custom.exp      = work_r[53] ? (operand.exp + 15'd1) : operand.exp;
                    res_custom.sig      = work_r[53] ? {1'b1, 52'h0} : work_r[52:0];
                    res_custom.class_id = X87_NORMAL;
                end

                X87_PACK_COPY_A:
                    res_sel = 4'd5;

                X87_PACK_ROUNDINT_SPECIAL: begin
                    if (operand.class_id == X87_NAN) begin
                        res_sel = 4'd6;
                        invalid <= is_signaling_nan(operand);
                    end else if ((operand.class_id == X87_INFINITY) ||
                                 (operand.class_id == X87_ZERO)) begin
                        res_sel = 4'd5;
                    end else begin
                        res_sel = 4'd1;
                        invalid <= 1'b1;
                    end
                end

                X87_PACK_ROUNDINT_SUBUNIT: begin
                    logic above_half;
                    logic increment_to_one;
                    above_half = |operand.sig[51:0] || operand.guard_bit ||
                                 operand.round_bit || operand.sticky_bit;
                    increment_to_one = directed_increment(
                        operand.sign, rounding_mode, 1'b1);
                    if (rounding_mode == 2'b00)
                        increment_to_one =
                            (unbiased_r == -17'sd1) && above_half;
                    res_sel    = increment_to_one ? 4'd4 : 4'd2;
                    res_sign   = operand.sign;
                    inexact    <= 1'b1;
                    rounded_up <= increment_to_one;
                end

                X87_PACK_PACK_FIST: begin
                    logic [63:0] magnitude;
                    logic [63:0] signed_result;
                    magnitude = work_r[63:0];
                    signed_result = operand.sign ? (~magnitude + 64'd1)
                                                 : magnitude;
                    case (integer_size)
                        2'd0: transfer_r <= {48'h0, signed_result[15:0]};
                        2'd1: transfer_r <= {32'h0, signed_result[31:0]};
                        default: transfer_r <= signed_result;
                    endcase
                end

                X87_PACK_FIST_INVALID: begin
                    transfer_r <= integer_indefinite(integer_size);
                    invalid <= 1'b1;
                    // Invalid conversion takes precedence over precision.
                    inexact <= 1'b0;
                    rounded_up <= 1'b0;
                end

                X87_PACK_ROUND_PACK_FST: begin
                    logic signed [16:0] packed_exp;
                    inexact <= round_discarded;
                    rounded_up <= round_increment;
                    if (format_m32) begin
                        if (format_exp_r <= 0) begin
                            underflow <= round_discarded;
                            transfer_r <= rounded_work[23]
                                ? {32'h0, operand.sign, 8'h01, 23'h0}
                                : {32'h0, operand.sign, 8'h00,
                                   rounded_work[22:0]};
                        end else begin
                            packed_exp = format_exp_r +
                                         (rounded_work[24] ? 17'sd1 : 17'sd0);
                            if (packed_exp >= 17'sd255) begin
                                overflow <= 1'b1;
                                inexact <= 1'b1;
                                transfer_r <= overflow_to_infinity(
                                    operand.sign, rounding_mode)
                                    ? {32'h0, operand.sign, 8'hff, 23'h0}
                                    : {32'h0, operand.sign, 8'hfe, 23'h7fffff};
                            end else if (rounded_work[24])
                                transfer_r <= {32'h0, operand.sign,
                                               packed_exp[7:0],
                                               rounded_work[23:1]};
                            else
                                transfer_r <= {32'h0, operand.sign,
                                               packed_exp[7:0],
                                               rounded_work[22:0]};
                        end
                    end else begin
                        if (format_exp_r <= 0) begin
                            underflow <= round_discarded;
                            transfer_r <= rounded_work[52]
                                ? {operand.sign, 11'h001, 52'h0}
                                : {operand.sign, 11'h000,
                                   rounded_work[51:0]};
                        end else begin
                            packed_exp = format_exp_r +
                                         (rounded_work[53] ? 17'sd1 : 17'sd0);
                            if (packed_exp >= 17'sd2047) begin
                                overflow <= 1'b1;
                                inexact <= 1'b1;
                                transfer_r <= overflow_to_infinity(
                                    operand.sign, rounding_mode)
                                    ? {operand.sign, 11'h7ff, 52'h0}
                                    : {operand.sign, 11'h7fe,
                                       52'hf_ffff_ffff_ffff};
                            end else if (rounded_work[53])
                                transfer_r <= {operand.sign,
                                               packed_exp[10:0],
                                               rounded_work[52:1]};
                            else
                                transfer_r <= {operand.sign,
                                               packed_exp[10:0],
                                               rounded_work[51:0]};
                        end
                    end
                end

                X87_PACK_PACK_FST_SPECIAL: begin
                    if (format_m32) begin
                        case (operand.class_id)
                            X87_ZERO:
                                transfer_r <= {32'h0, operand.sign, 31'h0};
                            X87_INFINITY:
                                transfer_r <= {32'h0, operand.sign,
                                               8'hff, 23'h0};
                            X87_NAN:
                                begin
                                    transfer_r <= {32'h0, operand.sign,
                                                   8'hff, 1'b1,
                                                   operand.sig[50:29]};
                                    invalid <= is_signaling_nan(operand);
                                end
                            default:
                                transfer_r <= 64'h0000_0000_ffc0_0000;
                        endcase
                    end else begin
                        case (operand.class_id)
                            X87_ZERO:
                                transfer_r <= {operand.sign, 63'h0};
                            X87_INFINITY:
                                transfer_r <= {operand.sign, 11'h7ff, 52'h0};
                            X87_NAN:
                                begin
                                    transfer_r <= {operand.sign, 11'h7ff,
                                                   1'b1, operand.sig[50:0]};
                                    invalid <= is_signaling_nan(operand);
                                end
                            default:
                                transfer_r <= 64'hfff8_0000_0000_0000;
                        endcase
                    end
                end

                X87_PACK_PACK_FLD_DENORMAL: begin
                    res_sel             = 4'd10;
                    res_custom.sign     = format_m32 ? transfer_in[31] : transfer_in[63];
                    res_custom.exp      = format_exp_r[14:0];
                    res_custom.sig      = work_r[52:0];
                    res_custom.class_id = X87_DENORMAL;
                end

                X87_PACK_PACK_FILD: begin
                    res_sel               = 4'd10;
                    res_custom.sign       = input_sign_r;
                    res_custom.exp        = format_exp_r[14:0];
                    res_custom.sig        = work_r[52:0];
                    res_custom.guard_bit  = guard_r;
                    res_custom.round_bit  = round_r;
                    res_custom.sticky_bit = sticky_r;
                    res_custom.class_id   = X87_NORMAL;
                end

                X87_PACK_PACK_ADDSUB,
                X87_PACK_PACK_MUL,
                X87_PACK_PACK_DIVSQRT: begin
                    logic               rounded_carry, p_sgn;
                    logic signed [17:0] base_exp, rounded_exp;
                    logic [53:0]        pack_w;
                    logic [52:0]        norm_sig;

                    pack_w        = pack_use_rup_r ? rounded_work : work_r[53:0];
                    rounded_carry = (precision_control == 2'b00) ? pack_w[24] : pack_w[53];
                    norm_sig      = (precision_control == 2'b00)
                                  ? (pack_w[24] ? {1'b1, 52'h0} : {pack_w[23:0], 29'h0})
                                  : (pack_w[53] ? {1'b1, 52'h0} : pack_w[52:0]);
                    if (uop.pack == X87_PACK_PACK_ADDSUB) begin
                        p_sgn    = add_result_sign_r;
                        base_exp = $signed({3'b000, add_exp_r});
                    end else if (uop.pack == X87_PACK_PACK_MUL) begin
                        p_sgn    = mul_result_sign_r;
                        base_exp = $signed({3'b000, mul_exp_r});
                    end else begin
                        p_sgn    = divsqrt_result_sign_r;
                        base_exp = $signed({divsqrt_exp_r[16], divsqrt_exp_r});
                        inexact <= round_discarded;
                    end
                    rounded_exp = base_exp + $signed({17'h0, rounded_carry});

                    if ((uop.pack == X87_PACK_PACK_DIVSQRT) && (rounded_exp >= 18'sd32767)) begin
                        overflow <= 1'b1;
                        inexact  <= 1'b1;
                        if (overflow_to_infinity(p_sgn, rounding_mode)) begin
                            res_sel  = 4'd3;
                            res_sign = p_sgn;
                        end else begin
                            res_sel             = 4'd10;
                            res_custom.sign     = p_sgn;
                            res_custom.exp      = 15'h7ffe;
                            res_custom.sig      = {53{1'b1}};
                            res_custom.class_id = X87_NORMAL;
                        end
                    end else if ((uop.pack == X87_PACK_PACK_DIVSQRT) && (rounded_exp <= 0)) begin
                        res_sel   = 4'd2;
                        res_sign  = p_sgn;
                        underflow <= 1'b1;
                        inexact   <= 1'b1;
                    end else begin
                        res_sel             = 4'd10;
                        res_custom.sign     = p_sgn;
                        res_custom.exp      = rounded_exp[14:0];
                        res_custom.sig      = norm_sig;
                        res_custom.class_id = X87_NORMAL;
                    end
                end

                default: ;
            endcase

            case (uop.prepare)
                X87_PREPARE_LOAD_ROUNDINT: begin
                    count_r <= 6'(17'sd52 - unbiased_r);
                    restore_count_r <= 6'(17'sd52 - unbiased_r);
                    work_sel = 4'd8;
                    guard_r <= 1'b0;
                    sticky_r <= operand.guard_bit || operand.round_bit ||
                                operand.sticky_bit;
                end

                X87_PREPARE_LOAD_FIST: begin
                    logic signed [16:0] shift_count;
                    work_sel = 4'd8;
                    if (unbiased_r > 17'sd52) begin
                        shift_count = unbiased_r - 17'sd52;
                        count_r <= (shift_count > 17'sd63) ? 6'd63
                                                          : 6'(shift_count);
                        guard_r <= operand.guard_bit;
                        sticky_r <= operand.round_bit ||
                                    operand.sticky_bit;
                    end else begin
                        // Reuse the existing 4/1-bit right-shift loop (0x37).
                        shift_count = 17'sd52 - unbiased_r;
                        count_r <= (shift_count > 17'sd54) ? 6'd54 : 6'(shift_count);
                        guard_r <= 1'b0;
                        sticky_r <= operand.guard_bit ||
                                    operand.round_bit ||
                                    operand.sticky_bit;
                    end
                end

                X87_PREPARE_FST: begin
                    logic signed [16:0] format_exp;
                    logic signed [16:0] shift_count;
                    format_exp = $signed({2'b00, operand.exp}) -
                                 (format_m32 ? 17'sd16256 : 17'sd15360);
                    format_exp_r <= format_exp;
                    special_r <= (operand.class_id != X87_NORMAL) &&
                                 (operand.class_id != X87_DENORMAL);
                    if (format_m32 && (format_exp > 0)) begin
                        work_sel = 4'd9;
                        count_r <= 6'd0;
                        guard_r <= operand.sig[28];
                        round_r <= 1'b0;
                        sticky_r <= |operand.sig[27:0] ||
                                    operand.guard_bit ||
                                    operand.round_bit ||
                                    operand.sticky_bit;
                    end else if (!format_m32 && (format_exp > 0)) begin
                        work_sel = 4'd8;
                        count_r <= 6'd0;
                        guard_r <= operand.guard_bit;
                        round_r <= 1'b0;
                        sticky_r <= operand.round_bit ||
                                    operand.sticky_bit;
                    end else begin
                        work_sel = 4'd8;
                        shift_count = (format_m32 ? 17'sd30 : 17'sd1) -
                                      format_exp;
                        count_r <= (shift_count > 17'sd54) ? 6'd54
                                                          : 6'(shift_count);
                        guard_r <= 1'b0;
                        round_r <= 1'b0;
                        sticky_r <= operand.guard_bit ||
                                    operand.round_bit ||
                                    operand.sticky_bit;
                    end
                end

                X87_PREPARE_FLD: begin
                    res_sel        = 4'd10;
                    direct_ready_r <= 1'b1;
                    if (format_m32) begin
                        res_custom.sign = transfer_in[31];
                        if (transfer_in[30:23] == 8'h00) begin
                            if (transfer_in[22:0] == 23'h0) begin
                                res_custom.class_id = X87_ZERO;
                            end else begin
                                work_sel = 4'd10;
                                format_exp_r <= 17'sd16286;
                                direct_ready_r <= 1'b0;
                            end
                        end else if (transfer_in[30:23] == 8'hff) begin
                            res_custom.exp = 15'h7fff;
                            res_custom.sig = {
                                1'b1,
                                transfer_in[22] || |transfer_in[21:0],
                                transfer_in[21:0], 29'h0};
                            res_custom.class_id = (transfer_in[22:0] == 23'h0)
                                                ? X87_INFINITY : X87_NAN;
                            invalid <= (transfer_in[22:0] != 23'h0) &&
                                       !transfer_in[22];
                        end else begin
                            res_custom.exp = {7'h0, transfer_in[30:23]} + 15'd16256;
                            res_custom.sig = {1'b1, transfer_in[22:0], 29'h0};
                            res_custom.class_id = X87_NORMAL;
                        end
                    end else begin
                        res_custom.sign = transfer_in[63];
                        if (transfer_in[62:52] == 11'h000) begin
                            if (transfer_in[51:0] == 52'h0) begin
                                res_custom.class_id = X87_ZERO;
                            end else begin
                                work_sel = 4'd10;
                                format_exp_r <= 17'sd15361;
                                direct_ready_r <= 1'b0;
                            end
                        end else if (transfer_in[62:52] == 11'h7ff) begin
                            res_custom.exp = 15'h7fff;
                            res_custom.sig = {
                                1'b1,
                                transfer_in[51] || |transfer_in[50:0],
                                transfer_in[50:0]};
                            res_custom.class_id = (transfer_in[51:0] == 52'h0)
                                                ? X87_INFINITY : X87_NAN;
                            invalid <= (transfer_in[51:0] != 52'h0) &&
                                       !transfer_in[51];
                        end else begin
                            res_custom.exp = {4'h0, transfer_in[62:52]} + 15'd15360;
                            res_custom.sig = {1'b1, transfer_in[51:0]};
                            res_custom.class_id = X87_NORMAL;
                        end
                    end
                end

                X87_PREPARE_FILD: begin
                    logic signed [63:0] signed_input;
                    logic [63:0] magnitude;
                    signed_input = sized_integer(transfer_in, integer_size);
                    magnitude = signed_input[63] ? (~signed_input + 64'd1)
                                                 : signed_input;
                    fild_mag_v = magnitude;
                    res_sel = 4'd2;
                    res_sign = 1'b0;
                    direct_ready_r <= signed_input == 0;
                    shift_right_r <= |magnitude[63:53];
                    shift_left_r <= (magnitude != 0) && !(|magnitude[63:52]);
                    work_sel = 4'd11;
                    format_exp_r <= 17'sd16435;
                    guard_r <= 1'b0;
                    round_r <= 1'b0;
                    sticky_r <= 1'b0;
                    zero_r <= signed_input == 0;
                    input_sign_r <= signed_input[63];
                end

                default: begin end
            endcase

            case (uop.state)
                X87_STATE_RESTORE_COUNT:
                    count_r <= restore_count_r;

                X87_STATE_FORMAT_EXP_DEC: begin
                    format_exp_r <= format_exp_r - (dsp_lsh_is_fild ? {11'd0, dsp_lsh_amt} : 17'sd1);
                end

                X87_STATE_FORMAT_EXP_INC: begin
                    format_exp_r <= format_exp_r + 17'sd1;
                end

                default: begin end
            endcase

            case (uop.prepare)
                X87_PREPARE_ADDSUB: begin
                    logic [14:0] exponent_delta;
                    work_sel = 4'd12;
                    if (operand_magnitude != 2'd1) begin
                        exponent_delta = operand.exp - operand_b.exp;
                    end else begin
                        exponent_delta = operand_b.exp - operand.exp;
                    end
                    if (exponent_delta >= 15'd56) begin
                        count_r <= 6'd0;
                    end else begin
                        count_r <= exponent_delta[5:0];
                    end
                end

                X87_PREPARE_MUL: begin
                    count_r <= 6'd2;
                end

                X87_PREPARE_DIV: begin
                    count_r <= (precision_control == 2'b00) ? 6'd26 : 6'd57;
                    work_sel = 4'd8;
                end

                X87_PREPARE_SQRT: begin
                    count_r <= 6'd56;
                    work_sel = 4'd13;
                end

                default: begin end
            endcase

            case (work_sel)
                4'd1:  work_r <= dsp_lsh_is_addsub ? {12'd0, dsp_lsh_res56} :
                                 dsp_lsh_is_fild   ? {15'd0, dsp_lsh_res56[55:3]} :
                                                     (work_r << 1);
                4'd2:  work_r <= dsp_rsh_is_fist   ? {12'd0, dsp_rsh_res56} : (work_r >> 1);
                4'd3:  work_r <= 68'h0;
                4'd4:  work_r <= (uop.engine == X87_ENGINE_DIV_ITERATE)
                               ? (arithmetic_result << 1)
                               : {arithmetic_result[65:0], sqrt_next_pair};
                4'd5:  work_r <= arithmetic_result;
                4'd6:  work_r <= {11'h0, 1'b0, work_r[56:2], work_r[1] | work_r[0]};
                4'd7:  work_r <= (precision_control == 2'b00)
                               ? ((exec_op == X87_ARITH_DIV) ? {44'h0, add_small_r[24:1]} : {44'h0, add_small_r[55:32]})
                               : {15'h0, add_small_r[55:3]};
                4'd8:  work_r <= {15'h0, operand.sig};
                4'd9:  work_r <= {44'h0, operand.sig[52:29]};
                4'd10: work_r <= format_m32 ? {45'h0, transfer_in[22:0]} : {16'h0, transfer_in[51:0]};
                4'd11: work_r <= {4'h0, fild_mag_v};
                4'd12: work_r <= {12'h0, (operand_magnitude != 2'd1)
                                       ? {operand.sig, operand.guard_bit, operand.round_bit, operand.sticky_bit}
                                       : {operand_b.sig, operand_b.guard_bit, operand_b.round_bit, operand_b.sticky_bit}};
                4'd13: work_r <= {66'h0, operand.exp[0] ? {1'b0, operand.sig[52]} : operand.sig[52:51]};
                4'd14: work_r <= {15'h0, prep_work_c};
                default: ;
            endcase

            case (res_sel)
                4'd1:  result_r <= x87_indefinite();
                4'd2:  result_r <= x87_zero(res_sign);
                4'd3:  result_r <= x87_infinity(res_sign);
                4'd4: begin
                    x87_reg_t one_v;
                    one_v      = x87_one();
                    one_v.sign = res_sign;
                    result_r   <= one_v;
                end
                4'd5:  result_r <= operand;
                4'd6:  result_r <= quiet_nan(operand);
                4'd7: begin
                    x87_reg_t eb_v;
                    eb_v      = operand_b;
                    eb_v.sign = effective_b_sign;
                    result_r  <= eb_v;
                end
                4'd8:  result_r <= quiet_nan(operand_b);
                4'd9:  result_r <= trans_pi_multiple(res_sign, res_pi_k);
                4'd10: result_r <= res_custom;
                default: ;
            endcase
        end
    end
end

// Add/subtract alignment bank. It tracks the smaller significand and the
// exponent/sign associated with the shared 68-bit mantissa work register.
always_ff @(posedge clk) begin
    if (reset) begin
        add_small_r <= 56'h0;
        add_exp_r <= 15'h0;
        add_result_sign_r <= 1'b0;
        add_small_sign_r <= 1'b0;
    end else if (seq_exec_valid) begin
        if ((uop.engine == X87_ENGINE_ADDSUB_ALIGN) &&
            (count_r != 6'd0)) begin
            add_small_r <= {dsp_rsh_res56[55:1], dsp_rsh_res56[0] | dsp_rsh_guard | dsp_rsh_stick};
        end

        if (uop.alu_route == X87_ALU_NORMALIZE_ADDSUB) begin
            if ((work_r[56:0] != 57'h0) && work_r[56])
                add_exp_r <= add_exp_r + 15'd1;
            else if ((work_r[56:0] != 57'h0) && !work_r[55])
                add_exp_r <= add_exp_r - {9'd0, dsp_lsh_amt};
        end

        if (divsqrt_iterate)
            add_small_r <= {add_small_r[54:0], divsqrt_next_bit};
        if ((uop.prepare == X87_PREPARE_DIV) || (uop.prepare == X87_PREPARE_SQRT))
            add_small_r <= 56'h0;

        if (uop.prepare == X87_PREPARE_ADDSUB) begin
            logic [55:0] a_extended;
            logic [55:0] b_extended;
            logic [14:0] exponent_delta;

            a_extended = {operand.sig, operand.guard_bit,
                          operand.round_bit, operand.sticky_bit};
            b_extended = {operand_b.sig, operand_b.guard_bit,
                          operand_b.round_bit, operand_b.sticky_bit};
            if (operand_magnitude != 2'd1) begin
                add_small_r <= b_extended;
                add_result_sign_r <= operand.sign;
                add_small_sign_r <= effective_b_sign;
                add_exp_r <= operand.exp;
                exponent_delta = operand.exp - operand_b.exp;
            end else begin
                add_small_r <= a_extended;
                add_result_sign_r <= effective_b_sign;
                add_small_sign_r <= operand.sign;
                add_exp_r <= operand_b.exp;
                exponent_delta = operand_b.exp - operand.exp;
            end
            if (exponent_delta >= 15'd56)
                add_small_r <= 56'h1;
        end
    end
end

// Divide/square-root exponent and sign. The divide exponent assumes the
// quotient's leading one in its second bit (57 steps); when the first step
// finds the dividend's significand >= the divisor's, the loop ends a step
// early and the round step raises the exponent by one.
always_ff @(posedge clk) begin
    if (reset) begin
        divsqrt_exp_r <= 17'sd0;
        divsqrt_result_sign_r <= 1'b0;
        divsqrt_lead_r <= 1'b0;
        divsqrt_active_r <= 1'b0;
        divsqrt_neg_r <= 1'b0;
        divsqrt_zero_r <= 1'b0;
        divsqrt_pair_zero_r <= 1'b0;
    end else begin
        if (start)
            divsqrt_active_r <= 1'b0;
        if (seq_exec_valid) begin
            if ((uop.prepare == X87_PREPARE_DIV) ||
                (uop.prepare == X87_PREPARE_SQRT)) begin
                divsqrt_active_r <= 1'b1;
                divsqrt_neg_r <= 1'b0;
            end
            if (divsqrt_iterate) begin
                divsqrt_neg_r <= arithmetic_result[67];
                divsqrt_zero_r <= (arithmetic_result == 68'h0) ||
                                  (divsqrt_zero_r && divsqrt_pair_zero_r);
                divsqrt_pair_zero_r <= (exec_op != X87_ARITH_SQRT) ||
                                       (sqrt_next_pair == 2'b00);
            end
            if (uop.alu_route == X87_ALU_PREP_ROUND_DIVSQRT) begin
                divsqrt_active_r <= 1'b0;
                if (divsqrt_lead_r)
                    divsqrt_exp_r <= divsqrt_exp_r + 17'sd1;
            end

            if (uop.classify == X87_CLASSIFY_DIVSQRT)
                divsqrt_result_sign_r <= (exec_op == X87_ARITH_SQRT)
                                       ? operand.sign
                                       : operand.sign ^ operand_b.sign;

            if ((uop.engine == X87_ENGINE_DIV_ITERATE) &&
                (count_r == ((precision_control == 2'b00) ? 6'd26 : 6'd57)))
                divsqrt_lead_r <= divsqrt_next_bit;

            case (uop.prepare)
                X87_PREPARE_DIV: begin
                    divsqrt_lead_r <= 1'b0;
                    divsqrt_zero_r <= 1'b0;
                    divsqrt_pair_zero_r <= 1'b1;
                    divsqrt_exp_r <=
                        $signed({2'b00, operand.exp}) -
                        $signed({2'b00, operand_b.exp}) + 17'sd16382;
                end

                X87_PREPARE_SQRT: begin
                    logic [14:0] exponent_distance;

                    divsqrt_lead_r <= 1'b0;
                    divsqrt_zero_r <= 1'b1;
                    divsqrt_pair_zero_r <= operand.exp[0]
                        ? !operand.sig[52] : (operand.sig[52:51] == 2'b00);
                    divsqrt_result_sign_r <= operand.sign;
                    if (operand.exp >= 15'h3fff) begin
                        exponent_distance = operand.exp - 15'h3fff;
                        divsqrt_exp_r <= 17'sd16383 +
                            $signed({2'b00, exponent_distance >> 1});
                    end else begin
                        exponent_distance = 15'h3fff - operand.exp;
                        divsqrt_exp_r <= 17'sd16383 -
                            $signed({2'b00,
                                     (exponent_distance + 15'd1) >> 1});
                    end
                end
                default: ;
            endcase
        end
    end
end

// Capture the corrected high product in the existing prepare step: it is
// first consumed by the following accumulate step, so no cycle is added.
always_ff @(posedge clk) begin
    if (reset) begin
        mul_p11_r <= 58'd0;
        mul_limb1_r <= 29'h0;
        mul_limb2_r <= 31'h0;
        mul_exp_r <= 15'h0;
        mul_result_sign_r <= 1'b0;
        mul_low54_nz_r <= 1'b0;
    end else if (seq_exec_valid) begin
        if (uop.classify == X87_CLASSIFY_MUL)
            mul_result_sign_r <= operand.sign ^ operand_b.sign;

        case (uop.engine)
            X87_ENGINE_MUL_ISSUE: ;

            X87_ENGINE_MUL_ACCUMULATE: begin
                mul_limb2_r <= mul_limb2_sum;
            end
            default: ;
        endcase

        if ((uop.alu_route == X87_ALU_PREP_ROUND_MUL) && mul_product[111])
            mul_exp_r <= mul_exp_r + 15'd1;

        if (uop.prepare == X87_PREPARE_MUL) begin
            mul_p11_r <= mul_p11;
            mul_exp_r <= operand.exp + operand_b.exp - 15'h3fff;
            mul_limb1_r <= mul_limb1_sum;
            mul_low54_nz_r <= (|mul_limb1_sum[26:0]) || (|mul_p00[26:0]);
        end
    end
end

// synthesis translate_off
always @(posedge clk)
    if (!reset && seq_exec_valid && (uop.alu_route == X87_ALU_PREP_ROUND_MUL)) begin
        if (mul_product !== (112'(mul_sig_a) * 112'(mul_sig_b)))
            $fatal(1, "x87 partial-product reconstruction mismatch");
    end
// synthesis translate_on

endmodule
