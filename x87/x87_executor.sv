//
// x87 Executor (Compact Unified-Decode)
// Special-value classifier for ADD/SUB/MUL/DIV/TRANS, non-restoring FSQRT,
// FRNDINT, COMPARE, cold FILD/FIST, and cold FLD/FST m32/m64.
// All finite ADD/SUB/MUL/DIV execute on the shared full-range DSP pipes.
//
(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE AREA; -name QII_AUTO_PACKED_REGISTERS NORMAL" *)
module x87_executor
    import x87_pkg::*, x87_ucode_pkg::*;
(
    input  logic                 clk,
    input  logic                 reset,
    input  logic                 start,
    input  x87_exec_op_t         exec_op,
    input  logic           [1:0] integer_size,
    input  logic           [1:0] precision_control,
    input  logic           [1:0] rounding_mode,
    input  logic                 quiet_compare,
    input  logic                 unsigned_fist,
    input  logic                 trans_cosine,
    input  logic                 trans_atan2,
    input  x87_reg_t             operand,
    input  x87_reg_t             operand_b,
    input  logic          [63:0] transfer_in,
    output logic                 busy,
    output logic                 done,
    output logic           [2:0] commit_action,
    output x87_reg_t             result,
    output logic          [63:0] transfer_out,
    output logic                 invalid,
    output logic                 inexact,
    output logic                 divide_by_zero,
    output logic                 overflow,
    output logic                 underflow,
    output logic                 denormal_operand,
    output logic                 range_incomplete,
    output logic                 rounded_up,
    output logic                 compare_unordered,
    output logic                 compare_less,
    output logic                 compare_equal,
    output logic           [7:0] debug_uaddr
);

logic [7:0]  entry;
logic [31:0] conditions;
logic        seq_active;
logic        seq_exec_valid;
logic        seq_done;
logic [7:0]  uaddr;
x87_uop_t    uop;

x87_reg_t    result_r;
logic [63:0] transfer_r;
logic [67:0] work_r;
logic [55:0] sqrt_q_r;
logic [5:0]  count_r;
logic [5:0]  restore_count_r;
logic        guard_r, round_r, sticky_r;
logic        input_sign_r;
logic        special_r, integral_r, subunit_r, zero_r;
logic        shift_left_r, invalid_r, direct_ready_r, shift_right_r;
logic signed [16:0] unbiased_r;
logic signed [16:0] format_exp_r;
logic signed [16:0] sqrt_exp_r;
logic        sqrt_result_sign_r, sqrt_active_r, sqrt_neg_r, sqrt_zero_r, sqrt_pair_zero_r;

wire format_m32       = (exec_op == X87_CONVERT_FLD_M32) || (exec_op == X87_CONVERT_FST_M32);
wire effective_b_sign = operand_b.sign ^ (exec_op == X87_ARITH_SUB);
wire round_sign       = (exec_op == X87_ARITH_SQRT) ? sqrt_result_sign_r : operand.sign;

assign busy         = seq_active;
assign done         = seq_done;
assign result       = result_r;
assign transfer_out = transfer_r;
assign debug_uaddr  = uaddr;

// Helper predicates on operand / operand_b (computed ONCE, shared across all classifiers!).
wire op_a_nan   = (operand.class_id == X87_NAN);
wire op_b_nan   = (operand_b.class_id == X87_NAN);
wire op_a_snan  = op_a_nan && !operand.sig[51];
wire op_b_snan  = op_b_nan && !operand_b.sig[51];
wire op_a_inf   = (operand.class_id == X87_INFINITY);
wire op_b_inf   = (operand_b.class_id == X87_INFINITY);
wire op_a_zero  = (operand.class_id == X87_ZERO);
wire op_b_zero  = (operand_b.class_id == X87_ZERO);
wire op_a_empty = (operand.class_id == X87_EMPTY);
wire op_b_empty = (operand_b.class_id == X87_EMPTY);
wire op_a_fin   = (operand.class_id == X87_NORMAL) || (operand.class_id == X87_DENORMAL);

logic [1:0]  exec_rc_r;
logic [63:0] transfer_in_r;
wire round_discarded = guard_r || sticky_r;
logic round_increment;
always_comb begin
    case (exec_rc_r)
        2'b00:   round_increment = guard_r && (sticky_r || work_r[0]);
        2'b01:   round_increment = round_sign && round_discarded;
        2'b10:   round_increment = !round_sign && round_discarded;
        default: round_increment = 1'b0;
    endcase
end

logic [63:0] fild_signed_in;
always_comb begin
    case (integer_size)
        2'd0:    fild_signed_in = {{48{transfer_in_r[15]}}, transfer_in_r[15:0]};
        2'd1:    fild_signed_in = {{32{transfer_in_r[31]}}, transfer_in_r[31:0]};
        default: fild_signed_in = transfer_in_r;
    endcase
end

// Pure-FF FIST/ROUNDINT/FST shift-count & exponent pre-computations (severs control_store M10K -> exp_alu_a -> Add2 -> Add7 -> count_r!)
wire signed [16:0] op_unbiased_c   = $signed({2'b00, operand.exp}) - 17'sd16383;
wire signed [16:0] cnt_ri_sub_c    = 17'sd52 - unbiased_r;
wire signed [16:0] cnt_fist_pos_c  = unbiased_r - 17'sd52;
wire               cnt_fist_gt_c   = (unbiased_r > 17'sd52);
wire        [5:0]  cnt_fist_c      = cnt_fist_gt_c
                                   ? ((cnt_fist_pos_c > 17'sd63) ? 6'd63 : cnt_fist_pos_c[5:0])
                                   : ((cnt_ri_sub_c   > 17'sd54) ? 6'd54 : cnt_ri_sub_c[5:0]);
wire signed [16:0] fst_exp_diff_c  = $signed({2'b00, operand.exp}) - (format_m32 ? 17'sd16256 : 17'sd15360);
wire               fst_exp_pos_c   = (fst_exp_diff_c > 0);
wire signed [16:0] fst_sh_c        = (format_m32 ? 17'sd16286 : 17'sd15361) - $signed({2'b00, operand.exp});
wire        [5:0]  cnt_fst_c       = fst_exp_pos_c ? 6'd0
                                   : ((fst_sh_c > 17'sd54) ? 6'd54 : fst_sh_c[5:0]);

// Single shared 17-bit exponent adder (no longer on count_r / shift_left_r / sqrt_zero_r!).
logic signed [16:0] exp_alu_a, exp_alu_b, exp_alu_res;
logic               exp_alu_sub;
always_comb begin
    exp_alu_a   = format_exp_r;
    exp_alu_b   = 17'sd1;
    exp_alu_sub = 1'b0;
    if (uop.state == X87_STATE_FORMAT_EXP_DEC) begin
        exp_alu_sub = 1'b1;
    end else if (uop.prepare == X87_PREPARE_FST) begin
        exp_alu_a   = $signed({2'b00, operand.exp});
        exp_alu_b   = format_m32 ? 17'sd16256 : 17'sd15360;
        exp_alu_sub = 1'b1;
    end else if (uop.prepare == X87_PREPARE_FLD) begin
        exp_alu_a   = format_m32 ? $signed({9'd0, transfer_in_r[30:23]})
                                 : $signed({6'd0, transfer_in_r[62:52]});
        exp_alu_b   = format_m32 ? 17'sd16256 : 17'sd15360;
    end else if (uop.pack == X87_PACK_PACK_INTERNAL) begin
        exp_alu_a   = $signed({2'b00, operand.exp});
        exp_alu_b   = {16'd0, work_r[53]};
    end else if (uop.pack == X87_PACK_PACK_DIVSQRT) begin
        exp_alu_a   = sqrt_exp_r;
        exp_alu_b   = {16'd0, (precision_control == 2'b00) ? work_r[24] : work_r[53]};
    end else if (uop.pack == X87_PACK_ROUND_PACK_FST) begin
        exp_alu_a   = format_exp_r;
        exp_alu_b   = {16'd0, format_m32 ? rounded_work[24] : rounded_work[53]};
    end
    exp_alu_res = exp_alu_sub ? (exp_alu_a - exp_alu_b) : (exp_alu_a + exp_alu_b);
end

// Single compact 68-bit adder/subtractor shared across FSQRT, ROUND, FIST negate, FILD abs, and work_r loads.
// Pure-FF sqrt_active_r takes priority first (severs control_store M10K & exp_alu_res from sqrt_zero_r / shift_left_r!).
wire cmp_mode      = (uop.classify == X87_CLASSIFY_ADDSUB) && (exec_op == X87_ARITH_COMPARE);
wire load_sig_mode = (uop.prepare == X87_PREPARE_LOAD_ROUNDINT) || (uop.prepare == X87_PREPARE_LOAD_FIST) ||
                     ((uop.prepare == X87_PREPARE_FST) && !(format_m32 && fst_exp_pos_c));
wire load_fld_mode = (uop.prepare == X87_PREPARE_FLD);
logic [67:0] arithmetic_lhs, arithmetic_rhs;
logic        arith_lhs_inv, arith_cin;
always_comb begin
    arith_lhs_inv = 1'b0;
    arith_cin     = ((uop.alu_route == X87_ALU_ROUND) || (uop.pack == X87_PACK_ROUND_PACK_FST)) ? round_increment : 1'b0;
    if (sqrt_active_r) begin
        arith_cin = !sqrt_neg_r;
    end else if (uop.pack == X87_PACK_PACK_FIST) begin
        arith_lhs_inv = operand.sign && !unsigned_fist;
        arith_cin     = operand.sign && !unsigned_fist;
    end else if (uop.prepare == X87_PREPARE_FILD) begin
        arith_lhs_inv = fild_signed_in[63];
        arith_cin     = fild_signed_in[63];
    end

    if (sqrt_active_r)
        arithmetic_lhs = work_r;
    else if (load_sig_mode)
        arithmetic_lhs = {15'h0, operand.sig};
    else if (load_fld_mode)
        arithmetic_lhs = format_m32 ? {45'h0, transfer_in_r[22:0]} : {16'h0, transfer_in_r[51:0]};
    else if (uop.prepare == X87_PREPARE_FILD)
        arithmetic_lhs = {4'h0, arith_lhs_inv ? ~fild_signed_in : fild_signed_in};
    else
        arithmetic_lhs = arith_lhs_inv ? ~work_r : work_r;

    if (sqrt_active_r) begin
        logic [67:0] trial_root;
        trial_root     = {10'h0, sqrt_q_r, sqrt_neg_r, 1'b1};
        arithmetic_rhs = !sqrt_neg_r ? ~trial_root : trial_root;
    end else begin
        arithmetic_rhs = 68'h0;
    end
end
wire [68:0] arithmetic_result = {1'b0, arithmetic_lhs} + {1'b0, arithmetic_rhs} + {68'd0, arith_cin};
wire [53:0] rounded_work      = arithmetic_result[53:0];
wire        sqrt_next_bit     = !arithmetic_result[67];
wire [1:0]  sqrt_next_pair    = transfer_r[51:50];

// Pure-FF magnitude/compare relation using one shared 71-bit subtract.
logic [2:0] cmp_rel_c;
always_comb begin
    logic [70:0] cmp_a71, cmp_b71;
    logic [71:0] cmp_diff72;
    logic        mag_eq, mag_lt;
    logic [1:0]  mag;
    cmp_a71    = {operand.exp, operand.sig, operand.guard_bit, operand.round_bit, operand.sticky_bit};
    cmp_b71    = {operand_b.exp, operand_b.sig, operand_b.guard_bit, operand_b.round_bit, operand_b.sticky_bit};
    cmp_diff72 = {1'b0, cmp_a71} - {1'b0, cmp_b71};
    mag_eq     = (cmp_a71 == cmp_b71);
    mag_lt     = cmp_diff72[71];
    if (op_a_inf && !op_b_inf)        mag = 2'd2;
    else if (!op_a_inf && op_b_inf)   mag = 2'd1;
    else if (op_a_zero && op_b_zero)  mag = 2'd0;
    else if (mag_eq)                  mag = 2'd0;
    else if (mag_lt)                  mag = 2'd1;
    else                              mag = 2'd2;

    if (op_a_nan || op_b_nan || op_a_empty || op_b_empty) cmp_rel_c = 3'b100;
    else if (op_a_zero && op_b_zero)                      cmp_rel_c = 3'b001;
    else if (operand.sign != operand_b.sign)              cmp_rel_c = operand.sign ? 3'b010 : 3'b000;
    else if (mag == 2'd0)                                 cmp_rel_c = 3'b001;
    else if (!operand.sign)                               cmp_rel_c = (mag == 2'd1) ? 3'b010 : 3'b000;
    else                                                  cmp_rel_c = (mag == 2'd2) ? 3'b010 : 3'b000;
end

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
        default:             entry = X87_ENTRY_FRNDINT;
    endcase

    conditions = '0;
    conditions[X87_COND_TRUE]             = 1'b1;
    conditions[X87_COND_SPECIAL]          = special_r;
    conditions[X87_COND_INTEGRAL]         = integral_r;
    conditions[X87_COND_SUBUNIT]          = subunit_r;
    conditions[X87_COND_COUNT_MORE]       = count_r > 6'd1;
    conditions[X87_COND_TRANSFER_READY]   = 1'b1;
    conditions[X87_COND_ZERO]             = zero_r;
    conditions[X87_COND_SHIFT_LEFT]       = shift_left_r;
    conditions[X87_COND_COUNT_ZERO]       = count_r == 6'd0;
    conditions[X87_COND_INVALID]          = invalid_r;
    conditions[X87_COND_DIRECT_READY]     = direct_ready_r;
    conditions[X87_COND_NORMALIZE_MORE]   = !work_r[51];
    conditions[X87_COND_SHIFT_RIGHT]      = shift_right_r;
    conditions[X87_COND_SHIFT_RIGHT_MORE] = |work_r[63:54];
end

x87_sequencer sequencer (
    .clk(clk),
    .reset(reset),
    .start(start),
    .entry(entry),
    .conditions(conditions),
    .active(seq_active),
    .exec_valid(seq_exec_valid),
    .done(seq_done),
    .uaddr(uaddr),
    .uop(uop)
);

// Compact IEEE m32/m64 store packer (single shared combinational helper).
logic [63:0] fst_packed_c;
logic        fst_ovf_c, fst_unf_c, fst_inx_c, fst_rup_c, fst_snan_c;
always_comb begin
    logic        fst_sign, fst_carry, fst_ovf_inf;
    logic [10:0] fst_exp;
    logic [51:0] fst_frac;
    logic [53:0] rw54;
    fst_sign    = operand.sign;
    fst_exp     = 11'h0;
    fst_frac    = 52'h0;
    fst_ovf_c   = 1'b0;
    fst_unf_c   = 1'b0;
    fst_inx_c   = 1'b0;
    fst_rup_c   = 1'b0;
    fst_snan_c  = 1'b0;
    rw54        = format_m32 ? {rounded_work[24:0], 29'h0} : rounded_work;
    if (uop.pack == X87_PACK_ROUND_PACK_FST) begin
        fst_inx_c   = round_discarded;
        fst_rup_c   = round_increment;
        fst_carry   = rw54[53];
        fst_ovf_inf = (exec_rc_r == 2'b00) ? 1'b1 :
                      (exec_rc_r == 2'b01) ? operand.sign :
                      (exec_rc_r == 2'b10) ? !operand.sign : 1'b0;
        if (format_exp_r <= 0) begin
            fst_unf_c = round_discarded;
            fst_exp   = rw54[52] ? 11'h001 : 11'h000;
            fst_frac  = rw54[52] ? 52'h0   : rw54[51:0];
        end else if (exp_alu_res >= (format_m32 ? 17'sd255 : 17'sd2047)) begin
            fst_ovf_c = 1'b1;
            fst_inx_c = 1'b1;
            fst_exp   = fst_ovf_inf ? 11'h7ff : 11'h7fe;
            fst_frac  = fst_ovf_inf ? 52'h0   : 52'hf_ffff_ffff_ffff;
        end else begin
            fst_exp   = exp_alu_res[10:0];
            fst_frac  = fst_carry ? rw54[52:1] : rw54[51:0];
        end
    end else begin
        case (operand.class_id)
            X87_ZERO:     begin fst_exp = 11'h000; fst_frac = 52'h0; end
            X87_INFINITY: begin fst_exp = 11'h7ff; fst_frac = 52'h0; end
            X87_NAN:      begin fst_exp = 11'h7ff; fst_frac = {1'b1, operand.sig[50:0]}; fst_snan_c = op_a_snan; end
            default:      begin fst_sign = 1'b1; fst_exp = 11'h7ff; fst_frac = 52'h8_0000_0000_0000; end
        endcase
    end
    fst_packed_c = format_m32
                 ? {32'h0, fst_sign, fst_exp[7:0], fst_frac[51:29]}
                 : {fst_sign, fst_exp, fst_frac};
end

// SINGLE unified combinational micro-op decode (zero duplicated classify/pack/prepare trees!).
logic [3:0]  work_sel_c;
logic [2:0]  xfer_sel_c;
logic [1:0]  fexp_sel_c;
logic        cnt_we_c;
logic [5:0]  cnt_val_c;
logic        unbiased_we_c;
logic        set_direct_ready_c, direct_ready_v_c;
logic        set_invalid_c, set_inexact_c, set_div0_c, set_ovf_c, set_unf_c, set_range_inc_c;
logic        set_rup_c, rup_val_c, clr_inx_rup_c;
logic        res_we_c, res_sign_c, res_qnan_c;
logic [2:0]  res_sig_sel_c, res_exp_sel_c, res_const_exp_k_c;
x87_class_t  res_class_c;
logic [1:0]  res_const_sig_k_c, res_grs_sel_c, res_pi_k_c;
logic [52:0] pack_sig_v_c;

always_comb begin
    work_sel_c         = 4'd0;
    xfer_sel_c         = 3'd0;
    fexp_sel_c         = 2'd0;
    cnt_we_c           = 1'b0;
    cnt_val_c          = 6'd0;
    unbiased_we_c      = 1'b0;
    set_direct_ready_c = 1'b0;
    direct_ready_v_c   = 1'b0;
    set_invalid_c      = 1'b0;
    set_inexact_c      = 1'b0;
    set_div0_c         = 1'b0;
    set_ovf_c          = 1'b0;
    set_unf_c          = 1'b0;
    set_range_inc_c    = 1'b0;
    set_rup_c          = 1'b0;
    rup_val_c          = 1'b0;
    clr_inx_rup_c      = 1'b0;
    res_we_c           = 1'b0;
    res_sign_c         = 1'b0;
    res_qnan_c         = 1'b0;
    res_sig_sel_c      = 3'd0;
    res_exp_sel_c      = 3'd0;
    res_const_exp_k_c  = 3'd0;
    res_const_sig_k_c  = 2'd0;
    res_class_c        = X87_ZERO;
    res_grs_sel_c      = 2'd0;
    res_pi_k_c         = 2'd0;
    pack_sig_v_c       = work_r[52:0];

    if (seq_exec_valid) begin
        case (uop.shift_route)
            X87_SHIFT_LEFT:  work_sel_c = 4'd1;
            X87_SHIFT_RIGHT: work_sel_c = 4'd2;
            default: ;
        endcase

        if ((uop.count == X87_COUNT_DEC) && (count_r != 6'd0)) begin
            cnt_we_c  = 1'b1;
            cnt_val_c = count_r - 6'd1;
        end

        case (uop.classify)
            X87_CLASSIFY_ROUNDINT: unbiased_we_c = 1'b1;
            X87_CLASSIFY_FIST:     unbiased_we_c = 1'b1;

            X87_CLASSIFY_ADDSUB: if (exec_op == X87_ARITH_COMPARE) begin
                set_direct_ready_c = 1'b1; direct_ready_v_c = 1'b1;
                set_invalid_c      = cmp_rel_c[2] && (!quiet_compare || op_a_snan || op_b_snan);
            end else begin
                set_direct_ready_c = 1'b1; direct_ready_v_c = 1'b1;
                if (op_a_nan || op_b_nan) begin
                    res_we_c = 1'b1; res_qnan_c = 1'b1;
                    res_sign_c = op_a_nan ? operand.sign : operand_b.sign;
                    res_sig_sel_c = op_a_nan ? 3'd1 : 3'd2;
                    res_const_exp_k_c = 3'd5; res_class_c = X87_NAN;
                    res_grs_sel_c = op_a_nan ? 2'd1 : 2'd2;
                    set_invalid_c = op_a_snan || op_b_snan;
                end else if (op_a_inf && op_b_inf && (operand.sign != effective_b_sign)) begin
                    res_we_c = 1'b1; res_sign_c = 1'b1; res_const_exp_k_c = 3'd5; res_const_sig_k_c = 2'd2; res_class_c = X87_NAN;
                    set_invalid_c = 1'b1;
                end else if (op_a_inf || op_b_zero) begin
                    if (op_a_zero && op_b_zero) begin
                        res_we_c = 1'b1;
                        res_sign_c = (operand.sign == effective_b_sign) ? operand.sign : (exec_rc_r == 2'b01);
                        res_class_c = X87_ZERO;
                    end else begin
                        res_we_c = 1'b1; res_sign_c = operand.sign; res_sig_sel_c = 3'd1; res_exp_sel_c = 3'd1; res_class_c = operand.class_id; res_grs_sel_c = 2'd1;
                    end
                end else if (op_b_inf || op_a_zero) begin
                    res_we_c = 1'b1; res_sign_c = effective_b_sign; res_sig_sel_c = 3'd2; res_exp_sel_c = 3'd2; res_class_c = operand_b.class_id; res_grs_sel_c = 2'd2;
                end else begin
                    direct_ready_v_c = 1'b0;
                end
            end

            X87_CLASSIFY_MUL: begin
                set_direct_ready_c = 1'b1; direct_ready_v_c = 1'b1;
                if (op_a_nan || op_b_nan) begin
                    res_we_c = 1'b1; res_qnan_c = 1'b1;
                    res_sign_c = op_a_nan ? operand.sign : operand_b.sign;
                    res_sig_sel_c = op_a_nan ? 3'd1 : 3'd2;
                    res_const_exp_k_c = 3'd5; res_class_c = X87_NAN;
                    res_grs_sel_c = op_a_nan ? 2'd1 : 2'd2;
                    set_invalid_c = op_a_snan || op_b_snan;
                end else if ((op_a_inf && op_b_zero) || (op_a_zero && op_b_inf)) begin
                    res_we_c = 1'b1; res_sign_c = 1'b1; res_const_exp_k_c = 3'd5; res_const_sig_k_c = 2'd2; res_class_c = X87_NAN;
                    set_invalid_c = 1'b1;
                end else if (op_a_inf || op_b_inf) begin
                    res_we_c = 1'b1; res_sign_c = operand.sign ^ operand_b.sign; res_const_exp_k_c = 3'd5; res_const_sig_k_c = 2'd1; res_class_c = X87_INFINITY;
                end else if (op_a_zero || op_b_zero) begin
                    res_we_c = 1'b1; res_sign_c = operand.sign ^ operand_b.sign; res_class_c = X87_ZERO;
                end else begin
                    direct_ready_v_c = 1'b0;
                end
            end

            X87_CLASSIFY_DIVSQRT: begin
                logic sq;
                sq = (exec_op == X87_ARITH_SQRT);
                set_direct_ready_c = 1'b1; direct_ready_v_c = 1'b1;
                if (op_a_nan || (!sq && op_b_nan)) begin
                    res_we_c = 1'b1; res_qnan_c = 1'b1;
                    res_sign_c = op_a_nan ? operand.sign : operand_b.sign;
                    res_sig_sel_c = op_a_nan ? 3'd1 : 3'd2;
                    res_const_exp_k_c = 3'd5; res_class_c = X87_NAN;
                    res_grs_sel_c = op_a_nan ? 2'd1 : 2'd2;
                    set_invalid_c = op_a_snan || (!sq && op_b_snan);
                end else if (sq) begin
                    if (operand.sign && !op_a_zero) begin
                        res_we_c = 1'b1; res_sign_c = 1'b1; res_const_exp_k_c = 3'd5; res_const_sig_k_c = 2'd2; res_class_c = X87_NAN;
                        set_invalid_c = 1'b1;
                    end else if (op_a_inf || op_a_zero) begin
                        res_we_c = 1'b1; res_sign_c = operand.sign; res_sig_sel_c = 3'd1; res_exp_sel_c = 3'd1; res_class_c = operand.class_id; res_grs_sel_c = 2'd1;
                    end else begin
                        direct_ready_v_c = 1'b0;
                    end
                end else if ((op_a_zero && op_b_zero) || (op_a_inf && op_b_inf)) begin
                    res_we_c = 1'b1; res_sign_c = 1'b1; res_const_exp_k_c = 3'd5; res_const_sig_k_c = 2'd2; res_class_c = X87_NAN;
                    set_invalid_c = 1'b1;
                end else if (op_b_zero || op_a_inf) begin
                    res_we_c = 1'b1; res_sign_c = operand.sign ^ operand_b.sign; res_const_exp_k_c = 3'd5; res_const_sig_k_c = 2'd1; res_class_c = X87_INFINITY;
                    set_div0_c = op_b_zero && op_a_fin;
                end else if (op_a_zero || op_b_inf) begin
                    res_we_c = 1'b1; res_sign_c = operand.sign ^ operand_b.sign; res_class_c = X87_ZERO;
                end else begin
                    direct_ready_v_c = 1'b0;
                end
            end

            X87_CLASSIFY_TRANS: begin
                set_direct_ready_c = 1'b1; direct_ready_v_c = 1'b1;
                if (trans_atan2) begin
                    if (op_a_nan || op_b_nan) begin
                        res_we_c = 1'b1; res_qnan_c = 1'b1;
                        res_sign_c = op_a_nan ? operand.sign : operand_b.sign;
                        res_sig_sel_c = op_a_nan ? 3'd1 : 3'd2;
                        res_const_exp_k_c = 3'd5; res_class_c = X87_NAN;
                        res_grs_sel_c = op_a_nan ? 2'd1 : 2'd2;
                        set_invalid_c = op_a_snan || op_b_snan;
                    end else if (op_a_empty || op_b_empty) begin
                        res_we_c = 1'b1; res_sign_c = 1'b1; res_const_exp_k_c = 3'd5; res_const_sig_k_c = 2'd2; res_class_c = X87_NAN;
                        set_invalid_c = 1'b1;
                    end else if (op_a_inf && op_b_inf) begin
                        res_we_c = 1'b1; res_sign_c = operand.sign;
                        res_sig_sel_c = 3'd5; res_const_exp_k_c = operand_b.sign ? 3'd3 : 3'd1;
                        res_class_c = X87_NORMAL; res_pi_k_c = operand_b.sign ? 2'd3 : 2'd0;
                        set_inexact_c = 1'b1;
                    end else if (op_a_zero || op_b_inf) begin
                        res_we_c = 1'b1; res_sign_c = operand.sign;
                        if (operand_b.sign) begin
                            res_sig_sel_c = 3'd5; res_const_exp_k_c = 3'd3; res_class_c = X87_NORMAL; res_pi_k_c = 2'd2;
                            set_inexact_c = 1'b1;
                        end else res_class_c = X87_ZERO;
                    end else if (op_b_zero || op_a_inf) begin
                        res_we_c = 1'b1; res_sign_c = operand.sign;
                        res_sig_sel_c = 3'd5; res_const_exp_k_c = 3'd2; res_class_c = X87_NORMAL; res_pi_k_c = 2'd1;
                        set_inexact_c = 1'b1;
                    end else begin
                        direct_ready_v_c = 1'b0;
                    end
                end else begin
                    if (op_a_nan) begin
                        res_we_c = 1'b1; res_qnan_c = 1'b1; res_sign_c = operand.sign;
                        res_sig_sel_c = 3'd1; res_const_exp_k_c = 3'd5; res_class_c = X87_NAN; res_grs_sel_c = 2'd1;
                        set_invalid_c = op_a_snan;
                    end else if (op_a_inf || op_a_empty) begin
                        res_we_c = 1'b1; res_sign_c = 1'b1; res_const_exp_k_c = 3'd5; res_const_sig_k_c = 2'd2; res_class_c = X87_NAN;
                        set_invalid_c = 1'b1;
                    end else if (op_a_zero || (op_unbiased_c <= -17'sd27)) begin
                        res_we_c = 1'b1;
                        set_inexact_c = !op_a_zero;
                        if (trans_cosine) begin res_sign_c = 1'b0; res_const_exp_k_c = 3'd2; res_const_sig_k_c = 2'd1; res_class_c = X87_NORMAL; end
                        else begin res_sign_c = operand.sign; res_sig_sel_c = 3'd1; res_exp_sel_c = 3'd1; res_class_c = operand.class_id; res_grs_sel_c = 2'd1; end
                    end else if (op_unbiased_c >= 17'sd63) begin
                        res_we_c = 1'b1; res_sign_c = operand.sign; res_sig_sel_c = 3'd1; res_exp_sel_c = 3'd1; res_class_c = operand.class_id; res_grs_sel_c = 2'd1;
                        set_range_inc_c = 1'b1;
                    end else begin
                        direct_ready_v_c = 1'b0;
                    end
                end
            end

            default: ;
        endcase

        if (uop.engine == X87_ENGINE_SQRT_ITERATE) begin
            work_sel_c = 4'd4;
            xfer_sel_c = 3'd1;
        end

        case (uop.alu_route)
            X87_ALU_ROUND: begin
                work_sel_c    = 4'd5;
                set_inexact_c = round_discarded;
                set_rup_c     = 1'b1;
                rup_val_c     = round_increment;
            end
            X87_ALU_PREP_ROUND_DIVSQRT: work_sel_c = 4'd6;
            default: ;
        endcase

        case (uop.pack)
            X87_PACK_PACK_INTERNAL: begin
                res_we_c = 1'b1; res_sign_c = operand.sign; res_exp_sel_c = 3'd4; res_class_c = X87_NORMAL;
                if (work_r[53]) begin res_sig_sel_c = 3'd0; res_const_sig_k_c = 2'd1; end
                else begin res_sig_sel_c = 3'd3; pack_sig_v_c = work_r[52:0]; end
            end
            X87_PACK_COPY_A: begin
                res_we_c = 1'b1; res_sign_c = operand.sign; res_sig_sel_c = 3'd1; res_exp_sel_c = 3'd1; res_class_c = operand.class_id; res_grs_sel_c = 2'd1;
            end
            X87_PACK_ROUNDINT_SPECIAL: begin
                res_we_c = 1'b1;
                if (op_a_nan) begin
                    res_qnan_c = 1'b1; res_sign_c = operand.sign; res_sig_sel_c = 3'd1; res_const_exp_k_c = 3'd5; res_class_c = X87_NAN; res_grs_sel_c = 2'd1;
                    set_invalid_c = op_a_snan;
                end else if (op_a_inf || op_a_zero) begin
                    res_sign_c = operand.sign; res_sig_sel_c = 3'd1; res_exp_sel_c = 3'd1; res_class_c = operand.class_id; res_grs_sel_c = 2'd1;
                end else begin
                    res_sign_c = 1'b1; res_const_exp_k_c = 3'd5; res_const_sig_k_c = 2'd2; res_class_c = X87_NAN;
                    set_invalid_c = 1'b1;
                end
            end
            X87_PACK_ROUNDINT_SUBUNIT: begin
                logic above_half, inc1;
                above_half = |operand.sig[51:0] || operand.guard_bit || operand.round_bit || operand.sticky_bit;
                inc1 = (exec_rc_r == 2'b00) ? ((unbiased_r == -17'sd1) && above_half)
                     : (exec_rc_r == 2'b01) ? operand.sign
                     : (exec_rc_r == 2'b10) ? !operand.sign : 1'b0;
                res_we_c = 1'b1; res_sign_c = operand.sign;
                if (inc1) begin res_const_exp_k_c = 3'd2; res_const_sig_k_c = 2'd1; res_class_c = X87_NORMAL; end
                else res_class_c = X87_ZERO;
                set_inexact_c = 1'b1; set_rup_c = 1'b1; rup_val_c = inc1;
            end
            X87_PACK_PACK_FIST:    xfer_sel_c = 3'd3;
            X87_PACK_FIST_INVALID: begin
                xfer_sel_c = 3'd4; set_invalid_c = 1'b1; clr_inx_rup_c = 1'b1;
            end
            X87_PACK_ROUND_PACK_FST,
            X87_PACK_PACK_FST_SPECIAL: begin
                xfer_sel_c = 3'd5;
                if (uop.pack == X87_PACK_ROUND_PACK_FST) begin
                    set_inexact_c = fst_inx_c; set_rup_c = 1'b1; rup_val_c = fst_rup_c;
                    set_unf_c = fst_unf_c; set_ovf_c = fst_ovf_c;
                end else begin
                    set_invalid_c = fst_snan_c;
                end
            end
            X87_PACK_PACK_FLD_DENORMAL: begin
                res_we_c = 1'b1; res_sign_c = format_m32 ? transfer_in_r[31] : transfer_in_r[63];
                res_exp_sel_c = 3'd3; res_sig_sel_c = 3'd3; pack_sig_v_c = work_r[52:0]; res_class_c = X87_DENORMAL;
            end
            X87_PACK_PACK_FILD: begin
                res_we_c = 1'b1; res_sign_c = input_sign_r;
                res_exp_sel_c = 3'd3; res_sig_sel_c = 3'd3; pack_sig_v_c = work_r[52:0]; res_grs_sel_c = 2'd3; res_class_c = X87_NORMAL;
            end
            X87_PACK_PACK_DIVSQRT: begin
                logic rc;
                rc = (precision_control == 2'b00) ? work_r[24] : work_r[53];
                set_inexact_c = round_discarded;
                res_we_c = 1'b1; res_sign_c = sqrt_result_sign_r; res_exp_sel_c = 3'd4; res_class_c = X87_NORMAL;
                if (rc) begin res_sig_sel_c = 3'd0; res_const_sig_k_c = 2'd1; end
                else begin res_sig_sel_c = 3'd3; pack_sig_v_c = (precision_control == 2'b00) ? {work_r[23:0], 29'h0} : work_r[52:0]; end
            end
            default: ;
        endcase

        case (uop.prepare)
            X87_PREPARE_LOAD_ROUNDINT: begin
                cnt_we_c = 1'b1; cnt_val_c = cnt_ri_sub_c[5:0];
                work_sel_c = 4'd5;
            end
            X87_PREPARE_LOAD_FIST: begin
                work_sel_c = 4'd5;
                cnt_we_c   = 1'b1;
                cnt_val_c  = cnt_fist_c;
            end
            X87_PREPARE_FST: begin
                fexp_sel_c = 2'd1;
                work_sel_c = (format_m32 && fst_exp_pos_c) ? 4'd8 : 4'd5;
                cnt_we_c   = 1'b1;
                cnt_val_c  = cnt_fst_c;
            end
            X87_PREPARE_FLD: begin
                logic fld_exp_zero, fld_exp_ones, fld_frac_nz, fld_qbit;
                fld_exp_zero = format_m32 ? (transfer_in_r[30:23] == 8'h00) : (transfer_in_r[62:52] == 11'h000);
                fld_exp_ones = format_m32 ? (&transfer_in_r[30:23])         : (&transfer_in_r[62:52]);
                fld_frac_nz  = format_m32 ? (|transfer_in_r[22:0]) : (|transfer_in_r[51:0]);
                fld_qbit     = format_m32 ? transfer_in_r[22] : transfer_in_r[51];
                res_sign_c   = format_m32 ? transfer_in_r[31] : transfer_in_r[63];
                set_direct_ready_c = 1'b1;
                if (fld_exp_zero) begin
                    if (fld_frac_nz) begin
                        work_sel_c = 4'd5; fexp_sel_c = 2'd2; direct_ready_v_c = 1'b0;
                    end else begin
                        direct_ready_v_c = 1'b1;
                        res_we_c = 1'b1; res_class_c = X87_ZERO;
                    end
                end else if (!fld_exp_ones) begin
                    direct_ready_v_c = 1'b1;
                    res_we_c = 1'b1; res_exp_sel_c = 3'd4; res_sig_sel_c = 3'd4; res_class_c = X87_NORMAL;
                end else begin
                    direct_ready_v_c = 1'b1;
                    res_we_c = 1'b1; res_const_exp_k_c = 3'd5;
                    if (fld_frac_nz) begin res_sig_sel_c = 3'd4; res_qnan_c = 1'b1; res_class_c = X87_NAN; set_invalid_c = !fld_qbit; end
                    else begin res_const_sig_k_c = 2'd1; res_class_c = X87_INFINITY; end
                end
            end
            X87_PREPARE_FILD: begin
                set_direct_ready_c = 1'b1; direct_ready_v_c = (fild_signed_in == 0);
                res_we_c = 1'b1; res_sign_c = 1'b0; res_class_c = X87_ZERO;
                work_sel_c = 4'd5; fexp_sel_c = 2'd3;
            end
            X87_PREPARE_SQRT: begin
                cnt_we_c = 1'b1; cnt_val_c = 6'd56;
                work_sel_c = 4'd10; xfer_sel_c = 3'd2;
            end
            default: ;
        endcase

        if (uop.state == X87_STATE_RESTORE_COUNT) begin
            cnt_we_c = 1'b1; cnt_val_c = restore_count_r;
        end else if ((uop.state == X87_STATE_FORMAT_EXP_DEC) || (uop.state == X87_STATE_FORMAT_EXP_INC)) begin
            fexp_sel_c = 2'd1;
        end
    end
end

// Compact control/flag FFs (driven directly from unified decode).
always_ff @(posedge clk) begin
    if (reset) begin
        count_r           <= 6'd0;
        restore_count_r   <= 6'd0;
        guard_r           <= 1'b0;
        round_r           <= 1'b0;
        sticky_r          <= 1'b0;
        input_sign_r      <= 1'b0;
        special_r         <= 1'b0;
        integral_r        <= 1'b0;
        subunit_r         <= 1'b0;
        zero_r            <= 1'b0;
        shift_left_r      <= 1'b0;
        invalid_r         <= 1'b0;
        direct_ready_r    <= 1'b0;
        shift_right_r     <= 1'b0;
        invalid           <= 1'b0;
        inexact           <= 1'b0;
        divide_by_zero    <= 1'b0;
        overflow          <= 1'b0;
        underflow         <= 1'b0;
        denormal_operand  <= 1'b0;
        range_incomplete  <= 1'b0;
        rounded_up        <= 1'b0;
        compare_unordered <= 1'b0;
        compare_less      <= 1'b0;
        compare_equal     <= 1'b0;
        commit_action     <= X87_COMMIT_NONE;
    end else begin
        if (start) begin
            exec_rc_r        <= rounding_mode;
            transfer_in_r    <= transfer_in;
            invalid          <= 1'b0;
            inexact          <= 1'b0;
            divide_by_zero   <= 1'b0;
            overflow         <= 1'b0;
            underflow        <= 1'b0;
            denormal_operand <=
                ((exec_op == X87_ARITH_DIV) || (exec_op == X87_ARITH_SQRT) || (exec_op == X87_ARITH_TRANS)) &&
                ((operand.class_id == X87_DENORMAL) ||
                 (((exec_op == X87_ARITH_DIV) || ((exec_op == X87_ARITH_TRANS) && trans_atan2)) &&
                  (operand_b.class_id == X87_DENORMAL)));
            range_incomplete  <= 1'b0;
            rounded_up        <= 1'b0;
            round_r           <= 1'b0;
            special_r         <= 1'b0;
            integral_r        <= 1'b0;
            subunit_r         <= 1'b0;
            zero_r            <= 1'b0;
            shift_left_r      <= 1'b0;
            invalid_r         <= 1'b0;
            direct_ready_r    <= 1'b0;
            shift_right_r     <= 1'b0;
            compare_unordered <= 1'b0;
            compare_less      <= 1'b0;
            compare_equal     <= 1'b0;
            commit_action     <= X87_COMMIT_NONE;
        end

        if (seq_exec_valid) begin
            if (uop.flow == X87_FLOW_FINISH) commit_action <= uop.commit;
            if (cnt_we_c)                    count_r <= cnt_val_c;
            if (set_direct_ready_c)          direct_ready_r <= direct_ready_v_c;
            if (set_invalid_c)               invalid <= 1'b1;
            if (set_div0_c)                  divide_by_zero <= 1'b1;
            if (set_ovf_c)                   overflow <= 1'b1;
            if (set_unf_c)                   underflow <= 1'b1;
            if (set_range_inc_c)             range_incomplete <= 1'b1;
            if (clr_inx_rup_c) begin
                inexact    <= 1'b0;
                rounded_up <= 1'b0;
            end else begin
                if (set_inexact_c) inexact    <= 1'b1;
                if (set_rup_c)     rounded_up <= rup_val_c;
            end

            if (cmp_mode) begin
                compare_unordered <= cmp_rel_c[2];
                compare_less      <= cmp_rel_c[1];
                compare_equal     <= cmp_rel_c[0];
            end

            if (uop.classify == X87_CLASSIFY_ROUNDINT) begin
                special_r  <= !op_a_fin;
                integral_r <= op_unbiased_c >= 17'sd52;
                subunit_r  <= op_unbiased_c < 0;
            end else if (uop.classify == X87_CLASSIFY_FIST) begin
                zero_r       <= op_a_zero;
                invalid_r    <= (!op_a_zero && !op_a_fin) || (op_a_fin && (op_unbiased_c > 17'sd63));
                shift_left_r <= op_unbiased_c > 17'sd52;
            end else if (uop.classify == X87_CLASSIFY_FIST_RANGE) begin
                case (integer_size)
                    2'd0: invalid_r <= |work_r[67:16] || (operand.sign ? (work_r[15] && (|work_r[14:0])) : work_r[15]);
                    2'd1: invalid_r <= |work_r[67:32] || (operand.sign ? (work_r[31] && (|work_r[30:0])) : work_r[31]);
                    default: invalid_r <= |work_r[67:64] || (operand.sign ? (work_r[63] && (|work_r[62:0])) : work_r[63]);
                endcase
            end

            if ((uop.grs == X87_GRS_SHIFT) && (uop.shift_route == X87_SHIFT_RIGHT)) begin
                if (uop.count == X87_COUNT_DEC) begin
                    if (count_r == 6'd1) guard_r  <= work_r[0];
                    else                 sticky_r <= sticky_r || work_r[0];
                end else begin
                    guard_r  <= work_r[0];
                    round_r  <= guard_r;
                    sticky_r <= sticky_r || round_r;
                end
            end else if (uop.alu_route == X87_ALU_PREP_ROUND_DIVSQRT) begin
                round_r  <= 1'b0;
                guard_r  <= (precision_control == 2'b00) ? sqrt_q_r[31] : sqrt_q_r[2];
                sticky_r <= ((precision_control == 2'b00) ? (|sqrt_q_r[30:0]) : (|sqrt_q_r[1:0])) || !sqrt_zero_r;
            end else if (uop.prepare == X87_PREPARE_LOAD_ROUNDINT) begin
                restore_count_r <= cnt_ri_sub_c[5:0];
                guard_r  <= 1'b0;
                sticky_r <= operand.guard_bit || operand.round_bit || operand.sticky_bit;
            end else if (uop.prepare == X87_PREPARE_LOAD_FIST) begin
                guard_r  <= cnt_fist_gt_c ? operand.guard_bit : 1'b0;
                sticky_r <= (!cnt_fist_gt_c && operand.guard_bit) || operand.round_bit || operand.sticky_bit;
            end else if (uop.prepare == X87_PREPARE_FST) begin
                special_r <= !op_a_fin;
                round_r   <= 1'b0;
                guard_r   <= fst_exp_pos_c ? (format_m32 ? operand.sig[28] : operand.guard_bit) : 1'b0;
                sticky_r  <= ((fst_exp_pos_c && format_m32) ? (|operand.sig[27:0] || operand.guard_bit)
                              : (!fst_exp_pos_c && operand.guard_bit)) ||
                             operand.round_bit || operand.sticky_bit;
            end else if (uop.prepare == X87_PREPARE_FILD) begin
                shift_right_r <= |arithmetic_result[63:53];
                shift_left_r  <= (arithmetic_result[63:0] != 64'd0) && !(|arithmetic_result[63:52]);
                guard_r       <= 1'b0;
                round_r       <= 1'b0;
                sticky_r      <= 1'b0;
                zero_r        <= fild_signed_in == 0;
                input_sign_r  <= fild_signed_in[63];
            end
        end
    end
end

// Reset-free wide data FFs (single flat mux each -> free Cyclone V ALM register packing!).
always_ff @(posedge clk) begin
    if (unbiased_we_c)
        unbiased_r <= op_unbiased_c;

    case (fexp_sel_c)
        2'd1:    format_exp_r <= exp_alu_res;
        2'd2:    format_exp_r <= format_m32 ? 17'sd16286 : 17'sd15361;
        2'd3:    format_exp_r <= 17'sd16435;
        default: ;
    endcase

    case (work_sel_c)
        4'd1:  work_r <= work_r << 1;
        4'd2:  work_r <= {1'b0, work_r[67:1]};
        4'd4:  work_r <= {arithmetic_result[65:0], sqrt_next_pair};
        4'd5:  work_r <= arithmetic_result[67:0];
        4'd6:  work_r <= (precision_control == 2'b00) ? {44'h0, sqrt_q_r[55:32]} : {15'h0, sqrt_q_r[55:3]};
        4'd8:  work_r <= {44'h0, operand.sig[52:29]};
        4'd10: work_r <= {66'h0, operand.exp[0] ? {1'b0, operand.sig[52]} : operand.sig[52:51]};
        default: ;
    endcase

    case (xfer_sel_c)
        3'd1: transfer_r <= {12'h0, transfer_r[49:0], 2'b00};
        3'd2: transfer_r <= {12'h0, operand.exp[0] ? operand.sig[51:0] : {operand.sig[50:0], 1'b0}};
        3'd3: begin
            logic [63:0] sr;
            sr = zero_r ? 64'h0 : arithmetic_result[63:0];
            transfer_r <= {sr[63:32] & {32{integer_size == 2'd2}},
                           sr[31:16] & {16{integer_size != 2'd0}},
                           sr[15:0]};
        end
        3'd4: begin
            case (integer_size)
                2'd0:    transfer_r <= 64'h0000_0000_0000_8000;
                2'd1:    transfer_r <= 64'h0000_0000_8000_0000;
                default: transfer_r <= 64'h8000_0000_0000_0000;
            endcase
        end
        3'd5: transfer_r <= fst_packed_c;
        default: ;
    endcase

    if (res_we_c) begin
        logic [14:0] res_const_exp_v;
        logic [52:0] res_const_sig_v;
        case (res_const_exp_k_c)
            3'd1:    res_const_exp_v = 15'h3ffe;
            3'd2:    res_const_exp_v = 15'h3fff;
            3'd3:    res_const_exp_v = 15'h4000;
            3'd5:    res_const_exp_v = 15'h7fff;
            default: res_const_exp_v = 15'h0000;
        endcase
        case (res_const_sig_k_c)
            2'd1:    res_const_sig_v = {1'b1, 52'h0};
            2'd2:    res_const_sig_v = {2'b11, 51'h0};
            default: res_const_sig_v = 53'h0;
        endcase
        result_r.sign     <= res_sign_c;
        result_r.class_id <= res_class_c;
        case (res_exp_sel_c)
            3'd1:    result_r.exp <= operand.exp;
            3'd2:    result_r.exp <= operand_b.exp;
            3'd3:    result_r.exp <= format_exp_r[14:0];
            3'd4:    result_r.exp <= exp_alu_res[14:0];
            default: result_r.exp <= res_const_exp_v;
        endcase
        case (res_sig_sel_c)
            3'd1:    result_r.sig <= {operand.sig[52], operand.sig[51] | res_qnan_c, operand.sig[50:0]};
            3'd2:    result_r.sig <= {operand_b.sig[52], operand_b.sig[51] | res_qnan_c, operand_b.sig[50:0]};
            3'd3:    result_r.sig <= pack_sig_v_c;
            3'd4:    result_r.sig <= {1'b1,
                                      res_qnan_c ? 1'b1 : (format_m32 ? transfer_in_r[22] : transfer_in_r[51]),
                                      format_m32 ? {transfer_in_r[21:0], 29'h0} : transfer_in_r[50:0]};
            3'd5:    result_r.sig <= (res_pi_k_c == 2'd3) ? 53'h12d97c7f3321d2 : 53'h1921fb54442d18;
            default: result_r.sig <= res_const_sig_v;
        endcase
        case (res_grs_sel_c)
            2'd1:    {result_r.guard_bit, result_r.round_bit, result_r.sticky_bit} <= {operand.guard_bit, operand.round_bit, operand.sticky_bit};
            2'd2:    {result_r.guard_bit, result_r.round_bit, result_r.sticky_bit} <= {operand_b.guard_bit, operand_b.round_bit, operand_b.sticky_bit};
            2'd3:    {result_r.guard_bit, result_r.round_bit, result_r.sticky_bit} <= {guard_r, round_r, sticky_r};
            default: {result_r.guard_bit, result_r.round_bit, result_r.sticky_bit} <= 3'b000;
        endcase
    end
end

// Non-restoring FSQRT quotient and exponent bank (reset-free sqrt_q_r -> 2:1 mux!).
always_ff @(posedge clk) begin
    if (seq_exec_valid && (uop.engine == X87_ENGINE_SQRT_ITERATE))
        sqrt_q_r <= {sqrt_q_r[54:0], sqrt_next_bit};
    else if (seq_exec_valid && (uop.prepare == X87_PREPARE_SQRT))
        sqrt_q_r <= 56'h0;

    if (seq_exec_valid && (uop.prepare == X87_PREPARE_SQRT)) begin
        sqrt_result_sign_r <= operand.sign;
        sqrt_exp_r         <= 17'sd16383 + (op_unbiased_c >>> 1);
    end
end

always_ff @(posedge clk) begin
    if (reset) begin
        sqrt_active_r    <= 1'b0;
        sqrt_neg_r       <= 1'b0;
        sqrt_zero_r      <= 1'b0;
        sqrt_pair_zero_r <= 1'b0;
    end else begin
        if (start)
            sqrt_active_r <= 1'b0;
        if (seq_exec_valid) begin
            if (uop.engine == X87_ENGINE_SQRT_ITERATE) begin
                sqrt_neg_r       <= arithmetic_result[67];
                sqrt_zero_r      <= (arithmetic_result[67:0] == 68'h0) || (sqrt_zero_r && sqrt_pair_zero_r);
                sqrt_pair_zero_r <= (sqrt_next_pair == 2'b00);
            end else if (uop.prepare == X87_PREPARE_SQRT) begin
                sqrt_active_r    <= 1'b1;
                sqrt_neg_r       <= 1'b0;
                sqrt_zero_r      <= 1'b1;
                sqrt_pair_zero_r <= operand.exp[0] ? !operand.sig[52] : (operand.sig[52:51] == 2'b00);
            end else if (uop.alu_route == X87_ALU_PREP_ROUND_DIVSQRT) begin
                sqrt_active_r <= 1'b0;
            end
        end
    end
end

endmodule
