//
// x87 Pipelined 5-Cycle Adder/Subtractor (1 op/cycle throughput, full-range 56-bit, PC=24/53/64)
//   - Stage 0 (req -> s0): unconditional operand capture (breaks top -> stack_mem_b -> s1 STA!)
//   - Stage 1 (s0  -> s1): magnitude compare, swap, exponent diff, zero-operand handling
//   - Stage 2 (s1  -> s2): 2-DSP 56b barrel right-shift with sticky + 57b add/sub
//   - Stage 3 (s2  -> s3): parallel CLZ56 + 2-DSP 56b barrel left-shift normalize
//   - Stage 4 (s3  -> done): shared exact 24b/53b IEEE-754 rounding + ovf/unf + C1 in x87_control
//
(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE AREA; -name QII_AUTO_PACKED_REGISTERS NORMAL" *)
module x87_fp_add (
    input  logic        clk,
    input  logic        reset,

    input  logic        req_valid,
    input  logic        req_cold,          // 1 = cold/poly/FPREM op (return to x87_control, no stack WB)
    input  logic [2:0]  req_dest_phys,
    input  logic [2:0]  req_dest_arch,
    input  logic [2:0]  req_seq,
    input  logic        req_a_zero,
    input  logic        req_a_sign,
    input  logic [14:0] req_a_exp,
    input  logic [52:0] req_a_sig53,
    input  logic [2:0]  req_a_grs,
    input  logic        req_b_zero,
    input  logic        req_b_sign,
    input  logic [14:0] req_b_exp,
    input  logic [52:0] req_b_sig53,
    input  logic [2:0]  req_b_grs,
    input  logic        req_sub,           // 1 = FSUB, 0 = FADD
    input  logic        req_pc24,          // 1 = 24-bit single PC, 0 = 53/64-bit PC
    input  logic [1:0]  req_rc,            // control_word[11:10] rounding mode

    output logic        s0_busy,           // 1 = FADD in stage 0 (blocks FMUL next cycle -> zero WB collision)
    output logic        busy,
    output logic [7:0]  busy_mask,         // Bitmask of physical stack slots in flight (fast ops only)
    output logic        done,
    output logic        done_cold,
    output logic [2:0]  done_dest_phys,
    output logic [2:0]  done_dest_arch,
    output logic [2:0]  done_seq,
    output logic        done_is_zero,
    output logic        done_sign,
    output logic signed [16:0] done_exp,
    output logic [52:0] done_sig53,
    output logic        done_g,
    output logic        done_s,
    output logic        done_pc24,
    output logic [1:0]  done_rc
);

    // Stage 0 registers (unconditional input capture).
    logic        s0_valid_q;
    logic        s0_cold_q;
    logic [2:0]  s0_dest_phys_q;
    logic [2:0]  s0_dest_arch_q;
    logic [2:0]  s0_seq_q;
    logic        s0_a_zero_q;
    logic        s0_a_sign_q;
    logic [14:0] s0_a_exp_q;
    logic [55:0] s0_a_sig56_q;
    logic        s0_b_zero_q;
    logic        s0_b_eff_sign_q;
    logic [14:0] s0_b_exp_q;
    logic [55:0] s0_b_sig56_q;
    logic        s0_eff_sub_q;
    logic        s0_pc24_q;
    logic [1:0]  s0_rc_q;

    // Stage 1 registers (compared & swapped operands).
    logic        s1_valid_q;
    logic        s1_cold_q;
    logic [2:0]  s1_dest_phys_q;
    logic [2:0]  s1_dest_arch_q;
    logic [2:0]  s1_seq_q;
    logic        s1_both_zero_q;
    logic        s1_small_zero_q;
    logic        s1_sign_q;
    logic [14:0] s1_exp_q;
    logic [55:0] s1_big_sig56_q;
    logic [55:0] s1_small_sig56_q;
    logic [5:0]  s1_shift_q;
    logic        s1_eff_sub_q;
    logic        s1_pc24_q;
    logic [1:0]  s1_rc_q;

    // Stage 2 registers (57-bit aligned sum/diff).
    logic        s2_valid_q;
    logic        s2_cold_q;
    logic [2:0]  s2_dest_phys_q;
    logic [2:0]  s2_dest_arch_q;
    logic [2:0]  s2_seq_q;
    logic        s2_both_zero_q;
    logic        s2_sign_q;
    logic [14:0] s2_exp_q;
    logic [56:0] s2_sum57_q;
    logic        s2_pc24_q;
    logic [1:0]  s2_rc_q;

    // Stage 3 registers (normalized 53-bit result + guard/sticky + exact zero).
    logic        s3_valid_q;
    logic        s3_cold_q;
    logic [2:0]  s3_dest_phys_q;
    logic [2:0]  s3_dest_arch_q;
    logic [2:0]  s3_seq_q;
    logic        s3_sign_q;
    logic signed [16:0] s3_exp_q;
    logic [52:0] s3_sig53_q;
    logic        s3_g_q;
    logic        s3_s_q;
    logic        s3_is_zero_q;
    logic        s3_pc24_q;
    logic [1:0]  s3_rc_q;

    // ---- Stage 1 combinational (pure FF-to-FF): magnitude compare & swap ----
    wire        both_zero   = s0_a_zero_q && s0_b_zero_q;
    wire        a_ge_b      = s0_b_zero_q ||
                              (!s0_a_zero_q &&
                               ((s0_a_exp_q > s0_b_exp_q) ||
                                ((s0_a_exp_q == s0_b_exp_q) && (s0_a_sig56_q >= s0_b_sig56_q))));
    wire        z_sign      = (s0_a_sign_q == s0_b_eff_sign_q) ? s0_a_sign_q : (s0_rc_q == 2'b01);
    wire        l_sign      = both_zero ? z_sign : (a_ge_b ? s0_a_sign_q : s0_b_eff_sign_q);
    wire [14:0] l_exp       = a_ge_b ? s0_a_exp_q   : s0_b_exp_q;
    wire [55:0] l_big_sig   = a_ge_b ? s0_a_sig56_q : s0_b_sig56_q;
    wire [55:0] l_sm_sig    = a_ge_b ? s0_b_sig56_q : s0_a_sig56_q;
    wire [14:0] l_diff      = a_ge_b ? (s0_a_exp_q - s0_b_exp_q) : (s0_b_exp_q - s0_a_exp_q);
    wire [5:0]  l_shift     = (l_diff > 15'd55) ? 6'd55 : l_diff[5:0];
    wire        l_sm_zero   = s0_a_zero_q || s0_b_zero_q;

    // ---- Stage 2 combinational: 2-DSP 56b barrel right-shift with sticky + 57b add/sub ----
    wire [55:0] rsh_in56   = s1_small_sig56_q;
    wire [55:0] rsh_s5     = s1_shift_q[5] ? {32'd0, rsh_in56[55:32]} : rsh_in56;
    wire        rsh_st5    = s1_shift_q[5] && (|rsh_in56[31:0]);
    wire [55:0] rsh_s4     = s1_shift_q[4] ? {16'd0, rsh_s5[55:16]} : rsh_s5;
    wire        rsh_st4    = rsh_st5 || (s1_shift_q[4] && (|rsh_s5[15:0]));
    wire [3:0]  rsh_fl4    = 4'd15 - s1_shift_q[3:0];
    wire [15:0] rsh_pow2   = 16'd1 << rsh_fl4;
    // 2x Cyclone V dual-18x18 DSP blocks (18x16 + 18x16 + 18x16 + 2x16 = 56x16)
    (* multstyle = "dsp" *) wire [33:0] rsh_p0 = rsh_s4[17:0]  * rsh_pow2;
    (* multstyle = "dsp" *) wire [33:0] rsh_p1 = rsh_s4[35:18] * rsh_pow2;
    (* multstyle = "dsp" *) wire [33:0] rsh_p2 = rsh_s4[53:36] * rsh_pow2;
    wire [17:0] rsh_p3     = rsh_s4[55:54] * rsh_pow2;
    wire [70:0] rsh_v71    = {rsh_p3[16:0], 54'd0} | {1'b0, rsh_p2, 36'd0} | {19'd0, rsh_p1, 18'd0} | {37'd0, rsh_p0};
    wire [55:0] rsh_s0     = rsh_v71[70:15];
    wire        rsh_st0    = rsh_st4 || (|rsh_v71[14:0]);
    wire [55:0] small56    = s1_small_zero_q ? 56'd0 : {rsh_s0[55:1], rsh_s0[0] | rsh_st0};
    wire [55:0] big56      = s1_big_sig56_q;
    wire [56:0] s1_sum57   = s1_eff_sub_q ? ({1'b0, big56} - {1'b0, small56})
                                          : ({1'b0, big56} + {1'b0, small56});

    // ---- Stage 3 combinational: Parallel CLZ56 + 2-DSP 56b barrel left-shift normalize ----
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
        logic       nz3, nz2, nz1;
        logic [3:0] c3, c2, c1, c0;
        begin
            nz3 = |v[55:40]; nz2 = |v[39:24]; nz1 = |v[23:8];
            c3  = clz16_fn(v[55:40]);
            c2  = clz16_fn(v[39:24]);
            c1  = clz16_fn(v[23:8]);
            c0  = clz16_fn({v[7:0], 8'd0});
            clz56_fn = nz3 ? {2'd0, c3} : nz2 ? {2'd1, c2} : nz1 ? {2'd2, c1} : {2'd3, c0};
        end
    endfunction

    wire        s2_is_zero = s2_both_zero_q || (s2_sum57_q == 57'd0);
    wire        s2_carry   = s2_sum57_q[56];
    wire [5:0]  s2_clz     = clz56_fn(s2_sum57_q[55:0]);
    // Coarse 16-bit chunk shift driven directly by 3-bit chunk-nonzero flags (parallel with clz16_fn!),
    // followed by 2-level LUT fine shift (0..15) replacing 3 DSP multipliers (-2.5 ns, -3 DSPs!).
    wire        s2_nz3     = |s2_sum57_q[55:40];
    wire        s2_nz2     = |s2_sum57_q[39:24];
    wire        s2_nz1     = |s2_sum57_q[23:8];
    wire [55:0] lsh_c16    = s2_nz3 ? s2_sum57_q[55:0]
                           : s2_nz2 ? {s2_sum57_q[39:0], 16'd0}
                           : s2_nz1 ? {s2_sum57_q[23:0], 32'd0}
                                    : {s2_sum57_q[7:0],  48'd0};
    wire [55:0] lsh_s2     = (s2_clz[3:2] == 2'd0) ? lsh_c16 :
                             (s2_clz[3:2] == 2'd1) ? {lsh_c16[51:0],  4'd0} :
                             (s2_clz[3:2] == 2'd2) ? {lsh_c16[47:0],  8'd0} :
                                                     {lsh_c16[43:0], 12'd0};
    wire [55:0] lsh_res56  = (s2_clz[1:0] == 2'd0) ? lsh_s2 :
                             (s2_clz[1:0] == 2'd1) ? {lsh_s2[54:0], 1'd0} :
                             (s2_clz[1:0] == 2'd2) ? {lsh_s2[53:0], 2'd0} :
                                                     {lsh_s2[52:0], 3'd0};

    wire [52:0] s2_norm53  = s2_carry ? s2_sum57_q[56:4] : lsh_res56[55:3];
    wire        s2_norm_g  = s2_carry ? s2_sum57_q[3]    : lsh_res56[2];
    wire        s2_norm_s  = s2_carry ? (|s2_sum57_q[2:0]) : (|lsh_res56[1:0]);
    wire signed [16:0] s2_norm_e = s2_carry
                                 ? ($signed({2'b00, s2_exp_q}) + 17'sd1)
                                 : ($signed({2'b00, s2_exp_q}) - $signed({11'd0, s2_clz}));
    wire        s2_out_sgn = s2_both_zero_q ? s2_sign_q :
                             (s2_sum57_q == 57'd0) ? (s2_rc_q == 2'b01) : s2_sign_q;

    // Unrounded 53-bit result passed to x87_control's single shared IEEE-754 rounder.
    assign s0_busy        = s0_valid_q;
    assign busy           = s0_valid_q || s1_valid_q || s2_valid_q || s3_valid_q;
    assign busy_mask      = ((s0_valid_q && !s0_cold_q) ? (8'd1 << s0_dest_phys_q) : 8'd0) |
                            ((s1_valid_q && !s1_cold_q) ? (8'd1 << s1_dest_phys_q) : 8'd0) |
                            ((s2_valid_q && !s2_cold_q) ? (8'd1 << s2_dest_phys_q) : 8'd0) |
                            ((s3_valid_q && !s3_cold_q) ? (8'd1 << s3_dest_phys_q) : 8'd0);
    assign done           = s3_valid_q;
    assign done_cold      = s3_cold_q;
    assign done_dest_phys = s3_dest_phys_q;
    assign done_dest_arch = s3_dest_arch_q;
    assign done_seq       = s3_seq_q;
    assign done_is_zero   = s3_is_zero_q;
    assign done_sign      = s3_sign_q;
    assign done_exp       = s3_exp_q;
    assign done_sig53     = s3_sig53_q;
    assign done_g         = s3_g_q;
    assign done_s         = s3_s_q;
    assign done_pc24      = s3_pc24_q;
    assign done_rc        = s3_rc_q;

    // Unconditional pipeline data FFs (zero reset/clock-enable -> free ALM register packing!).
    always_ff @(posedge clk) begin
        s0_cold_q       <= req_cold;
        s0_dest_phys_q  <= req_dest_phys;
        s0_dest_arch_q  <= req_dest_arch;
        s0_seq_q        <= req_seq;
        s0_a_zero_q     <= req_a_zero;
        s0_a_sign_q     <= req_a_sign;
        s0_a_exp_q      <= req_a_exp;
        s0_a_sig56_q    <= {req_a_sig53, req_a_grs};
        s0_b_zero_q     <= req_b_zero;
        s0_b_eff_sign_q <= req_b_sign ^ req_sub;
        s0_b_exp_q      <= req_b_exp;
        s0_b_sig56_q    <= {req_b_sig53, req_b_grs};
        s0_eff_sub_q    <= req_a_sign ^ req_b_sign ^ req_sub;
        s0_pc24_q       <= req_pc24;
        s0_rc_q         <= req_rc;

        s1_cold_q        <= s0_cold_q;
        s1_dest_phys_q   <= s0_dest_phys_q;
        s1_dest_arch_q   <= s0_dest_arch_q;
        s1_seq_q         <= s0_seq_q;
        s1_both_zero_q   <= both_zero;
        s1_small_zero_q  <= l_sm_zero;
        s1_sign_q        <= l_sign;
        s1_exp_q         <= l_exp;
        s1_big_sig56_q   <= l_big_sig;
        s1_small_sig56_q <= l_sm_sig;
        s1_shift_q       <= l_shift;
        s1_eff_sub_q     <= s0_eff_sub_q;
        s1_pc24_q        <= s0_pc24_q;
        s1_rc_q          <= s0_rc_q;

        s2_cold_q       <= s1_cold_q;
        s2_dest_phys_q  <= s1_dest_phys_q;
        s2_dest_arch_q  <= s1_dest_arch_q;
        s2_seq_q        <= s1_seq_q;
        s2_both_zero_q  <= s1_both_zero_q;
        s2_sign_q       <= s1_sign_q;
        s2_exp_q        <= s1_exp_q;
        s2_sum57_q      <= s1_sum57;
        s2_pc24_q       <= s1_pc24_q;
        s2_rc_q         <= s1_rc_q;

        s3_cold_q       <= s2_cold_q;
        s3_dest_phys_q  <= s2_dest_phys_q;
        s3_dest_arch_q  <= s2_dest_arch_q;
        s3_seq_q        <= s2_seq_q;
        s3_sign_q       <= s2_out_sgn;
        s3_exp_q        <= s2_norm_e;
        s3_sig53_q      <= s2_norm53;
        s3_g_q          <= s2_norm_g;
        s3_s_q          <= s2_norm_s;
        s3_is_zero_q    <= s2_is_zero;
        s3_pc24_q       <= s2_pc24_q;
        s3_rc_q         <= s2_rc_q;
    end

    always_ff @(posedge clk) begin
        if (reset) begin
            s0_valid_q <= 1'b0;
            s1_valid_q <= 1'b0;
            s2_valid_q <= 1'b0;
            s3_valid_q <= 1'b0;
        end else begin
            s0_valid_q <= req_valid;
            s1_valid_q <= s0_valid_q;
            s2_valid_q <= s1_valid_q;
            s3_valid_q <= s2_valid_q;
        end
    end

endmodule
