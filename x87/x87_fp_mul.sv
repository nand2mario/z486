//
// x87 Pipelined 4-Cycle 4-DSP Multiplier (1 op/cycle throughput, full-range 56x56)
//   - Matches x87_fp_add latency so mul_done and add_done are
//     mathematically mutually exclusive (single shared writeback port!).
//   - Stage 1 (req -> s1): register operands & metadata (DSP input reg)
//   - Stage 2 (s1  -> s2): 4x Cyclone V 27x27 DSPs registered (54x54) + 2-bit GRS tail
//   - Stage 3 (s2  -> s3): 3:2 CSA + 81b add + 1b normalize (exact 56x56 = 112-bit product!)
//   - Stage 4 (s3  -> done): shared exact 24b/53b IEEE-754 rounding + ovf/unf in x87_control
//
(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE AREA; -name QII_AUTO_PACKED_REGISTERS NORMAL" *)
module x87_fp_mul (
    input  logic        clk,
    input  logic        reset,

    input  logic        req_valid,
    input  logic        req_cold,          // 1 = cold/poly/FPREM op (return to x87_control, no stack WB)
    input  logic [2:0]  req_dest_phys,
    input  logic [2:0]  req_dest_arch,
    input  logic [2:0]  req_seq,
    input  logic        req_is_zero,
    input  logic        req_sign,
    input  logic [14:0] req_a_exp,
    input  logic [52:0] req_a_sig,
    input  logic [2:0]  req_a_grs,
    input  logic [14:0] req_b_exp,
    input  logic [52:0] req_b_sig,
    input  logic [2:0]  req_b_grs,
    input  logic        req_pc24,          // 1 = 24-bit single PC, 0 = 53/64-bit PC
    input  logic [1:0]  req_rc,            // control_word[11:10] rounding mode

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

    // Stage 1 registers: s1_a54_q / s1_b54_q feed ONLY the 4 DSP multipliers and auto-merge with u_fp_add!
    logic        s1_valid_q;
    logic        s1_cold_q;
    logic [2:0]  s1_dest_phys_q;
    logic [2:0]  s1_dest_arch_q;
    logic [2:0]  s1_seq_q;
    logic        s1_zero_q;
    logic        s1_sign_q;
    logic signed [16:0] s1_exp_q;
    logic [53:0] s1_a54_q;
    logic [53:0] s1_b54_q;
    logic [10:0] s1_thi_q;
    logic        s1_tlo_nz_q;
    logic        s1_pc24_q;
    logic [1:0]  s1_rc_q;

    // Stage 2 registers (DSP output registers: p00, p01, p10, p11).
    logic        s2_valid_q;
    logic        s2_cold_q;
    logic [2:0]  s2_dest_phys_q;
    logic [2:0]  s2_dest_arch_q;
    logic [2:0]  s2_seq_q;
    logic        s2_zero_q;
    logic        s2_sign_q;
    logic signed [16:0] s2_exp_q;
    logic [53:0] s2_p00_q;
    logic [53:0] s2_p01_q;
    logic [53:0] s2_p10_q;
    logic [53:0] s2_p11_q;
    logic [10:0] s2_thi_q;
    logic        s2_tlo_nz_q;
    logic        s2_pc24_q;
    logic [1:0]  s2_rc_q;

    // Stage 3 registers (normalized 53-bit product + guard/sticky).
    logic        s3_valid_q;
    logic        s3_cold_q;
    logic [2:0]  s3_dest_phys_q;
    logic [2:0]  s3_dest_arch_q;
    logic [2:0]  s3_seq_q;
    logic        s3_zero_q;
    logic        s3_sign_q;
    logic signed [16:0] s3_exp_q;
    logic [52:0] s3_sig53_q;
    logic        s3_g_q;
    logic        s3_s_q;
    logic        s3_pc24_q;
    logic [1:0]  s3_rc_q;

    // 4x Cyclone V 27x27 DSPs: (27 + 27) x (27 + 27) = 54x54, registered at both input and output!
    (* multstyle = "dsp" *) wire [53:0] p00 = s1_a54_q[26:0]  * s1_b54_q[26:0];
    (* multstyle = "dsp" *) wire [53:0] p01 = s1_a54_q[26:0]  * s1_b54_q[53:27];
    (* multstyle = "dsp" *) wire [53:0] p10 = s1_a54_q[53:27] * s1_b54_q[26:0];
    (* multstyle = "dsp" *) wire [53:0] p11 = s1_a54_q[53:27] * s1_b54_q[53:27];

    // Tiny 8-bit cold GRS tail computed BEFORE s1_a54_q/s1_b54_q (~25 ALUTs, keeps 100% FF merge!).
    wire [9:0]  t_ab    = (req_b_grs[0] ? {2'd0, req_a_sig[52:45]} : 10'd0) +
                          (req_b_grs[1] ? {1'b0, req_a_sig[52:45], 1'b0} : 10'd0);
    wire [9:0]  t_ba    = (req_a_grs[0] ? {2'd0, req_b_sig[52:45]} : 10'd0) +
                          (req_a_grs[1] ? {1'b0, req_b_sig[52:45], 1'b0} : 10'd0);
    wire [10:0] t_hi11  = {1'b0, t_ab} + {1'b0, t_ba};

    // Stage 3 combinational: zero-overlap 3:2 CSA + 81b add + 1b normalize (compact ~260-ALUT structure!).
    wire        lo31_nz = (|s2_p00_q[26:0]) || s2_tlo_nz_q;
    wire [80:0] ev81    = {s2_p11_q, s2_p00_q[53:27]};
    wire [80:0] o1_81   = {27'd0, s2_p01_q};
    wire [80:0] o2_81   = {27'd0, s2_p10_q};
    wire [80:0] csa_s   = ev81 ^ o1_81 ^ o2_81;
    wire [80:0] csa_c   = (ev81 & o1_81) | (ev81 & o2_81) | (o1_81 & o2_81);
    wire [80:0] hi81    = csa_s + {csa_c[79:0], 1'b0} + {53'd0, s2_thi_q, 17'd0};

    wire        s2_ovf     = hi81[80];
    wire [52:0] s2_norm53  = s2_ovf ? hi81[80:28] : hi81[79:27];
    wire        s2_norm_g  = s2_ovf ? hi81[27]    : hi81[26];
    wire        s2_norm_s  = s2_ovf ? ((|hi81[26:0]) || lo31_nz)
                                    : ((|hi81[25:0]) || lo31_nz);
    wire signed [16:0] s2_norm_e = s2_ovf ? (s2_exp_q + 17'sd1) : s2_exp_q;

    // Unrounded result passed to x87_control's single shared IEEE-754 rounder.
    assign busy           = s1_valid_q || s2_valid_q || s3_valid_q;
    assign busy_mask      = ((s1_valid_q && !s1_cold_q) ? (8'd1 << s1_dest_phys_q) : 8'd0) |
                            ((s2_valid_q && !s2_cold_q) ? (8'd1 << s2_dest_phys_q) : 8'd0) |
                            ((s3_valid_q && !s3_cold_q) ? (8'd1 << s3_dest_phys_q) : 8'd0);
    assign done           = s3_valid_q;
    assign done_cold      = s3_cold_q;
    assign done_dest_phys = s3_dest_phys_q;
    assign done_dest_arch = s3_dest_arch_q;
    assign done_seq       = s3_seq_q;
    assign done_is_zero   = s3_zero_q;
    assign done_sign      = s3_sign_q;
    assign done_exp       = s3_exp_q;
    assign done_sig53     = s3_sig53_q;
    assign done_g         = s3_g_q;
    assign done_s         = s3_s_q;
    assign done_pc24      = s3_pc24_q;
    assign done_rc        = s3_rc_q;

    wire signed [16:0] launch_exp = $signed({2'b00, req_a_exp}) + $signed({2'b00, req_b_exp}) - 17'sd16383;

    // Unconditional pipeline registers (zero reset/enable -> DSP packing + free ALM register packing!).
    always_ff @(posedge clk) begin
        s1_a54_q       <= {req_a_sig, req_a_grs[2]};
        s1_b54_q       <= {req_b_sig, req_b_grs[2]};
        s1_thi_q       <= t_hi11;
        s1_tlo_nz_q    <= (|req_a_grs[1:0]) || (|req_b_grs[1:0]);
        s1_cold_q      <= req_cold;
        s1_dest_phys_q <= req_dest_phys;
        s1_dest_arch_q <= req_dest_arch;
        s1_seq_q       <= req_seq;
        s1_zero_q      <= req_is_zero;
        s1_sign_q      <= req_sign;
        s1_exp_q       <= launch_exp;
        s1_pc24_q      <= req_pc24;
        s1_rc_q        <= req_rc;

        s2_p00_q       <= p00;
        s2_p01_q       <= p01;
        s2_p10_q       <= p10;
        s2_p11_q       <= p11;
        s2_thi_q       <= s1_thi_q;
        s2_tlo_nz_q    <= s1_tlo_nz_q;
        s2_cold_q      <= s1_cold_q;
        s2_dest_phys_q <= s1_dest_phys_q;
        s2_dest_arch_q <= s1_dest_arch_q;
        s2_seq_q       <= s1_seq_q;
        s2_zero_q      <= s1_zero_q;
        s2_sign_q      <= s1_sign_q;
        s2_exp_q       <= s1_exp_q;
        s2_pc24_q      <= s1_pc24_q;
        s2_rc_q        <= s1_rc_q;

        s3_cold_q      <= s2_cold_q;
        s3_dest_phys_q <= s2_dest_phys_q;
        s3_dest_arch_q <= s2_dest_arch_q;
        s3_seq_q       <= s2_seq_q;
        s3_zero_q      <= s2_zero_q;
        s3_sign_q      <= s2_sign_q;
        s3_exp_q       <= s2_norm_e;
        s3_sig53_q     <= s2_norm53;
        s3_g_q         <= s2_norm_g;
        s3_s_q         <= s2_norm_s;
        s3_pc24_q      <= s2_pc24_q;
        s3_rc_q        <= s2_rc_q;
    end

    always_ff @(posedge clk) begin
        if (reset) begin
            s1_valid_q <= 1'b0;
            s2_valid_q <= 1'b0;
            s3_valid_q <= 1'b0;
        end else begin
            s1_valid_q <= req_valid;
            s2_valid_q <= s1_valid_q;
            s3_valid_q <= s2_valid_q;
        end
    end

endmodule
