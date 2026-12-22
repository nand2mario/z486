//
// z486x EU2 Sidecar: Registered Barrel Shifter/Rotator, 3-DSP Multiplier & Non-Restoring Divider
//
`include "z486_platform.svh"
`include "z486_types.svh"

(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE AREA; -name QII_AUTO_PACKED_REGISTERS NORMAL" *)
module z486_eu2_sidecar (
    input  logic        clk,
    input  logic        reset_n,

    input  logic        start,
    input  logic [5:0]  op,          // OP_SHIFT_MAR, OP_SHL..OP_SHRD, OP_MUL..OP_IDIV
    input  logic [1:0]  sz_enc,      // 0=8b, 1=16b, 2=32b
    input  logic [2:0]  mar_reg,     // ModR/M reg[2:0] for OP_SHIFT_MAR (0..7 = ROL..SAR)
    input  logic [2:0]  flag_ctl,
    input  logic [14:0] imm15,       // imm15==1 -> 2/3-operand IMUL (do not write T0)
    input  logic [31:0] src_a,       // value / dividend low (or AX for 8b DIV)
    input  logic [31:0] src_b,       // count / multiplier / dividend high (or divisor8 for 8b DIV)
    input  logic [31:0] t1_in,       // divisor for 16/32b DIV/IDIV, or count for 3-op SHLD/SHRD
    input  logic [31:0] eflags_in,

    output logic        busy,
    output logic        done,
    output logic        div_fault,   // #DE (vector 0) on DIV/IDIV divide-by-zero or overflow
    output logic [31:0] res_out,
    output logic        t0_we,
    output logic [31:0] t0_out,
    output logic        eflags_we,
    output logic [31:0] eflags_out
);

    typedef enum logic [2:0] {
        S_IDLE      = 3'd0,
        S_SHIFT_A   = 3'd1,
        S_MUL_W     = 3'd2,
        S_DIV_RUN   = 3'd3,
        S_DIV_END   = 3'd4,
        S_DIV_INIT  = 3'd5,
        S_SHIFT_B   = 3'd6,
        S_SHIFT_RUN = 3'd7
    } state_t;

    state_t      state;
    logic [5:0]  op_r;
    logic [1:0]  sz_r;
    logic [2:0]  fctl_r;
    logic        two_op_imul_r;
    logic [2:0]  sh_sop_r;
    logic        sh_is_shxd_r, sh_shxd_right_r;
    logic [31:0] a_r, b_r, c_r, efl_r;

    // Compact 1-bit/cycle iterative shift/rotate/SHLD/SHRD registers (fast reg shifts run 1c in z486.sv!)
    logic [4:0]  sh_cnt_r;
    logic        sh_orig1_r, sh_orig_nz_r, sh_cf_r, sh_orig_msb_r;

    // -------------------------------------------------------------------------
    // Compact Iterative Shift / Rotate / SHLD / SHRD Flag & Result Evaluator
    // -------------------------------------------------------------------------
    function automatic logic odd_par8_n(input logic [7:0] b);
        begin
            odd_par8_n = ~(^b);
        end
    endfunction

    logic [31:0] sh_res_comb;
    logic [31:0] sh_efl_comb;
    logic        sh_efl_we_comb;

    always_comb begin
        logic [31:0] res;
        logic        cf, of_f, zf, sf, pf, new_msb, new_msb1;
        logic        upd_szp, upd_cf_of, clr_af;

        res            = a_r;
        cf             = sh_cf_r;
        of_f           = efl_r[EFL_BIT_OF];
        new_msb        = (sz_r == 2'd0) ? res[7] : (sz_r == 2'd1) ? res[15] : res[31];
        new_msb1       = (sz_r == 2'd0) ? res[6] : (sz_r == 2'd1) ? res[14] : res[30];
        sh_efl_comb    = efl_r;
        sh_efl_we_comb = 1'b0;
        upd_szp        = 1'b0;
        upd_cf_of      = 1'b0;
        clr_af         = 1'b0;

        if (sh_orig_nz_r) begin
            if (sh_is_shxd_r) begin
                if (sh_orig1_r) of_f = sh_orig_msb_r ^ new_msb;
                upd_szp = (fctl_r != FLG_NONE);
            end else begin
                case (sh_sop_r)
                    3'd0: begin // ROL
                        if (sh_orig1_r) of_f = new_msb ^ cf;
                        upd_cf_of = (fctl_r == FLG_SHIFT);
                    end
                    3'd1: begin // ROR
                        if (sh_orig1_r) of_f = new_msb ^ new_msb1;
                        upd_cf_of = (fctl_r == FLG_SHIFT);
                    end
                    3'd2: begin // RCL
                        if (sh_orig1_r) of_f = new_msb ^ cf;
                        upd_cf_of = (fctl_r == FLG_SHIFT);
                    end
                    3'd3: begin // RCR
                        if (sh_orig1_r) of_f = sh_orig_msb_r ^ efl_r[EFL_BIT_CF];
                        upd_cf_of = (fctl_r == FLG_SHIFT);
                    end
                    3'd4, 3'd6: begin // SHL / SAL
                        if (sh_orig1_r) of_f = new_msb ^ cf;
                        upd_szp = (fctl_r == FLG_SHIFT);
                        clr_af  = 1'b1;
                    end
                    default: begin // SHR (5) or SAR (7)
                        if (sh_orig1_r) of_f = (sh_sop_r == 3'd5) ? sh_orig_msb_r : 1'b0;
                        upd_szp = (fctl_r == FLG_SHIFT);
                        clr_af  = 1'b1;
                    end
                endcase
            end
        end

        zf = (res == 32'd0);
        sf = new_msb;
        pf = odd_par8_n(res[7:0]);
        if (upd_szp) begin
            sh_efl_comb = (efl_r & (clr_af ? ~32'h0000_08D5 : ~32'h0000_08C5)) |
                          (cf ? 32'h1 : 32'd0) | (pf ? 32'h4 : 32'd0) |
                          (zf ? 32'h40 : 32'd0) | (sf ? 32'h80 : 32'd0) |
                          (of_f ? 32'h800 : 32'd0);
            sh_efl_we_comb = 1'b1;
        end else if (upd_cf_of) begin
            sh_efl_comb    = (efl_r & ~32'h0000_0801) | (cf ? 32'h1 : 32'd0) | (of_f ? 32'h800 : 32'd0);
            sh_efl_we_comb = 1'b1;
        end

        sh_res_comb = res;
    end

    // -------------------------------------------------------------------------
    // 3-DSP Multiplier (`dsp_mul.sv`)
    // -------------------------------------------------------------------------
    wire        mul_start_pulse = start && (op == OP_MUL || op == OP_IMUL);
    wire [63:0] mul_prod;
    wire        mul_done;

    dsp_mul u_dsp_mul (
        .clk          (clk),
        .reset_n      (reset_n),
        .start        (mul_start_pulse),
        .op_size      (sz_enc),
        .is_signed    (op == OP_IMUL),
        .multiplicand (src_a),
        .multiplier   (src_b),
        .product      (mul_prod),
        .done         (mul_done),
        .active       ()
    );

    // -------------------------------------------------------------------------
    // Parallel 2-Bit/Cycle Non-Restoring + 4-Bit Leading-Zero-Skip Divider
    // Reuses mutually-exclusive `a_r/b_r/c_r` for `div_q/div_r/div_d` (-96 FFs)
    // and `efl_r` for final `div_step_efl` (-32 FFs).
    // -------------------------------------------------------------------------
    logic [5:0]  div_rem_steps;
    wire  [31:0] div_q = a_r;
    wire  [31:0] div_r = b_r;
    wire  [31:0] div_d = c_r;
    logic [33:0] div_3d_r;
    logic        div_r_nonneg;
    logic        div_signed;
    logic        div_neg_q, div_neg_r;
    logic        div_ovf_pre;

    // 1-bit non-restoring step (exact 386 flags on final step + restore in S_DIV_END)
    // and parallel 2-bit non-restoring step (single 36-bit carry chain depth!).
    logic [31:0] div_q_next, div_r_next;
    logic        div_rn_next;
    logic [31:0] div_q_next2, div_r_next2;
    logic        div_rn_next2;
    logic [31:0] div_step_efl;

    always_comb begin
        logic [31:0] wmask32, a_s, res_s;
        logic [35:0] r_s36, r1_sh36, r1_a36, r1_res36, r2_sh36, r2_3d36, r2_1d36, r2_res36;
        logic        q_msb, q_msb1, q1_bit, q0_bit;
        logic        a_msb, b_msb, res_msb, carry, pf, af, zf, sf, of_d;

        case (sz_r)
            2'd0: begin
                wmask32 = 32'h0000_00FF;
                q_msb   = div_q[7];
                q_msb1  = div_q[6];
            end
            2'd1: begin
                wmask32 = 32'h0000_FFFF;
                q_msb   = div_q[15];
                q_msb1  = div_q[14];
            end
            default: begin
                wmask32 = 32'hFFFF_FFFF;
                q_msb   = div_q[31];
                q_msb1  = div_q[30];
            end
        endcase

        // Shared 1-bit step + S_DIV_END restore + parallel 2-bit non-restoring step
        r_s36        = div_r_nonneg ? {4'd0, (div_r & wmask32)}
                                    : {4'hF, (div_r & wmask32) | ~wmask32};
        r1_sh36      = {r_s36[34:0], q_msb};
        r1_a36       = (state == S_DIV_END) ? {4'd0, div_r} : r1_sh36;
        r1_res36     = ((state != S_DIV_END) && div_r_nonneg) ? (r1_a36 - {4'd0, div_d}) : (r1_a36 + {4'd0, div_d});
        q1_bit       = ~r1_res36[35];

        div_rn_next  = q1_bit;
        div_q_next   = ({div_q[30:0], q1_bit}) & wmask32;
        div_r_next   = r1_res36[31:0] & wmask32;

        r2_sh36      = {r_s36[33:0], q_msb, q_msb1};
        r2_3d36      = div_r_nonneg ? (r2_sh36 - {2'd0, div_3d_r}) : (r2_sh36 + {2'd0, div_3d_r});
        r2_1d36      = div_r_nonneg ? (r2_sh36 - {4'd0, div_d})    : (r2_sh36 + {4'd0, div_d});
        r2_res36     = (q1_bit == div_r_nonneg) ? r2_3d36 : r2_1d36;
        q0_bit       = ~r2_res36[35];

        div_rn_next2 = q0_bit;
        div_q_next2  = ({div_q[29:0], q1_bit, q0_bit}) & wmask32;
        div_r_next2  = r2_res36[31:0] & wmask32;

        a_s     = r1_sh36[31:0] & wmask32;
        res_s   = div_r_next;
        a_msb   = (sz_r == 2'd0) ? a_s[7]   : (sz_r == 2'd1) ? a_s[15]   : a_s[31];
        b_msb   = (sz_r == 2'd0) ? div_d[7] : (sz_r == 2'd1) ? div_d[15] : div_d[31];
        res_msb = (sz_r == 2'd0) ? res_s[7] : (sz_r == 2'd1) ? res_s[15] : res_s[31];
        carry   = (sz_r == 2'd0) ? (r1_res36[8]  ^ r1_sh36[8])  :
                  (sz_r == 2'd1) ? (r1_res36[16] ^ r1_sh36[16]) :
                                   (r1_res36[32] ^ r1_sh36[32]);
        pf      = odd_par8_n(res_s[7:0]);
        af      = ((a_s ^ div_d ^ res_s) & 32'h10) != 32'd0;
        zf      = (res_s == 32'd0);
        sf      = res_msb;
        of_d    = div_r_nonneg ? ((a_msb ^ b_msb) && (a_msb ^ res_msb))
                               : ((~(a_msb ^ b_msb)) && (a_msb ^ res_msb));

        div_step_efl = (efl_r & ~32'h0000_08D5) |
                       (carry ? 32'h001 : 32'd0) |
                       (pf    ? 32'h004 : 32'd0) |
                       (af    ? 32'h010 : 32'd0) |
                       (zf    ? 32'h040 : 32'd0) |
                       (sf    ? 32'h080 : 32'd0) |
                       (of_d  ? 32'h800 : 32'd0);
    end

    // -------------------------------------------------------------------------
    // Main EU2 State Machine (direct registered dsp_mul completion on S_MUL_W;
    // reuses a_r/b_r/efl_r for shift/div outputs -> deletes 96 redundant FFs!)
    // -------------------------------------------------------------------------
    logic        done_r, div_fault_r, t0_we_r, eflags_we_r;

    logic        mul_fire_c, mul_t0_we_c, mul_efl_we_c;
    logic [31:0] mul_res_c, mul_t0_c, mul_efl_c;
    always_comb begin
        logic        ov;
        logic [31:0] lo_v, hi_v;
        mul_fire_c   = (state == S_MUL_W) && mul_done;
        mul_t0_we_c  = 1'b0;
        mul_t0_c     = 32'd0;
        if (sz_r == 2'd0) begin
            lo_v = {16'd0, mul_prod[39:24]};
            hi_v = 32'd0;
            ov   = (op_r == OP_IMUL) ? (mul_prod[39:32] != {8{mul_prod[31]}})
                                     : (mul_prod[39:32] != 8'd0);
        end else if (sz_r == 2'd1) begin
            lo_v        = {16'd0, mul_prod[31:16]};
            hi_v        = {16'd0, mul_prod[47:32]};
            ov          = (op_r == OP_IMUL) ? (mul_prod[47:32] != {16{mul_prod[31]}})
                                            : (mul_prod[47:32] != 16'd0);
            mul_t0_we_c = !two_op_imul_r;
            mul_t0_c    = hi_v;
        end else begin
            lo_v        = mul_prod[31:0];
            hi_v        = mul_prod[63:32];
            ov          = (op_r == OP_IMUL) ? (mul_prod[63:32] != {32{mul_prod[31]}})
                                            : (mul_prod[63:32] != 32'd0);
            mul_t0_we_c = !two_op_imul_r;
            mul_t0_c    = hi_v;
        end
        mul_res_c    = lo_v;
        mul_efl_we_c = (fctl_r != FLG_NONE);
        mul_efl_c    = (efl_r & ~32'h0000_0801) | (ov ? 32'h0000_0801 : 32'd0);
    end

    assign busy       = (state != S_IDLE);
    assign done       = done_r || mul_fire_c;
    assign div_fault  = div_fault_r;
    assign res_out    = mul_fire_c ? mul_res_c    : a_r;
    assign t0_we      = mul_fire_c ? mul_t0_we_c  : t0_we_r;
    assign t0_out     = mul_fire_c ? mul_t0_c     : b_r;
    assign eflags_we  = mul_fire_c ? mul_efl_we_c : eflags_we_r;
    assign eflags_out = mul_fire_c ? mul_efl_c    : efl_r;

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            state         <= S_IDLE;
            done_r        <= 1'b0;
            div_fault_r   <= 1'b0;
            t0_we_r       <= 1'b0;
            eflags_we_r   <= 1'b0;
            op_r          <= 6'd0;
            sz_r          <= 2'd0;
            fctl_r          <= 3'd0;
            two_op_imul_r   <= 1'b0;
            sh_sop_r        <= 3'd0;
            sh_is_shxd_r    <= 1'b0;
            sh_shxd_right_r <= 1'b0;
            a_r             <= 32'd0;
            b_r           <= 32'd0;
            c_r           <= 32'd0;
            efl_r         <= 32'd2;
            sh_cnt_r      <= 5'd0;
            sh_orig1_r    <= 1'b0;
            sh_orig_nz_r  <= 1'b0;
            sh_cf_r       <= 1'b0;
            sh_orig_msb_r <= 1'b0;
            div_rem_steps <= 6'd0;
            div_3d_r      <= 34'd0;
            div_r_nonneg  <= 1'b1;
            div_signed    <= 1'b0;
            div_neg_q     <= 1'b0;
            div_neg_r     <= 1'b0;
            div_ovf_pre   <= 1'b0;
        end else begin
            done_r      <= 1'b0;
            div_fault_r <= 1'b0;
            t0_we_r     <= 1'b0;
            eflags_we_r <= 1'b0;

            case (state)
                S_IDLE: begin
                    if (start) begin
                        op_r          <= op;
                        sz_r          <= sz_enc;
                        fctl_r          <= flag_ctl;
                        two_op_imul_r   <= (imm15 == 15'd1);
                        sh_is_shxd_r    <= (op == OP_SHLD || op == OP_SHRD);
                        sh_shxd_right_r <= (op == OP_SHRD);
                        sh_sop_r        <= (op == OP_SHL) ? 3'd4 :
                                           (op == OP_SHR) ? 3'd5 :
                                           (op == OP_SAR) ? 3'd7 : mar_reg;
                        a_r             <= src_a;
                        b_r           <= src_b;
                        c_r           <= t1_in;
                        efl_r         <= eflags_in;

                        if (op == OP_MUL || op == OP_IMUL) begin
                            state <= S_MUL_W;
                        end else if (op == OP_DIV || op == OP_IDIV) begin
                            div_signed <= (op == OP_IDIV);
                            state      <= S_DIV_INIT;
                        end else begin
                            state <= S_SHIFT_A;
                        end
                    end
                end

                S_DIV_INIT: begin
                    logic        neg_dvd, neg_dvs, ovf_init;
                    logic [63:0] raw64, u_dvd;
                    logic [31:0] raw_dvs, u_dvs, u_lo, u_hi, u_lo_norm;
                    logic [5:0]  init_steps;

                    if (sz_r == 2'd0) begin
                        neg_dvd    = div_signed && a_r[15];
                        neg_dvs    = div_signed && b_r[7];
                        init_steps = 6'd8;
                    end else if (sz_r == 2'd1) begin
                        neg_dvd    = div_signed && b_r[15];
                        neg_dvs    = div_signed && c_r[15];
                        init_steps = 6'd16;
                    end else begin
                        neg_dvd    = div_signed && b_r[31];
                        neg_dvs    = div_signed && c_r[31];
                        init_steps = 6'd32;
                    end
                    raw64   = {b_r, (sz_r == 2'd1) ? b_r[15:0] : a_r[31:16], a_r[15:0]};
                    raw_dvs = (sz_r == 2'd0) ? {24'd0, b_r[7:0]} : c_r;

                    u_dvd = neg_dvd ? (64'd0 - raw64)   : raw64;
                    u_dvs = neg_dvs ? (32'd0 - raw_dvs) : raw_dvs;
                    if (sz_r == 2'd0) begin
                        u_lo  = {24'd0, u_dvd[7:0]};
                        u_hi  = {24'd0, u_dvd[15:8]};
                        u_dvs = {24'd0, u_dvs[7:0]};
                    end else if (sz_r == 2'd1) begin
                        u_lo  = {16'd0, u_dvd[15:0]};
                        u_hi  = {16'd0, u_dvd[31:16]};
                        u_dvs = {16'd0, u_dvs[15:0]};
                    end else begin
                        u_lo  = u_dvd[31:0];
                        u_hi  = u_dvd[63:32];
                    end

                    // 4-bit leading-zero skip when u_hi == 0 (always leaves >= 4 steps so
                    // DIV's undocumented final-step flags remain 100% bit-identical!)
                    u_lo_norm = u_lo;
                    if (u_hi == 32'd0) begin
                        if (sz_r == 2'd2) begin
                            if (u_lo[31:4] == 28'd0)       begin u_lo_norm = {u_lo[3:0],  28'd0}; init_steps = 6'd4;  end
                            else if (u_lo[31:8] == 24'd0)  begin u_lo_norm = {u_lo[7:0],  24'd0}; init_steps = 6'd8;  end
                            else if (u_lo[31:12] == 20'd0) begin u_lo_norm = {u_lo[11:0], 20'd0}; init_steps = 6'd12; end
                            else if (u_lo[31:16] == 16'd0) begin u_lo_norm = {u_lo[15:0], 16'd0}; init_steps = 6'd16; end
                            else if (u_lo[31:20] == 12'd0) begin u_lo_norm = {u_lo[19:0], 12'd0}; init_steps = 6'd20; end
                            else if (u_lo[31:24] == 8'd0)  begin u_lo_norm = {u_lo[23:0],  8'd0}; init_steps = 6'd24; end
                            else if (u_lo[31:28] == 4'd0)  begin u_lo_norm = {u_lo[27:0],  4'd0}; init_steps = 6'd28; end
                        end else if (sz_r == 2'd1) begin
                            if (u_lo[15:4] == 12'd0)       begin u_lo_norm = {16'd0, u_lo[3:0],  12'd0}; init_steps = 6'd4;  end
                            else if (u_lo[15:8] == 8'd0)   begin u_lo_norm = {16'd0, u_lo[7:0],   8'd0}; init_steps = 6'd8;  end
                            else if (u_lo[15:12] == 4'd0)  begin u_lo_norm = {16'd0, u_lo[11:0],  4'd0}; init_steps = 6'd12; end
                        end else begin
                            if (u_lo[7:4] == 4'd0)         begin u_lo_norm = {24'd0, u_lo[3:0],   4'd0}; init_steps = 6'd4;  end
                        end
                    end

                    ovf_init      = (u_dvs == 32'd0) || (u_hi >= u_dvs);
                    a_r          <= u_lo_norm;
                    b_r          <= u_hi;
                    c_r          <= u_dvs;
                    div_3d_r     <= {2'd0, u_dvs} + {1'b0, u_dvs, 1'b0};
                    div_rem_steps <= init_steps;
                    div_ovf_pre  <= ovf_init;
                    div_neg_q    <= neg_dvd ^ neg_dvs;
                    div_neg_r    <= neg_dvd;
                    div_r_nonneg <= 1'b1;

                    if (ovf_init) begin
                        done_r      <= 1'b1;
                        div_fault_r <= 1'b1;
                        state       <= S_IDLE;
                    end else begin
                        state <= S_DIV_RUN;
                    end
                end

                S_SHIFT_A: begin
                    logic [31:0] wmask;
                    logic [4:0]  cnt;
                    wmask = (sz_r == 2'd0) ? 32'h0000_00FF : (sz_r == 2'd1) ? 32'h0000_FFFF : 32'hFFFF_FFFF;
                    cnt   = sh_is_shxd_r ? c_r[4:0] : b_r[4:0];
                    a_r           <= a_r & wmask;
                    b_r           <= b_r & wmask;
                    sh_cnt_r      <= cnt;
                    sh_orig1_r    <= (cnt == 5'd1);
                    sh_orig_nz_r  <= (cnt != 5'd0);
                    sh_cf_r       <= efl_r[EFL_BIT_CF];
                    sh_orig_msb_r <= (sz_r == 2'd0) ? a_r[7] : (sz_r == 2'd1) ? a_r[15] : a_r[31];
                    state         <= (cnt == 5'd0) ? S_SHIFT_B : S_SHIFT_RUN;
                end

                S_SHIFT_RUN: begin
                    logic [31:0] wmask, a_next, b_next;
                    logic        msb_a, lsb_a, in_bit, cf_next;
                    wmask  = (sz_r == 2'd0) ? 32'h0000_00FF : (sz_r == 2'd1) ? 32'h0000_FFFF : 32'hFFFF_FFFF;
                    msb_a  = (sz_r == 2'd0) ? a_r[7] : (sz_r == 2'd1) ? a_r[15] : a_r[31];
                    lsb_a  = a_r[0];
                    b_next = b_r;
                    if (sh_is_shxd_r) begin
                        if (!sh_shxd_right_r) begin
                            in_bit  = (sz_r == 2'd1) ? b_r[15] : b_r[31];
                            a_next  = {a_r[30:0], in_bit} & wmask;
                            cf_next = msb_a;
                            b_next  = (sz_r == 2'd1) ? {16'd0, b_r[14:0], b_r[15]} : {b_r[30:0], 1'b0};
                        end else begin
                            in_bit  = b_r[0];
                            a_next  = (sz_r == 2'd1) ? {16'd0, in_bit, a_r[15:1]} : {in_bit, a_r[31:1]};
                            cf_next = lsb_a;
                            b_next  = (sz_r == 2'd1) ? {16'd0, b_r[0], b_r[15:1]} : {1'b0, b_r[31:1]};
                        end
                    end else begin
                        case (sh_sop_r)
                            3'd0: begin // ROL
                                a_next  = {a_r[30:0], msb_a} & wmask;
                                cf_next = msb_a;
                            end
                            3'd1: begin // ROR
                                a_next  = (sz_r == 2'd0) ? {24'd0, lsb_a, a_r[7:1]} :
                                          (sz_r == 2'd1) ? {16'd0, lsb_a, a_r[15:1]} : {lsb_a, a_r[31:1]};
                                cf_next = lsb_a;
                            end
                            3'd2: begin // RCL
                                a_next  = {a_r[30:0], sh_cf_r} & wmask;
                                cf_next = msb_a;
                            end
                            3'd3: begin // RCR
                                a_next  = (sz_r == 2'd0) ? {24'd0, sh_cf_r, a_r[7:1]} :
                                          (sz_r == 2'd1) ? {16'd0, sh_cf_r, a_r[15:1]} : {sh_cf_r, a_r[31:1]};
                                cf_next = lsb_a;
                            end
                            3'd4, 3'd6: begin // SHL / SAL
                                a_next  = {a_r[30:0], 1'b0} & wmask;
                                cf_next = msb_a;
                            end
                            3'd5: begin // SHR
                                a_next  = {1'b0, a_r[31:1]};
                                cf_next = lsb_a;
                            end
                            default: begin // SAR
                                a_next  = (sz_r == 2'd0) ? {24'd0, msb_a, a_r[7:1]} :
                                          (sz_r == 2'd1) ? {16'd0, msb_a, a_r[15:1]} : {msb_a, a_r[31:1]};
                                cf_next = lsb_a;
                            end
                        endcase
                    end
                    a_r     <= a_next;
                    b_r     <= b_next;
                    sh_cf_r <= cf_next;
                    if (sh_cnt_r == 5'd1) begin
                        state <= S_SHIFT_B;
                    end else begin
                        sh_cnt_r <= sh_cnt_r - 5'd1;
                    end
                end

                S_SHIFT_B: begin
                    a_r         <= sh_res_comb;
                    eflags_we_r <= sh_efl_we_comb;
                    efl_r       <= sh_efl_comb;
                    done_r      <= 1'b1;
                    state       <= S_IDLE;
                end

                S_MUL_W: begin
                    if (mul_done) begin
                        state <= S_IDLE;
                    end
                end

                S_DIV_RUN: begin
                    if (div_signed ? (div_rem_steps >= 6'd2) : (div_rem_steps >= 6'd3)) begin
                        a_r          <= div_q_next2;
                        b_r          <= div_r_next2;
                        div_r_nonneg <= div_rn_next2;
                        if (div_rem_steps == 6'd2) begin
                            state <= S_DIV_END;
                        end else begin
                            div_rem_steps <= div_rem_steps - 6'd2;
                        end
                    end else begin
                        a_r          <= div_q_next;
                        b_r          <= div_r_next;
                        div_r_nonneg <= div_rn_next;
                        if (div_rem_steps == 6'd1) begin
                            if (!div_signed) efl_r <= div_step_efl;
                            state <= S_DIV_END;
                        end else begin
                            div_rem_steps <= div_rem_steps - 6'd1;
                        end
                    end
                end

                S_DIV_END: begin
                    logic [31:0] wmask;
                    logic [31:0] uq, ur, sq, sr;
                    logic        ovf, uq_msb, uq_low_nz;

                    wmask = (sz_r == 2'd0) ? 32'h0000_00FF :
                            (sz_r == 2'd1) ? 32'h0000_FFFF : 32'hFFFF_FFFF;
                    uq = div_q & wmask;
                    ur = (div_r_nonneg ? div_r : div_r_next) & wmask;

                    if (!div_signed) begin
                        ovf = div_ovf_pre;
                        if (ovf) begin
                            div_fault_r <= 1'b1;
                        end else begin
                            eflags_we_r  <= 1'b1;
                            if (sz_r == 2'd0) begin
                                a_r <= {16'd0, ur[7:0], uq[7:0]};
                            end else begin
                                a_r     <= uq;
                                t0_we_r <= 1'b1;
                                b_r     <= ur;
                            end
                        end
                    end else begin
                        uq_msb    = (sz_r == 2'd0) ? uq[7] : (sz_r == 2'd1) ? uq[15] : uq[31];
                        uq_low_nz = (sz_r == 2'd0) ? (uq[6:0]  != 7'd0)  :
                                    (sz_r == 2'd1) ? (uq[14:0] != 15'd0) : (uq[30:0] != 31'd0);
                        ovf       = div_ovf_pre || (div_neg_q ? (uq_msb && uq_low_nz) : uq_msb);
                        if (ovf) begin
                            div_fault_r <= 1'b1;
                        end else begin
                            sq = (div_neg_q ? (32'd0 - uq) : uq) & wmask;
                            sr = (div_neg_r ? (32'd0 - ur) : ur) & wmask;
                            eflags_we_r <= 1'b1;
                            efl_r       <= efl_r & ~32'h0000_0001; // IDIV clears CF
                            if (sz_r == 2'd0) begin
                                a_r <= {16'd0, sr[7:0], sq[7:0]};
                            end else begin
                                a_r     <= sq;
                                t0_we_r <= 1'b1;
                                b_r     <= sr;
                            end
                        end
                    end
                    done_r <= 1'b1;
                    state  <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
