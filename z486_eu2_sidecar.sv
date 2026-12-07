//
// z486 EU2 Sidecar: Registered Barrel Shifter/Rotator, 3-DSP Multiplier & Non-Restoring Divider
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
        S_IDLE     = 3'd0,
        S_SHIFT_A  = 3'd1,
        S_MUL_W    = 3'd2,
        S_DIV_RUN  = 3'd3,
        S_DIV_END  = 3'd4,
        S_DIV_INIT = 3'd5,
        S_SHIFT_B  = 3'd6
    } state_t;

    state_t      state;
    logic [5:0]  op_r;
    logic [1:0]  sz_r;
    logic [2:0]  mreg_r;
    logic [2:0]  fctl_r;
    logic        two_op_imul_r;
    logic [2:0]  sh_sop_r;
    logic        sh_is_shxd_r, sh_shxd_right_r;
    logic [31:0] a_r, b_r, c_r, efl_r;

    // 2-stage funnel shifter pipeline registers (Stage A: coarse 5:1 byte shift -> Stage B: fine 8:1 bit shift + flags)
    logic [39:0] sh_mid40_r;
    logic [2:0]  sh_fine_r;
    logic [4:0]  sh_cnt_r;
    logic        sh_sc_rc_nz_r;
    logic [31:0] sh_val_r;
    logic        sh_sbit_r;

    // -------------------------------------------------------------------------
    // Registered 1-cycle Shift / Rotate / SHLD / SHRD Datapath
    // -------------------------------------------------------------------------
    function automatic logic [3:0] mod9_5b(input logic [4:0] x);
        begin
            if (x >= 5'd27)      mod9_5b = 4'(x - 5'd27);
            else if (x >= 5'd18) mod9_5b = 4'(x - 5'd18);
            else if (x >= 5'd9)  mod9_5b = 4'(x - 5'd9);
            else                 mod9_5b = x[3:0];
        end
    endfunction

    function automatic logic odd_par8_n(input logic [7:0] b);
        begin
            odd_par8_n = ~(^b);
        end
    endfunction

    logic [39:0] sh_mid40_c;
    logic [2:0]  sh_fine_c;
    logic [4:0]  sh_cnt_c;
    logic        sh_sc_rc_nz_c;
    logic [31:0] sh_val_c;
    logic        sh_sbit_c;
    logic [31:0] sh_res_comb;
    logic [31:0] sh_efl_comb;
    logic        sh_efl_we_comb;

    // Stage A: build 66-bit funnel input + coarse byte-shift (5:1 mux)
    always_comb begin
        logic [5:0]  sc_rc, fcnt;
        logic [31:0] wmask, val, s_in, rep32, sval32;
        logic [4:0]  cnt;
        logic [65:0] fun66;
        logic        sbit, cf_in;

        wmask  = (sz_r == 2'd0) ? 32'h0000_00FF : (sz_r == 2'd1) ? 32'h0000_FFFF : 32'hFFFF_FFFF;
        val    = a_r & wmask;
        s_in   = b_r & wmask;
        rep32  = (sz_r == 2'd0) ? {4{val[7:0]}} : (sz_r == 2'd1) ? {2{val[15:0]}} : val;
        sbit   = (sz_r == 2'd0) ? val[7] : (sz_r == 2'd1) ? val[15] : val[31];
        sval32 = sbit ? (val | ~wmask) : val;

        cnt    = sh_is_shxd_r ? c_r[4:0] : b_r[4:0];
        sc_rc  = (sz_r == 2'd0) ? {2'b00, mod9_5b(cnt)} :
                 (sz_r == 2'd1) ? ((cnt >= 5'd17) ? {1'b0, cnt - 5'd17} : {1'b0, cnt}) :
                                  {1'b0, cnt};

        cf_in = efl_r[EFL_BIT_CF];
        fun66 = 66'd0;
        fcnt  = 6'd0;

        if (sh_is_shxd_r) begin
            if (!sh_shxd_right_r) begin
                fun66 = (sz_r == 2'd2) ? {2'b00, val, s_in}
                                       : {18'd0, val[15:0], s_in[15:0], s_in[15:0]};
                fcnt  = 6'd32 - {1'b0, cnt};
            end else begin
                fun66 = (sz_r == 2'd2) ? {1'b0, s_in, val, 1'b0}
                                       : {17'd0, s_in[15:0], s_in[15:0], val[15:0], 1'b0};
                fcnt  = {1'b0, cnt};
            end
        end else begin
            case (sh_sop_r)
                3'd0: begin // ROL
                    fun66 = {2'b00, rep32, rep32};
                    fcnt  = 6'd32 - {1'b0, cnt};
                end
                3'd1: begin // ROR
                    fun66 = {2'b00, rep32, rep32};
                    fcnt  = {1'b0, cnt};
                end
                3'd2: begin // RCL
                    if (sz_r == 2'd0) begin
                        fun66 = {48'd0, cf_in, val[7:0], cf_in, val[7:0]};
                        fcnt  = 6'd9 - sc_rc;
                    end else if (sz_r == 2'd1) begin
                        fun66 = {32'd0, cf_in, val[15:0], cf_in, val[15:0]};
                        fcnt  = 6'd17 - sc_rc;
                    end else begin
                        fun66 = {cf_in, val[31:0], cf_in, val[31:0]};
                        fcnt  = 6'd33 - sc_rc;
                    end
                end
                3'd3: begin // RCR
                    if (sz_r == 2'd0)      fun66 = {48'd0, val[7:0],  cf_in, val[7:0],  cf_in};
                    else if (sz_r == 2'd1) fun66 = {32'd0, val[15:0], cf_in, val[15:0], cf_in};
                    else                   fun66 = {       val[31:0], cf_in, val[31:0], cf_in};
                    fcnt = sc_rc;
                end
                3'd4, 3'd6: begin // SHL / SAL
                    fun66 = {2'b00, val, 32'd0};
                    fcnt  = 6'd32 - {1'b0, cnt};
                end
                3'd5: begin // SHR
                    fun66 = {33'd0, val, 1'b0};
                    fcnt  = {1'b0, cnt};
                end
                default: begin // SAR
                    fun66 = {{33{sbit}}, sval32, 1'b0};
                    fcnt  = {1'b0, cnt};
                end
            endcase
        end

        // Coarse byte shift (fcnt[5:3] in 0..4 -> 40b 5:1 mux)
        case (fcnt[5:3])
            3'd0:    sh_mid40_c = fun66[39:0];
            3'd1:    sh_mid40_c = fun66[47:8];
            3'd2:    sh_mid40_c = fun66[55:16];
            3'd3:    sh_mid40_c = fun66[63:24];
            default: sh_mid40_c = {6'd0, fun66[65:32]};
        endcase
        sh_fine_c     = fcnt[2:0];
        sh_cnt_c      = cnt;
        sh_sc_rc_nz_c = (sc_rc != 6'd0);
        sh_val_c      = val;
        sh_sbit_c     = sbit;
    end

    // Stage B: fine bit shift (33b 8:1 mux) + result & flag evaluation from registered Stage A outputs
    always_comb begin
        logic [5:0]  bits_n;
        logic [31:0] wmask, res;
        logic [32:0] sh33;
        logic        cf_in, cf, of_f, zf, sf, pf;
        logic        upd_szp, upd_cf_of, clr_af;

        bits_n = (sz_r == 2'd0) ? 6'd8 : (sz_r == 2'd1) ? 6'd16 : 6'd32;
        wmask  = (sz_r == 2'd0) ? 32'h0000_00FF : (sz_r == 2'd1) ? 32'h0000_FFFF : 32'hFFFF_FFFF;
        cf_in  = efl_r[EFL_BIT_CF];

        case (sh_fine_r)
            3'd0:    sh33 = sh_mid40_r[32:0];
            3'd1:    sh33 = sh_mid40_r[33:1];
            3'd2:    sh33 = sh_mid40_r[34:2];
            3'd3:    sh33 = sh_mid40_r[35:3];
            3'd4:    sh33 = sh_mid40_r[36:4];
            3'd5:    sh33 = sh_mid40_r[37:5];
            3'd6:    sh33 = sh_mid40_r[38:6];
            default: sh33 = sh_mid40_r[39:7];
        endcase

        res            = sh_val_r;
        cf             = cf_in;
        of_f           = efl_r[EFL_BIT_OF];
        sh_efl_comb    = efl_r;
        sh_efl_we_comb = 1'b0;
        upd_szp        = 1'b0;
        upd_cf_of      = 1'b0;
        clr_af         = 1'b0;

        if (sh_cnt_r != 5'd0) begin
            if (sh_is_shxd_r) begin
                if (!sh_shxd_right_r) begin
                    res = (sz_r == 2'd2) ? sh33[31:0] : {16'd0, sh33[15:0]};
                    cf  = (sz_r == 2'd2) ? sh33[32]   : sh33[16];
                end else begin
                    res = (sz_r == 2'd2) ? sh33[32:1] : {16'd0, sh33[16:1]};
                    cf  = sh33[0];
                end
                if (sh_cnt_r == 5'd1) begin
                    of_f = (sz_r == 2'd2) ? (sh_val_r[31] ^ res[31]) : (sh_val_r[15] ^ res[15]);
                end
                upd_szp = (fctl_r != FLG_NONE);
            end else begin
                case (sh_sop_r)
                    3'd0: begin // ROL
                        res = sh33[31:0] & wmask;
                        cf  = res[0];
                        if (sh_cnt_r == 5'd1) begin
                            of_f = ((sz_r == 2'd0) ? res[7] : (sz_r == 2'd1) ? res[15] : res[31]) ^ cf;
                        end
                        upd_cf_of = (fctl_r == FLG_SHIFT);
                    end
                    3'd1: begin // ROR
                        res = sh33[31:0] & wmask;
                        cf  = (sz_r == 2'd0) ? res[7] : (sz_r == 2'd1) ? res[15] : res[31];
                        if (sh_cnt_r == 5'd1) begin
                            of_f = (sz_r == 2'd0) ? (res[7] ^ res[6]) :
                                   (sz_r == 2'd1) ? (res[15] ^ res[14]) : (res[31] ^ res[30]);
                        end
                        upd_cf_of = (fctl_r == FLG_SHIFT);
                    end
                    3'd2: begin // RCL
                        if (sh_sc_rc_nz_r) begin
                            if (sz_r == 2'd0)      begin {cf, res[7:0]}  = sh33[8:0];  res[31:8]  = 24'd0; end
                            else if (sz_r == 2'd1) begin {cf, res[15:0]} = sh33[16:0]; res[31:16] = 16'd0; end
                            else                   begin {cf, res}       = sh33[32:0]; end
                        end
                        if (sh_cnt_r == 5'd1) begin
                            of_f = ((sz_r == 2'd0) ? res[7] : (sz_r == 2'd1) ? res[15] : res[31]) ^ cf;
                        end
                        upd_cf_of = (fctl_r == FLG_SHIFT);
                    end
                    3'd3: begin // RCR
                        if (sh_cnt_r == 5'd1) of_f = sh_sbit_r ^ cf_in;
                        if (sh_sc_rc_nz_r) begin
                            if (sz_r == 2'd0)      begin {res[7:0],  cf} = sh33[8:0];  res[31:8]  = 24'd0; end
                            else if (sz_r == 2'd1) begin {res[15:0], cf} = sh33[16:0]; res[31:16] = 16'd0; end
                            else                   begin {res,       cf} = sh33[32:0]; end
                        end
                        upd_cf_of = (fctl_r == FLG_SHIFT);
                    end
                    3'd4, 3'd6: begin // SHL / SAL
                        if ({1'b0, sh_cnt_r} > bits_n) begin
                            res = 32'd0;
                            cf  = 1'b0;
                        end else begin
                            res = ({1'b0, sh_cnt_r} == bits_n) ? 32'd0 : (sh33[31:0] & wmask);
                            cf  = (sz_r == 2'd0) ? sh33[8] : (sz_r == 2'd1) ? sh33[16] : sh33[32];
                        end
                        if (sh_cnt_r == 5'd1) begin
                            of_f = ((sz_r == 2'd0) ? res[7] : (sz_r == 2'd1) ? res[15] : res[31]) ^ cf;
                        end
                        upd_szp = (fctl_r == FLG_SHIFT);
                        clr_af  = 1'b1;
                    end
                    default: begin // SHR (5) or SAR (7)
                        res = sh33[32:1] & wmask;
                        cf  = sh33[0];
                        if (sh_cnt_r == 5'd1) begin
                            of_f = (sh_sop_r == 3'd5) ? sh_sbit_r : 1'b0;
                        end
                        upd_szp = (fctl_r == FLG_SHIFT);
                        clr_af  = 1'b1;
                    end
                endcase
            end
        end

        zf = (res == 32'd0);
        sf = (sz_r == 2'd0) ? res[7] : (sz_r == 2'd1) ? res[15] : res[31];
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
    wire        mul_active;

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
        .active       (mul_active)
    );

    // -------------------------------------------------------------------------
    // 1-Bit/Cycle Non-Restoring Divider (`OP_DIV` & `OP_IDIV`)
    // -------------------------------------------------------------------------
    logic [5:0]  div_rem_steps;
    logic [31:0] div_q, div_r, div_d;
    logic        div_r_nonneg;
    logic        div_signed;
    logic        div_neg_q, div_neg_r;
    logic        div_ovf_pre;
    logic [31:0] div_efl_lat;

    // Single non-restoring step (matches `z486 1.x/mul_div.sv` & `apply_386_div_flags`)
    logic [31:0] div_q_next, div_r_next;
    logic        div_rn_next;
    logic [31:0] div_step_efl;

    always_comb begin
        logic [34:0] wmask35, sign_mask35, neg_bit35, r_ext, r_shifted, r_alu_a, r_next_full;
        logic [31:0] a_s, res_s;
        logic        q_msb, sh_sbit, a_msb, b_msb, res_msb, carry, pf, af, zf, sf, of_d;

        case (sz_r)
            2'd0: begin
                wmask35     = 35'h0_0000_00FF;
                sign_mask35 = 35'h7_FFFF_FC00;
                neg_bit35   = 35'h0_0000_0100;
                q_msb       = div_q[7];
            end
            2'd1: begin
                wmask35     = 35'h0_0000_FFFF;
                sign_mask35 = 35'h7_FFFC_0000;
                neg_bit35   = 35'h0_0001_0000;
                q_msb       = div_q[15];
            end
            default: begin
                wmask35     = 35'h0_FFFF_FFFF;
                sign_mask35 = 35'h4_0000_0000;
                neg_bit35   = 35'h1_0000_0000;
                q_msb       = div_q[31];
            end
        endcase

        r_ext       = ({3'd0, div_r} & wmask35) | (div_r_nonneg ? 35'd0 : neg_bit35);
        r_shifted   = (r_ext << 1) | {34'd0, q_msb};
        sh_sbit     = (sz_r == 2'd0) ? r_shifted[9] : (sz_r == 2'd1) ? r_shifted[17] : r_shifted[33];
        r_alu_a     = (state == S_DIV_END) ? {3'd0, div_r} : (sh_sbit ? (r_shifted | sign_mask35) : r_shifted);
        r_next_full = ((state != S_DIV_END) && div_r_nonneg) ? (r_alu_a - {3'd0, div_d}) : (r_alu_a + {3'd0, div_d});

        div_rn_next = (sz_r == 2'd0) ? ~r_next_full[10] :
                      (sz_r == 2'd1) ? ~r_next_full[18] : ~r_next_full[34];
        div_q_next  = (({div_q[30:0], div_rn_next}) & wmask35[31:0]);
        div_r_next  = r_next_full[31:0] & wmask35[31:0];

        a_s     = r_shifted[31:0] & wmask35[31:0];
        res_s   = div_r_next;
        a_msb   = (sz_r == 2'd0) ? a_s[7]   : (sz_r == 2'd1) ? a_s[15]   : a_s[31];
        b_msb   = (sz_r == 2'd0) ? div_d[7] : (sz_r == 2'd1) ? div_d[15] : div_d[31];
        res_msb = (sz_r == 2'd0) ? res_s[7] : (sz_r == 2'd1) ? res_s[15] : res_s[31];
        carry   = (sz_r == 2'd0) ? (r_next_full[8]  ^ r_alu_a[8])  :
                  (sz_r == 2'd1) ? (r_next_full[16] ^ r_alu_a[16]) :
                                   (r_next_full[32] ^ r_alu_a[32]);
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
    // Main EU2 State Machine (registered outputs across S_SHIFT, S_MUL_W, S_DIV_END)
    // -------------------------------------------------------------------------
    logic        done_r, div_fault_r, t0_we_r, eflags_we_r;
    logic [31:0] res_out_r, t0_out_r, eflags_out_r;

    assign busy       = (state != S_IDLE);
    assign done       = done_r;
    assign div_fault  = div_fault_r;
    assign res_out    = res_out_r;
    assign t0_we      = t0_we_r;
    assign t0_out     = t0_out_r;
    assign eflags_we  = eflags_we_r;
    assign eflags_out = eflags_out_r;

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            state         <= S_IDLE;
            done_r        <= 1'b0;
            div_fault_r   <= 1'b0;
            res_out_r     <= 32'd0;
            t0_we_r       <= 1'b0;
            t0_out_r      <= 32'd0;
            eflags_we_r   <= 1'b0;
            eflags_out_r  <= 32'd2;
            op_r          <= 6'd0;
            sz_r          <= 2'd0;
            mreg_r        <= 3'd0;
            fctl_r          <= 3'd0;
            two_op_imul_r   <= 1'b0;
            sh_sop_r        <= 3'd0;
            sh_is_shxd_r    <= 1'b0;
            sh_shxd_right_r <= 1'b0;
            a_r             <= 32'd0;
            b_r           <= 32'd0;
            c_r           <= 32'd0;
            efl_r         <= 32'd2;
            sh_mid40_r    <= 40'd0;
            sh_fine_r     <= 3'd0;
            sh_cnt_r      <= 5'd0;
            sh_sc_rc_nz_r <= 1'b0;
            sh_val_r      <= 32'd0;
            sh_sbit_r     <= 1'b0;
            div_rem_steps <= 6'd0;
            div_q         <= 32'd0;
            div_r         <= 32'd0;
            div_d         <= 32'd0;
            div_r_nonneg  <= 1'b1;
            div_signed    <= 1'b0;
            div_neg_q     <= 1'b0;
            div_neg_r     <= 1'b0;
            div_ovf_pre   <= 1'b0;
            div_efl_lat   <= 32'd2;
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
                        mreg_r          <= mar_reg;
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
                    logic        neg_dvd, neg_dvs;
                    logic [63:0] raw64, u_dvd;
                    logic [31:0] raw_dvs, u_dvs, u_lo, u_hi;

                    if (sz_r == 2'd0) begin
                        neg_dvd       = div_signed && a_r[15];
                        neg_dvs       = div_signed && b_r[7];
                        div_rem_steps <= 6'd8;
                    end else if (sz_r == 2'd1) begin
                        neg_dvd       = div_signed && b_r[15];
                        neg_dvs       = div_signed && c_r[15];
                        div_rem_steps <= 6'd16;
                    end else begin
                        neg_dvd       = div_signed && b_r[31];
                        neg_dvs       = div_signed && c_r[31];
                        div_rem_steps <= 6'd32;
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

                    div_q        <= u_lo;
                    div_r        <= u_hi;
                    div_d        <= u_dvs;
                    div_ovf_pre  <= (u_dvs == 32'd0) || (div_signed ? (u_hi > u_dvs) : (u_hi >= u_dvs));
                    div_neg_q    <= neg_dvd ^ neg_dvs;
                    div_neg_r    <= neg_dvd;
                    div_r_nonneg <= 1'b1;

                    if (u_dvs == 32'd0) begin
                        done_r      <= 1'b1;
                        div_fault_r <= 1'b1;
                        state       <= S_IDLE;
                    end else begin
                        state <= S_DIV_RUN;
                    end
                end

                S_SHIFT_A: begin
                    sh_mid40_r    <= sh_mid40_c;
                    sh_fine_r     <= sh_fine_c;
                    sh_cnt_r      <= sh_cnt_c;
                    sh_sc_rc_nz_r <= sh_sc_rc_nz_c;
                    sh_val_r      <= sh_val_c;
                    sh_sbit_r     <= sh_sbit_c;
                    state         <= S_SHIFT_B;
                end

                S_SHIFT_B: begin
                    res_out_r    <= sh_res_comb;
                    eflags_we_r  <= sh_efl_we_comb;
                    eflags_out_r <= sh_efl_comb;
                    done_r       <= 1'b1;
                    state        <= S_IDLE;
                end

                S_MUL_W: begin
                    if (mul_done) begin
                        logic        ov;
                        logic [31:0] lo_v, hi_v;
                        if (sz_r == 2'd0) begin
                            lo_v = {16'd0, mul_prod[39:24]};
                            hi_v = 32'd0;
                            ov   = (op_r == OP_IMUL) ? (mul_prod[39:32] != {8{mul_prod[31]}})
                                                     : (mul_prod[39:32] != 8'd0);
                            t0_we_r <= 1'b0;
                        end else if (sz_r == 2'd1) begin
                            lo_v    = {16'd0, mul_prod[31:16]};
                            hi_v    = {16'd0, mul_prod[47:32]};
                            ov      = (op_r == OP_IMUL) ? (mul_prod[47:32] != {16{mul_prod[31]}})
                                                        : (mul_prod[47:32] != 16'd0);
                            t0_we_r  <= !two_op_imul_r;
                            t0_out_r <= hi_v;
                        end else begin
                            lo_v    = mul_prod[31:0];
                            hi_v    = mul_prod[63:32];
                            ov      = (op_r == OP_IMUL) ? (mul_prod[63:32] != {32{mul_prod[31]}})
                                                        : (mul_prod[63:32] != 32'd0);
                            t0_we_r  <= !two_op_imul_r;
                            t0_out_r <= hi_v;
                        end
                        res_out_r <= lo_v;
                        if (fctl_r != FLG_NONE) begin
                            eflags_we_r  <= 1'b1;
                            eflags_out_r <= (efl_r & ~32'h0000_0801) | (ov ? 32'h0000_0801 : 32'd0);
                        end
                        done_r <= 1'b1;
                        state  <= S_IDLE;
                    end
                end

                S_DIV_RUN: begin
                    div_q        <= div_q_next;
                    div_r        <= div_r_next;
                    div_r_nonneg <= div_rn_next;
                    if (div_rem_steps == 6'd1) begin
                        div_efl_lat <= div_step_efl;
                        state       <= S_DIV_END;
                    end else begin
                        div_rem_steps <= div_rem_steps - 6'd1;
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
                            eflags_out_r <= div_efl_lat;
                            if (sz_r == 2'd0) begin
                                res_out_r <= {16'd0, ur[7:0], uq[7:0]};
                            end else begin
                                res_out_r <= uq;
                                t0_we_r   <= 1'b1;
                                t0_out_r  <= ur;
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
                            eflags_we_r  <= 1'b1;
                            eflags_out_r <= efl_r & ~32'h0000_0001; // IDIV clears CF
                            if (sz_r == 2'd0) begin
                                res_out_r <= {16'd0, sr[7:0], sq[7:0]};
                            end else begin
                                res_out_r <= sq;
                                t0_we_r   <= 1'b1;
                                t0_out_r  <= sr;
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
