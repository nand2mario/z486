//
// z486x D1 Structural Byte Decoder (1-Free-Prefix/0F Fast Path + BTB/RSB Redirect)
// Extracts z486_mar_t and drives synchronous M10K Dispatch ROM addresses on D1 -> D2.
//
`include "z486_platform.svh"
`include "z486_types.svh"

module z486_decoder (
    input  logic        clk,
    input  logic        reset_n,

    // Mode context
    input  logic        pe,
    input  logic        vm,
    input  logic        cs_db,
    input  logic [3:0]  cs_base_lo4,

    // Pipeline control
    input  logic        flush,
    input  logic        d2_ready,        // D2 can accept a new macro-instruction
    input  logic        halt_fetch,      // Halted or waiting for interrupt

    // From z486_btb_pf
    input  logic [5:0]  ibuf_count,
    input  logic [31:0] d1_eip_in,
    input  logic [7:0]  ibuf_bytes [0:11],
    input  logic        ibuf_b0_is_pfx,
    input  logic        ibuf_b1_is_pfx,
    input  logic        ibuf_b0_is_0f,
    input  logic        ibuf_b0_is_66,
    input  logic        ibuf_b0_is_67,
    input  logic        ibuf_b0_mrm0,
    input  logic [2:0]  ibuf_b0_imm0,
    input  logic [2:0]  ibuf_b0_p1,
    input  logic        ibuf_b1_mrm0,
    input  logic [2:0]  ibuf_b1_imm0,
    input  logic [2:0]  ibuf_b1_p1,
    input  logic        ibuf_fault_valid,
    input  logic [1:0]  ibuf_fault_kind,
    input  logic [31:0] ibuf_pf_lin,
    input  logic [2:0]  ibuf_pf_code,
    input  logic        btb_hit_in,
    input  logic        btb_take_in,
    input  logic [1:0]  btb_ctr_in,
    input  logic [11:0] btb_pht_idx_in,
    input  logic        btb_ind_valid_in,
    input  logic [31:0] btb_ind_tgt_in,
    input  logic        rsb_valid_in,
    input  logic [31:0] rsb_tgt_in,
    input  logic [1:0]  rsb_sp_in,
    input  logic [2:0]  rsb_cnt_in,

    // Back to z486_btb_pf
    output logic        d1_consume_valid,
    output logic [3:0]  d1_consume_len,
    output logic        d1_redirect_valid,
    output logic [31:0] d1_redirect_eip,
    output logic [3:0]  d1_redirect_lane4,
    output logic        d1_back_ok,
    output logic [4:0]  d1_back_dist5,
    output logic        d1_fwd_ok,
    output logic [4:0]  d1_fwd_dist5,
    output logic        d1_cond_br_valid,
    output logic        d1_cond_br_taken,
    output logic        d1_rsb_push,
    output logic [31:0] d1_rsb_push_eip,
    output logic        d1_rsb_pop,

    // Synchronous Dispatch ROM address port (z486_roms)
    output logic        disp_rom_ce,
    output logic [9:0]  disp_op_addr,
    output logic [8:0]  disp_grp_addr,

    // Registered D1 -> D2 output packet
    output logic          d2_valid,
    output z486_mar_t    d2_mar,
    (* preserve *) output z486_ea_ctl_t d2_ea_ctl,
    output logic [2:0]    d2_fast_amode,
    output logic          d2_fast_is_push,
    output logic          d2_fast_is_leave,
    output logic          d2_fast_is_pop_mem,
    output logic          d2_fast_uses_vipt,
    output logic          d2_fast_uses_addr,
    output logic [7:0]    d2_addr_gmask,
    output logic          d2_fast_is_br_op,
    output logic [31:0]   d2_macro_eip,
    output logic [1:0]  d2_fetch_fkind,  // 0=none, 1=#GP(0), 2=#PF
    output logic [31:0] d2_fetch_pflin,
    output logic [2:0]  d2_fetch_pfcode,
    output logic        d2_pred_taken,
    output logic [1:0]  d2_pred_ctr,
    output logic [11:0] d2_pred_pht_idx,
    output logic [31:0] d2_pred_tgt,
    output logic [1:0]  d2_rsb_sp,
    output logic [2:0]  d2_rsb_cnt
);

    // Registered CS.D/B && !(PE && VM): any mode/CS change flushes the pipeline for >=2 cycles before D1 decodes!
    // Completely severs CR0[0] -> cs_d32 -> osz1/asz1 -> Add17 -> raw_need_1 -> pht_mem / rd_ptr_d1 (-4.352 ns)!
    (* preserve *) logic cs_d32;
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) cs_d32 <= 1'b0;
        else          cs_d32 <= cs_db && !(pe && vm);
    end

    function automatic logic [2:0] sreg_from_op(
        input logic       pfx_0f,
        input logic [7:0] opcode,
        input logic [2:0] modrm_reg
    );
        begin
            if (!pfx_0f) begin
                case (opcode)
                    8'h06, 8'h07, 8'hC4: sreg_from_op = ZSEG_ES;
                    8'h0E:               sreg_from_op = ZSEG_CS;
                    8'h16, 8'h17:        sreg_from_op = ZSEG_SS;
                    8'h1E, 8'h1F, 8'hC5: sreg_from_op = ZSEG_DS;
                    default:             sreg_from_op = modrm_reg;
                endcase
            end else begin
                case (opcode)
                    8'hA0, 8'hA1, 8'hB4: sreg_from_op = ZSEG_FS;
                    8'hA8, 8'hA9, 8'hB5: sreg_from_op = ZSEG_GS;
                    8'hB2:               sreg_from_op = ZSEG_SS;
                    default:             sreg_from_op = modrm_reg;
                endcase
            end
        end
    endfunction

    function automatic logic [2:0] fast_ea_ext_fn(
        input logic       asz32,
        input logic [7:0] b_mrm,
        input logic [7:0] b_sib
    );
        logic [2:0] ea_ext;
        begin
            ea_ext = 3'd0;
            if (b_mrm[7:6] != 2'd3) begin
                if (asz32) begin
                    if (b_mrm[2:0] == 3'd4) begin
                        if ((b_mrm[7:6] == 2'd0 && b_sib[2:0] == 3'd5) || (b_mrm[7:6] == 2'd2)) ea_ext = 3'd5;
                        else if (b_mrm[7:6] == 2'd1)                                            ea_ext = 3'd2;
                        else                                                                    ea_ext = 3'd1;
                    end else begin
                        if ((b_mrm[7:6] == 2'd0 && b_mrm[2:0] == 3'd5) || (b_mrm[7:6] == 2'd2)) ea_ext = 3'd4;
                        else if (b_mrm[7:6] == 2'd1)                                            ea_ext = 3'd1;
                    end
                end else begin
                    if ((b_mrm[7:6] == 2'd0 && b_mrm[2:0] == 3'd6) || (b_mrm[7:6] == 2'd2)) ea_ext = 3'd2;
                    else if (b_mrm[7:6] == 2'd1)                                            ea_ext = 3'd1;
                end
            end
            fast_ea_ext_fn = ea_ext;
        end
    endfunction

    // Flat 1-LUT length decode off fill-time predecoded {mrm0, imm0[2:0], p1[2:0]} (eliminates is_osz~5->~0!)
    function automatic logic [4:0] fast_raw_need_flat_fn(
        input logic       pfx_0f,
        input logic       osz32,
        input logic       asz32,
        input logic [3:0] base_k,
        input logic       mrm0,
        input logic [2:0] imm0,
        input logic [2:0] p1,
        input logic       b_opc0,
        input logic [7:0] b_mrm,
        input logic [7:0] b_sib
    );
        logic       has_mrm;
        logic [2:0] imm_t0, imm_t1, imm_t, ea_ext;
        logic [3:0] b_no_mrm, b_with_mrm;
        begin
            has_mrm = pfx_0f ? p1[2] : mrm0;
            case (imm0)
                3'd1:    imm_t0 = 3'd1;
                3'd2:    imm_t0 = 3'd2;
                3'd3:    imm_t0 = 3'd3;
                3'd4:    imm_t0 = osz32 ? 3'd4 : 3'd2;
                3'd5:    imm_t0 = asz32 ? 3'd4 : 3'd2;
                3'd6:    imm_t0 = osz32 ? 3'd6 : 3'd4;
                3'd7:    imm_t0 = (b_mrm[5:4] == 2'b00) ? (b_opc0 ? (osz32 ? 3'd4 : 3'd2) : 3'd1) : 3'd0;
                default: imm_t0 = 3'd0;
            endcase
            imm_t1     = p1[1] ? (osz32 ? 3'd4 : 3'd2) : (p1[0] ? 3'd1 : 3'd0);
            imm_t      = pfx_0f ? imm_t1 : imm_t0;
            ea_ext     = fast_ea_ext_fn(asz32, b_mrm, b_sib);
            b_no_mrm   = base_k + {1'b0, imm_t};
            b_with_mrm = (base_k + 4'd1) + {1'b0, imm_t};
            fast_raw_need_flat_fn = has_mrm
                                  ? ({1'b0, b_with_mrm} + {2'd0, ea_ext})
                                  : {1'b0, b_no_mrm};
        end
    endfunction

    // Multi-prefix accumulator (used only when an instruction has >= 2 prefix/0F bytes)
    logic        acc_active;
    logic [31:0] acc_eip;
    logic [3:0]  acc_cnt;
    logic        acc_osz32;
    logic        acc_asz32;
    logic        acc_seg_v;
    logic [2:0]  acc_seg;
    logic [1:0]  acc_rep;
    logic        acc_lock;
    logic        acc_0f;
    logic        fault_emitted_r;

    // Combinational D1 decode signals
    logic        step_pfx_only;
    logic        emit_d2;
    logic        cons_valid_c;
    logic [3:0]  cons_len_c;
    logic        emit_fault_c;
    z486_mar_t    mar_next;
    z486_ea_ctl_t ea_ctl_next;
    logic [31:0] macro_eip_next;
    logic [1:0]  fkind_next;
    logic [31:0] pflin_next;
    logic [2:0]  pfcode_next;
    logic        pred_taken_next;
    logic        cond_br_v_next;
    logic [31:0] pred_tgt_next;
    logic [3:0]  redir_lane4_next;
    logic        rsb_push_next;
    logic [31:0] rsb_push_eip_next;
    logic        rsb_pop_next;
    logic [9:0]  op_addr_next;
    logic [8:0]  grp_addr_next;

    logic [3:0]  acc_cnt_next;
    logic        acc_osz32_next, acc_asz32_next, acc_seg_v_next, acc_lock_next, acc_0f_next;
    logic [2:0]  acc_seg_next;
    logic [1:0]  acc_rep_next;

    // Keep `b0_is_pfx_w` maxfan bounded so 88-bit `w[0..10]` window mux stays compact
    (* maxfan = 16 *) wire b0_is_pfx_w = !(acc_active && acc_0f) && ibuf_b0_is_pfx;

    // Fast backward/forward in-buffer distances for rel8 short branches (pure ibuf_bytes[1], zero 32b indirect subtractors!)
    wire [7:0]  back_dist8_w   = 8'd254 - ibuf_bytes[1];
    wire        back_nowrap_w  = (d1_eip_in[15:5] != 11'd0) || (d1_eip_in[4:0] >= back_dist8_w[4:0]);
    wire [7:0]  fwd_dist8_w    = ibuf_bytes[1] + 8'd2;
    wire        fwd_nowrap_w   = (d1_eip_in[15:5] != 11'h7FF) ||
                                 (({1'b0, d1_eip_in[4:0]} + {1'b0, fwd_dist8_w[4:0]}) <= 6'd31);
    logic       back_ok_next, fwd_ok_next;
    logic [4:0] back_dist5_next, fwd_dist5_next;
    wire [3:0] rsb_lane4_k  /* synthesis keep */ = cs_base_lo4 + rsb_tgt_in[3:0];
    wire [3:0] ind_lane4_k  /* synthesis keep */ = cs_base_lo4 + btb_ind_tgt_in[3:0];
    wire [3:0] base_eip_lo4_w                    = acc_active ? acc_eip[3:0] : d1_eip_in[3:0];
    wire [3:0] base_cnt_lo4_w                    = acc_active ? acc_cnt      : 4'd0;
    wire [3:0] base_lane4_k /* synthesis keep */ = cs_base_lo4 + base_eip_lo4_w + base_cnt_lo4_w;

    wire       br0_p0f_w    = acc_active && acc_0f;
    wire       br0_osz32_w  = acc_active ? acc_osz32 : cs_d32;
    wire       br0_asz32_w  = acc_active ? acc_asz32 : cs_d32;
    wire       br0_rel8_w   = !br0_p0f_w && ((ibuf_bytes[0] == 8'hEB) || (ibuf_bytes[0][7:4] == 4'h7) || (ibuf_bytes[0][7:2] == 6'b1110_00));
    wire [3:0] br0_step4_w  = br0_rel8_w ? 4'd2 : (br0_osz32_w ? 4'd5 : 4'd3);
    wire [3:0] rel_lane4_0_k /* synthesis keep */ = base_lane4_k + ibuf_bytes[1][3:0] + br0_step4_w;

    wire       br1_p0f_w    = br0_p0f_w || ibuf_b0_is_0f;
    wire       br1_osz32_w  = ibuf_b0_is_66 ? ~cs_d32 : br0_osz32_w;
    wire       br1_asz32_w  = ibuf_b0_is_67 ? ~cs_d32 : br0_asz32_w;
    wire       br1_rel8_w   = !br1_p0f_w && ((ibuf_bytes[1] == 8'hEB) || (ibuf_bytes[1][7:4] == 4'h7) || (ibuf_bytes[1][7:2] == 6'b1110_00));
    wire [3:0] br1_step4_w  = br1_rel8_w ? 4'd3 : (br1_osz32_w ? 4'd6 : 4'd4);
    wire [3:0] rel_lane4_1_k /* synthesis keep */ = base_lane4_k + ibuf_bytes[2][3:0] + br1_step4_w;

    // Pre-mux unprefixed vs 1-prefix 4-bit redirect lanes in parallel BEFORE b0_is_pfx_w!
    wire [3:0] redir_lane4_0_k /* synthesis keep */ =
        (!br0_p0f_w && (ibuf_bytes[0] == 8'hC3 || ibuf_bytes[0] == 8'hC2)) ? rsb_lane4_k :
        (!br0_p0f_w && (ibuf_bytes[0] == 8'hFF))                            ? ind_lane4_k :
                                                                              rel_lane4_0_k;
    wire [3:0] redir_lane4_1_k /* synthesis keep */ =
        (!br1_p0f_w && (ibuf_bytes[1] == 8'hC3 || ibuf_bytes[1] == 8'hC2)) ? rsb_lane4_k :
        (!br1_p0f_w && (ibuf_bytes[1] == 8'hFF))                            ? ind_lane4_k :
                                                                              rel_lane4_1_k;

    wire       fast_has_mrm_w = b0_is_pfx_w ? am_mrm1_w : am_mrm0_w;

    always_comb begin
        logic [31:0] base_eip;
        logic [3:0]  base_cnt;
        logic        cur_osz32, cur_asz32, cur_seg_v, cur_lock, cur_0f;
        logic [2:0]  cur_seg;
        logic [1:0]  cur_rep;
        logic [3:0]  cur_cnt;
        logic        shift1;
        logic        b1_is_pfx;
        logic [7:0]  w [0:10];
        z486_struct_op_t sop0, sop1, sop;
        logic [7:0]  opc, mrm, sib_b;
        logic [1:0]  mod_f;
        logic [2:0]  reg_f, rm_f;
        logic        has_sib, modrm_has_sib, modrm_disp_sext8;
        logic [2:0]  eff_imm_kind;
        logic [2:0]  disp_bytes, modrm_disp_bytes;
        logic        is_f67_test;
        logic        disp_sext8;
        logic [2:0]  def_seg;
        logic [3:0]  disp_pos, imm_pos, modrm_imm_pos;
        logic [2:0]  imm_bytes;
        logic        imm_sext8;
        logic [3:0]  rem15;
        logic        p0f0, p0f1, osz0, osz1, asz0, asz1;
        logic [4:0]  raw_need_0, raw_need_1, raw_need, full_len;
        logic        ibuf_ge_need_0, ibuf_ge_need_1, ibuf_le_need_0, ibuf_le_need_1;
        logic        is_gt15_0, is_gt15_1, ibuf_ge_need, ibuf_le_need;
        logic        is_gt15, cur_0f_fast, is_mem;
        logic [31:0] raw_disp, disp_val, raw_imm, raw_imm_modrm, imm_val;
        logic [15:0] raw_imm2;

        step_pfx_only     = 1'b0;
        emit_d2           = 1'b0;
        cons_valid_c      = 1'b0;
        cons_len_c        = 4'd1;
        emit_fault_c      = 1'b0;
        mar_next          = '0;
        ea_ctl_next       = '0;
        macro_eip_next    = acc_active ? acc_eip : d1_eip_in;
        fkind_next        = 2'd0;
        pflin_next        = ibuf_pf_lin;
        pfcode_next       = ibuf_pf_code;
        pred_taken_next   = 1'b0;
        cond_br_v_next    = 1'b0;
        back_ok_next      = 1'b0;
        back_dist5_next   = back_dist8_w[4:0];
        fwd_ok_next       = 1'b0;
        fwd_dist5_next    = fwd_dist8_w[4:0];
        pred_tgt_next     = 32'd0;
        redir_lane4_next  = 4'd0;
        rsb_push_next     = 1'b0;
        rsb_push_eip_next = 32'd0;
        rsb_pop_next      = 1'b0;

        base_eip  = acc_active ? acc_eip   : d1_eip_in;
        base_cnt  = acc_active ? acc_cnt   : 4'd0;
        rem15     = 4'd15 - base_cnt;
        cur_osz32 = acc_active ? acc_osz32 : cs_d32;
        cur_asz32 = acc_active ? acc_asz32 : cs_d32;
        cur_seg_v = acc_active ? acc_seg_v : 1'b0;
        cur_seg   = acc_active ? acc_seg   : ZSEG_DS;
        cur_rep   = acc_active ? acc_rep   : 2'd0;
        cur_lock  = acc_active ? acc_lock  : 1'b0;
        cur_0f    = acc_active ? acc_0f    : 1'b0;
        cur_cnt   = base_cnt;

        acc_cnt_next   = cur_cnt;
        acc_osz32_next = cur_osz32;
        acc_asz32_next = cur_asz32;
        acc_seg_v_next = cur_seg_v;
        acc_seg_next   = cur_seg;
        acc_rep_next   = cur_rep;
        acc_lock_next  = cur_lock;
        acc_0f_next    = cur_0f;

        // Use registered predecoded prefix flags from prefetch buffer (zero 8-bit prefix decoder on critical path!)
        shift1      = 1'b0;

        // Pre-shift 11-byte opcode window directly on 1-bit b0_is_pfx_w
        for (int k = 0; k < 11; k++) begin
            w[k] = b0_is_pfx_w ? ibuf_bytes[k + 1] : ibuf_bytes[k];
        end
        cur_0f_fast = (acc_active && acc_0f) || (!cur_0f && ibuf_b0_is_0f);

        // Parallel prefix-0/1 attribute resolution (needed for length/ROM addr independent of ibuf_count!)
        if (b0_is_pfx_w) begin
            case (ibuf_bytes[0])
                8'h26: begin cur_seg_v = 1'b1; cur_seg = ZSEG_ES; end
                8'h2E: begin cur_seg_v = 1'b1; cur_seg = ZSEG_CS; end
                8'h36: begin cur_seg_v = 1'b1; cur_seg = ZSEG_SS; end
                8'h3E: begin cur_seg_v = 1'b1; cur_seg = ZSEG_DS; end
                8'h64: begin cur_seg_v = 1'b1; cur_seg = ZSEG_FS; end
                8'h65: begin cur_seg_v = 1'b1; cur_seg = ZSEG_GS; end
                8'h66: cur_osz32 = ~cs_d32;
                8'h67: cur_asz32 = ~cs_d32;
                8'hF0: cur_lock  = 1'b1;
                8'hF2: cur_rep   = 2'd2;
                8'hF3: cur_rep   = 2'd3;
                8'h0F: cur_0f    = 1'b1;
                default: ;
            endcase
            cur_cnt        = base_cnt + 4'd1;
            acc_cnt_next   = cur_cnt;
            acc_osz32_next = cur_osz32;
            acc_asz32_next = cur_asz32;
            acc_seg_v_next = cur_seg_v;
            acc_seg_next   = cur_seg;
            acc_rep_next   = cur_rep;
            acc_lock_next  = cur_lock;
            acc_0f_next    = cur_0f;
        end

        b1_is_pfx = !cur_0f && ibuf_b1_is_pfx;

        // Flat 1-stage opcode length decode + parallel ibuf_count compare (cuts ik->imm_t serial decode!)
        opc        = w[0];
        p0f0       = acc_active && acc_0f;
        p0f1       = (acc_active && acc_0f) || ibuf_b0_is_0f;
        osz0       = acc_active ? acc_osz32 : cs_d32;
        asz0       = acc_active ? acc_asz32 : cs_d32;
        osz1       = ibuf_b0_is_66 ? ~cs_d32 : osz0;
        asz1       = ibuf_b0_is_67 ? ~cs_d32 : asz0;
        sop0       = z486_struct_decode(p0f0, ibuf_bytes[0]);
        sop1       = z486_struct_decode(p0f1, ibuf_bytes[1]);
        sop        = b0_is_pfx_w ? sop1 : sop0;
        raw_need_0 = fast_raw_need_flat_fn(p0f0, osz0, asz0, 4'd1, ibuf_b0_mrm0, ibuf_b0_imm0, ibuf_b0_p1, ibuf_bytes[0][0], ibuf_bytes[1], ibuf_bytes[2]);
        raw_need_1 = fast_raw_need_flat_fn(p0f1, osz1, asz1, 4'd2, ibuf_b1_mrm0, ibuf_b1_imm0, ibuf_b1_p1, ibuf_bytes[1][0], ibuf_bytes[2], ibuf_bytes[3]);
        ibuf_ge_need_0 = (ibuf_count >= {1'b0, raw_need_0});
        ibuf_ge_need_1 = (ibuf_count >= {1'b0, raw_need_1});
        ibuf_le_need_0 = (ibuf_count <= {1'b0, raw_need_0});
        ibuf_le_need_1 = (ibuf_count <= {1'b0, raw_need_1});
        is_gt15_0      = (raw_need_0 > {1'b0, rem15});
        is_gt15_1      = (raw_need_1 > {1'b0, rem15});
        ibuf_ge_need   = b0_is_pfx_w ? ibuf_ge_need_1 : ibuf_ge_need_0;
        ibuf_le_need   = b0_is_pfx_w ? ibuf_le_need_1 : ibuf_le_need_0;
        is_gt15        = b0_is_pfx_w ? is_gt15_1      : is_gt15_0;
        mrm   = w[1];
        mod_f = mrm[7:6];
        reg_f = mrm[5:3];
        rm_f  = mrm[2:0];

        is_f67_test  = !cur_0f_fast && (opc[7:1] == 7'b1111_011) && (reg_f[2:1] == 2'b00);
        eff_imm_kind = is_f67_test
                     ? (opc[0] ? 3'd4 : 3'd1)
                     : sop.imm_kind;

        // Compute ModR/M SIB, disp_bytes & imm extraction strictly from w[1..2] in parallel with z486_struct_decode!
        modrm_has_sib    = (mod_f != 2'd3) && cur_asz32 && (rm_f == 3'd4);
        sib_b            = w[2];
        modrm_disp_bytes = 3'd0;
        modrm_disp_sext8 = 1'b0;
        def_seg          = ZSEG_DS;

        if (mod_f != 2'd3) begin
            if (cur_asz32) begin
                if (rm_f == 3'd4) begin
                    if (mod_f == 2'd0 && sib_b[2:0] == 3'd5) modrm_disp_bytes = 3'd4;
                    else if (sop.has_modrm && (sib_b[2:0] == 3'd4 || sib_b[2:0] == 3'd5)) def_seg = ZSEG_SS;
                    if (mod_f == 2'd1) begin modrm_disp_bytes = 3'd1; modrm_disp_sext8 = 1'b1; end
                    else if (mod_f == 2'd2) modrm_disp_bytes = 3'd4;
                end else begin
                    if (mod_f == 2'd0 && rm_f == 3'd5) modrm_disp_bytes = 3'd4;
                    else if (sop.has_modrm && (rm_f == 3'd5)) def_seg = ZSEG_SS;
                    if (mod_f == 2'd1) begin modrm_disp_bytes = 3'd1; modrm_disp_sext8 = 1'b1; end
                    else if (mod_f == 2'd2) modrm_disp_bytes = 3'd4;
                end
            end else begin
                if (mod_f == 2'd0 && rm_f == 3'd6) begin
                    modrm_disp_bytes = 3'd2;
                end else begin
                    if (sop.has_modrm && (rm_f == 3'd2 || rm_f == 3'd3 || rm_f == 3'd6)) def_seg = ZSEG_SS;
                    if (mod_f == 2'd1) begin modrm_disp_bytes = 3'd1; modrm_disp_sext8 = 1'b1; end
                    else if (mod_f == 2'd2) modrm_disp_bytes = 3'd2;
                end
            end
        end
        has_sib    = fast_has_mrm_w && modrm_has_sib;
        disp_bytes = fast_has_mrm_w ? modrm_disp_bytes : 3'd0;
        disp_sext8 = fast_has_mrm_w && modrm_disp_sext8;

        imm_bytes = 3'd0;
        imm_sext8 = 1'b0;
        case (sop.imm_kind)
            3'd1: imm_bytes = 3'd1;
            3'd2: begin imm_bytes = 3'd1; imm_sext8 = 1'b1; end
            3'd3: imm_bytes = 3'd2;
            3'd4: imm_bytes = cur_osz32 ? 3'd4 : 3'd2;
            3'd5: imm_bytes = cur_asz32 ? 3'd4 : 3'd2;
            3'd6: imm_bytes = cur_osz32 ? 3'd4 : 3'd2;
            3'd7: imm_bytes = 3'd2; // ENTER imm16, imm8
            default: ;
        endcase
        if (is_f67_test) begin
            imm_bytes = opc[0] ? (cur_osz32 ? 3'd4 : 3'd2) : 3'd1;
            imm_sext8 = 1'b0;
        end

        // Parallel 2:1 mux on precomputed raw_need_0 / raw_need_1 (bypasses w[0..2], is_f67_test & Add2->Add1!)
        raw_need     = b0_is_pfx_w ? raw_need_1 : raw_need_0;
        full_len     = {1'b0, base_cnt} + raw_need;
        disp_pos     = 4'd1 + {3'd0, fast_has_mrm_w} + {3'd0, has_sib};
        imm_pos      = disp_pos + {1'b0, disp_bytes};

        is_mem        = fast_has_mrm_w && (mod_f != 2'd3);
        op_addr_next  = {cur_0f_fast, opc, is_mem};
        grp_addr_next = {sop.grp_id, is_mem, reg_f};

        // Decouple d1_consume_len from ibuf_count >= raw_need (LessThan6), is_gt15, and d2_ready!
        cons_len_c    = b0_is_pfx_w
                      ? ((b1_is_pfx || (ibuf_count == 6'd1)) ? 4'd1 : raw_need_1[3:0])
                      : raw_need_0[3:0];

        // Extract disp/imm/mar_next UNCONDITIONALLY outside ibuf_count >= raw_need (cuts Add2->Add1->LessThan12 from ALL 140b of d2_mar!)
        raw_disp = has_sib ? {w[6], w[5], w[4], w[3]} : {w[5], w[4], w[3], w[2]};
        if (disp_bytes == 3'd0)      disp_val = 32'd0;
        else if (disp_sext8)         disp_val = {{24{raw_disp[7]}}, raw_disp[7:0]};
        else if (disp_bytes == 3'd2) disp_val = {16'd0, raw_disp[15:0]};
        else                         disp_val = raw_disp;

        modrm_imm_pos = 4'd2 + {3'd0, modrm_has_sib} + {1'b0, modrm_disp_bytes};
        case (modrm_imm_pos)
            4'd2:    raw_imm_modrm = {w[5], w[4], w[3], w[2]};
            4'd3:    raw_imm_modrm = {w[6], w[5], w[4], w[3]};
            4'd4:    raw_imm_modrm = {w[7], w[6], w[5], w[4]};
            4'd5:    raw_imm_modrm = {w[8], w[7], w[6], w[5]};
            4'd6:    raw_imm_modrm = {w[9], w[8], w[7], w[6]};
            default: raw_imm_modrm = {w[10], w[9], w[8], w[7]};
        endcase
        raw_imm = fast_has_mrm_w ? raw_imm_modrm : {w[4], w[3], w[2], w[1]};

        if (imm_bytes == 3'd0)      imm_val = 32'd0;
        else if (imm_sext8)         imm_val = cur_osz32 ? {{24{raw_imm[7]}}, raw_imm[7:0]}
                                                        : {16'd0, {8{raw_imm[7]}}, raw_imm[7:0]};
        else if (imm_bytes == 3'd1) imm_val = {24'd0, raw_imm[7:0]};
        else if (imm_bytes == 3'd2) imm_val = {16'd0, raw_imm[15:0]};
        else                        imm_val = raw_imm;

        raw_imm2 = (imm_bytes == 3'd4) ? {w[6], w[5]} : {w[4], w[3]};

        mar_next.pfx_0f        = cur_0f;
        mar_next.opcode        = opc;
        mar_next.has_modrm     = fast_has_mrm_w;
        mar_next.mod           = fast_has_mrm_w ? mod_f : 2'd0;
        mar_next.reg_f         = fast_has_mrm_w ? reg_f : 3'd0;
        mar_next.rm            = fast_has_mrm_w ? rm_f  : 3'd0;
        mar_next.osz32         = cur_osz32;
        mar_next.asz32         = cur_asz32;
        mar_next.eff_data_seg  = cur_seg_v ? cur_seg : def_seg;
        mar_next.rep_pfx       = cur_rep;
        mar_next.lock_pfx      = cur_lock;
        mar_next.insn_len      = full_len[3:0];
        mar_next.moffs         = (eff_imm_kind == 3'd5);
        mar_next.sreg_idx      = sreg_from_op(cur_0f, opc, fast_has_mrm_w ? reg_f : 3'd0);
        // moffs (A0..A3) always starts at w[1] -> decouples mar_next.disp from imm_pos (Add6) & 7:1 raw_imm mux!
        mar_next.disp          = (eff_imm_kind == 3'd5) ? (cur_asz32 ? {w[4], w[3], w[2], w[1]} : {16'd0, w[2], w[1]}) : disp_val;
        mar_next.imm           = (eff_imm_kind == 3'd5) ? 32'd0   : imm_val;
        mar_next.imm2          = (eff_imm_kind == 3'd6) ? raw_imm2 :
                                 (eff_imm_kind == 3'd7) ? {8'd0, raw_imm2[7:0]} : 16'd0;
        mar_next.grp_valid     = sop.grp_valid;
        // Pass raw modrm_has_sib/mod_f/rm_f directly (severs fast_has_mrm_w from ea_ctl_next -> d2_addr_gmask!)
        ea_ctl_next            = z486_predecode_ea_ctl(cur_asz32, modrm_has_sib, modrm_has_sib ? sib_b : 8'd0, mod_f, rm_f);

        // Compute branch targets, RSB return EIP, and fast branch redirect outside z486_struct_decode / F6-F7 / imm_tot!
        begin
            logic        br_is_rel8_c, br_rel_neg_c, br_can_dec_c, br_want_pred_c, br_want_rpush_c, br_want_rpop_c, br_is_cond_c;
            logic [2:0]  br_step3;
            logic [3:0]  br_body_len_c, rel_lane4_c;
            logic [4:0]  br_raw_need_c, rsb_lo5;
            logic [27:0] d1_eip_hi_p1;
            logic [31:0] base_ip32, base_plus_cnt32, br_off_c, ne_raw_c, ne_ip_c, rel_sum32, rel_tgt_c;
            logic        br_ok_c;
            br_is_rel8_c      = !cur_0f_fast && ((opc == 8'hEB) || (opc[7:4] == 4'h7) || (opc[7:2] == 6'b1110_00));
            br_body_len_c     = br_is_rel8_c ? 4'd2 : (cur_osz32 ? 4'd5 : 4'd3);
            br_step3          = br_body_len_c[2:0] + {2'd0, b0_is_pfx_w};
            br_off_c          = br_is_rel8_c ? {{24{w[1][7]}}, w[1]} :
                                (cur_osz32 ? {w[4], w[3], w[2], w[1]} : {{16{w[2][7]}}, w[2], w[1]});

            // Reuse parallel pre-decoded raw_need & ibuf_ge/le_need/is_gt15 (cuts 5 LUTs off rd_ptr_d1 -> d1_redir_f!)
            br_raw_need_c     = raw_need;

            // Fast carry-select RSB push EIP + single pure-FF-seeded 32b relative branch adder & 4b redirect lane!
            d1_eip_hi_p1      = d1_eip_in[31:4] + 28'd1;
            rsb_lo5           = {1'b0, d1_eip_in[3:0]} + {1'b0, br_raw_need_c[3:0]};
            ne_raw_c          = {rsb_lo5[4] ? d1_eip_hi_p1 : d1_eip_in[31:4], rsb_lo5[3:0]};
            ne_ip_c           = cs_d32 ? ne_raw_c : {16'd0, ne_raw_c[15:0]};
            base_ip32         = cs_d32 ? base_eip : {16'd0, base_eip[15:0]};
            base_plus_cnt32   = base_ip32 + {28'd0, base_cnt};
            rel_sum32         = base_plus_cnt32 + {29'd0, br_step3} + br_off_c;
            rel_tgt_c         = cur_osz32 ? rel_sum32 : {16'd0, rel_sum32[15:0]};
            rel_lane4_c       = b0_is_pfx_w ? rel_lane4_1_k : rel_lane4_0_k;
            br_rel_neg_c      = br_is_rel8_c ? w[1][7] : (cur_osz32 ? w[4][7] : w[2][7]);
            rsb_push_eip_next = ne_ip_c;
            pred_tgt_next     = (!cur_0f_fast && (opc == 8'hC3 || opc == 8'hC2)) ? rsb_tgt_in :
                                (!cur_0f_fast && (opc == 8'hFF))                  ? btb_ind_tgt_in :
                                                                                    rel_tgt_c;
            redir_lane4_next  = b0_is_pfx_w ? redir_lane4_1_k : redir_lane4_0_k;

            br_want_pred_c  = 1'b0;
            br_want_rpush_c = 1'b0;
            br_want_rpop_c  = 1'b0;
            br_is_cond_c    = 1'b0;
            if (!cur_lock) begin
                if (!cur_0f_fast && (opc == 8'hEB || opc == 8'hE9)) begin
                    br_want_pred_c = 1'b1;
                end else if (!cur_0f_fast && (opc == 8'hE8)) begin
                    br_want_pred_c  = 1'b1;
                    br_want_rpush_c = 1'b1;
                end else if (!cur_0f_fast && (opc == 8'hC3 || opc == 8'hC2)) begin
                    if (rsb_valid_in) begin
                        br_want_pred_c = 1'b1;
                        br_want_rpop_c = 1'b1;
                    end
                end else if ((!cur_0f_fast && ((opc[7:4] == 4'h7) || (opc[7:2] == 6'b1110_00))) ||
                             (cur_0f_fast && (opc[7:4] == 4'h8))) begin
                    br_is_cond_c = 1'b1;
                    if (btb_hit_in ? btb_take_in : br_rel_neg_c) br_want_pred_c = 1'b1;
                end else if (!cur_0f_fast && (opc == 8'hFF) && (reg_f == 3'd4 || reg_f == 3'd2)) begin
                    if (btb_ind_valid_in) begin
                        br_want_pred_c = 1'b1;
                        if (reg_f == 3'd2) br_want_rpush_c = 1'b1;
                    end
                end
            end

            br_can_dec_c = !flush && !halt_fetch && !fault_emitted_r && d2_ready && (base_cnt < 4'd15) &&
                           (!b0_is_pfx_w ? ((ibuf_count != 6'd0) && !(ibuf_fault_valid && (ibuf_count == 6'd1)))
                                         : ((cur_cnt < 4'd15) && (ibuf_count >= 6'd2) &&
                                            !(ibuf_fault_valid && (ibuf_count == 6'd2)) && !b1_is_pfx));
            br_ok_c      = br_can_dec_c && !is_gt15 &&
                           !(ibuf_fault_valid && ibuf_le_need && (ibuf_count <= {2'b00, rem15})) &&
                           ibuf_ge_need;

            pred_taken_next = br_ok_c && br_want_pred_c;
            cond_br_v_next  = br_ok_c && br_is_cond_c;
            back_ok_next    = !acc_active && !b0_is_pfx_w && br_is_rel8_c && (cur_osz32 == cs_d32) &&
                              (back_dist8_w[7:5] == 3'd0) && back_nowrap_w;
            fwd_ok_next     = !acc_active && !b0_is_pfx_w && br_is_rel8_c && (cur_osz32 == cs_d32) &&
                              !ibuf_bytes[1][7] && (fwd_dist8_w[7:5] == 3'd0) && fwd_nowrap_w;
            back_dist5_next = back_dist8_w[4:0];
            fwd_dist5_next  = fwd_dist8_w[4:0];
            rsb_push_next   = br_ok_c && br_want_rpush_c;
            rsb_pop_next    = br_ok_c && br_want_rpop_c;
        end

        if (!flush && !halt_fetch && !fault_emitted_r) begin
            if (base_cnt >= 4'd15) begin
                // 15 prefix bytes already accumulated -> >15-byte #GP(0) immediately before fetching byte 16!
                if (d2_ready) begin
                    emit_d2      = 1'b1;
                    emit_fault_c = 1'b1;
                    fkind_next   = 2'd1;
                end
            end else if (ibuf_count != 6'd0) begin
                if (ibuf_fault_valid && (ibuf_count == 6'd1)) begin
                    if (d2_ready) begin
                        emit_d2      = 1'b1;
                        emit_fault_c = 1'b1;
                        fkind_next   = ibuf_fault_kind;
                    end
                end else if (b0_is_pfx_w) begin
                    if (cur_cnt >= 4'd15) begin
                        // Consuming this 15th prefix hits len==15 before opcode -> #GP(0)
                        if (d2_ready) begin
                            emit_d2      = 1'b1;
                            emit_fault_c = 1'b1;
                            fkind_next   = 2'd1;
                        end
                    end else if (ibuf_count >= 6'd2) begin
                        if (ibuf_fault_valid && (ibuf_count == 6'd2)) begin
                            if (d2_ready) begin
                                emit_d2      = 1'b1;
                                emit_fault_c = 1'b1;
                                fkind_next   = ibuf_fault_kind;
                            end
                        end else if (b1_is_pfx) begin
                            // 2+ prefixes: swallow byte 0 into prefix accumulator
                            step_pfx_only = 1'b1;
                            cons_valid_c  = 1'b1;
                        end else begin
                            // 1-free-prefix/0F fast path: byte 1 is the opcode!
                            shift1 = 1'b1;
                        end
                    end else begin
                        // Only 1 byte in ibuf so far: swallow prefix into accumulator while PF fetches more
                        step_pfx_only = 1'b1;
                        cons_valid_c  = 1'b1;
                    end
                end

                // Decode opcode + ModR/M + SIB + disp + imm when not stepping prefix-only or already faulted
                if (!step_pfx_only && !emit_d2 && (!b0_is_pfx_w || shift1)) begin
                    // Compare directly against raw_need_0/1 & registered rem15 in parallel (bypasses raw_need mux -> LessThan11!)
                    if (ibuf_fault_valid && ibuf_le_need && (ibuf_count <= {2'b00, rem15})) begin
                        if (d2_ready) begin
                            emit_d2      = 1'b1;
                            emit_fault_c = 1'b1;
                            fkind_next   = ibuf_fault_kind;
                        end
                    end else if (ibuf_ge_need || (ibuf_count >= {2'b00, rem15})) begin
                        if (d2_ready) begin
                            emit_d2      = 1'b1;
                            cons_valid_c = !is_gt15;
                            emit_fault_c = is_gt15;
                            if (is_gt15) fkind_next = 2'd1;
                        end
                    end
                end
            end
        end
    end

    // Note: z486_btb_pf gives d1_redirect_valid strict priority over d1_consume_valid,
    // so decoupling !pred_taken_next from d1_consume_valid removes branch decode from d1_eip/rd_ptr CE!
    assign d1_consume_valid  = !flush && cons_valid_c;
    assign d1_consume_len    = cons_len_c;
    assign d1_redirect_valid = pred_taken_next;
    assign d1_redirect_eip   = pred_tgt_next;
    assign d1_redirect_lane4 = redir_lane4_next;
    assign d1_back_ok        = back_ok_next;
    assign d1_back_dist5     = back_dist5_next;
    assign d1_fwd_ok         = fwd_ok_next;
    assign d1_fwd_dist5      = fwd_dist5_next;
    assign d1_cond_br_valid  = cond_br_v_next;
    assign d1_cond_br_taken  = pred_taken_next;
    assign d1_rsb_push       = rsb_push_next;
    assign d1_rsb_push_eip   = rsb_push_eip_next;
    assign d1_rsb_pop        = rsb_pop_next;

    function automatic logic [2:0] fast_d2_amode_raw_fn(
        input logic       pfx_0f,
        input logic [7:0] opc,
        input logic       has_mrm,
        input logic [7:0] mrm_b
    );
        logic       is_mem_m;
        logic [2:0] reg_f_m;
        begin
            is_mem_m = !has_mrm || (mrm_b[7:6] != 2'd3);
            reg_f_m  = has_mrm ? mrm_b[5:3] : 3'd0;
            if (!pfx_0f) begin
                if ((opc == 8'h8F && reg_f_m == 3'd0) ||
                    (!is_mem_m && (opc == 8'hFF && (reg_f_m == 3'd2 || reg_f_m == 3'd6)))) begin
                    fast_d2_amode_raw_fn = ADDR_STACK;
                end else if (opc == 8'h06 || opc == 8'h0E || opc == 8'h16 || opc == 8'h1E ||
                             (opc[7:4] == 4'h5) || opc == 8'h68 || opc == 8'h6A ||
                             opc == 8'hC2 || opc == 8'hC3 || opc == 8'hC9 || opc == 8'hE8) begin
                    fast_d2_amode_raw_fn = ADDR_STACK;
                end else if (opc == 8'hA4 || opc == 8'hA5 || opc == 8'hAC || opc == 8'hAD) begin
                    fast_d2_amode_raw_fn = ADDR_ESI;
                end else if (opc == 8'hAA || opc == 8'hAB || opc == 8'hAE || opc == 8'hAF) begin
                    fast_d2_amode_raw_fn = ADDR_EDI;
                end else if (opc == 8'hD7) begin
                    fast_d2_amode_raw_fn = ADDR_EBX_AL;
                end else begin
                    fast_d2_amode_raw_fn = ADDR_EA;
                end
            end else begin
                fast_d2_amode_raw_fn = (opc == 8'hA0 || opc == 8'hA8) ? ADDR_STACK : ADDR_EA;
            end
        end
    endfunction

    // Pre-compute unprefixed vs 1-prefix amode IN PARALLEL before b0_is_pfx_w (cuts ~2.5 ns off d2_addr_gmask!)
    wire       am_mrm0_w = br0_p0f_w ? ibuf_b0_p1[2] : ibuf_b0_mrm0;
    wire       am_mrm1_w = br1_p0f_w ? ibuf_b1_p1[2] : ibuf_b1_mrm0;
    wire [2:0] am_raw0_w = fast_d2_amode_raw_fn(br0_p0f_w, ibuf_bytes[0], am_mrm0_w, ibuf_bytes[1]);
    wire [2:0] am_raw1_w = fast_d2_amode_raw_fn(br1_p0f_w, ibuf_bytes[1], am_mrm1_w, ibuf_bytes[2]);
    wire [2:0] am_fast_w = b0_is_pfx_w ? am_raw1_w : am_raw0_w;

    function automatic logic fast_d2_is_push_fn(input z486_mar_t m);
        logic is_mem_m;
        begin
            is_mem_m = (m.mod != 2'd3);
            if (!m.pfx_0f) begin
                fast_d2_is_push_fn =
                    (!is_mem_m && (m.opcode == 8'hFF) && (m.reg_f == 3'd2 || m.reg_f == 3'd6)) ||
                    (m.opcode == 8'h06 || m.opcode == 8'h0E || m.opcode == 8'h16 || m.opcode == 8'h1E ||
                     (m.opcode[7:3] == 5'b01010) || m.opcode == 8'h68 || m.opcode == 8'h6A || m.opcode == 8'hE8);
            end else begin
                fast_d2_is_push_fn = (m.opcode == 8'hA0 || m.opcode == 8'hA8);
            end
        end
    endfunction

    // Exact pre-decoded VIPT & branch flags for non-MSROM instructions (severs M10K u_disp_op_rom from ag_to_e_fire!)
    function automatic logic fast_d2_uses_vipt_fn(input z486_mar_t m);
        logic is_mem_m;
        begin
            is_mem_m = m.has_modrm && (m.mod != 2'd3);
            if (!m.pfx_0f) begin
                fast_d2_uses_vipt_fn =
                    (is_mem_m && (m.opcode != 8'h8D)) ||
                    ((m.opcode[7:5] == 3'b000) && (m.opcode[2:0] == 3'b110)) ||
                    (m.opcode[7:4] == 4'h5) ||
                    (m.opcode == 8'h68) || (m.opcode == 8'h6A) ||
                    ((m.opcode[7:4] == 4'hA) && (m.opcode[3:1] != 3'b011) && (m.opcode[3:1] != 3'b100)) ||
                    (m.opcode == 8'hC2) || (m.opcode == 8'hC3) || (m.opcode == 8'hC9) ||
                    (m.opcode == 8'hD7) || (m.opcode == 8'hE8) ||
                    ((m.opcode == 8'h8F) && (m.reg_f == 3'd0)) ||
                    ((m.opcode == 8'hFF) && (m.reg_f == 3'd2 || m.reg_f == 3'd6));
            end else begin
                fast_d2_uses_vipt_fn =
                    (is_mem_m && (m.opcode[7:3] != 5'b00100)) ||
                    (m.opcode == 8'hA0) || (m.opcode == 8'hA8);
            end
        end
    endfunction

    function automatic logic fast_d2_is_br_op_fn(input z486_mar_t m);
        begin
            if (!m.pfx_0f) begin
                fast_d2_is_br_op_fn =
                    (m.opcode[7:4] == 4'h7) || (m.opcode == 8'hC2) || (m.opcode == 8'hC3) ||
                    (m.opcode[7:2] == 6'b1110_00) ||
                    (m.opcode == 8'hE8) || (m.opcode == 8'hE9) || (m.opcode == 8'hEB) ||
                    ((m.opcode == 8'hFF) && (m.reg_f == 3'd2 || m.reg_f == 3'd4));
            end else begin
                fast_d2_is_br_op_fn = (m.opcode[7:4] == 4'h8);
            end
        end
    endfunction

    // Gate read-only Dispatch M10K ROMs purely on FF d2_ready (zero D1 length-decode -> ena0 path!)
    assign disp_rom_ce   = d2_ready;
    assign disp_op_addr  = op_addr_next;
    assign disp_grp_addr = grp_addr_next;

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            acc_active      <= 1'b0;
            acc_eip         <= 32'd0;
            acc_cnt         <= 4'd0;
            acc_osz32       <= 1'b0;
            acc_asz32       <= 1'b0;
            acc_seg_v       <= 1'b0;
            acc_seg         <= ZSEG_DS;
            acc_rep         <= 2'd0;
            acc_lock        <= 1'b0;
            acc_0f          <= 1'b0;
            fault_emitted_r <= 1'b0;
            d2_valid        <= 1'b0;
            d2_mar          <= '0;
            d2_ea_ctl       <= '0;
            d2_fast_amode   <= ADDR_EA;
            d2_fast_is_push    <= 1'b0;
            d2_fast_is_leave   <= 1'b0;
            d2_fast_is_pop_mem <= 1'b0;
            d2_fast_uses_vipt  <= 1'b0;
            d2_fast_uses_addr  <= 1'b0;
            d2_addr_gmask      <= 8'd0;
            d2_fast_is_br_op   <= 1'b0;
            d2_macro_eip    <= 32'd0;
            d2_fetch_fkind  <= 2'd0;
            d2_fetch_pflin  <= 32'd0;
            d2_fetch_pfcode <= 3'd0;
            d2_pred_taken   <= 1'b0;
            d2_pred_ctr     <= 2'd1;
            d2_pred_pht_idx <= 12'd0;
            d2_pred_tgt     <= 32'd0;
            d2_rsb_sp       <= 2'd0;
            d2_rsb_cnt      <= 3'd0;
        end else if (flush) begin
            acc_active      <= 1'b0;
            fault_emitted_r <= 1'b0;
            d2_valid        <= 1'b0;
            d2_fetch_fkind  <= 2'd0;
            d2_pred_taken   <= 1'b0;
        end else begin
            if (step_pfx_only) begin
                if (!acc_active) acc_eip <= d1_eip_in;
                acc_active <= 1'b1;
                acc_cnt    <= acc_cnt_next;
                acc_osz32  <= acc_osz32_next;
                acc_asz32  <= acc_asz32_next;
                acc_seg_v  <= acc_seg_v_next;
                acc_seg    <= acc_seg_next;
                acc_rep    <= acc_rep_next;
                acc_lock   <= acc_lock_next;
                acc_0f     <= acc_0f_next;
            end else if (emit_d2) begin
                acc_active <= 1'b0;
            end

            // Gate 256-bit D2 data regs on pure-FF d2_ready (cuts emit_d2 fanout from 256 -> 7!)
            if (d2_ready) begin
                if (emit_d2 && emit_fault_c) fault_emitted_r <= 1'b1;
                d2_valid        <= emit_d2;
                d2_mar          <= mar_next;
                d2_ea_ctl       <= ea_ctl_next;
                begin
                    logic [2:0] am_n;
                    logic       lv_n, pm_n, ua_n;
                    logic [7:0] ea_m, gm_n;
                    am_n = am_fast_w;
                    lv_n = !mar_next.pfx_0f && (mar_next.opcode == 8'hC9);
                    pm_n = !mar_next.pfx_0f && (mar_next.opcode == 8'h8F) && (mar_next.mod != 2'd3);
                    ua_n = fast_d2_uses_vipt_fn(mar_next) ||
                           (!mar_next.pfx_0f && mar_next.has_modrm && (mar_next.mod != 2'd3) && (mar_next.opcode == 8'h8D));
                    ea_m = 8'd0;
                    if (!mar_next.moffs) begin
                        if (ea_ctl_next.bs_en) ea_m = ea_m | (8'd1 << ea_ctl_next.bs_idx);
                        if (ea_ctl_next.ix_en) ea_m = ea_m | (8'd1 << ea_ctl_next.ix_idx);
                    end
                    gm_n = 8'd0;
                    if (ua_n) begin
                        case (am_n)
                            ADDR_EA:     gm_n = ea_m;
                            ADDR_STACK:  gm_n = lv_n ? 8'h20 : (pm_n ? (8'h10 | ea_m) : 8'h10);
                            ADDR_ESI:    gm_n = 8'h40;
                            ADDR_EDI:    gm_n = 8'h80;
                            ADDR_EBX_AL: gm_n = 8'h09;
                            default:     gm_n = 8'd0;
                        endcase
                    end
                    d2_fast_amode      <= am_n;
                    d2_fast_is_push    <= fast_d2_is_push_fn(mar_next);
                    d2_fast_is_leave   <= lv_n;
                    d2_fast_is_pop_mem <= pm_n;
                    d2_fast_uses_vipt  <= fast_d2_uses_vipt_fn(mar_next);
                    d2_fast_uses_addr  <= ua_n;
                    d2_addr_gmask      <= gm_n;
                end
                d2_fast_is_br_op   <= fast_d2_is_br_op_fn(mar_next);
                d2_macro_eip    <= macro_eip_next;
                d2_fetch_fkind  <= emit_d2 ? fkind_next : 2'd0;
                d2_fetch_pflin  <= pflin_next;
                d2_fetch_pfcode <= pfcode_next;
                d2_pred_taken   <= emit_d2 ? pred_taken_next : 1'b0;
                d2_pred_ctr     <= btb_ctr_in;
                d2_pred_pht_idx <= btb_pht_idx_in;
                d2_pred_tgt     <= pred_tgt_next;
                d2_rsb_sp       <= rsb_sp_in;
                d2_rsb_cnt      <= rsb_cnt_in;
            end
        end
    end

endmodule
