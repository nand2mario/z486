//
// z486 0-Delay-Slot Protected Mode, V86, Descriptor, Gate, 286/386 TSS & Vector Delivery Engine
// Protected-mode transition engine with Table 9-5 fault escalation.
//
`include "z486_platform.svh"
`include "z486_types.svh"

(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE AREA; -name QII_AUTO_PACKED_REGISTERS NORMAL" *)
module z486_prot_pm (
    input  logic              clk,
    input  logic              reset_n,

    // Live architectural state inputs
    input  logic              pe,
    input  logic              vm,
    input  logic [1:0]        cpl_in,
    input  logic [31:0]       cr0_in,
    input  logic [31:0]       cr3_in,
    input  logic [31:0]       dr6_in,
    input  logic [31:0]       dr7_in,
    input  logic [31:0]       eflags_in,
    input  logic [31:0]       eip_in,
    input  logic [31:0]       macro_eip_in,
    input  logic [3:0]        insn_len_in,
    input  logic              osz32_in,
    input  logic [2:0]        mar_sreg_in,
    input  logic [31:0]       gpr_in [0:7],
    input  z486_seg_t        segs_in [0:7],
    input  logic [31:0]       gdtr_base_in,
    input  logic [15:0]       gdtr_limit_in,
    input  logic [31:0]       idtr_base_in,
    input  logic [15:0]       idtr_limit_in,
    input  logic [31:0]       desc_lo_in,
    input  logic [31:0]       desc_hi_in,
    input  logic [31:0]       desc_lin_in,
    input  logic [31:0]       t4_in,
    input  logic [31:0]       t5_in,

    // Start command from EX stage
    input  logic              start_uop,       // Start OP_DESC_OP / OP_PROT_QUERY / SYS_IO_PERM_CHK / PM IRET / SW INT
    input  logic [5:0]        uop_op,
    input  logic [14:0]       uop_sub,
    input  logic [5:0]        uop_dst,
    input  logic [3:0]        uop_mem_bytes,
    input  logic [31:0]       src_a,
    input  logic [31:0]       src_b,
    input  logic [1:0]        sw_int_kind,     // 2 = INT imm8 (CD), 3 = INT3/INTO

    input  logic              start_exc,       // Deliver architectural fault / trap (#DE..#AC, #DB)
    input  logic [7:0]        exc_vec,
    input  logic              exc_has_err,
    input  logic [15:0]       exc_err,
    input  logic              exc_is_trap,     // 1 = post-instruction #DB trap (use eip_in, no rollback)

    input  logic              start_irq,       // Deliver external IRQ / NMI vector
    input  logic [7:0]        irq_vec,

    // Completion & result interface to EX
    output logic              busy,
    output logic              done,
    output logic [31:0]       res_out,
    output logic              suppress_wb_out,
    output logic              branched_out,    // Flush PF/D1/D2 to updated CS:EIP
    output logic              halted_set_out,
    output logic              triple_fault_out,
    output logic              tlb_flush_out,
    output logic              faulted_out,     // 1 when uop/vector terminated via fault delivery
    output logic              exc_fire_out,    // 1-cycle pulse on first fault inside prot_pm
    output logic [7:0]        exc_fire_vec_out,
    output logic [15:0]       exc_fire_err_out,

    // Explicit state writebacks (applied atomically by z486.sv as steps execute)
    output logic              wb_cpl_we,
    output logic [1:0]        wb_cpl,
    output logic              wb_eip_we,
    output logic [31:0]       wb_eip,
    output logic              wb_eflags_we,
    output logic [31:0]       wb_eflags,
    output logic              wb_cr0_ts_set,
    output logic              wb_cr3_we,
    output logic [31:0]       wb_cr3,
    output logic              wb_dr6_or_we,
    output logic              wb_dr7_clr_local,
    output logic              wb_rollback_ptrs,
    output logic              wb_gpr_we,
    output logic [2:0]        wb_gpr_idx,
    output logic [31:0]       wb_gpr_val,
    output logic              wb_seg_we,
    output logic [2:0]        wb_seg_idx,
    output z486_seg_t        wb_seg_val,
    output logic [5:0]        wb_seg_null_mask,
    output logic              wb_tmpa_we,
    output logic [31:0]       wb_tmpa,
    output logic              wb_t4_we,
    output logic [31:0]       wb_t4,
    output logic              wb_prot_we,
    output logic              wb_prot_alt,
    output logic              wb_prot_alt2,

    // Shared Authoritative Memory Interface (`z486_mmu_arb`)
    output logic              pm_mem_req,
    output z486_auth_kind_t  pm_mem_kind,
    output logic              pm_mem_sup,
    output logic              pm_mem_linear,
    output logic [2:0]        pm_mem_seg,
    output logic [31:0]       pm_mem_off,
    output logic [3:0]        pm_mem_bytes,
    output logic [63:0]       pm_mem_wdata,
    input  logic              pm_mem_done,
    input  logic              pm_mem_fault,
    input  logic [7:0]        pm_mem_fvec,
    input  logic              pm_mem_fherr,
    input  logic [15:0]       pm_mem_ferr,
    input  logic [63:0]       pm_mem_rdata
);

    // -------------------------------------------------------------------------
    // Descriptor Parsing Helpers (matches `prot_pm.c:21-47`)
    // -------------------------------------------------------------------------
    typedef struct packed {
        logic [31:0] base;
        logic [19:0] limit_raw;
        logic [3:0]  tp;
        logic        s;
        logic [1:0]  dpl;
        logic        p;
        logic        db;
        logic        g;
        logic        a;
    } pdesc_t;

    function automatic logic [31:0] pdesc_lim(input pdesc_t d);
        begin
            pdesc_lim = d.g ? {d.limit_raw, 12'hFFF} : {12'h000, d.limit_raw};
        end
    endfunction

    function automatic pdesc_t parse_desc(input logic [31:0] lo, input logic [31:0] hi);
        pdesc_t d;
        begin
            d.base      = {hi[31:24], hi[7:0], lo[31:16]};
            d.limit_raw = {hi[19:16], lo[15:0]};
            d.tp        = hi[11:8];
            d.s         = hi[12];
            d.dpl       = hi[14:13];
            d.p         = hi[15];
            d.db        = hi[22];
            d.g         = hi[23];
            d.a         = hi[8];
            parse_desc  = d;
        end
    endfunction

    function automatic z486_seg_t desc_to_seg(
        input logic [15:0] sel,
        input pdesc_t      d,
        input logic        is_cs_load
    );
        z486_seg_t s;
        logic [1:0] eff_dpl;
        begin
            s.sel       = sel;
            s.base      = d.base;
            s.limit_raw = d.limit_raw;
            eff_dpl     = (is_cs_load && d.s && (d.tp[3:2] == 2'b11)) ? sel[1:0] : d.dpl;
            s.flags     = z486_make_seg_flags(d.tp, d.s, eff_dpl, d.p, d.db, d.g, d.a);
            desc_to_seg = s;
        end
    endfunction

    function automatic z486_seg_t make_null_seg(input logic [15:0] sel);
        z486_seg_t s;
        begin
            s.sel         = sel;
            s.base        = 32'd0;
            s.limit_raw   = 20'hFFFFF;
            s.flags       = z486_make_seg_flags(4'd0, 1'b0, 2'd0, 1'b1, 1'b0, 1'b0, 1'b0);
            make_null_seg = s;
        end
    endfunction

    function automatic z486_seg_t make_rm_v86_seg(
        input logic [2:0]  sidx,
        input logic [15:0] sel,
        input logic        is_v86
    );
        z486_seg_t s;
        begin
            s.sel       = sel;
            s.base      = {12'd0, sel, 4'd0};
            s.limit_raw = 20'h0FFFF;
            if (is_v86) begin
                s.flags = z486_make_seg_flags(4'h2, 1'b0, 2'd3, 1'b1, 1'b0, 1'b0, 1'b0);
            end else begin
                s.flags = z486_make_seg_flags((sidx == ZSEG_CS) ? 4'hB : 4'h3,
                                               1'b1, 2'd0, 1'b1, 1'b0, 1'b0, 1'b1);
            end
            make_rm_v86_seg = s;
        end
    endfunction

    function automatic logic is_contrib_vec(input logic [7:0] v);
        begin
            is_contrib_vec = (v == 8'd0) || (v == 8'd10) || (v == 8'd11) || (v == 8'd12) || (v == 8'd13);
        end
    endfunction

    localparam logic [2:0]
        WSM_CUR_DATA = 3'd0,
        WSM_CUR_CS   = 3'd1,
        WSM_CUR_BSY  = 3'd2,
        WSM_SAVE_CS  = 3'd3,
        WSM_SAVE_BSY = 3'd4,
        WSM_NULL     = 3'd5,
        WSM_RM       = 3'd6,
        WSM_V86      = 3'd7;

    localparam logic [2:0]
        PSEQ_CALL_FAR = 3'd0,
        PSEQ_CG_MORE  = 3'd1,
        PSEQ_IDT_SAME = 3'd2,
        PSEQ_IDT_PRIV = 3'd3,
        PSEQ_IDT_VM   = 3'd4,
        PSEQ_TSW_ERR  = 3'd5;

    // -------------------------------------------------------------------------
    // Main FSM State Encoding
    // -------------------------------------------------------------------------
    typedef enum logic [6:0] {
        PS_IDLE              = 7'd0,

        // Shared Micro-Subroutines (return to `sub_ret`)
        PS_SUB_DESC_LO_W     = 7'd1,
        PS_SUB_DESC_HI_REQ   = 7'd2,
        PS_SUB_DESC_HI_W     = 7'd3,
        PS_SUB_ACC_W         = 7'd4,
        PS_SUB_PUSH_SEQ      = 7'd5,
        PS_SUB_PUSH_WAIT     = 7'd6,
        PS_SUB_TSS_SP_W      = 7'd7,
        PS_SUB_TSS_SS_REQ    = 7'd8,
        PS_SUB_TSS_SS_W      = 7'd9,
        PS_SUB_TSS_SS_CHK    = 7'd10,
        PS_SUB_TSS_SS_DONE   = 7'd11,

        // Fault Escalation Dispatcher (Intel 486 PRM Table 9-5)
        PS_FAULT_HANDLE      = 7'd12,

        // OP_PROT_QUERY (LAR / LSL / VERR / VERW)
        PS_QRY_EVAL          = 7'd13,

        // DESC_COMMIT_SEG
        PS_CSEG_DONE         = 7'd14,

        // SYS_IO_PERM_CHK
        PS_IOPM_MAP_W        = 7'd15,
        PS_IOPM_LOOP         = 7'd16,
        PS_IOPM_BYTE_W       = 7'd17,

        // DESC_COMMIT_CS (RETF / JMP FAR / CALL FAR / Call Gate / Task Gate / TSS)
        PS_CCS_RETF_SAME_DONE= 7'd18,
        PS_CCS_RETF_OUT_ESP  = 7'd19,
        PS_CCS_RETF_OUT_SS_R = 7'd20,
        PS_CCS_RETF_OUT_SS_W = 7'd21,
        PS_CCS_RETF_OUT_DESC = 7'd22,
        PS_CCS_RETF_OUT_ACC1 = 7'd23,
        PS_CCS_RETF_OUT_FIN  = 7'd24,
        PS_CCS_DIR_PUSH_DONE = 7'd25,
        PS_CCS_DIR_FIN       = 7'd26,
        PS_CCS_CG_CS_CHK     = 7'd27,
        PS_CCS_CG_SAME_PUSH  = 7'd28,
        PS_CCS_CG_SAME_FIN   = 7'd29,
        PS_CCS_CG_MORE_TSS   = 7'd30,
        PS_CCS_CG_MORE_PRM   = 7'd31,
        PS_CCS_CG_MORE_PRM_W = 7'd32,
        PS_CCS_CG_MORE_PUSH  = 7'd33,
        PS_CCS_CG_MORE_FIN   = 7'd34,
        PS_CCS_TG_TSS_CHK    = 7'd35,

        // Protected-Mode IRET (`FCTL_IRET_COMMIT`)
        PS_IRET_NT_LINK_W    = 7'd36,
        PS_IRET_NT_DESC_CHK  = 7'd37,
        PS_IRET_STK_LOOP     = 7'd38,
        PS_IRET_STK_WAIT     = 7'd39,
        PS_IRET_V86_LOOP     = 7'd40,
        PS_IRET_V86_WAIT     = 7'd41,
        PS_IRET_CS_CHK       = 7'd42,
        PS_IRET_SAME_FIN     = 7'd43,
        PS_IRET_OUT_ESP_W    = 7'd44,
        PS_IRET_OUT_SS_REQ   = 7'd45,
        PS_IRET_OUT_SS_W     = 7'd46,
        PS_IRET_OUT_SS_CHK   = 7'd47,
        PS_IRET_OUT_ACC_SS   = 7'd48,
        PS_IRET_OUT_FIN      = 7'd49,

        // Interrupt / Exception Delivery (`deliver_vector`)
        PS_VEC_START         = 7'd50,
        PS_VEC_RM_IVT_W      = 7'd51,
        PS_VEC_RM_FIN        = 7'd52,
        PS_VEC_IDT_LO_W      = 7'd53,
        PS_VEC_IDT_HI_REQ    = 7'd54,
        PS_VEC_IDT_HI_W      = 7'd55,
        PS_VEC_IDT_TG_CHK    = 7'd56,
        PS_VEC_IDT_CS_CHK    = 7'd57,
        PS_VEC_IDT_TSS_DONE  = 7'd58,
        PS_VEC_IDT_PUSH_DONE = 7'd59,
        PS_VEC_IDT_FIN       = 7'd60,

        // Hardware 286/386 Task Switch (`perform_task_switch`)
        PS_TSW_START         = 7'd61,
        PS_TSW_SAVE_LOOP     = 7'd62,
        PS_TSW_SAVE_WAIT     = 7'd63,
        PS_TSW_LOAD_LOOP     = 7'd64,
        PS_TSW_LOAD_WAIT     = 7'd65,
        PS_TSW_OLD_HI_REQ    = 7'd66,
        PS_TSW_OLD_HI_W      = 7'd67,
        PS_TSW_OLD_CLR_W     = 7'd68,
        PS_TSW_NEW_BSY_REQ   = 7'd69,
        PS_TSW_NEW_BSY_W     = 7'd70,
        PS_TSW_LINK_REQ      = 7'd71,
        PS_TSW_LINK_W        = 7'd72,
        PS_TSW_COMMIT_CORE   = 7'd73,
        PS_TSW_LDT_CHK       = 7'd74,
        PS_TSW_SEG_START     = 7'd75,
        PS_TSW_CS_CHK        = 7'd76,
        PS_TSW_CS_ACC        = 7'd77,
        PS_TSW_SS_CHK        = 7'd78,
        PS_TSW_SS_ACC        = 7'd79,
        PS_TSW_DSEG_NEXT     = 7'd80,
        PS_TSW_DSEG_CHK      = 7'd81,
        PS_TSW_DSEG_ACC      = 7'd82,
        PS_TSW_FIN_CHK       = 7'd83,
        PS_TSW_ERR_PUSH_DONE = 7'd84,
        PS_SUB_DESC_START    = 7'd85,
        PS_SUB_ACC_START     = 7'd86,
        PS_SUB_TSS_START     = 7'd87,
        PS_CCS_RETF_OUT_FIN2 = 7'd88,
        PS_CCS_CG_MORE_FIN2  = 7'd89,
        PS_IRET_V86_COMMIT   = 7'd90,
        PS_IRET_OUT_FIN2     = 7'd91,
        PS_VEC_IDT_FIN2      = 7'd92,
        PS_TSW_GPR_COMMIT    = 7'd93,
        PS_TSW_V86_SEGS      = 7'd94,
        PS_UOP_START         = 7'd95
    } pstate_t;

    pstate_t pstate;
    pstate_t sub_ret, tss_ret;

    assign busy = (pstate != PS_IDLE);

    // Fault escalation tracking (Table 9-5)
    logic        flt_pend;
    logic [7:0]  flt_vec, first_flt_vec;
    logic        flt_herr;
    logic [15:0] flt_err;
    logic [1:0]  flt_depth;      // 0=normal, 1=delivering 1st fault, 2=delivering #DF

    // Subroutine working registers
    logic [31:0] cur_dlo, cur_dlin;
    logic [15:0] cur_dhi_mid_r;
    pdesc_t      cur_desc;
    logic [15:0] sub_sel;
    logic        sub_ext;
    logic [7:0]  sub_lim_vec;

    // Frame-push sequence registers (zero pseq_buf FF array; words generated on the fly from pseq_mode_r!)
    logic        pseq_use_tss;
    logic [31:0] pseq_sp;
    logic [2:0]  pseq_wbytes;    // 2 or 4
    logic        pseq_sup;
    logic [2:0]  pseq_mode_r;
    logic [31:0] pseq_pefl_r;
    logic [5:0]  pseq_cnt, pseq_idx;
    logic [31:0] pm_wdata32_r;
    assign pm_mem_wdata = {32'd0, pm_wdata32_r};

    // Compact registered segment writeback controls driving ONE shared combinational formatter
    logic [2:0]  wb_seg_mode_r;
    logic [15:0] wb_seg_sel_r;

    // Mark-accessed shared input latches
    logic [31:0] mark_dlin_r;
    logic [7:0]  mark_acc_r, mark_mask_r;

    // TSS inner stack loader registers (tss_out_ss formed combinationally from cur_desc!)
    logic [1:0]  tss_req_cpl;
    logic        tss_req_ext;
    logic        tss_is32_tmp;
    logic [4:0]  tss_off5_r;
    logic [31:0] tss_raw_sp;
    logic [15:0] tss_raw_ss;
    logic [31:0] tss_out_esp;
    z486_seg_t  tss_out_ss;
    assign tss_out_ss = desc_to_seg((tss_raw_ss & 16'hFFFC) | {14'd0, tss_req_cpl}, cur_desc, 1'b1);

    // Operation-specific scratch registers
    logic [5:0]  uop_op_r;
    logic [14:0] uop_sub_r;
    logic [5:0]  uop_dst_r;
    logic [3:0]  uop_bytes_r;
    logic [31:0] ua_r, ub_r;
    logic        osz32_r;
    logic        uop_start_lim_viol_r;
    logic [31:0] next_eip_r;
    logic [1:0]  sw_int_kind_r;

    // Vector delivery registers (shares cg_sel_r, cg_off_r, cd_save_r, cdlin_save_r, chi_save_r!)
    logic [7:0]  v_vec;
    logic [1:0]  v_kind;         // 0=IRQ, 1=EXC, 2=INT imm8, 3=INT3/INTO
    logic        v_herr;
    logic [15:0] v_err;
    logic [31:0] v_saved_eip;
    logic        v_ext, v_gate32, v_int_gate, v_from_vm;

    // Shared Call-Gate / RETF / IRET / Vector code-descriptor & stack scratch
    logic [15:0] cg_sel_r;
    logic [31:0] cg_off_r, out_esp_r, cdlin_save_r;
    logic [7:0]  chi_acc_r;
    logic [4:0]  cg_pcnt_r, cg_pidx_r;
    logic        cg_32_r;
    pdesc_t      cd_save_r;
    `Z486_BLOCK_RAM_NO_RW_CHECK reg [31:0] cg_params [0:39];
    logic [31:0] cg_rd_q;
    wire  [5:0]  cg_next_pidx = ((pstate == PS_SUB_PUSH_WAIT) && pm_mem_done && !pm_mem_fault)
                              ? (pseq_idx + 6'd1) : pseq_idx;
    wire  [4:0]  cg_param_idx = cg_pcnt_r - 5'd1 - 5'(cg_next_pidx - 6'd2);
    wire  [2:0]  tsw_gpr_ridx = (pstate == PS_TSW_COMMIT_CORE) ? 3'd1 :
                                (pstate == PS_TSW_GPR_COMMIT)  ? (tsw_dseg_k + 3'd1) : 3'd0;
    wire  [5:0]  cg_rd_addr   = ((pstate == PS_SUB_PUSH_SEQ) || (pstate == PS_SUB_PUSH_WAIT))
                              ? {1'b0, cg_param_idx} : {3'b100, tsw_gpr_ridx};
    wire  [2:0]  tsw_wr_gidx  = tsw_new32 ? 3'(tsw_step - 5'd3) : 3'(tsw_step - 5'd2);
    wire         tsw_gpr_wr   = (pstate == PS_TSW_LOAD_WAIT) && pm_mem_done && !pm_mem_fault &&
                                (tsw_new32 ? ((tsw_step >= 5'd3) && (tsw_step < 5'd11))
                                           : ((tsw_step >= 5'd2) && (tsw_step < 5'd10)));
    wire         cg_wr_en     = ((pstate == PS_CCS_CG_MORE_PRM_W) && pm_mem_done && !pm_mem_fault) || tsw_gpr_wr;
    wire  [5:0]  cg_wr_addr   = tsw_gpr_wr ? {3'b100, tsw_wr_gidx} : {1'b0, cg_pidx_r};
    wire  [31:0] cg_wr_data   = (tsw_gpr_wr && !tsw_new32)
                              ? {pm_gpr_mux[31:16], pm_mem_rdata[15:0]}
                              : pm_mem_rdata[31:0];
    always_ff @(posedge clk) begin
        if (cg_wr_en) cg_params[cg_wr_addr] <= cg_wr_data;
        cg_rd_q <= cg_params[cg_rd_addr];
    end
    logic [3:0]  iret_idx;

    // IO bitmap scratch
    logic [15:0] io_port_r, io_map_base_r;
    logic [3:0]  io_idx_r;

    // Task switch scratch (shares cg_params[32..39] for GPRs, cd_save_r/chi_acc_r/cg_sel_r/cdlin_save_r/cg_off_r/out_esp_r/v_err!)
    logic [1:0]  tsw_reason;     // 0=JMP, 1=CALL, 2=INT, 3=IRET
    logic        tsw_ext, tsw_push_err;
    logic        tsw_new32;
    logic [31:0] tsw_old_dlin;
    logic [4:0]  tsw_step;
    logic [31:0] tsw_n_efl;
    logic [15:0] tsw_n_sel [0:5];
    logic [15:0] tsw_n_ldt;
    logic        tsw_n_trap_b;
    logic [2:0]  tsw_dseg_k;
    logic        tsw_committed_r;

    // Single shared GPR & segment-selector read muxes across PS_SUB_PUSH_SEQ, PS_TSW_SAVE_LOOP, and PS_TSW_LOAD_WAIT
    logic [2:0]  pm_gidx_c, pm_sidx_c;
    wire  [31:0] pm_gpr_mux    = gpr_in[pm_gidx_c];
    wire  [15:0] pm_sel_mux    = segs_in[pm_sidx_c].sel;
    wire         tsw_old32_w   = segs_in[ZSEG_TR].flags[15];
    wire  [31:0] tsw_old_efl_w = (tsw_reason == 2'd3) ? (eflags_in & ~(32'd1 << EFL_BIT_NT)) : eflags_in;
    wire  [31:0] tsw_sv_eip_w  = (tsw_reason == 2'd2) ? v_saved_eip : next_eip_r;

    // Combinational forwarding of 1-cycle registered writebacks so back-to-back FSM states
    // Bypass only 2-bit CPL; segment caches, EFLAGS, EIP, and ESP are always
    // updated in z486.sv at least 1 cycle before any state reads them back!
    logic [1:0]  cpl_eff;
    z486_seg_t  cur_pseq_ss;
    assign cur_pseq_ss = pseq_use_tss ? tss_out_ss : segs_in[ZSEG_SS];

    // Single shared combinational segment formatter (replaces 27 desc_to_seg / make_rm_v86_seg instances!)
    always_comb begin
        pdesc_t sd_use;
        sd_use = (wb_seg_mode_r == WSM_SAVE_CS || wb_seg_mode_r == WSM_SAVE_BSY) ? cd_save_r : cur_desc;
        if (wb_seg_mode_r == WSM_CUR_BSY || wb_seg_mode_r == WSM_SAVE_BSY) begin
            sd_use.tp = sd_use.tp | 4'd2;
        end
        case (wb_seg_mode_r)
            WSM_NULL: wb_seg_val = make_null_seg(wb_seg_sel_r);
            WSM_RM:   wb_seg_val = make_rm_v86_seg(wb_seg_idx, wb_seg_sel_r, 1'b0);
            WSM_V86:  wb_seg_val = make_rm_v86_seg(wb_seg_idx, wb_seg_sel_r, 1'b1);
            default:  wb_seg_val = desc_to_seg(wb_seg_sel_r, sd_use,
                                               (wb_seg_mode_r == WSM_CUR_CS) || (wb_seg_mode_r == WSM_SAVE_CS));
        endcase
    end

    assign cpl_eff = wb_cpl_we ? wb_cpl : cpl_in;

    // Single shared segment byte-limit expander across all mutually exclusive PM states!
    z486_seg_t lim_seg_mux;
    always_comb begin
        case (pstate)
            PS_SUB_PUSH_SEQ: lim_seg_mux = cur_pseq_ss;
            PS_SUB_TSS_START,
            PS_IOPM_LOOP:    lim_seg_mux = segs_in[ZSEG_TR];
            PS_TSW_FIN_CHK:  lim_seg_mux = segs_in[ZSEG_CS];
            PS_UOP_START:    lim_seg_mux = (uop_op_r == OP_SYS_OP && uop_sub_r == SYS_IO_PERM_CHK)
                                         ? segs_in[ZSEG_TR] : segs_in[ZSEG_LDTR];
            default:         lim_seg_mux = segs_in[ZSEG_LDTR];
        endcase
    end
    wire [31:0] shared_seg_lim = z486_seg_byte_limit(lim_seg_mux);
    wire [31:0] ldtr_byte_lim  = z486_seg_byte_limit(segs_in[ZSEG_LDTR]);

    // Single shared pdesc_lim expander + 32-bit comparator across all 12 descriptor limit sites!
    pdesc_t      parsed_in_c;
    assign       parsed_in_c = parse_desc(desc_lo_in, desc_hi_in);
    // Pure-FF descriptor limit comparators (zero pstate -> Selector71 -> LessThan2 -> mark_dlin_r cone!)
    wire [31:0] cur_desc_lim_c     = pdesc_lim(cur_desc);
    wire [31:0] cd_save_lim_c      = pdesc_lim(cd_save_r);
    wire        cur_lim_viol_32_c  = (cg_off_r > cur_desc_lim_c);
    wire        cur_lim_viol_osz_c = ((osz32_r ? cg_off_r : {16'd0, cg_off_r[15:0]}) > cur_desc_lim_c);
    wire        cd_lim_viol_32_c   = (cg_off_r > cd_save_lim_c);
    wire        cd_lim_viol_osz_c  = ((osz32_r ? cg_off_r : {16'd0, cg_off_r[15:0]}) > cd_save_lim_c);
    wire        cd_lim_viol_tss_c  = ((cd_save_r.tp[3] ? 32'h0000_0066 : 32'h0000_002A) > cd_save_lim_c);

    // Single shared GDT / LDT descriptor bounds & linear address unit (decoupled from pstate -> lim_seg_mux!)
    wire [15:0] lk_sel  = (pstate == PS_UOP_START) ? ua_r[15:0] : sub_sel;
    wire [31:0] lk_base = lk_sel[2] ? segs_in[ZSEG_LDTR].base : gdtr_base_in;
    wire [31:0] lk_lim  = lk_sel[2] ? ldtr_byte_lim : {16'd0, gdtr_limit_in};
    wire [31:0] lk_dlin = lk_base + {16'd0, lk_sel[15:3], 3'b000};
    wire        lk_ok   = !(lk_sel[2] && (((segs_in[ZSEG_LDTR].sel & 16'hFFFC) == 16'd0) || !segs_in[ZSEG_LDTR].flags[8])) &&
                          ({16'd0, lk_sel[15:3], 3'b111} <= lk_lim);

    // Precomputed compact sub-offsets & ONE shared 32-bit address/ESP adder across all 115 PM states!
    wire        pseq_s32_c  = cur_pseq_ss.flags[7];
    wire [31:0] pseq_sub_c  = pseq_sp - {29'd0, pseq_wbytes};
    wire [31:0] pseq_nsp_c  = pseq_s32_c ? pseq_sub_c : {pseq_sp[31:16], pseq_sub_c[15:0]};
    wire [31:0] pseq_off_c  = pseq_s32_c ? pseq_nsp_c : {16'd0, pseq_nsp_c[15:0]};
    wire        tss_is32_c  = segs_in[ZSEG_TR].flags[15];
    wire [4:0]  tss_off5_c  = tss_is32_c ? (5'd4 + {tss_req_cpl, 3'b000}) : (5'd2 + {1'b0, tss_req_cpl, 2'b00});
    wire [16:0] iopm_p17_c  = {1'b0, io_port_r} + {13'd0, io_idx_r};
    wire [16:0] iopm_boff_c = {1'b0, io_map_base_r} + {3'd0, iopm_p17_c[16:3]};
    wire [31:0] insn_neip_c = macro_eip_in + {28'd0, insn_len_in};

    logic [6:0]  tsw_save_off7_c, tsw_load_off7_c;
    logic [3:0]  tsw_save_wb_c, tsw_load_rb_c;
    logic [31:0] tsw_save_val_c;
    wire  [3:0]  pseq_fslot_c = ((pseq_mode_r == PSEQ_IDT_VM)   ? 4'd0 :
                                 (pseq_mode_r == PSEQ_IDT_PRIV) ? 4'd4 : 4'd6) + pseq_idx[3:0];
    always_comb begin
        logic [3:0] s_m2, s_m3, s_m10, s_m11;
        s_m2  = 4'(tsw_step - 5'd2);
        s_m3  = 4'(tsw_step - 5'd3);
        s_m10 = 4'(tsw_step - 5'd10);
        s_m11 = 4'(tsw_step - 5'd11);

        if (pstate == PS_TSW_LOAD_WAIT)      pm_gidx_c = tsw_wr_gidx;
        else if (pstate == PS_TSW_SAVE_LOOP) pm_gidx_c = s_m2[2:0];
        else                                 pm_gidx_c = 3'd4;

        if (pstate == PS_TSW_SAVE_LOOP) begin
            pm_sidx_c = s_m10[2:0];
        end else if (pseq_mode_r == PSEQ_CALL_FAR) begin
            pm_sidx_c = ZSEG_CS;
        end else if (pseq_mode_r == PSEQ_CG_MORE) begin
            pm_sidx_c = (pseq_idx == 6'd0) ? ZSEG_SS : ZSEG_CS;
        end else begin
            case (pseq_fslot_c)
                4'd0:    pm_sidx_c = ZSEG_GS;
                4'd1:    pm_sidx_c = ZSEG_FS;
                4'd2:    pm_sidx_c = ZSEG_DS;
                4'd3:    pm_sidx_c = ZSEG_ES;
                4'd4:    pm_sidx_c = ZSEG_SS;
                default: pm_sidx_c = ZSEG_CS;
            endcase
        end

        if (tsw_step == 5'd0)      tsw_save_val_c = tsw_sv_eip_w;
        else if (tsw_step == 5'd1) tsw_save_val_c = tsw_old_efl_w;
        else if (tsw_step < 5'd10) tsw_save_val_c = pm_gpr_mux;
        else                       tsw_save_val_c = {16'd0, pm_sel_mux};

        if (tsw_old32_w) begin
            if (tsw_step == 5'd0)       begin tsw_save_off7_c = 7'h20; tsw_save_wb_c = 4'd4; end
            else if (tsw_step == 5'd1)  begin tsw_save_off7_c = 7'h24; tsw_save_wb_c = 4'd4; end
            else if (tsw_step < 5'd10)  begin tsw_save_off7_c = 7'h28 + {1'b0, s_m2, 2'b00};  tsw_save_wb_c = 4'd4; end
            else                        begin tsw_save_off7_c = 7'h48 + {1'b0, s_m10, 2'b00}; tsw_save_wb_c = 4'd2; end
        end else begin
            tsw_save_wb_c = 4'd2;
            if (tsw_step == 5'd0)       tsw_save_off7_c = 7'h0E;
            else if (tsw_step == 5'd1)  tsw_save_off7_c = 7'h10;
            else if (tsw_step < 5'd10)  tsw_save_off7_c = 7'h12 + {2'b00, s_m2, 1'b0};
            else                        tsw_save_off7_c = 7'h22 + {2'b00, s_m10, 1'b0};
        end

        if (tsw_new32) begin
            if (tsw_step == 5'd0)       begin tsw_load_off7_c = 7'h1C; tsw_load_rb_c = 4'd4; end
            else if (tsw_step == 5'd1)  begin tsw_load_off7_c = 7'h20; tsw_load_rb_c = 4'd4; end
            else if (tsw_step == 5'd2)  begin tsw_load_off7_c = 7'h24; tsw_load_rb_c = 4'd4; end
            else if (tsw_step < 5'd11)  begin tsw_load_off7_c = 7'h28 + {1'b0, s_m3, 2'b00};  tsw_load_rb_c = 4'd4; end
            else if (tsw_step < 5'd17)  begin tsw_load_off7_c = 7'h48 + {1'b0, s_m11, 2'b00}; tsw_load_rb_c = 4'd2; end
            else if (tsw_step == 5'd17) begin tsw_load_off7_c = 7'h60; tsw_load_rb_c = 4'd2; end
            else                        begin tsw_load_off7_c = 7'h64; tsw_load_rb_c = 4'd2; end
        end else begin
            if (tsw_step == 5'd0)       begin tsw_load_off7_c = 7'h0E; tsw_load_rb_c = 4'd2; end
            else if (tsw_step == 5'd1)  begin tsw_load_off7_c = 7'h10; tsw_load_rb_c = 4'd2; end
            else if (tsw_step < 5'd10)  begin tsw_load_off7_c = 7'h12 + {2'b00, s_m2, 1'b0};  tsw_load_rb_c = 4'd2; end
            else if (tsw_step < 5'd14)  begin tsw_load_off7_c = 7'h22 + {2'b00, s_m10, 1'b0}; tsw_load_rb_c = 4'd2; end
            else                        begin tsw_load_off7_c = 7'h2A; tsw_load_rb_c = 4'd2; end
        end
    end

    logic [31:0] pm_addr_a, pm_addr_b;
    logic        pm_ss_s32_c, pm_is_ss_off_c;
    always_comb begin
        pm_addr_a      = gpr_in[4];
        pm_addr_b      = 32'd0;
        pm_ss_s32_c    = segs_in[ZSEG_SS].flags[7];
        pm_is_ss_off_c = 1'b0;
        case (pstate)
            PS_UOP_START: begin
                if (uop_op_r == OP_FLAGS_CTL) begin
                    pm_addr_a = segs_in[ZSEG_TR].base;
                end else if (uop_op_r == OP_SYS_OP) begin
                    pm_addr_a = segs_in[ZSEG_TR].base;
                    pm_addr_b = 32'h0000_0066;
                end else if (uop_op_r == OP_PROT_QUERY) begin
                    pm_addr_a = lk_dlin;
                end else begin
                    pm_addr_b      = {16'd0, t5_in[15:0]};
                    pm_is_ss_off_c = 1'b1;
                end
            end
            PS_SUB_DESC_START:   pm_addr_a = lk_dlin;
            PS_SUB_DESC_HI_REQ:  begin pm_addr_a = cur_dlin;              pm_addr_b = 32'd4; end
            PS_SUB_ACC_START:    begin pm_addr_a = mark_dlin_r;           pm_addr_b = 32'd5; end
            PS_SUB_PUSH_SEQ:     begin pm_addr_a = cur_pseq_ss.base;      pm_addr_b = pseq_off_c; end
            PS_SUB_TSS_START:    begin pm_addr_a = segs_in[ZSEG_TR].base; pm_addr_b = {27'd0, tss_off5_c}; end
            PS_SUB_TSS_SS_REQ:   begin pm_addr_a = segs_in[ZSEG_TR].base; pm_addr_b = {26'd0, {1'b0, tss_off5_r} + (tss_is32_tmp ? 6'd4 : 6'd2)}; end
            PS_IOPM_LOOP:        begin pm_addr_a = segs_in[ZSEG_TR].base; pm_addr_b = {15'd0, iopm_boff_c}; end
            PS_CCS_RETF_SAME_DONE: pm_addr_b = {16'd0, t5_in[15:0]};
            PS_CCS_RETF_OUT_SS_R: begin
                pm_addr_a      = pseq_sp;
                pm_addr_b      = osz32_r ? 32'd4 : 32'd2;
                pm_is_ss_off_c = 1'b1;
            end
            PS_CCS_RETF_OUT_FIN2: begin
                pm_addr_a   = osz32_r ? out_esp_r : {gpr_in[4][31:16], out_esp_r[15:0]};
                pm_addr_b   = (uop_sub_r == FCTL_IRET_COMMIT) ? 32'd0 : {16'd0, t5_in[15:0]};
                pm_ss_s32_c = cur_desc.db;
            end
            PS_CCS_CG_MORE_PRM: begin
                pm_addr_b      = cg_32_r ? {25'd0, cg_pidx_r, 2'b00} : {26'd0, cg_pidx_r, 1'b0};
                pm_is_ss_off_c = 1'b1;
            end
            PS_IRET_STK_LOOP: begin
                pm_addr_b      = osz32_r ? {26'd0, iret_idx, 2'b00} : {27'd0, iret_idx, 1'b0};
                pm_is_ss_off_c = 1'b1;
            end
            PS_IRET_V86_LOOP: begin
                pm_addr_b      = {26'd0, iret_idx, 2'b00};
                pm_is_ss_off_c = 1'b1;
            end
            PS_IRET_CS_CHK, PS_IRET_SAME_FIN: begin
                pm_addr_b      = osz32_r ? 32'd12 : 32'd6;
                pm_is_ss_off_c = 1'b1;
            end
            PS_VEC_START: begin
                pm_addr_a = idtr_base_in;
                pm_addr_b = !pe ? {22'd0, v_vec, 2'b00} : {21'd0, v_vec, 3'b000};
            end
            PS_VEC_IDT_HI_REQ:   begin pm_addr_a = idtr_base_in;          pm_addr_b = {21'd0, v_vec, 3'b100}; end
            PS_TSW_START:        begin pm_addr_a = gdtr_base_in;          pm_addr_b = {16'd0, segs_in[ZSEG_TR].sel & 16'hFFF8}; end
            PS_TSW_SAVE_LOOP:    begin pm_addr_a = segs_in[ZSEG_TR].base; pm_addr_b = {25'd0, tsw_save_off7_c}; end
            PS_TSW_LOAD_LOOP:    begin pm_addr_a = cd_save_r.base;        pm_addr_b = {25'd0, tsw_load_off7_c}; end
            PS_TSW_OLD_HI_REQ:   begin pm_addr_a = tsw_old_dlin;          pm_addr_b = 32'd4; end
            PS_TSW_OLD_HI_W:     begin pm_addr_a = tsw_old_dlin;          pm_addr_b = 32'd5; end
            PS_TSW_NEW_BSY_REQ:  begin pm_addr_a = cdlin_save_r;          pm_addr_b = 32'd5; end
            PS_TSW_LINK_REQ:     begin pm_addr_a = cd_save_r.base;        pm_addr_b = 32'd0; end
            default: ;
        endcase
    end

    wire [31:0] pm_addr_sum     = pm_addr_a + pm_addr_b;
    wire [31:0] pm_sp_keep_hi_c = pm_ss_s32_c ? pm_addr_sum : {pm_addr_a[31:16], pm_addr_sum[15:0]};
    wire [31:0] pm_eff_off_c    = pm_is_ss_off_c ? (pm_ss_s32_c ? pm_addr_sum : {16'd0, pm_addr_sum[15:0]})
                                                 : pm_addr_sum;

    task automatic issue_pm_mem(
        input z486_auth_kind_t k,
        input logic             sup,
        input logic             lin,
        input logic [2:0]       seg,
        input logic [3:0]       b
    );
        begin
            pm_mem_req    <= 1'b1;
            pm_mem_kind   <= k;
            pm_mem_sup    <= sup;
            pm_mem_linear <= lin;
            pm_mem_seg    <= seg;
            pm_mem_off    <= pm_eff_off_c;
            pm_mem_bytes  <= b;
        end
    endtask

    task automatic set_wb_gpr(input logic [2:0] idx, input logic [31:0] val);
        begin
            wb_gpr_we  <= 1'b1;
            wb_gpr_idx <= idx;
            wb_gpr_val <= val;
        end
    endtask

    task automatic emit_wb_seg(input logic [2:0] idx, input logic [2:0] mode, input logic [15:0] sel);
        begin
            wb_seg_we     <= 1'b1;
            wb_seg_idx    <= idx;
            wb_seg_mode_r <= mode;
            wb_seg_sel_r  <= sel;
        end
    endtask

    // Helper tasks inside always_ff
    task automatic latch_fault(input logic [7:0] vec, input logic herr, input logic [15:0] err);
        begin
            if (!flt_pend) begin
                flt_pend <= 1'b1;
                flt_vec  <= vec;
                flt_herr <= herr;
                flt_err  <= err;
            end
            pm_mem_req <= 1'b0;
            pstate     <= PS_FAULT_HANDLE;
        end
    endtask

    task automatic call_read_desc(
        input logic [15:0] sel,
        input logic        ext,
        input logic [7:0]  lim_vec,
        input pstate_t     ret_st
    );
        begin
            sub_sel     <= sel;
            sub_ext     <= ext;
            sub_lim_vec <= lim_vec;
            sub_ret     <= ret_st;
            pstate      <= PS_SUB_DESC_START;
        end
    endtask

    task automatic call_mark_acc(
        input logic [31:0] dlin,
        input logic [7:0]  dacc,
        input logic [7:0]  or_mask,
        input pstate_t     ret_st
    );
        begin
            mark_dlin_r <= dlin;
            mark_acc_r  <= dacc;
            mark_mask_r <= or_mask;
            sub_ret     <= ret_st;
            pstate      <= PS_SUB_ACC_START;
        end
    endtask

    task automatic call_push_seq(
        input logic        use_tss_ss,
        input logic [31:0] start_sp,
        input logic [2:0]  wb,
        input logic        sup,
        input logic [2:0]  mode,
        input logic [5:0]  cnt,
        input pstate_t     ret_st
    );
        begin
            pseq_use_tss <= use_tss_ss;
            pseq_sp      <= start_sp;
            pseq_wbytes  <= wb;
            pseq_sup     <= sup;
            pseq_mode_r  <= mode;
            pseq_cnt     <= cnt;
            pseq_idx     <= 6'd0;
            sub_ret      <= ret_st;
            pstate       <= (cnt == 6'd0) ? ret_st : PS_SUB_PUSH_SEQ;
        end
    endtask

    task automatic call_load_tss_stack(
        input logic [1:0] ncpl,
        input logic       ext,
        input pstate_t    ret_st
    );
        begin
            tss_req_cpl <= ncpl;
            tss_req_ext <= ext;
            tss_ret     <= ret_st;
            pstate      <= PS_SUB_TSS_START;
        end
    endtask

    task automatic apply_outer_seg_cleanup(input logic [1:0] new_cpl);
        int ds_list [0:3];
        begin
            ds_list[0] = 0; ds_list[1] = 3; ds_list[2] = 4; ds_list[3] = 5;
            for (int k = 0; k < 4; k++) begin
                int si;
                z486_seg_t s;
                logic [3:0] stp;
                logic       conf_c;
                si     = ds_list[k];
                s      = segs_in[si];
                stp    = s.flags[15:12];
                conf_c = (stp[3:2] == 2'b11);
                if (((s.sel & 16'hFFFC) != 16'd0) && !conf_c && (s.flags[10:9] < new_cpl)) begin
                    wb_seg_null_mask[si] <= 1'b1;
                end
            end
        end
    endtask

    function automatic logic [2:0] target_seg_idx(input logic [5:0] dst_r, input logic [2:0] mar_sr);
        begin
            if (dst_r >= REG_ES && dst_r <= REG_LDTR) target_seg_idx = 3'(dst_r - REG_ES);
            else                                      target_seg_idx = mar_sr;
        end
    endfunction

    // -------------------------------------------------------------------------
    // Main Sequential Engine
    // -------------------------------------------------------------------------
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            pstate           <= PS_IDLE;
            sub_ret          <= PS_IDLE;
            tss_ret          <= PS_IDLE;
            done             <= 1'b0;
            res_out          <= 32'd0;
            suppress_wb_out  <= 1'b0;
            branched_out     <= 1'b0;
            halted_set_out   <= 1'b0;
            triple_fault_out <= 1'b0;
            tlb_flush_out    <= 1'b0;
            faulted_out      <= 1'b0;
            exc_fire_out     <= 1'b0;
            exc_fire_vec_out <= 8'd0;
            exc_fire_err_out <= 16'd0;
            wb_cpl_we        <= 1'b0;
            wb_cpl           <= 2'd0;
            wb_eip_we        <= 1'b0;
            wb_eip           <= 32'd0;
            wb_eflags_we     <= 1'b0;
            wb_eflags        <= 32'd2;
            wb_cr0_ts_set    <= 1'b0;
            wb_cr3_we        <= 1'b0;
            wb_cr3           <= 32'd0;
            wb_dr6_or_we     <= 1'b0;
            wb_dr7_clr_local <= 1'b0;
            wb_rollback_ptrs <= 1'b0;
            wb_gpr_we        <= 1'b0;
            wb_gpr_idx       <= 3'd0;
            wb_gpr_val       <= 32'd0;
            wb_seg_we        <= 1'b0;
            wb_seg_idx       <= 3'd0;
            wb_seg_mode_r    <= 3'd0;
            wb_seg_sel_r     <= 16'd0;
            wb_seg_null_mask <= 6'd0;
            wb_tmpa_we       <= 1'b0;
            wb_tmpa          <= 32'd0;
            wb_t4_we         <= 1'b0;
            wb_t4            <= 32'd0;
            wb_prot_we       <= 1'b0;
            wb_prot_alt      <= 1'b0;
            wb_prot_alt2     <= 1'b0;
            pm_mem_req       <= 1'b0;
            pm_mem_kind      <= AUTH_RD;
            pm_mem_sup       <= 1'b0;
            pm_mem_linear    <= 1'b0;
            pm_mem_seg       <= 3'd0;
            pm_mem_off       <= 32'd0;
            pm_mem_bytes     <= 4'd0;
            pm_wdata32_r     <= 32'd0;
            pseq_use_tss     <= 1'b0;
            pseq_mode_r      <= 3'd0;
            pseq_pefl_r      <= 32'd2;
            uop_op_r             <= 6'd0;
            uop_start_lim_viol_r <= 1'b0;
            sw_int_kind_r        <= 2'd0;
            flt_pend         <= 1'b0;
            flt_vec          <= 8'd0;
            first_flt_vec    <= 8'd0;
            flt_herr         <= 1'b0;
            flt_err          <= 16'd0;
            flt_depth        <= 2'd0;
            tsw_committed_r  <= 1'b0;
        end else begin
            // Default 1-cycle strobes
            done             <= 1'b0;
            branched_out     <= 1'b0;
            halted_set_out   <= 1'b0;
            triple_fault_out <= 1'b0;
            tlb_flush_out    <= 1'b0;
            exc_fire_out     <= 1'b0;
            wb_cpl_we        <= 1'b0;
            wb_eip_we        <= 1'b0;
            wb_eflags_we     <= 1'b0;
            wb_cr0_ts_set    <= 1'b0;
            wb_cr3_we        <= 1'b0;
            wb_dr6_or_we     <= 1'b0;
            wb_dr7_clr_local <= 1'b0;
            wb_rollback_ptrs <= 1'b0;
            wb_gpr_we        <= 1'b0;
            wb_seg_we        <= 1'b0;
            wb_seg_null_mask <= 6'd0;
            wb_tmpa_we       <= 1'b0;
            wb_t4_we         <= 1'b0;
            wb_prot_we       <= 1'b0;

            if (pm_mem_req && pm_mem_done) begin
                pm_mem_req <= 1'b0;
            end

            if (pm_mem_req && pm_mem_done && pm_mem_fault &&
                !(((pstate == PS_SUB_DESC_HI_W) && (sub_ret == PS_QRY_EVAL)) ||
                  (pstate == PS_TSW_OLD_HI_W) ||
                  (pstate == PS_TSW_OLD_CLR_W))) begin
                latch_fault(pm_mem_fvec, pm_mem_fherr, pm_mem_ferr);
            end else case (pstate)
                // =============================================================
                // IDLE — Accept Uop / Exception / Hardware Interrupt
                // =============================================================
                PS_IDLE: begin
                    flt_pend        <= 1'b0;
                    flt_depth       <= 2'd0;
                    tsw_committed_r <= 1'b0;
                    faulted_out     <= 1'b0;

                    if (start_exc) begin
                        faulted_out <= !exc_is_trap;
                        if (!exc_is_trap) begin
                            // Hardware-exact rollback of pointer shadow registers in z486.sv!
                            wb_eip_we        <= 1'b1;
                            wb_eip           <= macro_eip_in;
                            wb_rollback_ptrs <= 1'b1;
                        end
                        first_flt_vec <= exc_vec;
                        flt_depth     <= 2'd1;
                        v_vec         <= exc_vec;
                        v_kind        <= 2'd1;
                        v_herr        <= exc_has_err;
                        v_err         <= exc_err;
                        v_saved_eip   <= exc_is_trap ? eip_in : macro_eip_in;
                        pstate        <= PS_VEC_START;
                    end else if (start_irq) begin
                        v_vec       <= irq_vec;
                        v_kind      <= 2'd0;
                        v_herr      <= 1'b0;
                        v_err       <= 16'd0;
                        v_saved_eip <= eip_in;
                        pstate      <= PS_VEC_START;
                    end else if (start_uop) begin
                        uop_op_r        <= uop_op;
                        uop_sub_r       <= uop_sub;
                        uop_dst_r       <= uop_dst;
                        uop_bytes_r     <= uop_mem_bytes;
                        ua_r                 <= src_a;
                        ub_r                 <= src_b;
                        osz32_r              <= osz32_in;
                        uop_start_lim_viol_r <= ((osz32_in ? src_b : {16'd0, src_b[15:0]}) > pdesc_lim(parsed_in_c));
                        next_eip_r           <= insn_neip_c;
                        sw_int_kind_r   <= sw_int_kind;
                        suppress_wb_out <= 1'b1;
                        res_out         <= 32'd0;
                        pstate          <= PS_UOP_START;
                    end
                end

                // =============================================================
                // Registered Uop Dispatch (breaks ex_uop -> prot_pm critical cone!)
                // =============================================================
                PS_UOP_START: begin
                    if (uop_op_r == OP_EVENT_OP && uop_sub_r == EVT_SW_INT_PREP) begin
                        logic [31:0] ne;
                        ne = next_eip_r;
                        if (!segs_in[ZSEG_CS].flags[7] || (pe && vm)) ne = {16'd0, ne[15:0]};
                        v_vec       <= ua_r[7:0];
                        v_kind      <= sw_int_kind_r;
                        v_herr      <= 1'b0;
                        v_err       <= 16'd0;
                        v_saved_eip <= ne;
                        pstate      <= PS_VEC_START;
                    end else if (uop_op_r == OP_FLAGS_CTL && uop_sub_r == FCTL_IRET_COMMIT) begin
                        // Protected-mode IRET (RM/V86 handled directly in EX)
                        if (eflags_in[EFL_BIT_NT]) begin
                            issue_pm_mem(AUTH_RD, 1'b1, 1'b1, 3'd0, 4'd2);
                            pstate <= PS_IRET_NT_LINK_W;
                        end else begin
                            iret_idx <= 4'd0;
                            pstate   <= PS_IRET_STK_LOOP;
                        end
                    end else if (uop_op_r == OP_SYS_OP && uop_sub_r == SYS_IO_PERM_CHK) begin
                        logic [1:0] iopl;
                        iopl = eflags_in[13:12];
                        if (!pe || (!vm && (cpl_in <= iopl))) begin
                            done   <= 1'b1;
                            pstate <= PS_IDLE;
                        end else begin
                            z486_seg_t tr;
                            tr = segs_in[ZSEG_TR];
                            if (((tr.sel & 16'hFFFC) == 16'd0) || !tr.flags[15] || (shared_seg_lim < 32'h67)) begin
                                latch_fault(8'd13, 1'b1, 16'd0);
                            end else begin
                                io_port_r <= ua_r[15:0];
                                io_idx_r  <= 4'd0;
                                issue_pm_mem(AUTH_RD, 1'b1, 1'b1, 3'd0, 4'd2);
                                pstate    <= PS_IOPM_MAP_W;
                            end
                        end
                    end else if (uop_op_r == OP_PROT_QUERY) begin
                        if (uop_sub_r == QRY_ARPL) begin
                            suppress_wb_out <= 1'b0;
                            wb_eflags_we    <= 1'b1;
                            if (ua_r[1:0] < ub_r[1:0]) begin
                                wb_eflags <= eflags_in | (32'd1 << EFL_BIT_ZF);
                                res_out   <= {16'd0, ua_r[15:2], ub_r[1:0]};
                            end else begin
                                wb_eflags <= eflags_in & ~(32'd1 << EFL_BIT_ZF);
                                res_out   <= {16'd0, ua_r[15:0]};
                            end
                            done   <= 1'b1;
                            pstate <= PS_IDLE;
                        end else begin
                            if ((ua_r[15:2] == 14'd0) || !lk_ok) begin
                                wb_eflags_we <= 1'b1;
                                wb_eflags    <= eflags_in & ~(32'd1 << EFL_BIT_ZF);
                                done         <= 1'b1;
                                pstate       <= PS_IDLE;
                            end else begin
                                cur_dlin <= lk_dlin;
                                sub_ret  <= PS_QRY_EVAL;
                                issue_pm_mem(AUTH_RD, 1'b1, 1'b1, 3'd0, 4'd4);
                                pstate   <= PS_SUB_DESC_LO_W;
                            end
                        end
                    end else if (uop_op_r == OP_DESC_OP) begin
                        logic [15:0] sel;
                        sel           = ua_r[15:0];
                        wb_prot_we    <= 1'b1;
                        wb_prot_alt   <= 1'b0;
                        wb_prot_alt2  <= 1'b0;

                        case (uop_sub_r)
                            DESC_CHK_DATA: begin
                                if ((sel & 16'hFFFC) == 16'd0) begin
                                    wb_prot_alt <= 1'b1;
                                    done        <= 1'b1;
                                    pstate      <= PS_IDLE;
                                end else if (!lk_ok) begin
                                    latch_fault(8'd13, 1'b1, sel & 16'hFFFC);
                                end else begin
                                    wb_tmpa_we <= 1'b1; wb_tmpa <= lk_dlin;
                                    wb_t4_we <= 1'b1; wb_t4 <= 32'd0;
                                    done   <= 1'b1;
                                    pstate <= PS_IDLE;
                                end
                            end
                            DESC_CHK_SS: begin
                                if ((sel & 16'hFFFC) == 16'd0) latch_fault(8'd13, 1'b1, 16'd0);
                                else if (sel[1:0] != cpl_in || !lk_ok) latch_fault(8'd13, 1'b1, sel & 16'hFFFC);
                                else begin
                                    wb_tmpa_we <= 1'b1; wb_tmpa <= lk_dlin;
                                    wb_t4_we <= 1'b1; wb_t4 <= 32'd1;
                                    done   <= 1'b1;
                                    pstate <= PS_IDLE;
                                end
                            end
                            DESC_CHK_LDT: begin
                                if ((sel & 16'hFFFC) == 16'd0) begin
                                    wb_prot_alt <= 1'b1;
                                    done        <= 1'b1;
                                    pstate      <= PS_IDLE;
                                end else if (sel[2] || !lk_ok) begin
                                    latch_fault(8'd13, 1'b1, sel & 16'hFFFC);
                                end else begin
                                    wb_tmpa_we <= 1'b1; wb_tmpa <= lk_dlin;
                                    wb_t4_we <= 1'b1; wb_t4 <= 32'd2;
                                    done   <= 1'b1;
                                    pstate <= PS_IDLE;
                                end
                            end
                            DESC_CHK_LTR: begin
                                if (((sel & 16'hFFFC) == 16'd0) || sel[2] || !lk_ok) begin
                                    latch_fault(8'd13, 1'b1, sel & 16'hFFFC);
                                end else begin
                                    wb_tmpa_we <= 1'b1; wb_tmpa <= lk_dlin;
                                    wb_t4_we <= 1'b1; wb_t4 <= 32'd3;
                                    done   <= 1'b1;
                                    pstate <= PS_IDLE;
                                end
                            end
                            DESC_COMMIT_NULL: begin
                                emit_wb_seg(target_seg_idx(uop_dst_r, mar_sreg_in), WSM_NULL, sel);
                                done   <= 1'b1;
                                pstate <= PS_IDLE;
                            end
                            DESC_COMMIT_SEG: begin
                                pdesc_t      d;
                                logic [15:0] err;
                                d        = parsed_in_c;
                                cur_desc <= d;
                                err      = sel & 16'hFFFC;

                                if (t4_in[1:0] == 2'd0) begin // Data / ES / DS / FS / GS
                                    logic is_c, is_cf;
                                    is_c  = d.tp[3];
                                    is_cf = is_c && d.tp[2];
                                    if (!d.s || (is_c && !d.tp[1])) latch_fault(8'd13, 1'b1, err);
                                    else if (!is_cf && ((d.dpl < cpl_in) || (d.dpl < sel[1:0]))) latch_fault(8'd13, 1'b1, err);
                                    else if (!d.p) latch_fault(8'd11, 1'b1, err);
                                    else call_mark_acc(desc_lin_in, desc_hi_in[15:8], 8'h01, PS_CSEG_DONE);
                                end else if (t4_in[1:0] == 2'd1) begin // SS
                                    if (!d.s || d.tp[3] || !d.tp[1] || (d.dpl != cpl_in)) latch_fault(8'd13, 1'b1, err);
                                    else if (!d.p) latch_fault(8'd12, 1'b1, err);
                                    else call_mark_acc(desc_lin_in, desc_hi_in[15:8], 8'h01, PS_CSEG_DONE);
                                end else if (t4_in[1:0] == 2'd2) begin // LLDT
                                    if (d.s || (d.tp != 4'd2)) latch_fault(8'd13, 1'b1, err);
                                    else if (!d.p) latch_fault(8'd11, 1'b1, err);
                                    else begin
                                        emit_wb_seg(ZSEG_LDTR, WSM_CUR_DATA, sel);
                                        done   <= 1'b1;
                                        pstate <= PS_IDLE;
                                    end
                                end else begin // LTR
                                    if (d.s || (d.tp != 4'd1 && d.tp != 4'd9)) latch_fault(8'd13, 1'b1, err);
                                    else if (!d.p) latch_fault(8'd11, 1'b1, err);
                                    else call_mark_acc(desc_lin_in, desc_hi_in[15:8], 8'h02, PS_CSEG_DONE);
                                end
                            end
                            DESC_CHK_CS_JMP, DESC_CHK_CS_CALL, DESC_CHK_CS_RET: begin
                                if ((sel & 16'hFFFC) == 16'd0) latch_fault(8'd13, 1'b1, 16'd0);
                                else if (((uop_sub_r == DESC_CHK_CS_RET) && (sel[1:0] < cpl_in)) || !lk_ok)
                                    latch_fault(8'd13, 1'b1, sel & 16'hFFFC);
                                else begin
                                    wb_tmpa_we <= 1'b1; wb_tmpa <= lk_dlin;
                                    wb_t4_we <= 1'b1;
                                    wb_t4    <= (uop_sub_r == DESC_CHK_CS_JMP) ? 32'd0 :
                                                (uop_sub_r == DESC_CHK_CS_CALL) ? 32'd1 : 32'd2;
                                    done   <= 1'b1;
                                    pstate <= PS_IDLE;
                                end
                            end
                            DESC_COMMIT_CS: begin
                                pdesc_t      d;
                                logic [15:0] err;
                                logic [1:0]  rpl;
                                logic [31:0] teip;
                                d            = parsed_in_c;
                                cd_save_r    <= d;
                                cg_sel_r     <= sel;
                                cg_off_r     <= ub_r;
                                cdlin_save_r <= desc_lin_in;
                                chi_acc_r    <= desc_hi_in[15:8];
                                err          = sel & 16'hFFFC;
                                rpl          = sel[1:0];
                                teip         = osz32_r ? ub_r : {16'd0, ub_r[15:0]};

                                if (t4_in[1:0] == 2'd2) begin
                                    // RETF (same-privilege vs outer-privilege)
                                    if (!d.s || !d.tp[3]) latch_fault(8'd13, 1'b1, err);
                                    else if (d.tp[2] ? (d.dpl > rpl) : (d.dpl != rpl)) latch_fault(8'd13, 1'b1, err);
                                    else if (!d.p) latch_fault(8'd11, 1'b1, err);
                                    else if (rpl == cpl_in) begin
                                        if (uop_start_lim_viol_r) latch_fault(8'd13, 1'b1, 16'd0);
                                        else call_mark_acc(desc_lin_in, desc_hi_in[15:8], 8'h01, PS_CCS_RETF_SAME_DONE);
                                    end else begin
                                        // Outer-privilege RETF: advance inner ESP by imm_pop (T5[15:0]) and pop outer ESP & SS
                                        pseq_sp <= pm_sp_keep_hi_c;
                                        issue_pm_mem(AUTH_RD, 1'b0, 1'b0, ZSEG_SS, osz32_r ? 4'd4 : 4'd2);
                                        pstate  <= PS_CCS_RETF_OUT_ESP;
                                    end
                                end else if (d.s) begin
                                    // Direct code segment JMP FAR (0) or CALL FAR (1)
                                    if (!d.tp[3]) latch_fault(8'd13, 1'b1, err);
                                    else if (d.tp[2] ? (d.dpl > cpl_in) : ((rpl > cpl_in) || (d.dpl != cpl_in)))
                                        latch_fault(8'd13, 1'b1, err);
                                    else if (!d.p) latch_fault(8'd11, 1'b1, err);
                                    else if (uop_start_lim_viol_r) latch_fault(8'd13, 1'b1, 16'd0);
                                    else if (t4_in[1:0] == 2'd1) begin
                                        call_push_seq(1'b0, gpr_in[4], osz32_r ? 3'd4 : 3'd2,
                                                      1'b0, PSEQ_CALL_FAR, 6'd2, PS_CCS_DIR_PUSH_DONE);
                                    end else begin
                                        call_mark_acc(desc_lin_in, desc_hi_in[15:8], 8'h01, PS_CCS_DIR_FIN);
                                    end
                                end else if (d.tp == 4'd4 || d.tp == 4'd12) begin
                                    // 16-bit (4) or 32-bit (12) Call Gate
                                    logic [15:0] cgs;
                                    cgs      = desc_lo_in[31:16];
                                    cg_sel_r <= cgs;
                                    cg_32_r  <= (d.tp == 4'd12);
                                    cg_off_r <= (d.tp == 4'd12) ? {desc_hi_in[31:16], desc_lo_in[15:0]}
                                                                : {16'd0, desc_lo_in[15:0]};
                                    cg_pcnt_r <= desc_hi_in[4:0];
                                    if ((d.dpl < cpl_in) || (d.dpl < rpl)) latch_fault(8'd13, 1'b1, err);
                                    else if (!d.p) latch_fault(8'd11, 1'b1, err);
                                    else if ((cgs & 16'hFFFC) == 16'd0) latch_fault(8'd13, 1'b1, 16'd0);
                                    else call_read_desc(cgs, 1'b0, 8'd13, PS_CCS_CG_CS_CHK);
                                end else if (d.tp == 4'd1 || d.tp == 4'd9) begin
                                    // Available 286/386 TSS (uses cg_sel_r & cdlin_save_r already latched above!)
                                    if (sel[2] || (d.dpl < cpl_in) || (d.dpl < rpl)) latch_fault(8'd13, 1'b1, err);
                                    else begin
                                        tsw_reason   <= (t4_in[1:0] == 2'd1) ? 2'd1 : 2'd0;
                                        tsw_ext      <= 1'b0;
                                        tsw_push_err <= 1'b0;
                                        pstate       <= PS_TSW_START;
                                    end
                                end else if (d.tp == 4'd5) begin
                                    // Task Gate
                                    logic [15:0] tsel;
                                    tsel = desc_lo_in[31:16];
                                    cg_sel_r <= tsel;
                                    if ((d.dpl < cpl_in) || (d.dpl < rpl)) latch_fault(8'd13, 1'b1, err);
                                    else if (!d.p) latch_fault(8'd11, 1'b1, err);
                                    else if (((tsel & 16'hFFFC) == 16'd0) || tsel[2])
                                        latch_fault(8'd13, 1'b1, tsel & 16'hFFFC);
                                    else call_read_desc(tsel, 1'b0, 8'd13, PS_CCS_TG_TSS_CHK);
                                end else begin
                                    latch_fault(8'd13, 1'b1, err);
                                end
                            end
                            default: begin
                                done   <= 1'b1;
                                pstate <= PS_IDLE;
                            end
                        endcase
                    end else begin
                        done   <= 1'b1;
                        pstate <= PS_IDLE;
                    end
                end

                // =============================================================
                // Shared Micro-Subroutine: Read 64-bit Descriptor (`cur_dlo/hi`)
                // =============================================================
                PS_SUB_DESC_START: begin
                    if (!lk_ok) begin
                        if (sub_ret == PS_QRY_EVAL) begin
                            done   <= 1'b1;
                            pstate <= PS_IDLE;
                        end else begin
                            latch_fault(sub_lim_vec, 1'b1, (sub_sel & 16'hFFFC) | {15'd0, sub_ext});
                        end
                    end else begin
                        cur_dlin <= lk_dlin;
                        issue_pm_mem(AUTH_RD, 1'b1, 1'b1, 3'd0, 4'd4);
                        pstate   <= PS_SUB_DESC_LO_W;
                    end
                end

                PS_SUB_DESC_LO_W: begin
                    if (pm_mem_done) begin
                        cur_dlo <= pm_mem_rdata[31:0];
                        pstate  <= PS_SUB_DESC_HI_REQ;
                    end
                end

                PS_SUB_DESC_HI_REQ: begin
                    issue_pm_mem(AUTH_RD, 1'b1, 1'b1, 3'd0, 4'd4);
                    pstate <= PS_SUB_DESC_HI_W;
                end

                PS_SUB_DESC_HI_W: begin
                    if (pm_mem_done) begin
                        if (pm_mem_fault) begin
                            done   <= 1'b1;
                            pstate <= PS_IDLE;
                        end else begin
                            cur_dhi_mid_r <= pm_mem_rdata[23:8];
                            cur_desc      <= parse_desc(cur_dlo, pm_mem_rdata[31:0]);
                            pstate        <= sub_ret;
                        end
                    end
                end

                // =============================================================
                // Shared Micro-Subroutine: Mark Descriptor Accessed / Busy
                // =============================================================
                PS_SUB_ACC_START: begin
                    logic [7:0] nxt_b;
                    nxt_b = mark_acc_r | mark_mask_r;
                    if (nxt_b != mark_acc_r) begin
                        issue_pm_mem(AUTH_WR, 1'b1, 1'b1, 3'd0, 4'd1);
                        pm_wdata32_r <= {24'd0, nxt_b};
                        pstate       <= PS_SUB_ACC_W;
                    end else begin
                        pstate <= sub_ret;
                    end
                end

                PS_SUB_ACC_W: begin
                    if (pm_mem_done) begin
                        pstate <= sub_ret;
                    end
                end

                // =============================================================
                // Shared Micro-Subroutine: Frame Push Sequence (`pseq_buf[0..cnt-1]`)
                // =============================================================
                PS_SUB_PUSH_SEQ: begin
                    logic        exp_dn, lim_bad;
                    logic [31:0] lim;
                    logic [32:0] end_off, max_off;
                    logic [3:0]  stp;

                    lim = shared_seg_lim;
                    stp = cur_pseq_ss.flags[15:12];
                    exp_dn  = pe && !vm && cur_pseq_ss.flags[11] && (stp[3:2] == 2'b01);
                    end_off = {1'b0, pseq_off_c} + {30'd0, pseq_wbytes} - 33'd1;
                    max_off = pseq_s32_c ? 33'h0_FFFF_FFFF : 33'h0_0000_FFFF;
                    lim_bad = exp_dn ? ((pseq_off_c <= lim) || (end_off > max_off)) : (end_off > {1'b0, lim});

                    if (lim_bad) begin
                        latch_fault(8'd12, 1'b1, pseq_sup ? (cur_pseq_ss.sel & 16'hFFFC) : 16'd0);
                    end else begin
                        logic [31:0] wval;
                        case (pseq_mode_r)
                            PSEQ_CALL_FAR: wval = (pseq_idx == 6'd0) ? {16'd0, pm_sel_mux} : next_eip_r;
                            PSEQ_CG_MORE: begin
                                if (pseq_idx == 6'd0 || pseq_idx == (6'd2 + {1'b0, cg_pcnt_r})) wval = {16'd0, pm_sel_mux};
                                else if (pseq_idx == 6'd1)                                      wval = pm_gpr_mux;
                                else if (pseq_idx < (6'd2 + {1'b0, cg_pcnt_r}))                 wval = cg_rd_q;
                                else                                                            wval = next_eip_r;
                            end
                            PSEQ_TSW_ERR:  wval = {16'd0, v_err};
                            default: begin
                                case (pseq_fslot_c)
                                    4'd0, 4'd1, 4'd2, 4'd3, 4'd4, 4'd7: wval = {16'd0, pm_sel_mux};
                                    4'd5:    wval = pm_gpr_mux;
                                    4'd6:    wval = pseq_pefl_r;
                                    4'd8:    wval = v_saved_eip;
                                    default: wval = {16'd0, v_err};
                                endcase
                            end
                        endcase
                        pseq_sp      <= pseq_nsp_c;
                        issue_pm_mem(AUTH_WR, pseq_sup, 1'b1, 3'd0, {1'b0, pseq_wbytes});
                        pm_wdata32_r <= wval;
                        pstate       <= PS_SUB_PUSH_WAIT;
                    end
                end

                PS_SUB_PUSH_WAIT: begin
                    if (pm_mem_done) begin
                        if ((pseq_idx + 6'd1) >= pseq_cnt) begin
                            pstate <= sub_ret;
                        end else begin
                            pseq_idx <= pseq_idx + 6'd1;
                            pstate   <= PS_SUB_PUSH_SEQ;
                        end
                    end
                end

                // =============================================================
                // Shared Micro-Subroutine: Load Inner Stack from Current TSS
                // =============================================================
                PS_SUB_TSS_START: begin
                    z486_seg_t  tr;
                    logic [5:0]  end5;
                    logic [31:0] lim;
                    tr           = segs_in[ZSEG_TR];
                    end5         = {1'b0, tss_off5_c} + (tss_is32_c ? 6'd7 : 6'd3);
                    lim          = shared_seg_lim;
                    tss_is32_tmp <= tss_is32_c;
                    tss_off5_r   <= tss_off5_c;
                    if (((tr.sel & 16'hFFFC) == 16'd0) || ({26'd0, end5} > lim)) begin
                        latch_fault(8'd10, 1'b1, (tr.sel & 16'hFFFC) | {15'd0, tss_req_ext});
                    end else begin
                        issue_pm_mem(AUTH_RD, 1'b1, 1'b1, 3'd0, tss_is32_c ? 4'd4 : 4'd2);
                        pstate <= PS_SUB_TSS_SP_W;
                    end
                end

                PS_SUB_TSS_SP_W: begin
                    if (pm_mem_done) begin
                        tss_raw_sp <= tss_is32_tmp ? pm_mem_rdata[31:0] : {16'd0, pm_mem_rdata[15:0]};
                        pstate     <= PS_SUB_TSS_SS_REQ;
                    end
                end

                PS_SUB_TSS_SS_REQ: begin
                    issue_pm_mem(AUTH_RD, 1'b1, 1'b1, 3'd0, 4'd2);
                    pstate <= PS_SUB_TSS_SS_W;
                end

                PS_SUB_TSS_SS_W: begin
                    if (pm_mem_done) begin
                        logic [15:0] ssel;
                        logic [15:0] serr;
                        ssel       = pm_mem_rdata[15:0];
                        tss_raw_ss <= ssel;
                        serr       = (ssel & 16'hFFFC) | {15'd0, tss_req_ext};
                        if ((ssel & 16'hFFFC) == 16'd0) begin
                            latch_fault(8'd10, 1'b1, {15'd0, tss_req_ext});
                        end else if (ssel[1:0] != tss_req_cpl) begin
                            latch_fault(8'd10, 1'b1, serr);
                        end else begin
                            call_read_desc(ssel, tss_req_ext, 8'd10, PS_SUB_TSS_SS_CHK);
                        end
                    end
                end

                PS_SUB_TSS_SS_CHK: begin
                    logic [15:0] serr;
                    serr = (tss_raw_ss & 16'hFFFC) | {15'd0, tss_req_ext};
                    if (!cur_desc.s || cur_desc.tp[3] || !cur_desc.tp[1] || (cur_desc.dpl != tss_req_cpl)) begin
                        latch_fault(8'd10, 1'b1, serr);
                    end else if (!cur_desc.p) begin
                        latch_fault(8'd12, 1'b1, serr);
                    end else begin
                        tss_out_esp <= tss_raw_sp;
                        call_mark_acc(cur_dlin, cur_dhi_mid_r[7:0], 8'h01, PS_SUB_TSS_SS_DONE);
                    end
                end

                PS_SUB_TSS_SS_DONE: begin
                    pstate <= tss_ret;
                end

                // =============================================================
                // Fault Escalation Dispatcher (Intel 486 PRM Table 9-5)
                // =============================================================
                PS_FAULT_HANDLE: begin
                    logic [7:0]  fvec;
                    logic        fherr;
                    logic [15:0] ferr;
                    fvec      = flt_vec;
                    fherr     = flt_herr;
                    ferr      = flt_err;
                    flt_pend  <= 1'b0;

                    if (flt_depth == 2'd0) begin
                        faulted_out      <= 1'b1;
                        exc_fire_out     <= 1'b1;
                        exc_fire_vec_out <= fvec;
                        exc_fire_err_out <= ferr;
                        if (!tsw_committed_r) begin
                            // First fault during a uop: rollback explicit pointer shadows in z486.sv!
                            wb_eip_we        <= 1'b1;
                            wb_eip           <= macro_eip_in;
                            wb_rollback_ptrs <= 1'b1;
                        end
                        first_flt_vec <= fvec;
                        flt_depth     <= 2'd1;
                        v_vec         <= fvec;
                        v_kind        <= 2'd1;
                        v_herr        <= fherr;
                        v_err         <= ferr;
                        v_saved_eip   <= tsw_committed_r ? eip_in : macro_eip_in;
                        pstate        <= PS_VEC_START;
                    end else if (flt_depth == 2'd1) begin
                        logic p_c, p_pf, c_c, c_pf;
                        p_c  = is_contrib_vec(first_flt_vec);
                        p_pf = (first_flt_vec == 8'd14);
                        c_c  = is_contrib_vec(fvec);
                        c_pf = (fvec == 8'd14);
                        if ((p_c && c_c) || (p_pf && (c_c || c_pf))) begin
                            flt_depth   <= 2'd2;
                            v_vec       <= 8'd8;
                            v_kind      <= 2'd1;
                            v_herr      <= 1'b1;
                            v_err       <= 16'd0;
                            v_saved_eip <= tsw_committed_r ? eip_in : v_saved_eip;
                            pstate      <= PS_VEC_START;
                        end else begin
                            first_flt_vec <= fvec;
                            flt_depth     <= 2'd1;
                            v_vec         <= fvec;
                            v_kind        <= 2'd1;
                            v_herr        <= fherr;
                            v_err         <= ferr;
                            v_saved_eip   <= tsw_committed_r ? eip_in : v_saved_eip;
                            pstate        <= PS_VEC_START;
                        end
                    end else begin
                        // Fault while delivering #DF -> Triple Fault Shutdown!
                        halted_set_out   <= 1'b1;
                        triple_fault_out <= 1'b1;
                        branched_out     <= 1'b1;
                        done             <= 1'b1;
                        pstate           <= PS_IDLE;
                    end
                end

                // =============================================================
                // OP_PROT_QUERY: LAR / LSL / VERR / VERW
                // =============================================================
                PS_QRY_EVAL: begin
                    logic [1:0] rpl, eff_priv;
                    logic       is_c, is_cf, ok_f;
                    rpl      = ua_r[1:0];
                    eff_priv = (cpl_in > rpl) ? cpl_in : rpl;
                    is_c     = cur_desc.tp[3];
                    is_cf    = cur_desc.s && is_c && cur_desc.tp[2];

                    if (uop_sub_r == QRY_VERR || uop_sub_r == QRY_VERW) begin
                        ok_f = 1'b0;
                        if (cur_desc.s) begin
                            if (uop_sub_r == QRY_VERR) ok_f = (!is_c || cur_desc.tp[1]) && (is_cf || (cur_desc.dpl >= eff_priv));
                            else                       ok_f = (!is_c && cur_desc.tp[1] && (cur_desc.dpl >= eff_priv));
                        end
                        wb_eflags_we <= 1'b1;
                        wb_eflags    <= ok_f ? (eflags_in | (32'd1 << EFL_BIT_ZF))
                                             : (eflags_in & ~(32'd1 << EFL_BIT_ZF));
                        done   <= 1'b1;
                        pstate <= PS_IDLE;
                    end else if (uop_sub_r == QRY_LAR) begin
                        ok_f = (cur_desc.s || (cur_desc.tp >= 4'd1 && cur_desc.tp <= 4'd5) ||
                                cur_desc.tp == 4'd9 || cur_desc.tp == 4'd11 || cur_desc.tp == 4'd12) &&
                               (is_cf || (cur_desc.dpl >= eff_priv));
                        wb_eflags_we <= 1'b1;
                        if (!ok_f) begin
                            wb_eflags <= eflags_in & ~(32'd1 << EFL_BIT_ZF);
                        end else begin
                            wb_eflags       <= eflags_in | (32'd1 << EFL_BIT_ZF);
                            suppress_wb_out <= 1'b0;
                            res_out         <= osz32_r ? {8'd0, cur_dhi_mid_r, 8'd0} : {16'd0, cur_dhi_mid_r[7:0], 8'd0};
                        end
                        done   <= 1'b1;
                        pstate <= PS_IDLE;
                    end else begin // QRY_LSL
                        ok_f = (cur_desc.s || (cur_desc.tp >= 4'd1 && cur_desc.tp <= 4'd3) ||
                                cur_desc.tp == 4'd9 || cur_desc.tp == 4'd11) &&
                               (is_cf || (cur_desc.dpl >= eff_priv));
                        wb_eflags_we <= 1'b1;
                        if (!ok_f) begin
                            wb_eflags <= eflags_in & ~(32'd1 << EFL_BIT_ZF);
                        end else begin
                            wb_eflags       <= eflags_in | (32'd1 << EFL_BIT_ZF);
                            suppress_wb_out <= 1'b0;
                            res_out         <= osz32_r ? cur_desc_lim_c : {16'd0, cur_desc_lim_c[15:0]};
                        end
                        done   <= 1'b1;
                        pstate <= PS_IDLE;
                    end
                end

                // =============================================================
                // DESC_COMMIT_SEG Completion
                // =============================================================
                PS_CSEG_DONE: begin
                    if (t4_in[1:0] == 2'd1) begin
                        emit_wb_seg(ZSEG_SS, WSM_CUR_DATA, ua_r[15:0]);
                    end else if (t4_in[1:0] == 2'd3) begin
                        emit_wb_seg(ZSEG_TR, WSM_CUR_BSY, ua_r[15:0]);
                    end else begin
                        emit_wb_seg(target_seg_idx(uop_dst_r, mar_sreg_in), WSM_CUR_DATA, ua_r[15:0]);
                    end
                    done   <= 1'b1;
                    pstate <= PS_IDLE;
                end

                // =============================================================
                // SYS_IO_PERM_CHK (386 TSS I/O Permission Bitmap)
                // =============================================================
                PS_IOPM_MAP_W: begin
                    if (pm_mem_done) begin
                        io_map_base_r <= pm_mem_rdata[15:0];
                        pstate        <= PS_IOPM_LOOP;
                    end
                end

                PS_IOPM_LOOP: begin
                    if (io_idx_r >= uop_bytes_r) begin
                        done   <= 1'b1;
                        pstate <= PS_IDLE;
                    end else if ({14'd0, 18'(iopm_boff_c) + 18'd1} > shared_seg_lim) begin
                        latch_fault(8'd13, 1'b1, 16'd0);
                    end else begin
                        issue_pm_mem(AUTH_RD, 1'b1, 1'b1, 3'd0, 4'd1);
                        pstate <= PS_IOPM_BYTE_W;
                    end
                end

                PS_IOPM_BYTE_W: begin
                    if (pm_mem_done) begin
                        if (pm_mem_rdata[iopm_p17_c[2:0]]) begin
                            latch_fault(8'd13, 1'b1, 16'd0);
                        end else begin
                            io_idx_r <= io_idx_r + 4'd1;
                            pstate   <= PS_IOPM_LOOP;
                        end
                    end
                end

                // =============================================================
                // DESC_COMMIT_CS: RETF / JMP FAR / CALL FAR / Call Gate / Task Gate
                // =============================================================
                PS_CCS_RETF_SAME_DONE: begin
                    if (t5_in[15:0] != 16'd0) begin
                        set_wb_gpr(3'd4, pm_sp_keep_hi_c);
                    end
                    emit_wb_seg(ZSEG_CS, WSM_SAVE_CS, (ua_r[15:0] & 16'hFFFC) | {14'd0, cpl_in});
                    wb_eip_we    <= 1'b1;
                    wb_eip       <= osz32_r ? ub_r : {16'd0, ub_r[15:0]};
                    branched_out <= 1'b1;
                    done         <= 1'b1;
                    pstate       <= PS_IDLE;
                end

                // Shared Outer-Privilege Return Sequence (both RETF and PM IRET!)
                PS_CCS_RETF_OUT_ESP: begin
                    if (pm_mem_done) begin
                        out_esp_r <= pm_mem_rdata[31:0];
                        pstate    <= PS_CCS_RETF_OUT_SS_R;
                    end
                end

                PS_CCS_RETF_OUT_SS_R: begin
                    issue_pm_mem(AUTH_RD, 1'b0, 1'b0, ZSEG_SS, osz32_r ? 4'd4 : 4'd2);
                    pstate <= PS_CCS_RETF_OUT_SS_W;
                end

                PS_CCS_RETF_OUT_SS_W: begin
                    if (pm_mem_done) begin
                        logic [15:0] ssel;
                        ssel = pm_mem_rdata[15:0];
                        if ((ssel & 16'hFFFC) == 16'd0) latch_fault(8'd13, 1'b1, 16'd0);
                        else if (ssel[1:0] != cg_sel_r[1:0]) latch_fault(8'd13, 1'b1, ssel & 16'hFFFC);
                        else call_read_desc(ssel, 1'b0, 8'd13, PS_CCS_RETF_OUT_DESC);
                    end
                end

                PS_CCS_RETF_OUT_DESC: begin
                    if (!cur_desc.s || cur_desc.tp[3] || !cur_desc.tp[1] || (cur_desc.dpl != cg_sel_r[1:0])) begin
                        latch_fault(8'd13, 1'b1, sub_sel & 16'hFFFC);
                    end else if (!cur_desc.p) begin
                        latch_fault(8'd12, 1'b1, sub_sel & 16'hFFFC);
                    end else if (cd_lim_viol_osz_c) begin
                        latch_fault(8'd13, 1'b1, 16'd0);
                    end else begin
                        call_mark_acc(cdlin_save_r, chi_acc_r, 8'h01, PS_CCS_RETF_OUT_ACC1);
                    end
                end

                PS_CCS_RETF_OUT_ACC1: begin
                    call_mark_acc(cur_dlin, cur_dhi_mid_r[7:0], 8'h01, PS_CCS_RETF_OUT_FIN);
                end

                PS_CCS_RETF_OUT_FIN: begin
                    emit_wb_seg(ZSEG_SS, WSM_CUR_CS, sub_sel);
                    pstate <= PS_CCS_RETF_OUT_FIN2;
                end

                PS_CCS_RETF_OUT_FIN2: begin
                    logic [1:0] rpl;
                    logic       is_iret;
                    rpl     = cg_sel_r[1:0];
                    is_iret = (uop_sub_r == FCTL_IRET_COMMIT);
                    wb_cpl    <= rpl;
                    wb_cpl_we <= 1'b1;
                    emit_wb_seg(ZSEG_CS, WSM_SAVE_CS, cg_sel_r);
                    set_wb_gpr(3'd4, pm_sp_keep_hi_c);
                    wb_eip_we <= 1'b1;
                    wb_eip    <= osz32_r ? cg_off_r : {16'd0, cg_off_r[15:0]};
                    if (is_iret) begin
                        wb_eflags_we <= 1'b1;
                        wb_eflags    <= tsw_n_efl;
                    end
                    apply_outer_seg_cleanup(rpl);
                    branched_out <= 1'b1;
                    done         <= 1'b1;
                    pstate       <= PS_IDLE;
                end

                PS_CCS_DIR_PUSH_DONE: begin
                    set_wb_gpr(3'd4, pseq_sp);
                    call_mark_acc(desc_lin_in, desc_hi_in[15:8], 8'h01, PS_CCS_DIR_FIN);
                end

                PS_CCS_DIR_FIN: begin
                    emit_wb_seg(ZSEG_CS, WSM_SAVE_CS, (ua_r[15:0] & 16'hFFFC) | {14'd0, cpl_in});
                    wb_eip_we    <= 1'b1;
                    wb_eip       <= osz32_r ? ub_r : {16'd0, ub_r[15:0]};
                    branched_out <= 1'b1;
                    done         <= 1'b1;
                    pstate       <= PS_IDLE;
                end

                // --- Call Gate Target CS Validation ---
                PS_CCS_CG_CS_CHK: begin
                    logic [15:0] cerr;
                    logic        conf;
                    cerr         = cg_sel_r & 16'hFFFC;
                    conf         = cur_desc.tp[2];
                    cd_save_r    <= cur_desc;
                    cdlin_save_r <= cur_dlin;
                    chi_acc_r    <= cur_dhi_mid_r[7:0];

                    if (!cur_desc.s || !cur_desc.tp[3]) latch_fault(8'd13, 1'b1, cerr);
                    else if (t4_in[1:0] == 2'd0) begin
                        // JMP FAR through call gate: same privilege or conforming ONLY
                        if (conf ? (cur_desc.dpl > cpl_in) : (cur_desc.dpl != cpl_in)) latch_fault(8'd13, 1'b1, cerr);
                        else if (!cur_desc.p) latch_fault(8'd11, 1'b1, cerr);
                        else if (cur_lim_viol_32_c) latch_fault(8'd13, 1'b1, 16'd0);
                        else call_mark_acc(cur_dlin, cur_dhi_mid_r[7:0], 8'h01, PS_CCS_CG_SAME_FIN);
                    end else begin
                        // CALL FAR through call gate
                        if (cur_desc.dpl > cpl_in) latch_fault(8'd13, 1'b1, cerr);
                        else if (!cur_desc.p) latch_fault(8'd11, 1'b1, cerr);
                        else if (conf || (cur_desc.dpl == cpl_in)) begin
                            if (cur_lim_viol_32_c) latch_fault(8'd13, 1'b1, 16'd0);
                            else begin
                                call_push_seq(1'b0, gpr_in[4], cg_32_r ? 3'd4 : 3'd2,
                                              1'b0, PSEQ_CALL_FAR, 6'd2, PS_CCS_CG_SAME_PUSH);
                            end
                        end else begin
                            // More-privilege call gate: load inner stack from TSS!
                            cg_pidx_r <= 5'd0;
                            call_load_tss_stack(cur_desc.dpl, 1'b0, PS_CCS_CG_MORE_TSS);
                        end
                    end
                end

                PS_CCS_CG_SAME_PUSH: begin
                    set_wb_gpr(3'd4, pseq_sp);
                    call_mark_acc(cdlin_save_r, chi_acc_r, 8'h01, PS_CCS_CG_SAME_FIN);
                end

                PS_CCS_CG_SAME_FIN: begin
                    emit_wb_seg(ZSEG_CS, WSM_SAVE_CS, (cg_sel_r & 16'hFFFC) | {14'd0, cpl_in});
                    wb_eip_we    <= 1'b1;
                    wb_eip       <= cg_off_r;
                    branched_out <= 1'b1;
                    done         <= 1'b1;
                    pstate       <= PS_IDLE;
                end

                PS_CCS_CG_MORE_TSS: begin
                    pstate <= PS_CCS_CG_MORE_PRM;
                end

                PS_CCS_CG_MORE_PRM: begin
                    if (cg_pidx_r >= cg_pcnt_r) begin
                        if (cd_lim_viol_32_c) begin
                            latch_fault(8'd13, 1'b1, 16'd0);
                        end else begin
                            call_push_seq(1'b1, tss_out_esp, cg_32_r ? 3'd4 : 3'd2,
                                          (cd_save_r.dpl < 2'd3), PSEQ_CG_MORE, 6'd4 + {1'b0, cg_pcnt_r},
                                          PS_CCS_CG_MORE_PUSH);
                        end
                    end else begin
                        issue_pm_mem(AUTH_RD, 1'b0, 1'b0, ZSEG_SS, cg_32_r ? 4'd4 : 4'd2);
                        pstate <= PS_CCS_CG_MORE_PRM_W;
                    end
                end

                PS_CCS_CG_MORE_PRM_W: begin
                    if (pm_mem_done) begin
                        cg_pidx_r <= cg_pidx_r + 5'd1;
                        pstate    <= PS_CCS_CG_MORE_PRM;
                    end
                end

                PS_CCS_CG_MORE_PUSH: begin
                    call_mark_acc(cdlin_save_r, chi_acc_r, 8'h01, PS_CCS_CG_MORE_FIN);
                end

                PS_CCS_CG_MORE_FIN: begin
                    emit_wb_seg(ZSEG_SS, WSM_CUR_CS, (tss_raw_ss & 16'hFFFC) | {14'd0, tss_req_cpl});
                    pstate <= PS_CCS_CG_MORE_FIN2;
                end

                PS_CCS_CG_MORE_FIN2: begin
                    logic [1:0] ncpl;
                    ncpl      = cd_save_r.dpl;
                    wb_cpl_we <= 1'b1;
                    wb_cpl    <= ncpl;
                    set_wb_gpr(3'd4, pseq_sp);
                    emit_wb_seg(ZSEG_CS, WSM_SAVE_CS, (cg_sel_r & 16'hFFFC) | {14'd0, ncpl});
                    wb_eip_we    <= 1'b1;
                    wb_eip       <= cg_off_r;
                    branched_out <= 1'b1;
                    done         <= 1'b1;
                    pstate       <= PS_IDLE;
                end

                PS_CCS_TG_TSS_CHK: begin
                    if (cur_desc.s || (cur_desc.tp != 4'd1 && cur_desc.tp != 4'd9)) begin
                        latch_fault(8'd13, 1'b1, cg_sel_r & 16'hFFFC);
                    end else begin
                        cd_save_r    <= cur_desc;
                        cdlin_save_r <= cur_dlin;
                        chi_acc_r    <= cur_dhi_mid_r[7:0];
                        tsw_reason   <= (t4_in[1:0] == 2'd1) ? 2'd1 : 2'd0;
                        tsw_ext      <= 1'b0;
                        tsw_push_err <= 1'b0;
                        pstate       <= PS_TSW_START;
                    end
                end

                // =============================================================
                // Protected-Mode IRET (`FCTL_IRET_COMMIT`)
                // =============================================================
                PS_IRET_NT_LINK_W: begin
                    if (pm_mem_done) begin
                        logic [15:0] lsel;
                        lsel     = pm_mem_rdata[15:0];
                        cg_sel_r <= lsel;
                        if (((lsel & 16'hFFFC) == 16'd0) || lsel[2]) begin
                            latch_fault(8'd10, 1'b1, lsel & 16'hFFFC);
                        end else begin
                            call_read_desc(lsel, 1'b1, 8'd10, PS_IRET_NT_DESC_CHK);
                        end
                    end
                end

                PS_IRET_NT_DESC_CHK: begin
                    if (cur_desc.s || (cur_desc.tp != 4'd3 && cur_desc.tp != 4'd11)) begin
                        latch_fault(8'd10, 1'b1, cg_sel_r & 16'hFFFC);
                    end else begin
                        cd_save_r    <= cur_desc;
                        cdlin_save_r <= cur_dlin;
                        chi_acc_r    <= cur_dhi_mid_r[7:0];
                        tsw_reason   <= 2'd3; // TSW_IRET
                        tsw_ext      <= 1'b1;
                        tsw_push_err <= 1'b0;
                        pstate       <= PS_TSW_START;
                    end
                end

                PS_IRET_STK_LOOP: begin
                    issue_pm_mem(AUTH_RD, 1'b0, 1'b0, ZSEG_SS, osz32_r ? 4'd4 : 4'd2);
                    pstate <= PS_IRET_STK_WAIT;
                end

                PS_IRET_STK_WAIT: begin
                    if (pm_mem_done) begin
                        if (iret_idx == 4'd0) begin
                            cg_off_r <= pm_mem_rdata[31:0];
                        end else if (iret_idx == 4'd1) begin
                            cg_sel_r     <= pm_mem_rdata[15:0];
                            tsw_n_sel[1] <= pm_mem_rdata[15:0];
                        end else begin
                            tsw_n_efl <= pm_mem_rdata[31:0];
                        end
                        if (iret_idx == 4'd2) begin
                            if (osz32_r && (cpl_in == 2'd0) && pm_mem_rdata[EFL_BIT_VM]) begin
                                iret_idx <= 4'd3;
                                pstate   <= PS_IRET_V86_LOOP;
                            end else begin
                                if ((cg_sel_r & 16'hFFFC) == 16'd0) latch_fault(8'd13, 1'b1, 16'd0);
                                else if (cg_sel_r[1:0] < cpl_in)    latch_fault(8'd13, 1'b1, cg_sel_r & 16'hFFFC);
                                else call_read_desc(cg_sel_r, 1'b0, 8'd13, PS_IRET_CS_CHK);
                            end
                        end else begin
                            iret_idx <= iret_idx + 4'd1;
                            pstate   <= PS_IRET_STK_LOOP;
                        end
                    end
                end

                PS_IRET_V86_LOOP: begin
                    issue_pm_mem(AUTH_RD, 1'b0, 1'b0, ZSEG_SS, 4'd4);
                    pstate <= PS_IRET_V86_WAIT;
                end

                PS_IRET_V86_WAIT: begin
                    if (pm_mem_done) begin
                        case (iret_idx)
                            4'd3: out_esp_r    <= pm_mem_rdata[31:0];
                            4'd4: tsw_n_sel[2] <= pm_mem_rdata[15:0]; // SS
                            4'd5: tsw_n_sel[0] <= pm_mem_rdata[15:0]; // ES
                            4'd6: tsw_n_sel[3] <= pm_mem_rdata[15:0]; // DS
                            4'd7: tsw_n_sel[4] <= pm_mem_rdata[15:0]; // FS
                            default: tsw_n_sel[5] <= pm_mem_rdata[15:0]; // GS
                        endcase
                        if (iret_idx == 4'd8) begin
                            if (cg_off_r > 32'h0000_FFFF) begin
                                latch_fault(8'd13, 1'b1, 16'd0);
                            end else begin
                                tsw_dseg_k <= 3'd0;
                                pstate     <= PS_IRET_V86_COMMIT;
                            end
                        end else begin
                            iret_idx <= iret_idx + 4'd1;
                            pstate   <= PS_IRET_V86_LOOP;
                        end
                    end
                end

                PS_IRET_V86_COMMIT: begin
                    emit_wb_seg(tsw_dseg_k, WSM_V86, tsw_n_sel[tsw_dseg_k]);
                    if (tsw_dseg_k == 3'd5) begin
                        wb_eflags_we <= 1'b1;
                        wb_eflags    <= (tsw_n_efl & EFL_486_MASK) | EFL_FIXED | (32'd1 << EFL_BIT_VM);
                        wb_cpl_we    <= 1'b1;
                        wb_cpl       <= 2'd3;
                        set_wb_gpr(3'd4, out_esp_r);
                        wb_eip_we    <= 1'b1;
                        wb_eip       <= {16'd0, cg_off_r[15:0]};
                        branched_out <= 1'b1;
                        done         <= 1'b1;
                        pstate       <= PS_IDLE;
                    end else begin
                        tsw_dseg_k <= tsw_dseg_k + 3'd1;
                    end
                end

                PS_IRET_CS_CHK: begin
                    logic [15:0] csel, cerr;
                    logic [1:0]  rpl, cur_iopl;
                    logic        conf;
                    logic [31:0] teip, allow, wscope;

                    csel = cg_sel_r;
                    cerr = csel & 16'hFFFC;
                    rpl  = csel[1:0];
                    conf = cur_desc.tp[2];
                    teip = osz32_r ? cg_off_r : {16'd0, cg_off_r[15:0]};
                    cd_save_r    <= cur_desc;
                    cdlin_save_r <= cur_dlin;
                    chi_acc_r    <= cur_dhi_mid_r[7:0];

                    cur_iopl = eflags_in[13:12];
                    allow    = 32'h0000_4DD5; // CF|PF|AF|ZF|SF|TF|DF|OF|NT
                    if (osz32_r) allow = allow | 32'h0005_0000; // RF|AC
                    if (cpl_in == 2'd0) allow = allow | 32'h0000_3000; // IOPL
                    if (cpl_in <= cur_iopl) allow = allow | 32'h0000_0200; // IF
                    wscope = osz32_r ? (EFL_486_MASK & ~(32'd1 << EFL_BIT_VM)) : 32'h0000_7FFF;
                    tsw_n_efl <= (((eflags_in & ~(allow & wscope)) | (tsw_n_efl & (allow & wscope))) & EFL_486_MASK) | EFL_FIXED;

                    if (!cur_desc.s || !cur_desc.tp[3]) latch_fault(8'd13, 1'b1, cerr);
                    else if (conf ? (cur_desc.dpl > rpl) : (cur_desc.dpl != rpl)) latch_fault(8'd13, 1'b1, cerr);
                    else if (!cur_desc.p) latch_fault(8'd11, 1'b1, cerr);
                    else if (rpl == cpl_in) begin
                        if (cur_lim_viol_osz_c) latch_fault(8'd13, 1'b1, 16'd0);
                        else call_mark_acc(cur_dlin, cur_dhi_mid_r[7:0], 8'h01, PS_IRET_SAME_FIN);
                    end else begin
                        pseq_sp <= pm_sp_keep_hi_c;
                        issue_pm_mem(AUTH_RD, 1'b0, 1'b0, ZSEG_SS, osz32_r ? 4'd4 : 4'd2);
                        pstate  <= PS_CCS_RETF_OUT_ESP;
                    end
                end

                PS_IRET_SAME_FIN: begin
                    set_wb_gpr(3'd4, pm_sp_keep_hi_c);
                    emit_wb_seg(ZSEG_CS, WSM_SAVE_CS, cg_sel_r);
                    wb_eip_we    <= 1'b1;
                    wb_eip       <= osz32_r ? cg_off_r : {16'd0, cg_off_r[15:0]};
                    wb_eflags_we <= 1'b1;
                    wb_eflags    <= tsw_n_efl;
                    branched_out <= 1'b1;
                    done         <= 1'b1;
                    pstate       <= PS_IDLE;
                end

                // =============================================================
                // Interrupt & Exception Delivery (`deliver_vector`)
                // =============================================================
                PS_VEC_START: begin
                    logic is_soft;
                    logic vm_now;
                    is_soft   = (v_kind == 2'd2) || (v_kind == 2'd3);
                    vm_now    = pe && eflags_in[EFL_BIT_VM];
                    v_ext     <= !is_soft;
                    v_from_vm <= vm_now;

                    if (!pe) begin
                        // Real-Mode IVT
                        if ({6'd0, v_vec, 2'b11} > idtr_limit_in) begin
                            if (v_kind == 2'd1 && v_vec == 8'd8) begin
                                halted_set_out   <= 1'b1;
                                triple_fault_out <= 1'b1;
                                done             <= 1'b1;
                                pstate           <= PS_IDLE;
                            end else begin
                                latch_fault((v_vec == 8'd8) ? 8'd8 : 8'd13, 1'b0, 16'd0);
                            end
                        end else begin
                            issue_pm_mem(AUTH_RD, 1'b1, 1'b1, 3'd0, 4'd4);
                            pstate <= PS_VEC_RM_IVT_W;
                        end
                    end else begin
                        // Protected / V86 Mode IDT
                        logic [1:0]  iopl;
                        logic [15:0] idt_err;
                        iopl    = eflags_in[13:12];
                        idt_err = {5'd0, v_vec, 2'b10, !is_soft};
                        if (vm_now && (v_kind == 2'd2) && (iopl < 2'd3)) begin
                            latch_fault(8'd13, 1'b1, 16'd0);
                        end else if ({5'd0, v_vec, 3'b111} > idtr_limit_in) begin
                            latch_fault(8'd13, 1'b1, idt_err);
                        end else begin
                            issue_pm_mem(AUTH_RD, 1'b1, 1'b1, 3'd0, 4'd4);
                            pstate <= PS_VEC_IDT_LO_W;
                        end
                    end
                end

                PS_VEC_RM_IVT_W: begin
                    if (pm_mem_done) begin
                        cg_off_r    <= {16'd0, pm_mem_rdata[15:0]};
                        cg_sel_r    <= pm_mem_rdata[31:16];
                        pseq_pefl_r <= eflags_in;
                        call_push_seq(1'b0, gpr_in[4], 3'd2, 1'b0, PSEQ_IDT_SAME, 6'd3, PS_VEC_RM_FIN);
                    end
                end

                PS_VEC_RM_FIN: begin
                    set_wb_gpr(3'd4, pseq_sp);
                    wb_eflags_we <= 1'b1;
                    wb_eflags    <= eflags_in & ~((32'd1 << EFL_BIT_IF) | (32'd1 << EFL_BIT_TF) | (32'd1 << EFL_BIT_RF));
                    emit_wb_seg(ZSEG_CS, WSM_RM, cg_sel_r);
                    wb_eip_we    <= 1'b1;
                    wb_eip       <= cg_off_r;
                    branched_out <= 1'b1;
                    done         <= 1'b1;
                    pstate       <= PS_IDLE;
                end

                PS_VEC_IDT_LO_W: begin
                    if (pm_mem_done) begin
                        cur_dlo <= pm_mem_rdata[31:0];
                        pstate  <= PS_VEC_IDT_HI_REQ;
                    end
                end

                PS_VEC_IDT_HI_REQ: begin
                    issue_pm_mem(AUTH_RD, 1'b1, 1'b1, 3'd0, 4'd4);
                    pstate <= PS_VEC_IDT_HI_W;
                end

                PS_VEC_IDT_HI_W: begin
                    if (pm_mem_done) begin
                        pdesc_t      gd;
                        logic        is_soft;
                        logic [15:0] idt_err;
                        gd      = parse_desc(cur_dlo, pm_mem_rdata[31:0]);
                        is_soft = (v_kind == 2'd2) || (v_kind == 2'd3);
                        idt_err = {5'd0, v_vec, 2'b10, v_ext};

                        if (is_soft && (gd.dpl < cpl_eff)) begin
                            latch_fault(8'd13, 1'b1, {5'd0, v_vec, 3'b010}); // I=1, EXT=0
                        end else if (gd.s || !(gd.tp == 4'd5 || gd.tp == 4'd6 || gd.tp == 4'd7 ||
                                               gd.tp == 4'd14 || gd.tp == 4'd15)) begin
                            latch_fault(8'd13, 1'b1, idt_err);
                        end else if (!gd.p) begin
                            latch_fault(8'd11, 1'b1, idt_err);
                        end else if (gd.tp == 4'd5) begin
                            // IDT Task Gate
                            logic [15:0] tsel;
                            tsel     = cur_dlo[31:16];
                            cg_sel_r <= tsel;
                            if (((tsel & 16'hFFFC) == 16'd0) || tsel[2]) begin
                                latch_fault(8'd13, 1'b1, (tsel & 16'hFFFC) | {15'd0, v_ext});
                            end else begin
                                call_read_desc(tsel, v_ext, 8'd13, PS_VEC_IDT_TG_CHK);
                            end
                        end else begin
                            // Interrupt Gate (6 / 14) or Trap Gate (7 / 15)
                            logic [15:0] csel;
                            csel       = cur_dlo[31:16];
                            v_gate32   <= (gd.tp >= 4'd14);
                            v_int_gate <= (gd.tp == 4'd6) || (gd.tp == 4'd14);
                            cg_sel_r   <= csel;
                            cg_off_r   <= (gd.tp >= 4'd14) ? {pm_mem_rdata[31:16], cur_dlo[15:0]}
                                                           : {16'd0, cur_dlo[15:0]};
                            if ((csel & 16'hFFFC) == 16'd0) begin
                                latch_fault(8'd13, 1'b1, {15'd0, v_ext});
                            end else begin
                                call_read_desc(csel, v_ext, 8'd13, PS_VEC_IDT_CS_CHK);
                            end
                        end
                    end
                end

                PS_VEC_IDT_TG_CHK: begin
                    if (cur_desc.s || (cur_desc.tp != 4'd1 && cur_desc.tp != 4'd9)) begin
                        latch_fault(8'd13, 1'b1, (cg_sel_r & 16'hFFFC) | {15'd0, v_ext});
                    end else begin
                        cd_save_r    <= cur_desc;
                        cdlin_save_r <= cur_dlin;
                        chi_acc_r    <= cur_dhi_mid_r[7:0];
                        tsw_reason   <= 2'd2; // TSW_INT
                        tsw_ext      <= v_ext;
                        tsw_push_err <= v_herr;
                        pstate       <= PS_TSW_START;
                    end
                end

                PS_VEC_IDT_CS_CHK: begin
                    logic [15:0] cerr;
                    logic        conf;
                    logic [31:0] pefl;
                    cerr         = (cg_sel_r & 16'hFFFC) | {15'd0, v_ext};
                    conf         = cur_desc.tp[2];
                    cd_save_r    <= cur_desc;
                    cdlin_save_r <= cur_dlin;
                    chi_acc_r    <= cur_dhi_mid_r[7:0];

                    pefl = (eflags_in & EFL_486_MASK) | EFL_FIXED;
                    if (v_kind == 2'd1 && v_vec != 8'd1) pefl = pefl | (32'd1 << EFL_BIT_RF);

                    if (!cur_desc.s || !cur_desc.tp[3] || (cur_desc.dpl > cpl_eff)) begin
                        latch_fault(8'd13, 1'b1, cerr);
                    end else if (v_from_vm && (conf || (cur_desc.dpl != 2'd0))) begin
                        latch_fault(8'd13, 1'b1, cerr);
                    end else if (!cur_desc.p) begin
                        latch_fault(8'd11, 1'b1, cerr);
                    end else if (v_from_vm) begin
                        call_load_tss_stack(2'd0, v_ext, PS_VEC_IDT_TSS_DONE);
                    end else if (conf || (cur_desc.dpl == cpl_eff)) begin
                        if (cur_lim_viol_32_c) begin
                            latch_fault(8'd13, 1'b1, {15'd0, v_ext});
                        end else begin
                            pseq_pefl_r <= pefl;
                            call_push_seq(1'b0, gpr_in[4], v_gate32 ? 3'd4 : 3'd2,
                                          (cpl_eff < 2'd3), PSEQ_IDT_SAME, v_herr ? 6'd4 : 6'd3, PS_VEC_IDT_PUSH_DONE);
                        end
                    end else begin
                        call_load_tss_stack(cur_desc.dpl, v_ext, PS_VEC_IDT_TSS_DONE);
                    end
                end

                PS_VEC_IDT_TSS_DONE: begin
                    logic [31:0] pefl;
                    pefl = (eflags_in & EFL_486_MASK) | EFL_FIXED;
                    if (v_kind == 2'd1 && v_vec != 8'd1) pefl = pefl | (32'd1 << EFL_BIT_RF);
                    pseq_pefl_r <= pefl;

                    if (cd_lim_viol_32_c) begin
                        latch_fault(8'd13, 1'b1, {15'd0, v_ext});
                    end else if (v_from_vm) begin
                        call_push_seq(1'b1, tss_out_esp, v_gate32 ? 3'd4 : 3'd2,
                                      1'b1, PSEQ_IDT_VM, v_herr ? 6'd10 : 6'd9, PS_VEC_IDT_PUSH_DONE);
                    end else begin
                        call_push_seq(1'b1, tss_out_esp, v_gate32 ? 3'd4 : 3'd2,
                                      (cd_save_r.dpl < 2'd3), PSEQ_IDT_PRIV, v_herr ? 6'd6 : 6'd5, PS_VEC_IDT_PUSH_DONE);
                    end
                end

                PS_VEC_IDT_PUSH_DONE: begin
                    call_mark_acc(cdlin_save_r, chi_acc_r, 8'h01, PS_VEC_IDT_FIN);
                end

                PS_VEC_IDT_FIN, PS_VEC_IDT_FIN2: begin
                    logic        conf, need_ss_step;
                    logic [1:0]  ncpl;
                    logic [31:0] clr_m;
                    conf         = cd_save_r.tp[2];
                    need_ss_step = (pstate == PS_VEC_IDT_FIN) && (v_from_vm || !(conf || cd_save_r.dpl == cpl_eff));
                    ncpl         = v_from_vm ? 2'd0 : ((conf || cd_save_r.dpl == cpl_eff) ? cpl_eff : cd_save_r.dpl);
                    clr_m        = (32'd1 << EFL_BIT_TF) | (32'd1 << EFL_BIT_NT) | (32'd1 << EFL_BIT_RF) |
                                   (v_from_vm ? (32'd1 << EFL_BIT_VM) : 32'd0) |
                                   (v_int_gate ? (32'd1 << EFL_BIT_IF) : 32'd0);

                    if (need_ss_step) begin
                        if (v_from_vm) begin
                            wb_seg_null_mask <= (6'd1 << ZSEG_ES) | (6'd1 << ZSEG_DS) |
                                                (6'd1 << ZSEG_FS) | (6'd1 << ZSEG_GS);
                        end
                        emit_wb_seg(ZSEG_SS, WSM_CUR_CS, (tss_raw_ss & 16'hFFFC) | {14'd0, tss_req_cpl});
                        pstate <= PS_VEC_IDT_FIN2;
                    end else begin
                        if (pstate == PS_VEC_IDT_FIN2) begin
                            wb_cpl_we <= 1'b1;
                            wb_cpl    <= ncpl;
                        end
                        set_wb_gpr(3'd4, pseq_sp);
                        emit_wb_seg(ZSEG_CS, WSM_SAVE_CS, (cg_sel_r & 16'hFFFC) | {14'd0, ncpl});
                        wb_eip_we    <= 1'b1;
                        wb_eip       <= cg_off_r;
                        wb_eflags_we <= 1'b1;
                        wb_eflags    <= eflags_in & ~clr_m;
                        branched_out <= 1'b1;
                        done         <= 1'b1;
                        pstate       <= PS_IDLE;
                    end
                end

                // =============================================================
                // Hardware Task Switch (`perform_task_switch`: 286 & 386 TSS)
                // =============================================================
                PS_TSW_START: begin
                    logic        n32;
                    logic [15:0] terr;
                    n32          = cd_save_r.tp[3];
                    terr         = (cg_sel_r & 16'hFFFC) | {15'd0, tsw_ext};
                    tsw_new32    <= n32;
                    tsw_old_dlin <= pm_addr_sum;
                    tsw_step     <= 5'd0;

                    if (!cd_save_r.p) latch_fault(8'd11, 1'b1, terr);
                    else if (cd_lim_viol_tss_c) latch_fault(8'd10, 1'b1, terr);
                    else pstate <= PS_TSW_SAVE_LOOP;
                end

                // Save outgoing TSS (steps 0..15 for 386 TSS, 0..13 for 286 TSS)
                PS_TSW_SAVE_LOOP: begin
                    if (tsw_step >= (tsw_old32_w ? 5'd16 : 5'd14)) begin
                        tsw_step <= 5'd0;
                        pstate   <= PS_TSW_LOAD_LOOP;
                    end else begin
                        issue_pm_mem(AUTH_WR, 1'b1, 1'b1, 3'd0, tsw_save_wb_c);
                        pm_wdata32_r <= tsw_save_val_c;
                        pstate       <= PS_TSW_SAVE_WAIT;
                    end
                end

                PS_TSW_SAVE_WAIT: begin
                    if (pm_mem_done) begin
                        tsw_step <= tsw_step + 5'd1;
                        pstate   <= PS_TSW_SAVE_LOOP;
                    end
                end

                // Read incoming TSS (steps 0..18 for 386 TSS, 0..14 for 286 TSS)
                PS_TSW_LOAD_LOOP: begin
                    if (tsw_step >= (tsw_new32 ? 5'd19 : 5'd15)) begin
                        if ((tsw_reason == 2'd0 || tsw_reason == 2'd3) && ((segs_in[ZSEG_TR].sel & 16'hFFFC) != 16'd0)) begin
                            pstate <= PS_TSW_OLD_HI_REQ;
                        end else if (tsw_reason != 2'd3) begin
                            pstate <= PS_TSW_NEW_BSY_REQ;
                        end else begin
                            pstate <= PS_TSW_COMMIT_CORE;
                        end
                    end else begin
                        issue_pm_mem(AUTH_RD, 1'b1, 1'b1, 3'd0, tsw_load_rb_c);
                        pstate <= PS_TSW_LOAD_WAIT;
                    end
                end

                PS_TSW_LOAD_WAIT: begin
                    if (pm_mem_done) begin
                        // Incoming TSS GPRs stream directly into cg_params[32..39] M10K!
                        if (tsw_new32) begin
                            if (tsw_step == 5'd0)       out_esp_r    <= pm_mem_rdata[31:0];
                            else if (tsw_step == 5'd1)  cg_off_r     <= pm_mem_rdata[31:0];
                            else if (tsw_step == 5'd2)  tsw_n_efl    <= pm_mem_rdata[31:0];
                            else if (tsw_step < 5'd11)  ; // written via cg_params M10K
                            else if (tsw_step < 5'd17)  tsw_n_sel[tsw_step - 5'd11] <= pm_mem_rdata[15:0];
                            else if (tsw_step == 5'd17) tsw_n_ldt    <= pm_mem_rdata[15:0];
                            else                        tsw_n_trap_b <= pm_mem_rdata[0];
                        end else begin
                            if (tsw_step == 5'd0) begin
                                cg_off_r     <= {16'd0, pm_mem_rdata[15:0]};
                                tsw_n_trap_b <= 1'b0;
                                tsw_n_sel[4] <= 16'd0;
                                tsw_n_sel[5] <= 16'd0;
                            end else if (tsw_step == 5'd1) tsw_n_efl <= {16'd0, pm_mem_rdata[15:0]};
                            else if (tsw_step < 5'd10)     ; // written via cg_params M10K
                            else if (tsw_step < 5'd14)     tsw_n_sel[tsw_step - 5'd10] <= pm_mem_rdata[15:0];
                            else                           tsw_n_ldt <= pm_mem_rdata[15:0];
                        end
                        tsw_step <= tsw_step + 5'd1;
                        pstate   <= PS_TSW_LOAD_LOOP;
                    end
                end

                // Clear old TSS busy bit on JMP / IRET
                PS_TSW_OLD_HI_REQ: begin
                    issue_pm_mem(AUTH_RD, 1'b1, 1'b1, 3'd0, 4'd4);
                    pstate <= PS_TSW_OLD_HI_W;
                end

                PS_TSW_OLD_HI_W: begin
                    if (pm_mem_done) begin
                        if (!pm_mem_fault) begin
                            issue_pm_mem(AUTH_WR, 1'b1, 1'b1, 3'd0, 4'd1);
                            pm_wdata32_r <= {24'd0, pm_mem_rdata[15:8] & ~8'h02};
                            pstate       <= PS_TSW_OLD_CLR_W;
                        end else if (tsw_reason != 2'd3) begin
                            pstate <= PS_TSW_NEW_BSY_REQ;
                        end else begin
                            pstate <= PS_TSW_COMMIT_CORE;
                        end
                    end
                end

                PS_TSW_OLD_CLR_W: begin
                    if (pm_mem_done) begin
                        if (tsw_reason != 2'd3) pstate <= PS_TSW_NEW_BSY_REQ;
                        else                    pstate <= PS_TSW_COMMIT_CORE;
                    end
                end

                PS_TSW_NEW_BSY_REQ: begin
                    issue_pm_mem(AUTH_WR, 1'b1, 1'b1, 3'd0, 4'd1);
                    pm_wdata32_r <= {24'd0, chi_acc_r | 8'h02};
                    pstate       <= PS_TSW_NEW_BSY_W;
                end

                PS_TSW_NEW_BSY_W: begin
                    if (pm_mem_done) begin
                        if (tsw_reason == 2'd1 || tsw_reason == 2'd2) pstate <= PS_TSW_LINK_REQ;
                        else pstate <= PS_TSW_COMMIT_CORE;
                    end
                end

                PS_TSW_LINK_REQ: begin
                    issue_pm_mem(AUTH_WR, 1'b1, 1'b1, 3'd0, 4'd2);
                    pm_wdata32_r <= {16'd0, segs_in[ZSEG_TR].sel};
                    pstate       <= PS_TSW_LINK_W;
                end

                PS_TSW_LINK_W: begin
                    if (pm_mem_done) begin
                        pstate <= PS_TSW_COMMIT_CORE;
                    end
                end

                // Install TR, CR3, CR0.TS, DR7, EFLAGS, GPRs, then load new LDTR & segments!
                PS_TSW_COMMIT_CORE: begin
                    logic [31:0] cefl;
                    cefl    = (tsw_n_efl & EFL_486_MASK) | EFL_FIXED |
                              ((tsw_reason == 2'd1 || tsw_reason == 2'd2) ? (32'd1 << EFL_BIT_NT) : 32'd0);
                    tsw_committed_r <= 1'b1;
                    tsw_n_efl       <= cefl;

                    emit_wb_seg(ZSEG_TR, WSM_SAVE_BSY, cg_sel_r & 16'hFFFC);
                    if (tsw_new32) begin
                        wb_cr3_we     <= 1'b1;
                        wb_cr3        <= out_esp_r;
                        tlb_flush_out <= 1'b1;
                    end
                    wb_cr0_ts_set    <= 1'b1;
                    wb_dr7_clr_local <= 1'b1;
                    wb_eflags_we     <= 1'b1;
                    wb_eflags        <= cefl;
                    set_wb_gpr(3'd0, cg_rd_q);
                    tsw_dseg_k       <= 3'd1;
                    wb_eip_we        <= 1'b1;
                    wb_eip           <= cg_off_r;
                    pstate           <= PS_TSW_GPR_COMMIT;
                end

                PS_TSW_GPR_COMMIT: begin
                    set_wb_gpr(tsw_dseg_k, cg_rd_q);
                    if (tsw_dseg_k < 3'd7) begin
                        tsw_dseg_k <= tsw_dseg_k + 3'd1;
                    end else if ((tsw_n_ldt & 16'hFFFC) == 16'd0) begin
                        emit_wb_seg(ZSEG_LDTR, WSM_NULL, tsw_n_ldt);
                        pstate <= PS_TSW_SEG_START;
                    end else if (tsw_n_ldt[2]) begin
                        latch_fault(8'd10, 1'b1, tsw_n_ldt & 16'hFFFC);
                    end else begin
                        call_read_desc(tsw_n_ldt, 1'b1, 8'd10, PS_TSW_LDT_CHK);
                    end
                end

                PS_TSW_LDT_CHK: begin
                    if (cur_desc.s || (cur_desc.tp != 4'd2) || !cur_desc.p) begin
                        latch_fault(8'd10, 1'b1, tsw_n_ldt & 16'hFFFC);
                    end else begin
                        emit_wb_seg(ZSEG_LDTR, WSM_CUR_DATA, tsw_n_ldt);
                        pstate <= PS_TSW_SEG_START;
                    end
                end

                PS_TSW_SEG_START: begin
                    if (tsw_new32 && tsw_n_efl[EFL_BIT_VM]) begin
                        tsw_dseg_k <= 3'd0;
                        pstate     <= PS_TSW_V86_SEGS;
                    end else begin
                        logic [15:0] csel;
                        csel = tsw_n_sel[1];
                        if ((csel & 16'hFFFC) == 16'd0) latch_fault(8'd10, 1'b1, 16'd0);
                        else call_read_desc(csel, 1'b1, 8'd10, PS_TSW_CS_CHK);
                    end
                end

                PS_TSW_V86_SEGS: begin
                    emit_wb_seg(tsw_dseg_k, WSM_V86, tsw_n_sel[tsw_dseg_k]);
                    if (tsw_dseg_k == 3'd5) begin
                        wb_cpl_we <= 1'b1;
                        wb_cpl    <= 2'd3;
                        pstate    <= PS_TSW_FIN_CHK;
                    end else begin
                        tsw_dseg_k <= tsw_dseg_k + 3'd1;
                    end
                end

                PS_TSW_CS_CHK: begin
                    logic [1:0]  rpl;
                    logic        conf;
                    rpl  = sub_sel[1:0];
                    conf = cur_desc.tp[2];
                    if (!cur_desc.s || !cur_desc.tp[3] || (conf ? (cur_desc.dpl > rpl) : (cur_desc.dpl != rpl)) || !cur_desc.p) begin
                        latch_fault(8'd10, 1'b1, sub_sel & 16'hFFFC);
                    end else begin
                        wb_cpl_we <= 1'b1;
                        wb_cpl    <= rpl;
                        emit_wb_seg(ZSEG_CS, WSM_CUR_CS, sub_sel);
                        call_mark_acc(cur_dlin, cur_dhi_mid_r[7:0], 8'h01, PS_TSW_CS_ACC);
                    end
                end

                PS_TSW_CS_ACC: begin
                    logic [15:0] ssel;
                    ssel = tsw_n_sel[2];
                    if (((ssel & 16'hFFFC) == 16'd0) || (ssel[1:0] != cpl_eff)) begin
                        latch_fault(8'd10, 1'b1, ssel & 16'hFFFC);
                    end else begin
                        call_read_desc(ssel, 1'b1, 8'd10, PS_TSW_SS_CHK);
                    end
                end

                PS_TSW_SS_CHK: begin
                    if (!cur_desc.s || cur_desc.tp[3] || !cur_desc.tp[1] || (cur_desc.dpl != cpl_eff) || !cur_desc.p) begin
                        latch_fault(8'd10, 1'b1, sub_sel & 16'hFFFC);
                    end else begin
                        emit_wb_seg(ZSEG_SS, WSM_CUR_CS, sub_sel);
                        tsw_dseg_k <= 3'd0;
                        call_mark_acc(cur_dlin, cur_dhi_mid_r[7:0], 8'h01, PS_TSW_SS_ACC);
                    end
                end

                PS_TSW_SS_ACC: begin
                    pstate <= PS_TSW_DSEG_NEXT;
                end

                PS_TSW_DSEG_NEXT: begin
                    if (tsw_dseg_k >= 3'd4) begin
                        pstate <= PS_TSW_FIN_CHK;
                    end else begin
                        logic [2:0]  sidx;
                        logic [15:0] dsel;
                        case (tsw_dseg_k)
                            3'd0: begin sidx = ZSEG_ES; dsel = tsw_n_sel[0]; end
                            3'd1: begin sidx = ZSEG_DS; dsel = tsw_n_sel[3]; end
                            3'd2: begin sidx = ZSEG_FS; dsel = tsw_n_sel[4]; end
                            default: begin sidx = ZSEG_GS; dsel = tsw_n_sel[5]; end
                        endcase
                        if ((dsel & 16'hFFFC) == 16'd0) begin
                            emit_wb_seg(sidx, WSM_NULL, dsel);
                            tsw_dseg_k <= tsw_dseg_k + 3'd1;
                        end else begin
                            call_read_desc(dsel, 1'b1, 8'd10, PS_TSW_DSEG_CHK);
                        end
                    end
                end

                PS_TSW_DSEG_CHK: begin
                    logic [2:0]  sidx;
                    logic        dc, dcf;
                    case (tsw_dseg_k)
                        3'd0:    sidx = ZSEG_ES;
                        3'd1:    sidx = ZSEG_DS;
                        3'd2:    sidx = ZSEG_FS;
                        default: sidx = ZSEG_GS;
                    endcase
                    dc  = cur_desc.tp[3];
                    dcf = dc && cur_desc.tp[2];
                    if (!cur_desc.s || (dc && !cur_desc.tp[1]) ||
                        (!dcf && ((cur_desc.dpl < cpl_eff) || (cur_desc.dpl < sub_sel[1:0]))) ||
                        !cur_desc.p) begin
                        latch_fault(8'd10, 1'b1, sub_sel & 16'hFFFC);
                    end else begin
                        emit_wb_seg(sidx, WSM_CUR_CS, sub_sel);
                        call_mark_acc(cur_dlin, cur_dhi_mid_r[7:0], 8'h01, PS_TSW_DSEG_ACC);
                    end
                end

                PS_TSW_DSEG_ACC: begin
                    tsw_dseg_k <= tsw_dseg_k + 3'd1;
                    pstate     <= PS_TSW_DSEG_NEXT;
                end

                PS_TSW_FIN_CHK: begin
                    if (cg_off_r > shared_seg_lim) begin
                        latch_fault(8'd13, 1'b1, 16'd0);
                    end else if (tsw_push_err) begin
                        call_push_seq(1'b0, gpr_in[4], tsw_new32 ? 3'd4 : 3'd2,
                                      1'b1, PSEQ_TSW_ERR, 6'd1, PS_TSW_ERR_PUSH_DONE);
                    end else if (tsw_new32 && tsw_n_trap_b) begin
                        wb_dr6_or_we <= 1'b1;
                        tsw_n_trap_b <= 1'b0;
                        v_vec        <= 8'd1;
                        v_kind       <= 2'd1;
                        v_herr       <= 1'b0;
                        v_err        <= 16'd0;
                        v_saved_eip  <= cg_off_r;
                        pstate       <= PS_VEC_START;
                    end else begin
                        branched_out <= 1'b1;
                        done         <= 1'b1;
                        pstate       <= PS_IDLE;
                    end
                end

                PS_TSW_ERR_PUSH_DONE: begin
                    set_wb_gpr(3'd4, pseq_sp);
                    if (tsw_new32 && tsw_n_trap_b) begin
                        wb_dr6_or_we <= 1'b1;
                        tsw_n_trap_b <= 1'b0;
                        v_vec        <= 8'd1;
                        v_kind       <= 2'd1;
                        v_herr       <= 1'b0;
                        v_err        <= 16'd0;
                        v_saved_eip  <= cg_off_r;
                        pstate       <= PS_VEC_START;
                    end else begin
                        branched_out <= 1'b1;
                        done         <= 1'b1;
                        pstate       <= PS_IDLE;
                    end
                end

                default: pstate <= PS_IDLE;
            endcase
        end
    end

endmodule
