`include "z486_platform.svh"
`include "z486_types.svh"

module z486
#(
    parameter PROTECT_UMA_ROM = 0,
    parameter ENABLE_SHARED_MAILBOX = 0,
    parameter DCACHE_SET_BITS = 8,
    parameter DCACHE_LINE_WRAP = 0,
    parameter ICACHE_SET_BITS = 8,
    parameter ENABLE_X87 = 0,
    parameter ENABLE_DEVICE_MMIO = 0,
    parameter [31:0] DEVICE_MMIO_MASK = 32'hff00_0000,
    parameter [6:0] CLOCK_RATE_MHZ = 7'd85,
    parameter bit ENABLE_HW_DEBUG = 1'b0
)
(
    input              clk,
    input              reset_n,
    input              device_mmio_enable,
    input      [31:0]  device_mmio_base,

    // 32-bit bus interface (ready/valid handshake)
    output     [31:2]  addr,
    output      [3:0]  be,
    output      [7:0]  burstcount,
    output             line_read,
    input      [31:0]  din,
    input      [127:0] line_din,
    output     [31:0]  dout,
    output             valid,
    input              ready,
    output             write,
    output             io,
    input              resp_valid,
    input              line_resp_valid,

    // Interrupts
    input              intr,
    input              nmi,
    output             inta,
    output             x87_ferr,
    input              x87_ignne,

    // External snoop invalidation
    input      [31:0]  snoop_addr,
    input              snoop_valid,

    input              a20_enable,

    // Dev menu / speed controls
    input       [2:0]  cpu_speed_sel,
    input              fast_off_req,
    input              cache_off_req,
    input              x87_off_req,

    // Debug / single-step test control
    input              single_step,

    output     [15:0]  dbg_CS,
    output     [31:0]  dbg_EIP,
    output     [31:0]  dbg_CS_base,
    output             dbg_pe,
    output             dbg_vm,
    output     [31:0]  dbg_x87_state,

    // Hardware debugger tap
    input       [4:0]  hw_dbg_sel,
    output     [31:0]  hw_dbg_data,
    output             hw_dbg_issue_valid,
    output     [31:0]  hw_dbg_issue_eip,
    output     [15:0]  hw_dbg_issue_cs,
    output     [11:0]  hw_dbg_uip,
    output             hw_dbg_event_valid,
    output      [7:0]  hw_dbg_event_vector,
    output             hw_dbg_exc_valid,
    output      [7:0]  hw_dbg_exc_vector,
    output             hw_dbg_halted,
    output             hw_dbg_fetch_valid,
    output     [31:0]  hw_dbg_fetch_eip,

    output             triple_fault_reset
);

    // =========================================================================
    // Simulation Plusargs & Architectural State
    // =========================================================================
    logic cache_off_sim = 1'b0;
    logic x87_off_sim   = 1'b0;
    // synthesis translate_off
    initial begin
        if ($test$plusargs("cache_off"))     cache_off_sim = 1'b1;
        if ($test$plusargs("z486_x87_off"))  x87_off_sim   = 1'b1;
    end
    // synthesis translate_on

    logic x87_off_lat;
    logic x87_off_lat_set;
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            x87_off_lat     <= 1'b0;
            x87_off_lat_set <= 1'b0;
        end else if (!x87_off_lat_set) begin
            x87_off_lat     <= x87_off_req || x87_off_sim;
            x87_off_lat_set <= 1'b1;
        end
    end
    wire x87_off = (x87_off_lat_set ? x87_off_lat : x87_off_req) || x87_off_sim;

    reg [31:0] gpr [0:7];
    reg [31:0] EIP;
    reg [31:0] EFLAGS;
    reg        fres_v_r;
    reg [1:0]  fres_sz_r;
    reg [31:0] fres_r;
    reg [31:0] CR0, CR2, CR3;
    reg [31:0] DR03 [0:3];
    reg [31:0] DR6, DR7;
    reg        dr7_any_en_r;

    z486_seg_t segs [0:7];
    reg [31:0] gdtr_base, idtr_base;
    reg [15:0] gdtr_limit, idtr_limit;
    reg [1:0]  cpl;
    reg        halted;
    reg        dbg_first_done;
    reg [31:0] debug_ip;
    reg        triple_fault_r;

    assign triple_fault_reset = triple_fault_r;

    // Architectural GPR view `gm[0..7]` (direct alias to `gpr[0..7]` after removing delayed lw0/lw1 staging)
    logic [31:0] gm [0:7];
    always_comb begin
        for (int i = 0; i < 8; i++) begin
            gm[i] = gpr[i];
        end
    end
    // Direct 16-bit ECX zero/one/two checks off gm[1] (cuts 32b subtractor Add2 off OP_LOOP & jcc_ecx_zero!)
    wire ecx16_z_w = (gm[1][15:0]  == 16'd0);
    wire ecx16_1_w = (gm[1][15:0]  == 16'd1);
    wire ecx16_2_w = (gm[1][15:0]  == 16'd2);
    wire ecxhi_z_w = (gm[1][31:16] == 16'd0);

    // Lazy 1-cycle-late ZF/SF/PF materialized directly off pure FFs `fres_r` / `fres_sz_r` (2 LUT levels!)
    wire zf_lazy_w = (fres_sz_r == 2'd0) ? (fres_r[7:0]  == 8'd0)  :
                     (fres_sz_r == 2'd1) ? (fres_r[15:0] == 16'd0) :
                                           (fres_r       == 32'd0);
    wire sf_lazy_w = (fres_sz_r == 2'd0) ? fres_r[7]  :
                     (fres_sz_r == 2'd1) ? fres_r[15] : fres_r[31];
    wire pf_lazy_w = ~(^fres_r[7:0]);
    wire [31:0] eflags_arch = fres_v_r
                            ? ((EFLAGS & ~32'h0000_00C4) |
                               (zf_lazy_w ? 32'h0000_0040 : 32'd0) |
                               (sf_lazy_w ? 32'h0000_0080 : 32'd0) |
                               (pf_lazy_w ? 32'h0000_0004 : 32'd0))
                            : EFLAGS;

    // Public named aliases for testbenches / cosim / hw_dbg
    wire [31:0] EAX = gm[0];
    wire [31:0] ECX = gm[1];
    wire [31:0] EDX = gm[2];
    wire [31:0] EBX = gm[3];
    wire [31:0] ESP = gm[4];
    wire [31:0] EBP = gm[5];
    wire [31:0] ESI = gm[6];
    wire [31:0] EDI = gm[7];

    wire [15:0] ES   = segs[ZSEG_ES].sel;
    wire [15:0] CS   = segs[ZSEG_CS].sel;
    wire [15:0] SS   = segs[ZSEG_SS].sel;
    wire [15:0] DS   = segs[ZSEG_DS].sel;
    wire [15:0] FS   = segs[ZSEG_FS].sel;
    wire [15:0] GS   = segs[ZSEG_GS].sel;
    wire [15:0] TR   = segs[ZSEG_TR].sel;
    wire [15:0] LDTR = segs[ZSEG_LDTR].sel;

    wire pe = CR0[0];
    wire vm = pe && EFLAGS[EFL_BIT_VM];

    assign dbg_CS      = CS;
    assign dbg_EIP     = EIP;
    assign dbg_CS_base = segs[ZSEG_CS].base;
    assign dbg_pe      = pe;
    assign dbg_vm      = vm;

    wire [31:0] cs_limit = z486_seg_byte_limit(segs[ZSEG_CS]);
    wire [31:0] eflags_fwd = eflags_arch;

    // Microarchitectural scratch & explicit rollback shadow registers
    reg [31:0] t [0:5];
    reg [31:0] tmpa;
    reg [15:0] tmp_sel;
    reg [31:0] desc_lo, desc_hi, desc_lin_addr;
    reg        prot_alt, prot_alt2;
    reg        inhibit_irq, inhibit_tf;
    reg        nmi_prev, nmi_latched, nmi_blocked;
    wire       nmi_pend_now = nmi_latched || (nmi && !nmi_prev);

    reg [31:0] macro_eip;
    reg [31:0] esp0, esi0, edi0, ecx0;
    reg        rep_active;
    reg        trap_armed;
    reg        branched_this_insn;

    // Pipeline & Sequencer state
    typedef enum logic [3:0] {
        EX_IDLE       = 4'd0,
        EX_MSROM_LAT  = 4'd1,
        EX_RUN        = 4'd2,
        EX_RMW_PROBE  = 4'd3,
        EX_AUTH_RD    = 4'd4,
        EX_EXEC_CORE  = 4'd5,
        EX_AAM_DIV    = 4'd6,
        EX_PRI_WR     = 4'd7,
        EX_SEC_WR     = 4'd8,
        EX_SEC_WAIT   = 4'd9,
        EX_SIDE_WAIT  = 4'd10,
        EX_X87_WAIT   = 4'd11,
        EX_PM_WAIT    = 4'd12,
        EX_INTA_WAIT  = 4'd13,
        EX_WBINVD_DRN = 4'd14,
        EX_MSROM_ADDR = 4'd15
    } ex_state_t;

    (* maxfan = 32 *) ex_state_t ex_state;
    // Shared predecoded micro-op bundle passed identically across AG (`cand_dec`), Stage M (`m_r.dec`), and Stage E (`ex_dec_r`)
    typedef struct packed {
        logic [1:0]  sz, wb_sz, sa_sz;
        logic        sa_gpr, sa_mem, sa_meip, sa_hi8;
        logic [2:0]  sa_sidx, sa_sel, sa_sub;
        logic        sb_hi8;
        logic [2:0]  sb_idx, sb_sub;
        logic [1:0]  sb_sel;
        logic [3:0]  bytes;
        logic        is_x87_prep_st;
        logic        x87_is_cmd_reg, x87_is_pop, x87_is_fnstsw, x87_is_m32;
        logic        x87_is_st32, x87_nonwaiting, x87_updates_ptrs;
        logic [7:0]  wb_non_ptr_mask, ld32_fwd_mask;
        logic        ld32_fwd_en;
        logic [2:0]  dst_idx;
        logic        is_lea, is_latch_wb, is_fast_shift, is_eu2_op, is_pm_op, is_multi_ex;
        logic        has_sec_wr, is_br_op, seg_or_sys_op, jcc_dec_ecx_base, sec_is_st_edi_op;
        logic        fsh_use_cl, fsh_right, fsh_rot, fsh_shxd, fsh_sar, fsh_rc1;
        logic [4:0]  fsh_imm_cnt;
        logic [2:0]  fsh_hi_sel, fsh_lo_sel;
        logic [5:0]  eff_op;
        logic        alu_is_sub, alu_use_cf, is_cmpxchg;
        logic        seg_lin;
        logic [2:0]  eff_seg;
        logic        is_load_mem, is_store_mem, is_pure_load, dst_hi8;
        logic [2:0]  load_fmt;
        logic        adv_esi, adv_edi, modifies_esp;
        logic [31:0] rel_tgt;
        logic        rel_fault, rel_pred_eq;
    } z486_uop_dec_t;

    function automatic z486_uop_dec_t z486_uop_dec_rst_fn();
        z486_uop_dec_t d;
        begin
            d        = '0;
            d.sz     = 2'd2;
            d.wb_sz  = 2'd2;
            d.sa_sz  = 2'd2;
            d.sa_sel = 3'd2;
            d.sb_sel = 2'd1;
            d.bytes  = 4'd4;
            d.eff_op = OP_NOP;
            z486_uop_dec_rst_fn = d;
        end
    endfunction

    function automatic logic [23:0] calc_pwh0_fn(
        input z486_uop_t  u,
        input logic       dst_gpr,
        input logic [2:0] dst_idx,
        input logic       dst_hi8,
        input logic [1:0] wb_sz
    );
        logic [23:0] pwh0;
        logic [2:0]  lane_m;
        begin
            pwh0 = 24'd0;
            if ((u.dst != REG_NONE) && (u.mem_op != MEM_RMW) && dst_gpr) begin
                lane_m = dst_hi8 ? 3'b010 : ((wb_sz == 2'd0) ? 3'b001 : ((wb_sz == 2'd1) ? 3'b011 : 3'b111));
                for (int j = 0; j < 8; j++) begin
                    if (dst_idx == j[2:0]) pwh0[3*j +: 3] = lane_m;
                end
            end
            calc_pwh0_fn = pwh0;
        end
    endfunction

    z486_mar_t      ex_mar;
    z486_ea_ctl_t   ex_ea_ctl;
    z486_uop_t      ex_uop;
    z486_uop_dec_t  ex_dec_r;
    (* maxfan = 16 *) reg [2:0] ex_sa_idx_r;
    reg [31:0]  ex_next_eip_raw_r;
    reg [26:0]  ex_cs_meip_blk_r;
    reg         cs_limit_max_r, cs_limit_ge64k_r;
    reg [3:0]   ex_vipt_bytes_r;
    reg [23:0]  ex_dst_pwh0_r;
    reg         ex_in_msrom;
    reg         ex_first_uop;
    reg [10:0]  cur_uip, call_uip;
    reg         ex_pred_taken;
    reg [1:0]   ex_pred_ctr;
    reg [11:0]  ex_pred_pht_idx;
    reg [31:0]  ex_pred_tgt;
    reg [1:0]   ex_rsb_sp;
    reg [2:0]   ex_rsb_cnt;
    reg         ex_vipt_launched;
    reg         ex_vipt_match_r;
    (* maxfan = 32 *) reg use_ms_cand_r;
    reg [31:0]  ex_mem_off_r;
    reg [31:0]  ex_mem_lin_r;
    (* maxfan = 16 *) reg [2:0] ex_vipt_seg_r;
    reg [13:0]  ex_vipt_ssel_hi_r;
    reg [15:0]  ex_vipt_sflags_r;
    reg [19:0]  ex_vipt_slim_raw_r;
    (* preserve *) reg signed [5:0] ex_sp_delta_r;

    // Zero-cost combinational aliases preserving EX datapath & waveform signal names
    wire [1:0]  ex_sz_r = ex_dec_r.sz, ex_wb_sz_r = ex_dec_r.wb_sz, ex_sa_sz_r = ex_dec_r.sa_sz, ex_sb_sel_r = ex_dec_r.sb_sel;
    wire        ex_sa_gpr_r = ex_dec_r.sa_gpr, ex_sa_hi8_r = ex_dec_r.sa_hi8, ex_sa_mem_r = ex_dec_r.sa_mem, ex_sa_meip_r = ex_dec_r.sa_meip;
    wire [2:0]  ex_sa_sidx_r = ex_dec_r.sa_sidx, ex_sa_sel_r = ex_dec_r.sa_sel, ex_sa_sub_r = ex_dec_r.sa_sub;
    wire        ex_sb_hi8_r = ex_dec_r.sb_hi8;
    wire [2:0]  ex_sb_idx_r = ex_dec_r.sb_idx, ex_sb_sub_r = ex_dec_r.sb_sub, ex_eff_seg_r = ex_dec_r.eff_seg, ex_load_fmt_r = ex_dec_r.load_fmt;
    wire [3:0]  ex_bytes_r = ex_dec_r.bytes;
    wire        ex_is_x87_prep_st_r = ex_dec_r.is_x87_prep_st, ex_x87_is_cmd_reg_r = ex_dec_r.x87_is_cmd_reg;
    wire        ex_x87_is_pop_r = ex_dec_r.x87_is_pop, ex_x87_is_fnstsw_r = ex_dec_r.x87_is_fnstsw, ex_x87_is_m32_r = ex_dec_r.x87_is_m32;
    wire        ex_x87_is_st32_r = ex_dec_r.x87_is_st32;
    wire [7:0]  ex_wb_non_ptr_mask_r = ex_dec_r.wb_non_ptr_mask, ex_ld32_fwd_mask_r = ex_dec_r.ld32_fwd_mask;
    wire        ex_ld32_fwd_en_r     = ex_dec_r.ld32_fwd_en;
    wire [2:0]  ex_dst_idx_r         = ex_dec_r.dst_idx;
    wire        ex_is_latch_wb_r = ex_dec_r.is_latch_wb, ex_is_fast_shift_r = ex_dec_r.is_fast_shift;
    wire        ex_is_eu2_op_r = ex_dec_r.is_eu2_op, ex_is_pm_op_r = ex_dec_r.is_pm_op, ex_is_multi_ex_r = ex_dec_r.is_multi_ex;
    wire        ex_has_sec_wr_r = ex_dec_r.has_sec_wr, ex_is_br_op_r = ex_dec_r.is_br_op, ex_seg_or_sys_op_r = ex_dec_r.seg_or_sys_op;
    wire        ex_fsh_use_cl_r = ex_dec_r.fsh_use_cl, ex_fsh_right_r = ex_dec_r.fsh_right, ex_fsh_rot_r = ex_dec_r.fsh_rot;
    wire        ex_fsh_shxd_r = ex_dec_r.fsh_shxd, ex_fsh_sar_r = ex_dec_r.fsh_sar, ex_fsh_rc1_r = ex_dec_r.fsh_rc1;
    wire [4:0]  ex_fsh_imm_cnt_r = ex_dec_r.fsh_imm_cnt;
    wire [2:0]  ex_fsh_hi_sel_r = ex_dec_r.fsh_hi_sel, ex_fsh_lo_sel_r = ex_dec_r.fsh_lo_sel;
    wire [5:0]  ex_eff_op_r = ex_dec_r.eff_op;
    wire        ex_alu_is_sub_r = ex_dec_r.alu_is_sub, ex_alu_use_cf_r = ex_dec_r.alu_use_cf, ex_is_cmpxchg_r = ex_dec_r.is_cmpxchg;
    wire        ex_is_load_mem_r = ex_dec_r.is_load_mem, ex_is_store_mem_r = ex_dec_r.is_store_mem, ex_is_pure_load_r = ex_dec_r.is_pure_load, ex_is_lea_r = ex_dec_r.is_lea;
    wire        ex_dst_hi8_r = ex_dec_r.dst_hi8, ex_seg_lin_r = ex_dec_r.seg_lin;
    wire        ex_adv_esi_r = ex_dec_r.adv_esi, ex_adv_edi_r = ex_dec_r.adv_edi;
    wire [31:0] ex_rel_tgt_r = ex_dec_r.rel_tgt;
    wire        ex_rel_fault_r = ex_dec_r.rel_fault, ex_rel_pred_eq_r = ex_dec_r.rel_pred_eq;

    reg [31:0]  mem_val_r;
    reg [31:0]  pri_res_r;
    reg         ex_sec_from_mem_r;
    reg         pri_sup_wb_r;
    reg         pri_br_res_r, pri_br_taken_r, pri_br_tgt_eq_r;
    reg [31:0]  pri_br_tgt_r;
    reg         pri_fault_r, pri_fherr_r;
    reg [7:0]   pri_fvec_r;
    reg         bp_chk_done_r, bp_chk_lin_v_r;
    reg [3:0]   bp_chk_hit_r;
    reg [31:0]  bp_chk_lin_r;

    // Dedicated Stage M (`AG -> M -> E -> W`) pipeline registers & pre-translated E registers
    typedef struct packed {
        z486_mar_t         mar;
        z486_uop_t         uop;
        z486_uop_dec_t     dec;
        logic [31:0]       macro_eip;
        logic              inhibit_irq;
        logic              pred_taken;
        logic [1:0]        pred_ctr;
        logic [11:0]       pred_pht_idx;
        logic [31:0]       pred_tgt;
        logic [1:0]        rsb_sp;
        logic [2:0]        rsb_cnt;
        logic [2:0]        sa_idx, dst_idx;
        logic              dst_gpr;
        logic [3:0]        vipt_bytes;
        logic [7:0]        ea_fwd_mask;
        logic              ea_fwd_en;
        logic signed [5:0] sp_delta, e_sp_delta;
        logic [13:0]       vipt_ssel_hi;
        logic [15:0]       vipt_sflags;
        logic [19:0]       vipt_slim_raw;
        logic [31:0]       mem_off, mem_lin;
        logic [31:0]       next_eip_raw;
        logic [26:0]       cs_meip_blk;
    } z486_m_pipe_t;

    (* maxfan = 32 *) reg m_valid_r;
    (* maxfan = 32 *) reg m_first_cyc_r;
    reg           m_vipt_match_r;
    z486_m_pipe_t m_r;
    reg           m_lat_valid_r, m_lat_ld_ok_r, m_lat_split_lo_hit_r;
    reg           m_lat_st_tlb_ok_r, m_lat_st_vga_ok_r, m_lat_rd_tlb_ok_r, m_lat_probe_w_ok_r, m_lat_is_vga_r;
    reg           m_lat_seg_fault_r, m_lat_seg_herr_r;
    reg [7:0]     m_lat_seg_vec_r;
    reg [15:0]    m_lat_seg_err_r;
    reg [31:0]    m_lat_phys_r, m_lat_rdata_r;

    reg           e_from_m_r, e_leg_probed_r, e_ld_ok_r, e_split_hi_r;
    reg           e_st_tlb_ok_r, e_st_vga_ok_r, e_rd_tlb_ok_r, e_probe_w_ok_r, e_is_vga_r;
    reg           e_seg_fault_r, e_seg_herr_r;
    reg [7:0]     e_seg_vec_r;
    reg [15:0]    e_seg_err_r;
    reg [31:0]    e_phys_r;
    reg           rep_es_valid_r, rep_es_is_vga_r, rep_es_c12_r;
    reg [19:0]    rep_es_off_hi_r, rep_es_lin_hi_r, rep_es_pfn_r;
    reg           rep_ds_valid_r, rep_pipe_r, rep_dw2_r;
    reg [19:0]    rep_ds_off_hi_r, rep_ds_lin_hi_r, rep_ds_pfn_r;
    reg [12:0]    rep_ds_next_lin_lo_r, rep_ds_next_off_lo_r;
    reg           ss_wr_valid_r, ss_wr_is_vga_r, ss_wr_c12_r;
    reg [19:0]    ss_wr_off_hi_r, ss_wr_pfn_r;
    reg           ea_wr_valid_r, ea_wr_is_vga_r, ea_wr_c12_r;
    reg [2:0]     ea_wr_seg_r;
    reg [19:0]    ea_wr_off_hi_r, ea_wr_pfn_r;

    // BCD AAM 8-step restoring divider registers
    reg [3:0]  aam_cnt;
    reg [7:0]  aam_rem, aam_quo, aam_div;

    // Lifecycle & telemetry strobes
    logic i_issue;
    logic i_first;
    wire  stall = 1'b0;
    logic exc_notify_valid;
    logic [7:0] exc_notify_vec;
    logic [15:0] exc_notify_err;
    logic irq_notify_valid;
    logic [7:0] irq_notify_vec;

    // =========================================================================
    // CPU Throttle
    // =========================================================================
    wire throttle_hold;
    cpu_throttle #(
        .CLOCK_RATE_MHZ(CLOCK_RATE_MHZ)
    ) u_throttle (
        .clk           (clk),
        .reset_n       (reset_n),
        .speed_sel     (cpu_speed_sel),
        // Do not include m_valid_r: when throttle_hold stalls M->EX, m_valid_r stays high,
        // which would keep active_cycle asserted forever and prevent debt repayment (#84).
        .active_cycle  ((ex_state != EX_IDLE) && !halted),
        .hold          (throttle_hold),
        .release_cycle (),
        .full_speed    ()
    );

    // =========================================================================
    // Submodule Interconnects
    // =========================================================================
    logic         ex_flush_valid;
    logic [31:0]  ex_flush_eip;
    logic         ex_flush_wait_drain;
    logic         ex_flush_rsb_keep;
    logic [1:0]   ex_flush_rsb_sp;
    logic [2:0]   ex_flush_rsb_cnt;

    logic         ex_br_valid;
    logic [31:0]  ex_br_eip;
    logic         ex_br_taken;
    logic         ex_br_is_ind;
    logic         ex_br_is_cond;
    logic [31:0]  ex_br_tgt;
    logic [1:0]   ex_br_old_ctr;
    logic [11:0]  ex_br_pht_idx;

    logic         smc_wr_valid;
    logic [31:0]  smc_wr_lin;
    wire          smc_hit;
    wire          smc_chain_guard;
    logic         ex_store_page_valid_w;
    reg           smc_pending_r;

    wire  [5:0]   ibuf_count;
    wire  [31:0]  d1_eip_w;
    wire  [7:0]   ibuf_bytes [0:11];
    wire          ibuf_b0_is_pfx, ibuf_b1_is_pfx, ibuf_b0_is_0f, ibuf_b0_is_66, ibuf_b0_is_67;
    wire          ibuf_b0_mrm0, ibuf_b1_mrm0;
    wire  [2:0]   ibuf_b0_imm0, ibuf_b0_p1, ibuf_b1_imm0, ibuf_b1_p1;
    wire          ibuf_fault_valid;
    wire  [1:0]   ibuf_fault_kind;
    wire  [31:0]  ibuf_pf_lin;
    wire  [2:0]   ibuf_pf_code;
    wire          btb_hit_w, btb_take_w, btb_ind_v_w, rsb_v_w;
    wire  [1:0]   btb_ctr_w, rsb_sp_w;
    wire  [11:0]  btb_pht_idx_w;
    wire  [2:0]   rsb_cnt_w;
    wire  [31:0]  btb_ind_tgt_w, rsb_tgt_w;

    wire          d1_consume_valid;
    wire  [3:0]   d1_consume_len;
    wire          d1_redirect_valid;
    wire  [31:0]  d1_redirect_eip;
    wire  [3:0]   d1_redirect_lane4;
    wire          d1_cond_br_valid;
    wire          d1_cond_br_taken;
    wire          d1_back_ok;
    wire  [4:0]   d1_back_dist5;
    wire          d1_fwd_ok;
    wire  [4:0]   d1_fwd_dist5;
    wire          d1_rsb_push, d1_rsb_pop;
    wire  [31:0]  d1_rsb_push_eip;

    wire          disp_rom_ce;
    wire  [9:0]   disp_op_addr;
    wire  [8:0]   disp_grp_addr;
    wire  [79:0]  disp_op_uop, disp_grp_uop;
    wire  [5:0]   disp_op_attr, disp_grp_attr;
    wire  [2:0]   disp_op_rep;

    logic         uc_ce_a;
    logic [8:0]   uc_addr_a;
    wire  [79:0]  uc_q_a;

    wire          d2_valid;
    z486_mar_t   d2_mar;
    z486_ea_ctl_t d2_ea_ctl_in;
    wire  [2:0]   d2_fast_amode_in;
    wire          d2_fast_is_push_in;
    wire          d2_fast_is_leave_in;
    wire          d2_fast_is_pop_mem_in;
    wire          d2_fast_uses_vipt_in;
    wire          d2_fast_uses_addr_in;
    wire [7:0]    d2_addr_gmask_in;
    wire          d2_fast_is_br_op_in;
    wire  [31:0]  d2_macro_eip;
    wire  [1:0]   d2_fetch_fkind;
    wire  [31:0]  d2_fetch_pflin;
    wire  [2:0]   d2_fetch_pfcode;
    wire          d2_pred_taken;
    wire  [1:0]   d2_pred_ctr;
    wire  [11:0]  d2_pred_pht_idx;
    wire  [31:0]  d2_pred_tgt;
    wire  [1:0]   d2_rsb_sp;
    wire  [2:0]   d2_rsb_cnt;
    logic         d2_ready;

    wire          pf_ic_req, pf_ic_accepted, pf_ic_done, pf_ic_pfault;
    wire  [31:0]  pf_ic_lin;
    wire  [2:0]   pf_ic_pfcode;
    wire  [127:0] pf_ic_line;

    // Memory & MMU Arbitrator wires
    wire          dcache_req_valid;
    wire  [31:0]  dcache_req_phys_addr_raw;
    wire  [11:0]  dcache_req_preread_offset;
    wire          dcache_req_preread_priority;
    wire          dcache_req_write;
    wire  [3:0]   dcache_req_be;
    wire  [31:0]  dcache_req_wdata, dcache_direct_wdata;
    wire          dcache_req_is_io, dcache_req_is_inta, dcache_req_is_vga_mem;
    wire          dcache_req_accepted, dcache_req_complete, dcache_read_complete;
    wire  [31:0]  dcache_rdata;

    wire          fast_store_valid, fast_store_accepted, dcache_wr_ready;
    wire  [31:0]  fast_store_phys_addr_raw, fast_store_wdata;
    wire  [3:0]   fast_store_be;

    wire          dcache_vipt_probe_valid, dcache_vipt_probe_ready, dcache_vipt_probe_accepted;
    wire  [11:0]  dcache_vipt_probe_offset;
    wire          dcache_vipt_resolve_valid, dcache_vipt_resolve_hit;
    wire  [31:0]  dcache_vipt_resolve_phys_addr_raw, dcache_vipt_resolve_data;
    wire   [2:0]  dcache_vipt_resolve_bytes;

    wire          icache_req_valid, icache_req_accepted, icache_req_complete;
    wire  [31:0]  icache_req_phys_addr_raw;
    wire  [127:0] icache_rdata;
    wire          walk_biu_pending;
    wire          dcache_stores_drained;

    // =========================================================================
    // Prefetch + BTB + RSB (`z486_btb_pf`)
    // =========================================================================
    z486_btb_pf prefetch_inst (
        .clk                 (clk),
        .reset_n             (reset_n),
        .cs_base             (segs[ZSEG_CS].base),
        .cs_limit            (cs_limit),
        .pf_hold             (halted || pm_busy || ex_need_cs_flush_r),
        .ex_flush_valid      (ex_flush_valid),
        .ex_flush_eip        (ex_flush_eip),
        .ex_flush_wait_drain (ex_flush_wait_drain),
        .ex_flush_rsb_keep   (ex_flush_rsb_keep),
        .ex_flush_rsb_sp     (ex_flush_rsb_sp),
        .ex_flush_rsb_cnt    (ex_flush_rsb_cnt),
        .stores_drained      (dcache_stores_drained),
        .ex_br_valid         (ex_br_valid),
        .ex_br_eip           (ex_br_eip),
        .ex_br_taken         (ex_br_taken),
        .ex_br_is_ind        (ex_br_is_ind),
        .ex_br_is_cond       (ex_br_is_cond),
        .ex_br_tgt           (ex_br_tgt),
        .ex_br_old_ctr       (ex_br_old_ctr),
        .ex_br_pht_idx       (ex_br_pht_idx),
        .d1_consume_valid    (d1_consume_valid),
        .d1_consume_len      (d1_consume_len),
        .d1_redirect_valid   (d1_redirect_valid),
        .d1_redirect_eip     (d1_redirect_eip),
        .d1_redirect_lane4   (d1_redirect_lane4),
        .d1_back_ok          (d1_back_ok),
        .d1_back_dist5       (d1_back_dist5),
        .d1_fwd_ok           (d1_fwd_ok),
        .d1_fwd_dist5        (d1_fwd_dist5),
        .d1_cond_br_valid    (d1_cond_br_valid),
        .d1_cond_br_taken    (d1_cond_br_taken),
        .d1_rsb_push         (d1_rsb_push),
        .d1_rsb_push_eip     (d1_rsb_push_eip),
        .d1_rsb_pop          (d1_rsb_pop),
        .smc_wr_valid        (smc_wr_valid),
        .smc_wr_lin          (smc_wr_lin),
        .smc_hit_out         (smc_hit),
        .ex_store_blk_valid  (ex_store_page_valid_w),
        .ex_store_blk_in     (ex_mem_lin_r[31:6]),
        .smc_chain_guard_out (smc_chain_guard),
        .ibuf_count          (ibuf_count),
        .d1_eip_out          (d1_eip_w),
        .ibuf_bytes          (ibuf_bytes),
        .ibuf_b0_is_pfx      (ibuf_b0_is_pfx),
        .ibuf_b1_is_pfx      (ibuf_b1_is_pfx),
        .ibuf_b0_is_0f       (ibuf_b0_is_0f),
        .ibuf_b0_is_66       (ibuf_b0_is_66),
        .ibuf_b0_is_67       (ibuf_b0_is_67),
        .ibuf_b0_mrm0        (ibuf_b0_mrm0),
        .ibuf_b0_imm0        (ibuf_b0_imm0),
        .ibuf_b0_p1          (ibuf_b0_p1),
        .ibuf_b1_mrm0        (ibuf_b1_mrm0),
        .ibuf_b1_imm0        (ibuf_b1_imm0),
        .ibuf_b1_p1          (ibuf_b1_p1),
        .ibuf_fault_valid    (ibuf_fault_valid),
        .ibuf_fault_kind     (ibuf_fault_kind),
        .ibuf_pf_lin         (ibuf_pf_lin),
        .ibuf_pf_code        (ibuf_pf_code),
        .btb_hit_out         (btb_hit_w),
        .btb_take_out        (btb_take_w),
        .btb_ctr_out         (btb_ctr_w),
        .btb_pht_idx_out     (btb_pht_idx_w),
        .btb_ind_valid_out   (btb_ind_v_w),
        .btb_ind_tgt_out     (btb_ind_tgt_w),
        .rsb_valid_out       (rsb_v_w),
        .rsb_tgt_out         (rsb_tgt_w),
        .rsb_sp_out          (rsb_sp_w),
        .rsb_cnt_out         (rsb_cnt_w),
        .pf_ic_req           (pf_ic_req),
        .pf_ic_lin           (pf_ic_lin),
        .pf_ic_accepted      (pf_ic_accepted),
        .pf_ic_done          (pf_ic_done),
        .pf_ic_pfault        (pf_ic_pfault),
        .pf_ic_pfcode        (pf_ic_pfcode),
        .pf_ic_line          (pf_ic_line)
    );

    // =========================================================================
    // D1 Byte Decoder (`z486_decoder`) & Synchronous M10K ROMs (`z486_roms`)
    // =========================================================================
    z486_decoder decoder_inst (
        .clk               (clk),
        .reset_n           (reset_n),
        .pe                (pe),
        .vm                (vm),
        .cs_db             (segs[ZSEG_CS].flags[7]),
        .cs_base_lo4       (segs[ZSEG_CS].base[3:0]),
        .flush             (ex_flush_valid),
        .d2_ready          (d2_ready),
        .halt_fetch        (halted),
        .ibuf_count        (ibuf_count),
        .d1_eip_in         (d1_eip_w),
        .ibuf_bytes        (ibuf_bytes),
        .ibuf_b0_is_pfx    (ibuf_b0_is_pfx),
        .ibuf_b1_is_pfx    (ibuf_b1_is_pfx),
        .ibuf_b0_is_0f     (ibuf_b0_is_0f),
        .ibuf_b0_is_66     (ibuf_b0_is_66),
        .ibuf_b0_is_67     (ibuf_b0_is_67),
        .ibuf_b0_mrm0      (ibuf_b0_mrm0),
        .ibuf_b0_imm0      (ibuf_b0_imm0),
        .ibuf_b0_p1        (ibuf_b0_p1),
        .ibuf_b1_mrm0      (ibuf_b1_mrm0),
        .ibuf_b1_imm0      (ibuf_b1_imm0),
        .ibuf_b1_p1        (ibuf_b1_p1),
        .ibuf_fault_valid  (ibuf_fault_valid),
        .ibuf_fault_kind   (ibuf_fault_kind),
        .ibuf_pf_lin       (ibuf_pf_lin),
        .ibuf_pf_code      (ibuf_pf_code),
        .btb_hit_in        (btb_hit_w),
        .btb_take_in       (btb_take_w),
        .btb_ctr_in        (btb_ctr_w),
        .btb_pht_idx_in    (btb_pht_idx_w),
        .btb_ind_valid_in  (btb_ind_v_w),
        .btb_ind_tgt_in    (btb_ind_tgt_w),
        .rsb_valid_in      (rsb_v_w),
        .rsb_tgt_in        (rsb_tgt_w),
        .rsb_sp_in         (rsb_sp_w),
        .rsb_cnt_in        (rsb_cnt_w),
        .d1_consume_valid  (d1_consume_valid),
        .d1_consume_len    (d1_consume_len),
        .d1_redirect_valid (d1_redirect_valid),
        .d1_redirect_eip   (d1_redirect_eip),
        .d1_redirect_lane4 (d1_redirect_lane4),
        .d1_back_ok        (d1_back_ok),
        .d1_back_dist5     (d1_back_dist5),
        .d1_fwd_ok         (d1_fwd_ok),
        .d1_fwd_dist5      (d1_fwd_dist5),
        .d1_cond_br_valid  (d1_cond_br_valid),
        .d1_cond_br_taken  (d1_cond_br_taken),
        .d1_rsb_push       (d1_rsb_push),
        .d1_rsb_push_eip   (d1_rsb_push_eip),
        .d1_rsb_pop        (d1_rsb_pop),
        .disp_rom_ce       (disp_rom_ce),
        .disp_op_addr      (disp_op_addr),
        .disp_grp_addr     (disp_grp_addr),
        .d2_valid          (d2_valid),
        .d2_mar            (d2_mar),
        .d2_ea_ctl         (d2_ea_ctl_in),
        .d2_fast_amode     (d2_fast_amode_in),
        .d2_fast_is_push   (d2_fast_is_push_in),
        .d2_fast_is_leave  (d2_fast_is_leave_in),
        .d2_fast_is_pop_mem(d2_fast_is_pop_mem_in),
        .d2_fast_uses_vipt (d2_fast_uses_vipt_in),
        .d2_fast_uses_addr (d2_fast_uses_addr_in),
        .d2_addr_gmask     (d2_addr_gmask_in),
        .d2_fast_is_br_op  (d2_fast_is_br_op_in),
        .d2_macro_eip      (d2_macro_eip),
        .d2_fetch_fkind    (d2_fetch_fkind),
        .d2_fetch_pflin    (d2_fetch_pflin),
        .d2_fetch_pfcode   (d2_fetch_pfcode),
        .d2_pred_taken     (d2_pred_taken),
        .d2_pred_ctr       (d2_pred_ctr),
        .d2_pred_pht_idx   (d2_pred_pht_idx),
        .d2_pred_tgt       (d2_pred_tgt),
        .d2_rsb_sp         (d2_rsb_sp),
        .d2_rsb_cnt        (d2_rsb_cnt)
    );

    z486_roms roms_inst (
        .clk           (clk),
        .disp_ce       (disp_rom_ce),
        .disp_op_addr  (disp_op_addr),
        .disp_grp_addr (disp_grp_addr),
        .disp_op_uop   (disp_op_uop),
        .disp_op_attr  (disp_op_attr),
        .disp_op_rep   (disp_op_rep),
        .disp_grp_uop  (disp_grp_uop),
        .disp_grp_attr (disp_grp_attr),
        .uc_ce_a       (uc_ce_a),
        .uc_addr_a     (uc_addr_a),
        .uc_q_a        (uc_q_a)
    );

    // =========================================================================
    // Memory Subsystem (`memory.sv`) & Unified MMU Arbitrator (`z486_mmu_arb`)
    // =========================================================================
    memory #(
        .PROTECT_UMA_ROM       (PROTECT_UMA_ROM),
        .ENABLE_SHARED_MAILBOX (ENABLE_SHARED_MAILBOX),
        .DCACHE_SET_BITS       (DCACHE_SET_BITS),
        .DCACHE_LINE_WRAP      (DCACHE_LINE_WRAP),
        .ICACHE_SET_BITS       (ICACHE_SET_BITS),
        .ENABLE_X87            (ENABLE_X87),
        .ENABLE_DEVICE_MMIO    (ENABLE_DEVICE_MMIO),
        .DEVICE_MMIO_MASK      (DEVICE_MMIO_MASK)
    ) memory_inst (
        .clk                               (clk),
        .reset_n                           (reset_n),
        .a20_enable                        (a20_enable),
        .cache_enable                      (!cache_off_req && !cache_off_sim),
        .x87_off                           (x87_off),
        .device_mmio_enable                (device_mmio_enable),
        .device_mmio_base                  (device_mmio_base),
        .dcache_req_valid                  (dcache_req_valid),
        .dcache_req_phys_addr_raw          (dcache_req_phys_addr_raw),
        .dcache_req_preread_offset         (dcache_req_preread_offset),
        .dcache_req_preread_priority       (dcache_req_preread_priority),
        .dcache_req_write                  (dcache_req_write),
        .dcache_req_be                     (dcache_req_be),
        .dcache_req_wdata                  (dcache_req_wdata),
        .dcache_direct_wdata               (dcache_direct_wdata),
        .dcache_req_is_io                  (dcache_req_is_io),
        .dcache_req_is_inta                (dcache_req_is_inta),
        .dcache_req_is_x87                 (1'b0),
        .dcache_req_is_vga_mem             (dcache_req_is_vga_mem),
        .dcache_req_accepted               (dcache_req_accepted),
        .dcache_req_complete               (dcache_req_complete),
        .dcache_read_complete              (dcache_read_complete),
        .dcache_rdata                      (dcache_rdata),
        .fast_store_valid                  (fast_store_valid),
        .fast_store_phys_addr_raw          (fast_store_phys_addr_raw),
        .fast_store_be                     (fast_store_be),
        .fast_store_wdata                  (fast_store_wdata),
        .fast_store_accepted               (fast_store_accepted),
        .dcache_wr_ready                   (dcache_wr_ready),
        .dcache_stores_drained             (dcache_stores_drained),
        .dcache_vipt_probe_valid           (dcache_vipt_probe_valid),
        .dcache_vipt_probe_offset          (dcache_vipt_probe_offset),
        .dcache_vipt_probe_ready           (dcache_vipt_probe_ready),
        .dcache_vipt_probe_accepted        (dcache_vipt_probe_accepted),
        .dcache_vipt_probe_direct_accepted (),
        .dcache_vipt_resolve_valid         (dcache_vipt_resolve_valid),
        .dcache_vipt_resolve_phys_addr_raw (dcache_vipt_resolve_phys_addr_raw),
        .dcache_vipt_resolve_bytes         (dcache_vipt_resolve_bytes),
        .dcache_vipt_resolve_hit           (dcache_vipt_resolve_hit),
        .dcache_vipt_resolve_data          (dcache_vipt_resolve_data),
        .dcache_vipt_resolve_fill          (1'b0),
        .dcache_vipt_fill_start            (),
        .dcache_vipt_fill_resp_valid       (),
        .dcache_vipt_fill_resp_data        (),
        .x87_req_selected                  (),
        .x87_req_accepted                  (1'b0),
        .x87_req_complete                  (1'b0),
        .x87_read_complete                 (1'b0),
        .x87_rdata                         (32'd0),
        .icache_req_valid                  (icache_req_valid),
        .icache_req_phys_addr_raw          (icache_req_phys_addr_raw),
        .icache_req_accepted               (icache_req_accepted),
        .icache_req_complete               (icache_req_complete),
        .icache_rdata                      (icache_rdata),
        .snoop_addr                        (snoop_addr),
        .snoop_valid                       (snoop_valid),
        .addr                              (addr),
        .be                                (be),
        .burstcount                        (burstcount),
        .line_read                         (line_read),
        .din                               (din),
        .line_din                          (line_din),
        .dout                              (dout),
        .valid                             (valid),
        .ready                             (ready),
        .write                             (write),
        .io                                (io),
        .resp_valid                        (resp_valid),
        .line_resp_valid                   (line_resp_valid),
        .inta                              (inta)
    );

    logic              tlb_flush_all, tlb_invlpg_valid;
    logic [31:0]       tlb_invlpg_lin;
    logic              dbg_data_clear;
    wire  [3:0]        dbg_data_match;
    wire               dbg_data_trap_hit;

    logic              d2_vipt_preread;
    logic [31:0]       d2_vipt_lin;
    wire               d2_vipt_ready;

    logic              vipt_owner_is_m, vipt_active_w, vipt_match_in_w;
    logic              ex_vipt_load_req, ex_vipt_is_wr, ex_vipt_sup, ex_vipt_seg_lin;
    logic [2:0]        ex_vipt_seg;
    logic [13:0]       vipt_ssel_hi_in_w;
    logic [15:0]       vipt_sflags_in_w;
    logic [19:0]       vipt_slim_raw_in_w;
    logic [32:0]       vipt_end_off_in_w;
    logic [31:0]       ex_vipt_off, ex_vipt_lin_w;
    logic [3:0]        ex_vipt_bytes;
    wire               ex_vipt_hit, ex_vipt_split_lo_hit, vipt_probe_match_w, vipt_probe_w_ok_w, ex_vipt_seg_fault, ex_vipt_seg_herr;
    wire               vipt_rd_tlb_ok_w, vipt_wr_tlb_ok_w, vipt_is_vga_w, vipt_single_dw_w;
    wire  [31:0]       vipt_phys_w, ex_vipt_rdata;
    wire  [7:0]        ex_vipt_seg_vec;
    wire  [15:0]       ex_vipt_seg_err;
    logic              e_pre_st_req_w, e_pre_rd_miss_req_w;
    wire               e_pre_st_hit_w;

    logic              mmu_auth_req;
    z486_auth_kind_t  mmu_auth_kind;
    logic              mmu_auth_sup, mmu_auth_seg_lin;
    logic [2:0]        mmu_auth_seg;
    logic [31:0]       mmu_auth_off;
    logic [3:0]        mmu_auth_bytes;
    logic [63:0]       mmu_auth_wdata64;
    wire               mmu_auth_done, mmu_auth_fault, mmu_auth_fherr, mmu_auth_cr2_we;
    wire  [7:0]        mmu_auth_fvec;
    wire  [15:0]       mmu_auth_ferr;
    wire  [31:0]       mmu_auth_cr2_val;
    wire  [63:0]       mmu_auth_rdata64;
    wire  [31:0]       mmu_auth_lin;

    z486_mmu_arb mmu_inst (
        .clk                               (clk),
        .reset_n                           (reset_n),
        .a20_enable                        (a20_enable),
        .pe                                (pe),
        .vm                                (vm),
        .cpl                               (cpl),
        .cr0                               ({CR0[31:20], EFLAGS[EFL_BIT_AC], CR0[18:0]}),
        .cr3                               (CR3),
        .segs                              (segs),
        .dr0                               (DR03[0]),
        .dr1                               (DR03[1]),
        .dr2                               (DR03[2]),
        .dr3                               (DR03[3]),
        .dr7                               (DR7),
        .dbg_data_clear                    (dbg_data_clear),
        .dbg_data_match_out                (dbg_data_match),
        .dbg_data_trap_hit_out             (dbg_data_trap_hit),
        .tlb_flush_all                     (tlb_flush_all),
        .tlb_invlpg_valid                  (tlb_invlpg_valid),
        .tlb_invlpg_lin                    (tlb_invlpg_lin),
        .d2_vipt_preread                   (d2_vipt_preread),
        .d2_vipt_lin_in                    (d2_vipt_lin),
        .d2_vipt_ready                     (d2_vipt_ready),
        .ex_vipt_active                    (vipt_active_w),
        .ex_vipt_load_req                  (ex_vipt_load_req),
        .ex_vipt_match_in                  (vipt_match_in_w),
        .ex_vipt_is_write                  (ex_vipt_is_wr),
        .ex_vipt_supervisor                (ex_vipt_sup),
        .ex_vipt_seg_linear                (ex_vipt_seg_lin),
        .ex_vipt_seg                       (ex_vipt_seg),
        .ex_vipt_ssel_hi_in                (vipt_ssel_hi_in_w),
        .ex_vipt_sflags_in                 (vipt_sflags_in_w),
        .ex_vipt_slim_raw_in               (vipt_slim_raw_in_w),
        .ex_vipt_end_off_in                (vipt_end_off_in_w),
        .ex_vipt_off                       (ex_vipt_off),
        .ex_vipt_lin_in                    (ex_vipt_lin_w),
        .ex_vipt_bytes                     (ex_vipt_bytes),
        .rep_vipt_pfn_valid                (!vipt_owner_is_m && ((rep_pipe_r && rep_ds_valid_r) || e_split_hi_r)),
        .rep_vipt_pfn                      (rep_ds_pfn_r),
        .ex_vipt_hit                       (ex_vipt_hit),
        .ex_vipt_split_lo_hit              (ex_vipt_split_lo_hit),
        .vipt_probe_match_out              (vipt_probe_match_w),
        .vipt_probe_w_ok_out               (vipt_probe_w_ok_w),
        .vipt_rd_tlb_ok_out                (vipt_rd_tlb_ok_w),
        .vipt_wr_tlb_ok_out                (vipt_wr_tlb_ok_w),
        .vipt_phys_out                     (vipt_phys_w),
        .vipt_is_vga_out                   (vipt_is_vga_w),
        .vipt_single_dw_out                (vipt_single_dw_w),
        .ex_vipt_rdata                     (ex_vipt_rdata),
        .ex_vipt_seg_fault                 (ex_vipt_seg_fault),
        .ex_vipt_seg_vec                   (ex_vipt_seg_vec),
        .ex_vipt_seg_has_err               (ex_vipt_seg_herr),
        .ex_vipt_seg_err                   (ex_vipt_seg_err),
        .e_pre_st_req                      (e_pre_st_req_w),
        .e_pre_rd_miss_req                 (e_pre_rd_miss_req_w),
        .e_pre_st_tlb_ok                   (e_st_tlb_ok_r),
        .e_pre_st_vga_ok                   (e_st_vga_ok_r),
        .e_pre_rd_tlb_ok                   (e_rd_tlb_ok_r),
        .e_pre_is_vga                      (e_is_vga_r),
        .e_pre_lin                         (cur_mem_lin),
        .e_pre_phys                        (e_phys_r),
        .e_pre_bytes                       (ex_vipt_bytes_r),
        .e_pre_wdata                       (((ex_state == EX_SEC_WR) && ex_sec_from_mem_r) ? mem_val_r :
                                            (((ex_state == EX_PRI_WR) || (ex_state == EX_SEC_WR)) ? pri_store_w :
                                             fast_non_alu_wdata_c)),
        .e_pre_st_hit                      (e_pre_st_hit_w),
        .auth_req                          (mmu_auth_req),
        .auth_kind                         (mmu_auth_kind),
        .auth_supervisor                   (mmu_auth_sup),
        .auth_seg_linear                   (mmu_auth_seg_lin),
        .auth_seg                          (mmu_auth_seg),
        .auth_off                          (mmu_auth_off),
        .auth_bytes                        (mmu_auth_bytes),
        .auth_wdata64                      (mmu_auth_wdata64),
        .auth_done                         (mmu_auth_done),
        .auth_fault                        (mmu_auth_fault),
        .auth_fault_vec                    (mmu_auth_fvec),
        .auth_fault_has_err                (mmu_auth_fherr),
        .auth_fault_err                    (mmu_auth_ferr),
        .auth_cr2_we                       (mmu_auth_cr2_we),
        .auth_cr2_val                      (mmu_auth_cr2_val),
        .auth_rdata64                      (mmu_auth_rdata64),
        .auth_lin_out                      (mmu_auth_lin),
        .pf_ic_req                         (pf_ic_req),
        .pf_ic_lin                         (pf_ic_lin),
        .pf_ic_accepted                    (pf_ic_accepted),
        .pf_ic_done                        (pf_ic_done),
        .pf_ic_pfault                      (pf_ic_pfault),
        .pf_ic_pfcode                      (pf_ic_pfcode),
        .pf_ic_line                        (pf_ic_line),
        .walk_biu_pending                  (walk_biu_pending),
        .dcache_req_valid                  (dcache_req_valid),
        .dcache_req_phys_addr_raw          (dcache_req_phys_addr_raw),
        .dcache_req_preread_offset         (dcache_req_preread_offset),
        .dcache_req_preread_priority       (dcache_req_preread_priority),
        .dcache_req_write                  (dcache_req_write),
        .dcache_req_be                     (dcache_req_be),
        .dcache_req_wdata                  (dcache_req_wdata),
        .dcache_direct_wdata               (dcache_direct_wdata),
        .dcache_req_is_io                  (dcache_req_is_io),
        .dcache_req_is_inta                (dcache_req_is_inta),
        .dcache_req_is_vga_mem             (dcache_req_is_vga_mem),
        .dcache_req_accepted               (dcache_req_accepted),
        .dcache_req_complete               (dcache_req_complete),
        .dcache_read_complete              (dcache_read_complete),
        .dcache_rdata                      (dcache_rdata),
        .fast_store_valid                  (fast_store_valid),
        .fast_store_phys_addr_raw          (fast_store_phys_addr_raw),
        .fast_store_be                     (fast_store_be),
        .fast_store_wdata                  (fast_store_wdata),
        .dcache_wr_ready                   (dcache_wr_ready),
        .dcache_vipt_probe_valid           (dcache_vipt_probe_valid),
        .dcache_vipt_probe_offset          (dcache_vipt_probe_offset),
        .dcache_vipt_probe_ready           (dcache_vipt_probe_ready),
        .dcache_vipt_probe_accepted        (dcache_vipt_probe_accepted),
        .dcache_vipt_resolve_valid         (dcache_vipt_resolve_valid),
        .dcache_vipt_resolve_phys_addr_raw (dcache_vipt_resolve_phys_addr_raw),
        .dcache_vipt_resolve_bytes         (dcache_vipt_resolve_bytes),
        .dcache_vipt_resolve_hit           (dcache_vipt_resolve_hit),
        .dcache_vipt_resolve_data          (dcache_vipt_resolve_data),
        .icache_req_valid                  (icache_req_valid),
        .icache_req_phys_addr_raw          (icache_req_phys_addr_raw),
        .icache_req_accepted               (icache_req_accepted),
        .icache_req_complete               (icache_req_complete),
        .icache_rdata                      (icache_rdata)
    );

    // =========================================================================
    // EU2 Sidecar (`z486_eu2_sidecar`), EU3 x87 (`x87`), PM Engine (`z486_prot_pm`)
    // =========================================================================
    logic        eu2_start;
    logic [1:0]  eu2_sz_enc;
    logic [31:0] eu2_src_a, eu2_src_b, eu2_t1_in;
    wire         eu2_busy, eu2_done, eu2_div_fault, eu2_t0_we, eu2_eflags_we;
    wire  [31:0] eu2_res, eu2_t0_out, eu2_eflags_out;

    z486_eu2_sidecar eu2_inst (
        .clk       (clk),
        .reset_n   (reset_n),
        .start     (eu2_start),
        .op        (ex_uop.op),
        .sz_enc    (eu2_sz_enc),
        .mar_reg   (ex_mar.reg_f),
        .flag_ctl  (ex_uop.flag_ctl),
        .imm15     (ex_uop.imm15),
        .src_a     (eu2_src_a),
        .src_b     (eu2_src_b),
        .t1_in     (eu2_t1_in),
        .eflags_in (eflags_arch),
        .busy      (eu2_busy),
        .done      (eu2_done),
        .div_fault (eu2_div_fault),
        .res_out   (eu2_res),
        .t0_we     (eu2_t0_we),
        .t0_out    (eu2_t0_out),
        .eflags_we (eu2_eflags_we),
        .eflags_out(eu2_eflags_out)
    );

    logic        x87_pre_req, x87_pre_has_mem;
    wire         x87_pre_ready, x87_pre_fault, x87_pre_irq_abort, x87_pre_noop_skip;
    wire  [7:0]  x87_pre_vec;
    logic        x87_start, x87_is_wait_fpu;
    logic [31:0] x87_src_a, x87_src_b, x87_ea_off;
    logic [2:0]  x87_eff_seg;
    logic        x87_fast_reg_fire, x87_fast_reg_is_pop, x87_fast_m32_fire;
    wire         x87_fast_reg_ready, x87_fast_pop_ready, x87_fast_m32_ready;
    wire         x87_fast_fnstsw_ready;
    wire  [15:0] x87_fast_status_word;
    wire         x87_busy, x87_done, x87_fault, x87_irq_abort, x87_sup_mem_wr;
    wire  [7:0]  x87_fvec;
    wire  [31:0] x87_res, x87_t0_out, x87_t1_out, x87_t2_out, x87_t3_out;
    wire         x87_t0_we, x87_t123_we;
    wire         xmem_req, xmem_wr, xmem_probe_w;
    wire  [2:0]  xmem_seg;
    wire  [31:0] xmem_off, xmem_wdata;
    wire  [3:0]  xmem_bytes;

    wire intr_unmasked_now = !single_step && ((nmi_pend_now && !nmi_blocked) || (intr && EFLAGS[EFL_BIT_IF] && !inhibit_irq));

    z486_eu3_x87 #(
        .ENABLE_X87(ENABLE_X87)
    ) x87 (
        .clk               (clk),
        .reset_n           (reset_n),
        .x87_off           (x87_off),
        .x87_ignne         (x87_ignne),
        .intr_unmasked     (intr_unmasked_now),
        .cr0               (CR0 | 32'h0000_0010),
        .macro_eip         (macro_eip),
        .cs_sel            (segs[ZSEG_CS].sel),
        .osz32             (ex_mar.osz32),
        .mar_fop           ((!ex_mar.pfx_0f && (ex_mar.opcode[7:3] == 5'b11011))
                            ? {ex_mar.opcode[2:0], ex_mar.mod, ex_mar.reg_f, ex_mar.rm} : 11'd0),
        .mar_fop_nonwaiting   (ex_dec_r.x87_nonwaiting),
        .mar_fop_updates_ptrs (ex_dec_r.x87_updates_ptrs),
        .eff_seg           (x87_eff_seg),
        .eff_seg_sel       (segs[x87_eff_seg].sel),
        .ea_off            (x87_ea_off),
        .pre_chk_req       (x87_pre_req),
        .pre_chk_has_mem   (x87_pre_has_mem),
        .pre_chk_ready     (x87_pre_ready),
        .pre_chk_fault     (x87_pre_fault),
        .pre_chk_vec       (x87_pre_vec),
        .pre_chk_irq_abort (x87_pre_irq_abort),
        .pre_chk_noop_skip (x87_pre_noop_skip),
        .start             (x87_start),
        .is_wait_fpu       (x87_is_wait_fpu),
        .prep_probe_w_ok   (x87_prep_probe_ok_r),
        .sub_op            (ex_uop.imm15),
        .src_a             (x87_src_a),
        .src_b             (x87_src_b),
        .t2_in             (t[2]),
        .fast_reg_fire     (x87_fast_reg_fire),
        .fast_reg_is_pop   (x87_fast_reg_is_pop),
        .fast_m32_fire     (x87_fast_m32_fire),
        .fast_m32_data     (mem_val_r),
        .fast_reg_ready    (x87_fast_reg_ready),
        .fast_pop_ready    (x87_fast_pop_ready),
        .fast_m32_ready    (x87_fast_m32_ready),
        .fast_fnstsw_ready (x87_fast_fnstsw_ready),
        .fast_status_word  (x87_fast_status_word),
        .busy              (x87_busy),
        .done              (x87_done),
        .fault_valid       (x87_fault),
        .fault_vec         (x87_fvec),
        .irq_abort         (x87_irq_abort),
        .res_out           (x87_res),
        .suppress_mem_wr   (x87_sup_mem_wr),
        .t0_we             (x87_t0_we),
        .t0_out            (x87_t0_out),
        .t123_we           (x87_t123_we),
        .t1_out            (x87_t1_out),
        .t2_out            (x87_t2_out),
        .t3_out            (x87_t3_out),
        .xmem_req          (xmem_req),
        .xmem_wr           (xmem_wr),
        .xmem_probe_w      (xmem_probe_w),
        .xmem_seg          (xmem_seg),
        .xmem_off          (xmem_off),
        .xmem_bytes        (xmem_bytes),
        .xmem_wdata        (xmem_wdata),
        .xmem_done         ((ex_state == EX_X87_WAIT) && mmu_auth_done),
        .xmem_fault        (mmu_auth_fault),
        .xmem_rdata        (mmu_auth_rdata64[31:0]),
        .x87_ferr          (x87_ferr),
        .debug_state       (dbg_x87_state)
    );

    logic              pm_start_uop, pm_start_exc, pm_start_irq;
    logic [3:0]        pm_uop_bytes;
    logic [31:0]       pm_src_a, pm_src_b;
    logic [7:0]        pm_exc_vec, pm_irq_vec;
    logic              pm_exc_herr, pm_exc_is_trap;
    logic [15:0]       pm_exc_err;
    wire               pm_busy, pm_done, pm_sup_wb, pm_branched, pm_halted_set, pm_triple_fault, pm_tlb_flush;
    wire               pm_faulted, pm_exc_fire;
    wire  [7:0]        pm_exc_fire_vec;
    wire  [15:0]       pm_exc_fire_err;
    wire  [31:0]       pm_res;
    wire               pm_wb_cpl_we, pm_wb_eip_we, pm_wb_efl_we, pm_wb_cr0_ts, pm_wb_cr3_we, pm_wb_dr6_we, pm_wb_dr7_clr;
    wire               pm_wb_rollback_ptrs;
    wire  [1:0]        pm_wb_cpl;
    wire  [31:0]       pm_wb_eip, pm_wb_efl, pm_wb_cr3;
    wire               pm_wb_gpr_we;
    wire  [2:0]        pm_wb_gpr_idx;
    wire  [31:0]       pm_wb_gpr_val;
    wire               pm_wb_seg_we;
    wire  [2:0]        pm_wb_seg_idx;
    z486_seg_t        pm_wb_seg_val;
    wire  [5:0]        pm_wb_seg_null_mask;
    wire               pm_wb_tmpa_we, pm_wb_t4_we, pm_wb_prot_we, pm_wb_palt, pm_wb_palt2;
    wire  [31:0]       pm_wb_tmpa, pm_wb_t4;

    wire               pm_mem_req, pm_mem_sup, pm_mem_lin;
    z486_auth_kind_t  pm_mem_kind;
    wire  [2:0]        pm_mem_seg;
    wire  [31:0]       pm_mem_off;
    wire  [3:0]        pm_mem_bytes;
    wire  [63:0]       pm_mem_wdata;

    z486_prot_pm prot_pm_inst (
        .clk              (clk),
        .reset_n          (reset_n),
        .pe               (pe),
        .vm               (vm),
        .cpl_in           (cpl),
        .eflags_in        (eflags_arch),
        .eip_in           (EIP),
        .macro_eip_in     (macro_eip),
        .insn_len_in      (ex_mar.insn_len),
        .osz32_in         (ex_mar.osz32),
        .mar_sreg_in      (ex_mar.sreg_idx),
        .gpr_in           (gm),
        .segs_in          (segs),
        .gdtr_base_in     (gdtr_base),
        .gdtr_limit_in    (gdtr_limit),
        .idtr_base_in     (idtr_base),
        .idtr_limit_in    (idtr_limit),
        .desc_lo_in       (desc_lo),
        .desc_hi_in       (desc_hi),
        .desc_lin_in      (desc_lin_addr),
        .t4_in            (t[4]),
        .t5_in            (t[5]),
        .start_uop        (pm_start_uop),
        .uop_op           (ex_uop.op),
        .uop_sub          (ex_uop.imm15),
        .uop_dst          (ex_uop.dst),
        .uop_mem_bytes    (pm_uop_bytes),
        .src_a            (pm_src_a),
        .src_b            (pm_src_b),
        .sw_int_kind      ((ex_mar.opcode == 8'hCD) ? 2'd2 : 2'd3),
        .start_exc        (pm_start_exc),
        .exc_vec          (pm_exc_vec),
        .exc_has_err      (pm_exc_herr),
        .exc_err          (pm_exc_err),
        .exc_is_trap      (pm_exc_is_trap),
        .start_irq        (pm_start_irq),
        .irq_vec          (pm_irq_vec),
        .busy             (pm_busy),
        .done             (pm_done),
        .res_out          (pm_res),
        .suppress_wb_out  (pm_sup_wb),
        .branched_out     (pm_branched),
        .halted_set_out   (pm_halted_set),
        .triple_fault_out (pm_triple_fault),
        .tlb_flush_out    (pm_tlb_flush),
        .faulted_out      (pm_faulted),
        .exc_fire_out     (pm_exc_fire),
        .exc_fire_vec_out (pm_exc_fire_vec),
        .exc_fire_err_out (pm_exc_fire_err),
        .wb_cpl_we        (pm_wb_cpl_we),
        .wb_cpl           (pm_wb_cpl),
        .wb_eip_we        (pm_wb_eip_we),
        .wb_eip           (pm_wb_eip),
        .wb_eflags_we     (pm_wb_efl_we),
        .wb_eflags        (pm_wb_efl),
        .wb_cr0_ts_set    (pm_wb_cr0_ts),
        .wb_cr3_we        (pm_wb_cr3_we),
        .wb_cr3           (pm_wb_cr3),
        .wb_dr6_or_we     (pm_wb_dr6_we),
        .wb_dr7_clr_local (pm_wb_dr7_clr),
        .wb_rollback_ptrs (pm_wb_rollback_ptrs),
        .wb_gpr_we        (pm_wb_gpr_we),
        .wb_gpr_idx       (pm_wb_gpr_idx),
        .wb_gpr_val       (pm_wb_gpr_val),
        .wb_seg_we        (pm_wb_seg_we),
        .wb_seg_idx       (pm_wb_seg_idx),
        .wb_seg_val       (pm_wb_seg_val),
        .wb_seg_null_mask (pm_wb_seg_null_mask),
        .wb_tmpa_we       (pm_wb_tmpa_we),
        .wb_tmpa          (pm_wb_tmpa),
        .wb_t4_we         (pm_wb_t4_we),
        .wb_t4            (pm_wb_t4),
        .wb_prot_we       (pm_wb_prot_we),
        .wb_prot_alt      (pm_wb_palt),
        .wb_prot_alt2     (pm_wb_palt2),
        .pm_mem_req       (pm_mem_req),
        .pm_mem_kind      (pm_mem_kind),
        .pm_mem_sup       (pm_mem_sup),
        .pm_mem_linear    (pm_mem_lin),
        .pm_mem_seg       (pm_mem_seg),
        .pm_mem_off       (pm_mem_off),
        .pm_mem_bytes     (pm_mem_bytes),
        .pm_mem_wdata     (pm_mem_wdata),
        .pm_mem_done      ((ex_state == EX_PM_WAIT) && mmu_auth_done),
        .pm_mem_fault     (mmu_auth_fault),
        .pm_mem_fvec      (mmu_auth_fvec),
        .pm_mem_fherr     (mmu_auth_fherr),
        .pm_mem_ferr      (mmu_auth_ferr),
        .pm_mem_rdata     (mmu_auth_rdata64)
    );

    // =========================================================================
    // Helper Functions (Pure Combinational, Matching exec_uop.c / alu_ops.c)
    // =========================================================================
    function automatic logic [1:0] resolve_sz_fn(
        input z486_mar_t m,
        input logic       ss_db,
        input logic [2:0] sz_mode
    );
        begin
            case (sz_mode)
                SZ_8:    resolve_sz_fn = 2'd0;
                SZ_16:   resolve_sz_fn = 2'd1;
                SZ_32:   resolve_sz_fn = 2'd2;
                SZ_64:   resolve_sz_fn = 2'd3;
                SZ_ASZ:  resolve_sz_fn = m.asz32 ? 2'd2 : 2'd1;
                SZ_SASZ: resolve_sz_fn = ss_db   ? 2'd2 : 2'd1;
                SZ_MAR:  resolve_sz_fn = m.opcode[0] ? (m.osz32 ? 2'd2 : 2'd1) : 2'd0;
                default: resolve_sz_fn = m.osz32 ? 2'd2 : 2'd1;
            endcase
        end
    endfunction

    function automatic void resolve_seg_fn(
        input  z486_mar_t m,
        input  logic [2:0] seg_sel,
        output logic       is_lin,
        output logic [2:0] sidx
    );
        begin
            is_lin = 1'b0;
            case (seg_sel)
                SEG_ES:     sidx = ZSEG_ES;
                SEG_CS:     sidx = ZSEG_CS;
                SEG_SS:     sidx = ZSEG_SS;
                SEG_DS:     sidx = ZSEG_DS;
                SEG_MAR_SR: sidx = m.sreg_idx;
                SEG_TR:     sidx = ZSEG_TR;
                SEG_LINEAR: begin is_lin = 1'b1; sidx = ZSEG_DS; end
                default:    sidx = m.eff_data_seg;
            endcase
        end
    endfunction

    function automatic void decode_reg_dst_fn(
        input  logic [5:0] rcode,
        input  logic       is_b8,
        input  z486_mar_t m,
        output logic       is_gpr,
        output logic [2:0] gidx,
        output logic       is_hi8
    );
        begin
            is_gpr = 1'b0;
            gidx   = 3'd0;
            is_hi8 = 1'b0;
            case (rcode)
                REG_EAX, REG_ECX, REG_EDX, REG_EBX,
                REG_ESP, REG_EBP, REG_ESI, REG_EDI: begin
                    is_gpr = 1'b1;
                    gidx   = 3'(rcode - REG_EAX);
                end
                REG_AH, REG_CH, REG_DH, REG_BH: begin
                    is_gpr = 1'b1;
                    gidx   = {1'b0, 2'(rcode - REG_AH)};
                    is_hi8 = 1'b1;
                end
                REG_MAR_RM: begin
                    is_gpr = 1'b1;
                    gidx   = is_b8 ? {1'b0, m.rm[1:0]} : m.rm;
                    is_hi8 = is_b8 && m.rm[2];
                end
                REG_MAR_REG: begin
                    is_gpr = 1'b1;
                    gidx   = is_b8 ? {1'b0, m.reg_f[1:0]} : m.reg_f;
                    is_hi8 = is_b8 && m.reg_f[2];
                end
                REG_MAR_OP: begin
                    is_gpr = 1'b1;
                    gidx   = is_b8 ? {1'b0, m.opcode[1:0]} : m.opcode[2:0];
                    is_hi8 = is_b8 && m.opcode[2];
                end
                REG_MAR_ACC: begin
                    is_gpr = 1'b1;
                    gidx   = 3'd0;
                end
                default: ;
            endcase
        end
    endfunction

    function automatic logic [5:0] eff_src_b_code_fn(input z486_uop_t u);
        begin
            eff_src_b_code_fn = ((u.mem_op == MEM_NONE) && (u.sec_op == SEC_XCHG_REG) && (u.op == OP_MOV))
                              ? u.dst : u.src_b;
        end
    endfunction

    // synthesis translate_off
    function automatic logic [31:0] read_src_a_fn(
        input logic        is_gpr,
        input logic [2:0]  gidx,
        input logic        is_hi8,
        input logic [1:0]  sz_enc,
        input logic [5:0]  rcode,
        input logic [31:0] mem_val,
        input logic [14:0] imm15,
        input z486_mar_t  m,
        input logic [31:0] g [0:7],
        input logic [15:0] sreg_sel_v,
        input logic [31:0] tv [0:5],
        input logic [31:0] tmpa_v,
        input logic [15:0] tmp_sel_v,
        input logic [31:0] meip,
        input logic [31:0] next_eip_raw,
        input logic        cs32_now,
        input logic [31:0] cr0_v
    );
        logic [31:0] gv;
        begin
            gv   = g[gidx];
            if (is_gpr) begin
                if (is_hi8)                read_src_a_fn = {24'd0, gv[15:8]};
                else if (sz_enc == 2'd0)   read_src_a_fn = {24'd0, gv[7:0]};
                else if (sz_enc == 2'd1)   read_src_a_fn = {16'd0, gv[15:0]};
                else                       read_src_a_fn = gv;
            end else begin
                case (rcode)
                    REG_NONE, REG_ZERO: read_src_a_fn = 32'd0;
                    REG_ONES:           read_src_a_fn = 32'hFFFF_FFFF;
                    REG_MEM_VAL:        read_src_a_fn = mem_val;
                    REG_MAR_SREG,
                    REG_ES, REG_CS, REG_SS, REG_DS,
                    REG_FS, REG_GS, REG_TR, REG_LDTR:
                                        read_src_a_fn = {16'd0, sreg_sel_v};
                    REG_T0, REG_T1, REG_T2, REG_T3:
                                        read_src_a_fn = tv[2'(rcode - REG_T0)];
                    REG_TMPA:           read_src_a_fn = tmpa_v;
                    REG_TMP_SEL:        read_src_a_fn = {16'd0, tmp_sel_v};
                    REG_IMM_MAR:        read_src_a_fn = m.imm;
                    REG_IMM_MAR2:       read_src_a_fn = {16'd0, m.imm2};
                    REG_IMM_UOP:        read_src_a_fn = {{17{imm15[14]}}, imm15};
                    REG_NEXT_EIP:       read_src_a_fn = (cs32_now || sz_enc == 2'd2)
                                                      ? next_eip_raw : {16'd0, next_eip_raw[15:0]};
                    REG_MACRO_EIP:      read_src_a_fn = meip;
                    REG_OSZ_BYTES:      read_src_a_fn = m.osz32 ? 32'd4 : 32'd2;
                    REG_CR0:            read_src_a_fn = cr0_v | 32'h0000_0010;
                    default:            read_src_a_fn = 32'd0;
                endcase
            end
        end
    endfunction

    function automatic logic [31:0] read_src_b_fn(
        input logic        is_gpr,
        input logic [2:0]  gidx,
        input logic        is_hi8,
        input logic [1:0]  sz_enc,
        input logic [5:0]  rcode,
        input logic [31:0] mem_val,
        input logic [14:0] imm15,
        input z486_mar_t  m,
        input logic [31:0] g [0:7],
        input logic [31:0] tv [0:5],
        input logic [31:0] next_eip_raw,
        input logic        cs32_now,
        input logic        efl_df
    );
        logic [31:0] gv, el_b;
        begin
            gv = g[gidx];
            if (is_gpr) begin
                if (is_hi8)                read_src_b_fn = {24'd0, gv[15:8]};
                else if (sz_enc == 2'd0)   read_src_b_fn = {24'd0, gv[7:0]};
                else if (sz_enc == 2'd1)   read_src_b_fn = {16'd0, gv[15:0]};
                else                       read_src_b_fn = gv;
            end else begin
                case (rcode)
                    REG_NONE, REG_ZERO: read_src_b_fn = 32'd0;
                    REG_ONES:           read_src_b_fn = 32'hFFFF_FFFF;
                    REG_MEM_VAL:        read_src_b_fn = mem_val;
                    REG_T0:             read_src_b_fn = tv[0];
                    REG_T1:             read_src_b_fn = tv[1];
                    REG_IMM_MAR:        read_src_b_fn = m.imm;
                    REG_IMM_UOP:        read_src_b_fn = {{17{imm15[14]}}, imm15};
                    REG_NEXT_EIP:       read_src_b_fn = (cs32_now || sz_enc == 2'd2)
                                                      ? next_eip_raw : {16'd0, next_eip_raw[15:0]};
                    REG_OSZ_BYTES:      read_src_b_fn = m.osz32 ? 32'd4 : 32'd2;
                    REG_ASZ_STRIDE: begin
                        el_b          = !m.opcode[0] ? 32'd1 : (m.osz32 ? 32'd4 : 32'd2);
                        read_src_b_fn = efl_df ? (32'd0 - el_b) : el_b;
                    end
                    default:            read_src_b_fn = 32'd0;
                endcase
            end
        end
    endfunction
    // synthesis translate_on

    function automatic logic eval_cc4_fn(input logic [31:0] f, input logic [3:0] cc4);
        logic cf, pf, zf, sf, of_f;
        begin
            cf   = f[EFL_BIT_CF];
            pf   = f[EFL_BIT_PF];
            zf   = f[EFL_BIT_ZF];
            sf   = f[EFL_BIT_SF];
            of_f = f[EFL_BIT_OF];
            case (cc4)
                4'h0: eval_cc4_fn = of_f;
                4'h1: eval_cc4_fn = !of_f;
                4'h2: eval_cc4_fn = cf;
                4'h3: eval_cc4_fn = !cf;
                4'h4: eval_cc4_fn = zf;
                4'h5: eval_cc4_fn = !zf;
                4'h6: eval_cc4_fn = cf || zf;
                4'h7: eval_cc4_fn = !cf && !zf;
                4'h8: eval_cc4_fn = sf;
                4'h9: eval_cc4_fn = !sf;
                4'hA: eval_cc4_fn = pf;
                4'hB: eval_cc4_fn = !pf;
                4'hC: eval_cc4_fn = (sf != of_f);
                4'hD: eval_cc4_fn = (sf == of_f);
                4'hE: eval_cc4_fn = zf || (sf != of_f);
                4'hF: eval_cc4_fn = !zf && (sf == of_f);
            endcase
        end
    endfunction

    function automatic logic eval_ucond_fn(
        input logic [4:0]  ucond,
        input logic [31:0] f,
        input logic        pe_v,
        input logic        vm_v,
        input logic [1:0]  cpl_v,
        input z486_mar_t  m,
        input logic        ss_db,
        input logic        ecx_zero_v,
        input logic [31:0] t0_v,
        input logic        palt_v,
        input logic        palt2_v,
        input logic        irq_ev_v
    );
        logic [1:0]  iopl;
        begin
            iopl    = f[13:12];
            case (ucond)
                UCOND_MAR_CC:    eval_ucond_fn = eval_cc4_fn(f, m.opcode[3:0]);
                UCOND_Z:         eval_ucond_fn = f[EFL_BIT_ZF];
                UCOND_NZ:        eval_ucond_fn = !f[EFL_BIT_ZF];
                UCOND_C:         eval_ucond_fn = f[EFL_BIT_CF];
                UCOND_NC:        eval_ucond_fn = !f[EFL_BIT_CF];
                UCOND_S:         eval_ucond_fn = f[EFL_BIT_SF];
                UCOND_NS:        eval_ucond_fn = !f[EFL_BIT_SF];
                UCOND_O:         eval_ucond_fn = f[EFL_BIT_OF];
                UCOND_NO:        eval_ucond_fn = !f[EFL_BIT_OF];
                UCOND_PE:        eval_ucond_fn = pe_v;
                UCOND_RM:        eval_ucond_fn = !pe_v;
                UCOND_VM:        eval_ucond_fn = vm_v;
                UCOND_NVM:       eval_ucond_fn = !vm_v;
                UCOND_CPL0:      eval_ucond_fn = (cpl_v == 2'd0) && !vm_v;
                UCOND_NCPL0:     eval_ucond_fn = (cpl_v != 2'd0) || vm_v;
                UCOND_IOPL_OK:   eval_ucond_fn = vm_v ? (iopl == 2'd3) : (!pe_v || (cpl_v <= iopl));
                UCOND_OSZ32:     eval_ucond_fn = m.osz32;
                UCOND_ASZ32:     eval_ucond_fn = m.asz32;
                UCOND_SASZ32:    eval_ucond_fn = ss_db;
                UCOND_ECX_Z:     eval_ucond_fn = ecx_zero_v;
                UCOND_ECX_NZ:    eval_ucond_fn = !ecx_zero_v;
                UCOND_T0_Z:      eval_ucond_fn = (t0_v == 32'd0);
                UCOND_T0_NZ:     eval_ucond_fn = (t0_v != 32'd0);
                UCOND_T0_NEG:    eval_ucond_fn = t0_v[31];
                UCOND_T0_BIT0:   eval_ucond_fn = t0_v[0];
                UCOND_PROT_ALT:  eval_ucond_fn = palt_v;
                UCOND_PROT_ALT2: eval_ucond_fn = palt2_v;
                UCOND_REP_F3:    eval_ucond_fn = (m.rep_pfx == 2'd3);
                UCOND_REP_CONT:  eval_ucond_fn = !ecx_zero_v && !irq_ev_v;
                UCOND_REP_STOP:  eval_ucond_fn = ecx_zero_v ||
                                                 ((m.rep_pfx == 2'd2) ? f[EFL_BIT_ZF] : !f[EFL_BIT_ZF]);
                UCOND_IRQ_PEND:  eval_ucond_fn = irq_ev_v;
                UCOND_ALWAYS:    eval_ucond_fn = 1'b1;
                default:         eval_ucond_fn = 1'b0;
            endcase
        end
    endfunction

    function automatic logic [3:0] dbg_exec_match_fn(
        input logic [31:0] fetch_lin,
        input logic [31:0] dr_a [0:3],
        input logic [31:0] dr7_v
    );
        logic [3:0] m;
        begin
            m = 4'd0;
            for (int n = 0; n < 4; n++) begin
                logic [1:0] rw, dlen;
                logic [3:0] fbe, rbe;
                rw   = dr7_v[(16 + 4*n) +: 2];
                dlen = dr7_v[(18 + 4*n) +: 2];
                if (rw == 2'd0 && (fetch_lin[31:2] == dr_a[n][31:2])) begin
                    fbe = 4'd1 << fetch_lin[1:0];
                    rbe = (dlen == 2'd0) ? (4'd1 << dr_a[n][1:0]) :
                          (dlen == 2'd1) ? (dr_a[n][1] ? 4'hC : 4'h3) : 4'hF;
                    if ((fbe & rbe) != 4'd0) m[n] = 1'b1;
                end
            end
            dbg_exec_match_fn = m;
        end
    endfunction

    // Predecode effective ALU op at D2->EX / MSROM->EX (eliminates OP_MAR_ALU fo=214 cone in EX!)
    function automatic logic [5:0] resolve_eff_op_fn(input logic [5:0] op_in, input z486_mar_t m);
        logic [2:0] alu3;
        begin
            if (op_in == OP_CMPXCHG_STEP) begin
                resolve_eff_op_fn = OP_CMP;
            end else if (op_in == OP_MAR_ALU) begin
                alu3 = (m.opcode[7] && m.has_modrm) ? m.reg_f : m.opcode[5:3];
                case (alu3)
                    3'd0: resolve_eff_op_fn = OP_ADD;
                    3'd1: resolve_eff_op_fn = OP_OR;
                    3'd2: resolve_eff_op_fn = OP_ADC;
                    3'd3: resolve_eff_op_fn = OP_SBB;
                    3'd4: resolve_eff_op_fn = OP_AND;
                    3'd5: resolve_eff_op_fn = OP_SUB;
                    3'd6: resolve_eff_op_fn = OP_XOR;
                    3'd7: resolve_eff_op_fn = OP_CMP;
                endcase
            end else begin
                resolve_eff_op_fn = op_in;
            end
        end
    endfunction

    // Single-cycle ALU/Bit/Convert Core (lazy ZF/SF/PF via upd_szp_o -> fres_r cuts 32b NOR & 8b XOR off EX!)
    function automatic void alu_core_fn(
        input  logic [5:0]  eff_op,
        input  logic        is_sub,
        input  logic        use_cf,
        input  logic [1:0]  sz_enc,
        input  logic [31:0] a_in,
        input  logic [31:0] b_in,
        input  logic [4:0]  bt_idx_in,
        input  logic [2:0]  fctl,
        input  logic [31:0] efl_in,
        output logic [31:0] res_o,
        output logic [31:0] efl_o,
        output logic        upd_szp_o
    );
        logic [31:0] wm, ua, ub, a_term, b_term, r, f;
        logic [32:0] full;
        logic        is_b8, is_b16, is_neg, cin, cin_term, msb_a, msb_b, msb_a_e, msb_b_e, msb_r, cf_o, of_o, af_o, upd_szp;
        begin
            is_b8   = (sz_enc == 2'd0);
            is_b16  = (sz_enc == 2'd1);
            is_neg  = (eff_op == OP_NEG);
            upd_szp = 1'b0;

            wm = is_b8 ? 32'h0000_00FF : (is_b16 ? 32'h0000_FFFF : 32'hFFFF_FFFF);
            ua = a_in & wm;
            ub = b_in & wm;
            r  = 32'd0;
            f  = efl_in;

            case (eff_op)
                OP_NOP: r = 32'd0;
                OP_MOV: r = ua;

                OP_ADD, OP_ADC, OP_INC, OP_XADD_ALU,
                OP_SUB, OP_CMP, OP_SBB, OP_DEC, OP_NEG: begin
                    // Never swap ua into ub for OP_NEG (keeps cur_src_a off b_term -> Add4 critical path!)
                    if (eff_op == OP_INC || eff_op == OP_DEC) begin
                        ub = 32'd1;
                    end
                    cin      = use_cf ? efl_in[EFL_BIT_CF] : 1'b0;
                    a_term   = is_neg ? ~ua : ua;
                    b_term   = is_neg ? 32'd0 : (is_sub ? ~ub : ub);
                    cin_term = is_neg ? 1'b1  : (is_sub ? ~cin : cin);
                    full     = {1'b0, a_term} + {1'b0, b_term} + {32'd0, cin_term};
                    r        = full[31:0] & wm;
                    if (fctl != FLG_NONE) begin
                        msb_a   = is_b8 ? ua[7] : (is_b16 ? ua[15] : ua[31]);
                        msb_b   = is_b8 ? ub[7] : (is_b16 ? ub[15] : ub[31]);
                        msb_a_e = is_neg ? 1'b0  : msb_a;
                        msb_b_e = is_neg ? msb_a : msb_b;
                        msb_r   = is_b8 ? full[7] : (is_b16 ? full[15] : full[31]);
                        cf_o    = is_sub ? ~full[32]
                                         : (is_b8 ? full[8] : (is_b16 ? full[16] : full[32]));
                        af_o    = ua[4] ^ (is_neg ? 1'b0 : ub[4]) ^ full[4];
                        of_o    = ((msb_a_e ^ msb_b_e) == is_sub) & (msb_a_e ^ msb_r);
                        upd_szp = 1'b1;
                        f[EFL_BIT_AF] = af_o;
                        f[EFL_BIT_OF] = of_o;
                        if (fctl == FLG_ARITH || is_neg) f[EFL_BIT_CF] = cf_o;
                    end
                end

                OP_OR, OP_AND, OP_TEST, OP_XOR: begin
                    case (eff_op)
                        OP_OR:   r = (ua | ub) & wm;
                        OP_XOR:  r = (ua ^ ub) & wm;
                        default: r = (ua & ub) & wm;
                    endcase
                    if (fctl != FLG_NONE) begin
                        upd_szp       = 1'b1;
                        f[EFL_BIT_CF] = 1'b0;
                        f[EFL_BIT_OF] = 1'b0;
                        f[EFL_BIT_AF] = 1'b0;
                    end
                end

                OP_NOT:       r = (~a_in) & wm;
                OP_BT, OP_BTS, OP_BTR, OP_BTC: begin
                    logic [4:0]  bt_idx;
                    logic [31:0] bt_mask;
                    bt_idx        = is_b16 ? {1'b0, bt_idx_in[3:0]} : bt_idx_in;
                    bt_mask       = 32'd1 << bt_idx;
                    f[EFL_BIT_CF] = ua[bt_idx];
                    case (eff_op)
                        OP_BTS:  r = (ua | bt_mask) & wm;
                        OP_BTR:  r = (ua & ~bt_mask) & wm;
                        OP_BTC:  r = (ua ^ bt_mask) & wm;
                        default: r = ua;
                    endcase
                end
                OP_MOVZX8:    r = {24'd0, a_in[7:0]};
                OP_MOVSX8:    r = {{24{a_in[7]}}, a_in[7:0]} & wm;
                OP_MOVZX16:   r = {16'd0, a_in[15:0]};
                OP_MOVSX16:   r = {{16{a_in[15]}}, a_in[15:0]} & wm;
                OP_CBW_CWDE:  r = is_b16 ? {16'd0, {8{a_in[7]}}, a_in[7:0]}
                                         : {{16{a_in[15]}}, a_in[15:0]};
                OP_BSWAP:     r = {a_in[7:0], a_in[15:8], a_in[23:16], a_in[31:24]};

                default: r = 32'd0;
            endcase

            res_o     = r;
            efl_o     = f;
            upd_szp_o = upd_szp;
        end
    endfunction

    function automatic void bsf_bsr_fn(
        input  logic        is_bsr,
        input  logic [1:0]  sz_enc,
        input  logic [31:0] a_in,
        input  logic [31:0] efl_in,
        output logic [31:0] res_o,
        output logic [31:0] efl_o,
        output logic        sup_wb_o
    );
        logic [31:0] wm, ua, bs_in;
        logic [4:0]  bpos;
        begin
            wm   = (sz_enc == 2'd0) ? 32'h0000_00FF : ((sz_enc == 2'd1) ? 32'h0000_FFFF : 32'hFFFF_FFFF);
            ua   = a_in & wm;
            efl_o = efl_in;
            for (int k = 0; k < 32; k++) begin
                bs_in[k] = is_bsr ? ua[31 - k] : ua[k];
            end
            bpos = 5'd0;
            for (int k = 31; k >= 0; k--) begin
                if (bs_in[k]) bpos = k[4:0];
            end
            if (ua == 32'd0) begin
                efl_o[EFL_BIT_ZF] = 1'b1;
                sup_wb_o          = 1'b1;
                res_o             = 32'd0;
            end else begin
                efl_o[EFL_BIT_ZF] = 1'b0;
                sup_wb_o          = 1'b0;
                res_o             = is_bsr ? {27'd0, 5'd31 - bpos} : {27'd0, bpos};
            end
        end
    endfunction

    // Combinational BCD ops (DAA, DAS, AAA, AAS, AAD; AAM uses 8-cycle EX_AAM_DIV)
    function automatic void bcd_comb_fn(
        input  logic [14:0] sub,
        input  logic [31:0] ax_in,
        input  logic [31:0] base_in,
        input  logic [31:0] efl_in,
        output logic [31:0] res_o,
        output logic [31:0] efl_o
    );
        logic [7:0]  al, ah, adj8, r8, p8;
        logic        af, cf, lo_adj, hi_adj, lo_c, cond, of8;
        logic [15:0] sum16;
        logic [8:0]  add9;
        logic [4:0]  nib5;
        begin
            al    = ax_in[7:0];
            ah    = ax_in[15:8];
            af    = efl_in[EFL_BIT_AF];
            cf    = efl_in[EFL_BIT_CF];
            efl_o = efl_in;
            res_o = {16'd0, ax_in[15:0]};

            case (sub)
                BCD_DAA: begin
                    lo_adj = (al[3:0] > 4'd9) || af;
                    hi_adj = (al > 8'h99) || cf;
                    lo_c   = lo_adj && (al > 8'hF9);
                    adj8   = (lo_adj ? 8'h06 : 8'h00) | (hi_adj ? 8'h60 : 8'h00);
                    r8     = al + adj8;
                    efl_o[EFL_BIT_SF] = r8[7];
                    efl_o[EFL_BIT_ZF] = (r8 == 8'd0);
                    efl_o[EFL_BIT_PF] = ~(^r8);
                    efl_o[EFL_BIT_AF] = lo_adj;
                    efl_o[EFL_BIT_CF] = hi_adj || lo_c;
                    efl_o[EFL_BIT_OF] = 1'b0;
                    res_o             = {24'd0, r8};
                end
                BCD_DAS: begin
                    lo_adj = (al[3:0] > 4'd9) || af;
                    hi_adj = (al > 8'h99) || cf;
                    lo_c   = lo_adj && (al < 8'h06);
                    adj8   = (lo_adj ? 8'h06 : 8'h00) | (hi_adj ? 8'h60 : 8'h00);
                    r8     = al - adj8;
                    efl_o[EFL_BIT_SF] = r8[7];
                    efl_o[EFL_BIT_ZF] = (r8 == 8'd0);
                    efl_o[EFL_BIT_PF] = ~(^r8);
                    efl_o[EFL_BIT_AF] = lo_adj;
                    efl_o[EFL_BIT_CF] = hi_adj || lo_c;
                    efl_o[EFL_BIT_OF] = 1'b0;
                    res_o             = {24'd0, r8};
                end
                BCD_AAA: begin
                    cond  = (al[3:0] > 4'd9) || af;
                    sum16 = ax_in[15:0] + (cond ? 16'h0106 : 16'h0000);
                    adj8  = cond ? 8'h06 : 8'h00;
                    r8    = al + adj8;
                    of8   = (~(al[7] ^ adj8[7])) & (al[7] ^ r8[7]);
                    efl_o[EFL_BIT_AF] = cond;
                    efl_o[EFL_BIT_CF] = cond;
                    efl_o[EFL_BIT_OF] = of8;
                    res_o             = {16'd0, sum16 & 16'hFF0F};
                end
                BCD_AAS: begin
                    cond  = (al[3:0] > 4'd9) || af;
                    sum16 = ax_in[15:0] - (cond ? 16'h0106 : 16'h0000);
                    adj8  = cond ? 8'h06 : 8'h00;
                    r8    = al - adj8;
                    of8   = (al[7] ^ adj8[7]) & (al[7] ^ r8[7]);
                    efl_o[EFL_BIT_AF] = cond;
                    efl_o[EFL_BIT_CF] = cond;
                    efl_o[EFL_BIT_OF] = of8;
                    res_o             = {16'd0, sum16 & 16'hFF0F};
                end
                BCD_AAD: begin
                    (* multstyle = "dsp" *) logic [15:0] aad_p16;
                    aad_p16 = ah * base_in[7:0];
                    p8      = aad_p16[7:0];
                    add9    = {1'b0, al} + {1'b0, p8};
                    r8     = add9[7:0];
                    nib5   = {1'b0, al[3:0]} + {1'b0, p8[3:0]};
                    of8    = (~(al[7] ^ p8[7])) & (al[7] ^ r8[7]);
                    efl_o[EFL_BIT_SF] = r8[7];
                    efl_o[EFL_BIT_ZF] = (r8 == 8'd0);
                    efl_o[EFL_BIT_PF] = ~(^r8);
                    efl_o[EFL_BIT_CF] = add9[8];
                    efl_o[EFL_BIT_AF] = nib5[4];
                    efl_o[EFL_BIT_OF] = of8;
                    res_o             = {24'd0, r8};
                end
                default: ;
            endcase
        end
    endfunction

    // =========================================================================
    // D2 1-Entry Fall-Through Skid Buffer (`iq_*`) & Decode-Time Fault Priority
    // Breaks all combinational EX -> D1/ROM/PF stall paths (d2_ready = 2 FFs!)
    // =========================================================================
    wire [79:0] d2_uop_raw_in    = d2_mar.grp_valid ? disp_grp_uop  : disp_op_uop;
    wire [5:0]  d2_disp_attr_in  = d2_mar.grp_valid ? disp_grp_attr : disp_op_attr;
    wire [2:0]  d2_rep_slot_in   = d2_mar.grp_valid ? 3'd0          : disp_op_rep;
    z486_uop_t d2_uop_in;
    assign      d2_uop_in        = z486_uop_t'(d2_uop_raw_in);
    wire        d2_is_rep_str_in = (d2_mar.rep_pfx != 2'd0) && ((d2_disp_attr_in & DISP_FLAG_REP_STR) != 6'd0);
    wire        d2_is_msrom_in   = d2_uop_raw_in[79] || d2_is_rep_str_in;

    (* maxfan = 12 *) reg skid_valid;
    z486_mar_t    skid_mar;
    z486_ea_ctl_t skid_ea_ctl;
    reg  [2:0]  skid_fast_amode;
    reg         skid_fast_is_push;
    reg         skid_fast_is_leave;
    reg         skid_fast_is_pop_mem;
    reg         skid_fast_uses_vipt;
    reg         skid_fast_uses_addr;
    reg         skid_fast_is_br_op;
    reg  [31:0] skid_macro_eip;
    reg  [1:0]  skid_fetch_fkind;
    reg  [31:0] skid_fetch_pflin;
    reg  [2:0]  skid_fetch_pfcode;
    reg         skid_pred_taken;
    reg  [1:0]  skid_pred_ctr;
    reg  [11:0] skid_pred_pht_idx;
    reg  [31:0] skid_pred_tgt;
    reg  [1:0]  skid_rsb_sp;
    reg  [2:0]  skid_rsb_cnt;
    reg  [79:0] skid_uop_raw;
    reg  [5:0]  skid_disp_attr;
    reg  [2:0]  skid_rep_slot;
    reg         skid_is_rep_str;
    reg         skid_is_msrom;
    reg  [7:0]  skid_addr_gmask;

    assign d2_ready = !skid_valid || !d2_valid;

    wire        iq_valid        = (skid_valid || d2_valid) && !ex_flush_v_r;
    z486_mar_t    iq_mar;
    z486_ea_ctl_t iq_ea_ctl;
    assign      iq_mar          = skid_valid ? skid_mar          : d2_mar;
    assign      iq_ea_ctl       = skid_valid ? skid_ea_ctl       : d2_ea_ctl_in;
    wire [2:0]  iq_fast_amode   = skid_valid ? skid_fast_amode   : d2_fast_amode_in;
    wire        iq_fast_is_push    = skid_valid ? skid_fast_is_push    : d2_fast_is_push_in;
    wire        iq_fast_is_leave   = skid_valid ? skid_fast_is_leave   : d2_fast_is_leave_in;
    wire        iq_fast_is_pop_mem = skid_valid ? skid_fast_is_pop_mem : d2_fast_is_pop_mem_in;
    wire        iq_fast_uses_vipt  = skid_valid ? skid_fast_uses_vipt  : d2_fast_uses_vipt_in;
    wire        iq_fast_uses_addr  = skid_valid ? skid_fast_uses_addr  : d2_fast_uses_addr_in;
    wire        iq_fast_is_br_op   = skid_valid ? skid_fast_is_br_op   : d2_fast_is_br_op_in;
    wire [31:0] iq_macro_eip    = skid_valid ? skid_macro_eip    : d2_macro_eip;
    wire [1:0]  iq_fetch_fkind  = skid_valid ? skid_fetch_fkind  : d2_fetch_fkind;
    wire [31:0] iq_fetch_pflin  = skid_valid ? skid_fetch_pflin  : d2_fetch_pflin;
    wire [2:0]  iq_fetch_pfcode = skid_valid ? skid_fetch_pfcode : d2_fetch_pfcode;
    wire        iq_pred_taken   = skid_valid ? skid_pred_taken   : d2_pred_taken;
    wire [1:0]  iq_pred_ctr     = skid_valid ? skid_pred_ctr     : d2_pred_ctr;
    wire [11:0] iq_pred_pht_idx = skid_valid ? skid_pred_pht_idx : d2_pred_pht_idx;
    wire [31:0] iq_pred_tgt     = skid_valid ? skid_pred_tgt     : d2_pred_tgt;
    wire [1:0]  iq_rsb_sp       = skid_valid ? skid_rsb_sp       : d2_rsb_sp;
    wire [2:0]  iq_rsb_cnt      = skid_valid ? skid_rsb_cnt      : d2_rsb_cnt;
    wire [79:0] iq_uop_raw      = skid_valid ? skid_uop_raw      : d2_uop_raw_in;
    wire [5:0]  iq_disp_attr    = skid_valid ? skid_disp_attr    : d2_disp_attr_in;
    wire [2:0]  iq_rep_slot     = skid_valid ? skid_rep_slot     : d2_rep_slot_in;

    wire        iq_is_rep_str   = skid_valid ? skid_is_rep_str   : d2_is_rep_str_in;
    wire        iq_is_msrom     = skid_valid ? skid_is_msrom     : d2_is_msrom_in;
    z486_uop_t iq_uop;
    assign iq_uop = z486_uop_t'(iq_uop_raw);

    logic [10:0] iq_msrom_entry;
    always_comb begin
        if (iq_is_rep_str) begin
            case (iq_rep_slot)
                3'd1:    iq_msrom_entry = ENTRY_REP_INS;
                3'd2:    iq_msrom_entry = ENTRY_REP_OUTS;
                3'd3:    iq_msrom_entry = ENTRY_REP_MOVS;
                3'd4:    iq_msrom_entry = ENTRY_REP_CMPS;
                3'd5:    iq_msrom_entry = ENTRY_REP_STOS;
                3'd6:    iq_msrom_entry = ENTRY_REP_LODS;
                3'd7:    iq_msrom_entry = ENTRY_REP_SCAS;
                default: iq_msrom_entry = !pe ? iq_uop_raw[32:22] : (vm ? iq_uop_raw[10:0] : iq_uop_raw[21:11]);
            endcase
        end else begin
            iq_msrom_entry = !pe ? iq_uop_raw[32:22] : (vm ? iq_uop_raw[10:0] : iq_uop_raw[21:11]);
        end
    end

    // Hardware instruction breakpoint check (486 PRM Ch. 11):
    // When DR7[7:0]!=0 & !RF, EX_IDLE registers CS.base+iq_macro_eip then dbg_exec_match_fn into bp_chk_hit_r
    // so neither Add0 nor DR0..3 comparators sit on the EX_IDLE -> ag_to_e_fire -> ex_state critical path!
    wire       dr7_any_en_now = (DR7[7:0] != 8'd0);
    wire       bp_chk_req     = dr7_any_en_now && !EFLAGS[EFL_BIT_RF];
    wire       bp_chk_ok      = !bp_chk_req || bp_chk_done_r;
    wire [3:0] dr7_en_bits    = { |DR7[7:6], |DR7[5:4], |DR7[3:2], |DR7[1:0] };
    wire [3:0] iq_bp_hit_m    = bp_chk_done_r ? bp_chk_hit_r : 4'd0;
    wire       iq_bp_fault    = bp_chk_done_r && (bp_chk_hit_r != 4'd0);

    // Fetch & Decode Fault Priority: #DB(exec) -> #PF/#GP(fetch) -> >15B #GP -> #UD -> LOCK #UD -> PM_ONLY #UD -> CPL0 #GP(0)
    // Split non-BP faults so ex_can_chain_d2 never depends on segs[CS].base + iq_macro_eip / DR0..3 comparators!
    logic        iq_non_bp_fault;
    wire         iq_any_fault = iq_bp_fault || iq_non_bp_fault;
    logic [7:0]  iq_fault_vec;
    logic        iq_fault_herr;
    logic [15:0] iq_fault_err;
    logic        iq_fault_cr2_we;
    logic [31:0] iq_fault_cr2_val;
    always_comb begin
        iq_non_bp_fault  = 1'b0;
        iq_fault_vec     = 8'd0;
        iq_fault_herr    = 1'b0;
        iq_fault_err     = 16'd0;
        iq_fault_cr2_we  = 1'b0;
        iq_fault_cr2_val = 32'd0;
        if (iq_fetch_fkind == 2'd2) begin
            iq_non_bp_fault  = 1'b1;
            iq_fault_vec     = 8'd14;
            iq_fault_herr    = 1'b1;
            iq_fault_err     = {13'd0, iq_fetch_pfcode};
            iq_fault_cr2_we  = 1'b1;
            iq_fault_cr2_val = iq_fetch_pflin;
        end else if (iq_fetch_fkind == 2'd1) begin
            iq_non_bp_fault  = 1'b1;
            iq_fault_vec     = 8'd13;
            iq_fault_herr    = 1'b1;
        end else if ((iq_disp_attr & DISP_FLAG_UD) != 6'd0) begin
            iq_non_bp_fault  = 1'b1;
            iq_fault_vec     = 8'd6;
        end else if (iq_mar.lock_pfx && ((iq_disp_attr & DISP_FLAG_LOCK_OK) == 6'd0)) begin
            iq_non_bp_fault  = 1'b1;
            iq_fault_vec     = 8'd6;
        end else if (((iq_disp_attr & DISP_FLAG_PM_ONLY) != 6'd0) && (!pe || vm)) begin
            iq_non_bp_fault  = 1'b1;
            iq_fault_vec     = 8'd6;
        end else if (((iq_disp_attr & DISP_FLAG_CPL0) != 6'd0) && pe && (cpl != 2'd0 || vm)) begin
            iq_non_bp_fault  = 1'b1;
            iq_fault_vec     = 8'd13;
            iq_fault_herr    = 1'b1;
        end
        if (iq_bp_fault) begin
            iq_fault_vec     = 8'd1;
            iq_fault_herr    = 1'b0;
            iq_fault_err     = 16'd0;
            iq_fault_cr2_we  = 1'b0;
            iq_fault_cr2_val = 32'd0;
        end
    end

    // =========================================================================
    // Address & Hazard Helper Functions (D2 -> EX1 Pre-Registration & 0-AGI)
    // =========================================================================
    function automatic logic uop_uses_vipt_fn(input z486_uop_t u);
        begin
            uop_uses_vipt_fn =
                (u.mem_op == MEM_LOAD)        || (u.mem_op == MEM_POP)         ||
                (u.mem_op == MEM_LOAD_ZEXT8)  || (u.mem_op == MEM_LOAD_SEXT8)  ||
                (u.mem_op == MEM_LOAD_ZEXT16) || (u.mem_op == MEM_LOAD_SEXT16) ||
                (u.mem_op == MEM_LOAD_SYS)    || (u.mem_op == MEM_STORE)       ||
                (u.mem_op == MEM_PUSH)        || (u.mem_op == MEM_STORE_SYS)   ||
                (u.mem_op == MEM_RMW)         ||
                (u.op == OP_X87_DISPATCH && u.imm15 == X87_PREP_STORE);
        end
    endfunction

    function automatic logic uop_has_mem_addr_fn(input z486_uop_t u);
        begin
            uop_has_mem_addr_fn =
                ((u.mem_op != MEM_NONE) && (u.mem_op != MEM_IO_RD) && (u.mem_op != MEM_IO_WR)) ||
                (u.op == OP_X87_DISPATCH) || (u.op == OP_LEA) || (u.op == OP_EA_CALC) || (u.op == OP_BT_EA);
        end
    endfunction

    function automatic void calc_uop_addr_fn(
        input  z486_uop_t    u,
        input  z486_mar_t    m,
        input  z486_ea_ctl_t ea_ctl,
        input  logic [2:0]    amode_fast,
        input  logic [2:0]    seg_sel_fast,
        input  logic [2:0]    ms_seg_sel,
        input  logic          is_push_fast,
        input  logic          is_leave_fast,
        input  logic          is_pop_mem_fast,
        input  logic [31:0]   g [0:7],
        input  logic [31:0]   fast_esi,
        input  logic [31:0]   fast_edi,
        input  logic          ix_m_hit,
        input  logic          ix_e_hit,
        input  logic          bs_m_hit,
        input  logic          bs_e_hit,
        input  logic [31:0]   m_fwd_val,
        input  logic [31:0]   e_fwd_val,
        input  z486_seg_t    s [0:7],
        input  logic [31:0]   tmpa_v,
        input  logic [31:0]   ss_base_plus_sp,
        input  logic signed [5:0] e_sp_delta_in,
        input  logic signed [5:0] m_sp_delta_in,
        output logic          slin_o,
        output logic [2:0]    sidx_o,
        output logic [31:0]   off_o,
        output logic [31:0]   lin_o,
        output logic [31:0]   ea_lin32_o,
        output logic          use_fast_lin32_o,
        output logic [31:0]   lin_alt_o,
        output logic [31:0]   ea_off_o,
        output logic          adv_esi_o,
        output logic          adv_edi_o
    );
        logic        s32, use_fast_lin32, use_fast_lin16, use_stk_lin32, use_stk_lin_lo, is_pop_mem, tmpa_slin;
        logic [2:0]  def_sidx, tmpa_sidx;
        logic [31:0] def_base, tmpa_base, ea_off32, ea_off_raw, ea_ix_v, ea_bs_v;
        logic [31:0] ea_lin32_fast, ea_lin16_hi, sp_raw, stk_off, stk_lin32;
        logic [31:0] leave_off, esi_off, edi_off, bx_v, al_v, bxal_off;
        logic [31:0] other_base, other_off, other_lin;
        logic signed [5:0] push_bytes_s, mp_stk_d, stk_d, mp_ea_d, ea_sp_d_s;
        begin
            // Pre-compute ALL candidate offsets & linear addresses strictly from pure FFs
            // (ZERO u_disp_op_rom / sz_mode / seg_sel / opcode decode before ANY adder!)
            s32               = s[ZSEG_SS].flags[7];
            is_pop_mem        = is_pop_mem_fast;
            push_bytes_s      = m.osz32 ? 6'sd4 : 6'sd2;
            mp_ea_d           = is_pop_mem   ? (m_sp_delta_in + push_bytes_s) : m_sp_delta_in;
            ea_sp_d_s         = e_sp_delta_in + mp_ea_d;
            def_sidx          = m.eff_data_seg;
            def_base          = s[def_sidx].base;
            resolve_seg_fn(m, seg_sel_fast, slin_o, sidx_o);
            resolve_seg_fn(m, ms_seg_sel, tmpa_slin, tmpa_sidx);
            tmpa_base         = tmpa_slin ? 32'd0 : s[tmpa_sidx].base;

            // Re-associated 1-level late CSA: reduce early FF terms (m.disp + esp_lin32 + def_base) IN PARALLEL
            // with late GPR/forward/scale (ea_bs_v, ea_ix_v), leaving ONLY ONE 3:2 CSA before Add51!
            // Keep is_pop_mem out of eb_lin (POP [m] uses ADDR_STACK, never ea_lin32_fast).
            begin
                logic        use_esp_ix, use_esp_bs, pop16_wrap;
                logic        ix_en_eff, bs_en_eff;
                logic        ix_use_m, ix_use_e, ix_use_g;
                logic        bs_use_m, bs_use_e, bs_use_g;
                logic signed [5:0] e_sp_s, m_sp_s;
                logic [31:0] ea_ix_sel, esp_d32_raw, esp_d32;
                logic [31:0] e_sp32, m_sp32, esp_ls, esp_lc, esp_lin_eff, g_lin_ix, g_lin_bs;
                logic [31:0] disp_esp, disp_base, ea_ix_lin_sel, ea_ix_lin_v, ea_bs_lin_v;
                logic [31:0] so, co, ls3, lc3;
                ix_en_eff         = !m.moffs && ea_ctl.ix_en;
                bs_en_eff         = !m.moffs && ea_ctl.bs_en;
                use_esp_ix        = ix_en_eff && (ea_ctl.ix_idx == 3'd4);
                use_esp_bs        = bs_en_eff && (ea_ctl.bs_idx == 3'd4);
                pop16_wrap        = (&g[4][15:2]) && (m.osz32 || g[4][1]);
                esp_d32_raw       = s32 ? {{26{ea_sp_d_s[5]}}, ea_sp_d_s}
                                        : (is_pop_mem ? (pop16_wrap ? ({26'd0, push_bytes_s} - 32'h0001_0000) : {26'd0, push_bytes_s}) : 32'd0);
                esp_d32           = use_esp_ix ? (esp_d32_raw << ea_ctl.sc) : (use_esp_bs ? esp_d32_raw : 32'd0);
                disp_esp          = m.disp + esp_d32;

                // Parallel pure-FF `disp_base` + 3:2 CSA `esp_lin_eff` (cuts serial Add48 -> Add49 -> Add51 off m_valid_r -> vipt_probe_lin_r!)
                e_sp_s            = e_sp_delta_in;
                m_sp_s            = m_sp_delta_in;
                e_sp32            = {{26{e_sp_s[5]}}, e_sp_s};
                m_sp32            = {{26{m_sp_s[5]}}, m_sp_s};
                esp_ls            = g[4] ^ e_sp32 ^ m_sp32;
                esp_lc            = ((g[4] & e_sp32) | (g[4] & m_sp32) | (e_sp32 & m_sp32)) << 1;
                esp_lin_eff       = s32 ? (esp_ls + esp_lc) : g[4];
                disp_base         = m.disp + def_base;

                // Fold ix_en_eff / bs_en_eff into the 1-LUT forward mux so `ea_ix_sel << ea_ctl.sc` fits in ONE 6-LUT!
                ix_use_m          = ix_en_eff &&  ix_m_hit;
                ix_use_e          = ix_en_eff && !ix_m_hit &&  ix_e_hit;
                ix_use_g          = ix_en_eff && !ix_m_hit && !ix_e_hit;
                bs_use_m          = bs_en_eff &&  bs_m_hit;
                bs_use_e          = bs_en_eff && !bs_m_hit &&  bs_e_hit;
                bs_use_g          = bs_en_eff && !bs_m_hit && !bs_e_hit;
                ea_ix_sel         = ix_use_m ? m_fwd_val : ix_use_e ? e_fwd_val : (ix_use_g ? g[ea_ctl.ix_idx] : 32'd0);
                ea_ix_v           = ea_ix_sel << ea_ctl.sc;
                ea_bs_v           = bs_use_m ? m_fwd_val : bs_use_e ? e_fwd_val : (bs_use_g ? g[ea_ctl.bs_idx] : 32'd0);
                so                = disp_esp ^ ea_bs_v ^ ea_ix_v;
                co                = ((disp_esp & ea_bs_v) | (disp_esp & ea_ix_v) | (ea_bs_v & ea_ix_v)) << 1;
                ea_off32          = so + co;
                // Keep m_fwd_val/e_fwd_val (`mem_val_r`) at 1 LUT before ShiftLeft12 (esp_lin_eff only replaces g[4]!)
                g_lin_ix          = (ea_ctl.ix_idx == 3'd4) ? esp_lin_eff : g[ea_ctl.ix_idx];
                g_lin_bs          = (ea_ctl.bs_idx == 3'd4) ? esp_lin_eff : g[ea_ctl.bs_idx];
                ea_ix_lin_sel     = ix_use_m ? m_fwd_val : ix_use_e ? e_fwd_val : (ix_use_g ? g_lin_ix : 32'd0);
                ea_ix_lin_v       = ea_ix_lin_sel << ea_ctl.sc;
                ea_bs_lin_v       = bs_use_m ? m_fwd_val : bs_use_e ? e_fwd_val : (bs_use_g ? g_lin_bs : 32'd0);
                ls3               = disp_base ^ ea_bs_lin_v ^ ea_ix_lin_v;
                lc3               = ((disp_base & ea_bs_lin_v) | (disp_base & ea_ix_lin_v) | (ea_bs_lin_v & ea_ix_lin_v)) << 1;
                ea_lin32_fast     = ls3 + lc3;
            end

            // Unified 16-bit & 32-bit EA: z486_predecode_ea_ctl fills bs/ix for BOTH modes!
            // ea_off32[15:0] == 16b offset, ea_lin32_fast[11:0] == 16b VIPT set index (cuts ~180 ALMs + 2 adders!).
            ea_off_raw    = m.asz32 ? (m.moffs ? m.disp : ea_off32) : {16'd0, ea_off32[15:0]};
            ea_off_o      = ea_off_raw;

            // Stack PUSH / POP / LEAVE: fold push_bytes_s with pure-FF m_sp_delta_in BEFORE e_sp_delta_in!
            // Also: bits [11:0] of (SS.base + (SP + stk_d)[15:0]) == stk_lin32[11:0] for BOTH 32b & 16b stacks,
            // so use_stk_lin_lo cuts serial Add53 -> Mux -> Add56 completely off d2_vipt_lin[11:0]!
            mp_stk_d     = is_push_fast ? (m_sp_delta_in - push_bytes_s) : m_sp_delta_in;
            stk_d        = e_sp_delta_in + mp_stk_d;
            sp_raw       = g[4] + {{26{stk_d[5]}}, stk_d};
            stk_off      = s32 ? sp_raw : {16'd0, sp_raw[15:0]};
            stk_lin32    = ss_base_plus_sp + {{26{stk_d[5]}}, stk_d};
            leave_off    = s32 ? g[5] : {16'd0, g[5][15:0]};

            // String & XLAT offsets (all non-EA32/non-STK32 linear adds share ONE other_base + other_off adder)
            esi_off  = m.asz32 ? fast_esi : {16'd0, fast_esi[15:0]};
            edi_off  = m.asz32 ? fast_edi : {16'd0, fast_edi[15:0]};
            bx_v     = m.asz32 ? g[3] : {16'd0, g[3][15:0]};
            al_v     = {24'd0, g[0][7:0]};
            bxal_off = m.asz32 ? (bx_v + al_v) : {16'd0, 16'(bx_v + al_v)};

            off_o          = 32'd0;
            other_base     = def_base;
            other_off      = 32'd0;
            use_fast_lin32 = 1'b0;
            use_fast_lin16 = 1'b0;
            use_stk_lin32  = 1'b0;
            use_stk_lin_lo = 1'b0;
            adv_esi_o      = 1'b0;
            adv_edi_o      = 1'b0;

            // Driven by pure-FF amode_fast/is_leave_fast; keep ea_off16_val & stk_off strictly OFF d2_vipt_lin[11:0]!
            case (amode_fast)
                ADDR_EA: begin
                    off_o          = ea_off_raw;
                    other_base     = 32'd0;
                    other_off      = 32'd0;
                    use_fast_lin32 = m.asz32;
                    use_fast_lin16 = !m.asz32;
                end
                ADDR_STACK: begin
                    slin_o     = 1'b0;
                    sidx_o     = ZSEG_SS;
                    other_base = s[ZSEG_SS].base;
                    if (is_leave_fast) begin
                        off_o     = leave_off;
                        other_off = leave_off;
                    end else begin
                        off_o          = stk_off;
                        other_off      = stk_off;
                        use_stk_lin32  = s32;
                        use_stk_lin_lo = 1'b1;
                    end
                end
                ADDR_TMPA: begin
                    off_o      = tmpa_v;
                    other_base = tmpa_base;
                    other_off  = tmpa_v;
                end
                ADDR_ESI: begin
                    off_o      = esi_off;
                    other_base = def_base;
                    other_off  = esi_off;
                    adv_esi_o  = (u.mem_op != MEM_NONE) && (u.mem_op != MEM_IO_RD) && (u.mem_op != MEM_IO_WR);
                end
                ADDR_EDI: begin
                    slin_o     = 1'b0;
                    sidx_o     = ZSEG_ES;
                    off_o      = edi_off;
                    other_base = s[ZSEG_ES].base;
                    other_off  = edi_off;
                    adv_edi_o  = (u.mem_op != MEM_NONE) && (u.mem_op != MEM_IO_RD) && (u.mem_op != MEM_IO_WR);
                end
                ADDR_EBX_AL: begin
                    off_o      = bxal_off;
                    other_base = def_base;
                    other_off  = bxal_off;
                end
                default: begin
                    off_o      = 32'd0;
                    other_base = 32'd0;
                    other_off  = 32'd0;
                end
            endcase
            other_lin    = other_base + other_off;
            ea_lin16_hi  = def_base + {16'd0, ea_off32[15:0]};
            ea_lin32_o       = ea_lin32_fast;
            use_fast_lin32_o = use_fast_lin32;
            lin_alt_o[31:12] = use_stk_lin32  ? stk_lin32[31:12]   :
                               use_fast_lin16 ? ea_lin16_hi[31:12] :
                                                other_lin[31:12];
            lin_alt_o[11:0]  = use_stk_lin_lo ? stk_lin32[11:0]    :
                               use_fast_lin16 ? ea_lin32_fast[11:0]:
                                                other_lin[11:0];
            lin_o            = use_fast_lin32 ? ea_lin32_fast      : lin_alt_o;
        end
    endfunction

    function automatic logic [7:0] uop_addr_gpr_mask_core_fn(
        input z486_mar_t    m,
        input z486_ea_ctl_t ea_ctl,
        input logic [2:0]   amode_fast,
        input logic         is_leave_fast,
        input logic         is_pop_ea_fast,
        input logic         uses_addr_fast
    );
        logic [7:0] msk, ea_msk;
        begin
            msk    = 8'd0;
            ea_msk = 8'd0;
            if (!m.moffs) begin
                if (ea_ctl.bs_en) ea_msk = ea_msk | (8'd1 << ea_ctl.bs_idx);
                if (ea_ctl.ix_en) ea_msk = ea_msk | (8'd1 << ea_ctl.ix_idx);
            end
            if (uses_addr_fast) begin
                case (amode_fast)
                    ADDR_EA:     msk = ea_msk;
                    ADDR_STACK:  msk = is_leave_fast ? 8'h20 : (is_pop_ea_fast ? (8'h10 | ea_msk) : 8'h10);
                    ADDR_ESI:    msk = 8'h40;
                    ADDR_EDI:    msk = 8'h80;
                    ADDR_EBX_AL: msk = 8'h09;
                    default:     msk = 8'd0;
                endcase
            end
            uop_addr_gpr_mask_core_fn = msk;
        end
    endfunction

    function automatic logic [7:0] uop_addr_gpr_mask_fn(
        input z486_uop_t    u,
        input z486_mar_t    m,
        input z486_ea_ctl_t ea_ctl,
        input logic [2:0]   amode_fast,
        input logic         is_leave_fast
    );
        logic is_ea_op, is_pop_ea, uses_addr;
        begin
            is_ea_op  = ((u.op == OP_X87_DISPATCH) && (m.mod != 2'd3)) ||
                        (u.op == OP_LEA) || (u.op == OP_EA_CALC) || (u.op == OP_BT_EA);
            is_pop_ea = (u.mem_op == MEM_POP) && (u.sec_op == SEC_ST_EDI);
            uses_addr = ((u.mem_op != MEM_NONE) && (u.mem_op != MEM_IO_RD) && (u.mem_op != MEM_IO_WR)) || is_ea_op;
            uop_addr_gpr_mask_fn = uop_addr_gpr_mask_core_fn(m, ea_ctl, amode_fast, is_leave_fast, is_pop_ea, uses_addr);
        end
    endfunction

    function automatic logic [7:0] reg_code_gpr_mask_fn(
        input logic [5:0] rc,
        input logic       is_b8,
        input z486_mar_t m
    );
        logic [2:0] idx_rm, idx_rg, idx_op;
        begin
            idx_rm = is_b8 ? {1'b0, m.rm[1:0]}     : m.rm;
            idx_rg = is_b8 ? {1'b0, m.reg_f[1:0]}  : m.reg_f;
            idx_op = is_b8 ? {1'b0, m.opcode[1:0]} : m.opcode[2:0];
            case (rc)
                REG_EAX, REG_ECX, REG_EDX, REG_EBX,
                REG_ESP, REG_EBP, REG_ESI, REG_EDI:
                             reg_code_gpr_mask_fn = 8'd1 << 3'(rc - REG_EAX);
                REG_AH, REG_CH, REG_DH, REG_BH:
                             reg_code_gpr_mask_fn = 8'd1 << {1'b0, 2'(rc - REG_AH)};
                REG_MAR_RM:  reg_code_gpr_mask_fn = 8'd1 << idx_rm;
                REG_MAR_REG: reg_code_gpr_mask_fn = 8'd1 << idx_rg;
                REG_MAR_OP:  reg_code_gpr_mask_fn = 8'd1 << idx_op;
                REG_MAR_ACC: reg_code_gpr_mask_fn = 8'h01;
                default:     reg_code_gpr_mask_fn = 8'd0;
            endcase
        end
    endfunction

    function automatic logic [7:0] uop_wb_non_ptr_mask_fn(input z486_uop_t u, input z486_mar_t m);
        logic [7:0] msk;
        logic       is_b8;
        begin
            msk   = 8'd0;
            is_b8 = (u.sz_mode == SZ_8) || ((u.sz_mode == SZ_MAR) && !m.opcode[0]);
            if (u.mem_op != MEM_RMW && u.dst != REG_NONE) begin
                msk = msk | reg_code_gpr_mask_fn(u.dst, is_b8, m);
            end
            if (u.sec_op == SEC_XCHG_REG) begin
                msk = msk | reg_code_gpr_mask_fn(REG_MAR_REG, is_b8, m) |
                            reg_code_gpr_mask_fn(u.src_a, is_b8, m);
            end
            if (u.op == OP_CMPXCHG_STEP) begin
                msk = msk | 8'h01;
            end
            if (u.op == OP_LOOP || u.sec_op == SEC_DEC_ECX || (u.sec_op == SEC_ST_EDI && u.mem_op != MEM_POP)) begin
                msk = msk | 8'h02;
            end
            if (u.op == OP_LEAVE || u.sec_op == SEC_ESP_ADD_IMM) begin
                msk = msk | 8'h10;
            end
            if ((u.op == OP_MUL || u.op == OP_IMUL) && (u.dst == REG_EAX) && !u.imm15[0] && !is_b8) begin
                msk = msk | 8'h04; // 1-op MUL/IMUL writes EDX high product
            end
            uop_wb_non_ptr_mask_fn = msk;
        end
    endfunction

    function automatic logic uop_is_latch_wb_fn(
        input z486_uop_t u,
        input logic      cs_lim_max,
        input logic      cs_lim_ge64k,
        input logic      osz32
    );
        logic is_only_st;
        begin
            is_only_st = (u.mem_op == MEM_STORE) || (u.mem_op == MEM_PUSH) || (u.mem_op == MEM_STORE_SYS);
            uop_is_latch_wb_fn =
                (u.op == OP_BSF) || (u.op == OP_BSR) ||
                (u.op == OP_CMPXCHG_STEP) ||
                (u.op == OP_BCD && u.imm15 != BCD_AAM) ||
                (u.op == OP_JMP_NEAR_ABS) ||
                (u.op == OP_CALL_NEAR_ABS) ||
                (u.op == OP_RET_NEAR && !(cs_lim_max || (!osz32 && cs_lim_ge64k))) ||
                (u.op == OP_LOOP) ||
                (u.op == OP_BOUND) ||
                (u.op == OP_BT_EA) ||
                (u.op == OP_FLAGS_CTL && (u.imm15 == FCTL_LAHF || u.imm15 == FCTL_PUSHF_BUILD ||
                                          u.imm15 == FCTL_CLI  || u.imm15 == FCTL_STI ||
                                          u.imm15 == FCTL_POPF_COMMIT)) ||
                (u.op == OP_DTBL_OP && (u.imm15 != DTBL_LGDT) && (u.imm15 != DTBL_LIDT)) ||
                (u.op == OP_SYS_OP) ||
                (u.op == OP_EVENT_OP) ||
                (u.flow_op == FLOW_JCC && u.flag_ctl != FLG_NONE && u.ucond != UCOND_REP_CONT) ||
                ((is_only_st || (u.mem_op == MEM_RMW)) && (u.op != OP_MOV) && (u.op != OP_CALL_REL) && (u.op != OP_SETCC)) ||
                (u.op == OP_CWD_CDQ) ||
                (!u.eu_sel[1] && ((u.dst >= REG_T1 && u.dst <= REG_TMP_SEL) ||
                                  (u.dst == REG_DESC_LO) || (u.dst == REG_DESC_HI)));
        end
    endfunction

    // =========================================================================
    // Current EX Uop Classification & Clean Registered Operand Cone
    // =========================================================================
    wire [3:0] cur_bytes     = ex_bytes_r;
    wire [3:0] cur_rep_bytes = rep_dw2_r ? 4'd4 : cur_bytes;
    wire       cur_stack32   = segs[ZSEG_SS].flags[7];

    wire       cur_is_load_mem = ex_is_load_mem_r;
    wire       cur_is_store_mem= ex_is_store_mem_r;
    wire       cur_is_only_st  = (ex_uop.mem_op == MEM_STORE) || (ex_uop.mem_op == MEM_PUSH) ||
                                 (ex_uop.mem_op == MEM_STORE_SYS);
    wire       cur_is_io_mem   = (ex_uop.mem_op == MEM_IO_RD) || (ex_uop.mem_op == MEM_IO_WR);
    wire       cur_is_rmw      = (ex_uop.mem_op == MEM_RMW);
    wire       cur_is_probe_w  = (ex_uop.mem_op == MEM_PROBE_W);
    wire       cur_is_sys_mem  = (ex_uop.mem_op == MEM_LOAD_SYS) || (ex_uop.mem_op == MEM_STORE_SYS);

    wire [3:0] cur_load_bytes  = (ex_uop.mem_op == MEM_LOAD_ZEXT8  || ex_uop.mem_op == MEM_LOAD_SEXT8)  ? 4'd1 :
                                 (ex_uop.mem_op == MEM_LOAD_ZEXT16 || ex_uop.mem_op == MEM_LOAD_SEXT16) ? 4'd2 :
                                 cur_bytes;

    // Pure-FF predecoded classifications (eliminates ex_uop.op -> cur_is_pm_op -> can_accept_d2_ctl -> ex_vipt_* 6.9ns cone!)
    wire       cur_is_fast_shift = ex_is_fast_shift_r;
    wire       cur_is_eu2_op     = ex_is_eu2_op_r;
    wire       cur_is_x87_op     = (ex_uop.op == OP_X87_DISPATCH) ||
                                   (ex_uop.op == OP_SYS_OP && ex_uop.imm15 == SYS_WAIT_FPU);
    wire       cur_is_pm_op      = ex_is_pm_op_r;
    wire       cur_is_aam_op     = (ex_uop.op == OP_BCD && ex_uop.imm15 == BCD_AAM);
    wire       cur_is_wbinvd     = (ex_uop.op == OP_SYS_OP && ex_uop.imm15 == SYS_WBINVD);
    wire       cur_is_latch_wb   = ex_is_latch_wb_r;
    wire       cur_is_multi_ex   = ex_is_multi_ex_r;

    // Zero-bubble direct x87 launch signals (pure-FF predecoded bits eliminate 4x 15-bit Equal57 comparators!)
    assign x87_fast_reg_is_pop   = ex_x87_is_pop_r;
    assign x87_fast_reg_fire     = (ex_state == EX_RUN) &&
                                   ((ex_x87_is_cmd_reg_r && x87_fast_reg_ready) ||
                                    (ex_x87_is_pop_r && x87_fast_pop_ready));
    wire   x87_fast_fnstsw_fire  = (ex_state == EX_RUN) && ex_x87_is_fnstsw_r && x87_fast_fnstsw_ready;
    assign x87_fast_m32_fire     = (ex_state == EX_EXEC_CORE) && ex_x87_is_m32_r && x87_fast_m32_ready;
    wire       cur_is_x87_prep_st = (ex_uop.op == OP_X87_DISPATCH) && (ex_uop.imm15 == X87_PREP_STORE);

    // 1-Cycle Pure VIPT Load Classification (pre-registered at D2->EX / MSROM->EX!)
    wire       cur_is_pure_load = ex_is_pure_load_r;

    // 2-Cycle Direct Load -> Secondary Store Fast Path (MOVS / REP MOVS / ENTER stack copy)
    wire       cur_is_load_to_sec = cur_is_load_mem && !cur_is_store_mem && !cur_is_multi_ex &&
                                    (ex_uop.flag_ctl == FLG_NONE) && (ex_uop.src_a == REG_MEM_VAL) &&
                                    (ex_uop.op == OP_MOV) &&
                                    ((ex_uop.sec_op == SEC_ST_EDI) || (ex_uop.sec_op == SEC_PUSH));

    // Pre-registered EX primary address (computed at D2->EX / MSROM->EX; zero EX1 EA/seg adder!)
    wire        cur_seg_lin = ex_seg_lin_r;
    wire [2:0]  cur_eff_seg = ex_eff_seg_r;
    wire [31:0] cur_mem_off = ex_mem_off_r;
    wire [31:0] cur_mem_lin = ex_mem_lin_r;
    wire        cur_adv_esi = ex_adv_esi_r;
    wire        cur_adv_edi = ex_adv_edi_r;

    // Pure EX_AUTH_RD 2-LUT-level formatter (pure-FF mmu_auth_rdata64 -> direct retire skipping EX_EXEC_CORE!)
    logic [31:0] auth_pure_val_c;
    always_comb begin
        logic [31:0] wm_a, rd_a;
        wm_a = (ex_sz_r == 2'd0) ? 32'h0000_00FF : ((ex_sz_r == 2'd1) ? 32'h0000_FFFF : 32'hFFFF_FFFF);
        rd_a = mmu_auth_rdata64[31:0];
        if (ex_uop.mem_op == MEM_LOAD_ZEXT8 || ex_uop.op == OP_MOVZX8) begin
            auth_pure_val_c = {24'd0, rd_a[7:0]};
        end else if (ex_uop.mem_op == MEM_LOAD_SEXT8 || ex_uop.op == OP_MOVSX8) begin
            auth_pure_val_c = {{24{rd_a[7]}}, rd_a[7:0]} & wm_a;
        end else if (ex_uop.mem_op == MEM_LOAD_ZEXT16 || ex_uop.op == OP_MOVZX16) begin
            auth_pure_val_c = {16'd0, rd_a[15:0]};
        end else if (ex_uop.mem_op == MEM_LOAD_SEXT16 || ex_uop.op == OP_MOVSX16) begin
            auth_pure_val_c = {{16{rd_a[15]}}, rd_a[15:0]} & wm_a;
        end else begin
            auth_pure_val_c = rd_a & wm_a;
        end
    end

    // Format memory value AT LATCH TIME into mem_val_r (eliminates ex_uop.mem_op -> cur_mem_val -> cur_src_a 2.3ns cone!)
    function automatic logic [31:0] fmt_mem_val_fn(
        input logic [31:0] raw_rd,
        input logic [3:0]  mem_op_v,
        input logic [1:0]  sz_v
    );
        begin
            case (mem_op_v)
                MEM_LOAD_ZEXT8:  fmt_mem_val_fn = {24'd0, raw_rd[7:0]};
                MEM_LOAD_SEXT8:  fmt_mem_val_fn = (sz_v == 2'd1)
                                                ? {16'd0, {8{raw_rd[7]}}, raw_rd[7:0]}
                                                : {{24{raw_rd[7]}}, raw_rd[7:0]};
                MEM_LOAD_ZEXT16: fmt_mem_val_fn = {16'd0, raw_rd[15:0]};
                MEM_LOAD_SEXT16: fmt_mem_val_fn = {{16{raw_rd[15]}}, raw_rd[15:0]};
                MEM_POP:         fmt_mem_val_fn = (sz_v == 2'd1) ? {16'd0, raw_rd[15:0]} : raw_rd;
                default:         fmt_mem_val_fn = raw_rd;
            endcase
        end
    endfunction
    wire [31:0] cur_mem_val = mem_val_r;

    // Shared Next-EIP & Pre-Registered Relative Branch Target (cuts 2x 32b adders + 2x 32b comparators off E!)
    wire [31:0] cur_next_eip_raw = ex_next_eip_raw_r;
    wire        cur_cs32_now     = segs[ZSEG_CS].flags[7] && !(pe && vm);
    wire [31:0] cur_next_eip     = (cur_cs32_now || (ex_sz_r == 2'd2))
                                 ? cur_next_eip_raw : {16'd0, cur_next_eip_raw[15:0]};
    wire [31:0] rel_br_tgt       = ex_rel_tgt_r;
    wire        rel_br_fault     = ex_rel_fault_r;

    // Direct EX GPR Operand Read (`8:1` mux directly off physical `gpr[]`)
    wire [31:0] ga_byp_w = gpr[ex_sa_idx_r];
    wire [31:0] gb_byp_w = gpr[ex_sb_idx_r];

    // Flat Pre-Decoded Source Operand Read: split fast alu_src_a (ZERO segs[].sel/CR0/EIP/tmp_sel/imm15!)
    // from full cur_src_a (used by OP_MOV/PUSH/SYS_OP AFTER Add4 -> cuts 2+ LUTs off 47 Add4->gpr/w_data_r paths!)
    logic [31:0] cur_src_a, alu_src_a, cur_src_b;
    wire   [4:0] cur_bt_idx = (ex_sb_sel_r == 2'd0) ? gb_byp_w[4:0] : ex_mar.imm[4:0];
    always_comb begin
        logic [31:0] ga_raw, ga_fmt, sa_other_c, sa_alu_other_c, gb_raw, gb_fmt, el_b;
        ga_raw = ga_byp_w;
        if (ex_sa_hi8_r)              ga_fmt = {24'd0, ga_raw[15:8]};
        else if (ex_sa_sz_r == 2'd0)  ga_fmt = {24'd0, ga_raw[7:0]};
        else if (ex_sa_sz_r == 2'd1)  ga_fmt = {16'd0, ga_raw[15:0]};
        else                          ga_fmt = ga_raw;

        case (ex_sa_sel_r)
            3'd2: begin
                case (ex_sa_sub_r)
                    3'd1:    sa_other_c = 32'hFFFF_FFFF;
                    3'd2:    sa_other_c = ex_mar.imm;
                    3'd3:    sa_other_c = {16'd0, ex_mar.imm2};
                    3'd4:    sa_other_c = {{17{ex_uop.imm15[14]}}, ex_uop.imm15};
                    3'd5:    sa_other_c = ex_mar.osz32 ? 32'd4 : 32'd2;
                    default: sa_other_c = 32'd0;
                endcase
            end
            3'd3:    sa_other_c = t[ex_sa_sub_r[1:0]];
            3'd4:    sa_other_c = {16'd0, segs[ex_sa_sidx_r].sel};
            3'd5:    sa_other_c = ex_sa_sub_r[0] ? {16'd0, tmp_sel} : tmpa;
            3'd6:    sa_other_c = ex_sa_sub_r[0] ? macro_eip
                                                 : ((cur_cs32_now || ex_sa_sz_r == 2'd2)
                                                    ? cur_next_eip_raw : {16'd0, cur_next_eip_raw[15:0]});
            default: sa_other_c = CR0 | 32'h0000_0010;
        endcase
        // Narrow ALU-only aux source (ONLY imm2/osz_bytes/0/t[0..1]/tmpa ever enter ALU ops!)
        if (ex_sa_sel_r == 3'd3)
            sa_alu_other_c = ex_sa_sub_r[0] ? t[1] : t[0];
        else if (ex_sa_sel_r == 3'd5)
            sa_alu_other_c = tmpa;
        else if (ex_sa_sub_r == 3'd3)
            sa_alu_other_c = {16'd0, ex_mar.imm2};
        else if (ex_sa_sub_r == 3'd5)
            sa_alu_other_c = ex_mar.osz32 ? 32'd4 : 32'd2;
        else
            sa_alu_other_c = 32'd0;

        cur_src_a = (ex_sa_sel_r == 3'd0) ? ga_fmt :
                    (ex_sa_sel_r == 3'd1) ? mem_val_r :
                                            sa_other_c;
        alu_src_a = (ex_sa_sel_r == 3'd0) ? ga_fmt :
                    (ex_sa_sel_r == 3'd1) ? mem_val_r :
                                            sa_alu_other_c;

        gb_raw = gb_byp_w;
        if (ex_sb_hi8_r)              gb_fmt = {24'd0, gb_raw[15:8]};
        else if (ex_sz_r == 2'd0)     gb_fmt = {24'd0, gb_raw[7:0]};
        else if (ex_sz_r == 2'd1)     gb_fmt = {16'd0, gb_raw[15:0]};
        else                          gb_fmt = gb_raw;

        el_b = !ex_mar.opcode[0] ? 32'd1 : (ex_mar.osz32 ? 32'd4 : 32'd2);
        case (ex_sb_sel_r)
            2'd0:    cur_src_b = gb_fmt;
            2'd1: begin
                case (ex_sb_sub_r)
                    3'd1:    cur_src_b = 32'hFFFF_FFFF;
                    3'd2:    cur_src_b = ex_mar.imm;
                    3'd3:    cur_src_b = {{17{ex_uop.imm15[14]}}, ex_uop.imm15};
                    3'd4:    cur_src_b = ex_mar.osz32 ? 32'd4 : 32'd2;
                    default: cur_src_b = 32'd0;
                endcase
            end
            2'd2:    cur_src_b = mem_val_r;
            default: begin
                case (ex_sb_sub_r[1:0])
                    2'd0:    cur_src_b = t[0];
                    2'd1:    cur_src_b = t[1];
                    2'd2:    cur_src_b = cur_next_eip;
                    default: cur_src_b = EFLAGS[EFL_BIT_DF] ? (32'd0 - el_b) : el_b;
                endcase
            end
        endcase
    end

    wire [31:0] ecx_dec32_w   = gm[1] - (rep_dw2_r ? 32'd2 : 32'd1);
    wire [31:0] ecx_dec_asz_w = ex_mar.asz32 ? ecx_dec32_w : {gm[1][31:16], ecx_dec32_w[15:0]};
    wire [31:0] esp_sub_w     = gm[4] - {28'd0, cur_bytes};

    wire ex_mar_cc_true = eval_cc4_fn(eflags_arch, ex_mar.opcode[3:0]);
    // Pure-FF 4-way target mux for OP_JMP_NEAR_ABS / OP_CALL_NEAR_ABS (cuts 6-bit ex_uop.src_a & segs[] off Family 7!)
    wire [31:0] abs_br_raw   = ex_sa_gpr_r  ? ga_byp_w  :
                               ex_sa_mem_r  ? mem_val_r :
                               ex_sa_meip_r ? macro_eip :
                                              t[0];
    wire [31:0] abs_br_tgt   = (ex_sz_r == 2'd1) ? {16'd0, abs_br_raw[15:0]} : abs_br_raw;
    wire        abs_br_fault = (abs_br_tgt > cs_limit);
    // Pure-FF RET target & limit check + 2-LUT balanced 32-bit target match (kills 6-LUT Equal451 -> EIP!)
    wire [31:0] ret_br_tgt_w   = mem_val_r;
    wire        ret_br_fault_w = (ret_br_tgt_w > cs_limit);
    (* keep *) wire [5:0] ret_pred_eq6_k = {
        (ret_br_tgt_w[31:30] == ex_pred_tgt[31:30]),
        (ret_br_tgt_w[29:24] == ex_pred_tgt[29:24]),
        (ret_br_tgt_w[23:18] == ex_pred_tgt[23:18]),
        (ret_br_tgt_w[17:12] == ex_pred_tgt[17:12]),
        (ret_br_tgt_w[11:6]  == ex_pred_tgt[11:6]),
        (ret_br_tgt_w[5:0]   == ex_pred_tgt[5:0])
    };
    wire ret_pred_eq_w = &ret_pred_eq6_k;

    // Dedicated 1-Cycle Fast 8/16/32-bit Register SHL/SHR/SAR/ROL/ROR & 16/32-bit SHLD/SHRD Datapath
    // Explicit 2-stage funnel shift (`(* keep *)` prevents fill_lo -> fill_hi cross-chip chain!).
    (* keep *) logic [31:0] fsh_hi_w, fsh_lo_w;
    logic [31:0] fast_sh_res_c, fast_sh_efl_c;
    logic        fast_sh_upd_szp_c;
    always_comb begin
        logic [31:0] wmask, val, s_in, rep32, sval32, res_rc1, res_sh, res;
        logic [4:0]  cnt, rcnt;
        logic [64:0] funnel_in;
        logic [36:0] sh_s1;
        logic [33:0] sh34;
        logic        is_shxd, is_rot, is_right, is_sar, sbit, cnt_zero, msb_res, msb1_res, cf, of_f;

        wmask    = (ex_sz_r == 2'd0) ? 32'h0000_00FF : ((ex_sz_r == 2'd1) ? 32'h0000_FFFF : 32'hFFFF_FFFF);
        val      = (ex_sa_hi8_r ? {24'd0, ga_byp_w[15:8]} : ga_byp_w) & wmask;
        s_in     = gb_byp_w & wmask;
        rep32    = (ex_sz_r == 2'd0) ? {4{val[7:0]}} : ((ex_sz_r == 2'd1) ? {2{val[15:0]}} : val);
        sbit     = (ex_sz_r == 2'd0) ? val[7]        : ((ex_sz_r == 2'd1) ? val[15]        : val[31]);
        sval32   = sbit ? (val | ~wmask) : val;

        is_shxd  = ex_fsh_shxd_r;
        is_rot   = ex_fsh_rot_r;
        is_right = ex_fsh_right_r;
        is_sar   = ex_fsh_sar_r;
        cnt      = ex_fsh_use_cl_r ? gm[1][4:0] : ex_fsh_imm_cnt_r;

        case (ex_fsh_hi_sel_r)
            3'd0:    fsh_hi_w = val;
            3'd1:    fsh_hi_w = rep32;
            3'd2:    fsh_hi_w = s_in;
            3'd3:    fsh_hi_w = {32{sbit}};
            default: fsh_hi_w = 32'd0;
        endcase
        case (ex_fsh_lo_sel_r)
            3'd0:    fsh_lo_w = val;
            3'd1:    fsh_lo_w = rep32;
            3'd2:    fsh_lo_w = sval32;
            3'd3:    fsh_lo_w = (ex_sz_r == 2'd1) ? {s_in[15:0], s_in[15:0]} : s_in;
            3'd4:    fsh_lo_w = (ex_sz_r == 2'd1) ? {s_in[15:0], val[15:0]}  : val;
            default: fsh_lo_w = 32'd0;
        endcase
        funnel_in = {fsh_hi_w, fsh_lo_w, 1'b0};
        rcnt      = is_right ? cnt : (5'd0 - cnt);
        sh_s1     = 37'(funnel_in >> {rcnt[4:2], 2'b00});
        sh34      = 34'(sh_s1 >> rcnt[1:0]);

        cnt_zero = (cnt == 5'd0);
        res_rc1  = is_right ? ((ex_sz_r == 2'd0) ? {24'd0, EFLAGS[EFL_BIT_CF], val[7:1]}  :
                               (ex_sz_r == 2'd1) ? {16'd0, EFLAGS[EFL_BIT_CF], val[15:1]} :
                                                   {EFLAGS[EFL_BIT_CF], val[31:1]})
                            : ({val[30:0], EFLAGS[EFL_BIT_CF]} & wmask);
        res_sh   = ex_fsh_rc1_r ? res_rc1 : val;
        // Single 1-LUT select after sh34 (pre-muxes rc1/cnt==0 in parallel with ShiftRight0->1!)
        res      = (!ex_fsh_rc1_r && !cnt_zero) ? (sh34[32:1] & wmask) : res_sh;
        msb_res  = (ex_sz_r == 2'd0) ? res[7] : ((ex_sz_r == 2'd1) ? res[15] : res[31]);
        msb1_res = (ex_sz_r == 2'd0) ? res[6] : ((ex_sz_r == 2'd1) ? res[14] : res[30]);
        if (ex_fsh_rc1_r) begin
            cf = is_right ? val[0] : sbit;
        end else if (is_rot) begin
            cf = !is_right ? res[0] : msb_res;
        end else if (!is_right) begin
            cf = (ex_sz_r == 2'd0) ? sh34[9] : ((ex_sz_r == 2'd1) ? sh34[17] : sh34[33]);
        end else begin
            cf = sh34[0];
        end

        if (cnt == 5'd1) begin
            if (is_shxd)     of_f = sbit ^ msb_res;
            else if (is_rot) of_f = !is_right ? (msb_res ^ cf) : (msb_res ^ msb1_res);
            else             of_f = !is_right ? (msb_res ^ cf) : (is_sar ? 1'b0 : sbit);
        end else begin
            of_f = EFLAGS[EFL_BIT_OF];
        end

        fast_sh_res_c     = res;
        fast_sh_upd_szp_c = 1'b0;
        if (cnt == 5'd0 || (is_shxd && ex_uop.flag_ctl == FLG_NONE)) begin
            fast_sh_efl_c = eflags_arch;
        end else if (is_rot) begin
            fast_sh_efl_c = (eflags_arch & ~32'h0000_0801) |
                            (cf   ? 32'h001 : 32'd0) |
                            (of_f ? 32'h800 : 32'd0);
        end else begin
            fast_sh_upd_szp_c = 1'b1;
            fast_sh_efl_c     = (eflags_arch & (is_shxd ? ~32'h0000_0801 : ~32'h0000_0811)) |
                                (cf   ? 32'h001 : 32'd0) |
                                (of_f ? 32'h800 : 32'd0);
        end
    end

    // Single Shared Combinational Core Datapath (BSF/BSR/BCD/CMPXCHG split to 2-cycle latch_* -> EX_PRI_WR!)
    logic [31:0] alu_res_c, alu_efl_c;
    logic        alu_upd_szp_c;
    logic [31:0] bsf_res_c, bsf_efl_c;
    logic        bsf_sup_wb_c;
    logic [31:0] bcd_res_c, bcd_efl_c;
    logic [31:0] latch_res_c, latch_efl_c;
    logic        latch_sup_wb_c, latch_cmpxchg_eax_c, latch_upd_szp_c;

    logic [31:0] core_res_c, core_efl_c, core_br_tgt_c;
    logic        core_sup_wb_c, core_upd_szp_c, core_br_res_c, core_br_tk_c, core_br_ind_c;
    logic        core_force_fl_c, core_hlt_next_c, core_do_fault_c;
    logic [7:0]  core_fvec_c;
    logic        core_fherr_c;
    logic        core_sti_inhibit_c;

    // Keep gpr[0][15:8] (AH) out of Mult0 DSP input register (AAD is cold; prevents gpr[0] from migrating to a DSP column!)
    (* keep *) wire [7:0] bcd_ah_k = (ex_uop.op == OP_BCD) ? gm[0][15:8] : 8'd0;

    always_comb begin
        logic [31:0] ea_v, bit_adj, wmask_v, acc_v;
        logic [1:0]  iopl_v;
        logic [2:0]  cidx, sidx_rm;
        logic signed [31:0] idx_s, lo_s, hi_s;
        bit_adj = 32'd0;
        wmask_v = 32'd0;
        iopl_v  = 2'd0;
        cidx    = 3'd0;
        sidx_rm = 3'd0;
        idx_s   = 32'sd0;
        lo_s    = 32'sd0;
        hi_s    = 32'sd0;

        acc_v = (ex_sz_r == 2'd0) ? {24'd0, gm[0][7:0]} :
                (ex_sz_r == 2'd1) ? {16'd0, gm[0][15:0]} : gm[0];
        // Single unified alu_core_fn instance driven by narrow alu_src_a (OP_CMPXCHG_STEP uses dedicated parallel cmp!)
        alu_core_fn(
            ex_eff_op_r, ex_alu_is_sub_r, ex_alu_use_cf_r, ex_sz_r,
            alu_src_a, cur_src_b,
            cur_bt_idx,
            ex_uop.flag_ctl,
            eflags_arch, alu_res_c, alu_efl_c, alu_upd_szp_c
        );
        bsf_bsr_fn((ex_uop.op == OP_BSR), ex_sz_r, alu_src_a, eflags_arch, bsf_res_c, bsf_efl_c, bsf_sup_wb_c);
        bcd_comb_fn(ex_uop.imm15, {16'd0, bcd_ah_k, gm[0][7:0]}, ex_mar.imm, eflags_arch, bcd_res_c, bcd_efl_c);

        core_res_c            = 32'd0;
        core_efl_c            = eflags_arch;
        core_sup_wb_c         = 1'b0;
        core_upd_szp_c        = 1'b0;
        core_br_res_c         = 1'b0;
        core_br_tk_c          = 1'b0;
        core_br_ind_c         = 1'b0;
        core_br_tgt_c         = 32'd0;
        core_force_fl_c       = 1'b0;
        core_hlt_next_c       = halted;
        core_do_fault_c       = 1'b0;
        core_fvec_c           = 8'd0;
        core_fherr_c          = 1'b0;
        core_sti_inhibit_c    = 1'b0;

        // Pre-registered EA from D2->EX / MSROM->EX (zero EX1 calc_ea_fn instance!)
        ea_v = cur_mem_off;

        case (ex_uop.op)
            OP_NOP: begin
                core_res_c = 32'd0;
            end
            OP_MOV: begin
                core_res_c = (ex_sz_r == 2'd0) ? {24'd0, cur_src_a[7:0]} :
                             (ex_sz_r == 2'd1) ? {16'd0, cur_src_a[15:0]} :
                                                 cur_src_a;
            end
            OP_ADD, OP_OR, OP_ADC, OP_SBB,
            OP_AND, OP_SUB, OP_XOR, OP_CMP, OP_MAR_ALU, OP_TEST,
            OP_INC, OP_DEC, OP_NOT, OP_NEG,
            OP_BT, OP_BTS, OP_BTR, OP_BTC,
            OP_MOVZX8, OP_MOVSX8, OP_MOVZX16, OP_MOVSX16,
            OP_CBW_CWDE, OP_BSWAP, OP_XADD_ALU: begin
                core_res_c     = alu_res_c;
                core_efl_c     = alu_efl_c;
                core_upd_szp_c = alu_upd_szp_c;
            end

            OP_CWD_CDQ: begin
                core_res_c   = (ex_sz_r == 2'd1) ? (cur_src_a[15] ? 32'h0000_FFFF : 32'd0)
                                                 : (cur_src_a[31] ? 32'hFFFF_FFFF : 32'd0);
            end

            OP_LEA, OP_EA_CALC: begin
                core_res_c   = ea_v;
            end

            OP_BT_EA: begin
                bit_adj    = (ex_sz_r == 2'd1)
                           ? ({{20{cur_src_a[15]}}, cur_src_a[15:4]} << 1)
                           : ({{5{cur_src_a[31]}}, cur_src_a[31:5]} << 2);
                core_res_c = ex_mar.asz32 ? (ea_v + bit_adj) : {16'd0, 16'(ea_v + bit_adj)};
            end

            OP_SETCC: begin
                core_res_c   = {31'd0, ex_mar_cc_true};
            end

            OP_BOUND: begin
                idx_s         = (ex_sz_r == 2'd1) ? {{16{cur_src_a[15]}}, cur_src_a[15:0]} : cur_src_a;
                lo_s          = (ex_sz_r == 2'd1) ? {{16{cur_src_b[15]}}, cur_src_b[15:0]} : cur_src_b;
                hi_s          = (ex_sz_r == 2'd1) ? {{16{t[1][15]}}, t[1][15:0]}           : t[1];
                core_sup_wb_c = 1'b1;
                if (idx_s < lo_s || idx_s > hi_s) begin
                    core_do_fault_c = 1'b1; core_fvec_c = 8'd5;
                end
            end

            OP_JCC_REL: begin
                core_br_res_c = 1'b1;
                core_br_tk_c  = ex_mar_cc_true;
                core_sup_wb_c = 1'b1;
                if (core_br_tk_c) begin
                    if (rel_br_fault) begin
                        core_do_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                    end else begin
                        core_br_tgt_c = rel_br_tgt;
                    end
                end
            end

            OP_JMP_REL: begin
                core_br_res_c = 1'b1;
                core_br_tk_c  = 1'b1;
                core_sup_wb_c = 1'b1;
                if (rel_br_fault) begin
                    core_do_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                end else begin
                    core_br_tgt_c = rel_br_tgt;
                end
            end

            OP_JMP_NEAR_ABS: begin
                core_br_res_c = 1'b1;
                core_br_tk_c  = 1'b1;
                core_br_ind_c = 1'b1;
                core_sup_wb_c = 1'b1;
                core_br_tgt_c = abs_br_tgt;
                if (abs_br_fault) begin
                    core_do_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                end
            end

            OP_CALL_REL: begin
                core_br_res_c = 1'b1;
                core_br_tk_c  = 1'b1;
                core_res_c    = (ex_sz_r == 2'd1) ? {16'd0, cur_next_eip[15:0]} : cur_next_eip;
                if (rel_br_fault) begin
                    core_do_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                end else begin
                    core_br_tgt_c = rel_br_tgt;
                end
            end

            OP_CALL_NEAR_ABS: begin
                core_br_res_c = 1'b1;
                core_br_tk_c  = 1'b1;
                core_br_ind_c = 1'b1;
                core_res_c    = (ex_sz_r == 2'd1) ? {16'd0, cur_next_eip[15:0]} : cur_next_eip;
                core_br_tgt_c = abs_br_tgt;
                if (abs_br_fault) begin
                    core_do_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                end
            end

            OP_RET_NEAR: begin
                core_br_res_c = 1'b1;
                core_br_tk_c  = 1'b1;
                core_br_ind_c = 1'b1;
                core_sup_wb_c = 1'b1;
                core_br_tgt_c = ret_br_tgt_w;
                if (ret_br_fault_w) begin
                    core_do_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                end
            end

            OP_LEAVE: begin
                core_res_c = cur_mem_val;
            end

            OP_LOOP: begin
                logic loop_nz_c;
                core_br_res_c = 1'b1;
                core_sup_wb_c = 1'b1;
                loop_nz_c     = !(ecx16_1_w && (!ex_mar.asz32 || ecxhi_z_w));
                if (ex_uop.imm15[1:0] == LOOP_JCXZ[1:0]) begin
                    core_br_tk_c = ecx16_z_w && (!ex_mar.asz32 || ecxhi_z_w);
                end else begin
                    if (ex_uop.imm15[1:0] == LOOP_PLAIN[1:0])  core_br_tk_c = loop_nz_c;
                    else if (ex_uop.imm15[1:0] == LOOP_Z[1:0]) core_br_tk_c = loop_nz_c && eflags_arch[EFL_BIT_ZF];
                    else                                       core_br_tk_c = loop_nz_c && !eflags_arch[EFL_BIT_ZF];
                    if (core_br_tk_c && rel_br_fault) begin
                        core_do_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                    end
                end
                if (!core_do_fault_c && core_br_tk_c) begin
                    if (rel_br_fault) begin
                        core_do_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                    end else begin
                        core_br_tgt_c = rel_br_tgt;
                    end
                end
            end

            OP_FLAGS_CTL: begin
                iopl_v        = EFLAGS[13:12];
                core_sup_wb_c = 1'b1;
                case (ex_uop.imm15[3:0])
                    FCTL_CLC[3:0]: core_efl_c[EFL_BIT_CF] = 1'b0;
                    FCTL_STC[3:0]: core_efl_c[EFL_BIT_CF] = 1'b1;
                    FCTL_CMC[3:0]: core_efl_c[EFL_BIT_CF] = ~EFLAGS[EFL_BIT_CF];
                    FCTL_CLD[3:0]: core_efl_c[EFL_BIT_DF] = 1'b0;
                    FCTL_STD[3:0]: core_efl_c[EFL_BIT_DF] = 1'b1;
                    FCTL_CLI[3:0]: begin
                        if (pe && (vm ? (iopl_v < 2'd3) : (cpl > iopl_v))) begin
                            core_do_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                        end else begin
                            core_efl_c[EFL_BIT_IF] = 1'b0;
                        end
                    end
                    FCTL_STI[3:0]: begin
                        if (pe && (vm ? (iopl_v < 2'd3) : (cpl > iopl_v))) begin
                            core_do_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                        end else begin
                            if (!EFLAGS[EFL_BIT_IF]) core_sti_inhibit_c = 1'b1;
                            core_efl_c[EFL_BIT_IF] = 1'b1;
                        end
                    end
                    FCTL_SAHF[3:0]: begin
                        core_efl_c = (eflags_arch & ~32'h0000_00D5) | ({24'd0, cur_src_a[15:8]} & 32'h0000_00D5) | EFL_FIXED;
                    end
                    FCTL_LAHF[3:0]: begin
                        core_sup_wb_c = 1'b0;
                        core_res_c    = {16'd0, (eflags_arch[7:0] & 8'hD5) | 8'h02, cur_src_a[7:0]};
                    end
                    FCTL_PUSHF_BUILD[3:0]: begin
                        if (vm && iopl_v < 2'd3) begin
                            core_do_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                        end else begin
                            core_sup_wb_c = 1'b0;
                            core_res_c    = (eflags_arch & 32'h0024_7FD5) | EFL_FIXED;
                            if (ex_sz_r == 2'd1) core_res_c = {16'd0, core_res_c[15:0]};
                        end
                    end
                    FCTL_POPF_COMMIT[3:0]: begin
                        if (vm && iopl_v < 2'd3) begin
                            core_do_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                        end else begin
                            wmask_v = 32'h0000_4DD5;
                            if (ex_sz_r == 2'd2) wmask_v = wmask_v | 32'h0025_0000;
                            if (!pe || (cpl == 2'd0 && !vm)) wmask_v = wmask_v | 32'h0000_3000;
                            if (!pe || (vm ? (iopl_v == 2'd3) : (cpl <= iopl_v))) wmask_v = wmask_v | 32'h0000_0200;
                            if (ex_sz_r == 2'd1) wmask_v = wmask_v & 32'h0000_FFFF;
                            core_efl_c = (eflags_arch & ~wmask_v) | (cur_src_a & wmask_v) | EFL_FIXED;
                        end
                    end
                    FCTL_IRET_COMMIT[3:0]: begin
                        wmask_v    = (ex_sz_r == 2'd2) ? (EFL_486_MASK & ~32'h0002_0000) : 32'h0000_7FD5;
                        if (vm) wmask_v = wmask_v & ~32'h0000_3000;
                        core_efl_c = (eflags_arch & ~wmask_v) | (cur_src_a & wmask_v) | EFL_FIXED;
                    end
                    default: ;
                endcase
            end

            OP_SEG_LOAD_RM: begin
                core_sup_wb_c = 1'b1;
                sidx_rm       = (ex_uop.dst >= REG_ES && ex_uop.dst <= REG_GS)
                              ? 3'(ex_uop.dst - REG_ES) : ex_mar.sreg_idx;
                if (!vm && sidx_rm == ZSEG_CS) core_force_fl_c = 1'b1;
            end

            OP_DTBL_OP: begin
                case (ex_uop.imm15[2:0])
                    DTBL_LGDT[2:0], DTBL_LIDT[2:0]: core_sup_wb_c = 1'b1;
                    DTBL_SGDT_LIM[2:0]:             core_res_c = {16'd0, gdtr_limit};
                    DTBL_SGDT_BAS[2:0]:             core_res_c = gdtr_base;
                    DTBL_SIDT_LIM[2:0]:             core_res_c = {16'd0, idtr_limit};
                    DTBL_SIDT_BAS[2:0]:             core_res_c = idtr_base;
                    default: ;
                endcase
            end

            OP_SYS_OP: begin
                cidx = ex_mar.reg_f;
                case (ex_uop.imm15[4:0])
                    SYS_MOV_FROM_CR[4:0]: begin
                        if (cidx == 3'd0)      core_res_c = CR0 | 32'h0000_0010;
                        else if (cidx == 3'd2) core_res_c = CR2;
                        else if (cidx == 3'd3) core_res_c = CR3;
                        else begin core_do_fault_c = 1'b1; core_fvec_c = 8'd6; end
                    end
                    SYS_MOV_TO_CR[4:0]: begin
                        core_sup_wb_c = 1'b1;
                        if (cidx == 3'd0) begin
                            if (cur_src_a[31] && !cur_src_a[0]) begin
                                core_do_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                            end else begin
                                core_force_fl_c = 1'b1;
                            end
                        end else if (cidx == 3'd2) begin
                            // CR2 write
                        end else if (cidx == 3'd3) begin
                            core_force_fl_c = 1'b1;
                        end else begin
                            core_do_fault_c = 1'b1; core_fvec_c = 8'd6;
                        end
                    end
                    SYS_MOV_FROM_DR[4:0]: begin
                        case (cidx)
                            3'd0, 3'd1, 3'd2, 3'd3: core_res_c = DR03[cidx[1:0]];
                            3'd4, 3'd6:             core_res_c = DR6;
                            default:                core_res_c = DR7;
                        endcase
                    end
                    SYS_MOV_TO_DR[4:0]: core_sup_wb_c = 1'b1;
                    SYS_MOV_FROM_TR[4:0]: begin
                        if (cidx < 3'd3) begin core_do_fault_c = 1'b1; core_fvec_c = 8'd6; end
                        else core_res_c = 32'd0;
                    end
                    SYS_MOV_TO_TR[4:0]: begin
                        core_sup_wb_c = 1'b1;
                        if (cidx < 3'd3) begin core_do_fault_c = 1'b1; core_fvec_c = 8'd6; end
                    end
                    SYS_LMSW[4:0]:   begin core_sup_wb_c = 1'b1; core_force_fl_c = 1'b1; end
                    SYS_CLTS[4:0]:   core_sup_wb_c = 1'b1;
                    SYS_INVLPG[4:0]: begin core_sup_wb_c = 1'b1; core_force_fl_c = 1'b1; end
                    SYS_INVD[4:0]:   begin core_sup_wb_c = 1'b1; core_force_fl_c = 1'b1; end
                    SYS_HLT[4:0]:    begin core_sup_wb_c = 1'b1; core_hlt_next_c = 1'b1; end
                    SYS_CPUID_EAX[4:0]: core_res_c = (t[0] == 32'd0) ? 32'h0000_0001 : ((ENABLE_X87 && !x87_off) ? 32'h0000_0410 : 32'h0000_0420);
                    SYS_CPUID_EBX[4:0]: core_res_c = (t[0] == 32'd0) ? 32'h756E_6547 : 32'h0000_0000;
                    SYS_CPUID_ECX[4:0]: core_res_c = (t[0] == 32'd0) ? 32'h6C65_746E : 32'h0000_0000;
                    SYS_CPUID_EDX[4:0]: core_res_c = (t[0] == 32'd0) ? 32'h4965_6E69 : ((ENABLE_X87 && !x87_off) ? 32'h0000_0001 : 32'h0000_0000);
                    default:    core_sup_wb_c = 1'b1;
                endcase
            end

            OP_EVENT_OP: begin
                core_sup_wb_c = 1'b1;
                if (ex_uop.imm15[3:0] == EVT_RAISE_UD[3:0]) begin
                    core_do_fault_c = 1'b1; core_fvec_c = 8'd6;
                end else if (ex_uop.imm15[3:0] == EVT_RAISE_GP0[3:0]) begin
                    core_do_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                end
            end

            default: ;
        endcase
    end

    wire [31:0] cur_mov_val_c = (ex_sz_r == 2'd0) ? {24'd0, cur_src_a[7:0]} :
                                (ex_sz_r == 2'd1) ? {16'd0, cur_src_a[15:0]} :
                                                    cur_src_a;
    // Shallow fast-result & fast-store muxes (OP_MOV bypasses Add4 completely!)
    wire [31:0] core_fast_res_c =
        cur_is_pure_load                                 ? mem_val_r :
        (ex_uop.op == OP_MOV)                            ? cur_mov_val_c :
        (ex_uop.op == OP_LEA || ex_uop.op == OP_EA_CALC) ? cur_mem_off :
        (ex_uop.op == OP_SETCC)                          ? {31'd0, ex_mar_cc_true} :
                                                           alu_res_c;

    wire [31:0] core_eff_store_c =
        (rep_dw2_r && (ex_uop.mem_op == MEM_STORE)) ? {cur_src_a[15:0], cur_src_a[15:0]} :
        (ex_uop.op == OP_MOV)      ? ((ex_uop.mem_op == MEM_RMW && ex_uop.sec_op == SEC_XCHG_REG) ? cur_src_b : cur_src_a) :
        (ex_uop.op == OP_CALL_REL || ex_uop.op == OP_CALL_NEAR_ABS) ? ((ex_sz_r == 2'd1) ? {16'd0, cur_next_eip[15:0]} : cur_next_eip) :
        (ex_uop.op == OP_SETCC)    ? {31'd0, ex_mar_cc_true} :
                                     alu_res_c;

    // ALU-free fast-store data (all ALU/RMW stores latch into pri_store_r via EX_PRI_WR -> cuts 6 logic levels off dcache w_data_r!)
    wire [31:0] fast_non_alu_wdata_c =
        (rep_dw2_r && (ex_uop.mem_op == MEM_STORE)) ? {cur_src_a[15:0], cur_src_a[15:0]} :
        (ex_uop.op == OP_CALL_REL) ? ((ex_sz_r == 2'd1) ? {16'd0, cur_next_eip[15:0]} : cur_next_eip) :
        (ex_uop.op == OP_SETCC)    ? {31'd0, ex_mar_cc_true} :
        ((ex_uop.mem_op == MEM_RMW) && (ex_uop.sec_op == SEC_XCHG_REG)) ? cur_src_b :
                                     cur_src_a;

    always_comb begin
        logic eq_l, cx_sf_l, cx_pf_l;
        eq_l            = 1'b0;
        cx_sf_l         = 1'b0;
        cx_pf_l         = 1'b0;
        latch_upd_szp_c = 1'b0;
        if (ex_uop.op == OP_BSF || ex_uop.op == OP_BSR) begin
            latch_res_c         = bsf_res_c;
            latch_efl_c         = bsf_efl_c;
            latch_sup_wb_c      = bsf_sup_wb_c;
            latch_cmpxchg_eax_c = 1'b0;
        end else if (ex_uop.op == OP_CMPXCHG_STEP) begin
            // Dedicated CMPXCHG compare/sub strictly in 2-cycle EX_PRI_WR (zero mux on 1-cycle Add4!)
            logic [31:0] cx_acc_w, cx_src_w;
            logic [32:0] cx_diff_w;
            logic        cx_acc_msb, cx_src_msb, cx_cf_l, cx_af_l, cx_of_l;
            cx_acc_w            = (ex_sz_r == 2'd0) ? {24'd0, gm[0][7:0]}      :
                                  (ex_sz_r == 2'd1) ? {16'd0, gm[0][15:0]}     : gm[0];
            cx_src_w            = (ex_sz_r == 2'd0) ? {24'd0, alu_src_a[7:0]}  :
                                  (ex_sz_r == 2'd1) ? {16'd0, alu_src_a[15:0]} : alu_src_a;
            cx_diff_w           = {1'b0, cx_acc_w} - {1'b0, cx_src_w};
            eq_l                = (cx_acc_w == cx_src_w);
            cx_acc_msb          = (ex_sz_r == 2'd0) ? cx_acc_w[7] : ((ex_sz_r == 2'd1) ? cx_acc_w[15] : cx_acc_w[31]);
            cx_src_msb          = (ex_sz_r == 2'd0) ? cx_src_w[7] : ((ex_sz_r == 2'd1) ? cx_src_w[15] : cx_src_w[31]);
            cx_sf_l             = (ex_sz_r == 2'd0) ? cx_diff_w[7] : ((ex_sz_r == 2'd1) ? cx_diff_w[15] : cx_diff_w[31]);
            cx_cf_l             = (ex_sz_r == 2'd0) ? cx_diff_w[8] : ((ex_sz_r == 2'd1) ? cx_diff_w[16] : cx_diff_w[32]);
            cx_af_l             = ((cx_acc_w ^ cx_src_w ^ cx_diff_w[31:0]) & 32'h10) != 32'd0;
            cx_of_l             = (cx_acc_msb ^ cx_src_msb) && (cx_acc_msb ^ cx_sf_l);
            cx_pf_l             = ~(^cx_diff_w[7:0]);
            latch_efl_c         = (eflags_arch & ~32'h0000_08D5) |
                                  (cx_cf_l ? 32'h001 : 32'd0) |
                                  (cx_pf_l ? 32'h004 : 32'd0) |
                                  (cx_af_l ? 32'h010 : 32'd0) |
                                  (eq_l    ? 32'h040 : 32'd0) |
                                  (cx_sf_l ? 32'h080 : 32'd0) |
                                  (cx_of_l ? 32'h800 : 32'd0);
            latch_cmpxchg_eax_c = !eq_l;
            if (ex_uop.mem_op == MEM_RMW) begin
                latch_res_c    = alu_src_a;
                latch_sup_wb_c = 1'b1;
            end else begin
                latch_res_c    = eq_l ? cur_src_b : alu_src_a;
                latch_sup_wb_c = !eq_l;
            end
        end else if (ex_uop.op == OP_BCD) begin
            latch_res_c         = bcd_res_c;
            latch_efl_c         = bcd_efl_c;
            latch_sup_wb_c      = 1'b0;
            latch_cmpxchg_eax_c = 1'b0;
        end else begin
            latch_res_c         = core_res_c;
            latch_efl_c         = core_efl_c;
            latch_sup_wb_c      = core_sup_wb_c;
            latch_cmpxchg_eax_c = 1'b0;
            latch_upd_szp_c     = core_upd_szp_c;
        end
    end

    wire [31:0] pri_store_w = ((ex_uop.op == OP_CMPXCHG_STEP) && !pri_cmpxchg_eax_r) ? cur_src_b : pri_res_r;

    // =========================================================================
    // EX-Owned Authoritative MMU Request Registers & VIPT/Auth Muxing
    // =========================================================================
    reg               ex_auth_req_r;
    z486_auth_kind_t ex_auth_kind_r;
    reg               ex_auth_sup_r;
    reg               ex_auth_seglin_r;
    reg  [2:0]        ex_auth_seg_r;
    reg  [31:0]       ex_auth_off_r;
    reg  [3:0]        ex_auth_bytes_r;
    reg  [31:0]       ex_auth_wdata_r;
    reg               ex_sec_is_second_r;
    reg  [1:0]        pm_wait_mode_r;
    reg               ex_need_cs_flush_r;

    // Secondary store linear address (SEC_PUSH / SEC_ST_EA [for MEM_POP+SEC_ST_EDI] / SEC_ST_EDI)
    wire        sec_is_st_ea_w  = (ex_uop.sec_op == SEC_ST_EDI) && (ex_uop.mem_op == MEM_POP);
    wire        sec_is_st_edi_w = (ex_uop.sec_op == SEC_ST_EDI) && (ex_uop.mem_op != MEM_POP);
    wire [31:0] sec_push_off = cur_stack32 ? esp_sub_w : {16'd0, esp_sub_w[15:0]};
    wire [31:0] sec_edi_off  = ex_mar.asz32 ? gm[7] : {16'd0, gm[7][15:0]};
    wire [31:0] sec_ea_off   = ex_dec_r.rel_tgt; // Precomputed in AG (reuses unused rel_tgt FF!)
    wire [2:0]  sec_seg      = (ex_uop.sec_op == SEC_PUSH) ? ZSEG_SS :
                               sec_is_st_ea_w              ? ex_mar.eff_data_seg : ZSEG_ES;
    wire [31:0] sec_off      = (ex_uop.sec_op == SEC_PUSH) ? sec_push_off :
                               sec_is_st_ea_w              ? sec_ea_off   : sec_edi_off;
    wire [31:0] sec_base     = (ex_uop.sec_op == SEC_PUSH) ? segs[ZSEG_SS].base :
                               sec_is_st_ea_w              ? segs[ex_mar.eff_data_seg].base : segs[ZSEG_ES].base;
    wire [31:0] sec_lin      = sec_base + sec_off;

    // X87 pre-memory check wiring
    wire x87_need_pre      = (ex_state == EX_RUN) && (ex_uop.eu_sel == EU_X87);
    assign x87_pre_req     = x87_need_pre;
    assign x87_pre_has_mem = (ex_uop.mem_op != MEM_NONE);
    assign x87_eff_seg     = cur_eff_seg;
    assign x87_ea_off      = cur_mem_off;
    wire x87_pre_pass      = !x87_need_pre ||
                             (x87_pre_ready && !x87_pre_fault && !x87_pre_irq_abort && !x87_pre_noop_skip);

    // Direct 1-cycle fast-store & fast-branch signals (decoupled from OP_LOOP/OP_SYS/OP_FLAGS/OP_JMP_NEAR_ABS/abs_br_tgt!)
    wire ex_run_st_fault = (ex_uop.op == OP_CALL_REL) && rel_br_fault;
    wire fast_br_res_c   = (ex_uop.op == OP_JCC_REL) || (ex_uop.op == OP_JMP_REL) ||
                           (ex_uop.op == OP_CALL_REL) || (ex_uop.op == OP_RET_NEAR);
    wire fast_br_tk_c    = (ex_uop.op == OP_JCC_REL) ? ex_mar_cc_true :
                           ((ex_uop.op == OP_JMP_REL) || (ex_uop.op == OP_CALL_REL) ||
                            (ex_uop.op == OP_RET_NEAR));
    wire fast_br_ind_c   = (ex_uop.op == OP_RET_NEAR);
    wire [31:0] fast_br_tgt_c = (ex_uop.op == OP_RET_NEAR) ? ret_br_tgt_w : rel_br_tgt;
    wire [2:0] fast_rm_sidx_c = (ex_uop.dst >= REG_ES && ex_uop.dst <= REG_GS)
                              ? 3'(ex_uop.dst - REG_ES) : ex_mar.sreg_idx;
    wire fast_force_fl_c = (ex_uop.op == OP_SEG_LOAD_RM) && !vm && (fast_rm_sidx_c == ZSEG_CS);
    // OP_JCC_REL with rel_br_fault routes via EX_PRI_WR (is_latch_wb) -> severs fres_v_r/eflags_arch from fast_gp_fault_c!
    wire fast_gp_fault_c = ((ex_uop.op == OP_JMP_REL) || (ex_uop.op == OP_CALL_REL)) && rel_br_fault;
    wire ex_run_fast_st  = (ex_state == EX_RUN) && cur_is_only_st && !cur_is_multi_ex && !cur_is_latch_wb && !ex_run_st_fault;
    wire ex_core_fast_st = (ex_state == EX_EXEC_CORE) && cur_is_store_mem && !cur_is_multi_ex && !cur_is_latch_wb;

    wire m_is_rmw_w      = (m_r.uop.mem_op == MEM_RMW);
    wire m_is_store_w    = (m_r.uop.mem_op == MEM_STORE) || m_is_rmw_w ||
                           (m_r.uop.mem_op == MEM_PUSH)  || (m_r.uop.mem_op == MEM_STORE_SYS);
    wire m_is_sys_mem_w  = (m_r.uop.mem_op == MEM_LOAD_SYS) || (m_r.uop.mem_op == MEM_STORE_SYS);
    wire m_uses_vipt_w   = m_r.dec.is_load_mem || m_is_store_w || m_r.dec.is_x87_prep_st;

    wire cur_uses_vipt      = cur_is_load_mem || cur_is_store_mem || ex_is_x87_prep_st_r;
    wire e_vipt_ok          = e_from_m_r || e_leg_probed_r;
    wire ex_pri_fast_st     = (ex_state == EX_PRI_WR) && cur_is_store_mem && !pri_fault_r;
    wire ex_sec_fast_st     = (ex_state == EX_SEC_WR);
    wire e_needs_vipt_probe = !e_vipt_ok &&
                              ((ex_state == EX_SEC_WR) ||
                               (cur_uses_vipt && ((ex_state == EX_RUN) ||
                                                  (ex_state == EX_EXEC_CORE) ||
                                                  (ex_state == EX_PRI_WR))));
    // Pipelined 1.0c/iter REP MOVS: while EX_SEC_WR commits ES:[EDI_k] on Write Port B,
    // the idle VIPT Read Port 0 resolves DS:[ESI_{k+1}] using pre-translated rep_ds_pfn_r (zero u_tlb / rep_no_overlap on VIPT mux!).
    wire        rep_pipe_active   = rep_pipe_r;
    wire [31:0] rep_ds_next_lin   = {rep_ds_lin_hi_r, rep_ds_next_lin_lo_r[11:0]};
    wire        rep_ds_same_page  = rep_ds_valid_r && !dr7_any_en_r &&
                                    !rep_ds_next_off_lo_r[12] && !rep_ds_next_lin_lo_r[12] &&
                                    (rep_ds_next_off_lo_r[11:3] != 9'h1FF);
    wire [7:0]  rep_ds_blk        = rep_ds_next_lin_lo_r[11:4];
    wire [7:0]  rep_es_blk        = ex_mem_lin_r[11:4];
    wire        rep_no_overlap    = (rep_ds_pfn_r != rep_es_pfn_r) ||
                                    ((rep_ds_blk != rep_es_blk) &&
                                     (rep_ds_blk != (rep_es_blk + 8'd1)) &&
                                     (rep_es_blk != (rep_ds_blk + 8'd1)));
    // Dword-coalesced 16-bit forward REP MOVSW / REP STOSW predicates (pure FF, 2 LUTs!)
    wire        ecx_hi_nz_w        = ex_mar.asz32 && (gm[1][31:16] != 16'd0);
    wire        ecx_ge4_w          = ecx_hi_nz_w || (gm[1][15:2] != 14'd0);
    wire        ecx_ge3_w          = ecx_ge4_w   || (gm[1][1:0] == 2'b11);
    wire        ecx_nxt_ge2_w      = rep_dw2_r ? ecx_ge4_w : ecx_ge3_w;
    wire        rep_w16_fwd_ok     = rep_active && !ex_mar.osz32 && ex_mar.opcode[0] && !EFLAGS[EFL_BIT_DF] &&
                                     !dr7_any_en_r && !single_step && !EFLAGS[EFL_BIT_TF];
    // For 16-bit forward REP MOVSW, cur_rep_bytes is 4 iff rep_dw2_r else 2 -> next addr is 4B-aligned iff lo2 == (rep_dw2_r ? 0 : 2)
    wire        movs_dw2_nxt_w     = rep_pipe_r && rep_w16_fwd_ok && ecx_nxt_ge2_w &&
                                     (ex_mem_lin_r[1:0] == (rep_dw2_r ? 2'b00 : 2'b10)) &&
                                     (ex_mem_off_r[1:0] == (rep_dw2_r ? 2'b00 : 2'b10)) &&
                                     (rep_ds_next_lin_lo_r[1:0] == 2'b00) && (rep_ds_next_off_lo_r[1:0] == 2'b00) &&
                                     !rep_ds_next_lin_lo_r[12] && (rep_ds_next_lin_lo_r[11:0] <= 12'hFFC) &&
                                     !rep_ds_next_off_lo_r[12] && (rep_ds_next_off_lo_r[11:0] <= 12'hFFC);
    wire [3:0]  movs_nxt_bytes_w   = movs_dw2_nxt_w ? 4'd4 : cur_bytes;
    wire        rep_pipe_vipt_en  = rep_pipe_active && rep_ds_same_page && rep_no_overlap;
    assign vipt_owner_is_m     = m_first_cyc_r;
    assign vipt_active_w       = vipt_owner_is_m ? m_uses_vipt_w : (e_needs_vipt_probe || rep_pipe_r || e_split_hi_r);
    wire e_st_hold_ok_w = e_vipt_ok && !e_seg_fault_r && (e_st_tlb_ok_r || e_st_vga_ok_r) && !dr7_any_en_r;
    assign e_pre_st_req_w      = e_vipt_ok && !e_seg_fault_r &&
                                 (ex_run_fast_st || ex_core_fast_st || ex_pri_fast_st || ex_sec_fast_st);
    // Use pure-FF !x87_need_pre (severs -4.96ns x87 -> ctl_settled -> mmu -> prefetch cross-chip path!)
    assign e_pre_rd_miss_req_w = e_vipt_ok && (ex_state == EX_RUN) && cur_is_load_mem &&
                                 !e_ld_ok_r && !e_split_hi_r && !e_seg_fault_r && !x87_need_pre;

    // VIPT Fast-Path Load & Store Request Mux (strictly steered by 1-bit FFs vipt_owner_is_m / rep_pipe_r / e_split_hi_r!)
    wire [31:0] e_split_hi_lin_w   = {cur_mem_lin[31:12], cur_mem_lin[11:4] + 8'd1, 4'b0000};
    wire [3:0]  e_split_hi_bytes_w = ({2'b00, cur_mem_lin[1:0]} + ex_vipt_bytes_r) - 4'd4;
    always_comb begin
        logic [3:0] vipt_end_bytes_c;
        ex_vipt_load_req   = 1'b0;
        vipt_match_in_w    = vipt_owner_is_m ? m_vipt_match_r :
                             rep_pipe_r      ? ex_vipt_match_r :
                             e_split_hi_r    ? 1'b1 :
                                               (ex_vipt_match_r && (ex_state != EX_SEC_WR));
        vipt_ssel_hi_in_w  = vipt_owner_is_m ? m_r.vipt_ssel_hi  : ex_vipt_ssel_hi_r;
        vipt_sflags_in_w   = vipt_owner_is_m ? m_r.vipt_sflags   : ex_vipt_sflags_r;
        vipt_slim_raw_in_w = vipt_owner_is_m ? m_r.vipt_slim_raw : ex_vipt_slim_raw_r;

        if (vipt_owner_is_m) begin
            ex_vipt_load_req = m_r.dec.is_load_mem || m_is_rmw_w;
            ex_vipt_is_wr    = m_is_store_w || m_r.dec.is_x87_prep_st;
            ex_vipt_sup      = m_is_sys_mem_w;
            ex_vipt_seg_lin  = m_r.dec.seg_lin;
            ex_vipt_seg      = m_r.dec.eff_seg;
            ex_vipt_off      = m_r.mem_off;
            ex_vipt_lin_w    = m_r.mem_lin;
            ex_vipt_bytes    = m_r.vipt_bytes;
        end else if (rep_pipe_r) begin
            ex_vipt_load_req = 1'b1;
            ex_vipt_is_wr    = 1'b0;
            ex_vipt_sup      = 1'b0;
            ex_vipt_seg_lin  = 1'b1;
            ex_vipt_seg      = ex_vipt_seg_r;
            ex_vipt_off      = cur_mem_off;
            ex_vipt_lin_w    = rep_ds_next_lin;
            // Pure-FF bytes for dcache VIPT resolve (4B when dword-aligned -> zero movs_dw2_nxt_w/EFLAGS/ECX into l1_cache!)
            ex_vipt_bytes    = (rep_ds_next_lin_lo_r[1:0] == 2'b00) ? 4'd4 : cur_bytes;
        end else if (e_split_hi_r) begin
            ex_vipt_load_req = 1'b1;
            ex_vipt_is_wr    = 1'b0;
            ex_vipt_sup      = 1'b0;
            ex_vipt_seg_lin  = 1'b1;
            ex_vipt_seg      = ex_vipt_seg_r;
            ex_vipt_off      = cur_mem_off;
            ex_vipt_lin_w    = e_split_hi_lin_w;
            ex_vipt_bytes    = e_split_hi_bytes_w;
        end else begin
            ex_vipt_is_wr   = (ex_state == EX_SEC_WR) || cur_is_store_mem ||
                              ((ex_state == EX_RUN) && ex_is_x87_prep_st_r);
            ex_vipt_sup     = (ex_state == EX_SEC_WR) ? 1'b0 : cur_is_sys_mem;
            ex_vipt_seg_lin = (ex_state == EX_SEC_WR) ? 1'b0 : cur_seg_lin;
            ex_vipt_seg     = ex_vipt_seg_r;
            ex_vipt_off     = cur_mem_off;
            ex_vipt_lin_w   = cur_mem_lin;
            ex_vipt_bytes   = ex_vipt_bytes_r;

            if (!e_vipt_ok && (ex_state == EX_RUN) && (cur_is_load_mem || cur_is_rmw)) begin
                ex_vipt_load_req = 1'b1;
            end
        end
        // end_off is only checked when !ex_vipt_seg_lin (rep_pipe_r & e_split_hi_r set seg_lin=1 -> pure FF bytes!)
        vipt_end_bytes_c  = vipt_owner_is_m ? m_r.vipt_bytes : ex_vipt_bytes_r;
        vipt_end_off_in_w = {1'b0, ex_vipt_off} + {29'd0, (vipt_end_bytes_c - 4'd1)};
    end

    // Shared Authoritative MMU Port Mux (PM > X87 > EX)
    always_comb begin
        if (ex_state == EX_PM_WAIT) begin
            mmu_auth_req     = pm_mem_req;
            mmu_auth_kind    = pm_mem_kind;
            mmu_auth_sup     = pm_mem_sup;
            mmu_auth_seg_lin = pm_mem_lin;
            mmu_auth_seg     = pm_mem_seg;
            mmu_auth_off     = pm_mem_off;
            mmu_auth_bytes   = pm_mem_bytes;
            mmu_auth_wdata64 = pm_mem_wdata;
        end else if (ex_state == EX_X87_WAIT) begin
            mmu_auth_req     = xmem_req;
            mmu_auth_kind    = xmem_probe_w ? AUTH_PROBE_W : (xmem_wr ? AUTH_WR : AUTH_RD);
            mmu_auth_sup     = 1'b0;
            mmu_auth_seg_lin = 1'b0;
            mmu_auth_seg     = xmem_seg;
            mmu_auth_off     = xmem_off;
            mmu_auth_bytes   = xmem_bytes;
            mmu_auth_wdata64 = {32'd0, xmem_wdata};
        end else begin
            mmu_auth_req     = ex_auth_req_r;
            mmu_auth_kind    = ex_auth_kind_r;
            mmu_auth_sup     = ex_auth_sup_r;
            mmu_auth_seg_lin = ex_auth_seglin_r;
            mmu_auth_seg     = ex_auth_seg_r;
            mmu_auth_off     = ex_auth_off_r;
            mmu_auth_bytes   = ex_auth_bytes_r;
            mmu_auth_wdata64 = {32'd0, ex_auth_wdata_r};
        end
    end

    // EU2 Sidecar (combinational 0-bubble start -> 2-cycle shifts, 4-cycle MUL!) & EU3 x87 & PM Start Wiring
    wire eu2_disp_now = (((ex_state == EX_RUN) && !x87_need_pre && !cur_is_load_mem &&
                          !cur_is_rmw && !cur_is_probe_w && !cur_is_io_mem) ||
                         (ex_state == EX_EXEC_CORE)) && cur_is_eu2_op && !eu2_busy;
    assign eu2_start  = eu2_disp_now;
    assign eu2_sz_enc = (ex_sz_r == 2'd0) ? 2'd0 : ((ex_sz_r == 2'd1) ? 2'd1 : 2'd2);
    assign eu2_src_a  = alu_src_a;
    assign eu2_src_b  = cur_src_b;
    assign eu2_t1_in  = (ex_uop.op == OP_SHLD || ex_uop.op == OP_SHRD)
                      ? (ex_mar.opcode[0] ? gm[1] : ex_mar.imm) : t[1];

    reg        x87_start_r, x87_wait_r, x87_prep_probe_ok_r;
    reg [31:0] side_sa_r, side_sb_r;
    assign x87_start       = x87_start_r;
    assign x87_is_wait_fpu = x87_wait_r;
    assign x87_src_a       = side_sa_r;
    assign x87_src_b       = side_sb_r;

    reg        pm_suop_r, pm_sexc_r, pm_sirq_r, pm_eherr_r, pm_ezero_r, pm_etrap_r;
    reg [3:0]  pm_ubytes_r;
    reg [7:0]  pm_evec_r, pm_ivec_r;
    reg [15:0] pm_eerr_r;
    assign pm_start_uop   = pm_suop_r;
    assign pm_uop_bytes   = pm_ubytes_r;
    assign pm_src_a       = side_sa_r;
    assign pm_src_b       = side_sb_r;
    assign pm_start_exc   = pm_sexc_r;
    assign pm_exc_vec     = pm_evec_r;
    assign pm_exc_herr    = pm_eherr_r;
    assign pm_exc_err     = pm_ezero_r ? 16'd0 : pm_eerr_r;
    assign pm_exc_is_trap = pm_etrap_r;
    assign pm_start_irq   = pm_sirq_r;
    assign pm_irq_vec     = pm_ivec_r;

    // Frontend Flush, BTB Update, SMC Snoop, TLB & Debug Clear Registers
    reg        ex_flush_v_r, ex_flush_wd_r, ex_flush_rsb_keep_r;
    reg [1:0]  ex_flush_rsb_sp_r;
    reg [2:0]  ex_flush_rsb_cnt_r;
    reg [31:0] ex_flush_eip_r;
    reg        ex_br_v_r, ex_br_tk_r, ex_br_ind_r, ex_br_cond_r;
    reg [1:0]  ex_br_ctr_r;
    reg [11:0] ex_br_pht_idx_r;
    reg [31:0] ex_br_eip_r, ex_br_tgt_r;
    reg        tlb_fa_r, tlb_ip_r;
    reg [31:0] tlb_ip_lin_r;
    reg        dbg_dclr_r;

    wire e_pre_st_commit_now = e_pre_st_req_w && e_pre_st_hit_w;
    wire fast_st_commit_now  = e_pre_st_commit_now;
    wire auth_st_commit_now  = (ex_state == EX_SEC_WAIT) && mmu_auth_done && !mmu_auth_fault;
    wire x87_st_commit_now   = (ex_state == EX_X87_WAIT) && xmem_req && !xmem_probe_w && xmem_wr &&
                               mmu_auth_done && !mmu_auth_fault;

    assign ex_flush_valid      = ex_flush_v_r;
    assign ex_flush_eip        = ex_flush_eip_r;
    assign ex_flush_wait_drain = ex_flush_wd_r;
    assign ex_flush_rsb_keep   = ex_flush_rsb_keep_r;
    assign ex_flush_rsb_sp     = ex_flush_rsb_sp_r;
    assign ex_flush_rsb_cnt    = ex_flush_rsb_cnt_r;
    assign ex_br_valid         = ex_br_v_r;
    assign ex_br_eip           = ex_br_eip_r;
    assign ex_br_taken         = ex_br_tk_r;
    assign ex_br_is_ind        = ex_br_ind_r;
    assign ex_br_is_cond       = ex_br_cond_r;
    assign ex_br_tgt           = ex_br_tgt_r;
    assign ex_br_old_ctr       = ex_br_ctr_r;
    assign ex_br_pht_idx       = ex_br_pht_idx_r;
    assign smc_wr_valid        = fast_st_commit_now || auth_st_commit_now || x87_st_commit_now;
    // Pure-FF state select keeps xmem_probe_w / mmu_auth_done off smc_wr_lin -> prefetch -> m_first_cyc_r!
    assign smc_wr_lin          = ((ex_state == EX_SEC_WAIT) || (ex_state == EX_X87_WAIT))
                                 ? mmu_auth_lin : cur_mem_lin;
    assign ex_store_page_valid_w = cur_is_store_mem || (ex_state == EX_SEC_WR) || (ex_state == EX_SEC_WAIT);
    wire [26:0] smc_meip_blk_d = smc_wr_lin[31:5] - ex_cs_meip_blk_r;
    wire        smc_hit_all    = smc_hit || (smc_wr_valid && (smc_meip_blk_d[26:1] == 26'd0));
    wire [26:0] ex_meip_blk_d  = ex_mem_lin_r[31:5] - ex_cs_meip_blk_r;
    (* keep *) wire smc_blk_match_k = (ex_meip_blk_d[26:1] == 26'd0);
    wire        smc_meip_guard = ex_store_page_valid_w && smc_blk_match_k;
    wire        smc_active_now = smc_pending_r || smc_hit_all;
    assign tlb_flush_all       = tlb_fa_r || pm_tlb_flush;
    assign tlb_invlpg_valid    = tlb_ip_r;
    assign tlb_invlpg_lin      = tlb_ip_lin_r;
    assign dbg_data_clear      = dbg_dclr_r;

    // DPI-C Lockstep & Telemetry Pulses
    reg        dpi_uop_valid;
    reg [10:0] dpi_uop_uip;
    reg        dpi_uop_end;
    reg        dpi_uop_faulted;
    reg [7:0]  dpi_uop_fvec;
    reg        dpi_insn_valid;

    // =========================================================================
    // Single-Cone Retire Arbitrator, Dual-Port MSROM Lookahead & 0-AGI D2 Handoff
    // =========================================================================
    reg [31:0] pri_efl_r;
    reg        pri_upd_szp_r;
    reg        pri_br_ind_r;
    reg        pri_force_flush_r;
    reg        pri_halted_next_r;
    reg        pri_cmpxchg_eax_r;

    wire        pri_zf_w    = (ex_sz_r == 2'd0) ? (pri_res_r[7:0]  == 8'd0)  :
                              (ex_sz_r == 2'd1) ? (pri_res_r[15:0] == 16'd0) :
                                                  (pri_res_r       == 32'd0);
    wire        pri_sf_w    = (ex_sz_r == 2'd0) ? pri_res_r[7]  :
                              (ex_sz_r == 2'd1) ? pri_res_r[15] : pri_res_r[31];
    wire        pri_pf_w    = ~(^pri_res_r[7:0]);
    wire [31:0] pri_efl_eff = pri_upd_szp_r
                            ? ((pri_efl_r & ~32'h0000_00C4) |
                               (pri_zf_w ? 32'h0000_0040 : 32'd0) |
                               (pri_sf_w ? 32'h0000_0080 : 32'd0) |
                               (pri_pf_w ? 32'h0000_0004 : 32'd0))
                            : pri_efl_r;

    // Fast EU0 pointer preview: keep RET imm16 (`SEC_ESP_ADD_IMM`) off `cand_ptr_gpr[4]` (RET never chains!)
    wire use_raw_gpr = (ex_state == EX_IDLE) || (ex_state == EX_MSROM_LAT) || (ex_state == EX_MSROM_ADDR);
    // Pure-FF E->AG EA bypass enable: require e_vipt_ok && e_ld_ok_r on EX_RUN pure loads so split-line loads
    // (e_split_hi_r=1, e_ld_ok_r=0) never forward half-baked low-line mem_val_r into e_wait_can_fill_m!
    wire e_run_pure_ld_ret = (ex_state == EX_RUN) && ex_is_pure_load_r && e_vipt_ok && !e_seg_fault_r && e_ld_ok_r;
    wire e_ea_fwd_active   = ((ex_state == EX_RUN) && (ex_is_lea_r || (ex_is_pure_load_r && e_vipt_ok && e_ld_ok_r))) ||
                             (ex_state == EX_EXEC_CORE);
    wire [31:0] e_ea_fwd_val_w = ex_is_lea_r ? ex_mem_off_r : mem_val_r;

    logic [31:0] fast_ptr_esp, fast_ptr_esi, fast_ptr_edi;
    wire  [31:0] ss_base_plus_sp_w = segs[ZSEG_SS].base + gm[4];
    logic signed [5:0] e_sp_delta_w;
    wire  signed [5:0] m_sp_delta_w = (!use_ms_cand_r && m_valid_r) ? m_r.sp_delta : 6'sd0;
    always_comb begin
        logic [31:0] st_d, add_b, sp_n;
        add_b         = 32'd0;
        sp_n          = 32'd0;
        fast_ptr_esp  = gm[4];
        fast_ptr_esi  = gm[6];
        fast_ptr_edi  = gm[7];
        e_sp_delta_w  = use_raw_gpr ? 6'sd0 : ex_sp_delta_r;
        st_d = EFLAGS[EFL_BIT_DF] ? (32'd0 - {28'd0, cur_rep_bytes}) : {28'd0, cur_rep_bytes};

        if (!use_raw_gpr) begin
            if (ex_uop.sec_op == SEC_PUSH || ex_uop.mem_op == MEM_PUSH) begin
                sp_n = esp_sub_w;
                fast_ptr_esp = cur_stack32 ? sp_n : {gm[4][31:16], sp_n[15:0]};
            end else if (ex_uop.mem_op == MEM_POP) begin
                add_b = {28'd0, cur_bytes} + ((ex_uop.sec_op == SEC_ESP_ADD_IMM) ? {16'd0, ex_mar.imm[15:0]} : 32'd0);
                sp_n  = gm[4] + add_b;
                fast_ptr_esp = cur_stack32 ? sp_n : {gm[4][31:16], sp_n[15:0]};
            end else if (ex_uop.op == OP_LEAVE) begin
                sp_n = (cur_stack32 ? gm[5] : {16'd0, gm[5][15:0]}) + {28'd0, cur_bytes};
                fast_ptr_esp = cur_stack32 ? sp_n : {gm[4][31:16], sp_n[15:0]};
            end

            if (ex_adv_esi_r) begin
                fast_ptr_esi = ex_mar.asz32 ? (gm[6] + st_d) : {gm[6][31:16], gm[6][15:0] + st_d[15:0]};
            end
            if (ex_adv_edi_r || sec_is_st_edi_w) begin
                fast_ptr_edi = ex_mar.asz32 ? (gm[7] + st_d) : {gm[7][31:16], gm[7][15:0] + st_d[15:0]};
            end
        end
    end

    // AAM flags helper
    logic [31:0] aam_efl_c;
    always_comb begin
        aam_efl_c = eflags_arch & ~32'h0000_08D5;
        if (aam_rem[7])      aam_efl_c[EFL_BIT_SF] = 1'b1;
        if (aam_rem == 8'd0) aam_efl_c[EFL_BIT_ZF] = 1'b1;
        if (~(^aam_rem))     aam_efl_c[EFL_BIT_PF] = 1'b1;
    end

    logic        ret_fire;
    logic        ret_upd_szp;
    logic [31:0] ret_res;
    logic        ret_sup_wb;
    logic [31:0] ret_efl;
    logic        ret_br_res;
    logic        ret_br_tk;
    logic [31:0] ret_br_tgt;
    logic        ret_br_ind;
    logic        ret_sec_push;
    logic        ret_sec_edi;
    logic        ret_force_fl;
    logic        ret_hlt_next;
    logic        ret_cmpxchg_eax;

    always_comb begin
        ret_fire        = 1'b0;
        ret_upd_szp     = 1'b0;
        ret_res           = core_fast_res_c;
        ret_sup_wb        = core_sup_wb_c;
        ret_efl           = core_efl_c;
        ret_br_res        = fast_br_res_c;
        ret_br_tk         = fast_br_tk_c;
        ret_br_tgt        = fast_br_tgt_c;
        ret_br_ind        = fast_br_ind_c;
        ret_sec_push      = 1'b0;
        ret_sec_edi       = 1'b0;
        ret_force_fl      = fast_force_fl_c;
        ret_hlt_next      = halted;
        ret_cmpxchg_eax   = 1'b0;

        case (ex_state)
            EX_RUN: begin
                if (x87_fast_reg_fire) begin
                    ret_fire     = 1'b1;
                    ret_sup_wb   = 1'b1;
                    ret_efl      = eflags_arch;
                    ret_br_res   = 1'b0;
                    ret_br_tk    = 1'b0;
                    ret_br_tgt   = 32'd0;
                    ret_br_ind   = 1'b0;
                    ret_force_fl = 1'b0;
                    ret_hlt_next = halted;
                end else if (x87_fast_fnstsw_fire) begin
                    ret_fire     = 1'b1;
                    ret_sup_wb   = 1'b0;
                    ret_res      = {16'd0, x87_fast_status_word};
                    ret_efl      = eflags_arch;
                    ret_br_res   = 1'b0;
                    ret_br_tk    = 1'b0;
                    ret_br_tgt   = 32'd0;
                    ret_br_ind   = 1'b0;
                    ret_force_fl = 1'b0;
                    ret_hlt_next = halted;
                end else if (cur_is_fast_shift) begin
                    ret_fire     = 1'b1;
                    ret_sup_wb   = 1'b0;
                    ret_efl      = fast_sh_efl_c;
                    ret_upd_szp  = fast_sh_upd_szp_c;
                    ret_br_res   = 1'b0;
                    ret_br_tk    = 1'b0;
                    ret_br_tgt   = 32'd0;
                    ret_br_ind   = 1'b0;
                    ret_force_fl = 1'b0;
                    ret_hlt_next = halted;
                end else begin
                    if (cur_is_load_mem) begin
                        ret_sup_wb   = 1'b0;
                        ret_efl      = eflags_arch;
                        ret_br_res   = 1'b0;
                        ret_br_tk    = 1'b0;
                        ret_br_tgt   = 32'd0;
                        ret_br_ind   = 1'b0;
                        ret_force_fl = 1'b0;
                        ret_hlt_next = halted;
                        if (e_run_pure_ld_ret) ret_fire = 1'b1;
                    end
                    if (!x87_need_pre) begin
                        if (!cur_is_load_mem && !cur_is_rmw && !cur_is_probe_w && !cur_is_io_mem &&
                            !cur_is_multi_ex && !cur_is_latch_wb && !fast_gp_fault_c) begin
                            if (cur_is_only_st) begin
                                if (e_vipt_ok && !e_seg_fault_r && e_pre_st_hit_w && !ex_has_sec_wr_r) begin
                                    ret_fire    = 1'b1;
                                    ret_upd_szp = core_upd_szp_c;
                                end
                            end else if (!ex_has_sec_wr_r) begin
                                ret_fire    = 1'b1;
                                ret_upd_szp = core_upd_szp_c;
                            end
                        end
                    end
                end
            end

            EX_AUTH_RD: begin
                ret_res      = auth_pure_val_c;
                ret_sup_wb   = 1'b0;
                ret_efl      = eflags_arch;
                ret_br_res   = 1'b0;
                ret_br_tk    = 1'b0;
                ret_br_tgt   = 32'd0;
                ret_br_ind   = 1'b0;
                ret_force_fl = 1'b0;
                ret_hlt_next = halted;
                if (mmu_auth_done && !mmu_auth_fault && cur_is_pure_load) ret_fire = 1'b1;
            end

            EX_EXEC_CORE: begin
                if (x87_fast_m32_fire) begin
                    ret_fire     = 1'b1;
                    ret_sup_wb   = 1'b1;
                    ret_efl      = eflags_arch;
                    ret_br_res   = 1'b0;
                    ret_br_tk    = 1'b0;
                    ret_br_tgt   = 32'd0;
                    ret_br_ind   = 1'b0;
                    ret_force_fl = 1'b0;
                    ret_hlt_next = halted;
                end else if (cur_is_pure_load) begin
                    ret_fire     = 1'b1;
                    ret_sup_wb   = 1'b0;
                    ret_efl      = eflags_arch;
                    ret_br_res   = 1'b0;
                    ret_br_tk    = 1'b0;
                    ret_br_tgt   = 32'd0;
                    ret_br_ind   = 1'b0;
                    ret_force_fl = 1'b0;
                    ret_hlt_next = halted;
                end else if (!cur_is_multi_ex && !cur_is_latch_wb && !fast_gp_fault_c) begin
                    if (cur_is_store_mem) begin
                        if (e_vipt_ok && !e_seg_fault_r && e_pre_st_hit_w && !ex_has_sec_wr_r) begin
                            ret_fire    = 1'b1;
                            ret_upd_szp = core_upd_szp_c;
                        end
                    end else if (!ex_has_sec_wr_r) begin
                        ret_fire    = 1'b1;
                        ret_upd_szp = core_upd_szp_c;
                    end
                end
            end

            EX_AAM_DIV: begin
                ret_res      = {16'd0, aam_quo, aam_rem};
                ret_sup_wb   = 1'b0;
                ret_efl      = aam_efl_c;
                ret_br_res   = 1'b0;
                ret_br_tk    = 1'b0;
                ret_br_tgt   = 32'd0;
                ret_br_ind   = 1'b0;
                ret_force_fl = 1'b0;
                ret_hlt_next = halted;
                if (aam_cnt == 4'd0) ret_fire = 1'b1;
            end

            EX_SIDE_WAIT: begin
                ret_res      = eu2_res;
                ret_sup_wb   = 1'b0;
                ret_efl      = eu2_eflags_we ? eu2_eflags_out : eflags_arch;
                ret_br_res   = 1'b0;
                ret_br_tk    = 1'b0;
                ret_br_tgt   = 32'd0;
                ret_br_ind   = 1'b0;
                ret_force_fl = 1'b0;
                ret_hlt_next = halted;
                if (eu2_done && !eu2_div_fault && !cur_is_store_mem) ret_fire = 1'b1;
            end

            EX_X87_WAIT: begin
                ret_res      = x87_res;
                ret_sup_wb   = (ex_uop.op == OP_SYS_OP);
                ret_efl      = eflags_arch;
                ret_br_res   = 1'b0;
                ret_br_tk    = 1'b0;
                ret_br_tgt   = 32'd0;
                ret_br_ind   = 1'b0;
                ret_force_fl = 1'b0;
                ret_hlt_next = halted;
                if (x87_done && !x87_irq_abort && !x87_fault && !(cur_is_store_mem && !x87_sup_mem_wr)) begin
                    ret_fire = 1'b1;
                end
            end

            EX_PRI_WR, EX_SEC_WR, EX_SEC_WAIT: begin
                ret_res         = pri_res_r;
                ret_sup_wb      = pri_sup_wb_r;
                ret_efl         = ((ex_state == EX_SEC_WR) || ((ex_state == EX_SEC_WAIT) && ex_sec_is_second_r))
                                ? eflags_arch : pri_efl_eff;
                ret_br_res      = pri_br_res_r;
                ret_br_tk       = pri_br_taken_r;
                ret_br_tgt      = pri_br_tgt_r;
                ret_br_ind      = pri_br_ind_r;
                ret_force_fl    = pri_force_flush_r;
                ret_hlt_next    = pri_halted_next_r;
                ret_cmpxchg_eax = pri_cmpxchg_eax_r;
                if (ex_state == EX_PRI_WR) begin
                    if (!pri_fault_r && (!cur_is_store_mem || (e_vipt_ok && !e_seg_fault_r && e_pre_st_hit_w)) &&
                        !ex_has_sec_wr_r) begin
                        ret_fire = 1'b1;
                    end
                end else if (ex_state == EX_SEC_WR) begin
                    ret_sec_push = (ex_uop.sec_op == SEC_PUSH);
                    ret_sec_edi  = sec_is_st_edi_w;
                    if (e_vipt_ok && !e_seg_fault_r && e_pre_st_hit_w) ret_fire = 1'b1;
                end else begin
                    ret_sec_push = (ex_sec_is_second_r && ex_uop.sec_op == SEC_PUSH);
                    ret_sec_edi  = (ex_sec_is_second_r && sec_is_st_edi_w);
                    if (mmu_auth_done && !mmu_auth_fault &&
                        !(!ex_sec_is_second_r && ex_has_sec_wr_r)) begin
                        ret_fire = 1'b1;
                    end
                end
            end

            EX_PM_WAIT: begin
                ret_res      = pm_res;
                ret_sup_wb   = pm_sup_wb;
                ret_efl      = pm_wb_efl_we ? pm_wb_efl : eflags_arch;
                ret_br_res   = pm_branched;
                ret_br_tk    = pm_branched;
                ret_br_tgt   = pm_wb_eip_we ? pm_wb_eip : EIP;
                ret_br_ind   = 1'b1;
                ret_force_fl = pm_branched;
                ret_hlt_next = pm_halted_set ? 1'b1 : halted;
                if (pm_done && !(pm_wait_mode_r != 2'd0 || pm_faulted) && !cur_is_store_mem) begin
                    ret_fire = 1'b1;
                end
            end

            EX_WBINVD_DRN: begin
                ret_res      = 32'd0;
                ret_sup_wb   = 1'b1;
                ret_efl      = eflags_arch;
                ret_br_res   = 1'b0;
                ret_br_tk    = 1'b0;
                ret_br_tgt   = 32'd0;
                ret_br_ind   = 1'b0;
                ret_force_fl = 1'b1;
                ret_hlt_next = halted;
                if (dcache_stores_drained) ret_fire = 1'b1;
            end

            default: ;
        endcase
    end

    // Fast, Timing-Decoupled FLOW_JCC Evaluator (pure-FF jcc_dec_ecx_base/sec_is_st_edi_op cuts 3 LUTs off ex_uop.op!)
    wire        jcc_dec_ecx  = ex_dec_r.jcc_dec_ecx_base || (ex_dec_r.sec_is_st_edi_op && rep_active);
    wire        jcc_ecx_zero = (jcc_dec_ecx ? (rep_dw2_r ? ecx16_2_w : ecx16_1_w) : ecx16_z_w) &&
                               (!ex_mar.asz32 || ecxhi_z_w);
    wire [31:0] jcc_t0       = (ex_state == EX_X87_WAIT) ? (x87_t0_we ? x87_t0_out : t[0]) :
                               ((ex_uop.op == OP_SUB) && (ex_uop.dst == REG_T0)) ? (t[0] - 32'd1) : t[0];
    wire [31:0] jcc_efl      = (ex_state == EX_PM_WAIT) ? (pm_wb_efl_we ? pm_wb_efl : eflags_arch) :
                               ((ex_state == EX_PRI_WR) || ((ex_state == EX_SEC_WAIT) && !ex_sec_is_second_r)) ? pri_efl_eff :
                               eflags_arch;
    wire        jcc_palt     = (ex_state == EX_PM_WAIT && pm_wb_prot_we) ? pm_wb_palt  : prot_alt;
    wire        jcc_palt2    = (ex_state == EX_PM_WAIT && pm_wb_prot_we) ? pm_wb_palt2 : prot_alt2;
    wire        jcc_irq_ev   = (!single_step && ((intr && jcc_efl[EFL_BIT_IF]) || (nmi_pend_now && !nmi_blocked))) ||
                               dbg_data_trap_hit;
    wire        ret_jcc_taken = eval_ucond_fn(ex_uop.ucond, jcc_efl, pe, pe && jcc_efl[EFL_BIT_VM], cpl,
                                              ex_mar, segs[ZSEG_SS].flags[7], jcc_ecx_zero, jcc_t0,
                                              jcc_palt, jcc_palt2, jcc_irq_ev);

    // Non-memory core retire strobe (includes EX_PRI_WR for latched OP_SYS_OP / FCTL_STI; decoupled from VIPT/fast_gp!)
    wire ret_fire_nomem =
        ((((ex_state == EX_RUN && !x87_need_pre && !cur_is_load_mem && !cur_is_rmw &&
            !cur_is_probe_w && !cur_is_io_mem && !cur_is_only_st) ||
           (ex_state == EX_EXEC_CORE && !cur_is_store_mem)) &&
          !cur_is_multi_ex && !cur_is_latch_wb && !fast_gp_fault_c) ||
         ((ex_state == EX_PRI_WR) && !pri_fault_r && !cur_is_store_mem)) &&
        !ex_has_sec_wr_r;

    // Flat 3:1 late writeback mux: BOTH `fast_sh_res_c` and `alu_res_c` sit at the VERY LAST 1-LUT 3:1 mux!
    wire        core_use_alu_c  = !cur_is_pure_load && (ex_uop.op != OP_MOV) &&
                                  (ex_uop.op != OP_LEA) && (ex_uop.op != OP_EA_CALC) && (ex_uop.op != OP_SETCC);
    wire [31:0] core_non_alu_c  = cur_is_pure_load ? mem_val_r :
                                  (ex_uop.op == OP_MOV) ? cur_mov_val_c :
                                  (ex_uop.op == OP_SETCC) ? {31'd0, ex_mar_cc_true} : cur_mem_off;
    wire        lw0_sel_sh_c    = (ex_state == EX_RUN) && cur_is_fast_shift;
    wire        lw0_sel_alu_c   = !lw0_sel_sh_c &&
                                  (((ex_state == EX_RUN) && !x87_fast_fnstsw_fire) || (ex_state == EX_EXEC_CORE)) &&
                                  core_use_alu_c;
    logic [31:0] lw0_early_c;
    always_comb begin
        case (ex_state)
            EX_RUN:       lw0_early_c = x87_fast_fnstsw_fire ? {16'd0, x87_fast_status_word} : core_non_alu_c;
            EX_EXEC_CORE: lw0_early_c = core_non_alu_c;
            EX_AUTH_RD:   lw0_early_c = auth_pure_val_c;
            EX_AAM_DIV:   lw0_early_c = {16'd0, aam_quo, aam_rem};
            EX_SIDE_WAIT: lw0_early_c = eu2_res;
            EX_X87_WAIT:  lw0_early_c = x87_res;
            EX_PRI_WR,
            EX_SEC_WR,
            EX_SEC_WAIT:  lw0_early_c = pri_res_r;
            EX_PM_WAIT:   lw0_early_c = pm_res;
            default:      lw0_early_c = 32'd0;
        endcase
    end
    wire [31:0] lw0_raw_c   = lw0_sel_sh_c ? fast_sh_res_c : (lw0_sel_alu_c ? alu_res_c : lw0_early_c);
    // Bits [31:16] are never written when ex_wb_sz_r == 2'd0 -> zero extra LUT on [31:16]!
    wire [7:0]  lw0_hi8_sh  = (ex_wb_sz_r == 2'd0) ? fast_sh_res_c[7:0] : fast_sh_res_c[15:8];
    wire [7:0]  lw0_hi8_alu = (ex_wb_sz_r == 2'd0) ? alu_res_c[7:0]     : alu_res_c[15:8];
    wire [7:0]  lw0_hi8_ear = (ex_wb_sz_r == 2'd0) ? lw0_early_c[7:0]   : lw0_early_c[15:8];
    wire [31:0] lw0_next_c  = {lw0_raw_c[31:16],
                               lw0_sel_sh_c ? lw0_hi8_sh : (lw0_sel_alu_c ? lw0_hi8_alu : lw0_hi8_ear),
                               lw0_raw_c[7:0]};
    wire [31:0] fres_next_c = (ex_state == EX_PRI_WR) ? pri_res_r :
                              (lw0_sel_sh_c ? fast_sh_res_c : alu_res_c);

    logic [31:0] lw1_next_c;
    logic [23:0] pwh0_next_c, pwh1_next_c;
    logic        pm_gpr_mod  [0:7];
    logic [31:0] pm_gpr_val_c[0:7];
    logic        ptr_mod     [0:7];
    logic [31:0] ptr_val_c   [0:7];
    logic [31:0] ret_efl_final, ret_final_eip;
    logic [10:0] ret_next_uip, ret_next_call_uip;
    logic        ret_need_fl, ret_take_tf, ret_take_db;

    always_comb begin
        logic        cs32, mispred, is_b8, is_b16, pm_ovr, ret_tgt_eq_pred_c;
        logic        sec_wb_v, sec_is_gpr, sec_hi8;
        logic [2:0]  sec_gidx, sec_lane_m;
        logic [5:0]  sec_wb_rc;
        logic [31:0] sec_wb_val, seq_eip;
        logic [23:0] pwh0_cand, pwh1_raw, pwh1_cand;
        sec_lane_m = 3'd0;

        for (int i = 0; i < 8; i++) begin
            pm_gpr_mod[i]   = 1'b0;
            pm_gpr_val_c[i] = gm[i];
            ptr_mod[i]      = 1'b0;
            ptr_val_c[i]    = gm[i];
        end

        if (ex_state == EX_PM_WAIT) begin
            if (pm_wb_rollback_ptrs) begin
                pm_gpr_val_c[4] = esp0;
                pm_gpr_mod[4]   = 1'b1;
                if (!rep_active) begin
                    pm_gpr_val_c[6] = esi0; pm_gpr_mod[6] = 1'b1;
                    pm_gpr_val_c[7] = edi0; pm_gpr_mod[7] = 1'b1;
                    pm_gpr_val_c[1] = ecx0; pm_gpr_mod[1] = 1'b1;
                end
            end
            if (pm_wb_gpr_we) begin
                pm_gpr_val_c[pm_wb_gpr_idx] = pm_wb_gpr_val;
                pm_gpr_mod[pm_wb_gpr_idx]   = 1'b1;
            end
        end

        is_b8      = (ex_wb_sz_r == 2'd0);
        is_b16     = (ex_wb_sz_r == 2'd1);
        sec_wb_v   = 1'b0;
        sec_wb_rc  = REG_EAX;
        sec_wb_val = cur_src_a;
        if (ret_cmpxchg_eax) begin
            sec_wb_v   = 1'b1;
            sec_wb_rc  = REG_MAR_ACC;
            sec_wb_val = pri_res_r;
        end else if (ex_uop.sec_op == SEC_XCHG_REG) begin
            sec_wb_v = 1'b1;
            if (ex_uop.mem_op == MEM_RMW || ex_uop.op == OP_XADD_ALU) begin
                sec_wb_rc  = REG_MAR_REG;
                sec_wb_val = cur_src_a;
            end else begin
                sec_wb_rc  = ex_uop.src_a;
                sec_wb_val = cur_src_b;
            end
        end else if ((ex_state == EX_SIDE_WAIT) && eu2_done && !eu2_div_fault && eu2_t0_we &&
                     (ex_uop.op == OP_MUL || ex_uop.op == OP_IMUL) && (ex_uop.dst == REG_EAX) && !ex_uop.imm15[0]) begin
            sec_wb_v   = 1'b1;
            sec_wb_rc  = REG_EDX;
            sec_wb_val = eu2_t0_out;
        end
        decode_reg_dst_fn(sec_wb_rc, is_b8, ex_mar, sec_is_gpr, sec_gidx, sec_hi8);
        lw1_next_c = is_b8 ? {16'd0, sec_wb_val[7:0], sec_wb_val[7:0]} : sec_wb_val;

        pm_ovr    = (ex_state == EX_PM_WAIT) && (pm_wb_rollback_ptrs || pm_wb_gpr_we);
        pwh0_cand = 24'd0;
        pwh1_raw  = 24'd0;
        if (!pm_ovr) begin
            if (((ex_state == EX_PRI_WR) && (ex_uop.op == OP_LOOP) && (ex_uop.imm15[1:0] != LOOP_JCXZ[1:0])) ||
                ex_uop.sec_op == SEC_DEC_ECX || (ex_uop.sec_op == SEC_ST_EDI && rep_active)) begin
                ptr_val_c[1] = ecx_dec_asz_w;
                ptr_mod[1]   = 1'b1;
            end
            if (ret_sec_push || ex_uop.mem_op == MEM_PUSH ||
                ex_uop.mem_op == MEM_POP || ex_uop.op == OP_LEAVE) begin
                ptr_val_c[4] = fast_ptr_esp;
                ptr_mod[4]   = 1'b1;
            end
            if (cur_adv_esi) begin
                ptr_val_c[6] = fast_ptr_esi;
                ptr_mod[6]   = 1'b1;
            end
            if (cur_adv_edi || ret_sec_edi) begin
                ptr_val_c[7] = fast_ptr_edi;
                ptr_mod[7]   = 1'b1;
            end

            if ((ex_state == EX_RUN) && cur_is_fast_shift) begin
                pwh0_cand = ex_dst_pwh0_r;
            end else if ((ex_state == EX_RUN) && cur_is_load_mem) begin
                pwh0_cand = cur_is_pure_load ? ex_dst_pwh0_r : 24'd0;
            end else if (!ret_sup_wb) begin
                pwh0_cand = ex_dst_pwh0_r;
            end

            if (sec_wb_v && sec_is_gpr) begin
                sec_lane_m = sec_hi8 ? 3'b010 : (is_b8 ? 3'b001 : (is_b16 ? 3'b011 : 3'b111));
                for (int j = 0; j < 8; j++) begin
                    if (sec_gidx == j[2:0]) pwh1_raw[3*j +: 3] = sec_lane_m;
                end
            end
        end
        // Primary lw0 overrides secondary lw1 on overlapping lanes (e.g. XADD EAX, EAX -> 2*EAX wins!)
        pwh1_cand   = pwh1_raw & ~pwh0_cand;
        pwh0_next_c = ret_fire ? pwh0_cand : 24'd0;
        pwh1_next_c = ret_fire ? pwh1_cand : 24'd0;

        cs32          = segs[ZSEG_CS].flags[7] && !(pe && ret_efl[EFL_BIT_VM]);
        ret_efl_final = ret_efl | EFL_FIXED;
        if (ex_uop.uop_end && (ex_mar.pfx_0f || (ex_mar.opcode != 8'hCF && ex_mar.opcode != 8'h9D))) begin
            ret_efl_final[EFL_BIT_RF] = 1'b0;
        end

        ret_next_call_uip = (ex_uop.flow_op == FLOW_CALL) ? (cur_uip + 11'd1) : call_uip;
        if (ex_uop.flow_op == FLOW_CALL)      ret_next_uip = ex_uop.next_uaddr;
        else if (ex_uop.flow_op == FLOW_RET)  ret_next_uip = call_uip;
        else if (ex_uop.flow_op == FLOW_JCC)  ret_next_uip = ret_jcc_taken ? ex_uop.next_uaddr : (cur_uip + 11'd1);
        else                                  ret_next_uip = ex_uop.next_uaddr;

        seq_eip       = cs32 ? cur_next_eip_raw : {16'd0, cur_next_eip_raw[15:0]};
        ret_final_eip = ret_br_tk ? ret_br_tgt : (branched_this_insn ? EIP : seq_eip);

        // Pre-registered branch-target equality for relative/PRI branches; OP_RET_NEAR uses 2-LUT balanced ret_pred_eq_w
        ret_tgt_eq_pred_c = ((ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE))
                          ? ((ex_uop.op == OP_RET_NEAR) ? ret_pred_eq_w : ex_rel_pred_eq_r)
                          : pri_br_tgt_eq_r;
        mispred = ret_br_res ? ((ret_br_tk != ex_pred_taken) || (ret_br_tk && !ret_tgt_eq_pred_c))
                             : ex_pred_taken;
        ret_need_fl = mispred || ret_force_fl || ex_need_cs_flush_r || smc_active_now || branched_this_insn;
        ret_take_tf = trap_armed && !inhibit_tf && !ret_hlt_next;
        ret_take_db = dbg_data_trap_hit && !ret_hlt_next;
    end

    // AGI Hazard Across Both E and M (with 1c M->AG LEA bypass & 2c E->AG 32b pointer-load bypass!)
    wire [7:0] ex_wb_non_ptr_mask = ex_wb_non_ptr_mask_r;
    wire       ex_modifies_esp    = ex_dec_r.modifies_esp;
    // In 32-bit stack mode, simple PUSH/POP/CALL forward cand_sp_delta_w directly into [ESP+disp]!
    wire       ex_esp_no_fwd      = ex_modifies_esp && !cur_stack32;
    // Pre-registered 8-bit d2_addr_gmask_in from z486_decoder (0 LUTs before iq_agi_hazard -> ag_to_e_fire!)
    wire [7:0] iq_addr_gpr_mask   = skid_valid ? skid_addr_gmask : d2_addr_gmask_in;

    wire       iq_can_ea_fwd      = (iq_fast_amode == ADDR_EA) && iq_fast_uses_addr;
    wire [7:0] e_agi_gpr_mask     = use_raw_gpr ? 8'd0
                                  : (ex_wb_non_ptr_mask_r & ~((e_ea_fwd_active && iq_can_ea_fwd) ? ex_ld32_fwd_mask_r : 8'd0));
    wire       e_str_ea_hazard    = !use_raw_gpr && (
                                    (ex_adv_esi_r && (iq_fast_amode != ADDR_ESI) && iq_addr_gpr_mask[6]) ||
                                    ((ex_adv_edi_r || sec_is_st_edi_w) && (iq_fast_amode != ADDR_EDI) && iq_addr_gpr_mask[7]) ||
                                    (ex_esp_no_fwd && (iq_fast_amode != ADDR_STACK) && iq_addr_gpr_mask[4]) ||
                                    ((ex_uop.op == OP_FLAGS_CTL) && (ex_adv_esi_r || ex_adv_edi_r)));

    wire       m_modifies_esp     = m_r.dec.modifies_esp;
    wire       m_esp_no_fwd       = m_modifies_esp && !cur_stack32;
    wire [7:0] m_agi_gpr_mask     = !m_valid_r ? 8'd0
                                  : ((m_r.dec.wb_non_ptr_mask & ~(iq_can_ea_fwd ? m_r.ea_fwd_mask : 8'd0)) |
                                     {m_r.dec.adv_edi || ((m_r.uop.sec_op == SEC_ST_EDI) && (m_r.uop.mem_op != MEM_POP)), m_r.dec.adv_esi, 6'd0});
    wire       m_str_ea_hazard    = m_valid_r && (m_esp_no_fwd && (iq_fast_amode != ADDR_STACK) && iq_addr_gpr_mask[4]);
    wire       iq_agi_hazard      = (((e_agi_gpr_mask | m_agi_gpr_mask) & iq_addr_gpr_mask) != 8'd0) ||
                                    e_str_ea_hazard || m_str_ea_hazard;

    wire       cur_is_br_op        = ex_is_br_op_r;
    wire       ex_writes_tmpa      = (ex_uop.dst == REG_TMPA) || (ex_uop.sec_op == SEC_TMPA_STEP);
    wire       cur_modifies_seg    = ex_seg_or_sys_op_r || cur_is_br_op;
    // Pure-FF speculative branch-hit check (0 fres_r/Equal5/eflags_arch/32b-compare on e_can_chain_m -> ag_to_e_fire!)
    // On a mispredicted OP_JCC_REL or RSB-miss OP_RET_NEAR, only ~10 control FFs are squashed at the bottom of always_ff!
    wire       br_rel_pred_hit      = ex_pred_taken &&
                                      ((!rel_br_fault && ex_rel_pred_eq_r &&
                                        ((ex_uop.op == OP_JMP_REL) || (ex_uop.op == OP_CALL_REL) ||
                                         (ex_uop.op == OP_JCC_REL))) ||
                                       ((ex_state == EX_PRI_WR) && !pri_fault_r && pri_br_tgt_eq_r &&
                                        ((ex_uop.op == OP_JMP_NEAR_ABS) || (ex_uop.op == OP_CALL_NEAR_ABS) ||
                                         (ex_uop.op == OP_RET_NEAR))) ||
                                       ((ex_state == EX_EXEC_CORE) && (ex_uop.op == OP_RET_NEAR)));
    wire       cur_blocks_chain     = ex_seg_or_sys_op_r ||
                                      (cur_is_br_op && !((ex_uop.op == OP_JCC_REL && !ex_pred_taken && !rel_br_fault) ||
                                                         br_rel_pred_hit));

    // Next MSROM uop candidate (uc_q_a = next_uaddr / call_uip)
    z486_uop_t ms_uop_a;
    assign ms_uop_a    = z486_uop_t'(uc_q_a);
    wire [7:0] ms_a_amask    = uop_addr_gpr_mask_fn(ms_uop_a, ex_mar, ex_ea_ctl, ms_uop_a.addr_mode, ms_uop_a.op == OP_LEAVE);
    wire       ms_str_ea_haz = (ex_adv_esi_r && (ms_uop_a.addr_mode != ADDR_ESI) && ms_a_amask[6]) ||
                               ((ex_adv_edi_r || sec_is_st_edi_w) && (ms_uop_a.addr_mode != ADDR_EDI) && ms_a_amask[7]) ||
                               (ex_esp_no_fwd && (ms_uop_a.addr_mode != ADDR_STACK) && ms_a_amask[4]);
    wire       ms_a_hazard   = ((ex_wb_non_ptr_mask & ms_a_amask) != 8'd0) || ms_str_ea_haz ||
                               (ex_writes_tmpa && (ms_uop_a.addr_mode == ADDR_TMPA)) ||
                               cur_modifies_seg;
    // Allow 1-cycle/iter REP STOS/MOVS/LODS streaming (UCOND_REP_CONT, pure-FF jcc_ecx_zero) and
    // zero-bubble REP entry/exit (UCOND_ECX_NZ / UCOND_ECX_Z) while keeping ALU -> ZF decoupled!
    wire       jcc_rep_cont_ok = (ex_uop.ucond == UCOND_REP_CONT) && !jcc_ecx_zero &&
                                 !((!single_step && ((intr && EFLAGS[EFL_BIT_IF]) || (nmi_pend_now && !nmi_blocked))) || dbg_data_trap_hit);
    wire       jcc_ecx_fast_ok = ((ex_uop.ucond == UCOND_ECX_NZ) && !jcc_ecx_zero) ||
                                 ((ex_uop.ucond == UCOND_ECX_Z)  &&  jcc_ecx_zero);
    wire       ms_can_stream   = ((ex_uop.flow_op != FLOW_JCC) || jcc_rep_cont_ok || jcc_ecx_fast_ok) && !cur_modifies_seg &&
                                 (!uop_has_mem_addr_fn(ms_uop_a) || !ms_a_hazard);

    // ONE Single Shared Candidate Address & Operand Predecode Calculator
    // Pure registered use_ms_cand_r eliminates ex_state[0] -> Mux313 (3.5 ns) before calc_uop_addr_fn!
    wire        use_ms_cand  = use_ms_cand_r;
    z486_uop_t    cand_uop_in;
    z486_mar_t    cand_mar_in;
    z486_ea_ctl_t iq_ea_ctl_w, cand_ea_ctl;
    assign      iq_ea_ctl_w  = skid_valid ? skid_ea_ctl : d2_ea_ctl_in;
    assign      cand_uop_in  = use_ms_cand ? ms_uop_a  : iq_uop;
    assign      cand_mar_in  = use_ms_cand ? ex_mar    : iq_mar;
    assign      cand_ea_ctl  = use_ms_cand ? ex_ea_ctl : iq_ea_ctl_w;
    logic        cand_slin;
    logic [2:0]  cand_sidx;
    logic [31:0] cand_off, cand_lin, cand_ea_lin32, cand_lin_alt, cand_ea_off;
    logic        cand_use_fast_lin32;
    logic        cand_aesi, cand_aedi;
    logic [1:0]  cand_sz, cand_sa_sz;
    logic [3:0]  cand_bytes, cand_vipt_bytes;
    logic [5:0]  cand_sb_code;
    wire         cand_is_x87_prep_st = (cand_uop_in.op == OP_X87_DISPATCH) && (cand_uop_in.imm15 == X87_PREP_STORE);
    wire [10:0]  cand_fop_w          = (!cand_mar_in.pfx_0f && (cand_mar_in.opcode[7:3] == 5'b11011))
                                     ? {cand_mar_in.opcode[2:0], cand_mar_in.mod, cand_mar_in.reg_f, cand_mar_in.rm} : 11'd0;
    wire         cand_x87_is_cmd_reg = (cand_uop_in.op == OP_X87_DISPATCH) && (cand_uop_in.imm15 == X87_CMD) &&
                                       (cand_fop_w[7:6] == 2'b11) &&
                                       !((cand_fop_w[10:8] == 3'd7) && (cand_fop_w[7:0] == 8'hE0)) &&
                                       !((cand_fop_w[10:8] == 3'd3) && (cand_fop_w[7:0] >= 8'hE0) && (cand_fop_w[7:0] <= 8'hE4));
    wire         cand_x87_is_pop     = (cand_uop_in.op == OP_X87_DISPATCH) && (cand_uop_in.imm15 == X87_COMMIT_POP);
    wire         cand_x87_is_fnstsw  = (cand_uop_in.op == OP_X87_DISPATCH) && (cand_uop_in.imm15 == X87_FNSTSW_AX) &&
                                       (cand_fop_w == 11'h7E0);
    wire         cand_x87_is_m32     = (cand_uop_in.op == OP_X87_DISPATCH) && (cand_uop_in.imm15 == X87_CMD) &&
                                       (cand_fop_w[7:6] != 2'b11) &&
                                       ((cand_fop_w[10:8] == 3'd0) || ((cand_fop_w[10:8] == 3'd1) && (cand_fop_w[5:3] == 3'd0)) ||
                                        (cand_fop_w[10:8] == 3'd2) || ((cand_fop_w[10:8] == 3'd3) && (cand_fop_w[5:3] == 3'd0)));
    wire         cand_x87_is_st32    = (cand_uop_in.op == OP_X87_DISPATCH) && (cand_uop_in.imm15 == X87_ST32);
    wire         cand_x87_nonwaiting =
        (((cand_fop_w[10:8] == 3'd1) || (cand_fop_w[10:8] == 3'd5)) && (cand_fop_w[7:6] != 2'b11) && (cand_fop_w[5:3] >= 3'd6)) ||
        ((cand_fop_w[10:8] == 3'd7) && (cand_fop_w[7:0] == 8'hE0)) ||
        ((cand_fop_w[10:8] == 3'd3) && (cand_fop_w[7:0] >= 8'hE0) && (cand_fop_w[7:0] <= 8'hE4));
    wire         cand_x87_updates_ptrs =
        !(((cand_fop_w[10:8] == 3'd1) || (cand_fop_w[10:8] == 3'd5)) && (cand_fop_w[7:6] != 2'b11) && (cand_fop_w[5:3] >= 3'd4)) &&
        !((cand_fop_w[10:8] == 3'd3) && (cand_fop_w[7:0] >= 8'hE0) && (cand_fop_w[7:0] <= 8'hE4)) &&
        !((cand_fop_w[10:8] == 3'd7) && (cand_fop_w[7:0] == 8'hE0));
    wire [3:0]   cand_x87_prep_sb    = (cand_fop_w[10:8] == 3'd7 && (cand_fop_w[5:3] == 3'd2 || cand_fop_w[5:3] == 3'd3)) ? 4'd2 :
                                       (cand_fop_w[10:8] == 3'd1 || (cand_fop_w[10:8] == 3'd3 && cand_fop_w[5:3] != 3'd7)) ? 4'd4 : 4'd8;
    wire [7:0]   cand_wb_non_ptr_mask = uop_wb_non_ptr_mask_fn(cand_uop_in, cand_mar_in);
    wire         cand_is_latch_wb     = uop_is_latch_wb_fn(cand_uop_in, cs_limit_max_r, cs_limit_ge64k_r, cand_mar_in.osz32);
    wire [5:0]   cand_eff_op          = resolve_eff_op_fn(cand_uop_in.op, cand_mar_in);
    wire         cand_alu_is_sub      = (cand_eff_op == OP_SUB) || (cand_eff_op == OP_CMP) ||
                                        (cand_eff_op == OP_SBB) || (cand_eff_op == OP_DEC) || (cand_eff_op == OP_NEG);
    wire         cand_alu_use_cf      = (cand_eff_op == OP_ADC) || (cand_eff_op == OP_SBB);
    wire         cand_is_cmpxchg      = (cand_uop_in.op == OP_CMPXCHG_STEP);
    wire         cand_is_load_mem     = (cand_uop_in.mem_op == MEM_LOAD)        || (cand_uop_in.mem_op == MEM_POP)         ||
                                        (cand_uop_in.mem_op == MEM_LOAD_ZEXT8)  || (cand_uop_in.mem_op == MEM_LOAD_SEXT8)  ||
                                        (cand_uop_in.mem_op == MEM_LOAD_ZEXT16) || (cand_uop_in.mem_op == MEM_LOAD_SEXT16) ||
                                        (cand_uop_in.mem_op == MEM_LOAD_SYS);
    wire         cand_is_pure_load    = (cand_uop_in.mem_op == MEM_LOAD       || cand_uop_in.mem_op == MEM_POP        ||
                                         cand_uop_in.mem_op == MEM_LOAD_ZEXT8 || cand_uop_in.mem_op == MEM_LOAD_SEXT8 ||
                                         cand_uop_in.mem_op == MEM_LOAD_ZEXT16|| cand_uop_in.mem_op == MEM_LOAD_SEXT16||
                                         cand_uop_in.mem_op == MEM_LOAD_SYS) &&
                                        ((cand_uop_in.dst < 6'd20) || (cand_uop_in.dst == REG_T0)) &&
                                        (cand_uop_in.sec_op != SEC_PUSH) && (cand_uop_in.sec_op != SEC_ST_EDI) &&
                                        (cand_uop_in.sec_op != SEC_XCHG_REG) && (cand_uop_in.flag_ctl == FLG_NONE) &&
                                        ((cand_uop_in.op == OP_LEAVE) ||
                                         ((cand_uop_in.src_a == REG_MEM_VAL) &&
                                          (cand_uop_in.op == OP_MOV || cand_uop_in.op == OP_MOVZX8 || cand_uop_in.op == OP_MOVSX8 ||
                                           cand_uop_in.op == OP_MOVZX16 || cand_uop_in.op == OP_MOVSX16)));
    wire [2:0]   cand_load_fmt        = (cand_uop_in.mem_op == MEM_LOAD_ZEXT8  || cand_uop_in.op == OP_MOVZX8)  ? 3'd1 :
                                        (cand_uop_in.mem_op == MEM_LOAD_SEXT8  || cand_uop_in.op == OP_MOVSX8)  ? 3'd2 :
                                        (cand_uop_in.mem_op == MEM_LOAD_ZEXT16 || cand_uop_in.op == OP_MOVZX16) ? 3'd3 :
                                        (cand_uop_in.mem_op == MEM_LOAD_SEXT16 || cand_uop_in.op == OP_MOVSX16) ? 3'd4 : 3'd0;
    wire [2:0]   cand_sa_sidx         = (cand_uop_in.src_a == REG_MAR_SREG) ? cand_mar_in.sreg_idx : 3'(cand_uop_in.src_a - REG_ES);
    wire         cand_is_store_mem    = (cand_uop_in.mem_op == MEM_STORE) || (cand_uop_in.mem_op == MEM_RMW) ||
                                        (cand_uop_in.mem_op == MEM_PUSH)  || (cand_uop_in.mem_op == MEM_STORE_SYS);
    wire         cand_has_sec_wr      = (cand_uop_in.sec_op == SEC_PUSH) || (cand_uop_in.sec_op == SEC_ST_EDI);
    wire         cand_is_br_op        = (cand_uop_in.op == OP_JCC_REL)       || (cand_uop_in.op == OP_JMP_REL) ||
                                        (cand_uop_in.op == OP_JMP_NEAR_ABS)  || (cand_uop_in.op == OP_CALL_REL) ||
                                        (cand_uop_in.op == OP_CALL_NEAR_ABS) || (cand_uop_in.op == OP_RET_NEAR) ||
                                        (cand_uop_in.op == OP_LOOP);
    wire         cand_is_x87_op       = (cand_uop_in.op == OP_X87_DISPATCH) ||
                                        (cand_uop_in.op == OP_SYS_OP && cand_uop_in.imm15 == SYS_WAIT_FPU);
    wire         cand_is_pm_op        = (cand_uop_in.op == OP_DESC_OP)    ||
                                        (cand_uop_in.op == OP_PROT_QUERY) ||
                                        (cand_uop_in.op == OP_SYS_OP   && cand_uop_in.imm15 == SYS_IO_PERM_CHK) ||
                                        (cand_uop_in.op == OP_EVENT_OP && cand_uop_in.imm15 == EVT_SW_INT_PREP) ||
                                        (cand_uop_in.op == OP_FLAGS_CTL && cand_uop_in.imm15 == FCTL_IRET_COMMIT && pe && !vm);
    wire         cand_is_aam_op       = (cand_uop_in.op == OP_BCD && cand_uop_in.imm15 == BCD_AAM);
    wire         cand_is_wbinvd       = (cand_uop_in.op == OP_SYS_OP && cand_uop_in.imm15 == SYS_WBINVD);
    wire         cand_is_lea          = (cand_uop_in.op == OP_LEA);
    wire         cand_seg_or_sys_op   = (cand_uop_in.op == OP_SEG_LOAD_RM) || cand_is_pm_op ||
                                        (cand_uop_in.op == OP_FLAGS_CTL)   || (cand_uop_in.op == OP_SYS_OP) ||
                                        (cand_uop_in.op == OP_EVENT_OP)    || (cand_uop_in.op == OP_BOUND);
    z486_uop_dec_t cand_dec;
    logic        cand_sa_gpr, cand_sa_hi8, cand_sb_gpr, cand_sb_hi8, cand_dst_gpr, cand_dst_hi8;
    logic [2:0]  cand_sa_idx, cand_sa_sel, cand_sa_sub, cand_sb_idx, cand_sb_sub, cand_dst_idx;
    logic [2:0]  cand_fsh_hi_sel, cand_fsh_lo_sel;
    logic [1:0]  cand_wb_sz, cand_sb_sel;
    logic [7:0]  cand_ea_fwd_mask, cand_ld32_fwd_mask;
    logic        cand_ea_fwd_en, cand_ld32_fwd_en;
    logic signed [5:0] cand_sp_delta, cand_e_sp_delta;
    logic [31:0] cand_rel_tgt;
    logic        cand_is_fast_shxd, cand_is_fast_shift, cand_is_eu2_op, cand_is_multi_ex;
    logic        cand_fsh_shxd, cand_fsh_rot, cand_fsh_right, cand_fsh_sar, cand_fsh_use_cl, cand_fsh_rc1;
    logic [4:0]  cand_fsh_imm_cnt;

    wire [2:0]  iq_fast_seg_sel    = (iq_fast_amode == ADDR_STACK) ? SEG_SS :
                                     (iq_fast_amode == ADDR_EDI)   ? SEG_ES : SEG_DEFAULT;
    wire [2:0]  cand_fast_amode    = use_ms_cand ? ms_uop_a.addr_mode            : iq_fast_amode;
    wire [2:0]  cand_fast_seg_sel  = use_ms_cand ? ms_uop_a.seg_sel              : iq_fast_seg_sel;
    wire        cand_fast_is_push    = use_ms_cand ? (ms_uop_a.mem_op == MEM_PUSH) : iq_fast_is_push;
    wire        cand_fast_is_leave   = use_ms_cand ? (ms_uop_a.op == OP_LEAVE)     : iq_fast_is_leave;
    wire        cand_fast_is_pop_mem = use_ms_cand ? 1'b0                          : iq_fast_is_pop_mem;
    wire [26:0] ag_cs_meip_blk_w     = segs[ZSEG_CS].base[31:5] + iq_macro_eip[31:5];
    wire [31:0] ag_next_eip_raw_w    = iq_macro_eip + {28'd0, iq_mar.insn_len};

    // Direct 3-bit index forward hits off pure-FF iq_ea_ctl_w (cuts 8:1 mask muxes off use_ms_cand_r -> vipt_tlb_w0!)
    wire        ea_m_fwd_en_w = !use_ms_cand_r && m_valid_r && m_r.ea_fwd_en;
    wire        ea_e_fwd_en_w = !use_ms_cand_r && e_ea_fwd_active && ex_ld32_fwd_en_r;
    wire        ea_ix_m_hit_w = ea_m_fwd_en_w && (iq_ea_ctl_w.ix_idx == m_r.dst_idx);
    wire        ea_ix_e_hit_w = ea_e_fwd_en_w && (iq_ea_ctl_w.ix_idx == ex_dst_idx_r);
    wire        ea_bs_m_hit_w = ea_m_fwd_en_w && (iq_ea_ctl_w.bs_idx == m_r.dst_idx);
    wire        ea_bs_e_hit_w = ea_e_fwd_en_w && (iq_ea_ctl_w.bs_idx == ex_dst_idx_r);

    always_comb begin
        logic [31:0] cand_neip_raw, cand_neip, cand_rel_sum;
        calc_uop_addr_fn(cand_uop_in, cand_mar_in, cand_ea_ctl,
                         cand_fast_amode, cand_fast_seg_sel, ms_uop_a.seg_sel, cand_fast_is_push, cand_fast_is_leave, cand_fast_is_pop_mem,
                         gm, fast_ptr_esi, fast_ptr_edi,
                         ea_ix_m_hit_w, ea_ix_e_hit_w, ea_bs_m_hit_w, ea_bs_e_hit_w,
                         m_r.mem_off, e_ea_fwd_val_w,
                         segs, tmpa, ss_base_plus_sp_w, e_sp_delta_w, m_sp_delta_w,
                         cand_slin, cand_sidx, cand_off, cand_lin, cand_ea_lin32, cand_use_fast_lin32, cand_lin_alt, cand_ea_off, cand_aesi, cand_aedi);

        cand_sz       = resolve_sz_fn(cand_mar_in, segs[ZSEG_SS].flags[7], cand_uop_in.sz_mode);
        cand_neip_raw = (use_ms_cand ? macro_eip : iq_macro_eip) + {28'd0, cand_mar_in.insn_len};
        cand_neip     = (cur_cs32_now || (cand_sz == 2'd2)) ? cand_neip_raw : {16'd0, cand_neip_raw[15:0]};
        cand_rel_sum  = cand_neip + cand_mar_in.imm;
        cand_rel_tgt  = (cand_sz == 2'd1) ? {16'd0, cand_rel_sum[15:0]} : cand_rel_sum;
        if (cand_is_aam_op ||
            ((cand_sz == 2'd0) && (cand_uop_in.op == OP_MUL || cand_uop_in.op == OP_IMUL ||
                                   cand_uop_in.op == OP_DIV || cand_uop_in.op == OP_IDIV))) begin
            cand_wb_sz = 2'd1;
        end else begin
            cand_wb_sz = cand_sz;
        end
        cand_bytes      = 4'd1 << cand_sz;
        cand_vipt_bytes = cand_is_x87_prep_st ? cand_x87_prep_sb :
                          (cand_uop_in.mem_op == MEM_LOAD_ZEXT8  || cand_uop_in.mem_op == MEM_LOAD_SEXT8)  ? 4'd1 :
                          (cand_uop_in.mem_op == MEM_LOAD_ZEXT16 || cand_uop_in.mem_op == MEM_LOAD_SEXT16) ? 4'd2 :
                          cand_bytes;
        cand_sb_code    = eff_src_b_code_fn(cand_uop_in);

        cand_sa_sz = cand_sz;
        if (cand_uop_in.op == OP_MOVZX8 || cand_uop_in.op == OP_MOVSX8)       cand_sa_sz = 2'd0;
        else if (cand_uop_in.op == OP_MOVZX16 || cand_uop_in.op == OP_MOVSX16) cand_sa_sz = 2'd1;
        else if ((cand_uop_in.op == OP_DIV || cand_uop_in.op == OP_IDIV) && cand_sz == 2'd0) cand_sa_sz = 2'd1;
        else if (cand_uop_in.mem_op == MEM_IO_RD || cand_uop_in.mem_op == MEM_IO_WR ||
                 (cand_uop_in.op == OP_SYS_OP && cand_uop_in.imm15 == SYS_IO_PERM_CHK)) cand_sa_sz = 2'd1;

        decode_reg_dst_fn(cand_uop_in.src_a, (cand_sa_sz == 2'd0), cand_mar_in,
                          cand_sa_gpr, cand_sa_idx, cand_sa_hi8);
        decode_reg_dst_fn(cand_sb_code, (cand_sz == 2'd0), cand_mar_in,
                          cand_sb_gpr, cand_sb_idx, cand_sb_hi8);
        decode_reg_dst_fn(cand_uop_in.dst, (cand_wb_sz == 2'd0), cand_mar_in,
                          cand_dst_gpr, cand_dst_idx, cand_dst_hi8);

        // Full 32-bit bypass for 32-bit EA (or >=16-bit in 16-bit EA) enables flat 1-LUT forward mux!
        cand_ea_fwd_en     = cand_is_lea && cand_dst_gpr && (cand_dst_idx != 3'd4) && (cand_wb_sz == 2'd2);
        cand_ld32_fwd_en   = ((cand_is_pure_load && (cand_uop_in.op != OP_LEAVE)) || cand_is_lea) &&
                             cand_dst_gpr && (cand_dst_idx != 3'd4) && (cand_wb_sz == 2'd2);
        cand_ea_fwd_mask   = cand_ea_fwd_en   ? (8'd1 << cand_dst_idx) : 8'd0;
        cand_ld32_fwd_mask = cand_ld32_fwd_en ? (8'd1 << cand_dst_idx) : 8'd0;
        if ((cand_uop_in.sec_op == SEC_PUSH) || (cand_uop_in.mem_op == MEM_PUSH)) begin
            cand_sp_delta   = -$signed({2'b00, cand_bytes});
            cand_e_sp_delta = -$signed({2'b00, cand_bytes});
        end else if ((cand_uop_in.mem_op == MEM_POP) && (cand_uop_in.sec_op != SEC_ESP_ADD_IMM) &&
                     !(cand_dst_gpr && (cand_dst_idx == 3'd4))) begin
            cand_sp_delta   = $signed({2'b00, cand_bytes});
            cand_e_sp_delta = $signed({2'b00, cand_bytes});
        end else begin
            cand_sp_delta   = 6'sd0;
            cand_e_sp_delta = (cand_uop_in.mem_op == MEM_POP) ? $signed({2'b00, cand_bytes}) : 6'sd0;
        end

        cand_sa_sel     = 3'd0;
        cand_sa_sub     = 3'd0;
        if (!cand_sa_gpr) begin
            case (cand_uop_in.src_a)
                REG_MEM_VAL:  cand_sa_sel = 3'd1;
                REG_NONE, REG_ZERO: begin cand_sa_sel = 3'd2; cand_sa_sub = 3'd0; end
                REG_ONES:     begin cand_sa_sel = 3'd2; cand_sa_sub = 3'd1; end
                REG_IMM_MAR:  begin cand_sa_sel = 3'd2; cand_sa_sub = 3'd2; end
                REG_IMM_MAR2: begin cand_sa_sel = 3'd2; cand_sa_sub = 3'd3; end
                REG_IMM_UOP:  begin cand_sa_sel = 3'd2; cand_sa_sub = 3'd4; end
                REG_OSZ_BYTES:begin cand_sa_sel = 3'd2; cand_sa_sub = 3'd5; end
                REG_T0, REG_T1, REG_T2, REG_T3: begin
                    cand_sa_sel = 3'd3;
                    cand_sa_sub = {1'b0, 2'(cand_uop_in.src_a - REG_T0)};
                end
                REG_MAR_SREG,
                REG_ES, REG_CS, REG_SS, REG_DS,
                REG_FS, REG_GS, REG_TR, REG_LDTR: begin
                    cand_sa_sel = 3'd4;
                end
                REG_TMPA:      begin cand_sa_sel = 3'd5; cand_sa_sub = 3'd0; end
                REG_TMP_SEL:   begin cand_sa_sel = 3'd5; cand_sa_sub = 3'd1; end
                REG_NEXT_EIP:  begin cand_sa_sel = 3'd6; cand_sa_sub = 3'd0; end
                REG_MACRO_EIP: begin cand_sa_sel = 3'd6; cand_sa_sub = 3'd1; end
                REG_CR0:       cand_sa_sel = 3'd7;
                default:       begin cand_sa_sel = 3'd2; cand_sa_sub = 3'd0; end
            endcase
        end

        cand_sb_sel   = 2'd0;
        cand_sb_sub   = 3'd0;
        if (!cand_sb_gpr) begin
            case (cand_sb_code)
                REG_NONE, REG_ZERO: begin cand_sb_sel = 2'd1; cand_sb_sub = 3'd0; end
                REG_ONES:           begin cand_sb_sel = 2'd1; cand_sb_sub = 3'd1; end
                REG_IMM_MAR:        begin cand_sb_sel = 2'd1; cand_sb_sub = 3'd2; end
                REG_IMM_UOP:        begin cand_sb_sel = 2'd1; cand_sb_sub = 3'd3; end
                REG_OSZ_BYTES:      begin cand_sb_sel = 2'd1; cand_sb_sub = 3'd4; end
                REG_MEM_VAL:        cand_sb_sel = 2'd2;
                REG_T0:             begin cand_sb_sel = 2'd3; cand_sb_sub = 3'd0; end
                REG_T1:             begin cand_sb_sel = 2'd3; cand_sb_sub = 3'd1; end
                REG_NEXT_EIP:       begin cand_sb_sel = 2'd3; cand_sb_sub = 3'd2; end
                REG_ASZ_STRIDE:     begin cand_sb_sel = 2'd3; cand_sb_sub = 3'd3; end
                default:            begin cand_sb_sel = 2'd1; cand_sb_sub = 3'd0; end
            endcase
        end

        cand_fsh_shxd    = (cand_uop_in.op == OP_SHLD) || (cand_uop_in.op == OP_SHRD);
        cand_fsh_rot     = !cand_fsh_shxd && !cand_mar_in.reg_f[2];
        cand_fsh_right   = cand_fsh_shxd ? (cand_uop_in.op == OP_SHRD) : cand_mar_in.reg_f[0];
        cand_fsh_sar     = !cand_fsh_shxd && (cand_mar_in.reg_f == 3'd7);
        cand_fsh_use_cl  = cand_fsh_shxd ? cand_mar_in.opcode[0]
                                         : !((cand_uop_in.src_b == REG_IMM_MAR) || (cand_uop_in.src_b == REG_IMM_UOP));
        cand_fsh_imm_cnt = (cand_fsh_shxd || (cand_uop_in.src_b == REG_IMM_MAR))
                         ? cand_mar_in.imm[4:0] : cand_uop_in.imm15[4:0];
        cand_fsh_rc1     = !cand_fsh_shxd && (cand_mar_in.reg_f[2:1] == 2'b01) &&
                           !cand_fsh_use_cl && (cand_fsh_imm_cnt == 5'd1);
        cand_is_fast_shxd  = cand_sa_gpr && cand_sb_gpr && ((cand_sz == 2'd1) || (cand_sz == 2'd2)) &&
                             !cand_is_load_mem && !cand_is_store_mem &&
                             ((cand_uop_in.op == OP_SHLD) || (cand_uop_in.op == OP_SHRD));
        cand_is_fast_shift = cand_is_fast_shxd ||
                             (cand_sa_gpr && (cand_sz != 2'd3) && !cand_is_load_mem && !cand_is_store_mem &&
                              (cand_uop_in.op == OP_SHIFT_MAR) && (cand_mar_in.reg_f[2] || !cand_mar_in.reg_f[1] || cand_fsh_rc1) &&
                              (cand_uop_in.flag_ctl == FLG_SHIFT));
        cand_is_eu2_op     = !cand_is_fast_shift && (
                             (cand_uop_in.op == OP_SHIFT_MAR) || (cand_uop_in.op == OP_SHL)  ||
                             (cand_uop_in.op == OP_SHR)       || (cand_uop_in.op == OP_SAR)  ||
                             (cand_uop_in.op == OP_SHLD)      || (cand_uop_in.op == OP_SHRD) ||
                             (cand_uop_in.op == OP_MUL)       || (cand_uop_in.op == OP_IMUL) ||
                             (cand_uop_in.op == OP_DIV)       || (cand_uop_in.op == OP_IDIV));
        cand_is_multi_ex   = cand_is_eu2_op || cand_is_x87_op || cand_is_pm_op || cand_is_aam_op || cand_is_wbinvd;
        if (!cand_fsh_right) begin
            cand_fsh_hi_sel = cand_fsh_rot ? 3'd1 : 3'd0;
            cand_fsh_lo_sel = cand_fsh_shxd ? 3'd3 : (cand_fsh_rot ? 3'd1 : 3'd5);
        end else begin
            cand_fsh_hi_sel = cand_fsh_shxd ? 3'd2 : (cand_fsh_rot ? 3'd1 : (cand_fsh_sar ? 3'd3 : 3'd4));
            cand_fsh_lo_sel = cand_fsh_shxd ? 3'd4 : (cand_fsh_rot ? 3'd1 : (cand_fsh_sar ? 3'd2 : 3'd0));
        end

        cand_dec.sz              = cand_sz;
        cand_dec.wb_sz           = cand_wb_sz;
        cand_dec.sa_sz           = cand_sa_sz;
        cand_dec.sa_gpr          = cand_sa_gpr;
        cand_dec.sa_mem          = (cand_uop_in.src_a == REG_MEM_VAL);
        cand_dec.sa_meip         = (cand_uop_in.src_a == REG_MACRO_EIP);
        cand_dec.sa_hi8          = cand_sa_hi8;
        cand_dec.sa_sidx         = cand_sa_sidx;
        cand_dec.sa_sel          = cand_sa_sel;
        cand_dec.sa_sub          = cand_sa_sub;
        cand_dec.sb_hi8          = cand_sb_hi8;
        cand_dec.sb_idx          = cand_sb_idx;
        cand_dec.sb_sub          = cand_sb_sub;
        cand_dec.sb_sel          = cand_sb_sel;
        cand_dec.bytes           = cand_bytes;
        cand_dec.is_x87_prep_st  = cand_is_x87_prep_st;
        cand_dec.x87_is_cmd_reg  = cand_x87_is_cmd_reg;
        cand_dec.x87_is_pop      = cand_x87_is_pop;
        cand_dec.x87_is_fnstsw   = cand_x87_is_fnstsw;
        cand_dec.x87_is_m32      = cand_x87_is_m32;
        cand_dec.x87_is_st32     = cand_x87_is_st32;
        cand_dec.x87_nonwaiting  = cand_x87_nonwaiting;
        cand_dec.x87_updates_ptrs= cand_x87_updates_ptrs;
        cand_dec.wb_non_ptr_mask = cand_wb_non_ptr_mask;
        cand_dec.ld32_fwd_mask   = cand_ld32_fwd_mask;
        cand_dec.ld32_fwd_en     = cand_ld32_fwd_en;
        cand_dec.dst_idx         = cand_dst_idx;
        cand_dec.is_lea          = cand_is_lea;
        cand_dec.is_latch_wb     = cand_is_latch_wb ||
                                   ((cand_uop_in.op == OP_JCC_REL) && (cand_rel_tgt > cs_limit));
        cand_dec.is_fast_shift   = cand_is_fast_shift;
        cand_dec.is_eu2_op       = cand_is_eu2_op;
        cand_dec.is_pm_op        = cand_is_pm_op;
        cand_dec.is_multi_ex     = cand_is_multi_ex;
        cand_dec.has_sec_wr      = cand_has_sec_wr;
        cand_dec.is_br_op        = cand_is_br_op;
        cand_dec.seg_or_sys_op   = cand_seg_or_sys_op;
        cand_dec.jcc_dec_ecx_base= (cand_uop_in.sec_op == SEC_DEC_ECX) ||
                                   ((cand_uop_in.op == OP_DEC) && (cand_uop_in.dst == REG_ECX));
        cand_dec.sec_is_st_edi_op= (cand_uop_in.sec_op == SEC_ST_EDI);
        cand_dec.fsh_use_cl      = cand_fsh_use_cl;
        cand_dec.fsh_right       = cand_fsh_right;
        cand_dec.fsh_rot         = cand_fsh_rot;
        cand_dec.fsh_shxd        = cand_fsh_shxd;
        cand_dec.fsh_sar         = cand_fsh_sar;
        cand_dec.fsh_rc1         = cand_fsh_rc1;
        cand_dec.fsh_imm_cnt     = cand_fsh_imm_cnt;
        cand_dec.fsh_hi_sel      = cand_fsh_hi_sel;
        cand_dec.fsh_lo_sel      = cand_fsh_lo_sel;
        cand_dec.eff_op          = cand_eff_op;
        cand_dec.alu_is_sub      = cand_alu_is_sub;
        cand_dec.alu_use_cf      = cand_alu_use_cf;
        cand_dec.is_cmpxchg      = cand_is_cmpxchg;
        cand_dec.seg_lin         = cand_slin;
        cand_dec.eff_seg         = cand_sidx;
        cand_dec.is_load_mem     = cand_is_load_mem;
        cand_dec.is_store_mem    = cand_is_store_mem;
        cand_dec.is_pure_load    = cand_is_pure_load;
        cand_dec.dst_hi8         = cand_dst_hi8;
        cand_dec.load_fmt        = cand_load_fmt;
        cand_dec.adv_esi         = cand_aesi;
        cand_dec.adv_edi         = cand_aedi;
        cand_dec.modifies_esp    = (cand_uop_in.sec_op == SEC_PUSH) || (cand_uop_in.mem_op == MEM_PUSH) ||
                                   (cand_uop_in.mem_op == MEM_POP)  || (cand_uop_in.op == OP_LEAVE);
        cand_dec.rel_tgt         = ((cand_uop_in.mem_op == MEM_POP) && (cand_uop_in.sec_op == SEC_ST_EDI))
                                 ? cand_ea_off : cand_rel_tgt;
        cand_dec.rel_fault       = (cand_rel_tgt > cs_limit);
        cand_dec.rel_pred_eq     = (cand_rel_tgt == iq_pred_tgt);
    end

    wire boundary_nmi = !single_step && nmi_pend_now && !nmi_blocked;
    wire boundary_irq = !single_step && intr && EFLAGS[EFL_BIT_IF] && !inhibit_irq;
    wire boundary_int = boundary_nmi || boundary_irq;

    // Stage-M VIPT finalization, hold-latch selection & E->M store-to-load forward/stall
    reg          m_lat_reprobe_r;
    wire         m_raw_seg_fault    = ex_vipt_seg_fault;
    wire         m_raw_ld_hit       = ex_vipt_hit;
    wire         m_raw_split_lo_hit = ex_vipt_split_lo_hit;
    wire [31:0]  m_raw_rdata        = ex_vipt_rdata;
    wire         m_raw_rd_tlb_ok    = !ex_vipt_seg_fault && vipt_single_dw_w && vipt_rd_tlb_ok_w;
    wire         m_raw_st_tlb_ok    = !ex_vipt_seg_fault && vipt_single_dw_w && vipt_wr_tlb_ok_w && !vipt_is_vga_w;
    wire         m_raw_st_vga_ok    = !ex_vipt_seg_fault && vipt_single_dw_w && vipt_wr_tlb_ok_w &&  vipt_is_vga_w;
    wire         m_raw_probe_ok     = vipt_probe_w_ok_w;
    wire         m_raw_is_vga       = vipt_is_vga_w;
    wire [31:0]  m_raw_phys         = vipt_phys_w;

    wire         e_has_live_store  = !use_raw_gpr && (cur_is_store_mem || ex_has_sec_wr_r);
    wire         m_is_ld_or_rmw    = m_r.dec.is_load_mem || m_is_rmw_w;
    wire         m_cross_dw_c      = m_r.vipt_bytes[3] ||
                                     (({1'b0, m_r.mem_lin[1:0]} + {1'b0, m_r.vipt_bytes[2:0]}) > 4'd4);
    wire         e_cross_dw_c      = cur_bytes[3] ||
                                     (({1'b0, cur_mem_lin[1:0]} + {1'b0, cur_bytes[2:0]}) > 4'd4);
    wire         m_e_addr_conflict = m_valid_r && m_is_ld_or_rmw && e_has_live_store &&
                                     ((ex_has_sec_wr_r && (ex_state != EX_SEC_WR)) ||
                                      (ex_state == EX_X87_WAIT) ||
                                      (m_r.mem_lin[11:2] == cur_mem_lin[11:2]) ||
                                      m_cross_dw_c || e_cross_dw_c);
    wire [31:0]  e_non_alu_st_val  = (ex_state == EX_SEC_WR) ? (ex_sec_from_mem_r ? mem_val_r : pri_res_r) :
                                     (ex_uop.op == OP_CALL_REL)
                                   ? ((ex_sz_r == 2'd1) ? {16'd0, cur_next_eip[15:0]} : cur_next_eip)
                                   : cur_src_a;
    wire         e_can_exact_fwd   = !use_raw_gpr &&
                                     ((((ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE)) &&
                                       cur_is_only_st && !ex_has_sec_wr_r && !cur_is_multi_ex && !cur_is_latch_wb &&
                                       !ex_run_st_fault && ((ex_uop.op == OP_MOV) || (ex_uop.op == OP_CALL_REL))) ||
                                      (ex_state == EX_SEC_WR)) &&
                                     e_vipt_ok && !e_seg_fault_r && e_pre_st_hit_w;
    wire [2:0]   e_st_seg_eff      = (ex_state == EX_SEC_WR) ? ex_vipt_seg_r : ex_eff_seg_r;
    wire         e_st_slin_eff     = (ex_state == EX_SEC_WR) ? 1'b0          : ex_seg_lin_r;
    wire         e_st_sys_eff      = (ex_state == EX_SEC_WR) ? 1'b0          : cur_is_sys_mem;
    // Pure-FF E->M exact store-to-load forward (100% decoupled from check_segment_access & vipt_tlb!
    // Works even when M was stalled on m_lat_reprobe_r during EX_RUN -> EX_SEC_WR, e.g. PUSH [m] -> POP [m]!)
    wire         e_m_exact_fwd     = m_valid_r && m_is_ld_or_rmw && e_can_exact_fwd &&
                                     e_st_tlb_ok_r && !e_is_vga_r &&
                                     (m_r.dec.eff_seg == e_st_seg_eff) && (m_r.dec.seg_lin == e_st_slin_eff) &&
                                     (m_is_sys_mem_w == e_st_sys_eff) &&
                                     (m_r.mem_lin == cur_mem_lin) && (m_r.vipt_bytes == ex_vipt_bytes_r);
    wire         e_m_raw_stall     = m_e_addr_conflict && !e_m_exact_fwd;

    wire         m_eff_ld_ok       = e_m_exact_fwd   ? 1'b1             : (vipt_owner_is_m ? m_raw_ld_hit       : (m_lat_valid_r && m_lat_ld_ok_r));
    wire         m_eff_split_lo_hit= e_m_exact_fwd   ? 1'b0             : (vipt_owner_is_m ? m_raw_split_lo_hit : (m_lat_valid_r && m_lat_split_lo_hit_r));
    wire [31:0]  m_eff_rdata       = e_m_exact_fwd   ? e_non_alu_st_val : (vipt_owner_is_m ? m_raw_rdata        : m_lat_rdata_r);
    wire         m_eff_seg_fault   = e_m_exact_fwd   ? 1'b0             : (vipt_owner_is_m ? m_raw_seg_fault : (m_lat_valid_r && m_lat_seg_fault_r));
    wire [7:0]   m_eff_seg_vec     = vipt_owner_is_m ? ex_vipt_seg_vec  : m_lat_seg_vec_r;
    wire         m_eff_seg_herr    = vipt_owner_is_m ? ex_vipt_seg_herr : m_lat_seg_herr_r;
    wire [15:0]  m_eff_seg_err     = vipt_owner_is_m ? ex_vipt_seg_err  : m_lat_seg_err_r;
    wire         m_eff_rd_tlb_ok   = e_m_exact_fwd   ? 1'b1             : (vipt_owner_is_m ? m_raw_rd_tlb_ok : (m_lat_valid_r && m_lat_rd_tlb_ok_r));
    wire         m_eff_st_tlb_ok   = e_m_exact_fwd   ? 1'b1             : (vipt_owner_is_m ? m_raw_st_tlb_ok : (m_lat_valid_r && m_lat_st_tlb_ok_r));
    wire         m_eff_st_vga_ok   = e_m_exact_fwd   ? 1'b0             : (vipt_owner_is_m ? m_raw_st_vga_ok : (m_lat_valid_r && m_lat_st_vga_ok_r));
    wire         m_eff_probe_ok    = e_m_exact_fwd   ? 1'b1             : (vipt_owner_is_m ? m_raw_probe_ok  : (m_lat_valid_r && m_lat_probe_w_ok_r));
    wire         m_eff_is_vga      = e_m_exact_fwd   ? 1'b0             : (vipt_owner_is_m ? m_raw_is_vga    : (m_lat_valid_r && m_lat_is_vga_r));
    wire [31:0]  m_eff_phys        = e_m_exact_fwd   ? e_phys_r         : (vipt_owner_is_m ? m_raw_phys      : m_lat_phys_r);

    // Pure-FF M->E chaining condition (100% decoupled from ex_vipt_hit / check_segment_access / vipt_tlb!)
    logic chain_ret_fire;
    always_comb begin
        chain_ret_fire = 1'b0;
        case (ex_state)
            EX_RUN: begin
                if (x87_fast_reg_fire || x87_fast_fnstsw_fire || cur_is_fast_shift || e_run_pure_ld_ret) begin
                    chain_ret_fire = 1'b1;
                end else if (!x87_need_pre && !cur_is_load_mem && !cur_is_rmw && !cur_is_probe_w &&
                             !cur_is_io_mem && !cur_is_multi_ex && !cur_is_latch_wb && !ex_has_sec_wr_r) begin
                    chain_ret_fire = !cur_is_only_st || (e_vipt_ok && !e_seg_fault_r && e_pre_st_hit_w);
                end
            end
            EX_AUTH_RD:   chain_ret_fire = mmu_auth_done && !mmu_auth_fault && cur_is_pure_load;
            EX_EXEC_CORE: begin
                if (x87_fast_m32_fire || cur_is_pure_load) begin
                    chain_ret_fire = 1'b1;
                end else if (!cur_is_multi_ex && !cur_is_latch_wb && !ex_has_sec_wr_r) begin
                    chain_ret_fire = !cur_is_store_mem || (e_vipt_ok && !e_seg_fault_r && e_pre_st_hit_w);
                end
            end
            EX_AAM_DIV:   chain_ret_fire = (aam_cnt == 4'd0);
            EX_SIDE_WAIT: chain_ret_fire = eu2_done && !eu2_div_fault && !cur_is_store_mem;
            EX_X87_WAIT:  chain_ret_fire = x87_done && !x87_irq_abort && !x87_fault && !cur_is_store_mem;
            EX_PRI_WR:    chain_ret_fire = !pri_fault_r && !ex_has_sec_wr_r &&
                                           (!cur_is_store_mem || (e_vipt_ok && !e_seg_fault_r && e_pre_st_hit_w));
            EX_SEC_WR:    chain_ret_fire = e_vipt_ok && !e_seg_fault_r && e_pre_st_hit_w;
            EX_SEC_WAIT:  chain_ret_fire = mmu_auth_done && !mmu_auth_fault &&
                                           !(!ex_sec_is_second_r && ex_has_sec_wr_r);
            default: ;
        endcase
    end

    wire chain_env_ok      = !ex_flush_v_r && !halted && !throttle_hold && !single_step &&
                             !EFLAGS[EFL_BIT_TF] && !inhibit_irq && !inhibit_tf && !nmi_pend_now &&
                             !(intr && EFLAGS[EFL_BIT_IF]) && !smc_pending_r && !smc_chain_guard && !smc_meip_guard &&
                             (!ex_pred_taken || br_rel_pred_hit) && !ex_need_cs_flush_r && !branched_this_insn &&
                             !(trap_armed && !inhibit_tf) && !dbg_data_trap_hit;
    wire idle_env_ok       = (ex_state == EX_IDLE) && !ex_flush_v_r && !halted &&
                             !throttle_hold && !(single_step && dbg_first_done) && !boundary_int;
    wire e_can_chain_m     = chain_ret_fire && ex_uop.uop_end && chain_env_ok &&
                             !cur_blocks_chain;
    wire ex_can_chain_d2   = e_can_chain_m;
    (* maxfan = 48 *) wire m_to_e_fire = m_valid_r && (!m_lat_reprobe_r || e_m_exact_fwd) && !e_m_raw_stall && (idle_env_ok || e_can_chain_m);

    wire iq_uses_vipt      = iq_fast_uses_vipt;
    wire iq_is_br_op       = iq_fast_is_br_op;
    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (reset_n && iq_valid && !iq_is_msrom && !iq_any_fault && !use_ms_cand_r) begin
            if (iq_fast_uses_vipt !== uop_uses_vipt_fn(iq_uop))
                $fatal(1, "iq_fast_uses_vipt mismatch: 0f=%b opc=%02h mod=%d reg=%d fast=%b uop=%b",
                       iq_mar.pfx_0f, iq_mar.opcode, iq_mar.mod, iq_mar.reg_f, iq_fast_uses_vipt, uop_uses_vipt_fn(iq_uop));
            if (iq_fast_is_br_op !== cand_is_br_op)
                $fatal(1, "iq_fast_is_br_op mismatch: 0f=%b opc=%02h mod=%d reg=%d fast=%b cand=%b",
                       iq_mar.pfx_0f, iq_mar.opcode, iq_mar.mod, iq_mar.reg_f, iq_fast_is_br_op, cand_is_br_op);
            if (iq_addr_gpr_mask !== uop_addr_gpr_mask_fn(iq_uop, iq_mar, iq_ea_ctl, iq_fast_amode, iq_fast_is_leave))
                $fatal(1, "iq_addr_gpr_mask mismatch: 0f=%b opc=%02h fast=%02h uop=%02h",
                       iq_mar.pfx_0f, iq_mar.opcode, iq_addr_gpr_mask,
                       uop_addr_gpr_mask_fn(iq_uop, iq_mar, iq_ea_ctl, iq_fast_amode, iq_fast_is_leave));
        end
    end
    // synthesis translate_on
    wire m_is_split_ld_ff  = m_valid_r && m_r.dec.is_load_mem && !m_is_rmw_w &&
                             !m_r.dec.has_sec_wr && (m_r.uop.eu_sel != EU_X87) &&
                             (m_r.vipt_bytes <= 4'd4) && (m_r.mem_lin[11:4] != 8'hFF) &&
                             (({1'b0, m_r.mem_lin[3:0]} + {2'b00, m_r.vipt_bytes[2:0]}) > 5'd16);
    wire m_split_preread_hi = m_to_e_fire && m_is_split_ld_ff;
    wire ag_stream_m_ok    = !use_ms_cand_r && !iq_is_msrom && !iq_non_bp_fault &&
                             !dr7_any_en_now && !single_step && !EFLAGS[EFL_BIT_TF] && !iq_agi_hazard;
    wire m_blocks_ag       = m_valid_r && (m_r.dec.seg_or_sys_op || m_r.inhibit_irq);
    wire e_pri_sec_final   = (((ex_state == EX_PRI_WR) && !pri_fault_r && !ex_has_sec_wr_r &&
                               (!cur_is_store_mem || (e_vipt_ok && !e_seg_fault_r))) ||
                              ((ex_state == EX_SEC_WR) && e_vipt_ok && !e_seg_fault_r));
    wire e_sec_wait_final  = (ex_state == EX_SEC_WAIT) && !(!ex_sec_is_second_r && ex_has_sec_wr_r);
    wire e_wait_can_fill_m = !m_valid_r && !use_ms_cand_r && !cur_modifies_seg &&
                             ((d2_vipt_ready && !cur_is_store_mem && !ex_has_sec_wr_r &&
                               ((ex_state == EX_AUTH_RD) || (ex_state == EX_SIDE_WAIT) ||
                                (ex_state == EX_X87_WAIT) || (ex_state == EX_AAM_DIV))) ||
                              ((ex_state == EX_RUN) && e_split_hi_r && !iq_uses_vipt) ||
                              (d2_vipt_ready && (ex_state == EX_RUN) && !e_vipt_ok &&
                               cur_is_only_st && !cur_is_latch_wb && !ex_has_sec_wr_r) ||
                              ((e_sec_wait_final || e_pri_sec_final) && (!iq_uses_vipt || d2_vipt_ready))) &&
                             !ex_flush_v_r && !halted && !throttle_hold && !boundary_int &&
                             !smc_pending_r && !smc_chain_guard;
    wire ag_chain_e_ok     = !use_ms_cand_r && !iq_any_fault && !dr7_any_en_now &&
                             !single_step && !EFLAGS[EFL_BIT_TF] && !iq_agi_hazard;
    (* maxfan = 64 *) wire ag_to_m_fire = iq_valid && ag_stream_m_ok && !m_blocks_ag && !m_split_preread_hi &&
                             ((((idle_env_ok || e_can_chain_m) && (iq_uses_vipt || iq_is_br_op)) && !m_valid_r) ||
                              m_to_e_fire || e_wait_can_fill_m);
    // Decouple ag_to_e_fire from high-fanout ag_to_m_fire / m_to_e_fire / m_blocks_ag (cuts 3-4 LUTs off 244 endpoints!).
    wire ag_no_m_idle  = !(ag_stream_m_ok && (iq_uses_vipt || iq_is_br_op));
    wire ag_no_m_chain = !(ag_stream_m_ok && ((iq_uses_vipt || iq_is_br_op) || e_wait_can_fill_m));
    (* maxfan = 48 *) wire ag_to_e_fire = iq_valid && !m_valid_r &&
                             ((idle_env_ok && bp_chk_ok && ag_no_m_idle) ||
                              (e_can_chain_m && ag_chain_e_ok && ag_no_m_chain));
    wire d2_can_take       = ag_to_m_fire || ag_to_e_fire;

    // Speculative Stage-1 VIPT Preread Mux (strictly driven by registered state — NO ex_vipt_hit loop!)
    wire ex_replay_vipt     = !e_vipt_ok && (ex_state == EX_RUN) && (cur_is_load_mem || cur_is_rmw) &&
                              !vipt_probe_match_w && !ex_vipt_launched;
    wire e_exact_fwd_pre    = !use_raw_gpr && ((ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE)) &&
                              cur_is_only_st && !ex_has_sec_wr_r && !cur_is_multi_ex && !cur_is_latch_wb &&
                              ((ex_uop.op == OP_MOV) || (ex_uop.op == OP_CALL_REL)) &&
                              (!e_vipt_ok || (e_st_tlb_ok_r && !e_seg_fault_r));
    wire m_likely_exact_fwd = m_first_cyc_r && m_is_ld_or_rmw && e_exact_fwd_pre &&
                              (m_r.dec.eff_seg == ex_eff_seg_r) && (m_r.dec.seg_lin == ex_seg_lin_r) &&
                              (m_is_sys_mem_w == cur_is_sys_mem) &&
                              (m_r.mem_lin == cur_mem_lin) && (m_r.vipt_bytes == ex_vipt_bytes_r);
    wire e_slow_mem_busy    = (ex_state == EX_RMW_PROBE) || (ex_state == EX_AUTH_RD) || (ex_state == EX_SEC_WAIT);
    wire m_need_reprobe     = m_valid_r && m_uses_vipt_w && !(m_e_addr_conflict && e_slow_mem_busy) &&
                              ((m_e_addr_conflict && !m_likely_exact_fwd) || m_lat_reprobe_r);
    wire e_non_vipt_safe    = !cur_uses_vipt && !ex_has_sec_wr_r && !use_ms_cand_r &&
                              (ex_state != EX_MSROM_LAT) && (ex_state != EX_MSROM_ADDR);
    wire e_msrom_end_safe   = !e_from_m_r && !use_ms_cand_r && !cur_is_store_mem &&
                              ((ex_state == EX_AUTH_RD)   || (ex_state == EX_EXEC_CORE) ||
                               (ex_state == EX_SIDE_WAIT) || (ex_state == EX_X87_WAIT)  ||
                               (ex_state == EX_AAM_DIV)   || (ex_state == EX_SEC_WAIT));
    wire e_safe_for_m_vipt  = !e_split_hi_r && ((ex_state == EX_IDLE) || e_non_vipt_safe || e_sec_wait_final || e_pri_sec_final ||
                              ((e_vipt_ok || e_msrom_end_safe) && !cur_is_latch_wb && !ex_has_sec_wr_r &&
                               !(((ex_state == EX_SIDE_WAIT) || (ex_state == EX_X87_WAIT)) && cur_is_store_mem) &&
                               (ex_state != EX_PRI_WR) && (ex_state != EX_SEC_WR)));
    wire ex_msrom_mid_now  = (ex_state != EX_IDLE) && (ex_state != EX_MSROM_LAT) && (ex_state != EX_MSROM_ADDR) &&
                             !ex_uop.uop_end && !ms_a_hazard;
    logic d2_preread_is_m, d2_preread_is_ag;

    always_comb begin
        logic        d2_use_cand_lin;
        logic [31:0] d2_non_cand_lin;
        d2_vipt_preread  = 1'b0;
        d2_use_cand_lin  = 1'b1;
        d2_non_cand_lin  = cur_mem_lin;
        d2_preread_is_m  = 1'b0;
        d2_preread_is_ag = 1'b0;
        if (ex_replay_vipt) begin
            d2_vipt_preread = 1'b1;
            d2_use_cand_lin = 1'b0;
            d2_non_cand_lin = cur_mem_lin;
        end else if ((ex_state == EX_RUN || ex_state == EX_EXEC_CORE) && cur_is_latch_wb && cur_is_store_mem) begin
            d2_vipt_preread = 1'b1;
            d2_use_cand_lin = 1'b0;
            d2_non_cand_lin = cur_mem_lin;
        end else if (ex_state == EX_MSROM_LAT) begin
            d2_vipt_preread = uop_uses_vipt_fn(ms_uop_a);
        end else if (rep_pipe_active) begin
            d2_vipt_preread = 1'b1;
            d2_use_cand_lin = 1'b0;
            d2_non_cand_lin = {rep_ds_lin_hi_r, rep_ds_next_lin_lo_r[11:0] + {8'd0, movs_nxt_bytes_w}}; // DS:[ESI + 2*step]
        end else if (m_split_preread_hi) begin
            d2_vipt_preread = 1'b1;
            d2_use_cand_lin = 1'b0;
            d2_non_cand_lin = {m_r.mem_lin[31:4] + 28'd1, 4'b0000};
        end else if (ex_msrom_mid_now && uop_uses_vipt_fn(ms_uop_a)) begin
            d2_vipt_preread = 1'b1;
        end else if (m_need_reprobe && e_safe_for_m_vipt) begin
            d2_vipt_preread = 1'b1;
            d2_use_cand_lin = 1'b0;
            d2_non_cand_lin = m_r.mem_lin;
            d2_preread_is_m = 1'b1;
        end else if (!use_ms_cand && (!m_valid_r || e_safe_for_m_vipt) && iq_valid &&
                     !iq_is_msrom && !iq_agi_hazard && !m_blocks_ag && iq_uses_vipt) begin
            d2_vipt_preread  = 1'b1;
            d2_preread_is_ag = 1'b1;
        end
        // Flat 3:1 late mux (pre-muxes all registered non-cand sources in parallel with cand_ea_lin32 & cand_lin_alt!)
        d2_vipt_lin = !d2_use_cand_lin   ? d2_non_cand_lin :
                      cand_use_fast_lin32 ? cand_ea_lin32   :
                                            cand_lin_alt;
    end

    // Registered-Only Single-Port MSROM Address Mux (decoupled from ret_fire / eval_ucond_fn!)
    wire ms_can_stream_ce = !cur_modifies_seg && (!uop_has_mem_addr_fn(ms_uop_a) || !ms_a_hazard);
    always_comb begin
        if (ex_state == EX_MSROM_ADDR) begin
            uc_addr_a = cur_uip[8:0];
            uc_ce_a   = 1'b1;
        end else if (ex_state == EX_MSROM_LAT) begin
            uc_addr_a = (ms_uop_a.flow_op == FLOW_RET) ? call_uip[8:0] : ms_uop_a.next_uaddr[8:0];
            uc_ce_a   = 1'b1;
        end else if ((ex_state != EX_IDLE) && !ex_uop.uop_end) begin
            uc_addr_a = (ms_uop_a.flow_op == FLOW_RET) ? ret_next_call_uip[8:0]
                                                       : ms_uop_a.next_uaddr[8:0];
            uc_ce_a   = ret_fire && ms_can_stream_ce;
        end else begin
            uc_addr_a = iq_msrom_entry[8:0];
            uc_ce_a   = ag_to_e_fire && !iq_non_bp_fault && iq_is_msrom;
        end
    end

    // =========================================================================
    // Sequential Helper Tasks
    // =========================================================================
    task automatic start_fault_task(
        input logic [7:0]  vec,
        input logic        herr,
        input logic [15:0] err
    );
        begin
            pm_sexc_r        <= 1'b1;
            pm_evec_r        <= vec;
            pm_eherr_r       <= herr;
            pm_ezero_r       <= 1'b0;
            if (herr) pm_eerr_r <= err;
            pm_etrap_r       <= 1'b0;
            pm_wait_mode_r   <= 2'd1;
            use_ms_cand_r    <= 1'b0;
            rep_pipe_r       <= 1'b0;
            rep_dw2_r        <= 1'b0;
            m_valid_r        <= 1'b0;
            m_first_cyc_r    <= 1'b0;
            e_from_m_r       <= 1'b0;
            e_leg_probed_r   <= 1'b0;
            e_split_hi_r     <= 1'b0;
            ex_state         <= EX_PM_WAIT;
            exc_notify_valid <= 1'b1;
            exc_notify_vec   <= vec;
            dpi_uop_faulted  <= 1'b1;
            dpi_uop_fvec     <= vec;
        end
    endtask

    task automatic start_fault0_task(
        input logic [7:0]  vec,
        input logic        herr
    );
        begin
            pm_sexc_r        <= 1'b1;
            pm_evec_r        <= vec;
            pm_eherr_r       <= herr;
            pm_ezero_r       <= 1'b1;
            pm_etrap_r       <= 1'b0;
            pm_wait_mode_r   <= 2'd1;
            use_ms_cand_r    <= 1'b0;
            rep_pipe_r       <= 1'b0;
            rep_dw2_r        <= 1'b0;
            m_valid_r        <= 1'b0;
            m_first_cyc_r    <= 1'b0;
            e_from_m_r       <= 1'b0;
            e_leg_probed_r   <= 1'b0;
            e_split_hi_r     <= 1'b0;
            ex_state         <= EX_PM_WAIT;
            exc_notify_valid <= 1'b1;
            exc_notify_vec   <= vec;
            dpi_uop_faulted  <= 1'b1;
            dpi_uop_fvec     <= vec;
        end
    endtask

    task automatic latch_leg_vipt_probe_task;
        begin
            e_ld_ok_r      <= ex_vipt_hit && !ex_vipt_seg_fault;
            e_st_tlb_ok_r  <= vipt_probe_w_ok_w && !vipt_is_vga_w;
            e_st_vga_ok_r  <= vipt_probe_w_ok_w && vipt_is_vga_w;
            e_rd_tlb_ok_r  <= !ex_vipt_seg_fault && vipt_probe_match_w && vipt_single_dw_w && vipt_rd_tlb_ok_w;
            e_probe_w_ok_r <= vipt_probe_w_ok_w;
            e_is_vga_r     <= vipt_is_vga_w;
            e_seg_fault_r  <= ex_vipt_seg_fault;
            e_seg_vec_r    <= ex_vipt_seg_vec;
            e_seg_herr_r   <= ex_vipt_seg_herr;
            e_seg_err_r    <= ex_vipt_seg_err;
            e_phys_r       <= vipt_phys_w;
            e_leg_probed_r <= 1'b1;
        end
    endtask

    // Fanout-split candidate EX clock enables (cuts 201-fanout load_cand_ex~0 node down to <= 65 FFs each!)
    (* keep, maxfan = 32 *) wire load_cand_dec_w = (ex_state == EX_MSROM_LAT) || (ret_fire && !ex_uop.uop_end) ||
                                      (!m_to_e_fire && ag_to_e_fire && !iq_any_fault && !iq_is_msrom);
    (* keep *) wire load_cand_rel_w = (ex_state == EX_MSROM_LAT) || (ret_fire && !ex_uop.uop_end) ||
                                      (!m_to_e_fire && ag_to_e_fire && !iq_any_fault && !iq_is_msrom);
    (* keep *) wire load_cand_aux_w = (ex_state == EX_MSROM_LAT) || (ret_fire && !ex_uop.uop_end) ||
                                      (!m_to_e_fire && ag_to_e_fire && !iq_any_fault && !iq_is_msrom);

    // =========================================================================
    // Main Sequential Execution & Pipeline Control FSM
    // =========================================================================
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            for (int i = 0; i < 8; i++) gpr[i] <= 32'd0;
            gpr[2]         <= 32'h0000_0303;
            EIP            <= 32'h0000_FFF0;
            EFLAGS         <= EFL_FIXED;
            fres_v_r       <= 1'b0;
            fres_sz_r      <= 2'd2;
            fres_r         <= 32'd0;
            CR0            <= 32'h0000_0010;
            CR2            <= 32'd0;
            CR3            <= 32'd0;
            for (int i = 0; i < 4; i++) DR03[i] <= 32'd0;
            DR6            <= 32'hFFFF_0FF0;
            DR7            <= 32'h0000_0400;

            segs[ZSEG_CS]   <= '{sel: 16'hF000, base: 32'hFFFF_0000, limit_raw: 20'h0FFFF,
                                 flags: z486_make_seg_flags(4'hB, 1'b1, 2'd0, 1'b1, 1'b0, 1'b0, 1'b1)};
            segs[ZSEG_ES]   <= '{sel: 16'h0000, base: 32'h0000_0000, limit_raw: 20'h0FFFF,
                                 flags: z486_make_seg_flags(4'h3, 1'b1, 2'd0, 1'b1, 1'b0, 1'b0, 1'b1)};
            segs[ZSEG_SS]   <= '{sel: 16'h0000, base: 32'h0000_0000, limit_raw: 20'h0FFFF,
                                 flags: z486_make_seg_flags(4'h3, 1'b1, 2'd0, 1'b1, 1'b0, 1'b0, 1'b1)};
            segs[ZSEG_DS]   <= '{sel: 16'h0000, base: 32'h0000_0000, limit_raw: 20'h0FFFF,
                                 flags: z486_make_seg_flags(4'h3, 1'b1, 2'd0, 1'b1, 1'b0, 1'b0, 1'b1)};
            segs[ZSEG_FS]   <= '{sel: 16'h0000, base: 32'h0000_0000, limit_raw: 20'h0FFFF,
                                 flags: z486_make_seg_flags(4'h3, 1'b1, 2'd0, 1'b1, 1'b0, 1'b0, 1'b1)};
            segs[ZSEG_GS]   <= '{sel: 16'h0000, base: 32'h0000_0000, limit_raw: 20'h0FFFF,
                                 flags: z486_make_seg_flags(4'h3, 1'b1, 2'd0, 1'b1, 1'b0, 1'b0, 1'b1)};
            segs[ZSEG_TR]   <= '{sel: 16'h0000, base: 32'h0000_0000, limit_raw: 20'h0FFFF,
                                 flags: z486_make_seg_flags(4'hB, 1'b0, 2'd0, 1'b1, 1'b0, 1'b0, 1'b1)};
            segs[ZSEG_LDTR] <= '{sel: 16'h0000, base: 32'h0000_0000, limit_raw: 20'h0FFFF,
                                 flags: z486_make_seg_flags(4'h2, 1'b0, 2'd0, 1'b1, 1'b0, 1'b0, 1'b0)};
            gdtr_base      <= 32'd0;
            gdtr_limit     <= 16'hFFFF;
            idtr_base      <= 32'd0;
            idtr_limit     <= 16'h03FF;
            cpl            <= 2'd0;
            halted         <= 1'b0;
            dbg_first_done <= 1'b0;
            debug_ip       <= 32'h0000_FFF0;
            triple_fault_r <= 1'b0;

            for (int i = 0; i < 6; i++) t[i] <= 32'd0;
            tmpa           <= 32'd0;
            tmp_sel        <= 16'd0;
            desc_lo        <= 32'd0;
            desc_hi        <= 32'd0;
            desc_lin_addr  <= 32'd0;
            prot_alt       <= 1'b0;
            prot_alt2      <= 1'b0;
            inhibit_irq    <= 1'b0;
            inhibit_tf     <= 1'b0;
            nmi_prev       <= 1'b0;
            nmi_latched    <= 1'b0;
            nmi_blocked    <= 1'b0;

            macro_eip          <= 32'h0000_FFF0;
            esp0               <= 32'd0;
            esi0               <= 32'd0;
            edi0               <= 32'd0;
            ecx0               <= 32'd0;
            rep_active         <= 1'b0;
            trap_armed         <= 1'b0;
            branched_this_insn <= 1'b0;

            ex_state           <= EX_IDLE;
            ex_mar             <= '0;
            ex_ea_ctl          <= '0;
            ex_uop             <= '0;
            ex_dec_r           <= z486_uop_dec_rst_fn();
            ex_sa_idx_r        <= 3'd0;
            ex_next_eip_raw_r  <= 32'h0000_FFF0;
            ex_cs_meip_blk_r   <= 27'h7FF_FFFF;
            cs_limit_max_r     <= 1'b0;
            cs_limit_ge64k_r   <= 1'b1;
            ex_vipt_bytes_r    <= 4'd4;
            ex_dst_pwh0_r      <= 24'd0;
            ex_in_msrom        <= 1'b0;
            ex_first_uop       <= 1'b0;
            cur_uip            <= 11'd0;
            call_uip           <= 11'd0;
            ex_pred_taken      <= 1'b0;
            ex_pred_ctr        <= 2'd1;
            ex_pred_pht_idx    <= 12'd0;
            ex_pred_tgt        <= 32'd0;
            ex_rsb_sp          <= 2'd0;
            ex_rsb_cnt         <= 3'd0;
            ex_vipt_launched   <= 1'b0;
            ex_vipt_match_r    <= 1'b0;
            use_ms_cand_r      <= 1'b0;
            ex_mem_off_r       <= 32'd0;
            ex_mem_lin_r       <= 32'd0;
            ex_vipt_seg_r      <= 3'd0;
            ex_vipt_ssel_hi_r  <= 14'd0;
            ex_vipt_sflags_r   <= 16'd0;
            ex_vipt_slim_raw_r <= 20'h0FFFF;
            ex_sp_delta_r      <= 6'sd0;
            mem_val_r          <= 32'd0;
            pri_br_tgt_eq_r    <= 1'b0;
            m_valid_r          <= 1'b0;
            m_first_cyc_r      <= 1'b0;
            m_vipt_match_r     <= 1'b0;
            m_r                <= '0;
            m_lat_valid_r      <= 1'b0;
            m_lat_reprobe_r    <= 1'b0;
            m_lat_ld_ok_r      <= 1'b0;
            m_lat_split_lo_hit_r <= 1'b0;
            m_lat_st_tlb_ok_r  <= 1'b0;
            m_lat_st_vga_ok_r  <= 1'b0;
            m_lat_rd_tlb_ok_r  <= 1'b0;
            m_lat_probe_w_ok_r <= 1'b0;
            m_lat_is_vga_r     <= 1'b0;
            m_lat_seg_fault_r  <= 1'b0;
            m_lat_seg_herr_r   <= 1'b0;
            m_lat_seg_vec_r    <= 8'd0;
            m_lat_seg_err_r    <= 16'd0;
            m_lat_phys_r       <= 32'd0;
            m_lat_rdata_r      <= 32'd0;
            e_from_m_r         <= 1'b0;
            e_leg_probed_r     <= 1'b0;
            e_ld_ok_r          <= 1'b0;
            e_split_hi_r       <= 1'b0;
            e_st_tlb_ok_r      <= 1'b0;
            e_st_vga_ok_r      <= 1'b0;
            e_rd_tlb_ok_r      <= 1'b0;
            e_probe_w_ok_r     <= 1'b0;
            e_is_vga_r         <= 1'b0;
            e_seg_fault_r      <= 1'b0;
            e_seg_herr_r       <= 1'b0;
            e_seg_vec_r        <= 8'd0;
            e_seg_err_r        <= 16'd0;
            e_phys_r           <= 32'd0;
            rep_es_valid_r     <= 1'b0;
            rep_es_is_vga_r    <= 1'b0;
            rep_es_c12_r       <= 1'b0;
            rep_es_off_hi_r    <= 20'd0;
            rep_es_lin_hi_r    <= 20'd0;
            rep_es_pfn_r       <= 20'd0;
            rep_ds_valid_r     <= 1'b0;
            rep_pipe_r         <= 1'b0;
            rep_dw2_r          <= 1'b0;
            rep_ds_off_hi_r      <= 20'd0;
            rep_ds_lin_hi_r      <= 20'd0;
            rep_ds_next_lin_lo_r <= 13'd0;
            rep_ds_next_off_lo_r <= 13'd0;
            rep_ds_pfn_r         <= 20'd0;
            ss_wr_valid_r      <= 1'b0;
            ss_wr_is_vga_r     <= 1'b0;
            ss_wr_c12_r        <= 1'b0;
            ss_wr_off_hi_r     <= 20'd0;
            ss_wr_pfn_r        <= 20'd0;
            ea_wr_valid_r      <= 1'b0;
            ea_wr_is_vga_r     <= 1'b0;
            ea_wr_c12_r        <= 1'b0;
            ea_wr_seg_r        <= 3'd0;
            ea_wr_off_hi_r     <= 20'd0;
            ea_wr_pfn_r        <= 20'd0;
            pri_res_r          <= 32'd0;
            ex_sec_from_mem_r  <= 1'b0;
            pri_sup_wb_r       <= 1'b0;
            pri_br_res_r       <= 1'b0;
            pri_br_taken_r     <= 1'b0;
            pri_br_tgt_r       <= 32'd0;
            pri_efl_r          <= EFL_FIXED;
            pri_upd_szp_r      <= 1'b0;
            pri_br_ind_r       <= 1'b0;
            pri_force_flush_r  <= 1'b0;
            pri_halted_next_r  <= 1'b0;
            pri_cmpxchg_eax_r  <= 1'b0;
            pri_fault_r        <= 1'b0;
            pri_fherr_r        <= 1'b0;
            pri_fvec_r         <= 8'd0;
            bp_chk_done_r      <= 1'b0;
            bp_chk_lin_v_r     <= 1'b0;
            bp_chk_hit_r       <= 4'd0;
            bp_chk_lin_r       <= 32'd0;
            aam_cnt            <= 4'd0;
            aam_rem            <= 8'd0;
            aam_quo            <= 8'd0;
            aam_div            <= 8'd0;

            ex_auth_req_r      <= 1'b0;
            ex_auth_kind_r     <= AUTH_RD;
            ex_auth_sup_r      <= 1'b0;
            ex_auth_seglin_r   <= 1'b0;
            ex_auth_seg_r      <= 3'd0;
            ex_auth_off_r      <= 32'd0;
            ex_auth_bytes_r    <= 4'd0;
            ex_auth_wdata_r    <= 32'd0;
            ex_sec_is_second_r <= 1'b0;
            pm_wait_mode_r     <= 2'd0;
            ex_need_cs_flush_r <= 1'b0;
            smc_pending_r      <= 1'b0;
            dr7_any_en_r       <= 1'b0;
            skid_valid         <= 1'b0;
            skid_mar           <= '0;
            skid_ea_ctl        <= '0;
            skid_fast_amode    <= ADDR_EA;
            skid_fast_is_push    <= 1'b0;
            skid_fast_is_leave   <= 1'b0;
            skid_fast_is_pop_mem <= 1'b0;
            skid_fast_uses_vipt  <= 1'b0;
            skid_fast_is_br_op   <= 1'b0;
            skid_macro_eip     <= 32'd0;
            skid_fetch_fkind   <= 2'd0;
            skid_fetch_pflin   <= 32'd0;
            skid_fetch_pfcode  <= 3'd0;
            skid_pred_taken    <= 1'b0;
            skid_pred_ctr      <= 2'd1;
            skid_pred_pht_idx  <= 12'd0;
            skid_pred_tgt      <= 32'd0;
            skid_rsb_sp        <= 2'd0;
            skid_rsb_cnt       <= 3'd0;
            skid_uop_raw       <= 80'd0;
            skid_disp_attr     <= 6'd0;
            skid_rep_slot      <= 3'd0;
            skid_is_rep_str    <= 1'b0;
            skid_is_msrom      <= 1'b0;
            skid_addr_gmask    <= 8'd0;

            x87_start_r        <= 1'b0;
            x87_wait_r         <= 1'b0;
            side_sa_r          <= 32'd0;
            side_sb_r          <= 32'd0;
            pm_suop_r          <= 1'b0;
            pm_sexc_r          <= 1'b0;
            pm_sirq_r          <= 1'b0;
            pm_eherr_r         <= 1'b0;
            pm_etrap_r         <= 1'b0;
            pm_ubytes_r        <= 4'd0;
            pm_evec_r          <= 8'd0;
            pm_ivec_r          <= 8'd0;
            pm_ezero_r         <= 1'b0;
            pm_eerr_r          <= 16'd0;
            ex_flush_v_r       <= 1'b0;
            ex_flush_wd_r      <= 1'b0;
            ex_flush_rsb_keep_r <= 1'b0;
            ex_flush_rsb_sp_r  <= 2'd0;
            ex_flush_rsb_cnt_r <= 3'd0;
            ex_flush_eip_r     <= 32'h0000_FFF0;
            ex_br_v_r          <= 1'b0;
            ex_br_tk_r         <= 1'b0;
            ex_br_ind_r        <= 1'b0;
            ex_br_cond_r       <= 1'b0;
            ex_br_ctr_r        <= 2'd1;
            ex_br_pht_idx_r    <= 12'd0;
            ex_br_eip_r        <= 32'd0;
            ex_br_tgt_r        <= 32'd0;
            tlb_fa_r           <= 1'b0;
            tlb_ip_r           <= 1'b0;
            tlb_ip_lin_r       <= 32'd0;
            dbg_dclr_r         <= 1'b0;

            i_issue            <= 1'b0;
            i_first            <= 1'b0;
            exc_notify_valid   <= 1'b0;
            exc_notify_vec     <= 8'd0;
            exc_notify_err     <= 16'd0;
            irq_notify_valid   <= 1'b0;
            irq_notify_vec     <= 8'd0;
            dpi_uop_valid      <= 1'b0;
            dpi_uop_uip        <= 11'd0;
            dpi_uop_end        <= 1'b0;
            dpi_uop_faulted    <= 1'b0;
            dpi_uop_fvec       <= 8'd0;
            dpi_insn_valid     <= 1'b0;
        end else begin
            logic do_dispatch_non_retire, rep_ds_keep_c, rep_ds_page_ok_c, rep_st_dw2_load_c;
            logic [12:0] rep_ds_lin_lo_nxt_c, rep_ds_off_lo_nxt_c;
            logic load_cand_ex, load_cand_ex_addr, load_m_to_ex, load_ag_to_ex, load_ag_to_m, load_sec_vipt;
            logic [3:0] auth_mode;
            logic [2:0] pri_mode;
            logic [1:0] mem_val_mode;
            do_dispatch_non_retire = 1'b0;
            rep_ds_keep_c          = rep_ds_valid_r && !dr7_any_en_r && rep_active && !ex_flush_v_r;
            rep_ds_lin_lo_nxt_c    = rep_ds_next_lin_lo_r;
            rep_ds_off_lo_nxt_c    = rep_ds_next_off_lo_r;
            rep_ds_page_ok_c       = 1'b0;
            rep_st_dw2_load_c      = 1'b0;
            load_cand_ex           = 1'b0;
            load_cand_ex_addr      = 1'b0;
            load_m_to_ex           = 1'b0;
            load_ag_to_ex          = 1'b0;
            load_ag_to_m           = 1'b0;
            load_sec_vipt          = 1'b0;
            auth_mode              = 4'd0;
            pri_mode               = 3'd0;
            mem_val_mode           = 2'd0;

            x87_start_r      <= 1'b0;
            pm_suop_r        <= 1'b0;
            pm_sexc_r        <= 1'b0;
            pm_sirq_r        <= 1'b0;
            ex_flush_v_r        <= 1'b0;
            ex_flush_wd_r       <= 1'b0;
            ex_flush_rsb_keep_r <= 1'b0;
            ex_br_v_r        <= 1'b0;
            tlb_fa_r         <= 1'b0;
            tlb_ip_r         <= 1'b0;
            dbg_dclr_r       <= 1'b0;
            i_issue          <= 1'b0;
            i_first          <= 1'b0;
            exc_notify_valid <= 1'b0;
            irq_notify_valid <= 1'b0;
            dpi_uop_valid    <= 1'b0;
            dpi_uop_faulted  <= 1'b0;
            dpi_insn_valid   <= 1'b0;
            ex_vipt_match_r  <= 1'b0;

            if (nmi && !nmi_prev) nmi_latched <= 1'b1;
            nmi_prev <= nmi;
            if (smc_hit_all) smc_pending_r <= 1'b1;
            if (mmu_auth_cr2_we) CR2 <= mmu_auth_cr2_val;
            dr7_any_en_r   <= (DR7[7:0] != 8'd0);
            cs_limit_max_r   <= segs[ZSEG_CS].flags[6] && (segs[ZSEG_CS].limit_raw == 20'hFFFFF);
            cs_limit_ge64k_r <= segs[ZSEG_CS].flags[6] || (&segs[ZSEG_CS].limit_raw[15:0]);
            if (tlb_flush_all || tlb_invlpg_valid || (ex_state == EX_PM_WAIT) || ex_seg_or_sys_op_r ||
                (ex_uop.op == OP_SEG_LOAD_RM) || (ex_uop.op == OP_FLAGS_CTL) || (ex_uop.op == OP_SYS_OP)) begin
                ss_wr_valid_r <= 1'b0;
                ea_wr_valid_r <= 1'b0;
            end
            if (!rep_active || ex_flush_v_r) begin
                rep_es_valid_r <= 1'b0;
                rep_ds_valid_r <= 1'b0;
                rep_pipe_r     <= 1'b0;
            end

            // 1-Entry Fall-Through D2 Skid Queue Update & Stage-M Hold / Reprobe Tracking
            if (ex_flush_v_r) begin
                skid_valid     <= 1'b0;
                bp_chk_done_r  <= 1'b0;
                bp_chk_lin_v_r <= 1'b0;
                m_valid_r      <= 1'b0;
                m_first_cyc_r <= 1'b0;
            end else begin
                if (!skid_valid) begin
                    if (d2_valid) begin
                        skid_mar          <= d2_mar;
                        skid_ea_ctl       <= d2_ea_ctl_in;
                        skid_fast_amode   <= d2_fast_amode_in;
                        skid_fast_is_push    <= d2_fast_is_push_in;
                        skid_fast_is_leave   <= d2_fast_is_leave_in;
                        skid_fast_is_pop_mem <= d2_fast_is_pop_mem_in;
                        skid_fast_uses_vipt  <= d2_fast_uses_vipt_in;
                        skid_fast_uses_addr  <= d2_fast_uses_addr_in;
                        skid_fast_is_br_op   <= d2_fast_is_br_op_in;
                        skid_macro_eip    <= d2_macro_eip;
                        skid_fetch_fkind  <= d2_fetch_fkind;
                        skid_fetch_pflin  <= d2_fetch_pflin;
                        skid_fetch_pfcode <= d2_fetch_pfcode;
                        skid_pred_taken   <= d2_pred_taken;
                        skid_pred_ctr     <= d2_pred_ctr;
                        skid_pred_pht_idx <= d2_pred_pht_idx;
                        skid_pred_tgt     <= d2_pred_tgt;
                        skid_rsb_sp       <= d2_rsb_sp;
                        skid_rsb_cnt      <= d2_rsb_cnt;
                        skid_uop_raw      <= d2_uop_raw_in;
                        skid_disp_attr    <= d2_disp_attr_in;
                        skid_rep_slot     <= d2_rep_slot_in;
                        skid_is_rep_str   <= d2_is_rep_str_in;
                        skid_is_msrom     <= d2_is_msrom_in;
                        skid_addr_gmask   <= d2_addr_gmask_in;
                        if (!d2_can_take) skid_valid <= 1'b1;
                    end
                end else if (d2_can_take) begin
                    skid_valid <= 1'b0;
                end

                if (ag_to_m_fire) begin
                    load_ag_to_m = 1'b1;
                end else if (m_to_e_fire) begin
                    m_valid_r     <= 1'b0;
                    m_first_cyc_r <= 1'b0;
                end else if (m_valid_r) begin
                    if (m_need_reprobe && d2_preread_is_m && d2_vipt_ready) begin
                        m_first_cyc_r   <= 1'b1;
                        m_vipt_match_r  <= 1'b1;
                        m_lat_reprobe_r <= 1'b0;
                    end else if (vipt_owner_is_m) begin
                        m_first_cyc_r <= 1'b0;
                        if (e_m_raw_stall || ((smc_wr_valid || snoop_valid) && m_is_ld_or_rmw)) begin
                            m_lat_valid_r   <= 1'b0;
                            m_lat_reprobe_r <= 1'b1;
                        end else begin
                            m_lat_valid_r        <= 1'b1;
                            m_lat_ld_ok_r        <= m_raw_ld_hit;
                            m_lat_split_lo_hit_r <= m_raw_split_lo_hit;
                            m_lat_rdata_r        <= m_raw_rdata;
                            m_lat_st_tlb_ok_r  <= m_raw_st_tlb_ok;
                            m_lat_st_vga_ok_r  <= m_raw_st_vga_ok;
                            m_lat_rd_tlb_ok_r  <= m_raw_rd_tlb_ok;
                            m_lat_probe_w_ok_r <= m_raw_probe_ok;
                            m_lat_is_vga_r     <= m_raw_is_vga;
                            m_lat_seg_fault_r  <= m_raw_seg_fault;
                            m_lat_seg_vec_r    <= ex_vipt_seg_vec;
                            m_lat_seg_herr_r   <= ex_vipt_seg_herr;
                            m_lat_seg_err_r    <= ex_vipt_seg_err;
                            m_lat_phys_r       <= m_raw_phys;
                        end
                    end else if ((smc_wr_valid || snoop_valid) && m_is_ld_or_rmw) begin
                        m_lat_ld_ok_r   <= 1'b0;
                        m_lat_reprobe_r <= 1'b1;
                    end
                end
            end

            // Direct Architectural GPR Writeback (`gpr[0..7]`) & Lazy Flag (`fres_r` -> `EFLAGS`) Self-Commit
            for (int i = 0; i < 8; i++) begin
                if (pm_gpr_mod[i]) begin
                    gpr[i] <= pm_gpr_val_c[i];
                end else if (ret_fire) begin
                    if (pwh0_next_c[3*i+0])      gpr[i][7:0]   <= lw0_next_c[7:0];
                    else if (pwh1_next_c[3*i+0]) gpr[i][7:0]   <= lw1_next_c[7:0];
                    else if (ptr_mod[i])         gpr[i][7:0]   <= ptr_val_c[i][7:0];

                    if (pwh0_next_c[3*i+1])      gpr[i][15:8]  <= lw0_next_c[15:8];
                    else if (pwh1_next_c[3*i+1]) gpr[i][15:8]  <= lw1_next_c[15:8];
                    else if (ptr_mod[i])         gpr[i][15:8]  <= ptr_val_c[i][15:8];

                    if (pwh0_next_c[3*i+2])      gpr[i][31:16] <= lw0_next_c[31:16];
                    else if (pwh1_next_c[3*i+2]) gpr[i][31:16] <= lw1_next_c[31:16];
                    else if (ptr_mod[i])         gpr[i][31:16] <= ptr_val_c[i][31:16];
                end
            end

            if (fres_v_r) begin
                EFLAGS   <= eflags_arch;
                fres_v_r <= 1'b0;
            end
            fres_sz_r <= ex_sz_r;
            fres_r    <= fres_next_c;

            // Apply PM engine atomic writebacks whenever EX_PM_WAIT is active
            if (ex_state == EX_PM_WAIT) begin
                if (pm_wb_cpl_we)  cpl    <= pm_wb_cpl;
                if (pm_wb_eip_we)  EIP    <= pm_wb_eip;
                if (pm_wb_efl_we) begin
                    EFLAGS   <= pm_wb_efl;
                    fres_v_r <= 1'b0;
                end
                if (pm_wb_cr0_ts)  CR0[3] <= 1'b1;
                if (pm_wb_cr3_we)  CR3    <= pm_wb_cr3;
                if (pm_wb_dr6_we)  DR6    <= DR6 | 32'h0000_8000;
                if (pm_wb_dr7_clr) DR7    <= DR7 & ~32'h0000_0055;
                for (int s = 0; s < 6; s++) begin
                    if (pm_wb_seg_null_mask[s]) begin
                        segs[s] <= '{sel: 16'd0, base: 32'd0, limit_raw: 20'hFFFFF,
                                     flags: z486_make_seg_flags(4'd0, 1'b0, 2'd0, 1'b1, 1'b0, 1'b0, 1'b0)};
                    end
                end
                if (pm_wb_tmpa_we) begin
                    tmpa          <= pm_wb_tmpa;
                    desc_lin_addr <= pm_wb_tmpa;
                end
                if (pm_wb_t4_we)   t[4]          <= pm_wb_t4;
                if (pm_wb_prot_we) begin
                    prot_alt  <= pm_wb_palt;
                    prot_alt2 <= pm_wb_palt2;
                end
                if (pm_halted_set)   halted         <= 1'b1;
                if (pm_triple_fault) triple_fault_r <= 1'b1;
                if (pm_exc_fire) begin
                    exc_notify_valid <= 1'b1;
                    exc_notify_vec   <= pm_exc_fire_vec;
                    exc_notify_err   <= pm_exc_fire_err;
                    dpi_uop_faulted  <= 1'b1;
                    dpi_uop_fvec     <= pm_exc_fire_vec;
                end
            end

            // -----------------------------------------------------------------
            // 1. State-Specific Non-Retire Transitions & Store SMC Side-Effects
            // -----------------------------------------------------------------
            case (ex_state)
                EX_IDLE: begin
                    if (ex_flush_v_r) begin
                        // Allow 1 cycle for flush to clear D1/D2/M
                    end else if (boundary_nmi) begin
                        bp_chk_done_r    <= 1'b0;
                        bp_chk_lin_v_r   <= 1'b0;
                        m_valid_r        <= 1'b0;
                        m_first_cyc_r    <= 1'b0;
                        e_from_m_r       <= 1'b0;
                        e_leg_probed_r   <= 1'b0;
                        halted           <= 1'b0;
                        nmi_latched      <= 1'b0;
                        nmi_blocked      <= 1'b1;
                        macro_eip        <= EIP;
                        esp0             <= gm[4];
                        pm_sirq_r        <= 1'b1;
                        pm_ivec_r        <= 8'd2;
                        pm_wait_mode_r   <= 2'd3;
                        irq_notify_valid <= 1'b1;
                        irq_notify_vec   <= 8'd2;
                        ex_state         <= EX_PM_WAIT;
                    end else if (boundary_irq) begin
                        bp_chk_done_r   <= 1'b0;
                        bp_chk_lin_v_r  <= 1'b0;
                        m_valid_r       <= 1'b0;
                        m_first_cyc_r   <= 1'b0;
                        e_from_m_r      <= 1'b0;
                        e_leg_probed_r  <= 1'b0;
                        halted          <= 1'b0;
                        macro_eip       <= EIP;
                        esp0            <= gm[4];
                        auth_mode       = 4'd1;
                        ex_state        <= EX_INTA_WAIT;
                    end else if (m_to_e_fire) begin
                        bp_chk_done_r  <= 1'b0;
                        bp_chk_lin_v_r <= 1'b0;
                    end else if (ag_to_e_fire) begin
                        bp_chk_done_r  <= 1'b0;
                        bp_chk_lin_v_r <= 1'b0;
                    end else if (!ex_flush_v_r && !halted && !throttle_hold &&
                                 !(single_step && dbg_first_done) && !boundary_int &&
                                 !m_valid_r && iq_valid && bp_chk_req && !bp_chk_done_r) begin
                        if (!bp_chk_lin_v_r) begin
                            bp_chk_lin_r   <= segs[ZSEG_CS].base + iq_macro_eip;
                            bp_chk_lin_v_r <= 1'b1;
                        end else begin
                            bp_chk_hit_r   <= dbg_exec_match_fn(bp_chk_lin_r, DR03, DR7) & dr7_en_bits;
                            bp_chk_done_r  <= 1'b1;
                            bp_chk_lin_v_r <= 1'b0;
                        end
                    end
                end

                EX_MSROM_ADDR: begin
                    e_from_m_r     <= 1'b0;
                    e_leg_probed_r <= 1'b0;
                    use_ms_cand_r  <= 1'b1;
                    ex_state       <= EX_MSROM_LAT;
                end

                EX_MSROM_LAT: begin
                    if (ex_first_uop) begin
                        esp0 <= gm[4];
                        esi0 <= gm[6];
                        edi0 <= gm[7];
                        ecx0 <= gm[1];
                    end
                    e_from_m_r       <= 1'b0;
                    e_leg_probed_r   <= !uop_uses_vipt_fn(ms_uop_a);
                    ex_vipt_launched <= 1'b0;
                    ex_vipt_match_r  <= d2_vipt_preread;
                    use_ms_cand_r    <= !ms_uop_a.uop_end;
                    ex_uop           <= ms_uop_a;
                    load_cand_ex      = 1'b1;
                    load_cand_ex_addr = 1'b1;
                    ex_state         <= EX_RUN;
                end

                EX_RUN: begin
                    if (ex_first_uop) begin
                        i_first      <= 1'b1;
                        ex_first_uop <= 1'b0;
                        esp0         <= gm[4];
                        esi0         <= gm[6];
                        edi0         <= gm[7];
                        ecx0         <= gm[1];
                    end

                    if (x87_need_pre && x87_pre_noop_skip) begin
                        logic [31:0] ne_n;
                        ne_n = cur_cs32_now ? cur_next_eip_raw : {16'd0, cur_next_eip_raw[15:0]};
                        EIP            <= ne_n;
                        EFLAGS         <= eflags_arch & ~(32'd1 << EFL_BIT_RF);
                        fres_v_r       <= 1'b0;
                        dbg_first_done <= 1'b1;
                        debug_ip       <= ne_n;
                        dpi_uop_valid  <= 1'b1;
                        dpi_uop_uip    <= cur_uip;
                        dpi_uop_end    <= 1'b1;
                        dpi_insn_valid <= 1'b1;
                        use_ms_cand_r  <= 1'b0;
                        e_from_m_r     <= 1'b0;
                        e_leg_probed_r <= 1'b0;
                        ex_state       <= EX_IDLE;
                    end else if (x87_need_pre && x87_pre_fault) begin
                        start_fault0_task(x87_pre_vec, 1'b0);
                    end else if (x87_need_pre && x87_pre_irq_abort) begin
                        EIP            <= macro_eip;
                        ex_flush_v_r   <= 1'b1;
                        ex_flush_eip_r <= macro_eip;
                        use_ms_cand_r  <= 1'b0;
                        m_valid_r      <= 1'b0;
                        m_first_cyc_r  <= 1'b0;
                        load_ag_to_m   = 1'b0;
                        e_from_m_r     <= 1'b0;
                        e_leg_probed_r <= 1'b0;
                        ex_state       <= EX_IDLE;
                    end else if (x87_need_pre && !x87_pre_ready) begin
                        // Hold in EX_RUN until x87 settles
                    end else if (cur_is_load_mem || cur_is_rmw) begin
                        if (!e_vipt_ok) begin
                            if (ex_replay_vipt) begin
                                ex_vipt_launched <= 1'b1;
                                ex_vipt_match_r  <= 1'b1;
                            end else if (!vipt_owner_is_m) begin
                                // Latch VIPT probe & REP DS cache strictly off pure FFs (severs ex_vipt_hit from load_sec_vipt -> e_phys_r!)
                                mem_val_mode = 2'd1;
                                if (cur_is_load_to_sec && rep_active && sec_is_st_edi_w) begin
                                    rep_ds_keep_c        = !vipt_is_vga_w && !dr7_any_en_r &&
                                                           !ex_vipt_sflags_r[14] &&
                                                           (ex_vipt_sflags_r[6] || (ex_vipt_slim_raw_r[11:0] == 12'hFFF)) &&
                                                           !(CR0[18] && EFLAGS[EFL_BIT_AC] && (cpl == 2'd3));
                                    rep_ds_valid_r       <= rep_ds_keep_c && ex_vipt_hit;
                                    rep_ds_off_hi_r      <= cur_mem_off[31:12];
                                    rep_ds_lin_hi_r      <= cur_mem_lin[31:12];
                                    rep_ds_pfn_r         <= vipt_phys_w[31:12];
                                end
                                latch_leg_vipt_probe_task();
                            end
                        end else if (e_seg_fault_r) begin
                            start_fault_task(e_seg_vec_r, e_seg_herr_r, e_seg_err_r);
                        end else if (e_split_hi_r) begin
                            // Register split-hi VIPT hit (severs ex_vipt_hit from auth_mode -> ex_auth_req_r!)
                            e_split_hi_r   <= 1'b0;
                            mem_val_mode    = 2'd1;
                            e_ld_ok_r      <= ex_vipt_hit;
                            e_from_m_r     <= 1'b0;
                            e_leg_probed_r <= 1'b1;
                        end else if (e_ld_ok_r) begin
                            if (cur_is_load_to_sec) begin
                                if (sec_is_st_edi_w) begin
                                    if ((cur_mem_lin[31:12] != rep_ds_lin_hi_r) || (cur_mem_off[31:12] != rep_ds_off_hi_r)) begin
                                        rep_ds_valid_r <= 1'b0;
                                        rep_ds_keep_c   = 1'b0;
                                    end
                                    rep_ds_lin_lo_nxt_c   = {1'b0, cur_mem_lin[11:0]} + {9'd0, cur_bytes};
                                    rep_ds_off_lo_nxt_c   = {1'b0, cur_mem_off[11:0]} + {9'd0, cur_bytes};
                                    rep_ds_next_lin_lo_r <= rep_ds_lin_lo_nxt_c;
                                    rep_ds_next_off_lo_r <= rep_ds_off_lo_nxt_c;
                                end
                                pri_mode       = 3'd1;
                                load_sec_vipt  = 1'b1;
                                e_from_m_r     <= 1'b0;
                                e_leg_probed_r <= 1'b0;
                                ex_state       <= EX_SEC_WR;
                            end else if (!cur_is_pure_load) begin
                                ex_state <= EX_EXEC_CORE;
                            end
                        end else begin
                            if (cur_is_rmw) begin
                                e_from_m_r     <= 1'b0;
                                e_leg_probed_r <= 1'b0;
                            end
                            auth_mode = 4'd2;
                            ex_state  <= EX_AUTH_RD;
                        end
                    end else if (cur_is_probe_w) begin
                        auth_mode = 4'd3;
                        ex_state  <= EX_AUTH_RD;
                    end else if (cur_is_io_mem) begin
                        auth_mode = 4'd4;
                        ex_state  <= EX_AUTH_RD;
                    end else if ((ex_is_x87_prep_st_r || ex_x87_is_st32_r || (cur_is_store_mem && !ex_run_st_fault && !cur_is_multi_ex && !cur_is_latch_wb)) && !e_vipt_ok) begin
                        if (!vipt_owner_is_m) latch_leg_vipt_probe_task();
                    end else if (!(x87_fast_reg_fire || x87_fast_fnstsw_fire) &&
                                 (cur_is_multi_ex ||
                                  cur_is_latch_wb ||
                                  (cur_is_store_mem && !ex_run_st_fault && !(e_vipt_ok && !e_seg_fault_r && e_pre_st_hit_w && !ex_has_sec_wr_r) && !(e_st_hold_ok_w && !e_pre_st_hit_w)) ||
                                  (!cur_is_store_mem && ex_has_sec_wr_r))) begin
                        do_dispatch_non_retire = 1'b1;
                    end else if (fast_gp_fault_c) begin
                        load_ag_to_m = 1'b0;
                        start_fault0_task(8'd13, 1'b1);
                    end
                end

                EX_RMW_PROBE: begin
                    if (mmu_auth_done) begin
                        ex_auth_req_r <= 1'b0;
                        if (mmu_auth_fault) begin
                            start_fault_task(mmu_auth_fvec, mmu_auth_fherr, mmu_auth_ferr);
                        end else begin
                            auth_mode = 4'd5;
                            ex_state  <= EX_AUTH_RD;
                        end
                    end
                end

                EX_AUTH_RD: begin
                    if (mmu_auth_done) begin
                        ex_auth_req_r <= 1'b0;
                        if (mmu_auth_fault) begin
                            load_ag_to_m = 1'b0;
                            start_fault_task(mmu_auth_fvec, mmu_auth_fherr, mmu_auth_ferr);
                        end else if (!cur_is_pure_load) begin
                            mem_val_mode = 2'd2;
                            if (ex_uop.mem_op == MEM_IO_RD) begin
                                ex_dec_r.sa_gpr  <= 1'b0;
                                ex_dec_r.sa_mem  <= 1'b1;
                                ex_dec_r.sa_meip <= 1'b0;
                                ex_dec_r.sa_sel  <= 3'd1;
                                ex_uop.src_a     <= REG_MEM_VAL;
                            end
                            ex_state  <= EX_EXEC_CORE;
                        end
                    end
                end

                EX_EXEC_CORE: begin
                    if (ex_first_uop) begin
                        i_first      <= 1'b1;
                        ex_first_uop <= 1'b0;
                        esp0         <= gm[4];
                        esi0         <= gm[6];
                        edi0         <= gm[7];
                        ecx0         <= gm[1];
                    end
                    if (!x87_fast_m32_fire && !cur_is_pure_load && cur_is_store_mem &&
                        !cur_is_multi_ex && !cur_is_latch_wb && !e_vipt_ok) begin
                        if (!vipt_owner_is_m) latch_leg_vipt_probe_task();
                    end else if (!x87_fast_m32_fire && !cur_is_pure_load &&
                                 (cur_is_multi_ex || cur_is_latch_wb ||
                                  (cur_is_store_mem && !(e_vipt_ok && !e_seg_fault_r && e_pre_st_hit_w && !ex_has_sec_wr_r) && !(e_st_hold_ok_w && !e_pre_st_hit_w)) ||
                                  (!cur_is_store_mem && ex_has_sec_wr_r))) begin
                        do_dispatch_non_retire = 1'b1;
                    end else if (!x87_fast_m32_fire && !cur_is_pure_load && fast_gp_fault_c) begin
                        load_ag_to_m = 1'b0;
                        start_fault0_task(8'd13, 1'b1);
                    end
                end

                EX_AAM_DIV: begin
                    if (aam_cnt != 4'd0) begin
                        logic [8:0] r_sh;
                        r_sh = {aam_rem, aam_quo[7]};
                        if (r_sh >= {1'b0, aam_div}) begin
                            aam_rem <= r_sh[7:0] - aam_div;
                            aam_quo <= {aam_quo[6:0], 1'b1};
                        end else begin
                            aam_rem <= r_sh[7:0];
                            aam_quo <= {aam_quo[6:0], 1'b0};
                        end
                        aam_cnt <= aam_cnt - 4'd1;
                    end
                end

                EX_SIDE_WAIT: begin
                    if (eu2_done) begin
                        if (eu2_div_fault) begin
                            load_ag_to_m = 1'b0;
                            start_fault0_task(8'd0, 1'b0);
                        end else begin
                            if (eu2_t0_we) t[0] <= eu2_t0_out;
                            if (cur_is_store_mem) begin
                                pri_mode       = 3'd2;
                                e_leg_probed_r <= e_vipt_ok;
                                e_from_m_r     <= 1'b0;
                                ex_state       <= EX_PRI_WR;
                            end
                        end
                    end
                end

                EX_X87_WAIT: begin
                    if (xmem_req && mmu_auth_done && mmu_auth_fault) begin
                        load_ag_to_m = 1'b0;
                        start_fault_task(mmu_auth_fvec, mmu_auth_fherr, mmu_auth_ferr);
                    end else if (x87_done) begin
                        if (x87_irq_abort) begin
                            EIP            <= macro_eip;
                            ex_flush_v_r   <= 1'b1;
                            ex_flush_eip_r <= macro_eip;
                            use_ms_cand_r  <= 1'b0;
                            m_valid_r      <= 1'b0;
                            m_first_cyc_r  <= 1'b0;
                            load_ag_to_m   = 1'b0;
                            e_from_m_r     <= 1'b0;
                            e_leg_probed_r <= 1'b0;
                            ex_state       <= EX_IDLE;
                        end else if (x87_fault) begin
                            load_ag_to_m = 1'b0;
                            start_fault0_task(x87_fvec, 1'b0);
                        end else begin
                            if (x87_t0_we) t[0] <= x87_t0_out;
                            if (x87_t123_we) begin
                                t[1] <= x87_t1_out;
                                t[2] <= x87_t2_out;
                                t[3] <= x87_t3_out;
                            end
                            if (cur_is_store_mem && !x87_sup_mem_wr) begin
                                pri_mode       = 3'd3;
                                e_leg_probed_r <= e_vipt_ok;
                                e_from_m_r     <= 1'b0;
                                ex_state       <= EX_PRI_WR;
                            end
                        end
                    end
                end

                EX_PRI_WR: begin
                    if (pri_fault_r) begin
                        load_ag_to_m = 1'b0;
                        start_fault0_task(pri_fvec_r, pri_fherr_r);
                    end else if (!cur_is_store_mem) begin
                        if (ex_uop.sec_op == SEC_PUSH || ex_uop.sec_op == SEC_ST_EDI) begin
                            load_sec_vipt  = 1'b1;
                            e_from_m_r     <= 1'b0;
                            e_leg_probed_r <= 1'b0;
                            ex_state       <= EX_SEC_WR;
                        end
                    end else if (!e_vipt_ok) begin
                        if (!vipt_owner_is_m) latch_leg_vipt_probe_task();
                    end else if (e_seg_fault_r) begin
                        load_ag_to_m = 1'b0;
                        start_fault_task(e_seg_vec_r, e_seg_herr_r, e_seg_err_r);
                    end else if (e_pre_st_hit_w) begin
                        if (ex_uop.sec_op == SEC_PUSH || ex_uop.sec_op == SEC_ST_EDI) begin
                            load_sec_vipt  = 1'b1;
                            e_from_m_r     <= 1'b0;
                            e_leg_probed_r <= 1'b0;
                            ex_state       <= EX_SEC_WR;
                        end
                    end else if (!e_st_hold_ok_w) begin
                        auth_mode          = 4'd6;
                        ex_sec_is_second_r <= 1'b0;
                        ex_state           <= EX_SEC_WAIT;
                    end
                end

                EX_SEC_WR: begin
                    if (!e_vipt_ok) begin
                        if (!vipt_owner_is_m) begin
                            latch_leg_vipt_probe_task();
                            if (rep_active && (ex_uop.sec_op == SEC_ST_EDI)) begin
                                rep_es_valid_r  <= vipt_probe_w_ok_w && !ex_vipt_seg_fault && !dr7_any_en_r &&
                                                   !ex_vipt_sflags_r[14] &&
                                                   (ex_vipt_sflags_r[6] || (ex_vipt_slim_raw_r[11:0] == 12'hFFF));
                                rep_es_is_vga_r <= vipt_is_vga_w;
                                rep_es_c12_r    <= (ex_mem_lin_r[11:0] < ex_mem_off_r[11:0]);
                                rep_es_off_hi_r <= ex_mem_off_r[31:12];
                                rep_es_lin_hi_r <= ex_mem_lin_r[31:12];
                                rep_es_pfn_r    <= vipt_phys_w[31:12];
                                rep_pipe_r      <= rep_ds_keep_c && !rep_ds_next_lin_lo_r[12] && !rep_ds_next_off_lo_r[12] &&
                                                   (rep_ds_next_off_lo_r[11:3] != 9'h1FF) && !EFLAGS[EFL_BIT_DF] &&
                                                   d2_vipt_preread && dcache_vipt_probe_accepted;
                                ex_vipt_match_r <= rep_ds_keep_c && !rep_ds_next_lin_lo_r[12] && !rep_ds_next_off_lo_r[12] &&
                                                   (rep_ds_next_off_lo_r[11:3] != 9'h1FF) && !EFLAGS[EFL_BIT_DF] &&
                                                   d2_vipt_preread && dcache_vipt_probe_accepted;
                            end else if ((ex_uop.sec_op == SEC_PUSH) && !tlb_flush_all && !tlb_invlpg_valid) begin
                                ss_wr_valid_r   <= vipt_probe_w_ok_w && !ex_vipt_seg_fault && !dr7_any_en_r &&
                                                   !ex_vipt_sflags_r[14] &&
                                                   (ex_vipt_sflags_r[6] || (ex_vipt_slim_raw_r[11:0] == 12'hFFF)) &&
                                                   !(CR0[18] && EFLAGS[EFL_BIT_AC] && (cpl == 2'd3));
                                ss_wr_is_vga_r  <= vipt_is_vga_w;
                                ss_wr_c12_r     <= (ex_mem_lin_r[11:0] < ex_mem_off_r[11:0]);
                                ss_wr_off_hi_r  <= ex_mem_off_r[31:12];
                                ss_wr_pfn_r     <= vipt_phys_w[31:12];
                            end else if (sec_is_st_ea_w && !tlb_flush_all && !tlb_invlpg_valid) begin
                                ea_wr_valid_r   <= vipt_probe_w_ok_w && !ex_vipt_seg_fault && !dr7_any_en_r &&
                                                   !ex_vipt_sflags_r[14] &&
                                                   (ex_vipt_sflags_r[6] || (ex_vipt_slim_raw_r[11:0] == 12'hFFF)) &&
                                                   !(CR0[18] && EFLAGS[EFL_BIT_AC] && (cpl == 2'd3));
                                ea_wr_seg_r     <= ex_mar.eff_data_seg;
                                ea_wr_is_vga_r  <= vipt_is_vga_w;
                                ea_wr_c12_r     <= (ex_mem_lin_r[11:0] < ex_mem_off_r[11:0]);
                                ea_wr_off_hi_r  <= ex_mem_off_r[31:12];
                                ea_wr_pfn_r     <= vipt_phys_w[31:12];
                            end
                        end
                    end else if (e_seg_fault_r) begin
                        rep_pipe_r   <= 1'b0;
                        load_ag_to_m = 1'b0;
                        start_fault_task(e_seg_vec_r, e_seg_herr_r, e_seg_err_r);
                    end else if (!e_pre_st_hit_w) begin
                        rep_pipe_r <= 1'b0;
                        if (!((e_st_tlb_ok_r || e_st_vga_ok_r) && !dr7_any_en_r)) begin
                            auth_mode          = 4'd7;
                            ex_sec_is_second_r <= 1'b1;
                            ex_state           <= EX_SEC_WAIT;
                        end
                    end
                end

                EX_SEC_WAIT: begin
                    if (mmu_auth_done) begin
                        ex_auth_req_r <= 1'b0;
                        if (mmu_auth_fault) begin
                            load_ag_to_m = 1'b0;
                            start_fault_task(mmu_auth_fvec, mmu_auth_fherr, mmu_auth_ferr);
                        end else begin
                            if (!ex_sec_is_second_r &&
                                (ex_uop.sec_op == SEC_PUSH || ex_uop.sec_op == SEC_ST_EDI)) begin
                                rep_ds_keep_c      = 1'b0;
                                load_sec_vipt      = 1'b1;
                                e_from_m_r        <= 1'b0;
                                e_leg_probed_r    <= 1'b0;
                                ex_state          <= EX_SEC_WR;
                            end
                        end
                    end
                end

                EX_PM_WAIT: begin
                    if (pm_done) begin
                        logic [31:0] pm_eip_now;
                        pm_eip_now = pm_wb_eip_we ? pm_wb_eip : EIP;
                        if (pm_wait_mode_r != 2'd0 || pm_faulted) begin
                            ex_flush_v_r   <= 1'b1;
                            ex_flush_eip_r <= pm_eip_now;
                            ex_flush_wd_r  <= smc_active_now;
                            smc_pending_r  <= 1'b0;
                            dbg_first_done <= 1'b1;
                            debug_ip       <= pm_eip_now;
                            if (pm_wait_mode_r == 2'd1 || pm_faulted) dpi_insn_valid <= 1'b1;
                            use_ms_cand_r  <= 1'b0;
                            m_valid_r      <= 1'b0;
                            m_first_cyc_r  <= 1'b0;
                            load_ag_to_m   = 1'b0;
                            e_from_m_r     <= 1'b0;
                            e_leg_probed_r <= 1'b0;
                            ex_state       <= EX_IDLE;
                        end else begin
                            if (ex_uop.op == OP_FLAGS_CTL && ex_uop.imm15 == FCTL_IRET_COMMIT) begin
                                nmi_blocked <= 1'b0;
                            end
                            if (cur_is_store_mem) begin
                                pri_mode       = 3'd4;
                                e_from_m_r     <= 1'b0;
                                e_leg_probed_r <= 1'b0;
                                ex_state       <= EX_PRI_WR;
                            end
                        end
                    end
                end

                EX_INTA_WAIT: begin
                    if (mmu_auth_done) begin
                        ex_auth_req_r    <= 1'b0;
                        pm_sirq_r        <= 1'b1;
                        pm_ivec_r        <= mmu_auth_rdata64[7:0];
                        pm_wait_mode_r   <= 2'd3;
                        irq_notify_valid <= 1'b1;
                        irq_notify_vec   <= mmu_auth_rdata64[7:0];
                        ex_state         <= EX_PM_WAIT;
                    end
                end

                EX_WBINVD_DRN: ;

                default: begin
                    use_ms_cand_r  <= 1'b0;
                    e_from_m_r     <= 1'b0;
                    e_leg_probed_r <= 1'b0;
                    ex_state       <= EX_IDLE;
                end
            endcase

            // -----------------------------------------------------------------
            // 2. Single Shared Non-Retire Sidecar / Slow-Store Dispatch
            // -----------------------------------------------------------------
            if (do_dispatch_non_retire) begin
                if (cur_is_eu2_op) begin
                    // eu2_inst starts combinationally on eu2_disp_now -> 0 dispatch bubble!
                    ex_state    <= EX_SIDE_WAIT;
                end else if (cur_is_x87_op) begin
                    x87_start_r         <= 1'b1;
                    x87_wait_r          <= (ex_uop.op == OP_SYS_OP);
                    x87_prep_probe_ok_r <= (ex_state == EX_RUN) && (cur_is_x87_prep_st || ex_x87_is_st32_r) && e_probe_w_ok_r;
                    side_sa_r           <= cur_src_a;
                    side_sb_r           <= cur_src_b;
                    ex_state            <= EX_X87_WAIT;
                end else if (cur_is_pm_op) begin
                    if (ex_uop.op == OP_EVENT_OP && ex_uop.imm15 == EVT_SW_INT_PREP) begin
                        trap_armed <= 1'b0;
                    end
                    pm_suop_r      <= 1'b1;
                    pm_ubytes_r    <= cur_bytes;
                    side_sa_r      <= cur_src_a;
                    side_sb_r      <= cur_src_b;
                    pm_wait_mode_r <= 2'd0;
                    ex_state       <= EX_PM_WAIT;
                end else if (cur_is_aam_op) begin
                    // AAM divisor is always ex_mar.imm[7:0] (severs ex_dec_r.sb_idx -> Mux75 -> Mux291 -> use_ms_cand_r!)
                    if (ex_mar.imm[7:0] == 8'd0) begin
                        load_ag_to_m = 1'b0;
                        start_fault0_task(8'd0, 1'b0);
                    end else begin
                        aam_cnt  <= 4'd8;
                        aam_rem  <= 8'd0;
                        aam_quo  <= cur_src_a[7:0];
                        aam_div  <= ex_mar.imm[7:0];
                        ex_state <= EX_AAM_DIV;
                    end
                end else if (cur_is_wbinvd) begin
                    ex_need_cs_flush_r <= 1'b1;
                    ex_state           <= EX_WBINVD_DRN;
                end else if (cur_is_latch_wb) begin
                    pri_mode        = 3'd5;
                    ex_vipt_match_r <= cur_is_store_mem;
                    e_leg_probed_r  <= e_vipt_ok && cur_is_store_mem;
                    e_from_m_r      <= 1'b0;
                    ex_state        <= EX_PRI_WR;
                end else if (cur_is_store_mem) begin
                    pri_mode = 3'd6;
                    if (e_seg_fault_r) begin
                        load_ag_to_m = 1'b0;
                        start_fault_task(e_seg_vec_r, e_seg_herr_r, e_seg_err_r);
                    end else if (e_pre_st_hit_w) begin
                        load_sec_vipt  = 1'b1;
                        e_from_m_r     <= 1'b0;
                        e_leg_probed_r <= 1'b0;
                        ex_state       <= EX_SEC_WR;
                    end else begin
                        auth_mode          = 4'd8;
                        ex_sec_is_second_r <= 1'b0;
                        ex_state           <= EX_SEC_WAIT;
                    end
                end else if (ex_uop.sec_op == SEC_PUSH || ex_uop.sec_op == SEC_ST_EDI) begin
                    if (sec_is_st_edi_w) begin
                        if ((cur_mem_lin[31:12] != rep_ds_lin_hi_r) || (cur_mem_off[31:12] != rep_ds_off_hi_r)) begin
                            rep_ds_valid_r <= 1'b0;
                            rep_ds_keep_c   = 1'b0;
                        end
                        rep_ds_lin_lo_nxt_c   = {1'b0, cur_mem_lin[11:0]} + {9'd0, cur_bytes};
                        rep_ds_off_lo_nxt_c   = {1'b0, cur_mem_off[11:0]} + {9'd0, cur_bytes};
                        rep_ds_next_lin_lo_r <= rep_ds_lin_lo_nxt_c;
                        rep_ds_next_off_lo_r <= rep_ds_off_lo_nxt_c;
                    end
                    pri_mode       = 3'd6;
                    load_sec_vipt  = 1'b1;
                    e_from_m_r     <= 1'b0;
                    e_leg_probed_r <= 1'b0;
                    ex_state       <= EX_SEC_WR;
                end
            end

            // Shared single-port segment cache writeback (merges EX_PM_WAIT + OP_SEG_LOAD_RM)
            begin
                logic       pm_swe, rm_swe;
                logic [2:0] rm_sidx;
                rm_sidx = (ex_uop.dst >= REG_ES && ex_uop.dst <= REG_GS)
                        ? 3'(ex_uop.dst - REG_ES) : ex_mar.sreg_idx;
                pm_swe  = (ex_state == EX_PM_WAIT) && pm_wb_seg_we;
                rm_swe  = (ex_state != EX_PM_WAIT) && ret_fire_nomem && (ex_uop.op == OP_SEG_LOAD_RM);
                for (int si = 0; si < 8; si++) begin
                    if (pm_swe && (pm_wb_seg_idx == 3'(si))) begin
                        segs[si] <= pm_wb_seg_val;
                        if (si == ZSEG_CS) ex_cs_meip_blk_r <= pm_wb_seg_val.base[31:5] + macro_eip[31:5];
                    end else if (rm_swe && (rm_sidx == 3'(si))) begin
                        segs[si].sel  <= cur_src_a[15:0];
                        segs[si].base <= {12'd0, cur_src_a[15:0], 4'd0};
                        if (si == ZSEG_CS) ex_cs_meip_blk_r <= {12'd0, cur_src_a[15:1]} + macro_eip[31:5];
                        if (vm) begin
                            segs[si].limit_raw <= 20'h0FFFF;
                            segs[si].flags     <= z486_make_seg_flags(4'h2, 1'b0, 2'd3, 1'b1, 1'b0, 1'b0, 1'b0);
                        end else if (si == ZSEG_CS) begin
                            if (!segs[ZSEG_CS].flags[8]) begin
                                segs[ZSEG_CS].limit_raw <= 20'h0FFFF;
                                segs[ZSEG_CS].flags     <= z486_make_seg_flags(4'hB, 1'b1, 2'd0, 1'b1, 1'b0, 1'b0, 1'b1);
                            end else begin
                                segs[ZSEG_CS].flags[7]  <= 1'b0;
                            end
                        end else if (!segs[si].flags[8]) begin
                            segs[si].limit_raw <= 20'h0FFFF;
                            segs[si].flags     <= z486_make_seg_flags(4'h3, 1'b1, 2'd0, 1'b1, 1'b0, 1'b0, 1'b1);
                        end
                    end
                end
            end

            // Non-memory architectural side effects (decoupled from VIPT seg check / cache hit!)
            if (ret_fire_nomem) begin
                logic [31:0] ncr0_c;
                logic [2:0]  sidx_rm_c, cidx_c, inv_s_c;

                if (core_sti_inhibit_c) begin
                    inhibit_irq <= 1'b1;
                end
                case (ex_uop.op)
                    OP_SEG_LOAD_RM: begin
                        sidx_rm_c = (ex_uop.dst >= REG_ES && ex_uop.dst <= REG_GS)
                                  ? 3'(ex_uop.dst - REG_ES) : ex_mar.sreg_idx;
                        if (!vm && sidx_rm_c == ZSEG_CS) begin
                            ex_need_cs_flush_r <= 1'b1;
                        end
                    end
                    OP_DTBL_OP: begin
                        if (ex_uop.imm15 == DTBL_LGDT) begin
                            gdtr_limit <= cur_src_a[15:0];
                            gdtr_base  <= ex_mar.osz32 ? cur_src_b : {8'd0, cur_src_b[23:0]};
                        end else if (ex_uop.imm15 == DTBL_LIDT) begin
                            idtr_limit <= cur_src_a[15:0];
                            idtr_base  <= ex_mar.osz32 ? cur_src_b : {8'd0, cur_src_b[23:0]};
                        end
                    end
                    OP_SYS_OP: begin
                        cidx_c = ex_mar.reg_f;
                        case (ex_uop.imm15)
                            SYS_MOV_TO_CR: begin
                                if (cidx_c == 3'd0) begin
                                    ncr0_c = (cur_src_a & 32'hE005_003F) | 32'h0000_0010;
                                    if ((CR0[31] != ncr0_c[31]) || (CR0[16] != ncr0_c[16])) tlb_fa_r <= 1'b1;
                                    CR0 <= ncr0_c;
                                end else if (cidx_c == 3'd2) begin
                                    CR2 <= cur_src_a;
                                end else if (cidx_c == 3'd3) begin
                                    CR3      <= cur_src_a;
                                    tlb_fa_r <= 1'b1;
                                end
                            end
                            SYS_MOV_TO_DR: begin
                                case (cidx_c)
                                    3'd0, 3'd1, 3'd2, 3'd3: DR03[cidx_c[1:0]] <= cur_src_a;
                                    3'd4, 3'd6:             DR6               <= cur_src_a;
                                    default:                DR7               <= cur_src_a;
                                endcase
                            end
                            SYS_LMSW: begin
                                CR0 <= (CR0 & ~32'h0000_000E) | {28'd0, cur_src_a[3:0]} | (CR0 & 32'd1) | 32'h0000_0010;
                            end
                            SYS_CLTS: CR0[3] <= 1'b0;
                            SYS_INVLPG: begin
                                inv_s_c       = ex_mar.eff_data_seg;
                                tlb_ip_r     <= 1'b1;
                                tlb_ip_lin_r <= segs[inv_s_c].base + cur_src_a;
                            end
                            SYS_HLT: halted <= 1'b1;
                            default: ;
                        endcase
                    end
                    default: ;
                endcase
            end

            // -----------------------------------------------------------------
            // 3. Single Shared Uop Commit & Back-to-Back D2 / MSROM Handoff!
            // -----------------------------------------------------------------
            if (ret_fire) begin
                // Non-GPR Temp / Internal Register Commit (pure-FF int_wb_c severs 240 FFs of t[1..5]/tmpa/tmp_sel/desc_* from ALU!)
                if (ex_uop.sec_op == SEC_TMPA_STEP) begin
                    logic [31:0] tmpa_step_c;
                    tmpa_step_c = tmpa + {28'd0, cur_bytes};
                    if (ex_seg_lin_r)                 tmpa <= tmpa_step_c;
                    else if (ex_eff_seg_r == ZSEG_SS) tmpa <= cur_stack32 ? tmpa_step_c : {16'd0, tmpa_step_c[15:0]};
                    else                              tmpa <= ex_mar.asz32 ? tmpa_step_c : {16'd0, tmpa_step_c[15:0]};
                end
                if (!ret_sup_wb && ex_uop.dst != REG_NONE && ex_uop.mem_op != MEM_RMW) begin
                    logic [31:0] int_wb_c;
                    case (ex_state)
                        EX_SIDE_WAIT: int_wb_c = eu2_res;
                        EX_X87_WAIT:  int_wb_c = x87_res;
                        EX_PM_WAIT:   int_wb_c = pm_res;
                        default:      int_wb_c = pri_res_r;
                    endcase
                    // synthesis translate_off
                    if (((ex_uop.dst >= REG_T1 && ex_uop.dst <= REG_TMP_SEL) ||
                         (ex_uop.dst == REG_DESC_LO) || (ex_uop.dst == REG_DESC_HI)) &&
                        (int_wb_c !== ret_res)) begin
                        $fatal(1, "z486: int_wb_c=%h != ret_res=%h in state=%0d op=%0d dst=%0d",
                               int_wb_c, ret_res, ex_state, ex_uop.op, ex_uop.dst);
                    end
                    // synthesis translate_on
                    case (ex_uop.dst)
                        REG_T0: begin
                            t[0] <= (ex_wb_sz_r == 2'd0) ? {24'd0, ret_res[7:0]} :
                                    (ex_wb_sz_r == 2'd1) ? {16'd0, ret_res[15:0]} : ret_res;
                        end
                        REG_T1, REG_T2, REG_T3, REG_T4, REG_T5: begin
                            t[3'(ex_uop.dst - REG_T0)] <= (ex_wb_sz_r == 2'd0) ? {24'd0, int_wb_c[7:0]} :
                                                          (ex_wb_sz_r == 2'd1) ? {16'd0, int_wb_c[15:0]} : int_wb_c;
                        end
                        REG_TMPA:    tmpa    <= int_wb_c;
                        REG_TMP_SEL: tmp_sel <= int_wb_c[15:0];
                        REG_DESC_LO: desc_lo <= int_wb_c;
                        REG_DESC_HI: desc_hi <= int_wb_c;
                        default: ;
                    endcase
                end

                // D. DPI-C uop retire tap
                dpi_uop_valid <= 1'b1;
                dpi_uop_uip   <= cur_uip;
                dpi_uop_end   <= ex_uop.uop_end;

                // E. Next MSROM Uop vs Macro-Instruction Retirement / Back-to-Back D2 Issue
                if (!ex_uop.uop_end) begin
                    logic        same_page_st_reuse, st_c12_old, st_c12_new, rep_pipe_stay, rep_pipe_stay_pre;
                    logic        st_reuse_edi, st_reuse_tmpa, rep_stay_align_ok;
                    logic [11:0] st_sbase_lo, st_lin_lo_new, rep_stay_max12;
                    logic [11:0] rp_es_off_nxt12_c, rp_es_lin_nxt12_c;
                    logic [31:0] st_edi_off_c, st_nxt_off_c;
                    // Use fast_ptr_edi directly (SEC_TMPA_STEP now stalls via ex_writes_tmpa -> zero fast_ptr_tmpa adder!)
                    st_edi_off_c                = ex_mar.asz32 ? fast_ptr_edi : {16'd0, fast_ptr_edi[15:0]};
                    st_reuse_edi                = (ms_uop_a.addr_mode == ADDR_EDI) && (ex_vipt_seg_r == ZSEG_ES);
                    st_reuse_tmpa               = 1'b0;
                    st_nxt_off_c                = st_edi_off_c;
                    st_sbase_lo                 = ex_seg_lin_r ? 12'd0 : segs[ex_vipt_seg_r].base[11:0];
                    st_c12_old                  = (({1'b0, st_sbase_lo} + {1'b0, ex_mem_off_r[11:0]}) >= 13'h1000);
                    {st_c12_new, st_lin_lo_new} = {1'b0, st_sbase_lo} + {1'b0, st_nxt_off_c[11:0]};
                    // Pure-FF 9-bit page-end guard directly on ex_mem_off_r / ex_mem_lin_r
                    // (cuts 20b + 2x12b comparators off use_ms_cand_r -> rep_pipe_stay_pre -> rep_dw2_r!)
                    rp_es_off_nxt12_c           = ex_mem_off_r[11:0] + {8'd0, cur_rep_bytes};
                    rp_es_lin_nxt12_c           = ex_mem_lin_r[11:0] + {8'd0, cur_rep_bytes};
                    rep_stay_align_ok           = rep_dw2_r     ? (ex_mem_lin_r[1:0] <= 2'd2) :
                                                  ex_bytes_r[2] ? (ex_mem_lin_r[1:0] == 2'd0) :
                                                  ex_bytes_r[1] ? (ex_mem_lin_r[1:0] != 2'd1) : 1'b1;
                    rep_pipe_stay_pre           = rep_pipe_vipt_en &&
                                                  use_ms_cand_r && ms_can_stream && jcc_rep_cont_ok &&
                                                  rep_es_valid_r &&
                                                  (ex_mem_off_r[11:3] != 9'h1FF) &&
                                                  (ex_mem_lin_r[11:3] != 9'h1FF) &&
                                                  rep_stay_align_ok;
                    rep_pipe_stay               = rep_pipe_stay_pre && ex_vipt_hit;
                    // synthesis translate_off
                    if (rep_pipe_stay && (st_edi_off_c[31:12] !== rep_es_off_hi_r))
                        $fatal(1, "z486: rep_pipe_stay off_hi mismatch %05h != %05h", st_edi_off_c[31:12], rep_es_off_hi_r);
                    // synthesis translate_on
                    same_page_st_reuse          = use_ms_cand_r && ms_can_stream && e_vipt_ok &&
                                                  (e_st_tlb_ok_r || e_st_vga_ok_r) && !e_seg_fault_r && !dr7_any_en_r &&
                                                  (ms_uop_a.mem_op == MEM_STORE) && (st_reuse_edi || st_reuse_tmpa) &&
                                                  !ex_seg_lin_r &&
                                                  !ex_vipt_sflags_r[14] &&
                                                  (ex_vipt_sflags_r[6] || (ex_vipt_slim_raw_r[11:0] == 12'hFFF)) &&
                                                  (st_nxt_off_c[31:12] == ex_mem_off_r[31:12]) && (st_nxt_off_c[11:0] <= 12'hFFC) &&
                                                  (st_c12_new == st_c12_old) &&
                                                  (({1'b0, st_lin_lo_new[1:0]} + {1'b0, cur_bytes[2:0]}) <= 4'd4);
                    if (ret_br_tk) begin
                        EIP                <= ret_br_tgt;
                        branched_this_insn <= 1'b1;
                    end
                    EFLAGS           <= ret_efl_final;
                    fres_v_r         <= ret_upd_szp;
                    call_uip         <= ret_next_call_uip;
                    cur_uip          <= ret_next_uip;
                    e_from_m_r       <= 1'b0;
                    ex_uop           <= ms_uop_a;
                    load_cand_ex      = 1'b1;
                    if ((ex_state == EX_SEC_WR) && rep_pipe_r) begin
                        mem_val_mode      = 2'd1;
                        ex_sec_from_mem_r <= 1'b1;
                    end
                    // Decouple use_ms_cand_r from rep_pipe_stay / jcc_ecx_zero (identical value in both branches!)
                    use_ms_cand_r     <= ms_can_stream && !ms_uop_a.uop_end;
                    // Decouple ALL 100+ address/control FFs (`ex_mem_off_r`, `ex_mem_lin_r`, `e_phys_r`, `load_cand_ex_addr`)
                    // from `ex_vipt_hit` on `rep_pipe_stay_pre` (cache miss re-fetches via EX_MSROM_ADDR; 0-cycle cost on hit!)
                    if (rep_pipe_stay_pre) begin
                        logic [12:0] rp_nxt_lin_lo_c, rp_nxt_off_lo_c;
                        logic        rp_nxt_ok_c;
                        rp_nxt_lin_lo_c      = {1'b0, rep_ds_next_lin_lo_r[11:0]} + {9'd0, movs_nxt_bytes_w};
                        rp_nxt_off_lo_c      = {1'b0, rep_ds_next_off_lo_r[11:0]} + {9'd0, movs_nxt_bytes_w};
                        rp_nxt_ok_c          = !rp_nxt_lin_lo_c[12] && !rp_nxt_off_lo_c[12] &&
                                               (rp_nxt_off_lo_c[11:3] != 9'h1FF) && !dr7_any_en_r;
                        e_phys_r             <= {rep_es_pfn_r, rp_es_lin_nxt12_c};
                        rep_ds_next_lin_lo_r <= rp_nxt_lin_lo_c;
                        rep_ds_next_off_lo_r <= rp_nxt_off_lo_c;
                        ex_mem_off_r         <= {rep_es_off_hi_r, rp_es_off_nxt12_c};
                        ex_mem_lin_r         <= {rep_es_lin_hi_r, rp_es_lin_nxt12_c};
                        ex_vipt_bytes_r      <= movs_nxt_bytes_w;
                        e_leg_probed_r       <= ex_vipt_hit;
                        e_seg_fault_r        <= 1'b0;
                        e_st_tlb_ok_r        <= !rep_es_is_vga_r;
                        e_st_vga_ok_r        <=  rep_es_is_vga_r;
                        e_is_vga_r           <=  rep_es_is_vga_r;
                        ex_vipt_launched     <= 1'b0;
                        rep_pipe_r           <= ex_vipt_hit && rp_nxt_ok_c && d2_vipt_preread && dcache_vipt_probe_accepted;
                        rep_dw2_r            <= ex_vipt_hit && movs_dw2_nxt_w;
                        ex_vipt_match_r      <= ex_vipt_hit && rp_nxt_ok_c && d2_vipt_preread && dcache_vipt_probe_accepted;
                        ex_state             <= ex_vipt_hit ? EX_SEC_WR : EX_MSROM_ADDR;
                    end else begin
                        logic st_dw2_nxt_c;
                        st_dw2_nxt_c      = same_page_st_reuse && rep_w16_fwd_ok && ecx_nxt_ge2_w &&
                                            (ex_uop.mem_op == MEM_STORE) && (ex_uop.addr_mode == ADDR_EDI) &&
                                            (ex_uop.sec_op == SEC_DEC_ECX) && jcc_rep_cont_ok &&
                                            (st_edi_off_c[1:0] == 2'b00) && (st_lin_lo_new[1:0] == 2'b00);
                        e_phys_r[11:0]    <= st_lin_lo_new;
                        rep_pipe_r        <= 1'b0;
                        rep_dw2_r         <= st_dw2_nxt_c;
                        rep_st_dw2_load_c  = st_dw2_nxt_c;
                        e_leg_probed_r    <= ms_can_stream && (!uop_uses_vipt_fn(ms_uop_a) || same_page_st_reuse);
                        ex_vipt_launched  <= 1'b0;
                        ex_vipt_match_r   <= !rep_pipe_active && ms_can_stream && d2_vipt_preread;
                        load_cand_ex_addr  = 1'b1;
                        ex_state          <= ms_can_stream ? EX_RUN : EX_MSROM_ADDR;
                    end
                end else begin
                    rep_pipe_r     <= 1'b0;
                    rep_dw2_r      <= 1'b0;
                    EIP            <= ret_final_eip;
                    EFLAGS         <= ret_efl_final;
                    fres_v_r       <= ret_upd_szp;
                    dbg_first_done <= 1'b1;
                    debug_ip       <= ret_final_eip;
                    dpi_insn_valid <= 1'b1;

                    if (ret_br_res) begin
                        ex_br_v_r       <= 1'b1;
                        ex_br_eip_r     <= macro_eip;
                        ex_br_tk_r      <= ret_br_tk;
                        ex_br_ind_r     <= ret_br_ind;
                        ex_br_cond_r    <= (ex_uop.op == OP_JCC_REL) || (ex_uop.op == OP_LOOP);
                        ex_br_ctr_r     <= ex_pred_ctr;
                        ex_br_pht_idx_r <= ex_pred_pht_idx;
                        ex_br_tgt_r     <= ret_br_tgt;
                    end

                    if (ret_need_fl) begin
                        ex_flush_v_r        <= 1'b1;
                        ex_flush_eip_r      <= ret_final_eip;
                        ex_flush_wd_r       <= smc_active_now;
                        ex_flush_rsb_keep_r <= !ret_force_fl && !ex_need_cs_flush_r && !smc_active_now &&
                                               !branched_this_insn &&
                                               (ex_uop.op == OP_JCC_REL || ex_uop.op == OP_JMP_REL ||
                                                ex_uop.op == OP_JMP_NEAR_ABS || ex_uop.op == OP_LOOP);
                        ex_flush_rsb_sp_r   <= ex_rsb_sp;
                        ex_flush_rsb_cnt_r  <= ex_rsb_cnt;
                        smc_pending_r       <= 1'b0;
                        m_valid_r           <= 1'b0;
                        m_first_cyc_r       <= 1'b0;
                        load_ag_to_m        = 1'b0;
                    end
                    ex_need_cs_flush_r <= 1'b0;

                    if ((ret_take_tf || ret_take_db) && !single_step) begin
                        DR6            <= DR6 | (ret_take_db ? {28'd0, dbg_data_match} : 32'd0)
                                              | (ret_take_tf ? 32'h0000_4000 : 32'd0);
                        dbg_dclr_r     <= 1'b1;
                        pm_sexc_r      <= 1'b1;
                        pm_evec_r      <= 8'd1;
                        pm_eherr_r     <= 1'b0;
                        pm_etrap_r     <= 1'b1;
                        pm_wait_mode_r <= 2'd2;
                        use_ms_cand_r  <= 1'b0;
                        m_valid_r      <= 1'b0;
                        m_first_cyc_r  <= 1'b0;
                        load_ag_to_m   = 1'b0;
                        e_from_m_r     <= 1'b0;
                        e_leg_probed_r <= 1'b0;
                        ex_state       <= EX_PM_WAIT;
                    end else if (!(m_to_e_fire || ag_to_e_fire)) begin
                        use_ms_cand_r  <= 1'b0;
                        e_from_m_r     <= 1'b0;
                        e_leg_probed_r <= 1'b0;
                        ex_state       <= EX_IDLE;
                    end
                end
            end

            // Decouple M->E and AG->E register enables from ret_fire/mmu_auth_done/smc_hit_all!
            load_m_to_ex  = m_to_e_fire;
            load_ag_to_ex = !m_to_e_fire && ag_to_e_fire;
            // synthesis translate_off
            if (e_can_chain_m && (!ret_fire || !ex_uop.uop_end || smc_hit_all ||
                                  (ret_need_fl && !((((ex_uop.op == OP_JCC_REL) && (ex_mar_cc_true != ex_pred_taken)) ||
                                                     ((ex_state == EX_EXEC_CORE) && (ex_uop.op == OP_RET_NEAR) &&
                                                      ex_pred_taken && (ret_br_tgt_w != ex_pred_tgt))) &&
                                                    !ret_force_fl && !ex_need_cs_flush_r && !smc_active_now && !branched_this_insn)) ||
                                  ((ret_take_tf || ret_take_db) && !single_step))) begin
                $fatal(1, "z486: e_can_chain_m invariant violated in state=%0d ret=%0b end=%0b fl=%0b smc=%0b tf=%0b db=%0b",
                       ex_state, ret_fire, ex_uop.uop_end, ret_need_fl, smc_hit_all, ret_take_tf, ret_take_db);
            end
            // synthesis translate_on

            if (load_ag_to_ex) begin
                e_from_m_r         <= 1'b0;
                e_split_hi_r       <= 1'b0;
                rep_es_valid_r     <= 1'b0;
                macro_eip          <= iq_macro_eip;
                ex_next_eip_raw_r  <= ag_next_eip_raw_w;
                ex_cs_meip_blk_r   <= ag_cs_meip_blk_w;
                EIP                <= iq_macro_eip;
                esp0               <= gm[4];
                esi0               <= gm[6];
                edi0               <= gm[7];
                ecx0               <= gm[1];
                trap_armed         <= EFLAGS[EFL_BIT_TF] && !inhibit_tf;
                inhibit_irq        <= 1'b0;
                inhibit_tf         <= 1'b0;
                branched_this_insn <= 1'b0;
                rep_active         <= 1'b0;
                rep_pipe_r         <= 1'b0;
                ex_need_cs_flush_r <= 1'b0;
                dbg_dclr_r         <= 1'b1;
                ex_mar             <= iq_mar;
                ex_ea_ctl          <= iq_ea_ctl;
                ex_pred_taken      <= iq_pred_taken;
                ex_pred_ctr        <= iq_pred_ctr;
                ex_pred_pht_idx    <= iq_pred_pht_idx;
                ex_pred_tgt        <= iq_pred_tgt;
                ex_rsb_sp          <= iq_rsb_sp;
                ex_rsb_cnt         <= iq_rsb_cnt;
                i_issue            <= 1'b1;

                if (iq_any_fault) begin
                    e_leg_probed_r <= 1'b0;
                    if (iq_bp_fault) begin
                        DR6      <= DR6 | {28'd0, iq_bp_hit_m};
                        EFLAGS   <= eflags_arch | (32'd1 << EFL_BIT_RF);
                        fres_v_r <= 1'b0;
                    end
                    if (iq_fault_cr2_we) CR2 <= iq_fault_cr2_val;
                    start_fault_task(iq_fault_vec, iq_fault_herr, iq_fault_err);
                end else begin
                    if ((iq_disp_attr & DISP_FLAG_INHIBIT) != 6'd0) begin
                        inhibit_irq <= 1'b1;
                        inhibit_tf  <= 1'b1;
                    end
                    if (iq_is_msrom) begin
                        e_leg_probed_r <= 1'b0;
                        rep_active     <= iq_is_rep_str;
                        ex_in_msrom    <= 1'b1;
                        ex_first_uop   <= 1'b1;
                        cur_uip        <= iq_msrom_entry;
                        use_ms_cand_r  <= 1'b1;
                        ex_state       <= EX_MSROM_LAT;
                    end else begin
                        e_leg_probed_r   <= !(cand_is_load_mem || cand_is_store_mem || cand_is_x87_prep_st);
                        ex_in_msrom      <= 1'b0;
                        ex_first_uop     <= 1'b1;
                        ex_vipt_launched <= 1'b0;
                        ex_vipt_match_r  <= d2_vipt_preread && d2_preread_is_ag;
                        use_ms_cand_r    <= !iq_uop.uop_end;
                        cur_uip          <= 11'd0;
                        ex_uop            <= iq_uop;
                        load_cand_ex       = 1'b1;
                        load_cand_ex_addr  = 1'b1;
                        ex_state          <= EX_RUN;
                    end
                end
            end

            // Unified authoritative MMU request & pri_*_r load ports (eliminates 9x77b + 7x140b priority muxes!)
            if (auth_mode != 4'd0) begin
                ex_auth_req_r    <= 1'b1;
                ex_auth_seg_r    <= ex_vipt_seg_r;
                ex_auth_off_r    <= (auth_mode == 4'd4) ? {16'd0, cur_src_a[15:0]} : cur_mem_off;
                ex_auth_bytes_r  <= (auth_mode == 4'd1) ? 4'd1 :
                                    (auth_mode == 4'd2) ? cur_load_bytes : cur_rep_bytes;
                ex_auth_seglin_r <= (auth_mode == 4'd4) ? 1'b1 :
                                    (auth_mode == 4'd7) ? 1'b0 : cur_seg_lin;
                ex_auth_sup_r    <= ((auth_mode == 4'd2) || (auth_mode == 4'd6) || (auth_mode == 4'd8)) && cur_is_sys_mem;
                case (auth_mode)
                    4'd1: ex_auth_kind_r <= AUTH_INTA;
                    4'd3: ex_auth_kind_r <= AUTH_PROBE_W;
                    4'd4: ex_auth_kind_r <= (ex_uop.mem_op == MEM_IO_RD) ? AUTH_IO_RD : AUTH_IO_WR;
                    4'd6, 4'd7, 4'd8: ex_auth_kind_r <= AUTH_WR;
                    default: ex_auth_kind_r <= AUTH_RD;
                endcase
            end
            // Preload ex_auth_wdata_r strictly off pure FFs whenever not in EX_AUTH_WR (severs vipt_probe_lin_r -> dcache -> ex_vipt_hit -> auth_mode -> ex_auth_wdata_r!)
            if ((ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE) || (ex_state == EX_PRI_WR) || (ex_state == EX_SEC_WR)) begin
                if (ex_uop.mem_op == MEM_IO_WR)
                    ex_auth_wdata_r <= cur_src_b;
                else if ((ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE))
                    ex_auth_wdata_r <= core_eff_store_c;
                else
                    ex_auth_wdata_r <= ((ex_state == EX_SEC_WR) && ex_sec_from_mem_r) ? mem_val_r : pri_store_w;
            end
            if (pri_mode != 3'd0) begin
                ex_sec_from_mem_r <= (pri_mode == 3'd1) || (pri_mode == 3'd7);
                pri_cmpxchg_eax_r <= (pri_mode == 3'd5) && latch_cmpxchg_eax_c;
                pri_fault_r       <= (pri_mode == 3'd5) && core_do_fault_c;
                pri_upd_szp_r     <= (pri_mode == 3'd5) ? latch_upd_szp_c :
                                     (pri_mode == 3'd6) ? core_upd_szp_c  : 1'b0;
                if (pri_mode == 3'd5) begin
                    pri_fvec_r  <= core_fvec_c;
                    pri_fherr_r <= core_fherr_c;
                end
                case (pri_mode)
                    3'd1, 3'd7: begin
                        pri_res_r         <= 32'd0;
                        pri_sup_wb_r      <= 1'b0;
                        pri_efl_r         <= eflags_arch;
                        pri_br_res_r      <= 1'b0;
                        pri_br_taken_r    <= 1'b0;
                        pri_force_flush_r <= 1'b0;
                        pri_halted_next_r <= halted;
                    end
                    3'd2: begin
                        pri_res_r         <= eu2_res;
                        pri_sup_wb_r      <= 1'b0;
                        pri_efl_r         <= eu2_eflags_we ? eu2_eflags_out : eflags_arch;
                        pri_br_res_r      <= 1'b0;
                        pri_br_taken_r    <= 1'b0;
                        pri_force_flush_r <= 1'b0;
                        pri_halted_next_r <= halted;
                    end
                    3'd3: begin
                        pri_res_r         <= x87_res;
                        pri_sup_wb_r      <= (ex_uop.op == OP_SYS_OP);
                        pri_efl_r         <= eflags_arch;
                        pri_br_res_r      <= 1'b0;
                        pri_br_taken_r    <= 1'b0;
                        pri_force_flush_r <= 1'b0;
                        pri_halted_next_r <= halted;
                    end
                    3'd4: begin
                        pri_res_r         <= pm_res;
                        pri_sup_wb_r      <= pm_sup_wb;
                        pri_efl_r         <= pm_wb_efl_we ? pm_wb_efl : eflags_arch;
                        pri_br_res_r      <= pm_branched;
                        pri_br_taken_r    <= pm_branched;
                        pri_force_flush_r <= pm_branched;
                        pri_halted_next_r <= pm_halted_set ? 1'b1 : halted;
                    end
                    3'd5: begin
                        pri_res_r         <= latch_res_c;
                        pri_sup_wb_r      <= latch_sup_wb_c;
                        pri_efl_r         <= latch_efl_c;
                        pri_br_res_r      <= core_br_res_c;
                        pri_br_taken_r    <= core_br_tk_c;
                        pri_force_flush_r <= core_force_fl_c;
                        pri_halted_next_r <= core_hlt_next_c;
                    end
                    default: begin
                        pri_res_r         <= core_fast_res_c;
                        pri_sup_wb_r      <= core_sup_wb_c;
                        pri_efl_r         <= core_efl_c;
                        pri_br_res_r      <= core_br_res_c;
                        pri_br_taken_r    <= core_br_tk_c;
                        pri_force_flush_r <= core_force_fl_c;
                        pri_halted_next_r <= core_hlt_next_c;
                    end
                endcase
                // Decouple pri_br_tgt_r/pri_br_tgt_eq_r/pri_br_ind_r from x87_done/eu2_done/fres_r!
                if ((pri_mode == 3'd4) || (pri_mode == 3'd5) || (pri_mode == 3'd6)) begin
                    pri_br_tgt_r    <= (pri_mode == 3'd4) ? (pm_wb_eip_we ? pm_wb_eip : EIP) : core_br_tgt_c;
                    pri_br_ind_r    <= (pri_mode == 3'd4) ? 1'b1 : core_br_ind_c;
                    pri_br_tgt_eq_r <= (pri_mode == 3'd4) ? 1'b0 :
                                       ((ex_uop.op == OP_JMP_NEAR_ABS) || (ex_uop.op == OP_CALL_NEAR_ABS)) ? (abs_br_tgt == ex_pred_tgt) :
                                       (ex_uop.op == OP_RET_NEAR) ? ret_pred_eq_w : ex_rel_pred_eq_r;
                end
            end

            // Single unified candidate/secondary EX & Stage-M pipeline register load ports
            begin
                logic        may_load_sec_c;
                logic [2:0]  nxt_vseg, vipt_seg_rd_idx;
                logic [13:0] vipt_seg_sel_hi_w;
                logic [15:0] vipt_seg_flags_w;
                logic [19:0] vipt_seg_lim_raw_w;
                logic [31:0] nxt_off, nxt_lin;
                logic [3:0]  nxt_vbytes;
                logic [23:0] cand_pwh0;
                may_load_sec_c     = ex_has_sec_wr_r &&
                                     ((ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE) ||
                                      (ex_state == EX_PRI_WR) || ((ex_state == EX_SEC_WAIT) && !ex_sec_is_second_r));
                nxt_vseg           = may_load_sec_c ? sec_seg    : cand_sidx;
                nxt_off            = may_load_sec_c ? sec_off    : cand_off;
                nxt_lin            = may_load_sec_c ? sec_lin    : cand_lin;
                nxt_vbytes         = may_load_sec_c ? cur_bytes  : cand_vipt_bytes;
                // load_ag_to_m & may_load_sec_c are mutually exclusive (asserted below), so nxt_* is already cand_* on load_ag_to_m!
                vipt_seg_rd_idx    = nxt_vseg;
                vipt_seg_sel_hi_w  = segs[vipt_seg_rd_idx].sel[15:2];
                vipt_seg_flags_w   = segs[vipt_seg_rd_idx].flags;
                vipt_seg_lim_raw_w = segs[vipt_seg_rd_idx].limit_raw;
                cand_pwh0          = calc_pwh0_fn(cand_uop_in, cand_dst_gpr, cand_dst_idx, cand_dec.dst_hi8, cand_dec.wb_sz);

                // synthesis translate_off
                if (ag_to_m_fire && may_load_sec_c) begin
                    $fatal(1, "z486: ag_to_m_fire && may_load_sec_c in state=%0d!", ex_state);
                end
                if (load_cand_ex && may_load_sec_c) begin
                    $fatal(1, "z486: load_cand_ex && may_load_sec_c in state=%0d!", ex_state);
                end
                if (load_cand_ex && load_m_to_ex) begin
                    $fatal(1, "z486: load_cand_ex && load_m_to_ex in state=%0d!", ex_state);
                end
                if (load_cand_ex && ag_to_m_fire) begin
                    $fatal(1, "z486: load_cand_ex && ag_to_m_fire in state=%0d!", ex_state);
                end
                if (load_sec_vipt && (!may_load_sec_c || load_m_to_ex || ag_to_m_fire)) begin
                    $fatal(1, "z486: bad load_sec_vipt in state=%0d!", ex_state);
                end
                if (e_pre_st_req_w && (ex_state == EX_RUN) &&
                    (fast_non_alu_wdata_c !== core_eff_store_c)) begin
                    $fatal(1, "z486: fast_non_alu_wdata_c=%h != core_eff_store_c=%h op=%0d mop=%0d",
                           fast_non_alu_wdata_c, core_eff_store_c, ex_uop.op, ex_uop.mem_op);
                end
                if ((ag_to_m_fire || ag_to_e_fire) && (ea_ix_e_hit_w || ea_bs_e_hit_w) &&
                    (ex_state == EX_RUN) && ex_is_pure_load_r && (!e_ld_ok_r || e_split_hi_r || !e_vipt_ok)) begin
                    $fatal(1, "z486: E->AG pure-load bypass with incomplete mem_val_r! ld_ok=%0b split_hi=%0b vipt_ok=%0b",
                           e_ld_ok_r, e_split_hi_r, e_vipt_ok);
                end
                // synthesis translate_on

                // Only the 1-bit m_valid_r depends on flush/fault gating (load_ag_to_m);
                // all ~400 m_r.* data FFs load directly on ag_to_m_fire (decoupled from ret_need_fl / mispred!).
                if (load_ag_to_m) m_valid_r <= 1'b1;

                if (ag_to_m_fire) begin
                    logic ag_uses_vipt_c, ag_probe_ok_c;
                    ag_uses_vipt_c = cand_is_load_mem || cand_is_store_mem || cand_is_x87_prep_st;
                    ag_probe_ok_c  = d2_vipt_preread && d2_preread_is_ag && d2_vipt_ready;
                    m_first_cyc_r         <= load_ag_to_m && (!ag_uses_vipt_c || ag_probe_ok_c);
                    m_vipt_match_r        <= ag_uses_vipt_c && ag_probe_ok_c;
                    m_lat_valid_r         <= 1'b0;
                    m_lat_reprobe_r       <= ag_uses_vipt_c && !ag_probe_ok_c;
                    m_r.mar               <= iq_mar;
                    // Prune dead AG-only MAR fields in Stage M (never read in M or single-uop E)
                    m_r.mar.disp          <= 32'd0;
                    m_r.mar.has_modrm     <= 1'b0;
                    m_r.mar.moffs         <= 1'b0;
                    m_r.mar.grp_valid     <= 1'b0;
                    m_r.mar.lock_pfx      <= 1'b0;
                    m_r.mar.rep_pfx       <= 2'd0;
                    m_r.uop               <= iq_uop;
                    m_r.macro_eip         <= iq_macro_eip;
                    m_r.inhibit_irq       <= (iq_disp_attr & DISP_FLAG_INHIBIT) != 6'd0;
                    m_r.pred_taken        <= iq_pred_taken;
                    m_r.pred_ctr          <= iq_pred_ctr;
                    m_r.pred_pht_idx      <= iq_pred_pht_idx;
                    m_r.pred_tgt          <= iq_pred_tgt;
                    m_r.rsb_sp            <= iq_rsb_sp;
                    m_r.rsb_cnt           <= iq_rsb_cnt;
                    m_r.dec               <= cand_dec;
                    m_r.sa_idx            <= cand_sa_idx;
                    m_r.dst_gpr           <= cand_dst_gpr;
                    m_r.dst_idx           <= cand_dst_idx;
                    m_r.vipt_bytes        <= cand_vipt_bytes;
                    m_r.ea_fwd_mask       <= cand_ea_fwd_mask;
                    m_r.ea_fwd_en         <= cand_ea_fwd_en;
                    m_r.sp_delta          <= cand_sp_delta;
                    m_r.e_sp_delta        <= cand_e_sp_delta;
                    m_r.vipt_ssel_hi      <= vipt_seg_sel_hi_w;
                    m_r.vipt_sflags       <= vipt_seg_flags_w;
                    m_r.vipt_slim_raw     <= vipt_seg_lim_raw_w;
                    m_r.mem_off           <= cand_off;
                    m_r.mem_lin           <= cand_lin;
                    m_r.next_eip_raw      <= ag_next_eip_raw_w;
                    m_r.cs_meip_blk       <= ag_cs_meip_blk_w;
                end

                if (load_m_to_ex) begin
                    logic        m_load_to_sec_c, m_x87_fast_m32_c;
                    logic [23:0] m_pwh0_c;
                    m_load_to_sec_c  = m_r.dec.is_load_mem && !m_is_store_w && !m_r.dec.is_multi_ex &&
                                       (m_r.uop.flag_ctl == FLG_NONE) && (m_r.uop.src_a == REG_MEM_VAL) &&
                                       (m_r.uop.op == OP_MOV) &&
                                       ((m_r.uop.sec_op == SEC_ST_EDI) || (m_r.uop.sec_op == SEC_PUSH));
                    m_x87_fast_m32_c = m_r.dec.x87_is_m32 && x87_fast_m32_ready;
                    m_pwh0_c         = calc_pwh0_fn(m_r.uop, m_r.dst_gpr, m_r.dst_idx, m_r.dec.dst_hi8, m_r.dec.wb_sz);

                    macro_eip            <= m_r.macro_eip;
                    ex_next_eip_raw_r    <= m_r.next_eip_raw;
                    ex_cs_meip_blk_r     <= m_r.cs_meip_blk;
                    EIP                  <= m_r.macro_eip;
                    trap_armed           <= 1'b0;
                    inhibit_irq          <= m_r.inhibit_irq;
                    inhibit_tf           <= m_r.inhibit_irq;
                    branched_this_insn   <= 1'b0;
                    rep_active           <= 1'b0;
                    rep_pipe_r           <= 1'b0;
                    ex_need_cs_flush_r   <= 1'b0;
                    dbg_dclr_r           <= 1'b1;
                    i_issue              <= 1'b1;
                    ex_in_msrom          <= 1'b0;
                    ex_first_uop         <= 1'b1;
                    ex_vipt_launched     <= 1'b0;
                    use_ms_cand_r        <= 1'b0;
                    cur_uip              <= 11'd0;

                    ex_mar               <= m_r.mar;
                    ex_mar.imm2          <= ex_mar.imm2; // single-uop Stage M never uses imm2
                    ex_uop               <= m_r.uop;
                    ex_uop.next_uaddr    <= ex_uop.next_uaddr; // single-uop Stage M never uses MSROM flow fields
                    ex_uop.flow_op       <= ex_uop.flow_op;
                    ex_uop.ucond         <= ex_uop.ucond;
                    ex_pred_taken        <= m_r.pred_taken;
                    ex_pred_ctr          <= m_r.pred_ctr;
                    ex_pred_pht_idx      <= m_r.pred_pht_idx;
                    ex_pred_tgt          <= m_r.pred_tgt;
                    ex_rsb_sp            <= m_r.rsb_sp;
                    ex_rsb_cnt           <= m_r.rsb_cnt;
                    ex_dec_r             <= m_r.dec;
                    ex_sa_idx_r          <= m_r.sa_idx;
                    ex_vipt_bytes_r      <= m_r.vipt_bytes;
                    ex_dst_pwh0_r        <= m_pwh0_c;
                    ex_vipt_seg_r        <= m_r.dec.eff_seg;
                    ex_vipt_ssel_hi_r    <= m_r.vipt_ssel_hi;
                    ex_vipt_sflags_r     <= m_r.vipt_sflags;
                    ex_vipt_slim_raw_r   <= m_r.vipt_slim_raw;
                    ex_mem_off_r         <= m_r.mem_off;
                    ex_mem_lin_r         <= m_r.mem_lin;
                    ex_sp_delta_r        <= m_r.e_sp_delta;

                    e_from_m_r           <= 1'b1;
                    e_leg_probed_r       <= 1'b0;
                    rep_es_valid_r       <= 1'b0;
                    rep_ds_valid_r       <= 1'b0;
                    if (m_is_split_ld_ff)
                        rep_ds_pfn_r     <= m_eff_phys[31:12];
                    e_ld_ok_r            <= m_eff_ld_ok;
                    e_split_hi_r         <= m_is_split_ld_ff && m_eff_split_lo_hit && d2_vipt_preread && dcache_vipt_probe_accepted;
                    e_st_tlb_ok_r        <= m_eff_st_tlb_ok;
                    e_st_vga_ok_r        <= m_eff_st_vga_ok;
                    e_rd_tlb_ok_r        <= m_eff_rd_tlb_ok;
                    e_probe_w_ok_r       <= m_eff_probe_ok;
                    e_is_vga_r           <= m_eff_is_vga;
                    e_seg_fault_r        <= m_eff_seg_fault;
                    e_seg_vec_r          <= m_eff_seg_vec;
                    e_seg_herr_r         <= m_eff_seg_herr;
                    e_seg_err_r          <= m_eff_seg_err;
                    e_phys_r             <= m_eff_phys;

                    mem_val_mode = 2'd3;

                    if ((m_r.uop.mem_op == MEM_PUSH) && !m_r.dec.seg_lin && (m_r.dec.eff_seg == ZSEG_SS) &&
                        !tlb_flush_all && !tlb_invlpg_valid && !ex_seg_or_sys_op_r &&
                        !(ex_state != EX_IDLE && ((ex_uop.op == OP_FLAGS_CTL) || (ex_uop.op == OP_SEG_LOAD_RM) || (ex_uop.op == OP_SYS_OP))) &&
                        m_eff_probe_ok && !m_eff_seg_fault && !dr7_any_en_r &&
                        !m_r.vipt_sflags[14] &&
                        (m_r.vipt_sflags[6] || (m_r.vipt_slim_raw[11:0] == 12'hFFF)) &&
                        !(CR0[18] && EFLAGS[EFL_BIT_AC] && (cpl == 2'd3))) begin
                        ss_wr_valid_r  <= 1'b1;
                        ss_wr_is_vga_r <= m_eff_is_vga;
                        ss_wr_c12_r    <= (m_r.mem_lin[11:0] < m_r.mem_off[11:0]);
                        ss_wr_off_hi_r <= m_r.mem_off[31:12];
                        ss_wr_pfn_r    <= m_eff_phys[31:12];
                    end

                    if ((m_r.dec.is_load_mem || m_is_rmw_w) && m_eff_ld_ok && !m_load_to_sec_c &&
                        ((m_r.uop.eu_sel != EU_X87) || m_x87_fast_m32_c)) begin
                        ex_state <= EX_EXEC_CORE;
                    end else begin
                        ex_state <= EX_RUN;
                    end
                end else if (load_cand_ex_addr || load_sec_vipt) begin
                    ex_vipt_seg_r      <= nxt_vseg;
                    ex_vipt_ssel_hi_r  <= vipt_seg_sel_hi_w;
                    ex_vipt_sflags_r   <= vipt_seg_flags_w;
                    ex_vipt_slim_raw_r <= vipt_seg_lim_raw_w;
                    ex_vipt_bytes_r    <= rep_st_dw2_load_c ? 4'd4 : nxt_vbytes;
                    ex_mem_off_r       <= nxt_off;
                    ex_mem_lin_r       <= nxt_lin;
                    if (load_sec_vipt) begin
                        // Algebraic carry12 check: when seg.base is unchanged & off_hi matches, lin_hi matches iff carry12 matches!
                        // Replaces 32-bit sec_base+sec_off + 20-bit cmp with 12-bit add + 1-bit XNOR (-4.5 ns off segs.base -> rep_pipe_r!)
                        logic [12:0] sec_lo13_c;
                        logic        sec_reuse_c, ss_wr_reuse_c, ea_wr_reuse_c;
                        sec_lo13_c  = {1'b0, sec_base[11:0]} + {1'b0, sec_off[11:0]};
                        sec_reuse_c = rep_active && rep_es_valid_r && !dr7_any_en_r &&
                                      sec_is_st_edi_w &&
                                      (sec_edi_off[31:12] == rep_es_off_hi_r) && (sec_edi_off[11:0] <= 12'hFFC) &&
                                      (sec_lo13_c[12] == rep_es_c12_r) &&
                                      (({1'b0, sec_lo13_c[1:0]} + {1'b0, cur_bytes[2:0]}) <= 4'd4);
                        ss_wr_reuse_c = ss_wr_valid_r && !dr7_any_en_r && !tlb_flush_all && !tlb_invlpg_valid &&
                                        !(CR0[18] && EFLAGS[EFL_BIT_AC] && (cpl == 2'd3)) &&
                                        (ex_uop.sec_op == SEC_PUSH) &&
                                        (sec_push_off[31:12] == ss_wr_off_hi_r) && (sec_push_off[11:0] <= 12'hFFC) &&
                                        (sec_lo13_c[12] == ss_wr_c12_r) &&
                                        (({1'b0, sec_lo13_c[1:0]} + {1'b0, cur_bytes[2:0]}) <= 4'd4);
                        ea_wr_reuse_c = ea_wr_valid_r && !dr7_any_en_r && !tlb_flush_all && !tlb_invlpg_valid &&
                                        !(CR0[18] && EFLAGS[EFL_BIT_AC] && (cpl == 2'd3)) &&
                                        sec_is_st_ea_w && (ex_mar.eff_data_seg == ea_wr_seg_r) &&
                                        (sec_ea_off[31:12] == ea_wr_off_hi_r) && (sec_ea_off[11:0] <= 12'hFFC) &&
                                        (sec_lo13_c[12] == ea_wr_c12_r) &&
                                        (({1'b0, sec_lo13_c[1:0]} + {1'b0, cur_bytes[2:0]}) <= 4'd4);
                        // synthesis translate_off
                        if (sec_reuse_c && (sec_lin[31:12] !== rep_es_lin_hi_r)) begin
                            $fatal(1, "z486: sec_reuse_c carry12 mismatch lin=%08h != hi=%05h", sec_lin, rep_es_lin_hi_r);
                        end
                        // synthesis translate_on
                        e_leg_probed_r <= sec_reuse_c || ss_wr_reuse_c || ea_wr_reuse_c;
                        rep_ds_page_ok_c = rep_ds_keep_c && !rep_ds_lin_lo_nxt_c[12] && !rep_ds_off_lo_nxt_c[12] &&
                                           (rep_ds_off_lo_nxt_c[11:3] != 9'h1FF);
                        rep_pipe_r     <= sec_reuse_c && rep_ds_page_ok_c && !EFLAGS[EFL_BIT_DF] &&
                                          d2_vipt_preread && dcache_vipt_probe_accepted;
                        if (sec_reuse_c)
                            ex_vipt_match_r <= rep_ds_page_ok_c && !EFLAGS[EFL_BIT_DF] &&
                                               d2_vipt_preread && dcache_vipt_probe_accepted;
                        // Unconditionally preload reuse regs (unused when e_leg_probed_r==0; cuts reuse_c off 36 FFs' ena!)
                        e_seg_fault_r  <= 1'b0;
                        e_st_tlb_ok_r  <= (ex_uop.sec_op == SEC_PUSH) ? !ss_wr_is_vga_r :
                                          sec_is_st_ea_w              ? !ea_wr_is_vga_r : !rep_es_is_vga_r;
                        e_st_vga_ok_r  <= (ex_uop.sec_op == SEC_PUSH) ?  ss_wr_is_vga_r :
                                          sec_is_st_ea_w              ?  ea_wr_is_vga_r :  rep_es_is_vga_r;
                        e_is_vga_r     <= (ex_uop.sec_op == SEC_PUSH) ?  ss_wr_is_vga_r :
                                          sec_is_st_ea_w              ?  ea_wr_is_vga_r :  rep_es_is_vga_r;
                        e_phys_r       <= {(ex_uop.sec_op == SEC_PUSH) ? ss_wr_pfn_r :
                                           sec_is_st_ea_w              ? ea_wr_pfn_r : rep_es_pfn_r, sec_lin[11:0]};
                    end
                end

                // synthesis translate_off
                if (load_cand_ex !== load_cand_dec_w) begin
                    $fatal(1, "z486: load_cand_ex=%0b != load_cand_dec_w=%0b in state=%0d",
                           load_cand_ex, load_cand_dec_w, ex_state);
                end
                // synthesis translate_on
                if (load_cand_dec_w) begin
                    ex_dec_r              <= cand_dec;
                    ex_dec_r.rel_tgt      <= ex_dec_r.rel_tgt;
                end
                if (load_cand_rel_w) begin
                    ex_dec_r.rel_tgt      <= cand_dec.rel_tgt;
                end
                if (load_cand_aux_w) begin
                    ex_sa_idx_r   <= cand_sa_idx;
                    ex_dst_pwh0_r <= cand_pwh0;
                    ex_sp_delta_r <= cand_e_sp_delta;
                end

                // Single unified mem_val_r formatter & load port (data mux driven strictly by pure FFs, decoupled from m_to_e_fire!)
                if (mem_val_mode != 2'd0) begin
                    logic [31:0] mv_raw_c;
                    logic [2:0]  mv_fmt_c;
                    logic [3:0]  mv_mop_c;
                    logic [1:0]  mv_sz_c;
                    logic        mv_src_auth_c, mv_src_run_c, mv_src_m_c, mv_is_pure_c, mv_is_raw_c;
                    logic        mv_m_raw_c;
                    mv_src_auth_c = (ex_state == EX_AUTH_RD) && !ex_is_pure_load_r;
                    mv_src_run_c  = ((ex_state == EX_RUN) && (!e_vipt_ok || e_split_hi_r)) ||
                                    ((ex_state == EX_SEC_WR) && rep_pipe_r);
                    mv_src_m_c    = !mv_src_auth_c && !mv_src_run_c;
                    mv_m_raw_c    = m_is_rmw_w || m_is_split_ld_ff || (m_r.uop.sec_op == SEC_PUSH) ||
                                    (m_r.uop.sec_op == SEC_ST_EDI) || (m_r.uop.eu_sel == EU_X87);
                    // synthesis translate_off
                    if ((mv_src_auth_c ? 2'd2 : mv_src_run_c ? 2'd1 : 2'd3) !== mem_val_mode) begin
                        $fatal(1, "z486: mem_val_mode=%0d != pure-FF src (auth=%0b run=%0b) state=%0d",
                               mem_val_mode, mv_src_auth_c, mv_src_run_c, ex_state);
                    end
                    // synthesis translate_on
                    mv_raw_c     = mv_src_m_c    ? m_eff_rdata :
                                   mv_src_auth_c ? mmu_auth_rdata64[31:0] :
                                   e_split_hi_r  ? ((cur_mem_lin[1:0] == 2'd1) ? {ex_vipt_rdata[7:0],  mem_val_r[23:0]} :
                                                    (cur_mem_lin[1:0] == 2'd2) ? {ex_vipt_rdata[15:0], mem_val_r[15:0]} :
                                                                                 {ex_vipt_rdata[23:0], mem_val_r[7:0]}) :
                                   ex_vipt_rdata;
                    mv_is_pure_c = mv_src_m_c    ? m_r.dec.is_pure_load :
                                   (mv_src_run_c && !(ex_state == EX_SEC_WR)) ? cur_is_pure_load : 1'b0;
                    mv_is_raw_c  = mv_src_m_c    ? mv_m_raw_c :
                                   mv_src_run_c  ? (((ex_state == EX_SEC_WR) && rep_pipe_r) || cur_is_rmw || cur_is_load_to_sec) : 1'b0;
                    mv_mop_c     = mv_src_m_c    ? m_r.uop.mem_op : ex_uop.mem_op;
                    mv_sz_c      = mv_src_m_c    ? m_r.dec.sz : ex_sz_r;
                    if (mv_is_pure_c) begin
                        mv_fmt_c = mv_src_m_c ? m_r.dec.load_fmt : ex_load_fmt_r;
                    end else if (mv_is_raw_c) begin
                        mv_fmt_c = 3'd0;
                    end else begin
                        case (mv_mop_c)
                            MEM_LOAD_ZEXT8:  mv_fmt_c = 3'd1;
                            MEM_LOAD_SEXT8:  mv_fmt_c = (mv_sz_c == 2'd1) ? 3'd5 : 3'd2;
                            MEM_LOAD_ZEXT16: mv_fmt_c = 3'd3;
                            MEM_LOAD_SEXT16: mv_fmt_c = 3'd4;
                            MEM_POP:         mv_fmt_c = (mv_sz_c == 2'd1) ? 3'd3 : 3'd0;
                            default:         mv_fmt_c = 3'd0;
                        endcase
                    end
                    case (mv_fmt_c)
                        3'd1:    mem_val_r <= {24'd0, mv_raw_c[7:0]};
                        3'd2:    mem_val_r <= {{24{mv_raw_c[7]}}, mv_raw_c[7:0]};
                        3'd3:    mem_val_r <= {16'd0, mv_raw_c[15:0]};
                        3'd4:    mem_val_r <= {{16{mv_raw_c[15]}}, mv_raw_c[15:0]};
                        3'd5:    mem_val_r <= {16'd0, {8{mv_raw_c[7]}}, mv_raw_c[7:0]};
                        default: mem_val_r <= mv_raw_c;
                    endcase
                end

                // Squash only ~10 control FFs when speculative OP_JCC_REL or RSB-miss OP_RET_NEAR chaining mispredicts
                if (e_can_chain_m &&
                    (((ex_uop.op == OP_JCC_REL) && (ex_mar_cc_true != ex_pred_taken)) ||
                     ((ex_state == EX_EXEC_CORE) && (ex_uop.op == OP_RET_NEAR) &&
                      ex_pred_taken && !ret_pred_eq_w))) begin
                    ex_state       <= EX_IDLE;
                    i_issue        <= 1'b0;
                    EIP            <= ret_final_eip;
                    inhibit_irq    <= 1'b0;
                    inhibit_tf     <= 1'b0;
                    rep_active     <= 1'b0;
                    use_ms_cand_r  <= 1'b0;
                    e_from_m_r     <= 1'b0;
                    e_leg_probed_r <= 1'b0;
                    m_valid_r      <= 1'b0;
                    m_first_cyc_r  <= 1'b0;
                end
            end
        end
    end

    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (reset_n && (ex_state != EX_PM_WAIT) && (ex_state != EX_INTA_WAIT) && (ex_state != EX_MSROM_ADDR)) begin
            logic ref_umc;
            ref_umc = (ex_state == EX_MSROM_LAT) ||
                      ((ex_state != EX_IDLE) && (ex_state != EX_MSROM_ADDR) && !ex_uop.uop_end);
            if (use_ms_cand_r !== ref_umc) begin
                $fatal(1, "z486: use_ms_cand_r=%0d != ref=%0d in state=%0d uop_end=%0d",
                       use_ms_cand_r, ref_umc, ex_state, ex_uop.uop_end);
            end
        end
        if (reset_n && (ex_state != EX_IDLE) && (ex_state != EX_MSROM_ADDR) && (ex_state != EX_MSROM_LAT)) begin
            if ((ex_uop.mem_op == MEM_PUSH) && (ex_uop.sz_mode != SZ_OPSZ)) begin
                $fatal(1, "z486: MEM_PUSH with non-OPSZ sz_mode=%0d", ex_uop.sz_mode);
            end
            if (((ex_uop.mem_op != MEM_NONE && ex_uop.mem_op != MEM_IO_RD && ex_uop.mem_op != MEM_IO_WR &&
                  (ex_uop.addr_mode == ADDR_EA || ex_uop.addr_mode == ADDR_ESI || ex_uop.addr_mode == ADDR_EBX_AL)) ||
                 (ex_uop.op == OP_X87_DISPATCH && ex_mar.mod != 2'd3) ||
                 ex_uop.op == OP_LEA || ex_uop.op == OP_EA_CALC || ex_uop.op == OP_BT_EA) &&
                (ex_uop.seg_sel != SEG_DEFAULT)) begin
                $fatal(1, "z486: EA/ESI/EBX_AL with non-default seg_sel=%0d", ex_uop.seg_sel);
            end
        end
        if (reset_n && (ex_state != EX_IDLE) && (ex_state != EX_MSROM_ADDR) && (ex_state != EX_MSROM_LAT) &&
            (ex_state != EX_PM_WAIT) && (ex_state != EX_INTA_WAIT)) begin
            logic [31:0] ref_sa, ref_sb;
            logic [2:0]  ref_sidx, ref_sb_idx_u;
            logic        ref_sb_gpr, ref_sb_hi8_u;
            ref_sidx = (ex_uop.src_a == REG_MAR_SREG) ? ex_mar.sreg_idx : 3'(ex_uop.src_a - REG_ES);
            decode_reg_dst_fn(eff_src_b_code_fn(ex_uop), (ex_sz_r == 2'd0), ex_mar, ref_sb_gpr, ref_sb_idx_u, ref_sb_hi8_u);
            ref_sa = read_src_a_fn(ex_sa_gpr_r, ex_sa_idx_r, ex_sa_hi8_r, ex_sa_sz_r,
                                   ex_uop.src_a, mem_val_r, ex_uop.imm15,
                                   ex_mar, gm, segs[ref_sidx].sel, t, tmpa, tmp_sel,
                                   macro_eip, cur_next_eip_raw, cur_cs32_now, CR0);
            ref_sb = read_src_b_fn(ref_sb_gpr, ex_sb_idx_r, ex_sb_hi8_r, ex_sz_r,
                                   eff_src_b_code_fn(ex_uop), mem_val_r, ex_uop.imm15,
                                   ex_mar, gm, t, cur_next_eip_raw, cur_cs32_now, EFLAGS[EFL_BIT_DF]);
            if (ex_next_eip_raw_r !== (macro_eip + {28'd0, ex_mar.insn_len})) begin
                $fatal(1, "z486: ex_next_eip_raw_r=%h != macro_eip+len=%h state=%0d",
                       ex_next_eip_raw_r, macro_eip + {28'd0, ex_mar.insn_len}, ex_state);
            end
            if (ex_cs_meip_blk_r !== (segs[ZSEG_CS].base[31:5] + macro_eip[31:5])) begin
                $fatal(1, "z486: ex_cs_meip_blk_r=%h != cs+meip=%h state=%0d",
                       ex_cs_meip_blk_r, segs[ZSEG_CS].base[31:5] + macro_eip[31:5], ex_state);
            end
            if ((ex_state == EX_EXEC_CORE) && (ex_uop.op == OP_RET_NEAR) && !cur_is_latch_wb &&
                !((cs_limit == 32'hFFFF_FFFF) || (!ex_mar.osz32 && (cs_limit >= 32'h0000_FFFF)))) begin
                $fatal(1, "z486: fast RET_NEAR with insufficient cs_limit=%h osz32=%0b", cs_limit, ex_mar.osz32);
            end
            if (((ex_state == EX_PRI_WR) || (ex_state == EX_SEC_WR) || (ex_state == EX_SEC_WAIT)) &&
                pri_br_res_r && pri_br_taken_r && !pri_fault_r && !pri_force_flush_r &&
                (pri_br_tgt_eq_r !== (pri_br_tgt_r == ex_pred_tgt))) begin
                $fatal(1, "z486: pri_br_tgt_eq_r=%0d != (pri_br_tgt_r==ex_pred_tgt) state=%0d", pri_br_tgt_eq_r, ex_state);
            end
            if (!use_raw_gpr) begin
                logic signed [5:0] ref_sp_d;
                if (ex_uop.sec_op == SEC_PUSH || ex_uop.mem_op == MEM_PUSH) ref_sp_d = -$signed({2'b00, cur_bytes});
                else if (ex_uop.mem_op == MEM_POP)                          ref_sp_d = $signed({2'b00, cur_bytes});
                else                                                        ref_sp_d = 6'sd0;
                if (ex_sp_delta_r !== ref_sp_d) begin
                    $fatal(1, "z486: ex_sp_delta_r=%0d != ref=%0d state=%0d", ex_sp_delta_r, ref_sp_d, ex_state);
                end
            end
            if ((cur_src_a !== ref_sa) || (cur_src_b !== ref_sb)) begin
                $fatal(1, "z486: src mismatch sa=%h (ref %h) sb=%h (ref %h) op=%0d sa_code=%0d sb_code=%0d",
                       cur_src_a, ref_sa, cur_src_b, ref_sb, ex_uop.op, ex_uop.src_a, eff_src_b_code_fn(ex_uop));
            end
            if (((ex_state == EX_RUN && !x87_need_pre && !cur_is_load_mem && !cur_is_rmw &&
                  !cur_is_probe_w && !cur_is_io_mem && !cur_is_fast_shift && !x87_fast_reg_fire && !x87_fast_fnstsw_fire) ||
                 (ex_state == EX_EXEC_CORE && !x87_fast_m32_fire && !cur_is_pure_load)) &&
                !cur_is_multi_ex && !cur_is_latch_wb) begin
                if (fast_gp_fault_c !== core_do_fault_c) begin
                    $fatal(1, "z486: fast_gp_fault_c=%0d != core_do_fault_c=%0d op=%0d imm=%0h",
                           fast_gp_fault_c, core_do_fault_c, ex_uop.op, ex_uop.imm15);
                end
                if (!fast_gp_fault_c &&
                    ((fast_br_res_c !== core_br_res_c) || (fast_br_tk_c !== core_br_tk_c) ||
                     (fast_br_ind_c !== core_br_ind_c) || (fast_br_tk_c && (fast_br_tgt_c !== core_br_tgt_c)) ||
                     (fast_force_fl_c !== core_force_fl_c) || (core_hlt_next_c !== halted))) begin
                    $fatal(1, "z486: fast_br/fl mismatch op=%0d imm=%0h", ex_uop.op, ex_uop.imm15);
                end
            end
        end
        if (reset_n && iq_valid && !iq_is_msrom && !iq_any_fault) begin
            if ((iq_uop.mem_op != MEM_NONE && iq_uop.mem_op != MEM_IO_RD && iq_uop.mem_op != MEM_IO_WR) &&
                (iq_fast_amode !== iq_uop.addr_mode)) begin
                $fatal(1, "z486: iq_fast_amode=%0d != iq_uop.addr_mode=%0d 0f=%0d opc=%02h mod=%0d reg=%0d grp=%0d",
                       iq_fast_amode, iq_uop.addr_mode, iq_mar.pfx_0f, iq_mar.opcode,
                       iq_mar.mod, iq_mar.reg_f, iq_mar.grp_valid);
            end
            if ((iq_uop.mem_op != MEM_NONE && iq_uop.mem_op != MEM_IO_RD && iq_uop.mem_op != MEM_IO_WR) &&
                (iq_fast_seg_sel !== iq_uop.seg_sel)) begin
                $fatal(1, "z486: iq_fast_seg_sel=%0d != iq_uop.seg_sel=%0d 0f=%0d opc=%02h",
                       iq_fast_seg_sel, iq_uop.seg_sel, iq_mar.pfx_0f, iq_mar.opcode);
            end
            if (iq_fast_is_push !== (iq_uop.mem_op == MEM_PUSH)) begin
                $fatal(1, "z486: iq_fast_is_push=%0d != MEM_PUSH 0f=%0d opc=%02h",
                       iq_fast_is_push, iq_mar.pfx_0f, iq_mar.opcode);
            end
            if (iq_fast_is_leave !== (iq_uop.op == OP_LEAVE)) begin
                $fatal(1, "z486: iq_fast_is_leave=%0d != OP_LEAVE 0f=%0d opc=%02h",
                       iq_fast_is_leave, iq_mar.pfx_0f, iq_mar.opcode);
            end
        end
        if (reset_n && vipt_owner_is_m && e_needs_vipt_probe) begin
            $fatal(1, "z486: vipt_owner_is_m conflict with E in state=%0d e_from_m_r=%0d", ex_state, e_from_m_r);
        end
        if (reset_n && !vipt_owner_is_m && !rep_pipe_vipt_en && e_needs_vipt_probe) begin
            if (ex_vipt_seg_r != ((ex_state == EX_SEC_WR) ? sec_seg : cur_eff_seg)) begin
                $fatal(1, "z486: ex_vipt_seg_r=%0d != expected=%0d in state=%0d",
                       ex_vipt_seg_r, (ex_state == EX_SEC_WR) ? sec_seg : cur_eff_seg, ex_state);
            end
            if ((ex_vipt_ssel_hi_r  !== segs[ex_vipt_seg_r].sel[15:2]) ||
                (ex_vipt_sflags_r   !== segs[ex_vipt_seg_r].flags)     ||
                (ex_vipt_slim_raw_r !== segs[ex_vipt_seg_r].limit_raw)) begin
                $fatal(1, "z486: ex_vipt_s* mismatch for seg=%0d in state=%0d", ex_vipt_seg_r, ex_state);
            end
        end
        if (reset_n && vipt_active_w && (ex_vipt_bytes == 4'd0)) begin
            $fatal(1, "z486: ex_vipt_bytes==0 while vipt_active_w in state=%0d!", ex_state);
        end
        if (reset_n && m_first_cyc_r && !m_valid_r) begin
            $fatal(1, "z486: m_first_cyc_r=1 while m_valid_r=0 in state=%0d!", ex_state);
        end
        if (reset_n && rep_pipe_r &&
            !((ex_state == EX_SEC_WR) && e_vipt_ok && rep_active && rep_ds_valid_r && !dr7_any_en_r &&
              !rep_ds_next_lin_lo_r[12] && !rep_ds_next_off_lo_r[12] && (rep_ds_next_off_lo_r[11:3] != 9'h1FF) &&
              (ex_uop.sec_op == SEC_ST_EDI) && !EFLAGS[EFL_BIT_DF])) begin
            $fatal(1, "z486: rep_pipe_r=1 invariant violated in state=%0d e_vipt_ok=%0b rep=%0b sec=%0d lin_lo=%04x off_lo=%04x",
                   ex_state, e_vipt_ok, rep_active, ex_uop.sec_op, rep_ds_next_lin_lo_r, rep_ds_next_off_lo_r);
        end
        if (reset_n && e_m_exact_fwd && m_raw_seg_fault) begin
            $fatal(1, "z486: e_m_exact_fwd fired with m_raw_seg_fault!");
        end
    end
    // synthesis translate_on


    // =========================================================================
    // Hardware Debugger Tap (`hw_dbg_*`)
    // =========================================================================
    generate
        if (ENABLE_HW_DEBUG) begin : gen_hw_dbg
            logic [31:0] hw_dbg_mux;
            always_comb begin
                case (hw_dbg_sel)
                    5'h00: hw_dbg_mux = EAX;
                    5'h01: hw_dbg_mux = ECX;
                    5'h02: hw_dbg_mux = EDX;
                    5'h03: hw_dbg_mux = EBX;
                    5'h04: hw_dbg_mux = ESP;
                    5'h05: hw_dbg_mux = EBP;
                    5'h06: hw_dbg_mux = ESI;
                    5'h07: hw_dbg_mux = EDI;
                    5'h08: hw_dbg_mux = EIP;
                    5'h09: hw_dbg_mux = eflags_arch;
                    5'h0A: hw_dbg_mux = {CS, ES};
                    5'h0B: hw_dbg_mux = {DS, SS};
                    5'h0C: hw_dbg_mux = {GS, FS};
                    5'h0D: hw_dbg_mux = segs[ZSEG_CS].base;
                    5'h0E: hw_dbg_mux = CR0;
                    5'h0F: hw_dbg_mux = CR2;
                    5'h10: hw_dbg_mux = CR3;
                    5'h11: hw_dbg_mux = DR6;
                    5'h12: hw_dbg_mux = DR7;
                    5'h13: hw_dbg_mux = {irq_notify_vec, exc_notify_vec,
                                         x87_ferr, x87_busy, nmi_latched, intr,
                                         triple_fault_r, pm_busy, ex_in_msrom, dpi_uop_faulted,
                                         halted, vm, segs[ZSEG_CS].flags[7], segs[ZSEG_SS].flags[7],
                                         CR0[31], pe, cpl};
                    5'h14: hw_dbg_mux = {ex_mar.opcode, d2_mar.opcode, 5'd0, cur_uip};
                    5'h15: hw_dbg_mux = {12'd0, ex_state, ibuf_count,
                                         d2_valid, d2_ready, throttle_hold, rep_active,
                                         i_issue, i_first, eu2_busy, x87_busy, pm_busy, 1'b0};
                    5'h16: hw_dbg_mux = {16'd0, dcache_wr_ready, dcache_vipt_probe_ready, fast_store_valid,
                                         e_vipt_ok, mmu_auth_req, mmu_auth_done, mmu_auth_fault,
                                         dcache_req_valid, dcache_req_accepted, dcache_req_complete,
                                         dcache_read_complete, io, write, ready, valid, inta};
                    5'h17: hw_dbg_mux = {16'd0, icache_req_complete, icache_req_accepted, icache_req_valid,
                                         pf_ic_req, pf_ic_done, pf_ic_pfault, walk_biu_pending,
                                         dcache_stores_drained, smc_pending_r, ex_flush_v_r,
                                         ex_br_v_r, ex_br_tk_r, cache_off_req, fast_off_req, 2'd0};
                    5'h18: hw_dbg_mux = dbg_x87_state;
                    default: hw_dbg_mux = 32'd0;
                endcase
            end
            assign hw_dbg_data         = hw_dbg_mux;
            assign hw_dbg_issue_valid  = i_issue;
            assign hw_dbg_issue_eip    = macro_eip;
            assign hw_dbg_issue_cs     = CS;
            assign hw_dbg_uip          = {1'b0, cur_uip};
            assign hw_dbg_event_valid  = irq_notify_valid;
            assign hw_dbg_event_vector = irq_notify_vec;
            assign hw_dbg_exc_valid    = exc_notify_valid;
            assign hw_dbg_exc_vector   = exc_notify_vec;
            assign hw_dbg_halted       = halted;
            assign hw_dbg_fetch_valid  = pf_ic_done;
            assign hw_dbg_fetch_eip    = d1_eip_w;
        end else begin : gen_no_hw_dbg
            assign hw_dbg_data         = 32'd0;
            assign hw_dbg_issue_valid  = 1'b0;
            assign hw_dbg_issue_eip    = 32'd0;
            assign hw_dbg_issue_cs     = 16'd0;
            assign hw_dbg_uip          = 12'd0;
            assign hw_dbg_event_valid  = 1'b0;
            assign hw_dbg_event_vector = 8'd0;
            assign hw_dbg_exc_valid    = 1'b0;
            assign hw_dbg_exc_vector   = 8'd0;
            assign hw_dbg_halted       = 1'b0;
            assign hw_dbg_fetch_valid  = 1'b0;
            assign hw_dbg_fetch_eip    = 32'd0;
        end
    endgenerate

    // synthesis translate_off
    // Co-simulation taps for full-system simulation (sampled on !clk_sys before rising edge)
    wire        cosim_zf_now        = (ex_sz_r == 2'd0) ? (fres_next_c[7:0]  == 8'd0)  :
                                      (ex_sz_r == 2'd1) ? (fres_next_c[15:0] == 16'd0) :
                                                          (fres_next_c       == 32'd0);
    wire        cosim_sf_now        = (ex_sz_r == 2'd0) ? fres_next_c[7]  :
                                      (ex_sz_r == 2'd1) ? fres_next_c[15] : fres_next_c[31];
    wire        cosim_pf_now        = ~(^fres_next_c[7:0]);
    wire [31:0] cosim_ret_efl_now   = ret_upd_szp
                                    ? ((ret_efl_final & ~32'h0000_00C4) |
                                       (cosim_zf_now ? 32'h40 : 32'd0) |
                                       (cosim_sf_now ? 32'h80 : 32'd0) |
                                       (cosim_pf_now ? 32'h04 : 32'd0))
                                    : ret_efl_final;
    logic [31:0] cosim_ecx_ret_c;
    always_comb begin
        cosim_ecx_ret_c = ptr_mod[1] ? ecx_dec_asz_w : gm[1];
        if (pwh1_next_c[3]) cosim_ecx_ret_c[7:0]   = lw1_next_c[7:0];
        if (pwh1_next_c[4]) cosim_ecx_ret_c[15:8]  = lw1_next_c[15:8];
        if (pwh1_next_c[5]) cosim_ecx_ret_c[31:16] = lw1_next_c[31:16];
        if (pwh0_next_c[3]) cosim_ecx_ret_c[7:0]   = lw0_next_c[7:0];
        if (pwh0_next_c[4]) cosim_ecx_ret_c[15:8]  = lw0_next_c[15:8];
        if (pwh0_next_c[5]) cosim_ecx_ret_c[31:16] = lw0_next_c[31:16];
    end
    wire        cosim_can_chain_now = ret_fire && ex_uop.uop_end && !ret_need_fl &&
                                      !((ret_take_tf || ret_take_db) && !single_step);
    wire        cosim_m_issue_now   = m_to_e_fire && ((ex_state == EX_IDLE) || cosim_can_chain_now);
    wire        cosim_ag_issue_now  = !m_to_e_fire && ag_to_e_fire && (iq_fetch_fkind == 2'd0) && !iq_bp_fault &&
                                      ((ex_state == EX_IDLE) || cosim_can_chain_now);
    wire        cosim_issue_now     = cosim_m_issue_now || cosim_ag_issue_now;
    wire [31:0] cosim_issue_eip_now = cosim_m_issue_now ? m_r.macro_eip : iq_macro_eip;
    wire [15:0] cosim_issue_cs_now  = CS;
    wire [31:0] cosim_eflags_now    = (ex_state == EX_IDLE) ? eflags_arch : cosim_ret_efl_now;
    wire [31:0] cosim_ecx_now       = pm_gpr_mod[1] ? pm_gpr_val_c[1] : (ret_fire ? cosim_ecx_ret_c : gm[1]);
    wire        cosim_rpti_now      = ((ex_state == EX_RUN) && x87_need_pre && x87_pre_irq_abort) ||
                                      ((ex_state == EX_X87_WAIT) && x87_done && x87_irq_abort);
    // synthesis translate_on

endmodule
