`include "z486_platform.svh"
`include "z486_types.svh"

module z486
#(
    parameter PROTECT_UMA_ROM = 0,
    parameter ENABLE_SHARED_MAILBOX = 0,
    parameter DCACHE_SET_BITS = 7,
    parameter DCACHE_LINE_WRAP = 0,
    parameter ICACHE_SET_BITS = 7,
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

    // Public named aliases for testbenches / cosim / hw_dbg
    wire [31:0] EAX = gpr[0];
    wire [31:0] ECX = gpr[1];
    wire [31:0] EDX = gpr[2];
    wire [31:0] EBX = gpr[3];
    wire [31:0] ESP = gpr[4];
    wire [31:0] EBP = gpr[5];
    wire [31:0] ESI = gpr[6];
    wire [31:0] EDI = gpr[7];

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
    wire [31:0] eflags_fwd = EFLAGS;

    // Microarchitectural scratch & explicit rollback shadow registers
    reg [31:0] t [0:5];
    reg [31:0] tmpa;
    reg [15:0] tmp_sel;
    reg [31:0] desc_lo, desc_hi, desc_lin_addr;
    reg [15:0] fault_err_r;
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
    z486_mar_t    ex_mar;
    z486_ea_ctl_t ex_ea_ctl;
    z486_uop_t    ex_uop;
    reg [6:0]   ex_bits_base_r;
    reg [1:0]   ex_sz_r, ex_wb_sz_r;
    reg [1:0]   ex_sa_sz_r;
    reg         ex_sa_gpr_r, ex_sa_hi8_r;
    (* maxfan = 16 *) reg [2:0] ex_sa_idx_r;
    reg [2:0]   ex_sa_sidx_r, ex_sa_sel_r, ex_sa_sub_r;
    reg         ex_sb_gpr_r, ex_sb_hi8_r;
    reg [2:0]   ex_sb_idx_r, ex_sb_sub_r;
    reg [1:0]   ex_sb_sel_r;
    reg [3:0]   ex_bytes_r;
    reg [3:0]   ex_vipt_bytes_r;
    reg         ex_is_x87_prep_st_r;
    reg [7:0]   ex_wb_non_ptr_mask_r;
    reg         ex_is_latch_wb_r;
    reg         ex_is_fast_shift_r, ex_is_eu2_op_r, ex_is_pm_op_r, ex_is_multi_ex_r;
    reg         ex_has_sec_wr_r, ex_is_br_op_r, ex_seg_or_sys_op_r;
    reg         ex_fsh_use_cl_r, ex_fsh_right_r, ex_fsh_rot_r, ex_fsh_shxd_r, ex_fsh_sar_r;
    reg [4:0]   ex_fsh_imm_cnt_r;
    reg [1:0]   ex_fsh_hi_sel_r, ex_fsh_lo_sel_r;
    reg [7:0]   ex_fsh_gmask_r, ex_pri_wb_gmask_r;
    reg [5:0]   ex_eff_op_r;
    reg         ex_alu_is_sub_r, ex_alu_use_cf_r, ex_is_cmpxchg_r;
    reg         ex_in_msrom;
    reg         ex_first_uop;
    reg [10:0]  cur_uip, call_uip;
    reg         ex_pred_taken;
    reg [1:0]   ex_pred_ctr;
    reg [31:0]  ex_pred_tgt;
    reg         ex_vipt_launched;
    reg         ex_vipt_match_r;
    (* maxfan = 32 *) reg use_ms_cand_r;
    reg [31:0]  ex_mem_off_r;
    reg [31:0]  ex_mem_lin_r;
    reg [2:0]   ex_eff_seg_r;
    (* maxfan = 16 *) reg [2:0] ex_vipt_seg_r;
    reg [13:0]  ex_vipt_ssel_hi_r;
    reg [15:0]  ex_vipt_sflags_r;
    reg [19:0]  ex_vipt_slim_raw_r;
    reg [32:0]  ex_vipt_end_off_r;
    reg         ex_is_load_mem_r;
    reg         ex_is_pure_load_r;
    reg [7:0]   ex_pure_load_gmask_r;
    reg         ex_dst_hi8_r;
    reg [2:0]   ex_load_fmt_r;
    reg         ex_seg_lin_r;
    reg         ex_adv_esi_r, ex_adv_edi_r;
    reg [31:0]  mem_val_r;
    reg [31:0]  pri_res_r, pri_store_r;
    reg         pri_sup_wb_r;
    reg         pri_br_res_r, pri_br_taken_r;
    reg [31:0]  pri_br_tgt_r;
    reg         pri_fault_r, pri_fherr_r;
    reg [7:0]   pri_fvec_r;
    reg         bp_chk_done_r;
    reg [31:0]  bp_chk_lin_r;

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
        .active_cycle  (ex_state != EX_IDLE && !halted),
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

    logic         ex_br_valid;
    logic [31:0]  ex_br_eip;
    logic         ex_br_taken;
    logic         ex_br_is_ind;
    logic [31:0]  ex_br_tgt;
    logic [1:0]   ex_br_old_ctr;

    logic         smc_wr_valid;
    logic [31:0]  smc_wr_lin;
    logic [3:0]   smc_wr_bytes;
    wire          smc_hit;
    wire          smc_chain_guard;
    logic         ex_store_page_valid_w;
    reg           smc_pending_r;

    wire  [5:0]   ibuf_count;
    wire  [31:0]  d1_eip_w;
    wire  [7:0]   ibuf_bytes [0:11];
    wire          ibuf_b0_is_pfx, ibuf_b1_is_pfx;
    wire          ibuf_fault_valid;
    wire  [1:0]   ibuf_fault_kind;
    wire  [31:0]  ibuf_pf_lin;
    wire  [2:0]   ibuf_pf_code;
    wire          btb_hit_w, btb_take_w, btb_ind_v_w, rsb_v_w;
    wire  [1:0]   btb_ctr_w;
    wire  [31:0]  btb_ind_tgt_w, rsb_tgt_w;

    wire          d1_consume_valid;
    wire  [3:0]   d1_consume_len;
    wire          d1_redirect_valid;
    wire  [31:0]  d1_redirect_eip;
    wire  [3:0]   d1_redirect_lane4;
    wire          d1_rsb_push, d1_rsb_pop;
    wire  [31:0]  d1_rsb_push_eip;

    wire          disp_rom_ce;
    wire  [9:0]   disp_op_addr;
    wire  [8:0]   disp_grp_addr;
    wire  [79:0]  disp_op_uop, disp_grp_uop;
    wire  [5:0]   disp_op_attr, disp_grp_attr;
    wire  [2:0]   disp_op_rep;

    logic         uc_ce_a, uc_ce_b;
    logic [8:0]   uc_addr_a, uc_addr_b;
    wire  [79:0]  uc_q_a, uc_q_b;

    wire          d2_valid;
    z486_mar_t   d2_mar;
    z486_ea_ctl_t d2_ea_ctl_in;
    wire  [31:0]  d2_macro_eip;
    wire  [1:0]   d2_fetch_fkind;
    wire  [31:0]  d2_fetch_pflin;
    wire  [2:0]   d2_fetch_pfcode;
    wire          d2_pred_taken;
    wire  [1:0]   d2_pred_ctr;
    wire  [31:0]  d2_pred_tgt;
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
        .ic_inv_all          (tlb_flush_all || tlb_invlpg_valid),
        .pf_hold             (halted || pm_busy || ex_need_cs_flush_r),
        .ex_flush_valid      (ex_flush_valid),
        .ex_flush_eip        (ex_flush_eip),
        .ex_flush_wait_drain (ex_flush_wait_drain),
        .stores_drained      (dcache_stores_drained),
        .ex_br_valid         (ex_br_valid),
        .ex_br_eip           (ex_br_eip),
        .ex_br_taken         (ex_br_taken),
        .ex_br_is_ind        (ex_br_is_ind),
        .ex_br_tgt           (ex_br_tgt),
        .ex_br_old_ctr       (ex_br_old_ctr),
        .d1_consume_valid    (d1_consume_valid),
        .d1_consume_len      (d1_consume_len),
        .d1_redirect_valid   (d1_redirect_valid),
        .d1_redirect_eip     (d1_redirect_eip),
        .d1_redirect_lane4   (d1_redirect_lane4),
        .d1_rsb_push         (d1_rsb_push),
        .d1_rsb_push_eip     (d1_rsb_push_eip),
        .d1_rsb_pop          (d1_rsb_pop),
        .smc_wr_valid        (smc_wr_valid),
        .smc_wr_lin          (smc_wr_lin),
        .smc_wr_bytes        (smc_wr_bytes),
        .smc_hit_out         (smc_hit),
        .ex_store_blk_valid  (ex_store_page_valid_w),
        .ex_store_blk_in     (ex_mem_lin_r[31:6]),
        .smc_chain_guard_out (smc_chain_guard),
        .ibuf_count          (ibuf_count),
        .d1_eip_out          (d1_eip_w),
        .ibuf_bytes          (ibuf_bytes),
        .ibuf_b0_is_pfx      (ibuf_b0_is_pfx),
        .ibuf_b1_is_pfx      (ibuf_b1_is_pfx),
        .ibuf_fault_valid    (ibuf_fault_valid),
        .ibuf_fault_kind     (ibuf_fault_kind),
        .ibuf_pf_lin         (ibuf_pf_lin),
        .ibuf_pf_code        (ibuf_pf_code),
        .btb_hit_out         (btb_hit_w),
        .btb_take_out        (btb_take_w),
        .btb_ctr_out         (btb_ctr_w),
        .btb_ind_valid_out   (btb_ind_v_w),
        .btb_ind_tgt_out     (btb_ind_tgt_w),
        .rsb_valid_out       (rsb_v_w),
        .rsb_tgt_out         (rsb_tgt_w),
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
        .cs_limit          (cs_limit),
        .flush             (ex_flush_valid),
        .d2_ready          (d2_ready),
        .halt_fetch        (halted),
        .ibuf_count        (ibuf_count),
        .d1_eip_in         (d1_eip_w),
        .ibuf_bytes        (ibuf_bytes),
        .ibuf_b0_is_pfx    (ibuf_b0_is_pfx),
        .ibuf_b1_is_pfx    (ibuf_b1_is_pfx),
        .ibuf_fault_valid  (ibuf_fault_valid),
        .ibuf_fault_kind   (ibuf_fault_kind),
        .ibuf_pf_lin       (ibuf_pf_lin),
        .ibuf_pf_code      (ibuf_pf_code),
        .btb_hit_in        (btb_hit_w),
        .btb_take_in       (btb_take_w),
        .btb_ctr_in        (btb_ctr_w),
        .btb_ind_valid_in  (btb_ind_v_w),
        .btb_ind_tgt_in    (btb_ind_tgt_w),
        .rsb_valid_in      (rsb_v_w),
        .rsb_tgt_in        (rsb_tgt_w),
        .d1_consume_valid  (d1_consume_valid),
        .d1_consume_len    (d1_consume_len),
        .d1_redirect_valid (d1_redirect_valid),
        .d1_redirect_eip   (d1_redirect_eip),
        .d1_redirect_lane4 (d1_redirect_lane4),
        .d1_rsb_push       (d1_rsb_push),
        .d1_rsb_push_eip   (d1_rsb_push_eip),
        .d1_rsb_pop        (d1_rsb_pop),
        .disp_rom_ce       (disp_rom_ce),
        .disp_op_addr      (disp_op_addr),
        .disp_grp_addr     (disp_grp_addr),
        .d2_valid          (d2_valid),
        .d2_mar            (d2_mar),
        .d2_ea_ctl         (d2_ea_ctl_in),
        .d2_macro_eip      (d2_macro_eip),
        .d2_fetch_fkind    (d2_fetch_fkind),
        .d2_fetch_pflin    (d2_fetch_pflin),
        .d2_fetch_pfcode   (d2_fetch_pfcode),
        .d2_pred_taken     (d2_pred_taken),
        .d2_pred_ctr       (d2_pred_ctr),
        .d2_pred_tgt       (d2_pred_tgt)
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
        .uc_q_a        (uc_q_a),
        .uc_ce_b       (uc_ce_b),
        .uc_addr_b     (uc_addr_b),
        .uc_q_b        (uc_q_b)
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

    logic              ex_vipt_load_req, ex_vipt_store_req, ex_vipt_is_rmw, ex_vipt_rd_miss_ok, ex_vipt_is_wr, ex_vipt_sup, ex_vipt_seg_lin;
    logic [2:0]        ex_vipt_seg;
    logic [31:0]       ex_vipt_off, ex_vipt_lin_w, ex_vipt_wdata;
    logic [3:0]        ex_vipt_bytes;
    wire               ex_vipt_hit, vipt_probe_match_w, vipt_probe_w_ok_w, ex_vipt_seg_fault, ex_vipt_seg_herr;
    wire  [31:0]       ex_vipt_rdata;
    wire  [7:0]        ex_vipt_seg_vec;
    wire  [15:0]       ex_vipt_seg_err;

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
        .d2_vipt_lin                       (d2_vipt_lin),
        .d2_vipt_ready                     (d2_vipt_ready),
        .ex_vipt_active                    ((ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE) ||
                                            (ex_state == EX_PRI_WR) || (ex_state == EX_SEC_WR)),
        .ex_vipt_load_req                  (ex_vipt_load_req),
        .ex_vipt_store_req                 (ex_vipt_store_req),
        .ex_vipt_is_rmw                    (ex_vipt_is_rmw),
        .ex_vipt_rd_miss_ok                (ex_vipt_rd_miss_ok),
        .ex_vipt_match_in                  (ex_vipt_match_r),
        .ex_vipt_is_write                  (ex_vipt_is_wr),
        .ex_vipt_supervisor                (ex_vipt_sup),
        .ex_vipt_seg_linear                (ex_vipt_seg_lin),
        .ex_vipt_seg                       (ex_vipt_seg),
        .ex_vipt_ssel_hi_in                (ex_vipt_ssel_hi_r),
        .ex_vipt_sflags_in                 (ex_vipt_sflags_r),
        .ex_vipt_slim_raw_in               (ex_vipt_slim_raw_r),
        .ex_vipt_end_off_in                (ex_vipt_end_off_r),
        .ex_vipt_off                       (ex_vipt_off),
        .ex_vipt_lin_in                    (ex_vipt_lin_w),
        .ex_load_lin_in                    (ex_mem_lin_r),
        .ex_vipt_bytes                     (ex_vipt_bytes),
        .ex_vipt_wdata                     (ex_vipt_wdata),
        .ex_vipt_hit                       (ex_vipt_hit),
        .vipt_probe_match_out              (vipt_probe_match_w),
        .vipt_probe_w_ok_out               (vipt_probe_w_ok_w),
        .ex_vipt_rdata                     (ex_vipt_rdata),
        .ex_vipt_seg_fault                 (ex_vipt_seg_fault),
        .ex_vipt_seg_vec                   (ex_vipt_seg_vec),
        .ex_vipt_seg_has_err               (ex_vipt_seg_herr),
        .ex_vipt_seg_err                   (ex_vipt_seg_err),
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
        .fast_store_accepted               (fast_store_accepted),
        .dcache_wr_ready                   (dcache_wr_ready),
        .dcache_vipt_probe_valid           (dcache_vipt_probe_valid),
        .dcache_vipt_probe_offset          (dcache_vipt_probe_offset),
        .dcache_vipt_probe_ready           (dcache_vipt_probe_ready),
        .dcache_vipt_probe_accepted        (dcache_vipt_probe_accepted),
        .dcache_vipt_resolve_valid         (dcache_vipt_resolve_valid),
        .dcache_vipt_resolve_phys_addr_raw (dcache_vipt_resolve_phys_addr_raw),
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
        .eflags_in (EFLAGS),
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
                            ? {ex_mar.opcode[2:0], ex_mar.modrm} : 11'd0),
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
        .cr0_in           (CR0),
        .cr3_in           (CR3),
        .dr6_in           (DR6),
        .dr7_in           (DR7),
        .eflags_in        (EFLAGS),
        .eip_in           (EIP),
        .macro_eip_in     (macro_eip),
        .insn_len_in      (ex_mar.insn_len),
        .osz32_in         (ex_mar.osz32),
        .mar_sreg_in      (ex_mar.sreg_idx),
        .gpr_in           (gpr),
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
    function automatic logic [6:0] resolve_bits_fn(
        input z486_mar_t m,
        input logic       ss_db,
        input logic [2:0] sz_mode
    );
        begin
            case (sz_mode)
                SZ_8:    resolve_bits_fn = 7'd8;
                SZ_16:   resolve_bits_fn = 7'd16;
                SZ_32:   resolve_bits_fn = 7'd32;
                SZ_64:   resolve_bits_fn = 7'd64;
                SZ_ASZ:  resolve_bits_fn = m.asz32 ? 7'd32 : 7'd16;
                SZ_SASZ: resolve_bits_fn = ss_db ? 7'd32 : 7'd16;
                SZ_MAR:  resolve_bits_fn = m.opcode[0] ? (m.osz32 ? 7'd32 : 7'd16) : 7'd8;
                default: resolve_bits_fn = m.osz32 ? 7'd32 : 7'd16;
            endcase
        end
    endfunction

    function automatic logic [3:0] bits_to_bytes_fn(input logic [6:0] b);
        begin
            case (b)
                7'd8:    bits_to_bytes_fn = 4'd1;
                7'd16:   bits_to_bytes_fn = 4'd2;
                7'd64:   bits_to_bytes_fn = 4'd8;
                default: bits_to_bytes_fn = 4'd4;
            endcase
        end
    endfunction

    function automatic logic [31:0] width_mask_fn(input logic [6:0] b);
        begin
            case (b)
                7'd8:    width_mask_fn = 32'h0000_00FF;
                7'd16:   width_mask_fn = 32'h0000_FFFF;
                default: width_mask_fn = 32'hFFFF_FFFF;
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
                default:    sidx = m.seg_ovr_valid ? m.seg_ovr : m.default_seg;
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
        input logic [31:0] ecx_v,
        input logic [31:0] t0_v,
        input logic        palt_v,
        input logic        palt2_v,
        input logic        irq_ev_v
    );
        logic [1:0]  iopl;
        logic [31:0] cnt_asz;
        begin
            iopl    = f[13:12];
            cnt_asz = m.asz32 ? ecx_v : {16'd0, ecx_v[15:0]};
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
                UCOND_ECX_Z:     eval_ucond_fn = (cnt_asz == 32'd0);
                UCOND_ECX_NZ:    eval_ucond_fn = (cnt_asz != 32'd0);
                UCOND_T0_Z:      eval_ucond_fn = (t0_v == 32'd0);
                UCOND_T0_NZ:     eval_ucond_fn = (t0_v != 32'd0);
                UCOND_T0_NEG:    eval_ucond_fn = t0_v[31];
                UCOND_T0_BIT0:   eval_ucond_fn = t0_v[0];
                UCOND_PROT_ALT:  eval_ucond_fn = palt_v;
                UCOND_PROT_ALT2: eval_ucond_fn = palt2_v;
                UCOND_REP_F3:    eval_ucond_fn = (m.rep_pfx == 2'd3);
                UCOND_REP_CONT:  eval_ucond_fn = (cnt_asz != 32'd0) && !irq_ev_v;
                UCOND_REP_STOP:  eval_ucond_fn = (cnt_asz == 32'd0) ||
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

    // Single-cycle ALU/Bit/Convert Core (uses pre-registered eff_op / is_sub / use_cf -> -3.5 ns!)
    function automatic void alu_core_fn(
        input  logic [5:0]  eff_op,
        input  logic        is_sub,
        input  logic        use_cf,
        input  logic [1:0]  sz_enc,
        input  logic [31:0] a_in,
        input  logic [31:0] b_in,
        input  logic [2:0]  fctl,
        input  logic [31:0] efl_in,
        output logic [31:0] res_o,
        output logic [31:0] efl_o
    );
        logic [31:0] wm, ua, ub, b_term, r, f;
        logic [32:0] full;
        logic        is_b8, is_b16, cin, cin_term, msb_a, msb_b, msb_r, cf_o, of_o, af_o, upd_szp;
        logic [4:0]  bidx;
        logic [31:0] bmask;
        begin
            is_b8   = (sz_enc == 2'd0);
            is_b16  = (sz_enc == 2'd1);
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
                    if (eff_op == OP_NEG) begin
                        ub = ua;
                        ua = 32'd0;
                    end else if (eff_op == OP_INC || eff_op == OP_DEC) begin
                        ub = 32'd1;
                    end
                    cin      = use_cf ? efl_in[EFL_BIT_CF] : 1'b0;
                    b_term   = is_sub ? ~ub  : ub;
                    cin_term = is_sub ? ~cin : cin;
                    full     = {1'b0, ua} + {1'b0, b_term} + {32'd0, cin_term};
                    r        = full[31:0] & wm;
                    if (fctl != FLG_NONE) begin
                        msb_a   = is_b8 ? ua[7] : (is_b16 ? ua[15] : ua[31]);
                        msb_b   = is_b8 ? ub[7] : (is_b16 ? ub[15] : ub[31]);
                        msb_r   = is_b8 ? full[7] : (is_b16 ? full[15] : full[31]);
                        cf_o    = is_sub ? ~full[32]
                                         : (is_b8 ? full[8] : (is_b16 ? full[16] : full[32]));
                        af_o    = ua[4] ^ ub[4] ^ full[4];
                        of_o    = ((msb_a ^ msb_b) == is_sub) & (msb_a ^ msb_r);
                        upd_szp = 1'b1;
                        f[EFL_BIT_AF] = af_o;
                        f[EFL_BIT_OF] = of_o;
                        if (fctl == FLG_ARITH || eff_op == OP_NEG) f[EFL_BIT_CF] = cf_o;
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
                OP_MOVZX8:    r = {24'd0, a_in[7:0]};
                OP_MOVSX8:    r = {{24{a_in[7]}}, a_in[7:0]} & wm;
                OP_MOVZX16:   r = {16'd0, a_in[15:0]};
                OP_MOVSX16:   r = {{16{a_in[15]}}, a_in[15:0]} & wm;
                OP_CBW_CWDE:  r = is_b16 ? {16'd0, {8{a_in[7]}}, a_in[7:0]}
                                         : {{16{a_in[15]}}, a_in[15:0]};
                OP_CWD_CDQ:   r = is_b16 ? (a_in[15] ? 32'h0000_FFFF : 32'd0)
                                         : (a_in[31] ? 32'hFFFF_FFFF : 32'd0);
                OP_BSWAP:     r = {a_in[7:0], a_in[15:8], a_in[23:16], a_in[31:24]};

                default: r = 32'd0;
            endcase

            if (upd_szp) begin
                f[EFL_BIT_SF] = is_b8 ? r[7] : (is_b16 ? r[15] : r[31]);
                f[EFL_BIT_ZF] = (r == 32'd0);
                f[EFL_BIT_PF] = ~(^r[7:0]);
            end

            res_o = r;
            efl_o = f;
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
        logic [15:0] sum16, prod16;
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
                    (* multstyle = "logic" *) logic [15:0] aad_p16;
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

    (* maxfan = 32 *) reg skid_valid;
    z486_mar_t    skid_mar;
    z486_ea_ctl_t skid_ea_ctl;
    reg  [31:0] skid_macro_eip;
    reg  [1:0]  skid_fetch_fkind;
    reg  [31:0] skid_fetch_pflin;
    reg  [2:0]  skid_fetch_pfcode;
    reg         skid_pred_taken;
    reg  [1:0]  skid_pred_ctr;
    reg  [31:0] skid_pred_tgt;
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
    wire [31:0] iq_macro_eip    = skid_valid ? skid_macro_eip    : d2_macro_eip;
    wire [1:0]  iq_fetch_fkind  = skid_valid ? skid_fetch_fkind  : d2_fetch_fkind;
    wire [31:0] iq_fetch_pflin  = skid_valid ? skid_fetch_pflin  : d2_fetch_pflin;
    wire [2:0]  iq_fetch_pfcode = skid_valid ? skid_fetch_pfcode : d2_fetch_pfcode;
    wire        iq_pred_taken   = skid_valid ? skid_pred_taken   : d2_pred_taken;
    wire [1:0]  iq_pred_ctr     = skid_valid ? skid_pred_ctr     : d2_pred_ctr;
    wire [31:0] iq_pred_tgt     = skid_valid ? skid_pred_tgt     : d2_pred_tgt;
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
    // When DR7[7:0]!=0 & !RF, EX_IDLE spends 1 cycle registering CS.base+iq_macro_eip into bp_chk_lin_r
    // so skid_valid -> Add0 -> DR0..3 comparators NEVER sit on the EX_IDLE -> ex_state critical path!
    wire       dr7_any_en_now = (DR7[7:0] != 8'd0);
    wire       bp_chk_req     = dr7_any_en_now && !EFLAGS[EFL_BIT_RF];
    wire       bp_chk_ok      = !bp_chk_req || bp_chk_done_r;
    wire [3:0] dr7_en_bits    = { |DR7[7:6], |DR7[5:4], |DR7[3:2], |DR7[1:0] };
    wire [3:0] iq_bp_raw      = bp_chk_done_r ? dbg_exec_match_fn(bp_chk_lin_r, DR03, DR7) : 4'd0;
    wire [3:0] iq_bp_hit_m    = iq_bp_raw & dr7_en_bits;
    wire       iq_bp_fault    = bp_chk_done_r && (iq_bp_hit_m != 4'd0);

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
        end else if (iq_fetch_fkind == 2'd1 || iq_mar.len_gt15) begin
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
        input  logic [31:0]   g [0:7],
        input  logic [31:0]   g_raw [0:7],
        input  z486_seg_t    s [0:7],
        input  logic [31:0]   tmpa_v,
        input  logic [31:0]   ss_base_plus_sp,
        input  logic signed [5:0] ex_sp_delta,
        output logic          slin_o,
        output logic [2:0]    sidx_o,
        output logic [31:0]   off_o,
        output logic [31:0]   lin_o,
        output logic          adv_esi_o,
        output logic          adv_edi_o
    );
        logic        s32;
        logic [2:0]  def_sidx;
        logic [15:0] ea_off16_val;
        logic [31:0] def_base, ea_off32, ea_off_raw, ea_base_disp_fast, ea_ix_v, ea_bs_v, ea_idx_bs;
        logic [31:0] ea_lin32_fast, ea_lin16_fast, ea_lin_fast;
        logic [31:0] sp_push_raw, sp_pop_raw, stk_push_off, stk_pop_off, stk_push_lin, stk_pop_lin;
        logic [31:0] leave_off, leave_lin, esi_off, esi_lin, edi_off, edi_lin;
        logic [31:0] bx_v, al_v, bxal_off, bxal_lin, tmpa_lin;
        logic signed [5:0] push_bytes_s, stk_push_delta;
        begin
            // Pre-compute ALL candidate offsets & linear addresses strictly from pure FFs
            // (ZERO u_disp_op_rom / sz_mode / seg_sel dependency before ANY adder -> cuts -3.0ns M10K-to-M10K path!)
            s32               = s[ZSEG_SS].flags[7];
            def_sidx          = m.seg_ovr_valid ? m.seg_ovr : m.default_seg;
            def_base          = s[def_sidx].base;
            resolve_seg_fn(m, u.seg_sel, slin_o, sidx_o);

            // Predecoded flat 10-bit ea_ctl drives GPR read muxes directly with ONE 32-bit `<< sc` shifter!
            ea_ix_v           = ea_ctl.ix_en ? (g_raw[ea_ctl.ix_idx] << ea_ctl.sc) : 32'd0;
            ea_bs_v           = ea_ctl.bs_en ? g_raw[ea_ctl.bs_idx]                : 32'd0;
            ea_idx_bs         = ea_ix_v + ea_bs_v;
            ea_off32          = ea_idx_bs + m.disp;
            ea_base_disp_fast = def_base + m.disp;
            ea_lin32_fast     = ea_base_disp_fast + ea_idx_bs;

            // Strictly separate 16-bit EA offset so ea_off32 NEVER feeds def_base + ...!
            if (m.moffs || (m.mod == 2'd0 && m.rm == 3'd6)) begin
                ea_off16_val = m.disp[15:0];
            end else begin
                logic [15:0] b16, i16, d16;
                case (m.rm)
                    3'd0, 3'd1, 3'd7: b16 = g_raw[3][15:0];
                    3'd2, 3'd3, 3'd6: b16 = g_raw[5][15:0];
                    default:          b16 = 16'd0;
                endcase
                case (m.rm)
                    3'd0, 3'd2, 3'd4: i16 = g_raw[6][15:0];
                    3'd1, 3'd3, 3'd5: i16 = g_raw[7][15:0];
                    default:          i16 = 16'd0;
                endcase
                if (m.mod == 2'd1)      d16 = {{8{m.disp[7]}}, m.disp[7:0]};
                else if (m.mod == 2'd2) d16 = m.disp[15:0];
                else                    d16 = 16'd0;
                ea_off16_val = (b16 + i16) + d16;
            end
            ea_lin16_fast = def_base + {16'd0, ea_off16_val};
            ea_off_raw    = m.asz32 ? (m.moffs ? m.disp : ea_off32) : {16'd0, ea_off16_val};
            ea_lin_fast   = m.asz32 ? (m.moffs ? ea_base_disp_fast : ea_lin32_fast) : ea_lin16_fast;

            // Stack PUSH / POP / LEAVE pure-FF precomputations (all MEM_PUSH use SZ_OPSZ = osz32 ? 4 : 2)
            push_bytes_s   = m.osz32 ? 6'sd4 : 6'sd2;
            stk_push_delta = ex_sp_delta - push_bytes_s;
            sp_push_raw    = g_raw[4] + {{26{stk_push_delta[5]}}, stk_push_delta};
            sp_pop_raw     = g_raw[4] + {{26{ex_sp_delta[5]}}, ex_sp_delta};
            stk_push_off   = s32 ? sp_push_raw : {16'd0, sp_push_raw[15:0]};
            stk_pop_off    = s32 ? sp_pop_raw  : {16'd0, sp_pop_raw[15:0]};
            stk_push_lin   = s32 ? (ss_base_plus_sp + {{26{stk_push_delta[5]}}, stk_push_delta})
                                 : (s[ZSEG_SS].base + {16'd0, sp_push_raw[15:0]});
            stk_pop_lin    = s32 ? (ss_base_plus_sp + {{26{ex_sp_delta[5]}}, ex_sp_delta})
                                 : (s[ZSEG_SS].base + {16'd0, sp_pop_raw[15:0]});
            leave_off      = s32 ? g_raw[5] : {16'd0, g_raw[5][15:0]};
            leave_lin      = s[ZSEG_SS].base + leave_off;

            // String & XLAT pure-FF precomputations
            esi_off  = m.asz32 ? g[6] : {16'd0, g[6][15:0]};
            esi_lin  = def_base + esi_off;
            edi_off  = m.asz32 ? g[7] : {16'd0, g[7][15:0]};
            edi_lin  = s[ZSEG_ES].base + edi_off;
            bx_v     = m.asz32 ? g_raw[3] : {16'd0, g_raw[3][15:0]};
            al_v     = {24'd0, g_raw[0][7:0]};
            bxal_off = m.asz32 ? (bx_v + al_v) : {16'd0, 16'(bx_v + al_v)};
            bxal_lin = def_base + bxal_off;
            tmpa_lin = slin_o ? tmpa_v : (s[sidx_o].base + tmpa_v);

            off_o     = 32'd0;
            lin_o     = 32'd0;
            adv_esi_o = 1'b0;
            adv_edi_o = 1'b0;

            // Flat 1-LUT-level selection from precomputed pure-FF addresses!
            if (u.mem_op != MEM_NONE && u.mem_op != MEM_IO_RD && u.mem_op != MEM_IO_WR) begin
                case (u.addr_mode)
                    ADDR_EA: begin
                        off_o = ea_off_raw;
                        lin_o = ea_lin_fast;
                    end
                    ADDR_STACK: begin
                        slin_o = 1'b0;
                        sidx_o = ZSEG_SS;
                        if (u.op == OP_LEAVE) begin
                            off_o = leave_off;
                            lin_o = leave_lin;
                        end else if (u.mem_op == MEM_PUSH) begin
                            off_o = stk_push_off;
                            lin_o = stk_push_lin;
                        end else begin
                            off_o = stk_pop_off;
                            lin_o = stk_pop_lin;
                        end
                    end
                    ADDR_TMPA: begin
                        off_o = tmpa_v;
                        lin_o = tmpa_lin;
                    end
                    ADDR_ESI: begin
                        off_o     = esi_off;
                        lin_o     = esi_lin;
                        adv_esi_o = 1'b1;
                    end
                    ADDR_EDI: begin
                        slin_o    = 1'b0;
                        sidx_o    = ZSEG_ES;
                        off_o     = edi_off;
                        lin_o     = edi_lin;
                        adv_edi_o = 1'b1;
                    end
                    ADDR_EBX_AL: begin
                        off_o = bxal_off;
                        lin_o = bxal_lin;
                    end
                    default: begin
                        off_o = 32'd0;
                        lin_o = 32'd0;
                    end
                endcase
            end else if (((u.op == OP_X87_DISPATCH) && (m.mod != 2'd3)) ||
                         (u.op == OP_LEA) || (u.op == OP_EA_CALC) || (u.op == OP_BT_EA)) begin
                off_o = ea_off_raw;
                lin_o = ea_lin_fast;
            end
        end
    endfunction

    function automatic logic [7:0] uop_addr_gpr_mask_fn(input z486_uop_t u, input z486_mar_t m);
        logic [7:0] msk;
        logic [2:0] amode;
        logic       is_ea_op;
        begin
            msk      = 8'd0;
            is_ea_op = ((u.op == OP_X87_DISPATCH) && (m.mod != 2'd3)) ||
                       (u.op == OP_LEA) || (u.op == OP_EA_CALC) || (u.op == OP_BT_EA);
            amode    = ((u.mem_op == MEM_NONE) && is_ea_op) ? ADDR_EA : u.addr_mode;
            if (((u.mem_op != MEM_NONE) && (u.mem_op != MEM_IO_RD) && (u.mem_op != MEM_IO_WR)) || is_ea_op) begin
                case (amode)
                    ADDR_EA: begin
                        if (m.asz32) begin
                            if (m.has_sib) begin
                                if (!(m.mod == 2'd0 && m.sib[2:0] == 3'd5)) msk = msk | (8'd1 << m.sib[2:0]);
                                if (m.sib[5:3] != 3'd4)                     msk = msk | (8'd1 << m.sib[5:3]);
                            end else if (!(m.mod == 2'd0 && m.rm == 3'd5)) begin
                                msk = msk | (8'd1 << m.rm);
                            end
                        end else if (!(m.mod == 2'd0 && m.rm == 3'd6)) begin
                            case (m.rm)
                                3'd0: msk = 8'h48; // BX, SI
                                3'd1: msk = 8'h88; // BX, DI
                                3'd2: msk = 8'h60; // BP, SI
                                3'd3: msk = 8'hA0; // BP, DI
                                3'd4: msk = 8'h40; // SI
                                3'd5: msk = 8'h80; // DI
                                3'd6: msk = 8'h20; // BP
                                3'd7: msk = 8'h08; // BX
                            endcase
                        end
                    end
                    ADDR_STACK:  msk = (u.op == OP_LEAVE) ? 8'h20 : 8'h10;
                    ADDR_ESI:    msk = 8'h40;
                    ADDR_EDI:    msk = 8'h80;
                    ADDR_EBX_AL: msk = 8'h09;
                    default:     msk = 8'd0;
                endcase
            end
            uop_addr_gpr_mask_fn = msk;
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
            if (u.op == OP_LOOP || u.sec_op == SEC_DEC_ECX || u.sec_op == SEC_ST_EDI) begin
                msk = msk | 8'h02;
            end
            if (u.op == OP_LEAVE || u.sec_op == SEC_ESP_ADD_IMM) begin
                msk = msk | 8'h10;
            end
            uop_wb_non_ptr_mask_fn = msk;
        end
    endfunction

    function automatic logic uop_is_latch_wb_fn(input z486_uop_t u);
        logic is_only_st;
        begin
            is_only_st = (u.mem_op == MEM_STORE) || (u.mem_op == MEM_PUSH) || (u.mem_op == MEM_STORE_SYS);
            uop_is_latch_wb_fn =
                (u.op == OP_BSF) || (u.op == OP_BSR) ||
                (u.op == OP_CMPXCHG_STEP) ||
                (u.op == OP_BCD && u.imm15 != BCD_AAM) ||
                (u.op == OP_JMP_NEAR_ABS) ||
                (u.op == OP_CALL_NEAR_ABS) ||
                (u.op == OP_BOUND) ||
                (u.op == OP_BT_EA) ||
                (u.op == OP_FLAGS_CTL && (u.imm15 == FCTL_LAHF || u.imm15 == FCTL_PUSHF_BUILD)) ||
                (u.op == OP_DTBL_OP && (u.imm15 != DTBL_LGDT) && (u.imm15 != DTBL_LIDT)) ||
                (u.op == OP_SYS_OP && (u.imm15 == SYS_MOV_FROM_CR || u.imm15 == SYS_MOV_FROM_DR || u.imm15 == SYS_MOV_FROM_TR)) ||
                (u.flow_op == FLOW_JCC && u.flag_ctl != FLG_NONE && u.ucond != UCOND_REP_CONT) ||
                (is_only_st && (u.op != OP_MOV) && (u.op != OP_CALL_REL) && (u.op != OP_SETCC)) ||
                (u.op == OP_BT || u.op == OP_BTS || u.op == OP_BTR || u.op == OP_BTC);
        end
    endfunction

    // =========================================================================
    // Current EX Uop Classification & Clean Registered Operand Cone
    // =========================================================================
    wire [6:0] cur_bits_base = ex_bits_base_r;
    wire [3:0] cur_bytes     = ex_bytes_r;
    wire       cur_stack32   = segs[ZSEG_SS].flags[7];

    wire       cur_is_load_mem = ex_is_load_mem_r;
    wire       cur_is_store_mem= (ex_uop.mem_op == MEM_STORE) || (ex_uop.mem_op == MEM_RMW) ||
                                 (ex_uop.mem_op == MEM_PUSH)  || (ex_uop.mem_op == MEM_STORE_SYS);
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

    // Zero-bubble direct x87 launch signals (1c register ESC / X87_COMMIT_POP in EX_RUN; 2c m32fp in EX_EXEC_CORE!)
    wire [10:0] ex_fop_w         = (!ex_mar.pfx_0f && (ex_mar.opcode[7:3] == 5'b11011))
                                 ? {ex_mar.opcode[2:0], ex_mar.modrm} : 11'd0;
    assign x87_fast_reg_is_pop   = (ex_uop.imm15 == X87_COMMIT_POP);
    assign x87_fast_reg_fire     = (ex_state == EX_RUN) && (ex_uop.op == OP_X87_DISPATCH) &&
                                   (((ex_uop.imm15 == X87_CMD) && (ex_fop_w[7:6] == 2'b11) && x87_fast_reg_ready) ||
                                    ((ex_uop.imm15 == X87_COMMIT_POP) && x87_fast_pop_ready));
    assign x87_fast_m32_fire     = (ex_state == EX_EXEC_CORE) && (ex_uop.op == OP_X87_DISPATCH) &&
                                   (ex_uop.imm15 == X87_CMD) && (ex_fop_w[7:6] != 2'b11) &&
                                   ((ex_fop_w[10:8] == 3'd0) || ((ex_fop_w[10:8] == 3'd1) && (ex_fop_w[5:3] == 3'd0)) ||
                                    (ex_fop_w[10:8] == 3'd2) || ((ex_fop_w[10:8] == 3'd3) && (ex_fop_w[5:3] == 3'd0))) &&
                                   x87_fast_m32_ready;
    wire       cur_is_x87_prep_st = (ex_uop.op == OP_X87_DISPATCH) && (ex_uop.imm15 == X87_PREP_STORE);
    wire [3:0] x87_prep_sb_w      = (ex_fop_w[10:8] == 3'd7 && (ex_fop_w[5:3] == 3'd2 || ex_fop_w[5:3] == 3'd3)) ? 4'd2 :
                                    (ex_fop_w[10:8] == 3'd1 || (ex_fop_w[10:8] == 3'd3 && ex_fop_w[5:3] != 3'd7)) ? 4'd4 : 4'd8;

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

    // Pure VIPT load 1-LUT-level formatter driven by pre-registered ex_load_fmt_r (gpr_cand handles byte/word writeback width!)
    logic [31:0] vipt_pure_val_c;
    always_comb begin
        case (ex_load_fmt_r)
            3'd1:    vipt_pure_val_c = {24'd0, ex_vipt_rdata[7:0]};
            3'd2:    vipt_pure_val_c = {{24{ex_vipt_rdata[7]}}, ex_vipt_rdata[7:0]};
            3'd3:    vipt_pure_val_c = {16'd0, ex_vipt_rdata[15:0]};
            3'd4:    vipt_pure_val_c = {{16{ex_vipt_rdata[15]}}, ex_vipt_rdata[15:0]};
            default: vipt_pure_val_c = ex_vipt_rdata;
        endcase
    end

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
                default:         fmt_mem_val_fn = raw_rd;
            endcase
        end
    endfunction
    wire [31:0] cur_mem_val = mem_val_r;

    // Shared Next-EIP & Relative Branch Target (directly from FFs -> bypasses read_reg_fn!)
    wire [31:0] cur_next_eip_raw = macro_eip + {28'd0, ex_mar.insn_len};
    wire        cur_cs32_now     = segs[ZSEG_CS].flags[7] && !(pe && vm);
    wire [31:0] cur_next_eip     = (cur_cs32_now || (ex_sz_r == 2'd2))
                                 ? cur_next_eip_raw : {16'd0, cur_next_eip_raw[15:0]};
    wire [31:0] rel_tgt_sum      = cur_next_eip + ex_mar.imm;
    wire [31:0] rel_br_tgt       = (ex_sz_r == 2'd1) ? {16'd0, rel_tgt_sum[15:0]} : rel_tgt_sum;
    wire        rel_br_fault     = (rel_br_tgt > cs_limit);

    // Flat Pre-Decoded Source Operand Read (3-bit ex_sa_sel_r & 2-bit ex_sb_sel_r -> cuts 6.3ns ex_uop.src_a cone!)
    logic [31:0] cur_src_a, cur_src_b;
    always_comb begin
        logic [31:0] ga_raw, ga_fmt, gb_raw, gb_fmt, el_b;
        ga_raw = gpr[ex_sa_idx_r];
        if (ex_sa_hi8_r)              ga_fmt = {24'd0, ga_raw[15:8]};
        else if (ex_sa_sz_r == 2'd0)  ga_fmt = {24'd0, ga_raw[7:0]};
        else if (ex_sa_sz_r == 2'd1)  ga_fmt = {16'd0, ga_raw[15:0]};
        else                          ga_fmt = ga_raw;

        case (ex_sa_sel_r)
            3'd0:    cur_src_a = ga_fmt;
            3'd1:    cur_src_a = mem_val_r;
            3'd2: begin
                case (ex_sa_sub_r)
                    3'd1:    cur_src_a = 32'hFFFF_FFFF;
                    3'd2:    cur_src_a = ex_mar.imm;
                    3'd3:    cur_src_a = {16'd0, ex_mar.imm2};
                    3'd4:    cur_src_a = {{17{ex_uop.imm15[14]}}, ex_uop.imm15};
                    3'd5:    cur_src_a = ex_mar.osz32 ? 32'd4 : 32'd2;
                    default: cur_src_a = 32'd0;
                endcase
            end
            3'd3:    cur_src_a = t[ex_sa_sub_r[1:0]];
            3'd4:    cur_src_a = {16'd0, segs[ex_sa_sidx_r].sel};
            3'd5:    cur_src_a = ex_sa_sub_r[0] ? {16'd0, tmp_sel} : tmpa;
            3'd6:    cur_src_a = ex_sa_sub_r[0] ? macro_eip
                                                : ((cur_cs32_now || ex_sa_sz_r == 2'd2)
                                                   ? cur_next_eip_raw : {16'd0, cur_next_eip_raw[15:0]});
            default: cur_src_a = CR0 | 32'h0000_0010;
        endcase

        gb_raw = gpr[ex_sb_idx_r];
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

    wire [31:0] ecx_dec32_w   = gpr[1] - 32'd1;
    wire [31:0] ecx_dec_asz_w = ex_mar.asz32 ? ecx_dec32_w : {gpr[1][31:16], ecx_dec32_w[15:0]};
    wire [31:0] esp_sub_w     = gpr[4] - {28'd0, cur_bytes};

    wire ex_mar_cc_true = eval_cc4_fn(EFLAGS, ex_mar.opcode[3:0]);
    // Pure-FF 4-way target mux for OP_JMP_NEAR_ABS / OP_CALL_NEAR_ABS (cuts 16-way cur_src_a & segs[] off Family 7!)
    wire [31:0] abs_br_raw   = ex_sa_gpr_r                     ? gpr[ex_sa_idx_r] :
                               (ex_uop.src_a == REG_MEM_VAL)   ? mem_val_r        :
                               (ex_uop.src_a == REG_MACRO_EIP) ? macro_eip        :
                                                                 t[0];
    wire [31:0] abs_br_tgt   = (ex_sz_r == 2'd1) ? {16'd0, abs_br_raw[15:0]} : abs_br_raw;
    wire        abs_br_fault = (abs_br_tgt > cs_limit);
    // Pure-FF RET target & limit check (OP_RET_NEAR runs in EX_EXEC_CORE from mem_val_r!)
    wire [31:0] ret_br_tgt_w   = (ex_sz_r == 2'd1) ? {16'd0, mem_val_r[15:0]} : mem_val_r;
    wire        ret_br_fault_w = (ret_br_tgt_w > cs_limit);

    // Dedicated 1-Cycle Fast 32-bit Register SHL/SHR/SAR/ROL/ROR/SHLD/SHRD Datapath
    // Uses pre-registered 2-bit fsh_hi/lo selectors (`(* keep *)` prevents fill_lo -> fill_hi cross-chip chain!)
    // and direct top-level gpr_cand bypass (zero ret_res mux!).
    (* keep *) logic [31:0] fsh_hi_w, fsh_lo_w;
    logic [31:0] fast_sh_res_c, fast_sh_efl_c;
    always_comb begin
        logic [31:0] gv, gb, res;
        logic [4:0]  cnt, rcnt;
        logic [64:0] funnel_in;
        logic [33:0] sh34;
        logic        is_shxd, is_rot, is_right, is_sar, cf, of_f, zf, sf, pf;

        gv       = gpr[ex_sa_idx_r];
        gb       = gpr[ex_sb_idx_r];
        is_shxd  = ex_fsh_shxd_r;
        is_rot   = ex_fsh_rot_r;
        is_right = ex_fsh_right_r;
        is_sar   = ex_fsh_sar_r;
        cnt      = ex_fsh_use_cl_r ? gpr[1][4:0] : ex_fsh_imm_cnt_r;

        case (ex_fsh_hi_sel_r)
            2'd0:    fsh_hi_w = gv;
            2'd1:    fsh_hi_w = gb;
            2'd2:    fsh_hi_w = {32{gv[31]}};
            default: fsh_hi_w = 32'd0;
        endcase
        case (ex_fsh_lo_sel_r)
            2'd0:    fsh_lo_w = gv;
            2'd1:    fsh_lo_w = gb;
            default: fsh_lo_w = 32'd0;
        endcase
        funnel_in = {fsh_hi_w, fsh_lo_w, 1'b0};
        rcnt      = is_right ? cnt : (5'd0 - cnt);
        sh34      = 34'(funnel_in >> rcnt);

        res       = (cnt == 5'd0) ? gv : sh34[32:1];
        cf        = is_rot ? (!is_right ? res[0] : res[31])
                           : (!is_right ? sh34[33] : sh34[0]);
        if (cnt == 5'd1) begin
            if (is_shxd)     of_f = gv[31] ^ res[31];
            else if (is_rot) of_f = !is_right ? (res[31] ^ cf) : (res[31] ^ res[30]);
            else             of_f = !is_right ? (res[31] ^ cf) : (is_sar ? 1'b0 : gv[31]);
        end else begin
            of_f = EFLAGS[EFL_BIT_OF];
        end

        zf = (res == 32'd0);
        sf = res[31];
        pf = ~(^res[7:0]);

        fast_sh_res_c = res;
        if (cnt == 5'd0 || (is_shxd && ex_uop.flag_ctl == FLG_NONE)) begin
            fast_sh_efl_c = EFLAGS;
        end else if (is_rot) begin
            fast_sh_efl_c = (EFLAGS & ~32'h0000_0801) |
                            (cf   ? 32'h001 : 32'd0) |
                            (of_f ? 32'h800 : 32'd0);
        end else begin
            fast_sh_efl_c = (EFLAGS & (is_shxd ? ~32'h0000_08C5 : ~32'h0000_08D5)) |
                            (cf   ? 32'h001 : 32'd0) |
                            (pf   ? 32'h004 : 32'd0) |
                            (zf   ? 32'h040 : 32'd0) |
                            (sf   ? 32'h080 : 32'd0) |
                            (of_f ? 32'h800 : 32'd0);
        end
    end

    // Single Shared Combinational Core Datapath (BSF/BSR/BCD/CMPXCHG split to 2-cycle latch_* -> EX_PRI_WR!)
    logic [31:0] alu_res_c, alu_efl_c;
    logic [31:0] bsf_res_c, bsf_efl_c;
    logic        bsf_sup_wb_c;
    logic [31:0] bcd_res_c, bcd_efl_c;
    logic [31:0] latch_res_c, latch_store_c, latch_efl_c;
    logic        latch_sup_wb_c, latch_cmpxchg_eax_c;

    logic [31:0] core_res_c, core_store_c, core_efl_c, core_br_tgt_c, core_loop_ncnt_c;
    logic        core_sup_wb_c, core_br_res_c, core_br_tk_c, core_br_ind_c;
    logic        core_force_fl_c, core_hlt_next_c, core_do_fault_c, core_fast_fault_c;
    logic [7:0]  core_fvec_c;
    logic        core_fherr_c;
    logic [15:0] core_ferr_c;
    logic        core_loop_we_ecx_c;
    logic        core_sti_inhibit_c;

    always_comb begin
        logic [31:0] ea_v, bit_adj, cnt_v, tgt_v, wmask_v, ncr0, acc_v;
        logic [1:0]  iopl_v;
        logic [2:0]  cidx, sidx_rm;
        logic signed [31:0] idx_s, lo_s, hi_s;

        acc_v = (ex_sz_r == 2'd0) ? {24'd0, gpr[0][7:0]} :
                (ex_sz_r == 2'd1) ? {16'd0, gpr[0][15:0]} : gpr[0];
        // Single unified alu_core_fn instance driven by pre-registered ex_eff_op_r / ex_alu_is_sub_r / ex_alu_use_cf_r!
        alu_core_fn(
            ex_eff_op_r, ex_alu_is_sub_r, ex_alu_use_cf_r, ex_sz_r,
            ex_is_cmpxchg_r ? acc_v      : cur_src_a,
            ex_is_cmpxchg_r ? cur_src_a  : cur_src_b,
            ex_is_cmpxchg_r ? FLG_ARITH  : ex_uop.flag_ctl,
            EFLAGS, alu_res_c, alu_efl_c
        );
        bsf_bsr_fn((ex_uop.op == OP_BSR), ex_sz_r, cur_src_a, EFLAGS, bsf_res_c, bsf_efl_c, bsf_sup_wb_c);
        bcd_comb_fn(ex_uop.imm15, gpr[0], ex_mar.imm, EFLAGS, bcd_res_c, bcd_efl_c);

        core_res_c            = 32'd0;
        core_store_c          = 32'd0;
        core_efl_c            = EFLAGS;
        core_sup_wb_c         = 1'b0;
        core_br_res_c         = 1'b0;
        core_br_tk_c          = 1'b0;
        core_br_ind_c         = 1'b0;
        core_br_tgt_c         = 32'd0;
        core_force_fl_c       = 1'b0;
        core_hlt_next_c       = halted;
        core_do_fault_c       = 1'b0;
        core_fast_fault_c     = 1'b0;
        core_fvec_c           = 8'd0;
        core_fherr_c          = 1'b0;
        core_ferr_c           = 16'd0;
        core_loop_we_ecx_c    = 1'b0;
        core_loop_ncnt_c      = 32'd0;
        core_sti_inhibit_c    = 1'b0;

        // Pre-registered EA from D2->EX / MSROM->EX (zero EX1 calc_ea_fn instance!)
        ea_v = cur_mem_off;

        case (ex_uop.op)
            OP_NOP, OP_MOV, OP_ADD, OP_OR, OP_ADC, OP_SBB,
            OP_AND, OP_SUB, OP_XOR, OP_CMP, OP_MAR_ALU, OP_TEST,
            OP_INC, OP_DEC, OP_NOT, OP_NEG,
            OP_MOVZX8, OP_MOVSX8, OP_MOVZX16, OP_MOVSX16,
            OP_CBW_CWDE, OP_CWD_CDQ, OP_BSWAP, OP_XADD_ALU: begin
                core_res_c    = alu_res_c;
                core_efl_c    = alu_efl_c;
                core_store_c  = (ex_uop.op == OP_MOV && ex_uop.mem_op == MEM_RMW &&
                                 ex_uop.sec_op == SEC_XCHG_REG) ? cur_src_b : alu_res_c;
            end

            OP_LEA, OP_EA_CALC: begin
                core_res_c   = ea_v;
                core_store_c = ea_v;
            end

            OP_BT, OP_BTS, OP_BTR, OP_BTC: begin
                logic [4:0]  bt_idx;
                logic [31:0] bt_mask;
                wmask_v                = (ex_sz_r == 2'd0) ? 32'h0000_00FF :
                                         (ex_sz_r == 2'd1) ? 32'h0000_FFFF : 32'hFFFF_FFFF;
                bt_idx                 = (ex_sz_r == 2'd1) ? {1'b0, cur_src_b[3:0]} : cur_src_b[4:0];
                bt_mask                = 32'd1 << bt_idx;
                core_efl_c             = EFLAGS;
                core_efl_c[EFL_BIT_CF] = cur_src_a[bt_idx];
                case (ex_uop.op)
                    OP_BTS:  core_res_c = (cur_src_a | bt_mask) & wmask_v;
                    OP_BTR:  core_res_c = (cur_src_a & ~bt_mask) & wmask_v;
                    OP_BTC:  core_res_c = (cur_src_a ^ bt_mask) & wmask_v;
                    default: core_res_c = cur_src_a & wmask_v;
                endcase
                core_store_c = core_res_c;
            end

            OP_BT_EA: begin
                bit_adj    = (ex_sz_r == 2'd1)
                           ? ({{20{cur_src_a[15]}}, cur_src_a[15:4]} << 1)
                           : ({{5{cur_src_a[31]}}, cur_src_a[31:5]} << 2);
                core_res_c = ex_mar.asz32 ? (ea_v + bit_adj) : {16'd0, 16'(ea_v + bit_adj)};
            end

            OP_SETCC: begin
                core_res_c   = {31'd0, ex_mar_cc_true};
                core_store_c = core_res_c;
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
                        core_do_fault_c = 1'b1; core_fast_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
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
                    core_do_fault_c = 1'b1; core_fast_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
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
                core_store_c  = (ex_sz_r == 2'd1) ? {16'd0, cur_next_eip[15:0]} : cur_next_eip;
                if (rel_br_fault) begin
                    core_do_fault_c = 1'b1; core_fast_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                end else begin
                    core_br_tgt_c = rel_br_tgt;
                end
            end

            OP_CALL_NEAR_ABS: begin
                core_br_res_c = 1'b1;
                core_br_tk_c  = 1'b1;
                core_br_ind_c = 1'b1;
                core_store_c  = (ex_sz_r == 2'd1) ? {16'd0, cur_next_eip[15:0]} : cur_next_eip;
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
                    core_do_fault_c = 1'b1; core_fast_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                end
            end

            OP_LEAVE: begin
                core_res_c = cur_mem_val;
            end

            OP_LOOP: begin
                core_br_res_c = 1'b1;
                core_sup_wb_c = 1'b1;
                cnt_v         = ex_mar.asz32 ? gpr[1] : {16'd0, gpr[1][15:0]};
                if (ex_uop.imm15 == LOOP_JCXZ) begin
                    core_br_tk_c = (cnt_v == 32'd0);
                end else begin
                    core_loop_ncnt_c = ex_mar.asz32 ? ecx_dec32_w : {16'd0, ecx_dec32_w[15:0]};
                    if (ex_uop.imm15 == LOOP_PLAIN)  core_br_tk_c = (core_loop_ncnt_c != 32'd0);
                    else if (ex_uop.imm15 == LOOP_Z) core_br_tk_c = (core_loop_ncnt_c != 32'd0) && EFLAGS[EFL_BIT_ZF];
                    else                             core_br_tk_c = (core_loop_ncnt_c != 32'd0) && !EFLAGS[EFL_BIT_ZF];
                    if (core_br_tk_c && rel_br_fault) begin
                        core_do_fault_c = 1'b1; core_fast_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                    end else begin
                        core_loop_we_ecx_c = 1'b1;
                    end
                end
                if (!core_do_fault_c && core_br_tk_c) begin
                    if (rel_br_fault) begin
                        core_do_fault_c = 1'b1; core_fast_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                    end else begin
                        core_br_tgt_c = rel_br_tgt;
                    end
                end
            end

            OP_FLAGS_CTL: begin
                iopl_v        = EFLAGS[13:12];
                core_sup_wb_c = 1'b1;
                case (ex_uop.imm15)
                    FCTL_CLC: core_efl_c[EFL_BIT_CF] = 1'b0;
                    FCTL_STC: core_efl_c[EFL_BIT_CF] = 1'b1;
                    FCTL_CMC: core_efl_c[EFL_BIT_CF] = ~EFLAGS[EFL_BIT_CF];
                    FCTL_CLD: core_efl_c[EFL_BIT_DF] = 1'b0;
                    FCTL_STD: core_efl_c[EFL_BIT_DF] = 1'b1;
                    FCTL_CLI: begin
                        if (pe && (vm ? (iopl_v < 2'd3) : (cpl > iopl_v))) begin
                            core_do_fault_c = 1'b1; core_fast_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                        end else begin
                            core_efl_c[EFL_BIT_IF] = 1'b0;
                        end
                    end
                    FCTL_STI: begin
                        if (pe && (vm ? (iopl_v < 2'd3) : (cpl > iopl_v))) begin
                            core_do_fault_c = 1'b1; core_fast_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                        end else begin
                            if (!EFLAGS[EFL_BIT_IF]) core_sti_inhibit_c = 1'b1;
                            core_efl_c[EFL_BIT_IF] = 1'b1;
                        end
                    end
                    FCTL_SAHF: begin
                        core_efl_c = (EFLAGS & ~32'h0000_00D5) | ({24'd0, cur_src_a[15:8]} & 32'h0000_00D5) | EFL_FIXED;
                    end
                    FCTL_LAHF: begin
                        core_sup_wb_c = 1'b0;
                        core_res_c    = {16'd0, (EFLAGS[7:0] & 8'hD5) | 8'h02, cur_src_a[7:0]};
                    end
                    FCTL_PUSHF_BUILD: begin
                        if (vm && iopl_v < 2'd3) begin
                            core_do_fault_c = 1'b1; core_fast_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                        end else begin
                            core_sup_wb_c = 1'b0;
                            core_res_c    = (EFLAGS & 32'h0004_7FD5) | EFL_FIXED;
                            if (ex_sz_r == 2'd1) core_res_c = {16'd0, core_res_c[15:0]};
                            core_store_c  = core_res_c;
                        end
                    end
                    FCTL_POPF_COMMIT: begin
                        if (vm && iopl_v < 2'd3) begin
                            core_do_fault_c = 1'b1; core_fast_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                        end else begin
                            wmask_v = 32'h0000_4DD5;
                            if (ex_sz_r == 2'd2) wmask_v = wmask_v | 32'h0005_0000;
                            if (!pe || (cpl == 2'd0 && !vm)) wmask_v = wmask_v | 32'h0000_3000;
                            if (!pe || (vm ? (iopl_v == 2'd3) : (cpl <= iopl_v))) wmask_v = wmask_v | 32'h0000_0200;
                            if (ex_sz_r == 2'd1) wmask_v = wmask_v & 32'h0000_FFFF;
                            core_efl_c = (EFLAGS & ~wmask_v) | (cur_src_a & wmask_v) | EFL_FIXED;
                        end
                    end
                    FCTL_IRET_COMMIT: begin
                        wmask_v    = (ex_sz_r == 2'd2) ? (EFL_486_MASK & ~32'h0002_0000) : 32'h0000_7FD5;
                        if (vm) wmask_v = wmask_v & ~32'h0000_3000;
                        core_efl_c = (EFLAGS & ~wmask_v) | (cur_src_a & wmask_v) | EFL_FIXED;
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
                case (ex_uop.imm15)
                    DTBL_LGDT, DTBL_LIDT: core_sup_wb_c = 1'b1;
                    DTBL_SGDT_LIM:        begin core_res_c = {16'd0, gdtr_limit}; core_store_c = core_res_c; end
                    DTBL_SGDT_BAS:        begin core_res_c = gdtr_base;           core_store_c = core_res_c; end
                    DTBL_SIDT_LIM:        begin core_res_c = {16'd0, idtr_limit}; core_store_c = core_res_c; end
                    DTBL_SIDT_BAS:        begin core_res_c = idtr_base;           core_store_c = core_res_c; end
                    default: ;
                endcase
            end

            OP_SYS_OP: begin
                cidx = ex_mar.reg_f;
                case (ex_uop.imm15)
                    SYS_MOV_FROM_CR: begin
                        if (cidx == 3'd0)      core_res_c = CR0 | 32'h0000_0010;
                        else if (cidx == 3'd2) core_res_c = CR2;
                        else if (cidx == 3'd3) core_res_c = CR3;
                        else begin core_do_fault_c = 1'b1; core_fast_fault_c = 1'b1; core_fvec_c = 8'd6; end
                    end
                    SYS_MOV_TO_CR: begin
                        core_sup_wb_c = 1'b1;
                        if (cidx == 3'd0) begin
                            if (cur_src_a[31] && !cur_src_a[0]) begin
                                core_do_fault_c = 1'b1; core_fast_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                            end else begin
                                core_force_fl_c = 1'b1;
                            end
                        end else if (cidx == 3'd2) begin
                            // CR2 write
                        end else if (cidx == 3'd3) begin
                            core_force_fl_c = 1'b1;
                        end else begin
                            core_do_fault_c = 1'b1; core_fast_fault_c = 1'b1; core_fvec_c = 8'd6;
                        end
                    end
                    SYS_MOV_FROM_DR: begin
                        case (cidx)
                            3'd0, 3'd1, 3'd2, 3'd3: core_res_c = DR03[cidx[1:0]];
                            3'd4, 3'd6:             core_res_c = DR6;
                            default:                core_res_c = DR7;
                        endcase
                    end
                    SYS_MOV_TO_DR: core_sup_wb_c = 1'b1;
                    SYS_MOV_FROM_TR: begin
                        if (cidx < 3'd3) begin core_do_fault_c = 1'b1; core_fast_fault_c = 1'b1; core_fvec_c = 8'd6; end
                        else core_res_c = 32'd0;
                    end
                    SYS_MOV_TO_TR: begin
                        core_sup_wb_c = 1'b1;
                        if (cidx < 3'd3) begin core_do_fault_c = 1'b1; core_fast_fault_c = 1'b1; core_fvec_c = 8'd6; end
                    end
                    SYS_LMSW:   begin core_sup_wb_c = 1'b1; core_force_fl_c = 1'b1; end
                    SYS_CLTS:   core_sup_wb_c = 1'b1;
                    SYS_INVLPG: begin core_sup_wb_c = 1'b1; core_force_fl_c = 1'b1; end
                    SYS_INVD:   begin core_sup_wb_c = 1'b1; core_force_fl_c = 1'b1; end
                    SYS_HLT:    begin core_sup_wb_c = 1'b1; core_hlt_next_c = 1'b1; end
                    default:    core_sup_wb_c = 1'b1;
                endcase
                core_store_c = core_res_c;
            end

            OP_EVENT_OP: begin
                core_sup_wb_c = 1'b1;
                if (ex_uop.imm15 == EVT_RAISE_UD) begin
                    core_do_fault_c = 1'b1; core_fast_fault_c = 1'b1; core_fvec_c = 8'd6;
                end else if (ex_uop.imm15 == EVT_RAISE_GP0) begin
                    core_do_fault_c = 1'b1; core_fast_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                end
            end

            default: ;
        endcase
    end

    // Shallow 4:1 fast-result & fast-store muxes (100% decoupled from OP_SYS/OP_DTBL/OP_FLAGS/OP_BT_EA/imm15!)
    wire [31:0] core_fast_res_c =
        (ex_uop.op == OP_LEA || ex_uop.op == OP_EA_CALC) ? cur_mem_off :
        (ex_uop.op == OP_SETCC)                          ? {31'd0, ex_mar_cc_true} :
        (ex_uop.op == OP_LEAVE)                          ? mem_val_r :
                                                           alu_res_c;

    wire [31:0] core_eff_store_c =
        (ex_uop.op == OP_MOV)      ? ((ex_uop.mem_op == MEM_RMW && ex_uop.sec_op == SEC_XCHG_REG) ? cur_src_b : cur_src_a) :
        (ex_uop.op == OP_CALL_REL) ? ((ex_sz_r == 2'd1) ? {16'd0, cur_next_eip[15:0]} : cur_next_eip) :
        (ex_uop.op == OP_SETCC)    ? {31'd0, ex_mar_cc_true} :
                                     alu_res_c;

    always_comb begin
        logic eq_l;
        if (ex_uop.op == OP_BSF || ex_uop.op == OP_BSR) begin
            latch_res_c         = bsf_res_c;
            latch_store_c       = bsf_res_c;
            latch_efl_c         = bsf_efl_c;
            latch_sup_wb_c      = bsf_sup_wb_c;
            latch_cmpxchg_eax_c = 1'b0;
        end else if (ex_uop.op == OP_CMPXCHG_STEP) begin
            eq_l                = alu_efl_c[EFL_BIT_ZF];
            latch_efl_c         = alu_efl_c;
            latch_cmpxchg_eax_c = !eq_l;
            if (ex_uop.mem_op == MEM_RMW) begin
                latch_res_c    = cur_src_a;
                latch_store_c  = eq_l ? cur_src_b : cur_src_a;
                latch_sup_wb_c = 1'b1;
            end else begin
                latch_res_c    = eq_l ? cur_src_b : cur_src_a;
                latch_store_c  = 32'd0;
                latch_sup_wb_c = !eq_l;
            end
        end else if (ex_uop.op == OP_BCD) begin
            latch_res_c         = bcd_res_c;
            latch_store_c       = bcd_res_c;
            latch_efl_c         = bcd_efl_c;
            latch_sup_wb_c      = 1'b0;
            latch_cmpxchg_eax_c = 1'b0;
        end else begin
            latch_res_c         = core_res_c;
            latch_store_c       = core_store_c;
            latch_efl_c         = core_efl_c;
            latch_sup_wb_c      = core_sup_wb_c;
            latch_cmpxchg_eax_c = 1'b0;
        end
    end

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

    // Secondary store linear address (SEC_PUSH / SEC_ST_EDI)
    wire [31:0] sec_push_off = cur_stack32 ? esp_sub_w : {16'd0, esp_sub_w[15:0]};
    wire [31:0] sec_edi_off  = ex_mar.asz32 ? gpr[7] : {16'd0, gpr[7][15:0]};
    wire [2:0]  sec_seg      = (ex_uop.sec_op == SEC_PUSH) ? ZSEG_SS : ZSEG_ES;
    wire [31:0] sec_off      = (ex_uop.sec_op == SEC_PUSH) ? sec_push_off : sec_edi_off;
    wire [31:0] sec_base     = (ex_uop.sec_op == SEC_PUSH) ? segs[ZSEG_SS].base : segs[ZSEG_ES].base;
    wire [31:0] sec_lin      = sec_base + sec_off;
    wire [31:0] sec_wdata    = pri_store_r;

    // X87 pre-memory check wiring
    wire x87_need_pre      = (ex_state == EX_RUN) && (ex_uop.eu_sel == EU_X87);
    assign x87_pre_req     = x87_need_pre;
    assign x87_pre_has_mem = (ex_uop.mem_op != MEM_NONE);
    assign x87_eff_seg     = cur_eff_seg;
    assign x87_ea_off      = cur_mem_off;
    wire x87_pre_pass      = !x87_need_pre ||
                             (x87_pre_ready && !x87_pre_fault && !x87_pre_irq_abort && !x87_pre_noop_skip);

    // Direct 1-cycle fast-store eligibility in EX_RUN and EX_EXEC_CORE
    // (Only registered rel_br_fault / V86-IOPL can fault on 1-cycle stores; zero cur_src_a / core_do_fault_c path!)
    wire ex_run_st_fault = (ex_uop.op == OP_CALL_REL && rel_br_fault) ||
                           (ex_uop.op == OP_FLAGS_CTL && ex_uop.imm15 == FCTL_PUSHF_BUILD &&
                            vm && (EFLAGS[13:12] < 2'd3));
    wire ex_run_fast_st  = (ex_state == EX_RUN) && cur_is_only_st && !cur_is_multi_ex && !cur_is_latch_wb && !ex_run_st_fault;
    wire ex_core_fast_st = (ex_state == EX_EXEC_CORE) && cur_is_store_mem && !cur_is_multi_ex && !cur_is_latch_wb;

    // VIPT Fast-Path Load & Store Request Mux
    // Address, segment & write-direction inputs depend STRICTLY on registered state (never on core_do_fault_c!)
    always_comb begin
        ex_vipt_load_req   = 1'b0;
        ex_vipt_store_req  = 1'b0;
        ex_vipt_is_rmw     = 1'b0;
        ex_vipt_rd_miss_ok = !x87_need_pre || (!x87_pre_noop_skip && !x87_pre_fault && !x87_pre_irq_abort && x87_pre_ready);
        ex_vipt_is_wr     = (ex_state == EX_SEC_WR) || cur_is_store_mem ||
                            ((ex_state == EX_RUN) && ex_is_x87_prep_st_r);
        ex_vipt_sup       = cur_is_sys_mem;
        ex_vipt_seg_lin   = cur_seg_lin;
        ex_vipt_seg       = ex_vipt_seg_r;
        ex_vipt_off       = cur_mem_off;
        ex_vipt_lin_w     = cur_mem_lin;
        ex_vipt_bytes     = ex_vipt_bytes_r;
        ex_vipt_wdata     = core_eff_store_c;

        if (ex_state == EX_PRI_WR) begin
            ex_vipt_store_req = cur_is_store_mem && !pri_fault_r;
            ex_vipt_wdata     = pri_store_r;
        end else if (ex_state == EX_SEC_WR) begin
            // ex_mem_off_r & ex_mem_lin_r are pre-latched on transition into EX_SEC_WR (zero sec_lin adder on VIPT/SMC!)
            ex_vipt_store_req = 1'b1;
            ex_vipt_sup       = 1'b0;
            ex_vipt_seg_lin   = 1'b0;
            ex_vipt_wdata     = sec_wdata;
        end else if (ex_state == EX_RUN && (cur_is_load_mem || cur_is_rmw)) begin
            // Speculative read-only VIPT probe is side-effect-free (decouples x87_pre_pass from ex_vipt_hit / can_accept_d2!)
            ex_vipt_load_req  = 1'b1;
            ex_vipt_is_rmw    = cur_is_rmw;
        end else begin
            ex_vipt_store_req = ex_run_fast_st || ex_core_fast_st;
        end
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
    assign eu2_src_a  = cur_src_a;
    assign eu2_src_b  = cur_src_b;
    assign eu2_t1_in  = (ex_uop.op == OP_SHLD || ex_uop.op == OP_SHRD)
                      ? (ex_mar.opcode[0] ? gpr[1] : ex_mar.imm) : t[1];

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
    reg        ex_flush_v_r, ex_flush_wd_r;
    reg [31:0] ex_flush_eip_r;
    reg        ex_br_v_r, ex_br_tk_r, ex_br_ind_r;
    reg [1:0]  ex_br_ctr_r;
    reg [31:0] ex_br_eip_r, ex_br_tgt_r;
    reg        tlb_fa_r, tlb_ip_r;
    reg [31:0] tlb_ip_lin_r;
    reg        dbg_dclr_r;

    wire fast_st_commit_now = ex_vipt_store_req && !ex_vipt_seg_fault && ex_vipt_hit;
    wire auth_st_commit_now = (ex_state == EX_SEC_WAIT) && mmu_auth_done && !mmu_auth_fault;
    wire x87_st_commit_now  = (ex_state == EX_X87_WAIT) && xmem_req && !xmem_probe_w && xmem_wr &&
                              mmu_auth_done && !mmu_auth_fault;

    assign ex_flush_valid      = ex_flush_v_r;
    assign ex_flush_eip        = ex_flush_eip_r;
    assign ex_flush_wait_drain = ex_flush_wd_r;
    assign ex_br_valid         = ex_br_v_r;
    assign ex_br_eip           = ex_br_eip_r;
    assign ex_br_taken         = ex_br_tk_r;
    assign ex_br_is_ind        = ex_br_ind_r;
    assign ex_br_tgt           = ex_br_tgt_r;
    assign ex_br_old_ctr       = ex_br_ctr_r;
    assign smc_wr_valid        = fast_st_commit_now || auth_st_commit_now || x87_st_commit_now;
    assign smc_wr_lin          = (auth_st_commit_now || x87_st_commit_now) ? mmu_auth_lin : ex_vipt_lin_w;
    assign smc_wr_bytes        = x87_st_commit_now  ? xmem_bytes :
                                 auth_st_commit_now ? ex_auth_bytes_r : ex_vipt_bytes;
    assign ex_store_page_valid_w = cur_is_store_mem || (ex_state == EX_SEC_WR) || (ex_state == EX_SEC_WAIT);
    wire   smc_active_now      = smc_pending_r || smc_hit;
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
    reg        pri_br_ind_r;
    reg        pri_force_flush_r;
    reg        pri_halted_next_r;
    reg        pri_cmpxchg_eax_r;

    // Fast EU0 pointer preview: keep RET imm16 (`SEC_ESP_ADD_IMM`) off `cand_ptr_gpr[4]` (RET never chains!)
    wire use_raw_gpr = (ex_state == EX_IDLE) || (ex_state == EX_MSROM_LAT) || (ex_state == EX_MSROM_ADDR);
    logic [31:0] fast_ptr_gpr [0:7];
    logic [31:0] cand_ptr_gpr [0:7];
    logic [31:0] fast_ptr_tmpa;
    wire  [31:0] ss_base_plus_sp_w = segs[ZSEG_SS].base + gpr[4];
    logic signed [5:0] cand_sp_delta_w;
    always_comb begin
        logic [31:0] st_d, add_b, sp_n, t_st;
        for (int i = 0; i < 8; i++) begin
            fast_ptr_gpr[i] = gpr[i];
            cand_ptr_gpr[i] = gpr[i];
        end
        fast_ptr_tmpa   = tmpa;
        cand_sp_delta_w = 6'sd0;
        st_d = EFLAGS[EFL_BIT_DF] ? (32'd0 - {28'd0, cur_bytes}) : {28'd0, cur_bytes};

        if (!use_raw_gpr) begin
            if (ex_uop.sec_op == SEC_PUSH || ex_uop.mem_op == MEM_PUSH) begin
                sp_n = esp_sub_w;
                fast_ptr_gpr[4] = cur_stack32 ? sp_n : {gpr[4][31:16], sp_n[15:0]};
                cand_sp_delta_w = -$signed({2'b00, cur_bytes});
            end else if (ex_uop.mem_op == MEM_POP) begin
                add_b   = {28'd0, cur_bytes} + ((ex_uop.sec_op == SEC_ESP_ADD_IMM) ? {16'd0, ex_mar.imm[15:0]} : 32'd0);
                sp_n    = gpr[4] + add_b;
                fast_ptr_gpr[4] = cur_stack32 ? sp_n : {gpr[4][31:16], sp_n[15:0]};
                cand_sp_delta_w = $signed({2'b00, cur_bytes});
            end else if (ex_uop.op == OP_LEAVE) begin
                sp_n = (cur_stack32 ? gpr[5] : {16'd0, gpr[5][15:0]}) + {28'd0, cur_bytes};
                fast_ptr_gpr[4] = cur_stack32 ? sp_n : {gpr[4][31:16], sp_n[15:0]};
            end

            if (ex_adv_esi_r) begin
                fast_ptr_gpr[6] = ex_mar.asz32 ? (gpr[6] + st_d) : {gpr[6][31:16], gpr[6][15:0] + st_d[15:0]};
                cand_ptr_gpr[6] = fast_ptr_gpr[6];
            end
            if (ex_adv_edi_r || ex_uop.sec_op == SEC_ST_EDI) begin
                fast_ptr_gpr[7] = ex_mar.asz32 ? (gpr[7] + st_d) : {gpr[7][31:16], gpr[7][15:0] + st_d[15:0]};
                cand_ptr_gpr[7] = fast_ptr_gpr[7];
            end

            if (ex_uop.sec_op == SEC_TMPA_STEP) begin
                t_st = tmpa + {28'd0, cur_bytes};
                if (ex_seg_lin_r)                 fast_ptr_tmpa = t_st;
                else if (ex_eff_seg_r == ZSEG_SS) fast_ptr_tmpa = cur_stack32 ? t_st : {16'd0, t_st[15:0]};
                else                              fast_ptr_tmpa = ex_mar.asz32 ? t_st : {16'd0, t_st[15:0]};
            end
        end
    end

    // AAM flags helper
    logic [31:0] aam_efl_c;
    always_comb begin
        aam_efl_c = EFLAGS & ~32'h0000_08D5;
        if (aam_rem[7])      aam_efl_c[EFL_BIT_SF] = 1'b1;
        if (aam_rem == 8'd0) aam_efl_c[EFL_BIT_ZF] = 1'b1;
        if (~(^aam_rem))     aam_efl_c[EFL_BIT_PF] = 1'b1;
    end

    logic        ret_fire;
    logic        ret_apply_core_se;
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
        ret_fire          = 1'b0;
        ret_apply_core_se = 1'b0;
        ret_res           = core_fast_res_c;
        ret_sup_wb        = core_sup_wb_c;
        ret_efl           = core_efl_c;
        ret_br_res        = core_br_res_c;
        ret_br_tk         = core_br_tk_c;
        ret_br_tgt        = core_br_tgt_c;
        ret_br_ind        = core_br_ind_c;
        ret_sec_push      = 1'b0;
        ret_sec_edi       = 1'b0;
        ret_force_fl      = core_force_fl_c;
        ret_hlt_next      = core_hlt_next_c;
        ret_cmpxchg_eax   = 1'b0;

        case (ex_state)
            EX_RUN: begin
                if (x87_fast_reg_fire) begin
                    ret_fire     = 1'b1;
                    ret_sup_wb   = 1'b1;
                    ret_efl      = EFLAGS;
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
                    ret_br_res   = 1'b0;
                    ret_br_tk    = 1'b0;
                    ret_br_tgt   = 32'd0;
                    ret_br_ind   = 1'b0;
                    ret_force_fl = 1'b0;
                    ret_hlt_next = halted;
                end else begin
                    if (cur_is_load_mem) begin
                        ret_sup_wb   = 1'b0;
                        ret_efl      = EFLAGS;
                        ret_br_res   = 1'b0;
                        ret_br_tk    = 1'b0;
                        ret_br_tgt   = 32'd0;
                        ret_br_ind   = 1'b0;
                        ret_force_fl = 1'b0;
                        ret_hlt_next = halted;
                    end
                    if (!x87_need_pre) begin
                        if (cur_is_load_mem) begin
                            if (!ex_vipt_seg_fault && ex_vipt_hit && cur_is_pure_load) begin
                                ret_fire = 1'b1;
                            end
                        end else if (!cur_is_rmw && !cur_is_probe_w && !cur_is_io_mem && !cur_is_multi_ex &&
                                     !cur_is_latch_wb && !core_fast_fault_c) begin
                            if (cur_is_only_st) begin
                                if (!ex_vipt_seg_fault && ex_vipt_hit && !ex_has_sec_wr_r) begin
                                    ret_fire          = 1'b1;
                                    ret_apply_core_se = 1'b1;
                                end
                            end else if (!ex_has_sec_wr_r) begin
                                ret_fire          = 1'b1;
                                ret_apply_core_se = 1'b1;
                            end
                        end
                    end
                end
            end

            EX_AUTH_RD: begin
                ret_res      = auth_pure_val_c;
                ret_sup_wb   = 1'b0;
                ret_efl      = EFLAGS;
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
                    ret_efl      = EFLAGS;
                    ret_br_res   = 1'b0;
                    ret_br_tk    = 1'b0;
                    ret_br_tgt   = 32'd0;
                    ret_br_ind   = 1'b0;
                    ret_force_fl = 1'b0;
                    ret_hlt_next = halted;
                end else if (!cur_is_multi_ex && !cur_is_latch_wb && !core_fast_fault_c) begin
                    if (cur_is_store_mem) begin
                        if (!ex_vipt_seg_fault && ex_vipt_hit && !ex_has_sec_wr_r) begin
                            ret_fire          = 1'b1;
                            ret_apply_core_se = 1'b1;
                        end
                    end else if (!ex_has_sec_wr_r) begin
                        ret_fire          = 1'b1;
                        ret_apply_core_se = 1'b1;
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
                ret_efl      = eu2_eflags_we ? eu2_eflags_out : EFLAGS;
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
                ret_efl      = EFLAGS;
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
                ret_efl         = pri_efl_r;
                ret_br_res      = pri_br_res_r;
                ret_br_tk       = pri_br_taken_r;
                ret_br_tgt      = pri_br_tgt_r;
                ret_br_ind      = pri_br_ind_r;
                ret_force_fl    = pri_force_flush_r;
                ret_hlt_next    = pri_halted_next_r;
                ret_cmpxchg_eax = pri_cmpxchg_eax_r;
                if (ex_state == EX_PRI_WR) begin
                    if (!pri_fault_r && (!cur_is_store_mem || (!ex_vipt_seg_fault && ex_vipt_hit)) &&
                        !ex_has_sec_wr_r) begin
                        ret_fire = 1'b1;
                    end
                end else if (ex_state == EX_SEC_WR) begin
                    ret_sec_push = (ex_uop.sec_op == SEC_PUSH);
                    ret_sec_edi  = (ex_uop.sec_op == SEC_ST_EDI);
                    if (!ex_vipt_seg_fault && ex_vipt_hit) ret_fire = 1'b1;
                end else begin
                    ret_sec_push = (ex_sec_is_second_r && ex_uop.sec_op == SEC_PUSH);
                    ret_sec_edi  = (ex_sec_is_second_r && ex_uop.sec_op == SEC_ST_EDI);
                    if (mmu_auth_done && !mmu_auth_fault &&
                        !(!ex_sec_is_second_r && ex_has_sec_wr_r)) begin
                        ret_fire = 1'b1;
                    end
                end
            end

            EX_PM_WAIT: begin
                ret_res      = pm_res;
                ret_sup_wb   = pm_sup_wb;
                ret_efl      = pm_wb_efl_we ? pm_wb_efl : EFLAGS;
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
                ret_efl      = EFLAGS;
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

    // Fast, Timing-Decoupled FLOW_JCC Evaluator (independent of ret_fire / check_segment_access / ret_res!)
    wire        jcc_dec_ecx = (ex_uop.sec_op == SEC_DEC_ECX) ||
                              ((ex_uop.sec_op == SEC_ST_EDI) && rep_active) ||
                              ((ex_uop.op == OP_DEC) && (ex_uop.dst == REG_ECX));
    wire [31:0] jcc_ecx     = jcc_dec_ecx ? ecx_dec_asz_w : gpr[1];
    wire [31:0] jcc_t0      = (ex_state == EX_X87_WAIT) ? (x87_t0_we ? x87_t0_out : t[0]) :
                              ((ex_uop.op == OP_SUB) && (ex_uop.dst == REG_T0)) ? (t[0] - 32'd1) : t[0];
    wire [31:0] jcc_efl     = (ex_state == EX_PM_WAIT) ? (pm_wb_efl_we ? pm_wb_efl : EFLAGS) :
                              ((ex_state == EX_PRI_WR) || (ex_state == EX_SEC_WR) || (ex_state == EX_SEC_WAIT)) ? pri_efl_r :
                              EFLAGS;
    wire        jcc_palt    = (ex_state == EX_PM_WAIT && pm_wb_prot_we) ? pm_wb_palt  : prot_alt;
    wire        jcc_palt2   = (ex_state == EX_PM_WAIT && pm_wb_prot_we) ? pm_wb_palt2 : prot_alt2;
    wire        jcc_irq_ev  = (!single_step && ((intr && jcc_efl[EFL_BIT_IF]) || (nmi_pend_now && !nmi_blocked))) ||
                              dbg_data_trap_hit;
    wire        ret_jcc_taken = eval_ucond_fn(ex_uop.ucond, jcc_efl, pe, pe && jcc_efl[EFL_BIT_VM], cpl,
                                              ex_mar, segs[ZSEG_SS].flags[7], jcc_ecx, jcc_t0,
                                              jcc_palt, jcc_palt2, jcc_irq_ev);

    // Non-memory core retire strobe (decouples segs[0..7], CR0..3, DR0..7, GDTR, IDTR from ex_vipt_seg_fault & ex_vipt_hit!)
    wire ret_fire_nomem =
        ((ex_state == EX_RUN && !x87_need_pre && !cur_is_load_mem && !cur_is_rmw &&
          !cur_is_probe_w && !cur_is_io_mem && !cur_is_only_st) ||
         (ex_state == EX_EXEC_CORE && !cur_is_store_mem)) &&
        !cur_is_multi_ex && !cur_is_latch_wb && !core_fast_fault_c &&
        !ex_has_sec_wr_r;

    // Unified Single-Cone GPR Writeback & Post-Retire Calculations
    // (gpr_cand is 100% decoupled from ret_fire / ex_vipt_hit; ret_fire drives FF CE gpr_we[i]!)
    logic [31:0] gpr_cand [0:7];
    logic        gpr_we   [0:7];
    logic [31:0] ret_efl_final, ret_final_eip;
    logic [10:0] ret_next_uip, ret_next_call_uip;
    logic        ret_need_fl, ret_take_tf, ret_take_db;

    always_comb begin
        logic        cs32, mispred, is_b8, is_b16;
        logic        sec_wb_v, sec_is_gpr, sec_hi8;
        logic [2:0]  sec_gidx;
        logic [5:0]  sec_wb_rc;
        logic [31:0] sec_wb_val, seq_eip;
        logic        pm_gpr_mod  [0:7];
        logic        ret_gpr_mod [0:7];

        for (int i = 0; i < 8; i++) begin
            gpr_cand[i]    = gpr[i];
            pm_gpr_mod[i]  = 1'b0;
            ret_gpr_mod[i] = 1'b0;
        end

        if (ex_state == EX_PM_WAIT) begin
            if (pm_wb_rollback_ptrs) begin
                gpr_cand[4]   = esp0;
                pm_gpr_mod[4] = 1'b1;
                if (!rep_active) begin
                    gpr_cand[6] = esi0; pm_gpr_mod[6] = 1'b1;
                    gpr_cand[7] = edi0; pm_gpr_mod[7] = 1'b1;
                    gpr_cand[1] = ecx0; pm_gpr_mod[1] = 1'b1;
                end
            end
            if (pm_wb_gpr_we) begin
                gpr_cand[pm_wb_gpr_idx]   = pm_wb_gpr_val;
                pm_gpr_mod[pm_wb_gpr_idx] = 1'b1;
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
        end
        decode_reg_dst_fn(sec_wb_rc, is_b8, ex_mar, sec_is_gpr, sec_gidx, sec_hi8);

        if (!(ex_state == EX_PM_WAIT && (pm_wb_rollback_ptrs || pm_wb_gpr_we))) begin
            if (((ex_state == EX_RUN || ex_state == EX_EXEC_CORE) && core_loop_we_ecx_c) ||
                ex_uop.sec_op == SEC_DEC_ECX || (ex_uop.sec_op == SEC_ST_EDI && rep_active)) begin
                gpr_cand[1]    = ecx_dec_asz_w;
                ret_gpr_mod[1] = 1'b1;
            end
            if (ret_sec_push || ex_uop.mem_op == MEM_PUSH ||
                ex_uop.mem_op == MEM_POP || ex_uop.op == OP_LEAVE) begin
                gpr_cand[4]    = fast_ptr_gpr[4];
                ret_gpr_mod[4] = 1'b1;
            end
            if (cur_adv_esi) begin
                gpr_cand[6]    = fast_ptr_gpr[6];
                ret_gpr_mod[6] = 1'b1;
            end
            if (cur_adv_edi || ret_sec_edi) begin
                gpr_cand[7]    = fast_ptr_gpr[7];
                ret_gpr_mod[7] = 1'b1;
            end

            if (sec_wb_v && sec_is_gpr) begin
                if (sec_hi8)     gpr_cand[sec_gidx][15:8] = sec_wb_val[7:0];
                else if (is_b8)  gpr_cand[sec_gidx][7:0]  = sec_wb_val[7:0];
                else if (is_b16) gpr_cand[sec_gidx][15:0] = sec_wb_val[15:0];
                else             gpr_cand[sec_gidx]       = sec_wb_val;
                ret_gpr_mod[sec_gidx] = 1'b1;
            end
            // Direct pure-FF-selected primary, fast-shift, and VIPT pure-load GPR writebacks!
            for (int i = 0; i < 8; i++) begin
                if (!((ex_state == EX_RUN) && (cur_is_load_mem || cur_is_fast_shift)) &&
                    !ret_sup_wb && ex_pri_wb_gmask_r[i]) begin
                    if (ex_dst_hi8_r) gpr_cand[i][15:8] = ret_res[7:0];
                    else if (is_b8)   gpr_cand[i][7:0]  = ret_res[7:0];
                    else if (is_b16)  gpr_cand[i][15:0] = ret_res[15:0];
                    else              gpr_cand[i]       = ret_res;
                    ret_gpr_mod[i] = 1'b1;
                end
                if ((ex_state == EX_RUN) && ex_fsh_gmask_r[i]) begin
                    gpr_cand[i]    = fast_sh_res_c;
                    ret_gpr_mod[i] = 1'b1;
                end
                if ((ex_state == EX_RUN) && ex_pure_load_gmask_r[i]) begin
                    if (ex_dst_hi8_r)          gpr_cand[i][15:8] = vipt_pure_val_c[7:0];
                    else if (ex_sz_r == 2'd0)  gpr_cand[i][7:0]  = vipt_pure_val_c[7:0];
                    else if (ex_sz_r == 2'd1)  gpr_cand[i][15:0] = vipt_pure_val_c[15:0];
                    else                       gpr_cand[i]       = vipt_pure_val_c;
                    ret_gpr_mod[i] = 1'b1;
                end
            end
        end

        for (int i = 0; i < 8; i++) begin
            gpr_we[i]   = pm_gpr_mod[i] || (ret_fire && ret_gpr_mod[i]);
        end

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

        mispred     = ret_br_res ? ((ret_br_tk != ex_pred_taken) || (ret_br_tk && (ret_br_tgt != ex_pred_tgt)))
                                 : ex_pred_taken;
        ret_need_fl = mispred || ret_force_fl || ex_need_cs_flush_r || smc_active_now || branched_this_insn;
        ret_take_tf = trap_armed && !inhibit_tf && !ret_hlt_next;
        ret_take_db = dbg_data_trap_hit && !ret_hlt_next;
    end

    // AGI Hazard & Back-to-Back Chaining Control (uses pre-registered ex_wb_non_ptr_mask_r -> -4ns!)
    wire [7:0] ex_wb_non_ptr_mask = ex_wb_non_ptr_mask_r;
    wire       ex_modifies_esp    = (ex_uop.sec_op == SEC_PUSH) || (ex_uop.mem_op == MEM_PUSH) ||
                                    (ex_uop.mem_op == MEM_POP)  || (ex_uop.op == OP_LEAVE);
    wire [7:0] d2_addr_gmask_in   = d2_is_msrom_in ? 8'd0 : uop_addr_gpr_mask_fn(d2_uop_in, d2_mar);
    wire [7:0] iq_addr_gpr_mask   = skid_valid ? skid_addr_gmask : d2_addr_gmask_in;
    wire       iq_str_ea_hazard   = (ex_adv_esi_r && (iq_uop.addr_mode != ADDR_ESI) && iq_addr_gpr_mask[6]) ||
                                    ((ex_adv_edi_r || ex_uop.sec_op == SEC_ST_EDI) && (iq_uop.addr_mode != ADDR_EDI) && iq_addr_gpr_mask[7]) ||
                                    (ex_modifies_esp && (iq_uop.addr_mode != ADDR_STACK) && iq_addr_gpr_mask[4]);
    wire       iq_agi_hazard      = ((ex_wb_non_ptr_mask & iq_addr_gpr_mask) != 8'd0) || iq_str_ea_hazard ||
                                    ((ex_uop.op == OP_FLAGS_CTL) && (ex_adv_esi_r || ex_adv_edi_r));

    wire       cur_is_br_op        = ex_is_br_op_r;
    wire       ex_writes_tmpa      = (ex_uop.dst == REG_TMPA);
    wire       cur_modifies_seg    = ex_seg_or_sys_op_r || cur_is_br_op;
    wire       br_rel_pred_hit     = ex_pred_taken &&
                                     ((!rel_br_fault && (rel_br_tgt == ex_pred_tgt) &&
                                       ((ex_uop.op == OP_JMP_REL) || (ex_uop.op == OP_CALL_REL) ||
                                        ((ex_uop.op == OP_JCC_REL) && ex_mar_cc_true))) ||
                                      ((ex_state == EX_EXEC_CORE) && (ex_uop.op == OP_RET_NEAR) &&
                                       !ret_br_fault_w && (ret_br_tgt_w == ex_pred_tgt)));
    wire       cur_blocks_chain    = ex_seg_or_sys_op_r ||
                                     (cur_is_br_op && !((ex_uop.op == OP_JCC_REL && !ex_mar_cc_true && !ex_pred_taken) ||
                                                        br_rel_pred_hit));

    // Next MSROM uop candidate (uc_q_a = next_uaddr / call_uip; uc_q_b = cur_uip + 1)
    z486_uop_t ms_uop_a, ms_uop_b, ms_next_uop;
    assign ms_uop_a    = z486_uop_t'(uc_q_a);
    assign ms_uop_b    = z486_uop_t'(uc_q_b);
    wire [7:0] ms_a_amask    = uop_addr_gpr_mask_fn(ms_uop_a, ex_mar);
    wire       ms_str_ea_haz = (ex_adv_esi_r && (ms_uop_a.addr_mode != ADDR_ESI) && ms_a_amask[6]) ||
                               ((ex_adv_edi_r || ex_uop.sec_op == SEC_ST_EDI) && (ms_uop_a.addr_mode != ADDR_EDI) && ms_a_amask[7]) ||
                               (ex_modifies_esp && (ms_uop_a.addr_mode != ADDR_STACK) && ms_a_amask[4]);
    wire       ms_a_hazard   = ((ex_wb_non_ptr_mask & ms_a_amask) != 8'd0) || ms_str_ea_haz ||
                               (ex_writes_tmpa && (ms_uop_a.addr_mode == ADDR_TMPA)) ||
                               cur_modifies_seg;
    wire       ms_sel_b      = (ex_uop.flow_op == FLOW_JCC) && !ret_jcc_taken;
    assign ms_next_uop       = ms_sel_b ? ms_uop_b : ms_uop_a;
    // Allow 1-cycle/iter REP STOS/MOVS/LODS streaming (UCOND_REP_CONT, pure ECX!=0) while
    // keeping ALU -> ZF -> ret_jcc_taken 100% decoupled from ms_can_stream / ex_state!
    wire       jcc_rep_cont_ok = (ex_uop.ucond == UCOND_REP_CONT) &&
                                 ((ex_mar.asz32 ? jcc_ecx : {16'd0, jcc_ecx[15:0]}) != 32'd0) &&
                                 !((!single_step && ((intr && EFLAGS[EFL_BIT_IF]) || (nmi_pend_now && !nmi_blocked))) || dbg_data_trap_hit);
    wire       ms_can_stream   = ((ex_uop.flow_op != FLOW_JCC) || jcc_rep_cont_ok) && !cur_modifies_seg &&
                                 (!uop_has_mem_addr_fn(ms_uop_a) || !ms_a_hazard);

    // ONE Single Shared Candidate Address & Operand Predecode Calculator
    // Pure registered use_ms_cand_r eliminates ex_state[0] -> Mux313 (3.5 ns) before calc_uop_addr_fn!
    wire        use_ms_cand  = use_ms_cand_r;
    z486_uop_t    cand_uop_in;
    z486_mar_t    cand_mar_in;
    z486_ea_ctl_t cand_ea_ctl;
    assign      cand_uop_in  = use_ms_cand ? ms_uop_a  : iq_uop;
    assign      cand_mar_in  = use_ms_cand ? ex_mar    : iq_mar;
    assign      cand_ea_ctl  = use_ms_cand ? ex_ea_ctl : (skid_valid ? skid_ea_ctl : d2_ea_ctl_in);
    logic        cand_slin;
    logic [2:0]  cand_sidx;
    logic [31:0] cand_off, cand_lin;
    logic        cand_aesi, cand_aedi;
    logic [6:0]  cand_bits;
    logic [1:0]  cand_sz, cand_sa_sz;
    logic [3:0]  cand_bytes, cand_vipt_bytes;
    logic [5:0]  cand_sb_code;
    wire         cand_is_x87_prep_st = (cand_uop_in.op == OP_X87_DISPATCH) && (cand_uop_in.imm15 == X87_PREP_STORE);
    wire [10:0]  cand_fop_w          = {cand_mar_in.opcode[2:0], cand_mar_in.modrm};
    wire [3:0]   cand_x87_prep_sb    = (cand_fop_w[10:8] == 3'd7 && (cand_fop_w[5:3] == 3'd2 || cand_fop_w[5:3] == 3'd3)) ? 4'd2 :
                                       (cand_fop_w[10:8] == 3'd1 || (cand_fop_w[10:8] == 3'd3 && cand_fop_w[5:3] != 3'd7)) ? 4'd4 : 4'd8;
    wire [7:0]   cand_wb_non_ptr_mask = uop_wb_non_ptr_mask_fn(cand_uop_in, cand_mar_in);
    wire         cand_is_latch_wb     = uop_is_latch_wb_fn(cand_uop_in);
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
                                         cand_uop_in.mem_op == MEM_LOAD_ZEXT16|| cand_uop_in.mem_op == MEM_LOAD_SEXT16) &&
                                        (cand_uop_in.dst < 6'd20) &&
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
    wire         cand_seg_or_sys_op   = (cand_uop_in.op == OP_SEG_LOAD_RM) || cand_is_pm_op ||
                                        (cand_uop_in.op == OP_FLAGS_CTL)   || (cand_uop_in.op == OP_SYS_OP) ||
                                        (cand_uop_in.op == OP_EVENT_OP)    || (cand_uop_in.op == OP_BOUND);
    logic        cand_sa_gpr, cand_sa_hi8, cand_sb_gpr, cand_sb_hi8, cand_dst_gpr, cand_dst_hi8;
    logic [2:0]  cand_sa_idx, cand_sa_sel, cand_sa_sub, cand_sb_idx, cand_sb_sub, cand_dst_idx;
    logic [1:0]  cand_wb_sz, cand_sb_sel, cand_fsh_hi_sel, cand_fsh_lo_sel;
    logic        cand_is_fast_shxd, cand_is_fast_shift, cand_is_eu2_op, cand_is_multi_ex;
    logic        cand_fsh_shxd, cand_fsh_rot, cand_fsh_right, cand_fsh_sar, cand_fsh_use_cl;
    logic [4:0]  cand_fsh_imm_cnt;

    always_comb begin
        calc_uop_addr_fn(cand_uop_in, cand_mar_in, cand_ea_ctl, cand_ptr_gpr, gpr, segs, fast_ptr_tmpa,
                         ss_base_plus_sp_w, cand_sp_delta_w,
                         cand_slin, cand_sidx, cand_off, cand_lin, cand_aesi, cand_aedi);

        cand_bits    = resolve_bits_fn(cand_mar_in, segs[ZSEG_SS].flags[7], cand_uop_in.sz_mode);
        cand_sz      = (cand_bits == 7'd8)  ? 2'd0 :
                       (cand_bits == 7'd16) ? 2'd1 :
                       (cand_bits == 7'd32) ? 2'd2 : 2'd3;
        if (cand_is_aam_op ||
            ((cand_sz == 2'd0) && (cand_uop_in.op == OP_MUL || cand_uop_in.op == OP_IMUL ||
                                   cand_uop_in.op == OP_DIV || cand_uop_in.op == OP_IDIV))) begin
            cand_wb_sz = 2'd1;
        end else begin
            cand_wb_sz = cand_sz;
        end
        cand_bytes      = bits_to_bytes_fn(cand_bits);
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

        cand_is_fast_shxd  = cand_sa_gpr && cand_sb_gpr && (cand_sz == 2'd2) && !cand_is_load_mem && !cand_is_store_mem &&
                             ((cand_uop_in.op == OP_SHLD) || (cand_uop_in.op == OP_SHRD));
        cand_is_fast_shift = cand_is_fast_shxd ||
                             (cand_sa_gpr && (cand_sz == 2'd2) && !cand_is_load_mem && !cand_is_store_mem &&
                              (cand_uop_in.op == OP_SHIFT_MAR) && (cand_mar_in.reg_f[2] || !cand_mar_in.reg_f[1]) &&
                              (cand_uop_in.flag_ctl == FLG_SHIFT));
        cand_is_eu2_op     = !cand_is_fast_shift && (
                             (cand_uop_in.op == OP_SHIFT_MAR) || (cand_uop_in.op == OP_SHL)  ||
                             (cand_uop_in.op == OP_SHR)       || (cand_uop_in.op == OP_SAR)  ||
                             (cand_uop_in.op == OP_SHLD)      || (cand_uop_in.op == OP_SHRD) ||
                             (cand_uop_in.op == OP_MUL)       || (cand_uop_in.op == OP_IMUL) ||
                             (cand_uop_in.op == OP_DIV)       || (cand_uop_in.op == OP_IDIV));
        cand_is_multi_ex   = cand_is_eu2_op || cand_is_x87_op || cand_is_pm_op || cand_is_aam_op || cand_is_wbinvd;

        cand_fsh_shxd    = (cand_uop_in.op == OP_SHLD) || (cand_uop_in.op == OP_SHRD);
        cand_fsh_rot     = !cand_fsh_shxd && !cand_mar_in.reg_f[2];
        cand_fsh_right   = cand_fsh_shxd ? (cand_uop_in.op == OP_SHRD) : cand_mar_in.reg_f[0];
        cand_fsh_sar     = !cand_fsh_shxd && (cand_mar_in.reg_f == 3'd7);
        cand_fsh_use_cl  = cand_fsh_shxd ? cand_mar_in.opcode[0]
                                         : !((cand_sb_code == REG_IMM_MAR) || (cand_sb_code == REG_IMM_UOP));
        cand_fsh_imm_cnt = (cand_fsh_shxd || (cand_sb_code == REG_IMM_MAR))
                         ? cand_mar_in.imm[4:0] : cand_uop_in.imm15[4:0];
        if (!cand_fsh_right) begin
            cand_fsh_hi_sel = 2'd0;
            cand_fsh_lo_sel = cand_fsh_shxd ? 2'd1 : (cand_fsh_rot ? 2'd0 : 2'd2);
        end else begin
            cand_fsh_hi_sel = cand_fsh_shxd ? 2'd1 : (cand_fsh_rot ? 2'd0 : (cand_fsh_sar ? 2'd2 : 2'd3));
            cand_fsh_lo_sel = 2'd0;
        end
    end

    wire boundary_nmi = !single_step && nmi_pend_now && !nmi_blocked;
    wire boundary_irq = !single_step && intr && EFLAGS[EFL_BIT_IF] && !inhibit_irq;
    wire boundary_int = boundary_nmi || boundary_irq;

    // Safe back-to-back D2 -> EX_RUN chaining condition (100% decoupled from ALU / branch / read_src_a cones!)
    logic chain_ret_fire;
    always_comb begin
        chain_ret_fire = 1'b0;
        case (ex_state)
            EX_RUN: begin
                if (x87_fast_reg_fire) begin
                    chain_ret_fire = 1'b1;
                end else if (!x87_need_pre) begin
                    if (cur_is_load_mem) begin
                        chain_ret_fire = !ex_vipt_seg_fault && ex_vipt_hit && cur_is_pure_load;
                    end else if (!cur_is_rmw && !cur_is_probe_w && !cur_is_io_mem && !cur_is_multi_ex &&
                                 !cur_is_latch_wb && !ex_has_sec_wr_r) begin
                        chain_ret_fire = !cur_is_only_st || (!ex_vipt_seg_fault && ex_vipt_hit);
                    end
                end
            end
            EX_AUTH_RD:   chain_ret_fire = mmu_auth_done && !mmu_auth_fault && cur_is_pure_load;
            EX_EXEC_CORE: begin
                if (x87_fast_m32_fire) begin
                    chain_ret_fire = 1'b1;
                end else if (!cur_is_multi_ex && !cur_is_latch_wb && !ex_has_sec_wr_r) begin
                    chain_ret_fire = !cur_is_store_mem || (!ex_vipt_seg_fault && ex_vipt_hit);
                end
            end
            EX_AAM_DIV:   chain_ret_fire = (aam_cnt == 4'd0);
            EX_SIDE_WAIT: chain_ret_fire = eu2_done && !eu2_div_fault && !cur_is_store_mem;
            EX_X87_WAIT:  chain_ret_fire = x87_done && !x87_irq_abort && !x87_fault && !(cur_is_store_mem && !x87_sup_mem_wr);
            EX_PRI_WR:    chain_ret_fire = !pri_fault_r && (!cur_is_store_mem || (!ex_vipt_seg_fault && ex_vipt_hit)) &&
                                           !ex_has_sec_wr_r;
            EX_SEC_WR:    chain_ret_fire = !ex_vipt_seg_fault && ex_vipt_hit;
            EX_SEC_WAIT:  chain_ret_fire = mmu_auth_done && !mmu_auth_fault &&
                                           !(!ex_sec_is_second_r && ex_has_sec_wr_r);
            default: ;
        endcase
    end

    wire chain_env_ok    = !ex_flush_v_r && !halted && !throttle_hold && !single_step &&
                           !EFLAGS[EFL_BIT_TF] && !inhibit_irq && !inhibit_tf && !nmi_pend_now &&
                           !(intr && EFLAGS[EFL_BIT_IF]) && !smc_pending_r && !smc_chain_guard &&
                           (!ex_pred_taken || br_rel_pred_hit) && !ex_need_cs_flush_r && !branched_this_insn &&
                           !(trap_armed && !inhibit_tf) && !dbg_data_trap_hit;
    wire ex_can_chain_d2 = chain_ret_fire && ex_uop.uop_end && chain_env_ok &&
                           !cur_blocks_chain && !iq_agi_hazard && !iq_non_bp_fault && !dr7_any_en_now &&
                           (ex_uop.sec_op != SEC_XCHG_REG);

    wire idle_can_take     = (ex_state == EX_IDLE) && !ex_flush_v_r && !halted &&
                             !throttle_hold && !(single_step && dbg_first_done) && !boundary_int &&
                             bp_chk_ok;
    wire d2_can_take       = idle_can_take || ex_can_chain_d2;
    wire can_accept_d2_ctl /* synthesis keep */ = d2_can_take && iq_valid;
    wire can_accept_d2     /* synthesis keep */ = d2_can_take && iq_valid;

    // Speculative Stage-1 VIPT Preread Mux (strictly driven by registered state — NO ex_vipt_hit loop!)
    wire ex_replay_vipt   = (ex_state == EX_RUN) && (cur_is_load_mem || cur_is_rmw) &&
                            !vipt_probe_match_w && !ex_vipt_launched;
    wire ex_might_end_now = (ex_state != EX_IDLE) && (ex_state != EX_MSROM_LAT) && (ex_state != EX_MSROM_ADDR) &&
                            ex_uop.uop_end && chain_env_ok && !cur_blocks_chain && !iq_agi_hazard;
    wire ex_msrom_mid_now = (ex_state != EX_IDLE) && (ex_state != EX_MSROM_LAT) && (ex_state != EX_MSROM_ADDR) &&
                            !ex_uop.uop_end && !ms_a_hazard;

    always_comb begin
        d2_vipt_preread = 1'b0;
        d2_vipt_lin     = cand_lin;
        if (ex_replay_vipt) begin
            d2_vipt_preread = 1'b1;
            d2_vipt_lin     = cur_mem_lin;
        end else if ((ex_state == EX_RUN || ex_state == EX_EXEC_CORE) && cur_is_latch_wb && cur_is_store_mem) begin
            d2_vipt_preread = 1'b1;
            d2_vipt_lin     = cur_mem_lin;
        end else if (ex_state == EX_MSROM_LAT) begin
            d2_vipt_preread = uop_uses_vipt_fn(ms_uop_a);
        end else if (ex_msrom_mid_now && uop_uses_vipt_fn(ms_uop_a)) begin
            d2_vipt_preread = 1'b1;
        end else if (!use_ms_cand && (idle_can_take || ex_might_end_now) && iq_valid &&
                     !iq_is_msrom && uop_uses_vipt_fn(iq_uop)) begin
            d2_vipt_preread = 1'b1;
        end
    end

    // Registered-Only Dual-Port MSROM Address Mux (decoupled from ret_fire / can_accept_d2_ctl / eval_ucond_fn!)
    wire [8:0] stream_next_uip  = (ex_uop.flow_op == FLOW_RET) ? call_uip[8:0] : ex_uop.next_uaddr[8:0];
    wire       ms_can_stream_ce = !cur_modifies_seg && (!uop_has_mem_addr_fn(ms_uop_a) || !ms_a_hazard);
    always_comb begin
        if (ex_state == EX_MSROM_ADDR) begin
            uc_addr_a = cur_uip[8:0];
            uc_addr_b = 9'd0;
            uc_ce_a   = 1'b1;
            uc_ce_b   = 1'b0;
        end else if (ex_state == EX_MSROM_LAT) begin
            uc_addr_a = (ms_uop_a.flow_op == FLOW_RET) ? call_uip[8:0] : ms_uop_a.next_uaddr[8:0];
            uc_addr_b = cur_uip[8:0] + 9'd1;
            uc_ce_a   = 1'b1;
            uc_ce_b   = 1'b1;
        end else if ((ex_state != EX_IDLE) && !ex_uop.uop_end) begin
            uc_addr_a = (ms_uop_a.flow_op == FLOW_RET) ? ret_next_call_uip[8:0]
                                                       : ms_uop_a.next_uaddr[8:0];
            uc_addr_b = stream_next_uip + 9'd1;
            uc_ce_a   = ret_fire && ms_can_stream_ce;
            uc_ce_b   = ret_fire && ms_can_stream_ce;
        end else begin
            uc_addr_a = iq_msrom_entry[8:0];
            uc_addr_b = 9'd0;
            uc_ce_a   = can_accept_d2_ctl && !iq_non_bp_fault && iq_is_msrom;
            uc_ce_b   = 1'b0;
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
            ex_state         <= EX_PM_WAIT;
            exc_notify_valid <= 1'b1;
            exc_notify_vec   <= vec;
            dpi_uop_faulted  <= 1'b1;
            dpi_uop_fvec     <= vec;
        end
    endtask

    // =========================================================================
    // Main Sequential Execution & Pipeline Control FSM
    // =========================================================================
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            for (int i = 0; i < 8; i++) gpr[i] <= 32'd0;
            gpr[2]         <= 32'h0000_0303;
            EIP            <= 32'h0000_FFF0;
            EFLAGS         <= EFL_FIXED;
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
            fault_err_r    <= 16'd0;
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
            ex_bits_base_r     <= 7'd32;
            ex_sz_r            <= 2'd2;
            ex_wb_sz_r         <= 2'd2;
            ex_sa_sz_r         <= 2'd2;
            ex_sa_gpr_r        <= 1'b0;
            ex_sa_hi8_r        <= 1'b0;
            ex_sa_idx_r        <= 3'd0;
            ex_sa_sidx_r       <= 3'd0;
            ex_sa_sel_r        <= 3'd2;
            ex_sa_sub_r        <= 3'd0;
            ex_sb_gpr_r        <= 1'b0;
            ex_sb_hi8_r        <= 1'b0;
            ex_sb_idx_r        <= 3'd0;
            ex_sb_sel_r        <= 2'd1;
            ex_sb_sub_r        <= 3'd0;
            ex_bytes_r           <= 4'd4;
            ex_vipt_bytes_r      <= 4'd4;
            ex_is_x87_prep_st_r  <= 1'b0;
            ex_wb_non_ptr_mask_r <= 8'd0;
            ex_is_latch_wb_r     <= 1'b0;
            ex_is_fast_shift_r   <= 1'b0;
            ex_is_eu2_op_r       <= 1'b0;
            ex_is_pm_op_r        <= 1'b0;
            ex_is_multi_ex_r     <= 1'b0;
            ex_has_sec_wr_r      <= 1'b0;
            ex_is_br_op_r        <= 1'b0;
            ex_seg_or_sys_op_r   <= 1'b0;
            ex_fsh_use_cl_r      <= 1'b0;
            ex_fsh_right_r       <= 1'b0;
            ex_fsh_rot_r         <= 1'b0;
            ex_fsh_shxd_r        <= 1'b0;
            ex_fsh_sar_r         <= 1'b0;
            ex_fsh_imm_cnt_r     <= 5'd0;
            ex_fsh_hi_sel_r      <= 2'd0;
            ex_fsh_lo_sel_r      <= 2'd0;
            ex_fsh_gmask_r       <= 8'd0;
            ex_pri_wb_gmask_r    <= 8'd0;
            ex_eff_op_r        <= OP_NOP;
            ex_alu_is_sub_r    <= 1'b0;
            ex_alu_use_cf_r    <= 1'b0;
            ex_is_cmpxchg_r    <= 1'b0;
            ex_in_msrom        <= 1'b0;
            ex_first_uop       <= 1'b0;
            cur_uip            <= 11'd0;
            call_uip           <= 11'd0;
            ex_pred_taken      <= 1'b0;
            ex_pred_ctr        <= 2'd1;
            ex_pred_tgt        <= 32'd0;
            ex_vipt_launched   <= 1'b0;
            ex_vipt_match_r    <= 1'b0;
            use_ms_cand_r      <= 1'b0;
            ex_mem_off_r       <= 32'd0;
            ex_mem_lin_r       <= 32'd0;
            ex_eff_seg_r       <= 3'd0;
            ex_vipt_seg_r      <= 3'd0;
            ex_vipt_ssel_hi_r  <= 14'd0;
            ex_vipt_sflags_r   <= 16'd0;
            ex_vipt_slim_raw_r <= 20'h0FFFF;
            ex_vipt_end_off_r  <= 33'd0;
            ex_is_load_mem_r     <= 1'b0;
            ex_is_pure_load_r    <= 1'b0;
            ex_pure_load_gmask_r <= 8'd0;
            ex_dst_hi8_r         <= 1'b0;
            ex_load_fmt_r        <= 3'd0;
            ex_seg_lin_r       <= 1'b0;
            ex_adv_esi_r       <= 1'b0;
            ex_adv_edi_r       <= 1'b0;
            mem_val_r          <= 32'd0;
            pri_res_r          <= 32'd0;
            pri_store_r        <= 32'd0;
            pri_sup_wb_r       <= 1'b0;
            pri_br_res_r       <= 1'b0;
            pri_br_taken_r     <= 1'b0;
            pri_br_tgt_r       <= 32'd0;
            pri_efl_r          <= EFL_FIXED;
            pri_br_ind_r       <= 1'b0;
            pri_force_flush_r  <= 1'b0;
            pri_halted_next_r  <= 1'b0;
            pri_cmpxchg_eax_r  <= 1'b0;
            pri_fault_r        <= 1'b0;
            pri_fherr_r        <= 1'b0;
            pri_fvec_r         <= 8'd0;
            bp_chk_done_r      <= 1'b0;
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
            skid_macro_eip     <= 32'd0;
            skid_fetch_fkind   <= 2'd0;
            skid_fetch_pflin   <= 32'd0;
            skid_fetch_pfcode  <= 3'd0;
            skid_pred_taken    <= 1'b0;
            skid_pred_ctr      <= 2'd1;
            skid_pred_tgt      <= 32'd0;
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
            ex_flush_eip_r     <= 32'h0000_FFF0;
            ex_br_v_r          <= 1'b0;
            ex_br_tk_r         <= 1'b0;
            ex_br_ind_r        <= 1'b0;
            ex_br_ctr_r        <= 2'd1;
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
            logic do_dispatch_non_retire;
            logic load_cand_ex, load_sec_vipt;
            logic [3:0] auth_mode;
            logic [2:0] pri_mode;
            do_dispatch_non_retire = 1'b0;
            load_cand_ex           = 1'b0;
            load_sec_vipt          = 1'b0;
            auth_mode              = 4'd0;
            pri_mode               = 3'd0;

            x87_start_r      <= 1'b0;
            pm_suop_r        <= 1'b0;
            pm_sexc_r        <= 1'b0;
            pm_sirq_r        <= 1'b0;
            ex_flush_v_r     <= 1'b0;
            ex_flush_wd_r    <= 1'b0;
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
            if (smc_hit) smc_pending_r <= 1'b1;
            if (mmu_auth_cr2_we) CR2 <= mmu_auth_cr2_val;
            dr7_any_en_r <= (DR7[7:0] != 8'd0);

            // 1-Entry Fall-Through D2 Skid Queue Update (data loads without d2_can_take CE cone!)
            if (ex_flush_v_r) begin
                skid_valid    <= 1'b0;
                bp_chk_done_r <= 1'b0;
            end else if (!skid_valid) begin
                if (d2_valid) begin
                    skid_mar          <= d2_mar;
                    skid_ea_ctl       <= d2_ea_ctl_in;
                    skid_macro_eip    <= d2_macro_eip;
                    skid_fetch_fkind  <= d2_fetch_fkind;
                    skid_fetch_pflin  <= d2_fetch_pflin;
                    skid_fetch_pfcode <= d2_fetch_pfcode;
                    skid_pred_taken   <= d2_pred_taken;
                    skid_pred_ctr     <= d2_pred_ctr;
                    skid_pred_tgt     <= d2_pred_tgt;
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

            // Single unified GPR update port (dedicated per-GPR clock enable!)
            for (int i = 0; i < 8; i++) begin
                if (gpr_we[i]) gpr[i] <= gpr_cand[i];
            end

            // Apply PM engine atomic writebacks whenever EX_PM_WAIT is active
            if (ex_state == EX_PM_WAIT) begin
                if (pm_wb_cpl_we)  cpl    <= pm_wb_cpl;
                if (pm_wb_eip_we)  EIP    <= pm_wb_eip;
                if (pm_wb_efl_we)  EFLAGS <= pm_wb_efl;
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
                        // Allow 1 cycle for flush to clear D1/D2
                    end else if (boundary_nmi) begin
                        bp_chk_done_r    <= 1'b0;
                        halted           <= 1'b0;
                        nmi_latched      <= 1'b0;
                        nmi_blocked      <= 1'b1;
                        macro_eip        <= EIP;
                        esp0             <= gpr[4];
                        pm_sirq_r        <= 1'b1;
                        pm_ivec_r        <= 8'd2;
                        pm_wait_mode_r   <= 2'd3;
                        irq_notify_valid <= 1'b1;
                        irq_notify_vec   <= 8'd2;
                        ex_state         <= EX_PM_WAIT;
                    end else if (boundary_irq) begin
                        bp_chk_done_r   <= 1'b0;
                        halted          <= 1'b0;
                        macro_eip       <= EIP;
                        esp0            <= gpr[4];
                        auth_mode       = 4'd1;
                        ex_state        <= EX_INTA_WAIT;
                    end else if (can_accept_d2_ctl) begin
                        bp_chk_done_r      <= 1'b0;
                        macro_eip          <= iq_macro_eip;
                        EIP                <= iq_macro_eip;
                        esp0               <= gpr[4];
                        esi0               <= gpr[6];
                        edi0               <= gpr[7];
                        ecx0               <= gpr[1];
                        trap_armed         <= EFLAGS[EFL_BIT_TF] && !inhibit_tf;
                        inhibit_irq        <= 1'b0;
                        inhibit_tf         <= 1'b0;
                        branched_this_insn <= 1'b0;
                        rep_active         <= 1'b0;
                        ex_need_cs_flush_r <= 1'b0;
                        dbg_dclr_r         <= 1'b1;
                        ex_mar             <= iq_mar;
                        ex_ea_ctl          <= iq_ea_ctl;
                        ex_pred_taken      <= iq_pred_taken;
                        ex_pred_ctr        <= iq_pred_ctr;
                        ex_pred_tgt        <= iq_pred_tgt;
                        i_issue            <= 1'b1;

                        if (iq_any_fault) begin
                            if (iq_bp_fault) begin
                                DR6                <= DR6 | {28'd0, iq_bp_hit_m};
                                EFLAGS[EFL_BIT_RF] <= 1'b1;
                            end
                            if (iq_fault_cr2_we) CR2 <= iq_fault_cr2_val;
                            start_fault_task(iq_fault_vec, iq_fault_herr, iq_fault_err);
                        end else begin
                            if ((iq_disp_attr & DISP_FLAG_INHIBIT) != 6'd0) begin
                                inhibit_irq <= 1'b1;
                                inhibit_tf  <= 1'b1;
                            end
                            if (iq_is_msrom) begin
                                rep_active    <= iq_is_rep_str;
                                ex_in_msrom   <= 1'b1;
                                ex_first_uop  <= 1'b1;
                                cur_uip       <= iq_msrom_entry;
                                use_ms_cand_r <= 1'b1;
                                ex_state      <= EX_MSROM_LAT;
                            end else begin
                                ex_in_msrom      <= 1'b0;
                                ex_first_uop     <= 1'b1;
                                ex_vipt_launched <= 1'b0;
                                ex_vipt_match_r  <= d2_vipt_preread;
                                use_ms_cand_r    <= !iq_uop.uop_end;
                                cur_uip          <= 11'd0;
                                ex_uop           <= iq_uop;
                                load_cand_ex     = 1'b1;
                                ex_state         <= EX_RUN;
                            end
                        end
                    end else if (!ex_flush_v_r && !halted && !throttle_hold &&
                                 !(single_step && dbg_first_done) && !boundary_int &&
                                 iq_valid && bp_chk_req && !bp_chk_done_r) begin
                        bp_chk_lin_r  <= segs[ZSEG_CS].base + iq_macro_eip;
                        bp_chk_done_r <= 1'b1;
                    end
                end

                EX_MSROM_ADDR: begin
                    use_ms_cand_r <= 1'b1;
                    ex_state      <= EX_MSROM_LAT;
                end

                EX_MSROM_LAT: begin
                    if (ex_first_uop) begin
                        esp0 <= gpr[4];
                        esi0 <= gpr[6];
                        edi0 <= gpr[7];
                        ecx0 <= gpr[1];
                    end
                    ex_vipt_launched <= 1'b0;
                    ex_vipt_match_r  <= d2_vipt_preread;
                    use_ms_cand_r    <= !ms_uop_a.uop_end;
                    ex_uop           <= ms_uop_a;
                    load_cand_ex     = 1'b1;
                    ex_state         <= EX_RUN;
                end

                EX_RUN: begin
                    if (ex_first_uop) begin
                        i_first      <= 1'b1;
                        ex_first_uop <= 1'b0;
                        esp0         <= gpr[4];
                        esi0         <= gpr[6];
                        edi0         <= gpr[7];
                        ecx0         <= gpr[1];
                    end

                    if (x87_need_pre && x87_pre_noop_skip) begin
                        logic [31:0] ne_n;
                        ne_n = cur_cs32_now ? cur_next_eip_raw : {16'd0, cur_next_eip_raw[15:0]};
                        EIP                <= ne_n;
                        EFLAGS[EFL_BIT_RF] <= 1'b0;
                        dbg_first_done     <= 1'b1;
                        debug_ip           <= ne_n;
                        dpi_uop_valid      <= 1'b1;
                        dpi_uop_uip        <= cur_uip;
                        dpi_uop_end        <= 1'b1;
                        dpi_insn_valid     <= 1'b1;
                        use_ms_cand_r      <= 1'b0;
                        ex_state           <= EX_IDLE;
                    end else if (x87_need_pre && x87_pre_fault) begin
                        start_fault0_task(x87_pre_vec, 1'b0);
                    end else if (x87_need_pre && x87_pre_irq_abort) begin
                        EIP            <= macro_eip;
                        ex_flush_v_r   <= 1'b1;
                        ex_flush_eip_r <= macro_eip;
                        use_ms_cand_r  <= 1'b0;
                        ex_state       <= EX_IDLE;
                    end else if (x87_need_pre && !x87_pre_ready) begin
                        // Hold in EX_RUN until x87 settles
                    end else if (cur_is_load_mem) begin
                        if (ex_vipt_seg_fault) begin
                            start_fault_task(ex_vipt_seg_vec, ex_vipt_seg_herr, ex_vipt_seg_err);
                        end else if (ex_replay_vipt) begin
                            ex_vipt_launched <= 1'b1;
                            ex_vipt_match_r  <= 1'b1;
                        end else if (ex_vipt_hit) begin
                            if (cur_is_pure_load) begin
                                // 1-cycle pure load retires via unified ret_fire commit block
                            end else if (cur_is_load_to_sec) begin
                                pri_mode      = 3'd1;
                                load_sec_vipt = 1'b1;
                                ex_state      <= EX_SEC_WR;
                            end else begin
                                mem_val_r <= fmt_mem_val_fn(ex_vipt_rdata, ex_uop.mem_op, ex_sz_r);
                                ex_state  <= EX_EXEC_CORE;
                            end
                        end else begin
                            auth_mode = 4'd2;
                            ex_state  <= EX_AUTH_RD;
                        end
                    end else if (cur_is_rmw) begin
                        if (ex_vipt_seg_fault) begin
                            start_fault_task(ex_vipt_seg_vec, ex_vipt_seg_herr, ex_vipt_seg_err);
                        end else if (ex_replay_vipt) begin
                            ex_vipt_launched <= 1'b1;
                            ex_vipt_match_r  <= 1'b1;
                        end else if (ex_vipt_hit) begin
                            mem_val_r <= ex_vipt_rdata;
                            ex_state  <= EX_EXEC_CORE;
                        end else begin
                            auth_mode = 4'd3;
                            ex_state  <= EX_RMW_PROBE;
                        end
                    end else if (cur_is_probe_w) begin
                        auth_mode = 4'd3;
                        ex_state  <= EX_AUTH_RD;
                    end else if (cur_is_io_mem) begin
                        auth_mode = 4'd4;
                        ex_state  <= EX_AUTH_RD;
                    end else if (ret_fire) begin
                        // Fast-path retire handled in unified ret_fire commit block
                    end else begin
                        do_dispatch_non_retire = 1'b1;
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
                            start_fault_task(mmu_auth_fvec, mmu_auth_fherr, mmu_auth_ferr);
                        end else if (!cur_is_pure_load) begin
                            mem_val_r <= fmt_mem_val_fn(mmu_auth_rdata64[31:0], ex_uop.mem_op, ex_sz_r);
                            if (ex_uop.mem_op == MEM_IO_RD) begin
                                ex_sa_gpr_r  <= 1'b0;
                                ex_sa_sel_r  <= 3'd1;
                                ex_uop.src_a <= REG_MEM_VAL;
                            end
                            ex_state  <= EX_EXEC_CORE;
                        end
                    end
                end

                EX_EXEC_CORE: begin
                    if (!ret_fire) begin
                        do_dispatch_non_retire = 1'b1;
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
                            start_fault0_task(8'd0, 1'b0);
                        end else begin
                            if (eu2_t0_we) t[0] <= eu2_t0_out;
                            if (cur_is_store_mem) begin
                                pri_mode = 3'd2;
                                ex_state <= EX_PRI_WR;
                            end
                        end
                    end
                end

                EX_X87_WAIT: begin
                    if (x87_done) begin
                        if (x87_irq_abort) begin
                            EIP            <= macro_eip;
                            ex_flush_v_r   <= 1'b1;
                            ex_flush_eip_r <= macro_eip;
                            use_ms_cand_r  <= 1'b0;
                            ex_state       <= EX_IDLE;
                        end else if (x87_fault) begin
                            start_fault0_task(x87_fvec, 1'b0);
                        end else begin
                            if (x87_t0_we) t[0] <= x87_t0_out;
                            if (x87_t123_we) begin
                                t[1] <= x87_t1_out;
                                t[2] <= x87_t2_out;
                                t[3] <= x87_t3_out;
                            end
                            if (cur_is_store_mem && !x87_sup_mem_wr) begin
                                pri_mode = 3'd3;
                                ex_state <= EX_PRI_WR;
                            end
                        end
                    end
                end

                EX_PRI_WR: begin
                    if (pri_fault_r) begin
                        start_fault0_task(pri_fvec_r, pri_fherr_r);
                    end else if (!cur_is_store_mem) begin
                        if (ex_uop.sec_op == SEC_PUSH || ex_uop.sec_op == SEC_ST_EDI) begin
                            load_sec_vipt = 1'b1;
                            ex_state      <= EX_SEC_WR;
                        end
                    end else if (ex_vipt_seg_fault) begin
                        start_fault_task(ex_vipt_seg_vec, ex_vipt_seg_herr, ex_vipt_seg_err);
                    end else if (ex_vipt_hit) begin
                        if (ex_uop.sec_op == SEC_PUSH || ex_uop.sec_op == SEC_ST_EDI) begin
                            load_sec_vipt = 1'b1;
                            ex_state      <= EX_SEC_WR;
                        end
                    end else begin
                        auth_mode          = 4'd6;
                        ex_sec_is_second_r <= 1'b0;
                        ex_state           <= EX_SEC_WAIT;
                    end
                end

                EX_SEC_WR: begin
                    if (ex_vipt_seg_fault) begin
                        start_fault_task(ex_vipt_seg_vec, ex_vipt_seg_herr, ex_vipt_seg_err);
                    end else if (!ex_vipt_hit) begin
                        auth_mode          = 4'd7;
                        ex_sec_is_second_r <= 1'b1;
                        ex_state           <= EX_SEC_WAIT;
                    end
                end

                EX_SEC_WAIT: begin
                    if (mmu_auth_done) begin
                        ex_auth_req_r <= 1'b0;
                        if (mmu_auth_fault) begin
                            start_fault_task(mmu_auth_fvec, mmu_auth_fherr, mmu_auth_ferr);
                        end else begin
                            if (!ex_sec_is_second_r &&
                                (ex_uop.sec_op == SEC_PUSH || ex_uop.sec_op == SEC_ST_EDI)) begin
                                load_sec_vipt     = 1'b1;
                                ex_state          <= EX_SEC_WR;
                            end
                        end
                    end
                end

                EX_PM_WAIT: begin
                    if (pm_done) begin
                        logic [31:0] pm_eip_now, pm_efl_now;
                        pm_eip_now = pm_wb_eip_we ? pm_wb_eip : EIP;
                        pm_efl_now = pm_wb_efl_we ? pm_wb_efl : EFLAGS;
                        if (pm_wait_mode_r != 2'd0 || pm_faulted) begin
                            ex_flush_v_r   <= 1'b1;
                            ex_flush_eip_r <= pm_eip_now;
                            ex_flush_wd_r  <= smc_active_now;
                            smc_pending_r  <= 1'b0;
                            dbg_first_done <= 1'b1;
                            debug_ip       <= pm_eip_now;
                            if (pm_wait_mode_r == 2'd1 || pm_faulted) dpi_insn_valid <= 1'b1;
                            use_ms_cand_r  <= 1'b0;
                            ex_state       <= EX_IDLE;
                        end else begin
                            if (ex_uop.op == OP_FLAGS_CTL && ex_uop.imm15 == FCTL_IRET_COMMIT) begin
                                nmi_blocked <= 1'b0;
                            end
                            if (cur_is_store_mem) begin
                                pri_mode = 3'd4;
                                ex_state <= EX_PRI_WR;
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
                    use_ms_cand_r <= 1'b0;
                    ex_state      <= EX_IDLE;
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
                    x87_prep_probe_ok_r <= (ex_state == EX_RUN) && cur_is_x87_prep_st && vipt_probe_w_ok_w;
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
                    if (cur_src_b[7:0] == 8'd0) begin
                        start_fault0_task(8'd0, 1'b0);
                    end else begin
                        aam_cnt  <= 4'd8;
                        aam_rem  <= 8'd0;
                        aam_quo  <= cur_src_a[7:0];
                        aam_div  <= cur_src_b[7:0];
                        ex_state <= EX_AAM_DIV;
                    end
                end else if (cur_is_wbinvd) begin
                    ex_need_cs_flush_r <= 1'b1;
                    ex_state           <= EX_WBINVD_DRN;
                end else if (core_fast_fault_c) begin
                    start_fault0_task(core_fvec_c, core_fherr_c);
                end else if (cur_is_latch_wb) begin
                    pri_mode        = 3'd5;
                    ex_vipt_match_r <= cur_is_store_mem;
                    ex_state        <= EX_PRI_WR;
                end else if (cur_is_store_mem) begin
                    pri_mode = 3'd6;
                    if (ex_vipt_seg_fault) begin
                        start_fault_task(ex_vipt_seg_vec, ex_vipt_seg_herr, ex_vipt_seg_err);
                    end else if (ex_vipt_hit) begin
                        load_sec_vipt = 1'b1;
                        ex_state      <= EX_SEC_WR;
                    end else begin
                        auth_mode          = 4'd8;
                        ex_sec_is_second_r <= 1'b0;
                        ex_state           <= EX_SEC_WAIT;
                    end
                end else if (ex_uop.sec_op == SEC_PUSH || ex_uop.sec_op == SEC_ST_EDI) begin
                    pri_mode      = 3'd6;
                    load_sec_vipt = 1'b1;
                    ex_state      <= EX_SEC_WR;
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
                    end else if (rm_swe && (rm_sidx == 3'(si))) begin
                        segs[si].sel  <= cur_src_a[15:0];
                        segs[si].base <= {12'd0, cur_src_a[15:0], 4'd0};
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
                                inv_s_c       = ex_mar.seg_ovr_valid ? ex_mar.seg_ovr : ex_mar.default_seg;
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
                // Non-GPR Temp / Internal Register Commit (uses ret_res without vipt_pure_val_c!)
                if (ex_uop.sec_op == SEC_TMPA_STEP) begin
                    tmpa <= fast_ptr_tmpa;
                end
                if (!ret_sup_wb && ex_uop.dst != REG_NONE && ex_uop.mem_op != MEM_RMW) begin
                    case (ex_uop.dst)
                        REG_T0, REG_T1, REG_T2, REG_T3, REG_T4, REG_T5: begin
                            t[3'(ex_uop.dst - REG_T0)] <= (ex_wb_sz_r == 2'd0) ? {24'd0, ret_res[7:0]} :
                                                          (ex_wb_sz_r == 2'd1) ? {16'd0, ret_res[15:0]} : ret_res;
                        end
                        REG_TMPA:    tmpa    <= ret_res;
                        REG_TMP_SEL: tmp_sel <= ret_res[15:0];
                        REG_DESC_LO: desc_lo <= ret_res;
                        REG_DESC_HI: desc_hi <= ret_res;
                        default: ;
                    endcase
                end

                // D. DPI-C uop retire tap
                dpi_uop_valid <= 1'b1;
                dpi_uop_uip   <= cur_uip;
                dpi_uop_end   <= ex_uop.uop_end;

                // E. Next MSROM Uop vs Macro-Instruction Retirement / Back-to-Back D2 Issue
                if (!ex_uop.uop_end) begin
                    if (ret_br_tk) begin
                        EIP                <= ret_br_tgt;
                        branched_this_insn <= 1'b1;
                    end
                    EFLAGS           <= ret_efl_final;
                    call_uip         <= ret_next_call_uip;
                    cur_uip          <= ret_next_uip;
                    ex_vipt_launched <= 1'b0;
                    ex_vipt_match_r  <= ms_can_stream && d2_vipt_preread;
                    use_ms_cand_r    <= ms_can_stream && !ms_uop_a.uop_end;
                    ex_uop           <= ms_uop_a;
                    load_cand_ex     = 1'b1;
                    ex_state         <= ms_can_stream ? EX_RUN : EX_MSROM_ADDR;
                end else begin
                    EIP            <= ret_final_eip;
                    EFLAGS         <= ret_efl_final;
                    dbg_first_done <= 1'b1;
                    debug_ip       <= ret_final_eip;
                    dpi_insn_valid <= 1'b1;

                    if (ret_br_res) begin
                        ex_br_v_r   <= 1'b1;
                        ex_br_eip_r <= macro_eip;
                        ex_br_tk_r  <= ret_br_tk;
                        ex_br_ind_r <= ret_br_ind;
                        ex_br_ctr_r <= ex_pred_ctr;
                        ex_br_tgt_r <= ret_br_tgt;
                    end

                    if (ret_need_fl) begin
                        ex_flush_v_r   <= 1'b1;
                        ex_flush_eip_r <= ret_final_eip;
                        ex_flush_wd_r  <= smc_active_now;
                        smc_pending_r  <= 1'b0;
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
                        ex_state       <= EX_PM_WAIT;
                    end else if (can_accept_d2) begin
                        macro_eip          <= iq_macro_eip;
                        EIP                <= iq_macro_eip;
                        // Rollback shadows esp0/esi0/edi0/ecx0 are latched directly from gpr[] in EX_RUN(ex_first_uop) / EX_MSROM_LAT!
                        trap_armed         <= 1'b0;
                        inhibit_irq        <= (iq_disp_attr & DISP_FLAG_INHIBIT) != 6'd0;
                        inhibit_tf         <= (iq_disp_attr & DISP_FLAG_INHIBIT) != 6'd0;
                        branched_this_insn <= 1'b0;
                        rep_active         <= iq_is_msrom && iq_is_rep_str;
                        dbg_dclr_r         <= 1'b1;
                        ex_mar             <= iq_mar;
                        ex_ea_ctl          <= iq_ea_ctl;
                        ex_pred_taken      <= iq_pred_taken;
                        ex_pred_ctr        <= iq_pred_ctr;
                        ex_pred_tgt        <= iq_pred_tgt;
                        i_issue            <= 1'b1;

                        if (iq_is_msrom) begin
                            ex_in_msrom   <= 1'b1;
                            ex_first_uop  <= 1'b1;
                            cur_uip       <= iq_msrom_entry;
                            use_ms_cand_r <= 1'b1;
                            ex_state      <= EX_MSROM_LAT;
                        end else begin
                            ex_in_msrom      <= 1'b0;
                            ex_first_uop     <= 1'b1;
                            ex_vipt_launched <= 1'b0;
                            ex_vipt_match_r  <= d2_vipt_preread;
                            use_ms_cand_r    <= !iq_uop.uop_end;
                            cur_uip          <= 11'd0;
                            ex_uop           <= iq_uop;
                            load_cand_ex     = 1'b1;
                            ex_state         <= EX_RUN;
                        end
                    end else begin
                        use_ms_cand_r <= 1'b0;
                        ex_state      <= EX_IDLE;
                    end
                end
            end

            // Unified authoritative MMU request & pri_*_r load ports (eliminates 9x77b + 7x140b priority muxes!)
            if (auth_mode != 4'd0) begin
                ex_auth_req_r    <= 1'b1;
                ex_auth_seg_r    <= ex_vipt_seg_r;
                ex_auth_off_r    <= (auth_mode == 4'd4) ? {16'd0, cur_src_a[15:0]} : cur_mem_off;
                ex_auth_bytes_r  <= (auth_mode == 4'd1) ? 4'd1 :
                                    (auth_mode == 4'd2) ? cur_load_bytes : cur_bytes;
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
                if (auth_mode == 4'd4)
                    ex_auth_wdata_r <= cur_src_b;
                else if (auth_mode == 4'd8)
                    ex_auth_wdata_r <= core_eff_store_c;
                else if (auth_mode == 4'd6 || auth_mode == 4'd7)
                    ex_auth_wdata_r <= pri_store_r;
            end
            if (pri_mode != 3'd0) begin
                pri_cmpxchg_eax_r <= (pri_mode == 3'd5) && latch_cmpxchg_eax_c;
                pri_fault_r       <= (pri_mode == 3'd5) && core_do_fault_c;
                if (pri_mode == 3'd5) begin
                    pri_fvec_r  <= core_fvec_c;
                    pri_fherr_r <= core_fherr_c;
                end
                case (pri_mode)
                    3'd1: begin
                        pri_res_r         <= 32'd0;
                        pri_store_r       <= ex_vipt_rdata;
                        pri_sup_wb_r      <= 1'b0;
                        pri_efl_r         <= EFLAGS;
                        pri_br_res_r      <= 1'b0;
                        pri_br_taken_r    <= 1'b0;
                        pri_br_tgt_r      <= 32'd0;
                        pri_br_ind_r      <= 1'b0;
                        pri_force_flush_r <= 1'b0;
                        pri_halted_next_r <= halted;
                    end
                    3'd2: begin
                        pri_res_r         <= eu2_res;
                        pri_store_r       <= eu2_res;
                        pri_sup_wb_r      <= 1'b0;
                        pri_efl_r         <= eu2_eflags_we ? eu2_eflags_out : EFLAGS;
                        pri_br_res_r      <= 1'b0;
                        pri_br_taken_r    <= 1'b0;
                        pri_force_flush_r <= 1'b0;
                        pri_halted_next_r <= halted;
                    end
                    3'd3: begin
                        pri_res_r         <= x87_res;
                        pri_store_r       <= x87_res;
                        pri_sup_wb_r      <= (ex_uop.op == OP_SYS_OP);
                        pri_efl_r         <= EFLAGS;
                        pri_br_res_r      <= 1'b0;
                        pri_br_taken_r    <= 1'b0;
                        pri_force_flush_r <= 1'b0;
                        pri_halted_next_r <= halted;
                    end
                    3'd4: begin
                        pri_res_r         <= pm_res;
                        pri_store_r       <= pm_res;
                        pri_sup_wb_r      <= pm_sup_wb;
                        pri_efl_r         <= pm_wb_efl_we ? pm_wb_efl : EFLAGS;
                        pri_br_res_r      <= pm_branched;
                        pri_br_taken_r    <= pm_branched;
                        pri_br_tgt_r      <= pm_wb_eip_we ? pm_wb_eip : EIP;
                        pri_br_ind_r      <= 1'b1;
                        pri_force_flush_r <= pm_branched;
                        pri_halted_next_r <= pm_halted_set ? 1'b1 : halted;
                    end
                    3'd5: begin
                        pri_res_r         <= latch_res_c;
                        pri_store_r       <= latch_store_c;
                        pri_sup_wb_r      <= latch_sup_wb_c;
                        pri_efl_r         <= latch_efl_c;
                        pri_br_res_r      <= core_br_res_c;
                        pri_br_taken_r    <= core_br_tk_c;
                        pri_br_tgt_r      <= core_br_tgt_c;
                        pri_br_ind_r      <= core_br_ind_c;
                        pri_force_flush_r <= core_force_fl_c;
                        pri_halted_next_r <= halted;
                    end
                    default: begin
                        pri_res_r         <= core_fast_res_c;
                        pri_store_r       <= core_eff_store_c;
                        pri_sup_wb_r      <= core_sup_wb_c;
                        pri_efl_r         <= core_efl_c;
                        pri_br_res_r      <= core_br_res_c;
                        pri_br_taken_r    <= core_br_tk_c;
                        pri_br_tgt_r      <= core_br_tgt_c;
                        pri_br_ind_r      <= core_br_ind_c;
                        pri_force_flush_r <= core_force_fl_c;
                        pri_halted_next_r <= core_hlt_next_c;
                    end
                endcase
            end

            // Single unified candidate/secondary EX pipeline register & VIPT descriptor load port (pure-FF may_load_sec_c cuts ex_vipt_seg_fault/hit from data!)
            begin
                logic        may_load_sec_c;
                logic [2:0]  nxt_vseg;
                logic [31:0] nxt_off, nxt_lin;
                logic [3:0]  nxt_vbytes;
                may_load_sec_c  = ex_has_sec_wr_r &&
                                  ((ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE) ||
                                   (ex_state == EX_PRI_WR) || ((ex_state == EX_SEC_WAIT) && !ex_sec_is_second_r));
                nxt_vseg        = may_load_sec_c ? sec_seg    : cand_sidx;
                nxt_off         = may_load_sec_c ? sec_off    : cand_off;
                nxt_lin         = may_load_sec_c ? sec_lin    : cand_lin;
                nxt_vbytes      = may_load_sec_c ? cur_bytes  : cand_vipt_bytes;
                // synthesis translate_off
                if (load_cand_ex && may_load_sec_c) begin
                    $fatal(1, "z486: load_cand_ex && may_load_sec_c in state=%0d!", ex_state);
                end
                if (load_sec_vipt && !may_load_sec_c) begin
                    $fatal(1, "z486: load_sec_vipt && !may_load_sec_c in state=%0d!", ex_state);
                end
                // synthesis translate_on
                if (load_cand_ex || load_sec_vipt) begin
                    ex_vipt_seg_r      <= nxt_vseg;
                    ex_vipt_ssel_hi_r  <= segs[nxt_vseg].sel[15:2];
                    ex_vipt_sflags_r   <= segs[nxt_vseg].flags;
                    ex_vipt_slim_raw_r <= segs[nxt_vseg].limit_raw;
                    ex_vipt_bytes_r    <= nxt_vbytes;
                    ex_vipt_end_off_r  <= {1'b0, nxt_off} + {29'd0, nxt_vbytes} - 33'd1;
                    ex_mem_off_r       <= nxt_off;
                    ex_mem_lin_r       <= nxt_lin;
                end
            end
            if (load_cand_ex) begin
                logic cand_pri_wb_ok;
                cand_pri_wb_ok       = (cand_uop_in.dst != REG_NONE) && (cand_uop_in.mem_op != MEM_RMW) && cand_dst_gpr;
                ex_bits_base_r       <= cand_bits;
                ex_sz_r              <= cand_sz;
                ex_wb_sz_r           <= cand_wb_sz;
                ex_sa_sz_r           <= cand_sa_sz;
                ex_sa_gpr_r          <= cand_sa_gpr;
                ex_sa_idx_r          <= cand_sa_idx;
                ex_sa_sidx_r         <= cand_sa_sidx;
                ex_sa_hi8_r          <= cand_sa_hi8;
                ex_sa_sel_r          <= cand_sa_sel;
                ex_sa_sub_r          <= cand_sa_sub;
                ex_sb_gpr_r          <= cand_sb_gpr;
                ex_sb_idx_r          <= cand_sb_idx;
                ex_sb_hi8_r          <= cand_sb_hi8;
                ex_sb_sel_r          <= cand_sb_sel;
                ex_sb_sub_r          <= cand_sb_sub;
                ex_bytes_r           <= cand_bytes;
                ex_is_x87_prep_st_r  <= cand_is_x87_prep_st;
                ex_wb_non_ptr_mask_r <= cand_wb_non_ptr_mask;
                ex_is_latch_wb_r     <= cand_is_latch_wb;
                ex_is_fast_shift_r   <= cand_is_fast_shift;
                ex_is_eu2_op_r       <= cand_is_eu2_op;
                ex_is_pm_op_r        <= cand_is_pm_op;
                ex_is_multi_ex_r     <= cand_is_multi_ex;
                ex_has_sec_wr_r      <= cand_has_sec_wr;
                ex_is_br_op_r        <= cand_is_br_op;
                ex_seg_or_sys_op_r   <= cand_seg_or_sys_op;
                ex_fsh_use_cl_r      <= cand_fsh_use_cl;
                ex_fsh_right_r       <= cand_fsh_right;
                ex_fsh_rot_r         <= cand_fsh_rot;
                ex_fsh_shxd_r        <= cand_fsh_shxd;
                ex_fsh_sar_r         <= cand_fsh_sar;
                ex_fsh_imm_cnt_r     <= cand_fsh_imm_cnt;
                ex_fsh_hi_sel_r      <= cand_fsh_hi_sel;
                ex_fsh_lo_sel_r      <= cand_fsh_lo_sel;
                ex_fsh_gmask_r       <= (cand_is_fast_shift && cand_pri_wb_ok) ? (8'd1 << cand_dst_idx) : 8'd0;
                ex_pri_wb_gmask_r    <= cand_pri_wb_ok ? (8'd1 << cand_dst_idx) : 8'd0;
                ex_eff_op_r          <= cand_eff_op;
                ex_alu_is_sub_r      <= cand_alu_is_sub;
                ex_alu_use_cf_r      <= cand_alu_use_cf;
                ex_is_cmpxchg_r      <= cand_is_cmpxchg;
                ex_seg_lin_r         <= cand_slin;
                ex_eff_seg_r         <= cand_sidx;
                ex_is_load_mem_r     <= cand_is_load_mem;
                ex_is_pure_load_r    <= cand_is_pure_load;
                ex_pure_load_gmask_r <= (cand_is_pure_load && cand_dst_gpr) ? (8'd1 << cand_dst_idx) : 8'd0;
                ex_dst_hi8_r         <= cand_dst_hi8;
                ex_load_fmt_r        <= cand_load_fmt;
                ex_adv_esi_r         <= cand_aesi;
                ex_adv_edi_r         <= cand_aedi;
            end
        end
    end

    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (reset_n && (ex_state != EX_PM_WAIT) && (ex_state != EX_INTA_WAIT)) begin
            logic ref_umc;
            ref_umc = (ex_state == EX_MSROM_LAT) ||
                      ((ex_state != EX_IDLE) && (ex_state != EX_MSROM_ADDR) && !ex_uop.uop_end);
            if (use_ms_cand_r !== ref_umc) begin
                $fatal(1, "z486: use_ms_cand_r=%0d != ref=%0d in state=%0d uop_end=%0d",
                       use_ms_cand_r, ref_umc, ex_state, ex_uop.uop_end);
            end
        end
        if (reset_n && ((ex_state != EX_IDLE) || iq_valid)) begin
            if (cand_ea_ctl !== z486_predecode_ea_ctl(cand_mar_in)) begin
                $fatal(1, "z486: cand_ea_ctl=%h != ref=%h", cand_ea_ctl, z486_predecode_ea_ctl(cand_mar_in));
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
            logic [2:0]  ref_sidx;
            ref_sidx = (ex_uop.src_a == REG_MAR_SREG) ? ex_mar.sreg_idx : 3'(ex_uop.src_a - REG_ES);
            ref_sa = read_src_a_fn(ex_sa_gpr_r, ex_sa_idx_r, ex_sa_hi8_r, ex_sa_sz_r,
                                   ex_uop.src_a, mem_val_r, ex_uop.imm15,
                                   ex_mar, gpr, segs[ref_sidx].sel, t, tmpa, tmp_sel,
                                   macro_eip, cur_next_eip_raw, cur_cs32_now, CR0);
            ref_sb = read_src_b_fn(ex_sb_gpr_r, ex_sb_idx_r, ex_sb_hi8_r, ex_sz_r,
                                   eff_src_b_code_fn(ex_uop), mem_val_r, ex_uop.imm15,
                                   ex_mar, gpr, t, cur_next_eip_raw, cur_cs32_now, EFLAGS[EFL_BIT_DF]);
            if ((cur_src_a !== ref_sa) || (cur_src_b !== ref_sb)) begin
                $fatal(1, "z486: src mismatch sa=%h (ref %h) sb=%h (ref %h) op=%0d sa_code=%0d sb_code=%0d",
                       cur_src_a, ref_sa, cur_src_b, ref_sb, ex_uop.op, ex_uop.src_a, eff_src_b_code_fn(ex_uop));
            end
        end
        if (reset_n && (ex_vipt_load_req || ex_vipt_store_req)) begin
            if (ex_vipt_seg_r != ((ex_state == EX_SEC_WR) ? sec_seg : cur_eff_seg)) begin
                $fatal(1, "z486: ex_vipt_seg_r=%0d != expected=%0d in state=%0d",
                       ex_vipt_seg_r, (ex_state == EX_SEC_WR) ? sec_seg : cur_eff_seg, ex_state);
            end
            if ((ex_vipt_ssel_hi_r  !== segs[ex_vipt_seg_r].sel[15:2]) ||
                (ex_vipt_sflags_r   !== segs[ex_vipt_seg_r].flags)     ||
                (ex_vipt_slim_raw_r !== segs[ex_vipt_seg_r].limit_raw) ||
                (ex_vipt_end_off_r  !== ({1'b0, cur_mem_off} + {29'd0, ex_vipt_bytes} - 33'd1))) begin
                $fatal(1, "z486: ex_vipt_s* mismatch for seg=%0d in state=%0d", ex_vipt_seg_r, ex_state);
            end
        end
    end
    // synthesis translate_on


    // =========================================================================
    // Hardware Debugger Tap (`hw_dbg_*`, matching z486 1.x register map)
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
                    5'h09: hw_dbg_mux = EFLAGS;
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
                                         ex_vipt_hit, mmu_auth_req, mmu_auth_done, mmu_auth_fault,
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
    // Co-simulation taps for z486_MiSTer/z486_mister_sim.sv (sampled on !clk_sys before rising edge)
    wire        cosim_issue_now     = can_accept_d2 && !iq_any_fault &&
                                      ((ex_state == EX_IDLE) ||
                                       (ret_fire && ex_uop.uop_end && !((ret_take_tf || ret_take_db) && !single_step)));
    wire [31:0] cosim_issue_eip_now = iq_macro_eip;
    wire [15:0] cosim_issue_cs_now  = CS;
    wire [31:0] cosim_eflags_now    = (ex_state == EX_IDLE) ? EFLAGS : ret_efl_final;
    wire [31:0] cosim_ecx_now       = gpr_we[1] ? gpr_cand[1] : gpr[1];
    wire        cosim_rpti_now      = ((ex_state == EX_RUN) && x87_need_pre && x87_pre_irq_abort) ||
                                      ((ex_state == EX_X87_WAIT) && x87_done && x87_irq_abort);
    // synthesis translate_on

endmodule
