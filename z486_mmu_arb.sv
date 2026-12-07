//
// z486 Unified Segment Check, 2-Cycle VIPT Finalizer, TLB/Page-Walker & Multi-Dword/IO/INTA Arbitrator
// Strictly honors the AGENTS.md 2-cycle VIPT lookup (D2) / finalize (EX1) boundary.
//
`include "z486_platform.svh"
`include "z486_types.svh"

(* altera_attribute = "-name QII_AUTO_PACKED_REGISTERS NORMAL" *)
module z486_mmu_arb (
    input  logic              clk,
    input  logic              reset_n,

    // Architectural mode & control registers
    input  logic              a20_enable,
    input  logic              pe,
    input  logic              vm,
    input  logic [1:0]        cpl,
    input  logic [31:0]       cr0,
    input  logic [31:0]       cr3,
    input  z486_seg_t        segs [0:7],

    // Hardware data watchpoints (DR0..DR3, DR7)
    input  logic [31:0]       dr0,
    input  logic [31:0]       dr1,
    input  logic [31:0]       dr2,
    input  logic [31:0]       dr3,
    input  logic [31:0]       dr7,
    input  logic              dbg_data_clear,
    output logic [3:0]        dbg_data_match_out,
    output logic              dbg_data_trap_hit_out,

    // TLB maintenance
    input  logic              tlb_flush_all,
    input  logic              tlb_invlpg_valid,
    input  logic [31:0]       tlb_invlpg_lin,

    // Stage 1 (D2) VIPT Preread Lookup (strictly indexed by offset/VPN[19:12], registered at D2->EX1)
    input  logic              d2_vipt_preread,
    input  logic [31:0]       d2_vipt_lin,
    output logic              d2_vipt_ready,

    // Stage 2 (EX1) VIPT Fast-Path Finalize (1-cycle aligned load / posted store)
    input  logic              ex_vipt_active,
    input  logic              ex_vipt_load_req,
    input  logic              ex_vipt_store_req,
    input  logic              ex_vipt_is_rmw,
    input  logic              ex_vipt_rd_miss_ok,
    input  logic              ex_vipt_match_in,
    input  logic              ex_vipt_is_write,
    input  logic              ex_vipt_supervisor,
    input  logic              ex_vipt_seg_linear,
    input  logic [2:0]        ex_vipt_seg,
    input  logic [13:0]       ex_vipt_ssel_hi_in,
    input  logic [15:0]       ex_vipt_sflags_in,
    input  logic [19:0]       ex_vipt_slim_raw_in,
    input  logic [32:0]       ex_vipt_end_off_in,
    input  logic [31:0]       ex_vipt_off,
    input  logic [31:0]       ex_vipt_lin_in,
    input  logic [31:0]       ex_load_lin_in,
    input  logic [3:0]        ex_vipt_bytes,      // 1, 2, 4
    input  logic [31:0]       ex_vipt_wdata,
    output logic              ex_vipt_hit,
    output logic              vipt_probe_match_out,
    output logic              vipt_probe_w_ok_out,
    output logic [31:0]       ex_vipt_rdata,
    output logic              ex_vipt_seg_fault,
    output logic [7:0]        ex_vipt_seg_vec,
    output logic              ex_vipt_seg_has_err,
    output logic [15:0]       ex_vipt_seg_err,

    // Authoritative Demand Port (unaligned, split-page, VIPT miss, RMW, PROBE_W, IO, INTA, PM, X87)
    input  logic              auth_req,
    input  z486_auth_kind_t  auth_kind,
    input  logic              auth_supervisor,
    input  logic              auth_seg_linear,
    input  logic [2:0]        auth_seg,
    input  logic [31:0]       auth_off,
    input  logic [3:0]        auth_bytes,         // 1..10
    input  logic [63:0]       auth_wdata64,
    output logic              auth_done,
    output logic              auth_fault,
    output logic [7:0]        auth_fault_vec,
    output logic              auth_fault_has_err,
    output logic [15:0]       auth_fault_err,
    output logic              auth_cr2_we,
    output logic [31:0]       auth_cr2_val,
    output logic [63:0]       auth_rdata64,
    output logic [31:0]       auth_lin_out,

    // Instruction Prefetch Line Port (from z486_btb_pf)
    input  logic              pf_ic_req,
    input  logic [31:0]       pf_ic_lin,
    output logic              pf_ic_accepted,
    output logic              pf_ic_done,
    output logic              pf_ic_pfault,
    output logic [2:0]        pf_ic_pfcode,
    output logic [127:0]      pf_ic_line,

    // Co-simulation tap
    output logic              walk_biu_pending,

    // Memory / Cache Unit Interface (`memory.sv`)
    output logic              dcache_req_valid,
    output logic [31:0]       dcache_req_phys_addr_raw,
    output logic [11:0]       dcache_req_preread_offset,
    output logic              dcache_req_preread_priority,
    output logic              dcache_req_write,
    output logic [3:0]        dcache_req_be,
    output logic [31:0]       dcache_req_wdata,
    output logic [31:0]       dcache_direct_wdata,
    output logic              dcache_req_is_io,
    output logic              dcache_req_is_inta,
    output logic              dcache_req_is_vga_mem,
    input  logic              dcache_req_accepted,
    input  logic              dcache_req_complete,
    input  logic              dcache_read_complete,
    input  logic [31:0]       dcache_rdata,

    output logic              fast_store_valid,
    output logic [31:0]       fast_store_phys_addr_raw,
    output logic [3:0]        fast_store_be,
    output logic [31:0]       fast_store_wdata,
    input  logic              fast_store_accepted,
    input  logic              dcache_wr_ready,

    output logic              dcache_vipt_probe_valid,
    output logic [11:0]       dcache_vipt_probe_offset,
    input  logic              dcache_vipt_probe_ready,
    input  logic              dcache_vipt_probe_accepted,
    output logic              dcache_vipt_resolve_valid,
    output logic [31:0]       dcache_vipt_resolve_phys_addr_raw,
    input  logic              dcache_vipt_resolve_hit,
    input  logic [31:0]       dcache_vipt_resolve_data,

    output logic              icache_req_valid,
    output logic [31:0]       icache_req_phys_addr_raw,
    input  logic              icache_req_accepted,
    input  logic              icache_req_complete,
    input  logic [127:0]      icache_rdata
);

    wire cr0_pg = cr0[31];
    wire cr0_am = cr0[18];
    wire cr0_wp = cr0[16];

    // -------------------------------------------------------------------------
    // Segment Limit, Access Rights & #AC Helper (matches `memory_mmu.c:214`)
    // -------------------------------------------------------------------------
    function automatic void check_segment_access(
        input  logic        seg_lin,
        input  logic [2:0]  seg_idx,
        input  logic [13:0] s_sel_hi,
        input  logic [15:0] s_flags,
        input  logic [19:0] lim_raw,
        input  logic [32:0] end_off33,
        input  logic [1:0]  lin_lo2,
        input  logic [31:0] off,
        input  logic [3:0]  bytes,
        input  logic        is_wr,
        input  logic        sup,
        input  logic        is_pe,
        input  logic        is_vm,
        input  logic [1:0]  cur_cpl,
        input  logic        am_en,
        input  logic        efl_ac_dummy,
        output logic        fault_o,
        output logic [7:0]  vec_o,
        output logic        has_err_o,
        output logic [15:0] err_o
    );
        logic [7:0]  fvec;
        logic [3:0]  stype;
        logic [31:0] lim;
        logic        is_code, exp_dn, pm_chk;
        logic        f_null, f_np, f_rw, f_lim, f_ac;
        logic [32:0] max_off33;
        begin
            fault_o   = 1'b0;
            vec_o     = 8'd13;
            has_err_o = 1'b1;
            err_o     = 16'd0;

            if (!seg_lin) begin
                fvec      = (seg_idx == ZSEG_SS) ? 8'd12 : 8'd13;
                stype     = s_flags[15:12];
                lim       = s_flags[6] ? {lim_raw, 12'hFFF} : {12'h000, lim_raw};
                is_code   = stype[3];
                pm_chk    = is_pe && !is_vm;
                exp_dn    = pm_chk && s_flags[11] && (stype[3:2] == 2'b01);
                max_off33 = s_flags[7] ? 33'h0_FFFF_FFFF : 33'h0_0000_FFFF;

                // Compute independent fault predicates in parallel from pure pre-registered descriptor fields!
                f_null = pm_chk && (s_sel_hi == 14'd0);
                f_np   = pm_chk && !s_flags[8];
                f_rw   = pm_chk && ((is_wr && (is_code || !stype[1])) ||
                                    (!is_wr && is_code && !stype[1]));
                f_lim  = exp_dn ? ((off <= lim) || (end_off33 > max_off33))
                                : (end_off33 > {1'b0, lim});
                f_ac   = !sup && am_en && efl_ac_dummy && (cur_cpl == 2'd3) &&
                         ((bytes == 4'd2 && lin_lo2[0]) ||
                          (bytes == 4'd4 && (lin_lo2 != 2'd0)) ||
                          (bytes >= 4'd8 && (lin_lo2 != 2'd0)));

                fault_o = f_null || f_np || f_rw || f_lim || f_ac;
                if (f_null) begin
                    vec_o = fvec; err_o = 16'd0;
                end else if (f_np) begin
                    vec_o = (seg_idx == ZSEG_SS) ? 8'd12 : 8'd11;
                    err_o = {s_sel_hi, 2'b00};
                end else if (f_rw || f_lim) begin
                    vec_o = fvec; err_o = 16'd0;
                end else if (f_ac) begin
                    vec_o = 8'd17; err_o = 16'd0;
                end
            end
        end
    endfunction

    // Note: EFLAGS.AC is passed in cr0_ac_unused? Let's expose eflags_ac cleanly via cr0[19] or dedicated wire:
    // Actually cr0 bit 19 is reserved=0 on 486, so top-level can pass (cr0 | {12'd0, efl_ac, 19'd0}) OR let's check cr0[19]!
    wire efl_ac_in = cr0[19];

    // -------------------------------------------------------------------------
    // Compact Interval Data Watchpoint Matcher (1 adder + 8 compares total!)
    // -------------------------------------------------------------------------
    function automatic logic [3:0] calc_dbg_data_hits(
        input logic [31:0] lin,
        input logic [3:0]  bytes,
        input logic        is_wr,
        input logic [31:0] r0, input logic [31:0] r1,
        input logic [31:0] r2, input logic [31:0] r3,
        input logic [31:0] r7
    );
        logic [3:0]  m;
        logic [31:0] dr_arr [0:3];
        logic [32:0] acc_lo, acc_hi;
        begin
            m = 4'd0;
            dr_arr[0] = r0; dr_arr[1] = r1; dr_arr[2] = r2; dr_arr[3] = r3;
            acc_lo = {1'b0, lin};
            acc_hi = {1'b0, lin} + {29'd0, (bytes == 4'd0) ? 4'd0 : (bytes - 4'd1)};
            if (r7 != 32'd0) begin
                for (int n = 0; n < 4; n++) begin
                    logic [1:0]  rw, dlen, lo2, sz_m1;
                    logic [32:0] wp_lo, wp_hi;
                    rw    = r7[(16 + 4*n) +: 2];
                    dlen  = r7[(18 + 4*n) +: 2];
                    lo2   = (dlen == 2'd0) ? dr_arr[n][1:0] :
                            (dlen == 2'd1) ? {dr_arr[n][1], 1'b0} : 2'b00;
                    sz_m1 = (dlen == 2'd0) ? 2'd0 : (dlen == 2'd1) ? 2'd1 : 2'd3;
                    wp_lo = {1'b0, dr_arr[n][31:2], lo2};
                    wp_hi = {1'b0, dr_arr[n][31:2], lo2 | sz_m1};
                    if ((rw == 2'd3) || (rw == 2'd1 && is_wr)) begin
                        if ((acc_lo <= wp_hi) && (acc_hi >= wp_lo)) m[n] = 1'b1;
                    end
                end
            end
            calc_dbg_data_hits = m;
        end
    endfunction

    wire [3:0] dr7_en_mask = { |dr7[7:6], |dr7[5:4], |dr7[3:2], |dr7[1:0] };
    logic [3:0] dbg_match_r;
    logic       dbg_trap_r;
    logic       dr7_any_data_r;

    // -------------------------------------------------------------------------
    // Authoritative 32-entry 4-way TLB + 256-entry VIPT Sidecar TLB + Page Walker
    // -------------------------------------------------------------------------
    logic [31:0] tlb_lin_addr;
    wire         tlb_hit;
    wire  [31:0] tlb_phys_addr;
    wire         tlb_writable;
    wire         tlb_user;
    wire         tlb_dirty;
    wire         tlb_is_vga_mem;

    wire         vipt_tlb_hit;
    wire  [31:0] vipt_tlb_phys;
    wire         vipt_tlb_writable;
    wire         vipt_tlb_user;
    wire         vipt_tlb_dirty;
    wire         vipt_tlb_is_vga;

    logic        vipt_refill_valid;
    logic [31:0] vipt_refill_lin;
    logic [19:0] vipt_refill_pfn;
    logic        vipt_refill_w, vipt_refill_u, vipt_refill_d;

    logic        pw_walk_req;
    logic [31:0] pw_lin_addr;
    logic        pw_is_write;
    logic [1:0]  pw_cpl;
    wire         pw_done;
    wire         pw_fault;
    wire  [2:0]  pw_fault_code;
    wire  [19:0] pw_pfn;
    wire         pw_writable, pw_user, pw_dirty;
    wire         pw_mem_rd, pw_mem_wr;
    wire  [31:0] pw_mem_addr, pw_mem_wdata;
    logic        pw_mem_ready;

    paging_tlb u_tlb (
        .clk                  (clk),
        .reset_n              (reset_n),
        .linear_addr          (tlb_lin_addr),
        .hit                  (tlb_hit),
        .physical_addr        (tlb_phys_addr),
        .writable             (tlb_writable),
        .user                 (tlb_user),
        .dirty                (tlb_dirty),
        .is_vga_mem           (tlb_is_vga_mem),
        .vipt_preread         (d2_vipt_preread),
        .vipt_linear_addr     (d2_vipt_lin),
        .vipt_hit             (vipt_tlb_hit),
        .vipt_physical_addr   (vipt_tlb_phys),
        .vipt_writable        (vipt_tlb_writable),
        .vipt_user            (vipt_tlb_user),
        .vipt_dirty           (vipt_tlb_dirty),
        .vipt_is_vga_mem      (vipt_tlb_is_vga),
        .vipt_refill_valid    (vipt_refill_valid),
        .vipt_refill_linear   (vipt_refill_lin),
        .vipt_refill_pfn      (vipt_refill_pfn),
        .vipt_refill_writable (vipt_refill_w),
        .vipt_refill_user     (vipt_refill_u),
        .vipt_refill_dirty    (vipt_refill_d),
        .update_valid         (pw_done && !pw_fault),
        .update_vpn           (pw_lin_addr[31:12]),
        .update_pfn           (pw_pfn),
        .update_writable      (pw_writable),
        .update_user          (pw_user),
        .update_dirty         (pw_dirty),
        .invalidate_all       (tlb_flush_all),
        .invalidate_page      (tlb_invlpg_valid),
        .invalidate_vpn       (tlb_invlpg_lin[31:12])
    );

    paging_walker u_walker (
        .clk             (clk),
        .reset_n         (reset_n),
        .walk_request    (pw_walk_req),
        .linear_addr     (pw_lin_addr),
        .is_write        (pw_is_write),
        .cpl             (pw_cpl),
        .cr3             (cr3),
        .wp_enable       (cr0_wp),
        .walk_done       (pw_done),
        .walk_fault      (pw_fault),
        .fault_code      (pw_fault_code),
        .result_pfn      (pw_pfn),
        .result_writable (pw_writable),
        .result_user     (pw_user),
        .result_dirty    (pw_dirty),
        .mem_rd          (pw_mem_rd),
        .mem_wr          (pw_mem_wr),
        .mem_addr        (pw_mem_addr),
        .mem_wdata       (pw_mem_wdata),
        .mem_data        (dcache_rdata),
        .mem_ready       (pw_mem_ready)
    );

    // -------------------------------------------------------------------------
    // Stage 1 (D2) & Stage 2 (EX1) VIPT Fast Path
    // -------------------------------------------------------------------------
    assign d2_vipt_ready            = dcache_vipt_probe_ready;
    assign dcache_vipt_probe_valid  = d2_vipt_preread;
    assign dcache_vipt_probe_offset = d2_vipt_lin[11:0];

    logic        vipt_tlb_ok_r;
    logic        vipt_dcache_ok_r;
    logic [31:0] vipt_probe_lin_r;

    // 2-entry hot writable+dirty page cache so RMW / SEC_PUSH / SEC_ST_EDI hit in 1c
    logic [1:0]  wr_tlb_v;
    logic [19:0] wr_tlb_vpn [0:1];
    logic [19:0] wr_tlb_pfn [0:1];
    logic        wr_tlb_u   [0:1];
    logic        wr_tlb_vga [0:1];
    logic        wr_tlb_repl;

    // 2-entry hot ITLB + 1-cycle direct L1 I-cache fast path (decoupled from demand mstate!)
    logic [1:0]  itlb_v;
    logic [19:0] itlb_vpn [0:1];
    logic [19:0] itlb_pfn [0:1];
    logic        itlb_u   [0:1];
    logic        itlb_repl;
    logic        ic_fast_busy;

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            vipt_tlb_ok_r    <= 1'b0;
            vipt_dcache_ok_r <= 1'b0;
            vipt_probe_lin_r <= 32'd0;
        end else if (d2_vipt_preread) begin
            vipt_tlb_ok_r    <= 1'b1;
            vipt_dcache_ok_r <= dcache_vipt_probe_accepted;
            vipt_probe_lin_r <= d2_vipt_lin;
        end else begin
            vipt_tlb_ok_r    <= 1'b0;
            vipt_dcache_ok_r <= 1'b0;
        end
    end

    // Register slow cross-chip ps2.a20_enable locally inside MMU (changes only on rare port 64h/92h write!)
    logic        a20_enable_r;
    wire [31:0] ex_vipt_lin        = ex_vipt_lin_in;
    // Pure-FF VIPT probe match (eliminates 32-bit Equal0 comparator = -5.5 ns on ex_vipt_hit -> can_accept_d2!)
    wire        vipt_tlb_lin_match = vipt_tlb_ok_r    && ex_vipt_match_in;
    wire        vipt_probe_match   = vipt_dcache_ok_r && ex_vipt_match_in;
    assign      vipt_probe_match_out = vipt_probe_match;
    wire [31:0] ex_vipt_lin_a20    = a20_enable_r ? ex_vipt_lin : (ex_vipt_lin & ~32'h0010_0000);
    wire [31:0] ex_load_lin_a20    = a20_enable_r ? vipt_probe_lin_r : (vipt_probe_lin_r & ~32'h0010_0000);
    wire        ex_vipt_single_dw  = !ex_vipt_bytes[3] && (({1'b0, ex_vipt_lin[1:0]} + {1'b0, ex_vipt_bytes[2:0]}) <= 4'd4);
    wire        ex_load_single_dw  = !ex_vipt_bytes[3] && (({1'b0, vipt_probe_lin_r[1:0]} + {1'b0, ex_vipt_bytes[2:0]}) <= 4'd4);
    wire        ex_vipt_user_m     = !ex_vipt_supervisor && (cpl == 2'd3);
    wire        ex_vipt_need_w     = ex_vipt_is_write;

    typedef enum logic [3:0] {
        MS_IDLE        = 4'd0,
        MS_CHK_P0      = 4'd1,
        MS_WALK_P0     = 4'd2,
        MS_CHK_P1      = 4'd3,
        MS_WALK_P1     = 4'd4,
        MS_CHUNK_REQ   = 4'd5,
        MS_CHUNK_WAIT  = 4'd6,
        MS_IO_REQ      = 4'd7,
        MS_IO_WAIT     = 4'd8,
        MS_INTA_1      = 4'd9,
        MS_INTA_2      = 4'd10,
        MS_IC_CHK      = 4'd11,
        MS_IC_WALK     = 4'd12,
        MS_IC_REQ      = 4'd13,
        MS_IC_WAIT     = 4'd14
    } mstate_t;

    mstate_t mstate;

    // Dedicated VIPT vs Authoritative Segment Checkers (eliminates MS_CHK_P0 -> VIPT -> can_accept_d2 cone!)
    // VIPT data accesses only index ES..GS (0..5), decoupling TR(6)/LDTR(7) from VIPT segment check!
    logic        vipt_seg_fault, vipt_seg_herr;
    logic [7:0]  vipt_seg_vec;
    logic [15:0] vipt_seg_err;
    logic        auth_seg_fault, auth_seg_herr;
    logic [7:0]  auth_seg_vec;
    logic [15:0] auth_seg_err;

    logic [13:0] assel_hi_r;
    logic [15:0] asflags_r;
    logic [19:0] aslim_raw_r;
    logic [32:0] aend_off_r;

    always_comb begin
        check_segment_access(
            ex_vipt_seg_linear, ex_vipt_seg,
            ex_vipt_ssel_hi_in, ex_vipt_sflags_in, ex_vipt_slim_raw_in, ex_vipt_end_off_in, ex_vipt_lin[1:0],
            ex_vipt_off, ex_vipt_bytes, ex_vipt_need_w, ex_vipt_supervisor,
            pe, pe && vm, cpl, cr0_am, efl_ac_in,
            vipt_seg_fault, vipt_seg_vec, vipt_seg_herr, vipt_seg_err
        );
        check_segment_access(
            aseg_lin_r, aseg_r,
            assel_hi_r, asflags_r, aslim_raw_r, aend_off_r, alin_r[1:0],
            aoff_r, abytes_r, (akind_r == AUTH_WR || akind_r == AUTH_PROBE_W), asup_r,
            pe, pe && vm, cpl, cr0_am, efl_ac_in,
            auth_seg_fault, auth_seg_vec, auth_seg_herr, auth_seg_err
        );
    end

    assign ex_vipt_seg_fault   = ex_vipt_active && vipt_seg_fault;
    assign ex_vipt_seg_vec     = vipt_seg_vec;
    assign ex_vipt_seg_has_err = vipt_seg_herr;
    assign ex_vipt_seg_err     = vipt_seg_err;

    wire        wr_h0        = wr_tlb_v[0] && (wr_tlb_vpn[0] == ex_vipt_lin[31:12]);
    wire        wr_h1        = wr_tlb_v[1] && (wr_tlb_vpn[1] == ex_vipt_lin[31:12]);
    wire        wr_cache_hit = (wr_h0 || wr_h1);
    wire [19:0] wr_cache_pfn = wr_h0 ? wr_tlb_pfn[0] : wr_tlb_pfn[1];
    wire        wr_cache_u   = wr_h0 ? wr_tlb_u[0]   : wr_tlb_u[1];
    wire        wr_cache_vga = wr_h0 ? wr_tlb_vga[0] : wr_tlb_vga[1];

    wire        vipt_tlb_ok = vipt_tlb_lin_match && vipt_tlb_hit &&
                              (!ex_vipt_user_m || vipt_tlb_user) &&
                              (!ex_vipt_need_w || (!(ex_vipt_user_m || cr0_wp) || vipt_tlb_writable)) &&
                              (!ex_vipt_need_w || vipt_tlb_dirty);
    wire        wr_tlb_ok   = wr_cache_hit && (!ex_vipt_user_m || wr_cache_u);

    wire        ex_tlb_ok   = !cr0_pg ? 1'b1 : (vipt_tlb_ok || wr_tlb_ok);
    wire [31:0] ex_phys_raw = !cr0_pg ? ex_vipt_lin :
                              vipt_tlb_ok ? vipt_tlb_phys : {wr_cache_pfn, ex_vipt_lin[11:0]};
    wire        ex_is_vga   = !cr0_pg ? (ex_vipt_lin_a20[31:17] == 15'b0000_0000_0000_101) :
                              vipt_tlb_ok ? vipt_tlb_is_vga : wr_cache_vga;
    wire        ex_load_vga = !cr0_pg ? (ex_load_lin_a20[31:17] == 15'b0000_0000_0000_101) :
                              vipt_tlb_is_vga;

    // VIPT load resolve uses strictly registered vipt_probe_lin_r (zero sec_lin / EA into D$ tag compare or shifter!)
    // Low 12 page-offset bits are invariant across CR0.PG -> decouples CR0[31] from l1_cache Equal11 / vipt_patch_fwd!
    wire vipt_rd_base_ok     = !dr7_any_data_r && ex_vipt_load_req && !ex_vipt_seg_fault &&
                               vipt_probe_match && ex_load_single_dw && (!cr0_pg || vipt_tlb_ok);
    wire fast_rd_miss_launch = !auth_done && vipt_rd_base_ok && !ex_vipt_is_rmw && ex_vipt_rd_miss_ok &&
                               (ex_load_vga || !dcache_vipt_resolve_hit);
    wire fast_st_miss_launch = !auth_done && ex_vipt_store_req && !dr7_any_data_r && !ex_vipt_seg_fault &&
                               ex_vipt_single_dw && ex_tlb_ok && (ex_is_vga || !dcache_wr_ready);

    assign dcache_vipt_resolve_valid         = vipt_rd_base_ok && !ex_load_vga;
    assign dcache_vipt_resolve_phys_addr_raw = {!cr0_pg ? vipt_probe_lin_r[31:12] : vipt_tlb_phys[31:12],
                                                vipt_probe_lin_r[11:0]};

    logic [3:0] ex_store_be;
    always_comb begin
        case (ex_vipt_bytes)
            4'd1:    ex_store_be = 4'h1 << ex_vipt_lin[1:0];
            4'd2:    ex_store_be = 4'h3 << ex_vipt_lin[1:0];
            default: ex_store_be = 4'hF;
        endcase
    end

    // Allow fast_store_valid even when mstate is servicing instruction-cache line fetches!
    wire mmu_dcache_busy = (mstate == MS_WALK_P0) || (mstate == MS_WALK_P1) || (mstate == MS_IC_WALK) ||
                           (mstate == MS_CHUNK_REQ) || (mstate == MS_CHUNK_WAIT) ||
                           (mstate == MS_IO_REQ) || (mstate == MS_IO_WAIT) ||
                           (mstate == MS_INTA_1) || (mstate == MS_INTA_2);

    // Decouple ex_vipt_hit from ex_vipt_store_req (cur_is_fast_shift/multi_ex/latch_wb/st_fault) & cache_unit round-trip!
    wire fast_store_ready_c         = !dr7_any_data_r && !mmu_dcache_busy && !ex_vipt_seg_fault &&
                                      ex_vipt_single_dw && ex_tlb_ok && !ex_is_vga && dcache_wr_ready;
    assign vipt_probe_w_ok_out      = !dr7_any_data_r && !ex_vipt_seg_fault && ex_vipt_single_dw && ex_tlb_ok;
    assign fast_store_valid         = ex_vipt_store_req && fast_store_ready_c;
    assign fast_store_phys_addr_raw = ex_phys_raw;
    assign fast_store_be            = ex_store_be;
    assign fast_store_wdata         = ex_vipt_wdata << {ex_vipt_lin[1:0], 3'b000};

    assign ex_vipt_hit   = ex_vipt_load_req ? (dcache_vipt_resolve_valid && dcache_vipt_resolve_hit)
                                            : fast_store_ready_c;
    assign ex_vipt_rdata = dcache_vipt_resolve_data >> {vipt_probe_lin_r[1:0], 3'b000};

    // -------------------------------------------------------------------------
    // Authoritative Demand & Prefetch Arbitrator State Machine
    // -------------------------------------------------------------------------
    z486_auth_kind_t akind_r;
    logic             asup_r, aseg_lin_r;
    logic [2:0]       aseg_r;
    logic [31:0]      alin_r, aoff_r;
    logic [3:0]       abytes_r, aidx_r, achunk_r;
    logic [63:0]      awdata_r, ardata_r;
    logic             asplit_r;
    logic [31:0]      p0_phys_r, p1_phys_r;
    logic             p0_vga_r, p1_vga_r;
    logic [31:0]      ic_lin_r, ic_phys_r;
    logic             req_accepted_r;
    logic             walk_req_acc_r;
    logic             pf_ic_done_r, pf_ic_pfault_r;
    logic [2:0]       pf_ic_pfcode_r;
    assign auth_rdata64 = ardata_r;

    // Authoritative Registered-Only Data Watchpoint Matcher (VIPT disabled whenever dr7_any_data_r==1!)
    wire [3:0]  dbg_hits_comb = calc_dbg_data_hits(
        alin_r, abytes_r, (akind_r == AUTH_WR),
        dr0, dr1, dr2, dr3, dr7
    );
    assign dbg_data_match_out    = dbg_match_r;
    assign dbg_data_trap_hit_out = dbg_trap_r;

    assign walk_biu_pending = (pw_mem_rd || pw_mem_wr);
    assign auth_lin_out     = alin_r;

    wire auth_is_wr  = (akind_r == AUTH_WR) || (akind_r == AUTH_PROBE_W);
    wire auth_user_m = !asup_r && (cpl == 2'd3);

    // 1-Cycle ITLB Lookup & Direct L1 I-Cache Fast Path
    wire        itlb_h0           = itlb_v[0] && (itlb_vpn[0] == pf_ic_lin[31:12]);
    wire        itlb_h1           = itlb_v[1] && (itlb_vpn[1] == pf_ic_lin[31:12]);
    wire        itlb_any_hit      = itlb_h0 || itlb_h1;
    wire [19:0] itlb_hit_pfn      = itlb_h0 ? itlb_pfn[0] : itlb_pfn[1];
    wire        itlb_hit_u        = itlb_h0 ? itlb_u[0]   : itlb_u[1];
    wire        ic_fast_hit       = !cr0_pg || (itlb_any_hit && (!(cpl == 2'd3) || itlb_hit_u));
    wire [31:0] ic_fast_phys      = !cr0_pg ? pf_ic_lin : {itlb_hit_pfn, pf_ic_lin[11:0]};
    wire        ic_fast_can_issue = pf_ic_req && ic_fast_hit && !ic_fast_busy &&
                                    (mstate != MS_IC_REQ) && (mstate != MS_IC_WAIT);
    wire        ic_fast_done      = ic_fast_busy && icache_req_complete;
    wire        ic_slow_done      = ((mstate == MS_IC_WAIT) || ((mstate == MS_IC_REQ) && icache_req_accepted)) &&
                                    icache_req_complete;

    assign pf_ic_accepted = ic_fast_can_issue ? icache_req_accepted
                                              : (!ic_fast_hit && !ic_fast_busy &&
                                                 (mstate == MS_IDLE) && !(auth_req && !auth_done) &&
                                                 !fast_st_miss_launch && !fast_rd_miss_launch && pf_ic_req);
    assign pf_ic_done     = ic_fast_done || ic_slow_done || pf_ic_done_r;
    assign pf_ic_pfault   = (ic_fast_done || ic_slow_done) ? 1'b0 : pf_ic_pfault_r;
    assign pf_ic_pfcode   = pf_ic_pfcode_r;
    assign pf_ic_line     = icache_rdata;

    // Pure registered TLB lookup address (zero mstate mux before 4-way CAM!)
    logic [31:0] tlb_lin_addr_r;
    assign tlb_lin_addr = tlb_lin_addr_r;

    // Current chunk physical address, byte enables & single shared 64-bit read-merge shifter
    logic [31:0] cur_chunk_lin, cur_chunk_phys;
    logic        cur_chunk_vga;
    logic [2:0]  cur_chunk_len;
    logic [3:0]  cur_chunk_be;
    logic [31:0] cur_chunk_wdata;
    logic [63:0] chunk_rd_merged;

    always_comb begin
        logic [2:0]  max_in_dw, rem_b, rd_len;
        logic [31:0] sh_rd;
        logic [63:0] m64;
        cur_chunk_lin = alin_r + {28'd0, aidx_r};
        if (cur_chunk_lin[31:12] == alin_r[31:12]) begin
            cur_chunk_phys = {p0_phys_r[31:12], cur_chunk_lin[11:0]};
            cur_chunk_vga  = p0_vga_r;
        end else begin
            cur_chunk_phys = {p1_phys_r[31:12], cur_chunk_lin[11:0]};
            cur_chunk_vga  = p1_vga_r;
        end

        max_in_dw = 3'd4 - {1'b0, cur_chunk_lin[1:0]};
        rem_b     = (abytes_r - aidx_r > 4'd4) ? 3'd4 : (abytes_r[2:0] - aidx_r[2:0]);
        cur_chunk_len = (rem_b < max_in_dw) ? rem_b : max_in_dw;
        case (cur_chunk_len)
            3'd1:    cur_chunk_be = 4'h1 << cur_chunk_lin[1:0];
            3'd2:    cur_chunk_be = 4'h3 << cur_chunk_lin[1:0];
            3'd3:    cur_chunk_be = 4'h7 << cur_chunk_lin[1:0];
            default: cur_chunk_be = 4'hF;
        endcase
        cur_chunk_wdata = awdata_r[31:0] << {cur_chunk_lin[1:0], 3'b000};

        rd_len = ((mstate == MS_CHUNK_WAIT) || (mstate == MS_IO_WAIT)) ? achunk_r[2:0] : cur_chunk_len;
        sh_rd  = dcache_rdata >> {cur_chunk_lin[1:0], 3'b000};
        m64    = (rd_len == 3'd1) ? 64'hFF :
                 (rd_len == 3'd2) ? 64'hFFFF :
                 (rd_len == 3'd3) ? 64'hFFFFFF : 64'hFFFF_FFFF;
        chunk_rd_merged = ardata_r | (({32'd0, sh_rd} & m64) << {aidx_r[2:0], 3'b000});
    end

    // Drive `dcache_req_*`, `icache_req_*`, and `pw_mem_ready`
    wire [31:0] pw_addr_a20 = a20_enable_r ? pw_mem_addr : (pw_mem_addr & ~32'h0010_0000);

    always_comb begin
        dcache_req_valid            = 1'b0;
        dcache_req_phys_addr_raw    = 32'd0;
        dcache_req_preread_offset   = 12'd0;
        dcache_req_preread_priority = 1'b0;
        dcache_req_write            = 1'b0;
        dcache_req_be               = 4'hF;
        dcache_req_wdata            = 32'd0;
        dcache_req_is_io            = 1'b0;
        dcache_req_is_inta          = 1'b0;
        dcache_req_is_vga_mem       = 1'b0;
        icache_req_valid            = ic_fast_can_issue || (mstate == MS_IC_REQ);
        icache_req_phys_addr_raw    = ic_fast_can_issue ? ic_fast_phys : ic_phys_r;
        pw_mem_ready                = 1'b0;

        if (pw_mem_rd || pw_mem_wr) begin
            dcache_req_valid            = !walk_req_acc_r;
            dcache_req_phys_addr_raw    = pw_mem_addr;
            dcache_req_preread_offset   = pw_mem_addr[11:0];
            dcache_req_preread_priority = !walk_req_acc_r;
            dcache_req_write            = pw_mem_wr;
            dcache_req_be               = 4'hF;
            dcache_req_wdata            = pw_mem_wdata;
            dcache_req_is_vga_mem       = (pw_addr_a20[31:17] == 15'b0000_0000_0000_101);
            pw_mem_ready                = pw_mem_wr ? dcache_req_complete : dcache_read_complete;
        end else begin
            case (mstate)
                MS_CHUNK_REQ: begin
                    dcache_req_valid            = 1'b1;
                    dcache_req_phys_addr_raw    = cur_chunk_phys;
                    dcache_req_preread_offset   = cur_chunk_phys[11:0];
                    dcache_req_preread_priority = 1'b1;
                    dcache_req_write            = (akind_r == AUTH_WR);
                    dcache_req_be               = cur_chunk_be;
                    dcache_req_wdata            = cur_chunk_wdata;
                    dcache_req_is_vga_mem       = cur_chunk_vga;
                end
                MS_IO_REQ: begin
                    dcache_req_valid          = 1'b1;
                    dcache_req_phys_addr_raw  = {16'd0, cur_chunk_lin[15:0]};
                    dcache_req_write          = (akind_r == AUTH_IO_WR);
                    dcache_req_be             = cur_chunk_be;
                    dcache_req_wdata          = cur_chunk_wdata;
                    dcache_req_is_io          = 1'b1;
                end
                MS_INTA_1: begin
                    dcache_req_valid         = !req_accepted_r;
                    dcache_req_phys_addr_raw = 32'h0000_0004;
                    dcache_req_be            = 4'h1;
                    dcache_req_is_inta       = 1'b1;
                end
                MS_INTA_2: begin
                    dcache_req_valid         = !req_accepted_r;
                    dcache_req_phys_addr_raw = 32'h0000_0000;
                    dcache_req_be            = 4'h1;
                    dcache_req_is_inta       = 1'b1;
                end
                default: ;
            endcase
        end
    end
    assign dcache_direct_wdata = dcache_req_wdata;

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            a20_enable_r       <= 1'b1;
            mstate             <= MS_IDLE;
            auth_done          <= 1'b0;
            auth_fault         <= 1'b0;
            auth_fault_vec     <= 8'd0;
            auth_fault_has_err <= 1'b0;
            auth_fault_err     <= 16'd0;
            auth_cr2_we        <= 1'b0;
            auth_cr2_val       <= 32'd0;
            pf_ic_done_r       <= 1'b0;
            pf_ic_pfault_r     <= 1'b0;
            pf_ic_pfcode_r     <= 3'd0;
            pw_walk_req        <= 1'b0;
            pw_lin_addr        <= 32'd0;
            pw_is_write        <= 1'b0;
            pw_cpl             <= 2'd0;
            vipt_refill_valid  <= 1'b0;
            vipt_refill_lin    <= 32'd0;
            vipt_refill_pfn    <= 20'd0;
            vipt_refill_w      <= 1'b0;
            vipt_refill_u      <= 1'b0;
            vipt_refill_d      <= 1'b0;
            walk_req_acc_r     <= 1'b0;
            req_accepted_r     <= 1'b0;
            dbg_match_r        <= 4'd0;
            dbg_trap_r         <= 1'b0;
            dr7_any_data_r     <= 1'b0;
            akind_r            <= AUTH_RD;
            asup_r             <= 1'b0;
            aseg_lin_r         <= 1'b0;
            aseg_r             <= 3'd0;
            assel_hi_r         <= 14'd0;
            asflags_r          <= 16'd0;
            aslim_raw_r        <= 20'd0;
            aend_off_r         <= 33'd0;
            alin_r             <= 32'd0;
            aoff_r             <= 32'd0;
            abytes_r           <= 4'd0;
            aidx_r             <= 4'd0;
            achunk_r           <= 4'd0;
            awdata_r           <= 64'd0;
            ardata_r           <= 64'd0;
            asplit_r           <= 1'b0;
            p0_phys_r          <= 32'd0;
            p1_phys_r          <= 32'd0;
            p0_vga_r           <= 1'b0;
            p1_vga_r           <= 1'b0;
            ic_lin_r           <= 32'd0;
            ic_phys_r          <= 32'd0;
            tlb_lin_addr_r     <= 32'd0;
            wr_tlb_v           <= 2'b00;
            wr_tlb_repl        <= 1'b0;
            for (int w = 0; w < 2; w++) begin
                wr_tlb_vpn[w] <= 20'd0;
                wr_tlb_pfn[w] <= 20'd0;
                wr_tlb_u[w]   <= 1'b0;
                wr_tlb_vga[w] <= 1'b0;
            end
            itlb_v             <= 2'b00;
            itlb_repl          <= 1'b0;
            ic_fast_busy       <= 1'b0;
            for (int j = 0; j < 2; j++) begin
                itlb_vpn[j] <= 20'd0;
                itlb_pfn[j] <= 20'd0;
                itlb_u[j]   <= 1'b0;
            end
        end else begin
            a20_enable_r      <= a20_enable;
            auth_done         <= 1'b0;
            auth_fault        <= 1'b0;
            auth_cr2_we       <= 1'b0;
            pf_ic_done_r      <= 1'b0;
            pf_ic_pfault_r    <= 1'b0;
            pw_walk_req       <= 1'b0;
            vipt_refill_valid <= 1'b0;

            if (ic_fast_busy) begin
                if (icache_req_complete) ic_fast_busy <= 1'b0;
            end else if (ic_fast_can_issue && icache_req_accepted) begin
                ic_fast_busy <= 1'b1;
            end

            if (tlb_flush_all || tlb_invlpg_valid || !cr0_pg) begin
                wr_tlb_v <= 2'b00;
                itlb_v   <= 2'b00;
            end else begin
                // Update 2-entry wr_tlb
                if (vipt_tlb_ok_r && vipt_tlb_hit && vipt_tlb_writable && vipt_tlb_dirty) begin
                    if (!(wr_tlb_v[0] && wr_tlb_vpn[0] == vipt_probe_lin_r[31:12]) &&
                        !(wr_tlb_v[1] && wr_tlb_vpn[1] == vipt_probe_lin_r[31:12])) begin
                        wr_tlb_v[wr_tlb_repl]   <= 1'b1;
                        wr_tlb_vpn[wr_tlb_repl] <= vipt_probe_lin_r[31:12];
                        wr_tlb_pfn[wr_tlb_repl] <= vipt_tlb_phys[31:12];
                        wr_tlb_u[wr_tlb_repl]   <= vipt_tlb_user;
                        wr_tlb_vga[wr_tlb_repl] <= vipt_tlb_is_vga;
                        wr_tlb_repl             <= ~wr_tlb_repl;
                    end
                end else if ((mstate == MS_CHK_P0) && !auth_seg_fault && tlb_hit && tlb_writable && tlb_dirty) begin
                    if (!(wr_tlb_v[0] && wr_tlb_vpn[0] == alin_r[31:12]) &&
                        !(wr_tlb_v[1] && wr_tlb_vpn[1] == alin_r[31:12])) begin
                        wr_tlb_v[wr_tlb_repl]   <= 1'b1;
                        wr_tlb_vpn[wr_tlb_repl] <= alin_r[31:12];
                        wr_tlb_pfn[wr_tlb_repl] <= tlb_phys_addr[31:12];
                        wr_tlb_u[wr_tlb_repl]   <= tlb_user;
                        wr_tlb_vga[wr_tlb_repl] <= tlb_is_vga_mem;
                        wr_tlb_repl             <= ~wr_tlb_repl;
                    end
                end else if ((mstate == MS_WALK_P0) && pw_done && !pw_fault && pw_writable && pw_dirty) begin
                    if (!(wr_tlb_v[0] && wr_tlb_vpn[0] == alin_r[31:12]) &&
                        !(wr_tlb_v[1] && wr_tlb_vpn[1] == alin_r[31:12])) begin
                        logic [31:0] pa_w;
                        pa_w = a20_enable_r ? {pw_pfn, alin_r[11:0]} : ({pw_pfn, alin_r[11:0]} & ~32'h0010_0000);
                        wr_tlb_v[wr_tlb_repl]   <= 1'b1;
                        wr_tlb_vpn[wr_tlb_repl] <= alin_r[31:12];
                        wr_tlb_pfn[wr_tlb_repl] <= pw_pfn;
                        wr_tlb_u[wr_tlb_repl]   <= pw_user;
                        wr_tlb_vga[wr_tlb_repl] <= (pa_w[31:17] == 15'b0000_0000_0000_101);
                        wr_tlb_repl             <= ~wr_tlb_repl;
                    end
                end

                // Update 2-entry ITLB
                if ((mstate == MS_IC_CHK) && tlb_hit && (!((cpl == 2'd3) && !tlb_user))) begin
                    if (!(itlb_v[0] && itlb_vpn[0] == ic_lin_r[31:12]) &&
                        !(itlb_v[1] && itlb_vpn[1] == ic_lin_r[31:12])) begin
                        itlb_v[itlb_repl]   <= 1'b1;
                        itlb_vpn[itlb_repl] <= ic_lin_r[31:12];
                        itlb_pfn[itlb_repl] <= tlb_phys_addr[31:12];
                        itlb_u[itlb_repl]   <= tlb_user;
                        itlb_repl           <= ~itlb_repl;
                    end
                end else if ((mstate == MS_IC_WALK) && pw_done && !pw_fault) begin
                    if (!(itlb_v[0] && itlb_vpn[0] == ic_lin_r[31:12]) &&
                        !(itlb_v[1] && itlb_vpn[1] == ic_lin_r[31:12])) begin
                        itlb_v[itlb_repl]   <= 1'b1;
                        itlb_vpn[itlb_repl] <= ic_lin_r[31:12];
                        itlb_pfn[itlb_repl] <= pw_pfn;
                        itlb_u[itlb_repl]   <= pw_user;
                        itlb_repl           <= ~itlb_repl;
                    end
                end
            end

            dr7_any_data_r <= dr7[16] || dr7[20] || dr7[24] || dr7[28];

            // Clear hardware data watchpoint latches on new macro-insn (authoritative path sets them in MS_CHUNK_REQ/WAIT!)
            if (dbg_data_clear) begin
                dbg_match_r <= 4'd0;
                dbg_trap_r  <= 1'b0;
            end

            // Track page-walker single-request acceptance
            if (pw_mem_rd || pw_mem_wr) begin
                if (pw_mem_ready) walk_req_acc_r <= 1'b0;
                else if (dcache_req_accepted) walk_req_acc_r <= 1'b1;
            end else begin
                walk_req_acc_r <= 1'b0;
            end

            case (mstate)
                MS_IDLE: begin
                    req_accepted_r <= 1'b0;
                    if (auth_req && !auth_done) begin
                        akind_r    <= auth_kind;
                        asup_r     <= auth_supervisor;
                        aseg_lin_r <= auth_seg_linear;
                        aseg_r     <= auth_seg;
                        assel_hi_r  <= segs[auth_seg].sel[15:2];
                        asflags_r   <= segs[auth_seg].flags;
                        aslim_raw_r <= segs[auth_seg].limit_raw;
                        aend_off_r  <= {1'b0, auth_off} + {29'd0, auth_bytes} - 33'd1;
                        aoff_r     <= auth_off;
                        abytes_r   <= auth_bytes;
                        awdata_r   <= auth_wdata64;
                        ardata_r   <= 64'd0;
                        aidx_r     <= 4'd0;

                        if (auth_kind == AUTH_INTA) begin
                            mstate <= MS_INTA_1;
                        end else if (auth_kind == AUTH_IO_RD || auth_kind == AUTH_IO_WR) begin
                            alin_r <= {16'd0, auth_off[15:0]};
                            mstate <= MS_IO_REQ;
                        end else begin
                            logic [31:0] lin_calc;
                            lin_calc       = auth_seg_linear ? auth_off : (segs[auth_seg].base + auth_off);
                            alin_r         <= lin_calc;
                            tlb_lin_addr_r <= lin_calc;
                            asplit_r       <= ({1'b0, lin_calc[11:0]} + {9'd0, auth_bytes}) > 13'h1000;
                            mstate         <= MS_CHK_P0;
                        end
                    end else if (fast_st_miss_launch) begin
                        // Direct MS_CHUNK_REQ launch for translated single-DW VGA/full-buffer stores (-2c per VGA store!)
                        akind_r    <= AUTH_WR;
                        asup_r     <= ex_vipt_supervisor;
                        aseg_lin_r <= 1'b1;
                        aseg_r     <= ex_vipt_seg;
                        aoff_r     <= ex_vipt_off;
                        abytes_r   <= ex_vipt_bytes;
                        awdata_r   <= {32'd0, ex_vipt_wdata};
                        ardata_r   <= 64'd0;
                        aidx_r     <= 4'd0;
                        alin_r     <= ex_vipt_lin;
                        p0_phys_r  <= ex_phys_raw;
                        p0_vga_r   <= ex_is_vga;
                        asplit_r   <= 1'b0;
                        mstate     <= MS_CHUNK_REQ;
                    end else if (fast_rd_miss_launch) begin
                        // Direct MS_CHUNK_REQ launch for translated single-DW VIPT load misses (-2c per D-cache miss!)
                        akind_r    <= AUTH_RD;
                        asup_r     <= ex_vipt_supervisor;
                        aseg_lin_r <= 1'b1;
                        aseg_r     <= ex_vipt_seg;
                        aoff_r     <= ex_vipt_off;
                        abytes_r   <= ex_vipt_bytes;
                        ardata_r   <= 64'd0;
                        aidx_r     <= 4'd0;
                        alin_r     <= vipt_probe_lin_r;
                        p0_phys_r  <= dcache_vipt_resolve_phys_addr_raw;
                        p0_vga_r   <= ex_load_vga;
                        asplit_r   <= 1'b0;
                        mstate     <= MS_CHUNK_REQ;
                    end else if (pf_ic_req && !ic_fast_hit && !ic_fast_busy) begin
                        ic_lin_r       <= pf_ic_lin;
                        tlb_lin_addr_r <= pf_ic_lin;
                        mstate         <= MS_IC_CHK;
                    end
                end

                // --- Page 0 Translation (registered segment check runs in parallel with TLB!) ---
                MS_CHK_P0: begin
                    // Latch seg-fault payload unconditionally (only read when auth_fault==1) to cut auth_seg_fault -> auth_fault_err|ena!
                    auth_fault_vec     <= auth_seg_vec;
                    auth_fault_has_err <= auth_seg_herr;
                    auth_fault_err     <= auth_seg_err;
                    if (auth_seg_fault) begin
                        auth_done  <= 1'b1;
                        auth_fault <= 1'b1;
                        mstate     <= MS_IDLE;
                    end else if (!cr0_pg) begin
                        logic [31:0] p1_l, la0, la1;
                        p1_l = {alin_r[31:12] + 20'd1, 12'h000};
                        la0  = a20_enable_r ? alin_r : (alin_r & ~32'h0010_0000);
                        la1  = a20_enable_r ? p1_l   : (p1_l & ~32'h0010_0000);
                        p0_phys_r <= alin_r;
                        p1_phys_r <= p1_l;
                        p0_vga_r  <= (la0[31:17] == 15'b0000_0000_0000_101);
                        p1_vga_r  <= (la1[31:17] == 15'b0000_0000_0000_101);
                        if (akind_r == AUTH_PROBE_W) begin
                            auth_done <= 1'b1;
                            mstate    <= MS_IDLE;
                        end else begin
                            mstate <= MS_CHUNK_REQ;
                        end
                    end else if (tlb_hit) begin
                        logic perm_ok;
                        perm_ok = (!auth_user_m || tlb_user) &&
                                  (!auth_is_wr || (!(auth_user_m || cr0_wp) || tlb_writable));
                        if (!perm_ok) begin
                            auth_done          <= 1'b1;
                            auth_fault         <= 1'b1;
                            auth_fault_vec     <= 8'd14;
                            auth_fault_has_err <= 1'b1;
                            auth_fault_err     <= {13'd0, auth_user_m, auth_is_wr, 1'b1};
                            auth_cr2_we        <= 1'b1;
                            auth_cr2_val       <= alin_r;
                            mstate             <= MS_IDLE;
                        end else if (auth_is_wr && !tlb_dirty) begin
                            // Need walker to set PTE.D = 1
                            pw_walk_req <= 1'b1;
                            pw_lin_addr <= alin_r;
                            pw_is_write <= 1'b1;
                            pw_cpl      <= asup_r ? 2'd0 : cpl;
                            mstate      <= MS_WALK_P0;
                        end else begin
                            p0_phys_r <= tlb_phys_addr;
                            p0_vga_r  <= tlb_is_vga_mem;
                            vipt_refill_valid <= 1'b1;
                            vipt_refill_lin   <= alin_r;
                            vipt_refill_pfn   <= tlb_phys_addr[31:12];
                            vipt_refill_w     <= tlb_writable;
                            vipt_refill_u     <= tlb_user;
                            vipt_refill_d     <= tlb_dirty;
                            if (asplit_r) begin
                                logic [31:0] p1_lin_n;
                                p1_lin_n        = {alin_r[31:12] + 20'd1, 12'h000};
                                ic_lin_r       <= p1_lin_n;
                                tlb_lin_addr_r <= p1_lin_n;
                                mstate         <= MS_CHK_P1;
                            end else if (akind_r == AUTH_PROBE_W) begin
                                auth_done <= 1'b1;
                                mstate    <= MS_IDLE;
                            end else begin
                                mstate <= MS_CHUNK_REQ;
                            end
                        end
                    end else begin
                        pw_walk_req <= 1'b1;
                        pw_lin_addr <= alin_r;
                        pw_is_write <= auth_is_wr;
                        pw_cpl      <= asup_r ? 2'd0 : cpl;
                        mstate      <= MS_WALK_P0;
                    end
                end

                MS_WALK_P0: begin
                    if (pw_done) begin
                        if (pw_fault) begin
                            auth_done          <= 1'b1;
                            auth_fault         <= 1'b1;
                            auth_fault_vec     <= 8'd14;
                            auth_fault_has_err <= 1'b1;
                            auth_fault_err     <= {13'd0, pw_fault_code};
                            auth_cr2_we        <= 1'b1;
                            auth_cr2_val       <= alin_r;
                            mstate             <= MS_IDLE;
                        end else begin
                            logic [31:0] pa_a20;
                            pa_a20    = a20_enable_r ? {pw_pfn, alin_r[11:0]} : ({pw_pfn, alin_r[11:0]} & ~32'h0010_0000);
                            p0_phys_r <= {pw_pfn, alin_r[11:0]};
                            p0_vga_r  <= (pa_a20[31:17] == 15'b0000_0000_0000_101);
                            if (asplit_r) begin
                                logic [31:0] p1_lin_n;
                                p1_lin_n        = {alin_r[31:12] + 20'd1, 12'h000};
                                ic_lin_r       <= p1_lin_n;
                                tlb_lin_addr_r <= p1_lin_n;
                                mstate         <= MS_CHK_P1;
                            end else if (akind_r == AUTH_PROBE_W) begin
                                auth_done <= 1'b1;
                                mstate    <= MS_IDLE;
                            end else begin
                                mstate <= MS_CHUNK_REQ;
                            end
                        end
                    end
                end

                // --- Page 1 Translation (for cross-4KB split accesses; ic_lin_r holds p1_lin) ---
                MS_CHK_P1: begin
                    if (tlb_hit) begin
                        logic perm_ok;
                        perm_ok = (!auth_user_m || tlb_user) &&
                                  (!auth_is_wr || (!(auth_user_m || cr0_wp) || tlb_writable));
                        if (!perm_ok) begin
                            auth_done          <= 1'b1;
                            auth_fault         <= 1'b1;
                            auth_fault_vec     <= 8'd14;
                            auth_fault_has_err <= 1'b1;
                            auth_fault_err     <= {13'd0, auth_user_m, auth_is_wr, 1'b1};
                            auth_cr2_we        <= 1'b1;
                            auth_cr2_val       <= ic_lin_r;
                            mstate             <= MS_IDLE;
                        end else if (auth_is_wr && !tlb_dirty) begin
                            pw_walk_req <= 1'b1;
                            pw_lin_addr <= ic_lin_r;
                            pw_is_write <= 1'b1;
                            pw_cpl      <= asup_r ? 2'd0 : cpl;
                            mstate      <= MS_WALK_P1;
                        end else begin
                            p1_phys_r <= tlb_phys_addr;
                            p1_vga_r  <= tlb_is_vga_mem;
                            if (akind_r == AUTH_PROBE_W) begin auth_done <= 1'b1; mstate <= MS_IDLE; end
                            else mstate <= MS_CHUNK_REQ;
                        end
                    end else begin
                        pw_walk_req <= 1'b1;
                        pw_lin_addr <= ic_lin_r;
                        pw_is_write <= auth_is_wr;
                        pw_cpl      <= asup_r ? 2'd0 : cpl;
                        mstate      <= MS_WALK_P1;
                    end
                end

                MS_WALK_P1: begin
                    if (pw_done) begin
                        if (pw_fault) begin
                            auth_done          <= 1'b1;
                            auth_fault         <= 1'b1;
                            auth_fault_vec     <= 8'd14;
                            auth_fault_has_err <= 1'b1;
                            auth_fault_err     <= {13'd0, pw_fault_code};
                            auth_cr2_we        <= 1'b1;
                            auth_cr2_val       <= ic_lin_r;
                            mstate             <= MS_IDLE;
                        end else begin
                            logic [31:0] pa_a20;
                            pa_a20    = a20_enable_r ? {pw_pfn, 12'h000} : ({pw_pfn, 12'h000} & ~32'h0010_0000);
                            p1_phys_r <= {pw_pfn, 12'h000};
                            p1_vga_r  <= (pa_a20[31:17] == 15'b0000_0000_0000_101);
                            if (akind_r == AUTH_PROBE_W) begin auth_done <= 1'b1; mstate <= MS_IDLE; end
                            else mstate <= MS_CHUNK_REQ;
                        end
                    end
                end

                // --- Dword-Aligned Chunk Loop (1..8 bytes, aligned or unaligned) ---
                MS_CHUNK_REQ: begin
                    achunk_r <= {1'b0, cur_chunk_len};
                    if (dcache_req_accepted) begin
                        if (akind_r == AUTH_WR) begin
                            if ((aidx_r + {1'b0, cur_chunk_len}) >= abytes_r) begin
                                if (!aseg_lin_r) begin
                                    dbg_match_r <= dbg_match_r | dbg_hits_comb;
                                    if ((dbg_hits_comb & dr7_en_mask) != 4'd0) dbg_trap_r <= 1'b1;
                                end
                                auth_done <= 1'b1;
                                mstate    <= MS_IDLE;
                            end else begin
                                aidx_r   <= aidx_r + {1'b0, cur_chunk_len};
                                awdata_r <= (cur_chunk_len == 3'd1) ? {8'd0,  awdata_r[63:8]}  :
                                            (cur_chunk_len == 3'd2) ? {16'd0, awdata_r[63:16]} :
                                            (cur_chunk_len == 3'd3) ? {24'd0, awdata_r[63:24]} :
                                                                      {32'd0, awdata_r[63:32]};
                            end
                        end else if (dcache_read_complete) begin
                            ardata_r <= chunk_rd_merged;
                            if ((aidx_r + {1'b0, cur_chunk_len}) >= abytes_r) begin
                                if (!aseg_lin_r) begin
                                    dbg_match_r <= dbg_match_r | dbg_hits_comb;
                                    if ((dbg_hits_comb & dr7_en_mask) != 4'd0) dbg_trap_r <= 1'b1;
                                end
                                auth_done    <= 1'b1;
                                mstate       <= MS_IDLE;
                            end else begin
                                aidx_r <= aidx_r + {1'b0, cur_chunk_len};
                            end
                        end else begin
                            mstate <= MS_CHUNK_WAIT;
                        end
                    end
                end

                MS_CHUNK_WAIT: begin
                    if (dcache_read_complete) begin
                        ardata_r <= chunk_rd_merged;
                        if ((aidx_r + achunk_r) >= abytes_r) begin
                            if (!aseg_lin_r) begin
                                dbg_match_r <= dbg_match_r | dbg_hits_comb;
                                if ((dbg_hits_comb & dr7_en_mask) != 4'd0) dbg_trap_r <= 1'b1;
                            end
                            auth_done    <= 1'b1;
                            mstate       <= MS_IDLE;
                        end else begin
                            aidx_r <= aidx_r + achunk_r;
                            mstate <= MS_CHUNK_REQ;
                        end
                    end
                end

                // --- I/O Port Chunk Loop ---
                MS_IO_REQ: begin
                    achunk_r <= {1'b0, cur_chunk_len};
                    if (dcache_req_accepted) begin
                        if (akind_r == AUTH_IO_WR) begin
                            if ((aidx_r + {1'b0, cur_chunk_len}) >= abytes_r) begin
                                auth_done <= 1'b1;
                                mstate    <= MS_IDLE;
                            end else begin
                                aidx_r   <= aidx_r + {1'b0, cur_chunk_len};
                                awdata_r <= (cur_chunk_len == 3'd1) ? {8'd0,  awdata_r[63:8]}  :
                                            (cur_chunk_len == 3'd2) ? {16'd0, awdata_r[63:16]} :
                                            (cur_chunk_len == 3'd3) ? {24'd0, awdata_r[63:24]} :
                                                                      {32'd0, awdata_r[63:32]};
                            end
                        end else if (dcache_read_complete) begin
                            ardata_r <= chunk_rd_merged;
                            if ((aidx_r + {1'b0, cur_chunk_len}) >= abytes_r) begin
                                auth_done    <= 1'b1;
                                mstate       <= MS_IDLE;
                            end else begin
                                aidx_r <= aidx_r + {1'b0, cur_chunk_len};
                            end
                        end else begin
                            mstate <= MS_IO_WAIT;
                        end
                    end
                end

                MS_IO_WAIT: begin
                    if (dcache_read_complete) begin
                        ardata_r <= chunk_rd_merged;
                        if ((aidx_r + achunk_r) >= abytes_r) begin
                            auth_done    <= 1'b1;
                            mstate       <= MS_IDLE;
                        end else begin
                            aidx_r <= aidx_r + achunk_r;
                            mstate <= MS_IO_REQ;
                        end
                    end
                end

                // --- Two-Pulse 486 INTA Cycle (addr=4, then addr=0) ---
                MS_INTA_1: begin
                    if (dcache_req_accepted) req_accepted_r <= 1'b1;
                    if (dcache_read_complete) begin
                        req_accepted_r <= 1'b0;
                        mstate         <= MS_INTA_2;
                    end
                end

                MS_INTA_2: begin
                    if (dcache_req_accepted) req_accepted_r <= 1'b1;
                    if (dcache_read_complete) begin
                        req_accepted_r <= 1'b0;
                        ardata_r       <= {56'd0, dcache_rdata[7:0]};
                        auth_done      <= 1'b1;
                        mstate         <= MS_IDLE;
                    end
                end

                // --- Instruction Prefetch Slow Path (ITLB miss only) ---
                MS_IC_CHK: begin
                    logic ic_user;
                    ic_user = (cpl == 2'd3);
                    if (tlb_hit) begin
                        if (ic_user && !tlb_user) begin
                            pf_ic_done_r   <= 1'b1;
                            pf_ic_pfault_r <= 1'b1;
                            pf_ic_pfcode_r <= {ic_user, 1'b0, 1'b1};
                            mstate         <= MS_IDLE;
                        end else begin
                            ic_phys_r <= tlb_phys_addr;
                            mstate    <= MS_IC_REQ;
                        end
                    end else begin
                        pw_walk_req <= 1'b1;
                        pw_lin_addr <= ic_lin_r;
                        pw_is_write <= 1'b0;
                        pw_cpl      <= cpl;
                        mstate      <= MS_IC_WALK;
                    end
                end

                MS_IC_WALK: begin
                    if (pw_done) begin
                        if (pw_fault) begin
                            pf_ic_done_r   <= 1'b1;
                            pf_ic_pfault_r <= 1'b1;
                            pf_ic_pfcode_r <= pw_fault_code;
                            mstate         <= MS_IDLE;
                        end else begin
                            ic_phys_r <= {pw_pfn, ic_lin_r[11:0]};
                            mstate    <= MS_IC_REQ;
                        end
                    end
                end

                MS_IC_REQ: begin
                    if (icache_req_accepted) begin
                        if (icache_req_complete) begin
                            mstate <= MS_IDLE;
                        end else begin
                            mstate <= MS_IC_WAIT;
                        end
                    end
                end

                MS_IC_WAIT: begin
                    if (icache_req_complete) begin
                        mstate <= MS_IDLE;
                    end
                end

                default: mstate <= MS_IDLE;
            endcase
        end
    end

    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (reset_n && ex_vipt_match_in && (vipt_tlb_ok_r || vipt_dcache_ok_r) &&
            (ex_vipt_load_req || ex_vipt_store_req) && (vipt_probe_lin_r != ex_vipt_lin)) begin
            $fatal(1, "z486_mmu_arb: ex_vipt_match_in=1 but vipt_probe_lin_r=%08X != ex_vipt_lin=%08X",
                   vipt_probe_lin_r, ex_vipt_lin);
        end
    end
    // synthesis translate_on

endmodule
