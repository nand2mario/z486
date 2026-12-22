//
// z486x Prefetch Queue (32B) + 512-Entry M10K BTB + 4-Entry RSB + 2-Line Loop Cache
// Optimized for Cyclone V Fmax (flat 4-level barrel-aligned refill, 0 FF arrays in BTB).
//
`include "z486_platform.svh"
`include "z486_types.svh"

(* altera_attribute = "-name QII_AUTO_PACKED_REGISTERS NORMAL" *)
module z486_btb_pf (
    input  logic         clk,
    input  logic         reset_n,

    // Segment & coherence context
    input  logic [31:0]  cs_base,
    input  logic [31:0]  cs_limit,
    input  logic         pf_hold,             // Hold new icache launches while CS/PM transition is in flight

    // EX authoritative flush (mispredict, far branch, exception, interrupt, SMC)
    input  logic         ex_flush_valid,
    input  logic [31:0]  ex_flush_eip,
    input  logic         ex_flush_wait_drain, // Hold fetch until store queue drains on SMC
    input  logic         ex_flush_rsb_keep,   // Preserve/restore RSB pointers on non-CALL/RET branch mispredict
    input  logic [1:0]   ex_flush_rsb_sp,
    input  logic [2:0]   ex_flush_rsb_cnt,
    input  logic         stores_drained,

    // EX branch resolution -> BTB & GShare PHT update
    input  logic         ex_br_valid,
    input  logic [31:0]  ex_br_eip,
    input  logic         ex_br_taken,
    input  logic         ex_br_is_ind,
    input  logic         ex_br_is_cond,
    input  logic [31:0]  ex_br_tgt,
    input  logic [1:0]   ex_br_old_ctr,
    input  logic [11:0]  ex_br_pht_idx,

    // D1 speculative branch redirect + RSB push/pop + GHR update
    input  logic         d1_consume_valid,
    input  logic [3:0]   d1_consume_len,      // 1..15 bytes consumed from ibuf
    input  logic         d1_redirect_valid,   // D1 predicted taken branch (JMP/CALL/RET/Jcc)
    input  logic [31:0]  d1_redirect_eip,
    input  logic [3:0]   d1_redirect_lane4,
    input  logic         d1_back_ok,          // Fast 0-bubble short backward rel8 loop hint
    input  logic [4:0]   d1_back_dist5,
    input  logic         d1_fwd_ok,           // Fast 0-bubble short forward rel8 skip hint
    input  logic [4:0]   d1_fwd_dist5,
    input  logic         d1_cond_br_valid,
    input  logic         d1_cond_br_taken,
    input  logic         d1_rsb_push,
    input  logic [31:0]  d1_rsb_push_eip,
    input  logic         d1_rsb_pop,

    // Self-modifying code snoop from EX commits + fast pure-FF page guard for D2 chaining
    input  logic         smc_wr_valid,
    input  logic [31:0]  smc_wr_lin,
    output logic         smc_hit_out,
    input  logic         ex_store_blk_valid,
    input  logic [25:0]  ex_store_blk_in,
    output logic         smc_chain_guard_out,

    // Output 12-byte window + precomputed prefix flags to D1
    output logic [5:0]   ibuf_count,          // 0..32 valid entries in queue
    output logic [31:0]  d1_eip_out,          // Architectural EIP of ibuf_bytes[0]
    output logic [7:0]   ibuf_bytes [0:11],
    output logic         ibuf_b0_is_pfx,      // Registered predecode of is_pfx(ibuf_bytes[0])
    output logic         ibuf_b1_is_pfx,      // Registered predecode of is_pfx(ibuf_bytes[1])
    output logic         ibuf_b0_is_0f,       // Registered predecode of (ibuf_bytes[0] == 8'h0F)
    output logic         ibuf_b0_is_66,       // Registered predecode of (ibuf_bytes[0] == 8'h66)
    output logic         ibuf_b0_is_67,       // Registered predecode of (ibuf_bytes[0] == 8'h67)
    output logic         ibuf_b0_mrm0,        // Fill-time predecoded 1B has_modrm
    output logic [2:0]   ibuf_b0_imm0,        // Fill-time predecoded 1B imm class (0..7)
    output logic [2:0]   ibuf_b0_p1,          // Fill-time predecoded 0F {mrm1, ik4, ik1}
    output logic         ibuf_b1_mrm0,
    output logic [2:0]   ibuf_b1_imm0,
    output logic [2:0]   ibuf_b1_p1,
    output logic         ibuf_fault_valid,    // 1 if tail byte [ibuf_count-1] is a fetch fault marker
    output logic [1:0]   ibuf_fault_kind,     // 1=#GP(0) CS limit, 2=#PF
    output logic [31:0]  ibuf_pf_lin,
    output logic [2:0]   ibuf_pf_code,

    // BTB, GShare PHT & RSB prediction outputs aligned with d1_eip_out
    output logic         btb_hit_out,
    output logic         btb_take_out,
    output logic [1:0]   btb_ctr_out,
    output logic [11:0]  btb_pht_idx_out,
    output logic         btb_ind_valid_out,
    output logic [31:0]  btb_ind_tgt_out,
    output logic         rsb_valid_out,
    output logic [31:0]  rsb_tgt_out,
    output logic [1:0]   rsb_sp_out,
    output logic [2:0]   rsb_cnt_out,

    // Instruction cache / MMU line fetch interface
    output logic         pf_ic_req,
    output logic [31:0]  pf_ic_lin,
    input  logic         pf_ic_accepted,
    input  logic         pf_ic_done,
    input  logic         pf_ic_pfault,
    input  logic [2:0]   pf_ic_pfcode,
    input  logic [127:0] pf_ic_line
);

    // -------------------------------------------------------------------------
    // 512-Entry Synchronous M10K BTB (zero FF valid/ctr arrays; 9-bit init sweep)
    // Entry [41:0] = {valid(1), ind_v(1), tag[5:0], ctr[1:0], tgt[31:0]}
    // -------------------------------------------------------------------------
    `Z486_BLOCK_RAM_NO_RW_CHECK reg [41:0] btb_mem [0:511];
    logic [41:0] btb_q;
    logic [8:0]  btb_rd_idx;

    logic        btb_init_done;
    logic [8:0]  btb_init_idx;

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            btb_init_done <= 1'b0;
            btb_init_idx  <= 9'd0;
        end else if (!btb_init_done) begin
            btb_init_idx <= btb_init_idx + 9'd1;
            if (btb_init_idx == 9'h1FF) btb_init_done <= 1'b1;
        end
    end

    wire [8:0] ex_btb_idx = ex_br_eip[8:0];
    wire [5:0] ex_btb_tag = ex_br_eip[14:9] ^ ex_br_eip[20:15];
    wire [1:0] ex_new_ctr = ex_br_taken
                          ? ((ex_br_old_ctr == 2'd3) ? 2'd3 : (ex_br_old_ctr + 2'd1))
                          : ((ex_br_old_ctr == 2'd0) ? 2'd0 : (ex_br_old_ctr - 2'd1));

    wire        btb_we    = !btb_init_done || ex_br_valid;
    wire [8:0]  btb_waddr = !btb_init_done ? btb_init_idx : ex_btb_idx;
    wire [41:0] btb_wdata = !btb_init_done ? 42'd0
                                           : {1'b1, ex_br_is_ind, ex_btb_tag, ex_new_ctr, ex_br_tgt};

    // -------------------------------------------------------------------------
    // 4K x 2-bit Synchronous M10K GShare PHT (+1 M10K; 12-bit spec/arch GHR)
    // -------------------------------------------------------------------------
    `Z486_BLOCK_RAM_NO_RW_CHECK reg [1:0] pht_mem [0:4095];
    initial begin
        for (int i = 0; i < 4096; i++) pht_mem[i] = 2'b01;
    end
    logic [11:0] spec_ghr, arch_ghr;
    logic [1:0]  pht_q;
    logic [11:0] pht_idx_q;
    logic [11:0] pht_rd_idx;

    // -------------------------------------------------------------------------
    // 4-Entry Return Stack Buffer (RSB)
    // -------------------------------------------------------------------------
    logic [31:0] rsb_stk [0:3];
    logic [1:0]  rsb_sp;
    logic [2:0]  rsb_cnt;
    logic        rsb_push_q;
    logic [31:0] rsb_push_eip_q;

    wire [1:0] rsb_top_idx = rsb_sp - 2'd1;
    wire [1:0] rsb_eff_sp  = rsb_push_q ? (rsb_sp + 2'd1) : rsb_sp;
    wire [2:0] rsb_eff_cnt = rsb_push_q ? ((rsb_cnt < 3'd4) ? (rsb_cnt + 3'd1) : 3'd4) : rsb_cnt;
    assign rsb_valid_out = rsb_push_q || (rsb_cnt != 3'd0);
    assign rsb_tgt_out   = rsb_push_q ? rsb_push_eip_q : rsb_stk[rsb_top_idx];
    assign rsb_sp_out    = rsb_eff_sp;
    assign rsb_cnt_out   = rsb_eff_cnt;

    // -------------------------------------------------------------------------
    // 32-Byte Circular Ring Instruction Buffer (decouples D1 consume from q_data!)
    // -------------------------------------------------------------------------
    function automatic logic is_pfx_or_0f(input logic [7:0] b);
        begin
            case (b)
                8'h0F, 8'h26, 8'h2E, 8'h36, 8'h3E, 8'h64, 8'h65,
                8'h66, 8'h67, 8'hF0, 8'hF2, 8'hF3: is_pfx_or_0f = 1'b1;
                default:                           is_pfx_or_0f = 1'b0;
            endcase
        end
    endfunction

    function automatic logic is_mrm0_fn(input logic [7:0] b);
        begin
            is_mrm0_fn = ((b[7:6] == 2'b00) && !b[2]) ||
                         (b == 8'h62) || (b == 8'h63) || (b == 8'h69) || (b == 8'h6B) ||
                         (b[7:4] == 4'h8) ||
                         (b == 8'hC0) || (b == 8'hC1) || (b[7:2] == 6'b1100_01) ||
                         (b[7:2] == 6'b1101_00) || (b[7:3] == 5'b1101_1) ||
                         (b[7:1] == 7'b1111_011) || (b[7:1] == 7'b1111_111);
        end
    endfunction

    function automatic logic [2:0] imm0_class_fn(input logic [7:0] b);
        begin
            if (b[7:1] == 7'b1111_011)           imm0_class_fn = 3'd7; // F6/F7
            else if (b == 8'h9A || b == 8'hEA)   imm0_class_fn = 3'd6; // far
            else if (b[7:2] == 6'b1010_00)       imm0_class_fn = 3'd5; // asz (moffs)
            else if (((b[7:6] == 2'b00) && (b[2:0] == 3'd5)) ||
                     (b[7:3] == 5'b1011_1) ||
                     (b == 8'h68) || (b == 8'h69) || (b == 8'h81) || (b == 8'hA9) ||
                     (b == 8'hC7) || (b == 8'hE8) || (b == 8'hE9))
                                                 imm0_class_fn = 3'd4; // osz
            else if (b == 8'hC8)                 imm0_class_fn = 3'd3; // ENTER (3B)
            else if (b == 8'hC2 || b == 8'hCA)   imm0_class_fn = 3'd2; // RET imm16 (2B)
            else if (((b[7:6] == 2'b00) && (b[2:0] == 3'd4)) ||
                     (b[7:4] == 4'h7) || (b[7:3] == 5'b1011_0) || (b[7:3] == 5'b1110_0) ||
                     (b == 8'h6A) || (b == 8'h6B) || (b == 8'h80) || (b == 8'h82) || (b == 8'h83) ||
                     (b == 8'hA8) || (b == 8'hC0) || (b == 8'hC1) || (b == 8'hC6) || (b == 8'hCD) ||
                     (b == 8'hD4) || (b == 8'hD5) || (b == 8'hEB))
                                                 imm0_class_fn = 3'd1; // 1B
            else                                 imm0_class_fn = 3'd0; // 0B
        end
    endfunction

    function automatic logic [2:0] p1_predec_fn(input logic [7:0] b);
        logic mrm, ik4, ik1;
        begin
            mrm = (b[7:2] == 6'b0000_00) ||
                  ((b[7:4] == 4'h2) && (b[3:0] <= 4'd4 || b[3:0] == 4'd6)) ||
                  (b[7:4] == 4'h9) ||
                  (b == 8'hA3) || (b == 8'hA4) || (b == 8'hA5) ||
                  (b == 8'hAB) || (b == 8'hAC) || (b == 8'hAD) || (b == 8'hAF) ||
                  (b[7:3] == 5'b1011_0) ||
                  ((b[7:4] == 4'hB) && (b[3:0] >= 4'hA)) ||
                  (b[7:1] == 7'b1100_000);
            ik4 = (b[7:4] == 4'h8);
            ik1 = (b == 8'hA4) || (b == 8'hAC) || (b == 8'hBA);
            p1_predec_fn = {mrm, ik4, ik1};
        end
    endfunction

    logic [7:0]  q_data   [0:31];
    logic [31:0] q_is_pfx, q_is_0f, q_is_66, q_is_67;
    logic [31:0] q_mrm0;
    logic [2:0]  q_imm0   [0:31];
    logic [2:0]  q_p1     [0:31];
    (* preserve *) logic [4:0] rd_ptr;
    (* preserve, maxfan = 24 *) logic [4:0] rd_ptr_d1;
    logic [4:0] wr_ptr;
    wire d1_cons_f    /* synthesis keep */ = d1_consume_valid;
    wire d1_cons_rd   /* synthesis keep */ = d1_consume_valid;
    wire d1_cons_eip  = d1_consume_valid;
    wire d1_cons_btb  = d1_consume_valid;
    (* keep, maxfan = 16 *) wire d1_redir_f = d1_redirect_valid;
    wire d1_redir_rd  /* synthesis keep */ = d1_redirect_valid;
    wire d1_redir_eip = d1_redirect_valid;
    wire d1_redir_btb = d1_redirect_valid;
    logic [5:0]  q_cnt;
    logic [5:0]  q_hist_cnt;        // Valid consumed history bytes immediately before d1_eip
    logic [31:0] pf_eip;
    (* preserve *) logic [31:0] d1_eip;
    logic        fault_stopped;
    logic [1:0]  fault_kind_r;
    logic        wait_smc_drain;

    logic        req_inflight;
    logic        req_mmu_owned;
    logic        req_discard;
    logic [31:0] req_eip_lat;
    logic [31:0] req_lin_lat;
    logic [31:0] pf_fault_lin_r;
    logic [2:0]  pf_fault_code_r;

    assign ibuf_count       = q_cnt;
    assign d1_eip_out       = d1_eip;
    assign ibuf_fault_valid = fault_stopped;
    assign ibuf_fault_kind  = fault_kind_r;
    assign ibuf_pf_lin      = pf_fault_lin_r;
    assign ibuf_pf_code     = pf_fault_code_r;

    // Dedicated low-fanout rd_ptr_d1 drives critical D1 bytes [0..3] with ZERO +1 block adder (wired +4 rotation!)
    logic [7:0] q_data_b1 [0:31];
    logic [7:0] rd_s1_d1  [0:6];
    logic [7:0] rd_s1_hi  [4:14];
    always_comb begin
        for (int s = 0; s < 32; s++)
            q_data_b1[s] = q_data[(s + 4) & 31];
        for (int i = 0; i < 4; i++)
            rd_s1_d1[i] = q_data[{rd_ptr_d1[4:2], 2'(i)}];
        for (int i = 0; i < 3; i++)
            rd_s1_d1[4 + i] = q_data_b1[{rd_ptr_d1[4:2], 2'(i)}];
        for (int i = 4; i < 15; i++) begin
            logic [2:0] blk3;
            blk3        = rd_ptr[4:2] + 3'(i >> 2);
            rd_s1_hi[i] = q_data[{blk3, 2'(i & 3)}];
        end
        for (int k = 0; k < 4; k++) begin
            case (rd_ptr_d1[1:0])
                2'd0: ibuf_bytes[k] = rd_s1_d1[k];
                2'd1: ibuf_bytes[k] = rd_s1_d1[k + 1];
                2'd2: ibuf_bytes[k] = rd_s1_d1[k + 2];
                default: ibuf_bytes[k] = rd_s1_d1[k + 3];
            endcase
        end
        for (int k = 4; k < 12; k++) begin
            case (rd_ptr[1:0])
                2'd0: ibuf_bytes[k] = rd_s1_hi[k];
                2'd1: ibuf_bytes[k] = rd_s1_hi[k + 1];
                2'd2: ibuf_bytes[k] = rd_s1_hi[k + 2];
                default: ibuf_bytes[k] = rd_s1_hi[k + 3];
            endcase
        end
    end
    // Wired +1 rotation avoids `rd_ptr_d1 + 1` adder before ALL b1 32:1 predecode muxes!
    wire [31:0] q_is_pfx_r1 = {q_is_pfx[0], q_is_pfx[31:1]};
    wire [31:0] q_mrm0_r1   = {q_mrm0[0],   q_mrm0[31:1]};
    logic [2:0] q_imm0_r1 [0:31];
    logic [2:0] q_p1_r1   [0:31];
    always_comb begin
        for (int i = 0; i < 32; i++) begin
            q_imm0_r1[i] = q_imm0[(i + 1) & 31];
            q_p1_r1[i]   = q_p1[(i + 1) & 31];
        end
    end
    assign ibuf_b0_is_pfx = q_is_pfx[rd_ptr_d1];
    assign ibuf_b1_is_pfx = q_is_pfx_r1[rd_ptr_d1];
    assign ibuf_b0_is_0f  = q_is_0f[rd_ptr_d1];
    assign ibuf_b0_is_66  = q_is_66[rd_ptr_d1];
    assign ibuf_b0_is_67  = q_is_67[rd_ptr_d1];
    assign ibuf_b0_mrm0   = q_mrm0[rd_ptr_d1];
    assign ibuf_b0_imm0   = q_imm0[rd_ptr_d1];
    assign ibuf_b0_p1     = q_p1[rd_ptr_d1];
    assign ibuf_b1_mrm0   = q_mrm0_r1[rd_ptr_d1];
    assign ibuf_b1_imm0   = q_imm0_r1[rd_ptr_d1];
    assign ibuf_b1_p1     = q_p1_r1[rd_ptr_d1];

    // Pre-decode 16 fill lanes ONCE for prefix & opcode-length metadata (shared across q_*[s] and q_*[s+16])
    logic [15:0] fill_is_pfx_w, fill_is_0f_w, fill_is_66_w, fill_is_67_w, fill_mrm0_w;
    logic [2:0]  fill_imm0_w [0:15];
    logic [2:0]  fill_p1_w   [0:15];
    always_comb begin
        for (int i = 0; i < 16; i++) begin
            logic [7:0] fb;
            fb               = pf_ic_line[i*8 +: 8];
            fill_is_pfx_w[i] = is_pfx_or_0f(fb);
            fill_is_0f_w[i]  = (fb == 8'h0F);
            fill_is_66_w[i]  = (fb == 8'h66);
            fill_is_67_w[i]  = (fb == 8'h67);
            fill_mrm0_w[i]   = is_mrm0_fn(fb);
            fill_imm0_w[i]   = imm0_class_fn(fb);
            fill_p1_w[i]     = p1_predec_fn(fb);
        end
    end

    // Carry-select next D1 EIP + dedicated 9-bit BTB index adder (decoupled from 32-bit EIP carry!)
    wire [27:0] d1_eip_hi_inc = d1_eip[31:4] + 28'd1;
    wire [4:0]  d1_eip_lo_sum = {1'b0, d1_eip[3:0]} + {1'b0, d1_consume_len};
    (* maxfan = 12 *) wire d1_eip_lo_carry = d1_eip_lo_sum[4];
    wire [31:0] d1_seq_eip    = {d1_eip_lo_carry ? d1_eip_hi_inc : d1_eip[31:4], d1_eip_lo_sum[3:0]};
    wire [11:0] d1_seq_btb12  = d1_eip[11:0] + {8'd0, d1_consume_len};
    wire [11:0] next_eip12_c  = ex_flush_valid ? ex_flush_eip[11:0] :
                                d1_redir_btb   ? d1_redirect_eip[11:0] :
                                d1_cons_btb    ? d1_seq_btb12 :
                                                 d1_eip[11:0];
    wire [11:0] arch_ghr_next = (ex_br_valid && ex_br_is_cond) ? {arch_ghr[10:0], ex_br_taken} : arch_ghr;
    wire [11:0] pht_ghr_c     = ex_flush_valid ? arch_ghr_next : spec_ghr;
    assign btb_rd_idx         = next_eip12_c[8:0];
    assign pht_rd_idx         = next_eip12_c ^ pht_ghr_c;

    always_ff @(posedge clk) begin
        if (btb_we) btb_mem[btb_waddr] <= btb_wdata;
        btb_q <= btb_mem[btb_rd_idx];
        if (ex_br_valid && ex_br_is_cond) pht_mem[ex_br_pht_idx] <= ex_new_ctr;
        pht_q     <= pht_mem[pht_rd_idx];
        pht_idx_q <= pht_rd_idx;
    end

    wire [5:0] d1_btb_tag    = d1_eip[14:9] ^ d1_eip[20:15];
    wire       btb_tag_match = btb_init_done && btb_q[41] && (btb_q[39:34] == d1_btb_tag);
    assign btb_hit_out       = btb_tag_match;
    assign btb_take_out      = btb_tag_match && pht_q[1];
    assign btb_ctr_out       = pht_q;
    assign btb_pht_idx_out   = pht_idx_q;
    assign btb_ind_valid_out = btb_tag_match && btb_q[40];
    assign btb_ind_tgt_out   = btb_q[31:0];

    // Pure-FF 64B-block SMC snoop + chain guard (zero stale-cycle cs_base!=0 flushes, saves 28 FFs + 32b adder!)
    wire [25:0] d1_approx_blk = cs_base[31:6] + d1_eip[31:6] - 26'd1;
    wire [25:0] smc_blk_diff  = smc_wr_lin[31:6] - d1_approx_blk;
    wire        smc_win_hit   = (smc_blk_diff[25:2] == 24'd0);
    wire [27:0] smc_req_diff  = req_lin_lat[31:4] - smc_wr_lin[31:4];
    wire        smc_hit_req   = req_inflight && ((smc_req_diff == 28'd0) || (smc_req_diff == 28'd1));
    assign smc_hit_out        = smc_wr_valid && (smc_win_hit || smc_hit_req);

    wire [25:0] req_blk_diff  = req_lin_lat[31:6] - ex_store_blk_in;
    wire [25:0] grd_blk_diff  = ex_store_blk_in - d1_approx_blk;
    wire smc_blk_match        = (grd_blk_diff[25:2] == 24'd0) ||
                                (req_inflight && (req_blk_diff[25:1] == 25'd0));
    assign smc_chain_guard_out = ex_store_blk_valid && smc_blk_match;

    // Flat 1-step line alignment & CS-limit trim pre-registered on direct_ic_ok (severs cs_limit -> 32b sub -> q_hist_cnt!)
    wire [31:0] pf_lin_now            = cs_base + pf_eip;
    wire        cs_limit_exceeded_now = (pf_eip > cs_limit);
    wire        use_ic_ret            = req_inflight && pf_ic_done && !req_discard && !pf_ic_pfault;

    wire [4:0]  next_avail_cnt = 5'd16 - {1'b0, pf_lin_now[3:0]};
    wire [31:0] next_rem_lim   = cs_limit - pf_eip;
    wire        next_lim_fits  = !cs_limit_exceeded_now &&
                                 ((next_rem_lim[31:4] != 28'd0) ||
                                  ({1'b0, next_avail_cnt} <= ({2'b00, next_rem_lim[3:0]} + 6'd1)));
    logic [4:0] next_fill_push_cnt;
    logic       next_fill_hit_lim;
    always_comb begin
        if (cs_limit_exceeded_now) begin
            next_fill_push_cnt = 5'd1;
            next_fill_hit_lim  = 1'b1;
        end else if (next_lim_fits) begin
            next_fill_push_cnt = next_avail_cnt;
            next_fill_hit_lim  = 1'b0;
        end else begin
            next_fill_push_cnt = {1'b0, next_rem_lim[3:0]} + 5'd2;
            next_fill_hit_lim  = 1'b1;
        end
    end
    logic [4:0] fill_push_cnt;
    logic       fill_hit_lim;

    // Direct 16-lane fill alignment shared across q_data[k] & q_data[k+16] (zero 128b ShiftRight0!)
    wire  [3:0] sh_amt = d1_cons_f ? d1_consume_len : 4'd0;

    wire        ic_pf_ret  = req_inflight && pf_ic_done && !req_discard && pf_ic_pfault;
    wire        lim_marker = !pf_hold && !req_inflight && !fault_stopped && !wait_smc_drain &&
                             (q_cnt <= 6'd16) && cs_limit_exceeded_now;
    wire        use_fill   = ic_pf_ret || use_ic_ret || lim_marker;
    wire  [4:0] eff_f_cnt  = (ic_pf_ret || lim_marker) ? 5'd1 : (use_ic_ret ? fill_push_cnt : 5'd0);

    logic       w_en [0:31];
    always_comb begin
        for (int s = 0; s < 32; s++) begin
            logic [4:0] rel_s;
            rel_s   = 5'(s) - wr_ptr;
            w_en[s] = (rel_s < fill_push_cnt);
        end
    end

    // Keep smc_wr_valid & d1_redir_f completely off pf_ic_req -> z486_mmu_arb/l1_icache!
    // Threshold q_cnt <= 15 avoids launching a wasted prefetch on a freshly filled 16B line;
    // any rare same-cycle D1 redirect sets req_discard <= 1'b1 cleanly in the sequential block.
    wire direct_ic_ok = !pf_hold && !fault_stopped && !wait_smc_drain && !req_inflight &&
                        (q_cnt <= 6'd15) && !cs_limit_exceeded_now;
    wire can_issue_ic = !ex_flush_valid && direct_ic_ok;

    assign pf_ic_req = (req_inflight && !req_mmu_owned && !req_discard) || can_issue_ic;
    assign pf_ic_lin = req_inflight ? req_lin_lat : pf_lin_now;

    // 0-bubble in-buffer backward/forward short redirect inside 32B ring q_data (allowed even while req_inflight
    // as long as new_cnt <= 16, keeping pf_ic_done completely off d1_ibuf_hit -> rd_ptr/d1_eip!)
    wire [5:0]  back_new_cnt         = q_cnt + {1'b0, d1_back_dist5};
    wire [5:0]  fwd_new_cnt          = q_cnt - {1'b0, d1_fwd_dist5};
    wire [5:0]  ibuf_max_cnt         = (req_inflight || direct_ic_ok) ? 6'd16 : 6'd32;
    wire        ibuf_no_fault        = !fault_stopped && !lim_marker;
    wire        d1_back_hit          = ibuf_no_fault && d1_back_ok &&
                                       ({1'b0, d1_back_dist5} <= q_hist_cnt) &&
                                       (back_new_cnt <= ibuf_max_cnt);
    wire        d1_fwd_hit           = ibuf_no_fault && d1_fwd_ok &&
                                       ({1'b0, d1_fwd_dist5} < q_cnt) &&
                                       (fwd_new_cnt <= ibuf_max_cnt);
    wire        d1_ibuf_hit          = d1_back_hit || d1_fwd_hit;
    wire [4:0]  d1_ibuf_ptr          = d1_fwd_hit ? (rd_ptr + d1_fwd_dist5) : (rd_ptr - d1_back_dist5);

    // Unconditional next-rd_ptr mux eliminates slow LAB clock-enable (ena) setup + routing on Family 1!
    // Dedicated d1_redir_rd / d1_cons_rd keeps prevent Quartus sharing 58-fanout pf_eip CE node with rd_ptr_next.
    logic [4:0] rd_ptr_next;
    always_comb begin
        if (ex_flush_valid)      rd_ptr_next = {1'b0, cs_base[3:0] + ex_flush_eip[3:0]};
        else if (d1_redir_rd)    rd_ptr_next = d1_ibuf_hit ? {d1_ibuf_ptr[4], d1_redirect_lane4} : {1'b0, d1_redirect_lane4};
        else if (d1_cons_rd)     rd_ptr_next = rd_ptr + {1'b0, d1_consume_len};
        else                     rd_ptr_next = rd_ptr;
    end

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            rd_ptr          <= 5'd0;
            rd_ptr_d1       <= 5'd0;
            wr_ptr          <= 5'd0;
            q_cnt           <= 6'd0;
            q_hist_cnt      <= 6'd0;
            spec_ghr        <= 12'd0;
            arch_ghr        <= 12'd0;
            pf_eip          <= 32'h0000_FFF0;
            d1_eip          <= 32'h0000_FFF0;
            fault_stopped   <= 1'b0;
            fault_kind_r    <= 2'd0;
            wait_smc_drain  <= 1'b0;
            req_inflight    <= 1'b0;
            req_mmu_owned   <= 1'b0;
            req_discard     <= 1'b0;
            req_eip_lat     <= 32'd0;
            req_lin_lat     <= 32'd0;
            fill_push_cnt   <= 5'd0;
            fill_hit_lim    <= 1'b0;
            pf_fault_lin_r  <= 32'd0;
            pf_fault_code_r <= 3'd0;
            rsb_sp          <= 2'd0;
            rsb_cnt         <= 3'd0;
            rsb_push_q      <= 1'b0;
            rsb_push_eip_q  <= 32'd0;
            for (int i = 0; i < 4; i++) rsb_stk[i] <= 32'd0;
            for (int i = 0; i < 32; i++) begin
                q_data[i] <= 8'd0;
                q_imm0[i] <= 3'd0;
                q_p1[i]   <= 3'd0;
            end
            q_is_pfx        <= 32'd0;
            q_is_0f         <= 32'd0;
            q_is_66         <= 32'd0;
            q_is_67         <= 32'd0;
            q_mrm0          <= 32'd0;
        end else begin
            rd_ptr           <= rd_ptr_next;
            rd_ptr_d1        <= rd_ptr_next;

            if (wait_smc_drain && stores_drained) begin
                wait_smc_drain <= 1'b0;
            end

            // Only accept new direct_ic_ok when can_issue_ic (no wasted L1I cycle on d1_redir_f / ex_flush_valid!)
            if ((req_inflight || can_issue_ic) && pf_ic_accepted) begin
                req_inflight  <= 1'b1;
                req_mmu_owned <= 1'b1;
            end

            if (req_inflight && pf_ic_done) begin
                req_inflight  <= 1'b0;
                req_mmu_owned <= 1'b0;
                req_discard   <= 1'b0;
            end

            // Decouple 64-bit req_eip_lat/req_lin_lat CE from D1 redirect / EX flush cones!
            if (direct_ic_ok) begin
                req_eip_lat   <= pf_eip;
                req_lin_lat   <= pf_lin_now;
                fill_push_cnt <= next_fill_push_cnt;
                fill_hit_lim  <= next_fill_hit_lim;
            end

            // Decouple q_data[0..31] FF clock-enables from D1 redirect / EX flush cones!
            if (use_ic_ret) begin
                for (int s = 0; s < 32; s++) begin
                    if (w_en[s]) begin
                        q_data[s]   <= pf_ic_line[s[3:0]*8 +: 8];
                        q_is_pfx[s] <= fill_is_pfx_w[s[3:0]];
                        q_is_0f[s]  <= fill_is_0f_w[s[3:0]];
                        q_is_66[s]  <= fill_is_66_w[s[3:0]];
                        q_is_67[s]  <= fill_is_67_w[s[3:0]];
                        q_mrm0[s]   <= fill_mrm0_w[s[3:0]];
                        q_imm0[s]   <= fill_imm0_w[s[3:0]];
                        q_p1[s]     <= fill_p1_w[s[3:0]];
                    end
                end
            end

            // Dedicated d1_eip update with isolated d1_cons_eip / d1_redir_eip CE (zero coupling to rd_ptr!)
            if (ex_flush_valid) begin
                d1_eip <= ex_flush_eip;
            end else if (d1_redir_eip) begin
                d1_eip <= d1_redirect_eip;
            end else if (d1_cons_eip) begin
                d1_eip <= d1_seq_eip;
            end

            if (ex_br_valid && ex_br_is_cond)
                arch_ghr <= {arch_ghr[10:0], ex_br_taken};
            if (ex_flush_valid)
                spec_ghr <= arch_ghr_next;
            else if (d1_cond_br_valid)
                spec_ghr <= {spec_ghr[10:0], d1_cond_br_taken};

            if (ex_flush_valid) begin
                logic       wait_dr;
                logic [3:0] fl_lane;
                wait_dr        = ex_flush_wait_drain && !stores_drained;
                fl_lane        = cs_base[3:0] + ex_flush_eip[3:0];
                wr_ptr         <= {1'b0, fl_lane};
                q_cnt          <= 6'd0;
                q_hist_cnt     <= 6'd0;
                pf_eip         <= ex_flush_eip;
                fault_stopped  <= 1'b0;
                wait_smc_drain <= wait_dr;
                rsb_sp         <= ex_flush_rsb_keep ? ex_flush_rsb_sp  : 2'd0;
                rsb_cnt        <= ex_flush_rsb_keep ? ex_flush_rsb_cnt : 3'd0;
                rsb_push_q     <= 1'b0;
                if (req_inflight && !pf_ic_done) begin
                    if (req_mmu_owned || pf_ic_accepted) begin
                        req_discard <= 1'b1;
                    end else begin
                        req_inflight  <= 1'b0;
                        req_mmu_owned <= 1'b0;
                        req_discard   <= 1'b0;
                    end
                end else if (direct_ic_ok && pf_ic_accepted) begin
                    req_discard <= 1'b1;
                end
            end else begin
                // Algebraic factoring: compute redirect (pure-FF q_cnt) & sequential (q_cnt+eff_f_cnt) history caps
                // strictly in parallel BEFORE d1_redir_f arrives (cuts 6b sub + cmp off d1_redir_f -> q_hist_cnt!)
                logic [5:0] norm_cnt_c, norm_cap_c, pre_hist_norm_c;
                logic [5:0] redir_cap_c, pre_hist_redir_c, hist_fwd_c, hist_back_c;
                norm_cnt_c       = q_cnt + {1'b0, eff_f_cnt};
                norm_cap_c       = 6'd32 - norm_cnt_c;
                pre_hist_norm_c  = (q_hist_cnt > norm_cap_c) ? norm_cap_c : q_hist_cnt;
                redir_cap_c      = 6'd32 - q_cnt;
                pre_hist_redir_c = (q_hist_cnt > redir_cap_c) ? redir_cap_c : q_hist_cnt;
                // Pre-compute redirect history sums BEFORE d1_redir_f (cuts Add63 off d1_redir_f -> q_hist_cnt!)
                hist_fwd_c       = pre_hist_norm_c + {1'b0, d1_fwd_dist5};
                hist_back_c      = pre_hist_norm_c - {1'b0, d1_back_dist5};

                if (d1_redir_f) begin
                    // synthesis translate_off
                    if (d1_redirect_lane4 !== (cs_base[3:0] + d1_redirect_eip[3:0])) begin
                        $fatal(1, "z486_btb_pf: d1_redirect_lane4=%0h != %0h",
                               d1_redirect_lane4, cs_base[3:0] + d1_redirect_eip[3:0]);
                    end
                    if (d1_ibuf_hit && (d1_ibuf_ptr[3:0] !== d1_redirect_lane4)) begin
                        $fatal(1, "z486_btb_pf: d1_ibuf_ptr=%0h != lane4=%0h", d1_ibuf_ptr, d1_redirect_lane4);
                    end
                    // synthesis translate_on
                    if (d1_ibuf_hit) begin
                        if (use_fill) begin
                            wr_ptr <= wr_ptr + eff_f_cnt;
                        end
                        if (ic_pf_ret) begin
                            fault_kind_r  <= 2'd2;
                            fault_stopped <= 1'b1;
                        end else if (use_ic_ret) begin
                            if (fill_hit_lim) begin
                                fault_kind_r  <= 2'd1;
                                fault_stopped <= 1'b1;
                            end else begin
                                pf_eip <= req_eip_lat + {27'd0, fill_push_cnt};
                            end
                        end
                        q_cnt      <= (d1_fwd_hit ? fwd_new_cnt : back_new_cnt) + {1'b0, eff_f_cnt};
                        q_hist_cnt <= d1_fwd_hit ? hist_fwd_c : hist_back_c;
                    end else begin
                        wr_ptr        <= {1'b0, d1_redirect_lane4};
                        q_cnt         <= 6'd0;
                        q_hist_cnt    <= 6'd0;
                        pf_eip        <= d1_redirect_eip;
                        fault_stopped <= 1'b0;
                        if (req_inflight && !pf_ic_done) begin
                            if (req_mmu_owned || pf_ic_accepted) begin
                                req_discard <= 1'b1;
                            end else begin
                                req_inflight  <= 1'b0;
                                req_mmu_owned <= 1'b0;
                                req_discard   <= 1'b0;
                            end
                        end else if (direct_ic_ok && pf_ic_accepted) begin
                            req_discard <= 1'b1;
                        end
                    end
                end else begin
                    if (use_fill) begin
                        wr_ptr <= wr_ptr + eff_f_cnt;
                    end

                    if (ic_pf_ret) begin
                        fault_kind_r    <= 2'd2;
                        fault_stopped   <= 1'b1;
                    end else if (use_ic_ret) begin
                        // synthesis translate_off
                        if (req_lin_lat[3:0] != wr_ptr[3:0]) begin
                            $fatal(1, "z486_btb_pf: wr_ptr[3:0]=%0d != req_lin_lat[3:0]=%0d", wr_ptr[3:0], req_lin_lat[3:0]);
                        end
                        // synthesis translate_on
                        if (fill_hit_lim) begin
                            fault_kind_r  <= 2'd1;
                            fault_stopped <= 1'b1;
                        end else begin
                            pf_eip <= req_eip_lat + {27'd0, fill_push_cnt};
                        end
                    end else if (lim_marker) begin
                        fault_kind_r  <= 2'd1;
                        fault_stopped <= 1'b1;
                    end else if (can_issue_ic) begin
                        req_inflight <= 1'b1;
                        req_discard  <= 1'b0;
                    end

                    q_cnt      <= norm_cnt_c - {2'b00, sh_amt};
                    q_hist_cnt <= pre_hist_norm_c + {2'b00, sh_amt};
                end
            end

            // Decouple pf_fault_lin_r / pf_fault_code_r from d1_redir_f (only read when fault_stopped==1!)
            if (ic_pf_ret) begin
                pf_fault_lin_r  <= req_lin_lat;
                pf_fault_code_r <= pf_ic_pfcode;
            end

            // 1-stage pipelined RSB push (severs 128 FFs of rsb_stk[0..3] from rd_ptr_d1 / d1_redir_f!)
            if (!ex_flush_valid) begin
                logic rsb_pop_now;
                rsb_pop_now = d1_redir_f && !d1_rsb_push && d1_rsb_pop;
                if (rsb_push_q) begin
                    rsb_stk[rsb_sp] <= rsb_push_eip_q;
                end
                if (rsb_push_q && !rsb_pop_now) begin
                    rsb_sp <= rsb_sp + 2'd1;
                    if (rsb_cnt < 3'd4) rsb_cnt <= rsb_cnt + 3'd1;
                end else if (!rsb_push_q && rsb_pop_now && (rsb_cnt != 3'd0)) begin
                    rsb_sp  <= rsb_sp - 2'd1;
                    rsb_cnt <= rsb_cnt - 3'd1;
                end
                rsb_push_q <= ((d1_redir_f && d1_rsb_push) || (!d1_redir_f && d1_cons_f && d1_rsb_push));
                if ((d1_redir_f || d1_cons_f) && d1_rsb_push) begin
                    rsb_push_eip_q <= d1_rsb_push_eip;
                end
            end
        end
    end

    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (reset_n) begin
            if (q_cnt > 6'd32)
                $fatal(1, "z486_btb_pf: q_cnt overflow %0d", q_cnt);
            if ((q_cnt + q_hist_cnt) > 6'd32)
                $fatal(1, "z486_btb_pf: q_cnt(%0d)+q_hist_cnt(%0d) > 32", q_cnt, q_hist_cnt);
            if (!fault_stopped && (5'(rd_ptr + q_cnt[4:0]) !== wr_ptr))
                $fatal(1, "z486_btb_pf: rd_ptr(%0d)+q_cnt(%0d) != wr_ptr(%0d) d1_eip=%h pf_eip=%h", rd_ptr, q_cnt, wr_ptr, d1_eip, pf_eip);
            if (!fault_stopped && ((d1_eip + {26'd0, q_cnt}) !== pf_eip))
                $fatal(1, "z486_btb_pf: d1_eip(%h)+q_cnt(%0d) != pf_eip(%h)", d1_eip, q_cnt, pf_eip);
        end
    end
    // synthesis translate_on

endmodule
