//
// z486x EU3 Direct x87 Coprocessor Wrapper (replaces 80386 F8/FC x87_bridge.sv)
// Preserves instance hierarchy `x87.gen_x87.control` and `cosim_x87_idle` DPI export
// for compatibility with the full-system co-simulation host.
//
`include "z486_platform.svh"
`include "z486_types.svh"

(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE AREA; -name QII_AUTO_PACKED_REGISTERS NORMAL" *)
module z486_eu3_x87 #(
    parameter ENABLE_X87 = 0
) (
    input  logic        clk,
    input  logic        reset_n,
    input  logic        x87_off,
    input  logic        x87_ignne,
    input  logic        intr_unmasked,   // Allows FERR#/IRQ13 interruptible wait when CR0.NE=0

    // Current architectural context
    input  logic [31:0] cr0,
    input  logic [31:0] macro_eip,
    input  logic [15:0] cs_sel,
    input  logic        osz32,
    input  logic [10:0] mar_fop,
    input  logic        mar_fop_nonwaiting,
    input  logic        mar_fop_updates_ptrs,
    input  logic [2:0]  eff_seg,
    input  logic [15:0] eff_seg_sel,
    input  logic [31:0] ea_off,

    // Pre-memory-operand check for EU_X87 uops (`#NM` / waiting `#MF` before `[EA]` `#PF/#GP`)
    input  logic        pre_chk_req,
    input  logic        pre_chk_has_mem,
    output logic        pre_chk_ready,
    output logic        pre_chk_fault,
    output logic [7:0]  pre_chk_vec,
    output logic        pre_chk_irq_abort,
    output logic        pre_chk_noop_skip, // x87_off && !CR0.EM: skip entire ESC instruction

    // EU3 uop / SYS_WAIT_FPU execution port
    input  logic        start,
    input  logic        is_wait_fpu,     // 1 = SYS_WAIT_FPU (9B), 0 = OP_X87_DISPATCH
    input  logic        prep_probe_w_ok, // VIPT write-permission probe already verified in EX_RUN
    input  logic [14:0] sub_op,          // X87_CMD .. X87_ENV_LOAD
    input  logic [31:0] src_a,
    input  logic [31:0] src_b,
    input  logic [31:0] t2_in,

    // Zero-bubble 1-cycle register ESC / X87_COMMIT_POP / FST32 and 2-cycle m32fp direct launch ports
    input  logic        fast_reg_fire,
    input  logic        fast_reg_is_pop,
    input  logic        fast_m32_fire,
    input  logic [31:0] fast_m32_data,
    output logic        fast_reg_ready,
    output logic        fast_pop_ready,
    output logic        fast_m32_ready,
    output logic        fast_fnstsw_ready,
    output logic [15:0] fast_status_word,

    output logic        busy,
    output logic        done,
    output logic        fault_valid,
    output logic [7:0]  fault_vec,
    output logic        irq_abort,       // Abort current WAIT/ESC to service unmasked FERR#/IRQ
    output logic [31:0] res_out,
    output logic        suppress_mem_wr,
    output logic        t0_we,
    output logic [31:0] t0_out,
    output logic        t123_we,
    output logic [31:0] t1_out,
    output logic [31:0] t2_out,
    output logic [31:0] t3_out,

    // Memory client port for X87_PREP_STORE write-probe and X87_ENV_SAVE / X87_ENV_LOAD
    output logic        xmem_req,
    output logic        xmem_wr,
    output logic        xmem_probe_w,
    output logic [2:0]  xmem_seg,
    output logic [31:0] xmem_off,
    output logic [3:0]  xmem_bytes,      // 1, 2, 4, 8, 10
    output logic [31:0] xmem_wdata,
    input  logic        xmem_done,
    input  logic        xmem_fault,
    input  logic [31:0] xmem_rdata,

    output logic        x87_ferr,
    output logic [31:0] debug_state
);

    wire eff_off = !ENABLE_X87 || x87_off;

    logic        cmd_valid;
    logic [10:0] cmd_fop;
    wire         cmd_ready;
    logic        direct_m32_valid;
    logic        direct_cmd_is_m32;
    logic [10:0] direct_m32_fop;
    logic [31:0] direct_m32_data;
    logic        word_in_valid;
    logic  [3:0] word_in_be;
    logic [31:0] word_in_data;
    wire         word_in_ready;
    logic        read_req_valid;
    logic        read_req_data_port;
    logic  [3:0] read_req_be;
    wire         read_req_ready;
    wire         read_resp_valid;
    wire  [31:0] read_resp_data;
    wire         busy_n;
    wire         pereq;
    wire         error_n;
    wire         queue_safe;
    wire         idle_cmd_ready;
    wire         st32_cmd_ready;
    wire         direct_m32_slot_ready;
    wire  [15:0] status_word_out;
    logic        suppress_store_pop;
    logic        direct_st32_req;
    wire         fast_st32_valid;
    wire  [31:0] fast_st32_data;
    wire         fast_st32_sup;

    generate
        if (ENABLE_X87) begin : gen_x87
            x87_control control (
                .clk                (clk),
                .reset              (!reset_n),
                .cmd_valid          (cmd_valid),
                .cmd_fop            (cmd_fop),
                .cmd_ready          (cmd_ready),
                .direct_m32_valid   (direct_m32_valid),
                .direct_cmd_is_m32  (direct_cmd_is_m32),
                .direct_m32_fop     (direct_m32_fop),
                .direct_m32_data    (direct_m32_data),
                .direct_m32_ready   (),
                .word_in_valid      (word_in_valid),
                .word_in_be         (word_in_be),
                .word_in_data       (word_in_data),
                .word_in_ready      (word_in_ready),
                .read_req_valid     (read_req_valid),
                .read_req_data_port (read_req_data_port),
                .read_req_be        (read_req_be),
                .read_req_ready      (read_req_ready),
                .read_resp_valid    (read_resp_valid),
                .read_resp_data     (read_resp_data),
                .busy_n             (busy_n),
                .pereq              (pereq),
                .error_n            (error_n),
                .queue_safe         (queue_safe),
                .idle_cmd_ready     (idle_cmd_ready),
                .st32_cmd_ready     (st32_cmd_ready),
                .direct_m32_slot_ready (direct_m32_slot_ready),
                .status_word_out    (status_word_out),
                .suppress_store_pop (suppress_store_pop),
                .direct_st32_req    (direct_st32_req),
                .fast_st32_valid    (fast_st32_valid),
                .fast_st32_data     (fast_st32_data),
                .fast_st32_sup      (fast_st32_sup),
                .debug_state        (debug_state)
            );
        end else begin : gen_no_x87
            assign cmd_ready        = 1'b1;
            assign word_in_ready    = 1'b1;
            assign read_req_ready   = 1'b1;
            assign read_resp_valid  = 1'b0;
            assign read_resp_data   = 32'd0;
            assign busy_n           = 1'b1;
            assign pereq            = 1'b0;
            assign error_n          = 1'b1;
            assign queue_safe       = 1'b0;
            assign idle_cmd_ready   = 1'b1;
            assign st32_cmd_ready   = 1'b1;
            assign direct_m32_slot_ready = 1'b0;
            assign status_word_out  = 16'h0000;
            assign fast_st32_valid  = 1'b0;
            assign fast_st32_data   = 32'd0;
            assign fast_st32_sup    = 1'b0;
            assign debug_state      = 32'h8000_0000;
        end
    endgenerate

    // Use pure-FF idle_cmd_ready so ctl_settled/pre_chk_ready never depend on cmd_fop -> ex_uop.imm15!
    wire ctl_settled = idle_cmd_ready && busy_n && !pereq;
    assign x87_ferr = !eff_off && !error_n && !cr0[5]; // CR0.NE == 0 drives FERR#

    // Saved 80386/486 CPU-side FPU pointers for FNSTENV/FNSAVE/FLDENV/FRSTOR
    logic [31:0] fip_r, fdp_r;
    logic [15:0] fcs_r, fds_r;
    logic [10:0] fop_r;

    wire [2:0] esc_op = mar_fop[10:8];
    wire [7:0] esc_mrm = mar_fop[7:0];
    wire [1:0] esc_mod = mar_fop[7:6];
    wire [2:0] esc_reg = mar_fop[5:3];

    // Pre-decoded pure-FF bits from AG (severs ex_mar.opcode -> fop_nonwaiting -> pre_chk_fault -> m_first_cyc_r!)
    wire fop_nonwaiting   = mar_fop_nonwaiting;
    wire fop_updates_ptrs = mar_fop_updates_ptrs;

    // Combinational pre-memory check (before `[EA]` load/store in EX)
    always_comb begin
        pre_chk_ready     = 1'b1;
        pre_chk_fault     = 1'b0;
        pre_chk_vec       = 8'd0;
        pre_chk_irq_abort = 1'b0;
        pre_chk_noop_skip = 1'b0;

        if (pre_chk_req) begin
            if (eff_off) begin
                if (cr0[2]) begin // CR0.EM
                    pre_chk_fault = 1'b1;
                    pre_chk_vec   = 8'd7;
                end else begin
                    pre_chk_noop_skip = 1'b1;
                end
            end else if (cr0[2] || cr0[3]) begin // CR0.EM || CR0.TS
                pre_chk_fault = 1'b1;
                pre_chk_vec   = 8'd7;
            end else if (pre_chk_has_mem && !fop_nonwaiting) begin
                // Can bypass wait if ctl_queue_safe_r (registered local copy of queue_safe; breaks x87_control -> z486 EX STA!)
                if (!ctl_queue_safe_r) begin
                    if (!ctl_settled_r) begin
                        pre_chk_ready = 1'b0;
                    end else if (!error_n) begin
                        if (cr0[5]) begin // CR0.NE -> #MF (16)
                            pre_chk_fault = 1'b1;
                            pre_chk_vec   = 8'd16;
                        end else if (!x87_ignne) begin
                            if (intr_unmasked_r) pre_chk_irq_abort = 1'b1;
                            else                 pre_chk_ready     = 1'b0;
                        end
                    end
                end
            end
        end
    end

    typedef enum logic [4:0] {
        XS_IDLE         = 5'd0,
        XS_WAIT_SETTLE  = 5'd1,
        XS_POST_CMD     = 5'd2,
        XS_PUSH_WORD    = 5'd3,
        XS_WAIT_RX_DONE = 5'd4,
        XS_RD_STATUS    = 5'd5,
        XS_WAIT_STATUS  = 5'd6,
        XS_PREP_PROBE_W = 5'd7,
        XS_PREP_CMD     = 5'd8,
        XS_PREP_RD      = 5'd9,
        XS_PREP_WAIT_RD = 5'd10,
        XS_ENV_PROBE_W  = 5'd11,
        XS_ENV_CMD      = 5'd12,
        XS_ENV_SV_FIFO  = 5'd13,
        XS_ENV_SV_WAIT  = 5'd14,
        XS_ENV_SV_MEM   = 5'd15,
        XS_ENV_SV_MEM_W = 5'd16,
        XS_ENV_LD_MEM   = 5'd17,
        XS_ENV_LD_MEM_W = 5'd18,
        XS_ENV_LD_FIFO  = 5'd19,
        XS_ENV_WAIT_END = 5'd20,
        XS_ST32_CMD     = 5'd21,
        XS_ST32_WAIT    = 5'd22
    } xstate_t;

    xstate_t     xstate;
    logic [3:0]  sub4_r;
    logic        wait_only_r;
    logic        fop_nonwaiting_r;
    logic        fop_updates_ptrs_r;
    logic        prep_probe_ok_r;
    logic [10:0] fop_lat;
    logic        osz32_lat;
    logic [2:0]  seg_lat;
    logic [31:0] a_lat, b_lat;
    logic [15:0] c16_lat;
    logic [31:0] res32_r;
    logic        t0_bit_r;
    logic [1:0]  wcnt_lat, widx_r;
    logic [3:0]  last_be_lat;
    logic [4:0]  env_idx_r;
    logic        env_full_r;
    wire  [14:0] sub_r = {11'd0, sub4_r};
    assign res_out = res32_r;
    assign t0_out  = {31'd0, t0_bit_r};
    // Alias t1/t2/t3_out onto a_lat/b_lat/c16_lat (idle during XS_PREP_WAIT_RD -> saves 96 FFs + muxes!)
    assign t1_out  = a_lat;
    assign t2_out  = b_lat;
    assign t3_out  = {16'd0, c16_lat};

    // Single shared 32-bit xmem_off adder across XS_WAIT_SETTLE(ENV_PROBE), XS_ENV_SV_MEM, and XS_ENV_LD_MEM!
    logic [6:0] xmem_rel7_c;
    always_comb begin
        if (xstate == XS_WAIT_SETTLE) begin
            xmem_rel7_c = (osz32_lat ? 7'd27 : 7'd13) + ((esc_op == 3'd5) ? 7'd80 : 7'd0);
        end else if (env_idx_r < 5'd7) begin
            xmem_rel7_c = osz32_lat ? {env_idx_r, 2'b00} : {1'b0, env_idx_r, 1'b0};
        end else begin
            xmem_rel7_c = (osz32_lat ? 7'd28 : 7'd14) + {5'(env_idx_r - 5'd7), 2'b00};
        end
    end
    wire [31:0] xmem_env_off_c = a_lat + {25'd0, xmem_rel7_c};

    assign busy = (xstate != XS_IDLE);

    wire [3:0] prep_store_sb =
        (esc_op == 3'd7 && (esc_reg == 3'd2 || esc_reg == 3'd3))      ? 4'd2 :
        (esc_op == 3'd1 || (esc_op == 3'd3 && esc_reg != 3'd7))       ? 4'd4 :
        (esc_op == 3'd5 || (esc_op == 3'd7 && esc_reg == 3'd7))       ? 4'd8 : 4'd10;

    // Registered settled & slot-ready flags break BOTH x87_control -> z486 EX STA
    // AND the x87_control -> z486_eu3_x87 -> x87_control round-trip loop!
    (* preserve *) logic ctl_idle_r, ctl_idle_noerr_r, ctl_settled_r, ctl_slot_ready_r, ctl_queue_safe_r, ctl_st32_ready_r;
    logic intr_unmasked_r;
    wire  x87_any_req = cmd_valid || direct_m32_valid || word_in_valid || read_req_valid;
    always_ff @(posedge clk) begin
        if (!reset_n) begin
            ctl_idle_r       <= 1'b0;
            ctl_idle_noerr_r <= 1'b0;
            ctl_settled_r    <= 1'b0;
            ctl_slot_ready_r <= 1'b0;
            ctl_queue_safe_r <= 1'b0;
            ctl_st32_ready_r <= 1'b0;
            intr_unmasked_r  <= 1'b0;
        end else begin
            ctl_idle_r       <= idle_cmd_ready && !x87_any_req;
            ctl_idle_noerr_r <= idle_cmd_ready && error_n && !x87_any_req;
            ctl_settled_r    <= ctl_settled    && !x87_any_req;
            ctl_slot_ready_r <= direct_m32_slot_ready && !cmd_valid && ((xstate == XS_IDLE) || (xstate == XS_WAIT_SETTLE));
            ctl_queue_safe_r <= queue_safe && !cmd_valid && (xstate == XS_IDLE);
            ctl_st32_ready_r <= st32_cmd_ready && !x87_any_req;
            intr_unmasked_r  <= intr_unmasked;
        end
    end

    // Pure-FF ready flags for zero-bubble direct launch from EX_RUN / EX_EXEC_CORE
    // (reg_fop_queueable is pre-decoded into ex_x87_is_cmd_reg_r in AG -> 0 ex_mar.opcode cone on fast_reg_ready!)
    wire reg_fop_queueable = !((esc_op == 3'd7) && (esc_mrm == 8'hE0)) &&
                             !((esc_op == 3'd3) && (esc_mrm >= 8'hE0) && (esc_mrm <= 8'hE4));
    wire fast_base_ok      = (xstate == XS_IDLE) && !eff_off && !(cr0[2] || cr0[3]);
    assign fast_reg_ready    = fast_base_ok && (ctl_idle_noerr_r || ctl_slot_ready_r);
    assign fast_pop_ready    = fast_base_ok && (ctl_idle_r || ctl_slot_ready_r);
    assign fast_m32_ready    = fast_base_ok && ctl_slot_ready_r;
    assign fast_fnstsw_ready = fast_base_ok && ctl_settled_r;
    assign fast_status_word  = status_word_out;

    wire fop_lat_is_m32 = (fop_lat[7:6] != 2'b11) &&
                          ((fop_lat[10:8] == 3'd0) || ((fop_lat[10:8] == 3'd1) && (fop_lat[5:3] == 3'd0)) ||
                           (fop_lat[10:8] == 3'd2) || ((fop_lat[10:8] == 3'd3) && (fop_lat[5:3] == 3'd0)));
    wire fop_lat_reg_q  = (fop_lat[7:6] == 2'b11) &&
                          !((fop_lat[10:8] == 3'd7) && (fop_lat[7:0] == 8'hE0)) &&
                          !((fop_lat[10:8] == 3'd3) && (fop_lat[7:0] >= 8'hE0) && (fop_lat[7:0] <= 8'hE4));
    wire ws_need_err_chk = wait_only_r || ((sub_r != X87_COMMIT_POP) && !fop_nonwaiting_r);
    wire ws_err_ok       = !(ws_need_err_chk && !error_n && !cr0[2]) || x87_ignne;
    wire ws_direct_m32   = !wait_only_r && (sub_r == X87_CMD) && fop_lat_is_m32 && ctl_slot_ready_r;
    wire ws_direct_reg   = !wait_only_r && (sub_r == X87_CMD) && fop_lat_reg_q && !ctl_idle_r && ctl_slot_ready_r;
    wire ws_direct_cmd   = !wait_only_r && !ws_direct_m32 && !ws_direct_reg && ws_err_ok &&
                           ((ctl_idle_r &&
                             ((sub_r == X87_CMD) || (sub_r == X87_COMMIT_POP) ||
                              (sub_r == X87_FNSTSW_AX) || (sub_r == X87_FNSTCW) ||
                              (sub_r == X87_FNSTSW_MEM) || (sub_r == X87_FLDCW) ||
                              ((sub_r == X87_PREP_STORE) && prep_probe_ok_r))) ||
                            (ctl_st32_ready_r && (sub_r == X87_ST32) && prep_probe_ok_r));

    // Combinational handshakes to x87_control: XS_IDLE always enqueues via MLAB cmdq so cmd_fop is pure FF fop_lat (-4.5 ns)!
    always_comb begin
        cmd_valid          = 1'b0;
        cmd_fop            = fop_lat;
        direct_st32_req    = 1'b0;
        direct_m32_valid   = 1'b0;
        direct_cmd_is_m32  = 1'b1;
        direct_m32_fop     = (xstate == XS_IDLE) ? (fast_reg_is_pop ? 11'h7C0 : mar_fop) : fop_lat;
        direct_m32_data    = (xstate == XS_IDLE) ? (fast_m32_fire ? fast_m32_data : src_a) : a_lat;
        word_in_valid      = 1'b0;
        word_in_be         = 4'hF;
        word_in_data       = a_lat;
        read_req_valid     = 1'b0;
        read_req_data_port = 1'b0;
        read_req_be        = 4'hF;

        case (xstate)
            XS_IDLE: begin
                if (fast_m32_fire) begin
                    direct_m32_valid  = 1'b1;
                    direct_cmd_is_m32 = 1'b1;
                end else if (fast_reg_fire) begin
                    direct_m32_valid  = 1'b1;
                    direct_cmd_is_m32 = 1'b0;
                end else if (start && !eff_off && !is_wait_fpu && !(cr0[2] || cr0[3])) begin
                    if ((sub_op == X87_CMD) && (esc_mod != 2'b11) &&
                        ((esc_op == 3'd0) || ((esc_op == 3'd1) && (esc_reg == 3'd0)) ||
                         (esc_op == 3'd2) || ((esc_op == 3'd3) && (esc_reg == 3'd0))) &&
                        ctl_slot_ready_r) begin
                        direct_m32_valid  = 1'b1;
                        direct_cmd_is_m32 = 1'b1;
                    end else if ((sub_op == X87_CMD) && (esc_mod == 2'b11) && reg_fop_queueable &&
                                 (ctl_idle_noerr_r || ctl_slot_ready_r)) begin
                        direct_m32_valid  = 1'b1;
                        direct_cmd_is_m32 = 1'b0;
                    end
                end
            end
            XS_WAIT_SETTLE: begin
                if (ws_direct_m32) begin
                    direct_m32_valid  = 1'b1;
                    direct_cmd_is_m32 = 1'b1;
                end else if (ws_direct_reg) begin
                    direct_m32_valid  = 1'b1;
                    direct_cmd_is_m32 = 1'b0;
                end else if (ws_direct_cmd) begin
                    cmd_valid       = 1'b1;
                    direct_st32_req = (sub_r == X87_ST32);
                end
            end
            XS_POST_CMD, XS_PREP_CMD, XS_ENV_CMD: begin
                cmd_valid = 1'b1;
            end
            XS_ST32_CMD: begin
                cmd_valid       = 1'b1;
                direct_st32_req = 1'b1;
            end
            XS_PUSH_WORD: begin
                word_in_valid = 1'b1;
                word_in_be    = ((widx_r + 2'd1) == wcnt_lat) ? last_be_lat : 4'hF;
                word_in_data  = (widx_r == 2'd0) ? a_lat : ((widx_r == 2'd1) ? b_lat : {16'd0, c16_lat});
            end
            XS_RD_STATUS: begin
                read_req_valid     = 1'b1;
                read_req_data_port = 1'b0;
                read_req_be        = 4'h3;
            end
            XS_PREP_RD: begin
                read_req_valid     = 1'b1;
                read_req_data_port = 1'b1;
                read_req_be        = ((widx_r + 2'd1) == wcnt_lat) ? last_be_lat : 4'hF;
            end
            XS_ENV_SV_FIFO: begin
                read_req_valid     = 1'b1;
                read_req_data_port = 1'b1;
                read_req_be        = (env_idx_r < 5'd7) ? 4'h3 : 4'hF;
            end
            XS_ENV_LD_FIFO: begin
                word_in_valid = 1'b1;
                word_in_be    = (env_idx_r < 5'd7) ? 4'h3 : 4'hF;
                word_in_data  = b_lat;
            end
            default: ;
        endcase
    end

    logic cap_ip_c, cap_dp_c, cap_fop_imm_c, clr_ptrs_c;

    task automatic accept_settled_cmd_task(input logic allow_prep_store);
        logic [2:0] eop, ereg;
        begin
            if ((sub_r == X87_CMD) && fop_updates_ptrs_r) begin
                cap_ip_c = 1'b1;
                if (fop_lat[7:6] != 2'b11) cap_dp_c = 1'b1;
            end
            if (allow_prep_store && (sub_r == X87_ST32)) begin
                suppress_store_pop <= 1'b0;
                cap_ip_c           = 1'b1;
                cap_dp_c           = 1'b1;
                xstate             <= XS_ST32_WAIT;
            end else if (allow_prep_store && (sub_r == X87_PREP_STORE)) begin
                wcnt_lat           <= (prep_store_sb == 4'd10) ? 2'd3 : (prep_store_sb == 4'd8) ? 2'd2 : 2'd1;
                last_be_lat        <= (prep_store_sb == 4'd2 || prep_store_sb == 4'd10) ? 4'h3 : 4'hF;
                suppress_store_pop <= 1'b1;
                cap_ip_c           = 1'b1;
                cap_dp_c           = 1'b1;
                widx_r             <= 2'd0;
                xstate             <= XS_PREP_RD;
            end else if (sub_r == X87_COMMIT_POP) begin
                xstate <= XS_WAIT_RX_DONE;
            end else if (sub_r == X87_FNSTSW_AX || sub_r == X87_FNSTCW || sub_r == X87_FNSTSW_MEM) begin
                xstate <= XS_RD_STATUS;
            end else if (sub_r == X87_FLDCW) begin
                wcnt_lat    <= 2'd1;
                last_be_lat <= 4'h3;
                widx_r      <= 2'd0;
                xstate      <= XS_PUSH_WORD;
            end else if (fop_lat[7:6] == 2'b11) begin
                done   <= 1'b1;
                xstate <= XS_IDLE;
            end else begin
                eop  = fop_lat[10:8];
                ereg = fop_lat[5:3];
                if (eop == 3'd6 || (eop == 3'd7 && ereg == 3'd0)) begin
                    wcnt_lat <= 2'd1; last_be_lat <= 4'h3;
                end else if (eop == 3'd0 || eop == 3'd1 || eop == 3'd2 || (eop == 3'd3 && ereg == 3'd0)) begin
                    wcnt_lat <= 2'd1; last_be_lat <= 4'hF;
                end else if (eop == 3'd4 || eop == 3'd5 || (eop == 3'd7 && ereg == 3'd5)) begin
                    wcnt_lat <= 2'd2; last_be_lat <= 4'hF;
                end else begin
                    wcnt_lat <= 2'd3; last_be_lat <= 4'h3;
                end
                widx_r <= 2'd0;
                xstate <= XS_PUSH_WORD;
            end
        end
    endtask

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            xstate             <= XS_IDLE;
            done               <= 1'b0;
            fault_valid        <= 1'b0;
            fault_vec          <= 8'd0;
            irq_abort          <= 1'b0;
            res32_r            <= 32'd0;
            suppress_mem_wr    <= 1'b0;
            t0_we              <= 1'b0;
            t0_bit_r           <= 1'b0;
            t123_we            <= 1'b0;
            suppress_store_pop <= 1'b0;
            xmem_req           <= 1'b0;
            xmem_wr            <= 1'b0;
            xmem_probe_w       <= 1'b0;
            xmem_seg           <= 3'd0;
            xmem_off           <= 32'd0;
            xmem_bytes         <= 4'd0;
            xmem_wdata         <= 32'd0;
            fip_r              <= 32'd0;
            fdp_r              <= 32'd0;
            fcs_r              <= 16'd0;
            fds_r              <= 16'd0;
            fop_r              <= 11'd0;
            sub4_r             <= 4'd0;
            wait_only_r        <= 1'b0;
            fop_nonwaiting_r   <= 1'b0;
            fop_updates_ptrs_r <= 1'b0;
            prep_probe_ok_r    <= 1'b0;
            fop_lat            <= 11'd0;
            osz32_lat          <= 1'b0;
            seg_lat            <= 3'd0;
            a_lat              <= 32'd0;
            b_lat              <= 32'd0;
            c16_lat            <= 16'd0;
            wcnt_lat           <= 2'd0;
            widx_r             <= 2'd0;
            last_be_lat        <= 4'hF;
            env_idx_r          <= 5'd0;
            env_full_r         <= 1'b0;
        end else begin
            done            <= 1'b0;
            fault_valid     <= 1'b0;
            irq_abort       <= 1'b0;
            suppress_mem_wr <= 1'b0;
            t0_we           <= 1'b0;
            t123_we         <= 1'b0;
            cap_ip_c         = 1'b0;
            cap_dp_c         = 1'b0;
            cap_fop_imm_c    = 1'b0;
            clr_ptrs_c       = 1'b0;

            case (xstate)
                XS_IDLE: begin
                    suppress_store_pop <= 1'b0;
                    if (fast_m32_fire) begin
                        cap_ip_c      = 1'b1;
                        cap_dp_c      = 1'b1;
                        cap_fop_imm_c = 1'b1;
                    end else if (fast_reg_fire) begin
                        if (!fast_reg_is_pop && fop_updates_ptrs) begin
                            cap_ip_c      = 1'b1;
                            cap_fop_imm_c = 1'b1;
                        end
                    end else if (start) begin
                        wait_only_r        <= is_wait_fpu;
                        fop_nonwaiting_r   <= fop_nonwaiting;
                        fop_updates_ptrs_r <= fop_updates_ptrs;
                        prep_probe_ok_r    <= prep_probe_w_ok;
                        sub4_r          <= sub_op[3:0];
                        fop_lat     <= (sub_op == X87_COMMIT_POP) ? 11'h7C0 : mar_fop;
                        osz32_lat   <= osz32;
                        seg_lat     <= eff_seg;
                        a_lat       <= src_a;
                        b_lat       <= src_b;
                        c16_lat     <= t2_in[15:0];

                        if (eff_off) begin
                            if (is_wait_fpu) begin
                                if (cr0[1] && cr0[3]) begin // MP && TS
                                    fault_valid <= 1'b1;
                                    fault_vec   <= 8'd7;
                                end
                                done <= 1'b1;
                            end else if (cr0[2]) begin // EM
                                fault_valid <= 1'b1;
                                fault_vec   <= 8'd7;
                                done        <= 1'b1;
                            end else begin
                                suppress_mem_wr <= 1'b1;
                                if (sub_op == X87_PREP_STORE) begin
                                    t0_we    <= 1'b1;
                                    t0_bit_r <= 1'b0;
                                end
                                done <= 1'b1;
                            end
                        end else if (is_wait_fpu) begin
                            if (cr0[1] && cr0[3]) begin // MP && TS -> #NM
                                fault_valid <= 1'b1;
                                fault_vec   <= 8'd7;
                                done        <= 1'b1;
                            end else begin
                                xstate <= XS_WAIT_SETTLE;
                            end
                        end else if (cr0[2] || cr0[3]) begin // ESC: EM || TS -> #NM
                            fault_valid <= 1'b1;
                            fault_vec   <= 8'd7;
                            done        <= 1'b1;
                        end else if ((sub_op == X87_FNSTSW_AX) && (esc_mrm != 8'hE0)) begin
                            fault_valid <= 1'b1;
                            fault_vec   <= 8'd6; // #UD on DF E1..EF
                            done        <= 1'b1;
                        end else if (((sub_op == X87_PREP_STORE) || (sub_op == X87_ST32)) && prep_probe_w_ok &&
                                     ctl_idle_r && (fop_nonwaiting || error_n)) begin
                            // Zero-probe store launch via registered CMD state (skips XS_WAIT_SETTLE + XS_PREP_PROBE_W!)
                            wcnt_lat           <= (prep_store_sb == 4'd10) ? 2'd3 : (prep_store_sb == 4'd8) ? 2'd2 : 2'd1;
                            last_be_lat        <= (prep_store_sb == 4'd2 || prep_store_sb == 4'd10) ? 4'h3 : 4'hF;
                            suppress_store_pop <= (sub_op == X87_PREP_STORE);
                            xstate             <= (sub_op == X87_ST32) ? XS_ST32_CMD : XS_PREP_CMD;
                        end else if (((sub_op == X87_PREP_STORE) || (sub_op == X87_ST32)) &&
                                     ctl_idle_r && (fop_nonwaiting || error_n)) begin
                            // Direct store write-probe launch skipping XS_WAIT_SETTLE (-1 cycle)!
                            wcnt_lat     <= (prep_store_sb == 4'd10) ? 2'd3 : (prep_store_sb == 4'd8) ? 2'd2 : 2'd1;
                            last_be_lat  <= (prep_store_sb == 4'd2 || prep_store_sb == 4'd10) ? 4'h3 : 4'hF;
                            xmem_req     <= 1'b1;
                            xmem_wr      <= 1'b0;
                            xmem_probe_w <= 1'b1;
                            xmem_seg     <= eff_seg;
                            xmem_off     <= ea_off;
                            xmem_bytes   <= prep_store_sb;
                            xstate       <= XS_PREP_PROBE_W;
                        end else if ((sub_op == X87_CMD) && (esc_mod != 2'b11) &&
                                     ((esc_op == 3'd0) || ((esc_op == 3'd1) && (esc_reg == 3'd0)) ||
                                      (esc_op == 3'd2) || ((esc_op == 3'd3) && (esc_reg == 3'd0))) &&
                                     ctl_slot_ready_r) begin
                            // Single-cycle direct_m32 launch!
                            cap_ip_c      = 1'b1;
                            cap_dp_c      = 1'b1;
                            cap_fop_imm_c = 1'b1;
                            done  <= 1'b1;
                        end else if ((sub_op == X87_CMD) && (esc_mod == 2'b11) && reg_fop_queueable &&
                                     (ctl_idle_noerr_r || ctl_slot_ready_r)) begin
                            // Single-cycle register ESC launch via 8-entry MLAB cmdq!
                            if (fop_updates_ptrs) begin
                                cap_ip_c      = 1'b1;
                                cap_fop_imm_c = 1'b1;
                            end
                            done <= 1'b1;
                        end else begin
                            xstate <= XS_WAIT_SETTLE;
                        end
                    end
                end

                XS_WAIT_SETTLE: begin
                    // Wait for x87_control to finish prior operation and check pending unmasked #MF
                    // Pure-FF ctl_*_r flags completely sever x87_control -> z486_eu3_x87 -> x87_control loop!
                    if (ws_direct_m32) begin
                        cap_ip_c = 1'b1;
                        cap_dp_c = 1'b1;
                        done   <= 1'b1;
                        xstate <= XS_IDLE;
                    end else if (ws_direct_reg) begin
                        if (fop_updates_ptrs_r) cap_ip_c = 1'b1;
                        done   <= 1'b1;
                        xstate <= XS_IDLE;
                    end else if (!(ctl_idle_r || (ctl_st32_ready_r && (sub_r == X87_ST32))) || (wait_only_r && !ctl_settled_r)) begin
                        // Stay in XS_WAIT_SETTLE
                    end else if (ws_need_err_chk && !error_n && !cr0[2]) begin
                        if (cr0[5]) begin // CR0.NE -> #MF (16)
                            fault_valid <= 1'b1;
                            fault_vec   <= 8'd16;
                            done        <= 1'b1;
                            xstate      <= XS_IDLE;
                        end else if (!x87_ignne) begin
                            if (intr_unmasked) begin
                                irq_abort <= 1'b1;
                                done      <= 1'b1;
                                xstate    <= XS_IDLE;
                            end
                        end else begin
                            // IGNNE# asserted: proceed!
                            if (wait_only_r) begin
                                done   <= 1'b1;
                                xstate <= XS_IDLE;
                            end else if (ws_direct_cmd) begin
                                accept_settled_cmd_task(1'b1);
                            end else begin
                                xstate <= XS_POST_CMD;
                            end
                        end
                    end else if (wait_only_r) begin
                        done   <= 1'b1;
                        xstate <= XS_IDLE;
                    end else if (ws_direct_cmd) begin
                        accept_settled_cmd_task(1'b1);
                    end else if ((sub_r == X87_PREP_STORE) || (sub_r == X87_ST32)) begin
                        // Probe full destination write permission BEFORE mutating x87 state (unless VIPT already proved it)!
                        wcnt_lat    <= (prep_store_sb == 4'd10) ? 2'd3 : (prep_store_sb == 4'd8) ? 2'd2 : 2'd1;
                        last_be_lat <= (prep_store_sb == 4'd2 || prep_store_sb == 4'd10) ? 4'h3 : 4'hF;
                        if (prep_probe_ok_r) begin
                            suppress_store_pop <= (sub_r == X87_PREP_STORE);
                            xstate             <= (sub_r == X87_ST32) ? XS_ST32_CMD : XS_PREP_CMD;
                        end else begin
                            xmem_req     <= 1'b1;
                            xmem_wr      <= 1'b0;
                            xmem_probe_w <= 1'b1;
                            xmem_seg     <= seg_lat;
                            xmem_off     <= ea_off;
                            xmem_bytes   <= prep_store_sb;
                            xstate       <= XS_PREP_PROBE_W;
                        end
                    end else if (sub_r == X87_ENV_SAVE || sub_r == X87_ENV_LOAD) begin
                        env_full_r   <= (esc_op == 3'd5);
                        env_idx_r    <= 5'd0;
                        xmem_req     <= 1'b1;
                        xmem_wr      <= 1'b0;
                        xmem_probe_w <= (sub_r == X87_ENV_SAVE);
                        xmem_seg     <= seg_lat;
                        xmem_off     <= xmem_env_off_c;
                        xmem_bytes   <= 4'd1;
                        xstate       <= XS_ENV_PROBE_W;
                    end else begin
                        xstate <= XS_POST_CMD;
                    end
                end

                XS_POST_CMD: begin
                    if (cmd_ready) begin
                        accept_settled_cmd_task(1'b0);
                    end
                end

                XS_PUSH_WORD: begin
                    if (word_in_ready) begin
                        if ((widx_r + 2'd1) == wcnt_lat) begin
                            if (sub_r == X87_FLDCW) xstate <= XS_WAIT_RX_DONE;
                            else begin done <= 1'b1; xstate <= XS_IDLE; end
                        end else begin
                            widx_r <= widx_r + 2'd1;
                        end
                    end
                end

                XS_WAIT_RX_DONE: begin
                    if (cmd_ready) begin
                        done   <= 1'b1;
                        xstate <= XS_IDLE;
                    end
                end

                XS_RD_STATUS: begin
                    if (read_req_ready) xstate <= XS_WAIT_STATUS;
                end

                XS_WAIT_STATUS: begin
                    if (read_resp_valid) begin
                        res32_r <= {16'd0, read_resp_data[15:0]};
                        done    <= 1'b1;
                        xstate  <= XS_IDLE;
                    end
                end

                // --- 1-uop X87_ST32 direct 32-bit/16-bit store (bypasses transfer_fifo!) ---
                XS_ST32_CMD: begin
                    if (cmd_ready) begin
                        cap_ip_c = 1'b1;
                        cap_dp_c = 1'b1;
                        xstate <= XS_ST32_WAIT;
                    end
                end

                XS_ST32_WAIT: begin
                    if (fast_st32_valid) begin
                        res32_r         <= fast_st32_data;
                        suppress_mem_wr <= fast_st32_sup;
                        done            <= 1'b1;
                        xstate          <= XS_IDLE;
                    end
                end

                // --- X87_PREP_STORE ---
                XS_PREP_PROBE_W: begin
                    if (xmem_done) begin
                        xmem_req     <= 1'b0;
                        xmem_probe_w <= 1'b0;
                        if (xmem_fault) begin
                            xstate <= XS_IDLE;
                        end else begin
                            suppress_store_pop <= (sub_r == X87_PREP_STORE);
                            xstate             <= (sub_r == X87_ST32) ? XS_ST32_CMD : XS_PREP_CMD;
                        end
                    end
                end

                XS_PREP_CMD: begin
                    if (cmd_ready) begin
                        cap_ip_c = 1'b1;
                        cap_dp_c = 1'b1;
                        widx_r <= 2'd0;
                        xstate <= XS_PREP_RD;
                    end
                end

                XS_PREP_RD: begin
                    if (read_req_ready) begin
                        suppress_store_pop <= 1'b0;
                        xstate             <= XS_PREP_WAIT_RD;
                    end
                end

                XS_PREP_WAIT_RD: begin
                    if (read_resp_valid) begin
                        if (widx_r == 2'd0)      a_lat   <= read_resp_data;
                        else if (widx_r == 2'd1) b_lat   <= read_resp_data;
                        else                     c16_lat <= read_resp_data[15:0];

                        if ((widx_r + 2'd1) == wcnt_lat) begin
                            t0_we    <= 1'b1;
                            t0_bit_r <= error_n;
                            t123_we  <= error_n;
                            done     <= 1'b1;
                            xstate   <= XS_IDLE;
                        end else begin
                            widx_r <= widx_r + 2'd1;
                            xstate <= XS_PREP_RD;
                        end
                    end
                end

                // --- X87_ENV_SAVE & X87_ENV_LOAD ---
                XS_ENV_PROBE_W: begin
                    if (xmem_done) begin
                        xmem_req     <= 1'b0;
                        xmem_probe_w <= 1'b0;
                        if (xmem_fault) begin
                            xstate <= XS_IDLE;
                        end else begin
                            xstate <= XS_ENV_CMD;
                        end
                    end
                end

                XS_ENV_CMD: begin
                    if (cmd_ready) begin
                        env_idx_r <= 5'd0;
                        if (sub_r == X87_ENV_SAVE) xstate <= XS_ENV_SV_FIFO;
                        else                       xstate <= XS_ENV_LD_MEM;
                    end
                end

                XS_ENV_SV_FIFO: begin
                    if (read_req_ready) xstate <= XS_ENV_SV_WAIT;
                end

                XS_ENV_SV_WAIT: begin
                    if (read_resp_valid) begin
                        b_lat  <= read_resp_data;
                        xstate <= XS_ENV_SV_MEM;
                    end
                end

                XS_ENV_SV_MEM: begin
                    logic [31:0] w_val;
                    if (env_idx_r < 5'd7) begin
                        case (env_idx_r[2:0])
                            3'd0, 3'd1, 3'd2: w_val = osz32_lat ? {16'hFFFF, b_lat[15:0]} : {16'd0, b_lat[15:0]};
                            3'd3:             w_val = osz32_lat ? fip_r : {16'd0, fip_r[15:0]};
                            3'd4:             w_val = osz32_lat ? {5'd0, fop_r, fcs_r} : {16'd0, fcs_r};
                            3'd5:             w_val = osz32_lat ? fdp_r : {16'd0, fdp_r[15:0]};
                            default:          w_val = osz32_lat ? {16'hFFFF, fds_r} : {16'd0, fds_r};
                        endcase
                    end else begin
                        w_val = b_lat;
                    end
                    xmem_req     <= 1'b1;
                    xmem_wr      <= 1'b1;
                    xmem_probe_w <= 1'b0;
                    xmem_seg     <= seg_lat;
                    xmem_off     <= xmem_env_off_c;
                    xmem_bytes   <= ((env_idx_r < 5'd7) && !osz32_lat) ? 4'd2 : 4'd4;
                    xmem_wdata   <= w_val;
                    xstate       <= XS_ENV_SV_MEM_W;
                end

                XS_ENV_SV_MEM_W: begin
                    if (xmem_done) begin
                        xmem_req <= 1'b0;
                        xmem_wr  <= 1'b0;
                        if (xmem_fault) begin
                            xstate <= XS_IDLE;
                        end else if ((!env_full_r && env_idx_r == 5'd6) || (env_full_r && env_idx_r == 5'd26)) begin
                            if (env_full_r) clr_ptrs_c = 1'b1;
                            xstate <= XS_ENV_WAIT_END;
                        end else begin
                            env_idx_r <= env_idx_r + 5'd1;
                            xstate    <= XS_ENV_SV_FIFO;
                        end
                    end
                end

                XS_ENV_LD_MEM: begin
                    xmem_req     <= 1'b1;
                    xmem_wr      <= 1'b0;
                    xmem_probe_w <= 1'b0;
                    xmem_seg     <= seg_lat;
                    xmem_off     <= xmem_env_off_c;
                    xmem_bytes   <= ((env_idx_r < 5'd7) && !osz32_lat) ? 4'd2 : 4'd4;
                    xstate       <= XS_ENV_LD_MEM_W;
                end

                XS_ENV_LD_MEM_W: begin
                    if (xmem_done) begin
                        xmem_req <= 1'b0;
                        if (xmem_fault) begin
                            xstate <= XS_IDLE;
                        end else begin
                            b_lat <= xmem_rdata;
                            if (env_idx_r == 5'd3)      fip_r <= osz32_lat ? xmem_rdata : {16'd0, xmem_rdata[15:0]};
                            else if (env_idx_r == 5'd4) begin
                                fcs_r <= xmem_rdata[15:0];
                                if (osz32_lat) fop_r <= xmem_rdata[26:16];
                            end else if (env_idx_r == 5'd5) fdp_r <= osz32_lat ? xmem_rdata : {16'd0, xmem_rdata[15:0]};
                            else if (env_idx_r == 5'd6) fds_r <= xmem_rdata[15:0];
                            xstate <= XS_ENV_LD_FIFO;
                        end
                    end
                end

                XS_ENV_LD_FIFO: begin
                    if (word_in_ready) begin
                        if ((!env_full_r && env_idx_r == 5'd6) || (env_full_r && env_idx_r == 5'd26)) begin
                            xstate <= XS_ENV_WAIT_END;
                        end else begin
                            env_idx_r <= env_idx_r + 5'd1;
                            xstate    <= XS_ENV_LD_MEM;
                        end
                    end
                end

                XS_ENV_WAIT_END: begin
                    if (cmd_ready) begin
                        done   <= 1'b1;
                        xstate <= XS_IDLE;
                    end
                end

                default: xstate <= XS_IDLE;
            endcase

            // Shared single-mux update for FPU instruction/data pointers (cuts 21:1 muxes to 3:1!)
            if (clr_ptrs_c) begin
                fip_r <= 32'd0; fcs_r <= 16'd0; fop_r <= 11'd0;
                fdp_r <= 32'd0; fds_r <= 16'd0;
            end else begin
                if (cap_ip_c) begin
                    fip_r <= macro_eip;
                    fcs_r <= cs_sel;
                    fop_r <= cap_fop_imm_c ? mar_fop : fop_lat;
                end
                if (cap_dp_c) begin
                    fdp_r <= ea_off;
                    fds_r <= eff_seg_sel;
                end
            end
        end
    end

`ifdef Z486_COSIM
    export "DPI-C" function cosim_x87_idle;
    function int cosim_x87_idle();
        return int'((xstate == XS_IDLE) && busy_n && !pereq && cmd_ready && !cmd_valid && !direct_m32_valid);
    endfunction
`endif

endmodule
