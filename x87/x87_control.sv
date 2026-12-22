//
// x87 Control
// Command decode, microsequencing, status, CPU transfers and the register stack
//

(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE AREA; -name QII_AUTO_PACKED_REGISTERS NORMAL" *)
module x87_control
    import x87_pkg::*, x87_ucode_pkg::*;
(
    input  logic        clk,                    // Core/system clock.
    input  logic        reset,                  // Synchronous active-high reset.

    input  logic        cmd_valid,              // CPU presents an x87 command.
    input  logic [10:0] cmd_fop,                // Encoded ESC opcode and ModR/M.
    output logic        cmd_ready,              // Core can accept cmd_fop now.

    input  logic        direct_m32_valid,       // Direct path posts a fault-checked m32 or register op.
    input  logic        direct_cmd_is_m32,      // 1=m32 memory operand in direct_m32_data; 0=register ESC / pop.
    input  logic [10:0] direct_m32_fop,         // FOP for direct command queue.
    input  logic [31:0] direct_m32_data,        // Operand returned by demand memory (when direct_cmd_is_m32).
    output logic        direct_m32_ready,       // Unified 4-entry direct command queue has space.

    input  logic        word_in_valid,          // Operand-transfer word is valid.
    input  logic  [3:0] word_in_be,             // Valid bytes in word_in_data.
    input  logic [31:0] word_in_data,           // CPU-to-x87 transfer data.
    output logic        word_in_ready,          // Core can accept a transfer word.

    input  logic        read_req_valid,         // CPU requests status or result data.
    input  logic        read_req_data_port,     // 1=result data; 0=status word.
    input  logic  [3:0] read_req_be,            // Requested result-data byte lanes.
    output logic        read_req_ready,         // Core can accept the read request.
    output logic        read_resp_valid,        // read_resp_data is valid.
    output logic [31:0] read_resp_data,         // x87-to-CPU status/result data.

    output logic        busy_n,                 // Active-low arithmetic busy status.
    output logic        pereq,                  // CPU operand-transfer/completion request.
    output logic        error_n,                // Active-low unmasked-error status.
    output logic        queue_safe,             // Masked exceptions permit one queued command.
    output logic        idle_cmd_ready,         // Pure-FF ready for zero-bubble register ESC / pop launch (no cmd_fop/valid loop).
    output logic        st32_cmd_ready,         // Pure-FF ready for non-blocking X87_ST32 (cmdq empty & ST0 not busy).
    output logic        direct_m32_slot_ready,  // Pure-FF ready for zero-bubble queued ESC/m32 launch (no cmd_valid loop).
    output logic [15:0] status_word_out,        // Direct architectural status word for 1-cycle idle FNSTSW AX.
    input  logic        suppress_store_pop,     // Defer FSTP/FISTP/FBSTP stack pop until X87_COMMIT_POP.

    // Direct 32-bit/16-bit store port for 1-uop X87_ST32 (bypasses transfer_fifo).
    input  logic        direct_st32_req,        // Alongside cmd_valid: deliver result on fast_st32_*.
    output logic        fast_st32_valid,        // Registered 1-cycle completion pulse.
    output logic [31:0] fast_st32_data,         // 32-bit (or zero-ext 16-bit) store payload.
    output logic        fast_st32_sup,          // 1=unmasked exception -> suppress memory write.

    // Low-rate hardware diagnostics; sampled only by the MiSTer watchdog.
    output logic [31:0] debug_state             // Packed command/executor progress.
);

typedef enum logic [3:0] {
    RX_NONE,
    RX_CONTROL,
    RX_M32,
    RX_M64,
    RX_M80,
    RX_I16,
    RX_I32,
    RX_I64,
    RX_ENV,
    RX_STATE,
    RX_BCD
} rx_kind_t;

typedef enum logic [1:0] {
    TX_NONE,
    TX_VALUE,
    TX_ENV,
    TX_STATE
} tx_kind_t;

typedef enum logic [1:0] {
    EXEC_NONE,
    EXEC_LOAD,
    EXEC_STORE,
    EXEC_MATH
} convert_owner_t;

logic [2:0] top;                       // Physical index of architectural ST(0).
logic [15:0] control_word;             // Exception masks, PC, RC, and infinity control.
logic [15:0] status_flags;             // Sticky exceptions, condition codes, ES, and B.
logic [10:0] last_fop;                 // Most recently accepted architectural FOP.
logic [15:0] tag_word;                 // Two architectural tag bits per physical stack row.
// Tag-word updates are collected as requests while the clocked block runs and
// applied once at its end: a whole-word load, port A and port B row writes
// (alongside the stack RAM ports), then rows popped from TOP. One shared
// update replaces a row decoder and value mux per call site.
logic        tag_full_we;
logic [15:0] tag_full_value;
logic        tag_a_we;
logic  [2:0] tag_a_index;
logic  [1:0] tag_a_value;
logic        tag_b_we;
logic  [2:0] tag_b_index;
logic  [1:0] tag_b_value;
logic  [1:0] tag_pop_count;
logic        top_load_we;
logic  [2:0] top_load_val;
logic  [2:0] top_delta;
logic        rmap_rst_req;
logic        fxch_swap_req;
logic  [2:0] fxch_swap_idx;
logic  [5:0] exc_set;
logic        command_pending;          // Command ROM and stack RAM return next cycle.
x87_command_decode_t command_decode;   // Synchronous generated command descriptor.
x87_command_decode_t command_decode_rom;
x87_exec_op_t        v2_exec_op_port;  // Executor operation as presented to the port.
// Unified 8-entry direct command queue: 32b data in 1 single M10K (-1 M10K!), 12b {is_m32,fop} in fast FFs (kills -6.765 ns M10K->status_flags!).
(* ramstyle = "M10K, no_rw_check" *) logic [31:0] cmdq_data_mem [0:7];
logic [31:0] cmdq_data_ram_q;
logic        cmdq_byp_q;
logic [31:0] cmdq_byp_data_q;
logic [12:0] cmdq_fop_mem [0:7];
logic [12:0] cmdq_fop_head_q;
logic [2:0]  cmdq_head;
logic [2:0]  cmdq_tail;
logic [3:0]  cmdq_cnt;
// Dual-copy 8x80-bit Cyclone V MLAB register file (80 ALMs total vs ~2,800 ALMs for flops,
// 0-cycle async read on both ports A & B, single shared write port; 3-bit rmap gives 1-cycle FXCH!).
(* ramstyle = "MLAB, no_rw_check" *) logic [79:0] stack_mem_a [0:7];
(* ramstyle = "MLAB, no_rw_check" *) logic [79:0] stack_mem_b [0:7];
// Pure-FF per-physical-slot classification shadows updated on stk_w_en (eliminates MLAB -> top_delta -> st0_phys_q!)
logic [7:0] slot_fast_mid_q;
logic [7:0] slot_m32_exact_q;
logic [7:0] slot_fist16_ok_q;
logic [7:0] slot_fist32_ok_q;
logic  [2:0] rmap [0:7];               // Architectural stack slot -> physical MLAB slot.
logic        indef_pend_q;             // Pending 2nd INDEF write on cold stack-fault paths.
logic        fxam_pend_q;              // Pending 2nd cycle of cold FXAM (severs stack_mem_b -> status_flags!)
logic  [2:0] indef_pend_arch_q;
// Direct X87_ST32 store tracking (bypasses transfer_fifo).
logic        direct_st32_active;
logic        direct_st32_pend_r;
// Non-blocking 3-DSP prescaled Radix-128 FDIV, 4-cycle 4-DSP FMUL, 4-cycle FADD/FSUB & 8-bit scoreboard.
// All three share ONE IEEE-754 rounder & ONE Port B writeback bus (mutually exclusive completion).
wire         div_req_valid;
wire         div_req_ready;
wire  [2:0]  div_req_dest_phys;
wire  [2:0]  div_req_dest_arch;
wire         div_busy;
wire         div_busy_cold;
wire  [2:0]  div_busy_phys;
wire         div_done;
wire         div_done_cold;
wire  [2:0]  div_done_dest_phys;
wire  [2:0]  div_done_dest_arch;
wire         div_done_sign;
wire signed [16:0] div_done_exp;
wire [52:0]  div_done_sig53;
wire         div_done_g;
wire         div_done_s;
wire         div_done_pc24;
wire  [1:0]  div_done_rc;

wire         mul_req_valid;
wire  [2:0]  mul_req_dest_phys;
wire         mul_busy;
wire  [7:0]  mul_busy_mask;
wire         mul_done;
wire         mul_done_cold;
wire  [2:0]  mul_done_dest_phys;
wire  [2:0]  mul_done_dest_arch;
wire  [2:0]  mul_done_seq;
wire         mul_done_is_zero;
wire         mul_done_sign;
wire signed [16:0] mul_done_exp;
wire [52:0]  mul_done_sig53;
wire         mul_done_g;
wire         mul_done_s;
wire         mul_done_pc24;
wire  [1:0]  mul_done_rc;

wire         add_req_valid;
wire  [2:0]  add_req_dest_phys;
wire  [2:0]  add_req_dest_arch;
wire         add_s0_busy;
wire         add_busy;
wire  [7:0]  add_busy_mask;
wire         add_done;
wire         add_done_cold;
wire  [2:0]  add_done_dest_phys;
wire  [2:0]  add_done_dest_arch;
wire  [2:0]  add_done_seq;
wire         add_done_is_zero;
wire         add_done_sign;
wire signed [16:0] add_done_exp;
wire [52:0]  add_done_sig53;
wire         add_done_g;
wire         add_done_s;
wire         add_done_pc24;
wire  [1:0]  add_done_rc;

logic        pipe_cold_active_r;
logic        pipe_cold_denorm_r;
logic        cold_wb_pend_q;
x87_reg_t    cold_wb_reg_q;
logic        cold_wb_ovf_q;
logic        cold_wb_unf_q;
logic        cold_wb_inexact_q;
logic        cold_wb_rup_q;
x87_reg_t    pipe_wb_reg;
logic [79:0] pipe_wb_raw80;
logic        pipe_wb_ovf;
logic        pipe_wb_unf;
logic        pipe_wb_inexact;
logic        pipe_wb_rounded_up;
wire         pipe_done_any     = mul_done || add_done || div_done;
wire         pipe_done_cold    = (mul_done && mul_done_cold) ||
                                 (add_done && add_done_cold) ||
                                 (div_done && div_done_cold);
wire         pipe_wb_valid     = pipe_done_any && !pipe_done_cold;
wire  [2:0]  pipe_wb_dest_phys = mul_done ? mul_done_dest_phys :
                                 add_done ? add_done_dest_phys : div_done_dest_phys;
wire  [2:0]  pipe_wb_dest_arch = mul_done ? mul_done_dest_arch :
                                 add_done ? add_done_dest_arch : div_done_dest_arch;

logic [2:0]  c1_seq_q;
wire  [2:0]  c1_seq_next = c1_seq_q + 3'd1;
wire         pipes_idle = !(div_busy || mul_busy || add_busy || pipe_cold_active_r);
logic        pipes_idle_q;             // Registered pipes_idle for cold command_pending (severs u_fp_add -> stack_mem!)
wire  [7:0]  slot_busy  = ((div_busy && !div_busy_cold) ? (8'd1 << div_busy_phys) : 8'd0) |
                          mul_busy_mask | add_busy_mask;
// 1-cycle registered fast-path state for FIST/FISTP m16/m32 and 2-stage FILD m32.
logic        fist_fast_pending;
logic [29:0] fist_fast_mag;
logic        fist_fast_g;
logic        fist_fast_s;
logic        fist_fast_sign;
logic        fist_fast_is16;
logic        fild_fast_pending;
logic [31:0] fild_fast_mag;
logic  [4:0] fild_fast_clz;
logic        fild_fast_sign;

logic [2:0] stack_addr_a;              // Retained architectural stack address for port A.
logic [2:0] stack_addr_b;              // Retained architectural stack address for port B.
logic [2:0] st0_phys_q;                // Pre-registered rmap[top] (cuts 3-LUT rmap lookup off stack_mem_a!).
// Shared 2-read-port MLAB stack addresses via 3-bit rmap (1-cycle FXCH without MLAB swap!).
// Note: FCOMPP (11'h6D9) and FUCOMPP (11'h2E9) both have fop[2:0] == 3'd1, so top + cmdq_head_fop[2:0] == top + 3'd1!
wire [2:0]  cmdq_st_idx  = top + cmdq_head_fop[2:0];
wire        cmdq_b_is_top = cmdq_fop_head_q[12];
wire        rd_use_saved = command_pending || cold_b_pend_q || (tx_kind == TX_STATE);
wire [2:0]  rd_a_arch    = (tx_kind == TX_STATE) ? stack_addr_a : top;
wire [2:0]  rd_b_arch    = rd_use_saved ? stack_addr_b : (cmdq_b_is_top ? top : cmdq_st_idx);
wire [2:0]  rd_a_phys    = (tx_kind == TX_STATE) ? rmap[stack_addr_a] : st0_phys_q;
wire [2:0]  rd_b_phys    = rmap[rd_b_arch];
wire [79:0] stack_read_raw_a = stack_mem_a[rd_a_phys];
wire [79:0] stack_read_raw_b = stack_mem_b[rd_b_phys];
// Single shared x87_from_m80 decoder (reused by cold 2-operand ops, fast FILD/FI* m16/m32, and normal RX_M64!).
wire [79:0] m64_fast_raw80   = {xfer_buf[63], {4'h0, xfer_buf[62:52]} + 15'd15360, 1'b1, xfer_buf[51:0], 11'h0};
wire [79:0] stack_dec_raw    = fild_fast_pending            ? fild_fast_raw80
                             : (rx_commit_kind_r == RX_M64) ? m64_fast_raw80
                             : (cold_b_pend_q && cold_b_is_stb_q) ? stack_read_raw_b : stack_read_raw_a;
x87_reg_t   stack_dec_data;
wire [79:0] st0_raw_now      = stack_read_raw_a;
wire [79:0] sti_raw_now      = stack_read_raw_b;
// Compact 3-bit stack write source selector (5 flat sources; 4:1 on bits[39:0]!).
localparam logic [2:0] STK_SRC_FAST  = 3'd0; // fast m32 / fast FILD m32
localparam logic [2:0] STK_SRC_REG   = 3'd1; // stack_read_raw_b (FLD ST(i), FST/FSTP ST(i), FCHS, FABS)
localparam logic [2:0] STK_SRC_CONV  = 3'd2; // x87_to_m80(x_bus)
localparam logic [2:0] STK_SRC_RX80  = 3'd3; // xfer_buf (RX_M80 & FRSTOR)
localparam logic [2:0] STK_SRC_CONST = 3'd4; // poly_const_raw_q (80-bit M10K ROM)

// Shared 75-bit internal bus source selector (5:1 flat mux; XBUS_LOAD & x87_aux_a/b eliminated!).
localparam logic [2:0] XBUS_STACK = 3'd0;
localparam logic [2:0] XBUS_EXEC  = 3'd1;
localparam logic [2:0] XBUS_POLY  = 3'd2;
localparam logic [2:0] XBUS_OPA   = 3'd3;
localparam logic [2:0] XBUS_CONST = 3'd4;

localparam logic [2:0] XCONST_ZERO  = 3'd0;
localparam logic [2:0] XCONST_ONE   = 3'd1;
localparam logic [2:0] XCONST_HALF  = 3'd2;
localparam logic [2:0] XCONST_INF   = 3'd3;
localparam logic [2:0] XCONST_INDEF = 3'd4;

logic        stk_a_we;
logic  [2:0] stk_a_arch;
logic  [2:0] stk_a_sel;
logic  [1:0] stk_st0_mode;             // 0=copy, 1=negate, 2=abs
logic        stk_a_indef;
logic  [2:0] stk_a_indef_idx;
logic        stk_a_reg_we;
logic  [2:0] stk_a_reg_idx;
logic        conv_force_neg;
logic        indef_b_we;
logic  [2:0] indef_b_arch;
logic        load_commit_req;
logic        load_commit_conv_req;
logic  [2:0] load_commit_sel;
logic  [1:0] load_commit_tag;
logic        store_req;
logic        store_req_int;
logic  [1:0] store_req_w;
logic        store_req_pop;
logic        store_req_bcd;
logic        store_req_direct;
logic        fcmp_req;
logic  [1:0] fcmp_b_sel;               // 0=m32_fast_raw80, 1=sti_raw_now, 2=zero
logic  [1:0] fcmp_pops;
logic        push_req;
logic  [2:0] push_sel;
logic  [1:0] push_tag;
logic        push_reg_req;

// 1-cycle 2nd-operand / cold x_bus staging FFs (eliminates 2nd x87_from_m80 & 4 wide 75b muxes).
logic        cold_b_pend_q;
(* syn_encoding = "user" *) logic [2:0] cold_b_src_q;
logic        cold_b_is_stb_q;
(* syn_encoding = "user" *) logic [2:0] cold_b_const_q;
logic  [2:0] cold_b_dst_q;             // {wr_opa, wr_opb, wr_poly}
logic  [4:0] cold_b_paddr_q;           // poly_scratch write address when cold_b_dst_q[0]
logic        cold_b_start_q;
logic        frstor_commit_q;          // 1-cycle FRSTOR commit from xfer_buf -> MLAB.
logic        frstor_sub2_q;
logic  [2:0] frstor_arch_q;
(* syn_encoding = "user" *) logic [1:0] fptan_push_src_q; // 0=XBUS_POLY (cos), 1=XBUS_CONST (1.0), 2=XBUS_OPA (NaN/INDEF)

rx_kind_t rx_kind;                     // Active CPU-to-x87 transfer format.
rx_kind_t rx_commit_kind_r;            // Registered final-word RX commit (breaks transfer_fifo -> MLAB STA!).
logic     rx_m64_zero_r;               // Pre-registered xfer_buf[62:0] == 0 for RX_M64 (breaks 63b OR -> xbus_sel!).
logic     rx_int_zero_r;               // Pre-registered zero check for RX_I16/RX_I32.
logic [4:0] rx_index;                  // Environment/state stream position.
logic [79:0] xfer_buf;                 // Shared 80-bit RX/TX/BCD/FRSTOR transfer buffer.
logic [3:0]  rx_byte_count;            // Valid bytes accumulated in xfer_buf.

logic [1:0] tx_count;
logic [3:0] tx_last_be;
tx_kind_t tx_kind;                     // Active x87-to-CPU transfer format.
logic [4:0] tx_index;
logic [15:0]  state_rem16;             // FSAVE/FRSTOR cross-dword 16-bit tail.
logic [2:0]   state_sub;               // 0..4 dword index inside each 2-register (20-byte) pair.
logic [2:0]   state_reg;               // 0..7 register offset from TOP during FSAVE/FRSTOR.
logic         tx_generation_done;
logic         transfer_push_valid;
logic [35:0]  transfer_push_data;
logic         transfer_push_ready;
logic         transfer_pop_valid;
logic [35:0]  transfer_pop_data;
logic         transfer_pop_ready;
logic [1:0]   transfer_count;
logic         tx_produce_valid;
logic [35:0]  tx_produce_data;
logic         tx_produce_fire;
logic         tx_consume_fire;
logic         status_read_pending;
logic         command_complete_pulse;  // Extends terminal PEREQ visibility.
logic [1:0]   pereq_release_hold;       // Covers later 80386 CORWAIT sampling slots.
logic         memory_math_pending;     // FOP accepted; memory operand not converted yet.
logic         memory_math_mul;
logic         memory_math_div;
logic         memory_math_compare;
logic         memory_math_subtract;
logic         memory_math_reverse;
logic         memory_math_pop;
logic         store_integer;
logic [1:0]   store_width;
logic         store_pop;
logic         store_source_empty;
logic         store_bcd;
logic         bcd_convert_pending;
logic  [6:0]  bcd_shift_count;
logic  [4:0]  bcd_nib_cnt;             // 1..18 = serial nibble adjust/rotate; 0 = 1-bit shift
logic         bcd_sign;
logic         bcd_load_pending;        // FBLD: BCD-to-binary steps in xfer_buf + arith_operand_b.
logic         bcd_load_negate;         // FBLD: the loaded value takes the BCD sign.
logic                   v2_exec_pending; // Provisional numeric operation awaits start.
x87_exec_op_t           v2_exec_op;      // Operation selected for x87_executor.
convert_owner_t         v2_exec_owner;   // Load, store, or arithmetic retirement policy.
logic             [1:0] v2_exec_size;
logic                   v2_exec_busy;     // Numeric microsequencer is active.
logic                   v2_exec_done;     // Registered terminal pulse from executor.
logic             [2:0] v2_exec_commit;   // Provisional action; control applies exceptions.
x87_reg_t               v2_exec_result;
logic            [63:0] v2_exec_transfer_out;
logic                   v2_exec_invalid;
logic                   v2_exec_inexact;
logic                   v2_exec_divide_by_zero;
logic                   v2_exec_overflow;
logic                   v2_exec_underflow;
logic                   v2_exec_denormal_operand;
logic                   v2_exec_range_incomplete;
logic                   v2_exec_rounded_up;
logic                   v2_compare_unordered;
logic                   v2_compare_less;
logic                   v2_compare_equal;

logic         arith_compare;             // Current math result updates C3/C2/C0 only.
logic         arith_quiet_compare;
logic         arith_write_result;
logic [1:0]   arith_pop_count;
logic [2:0]   arith_dest_index;
x87_reg_t     arith_operand_a;
x87_reg_t     arith_operand_b;
logic         trans_cosine;
logic         trans_atan2;
logic         fptan_trans_pending;       // CORDIC tangent pair has not returned.
logic         fptan_div_pending;         // Shared divide is producing tan = sin/cos.
logic         fptan_push_after_result;   // Tangent write precedes architectural push 1.0.
logic         fptan_sincos;              // FSINCOS: push cos(x) instead of 1.0, no divide.

// Transcendental programs (build_x87_poly.py): FSIN/FCOS/FSINCOS/FPTAN/FPATAN,
// F2XM1, FYL2X and FYL2XP1 run as sequences of the executor's own operations.
`include "x87_poly_rom.svh"
typedef enum logic [2:0] {
    POLY_IDLE,
    POLY_LOAD_A,       // first input from arith_operand_a -> poly_scratch[0]
    POLY_DECODE,       // program word read
    POLY_FETCH_A,      // predicate; operand A read
    POLY_FETCH_B,      // operand B read
    POLY_ISSUE,        // start the shared pipe / executor operation (or AUX)
    POLY_WAIT          // result into the scratch / predicates
} poly_phase_t;
poly_phase_t     poly_phase;
logic [7:0]      poly_pc;
x87_poly_word_t  poly_word;
logic [1:0]      poly_quadrant;            // n mod 4 of the pi/2 reduction
logic            poly_swap;                // atan2: |y| > |x|; log2: m < sqrt(2)
logic [1:0]      poly_id;                  // atan2: reduction table index
logic            poly_xneg, poly_yneg;
logic            poly_cosine;
logic            poly_final;               // the executor runs the last operation
logic            poly_denormal;            // the classified operand was denormal
logic            poly_load_a_is_m;         // POLY_LOAD_A forces exp=3FFF, sign=0 (FYL2X mantissa)
logic            poly_exact_ok;            // Allow PE=0 on exact powers of 2 / zero
logic            poly_log2_fild;           // FYL2X waiting for FILD(exp) into poly_scratch[2]
// 32x75 M10K scratchpad (exact same 2 M10Ks as 16x75!): [0:15]=poly temps, [16]=FPREM ST0, [17]=FPREM ST1 / FSINCOS cos(x).
(* ramstyle = "M10K" *) x87_reg_t poly_scratch [0:31];
x87_reg_t        poly_scratch_q;
x87_reg_t        poly_const_q;
logic            poly_we;
logic [4:0]      poly_waddr;
logic [4:0]      poly_saddr;
logic [6:0]      poly_caddr;
typedef enum logic [2:0] {
    FPREM_IDLE,
    FPREM_DIVIDE,
    FPREM_ROUND,
    FPREM_MULTIPLY,
    FPREM_SUBTRACT
} fprem_phase_t;
fprem_phase_t fprem_phase;
logic [2:0]   fprem_quotient_bits;
logic         fprem_nearest;             // FPREM1: round the quotient to nearest.
logic         fyl2xp1_add_pending;       // FYL2XP1: ST0 + 1.0 precedes the FYL2X path.
logic         fxtract_exp_pending;       // FXTRACT: the FILD of the exponent writes here.
logic [2:0]   fxtract_exp_index;
typedef enum logic [3:0] {
    FSCALE_IDLE,
    FSCALE_PREP,
    FSCALE_SHIFT,
    FSCALE_CALC,
    FSCALE_APPLY,
    FSCALE_FXTRACT_DISPATCH,
    FSCALE_FXTRACT_PUSH,
    FSCALE_FXTRACT_NORM,
    FSCALE_F2XM1_PREP,
    FSCALE_LOG2_PREP,
    FSCALE_LOG2P1_PREP
} fscale_phase_t;
fscale_phase_t fscale_phase;
logic    [5:0] fscale_shift_count;
logic          fscale_sign;
logic signed [16:0] fscale_delta;
logic    [1:0] fscale_result_kind_q;   // 0=OPA, 1=INF, 2=ZERO
logic   [7:0] v2_exec_uaddr;

wire [15:0] status_word = {status_flags[15:14], top, status_flags[10:0]};
wire [2:0] st0_index = top;
logic [2:0] cmd_st_index_r;
logic       cmd_st0_empty_r, cmd_sti_empty_r, cmd_st1_empty_r, cmd_stm1_empty_r;
wire [2:0] cmd_st_index = cmd_st_index_r;
assign debug_state = {
    busy_n, cmd_ready, command_pending, v2_exec_busy,
    v2_exec_done, v2_exec_pending, v2_exec_owner,
    v2_exec_uaddr, last_fop, rx_kind, (tx_kind != TX_NONE)
};
assign stack_dec_data = x87_from_m80(stack_dec_raw);
wire command_is_arithmetic = command_decode.arithmetic;
wire v2_exec_math_done = v2_exec_done &&
                            (v2_exec_owner == EXEC_MATH);
wire cold_pipe_is_add  = (v2_exec_op == X87_ARITH_ADD) || (v2_exec_op == X87_ARITH_SUB);
wire cold_pipe_is_mul  = (v2_exec_op == X87_ARITH_MUL);
wire cold_pipe_is_div  = (v2_exec_op == X87_ARITH_DIV);
wire cold_pipe_launch  = v2_exec_math_done && (v2_exec_commit == X87_COMMIT_NONE) &&
                         (cold_pipe_is_add || cold_pipe_is_mul || cold_pipe_is_div);
wire cold_math_done    = (v2_exec_math_done && !cold_pipe_launch) || cold_wb_pend_q;
wire trans_exec_done   = v2_exec_math_done &&
                         (v2_exec_op == X87_ARITH_TRANS);
// The executor classified a finite operand: a program computes the result.
wire trans_compute = trans_exec_done && (v2_exec_commit == X87_COMMIT_NONE);
wire poly_active = (poly_phase != POLY_IDLE);
wire poly_internal = poly_active && !poly_final;
wire poly_final_done = cold_math_done && poly_final;
wire trans_done = (trans_exec_done && !trans_compute) || poly_final_done;
wire trans_inexact = (cold_wb_pend_q ? cold_wb_inexact_q : v2_exec_inexact) ||
                     (poly_final_done && !poly_exact_ok);
wire trans_denormal_operand = (cold_wb_pend_q ? pipe_cold_denorm_r : v2_exec_denormal_operand) ||
                              (poly_final_done && poly_denormal);
wire math_done = cold_math_done && (fprem_phase == FPREM_IDLE) &&
                 !(trans_done && fptan_trans_pending) && !fyl2xp1_add_pending &&
                 !trans_compute && !poly_internal;
wire math_invalid = !cold_wb_pend_q && v2_exec_invalid;
wire math_inexact = trans_inexact;
wire math_divide_by_zero = cold_math_done && !cold_wb_pend_q && v2_exec_divide_by_zero;
wire math_overflow = cold_math_done && (cold_wb_pend_q ? cold_wb_ovf_q : v2_exec_overflow);
wire math_underflow = cold_math_done && (cold_wb_pend_q ? cold_wb_unf_q : v2_exec_underflow);
wire math_denormal_operand = cold_math_done && trans_denormal_operand;
wire math_range_incomplete = trans_done && !cold_wb_pend_q && v2_exec_range_incomplete;
wire math_unmasked_exception =
    (math_invalid && !control_word[0]) ||
    (math_denormal_operand && !control_word[1]) ||
    (math_divide_by_zero && !control_word[2]) ||
    (math_overflow && !control_word[3]) ||
    (math_underflow && !control_word[4]) ||
    (math_inexact && !control_word[5]);

function automatic logic fop_reads_status(input logic [10:0] fop);
    return (fop == 11'h7e0) ||
           ((fop[10:8] == 3'd5) && (fop[7:6] != 2'b11) &&
            (fop[5:3] == 3'b111));
endfunction

function automatic logic [2:0] transfer_byte_count(input logic [3:0] be_m);
    return {2'b00, be_m[0]} + {2'b00, be_m[1]} +
           {2'b00, be_m[2]} + {2'b00, be_m[3]};
endfunction

function automatic logic [79:0] place_transfer_word(
    input logic [79:0] payload,
    input logic [3:0]  byte_offset,
    input logic [31:0] data,
    input logic [3:0]  be_m
);
    logic [79:0] merged;
    logic [2:0]  slot;
    integer half;
    begin
        merged = payload;
        for (half = 0; half < 2; half = half + 1) begin
            slot = byte_offset[3:1] + half[2:0];
            if (be_m[half*2] && (slot < 3'd5))
                merged[slot*16 +: 16] = data[half*16 +: 16];
        end
        return merged;
    end
endfunction

function automatic logic [31:0] select_transfer_bytes(
    input logic [31:0] data,
    input logic [2:0]  byte_offset,
    input logic [3:0]  be_m
);
    logic [31:0] selected;
    integer lane;
    integer source;
    begin
        selected = 32'h0;
        source = byte_offset;
        for (lane = 0; lane < 4; lane = lane + 1) begin
            if (be_m[lane] && (source < 4)) begin
                selected[lane*8 +: 8] = data[source*8 +: 8];
                source = source + 1;
            end
        end
        return selected;
    end
endfunction

// Memory FOPs encode the complete ModR/M byte, but addressing-mode and r/m
// bits are not part of the x87 operation. Preserve register forms verbatim
// and canonicalize memory forms to opcode plus ModR/M.reg for command decode.
function automatic logic [10:0] fop_decode_key(input logic [10:0] fop);
    if (fop[7:6] == 2'b11)
        return fop;
    return {fop[10:8], 2'b00, fop[5:3], 3'b000};
endfunction

function automatic logic [2:0] x87_integer_low3(input x87_reg_t value);
    logic [56:0] w57;
    logic [5:0]  idx;
    begin
        if ((value.class_id == X87_ZERO) || (value.exp < 15'd16383) || (value.exp > 15'd16437))
            return 3'b000;
        w57 = {2'b00, value.sig, 2'b00};
        idx = 6'd53 - value.exp[5:0];
        return w57[idx +: 3];
    end
endfunction

function automatic logic m32_is_normal(input logic [31:0] raw);
    return (raw[30:23] != 8'h00) && (raw[30:23] != 8'hff);
endfunction

function automatic logic [79:0] normal_m32_to_m80(input logic [31:0] raw);
    logic [14:0] extended_exp;
    begin
        extended_exp = {7'h0, raw[30:23]} + 15'd16256;
        return {raw[31], extended_exp, 1'b1, raw[22:0], 40'h0};
    end
endfunction


function automatic logic [15:0] architectural_tag_word();
    return tag_word;
endfunction

function automatic logic stack_empty(input logic [2:0] index);
    return tag_word[index*2 +: 2] == 2'b11;
endfunction

function automatic logic [1:0] stack_tag_from_m80(input logic [79:0] value);
    logic [14:0] exponent;
    logic [63:0] significand;
    begin
        exponent = value[78:64];
        significand = value[63:0];
        if ((exponent == 0) && (significand == 0))
            return 2'b01; // Zero.
        if ((exponent != 0) && (exponent != 15'h7fff) && significand[63])
            return 2'b00; // Valid finite value.
        return 2'b10;     // Denormal, infinity, NaN, or unsupported encoding.
    end
endfunction

task automatic set_tag_a(input logic [2:0] index, input logic [1:0] value);
    begin
        // synthesis translate_off
        if (tag_a_we) $error("x87 tag port A written twice in one cycle");
        // synthesis translate_on
        tag_a_we = 1'b1;
        tag_a_index = index;
        tag_a_value = value;
    end
endtask

task automatic set_tag_b(input logic [2:0] index, input logic [1:0] value);
    begin
        // synthesis translate_off
        if (tag_b_we) $error("x87 tag port B written twice in one cycle");
        // synthesis translate_on
        tag_b_we = 1'b1;
        tag_b_index = index;
        tag_b_value = value;
    end
endtask

task automatic set_tag_word(input logic [15:0] value);
    begin
        tag_full_we = 1'b1;
        tag_full_value = value;
    end
endtask

task automatic pop_tags(input logic [1:0] count);
    begin
        tag_pop_count = count;
    end
endtask

task automatic clear_stack;
    begin
        set_tag_word(16'hffff);
    end
endtask

task automatic write_stack_sel_a(input logic [2:0] index, input logic [2:0] sel);
    begin
        stk_a_we   = 1'b1;
        stk_a_arch = index;
        stk_a_sel  = sel;
    end
endtask

task automatic write_stack_indef(input logic [2:0] index);
    begin
        stk_a_indef     = 1'b1;
        stk_a_indef_idx = index;
    end
endtask

task automatic write_stack_indef_b(input logic [2:0] index);
    begin
        indef_b_we   = 1'b1;
        indef_b_arch = index;
    end
endtask

task automatic write_stack_sel_tagged(
    input logic [2:0] index,
    input logic [2:0] sel,
    input logic [1:0] value_tag
);
    begin
        write_stack_sel_a(index, sel);
        set_tag_a(index, value_tag);
    end
endtask

task automatic raise_stack_fault(input logic overflow);
    begin
        exc_set[0]       = 1'b1; // IE
        status_flags[6] <= 1'b1; // SF
        status_flags[9] <= overflow; // C1 distinguishes overflow/underflow
    end
endtask

task automatic raise_invalid;
    begin
        exc_set[0] = 1'b1;
    end
endtask

task automatic push_sel_tagged(
    input logic [2:0] sel,
    input logic [1:0] value_tag
);
    begin
        push_req = 1'b1;
        push_sel = sel;
        push_tag = value_tag;
    end
endtask

task automatic pop_value;
    begin
        pop_tags(2'd1);
        top_delta = 3'd1;
    end
endtask

// Fast normal mid-range eligibility on raw m80 (zero 16-bit adders & zero x87_from_m80!).
// Biased exp in [12288, 20479] (2^-4095 .. 2^+4096, 4x wider than IEEE-754 double) guarantees
// ZERO overflow or underflow for FADD, FMUL, AND FDIV with a single 3-bit LUT.
function automatic logic x87_m80_is_fast_mid(input logic [79:0] raw);
    return ((raw[78:76] == 3'b011) || (raw[78:76] == 3'b100)) &&
           raw[63] && (raw[10:0] == 11'h0);
endfunction

function automatic logic x87_m80_is_m32_exact_val(input logic [79:0] raw);
    return ((((raw[78:71] == 8'h7F) && (raw[70:64] != 7'h00)) ||
             ((raw[78:71] == 8'h80) && (raw[70:64] != 7'h7F))) &&
            !(|raw[39:0]));
endfunction

task automatic do_fast_compare(
    input logic [1:0] b_sel,
    input logic [1:0] pops
);
    begin
        fcmp_req   = 1'b1;
        fcmp_b_sel = b_sel;
        fcmp_pops  = pops;
    end
endtask

// Commit a converted memory operand: either push onto stack or launch pending memory math.
task automatic commit_loaded_sel(
    input logic [2:0] sel,
    input logic [1:0] vtag
);
    begin
        load_commit_req = 1'b1;
        load_commit_sel = sel;
        load_commit_tag = vtag;
    end
endtask

// Pure 2-stage LUT 32-bit barrel shifters for fast FIST/FISTP and FILD (-4 DSPs & ~4 ns faster than DSP routing!).
wire [4:0]  fist_lsh_w      = st0_raw_now[68:64] + 5'd3; // 31 - (28 - (exp - 16383))
wire [31:0] fist_w32_w      = st0_raw_now[63:32];
wire [59:0] fist_c4_w       = {28'd0, fist_w32_w} << {fist_lsh_w[4:2], 2'b00};
wire [62:0] fist_prod63_w   = {3'd0, fist_c4_w} << fist_lsh_w[1:0];
wire [31:0] fist_sh_hi_w    = fist_prod63_w[62:31];
wire        fist_sh_lo_st_w = |fist_prod63_w[30:0];

// 2-stage timing-clean FILD m16/m32 fast path: Stage 1 (launch) = negate + CLZ32,
// Stage 2 (commit) = fast 2-level LUT barrel shift strictly from pure FFs -> STK_SRC_FAST.
wire [31:0] fild_launch_in  = (rx_commit_kind_r == RX_I16) ? {{16{xfer_buf[15]}}, xfer_buf[15:0]} :
                              (rx_commit_kind_r == RX_I32) ? xfer_buf[31:0] : cmdq_head_data;
wire [31:0] fild_launch_mag = fild_launch_in[31] ? (~fild_launch_in + 32'd1) : fild_launch_in;
logic [4:0] fild_launch_clz;
always_comb begin
    logic [31:0] x;
    fild_launch_clz = 5'd0;
    x = fild_launch_mag;
    if (x[31:16] == 16'd0) begin fild_launch_clz = fild_launch_clz + 5'd16; x = {x[15:0], 16'd0}; end
    if (x[31:24] ==  8'd0) begin fild_launch_clz = fild_launch_clz + 5'd8;  x = {x[23:0],  8'd0}; end
    if (x[31:28] ==  4'd0) begin fild_launch_clz = fild_launch_clz + 5'd4;  x = {x[27:0],  4'd0}; end
    if (x[31:30] ==  2'd0) begin fild_launch_clz = fild_launch_clz + 5'd2;  x = {x[29:0],  2'd0}; end
    if (!x[31])            begin fild_launch_clz = fild_launch_clz + 5'd1; end
end
wire [31:0] fild_c8_w       = fild_fast_clz[4]
                            ? (fild_fast_clz[3] ? {fild_fast_mag[7:0], 24'd0}  : {fild_fast_mag[15:0], 16'd0})
                            : (fild_fast_clz[3] ? {fild_fast_mag[23:0], 8'd0}  : fild_fast_mag);
wire [31:0] fild_c2_w       = fild_c8_w << {fild_fast_clz[2:1], 1'b0};
wire [31:0] fild_norm_w     = fild_fast_clz[0] ? {fild_c2_w[30:0], 1'b0} : fild_c2_w;
wire [79:0] fild_fast_raw80 = {fild_fast_sign, 15'd16414 - {10'd0, fild_fast_clz}, fild_norm_w, 32'd0};

// Exact normal/zero m32 classification of ST(0) from pure-FF shadow + tag (zero MLAB read & zero 40-bit OR!).
wire [1:0]  st0_tag_now     = tag_word[top*2 +: 2];
wire        st0_m32_exact_c = (st0_tag_now == 2'b01) ||
                              ((st0_tag_now == 2'b00) && slot_m32_exact_q[st0_phys_q]);
wire        st0_fist16_ok_c = slot_fist16_ok_q[st0_phys_q];
wire        st0_fist32_ok_c = slot_fist32_ok_q[st0_phys_q];
wire [31:0] st0_m32_data_c  = (st0_tag_now == 2'b01)
                            ? {st0_raw_now[79], 31'h0}
                            : {st0_raw_now[79], !st0_raw_now[71], st0_raw_now[70:64], st0_raw_now[62:40]};

task automatic start_store(
    input logic integer_store,
    input logic [1:0] width,
    input logic pop,
    input logic is_bcd,
    input logic is_direct_st32
);
    begin
        store_req        = 1'b1;
        store_req_int    = integer_store;
        store_req_w      = width;
        store_req_pop    = pop;
        store_req_bcd    = is_bcd;
        store_req_direct = is_direct_st32;
    end
endtask

// A loaded control word keeps the reserved bits as a 387/486 does: 15:13
// and 7 read as 0, bit 6 as 1 (FNINIT's 037Fh).
function automatic logic [15:0] x87_load_control_word(input logic [15:0] value);
    return (value & ~16'he0c0) | 16'h0040;
endfunction

task automatic accept_environment_word(
    input logic [2:0] word_index,
    input logic [15:0] value
);
    begin
        case (word_index)
            3'd0: control_word <= x87_load_control_word(value);
            3'd1: begin
                status_flags <= value;
                top_load_we   = 1'b1;
                top_load_val  = value[13:11];
            end
            3'd2: set_tag_word(value);
            default: ; // Instruction and operand pointers live in the 80386.
        endcase
    end
endtask

// RPTI may replay a memory command after the x87 has accepted it but before
// the CPU transfers the first operand word. Re-arming that exact empty receive
// transaction is idempotent; unrelated commands remain blocked.
wire cmdq_empty = (cmdq_cnt == 4'd0);
wire cmdq_full  = (cmdq_cnt == 4'd8);
wire        cmdq_head_is_m32 = cmdq_fop_head_q[11];
wire [10:0] cmdq_head_fop    = cmdq_fop_head_q[10:0];
wire [31:0] cmdq_head_data   = cmdq_byp_q ? cmdq_byp_data_q : cmdq_data_ram_q;
wire core_cmd_direct = !cmdq_empty;
wire core_cmd_direct_m32 = !cmdq_empty && cmdq_head_is_m32;
wire core_cmd_valid = core_cmd_direct || cmd_valid;
wire [10:0] core_cmd_fop = core_cmd_direct ? cmdq_head_fop : cmd_fop;
// Direct-m32 fast unpack (bypasses transfer_fifo & command_pending for FLD/FILD/D8 m32!).
wire        m32_fast_ok    = m32_is_normal(cmdq_head_data) || (cmdq_head_data[30:0] == 31'h0);
wire [79:0] m32_fast_raw80 = m32_is_normal(cmdq_head_data)
                           ? normal_m32_to_m80(cmdq_head_data)
                           : {cmdq_head_data[31], 79'h0};
wire [1:0]  m32_fast_tag   = m32_is_normal(cmdq_head_data) ? 2'b00 : 2'b01;
wire        fast_m32_fld   = core_cmd_direct_m32 && (cmdq_head_fop[10:8] == 3'd1) &&
                             (cmdq_head_fop[5:3] == 3'd0) && m32_fast_ok && stack_empty(top - 3'd1);
wire        fast_m32_fild  = core_cmd_direct_m32 && (cmdq_head_fop[10:8] == 3'd3) &&
                             (cmdq_head_fop[5:3] == 3'd0) && stack_empty(top - 3'd1);
wire        fast_m32_d8    = core_cmd_direct_m32 && (cmdq_head_fop[10:8] == 3'd0) &&
                             m32_fast_ok && !stack_empty(top);
wire        fast_cmp_m32_ok = fast_m32_d8 &&
                              (cmdq_head_fop[5:3] == 3'd2 || cmdq_head_fop[5:3] == 3'd3) &&
                              !tag_word[top*2 + 1];

// Non-blocking scoreboard dependency checks (PURE FOP/FF/tag/rmap/slot_busy: ZERO reads of stack_mem!).
wire st0_busy  = slot_busy[rmap[top]];
wire sti_busy  = slot_busy[rmap[cmdq_st_idx]];
wire st1_busy  = slot_busy[rmap[top + 3'd1]];
wire stm1_busy = slot_busy[rmap[top - 3'd1]];
wire cmdq_nonblock_ok = (rx_kind == RX_NONE) && (
    (!core_cmd_direct && direct_st32_req && !st0_busy) ||
    (core_cmd_direct && (
        (fast_m32_fld && !stm1_busy && !pipe_wb_valid) ||
        (fast_m32_fild && !stm1_busy && !pipe_wb_valid) ||
        (fast_m32_d8 && !st0_busy &&
         ((cmdq_head_fop[5:3] == 3'd1) ? !add_s0_busy :
          (cmdq_head_fop[5:3] == 3'd2 || cmdq_head_fop[5:3] == 3'd3) ||
          ((cmdq_head_fop[5:3] < 3'd6) || !div_busy))) ||
        ((cmdq_head_fop[10:3] == 8'h39) && !stack_empty(top) && !stack_empty(cmdq_st_idx) && !st0_busy && !sti_busy) ||
        ((cmdq_head_fop[10:3] == 8'h38) && !stack_empty(cmdq_st_idx) && stack_empty(top - 3'd1) && !sti_busy && !stm1_busy && !pipe_wb_valid) ||
        ((cmdq_head_fop == 11'h7C0) && !st0_busy) ||
        ((cmdq_head_fop[10:4] == 7'b101_1101) && !stack_empty(top) && !st0_busy && !sti_busy && !pipe_wb_valid) ||
        ((cmdq_head_fop == 11'h1E0 || cmdq_head_fop == 11'h1E1) && !stack_empty(top) && !st0_busy && !pipe_wb_valid) ||
        ((cmdq_head_fop == 11'h1E8 || cmdq_head_fop == 11'h1EE) && stack_empty(top - 3'd1) && !stm1_busy && !pipe_wb_valid) ||
        ((cmdq_head_fop == 11'h1E4) && !stack_empty(top) && !st0_busy) ||
        (((cmdq_head_fop == 11'h6D9) || (cmdq_head_fop == 11'h2E9)) &&
         !stack_empty(top) && !stack_empty(top + 3'd1) && !st0_busy && !st1_busy) ||
        ((cmdq_head_fop[7:6] == 2'b11) && !stack_empty(top) && !stack_empty(cmdq_st_idx) && !st0_busy && !sti_busy &&
         (((cmdq_head_fop[10:8] == 3'd0) && (cmdq_head_fop[5:3] == 3'd2 || cmdq_head_fop[5:3] == 3'd3)) ||
          ((cmdq_head_fop[10:8] == 3'd5) && (cmdq_head_fop[5:3] == 3'd4 || cmdq_head_fop[5:3] == 3'd5)))) ||
        (fast_reg_arith_grp && !st0_busy && !sti_busy &&
         ((cmdq_head_fop[5:3] == 3'd1 && !add_s0_busy) ||
          ((cmdq_head_fop[5:3] == 3'd0 || cmdq_head_fop[5:3] == 3'd4 || cmdq_head_fop[5:3] == 3'd5) ||
           ((cmdq_head_fop[5:3] >= 3'd6) && !div_busy))))
    ))
);

// Fast pipelined raw-m80 operand muxes & eligibilities for FDIV, FMUL, FADD/FSUB (strictly from cmdq_head_q!).
wire        fast_reg_arith_grp = (cmdq_head_fop[7:6] == 2'b11) &&
                                 ((cmdq_head_fop[10:8] == 3'd0) || (cmdq_head_fop[10:8] == 3'd4) ||
                                  ((cmdq_head_fop[10:8] == 3'd6) && (cmdq_head_fop[2:0] != 3'd0))) &&
                                 !stack_empty(top) && !stack_empty(cmdq_st_idx);
wire        fp_rev   = (cmdq_head_fop[5:3] == 3'd5 || cmdq_head_fop[5:3] == 3'd7);
wire [79:0] fp_rhs   = fast_m32_d8 ? m32_fast_raw80 : sti_raw_now;
// Every normal m32 has 80-bit biased exp in [16257, 16510], strictly inside [12288, 20479].
wire        fp_st0_zero  = (st0_tag_now == 2'b01);
wire        fp_rhs_zero  = fast_m32_d8 ? (cmdq_head_data[30:0] == 31'h0) : (tag_word[cmdq_st_idx*2 +: 2] == 2'b01);
wire        fp_st0_mid   = slot_fast_mid_q[st0_phys_q];
wire        fp_rhs_mid   = fast_m32_d8 ? m32_is_normal(cmdq_head_data) : slot_fast_mid_q[rmap[cmdq_st_idx]];
wire        fp_both_mid  = control_word[5] && fp_st0_mid && fp_rhs_mid;
wire        fp_add_ok    = control_word[5] && (fp_st0_mid || fp_st0_zero) && (fp_rhs_mid || fp_rhs_zero);
wire fast_div_m32_ok = fast_m32_d8 && (cmdq_head_fop[5:3] >= 3'd6) && !div_busy && fp_both_mid;
wire fast_div_reg_ok = !fast_m32_d8 && fast_reg_arith_grp && (cmdq_head_fop[5:3] >= 3'd6) && !div_busy && fp_both_mid;
wire fast_mul_m32_ok = fast_m32_d8 && (cmdq_head_fop[5:3] == 3'd1) && fp_add_ok;
wire fast_mul_reg_ok = !fast_m32_d8 && fast_reg_arith_grp && (cmdq_head_fop[5:3] == 3'd1) && fp_add_ok;
wire fast_add_m32_ok = fast_m32_d8 &&
                       (cmdq_head_fop[5:3] == 3'd0 || cmdq_head_fop[5:3] == 3'd4 || cmdq_head_fop[5:3] == 3'd5) &&
                       fp_add_ok;
wire fast_add_reg_ok = !fast_m32_d8 && fast_reg_arith_grp &&
                       (cmdq_head_fop[5:3] == 3'd0 || cmdq_head_fop[5:3] == 3'd4 || cmdq_head_fop[5:3] == 3'd5) &&
                       fp_add_ok;
wire fast_m32_d8_ok       = fast_cmp_m32_ok || fast_div_m32_ok || fast_mul_m32_ok || fast_add_m32_ok;
wire fast_cmd_handles_m32 = (rx_kind == RX_NONE) && (fast_m32_fld || fast_m32_fild || fast_m32_d8_ok);
wire [2:0]     fast_pipe_dest_arch = (!fast_m32_d8 && (cmdq_head_fop[10:8] != 3'd0))
                                   ? cmdq_st_idx : top;
// Pure cmdq_head_q default stack-A selector: decouples core_direct_fire/slot_busy/poly_phase from 80-bit stk_a_val!
wire [2:0] cmdq_fast_stk_sel =
    ((cmdq_head_fop[10:4] == 7'b101_1101) || (cmdq_head_fop == 11'h1E0) ||
     (cmdq_head_fop == 11'h1E1) || (cmdq_head_fop[10:3] == 8'h38)) ? STK_SRC_REG :
    STK_SRC_FAST;
// Pure cmdq_head_q default stack-A arch index: severs tag_word/fcmp_pops from stk_w_phys (fo=168) -> slot_*_q!
wire [2:0] cmdq_fast_stk_arch =
    (cmdq_head_fop[10:4] == 7'b101_1101)                   ? cmdq_st_idx :
    (cmdq_head_fop == 11'h1E0 || cmdq_head_fop == 11'h1E1) ? top         :
                                                             (top - 3'd1);
wire           core_direct_fire = core_cmd_direct && core_fast_ready && (pipes_idle || cmdq_nonblock_ok);
wire           core_st32_fire   = !core_cmd_direct && cmd_valid && direct_st32_req && core_fast_ready && !st0_busy;
assign div_req_dest_phys = rmap[fast_pipe_dest_arch];
assign div_req_dest_arch = fast_pipe_dest_arch;
assign div_req_valid     = core_direct_fire && (fast_div_m32_ok || fast_div_reg_ok);
assign mul_req_dest_phys = rmap[fast_pipe_dest_arch];
assign mul_req_valid     = core_direct_fire && (fast_mul_m32_ok || fast_mul_reg_ok);
assign add_req_dest_phys = rmap[fast_pipe_dest_arch];
assign add_req_dest_arch = fast_pipe_dest_arch;
assign add_req_valid     = core_direct_fire && (fast_add_m32_ok || fast_add_reg_ok);
wire   add_req_is_sub    = (cmdq_head_fop[5:3] != 3'd0);

wire restartable_rx_command = !core_cmd_direct && (rx_kind != RX_NONE) &&
                              (tx_kind == TX_NONE) &&
                              (transfer_count == 2'd0) &&
                              (cmd_fop == last_fop);
wire core_idle_nonrx = (tx_kind == TX_NONE) &&
                       (rx_commit_kind_r == RX_NONE) &&
                       (transfer_count == 2'd0) &&
                       !command_pending &&
                       !cold_b_pend_q && !frstor_commit_q &&
                       !bcd_convert_pending && !bcd_load_pending &&
                       !fist_fast_pending && !fild_fast_pending &&
                       !indef_pend_q && !fxam_pend_q &&
                       !direct_st32_active && !fast_st32_valid &&
                       !v2_exec_pending &&
                       !v2_exec_busy && !v2_exec_done &&
                       !pipe_cold_active_r &&
                       !fptan_trans_pending && !fptan_div_pending &&
                       !fptan_push_after_result &&
                       (fscale_phase == FSCALE_IDLE) &&
                       (fprem_phase == FPREM_IDLE) &&
                       !poly_log2_fild && !poly_active &&
                       !read_resp_valid;
wire core_fast_ready = core_idle_nonrx && (rx_kind == RX_NONE) && !memory_math_pending;
wire core_fast_fire  = core_cmd_valid && core_fast_ready && (pipes_idle || cmdq_nonblock_ok);
wire core_cmd_ready  = (core_fast_ready && (pipes_idle || cmdq_nonblock_ok)) ||
                       (core_idle_nonrx && restartable_rx_command && pipes_idle);
wire core_cmd_fire   = core_fast_fire || (cmd_valid && core_idle_nonrx && restartable_rx_command && pipes_idle);
wire core_idle_ready = core_fast_ready && pipes_idle;
// Direct commands remain ordered ahead of later bridge commands. Only
// masked-exception mode permits capture while a predecessor is still active.
assign direct_m32_ready      = !cmdq_full && !cmd_valid && (queue_safe || idle_cmd_ready);
assign cmd_ready             = cmdq_empty && core_cmd_ready;
assign idle_cmd_ready        = cmdq_empty && core_idle_ready;
assign st32_cmd_ready        = cmdq_empty && core_fast_ready && !st0_busy;
assign direct_m32_slot_ready = (cmdq_cnt < 4'd6) && queue_safe;
assign status_word_out       = status_word;
assign word_in_ready = (rx_kind != RX_NONE) && transfer_push_ready;
assign read_req_ready = !read_resp_valid &&
                        (!read_req_data_port ||
                         ((tx_kind != TX_NONE) && transfer_pop_valid));
wire [2:0] rx_fragment_bytes = transfer_byte_count(transfer_pop_data[35:32]);
wire [3:0] rx_byte_count_next = rx_byte_count + rx_fragment_bytes;
// The 80386 sends a numeric operand low part first in whole 16-bit words
// (dwords, or words from 16-bit code and the m80 tail), so fragments land at
// even byte offsets with their bytes in the low lanes.
// Direct 5-lane 2:1 placement (each 16-bit lane only ever selects data[15:0] or data[31:16]!).
wire [3:0]  rx_place_be = (rx_kind == RX_STATE) ? 4'hf : transfer_pop_data[35:32];
logic [79:0] rx_payload_next;
always_comb begin
    logic [2:0] s0;
    s0              = rx_byte_count[3:1];
    rx_payload_next = xfer_buf;
    if (rx_place_be[0]) begin
        case (s0)
            3'd0: rx_payload_next[15:0]  = transfer_pop_data[15:0];
            3'd1: rx_payload_next[31:16] = transfer_pop_data[15:0];
            3'd2: rx_payload_next[47:32] = transfer_pop_data[15:0];
            3'd3: rx_payload_next[63:48] = transfer_pop_data[15:0];
            3'd4: rx_payload_next[79:64] = transfer_pop_data[15:0];
            default: ;
        endcase
    end
    if (rx_place_be[2]) begin
        case (s0)
            3'd0: rx_payload_next[31:16] = transfer_pop_data[31:16];
            3'd1: rx_payload_next[47:32] = transfer_pop_data[31:16];
            3'd2: rx_payload_next[63:48] = transfer_pop_data[31:16];
            3'd3: rx_payload_next[79:64] = transfer_pop_data[31:16];
            default: ;
        endcase
    end
end
// synthesis translate_off
always_ff @(posedge clk) begin
    if (!reset && transfer_pop_valid && (rx_kind != RX_NONE) &&
        (rx_kind != RX_ENV) && (rx_kind != RX_STATE) &&
        (rx_byte_count[0] ||
         !((transfer_pop_data[35:32] == 4'hf) || (transfer_pop_data[35:32] == 4'h3))))
        $error("x87 operand fragment be=%h at byte %0d is not a low-lane dword/word",
               transfer_pop_data[35:32], rx_byte_count);
end
// synthesis translate_on
wire v2_exec_start = v2_exec_pending && !v2_exec_busy;
// Serial 1-nibble/cycle BCD adjuster (single 4-bit adder replaces 18 parallel adders!).
wire [63:0] bcd_bin_q   = {arith_operand_b.exp[10:0], arith_operand_b.sig};
wire  [3:0] bcd_nib_cur = xfer_buf[3:0];
wire  [3:0] bcd_nib_adj = bcd_load_pending
    ? ((bcd_nib_cur >= 4'd8) ? (bcd_nib_cur - 4'd3) : bcd_nib_cur)
    : ((bcd_nib_cur >= 4'd5) ? (bcd_nib_cur + 4'd3) : bcd_nib_cur);
// Pseudo-denormals (exp == 0 with integer bit sig[52] == 1) have effective biased
// exponent 1 on Intel 387/486 (tested by Windows NT 4.0 SETUPLDR FSCALE check).
wire [14:0] fscale_base_exp =
    (arith_operand_a.exp == 15'd0 && arith_operand_a.sig[52]) ? 15'd1 : arith_operand_a.exp;
wire signed [17:0] fscale_scaled_exp =
    $signed({3'b000, fscale_base_exp}) + $signed({fscale_delta[16], fscale_delta});
assign busy_n = !(((v2_exec_owner == EXEC_MATH) &&
                   (v2_exec_pending || v2_exec_busy)) ||
                  div_busy || mul_busy || add_busy ||
                  poly_active ||
                  bcd_convert_pending || bcd_load_pending ||
                  fist_fast_pending || fild_fast_pending ||
                  (fscale_phase != FSCALE_IDLE) ||
                  (command_pending && command_is_arithmetic));
// PEREQ releases the 80386 coprocessor-wait microcode as well as requesting
// operand transfers. Keep it asserted throughout an accepted command because
// a one-cycle completion pulse can precede the CPU's CORWAIT sample.
assign pereq = (rx_kind != RX_NONE) || (rx_commit_kind_r != RX_NONE) || poly_active ||
               ((tx_kind != TX_NONE) && transfer_pop_valid) ||
               !cmdq_empty || command_pending ||
               cold_b_pend_q || frstor_commit_q ||
               memory_math_pending ||
               bcd_convert_pending || bcd_load_pending ||
               fist_fast_pending || fild_fast_pending ||
               direct_st32_active || fast_st32_valid ||
               v2_exec_pending || v2_exec_busy || v2_exec_done ||
               fptan_trans_pending || fptan_div_pending ||
               fptan_push_after_result ||
               (fscale_phase != FSCALE_IDLE) ||
               poly_log2_fild || poly_active ||
               status_read_pending || command_complete_pulse ||
               (pereq_release_hold != 2'b00) || !pipes_idle || indef_pend_q || fxam_pend_q;
assign error_n = !status_flags[7];
logic queue_safe_r;
always_ff @(posedge clk) begin
    if (reset) queue_safe_r <= 1'b1;
    else       queue_safe_r <= &control_word[5:0] && !status_flags[7];
end
assign queue_safe = queue_safe_r;

// One physical three-word queue serves both protocol directions. A command
// cannot change direction until the queue is empty.
always_comb begin
    tx_produce_valid = (tx_kind != TX_NONE) && !tx_generation_done;
    tx_produce_data = 36'h0;
    case (tx_kind)
        TX_VALUE: begin
            tx_produce_data[31:0] = xfer_buf[31:0];
            tx_produce_data[35:32] =
                (tx_index + 5'd1 == {3'h0, tx_count}) ? tx_last_be : 4'hf;
        end
        TX_ENV, TX_STATE: begin
            // The environment fields are architecturally 16 bits even when
            // the 32-bit format leaves two padding bytes after each field.
            tx_produce_data[35:32] = (tx_index < 5'd7) ? 4'h3 : 4'hf;
            if (tx_index == 5'd0)
                tx_produce_data[31:0] = {16'h0, control_word};
            else if (tx_index == 5'd1)
                tx_produce_data[31:0] = {16'h0, status_word};
            else if (tx_index == 5'd2)
                tx_produce_data[31:0] =
                    {16'h0, architectural_tag_word()};
            else if (tx_index < 5'd7)
                tx_produce_data[31:0] = 32'h0;
            else
                tx_produce_data[31:0] = (state_sub >= 3'd2)
                                      ? {xfer_buf[15:0], state_rem16} : xfer_buf[31:0];
        end
        default: ;
    endcase

    if (core_cmd_direct_m32 && core_cmd_valid && core_cmd_ready && !fast_cmd_handles_m32)
        transfer_push_valid = 1'b1;
    else
        transfer_push_valid = (rx_kind != RX_NONE) ? word_in_valid : tx_produce_valid;
    // Pure-FF transfer_push_data mux: when core_cmd_ready, rx_kind==NONE && tx_kind==NONE,
    // so decoupling !fast_cmd_handles_m32 severs stack_mem_b -> fp_add_ok -> transfer_fifo M10K!
    transfer_push_data = (rx_kind != RX_NONE) ? {word_in_be, word_in_data}
                       : (tx_kind != TX_NONE) ? tx_produce_data
                       : {4'hf, cmdq_head_data};
    transfer_pop_ready = (rx_kind != RX_NONE) ? !frstor_commit_q
                       : ((tx_kind != TX_NONE) && read_req_valid &&
                          read_req_ready && read_req_data_port);
end

// When tx_kind != TX_NONE, rx_kind == RX_NONE and core_cmd_ready == 0, so
// transfer_push_valid is always tx_produce_valid (decouples tx_state_shift from fast_*_elig!).
assign tx_produce_fire = tx_produce_valid && transfer_push_ready;
assign tx_consume_fire = (tx_kind != TX_NONE) &&
                         transfer_pop_valid && transfer_pop_ready;

// Command decode and stack operands are synchronous and return together one
// cycle after command acceptance. This keeps FOP classification out of the
// command-dispatch datapath without adding a protocol cycle.
x87_command_rom command_rom (
    .clk(clk),
    .address(command_pending ? last_fop : core_cmd_fop),
    .decode(command_decode_rom)
);

`ifdef X87_ABLATE
// Area measurement only: X87_ABLATE is a feature bitmask whose commands and
// executor operations are decoded as absent, so synthesis prunes their logic.
localparam int X87_ABLATE_MASK = `X87_ABLATE;
function automatic logic ablated_action(input x87_command_action_t action);
    return (X87_ABLATE_MASK[0] && (action == X87_CMD_STORE_BCD)) ||
           (X87_ABLATE_MASK[1] && (action == X87_CMD_FSCALE)) ||
           (X87_ABLATE_MASK[2] && (action == X87_CMD_FPREM)) ||
           (X87_ABLATE_MASK[3] && ((action == X87_CMD_FYL2X) ||
                                   (action == X87_CMD_F2XM1))) ||
           (X87_ABLATE_MASK[4] && ((action == X87_CMD_FPTAN) ||
                                   (action == X87_CMD_FPATAN) ||
                                   (action == X87_CMD_TRIG))) ||
           (X87_ABLATE_MASK[5] && ((action == X87_CMD_TX_ENV) ||
                                   (action == X87_CMD_TX_STATE) ||
                                   (action == X87_CMD_RX_ENV) ||
                                   (action == X87_CMD_RX_STATE)));
endfunction
function automatic logic ablated_exec_op(input x87_exec_op_t op);
    return (X87_ABLATE_MASK[4] && (op == X87_ARITH_TRANS)) ||
           (X87_ABLATE_MASK[6] && ((op == X87_ARITH_DIV) || (op == X87_ARITH_SQRT))) ||
           (X87_ABLATE_MASK[7] && (op == X87_ARITH_MUL)) ||
           (X87_ABLATE_MASK[8] && ((op == X87_CONVERT_FILD) || (op == X87_CONVERT_FIST))) ||
           (X87_ABLATE_MASK[9] && ((op == X87_CONVERT_FLD_M32) || (op == X87_CONVERT_FLD_M64) ||
                                   (op == X87_CONVERT_FST_M32) || (op == X87_CONVERT_FST_M64))) ||
           (X87_ABLATE_MASK[10] && (op == X87_CONVERT_FRNDINT)) ||
           (X87_ABLATE_MASK[11] && ((op == X87_ARITH_ADD) || (op == X87_ARITH_SUB)));
endfunction
always_comb begin
    command_decode = command_decode_rom;
    if (ablated_action(command_decode_rom.action))
        command_decode.action = X87_CMD_NONE;
end
assign v2_exec_op_port = ablated_exec_op(v2_exec_op) ? X87_ARITH_COMPARE : v2_exec_op;
`else
assign command_decode = command_decode_rom;
assign v2_exec_op_port = v2_exec_op;
`endif

x87_transfer_fifo transfer_fifo (
    .clk(clk),
    .reset(reset),
    .clear(1'b0),
    .push_valid(transfer_push_valid),
    .push_data(transfer_push_data),
    .push_ready(transfer_push_ready),
    .pop_valid(transfer_pop_valid),
    .pop_data(transfer_pop_data),
    .pop_ready(transfer_pop_ready),
    .count(transfer_count)
);

// Operand reads: A while the predicate is checked, B the cycle after.
// When poly is idle, poly_const_rom doubles as the 80-bit FLD1..FLDZ constant ROM (indices 112..125).
wire [2:0] fldc_arg = command_pending ? last_fop[2:0] : core_cmd_fop[2:0];
wire       fldc_up  = (fldc_arg == 3'd1) ? (control_word[11:10] == 2'b10) : !control_word[10];
always_comb begin
    if ((poly_phase == POLY_IDLE) || (poly_phase == POLY_WAIT)) begin
        // Pre-address M10K scratch slots 16 (FPREM ST0) / 17 (FPREM ST1 & FSINCOS/FPTAN cos(x)).
        poly_saddr = (fprem_phase == FPREM_MULTIPLY) ? 5'd16 : 5'd17;
        poly_caddr = {3'b111, fldc_arg, fldc_up};
    end else if (poly_phase == POLY_FETCH_B) begin
        poly_saddr = {1'b0, poly_word.b_index[3:0]};
        poly_caddr = poly_word.b_index + (poly_word.b_id ? {5'd0, poly_id} : 7'd0);
    end else begin
        poly_saddr = {1'b0, poly_word.a_index[3:0]};
        poly_caddr = poly_word.a_index + (poly_word.a_id ? {5'd0, poly_id} : 7'd0);
    end
end
// Infer synchronous M10K ROMs for poly_word (256x36 = 1 M10K) and poly_const (128x80 = 2 M10Ks)
(* romstyle = "M10K" *) logic [35:0] poly_word_rom  [0:255];
(* romstyle = "M10K" *) logic [79:0] poly_const_rom [0:127];
initial begin
    for (int i = 0; i < 256; i++) poly_word_rom[i]  = x87_poly_word(8'(i));
    for (int i = 0; i < 128; i++) poly_const_rom[i] = x87_poly_const(7'(i));
end
logic [35:0] poly_word_raw_q;
logic [79:0] poly_const_raw_q;
always_ff @(posedge clk) begin
    poly_const_raw_q <= poly_const_rom[poly_caddr];
    if (poly_phase == POLY_DECODE)
        poly_word_raw_q <= poly_word_rom[poly_pc];
end
assign poly_word    = x87_poly_word_t'(poly_word_raw_q);
assign poly_const_q = x87_reg_t'(poly_const_raw_q[74:0]);
x87_reg_t poly_op_read;
logic [2:0] poly_round_low3;               // n mod 8 of the RND result's magnitude
wire poly_use_const = (poly_phase != POLY_IDLE) &&
                      ((poly_phase == POLY_FETCH_B) ? poly_word.a_const : poly_word.b_const);
assign poly_op_read = poly_use_const ? poly_const_q : poly_scratch_q;
assign poly_round_low3 = x87_integer_low3(v2_exec_result);

wire [1:0] executor_rounding_mode =
    poly_internal                ? 2'b00 :
    (fprem_phase == FPREM_ROUND) ? (fprem_nearest ? 2'b00 : 2'b11)
                                 : control_word[11:10];

wire        add_launch_cold = cold_pipe_launch && cold_pipe_is_add;
wire        mul_launch_cold = cold_pipe_launch && cold_pipe_is_mul;
wire        div_launch_cold = cold_pipe_launch && cold_pipe_is_div;
wire        pipe_cold_pc24  = poly_internal ? 1'b0 : (control_word[9:8] == 2'b00);
wire [1:0]  pipe_cold_rc    = executor_rounding_mode;

// Single shared fast/cold operand mux across u_fp_mul, u_fp_add, and u_fp_div!
// Identical D-inputs allow Quartus to auto-merge 110+ input pipeline FFs between u_fp_mul and u_fp_add!
wire        pipe_a_sign = cold_pipe_launch ? arith_operand_a.sign : st0_raw_now[79];
wire [14:0] pipe_a_exp  = cold_pipe_launch ? arith_operand_a.exp  : st0_raw_now[78:64];
wire [52:0] pipe_a_sig  = cold_pipe_launch ? arith_operand_a.sig  : st0_raw_now[63:11];
wire  [2:0] pipe_a_grs  = cold_pipe_launch ? {arith_operand_a.guard_bit, arith_operand_a.round_bit, arith_operand_a.sticky_bit} : 3'b000;
wire        pipe_b_sign = cold_pipe_launch ? arith_operand_b.sign : fp_rhs[79];
wire [14:0] pipe_b_exp  = cold_pipe_launch ? arith_operand_b.exp  : fp_rhs[78:64];
wire [52:0] pipe_b_sig  = cold_pipe_launch ? arith_operand_b.sig  : fp_rhs[63:11];
wire  [2:0] pipe_b_grs  = cold_pipe_launch ? {arith_operand_b.guard_bit, arith_operand_b.round_bit, arith_operand_b.sticky_bit} : 3'b000;
wire        pipe_pc24   = cold_pipe_launch ? pipe_cold_pc24       : (control_word[9:8] == 2'b00);
wire  [1:0] pipe_rc     = cold_pipe_launch ? pipe_cold_rc         : control_word[11:10];
wire        div_swap_ab = !cold_pipe_launch && fp_rev;

x87_fp_div u_fp_div (
    .clk           (clk),
    .reset         (reset),
    .req_valid     (div_req_valid || div_launch_cold),
    .req_cold      (cold_pipe_launch),
    .req_ready     (div_req_ready),
    .req_dest_phys (div_req_dest_phys),
    .req_dest_arch (div_req_dest_arch),
    .req_sign      (pipe_a_sign ^ pipe_b_sign),
    .req_a_exp     (div_swap_ab ? pipe_b_exp : pipe_a_exp),
    .req_a_sig53   (div_swap_ab ? pipe_b_sig : pipe_a_sig),
    .req_b_exp     (div_swap_ab ? pipe_a_exp : pipe_b_exp),
    .req_b_sig53   (div_swap_ab ? pipe_a_sig : pipe_b_sig),
    .req_pc24      (pipe_pc24),
    .req_rc        (pipe_rc),
    .wb_stall      (mul_done || add_done),
    .busy          (div_busy),
    .busy_cold     (div_busy_cold),
    .busy_phys     (div_busy_phys),
    .done          (div_done),
    .done_cold     (div_done_cold),
    .done_dest_phys(div_done_dest_phys),
    .done_dest_arch(div_done_dest_arch),
    .done_sign     (div_done_sign),
    .done_exp      (div_done_exp),
    .done_sig53    (div_done_sig53),
    .done_g        (div_done_g),
    .done_s        (div_done_s),
    .done_pc24     (div_done_pc24),
    .done_rc       (div_done_rc)
);

x87_fp_mul u_fp_mul (
    .clk           (clk),
    .reset         (reset),
    .req_valid     (mul_req_valid || mul_launch_cold),
    .req_cold      (cold_pipe_launch),
    .req_dest_phys (mul_req_dest_phys),
    .req_dest_arch (fast_pipe_dest_arch),
    .req_seq       (c1_seq_next),
    .req_is_zero   (!cold_pipe_launch && (fp_st0_zero || fp_rhs_zero)),
    .req_sign      (pipe_a_sign ^ pipe_b_sign),
    .req_a_exp     (pipe_a_exp),
    .req_a_sig     (pipe_a_sig),
    .req_a_grs     (pipe_a_grs),
    .req_b_exp     (pipe_b_exp),
    .req_b_sig     (pipe_b_sig),
    .req_b_grs     (pipe_b_grs),
    .req_pc24      (pipe_pc24),
    .req_rc        (pipe_rc),
    .busy          (mul_busy),
    .busy_mask     (mul_busy_mask),
    .done          (mul_done),
    .done_cold     (mul_done_cold),
    .done_dest_phys(mul_done_dest_phys),
    .done_dest_arch(mul_done_dest_arch),
    .done_seq      (mul_done_seq),
    .done_is_zero  (mul_done_is_zero),
    .done_sign     (mul_done_sign),
    .done_exp      (mul_done_exp),
    .done_sig53    (mul_done_sig53),
    .done_g        (mul_done_g),
    .done_s        (mul_done_s),
    .done_pc24     (mul_done_pc24),
    .done_rc       (mul_done_rc)
);

x87_fp_add u_fp_add (
    .clk           (clk),
    .reset         (reset),
    .req_valid     (add_req_valid || add_launch_cold),
    .req_cold      (cold_pipe_launch),
    .req_dest_phys (add_req_dest_phys),
    .req_dest_arch (add_req_dest_arch),
    .req_seq       (c1_seq_next),
    .req_a_zero    (cold_pipe_launch ? 1'b0 : fp_st0_zero),
    .req_a_sign    (pipe_a_sign ^ (!cold_pipe_launch && fp_rev)),
    .req_a_exp     (pipe_a_exp),
    .req_a_sig53   (pipe_a_sig),
    .req_a_grs     (pipe_a_grs),
    .req_b_zero    (cold_pipe_launch ? 1'b0 : fp_rhs_zero),
    .req_b_sign    (pipe_b_sign ^ (!cold_pipe_launch && fp_rev)),
    .req_b_exp     (pipe_b_exp),
    .req_b_sig53   (pipe_b_sig),
    .req_b_grs     (pipe_b_grs),
    .req_sub       (cold_pipe_launch ? (v2_exec_op == X87_ARITH_SUB) : add_req_is_sub),
    .req_pc24      (pipe_pc24),
    .req_rc        (pipe_rc),
    .s0_busy       (add_s0_busy),
    .busy          (add_busy),
    .busy_mask     (add_busy_mask),
    .done          (add_done),
    .done_cold     (add_done_cold),
    .done_dest_phys(add_done_dest_phys),
    .done_dest_arch(add_done_dest_arch),
    .done_seq      (add_done_seq),
    .done_is_zero  (add_done_is_zero),
    .done_sign     (add_done_sign),
    .done_exp      (add_done_exp),
    .done_sig53    (add_done_sig53),
    .done_g        (add_done_g),
    .done_s        (add_done_s),
    .done_pc24     (add_done_pc24),
    .done_rc       (add_done_rc)
);

// synthesis translate_off
always_ff @(posedge clk) begin
    if (!reset && ((mul_done && add_done) || (mul_done && div_done) || (add_done && div_done)))
        $fatal(1, "x87 shared writeback collision: mul=%0d add=%0d div=%0d", mul_done, add_done, div_done);
end
// synthesis translate_on

// Single shared full-range IEEE-754 rounder across fast & cold mul_done / add_done / div_done.
always_comb begin
    logic               r_sign, r_g_in, r_s_in, r_pc24, r_is_zero;
    logic signed [16:0] r_exp_in;
    logic signed [17:0] rexp18;
    logic [52:0]        r_sig_in, rsig;
    logic  [1:0]        r_rc;
    logic               g, s, inx, inc, ovf_inf;
    logic [53:0]        r54;
    if (mul_done) begin
        r_is_zero = mul_done_is_zero;
        r_sign    = mul_done_sign;
        r_exp_in  = mul_done_exp;
        r_sig_in  = mul_done_sig53;
        r_g_in    = mul_done_g;
        r_s_in    = mul_done_s;
        r_pc24    = mul_done_pc24;
        r_rc      = mul_done_rc;
    end else if (add_done) begin
        r_is_zero = add_done_is_zero;
        r_sign    = add_done_sign;
        r_exp_in  = add_done_exp;
        r_sig_in  = add_done_sig53;
        r_g_in    = add_done_g;
        r_s_in    = add_done_s;
        r_pc24    = add_done_pc24;
        r_rc      = add_done_rc;
    end else begin
        r_is_zero = 1'b0;
        r_sign    = div_done_sign;
        r_exp_in  = div_done_exp;
        r_sig_in  = div_done_sig53;
        r_g_in    = div_done_g;
        r_s_in    = div_done_s;
        r_pc24    = div_done_pc24;
        r_rc      = div_done_rc;
    end

    pipe_wb_reg        = '0;
    pipe_wb_ovf        = 1'b0;
    pipe_wb_unf        = 1'b0;
    pipe_wb_inexact    = 1'b0;
    pipe_wb_rounded_up = 1'b0;
    pipe_wb_raw80      = {r_sign, 79'd0};

    if (r_is_zero) begin
        pipe_wb_reg.sign     = r_sign;
        pipe_wb_reg.class_id = X87_ZERO;
    end else begin
        logic [52:0] r_sig_masked;
        g   = r_pc24 ? r_sig_in[28] : r_g_in;
        s   = r_pc24 ? ((|r_sig_in[27:0]) || r_g_in || r_s_in) : r_s_in;
        inx = g || s;
        case (r_rc)
            2'b00:   inc = g && (s || (r_pc24 ? r_sig_in[29] : r_sig_in[0]));
            2'b01:   inc = r_sign && inx;
            2'b10:   inc = !r_sign && inx;
            default: inc = 1'b0;
        endcase
        r_sig_masked = r_pc24 ? {r_sig_in[52:29], 29'd0} : r_sig_in;
        r54 = {1'b0, r_sig_masked} + (inc ? (r_pc24 ? 54'h00_0000_2000_0000 : 54'd1) : 54'd0);
        rexp18 = $signed({r_exp_in[16], r_exp_in}) + (r54[53] ? 18'sd1 : 18'sd0);
        rsig   = r54[53] ? {1'b1, 52'd0} : r54[52:0];
        pipe_wb_rounded_up = inc;
        if (rexp18 >= 18'sd32767) begin
            ovf_inf = (r_rc == 2'b00) ? 1'b1 :
                      (r_rc == 2'b01) ? r_sign :
                      (r_rc == 2'b10) ? !r_sign : 1'b0;
            pipe_wb_ovf     = 1'b1;
            pipe_wb_inexact = 1'b1;
            pipe_wb_reg.sign     = r_sign;
            pipe_wb_reg.exp      = ovf_inf ? 15'h7fff : 15'h7ffe;
            pipe_wb_reg.sig      = ovf_inf ? {1'b1, 52'd0} : {53{1'b1}};
            pipe_wb_reg.class_id = ovf_inf ? X87_INFINITY : X87_NORMAL;
        end else if (rexp18 <= 18'sd0) begin
            pipe_wb_unf          = 1'b1;
            pipe_wb_inexact      = 1'b1;
            pipe_wb_reg.sign     = r_sign;
            pipe_wb_reg.class_id = X87_ZERO;
        end else begin
            pipe_wb_inexact      = inx;
            pipe_wb_reg.sign     = r_sign;
            pipe_wb_reg.exp      = rexp18[14:0];
            pipe_wb_reg.sig      = rsig;
            pipe_wb_reg.class_id = X87_NORMAL;
            pipe_wb_raw80        = {r_sign, rexp18[14:0], rsig, 11'd0};
        end
    end
end

x87_executor executor (
    .clk(clk),
    .reset(reset),
    .start(v2_exec_start),
    .exec_op(v2_exec_op_port),
    .integer_size(v2_exec_size),
    .precision_control(poly_internal ? 2'b11 : control_word[9:8]),
    .rounding_mode(executor_rounding_mode),
    .quiet_compare(arith_quiet_compare),
    .unsigned_fist(store_bcd),
    .trans_cosine(trans_cosine),
    .trans_atan2(trans_atan2),
    .operand(arith_operand_a),
    .operand_b(arith_operand_b),
    .transfer_in(xfer_buf[63:0]),
    .busy(v2_exec_busy),
    .done(v2_exec_done),
    .commit_action(v2_exec_commit),
    .result(v2_exec_result),
    .transfer_out(v2_exec_transfer_out),
    .invalid(v2_exec_invalid),
    .inexact(v2_exec_inexact),
    .divide_by_zero(v2_exec_divide_by_zero),
    .overflow(v2_exec_overflow),
    .underflow(v2_exec_underflow),
    .denormal_operand(v2_exec_denormal_operand),
    .range_incomplete(v2_exec_range_incomplete),
    .rounded_up(v2_exec_rounded_up),
    .compare_unordered(v2_compare_unordered),
    .compare_less(v2_compare_less),
    .compare_equal(v2_compare_equal),
    .debug_uaddr(v2_exec_uaddr)
);

// Clean synchronous 1-M10K backing store for 32b cmdq_data_mem (1 M10K total; 12b fop stays in fast FFs!).
wire        cmdq_enq_ram_w     = !reset && direct_m32_valid && direct_m32_ready;
wire        cmdq_deq_ram_w     = !reset && core_direct_fire;
wire  [2:0] cmdq_raddr_ram_w   = cmdq_deq_ram_w ? (cmdq_head + 3'd1) : cmdq_head;
always_ff @(posedge clk) begin
    if (cmdq_enq_ram_w)
        cmdq_data_mem[cmdq_tail] <= direct_m32_data;
    cmdq_data_ram_q <= cmdq_data_mem[cmdq_raddr_ram_w];
end

always_ff @(posedge clk) begin
    logic  [3:0] xfer_sel;
    logic [15:0] rx_exp16_v;
    logic        tx_force_indef;
    logic  [2:0] xbus_sel;
    logic  [2:0] x_const_k;
    logic        x_const_sign;
    logic  [1:0] conv_sel;             // Dedicated STK_SRC_CONV mux (severs command_pending/xbus_sel from stack_mem!)
    logic  [1:0] conv_const_k;         // 0=ZERO, 1=ONE, 2=HALF, 3=INF
    logic        conv_const_sign;
    logic        x_poly_abs, x_poly_neg;
    logic        fscale_exp_3fff, fscale_force_norm, fscale_zero_sign;
    logic        fscale_patch_exp, fscale_patch_norm, fscale_sh_opa_l;
    logic  [1:0] opb_mode;             // 0=x_wr_opb, 1=load v2_exec_transfer_out, 2=shl1, 3=shr1
    logic        x_wr_opa, x_wr_opb;
    x87_reg_t    conv_bus, x_bus;
    xfer_sel   = 4'd0;
    rx_exp16_v = 16'h0;
    tx_force_indef = 1'b0;
    xbus_sel = XBUS_EXEC;
    x_const_k = XCONST_ZERO;
    x_const_sign = 1'b0;
    conv_sel = 2'd0;
    conv_const_k = 2'd0;
    conv_const_sign = 1'b0;
    x_poly_abs = 1'b0;
    x_poly_neg = 1'b0;
    fscale_exp_3fff = 1'b0;
    fscale_force_norm = 1'b0;
    fscale_zero_sign = 1'b0;
    fscale_patch_exp = 1'b0;
    fscale_patch_norm = 1'b0;
    fscale_sh_opa_l = 1'b0;
    opb_mode = 2'd0;
    x_wr_opa = 1'b0;
    x_wr_opb = 1'b0;
    poly_we = 1'b0;
    poly_waddr = 5'd0;
    conv_bus = '0;
    x_bus = '0;
    top_load_we   = 1'b0;
    top_load_val  = 3'd0;
    top_delta     = 3'd0;
    rmap_rst_req  = 1'b0;
    fxch_swap_req = 1'b0;
    fxch_swap_idx = 3'd0;
    exc_set       = 6'd0;
    stk_a_we = 1'b0;
    stk_a_arch = (v2_exec_done || cold_wb_pend_q)
               ? (fxtract_exp_pending        ? fxtract_exp_index
                : (fprem_phase != FPREM_IDLE) ? st0_index
                :                               arith_dest_index)
               : cmdq_fast_stk_arch;
    stk_a_sel = (v2_exec_done || cold_wb_pend_q || fptan_push_after_result || (fscale_phase != FSCALE_IDLE))
              ? STK_SRC_CONV : cmdq_fast_stk_sel;
    stk_st0_mode = (cmdq_head_fop == 11'h1E1) ? 2'd2 :
                   (cmdq_head_fop == 11'h1E0) ? 2'd1 : 2'd0;
    stk_a_indef = 1'b0;
    stk_a_indef_idx = 3'd0;
    stk_a_reg_we = 1'b0;
    stk_a_reg_idx = 3'd0;
    conv_force_neg = 1'b0;
    indef_b_we = 1'b0;
    indef_b_arch = 3'd0;
    load_commit_req = 1'b0;
    load_commit_conv_req = 1'b0;
    load_commit_sel = STK_SRC_CONV;
    load_commit_tag = 2'b00;
    store_req = 1'b0;
    store_req_int = 1'b0;
    store_req_w = 2'd0;
    store_req_pop = 1'b0;
    store_req_bcd = 1'b0;
    store_req_direct = 1'b0;
    fcmp_req = 1'b0;
    fcmp_b_sel = 2'd0;
    fcmp_pops = 2'd0;
    push_req = 1'b0;
    push_sel = STK_SRC_CONV;
    push_tag = 2'b00;
    push_reg_req = 1'b0;
    tag_full_we = 1'b0;
    tag_full_value = 16'h0;
    tag_a_we = 1'b0;
    tag_a_index = 3'd0;
    tag_a_value = 2'b00;
    tag_b_we = 1'b0;
    tag_b_index = 3'd0;
    tag_b_value = 2'b00;
    tag_pop_count = 2'd0;
    if (reset) begin
        control_word <= 16'h037f;
        status_flags <= 16'h0000;
        top <= 3'd0;
        st0_phys_q <= 3'd0;
        for (int r = 0; r < 8; r++)
            rmap[r] <= 3'(r);
        last_fop <= 11'h000;
        c1_seq_q <= 3'd0;
        cmd_st_index_r <= 3'd0;
        cmd_st0_empty_r <= 1'b1;
        cmd_sti_empty_r <= 1'b1;
        cmd_st1_empty_r <= 1'b1;
        cmd_stm1_empty_r <= 1'b1;
        command_pending <= 1'b0;
        cold_b_pend_q <= 1'b0;
        cold_b_src_q <= 3'd0;
        cold_b_is_stb_q <= 1'b0;
        cold_b_const_q <= 3'd0;
        cold_b_dst_q <= 3'd0;
        cold_b_paddr_q <= 5'd0;
        cold_b_start_q <= 1'b0;
        frstor_commit_q <= 1'b0;
        frstor_sub2_q <= 1'b0;
        frstor_arch_q <= 3'd0;
        fptan_push_src_q <= 2'd0;
        cmdq_head <= 3'd0;
        cmdq_tail <= 3'd0;
        cmdq_cnt <= 4'd0;
        cmdq_byp_q <= 1'b0;
        slot_fast_mid_q  <= 8'd0;
        slot_m32_exact_q <= 8'd0;
        slot_fist16_ok_q <= 8'd0;
        slot_fist32_ok_q <= 8'd0;
        fist_fast_pending <= 1'b0;
        fild_fast_pending <= 1'b0;
        stack_addr_a <= 3'd0;
        stack_addr_b <= 3'd1;
        indef_pend_q <= 1'b0;
        fxam_pend_q <= 1'b0;
        indef_pend_arch_q <= 3'd0;
        direct_st32_active <= 1'b0;
        direct_st32_pend_r <= 1'b0;
        fast_st32_valid <= 1'b0;
        fast_st32_sup <= 1'b0;
        rx_kind <= RX_NONE;
        rx_commit_kind_r <= RX_NONE;
        rx_m64_zero_r <= 1'b0;
        rx_int_zero_r <= 1'b0;
        rx_index <= 5'd0;
        rx_byte_count <= 4'd0;
        tx_kind <= TX_NONE;
        tx_count <= 2'd0;
        tx_last_be <= 4'hf;
        tx_index <= 5'd0;
        state_sub <= 3'd0;
        state_reg <= 3'd0;
        state_rem16 <= 16'h0;
        tx_generation_done <= 1'b0;
        status_read_pending <= 1'b0;
        command_complete_pulse <= 1'b0;
        pereq_release_hold <= 2'b00;
        memory_math_pending <= 1'b0;
        memory_math_mul <= 1'b0;
        memory_math_div <= 1'b0;
        memory_math_compare <= 1'b0;
        memory_math_subtract <= 1'b0;
        memory_math_reverse <= 1'b0;
        memory_math_pop <= 1'b0;
        store_integer <= 1'b0;
        store_width <= 2'd0;
        store_pop <= 1'b0;
        store_source_empty <= 1'b0;
        store_bcd <= 1'b0;
        bcd_convert_pending <= 1'b0;
        bcd_shift_count <= 7'd0;
        bcd_nib_cnt <= 5'd0;
        bcd_sign <= 1'b0;
        bcd_load_pending <= 1'b0;
        bcd_load_negate <= 1'b0;
        v2_exec_pending <= 1'b0;
        pipes_idle_q <= 1'b1;
        pipe_cold_active_r <= 1'b0;
        pipe_cold_denorm_r <= 1'b0;
        cold_wb_pend_q <= 1'b0;
        v2_exec_op <= X87_CONVERT_FLD_M32;
        v2_exec_owner <= EXEC_NONE;
        v2_exec_size <= 2'd0;
        arith_compare <= 1'b0;
        arith_quiet_compare <= 1'b0;
        arith_write_result <= 1'b0;
        arith_pop_count <= 2'd0;
        arith_dest_index <= 3'd0;
        trans_cosine <= 1'b0;
        trans_atan2 <= 1'b0;
        fptan_trans_pending <= 1'b0;
        fptan_div_pending <= 1'b0;
        fptan_push_after_result <= 1'b0;
        fptan_sincos <= 1'b0;
        poly_phase <= POLY_IDLE;
        poly_pc <= 8'd0;
        poly_quadrant <= 2'd0;
        poly_swap <= 1'b0;
        poly_id <= 2'd0;
        poly_xneg <= 1'b0;
        poly_yneg <= 1'b0;
        poly_cosine <= 1'b0;
        poly_final <= 1'b0;
        poly_denormal <= 1'b0;
        poly_load_a_is_m <= 1'b0;
        poly_exact_ok <= 1'b0;
        poly_log2_fild <= 1'b0;
        fprem_phase <= FPREM_IDLE;
        fprem_nearest <= 1'b0;
        fyl2xp1_add_pending <= 1'b0;
        fxtract_exp_pending <= 1'b0;
        fxtract_exp_index <= 3'd0;
        fprem_quotient_bits <= 3'b000;
        fscale_phase <= FSCALE_IDLE;
        fscale_shift_count <= '0;
        fscale_sign <= 1'b0;
        read_resp_valid <= 1'b0;
        clear_stack();
    end else begin
        read_resp_valid <= 1'b0;
        fast_st32_valid <= 1'b0;
        fast_st32_sup   <= 1'b0;
        command_complete_pulse <= 1'b0;
        pereq_release_hold <= {1'b0, pereq_release_hold[1]};
        pipes_idle_q <= pipes_idle && !(div_req_valid || mul_req_valid || add_req_valid || cold_pipe_launch);

        if (pipe_wb_valid) begin
            if (pipe_wb_inexact)
                exc_set[5] = 1'b1;
            if ((mul_done && (mul_done_seq == c1_seq_q)) ||
                (add_done && (add_done_seq == c1_seq_q)))
                status_flags[9] <= pipe_wb_rounded_up;
            command_complete_pulse <= 1'b1;
        end
        if (cold_pipe_launch) begin
            pipe_cold_active_r <= 1'b1;
            pipe_cold_denorm_r <= v2_exec_denormal_operand;
        end else if (cold_wb_pend_q) begin
            pipe_cold_active_r <= 1'b0;
            cold_wb_pend_q     <= 1'b0;
        end
        if (pipe_done_cold) begin
            cold_wb_pend_q    <= 1'b1;
            cold_wb_reg_q     <= pipe_wb_reg;
            cold_wb_ovf_q     <= pipe_wb_ovf;
            cold_wb_unf_q     <= pipe_wb_unf;
            cold_wb_inexact_q <= pipe_wb_inexact;
            cold_wb_rup_q     <= pipe_wb_rounded_up;
        end

        begin
            logic cmdq_enq, cmdq_deq, cmdq_in_b_top;
            logic [2:0]  cmdq_raddr_nxt;
            logic [12:0] cmdq_in_fop;
            cmdq_enq       = direct_m32_valid && direct_m32_ready;
            cmdq_deq       = core_direct_fire;
            cmdq_in_b_top  = (direct_m32_fop[10:4] == 7'b101_1101) ||
                             (direct_m32_fop == 11'h1E0) || (direct_m32_fop == 11'h1E1);
            cmdq_in_fop    = {cmdq_in_b_top, direct_cmd_is_m32, direct_m32_fop};
            cmdq_raddr_nxt = cmdq_deq ? (cmdq_head + 3'd1) : cmdq_head;
            if (cmdq_enq) begin
                cmdq_fop_mem[cmdq_tail] <= cmdq_in_fop;
                cmdq_tail               <= cmdq_tail + 3'd1;
            end
            if (cmdq_deq)
                cmdq_head <= cmdq_head + 3'd1;
            if (cmdq_enq && (cmdq_tail == cmdq_raddr_nxt)) begin
                cmdq_byp_q      <= 1'b1;
                cmdq_byp_data_q <= direct_m32_data;
                cmdq_fop_head_q <= cmdq_in_fop;
            end else begin
                cmdq_byp_q <= 1'b0;
                if (cmdq_deq)
                    cmdq_fop_head_q <= cmdq_fop_mem[cmdq_raddr_nxt];
            end
            if (cmdq_enq && !cmdq_deq)
                cmdq_cnt <= cmdq_cnt + 4'd1;
            else if (!cmdq_enq && cmdq_deq)
                cmdq_cnt <= cmdq_cnt - 4'd1;
        end

        if (v2_exec_start) begin
            v2_exec_pending <= 1'b0;
        end
        if (word_in_valid && word_in_ready)
            // Keep PEREQ visible through the CPU microcode branch that
            // observes completion, even though the arithmetic side may drain
            // this queued word independently.
            pereq_release_hold <= 2'b11;

        // Mutually-exclusive main FSM dispatch (cuts 15-deep priority cascade on xbus_sel/xfer_sel/tag/status/stk!)
        if (fist_fast_pending) begin
            logic        f_disc, f_inc, f_unmasked_pe;
            logic [31:0] f_rmag, f_sval, f_out;
            f_disc = fist_fast_g || fist_fast_s;
            case (control_word[11:10])
                2'b00:   f_inc = fist_fast_g && (fist_fast_s || fist_fast_mag[0]);
                2'b01:   f_inc = fist_fast_sign && f_disc;
                2'b10:   f_inc = !fist_fast_sign && f_disc;
                default: f_inc = 1'b0;
            endcase
            f_rmag = {2'b0, fist_fast_mag} + {31'b0, f_inc};
            f_sval = fist_fast_sign ? (~f_rmag + 32'd1) : f_rmag;
            f_out  = fist_fast_is16 ? {16'h0, f_sval[15:0]} : f_sval;
            f_unmasked_pe = f_disc && !control_word[5];
            status_flags[9] <= f_inc;
            if (f_disc)
                exc_set[5] = 1'b1;
            direct_st32_active <= 1'b0;
            fast_st32_valid    <= 1'b1;
            fast_st32_data     <= f_out;
            fast_st32_sup      <= f_unmasked_pe || !error_n;
            if (store_pop && !f_unmasked_pe && error_n)
                pop_value();
            fist_fast_pending <= 1'b0;
        end else if (cold_b_pend_q) begin
            cold_b_pend_q <= 1'b0;
            xbus_sel   = cold_b_src_q;
            x_const_k  = cold_b_const_q;
            x_wr_opa   = cold_b_dst_q[2];
            x_wr_opb   = cold_b_dst_q[1];
            if (cold_b_dst_q[0]) begin
                poly_we    = 1'b1;
                poly_waddr = cold_b_paddr_q;
            end
            if (cold_b_start_q)
                v2_exec_pending <= 1'b1;
        end else if (frstor_commit_q) begin
            frstor_commit_q <= 1'b0;
            write_stack_sel_a(frstor_arch_q, STK_SRC_RX80);
            if (frstor_sub2_q) begin
                xfer_sel       = 4'd2;
                rx_exp16_v     = state_rem16;
                rx_byte_count <= 4'd2;
            end else begin
                rx_byte_count <= 4'd0;
            end
        end else if (fild_fast_pending) begin
            // Unconditional stk_a_sel severs top -> Add7 -> stack_empty(top-1) from 80-bit stk_w_data!
            stk_a_sel = STK_SRC_FAST;
            if (memory_math_pending) begin
                load_commit_req         = 1'b1;
                xbus_sel                = XBUS_STACK;
                command_complete_pulse <= 1'b1;
                fild_fast_pending      <= 1'b0;
            end else if (!pipe_wb_valid) begin
                if (stack_empty(top - 3'd1)) begin
                    top_delta        = 3'd7;
                    stk_a_we         = 1'b1;
                    stk_a_arch       = top - 3'd1;
                    set_tag_a(top - 3'd1, 2'b00);
                    status_flags[9] <= 1'b0;
                end else begin
                    raise_stack_fault(1'b1);
                    if (control_word[0]) begin
                        top_delta = 3'd7;
                        write_stack_indef_b(top - 3'd1);
                        set_tag_a(top - 3'd1, 2'b10);
                    end
                end
                command_complete_pulse <= 1'b1;
                fild_fast_pending      <= 1'b0;
            end
        end else if (indef_pend_q) begin
            indef_pend_q <= 1'b0;
            write_stack_indef(indef_pend_arch_q);
        end else if (fxam_pend_q) begin
            fxam_pend_q            <= 1'b0;
            command_complete_pulse <= 1'b1;
            status_flags[9]        <= arith_operand_a.sign;
            case (arith_operand_a.class_id)
                X87_NAN:      begin status_flags[14] <= 1'b0; status_flags[10] <= 1'b0; status_flags[8] <= 1'b1; end
                X87_NORMAL:   begin status_flags[14] <= 1'b0; status_flags[10] <= 1'b1; status_flags[8] <= 1'b0; end
                X87_INFINITY: begin status_flags[14] <= 1'b0; status_flags[10] <= 1'b1; status_flags[8] <= 1'b1; end
                X87_ZERO:     begin status_flags[14] <= 1'b1; status_flags[10] <= 1'b0; status_flags[8] <= 1'b0; end
                default:      begin status_flags[14] <= 1'b1; status_flags[10] <= 1'b1; status_flags[8] <= 1'b0; end
            endcase
        end else if (fptan_push_after_result) begin
            push_reg_req = 1'b1;
            conv_sel     = (fptan_push_src_q == 2'd1) ? 2'd3 :
                           (fptan_push_src_q == 2'd2) ? 2'd2 : 2'd1;
            conv_const_k = 2'd1; // XCONST_ONE
            fptan_push_after_result <= 1'b0;
        end else if (fscale_phase != FSCALE_IDLE) begin
            // FSCALE / FXTRACT / F2XM1 / FYL2X shift arith_operand_a/b in place (zero xfer_buf overlap!).
            if (fscale_phase == FSCALE_PREP) begin
                fscale_sign <= arith_operand_b.sign;
                if ((arith_operand_a.class_id == X87_DENORMAL) ||
                    (arith_operand_b.class_id == X87_DENORMAL))
                    status_flags[1] <= 1'b1; // DE
                if ((arith_operand_a.class_id != X87_NORMAL) &&
                    (arith_operand_a.class_id != X87_DENORMAL)) begin
                    fscale_delta <= 17'sd0;
                    fscale_phase <= FSCALE_CALC;
                end else if ((arith_operand_b.class_id == X87_ZERO) ||
                             (arith_operand_b.exp < 15'd16383)) begin
                    fscale_delta <= 17'sd0;
                    fscale_phase <= FSCALE_CALC;
                end else if (arith_operand_b.exp > 15'd16397) begin
                    fscale_delta <= arith_operand_b.sign
                                  ? -17'sd32767
                                  :  17'sd32767;
                    fscale_phase <= FSCALE_CALC;
                end else begin
                    fscale_shift_count <= 6'(15'd16435 - arith_operand_b.exp);
                    fscale_phase <= FSCALE_SHIFT;
                end
            end else if (fscale_phase == FSCALE_SHIFT) begin
                opb_mode            = 2'd3; // in-place right-shift arith_operand_b.sig by 1
                fscale_shift_count <= fscale_shift_count - 6'd1;
                if (fscale_shift_count == 6'd1) begin
                    fscale_delta <= fscale_sign
                                  ? -$signed({2'b00, arith_operand_b.sig[15:1]})
                                  :  $signed({2'b00, arith_operand_b.sig[15:1]});
                    fscale_phase <= FSCALE_CALC;
                end
            end else if (fscale_phase == FSCALE_CALC) begin
                if ((arith_operand_a.class_id != X87_NORMAL) &&
                    (arith_operand_a.class_id != X87_DENORMAL)) begin
                    fscale_result_kind_q <= 2'd0;
                end else if (fscale_scaled_exp >= 18'sh07fff) begin
                    fscale_result_kind_q <= 2'd1;
                end else if (fscale_scaled_exp <= 18'sd0) begin
                    if (fscale_delta == 17'sd0 &&
                        arith_operand_a.class_id == X87_DENORMAL &&
                        !arith_operand_a.sig[52])
                        fscale_result_kind_q <= 2'd0;
                    else
                        fscale_result_kind_q <= 2'd2;
                end else begin
                    fscale_result_kind_q <= 2'd0;
                    fscale_patch_exp      = 1'b1;
                end
                fscale_phase <= FSCALE_APPLY;
            end else if (fscale_phase == FSCALE_APPLY) begin
                stk_a_reg_we  = 1'b1;
                stk_a_reg_idx = st0_index;
                stk_a_arch    = st0_index;
                if (fscale_result_kind_q == 2'd1) begin
                    conv_sel        = 2'd3;
                    conv_const_k    = 2'd3; // XCONST_INF
                    conv_const_sign = arith_operand_a.sign;
                end else if (fscale_result_kind_q == 2'd2) begin
                    conv_sel        = 2'd3;
                    conv_const_k    = 2'd0; // XCONST_ZERO
                    conv_const_sign = arith_operand_a.sign;
                end else begin
                    conv_sel        = 2'd2; // XBUS_OPA
                end
                fscale_phase <= FSCALE_IDLE;
            end else if (fscale_phase == FSCALE_FXTRACT_DISPATCH) begin
                logic [2:0] new_top;
                logic       fx_write, fx_convert;
                new_top    = top - 3'd1;
                fx_write   = 1'b1;
                fx_convert = 1'b0;
                fscale_phase <= FSCALE_IDLE;
                case (arith_operand_a.class_id)
                    X87_ZERO: begin
                        exc_set[2] = 1'b1;              // ZE
                        if (!control_word[2])
                            fx_write = 1'b0;
                        conv_sel        = 2'd3;
                        conv_const_k    = 2'd3;         // XCONST_INF
                        conv_const_sign = 1'b1;         // -Inf
                    end
                    X87_INFINITY: begin
                        conv_sel        = 2'd3;
                        conv_const_k    = 2'd3;         // XCONST_INF
                        conv_const_sign = 1'b0;         // +Inf
                    end
                    X87_NAN: begin
                        conv_sel = 2'd2;                // qNaN (XBUS_OPA)
                    end
                    X87_DENORMAL: begin
                        status_flags[1]    <= 1'b1; // DE
                        fxtract_exp_index  <= top;
                        top_delta           = 3'd7; // top - 1
                        fscale_shift_count <= 6'd0;
                        fscale_phase       <= FSCALE_FXTRACT_NORM;
                        fx_write            = 1'b0;
                    end
                    default: begin
                        fx_convert      = 1'b1;
                        conv_sel        = 2'd2;         // XBUS_OPA
                        fscale_exp_3fff = 1'b1;
                    end
                endcase
                if (fx_write) begin
                    stk_a_reg_we = 1'b1;
                    if (fx_convert) begin
                        fxtract_exp_pending <= 1'b1;
                        fxtract_exp_index   <= top;
                        v2_exec_op          <= X87_CONVERT_FILD;
                        v2_exec_owner       <= EXEC_LOAD;
                        v2_exec_size        <= 2'd0;              // 16-bit integer
                        xfer_sel             = 4'd2;
                        rx_exp16_v           = 16'($signed({1'b0, arith_operand_a.exp}) - 16'sd16383);
                        v2_exec_pending     <= 1'b1;
                        stk_a_reg_idx        = new_top;
                        stk_a_arch           = new_top;
                    end else begin
                        stk_a_reg_idx        = top;
                        stk_a_arch           = top;
                        fscale_phase        <= FSCALE_FXTRACT_PUSH;
                    end
                    top_delta = 3'd7; // top - 1
                end else if (arith_operand_a.class_id == X87_ZERO) begin
                    command_complete_pulse <= 1'b1;
                end
            end else if (fscale_phase == FSCALE_FXTRACT_PUSH) begin
                stk_a_reg_we  = 1'b1;
                stk_a_reg_idx = top;
                stk_a_arch    = top;
                conv_sel      = 2'd2; // XBUS_OPA
                if (!fxtract_exp_pending)
                    command_complete_pulse <= 1'b1;
                fscale_phase <= FSCALE_IDLE;
            end else if (fscale_phase == FSCALE_FXTRACT_NORM) begin
                if (!arith_operand_a.sig[52]) begin
                    fscale_sh_opa_l     = 1'b1; // in-place left-shift arith_operand_a.sig by 1
                    fscale_shift_count <= fscale_shift_count + 6'd1;
                end else begin
                    fscale_patch_norm     = 1'b1; // arith_operand_a.exp=3fff, NORMAL (sig already normalized!)
                    fxtract_exp_pending  <= 1'b1;
                    v2_exec_op           <= X87_CONVERT_FILD;
                    v2_exec_owner        <= EXEC_LOAD;
                    v2_exec_size         <= 2'd0;
                    xfer_sel              = 4'd2;
                    rx_exp16_v            = 16'(-16'sd16382 - $signed({10'b0, fscale_shift_count}));
                    v2_exec_pending      <= 1'b1;
                    fscale_phase         <= FSCALE_FXTRACT_PUSH;
                end
            end else if (fscale_phase == FSCALE_F2XM1_PREP) begin
                fscale_phase <= FSCALE_IDLE;
                if (arith_operand_a.class_id == X87_ZERO) begin
                    status_flags[10]       <= 1'b0;
                    command_complete_pulse <= 1'b1;
                end else if ((arith_operand_a.exp > 15'h3fff) ||
                             ((arith_operand_a.exp == 15'h3fff) && (arith_operand_a.sig != {1'b1, 52'h0}))) begin
                    status_flags[10]       <= 1'b1; // C2: range incomplete
                    command_complete_pulse <= 1'b1;
                end else if ((arith_operand_a.exp == 15'h3fff) && (arith_operand_a.sig == {1'b1, 52'h0})) begin
                    stk_a_reg_we     = 1'b1;
                    stk_a_reg_idx    = st0_index;
                    stk_a_arch       = st0_index;
                    conv_sel         = 2'd3;
                    conv_const_k     = arith_operand_a.sign ? 2'd2 : 2'd1; // -0.5 or +1.0
                    conv_const_sign  = arith_operand_a.sign;
                    status_flags[10] <= 1'b0;
                    command_complete_pulse <= 1'b1;
                end else begin
                    status_flags[10]   <= 1'b0;
                    arith_compare      <= 1'b0;
                    arith_write_result <= 1'b1;
                    arith_pop_count    <= 2'd0;
                    arith_dest_index   <= st0_index;
                    poly_load_a_is_m   <= 1'b0;
                    poly_exact_ok      <= 1'b0;
                    poly_pc            <= X87_POLY_ENTRY_EXP2M1;
                    poly_phase         <= POLY_LOAD_A;
                    poly_quadrant      <= 2'd0;
                    poly_swap          <= 1'b0;
                    poly_id            <= 2'd0;
                    poly_final         <= 1'b0;
                    poly_denormal      <= 1'b0;
                end
            end else if (fscale_phase == FSCALE_LOG2_PREP) begin
                fscale_phase <= FSCALE_IDLE;
                if (arith_operand_a.sign || (arith_operand_a.class_id == X87_ZERO)) begin
                    raise_invalid();
                    if (control_word[0]) begin
                        write_stack_indef(top + 3'd1);
                        pop_value();
                    end
                    command_complete_pulse <= 1'b1;
                end else begin
                    poly_exact_ok    <= (arith_operand_a.sig == {1'b1, 52'h0});
                    poly_log2_fild   <= 1'b1;
                    v2_exec_op       <= X87_CONVERT_FILD;
                    v2_exec_owner    <= EXEC_LOAD;
                    v2_exec_size     <= 2'd0; // signed 16-bit exponent e
                    xfer_sel          = 4'd2;
                    rx_exp16_v        = 16'($signed({1'b0, arith_operand_a.exp}) - 16'sd16383);
                    v2_exec_pending  <= 1'b1;
                end
            end else if (fscale_phase == FSCALE_LOG2P1_PREP) begin
                fscale_phase <= FSCALE_IDLE;
                if ((arith_operand_a.class_id == X87_ZERO) || (arith_operand_a.exp < 15'd16381)) begin
                    arith_compare      <= 1'b0;
                    arith_write_result <= 1'b1;
                    arith_pop_count    <= 2'd1;
                    arith_dest_index   <= top + 3'd1;
                    poly_load_a_is_m   <= 1'b0;
                    poly_exact_ok      <= (arith_operand_a.class_id == X87_ZERO);
                    poly_pc            <= X87_POLY_ENTRY_LOG2P1;
                    poly_phase         <= POLY_LOAD_A;
                    poly_quadrant      <= 2'd0;
                    poly_swap          <= 1'b0;
                    poly_id            <= 2'd0;
                    poly_final         <= 1'b0;
                    poly_denormal      <= 1'b0;
                end else begin
                    arith_compare       <= 1'b0;
                    arith_write_result  <= 1'b0;
                    arith_pop_count     <= 2'd0;
                    cold_b_pend_q       <= 1'b1;
                    cold_b_src_q        <= XBUS_CONST;
                    cold_b_is_stb_q     <= 1'b0;
                    cold_b_const_q      <= XCONST_ONE;
                    cold_b_dst_q        <= 3'b010; // op_b = 1.0 (op_a already holds ST0!)
                    cold_b_start_q      <= 1'b1;
                    v2_exec_op          <= X87_ARITH_ADD;
                    v2_exec_owner       <= EXEC_MATH;
                    v2_exec_size        <= 2'd0;
                    fyl2xp1_add_pending <= 1'b1;
                end
            end
        end else if (v2_exec_done || pipe_cold_active_r || poly_active) begin
        if (v2_exec_done) begin
            case (v2_exec_commit)
                X87_COMMIT_PUSH: begin
                    if (fxtract_exp_pending) begin
                        // FXTRACT's exponent, converted by FILD, replaces
                        // the operand under the pushed significand.
                        fxtract_exp_pending <= 1'b0;
                        stk_a_reg_we         = 1'b1;
                        stk_a_reg_idx        = fxtract_exp_index;
                        xbus_sel             = XBUS_EXEC;
                        command_complete_pulse <= 1'b1;
                    end else if (poly_log2_fild) begin
                        // FYL2X exponent float(e) writes to poly_scratch[2] (N); launch LOG2 poly!
                        poly_log2_fild      <= 1'b0;
                        poly_we              = 1'b1;
                        poly_waddr           = 5'd2;
                        xbus_sel             = XBUS_EXEC;
                        poly_load_a_is_m    <= 1'b1;
                        poly_pc             <= X87_POLY_ENTRY_LOG2;
                        poly_phase          <= POLY_LOAD_A;
                        poly_quadrant       <= 2'd0;
                        poly_swap           <= 1'b0;
                        poly_id             <= 2'd0;
                        poly_final          <= 1'b0;
                        poly_denormal       <= 1'b0;
                        arith_compare       <= 1'b0;
                        arith_write_result  <= 1'b1;
                        arith_pop_count     <= 2'd1;
                        arith_dest_index    <= top + 3'd1;
                    end else begin
                        if (bcd_load_negate) begin
                            conv_force_neg = 1'b1; // FBLD of -0 loads -0
                            bcd_load_negate <= 1'b0;
                        end
                        load_commit_conv_req = 1'b1;
                        xbus_sel             = XBUS_EXEC;
                    end
                    if (v2_exec_invalid)
                        raise_invalid();
                end
                X87_COMMIT_TRANSFER: begin
                    logic store_unmasked_exc;
                    store_unmasked_exc = !error_n ||
                                         (v2_exec_invalid && !control_word[0]) ||
                                         (v2_exec_overflow && !control_word[3]) ||
                                         (v2_exec_underflow && !control_word[4]) ||
                                         (v2_exec_inexact && !control_word[5]);
                    // FIST/FST/FBSTP report conversion rounding in C1, just
                    // like arithmetic. Invalid/empty stores keep C1 clear.
                    status_flags[9] <= !store_source_empty &&
                                       !v2_exec_invalid && v2_exec_rounded_up;
                    if (store_bcd) begin
                        // executor returns unsigned magnitude directly when unsigned_fist=store_bcd!
                        // 999,999,999,999,999,999 == 64'h0DE0_B6B3_A763_FFFF -> compare top 48 bits!
                        if (v2_exec_invalid ||
                            (v2_exec_transfer_out[63:16] > 48'h0DE0_B6B3_A763)) begin
                            xfer_sel = 4'd5;
                            tx_force_indef = 1'b1;
                            tx_count <= 2'd3;
                            tx_last_be <= 4'h3;
                            tx_index <= 5'd0;
                            tx_kind <= TX_VALUE;
                            tx_generation_done <= 1'b0;
                            store_bcd <= 1'b0;
                            if (!v2_exec_invalid)
                                raise_invalid();
                            if (store_pop && control_word[0])
                                pop_value();
                        end else begin
                            opb_mode = 2'd1; // load 64b unsigned binary into arith_operand_b
                            xfer_sel = 4'd6; // clear xfer_buf[71:0]
                            bcd_shift_count <= 7'd64;
                            bcd_nib_cnt <= 5'd18;
                            bcd_sign <= arith_operand_a.sign && (v2_exec_transfer_out != 64'd0);
                            bcd_convert_pending <= 1'b1;
                        end
                    end else if (direct_st32_active) begin
                        direct_st32_active <= 1'b0;
                        fast_st32_valid    <= 1'b1;
                        fast_st32_data     <= (store_integer && (store_width == 2'd0))
                                            ? {16'h0, v2_exec_transfer_out[15:0]}
                                            : v2_exec_transfer_out[31:0];
                        fast_st32_sup      <= store_unmasked_exc;
                    end else begin
                        xfer_sel = 4'd3;
                        tx_count <= ((store_integer && (store_width == 2'd2)) ||
                                     (!store_integer && (store_width == 2'd1)))
                                  ? 2'd2 : 2'd1;
                        tx_last_be <= (store_integer && (store_width == 2'd0))
                                    ? 4'h3 : 4'hf;
                        tx_index <= 5'd0;
                        tx_kind <= TX_VALUE;
                        tx_generation_done <= 1'b0;
                    end
                    if (v2_exec_invalid)   exc_set[0] = 1'b1;
                    if (v2_exec_overflow)  exc_set[3] = 1'b1;
                    if (v2_exec_underflow) exc_set[4] = 1'b1;
                    if (v2_exec_inexact)   exc_set[5] = 1'b1;
                    if (!store_bcd && store_pop &&
                        (direct_st32_active
                         ? !store_unmasked_exc
                         : (store_integer
                            ? (!(v2_exec_invalid || store_source_empty) ||
                               control_word[0])
                            : (!store_source_empty || control_word[0]))))
                        pop_value();
                end
                default: ;
            endcase
        end

        // FPTAN/FSINCOS commits tan/sin to old ST0 on cycle T, then pushes 1.0, cos(x), or NaN/INDEF on cycle T+1.
        if (trans_done && fptan_trans_pending) begin
            fptan_trans_pending <= 1'b0;
            status_flags[10] <= v2_exec_range_incomplete; // C2

            if (v2_exec_invalid)        exc_set[0] = 1'b1;
            if (trans_denormal_operand) exc_set[1] = 1'b1;

            if (v2_exec_range_incomplete) begin
                command_complete_pulse <= 1'b1;
            end else if (v2_exec_invalid) begin
                if (control_word[0]) begin
                    stk_a_reg_we  = 1'b1;
                    stk_a_reg_idx = arith_dest_index;
                    xbus_sel      = XBUS_EXEC;
                    if (fptan_sincos) begin
                        x_wr_opa          = 1'b1;
                        fptan_push_src_q <= 2'd2;
                    end else begin
                        fptan_push_src_q <= 2'd1;
                    end
                    fptan_push_after_result <= 1'b1;
                    command_complete_pulse <= 1'b0;
                end
            end else if (trans_denormal_operand && !control_word[1]) begin
                command_complete_pulse <= 1'b1;
            end else if (fptan_sincos) begin
                // FSINCOS: sin(x) replaces ST0, then cos(x) (in poly_scratch[17]) or 1.0 is pushed.
                if (trans_inexact)
                    status_flags[5] <= 1'b1;
                stk_a_reg_we  = 1'b1;
                stk_a_reg_idx = arith_dest_index;
                xbus_sel      = XBUS_EXEC;
                fptan_push_src_q <= poly_final_done ? 2'd0 : 2'd1;
                fptan_push_after_result <= 1'b1;
                command_complete_pulse <= 1'b0;
            end else begin
                xbus_sel         = XBUS_EXEC;
                x_wr_opa         = 1'b1;
                cold_b_pend_q   <= 1'b1;
                cold_b_src_q    <= poly_final_done ? XBUS_POLY : XBUS_CONST;
                cold_b_is_stb_q <= 1'b0;
                cold_b_const_q  <= XCONST_ONE;
                cold_b_dst_q    <= 3'b010; // op_b
                cold_b_start_q  <= 1'b1;
                v2_exec_op      <= X87_ARITH_DIV;
                v2_exec_owner   <= EXEC_MATH;
                v2_exec_size    <= 2'd0;
                fptan_div_pending <= 1'b1;
                command_complete_pulse <= 1'b0;
            end
        end

        if (cold_math_done && fptan_div_pending) begin
            fptan_div_pending <= 1'b0;
            if (!math_unmasked_exception) begin
                fptan_push_src_q        <= 2'd1;
                fptan_push_after_result <= 1'b1;
            end
        end

        // FPREM reuses the shared pipes + poly_scratch[16]=ST0, poly_scratch[17]=ST1.
        if (cold_math_done && (fprem_phase != FPREM_IDLE)) begin
            case (fprem_phase)
                FPREM_DIVIDE: begin
                    xbus_sel = XBUS_EXEC;
                    x_wr_opa = 1'b1;
                    v2_exec_op <= X87_CONVERT_FRNDINT;
                    v2_exec_owner <= EXEC_MATH;
                    v2_exec_size <= 2'd0;
                    v2_exec_pending <= 1'b1;
                    fprem_phase <= FPREM_ROUND;
                end
                FPREM_ROUND: begin
                    fprem_quotient_bits <= poly_round_low3;
                    xbus_sel         = XBUS_EXEC;
                    x_wr_opa         = 1'b1;
                    cold_b_pend_q   <= 1'b1;
                    cold_b_src_q    <= XBUS_POLY; // poly_scratch[17] = ST1
                    cold_b_is_stb_q <= 1'b0;
                    cold_b_dst_q    <= 3'b010; // op_b = ST1
                    cold_b_start_q  <= 1'b1;
                    v2_exec_op      <= X87_ARITH_MUL;
                    v2_exec_owner   <= EXEC_MATH;
                    v2_exec_size    <= 2'd0;
                    fprem_phase     <= FPREM_MULTIPLY;
                end
                FPREM_MULTIPLY: begin
                    xbus_sel         = XBUS_EXEC;
                    x_wr_opb         = 1'b1;
                    cold_b_pend_q   <= 1'b1;
                    cold_b_src_q    <= XBUS_POLY; // poly_scratch[16] = ST0
                    cold_b_is_stb_q <= 1'b0;
                    cold_b_dst_q    <= 3'b100; // op_a = ST0
                    cold_b_start_q  <= 1'b1;
                    v2_exec_op      <= X87_ARITH_SUB;
                    v2_exec_owner   <= EXEC_MATH;
                    v2_exec_size    <= 2'd0;
                    fprem_phase     <= FPREM_SUBTRACT;
                end
                FPREM_SUBTRACT: begin
                    fprem_phase <= FPREM_IDLE;
                    status_flags[14] <= fprem_quotient_bits[1]; // C3 = Q1
                    status_flags[10] <= 1'b0;                   // Complete
                    status_flags[9] <= fprem_quotient_bits[0]; // C1 = Q0
                    status_flags[8] <= fprem_quotient_bits[2]; // C0 = Q2
                    stk_a_reg_we  = 1'b1;
                    stk_a_reg_idx = st0_index;
                    xbus_sel      = XBUS_EXEC;
                    command_complete_pulse <= 1'b1;
                end
                default: ;
            endcase
        end

        // FYL2XP1: when |x| >= 0.25, the sum ST0 + 1.0 enters the FYL2X LOG2 poly path.
        if (cold_math_done && fyl2xp1_add_pending) begin
            fyl2xp1_add_pending <= 1'b0;
            xbus_sel = XBUS_EXEC;
            x_wr_opa = 1'b1;
            fscale_phase <= FSCALE_LOG2_PREP;
        end

        // Transcendental program: each word reads A and B, runs one shared pipe / executor
        // operation (round to nearest, 53 bits) and writes the scratch via x_bus.
        if (trans_compute) begin
            poly_phase <= POLY_LOAD_A;
            poly_load_a_is_m <= 1'b0;
            poly_exact_ok <= 1'b0;
            poly_pc <= trans_atan2 ? X87_POLY_ENTRY_ATAN : X87_POLY_ENTRY_SINCOS;
            poly_quadrant <= 2'd0;
            poly_swap <= 1'b0;
            poly_id <= 2'd0;
            poly_yneg <= arith_operand_a.sign;       // FPATAN: A = Y (ST1)
            poly_xneg <= arith_operand_b.sign;       //         B = X (ST0)
            poly_cosine <= trans_cosine;
            poly_final <= 1'b0;
            poly_denormal <= v2_exec_denormal_operand;
            command_complete_pulse <= 1'b0;
        end
        case (poly_phase)
            POLY_LOAD_A: begin
                poly_we           = 1'b1;
                poly_waddr        = 5'd0;
                xbus_sel          = XBUS_OPA;
                fscale_exp_3fff   = poly_load_a_is_m;
                fscale_force_norm = poly_load_a_is_m;
                fscale_zero_sign  = poly_load_a_is_m;
                poly_phase       <= POLY_DECODE;
            end
            POLY_DECODE: begin
                poly_phase <= POLY_FETCH_A;
            end
            POLY_FETCH_A: begin
                if (x87_poly_pred(poly_word.pred, poly_quadrant, poly_cosine,
                                  poly_swap, poly_xneg, poly_yneg)) begin
                    poly_phase <= POLY_FETCH_B;
                end else begin
                    poly_pc <= poly_pc + 8'd1;
                    poly_phase <= POLY_DECODE;
                end
            end
            POLY_FETCH_B: begin
                xbus_sel   = XBUS_POLY;
                x_poly_abs = poly_word.a_abs;
                x_poly_neg = !poly_word.a_abs && poly_word.a_neg;
                if (poly_word.op == X87_POLY_OP_AUX) begin
                    poly_we     = 1'b1;
                    poly_waddr  = 5'd17;
                    poly_pc    <= poly_pc + 8'd1;
                    poly_phase <= POLY_DECODE;
                end else begin
                    x_wr_opa    = 1'b1;
                    poly_phase <= POLY_ISSUE;
                end
            end
            POLY_ISSUE: begin
                xbus_sel   = XBUS_POLY;
                x_poly_abs = poly_word.b_abs;
                x_wr_opb   = 1'b1;
                case (poly_word.op)
                    X87_POLY_OP_ADD: v2_exec_op <= X87_ARITH_ADD;
                    X87_POLY_OP_SUB: v2_exec_op <= X87_ARITH_SUB;
                    X87_POLY_OP_DIV: v2_exec_op <= X87_ARITH_DIV;
                    X87_POLY_OP_RND: v2_exec_op <= X87_CONVERT_FRNDINT;
                    X87_POLY_OP_CMP: v2_exec_op <= X87_ARITH_COMPARE;
                    default:         v2_exec_op <= X87_ARITH_MUL;
                endcase
                v2_exec_owner <= EXEC_MATH;
                v2_exec_size <= 2'd0;
                v2_exec_pending <= 1'b1;
                poly_final <= poly_word.final_op;
                poly_phase <= POLY_WAIT;
            end
            POLY_WAIT: begin
                if (cold_math_done) begin
                    if (poly_final) begin
                        poly_final <= 1'b0;
                        poly_phase <= POLY_IDLE;
                    end else begin
                        if (poly_word.op == X87_POLY_OP_CMP) begin
                            if (poly_word.setp == X87_POLY_SETP_SWAP)
                                poly_swap <= v2_compare_less;
                            else if (!v2_compare_less)
                                poly_id <= poly_id + 2'd1;
                        end else begin
                            poly_we    = 1'b1;
                            poly_waddr = {1'b0, poly_word.dest};
                            xbus_sel   = XBUS_EXEC;
                        end
                        if (poly_word.op == X87_POLY_OP_RND)
                            poly_quadrant <= v2_exec_result.sign
                                ? 2'd0 - poly_round_low3[1:0]
                                : poly_round_low3[1:0];
                        poly_pc <= poly_pc + 8'd1;
                        poly_phase <= POLY_DECODE;
                    end
                end
            end
            default: ;
        endcase

        if (math_done) begin
            command_complete_pulse <= 1'b1;
            status_flags[9] <= cold_math_done &&
                               (v2_exec_op != X87_ARITH_DIV) &&
                               (v2_exec_op != X87_ARITH_SQRT) &&
                               (cold_wb_pend_q ? cold_wb_rup_q : v2_exec_rounded_up);

            if (v2_exec_math_done && !cold_wb_pend_q && arith_compare) begin
                status_flags[14] <= v2_compare_equal ||
                                    v2_compare_unordered; // C3
                status_flags[10] <= v2_compare_unordered; // C2
                status_flags[8] <= v2_compare_less ||
                                   v2_compare_unordered;  // C0
            end

            if (trans_done)
                status_flags[10] <= !cold_wb_pend_q && v2_exec_range_incomplete; // C2

            if (math_invalid)          exc_set[0] = 1'b1;
            if (math_denormal_operand) exc_set[1] = 1'b1;
            if (math_divide_by_zero)   exc_set[2] = 1'b1;
            if (math_overflow)         exc_set[3] = 1'b1;
            if (math_underflow)        exc_set[4] = 1'b1;
            if (math_inexact)          exc_set[5] = 1'b1;

            // A masked invalid operation retires its indefinite/quiet-NaN
            // result and compare pop. An unmasked invalid leaves the stack.
            // Note: xbus_sel already defaults to XBUS_EXEC (severs executor|underflow from 80b stack_mem_a/b!).
            if (!math_unmasked_exception && !math_range_incomplete) begin
                if (arith_write_result &&
                    (cold_wb_pend_q || (v2_exec_commit == X87_COMMIT_REPLACE_ST0))) begin
                    stk_a_reg_we  = 1'b1;
                    stk_a_reg_idx = arith_dest_index;
                end
                if (arith_pop_count != 0) begin
                    pop_tags(arith_pop_count);
                    top_delta = {1'b0, arith_pop_count};
                end
            end
        end
        end else if (command_pending && pipes_idle_q) begin
            command_pending <= 1'b0;
            direct_st32_pend_r <= 1'b0;
            command_complete_pulse <= 1'b1;
            status_read_pending <= command_decode.status_pending;
            rx_kind <= RX_NONE;
            rx_index <= 5'd0;
            rx_byte_count <= 4'd0;
            tx_kind <= TX_NONE;
            tx_index <= 5'd0;
            tx_generation_done <= 1'b0;

            case (command_decode.action)
                X87_CMD_FNINIT: begin
                    control_word <= 16'h037f;
                    status_flags <= 16'h0000;
                    top_load_we   = 1'b1;
                    top_load_val  = 3'd0;
                    rmap_rst_req  = 1'b1;
                    clear_stack();
                end
                X87_CMD_FNCLEX: begin
                    status_flags[7:0] <= 8'h00;
                    status_flags[15] <= 1'b0;
                end
                X87_CMD_FCHS: begin
                    if (cmd_st0_empty_r) begin
                        raise_stack_fault(1'b0);
                        if (control_word[0])
                            write_stack_indef(st0_index);
                    end else begin
                        stk_st0_mode = 2'd1;
                        write_stack_sel_tagged(st0_index, STK_SRC_REG, tag_word[st0_index*2 +: 2]);
                    end
                end
                X87_CMD_FABS: begin
                    if (cmd_st0_empty_r) begin
                        raise_stack_fault(1'b0);
                        if (control_word[0])
                            write_stack_indef(st0_index);
                    end else begin
                        stk_st0_mode = 2'd2;
                        write_stack_sel_tagged(st0_index, STK_SRC_REG, tag_word[st0_index*2 +: 2]);
                    end
                end
                X87_CMD_FXAM: begin
                    if (cmd_st0_empty_r) begin
                        status_flags[9]  <= 1'b0;
                        status_flags[14] <= 1'b1;
                        status_flags[10] <= 1'b0;
                        status_flags[8]  <= 1'b1;
                    end else begin
                        // 2-cycle cold FXAM via arith_operand_a (severs stack_mem_b -> x87_from_m80 -> status_flags!)
                        command_complete_pulse <= 1'b0;
                        xbus_sel                = XBUS_STACK;
                        x_wr_opa                = 1'b1;
                        fxam_pend_q            <= 1'b1;
                    end
                end
                X87_CMD_PUSH_CONST: begin
                    push_sel_tagged(
                        STK_SRC_CONST,
                        (command_decode.argument > 4'd5) ? 2'b01 : 2'b00);
                end
                X87_CMD_FSQRT: begin
                    if (cmd_st0_empty_r) begin
                        raise_stack_fault(1'b0);
                        if (control_word[0])
                            write_stack_indef(st0_index);
                    end else begin
                        command_complete_pulse <= 1'b0;
                        arith_compare <= 1'b0;
                        arith_write_result <= 1'b1;
                        arith_pop_count <= 2'd0;
                        arith_dest_index <= st0_index;
                        xbus_sel = XBUS_STACK;
                        x_wr_opa = 1'b1;
                        v2_exec_op <= X87_ARITH_SQRT;
                        v2_exec_owner <= EXEC_MATH;
                        v2_exec_size <= 2'd0;
                        v2_exec_pending <= 1'b1;
                    end
                end
                X87_CMD_FPTAN: begin                   // FPTAN / FSINCOS
                    fptan_sincos <= command_decode.argument[0];
                    if (cmd_st0_empty_r) begin
                        raise_stack_fault(1'b0);
                        if (control_word[0]) begin
                            write_stack_indef(st0_index);
                            if (command_decode.argument[0]) begin
                                x_wr_opa          = 1'b1; // INDEF via stk_a_indef override on x_bus
                                fptan_push_src_q <= 2'd2;
                            end else begin
                                fptan_push_src_q <= 2'd1;
                            end
                            fptan_push_after_result <= 1'b1;
                            command_complete_pulse <= 1'b0;
                        end
                    end else if (!cmd_stm1_empty_r) begin
                        logic [2:0] new_top;

                        new_top = top - 3'd1;
                        raise_stack_fault(1'b1);
                        if (control_word[0]) begin
                            write_stack_indef(top);
                            write_stack_indef_b(new_top);
                            set_tag_b(new_top, 2'b10);
                            top_delta = 3'd7;
                        end
                    end else begin
                        command_complete_pulse <= 1'b0;
                        arith_compare <= 1'b0;
                        arith_write_result <= 1'b1;
                        arith_pop_count <= 2'd0;
                        arith_dest_index <= st0_index;
                        xbus_sel = XBUS_STACK;
                        x_wr_opa = 1'b1;
                        trans_cosine <= 1'b0;
                        trans_atan2 <= 1'b0;
                        v2_exec_op <= X87_ARITH_TRANS;
                        v2_exec_owner <= EXEC_MATH;
                        v2_exec_size <= 2'd0;
                        v2_exec_pending <= 1'b1;
                        fptan_trans_pending <= 1'b1;
                    end
                end
                X87_CMD_FPATAN: begin
                    if (cmd_st0_empty_r || cmd_st1_empty_r) begin
                        raise_stack_fault(1'b0);
                        if (control_word[0]) begin
                            write_stack_indef(top + 3'd1);
                            pop_value();
                        end
                    end else begin
                        command_complete_pulse <= 1'b0;
                        arith_compare <= 1'b0;
                        arith_write_result <= 1'b1;
                        arith_pop_count <= 2'd1;
                        arith_dest_index <= top + 3'd1;
                        xbus_sel         = XBUS_STACK;
                        x_wr_opb         = 1'b1; // X = ST(0) -> op_b AND poly_scratch[1]
                        poly_we          = 1'b1;
                        poly_waddr       = 5'd1;
                        cold_b_pend_q   <= 1'b1;
                        cold_b_src_q    <= XBUS_STACK;
                        cold_b_is_stb_q <= 1'b1;
                        cold_b_dst_q    <= 3'b100; // op_a = Y = ST(1)
                        cold_b_start_q  <= 1'b1;
                        trans_cosine <= 1'b0;
                        trans_atan2 <= 1'b1;
                        v2_exec_op <= X87_ARITH_TRANS;
                        v2_exec_owner <= EXEC_MATH;
                        v2_exec_size <= 2'd0;
                    end
                end
                X87_CMD_FYL2X: begin                   // FYL2X / FYL2XP1
                    if (cmd_st0_empty_r || cmd_st1_empty_r) begin
                        raise_stack_fault(1'b0);
                        if (control_word[0]) begin
                            write_stack_indef(top + 3'd1);
                            pop_value();
                        end
                    end else begin
                        command_complete_pulse <= 1'b0;
                        xbus_sel         = XBUS_STACK;
                        x_wr_opa         = 1'b1;
                        cold_b_pend_q   <= 1'b1;
                        cold_b_src_q    <= XBUS_STACK;
                        cold_b_is_stb_q <= 1'b1;
                        cold_b_dst_q    <= 3'b001; // poly_scratch[1] = ST(1)
                        cold_b_paddr_q  <= 5'd1;
                        cold_b_start_q  <= 1'b0;
                        fscale_phase <= command_decode.argument[0]
                                      ? FSCALE_LOG2P1_PREP : FSCALE_LOG2_PREP;
                    end
                end
                X87_CMD_F2XM1: begin
                    if (cmd_st0_empty_r) begin
                        raise_stack_fault(1'b0);
                        if (control_word[0])
                            write_stack_indef(st0_index);
                    end else begin
                        command_complete_pulse <= 1'b0;
                        xbus_sel = XBUS_STACK;
                        x_wr_opa = 1'b1;
                        fscale_phase <= FSCALE_F2XM1_PREP;
                    end
                end
                X87_CMD_FSCALE: begin
                    if (cmd_st0_empty_r || cmd_st1_empty_r) begin
                        raise_stack_fault(1'b0);
                        if (control_word[0])
                            write_stack_indef(st0_index);
                    end else begin
                        xbus_sel         = XBUS_STACK;
                        x_wr_opa         = 1'b1;
                        cold_b_pend_q   <= 1'b1;
                        cold_b_src_q    <= XBUS_STACK;
                        cold_b_is_stb_q <= 1'b1;
                        cold_b_dst_q    <= 3'b010; // op_b = ST(1)
                        cold_b_start_q  <= 1'b0;
                        fscale_phase <= FSCALE_PREP;
                        command_complete_pulse <= 1'b0;
                    end
                end
                X87_CMD_FPREM: begin
                    if (cmd_st0_empty_r || cmd_st1_empty_r) begin
                        raise_stack_fault(1'b0);
                        if (control_word[0])
                            write_stack_indef(st0_index);
                    end else begin
                        command_complete_pulse <= 1'b0;
                        arith_compare <= 1'b0;
                        arith_write_result <= 1'b0;
                        arith_pop_count <= 2'd0;
                        xbus_sel         = XBUS_STACK;
                        x_wr_opa         = 1'b1;
                        poly_we          = 1'b1;
                        poly_waddr       = 5'd16; // poly_scratch[16] = ST(0)
                        cold_b_pend_q   <= 1'b1;
                        cold_b_src_q    <= XBUS_STACK;
                        cold_b_is_stb_q <= 1'b1;
                        cold_b_dst_q    <= 3'b011; // op_b + poly_scratch[17] = ST(1)
                        cold_b_paddr_q  <= 5'd17;
                        cold_b_start_q  <= 1'b1;
                        fprem_nearest <= command_decode.argument[0]; // FPREM1
                        v2_exec_op <= X87_ARITH_DIV;
                        v2_exec_owner <= EXEC_MATH;
                        v2_exec_size <= 2'd0;
                        fprem_phase <= FPREM_DIVIDE;
                    end
                end
                X87_CMD_TRIG: begin                    // FSIN / FCOS
                    if (cmd_st0_empty_r) begin
                        raise_stack_fault(1'b0);
                        if (control_word[0])
                            write_stack_indef(st0_index);
                    end else begin
                        command_complete_pulse <= 1'b0;
                        arith_compare <= 1'b0;
                        arith_write_result <= 1'b1;
                        arith_pop_count <= 2'd0;
                        arith_dest_index <= st0_index;
                        xbus_sel = XBUS_STACK;
                        x_wr_opa = 1'b1;
                        trans_cosine <= command_decode.argument[0];
                        trans_atan2 <= 1'b0;
                        v2_exec_op <= X87_ARITH_TRANS;
                        v2_exec_owner <= EXEC_MATH;
                        v2_exec_size <= 2'd0;
                        v2_exec_pending <= 1'b1;
                    end
                end
                X87_CMD_FRNDINT: begin
                    if (cmd_st0_empty_r) begin
                        raise_stack_fault(1'b0);
                        if (control_word[0])
                            write_stack_indef(st0_index);
                    end else begin
                        command_complete_pulse <= 1'b0;
                        arith_compare <= 1'b0;
                        arith_write_result <= 1'b1;
                        arith_pop_count <= 2'd0;
                        arith_dest_index <= st0_index;
                        v2_exec_op <= X87_CONVERT_FRNDINT;
                        v2_exec_owner <= EXEC_MATH;
                        v2_exec_size <= 2'd0;
                        xbus_sel = XBUS_STACK;
                        x_wr_opa = 1'b1;
                        v2_exec_pending <= 1'b1;
                    end
                end
                X87_CMD_FXTRACT: begin
                    logic [2:0] new_top;
                    new_top = top - 3'd1;
                    if (cmd_st0_empty_r || !cmd_stm1_empty_r) begin
                        raise_stack_fault(!cmd_st0_empty_r);
                        if (control_word[0]) begin
                            write_stack_indef(top);
                            write_stack_indef_b(new_top);
                            set_tag_b(new_top, 2'b10);
                            top_delta = 3'd7;
                        end
                    end else begin
                        // Latch ST(0) and dispatch on next cycle (breaks stack_mem_a -> x87_from_m80 -> stack_mem_a loop!).
                        command_complete_pulse <= 1'b0;
                        xbus_sel               = XBUS_STACK;
                        x_wr_opa               = 1'b1;
                        fscale_phase           <= FSCALE_FXTRACT_DISPATCH;
                    end
                end
                X87_CMD_FDECSTP: top_delta = 3'd7;
                X87_CMD_FINCSTP: top_delta = 3'd1;
                X87_CMD_TX_ENV: begin                 // FNSTENV/FSTENV
                    tx_kind <= TX_ENV;
                    tx_generation_done <= 1'b0;
                    command_complete_pulse <= 1'b0;
                end
                X87_CMD_TX_STATE: begin               // FNSAVE/FSAVE
                    tx_kind <= TX_STATE;
                    tx_generation_done <= 1'b0;
                    command_complete_pulse <= 1'b0;
                end
                X87_CMD_RX_ENV: rx_kind <= RX_ENV;     // FLDENV
                X87_CMD_RX_STATE: rx_kind <= RX_STATE; // FRSTOR
                X87_CMD_ARITH: begin
                    // Register arithmetic and comparisons use the synchronous
                    // stack outputs captured with this command.
                    if (cmd_st0_empty_r ||
                        (command_decode.needs_sti && cmd_sti_empty_r)) begin
                        raise_stack_fault(1'b0);
                        if (command_decode.compare) begin
                            status_flags[14] <= 1'b1;
                            status_flags[10] <= 1'b1;
                            status_flags[8] <= 1'b1;
                        end
                        if (control_word[0]) begin
                            if (command_decode.write_result)
                                write_stack_indef(
                                    command_decode.dest_sti
                                        ? cmd_st_index : st0_index);
                            if (command_decode.pop_count != 0) begin
                                pop_tags(command_decode.pop_count);
                                top_delta = {1'b0, command_decode.pop_count};
                            end
                        end
                    end else begin
                        command_complete_pulse <= 1'b0;
                        v2_exec_op <= command_decode.exec_op;
                        v2_exec_owner <= EXEC_MATH;
                        v2_exec_size <= 2'd0;
                        arith_compare <= command_decode.compare;
                        arith_quiet_compare <= command_decode.quiet_compare;
                        arith_write_result <= command_decode.write_result;
                        arith_pop_count <= command_decode.pop_count;
                        arith_dest_index <= command_decode.dest_sti
                                          ? cmd_st_index : st0_index;
                        xbus_sel        = XBUS_STACK;
                        cold_b_pend_q  <= 1'b1;
                        cold_b_start_q <= 1'b1;
                        if (!command_decode.needs_sti) begin // FTST uses +0.
                            x_wr_opa        = 1'b1;
                            cold_b_src_q   <= XBUS_CONST;
                            cold_b_is_stb_q <= 1'b0;
                            cold_b_const_q <= XCONST_ZERO;
                            cold_b_dst_q   <= 3'b010; // op_b = +0.0
                        end else if (command_decode.reverse_operands) begin
                            x_wr_opb        = 1'b1;
                            cold_b_src_q   <= XBUS_STACK;
                            cold_b_is_stb_q <= 1'b1;
                            cold_b_dst_q   <= 3'b100; // op_a = ST(i)
                        end else begin
                            x_wr_opa        = 1'b1;
                            cold_b_src_q   <= XBUS_STACK;
                            cold_b_is_stb_q <= 1'b1;
                            cold_b_dst_q   <= 3'b010; // op_b = ST(i)
                        end
                    end
                end

                // Register stack operations.
                X87_CMD_FLD_ST: begin
                    if (cmd_sti_empty_r) begin
                        raise_stack_fault(!stack_empty(top - 3'd1));
                        if (control_word[0]) begin
                            top_delta = 3'd7;
                            write_stack_indef(top - 3'd1);
                        end
                    end else begin
                        push_sel_tagged(
                            STK_SRC_REG,
                            tag_word[cmd_st_index*2 +: 2]);
                    end
                end
                X87_CMD_FXCH: begin
                    if (cmd_st0_empty_r || cmd_sti_empty_r) begin
                        raise_stack_fault(1'b0);
                        if (control_word[0]) begin
                            write_stack_indef(st0_index);
                            if (cmd_st_index != st0_index)
                                write_stack_indef_b(cmd_st_index);
                            set_tag_b(cmd_st_index, 2'b10);
                        end
                    end else begin
                        fxch_swap_req = 1'b1;
                        fxch_swap_idx = cmd_st_index;
                        set_tag_a(st0_index, tag_word[cmd_st_index*2 +: 2]);
                        set_tag_b(cmd_st_index, tag_word[st0_index*2 +: 2]);
                    end
                end
                // FFREEP (argument 1) also pops.
                X87_CMD_FFREE: begin
                    if (cmd_st_index != st0_index || !command_decode.argument[0])
                        set_tag_a(cmd_st_index, 2'b11);
                    if (command_decode.argument[0])
                        pop_value();
                end
                // FST ST(i) (argument 1) does not pop.
                X87_CMD_FSTP_ST: begin
                    if (cmd_st0_empty_r) begin
                        raise_stack_fault(1'b0);
                        if (control_word[0]) begin
                            write_stack_indef(cmd_st_index);
                            if (!command_decode.argument[0])
                                pop_value();
                        end
                    end else begin
                        stk_st0_mode = 2'd0;
                        write_stack_sel_tagged(cmd_st_index, STK_SRC_REG, tag_word[st0_index*2 +: 2]);
                        if (!command_decode.argument[0])
                            pop_value();
                    end
                end

                X87_CMD_MEMORY_MATH: begin
                    memory_math_pending <= 1'b1;
                    memory_math_mul <= command_decode.exec_op == X87_ARITH_MUL;
                    memory_math_div <= command_decode.exec_op == X87_ARITH_DIV;
                    memory_math_compare <= command_decode.compare;
                    memory_math_subtract <= command_decode.exec_op == X87_ARITH_SUB;
                    memory_math_reverse <= command_decode.reverse_operands;
                    memory_math_pop <= command_decode.pop_count != 0;
                    rx_kind <= rx_kind_t'(command_decode.argument);
                end
                X87_CMD_LOAD:
                    rx_kind <= rx_kind_t'(command_decode.argument);
                X87_CMD_STORE:
                    start_store(
                        command_decode.argument[0],
                        command_decode.argument[2:1],
                        command_decode.argument[3],
                        1'b0,
                        direct_st32_pend_r);
                X87_CMD_STORE_BCD:
                    start_store(1'b1, 2'd2, 1'b1, 1'b1, 1'b0);
                default: ;
            endcase
        end else if (rx_commit_kind_r != RX_NONE) begin
            rx_commit_kind_r <= RX_NONE;
            case (rx_commit_kind_r)
                RX_M32: begin
                    v2_exec_op      <= X87_CONVERT_FLD_M32;
                    v2_exec_owner   <= EXEC_LOAD;
                    v2_exec_size    <= 2'd0;
                    v2_exec_pending <= 1'b1;
                end
                RX_M64: begin
                    if ((xfer_buf[62:52] != 11'h000) && (xfer_buf[62:52] != 11'h7ff)) begin
                        if (memory_math_pending) begin
                            load_commit_req = 1'b1;
                            xbus_sel        = XBUS_STACK;
                        end else begin
                            commit_loaded_sel(STK_SRC_FAST, 2'b00);
                        end
                    end else if (rx_m64_zero_r) begin
                        load_commit_conv_req = 1'b1;
                        xbus_sel             = XBUS_CONST;
                        x_const_k            = XCONST_ZERO;
                        x_const_sign         = xfer_buf[63];
                        conv_sel             = 2'd3;
                        conv_const_k         = 2'd0; // XCONST_ZERO
                        conv_const_sign      = xfer_buf[63];
                    end else begin
                        v2_exec_op      <= X87_CONVERT_FLD_M64;
                        v2_exec_owner   <= EXEC_LOAD;
                        v2_exec_size    <= 2'd0;
                        v2_exec_pending <= 1'b1;
                    end
                end
                RX_BCD: begin
                    // xfer_buf[71:0] already holds the 18 BCD digits!
                    bcd_shift_count  <= 7'd64;
                    bcd_nib_cnt      <= 5'd0; // start with bit-shift!
                    bcd_load_negate  <= xfer_buf[79];
                    bcd_load_pending <= 1'b1;
                end
                RX_M80: begin
                    // FLD m80 never uses memory_math_pending; direct push severs stack_tag_from_m80 from xbus_sel!
                    push_req = 1'b1;
                    push_sel = STK_SRC_RX80;
                    push_tag = stack_tag_from_m80(xfer_buf);
                end
                RX_I16, RX_I32: begin
                    if (rx_int_zero_r) begin
                        load_commit_conv_req = 1'b1;
                        xbus_sel             = XBUS_CONST;
                        x_const_k            = XCONST_ZERO;
                        x_const_sign         = 1'b0;
                        conv_sel             = 2'd3;
                        conv_const_k         = 2'd0; // XCONST_ZERO
                        conv_const_sign      = 1'b0;
                    end else begin
                        fild_fast_sign    <= fild_launch_in[31];
                        fild_fast_mag     <= fild_launch_mag;
                        fild_fast_clz     <= fild_launch_clz;
                        fild_fast_pending <= 1'b1;
                    end
                end
                RX_I64: begin
                    v2_exec_op      <= X87_CONVERT_FILD;
                    v2_exec_owner   <= EXEC_LOAD;
                    v2_exec_size    <= 2'd2;
                    v2_exec_pending <= 1'b1;
                end
                default: ;
            endcase
        end else if ((rx_kind != RX_NONE) && transfer_pop_valid && transfer_pop_ready) begin
            if ((rx_kind != RX_ENV) && (rx_kind != RX_STATE)) begin
                xfer_sel = 4'd1;
                rx_byte_count <= rx_byte_count_next;
            end
            case (rx_kind)
                RX_CONTROL: begin
                    if (rx_byte_count_next >= 4'd2) begin
                        control_word <= x87_load_control_word(rx_payload_next[15:0]);
                        rx_kind <= RX_NONE;
                    end
                end
                RX_M32, RX_I32: begin
                    if (rx_byte_count_next >= 4'd4) begin
                        rx_commit_kind_r <= rx_kind;
                        rx_int_zero_r    <= (rx_payload_next[31:0] == 32'h0);
                        rx_kind <= RX_NONE;
                    end
                end
                RX_M64, RX_I64: begin
                    if (rx_byte_count_next >= 4'd8) begin
                        rx_commit_kind_r <= rx_kind;
                        rx_m64_zero_r    <= (rx_payload_next[62:0] == 63'h0);
                        rx_kind <= RX_NONE;
                    end
                end
                RX_BCD, RX_M80: begin
                    if (rx_byte_count_next >= 4'd10) begin
                        rx_commit_kind_r <= rx_kind;
                        rx_kind <= RX_NONE;
                    end
                end
                RX_I16: begin
                    if (rx_byte_count_next >= 4'd2) begin
                        rx_commit_kind_r <= rx_kind;
                        rx_int_zero_r    <= (rx_payload_next[15:0] == 16'h0);
                        rx_kind <= RX_NONE;
                    end
                end
                RX_ENV, RX_STATE: begin
                    if (rx_index < 5'd7) begin
                        accept_environment_word(
                            rx_index[2:0], transfer_pop_data[15:0]);
                        if ((rx_kind == RX_ENV) && (rx_index == 5'd6))
                            rx_kind <= RX_NONE;
                        else begin
                            rx_index <= rx_index + 5'd1;
                            if (rx_index == 5'd6) begin
                                state_sub <= 3'd0;
                                state_reg <= 3'd0;
                                rx_byte_count <= 4'd0;
                            end
                        end
                    end else begin
                        // All 5 dwords per register pair reuse place_transfer_word; commit via xfer_buf (STK_SRC_RX80)!
                        xfer_sel = 4'd1;
                        case (state_sub)
                            3'd0: begin
                                rx_byte_count <= 4'd4;
                                state_sub     <= 3'd1;
                            end
                            3'd1: begin
                                rx_byte_count <= 4'd8;
                                state_sub     <= 3'd2;
                            end
                            3'd2: begin
                                state_rem16     <= transfer_pop_data[31:16];
                                frstor_commit_q <= 1'b1;
                                frstor_sub2_q   <= 1'b1;
                                frstor_arch_q   <= top + state_reg;
                                state_reg       <= state_reg + 3'd1;
                                state_sub       <= 3'd3;
                            end
                            3'd3: begin
                                rx_byte_count <= 4'd6;
                                state_sub     <= 3'd4;
                            end
                            default: begin
                                frstor_commit_q <= 1'b1;
                                frstor_sub2_q   <= 1'b0;
                                frstor_arch_q   <= top + state_reg;
                                state_reg       <= state_reg + 3'd1;
                                state_sub       <= 3'd0;
                            end
                        endcase
                        if (rx_index == 5'd26)
                            rx_kind <= RX_NONE;
                        else
                            rx_index <= rx_index + 5'd1;
                    end
                end
                default: ;
            endcase
        end else if (tx_produce_fire) begin
            if (tx_kind == TX_STATE) begin
                if (tx_index == 5'd6) begin
                    xfer_sel = 4'd5;
                    stack_addr_a <= top + 3'd1;
                    state_reg <= 3'd1;
                    state_sub <= 3'd0;
                end else if (tx_index >= 5'd7) begin
                    case (state_sub)
                        3'd0: begin
                            xfer_sel = 4'd4;
                            state_sub <= 3'd1;
                        end
                        3'd1: begin
                            state_rem16 <= xfer_buf[47:32];
                            xfer_sel = 4'd5;
                            stack_addr_a <= top + state_reg + 3'd1;
                            state_reg <= state_reg + 3'd1;
                            state_sub <= 3'd2;
                        end
                        3'd2: begin
                            state_rem16 <= xfer_buf[31:16];
                            xfer_sel = 4'd4;
                            state_sub <= 3'd3;
                        end
                        3'd3: begin
                            state_rem16 <= xfer_buf[31:16];
                            xfer_sel = 4'd4;
                            state_sub <= 3'd4;
                        end
                        default: begin
                            xfer_sel = 4'd5;
                            stack_addr_a <= top + state_reg + 3'd1;
                            state_reg <= state_reg + 3'd1;
                            state_sub <= 3'd0;
                        end
                    endcase
                end
            end else if (tx_kind == TX_VALUE) begin
                xfer_sel = 4'd4;
            end

            if (((tx_kind == TX_VALUE) &&
                 (tx_index + 5'd1 == {3'h0, tx_count})) ||
                ((tx_kind == TX_ENV) && (tx_index == 5'd6)) ||
                ((tx_kind == TX_STATE) && (tx_index == 5'd26))) begin
                tx_generation_done <= 1'b1;
            end else begin
                tx_index <= tx_index + 5'd1;
            end
        end

        // Independent BCD shift/nibble FSM (never touches xbus_sel/stack_mem_a/b;
        // severs bcd_load_pending from 14-deep cold priority chain -> stack_mem_b!).
        if (bcd_convert_pending) begin
            if (bcd_nib_cnt != 5'd0) begin
                xfer_sel     = 4'd7; // serial 1-nibble +3 adjust & right-rotate by 4
                bcd_nib_cnt <= bcd_nib_cnt - 5'd1;
            end else begin
                xfer_sel = 4'd8; // left-shift xfer_buf[71:0] + latch bcd_sign byte
                opb_mode = 2'd2; // left-shift bcd_bin_q by 1
                if (bcd_shift_count == 7'd1) begin
                    bcd_convert_pending <= 1'b0;
                    tx_count           <= 2'd3;
                    tx_last_be         <= 4'h3;
                    tx_index           <= 5'd0;
                    tx_kind            <= TX_VALUE;
                    tx_generation_done <= 1'b0;
                    store_bcd          <= 1'b0;
                    if (store_pop && (!store_source_empty || control_word[0]))
                        pop_value();
                end else begin
                    bcd_shift_count <= bcd_shift_count - 7'd1;
                    bcd_nib_cnt     <= 5'd18;
                end
            end
        end else if (bcd_load_pending) begin
            if (bcd_nib_cnt != 5'd0) begin
                xfer_sel     = 4'd7; // serial 1-nibble -3 adjust & right-rotate by 4
                bcd_nib_cnt <= bcd_nib_cnt - 5'd1;
            end else if (bcd_shift_count == 7'd1) begin
                // 18 digits fit in 60 bits: FILD m64 of the magnitude.
                v2_exec_op <= X87_CONVERT_FILD;
                v2_exec_owner <= EXEC_LOAD;
                v2_exec_size <= 2'd2;
                xfer_sel = 4'd9; // final 64b binary into xfer_buf[63:0]
                v2_exec_pending <= 1'b1;
                bcd_load_pending <= 1'b0;
            end else begin
                xfer_sel        = 4'd8; // right-shift xfer_buf[71:0] by 1
                opb_mode        = 2'd3; // right-shift bcd_bin_q with xfer_buf[0]
                bcd_shift_count <= bcd_shift_count - 7'd1;
                bcd_nib_cnt     <= 5'd18;
            end
        end

        // Independent core_cmd_fire block (guaranteed mutually exclusive with all cold FSMs via core_idle_nonrx;
        // severs 15-deep bcd_convert_pending..tx_kind priority cascade from stack_mem_a/b & tag_word!).
        if (core_cmd_fire) begin
            logic [2:0] f_grp, f_op;
            logic       f_is_reg, f_handled;
            // synthesis translate_off
            if (fist_fast_pending || fild_fast_pending || indef_pend_q || fxam_pend_q || bcd_convert_pending ||
                bcd_load_pending || fptan_push_after_result || (fscale_phase != FSCALE_IDLE) ||
                v2_exec_done || cold_wb_pend_q || (fprem_phase != FPREM_IDLE) ||
                (poly_phase != POLY_IDLE) || (command_pending && pipes_idle_q) ||
                cold_b_pend_q || frstor_commit_q || (rx_commit_kind_r != RX_NONE) ||
                ((tx_kind != TX_NONE) && !tx_generation_done && transfer_push_ready))
                $fatal(1, "x87_control: core_cmd_fire overlapped active cold FSM!");
            // synthesis translate_on
            f_grp       = cmdq_head_fop[10:8];
            f_is_reg    = (cmdq_head_fop[7:6] == 2'b11);
            f_op        = cmdq_head_fop[5:3];
            f_handled   = 1'b0;
            last_fop   <= core_cmd_fop;

            if (core_st32_fire) begin
                // Direct 1-uop X87_ST32 (FST/FSTP m32, FIST/FISTP m32/m16).
                // Cold cases fall through to command_pending with direct_st32_pend_r=1
                // (completely decouples stack_mem, tx_state_shift & arith_operand_a from cmd_valid!).
                c1_seq_q <= c1_seq_next;
                if ((cmd_fop[10:8] == 3'd1) && !stack_empty(top) && st0_m32_exact_c) begin
                    fast_st32_valid <= 1'b1;
                    fast_st32_data  <= st0_m32_data_c;
                    fast_st32_sup   <= 1'b0;
                    status_flags[9] <= 1'b0;
                    if (cmd_fop[3])
                        pop_value();
                    status_read_pending <= 1'b0;
                    f_handled = 1'b1;
                end else if ((cmd_fop[10:8] != 3'd1) && (st0_tag_now == 2'b01)) begin
                    fast_st32_valid <= 1'b1;
                    fast_st32_data  <= 32'h0;
                    fast_st32_sup   <= 1'b0;
                    status_flags[9] <= 1'b0;
                    if (cmd_fop[3])
                        pop_value();
                    status_read_pending <= 1'b0;
                    f_handled = 1'b1;
                end else if ((cmd_fop[10:8] != 3'd1) && (st0_tag_now == 2'b00) &&
                             ((cmd_fop[10:8] == 3'd3) ? st0_fist32_ok_c : st0_fist16_ok_c)) begin
                    logic f_low_sticky;
                    f_low_sticky       = |st0_raw_now[31:0];
                    direct_st32_active <= 1'b1;
                    store_pop          <= cmd_fop[3];
                    fist_fast_pending  <= 1'b1;
                    fist_fast_sign     <= st0_raw_now[79];
                    fist_fast_is16     <= (cmd_fop[10:8] != 3'd3);
                    status_flags[9]    <= 1'b0;
                    if (st0_raw_now[78:64] < 15'd16383) begin
                        fist_fast_mag <= 30'd0;
                        fist_fast_g   <= (st0_raw_now[78:64] == 15'd16382);
                        fist_fast_s   <= (st0_raw_now[78:64] < 15'd16382) || (|st0_raw_now[62:0]);
                    end else begin
                        fist_fast_mag <= fist_sh_hi_w[31:2];
                        fist_fast_g   <= fist_sh_hi_w[1];
                        fist_fast_s   <= fist_sh_hi_w[0] || fist_sh_lo_st_w || f_low_sticky;
                    end
                    status_read_pending <= 1'b0;
                    f_handled = 1'b1;
                end else begin
                    direct_st32_pend_r <= 1'b1;
                end
            end else if (core_direct_fire) begin
                // Fast-path writes rely on pure cmdq_head_q default stk_a_sel/stk_st0_mode/stk_const_arg
                // so core_direct_fire/slot_busy/poly_phase NEVER enter the 80-bit stk_a_val/stk_w_data cone!
                if (fast_m32_fld) begin
                    // 1-cycle direct FLD m32 (normal or zero, no transfer_fifo, no command_pending)!
                    c1_seq_q        <= c1_seq_next;
                    top_delta        = 3'd7;
                    stk_a_we         = 1'b1;
                    set_tag_a(top - 3'd1, m32_fast_tag);
                    status_flags[9] <= 1'b0;
                    status_read_pending    <= 1'b0;
                    command_complete_pulse <= 1'b1;
                    f_handled = 1'b1;
                end else if (fast_m32_fild) begin
                    // 1-cycle (zero) or 2-stage (CLZ -> DSP norm) direct FILD m32!
                    c1_seq_q <= c1_seq_next;
                    status_read_pending <= 1'b0;
                    if (cmdq_head_data == 32'h0) begin
                        top_delta        = 3'd7;
                        stk_a_we         = 1'b1;
                        set_tag_a(top - 3'd1, 2'b01);
                        status_flags[9] <= 1'b0;
                        command_complete_pulse <= 1'b1;
                    end else begin
                        fild_fast_sign    <= cmdq_head_data[31];
                        fild_fast_mag     <= fild_launch_mag;
                        fild_fast_clz     <= fild_launch_clz;
                        fild_fast_pending <= 1'b1;
                    end
                    f_handled = 1'b1;
                end else if (fast_m32_d8) begin
                    // Direct D8/0..7 m32 FADD/FMUL/FCOM/FCOMP/FSUB/FSUBR/FDIV/FDIVR!
                    // Cold non-normal/Inf/NaN/unmasked-PE fallbacks fall through to command_pending
                    // via transfer_fifo (decouples arith_operand_a/b from fast_*_elig!).
                    c1_seq_q <= c1_seq_next;
                    if (fast_cmp_m32_ok) begin
                        do_fast_compare(2'd0, {1'b0, f_op[0]});
                        status_read_pending <= 1'b0;
                        f_handled = 1'b1;
                    end else if (fast_div_m32_ok) begin
                        // Non-blocking 2-DSP Radix-128 FDIV/FDIVR m32 (tag updated on pipe_wb_valid)!
                        status_flags[9]        <= 1'b0;
                        status_read_pending    <= 1'b0;
                        command_complete_pulse <= 1'b1;
                        f_handled = 1'b1;
                    end else if (fast_mul_m32_ok) begin
                        // Pipelined 4-cycle 4-DSP FMUL m32 (1/clk; tag updated on pipe_wb_valid)!
                        status_flags[9]        <= 1'b0;
                        status_read_pending    <= 1'b0;
                        command_complete_pulse <= 1'b1;
                        f_handled = 1'b1;
                    end else if (fast_add_m32_ok) begin
                        // Pipelined 4-cycle FADD/FSUB/FSUBR m32 (1/clk; tag updated on pipe_wb_valid)!
                        status_flags[9]        <= 1'b0;
                        status_read_pending    <= 1'b0;
                        command_complete_pulse <= 1'b1;
                        f_handled = 1'b1;
                    end
                end else if ((cmdq_head_fop[10:3] == 8'h39) &&
                             !stack_empty(top) && !stack_empty(cmdq_st_idx)) begin
                    // 1-cycle non-blocking FXCH ST(i) via 3-bit rmap swap (zero MLAB writes!).
                    fxch_swap_req = 1'b1;
                    fxch_swap_idx = cmdq_st_idx;
                    set_tag_a(top, tag_word[cmdq_st_idx*2 +: 2]);
                    set_tag_b(cmdq_st_idx, tag_word[top*2 +: 2]);
                    status_read_pending    <= 1'b0;
                    command_complete_pulse <= 1'b1;
                    f_handled = 1'b1;
                end else if ((cmdq_head_fop[10:3] == 8'h38) &&
                             !stack_empty(cmdq_st_idx) && stack_empty(top - 3'd1)) begin
                    // 1-cycle FLD ST(i)!
                    c1_seq_q        <= c1_seq_next;
                    top_delta        = 3'd7;
                    stk_a_we         = 1'b1;
                    set_tag_a(top - 3'd1, tag_word[cmdq_st_idx*2 +: 2]);
                    status_flags[9] <= 1'b0;
                    status_read_pending    <= 1'b0;
                    command_complete_pulse <= 1'b1;
                    f_handled = 1'b1;
                end else if (cmdq_head_fop == 11'h7C0) begin
                    // 1-cycle FFREEP ST(0) (X87_COMMIT_POP)!
                    pop_value();
                    status_read_pending    <= 1'b0;
                    command_complete_pulse <= 1'b1;
                    f_handled = 1'b1;
                end else if ((cmdq_head_fop[10:4] == 7'b101_1101) && !stack_empty(top)) begin
                    // 1-cycle FST ST(i) (DD D0..D7) / FSTP ST(i) (DD D8..DF)!
                    stk_a_we   = 1'b1;
                    set_tag_a(cmdq_st_idx, st0_tag_now);
                    if (cmdq_head_fop[3])
                        pop_value();
                    status_read_pending    <= 1'b0;
                    command_complete_pulse <= 1'b1;
                    f_handled = 1'b1;
                end else if ((cmdq_head_fop == 11'h1E0 || cmdq_head_fop == 11'h1E1) && !stack_empty(top)) begin
                    // 1-cycle FCHS (D9 E0) / FABS (D9 E1)!
                    stk_a_we   = 1'b1;
                    set_tag_a(top, st0_tag_now);
                    status_read_pending    <= 1'b0;
                    command_complete_pulse <= 1'b1;
                    f_handled = 1'b1;
                end else if ((cmdq_head_fop == 11'h1E8 || cmdq_head_fop == 11'h1EE) && stack_empty(top - 3'd1)) begin
                    // 1-cycle FLD1 (D9 E8) / FLDZ (D9 EE)!
                    c1_seq_q        <= c1_seq_next;
                    top_delta        = 3'd7;
                    stk_a_we         = 1'b1;
                    set_tag_a(top - 3'd1, cmdq_head_fop[1] ? 2'b01 : 2'b00);
                    status_flags[9] <= 1'b0;
                    status_read_pending    <= 1'b0;
                    command_complete_pulse <= 1'b1;
                    f_handled = 1'b1;
                end else if (cmdq_head_fop == 11'h1E4 && !tag_word[top*2 + 1]) begin
                    // 1-cycle FTST (D9 E4) for Normal/Zero!
                    c1_seq_q <= c1_seq_next;
                    do_fast_compare(2'd2, 2'd0);
                    status_read_pending <= 1'b0;
                    f_handled = 1'b1;
                end else if (((cmdq_head_fop == 11'h6D9) || (cmdq_head_fop == 11'h2E9)) &&
                             !tag_word[top*2 + 1] && !tag_word[cmdq_st_idx*2 + 1]) begin
                    // 1-cycle FCOMPP (DE D9) / FUCOMPP (DA E9) for Normal/Zero!
                    c1_seq_q <= c1_seq_next;
                    do_fast_compare(2'd1, 2'd2);
                    status_read_pending <= 1'b0;
                    f_handled = 1'b1;
                end else if (f_is_reg && !tag_word[top*2 + 1] && !tag_word[cmdq_st_idx*2 + 1] &&
                             (((f_grp == 3'd0) && (f_op == 3'd2 || f_op == 3'd3)) ||
                              ((f_grp == 3'd5) && (f_op == 3'd4 || f_op == 3'd5)))) begin
                    // 1-cycle FCOM/FCOMP ST(i) (D8 D0..DF) & FUCOM/FUCOMP ST(i) (DD E0..EF) for Normal/Zero!
                    c1_seq_q <= c1_seq_next;
                    do_fast_compare(2'd1, {1'b0, f_op[0]});
                    status_read_pending <= 1'b0;
                    f_handled = 1'b1;
                end else if (f_is_reg && !stack_empty(top) && !stack_empty(cmdq_st_idx) &&
                             (f_grp == 3'd0 || f_grp == 3'd4 || f_grp == 3'd6) &&
                             (f_op == 3'd0 || f_op == 3'd1 || f_op >= 3'd4)) begin
                    // Direct 0-bubble register FADD/FMUL/FSUB/FSUBR/FDIV/FDIVR (D8/DC/DE)!
                    c1_seq_q <= c1_seq_next;
                    if (fast_div_reg_ok) begin
                        if (f_grp == 3'd6)
                            pop_value();
                        status_flags[9]        <= 1'b0;
                        status_read_pending    <= 1'b0;
                        command_complete_pulse <= 1'b1;
                        f_handled = 1'b1;
                    end else if (fast_mul_reg_ok) begin
                        if (f_grp == 3'd6)
                            pop_value();
                        status_flags[9]        <= 1'b0;
                        status_read_pending    <= 1'b0;
                        command_complete_pulse <= 1'b1;
                        f_handled = 1'b1;
                    end else if (fast_add_reg_ok) begin
                        if (f_grp == 3'd6)
                            pop_value();
                        status_flags[9]        <= 1'b0;
                        status_read_pending    <= 1'b0;
                        command_complete_pulse <= 1'b1;
                        f_handled = 1'b1;
                    end
                end
            end

            if (!f_handled) begin
                logic [2:0] pend_st_idx;
                pend_st_idx      = top + core_cmd_fop[2:0];
                command_pending  <= 1'b1;
                cmd_st_index_r   <= pend_st_idx;
                cmd_st0_empty_r  <= stack_empty(top);
                cmd_sti_empty_r  <= stack_empty(pend_st_idx);
                cmd_st1_empty_r  <= stack_empty(top + 3'd1);
                cmd_stm1_empty_r <= stack_empty(top - 3'd1);
                stack_addr_a     <= top;
                stack_addr_b <= (((core_cmd_fop[7:4] == 4'b1101) &&
                                  ((core_cmd_fop[10:8] == 3'd1) || (core_cmd_fop[10:8] == 3'd5) || (core_cmd_fop[10:8] == 3'd7))) ||
                                 (core_cmd_fop == 11'h1E0) || (core_cmd_fop == 11'h1E1))
                              ? top
                              : ((fop_decode_key(core_cmd_fop) == 11'h530) ||
                                 (core_cmd_fop == 11'h1f1) ||   // FYL2X
                                 (core_cmd_fop == 11'h1f3) ||   // FPATAN
                                 (core_cmd_fop == 11'h1f5) ||   // FPREM1
                                 (core_cmd_fop == 11'h1f8) ||   // FPREM
                                 (core_cmd_fop == 11'h1f9) ||   // FYL2XP1
                                 (core_cmd_fop == 11'h1fd))     // FSCALE
                              ? (top + 3'd1) : pend_st_idx;
            end
        end

        if (read_req_valid && read_req_ready) begin
            pereq_release_hold <= 2'b11;
            if (!read_req_data_port) begin
                // FNSTSW has register and memory forms. Other f8
                // miscellaneous reads return the control word; environment
                // streams use fc instead.
                read_resp_data <= fop_reads_status(last_fop)
                                ? {16'h0, status_word}
                                : {16'h0, control_word};
                status_read_pending <= 1'b0;
            end else begin
                read_resp_data <= (read_req_be == 4'h3) ? {16'h0, transfer_pop_data[15:0]}
                                                        : transfer_pop_data[31:0];
            end
            read_resp_valid <= 1'b1;
        end

        // Architectural save side effects occur only after the CPU consumes
        // the final queued word, preserving the previous visible ordering.
        if (tx_consume_fire && tx_generation_done &&
            (transfer_count == 2'd1)) begin
            if (tx_kind == TX_ENV)
                control_word[5:0] <= 6'h3f;
            else if (tx_kind == TX_STATE) begin
                control_word <= 16'h037f;
                status_flags <= 16'h0000;
                top_load_we   = 1'b1;
                top_load_val  = 3'd0;
                rmap_rst_req  = 1'b1;
                clear_stack();
            end
            tx_kind <= TX_NONE;
            tx_index <= 5'd0;
            tx_generation_done <= 1'b0;
        end
        // Single-instance handlers for store, fast-compare, conversion, push, load-commit, and balanced stack write muxes.
        if (store_req) begin
            logic source_empty, eff_pop;
            source_empty       = stack_empty(st0_index);
            eff_pop            = store_req_pop && !suppress_store_pop;
            store_bcd          <= store_req_bcd;
            store_integer      <= store_req_int;
            store_width        <= store_req_w;
            store_pop          <= eff_pop;
            store_source_empty <= source_empty;
            direct_st32_active <= 1'b0;
            command_complete_pulse <= 1'b0;
            if (source_empty)
                raise_stack_fault(1'b0);
            else
                status_flags[9] <= 1'b0;

            if (!store_req_bcd && !store_req_int && (store_req_w == 2'd2)) begin
                xfer_sel = 4'd5;
                tx_count <= 2'd3;
                tx_last_be <= 4'h3;
                tx_index <= 5'd0;
                tx_kind <= TX_VALUE;
                tx_generation_done <= 1'b0;
                if (eff_pop && (!source_empty || control_word[0]))
                    pop_value();
            end else begin
                direct_st32_active <= store_req_direct;
                v2_exec_op <= (store_req_bcd || store_req_int) ? X87_CONVERT_FIST
                            : (store_req_w == 2'd0) ? X87_CONVERT_FST_M32
                            : X87_CONVERT_FST_M64;
                v2_exec_owner   <= EXEC_STORE;
                v2_exec_size    <= store_req_bcd ? 2'd2 : store_req_w;
                xbus_sel         = source_empty ? XBUS_CONST : XBUS_STACK;
                x_const_k        = XCONST_INDEF;
                x_wr_opa         = 1'b1;
                v2_exec_pending <= 1'b1;
            end
        end

        if (fcmp_req) begin
            logic a_zero, b_zero, b_sign, both_zero, mag_eq, mag_lt, eq, lt;
            a_zero    = (tag_word[top*2 +: 2] == 2'b01);
            b_zero    = (fcmp_b_sel == 2'd0) ? (m32_fast_tag == 2'b01) :
                        (fcmp_b_sel == 2'd1) ? (tag_word[cmdq_st_idx*2 +: 2] == 2'b01) : 1'b1;
            b_sign    = (fcmp_b_sel == 2'd2) ? 1'b0 : fp_rhs[79];
            both_zero = a_zero && b_zero;
            mag_eq    = (fcmp_b_sel == 2'd2) ? a_zero : (st0_raw_now[78:0] == fp_rhs[78:0]);
            mag_lt    = (fcmp_b_sel == 2'd2) ? 1'b0   : (st0_raw_now[78:0] <  fp_rhs[78:0]);
            if (both_zero) begin
                eq = 1'b1; lt = 1'b0;
            end else if (st0_raw_now[79] != b_sign) begin
                eq = 1'b0; lt = st0_raw_now[79];
            end else if (!st0_raw_now[79]) begin
                eq = mag_eq; lt = mag_lt;
            end else begin
                eq = mag_eq; lt = !mag_lt && !mag_eq;
            end
            status_flags[14] <= eq;
            status_flags[10] <= 1'b0;
            status_flags[9]  <= 1'b0;
            status_flags[8]  <= lt;
            if (fcmp_pops != 2'd0) begin
                pop_tags(fcmp_pops);
                top_delta = {1'b0, fcmp_pops};
            end
            command_complete_pulse <= 1'b1;
        end

        begin
            logic        push_ok;
            logic  [2:0] push_new_top;
            logic [79:0] conv_m80, stk_a_val, fast_imm_raw80;
            logic  [1:0] conv_tag;
            x87_reg_t    x_exec_v, x_poly_v, x_auxa_v, x_const_v, conv_const_v;

            push_ok      = 1'b0;
            push_new_top = top - 3'd1;
            if (load_commit_conv_req) begin
                load_commit_req = 1'b1;
                load_commit_sel = STK_SRC_CONV;
            end
            if (push_reg_req) begin
                push_req = 1'b1;
                push_sel = STK_SRC_CONV;
            end
            if (load_commit_req && !memory_math_pending) begin
                push_req = 1'b1;
                push_sel = load_commit_sel;
                push_tag = load_commit_tag;
            end
            if (push_req) begin
                // Unconditional stk_a_sel severs top -> Add7 -> stack_empty(top-1) from 80-bit stk_w_data!
                stk_a_sel = push_sel;
                if (stack_empty(push_new_top)) begin
                    top_delta  = 3'd7;
                    push_ok    = 1'b1;
                    stk_a_we   = 1'b1;
                    stk_a_arch = push_new_top;
                    status_flags[9] <= 1'b0;
                end else begin
                    raise_stack_fault(1'b1);
                    if (control_word[0]) begin
                        top_delta = 3'd7;
                        write_stack_indef(push_new_top);
                    end
                end
            end

            if (load_commit_req && memory_math_pending) begin
                memory_math_pending <= 1'b0;
                if (stack_empty(st0_index)) begin
                    raise_stack_fault(1'b0);
                    if (memory_math_compare) begin
                        status_flags[14] <= 1'b1;
                        status_flags[10] <= 1'b1;
                        status_flags[8]  <= 1'b1;
                    end
                    if (control_word[0]) begin
                        if (!memory_math_compare)
                            write_stack_indef(st0_index);
                        if (memory_math_pop)
                            pop_value();
                    end
                end else begin
                    command_complete_pulse <= 1'b0;
                    arith_compare          <= memory_math_compare;
                    arith_quiet_compare    <= 1'b0;
                    arith_write_result     <= !memory_math_compare;
                    arith_pop_count        <= {1'b0, memory_math_pop};
                    arith_dest_index       <= st0_index;
                    x_wr_opa                = memory_math_reverse;
                    x_wr_opb                = !memory_math_reverse;
                    cold_b_pend_q          <= 1'b1;
                    cold_b_src_q           <= XBUS_STACK;
                    cold_b_is_stb_q        <= 1'b0;
                    cold_b_dst_q           <= memory_math_reverse ? 3'b010 : 3'b100;
                    cold_b_start_q         <= 1'b1;
                    v2_exec_op <= memory_math_div
                        ? X87_ARITH_DIV
                        : memory_math_mul
                        ? X87_ARITH_MUL
                        : memory_math_compare
                        ? X87_ARITH_COMPARE
                        : memory_math_subtract ? X87_ARITH_SUB
                                               : X87_ARITH_ADD;
                    v2_exec_owner <= EXEC_MATH;
                    v2_exec_size  <= 2'd0;
                end
            end

            // Bypass xbus_sel / conv_bus / x87_to_m80 for QNaN Indefinite writes (direct constant at stk_w_data!).
            if (stk_a_indef) begin
                stk_a_we   = 1'b1;
                stk_a_arch = stk_a_indef_idx;
                set_tag_a(stk_a_indef_idx, 2'b10);
            end

            // Single shared 75-bit internal register bus (pure FF cold_wb_reg_q severs rounder from x_bus -> poly_scratch!).
            x_exec_v = cold_wb_pend_q ? cold_wb_reg_q : v2_exec_result;
            if (conv_force_neg) x_exec_v.sign = 1'b1;

            x_poly_v = poly_op_read;
            if (x_poly_abs)      x_poly_v.sign = 1'b0;
            else if (x_poly_neg) x_poly_v.sign = !poly_op_read.sign;

            x_auxa_v = arith_operand_a;
            if (fscale_zero_sign)  x_auxa_v.sign     = 1'b0;
            if (fscale_exp_3fff)   x_auxa_v.exp      = 15'h3fff;
            if (fscale_force_norm) x_auxa_v.class_id = X87_NORMAL;

            x_const_v = '0;
            case (x_const_k)
                XCONST_ZERO: begin
                    x_const_v.sign     = x_const_sign;
                    x_const_v.class_id = X87_ZERO;
                end
                XCONST_ONE: begin
                    x_const_v.sign     = x_const_sign;
                    x_const_v.exp      = 15'h3fff;
                    x_const_v.sig[52]  = 1'b1;
                    x_const_v.class_id = X87_NORMAL;
                end
                XCONST_HALF: begin
                    x_const_v.sign     = x_const_sign;
                    x_const_v.exp      = 15'h3ffe;
                    x_const_v.sig[52]  = 1'b1;
                    x_const_v.class_id = X87_NORMAL;
                end
                XCONST_INF: begin
                    x_const_v.sign     = x_const_sign;
                    x_const_v.exp      = 15'h7fff;
                    x_const_v.sig[52]  = 1'b1;
                    x_const_v.class_id = X87_INFINITY;
                end
                default: begin // XCONST_INDEF
                    x_const_v.sign      = 1'b1;
                    x_const_v.exp       = 15'h7fff;
                    x_const_v.sig[52:51]= 2'b11;
                    x_const_v.class_id  = X87_NAN;
                end
            endcase

            conv_const_v = '0;
            case (conv_const_k)
                2'd0: begin
                    conv_const_v.sign     = conv_const_sign;
                    conv_const_v.class_id = X87_ZERO;
                end
                2'd1: begin
                    conv_const_v.sign     = conv_const_sign;
                    conv_const_v.exp      = 15'h3fff;
                    conv_const_v.sig[52]  = 1'b1;
                    conv_const_v.class_id = X87_NORMAL;
                end
                2'd2: begin
                    conv_const_v.sign     = conv_const_sign;
                    conv_const_v.exp      = 15'h3ffe;
                    conv_const_v.sig[52]  = 1'b1;
                    conv_const_v.class_id = X87_NORMAL;
                end
                default: begin // INF
                    conv_const_v.sign     = conv_const_sign;
                    conv_const_v.exp      = 15'h7fff;
                    conv_const_v.sig[52]  = 1'b1;
                    conv_const_v.class_id = X87_INFINITY;
                end
            endcase

            // Structurally disconnect xbus_sel/command_pending/start_store from conv_m80/conv_tag -> stack_mem_a/b!
            case (conv_sel)
                2'd0:    conv_bus = x_exec_v;
                2'd1:    conv_bus = x_poly_v;
                2'd2:    conv_bus = x_auxa_v;
                default: conv_bus = conv_const_v;
            endcase
            case (xbus_sel)
                XBUS_STACK: x_bus = stack_dec_data;
                XBUS_EXEC:  x_bus = x_exec_v;
                XBUS_POLY:  x_bus = x_poly_v;
                XBUS_OPA:   x_bus = x_auxa_v;
                default:    x_bus = x_const_v;
            endcase

            conv_m80 = x87_to_m80(conv_bus);
            conv_tag = x87_tag(conv_bus);
            if (push_ok)
                set_tag_a(push_new_top, (push_sel == STK_SRC_CONV) ? conv_tag : push_tag);
            if (stk_a_reg_we) begin
                // stk_a_sel & stk_a_arch already come from pure-FF defaults for v2_exec_done/cold_wb_pend_q
                // (severs v2_exec_op -> math_unmasked_exception from stk_a_sel/stk_w_phys -> stack_mem_a/b & slot_*_q!).
                stk_a_we = 1'b1;
                set_tag_a(stk_a_reg_idx, conv_tag);
            end

            // Fast immediate 80-bit value (fast FILD / normal RX_M64 / fast FLD m32 / FLD1 / FLDZ).
            fast_imm_raw80 = fild_fast_pending            ? fild_fast_raw80
                           : (rx_commit_kind_r == RX_M64) ? m64_fast_raw80
                           : (cmdq_head_is_m32 && (cmdq_head_fop[10:8] == 3'd1))
                           ? m32_fast_raw80
                           : ((cmdq_head_fop == 11'h1E8)
                              ? 80'h3fff_8000_0000_0000_0000 : 80'h0);

            // Flat 5:1 mux for port A (merged ST0/STI -> STK_SRC_REG; 4:1 on bits [39:0]!).
            case (stk_a_sel)
                STK_SRC_FAST:  stk_a_val = fast_imm_raw80;
                STK_SRC_REG:   stk_a_val = {(stk_st0_mode == 2'd2) ? 1'b0 :
                                            (stk_st0_mode == 2'd1) ? !sti_raw_now[79] : sti_raw_now[79],
                                            sti_raw_now[78:0]};
                STK_SRC_CONV:  stk_a_val = conv_m80;
                STK_SRC_RX80:  stk_a_val = xfer_buf;
                default:       stk_a_val = poly_const_raw_q; // STK_SRC_CONST (80b M10K ROM)
            endcase

            // Single shared write port for dual-copy MLAB stack_mem_a/b.
            begin
                logic        stk_w_en;
                logic  [2:0] stk_w_phys;
                logic [79:0] stk_w_data;
                // synthesis translate_off
                if (pipe_wb_valid && stk_a_we) $fatal(1, "x87 pipe_wb_valid + stk_a_we collision");
                // synthesis translate_on
                stk_w_en   = pipe_wb_valid || stk_a_we;
                stk_w_phys = pipe_wb_valid ? pipe_wb_dest_phys : rmap[stk_a_arch];
                stk_w_data = pipe_wb_valid ? pipe_wb_raw80
                           : stk_a_indef   ? 80'hffff_c000_0000_0000_0000
                           :                 stk_a_val;
                if (indef_b_we) begin
                    indef_pend_q      <= 1'b1;
                    indef_pend_arch_q <= indef_b_arch;
                end
                if (stk_w_en) begin
                    logic        sw_fast_mid, sw_m32_exact, sw_fist16, sw_fist32;
                    // Pure-FF shadow classification (NEVER reads stk_a_sel/stk_a_indef/command_decode_rom/arith_operand_a!).
                    if (pipe_wb_valid) begin
                        sw_fast_mid  = x87_m80_is_fast_mid(pipe_wb_raw80);
                        sw_m32_exact = x87_m80_is_m32_exact_val(pipe_wb_raw80);
                        sw_fist16    = (pipe_wb_raw80[78:64] <= 15'd16396);
                        sw_fist32    = (pipe_wb_raw80[78:64] <= 15'd16412);
                    end else if (fild_fast_pending || (rx_commit_kind_r == RX_M64) ||
                                 (core_direct_fire && (cmdq_fast_stk_sel == STK_SRC_FAST))) begin
                        sw_fast_mid  = x87_m80_is_fast_mid(fast_imm_raw80);
                        sw_m32_exact = x87_m80_is_m32_exact_val(fast_imm_raw80);
                        sw_fist16    = (fast_imm_raw80[78:64] <= 15'd16396);
                        sw_fist32    = (fast_imm_raw80[78:64] <= 15'd16412);
                    end else if (core_direct_fire && (cmdq_fast_stk_sel == STK_SRC_REG)) begin
                        sw_fast_mid  = slot_fast_mid_q[rd_b_phys];
                        sw_m32_exact = slot_m32_exact_q[rd_b_phys];
                        sw_fist16    = slot_fist16_ok_q[rd_b_phys];
                        sw_fist32    = slot_fist32_ok_q[rd_b_phys];
                    end else if (cold_wb_pend_q) begin
                        sw_fast_mid  = (cold_wb_reg_q.class_id == X87_NORMAL) &&
                                       ((cold_wb_reg_q.exp[14:12] == 3'b011) || (cold_wb_reg_q.exp[14:12] == 3'b100)) &&
                                       cold_wb_reg_q.sig[52];
                        sw_m32_exact = (cold_wb_reg_q.class_id == X87_NORMAL) &&
                                       (((cold_wb_reg_q.exp[14:7] == 8'h7F) && (cold_wb_reg_q.exp[6:0] != 7'h00)) ||
                                        ((cold_wb_reg_q.exp[14:7] == 8'h80) && (cold_wb_reg_q.exp[6:0] != 7'h7F))) &&
                                       !(|cold_wb_reg_q.sig[28:0]);
                        sw_fist16    = (cold_wb_reg_q.exp <= 15'd16396);
                        sw_fist32    = (cold_wb_reg_q.exp <= 15'd16412);
                    end else begin
                        sw_fast_mid  = 1'b0;
                        sw_m32_exact = 1'b0;
                        sw_fist16    = 1'b0;
                        sw_fist32    = 1'b0;
                    end
                    stack_mem_a[stk_w_phys]      <= stk_w_data;
                    stack_mem_b[stk_w_phys]      <= stk_w_data;
                    slot_fast_mid_q[stk_w_phys]  <= sw_fast_mid;
                    slot_m32_exact_q[stk_w_phys] <= sw_m32_exact;
                    slot_fist16_ok_q[stk_w_phys] <= sw_fist16;
                    slot_fist32_ok_q[stk_w_phys] <= sw_fist32;
                end
            end
            // Single consolidated updates for top, rmap, st0_phys_q, and exception status summary (ES/B).
            begin
                logic [2:0] top_next_v;
                top_next_v = top_load_we ? top_load_val : (top + top_delta);
                top <= top_next_v;
                if (rmap_rst_req) begin
                    for (int r = 0; r < 8; r++) rmap[r] <= 3'(r);
                    st0_phys_q <= top_next_v;
                end else if (fxch_swap_req && (fxch_swap_idx != top)) begin
                    rmap[top]           <= rmap[fxch_swap_idx];
                    rmap[fxch_swap_idx] <= rmap[top];
                    st0_phys_q          <= rmap[fxch_swap_idx];
                end else begin
                    st0_phys_q <= rmap[top_next_v];
                end
            end

            if (|exc_set) begin
                status_flags[5:0] <= status_flags[5:0] | exc_set;
                if (|(exc_set & ~control_word[5:0])) begin
                    status_flags[7]  <= 1'b1;
                    status_flags[15] <= 1'b1;
                end
            end
        end
    end

    // Reset-free wide data-path registers (clock-enabled from single shared x_bus!).
    if (x_wr_opa) begin
        arith_operand_a <= x_bus;
    end else if (fscale_sh_opa_l) begin
        arith_operand_a.sig      <= {arith_operand_a.sig[51:0], 1'b0};
    end else if (fscale_patch_exp) begin
        arith_operand_a.exp      <= fscale_scaled_exp[14:0];
        arith_operand_a.class_id <= arith_operand_a.sig[52] ? X87_NORMAL : X87_DENORMAL;
    end else if (fscale_patch_norm) begin
        arith_operand_a.exp      <= 15'h3fff;
        arith_operand_a.class_id <= X87_NORMAL;
    end

    case (opb_mode)
        2'd1:    {arith_operand_b.exp[10:0], arith_operand_b.sig} <= v2_exec_transfer_out;
        2'd2:    {arith_operand_b.exp[10:0], arith_operand_b.sig} <= {bcd_bin_q[62:0], 1'b0};
        2'd3:    {arith_operand_b.exp[10:0], arith_operand_b.sig} <= bcd_load_pending
                                                                   ? {xfer_buf[0], bcd_bin_q[63:1]}
                                                                   : {11'h0, 1'b0, arith_operand_b.sig[52:1]};
        default: if (x_wr_opb) arith_operand_b <= x_bus;
    endcase

    if (poly_we)   poly_scratch[poly_waddr] <= x_bus;
    poly_scratch_q <= poly_scratch[poly_saddr];

    case (xfer_sel)
        4'd1: xfer_buf       <= rx_payload_next;
        4'd2: xfer_buf[15:0] <= rx_exp16_v;
        4'd3: xfer_buf       <= {16'h0, v2_exec_transfer_out};
        4'd4: xfer_buf       <= {32'h0, xfer_buf[79:32]};
        4'd5: xfer_buf       <= (tx_force_indef || stack_empty(rd_a_arch))
                              ? 80'hffff_c000_0000_0000_0000 : stack_read_raw_a;
        4'd6: xfer_buf[71:0] <= 72'h0;
        4'd7: xfer_buf[71:0] <= {bcd_nib_adj, xfer_buf[71:4]};
        4'd8: xfer_buf       <= bcd_load_pending
                              ? {8'h00, 1'b0, xfer_buf[71:1]}
                              : {bcd_sign, 7'h00, xfer_buf[70:0], bcd_bin_q[63]};
        4'd9: xfer_buf[63:0] <= {xfer_buf[0], bcd_bin_q[63:1]};
        default: ;
    endcase

    // Apply this cycle's tag requests in architectural order.
    begin
        logic [15:0] tag_next;
        tag_next = tag_full_we ? tag_full_value : tag_word;
        if (tag_a_we)
            tag_next[tag_a_index*2 +: 2] = tag_a_value;
        if (tag_b_we)
            tag_next[tag_b_index*2 +: 2] = tag_b_value;
        if (pipe_wb_valid)
            tag_next[pipe_wb_dest_arch*2 +: 2] =
                ((mul_done && mul_done_is_zero) || (add_done && add_done_is_zero)) ? 2'b01 : 2'b00;
        if (tag_pop_count != 0)
            tag_next[top*2 +: 2] = 2'b11;
        if (tag_pop_count == 2)
            tag_next[(top + 3'd1)*2 +: 2] = 2'b11;
        tag_word <= tag_next;
    end
end

`ifdef Z486_COSIM
`ifndef Z486_USE_ALTERA_MEMORY
// Co-simulation snapshot restore: the architectural x87 state of the 86Box
// reference. Rows are physical, as the stack RAM and tag word hold them.
export "DPI-C" task cosim_load_x87;
task cosim_load_x87(input int cw, input int sw, input int tw, input int row,
                    input int lo, input int hi, input int se);
    if (row < 0) begin
        control_word = cw[15:0];
        status_flags = sw[15:0];
        top = sw[13:11];
        tag_word = tw[15:0];
        for (int r = 0; r < 8; r++)
            rmap[r] = 3'(r);
    end else begin
        logic [79:0] load_w;
        load_w = {se[15:0], hi, lo};
        stack_mem_a[row[2:0]]      = load_w;
        stack_mem_b[row[2:0]]      = load_w;
        slot_fast_mid_q[row[2:0]]  = x87_m80_is_fast_mid(load_w);
        slot_m32_exact_q[row[2:0]] = x87_m80_is_m32_exact_val(load_w);
        slot_fist16_ok_q[row[2:0]] = (load_w[78:64] <= 15'd16396);
        slot_fist32_ok_q[row[2:0]] = (load_w[78:64] <= 15'd16412);
    end
endtask

// The same state for the co-simulation's checks: 0 control, 1 status (TOP in
// 13:11), 2 tag, then each physical row's significand low, high, sign/exponent.
export "DPI-C" function cosim_x87_word;
function int cosim_x87_word(input int idx);
    logic [79:0] r;
    if (idx == 0) return int'(control_word);
    if (idx == 1) return int'(status_word);
    if (idx == 2) return int'(architectural_tag_word());
    r = stack_mem_a[rmap[3'((idx - 3) / 3)]];
    case ((idx - 3) % 3)
        0: return int'(r[31:0]);
        1: return int'(r[63:32]);
        default: return int'(r[79:64]);
    endcase
endfunction
`endif
`endif

endmodule
