//
// x87 Non-Blocking 2-DSP Prescaled Radix-128 Divider (PC=24/53/64)
// Adapted for Cyclone V dual-18x18 DSP blocks:
//   - 1024x12b M10K reciprocal prescale ROM (registered into k_hold_q in ST_PRE_K)
//   - 2x Cyclone V DSP blocks (18x12 + 18x12 + 18x12 + 10x12 = 64x12) + 72-bit subtractor
//   - 7 exact quotient bits/cycle:
//       * PC=24 (4 iterations): 28 quotient bits (24b + guard + sticky) -> ~8 cycles total
//       * PC=53/64 (8 iterations): 56 quotient bits (53b + guard + sticky) -> ~12 cycles total
//   - Handles all PC=24/53/64 normal/normal mid-range divisions; specials, denormals,
//     extreme exponents, and unmasked-PE fall back to x87_executor.
//
(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE AREA; -name QII_AUTO_PACKED_REGISTERS NORMAL" *)
module x87_fp_div (
    input  logic        clk,
    input  logic        reset,

    input  logic        req_valid,
    input  logic        req_cold,          // 1 = cold/poly/FPREM op (return to x87_control, no stack WB)
    output logic        req_ready,
    input  logic [2:0]  req_dest_phys,
    input  logic [2:0]  req_dest_arch,
    input  logic        req_sign,
    input  logic [14:0] req_a_exp,
    input  logic [52:0] req_a_sig53,
    input  logic [14:0] req_b_exp,
    input  logic [52:0] req_b_sig53,
    input  logic        req_pc24,          // 1 = 24-bit single PC (4 iters), 0 = 53/64-bit PC (8 iters)
    input  logic [1:0]  req_rc,            // control_word[11:10] rounding mode
    input  logic        wb_stall,          // 1 = defer ST_ROUND writeback by 1 cycle (shared WB port)

    output logic        busy,
    output logic        busy_cold,
    output logic [2:0]  busy_phys,         // Physical stack slot currently owned by FDIV
    output logic        done,
    output logic        done_cold,
    output logic [2:0]  done_dest_phys,
    output logic [2:0]  done_dest_arch,
    output logic        done_sign,
    output logic signed [16:0] done_exp,
    output logic [52:0] done_sig53,
    output logic        done_g,
    output logic        done_s,
    output logic        done_pc24,
    output logic [1:0]  done_rc
);

    typedef enum logic [2:0] {
        ST_IDLE  = 3'd0,
        ST_PRE_K = 3'd1,
        ST_PRE_B = 3'd2,
        ST_PRE_A = 3'd3,
        ST_DIV   = 3'd4,
        ST_FIX   = 3'd5,
        ST_ROUND = 3'd6
    } state_t;

    state_t      state_q;
    logic        cold_q;
    logic [2:0]  dest_phys_q;
    logic [2:0]  dest_arch_q;
    logic        sign_q;
    logic signed [16:0] exp_q;
    logic        pc24_q;
    logic [1:0]  rc_q;
    logic [3:0]  iter_q;

    logic [70:0] rem_q;        // 71-bit running remainder (or 54-bit aligned a in ST_PRE_B/A)
    logic [63:0] d1_q;         // 64-bit prescaled divisor B in [2^63, 2^63+2^55) (or 53-bit b in ST_PRE_K/B)
    logic [55:0] q_q;          // Up to 56 quotient bits (8 x 7 bits; 4 x 7 = 28b in pc24 mode)

    // 1024x12b M10K reciprocal prescale ROM: k_rom[i] = ceil(2^21 / (1024 + i)) in [1025..2048].
    // Registered into regular FF k_hold_q in ST_PRE_K so M10K never drives the DSP multiplier!
    (* romstyle = "M10K" *) logic [11:0] k_rom [0:1023];
    initial begin
        for (int i = 0; i < 1024; i++)
            k_rom[i] = 12'((22'd2097152 + 22'(1024 + i) - 22'd1) / 22'(1024 + i));
    end
    logic [11:0] k_rom_q;
    logic [11:0] k_hold_q;
    always_ff @(posedge clk) begin
        k_rom_q <= k_rom[req_b_sig53[51:42]];
    end

    assign req_ready      = (state_q == ST_IDLE);
    assign busy           = (state_q != ST_IDLE);
    assign busy_cold      = cold_q;
    assign busy_phys      = dest_phys_q;
    assign done_cold      = cold_q;
    assign done_dest_phys = dest_phys_q;
    assign done_dest_arch = dest_arch_q;

    // 2x Cyclone V dual-18x18 DSP blocks (18x12 + 18x12 + 18x12 + 10x12 = 64x12)
    logic [63:0] mul_x;
    wire  [11:0] mul_y = (state_q == ST_DIV) ? {4'd0, rem_q[70:63]} : k_hold_q;
    always_comb begin
        if (state_q == ST_PRE_B) begin
            mul_x = {11'd0, d1_q[52:0]};
        end else if (state_q == ST_PRE_A) begin
            mul_x = {10'd0, rem_q[53:0]};
        end else begin
            mul_x = d1_q;
        end
    end

    (* multstyle = "dsp" *) wire [29:0] p0 = mul_x[17:0]  * mul_y;
    (* multstyle = "dsp" *) wire [29:0] p1 = mul_x[35:18] * mul_y;
    (* multstyle = "dsp" *) wire [29:0] p2 = mul_x[53:36] * mul_y;
    (* multstyle = "dsp" *) wire [21:0] p3 = mul_x[63:54] * mul_y;

    // Sum non-overlapping pairs: low 18 bits come straight from p0[17:0], only 54-bit add needed!
    wire [53:0] prod_hi54  = {6'd0, p2, 6'd0, p0[29:18]} + {p3[17:0], 6'd0, p1};
    wire [71:0] prod72     = {prod_hi54, p0[17:0]};
    wire [64:0] pre_prod65 = prod72[64:0];

    // Single shared 72-bit add/sub unit: subtracts prod72 in ST_DIV; adds d1_q in rare ST_FIX (~0.1% iters)!
    wire        fix_st     = (state_q == ST_FIX);
    wire [71:0] addsub_rhs = fix_st ? {8'd0, d1_q} : ~prod72;
    wire [71:0] div_addsub = {1'b0, rem_q} + addsub_rhs + {71'd0, !fix_st};

    // Unrounded result passed to x87_control's single shared IEEE-754 rounder.
    // Use pure-FF |rem_q[70:7] directly in ST_ROUND (eliminates DSP -> Add0 -> Add1 -> WideOr2 -> rem_nz_q!).
    wire        rem_nz_c   = |rem_q[70:7];
    assign done       = (state_q == ST_ROUND) && !wb_stall;
    assign done_sign  = sign_q;
    assign done_exp   = exp_q;
    assign done_sig53 = pc24_q ? {q_q[27:4], q_q[3], 28'd0} : q_q[55:3];
    assign done_g     = pc24_q ? 1'b0 : q_q[2];
    assign done_s     = pc24_q ? ((|q_q[2:0]) || rem_nz_c) : ((|q_q[1:0]) || rem_nz_c);
    assign done_pc24  = pc24_q;
    assign done_rc    = rc_q;

    always_ff @(posedge clk) begin
        if (reset) begin
            state_q <= ST_IDLE;
        end else begin
            case (state_q)
                ST_IDLE: begin
                    if (req_valid) begin
                        cold_q      <= req_cold;
                        dest_phys_q <= req_dest_phys;
                        dest_arch_q <= req_dest_arch;
                        sign_q      <= req_sign;
                        exp_q       <= {2'b00, req_a_exp};
                        pc24_q      <= req_pc24;
                        rc_q        <= req_rc;
                        iter_q      <= req_pc24 ? 4'd4 : 4'd8;
                        rem_q       <= {3'd0, req_b_exp, req_a_sig53};
                        d1_q        <= {11'd0, req_b_sig53};
                        q_q         <= 56'd0;
                        state_q     <= ST_PRE_K;
                    end
                end

                ST_PRE_K: begin
                    logic a_lt_b;
                    a_lt_b   = (rem_q[52:0] < d1_q[52:0]);
                    k_hold_q <= k_rom_q;
                    rem_q    <= a_lt_b ? {17'd0, rem_q[52:0], 1'b0} : {18'd0, rem_q[52:0]};
                    exp_q    <= exp_q - $signed({2'b00, rem_q[67:53]}) + (a_lt_b ? 17'sd16382 : 17'sd16383);
                    state_q  <= ST_PRE_B;
                end

                ST_PRE_B: begin
                    d1_q    <= pre_prod65[63:0];
                    state_q <= ST_PRE_A;
                end

                ST_PRE_A: begin
                    rem_q   <= {pre_prod65, 6'd0};
                    state_q <= ST_DIV;
                end

                ST_DIV: begin
                    if (div_addsub[71]) begin
                        q_q     <= {q_q[48:0], rem_q[69:63] - 7'd1};
                        rem_q   <= {7'd0, div_addsub[63:0]};
                        state_q <= ST_FIX;
                    end else begin
                        q_q   <= {q_q[48:0], rem_q[69:63]};
                        rem_q <= {div_addsub[63:0], 7'd0};
                        if (iter_q == 4'd1) begin
                            state_q <= ST_ROUND;
                        end else begin
                            iter_q <= iter_q - 4'd1;
                        end
                    end
                end

                ST_FIX: begin
                    rem_q <= {div_addsub[63:0], 7'd0};
                    if (iter_q == 4'd1) begin
                        state_q <= ST_ROUND;
                    end else begin
                        iter_q  <= iter_q - 4'd1;
                        state_q <= ST_DIV;
                    end
                end

                ST_ROUND: begin
                    if (!wb_stall)
                        state_q <= ST_IDLE;
                end

                default: state_q <= ST_IDLE;
            endcase
        end
    end

endmodule
