`ifndef Z486_TYPES_SVH
`define Z486_TYPES_SVH

`include "uop_defs.svh"
`include "rom_entries.svh"
`include "struct_op.svh"

// Architectural EFLAGS bit positions
localparam int EFL_BIT_CF = 0;
localparam int EFL_BIT_PF = 2;
localparam int EFL_BIT_AF = 4;
localparam int EFL_BIT_ZF = 6;
localparam int EFL_BIT_SF = 7;
localparam int EFL_BIT_TF = 8;
localparam int EFL_BIT_IF = 9;
localparam int EFL_BIT_DF = 10;
localparam int EFL_BIT_OF = 11;
localparam int EFL_BIT_NT = 14;
localparam int EFL_BIT_RF = 16;
localparam int EFL_BIT_VM = 17;
localparam int EFL_BIT_AC = 18;
localparam int EFL_BIT_ID = 21;
localparam logic [31:0] EFL_486_MASK = 32'h0027_7FD5;
localparam logic [31:0] EFL_FIXED    = 32'h0000_0002;

// Segment cache indices (matches z486x.h & cosim86)
localparam logic [2:0] ZSEG_ES   = 3'd0;
localparam logic [2:0] ZSEG_CS   = 3'd1;
localparam logic [2:0] ZSEG_SS   = 3'd2;
localparam logic [2:0] ZSEG_DS   = 3'd3;
localparam logic [2:0] ZSEG_FS   = 3'd4;
localparam logic [2:0] ZSEG_GS   = 3'd5;
localparam logic [2:0] ZSEG_TR   = 3'd6;
localparam logic [2:0] ZSEG_LDTR = 3'd7;

// 84-bit architectural segment descriptor cache register
// flags[15:0] = {type[3:0], S, DPL[1:0], P, D_B, G, A, 5'b0}
typedef struct packed {
    logic [15:0] sel;
    logic [31:0] base;
    logic [19:0] limit_raw;
    logic [15:0] flags;
} z486_seg_t;

function automatic logic [15:0] z486_make_seg_flags(
    input logic [3:0] tp,
    input logic       s,
    input logic [1:0] dpl,
    input logic       p,
    input logic       db,
    input logic       g,
    input logic       a
);
    begin
        z486_make_seg_flags = {tp, s, dpl, p, db, g, a, 5'b00000};
    end
endfunction

function automatic logic [31:0] z486_seg_byte_limit(input z486_seg_t s);
    begin
        z486_seg_byte_limit = s.flags[6] ? {s.limit_raw, 12'hFFF} : {12'h000, s.limit_raw};
    end
endfunction

// Structural Macro-Instruction Register (`MAR`) latched by D1 and consumed by D2/EX
typedef struct packed {
    logic        pfx_0f;
    logic [7:0]  opcode;
    logic        has_modrm;
    logic [1:0]  mod;
    logic [2:0]  reg_f;
    logic [2:0]  rm;
    logic        osz32;
    logic        asz32;
    logic [2:0]  eff_data_seg;
    logic [1:0]  rep_pfx;    // 0=none, 2=F2, 3=F3
    logic        lock_pfx;
    logic [3:0]  insn_len;   // 1..15
    logic        moffs;
    logic [2:0]  sreg_idx;
    logic [31:0] disp;
    logic [31:0] imm;
    logic [15:0] imm2;
    logic        grp_valid;
} z486_mar_t;

typedef struct packed {
    logic       ix_en;
    logic [2:0] ix_idx;
    logic [1:0] sc;
    logic       bs_en;
    logic [2:0] bs_idx;
} z486_ea_ctl_t;

function automatic z486_ea_ctl_t z486_predecode_ea_ctl(
    input logic       asz32,
    input logic       has_sib,
    input logic [7:0] sib,
    input logic [1:0] mod,
    input logic [2:0] rm
);
    z486_ea_ctl_t c;
    logic [2:0] ix, bs;
    logic       has_bs;
    begin
        if (asz32) begin
            ix     = sib[5:3];
            bs     = sib[2:0];
            has_bs = !(mod == 2'd0 && bs == 3'd5);
            if (has_sib) begin
                c.sc     = sib[7:6];
                // 386/z486 SIB scale-to-base (`s2b`) when index==4 routes base onto the single `<< sc` shifter!
                c.ix_idx = (ix == 3'd4) ? bs : ix;
                c.ix_en  = (ix != 3'd4) || has_bs;
                c.bs_idx = bs;
                c.bs_en  = (ix != 3'd4) && has_bs;
            end else begin
                c.sc     = 2'd0;
                c.ix_idx = 3'd0;
                c.ix_en  = 1'b0;
                c.bs_idx = rm;
                c.bs_en  = !(mod == 2'd0 && rm == 3'd5);
            end
        end else begin
            // Unified 16-bit EA predecode into the exact same bs/ix fields (zero duplicate 16b EA path in AG!)
            c.sc = 2'd0;
            if (mod == 2'd0 && rm == 3'd6) begin
                c.bs_en  = 1'b0; c.bs_idx = 3'd0;
                c.ix_en  = 1'b0; c.ix_idx = 3'd0;
            end else begin
                c.bs_en  = (rm != 3'd4) && (rm != 3'd5);
                c.bs_idx = (rm == 3'd0 || rm == 3'd1 || rm == 3'd7) ? 3'd3 : 3'd5; // BX or BP
                c.ix_en  = (rm <= 3'd5);
                c.ix_idx = (rm == 3'd0 || rm == 3'd2 || rm == 3'd4) ? 3'd6 : 3'd7; // SI or DI
            end
        end
        z486_predecode_ea_ctl = c;
    end
endfunction

typedef enum logic [2:0] {
    AUTH_RD      = 3'd0,
    AUTH_WR      = 3'd1,
    AUTH_PROBE_W = 3'd2,
    AUTH_IO_RD   = 3'd3,
    AUTH_IO_WR   = 3'd4,
    AUTH_INTA    = 3'd5
} z486_auth_kind_t;

`endif // Z486_TYPES_SVH
