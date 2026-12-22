#!/usr/bin/env python3
"""
Single source of truth for the 80-bit z486 horizontal CISC-uop encoding.

Generates both C (`uop_defs.h`) for `z486` and SystemVerilog
(`uop_defs.svh`) for `z486` so simulator and RTL share identical bitfields.
"""

from __future__ import annotations
from dataclasses import dataclass
from pathlib import Path

UOP_BITS = 80

# ---------------------------------------------------------------------------
# Bit positions inside the 80-bit uop word (`z486_uop_t`)
#
# Normal uop (`is_msrom == 0`):
#   [79]    is_msrom     (1b)  0 = direct uop
#   [78]    uop_end      (1b)  1 = final uop of macro-instruction (EOM)
#   [77:76] flow_op      (2b)  sequencer flow (NEXT, JCC, CALL, RET)
#   [75:65] next_uaddr   (11b) explicit next/branch target ucode_rom address
#   [64:60] ucond        (5b)  condition code for FLOW_JCC / OP_JCC / OP_SETCC
#   [59:58] eu_sel       (2b)  execution unit (EX, D2, SIDE, X87)
#   [57:55] sz_mode      (3b)  operand width rule
#   [54:49] op           (6b)  primary execution operation
#   [48:45] mem_op       (4b)  primary memory / I/O operation
#   [44:42] addr_mode    (3b)  primary address generator mode
#   [41:39] sec_op       (3b)  secondary store / sideband operation
#   [38:36] seg_sel      (3b)  segment override / explicit segment
#   [35:33] flag_ctl     (3b)  architectural EFLAGS update profile
#   [32:27] dst          (6b)  destination register / alias
#   [26:21] src_a        (6b)  source A register / alias
#   [20:15] src_b        (6b)  source B register / alias
#   [14:0]  imm15        (15b) signed immediate / sub-op / check constant
#
# Dispatch MSROM descriptor (`is_msrom == 1`, only in `dispatch_rom`):
#   [79]    is_msrom     (1b)  1 = multi-uop MSROM dispatch descriptor
#   [78:39] disp_flags   (40b) decode attributes (UD, lock_ok, priv, rep_able...)
#   [38:33] disp_aux     (6b)  auxiliary tag (rep_id / lock class)
#   [32:22] uaddr_rm     (11b) Real-Mode entry address in `ucode_rom`
#   [21:11] uaddr_pm     (11b) Protected-Mode entry address in `ucode_rom`
#   [10:0]  uaddr_vm     (11b) Virtual-8086 entry address in `ucode_rom`
# ---------------------------------------------------------------------------

FIELDS = [
    ("imm15",      0,  15),
    ("src_b",      15, 6),
    ("src_a",      21, 6),
    ("dst",        27, 6),
    ("flag_ctl",   33, 3),
    ("seg_sel",    36, 3),
    ("sec_op",     39, 3),
    ("addr_mode",  42, 3),
    ("mem_op",     45, 4),
    ("op",         49, 6),
    ("sz_mode",    55, 3),
    ("eu_sel",     58, 2),
    ("ucond",      60, 5),
    ("next_uaddr", 65, 11),
    ("flow_op",    76, 2),
    ("uop_end",    78, 1),
    ("is_msrom",   79, 1),
]

# Dispatch descriptor flags (stored in bits [46:39] when is_msrom == 1, AND
# also carried in parallel metadata table for 1-uop instructions that allow LOCK)
DISP_FLAG_UD        = 1 << 0   # Invalid opcode -> #UD
DISP_FLAG_LOCK_OK   = 1 << 1   # LOCK prefix legal (only on memory forms)
DISP_FLAG_CPL0      = 1 << 2   # Privileged instruction (CPL==0 in PM, #GP(0) in VM86)
DISP_FLAG_PM_ONLY   = 1 << 3   # Invalid (#UD) in Real Mode and V86 Mode (SLDT/STR/LLDT/LTR/LAR/LSL/VERR/VERW/ARPL)
DISP_FLAG_REP_STR   = 1 << 4   # String instruction eligible for F2/F3 REP redirect
DISP_FLAG_INHIBIT   = 1 << 5   # Inhibits maskable IRQ + TF for 1 instruction (MOV SS, POP SS)

FLOW_OPS = {
    "FLOW_NEXT": 0,
    "FLOW_JCC":  1,
    "FLOW_CALL": 2,
    "FLOW_RET":  3,
}

UCONDS = {
    "UCOND_MAR_CC":    0,
    "UCOND_Z":         1,
    "UCOND_NZ":        2,
    "UCOND_C":         3,
    "UCOND_NC":        4,
    "UCOND_S":         5,
    "UCOND_NS":        6,
    "UCOND_O":         7,
    "UCOND_NO":        8,
    "UCOND_PE":        9,
    "UCOND_RM":        10,
    "UCOND_VM":        11,
    "UCOND_NVM":       12,
    "UCOND_CPL0":      13,
    "UCOND_NCPL0":     14,
    "UCOND_IOPL_OK":   15,
    "UCOND_OSZ32":     16,
    "UCOND_ASZ32":     17,
    "UCOND_SASZ32":    18,
    "UCOND_ECX_Z":     19,
    "UCOND_ECX_NZ":    20,
    "UCOND_T0_Z":      21,
    "UCOND_T0_NZ":     22,
    "UCOND_T0_NEG":    23,
    "UCOND_T0_BIT0":   24,
    "UCOND_PROT_ALT":  25,
    "UCOND_PROT_ALT2": 26,
    "UCOND_REP_F3":    27,
    "UCOND_REP_CONT":  28,
    "UCOND_REP_STOP":  29,
    "UCOND_IRQ_PEND":  30,
    "UCOND_ALWAYS":    31,
}

EU_SELS = {
    "EU_EX":   0,
    "EU_D2":   1,
    "EU_SIDE": 2,
    "EU_X87":  3,
}

SZ_MODES = {
    "SZ_OPSZ": 0,
    "SZ_8":    1,
    "SZ_16":   2,
    "SZ_32":   3,
    "SZ_ASZ":  4,
    "SZ_SASZ": 5,
    "SZ_64":   6,
    "SZ_MAR":  7,
}

OPS = {
    "OP_NOP":           0x00,
    "OP_MOV":           0x01,
    "OP_ADD":           0x02,
    "OP_OR":            0x03,
    "OP_ADC":           0x04,
    "OP_SBB":           0x05,
    "OP_AND":           0x06,
    "OP_SUB":           0x07,
    "OP_XOR":           0x08,
    "OP_CMP":           0x09,
    "OP_MAR_ALU":       0x0A,
    "OP_TEST":          0x0B,
    "OP_INC":           0x0C,
    "OP_DEC":           0x0D,
    "OP_NOT":           0x0E,
    "OP_NEG":           0x0F,
    "OP_LEA":           0x10,
    "OP_MOVZX8":        0x11,
    "OP_MOVSX8":        0x12,
    "OP_MOVZX16":       0x13,
    "OP_MOVSX16":       0x14,
    "OP_CBW_CWDE":      0x15,
    "OP_CWD_CDQ":       0x16,
    "OP_BSWAP":         0x17,
    "OP_SETCC":         0x18,
    "OP_BT":            0x19,
    "OP_BTS":           0x1A,
    "OP_BTR":           0x1B,
    "OP_BTC":           0x1C,
    "OP_BSF":           0x1D,
    "OP_BSR":           0x1E,
    "OP_XADD_ALU":      0x1F,
    "OP_SHIFT_MAR":     0x20,
    "OP_SHL":           0x21,
    "OP_SHR":           0x22,
    "OP_SAR":           0x23,
    "OP_SHLD":          0x24,
    "OP_SHRD":          0x25,
    "OP_MUL":           0x26,
    "OP_IMUL":          0x27,
    "OP_DIV":           0x28,
    "OP_IDIV":          0x29,
    "OP_BCD":           0x2A,
    "OP_BOUND":         0x2B,
    "OP_CMPXCHG_STEP":  0x2C,
    "OP_JCC_REL":       0x2D,
    "OP_JMP_REL":       0x2E,
    "OP_JMP_NEAR_ABS":  0x2F,
    "OP_CALL_REL":      0x30,
    "OP_CALL_NEAR_ABS": 0x31,
    "OP_RET_NEAR":      0x32,
    "OP_LOOP":          0x33,
    "OP_FLAGS_CTL":     0x34,
    "OP_SEG_LOAD_RM":   0x35,
    "OP_DESC_OP":       0x36,
    "OP_PROT_QUERY":    0x37,
    "OP_DTBL_OP":       0x38,
    "OP_SYS_OP":        0x39,
    "OP_TASK_STEP":     0x3A,
    "OP_EVENT_OP":      0x3B,
    "OP_X87_DISPATCH":  0x3C,
    "OP_EA_CALC":       0x3D,  # Compute MAR effective address (or linear) into dst
    "OP_LEAVE":         0x3E,  # 1-uop LEAVE: load [SS:sasz(EBP)] -> EBP, sasz(ESP) = sasz(EBP) + osz
    "OP_BT_EA":         0x3F,  # Bit-string memory offset: dst = asz(EA + bit_word_disp(src_a, osz))
}

MEM_OPS = {
    "MEM_NONE":        0x0,
    "MEM_LOAD":        0x1,
    "MEM_LOAD_SEXT8":  0x2,
    "MEM_LOAD_ZEXT8":  0x3,
    "MEM_LOAD_SEXT16": 0x4,
    "MEM_LOAD_ZEXT16": 0x5,
    "MEM_STORE":       0x6,
    "MEM_RMW":         0x7,
    "MEM_PUSH":        0x8,
    "MEM_POP":         0x9,
    "MEM_LOAD_SYS":    0xA,
    "MEM_STORE_SYS":   0xB,
    "MEM_PROBE_W":     0xC,
    "MEM_IO_RD":       0xD,
    "MEM_IO_WR":       0xE,
}

ADDR_MODES = {
    "ADDR_EA":       0,
    "ADDR_STACK":    1,
    "ADDR_TMPA":     2,
    "ADDR_ESI":      3,
    "ADDR_EDI":      4,
    "ADDR_EBX_AL":   5,
    "ADDR_DESC_SEL": 6,
    "ADDR_IDT_VEC":  7,
}

SEC_OPS = {
    "SEC_NONE":        0,
    "SEC_PUSH":        1,
    "SEC_ST_EDI":      2,
    "SEC_DESC_ACC":    3,
    "SEC_ESP_ADD_IMM": 4,
    "SEC_TMPA_STEP":   5,
    "SEC_XCHG_REG":    6,
    "SEC_DEC_ECX":     7,
}

SEG_SELS = {
    "SEG_DEFAULT": 0,  # MAR effective segment (DS/SS + segment override)
    "SEG_ES":      1,
    "SEG_CS":      2,
    "SEG_SS":      3,
    "SEG_DS":      4,
    "SEG_MAR_SR":  5,  # Segment named by ModR/M reg or push/pop sreg opcode
    "SEG_TR":      6,
    "SEG_LINEAR":  7,  # Unsegmented flat linear address (GDT/IDT/LDT/page)
}

FLAG_CTLS = {
    "FLG_NONE":    0,
    "FLG_ARITH":   1,  # OSZAPC
    "FLG_INCDEC":  2,  # OSZAP (preserve CF)
    "FLG_LOGIC":   3,  # OSZP, CF=OF=0
    "FLG_SHIFT":   4,  # Shift/rotate count-gated flags
    "FLG_MUL":     5,  # CF=OF, others per 486 rule
    "FLG_BIT":     6,  # CF only (BT/BTS/BTR/BTC) or ZF+OSAPC (BSF/BSR)
    "FLG_SPECIAL": 7,  # Per-op custom flags (BCD, CMPXCHG, ProtQuery, FlagsCtl)
}

REGS = {
    "REG_NONE":     0,
    "REG_EAX":      1,
    "REG_ECX":      2,
    "REG_EDX":      3,
    "REG_EBX":      4,
    "REG_ESP":      5,
    "REG_EBP":      6,
    "REG_ESI":      7,
    "REG_EDI":      8,
    "REG_AH":       9,
    "REG_CH":       10,
    "REG_DH":       11,
    "REG_BH":       12,
    "REG_ZERO":     13,
    "REG_ONES":     14,
    "REG_MEM_VAL":  15,  # Value read by primary mem_op in this uop

    # Macro-alias registers resolved from MAR
    "REG_MAR_RM":   16,  # ModR/M r/m register
    "REG_MAR_REG":  17,  # ModR/M reg field
    "REG_MAR_OP":   18,  # Opcode[2:0] register
    "REG_MAR_ACC":  19,  # AL / AX / EAX
    "REG_MAR_SREG": 20,  # Segment register from ModR/M[5:3] or opcode

    # Microcode scratch temporaries (32-bit, zero-cost in EX)
    "REG_T0":       24,
    "REG_T1":       25,
    "REG_T2":       26,
    "REG_T3":       27,
    "REG_T4":       28,
    "REG_T5":       29,
    "REG_TMPA":     30,  # Scratch memory offset / linear address register
    "REG_TMP_SEL":  31,  # Scratch 16-bit selector register

    # Architectural segment selector registers (16-bit)
    "REG_ES":       32,
    "REG_CS":       33,
    "REG_SS":       34,
    "REG_DS":       35,
    "REG_FS":       36,
    "REG_GS":       37,
    "REG_TR":       38,
    "REG_LDTR":     39,

    # Special / immediate / IP / control sources & destinations
    "REG_IMM_MAR":   40,  # Decoded macro immediate (imm32)
    "REG_IMM_MAR2":  41,  # Secondary immediate (ENTER level / far selector / JMP seg)
    "REG_IMM_UOP":   42,  # Sign-extended 15-bit `imm15` from uop
    "REG_NEXT_EIP":  43,  # Fallthrough EIP (macro_eip + macro_len)
    "REG_MACRO_EIP": 44,  # Start EIP of current macro-instruction
    "REG_OSZ_BYTES": 45,  # 2 if osz==16 else 4 (or 1 if byte)
    "REG_ASZ_STRIDE":46,  # +/- (1,2,4) per DF and element width
    "REG_EIP":       47,
    "REG_EFLAGS":    48,
    "REG_CR0":       49,
    "REG_CR2":       50,
    "REG_CR3":       51,
    "REG_ERRCODE":   52,
    "REG_CPL":       53,
    "REG_DESC_LO":   54,  # Latched 64-bit descriptor low dword
    "REG_DESC_HI":   55,  # Latched 64-bit descriptor high dword
}

# Sub-operation constants carried in `imm15`
BCD_SUBOPS = {
    "BCD_DAA": 0,
    "BCD_DAS": 1,
    "BCD_AAA": 2,
    "BCD_AAS": 3,
    "BCD_AAM": 4,
    "BCD_AAD": 5,
}

LOOP_SUBOPS = {
    "LOOP_PLAIN": 0,
    "LOOP_Z":     1,
    "LOOP_NZ":    2,
    "LOOP_JCXZ":  3,
}

FLAGS_SUBOPS = {
    "FCTL_CLC":         0,
    "FCTL_STC":         1,
    "FCTL_CMC":         2,
    "FCTL_CLD":         3,
    "FCTL_STD":         4,
    "FCTL_CLI":         5,
    "FCTL_STI":         6,
    "FCTL_SAHF":        7,
    "FCTL_LAHF":        8,
    "FCTL_PUSHF_BUILD": 9,   # dst = architectural EFLAGS masked for PUSHF/PUSHFD (incl. V86 IOPL check)
    "FCTL_POPF_COMMIT": 10,  # commit src_a into EFLAGS with RM/PM/CPL0/IOPL/V86 rules
    "FCTL_IRET_COMMIT": 11,  # commit src_a into EFLAGS with IRET rules (NT/VM/IOPL/CPL)
}

DESC_SUBOPS = {
    "DESC_LATCH_LO":       0,  # DESC_LO <= src_a
    "DESC_LATCH_HI":       1,  # DESC_HI <= src_a
    "DESC_CHK_DATA":       2,  # Validate data/FS/GS/DS/ES selector in TMP_SEL + DESC_LO/HI (null ok -> PROT_ALT)
    "DESC_CHK_SS":         3,  # Validate SS selector + descriptor at CPL (or new CPL in T4)
    "DESC_CHK_CS_JMP":     4,  # Validate JMP FAR target (code seg vs gate/TSS -> PROT_ALT/ALT2)
    "DESC_CHK_CS_CALL":    5,  # Validate CALL FAR target (code seg vs gate/TSS -> PROT_ALT/ALT2)
    "DESC_CHK_CS_RET":     6,  # Validate RETF/IRET target CS (same-priv vs outer-priv -> PROT_ALT)
    "DESC_CHK_GATE_CS":    7,  # Validate call/int/trap gate target code segment (inter-priv -> PROT_ALT)
    "DESC_CHK_LDT":        8,  # Validate LLDT selector + LDT descriptor
    "DESC_CHK_LTR":        9,  # Validate LTR selector + available TSS descriptor
    "DESC_COMMIT_SEG":     10, # Commit validated DESC_LO/HI + TMP_SEL into seg `seg_sel`
    "DESC_COMMIT_NULL":    11, # Commit null selector into seg `seg_sel`
    "DESC_COMMIT_CS":      12, # Commit validated CS + new CPL (`imm15[5:4]` mode)
    "DESC_OUTER_CLEANUP":  13, # Clear DS/ES/FS/GS if DPL < CPL (RETF/IRET outer return)
    "DESC_GET_BASE":       14, # dst = base of `seg_sel` (or DESC_LO/HI if seg_sel==SEG_LINEAR)
    "DESC_GET_LIMIT":      15, # dst = byte-expanded limit of `seg_sel` (or DESC_LO/HI)
    "DESC_GET_AR":         16, # dst = access-rights word of `seg_sel`
    "DESC_CHK_IDT_GATE":   17, # Validate IDT gate in DESC_LO/HI (task gate -> PROT_ALT2, int/trap -> PROT_ALT)
    "DESC_LOAD_TSS_SS_SP": 18, # Compute TSS inner stack offset for new DPL into TMPA (sets T4=new_cpl, PROT_ALT=32b TSS)
}

QUERY_SUBOPS = {
    "QRY_LAR":  0,
    "QRY_LSL":  1,
    "QRY_VERR": 2,
    "QRY_VERW": 3,
    "QRY_ARPL": 4,
}

DTBL_SUBOPS = {
    "DTBL_LGDT":     0,  # Load GDTR from limit=src_a[15:0], base=src_b (masked 24b if osz16!)
    "DTBL_LIDT":     1,  # Load IDTR from limit=src_a[15:0], base=src_b (masked 24b if osz16!)
    "DTBL_SGDT_LIM": 2,  # dst = GDTR.limit
    "DTBL_SGDT_BAS": 3,  # dst = GDTR.base
    "DTBL_SIDT_LIM": 4,  # dst = IDTR.limit
    "DTBL_SIDT_BAS": 5,  # dst = IDTR.base
}

SYS_SUBOPS = {
    "SYS_MOV_FROM_CR":  0,
    "SYS_MOV_TO_CR":    1,
    "SYS_MOV_FROM_DR":  2,
    "SYS_MOV_TO_DR":    3,
    "SYS_MOV_FROM_TR":  4,
    "SYS_MOV_TO_TR":    5,
    "SYS_LMSW":         6,
    "SYS_SMSW":         7,
    "SYS_CLTS":         8,
    "SYS_INVLPG":       9,
    "SYS_INVD":         10,
    "SYS_WBINVD":       11,
    "SYS_HLT":          12,
    "SYS_INHIBIT_IRQ":  13,
    "SYS_IO_PERM_CHK":  14,  # Check IOPL + TSS I/O permission bitmap for port `src_a`, width `sz_mode`
    "SYS_WAIT_FPU":     15,  # FWAIT / WAIT (#NM if MP&TS, #MF if unmasked error & NE=1)
    "SYS_CPUID_EAX":    16,  # CPUID result EAX for leaf in src_a
    "SYS_CPUID_EBX":    17,  # CPUID result EBX for leaf in src_a
    "SYS_CPUID_ECX":    18,  # CPUID result ECX for leaf in src_a
    "SYS_CPUID_EDX":    19,  # CPUID result EDX for leaf in src_a
}

EVENT_SUBOPS = {
    "EVT_RAISE_UD":     0,
    "EVT_RAISE_GP0":    1,
    "EVT_RAISE_GP_SEL": 2,
    "EVT_RAISE_NP_SEL": 3,
    "EVT_RAISE_SS_SEL": 4,
    "EVT_RAISE_TS_SEL": 5,
    "EVT_RAISE_BR":     6,
    "EVT_RAISE_OF":     7,
    "EVT_RAISE_BP":     8,
    "EVT_SW_INT_PREP":  9,   # Load T0 = MAR.imm8 (or 3/4), mark software INT
    "EVT_SET_CPL":      10,
    "EVT_ENTER_VM86":   11,
    "EVT_EXIT_VM86":    12,
    "EVT_TASK_SWITCH":  13,  # Execute architectural 286/386 TSS switch (`imm15[5:4]` reason: JMP/CALL/IRET/INT)
    "EVT_LOADALL_NOP":  14,
}

X87_SUBOPS = {
    "X87_CMD":        0,  # Execute ESC MAR.fop (reg, or m16/m32 in src_a, m64 in T0:T1, m80 in T0:T1:T2)
    "X87_FNSTSW_AX":  1,  # DF E0: AX = status_word (#UD if MAR.modrm != 0xE0)
    "X87_PREP_STORE": 2,  # Check EM/TS & waiting #MF, format store payload into T0:T1:T2 (T3=1 if masked/ok, 0 if aborted)
    "X87_COMMIT_POP": 3,  # Pop ST(0) after FSTP/FISTP/FBSTP store succeeds
    "X87_FNSTCW":     4,  # dst = control_word (after EM/TS check)
    "X87_FLDCW":      5,  # control_word = src_a[15:0] (after EM/TS + waiting #MF check)
    "X87_FNSTSW_MEM": 6,  # dst = status_word (after EM/TS check, for DD /7)
    "X87_ENV_SAVE":   7,  # Execute FNSTENV / FNSAVE to [seg:EA] (with write-probe fault safety)
    "X87_ENV_LOAD":   8,  # Execute FLDENV / FRSTOR from [seg:EA] (with read fault safety)
    "X87_ST32":       9,  # 1-uop single-transfer FST/FSTP m32, FIST/FISTP m32/m16 (write-probe + convert + pop)
}

ALL_SUBOP_CONSTS: dict[str, int] = {}
for _tbl in (BCD_SUBOPS, LOOP_SUBOPS, FLAGS_SUBOPS, DESC_SUBOPS,
             QUERY_SUBOPS, DTBL_SUBOPS, SYS_SUBOPS, EVENT_SUBOPS, X87_SUBOPS):
    for _k, _v in _tbl.items():
        assert _k not in ALL_SUBOP_CONSTS, f"Duplicate subop {_k}"
        ALL_SUBOP_CONSTS[_k] = _v

# Group opcodes mapped into the compact 512-entry `dispatch_grp` table:
# `grp_addr = (grp_id << 4) | (modrm_is_mem << 3) | modrm_reg`
GROUP_OPCODES: list[tuple[int, int]] = [
    # (pfx_0f, opcode) -> grp_id 0..23
    (0, 0x80),  # 0: GRP1 Eb, Ib
    (0, 0x81),  # 1: GRP1 Ev, Iv
    (0, 0x82),  # 2: GRP1 Eb, Ib (alias in RM/PM, #UD? No, valid on 386/486!)
    (0, 0x83),  # 3: GRP1 Ev, sIb
    (0, 0x8F),  # 4: POP Ev (/0 only, /1../7 #UD)
    (0, 0xC0),  # 5: GRP2 Eb, Ib
    (0, 0xC1),  # 6: GRP2 Ev, Ib
    (0, 0xC6),  # 7: MOV Eb, Ib (/0 only, /1../7 #UD)
    (0, 0xC7),  # 8: MOV Ev, Iv (/0 only, /1../7 #UD)
    (0, 0xD0),  # 9: GRP2 Eb, 1
    (0, 0xD1),  # 10: GRP2 Ev, 1
    (0, 0xD2),  # 11: GRP2 Eb, CL
    (0, 0xD3),  # 12: GRP2 Ev, CL
    (0, 0xF6),  # 13: GRP3a Eb
    (0, 0xF7),  # 14: GRP3b Ev
    (0, 0xFE),  # 15: GRP4 Eb
    (0, 0xFF),  # 16: GRP5 Ev
    (1, 0x00),  # 17: GRP6 (SLDT/STR/LLDT/LTR/VERR/VERW)
    (1, 0x01),  # 18: GRP7 (SGDT/SIDT/LGDT/LIDT/SMSW/LMSW/INVLPG)
    (1, 0xBA),  # 19: GRP8 (BT/BTS/BTR/BTC Ev, Ib)
    (0, 0xD8),  # 20: ESC D8
    (0, 0xD9),  # 21: ESC D9
    (0, 0xDA),  # 22: ESC DA
    (0, 0xDB),  # 23: ESC DB
    (0, 0xDC),  # 24: ESC DC
    (0, 0xDD),  # 25: ESC DD
    (0, 0xDE),  # 26: ESC DE
    (0, 0xDF),  # 27: ESC DF
    (0, 0x8C),  # 28: MOV Ev/Mw, Sreg (/0..5 valid, /6..7 #UD)
    (0, 0x8E),  # 29: MOV Sreg, Ew (/0,/2..5 valid, /1=CS & /6..7 #UD)
]
assert len(GROUP_OPCODES) <= 32  # 32 * 16 = 512 entries = 4 M10Ks!

GROUP_MAP: dict[tuple[int, int], int] = {
    pair: idx for idx, pair in enumerate(GROUP_OPCODES)
}


@dataclass
class Uop:
    is_msrom: int = 0
    uop_end: int = 0
    flow_op: int = 0
    next_uaddr: int = 0
    ucond: int = 0
    eu_sel: int = 0
    sz_mode: int = 0
    op: int = 0
    mem_op: int = 0
    addr_mode: int = 0
    sec_op: int = 0
    seg_sel: int = 0
    flag_ctl: int = 0
    dst: int = 0
    src_a: int = 0
    src_b: int = 0
    imm15: int = 0

    def pack(self) -> int:
        val = 0
        for name, lsb, width in FIELDS:
            fv = getattr(self, name)
            if name == "imm15" and fv < 0:
                assert -16384 <= fv < 16384, f"imm15 out of signed 15b range: {fv}"
                fv &= 0x7FFF
            mask = (1 << width) - 1
            assert 0 <= fv <= mask, f"Field {name}={fv} exceeds {width} bits"
            val |= (fv & mask) << lsb
        return val

    @classmethod
    def unpack(cls, word: int) -> "Uop":
        kw = {}
        for name, lsb, width in FIELDS:
            kw[name] = (word >> lsb) & ((1 << width) - 1)
        return cls(**kw)


def pack_msrom_dispatch(uaddr_rm: int, uaddr_pm: int, uaddr_vm: int,
                        disp_flags: int = 0, disp_aux: int = 0) -> int:
    assert 0 <= uaddr_rm < 2048
    assert 0 <= uaddr_pm < 2048
    assert 0 <= uaddr_vm < 2048
    assert 0 <= disp_aux < 64
    assert 0 <= disp_flags < (1 << 40)
    return ((1 << 79) |
            ((disp_flags & ((1 << 40) - 1)) << 39) |
            ((disp_aux & 0x3F) << 33) |
            ((uaddr_rm & 0x7FF) << 22) |
            ((uaddr_pm & 0x7FF) << 11) |
            (uaddr_vm & 0x7FF))


def emit_c_header(out_path: Path) -> None:
    lines = [
        "/* Auto-generated by microcode/tools/isa.py — DO NOT EDIT. */",
        "#ifndef Z486_UOP_DEFS_H",
        "#define Z486_UOP_DEFS_H",
        "#include <stdint.h>",
        "",
        f"#define Z486_UOP_BITS {UOP_BITS}",
        "#define Z486_DISPATCH_OP_SIZE 1024",
        "#define Z486_DISPATCH_GRP_SIZE 512",
        "#define Z486_UCODE_ROM_SIZE 2048",
        "",
        f"#define DISP_FLAG_UD       0x{DISP_FLAG_UD:02x}u",
        f"#define DISP_FLAG_LOCK_OK  0x{DISP_FLAG_LOCK_OK:02x}u",
        f"#define DISP_FLAG_CPL0     0x{DISP_FLAG_CPL0:02x}u",
        f"#define DISP_FLAG_PM_ONLY  0x{DISP_FLAG_PM_ONLY:02x}u",
        f"#define DISP_FLAG_REP_STR  0x{DISP_FLAG_REP_STR:02x}u",
        f"#define DISP_FLAG_INHIBIT  0x{DISP_FLAG_INHIBIT:02x}u",
        "",
        "typedef struct {",
        "    uint64_t lo; /* bits [63:0] */",
        "    uint16_t hi; /* bits [79:64] */",
        "} z486_raw_uop_t;",
        "",
        "typedef struct {",
    ]
    for name, lsb, width in reversed(FIELDS):
        ctype = "uint16_t" if width > 8 else "uint8_t"
        lines.append(f"    {ctype} {name}; /* [{lsb + width - 1}:{lsb}] ({width}b) */")
    lines += [
        "} z486_uop_t;",
        "",
        "static inline z486_uop_t z486_unpack_uop(z486_raw_uop_t r) {",
        "    __uint128_t w = ((__uint128_t)r.hi << 64) | r.lo;",
        "    z486_uop_t u;",
    ]
    for name, lsb, width in FIELDS:
        ctype = "uint16_t" if width > 8 else "uint8_t"
        mask = (1 << width) - 1
        lines.append(f"    u.{name} = ({ctype})((w >> {lsb}) & 0x{mask:X}u);")
    lines += [
        "    return u;",
        "}",
        "",
        "static inline int16_t z486_sext15(uint16_t v) {",
        "    return (v & 0x4000u) ? (int16_t)(v | 0x8000u) : (int16_t)(v & 0x3FFFu);",
        "}",
        "",
    ]

    def emit_enum(ename: str, mapping: dict[str, int]) -> None:
        lines.append(f"enum {ename} {{")
        for k, v in mapping.items():
            lines.append(f"    {k} = {v},")
        lines.append("};")
        lines.append("")

    emit_enum("z486_flow_op", FLOW_OPS)
    emit_enum("z486_ucond", UCONDS)
    emit_enum("z486_eu_sel", EU_SELS)
    emit_enum("z486_sz_mode", SZ_MODES)
    emit_enum("z486_op", OPS)
    emit_enum("z486_mem_op", MEM_OPS)
    emit_enum("z486_addr_mode", ADDR_MODES)
    emit_enum("z486_sec_op", SEC_OPS)
    emit_enum("z486_seg_sel", SEG_SELS)
    emit_enum("z486_flag_ctl", FLAG_CTLS)
    emit_enum("z486_reg", REGS)
    emit_enum("z486_subop", ALL_SUBOP_CONSTS)

    lines.append("static inline int z486_lookup_group_id(int pfx_0f, uint8_t opcode) {")
    lines.append("    switch ((pfx_0f << 8) | opcode) {")
    for (p0f, op), gid in GROUP_MAP.items():
        lines.append(f"        case 0x{(p0f << 8) | op:03X}: return {gid};")
    lines.append("        default: return -1;")
    lines.append("    }")
    lines.append("}")
    lines.append("")
    lines.append("#endif /* Z486_UOP_DEFS_H */")
    out_path.write_text("\n".join(lines) + "\n")


def emit_sv_header(out_path: Path) -> None:
    lines = [
        "// Auto-generated by microcode/tools/isa.py — DO NOT EDIT.",
        "`ifndef Z486_UOP_DEFS_SVH",
        "`define Z486_UOP_DEFS_SVH",
        "",
        f"localparam int Z486_UOP_BITS = {UOP_BITS};",
        "localparam int Z486_DISPATCH_OP_SIZE = 1024;",
        "localparam int Z486_DISPATCH_GRP_SIZE = 512;",
        "localparam int Z486_UCODE_ROM_SIZE = 2048;",
        "",
        "typedef struct packed {",
    ]
    for name, lsb, width in reversed(FIELDS):
        if width == 1:
            lines.append(f"    logic        {name}; // [{lsb}]")
        else:
            lines.append(f"    logic [{width-1:2d}:0] {name}; // [{lsb+width-1}:{lsb}]")
    lines += [
        "} z486_uop_t;",
        "",
    ]

    def emit_sv_params(width: int, mapping: dict[str, int]) -> None:
        for k, v in mapping.items():
            lines.append(f"localparam logic [{width-1}:0] {k} = {width}'d{v};")
        lines.append("")

    emit_sv_params(2, FLOW_OPS)
    emit_sv_params(5, UCONDS)
    emit_sv_params(2, EU_SELS)
    emit_sv_params(3, SZ_MODES)
    emit_sv_params(6, OPS)
    emit_sv_params(4, MEM_OPS)
    emit_sv_params(3, ADDR_MODES)
    emit_sv_params(3, SEC_OPS)
    emit_sv_params(3, SEG_SELS)
    emit_sv_params(3, FLAG_CTLS)
    emit_sv_params(6, REGS)
    emit_sv_params(15, ALL_SUBOP_CONSTS)

    lines.append("`endif // Z486_UOP_DEFS_SVH")
    out_path.write_text("\n".join(lines) + "\n")


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--c-out", type=Path, required=True)
    ap.add_argument("--sv-out", type=Path, required=True)
    args = ap.parse_args()
    args.c_out.parent.mkdir(parents=True, exist_ok=True)
    args.sv_out.parent.mkdir(parents=True, exist_ok=True)
    emit_c_header(args.c_out)
    emit_sv_header(args.sv_out)
