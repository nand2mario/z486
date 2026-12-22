#!/usr/bin/env python3
"""
Generate z486_prot_pm_rom.svh: compact M10K-ROM microprogram for z486_prot_pm.
Exact 1-to-1 clean-room translation of protected-mode / V86 / descriptor / gate /
Table 9-5 fault escalation / 286 & 386 TSS task switch logic.
"""
from __future__ import annotations
from pathlib import Path

# ---------------------------------------------------------------------------
# Architectural constants (must match z486_types.svh / uop_defs.svh)
# ---------------------------------------------------------------------------
EFL_BIT_ZF = 6
EFL_BIT_TF = 8
EFL_BIT_IF = 9
EFL_BIT_NT = 14
EFL_BIT_RF = 16
EFL_BIT_VM = 17
EFL_486_MASK = 0x00277FD5
EFL_FIXED = 0x00000002

ZSEG_ES, ZSEG_CS, ZSEG_SS, ZSEG_DS, ZSEG_FS, ZSEG_GS, ZSEG_TR, ZSEG_LDTR = range(8)

OP_FLAGS_CTL = 52
OP_DESC_OP = 54
OP_PROT_QUERY = 55
OP_SYS_OP = 57
OP_EVENT_OP = 59

FCTL_IRET_COMMIT = 11
SYS_IO_PERM_CHK = 14
EVT_SW_INT_PREP = 9

QRY_LAR, QRY_LSL, QRY_VERR, QRY_VERW, QRY_ARPL = 0, 1, 2, 3, 4

DESC_CHK_DATA = 2
DESC_CHK_SS = 3
DESC_CHK_CS_JMP = 4
DESC_CHK_CS_CALL = 5
DESC_CHK_CS_RET = 6
DESC_CHK_LDT = 8
DESC_CHK_LTR = 9
DESC_COMMIT_SEG = 10
DESC_COMMIT_NULL = 11
DESC_COMMIT_CS = 12

REG_ES = 32
REG_LDTR = 39

# Segment writeback modes (matches z486_prot_pm.sv)
WSM_DATA = 0
WSM_CS   = 1
WSM_BSY  = 2
WSM_NULL = 5
WSM_RM   = 6
WSM_V86  = 7

# PSEQ modes
PSEQ_CALL_FAR = 0
PSEQ_CG_MORE  = 1
PSEQ_IDT_SAME = 2
PSEQ_IDT_PRIV = 3
PSEQ_IDT_VM   = 4
PSEQ_TSW_ERR  = 5

# ---------------------------------------------------------------------------
# Micro-ISA encoding (32-bit instructions)
# ---------------------------------------------------------------------------
# Opcodes [31:28]
OPC_ALU_R  = 0x0
OPC_ALU_I  = 0x1
OPC_LI     = 0x2
OPC_BR     = 0x3
OPC_BBIT   = 0x4
OPC_RD_SYS = 0x5
OPC_WR_SYS = 0x6
OPC_MEM    = 0x7

# ALU_R / ALU_I sub-ops [27:24]
ALU_ADD       = 0
ALU_SUB       = 1
ALU_AND       = 2
ALU_OR        = 3
ALU_XOR       = 4
ALU_SHL       = 5
ALU_SHR       = 6
ALU_ANDN      = 7
ALU_EQ        = 8
ALU_LTU       = 9
ALU_GTU       = 10
# ALU_R only [11..15]
ALU_DESC_BASE = 11
ALU_DESC_LIM  = 12
ALU_LD_IDX    = 13
ALU_ST_IDX    = 14
ALU_MERGE16   = 15
# ALU_I only [11..14]
ALU_BIT_TST   = 11
ALU_ZEXT16    = 12
ALU_MASK_SEL  = 13
ALU_OR_HI10   = 14

# BR cond [27:25]
BR_JMP     = 0
BR_CALL    = 1
BR_RET     = 2
BR_BEQ     = 3
BR_BNE     = 4
BR_BLTU    = 5
BR_BGEU    = 6
BR_CLR_JMP = 7

# RD_SYS ids [27:23]
SYS_GPR       = 0
SYS_SEG_SEL   = 1
SYS_SEG_BASE  = 2
SYS_SEG_LIM   = 3
SYS_SEG_FLAGS = 4
SYS_INFO      = 5   # [0]=pe,[1]=vm,[3:2]=cpl,[4]=osz32,[7:5]=mar_sreg,[11:8]=insn_len,[13:12]=sw_int_kind
SYS_EFLAGS    = 6
SYS_EIP       = 7
SYS_MACRO_EIP = 8
SYS_GDTR_BASE = 9
SYS_GDTR_LIM  = 10
SYS_IDTR_BASE = 11
SYS_IDTR_LIM  = 12
SYS_DESC_LO   = 13
SYS_DESC_HI   = 14
SYS_DESC_LIN  = 15
SYS_T4        = 16
SYS_T5        = 17
SYS_SRC_A     = 18
SYS_SRC_B     = 19
SYS_UOP_OP    = 20
SYS_UOP_SUB   = 21
SYS_UOP_DST   = 22
SYS_UOP_BYTES = 23
SYS_EXC_META  = 24  # [7:0]=vec,[8]=herr,[9]=is_trap,[31:16]=err
SYS_IRQ_VEC   = 25
SYS_MEM_FLT   = 26  # [7:0]=fvec,[8]=fault,[9]=fherr,[31:16]=ferr
SYS_CPL       = 27  # {30'd0, cpl_in}

# WR_SYS ids [27:24]
WR_CPL           = 0
WR_EIP           = 1
WR_EFLAGS        = 2
WR_CR3           = 3   # imm[0]=tlb_flush
WR_GPR           = 4   # rt==0 ? imm[2:0] : B[2:0]
WR_TMPA          = 5
WR_T4            = 6
WR_PROT          = 7   # imm[0]=alt, imm[1]=alt2
WR_RES           = 8   # imm[0]=suppress_wb
WR_STROBE        = 9   # [0]=cr0_ts,[1]=dr6_or,[2]=dr7_clr,[3]=rollback,[4]=set_faulted_en,[5]=faulted_val
WR_EXC_FIRE      = 10  # A=vec, B=err
WR_STAGE_DESC    = 11  # A=dlo, B=dhi
WR_SEG           = 12  # A=sel, idx=(rt==0?imm[2:0]:B[2:0]), mode=imm[5:3]
WR_SEG_NULL_MASK = 13  # rs==0 ? imm[5:0] : A[5:0]
WR_DONE          = 14  # [0]=branched,[1]=halted,[2]=triple_fault
WR_MEM_CFG       = 15  # A[0]=sup, B[3:0]=bytes

# ---------------------------------------------------------------------------
# Named RF registers (R0=0, R1=R_MRD, R2..R63=scratch, R64..R127=indexed array)
#   R64..R95  : cg_params[0..31]  (idx 0..31)
#   R96..R103 : tsw_gprs[0..7]    (idx 32..39)
#   R104..R109: tsw_n_sel[0..5]   (idx 40..45)
# ---------------------------------------------------------------------------
R0 = 0
R_MRD = 1
_REG_NAMES = [
    "R_FLT_VEC", "R_FLT_HERR", "R_FLT_ERR", "R_FLT_DEPTH", "R_FIRST_FLT",
    "R_TSW_COMM",
    "R_CUR_DLO", "R_CUR_DHI", "R_CUR_DLIN",
    "R_CD_LO", "R_CD_HI", "R_CD_LIN",
    "R_SUB_SEL", "R_SUB_EXT", "R_SUB_LIMV",
    "R_PSEQ_USE_TSS", "R_PSEQ_SP", "R_PSEQ_WB", "R_PSEQ_SUP",
    "R_PSEQ_MODE", "R_PSEQ_PEFL", "R_PSEQ_CNT", "R_PSEQ_IDX",
    "R_TSS_CPL", "R_TSS_EXT", "R_TSS_SP", "R_TSS_SS", "R_TSS_DLO", "R_TSS_DHI", "R_TSS_OUT_ESP",
    "R_V_VEC", "R_V_KIND", "R_V_HERR", "R_V_ERR", "R_V_SEIP",
    "R_V_EXT", "R_V_GATE32", "R_V_INTG", "R_V_FROM_VM",
    "R_CG_SEL", "R_CG_OFF", "R_CG_PCNT", "R_CG_32",
    "R_OUT_ESP", "R_NEXT_EIP", "R_OSZ32", "R_IS_IRET",
    "R_TSW_REASON", "R_TSW_EXT", "R_TSW_PERR", "R_TSW_NEW32",
    "R_TSW_OLD_DLIN", "R_TSW_NEFL", "R_TSW_NLDT", "R_TSW_NTRAP",
    "R_K",
    "R_T0", "R_T1", "R_T2", "R_T3", "R_T4", "R_T5",
]
# Wait: check count <= 62 (R2..R63 = 62 regs!)
assert len(_REG_NAMES) <= 62, f"Too many scalar regs: {len(_REG_NAMES)}"
for _i, _name in enumerate(_REG_NAMES, start=2):
    globals()[_name] = _i
R_CG_PIDX = R_K
R_TSW_STEP = R_K


class Asm:
    def __init__(self) -> None:
        self.words: list[int] = []
        self.labels: dict[str, int] = {}
        self.fixups: list[tuple[int, str]] = []

    def label(self, name: str) -> None:
        assert name not in self.labels, f"Duplicate label {name}"
        self.labels[name] = len(self.words)

    def emit(self, w: int) -> None:
        self.words.append(w & 0xFFFFFFFF)

    def alu_r(self, sub: int, rd: int, rs: int, rt: int) -> None:
        self.emit((OPC_ALU_R << 28) | (sub << 24) | (rd << 17) | (rs << 10) | (rt << 3))

    def alu_i(self, sub: int, rd: int, rs: int, imm10: int) -> None:
        assert 0 <= imm10 < 1024, f"imm10 out of range: {imm10}"
        self.emit((OPC_ALU_I << 28) | (sub << 24) | (rd << 17) | (rs << 10) | imm10)

    def mov(self, rd: int, rs: int) -> None:
        self.alu_r(ALU_OR, rd, rs, R0)

    def add(self, rd: int, rs: int, rt: int) -> None: self.alu_r(ALU_ADD, rd, rs, rt)
    def sub(self, rd: int, rs: int, rt: int) -> None: self.alu_r(ALU_SUB, rd, rs, rt)
    def band(self, rd: int, rs: int, rt: int) -> None: self.alu_r(ALU_AND, rd, rs, rt)
    def bor(self, rd: int, rs: int, rt: int) -> None: self.alu_r(ALU_OR, rd, rs, rt)
    def bxor(self, rd: int, rs: int, rt: int) -> None: self.alu_r(ALU_XOR, rd, rs, rt)
    def shl(self, rd: int, rs: int, rt: int) -> None: self.alu_r(ALU_SHL, rd, rs, rt)
    def shr(self, rd: int, rs: int, rt: int) -> None: self.alu_r(ALU_SHR, rd, rs, rt)
    def andn(self, rd: int, rs: int, rt: int) -> None: self.alu_r(ALU_ANDN, rd, rs, rt)
    def eq(self, rd: int, rs: int, rt: int) -> None: self.alu_r(ALU_EQ, rd, rs, rt)
    def ltu(self, rd: int, rs: int, rt: int) -> None: self.alu_r(ALU_LTU, rd, rs, rt)
    def gtu(self, rd: int, rs: int, rt: int) -> None: self.alu_r(ALU_GTU, rd, rs, rt)
    def desc_base(self, rd: int, rlo: int, rhi: int) -> None: self.alu_r(ALU_DESC_BASE, rd, rlo, rhi)
    def desc_lim(self, rd: int, rlo: int, rhi: int) -> None: self.alu_r(ALU_DESC_LIM, rd, rlo, rhi)
    def ld_idx(self, rd: int, ridx: int) -> None: self.alu_r(ALU_LD_IDX, rd, ridx, R0)
    def st_idx(self, ridx: int, rval: int) -> None: self.alu_r(ALU_ST_IDX, R0, ridx, rval)
    def merge16(self, rd: int, rhi: int, rlo: int) -> None: self.alu_r(ALU_MERGE16, rd, rhi, rlo)

    def addi(self, rd: int, rs: int, imm: int) -> None: self.alu_i(ALU_ADD, rd, rs, imm)
    def subi(self, rd: int, rs: int, imm: int) -> None: self.alu_i(ALU_SUB, rd, rs, imm)
    def andi(self, rd: int, rs: int, imm: int) -> None: self.alu_i(ALU_AND, rd, rs, imm)
    def ori(self, rd: int, rs: int, imm: int) -> None: self.alu_i(ALU_OR, rd, rs, imm)
    def shli(self, rd: int, rs: int, imm: int) -> None: self.alu_i(ALU_SHL, rd, rs, imm)
    def shri(self, rd: int, rs: int, imm: int) -> None: self.alu_i(ALU_SHR, rd, rs, imm)
    def andni(self, rd: int, rs: int, imm: int) -> None: self.alu_i(ALU_ANDN, rd, rs, imm)
    def bit_tst(self, rd: int, rs: int, bit: int) -> None: self.alu_i(ALU_BIT_TST, rd, rs, bit)
    def zext16(self, rd: int, rs: int) -> None: self.alu_i(ALU_ZEXT16, rd, rs, 0)
    def mask_sel(self, rd: int, rs: int) -> None: self.alu_i(ALU_MASK_SEL, rd, rs, 0)

    def li(self, rd: int, val: int) -> None:
        val &= 0xFFFFFFFF
        lo = val & 0xFFFF
        hi = (val >> 16) & 0xFFFF
        if hi == 0:
            self.emit((OPC_LI << 28) | (0 << 26) | (rd << 16) | lo)
        elif lo == 0:
            self.emit((OPC_LI << 28) | (1 << 26) | (rd << 16) | hi)
        else:
            self.emit((OPC_LI << 28) | (0 << 26) | (rd << 16) | lo)
            self.emit((OPC_LI << 28) | (2 << 26) | (rd << 16) | hi)

    def _br(self, cond: int, rs: int, rt: int, target: str) -> None:
        self.fixups.append((len(self.words), target))
        self.emit((OPC_BR << 28) | (cond << 25) | (rs << 18) | (rt << 11))

    def jmp(self, target: str) -> None: self._br(BR_JMP, R0, R0, target)
    def call(self, target: str) -> None: self._br(BR_CALL, R0, R0, target)
    def ret(self) -> None: self.emit((OPC_BR << 28) | (BR_RET << 25))
    def clr_jmp(self, target: str) -> None: self._br(BR_CLR_JMP, R0, R0, target)
    def beq(self, rs: int, rt: int, target: str) -> None: self._br(BR_BEQ, rs, rt, target)
    def bne(self, rs: int, rt: int, target: str) -> None: self._br(BR_BNE, rs, rt, target)
    def bltu(self, rs: int, rt: int, target: str) -> None: self._br(BR_BLTU, rs, rt, target)
    def bgeu(self, rs: int, rt: int, target: str) -> None: self._br(BR_BGEU, rs, rt, target)
    def bz(self, rs: int, target: str) -> None: self.beq(rs, R0, target)
    def bnz(self, rs: int, target: str) -> None: self.bne(rs, R0, target)

    def bbit1(self, rs: int, bit: int, target: str) -> None:
        self.fixups.append((len(self.words), target))
        self.emit((OPC_BBIT << 28) | (0 << 27) | (bit << 22) | (rs << 15))

    def bbit0(self, rs: int, bit: int, target: str) -> None:
        self.fixups.append((len(self.words), target))
        self.emit((OPC_BBIT << 28) | (1 << 27) | (bit << 22) | (rs << 15))

    def rd_sys(self, sys_id: int, rd: int, rs: int = R0, use_imm: int = 0, imm3: int = 0) -> None:
        self.emit((OPC_RD_SYS << 28) | (sys_id << 23) | (rd << 16) | (rs << 9) | (use_imm << 8) | imm3)

    def wr_sys(self, wr_id: int, rs: int = R0, rt: int = R0, imm10: int = 0) -> None:
        assert 0 <= imm10 < 1024
        self.emit((OPC_WR_SYS << 28) | (wr_id << 24) | (rs << 17) | (rt << 10) | imm10)

    def mem_op(self, is_wr: int, use_cfg: int, sup: int, lin: int, auto_flt: int,
               seg: int, nbytes: int, r_off: int, r_wdata: int = R0) -> None:
        self.emit(
            (OPC_MEM << 28) | (is_wr << 27) | (use_cfg << 26) | (sup << 25) |
            (lin << 24) | (auto_flt << 23) | (seg << 20) | (nbytes << 16) |
            (r_off << 9) | (r_wdata << 2)
        )

    # Convenience high-level macros
    def beqi(self, rs: int, imm: int, target: str, tmp: int = R_T5) -> None:
        assert rs != tmp, "beqi rs aliases tmp"
        self.li(tmp, imm)
        self.beq(rs, tmp, target)

    def bnei(self, rs: int, imm: int, target: str, tmp: int = R_T5) -> None:
        assert rs != tmp, "bnei rs aliases tmp"
        self.li(tmp, imm)
        self.bne(rs, tmp, target)

    def bltui(self, rs: int, imm: int, target: str, tmp: int = R_T5) -> None:
        assert rs != tmp, "bltui rs aliases tmp"
        self.li(tmp, imm)
        self.bltu(rs, tmp, target)

    def bgeui(self, rs: int, imm: int, target: str, tmp: int = R_T5) -> None:
        assert rs != tmp, "bgeui rs aliases tmp"
        self.li(tmp, imm)
        self.bgeu(rs, tmp, target)

    def fault_imm(self, vec: int, herr: int, err_r: int = R0) -> None:
        if herr == 1 and err_r == R0 and vec == 13:
            self.clr_jmp("flt_gp0")
        elif herr == 1 and err_r == R_T3 and vec == 13:
            self.clr_jmp("flt_gp_t3")
        elif herr == 1 and err_r == R_T3 and vec == 11:
            self.clr_jmp("flt_np_t3")
        elif herr == 1 and err_r == R_T3 and vec == 12:
            self.clr_jmp("flt_ss_t3")
        elif herr == 1 and err_r == R_T3 and vec == 10:
            self.clr_jmp("flt_ts_t3")
        else:
            self.li(R_FLT_VEC, vec)
            self.li(R_FLT_HERR, herr)
            self.mov(R_FLT_ERR, err_r)
            self.clr_jmp("fault_handle")

    def fault_reg(self, r_vec: int, herr: int, err_r: int) -> None:
        self.mov(R_FLT_VEC, r_vec)
        self.li(R_FLT_HERR, herr)
        self.mov(R_FLT_ERR, err_r)
        self.clr_jmp("fault_handle")

    def wb_seg_imm(self, sidx: int, mode: int, r_sel: int) -> None:
        self.wr_sys(WR_SEG, r_sel, R0, (mode << 3) | sidx)

    def wb_seg_reg(self, r_sidx: int, mode: int, r_sel: int) -> None:
        self.wr_sys(WR_SEG, r_sel, r_sidx, (mode << 3))

    def wb_done(self, branched: int = 0, halted: int = 0, triple: int = 0) -> None:
        self.wr_sys(WR_DONE, R0, R0, branched | (halted << 1) | (triple << 2))

    def rd_cpl(self, rd: int) -> None:
        self.rd_sys(SYS_CPL, rd)

    def rd_seg_imm(self, sys_id: int, rd: int, sidx: int) -> None:
        self.rd_sys(sys_id, rd, R0, use_imm=1, imm3=sidx)

    def rd_gpr_imm(self, rd: int, gidx: int) -> None:
        self.rd_sys(SYS_GPR, rd, R0, use_imm=1, imm3=gidx)

    def resolve(self) -> list[int]:
        out = list(self.words)
        for pc, name in self.fixups:
            assert name in self.labels, f"Undefined label: {name}"
            tgt = self.labels[name]
            assert tgt < 2048, f"ROM target {tgt} exceeds 11-bit PC space"
            out[pc] |= tgt
        return out


def build_program() -> list[int]:
    a = Asm()

    # Fixed entry vector table (PC 0..3)
    a.jmp("entry_uop")        # PC 0
    a.jmp("entry_exc")        # PC 1
    a.jmp("entry_irq")        # PC 2
    a.jmp("entry_mem_fault")  # PC 3

    # =========================================================================
    # Hardware auto-fault trap entry (from MEM_OP with auto_flt=1)
    # =========================================================================
    a.label("entry_mem_fault")
    a.rd_sys(SYS_MEM_FLT, R_T0)
    a.andi(R_FLT_VEC, R_T0, 0xFF)
    a.bit_tst(R_FLT_HERR, R_T0, 9)
    a.shri(R_FLT_ERR, R_T0, 16)
    a.jmp("fault_handle")

    # =========================================================================
    # ENTRY_EXC
    # =========================================================================
    a.label("entry_exc")
    a.mov(R_TSW_COMM, R0)
    a.rd_sys(SYS_EXC_META, R_T0)
    a.andi(R_V_VEC, R_T0, 0xFF)
    a.bit_tst(R_V_HERR, R_T0, 8)
    a.shri(R_V_ERR, R_T0, 16)
    a.mov(R_FIRST_FLT, R_V_VEC)
    a.li(R_FLT_DEPTH, 1)
    a.li(R_V_KIND, 1)
    a.bbit1(R_T0, 9, "exc_is_trap_lbl")
    # Not a trap: faulted_out=1, rollback ptrs, wb_eip=macro_eip, v_saved_eip=macro_eip
    a.wr_sys(WR_STROBE, R0, R0, (1 << 5) | (1 << 4) | (1 << 3))
    a.rd_sys(SYS_MACRO_EIP, R_V_SEIP)
    a.wr_sys(WR_EIP, R_V_SEIP)
    a.jmp("vec_start")
    a.label("exc_is_trap_lbl")
    a.wr_sys(WR_STROBE, R0, R0, (1 << 4))  # faulted_out=0
    a.rd_sys(SYS_EIP, R_V_SEIP)
    a.jmp("vec_start")

    # =========================================================================
    # ENTRY_IRQ
    # =========================================================================
    a.label("entry_irq")
    a.mov(R_FLT_DEPTH, R0)
    a.mov(R_TSW_COMM, R0)
    a.wr_sys(WR_STROBE, R0, R0, (1 << 4))  # faulted_out=0
    a.rd_sys(SYS_IRQ_VEC, R_V_VEC)
    a.mov(R_V_KIND, R0)
    a.mov(R_V_HERR, R0)
    a.mov(R_V_ERR, R0)
    a.rd_sys(SYS_EIP, R_V_SEIP)
    a.jmp("vec_start")

    # =========================================================================
    # ENTRY_UOP
    # =========================================================================
    a.label("entry_uop")
    a.mov(R_FLT_DEPTH, R0)
    a.mov(R_TSW_COMM, R0)
    a.mov(R_IS_IRET, R0)
    a.wr_sys(WR_STROBE, R0, R0, (1 << 4))       # faulted_out=0
    a.wr_sys(WR_RES, R0, R0, 1)                 # res_out=0, suppress_wb=1
    a.rd_sys(SYS_INFO, R_T0)
    a.bit_tst(R_OSZ32, R_T0, 4)
    a.shri(R_T1, R_T0, 8)
    a.andi(R_T1, R_T1, 0xF)                     # insn_len
    a.rd_sys(SYS_MACRO_EIP, R_T2)
    a.add(R_NEXT_EIP, R_T2, R_T1)

    a.rd_sys(SYS_UOP_OP, R_T0)
    a.rd_sys(SYS_UOP_SUB, R_T1)
    a.beqi(R_T0, OP_EVENT_OP, "uop_event")
    a.beqi(R_T0, OP_FLAGS_CTL, "uop_iret")
    a.beqi(R_T0, OP_SYS_OP, "uop_iopm")
    a.beqi(R_T0, OP_PROT_QUERY, "uop_qry")
    a.beqi(R_T0, OP_DESC_OP, "uop_desc")
    a.wb_done()

    # --- EVT_SW_INT_PREP ---
    a.label("uop_event")
    a.bnei(R_T1, EVT_SW_INT_PREP, "done_plain")
    a.rd_sys(SYS_SRC_A, R_T2)
    a.andi(R_V_VEC, R_T2, 0xFF)
    a.rd_sys(SYS_INFO, R_T2)
    a.shri(R_V_KIND, R_T2, 12)
    a.andi(R_V_KIND, R_V_KIND, 3)
    a.mov(R_V_HERR, R0)
    a.mov(R_V_ERR, R0)
    a.mov(R_V_SEIP, R_NEXT_EIP)
    # if (!CS.db || (pe && vm)) v_saved_eip = zext16(v_saved_eip)
    a.rd_seg_imm(SYS_SEG_FLAGS, R_T3, ZSEG_CS)
    a.bbit0(R_T3, 7, "swi_mask16")
    a.bbit0(R_T2, 0, "vec_start")  # !pe -> keep
    a.bbit0(R_T2, 1, "vec_start")  # !vm -> keep
    a.label("swi_mask16")
    a.zext16(R_V_SEIP, R_V_SEIP)
    a.jmp("vec_start")

    a.label("done_plain")
    a.wb_done()

    # --- FCTL_IRET_COMMIT (Protected-Mode IRET) ---
    a.label("uop_iret")
    a.bnei(R_T1, FCTL_IRET_COMMIT, "done_plain")
    a.li(R_IS_IRET, 1)
    a.rd_sys(SYS_EFLAGS, R_T2)
    a.bbit1(R_T2, EFL_BIT_NT, "iret_nt")
    # Pop EIP, CS, EFLAGS from SS:ESP (offset +0, +w, +2w)
    a.mov(R_K, R0)
    a.label("iret_stk_loop")
    a.li(R_T3, 2)
    a.bz(R_OSZ32, "iret_stk_sz_ok")
    a.li(R_T3, 4)
    a.label("iret_stk_sz_ok")
    # off = ss_off(ESP + K * sz)
    a.mov(R_T0, R_K)
    a.shli(R_T0, R_T0, 1)
    a.bz(R_OSZ32, "iret_stk_sh_ok")
    a.shli(R_T0, R_T0, 1)
    a.label("iret_stk_sh_ok")
    a.rd_gpr_imm(R_T1, 4)
    a.add(R_T0, R_T1, R_T0)
    a.rd_seg_imm(SYS_SEG_FLAGS, R_T2, ZSEG_SS)
    a.bbit1(R_T2, 7, "iret_stk_off_ok")
    a.zext16(R_T0, R_T0)
    a.label("iret_stk_off_ok")
    a.wr_sys(WR_MEM_CFG, R0, R_T3)  # sup=0, bytes=2/4
    a.mem_op(0, 1, 0, 0, 1, ZSEG_SS, 0, R_T0)
    a.bz(R_K, "iret_got0")
    a.beqi(R_K, 1, "iret_got1")
    a.mov(R_TSW_NEFL, R_MRD)
    # Check V86 return: osz32 && cpl==0 && new_efl[VM]
    a.bz(R_OSZ32, "iret_pm_cs")
    a.rd_cpl(R_T0)
    a.bnz(R_T0, "iret_pm_cs")
    a.bbit1(R_MRD, EFL_BIT_VM, "iret_v86_start")
    a.label("iret_pm_cs")
    a.mask_sel(R_T0, R_CG_SEL)
    a.bnz(R_T0, "iret_cs_nonnull")
    a.fault_imm(13, 1, R0)
    a.label("iret_cs_nonnull")
    a.andi(R_T1, R_CG_SEL, 3)
    a.rd_cpl(R_T2)
    a.bgeu(R_T1, R_T2, "iret_cs_rpl_ok")
    a.fault_imm(13, 1, R_T0)
    a.label("iret_cs_rpl_ok")
    a.mov(R_SUB_SEL, R_CG_SEL)
    a.mov(R_SUB_EXT, R0)
    a.li(R_SUB_LIMV, 13)
    a.call("sub_read_desc")
    a.jmp("iret_cs_chk")

    a.label("iret_got0")
    a.mov(R_CG_OFF, R_MRD)
    a.addi(R_K, R_K, 1)
    a.jmp("iret_stk_loop")
    a.label("iret_got1")
    a.zext16(R_CG_SEL, R_MRD)
    a.li(R_T0, 41)  # tsw_n_sel[1] = CS
    a.st_idx(R_T0, R_CG_SEL)
    a.addi(R_K, R_K, 1)
    a.jmp("iret_stk_loop")

    # IRET to V86 (pop ESP, SS, ES, DS, FS, GS at indices 3..8, 4B each)
    a.label("iret_v86_start")
    a.li(R_K, 3)
    a.label("iret_v86_loop")
    a.shli(R_T0, R_K, 2)
    a.rd_gpr_imm(R_T1, 4)
    a.add(R_T0, R_T1, R_T0)
    a.rd_seg_imm(SYS_SEG_FLAGS, R_T2, ZSEG_SS)
    a.bbit1(R_T2, 7, "iret_v86_off_ok")
    a.zext16(R_T0, R_T0)
    a.label("iret_v86_off_ok")
    a.mem_op(0, 0, 0, 0, 1, ZSEG_SS, 4, R_T0)
    a.beqi(R_K, 3, "iret_v86_s3")
    a.zext16(R_T1, R_MRD)
    # map K: 4->SS(2), 5->ES(0), 6->DS(3), 7->FS(4), 8->GS(5)
    a.beqi(R_K, 4, "iret_v86_s4")
    a.beqi(R_K, 5, "iret_v86_s5")
    a.beqi(R_K, 6, "iret_v86_s6")
    a.beqi(R_K, 7, "iret_v86_s7")
    a.li(R_T2, 45)  # GS
    a.jmp("iret_v86_st")
    a.label("iret_v86_s4"); a.li(R_T2, 42); a.jmp("iret_v86_st")
    a.label("iret_v86_s5"); a.li(R_T2, 40); a.jmp("iret_v86_st")
    a.label("iret_v86_s6"); a.li(R_T2, 43); a.jmp("iret_v86_st")
    a.label("iret_v86_s7"); a.li(R_T2, 44); a.jmp("iret_v86_st")
    a.label("iret_v86_st")
    a.st_idx(R_T2, R_T1)
    a.jmp("iret_v86_nxt")
    a.label("iret_v86_s3")
    a.mov(R_OUT_ESP, R_MRD)
    a.label("iret_v86_nxt")
    a.beqi(R_K, 8, "iret_v86_chk")
    a.addi(R_K, R_K, 1)
    a.jmp("iret_v86_loop")

    a.label("iret_v86_chk")
    a.li(R_T0, 0xFFFF)
    a.bgeu(R_T0, R_CG_OFF, "iret_v86_commit")  # ok if 0xFFFF >= cg_off
    a.fault_imm(13, 1, R0)
    a.label("iret_v86_commit")
    a.mov(R_K, R0)
    a.label("iret_v86_seg_lp")
    a.addi(R_T0, R_K, 40)
    a.ld_idx(R_T1, R_T0)
    a.wb_seg_reg(R_K, WSM_V86, R_T1)
    a.beqi(R_K, 5, "iret_v86_fin")
    a.addi(R_K, R_K, 1)
    a.jmp("iret_v86_seg_lp")
    a.label("iret_v86_fin")
    a.li(R_T0, EFL_486_MASK)
    a.band(R_T1, R_TSW_NEFL, R_T0)
    a.li(R_T0, EFL_FIXED | (1 << EFL_BIT_VM))
    a.bor(R_T1, R_T1, R_T0)
    a.wr_sys(WR_EFLAGS, R_T1)
    a.li(R_T0, 3)
    a.wr_sys(WR_CPL, R_T0)
    a.wr_sys(WR_GPR, R_OUT_ESP, R0, 4)
    a.zext16(R_T0, R_CG_OFF)
    a.wr_sys(WR_EIP, R_T0)
    a.wb_done(branched=1)

    # IRET with NT=1 (nested task return)
    a.label("iret_nt")
    a.rd_seg_imm(SYS_SEG_BASE, R_T0, ZSEG_TR)
    a.mem_op(0, 0, 1, 1, 1, 0, 2, R_T0)
    a.zext16(R_CG_SEL, R_MRD)
    a.mask_sel(R_T0, R_CG_SEL)
    a.bz(R_T0, "iret_nt_ts_flt")
    a.bbit1(R_CG_SEL, 2, "iret_nt_ts_flt")
    a.mov(R_SUB_SEL, R_CG_SEL)
    a.li(R_SUB_EXT, 1)
    a.li(R_SUB_LIMV, 10)
    a.call("sub_read_desc")
    # Must be busy 286 (3) or busy 386 (11) TSS
    a.bbit1(R_CUR_DHI, 12, "iret_nt_ts_flt")
    a.shri(R_T1, R_CUR_DHI, 8)
    a.andi(R_T1, R_T1, 0xF)
    a.beqi(R_T1, 3, "iret_nt_ok")
    a.beqi(R_T1, 11, "iret_nt_ok")
    a.label("iret_nt_ts_flt")
    a.mask_sel(R_T0, R_CG_SEL)
    a.fault_imm(10, 1, R_T0)
    a.label("iret_nt_ok")
    a.mov(R_CD_LO, R_CUR_DLO)
    a.mov(R_CD_HI, R_CUR_DHI)
    a.mov(R_CD_LIN, R_CUR_DLIN)
    a.li(R_TSW_REASON, 3)
    a.li(R_TSW_EXT, 1)
    a.mov(R_TSW_PERR, R0)
    a.jmp("tsw_start")

    # IRET CS check (same-priv vs outer-priv)
    a.label("iret_cs_chk")
    a.mov(R_CD_LO, R_CUR_DLO)
    a.mov(R_CD_HI, R_CUR_DHI)
    a.mov(R_CD_LIN, R_CUR_DLIN)
    # Build filtered EFLAGS into R_TSW_NEFL
    a.rd_sys(SYS_EFLAGS, R_T0)
    a.rd_cpl(R_T1)
    a.li(R_T2, 0x4DD5)  # allow
    a.bz(R_OSZ32, "iret_fl_no32")
    a.li(R_T3, 0x00250000)
    a.bor(R_T2, R_T2, R_T3)
    a.label("iret_fl_no32")
    a.bnz(R_T1, "iret_fl_noiopl")
    a.li(R_T3, 0x3000)
    a.bor(R_T2, R_T2, R_T3)
    a.label("iret_fl_noiopl")
    a.shri(R_T3, R_T0, 12)
    a.andi(R_T3, R_T3, 3)  # cur_iopl
    a.bltu(R_T3, R_T1, "iret_fl_noif")  # skip if cur_iopl < cpl
    a.ori(R_T2, R_T2, 0x200)
    a.label("iret_fl_noif")
    a.li(R_T3, 0x7FFF)  # wscope 16
    a.bz(R_OSZ32, "iret_fl_ws_ok")
    a.li(R_T3, EFL_486_MASK & ~(1 << EFL_BIT_VM))
    a.label("iret_fl_ws_ok")
    a.band(R_T2, R_T2, R_T3)        # mask = allow & wscope
    a.andn(R_T0, R_T0, R_T2)        # eflags_in & ~mask
    a.band(R_T3, R_TSW_NEFL, R_T2)  # new_efl & mask
    a.bor(R_T0, R_T0, R_T3)
    a.li(R_T3, EFL_486_MASK)
    a.band(R_T0, R_T0, R_T3)
    a.ori(R_TSW_NEFL, R_T0, EFL_FIXED)

    # Validate CS descriptor
    a.mask_sel(R_T4, R_CG_SEL)      # cerr
    a.bbit0(R_CUR_DHI, 12, "iret_cs_gp")
    a.bbit0(R_CUR_DHI, 11, "iret_cs_gp")
    a.shri(R_T0, R_CUR_DHI, 13)
    a.andi(R_T0, R_T0, 3)           # dpl
    a.andi(R_T1, R_CG_SEL, 3)       # rpl
    a.bbit1(R_CUR_DHI, 10, "iret_cs_conf")
    a.bne(R_T0, R_T1, "iret_cs_gp")
    a.jmp("iret_cs_p")
    a.label("iret_cs_conf")
    a.bltu(R_T1, R_T0, "iret_cs_gp")  # fault if rpl < dpl (dpl > rpl)
    a.label("iret_cs_p")
    a.bbit1(R_CUR_DHI, 15, "iret_cs_priv")
    a.fault_imm(11, 1, R_T4)
    a.label("iret_cs_gp")
    a.fault_imm(13, 1, R_T4)

    a.label("iret_cs_priv")
    a.rd_cpl(R_T2)
    a.bne(R_T1, R_T2, "iret_outer_go")
    # Same privilege: check limit on cg_off (masked if !osz32)
    a.mov(R_T0, R_CG_OFF)
    a.bnz(R_OSZ32, "iret_same_off_ok")
    a.zext16(R_T0, R_T0)
    a.label("iret_same_off_ok")
    a.desc_lim(R_T1, R_CUR_DLO, R_CUR_DHI)
    a.bgeu(R_T1, R_T0, "iret_same_acc")
    a.fault_imm(13, 1, R0)
    a.label("iret_same_acc")
    a.mov(R_T0, R_CUR_DLIN)
    a.shri(R_T1, R_CUR_DHI, 8)
    a.andi(R_T1, R_T1, 0xFF)
    a.li(R_T2, 1)
    a.call("sub_mark_acc")
    # Commit same-priv IRET: ESP += 12/6, CS, EIP, EFLAGS
    a.li(R_T0, 6)
    a.bz(R_OSZ32, "iret_same_sp_ok")
    a.li(R_T0, 12)
    a.label("iret_same_sp_ok")
    a.call("sub_esp_add_cur_ss")  # R_T0 = new ESP (preserving hi16 if !SS.db)
    a.wr_sys(WR_GPR, R_T0, R0, 4)
    a.wr_sys(WR_STAGE_DESC, R_CD_LO, R_CD_HI)
    a.wb_seg_imm(ZSEG_CS, WSM_CS, R_CG_SEL)
    a.mov(R_T0, R_CG_OFF)
    a.bnz(R_OSZ32, "iret_same_eip_ok")
    a.zext16(R_T0, R_T0)
    a.label("iret_same_eip_ok")
    a.wr_sys(WR_EIP, R_T0)
    a.wr_sys(WR_EFLAGS, R_TSW_NEFL)
    a.wb_done(branched=1)

    a.label("iret_outer_go")
    # Advance ESP by 12/6 -> R_PSEQ_SP, then share outer RETF/IRET path!
    a.li(R_T0, 6)
    a.bz(R_OSZ32, "iret_out_sp_ok")
    a.li(R_T0, 12)
    a.label("iret_out_sp_ok")
    a.call("sub_esp_add_cur_ss")
    a.mov(R_PSEQ_SP, R_T0)
    a.jmp("outer_ret_start")

    # =========================================================================
    # SYS_IO_PERM_CHK
    # =========================================================================
    a.label("uop_iopm")
    a.bnei(R_T1, SYS_IO_PERM_CHK, "done_plain")
    a.rd_sys(SYS_INFO, R_T0)
    a.bbit0(R_T0, 0, "done_plain")  # !pe -> ok
    a.bbit1(R_T0, 1, "iopm_chk_tr") # vm -> must check
    a.shri(R_T1, R_T0, 2)
    a.andi(R_T1, R_T1, 3)           # cpl
    a.rd_sys(SYS_EFLAGS, R_T2)
    a.shri(R_T2, R_T2, 12)
    a.andi(R_T2, R_T2, 3)           # iopl
    a.bgeu(R_T2, R_T1, "done_plain") # cpl <= iopl -> ok
    a.label("iopm_chk_tr")
    a.rd_seg_imm(SYS_SEG_SEL, R_T0, ZSEG_TR)
    a.mask_sel(R_T0, R_T0)
    a.bz(R_T0, "iopm_gp0")
    a.rd_seg_imm(SYS_SEG_FLAGS, R_T0, ZSEG_TR)
    a.bbit0(R_T0, 15, "iopm_gp0")   # must be 386 TSS
    a.rd_seg_imm(SYS_SEG_LIM, R_T0, ZSEG_TR)
    a.bltui(R_T0, 0x67, "iopm_gp0")
    # Read 16b IO map base at TR.base + 0x66
    a.rd_seg_imm(SYS_SEG_BASE, R_T0, ZSEG_TR)
    a.addi(R_T0, R_T0, 0x66)
    a.mem_op(0, 0, 1, 1, 1, 0, 2, R_T0)
    a.zext16(R_CG_OFF, R_MRD)       # reuse R_CG_OFF as io_map_base
    a.rd_sys(SYS_SRC_A, R_T0)
    a.zext16(R_CG_SEL, R_T0)        # reuse R_CG_SEL as io_port
    a.mov(R_K, R0)
    a.label("iopm_loop")
    a.rd_sys(SYS_UOP_BYTES, R_T0)
    a.bgeu(R_K, R_T0, "done_plain")
    a.add(R_T1, R_CG_SEL, R_K)      # p17 = port + idx
    a.shri(R_T2, R_T1, 3)
    a.add(R_T2, R_CG_OFF, R_T2)     # boff
    a.addi(R_T3, R_T2, 1)           # boff + 1
    a.rd_seg_imm(SYS_SEG_LIM, R_T4, ZSEG_TR)
    a.bltu(R_T4, R_T3, "iopm_gp0")  # fault if tr_lim < boff+1
    a.rd_seg_imm(SYS_SEG_BASE, R_T4, ZSEG_TR)
    a.add(R_T4, R_T4, R_T2)
    a.mem_op(0, 0, 1, 1, 1, 0, 1, R_T4)
    a.andi(R_T3, R_T1, 7)
    a.shr(R_T0, R_MRD, R_T3)
    a.bbit1(R_T0, 0, "iopm_gp0")
    a.addi(R_K, R_K, 1)
    a.jmp("iopm_loop")
    a.label("iopm_gp0")
    a.fault_imm(13, 1, R0)

    # =========================================================================
    # OP_PROT_QUERY (ARPL / VERR / VERW / LAR / LSL)
    # =========================================================================
    a.label("uop_qry")
    a.rd_sys(SYS_SRC_A, R_T2)
    a.bnei(R_T1, QRY_ARPL, "qry_desc")
    # ARPL
    a.rd_sys(SYS_SRC_B, R_T3)
    a.andi(R_T0, R_T2, 3)
    a.andi(R_T4, R_T3, 3)
    a.rd_sys(SYS_EFLAGS, R_T1)
    a.bgeu(R_T0, R_T4, "arpl_no")
    a.ori(R_T1, R_T1, 1 << EFL_BIT_ZF)
    a.wr_sys(WR_EFLAGS, R_T1)
    a.mask_sel(R_T2, R_T2)
    a.bor(R_T2, R_T2, R_T4)
    a.wr_sys(WR_RES, R_T2, R0, 0)
    a.wb_done()
    a.label("arpl_no")
    a.andni(R_T1, R_T1, 1 << EFL_BIT_ZF)
    a.wr_sys(WR_EFLAGS, R_T1)
    a.zext16(R_T2, R_T2)
    a.wr_sys(WR_RES, R_T2, R0, 0)
    a.wb_done()

    # LAR / LSL / VERR / VERW
    a.label("qry_desc")
    a.mask_sel(R_T0, R_T2)
    a.bz(R_T0, "qry_clr_zf")
    a.mov(R_SUB_SEL, R_T2)
    a.call("sub_check_dtbl")  # returns R_T0=ok, R_T1=dlin
    a.bz(R_T0, "qry_clr_zf")
    a.mov(R_CUR_DLIN, R_T1)
    # Read lo (auto-fault ON) and hi (auto-fault OFF, matching original PS_SUB_DESC_HI_W)
    a.mem_op(0, 0, 1, 1, 1, 0, 4, R_CUR_DLIN)
    a.mov(R_CUR_DLO, R_MRD)
    a.addi(R_T0, R_CUR_DLIN, 4)
    a.mem_op(0, 0, 1, 1, 0, 0, 4, R_T0)
    a.rd_sys(SYS_MEM_FLT, R_T0)
    a.bbit1(R_T0, 8, "done_plain")  # fault on hi -> done without changing ZF
    a.mov(R_CUR_DHI, R_MRD)

    # Evaluate QRY
    a.rd_sys(SYS_SRC_A, R_T0)
    a.andi(R_T0, R_T0, 3)     # rpl
    a.rd_cpl(R_T1)            # cpl
    a.bgeu(R_T1, R_T0, "qry_ep_ok")
    a.mov(R_T1, R_T0)
    a.label("qry_ep_ok")      # R_T1 = eff_priv = max(cpl, rpl)
    a.shri(R_T2, R_CUR_DHI, 13)
    a.andi(R_T2, R_T2, 3)     # dpl
    a.shri(R_T3, R_CUR_DHI, 8)
    a.andi(R_T3, R_T3, 0xF)   # tp
    # R_T4 = is_cf = s && tp[3] && tp[2]
    a.mov(R_T4, R0)
    a.bbit0(R_CUR_DHI, 12, "qry_cf_done")
    a.bbit0(R_CUR_DHI, 11, "qry_cf_done")
    a.bbit0(R_CUR_DHI, 10, "qry_cf_done")
    a.li(R_T4, 1)
    a.label("qry_cf_done")

    a.rd_sys(SYS_UOP_SUB, R_T0)
    a.beqi(R_T0, QRY_VERR, "qry_verr")
    a.beqi(R_T0, QRY_VERW, "qry_verw")
    a.beqi(R_T0, QRY_LAR, "qry_lar")
    # QRY_LSL: (s || tp in 1..3, 9, 11) && (is_cf || dpl >= eff_priv)
    a.bbit1(R_CUR_DHI, 12, "qry_lsl_priv")
    a.beqi(R_T3, 1, "qry_lsl_priv")
    a.beqi(R_T3, 2, "qry_lsl_priv")
    a.beqi(R_T3, 3, "qry_lsl_priv")
    a.beqi(R_T3, 9, "qry_lsl_priv")
    a.bnei(R_T3, 11, "qry_clr_zf")
    a.label("qry_lsl_priv")
    a.bnz(R_T4, "qry_lsl_ok")
    a.bltu(R_T2, R_T1, "qry_clr_zf")
    a.label("qry_lsl_ok")
    a.desc_lim(R_T0, R_CUR_DLO, R_CUR_DHI)
    a.bnz(R_OSZ32, "qry_lsl_res")
    a.zext16(R_T0, R_T0)
    a.label("qry_lsl_res")
    a.wr_sys(WR_RES, R_T0, R0, 0)
    a.jmp("qry_set_zf")

    a.label("qry_lar")
    a.bbit1(R_CUR_DHI, 12, "qry_lar_priv")
    a.beqi(R_T3, 1, "qry_lar_priv")
    a.beqi(R_T3, 2, "qry_lar_priv")
    a.beqi(R_T3, 3, "qry_lar_priv")
    a.beqi(R_T3, 4, "qry_lar_priv")
    a.beqi(R_T3, 5, "qry_lar_priv")
    a.beqi(R_T3, 9, "qry_lar_priv")
    a.beqi(R_T3, 11, "qry_lar_priv")
    a.bnei(R_T3, 12, "qry_clr_zf")
    a.label("qry_lar_priv")
    a.bnz(R_T4, "qry_lar_ok")
    a.bltu(R_T2, R_T1, "qry_clr_zf")
    a.label("qry_lar_ok")
    a.li(R_T0, 0x0000FF00)
    a.bz(R_OSZ32, "qry_lar_m")
    a.li(R_T0, 0x00FFFF00)
    a.label("qry_lar_m")
    a.band(R_T0, R_CUR_DHI, R_T0)
    a.wr_sys(WR_RES, R_T0, R0, 0)
    a.jmp("qry_set_zf")

    a.label("qry_verr")
    a.bbit0(R_CUR_DHI, 12, "qry_clr_zf")
    a.bbit0(R_CUR_DHI, 11, "qry_verr_p")  # data seg -> readable
    a.bbit0(R_CUR_DHI, 9, "qry_clr_zf")   # code seg must be readable
    a.label("qry_verr_p")
    a.bnz(R_T4, "qry_set_zf")
    a.bltu(R_T2, R_T1, "qry_clr_zf")
    a.jmp("qry_set_zf")

    a.label("qry_verw")
    a.bbit0(R_CUR_DHI, 12, "qry_clr_zf")
    a.bbit1(R_CUR_DHI, 11, "qry_clr_zf")  # must be data
    a.bbit0(R_CUR_DHI, 9, "qry_clr_zf")   # must be writable
    a.bltu(R_T2, R_T1, "qry_clr_zf")
    a.label("qry_set_zf")
    a.rd_sys(SYS_EFLAGS, R_T0)
    a.ori(R_T0, R_T0, 1 << EFL_BIT_ZF)
    a.wr_sys(WR_EFLAGS, R_T0)
    a.wb_done()
    a.label("qry_clr_zf")
    a.rd_sys(SYS_EFLAGS, R_T0)
    a.andni(R_T0, R_T0, 1 << EFL_BIT_ZF)
    a.wr_sys(WR_EFLAGS, R_T0)
    a.wb_done()

    # =========================================================================
    # OP_DESC_OP
    # =========================================================================
    a.label("uop_desc")
    a.wr_sys(WR_PROT, R0, R0, 0)  # clear prot_alt, prot_alt2
    a.rd_sys(SYS_SRC_A, R_T2)
    a.zext16(R_T2, R_T2)          # sel
    a.mask_sel(R_T3, R_T2)        # err = sel & 0xFFFC
    a.beqi(R_T1, DESC_CHK_DATA, "d_chk_data")
    a.beqi(R_T1, DESC_CHK_SS, "d_chk_ss")
    a.beqi(R_T1, DESC_CHK_LDT, "d_chk_ldt")
    a.beqi(R_T1, DESC_CHK_LTR, "d_chk_ltr")
    a.beqi(R_T1, DESC_COMMIT_NULL, "d_commit_null")
    a.beqi(R_T1, DESC_COMMIT_SEG, "d_commit_seg")
    a.beqi(R_T1, DESC_CHK_CS_JMP, "d_chk_cs")
    a.beqi(R_T1, DESC_CHK_CS_CALL, "d_chk_cs")
    a.beqi(R_T1, DESC_CHK_CS_RET, "d_chk_cs")
    a.beqi(R_T1, DESC_COMMIT_CS, "d_commit_cs")
    a.wb_done()

    a.label("d_chk_data")
    a.bnz(R_T3, "d_chk_data_nn")
    a.wr_sys(WR_PROT, R0, R0, 1)  # prot_alt=1
    a.wb_done()
    a.label("d_chk_data_nn")
    a.mov(R_SUB_SEL, R_T2)
    a.call("sub_check_dtbl")
    a.bnz(R_T0, "d_chk_data_ok")
    a.fault_imm(13, 1, R_T3)
    a.label("d_chk_data_ok")
    a.wr_sys(WR_TMPA, R_T1)
    a.wr_sys(WR_T4, R0)
    a.wb_done()

    a.label("d_chk_ss")
    a.bnz(R_T3, "d_chk_ss_nn")
    a.fault_imm(13, 1, R0)
    a.label("d_chk_ss_nn")
    a.andi(R_T4, R_T2, 3)
    a.rd_cpl(R_T0)
    a.bne(R_T4, R_T0, "d_chk_gp_t3")
    a.mov(R_SUB_SEL, R_T2)
    a.call("sub_check_dtbl")
    a.bz(R_T0, "d_chk_gp_t3")
    a.wr_sys(WR_TMPA, R_T1)
    a.li(R_T0, 1)
    a.wr_sys(WR_T4, R_T0)
    a.wb_done()

    a.label("d_chk_ldt")
    a.bnz(R_T3, "d_chk_ldt_nn")
    a.wr_sys(WR_PROT, R0, R0, 1)
    a.wb_done()
    a.label("d_chk_ldt_nn")
    a.bbit1(R_T2, 2, "d_chk_gp_t3")
    a.mov(R_SUB_SEL, R_T2)
    a.call("sub_check_dtbl")
    a.bz(R_T0, "d_chk_gp_t3")
    a.wr_sys(WR_TMPA, R_T1)
    a.li(R_T0, 2)
    a.wr_sys(WR_T4, R_T0)
    a.wb_done()

    a.label("d_chk_ltr")
    a.bz(R_T3, "d_chk_gp_t3")
    a.bbit1(R_T2, 2, "d_chk_gp_t3")
    a.mov(R_SUB_SEL, R_T2)
    a.call("sub_check_dtbl")
    a.bz(R_T0, "d_chk_gp_t3")
    a.wr_sys(WR_TMPA, R_T1)
    a.li(R_T0, 3)
    a.wr_sys(WR_T4, R_T0)
    a.wb_done()

    a.label("d_chk_cs")
    a.bz(R_T3, "d_chk_gp0")
    a.bnei(R_T1, DESC_CHK_CS_RET, "d_chk_cs_dtbl")
    a.andi(R_T4, R_T2, 3)
    a.rd_cpl(R_T0)
    a.bltu(R_T4, R_T0, "d_chk_gp_t3")
    a.label("d_chk_cs_dtbl")
    a.mov(R_SUB_SEL, R_T2)
    a.call("sub_check_dtbl")
    a.bz(R_T0, "d_chk_gp_t3")
    a.wr_sys(WR_TMPA, R_T1)
    a.subi(R_T0, R_T1, 0)  # keep R_T1
    a.rd_sys(SYS_UOP_SUB, R_T4)
    a.subi(R_T4, R_T4, DESC_CHK_CS_JMP)  # 0=JMP, 1=CALL, 2=RET
    a.wr_sys(WR_T4, R_T4)
    a.wb_done()

    a.label("d_chk_gp0")
    a.fault_imm(13, 1, R0)
    a.label("d_chk_gp_t3")
    a.fault_imm(13, 1, R_T3)

    a.label("d_commit_null")
    a.call("sub_target_sidx")  # R_T0 = target seg idx
    a.wb_seg_reg(R_T0, WSM_NULL, R_T2)
    a.wb_done()

    # --- DESC_COMMIT_SEG ---
    a.label("d_commit_seg")
    a.rd_sys(SYS_DESC_LO, R_CUR_DLO)
    a.rd_sys(SYS_DESC_HI, R_CUR_DHI)
    a.rd_sys(SYS_DESC_LIN, R_CUR_DLIN)
    a.rd_sys(SYS_T4, R_T4)
    a.andi(R_T4, R_T4, 3)
    a.beqi(R_T4, 1, "cseg_ss")
    a.beqi(R_T4, 2, "cseg_lldt")
    a.beqi(R_T4, 3, "cseg_ltr")
    # Data segment (ES/DS/FS/GS)
    a.bbit0(R_CUR_DHI, 12, "d_chk_gp_t3")
    a.bbit0(R_CUR_DHI, 11, "cseg_d_priv")  # data -> ok
    a.bbit0(R_CUR_DHI, 9, "d_chk_gp_t3")   # code must be readable
    a.bbit1(R_CUR_DHI, 10, "cseg_d_p")     # conforming -> skip priv check
    a.label("cseg_d_priv")
    a.shri(R_T0, R_CUR_DHI, 13)
    a.andi(R_T0, R_T0, 3)                  # dpl
    a.rd_cpl(R_T1)
    a.bltu(R_T0, R_T1, "d_chk_gp_t3")
    a.andi(R_T1, R_T2, 3)                  # rpl
    a.bltu(R_T0, R_T1, "d_chk_gp_t3")
    a.label("cseg_d_p")
    a.bbit1(R_CUR_DHI, 15, "cseg_d_acc")
    a.fault_imm(11, 1, R_T3)
    a.label("cseg_d_acc")
    a.mov(R_T0, R_CUR_DLIN)
    a.shri(R_T1, R_CUR_DHI, 8)
    a.andi(R_T1, R_T1, 0xFF)
    a.li(R_T2, 1)
    a.call("sub_mark_acc")
    a.call("sub_target_sidx")
    a.rd_sys(SYS_SRC_A, R_T2)
    a.wr_sys(WR_STAGE_DESC, R_CUR_DLO, R_CUR_DHI)
    a.wb_seg_reg(R_T0, WSM_DATA, R_T2)
    a.wb_done()

    a.label("cseg_ss")
    a.bbit0(R_CUR_DHI, 12, "d_chk_gp_t3")
    a.bbit1(R_CUR_DHI, 11, "d_chk_gp_t3")
    a.bbit0(R_CUR_DHI, 9, "d_chk_gp_t3")
    a.shri(R_T0, R_CUR_DHI, 13)
    a.andi(R_T0, R_T0, 3)
    a.rd_cpl(R_T1)
    a.bne(R_T0, R_T1, "d_chk_gp_t3")
    a.bbit1(R_CUR_DHI, 15, "cseg_ss_acc")
    a.fault_imm(12, 1, R_T3)
    a.label("cseg_ss_acc")
    a.mov(R_T0, R_CUR_DLIN)
    a.shri(R_T1, R_CUR_DHI, 8)
    a.andi(R_T1, R_T1, 0xFF)
    a.li(R_T2, 1)
    a.call("sub_mark_acc")
    a.rd_sys(SYS_SRC_A, R_T2)
    a.wr_sys(WR_STAGE_DESC, R_CUR_DLO, R_CUR_DHI)
    a.wb_seg_imm(ZSEG_SS, WSM_DATA, R_T2)
    a.wb_done()

    a.label("cseg_lldt")
    a.bbit1(R_CUR_DHI, 12, "d_chk_gp_t3")
    a.shri(R_T0, R_CUR_DHI, 8)
    a.andi(R_T0, R_T0, 0xF)
    a.bnei(R_T0, 2, "d_chk_gp_t3")
    a.bbit1(R_CUR_DHI, 15, "cseg_lldt_ok")
    a.fault_imm(11, 1, R_T3)
    a.label("cseg_lldt_ok")
    a.wr_sys(WR_STAGE_DESC, R_CUR_DLO, R_CUR_DHI)
    a.wb_seg_imm(ZSEG_LDTR, WSM_DATA, R_T2)
    a.wb_done()

    a.label("cseg_ltr")
    a.bbit1(R_CUR_DHI, 12, "d_chk_gp_t3")
    a.shri(R_T0, R_CUR_DHI, 8)
    a.andi(R_T0, R_T0, 0xF)
    a.beqi(R_T0, 1, "cseg_ltr_p")
    a.bnei(R_T0, 9, "d_chk_gp_t3")
    a.label("cseg_ltr_p")
    a.bbit1(R_CUR_DHI, 15, "cseg_ltr_acc")
    a.fault_imm(11, 1, R_T3)
    a.label("cseg_ltr_acc")
    a.mov(R_T0, R_CUR_DLIN)
    a.shri(R_T1, R_CUR_DHI, 8)
    a.andi(R_T1, R_T1, 0xFF)
    a.li(R_T2, 2)
    a.call("sub_mark_acc")
    a.rd_sys(SYS_SRC_A, R_T2)
    a.wr_sys(WR_STAGE_DESC, R_CUR_DLO, R_CUR_DHI)
    a.wb_seg_imm(ZSEG_TR, WSM_BSY, R_T2)
    a.wb_done()

    # --- DESC_COMMIT_CS (RETF / JMP FAR / CALL FAR / Call Gate / TSS / Task Gate) ---
    a.label("d_commit_cs")
    a.rd_sys(SYS_DESC_LO, R_CD_LO)
    a.rd_sys(SYS_DESC_HI, R_CD_HI)
    a.rd_sys(SYS_DESC_LIN, R_CD_LIN)
    a.mov(R_CG_SEL, R_T2)
    a.rd_sys(SYS_SRC_B, R_CG_OFF)
    a.rd_sys(SYS_T4, R_T4)
    a.andi(R_T4, R_T4, 3)
    a.beqi(R_T4, 2, "ccs_retf")
    a.bbit1(R_CD_HI, 12, "ccs_direct_cs")
    # System descriptor: Call Gate (4/12), Avail TSS (1/9), Task Gate (5)
    a.shri(R_T0, R_CD_HI, 8)
    a.andi(R_T0, R_T0, 0xF)
    a.beqi(R_T0, 4, "ccs_call_gate")
    a.beqi(R_T0, 12, "ccs_call_gate")
    a.beqi(R_T0, 1, "ccs_avail_tss")
    a.beqi(R_T0, 9, "ccs_avail_tss")
    a.beqi(R_T0, 5, "ccs_task_gate")
    a.fault_imm(13, 1, R_T3)

    # RETF
    a.label("ccs_retf")
    a.bbit0(R_CD_HI, 12, "d_chk_gp_t3")
    a.bbit0(R_CD_HI, 11, "d_chk_gp_t3")
    a.shri(R_T0, R_CD_HI, 13)
    a.andi(R_T0, R_T0, 3)        # dpl
    a.andi(R_T1, R_CG_SEL, 3)    # rpl
    a.bbit1(R_CD_HI, 10, "ccs_retf_cf")
    a.bne(R_T0, R_T1, "d_chk_gp_t3")
    a.jmp("ccs_retf_p")
    a.label("ccs_retf_cf")
    a.bltu(R_T1, R_T0, "d_chk_gp_t3")
    a.label("ccs_retf_p")
    a.bbit1(R_CD_HI, 15, "ccs_retf_priv")
    a.fault_imm(11, 1, R_T3)
    a.label("ccs_retf_priv")
    a.rd_cpl(R_T2)
    a.bne(R_T1, R_T2, "ccs_retf_outer")
    # Same-priv RETF
    a.mov(R_T0, R_CG_OFF)
    a.bnz(R_OSZ32, "ccs_retf_s_off")
    a.zext16(R_T0, R_T0)
    a.label("ccs_retf_s_off")
    a.desc_lim(R_T1, R_CD_LO, R_CD_HI)
    a.bltu(R_T1, R_T0, "d_chk_gp0")
    a.mov(R_T0, R_CD_LIN)
    a.shri(R_T1, R_CD_HI, 8)
    a.andi(R_T1, R_T1, 0xFF)
    a.li(R_T2, 1)
    a.call("sub_mark_acc")
    a.rd_sys(SYS_T5, R_T0)
    a.zext16(R_T0, R_T0)
    a.bz(R_T0, "ccs_retf_s_nosp")
    a.call("sub_esp_add_cur_ss")
    a.wr_sys(WR_GPR, R_T0, R0, 4)
    a.label("ccs_retf_s_nosp")
    a.mask_sel(R_T0, R_CG_SEL)
    a.rd_cpl(R_T1)
    a.bor(R_T0, R_T0, R_T1)
    a.wr_sys(WR_STAGE_DESC, R_CD_LO, R_CD_HI)
    a.wb_seg_imm(ZSEG_CS, WSM_CS, R_T0)
    a.mov(R_T0, R_CG_OFF)
    a.bnz(R_OSZ32, "ccs_retf_s_eip")
    a.zext16(R_T0, R_T0)
    a.label("ccs_retf_s_eip")
    a.wr_sys(WR_EIP, R_T0)
    a.wb_done(branched=1)

    # Outer-priv RETF: advance inner ESP by imm_pop (T5[15:0]) then join outer_ret_start
    a.label("ccs_retf_outer")
    a.rd_sys(SYS_T5, R_T0)
    a.zext16(R_T0, R_T0)
    a.call("sub_esp_add_cur_ss")
    a.mov(R_PSEQ_SP, R_T0)

    # Shared Outer-Privilege Return (RETF & PM IRET)
    a.label("outer_ret_start")
    a.li(R_T3, 2)
    a.bz(R_OSZ32, "oret_sz_ok")
    a.li(R_T3, 4)
    a.label("oret_sz_ok")
    a.mov(R_T0, R_PSEQ_SP)
    a.rd_seg_imm(SYS_SEG_FLAGS, R_T1, ZSEG_SS)
    a.bbit1(R_T1, 7, "oret_sp_ok")
    a.zext16(R_T0, R_T0)
    a.label("oret_sp_ok")
    a.wr_sys(WR_MEM_CFG, R0, R_T3)
    a.mem_op(0, 1, 0, 0, 1, ZSEG_SS, 0, R_T0)  # pop outer ESP
    a.mov(R_OUT_ESP, R_MRD)
    a.add(R_T0, R_PSEQ_SP, R_T3)
    a.rd_seg_imm(SYS_SEG_FLAGS, R_T1, ZSEG_SS)
    a.bbit1(R_T1, 7, "oret_ss_off")
    a.zext16(R_T0, R_T0)
    a.label("oret_ss_off")
    a.wr_sys(WR_MEM_CFG, R0, R_T3)
    a.mem_op(0, 1, 0, 0, 1, ZSEG_SS, 0, R_T0)  # pop outer SS
    a.zext16(R_T2, R_MRD)
    a.mask_sel(R_T3, R_T2)
    a.bz(R_T3, "d_chk_gp0")
    a.andi(R_T0, R_T2, 3)
    a.andi(R_T1, R_CG_SEL, 3)  # target rpl
    a.bne(R_T0, R_T1, "d_chk_gp_t3")
    a.mov(R_SUB_SEL, R_T2)
    a.mov(R_SUB_EXT, R0)
    a.li(R_SUB_LIMV, 13)
    a.call("sub_read_desc")
    # Validate outer SS descriptor
    a.mask_sel(R_T3, R_SUB_SEL)
    a.bbit0(R_CUR_DHI, 12, "d_chk_gp_t3")
    a.bbit1(R_CUR_DHI, 11, "d_chk_gp_t3")
    a.bbit0(R_CUR_DHI, 9, "d_chk_gp_t3")
    a.shri(R_T0, R_CUR_DHI, 13)
    a.andi(R_T0, R_T0, 3)
    a.andi(R_T1, R_CG_SEL, 3)
    a.bne(R_T0, R_T1, "d_chk_gp_t3")
    a.bbit1(R_CUR_DHI, 15, "oret_lim_chk")
    a.fault_imm(12, 1, R_T3)
    a.label("oret_lim_chk")
    a.mov(R_T0, R_CG_OFF)
    a.bnz(R_OSZ32, "oret_off_ok")
    a.zext16(R_T0, R_T0)
    a.label("oret_off_ok")
    a.desc_lim(R_T1, R_CD_LO, R_CD_HI)
    a.bltu(R_T1, R_T0, "d_chk_gp0")
    # Mark CS accessed, then SS accessed
    a.mov(R_T0, R_CD_LIN)
    a.shri(R_T1, R_CD_HI, 8)
    a.andi(R_T1, R_T1, 0xFF)
    a.li(R_T2, 1)
    a.call("sub_mark_acc")
    a.mov(R_T0, R_CUR_DLIN)
    a.shri(R_T1, R_CUR_DHI, 8)
    a.andi(R_T1, R_T1, 0xFF)
    a.li(R_T2, 1)
    a.call("sub_mark_acc")
    # Compute new outer ESP BEFORE committing (preserving gpr[4][31:16] if !new_ss.db)
    a.bbit1(R_CUR_DHI, 22, "oret_ss32")
    a.rd_gpr_imm(R_T0, 4)
    a.merge16(R_T0, R_T0, R_OUT_ESP)
    a.jmp("oret_esp_imm")
    a.label("oret_ss32")
    a.mov(R_T0, R_OUT_ESP)
    a.bnz(R_OSZ32, "oret_esp_imm")
    a.zext16(R_T0, R_T0)
    a.label("oret_esp_imm")
    a.bnz(R_IS_IRET, "oret_esp_done")
    a.rd_sys(SYS_T5, R_T1)
    a.zext16(R_T1, R_T1)
    a.add(R_T2, R_T0, R_T1)
    a.bbit1(R_CUR_DHI, 22, "oret_esp_32r")
    a.merge16(R_T0, R_T0, R_T2)
    a.jmp("oret_esp_done")
    a.label("oret_esp_32r")
    a.mov(R_T0, R_T2)
    a.label("oret_esp_done")
    a.wr_sys(WR_GPR, R_T0, R0, 4)
    a.wr_sys(WR_STAGE_DESC, R_CUR_DLO, R_CUR_DHI)
    a.wb_seg_imm(ZSEG_SS, WSM_CS, R_SUB_SEL)
    a.andi(R_T1, R_CG_SEL, 3)
    a.wr_sys(WR_CPL, R_T1)
    a.wr_sys(WR_STAGE_DESC, R_CD_LO, R_CD_HI)
    a.wb_seg_imm(ZSEG_CS, WSM_CS, R_CG_SEL)
    a.mov(R_T0, R_CG_OFF)
    a.bnz(R_OSZ32, "oret_eip_ok")
    a.zext16(R_T0, R_T0)
    a.label("oret_eip_ok")
    a.wr_sys(WR_EIP, R_T0)
    a.bz(R_IS_IRET, "oret_no_efl")
    a.wr_sys(WR_EFLAGS, R_TSW_NEFL)
    a.label("oret_no_efl")
    a.andi(R_T0, R_CG_SEL, 3)
    a.call("sub_outer_seg_cleanup")
    a.wb_done(branched=1)

    # Direct CS JMP FAR (t4=0) / CALL FAR (t4=1)
    a.label("ccs_direct_cs")
    a.bbit0(R_CD_HI, 11, "d_chk_gp_t3")
    a.shri(R_T0, R_CD_HI, 13)
    a.andi(R_T0, R_T0, 3)       # dpl
    a.andi(R_T1, R_CG_SEL, 3)   # rpl
    a.rd_cpl(R_T2)
    a.bbit1(R_CD_HI, 10, "ccs_dir_cf")
    a.bltu(R_T2, R_T1, "d_chk_gp_t3")  # rpl > cpl
    a.bne(R_T0, R_T2, "d_chk_gp_t3")   # dpl != cpl
    a.jmp("ccs_dir_p")
    a.label("ccs_dir_cf")
    a.bltu(R_T2, R_T0, "d_chk_gp_t3")  # dpl > cpl
    a.label("ccs_dir_p")
    a.bbit1(R_CD_HI, 15, "ccs_dir_lim")
    a.fault_imm(11, 1, R_T3)
    a.label("ccs_dir_lim")
    a.mov(R_T0, R_CG_OFF)
    a.bnz(R_OSZ32, "ccs_dir_off_ok")
    a.zext16(R_T0, R_T0)
    a.label("ccs_dir_off_ok")
    a.desc_lim(R_T1, R_CD_LO, R_CD_HI)
    a.bltu(R_T1, R_T0, "d_chk_gp0")
    a.bz(R_T4, "ccs_dir_acc")
    # CALL FAR: push CS, next_eip
    a.mov(R_PSEQ_USE_TSS, R0)
    a.rd_gpr_imm(R_PSEQ_SP, 4)
    a.li(R_PSEQ_WB, 2)
    a.bz(R_OSZ32, "ccs_dir_wb_ok")
    a.li(R_PSEQ_WB, 4)
    a.label("ccs_dir_wb_ok")
    a.mov(R_PSEQ_SUP, R0)
    a.li(R_PSEQ_MODE, PSEQ_CALL_FAR)
    a.li(R_PSEQ_CNT, 2)
    a.call("sub_push_seq")
    a.wr_sys(WR_GPR, R_PSEQ_SP, R0, 4)
    a.label("ccs_dir_acc")
    a.mov(R_T0, R_CD_LIN)
    a.shri(R_T1, R_CD_HI, 8)
    a.andi(R_T1, R_T1, 0xFF)
    a.li(R_T2, 1)
    a.call("sub_mark_acc")
    a.mask_sel(R_T0, R_CG_SEL)
    a.rd_cpl(R_T1)
    a.bor(R_T0, R_T0, R_T1)
    a.wr_sys(WR_STAGE_DESC, R_CD_LO, R_CD_HI)
    a.wb_seg_imm(ZSEG_CS, WSM_CS, R_T0)
    a.mov(R_T0, R_CG_OFF)
    a.bnz(R_OSZ32, "ccs_dir_eip")
    a.zext16(R_T0, R_T0)
    a.label("ccs_dir_eip")
    a.wr_sys(WR_EIP, R_T0)
    a.wb_done(branched=1)

    # Call Gate (tp=4 or 12)
    a.label("ccs_call_gate")
    a.shri(R_T1, R_CD_HI, 13)
    a.andi(R_T1, R_T1, 3)         # gate dpl
    a.rd_cpl(R_T2)
    a.bltu(R_T1, R_T2, "d_chk_gp_t3")
    a.andi(R_T2, R_CG_SEL, 3)     # rpl
    a.bltu(R_T1, R_T2, "d_chk_gp_t3")
    a.bbit1(R_CD_HI, 15, "ccs_cg_p_ok")
    a.fault_imm(11, 1, R_T3)
    a.label("ccs_cg_p_ok")
    a.shri(R_CG_SEL, R_CD_LO, 16)
    a.eq(R_CG_32, R_T0, R0)       # dummy; set cg_32 = (tp==12)
    a.li(R_T1, 12)
    a.eq(R_CG_32, R_T0, R_T1)
    a.zext16(R_CG_OFF, R_CD_LO)
    a.bz(R_CG_32, "ccs_cg_off_ok")
    a.merge16(R_CG_OFF, R_CD_HI, R_CD_LO)
    a.label("ccs_cg_off_ok")
    a.andi(R_CG_PCNT, R_CD_HI, 0x1F)
    a.mask_sel(R_T0, R_CG_SEL)
    a.bz(R_T0, "d_chk_gp0")
    a.mov(R_SUB_SEL, R_CG_SEL)
    a.mov(R_SUB_EXT, R0)
    a.li(R_SUB_LIMV, 13)
    a.call("sub_read_desc")
    # Validate target CS
    a.mov(R_CD_LO, R_CUR_DLO)
    a.mov(R_CD_HI, R_CUR_DHI)
    a.mov(R_CD_LIN, R_CUR_DLIN)
    a.mask_sel(R_T3, R_CG_SEL)
    a.bbit0(R_CD_HI, 12, "d_chk_gp_t3")
    a.bbit0(R_CD_HI, 11, "d_chk_gp_t3")
    a.shri(R_T0, R_CD_HI, 13)
    a.andi(R_T0, R_T0, 3)         # cs dpl
    a.rd_cpl(R_T1)
    a.rd_sys(SYS_T4, R_T4)
    a.andi(R_T4, R_T4, 3)
    a.bnz(R_T4, "ccs_cg_call")
    # JMP FAR through call gate
    a.bbit1(R_CD_HI, 10, "ccs_cg_jcf")
    a.bne(R_T0, R_T1, "d_chk_gp_t3")
    a.jmp("ccs_cg_jp")
    a.label("ccs_cg_jcf")
    a.bltu(R_T1, R_T0, "d_chk_gp_t3")
    a.label("ccs_cg_jp")
    a.bbit1(R_CD_HI, 15, "ccs_cg_jlim")
    a.fault_imm(11, 1, R_T3)
    a.label("ccs_cg_jlim")
    a.desc_lim(R_T2, R_CD_LO, R_CD_HI)
    a.bltu(R_T2, R_CG_OFF, "d_chk_gp0")
    a.jmp("ccs_cg_same_acc")

    # CALL FAR through call gate
    a.label("ccs_cg_call")
    a.bltu(R_T1, R_T0, "d_chk_gp_t3")  # dpl > cpl
    a.bbit1(R_CD_HI, 15, "ccs_cg_cp_ok")
    a.fault_imm(11, 1, R_T3)
    a.label("ccs_cg_cp_ok")
    a.bbit1(R_CD_HI, 10, "ccs_cg_same")  # conforming
    a.beq(R_T0, R_T1, "ccs_cg_same")     # same priv
    # More-privilege call gate!
    a.mov(R_TSS_CPL, R_T0)
    a.mov(R_TSS_EXT, R0)
    a.call("sub_load_tss_stack")
    # Read cg_pcnt params from caller SS:ESP into cg_params[0..pcnt-1]
    a.mov(R_CG_PIDX, R0)
    a.label("ccs_cg_prm_lp")
    a.bgeu(R_CG_PIDX, R_CG_PCNT, "ccs_cg_prm_done")
    a.shli(R_T0, R_CG_PIDX, 1)
    a.li(R_T3, 2)
    a.bz(R_CG_32, "ccs_cg_prm_sz")
    a.shli(R_T0, R_T0, 1)
    a.li(R_T3, 4)
    a.label("ccs_cg_prm_sz")
    a.rd_gpr_imm(R_T1, 4)
    a.add(R_T0, R_T1, R_T0)
    a.rd_seg_imm(SYS_SEG_FLAGS, R_T2, ZSEG_SS)
    a.bbit1(R_T2, 7, "ccs_cg_prm_off")
    a.zext16(R_T0, R_T0)
    a.label("ccs_cg_prm_off")
    a.wr_sys(WR_MEM_CFG, R0, R_T3)
    a.mem_op(0, 1, 0, 0, 1, ZSEG_SS, 0, R_T0)
    a.st_idx(R_CG_PIDX, R_MRD)
    a.addi(R_CG_PIDX, R_CG_PIDX, 1)
    a.jmp("ccs_cg_prm_lp")
    a.label("ccs_cg_prm_done")
    a.desc_lim(R_T2, R_CD_LO, R_CD_HI)
    a.bltu(R_T2, R_CG_OFF, "d_chk_gp0")
    a.li(R_PSEQ_USE_TSS, 1)
    a.mov(R_PSEQ_SP, R_TSS_OUT_ESP)
    a.li(R_PSEQ_WB, 2)
    a.bz(R_CG_32, "ccs_cg_mwb")
    a.li(R_PSEQ_WB, 4)
    a.label("ccs_cg_mwb")
    a.shri(R_T0, R_CD_HI, 13)
    a.andi(R_T0, R_T0, 3)  # ncpl = cd.dpl
    a.li(R_T1, 3)
    a.ltu(R_PSEQ_SUP, R_T0, R_T1)
    a.li(R_PSEQ_MODE, PSEQ_CG_MORE)
    a.addi(R_PSEQ_CNT, R_CG_PCNT, 4)
    a.call("sub_push_seq")
    a.mov(R_T0, R_CD_LIN)
    a.shri(R_T1, R_CD_HI, 8)
    a.andi(R_T1, R_T1, 0xFF)
    a.li(R_T2, 1)
    a.call("sub_mark_acc")
    # Commit SS, CPL, ESP, CS, EIP
    a.mask_sel(R_T0, R_TSS_SS)
    a.bor(R_T0, R_T0, R_TSS_CPL)
    a.wr_sys(WR_STAGE_DESC, R_TSS_DLO, R_TSS_DHI)
    a.wb_seg_imm(ZSEG_SS, WSM_CS, R_T0)
    a.shri(R_T1, R_CD_HI, 13)
    a.andi(R_T1, R_T1, 3)  # ncpl
    a.wr_sys(WR_CPL, R_T1)
    a.wr_sys(WR_GPR, R_PSEQ_SP, R0, 4)
    a.mask_sel(R_T0, R_CG_SEL)
    a.bor(R_T0, R_T0, R_T1)
    a.wr_sys(WR_STAGE_DESC, R_CD_LO, R_CD_HI)
    a.wb_seg_imm(ZSEG_CS, WSM_CS, R_T0)
    a.wr_sys(WR_EIP, R_CG_OFF)
    a.wb_done(branched=1)

    # Same-priv call gate
    a.label("ccs_cg_same")
    a.desc_lim(R_T2, R_CD_LO, R_CD_HI)
    a.bltu(R_T2, R_CG_OFF, "d_chk_gp0")
    a.mov(R_PSEQ_USE_TSS, R0)
    a.rd_gpr_imm(R_PSEQ_SP, 4)
    a.li(R_PSEQ_WB, 2)
    a.bz(R_CG_32, "ccs_cg_swb")
    a.li(R_PSEQ_WB, 4)
    a.label("ccs_cg_swb")
    a.mov(R_PSEQ_SUP, R0)
    a.li(R_PSEQ_MODE, PSEQ_CALL_FAR)
    a.li(R_PSEQ_CNT, 2)
    a.call("sub_push_seq")
    a.wr_sys(WR_GPR, R_PSEQ_SP, R0, 4)
    a.label("ccs_cg_same_acc")
    a.mov(R_T0, R_CD_LIN)
    a.shri(R_T1, R_CD_HI, 8)
    a.andi(R_T1, R_T1, 0xFF)
    a.li(R_T2, 1)
    a.call("sub_mark_acc")
    a.mask_sel(R_T0, R_CG_SEL)
    a.rd_cpl(R_T1)
    a.bor(R_T0, R_T0, R_T1)
    a.wr_sys(WR_STAGE_DESC, R_CD_LO, R_CD_HI)
    a.wb_seg_imm(ZSEG_CS, WSM_CS, R_T0)
    a.wr_sys(WR_EIP, R_CG_OFF)
    a.wb_done(branched=1)

    # Available TSS directly via JMP/CALL FAR
    a.label("ccs_avail_tss")
    a.bbit1(R_CG_SEL, 2, "d_chk_gp_t3")
    a.shri(R_T0, R_CD_HI, 13)
    a.andi(R_T0, R_T0, 3)
    a.rd_cpl(R_T1)
    a.bltu(R_T0, R_T1, "d_chk_gp_t3")
    a.andi(R_T1, R_CG_SEL, 3)
    a.bltu(R_T0, R_T1, "d_chk_gp_t3")
    a.mov(R_TSW_REASON, R_T4)   # 0=JMP, 1=CALL
    a.mov(R_TSW_EXT, R0)
    a.mov(R_TSW_PERR, R0)
    a.jmp("tsw_start")

    # Task Gate via JMP/CALL FAR
    a.label("ccs_task_gate")
    a.shri(R_T0, R_CD_HI, 13)
    a.andi(R_T0, R_T0, 3)
    a.rd_cpl(R_T1)
    a.bltu(R_T0, R_T1, "d_chk_gp_t3")
    a.andi(R_T1, R_CG_SEL, 3)
    a.bltu(R_T0, R_T1, "d_chk_gp_t3")
    a.bbit1(R_CD_HI, 15, "ccs_tg_p_ok")
    a.fault_imm(11, 1, R_T3)
    a.label("ccs_tg_p_ok")
    a.shri(R_CG_SEL, R_CD_LO, 16)
    a.mask_sel(R_T3, R_CG_SEL)
    a.bz(R_T3, "d_chk_gp_t3")
    a.bbit1(R_CG_SEL, 2, "d_chk_gp_t3")
    a.mov(R_SUB_SEL, R_CG_SEL)
    a.mov(R_SUB_EXT, R0)
    a.li(R_SUB_LIMV, 13)
    a.call("sub_read_desc")
    a.bbit1(R_CUR_DHI, 12, "ccs_tg_gp")
    a.shri(R_T0, R_CUR_DHI, 8)
    a.andi(R_T0, R_T0, 0xF)
    a.beqi(R_T0, 1, "ccs_tg_ok")
    a.beqi(R_T0, 9, "ccs_tg_ok")
    a.label("ccs_tg_gp")
    a.mask_sel(R_T3, R_CG_SEL)
    a.fault_imm(13, 1, R_T3)
    a.label("ccs_tg_ok")
    a.mov(R_CD_LO, R_CUR_DLO)
    a.mov(R_CD_HI, R_CUR_DHI)
    a.mov(R_CD_LIN, R_CUR_DLIN)
    a.rd_sys(SYS_T4, R_T4)
    a.andi(R_TSW_REASON, R_T4, 1)
    a.mov(R_TSW_EXT, R0)
    a.mov(R_TSW_PERR, R0)
    a.jmp("tsw_start")

    # =========================================================================
    # FAULT_HANDLE (Table 9-5 Fault Escalation) + Compact Shared Fault Thunks
    # =========================================================================
    a.label("flt_gp0")
    a.mov(R_FLT_ERR, R0); a.li(R_FLT_VEC, 13); a.li(R_FLT_HERR, 1); a.jmp("fault_handle")
    a.label("flt_gp_t3")
    a.mov(R_FLT_ERR, R_T3); a.li(R_FLT_VEC, 13); a.li(R_FLT_HERR, 1); a.jmp("fault_handle")
    a.label("flt_np_t3")
    a.mov(R_FLT_ERR, R_T3); a.li(R_FLT_VEC, 11); a.li(R_FLT_HERR, 1); a.jmp("fault_handle")
    a.label("flt_ss_t3")
    a.mov(R_FLT_ERR, R_T3); a.li(R_FLT_VEC, 12); a.li(R_FLT_HERR, 1); a.jmp("fault_handle")
    a.label("flt_ts_t3")
    a.mov(R_FLT_ERR, R_T3); a.li(R_FLT_VEC, 10); a.li(R_FLT_HERR, 1); a.jmp("fault_handle")

    a.label("fault_handle")
    a.bnz(R_FLT_DEPTH, "fh_d12")
    # Depth 0: first fault during a uop
    a.wr_sys(WR_STROBE, R0, R0, (1 << 5) | (1 << 4))  # faulted_out=1
    a.wr_sys(WR_EXC_FIRE, R_FLT_VEC, R_FLT_ERR)
    a.bnz(R_TSW_COMM, "fh_d0_tsw")
    a.rd_sys(SYS_MACRO_EIP, R_V_SEIP)
    a.wr_sys(WR_EIP, R_V_SEIP)
    a.wr_sys(WR_STROBE, R0, R0, (1 << 3))             # rollback_ptrs=1
    a.jmp("fh_d0_set")
    a.label("fh_d0_tsw")
    a.rd_sys(SYS_EIP, R_V_SEIP)
    a.label("fh_d0_set")
    a.mov(R_FIRST_FLT, R_FLT_VEC)
    a.li(R_FLT_DEPTH, 1)
    a.mov(R_V_VEC, R_FLT_VEC)
    a.li(R_V_KIND, 1)
    a.mov(R_V_HERR, R_FLT_HERR)
    a.mov(R_V_ERR, R_FLT_ERR)
    a.jmp("vec_start")

    a.label("fh_d12")
    a.beqi(R_FLT_DEPTH, 2, "fh_triple")
    # Depth 1: check Table 9-5 contributory/PF escalation to #DF
    a.mov(R_T0, R_FIRST_FLT)
    a.call("sub_is_contrib")
    a.mov(R_T2, R_T1)  # p_c
    a.mov(R_T0, R_FLT_VEC)
    a.call("sub_is_contrib")
    a.mov(R_T3, R_T1)  # c_c
    a.bz(R_TSW_COMM, "fh_d1_seip_ok")
    a.rd_sys(SYS_EIP, R_V_SEIP)
    a.label("fh_d1_seip_ok")
    # Escalate if (p_c && c_c) || (first==14 && (c_c || flt==14))
    a.bz(R_T2, "fh_d1_chk_pf")
    a.bnz(R_T3, "fh_escalate_df")
    a.label("fh_d1_chk_pf")
    a.bnei(R_FIRST_FLT, 14, "fh_d1_replace")
    a.bnz(R_T3, "fh_escalate_df")
    a.beqi(R_FLT_VEC, 14, "fh_escalate_df")
    a.label("fh_d1_replace")
    a.mov(R_FIRST_FLT, R_FLT_VEC)
    a.mov(R_V_VEC, R_FLT_VEC)
    a.li(R_V_KIND, 1)
    a.mov(R_V_HERR, R_FLT_HERR)
    a.mov(R_V_ERR, R_FLT_ERR)
    a.jmp("vec_start")
    a.label("fh_escalate_df")
    a.li(R_FLT_DEPTH, 2)
    a.li(R_V_VEC, 8)
    a.li(R_V_KIND, 1)
    a.li(R_V_HERR, 1)
    a.mov(R_V_ERR, R0)
    a.jmp("vec_start")

    a.label("fh_triple")
    a.wb_done(branched=1, halted=1, triple=1)

    # =========================================================================
    # VEC_START (Interrupt / Exception Delivery)
    # =========================================================================
    a.label("vec_start")
    # is_soft = (v_kind==2 || v_kind==3) -> v_kind[1] == 1; v_ext = !is_soft
    a.bit_tst(R_T0, R_V_KIND, 1)
    a.li(R_T1, 1)
    a.bxor(R_V_EXT, R_T0, R_T1)
    a.rd_sys(SYS_INFO, R_T1)
    a.rd_sys(SYS_EFLAGS, R_T2)
    a.mov(R_V_FROM_VM, R0)
    a.bbit0(R_T1, 0, "vec_rm")       # !pe -> Real Mode IVT
    a.bbit0(R_T2, EFL_BIT_VM, "vec_pm")
    a.li(R_V_FROM_VM, 1)
    a.jmp("vec_pm")

    # Real Mode IVT
    a.label("vec_rm")
    a.shli(R_T0, R_V_VEC, 2)
    a.ori(R_T1, R_T0, 3)
    a.rd_sys(SYS_IDTR_LIM, R_T2)
    a.bgeu(R_T2, R_T1, "vec_rm_rd")
    a.bnei(R_V_KIND, 1, "vec_rm_lim_flt")
    a.bnei(R_V_VEC, 8, "vec_rm_lim_flt")
    a.wb_done(halted=1, triple=1)
    a.label("vec_rm_lim_flt")
    a.li(R_T3, 13)
    a.bnei(R_V_VEC, 8, "vec_rm_lf2")
    a.li(R_T3, 8)
    a.label("vec_rm_lf2")
    a.fault_reg(R_T3, 0, R0)
    a.label("vec_rm_rd")
    a.rd_sys(SYS_IDTR_BASE, R_T1)
    a.add(R_T0, R_T1, R_T0)
    a.mem_op(0, 0, 1, 1, 1, 0, 4, R_T0)
    a.zext16(R_CG_OFF, R_MRD)
    a.shri(R_CG_SEL, R_MRD, 16)
    a.rd_sys(SYS_EFLAGS, R_PSEQ_PEFL)
    a.mov(R_PSEQ_USE_TSS, R0)
    a.rd_gpr_imm(R_PSEQ_SP, 4)
    a.li(R_PSEQ_WB, 2)
    a.mov(R_PSEQ_SUP, R0)
    a.li(R_PSEQ_MODE, PSEQ_IDT_SAME)
    a.li(R_PSEQ_CNT, 3)
    a.call("sub_push_seq")
    a.wr_sys(WR_GPR, R_PSEQ_SP, R0, 4)
    a.rd_sys(SYS_EFLAGS, R_T0)
    a.li(R_T1, (1 << EFL_BIT_IF) | (1 << EFL_BIT_TF) | (1 << EFL_BIT_RF))
    a.andn(R_T0, R_T0, R_T1)
    a.wr_sys(WR_EFLAGS, R_T0)
    a.wb_seg_imm(ZSEG_CS, WSM_RM, R_CG_SEL)
    a.wr_sys(WR_EIP, R_CG_OFF)
    a.wb_done(branched=1)

    # Protected / V86 Mode IDT
    a.label("vec_pm")
    # idt_err = (v_vec << 3) | 2 | v_ext
    a.shli(R_T3, R_V_VEC, 3)
    a.ori(R_T3, R_T3, 2)
    a.bor(R_T3, R_T3, R_V_EXT)
    a.bz(R_V_FROM_VM, "vec_pm_lim")
    a.bnei(R_V_KIND, 2, "vec_pm_lim")
    a.shri(R_T0, R_T2, 12)
    a.andi(R_T0, R_T0, 3)  # iopl
    a.bgeui(R_T0, 3, "vec_pm_lim")
    a.fault_imm(13, 1, R0)
    a.label("vec_pm_lim")
    a.shli(R_T0, R_V_VEC, 3)
    a.ori(R_T1, R_T0, 7)
    a.rd_sys(SYS_IDTR_LIM, R_T2)
    a.bgeu(R_T2, R_T1, "vec_idt_rd")
    a.fault_imm(13, 1, R_T3)
    a.label("vec_idt_rd")
    a.rd_sys(SYS_IDTR_BASE, R_T1)
    a.add(R_T4, R_T1, R_T0)
    a.mem_op(0, 0, 1, 1, 1, 0, 4, R_T4)
    a.mov(R_CUR_DLO, R_MRD)
    a.addi(R_T4, R_T4, 4)
    a.mem_op(0, 0, 1, 1, 1, 0, 4, R_T4)
    a.mov(R_CUR_DHI, R_MRD)

    # Validate IDT gate descriptor
    a.shli(R_T3, R_V_VEC, 3)
    a.ori(R_T3, R_T3, 2)
    a.bor(R_T3, R_T3, R_V_EXT)  # idt_err
    a.bbit0(R_V_KIND, 1, "vec_idt_tp")  # !is_soft
    a.shri(R_T0, R_CUR_DHI, 13)
    a.andi(R_T0, R_T0, 3)       # gd.dpl
    a.rd_cpl(R_T1)
    a.bgeu(R_T0, R_T1, "vec_idt_tp")
    a.shli(R_T0, R_V_VEC, 3)
    a.ori(R_T0, R_T0, 2)        # I=1, EXT=0
    a.fault_imm(13, 1, R_T0)

    a.label("vec_idt_tp")
    a.bbit1(R_CUR_DHI, 12, "vec_idt_gp3")
    a.shri(R_T0, R_CUR_DHI, 8)
    a.andi(R_T0, R_T0, 0xF)     # gd.tp
    a.beqi(R_T0, 5, "vec_idt_p")
    a.beqi(R_T0, 6, "vec_idt_p")
    a.beqi(R_T0, 7, "vec_idt_p")
    a.beqi(R_T0, 14, "vec_idt_p")
    a.beqi(R_T0, 15, "vec_idt_p")
    a.label("vec_idt_gp3")
    a.fault_imm(13, 1, R_T3)

    a.label("vec_idt_p")
    a.bbit1(R_CUR_DHI, 15, "vec_idt_disp")
    a.fault_imm(11, 1, R_T3)

    a.label("vec_idt_disp")
    a.beqi(R_T0, 5, "vec_idt_tg")
    # Interrupt (6/14) or Trap (7/15) Gate
    a.li(R_T1, 14)
    a.ltu(R_T2, R_T0, R_T1)
    a.li(R_T1, 1)
    a.bxor(R_V_GATE32, R_T2, R_T1)  # tp >= 14
    a.mov(R_V_INTG, R0)
    a.beqi(R_T0, 6, "vec_is_ig")
    a.bnei(R_T0, 14, "vec_ig_done")
    a.label("vec_is_ig")
    a.li(R_V_INTG, 1)
    a.label("vec_ig_done")
    a.shri(R_CG_SEL, R_CUR_DLO, 16)
    a.zext16(R_CG_OFF, R_CUR_DLO)
    a.bz(R_V_GATE32, "vec_off_ok")
    a.merge16(R_CG_OFF, R_CUR_DHI, R_CUR_DLO)
    a.label("vec_off_ok")
    a.mask_sel(R_T0, R_CG_SEL)
    a.bnz(R_T0, "vec_rd_cs")
    a.fault_imm(13, 1, R_V_EXT)
    a.label("vec_rd_cs")
    a.mov(R_SUB_SEL, R_CG_SEL)
    a.mov(R_SUB_EXT, R_V_EXT)
    a.li(R_SUB_LIMV, 13)
    a.call("sub_read_desc")
    # Validate IDT CS
    a.mov(R_CD_LO, R_CUR_DLO)
    a.mov(R_CD_HI, R_CUR_DHI)
    a.mov(R_CD_LIN, R_CUR_DLIN)
    a.mask_sel(R_T3, R_CG_SEL)
    a.bor(R_T3, R_T3, R_V_EXT)  # cerr
    a.bbit0(R_CD_HI, 12, "vec_idt_gp3")
    a.bbit0(R_CD_HI, 11, "vec_idt_gp3")
    a.shri(R_T0, R_CD_HI, 13)
    a.andi(R_T0, R_T0, 3)       # cs dpl
    a.rd_cpl(R_T1)
    a.bltu(R_T1, R_T0, "vec_idt_gp3")  # dpl > cpl
    a.bz(R_V_FROM_VM, "vec_cs_p")
    a.bbit1(R_CD_HI, 10, "vec_idt_gp3")
    a.bnz(R_T0, "vec_idt_gp3")
    a.label("vec_cs_p")
    a.bbit1(R_CD_HI, 15, "vec_cs_pefl")
    a.fault_imm(11, 1, R_T3)

    a.label("vec_cs_pefl")
    a.rd_sys(SYS_EFLAGS, R_T2)
    a.li(R_T4, EFL_486_MASK)
    a.band(R_T2, R_T2, R_T4)
    a.ori(R_PSEQ_PEFL, R_T2, EFL_FIXED)
    a.bnei(R_V_KIND, 1, "vec_pefl_ok")
    a.beqi(R_V_VEC, 1, "vec_pefl_ok")
    a.li(R_T4, 1 << EFL_BIT_RF)
    a.bor(R_PSEQ_PEFL, R_PSEQ_PEFL, R_T4)
    a.label("vec_pefl_ok")

    a.bnz(R_V_FROM_VM, "vec_go_tss0")
    a.bbit1(R_CD_HI, 10, "vec_same_priv")  # conforming
    a.beq(R_T0, R_T1, "vec_same_priv")     # dpl == cpl
    # Inner priv stack switch
    a.mov(R_TSS_CPL, R_T0)
    a.jmp("vec_go_tss")
    a.label("vec_go_tss0")
    a.mov(R_TSS_CPL, R0)
    a.label("vec_go_tss")
    a.mov(R_TSS_EXT, R_V_EXT)
    a.call("sub_load_tss_stack")
    a.desc_lim(R_T2, R_CD_LO, R_CD_HI)
    a.bgeu(R_T2, R_CG_OFF, "vec_tss_push")
    a.fault_imm(13, 1, R_V_EXT)
    a.label("vec_tss_push")
    a.li(R_PSEQ_USE_TSS, 1)
    a.mov(R_PSEQ_SP, R_TSS_OUT_ESP)
    a.li(R_PSEQ_WB, 2)
    a.bz(R_V_GATE32, "vec_twb_ok")
    a.li(R_PSEQ_WB, 4)
    a.label("vec_twb_ok")
    a.bnz(R_V_FROM_VM, "vec_push_vm")
    a.shri(R_T0, R_CD_HI, 13)
    a.andi(R_T0, R_T0, 3)
    a.li(R_T1, 3)
    a.ltu(R_PSEQ_SUP, R_T0, R_T1)
    a.li(R_PSEQ_MODE, PSEQ_IDT_PRIV)
    a.addi(R_PSEQ_CNT, R_V_HERR, 5)
    a.jmp("vec_do_push")
    a.label("vec_push_vm")
    a.li(R_PSEQ_SUP, 1)
    a.li(R_PSEQ_MODE, PSEQ_IDT_VM)
    a.addi(R_PSEQ_CNT, R_V_HERR, 9)
    a.jmp("vec_do_push")

    a.label("vec_same_priv")
    a.desc_lim(R_T2, R_CD_LO, R_CD_HI)
    a.bgeu(R_T2, R_CG_OFF, "vec_sp_push")
    a.fault_imm(13, 1, R_V_EXT)
    a.label("vec_sp_push")
    a.mov(R_PSEQ_USE_TSS, R0)
    a.rd_gpr_imm(R_PSEQ_SP, 4)
    a.li(R_PSEQ_WB, 2)
    a.bz(R_V_GATE32, "vec_swb_ok")
    a.li(R_PSEQ_WB, 4)
    a.label("vec_swb_ok")
    a.rd_cpl(R_T0)
    a.li(R_T1, 3)
    a.ltu(R_PSEQ_SUP, R_T0, R_T1)
    a.li(R_PSEQ_MODE, PSEQ_IDT_SAME)
    a.addi(R_PSEQ_CNT, R_V_HERR, 3)

    a.label("vec_do_push")
    a.call("sub_push_seq")
    a.mov(R_T0, R_CD_LIN)
    a.shri(R_T1, R_CD_HI, 8)
    a.andi(R_T1, R_T1, 0xFF)
    a.li(R_T2, 1)
    a.call("sub_mark_acc")
    # Commit SS & CPL if stack switched (pseq_use_tss==1)
    a.rd_cpl(R_T1)  # default ncpl = cpl
    a.bz(R_PSEQ_USE_TSS, "vec_fin_cs")
    a.bz(R_V_FROM_VM, "vec_fin_ss")
    a.wr_sys(WR_SEG_NULL_MASK, R0, R0, (1 << ZSEG_ES) | (1 << ZSEG_DS) | (1 << ZSEG_FS) | (1 << ZSEG_GS))
    a.label("vec_fin_ss")
    a.mask_sel(R_T0, R_TSS_SS)
    a.bor(R_T0, R_T0, R_TSS_CPL)
    a.wr_sys(WR_STAGE_DESC, R_TSS_DLO, R_TSS_DHI)
    a.wb_seg_imm(ZSEG_SS, WSM_CS, R_T0)
    a.mov(R_T1, R_TSS_CPL)  # ncpl = 0 (VM) or cd.dpl
    a.wr_sys(WR_CPL, R_T1)
    a.label("vec_fin_cs")
    a.wr_sys(WR_GPR, R_PSEQ_SP, R0, 4)
    a.mask_sel(R_T0, R_CG_SEL)
    a.bor(R_T0, R_T0, R_T1)
    a.wr_sys(WR_STAGE_DESC, R_CD_LO, R_CD_HI)
    a.wb_seg_imm(ZSEG_CS, WSM_CS, R_T0)
    a.wr_sys(WR_EIP, R_CG_OFF)
    a.li(R_T2, (1 << EFL_BIT_TF) | (1 << EFL_BIT_NT) | (1 << EFL_BIT_RF))
    a.bz(R_V_FROM_VM, "vec_clrm1")
    a.li(R_T3, 1 << EFL_BIT_VM)
    a.bor(R_T2, R_T2, R_T3)
    a.label("vec_clrm1")
    a.bz(R_V_INTG, "vec_clrm2")
    a.ori(R_T2, R_T2, 1 << EFL_BIT_IF)
    a.label("vec_clrm2")
    a.rd_sys(SYS_EFLAGS, R_T0)
    a.andn(R_T0, R_T0, R_T2)
    a.wr_sys(WR_EFLAGS, R_T0)
    a.wb_done(branched=1)

    # IDT Task Gate
    a.label("vec_idt_tg")
    a.shri(R_CG_SEL, R_CUR_DLO, 16)
    a.mask_sel(R_T3, R_CG_SEL)
    a.bor(R_T3, R_T3, R_V_EXT)
    a.mask_sel(R_T0, R_CG_SEL)
    a.bz(R_T0, "vec_idt_gp3")
    a.bbit1(R_CG_SEL, 2, "vec_idt_gp3")
    a.mov(R_SUB_SEL, R_CG_SEL)
    a.mov(R_SUB_EXT, R_V_EXT)
    a.li(R_SUB_LIMV, 13)
    a.call("sub_read_desc")
    a.bbit1(R_CUR_DHI, 12, "vec_tg_gp")
    a.shri(R_T0, R_CUR_DHI, 8)
    a.andi(R_T0, R_T0, 0xF)
    a.beqi(R_T0, 1, "vec_tg_ok")
    a.beqi(R_T0, 9, "vec_tg_ok")
    a.label("vec_tg_gp")
    a.mask_sel(R_T3, R_CG_SEL)
    a.bor(R_T3, R_T3, R_V_EXT)
    a.fault_imm(13, 1, R_T3)
    a.label("vec_tg_ok")
    a.mov(R_CD_LO, R_CUR_DLO)
    a.mov(R_CD_HI, R_CUR_DHI)
    a.mov(R_CD_LIN, R_CUR_DLIN)
    a.li(R_TSW_REASON, 2)
    a.mov(R_TSW_EXT, R_V_EXT)
    a.mov(R_TSW_PERR, R_V_HERR)
    a.jmp("tsw_start")

    # =========================================================================
    # TSW_START (Hardware 286/386 Task Switch)
    # =========================================================================
    a.label("tsw_start")
    a.bit_tst(R_TSW_NEW32, R_CD_HI, 11)
    a.rd_seg_imm(SYS_SEG_SEL, R_T0, ZSEG_TR)
    a.li(R_T1, 0xFFF8)
    a.band(R_T0, R_T0, R_T1)
    a.rd_sys(SYS_GDTR_BASE, R_T1)
    a.add(R_TSW_OLD_DLIN, R_T1, R_T0)
    a.mask_sel(R_T3, R_CG_SEL)
    a.bor(R_T3, R_T3, R_TSW_EXT)
    a.bbit1(R_CD_HI, 15, "tsw_lim_chk")
    a.fault_imm(11, 1, R_T3)
    a.label("tsw_lim_chk")
    a.desc_lim(R_T0, R_CD_LO, R_CD_HI)
    a.li(R_T1, 0x2A)
    a.bz(R_TSW_NEW32, "tsw_min_ok")
    a.li(R_T1, 0x66)
    a.label("tsw_min_ok")
    a.bgeu(R_T0, R_T1, "tsw_save_init")
    a.fault_imm(10, 1, R_T3)

    # Save outgoing TSS (steps 0..15 for 386, 0..13 for 286)
    a.label("tsw_save_init")
    a.mov(R_TSW_STEP, R0)
    a.label("tsw_save_lp")
    a.rd_seg_imm(SYS_SEG_FLAGS, R_T4, ZSEG_TR)
    a.bit_tst(R_T4, R_T4, 15)  # old32
    a.li(R_T0, 14)
    a.bz(R_T4, "tsw_sv_lim")
    a.li(R_T0, 16)
    a.label("tsw_sv_lim")
    a.bgeu(R_TSW_STEP, R_T0, "tsw_load_init")
    # Compute value -> R_T2
    a.bz(R_TSW_STEP, "tsw_sv_eip")
    a.beqi(R_TSW_STEP, 1, "tsw_sv_efl")
    a.bltui(R_TSW_STEP, 10, "tsw_sv_gpr")
    a.subi(R_T0, R_TSW_STEP, 10)
    a.rd_sys(SYS_SEG_SEL, R_T2, R_T0)
    a.jmp("tsw_sv_addr")
    a.label("tsw_sv_eip")
    a.mov(R_T2, R_NEXT_EIP)
    a.bnei(R_TSW_REASON, 2, "tsw_sv_addr")
    a.mov(R_T2, R_V_SEIP)
    a.jmp("tsw_sv_addr")
    a.label("tsw_sv_efl")
    a.rd_sys(SYS_EFLAGS, R_T2)
    a.bnei(R_TSW_REASON, 3, "tsw_sv_efl2")
    a.li(R_T0, 1 << EFL_BIT_NT)
    a.andn(R_T2, R_T2, R_T0)
    a.jmp("tsw_sv_addr")
    a.label("tsw_sv_efl2")
    a.bnei(R_TSW_REASON, 2, "tsw_sv_addr")
    a.bnei(R_V_KIND, 1, "tsw_sv_addr")
    a.beqi(R_V_VEC, 1, "tsw_sv_addr")
    a.li(R_T0, 1 << EFL_BIT_RF)
    a.bor(R_T2, R_T2, R_T0)
    a.jmp("tsw_sv_addr")
    a.label("tsw_sv_gpr")
    a.subi(R_T0, R_TSW_STEP, 2)
    a.rd_sys(SYS_GPR, R_T2, R_T0)

    # Compute offset -> R_T1, bytes -> R_T3
    a.label("tsw_sv_addr")
    a.bz(R_T4, "tsw_sv_o286")
    # 386 TSS save
    a.li(R_T3, 4)
    a.bz(R_TSW_STEP, "tsw_sv3_0")
    a.beqi(R_TSW_STEP, 1, "tsw_sv3_1")
    a.bltui(R_TSW_STEP, 10, "tsw_sv3_g")
    a.li(R_T3, 2)
    a.subi(R_T1, R_TSW_STEP, 10)
    a.shli(R_T1, R_T1, 2)
    a.addi(R_T1, R_T1, 0x48)
    a.jmp("tsw_sv_wr")
    a.label("tsw_sv3_0"); a.li(R_T1, 0x20); a.jmp("tsw_sv_wr")
    a.label("tsw_sv3_1"); a.li(R_T1, 0x24); a.jmp("tsw_sv_wr")
    a.label("tsw_sv3_g")
    a.subi(R_T1, R_TSW_STEP, 2)
    a.shli(R_T1, R_T1, 2)
    a.addi(R_T1, R_T1, 0x28)
    a.jmp("tsw_sv_wr")

    # 286 TSS save
    a.label("tsw_sv_o286")
    a.li(R_T3, 2)
    a.shli(R_T1, R_TSW_STEP, 1)
    a.addi(R_T1, R_T1, 0x0E)  # 0->0E, 1->10, 2..9->12..20, 10..13->22..28! Exact!

    a.label("tsw_sv_wr")
    a.rd_seg_imm(SYS_SEG_BASE, R_T0, ZSEG_TR)
    a.add(R_T0, R_T0, R_T1)
    a.li(R_T1, 1)
    a.wr_sys(WR_MEM_CFG, R_T1, R_T3)  # sup=1, bytes=R_T3
    a.mem_op(1, 1, 1, 1, 1, 0, 0, R_T0, R_T2)
    a.addi(R_TSW_STEP, R_TSW_STEP, 1)
    a.jmp("tsw_save_lp")

    # Read incoming TSS (386: 0..18, 286: 0..14)
    a.label("tsw_load_init")
    a.mov(R_TSW_STEP, R0)
    a.label("tsw_load_lp")
    a.li(R_T0, 15)
    a.bz(R_TSW_NEW32, "tsw_ld_lim")
    a.li(R_T0, 19)
    a.label("tsw_ld_lim")
    a.bgeu(R_TSW_STEP, R_T0, "tsw_busy_phase")
    a.bz(R_TSW_NEW32, "tsw_ld_o286")
    # 386 TSS load offset/bytes
    a.li(R_T3, 4)
    a.bltui(R_TSW_STEP, 11, "tsw_ld3_lo")
    a.li(R_T3, 2)
    a.bltui(R_TSW_STEP, 17, "tsw_ld3_s")
    a.beqi(R_TSW_STEP, 17, "tsw_ld3_17")
    a.li(R_T1, 0x64); a.jmp("tsw_ld_rd")
    a.label("tsw_ld3_17"); a.li(R_T1, 0x60); a.jmp("tsw_ld_rd")
    a.label("tsw_ld3_s")
    a.subi(R_T1, R_TSW_STEP, 11)
    a.shli(R_T1, R_T1, 2)
    a.addi(R_T1, R_T1, 0x48); a.jmp("tsw_ld_rd")
    a.label("tsw_ld3_lo")
    a.shli(R_T1, R_TSW_STEP, 2)
    a.addi(R_T1, R_T1, 0x1C); a.jmp("tsw_ld_rd")  # 0->1C, 1->20, 2->24, 3..10->28..44! Exact!

    a.label("tsw_ld_o286")
    a.li(R_T3, 2)
    a.shli(R_T1, R_TSW_STEP, 1)
    a.addi(R_T1, R_T1, 0x0E)  # 0->0E..14->2A! Exact!

    a.label("tsw_ld_rd")
    a.desc_base(R_T0, R_CD_LO, R_CD_HI)
    a.add(R_T0, R_T0, R_T1)
    a.li(R_T1, 1)
    a.wr_sys(WR_MEM_CFG, R_T1, R_T3)
    a.mem_op(0, 1, 1, 1, 1, 0, 0, R_T0)
    # Store loaded word
    a.bz(R_TSW_NEW32, "tsw_ld_s286")
    a.bz(R_TSW_STEP, "tsw_ld3_w0")
    a.beqi(R_TSW_STEP, 1, "tsw_ld3_w1")
    a.beqi(R_TSW_STEP, 2, "tsw_ld3_w2")
    a.bltui(R_TSW_STEP, 11, "tsw_ld3_wg")
    a.bltui(R_TSW_STEP, 17, "tsw_ld3_ws")
    a.beqi(R_TSW_STEP, 17, "tsw_ld3_w17")
    a.andi(R_TSW_NTRAP, R_MRD, 1); a.jmp("tsw_ld_nxt")
    a.label("tsw_ld3_w0"); a.mov(R_OUT_ESP, R_MRD); a.jmp("tsw_ld_nxt")
    a.label("tsw_ld3_w1"); a.mov(R_CG_OFF, R_MRD); a.jmp("tsw_ld_nxt")
    a.label("tsw_ld3_w2"); a.mov(R_TSW_NEFL, R_MRD); a.jmp("tsw_ld_nxt")
    a.label("tsw_ld3_wg")
    a.addi(R_T0, R_TSW_STEP, 32 - 3)
    a.st_idx(R_T0, R_MRD); a.jmp("tsw_ld_nxt")
    a.label("tsw_ld3_ws")
    a.addi(R_T0, R_TSW_STEP, 40 - 11)
    a.zext16(R_T1, R_MRD)
    a.st_idx(R_T0, R_T1); a.jmp("tsw_ld_nxt")
    a.label("tsw_ld3_w17")
    a.zext16(R_TSW_NLDT, R_MRD); a.jmp("tsw_ld_nxt")

    a.label("tsw_ld_s286")
    a.bz(R_TSW_STEP, "tsw_ld2_w0")
    a.beqi(R_TSW_STEP, 1, "tsw_ld2_w1")
    a.bltui(R_TSW_STEP, 10, "tsw_ld2_wg")
    a.bltui(R_TSW_STEP, 14, "tsw_ld2_ws")
    a.zext16(R_TSW_NLDT, R_MRD); a.jmp("tsw_ld_nxt")
    a.label("tsw_ld2_w0")
    a.zext16(R_CG_OFF, R_MRD)
    a.mov(R_TSW_NTRAP, R0)
    a.li(R_T0, 44); a.st_idx(R_T0, R0)  # FS=0
    a.li(R_T0, 45); a.st_idx(R_T0, R0)  # GS=0
    a.jmp("tsw_ld_nxt")
    a.label("tsw_ld2_w1"); a.zext16(R_TSW_NEFL, R_MRD); a.jmp("tsw_ld_nxt")
    a.label("tsw_ld2_wg")
    a.subi(R_T1, R_TSW_STEP, 2)
    a.rd_sys(SYS_GPR, R_T2, R_T1)
    a.merge16(R_T2, R_T2, R_MRD)
    a.addi(R_T0, R_T1, 32)
    a.st_idx(R_T0, R_T2); a.jmp("tsw_ld_nxt")
    a.label("tsw_ld2_ws")
    a.addi(R_T0, R_TSW_STEP, 40 - 10)
    a.zext16(R_T1, R_MRD)
    a.st_idx(R_T0, R_T1)
    a.label("tsw_ld_nxt")
    a.addi(R_TSW_STEP, R_TSW_STEP, 1)
    a.jmp("tsw_load_lp")

    # Clear old busy bit (JMP/IRET), set new busy bit (!IRET), write back-link (CALL/INT)
    a.label("tsw_busy_phase")
    a.beqi(R_TSW_REASON, 1, "tsw_set_new_bsy")
    a.beqi(R_TSW_REASON, 2, "tsw_set_new_bsy")
    a.rd_seg_imm(SYS_SEG_SEL, R_T0, ZSEG_TR)
    a.mask_sel(R_T0, R_T0)
    a.bz(R_T0, "tsw_after_old_clr")
    a.addi(R_T0, R_TSW_OLD_DLIN, 4)
    a.mem_op(0, 0, 1, 1, 0, 0, 4, R_T0)  # auto_flt=0
    a.rd_sys(SYS_MEM_FLT, R_T0)
    a.bbit1(R_T0, 8, "tsw_after_old_clr")
    a.shri(R_T1, R_MRD, 8)
    a.andi(R_T1, R_T1, 0xFD)  # clear busy bit 1
    a.addi(R_T0, R_TSW_OLD_DLIN, 5)
    a.mem_op(1, 0, 1, 1, 0, 0, 1, R_T0, R_T1)
    a.label("tsw_after_old_clr")
    a.beqi(R_TSW_REASON, 3, "tsw_commit_core")
    a.label("tsw_set_new_bsy")
    a.shri(R_T1, R_CD_HI, 8)
    a.andi(R_T1, R_T1, 0xFF)
    a.ori(R_T1, R_T1, 2)
    a.addi(R_T0, R_CD_LIN, 5)
    a.mem_op(1, 0, 1, 1, 1, 0, 1, R_T0, R_T1)
    a.bz(R_TSW_REASON, "tsw_commit_core")
    # Write back-link (TR.sel) at new TSS base + 0
    a.desc_base(R_T0, R_CD_LO, R_CD_HI)
    a.rd_seg_imm(SYS_SEG_SEL, R_T1, ZSEG_TR)
    a.mem_op(1, 0, 1, 1, 1, 0, 2, R_T0, R_T1)

    # Commit core state: TR, CR3, CR0.TS, DR7, EFLAGS, EIP, GPR[0..7]
    a.label("tsw_commit_core")
    a.li(R_T0, EFL_486_MASK)
    a.band(R_TSW_NEFL, R_TSW_NEFL, R_T0)
    a.ori(R_TSW_NEFL, R_TSW_NEFL, EFL_FIXED)
    a.bz(R_TSW_REASON, "tsw_nt_ok")
    a.beqi(R_TSW_REASON, 3, "tsw_nt_ok")
    a.li(R_T0, 1 << EFL_BIT_NT)
    a.bor(R_TSW_NEFL, R_TSW_NEFL, R_T0)
    a.label("tsw_nt_ok")
    a.li(R_TSW_COMM, 1)
    a.mask_sel(R_T0, R_CG_SEL)
    a.wr_sys(WR_STAGE_DESC, R_CD_LO, R_CD_HI)
    a.wb_seg_imm(ZSEG_TR, WSM_BSY, R_T0)
    a.bz(R_TSW_NEW32, "tsw_nocr3")
    a.wr_sys(WR_CR3, R_OUT_ESP, R0, 1)  # tlb_flush=1
    a.label("tsw_nocr3")
    a.wr_sys(WR_STROBE, R0, R0, (1 << 0) | (1 << 2))  # cr0_ts=1, dr7_clr=1
    a.wr_sys(WR_EFLAGS, R_TSW_NEFL)
    a.wr_sys(WR_EIP, R_CG_OFF)
    a.mov(R_K, R0)
    a.label("tsw_gpr_lp")
    a.addi(R_T0, R_K, 32)
    a.ld_idx(R_T1, R_T0)
    a.wr_sys(WR_GPR, R_T1, R_K)
    a.beqi(R_K, 7, "tsw_ldt_start")
    a.addi(R_K, R_K, 1)
    a.jmp("tsw_gpr_lp")

    # Load LDTR
    a.label("tsw_ldt_start")
    a.mask_sel(R_T3, R_TSW_NLDT)
    a.bnz(R_T3, "tsw_ldt_nn")
    a.wb_seg_imm(ZSEG_LDTR, WSM_NULL, R_TSW_NLDT)
    a.jmp("tsw_seg_start")
    a.label("tsw_ldt_nn")
    a.bbit1(R_TSW_NLDT, 2, "tsw_ldt_flt")
    a.mov(R_SUB_SEL, R_TSW_NLDT)
    a.li(R_SUB_EXT, 1)
    a.li(R_SUB_LIMV, 10)
    a.call("sub_read_desc")
    a.bbit1(R_CUR_DHI, 12, "tsw_ldt_flt")
    a.shri(R_T0, R_CUR_DHI, 8)
    a.andi(R_T0, R_T0, 0xF)
    a.bnei(R_T0, 2, "tsw_ldt_flt")
    a.bbit0(R_CUR_DHI, 15, "tsw_ldt_flt")
    a.wr_sys(WR_STAGE_DESC, R_CUR_DLO, R_CUR_DHI)
    a.wb_seg_imm(ZSEG_LDTR, WSM_DATA, R_TSW_NLDT)
    a.jmp("tsw_seg_start")
    a.label("tsw_ldt_flt")
    a.mask_sel(R_T3, R_TSW_NLDT)
    a.fault_imm(10, 1, R_T3)

    # Load Segments (V86 vs PM)
    a.label("tsw_seg_start")
    a.bz(R_TSW_NEW32, "tsw_pm_segs")
    a.bbit0(R_TSW_NEFL, EFL_BIT_VM, "tsw_pm_segs")
    a.mov(R_K, R0)
    a.label("tsw_v86_lp")
    a.addi(R_T0, R_K, 40)
    a.ld_idx(R_T1, R_T0)
    a.wb_seg_reg(R_K, WSM_V86, R_T1)
    a.beqi(R_K, 5, "tsw_v86_cpl")
    a.addi(R_K, R_K, 1)
    a.jmp("tsw_v86_lp")
    a.label("tsw_v86_cpl")
    a.li(R_T0, 3)
    a.wr_sys(WR_CPL, R_T0)
    a.jmp("tsw_fin_chk")

    # PM CS
    a.label("tsw_pm_segs")
    a.li(R_T0, 41)
    a.ld_idx(R_SUB_SEL, R_T0)
    a.mask_sel(R_T3, R_SUB_SEL)
    a.bnz(R_T3, "tsw_cs_rd")
    a.fault_imm(10, 1, R0)
    a.label("tsw_cs_rd")
    a.li(R_SUB_EXT, 1)
    a.li(R_SUB_LIMV, 10)
    a.call("sub_read_desc")
    a.mask_sel(R_T3, R_SUB_SEL)
    a.bbit0(R_CUR_DHI, 12, "tsw_ts_t3")
    a.bbit0(R_CUR_DHI, 11, "tsw_ts_t3")
    a.bbit0(R_CUR_DHI, 15, "tsw_ts_t3")
    a.shri(R_T0, R_CUR_DHI, 13)
    a.andi(R_T0, R_T0, 3)        # dpl
    a.andi(R_T1, R_SUB_SEL, 3)   # rpl
    a.bbit1(R_CUR_DHI, 10, "tsw_cs_cf")
    a.bne(R_T0, R_T1, "tsw_ts_t3")
    a.jmp("tsw_cs_ok")
    a.label("tsw_cs_cf")
    a.bltu(R_T1, R_T0, "tsw_ts_t3")
    a.label("tsw_cs_ok")
    a.wr_sys(WR_CPL, R_T1)
    a.wr_sys(WR_STAGE_DESC, R_CUR_DLO, R_CUR_DHI)
    a.wb_seg_imm(ZSEG_CS, WSM_CS, R_SUB_SEL)
    a.mov(R_T0, R_CUR_DLIN)
    a.shri(R_T1, R_CUR_DHI, 8)
    a.andi(R_T1, R_T1, 0xFF)
    a.li(R_T2, 1)
    a.call("sub_mark_acc")

    # PM SS
    a.li(R_T0, 42)
    a.ld_idx(R_SUB_SEL, R_T0)
    a.mask_sel(R_T3, R_SUB_SEL)
    a.bz(R_T3, "tsw_ts_t3")
    a.andi(R_T0, R_SUB_SEL, 3)
    a.rd_cpl(R_T1)
    a.bne(R_T0, R_T1, "tsw_ts_t3")
    a.li(R_SUB_EXT, 1)
    a.li(R_SUB_LIMV, 10)
    a.call("sub_read_desc")
    a.mask_sel(R_T3, R_SUB_SEL)
    a.bbit0(R_CUR_DHI, 12, "tsw_ts_t3")
    a.bbit1(R_CUR_DHI, 11, "tsw_ts_t3")
    a.bbit0(R_CUR_DHI, 9, "tsw_ts_t3")
    a.bbit0(R_CUR_DHI, 15, "tsw_ts_t3")
    a.shri(R_T0, R_CUR_DHI, 13)
    a.andi(R_T0, R_T0, 3)
    a.rd_cpl(R_T1)
    a.bne(R_T0, R_T1, "tsw_ts_t3")
    a.wr_sys(WR_STAGE_DESC, R_CUR_DLO, R_CUR_DHI)
    a.wb_seg_imm(ZSEG_SS, WSM_CS, R_SUB_SEL)
    a.mov(R_T0, R_CUR_DLIN)
    a.shri(R_T1, R_CUR_DHI, 8)
    a.andi(R_T1, R_T1, 0xFF)
    a.li(R_T2, 1)
    a.call("sub_mark_acc")

    # PM Data Segs: ES(0), DS(3), FS(4), GS(5)
    a.mov(R_K, R0)
    a.label("tsw_ds_lp")
    a.bgeui(R_K, 4, "tsw_fin_chk")
    a.mov(R_T4, R0)  # sidx = 0 (ES)
    a.bz(R_K, "tsw_ds_s_ok")
    a.addi(R_T4, R_K, 2)  # 1->3(DS), 2->4(FS), 3->5(GS)
    a.label("tsw_ds_s_ok")
    a.addi(R_T0, R_T4, 40)
    a.ld_idx(R_SUB_SEL, R_T0)
    a.mask_sel(R_T3, R_SUB_SEL)
    a.bnz(R_T3, "tsw_ds_rd")
    a.wb_seg_reg(R_T4, WSM_NULL, R_SUB_SEL)
    a.jmp("tsw_ds_nxt")
    a.label("tsw_ds_rd")
    a.li(R_SUB_EXT, 1)
    a.li(R_SUB_LIMV, 10)
    a.call("sub_read_desc")
    a.mask_sel(R_T3, R_SUB_SEL)
    a.bbit0(R_CUR_DHI, 12, "tsw_ts_t3")
    a.bbit0(R_CUR_DHI, 15, "tsw_ts_t3")
    a.bbit0(R_CUR_DHI, 11, "tsw_ds_priv")
    a.bbit0(R_CUR_DHI, 9, "tsw_ts_t3")
    a.bbit1(R_CUR_DHI, 10, "tsw_ds_ok")
    a.label("tsw_ds_priv")
    a.shri(R_T0, R_CUR_DHI, 13)
    a.andi(R_T0, R_T0, 3)
    a.rd_cpl(R_T1)
    a.bltu(R_T0, R_T1, "tsw_ts_t3")
    a.andi(R_T1, R_SUB_SEL, 3)
    a.bltu(R_T0, R_T1, "tsw_ts_t3")
    a.label("tsw_ds_ok")
    # Recompute sidx in R_T4 (clobbered by sub_read_desc? No, check! Recompute cheaply anyway!)
    a.mov(R_T4, R0)
    a.bz(R_K, "tsw_ds_wb")
    a.addi(R_T4, R_K, 2)
    a.label("tsw_ds_wb")
    a.wr_sys(WR_STAGE_DESC, R_CUR_DLO, R_CUR_DHI)
    a.wb_seg_reg(R_T4, WSM_CS, R_SUB_SEL)
    a.mov(R_T0, R_CUR_DLIN)
    a.shri(R_T1, R_CUR_DHI, 8)
    a.andi(R_T1, R_T1, 0xFF)
    a.li(R_T2, 1)
    a.call("sub_mark_acc")
    a.label("tsw_ds_nxt")
    a.addi(R_K, R_K, 1)
    a.jmp("tsw_ds_lp")

    a.label("tsw_ts_t3")
    a.fault_imm(10, 1, R_T3)

    # Task switch final check: EIP vs CS.limit, optional error code push, optional T-bit #DB
    a.label("tsw_fin_chk")
    a.rd_seg_imm(SYS_SEG_LIM, R_T0, ZSEG_CS)
    a.bgeu(R_T0, R_CG_OFF, "tsw_fin_err")
    a.fault_imm(13, 1, R0)
    a.label("tsw_fin_err")
    a.bz(R_TSW_PERR, "tsw_fin_trap")
    a.mov(R_PSEQ_USE_TSS, R0)
    a.rd_gpr_imm(R_PSEQ_SP, 4)
    a.li(R_PSEQ_WB, 2)
    a.bz(R_TSW_NEW32, "tsw_pe_wb")
    a.li(R_PSEQ_WB, 4)
    a.label("tsw_pe_wb")
    a.li(R_PSEQ_SUP, 1)
    a.li(R_PSEQ_MODE, PSEQ_TSW_ERR)
    a.li(R_PSEQ_CNT, 1)
    a.call("sub_push_seq")
    a.wr_sys(WR_GPR, R_PSEQ_SP, R0, 4)
    a.label("tsw_fin_trap")
    a.bz(R_TSW_NEW32, "tsw_done_ok")
    a.bz(R_TSW_NTRAP, "tsw_done_ok")
    a.wr_sys(WR_STROBE, R0, R0, (1 << 1))  # dr6_or=1
    a.mov(R_TSW_NTRAP, R0)
    a.li(R_V_VEC, 1)
    a.li(R_V_KIND, 1)
    a.mov(R_V_HERR, R0)
    a.mov(R_V_ERR, R0)
    a.mov(R_V_SEIP, R_CG_OFF)
    a.jmp("vec_start")
    a.label("tsw_done_ok")
    a.wb_done(branched=1)

    # =========================================================================
    # SUBROUTINES
    # =========================================================================

    # sub_check_dtbl(R_SUB_SEL) -> R_T0=ok (1/0), R_T1=dlin (clobbers R_T0,R_T1,R_T5)
    a.label("sub_check_dtbl")
    a.bbit1(R_SUB_SEL, 2, "chk_ldt")
    a.rd_sys(SYS_GDTR_BASE, R_T1)
    a.rd_sys(SYS_GDTR_LIM, R_T0)
    a.jmp("chk_dtbl_lim")
    a.label("chk_ldt")
    a.rd_seg_imm(SYS_SEG_SEL, R_T0, ZSEG_LDTR)
    a.mask_sel(R_T0, R_T0)
    a.bz(R_T0, "chk_dtbl_bad")
    a.rd_seg_imm(SYS_SEG_FLAGS, R_T0, ZSEG_LDTR)
    a.bbit0(R_T0, 8, "chk_dtbl_bad")
    a.rd_seg_imm(SYS_SEG_BASE, R_T1, ZSEG_LDTR)
    a.rd_seg_imm(SYS_SEG_LIM, R_T0, ZSEG_LDTR)
    a.label("chk_dtbl_lim")
    a.li(R_T5, 0xFFF8)
    a.band(R_T5, R_SUB_SEL, R_T5)
    a.add(R_T1, R_T1, R_T5)         # dlin = base + (sel & 0xFFF8)
    a.ori(R_T5, R_T5, 7)            # end = (sel & 0xFFF8) | 7
    a.bltu(R_T0, R_T5, "chk_dtbl_bad")
    a.li(R_T0, 1)
    a.ret()
    a.label("chk_dtbl_bad")
    a.mov(R_T0, R0)
    a.ret()

    # sub_read_desc(R_SUB_SEL, R_SUB_EXT, R_SUB_LIMV) -> R_CUR_DLO, R_CUR_DHI, R_CUR_DLIN
    a.label("sub_read_desc")
    a.call("sub_check_dtbl")
    a.bnz(R_T0, "srd_ok")
    a.mask_sel(R_T0, R_SUB_SEL)
    a.bor(R_T0, R_T0, R_SUB_EXT)
    a.fault_reg(R_SUB_LIMV, 1, R_T0)
    a.label("srd_ok")
    a.mov(R_CUR_DLIN, R_T1)
    a.mem_op(0, 0, 1, 1, 1, 0, 4, R_CUR_DLIN)
    a.mov(R_CUR_DLO, R_MRD)
    a.addi(R_T0, R_CUR_DLIN, 4)
    a.mem_op(0, 0, 1, 1, 1, 0, 4, R_T0)
    a.mov(R_CUR_DHI, R_MRD)
    a.ret()

    # sub_mark_acc(R_T0=dlin, R_T1=dacc, R_T2=or_mask)
    a.label("sub_mark_acc")
    a.bor(R_T3, R_T1, R_T2)
    a.beq(R_T3, R_T1, "sma_ret")
    a.addi(R_T0, R_T0, 5)
    a.mem_op(1, 0, 1, 1, 1, 0, 1, R_T0, R_T3)
    a.label("sma_ret")
    a.ret()

    # sub_target_sidx() -> R_T0 = target_seg_idx(uop_dst, mar_sreg)
    a.label("sub_target_sidx")
    a.rd_sys(SYS_UOP_DST, R_T0)
    a.bltui(R_T0, REG_ES, "tsidx_mar")
    a.bgeui(R_T0, REG_LDTR + 1, "tsidx_mar")
    a.subi(R_T0, R_T0, REG_ES)
    a.ret()
    a.label("tsidx_mar")
    a.rd_sys(SYS_INFO, R_T0)
    a.shri(R_T0, R_T0, 5)
    a.andi(R_T0, R_T0, 7)
    a.ret()

    # sub_esp_add_cur_ss(R_T0=delta) -> R_T0 = SS.db ? (ESP+delta) : {ESP[31:16], (ESP+delta)[15:0]}
    a.label("sub_esp_add_cur_ss")
    a.rd_gpr_imm(R_T1, 4)
    a.add(R_T2, R_T1, R_T0)
    a.rd_seg_imm(SYS_SEG_FLAGS, R_T3, ZSEG_SS)
    a.bbit1(R_T3, 7, "seacs_32")
    a.merge16(R_T0, R_T1, R_T2)
    a.ret()
    a.label("seacs_32")
    a.mov(R_T0, R_T2)
    a.ret()

    # sub_is_contrib(R_T0=vec) -> R_T1=1 if vec in {0,10,11,12,13} else 0
    a.label("sub_is_contrib")
    a.li(R_T1, 1)
    a.bz(R_T0, "sic_ret")
    a.beqi(R_T0, 10, "sic_ret")
    a.beqi(R_T0, 11, "sic_ret")
    a.beqi(R_T0, 12, "sic_ret")
    a.beqi(R_T0, 13, "sic_ret")
    a.mov(R_T1, R0)
    a.label("sic_ret")
    a.ret()

    # sub_outer_seg_cleanup(R_T0=new_cpl)
    a.label("sub_outer_seg_cleanup")
    a.mov(R_T4, R0)  # mask
    a.mov(R_K, R0)
    a.label("osc_lp")
    a.bgeui(R_K, 4, "osc_emit")
    a.mov(R_T1, R0)
    a.bz(R_K, "osc_si")
    a.addi(R_T1, R_K, 2)  # 0->ES(0), 1->DS(3), 2->FS(4), 3->GS(5)
    a.label("osc_si")
    a.rd_sys(SYS_SEG_SEL, R_T2, R_T1)
    a.mask_sel(R_T2, R_T2)
    a.bz(R_T2, "osc_nxt")
    a.rd_sys(SYS_SEG_FLAGS, R_T2, R_T1)
    # skip if conforming code: flags[15:14] == 2'b11
    a.shri(R_T3, R_T2, 14)
    a.beqi(R_T3, 3, "osc_nxt")
    # null if dpl (flags[10:9]) < new_cpl (R_T0)
    a.shri(R_T3, R_T2, 9)
    a.andi(R_T3, R_T3, 3)
    a.bgeu(R_T3, R_T0, "osc_nxt")
    a.li(R_T3, 1)
    a.shl(R_T3, R_T3, R_T1)
    a.bor(R_T4, R_T4, R_T3)
    a.label("osc_nxt")
    a.addi(R_K, R_K, 1)
    a.jmp("osc_lp")
    a.label("osc_emit")
    a.bz(R_T4, "osc_ret")
    a.wr_sys(WR_SEG_NULL_MASK, R_T4)
    a.label("osc_ret")
    a.ret()

    # sub_load_tss_stack(R_TSS_CPL, R_TSS_EXT) -> R_TSS_DLO, R_TSS_DHI, R_TSS_SS, R_TSS_OUT_ESP
    a.label("sub_load_tss_stack")
    a.rd_seg_imm(SYS_SEG_SEL, R_T3, ZSEG_TR)
    a.mask_sel(R_T3, R_T3)
    a.rd_seg_imm(SYS_SEG_FLAGS, R_T0, ZSEG_TR)
    a.bit_tst(R_T4, R_T0, 15)  # tss_is32
    a.bz(R_T4, "ltss_o16")
    a.shli(R_T1, R_TSS_CPL, 3)
    a.addi(R_T1, R_T1, 4)      # off5 = 4 + 8*cpl
    a.addi(R_T2, R_T1, 7)      # end5 = off5 + 7
    a.jmp("ltss_lim")
    a.label("ltss_o16")
    a.shli(R_T1, R_TSS_CPL, 2)
    a.addi(R_T1, R_T1, 2)      # off5 = 2 + 4*cpl
    a.addi(R_T2, R_T1, 3)      # end5 = off5 + 3
    a.label("ltss_lim")
    a.bz(R_T3, "ltss_ts_tr")
    a.rd_seg_imm(SYS_SEG_LIM, R_T0, ZSEG_TR)
    a.bgeu(R_T0, R_T2, "ltss_rd_sp")
    a.label("ltss_ts_tr")
    a.bor(R_T3, R_T3, R_TSS_EXT)
    a.fault_imm(10, 1, R_T3)
    a.label("ltss_rd_sp")
    a.mov(R_T2, R_T1)          # save off5 in R_T2 (preserved? Use R_TSS_SP temporarily!)
    a.mov(R_TSS_SP, R_T1)      # temp save off5
    a.rd_seg_imm(SYS_SEG_BASE, R_T0, ZSEG_TR)
    a.add(R_T0, R_T0, R_T1)
    a.li(R_T1, 1)
    a.li(R_T3, 2)
    a.bz(R_T4, "ltss_sz1")
    a.li(R_T3, 4)
    a.label("ltss_sz1")
    a.wr_sys(WR_MEM_CFG, R_T1, R_T3)
    a.mem_op(0, 1, 1, 1, 1, 0, 0, R_T0)
    a.mov(R_T1, R_TSS_SP)      # restore off5
    a.mov(R_TSS_SP, R_MRD)
    a.bnz(R_T4, "ltss_sp32")
    a.zext16(R_TSS_SP, R_TSS_SP)
    a.label("ltss_sp32")
    a.add(R_T1, R_T1, R_T3)    # off5 + (4 or 2)
    a.rd_seg_imm(SYS_SEG_BASE, R_T0, ZSEG_TR)
    a.add(R_T0, R_T0, R_T1)
    a.mem_op(0, 0, 1, 1, 1, 0, 2, R_T0)
    a.zext16(R_TSS_SS, R_MRD)
    a.mask_sel(R_T3, R_TSS_SS)
    a.bor(R_T2, R_T3, R_TSS_EXT)
    a.bnz(R_T3, "ltss_ss_rpl")
    a.fault_imm(10, 1, R_TSS_EXT)
    a.label("ltss_ss_rpl")
    a.andi(R_T0, R_TSS_SS, 3)
    a.beq(R_T0, R_TSS_CPL, "ltss_ss_rd")
    a.fault_imm(10, 1, R_T2)
    a.label("ltss_ss_rd")
    a.mov(R_SUB_SEL, R_TSS_SS)
    a.mov(R_SUB_EXT, R_TSS_EXT)
    a.li(R_SUB_LIMV, 10)
    a.call("sub_read_desc")
    a.mask_sel(R_T3, R_TSS_SS)
    a.bor(R_T3, R_T3, R_TSS_EXT)
    a.bbit0(R_CUR_DHI, 12, "ltss_ts_ss")
    a.bbit1(R_CUR_DHI, 11, "ltss_ts_ss")
    a.bbit0(R_CUR_DHI, 9, "ltss_ts_ss")
    a.shri(R_T0, R_CUR_DHI, 13)
    a.andi(R_T0, R_T0, 3)
    a.bne(R_T0, R_TSS_CPL, "ltss_ts_ss")
    a.bbit1(R_CUR_DHI, 15, "ltss_ss_ok")
    a.fault_imm(12, 1, R_T3)
    a.label("ltss_ts_ss")
    a.fault_imm(10, 1, R_T3)
    a.label("ltss_ss_ok")
    a.mov(R_TSS_DLO, R_CUR_DLO)
    a.mov(R_TSS_DHI, R_CUR_DHI)
    a.bbit1(R_CUR_DHI, 22, "ltss_esp32")
    a.rd_gpr_imm(R_T0, 4)
    a.merge16(R_TSS_OUT_ESP, R_T0, R_TSS_SP)
    a.jmp("ltss_acc")
    a.label("ltss_esp32")
    a.mov(R_TSS_OUT_ESP, R_TSS_SP)
    a.label("ltss_acc")
    a.mov(R_T0, R_CUR_DLIN)
    a.shri(R_T1, R_CUR_DHI, 8)
    a.andi(R_T1, R_T1, 0xFF)
    a.li(R_T2, 1)
    a.call("sub_mark_acc")
    a.ret()

    # sub_push_seq(R_PSEQ_USE_TSS, R_PSEQ_SP, R_PSEQ_WB, R_PSEQ_SUP, R_PSEQ_MODE, R_PSEQ_CNT)
    a.label("sub_push_seq")
    a.mov(R_PSEQ_IDX, R0)
    a.label("pseq_lp")
    a.bgeu(R_PSEQ_IDX, R_PSEQ_CNT, "pseq_ret")
    # Fetch stack segment parameters into R_T0=base, R_T1=lim, R_T2=flags_word(db@0, expdn@1), R_T3=sel
    a.bnz(R_PSEQ_USE_TSS, "pseq_ss_tss")
    a.rd_seg_imm(SYS_SEG_BASE, R_T0, ZSEG_SS)
    a.rd_seg_imm(SYS_SEG_LIM, R_T1, ZSEG_SS)
    a.rd_seg_imm(SYS_SEG_FLAGS, R_T4, ZSEG_SS)
    a.bit_tst(R_T2, R_T4, 7)      # db
    a.rd_seg_imm(SYS_SEG_SEL, R_T3, ZSEG_SS)
    # expdn = pe && !vm && flags[11] && (flags[15:14] == 2'b01)
    a.rd_sys(SYS_INFO, R_T5)
    a.bbit0(R_T5, 0, "pseq_ss_rdy")
    a.bbit1(R_T5, 1, "pseq_ss_rdy")
    a.bbit0(R_T4, 11, "pseq_ss_rdy")
    a.shri(R_T4, R_T4, 14)
    a.bnei(R_T4, 1, "pseq_ss_rdy")
    a.ori(R_T2, R_T2, 2)
    a.jmp("pseq_ss_rdy")

    a.label("pseq_ss_tss")
    a.desc_base(R_T0, R_TSS_DLO, R_TSS_DHI)
    a.desc_lim(R_T1, R_TSS_DLO, R_TSS_DHI)
    a.bit_tst(R_T2, R_TSS_DHI, 22)  # db
    a.mask_sel(R_T3, R_TSS_SS)
    a.bor(R_T3, R_T3, R_TSS_CPL)
    a.rd_sys(SYS_INFO, R_T5)
    a.bbit0(R_T5, 0, "pseq_ss_rdy")
    a.bbit1(R_T5, 1, "pseq_ss_rdy")
    a.bbit0(R_TSS_DHI, 12, "pseq_ss_rdy")
    a.shri(R_T4, R_TSS_DHI, 10)
    a.andi(R_T4, R_T4, 3)
    a.bnei(R_T4, 1, "pseq_ss_rdy")
    a.ori(R_T2, R_T2, 2)

    a.label("pseq_ss_rdy")
    # pseq_nsp -> R_T4, pseq_off -> R_T5
    a.sub(R_T4, R_PSEQ_SP, R_PSEQ_WB)
    a.bbit1(R_T2, 0, "pseq_s32")
    a.merge16(R_T4, R_PSEQ_SP, R_T4)
    a.zext16(R_T5, R_T4)
    a.jmp("pseq_lim_chk")
    a.label("pseq_s32")
    a.mov(R_T5, R_T4)

    # Exact 33-bit limit check: wbm1 = pseq_wb - 1
    a.label("pseq_lim_chk")
    a.bbit1(R_T2, 1, "pseq_lim_ed")
    # Normal expand-up: bad if (off > lim) || ((lim - off) < (wb - 1))
    a.bltu(R_T1, R_T5, "pseq_ss_flt")
    a.sub(R_T1, R_T1, R_T5)       # lim - off
    a.subi(R_T2, R_PSEQ_WB, 1)    # wb - 1
    a.bltu(R_T1, R_T2, "pseq_ss_flt")
    a.jmp("pseq_wval")

    a.label("pseq_lim_ed")
    # Expand-down: bad if (off <= lim) || (off > max_off) || ((max_off - off) < (wb - 1))
    a.bgeu(R_T1, R_T5, "pseq_ss_flt")
    a.li(R_T1, 0xFFFF)
    a.bbit0(R_T2, 0, "pseq_ed_m")
    a.li(R_T1, 0xFFFFFFFF)
    a.label("pseq_ed_m")
    a.bltu(R_T1, R_T5, "pseq_ss_flt")
    a.sub(R_T1, R_T1, R_T5)
    a.subi(R_T2, R_PSEQ_WB, 1)
    a.bltu(R_T1, R_T2, "pseq_ss_flt")
    a.jmp("pseq_wval")

    a.label("pseq_ss_flt")
    a.mov(R_T0, R0)
    a.bz(R_PSEQ_SUP, "pseq_ss_f2")
    a.mask_sel(R_T0, R_T3)
    a.label("pseq_ss_f2")
    a.fault_imm(12, 1, R_T0)

    # Compute wval -> R_T2; lin_addr = R_T0 + R_T5 -> R_T0; update R_PSEQ_SP = R_T4
    a.label("pseq_wval")
    a.add(R_T0, R_T0, R_T5)       # lin_addr = ss.base + pseq_off
    a.mov(R_PSEQ_SP, R_T4)
    a.beqi(R_PSEQ_MODE, PSEQ_CALL_FAR, "pw_call_far")
    a.beqi(R_PSEQ_MODE, PSEQ_CG_MORE, "pw_cg_more")
    a.beqi(R_PSEQ_MODE, PSEQ_TSW_ERR, "pw_err")
    # IDT frame: fslot = base + pseq_idx (VM:0, PRIV:4, SAME:6)
    a.li(R_T1, 6)
    a.beqi(R_PSEQ_MODE, PSEQ_IDT_SAME, "pw_idt")
    a.li(R_T1, 4)
    a.beqi(R_PSEQ_MODE, PSEQ_IDT_PRIV, "pw_idt")
    a.mov(R_T1, R0)
    a.label("pw_idt")
    a.add(R_T1, R_T1, R_PSEQ_IDX)
    a.beqi(R_T1, 0, "pw_gs")
    a.beqi(R_T1, 1, "pw_fs")
    a.beqi(R_T1, 2, "pw_ds")
    a.beqi(R_T1, 3, "pw_es")
    a.beqi(R_T1, 4, "pw_ss")
    a.beqi(R_T1, 5, "pw_esp")
    a.beqi(R_T1, 6, "pw_pefl")
    a.beqi(R_T1, 7, "pw_cs")
    a.beqi(R_T1, 8, "pw_seip")
    a.label("pw_err");  a.zext16(R_T2, R_V_ERR); a.jmp("pseq_do_wr")
    a.label("pw_gs");   a.rd_seg_imm(SYS_SEG_SEL, R_T2, ZSEG_GS); a.jmp("pseq_do_wr")
    a.label("pw_fs");   a.rd_seg_imm(SYS_SEG_SEL, R_T2, ZSEG_FS); a.jmp("pseq_do_wr")
    a.label("pw_ds");   a.rd_seg_imm(SYS_SEG_SEL, R_T2, ZSEG_DS); a.jmp("pseq_do_wr")
    a.label("pw_es");   a.rd_seg_imm(SYS_SEG_SEL, R_T2, ZSEG_ES); a.jmp("pseq_do_wr")
    a.label("pw_ss");   a.rd_seg_imm(SYS_SEG_SEL, R_T2, ZSEG_SS); a.jmp("pseq_do_wr")
    a.label("pw_esp");  a.rd_gpr_imm(R_T2, 4); a.jmp("pseq_do_wr")
    a.label("pw_pefl"); a.mov(R_T2, R_PSEQ_PEFL); a.jmp("pseq_do_wr")
    a.label("pw_cs");   a.rd_seg_imm(SYS_SEG_SEL, R_T2, ZSEG_CS); a.jmp("pseq_do_wr")
    a.label("pw_seip"); a.mov(R_T2, R_V_SEIP); a.jmp("pseq_do_wr")

    a.label("pw_call_far")
    a.bz(R_PSEQ_IDX, "pw_cs")
    a.mov(R_T2, R_NEXT_EIP)
    a.jmp("pseq_do_wr")

    a.label("pw_cg_more")
    a.bz(R_PSEQ_IDX, "pw_ss")
    a.beqi(R_PSEQ_IDX, 1, "pw_esp")
    a.addi(R_T1, R_CG_PCNT, 2)
    a.beq(R_PSEQ_IDX, R_T1, "pw_cs")
    a.bltu(R_PSEQ_IDX, R_T1, "pw_cg_prm")
    a.mov(R_T2, R_NEXT_EIP)
    a.jmp("pseq_do_wr")
    a.label("pw_cg_prm")
    # param_idx = cg_pcnt - 1 - (pseq_idx - 2) = cg_pcnt + 1 - pseq_idx
    a.addi(R_T1, R_CG_PCNT, 1)
    a.sub(R_T1, R_T1, R_PSEQ_IDX)
    a.ld_idx(R_T2, R_T1)

    a.label("pseq_do_wr")
    a.wr_sys(WR_MEM_CFG, R_PSEQ_SUP, R_PSEQ_WB)
    a.mem_op(1, 1, 0, 1, 1, 0, 0, R_T0, R_T2)
    a.addi(R_PSEQ_IDX, R_PSEQ_IDX, 1)
    a.jmp("pseq_lp")
    a.label("pseq_ret")
    a.ret()

    return a.resolve()


def main() -> None:
    words = build_program()
    depth = 1024 if len(words) <= 1024 else 2048
    abits = 10 if depth == 1024 else 11
    print(f"[build_prot_pm_rom] Assembled {len(words)}/{depth} 32-bit micro-instructions ({depth*32//8192} M10Ks)")
    out_path = Path(__file__).resolve().parents[1] / "z486_prot_pm_rom.svh"
    lines = [
        "// Auto-generated by scripts/build_prot_pm_rom.py — DO NOT EDIT.",
        f"localparam int PM_ROM_DEPTH = {depth};",
        f"localparam int PM_ROM_ABITS = {abits};",
        "",
        f"(* romstyle = \"M10K\" *) logic [31:0] pm_rom_q;",
        "always_ff @(posedge clk) begin",
        "    case (pm_rom_addr)",
    ]
    for i, w in enumerate(words):
        lines.append(f"        {abits}'d{i}: pm_rom_q <= 32'h{w:08X};")
    lines += [
        "        default: pm_rom_q <= 32'h00000000;",
        "    endcase",
        "end",
    ]
    out_path.write_text("\n".join(lines) + "\n")
    print(f"[build_prot_pm_rom] Wrote {out_path}")


if __name__ == "__main__":
    main()
