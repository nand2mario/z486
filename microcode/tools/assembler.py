#!/usr/bin/env python3
"""
Clean-room symbolic assembler for z486 (`@inst` dispatch + `ucode_rom` MSROM),
using z86-style functional assignment syntax:

    [TAGS] [DST :=] MNEMONIC[.SZ](arg1, arg2, modifiers...) [-> JCC.CC(lbl) | -> GOTO(lbl)]

Emits:
  - `dispatch_op.hex`  (1024 x 80-bit hex)
  - `dispatch_grp.hex` (512 x 80-bit hex)
  - `ucode.hex`        (2048 x 80-bit hex)
  - `rom_tables.h`     (C embedded ROMs, structural decode metadata, entry points)
  - `rom_entries.svh`  (SystemVerilog entry-point localparams)
  - `manifest.json`    (symbol map & instruction inventory for `ucov.py`)
"""

from __future__ import annotations
import argparse
import json
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

from isa import (
    Uop, UOP_BITS, GROUP_MAP,
    DISP_FLAG_UD, DISP_FLAG_LOCK_OK, DISP_FLAG_CPL0,
    DISP_FLAG_PM_ONLY, DISP_FLAG_REP_STR, DISP_FLAG_INHIBIT,
    FLOW_OPS, UCONDS, EU_SELS, SZ_MODES, OPS, MEM_OPS,
    ADDR_MODES, SEC_OPS, SEG_SELS, FLAG_CTLS, REGS, ALL_SUBOP_CONSTS,
    pack_msrom_dispatch,
)

IMM_KINDS = {
    "none":  0,
    "8":     1,
    "s8":    2,
    "16":    3,
    "v":     4,
    "W":     4,  # z86 alias for OPSZ immediate
    "moffs": 5,
    "A":     5,  # z86 alias for ASZ moffs
    "far":   6,
    "W16":   6,  # z86 alias for far ptr
    "enter": 7,
    "16_8":  7,  # z86 alias for ENTER imm16, imm8
}

TAG_FLAGS = {
    "LOCK_OK": DISP_FLAG_LOCK_OK,
    "CPL0":    DISP_FLAG_CPL0,
    "PM_ONLY": DISP_FLAG_PM_ONLY,
    "REP_STR": DISP_FLAG_REP_STR,
    "INHIBIT": DISP_FLAG_INHIBIT,
}

# Clean z86-style register & macro-alias names
REG_ALIASES: dict[str, int] = {
    # Canonical names without REG_ prefix
    **{k[4:]: v for k, v in REGS.items() if k.startswith("REG_")},
    **REGS,
    # z86-style @-aliases and M_* macro fields
    "SINK":       REGS["REG_NONE"],
    "ZERO":       REGS["REG_ZERO"],
    "ONES":       REGS["REG_ONES"],
    "MEM_VAL":    REGS["REG_MEM_VAL"],
    "@RM":        REGS["REG_MAR_RM"],
    "@REG":       REGS["REG_MAR_REG"],
    "@OPREG":     REGS["REG_MAR_OP"],
    "@ACC":       REGS["REG_MAR_ACC"],
    "@SREG":      REGS["REG_MAR_SREG"],
    "M_IMM":      REGS["REG_IMM_MAR"],
    "M_IMM2":     REGS["REG_IMM_MAR2"],
    "M_NEXT_IP":  REGS["REG_NEXT_EIP"],
    "M_MACRO_IP": REGS["REG_MACRO_EIP"],
    "M_OPSZ":     REGS["REG_OSZ_BYTES"],
    "M_STRIDE":   REGS["REG_ASZ_STRIDE"],
}

SZ_ALIASES: dict[str, int] = {
    "OPSZ": SZ_MODES["SZ_OPSZ"],
    "8":    SZ_MODES["SZ_8"],
    "16":   SZ_MODES["SZ_16"],
    "32":   SZ_MODES["SZ_32"],
    "ASZ":  SZ_MODES["SZ_ASZ"],
    "SASZ": SZ_MODES["SZ_SASZ"],
    "64":   SZ_MODES["SZ_64"],
    "MAR":  SZ_MODES["SZ_MAR"],
    **SZ_MODES,
}

FLG_ALIASES: dict[str, int] = {
    "F_NONE":    FLAG_CTLS["FLG_NONE"],
    "F_ARITH":   FLAG_CTLS["FLG_ARITH"],
    "F_INCDEC":  FLAG_CTLS["FLG_INCDEC"],
    "F_LOGIC":   FLAG_CTLS["FLG_LOGIC"],
    "F_SHIFT":   FLAG_CTLS["FLG_SHIFT"],
    "F_MUL":     FLAG_CTLS["FLG_MUL"],
    "F_BIT":     FLAG_CTLS["FLG_BIT"],
    "F_SPECIAL": FLAG_CTLS["FLG_SPECIAL"],
    **FLAG_CTLS,
}

SEG_ALIASES: dict[str, int] = {
    "DEFAULT": SEG_SELS["SEG_DEFAULT"],
    "OVR":     SEG_SELS["SEG_DEFAULT"],
    "ES":      SEG_SELS["SEG_ES"],
    "CS":      SEG_SELS["SEG_CS"],
    "SS":      SEG_SELS["SEG_SS"],
    "DS":      SEG_SELS["SEG_DS"],
    "SREG":    SEG_SELS["SEG_MAR_SR"],
    "TR":      SEG_SELS["SEG_TR"],
    "LINEAR":  SEG_SELS["SEG_LINEAR"],
    **SEG_SELS,
}

ADDR_ALIASES: dict[str, int] = {
    "EA":       ADDR_MODES["ADDR_EA"],
    "STACK":    ADDR_MODES["ADDR_STACK"],
    "TMPA":     ADDR_MODES["ADDR_TMPA"],
    "ESI":      ADDR_MODES["ADDR_ESI"],
    "EDI":      ADDR_MODES["ADDR_EDI"],
    "EBX_AL":   ADDR_MODES["ADDR_EBX_AL"],
    "DESC_SEL": ADDR_MODES["ADDR_DESC_SEL"],
    "IDT_VEC":  ADDR_MODES["ADDR_IDT_VEC"],
    **ADDR_MODES,
}

UCOND_ALIASES: dict[str, int] = {
    **{k[6:]: v for k, v in UCONDS.items() if k.startswith("UCOND_")},
    **UCONDS,
}

# Mnemonic -> base op (plus implicit mem_op / flag_ctl where idiomatic)
OP_ALIASES: dict[str, int] = {
    **{k[3:]: v for k, v in OPS.items() if k.startswith("OP_")},
    **OPS,
}

EU_TAGS = {
    "EX":   EU_SELS["EU_EX"],
    "D2":   EU_SELS["EU_D2"],
    "SIDE": EU_SELS["EU_SIDE"],
    "X87":  EU_SELS["EU_X87"],
}


def resolve_int_or_sym(tok: str) -> int:
    tok = tok.strip()
    if tok.startswith("#"):
        tok = tok[1:].strip()
    if tok in ALL_SUBOP_CONSTS:
        return ALL_SUBOP_CONSTS[tok]
    return int(tok, 0)


def parse_op_spec(spec: str) -> list[tuple[int, int, Optional[int]]]:
    results: list[tuple[int, int, Optional[int]]] = []
    for part in spec.split(","):
        part = part.strip()
        grp_part: Optional[str] = None
        if "/" in part:
            part, grp_part = part.split("/", 1)

        def decode_hex_op(s: str) -> tuple[int, int]:
            u = s.upper()
            if u.startswith("0X"):
                u = u[2:]
            if len(u) == 4 and u.startswith("0F"):
                return (1, int(u[2:], 16))
            if len(u) <= 2:
                return (0, int(u, 16))
            raise ValueError(f"Invalid opcode token: {s}")

        if ".." in part:
            lo_s, hi_s = part.split("..", 1)
            p0, lo = decode_hex_op(lo_s)
            p1, hi = decode_hex_op(hi_s)
            if p0 != p1 or lo > hi:
                raise ValueError(f"Invalid opcode range: {part}")
            ops = [(p0, v) for v in range(lo, hi + 1)]
        else:
            ops = [decode_hex_op(part)]

        if grp_part is None:
            grps: list[Optional[int]] = [None]
        elif ".." in grp_part:
            glo, ghi = grp_part.split("..", 1)
            grps = list(range(int(glo), int(ghi) + 1))
        else:
            grps = [int(grp_part)]

        for pfx_0f, opv in ops:
            for g in grps:
                results.append((pfx_0f, opv, g))
    return results


def parse_mem_ref(expr: str, loc: str) -> tuple[int, Optional[int]]:
    """
    Parse `[EA]`, `[ESI]`, `[ES:EDI]`, `[SS:TMPA]`, `[LINEAR:TMPA]` -> `(addr_mode, seg_or_None)`.
    """
    inner = expr.strip()[1:-1].strip()
    seg_val: Optional[int] = None
    if ":" in inner:
        seg_s, addr_s = inner.split(":", 1)
        seg_s = seg_s.strip()
        if seg_s not in SEG_ALIASES:
            raise ValueError(f"{loc}: unknown segment '{seg_s}' in {expr}")
        seg_val = SEG_ALIASES[seg_s]
    else:
        addr_s = inner
        if addr_s == "EDI":
            seg_val = SEG_SELS["SEG_ES"]
        elif addr_s == "STACK":
            seg_val = SEG_SELS["SEG_SS"]
    addr_s = addr_s.strip()
    if addr_s not in ADDR_ALIASES:
        raise ValueError(f"{loc}: unknown address mode '{addr_s}' in {expr}")
    return ADDR_ALIASES[addr_s], seg_val


def split_top_args(arg_str: str) -> list[str]:
    if not arg_str.strip():
        return []
    out: list[str] = []
    depth = 0
    cur: list[str] = []
    for ch in arg_str:
        if ch in "([":
            depth += 1
            cur.append(ch)
        elif ch in ")]":
            depth -= 1
            cur.append(ch)
        elif ch == "," and depth == 0:
            out.append("".join(cur).strip())
            cur = []
        else:
            cur.append(ch)
    if cur:
        out.append("".join(cur).strip())
    return out


@dataclass
class ParsedUopStmt:
    src_file: str
    line_no: int
    tags: set[str]
    dst_str: Optional[str]
    mnem: str
    qualifiers: list[str]
    args: list[str]
    flow_kind: Optional[str] = None   # "GOTO", "JCC", "CALL"
    flow_cc: Optional[str] = None
    flow_target: Optional[str] = None


@dataclass
class InstDecl:
    name: str
    src_file: str
    line_no: int
    op_specs: list[tuple[int, int, Optional[int]]]
    modrm: str
    imm: str
    disp_flags: int
    rep_slot: int = 0
    target_rm: Optional[str] = None
    target_pm: Optional[str] = None
    target_vm: Optional[str] = None
    inline_uop: Optional[ParsedUopStmt] = None


def parse_uop_stmt(line: str, src_file: str, line_no: int) -> ParsedUopStmt:
    loc = f"{src_file}:{line_no}"
    s = line.strip()

    # Leading bracketed tags: `[EOM]`, `[D2]`, `[SIDE]`, `[X87]`, `[BOM]`, `[RET]`
    tags: set[str] = set()
    while s.startswith("["):
        m = re.match(r"^\[([^\]]+)\]\s*(.*)$", s)
        if not m:
            break
        inside = m.group(1).strip()
        rest = m.group(2).strip()
        # Distinguish `[EA] := ...` memory destination from `[TAG] ...`!
        if rest.startswith(":="):
            break
        for t in inside.replace(".", ",").split(","):
            tags.add(t.strip().upper())
        s = rest

    # Trailing flow modifier: `-> JCC.CC(lbl)` or `-> GOTO(lbl)` or `-> CALL(lbl)`
    flow_kind: Optional[str] = None
    flow_cc: Optional[str] = None
    flow_target: Optional[str] = None
    if "->" in s:
        s, flow_s = s.split("->", 1)
        s = s.strip()
        flow_s = flow_s.strip()
        fm = re.match(r"^([A-Za-z0-9_.]+)\(([^)]+)\)$", flow_s)
        if not fm:
            raise ValueError(f"{loc}: malformed trailing flow '-> {flow_s}'")
        fhead, ftgt = fm.group(1), fm.group(2).strip()
        if fhead.upper() == "GOTO":
            flow_kind, flow_target = "GOTO", ftgt
        elif fhead.upper() == "CALL":
            flow_kind, flow_target = "CALL", ftgt
        elif fhead.upper().startswith("JCC."):
            flow_kind = "JCC"
            flow_cc = fhead.split(".", 1)[1]
            flow_target = ftgt
        else:
            raise ValueError(f"{loc}: unknown trailing flow '{flow_s}'")

    # Optional `DST :=`
    dst_str: Optional[str] = None
    if ":=" in s:
        lhs, rhs = s.split(":=", 1)
        dst_str = lhs.strip()
        s = rhs.strip()

    # Standalone `U_JCC.CC(label)` shorthand
    if s.upper().startswith("U_JCC."):
        m = re.match(r"^U_JCC\.([A-Za-z0-9_]+)\(([^)]+)\)$", s)
        if not m:
            raise ValueError(f"{loc}: malformed U_JCC '{s}'")
        return ParsedUopStmt(
            src_file, line_no, tags, None, "NOP", [], [],
            flow_kind="JCC", flow_cc=m.group(1), flow_target=m.group(2).strip()
        )

    m = re.match(r"^([A-Za-z_][A-Za-z0-9_.]*)\((.*)\)$", s)
    if not m:
        raise ValueError(f"{loc}: expected `[DST :=] MNEMONIC[.SZ](args...)`, got '{line}'")
    head = m.group(1)
    args = split_top_args(m.group(2))
    parts = head.split(".")
    mnem = parts[0].upper()
    quals = parts[1:]
    return ParsedUopStmt(src_file, line_no, tags, dst_str, mnem, quals, args,
                         flow_kind, flow_cc, flow_target)


def build_uop_from_stmt(st: ParsedUopStmt, labels: dict[str, int],
                        cur_uip: Optional[int], is_inline_dispatch: bool) -> Uop:
    loc = f"{st.src_file}:{st.line_no}"
    u = Uop()
    u.is_msrom = 0
    u.uop_end = 1 if (is_inline_dispatch or "EOM" in st.tags or "END" in st.tags) else 0

    # Execution unit tag
    for t in st.tags:
        if t in EU_TAGS:
            u.eu_sel = EU_TAGS[t]
        elif t in ("EOM", "END", "BOM", "RET"):
            pass
        else:
            raise ValueError(f"{loc}: unknown bracket tag '[{t}]'")

    # Qualifiers `.SZ` or `.CC`
    for q in st.qualifiers:
        if q in SZ_ALIASES:
            u.sz_mode = SZ_ALIASES[q]
        elif q in UCOND_ALIASES:
            u.ucond = UCOND_ALIASES[q]
        else:
            raise ValueError(f"{loc}: unknown qualifier '.{q}' on {st.mnem}")

    # Parse LHS destination (`REG` or `[MEM]`)
    lhs_mem: Optional[tuple[int, Optional[int]]] = None
    if st.dst_str:
        if st.dst_str.startswith("[") and st.dst_str.endswith("]"):
            lhs_mem = parse_mem_ref(st.dst_str, loc)
        else:
            if st.dst_str not in REG_ALIASES:
                raise ValueError(f"{loc}: unknown destination '{st.dst_str}'")
            u.dst = REG_ALIASES[st.dst_str]

    # High-level memory/stack/I/O pseudo-mnemonics vs core ops
    mnem = st.mnem
    rhs_mem: Optional[tuple[int, Optional[int]]] = None
    pos_regs: list[int] = []
    imm_set = False

    def set_imm(v: int) -> None:
        nonlocal imm_set
        if imm_set and u.imm15 != v:
            raise ValueError(f"{loc}: conflicting immediate/subop values ({u.imm15} vs {v})")
        u.imm15 = v
        imm_set = True

    if mnem == "PUSH":
        u.op = OPS["OP_MOV"]
        u.mem_op = MEM_OPS["MEM_PUSH"]
        u.addr_mode = ADDR_MODES["ADDR_STACK"]
        u.seg_sel = SEG_SELS["SEG_SS"]
    elif mnem == "POP":
        u.op = OPS["OP_MOV"]
        u.mem_op = MEM_OPS["MEM_POP"]
        u.addr_mode = ADDR_MODES["ADDR_STACK"]
        u.seg_sel = SEG_SELS["SEG_SS"]
        u.src_a = REGS["REG_MEM_VAL"]
    elif mnem in ("LOAD_ZEXT8", "LOAD_SEXT8", "LOAD_ZEXT16", "LOAD_SEXT16", "LOAD_SYS"):
        u.op = OPS["OP_MOV"]
        u.mem_op = MEM_OPS["MEM_" + mnem]
    elif mnem == "STORE_SYS":
        u.op = OPS["OP_MOV"]
        u.mem_op = MEM_OPS["MEM_STORE_SYS"]
    elif mnem == "PROBE_W":
        u.op = OPS["OP_NOP"]
        u.mem_op = MEM_OPS["MEM_PROBE_W"]
    elif mnem == "IN":
        u.op = OPS["OP_MOV"]
        u.mem_op = MEM_OPS["MEM_IO_RD"]
    elif mnem == "OUT":
        u.op = OPS["OP_MOV"]
        u.mem_op = MEM_OPS["MEM_IO_WR"]
    elif mnem in ("CALL_REL",):
        u.op = OPS["OP_CALL_REL"]
        u.mem_op = MEM_OPS["MEM_PUSH"]
        u.addr_mode = ADDR_MODES["ADDR_STACK"]
        u.seg_sel = SEG_SELS["SEG_SS"]
    elif mnem == "RET_NEAR":
        u.op = OPS["OP_RET_NEAR"]
        u.mem_op = MEM_OPS["MEM_POP"]
        u.addr_mode = ADDR_MODES["ADDR_STACK"]
        u.seg_sel = SEG_SELS["SEG_SS"]
        u.src_a = REGS["REG_MEM_VAL"]
    elif mnem == "LEAVE":
        u.op = OPS["OP_LEAVE"]
        u.mem_op = MEM_OPS["MEM_LOAD"]
        u.addr_mode = ADDR_MODES["ADDR_STACK"]
        u.seg_sel = SEG_SELS["SEG_SS"]
        u.src_a = REGS["REG_MEM_VAL"]
    else:
        if mnem not in OP_ALIASES:
            raise ValueError(f"{loc}: unknown mnemonic '{mnem}'")
        u.op = OP_ALIASES[mnem]

    # Process arguments
    for arg in st.args:
        if arg.startswith("[") and arg.endswith("]"):
            if rhs_mem is not None:
                raise ValueError(f"{loc}: at most one primary memory operand per uop")
            rhs_mem = parse_mem_ref(arg, loc)
            if mnem not in ("PROBE_W",):
                pos_regs.append(REGS["REG_MEM_VAL"])
        elif arg in FLG_ALIASES:
            u.flag_ctl = FLG_ALIASES[arg]
        elif arg in SEC_OPS:
            u.sec_op = SEC_OPS[arg]
        elif ("SEC_" + arg) in SEC_OPS:
            u.sec_op = SEC_OPS["SEC_" + arg]
        elif arg.startswith("CC="):
            cc_name = arg.split("=", 1)[1].strip()
            u.ucond = UCOND_ALIASES[cc_name]
        elif arg.startswith("SEG="):
            sg_name = arg.split("=", 1)[1].strip()
            u.seg_sel = SEG_ALIASES[sg_name]
        elif arg.startswith("#"):
            pos_regs.append(REGS["REG_IMM_UOP"])
            set_imm(resolve_int_or_sym(arg))
        elif arg.startswith("IMM="):
            set_imm(resolve_int_or_sym(arg.split("=", 1)[1]))
        elif arg in ALL_SUBOP_CONSTS:
            set_imm(ALL_SUBOP_CONSTS[arg])
            # Automatically set FLG_SPECIAL for subop families that write EFLAGS
            if arg.startswith(("BCD_", "QRY_", "FCTL_")):
                if u.flag_ctl == FLAG_CTLS["FLG_NONE"]:
                    u.flag_ctl = FLAG_CTLS["FLG_SPECIAL"]
        elif arg in REG_ALIASES:
            pos_regs.append(REG_ALIASES[arg])
        else:
            raise ValueError(f"{loc}: unrecognized argument '{arg}'")

    # Assign positional sources (`src_a`, `src_b`)
    if len(pos_regs) > 2:
        raise ValueError(f"{loc}: too many source operands ({len(pos_regs)} > 2): {st.args}")
    if len(pos_regs) >= 1:
        # Note: for RET_NEAR / POP with `SEC_ESP_ADD_IMM, M_IMM`, `src_a` is already `MEM_VAL` -> put arg in `src_b`!
        if mnem in ("RET_NEAR", "POP"):
            u.src_b = pos_regs[0]
        else:
            u.src_a = pos_regs[0]
    if len(pos_regs) == 2:
        u.src_b = pos_regs[1]

    # Reconcile LHS & RHS memory references -> LOAD / STORE / fused RMW / PUSH+LOAD
    if lhs_mem and rhs_mem:
        if lhs_mem != rhs_mem:
            raise ValueError(f"{loc}: RMW LHS {st.dst_str} and RHS memory must match")
        if u.mem_op == MEM_OPS["MEM_NONE"]:
            u.mem_op = MEM_OPS["MEM_RMW"]
        u.addr_mode, seg_v = lhs_mem
        if seg_v is not None:
            u.seg_sel = seg_v
    elif lhs_mem:
        if u.mem_op == MEM_OPS["MEM_NONE"]:
            if lhs_mem[0] == ADDR_MODES["ADDR_STACK"]:
                u.mem_op = MEM_OPS["MEM_PUSH"]
            else:
                u.mem_op = MEM_OPS["MEM_STORE"]
        u.addr_mode, seg_v = lhs_mem
        if seg_v is not None:
            u.seg_sel = seg_v
    elif rhs_mem:
        if u.mem_op == MEM_OPS["MEM_PUSH"] and mnem == "PUSH":
            # `PUSH.OPSZ([EA])` -> primary `MEM_LOAD` at `[EA]` + `SEC_PUSH`!
            u.mem_op = MEM_OPS["MEM_LOAD"]
            u.sec_op = SEC_OPS["SEC_PUSH"]
        elif u.mem_op == MEM_OPS["MEM_NONE"]:
            u.mem_op = MEM_OPS["MEM_LOAD"]
        u.addr_mode, seg_v = rhs_mem
        if seg_v is not None:
            u.seg_sel = seg_v
        else:
            u.seg_sel = SEG_SELS["SEG_DEFAULT"]

    # Sequencer control flow
    if is_inline_dispatch:
        if st.flow_kind is not None or "RET" in st.tags:
            raise ValueError(f"{loc}: inline 1-uop @inst cannot use MSROM control flow")
        u.flow_op = FLOW_OPS["FLOW_NEXT"]
        u.next_uaddr = 0
    else:
        assert cur_uip is not None
        if "RET" in st.tags:
            u.flow_op = FLOW_OPS["FLOW_RET"]
            u.next_uaddr = 0
        elif st.flow_kind == "CALL":
            assert st.flow_target is not None
            if st.flow_target not in labels:
                raise ValueError(f"{loc}: undefined label '{st.flow_target}'")
            u.flow_op = FLOW_OPS["FLOW_CALL"]
            u.next_uaddr = labels[st.flow_target]
        elif st.flow_kind == "JCC":
            assert st.flow_cc and st.flow_target
            if st.flow_cc not in UCOND_ALIASES:
                raise ValueError(f"{loc}: unknown JCC condition '{st.flow_cc}'")
            if st.flow_target not in labels:
                raise ValueError(f"{loc}: undefined label '{st.flow_target}'")
            u.flow_op = FLOW_OPS["FLOW_JCC"]
            u.ucond = UCOND_ALIASES[st.flow_cc]
            u.next_uaddr = labels[st.flow_target]
        elif st.flow_kind == "GOTO":
            assert st.flow_target is not None
            if st.flow_target not in labels:
                raise ValueError(f"{loc}: undefined label '{st.flow_target}'")
            u.flow_op = FLOW_OPS["FLOW_NEXT"]
            u.next_uaddr = labels[st.flow_target]
        else:
            u.flow_op = FLOW_OPS["FLOW_NEXT"]
            u.next_uaddr = 0 if u.uop_end else (cur_uip + 1)

    return u


def compile_sources(src_files: list[Path]):
    entries: dict[str, str] = {}
    labels: dict[str, int] = {}
    msrom_stmts: list[tuple[int, ParsedUopStmt, list[str]]] = []
    insts: list[InstDecl] = []

    pending_insts: list[InstDecl] = []
    pending_labels: list[str] = []
    in_msrom = False
    cur_uip = 1  # Reserve uIP 0 as #UD trap sentinel

    for path in sorted(src_files):
        fname = path.name
        raw_lines = path.read_text().splitlines()
        for idx, raw in enumerate(raw_lines, start=1):
            line = raw.split(";", 1)[0].split("//", 1)[0].strip()
            if not line:
                continue

            if line.startswith(".entry"):
                parts = line.split()
                if len(parts) != 3:
                    raise ValueError(f"{fname}:{idx}: usage: .entry ROLE LABEL")
                entries[parts[1]] = parts[2]
                continue

            if line.startswith(".goto"):
                parts = line.split()
                if len(parts) != 2 or not in_msrom:
                    raise ValueError(f"{fname}:{idx}: invalid .goto")
                tgt = parts[1]
                # Fold `.goto tgt` into preceding uop if it has no flow/EOM and no new label intervened!
                if (msrom_stmts and not pending_labels and
                        msrom_stmts[-1][1].flow_kind is None and
                        "EOM" not in msrom_stmts[-1][1].tags and
                        "END" not in msrom_stmts[-1][1].tags and
                        "RET" not in msrom_stmts[-1][1].tags):
                    msrom_stmts[-1][1].flow_kind = "GOTO"
                    msrom_stmts[-1][1].flow_target = tgt
                else:
                    st = ParsedUopStmt(fname, idx, set(), None, "NOP", [], [],
                                       flow_kind="GOTO", flow_target=tgt)
                    msrom_stmts.append((cur_uip, st, list(pending_labels)))
                    pending_labels.clear()
                    cur_uip += 1
                continue

            if line.startswith("@inst"):
                in_msrom = False
                disp_flags = 0
                rep_slot = 0
                for m in re.finditer(r"\[([^\]]+)\]", line):
                    for t in m.group(1).split(","):
                        t = t.strip()
                        if t.startswith("REP_ID="):
                            rep_slot = int(t.split("=", 1)[1], 0)
                            disp_flags |= DISP_FLAG_REP_STR
                        elif t in TAG_FLAGS:
                            disp_flags |= TAG_FLAGS[t]
                        else:
                            raise ValueError(f"{fname}:{idx}: unknown @inst tag '{t}'")
                clean = re.sub(r"\[[^\]]+\]", "", line).strip()

                arrow_target: Optional[str] = None
                if "->" in clean:
                    clean, arrow_s = clean.split("->", 1)
                    arrow_target = arrow_s.strip()

                toks = clean.split()
                if len(toks) < 2:
                    raise ValueError(f"{fname}:{idx}: malformed @inst")
                iname = toks[1]
                ikv: dict[str, str] = {}
                for tok in toks[2:]:
                    if "=" not in tok:
                        raise ValueError(f"{fname}:{idx}: bad @inst attr '{tok}'")
                    k, v = tok.split("=", 1)
                    ikv[k] = v

                if "op" not in ikv:
                    raise ValueError(f"{fname}:{idx}: @inst {iname} missing op=")
                op_specs = parse_op_spec(ikv["op"])
                default_modrm = "both" if any(g is not None for _, _, g in op_specs) else "none"
                modrm = ikv.get("modrm", default_modrm)
                if modrm not in ("none", "reg", "mem", "both"):
                    raise ValueError(f"{fname}:{idx}: invalid modrm={modrm}")
                imm = ikv.get("imm", "none")
                if imm not in IMM_KINDS:
                    raise ValueError(f"{fname}:{idx}: invalid imm={imm}")

                trm = ikv.get("rm", arrow_target)
                tpm = ikv.get("pm", arrow_target)
                tvm = ikv.get("vm", tpm if tpm else trm)
                if trm and not tpm:
                    tpm = trm
                if tpm and not trm:
                    trm = tpm
                if not tvm and tpm:
                    tvm = tpm

                decl = InstDecl(
                    name=iname, src_file=fname, line_no=idx,
                    op_specs=op_specs, modrm=modrm, imm=imm,
                    disp_flags=disp_flags, rep_slot=rep_slot,
                    target_rm=trm, target_pm=tpm, target_vm=tvm,
                )
                if decl.target_rm is not None:
                    insts.append(decl)
                else:
                    pending_insts.append(decl)
                continue

            if line.endswith(":"):
                lbl = line[:-1].strip()
                if not re.match(r"^[A-Za-z_][A-Za-z0-9_]*$", lbl):
                    raise ValueError(f"{fname}:{idx}: invalid label '{lbl}'")
                if lbl in labels:
                    raise ValueError(f"{fname}:{idx}: duplicate label '{lbl}'")
                if pending_insts:
                    raise ValueError(f"{fname}:{idx}: @inst '{pending_insts[0].name}' missing inline uop or -> target")
                in_msrom = True
                labels[lbl] = cur_uip
                pending_labels.append(lbl)
                continue

            st = parse_uop_stmt(line, fname, idx)
            if pending_insts:
                for pdecl in pending_insts:
                    pdecl.inline_uop = st
                    insts.append(pdecl)
                pending_insts.clear()
            elif in_msrom:
                msrom_stmts.append((cur_uip, st, list(pending_labels)))
                pending_labels.clear()
                cur_uip += 1
            else:
                raise ValueError(f"{fname}:{idx}: uop outside @inst or MSROM label")

        if pending_insts:
            raise ValueError(f"{fname}: EOF with unfinished @inst '{pending_insts[0].name}'")
        if pending_labels:
            raise ValueError(f"{fname}: trailing label(s) {pending_labels} with no uop")

    if cur_uip >= 2048:
        raise ValueError(f"MSROM overflow: {cur_uip} > 2048 words")

    ucode_rom = [0] * 2048
    ucode_rom[0] = Uop(uop_end=1, op=OPS["OP_EVENT_OP"], imm15=ALL_SUBOP_CONSTS["EVT_RAISE_UD"]).pack()
    uip_to_labels: dict[int, list[str]] = {}

    for i, (uip, st, lbls) in enumerate(msrom_stmts):
        if lbls:
            uip_to_labels[uip] = lbls
        uobj = build_uop_from_stmt(st, labels, uip, is_inline_dispatch=False)
        if not uobj.uop_end and uobj.flow_op in (FLOW_OPS["FLOW_NEXT"], FLOW_OPS["FLOW_JCC"]):
            if uobj.flow_op == FLOW_OPS["FLOW_NEXT"] and st.flow_kind != "GOTO":
                if i + 1 >= len(msrom_stmts):
                    raise ValueError(f"{st.src_file}:{st.line_no}: MSROM falls off end without [EOM]/.goto")
            if uobj.flow_op == FLOW_OPS["FLOW_JCC"] and i + 1 >= len(msrom_stmts):
                raise ValueError(f"{st.src_file}:{st.line_no}: JCC at end of MSROM has no fallthrough uop")
        ucode_rom[uip] = uobj.pack()

    entry_addrs: dict[str, int] = {}
    for role, lbl in entries.items():
        if lbl not in labels:
            raise ValueError(f".entry {role} references undefined label '{lbl}'")
        entry_addrs[role] = labels[lbl]

    ud_word = pack_msrom_dispatch(0, 0, 0, disp_flags=DISP_FLAG_UD)
    dispatch_op = [ud_word] * 1024
    dispatch_grp = [ud_word] * 512
    disp_op_attr = [DISP_FLAG_UD] * 1024
    disp_grp_attr = [DISP_FLAG_UD] * 512
    disp_op_rep = [0] * 1024

    dec_has_modrm = [0] * 512
    dec_imm_kind = [0] * 512
    dec_defined = [False] * 512

    op_owner: dict[int, str] = {}
    grp_owner: dict[int, str] = {}

    for decl in insts:
        loc = f"{decl.src_file}:{decl.line_no} (@inst {decl.name})"
        if decl.inline_uop is not None:
            word = build_uop_from_stmt(decl.inline_uop, labels, None, is_inline_dispatch=True).pack()
        else:
            assert decl.target_rm and decl.target_pm and decl.target_vm
            for lbl in (decl.target_rm, decl.target_pm, decl.target_vm):
                if lbl not in labels:
                    raise ValueError(f"{loc}: undefined target label '{lbl}'")
            word = pack_msrom_dispatch(
                labels[decl.target_rm], labels[decl.target_pm], labels[decl.target_vm],
                disp_flags=decl.disp_flags, disp_aux=decl.rep_slot
            )

        mem_slots = (
            [0, 1] if decl.modrm in ("none", "both")
            else ([0] if decl.modrm == "reg" else [1])
        )
        need_modrm = 0 if decl.modrm == "none" else 1
        imm_code = IMM_KINDS[decl.imm]

        for pfx_0f, opv, grp_reg in decl.op_specs:
            op512 = (pfx_0f << 8) | opv
            is_f6_f7 = (pfx_0f == 0 and opv in (0xF6, 0xF7))
            if not dec_defined[op512]:
                dec_defined[op512] = True
                dec_has_modrm[op512] = need_modrm
                dec_imm_kind[op512] = 0 if is_f6_f7 else imm_code
            else:
                if dec_has_modrm[op512] != need_modrm:
                    raise ValueError(f"{loc}: conflicting modrm presence on opcode {pfx_0f}:{opv:02X}")
                if not is_f6_f7 and dec_imm_kind[op512] != imm_code:
                    raise ValueError(f"{loc}: conflicting imm kind on opcode {pfx_0f}:{opv:02X}")

            if (pfx_0f, opv) in GROUP_MAP:
                gid = GROUP_MAP[(pfx_0f, opv)]
                g_regs = list(range(8)) if grp_reg is None else [grp_reg]
                for gr in g_regs:
                    for is_m in mem_slots:
                        gaddr = (gid << 4) | (is_m << 3) | gr
                        if gaddr in grp_owner:
                            raise ValueError(f"{loc}: collides with {grp_owner[gaddr]} at grp slot {gaddr:#x}")
                        grp_owner[gaddr] = decl.name
                        dispatch_grp[gaddr] = word
                        disp_grp_attr[gaddr] = decl.disp_flags
            else:
                if grp_reg is not None:
                    raise ValueError(f"{loc}: /reg specified for non-GROUP_MAP opcode {pfx_0f}:{opv:02X}")
                for is_m in mem_slots:
                    oaddr = (pfx_0f << 9) | (opv << 1) | is_m
                    if oaddr in op_owner:
                        raise ValueError(f"{loc}: collides with {op_owner[oaddr]} at op slot {oaddr:#x}")
                    op_owner[oaddr] = decl.name
                    dispatch_op[oaddr] = word
                    disp_op_attr[oaddr] = decl.disp_flags
                    disp_op_rep[oaddr] = decl.rep_slot

    return {
        "dispatch_op": dispatch_op,
        "dispatch_grp": dispatch_grp,
        "disp_op_attr": disp_op_attr,
        "disp_grp_attr": disp_grp_attr,
        "disp_op_rep": disp_op_rep,
        "ucode_rom": ucode_rom,
        "used_msrom_words": cur_uip,
        "labels": labels,
        "uip_to_labels": uip_to_labels,
        "entries": entry_addrs,
        "dec_has_modrm": dec_has_modrm,
        "dec_imm_kind": dec_imm_kind,
        "op_owner": op_owner,
        "grp_owner": grp_owner,
    }


def write_hex80(path: Path, words: list[int]) -> None:
    path.write_text("\n".join(f"{w:020x}" for w in words) + "\n")


def emit_rom_c_header(path: Path, res: dict) -> None:
    lines = [
        "/* Auto-generated by microcode/tools/assembler.py — DO NOT EDIT. */",
        "#ifndef Z486_ROM_TABLES_H",
        "#define Z486_ROM_TABLES_H",
        '#include "uop_defs.h"',
        "",
    ]
    for role, addr in sorted(res["entries"].items()):
        lines.append(f"#define ENTRY_{role} {addr}u")
    lines.append(f"#define Z486_USED_MSROM_WORDS {res['used_msrom_words']}u")
    lines.append("")

    def dump_raw_array(cname: str, words: list[int]) -> None:
        lines.append(f"static const z486_raw_uop_t {cname}[{len(words)}] = {{")
        for w in words:
            lo = w & ((1 << 64) - 1)
            hi = (w >> 64) & 0xFFFF
            lines.append(f"    {{ 0x{lo:016x}ULL, 0x{hi:04x}u }},")
        lines.append("};")
        lines.append("")

    dump_raw_array("g_dispatch_op_rom", res["dispatch_op"])
    dump_raw_array("g_dispatch_grp_rom", res["dispatch_grp"])
    dump_raw_array("g_ucode_rom", res["ucode_rom"])

    def dump_u8_array(cname: str, vals: list[int]) -> None:
        lines.append(f"static const uint8_t {cname}[{len(vals)}] = {{")
        for i in range(0, len(vals), 16):
            chunk = ", ".join(f"0x{v:02x}" for v in vals[i:i+16])
            lines.append(f"    {chunk},")
        lines.append("};")
        lines.append("")

    dump_u8_array("g_disp_op_attr", res["disp_op_attr"])
    dump_u8_array("g_disp_grp_attr", res["disp_grp_attr"])
    dump_u8_array("g_disp_op_rep", res["disp_op_rep"])
    dump_u8_array("g_dec_has_modrm", res["dec_has_modrm"])
    dump_u8_array("g_dec_imm_kind", res["dec_imm_kind"])

    lines.append("#endif /* Z486_ROM_TABLES_H */")
    path.write_text("\n".join(lines) + "\n")


def emit_rom_sv_header(path: Path, res: dict) -> None:
    lines = [
        "// Auto-generated by microcode/tools/assembler.py — DO NOT EDIT.",
        "`ifndef Z486_ROM_ENTRIES_SVH",
        "`define Z486_ROM_ENTRIES_SVH",
        "",
    ]
    for role, addr in sorted(res["entries"].items()):
        lines.append(f"localparam logic [10:0] ENTRY_{role} = 11'd{addr};")
    lines.append("")
    lines.append("`endif // Z486_ROM_ENTRIES_SVH")
    path.write_text("\n".join(lines) + "\n")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--src-dir", type=Path, required=True)
    ap.add_argument("--out-dir", type=Path, required=True)
    args = ap.parse_args()

    src_files = sorted(args.src_dir.glob("*.asm"))
    if not src_files:
        raise SystemExit(f"No .asm files found in {args.src_dir}")

    res = compile_sources(src_files)
    args.out_dir.mkdir(parents=True, exist_ok=True)

    write_hex80(args.out_dir / "dispatch_op.hex", res["dispatch_op"])
    write_hex80(args.out_dir / "dispatch_grp.hex", res["dispatch_grp"])
    write_hex80(args.out_dir / "ucode.hex", res["ucode_rom"])
    emit_rom_c_header(args.out_dir / "rom_tables.h", res)
    emit_rom_sv_header(args.out_dir / "rom_entries.svh", res)

    manifest = {
        "used_msrom_words": res["used_msrom_words"],
        "populated_op_slots": len(res["op_owner"]),
        "populated_grp_slots": len(res["grp_owner"]),
        "entries": res["entries"],
        "labels": res["labels"],
    }
    (args.out_dir / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(f"[asm] Assembled {len(src_files)} files: "
          f"{res['used_msrom_words']}/2048 MSROM words, "
          f"{len(res['op_owner'])}/1024 op slots, "
          f"{len(res['grp_owner'])}/512 grp slots")


if __name__ == "__main__":
    main()
