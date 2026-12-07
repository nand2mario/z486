#!/usr/bin/env python3
"""Instruction & micro-kernel timing suite for z486.

Compares z486 side-by-side against:
  - ref-sim (opt.) : optional live Verilator comparison (e.g. a 1.x build)
  - i486DX         : Intel486 Microprocessor Family PRM (1992) / Data Sheet Table 10.1
  - TetriumSX      : documented 8-stage scalar pipeline (integer only; no x87 FPU)

Measurement methodology:
  - Single NASM 32-bit flat protected-mode binary per benchmark (optionally CR0.PG=1).
  - Differential measurement via testbench cycle/uop counters (I/O ports 0xFC / 0xF8):
      * Straight-line & kernel benches: warm both 1x(N) and 2x(2N) subroutines, then
        measure K passes of 2x minus K passes of 1x. Call/ret, pass_reset, loop, and
        I/O timer overheads cancel identically to 0.00 cycles and 0.00 uops.
      * Loop benches: warm loop subroutine, then measure L_hi minus L_lo interior
        iterations at the exact same PC. Warmup, entry, and exit mispredict cancel.

Usage:
  make -C tests timing
  python3 tests/run_timing.py
  python3 tests/run_timing.py --filter quake
  python3 tests/run_timing.py --ref-sim /path/to/ref/Vtb_protected_mode
  python3 tests/run_timing.py --json base.json
  python3 tests/run_timing.py --compare base.json
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import dataclass
import json
import os
from pathlib import Path
import re
import struct
import subprocess
import sys
import tempfile
import time

TESTS_DIR = Path(__file__).resolve().parent
Z486_DIR = TESTS_DIR.parent

DEFAULT_SIM = TESTS_DIR / 'obj_dir_x87' / 'Vtb_protected_mode'

MEM_SIZE = 1 << 19  # 512 KiB (matches tb_protected_mode default)


def identity_pt(base_pa: int, count: int = 96, flags: int = 0x067) -> list[int]:
    return [((base_pa + (i << 12)) & 0xFFFFF000) | flags for i in range(count)]


@dataclass(frozen=True)
class BenchSpec:
    name: str
    category: str                 # int, mem, branch, hazard, x87, kernel
    kind: str                     # lat, tp, loop, fwd, kernel
    i486_cyc: float               # Intel486 DX reference cycles/op (cache hit)
    tetrium_cyc: float | None     # TetriumSX reference cycles/op (None = no x87 FPU)
    body: tuple[str, ...]         # repeated body instructions (or single loop body)
    ops_per_repeat: int = 1
    unroll: int = 16              # N (measures 2N - N copies per call)
    outer_k: int = 4              # K outer calls per timed window
    warmup: int = 2               # warmup calls of both 1x and 2x
    setup: str = ''               # one-time 32-bit setup before warmup
    pass_reset: str = ''          # reset at start of each 1x/2x call (cancels in 2N-N!)
    paged: bool = False           # enable CR0.PG=1 4 KB identity paging
    loop_lo: int = 0              # >0 => loop benchmark measuring (loop_hi - loop_lo) iters
    loop_hi: int = 0
    init_mem_kind: str = ''       # '', 'ptr_chase', 'fp_consts', 'doom'
    notes: str = ''


# ---------------------------------------------------------------------------
# Benchmark suite (32-bit flat protected mode; paged variants enable CR0.PG=1)
#
# Reference sources:
#   - i486DX: Intel486 Microprocessor Family PRM (1992) Ch. 26 & Data Sheet Table 10.1
#             (cache hit, 32-bit flat mode; concurrency overlap counted for x87 FDIV).
#   - TetriumSX: ao486_TetriumSX_MiSTer/rtl/tetrium/README.md (8-stage in-order scalar,
#                1-cycle ALU/load/store/RMW, 2-cycle shift imm/CL & SHLD/SHRD, 4-cycle
#                32-bit IMUL, 36-cycle 32-bit IDIV, +2 load-to-EA / +3 E-to-EA interlocks,
#                +1 STLF, BTB+RSB; integer only -> None for x87/Quake FPU kernels).
# ---------------------------------------------------------------------------
BENCHMARKS: list[BenchSpec] = [
    # ===================== 1. 32-BIT INTEGER ALU, SHIFTS & 486 OPS ==========
    BenchSpec(
        'int_add_r32_lat', 'int', 'lat', 1.0, 1.0,
        ('add eax, eax',), unroll=24, setup='mov eax, 1',
        notes='Dependent ALU chain',
    ),
    BenchSpec(
        'int_add_r32_tp', 'int', 'tp', 1.0, 1.0,
        ('add eax, 1', 'add ebx, 1', 'add ecx, 1', 'add edx, 1', 'add esi, 1', 'add edi, 1'),
        ops_per_repeat=6, unroll=8,
        notes='Independent ADD r32, imm8',
    ),
    BenchSpec(
        'int_add_rr_tp', 'int', 'tp', 1.0, 1.0,
        ('add eax, ebp', 'add ebx, ebp', 'add ecx, ebp', 'add edx, ebp', 'add esi, ebp', 'add edi, ebp'),
        ops_per_repeat=6, unroll=8, setup='mov ebp, 1',
        notes='Independent ADD r32, r32',
    ),
    BenchSpec(
        'int_mov_rr_tp', 'int', 'tp', 1.0, 1.0,
        ('mov eax, ebp', 'mov ebx, ebp', 'mov ecx, ebp', 'mov edx, ebp', 'mov esi, ebp', 'mov edi, ebp'),
        ops_per_repeat=6, unroll=8, setup='mov ebp, 1',
        notes='Independent MOV r32, r32',
    ),
    BenchSpec(
        'int_lea_sib_lat', 'int', 'lat', 2.0, 1.0,
        ('lea eax, [eax + ebx*4 + 8]',), unroll=16, setup='mov eax, 1\nmov ebx, 3',
        notes='3-component scaled LEA dependent chain (i486: +1 AGI)',
    ),
    BenchSpec(
        'int_lea_sib_tp', 'int', 'tp', 1.0, 1.0,
        ('lea eax, [ebx + ecx*4 + 4]', 'lea edx, [ebx + ecx*4 + 8]',
         'lea esi, [ebx + ecx*4 + 12]', 'lea edi, [ebx + ecx*4 + 16]'),
        ops_per_repeat=4, unroll=8, setup='mov ebx, 1\nmov ecx, 2',
        notes='Independent scaled LEA',
    ),
    BenchSpec(
        'int_shl_1_lat', 'int', 'lat', 3.0, 1.0,
        ('shl eax, 1',), unroll=20, setup='mov eax, 1',
        notes='Shift-by-1 (opcode D1) dependent chain',
    ),
    BenchSpec(
        'int_shl_imm_lat', 'int', 'lat', 2.0, 2.0,
        ('shl eax, 4',), unroll=20, setup='mov eax, 1',
        notes='Shift-by-imm8 (opcode C1) dependent chain',
    ),
    BenchSpec(
        'int_shl_cl_lat', 'int', 'lat', 3.0, 2.0,
        ('shl eax, cl',), unroll=20, setup='mov eax, 1\nmov ecx, 1',
        notes='Variable shift-by-CL (opcode D3) dependent chain',
    ),
    BenchSpec(
        'int_ror_16_lat', 'int', 'lat', 2.0, 2.0,
        ('ror eax, 16',), unroll=20, setup='mov eax, 0x12345678',
        notes='ROR r32, 16 (Quake D_Polyset 16.16 fixed-point swap)',
    ),
    BenchSpec(
        'int_shld_imm_lat', 'int', 'lat', 2.0, 2.0,
        ('shld eax, ebx, 4',), unroll=16, setup='mov eax, 0x12345678\nmov ebx, 0x9abcdef0',
        notes='Double shift SHLD r32, r32, imm8',
    ),
    BenchSpec(
        'int_shrd_16_lat', 'int', 'lat', 2.0, 2.0,
        ('shrd eax, ebx, 16',), unroll=16, setup='mov eax, 0x12345678\nmov ebx, 0x9abcdef0',
        notes='SHRD r32, r32, 16 (DOOM FixedMul hot op!)',
    ),
    BenchSpec(
        'int_shld_cl_lat', 'int', 'lat', 3.0, 2.0,
        ('shld eax, ebx, cl',), unroll=16, setup='mov eax, 0x12345678\nmov ebx, 0x9abcdef0\nmov ecx, 6',
        notes='SHLD r32, r32, CL (DOOM R_DrawSpan)',
    ),
    BenchSpec(
        'int_imul_r32_lat', 'int', 'lat', 13.0, 4.0,
        ('imul eax, ebx',), unroll=16, setup='mov eax, 3\nmov ebx, 5',
        notes='32-bit IMUL r32, r32 (i486: 13-42 cyc, min=13)',
    ),
    BenchSpec(
        'int_imul_imm_tp', 'int', 'tp', 13.0, 4.0,
        ('imul eax, eax, 3', 'imul ebx, ebx, 5', 'imul edx, edx, 7', 'imul esi, esi, 11'),
        ops_per_repeat=4, unroll=6,
        setup='mov eax, 3\nmov ebx, 5\nmov edx, 7\nmov esi, 11',
        notes='32-bit IMUL r32, r32, imm8',
    ),
    BenchSpec(
        'int_idiv_r32_lat', 'int', 'lat', 46.0, 37.0,
        ('cdq', 'idiv ebx'),
        ops_per_repeat=1, unroll=6, outer_k=2,
        setup='mov eax, 1000000\nmov ebx, 7',
        pass_reset='mov eax, 1000000',
        notes='32-bit CDQ + IDIV r32 (i486: 3+43=46)',
    ),
    BenchSpec(
        'int_adc_r32_lat', 'int', 'lat', 1.0, 1.0,
        ('adc eax, ebx',), unroll=20, setup='mov eax, 1\nmov ebx, 2\nstc',
        notes='ADC r32, r32 dependent chain',
    ),
    BenchSpec(
        'int_movzx_r8_tp', 'int', 'tp', 3.0, 1.0,
        ('movzx eax, bl', 'movzx edx, bl', 'movzx esi, bl', 'movzx edi, bl'),
        ops_per_repeat=4, unroll=8, setup='mov ebx, 0x55',
        notes='MOVZX r32, r8 (Quake/DOOM texture lookup)',
    ),
    BenchSpec(
        'int_bswap_r32_tp', 'int', 'tp', 1.0, 1.0,
        ('bswap eax', 'bswap ebx', 'bswap edx', 'bswap esi'),
        ops_per_repeat=4, unroll=8, setup='mov eax, 0x12345678',
        notes='486 BSWAP r32',
    ),
    BenchSpec(
        'int_xadd_r32_lat', 'int', 'lat', 3.0, 1.0,
        ('xadd eax, ebx',), unroll=16, setup='mov eax, 1\nmov ebx, 2',
        notes='486 XADD r32, r32',
    ),
    BenchSpec(
        'int_bts_imm_lat', 'int', 'lat', 6.0, 1.0,
        ('bts eax, 3',), unroll=16, setup='mov eax, 0',
        notes='BTS r32, imm8',
    ),

    # ===================== 2. MEMORY, PAGING, AGI & FORWARDING ===============
    BenchSpec(
        'mem_ld_unpaged_lat', 'mem', 'lat', 2.0, 3.0,
        ('mov eax, [eax]',), unroll=16,
        setup='mov eax, 0x24000', init_mem_kind='ptr_chase',
        notes='Unpaged L1D pointer chase (load->EA AGI)',
    ),
    BenchSpec(
        'mem_ld_paged_lat', 'mem', 'lat', 2.0, 3.0,
        ('mov eax, [eax]',), unroll=16, paged=True,
        setup='mov eax, 0x24000', init_mem_kind='ptr_chase',
        notes='4KB-paged L1D pointer chase (load->EA AGI)',
    ),
    BenchSpec(
        'mem_ld_unpaged_tp', 'mem', 'tp', 1.0, 1.0,
        ('mov eax, [esi]', 'mov ebx, [esi+4]', 'mov edx, [esi+8]', 'mov edi, [esi+12]'),
        ops_per_repeat=4, unroll=8, setup='mov esi, 0x24000', init_mem_kind='ptr_chase',
        notes='Unpaged independent L1D loads',
    ),
    BenchSpec(
        'mem_ld_paged_tp', 'mem', 'tp', 1.0, 1.0,
        ('mov eax, [esi]', 'mov ebx, [esi+4]', 'mov edx, [esi+8]', 'mov edi, [esi+12]'),
        ops_per_repeat=4, unroll=8, paged=True,
        setup='mov esi, 0x24000', init_mem_kind='ptr_chase',
        notes='4KB-paged independent L1D loads',
    ),
    BenchSpec(
        'mem_st_unpaged_tp', 'mem', 'tp', 1.0, 1.0,
        ('mov [esi], eax', 'mov [esi+4], ebx', 'mov [esi+8], edx', 'mov [esi+12], edi'),
        ops_per_repeat=4, unroll=8, setup='mov esi, 0x25000',
        notes='Unpaged independent L1D stores',
    ),
    BenchSpec(
        'mem_st_paged_tp', 'mem', 'tp', 1.0, 1.0,
        ('mov [esi], eax', 'mov [esi+4], ebx', 'mov [esi+8], edx', 'mov [esi+12], edi'),
        ops_per_repeat=4, unroll=8, paged=True, setup='mov esi, 0x25000',
        notes='4KB-paged independent L1D stores',
    ),
    BenchSpec(
        'mem_add_rm_lat', 'mem', 'lat', 2.0, 1.0,
        ('add eax, [esi]',), unroll=16, setup='mov eax, 1\nmov esi, 0x24004',
        init_mem_kind='ptr_chase',
        notes='Load-op ADD r32, [esi] (data dependent, no EA AGI)',
    ),
    BenchSpec(
        'mem_add_rm_agi_lat', 'mem', 'lat', 3.0, 4.0,
        ('add eax, [eax]',), unroll=16, setup='mov eax, 0x24100',
        init_mem_kind='ptr_chase',
        notes='Load-op ADD r32, [r32] (EA AGI chain)',
    ),
    BenchSpec(
        'mem_add_rm_tp', 'mem', 'tp', 2.0, 1.0,
        ('add eax, [esi]', 'add ebx, [esi+4]', 'add edx, [esi+8]', 'add edi, [esi+12]'),
        ops_per_repeat=4, unroll=8, setup='mov esi, 0x24000',
        init_mem_kind='ptr_chase',
        notes='Independent load-op ADD r32, [m32]',
    ),
    BenchSpec(
        'mem_add_mr_tp', 'mem', 'tp', 3.0, 1.0,
        ('add [esi], eax', 'add [esi+4], eax', 'add [esi+8], eax', 'add [esi+12], eax'),
        ops_per_repeat=4, unroll=6, setup='mov esi, 0x25000\nmov eax, 1',
        notes='Independent RMW ADD [m32], r32 (4 distinct dwords)',
    ),
    BenchSpec(
        'mem_push_pop_r32', 'mem', 'tp', 2.0, 3.0,
        ('push eax', 'pop ebx'), ops_per_repeat=1, unroll=12,
        setup='mov eax, 0x12345678',
        notes='PUSH r32 + POP r32 pair (same slot; Tetrium +1 fwd)',
    ),
    BenchSpec(
        'mem_push_pop_m32', 'mem', 'tp', 10.0, 3.0,
        ('push dword [esi]', 'pop dword [esi+4]'), ops_per_repeat=1, unroll=8,
        setup='mov esi, 0x25000',
        notes='32-bit PUSH [m32] + POP [m32] (i486: 4+6=10)',
    ),
    BenchSpec(
        'mem_stlf_32_32_paged', 'mem', 'fwd', 3.0, 4.0,
        ('mov [esi], eax', 'mov eax, [esi]', 'add eax, 1'),
        ops_per_repeat=1, unroll=12, paged=True,
        setup='mov esi, 0x25000\nmov eax, 1',
        notes='Paged store->load forward 32->32 + ADD',
    ),
    BenchSpec(
        'mem_stlf_partial_16_32', 'mem', 'fwd', 3.0, 4.0,
        ('mov [esi], ax', 'mov eax, [esi]', 'add eax, 1'),
        ops_per_repeat=1, unroll=10, setup='mov esi, 0x25000\nmov eax, 1',
        notes='Partial store->load 16->32 + ADD',
    ),
    BenchSpec(
        'mem_unaligned_split_ld', 'mem', 'lat', 5.0, 3.0,
        ('mov eax, [esi + 30]', 'add ebx, eax'),
        ops_per_repeat=1, unroll=12, setup='mov esi, 0x24000\nmov ebx, 0',
        init_mem_kind='ptr_chase',
        notes='Misaligned 32-bit load crossing 16B/32B line + ADD',
    ),

    # ===================== 3. BRANCHES, BTB, RSB & HAZARDS ===================
    BenchSpec(
        'br_taken_loop', 'branch', 'loop', 4.0, 2.0,
        ('dec ecx', 'jnz %%L'),
        ops_per_repeat=1, loop_lo=32, loop_hi=160,
        notes='Tight predicted taken loop (DEC + JNZ)',
    ),
    BenchSpec(
        'br_not_taken_tp', 'branch', 'tp', 2.0, 2.0,
        ('cmp eax, edx', 'jz %%s1', '%%s1:', 'cmp eax, edx', 'jz %%s2', '%%s2:'),
        ops_per_repeat=2, unroll=10, setup='mov eax, 1\nmov edx, 2',
        notes='Not-taken CMP + JZ pair',
    ),
    BenchSpec(
        'br_pattern_tn', 'branch', 'loop', 7.0, 6.5,
        ('test ecx, 1', 'jz %%skip', 'add eax, 1', '%%skip:', 'dec ecx', 'jnz %%L'),
        ops_per_repeat=1, loop_lo=32, loop_hi=160,
        setup='xor eax, eax',
        notes='Alternating T/N/T/N branch (gselect/bimodal test)',
    ),
    BenchSpec(
        'br_mispredict_lfsr', 'branch', 'loop', 8.5, 9.5,
        ('mov edx, eax', 'shr eax, 1', 'and edx, 1', 'jz %%z', 'xor eax, 0xB400', '%%z:', 'dec ecx', 'jnz %%L'),
        ops_per_repeat=1, loop_lo=32, loop_hi=160,
        setup='mov eax, 0xACE1',
        notes='Unpredictable 50/50 LFSR branch (measures mispredict cost)',
    ),
    BenchSpec(
        'br_call_ret_rsb', 'branch', 'tp', 8.0, 3.0,
        ('call ..@fn_ret',),
        ops_per_repeat=1, unroll=12,
        setup='jmp ..@after_fn\nalign 16\n..@fn_ret:\nret\n..@after_fn:',
        notes='Near CALL + RET pair (RSB prediction)',
    ),
    BenchSpec(
        'br_indirect_jmp', 'branch', 'loop', 9.0, 4.0,
        ('jmp eax', '..@tgt:', 'dec ecx', 'jnz %%L'),
        ops_per_repeat=1, loop_lo=32, loop_hi=160,
        setup='mov eax, ..@tgt',
        notes='Constant-target indirect JMP reg + loop',
    ),
    BenchSpec(
        'br_jcc_then_load', 'branch', 'tp', 4.0, 4.0,
        ('cmp eax, edx', 'jz %%sk', '%%sk:', 'mov ebx, [esi]', 'add ebp, ebx'),
        ops_per_repeat=1, unroll=12, paged=True,
        setup='mov eax, 1\nmov edx, 2\nmov esi, 0x24000\nmov ebp, 0',
        init_mem_kind='ptr_chase',
        notes='Not-taken JZ -> VIPT load -> ADD (checks branch->load preread!)',
    ),
    BenchSpec(
        'haz_smc_same_page', 'hazard', 'tp', 2.0, 2.0,
        ('mov [0x1C00], eax', 'add ebx, 1'),
        ops_per_repeat=1, unroll=12, setup='mov eax, 1\nmov ebx, 0',
        notes='False SMC: store on same 4KB page as code (+3KB away) + ADD',
    ),
    BenchSpec(
        'haz_rep_movsd_256', 'hazard', 'kernel', 3.0, 1.0,
        ('mov esi, 0x24000', 'mov edi, 0x25400', 'mov ecx, 256', 'rep movsd'),
        ops_per_repeat=256, unroll=1, outer_k=2, setup='cld',
        notes='REP MOVSD 256 dwords (1 KB) cycles/dword',
    ),
    BenchSpec(
        'haz_rep_stosd_256', 'hazard', 'kernel', 4.0, 1.0,
        ('mov edi, 0x25400', 'mov ecx, 256', 'rep stosd'),
        ops_per_repeat=256, unroll=1, outer_k=2, setup='cld\nmov eax, 0x55AA55AA',
        notes='REP STOSD 256 dwords (1 KB) cycles/dword',
    ),

    # ===================== 4. 32-BIT x87 FLOATING POINT (QUAKE!) =============
    BenchSpec(
        'x87_fadd_rr_lat', 'x87', 'lat', 10.0, None,
        ('fadd st0, st1',), unroll=12, outer_k=2,
        setup='fninit\nfld dword [0x26004]\nfld dword [0x26000]',
        pass_reset='fstp st0\nfld dword [0x26000]',
        init_mem_kind='fp_consts',
        notes='FADD st0, st1 dependent latency (i486: 8-20, typ 10)',
    ),
    BenchSpec(
        'x87_fadd_rr_tp', 'x87', 'tp', 10.0, None,
        ('fadd st1, st0', 'fadd st2, st0', 'fadd st3, st0', 'fadd st4, st0'),
        ops_per_repeat=4, unroll=4, outer_k=2,
        setup='fninit\nfld dword [0x26000]\nfld dword [0x26000]\nfld dword [0x26000]\nfld dword [0x26000]\nfld dword [0x26004]',
        init_mem_kind='fp_consts',
        notes='Independent FADD st(i), st0',
    ),
    BenchSpec(
        'x87_fmul_rr_lat', 'x87', 'lat', 16.0, None,
        ('fmul st0, st1',), unroll=10, outer_k=2,
        setup='fninit\nfld dword [0x26008]\nfld dword [0x26000]',
        pass_reset='fstp st0\nfld dword [0x26000]',
        init_mem_kind='fp_consts',
        notes='FMUL st0, st1 dependent latency (i486: 16)',
    ),
    BenchSpec(
        'x87_fmul_rr_tp', 'x87', 'tp', 16.0, None,
        ('fmul st1, st0', 'fmul st2, st0', 'fmul st3, st0', 'fmul st4, st0'),
        ops_per_repeat=4, unroll=4, outer_k=2,
        setup='fninit\nfld dword [0x26000]\nfld dword [0x26000]\nfld dword [0x26000]\nfld dword [0x26000]\nfld dword [0x26008]',
        init_mem_kind='fp_consts',
        notes='Independent FMUL st(i), st0',
    ),
    BenchSpec(
        'x87_fadd_m32_tp', 'x87', 'tp', 14.0, None,
        ('fadd dword [esi]', 'fxch st1', 'fadd dword [esi+4]', 'fxch st2',
         'fadd dword [esi+8]', 'fxch st3', 'fadd dword [esi+4]', 'fxch st1'),
        ops_per_repeat=4, unroll=4, outer_k=2,
        setup='fninit\nmov esi, 0x26000\nfld dword [esi]\nfld dword [esi]\nfld dword [esi]\nfld dword [esi]',
        init_mem_kind='fp_consts',
        notes='FADD [m32] + FXCH (Quake vertex transform; i486: 10+4)',
    ),
    BenchSpec(
        'x87_fmul_m32_tp', 'x87', 'tp', 15.0, None,
        ('fmul dword [esi+8]', 'fxch st1', 'fmul dword [esi+8]', 'fxch st2',
         'fmul dword [esi+8]', 'fxch st3', 'fmul dword [esi+8]', 'fxch st1'),
        ops_per_repeat=4, unroll=4, outer_k=2,
        setup='fninit\nmov esi, 0x26000\nfld dword [esi]\nfld dword [esi]\nfld dword [esi]\nfld dword [esi]',
        init_mem_kind='fp_consts',
        notes='FMUL [m32] + FXCH (Quake dot product; i486: 11+4)',
    ),
    BenchSpec(
        'x87_fdiv_64pc_lat', 'x87', 'lat', 73.0, None,
        ('fdiv st0, st1',), unroll=4, outer_k=2,
        setup='fninit\nfld dword [0x26008]\nfld dword [0x26000]',
        pass_reset='fstp st0\nfld dword [0x26000]',
        init_mem_kind='fp_consts',
        notes='FDIV 64-bit PC latency (i486: 73)',
    ),
    BenchSpec(
        'x87_fdiv_24pc_lat', 'x87', 'lat', 73.0, None,
        ('fdiv st0, st1',), unroll=4, outer_k=2,
        setup='fninit\nfnstcw [0x25040]\nand word [0x25040], 0xfcff\nfldcw [0x25040]\nfld dword [0x26008]\nfld dword [0x26000]',
        pass_reset='fstp st0\nfld dword [0x26000]',
        init_mem_kind='fp_consts',
        notes='FDIV 24-bit single-precision PC latency (Quake CW!)',
    ),
    BenchSpec(
        'x87_fdiv_24pc_overlap_int16', 'x87', 'kernel', 73.0, None,
        ('fdiv st0, st1',
         'add eax, 1', 'add ebx, 2', 'add edx, 3', 'add edi, 4',
         'add eax, 1', 'add ebx, 2', 'add edx, 3', 'add edi, 4',
         'add eax, 1', 'add ebx, 2', 'add edx, 3', 'add edi, 4',
         'add eax, 1', 'add ebx, 2', 'add edx, 3', 'add edi, 4'),
        ops_per_repeat=1, unroll=4, outer_k=2,
        setup='fninit\nfnstcw [0x25040]\nand word [0x25040], 0xfcff\nfldcw [0x25040]\nfld dword [0x26008]\nfld dword [0x26000]',
        pass_reset='fstp st0\nfld dword [0x26000]',
        init_mem_kind='fp_consts',
        notes='FDIV(24b) overlapped with 16 int ADDs (Quake D_DrawSpans8)',
    ),
    BenchSpec(
        'x87_fld_fstp_m32_tp', 'x87', 'tp', 10.0, None,
        ('fld dword [esi]', 'fstp dword [edi]'),
        ops_per_repeat=1, unroll=10, outer_k=2,
        setup='fninit\nmov esi, 0x26000\nmov edi, 0x25100',
        init_mem_kind='fp_consts',
        notes='FLD [m32] + FSTP [m32] pair (i486: 3+7=10)',
    ),
    BenchSpec(
        'x87_fild_fistp_m32_tp', 'x87', 'tp', 44.9, None,
        ('fild dword [esi]', 'fistp dword [edi]'),
        ops_per_repeat=1, unroll=8, outer_k=2,
        setup='fninit\nmov esi, 0x26010\nmov edi, 0x25120',
        init_mem_kind='fp_consts',
        notes='FILD [m32] + FISTP [m32] pair (i486: 11.5+33.4)',
    ),
    BenchSpec(
        'x87_fistp_mov_fwd', 'x87', 'fwd', 38.4, None,
        ('fld st0', 'fistp dword [esi]', 'mov eax, [esi]', 'add ebx, eax'),
        ops_per_repeat=1, unroll=8, outer_k=2, paged=True,
        setup='fninit\nmov esi, 0x25140\nmov ebx, 0\nfld dword [0x26000]',
        init_mem_kind='fp_consts',
        notes='Paged FLD + FISTP [m32] -> MOV r32,[m32] + ADD (Quake hot FP->int!)',
    ),
    BenchSpec(
        'x87_fxch_overhead', 'x87', 'tp', 4.0, None,
        ('fxch st1', 'fxch st2', 'fxch st3', 'fxch st1'),
        ops_per_repeat=4, unroll=8,
        setup='fninit\nfld1\nfld1\nfld1\nfld1',
        notes='FXCH st(i) throughput (i486: 4)',
    ),
    BenchSpec(
        'x87_fcomp_fnstsw_branch', 'x87', 'kernel', 12.0, None,
        ('fld st0', 'fcomp st2', 'fnstsw ax', 'test ah, 0x41', 'add ebx, 1'),
        ops_per_repeat=1, unroll=8, outer_k=2,
        setup='fninit\nfld dword [0x26004]\nfld dword [0x26000]\nmov ebx, 0',
        init_mem_kind='fp_consts',
        notes='Quake FP compare idiom: FLD + FCOMP + FNSTSW AX + TEST AH',
    ),

    # ===================== 5. DOOM & QUAKE INNER-LOOP KERNELS ================
    BenchSpec(
        'doom_fixedmul_paged', 'kernel', 'kernel', 16.0, 7.0,
        ('mov eax, esi', 'imul edx', 'shrd eax, edx, 16', 'add ebx, eax'),
        ops_per_repeat=1, unroll=12, outer_k=4, paged=True,
        setup='mov esi, 0x00018000\nmov edx, 0x00024000\nxor ebx, ebx',
        notes='DOOM FixedMul (16.16 IMUL + SHRD 16; i486 min 1+13+2+1=17, ~16+)',
    ),
    BenchSpec(
        'doom_drawcol_px_paged', 'kernel', 'kernel', 13.0, 15.0,
        (
            'mov eax, edx',             # frac
            'sar eax, 16',              # frac >> 16
            'and eax, 127',             # & 127
            'movzx eax, byte [esi+eax]',# source[idx]
            'mov al, [ebx+eax]',        # dc_colormap[texel]
            'mov [edi], al',            # *dest = px
            'add edx, ecx',             # frac += fracstep
            'add edi, 320',             # dest += SCREENWIDTH
        ),
        ops_per_repeat=1, unroll=8, outer_k=4, paged=True,
        setup='mov esi, 0x24000\nmov ebx, 0x24200\nmov edx, 0\nmov ecx, 0x00014000',
        pass_reset='mov edi, 0x28000',
        init_mem_kind='doom',
        notes='DOOM R_DrawColumn wall pixel step (paged, 1 px/op)',
    ),
    BenchSpec(
        'doom_drawspan_px_paged', 'kernel', 'kernel', 14.0, 12.0,
        (
            'mov eax, edx',             # xfrac
            'shld eax, ecx, 6',         # combine yfrac high bits
            'and eax, 0x0FFF',          # 64x64 flat mask
            'movzx eax, byte [esi+eax]',# ds_source[spot]
            'mov al, [ebx+eax]',        # ds_colormap[texel]
            'mov [edi], al',            # *dest = px
            'add edx, 0x00010000',      # xfrac += xstep
            'add ecx, 0x00008000',      # yfrac += ystep
            'inc edi',                  # dest++
        ),
        ops_per_repeat=1, unroll=8, outer_k=4, paged=True,
        setup='mov esi, 0x24000\nmov ebx, 0x24200\nmov edx, 0\nmov ecx, 0',
        pass_reset='mov edi, 0x28000',
        init_mem_kind='doom',
        notes='DOOM R_DrawSpan floor/ceiling pixel step (SHLD + LUT, paged)',
    ),
    BenchSpec(
        'quake_polyset_px_paged', 'kernel', 'kernel', 16.0, 13.0,
        (
            'mov eax, edx',
            'ror eax, 16',              # high word = z/s int part
            'cmp ax, [ebp]',            # z-buffer test (always pass)
            'jb %%skip',
            'mov [ebp], ax',            # update z-buffer
            'movzx eax, byte [esi]',    # skin texel
            'mov al, [ebx+eax]',        # colormap[light + texel]
            'mov [edi], al',            # framebuffer write
            '%%skip:',
            'add edx, ecx',             # step fixed-point
            'add ebp, 2',               # zptr++
            'inc edi',                  # pdest++
        ),
        ops_per_repeat=1, unroll=8, outer_k=4, paged=True,
        setup='mov esi, 0x24000\nmov ebx, 0x24200\nmov edx, 0x10000000\nmov ecx, 0x00010000',
        pass_reset='mov edi, 0x28000\nmov ebp, 0x2A000',
        init_mem_kind='doom',
        notes='Quake D_PolysetDrawSpans8 affine model pixel (ROR 16 + Z-buf, paged)',
    ),
    BenchSpec(
        'quake_span16_paged', 'kernel', 'kernel', 125.4, None,
        (
            # Quake D_DrawSpans8 inner span kernel:
            # 1/z FDIV(24b) overlapped with integer 4-pixel affine texture plot + FISTP->MOV
            'fld dword [esi+12]',      # 1.0
            'fdiv dword [esi+8]',      # 1/z (24-bit PC)
            'mov edx, [ebp]',          # load s/t step
            'mov edi, [ebp+4]',        # load dest ptr
            'mov eax, ebx', 'shr eax, 16', 'mov al, [0x24000 + eax]', 'mov [edi], al', 'add ebx, edx',
            'mov eax, ebx', 'shr eax, 16', 'mov al, [0x24000 + eax]', 'mov [edi+1], al', 'add ebx, edx',
            'mov eax, ebx', 'shr eax, 16', 'mov al, [0x24000 + eax]', 'mov [edi+2], al', 'add ebx, edx',
            'mov eax, ebx', 'shr eax, 16', 'mov al, [0x24000 + eax]', 'mov [edi+3], al', 'add ebx, edx',
            'fmul dword [esi]',        # s_end = s * (1/z)
            'fistp dword [ebp+8]',     # convert to fixed-point int
            'mov eax, [ebp+8]',        # reload fixed-point int (STLF!)
            'sub eax, ebx',            # span delta
            'sar eax, 4',              # / 16
            'mov [ebp], eax',          # store step
        ),
        ops_per_repeat=1, unroll=4, outer_k=2, paged=True,
        setup=(
            'fninit\nfnstcw [0x25040]\nand word [0x25040], 0xfcff\nfldcw [0x25040]\n'
            'mov esi, 0x26000\nmov ebp, 0x25200\n'
            'mov dword [ebp+4], 0x25300'
        ),
        pass_reset='mov dword [ebp], 0x00010000\nmov ebx, 0',
        init_mem_kind='fp_consts',
        notes='Paged Quake D_DrawSpans8 span (16-pixel inner loop)',
    ),
]


def build_initial_memory(kind: str, paged: bool) -> bytearray:
    mem = bytearray(MEM_SIZE)

    if paged:
        # PD at 0x10000, PT0 at 0x11000: identity map 0x00000..0x5FFFF (96 x 4KB pages)
        struct.pack_into('<I', mem, 0x10000, 0x00011067)
        for idx, val in enumerate(identity_pt(0x00000, 96, 0x067)):
            struct.pack_into('<I', mem, 0x11000 + 4 * idx, val)

    if kind == 'ptr_chase':
        base = 0x24000
        ring = 8
        for i in range(ring):
            nxt = base + ((i + 1) % ring) * 32
            struct.pack_into('<I', mem, base + i * 32, nxt)
        for off in range(4, 256, 4):
            if off % 32 == 0:
                continue
            struct.pack_into('<I', mem, base + off, 0x11220000 + off)
    elif kind == 'fp_consts':
        vals = [
            struct.pack('<f', 1.5),
            struct.pack('<f', 0.25),
            struct.pack('<f', 1.0001),
            struct.pack('<f', 1.0),
            struct.pack('<i', 12345),
        ]
        for idx, raw in enumerate(vals):
            mem[0x26000 + idx * 4 : 0x26000 + idx * 4 + 4] = raw
        for off in range(256):
            mem[0x24000 + off] = (off * 37) & 0xFF
    elif kind == 'doom':
        # 4KB flat/texture at 0x24000, 256B colormap at 0x24200, z-buffer zeros at 0x2A000
        for off in range(4096):
            mem[0x24000 + off] = (off * 29 + 7) & 0xFF
        for off in range(256):
            mem[0x24200 + off] = (off ^ 0x5A) & 0xFF

    return mem


def expand_unrolled(body: tuple[str, ...], copies: int, tag: str) -> str:
    lines: list[str] = []
    for k in range(copies):
        for line in body:
            lines.append('    ' + line.replace('%%', f'.{tag}_{k}_'))
    return '\n'.join(lines)


def generate_asm(spec: BenchSpec) -> str:
    paging_enable = ''
    if spec.paged:
        paging_enable = (
            '    mov eax, 0x00010000\n'
            '    mov cr3, eax\n'
            '    mov eax, cr0\n'
            '    or eax, 0x80000000\n'
            '    mov cr0, eax\n'
            '    jmp short .paged_on\n'
            '.paged_on:\n'
        )
    setup_lines = spec.setup.replace('%%', '.S_')
    reset_lines = spec.pass_reset.replace('%%', '.R_')

    # Scratch area at 0x25060..0x250BF (never touched by benchmarks):
    #   0x25060: outer loop counter
    #   0x25064: saved eax during timer read
    #   0x25068: t0_cyc
    #   0x2506C: t0_uop
    #   0x25070: dt1_cyc
    #   0x25074: dt1_uop
    #   0x25078: trip count for loop benches
    if spec.loop_lo > 0:
        loop_body = '\n'.join(
            '    ' + line.replace('%%L', '.L_loop').replace('%%', '.L_')
            for line in spec.body
        )
        return (
            'bits 32\n'
            'org 0x1000\n'
            'entry:\n'
            f'{paging_enable}'
            f'{setup_lines}\n'
            '    ; Warmup loop at exact PC\n'
            f'    mov dword [0x25078], {spec.loop_lo}\n'
            '    call bench_loop\n'
            '    ; Pass A: loop_lo iterations\n'
            '    mov [0x25064], eax\n'
            '    in eax, 0xf8\n'
            '    mov [0x2506c], eax\n'
            '    in eax, 0xfc\n'
            '    mov [0x25068], eax\n'
            '    mov eax, [0x25064]\n'
            f'    mov dword [0x25078], {spec.loop_lo}\n'
            '    call bench_loop\n'
            '    mov [0x25064], eax\n'
            '    in eax, 0xfc\n'
            '    sub eax, [0x25068]\n'
            '    mov [0x25070], eax\n'
            '    in eax, 0xf8\n'
            '    sub eax, [0x2506c]\n'
            '    mov [0x25074], eax\n'
            '    mov eax, [0x25064]\n'
            '    ; Pass B: loop_hi iterations\n'
            '    mov [0x25064], eax\n'
            '    in eax, 0xf8\n'
            '    mov [0x2506c], eax\n'
            '    in eax, 0xfc\n'
            '    mov [0x25068], eax\n'
            '    mov eax, [0x25064]\n'
            f'    mov dword [0x25078], {spec.loop_hi}\n'
            '    call bench_loop\n'
            '    mov [0x25064], eax\n'
            '    in eax, 0xfc\n'
            '    sub eax, [0x25068]\n'
            '    sub eax, [0x25070]\n'
            '    out 0xe4, eax\n'
            '    in eax, 0xf8\n'
            '    sub eax, [0x2506c]\n'
            '    sub eax, [0x25074]\n'
            '    out 0xdc, eax\n'
            '    mov al, 0xff\n'
            '    out 0xe0, al\n'
            '    hlt\n'
            '\n'
            'align 16\n'
            'bench_loop:\n'
            f'{reset_lines}\n'
            '    mov ecx, [0x25078]\n'
            'align 16\n'
            '.L_loop:\n'
            f'{loop_body}\n'
            '    ret\n'
        )

    body_1x = expand_unrolled(spec.body, spec.unroll, 'A')
    body_2x = expand_unrolled(spec.body, spec.unroll * 2, 'B')
    return (
        'bits 32\n'
        'org 0x1000\n'
        'entry:\n'
        f'{paging_enable}'
        f'{setup_lines}\n'
        '    ; Warmup both 1x and 2x subroutines (L1I/L1D/ITLB/DTLB/BTB/RSB)\n'
        f'    mov dword [0x25060], {spec.warmup}\n'
        '.warm1:\n'
        '    call bench_1x\n'
        '    dec dword [0x25060]\n'
        '    jnz .warm1\n'
        f'    mov dword [0x25060], {spec.warmup}\n'
        '.warm2:\n'
        '    call bench_2x\n'
        '    dec dword [0x25060]\n'
        '    jnz .warm2\n'
        '    ; Timed Pass A: K calls to bench_1x (N copies)\n'
        '    mov [0x25064], eax\n'
        '    in eax, 0xf8\n'
        '    mov [0x2506c], eax\n'
        '    in eax, 0xfc\n'
        '    mov [0x25068], eax\n'
        '    mov eax, [0x25064]\n'
        f'    mov dword [0x25060], {spec.outer_k}\n'
        'align 16\n'
        '.pass1:\n'
        '    call bench_1x\n'
        '    dec dword [0x25060]\n'
        '    jnz .pass1\n'
        '    mov [0x25064], eax\n'
        '    in eax, 0xfc\n'
        '    sub eax, [0x25068]\n'
        '    mov [0x25070], eax\n'
        '    in eax, 0xf8\n'
        '    sub eax, [0x2506c]\n'
        '    mov [0x25074], eax\n'
        '    mov eax, [0x25064]\n'
        '    ; Timed Pass B: K calls to bench_2x (2N copies)\n'
        '    mov [0x25064], eax\n'
        '    in eax, 0xf8\n'
        '    mov [0x2506c], eax\n'
        '    in eax, 0xfc\n'
        '    mov [0x25068], eax\n'
        '    mov eax, [0x25064]\n'
        f'    mov dword [0x25060], {spec.outer_k}\n'
        'align 16\n'
        '.pass2:\n'
        '    call bench_2x\n'
        '    dec dword [0x25060]\n'
        '    jnz .pass2\n'
        '    mov [0x25064], eax\n'
        '    in eax, 0xfc\n'
        '    sub eax, [0x25068]\n'
        '    sub eax, [0x25070]\n'
        '    out 0xe4, eax\n'
        '    in eax, 0xf8\n'
        '    sub eax, [0x2506c]\n'
        '    sub eax, [0x25074]\n'
        '    out 0xdc, eax\n'
        '    mov al, 0xff\n'
        '    out 0xe0, al\n'
        '    hlt\n'
        '\n'
        'align 16\n'
        'bench_1x:\n'
        f'{reset_lines}\n'
        f'{body_1x}\n'
        '    ret\n'
        '\n'
        'align 16\n'
        'bench_2x:\n'
        f'{reset_lines}\n'
        f'{body_2x}\n'
        '    ret\n'
    )


def run_sim(sim_path: Path, raw_path: Path, cwd: Path, max_cycles: int = 400000) -> tuple[int | None, int | None, str]:
    cmd = [
        str(sim_path),
        f'+raw_mem={raw_path}',
        '+start_protected=1',
        '+code_phys_base=0',
        '+cs_base=0', '+ds_base=0', '+ss_base=0', '+es_base=0', '+fs_base=0', '+gs_base=0',
        '+cs_flags=43488', '+ds_flags=10720', '+ss_flags=10720', '+es_flags=10720', '+fs_flags=10720', '+gs_flags=10720',
        '+eip=4096',
        '+cr0=17',       # PE=1, ET=1 (EM=0, TS=0 -> native x87)
        '+init_esp=20000',
        f'+cycles={max_cycles}',
    ]
    res = subprocess.run(cmd, cwd=str(cwd), text=True, capture_output=True)
    out = res.stdout + '\n' + res.stderr
    if res.returncode != 0:
        return None, None, f'rc={res.returncode}: {out[-240:].strip()}'
    if 'TIMEOUT' in out or ('HLT EXECUTED' not in out and 'Failure data:' not in out):
        return None, None, f'no exit: {out[-240:].strip()}'

    m_data = re.search(r'(?:data=|Test data:\s*|Failure data:\s*)0x([0-9A-Fa-f]{8})', out)
    if not m_data:
        return None, None, f'missing data: {out[-240:].strip()}'
    delta_cyc = int(m_data.group(1), 16)
    if delta_cyc >= 0x80000000:
        delta_cyc -= 0x100000000

    m_uops = re.search(r'(?:uops=|Bench uops:\s*)0x([0-9A-Fa-f]{8})', out)
    delta_uops = int(m_uops.group(1), 16) if m_uops else None
    if delta_uops is not None and delta_uops >= 0x80000000:
        delta_uops -= 0x100000000

    return delta_cyc, delta_uops, ''


def run_one_bench(args: tuple[BenchSpec, str, str | None]) -> dict:
    spec, sim_path, ref_sim = args
    with tempfile.TemporaryDirectory(prefix=f'z486_t_{spec.name}_') as tmp:
        tmp_dir = Path(tmp)
        asm_path = tmp_dir / 'b.asm'
        bin_path = tmp_dir / 'b.bin'
        raw_path = tmp_dir / 'mem.bin'

        asm_path.write_text(generate_asm(spec))
        res_nasm = subprocess.run(
            ['nasm', '-f', 'bin', str(asm_path), '-o', str(bin_path)],
            text=True, capture_output=True,
        )
        if res_nasm.returncode != 0:
            return {'name': spec.name, 'error': f'nasm failed: {res_nasm.stderr.strip()}'}

        code = bin_path.read_bytes()
        if 0x1000 + len(code) > 0x10000:
            return {'name': spec.name, 'error': f'code too large ({len(code)} bytes)'}

        mem = build_initial_memory(spec.init_mem_kind, spec.paged)
        mem[0x1000 : 0x1000 + len(code)] = code
        raw_path.write_bytes(mem)

        ops = (spec.loop_hi - spec.loop_lo) * spec.ops_per_repeat if spec.loop_lo > 0 else (
            spec.outer_k * spec.unroll * spec.ops_per_repeat
        )

        x_cyc, x_uops, x_err = run_sim(Path(sim_path), raw_path, Path(sim_path).parents[1])
        if x_err:
            return {'name': spec.name, 'error': f'z486 {x_err}'}

        z_cyc_per_op = None
        if ref_sim:
            z_cyc, _, z_err = run_sim(Path(ref_sim), raw_path, Path(ref_sim).parents[1])
            if not z_err and z_cyc is not None:
                z_cyc_per_op = round(z_cyc / ops, 2)

        x_cyc_per_op = round(x_cyc / ops, 2)
        x_uops_per_op = round(x_uops / ops, 2) if x_uops is not None else 0.0
        return {
            'name': spec.name,
            'category': spec.category,
            'kind': spec.kind,
            'z486_uops': x_uops_per_op,
            'z486_cyc': x_cyc_per_op,
            'ref_cyc': z_cyc_per_op,
            'i486_cyc': spec.i486_cyc,
            'tetrium_cyc': spec.tetrium_cyc,
            'ops': ops,
            'notes': spec.notes,
        }


def fmt_opt(v: float | None, width: int = 6) -> str:
    return f'{v:{width}.2f}' if v is not None else f'{"--":>{width}s}'


def main() -> int:
    ap = argparse.ArgumentParser(description='z486 timing suite vs i486DX and TetriumSX')
    ap.add_argument('--sim', default=str(DEFAULT_SIM), help='Path to z486 Vtb_protected_mode')
    ap.add_argument('--ref-sim', default='', help='Optional reference Vtb_protected_mode for side-by-side comparison')
    ap.add_argument('--filter', default='', help='Substring filter on benchmark name or category')
    ap.add_argument('--jobs', type=int, default=min(12, os.cpu_count() or 4), help='Parallel workers')
    ap.add_argument('--json', default='', help='Write results JSON to file')
    ap.add_argument('--compare', default='', help='Compare against saved JSON baseline')
    args = ap.parse_args()

    sim_path = Path(args.sim)
    if not sim_path.exists():
        print(f'ERROR: simulator not found: {sim_path}', file=sys.stderr)
        print('Run: make -C tests obj_dir_x87/Vtb_protected_mode', file=sys.stderr)
        return 1

    ref_sim = str(Path(args.ref_sim)) if args.ref_sim and Path(args.ref_sim).exists() else None

    specs = BENCHMARKS
    if args.filter:
        f = args.filter.lower()
        specs = [s for s in specs if f in s.name.lower() or f in s.category.lower()]
    if not specs:
        print(f'No benchmarks matched filter {args.filter!r}', file=sys.stderr)
        return 1

    t0 = time.monotonic()
    results_map: dict[str, dict] = {}
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        futs = [pool.submit(run_one_bench, (s, str(sim_path), ref_sim)) for s in specs]
        for fut in as_completed(futs):
            r = fut.result()
            results_map[r['name']] = r
    elapsed = time.monotonic() - t0

    baseline: dict[str, dict] = {}
    if args.compare:
        raw = json.loads(Path(args.compare).read_text())
        for item in raw.get('results', []):
            baseline[item['name']] = item

    ordered = [results_map[s.name] for s in specs]
    errors = [r for r in ordered if 'error' in r]

    print(f'z486 Timing & Microarchitecture Report ({len(specs)} kernels in {elapsed:.1f}s)')
    print(f'  z486     : {sim_path}')
    if ref_sim:
        print(f'  ref      : {ref_sim}')
    print('  i486DX   : Intel486 PRM (1992) / Data Sheet Table 10.1 (cache hit)')
    print('  TetriumSX: documented 8-stage scalar pipeline (integer only, no x87 FPU)')
    print('-' * 116)
    if args.compare:
        print(f'{"Benchmark":28s} {"Kind":6s} {"uops":>5s} | {"z486":>6s} {"base":>6s} {"d%":>6s} | {"ref":>6s} {"i486":>6s} {"TetrSX":>6s} | Notes')
    else:
        print(f'{"Benchmark":28s} {"Kind":6s} {"uops":>5s} | {"z486":>6s} {"ref":>6s} {"i486":>6s} {"TetrSX":>6s} | {"z/486":>5s} {"z/Tet":>5s} | Notes')
    print('-' * 116)

    last_cat = None
    for r in ordered:
        if 'error' in r:
            print(f'{r["name"]:28s} ERROR: {r["error"]}')
            continue
        if last_cat is not None and r['category'] != last_cat:
            print()
        last_cat = r['category']
        xc = r['z486_cyc']
        zc = r['ref_cyc']
        ic = r['i486_cyc']
        tc = r['tetrium_cyc']
        r486 = f'{xc / ic:4.2f}x' if ic > 0 else '   --'
        rtet = f'{xc / tc:4.2f}x' if (tc is not None and tc > 0) else '   --'
        if args.compare and r['name'] in baseline and 'z486_cyc' in baseline[r['name']]:
            bc = baseline[r['name']]['z486_cyc']
            dp = ((xc - bc) / bc * 100.0) if bc > 0 else 0.0
            print(
                f'{r["name"]:28s} {r["kind"]:6s} {r["z486_uops"]:5.2f} | '
                f'{xc:6.2f} {bc:6.2f} {dp:+5.1f}% | '
                f'{fmt_opt(zc)} {ic:6.2f} {fmt_opt(tc)} | {r["notes"]}'
            )
        else:
            print(
                f'{r["name"]:28s} {r["kind"]:6s} {r["z486_uops"]:5.2f} | '
                f'{xc:6.2f} {fmt_opt(zc)} {ic:6.2f} {fmt_opt(tc)} | '
                f'{r486:>5s} {rtet:>5s} | {r["notes"]}'
            )
    print('-' * 116)

    valid = [r for r in ordered if 'error' not in r]
    if valid:
        # Geometric mean ratios across integer+mem+branch+hazard+kernel vs i486, TetriumSX, and ref
        import math
        def geomean(vals: list[float]) -> float:
            return math.exp(sum(math.log(v) for v in vals) / len(vals)) if vals else 0.0

        vs_486_all = [r['z486_cyc'] / r['i486_cyc'] for r in valid if r['i486_cyc'] > 0 and r['z486_cyc'] > 0]
        vs_486_x87 = [r['z486_cyc'] / r['i486_cyc'] for r in valid if r['category'] == 'x87' and r['i486_cyc'] > 0 and r['z486_cyc'] > 0]
        vs_tet_int = [r['z486_cyc'] / r['tetrium_cyc'] for r in valid if r['tetrium_cyc'] and r['z486_cyc'] > 0]
        vs_ref = [r['z486_cyc'] / r['ref_cyc'] for r in valid if r['ref_cyc'] and r['z486_cyc'] > 0]

        parts = [f'GeoMean cycles ratio (lower=faster): vs i486DX={geomean(vs_486_all):.2f}x']
        if vs_486_x87:
            parts.append(f'x87 vs i486DX={geomean(vs_486_x87):.2f}x')
        if vs_tet_int:
            parts.append(f'int/mem/br vs TetriumSX={geomean(vs_tet_int):.2f}x')
        if vs_ref:
            parts.append(f'vs ref={geomean(vs_ref):.2f}x')
        print('  ' + '  |  '.join(parts))

        # Top gaps vs TetriumSX (integer/mem/br) and vs i486DX (all)
        gaps_tet = sorted(
            [r for r in valid if r['tetrium_cyc'] and r['z486_cyc'] > r['tetrium_cyc'] * 1.15],
            key=lambda r: r['z486_cyc'] / r['tetrium_cyc'], reverse=True,
        )[:10]
        if gaps_tet:
            print('\nTop Gaps vs. TetriumSX (sorted by z486/TetriumSX cycle ratio):')
            for r in gaps_tet:
                ratio = r['z486_cyc'] / r['tetrium_cyc']
                print(
                    f'  {ratio:5.2f}x  {r["name"]:28s} z486={r["z486_cyc"]:6.2f} '
                    f'(Tet={r["tetrium_cyc"]:5.2f}, i486={r["i486_cyc"]:5.2f}, ref={fmt_opt(r["ref_cyc"], 5)}) -- {r["notes"]}'
                )

        gaps_ref = sorted(
            [r for r in valid if r['ref_cyc'] and r['z486_cyc'] > r['ref_cyc'] * 1.05],
            key=lambda r: r['z486_cyc'] / r['ref_cyc'], reverse=True,
        )[:10]
        if gaps_ref:
            print('\nRegressions vs. reference:')
            for r in gaps_ref:
                ratio = r['z486_cyc'] / r['ref_cyc']
                print(
                    f'  {ratio:5.2f}x  {r["name"]:28s} z486={r["z486_cyc"]:6.2f} vs ref={r["ref_cyc"]:6.2f} -- {r["notes"]}'
                )

    if args.json:
        Path(args.json).write_text(json.dumps({'results': ordered}, indent=2) + '\n')
        print(f'\nSaved JSON to {args.json}')

    return 1 if errors else 0


if __name__ == '__main__':
    raise SystemExit(main())
