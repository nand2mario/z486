#!/usr/bin/env python3
"""Generate the x87 transcendental programs for z486 (x87_poly_rom.svh).

FSIN, FCOS, FSINCOS, FPTAN, FPATAN, F2XM1, FYL2X and FYL2XP1 all run as short
programs of the executor's own operations (MUL, ADD, SUB, DIV, RND, CMP),
sequenced by x87_control's polynomial engine. Replaces the 10-M10K logexp ROM
and 70-bit/1-DSP logexp interpolator with zero extra M10Ks.
"""

from __future__ import annotations

import argparse
import math
import random
import struct
from pathlib import Path

import mpmath

mpmath.mp.prec = 200


def rn(x) -> float:
    return float(mpmath.mpf(x))


def trunc_bits(x, bits: int) -> float:
    m, e = mpmath.frexp(mpmath.mpf(x))
    scaled = mpmath.floor(m * 2**bits)
    return float(mpmath.ldexp(scaled, e - bits))


def hilo(x) -> tuple[float, float]:
    hi = rn(x)
    return hi, rn(mpmath.mpf(x) - hi)


def h2d(h: int) -> float:
    return struct.unpack(">d", h.to_bytes(8, "big"))[0]


PI = mpmath.pi
PIO2 = PI / 2
LN2 = mpmath.log(2)
TWO_OVER_LN2 = 2 / LN2

P1 = trunc_bits(PIO2, 33)
P2 = trunc_bits(PIO2 - P1, 33)
P3 = trunc_bits(PIO2 - P1 - P2, 33)
P4 = rn(PIO2 - P1 - P2 - P3)

S = [h2d(v) for v in (0xBFC5555555555549, 0x3F8111111110F8A6, 0xBF2A01A019C161D5,
                      0x3EC71DE357B1FE7D, 0xBE5AE5E68A2B9CEB, 0x3DE5D93A5ACFD57C)]
C = [h2d(v) for v in (0x3FA555555555554C, 0xBF56C16C16C15177, 0x3EFA01A019CB1590,
                      0xBE927E4F809C52AD, 0x3E21EE9EBDB4B1C4, 0xBDA8FAE9BE8838D4)]
AT = [h2d(v) for v in (0x3FD555555555550D, 0xBFC999999998EBC4, 0x3FC24924920083FF,
                       0xBFBC71C6FE231671, 0x3FB745CDC54C206E, 0xBFB3B0F2AF749A6D,
                       0x3FB10D66A0D03D51, 0xBFADDE2D52DEFD9A, 0x3FA97B4B24760DEB,
                       0xBFA2B4442C6A6C2F, 0x3F90AD3AE322DA11)]
ATAN_C = [mpmath.mpf(0), mpmath.atan(mpmath.mpf(1) / 2), PI / 4]
ATAN_TABLES = {
    "A": [hilo(a) for a in ATAN_C],
    "B": [hilo(PIO2 - a) for a in ATAN_C],
    "C": [hilo(PI - a) for a in ATAN_C],
    "D": [hilo(PIO2 + a) for a in ATAN_C],
}

LN2_HI = trunc_bits(LN2, 26)
LN2_LO = rn(LN2 - LN2_HI)
# (exp(t) - 1 - t) / t^2 = sum_{k=2..14} 1 / k! * t^(k-2) for |t| <= ln(2)
EXPM1_COEFFS = [rn(1 / mpmath.factorial(k)) for k in range(2, 17)]

# log2((1+f)/(1-f)) = f * sum_{k=0..9} (2/ln 2)/(2k+1) * f^(2k) for |f| <= 0.1716
LOG2_COEFFS = [rn(TWO_OVER_LN2 / (2 * k + 1)) for k in range(10)]

CONSTS: list[tuple[str, float]] = [
    ("TWO_OVER_PI", rn(2 / PI)),
    ("P1", P1), ("P2", P2), ("P3", P3), ("P4", P4),
    *[(f"S{i + 1}", v) for i, v in enumerate(S)],
    *[(f"C{i + 1}", v) for i, v in enumerate(C)],
    ("HALF", 0.5), ("ONE", 1.0), ("TWO", 2.0), ("SQRT2", rn(mpmath.sqrt(2))),
    ("LN2_HI", LN2_HI), ("LN2_LO", LN2_LO),
    ("K7_16", 7 / 16), ("K11_16", 11 / 16),
    ("CT0", 0.0), ("CT1", 0.5), ("CT2", 1.0),
    *[(f"HI{q}{i}", hl[0]) for q, tab in ATAN_TABLES.items() for i, hl in enumerate(tab)],
    *[(f"LO{q}{i}", hl[1]) for q, tab in ATAN_TABLES.items() for i, hl in enumerate(tab)],
    *[(f"AT{i}", v) for i, v in enumerate(AT)],
    *[(f"E{i + 2}", v) for i, v in enumerate(EXPM1_COEFFS)],
    *[(f"L{i}", v) for i, v in enumerate(LOG2_COEFFS)],
]
CONST_INDEX = {name: i for i, (name, _) in enumerate(CONSTS)}
assert len(CONSTS) <= 128

OPS = {"MUL": 0, "ADD": 1, "SUB": 2, "DIV": 3, "RND": 4, "CMP": 5, "AUX": 6}
PREDS = ["ALWAYS", "Q0", "Q1", "Q2", "Q3", "Q0S", "Q1S", "Q2S", "Q3S",
         "Q0C", "Q1C", "Q2C", "Q3C", "SWAP", "NOSWAP", "YNEG", "QA", "QB", "QC", "QD"]
PRED = {name: i for i, name in enumerate(PREDS)}
SETP = {"NONE": 0, "SWAP": 1, "ID1": 2, "ID2": 3}
SLOTS = ["IN_A", "IN_B", "N", "R", "Z", "T1", "P", "Q", "S", "C", "H",
         "T", "U", "V", "W", "A2"]
SLOT = {name: i for i, name in enumerate(SLOTS)}
assert not set(SLOTS) & {name for name, _ in CONSTS}


class Op:
    def __init__(self, op, a=None, b=None, dest="T1", pred="ALWAYS", final=False,
                 setp="NONE", a_neg=False, a_abs=False, b_abs=False, a_id=False, b_id=False):
        self.op, self.a, self.b, self.dest = op, a, b, dest
        self.pred, self.final, self.setp = pred, final, setp
        self.a_neg, self.a_abs, self.b_abs, self.a_id, self.b_id = a_neg, a_abs, b_abs, a_id, b_id


def horner(acc: str, var: str, coeffs: list[str]) -> list[Op]:
    ops = [Op("MUL", var, coeffs[-1], acc)]
    for k in reversed(coeffs[:-1]):
        ops.append(Op("ADD", acc, k, acc))
        if k != coeffs[0]:
            ops.append(Op("MUL", acc, var, acc))
    return ops


SINCOS = [
    Op("MUL", "IN_A", "TWO_OVER_PI", "T1"),
    Op("RND", "T1", None, "N"),
    Op("MUL", "N", "P1", "T1"), Op("SUB", "IN_A", "T1", "U"),
    Op("MUL", "N", "P2", "T1"), Op("MUL", "N", "P3", "W"), Op("ADD", "T1", "W", "T1"),
    Op("MUL", "N", "P4", "W"), Op("ADD", "T1", "W", "T1"),
    Op("SUB", "U", "T1", "R"), Op("SUB", "U", "R", "W"), Op("SUB", "W", "T1", "V"),
    Op("MUL", "R", "R", "Z"),
    *horner("P", "Z", ["S1", "S2", "S3", "S4", "S5", "S6"]),
    Op("MUL", "R", "Z", "T1"), Op("MUL", "T1", "P", "T1"), Op("ADD", "T1", "V", "T1"),
    Op("ADD", "R", "T1", "S"),
    *horner("Q", "Z", ["C1", "C2", "C3", "C4", "C5", "C6"]),
    Op("MUL", "Z", "Z", "T1"), Op("MUL", "T1", "Q", "T1"),
    Op("MUL", "R", "V", "W"), Op("SUB", "T1", "W", "T1"),
    Op("MUL", "Z", "HALF", "H"), Op("SUB", "H", "T1", "T1"), Op("SUB", "ONE", "T1", "C"),
    Op("AUX", "C", pred="Q0"), Op("AUX", "S", pred="Q1", a_neg=True),
    Op("AUX", "C", pred="Q2", a_neg=True), Op("AUX", "S", pred="Q3"),
    Op("MUL", "S", "ONE", pred="Q0S", final=True),
    Op("MUL", "C", "ONE", pred="Q1S", final=True),
    Op("MUL", "S", "ONE", pred="Q2S", final=True, a_neg=True),
    Op("MUL", "C", "ONE", pred="Q3S", final=True, a_neg=True),
    Op("MUL", "C", "ONE", pred="Q0C", final=True),
    Op("MUL", "S", "ONE", pred="Q1C", final=True, a_neg=True),
    Op("MUL", "C", "ONE", pred="Q2C", final=True, a_neg=True),
    Op("MUL", "S", "ONE", pred="Q3C", final=True),
]

ATAN = [
    Op("CMP", "IN_B", "IN_A", None, setp="SWAP", a_abs=True, b_abs=True),
    Op("DIV", "IN_A", "IN_B", "T", pred="NOSWAP", a_abs=True, b_abs=True),
    Op("DIV", "IN_B", "IN_A", "T", pred="SWAP", a_abs=True, b_abs=True),
    Op("CMP", "T", "K7_16", None, setp="ID1"),
    Op("CMP", "T", "K11_16", None, setp="ID2"),
    Op("SUB", "T", "CT0", "U", b_id=True),
    Op("MUL", "T", "CT0", "V", b_id=True),
    Op("ADD", "V", "ONE", "V"),
    Op("DIV", "U", "V", "T"),
    Op("MUL", "T", "T", "Z"), Op("MUL", "Z", "Z", "W"),
    *horner("P", "W", ["AT0", "AT2", "AT4", "AT6", "AT8", "AT10"]),
    Op("MUL", "P", "Z", "P"),
    *horner("A2", "W", ["AT1", "AT3", "AT5", "AT7", "AT9"]),
    Op("MUL", "A2", "W", "A2"),
    Op("ADD", "P", "A2", "S"), Op("MUL", "T", "S", "S"),
    *[o for q in "AD" for o in (
        Op("SUB", "S", f"LO{q}0", "S", pred=f"Q{q}", b_id=True),
        Op("SUB", "S", "T", "S", pred=f"Q{q}"),
        Op("SUB", f"HI{q}0", "S", "R", pred=f"Q{q}", a_id=True))],
    *[o for q in "BC" for o in (
        Op("SUB", "T", "S", "S", pred=f"Q{q}"),
        Op("SUB", "S", f"LO{q}0", "S", pred=f"Q{q}", b_id=True),
        Op("SUB", f"HI{q}0", "S", "R", pred=f"Q{q}", a_id=True))],
    Op("MUL", "R", "ONE", pred="YNEG", final=True, a_neg=True),
    Op("MUL", "R", "ONE", final=True),
]

# F2XM1: IN_A = x in (-1, 1) -> t = x*ln(2), exp(t) - 1 = t_hi + (t_lo + t^2 * P(t))
EXP2M1 = [
    Op("MUL", "IN_A", "LN2_HI", "U"),
    Op("MUL", "IN_A", "LN2_LO", "V"),
    Op("ADD", "U", "V", "T"),
    Op("MUL", "T", "T", "Z"),
    *horner("P", "T", [f"E{i}" for i in range(2, 17)]),
    Op("MUL", "Z", "P", "S"),
    Op("ADD", "V", "S", "R"),
    Op("ADD", "U", "R", final=True),
]

# FYL2X: IN_A = mantissa m in [1, 2), IN_B = y, N (slot 2) = float(exponent e)
#   If m >= sqrt(2): m *= 0.5, N += 1.0 -> m in [sqrt(0.5), sqrt(2))
#   f = (m - 1) / (m + 1), |f| <= 0.1716
#   log2(m) = f * P(f^2), result = y * (N + log2(m))
LOG2 = [
    Op("CMP", "IN_A", "SQRT2", None, setp="SWAP"),  # swap=1 iff m < sqrt(2)
    Op("MUL", "IN_A", "HALF", "IN_A", pred="NOSWAP"),
    Op("ADD", "N", "ONE", "N", pred="NOSWAP"),
    Op("SUB", "IN_A", "ONE", "U"),
    Op("ADD", "IN_A", "ONE", "V"),
    Op("DIV", "U", "V", "T"),
    Op("MUL", "T", "T", "Z"),
    *horner("P", "Z", [f"L{i}" for i in range(10)]),
    Op("MUL", "T", "P", "S"),
    Op("ADD", "N", "S", "R"),
    Op("MUL", "IN_B", "R", final=True),
]

# FYL2XP1 (for |x| < 0.25): IN_A = x, IN_B = y
#   f = x / (2 + x), |f| < 0.143 -> preserves full precision for tiny x!
LOG2P1 = [
    Op("ADD", "IN_A", "TWO", "V"),
    Op("DIV", "IN_A", "V", "T"),
    Op("MUL", "T", "T", "Z"),
    *horner("P", "Z", [f"L{i}" for i in range(10)]),
    Op("MUL", "T", "P", "R"),
    Op("MUL", "IN_B", "R", final=True),
]

PROGRAM = SINCOS + ATAN + EXP2M1 + LOG2 + LOG2P1
ATAN_ENTRY = len(SINCOS)
EXP2M1_ENTRY = ATAN_ENTRY + len(ATAN)
LOG2_ENTRY = EXP2M1_ENTRY + len(EXP2M1)
LOG2P1_ENTRY = LOG2_ENTRY + len(LOG2)
assert len(PROGRAM) <= 256


def operand(name: str | None) -> tuple[int, int]:
    if name is None:
        return 0, 0
    if name in SLOT:
        return 0, SLOT[name]
    return 1, CONST_INDEX[name]


def encode(o: Op) -> int:
    a_c, a_i = operand(o.a)
    b_c, b_i = operand(o.b)
    dest = SLOT[o.dest] if o.dest else 0
    word = 0
    for value, width in ((OPS[o.op], 3), (int(o.final), 1), (a_c, 1), (a_i, 7), (int(o.a_id), 1),
                         (int(o.a_neg), 1), (int(o.a_abs), 1), (b_c, 1), (b_i, 7), (int(o.b_id), 1),
                         (int(o.b_abs), 1), (dest, 4), (PRED[o.pred], 5), (SETP[o.setp], 2)):
        assert 0 <= value < (1 << width)
        word = (word << width) | value
    return word


WORD_BITS = 3 + 1 + 1 + 7 + 1 + 1 + 1 + 1 + 7 + 1 + 1 + 4 + 5 + 2


def run(prog: list[Op], entry: int, a: float, b: float, cosine: bool, n_init: float = 0.0):
    slots = {"IN_A": a, "IN_B": b, "N": n_init}
    const = dict(CONSTS)
    swap = idn = 0
    quad = 0
    xneg, yneg = b < 0 or (b == 0 and math.copysign(1, b) < 0), a < 0
    aux = None
    pc = entry

    def fetch(name, neg=False, absv=False, use_id=False):
        if name in SLOT:
            v = slots[name]
        else:
            if use_id:
                base = name[:-1]
                name = f"{base}{int(name[-1]) + idn}"
            v = const[name]
        if absv:
            v = abs(v)
        if neg:
            v = -v
        return v

    while True:
        o = prog[pc]
        pc += 1
        p = o.pred
        q = quad
        ok = {"ALWAYS": True, "SWAP": swap == 1, "NOSWAP": swap == 0, "YNEG": yneg,
              "QA": not swap and not xneg, "QB": swap and not xneg,
              "QC": not swap and xneg, "QD": swap and xneg}
        for k in range(4):
            ok[f"Q{k}"] = q == k
            ok[f"Q{k}S"] = q == k and not cosine
            ok[f"Q{k}C"] = q == k and cosine
        if not ok[p]:
            continue
        x = fetch(o.a, o.a_neg, o.a_abs, o.a_id)
        y = fetch(o.b, False, o.b_abs, o.b_id) if o.b else None
        if o.op == "AUX":
            aux = x
            continue
        if o.op == "CMP":
            less = x < y
            if o.setp == "SWAP":
                swap = int(less)
            else:
                idn += int(not less)
            continue
        if o.op == "MUL":
            r = x * y
        elif o.op == "ADD":
            r = x + y
        elif o.op == "SUB":
            r = x - y
        elif o.op == "DIV":
            r = x / y
        elif o.op == "RND":
            r = float(round(x))
            n = int(r)
            quad = n & 3
        if o.final:
            return r, aux
        slots[o.dest] = r


def ulp_error(got: float, exact) -> float:
    exact = mpmath.mpf(exact)
    if exact == 0:
        return 0.0 if got == 0 else float("inf")
    e = mpmath.floor(mpmath.log(abs(exact), 2))
    return float(abs(mpmath.mpf(got) - exact) / mpmath.ldexp(1, int(e) - 52))


def check(samples: int, limit: float) -> None:
    rng = random.Random(486)
    worst = {"sin": 0.0, "cos": 0.0, "atan2": 0.0, "f2xm1": 0.0, "fyl2x": 0.0, "fyl2xp1": 0.0}
    where = {}
    for _ in range(samples):
        e = rng.uniform(-26, 19)
        x = math.copysign(2.0 ** e * rng.uniform(1, 2), rng.choice((-1, 1)))
        for name, cosine, fn in (("sin", False, mpmath.sin), ("cos", True, mpmath.cos)):
            got, aux = run(PROGRAM, 0, x, 0.0, cosine)
            err = ulp_error(got, fn(mpmath.mpf(x)))
            if err > worst[name]:
                worst[name], where[name] = err, x
            if name == "sin":
                aerr = ulp_error(aux, mpmath.cos(mpmath.mpf(x)))
                if aerr > worst["cos"]:
                    worst["cos"], where["cos"] = aerr, x
        y = math.copysign(2.0 ** rng.uniform(-30, 30) * rng.uniform(1, 2), rng.choice((-1, 1)))
        xx = math.copysign(2.0 ** rng.uniform(-30, 30) * rng.uniform(1, 2), rng.choice((-1, 1)))
        got, _ = run(PROGRAM, ATAN_ENTRY, y, xx, False)
        err = ulp_error(got, mpmath.atan2(mpmath.mpf(y), mpmath.mpf(xx)))
        if err > worst["atan2"]:
            worst["atan2"], where["atan2"] = err, (y, xx)

        # F2XM1 on (-1, 1)
        x2 = rng.uniform(-0.999999, 0.999999)
        if x2 == 0.0:
            x2 = 1e-12
        got, _ = run(PROGRAM, EXP2M1_ENTRY, x2, 0.0, False)
        err = ulp_error(got, mpmath.power(2, mpmath.mpf(x2)) - 1)
        if err > worst["f2xm1"]:
            worst["f2xm1"], where["f2xm1"] = err, x2

        # FYL2X on positive x in [2^-100, 2^100]
        lx = 2.0 ** rng.uniform(-100, 100) * rng.uniform(1, 2)
        m, exp_i = math.frexp(lx)
        m *= 2.0
        exp_i -= 1
        got, _ = run(PROGRAM, LOG2_ENTRY, m, y, False, float(exp_i))
        err = ulp_error(got, mpmath.mpf(y) * mpmath.log(mpmath.mpf(lx), 2))
        if err > worst["fyl2x"]:
            worst["fyl2x"], where["fyl2x"] = err, (y, lx)

        # FYL2XP1 on |x| < 0.25 (including tiny x down to 2^-40)
        xp1 = math.copysign(2.0 ** rng.uniform(-40, -2.01), rng.choice((-1, 1)))
        got, _ = run(PROGRAM, LOG2P1_ENTRY, xp1, y, False)
        err = ulp_error(got, mpmath.mpf(y) * mpmath.log(1 + mpmath.mpf(xp1), 2))
        if err > worst["fyl2xp1"]:
            worst["fyl2xp1"], where["fyl2xp1"] = err, (y, xp1)

    for name, err in worst.items():
        print(f"  {name:7s} max error {err:.3f} ulp at {where.get(name)}")
        if err > limit:
            raise SystemExit(f"{name}: {err:.3f} ulp exceeds {limit}")


X87_ZERO, X87_NORMAL = 1, 2


def to_reg(v: float) -> int:
    bits = struct.unpack(">Q", struct.pack(">d", v))[0]
    sign = bits >> 63
    if v == 0.0:
        return (sign << 74) | X87_ZERO
    exp = (bits >> 52) & 0x7FF
    frac = bits & ((1 << 52) - 1)
    assert 0 < exp < 0x7FF
    sig = (1 << 52) | frac
    return (sign << 74) | ((exp - 1023 + 16383) << 59) | (sig << 6) | X87_NORMAL


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--samples", type=int, default=4000)
    ap.add_argument("--limit", type=float, default=1.5)
    args = ap.parse_args()

    print(f"program: SINCOS={len(SINCOS)} ATAN={len(ATAN)} EXP2M1={len(EXP2M1)} "
          f"LOG2={len(LOG2)} LOG2P1={len(LOG2P1)} total={len(PROGRAM)} words; {len(CONSTS)} constants")
    check(args.samples, args.limit)

    root = Path(__file__).resolve().parent
    pred_terms = {
        "ALWAYS": "1'b1", "SWAP": "swap", "NOSWAP": "!swap", "YNEG": "yneg",
        "QA": "!swap && !xneg", "QB": "swap && !xneg", "QC": "!swap && xneg", "QD": "swap && xneg",
    }
    for k in range(4):
        pred_terms[f"Q{k}"] = f"quadrant == 2'd{k}"
        pred_terms[f"Q{k}S"] = f"quadrant == 2'd{k} && !cosine"
        pred_terms[f"Q{k}C"] = f"quadrant == 2'd{k} && cosine"
    lines = [
        "// Generated by x87/build_x87_poly.py: x87 transcendental programs. Do not edit.",
        "typedef struct packed {",
        "    logic [2:0] op;        // X87_POLY_OP_*",
        "    logic       final_op;  // last operation: rounds per the control word",
        "    logic       a_const;   // A from the constant table (else scratch)",
        "    logic [6:0] a_index;",
        "    logic       a_id;      // add the atan reduction id to A's constant index",
        "    logic       a_neg;",
        "    logic       a_abs;",
        "    logic       b_const;",
        "    logic [6:0] b_index;",
        "    logic       b_id;",
        "    logic       b_abs;",
        "    logic [3:0] dest;      // scratch slot written with the result",
        "    logic [4:0] pred;      // run only when the predicate holds",
        "    logic [1:0] setp;      // CMP: 1 swap = A < B, 2/3 id += A >= B",
        "} x87_poly_word_t;",
        *[f"localparam logic [2:0] X87_POLY_OP_{name} = 3'd{v};" for name, v in OPS.items()],
        *[f"localparam logic [1:0] X87_POLY_SETP_{name} = 2'd{v};" for name, v in SETP.items()],
        f"localparam int X87_POLY_WORD_BITS = {WORD_BITS};",
        f"localparam logic [7:0] X87_POLY_ENTRY_SINCOS = 8'd0;",
        f"localparam logic [7:0] X87_POLY_ENTRY_ATAN   = 8'd{ATAN_ENTRY};",
        f"localparam logic [7:0] X87_POLY_ENTRY_EXP2M1 = 8'd{EXP2M1_ENTRY};",
        f"localparam logic [7:0] X87_POLY_ENTRY_LOG2   = 8'd{LOG2_ENTRY};",
        f"localparam logic [7:0] X87_POLY_ENTRY_LOG2P1 = 8'd{LOG2P1_ENTRY};",
        "",
        f"function automatic logic [{WORD_BITS - 1}:0] x87_poly_word(input logic [7:0] address);",
        "    case (address)",
    ]
    for i, o in enumerate(PROGRAM):
        desc = f"{o.op} {o.a or ''}{',' + o.b if o.b else ''} -> {o.dest or '-'} [{o.pred}]" + (" final" if o.final else "")
        lines.append(f"        8'd{i}: return {WORD_BITS}'h{encode(o):0{(WORD_BITS + 3) // 4}x}; // {desc}")
    lines += ["        default: return '0;", "    endcase", "endfunction", "",
              "// 80-bit unified constant ROM (2 M10Ks): 0..87 = 75-bit poly x87_reg_t,",
              "// 112..125 = 80-bit architectural FLD1..FLDZ constants ({3'b111, arg[2:0], round_up}).",
              "function automatic logic [79:0] x87_poly_const(input logic [6:0] address);",
              "    case (address)"]
    for i, (name, v) in enumerate(CONSTS):
        lines.append(f"        7'd{i}: return 80'h{to_reg(v):020x}; // {name} = {v!r}")
    fld_consts = [
        (112, 0x3fff_8000_0000_0000_0000, "FLD1"),
        (113, 0x3fff_8000_0000_0000_0000, "FLD1"),
        (114, 0x4000_d49a784bcd1b8afe, "FLDL2T down"),
        (115, 0x4000_d49a784bcd1b8aff, "FLDL2T up"),
        (116, 0x3fff_b8aa3b295c17f0bb, "FLDL2E down"),
        (117, 0x3fff_b8aa3b295c17f0bc, "FLDL2E up"),
        (118, 0x4000_c90fdaa22168c234, "FLDPI down"),
        (119, 0x4000_c90fdaa22168c235, "FLDPI up"),
        (120, 0x3ffd_9a209a84fbcff798, "FLDLG2 down"),
        (121, 0x3ffd_9a209a84fbcff799, "FLDLG2 up"),
        (122, 0x3ffe_b17217f7d1cf79ab, "FLDLN2 down"),
        (123, 0x3ffe_b17217f7d1cf79ac, "FLDLN2 up"),
        (124, 0x0000_0000_0000_0000_0000, "FLDZ"),
        (125, 0x0000_0000_0000_0000_0000, "FLDZ"),
    ]
    for idx, val, label in fld_consts:
        lines.append(f"        7'd{idx}: return 80'h{val:020x}; // {label}")
    lines += ["        default: return '0;", "    endcase", "endfunction", "",
              "function automatic logic x87_poly_pred(input logic [4:0] pred, input logic [1:0] quadrant,",
              "                                       input logic cosine, input logic swap,",
              "                                       input logic xneg, input logic yneg);",
              "    case (pred)"]
    for name in PREDS:
        lines.append(f"        5'd{PRED[name]}: return {pred_terms[name]}; // {name}")
    lines += ["        default: return 1'b0;", "    endcase", "endfunction", ""]
    (root / "x87_poly_rom.svh").write_text("\n".join(lines))
    print("wrote x87/x87_poly_rom.svh")


if __name__ == "__main__":
    main()
