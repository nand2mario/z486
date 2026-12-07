# z486 Microcode Language Reference

`microcode/` defines the clean-room symbolic microcode language and
80-bit horizontal CISC-uop encoding shared identically by `z486` and
`z486` RTL. Its syntax borrows the functional assignment style of `z86`,
adapted to `z486`'s fused load-op / RMW / secondary-store CISC-uop pipeline.

## Statement Form

```asm
[TAGS] [DST :=] MNEMONIC[.SZ](arg1, arg2, modifiers...) [-> JCC.CC(label) | -> GOTO(label)]
```

* **Tags (`[...]`):**
  * `[EOM]` — marks the final uop of an MSROM flow (1-uop inline `@inst` bodies set `uop_end=1` automatically).
  * `[D2]`, `[SIDE]`, `[X87]` — selects `EU0` (`D2`), `EU2` (`SIDE`), or `EU3` (`X87`); defaults to `EX` (`EU1`).
* **Macro-Instruction Register Aliases:**
  * `@RM` (`ModR/M r/m`), `@REG` (`ModR/M reg`), `@OPREG` (`opcode[2:0]`), `@ACC` (`AL/AX/EAX`), `@SREG` (`segment register`).
  * `M_IMM`, `M_IMM2`, `M_NEXT_IP`, `M_MACRO_IP`, `M_OPSZ`, `M_STRIDE`, `#imm` (15-bit signed uop literal).
* **Inline Memory & Stack Forms:**
  * RHS `[EA]` / `[ESI]` / `[ES:EDI]` / `[SS:TMPA]` -> `MEM_LOAD` (passes loaded data as `MEM_VAL` in that operand slot).
  * LHS `[EA] := ...` -> `MEM_STORE`.
  * Both LHS and RHS `[EA] := MAR_ALU.OPSZ([EA], @REG, F_ARITH)` -> **1-uop fused `MEM_RMW`**.
  * `PUSH.OPSZ(x)` / `PUSH.OPSZ([EA])` (1-uop load + `SEC_PUSH`), `dst := POP.OPSZ()`, `PROBE_W.OPSZ([SS:TMPA])`.
* **MSROM Control Flow (0 delay slots):**
  * `U_JCC.CC(label)` (standalone conditional jump) or `... -> JCC.CC(label)` (fused execute + conditional jump).
  * `.goto label` (automatically folded into the preceding uop's `next_uaddr` with zero extra cycles when possible).
