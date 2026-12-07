# z486: A 486-Class Pipelined FPGA CPU with Integrated Floating-Point

z486 is an 80486-class pipelined CPU core written in SystemVerilog, targeting
high 486-class performance on mid-sized FPGAs while supporting full protected
mode, paging, virtual-8086 mode, segmentation, and integrated x87
floating-point execution sufficient to run DOS, Windows 3.11, Windows 95,
DOOM, and Quake.

This repository contains the CPU RTL, its clean-room microcode sources and ROM
generator, and its verification and timing suite. To run z486 as a complete PC
on MiSTer, use [z486_MiSTer](https://github.com/nand2mario/z486_MiSTer).

## Branches

This repository maintains two branches:

* **`main` (unified micro-op architecture, current):** Replaces the original
  80386 microcode ROM and dual-path hardwired/microcode split with a single
  clean-room 80-bit horizontal micro-op ISA (`microcode/`), a 512-entry BTB,
  4-entry return-stack buffer, 2-line loop cache, 1-free-prefix / `0F`
  frontend, single-cycle 32-bit barrel shifts/rotates, fused memory/RMW/stack
  micro-ops, and direct x87 dispatch. All microcode sources and generated ROM
  tables on `main` are original clean-room code under the Apache License 2.0.
* **`1.x` (legacy 386-ROM architecture, frozen):** Preserves the earlier
  z486 design (through release `20261025`) built around the extracted Intel
  80386 microcode ROM (`ucode_base.hex`) paired with hardwired common-instruction
  fast paths.

## Design (`main`)

Every x86 instruction flows through a single unified pipeline:

* **Prefetch & branch prediction (`z486_btb_pf.sv`):** 32-byte prefetch buffer
  fed by the L1 instruction cache, backed by a 512-entry direct-mapped BTB,
  4-entry RSB, and 2-line loop cache.
* **Decode (`z486_decoder.sv`):** Decodes opcodes, one free prefix or `0F`
  escape, ModR/M, SIB, displacement, and immediates, dispatching into the
  unified 80-bit micro-op ROM (`z486_roms.sv`, generated from `microcode/src/*.asm`).
* **Unified execution (`z486.sv`, `z486_eu2_sidecar.sv`, `z486_eu3_x87.sv`):**
  Single-cycle ALU, single-cycle 32-bit shifts/rotates, fused memory loads,
  RMW, stack, and string micro-ops, DSP-backed multiply/divide sidecar, and
  direct x87 floating-point dispatch with integer/FPU overlap.
* **Memory & protection (`z486_mmu_arb.sv`, `z486_prot_pm.sv`, `memory.sv`,
  `l1_cache.sv`, `l1_icache.sv`, `paging_tlb.sv`, `paging_walker.sv`):**
  Separate VIPT L1 data cache and L1 instruction cache with write-through store
  buffer, TLB + hardware page walker, and full IA-32 segmentation/protection.
* **Hardware debug tap:** Optional read-only state/event tap (`ENABLE_HW_DEBUG`)
  for live on-board inspection, trace capture, and single-stepping.

## Performance

### DE10-Nano at 85 MHz (`z486_MiSTer`, release `20261207`)

Board-measured DOS benchmarks comparing the `20261025` (`1.x` 386-ROM core)
and `20261207` (`main` unified micro-op core) builds at 85 MHz on DE10-Nano:

| Benchmark | `1.x` (`20261025`, 85 MHz) | `main` (`20261207`, 85 MHz) | Gain |
| --- | ---: | ---: | ---: |
| 3DBench 1.0c (FPS) | 60.8 | **73.7** | +21.2% |
| PC Player Benchmark (FPS) | 16.5 | **18.7** | +13.3% |
| DOOM timedemo, high detail (FPS) | 35.0 | **38.5** | +10.0% |
| Quake 1.06 timedemo (FPS) | 8.4 | **9.5** | +13.1% |
| Norton SysInfo 7.0 CPU | 161.6 | **252.0** | +55.9% |

### Simulation (Dhrystone 2.1 & microbenchmarks)

* **Dhrystone 2.1 (`gcc -O2`, 200 iterations):** `1.804 CPI` (down from
  `2.800 CPI` in the initial August 2026 release and `2.0 CPI` in October 2026).
* **65-kernel microbenchmark suite (`make -C tests timing`):** `0.87x` cycles
  vs. Intel486 DX geometric mean across integer, memory, branch, hazard, x87,
  DOOM, and Quake kernels (`1.01x` on x87 kernels).

## Technical report

The [z486 technical report](https://nand2mario.github.io/posts/2026/z486/)
covers the original 1.x z486 pipeline design and early evaluation.

## Microcode & ROM generation

The symbolic microcode sources live in `microcode/src/` (documented in
`microcode/MANUAL.md`). After editing any microcode source or ISA definition,
regenerate the SystemVerilog headers and `.hex`/`.mif` ROM images with:

```bash
python3 scripts/sync_roms.py
```

## Build and test

The regression and timing suites use Verilator, NASM, and Python:

```bash
cd tests
make test-simple
make test-protected
make test-l1-cache
make test-l1-icache
make test-shared-mailbox
make test-memory-order
make test-x87-core
make test-x87-integration
make timing
make dhrystone
```

Additional targets cover Berkeley TestFloat, `test386.py`, and external real-
and protected-mode single-step reference datasets. Run `make help` in `tests`
for the full target list.

## Related projects

* [z486_MiSTer](https://github.com/nand2mario/z486_MiSTer) — complete MiSTer PC core built around z486.
* [z386](https://github.com/nand2mario/z386) — 80386-faithful predecessor.

## Credits

z486 was written by nand2mario and evolved from z386. Earlier `1.x` work built
on 80386 microcode disassembly and silicon reverse-engineering by
[reenigne](https://www.reenigne.org/blog/),
[gloriouscow](https://github.com/dbalsom),
[smartest blob](https://github.com/a-mcego), and
[Ken Shirriff](https://www.righto.com/).

## License

Copyright 2026 nand2mario. All original source files on `main` (SystemVerilog,
microcode sources and generated ROM tables, Python tools, and Markdown
documentation) are licensed under the [Apache License 2.0](LICENSE). See
[License Scope](LICENSE-SCOPE.md) for details.
