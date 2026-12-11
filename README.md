# z486: A 486-Class Pipelined FPGA CPU with Integrated Floating-Point

z486 is an 80486-class pipelined CPU core written in SystemVerilog, targeting
high 486-class performance on mid-sized FPGAs while supporting full protected
mode, paging, virtual-8086 mode, segmentation, and integrated x87
floating-point execution sufficient to run DOS, Windows 3.11, Windows 95,
Windows NT 4.0, DOOM, and Quake.

This repository contains the CPU RTL, its clean-room microcode sources and ROM
generator, and its verification and timing suite. To run z486 as a complete PC
on MiSTer, use [z486_MiSTer](https://github.com/nand2mario/z486_MiSTer).

## Branches

This repository maintains two branches:

* **`main` (unified micro-op architecture, current):** Replaces the original
  80386 microcode ROM and dual-path hardwired/microcode split with a single
  open-source 80-bit horizontal micro-op ISA (`microcode/`) running on a
  6-stage `F → D1 → AG → M → E → W` pipeline.
* **`1.x` (legacy 386-ROM architecture, frozen):** Preserves the earlier
  z486 design (through release `20261025`) built around the extracted Intel
  80386 microcode ROM (`ucode_base.hex`) paired with hardwired common-instruction
  fast paths.

## Design

Every x86 instruction flows through a single 6-stage unified pipeline
(`F → D1 → AG → M → E → W`):

![z486 6-stage unified pipeline](docs/pipeline.svg)

* **Fetch & branch prediction (`F`, `z486_btb_pf.sv`):** 32-byte prefetch
  buffer fed by the 8 KB L1 instruction cache, backed by a 512-entry
  direct-mapped BTB, 4-entry RSB, and 2-line loop cache.
* **Decode (`D1`, `z486_decoder.sv`, `z486_roms.sv`):** Decodes opcodes, one
  free prefix or `0F` escape, ModR/M, SIB, displacement, and immediates,
  dispatching into the unified 80-bit micro-op ROMs (`dispatch_op`,
  `dispatch_grp`, generated from `microcode/src/*.asm`).
* **Address generation (`AG`, `z486.sv`):** 3-input effective-address +
  segment-base adder with AGI/stack forwarding, multi-uop MSROM sequencer
  (`ucode.hex`), and Stage-1 VIPT L1D preread launch.
* **Memory & register read (`M`, `z486.sv`, `l1_cache.sv`, `paging_tlb.sv`):**
  Stage-2 VIPT L1D tag/data resolution, 128-entry DTLB and segment checks, GPR
  read with exact store-to-load forwarding, and a stall buffer (`m_lat_*`)
  decoupling `AG` from `E`.
* **Execution (`E`, `z486.sv`, `z486_eu2_sidecar.sv`, `z486_eu3_x87.sv`):**
  Single-cycle 32-bit ALU and barrel shifter, lazy flags, fused load-op/RMW and
  pipelined `REP MOVS`/`REP STOS`, DSP-backed multiply/divide sidecar (`EU2`),
  and direct x87 FPU dispatch (`EU3`) with an 8-entry command queue, 0-cycle
  `FXCH` tag renaming, DSP barrel shifters, and integer/FDIV overlap.
* **Writeback, memory & protection (`W`, `z486_mmu_arb.sv`, `z486_prot_pm.sv`,
  `cache_unit.sv`, `paging_walker.sv`):** 1-cycle delayed GPR commit (`lw0`/`lw1`,
  fully bypassed back to `AG`/`M`/`E`), posted write-through store buffer,
  8 KB L1I + 8 KB VIPT L1D + 32 KB 2-way M10K L2 cache, hardware page walker,
  and full IA-32 segmentation/protection with precise fault/IRQ boundaries and
  self-modifying code (SMC) snooping.
* **Hardware debug tap:** Optional read-only state/event tap (`ENABLE_HW_DEBUG`)
  for live on-board inspection, trace capture, and single-stepping.

## Performance

### DE10-Nano at 85 MHz (`z486_MiSTer`)

Board-measured DOS benchmarks on DE10-Nano compared against `1.x`, `ao486`,
and real 1990s VLB/PCI PCs (medians from [Phil's Ultimate VGA Benchmark Database](https://www.philscomputerlab.com/phils-ultimate-vga-benchmark-database-project.html)):

| System | 3DBench (FPS) | PC Player (FPS) | DOOM (FPS) | Quake 1.06 (FPS) | SysInfo |
| --- | ---: | ---: | ---: | ---: | ---: |
| Intel 486DX-33 | 26.6 | 6.6 | 15.7 | 3.8 | — |
| ao486 (90 MHz) | 43.8 | — | 21.0 | — | — |
| Intel 486DX2-66 | 46.1 | 10.2 | 24.2 | 6.7 | — |
| z486 1.x (85 MHz) | 60.8 | 16.5 | 35.0 | 8.4 | 161.6 |
| Intel Pentium 60 | 63.0 | 17.1 | 36.1 | 13.4 | — |
| Intel 486DX4-100 | 65.1 | 17.9 | 36.4 | 9.9 | — |
| AMD Am5x86-133 | 79.9 | 20.4 | 45.8 | 12.6 | — |
| **z486 (85 MHz)** | **86.2** | **20.7** | **42.4** | **11.7** | **236.7** |
| Intel Pentium 100 | 91.3 | 27.5 | 54.2 | 23.0 | — |

At 85 MHz, the 6-stage `z486` (`main`) gains **+21% to +46%** over `1.x`
(`20261025`). It outperforms a 100 MHz Intel 486DX4-100 across every benchmark
(including Quake) and beats a 133 MHz AMD Am5x86-133 in 3DBench and PC Player
Benchmark (while approaching it in DOOM and Quake).

*Notes: Real-PC rows are medians of VLB/PCI entries in Phil's database
(`3DBENCH2`, `PCPBENCH /VGAMODE`, `DOOM -timedemo demo3` high detail via
`74690 / realticks`, `Quake 1.06 timedemo demo1` 320×200). `z486` and `ao486`
were measured on DE10-Nano (`z486` uses `3DBench 1.0c`; `ao486` has no x87 FPU).*

### Simulation (Dhrystone 2.1 & microbenchmarks)

* **Dhrystone 2.1 (`gcc -O2`, 200 iterations):** `1.809 CPI` (down from
  `2.800 CPI` in the initial August 2026 release and `2.0 CPI` in October 2026).
* **65-kernel microbenchmark suite (`make -C tests timing`):** `0.74x` cycles
  vs. Intel486 DX geometric mean across integer, memory, branch, hazard, x87,
  DOOM, and Quake kernels (`0.70x` on x87 kernels, `0.61x` vs. `1.x`).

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
