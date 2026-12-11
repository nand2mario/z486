; smc_icache_patchq_overflow.asm - FDOOM13H R_DrawSpan SMC storeq vs patchq overflow
;
; Reproduces the exact 85 MHz FastDoom (FDOOM13H) crash:
;   1. Warm target_code_%+k (Line 0 + Line 1) in L1I.
;   2. Patch Line 1 (+32B inside target_code) with 0xC3 (RET) -> Store #1 in
;      storeq[0] (and patchq[0]), invalidating Line 1 in L1I.
;   3. Immediately issue Stores #2 and #3 (to globals/stack) + CALL target_code
;      (Store #4 stack push) -> overflows the 2-entry patchq (evicting Store #1)
;      while wr_latency=10 holds Store #1 inside storeq[0]!
;   4. Line 0 of target_code hits L1I and immediately executes a cold D-cache
;      load miss -> l1_cache enters S_LOOKUP (!lookup_hit -> drain_block_state=1
;      -> dcache_mem_valid=0) on the exact cycle l1_icache misses on Line 1!
;      Without bus_unit gating ext_icache_req on dcache_stores_drained and
;      l1_icache fill-retry, the I-cache fill overtakes storeq[0] and fetches
;      the stale pre-SMC byte (0x90 instead of 0xC3)!

BITS 32
ORG 0

STATUS_PORT equ 0xE0
DATA_PORT   equ 0xE4
CODE_BASE   equ 0x10000
SCRATCH     equ 0x40000

start:
    mov esp, 0x3F000
    mov edi, SCRATCH

%assign k 0
%rep 24
    ; --- Phase A: warm Line 0 + Line 1 of target_code_%+k with 0x90 (NOP) ---
    mov byte [CODE_BASE + patch_site_%+k], 0x90
    mov esi, SCRATCH + 0x2000 + k*64
    xor eax, eax
    call target_code_%+k
    cmp eax, 0x11110000 + k
    jne fail

    ; --- Phase B: exact FDOOM13H R_DrawSpan sequence ---
    ; Sweep 0..23 NOPs so mov edx,[esi] enters S_LOOKUP (!lookup_hit ->
    ; drain_block_state=1) on the EXACT cycle Store #0 finishes!
    mov esi, SCRATCH + 0x8000 + k*64    ; cold D-cache line (never read before!)
    mov eax, 0x22220000 + k
    mov dword [edi + 0x000 + k*64], 0x99999999 ; Store #0 occupies bus_unit for wr_latency cycles!
    mov byte  [CODE_BASE + patch_site_%+k], 0xC3 ; Store #1 trapped in storeq!
    mov dword [edi + 0x010 + k*64], 0xAAAAAAAA ; Store #2 -> patchq
    mov dword [edi + 0x020 + k*64], 0xBBBBBBBB ; Store #3 -> evicts Store #1 from 2-entry patchq!
    times k nop
    call target_code_%+k
    cmp eax, 0x22220000 + k
    jne fail

    ; --- Phase C: restore 0x90 (NOP) + same storeq/patchq overflow + cold miss ---
    mov esi, SCRATCH + 0xC000 + k*64    ; another cold D-cache line!
    mov dword [edi + 0x1000 + k*64], 0x99999999
    mov byte  [CODE_BASE + patch_site_%+k], 0x90
    mov dword [edi + 0x1010 + k*64], 0x11111111
    mov dword [edi + 0x1020 + k*64], 0x22222222
    times k nop
    xor eax, eax
    call target_code_%+k
    cmp eax, 0x11110000 + k
    jne fail
%assign k k+1
%endrep

    mov al, 0x01
    out STATUS_PORT, al
    hlt

fail:
    out DATA_PORT, eax
    mov al, 0xFF
    out STATUS_PORT, al
    hlt

; Target blocks spaced well beyond the 64B prefetch SMC window from the patcher.
; Each target spans two 16B cache lines: Line 0 does the cold D-cache load,
; Line 1 (+32B) holds patch_site (0x90 NOP <-> 0xC3 RET)!
align 256
%assign k 0
%rep 24
align 64
target_code_%+k:
    mov edx, [esi]                      ; cold D-cache miss -> drain_block_state=1!
    nop
    nop
    nop
align 16
patch_site_%+k:
    nop                                 ; patched between 0x90 (NOP) and 0xC3 (RET)
    mov eax, 0x11110000 + k
    ret
%assign k k+1
%endrep
