; smc_icache_fill_snoop_race.asm - L1 I-cache SMC snoop vs concurrent fill-way collision
;
; Reproduces the Win95 VMM VxDCall SMC bug where a CPU store patches a warm
; L1I line (crossing a 16-byte cache-line boundary) on the exact cycle a cold
; I-cache fill finishes into the SAME way of a DIFFERENT set. Previously
; l1_icache.sv dropped tag_snoop_match* whenever tag_fill_write won that way's
; write port, leaving the old byte stale in L1I.
;
; For each delay offset, we:
;   1. Warm target_call (which straddles a 16B boundary: 0x...F / 0x...0) into way 0.
;   2. Jump into a cold code block (never fetched before -> triggers L1I fills into way 0!)
;      that immediately patches target_call's opcode/immediate across the 16B boundary
;      while the prefetcher is filling the next cold cache lines into way 0.
;   3. Jump back to target_call and verify the newly patched instruction executes.

BITS 32
ORG 0

STATUS_PORT equ 0xE0
DATA_PORT   equ 0xE4
CODE_BASE   equ 0x10000

start:
    mov esp, 0x3F000
    xor ebp, ebp                        ; iteration counter

    ; First warm target_line into L1I way 0
    mov ecx, 0x12340000
    call target_entry

    ; Run 16 cold patch sites at different 16B-aligned blocks + varying NOP offsets
%assign k 0
%rep 16
    ; Reset target bytes at target_insn (0x...F = 0xB9 MOV ECX, imm32, imm = 0xDEAD0000)
    mov byte  [CODE_BASE + target_insn], 0xB9
    mov dword [CODE_BASE + target_insn + 1], 0xDEAD0000
    ; Execute target_entry once so BOTH lines covering target_insn are warm in L1I way 0
    xor ecx, ecx
    call target_entry
    cmp ecx, 0xDEAD0000
    jne fail

    ; Now jump to cold patch block k (first-time fetch -> L1I misses & fills into way 0!)
    jmp cold_block_%+k
ret_from_%+k:
    ; Execute patched target_entry: MUST execute 0xB8 (MOV EAX, 0xCAFE0000+k),
    ; NOT stale 0xB9 (MOV ECX, ...)!
    xor eax, eax
    call target_entry
    cmp eax, 0xCAFE0000 + k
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

; Place target_insn at offset 0x...F (last byte of a 16-byte cache line!)
; so patching a 2-byte word at [target_insn] crosses from set S to set S+1.
align 16
    times 15 nop
target_entry:
target_insn:
    db 0xB9                             ; MOV ECX, imm32 (opcode at ...F) -> patched to 0xB8!
    dd 0xDEAD0000                       ; imm32 at ...0..3 (next cache line!)
    ret

; Cold blocks spaced far apart so every block hits fresh L1I sets (filling way 0)
; while issuing the 16B-boundary-crossing store to target_insn!
%assign k 0
%rep 16
align 64
cold_block_%+k:
    times (k % 8) nop
    ; Patch across 16B boundary: word write changes ...F from 0xB9 -> 0xB8 and ...0 -> k
    mov ecx, 0xCAFE0000 + k
    mov word  [CODE_BASE + target_insn], (0x00B8 | ((k & 0xFF) << 8))
    mov dword [CODE_BASE + target_insn + 1], ecx
    jmp ret_from_%+k
    times 16 nop
%assign k k+1
%endrep
