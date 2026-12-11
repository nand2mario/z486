; unaligned_rmw_hazard.asm - back-to-back unaligned/aligned store-to-load/RMW hazards
;
; Reproduces the Win3.11 KRNL386 NE relocation bug where an unaligned word RMW
; crossing a dword boundary (ADD [ESI], AX at offset 3) was followed back-to-back
; by an aligned word RMW on the upper dword (ADD [ESI+1], DX at offset 4).
; Stage M must stall when either Stage E's store or Stage M's load/RMW crosses
; a dword boundary onto the adjacent dword.

BITS 32
ORG 0

STATUS_PORT equ 0xE0
DATA_PORT   equ 0xE4
BUF_BASE    equ 0x20000

start:
    mov esp, 0x3F000
    mov edi, BUF_BASE

    ; Warm L1D cache lines covering BUF_BASE..BUF_BASE+0x3F
    mov dword [edi + 0x00], 0x456789AB
    mov dword [edi + 0x04], 0x1122E89B
    mov dword [edi + 0x08], 0xAABBCCDD
    mov dword [edi + 0x0C], 0x55667788
    mov dword [edi + 0x10], 0x12345678
    mov dword [edi + 0x14], 0x9ABCDEF0
    mov eax, [edi + 0x00]
    add eax, [edi + 0x04]
    add eax, [edi + 0x10]
    add eax, [edi + 0x14]

    ; Case 1: Exact KRNL386 pattern (unaligned 2B RMW at +3 -> aligned 2B RMW at +4)
    ; Initial bytes at +3..+5: 45 9B E8 (word at +3 = 0x9B45, word at +4 = 0xE89B)
    ; ADD WORD [esi], 0xA288 -> 0x9B45 + 0xA288 = 0x3DCD (writes CD to +3, 3D to +4)
    ; ADD WORD [esi+1], 0x0000 -> MUST read 0xE83D (not stale 0xE89B!)
    lea esi, [edi + 3]
    mov eax, 0x0000A288
    xor edx, edx
    add word [esi], ax
    add word [esi + 1], dx
    movzx ebx, word [esi + 1]
    cmp ebx, 0xE83D
    jne fail_1
    cmp byte [esi], 0xCD
    jne fail_1

    ; Case 2: Unaligned 2B RMW at +3 -> back-to-back aligned 2B load at +4
    mov dword [edi + 0x00], 0x10000000
    mov dword [edi + 0x04], 0x00005520
    lea esi, [edi + 3]
    mov eax, 0x00000105
    add word [esi], ax
    movzx ebx, word [esi + 1]
    cmp ebx, 0x5521
    jne fail_2

    ; Case 3: Unaligned 4B store at +3 -> back-to-back aligned 4B load at +4
    mov dword [edi + 0x08], 0x00000000
    mov dword [edi + 0x0C], 0xDEADBEEF
    lea esi, [edi + 0x0B]
    mov eax, 0x77665544
    mov dword [esi], eax
    mov ebx, dword [esi + 1]
    cmp ebx, 0xDE776655
    jne fail_3

    ; Case 4: Aligned 4B store at +4 -> back-to-back unaligned 4B load at +3
    mov dword [edi + 0x10], 0x11000000
    mov dword [edi + 0x14], 0x00000000
    lea esi, [edi + 0x13]
    mov eax, 0xAABBCCDD
    mov dword [esi + 1], eax
    mov ebx, dword [esi]
    cmp ebx, 0xBBCCDD11
    jne fail_4

    ; Case 5: Aligned 2B RMW at +4 -> back-to-back unaligned 2B RMW at +3
    mov dword [edi + 0x10], 0x22000000
    mov dword [edi + 0x14], 0x00003344
    lea esi, [edi + 0x13]
    mov eax, 0x00000101
    mov edx, 0x00000203
    add word [esi + 1], ax              ; +4..+5 becomes 0x3445
    add word [esi], dx                  ; +3..+4 was 0x4522 -> becomes 0x4725
    movzx ebx, word [esi]
    cmp ebx, 0x4725
    jne fail_5
    cmp byte [esi + 2], 0x34
    jne fail_5

    mov al, 0x01
    out STATUS_PORT, al
    hlt

fail_1:
    mov eax, 1
    jmp fail
fail_2:
    mov eax, 2
    jmp fail
fail_3:
    mov eax, 3
    jmp fail
fail_4:
    mov eax, 4
    jmp fail
fail_5:
    mov eax, 5
fail:
    out DATA_PORT, eax
    mov al, 0xFF
    out STATUS_PORT, al
    hlt

times 0x400 - ($ - $$) db 0
