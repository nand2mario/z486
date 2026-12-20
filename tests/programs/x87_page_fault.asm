; x87_page_fault.asm (P2i Lab): x87 stores, and environment saves and loads, on a page that is clean,
; read-only or absent, or that cross into one.
;
; An x87 instruction that takes a page fault must leave the FPU and the memory as they were: the handler
; repairs the page, the instruction runs again and gives what it gives on an ordinary page. For 19 forms x
; 10 pages x 2 control words this program runs the form on an ordinary page, then on the page under test:
;   pages: 0 clean (Dirty clear), read before; 1 clean, not read; 2 read-only with CR0.WP, read before;
;          3 the same, not read; 4 absent; 5 read-only without CR0.WP; the operand crosses two pages:
;          6 the second is read-only; 7 the second is absent; 8 the first is absent; 9 the first is read-only.
; It compares the memory (32 dwords around), the FNSAVE image (but the data pointer), the number of faults,
; the error code, CR2's page, the page entries at the end, and, at the fault, the memory unchanged.
; Port E4: the number of checks; after a failure: the case, the item, the value found, the expected.
; Case = control word * 1024 + form * 16 + page. Status port E0: 01 pass, FF fail.

BITS 32
ORG 0
STATUS_PORT equ 0xE0
DATA_PORT   equ 0xE4
PD          equ 0x00000000              ; CR3 = 0
PT2         equ 0x00003000              ; the table of linear 00800000-00BFFFFF
L2          equ 0x00800000
FR          equ 0x00030000              ; the two frames under test
GOLDB       equ 0x00034000              ; two ordinary pages
GSAVE       equ 0x00036000
TSAVE       equ 0x00036100
P_A         equ 0x20
P_D         equ 0x40
CODEB       equ 0x00010000              ; this program's base
NFORMS      equ 19
NLOADS      equ 17                      ; the forms from this one on are loads
NPAGES      equ 10

start:
    mov esp, 0x0004F000
    cld
    lgdt [CODEB + gdtr]
    lidt [CODEB + idtr]
    mov dword [CODEB + checks], 0
    mov edi, PT2
    xor eax, eax
    mov ecx, 1024
    rep stosd
    mov dword [PD + 8], PT2 + 7
    xor ebx, ebx
next:
    mov eax, ebx                        ; the form's routine, the page case, the operand's place
    shr eax, 4
    and eax, 31
    mov ecx, [CODEB + forms + eax * 4]
    mov [CODEB + form], ecx
    movzx edx, word [CODEB + xoff + eax * 2]
    mov ecx, ebx
    and ecx, 15
    shl ecx, 5
    lea ebp, [CODEB + ctab + ecx]
    cmp eax, NLOADS
    jb .st
    lea ebp, [CODEB + ctabl + ecx]
.st:
    cmp dword [ebp + 28], 0
    je .cross
    mov edx, [ebp + 28]
.cross:
    mov [CODEB + off], edx

    mov eax, cr0                        ; the ordinary page
    and eax, 0xFFFEFFFF
    mov cr0, eax
    lea edi, [GOLDB + edx]
    call fill
    lea edi, [GOLDB + edx]
    call setfpu
    call [CODEB + form]
    fnsave [GSAVE]

    mov edx, [CODEB + off]              ; the page under test
    lea edi, [FR + edx]
    call fill
    mov eax, [ebp]
    mov [PT2], eax
    mov eax, [ebp + 4]
    mov [PT2 + 4], eax
    mov eax, cr3
    mov cr3, eax
    mov ecx, [ebp + 8]                  ; bit 0: read the first page, bit 1: the second, bit 2: CR0.WP
    test cl, 4
    jz .nowp
    mov eax, cr0
    or eax, 0x00010000
    mov cr0, eax
.nowp:
    test cl, 1
    jz .nr0
    mov al, [L2 + 0x80]
.nr0:
    test cl, 2
    jz .nr1
    mov al, [L2 + 0x1080]
.nr1:
    mov dword [CODEB + pf_n], 0
    lea edi, [L2 + edx]
    call setfpu
    call [CODEB + form]
    fnsave [TSAVE]

    mov dword [CODEB + item], 1         ; 1-5: faults, error code, CR2's page, the two entries
    mov eax, [CODEB + pf_n]
    mov edx, [ebp + 12]
    call same
    test edx, edx
    jz .nopf
    mov eax, [CODEB + pf_code]
    mov edx, [ebp + 16]
    call same
    mov eax, [CODEB + pf_cr2]           ; the page (an m80 store's first write is not its first dword)
    and eax, 0xFFFFF000
    mov edx, ebx                        ; the second one in cases 6 and 7
    and edx, 14
    cmp edx, 6
    mov edx, L2
    jne .one
    add edx, 0x1000
.one:
    call same
    mov eax, [CODEB + pf_mem]           ; nothing written yet (6)
    mov edx, 0xEEEEEEEE
    mov dword [CODEB + item], 6
    cmp dword [CODEB + form], f_env     ; (not for the control forms: a 486 may have written their first
    je .nopf                            ; bytes, and writes the same ones again)
    cmp dword [CODEB + form], f_sav
    je .nopf
    cmp dword [CODEB + form], f_cw
    je .nopf
    cmp dword [CODEB + form], f_sw
    je .nopf
    call same
.nopf:
    mov dword [CODEB + item], 4
    mov eax, [PT2]
    mov edx, [ebp + 20]
    call same
    mov eax, [PT2 + 4]
    mov edx, [ebp + 24]
    call same
    mov edx, [CODEB + off]              ; 16-47: the memory, 48-74: the FPU
    lea esi, [GOLDB + edx - 16]
    lea edi, [FR + edx - 16]
    mov dword [CODEB + item], 16
    mov ecx, 32
    call cmpd
    mov esi, GSAVE
    mov edi, TSAVE
    mov dword [CODEB + item], 48
    mov ecx, 5
    call cmpd
    add esi, 4                          ; (not the data pointer: the operand's address)
    add edi, 4
    inc dword [CODEB + item]
    mov ecx, 21
    call cmpd
    inc ebx
    mov eax, ebx
    and eax, 15
    cmp eax, NPAGES
    jb near next
    and ebx, 0xFFFFFFF0
    add ebx, 16
    mov eax, ebx
    and eax, 1023
    cmp eax, NFORMS * 16
    jb near next
    and ebx, 0xFFFFFC00
    add ebx, 1024
    cmp ebx, 2048
    jb near next

    mov eax, [CODEB + checks]
    out DATA_PORT, eax
    mov al, 0x01
    out STATUS_PORT, al
    hlt

; ECX dwords at ESI (expected) and EDI (found); the item counts them
cmpd:
    mov eax, [edi]
    mov edx, [esi]
    call same
    add esi, 4
    add edi, 4
    dec ecx
    jnz cmpd
    ret

; EAX (found) must be EDX
same:
    inc dword [CODEB + checks]
    cmp eax, edx
    jne .bad
    inc dword [CODEB + item]
    ret
.bad:
    push edx
    push eax
    mov eax, ebx
    out DATA_PORT, eax
    mov eax, [CODEB + item]
    out DATA_PORT, eax
    pop eax
    out DATA_PORT, eax
    pop eax
    out DATA_PORT, eax
    mov al, 0xFF
    out STATUS_PORT, al
    hlt

; 128 bytes around the operand (EDI)
fill:
    push ecx
    push edi
    sub edi, 16
    mov eax, 0xEEEEEEEE
    mov ecx, 32
    rep stosd
    pop edi
    pop ecx
    ret

setfpu:
    fninit
    mov eax, ebx
    shr eax, 10
    fldcw [CODEB + cws + eax * 2]
    fld tword [CODEB + v3]
    fld tword [CODEB + v2]
    fld tword [CODEB + v1]
    fld tword [CODEB + v0]
    mov esi, CODEB + fsrc
    ret

; page fault: note what it says and the memory at the operand, let the page be written, run again
pf:
    push eax
    push ecx
    push edx
    inc dword [CODEB + pf_n]
    mov eax, [esp + 12]
    mov [CODEB + pf_code], eax
    mov ecx, cr2
    mov [CODEB + pf_cr2], ecx
    mov edx, [CODEB + off]
    and edx, 0xFFFFFFFC
    mov eax, [FR + edx]
    mov [CODEB + pf_mem], eax
    sub ecx, L2
    shr ecx, 12
    and ecx, 1
    or dword [PT2 + ecx * 4], 3
    mov eax, cr3
    mov cr3, eax
    pop edx
    pop ecx
    pop eax
    add esp, 4
    iretd

f_s:    fstp dword [edi]
        ret
f_ss:   fst dword [edi]
        ret
f_l:    fstp qword [edi]
        ret
f_t:    fstp tword [edi]
        ret
f_i:    fistp dword [edi]
        ret
f_iw:   fistp word [edi]
        ret
f_il:   fistp qword [edi]
        ret
f_cw:   fnstcw [edi]
        ret
f_sw:   fnstsw [edi]
        ret
f_bcd:  fbstp [edi]
        ret
f_sl:   fst qword [edi]
        ret
f_env:  fnstenv [edi]
        ret
f_bsy:  fmul st0, st1                   ; the FPU busy when the store comes
        fstp dword [edi]
        ret
f_ld:   fld dword [esi]
        fstp dword [edi]
        ret
f_two:  fstp dword [edi]
        fstp dword [edi + 4]
        ret
f_ixs:  fxch st2
        fistp dword [edi]
        fst dword [edi + 4]
        ret
f_sav:  fnsave [edi]
        ret
f_lde:  fldenv [edi]                    ; (whatever the memory holds: the same on both pages)
        ret
f_rst:  frstor [edi]
        ret

align 4
forms:  dd f_s, f_ss, f_l, f_t, f_i, f_iw, f_il, f_cw
        dd f_sw, f_bcd, f_sl, f_env, f_bsy, f_ld, f_two, f_ixs
        dd f_sav, f_lde, f_rst
; the place of an operand that crosses into the second page
xoff:   dw 0xFFE, 0xFFE, 0xFFE, 0xFFE, 0xFFE, 0xFFF, 0xFFA, 0xFFF
        dw 0xFFF, 0xFFE, 0xFFC, 0xFF0, 0xFFE, 0xFFD, 0xFFE, 0xFFF
        dw 0xFC0, 0xFF2, 0xFA0
; a page case: the two entries, what is read before and CR0.WP, the faults, the error code, the two entries at the end, the place (0: crossing)
ctab:   dd FR + 7 + P_A,       FR + 0x1000 + 7 + P_A + P_D, 1, 0, 0, FR + 7 + P_A + P_D, FR + 0x1000 + 7 + P_A + P_D, 0x100
        dd FR + 7,             FR + 0x1000 + 7 + P_A + P_D, 0, 0, 0, FR + 7 + P_A + P_D, FR + 0x1000 + 7 + P_A + P_D, 0x104
        dd FR + 5 + P_A,       FR + 0x1000 + 7 + P_A + P_D, 5, 1, 3, FR + 7 + P_A + P_D, FR + 0x1000 + 7 + P_A + P_D, 0x108
        dd FR + 5,             FR + 0x1000 + 7 + P_A + P_D, 4, 1, 3, FR + 7 + P_A + P_D, FR + 0x1000 + 7 + P_A + P_D, 0x10C
        dd FR + 6,             FR + 0x1000 + 7 + P_A + P_D, 0, 1, 2, FR + 7 + P_A + P_D, FR + 0x1000 + 7 + P_A + P_D, 0x110
        dd FR + 5 + P_A,       FR + 0x1000 + 7 + P_A + P_D, 1, 0, 0, FR + 5 + P_A + P_D, FR + 0x1000 + 7 + P_A + P_D, 0x114
        dd FR + 7 + P_A + P_D, FR + 0x1000 + 5 + P_A,       7, 1, 3, FR + 7 + P_A + P_D, FR + 0x1000 + 7 + P_A + P_D, 0
        dd FR + 7 + P_A + P_D, FR + 0x1000 + 6,             1, 1, 2, FR + 7 + P_A + P_D, FR + 0x1000 + 7 + P_A + P_D, 0
        dd FR + 6,             FR + 0x1000 + 7 + P_A + P_D, 2, 1, 2, FR + 7 + P_A + P_D, FR + 0x1000 + 7 + P_A + P_D, 0
        dd FR + 5 + P_A,       FR + 0x1000 + 7 + P_A + P_D, 7, 1, 3, FR + 7 + P_A + P_D, FR + 0x1000 + 7 + P_A + P_D, 0
; the same for the loads: only an absent page faults, and Dirty stays as it is
ctabl:  dd FR + 7 + P_A,       FR + 0x1000 + 7 + P_A + P_D, 1, 0, 0, FR + 7 + P_A,       FR + 0x1000 + 7 + P_A + P_D, 0x100
        dd FR + 7,             FR + 0x1000 + 7 + P_A + P_D, 0, 0, 0, FR + 7 + P_A,       FR + 0x1000 + 7 + P_A + P_D, 0x104
        dd FR + 5 + P_A,       FR + 0x1000 + 7 + P_A + P_D, 5, 0, 0, FR + 5 + P_A,       FR + 0x1000 + 7 + P_A + P_D, 0x108
        dd FR + 5,             FR + 0x1000 + 7 + P_A + P_D, 4, 0, 0, FR + 5 + P_A,       FR + 0x1000 + 7 + P_A + P_D, 0x10C
        dd FR + 6,             FR + 0x1000 + 7 + P_A + P_D, 0, 1, 0, FR + 7 + P_A,       FR + 0x1000 + 7 + P_A + P_D, 0x110
        dd FR + 5 + P_A,       FR + 0x1000 + 7 + P_A + P_D, 1, 0, 0, FR + 5 + P_A,       FR + 0x1000 + 7 + P_A + P_D, 0x114
        dd FR + 7 + P_A + P_D, FR + 0x1000 + 5 + P_A,       7, 0, 0, FR + 7 + P_A + P_D, FR + 0x1000 + 5 + P_A,       0
        dd FR + 7 + P_A + P_D, FR + 0x1000 + 6,             1, 1, 0, FR + 7 + P_A + P_D, FR + 0x1000 + 7 + P_A,       0
        dd FR + 6,             FR + 0x1000 + 7 + P_A + P_D, 2, 1, 0, FR + 7 + P_A,       FR + 0x1000 + 7 + P_A + P_D, 0
        dd FR + 5 + P_A,       FR + 0x1000 + 7 + P_A + P_D, 7, 0, 0, FR + 5 + P_A,       FR + 0x1000 + 7 + P_A + P_D, 0
v0      dt 1234.5
v1      dt 3.25
v2      dt -77.0
v3      dt 0.1
fsrc    dd 2.75
cws     dw 0x037F, 0x133A
align 4
checks  dd 0
item    dd 0
form    dd 0
off     dd 0
pf_n    dd 0
pf_code dd 0
pf_cr2  dd 0
pf_mem  dd 0
idtr    dw 15 * 8 - 1
        dd CODEB + idt
gdtr    dw 3 * 8 - 1
        dd CODEB + gdt
align 8
gdt     dq 0
        dw 0xFFFF, 0x0000, 0x9B01, 0x00CF
        dw 0xFFFF, 0x0000, 0x9300, 0x00CF
idt     times 14 dq 0
        dw pf, 0x0008, 0x8E00, 0x0000
