; rmw_pf_and_outer_esp16.asm - RMW read-first #PF error code + outer IRETD/RETF 16-bit ESP[31:16]
;
; Covers two Win3.11 protected-mode bugs found by co-simulation:
;   1. A memory RMW (OR BYTE [m], 0) on a not-present page must report a READ
;      page fault (W=0, error code 0x04 in Ring 3) before checking write perms,
;      while the same RMW on a present read-only page must report a WRITE fault
;      (P=1, W=1, U=1 -> error code 0x07).
;   2. An outer-privilege IRETD (or 32-bit RETF) to a 16-bit SS (B=0) must
;      preserve ESP[31:16] from the pre-IRETD ESP rather than overwriting it
;      with the popped 32-bit outer ESP's high half.

BITS 16
org 0

STATUS_PORT equ 0xE0
DATA_PORT   equ 0xE4
STATUS_PASS equ 0x01
STATUS_FAIL equ 0xFF

CODE_BASE   equ 0x10000
PD_BASE     equ 0x20000
PT_BASE     equ 0x21000

SEL_CODE32  equ 0x08
SEL_DATA32  equ 0x10
SEL_TSS     equ 0x18
SEL_UCODE32 equ 0x23    ; DPL=3, 32-bit code
SEL_UDATA32 equ 0x2B    ; DPL=3, 32-bit data
SEL_USTK16  equ 0x33    ; DPL=3, 16-bit stack (B=0)

RING0_HIGH  equ 0x80010000
RING3_SP16  equ 0x00007000

; Linear addresses in page table 0:
;   0x00000000..0x0002FFFF : identity mapped RW User (code, GDT/IDT/TSS, PT, stack)
;   0x00040000             : NOT PRESENT
;   0x00041000             : PRESENT, READ-ONLY, USER (flags = 0x05)
NP_LIN      equ 0x40000
RO_LIN      equ 0x41000

start:
    cli
    cld
    lgdt [cs:gdt_desc]
    lidt [cs:idt_desc]
    mov eax, cr0
    or  eax, 1
    mov cr0, eax
    db 0x66, 0xEA
    dd pm32_entry
    dw SEL_CODE32

BITS 32
pm32_entry:
    mov ax, SEL_DATA32
    mov ds, ax
    mov es, ax
    mov ss, ax
    mov esp, 0x1F000

    ; Build identity page tables for 0x00000..0x41FFF
    xor eax, eax
    mov edi, PD_BASE
    mov ecx, 2048
    rep stosd

    ; PDE[0] -> PT_BASE, Present + RW + User
    mov dword [PD_BASE], PT_BASE | 0x07

    ; Identity map pages 0..0x3F as Present + RW + User
    mov edi, PT_BASE
    xor eax, eax
    mov ecx, 0x40
.map_lo:
    mov edx, eax
    or  edx, 0x07
    mov [edi], edx
    add eax, 0x1000
    add edi, 4
    loop .map_lo

    ; Page 0x40 (0x40000): NOT PRESENT (PTE = 0)
    mov dword [PT_BASE + 0x40*4], 0
    ; Page 0x41 (0x41000): PRESENT, USER, READ-ONLY (P=1, W=0, U=1 = 0x05)
    mov dword [PT_BASE + 0x41*4], RO_LIN | 0x05

    ; Load TSS (SS0 = SEL_DATA32, ESP0 = 0x1E000) and patch TSS base in GDT
    mov eax, CODE_BASE + tss
    mov [CODE_BASE + gdt + SEL_TSS + 2], ax
    shr eax, 16
    mov [CODE_BASE + gdt + SEL_TSS + 4], al
    mov [CODE_BASE + gdt + SEL_TSS + 7], ah
    mov dword [CODE_BASE + tss + 4], 0x1E000
    mov word  [CODE_BASE + tss + 8], SEL_DATA32
    mov ax, SEL_TSS
    ltr ax

    ; Enable paging (CR0.PG = 1)
    mov eax, PD_BASE
    mov cr3, eax
    mov eax, cr0
    or  eax, 0x80000000
    mov cr0, eax

    ; Initialize test stage counter
    mov dword [CODE_BASE + pf_stage], 0

    ; ---- Test 1: Outer-privilege IRETD to 16-bit SS preserves ESP[31:16] ----
    ; Map Ring 0 stack to a linear address with non-zero high word? No:
    ; Use 16-bit SS on Ring 0? Even simpler: Ring 0 ESP0 is at 0x1E000, wait:
    ; Set Ring 0 SS to a 32-bit flat segment? No, to test ESP[31:16] preservation
    ; cleanly with valid memory, set Ring 0 SS base = -RING0_HIGH? Or wrap 32-bit
    ; linear address: base = 0x7FFF0000 + ESP = 0x8001E000 -> wraps to 0x0000E000!
    ; Even cleaner: map PDE for 0x8001E000!
    ; PDE index for 0x8001E000 = 0x200 (512), PTE index = 0x1E -> physical 0x1E000!
    mov dword [PD_BASE + 0x200*4], PT_BASE | 0x07
    mov dword [CODE_BASE + tss + 4], RING0_HIGH | 0x1E000

    mov esp, RING0_HIGH | 0x1DF00
    push dword SEL_USTK16               ; target SS (16-bit, B=0)
    push dword 0x12340000 | RING3_SP16  ; popped outer ESP has high half 0x1234
    push dword 0x00000002               ; EFLAGS
    push dword SEL_UCODE32              ; target CS
    push dword (CODE_BASE + ring3_entry); target EIP
    iretd

ring3_entry:
    ; Ring 3 with 16-bit SS (B=0): ESP[31:16] MUST be preserved from Ring 0 (0x8001),
    ; NOT 0x1234 (from stack frame) and NOT 0x0000!
    mov eax, esp
    cmp eax, RING0_HIGH | RING3_SP16
    jne r3_fail_esp

    ; ---- Test 2: OR BYTE [NP_LIN], 0 -> must fault with #PF err = 0x04 (U=1, W=0, P=0) ----
    mov ax, SEL_UDATA32
    mov ds, ax
    mov es, ax
    mov byte [CODE_BASE + pf_stage], 1
    or  byte [NP_LIN], 0x00
    jmp r3_fail_pf1

after_pf1:
    ; ---- Test 3: OR BYTE [RO_LIN], 0 -> must fault with #PF err = 0x07 (U=1, W=1, P=1) ----
    mov byte [CODE_BASE + pf_stage], 2
    or  byte [RO_LIN], 0x00
    jmp r3_fail_pf2

after_pf2:
    ; Signal PASS via INT 0x80 (Ring 3 -> Ring 0)
    int 0x80
    jmp $

r3_fail_esp:
    mov ebx, 0x10
    int 0x81
r3_fail_pf1:
    mov ebx, 0x20
    int 0x81
r3_fail_pf2:
    mov ebx, 0x30
    int 0x81

; #PF handler (Ring 0, 32-bit interrupt gate)
pf_handler:
    ; Stack: [esp+0]=errcode, [esp+4]=EIP, [esp+8]=CS, [esp+12]=EFLAGS, [esp+16]=ESP3, [esp+20]=SS3
    mov eax, [esp + 0]
    movzx ecx, byte [CODE_BASE + pf_stage]
    cmp ecx, 1
    je .chk_pf1
    cmp ecx, 2
    je .chk_pf2
    mov eax, 0xE0
    jmp fail

.chk_pf1:
    cmp eax, 0x04                       ; U=1, W=0, P=0 (read-first!)
    jne .pf1_bad
    mov dword [esp + 4], CODE_BASE + after_pf1
    add esp, 4
    iretd
.pf1_bad:
    or  eax, 0x100
    jmp fail

.chk_pf2:
    cmp eax, 0x07                       ; U=1, W=1, P=1 (write permission!)
    jne .pf2_bad
    mov dword [esp + 4], CODE_BASE + after_pf2
    add esp, 4
    iretd
.pf2_bad:
    or  eax, 0x200
    jmp fail

pass_handler:
    mov al, STATUS_PASS
    mov dx, STATUS_PORT
    out dx, al
    hlt
    jmp $

fail_handler:
    mov eax, ebx
fail:
    mov dx, DATA_PORT
    out dx, eax
    mov al, STATUS_FAIL
    mov dx, STATUS_PORT
    out dx, al
    hlt
    jmp $

align 4
pf_stage: dd 0

align 8
tss:
    times 26 dd 0
tss_end:

BITS 16
align 8
gdt:
    dq 0x0000000000000000               ; 0x00 null
    dq 0x00CF9B010000FFFF               ; 0x08 code32, base 0x10000, DPL=0
    dq 0x00CF93000000FFFF               ; 0x10 data32, base 0, DPL=0
    ; 0x18 32-bit TSS (base patched at runtime in pm32_entry), limit 0x67
    dw 0x0067
    dw 0x0000
    db 0x00
    db 0x89                             ; P=1, DPL=0, type=9 (32-bit avail TSS)
    db 0x00
    db 0x00
    dq 0x00CFFB000000FFFF               ; 0x20 ucode32, base 0, DPL=3
    dq 0x00CFF3000000FFFF               ; 0x28 udata32, base 0, DPL=3
    dq 0x0000F3000000FFFF               ; 0x30 ustk16, base 0, limit 0xFFFF, B=0, DPL=3
gdt_end:

gdt_desc:
    dw gdt_end - gdt - 1
    dd CODE_BASE + gdt

align 8
idt:
    times 14 dq 0
    ; #PF (vector 14): 32-bit interrupt gate, DPL=0
    dw pf_handler
    dw SEL_CODE32
    db 0
    db 10001110b
    dw 0
    times (0x80 - 15) dq 0
    ; INT 0x80: pass gate, DPL=3
    dw pass_handler
    dw SEL_CODE32
    db 0
    db 11101110b
    dw 0
    ; INT 0x81: fail gate, DPL=3
    dw fail_handler
    dw SEL_CODE32
    db 0
    db 11101110b
    dw 0
    times (256 - 0x82) dq 0
idt_end:

idt_desc:
    dw idt_end - idt - 1
    dd CODE_BASE + idt
