; len15_gp_limit.asm - Regression test for z486 #21: >15-byte instructions must raise #GP(0)
;
; Tests four cases in 32-bit protected mode:
;   1. 15-byte instruction (14x 2E + NOP 90) -> executes normally (no fault).
;   2. 16-byte instruction (15x 2E + NOP 90) -> #GP(0) at faulting EIP.
;   3. 17-byte instruction (16x 2E + NOP 90) -> #GP(0) (no 4-bit counter wrap).
;   4. 40-prefix stream   (40x 2E + NOP 90) -> #GP(0) (no prefetch deadlock).

BITS 32
org 0

STATUS_PORT equ 0xE0
DATA_PORT   equ 0xE4
STATUS_PASS equ 0x01
STATUS_FAIL equ 0xFF

SEL_CODE0   equ 0x08
SEL_DATA0   equ 0x10
STACK_TOP   equ 0x3000

start:
    cli
    lgdt [cs:gdt_desc]
    lidt [cs:idt_desc]

    mov ax, SEL_DATA0
    mov ds, ax
    mov es, ax
    mov ss, ax
    mov esp, STACK_TOP

    mov dword [gp_count], 0

    ; Case 1: 15-byte instruction (14x 2E + 90) must succeed without faulting
    mov dword [expect_gp], 0
    mov eax, 0x11111111
    times 14 db 0x2E
    nop
    cmp dword [gp_count], 0
    jne fail_c1
    cmp eax, 0x11111111
    jne fail_c1

    ; Case 2: 16-byte instruction (15x 2E + 90) must raise #GP(0) at fault_16
    mov dword [expect_gp], 1
    mov dword [expect_eip], fault_16
    mov dword [resume_eip], after_16
fault_16:
    times 15 db 0x2E
    nop
    jmp fail_c2
after_16:
    cmp dword [gp_count], 1
    jne fail_c2

    ; Case 3: 17-byte instruction (16x 2E + 90) must raise #GP(0) at fault_17
    mov dword [expect_gp], 1
    mov dword [expect_eip], fault_17
    mov dword [resume_eip], after_17
fault_17:
    times 16 db 0x2E
    nop
    jmp fail_c3
after_17:
    cmp dword [gp_count], 2
    jne fail_c3

    ; Case 4: 40-prefix stream (40x 2E + 90) must raise #GP(0) without deadlock
    mov dword [expect_gp], 1
    mov dword [expect_eip], fault_40
    mov dword [resume_eip], after_40
fault_40:
    times 40 db 0x2E
    nop
    jmp fail_c4
after_40:
    cmp dword [gp_count], 3
    jne fail_c4

    mov eax, 0xCAFE1500
    out DATA_PORT, eax
    mov al, STATUS_PASS
    out STATUS_PORT, al
    hlt

gp_handler:
    cmp dword [expect_gp], 1
    jne fail_unexp
    ; Stack: [esp+0]=errcode, [esp+4]=EIP, [esp+8]=CS, [esp+12]=EFLAGS
    mov eax, [esp]
    cmp eax, 0
    jne fail_err
    mov eax, [esp + 4]
    cmp eax, [expect_eip]
    jne fail_eip
    inc dword [gp_count]
    mov dword [expect_gp], 0
    mov eax, [resume_eip]
    mov [esp + 4], eax
    add esp, 4              ; pop error code
    iretd

fail_c1:    mov eax, 0xBAD00001
            jmp fail
fail_c2:    mov eax, 0xBAD00002
            jmp fail
fail_c3:    mov eax, 0xBAD00003
            jmp fail
fail_c4:    mov eax, 0xBAD00004
            jmp fail
fail_unexp: mov eax, 0xBAD00010
            jmp fail
fail_err:   mov eax, 0xBAD00011
            jmp fail
fail_eip:   mov eax, 0xBAD00012
            jmp fail
fail:
    out DATA_PORT, eax
    mov al, STATUS_FAIL
    out STATUS_PORT, al
    hlt

align 8
expect_gp:  dd 0
expect_eip: dd 0
resume_eip: dd 0
gp_count:   dd 0

align 8
gdt_start:
    dq 0x0000000000000000           ; 0x00 null
    dq 0x00CF9A010000FFFF           ; 0x08 code0 base=0x10000 limit=4G D=1
    dq 0x00CF92010000FFFF           ; 0x10 data0 base=0x10000 limit=4G B=1
gdt_end:

gdt_desc:
    dw gdt_end - gdt_start - 1
    dd 0x10000 + gdt_start

align 8
idt_start:
    times 13 dq 0
    ; Vector 13 (#GP): 32-bit interrupt gate -> SEL_CODE0:gp_handler
    dw gp_handler
    dw SEL_CODE0
    db 0
    db 0x8E
    dw 0
idt_end:

idt_desc:
    dw idt_end - idt_start - 1
    dd 0x10000 + idt_start
