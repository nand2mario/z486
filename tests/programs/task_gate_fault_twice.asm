; task_gate_fault_twice.asm - page-fault delivery through a task gate must complete
;
; Vector 14 first switches to tss_1. Handler 1 retargets the task gate to tss_2
; and accesses another non-present page. Handler 2 is reached only if finishing
; the first task switch cleared the page-fault delivery state.

BITS 32
org 0

STATUS_PORT equ 0xE0
DATA_PORT   equ 0xE4
STATUS_PASS equ 0x01
STATUS_FAIL equ 0xFF

SEL_CODE0   equ 0x08
SEL_DATA0   equ 0x10
SEL_TSS_OLD equ 0x18
SEL_TSS_1   equ 0x20
SEL_TSS_2   equ 0x28

STACK_OLD   equ 0x3000
STACK_1     equ 0x4000
STACK_2     equ 0x5000
FAULT_1     equ 0x10000          ; DS base 10000h -> linear 20000h (unmapped)
FAULT_2     equ 0x11000          ; DS base 10000h -> linear 21000h (unmapped)

start:
    cli
    lgdt [cs:gdt_desc]
    lidt [cs:idt_desc]

    mov ax, SEL_DATA0
    mov ds, ax
    mov es, ax
    mov ss, ax
    mov esp, STACK_OLD

    mov ax, SEL_TSS_OLD
    ltr ax

    mov eax, [FAULT_1]
    jmp fail

task_handler_1:
    mov word [idt + 14*8 + 2], SEL_TSS_2
    mov eax, [FAULT_2]
    jmp fail

task_handler_2:
    mov al, STATUS_PASS
    mov dx, STATUS_PORT
    out dx, al
    hlt

fail:
    mov eax, 0xBAD00001
    mov dx, DATA_PORT
    out dx, eax
    mov al, STATUS_FAIL
    mov dx, STATUS_PORT
    out dx, al
    hlt

align 8
gdt:
    dq 0
    dq 0x00CF9B010000FFFF       ; 08: ring-0 code, base 10000h
    dq 0x00CF93010000FFFF       ; 10: ring-0 data, base 10000h

    ; 18: available 386 TSS, base 10000h + tss_old, limit 67h
    dw 0x0067
    dw tss_old
    db 0x01
    db 10001001b
    db 0
    db 0

    ; 20: available 386 TSS for the first task-gate handler
    dw 0x0067
    dw tss_1
    db 0x01
    db 10001001b
    db 0
    db 0

    ; 28: available 386 TSS for the second task-gate handler
    dw 0x0067
    dw tss_2
    db 0x01
    db 10001001b
    db 0
    db 0
gdt_end:

gdt_desc:
    dw gdt_end - gdt - 1
    dd gdt + 0x10000

align 8
idt:
    times 14 dq 0
    dw 0, SEL_TSS_1, 0x8500, 0 ; vector 14: present 386 task gate
idt_end:

idt_desc:
    dw idt_end - idt - 1
    dd idt + 0x10000

align 4
tss_old:
    times 26 dd 0

align 4
tss_1:
    dd 0                        ; 00 backlink (written by task gate)
    times 6 dd 0                ; 04..18 privilege stacks
    dd 0                        ; 1C CR3
    dd task_handler_1           ; 20 EIP
    dd 0x00000002               ; 24 EFLAGS
    times 4 dd 0                ; 28..34 EAX..EBX
    dd STACK_1                  ; 38 ESP
    times 3 dd 0                ; 3C..44 EBP..EDI
    dd SEL_DATA0                ; 48 ES
    dd SEL_CODE0                ; 4C CS
    dd SEL_DATA0                ; 50 SS
    dd SEL_DATA0                ; 54 DS
    times 3 dd 0                ; 58..60 FS, GS, LDTR
    dw 0                        ; 64 debug trap
    dw 0x0068                   ; 66 I/O bitmap beyond TSS limit

align 4
tss_2:
    dd 0                        ; 00 backlink (written by task gate)
    times 6 dd 0                ; 04..18 privilege stacks
    dd 0                        ; 1C CR3
    dd task_handler_2           ; 20 EIP
    dd 0x00000002               ; 24 EFLAGS
    times 4 dd 0                ; 28..34 EAX..EBX
    dd STACK_2                  ; 38 ESP
    times 3 dd 0                ; 3C..44 EBP..EDI
    dd SEL_DATA0                ; 48 ES
    dd SEL_CODE0                ; 4C CS
    dd SEL_DATA0                ; 50 SS
    dd SEL_DATA0                ; 54 DS
    times 3 dd 0                ; 58..60 FS, GS, LDTR
    dw 0                        ; 64 debug trap
    dw 0x0068                   ; 66 I/O bitmap beyond TSS limit

