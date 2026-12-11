; task_gate_fault_rf.asm - IDT task-gate fault must save EFLAGS.RF=1 in outgoing TSS,
; whereas software INT through an IDT task gate must not force RF=1.
;
; Regression for Command & Conquer DOS/4GW co-sim divergence: on #PF/#GP via a
; 386 task gate, outgoing TSS EFLAGS must record RF=1 just like trap/int gates.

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

    ; Trigger #PF (fault, vector 14) via task gate -> SEL_TSS_1
    mov eax, [FAULT_1]
    mov eax, 0xBAD00001
    jmp fail

task_handler_1:
    ; Verify outgoing tss_old EFLAGS has RF (bit 16 = 0x10000) set
    mov eax, [tss_old + 0x24]
    test eax, 0x00010000
    jz fail_rf_missing

    ; Trigger software INT 0x30 via task gate -> SEL_TSS_2 (not a fault -> RF must stay 0)
    int 0x30
    mov eax, 0xBAD00003
    jmp fail

task_handler_2:
    ; Verify outgoing tss_1 EFLAGS does NOT have RF set
    mov eax, [tss_1 + 0x24]
    test eax, 0x00010000
    jnz fail_rf_spurious

    mov al, STATUS_PASS
    mov dx, STATUS_PORT
    out dx, al
    hlt

fail_rf_missing:
    mov eax, [tss_old + 0x24]
    jmp fail

fail_rf_spurious:
    mov eax, [tss_1 + 0x24]
    or eax, 0xBAD00000

fail:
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

    ; 20: available 386 TSS for #PF task-gate handler
    dw 0x0067
    dw tss_1
    db 0x01
    db 10001001b
    db 0
    db 0

    ; 28: available 386 TSS for INT 30h task-gate handler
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
    dw 0, SEL_TSS_1, 0x8500, 0  ; vector 14 (#PF): present 386 task gate
    times (0x30 - 15) dq 0
    dw 0, SEL_TSS_2, 0x8500, 0  ; vector 0x30 (INT 30h): present 386 task gate
idt_end:

idt_desc:
    dw idt_end - idt - 1
    dd idt + 0x10000

align 4
tss_old:
    times 26 dd 0

align 4
tss_1:
    dd 0
    times 6 dd 0
    dd 0                        ; 1C CR3
    dd task_handler_1           ; 20 EIP
    dd 0x00000002               ; 24 EFLAGS (RF=0)
    times 4 dd 0
    dd STACK_1                  ; 38 ESP
    times 3 dd 0
    dd SEL_DATA0                ; 48 ES
    dd SEL_CODE0                ; 4C CS
    dd SEL_DATA0                ; 50 SS
    dd SEL_DATA0                ; 54 DS
    times 3 dd 0
    dw 0
    dw 0x0068

align 4
tss_2:
    dd 0
    times 6 dd 0
    dd 0                        ; 1C CR3
    dd task_handler_2           ; 20 EIP
    dd 0x00000002               ; 24 EFLAGS (RF=0)
    times 4 dd 0
    dd STACK_2                  ; 38 ESP
    times 3 dd 0
    dd SEL_DATA0                ; 48 ES
    dd SEL_CODE0                ; 4C CS
    dd SEL_DATA0                ; 50 SS
    dd SEL_DATA0                ; 54 DS
    times 3 dd 0
    dw 0
    dw 0x0068
