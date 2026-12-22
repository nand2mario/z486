; cpuid_486.asm - Test Intel486 SL-enhanced EFLAGS.ID (bit 21) and CPUID (0F A2)
; Regression test for TopBench v0.38 (#139) CPU detection
BITS 32
org 0

STATUS_PORT equ 0xE0
DATA_PORT   equ 0xE4
STATUS_PASS equ 0x01
STATUS_FAIL equ 0xFF
STACK_TOP   equ 0x3000

start:
    mov esp, STACK_TOP

    ; 1. Verify EFLAGS.ID (bit 21 = 0x00200000) is writable via PUSHFD/POPFD
    pushfd
    pop eax
    mov ebx, eax
    xor eax, 0x00200000
    push eax
    popfd
    pushfd
    pop ecx
    push ebx
    popfd
    xor ecx, ebx
    test ecx, 0x00200000
    jz fail_id

    ; 2. CPUID leaf 0 -> EAX=1, EBX="Genu", EDX="ineI", ECX="ntel"
    xor eax, eax
    cpuid
    cmp eax, 1
    jne fail_l0
    cmp ebx, 0x756E6547
    jne fail_l0
    cmp edx, 0x49656E69
    jne fail_l0
    cmp ecx, 0x6C65746E
    jne fail_l0

    ; 3. CPUID leaf 1 -> Family 4 (0x0410 w/ FPU or 0x0420 w/o FPU), EBX=0, ECX=0
    mov eax, 1
    cpuid
    test ebx, ebx
    jnz fail_l1
    test ecx, ecx
    jnz fail_l1
    mov esi, eax
    and esi, 0x00000F00
    cmp esi, 0x00000400
    jne fail_l1
    ; Consistency between Model (1=DX vs 2=SX) and FPU feature bit (EDX[0])
    test edx, 1
    jz check_sx
    cmp eax, 0x00000410
    jne fail_l1
    jmp check_hi
check_sx:
    cmp eax, 0x00000420
    jne fail_l1

check_hi:
    ; 4. CPUID leaf 0xC0000000 (TMi0SDGL WinChip probe) -> does NOT echo 0xC0000000
    mov eax, 0xC0000000
    cpuid
    cmp eax, 0xC0000000
    je fail_hi

    mov al, STATUS_PASS
    out STATUS_PORT, al
    hlt

fail_id:
    mov eax, 1
    jmp fail_out
fail_l0:
    mov eax, 2
    jmp fail_out
fail_l1:
    mov eax, 3
    jmp fail_out
fail_hi:
    mov eax, 4
fail_out:
    out DATA_PORT, eax
    mov al, STATUS_FAIL
    out STATUS_PORT, al
    hlt
