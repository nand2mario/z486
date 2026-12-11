; x87_fscale_pseudodenorm.asm - FSCALE on pseudo-denormal (exp=0, J=1) must normalize
; to exp=1 and set SW.DE (bit 1), matching Intel 387/486 (used by Windows NT 4.0 SETUPLDR).

BITS 32
org 0

STATUS_PORT equ 0xE0
DATA_PORT   equ 0xE4
STATUS_PASS equ 0x01
STATUS_FAIL equ 0xFF

start:
    mov esp, 0x3000
    fninit

    ; Mask all x87 exceptions like NT 4.0 SETUPLDR (0x037F | 0x00FF)
    fnstcw [cw_buf]
    or word [cw_buf], 0x00FF
    fldcw [cw_buf]

    ; ST(1) = 0.5 (trunc = 0), ST(0) = pseudo-denormal (exp=0x0000, sig=0x80000000_00000000)
    fld qword [scale_half]
    fld tword [pseudo_dn]
    fscale
    fnstsw ax
    fstp tword [out_tbyte]
    fstp st0

    ; Check SW.DE (bit 1 = 0x0002) is set
    test ax, 0x0002
    jz fail_de

    ; Check stored 80-bit result == 0x0001_80000000_00000000
    cmp dword [out_tbyte + 0], 0
    jne fail_val
    cmp dword [out_tbyte + 4], 0x80000000
    jne fail_val
    cmp word [out_tbyte + 8], 0x0001
    jne fail_val

    mov al, STATUS_PASS
    mov dx, STATUS_PORT
    out dx, al
    hlt

fail_de:
    movzx eax, ax
    or eax, 0xBAD10000
    jmp fail

fail_val:
    movzx eax, word [out_tbyte + 8]
    or eax, 0xBAD20000

fail:
    mov dx, DATA_PORT
    out dx, eax
    mov al, STATUS_FAIL
    mov dx, STATUS_PORT
    out dx, al
    hlt

align 8
cw_buf:     dw 0
scale_half: dd 0x00000000, 0x3FE00000          ; +0.5 double
pseudo_dn:  dd 0x00000000, 0x80000000          ; sig = 0x80000000_00000000
            dw 0x0000                          ; exp = 0x0000 (pseudo-denormal)
out_tbyte:  times 10 db 0
