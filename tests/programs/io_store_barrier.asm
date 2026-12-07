; Port I/O is serializing with respect to older posted memory stores.

BITS 16
org 0

start:
    cli
    mov ax, cs
    mov ds, ax
    mov ss, ax
    mov sp, 0x7000

    mov dx, 0x00DC
    out dx, al
    mov dword [0x8000], 0x12345678
    mov dword [0x8004], 0x89ABCDEF
    mov dword [0x8008], 0x55AA00FF
    mov dx, 0x00FC
    out dx, al

    mov al, 0x01
    mov dx, 0x00E0
    out dx, al
.hang:
    hlt
    jmp .hang
