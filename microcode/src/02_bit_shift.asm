; =============================================================================
; 02_bit_shift.asm — Shifts, Rotates, SHLD/SHRD, Bit Ops, BSF/BSR, MUL/DIV
; =============================================================================

; --- GRP2 Shifts & Rotates (C0, C1, D0, D1, D2, D3; /6 = undocumented SAL) ---
@inst shift_eb_ib_reg op=C0/0..7 modrm=reg imm=8
    [SIDE] @RM := SHIFT_MAR.8(@RM, M_IMM, F_SHIFT)

@inst shift_eb_ib_mem op=C0/0..7 modrm=mem imm=8
    [SIDE] [EA] := SHIFT_MAR.8([EA], M_IMM, F_SHIFT)

@inst shift_ev_ib_reg op=C1/0..7 modrm=reg imm=8
    [SIDE] @RM := SHIFT_MAR.OPSZ(@RM, M_IMM, F_SHIFT)

@inst shift_ev_ib_mem op=C1/0..7 modrm=mem imm=8
    [SIDE] [EA] := SHIFT_MAR.OPSZ([EA], M_IMM, F_SHIFT)

@inst shift_eb_1_reg op=D0/0..7 modrm=reg
    @RM := SHIFT_MAR.8(@RM, #1, F_SHIFT)

@inst shift_eb_1_mem op=D0/0..7 modrm=mem
    [EA] := SHIFT_MAR.8([EA], #1, F_SHIFT)

@inst shift_ev_1_reg op=D1/0..7 modrm=reg
    @RM := SHIFT_MAR.OPSZ(@RM, #1, F_SHIFT)

@inst shift_ev_1_mem op=D1/0..7 modrm=mem
    [EA] := SHIFT_MAR.OPSZ([EA], #1, F_SHIFT)

@inst shift_eb_cl_reg op=D2/0..7 modrm=reg
    [SIDE] @RM := SHIFT_MAR.8(@RM, ECX, F_SHIFT)

@inst shift_eb_cl_mem op=D2/0..7 modrm=mem
    [SIDE] [EA] := SHIFT_MAR.8([EA], ECX, F_SHIFT)

@inst shift_ev_cl_reg op=D3/0..7 modrm=reg
    [SIDE] @RM := SHIFT_MAR.OPSZ(@RM, ECX, F_SHIFT)

@inst shift_ev_cl_mem op=D3/0..7 modrm=mem
    [SIDE] [EA] := SHIFT_MAR.OPSZ([EA], ECX, F_SHIFT)

; --- SHLD / SHRD (IMM=0 -> M_IMM[4:0], IMM=1 -> ECX[4:0]) ---
@inst shld_ev_gv_ib_reg op=0FA4 modrm=reg imm=8
    [SIDE] @RM := SHLD.OPSZ(@RM, @REG, F_SHIFT, IMM=0)

@inst shld_ev_gv_ib_mem op=0FA4 modrm=mem imm=8
    [SIDE] [EA] := SHLD.OPSZ([EA], @REG, F_SHIFT, IMM=0)

@inst shld_ev_gv_cl_reg op=0FA5 modrm=reg
    [SIDE] @RM := SHLD.OPSZ(@RM, @REG, F_SHIFT, IMM=1)

@inst shld_ev_gv_cl_mem op=0FA5 modrm=mem
    [SIDE] [EA] := SHLD.OPSZ([EA], @REG, F_SHIFT, IMM=1)

@inst shrd_ev_gv_ib_reg op=0FAC modrm=reg imm=8
    [SIDE] @RM := SHRD.OPSZ(@RM, @REG, F_SHIFT, IMM=0)

@inst shrd_ev_gv_ib_mem op=0FAC modrm=mem imm=8
    [SIDE] [EA] := SHRD.OPSZ([EA], @REG, F_SHIFT, IMM=0)

@inst shrd_ev_gv_cl_reg op=0FAD modrm=reg
    [SIDE] @RM := SHRD.OPSZ(@RM, @REG, F_SHIFT, IMM=1)

@inst shrd_ev_gv_cl_mem op=0FAD modrm=mem
    [SIDE] [EA] := SHRD.OPSZ([EA], @REG, F_SHIFT, IMM=1)

; --- BT / BTS / BTR / BTC / BSF / BSR ---
@inst bt_ev_ib_reg op=0FBA/4 modrm=reg imm=8
    BT.OPSZ(@RM, M_IMM, F_BIT)

@inst bt_ev_ib_mem op=0FBA/4 modrm=mem imm=8
    BT.OPSZ([EA], M_IMM, F_BIT)

@inst bts_ev_ib_reg op=0FBA/5 modrm=reg imm=8
    @RM := BTS.OPSZ(@RM, M_IMM, F_BIT)

@inst bts_ev_ib_mem op=0FBA/5 modrm=mem imm=8 [LOCK_OK]
    [EA] := BTS.OPSZ([EA], M_IMM, F_BIT)

@inst btr_ev_ib_reg op=0FBA/6 modrm=reg imm=8
    @RM := BTR.OPSZ(@RM, M_IMM, F_BIT)

@inst btr_ev_ib_mem op=0FBA/6 modrm=mem imm=8 [LOCK_OK]
    [EA] := BTR.OPSZ([EA], M_IMM, F_BIT)

@inst btc_ev_ib_reg op=0FBA/7 modrm=reg imm=8
    @RM := BTC.OPSZ(@RM, M_IMM, F_BIT)

@inst btc_ev_ib_mem op=0FBA/7 modrm=mem imm=8 [LOCK_OK]
    [EA] := BTC.OPSZ([EA], M_IMM, F_BIT)

@inst bt_ev_gv_reg op=0FA3 modrm=reg
    BT.OPSZ(@RM, @REG, F_BIT)

@inst bt_ev_gv_mem op=0FA3 modrm=mem -> ms_bt_mem

@inst bts_ev_gv_reg op=0FAB modrm=reg
    @RM := BTS.OPSZ(@RM, @REG, F_BIT)

@inst bts_ev_gv_mem op=0FAB modrm=mem [LOCK_OK] -> ms_bts_mem

@inst btr_ev_gv_reg op=0FB3 modrm=reg
    @RM := BTR.OPSZ(@RM, @REG, F_BIT)

@inst btr_ev_gv_mem op=0FB3 modrm=mem [LOCK_OK] -> ms_btr_mem

@inst btc_ev_gv_reg op=0FBB modrm=reg
    @RM := BTC.OPSZ(@RM, @REG, F_BIT)

@inst btc_ev_gv_mem op=0FBB modrm=mem [LOCK_OK] -> ms_btc_mem

@inst bsf_gv_ev_reg op=0FBC modrm=reg
    @REG := BSF.OPSZ(@RM, F_BIT)

@inst bsf_gv_ev_mem op=0FBC modrm=mem
    @REG := BSF.OPSZ([EA], F_BIT)

@inst bsr_gv_ev_reg op=0FBD modrm=reg
    @REG := BSR.OPSZ(@RM, F_BIT)

@inst bsr_gv_ev_mem op=0FBD modrm=mem
    @REG := BSR.OPSZ([EA], F_BIT)

; --- MUL / IMUL / DIV / IDIV ---
@inst mul_eb_reg op=F6/4 modrm=reg
    [SIDE] EAX := MUL.8(EAX, @RM, F_MUL)

@inst mul_eb_mem op=F6/4 modrm=mem
    [SIDE] EAX := MUL.8(EAX, [EA], F_MUL)

@inst imul_eb_reg op=F6/5 modrm=reg
    [SIDE] EAX := IMUL.8(EAX, @RM, F_MUL)

@inst imul_eb_mem op=F6/5 modrm=mem
    [SIDE] EAX := IMUL.8(EAX, [EA], F_MUL)

@inst div_eb_reg op=F6/6 modrm=reg
    [SIDE] EAX := DIV.8(EAX, @RM)

@inst div_eb_mem op=F6/6 modrm=mem
    [SIDE] EAX := DIV.8(EAX, [EA])

@inst idiv_eb_reg op=F6/7 modrm=reg
    [SIDE] EAX := IDIV.8(EAX, @RM)

@inst idiv_eb_mem op=F6/7 modrm=mem
    [SIDE] EAX := IDIV.8(EAX, [EA])

; 2-operand and 3-operand IMUL (IMM=1 -> single GPR destination, 1 uop!)
@inst imul_gv_ev_reg op=0FAF modrm=reg
    [SIDE] @REG := IMUL.OPSZ(@REG, @RM, F_MUL, IMM=1)

@inst imul_gv_ev_mem op=0FAF modrm=mem
    [SIDE] @REG := IMUL.OPSZ(@REG, [EA], F_MUL, IMM=1)

@inst imul_gv_ev_iv_reg op=69 modrm=reg imm=W
    [SIDE] @REG := IMUL.OPSZ(@RM, M_IMM, F_MUL, IMM=1)

@inst imul_gv_ev_iv_mem op=69 modrm=mem imm=W
    [SIDE] @REG := IMUL.OPSZ([EA], M_IMM, F_MUL, IMM=1)

@inst imul_gv_ev_sib_reg op=6B modrm=reg imm=s8
    [SIDE] @REG := IMUL.OPSZ(@RM, M_IMM, F_MUL, IMM=1)

@inst imul_gv_ev_sib_mem op=6B modrm=mem imm=s8
    [SIDE] @REG := IMUL.OPSZ([EA], M_IMM, F_MUL, IMM=1)

@inst mul_ev_reg  op=F7/4 modrm=reg -> ms_mul_ev_reg
@inst mul_ev_mem  op=F7/4 modrm=mem -> ms_mul_ev_mem
@inst imul_ev_reg op=F7/5 modrm=reg -> ms_imul_ev_reg
@inst imul_ev_mem op=F7/5 modrm=mem -> ms_imul_ev_mem
@inst div_ev_reg  op=F7/6 modrm=reg -> ms_div_ev_reg
@inst div_ev_mem  op=F7/6 modrm=mem -> ms_div_ev_mem
@inst idiv_ev_reg op=F7/7 modrm=reg -> ms_idiv_ev_reg
@inst idiv_ev_mem op=F7/7 modrm=mem -> ms_idiv_ev_mem

; --- MSROM Routines ---
ms_bt_mem:
    TMPA := BT_EA.OPSZ(@REG)
    [EOM] BT.OPSZ([TMPA], @REG, F_BIT)

ms_bts_mem:
    TMPA := BT_EA.OPSZ(@REG)
    [EOM] [TMPA] := BTS.OPSZ([TMPA], @REG, F_BIT)

ms_btr_mem:
    TMPA := BT_EA.OPSZ(@REG)
    [EOM] [TMPA] := BTR.OPSZ([TMPA], @REG, F_BIT)

ms_btc_mem:
    TMPA := BT_EA.OPSZ(@REG)
    [EOM] [TMPA] := BTC.OPSZ([TMPA], @REG, F_BIT)

ms_mul_ev_reg:
    [SIDE] EAX := MUL.OPSZ(EAX, @RM, F_MUL)
    [EOM] EDX := MOV.OPSZ(T0)

ms_mul_ev_mem:
    [SIDE] EAX := MUL.OPSZ(EAX, [EA], F_MUL)
    [EOM] EDX := MOV.OPSZ(T0)

ms_imul_ev_reg:
    [SIDE] EAX := IMUL.OPSZ(EAX, @RM, F_MUL)
    [EOM] EDX := MOV.OPSZ(T0)

ms_imul_ev_mem:
    [SIDE] EAX := IMUL.OPSZ(EAX, [EA], F_MUL)
    [EOM] EDX := MOV.OPSZ(T0)

ms_div_ev_reg:
    T1 := MOV.OPSZ(@RM)
    [SIDE] EAX := DIV.OPSZ(EAX, EDX)
    [EOM] EDX := MOV.OPSZ(T0)

ms_div_ev_mem:
    T1 := MOV.OPSZ([EA])
    [SIDE] EAX := DIV.OPSZ(EAX, EDX)
    [EOM] EDX := MOV.OPSZ(T0)

ms_idiv_ev_reg:
    T1 := MOV.OPSZ(@RM)
    [SIDE] EAX := IDIV.OPSZ(EAX, EDX)
    [EOM] EDX := MOV.OPSZ(T0)

ms_idiv_ev_mem:
    T1 := MOV.OPSZ([EA])
    [SIDE] EAX := IDIV.OPSZ(EAX, EDX)
    [EOM] EDX := MOV.OPSZ(T0)
