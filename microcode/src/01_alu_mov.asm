; =============================================================================
; 01_alu_mov.asm — Integer ALU, MOV, XCHG, XADD, CMPXCHG, Extend, BCD & BOUND
; =============================================================================

; --- ADD / OR / ADC / SBB / AND / SUB / XOR (00..35) ---
@inst alu_eb_gb_reg op=00,08,10,18,20,28,30 modrm=reg
    @RM := MAR_ALU.8(@RM, @REG, F_ARITH)

@inst alu_eb_gb_mem op=00,08,10,18,20,28,30 modrm=mem [LOCK_OK]
    [EA] := MAR_ALU.8([EA], @REG, F_ARITH)

@inst alu_ev_gv_reg op=01,09,11,19,21,29,31 modrm=reg
    @RM := MAR_ALU.OPSZ(@RM, @REG, F_ARITH)

@inst alu_ev_gv_mem op=01,09,11,19,21,29,31 modrm=mem [LOCK_OK]
    [EA] := MAR_ALU.OPSZ([EA], @REG, F_ARITH)

@inst alu_gb_eb_reg op=02,0A,12,1A,22,2A,32 modrm=reg
    @REG := MAR_ALU.8(@REG, @RM, F_ARITH)

@inst alu_gb_eb_mem op=02,0A,12,1A,22,2A,32 modrm=mem
    @REG := MAR_ALU.8(@REG, [EA], F_ARITH)

@inst alu_gv_ev_reg op=03,0B,13,1B,23,2B,33 modrm=reg
    @REG := MAR_ALU.OPSZ(@REG, @RM, F_ARITH)

@inst alu_gv_ev_mem op=03,0B,13,1B,23,2B,33 modrm=mem
    @REG := MAR_ALU.OPSZ(@REG, [EA], F_ARITH)

@inst alu_al_ib op=04,0C,14,1C,24,2C,34 imm=8
    EAX := MAR_ALU.8(EAX, M_IMM, F_ARITH)

@inst alu_eax_iv op=05,0D,15,1D,25,2D,35 imm=W
    EAX := MAR_ALU.OPSZ(EAX, M_IMM, F_ARITH)

; --- CMP (38..3D) ---
@inst cmp_eb_gb_reg op=38 modrm=reg
    CMP.8(@RM, @REG, F_ARITH)

@inst cmp_eb_gb_mem op=38 modrm=mem
    CMP.8([EA], @REG, F_ARITH)

@inst cmp_ev_gv_reg op=39 modrm=reg
    CMP.OPSZ(@RM, @REG, F_ARITH)

@inst cmp_ev_gv_mem op=39 modrm=mem
    CMP.OPSZ([EA], @REG, F_ARITH)

@inst cmp_gb_eb_reg op=3A modrm=reg
    CMP.8(@REG, @RM, F_ARITH)

@inst cmp_gb_eb_mem op=3A modrm=mem
    CMP.8(@REG, [EA], F_ARITH)

@inst cmp_gv_ev_reg op=3B modrm=reg
    CMP.OPSZ(@REG, @RM, F_ARITH)

@inst cmp_gv_ev_mem op=3B modrm=mem
    CMP.OPSZ(@REG, [EA], F_ARITH)

@inst cmp_al_ib op=3C imm=8
    CMP.8(EAX, M_IMM, F_ARITH)

@inst cmp_eax_iv op=3D imm=W
    CMP.OPSZ(EAX, M_IMM, F_ARITH)

; --- GRP1 (80, 81, 82, 83) ---
@inst grp1_eb_ib_reg op=80/0..6,82/0..6 modrm=reg imm=8
    @RM := MAR_ALU.8(@RM, M_IMM, F_ARITH)

@inst grp1_eb_ib_mem op=80/0..6,82/0..6 modrm=mem imm=8 [LOCK_OK]
    [EA] := MAR_ALU.8([EA], M_IMM, F_ARITH)

@inst grp1_cmp_eb_ib_reg op=80/7,82/7 modrm=reg imm=8
    CMP.8(@RM, M_IMM, F_ARITH)

@inst grp1_cmp_eb_ib_mem op=80/7,82/7 modrm=mem imm=8
    CMP.8([EA], M_IMM, F_ARITH)

@inst grp1_ev_iv_reg op=81/0..6 modrm=reg imm=W
    @RM := MAR_ALU.OPSZ(@RM, M_IMM, F_ARITH)

@inst grp1_ev_iv_mem op=81/0..6 modrm=mem imm=W [LOCK_OK]
    [EA] := MAR_ALU.OPSZ([EA], M_IMM, F_ARITH)

@inst grp1_cmp_ev_iv_reg op=81/7 modrm=reg imm=W
    CMP.OPSZ(@RM, M_IMM, F_ARITH)

@inst grp1_cmp_ev_iv_mem op=81/7 modrm=mem imm=W
    CMP.OPSZ([EA], M_IMM, F_ARITH)

@inst grp1_ev_sib_reg op=83/0..6 modrm=reg imm=s8
    @RM := MAR_ALU.OPSZ(@RM, M_IMM, F_ARITH)

@inst grp1_ev_sib_mem op=83/0..6 modrm=mem imm=s8 [LOCK_OK]
    [EA] := MAR_ALU.OPSZ([EA], M_IMM, F_ARITH)

@inst grp1_cmp_ev_sib_reg op=83/7 modrm=reg imm=s8
    CMP.OPSZ(@RM, M_IMM, F_ARITH)

@inst grp1_cmp_ev_sib_mem op=83/7 modrm=mem imm=s8
    CMP.OPSZ([EA], M_IMM, F_ARITH)

; --- TEST (84, 85, A8, A9, F6/0..1, F7/0..1) ---
@inst test_eb_gb_reg op=84 modrm=reg
    TEST.8(@RM, @REG, F_LOGIC)

@inst test_eb_gb_mem op=84 modrm=mem
    TEST.8([EA], @REG, F_LOGIC)

@inst test_ev_gv_reg op=85 modrm=reg
    TEST.OPSZ(@RM, @REG, F_LOGIC)

@inst test_ev_gv_mem op=85 modrm=mem
    TEST.OPSZ([EA], @REG, F_LOGIC)

@inst test_al_ib op=A8 imm=8
    TEST.8(EAX, M_IMM, F_LOGIC)

@inst test_eax_iv op=A9 imm=W
    TEST.OPSZ(EAX, M_IMM, F_LOGIC)

@inst test_f6_ib_reg op=F6/0..1 modrm=reg imm=8
    TEST.8(@RM, M_IMM, F_LOGIC)

@inst test_f6_ib_mem op=F6/0..1 modrm=mem imm=8
    TEST.8([EA], M_IMM, F_LOGIC)

@inst test_f7_iv_reg op=F7/0..1 modrm=reg imm=W
    TEST.OPSZ(@RM, M_IMM, F_LOGIC)

@inst test_f7_iv_mem op=F7/0..1 modrm=mem imm=W
    TEST.OPSZ([EA], M_IMM, F_LOGIC)

; --- INC / DEC / NOT / NEG ---
@inst inc_rv op=40..47
    @OPREG := INC.OPSZ(@OPREG, F_INCDEC)

@inst dec_rv op=48..4F
    @OPREG := DEC.OPSZ(@OPREG, F_INCDEC)

@inst inc_eb_reg op=FE/0 modrm=reg
    @RM := INC.8(@RM, F_INCDEC)

@inst inc_eb_mem op=FE/0 modrm=mem [LOCK_OK]
    [EA] := INC.8([EA], F_INCDEC)

@inst dec_eb_reg op=FE/1 modrm=reg
    @RM := DEC.8(@RM, F_INCDEC)

@inst dec_eb_mem op=FE/1 modrm=mem [LOCK_OK]
    [EA] := DEC.8([EA], F_INCDEC)

@inst inc_ev_reg op=FF/0 modrm=reg
    @RM := INC.OPSZ(@RM, F_INCDEC)

@inst inc_ev_mem op=FF/0 modrm=mem [LOCK_OK]
    [EA] := INC.OPSZ([EA], F_INCDEC)

@inst dec_ev_reg op=FF/1 modrm=reg
    @RM := DEC.OPSZ(@RM, F_INCDEC)

@inst dec_ev_mem op=FF/1 modrm=mem [LOCK_OK]
    [EA] := DEC.OPSZ([EA], F_INCDEC)

@inst not_eb_reg op=F6/2 modrm=reg
    @RM := NOT.8(@RM)

@inst not_eb_mem op=F6/2 modrm=mem [LOCK_OK]
    [EA] := NOT.8([EA])

@inst neg_eb_reg op=F6/3 modrm=reg
    @RM := NEG.8(@RM, F_ARITH)

@inst neg_eb_mem op=F6/3 modrm=mem [LOCK_OK]
    [EA] := NEG.8([EA], F_ARITH)

@inst not_ev_reg op=F7/2 modrm=reg
    @RM := NOT.OPSZ(@RM)

@inst not_ev_mem op=F7/2 modrm=mem [LOCK_OK]
    [EA] := NOT.OPSZ([EA])

@inst neg_ev_reg op=F7/3 modrm=reg
    @RM := NEG.OPSZ(@RM, F_ARITH)

@inst neg_ev_mem op=F7/3 modrm=mem [LOCK_OK]
    [EA] := NEG.OPSZ([EA], F_ARITH)

; --- MOV / LEA / NOP / XCHG ---
@inst mov_eb_gb_reg op=88 modrm=reg
    @RM := MOV.8(@REG)

@inst mov_eb_gb_mem op=88 modrm=mem
    [EA] := MOV.8(@REG)

@inst mov_ev_gv_reg op=89 modrm=reg
    @RM := MOV.OPSZ(@REG)

@inst mov_ev_gv_mem op=89 modrm=mem
    [EA] := MOV.OPSZ(@REG)

@inst mov_gb_eb_reg op=8A modrm=reg
    @REG := MOV.8(@RM)

@inst mov_gb_eb_mem op=8A modrm=mem
    @REG := MOV.8([EA])

@inst mov_gv_ev_reg op=8B modrm=reg
    @REG := MOV.OPSZ(@RM)

@inst mov_gv_ev_mem op=8B modrm=mem
    @REG := MOV.OPSZ([EA])

@inst lea_gv_m op=8D modrm=mem
    [D2] @REG := LEA.OPSZ()

@inst nop_90 op=90
    NOP()

@inst xchg_eax_rv op=91..97
    EAX := MOV.OPSZ(@OPREG, SEC_XCHG_REG)

@inst xchg_eb_gb_reg op=86 modrm=reg
    @RM := MOV.8(@REG, SEC_XCHG_REG)

@inst xchg_eb_gb_mem op=86 modrm=mem [LOCK_OK]
    [EA] := MOV.8([EA], @REG, SEC_XCHG_REG)

@inst xchg_ev_gv_reg op=87 modrm=reg
    @RM := MOV.OPSZ(@REG, SEC_XCHG_REG)

@inst xchg_ev_gv_mem op=87 modrm=mem [LOCK_OK]
    [EA] := MOV.OPSZ([EA], @REG, SEC_XCHG_REG)

@inst mov_al_moffs op=A0 imm=A
    EAX := MOV.8([EA])

@inst mov_eax_moffs op=A1 imm=A
    EAX := MOV.OPSZ([EA])

@inst mov_moffs_al op=A2 imm=A
    [EA] := MOV.8(EAX)

@inst mov_moffs_eax op=A3 imm=A
    [EA] := MOV.OPSZ(EAX)

@inst mov_rb_ib op=B0..B7 imm=8
    [D2] @OPREG := MOV.8(M_IMM)

@inst mov_rv_iv op=B8..BF imm=W
    [D2] @OPREG := MOV.OPSZ(M_IMM)

@inst mov_eb_ib_reg op=C6/0 modrm=reg imm=8
    @RM := MOV.8(M_IMM)

@inst mov_eb_ib_mem op=C6/0 modrm=mem imm=8
    [EA] := MOV.8(M_IMM)

@inst mov_ev_iv_reg op=C7/0 modrm=reg imm=W
    @RM := MOV.OPSZ(M_IMM)

@inst mov_ev_iv_mem op=C7/0 modrm=mem imm=W
    [EA] := MOV.OPSZ(M_IMM)

; --- Extensions, BSWAP, SETcc, BCD, SALC ---
@inst cbw_cwde op=98
    EAX := CBW_CWDE.OPSZ(EAX)

@inst cwd_cdq op=99
    EDX := CWD_CDQ.OPSZ(EAX)

@inst movzx_gv_eb_reg op=0FB6 modrm=reg
    @REG := MOVZX8.OPSZ(@RM)

@inst movzx_gv_eb_mem op=0FB6 modrm=mem
    @REG := LOAD_ZEXT8.OPSZ([EA])

@inst movzx_gv_ew_reg op=0FB7 modrm=reg
    @REG := MOVZX16.OPSZ(@RM)

@inst movzx_gv_ew_mem op=0FB7 modrm=mem
    @REG := LOAD_ZEXT16.OPSZ([EA])

@inst movsx_gv_eb_reg op=0FBE modrm=reg
    @REG := MOVSX8.OPSZ(@RM)

@inst movsx_gv_eb_mem op=0FBE modrm=mem
    @REG := LOAD_SEXT8.OPSZ([EA])

@inst movsx_gv_ew_reg op=0FBF modrm=reg
    @REG := MOVSX16.OPSZ(@RM)

@inst movsx_gv_ew_mem op=0FBF modrm=mem
    @REG := LOAD_SEXT16.OPSZ([EA])

@inst bswap_r32 op=0FC8..0FCF
    @OPREG := BSWAP.32(@OPREG)

@inst setcc_eb_reg op=0F90..0F9F modrm=reg
    @RM := SETCC.8(CC=MAR_CC)

@inst setcc_eb_mem op=0F90..0F9F modrm=mem
    [EA] := SETCC.8(CC=MAR_CC)

@inst daa_27 op=27
    EAX := BCD.8(EAX, BCD_DAA)

@inst das_2F op=2F
    EAX := BCD.8(EAX, BCD_DAS)

@inst aaa_37 op=37
    EAX := BCD.16(EAX, BCD_AAA)

@inst aas_3F op=3F
    EAX := BCD.16(EAX, BCD_AAS)

@inst aam_D4 op=D4 imm=8
    EAX := BCD.16(EAX, M_IMM, BCD_AAM)

@inst aad_D5 op=D5 imm=8
    EAX := BCD.16(EAX, M_IMM, BCD_AAD)

@inst salc_D6 op=D6
    EAX := SBB.8(ZERO, ZERO, F_NONE)

; --- 486 XADD & CMPXCHG ---
@inst xadd_eb_gb_reg op=0FC0 modrm=reg
    @RM := XADD_ALU.8(@RM, @REG, SEC_XCHG_REG, F_ARITH)

@inst xadd_eb_gb_mem op=0FC0 modrm=mem [LOCK_OK]
    [EA] := XADD_ALU.8([EA], @REG, SEC_XCHG_REG, F_ARITH)

@inst xadd_ev_gv_reg op=0FC1 modrm=reg
    @RM := XADD_ALU.OPSZ(@RM, @REG, SEC_XCHG_REG, F_ARITH)

@inst xadd_ev_gv_mem op=0FC1 modrm=mem [LOCK_OK]
    [EA] := XADD_ALU.OPSZ([EA], @REG, SEC_XCHG_REG, F_ARITH)

@inst cmpxchg_eb_gb_reg op=0FB0 modrm=reg
    @RM := CMPXCHG_STEP.8(@RM, @REG, F_SPECIAL)

@inst cmpxchg_eb_gb_mem op=0FB0 modrm=mem [LOCK_OK]
    [EA] := CMPXCHG_STEP.8([EA], @REG, F_SPECIAL)

@inst cmpxchg_ev_gv_reg op=0FB1 modrm=reg
    @RM := CMPXCHG_STEP.OPSZ(@RM, @REG, F_SPECIAL)

@inst cmpxchg_ev_gv_mem op=0FB1 modrm=mem [LOCK_OK]
    [EA] := CMPXCHG_STEP.OPSZ([EA], @REG, F_SPECIAL)

; --- BOUND Gv, Ma (62) ---
@inst bound_gv_ma op=62 modrm=mem -> ms_bound

ms_bound:
    TMPA := EA_CALC.ASZ()
    T0 := MOV.OPSZ([TMPA], SEC_TMPA_STEP)
    T1 := MOV.OPSZ([TMPA])
    [EOM] BOUND.OPSZ(@REG, T0)
