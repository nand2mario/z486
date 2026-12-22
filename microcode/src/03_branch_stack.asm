; =============================================================================
; 03_branch_stack.asm — Near Branches, Loops, Stack Push/Pop, PUSHA/POPA, ENTER/LEAVE
; =============================================================================

; --- Near Branches & Calls ---
@inst jcc_rel8 op=70..7F imm=s8
    JCC_REL.OPSZ(M_NEXT_IP, M_IMM, CC=MAR_CC)

@inst jcc_relv op=0F80..0F8F imm=W
    JCC_REL.OPSZ(M_NEXT_IP, M_IMM, CC=MAR_CC)

@inst jmp_rel8 op=EB imm=s8
    JMP_REL.OPSZ(M_NEXT_IP, M_IMM)

@inst jmp_relv op=E9 imm=W
    JMP_REL.OPSZ(M_NEXT_IP, M_IMM)

@inst jmp_ev_reg op=FF/4 modrm=reg
    JMP_NEAR_ABS.OPSZ(@RM)

@inst jmp_ev_mem op=FF/4 modrm=mem
    JMP_NEAR_ABS.OPSZ([EA])

@inst call_relv op=E8 imm=W
    CALL_REL.OPSZ(M_NEXT_IP, M_IMM)

@inst call_ev_reg op=FF/2 modrm=reg
    [SS:STACK] := CALL_NEAR_ABS.OPSZ(@RM, M_NEXT_IP, IMM=1)

@inst call_ev_mem op=FF/2 modrm=mem
    CALL_NEAR_ABS.OPSZ([EA], M_NEXT_IP, SEC_PUSH)

@inst ret_near op=C3
    RET_NEAR.OPSZ()

@inst ret_near_imm op=C2 imm=16
    RET_NEAR.OPSZ(M_IMM, SEC_ESP_ADD_IMM)

; --- LOOP / LOOPE / LOOPNE / JCXZ ---
@inst loopne_e0 op=E0 imm=s8
    ECX := LOOP.OPSZ(M_NEXT_IP, M_IMM, LOOP_NZ)

@inst loope_e1 op=E1 imm=s8
    ECX := LOOP.OPSZ(M_NEXT_IP, M_IMM, LOOP_Z)

@inst loop_e2 op=E2 imm=s8
    ECX := LOOP.OPSZ(M_NEXT_IP, M_IMM, LOOP_PLAIN)

@inst jcxz_e3 op=E3 imm=s8
    LOOP.OPSZ(M_NEXT_IP, M_IMM, LOOP_JCXZ)

; --- PUSH / POP ---
@inst push_rv op=50..57
    PUSH.OPSZ(@OPREG)

@inst push_iv op=68 imm=W
    PUSH.OPSZ(M_IMM)

@inst push_sib op=6A imm=s8
    PUSH.OPSZ(M_IMM)

@inst push_ev_reg op=FF/6 modrm=reg
    PUSH.OPSZ(@RM)

@inst push_ev_mem op=FF/6 modrm=mem
    PUSH.OPSZ([EA])

@inst push_sreg op=06,0E,16,1E,0FA0,0FA8
    PUSH.OPSZ(@SREG)

@inst pop_rv op=58..5F
    @OPREG := POP.OPSZ()

@inst pop_ev_reg op=8F/0 modrm=reg
    @RM := POP.OPSZ()

@inst pop_ev_mem op=8F/0 modrm=mem
    POP.OPSZ(SEC_ST_EDI)

; --- LEAVE (1 uop) & ENTER / PUSHA / POPA / PUSHF / POPF ---
@inst leave_c9 op=C9
    EBP := LEAVE.OPSZ()

@inst enter_c8 op=C8 imm=16_8 -> ms_enter
@inst pusha_60 op=60 -> ms_pusha
@inst popa_61  op=61 -> ms_popa
@inst pushf_9c op=9C -> ms_pushf
@inst popf_9d  op=9D -> ms_popf

; =============================================================================
; MSROM Stack & Frame Routines
; =============================================================================

; (POP [mem] is now a 1-uop direct instruction using MEM_POP + SEC_ST_EA)

; PUSHA / PUSHAD: pre-probe top slot & write bottom slot first for two-page fault safety
ms_pusha:
    T0 := MOV.SASZ(ESP)
    TMPA := SUB.SASZ(T0, M_OPSZ)
    PROBE_W.OPSZ([SS:TMPA])
    T0 := ADD.32(M_OPSZ, M_OPSZ)
    T0 := ADD.32(T0, T0)
    T0 := ADD.32(T0, T0)
    TMPA := SUB.SASZ(ESP, T0)
    T2 := MOV.SASZ(TMPA)
    [SS:TMPA] := MOV.OPSZ(EDI, SEC_TMPA_STEP)
    [SS:TMPA] := MOV.OPSZ(ESI, SEC_TMPA_STEP)
    [SS:TMPA] := MOV.OPSZ(EBP, SEC_TMPA_STEP)
    [SS:TMPA] := MOV.OPSZ(ESP, SEC_TMPA_STEP)
    [SS:TMPA] := MOV.OPSZ(EBX, SEC_TMPA_STEP)
    [SS:TMPA] := MOV.OPSZ(EDX, SEC_TMPA_STEP)
    [SS:TMPA] := MOV.OPSZ(ECX, SEC_TMPA_STEP)
    [SS:TMPA] := MOV.OPSZ(EAX)
    [EOM] ESP := MOV.SASZ(T2)

; POPA / POPAD: read top slot (EAX -> T0) and bottom slot (EDI) first so any fault
; fires before architectural GPRs change; popped ESP slot is discarded on 486.
ms_popa:
    T0 := ADD.32(M_OPSZ, M_OPSZ)
    T0 := ADD.32(T0, T0)
    T0 := ADD.32(T0, T0)
    T0 := SUB.32(T0, M_OPSZ)
    TMPA := ADD.SASZ(ESP, T0)
    T0 := MOV.OPSZ([SS:TMPA])
    TMPA := MOV.SASZ(ESP)
    EDI := MOV.OPSZ([SS:TMPA], SEC_TMPA_STEP)
    ESI := MOV.OPSZ([SS:TMPA], SEC_TMPA_STEP)
    EBP := MOV.OPSZ([SS:TMPA], SEC_TMPA_STEP)
    EAX := MOV.OPSZ([SS:TMPA], SEC_TMPA_STEP)
    EBX := MOV.OPSZ([SS:TMPA], SEC_TMPA_STEP)
    EDX := MOV.OPSZ([SS:TMPA], SEC_TMPA_STEP)
    ECX := MOV.OPSZ([SS:TMPA], SEC_TMPA_STEP)
    EAX := MOV.OPSZ(T0)
    [EOM] ESP := ADD.SASZ(TMPA, M_OPSZ)

; ENTER imm16, imm8 (M_IMM = alloc16, M_IMM2 = level8)
ms_enter:
    T0 := AND.32(M_IMM2, #31)
    PUSH.OPSZ(EBP)
    T2 := MOV.32(ESP) -> JCC.T0_Z(ms_enter_alloc)
    T1 := MOV.SASZ(EBP)
    T0 := SUB.32(T0, #1) -> JCC.T0_Z(ms_enter_push_fp)
ms_enter_loop:
    T1 := SUB.SASZ(T1, M_OPSZ)
    TMPA := MOV.SASZ(T1)
    T3 := MOV.OPSZ([SS:TMPA], SEC_PUSH)
    T0 := SUB.32(T0, #1) -> JCC.T0_NZ(ms_enter_loop)
ms_enter_push_fp:
    PUSH.OPSZ(T2)
ms_enter_alloc:
    TMPA := SUB.SASZ(ESP, M_IMM)
    PROBE_W.8([SS:TMPA])
    ESP := MOV.SASZ(TMPA)
    [EOM] EBP := MOV.OPSZ(T2)

ms_pushf:
    T0 := FLAGS_CTL.OPSZ(FCTL_PUSHF_BUILD)
    [EOM] PUSH.OPSZ(T0)

ms_popf:
    T0 := POP.OPSZ()
    [EOM] FLAGS_CTL.OPSZ(T0, FCTL_POPF_COMMIT)
