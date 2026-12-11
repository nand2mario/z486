; =============================================================================
; 04_strings_io.asm — String Primitives, REP Streaming Loops, XLAT, Port I/O
; =============================================================================

.entry REP_INS   ms_rep_ins
.entry REP_OUTS  ms_rep_outs
.entry REP_MOVS  ms_rep_movs
.entry REP_CMPS  ms_rep_cmps
.entry REP_STOS  ms_rep_stos
.entry REP_LODS  ms_rep_lods
.entry REP_SCAS  ms_rep_scas

; --- Single-Element String Instructions ---
@inst movsb op=A4 [REP_ID=3]
    MOV.8([ESI], SEC_ST_EDI)

@inst movsv op=A5 [REP_ID=3]
    MOV.OPSZ([ESI], SEC_ST_EDI)

@inst stosb op=AA [REP_ID=5]
    [ES:EDI] := MOV.8(EAX)

@inst stosv op=AB [REP_ID=5]
    [ES:EDI] := MOV.OPSZ(EAX)

@inst lodsb op=AC [REP_ID=6]
    EAX := MOV.8([ESI])

@inst lodsv op=AD [REP_ID=6]
    EAX := MOV.OPSZ([ESI])

@inst scasb op=AE [REP_ID=7]
    CMP.8(EAX, [ES:EDI], F_ARITH)

@inst scasv op=AF [REP_ID=7]
    CMP.OPSZ(EAX, [ES:EDI], F_ARITH)

@inst cmpsb op=A6 [REP_ID=4] -> ms_cmpsb
@inst cmpsv op=A7 [REP_ID=4] -> ms_cmpsv

@inst xlat_d7 op=D7
    EAX := MOV.8([EBX_AL])

; --- Port I/O ---
@inst in_al_ib   op=E4 imm=8 rm=ms_in_al_ib_rm   pm=ms_in_al_ib_pm   vm=ms_in_al_ib_pm
@inst in_eax_ib  op=E5 imm=8 rm=ms_in_eax_ib_rm  pm=ms_in_eax_ib_pm  vm=ms_in_eax_ib_pm
@inst out_ib_al  op=E6 imm=8 rm=ms_out_ib_al_rm  pm=ms_out_ib_al_pm  vm=ms_out_ib_al_pm
@inst out_ib_eax op=E7 imm=8 rm=ms_out_ib_eax_rm pm=ms_out_ib_eax_pm vm=ms_out_ib_eax_pm

@inst in_al_dx   op=EC rm=ms_in_al_dx_rm   pm=ms_in_al_dx_pm   vm=ms_in_al_dx_pm
@inst in_eax_dx  op=ED rm=ms_in_eax_dx_rm  pm=ms_in_eax_dx_pm  vm=ms_in_eax_dx_pm
@inst out_dx_al  op=EE rm=ms_out_dx_al_rm  pm=ms_out_dx_al_pm  vm=ms_out_dx_al_pm
@inst out_dx_eax op=EF rm=ms_out_dx_eax_rm pm=ms_out_dx_eax_pm vm=ms_out_dx_eax_pm

@inst insb_6c  op=6C [REP_ID=1] rm=ms_insb_rm  pm=ms_insb_pm  vm=ms_insb_pm
@inst insv_6d  op=6D [REP_ID=1] rm=ms_insv_rm  pm=ms_insv_pm  vm=ms_insv_pm
@inst outsb_6e op=6E [REP_ID=2] rm=ms_outsb_rm pm=ms_outsb_pm vm=ms_outsb_pm
@inst outsv_6f op=6F [REP_ID=2] rm=ms_outsv_rm pm=ms_outsv_pm vm=ms_outsv_pm

; =============================================================================
; MSROM String & Port I/O Routines
; =============================================================================

ms_cmpsb:
    TMPA := MOV.ASZ(ESI)
    T0 := MOV.8([TMPA])
    CMP.8(T0, [ES:EDI], F_ARITH)
    [EOM] ESI := ADD.ASZ(ESI, M_STRIDE)

ms_cmpsv:
    TMPA := MOV.ASZ(ESI)
    T0 := MOV.OPSZ([TMPA])
    CMP.OPSZ(T0, [ES:EDI], F_ARITH)
    [EOM] ESI := ADD.ASZ(ESI, M_STRIDE)

ms_in_al_ib_pm:
    SYS_OP.8(M_IMM, SYS_IO_PERM_CHK)
ms_in_al_ib_rm:
    [EOM] EAX := IN.8(M_IMM)

ms_in_eax_ib_pm:
    SYS_OP.OPSZ(M_IMM, SYS_IO_PERM_CHK)
ms_in_eax_ib_rm:
    [EOM] EAX := IN.OPSZ(M_IMM)

ms_out_ib_al_pm:
    SYS_OP.8(M_IMM, SYS_IO_PERM_CHK)
ms_out_ib_al_rm:
    [EOM] OUT.8(M_IMM, EAX)

ms_out_ib_eax_pm:
    SYS_OP.OPSZ(M_IMM, SYS_IO_PERM_CHK)
ms_out_ib_eax_rm:
    [EOM] OUT.OPSZ(M_IMM, EAX)

ms_in_al_dx_pm:
    SYS_OP.8(EDX, SYS_IO_PERM_CHK)
ms_in_al_dx_rm:
    [EOM] EAX := IN.8(EDX)

ms_in_eax_dx_pm:
    SYS_OP.OPSZ(EDX, SYS_IO_PERM_CHK)
ms_in_eax_dx_rm:
    [EOM] EAX := IN.OPSZ(EDX)

ms_out_dx_al_pm:
    SYS_OP.8(EDX, SYS_IO_PERM_CHK)
ms_out_dx_al_rm:
    [EOM] OUT.8(EDX, EAX)

ms_out_dx_eax_pm:
    SYS_OP.OPSZ(EDX, SYS_IO_PERM_CHK)
ms_out_dx_eax_rm:
    [EOM] OUT.OPSZ(EDX, EAX)

ms_insb_pm:
    SYS_OP.8(EDX, SYS_IO_PERM_CHK)
ms_insb_rm:
    TMPA := MOV.ASZ(EDI)
    PROBE_W.8([ES:TMPA])
    T0 := IN.8(EDX)
    [EOM] [ES:EDI] := MOV.8(T0)

ms_insv_pm:
    SYS_OP.OPSZ(EDX, SYS_IO_PERM_CHK)
ms_insv_rm:
    TMPA := MOV.ASZ(EDI)
    PROBE_W.OPSZ([ES:TMPA])
    T0 := IN.OPSZ(EDX)
    [EOM] [ES:EDI] := MOV.OPSZ(T0)

ms_outsb_pm:
    SYS_OP.8(EDX, SYS_IO_PERM_CHK)
ms_outsb_rm:
    T0 := MOV.8([ESI])
    [EOM] OUT.8(EDX, T0)

ms_outsv_pm:
    SYS_OP.OPSZ(EDX, SYS_IO_PERM_CHK)
ms_outsv_rm:
    T0 := MOV.OPSZ([ESI])
    [EOM] OUT.OPSZ(EDX, T0)

; =============================================================================
; REP / REPE / REPNE Loops
; =============================================================================

ms_rep_done:
    [EOM] NOP()

ms_rep_yield_irq:
    [EOM] JMP_NEAR_ABS.32(M_MACRO_IP)

ms_rep_movs:
    U_JCC.ECX_NZ(ms_rep_movs_loop)
    [EOM] NOP()
ms_rep_movs_loop:
    MOV.MAR([ESI], SEC_ST_EDI) -> JCC.REP_CONT(ms_rep_movs_loop)
    U_JCC.ECX_Z(ms_rep_done)
    .goto ms_rep_yield_irq

ms_rep_stos:
    U_JCC.ECX_NZ(ms_rep_stos_loop)
    [EOM] NOP()
ms_rep_stos_loop:
    [ES:EDI] := MOV.MAR(EAX, SEC_DEC_ECX) -> JCC.REP_CONT(ms_rep_stos_loop)
    U_JCC.ECX_Z(ms_rep_done)
    .goto ms_rep_yield_irq

ms_rep_lods:
    U_JCC.ECX_NZ(ms_rep_lods_loop)
    [EOM] NOP()
ms_rep_lods_loop:
    EAX := MOV.MAR([ESI], SEC_DEC_ECX) -> JCC.REP_CONT(ms_rep_lods_loop)
    U_JCC.ECX_Z(ms_rep_done)
    .goto ms_rep_yield_irq

ms_rep_cmps:
    U_JCC.ECX_NZ(ms_rep_cmps_loop)
    [EOM] NOP()
ms_rep_cmps_loop:
    TMPA := MOV.ASZ(ESI)
    T0 := MOV.MAR([TMPA])
    CMP.MAR(T0, [ES:EDI], F_ARITH, SEC_DEC_ECX)
    ESI := ADD.ASZ(ESI, M_STRIDE) -> JCC.REP_STOP(ms_rep_done)
    U_JCC.IRQ_PEND(ms_rep_yield_irq)
    .goto ms_rep_cmps_loop

ms_rep_scas:
    U_JCC.ECX_NZ(ms_rep_scas_loop)
    [EOM] NOP()
ms_rep_scas_loop:
    CMP.MAR(EAX, [ES:EDI], F_ARITH, SEC_DEC_ECX) -> JCC.REP_STOP(ms_rep_done)
    U_JCC.IRQ_PEND(ms_rep_yield_irq)
    .goto ms_rep_scas_loop

ms_rep_ins:
    U_JCC.ECX_Z(ms_rep_done)
    U_JCC.RM(ms_rep_ins_loop)
    SYS_OP.MAR(EDX, SYS_IO_PERM_CHK)
ms_rep_ins_loop:
    TMPA := MOV.ASZ(EDI)
    PROBE_W.MAR([ES:TMPA])
    T0 := IN.MAR(EDX)
    [ES:EDI] := MOV.MAR(T0)
    ECX := DEC.ASZ(ECX) -> JCC.ECX_Z(ms_rep_done)
    U_JCC.IRQ_PEND(ms_rep_yield_irq)
    .goto ms_rep_ins_loop

ms_rep_outs:
    U_JCC.ECX_Z(ms_rep_done)
    U_JCC.RM(ms_rep_outs_loop)
    SYS_OP.MAR(EDX, SYS_IO_PERM_CHK)
ms_rep_outs_loop:
    T0 := MOV.MAR([ESI])
    OUT.MAR(EDX, T0)
    ECX := DEC.ASZ(ECX) -> JCC.ECX_Z(ms_rep_done)
    U_JCC.IRQ_PEND(ms_rep_yield_irq)
    .goto ms_rep_outs_loop
