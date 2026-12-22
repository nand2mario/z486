; =============================================================================
; 07_sys_x87.asm — Control/Debug/Test Registers, Cache Control, WAIT & x87 FPU
; =============================================================================

; --- CLTS / INVD / WBINVD ---
@inst clts_0f06   op=0F06 [CPL0]
    SYS_OP(SYS_CLTS)

@inst invd_0f08   op=0F08 [CPL0]
    SYS_OP(SYS_INVD)

@inst wbinvd_0f09 op=0F09 [CPL0]
    SYS_OP(SYS_WBINVD)

; --- CPUID (0F A2, Intel486 SL-enhanced / DX2 / DX4) ---
@inst cpuid_0fa2  op=0FA2 -> ms_cpuid

; --- MOV CRn / DRn / TRn (mod[7:6] ignored on 386/486, always uses GPR @RM) ---
@inst mov_rd_cr op=0F20 modrm=both [CPL0]
    @RM := SYS_OP.32(SYS_MOV_FROM_CR)

@inst mov_rd_dr op=0F21 modrm=both [CPL0]
    @RM := SYS_OP.32(SYS_MOV_FROM_DR)

@inst mov_cr_rd op=0F22 modrm=both [CPL0]
    SYS_OP.32(@RM, SYS_MOV_TO_CR)

@inst mov_dr_rd op=0F23 modrm=both [CPL0]
    SYS_OP.32(@RM, SYS_MOV_TO_DR)

@inst mov_rd_tr op=0F24 modrm=both [CPL0]
    @RM := SYS_OP.32(SYS_MOV_FROM_TR)

@inst mov_tr_rd op=0F26 modrm=both [CPL0]
    SYS_OP.32(@RM, SYS_MOV_TO_TR)

; --- WAIT / FWAIT (9B) ---
@inst wait_9b op=9B
    SYS_OP(SYS_WAIT_FPU)

; --- x87 Register ESC Forms (mod=11 across D8..DF) ---
@inst esc_reg_d8_de op=D8/0..7,D9/0..7,DA/0..7,DB/0..7,DC/0..7,DD/0..7,DE/0..7 modrm=reg
    [X87] X87_DISPATCH(X87_CMD)

@inst esc_reg_df op=DF/0..3,DF/5..7 modrm=reg
    [X87] X87_DISPATCH(X87_CMD)

@inst esc_fnstsw_ax op=DF/4 modrm=reg
    [X87] EAX := X87_DISPATCH.16(X87_FNSTSW_AX)

; --- x87 Memory ESC Forms (1-uop m16/m32 loads & arithmetic!) ---
@inst esc_d8_mem   op=D8/0..7 modrm=mem
    [X87] X87_DISPATCH.32([EA], X87_CMD)

@inst esc_d9_fld32 op=D9/0 modrm=mem
    [X87] X87_DISPATCH.32([EA], X87_CMD)

@inst esc_d9_fst32   op=D9/2 modrm=mem
    [X87] [EA] := X87_DISPATCH.32(X87_ST32)

@inst esc_d9_fstp32  op=D9/3 modrm=mem
    [X87] [EA] := X87_DISPATCH.32(X87_ST32)

@inst esc_d9_fldenv  op=D9/4 modrm=mem -> ms_x87_env_load

@inst esc_d9_fldcw   op=D9/5 modrm=mem
    [X87] X87_DISPATCH.16([EA], X87_FLDCW)

@inst esc_d9_fnstenv op=D9/6 modrm=mem -> ms_x87_env_save

@inst esc_d9_fnstcw  op=D9/7 modrm=mem
    [X87] [EA] := X87_DISPATCH.16(X87_FNSTCW)

@inst esc_da_mem     op=DA/0..7 modrm=mem
    [X87] X87_DISPATCH.32([EA], X87_CMD)

@inst esc_db_fild32  op=DB/0 modrm=mem
    [X87] X87_DISPATCH.32([EA], X87_CMD)

@inst esc_db_fist32  op=DB/2 modrm=mem
    [X87] [EA] := X87_DISPATCH.32(X87_ST32)

@inst esc_db_fistp32 op=DB/3 modrm=mem
    [X87] [EA] := X87_DISPATCH.32(X87_ST32)

@inst esc_db_fld80   op=DB/5 modrm=mem -> ms_x87_m80
@inst esc_db_fstp80  op=DB/7 modrm=mem -> ms_x87_stp80

@inst esc_dc_mem     op=DC/0..7 modrm=mem -> ms_x87_m64

@inst esc_dd_fld64   op=DD/0 modrm=mem -> ms_x87_m64
@inst esc_dd_fst64   op=DD/2 modrm=mem -> ms_x87_st64
@inst esc_dd_fstp64  op=DD/3 modrm=mem -> ms_x87_stp64
@inst esc_dd_frstor  op=DD/4 modrm=mem -> ms_x87_env_load
@inst esc_dd_fnsave  op=DD/6 modrm=mem -> ms_x87_env_save

@inst esc_dd_fnstsw  op=DD/7 modrm=mem
    [X87] [EA] := X87_DISPATCH.16(X87_FNSTSW_MEM)

@inst esc_de_mem     op=DE/0..7 modrm=mem
    [X87] X87_DISPATCH.16([EA], X87_CMD)

@inst esc_df_fild16  op=DF/0 modrm=mem
    [X87] X87_DISPATCH.16([EA], X87_CMD)

@inst esc_df_fist16  op=DF/2 modrm=mem
    [X87] [EA] := X87_DISPATCH.16(X87_ST32)

@inst esc_df_fistp16 op=DF/3 modrm=mem
    [X87] [EA] := X87_DISPATCH.16(X87_ST32)

@inst esc_df_fbld80  op=DF/4 modrm=mem -> ms_x87_m80
@inst esc_df_fild64  op=DF/5 modrm=mem -> ms_x87_m64
@inst esc_df_fbstp80 op=DF/6 modrm=mem -> ms_x87_stp80
@inst esc_df_fistp64 op=DF/7 modrm=mem -> ms_x87_stp64

; =============================================================================
; MSROM Multi-Dword x87 Memory Transfer Routines
; =============================================================================

ms_x87_m64:
    SYS_OP(SYS_WAIT_FPU)
    TMPA := EA_CALC.ASZ()
    T0 := MOV.32([TMPA], SEC_TMPA_STEP)
    T1 := MOV.32([TMPA])
    [X87, EOM] X87_DISPATCH(T0, T1, X87_CMD)

ms_cpuid:
    T0  := MOV.32(EAX)
    EAX := SYS_OP.32(T0, SYS_CPUID_EAX)
    EBX := SYS_OP.32(T0, SYS_CPUID_EBX)
    ECX := SYS_OP.32(T0, SYS_CPUID_ECX)
    [EOM] EDX := SYS_OP.32(T0, SYS_CPUID_EDX)

ms_x87_m80:
    SYS_OP(SYS_WAIT_FPU)
    TMPA := EA_CALC.ASZ()
    T0 := MOV.32([TMPA], SEC_TMPA_STEP)
    T1 := MOV.32([TMPA], SEC_TMPA_STEP)
    T2 := MOV.16([TMPA])
    [X87, EOM] X87_DISPATCH(T0, T1, X87_CMD)

ms_x87_st16:
    [X87] X87_DISPATCH(X87_PREP_STORE) -> JCC.T0_NZ(ms_x87_st16_go)
    [EOM] NOP()
ms_x87_st16_go:
    [EOM] [EA] := MOV.16(T1)

ms_x87_stp16:
    [X87] X87_DISPATCH(X87_PREP_STORE) -> JCC.T0_NZ(ms_x87_stp16_go)
    [EOM] NOP()
ms_x87_stp16_go:
    [EA] := MOV.16(T1)
    [X87, EOM] X87_DISPATCH(X87_COMMIT_POP)

ms_x87_st32:
    [X87] X87_DISPATCH(X87_PREP_STORE) -> JCC.T0_NZ(ms_x87_st32_go)
    [EOM] NOP()
ms_x87_st32_go:
    [EOM] [EA] := MOV.32(T1)

ms_x87_stp32:
    [X87] X87_DISPATCH(X87_PREP_STORE) -> JCC.T0_NZ(ms_x87_stp32_go)
    [EOM] NOP()
ms_x87_stp32_go:
    [EA] := MOV.32(T1)
    [X87, EOM] X87_DISPATCH(X87_COMMIT_POP)

ms_x87_st64:
    [X87] X87_DISPATCH(X87_PREP_STORE) -> JCC.T0_Z(ms_x87_abort_st)
    TMPA := EA_CALC.ASZ()
    TMPA := ADD.ASZ(TMPA, #7)
    PROBE_W.8([TMPA])
    TMPA := EA_CALC.ASZ()
    [TMPA] := MOV.32(T1, SEC_TMPA_STEP)
    [EOM] [TMPA] := MOV.32(T2)

ms_x87_stp64:
    [X87] X87_DISPATCH(X87_PREP_STORE) -> JCC.T0_Z(ms_x87_abort_st)
    TMPA := EA_CALC.ASZ()
    TMPA := ADD.ASZ(TMPA, #7)
    PROBE_W.8([TMPA])
    TMPA := EA_CALC.ASZ()
    [TMPA] := MOV.32(T1, SEC_TMPA_STEP)
    [TMPA] := MOV.32(T2)
    [X87, EOM] X87_DISPATCH(X87_COMMIT_POP)

ms_x87_stp80:
    [X87] X87_DISPATCH(X87_PREP_STORE) -> JCC.T0_Z(ms_x87_abort_st)
    TMPA := EA_CALC.ASZ()
    TMPA := ADD.ASZ(TMPA, #9)
    PROBE_W.8([TMPA])
    TMPA := EA_CALC.ASZ()
    [TMPA] := MOV.32(T1, SEC_TMPA_STEP)
    [TMPA] := MOV.32(T2, SEC_TMPA_STEP)
    [TMPA] := MOV.16(T3)
    [X87, EOM] X87_DISPATCH(X87_COMMIT_POP)

ms_x87_abort_st:
    [EOM] NOP()

ms_x87_env_save:
    TMPA := EA_CALC.ASZ()
    [X87, EOM] X87_DISPATCH(TMPA, X87_ENV_SAVE)

ms_x87_env_load:
    TMPA := EA_CALC.ASZ()
    [X87, EOM] X87_DISPATCH(TMPA, X87_ENV_LOAD)
