; =============================================================================
; 05_segments_pm.asm — Segment Loads, Far Control Flow, Descriptor & Table Ops
; =============================================================================

; --- MOV Ev/Mw, Sreg (8C/0..5; /6..7 unpopulated -> #UD) ---
@inst mov_rv_sreg op=8C/0..5 modrm=reg
    @RM := MOV.OPSZ(@SREG)

@inst mov_mw_sreg op=8C/0..5 modrm=mem
    [EA] := MOV.16(@SREG)

; --- MOV Sreg, Ew (8E/0,2..5; /1=CS and /6..7 unpopulated -> #UD) ---
@inst mov_sreg_ew_reg op=8E/0,8E/3..5 modrm=reg rm=ms_mov_sreg_reg_rm pm=ms_mov_sreg_reg_pm vm=ms_mov_sreg_reg_rm
@inst mov_sreg_ew_mem op=8E/0,8E/3..5 modrm=mem rm=ms_mov_sreg_mem_rm pm=ms_mov_sreg_mem_pm vm=ms_mov_sreg_mem_rm

@inst mov_ss_ew_reg op=8E/2 modrm=reg [INHIBIT] rm=ms_mov_ss_reg_rm pm=ms_mov_ss_reg_pm vm=ms_mov_ss_reg_rm
@inst mov_ss_ew_mem op=8E/2 modrm=mem [INHIBIT] rm=ms_mov_ss_mem_rm pm=ms_mov_ss_mem_pm vm=ms_mov_ss_mem_rm

; --- POP Sreg ---
@inst pop_sreg op=07,1F,0FA1,0FA9 rm=ms_pop_sreg_rm pm=ms_pop_sreg_pm vm=ms_pop_sreg_rm
@inst pop_ss   op=17 [INHIBIT]    rm=ms_pop_ss_rm   pm=ms_pop_ss_pm   vm=ms_pop_ss_rm

; --- LES / LDS / LSS / LFS / LGS (mem-only; mod=11 -> #UD) ---
@inst lfp_es_ds_fs_gs op=C4,C5,0FB4,0FB5 modrm=mem rm=ms_lfp_rm pm=ms_lfp_pm vm=ms_lfp_rm
@inst lfp_ss          op=0FB2 modrm=mem [INHIBIT]  rm=ms_lss_rm pm=ms_lss_pm vm=ms_lss_rm

; --- Far JMP / Far CALL / RETF ---
@inst jmp_far_ptr  op=EA imm=W16     rm=ms_jmp_far_imm_rm  pm=ms_jmp_far_imm_pm  vm=ms_jmp_far_imm_rm
@inst jmp_far_mem  op=FF/5 modrm=mem rm=ms_jmp_far_mem_rm  pm=ms_jmp_far_mem_pm  vm=ms_jmp_far_mem_rm
@inst call_far_ptr op=9A imm=W16     rm=ms_call_far_imm_rm pm=ms_call_far_imm_pm vm=ms_call_far_imm_rm
@inst call_far_mem op=FF/3 modrm=mem rm=ms_call_far_mem_rm pm=ms_call_far_mem_pm vm=ms_call_far_mem_rm
@inst retf_cb      op=CB             rm=ms_retf_rm         pm=ms_retf_pm         vm=ms_retf_rm
@inst retf_imm_ca  op=CA imm=16      rm=ms_retf_imm_rm     pm=ms_retf_imm_pm     vm=ms_retf_imm_rm

; --- GRP6 (0F 00): SLDT / STR / LLDT / LTR / VERR / VERW ---
@inst sldt_reg op=0F00/0 modrm=reg [PM_ONLY]
    @RM := MOV.OPSZ(LDTR)

@inst sldt_mem op=0F00/0 modrm=mem [PM_ONLY]
    [EA] := MOV.16(LDTR)

@inst str_reg op=0F00/1 modrm=reg [PM_ONLY]
    @RM := MOV.OPSZ(TR)

@inst str_mem op=0F00/1 modrm=mem [PM_ONLY]
    [EA] := MOV.16(TR)

@inst lldt_reg op=0F00/2 modrm=reg [PM_ONLY,CPL0] -> ms_lldt_reg
@inst lldt_mem op=0F00/2 modrm=mem [PM_ONLY,CPL0] -> ms_lldt_mem
@inst ltr_reg  op=0F00/3 modrm=reg [PM_ONLY,CPL0] -> ms_ltr_reg
@inst ltr_mem  op=0F00/3 modrm=mem [PM_ONLY,CPL0] -> ms_ltr_mem
@inst verr_reg op=0F00/4 modrm=reg [PM_ONLY] -> ms_verr_reg
@inst verr_mem op=0F00/4 modrm=mem [PM_ONLY] -> ms_verr_mem
@inst verw_reg op=0F00/5 modrm=reg [PM_ONLY] -> ms_verw_reg
@inst verw_mem op=0F00/5 modrm=mem [PM_ONLY] -> ms_verw_mem

; --- GRP7 (0F 01): SGDT / SIDT / LGDT / LIDT / SMSW / LMSW / INVLPG ---
@inst sgdt_mem op=0F01/0 modrm=mem -> ms_sgdt
@inst sidt_mem op=0F01/1 modrm=mem -> ms_sidt
@inst lgdt_mem op=0F01/2 modrm=mem [CPL0] -> ms_lgdt
@inst lidt_mem op=0F01/3 modrm=mem [CPL0] -> ms_lidt

@inst smsw_reg op=0F01/4 modrm=reg
    @RM := MOV.OPSZ(CR0)

@inst smsw_mem op=0F01/4 modrm=mem
    [EA] := MOV.16(CR0)

@inst lmsw_reg op=0F01/6 modrm=reg [CPL0]
    SYS_OP.16(@RM, SYS_LMSW)

@inst lmsw_mem op=0F01/6 modrm=mem [CPL0]
    SYS_OP.16([EA], SYS_LMSW)

@inst invlpg_mem op=0F01/7 modrm=mem [CPL0] -> ms_invlpg

; --- LAR / LSL / ARPL ---
@inst lar_reg op=0F02 modrm=reg [PM_ONLY] -> ms_lar_reg
@inst lar_mem op=0F02 modrm=mem [PM_ONLY] -> ms_lar_mem
@inst lsl_reg op=0F03 modrm=reg [PM_ONLY] -> ms_lsl_reg
@inst lsl_mem op=0F03 modrm=mem [PM_ONLY] -> ms_lsl_mem

@inst arpl_reg op=63 modrm=reg [PM_ONLY]
    @RM := PROT_QUERY.16(@RM, @REG, QRY_ARPL)

@inst arpl_mem op=63 modrm=mem [PM_ONLY] -> ms_arpl_mem

; =============================================================================
; MSROM Segment & Protected-Mode Routines
; =============================================================================

ms_mov_sreg_reg_rm:
    [EOM] @SREG := SEG_LOAD_RM.16(@RM)

ms_mov_sreg_mem_rm:
    [EOM] @SREG := SEG_LOAD_RM.16([EA])

ms_mov_ss_reg_rm:
    [EOM] SS := SEG_LOAD_RM.16(@RM)

ms_mov_ss_mem_rm:
    [EOM] SS := SEG_LOAD_RM.16([EA])

ms_pop_sreg_rm:
    TMP_SEL := MOV.16([SS:STACK])
    ESP := ADD.SASZ(ESP, M_OPSZ)
    [EOM] @SREG := SEG_LOAD_RM.16(TMP_SEL)

ms_pop_ss_rm:
    TMP_SEL := MOV.16([SS:STACK])
    ESP := ADD.SASZ(ESP, M_OPSZ)
    [EOM] SS := SEG_LOAD_RM.16(TMP_SEL)

ms_mov_sreg_reg_pm:
    TMP_SEL := MOV.16(@RM)
    .goto ms_load_data_sreg_pm

ms_mov_sreg_mem_pm:
    TMP_SEL := MOV.16([EA])
    .goto ms_load_data_sreg_pm

ms_pop_sreg_pm:
    TMP_SEL := MOV.16([SS:STACK])
    ESP := ADD.SASZ(ESP, M_OPSZ)
ms_load_data_sreg_pm:
    DESC_OP(TMP_SEL, DESC_CHK_DATA) -> JCC.PROT_ALT(ms_commit_null_sreg)
    DESC_LO := LOAD_SYS.32([LINEAR:TMPA], SEC_TMPA_STEP)
    DESC_HI := LOAD_SYS.32([LINEAR:TMPA])
    [EOM] @SREG := DESC_OP(TMP_SEL, SEC_DESC_ACC, DESC_COMMIT_SEG)

ms_commit_null_sreg:
    [EOM] @SREG := DESC_OP(TMP_SEL, DESC_COMMIT_NULL)

ms_mov_ss_reg_pm:
    TMP_SEL := MOV.16(@RM)
    .goto ms_load_ss_pm

ms_mov_ss_mem_pm:
    TMP_SEL := MOV.16([EA])
    .goto ms_load_ss_pm

ms_pop_ss_pm:
    TMP_SEL := MOV.16([SS:STACK])
    ESP := ADD.SASZ(ESP, M_OPSZ)
ms_load_ss_pm:
    DESC_OP(TMP_SEL, DESC_CHK_SS)
    DESC_LO := LOAD_SYS.32([LINEAR:TMPA], SEC_TMPA_STEP)
    DESC_HI := LOAD_SYS.32([LINEAR:TMPA])
    [EOM] SS := DESC_OP(TMP_SEL, SEC_DESC_ACC, DESC_COMMIT_SEG)

ms_lfp_rm:
    TMPA := EA_CALC.ASZ()
    T0 := MOV.OPSZ([TMPA], SEC_TMPA_STEP)
    TMP_SEL := MOV.16([TMPA])
    @REG := MOV.OPSZ(T0)
    [EOM] @SREG := SEG_LOAD_RM.16(TMP_SEL)

ms_lss_rm:
    TMPA := EA_CALC.ASZ()
    T0 := MOV.OPSZ([TMPA], SEC_TMPA_STEP)
    TMP_SEL := MOV.16([TMPA])
    @REG := MOV.OPSZ(T0)
    [EOM] SS := SEG_LOAD_RM.16(TMP_SEL)

ms_lfp_pm:
    TMPA := EA_CALC.ASZ()
    T0 := MOV.OPSZ([TMPA], SEC_TMPA_STEP)
    TMP_SEL := MOV.16([TMPA])
    DESC_OP(TMP_SEL, DESC_CHK_DATA) -> JCC.PROT_ALT(ms_lfp_pm_null)
    DESC_LO := LOAD_SYS.32([LINEAR:TMPA], SEC_TMPA_STEP)
    DESC_HI := LOAD_SYS.32([LINEAR:TMPA])
    @SREG := DESC_OP(TMP_SEL, SEC_DESC_ACC, DESC_COMMIT_SEG)
    [EOM] @REG := MOV.OPSZ(T0)
ms_lfp_pm_null:
    @SREG := DESC_OP(TMP_SEL, DESC_COMMIT_NULL)
    [EOM] @REG := MOV.OPSZ(T0)

ms_lss_pm:
    TMPA := EA_CALC.ASZ()
    T0 := MOV.OPSZ([TMPA], SEC_TMPA_STEP)
    TMP_SEL := MOV.16([TMPA])
    DESC_OP(TMP_SEL, DESC_CHK_SS)
    DESC_LO := LOAD_SYS.32([LINEAR:TMPA], SEC_TMPA_STEP)
    DESC_HI := LOAD_SYS.32([LINEAR:TMPA])
    SS := DESC_OP(TMP_SEL, SEC_DESC_ACC, DESC_COMMIT_SEG)
    [EOM] @REG := MOV.OPSZ(T0)

ms_sgdt:
    TMPA := EA_CALC.ASZ()
    TMPA := ADD.ASZ(TMPA, #5)
    PROBE_W.8([TMPA])
    TMPA := EA_CALC.ASZ()
    T0 := DTBL_OP.16(DTBL_SGDT_LIM)
    [TMPA] := MOV.16(T0, SEC_TMPA_STEP)
    T1 := DTBL_OP.32(DTBL_SGDT_BAS)
    [EOM] [TMPA] := MOV.32(T1)

ms_sidt:
    TMPA := EA_CALC.ASZ()
    TMPA := ADD.ASZ(TMPA, #5)
    PROBE_W.8([TMPA])
    TMPA := EA_CALC.ASZ()
    T0 := DTBL_OP.16(DTBL_SIDT_LIM)
    [TMPA] := MOV.16(T0, SEC_TMPA_STEP)
    T1 := DTBL_OP.32(DTBL_SIDT_BAS)
    [EOM] [TMPA] := MOV.32(T1)

ms_lgdt:
    TMPA := EA_CALC.ASZ()
    T0 := MOV.16([TMPA], SEC_TMPA_STEP)
    T1 := MOV.32([TMPA])
    [EOM] DTBL_OP.OPSZ(T0, T1, DTBL_LGDT)

ms_lidt:
    TMPA := EA_CALC.ASZ()
    T0 := MOV.16([TMPA], SEC_TMPA_STEP)
    T1 := MOV.32([TMPA])
    [EOM] DTBL_OP.OPSZ(T0, T1, DTBL_LIDT)

ms_invlpg:
    TMPA := EA_CALC.ASZ()
    [EOM] SYS_OP(TMPA, SYS_INVLPG)

ms_lldt_reg:
    TMP_SEL := MOV.16(@RM)
    .goto ms_lldt_common
ms_lldt_mem:
    TMP_SEL := MOV.16([EA])
ms_lldt_common:
    DESC_OP(TMP_SEL, DESC_CHK_LDT) -> JCC.PROT_ALT(ms_lldt_null)
    DESC_LO := LOAD_SYS.32([LINEAR:TMPA], SEC_TMPA_STEP)
    DESC_HI := LOAD_SYS.32([LINEAR:TMPA])
    [EOM] LDTR := DESC_OP(TMP_SEL, DESC_COMMIT_SEG)
ms_lldt_null:
    [EOM] LDTR := DESC_OP(TMP_SEL, DESC_COMMIT_NULL)

ms_ltr_reg:
    TMP_SEL := MOV.16(@RM)
    .goto ms_ltr_common
ms_ltr_mem:
    TMP_SEL := MOV.16([EA])
ms_ltr_common:
    DESC_OP(TMP_SEL, DESC_CHK_LTR)
    DESC_LO := LOAD_SYS.32([LINEAR:TMPA], SEC_TMPA_STEP)
    DESC_HI := LOAD_SYS.32([LINEAR:TMPA])
    [EOM] TR := DESC_OP(TMP_SEL, SEC_DESC_ACC, DESC_COMMIT_SEG)

ms_verr_reg:
    [EOM] PROT_QUERY.16(@RM, QRY_VERR)
ms_verr_mem:
    [EOM] PROT_QUERY.16([EA], QRY_VERR)

ms_verw_reg:
    [EOM] PROT_QUERY.16(@RM, QRY_VERW)
ms_verw_mem:
    [EOM] PROT_QUERY.16([EA], QRY_VERW)

ms_lar_reg:
    [EOM] @REG := PROT_QUERY.OPSZ(@RM, QRY_LAR)
ms_lar_mem:
    [EOM] @REG := PROT_QUERY.OPSZ([EA], QRY_LAR)

ms_lsl_reg:
    [EOM] @REG := PROT_QUERY.OPSZ(@RM, QRY_LSL)
ms_lsl_mem:
    [EOM] @REG := PROT_QUERY.OPSZ([EA], QRY_LSL)

ms_arpl_mem:
    TMPA := EA_CALC.ASZ()
    T0 := MOV.16([TMPA])
    T0 := PROT_QUERY.16(T0, @REG, QRY_ARPL) -> JCC.NZ(ms_arpl_done)
    [EOM] [TMPA] := MOV.16(T0)
ms_arpl_done:
    [EOM] NOP()

; --- Far Control Transfers ---
ms_jmp_far_imm_rm:
    T0 := MOV.OPSZ(M_IMM)
    TMP_SEL := MOV.16(M_IMM2)
    .goto ms_jmp_far_do_rm

ms_jmp_far_mem_rm:
    TMPA := EA_CALC.ASZ()
    T0 := MOV.OPSZ([TMPA], SEC_TMPA_STEP)
    TMP_SEL := MOV.16([TMPA])
ms_jmp_far_do_rm:
    JMP_NEAR_ABS.OPSZ(T0)
    [EOM] CS := SEG_LOAD_RM.16(TMP_SEL)

ms_jmp_far_imm_pm:
    T0 := MOV.OPSZ(M_IMM)
    TMP_SEL := MOV.16(M_IMM2)
    .goto ms_jmp_far_do_pm

ms_jmp_far_mem_pm:
    TMPA := EA_CALC.ASZ()
    T0 := MOV.OPSZ([TMPA], SEC_TMPA_STEP)
    TMP_SEL := MOV.16([TMPA])
ms_jmp_far_do_pm:
    DESC_OP(TMP_SEL, DESC_CHK_CS_JMP)
    DESC_LO := LOAD_SYS.32([LINEAR:TMPA], SEC_TMPA_STEP)
    DESC_HI := LOAD_SYS.32([LINEAR:TMPA])
    [EOM] CS := DESC_OP(TMP_SEL, T0, SEC_DESC_ACC, DESC_COMMIT_CS)

ms_call_far_imm_rm:
    T0 := MOV.OPSZ(M_IMM)
    TMP_SEL := MOV.16(M_IMM2)
    .goto ms_call_far_do_rm

ms_call_far_mem_rm:
    TMPA := EA_CALC.ASZ()
    T0 := MOV.OPSZ([TMPA], SEC_TMPA_STEP)
    TMP_SEL := MOV.16([TMPA])
ms_call_far_do_rm:
    PUSH.OPSZ(CS)
    PUSH.OPSZ(M_NEXT_IP)
    JMP_NEAR_ABS.OPSZ(T0)
    [EOM] CS := SEG_LOAD_RM.16(TMP_SEL)

ms_call_far_imm_pm:
    T0 := MOV.OPSZ(M_IMM)
    TMP_SEL := MOV.16(M_IMM2)
    .goto ms_call_far_do_pm

ms_call_far_mem_pm:
    TMPA := EA_CALC.ASZ()
    T0 := MOV.OPSZ([TMPA], SEC_TMPA_STEP)
    TMP_SEL := MOV.16([TMPA])
ms_call_far_do_pm:
    DESC_OP(TMP_SEL, DESC_CHK_CS_CALL)
    DESC_LO := LOAD_SYS.32([LINEAR:TMPA], SEC_TMPA_STEP)
    DESC_HI := LOAD_SYS.32([LINEAR:TMPA])
    [EOM] CS := DESC_OP(TMP_SEL, T0, SEC_DESC_ACC, DESC_COMMIT_CS)

ms_retf_rm:
    T0 := POP.OPSZ()
    TMP_SEL := POP.OPSZ()
    JMP_NEAR_ABS.OPSZ(T0)
    [EOM] CS := SEG_LOAD_RM.16(TMP_SEL)

ms_retf_imm_rm:
    T0 := POP.OPSZ()
    TMP_SEL := POP.OPSZ(M_IMM, SEC_ESP_ADD_IMM)
    JMP_NEAR_ABS.OPSZ(T0)
    [EOM] CS := SEG_LOAD_RM.16(TMP_SEL)

ms_retf_pm:
    T5 := MOV.32(ZERO)
    .goto ms_retf_pm_common

ms_retf_imm_pm:
    T5 := MOV.32(M_IMM)
ms_retf_pm_common:
    T0 := POP.OPSZ()
    TMP_SEL := POP.OPSZ()
    DESC_OP(TMP_SEL, DESC_CHK_CS_RET)
    DESC_LO := LOAD_SYS.32([LINEAR:TMPA], SEC_TMPA_STEP)
    DESC_HI := LOAD_SYS.32([LINEAR:TMPA])
    [EOM] CS := DESC_OP(TMP_SEL, T0, SEC_DESC_ACC, DESC_COMMIT_CS)
