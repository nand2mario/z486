; =============================================================================
; 06_events_task.asm — Reset, Exceptions, Hardware/Software Interrupts, IRET, Flags, HLT
; =============================================================================

.entry RESET        ms_reset
.entry EXC_DISPATCH ms_exc_dispatch
.entry IRQ_DISPATCH ms_irq_dispatch

; --- Flag Manipulation & HLT ---
@inst clc_f8 op=F8
    FLAGS_CTL(FCTL_CLC)

@inst stc_f9 op=F9
    FLAGS_CTL(FCTL_STC)

@inst cmc_f5 op=F5
    FLAGS_CTL(FCTL_CMC)

@inst cld_fc op=FC
    FLAGS_CTL(FCTL_CLD)

@inst std_fd op=FD
    FLAGS_CTL(FCTL_STD)

@inst cli_fa op=FA
    FLAGS_CTL(FCTL_CLI)

@inst sti_fb op=FB
    FLAGS_CTL(FCTL_STI)

@inst sahf_9e op=9E
    FLAGS_CTL(EAX, FCTL_SAHF)

@inst lahf_9f op=9F
    EAX := FLAGS_CTL.16(EAX, FCTL_LAHF)

@inst hlt_f4 op=F4 [CPL0]
    SYS_OP(SYS_HLT)

; --- Software Interrupts & IRET ---
@inst int3_cc op=CC       -> ms_int3
@inst int_cd  op=CD imm=8 -> ms_int_imm
@inst into_ce op=CE       -> ms_into
@inst iret_cf op=CF       rm=ms_iret_rm pm=ms_iret_pm vm=ms_iret_vm

; =============================================================================
; MSROM Routines
; =============================================================================

ms_reset:
    [EOM] EVENT_OP(EVT_SET_CPL)

ms_int3:
    T0 := MOV.32(#3)
    [EOM] EVENT_OP(T0, EVT_SW_INT_PREP)

ms_into:
    U_JCC.NO(ms_into_done)
    T0 := MOV.32(#4)
    [EOM] EVENT_OP(T0, EVT_SW_INT_PREP)
ms_into_done:
    [EOM] NOP()

ms_int_imm:
    T0 := MOV.32(M_IMM)
    [EOM] EVENT_OP(T0, EVT_SW_INT_PREP)

ms_exc_dispatch:
    [EOM] EVENT_OP(EVT_SW_INT_PREP)

ms_irq_dispatch:
    [EOM] EVENT_OP(EVT_SW_INT_PREP)

ms_iret_rm:
    T0 := POP.OPSZ()
    TMP_SEL := POP.OPSZ()
    T1 := POP.OPSZ()
    JMP_NEAR_ABS.OPSZ(T0)
    CS := SEG_LOAD_RM.16(TMP_SEL)
    [EOM] FLAGS_CTL.OPSZ(T1, FCTL_IRET_COMMIT)

ms_iret_vm:
    U_JCC.IOPL_OK(ms_iret_rm)
    [EOM] EVENT_OP(EVT_RAISE_GP0)

ms_iret_pm:
    [EOM] FLAGS_CTL.OPSZ(FCTL_IRET_COMMIT)
