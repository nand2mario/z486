`timescale 1ns/1ns
`include "z486_types.svh"

module tb_protected_mode #(
    parameter ENABLE_X87 = 0,
    parameter ENABLE_SHARED_MAILBOX = 0,
    parameter MEM_SIZE = 1 << 19,
    parameter DCACHE_SET_BITS = 8,
    parameter DCACHE_LINE_WRAP = 1,
    parameter ICACHE_SET_BITS = 8
);

    reg clk = 0;
    always #5 clk <= ~clk;

    reg reset_n = 0;
    int max_cycles = 10_000_000;
    int cycle = 0;
    bit stop_on_hlt = 1'b1;
    longint prof_state [0:15];
    longint prof_idle_no_iq = 0, prof_idle_flush = 0;
    longint prof_chain_ok = 0, prof_nochain_no_iq = 0, prof_nochain_agi = 0, prof_nochain_fl = 0, prof_nochain_other = 0;
    longint prof_vipt_ld_hit = 0, prof_vipt_ld_miss = 0, prof_vipt_st_hit = 0, prof_vipt_st_miss = 0;
    longint prof_ic_fast = 0, prof_ic_slow = 0;
    longint prof_side_mul = 0, prof_side_div = 0, prof_side_shxd = 0, prof_side_sh = 0;
    longint prof_core_pure_ld = 0, prof_core_ret = 0, prof_core_x87 = 0, prof_core_alu = 0;
    longint prof_run_x87_hold = 0, prof_run_replay = 0;
    longint prof_x87_xs [0:15];
    longint prof_x87_fast_reg = 0, prof_x87_fast_m32 = 0, prof_x87_slow = 0;
    longint prof_nochain_br = 0, prof_nochain_smc = 0, prof_nochain_noret = 0;
    longint prof_msrom_cyc = 0;
    longint prof_msrom_opc_cnt [0:511];
    longint prof_msrom_opc_cyc [0:511];

    task automatic dump_prof();
        if ($test$plusargs("prof")) begin
            $display("  [PROF] states: IDLE=%0d(no_iq=%0d,fl=%0d) MSLAT=%0d RUN=%0d RMWP=%0d AUTHRD=%0d CORE=%0d AAM=%0d PRIWR=%0d SECWR=%0d SECWT=%0d SIDE=%0d X87=%0d PM=%0d MSADDR=%0d",
                     prof_state[0], prof_idle_no_iq, prof_idle_flush,
                     prof_state[1], prof_state[2], prof_state[3], prof_state[4], prof_state[5], prof_state[6],
                     prof_state[7], prof_state[8], prof_state[9], prof_state[10], prof_state[11], prof_state[12], prof_state[15]);
            $display("  [PROF] chain: ok=%0d no_iq=%0d agi=%0d flush=%0d other=%0d(br=%0d,smc=%0d,noret=%0d)",
                     prof_chain_ok, prof_nochain_no_iq, prof_nochain_agi, prof_nochain_fl, prof_nochain_other,
                     prof_nochain_br, prof_nochain_smc, prof_nochain_noret);
            $display("  [PROF] vipt: ld_hit=%0d ld_miss=%0d st_hit=%0d st_miss=%0d | ic_fast=%0d ic_slow=%0d | run_x87_hold=%0d replay=%0d",
                     prof_vipt_ld_hit, prof_vipt_ld_miss, prof_vipt_st_hit, prof_vipt_st_miss, prof_ic_fast, prof_ic_slow,
                     prof_run_x87_hold, prof_run_replay);
            $display("  [PROF] side: mul=%0d div=%0d shxd=%0d sh=%0d | core: pure_ld=%0d ret=%0d x87=%0d alu=%0d",
                     prof_side_mul, prof_side_div, prof_side_shxd, prof_side_sh,
                     prof_core_pure_ld, prof_core_ret, prof_core_x87, prof_core_alu);
            $display("  [PROF] x87: fast_reg=%0d fast_m32=%0d slow=%0d | xs: 0=%0d 1=%0d 2=%0d 3=%0d 4=%0d 5=%0d 6=%0d 7=%0d 8=%0d 9=%0d 10=%0d 11=%0d",
                     prof_x87_fast_reg, prof_x87_fast_m32, prof_x87_slow,
                     prof_x87_xs[0], prof_x87_xs[1], prof_x87_xs[2], prof_x87_xs[3], prof_x87_xs[4], prof_x87_xs[5],
                     prof_x87_xs[6], prof_x87_xs[7], prof_x87_xs[8], prof_x87_xs[9], prof_x87_xs[10], prof_x87_xs[11]);
            $display("  [PROF] msrom total_cyc=%0d:", prof_msrom_cyc);
            for (int k = 0; k < 512; k++) begin
                if (prof_msrom_opc_cyc[k] >= 5000) begin
                    $display("    opc=%s%02X: count=%0d cyc=%0d", (k >= 256) ? "0F_" : "", k & 8'hFF,
                             prof_msrom_opc_cnt[k], prof_msrom_opc_cyc[k]);
                end
            end
        end
    endtask

    wire [31:2] addr;
    wire [3:0]  be;
    wire [7:0]  burstcount;
    wire [31:0] dout;
    wire        valid, write, io;
    reg  [31:0] din;
    reg         ready;
    reg         resp_valid;
    reg         intr = 0;
    reg         nmi = 0;
    wire        inta;
    wire        triple_fault_reset;

    z486 #(
        .ENABLE_X87(ENABLE_X87),
        .ENABLE_SHARED_MAILBOX(ENABLE_SHARED_MAILBOX),
        .DCACHE_SET_BITS(DCACHE_SET_BITS),
        .DCACHE_LINE_WRAP(DCACHE_LINE_WRAP),
        .ICACHE_SET_BITS(ICACHE_SET_BITS)
    ) dut (
        .clk               (clk),
        .reset_n           (reset_n),
        .device_mmio_enable(1'b0),
        .device_mmio_base  (32'd0),
        .addr              (addr),
        .be                (be),
        .burstcount        (burstcount),
        .line_read         (),
        .din               (din),
        .line_din          (128'd0),
        .dout              (dout),
        .valid             (valid),
        .ready             (ready),
        .write             (write),
        .io                (io),
        .resp_valid        (resp_valid),
        .line_resp_valid   (1'b0),
        .intr              (intr),
        .nmi               (nmi),
        .inta              (inta),
        .x87_ferr          (),
        .x87_ignne         (1'b0),
        .snoop_addr        (32'd0),
        .snoop_valid       (1'b0),
        .a20_enable        (1'b1),
        .cpu_speed_sel     (3'd0),
        .fast_off_req      (1'b0),
        .cache_off_req     (1'b0),
        .x87_off_req       (1'b0),
        .single_step       (1'b0),
        .dbg_CS            (),
        .dbg_EIP           (),
        .dbg_CS_base       (),
        .dbg_pe            (),
        .dbg_vm            (),
        .dbg_x87_state     (),
        .hw_dbg_sel        (5'd0),
        .hw_dbg_data       (),
        .hw_dbg_issue_valid(),
        .hw_dbg_issue_eip  (),
        .hw_dbg_issue_cs   (),
        .hw_dbg_uip        (),
        .hw_dbg_event_valid(),
        .hw_dbg_event_vector(),
        .hw_dbg_exc_valid  (),
        .hw_dbg_exc_vector (),
        .hw_dbg_halted     (),
        .hw_dbg_fetch_valid(),
        .hw_dbg_fetch_eip  (),
        .triple_fault_reset(triple_fault_reset)
    );

    reg [7:0] mem [0:MEM_SIZE-1];
    longint instruction_count = 0;
    longint uop_count = 0;
    reg [31:0] bench_uops = 32'd0;
    event load_snapshot_x87_state;

    reg [15:0] x87_control_arg, x87_status_arg, x87_tag_arg;
    reg [2:0]  x87_top_arg;
    reg [79:0] x87_fpr_arg [0:7];

    generate
        if (ENABLE_X87) begin : gen_snapshot_x87_init
            always @(load_snapshot_x87_state) begin
                dut.x87.gen_x87.control.control_word    = x87_control_arg;
                dut.x87.gen_x87.control.status_flags    = x87_status_arg;
                dut.x87.gen_x87.control.top             = x87_top_arg;
                dut.x87.gen_x87.control.tag_word        = x87_tag_arg;
                for (int r = 0; r < 8; r++) dut.x87.gen_x87.control.rmap[r] = 3'(r);
                dut.x87.gen_x87.control.stack_mem_a[0] = x87_fpr_arg[0];
                dut.x87.gen_x87.control.stack_mem_a[1] = x87_fpr_arg[1];
                dut.x87.gen_x87.control.stack_mem_a[2] = x87_fpr_arg[2];
                dut.x87.gen_x87.control.stack_mem_a[3] = x87_fpr_arg[3];
                dut.x87.gen_x87.control.stack_mem_a[4] = x87_fpr_arg[4];
                dut.x87.gen_x87.control.stack_mem_a[5] = x87_fpr_arg[5];
                dut.x87.gen_x87.control.stack_mem_a[6] = x87_fpr_arg[6];
                dut.x87.gen_x87.control.stack_mem_a[7] = x87_fpr_arg[7];
                dut.x87.gen_x87.control.stack_mem_b[0] = x87_fpr_arg[0];
                dut.x87.gen_x87.control.stack_mem_b[1] = x87_fpr_arg[1];
                dut.x87.gen_x87.control.stack_mem_b[2] = x87_fpr_arg[2];
                dut.x87.gen_x87.control.stack_mem_b[3] = x87_fpr_arg[3];
                dut.x87.gen_x87.control.stack_mem_b[4] = x87_fpr_arg[4];
                dut.x87.gen_x87.control.stack_mem_b[5] = x87_fpr_arg[5];
                dut.x87.gen_x87.control.stack_mem_b[6] = x87_fpr_arg[6];
                dut.x87.gen_x87.control.stack_mem_b[7] = x87_fpr_arg[7];
            end
        end
    endgenerate

    reg [7:0]  test_status = 8'h00;
    reg [31:0] test_data   = 32'h0;
    reg        test_done   = 1'b0;

    // Hardware interrupt emulation
    reg [7:0] intr_vector = 8'h20;
    int unsigned fuzz_irq_period = 0;
    initial void'($value$plusargs("fuzz_irq_period=%d", fuzz_irq_period));
    reg       intr_request = 0;
    reg       intr_hardwired_load_arm = 0;
    reg       nmi_request  = 0;
    int       intr_delay   = 0;
    int       signal_delay_cycles = 50;
    int       signal_delay_instr  = 0;
    int       intr_instr_remaining = 0;
    int       nmi_instr_remaining  = 0;
    int       nmi_pulse_cycles = 1;
    int       nmi_hold_count   = 0;
    reg       inta_first       = 0;
    reg       inta_resp_pending = 0;
    reg [31:0] inta_resp_data  = 32'd0;

    // Configurable memory latency
    int        mem_latency = 1;
    int        wr_latency = 0;
    int        mem_beat_gap = 0;
    int        rd_wait_count = 0;
    reg [31:0] rd_byte_addr = 32'd0;
    reg [7:0]  rd_remaining = 8'd0;
    reg [7:0]  rd_index = 8'd0;
    reg        rd_io_pending = 1'b0;
    reg        rd_line = 1'b0;
    wire       rd_busy = (rd_wait_count != 0) || (rd_remaining != 0) || inta_resp_pending;

    always @(posedge clk) begin
        ready      <= !rd_busy;
        resp_valid <= 1'b0;

        if (inta_resp_pending) begin
            resp_valid        <= 1'b1;
            din               <= inta_resp_data;
            inta_resp_pending <= 1'b0;
        end else if (rd_wait_count != 0) begin
            rd_wait_count <= rd_wait_count - 1;
        end else if (rd_remaining != 8'd0) begin
            logic [31:0] ba;
            ba = rd_line
                ? {rd_byte_addr[31:4], rd_byte_addr[3:2] + rd_index[1:0], 2'b00}
                : rd_byte_addr + {22'd0, rd_index, 2'b00};
            if (ba >= MEM_SIZE) ba = ba & (MEM_SIZE - 1);
            resp_valid    <= 1'b1;
            rd_wait_count <= mem_beat_gap;
            if (rd_io_pending) begin
                din <= (rd_byte_addr[15:0] == 16'h00FC) ? cycle :
                       (rd_byte_addr[15:0] == 16'h00F8) ? uop_count[31:0] : 32'hFFFF_FFFF;
            end else begin
                din <= {mem[ba+3], mem[ba+2], mem[ba+1], mem[ba+0]};
            end
            rd_index     <= rd_index + 8'd1;
            rd_remaining <= rd_remaining - 8'd1;
        end

        if (valid && ready && !rd_busy) begin
            if (inta) begin
                ready             <= 1'b0;
                inta_resp_pending <= 1'b1;
                if (!inta_first) begin
                    inta_first     <= 1'b1;
                    inta_resp_data <= 32'd0;
                end else begin
                    inta_first     <= 1'b0;
                    inta_resp_data <= {24'd0, intr_vector};
                    intr           <= 1'b0;
                end
            end else if (!write) begin
                logic [7:0] bl;
                bl = io ? 8'd1 : ((burstcount == 8'd0) ? 8'd1 : burstcount);
                rd_byte_addr  <= {addr, 2'b00};
                rd_line       <= !io && (bl == 8'd4);
                rd_index      <= (mem_latency <= 1) ? 8'd1 : 8'd0;
                rd_wait_count <= (mem_latency <= 1) ? mem_beat_gap : (mem_latency - 1);
                rd_io_pending <= io;
                if (!io && mem_latency <= 1) begin
                    logic [31:0] ba;
                    ba = {addr, 2'b00};
                    if (ba >= MEM_SIZE) ba = ba & (MEM_SIZE - 1);
                    resp_valid <= 1'b1;
                    din        <= {mem[ba+3], mem[ba+2], mem[ba+1], mem[ba+0]};
                end else if (io && mem_latency <= 1) begin
                    resp_valid <= 1'b1;
                    din        <= ({addr[15:2], 2'b00} == 16'h00FC) ? cycle :
                                  ({addr[15:2], 2'b00} == 16'h00F8) ? uop_count[31:0] : 32'hFFFF_FFFF;
                end
                rd_remaining <= (mem_latency <= 1 && bl > 8'd1) ? (bl - 8'd1) : bl;
                ready        <= (mem_latency <= 1 && bl <= 8'd1);
            end else begin
                ready <= (!io && wr_latency > 0) ? 1'b0 : 1'b1;
                if (!io && wr_latency > 0)
                    rd_wait_count <= wr_latency;
                if (io) begin
                    logic [15:0] port;
                    port = {addr[15:2], 2'b00};
                    if (port == 16'h00E0) begin
                        test_status <= dout[7:0];
                        if (dout[7:0] == 8'h01) begin
                            begin
                                string dump_file;
                                int unsigned dump_lo, dump_hi;
                                int fd;
                                if ($value$plusargs("dump_mem=%s", dump_file) &&
                                    $value$plusargs("dump_lo=%h", dump_lo) &&
                                    $value$plusargs("dump_hi=%h", dump_hi)) begin
                                    fd = $fopen(dump_file, "w");
                                    for (int unsigned a = dump_lo; a < dump_hi && a < MEM_SIZE; a++)
                                        $fwrite(fd, "%02x\n", mem[a]);
                                    $fclose(fd);
                                end
                            end
                            $display("");
                            $display("========================================");
                            $display("  TEST PASSED!");
                            $display("  Total cycles: %0d", cycle);
                            $display("  Total instructions: %0d", instruction_count);
                            $display("========================================");
                            test_done <= 1'b1;
                        end else if (dout[7:0] == 8'hFF) begin
                            $display("");
                            $display("========================================");
                            $display("  TEST FAILED!");
                            $display("  Failure data: 0x%08X", test_data);
                            $display("  Bench uops: 0x%08X", bench_uops);
                            $display("  Total cycles: %0d", cycle);
                            $display("  CS:EIP: %04X:%08X", dut.CS, dut.EIP);
                            $display("========================================");
                            test_done <= 1'b1;
                        end
                    end else if (port == 16'h00E4) begin
                        test_data <= dout;
                    end else if (port == 16'h00DC) begin
                        bench_uops <= dout;
                    end else if (port == 16'h00E8) begin
                        if (dout[7:0] == 8'h01 || dout[7:0] == 8'h03) begin
                            intr_request <= 1'b1;
                            if (signal_delay_instr > 0) intr_instr_remaining <= signal_delay_instr;
                            else                        intr_delay           <= signal_delay_cycles;
                        end else if (dout[7:0] == 8'h04) begin
                            intr_hardwired_load_arm <= 1'b1;
                        end else if (dout[7:0] == 8'h02) begin
                            nmi_request <= 1'b1;
                            if (signal_delay_instr > 0) nmi_instr_remaining <= signal_delay_instr;
                            else                        intr_delay          <= signal_delay_cycles;
                        end
                    end else if (port == 16'h00EC) begin
                        signal_delay_cycles <= dout[15:0];
                    end else if (port == 16'h00F0) begin
                        signal_delay_instr <= dout[15:0];
                    end else if (port == 16'h00F4) begin
                        intr_vector <= dout[7:0];
                    end else if (port == 16'h00F8) begin
                        nmi_pulse_cycles <= (dout[15:0] == 16'd0) ? 1 : {16'd0, dout[15:0]};
                    end
                end else begin
                    logic [31:0] ba;
                    ba = {addr, 2'b00};
                    if (ba < MEM_SIZE) begin
                        if (be[0]) mem[ba+0] <= dout[7:0];
                        if (be[1]) mem[ba+1] <= dout[15:8];
                        if (be[2]) mem[ba+2] <= dout[23:16];
                        if (be[3]) mem[ba+3] <= dout[31:24];
                    end
                end
            end
        end
    end

    string memfile, raw_memfile;
    integer raw_mem_fd, raw_mem_bytes;
    int eip_arg, cr0_arg, cr2_arg, cr3_arg, code_phys_base, start_protected, d_init;
    bit snapshot_mode, stop_eip_valid;
    int unsigned stop_eip, stop_cs, stop_occurrence, stop_match_count;
    int checksum_count;
    int unsigned checksum_start [0:3], checksum_bytes [0:3];
    int cs_base, cs_limit, cs_flags, ds_base, ds_limit, ds_flags;
    int ss_base, ss_limit, ss_flags, es_base, es_limit, es_flags;
    int fs_base, fs_limit, fs_flags, gs_base, gs_limit, gs_flags;
    int init_cs, init_ds, init_ss, init_es, init_fs, init_gs;
    int unsigned init_eax, init_ebx, init_ecx, init_edx, init_esi, init_edi, init_ebp, init_esp, init_eflags;
    int unsigned init_ldtr, init_tr, init_gdt_base, init_gdt_limit, init_idt_base, init_idt_limit;
    int unsigned ldt_base, ldt_limit, ldt_flags, tr_base, tr_limit, tr_flags;

    localparam DEFAULT_DATA_FLAGS = 16'h21E0;
    localparam DEFAULT_CODE_FLAGS = 16'hA1E0;
    localparam RM_DATA_FLAGS      = 16'h2900;
    localparam RM_CODE_FLAGS      = 16'hA900;

    function automatic z486_seg_t mk_seg(
        input logic [15:0] sel, input logic [31:0] base,
        input logic [19:0] lim, input logic [15:0] flg
    );
        z486_seg_t s;
        s.sel = sel; s.base = base; s.limit_raw = lim; s.flags = flg;
        return s;
    endfunction

    initial begin
        if ($value$plusargs("raw_mem=%s", raw_memfile)) begin
            raw_mem_fd = $fopen(raw_memfile, "rb");
            if (!raw_mem_fd) begin $display("[TB] ERROR: Could not open raw memory %s", raw_memfile); $finish; end
            raw_mem_bytes = $fread(mem, raw_mem_fd);
            $fclose(raw_mem_fd);
            $display("[TB] Loaded %0d raw memory bytes from %s", raw_mem_bytes, raw_memfile);
        end else if ($value$plusargs("mem=%s", memfile)) begin
            for (int i = 0; i < MEM_SIZE; i++) mem[i] = 8'h00;
            $readmemh(memfile, mem);
            $display("[TB] Loaded memory from %s", memfile);
        end else begin
            $display("[TB] ERROR: No memory file specified");
            $finish;
        end

        snapshot_mode = $test$plusargs("snapshot");
        void'($value$plusargs("cycles=%d", max_cycles));
        void'($value$plusargs("mem_beat_gap=%d", mem_beat_gap));
        void'($value$plusargs("mem_latency=%d", mem_latency));
        void'($value$plusargs("wr_latency=%d", wr_latency));
        if ($test$plusargs("continue_on_hlt")) stop_on_hlt = 1'b0;

        if (!$value$plusargs("eip=%d", eip_arg)) eip_arg = 0;
        if (!$value$plusargs("cr0=%d", cr0_arg)) cr0_arg = 32'h80000001;
        if (!$value$plusargs("cr2=%d", cr2_arg)) cr2_arg = 0;
        if (!$value$plusargs("cr3=%d", cr3_arg)) cr3_arg = 0;
        if (!$value$plusargs("code_phys_base=%d", code_phys_base)) code_phys_base = 32'h00010000;
        if (!$value$plusargs("start_protected=%d", start_protected)) start_protected = 1;

        if (!$value$plusargs("cs_base=%d", cs_base)) cs_base = start_protected ? 32'h10000000 : code_phys_base;
        if (!$value$plusargs("cs_limit=%d", cs_limit)) cs_limit = start_protected ? 20'hFFFFF : 20'h0FFFF;
        if (!$value$plusargs("cs_flags=%d", cs_flags)) cs_flags = start_protected ? DEFAULT_CODE_FLAGS : RM_CODE_FLAGS;
        if (!$value$plusargs("ds_base=%d", ds_base)) ds_base = start_protected ? 32'h20000000 : 32'h0;
        if (!$value$plusargs("ds_limit=%d", ds_limit)) ds_limit = start_protected ? 20'hFFFFF : 20'h0FFFF;
        if (!$value$plusargs("ds_flags=%d", ds_flags)) ds_flags = start_protected ? DEFAULT_DATA_FLAGS : RM_DATA_FLAGS;
        if (!$value$plusargs("ss_base=%d", ss_base)) ss_base = start_protected ? 32'h30000000 : 32'h0;
        if (!$value$plusargs("ss_limit=%d", ss_limit)) ss_limit = start_protected ? 20'hFFFFF : 20'h0FFFF;
        if (!$value$plusargs("ss_flags=%d", ss_flags)) ss_flags = start_protected ? DEFAULT_DATA_FLAGS : RM_DATA_FLAGS;
        if (!$value$plusargs("es_base=%d", es_base)) es_base = 0;
        if (!$value$plusargs("es_limit=%d", es_limit)) es_limit = start_protected ? 20'hFFFFF : 20'h0FFFF;
        if (!$value$plusargs("es_flags=%d", es_flags)) es_flags = start_protected ? DEFAULT_DATA_FLAGS : RM_DATA_FLAGS;
        if (!$value$plusargs("fs_base=%d", fs_base)) fs_base = 0;
        if (!$value$plusargs("fs_limit=%d", fs_limit)) fs_limit = start_protected ? 20'hFFFFF : 20'h0FFFF;
        if (!$value$plusargs("fs_flags=%d", fs_flags)) fs_flags = start_protected ? DEFAULT_DATA_FLAGS : RM_DATA_FLAGS;
        if (!$value$plusargs("gs_base=%d", gs_base)) gs_base = 0;
        if (!$value$plusargs("gs_limit=%d", gs_limit)) gs_limit = start_protected ? 20'hFFFFF : 20'h0FFFF;
        if (!$value$plusargs("gs_flags=%d", gs_flags)) gs_flags = start_protected ? DEFAULT_DATA_FLAGS : RM_DATA_FLAGS;

        if (!$value$plusargs("init_cs=%d", init_cs)) init_cs = start_protected ? 16'h0008 : ((code_phys_base >> 4) & 16'hFFFF);
        if (!$value$plusargs("init_ds=%d", init_ds)) init_ds = start_protected ? 16'h0010 : 16'h0000;
        if (!$value$plusargs("init_ss=%d", init_ss)) init_ss = start_protected ? 16'h0018 : 16'h0000;
        if (!$value$plusargs("init_es=%d", init_es)) init_es = start_protected ? 16'h0020 : 16'h0000;
        if (!$value$plusargs("init_fs=%d", init_fs)) init_fs = start_protected ? 16'h0028 : 16'h0000;
        if (!$value$plusargs("init_gs=%d", init_gs)) init_gs = start_protected ? 16'h0030 : 16'h0000;
        if (!$value$plusargs("d_init=%d", d_init))   d_init  = start_protected ? 1 : 0;

        init_eax = 0; init_ebx = 0; init_ecx = 0; init_edx = 0;
        init_esi = 0; init_edi = 0; init_ebp = 0; init_esp = 32'h0000ff00;
        init_eflags = 32'h00000002;
        void'($value$plusargs("init_eax=%h", init_eax));
        void'($value$plusargs("init_ebx=%h", init_ebx));
        void'($value$plusargs("init_ecx=%h", init_ecx));
        void'($value$plusargs("init_edx=%h", init_edx));
        void'($value$plusargs("init_esi=%h", init_esi));
        void'($value$plusargs("init_edi=%h", init_edi));
        void'($value$plusargs("init_ebp=%h", init_ebp));
        void'($value$plusargs("init_esp=%h", init_esp));
        void'($value$plusargs("init_eflags=%h", init_eflags));

        init_ldtr = 0; init_tr = 0;
        init_gdt_base = 0; init_gdt_limit = 20'h003ff;
        init_idt_base = 0; init_idt_limit = 20'h003ff;
        ldt_base = 0; ldt_limit = 0; ldt_flags = 0;
        tr_base = 0; tr_limit = 0; tr_flags = 0;
        void'($value$plusargs("init_ldtr=%h", init_ldtr));
        void'($value$plusargs("init_tr=%h", init_tr));
        void'($value$plusargs("gdt_base=%h", init_gdt_base));
        void'($value$plusargs("gdt_limit=%h", init_gdt_limit));
        void'($value$plusargs("idt_base=%h", init_idt_base));
        void'($value$plusargs("idt_limit=%h", init_idt_limit));
        void'($value$plusargs("ldt_base=%h", ldt_base));
        void'($value$plusargs("ldt_limit=%h", ldt_limit));
        void'($value$plusargs("ldt_flags=%h", ldt_flags));
        void'($value$plusargs("tr_base=%h", tr_base));
        void'($value$plusargs("tr_limit=%h", tr_limit));
        void'($value$plusargs("tr_flags=%h", tr_flags));

        stop_eip_valid = $value$plusargs("stop_eip=%h", stop_eip);
        if (!$value$plusargs("stop_cs=%h", stop_cs)) stop_cs = init_cs;
        if (!$value$plusargs("stop_occurrence=%d", stop_occurrence)) stop_occurrence = 1;
        if (stop_occurrence < 1) stop_occurrence = 1;
        stop_match_count = 0;

        if (!$value$plusargs("checksum_count=%d", checksum_count)) begin
            checksum_count = 1;
            if (!$value$plusargs("checksum_start=%h", checksum_start[0])) checksum_start[0] = 0;
            if (!$value$plusargs("checksum_bytes=%h", checksum_bytes[0])) checksum_bytes[0] = 0;
        end else begin
            for (int i = 0; i < 4; i++) begin checksum_start[i] = 0; checksum_bytes[i] = 0; end
            void'($value$plusargs("checksum0_start=%h", checksum_start[0]));
            void'($value$plusargs("checksum0_bytes=%h", checksum_bytes[0]));
            void'($value$plusargs("checksum1_start=%h", checksum_start[1]));
            void'($value$plusargs("checksum1_bytes=%h", checksum_bytes[1]));
            void'($value$plusargs("checksum2_start=%h", checksum_start[2]));
            void'($value$plusargs("checksum2_bytes=%h", checksum_bytes[2]));
            void'($value$plusargs("checksum3_start=%h", checksum_start[3]));
            void'($value$plusargs("checksum3_bytes=%h", checksum_bytes[3]));
        end

        x87_control_arg = 16'h037f; x87_status_arg = 0; x87_tag_arg = 16'hffff; x87_top_arg = 0;
        for (int i = 0; i < 8; i++) x87_fpr_arg[i] = 0;
        void'($value$plusargs("x87_control=%h", x87_control_arg));
        void'($value$plusargs("x87_status=%h", x87_status_arg));
        void'($value$plusargs("x87_tag=%h", x87_tag_arg));
        void'($value$plusargs("x87_top=%h", x87_top_arg));
        void'($value$plusargs("x87_fpr0=%h", x87_fpr_arg[0]));
        void'($value$plusargs("x87_fpr1=%h", x87_fpr_arg[1]));
        void'($value$plusargs("x87_fpr2=%h", x87_fpr_arg[2]));
        void'($value$plusargs("x87_fpr3=%h", x87_fpr_arg[3]));
        void'($value$plusargs("x87_fpr4=%h", x87_fpr_arg[4]));
        void'($value$plusargs("x87_fpr5=%h", x87_fpr_arg[5]));
        void'($value$plusargs("x87_fpr6=%h", x87_fpr_arg[6]));
        void'($value$plusargs("x87_fpr7=%h", x87_fpr_arg[7]));

        #20; reset_n = 0; #50; reset_n = 1; #1;

        begin
            logic [15:0] cs_f_eff;
            cs_f_eff = cs_flags[15:0];
            cs_f_eff[7] = d_init[0];
            dut.segs[ZSEG_CS]   = mk_seg(init_cs[15:0], cs_base, cs_limit[19:0], cs_f_eff);
            dut.segs[ZSEG_DS]   = mk_seg(init_ds[15:0], ds_base, ds_limit[19:0], ds_flags[15:0]);
            dut.segs[ZSEG_SS]   = mk_seg(init_ss[15:0], ss_base, ss_limit[19:0], ss_flags[15:0]);
            dut.segs[ZSEG_ES]   = mk_seg(init_es[15:0], es_base, es_limit[19:0], es_flags[15:0]);
            dut.segs[ZSEG_FS]   = mk_seg(init_fs[15:0], fs_base, fs_limit[19:0], fs_flags[15:0]);
            dut.segs[ZSEG_GS]   = mk_seg(init_gs[15:0], gs_base, gs_limit[19:0], gs_flags[15:0]);
            dut.segs[ZSEG_TR]   = mk_seg(init_tr[15:0], tr_base, tr_limit[19:0], tr_flags[15:0]);
            dut.segs[ZSEG_LDTR] = mk_seg(init_ldtr[15:0], ldt_base, ldt_limit[19:0], ldt_flags[15:0]);
            dut.gdtr_base       = init_gdt_base;
            dut.gdtr_limit      = init_gdt_limit[15:0];
            dut.idtr_base       = init_idt_base;
            dut.idtr_limit      = init_idt_limit[15:0];
            dut.cpl             = (cr0_arg[0] && init_eflags[17]) ? 2'd3 : (cr0_arg[0] ? init_cs[1:0] : 2'd0);
            dut.EIP             = eip_arg;
            dut.prefetch_inst.pf_eip = eip_arg;
            dut.prefetch_inst.d1_eip = eip_arg;
            dut.prefetch_inst.rd_ptr = {1'b0, dut.segs[ZSEG_CS].base[3:0] + eip_arg[3:0]};
            dut.prefetch_inst.wr_ptr = {1'b0, dut.segs[ZSEG_CS].base[3:0] + eip_arg[3:0]};
            dut.gpr[0] = init_eax; dut.gpr[1] = init_ecx; dut.gpr[2] = init_edx; dut.gpr[3] = init_ebx;
            dut.gpr[4] = init_esp; dut.gpr[5] = init_ebp; dut.gpr[6] = init_esi; dut.gpr[7] = init_edi;
            dut.EFLAGS = (init_eflags & ~32'h0000_8028) | 32'h0000_0002;
            dut.CR0    = cr0_arg | 32'h0000_0010;
            dut.CR2    = cr2_arg;
            dut.CR3    = cr3_arg;
        end
        if (snapshot_mode) -> load_snapshot_x87_state;

    end

    always @(posedge clk) begin
        if (reset_n) begin
            cycle <= cycle + 1;

            if (triple_fault_reset && $test$plusargs("expect_triple_fault")) begin
                $display("  TEST PASSED! Triple-fault reset requested.");
                $display("  Total cycles: %0d", cycle);
                #50; $finish;
            end

            if (dut.i_issue) instruction_count <= instruction_count + 1;
            if (dut.ret_fire) uop_count <= uop_count + 1;

            if (stop_eip_valid && dut.i_issue && (dut.CS == stop_cs[15:0]) && (dut.macro_eip == stop_eip)) begin
                if ((stop_match_count + 1) < stop_occurrence) begin
                    stop_match_count <= stop_match_count + 1;
                end else begin
                    longint unsigned checksum [0:3];
                    logic [7:0] pend [int unsigned];
                    begin
                        int unsigned depth, cnt, k, slot;
                        logic [66:0] sqe;
                        depth = $size(dut.memory_inst.cache_unit_inst.dcache_inst.storeq_mem);
                        cnt   = dut.memory_inst.cache_unit_inst.dcache_inst.storeq_count;
                        // Oldest -> newest pending stores not yet committed to mem[]:
                        // 1. In-flight external bus write (completing on this edge or waiting for ready)
                        if (valid && write && !io)
                            for (int b = 0; b < 4; b++)
                                if (be[b])
                                    pend[{addr, 2'b00} + b] = dout[8*b +: 8];
                        // 2. Store buffer entries in FIFO program order (tail .. head-1)
                        for (k = 0; k < cnt; k++) begin
                            slot = (dut.memory_inst.cache_unit_inst.dcache_inst.storeq_tail + k) % depth;
                            sqe  = dut.memory_inst.cache_unit_inst.dcache_inst.storeq_mem[slot];
                            for (int b = 0; b < 4; b++)
                                if (sqe[32 + b])
                                    pend[{sqe[65:36], 2'b00} + b] = sqe[8*b +: 8];
                        end
                        // 3. W-stage store (accepted on previous clock, enqueuing on this edge)
                        if (dut.memory_inst.cache_unit_inst.dcache_inst.w_valid_r &&
                            !dut.memory_inst.cache_unit_inst.dcache_inst.w_protect_r)
                            for (int b = 0; b < 4; b++)
                                if (dut.memory_inst.cache_unit_inst.dcache_inst.w_be_r[b])
                                    pend[{dut.memory_inst.cache_unit_inst.dcache_inst.w_addr_r[31:2], 2'b00} + b] =
                                        dut.memory_inst.cache_unit_inst.dcache_inst.w_data_r[8*b +: 8];
                    end
                    for (int r = 0; r < checksum_count; r++) begin
                        checksum[r] = 64'hcbf29ce484222325;
                        for (int i = 0; i < checksum_bytes[r]; i++) begin
                            if ((checksum_start[r] + i) < MEM_SIZE) begin
                                int unsigned a;
                                logic [7:0] vb;
                                a  = checksum_start[r] + i;
                                vb = pend.exists(a) ? pend[a] : mem[a];
                                checksum[r] = (checksum[r] ^ vb) * 64'h00000100000001b3;
                            end
                        end
                    end
                    $display("");
                    $display("========================================");
                    $display("  SNAPSHOT COMPLETE");
                    $display("  Stop occurrence: %0d", stop_occurrence);
                    $display("  Total cycles: %0d", cycle);
                    $display("  Total instructions: %0d", instruction_count);
                    $display("  CPI: %f", instruction_count ? real'(cycle) / real'(instruction_count) : 0.0);
                    for (int r = 0; r < checksum_count; r++)
                        $display("  FNV64[%08x+%08x]: %016x", checksum_start[r], checksum_bytes[r], checksum[r]);
                    $display("  CS:EIP: %04X:%08X", dut.CS, dut.macro_eip);
                    dump_prof();
                    $display("========================================");
                    #50; $finish;
                end
            end

            if ($test$plusargs("prof")) begin
                prof_state[dut.ex_state] <= prof_state[dut.ex_state] + 1;
                if (dut.ex_state == 0) begin
                    if (dut.ex_flush_v_r) prof_idle_flush <= prof_idle_flush + 1;
                    else if (!dut.iq_valid) prof_idle_no_iq <= prof_idle_no_iq + 1;
                end
                if (dut.ret_fire && dut.ex_uop.uop_end) begin
                    if (dut.ex_can_chain_d2 && dut.iq_valid) prof_chain_ok <= prof_chain_ok + 1;
                    else if (dut.ret_need_fl) prof_nochain_fl <= prof_nochain_fl + 1;
                    else if (!dut.iq_valid) prof_nochain_no_iq <= prof_nochain_no_iq + 1;
                    else if (dut.iq_agi_hazard) prof_nochain_agi <= prof_nochain_agi + 1;
                    else begin
                        prof_nochain_other <= prof_nochain_other + 1;
                        if (!dut.chain_ret_fire) prof_nochain_noret <= prof_nochain_noret + 1;
                        else if (dut.smc_chain_guard || dut.smc_pending_r) prof_nochain_smc <= prof_nochain_smc + 1;
                        else if (dut.cur_blocks_chain || (dut.ex_pred_taken && !dut.br_rel_pred_hit)) prof_nochain_br <= prof_nochain_br + 1;
                    end
                end
                if (dut.ex_state == 2) begin
                    if (dut.x87_need_pre && !dut.x87_pre_ready) prof_run_x87_hold <= prof_run_x87_hold + 1;
                    else if (dut.ex_replay_vipt) prof_run_replay <= prof_run_replay + 1;
                end
                if (dut.ex_state == 5) begin
                    if (dut.cur_is_pure_load) prof_core_pure_ld <= prof_core_pure_ld + 1;
                    else if (dut.ex_uop.op == OP_RET_NEAR) prof_core_ret <= prof_core_ret + 1;
                    else if (dut.cur_is_x87_op) prof_core_x87 <= prof_core_x87 + 1;
                    else prof_core_alu <= prof_core_alu + 1;
                end
                if (dut.ex_state == 10) begin
                    if (dut.ex_uop.op == OP_MUL || dut.ex_uop.op == OP_IMUL) prof_side_mul <= prof_side_mul + 1;
                    else if (dut.ex_uop.op == OP_DIV || dut.ex_uop.op == OP_IDIV) prof_side_div <= prof_side_div + 1;
                    else if (dut.ex_uop.op == OP_SHLD || dut.ex_uop.op == OP_SHRD) prof_side_shxd <= prof_side_shxd + 1;
                    else prof_side_sh <= prof_side_sh + 1;
                end
                if (dut.ex_state == 11) begin
                    prof_x87_xs[dut.x87.xstate] <= prof_x87_xs[dut.x87.xstate] + 1;
                end
                if (dut.x87_fast_reg_fire) prof_x87_fast_reg <= prof_x87_fast_reg + 1;
                if (dut.x87_fast_m32_fire) prof_x87_fast_m32 <= prof_x87_fast_m32 + 1;
                if (dut.x87_start_r)       prof_x87_slow     <= prof_x87_slow + 1;
                if (dut.ex_in_msrom && dut.ex_state != 0) begin
                    prof_msrom_cyc <= prof_msrom_cyc + 1;
                    prof_msrom_opc_cyc[{dut.ex_mar.pfx_0f, dut.ex_mar.opcode}] <= prof_msrom_opc_cyc[{dut.ex_mar.pfx_0f, dut.ex_mar.opcode}] + 1;
                end
                if (dut.i_issue && dut.iq_is_msrom) begin
                    prof_msrom_opc_cnt[{dut.iq_mar.pfx_0f, dut.iq_mar.opcode}] <= prof_msrom_opc_cnt[{dut.iq_mar.pfx_0f, dut.iq_mar.opcode}] + 1;
                end
                if (dut.ex_vipt_load_req) begin
                    if (dut.ex_vipt_hit) prof_vipt_ld_hit <= prof_vipt_ld_hit + 1;
                    else prof_vipt_ld_miss <= prof_vipt_ld_miss + 1;
                end
                if (dut.e_pre_st_req_w) begin
                    if (dut.e_pre_st_hit_w) prof_vipt_st_hit <= prof_vipt_st_hit + 1;
                    else prof_vipt_st_miss <= prof_vipt_st_miss + 1;
                end
                if (dut.mmu_inst.ic_fast_done) prof_ic_fast <= prof_ic_fast + 1;
                if (dut.mmu_inst.pf_ic_done_r) prof_ic_slow <= prof_ic_slow + 1;
            end

            if (test_done) begin dump_prof(); #50; $finish; end
            if (cycle >= max_cycles) begin
                $display("  TIMEOUT after %0d cycles (insns=%0d, CS:EIP=%04X:%08X) ex=%0d mstate=%0d auth_req=%0d q_cnt=%0d req_inf=%0d uip=%0d op=%0d",
                         max_cycles, instruction_count, dut.CS, dut.EIP,
                         dut.ex_state, dut.mmu_inst.mstate, dut.ex_auth_req_r,
                         dut.prefetch_inst.q_cnt, dut.prefetch_inst.req_inflight, dut.cur_uip, dut.ex_uop.op);
                $finish;
            end

            if (intr_hardwired_load_arm && dut.i_issue && !dut.ex_mar.pfx_0f && (dut.ex_mar.opcode == 8'hA1)) begin
                intr                    <= 1'b1;
                intr_hardwired_load_arm <= 1'b0;
            end

            if (fuzz_irq_period > 0 && !intr && !inta_first && (($urandom % fuzz_irq_period) == 0))
                intr <= 1'b1;

            if (intr_delay > 0) begin
                intr_delay <= intr_delay - 1;
                if (intr_delay == 1) begin
                    if (intr_request) begin intr <= 1'b1; intr_request <= 1'b0; end
                    if (nmi_request)  begin nmi <= 1'b1; nmi_hold_count <= nmi_pulse_cycles; nmi_request <= 1'b0; end
                end
            end

            if (dut.dpi_insn_valid) begin
                if (intr_request && intr_instr_remaining > 0) begin
                    intr_instr_remaining <= intr_instr_remaining - 1;
                    if (intr_instr_remaining == 1) begin intr <= 1'b1; intr_request <= 1'b0; end
                end
                if (nmi_request && nmi_instr_remaining > 0) begin
                    nmi_instr_remaining <= nmi_instr_remaining - 1;
                    if (nmi_instr_remaining == 1) begin nmi <= 1'b1; nmi_hold_count <= nmi_pulse_cycles; nmi_request <= 1'b0; end
                end
            end
            if (nmi_hold_count > 0) begin
                nmi_hold_count <= nmi_hold_count - 1;
                if (nmi_hold_count == 1) nmi <= 1'b0;
            end

            if (stop_on_hlt && dut.halted) begin
                $display("  HLT EXECUTED (status=0x%02X, data=0x%08X, uops=0x%08X, cyc=%0d, CS:EIP=%04X:%08X)",
                         test_status, test_data, bench_uops, cycle, dut.CS, dut.EIP);
                #100; $finish;
            end
        end
    end
endmodule
