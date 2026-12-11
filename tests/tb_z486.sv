`timescale 1ns/1ns
`include "z486_types.svh"

module tb_z486 #(
    parameter ENABLE_X87 = 0
);

    reg clk = 0;
    always #5 clk <= ~clk;

    reg reset_n = 0;

    int max_cycles = 30000;
    bit stop_after_first = 1'b1;
    bit stop_on_halt = 1'b0;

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

    z486 #(
        .ENABLE_X87(ENABLE_X87),
        .DCACHE_LINE_WRAP(1)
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
        .single_step       (stop_after_first),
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
        .triple_fault_reset()
    );

    localparam MEM_SIZE = 1 << 24;
    reg [7:0] mem [0:MEM_SIZE-1];

    integer instruction_count = 0;
    reg fault_detected = 0;
    integer fault_vector = -1;
    int ram_addrs [0:1023];
    int ram_cnt = 0;

    // Memory model with same-cycle ready/valid accept + wrapping 4-dword line reads
    reg        read_active = 1'b0;
    reg [31:0] read_base = 32'd0;
    reg [7:0]  read_remaining = 8'd0;
    reg [7:0]  read_index = 8'd0;
    reg        read_line = 1'b0;

    always_comb begin
        ready = 1'b0;
        if (valid && !read_active) ready = 1'b1;
    end

    always @(posedge clk) begin
        resp_valid <= 1'b0;
        din        <= 32'd0;

        if (!reset_n) begin
            read_active    <= 1'b0;
            read_remaining <= 8'd0;
            read_index     <= 8'd0;
            read_line      <= 1'b0;
        end else if (read_active) begin
            logic [31:0] word_addr;
            if (read_line)
                word_addr = {read_base[31:4], (read_base[3:2] + read_index[1:0]), 2'b00};
            else
                word_addr = read_base + {read_index[5:0], 2'b00};
            resp_valid <= 1'b1;
            if (word_addr < MEM_SIZE - 3)
                din <= {mem[word_addr+3], mem[word_addr+2], mem[word_addr+1], mem[word_addr]};
            else
                din <= 32'hFFFF_FFFF;

            if (read_remaining <= 8'd1) begin
                read_active    <= 1'b0;
                read_remaining <= 8'd0;
                read_index     <= 8'd0;
                read_line      <= 1'b0;
            end else begin
                read_remaining <= read_remaining - 8'd1;
                read_index     <= read_index + 8'd1;
            end
        end else if (valid) begin
            logic [31:0] byte_addr;
            logic [7:0]  beats;
            byte_addr = {addr, 2'b00};
            beats     = (burstcount == 8'd0) ? 8'd1 : burstcount;
            if (!write) begin
                if (io) begin
                    resp_valid <= 1'b1;
                    din        <= 32'hFFFF_FFFF;
                end else begin
                    read_active    <= 1'b1;
                    read_base      <= byte_addr;
                    read_remaining <= beats;
                    read_index     <= 8'd0;
                    read_line      <= (beats == 8'd4);
                end
            end else if (!io && byte_addr < MEM_SIZE - 3) begin
                if (be[0]) mem[byte_addr+0] <= dout[7:0];
                if (be[1]) mem[byte_addr+1] <= dout[15:8];
                if (be[2]) mem[byte_addr+2] <= dout[23:16];
                if (be[3]) mem[byte_addr+3] <= dout[31:24];
            end
        end
    end

    task automatic wait_dcache_store_drain();
        int k;
        begin
            #1;
            k = 0;
            while (k < 64 &&
                   (!dut.memory_inst.dcache_stores_drained ||
                    dut.memory_inst.cache_unit_inst.dcache_inst.storeq_count != 0 ||
                    dut.memory_inst.cache_unit_inst.dcache_inst.storeq_draining ||
                    dut.memory_inst.cache_unit_inst.dcache_inst.mem_valid_r ||
                    dut.memory_inst.bus_unit_inst.dcache_direct_req ||
                    (dut.memory_inst.ext_valid_r &&
                     dut.memory_inst.bus_unit_inst.ext_write_r))) begin
                @(posedge clk);
                #1;
                k++;
            end
            @(posedge clk);
            #1;
        end
    endtask

    task automatic dump_results();
        begin
            $display("RESULT REG: eax=0x%08x ecx=0x%08x edx=0x%08x ebx=0x%08x",
                     dut.EAX, dut.ECX, dut.EDX, dut.EBX);
            $display("RESULT REG: esp=0x%08x ebp=0x%08x esi=0x%08x edi=0x%08x",
                     dut.ESP, dut.EBP, dut.ESI, dut.EDI);
            $display("RESULT REG: eflags=0x%08x cs=0x%04x ds=0x%04x es=0x%04x ss=0x%04x",
                     dut.eflags_arch, dut.CS, dut.DS, dut.ES, dut.SS);
            $display("RESULT REG: fs=0x%04x gs=0x%04x ip=0x%08x",
                     dut.FS, dut.GS, stop_after_first ? dut.debug_ip : dut.EIP);
            $display("RESULT SEG: cs base=0x%08x limit=0x%05x flags=0x%04x",
                     dut.segs[ZSEG_CS].base, dut.segs[ZSEG_CS].limit_raw, dut.segs[ZSEG_CS].flags);
            $display("RESULT SEG: ds base=0x%08x limit=0x%05x flags=0x%04x",
                     dut.segs[ZSEG_DS].base, dut.segs[ZSEG_DS].limit_raw, dut.segs[ZSEG_DS].flags);
            $display("RESULT SEG: es base=0x%08x limit=0x%05x flags=0x%04x",
                     dut.segs[ZSEG_ES].base, dut.segs[ZSEG_ES].limit_raw, dut.segs[ZSEG_ES].flags);
            $display("RESULT SEG: ss base=0x%08x limit=0x%05x flags=0x%04x",
                     dut.segs[ZSEG_SS].base, dut.segs[ZSEG_SS].limit_raw, dut.segs[ZSEG_SS].flags);
            $display("RESULT SEG: fs base=0x%08x limit=0x%05x flags=0x%04x",
                     dut.segs[ZSEG_FS].base, dut.segs[ZSEG_FS].limit_raw, dut.segs[ZSEG_FS].flags);
            $display("RESULT SEG: gs base=0x%08x limit=0x%05x flags=0x%04x",
                     dut.segs[ZSEG_GS].base, dut.segs[ZSEG_GS].limit_raw, dut.segs[ZSEG_GS].flags);
            $display("RESULT SEG: tr sel=0x%04x base=0x%08x limit=0x%05x flags=0x%04x",
                     dut.TR, dut.segs[ZSEG_TR].base, dut.segs[ZSEG_TR].limit_raw, dut.segs[ZSEG_TR].flags);
            for (int i = 0; i < ram_cnt; i++) begin
                $display("RESULT MEM: @%0d=%d", ram_addrs[i], mem[ram_addrs[i]]);
            end
            $display("RESULT REG: q_len=0 q_consumed=0");
        end
    endtask

    string memfile;
    longint cs_arg, ds_arg, es_arg, ss_arg, fs_arg, gs_arg;
    longint ip_arg, d_arg;
    longint eax_arg, ecx_arg, edx_arg, ebx_arg;
    longint esp_arg, ebp_arg, esi_arg, edi_arg;
    longint eflags_arg, cr0_arg, cr3_arg;
    longint cs_base, cs_limit, cs_flags;
    longint ds_base, ds_limit, ds_flags;
    longint es_base, es_limit, es_flags;
    longint ss_base, ss_limit, ss_flags;
    longint fs_base, fs_limit, fs_flags;
    longint gs_base, gs_limit, gs_flags;
    longint gdt_base_arg, gdt_limit_arg, idt_base_arg, idt_limit_arg;
    longint tr_sel_arg, tr_base_arg, tr_limit_arg, tr_flags_arg;
    int cycle = 0;

    function automatic z486_seg_t mk_seg(
        input logic [15:0] sel, input logic [31:0] base,
        input logic [19:0] lim, input logic [15:0] flg
    );
        z486_seg_t s;
        s.sel = sel; s.base = base; s.limit_raw = lim; s.flags = flg;
        return s;
    endfunction

    initial begin
        if ($value$plusargs("mem=%s", memfile)) begin
            $readmemh(memfile, mem);
            $display("Loaded memory from %s", memfile);
        end
        if (!$value$plusargs("cr0=%d", cr0_arg)) cr0_arg = 0;
        if (!$value$plusargs("cr3=%d", cr3_arg)) cr3_arg = 0;
        if (!$value$plusargs("eax=%d", eax_arg)) eax_arg = 0;
        if (!$value$plusargs("ecx=%d", ecx_arg)) ecx_arg = 0;
        if (!$value$plusargs("edx=%d", edx_arg)) edx_arg = 0;
        if (!$value$plusargs("ebx=%d", ebx_arg)) ebx_arg = 0;
        if (!$value$plusargs("esp=%d", esp_arg)) esp_arg = 0;
        if (!$value$plusargs("ebp=%d", ebp_arg)) ebp_arg = 0;
        if (!$value$plusargs("esi=%d", esi_arg)) esi_arg = 0;
        if (!$value$plusargs("edi=%d", edi_arg)) edi_arg = 0;
        if (!$value$plusargs("eflags=%d", eflags_arg)) eflags_arg = 32'h0000_0002;
        if (!$value$plusargs("cs=%d", cs_arg)) cs_arg = 32'h0000_F000;
        if (!$value$plusargs("ds=%d", ds_arg)) ds_arg = 0;
        if (!$value$plusargs("es=%d", es_arg)) es_arg = 0;
        if (!$value$plusargs("ss=%d", ss_arg)) ss_arg = 0;
        if (!$value$plusargs("fs=%d", fs_arg)) fs_arg = 0;
        if (!$value$plusargs("gs=%d", gs_arg)) gs_arg = 0;
        if (!$value$plusargs("ip=%d", ip_arg)) ip_arg = 0;
        if (!$value$plusargs("d=%d", d_arg)) d_arg = 1;
        if (!$value$plusargs("cycles=%d", max_cycles)) max_cycles = 30000;

        if (!$value$plusargs("cs_base=%d", cs_base)) cs_base = 0;
        if (!$value$plusargs("cs_limit=%d", cs_limit)) cs_limit = 20'hFFFFF;
        if (!$value$plusargs("cs_flags=%d", cs_flags)) cs_flags = 16'hA1E0;
        if (!$value$plusargs("ds_base=%d", ds_base)) ds_base = 0;
        if (!$value$plusargs("ds_limit=%d", ds_limit)) ds_limit = 20'hFFFFF;
        if (!$value$plusargs("ds_flags=%d", ds_flags)) ds_flags = 16'h21E0;
        if (!$value$plusargs("es_base=%d", es_base)) es_base = 0;
        if (!$value$plusargs("es_limit=%d", es_limit)) es_limit = 20'hFFFFF;
        if (!$value$plusargs("es_flags=%d", es_flags)) es_flags = 16'h21E0;
        if (!$value$plusargs("ss_base=%d", ss_base)) ss_base = 0;
        if (!$value$plusargs("ss_limit=%d", ss_limit)) ss_limit = 20'hFFFFF;
        if (!$value$plusargs("ss_flags=%d", ss_flags)) ss_flags = 16'h21E0;
        if (!$value$plusargs("fs_base=%d", fs_base)) fs_base = 0;
        if (!$value$plusargs("fs_limit=%d", fs_limit)) fs_limit = 20'hFFFFF;
        if (!$value$plusargs("fs_flags=%d", fs_flags)) fs_flags = 16'h21E0;
        if (!$value$plusargs("gs_base=%d", gs_base)) gs_base = 0;
        if (!$value$plusargs("gs_limit=%d", gs_limit)) gs_limit = 20'hFFFFF;
        if (!$value$plusargs("gs_flags=%d", gs_flags)) gs_flags = 16'h21E0;

        if (!$value$plusargs("gdt_base=%d", gdt_base_arg)) gdt_base_arg = 0;
        if (!$value$plusargs("gdt_limit=%d", gdt_limit_arg)) gdt_limit_arg = 16'h03FF;
        if (!$value$plusargs("idt_base=%d", idt_base_arg)) idt_base_arg = 0;
        if (!$value$plusargs("idt_limit=%d", idt_limit_arg)) idt_limit_arg = 16'h03FF;
        if (!$value$plusargs("tr_sel=%d", tr_sel_arg)) tr_sel_arg = 0;
        if (!$value$plusargs("tr_base=%d", tr_base_arg)) tr_base_arg = 0;
        if (!$value$plusargs("tr_limit=%d", tr_limit_arg)) tr_limit_arg = 0;
        if (!$value$plusargs("tr_flags=%d", tr_flags_arg)) tr_flags_arg = 0;

        if ($test$plusargs("stop_on_halt")) begin
            stop_on_halt = 1'b1;
            stop_after_first = 1'b0;
        end

        ram_cnt = 0;
        for (int i = 0; i < 1024; i++) begin
            string argname;
            int addr_val;
            argname = $sformatf("ram%0d", i);
            if ($value$plusargs({argname, "=%d"}, addr_val)) begin
                ram_addrs[ram_cnt] = addr_val;
                ram_cnt++;
            end else break;
        end

        // Build effective segment descriptors
        begin
            z486_seg_t s_cs, s_ds, s_es, s_ss, s_fs, s_gs, s_tr;
            logic [1:0] init_cpl;
            if (cr0_arg[0]) begin
                s_cs = mk_seg(cs_arg[15:0], cs_base[31:0], cs_limit[19:0], cs_flags[15:0]);
                s_ds = mk_seg(ds_arg[15:0], ds_base[31:0], ds_limit[19:0], ds_flags[15:0]);
                s_es = mk_seg(es_arg[15:0], es_base[31:0], es_limit[19:0], es_flags[15:0]);
                s_ss = mk_seg(ss_arg[15:0], ss_base[31:0], ss_limit[19:0], ss_flags[15:0]);
                s_fs = mk_seg(fs_arg[15:0], fs_base[31:0], fs_limit[19:0], fs_flags[15:0]);
                s_gs = mk_seg(gs_arg[15:0], gs_base[31:0], gs_limit[19:0], gs_flags[15:0]);
                s_tr = mk_seg(tr_sel_arg[15:0], tr_base_arg[31:0], tr_limit_arg[19:0], tr_flags_arg[15:0]);
                init_cpl = eflags_arg[17] ? 2'd3 : cs_arg[1:0];
            end else begin
                logic [15:0] rm_cs_f, rm_d_f;
                rm_cs_f = z486_make_seg_flags(4'hB, 1'b1, 2'd0, 1'b1, d_arg[0], 1'b0, 1'b1);
                rm_d_f  = z486_make_seg_flags(4'h3, 1'b1, 2'd0, 1'b1, 1'b0,     1'b0, 1'b1);
                s_cs = mk_seg(cs_arg[15:0], {12'd0, cs_arg[15:0], 4'd0}, 20'h0FFFF, rm_cs_f);
                s_ds = mk_seg(ds_arg[15:0], {12'd0, ds_arg[15:0], 4'd0}, 20'h0FFFF, rm_d_f);
                s_es = mk_seg(es_arg[15:0], {12'd0, es_arg[15:0], 4'd0}, 20'h0FFFF, rm_d_f);
                s_ss = mk_seg(ss_arg[15:0], {12'd0, ss_arg[15:0], 4'd0}, 20'h0FFFF, rm_d_f);
                s_fs = mk_seg(fs_arg[15:0], {12'd0, fs_arg[15:0], 4'd0}, 20'h0FFFF, rm_d_f);
                s_gs = mk_seg(gs_arg[15:0], {12'd0, gs_arg[15:0], 4'd0}, 20'h0FFFF, rm_d_f);
                s_tr = mk_seg(16'd0, 32'd0, 20'h0FFFF,
                              z486_make_seg_flags(4'hB, 1'b0, 2'd0, 1'b1, 1'b0, 1'b0, 1'b1));
                init_cpl = 2'd0;
            end


            #20;
            reset_n = 0;
            #10;
            @(posedge clk);
            #1;
            reset_n = 1;
            #1;

            // Inject architectural state cleanly right after reset edge
            dut.CR0 = cr0_arg[31:0] | 32'h0000_0010;
            dut.CR3 = cr3_arg[31:0];
            dut.gpr[0] = eax_arg[31:0];
            dut.gpr[1] = ecx_arg[31:0];
            dut.gpr[2] = edx_arg[31:0];
            dut.gpr[3] = ebx_arg[31:0];
            dut.gpr[4] = esp_arg[31:0];
            dut.gpr[5] = ebp_arg[31:0];
            dut.gpr[6] = esi_arg[31:0];
            dut.gpr[7] = edi_arg[31:0];
            dut.EFLAGS = (eflags_arg[31:0] & ~32'h0000_8028) | 32'h0000_0002;
            dut.EIP    = ip_arg[31:0];
            dut.cpl    = init_cpl;
            dut.segs[ZSEG_CS] = s_cs;
            dut.segs[ZSEG_DS] = s_ds;
            dut.segs[ZSEG_ES] = s_es;
            dut.segs[ZSEG_SS] = s_ss;
            dut.segs[ZSEG_FS] = s_fs;
            dut.segs[ZSEG_GS] = s_gs;
            dut.segs[ZSEG_TR] = s_tr;
            dut.gdtr_base  = gdt_base_arg[31:0];
            dut.gdtr_limit = gdt_limit_arg[15:0];
            dut.idtr_base  = idt_base_arg[31:0];
            dut.idtr_limit = idt_limit_arg[15:0];
            dut.prefetch_inst.pf_eip = ip_arg[31:0];
            dut.prefetch_inst.d1_eip = ip_arg[31:0];
            dut.prefetch_inst.rd_ptr = {1'b0, s_cs.base[3:0] + ip_arg[3:0]};
            dut.prefetch_inst.wr_ptr = {1'b0, s_cs.base[3:0] + ip_arg[3:0]};
        end

        forever begin
            @(posedge clk);
            cycle++;

            // Branch flush telemetry expected by test_singlestep_real.py (+trace_flush)
            if ($test$plusargs("trace_flush")) begin
                if (dut.ex_flush_valid) begin
                    logic [31:0] fa;
                    fa = dut.segs[ZSEG_CS].base + dut.ex_flush_eip;
                    $display("BIU FLUSH: pf_flush_addr=%08x pf_byte_offset=%0d", fa, fa[1:0]);
                end else if (dut.ex_br_v_r && dut.ex_br_tk_r) begin
                    logic [31:0] fa;
                    fa = dut.segs[ZSEG_CS].base + dut.ex_br_tgt_r;
                    $display("BIU FLUSH: pf_flush_addr=%08x pf_byte_offset=%0d", fa, fa[1:0]);
                end
            end
            if ($test$plusargs("trace_ex") && dut.ex_state != 0) begin
                $display("EX cyc=%0d st=%0d op=%0d mop=%0d am=%0d seg=%0d off=%08x lin=%08x vhit=%0d adone=%0d rdata=%08x a=%08x b=%08x",
                         cycle, dut.ex_state, dut.ex_uop.op, dut.ex_uop.mem_op, dut.ex_uop.addr_mode,
                         dut.cur_eff_seg, dut.cur_mem_off, dut.cur_mem_lin, dut.ex_vipt_hit,
                         dut.mmu_auth_done, dut.mmu_auth_rdata64[31:0], dut.cur_src_a, dut.cur_src_b);
            end

            // Fault telemetry
            if (dut.exc_notify_valid && !fault_detected) begin
                fault_vector   = {24'd0, dut.exc_notify_vec};
                fault_detected = 1'b1;
                $display("RESULT FAULT: vector=%0d", fault_vector);
            end


            if (stop_on_halt && instruction_count >= 2) begin
                $display("Completed 2 instructions at cycle %0d", cycle);
                wait_dcache_store_drain();
                dump_results();
                $finish;
            end

            if (stop_after_first && dut.dbg_first_done) begin
                $display("First instruction completed at cycle %0d", cycle);
                wait_dcache_store_drain();
                dump_results();
                $finish;
            end
        end
    end
endmodule
