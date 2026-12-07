`timescale 1ns/1ns
`include "z486_types.svh"

module tb_test386;

    reg clk = 0;
    always #5 clk <= ~clk;

    reg reset_n = 0;
    int max_cycles = 100_000_000;
    int cycle = 0;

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
        .triple_fault_reset()
    );

    localparam MEM_SIZE = 1 << 20;
    reg [7:0] mem [0:MEM_SIZE-1];

    reg [7:0] current_post = 8'hFF;
    reg [7:0] last_post = 8'hFF;
    longint instruction_count = 0;

    reg [7:0] char_buf [0:255];
    int char_pos = 0;
    reg [7:0]  rd_remaining = 8'd0;
    reg [7:0]  rd_index = 8'd0;
    reg [31:0] rd_byte_addr = 32'd0;
    reg        rd_io_pending = 1'b0;
    reg        rd_line = 1'b0;

    always @(posedge clk) begin
        ready      <= 1'b0;
        resp_valid <= 1'b0;
        din        <= 32'd0;

        if (rd_remaining != 8'd0) begin
            logic [31:0] ba;
            ba = rd_line
                ? {rd_byte_addr[31:4], rd_byte_addr[3:2] + rd_index[1:0], 2'b00}
                : rd_byte_addr + {22'd0, rd_index, 2'b00};
            if (ba >= MEM_SIZE) ba = ba & (MEM_SIZE - 1);
            resp_valid <= 1'b1;
            din <= rd_io_pending ? 32'hFFFF_FFFF : {mem[ba+3], mem[ba+2], mem[ba+1], mem[ba+0]};
            rd_index     <= rd_index + 8'd1;
            rd_remaining <= rd_remaining - 8'd1;
        end

        if (valid && !ready && rd_remaining == 8'd0) begin
            ready <= 1'b1;
            if (!write) begin
                rd_byte_addr  <= {addr, 2'b00};
                rd_index      <= 8'd0;
                rd_remaining  <= io ? 8'd1 : ((burstcount == 8'd0) ? 8'd1 : burstcount);
                rd_io_pending <= io;
                rd_line       <= !io && (burstcount == 8'd4);
            end else if (io) begin
                logic [15:0] port;
                port = {addr[15:2], 2'b00};
                if (port == 16'h0190) begin
                    current_post <= dout[7:0];
                    if (dout[7:0] != last_post) begin
                        $display("POST: 0x%02X at cycle %0d, instr %0d",
                                 dout[7:0], cycle, instruction_count);
                        last_post <= dout[7:0];
                        if (dout[7:0] == 8'hFF) begin
                            $display("TEST386 PASSED! cycles=%0d insns=%0d", cycle, instruction_count);
                            $finish;
                        end
                    end
                end
                if (port == 16'h03BC || port == 16'h0378 || port == 16'h0278 ||
                    port == 16'h03F8 || port == 16'h02F8 || port == 16'h00E8) begin
                    if (dout[7:0] == 8'h0A) begin
                        $write("CHAROUT: ");
                        for (int ci = 0; ci < char_pos; ci++) $write("%c", char_buf[ci]);
                        $write("\n");
                        char_pos = 0;
                    end else if (dout[7:0] >= 8'h20 && dout[7:0] < 8'h7F) begin
                        if (char_pos < 255) char_buf[char_pos++] = dout[7:0];
                    end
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

    string binfile;
    int fd, bytes_read;
    int bv;

    initial begin
        for (int i = 0; i < MEM_SIZE; i++) mem[i] = 8'd0;
        if (!$value$plusargs("bin=%s", binfile))
            binfile = "test386.asm/test386.bin";
        fd = $fopen(binfile, "rb");
        if (fd == 0) begin
            $display("ERROR: Cannot open %s", binfile);
            $finish;
        end
        bytes_read = 0;
        while (!$feof(fd) && bytes_read < 65536) begin
            bv = $fgetc(fd);
            if (!$feof(fd)) begin
                mem[32'hF0000 + bytes_read] = bv[7:0];
                bytes_read++;
            end
        end
        $fclose(fd);
        $display("Loaded %0d bytes from %s at 0xF0000", bytes_read, binfile);
        void'($value$plusargs("cycles=%d", max_cycles));

        reset_n = 0;
        #50;
        reset_n = 1;

        forever begin
            @(posedge clk);
            cycle++;


            if (dut.dpi_insn_valid) instruction_count++;

            if (dut.halted) begin
                $display("HALTED at cycle %0d, instr %0d, POST=0x%02X CS:EIP=%04X:%08X",
                         cycle, instruction_count, last_post, dut.CS, dut.EIP);
                $finish;
            end
            if (cycle >= max_cycles) begin
                $display("TIMEOUT after %0d cycles, instr %0d, POST=0x%02X CS:EIP=%04X:%08X",
                         cycle, instruction_count, last_post, dut.CS, dut.EIP);
                $finish;
            end
        end
    end
endmodule
