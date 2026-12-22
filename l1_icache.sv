//
// L1 Instruction Cache
// Read-only physically indexed, physically tagged instruction cache
//
`include "z486_platform.svh"
(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE AREA; -name QII_AUTO_PACKED_REGISTERS NORMAL" *)
module l1_icache #(
    // 8KB icache (128 sets x 4 ways x 16 B); use SET_BITS=8 for 16KB.
    parameter integer SET_BITS = 7,
    parameter ENABLE_SHARED_MAILBOX = 0
) (
    input         clk,
    input         reset,

    // CPU side — physical read request/response.
    input  [31:0] cpu_addr,
    output [127:0] cpu_line,
    input         cpu_valid,
    output        cpu_ready,
    output        cpu_resp_valid,

    // Memory side.
    output [31:0] mem_addr,
    input  [31:0] mem_dout,
    input [127:0] mem_line_dout,
    output  [3:0] mem_be,
    output  [7:0] mem_burstcount,
    input         mem_busy,
    output        mem_valid,
    input         mem_ready,
    input         mem_resp_valid,
    input         mem_line_resp_valid,

    // CPU stores invalidate matching cached lines; external DMA writes also
    // invalidate. Separate addresses keep DMA out of the hit-response cone.
    input  [31:0] patch_addr,
    input         patch_valid,
    input         patch_queue_busy,
    input  [31:0] invalidate_addr,
    input         invalidate_valid,

    input         cache_enable
);

localparam integer WORD_OFFSET_BITS = 2;
localparam integer BYTE_OFFSET_BITS = 2;
localparam integer LINE_OFFSET_BITS = WORD_OFFSET_BITS + BYTE_OFFSET_BITS;
// 2-way x 2*NUM_SETS = identical total capacity (16KB when SET_BITS=8 -> 512 sets x 2 ways x 16B)
// Cuts cpu_line mux from 5:1 to 3:1 (-256 LEs / ~-260 ALMs & -4 M10Ks)!
localparam integer EFF_SET_BITS = SET_BITS + 1;
localparam integer NUM_SETS = 1 << EFF_SET_BITS;
localparam integer PHYS_ADDR_BITS = 27; // maximum supported RAM is 128MB
localparam integer TAG_BITS = PHYS_ADDR_BITS - LINE_OFFSET_BITS - EFF_SET_BITS;
localparam integer SET_LSB = LINE_OFFSET_BITS;
localparam integer SET_MSB = SET_LSB + EFF_SET_BITS - 1;
localparam integer TAG_LSB = SET_MSB + 1;
localparam integer TAG_MSB = PHYS_ADDR_BITS - 1;
localparam integer TAG_RAM_BITS = (TAG_BITS < 16) ? 16 : (TAG_BITS + 1);
localparam integer TAG_VALID_BIT = TAG_BITS;
localparam [EFF_SET_BITS-1:0] LAST_SET = EFF_SET_BITS'(NUM_SETS - 1);

wire [TAG_BITS-1:0] cpu_tag = cpu_addr[TAG_MSB:TAG_LSB];
wire [EFF_SET_BITS-1:0] cpu_set = cpu_addr[SET_MSB:SET_LSB];
wire [TAG_BITS-1:0] patch_tag = patch_addr[TAG_MSB:TAG_LSB];
wire [EFF_SET_BITS-1:0] patch_set = patch_addr[SET_MSB:SET_LSB];
// The prefetcher consumes whole 16-byte lines, so an uncacheable fetch reads
// the full line like a fill and delivers it without installing it.
wire cpu_uncacheable = !cache_enable ||
                      (ENABLE_SHARED_MAILBOX && (cpu_addr[31:13] == 19'h67));
reg  fill_uncached_r;                  // the current fill must not install

`Z486_BLOCK_RAM reg [TAG_RAM_BITS-1:0] tag_way0 [0:NUM_SETS-1];
`Z486_BLOCK_RAM reg [TAG_RAM_BITS-1:0] tag_way1 [0:NUM_SETS-1];
`Z486_BLOCK_RAM_NO_RW_CHECK reg        lru_set  [0:NUM_SETS-1];

`Z486_BLOCK_RAM reg [127:0] data_way0 [0:NUM_SETS-1];
`Z486_BLOCK_RAM reg [127:0] data_way1 [0:NUM_SETS-1];

reg [TAG_RAM_BITS-1:0] rd_tag_entry0_r, rd_tag_entry1_r;
reg [TAG_RAM_BITS-1:0] snoop_tag_entry0_r, snoop_tag_entry1_r;
wire [TAG_BITS-1:0] rd_tag0_r = rd_tag_entry0_r[TAG_BITS-1:0];
wire [TAG_BITS-1:0] rd_tag1_r = rd_tag_entry1_r[TAG_BITS-1:0];
wire rd_valid0_r = rd_tag_entry0_r[TAG_VALID_BIT];
wire rd_valid1_r = rd_tag_entry1_r[TAG_VALID_BIT];
reg [127:0] rd_line0_r, rd_line1_r;
reg         rd_lru_r;

reg [31:4] req_line_r;
reg        req_uncacheable_r;
wire [TAG_BITS-1:0] req_tag_r = req_line_r[TAG_MSB:TAG_LSB];
wire [EFF_SET_BITS-1:0] req_set_r = req_line_r[SET_MSB:SET_LSB];

reg        mem_valid_r;

assign mem_valid      = mem_valid_r;
assign mem_addr       = {req_line_r, 4'b0000};
assign mem_be         = 4'hF;
assign mem_burstcount = 8'd4;

localparam [2:0] S_RESET_INIT  = 3'd0;
localparam [2:0] S_IDLE        = 3'd1;
localparam [2:0] S_LOOKUP      = 3'd2;
localparam [2:0] S_FILL        = 3'd3;

reg [2:0] state;
reg [EFF_SET_BITS-1:0] init_set;
reg [TAG_BITS-1:0] snoop_tag_r;
reg [EFF_SET_BITS-1:0] snoop_set_r;
reg snoop_valid_r;
// 1-cycle delayed snoop tuple: checks accept-edge snoop collision in S_LOOKUP against pure-FF req_line_r
// (severs D1 branch redirect -> icache_req_phys_addr_raw from 28-bit snoop comparator!).
reg [TAG_BITS-1:0] snoop_prev_tag_r;
reg [EFF_SET_BITS-1:0] snoop_prev_set_r;
reg snoop_prev_valid_r;
reg [WORD_OFFSET_BITS-1:0] fill_count;
wire [EFF_SET_BITS-1:0] fill_set = req_set_r;
wire [TAG_BITS-1:0] fill_tag = req_tag_r;
reg         fill_way;
reg [127:0] fill_line;
reg fill_requested;
reg fill_retry_r;

reg resp_valid_r;
reg ready_r;

assign cpu_ready = ready_r;

function automatic [127:0] patch_line_word(input [127:0] line, input [1:0] word, input [31:0] data);
begin
    patch_line_word = line;
    patch_line_word[{word, 5'b0} +: 32] = data;
end
endfunction

wire lookup_hit0 = rd_valid0_r && (rd_tag0_r == req_tag_r);
wire lookup_hit1 = rd_valid1_r && (rd_tag1_r == req_tag_r);
wire lookup_hit  = lookup_hit0 || lookup_hit1;
wire lookup_way  = lookup_hit1 && !lookup_hit0;
wire [127:0] lookup_way_line = lookup_way ? rd_line1_r : rd_line0_r;
// A CPU store can arrive after the synchronous RAM lookup captured a valid
// line, so reject that live collision. External DMA invalidation is held and
// reaches the registered snoop before the pending DMA write can commit; keeping
// it out of this hit cone avoids a system-to-prefetch timing path.
wire req_snoop_conflict_c = snoop_prev_valid_r &&
    (snoop_prev_tag_r == req_tag_r) && (snoop_prev_set_r == req_set_r);
wire lookup_snoop_conflict = req_snoop_conflict_c || patch_queue_busy ||
    (snoop_valid_r && (snoop_tag_r == req_tag_r) && (snoop_set_r == req_set_r)) ||
    (patch_valid && (patch_tag == req_tag_r) && (patch_set == req_set_r));
wire lookup_hit_usable = lookup_hit && !lookup_snoop_conflict;
wire can_accept_cpu = (state == S_IDLE) && !reset;
wire accept_cpu = cpu_valid && ready_r && can_accept_cpu;
wire lookup_read_hit_now = (state == S_LOOKUP) &&
                           !req_uncacheable_r && lookup_hit_usable;
wire [127:0] fill_line_next = patch_line_word(fill_line, fill_count, mem_dout);

assign cpu_line = lookup_read_hit_now ? lookup_way_line : fill_line;
assign cpu_resp_valid = lookup_read_hit_now || resp_valid_r;

wire snoop_capture = invalidate_valid || patch_valid;
wire [EFF_SET_BITS-1:0] snoop_capture_set = invalidate_valid ?
                                              invalidate_addr[SET_MSB:SET_LSB] :
                                              patch_set;
wire [TAG_BITS-1:0] snoop_capture_tag = invalidate_valid ?
                                              invalidate_addr[TAG_MSB:TAG_LSB] :
                                              patch_tag;
wire live_snoop_fill_conflict = snoop_capture &&
                                (snoop_capture_set == fill_set) &&
                                (snoop_capture_tag == fill_tag);
wire registered_snoop_fill_conflict = snoop_valid_r &&
                                      (snoop_set_r == fill_set) &&
                                      (snoop_tag_r == fill_tag);
wire mid_fill_snoop_hit = registered_snoop_fill_conflict || live_snoop_fill_conflict;
wire fill_need_retry = fill_retry_r || mid_fill_snoop_hit;
wire wide_fast_commit = mem_line_resp_valid && !fill_need_retry;
wire word_fill_commit = !mem_line_resp_valid && mem_resp_valid && !fill_need_retry &&
                        (fill_count == {WORD_OFFSET_BITS{1'b1}});
wire tag_reset_write = (state == S_RESET_INIT);
wire tag_fill_write = (state == S_FILL) && (wide_fast_commit || word_fill_commit);
wire [TAG_RAM_BITS-1:0] tag_fill_entry =
    {{(TAG_RAM_BITS-TAG_BITS-1){1'b0}}, 1'b1, fill_tag};
wire tag_snoop_match0 = snoop_valid_r && snoop_tag_entry0_r[TAG_VALID_BIT] &&
                        (snoop_tag_entry0_r[TAG_BITS-1:0] == snoop_tag_r);
wire tag_snoop_match1 = snoop_valid_r && snoop_tag_entry1_r[TAG_VALID_BIT] &&
                        (snoop_tag_entry1_r[TAG_BITS-1:0] == snoop_tag_r);
wire snoop_way_collision =
    (!fill_way && tag_snoop_match0) ||
    ( fill_way && tag_snoop_match1);
wire fill_install_allowed = !fill_uncached_r && !live_snoop_fill_conflict &&
                            !registered_snoop_fill_conflict && !snoop_way_collision;
wire data_fill_write = tag_fill_write && fill_install_allowed;

// Single-process 1-bit LRU write port (M10K)
wire lru_init_we   = (state == S_RESET_INIT);
wire lru_lookup_we = (state == S_LOOKUP) && lookup_hit_usable && !req_uncacheable_r;
wire lru_fill_we   = tag_fill_write && fill_install_allowed;
wire lru_we        = !reset && (lru_init_we || lru_lookup_we || lru_fill_we);
wire [EFF_SET_BITS-1:0] lru_waddr = lru_init_we   ? init_set :
                                    lru_lookup_we ? req_set_r : fill_set;
wire                    lru_wdata = lru_init_we   ? 1'b0 :
                                    lru_lookup_we ? ~lookup_way : ~fill_way;
wire [127:0]            data_fill_line = wide_fast_commit ? mem_line_dout : fill_line_next;

always_ff @(posedge clk) begin
    if (accept_cpu) begin
        rd_tag_entry0_r <= tag_way0[cpu_set];
        rd_tag_entry1_r <= tag_way1[cpu_set];
        rd_line0_r <= data_way0[cpu_set];
        rd_line1_r <= data_way1[cpu_set];
        rd_lru_r <= lru_set[cpu_set];
    end

    if (data_fill_write) begin
        if (!fill_way) data_way0[fill_set] <= data_fill_line;
        else           data_way1[fill_set] <= data_fill_line;
    end

    if (snoop_capture) begin
        snoop_tag_entry0_r <= tag_way0[snoop_capture_set];
        snoop_tag_entry1_r <= tag_way1[snoop_capture_set];
    end

    if (lru_we)
        lru_set[lru_waddr] <= lru_wdata;

    if (tag_reset_write) begin
        tag_way0[init_set] <= '0;
        tag_way1[init_set] <= '0;
    end else begin
        if (tag_snoop_match0)
            tag_way0[snoop_set_r] <= '0;
        else if (tag_fill_write && fill_install_allowed && !fill_way)
            tag_way0[fill_set] <= tag_fill_entry;
        if (tag_snoop_match1)
            tag_way1[snoop_set_r] <= '0;
        else if (tag_fill_write && fill_install_allowed && fill_way)
            tag_way1[fill_set] <= tag_fill_entry;
    end
end

always_ff @(posedge clk) begin
    if (reset) begin
        state <= S_RESET_INIT;
        init_set <= {EFF_SET_BITS{1'b0}};
        req_line_r <= 28'd0;
        ready_r <= 1'b0;
        resp_valid_r <= 1'b0;
        mem_valid_r <= 1'b0;
        fill_line <= 128'h0;
        fill_requested <= 1'b0;
        fill_retry_r <= 1'b0;
        snoop_tag_r <= {TAG_BITS{1'b0}};
        snoop_set_r <= {EFF_SET_BITS{1'b0}};
        snoop_valid_r <= 1'b0;
        snoop_prev_tag_r <= {TAG_BITS{1'b0}};
        snoop_prev_set_r <= {EFF_SET_BITS{1'b0}};
        snoop_prev_valid_r <= 1'b0;
    end else begin
        ready_r <= (state == S_IDLE);
        resp_valid_r <= 1'b0;
        snoop_prev_valid_r <= snoop_valid_r;
        snoop_prev_tag_r   <= snoop_tag_r;
        snoop_prev_set_r   <= snoop_set_r;
        snoop_valid_r <= invalidate_valid || patch_valid;
        if (invalidate_valid) begin
            snoop_tag_r <= invalidate_addr[TAG_MSB:TAG_LSB];
            snoop_set_r <= invalidate_addr[SET_MSB:SET_LSB];
        end else if (patch_valid) begin
            snoop_tag_r <= patch_tag;
            snoop_set_r <= patch_set;
        end

        if (mem_valid_r && mem_ready)
            mem_valid_r <= 1'b0;

        case (state)
            S_RESET_INIT: begin
                if (init_set == LAST_SET) begin
                    state <= S_IDLE;
                    ready_r <= 1'b1;
                end else begin
                    init_set <= init_set + 1'b1;
                end
            end

            S_IDLE: begin
                if (accept_cpu) begin
                    ready_r <= 1'b0;
                    req_line_r <= cpu_addr[31:4];
                    req_uncacheable_r <= cpu_uncacheable;
                    state <= S_LOOKUP;
                end
            end

            S_LOOKUP: begin
                if (lookup_hit_usable && !req_uncacheable_r) begin
                    state <= S_IDLE;
                    ready_r <= 1'b1;
                end else begin
                    fill_way <= !rd_valid0_r ? 1'b0 : (!rd_valid1_r ? 1'b1 : rd_lru_r);
                    fill_count <= {WORD_OFFSET_BITS{1'b0}};
                    fill_line <= 128'h0;
                    fill_retry_r <= 1'b0;
                    fill_uncached_r <= req_uncacheable_r;
                    if (!mem_valid_r && !mem_busy) begin
                        mem_valid_r <= 1'b1;
                        fill_requested <= 1'b1;
                    end else begin
                        fill_requested <= 1'b0;
                    end
                    state <= S_FILL;
                end
            end

            S_FILL: begin
                if (!fill_requested && !mem_valid_r && !mem_busy) begin
                    mem_valid_r <= 1'b1;
                    fill_requested <= 1'b1;
                end
                if (fill_requested && mid_fill_snoop_hit) begin
                    fill_retry_r <= 1'b1;
                end

                if (mem_line_resp_valid) begin
                    if (fill_need_retry) begin
                        fill_retry_r <= 1'b0;
                        fill_count <= {WORD_OFFSET_BITS{1'b0}};
                        fill_line <= 128'h0;
                        fill_requested <= 1'b0;
                    end else begin
                        fill_line <= mem_line_dout;
                        resp_valid_r <= 1'b1;
                        state <= S_IDLE;
                        ready_r <= 1'b1;
                    end
                end else if (mem_resp_valid) begin
                    fill_line <= fill_line_next;

                    if (fill_count == {WORD_OFFSET_BITS{1'b1}}) begin
                        if (fill_need_retry) begin
                            fill_retry_r <= 1'b0;
                            fill_count <= {WORD_OFFSET_BITS{1'b0}};
                            fill_line <= 128'h0;
                            fill_requested <= 1'b0;
                        end else begin
                            resp_valid_r <= 1'b1;
                            state <= S_IDLE;
                            ready_r <= 1'b1;
                        end
                    end else begin
                        fill_count <= fill_count + 1'b1;
                    end
                end
            end

            default: state <= S_IDLE;
        endcase
    end
end

endmodule
