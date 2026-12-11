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
localparam integer NUM_SETS = 1 << SET_BITS;
localparam integer PHYS_ADDR_BITS = 27; // maximum supported RAM is 128MB
localparam integer TAG_BITS = PHYS_ADDR_BITS - LINE_OFFSET_BITS - SET_BITS;
localparam integer SET_LSB = LINE_OFFSET_BITS;
localparam integer SET_MSB = SET_LSB + SET_BITS - 1;
localparam integer TAG_LSB = SET_MSB + 1;
localparam integer TAG_MSB = PHYS_ADDR_BITS - 1;
localparam integer TAG_RAM_BITS = (TAG_BITS < 16) ? 16 : (TAG_BITS + 1);
localparam integer TAG_VALID_BIT = TAG_BITS;
localparam [SET_BITS-1:0] LAST_SET = SET_BITS'(NUM_SETS - 1);

wire [TAG_BITS-1:0] cpu_tag = cpu_addr[TAG_MSB:TAG_LSB];
wire [SET_BITS-1:0] cpu_set = cpu_addr[SET_MSB:SET_LSB];
wire [TAG_BITS-1:0] patch_tag = patch_addr[TAG_MSB:TAG_LSB];
wire [SET_BITS-1:0] patch_set = patch_addr[SET_MSB:SET_LSB];
// The prefetcher consumes whole 16-byte lines, so an uncacheable fetch reads
// the full line like a fill and delivers it without installing it.
wire cpu_uncacheable = !cache_enable ||
                      (ENABLE_SHARED_MAILBOX && (cpu_addr[31:13] == 19'h67));
reg  fill_uncached_r;                  // the current fill must not install

`Z486_BLOCK_RAM reg [TAG_RAM_BITS-1:0] tag_way0 [0:NUM_SETS-1];
`Z486_BLOCK_RAM reg [TAG_RAM_BITS-1:0] tag_way1 [0:NUM_SETS-1];
`Z486_BLOCK_RAM reg [TAG_RAM_BITS-1:0] tag_way2 [0:NUM_SETS-1];
`Z486_BLOCK_RAM reg [TAG_RAM_BITS-1:0] tag_way3 [0:NUM_SETS-1];
`Z486_BLOCK_RAM_NO_RW_CHECK reg [2:0] plru_set [0:NUM_SETS-1];

`Z486_BLOCK_RAM reg [127:0] data_way0 [0:NUM_SETS-1];
`Z486_BLOCK_RAM reg [127:0] data_way1 [0:NUM_SETS-1];
`Z486_BLOCK_RAM reg [127:0] data_way2 [0:NUM_SETS-1];
`Z486_BLOCK_RAM reg [127:0] data_way3 [0:NUM_SETS-1];

// Register each complete tag word as one RAM read.  Keeping the valid bit in
// the otherwise unused tag-RAM bit removes four 256-bit register arrays while
// preserving the existing synchronous CPU lookup boundary.
reg [TAG_RAM_BITS-1:0] rd_tag_entry0_r, rd_tag_entry1_r;
reg [TAG_RAM_BITS-1:0] rd_tag_entry2_r, rd_tag_entry3_r;
reg [TAG_RAM_BITS-1:0] snoop_tag_entry0_r, snoop_tag_entry1_r;
reg [TAG_RAM_BITS-1:0] snoop_tag_entry2_r, snoop_tag_entry3_r;
wire [TAG_BITS-1:0] rd_tag0_r = rd_tag_entry0_r[TAG_BITS-1:0];
wire [TAG_BITS-1:0] rd_tag1_r = rd_tag_entry1_r[TAG_BITS-1:0];
wire [TAG_BITS-1:0] rd_tag2_r = rd_tag_entry2_r[TAG_BITS-1:0];
wire [TAG_BITS-1:0] rd_tag3_r = rd_tag_entry3_r[TAG_BITS-1:0];
wire rd_valid0_r = rd_tag_entry0_r[TAG_VALID_BIT];
wire rd_valid1_r = rd_tag_entry1_r[TAG_VALID_BIT];
wire rd_valid2_r = rd_tag_entry2_r[TAG_VALID_BIT];
wire rd_valid3_r = rd_tag_entry3_r[TAG_VALID_BIT];
reg [127:0] rd_line0_r, rd_line1_r, rd_line2_r, rd_line3_r;
reg [2:0] rd_plru_r;

reg [31:4] req_line_r;
reg        req_uncacheable_r;
reg        req_snoop_conflict_r;   // the request's tag read raced a snoop's tag clear
wire [TAG_BITS-1:0] req_tag_r = req_line_r[TAG_MSB:TAG_LSB];
wire [SET_BITS-1:0] req_set_r = req_line_r[SET_MSB:SET_LSB];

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
reg [SET_BITS-1:0] init_set;
reg [TAG_BITS-1:0] snoop_tag_r;
reg [SET_BITS-1:0] snoop_set_r;
reg snoop_valid_r;
reg [WORD_OFFSET_BITS-1:0] fill_count;
wire [SET_BITS-1:0] fill_set = req_set_r;
wire [TAG_BITS-1:0] fill_tag = req_tag_r;
reg [1:0] fill_way;
reg [127:0] fill_line;
reg [2:0] fill_plru_r;
reg fill_requested;
reg fill_retry_r;

reg resp_valid_r;
reg ready_r;

assign cpu_ready = ready_r;

function automatic [1:0] way_encode(input [3:0] hit_vec);
begin
    way_encode = hit_vec[0] ? 2'd0 :
                 hit_vec[1] ? 2'd1 :
                 hit_vec[2] ? 2'd2 : 2'd3;
end
endfunction

function automatic [127:0] way_line_mux(
    input [1:0] way,
    input [127:0] data0,
    input [127:0] data1,
    input [127:0] data2,
    input [127:0] data3
);
begin
    case (way)
        2'd0: way_line_mux = data0;
        2'd1: way_line_mux = data1;
        2'd2: way_line_mux = data2;
        default: way_line_mux = data3;
    endcase
end
endfunction

// select_word removed: the single-word read path is dead (superseded by the
// 128-bit cpu_line output).

function automatic [127:0] patch_line_word(input [127:0] line, input [1:0] word, input [31:0] data);
begin
    patch_line_word = line;
    patch_line_word[{word, 5'b0} +: 32] = data;
end
endfunction

function automatic [2:0] plru_update(input [2:0] plru, input [1:0] way);
begin
    case (way)
        2'd0: plru_update = {plru[2], 1'b1, 1'b1};
        2'd1: plru_update = {plru[2], 1'b0, 1'b1};
        2'd2: plru_update = {1'b1, plru[1], 1'b0};
        default: plru_update = {1'b0, plru[1], 1'b0};
    endcase
end
endfunction

function automatic [1:0] plru_victim(input [2:0] plru);
begin
    if (!plru[0])
        plru_victim = plru[1] ? 2'd1 : 2'd0;
    else
        plru_victim = plru[2] ? 2'd3 : 2'd2;
end
endfunction

wire [3:0] lookup_hit_vec = {
    rd_valid3_r && (rd_tag3_r == req_tag_r),
    rd_valid2_r && (rd_tag2_r == req_tag_r),
    rd_valid1_r && (rd_tag1_r == req_tag_r),
    rd_valid0_r && (rd_tag0_r == req_tag_r)
};
wire lookup_hit = |lookup_hit_vec;
wire [1:0] lookup_way = way_encode(lookup_hit_vec);
wire [127:0] lookup_way_line = way_line_mux(lookup_way, rd_line0_r, rd_line1_r, rd_line2_r, rd_line3_r);
// A CPU store can arrive after the synchronous RAM lookup captured a valid
// line, so reject that live collision. External DMA invalidation is held and
// reaches the registered snoop before the pending DMA write can commit; keeping
// it out of this hit cone avoids a system-to-prefetch timing path.
wire lookup_snoop_conflict = req_snoop_conflict_r || patch_queue_busy ||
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
wire [SET_BITS-1:0] snoop_capture_set = invalidate_valid ?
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
// Any CPU store or DMA invalidation targeting the in-flight fill line marks it
// stale so S_FILL discards the returning words and re-fetches once bus_unit
// has drained all posted stores (eliminates finite patchq eviction races).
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
wire tag_snoop_match2 = snoop_valid_r && snoop_tag_entry2_r[TAG_VALID_BIT] &&
                        (snoop_tag_entry2_r[TAG_BITS-1:0] == snoop_tag_r);
wire tag_snoop_match3 = snoop_valid_r && snoop_tag_entry3_r[TAG_VALID_BIT] &&
                        (snoop_tag_entry3_r[TAG_BITS-1:0] == snoop_tag_r);
// Each tag_way RAM has one write port. A snoop invalidation must NEVER be
// dropped when a fill targets the same way in a different set: if the snoop
// hits fill_way, suppress cache install for this fill (data is still returned
// uncached) so the snoop clear always wins the tag write port and data_way is
// never written without its tag.
wire snoop_way_collision =
    ((fill_way == 2'd0) && tag_snoop_match0) ||
    ((fill_way == 2'd1) && tag_snoop_match1) ||
    ((fill_way == 2'd2) && tag_snoop_match2) ||
    ((fill_way == 2'd3) && tag_snoop_match3);
wire fill_install_allowed = !fill_uncached_r && !live_snoop_fill_conflict &&
                            !registered_snoop_fill_conflict && !snoop_way_collision;
wire data_fill_write = tag_fill_write && fill_install_allowed;

// Single-process PLRU write port so Quartus infers 1 M10K instead of FFs + 256:1 muxes.
wire plru_init_we   = (state == S_RESET_INIT);
wire plru_lookup_we = (state == S_LOOKUP) && lookup_hit_usable && !req_uncacheable_r;
wire plru_fill_we   = tag_fill_write && fill_install_allowed;
wire plru_we        = !reset && (plru_init_we || plru_lookup_we || plru_fill_we);
wire [SET_BITS-1:0] plru_waddr = plru_init_we   ? init_set :
                                 plru_lookup_we ? req_set_r : fill_set;
wire [2:0]          plru_wdata = plru_init_we   ? 3'b000 :
                                 plru_lookup_we ? plru_update(rd_plru_r, lookup_way) :
                                                  plru_update(fill_plru_r, fill_way);

always_ff @(posedge clk) begin
    if (accept_cpu) begin
        rd_tag_entry0_r <= tag_way0[cpu_set];
        rd_tag_entry1_r <= tag_way1[cpu_set];
        rd_tag_entry2_r <= tag_way2[cpu_set];
        rd_tag_entry3_r <= tag_way3[cpu_set];
        rd_line0_r <= data_way0[cpu_set];
        rd_line1_r <= data_way1[cpu_set];
        rd_line2_r <= data_way2[cpu_set];
        rd_line3_r <= data_way3[cpu_set];
        rd_plru_r <= plru_set[cpu_set];
    end

    // Keep each data RAM's synchronous read and write in the same process.
    // Vivado otherwise implements the 4 x 256 x 128-bit instruction cache as
    // flip-flops instead of inferring simple dual-port block RAMs.
    if (data_fill_write) begin
        case (fill_way)
            2'd0: data_way0[fill_set] <= wide_fast_commit ?
                                              mem_line_dout : fill_line_next;
            2'd1: data_way1[fill_set] <= wide_fast_commit ?
                                              mem_line_dout : fill_line_next;
            2'd2: data_way2[fill_set] <= wide_fast_commit ?
                                              mem_line_dout : fill_line_next;
            default: data_way3[fill_set] <= wide_fast_commit ?
                                              mem_line_dout : fill_line_next;
        endcase
    end

    // The second synchronous tag read is launched from the live snoop input
    // while its address and payload are registered.  Its result is therefore
    // aligned with snoop_valid_r on the following lookup cycle, when the
    // existing conflict mask already prevents a stale CPU hit.
    if (snoop_capture) begin
        snoop_tag_entry0_r <= tag_way0[snoop_capture_set];
        snoop_tag_entry1_r <= tag_way1[snoop_capture_set];
        snoop_tag_entry2_r <= tag_way2[snoop_capture_set];
        snoop_tag_entry3_r <= tag_way3[snoop_capture_set];
    end

    if (plru_we)
        plru_set[plru_waddr] <= plru_wdata;

    // Keep each tag array in one write process so Quartus can retain the tag
    // memories as M10Ks.  An unrelated snoop and fill can update different
    // way RAMs together.  Snoop invalidation always has priority on a way;
    // fill_install_allowed suppresses same-way fills via snoop_way_collision.
    if (tag_reset_write) begin
        tag_way0[init_set] <= '0;
        tag_way1[init_set] <= '0;
        tag_way2[init_set] <= '0;
        tag_way3[init_set] <= '0;
    end else begin
        if (tag_snoop_match0)
            tag_way0[snoop_set_r] <= '0;
        else if (tag_fill_write && fill_install_allowed && (fill_way == 2'd0))
            tag_way0[fill_set] <= tag_fill_entry;
        if (tag_snoop_match1)
            tag_way1[snoop_set_r] <= '0;
        else if (tag_fill_write && fill_install_allowed && (fill_way == 2'd1))
            tag_way1[fill_set] <= tag_fill_entry;
        if (tag_snoop_match2)
            tag_way2[snoop_set_r] <= '0;
        else if (tag_fill_write && fill_install_allowed && (fill_way == 2'd2))
            tag_way2[fill_set] <= tag_fill_entry;
        if (tag_snoop_match3)
            tag_way3[snoop_set_r] <= '0;
        else if (tag_fill_write && fill_install_allowed && (fill_way == 2'd3))
            tag_way3[fill_set] <= tag_fill_entry;
    end
end

always_ff @(posedge clk) begin
    if (reset) begin
        state <= S_RESET_INIT;
        init_set <= {SET_BITS{1'b0}};
        req_line_r <= 28'd0;
        req_snoop_conflict_r <= 1'b0;
        ready_r <= 1'b0;
        resp_valid_r <= 1'b0;
        mem_valid_r <= 1'b0;
        fill_line <= 128'h0;
        fill_requested <= 1'b0;
        fill_retry_r <= 1'b0;
        snoop_tag_r <= {TAG_BITS{1'b0}};
        snoop_set_r <= {SET_BITS{1'b0}};
        snoop_valid_r <= 1'b0;
    end else begin
        ready_r <= (state == S_IDLE);
        resp_valid_r <= 1'b0;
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
                    // A matching snoop clears its tag on this edge, while this
                    // request reads the old one.
                    req_snoop_conflict_r <= snoop_valid_r && (snoop_tag_r == cpu_tag) &&
                                            (snoop_set_r == cpu_set);
                    state <= S_LOOKUP;
                end
            end

            S_LOOKUP: begin
                if (lookup_hit_usable && !req_uncacheable_r) begin
                    state <= S_IDLE;
                    ready_r <= 1'b1;
                end else begin
                    fill_way <= plru_victim(rd_plru_r);
                    fill_plru_r <= rd_plru_r;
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
