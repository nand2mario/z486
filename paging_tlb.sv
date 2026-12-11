//
// TLB for 80386 Paging Unit
// 32-entry 4-way set-associative TLB with pseudo-LRU, plus a 256-entry direct-mapped sidecar TLB
//
`timescale 1ns/1ns
`include "z486_platform.svh"

(* altera_attribute = "-name QII_AUTO_PACKED_REGISTERS NORMAL" *)
module paging_tlb
    import z486_pkg::*;
(
    input               clk,
    input               reset_n,

    // Registered lookup interface (combinational output)
    input        [31:0] linear_addr,
    output reg          hit,
    output reg   [31:0] physical_addr,
    output reg          writable,       // Combined PDE & PTE R/W
    output reg          user,           // Combined PDE & PTE U/S
    output reg          dirty,          // D bit from PTE
    output              is_vga_mem,     // Physical address is in A0000-BFFFF

    // Side-effect-free D2 preread for VIPT lookups (8-bit VPN[7:0] RAM index on
    // preread; full registered linear address arrives in M/EX finalize cycle).
    input               vipt_preread,
    input         [7:0] vipt_preread_index,
    input               vipt_resolve_valid,
    input        [31:0] vipt_resolve_linear,
    output reg          vipt_hit,
    output reg   [31:0] vipt_physical_addr,
    output reg          vipt_writable,
    output reg          vipt_user,
    output reg          vipt_dirty,
    output              vipt_is_vga_mem,

    // Refill the sidecar after a registered demand hits the authoritative TLB.
    input               vipt_refill_valid,
    input        [19:0] vipt_refill_vpn,
    input        [19:0] vipt_refill_pfn,
    input               vipt_refill_writable,
    input               vipt_refill_user,
    input               vipt_refill_dirty,

    // Update interface (from page walker)
    input               update_valid,
    input        [19:0] update_vpn,     // Virtual page number
    input        [19:0] update_pfn,     // Physical frame number
    input               update_writable,
    input               update_user,
    input               update_dirty,

    // Invalidate all entries (on CR3 write)
    input               invalidate_all,

    // Invalidate every cached translation for one linear page (INVLPG).
    input               invalidate_page,
    input        [19:0] invalidate_vpn
);

// 32 sets x 2 ways (64 entries), one lookup port as on the i486: the registered
// lookup address carries walker, demand and prefetch requests in that priority.
// 2-way 32-deep MLABs keep authoritative TLB compact (-40 MLAB ALMs, -128 FFs)
// while the 512-entry 2-way M10K VIPT sidecar serves Stage-M demand lookups.
reg valid_q    [31:0][1:0];

reg lru [31:0];

localparam bit TRACE_PAGING_EN = 1'b0;

// Registered lookup address decomposition
wire [19:0] lookup_vpn = linear_addr[31:12];
wire [4:0]  lookup_set = lookup_vpn[4:0];        // Set index: VPN[4:0] (32 sets)
wire [14:0] lookup_tag = lookup_vpn[19:5];       // Tag: VPN[19:5] (15 bits)

// Walker refills always target the registered lookup address
// (paging_unit drives update_vpn from tlb_lookup_addr), so the lookup port's
// hit vector doubles as the refill's existing-entry match.
wire [4:0]  update_set = update_vpn[4:0];
wire [14:0] update_tag = update_vpn[19:5];
wire [4:0]  invalidate_set = invalidate_vpn[4:0];
wire        tlb_write = reset_n && !invalidate_all && !invalidate_page && update_valid;
wire        victim_way;

logic [14:0] lookup_tag_q [2];
logic [19:0] lookup_pfn_q [2];
logic        lookup_wr_q  [2];
logic        lookup_us_q  [2];
logic        lookup_dt_q  [2];
logic        lookup_vga_q [2];

// Quartus 17 does not apply ramstyle to memories declared inside a generate
// block (they stay as registers), so the two copies are written out flat.
// Each 39-bit x 32 copy fills two 32x20 Cyclone V MLABs completely.
`Z486_DISTRIBUTED_RAM reg [38:0] lookup_copy0 [0:31];
`Z486_DISTRIBUTED_RAM reg [38:0] lookup_copy1 [0:31];
wire update_is_vga = is_device_page(update_pfn);
always_ff @(posedge clk) begin
    if (tlb_write && !victim_way) begin
        lookup_copy0[update_set] <= {update_tag, update_pfn, update_writable, update_user, update_dirty, update_is_vga};
    end
    if (tlb_write && victim_way) begin
        lookup_copy1[update_set] <= {update_tag, update_pfn, update_writable, update_user, update_dirty, update_is_vga};
    end
end
assign {lookup_tag_q[0], lookup_pfn_q[0], lookup_wr_q[0], lookup_us_q[0], lookup_dt_q[0], lookup_vga_q[0]} = lookup_copy0[lookup_set];
assign {lookup_tag_q[1], lookup_pfn_q[1], lookup_wr_q[1], lookup_us_q[1], lookup_dt_q[1], lookup_vga_q[1]} = lookup_copy1[lookup_set];

// Hit detection - combinational, parallel comparison within selected set
wire hit0 = valid_q[lookup_set][0] && (lookup_tag_q[0] == lookup_tag);
wire hit1 = valid_q[lookup_set][1] && (lookup_tag_q[1] == lookup_tag);

// Compute device classification per way, in parallel with hit detection. This
// avoids putting the selected-PFN mux on cache request routing controls.
assign is_vga_mem = (hit0 && lookup_vga_q[0]) ||
                    (hit1 && lookup_vga_q[1]);

// Encode hit into 1-bit way index
wire hit_way = hit1 && !hit0;

// The D2 port uses one synchronous RAM read followed by an EX tag compare.
// It is maintained as an independent TLB: retaining a translation after the
// four-way TLB replaces it is valid until software executes INVLPG or reloads
// CR3, just as retaining it in any other TLB entry would be.
// 256 entries, direct-mapped on VPN[19:12]: one M10K, and no way select on
// the hit path (it feeds D2 issue through a direct load's hit). Fewer
// entries let a program's read and write pages collide (Quake: 32 entries
// cost 1.9%).
// Validity is an epoch tag stored with each entry, so the RAM holds it and no
// flip-flop array or 256:1 select does: an entry is valid when its epoch
// equals vipt_epoch. A CR3 write advances the epoch; INVLPG writes the
// INVALID code to its index. Live epochs run 0-14, so a wrap could revive an
// entry from 15 flushes earlier: a wrap (and reset, since the RAM keeps its
// contents) starts a scrub that writes INVALID to every index, and the
// sidecar reports misses until the scrub completes.
localparam integer VIPT_TLB_INDEX_BITS = 8;
localparam integer VIPT_TLB_ENTRIES = 1 << VIPT_TLB_INDEX_BITS;
localparam logic [3:0] VIPT_EPOCH_INVALID = 4'hF;
wire [VIPT_TLB_INDEX_BITS-1:0] vipt_refill_index = vipt_refill_vpn[7:0];
wire vipt_refill_write = vipt_refill_valid && !update_valid;
reg        vipt_hazard_r;
reg [3:0]  vipt_epoch;
reg        vipt_scrub;                 // sweeping INVALID over every index
reg [VIPT_TLB_INDEX_BITS-1:0] vipt_scrub_index;
// The write port: INVLPG, then a walker update, then a refill, then the scrub.
wire vipt_scrub_write = vipt_scrub && !invalidate_page && !update_valid &&
                        !vipt_refill_write;
// 2-way 512-entry M10K VIPT sidecar DTLB (256 sets x 2 ways, 2 M10Ks total):
// {epoch(4), VPN tag[19:8](12), PFN[19:0](20), writable(1), user(1), dirty(1), VGA(1)} = 40b
`Z486_BLOCK_RAM_NO_RW_CHECK reg [39:0] vipt_tlb_w0 [0:VIPT_TLB_ENTRIES-1];
`Z486_BLOCK_RAM_NO_RW_CHECK reg [39:0] vipt_tlb_w1 [0:VIPT_TLB_ENTRIES-1];
reg [39:0] vipt_tlb_q0, vipt_tlb_q1;
reg        vipt_rr_r;
wire       vipt_mutation = invalidate_all || invalidate_page || update_valid ||
                           vipt_refill_write || vipt_scrub_write;

always_ff @(posedge clk) begin
    if (vipt_preread) begin
        // Any simultaneous mutation conservatively poisons this preread. TLB
        // mutations are rare, and a false collision only takes the normal
        // authoritative lookup; avoiding the live index compares keeps D2 EA
        // formation out of this register input.
        vipt_hazard_r <= vipt_mutation;
        vipt_tlb_q0   <= vipt_tlb_w0[vipt_preread_index];
        vipt_tlb_q1   <= vipt_tlb_w1[vipt_preread_index];
    end else if (vipt_mutation) begin
        // A held preread no longer reflects the table.
        vipt_hazard_r <= 1'b1;
    end
end

always_ff @(posedge clk or negedge reset_n) begin
    if (!reset_n) begin
        vipt_epoch       <= 4'd0;
        vipt_scrub       <= 1'b1;
        vipt_scrub_index <= '0;
        vipt_rr_r        <= 1'b0;
    end else begin
        if (invalidate_all) begin
            vipt_epoch      <= (vipt_epoch == 4'd14) ? 4'd0 : vipt_epoch + 4'd1;
            if (vipt_epoch == 4'd14) begin
                // Restart: entries written since the scrub began may carry
                // epochs the wrap revives.
                vipt_scrub <= 1'b1;
                vipt_scrub_index <= '0;
            end
        end
        if (vipt_scrub_write && !(invalidate_all && vipt_epoch == 4'd14)) begin
            vipt_scrub_index <= vipt_scrub_index + 1'b1;
            if (&vipt_scrub_index)
                vipt_scrub <= 1'b0;
        end
        if (!invalidate_page && (update_valid || vipt_refill_write)) begin
            vipt_rr_r <= ~vipt_rr_r;
        end
    end
end

// Un-gated way matches strictly off local M10K + pure-FF vipt_probe_lin_r/vipt_epoch:
// completely severs m_first_cyc_r / ex_state / vipt_match_in_w / vipt_hazard_r from vipt_physical_addr -> dcache!
wire vipt_way0_hit = (vipt_tlb_q0[39:36] == vipt_epoch) &&
                     (vipt_tlb_q0[35:24] == vipt_resolve_linear[31:20]);
wire vipt_way1_hit = (vipt_tlb_q1[39:36] == vipt_epoch) &&
                     (vipt_tlb_q1[35:24] == vipt_resolve_linear[31:20]);
assign vipt_is_vga_mem = (vipt_way0_hit && vipt_tlb_q0[0]) || (vipt_way1_hit && vipt_tlb_q1[0]);

always_comb begin
    vipt_hit           = vipt_resolve_valid && !vipt_hazard_r && !vipt_scrub && (vipt_way0_hit || vipt_way1_hit);
    vipt_physical_addr = {vipt_way0_hit ? vipt_tlb_q0[23:4] : vipt_tlb_q1[23:4], vipt_resolve_linear[11:0]};
    // If both ways hold the same VPN (e.g., after a D-bit upgrade without INVLPG), OR picks the upgraded bit.
    vipt_writable      = (vipt_way0_hit && vipt_tlb_q0[3]) || (vipt_way1_hit && vipt_tlb_q1[3]);
    vipt_user          = (vipt_way0_hit && vipt_tlb_q0[2]) || (vipt_way1_hit && vipt_tlb_q1[2]);
    vipt_dirty         = (vipt_way0_hit && vipt_tlb_q0[1]) || (vipt_way1_hit && vipt_tlb_q1[1]);
end

wire [39:0] vipt_upd_entry    = {vipt_epoch, update_vpn[19:8], update_pfn,
                                 update_writable, update_user, update_dirty,
                                 update_is_vga};
wire [39:0] vipt_refill_entry = {vipt_epoch, vipt_refill_vpn[19:8],
                                 vipt_refill_pfn, vipt_refill_writable,
                                 vipt_refill_user, vipt_refill_dirty,
                                 is_device_page(vipt_refill_pfn)};

always_ff @(posedge clk) begin
    if (invalidate_page) begin
        vipt_tlb_w0[invalidate_vpn[7:0]] <= {VIPT_EPOCH_INVALID, 36'd0};
        vipt_tlb_w1[invalidate_vpn[7:0]] <= {VIPT_EPOCH_INVALID, 36'd0};
    end else if (update_valid) begin
        if (!vipt_rr_r) vipt_tlb_w0[update_vpn[7:0]] <= vipt_upd_entry;
        else            vipt_tlb_w1[update_vpn[7:0]] <= vipt_upd_entry;
    end else if (vipt_refill_write) begin
        if (!vipt_rr_r) vipt_tlb_w0[vipt_refill_index] <= vipt_refill_entry;
        else            vipt_tlb_w1[vipt_refill_index] <= vipt_refill_entry;
    end else if (vipt_scrub_write) begin
        vipt_tlb_w0[vipt_scrub_index] <= {VIPT_EPOCH_INVALID, 36'd0};
        vipt_tlb_w1[vipt_scrub_index] <= {VIPT_EPOCH_INVALID, 36'd0};
    end
end

// synthesis translate_off
// Reference: the flip-flop valid bits the epoch tag replaces (both ways).
reg [VIPT_TLB_ENTRIES-1:0] vipt_valid_ref0, vipt_valid_ref1;
reg                        vipt_valid_ref0_q, vipt_valid_ref1_q;
always_ff @(posedge clk) begin
    if (!reset_n) begin
        vipt_valid_ref0 <= '0;
        vipt_valid_ref1 <= '0;
    end else if (invalidate_all) begin
        vipt_valid_ref0 <= '0;
        vipt_valid_ref1 <= '0;
    end else if (invalidate_page) begin
        vipt_valid_ref0[invalidate_vpn[7:0]] <= 1'b0;
        vipt_valid_ref1[invalidate_vpn[7:0]] <= 1'b0;
    end else if (update_valid) begin
        if (!vipt_rr_r) vipt_valid_ref0[update_vpn[7:0]] <= 1'b1;
        else            vipt_valid_ref1[update_vpn[7:0]] <= 1'b1;
    end else if (vipt_refill_write) begin
        if (!vipt_rr_r) vipt_valid_ref0[vipt_refill_index] <= 1'b1;
        else            vipt_valid_ref1[vipt_refill_index] <= 1'b1;
    end
    if (vipt_preread) begin
        vipt_valid_ref0_q <= vipt_valid_ref0[vipt_preread_index];
        vipt_valid_ref1_q <= vipt_valid_ref1[vipt_preread_index];
    end
    if (reset_n && vipt_resolve_valid && !vipt_hazard_r && !vipt_scrub &&
        ((vipt_way0_hit && !vipt_valid_ref0_q) || (vipt_way1_hit && !vipt_valid_ref1_q)))
        $fatal(1, "sidecar hit on an entry the valid-bit reference rejects (linear %08x)",
               vipt_resolve_linear);
end
// synthesis translate_on

// Output signals - combinational
always_comb begin
    hit = hit0 | hit1;

    // Select physical address and attributes from matching entry
    physical_addr = {lookup_pfn_q[hit_way], linear_addr[11:0]};
    writable = lookup_wr_q[hit_way];
    user = lookup_us_q[hit_way];
    dirty = lookup_dt_q[hit_way];

    // If no hit, output linear address (will be overridden by page walker result)
    if (!hit) begin
        physical_addr = linear_addr;
        writable = 1'b1;
        user = 1'b0;
        dirty = 1'b0;
    end
end

// LRU victim selection for the update set (existing entry wins).
assign victim_way = hit0 ? 1'b0 :
                    hit1 ? 1'b1 :
                    lru[update_set];

// synthesis translate_off
always @(posedge clk)
    if (reset_n && update_valid && update_vpn != lookup_vpn)
        $fatal(1, "TLB refill vpn %05x differs from the registered lookup %05x",
               update_vpn, lookup_vpn);
// synthesis translate_on


// TLB state update and LRU management. Tag/PFN writes are in the MLAB
// copies above, enabled by tlb_write and victim_way.
integer s;
always_ff @(posedge clk or negedge reset_n) begin
    if (!reset_n) begin
        // Invalidate all entries on reset
        for (s = 0; s < 32; s = s + 1) begin
            valid_q[s][0] <= 1'b0;
            valid_q[s][1] <= 1'b0;
            lru[s]        <= 1'b0;
        end
    end else if (invalidate_all) begin
        // CR3 write - flush entire TLB
        for (s = 0; s < 32; s = s + 1) begin
            valid_q[s][0] <= 1'b0;
            valid_q[s][1] <= 1'b0;
            lru[s]        <= 1'b0;
        end
    end else if (invalidate_page) begin
        // INVLPG clears the whole set: dropping extra translations is always
        // legal, and it needs no tag compare (or tag copy) for a rare event.
        valid_q[invalidate_set][0] <= 1'b0;
        valid_q[invalidate_set][1] <= 1'b0;
    end else begin
        // Update LRU on hit (point away from accessed way in the hit set)
        if (hit) begin
            lru[lookup_set] <= !hit_way;
        end

        // Insert new entry from page walker
        if (update_valid) begin
            valid_q[update_set][victim_way] <= 1'b1;
            lru[update_set]                 <= !victim_way;

            // synthesis translate_off
            if (TRACE_PAGING_EN)
                $display("TLB UPDATE: vpn=%05x pfn=%05x writable=%b user=%b set=%0d victim_way=%0d",
                         update_vpn, update_pfn, update_writable, update_user, update_set, victim_way);
            // synthesis translate_on
        end
    end
end

endmodule
