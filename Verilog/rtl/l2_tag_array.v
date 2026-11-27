// =============================================================================
// l2_tag_array.v  --  L2 Tag Array
//
// Derived from l1d_tag_array.v and retargeted to the L2 geometry
// (cache_pkg::L2_CACHE_BYTES / cache_pkg::L2_NUM_WAYS).
//
//   2 KB baseline : 4 sets  x 8 ways, TAG_WIDTH = 8
//   8 KB scaled   : 16 sets x 8 ways, TAG_WIDTH = 6
//
// Behaviour:
//   * ENABLE = 1: `tag` is compared against all NUM_WAYS ways of `set_idx` in
//     parallel and DIRTY / HIT / HIT_BLOCK_IDX / VICTIM_TAG / SET_VALID are
//     registered on the next posedge (1-cycle latency). ENABLE = 0: all
//     registered outputs hold their previous value.
//   * Lookups see the metadata as it was BEFORE a FILL_EN / WRITE_EN that is
//     issued in the same cycle (read-before-write).
//   * FILL_EN  : stores tag, Valid <= 1, Dirty <= write_en.
//   * WRITE_EN : Dirty <= 1 on block_idx, tag untouched (no effect with FILL_EN).
//   * Reset (synchronous): clears the Valid bits and the output registers only.
//     Tag and Dirty payload are NOT in the reset loop; they are always written
//     together with Valid, and every read of them is qualified by Valid.
//
// Per-way layout: {tag[TAG_WIDTH-1:0], valid, dirty}
// =============================================================================
module l2_tag_array #(
    parameter int ADDR_WIDTH  = cache_pkg::SYS_ADDR_WIDTH,
    parameter int CACHE_BYTES = cache_pkg::L2_CACHE_BYTES,
    parameter int NUM_WAYS    = cache_pkg::L2_NUM_WAYS,
    parameter int LINE_BYTES  = cache_pkg::SYS_LINE_BYTES
) (
    tag,
    set_idx,
    fill_en,
    write_en,
    enable,
    block_idx,
    clk,
    reset,
    dirty,
    hit,
    hit_block_idx,
    victim_tag,
    set_valid
);
    localparam NUM_SETS = CACHE_BYTES / (NUM_WAYS * LINE_BYTES);
    localparam OFFSET_WIDTH = $clog2(LINE_BYTES);
    localparam SET_IDX_WIDTH = (NUM_SETS > 1) ? $clog2(NUM_SETS) : 1;
    localparam WAY_IDX_WIDTH = (NUM_WAYS > 1) ? $clog2(NUM_WAYS) : 1;
    localparam TAG_WIDTH = ADDR_WIDTH - SET_IDX_WIDTH - OFFSET_WIDTH;
    localparam META_WIDTH = TAG_WIDTH + 2; // {tag[TAG_WIDTH-1:0], valid, dirty}

    input[TAG_WIDTH-1:0] tag;
    input[SET_IDX_WIDTH-1:0] set_idx;
    input fill_en;
    input write_en;
    input enable;
    input[WAY_IDX_WIDTH-1:0] block_idx;
    input clk;
    input reset;
    output reg dirty;
    output reg hit;
    output reg[WAY_IDX_WIDTH-1:0] hit_block_idx;
    output reg[TAG_WIDTH-1:0] victim_tag;
    output reg [NUM_WAYS-1:0] set_valid;

    // Metadata: NUM_SETS sets x NUM_WAYS ways x META_WIDTH bits
    // Layout: {tag[TAG_WIDTH-1:0], valid, dirty}
    reg [META_WIDTH-1:0] metadata [0:NUM_SETS-1][0:NUM_WAYS-1];

    // Parallel way-matching (combinational, registered below)
    reg [NUM_WAYS-1:0] way_hit;
    reg [WAY_IDX_WIDTH-1:0] way_hit_idx;
    integer w;
    always @(*) begin
        way_hit     = {NUM_WAYS{1'b0}};
        way_hit_idx = {WAY_IDX_WIDTH{1'b0}};
        for (w = NUM_WAYS - 1; w >= 0; w = w - 1) begin
            if (metadata[set_idx][w][1] && (metadata[set_idx][w][META_WIDTH-1:2] == tag)) begin
                way_hit[w]  = 1'b1;
                way_hit_idx = w[WAY_IDX_WIDTH-1:0];
            end
        end
    end

    integer s, b;
    always @(posedge clk) begin
        if (reset) begin
            dirty         <= 1'b0;
            hit           <= 1'b0;
            hit_block_idx <= {WAY_IDX_WIDTH{1'b0}};
            victim_tag    <= {TAG_WIDTH{1'b0}};
            set_valid     <= {NUM_WAYS{1'b0}};
            // Only the Valid bit is cleared; tag/dirty payload is excluded.
            for (s = 0; s < NUM_SETS; s = s + 1) begin
                for (b = 0; b < NUM_WAYS; b = b + 1) begin
                    metadata[s][b][1] <= 1'b0;
                end
            end
        end else begin
            if (fill_en) begin
                metadata[set_idx][block_idx] <= {tag, 1'b1, write_en};
            end else if (write_en) begin
                metadata[set_idx][block_idx][0] <= 1'b1;
            end

            if (enable) begin
                for (b = 0; b < NUM_WAYS; b = b + 1) begin
                    set_valid[b] <= metadata[set_idx][b][1];
                end
                victim_tag    <= metadata[set_idx][block_idx][META_WIDTH-1:2];
                hit           <= |way_hit;
                hit_block_idx <= way_hit_idx;
                dirty         <= metadata[set_idx][block_idx][1] & metadata[set_idx][block_idx][0];
            end
        end
    end

endmodule
