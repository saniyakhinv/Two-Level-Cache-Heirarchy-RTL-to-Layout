// =============================================================================
// l2_data_array.v  --  L2 Data Array
//
// Derived from l1d_data_array.v and retargeted to the L2 geometry
// (cache_pkg::L2_CACHE_BYTES / cache_pkg::L2_NUM_WAYS).
//
//   2 KB baseline : 4 sets  x 8 ways x 8 beats x 64 b   (SET_IDX_WIDTH = 2)
//   8 KB scaled   : 16 sets x 8 ways x 8 beats x 64 b   (SET_IDX_WIDTH = 4)
//
// Behaviour (cycle 0 = first cycle with enable && line_mode):
//   * Single-beat access (line_mode = 0): the 8B word is picked by
//     block_offset[5:3]. A read registers `data` on the next edge.
//   * LINE_MODE read : beat 0 is read at the edge ending cycle 0, beat k at the
//     edge ending cycle k, so `data` carries beats 0..7 in cycles 1..8.
//     `ack` rises together with beat 7 (cycle 8). `enable`/`block_offset` are
//     ignored once the burst is running.
//   * LINE_MODE write: beat 0 is committed at the edge ending cycle 0.
//     Every later beat is committed only on a cycle where write_en is high
//     (write_en acts as the per-beat valid), so a stalled source simply pauses
//     the burst. `ack` is registered at the edge that commits beat 7.
//   * Reset: control registers and the `data` output register only. The `mem`
//     payload is deliberately NOT in the reset loop.
// =============================================================================
module l2_data_array #(
    parameter int ADDR_WIDTH  = cache_pkg::SYS_ADDR_WIDTH,
    parameter int DATA_WIDTH  = cache_pkg::SYS_BEAT_WIDTH,
    parameter int CACHE_BYTES = cache_pkg::L2_CACHE_BYTES,
    parameter int NUM_WAYS    = cache_pkg::L2_NUM_WAYS,
    parameter int LINE_BYTES  = cache_pkg::SYS_LINE_BYTES
) (
    set_idx,
    block_offset,
    write_en,
    enable,
    write_data,
    block_idx,
    line_mode,
    clk,
    reset,
    data,
    ack,
    busy
);
    localparam NUM_SETS = CACHE_BYTES / (NUM_WAYS * LINE_BYTES);
    localparam OFFSET_WIDTH = $clog2(LINE_BYTES);
    localparam SET_IDX_WIDTH = (NUM_SETS > 1) ? $clog2(NUM_SETS) : 1;
    localparam WAY_IDX_WIDTH = (NUM_WAYS > 1) ? $clog2(NUM_WAYS) : 1;
    localparam WORDS_PER_LINE = (LINE_BYTES * 8) / DATA_WIDTH;
    localparam WORD_SEL_WIDTH = $clog2(WORDS_PER_LINE);
    localparam BYTE_OFFSET_WIDTH = $clog2(DATA_WIDTH / 8);
    localparam [WORD_SEL_WIDTH-1:0] LAST_BEAT = WORD_SEL_WIDTH'(WORDS_PER_LINE - 1);

    input[SET_IDX_WIDTH-1:0] set_idx;
    /* verilator lint_off UNUSEDSIGNAL */
    input[OFFSET_WIDTH-1:0] block_offset;
    /* verilator lint_on UNUSEDSIGNAL */
    input write_en;
    input enable;
    input[DATA_WIDTH-1:0] write_data;
    input[WAY_IDX_WIDTH-1:0] block_idx;
    input line_mode;
    input clk;
    input reset;
    output reg[DATA_WIDTH-1:0] data;
    output reg ack;
    output busy;

    reg [DATA_WIDTH-1:0] mem [0:NUM_SETS-1][0:NUM_WAYS-1][0:WORDS_PER_LINE-1];

    // Internal signals for multi-cycle read/write
    reg [WORD_SEL_WIDTH-1:0] beat_cnt;
    reg busy_reg;

    // Latched request for the duration of a LINE_MODE burst
    reg [WAY_IDX_WIDTH-1:0] latched_block;
    reg [SET_IDX_WIDTH-1:0] latched_set;
    reg latched_we;

    assign busy = busy_reg;

    wire [WORD_SEL_WIDTH-1:0] word_idx = block_offset[BYTE_OFFSET_WIDTH +: WORD_SEL_WIDTH];

    always @(posedge clk) begin
        if (reset) begin
            data          <= {DATA_WIDTH{1'b0}};
            beat_cnt      <= {WORD_SEL_WIDTH{1'b0}};
            busy_reg      <= 1'b0;
            latched_block <= {WAY_IDX_WIDTH{1'b0}};
            latched_set   <= {SET_IDX_WIDTH{1'b0}};
            latched_we    <= 1'b0;
            ack           <= 1'b0;
        end else if (!busy_reg) begin
            ack <= 1'b0;
            if (enable) begin
                if (!line_mode) begin
                    if (write_en)
                        mem[set_idx][block_idx][word_idx] <= write_data;
                    else
                        data <= mem[set_idx][block_idx][word_idx];
                end else begin
                    // Beat 0 is handled in this first cycle; counter resumes at 1.
                    busy_reg      <= 1'b1;
                    beat_cnt      <= {{(WORD_SEL_WIDTH-1){1'b0}}, 1'b1};
                    latched_block <= block_idx;
                    latched_set   <= set_idx;
                    latched_we    <= write_en;

                    if (write_en)
                        mem[set_idx][block_idx][{WORD_SEL_WIDTH{1'b0}}] <= write_data;
                    else
                        data <= mem[set_idx][block_idx][{WORD_SEL_WIDTH{1'b0}}];
                end
            end
        end else begin
            if (latched_we) begin
                // Multi-cycle line write: one beat per cycle while write_en is high
                if (write_en) begin
                    mem[latched_set][latched_block][beat_cnt] <= write_data;
                    if (beat_cnt == LAST_BEAT) begin
                        busy_reg <= 1'b0;
                        beat_cnt <= {WORD_SEL_WIDTH{1'b0}};
                        ack      <= 1'b1;
                    end else begin
                        beat_cnt <= beat_cnt + 1'b1;
                    end
                end
            end else begin
                // Multi-cycle line read / EVICT (1 beat per cycle)
                data <= mem[latched_set][latched_block][beat_cnt];
                if (beat_cnt == LAST_BEAT) begin
                    busy_reg <= 1'b0;
                    beat_cnt <= {WORD_SEL_WIDTH{1'b0}};
                    ack      <= 1'b1;
                end else begin
                    beat_cnt <= beat_cnt + 1'b1;
                end
            end
        end
    end

endmodule
