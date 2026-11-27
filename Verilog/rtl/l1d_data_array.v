module l1d_data_array #(
    parameter int ADDR_WIDTH  = cache_pkg::SYS_ADDR_WIDTH,
    parameter int DATA_WIDTH  = cache_pkg::SYS_BEAT_WIDTH,
    parameter int CACHE_BYTES = cache_pkg::L1_CACHE_BYTES,
    parameter int NUM_WAYS    = cache_pkg::L1_NUM_WAYS,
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
    input[OFFSET_WIDTH-1:0] block_offset;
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

    // Internal Signals for Multi-Cycle Read/Write
    reg [WORD_SEL_WIDTH-1:0] beat_cnt;
    reg busy_reg;
    
    // Latch the inputs for line_mode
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
                // Multi-cycle EVICT read (1 beat per cycle)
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
