module l1d_write_buffer #(
    parameter int ADDR_WIDTH = cache_pkg::SYS_ADDR_WIDTH,
    parameter int DATA_WIDTH = cache_pkg::SYS_BEAT_WIDTH,
    parameter int LINE_BYTES = cache_pkg::SYS_LINE_BYTES,
    parameter int WB_ENTRIES = cache_pkg::L1_WB_ENTRIES
) (
    wb_push,
    wb_waddr,
    wb_wdata,
    snoop_addr,
    l2_wr_ack,
    clk,
    reset,
    wb_full,
    wb_hit,
    wb_snoop_data,
    l2_wr_ready,
    l2_wr_addr,
    l2_wr_data,
    l2_wr_last
);
    localparam OFFSET_WIDTH  = $clog2(LINE_BYTES);
    localparam BLOCK_ADDR_WIDTH = ADDR_WIDTH - OFFSET_WIDTH;
    localparam WORDS_PER_LINE = (LINE_BYTES * 8) / DATA_WIDTH;
    localparam WORD_SEL_WIDTH = $clog2(WORDS_PER_LINE);
    localparam BYTE_OFFSET_WIDTH = $clog2(DATA_WIDTH / 8);
    localparam LINE_DATA_WIDTH = LINE_BYTES * 8;
    localparam WB_ID_WIDTH = (WB_ENTRIES > 1) ? $clog2(WB_ENTRIES) : 1;
    localparam PTR_WIDTH = WB_ID_WIDTH + 1;
    localparam [WORD_SEL_WIDTH-1:0] LAST_BEAT = WORD_SEL_WIDTH'(WORDS_PER_LINE - 1);

    input wb_push;
    input[ADDR_WIDTH-1:0] wb_waddr;
    input[DATA_WIDTH-1:0] wb_wdata;
    input[ADDR_WIDTH-1:0] snoop_addr;
    input l2_wr_ack;
    input clk;
    input reset;
    output wb_full;
    output reg wb_hit;
    output reg [DATA_WIDTH-1:0] wb_snoop_data;
    output l2_wr_ready;
    output[ADDR_WIDTH-1:0] l2_wr_addr;
    output[DATA_WIDTH-1:0] l2_wr_data;
    output l2_wr_last;

    reg[BLOCK_ADDR_WIDTH-1:0] addr[0:WB_ENTRIES-1];
    reg[LINE_DATA_WIDTH-1:0]  data[0:WB_ENTRIES-1];
    reg[WB_ENTRIES-1:0] entry_valid;

    reg[PTR_WIDTH-1:0] head, tail;
    reg[WORD_SEL_WIDTH-1:0] push_beat, drain_beat;

    integer s;
    always @(posedge clk) begin
        if (reset) begin
            for (s = 0; s < WB_ENTRIES; s = s + 1) begin
                addr[s] <= {BLOCK_ADDR_WIDTH{1'b0}};
            end
            entry_valid <= {WB_ENTRIES{1'b0}};
            head <= {PTR_WIDTH{1'b0}};
            tail <= {PTR_WIDTH{1'b0}};
            push_beat <= {WORD_SEL_WIDTH{1'b0}};
            drain_beat <= {WORD_SEL_WIDTH{1'b0}};
        end else begin
            if (wb_push) begin
                data[tail[WB_ID_WIDTH-1:0]][push_beat * DATA_WIDTH +: DATA_WIDTH] <= wb_wdata;

                if (push_beat == LAST_BEAT) begin
                    push_beat <= {WORD_SEL_WIDTH{1'b0}};
                    entry_valid[tail[WB_ID_WIDTH-1:0]] <= 1'b1;
                    addr[tail[WB_ID_WIDTH-1:0]] <= wb_waddr[ADDR_WIDTH-1 : OFFSET_WIDTH];
                    tail <= tail + 1'b1;
                end else begin
                    push_beat <= push_beat + 1'b1;
                end
            end
            if (l2_wr_ack && l2_wr_ready) begin
                if (drain_beat == LAST_BEAT) begin
                    drain_beat <= {WORD_SEL_WIDTH{1'b0}};
                    entry_valid[head[WB_ID_WIDTH-1:0]] <= 1'b0;
                    head <= head + 1'b1;
                end else begin
                    drain_beat <= drain_beat + 1'b1;
                end
            end
        end
    end

    wire [BLOCK_ADDR_WIDTH-1:0] in_snoop_block = snoop_addr[ADDR_WIDTH-1 : OFFSET_WIDTH];
    wire [WORD_SEL_WIDTH-1:0]   in_snoop_word  = snoop_addr[BYTE_OFFSET_WIDTH +: WORD_SEL_WIDTH];

    integer sn_i;
    reg [WB_ID_WIDTH-1:0] sn_idx;
    always @(*) begin
        wb_hit        = 1'b0;
        wb_snoop_data = {DATA_WIDTH{1'b0}};
        for (sn_i = 1; sn_i <= WB_ENTRIES; sn_i = sn_i + 1) begin
            sn_idx = tail[WB_ID_WIDTH-1:0] - sn_i[WB_ID_WIDTH-1:0];
            if (!wb_hit && entry_valid[sn_idx] && (addr[sn_idx] == in_snoop_block)) begin
                wb_hit        = 1'b1;
                wb_snoop_data = data[sn_idx][in_snoop_word * DATA_WIDTH +: DATA_WIDTH];
            end
        end
    end

    // Output Signals
    assign wb_full     = (head[PTR_WIDTH-1] != tail[PTR_WIDTH-1]) && (head[WB_ID_WIDTH-1:0] == tail[WB_ID_WIDTH-1:0]);
    assign l2_wr_ready = |entry_valid;
    assign l2_wr_last  = (drain_beat == LAST_BEAT);
    assign l2_wr_data  = data[head[WB_ID_WIDTH-1:0]][drain_beat * DATA_WIDTH +: DATA_WIDTH];
    assign l2_wr_addr  = l2_wr_ready ? {addr[head[WB_ID_WIDTH-1:0]], {OFFSET_WIDTH{1'b0}}} : {ADDR_WIDTH{1'b0}};

endmodule
