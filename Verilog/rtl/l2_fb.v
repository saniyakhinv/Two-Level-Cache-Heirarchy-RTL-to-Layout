module l2_fill_buffer #(
    parameter int DATA_WIDTH = cache_pkg::SYS_BEAT_WIDTH,
    parameter int LINE_BYTES = cache_pkg::SYS_LINE_BYTES,
    parameter int FB_ENTRIES = cache_pkg::L2_MSHR_ENTRIES
) (
    mem_resp_ready,
    mem_resp_data,
    mem_resp_id,
    mem_last,
    rd_beat_idx,
    fb_ack,
    clk,
    reset,
    fb_valid,
    fb_ready_id,
    fb_data,
    fb_empty,
    fb_full
);
    localparam WORDS_PER_LINE = (LINE_BYTES * 8) / DATA_WIDTH;
    localparam WORD_SEL_WIDTH = $clog2(WORDS_PER_LINE);
    localparam FB_ID_WIDTH = (FB_ENTRIES > 1) ? $clog2(FB_ENTRIES) : 1;
    localparam COUNT_WIDTH = $clog2(FB_ENTRIES + 1);
    localparam [COUNT_WIDTH-1:0] FULL_THRESH = COUNT_WIDTH'(((FB_ENTRIES * 3) / 4));

    input mem_resp_ready;
    input[DATA_WIDTH-1:0] mem_resp_data;
    input[FB_ID_WIDTH-1:0] mem_resp_id;
    input mem_last;
    input[WORD_SEL_WIDTH-1:0] rd_beat_idx;
    input fb_ack;
    input clk;
    input reset;
    output fb_valid;
    output[FB_ID_WIDTH-1:0] fb_ready_id;
    output[DATA_WIDTH-1:0] fb_data;
    output fb_empty;
    output fb_full;

    reg [DATA_WIDTH-1:0] data [0:FB_ENTRIES-1][0:WORDS_PER_LINE-1];
    reg [WORD_SEL_WIDTH-1:0] counter [0:FB_ENTRIES-1];
    reg [FB_ENTRIES-1:0] entry_valid;

    // Round-Robin Arbitrer for Transfer to L1D
    reg [FB_ID_WIDTH-1:0] rr_pointer;
    reg rr_found;
    reg [FB_ID_WIDTH-1:0] rr_pick;
    integer r_i;
    reg [FB_ID_WIDTH-1:0] cand_idx;
    always @(*) begin
        rr_found = 1'b0;
        rr_pick  = {FB_ID_WIDTH{1'b0}};
        for (r_i = 0; r_i < FB_ENTRIES; r_i = r_i + 1) begin
            cand_idx = rr_pointer + r_i[FB_ID_WIDTH-1:0];
            if (!rr_found && entry_valid[cand_idx]) begin
                rr_found = 1'b1;
                rr_pick  = cand_idx;
            end
        end
    end

    reg drain_locked;
    reg [FB_ID_WIDTH-1:0] locked_id;
    wire [FB_ID_WIDTH-1:0] active_id = drain_locked ? locked_id : rr_pick;

    integer s;
    always @(posedge clk) begin
        if (reset) begin
            for (s = 0; s < FB_ENTRIES; s = s + 1) begin
                counter[s] <= {WORD_SEL_WIDTH{1'b0}};
            end
            entry_valid  <= {FB_ENTRIES{1'b0}};
            rr_pointer   <= {FB_ID_WIDTH{1'b0}};
            locked_id    <= {FB_ID_WIDTH{1'b0}};
            drain_locked <= 1'b0;
        end else begin
            if (mem_resp_ready) begin
                data[mem_resp_id][counter[mem_resp_id]] <= mem_resp_data;
                if (mem_last) begin
                    counter[mem_resp_id] <= {WORD_SEL_WIDTH{1'b0}};
                    entry_valid[mem_resp_id] <= 1'b1;
                end else begin
                    counter[mem_resp_id] <= counter[mem_resp_id] + 1'b1;
                end
            end
            if (fb_ack && fb_valid) begin
                entry_valid[active_id] <= 1'b0;
                rr_pointer   <= active_id + 1'b1;
                drain_locked <= 1'b0;
            end else if (!drain_locked && rr_found) begin
                drain_locked <= 1'b1;
                locked_id    <= rr_pick;
            end
        end
    end

    // Status Signals
    assign fb_valid = |entry_valid;
    assign fb_empty = ~fb_valid;

    integer vc_i;
    reg [COUNT_WIDTH-1:0] valid_count;
    always @(*) begin
        valid_count = {COUNT_WIDTH{1'b0}};
        for (vc_i = 0; vc_i < FB_ENTRIES; vc_i = vc_i + 1) begin
            valid_count = valid_count + {{(COUNT_WIDTH-1){1'b0}}, entry_valid[vc_i]};
        end
    end
    assign fb_full = (valid_count >= FULL_THRESH);

    assign fb_data     = fb_valid ? data[active_id][rd_beat_idx] : {DATA_WIDTH{1'b0}};
    assign fb_ready_id = fb_valid ? active_id : {FB_ID_WIDTH{1'b0}};

endmodule
