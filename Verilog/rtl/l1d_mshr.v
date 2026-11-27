module l1d_mshr #(
    parameter int ADDR_WIDTH      = cache_pkg::SYS_ADDR_WIDTH,
    parameter int DATA_WIDTH      = cache_pkg::SYS_BEAT_WIDTH,
    parameter int LINE_BYTES      = cache_pkg::SYS_LINE_BYTES,
    parameter int MSHR_ENTRIES    = cache_pkg::L1_MSHR_ENTRIES,
    parameter int MSHR_SUB_SLOTS  = cache_pkg::L1_MSHR_SUB_SLOTS,
    parameter int LSU_TAG_WIDTH   = cache_pkg::L1_LSU_TAG_WIDTH
) (
    alloc,
    free,
    free_id,
    addr,
    is_write,
    lsu_tag,
    wdata,
    wb_full,
    l2_ack,
    clk,
    reset,
    m_hit,
    m_full,
    m_sub_full,
    m_sub_entry,
    m_id,
    m_addr,
    l2_req_valid,
    l2_req_id,
    l2_req_addr
);
    localparam OFFSET_WIDTH = $clog2(LINE_BYTES);
    localparam WORDS_PER_LINE = (LINE_BYTES * 8) / DATA_WIDTH;
    localparam WORD_SEL_WIDTH = $clog2(WORDS_PER_LINE);
    localparam BYTE_OFFSET_WIDTH = $clog2(DATA_WIDTH / 8);
    localparam BLOCK_ADDR_WIDTH = ADDR_WIDTH - OFFSET_WIDTH;
    localparam MSHR_ID_WIDTH = (MSHR_ENTRIES > 1) ? $clog2(MSHR_ENTRIES) : 1;

    // Sub-slot layout: [sub_valid(1b), is_write(1b), lsu_tag(LSU_TAG_WIDTH), word_offset(WORD_SEL_WIDTH), wdata(DATA_WIDTH)]
    localparam SLOT_WIDTH = 1 + 1 + LSU_TAG_WIDTH + WORD_SEL_WIDTH + DATA_WIDTH;
    localparam SUB_ENTRY_WIDTH = MSHR_SUB_SLOTS * SLOT_WIDTH;
    localparam BLOCK_ENTRY_WIDTH = BLOCK_ADDR_WIDTH + 2;

    input alloc;
    input free;
    input[MSHR_ID_WIDTH-1:0] free_id;
    input[ADDR_WIDTH-1:0] addr;
    input is_write;
    input[LSU_TAG_WIDTH-1:0] lsu_tag;
    input[DATA_WIDTH-1:0] wdata;
    input wb_full;
    input l2_ack;
    input clk;
    input reset;
    output m_hit;
    output m_full;
    output m_sub_full;
    output[SUB_ENTRY_WIDTH-1:0] m_sub_entry;
    output reg[MSHR_ID_WIDTH-1:0] m_id;
    output[ADDR_WIDTH-1:0] m_addr;
    output l2_req_valid;
    output[MSHR_ID_WIDTH-1:0] l2_req_id;
    output[ADDR_WIDTH-1:0] l2_req_addr;

    reg[SLOT_WIDTH-1:0] mshr_slot [0:MSHR_ENTRIES-1][0:MSHR_SUB_SLOTS-1];
    reg[BLOCK_ENTRY_WIDTH-1:0] mshr_block [0:MSHR_ENTRIES-1];

    localparam [1:0] INVALID     = 2'b00,
                     REQ_PENDING = 2'b01,
                     REQ_SENT    = 2'b10,
                     DONE        = 2'b11;

    wire [BLOCK_ADDR_WIDTH-1:0] in_block_addr = addr[ADDR_WIDTH-1 : OFFSET_WIDTH];
    wire [WORD_SEL_WIDTH-1:0] in_word_offset = addr[BYTE_OFFSET_WIDTH +: WORD_SEL_WIDTH];

    // Check full condition
    reg [MSHR_ENTRIES-1:0] entry_occupied;
    integer e_occ;
    always @(*) begin
        for (e_occ = 0; e_occ < MSHR_ENTRIES; e_occ = e_occ + 1) begin
            entry_occupied[e_occ] = (mshr_block[e_occ][1:0] != INVALID);
        end
    end
    assign m_full = &entry_occupied;

    // Check hit condition
    reg m_hit_reg;
    reg m_sub_full_reg;
    reg[MSHR_ID_WIDTH-1:0] m_hit_block;
    integer h_idx;
    always @(*) begin
        m_hit_reg      = 1'b0;
        m_sub_full_reg = 1'b0;
        m_hit_block    = {MSHR_ID_WIDTH{1'b0}};
        for (h_idx = 0; h_idx < MSHR_ENTRIES; h_idx = h_idx + 1) begin
            if (mshr_block[h_idx][BLOCK_ENTRY_WIDTH-1:2] == in_block_addr && mshr_block[h_idx][1:0] != INVALID) begin
                m_hit_reg      = 1'b1;
                m_sub_full_reg = mshr_slot[h_idx][0][SLOT_WIDTH-1] && mshr_slot[h_idx][1][SLOT_WIDTH-1];
                m_hit_block    = h_idx[MSHR_ID_WIDTH-1:0];
            end
        end
    end
    assign m_hit      = m_hit_reg;
    assign m_sub_full = m_sub_full_reg;

    // Extract word offset of slot 0 for m_addr
    wire [WORD_SEL_WIDTH-1:0] s0_word_offset = mshr_slot[free_id][0][DATA_WIDTH +: WORD_SEL_WIDTH];
    assign m_addr = {mshr_block[free_id][BLOCK_ENTRY_WIDTH-1:2], s0_word_offset, {BYTE_OFFSET_WIDTH{1'b0}}};

    // Find first free entry
    reg first_free_found;
    reg[MSHR_ID_WIDTH-1:0] first_free_id;
    integer ff_i;
    always @(*) begin
        first_free_found = 1'b0;
        first_free_id    = {MSHR_ID_WIDTH{1'b0}};
        for (ff_i = 0; ff_i < MSHR_ENTRIES; ff_i = ff_i + 1) begin
            if (!first_free_found && mshr_block[ff_i][1:0] == INVALID) begin
                first_free_found = 1'b1;
                first_free_id    = ff_i[MSHR_ID_WIDTH-1:0];
            end
        end
    end

    // Round-Robin Request Picker
    reg [MSHR_ID_WIDTH-1:0] rr_pointer;
    reg                     rr_found;
    reg [MSHR_ID_WIDTH-1:0] rr_pick;
    integer r_i;
    reg [MSHR_ID_WIDTH-1:0] cand_idx;
    always @(*) begin
        rr_found = 1'b0;
        rr_pick  = {MSHR_ID_WIDTH{1'b0}};
        for (r_i = 0; r_i < MSHR_ENTRIES; r_i = r_i + 1) begin
            cand_idx = rr_pointer + r_i[MSHR_ID_WIDTH-1:0];
            if (!rr_found && mshr_block[cand_idx][1:0] == REQ_PENDING) begin
                rr_found = 1'b1;
                rr_pick  = cand_idx;
            end
        end
    end

    // Hold selected request steady until l2_ack
    reg                     req_locked;
    reg [MSHR_ID_WIDTH-1:0] req_locked_id;
    wire                    cur_found = req_locked | rr_found;
    wire [MSHR_ID_WIDTH-1:0] cur_pick  = req_locked ? req_locked_id : rr_pick;

    wire [SLOT_WIDTH-1:0] new_slot_entry = {1'b1, is_write, lsu_tag, in_word_offset, wdata};

    integer s, b;
    always @(posedge clk) begin
        if (reset) begin
            for (b = 0; b < MSHR_ENTRIES; b = b + 1) begin
                mshr_block[b] <= {BLOCK_ENTRY_WIDTH{1'b0}};
                for (s = 0; s < MSHR_SUB_SLOTS; s = s + 1) begin
                    mshr_slot[b][s] <= {SLOT_WIDTH{1'b0}};
                end
            end
            m_id          <= {MSHR_ID_WIDTH{1'b0}};
            rr_pointer    <= {MSHR_ID_WIDTH{1'b0}};
            req_locked    <= 1'b0;
            req_locked_id <= {MSHR_ID_WIDTH{1'b0}};
        end else begin
            if (alloc) begin
                if (m_hit_reg) begin
                    m_id <= m_hit_block;
                    if (!m_sub_full_reg) begin
                        if (!mshr_slot[m_hit_block][0][SLOT_WIDTH-1])
                            mshr_slot[m_hit_block][0] <= new_slot_entry;
                        else
                            mshr_slot[m_hit_block][1] <= new_slot_entry;
                    end
                end else if (!m_full) begin
                    mshr_block[first_free_id]   <= {in_block_addr, REQ_PENDING};
                    mshr_slot[first_free_id][0] <= new_slot_entry;
                    m_id <= first_free_id;
                end
            end
            if (free) begin
                mshr_block[free_id][1:0] <= INVALID;
                mshr_slot[free_id][0][SLOT_WIDTH-1] <= 1'b0;
                mshr_slot[free_id][1][SLOT_WIDTH-1] <= 1'b0;
            end
            if (cur_found && l2_ack && !wb_full) begin
                mshr_block[cur_pick][1:0] <= REQ_SENT;
                rr_pointer                <= cur_pick + 1'b1;
                req_locked                <= 1'b0;
            end else if (!req_locked && rr_found) begin
                req_locked    <= 1'b1;
                req_locked_id <= rr_pick;
            end
        end
    end

    assign m_sub_entry  = {mshr_slot[free_id][1], mshr_slot[free_id][0]};
    assign l2_req_valid = wb_full ? 1'b0 : cur_found;
    assign l2_req_id    = cur_pick;
    assign l2_req_addr  = {mshr_block[cur_pick][BLOCK_ENTRY_WIDTH-1:2], {OFFSET_WIDTH{1'b0}}};

endmodule
