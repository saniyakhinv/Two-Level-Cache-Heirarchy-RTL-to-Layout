module l1d_controller #(
    parameter int ADDR_WIDTH      = cache_pkg::SYS_ADDR_WIDTH,
    parameter int DATA_WIDTH      = cache_pkg::SYS_BEAT_WIDTH,
    parameter int CACHE_BYTES     = cache_pkg::L1_CACHE_BYTES,
    parameter int NUM_WAYS        = cache_pkg::L1_NUM_WAYS,
    parameter int LINE_BYTES      = cache_pkg::SYS_LINE_BYTES,
    parameter int MSHR_ENTRIES    = cache_pkg::L1_MSHR_ENTRIES,
    parameter int MSHR_SUB_SLOTS  = cache_pkg::L1_MSHR_SUB_SLOTS,
    parameter int LSU_TAG_WIDTH   = cache_pkg::L1_LSU_TAG_WIDTH
) (
    req_valid,
    req_we,
    req_addr,
    req_tag,
    req_wdata,
    req_ready,
    resp_valid,
    resp_tag,
    resp_data,
    data,
    ack,
    busy,
    da_set_idx,
    da_block_offset,
    da_block_idx,
    da_write_en,
    da_enable,
    da_line_mode,
    da_write_data,
    dirty,
    hit,
    hit_block_idx,
    victim_tag,
    set_valid,
    ta_tag,
    ta_set_idx,
    ta_fill_en,
    ta_write_en,
    ta_enable,
    ta_block_idx,
    victim_block_idx,
    plru_set_idx,
    plru_update,
    plru_block_idx,
    m_hit,
    m_full,
    m_sub_full,
    m_id,
    m_addr,
    m_sub_entry,
    mshr_alloc,
    mshr_free,
    mshr_free_id,
    mshr_addr,
    mshr_is_write,
    mshr_lsu_tag,
    mshr_wdata,
    fb_empty,
    fb_full,
    fb_valid,
    fb_ready_id,
    fb_data,
    rd_beat_idx,
    fb_ack,
    wb_full,
    wb_hit,
    wb_snoop_data,
    wb_push,
    wb_waddr,
    wb_wdata,
    snoop_addr,
    clk,
    reset
);
    localparam NUM_SETS = CACHE_BYTES / (NUM_WAYS * LINE_BYTES);
    localparam OFFSET_WIDTH = $clog2(LINE_BYTES);
    localparam SET_IDX_WIDTH = (NUM_SETS > 1) ? $clog2(NUM_SETS) : 1;
    localparam WAY_IDX_WIDTH = (NUM_WAYS > 1) ? $clog2(NUM_WAYS) : 1;
    localparam TAG_WIDTH = ADDR_WIDTH - SET_IDX_WIDTH - OFFSET_WIDTH;
    localparam WORDS_PER_LINE = (LINE_BYTES * 8) / DATA_WIDTH;
    localparam WORD_SEL_WIDTH = $clog2(WORDS_PER_LINE);
    localparam BYTE_OFFSET_WIDTH = $clog2(DATA_WIDTH / 8);
    localparam BLOCK_ADDR_WIDTH = ADDR_WIDTH - OFFSET_WIDTH;
    localparam MSHR_ID_WIDTH = (MSHR_ENTRIES > 1) ? $clog2(MSHR_ENTRIES) : 1;
    localparam SLOT_WIDTH = 1 + 1 + LSU_TAG_WIDTH + WORD_SEL_WIDTH + DATA_WIDTH;
    localparam SUB_ENTRY_WIDTH = MSHR_SUB_SLOTS * SLOT_WIDTH;
    localparam [WORD_SEL_WIDTH-1:0] LAST_BEAT = WORD_SEL_WIDTH'(WORDS_PER_LINE - 1);
    localparam [WORD_SEL_WIDTH:0]   EVICT_TOTAL_BEATS = (WORD_SEL_WIDTH+1)'(WORDS_PER_LINE);

    // CPU / LSU
    input req_valid;
    input req_we;
    input [ADDR_WIDTH-1:0] req_addr;
    input [LSU_TAG_WIDTH-1:0] req_tag;
    input [DATA_WIDTH-1:0] req_wdata;
    output reg req_ready;
    output reg resp_valid;
    output reg [LSU_TAG_WIDTH-1:0] resp_tag;
    output reg [DATA_WIDTH-1:0] resp_data;

    // Data Array
    input[DATA_WIDTH-1:0] data;
    input ack;
    input busy;
    output reg [SET_IDX_WIDTH-1:0] da_set_idx;
    output reg [OFFSET_WIDTH-1:0] da_block_offset;
    output reg [WAY_IDX_WIDTH-1:0] da_block_idx;
    output reg da_write_en;
    output reg da_enable;
    output reg da_line_mode;
    output reg [DATA_WIDTH-1:0] da_write_data;

    // Tag Array
    input dirty;
    input hit;
    input [WAY_IDX_WIDTH-1:0] hit_block_idx;
    input [TAG_WIDTH-1:0] victim_tag;
    input [NUM_WAYS-1:0] set_valid;
    output reg [TAG_WIDTH-1:0] ta_tag;
    output reg [SET_IDX_WIDTH-1:0] ta_set_idx;
    output reg ta_fill_en;
    output reg ta_write_en;
    output reg ta_enable;
    output reg [WAY_IDX_WIDTH-1:0] ta_block_idx;

    // PLRU
    input [WAY_IDX_WIDTH-1:0] victim_block_idx;
    output reg [SET_IDX_WIDTH-1:0] plru_set_idx;
    output reg plru_update;
    output reg [WAY_IDX_WIDTH-1:0] plru_block_idx;

    // MSHR
    input m_hit;
    input m_full;
    input m_sub_full;
    input [MSHR_ID_WIDTH-1:0] m_id;
    input [ADDR_WIDTH-1:0] m_addr;
    input [SUB_ENTRY_WIDTH-1:0] m_sub_entry;
    output reg mshr_alloc;
    output reg mshr_free;
    output [MSHR_ID_WIDTH-1:0] mshr_free_id;
    output reg [ADDR_WIDTH-1:0] mshr_addr;
    output reg mshr_is_write;
    output reg [LSU_TAG_WIDTH-1:0] mshr_lsu_tag;
    output reg [DATA_WIDTH-1:0] mshr_wdata;

    // Fill Buffer
    input fb_empty;
    input fb_full;
    input fb_valid;
    input [MSHR_ID_WIDTH-1:0] fb_ready_id;
    input [DATA_WIDTH-1:0] fb_data;
    output reg [WORD_SEL_WIDTH-1:0] rd_beat_idx;
    output reg fb_ack;

    // Write Buffer
    input wb_full;
    input wb_hit;
    input [DATA_WIDTH-1:0] wb_snoop_data;
    output reg wb_push;
    output reg [ADDR_WIDTH-1:0] wb_waddr;
    output reg [DATA_WIDTH-1:0] wb_wdata;
    output reg [ADDR_WIDTH-1:0] snoop_addr;

    // System
    input clk;
    input reset;

    localparam [2:0] IDLE     = 3'd0,
                     LOOKUP   = 3'd1,
                     READ     = 3'd2,
                     WRITE    = 3'd3,
                     DRAIN_FB = 3'd4,
                     EVICT    = 3'd5;

    reg [2:0] state, next_state;

    // Multi-beat transfer & fill tracking registers
    reg [WORD_SEL_WIDTH-1:0] beat_cnt;
    reg [WORD_SEL_WIDTH:0] evict_cnt;
    reg evicted_done;
    reg drain_checked;
    reg [WAY_IDX_WIDTH-1:0] latched_way;
    reg [TAG_WIDTH-1:0] latched_vtag;
    reg  merged_dirty;
    reg  second_load_pend;

    // Latched request registers
    reg latched_req_we;
    reg [ADDR_WIDTH-1:0] latched_req_addr;
    reg [LSU_TAG_WIDTH-1:0] latched_req_tag;
    reg [DATA_WIDTH-1:0] latched_req_wdata;
    reg [WAY_IDX_WIDTH-1:0] latched_hit_block_idx;

    // Registered response registers
    reg hit_resp_valid;
    reg [DATA_WIDTH-1:0] hit_resp_data;
    reg [LSU_TAG_WIDTH-1:0] hit_resp_tag;
    reg hit_req_ready;

    // Combinational response signals for DRAIN_FB split transactions
    reg drain_resp_valid;
    reg [DATA_WIDTH-1:0] drain_resp_data;
    reg [LSU_TAG_WIDTH-1:0] drain_resp_tag;
    reg [DATA_WIDTH-1:0]    drain_latched_data;
    reg [LSU_TAG_WIDTH-1:0] drain_latched_tag;
    reg                     drain_latched_valid;

    // Miss stall condition
    wire stall_miss = (m_hit && m_sub_full) || (!m_hit && m_full);

    // Set occupancy & invalid-way priority encoder for DRAIN_FB
    wire cache_full = &set_valid;
    reg [WAY_IDX_WIDTH-1:0] invalid_way_comb;
    integer inv_w;
    always @(*) begin
        invalid_way_comb = {WAY_IDX_WIDTH{1'b0}};
        for (inv_w = NUM_WAYS - 1; inv_w >= 0; inv_w = inv_w - 1) begin
            if (!set_valid[inv_w]) begin
                invalid_way_comb = inv_w[WAY_IDX_WIDTH-1:0];
            end
        end
    end
    wire [WAY_IDX_WIDTH-1:0] invalid_way = invalid_way_comb;
    wire [WAY_IDX_WIDTH-1:0] target_way = (!cache_full) ? invalid_way : victim_block_idx;
    wire [WAY_IDX_WIDTH-1:0] drain_way = evicted_done ? latched_way : target_way;
    wire need_evict  = (!evicted_done) && cache_full && dirty;

    assign mshr_free_id = fb_ready_id;

    // Unpack sub-entries for mshr_free_id
    wire s0_valid  = m_sub_entry[SLOT_WIDTH-1];
    wire s0_write  = m_sub_entry[SLOT_WIDTH-2];
    wire [LSU_TAG_WIDTH-1:0] s0_tag = m_sub_entry[DATA_WIDTH + WORD_SEL_WIDTH +: LSU_TAG_WIDTH];
    wire [WORD_SEL_WIDTH-1:0] s0_offset = m_sub_entry[DATA_WIDTH +: WORD_SEL_WIDTH];
    wire [DATA_WIDTH-1:0] s0_wdata = m_sub_entry[DATA_WIDTH-1:0];

    wire s1_valid = m_sub_entry[2*SLOT_WIDTH-1];
    wire s1_write  = m_sub_entry[2*SLOT_WIDTH-2];
    wire [LSU_TAG_WIDTH-1:0] s1_tag = m_sub_entry[SLOT_WIDTH + DATA_WIDTH + WORD_SEL_WIDTH +: LSU_TAG_WIDTH];
    wire [WORD_SEL_WIDTH-1:0] s1_offset = m_sub_entry[SLOT_WIDTH + DATA_WIDTH +: WORD_SEL_WIDTH];
    wire [DATA_WIDTH-1:0] s1_wdata = m_sub_entry[SLOT_WIDTH +: DATA_WIDTH];

    // Sub-entry matches for current beat_cnt during DRAIN_FB
    wire s0_beat_hit = s0_valid && (s0_offset == beat_cnt);
    wire s1_beat_hit = s1_valid && (s1_offset == beat_cnt);

    wire s0_store_hit = s0_beat_hit &&  s0_write;
    wire s1_store_hit = s1_beat_hit &&  s1_write;
    wire s0_load_hit = s0_beat_hit && !s0_write;
    wire s1_load_hit = s1_beat_hit && !s1_write;

    wire beat_has_store  = s0_store_hit || s1_store_hit;
    wire [DATA_WIDTH-1:0] beat_store_data = s1_store_hit ? s1_wdata : s0_wdata;
    wire [DATA_WIDTH-1:0] effective_beat  = beat_has_store ? beat_store_data : fb_data;

    wire dual_same_word_load = s0_load_hit && s1_load_hit;
    wire has_two_loads = (s0_valid && !s0_write && s1_valid && !s1_write);

    // Combinational Next-State & Output Logic
    always @(*) begin
        // Default outputs
        next_state       = state;

        req_ready        = 1'b0;
        drain_resp_valid = 1'b0;
        drain_resp_tag   = s0_tag;
        drain_resp_data  = fb_data;

        da_set_idx       = latched_req_addr[OFFSET_WIDTH +: SET_IDX_WIDTH];
        da_block_offset  = latched_req_addr[OFFSET_WIDTH-1:0];
        da_block_idx     = hit_block_idx;
        da_write_en      = 1'b0;
        da_enable        = 1'b0;
        da_line_mode     = 1'b0;
        da_write_data    = latched_req_wdata;

        ta_tag           = latched_req_addr[ADDR_WIDTH-1 : SET_IDX_WIDTH + OFFSET_WIDTH];
        ta_set_idx       = latched_req_addr[OFFSET_WIDTH +: SET_IDX_WIDTH];
        ta_fill_en       = 1'b0;
        ta_write_en      = 1'b0;
        ta_enable        = 1'b0;
        ta_block_idx     = hit_block_idx;

        plru_set_idx     = latched_req_addr[OFFSET_WIDTH +: SET_IDX_WIDTH];
        plru_update      = 1'b0;
        plru_block_idx   = hit_block_idx;

        mshr_alloc       = 1'b0;
        mshr_free        = 1'b0;
        mshr_addr        = latched_req_addr;
        mshr_is_write    = 1'b0;
        mshr_lsu_tag     = latched_req_tag;
        mshr_wdata       = latched_req_wdata;

        rd_beat_idx      = beat_cnt;
        fb_ack           = 1'b0;

        wb_push          = 1'b0;
        wb_waddr         = {latched_vtag, m_addr[OFFSET_WIDTH +: SET_IDX_WIDTH], {OFFSET_WIDTH{1'b0}}};
        wb_wdata         = data;
        snoop_addr       = latched_req_addr;

        case (state)
            IDLE: begin
                snoop_addr = req_addr;
                mshr_addr  = req_addr;
                if (fb_full) begin
                    next_state = DRAIN_FB;
                end else if (req_valid && !hit_req_ready) begin
                    ta_enable  = 1'b1;
                    ta_tag     = req_addr[ADDR_WIDTH-1 : SET_IDX_WIDTH + OFFSET_WIDTH];
                    ta_set_idx = req_addr[OFFSET_WIDTH +: SET_IDX_WIDTH];
                    next_state = LOOKUP;
                end else if (!fb_empty) begin
                    next_state = DRAIN_FB;
                end else begin
                    next_state = IDLE;
                end
            end

            LOOKUP: begin
                snoop_addr = latched_req_addr;
                mshr_addr  = latched_req_addr;
                ta_tag     = latched_req_addr[ADDR_WIDTH-1 : SET_IDX_WIDTH + OFFSET_WIDTH];
                ta_set_idx = latched_req_addr[OFFSET_WIDTH +: SET_IDX_WIDTH];

                if (!latched_req_we && hit) begin
                    da_enable       = 1'b1;
                    da_write_en     = 1'b0;
                    da_set_idx      = latched_req_addr[OFFSET_WIDTH +: SET_IDX_WIDTH];
                    da_block_offset = latched_req_addr[OFFSET_WIDTH-1:0];
                    da_block_idx    = hit_block_idx;
                    next_state      = READ;
                end else if (!latched_req_we && wb_hit) begin
                    next_state = IDLE;
                end else if (latched_req_we && hit) begin
                    next_state = WRITE;
                end else if (latched_req_we && wb_hit) begin
                    req_ready  = 1'b0;
                    next_state = LOOKUP;
                end else if (!stall_miss) begin
                    mshr_alloc    = 1'b1;
                    mshr_is_write = latched_req_we;
                    mshr_addr     = latched_req_addr;
                    mshr_lsu_tag  = latched_req_tag;
                    mshr_wdata    = latched_req_wdata;
                    req_ready     = 1'b1;
                    next_state    = IDLE;
                end else begin
                    next_state = (!fb_empty) ? DRAIN_FB : LOOKUP;
                end
            end

            READ: begin
                plru_update    = 1'b1;
                plru_set_idx   = latched_req_addr[OFFSET_WIDTH +: SET_IDX_WIDTH];
                plru_block_idx = latched_hit_block_idx;
                next_state     = IDLE;
            end

            WRITE: begin
                da_enable       = 1'b1;
                da_write_en     = 1'b1;
                da_set_idx      = latched_req_addr[OFFSET_WIDTH +: SET_IDX_WIDTH];
                da_block_offset = latched_req_addr[OFFSET_WIDTH-1:0];
                da_block_idx    = latched_hit_block_idx;
                da_write_data   = latched_req_wdata;

                ta_write_en     = 1'b1;
                ta_set_idx      = latched_req_addr[OFFSET_WIDTH +: SET_IDX_WIDTH];
                ta_block_idx    = latched_hit_block_idx;

                plru_update     = 1'b1;
                plru_set_idx    = latched_req_addr[OFFSET_WIDTH +: SET_IDX_WIDTH];
                plru_block_idx  = latched_hit_block_idx;

                req_ready       = 1'b1;
                next_state      = IDLE;
            end

            DRAIN_FB: begin
                plru_set_idx = m_addr[OFFSET_WIDTH +: SET_IDX_WIDTH];
                ta_set_idx   = m_addr[OFFSET_WIDTH +: SET_IDX_WIDTH];
                ta_block_idx = drain_way;

                if (!fb_valid) begin
                    next_state = IDLE;
                end else if (!evicted_done && !drain_checked) begin
                    ta_enable    = 1'b1;
                    ta_block_idx = victim_block_idx;
                    next_state   = DRAIN_FB;
                end else if (need_evict) begin
                    if (!wb_full) begin
                        next_state = EVICT;
                    end else begin
                        next_state = DRAIN_FB;
                    end
                end else begin
                    da_enable       = !second_load_pend;
                    da_line_mode    = 1'b1;
                    da_write_en     = !second_load_pend;
                    da_set_idx      = m_addr[OFFSET_WIDTH +: SET_IDX_WIDTH];
                    da_block_idx    = drain_way;
                    da_block_offset = {beat_cnt, {BYTE_OFFSET_WIDTH{1'b0}}};
                    da_write_data   = effective_beat;
                    rd_beat_idx     = beat_cnt;

                    if (dual_same_word_load) begin
                        drain_resp_valid = 1'b1;
                        drain_resp_tag   = second_load_pend ? s1_tag : s0_tag;
                        drain_resp_data  = effective_beat;
                    end else if (has_two_loads) begin
                        if (s0_load_hit) begin
                            drain_resp_valid = 1'b1;
                            drain_resp_tag   = s0_tag;
                            drain_resp_data  = fb_data;
                        end else if (s1_load_hit) begin
                            drain_resp_valid = 1'b1;
                            drain_resp_tag   = s1_tag;
                            drain_resp_data  = s0_store_hit ? s0_wdata : fb_data;
                        end
                    end else begin
                        if (beat_cnt == LAST_BEAT) begin
                            if (drain_latched_valid) begin
                                drain_resp_valid = 1'b1;
                                drain_resp_tag   = drain_latched_tag;
                                drain_resp_data  = drain_latched_data;
                            end else if (s0_load_hit) begin
                                drain_resp_valid = 1'b1;
                                drain_resp_tag   = s0_tag;
                                drain_resp_data  = fb_data;
                            end else if (s1_load_hit) begin
                                drain_resp_valid = 1'b1;
                                drain_resp_tag   = s1_tag;
                                drain_resp_data  = s0_store_hit ? s0_wdata : fb_data;
                            end
                        end
                    end

                    if ((beat_cnt == LAST_BEAT) && !(dual_same_word_load && !second_load_pend)) begin
                        ta_fill_en     = 1'b1;
                        ta_write_en    = merged_dirty || beat_has_store;
                        ta_tag         = m_addr[ADDR_WIDTH-1 : SET_IDX_WIDTH + OFFSET_WIDTH];
                        ta_set_idx     = m_addr[OFFSET_WIDTH +: SET_IDX_WIDTH];
                        ta_block_idx   = drain_way;

                        plru_update    = 1'b1;
                        plru_set_idx   = m_addr[OFFSET_WIDTH +: SET_IDX_WIDTH];
                        plru_block_idx = drain_way;

                        fb_ack         = 1'b1;
                        mshr_free      = 1'b1;

                        next_state     = IDLE;
                    end else begin
                        next_state     = DRAIN_FB;
                    end
                end
            end

            EVICT: begin
                // WORDS_PER_LINE + 1 cycle pipeline: issue read beats 0..WORDS_PER_LINE-1 on evict_cnt 0..WORDS_PER_LINE-1
                if (evict_cnt < EVICT_TOTAL_BEATS) begin
                    da_enable       = 1'b1;
                    da_line_mode    = 1'b1;
                    da_write_en     = 1'b0;
                    da_set_idx      = m_addr[OFFSET_WIDTH +: SET_IDX_WIDTH];
                    da_block_idx    = latched_way;
                    da_block_offset = {evict_cnt[WORD_SEL_WIDTH-1:0], {BYTE_OFFSET_WIDTH{1'b0}}};
                end

                // Assert wb_push on cycles 1..WORDS_PER_LINE
                if (evict_cnt >= {{(WORD_SEL_WIDTH){1'b0}}, 1'b1} && evict_cnt <= EVICT_TOTAL_BEATS) begin
                    wb_push  = 1'b1;
                    wb_waddr = {latched_vtag, m_addr[OFFSET_WIDTH +: SET_IDX_WIDTH], {OFFSET_WIDTH{1'b0}}};
                    wb_wdata = data;
                end

                if (evict_cnt == EVICT_TOTAL_BEATS) begin
                    next_state = DRAIN_FB;
                end else begin
                    next_state = EVICT;
                end
            end

            default: next_state = IDLE;
        endcase

        // Multiplex top-level response signals
        if (state == DRAIN_FB) begin
            resp_valid = drain_resp_valid;
            resp_data  = drain_resp_data;
            resp_tag   = drain_resp_tag;
        end else begin
            resp_valid = hit_resp_valid;
            resp_data  = hit_resp_data;
            resp_tag   = hit_resp_tag;
        end

        // Pulse req_ready when registered hit response is valid
        if (hit_req_ready) begin
            req_ready = 1'b1;
        end
    end

    // Sequential State & Datapath Control Registers
    always @(posedge clk) begin
        if (reset) begin
            state                 <= IDLE;
            beat_cnt              <= {WORD_SEL_WIDTH{1'b0}};
            evict_cnt             <= {(WORD_SEL_WIDTH+1){1'b0}};
            evicted_done          <= 1'b0;
            drain_checked         <= 1'b0;
            latched_way           <= {WAY_IDX_WIDTH{1'b0}};
            latched_vtag          <= {TAG_WIDTH{1'b0}};
            merged_dirty          <= 1'b0;
            second_load_pend      <= 1'b0;
            latched_req_we        <= 1'b0;
            latched_req_addr      <= {ADDR_WIDTH{1'b0}};
            latched_req_tag       <= {LSU_TAG_WIDTH{1'b0}};
            latched_req_wdata     <= {DATA_WIDTH{1'b0}};
            latched_hit_block_idx <= {WAY_IDX_WIDTH{1'b0}};
            hit_resp_valid        <= 1'b0;
            hit_resp_data         <= {DATA_WIDTH{1'b0}};
            hit_resp_tag          <= {LSU_TAG_WIDTH{1'b0}};
            hit_req_ready         <= 1'b0;
            drain_latched_valid   <= 1'b0;
            drain_latched_data    <= {DATA_WIDTH{1'b0}};
            drain_latched_tag     <= {LSU_TAG_WIDTH{1'b0}};
        end else begin
            state <= next_state;

            // Clear response pulses by default
            hit_resp_valid <= 1'b0;
            hit_req_ready  <= 1'b0;

            case (state)
                IDLE: begin
                    beat_cnt         <= {WORD_SEL_WIDTH{1'b0}};
                    evict_cnt        <= {(WORD_SEL_WIDTH+1){1'b0}};
                    evicted_done     <= 1'b0;
                    drain_checked    <= 1'b0;
                    merged_dirty     <= 1'b0;
                    second_load_pend <= 1'b0;
                    drain_latched_valid <= 1'b0;

                    if (req_valid && !hit_req_ready) begin
                        latched_req_we    <= req_we;
                        latched_req_addr  <= req_addr;
                        latched_req_tag   <= req_tag;
                        latched_req_wdata <= req_wdata;
                    end
                end

                LOOKUP: begin
                    latched_hit_block_idx <= hit_block_idx;

                    if (!latched_req_we && wb_hit) begin
                        hit_resp_valid <= 1'b1;
                        hit_resp_data  <= wb_snoop_data;
                        hit_resp_tag   <= latched_req_tag;
                        hit_req_ready  <= 1'b1;
                    end
                end

                READ: begin
                    hit_resp_valid <= 1'b1;
                    hit_resp_data  <= data;
                    hit_resp_tag   <= latched_req_tag;
                    hit_req_ready  <= 1'b1;
                end

                WRITE: begin
                    // Handshake completed in WRITE
                end

                DRAIN_FB: begin
                    if (!evicted_done && !drain_checked) begin
                        drain_checked <= 1'b1;
                    end else if (need_evict && !wb_full) begin
                        latched_way   <= target_way;
                        latched_vtag  <= victim_tag;
                        evict_cnt     <= {(WORD_SEL_WIDTH+1){1'b0}};
                        beat_cnt      <= {WORD_SEL_WIDTH{1'b0}};
                        drain_checked <= 1'b0;
                    end else if (!need_evict && fb_valid) begin
                        if (!evicted_done) begin
                            latched_way <= target_way;
                        end

                        if (beat_has_store) begin
                            merged_dirty <= 1'b1;
                        end

                        if (!has_two_loads) begin
                            if (s0_load_hit && (beat_cnt != LAST_BEAT)) begin
                                drain_latched_valid <= 1'b1;
                                drain_latched_data  <= fb_data;
                                drain_latched_tag   <= s0_tag;
                            end else if (s1_load_hit && (beat_cnt != LAST_BEAT)) begin
                                drain_latched_valid <= 1'b1;
                                drain_latched_data  <= s0_store_hit ? s0_wdata : fb_data;
                                drain_latched_tag   <= s1_tag;
                            end else if (beat_cnt == LAST_BEAT) begin
                                drain_latched_valid <= 1'b0;
                            end
                        end

                        if (dual_same_word_load && !second_load_pend) begin
                            second_load_pend <= 1'b1;
                        end else if (dual_same_word_load && second_load_pend) begin
                            second_load_pend <= 1'b0;
                            if (beat_cnt == LAST_BEAT) begin
                                beat_cnt      <= {WORD_SEL_WIDTH{1'b0}};
                                evicted_done  <= 1'b0;
                                drain_checked <= 1'b0;
                            end else begin
                                beat_cnt      <= beat_cnt + 1'b1;
                            end
                        end else begin
                            if (beat_cnt == LAST_BEAT) begin
                                beat_cnt      <= {WORD_SEL_WIDTH{1'b0}};
                                evicted_done  <= 1'b0;
                                drain_checked <= 1'b0;
                            end else begin
                                beat_cnt      <= beat_cnt + 1'b1;
                            end
                        end
                    end
                end

                EVICT: begin
                    if (evict_cnt == EVICT_TOTAL_BEATS) begin
                        evict_cnt    <= {(WORD_SEL_WIDTH+1){1'b0}};
                        evicted_done <= 1'b1;
                    end else begin
                        evict_cnt <= evict_cnt + 1'b1;
                    end
                end

                default: ;
            endcase
        end
    end

endmodule
