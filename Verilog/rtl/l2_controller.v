// =============================================================================
// Module Name: l2_controller
// Description: Unified Level 2 (L2) Cache Controller FSM.
//              Arbitrates incoming requests from L1I and L1D, handles L1D writebacks,
//              coordinates with synchronous 1-cycle Tag and Data SRAM arrays,
//              handles Write Buffer (WB) snooping and pipelined read forwarding,
//              MSHR allocation and sub-entry merging, Fill Buffer (FB) draining
//              into L2 arrays, and burst delivery to requesting L1 caches.
// Standard:    SystemVerilog / Verilog-2001
// Reference:   docs/L2 Cache Microarchitecture Specification.md (Section 7)
// =============================================================================

module l2_controller #(
    parameter int ADDR_WIDTH      = cache_pkg::SYS_ADDR_WIDTH,
    parameter int DATA_WIDTH      = cache_pkg::SYS_BEAT_WIDTH,
    parameter int CACHE_BYTES     = cache_pkg::L2_CACHE_BYTES,
    parameter int NUM_WAYS        = cache_pkg::L2_NUM_WAYS,
    parameter int L1_MSHR_ENTRIES = cache_pkg::L1_MSHR_ENTRIES,
    parameter int LINE_BYTES      = cache_pkg::SYS_LINE_BYTES,
    parameter int MSHR_ENTRIES    = 4,
    parameter int MSHR_SUB_SLOTS  = 2
) (
    l1i_req_valid,
    l1i_req_addr,
    l1i_req_id,
    l1i_fb_full,
    l1i_ack,

    l1d_req_valid,
    l1d_req_addr,
    l1d_req_id,
    l1d_wr_ready,
    l1d_wr_addr,
    l1d_wr_data,
    l1d_wr_last,
    l1d_fb_full,
    l1d_ack,
    l1d_wr_ack,

    l1_resp_ready,
    l1_resp_dest,
    l1_resp_data,
    l1_resp_id,
    l1_resp_last,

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
    victim_found,
    rrip_set_idx,
    rrip_get_victim,
    rrip_update,
    rrip_is_fill,
    rrip_block_idx,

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
    mshr_req_src,
    mshr_l1_tag,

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
    snoop_beat_idx,

    clk,
    reset
);

    // =========================================================================
    // Derived Geometry Localparams
    // =========================================================================
    localparam NUM_SETS          = CACHE_BYTES / (NUM_WAYS * LINE_BYTES);
    localparam OFFSET_WIDTH      = $clog2(LINE_BYTES);
    localparam SET_IDX_WIDTH     = (NUM_SETS > 1) ? $clog2(NUM_SETS) : 1;
    localparam WAY_IDX_WIDTH     = (NUM_WAYS > 1) ? $clog2(NUM_WAYS) : 1;
    localparam TAG_WIDTH         = ADDR_WIDTH - SET_IDX_WIDTH - OFFSET_WIDTH;
    localparam WORDS_PER_LINE    = (LINE_BYTES * 8) / DATA_WIDTH;
    localparam WORD_SEL_WIDTH    = $clog2(WORDS_PER_LINE);
    localparam MSHR_ID_WIDTH     = (MSHR_ENTRIES > 1) ? $clog2(MSHR_ENTRIES) : 1;
    localparam FB_ID_WIDTH       = MSHR_ID_WIDTH;
    localparam L1_MSHR_ID_WIDTH  = (L1_MSHR_ENTRIES > 1) ? $clog2(L1_MSHR_ENTRIES) : 1;
    localparam SLOT_WIDTH        = 1 + 1 + 1 + L1_MSHR_ID_WIDTH; // {valid, is_write, req_src, l1_tag}
    localparam SUB_ENTRY_WIDTH   = MSHR_SUB_SLOTS * SLOT_WIDTH;
    localparam [WORD_SEL_WIDTH-1:0] LAST_BEAT = WORD_SEL_WIDTH'(WORDS_PER_LINE - 1);

    // =========================================================================
    // Port Declarations
    // =========================================================================
    // L1I Demand Read Port
    input                             l1i_req_valid;
    input      [ADDR_WIDTH-1:0]       l1i_req_addr;
    input      [L1_MSHR_ID_WIDTH-1:0] l1i_req_id;
    input                             l1i_fb_full;
    output reg                        l1i_ack;

    // L1D Demand Read & Dirty Write-Back Ports
    input                             l1d_req_valid;
    input      [ADDR_WIDTH-1:0]       l1d_req_addr;
    input      [L1_MSHR_ID_WIDTH-1:0] l1d_req_id;
    input                             l1d_wr_ready;
    input      [ADDR_WIDTH-1:0]       l1d_wr_addr;
    input      [DATA_WIDTH-1:0]       l1d_wr_data;
    input                             l1d_wr_last;
    input                             l1d_fb_full;
    output reg                        l1d_ack;
    output reg                        l1d_wr_ack;

    // Shared L1 Response Bus (0 = L1I, 1 = L1D)
    output reg                        l1_resp_ready;
    output reg                        l1_resp_dest;
    output reg [DATA_WIDTH-1:0]       l1_resp_data;
    output reg [L1_MSHR_ID_WIDTH-1:0] l1_resp_id;
    output reg                        l1_resp_last;

    // Data Array Interface (1-Cycle Synchronous Latency)
    input      [DATA_WIDTH-1:0]       data;
    input                             ack;
    input                             busy;
    output reg [SET_IDX_WIDTH-1:0]    da_set_idx;
    output reg [OFFSET_WIDTH-1:0]     da_block_offset;
    output reg [WAY_IDX_WIDTH-1:0]    da_block_idx;
    output reg                        da_write_en;
    output reg                        da_enable;
    output reg                        da_line_mode;
    output reg [DATA_WIDTH-1:0]       da_write_data;

    // Tag Array Interface (1-Cycle Synchronous Latency)
    input                             dirty;
    input                             hit;
    input      [WAY_IDX_WIDTH-1:0]    hit_block_idx;
    input      [TAG_WIDTH-1:0]        victim_tag;
    input      [NUM_WAYS-1:0]         set_valid;
    output reg [TAG_WIDTH-1:0]        ta_tag;
    output reg [SET_IDX_WIDTH-1:0]    ta_set_idx;
    output reg                        ta_fill_en;
    output reg                        ta_write_en;
    output reg                        ta_enable;
    output reg [WAY_IDX_WIDTH-1:0]    ta_block_idx;

    // RRIP Replacement Interface
    input      [WAY_IDX_WIDTH-1:0]    victim_block_idx;
    input                             victim_found;
    output reg [SET_IDX_WIDTH-1:0]    rrip_set_idx;
    output reg                        rrip_get_victim;
    output reg                        rrip_update;
    output reg                        rrip_is_fill;
    output reg [WAY_IDX_WIDTH-1:0]    rrip_block_idx;

    // MSHR Interface
    input                             m_hit;
    input                             m_full;
    input                             m_sub_full;
    input      [MSHR_ID_WIDTH-1:0]    m_id;
    input      [ADDR_WIDTH-1:0]       m_addr;
    input      [SUB_ENTRY_WIDTH-1:0]  m_sub_entry;
    output reg                        mshr_alloc;
    output reg                        mshr_free;
    output reg [MSHR_ID_WIDTH-1:0]    mshr_free_id;
    output reg [ADDR_WIDTH-1:0]       mshr_addr;
    output reg                        mshr_is_write;
    output reg                        mshr_req_src;
    output reg [L1_MSHR_ID_WIDTH-1:0] mshr_l1_tag;

    // Fill Buffer Interface
    input                             fb_empty;
    input                             fb_full;
    input                             fb_valid;
    input      [FB_ID_WIDTH-1:0]      fb_ready_id;
    input      [DATA_WIDTH-1:0]       fb_data;
    output reg [WORD_SEL_WIDTH-1:0]   rd_beat_idx;
    output reg                        fb_ack;

    // Write Buffer Interface
    input                             wb_full;
    input                             wb_hit;
    input      [DATA_WIDTH-1:0]       wb_snoop_data;
    output reg                        wb_push;
    output reg [ADDR_WIDTH-1:0]       wb_waddr;
    output reg [DATA_WIDTH-1:0]       wb_wdata;
    output reg [ADDR_WIDTH-1:0]       snoop_addr;
    output reg [WORD_SEL_WIDTH-1:0]   snoop_beat_idx;

    // Clock & Reset (Pure Synchronous Active-High)
    input                             clk;
    input                             reset;

    // =========================================================================
    // FSM States
    // =========================================================================
    localparam [2:0] IDLE       = 3'd0,
                     LOOKUP     = 3'd1,
                     READ       = 3'd2,
                     WRITE      = 3'd3,
                     DRAIN_FB   = 3'd4,
                     EVICT      = 3'd5,
                     FILL_FB_L1 = 3'd6;

    reg [2:0] state, next_state;

    // =========================================================================
    // Internal Registers
    // =========================================================================
    reg [WORD_SEL_WIDTH-1:0]   beat_cnt;
    reg [3:0]                  evict_cnt;
    reg [1:0]                  drain_phase;
    reg                        evicted_done;
    reg                        fill_slot; // 0 = slot 0, 1 = slot 1
    reg                        abort_latch;

    // Latched request registers
    reg [ADDR_WIDTH-1:0]       latched_req_addr;
    reg [L1_MSHR_ID_WIDTH-1:0] latched_req_id;
    reg                        latched_req_src; // 0 = L1I, 1 = L1D
    reg                        latched_req_we;  // 1 = L1D write-back, 0 = read miss
    reg [WAY_IDX_WIDTH-1:0]    latched_hit_block_idx;
    reg                        latched_wb_hit;
    reg                        wb_bypass;

    // Latched drain/fill registers
    reg [ADDR_WIDTH-1:0]       drain_m_addr;
    reg [FB_ID_WIDTH-1:0]      drain_ready_id;
    reg [SUB_ENTRY_WIDTH-1:0]  latched_sub_entry;
    reg [WAY_IDX_WIDTH-1:0]    latched_victim_way;
    reg [TAG_WIDTH-1:0]        latched_vtag;

    // Slicing helpers
    wire [SET_IDX_WIDTH-1:0] req_set_idx  = latched_req_addr[SET_IDX_WIDTH+OFFSET_WIDTH-1 : OFFSET_WIDTH];
    wire [TAG_WIDTH-1:0]     req_tag      = latched_req_addr[ADDR_WIDTH-1 : SET_IDX_WIDTH+OFFSET_WIDTH];
    wire [SET_IDX_WIDTH-1:0] drain_set_idx= drain_m_addr[SET_IDX_WIDTH+OFFSET_WIDTH-1 : OFFSET_WIDTH];
    wire [TAG_WIDTH-1:0]     drain_tag    = drain_m_addr[ADDR_WIDTH-1 : SET_IDX_WIDTH+OFFSET_WIDTH];

    // Priority encoder for lowest invalid way in set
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
    wire [WAY_IDX_WIDTH-1:0] target_fill_way = (!cache_full) ? invalid_way_comb : latched_victim_way;
    wire [WAY_IDX_WIDTH-1:0] active_drain_way = evicted_done ? latched_victim_way : target_fill_way;

    // Unpack sub-entries
    wire s0_valid = latched_sub_entry[4];
    /* verilator lint_off UNUSEDSIGNAL */
    wire s0_write = latched_sub_entry[3];
    wire s1_write = latched_sub_entry[8];
    wire [MSHR_ID_WIDTH-1:0] unused_m_id = m_id;
    wire unused_l1d_wr_last = l1d_wr_last;
    wire unused_ack = ack;
    wire unused_busy = busy;
    wire [OFFSET_WIDTH-1:0] unused_drain_offset = drain_m_addr[OFFSET_WIDTH-1:0];
    /* verilator lint_on UNUSEDSIGNAL */
    wire s0_src   = latched_sub_entry[2];
    wire [L1_MSHR_ID_WIDTH-1:0] s0_tag = latched_sub_entry[1:0];

    wire s1_valid = latched_sub_entry[9];
    wire s1_src   = latched_sub_entry[7];
    wire [L1_MSHR_ID_WIDTH-1:0] s1_tag = latched_sub_entry[6:5];

    wire has_sub_reqs = s0_valid || s1_valid;

    // Request stall condition in LOOKUP
    wire stall_miss = (m_hit && m_sub_full) || (!m_hit && m_full);
    wire target_fb_full = (latched_req_src == 1'b1) ? l1d_fb_full : l1i_fb_full;

    // =========================================================================
    // Combinational Next-State & Output Logic
    // =========================================================================
    always @(*) begin
        // Defaults
        next_state       = state;

        l1i_ack          = 1'b0;
        l1d_ack          = 1'b0;
        l1d_wr_ack       = 1'b0;

        l1_resp_ready    = 1'b0;
        l1_resp_dest     = latched_req_src;
        l1_resp_id       = latched_req_id;
        l1_resp_data     = latched_wb_hit ? wb_snoop_data : data;
        l1_resp_last     = 1'b0;

        da_set_idx       = req_set_idx;
        da_block_offset  = {OFFSET_WIDTH{1'b0}};
        da_block_idx     = latched_hit_block_idx;
        da_write_en      = 1'b0;
        da_enable        = 1'b0;
        da_line_mode     = 1'b0;
        da_write_data    = l1d_wr_data;

        ta_tag           = req_tag;
        ta_set_idx       = req_set_idx;
        ta_fill_en       = 1'b0;
        ta_write_en      = 1'b0;
        ta_enable        = 1'b0;
        ta_block_idx     = latched_hit_block_idx;

        rrip_set_idx     = req_set_idx;
        rrip_get_victim  = 1'b0;
        rrip_update      = 1'b0;
        rrip_is_fill     = 1'b0;
        rrip_block_idx   = latched_hit_block_idx;

        mshr_alloc       = 1'b0;
        mshr_free        = 1'b0;
        mshr_free_id     = (state == IDLE) ? fb_ready_id : drain_ready_id;
        mshr_addr        = latched_req_addr;
        mshr_is_write    = 1'b0;
        mshr_req_src     = latched_req_src;
        mshr_l1_tag      = latched_req_id;

        rd_beat_idx      = beat_cnt;
        fb_ack           = 1'b0;

        wb_push          = 1'b0;
        wb_waddr         = {latched_vtag, drain_set_idx, {OFFSET_WIDTH{1'b0}}};
        wb_wdata         = data;
        snoop_addr       = latched_req_addr;
        snoop_beat_idx   = beat_cnt;

        case (state)
            // -----------------------------------------------------------------
            // IDLE: Request Arbitration & Background Fill Buffer Check
            // -----------------------------------------------------------------
            IDLE: begin
                snoop_addr = l1d_wr_ready ? l1d_wr_addr :
                             (l1d_req_valid ? l1d_req_addr : l1i_req_addr);

                if (fb_full || (abort_latch && !fb_empty && fb_valid)) begin
                    next_state = DRAIN_FB;
                end else if (l1d_wr_ready) begin
                    ta_enable  = 1'b1;
                    ta_set_idx = l1d_wr_addr[SET_IDX_WIDTH+OFFSET_WIDTH-1 : OFFSET_WIDTH];
                    ta_tag     = l1d_wr_addr[ADDR_WIDTH-1 : SET_IDX_WIDTH+OFFSET_WIDTH];
                    snoop_addr = l1d_wr_addr;
                    next_state = LOOKUP;
                end else if (l1d_req_valid) begin
                    ta_enable  = 1'b1;
                    ta_set_idx = l1d_req_addr[SET_IDX_WIDTH+OFFSET_WIDTH-1 : OFFSET_WIDTH];
                    ta_tag     = l1d_req_addr[ADDR_WIDTH-1 : SET_IDX_WIDTH+OFFSET_WIDTH];
                    snoop_addr = l1d_req_addr;
                    next_state = LOOKUP;
                end else if (l1i_req_valid) begin
                    ta_enable  = 1'b1;
                    ta_set_idx = l1i_req_addr[SET_IDX_WIDTH+OFFSET_WIDTH-1 : OFFSET_WIDTH];
                    ta_tag     = l1i_req_addr[ADDR_WIDTH-1 : SET_IDX_WIDTH+OFFSET_WIDTH];
                    snoop_addr = l1i_req_addr;
                    next_state = LOOKUP;
                end else if (!fb_empty && fb_valid) begin
                    next_state = DRAIN_FB;
                end else begin
                    next_state = IDLE;
                end
            end

            // -----------------------------------------------------------------
            // LOOKUP: Tag & Write Buffer Evaluation (1 Cycle Registered Latency)
            // -----------------------------------------------------------------
            LOOKUP: begin
                ta_set_idx = req_set_idx;
                ta_tag     = req_tag;
                snoop_addr = latched_req_addr;

                if (!latched_req_we) begin
                    // ---------------- Demand Read Miss Request ---------------
                    if (hit || wb_hit) begin
                        if (target_fb_full) begin
                            // Abort to IDLE without ACK if L1 Fill Buffer is full
                            next_state = IDLE;
                        end else begin
                            // Pre-address beat 0 into Data Array
                            da_enable       = hit;
                            da_line_mode    = 1'b1;
                            da_write_en     = 1'b0;
                            da_block_idx    = hit_block_idx;
                            da_set_idx      = req_set_idx;
                            da_block_offset = {OFFSET_WIDTH{1'b0}};
                            next_state      = READ;
                        end
                    end else begin
                        // Cache Miss
                        if (stall_miss) begin
                            // Abort to IDLE without ACK so DRAIN_FB can run
                            next_state = IDLE;
                        end else begin
                            // Allocate MSHR and pulse ACK in LOOKUP
                            mshr_alloc    = 1'b1;
                            mshr_addr     = latched_req_addr;
                            mshr_req_src  = latched_req_src;
                            mshr_l1_tag   = latched_req_id;
                            mshr_is_write = 1'b0;
                            if (latched_req_src == 1'b1) begin
                                l1d_ack = 1'b1;
                            end else begin
                                l1i_ack = 1'b1;
                            end
                            next_state = IDLE;
                        end
                    end
                end else begin
                    // ---------------- L1D Dirty Write-Back Request -----------
                    if (hit) begin
                        // Hit in L2: Transition to WRITE to ingest beats into Data Array
                        next_state = WRITE;
                    end else begin
                        // Miss in L2: Write-no-allocate bypass to L2 Write Buffer
                        if (wb_full || wb_hit) begin
                            // Abort to IDLE without ACK if Write Buffer is full or WB hazard
                            next_state = IDLE;
                        end else begin
                            next_state = WRITE;
                        end
                    end
                end
            end

            // -----------------------------------------------------------------
            // READ: 8-Beat Burst Streaming to Requesting L1 Cache
            // -----------------------------------------------------------------
            READ: begin
                l1_resp_ready   = 1'b1;
                l1_resp_dest    = latched_req_src;
                l1_resp_id      = latched_req_id;
                l1_resp_last    = (beat_cnt == LAST_BEAT);

                if (latched_wb_hit) begin
                    snoop_addr     = latched_req_addr;
                    snoop_beat_idx = beat_cnt;
                    l1_resp_data   = wb_snoop_data;
                end else begin
                    l1_resp_data    = data;
                    if (beat_cnt < LAST_BEAT) begin
                        da_enable       = 1'b1;
                        da_line_mode    = 1'b1;
                        da_write_en     = 1'b0;
                        da_block_idx    = latched_hit_block_idx;
                        da_set_idx      = req_set_idx;
                        da_block_offset = {beat_cnt + 1'b1, 3'b0};
                    end else begin
                        da_enable       = 1'b0;
                        da_line_mode    = 1'b0;
                    end
                end

                if (beat_cnt == LAST_BEAT) begin
                    if (!latched_wb_hit) begin
                        rrip_update    = 1'b1;
                        rrip_is_fill   = 1'b0;
                        rrip_block_idx = latched_hit_block_idx;
                        rrip_set_idx   = req_set_idx;
                    end
                    if (latched_req_src == 1'b1) begin
                        l1d_ack = 1'b1;
                    end else begin
                        l1i_ack = 1'b1;
                    end
                    next_state = IDLE;
                end else begin
                    next_state = READ;
                end
            end

            // -----------------------------------------------------------------
            // WRITE: 8-Beat L1D Dirty Write-Back Ingestion / WB Bypass
            // -----------------------------------------------------------------
            WRITE: begin
                l1d_wr_ack = 1'b1;

                if (!wb_bypass) begin
                    // Write to L2 Data Array
                    da_enable       = 1'b1;
                    da_line_mode    = 1'b1;
                    da_write_en     = 1'b1;
                    da_block_idx    = latched_hit_block_idx;
                    da_set_idx      = req_set_idx;
                    da_block_offset = {beat_cnt, 3'b0};
                    da_write_data   = l1d_wr_data;
                    wb_push         = 1'b0;

                    if (beat_cnt == LAST_BEAT) begin
                        ta_write_en    = 1'b1;
                        ta_set_idx     = req_set_idx;
                        ta_block_idx   = latched_hit_block_idx;
                        rrip_update    = 1'b1;
                        rrip_is_fill   = 1'b0;
                        rrip_block_idx = latched_hit_block_idx;
                        rrip_set_idx   = req_set_idx;
                        next_state     = IDLE;
                    end else begin
                        next_state = WRITE;
                    end
                end else begin
                    // Stream directly to L2 Write Buffer
                    wb_push     = 1'b1;
                    wb_waddr    = latched_req_addr;
                    wb_wdata    = l1d_wr_data;
                    da_write_en = 1'b0;
                    ta_write_en = 1'b0;
                    mshr_alloc  = 1'b0;

                    if (beat_cnt == LAST_BEAT) begin
                        next_state = IDLE;
                    end else begin
                        next_state = WRITE;
                    end
                end
            end

            // -----------------------------------------------------------------
            // DRAIN_FB: Multi-Phase Fill Buffer Drain into L2 Arrays
            // -----------------------------------------------------------------
            DRAIN_FB: begin
                da_set_idx     = drain_set_idx;
                ta_set_idx     = drain_set_idx;
                rrip_set_idx   = drain_set_idx;

                case (drain_phase)
                    2'd0: begin
                        // Phase 1: Query set valid bits
                        ta_enable  = 1'b1;
                        ta_set_idx = drain_set_idx;
                        next_state = DRAIN_FB;
                    end

                    2'd1: begin
                        // Phase 2a: Evaluate set validity / initiate RRIP search
                        if (!cache_full) begin
                            // Lowest invalid way present -> skip RRIP
                            rrip_get_victim = 1'b0;
                            next_state      = DRAIN_FB;
                        end else begin
                            // Set full -> search for RRIP victim
                            rrip_get_victim = 1'b1;
                            if (victim_found) begin
                                next_state = DRAIN_FB;
                            end else begin
                                next_state = DRAIN_FB;
                            end
                        end
                    end

                    2'd2: begin
                        // Phase 2b: Query victim dirty status and victim tag from Tag Array
                        ta_enable    = 1'b1;
                        ta_block_idx = latched_victim_way;
                        ta_set_idx   = drain_set_idx;
                        ta_tag       = drain_tag;
                        next_state   = DRAIN_FB;
                    end

                    2'd3: begin
                        // Phase 3: Evaluate dirty eviction vs line fill streaming
                        if ((!evicted_done) && cache_full && dirty) begin
                            if (wb_full) begin
                                // Stall in DRAIN_FB until Write Buffer frees an entry
                                wb_push    = 1'b0;
                                next_state = DRAIN_FB;
                            end else begin
                                next_state = EVICT;
                            end
                        end else begin
                            // Stream beats from fb_data into L2 Data Array
                            da_enable       = 1'b1;
                            da_line_mode    = 1'b1;
                            da_write_en     = 1'b1;
                            da_block_idx    = active_drain_way;
                            da_block_offset = {beat_cnt, 3'b0};
                            da_write_data   = fb_data;

                            if (beat_cnt == LAST_BEAT) begin
                                ta_fill_en     = 1'b1;
                                ta_tag         = drain_tag;
                                ta_block_idx   = active_drain_way;
                                rrip_update    = 1'b1;
                                rrip_is_fill   = 1'b1;
                                rrip_block_idx = active_drain_way;
                                rrip_set_idx   = drain_set_idx;

                                if (has_sub_reqs) begin
                                    next_state = FILL_FB_L1;
                                end else begin
                                    fb_ack       = 1'b1;
                                    mshr_free    = 1'b1;
                                    mshr_free_id = drain_ready_id;
                                    next_state   = IDLE;
                                end
                            end else begin
                                next_state = DRAIN_FB;
                            end
                        end
                    end
                endcase
            end

            // -----------------------------------------------------------------
            // EVICT: 9-Cycle Pipelined Eviction (Cycles 0..7 Read, Cycles 1..8 Push)
            // -----------------------------------------------------------------
            EVICT: begin
                da_set_idx      = drain_set_idx;
                da_block_idx    = latched_victim_way;
                da_line_mode    = 1'b1;
                da_write_en     = 1'b0;
                da_block_offset = {evict_cnt[2:0], 3'b0};

                if (evict_cnt < 4'd8) begin
                    da_enable = 1'b1;
                end else begin
                    da_enable = 1'b0;
                end

                if (evict_cnt == 4'd0) begin
                    wb_push = 1'b0;
                end else begin
                    wb_push  = 1'b1;
                    wb_waddr = {latched_vtag, drain_set_idx, {OFFSET_WIDTH{1'b0}}};
                    wb_wdata = data;
                end

                if (evict_cnt == 4'd8) begin
                    next_state = DRAIN_FB;
                end else begin
                    next_state = EVICT;
                end
            end

            // -----------------------------------------------------------------
            // FILL_FB_L1: Multi-Slot Sub-Queue Drain to L1I and L1D
            // -----------------------------------------------------------------
            FILL_FB_L1: begin
                rd_beat_idx   = beat_cnt;
                l1_resp_ready = 1'b1;
                l1_resp_data  = fb_data;
                l1_resp_last  = (beat_cnt == LAST_BEAT);

                if (!fill_slot && s0_valid) begin
                    // Serving Slot 0
                    l1_resp_dest = s0_src;
                    l1_resp_id   = s0_tag;

                    if (beat_cnt == LAST_BEAT) begin
                        if (s1_valid) begin
                            next_state = FILL_FB_L1;
                        end else begin
                            fb_ack       = 1'b1;
                            mshr_free    = 1'b1;
                            mshr_free_id = drain_ready_id;
                            next_state   = IDLE;
                        end
                    end else begin
                        next_state = FILL_FB_L1;
                    end
                end else if (fill_slot || (!s0_valid && s1_valid)) begin
                    // Serving Slot 1
                    l1_resp_dest = s1_src;
                    l1_resp_id   = s1_tag;

                    if (beat_cnt == LAST_BEAT) begin
                        fb_ack       = 1'b1;
                        mshr_free    = 1'b1;
                        mshr_free_id = drain_ready_id;
                        next_state   = IDLE;
                    end else begin
                        next_state = FILL_FB_L1;
                    end
                end else begin
                    fb_ack       = 1'b1;
                    mshr_free    = 1'b1;
                    mshr_free_id = drain_ready_id;
                    next_state   = IDLE;
                end
            end

            default: next_state = IDLE;
        endcase
    end

    // =========================================================================
    // Synchronous State & Datapath Registers (Pure Synchronous Active-High Reset)
    // =========================================================================
    always @(posedge clk) begin
        if (reset) begin
            state                 <= IDLE;
            beat_cnt              <= {WORD_SEL_WIDTH{1'b0}};
            evict_cnt             <= 4'd0;
            drain_phase           <= 2'd0;
            evicted_done          <= 1'b0;
            fill_slot             <= 1'b0;
            abort_latch           <= 1'b0;

            latched_req_addr      <= {ADDR_WIDTH{1'b0}};
            latched_req_id        <= {L1_MSHR_ID_WIDTH{1'b0}};
            latched_req_src       <= 1'b0;
            latched_req_we        <= 1'b0;
            latched_hit_block_idx <= {WAY_IDX_WIDTH{1'b0}};
            latched_wb_hit        <= 1'b0;
            wb_bypass             <= 1'b0;

            drain_m_addr          <= {ADDR_WIDTH{1'b0}};
            drain_ready_id        <= {FB_ID_WIDTH{1'b0}};
            latched_sub_entry     <= {SUB_ENTRY_WIDTH{1'b0}};
            latched_victim_way    <= {WAY_IDX_WIDTH{1'b0}};
            latched_vtag          <= {TAG_WIDTH{1'b0}};
        end else begin
            state <= next_state;

            case (state)
                // -------------------------------------------------------------
                IDLE: begin
                    beat_cnt     <= {WORD_SEL_WIDTH{1'b0}};
                    evict_cnt    <= 4'd0;
                    evicted_done <= 1'b0;
                    fill_slot    <= 1'b0;
                    drain_phase  <= 2'd0;

                    if (fb_full || (abort_latch && !fb_empty && fb_valid)) begin
                        abort_latch       <= 1'b0;
                        drain_m_addr      <= m_addr;
                        drain_ready_id    <= fb_ready_id;
                        latched_sub_entry <= m_sub_entry;
                    end else if (l1d_wr_ready) begin
                        latched_req_addr <= l1d_wr_addr;
                        latched_req_id   <= {L1_MSHR_ID_WIDTH{1'b0}};
                        latched_req_src  <= 1'b1; // L1D
                        latched_req_we   <= 1'b1;
                    end else if (l1d_req_valid) begin
                        latched_req_addr <= l1d_req_addr;
                        latched_req_id   <= l1d_req_id;
                        latched_req_src  <= 1'b1; // L1D
                        latched_req_we   <= 1'b0;
                    end else if (l1i_req_valid) begin
                        latched_req_addr <= l1i_req_addr;
                        latched_req_id   <= l1i_req_id;
                        latched_req_src  <= 1'b0; // L1I
                        latched_req_we   <= 1'b0;
                    end else if (!fb_empty && fb_valid) begin
                        abort_latch       <= 1'b0;
                        drain_m_addr      <= m_addr;
                        drain_ready_id    <= fb_ready_id;
                        latched_sub_entry <= m_sub_entry;
                    end
                end

                // -------------------------------------------------------------
                LOOKUP: begin
                    beat_cnt <= {WORD_SEL_WIDTH{1'b0}};
                    if (!latched_req_we) begin
                        if (hit || wb_hit) begin
                            if (target_fb_full) begin
                                abort_latch <= 1'b1;
                            end else begin
                                abort_latch <= 1'b0;
                            end
                            latched_hit_block_idx <= hit ? hit_block_idx : {WAY_IDX_WIDTH{1'b0}};
                            latched_wb_hit        <= wb_hit && !hit;
                        end else begin
                            if (stall_miss) begin
                                abort_latch <= 1'b1;
                            end else begin
                                abort_latch <= 1'b0;
                            end
                        end
                    end else begin
                        if (hit) begin
                            abort_latch           <= 1'b0;
                            latched_hit_block_idx <= hit_block_idx;
                            wb_bypass             <= 1'b0;
                        end else begin
                            if (wb_full) begin
                                abort_latch <= 1'b1;
                            end else begin
                                abort_latch <= 1'b0;
                            end
                            wb_bypass <= 1'b1;
                        end
                    end
                end

                // -------------------------------------------------------------
                READ: begin
                    if (beat_cnt == LAST_BEAT) begin
                        beat_cnt <= {WORD_SEL_WIDTH{1'b0}};
                    end else begin
                        beat_cnt <= beat_cnt + 1'b1;
                    end
                end

                // -------------------------------------------------------------
                WRITE: begin
                    if (beat_cnt == LAST_BEAT) begin
                        beat_cnt <= {WORD_SEL_WIDTH{1'b0}};
                    end else begin
                        beat_cnt <= beat_cnt + 1'b1;
                    end
                end

                // -------------------------------------------------------------
                DRAIN_FB: begin
                    case (drain_phase)
                        2'd0: begin
                            drain_phase <= 2'd1;
                        end
                        2'd1: begin
                            if (!cache_full) begin
                                drain_phase <= 2'd3;
                                beat_cnt    <= {WORD_SEL_WIDTH{1'b0}};
                            end else begin
                                if (victim_found) begin
                                    latched_victim_way <= victim_block_idx;
                                    drain_phase        <= 2'd2;
                                end
                            end
                        end
                        2'd2: begin
                            drain_phase <= 2'd3;
                            beat_cnt    <= {WORD_SEL_WIDTH{1'b0}};
                        end
                        2'd3: begin
                            if ((!evicted_done) && cache_full && dirty) begin
                                if (!wb_full) begin
                                    latched_vtag <= victim_tag;
                                    evict_cnt    <= 4'd0;
                                end
                            end else begin
                                if (beat_cnt == LAST_BEAT) begin
                                    beat_cnt          <= {WORD_SEL_WIDTH{1'b0}};
                                    evicted_done      <= 1'b0;
                                    latched_sub_entry <= m_sub_entry;
                                end else begin
                                    beat_cnt <= beat_cnt + 1'b1;
                                end
                            end
                        end
                    endcase
                end

                // -------------------------------------------------------------
                EVICT: begin
                    if (evict_cnt == 4'd8) begin
                        evict_cnt    <= 4'd0;
                        evicted_done <= 1'b1;
                        drain_phase  <= 2'd3; // Return directly to Phase 3 fast path
                        beat_cnt     <= {WORD_SEL_WIDTH{1'b0}};
                    end else begin
                        evict_cnt <= evict_cnt + 1'b1;
                    end
                end

                // -------------------------------------------------------------
                FILL_FB_L1: begin
                    if (beat_cnt == LAST_BEAT) begin
                        beat_cnt <= {WORD_SEL_WIDTH{1'b0}};
                        if (!fill_slot && s1_valid) begin
                            fill_slot <= 1'b1;
                        end else begin
                            fill_slot <= 1'b0;
                        end
                    end else begin
                        beat_cnt <= beat_cnt + 1'b1;
                    end
                end

                default: begin
                    beat_cnt <= {WORD_SEL_WIDTH{1'b0}};
                end
            endcase
        end
    end

endmodule
