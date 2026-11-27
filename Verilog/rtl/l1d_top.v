module l1d_top #(
    parameter int ADDR_WIDTH      = cache_pkg::SYS_ADDR_WIDTH,
    parameter int DATA_WIDTH      = cache_pkg::SYS_BEAT_WIDTH,
    parameter int CACHE_BYTES     = cache_pkg::L1_CACHE_BYTES,
    parameter int NUM_WAYS        = cache_pkg::L1_NUM_WAYS,
    parameter int LINE_BYTES      = cache_pkg::SYS_LINE_BYTES,
    parameter int MSHR_ENTRIES    = cache_pkg::L1_MSHR_ENTRIES,
    parameter int MSHR_SUB_SLOTS  = cache_pkg::L1_MSHR_SUB_SLOTS,
    parameter int WB_ENTRIES      = cache_pkg::L1_WB_ENTRIES,
    parameter int LSU_TAG_WIDTH   = cache_pkg::L1_LSU_TAG_WIDTH
) (
    // CPU / LSU Interface
    req_valid,
    req_we,
    req_addr,
    req_tag,
    req_wdata,
    req_ready,
    resp_valid,
    resp_tag,
    resp_data,

    // L2 Demand Read Interface
    l2_ack,
    l2_req_valid,
    l2_req_id,
    l2_req_addr,

    // L2 Fill Return Interface
    l2_resp_ready,
    l2_resp_data,
    l2_resp_id,
    l2_resp_last,

    // L2 Writeback Drain Interface
    l2_wr_ack,
    l2_wr_ready,
    l2_wr_addr,
    l2_wr_data,
    l2_wr_last,

    // System
    clk,
    reset
);
    localparam NUM_SETS          = CACHE_BYTES / (NUM_WAYS * LINE_BYTES);
    localparam OFFSET_WIDTH      = $clog2(LINE_BYTES);
    localparam SET_IDX_WIDTH     = (NUM_SETS > 1) ? $clog2(NUM_SETS) : 1;
    localparam WAY_IDX_WIDTH     = (NUM_WAYS > 1) ? $clog2(NUM_WAYS) : 1;
    localparam TAG_WIDTH         = ADDR_WIDTH - SET_IDX_WIDTH - OFFSET_WIDTH;
    localparam WORDS_PER_LINE    = (LINE_BYTES * 8) / DATA_WIDTH;
    localparam WORD_SEL_WIDTH    = $clog2(WORDS_PER_LINE);
    localparam BYTE_OFFSET_WIDTH = $clog2(DATA_WIDTH / 8);
    localparam BLOCK_ADDR_WIDTH  = ADDR_WIDTH - OFFSET_WIDTH;
    localparam MSHR_ID_WIDTH     = (MSHR_ENTRIES > 1) ? $clog2(MSHR_ENTRIES) : 1;
    localparam WB_ID_WIDTH       = (WB_ENTRIES > 1) ? $clog2(WB_ENTRIES) : 1;
    localparam SLOT_WIDTH        = 1 + 1 + LSU_TAG_WIDTH + WORD_SEL_WIDTH + DATA_WIDTH;
    localparam SUB_ENTRY_WIDTH   = MSHR_SUB_SLOTS * SLOT_WIDTH;

    // =========================================================================
    // Port Declarations
    // =========================================================================
    input                             req_valid;
    input                             req_we;
    input      [ADDR_WIDTH-1:0]       req_addr;
    input      [LSU_TAG_WIDTH-1:0]    req_tag;
    input      [DATA_WIDTH-1:0]       req_wdata;
    output                            req_ready;
    output                            resp_valid;
    output     [LSU_TAG_WIDTH-1:0]    resp_tag;
    output     [DATA_WIDTH-1:0]       resp_data;

    input                             l2_ack;
    output                            l2_req_valid;
    output     [MSHR_ID_WIDTH-1:0]    l2_req_id;
    output     [ADDR_WIDTH-1:0]       l2_req_addr;

    input                             l2_resp_ready;
    input      [DATA_WIDTH-1:0]       l2_resp_data;
    input      [MSHR_ID_WIDTH-1:0]    l2_resp_id;
    input                             l2_resp_last;

    input                             l2_wr_ack;
    output                            l2_wr_ready;
    output     [ADDR_WIDTH-1:0]       l2_wr_addr;
    output     [DATA_WIDTH-1:0]       l2_wr_data;
    output                            l2_wr_last;

    input                             clk;
    input                             reset;

    // =========================================================================
    // Internal Interconnect Wires
    // =========================================================================

    // Controller <-> Data Array
    wire [SET_IDX_WIDTH-1:0]  da_set_idx;
    wire [OFFSET_WIDTH-1:0]   da_block_offset;
    wire [WAY_IDX_WIDTH-1:0]  da_block_idx;
    wire                      da_write_en;
    wire                      da_enable;
    wire                      da_line_mode;
    wire [DATA_WIDTH-1:0]     da_write_data;
    wire [DATA_WIDTH-1:0]     da_data;
    wire                      da_ack;
    wire                      da_busy;

    // Controller <-> Tag Array
    wire [TAG_WIDTH-1:0]      ta_tag;
    wire [SET_IDX_WIDTH-1:0]  ta_set_idx;
    wire                      ta_fill_en;
    wire                      ta_write_en;
    wire                      ta_enable;
    wire [WAY_IDX_WIDTH-1:0]  ta_block_idx;
    wire                      ta_dirty;
    wire                      ta_hit;
    wire [WAY_IDX_WIDTH-1:0]  ta_hit_block_idx;
    wire [TAG_WIDTH-1:0]      ta_victim_tag;
    wire [NUM_WAYS-1:0]       ta_set_valid;

    // Controller <-> PLRU
    wire [SET_IDX_WIDTH-1:0]  plru_set_idx;
    wire                      plru_update;
    wire [WAY_IDX_WIDTH-1:0]  plru_block_idx;
    wire [WAY_IDX_WIDTH-1:0]  plru_victim_block_idx;

    // Controller <-> MSHR
    wire                      mshr_alloc;
    wire                      mshr_free;
    wire [MSHR_ID_WIDTH-1:0]  mshr_free_id;
    wire [ADDR_WIDTH-1:0]     mshr_addr;
    wire                      mshr_is_write;
    wire [LSU_TAG_WIDTH-1:0]  mshr_lsu_tag;
    wire [DATA_WIDTH-1:0]     mshr_wdata;
    wire                      m_hit;
    wire                      m_full;
    wire                      m_sub_full;
    wire [MSHR_ID_WIDTH-1:0]  m_id;
    wire [ADDR_WIDTH-1:0]     m_addr;
    wire [SUB_ENTRY_WIDTH-1:0] m_sub_entry;

    // Controller <-> Fill Buffer
    wire [WORD_SEL_WIDTH-1:0] fb_rd_beat_idx;
    wire                      fb_ack;
    wire                      fb_empty;
    wire                      fb_full;
    wire                      fb_valid;
    wire [MSHR_ID_WIDTH-1:0]  fb_ready_id;
    wire [DATA_WIDTH-1:0]     fb_data;

    // Controller / MSHR <-> Write Buffer
    wire                      wb_push;
    wire [ADDR_WIDTH-1:0]     wb_waddr;
    wire [DATA_WIDTH-1:0]     wb_wdata;
    wire [ADDR_WIDTH-1:0]     wb_snoop_addr;
    wire                      wb_full;
    wire                      wb_hit;
    wire [DATA_WIDTH-1:0]     wb_snoop_data;

    // =========================================================================
    // 1. L1D Controller FSM
    // =========================================================================
    l1d_controller #(
        .ADDR_WIDTH      (ADDR_WIDTH),
        .DATA_WIDTH      (DATA_WIDTH),
        .CACHE_BYTES     (CACHE_BYTES),
        .NUM_WAYS        (NUM_WAYS),
        .LINE_BYTES      (LINE_BYTES),
        .MSHR_ENTRIES    (MSHR_ENTRIES),
        .MSHR_SUB_SLOTS  (MSHR_SUB_SLOTS),
        .LSU_TAG_WIDTH   (LSU_TAG_WIDTH)
    ) u_ctrl (
        // CPU / LSU
        .req_valid        (req_valid),
        .req_we           (req_we),
        .req_addr         (req_addr),
        .req_tag          (req_tag),
        .req_wdata        (req_wdata),
        .req_ready        (req_ready),
        .resp_valid       (resp_valid),
        .resp_tag         (resp_tag),
        .resp_data        (resp_data),

        // Data Array
        .data             (da_data),
        .ack              (da_ack),
        .busy             (da_busy),
        .da_set_idx       (da_set_idx),
        .da_block_offset  (da_block_offset),
        .da_block_idx     (da_block_idx),
        .da_write_en      (da_write_en),
        .da_enable        (da_enable),
        .da_line_mode     (da_line_mode),
        .da_write_data    (da_write_data),

        // Tag Array
        .dirty            (ta_dirty),
        .hit              (ta_hit),
        .hit_block_idx    (ta_hit_block_idx),
        .victim_tag       (ta_victim_tag),
        .set_valid        (ta_set_valid),
        .ta_tag           (ta_tag),
        .ta_set_idx       (ta_set_idx),
        .ta_fill_en       (ta_fill_en),
        .ta_write_en      (ta_write_en),
        .ta_enable        (ta_enable),
        .ta_block_idx     (ta_block_idx),

        // PLRU
        .victim_block_idx (plru_victim_block_idx),
        .plru_set_idx     (plru_set_idx),
        .plru_update      (plru_update),
        .plru_block_idx   (plru_block_idx),

        // MSHR
        .m_hit            (m_hit),
        .m_full           (m_full),
        .m_sub_full       (m_sub_full),
        .m_id             (m_id),
        .m_addr           (m_addr),
        .m_sub_entry      (m_sub_entry),
        .mshr_alloc       (mshr_alloc),
        .mshr_free        (mshr_free),
        .mshr_free_id     (mshr_free_id),
        .mshr_addr        (mshr_addr),
        .mshr_is_write    (mshr_is_write),
        .mshr_lsu_tag     (mshr_lsu_tag),
        .mshr_wdata       (mshr_wdata),

        // Fill Buffer
        .fb_empty         (fb_empty),
        .fb_full          (fb_full),
        .fb_valid         (fb_valid),
        .fb_ready_id      (fb_ready_id),
        .fb_data          (fb_data),
        .rd_beat_idx      (fb_rd_beat_idx),
        .fb_ack           (fb_ack),

        // Write Buffer
        .wb_full          (wb_full),
        .wb_hit           (wb_hit),
        .wb_snoop_data    (wb_snoop_data),
        .wb_push          (wb_push),
        .wb_waddr         (wb_waddr),
        .wb_wdata         (wb_wdata),
        .snoop_addr       (wb_snoop_addr),

        // System
        .clk              (clk),
        .reset            (reset)
    );

    // =========================================================================
    // 2. Data Array
    // =========================================================================
    l1d_data_array #(
        .ADDR_WIDTH      (ADDR_WIDTH),
        .DATA_WIDTH      (DATA_WIDTH),
        .CACHE_BYTES     (CACHE_BYTES),
        .NUM_WAYS        (NUM_WAYS),
        .LINE_BYTES      (LINE_BYTES)
    ) u_data_array (
        .set_idx          (da_set_idx),
        .block_offset     (da_block_offset),
        .write_en         (da_write_en),
        .enable           (da_enable),
        .write_data       (da_write_data),
        .block_idx        (da_block_idx),
        .line_mode        (da_line_mode),
        .clk              (clk),
        .reset            (reset),
        .data             (da_data),
        .ack              (da_ack),
        .busy             (da_busy)
    );

    // =========================================================================
    // 3. Tag Array
    // =========================================================================
    l1d_tag_array #(
        .ADDR_WIDTH      (ADDR_WIDTH),
        .CACHE_BYTES     (CACHE_BYTES),
        .NUM_WAYS        (NUM_WAYS),
        .LINE_BYTES      (LINE_BYTES)
    ) u_tag_array (
        .tag              (ta_tag),
        .set_idx          (ta_set_idx),
        .fill_en          (ta_fill_en),
        .write_en         (ta_write_en),
        .enable           (ta_enable),
        .block_idx        (ta_block_idx),
        .clk              (clk),
        .reset            (reset),
        .dirty            (ta_dirty),
        .hit              (ta_hit),
        .hit_block_idx    (ta_hit_block_idx),
        .victim_tag       (ta_victim_tag),
        .set_valid        (ta_set_valid)
    );

    // =========================================================================
    // 4. Pseudo-LRU Replacement Unit
    // =========================================================================
    l1d_plru #(
        .CACHE_BYTES     (CACHE_BYTES),
        .NUM_WAYS        (NUM_WAYS),
        .LINE_BYTES      (LINE_BYTES)
    ) u_plru (
        .set_idx          (plru_set_idx),
        .update           (plru_update),
        .block_idx        (plru_block_idx),
        .clk              (clk),
        .reset            (reset),
        .victim_block_idx (plru_victim_block_idx)
    );

    // =========================================================================
    // 5. MSHR File & Round-Robin L2 Request Picker
    // =========================================================================
    l1d_mshr #(
        .ADDR_WIDTH      (ADDR_WIDTH),
        .DATA_WIDTH      (DATA_WIDTH),
        .LINE_BYTES      (LINE_BYTES),
        .MSHR_ENTRIES    (MSHR_ENTRIES),
        .MSHR_SUB_SLOTS  (MSHR_SUB_SLOTS),
        .LSU_TAG_WIDTH   (LSU_TAG_WIDTH)
    ) u_mshr (
        .alloc            (mshr_alloc),
        .free             (mshr_free),
        .free_id          (mshr_free_id),
        .addr             (mshr_addr),
        .is_write         (mshr_is_write),
        .lsu_tag          (mshr_lsu_tag),
        .wdata            (mshr_wdata),
        .wb_full          (wb_full),
        .l2_ack           (l2_ack),
        .clk              (clk),
        .reset            (reset),
        .m_hit            (m_hit),
        .m_full           (m_full),
        .m_sub_full       (m_sub_full),
        .m_id             (m_id),
        .m_sub_entry      (m_sub_entry),
        .m_addr           (m_addr),
        .l2_req_valid     (l2_req_valid),
        .l2_req_id        (l2_req_id),
        .l2_req_addr      (l2_req_addr)
    );

    // =========================================================================
    // 6. Fill Buffer & Round-Robin Drain Picker
    // =========================================================================
    l1d_fill_buffer #(
        .DATA_WIDTH      (DATA_WIDTH),
        .LINE_BYTES      (LINE_BYTES),
        .FB_ENTRIES      (MSHR_ENTRIES)
    ) u_fb (
        .l2_resp_ready    (l2_resp_ready),
        .l2_resp_data     (l2_resp_data),
        .l2_resp_id       (l2_resp_id),
        .last             (l2_resp_last),
        .rd_beat_idx      (fb_rd_beat_idx),
        .fb_ack           (fb_ack),
        .clk              (clk),
        .reset            (reset),
        .fb_valid         (fb_valid),
        .fb_ready_id      (fb_ready_id),
        .fb_data          (fb_data),
        .fb_empty         (fb_empty),
        .fb_full          (fb_full)
    );

    // =========================================================================
    // 7. Write Buffer & Integrated L2 Drain Unit
    // =========================================================================
    l1d_write_buffer #(
        .ADDR_WIDTH      (ADDR_WIDTH),
        .DATA_WIDTH      (DATA_WIDTH),
        .LINE_BYTES      (LINE_BYTES),
        .WB_ENTRIES      (WB_ENTRIES)
    ) u_wb (
        .wb_push          (wb_push),
        .wb_waddr         (wb_waddr),
        .wb_wdata         (wb_wdata),
        .snoop_addr       (wb_snoop_addr),
        .l2_wr_ack        (l2_wr_ack),
        .clk              (clk),
        .reset            (reset),
        .wb_full          (wb_full),
        .wb_hit           (wb_hit),
        .wb_snoop_data    (wb_snoop_data),
        .l2_wr_ready      (l2_wr_ready),
        .l2_wr_addr       (l2_wr_addr),
        .l2_wr_data       (l2_wr_data),
        .l2_wr_last       (l2_wr_last)
    );

endmodule
