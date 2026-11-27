// =============================================================================
// Module Name: l2_top
// Description: Unified Level 2 (L2) Cache Top-Level Module.
//              Encapsulates l2_controller, l2_data_array, l2_tag_array,
//              l2_rrip, l2_mshr, l2_fill_buffer, and l2_wb.
// Standard:    SystemVerilog / Verilog-2001
// Reference:   docs/L2 Cache Microarchitecture Specification.md (Section 9)
// =============================================================================

module l2_top #(
    parameter int ADDR_WIDTH      = cache_pkg::SYS_ADDR_WIDTH,
    parameter int DATA_WIDTH      = cache_pkg::SYS_BEAT_WIDTH,
    parameter int CACHE_BYTES     = cache_pkg::L2_CACHE_BYTES,
    parameter int NUM_WAYS        = cache_pkg::L2_NUM_WAYS,
    parameter int LINE_BYTES      = cache_pkg::SYS_LINE_BYTES,
    parameter int MSHR_ENTRIES    = cache_pkg::L2_MSHR_ENTRIES,
    parameter int MSHR_SUB_SLOTS  = cache_pkg::L2_MSHR_SUB_SLOTS,
    parameter int WB_ENTRIES      = cache_pkg::L2_WB_ENTRIES,
    parameter int L1_MSHR_ENTRIES = cache_pkg::L1_MSHR_ENTRIES
) (
    // System
    clk,
    reset,

    // L1I Demand Read Port
    l1i_req_valid,
    l1i_req_addr,
    l1i_req_id,
    l1i_fb_full,
    l1i_ack,

    // L1D Demand Read Port
    l1d_req_valid,
    l1d_req_addr,
    l1d_req_id,
    l1d_fb_full,
    l1d_ack,

    // L1D Dirty Write-Back Port
    l1d_wr_ready,
    l1d_wr_addr,
    l1d_wr_data,
    l1d_wr_last,
    l1d_wr_ack,

    // L1 Response Interface
    l1_resp_ready,
    l1_resp_dest,
    l1_resp_data,
    l1_resp_id,
    l1_resp_last,

    // DRAM Memory Read Interface
    mem_req_valid,
    mem_req_id,
    mem_req_addr,
    mem_ack,

    // DRAM Memory Return Interface
    mem_resp_ready,
    mem_resp_data,
    mem_resp_id,
    mem_resp_last,

    // DRAM Memory Writeback Interface
    mem_wr_ready,
    mem_wr_addr,
    mem_wr_data,
    mem_wr_last,
    mem_wr_ack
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
    localparam SLOT_WIDTH        = 1 + 1 + 1 + L1_MSHR_ID_WIDTH; // {sub_valid, is_write, req_src, l1_tag}
    localparam SUB_ENTRY_WIDTH   = MSHR_SUB_SLOTS * SLOT_WIDTH;

    // =========================================================================
    // Port Declarations (Non-ANSI for clean parameter binding in Icarus)
    // =========================================================================
    input                             clk;
    input                             reset;

    // L1I Demand Read Port
    input                             l1i_req_valid;
    input      [ADDR_WIDTH-1:0]       l1i_req_addr;
    input      [L1_MSHR_ID_WIDTH-1:0] l1i_req_id;
    input                             l1i_fb_full;
    output                            l1i_ack;

    // L1D Demand Read Port
    input                             l1d_req_valid;
    input      [ADDR_WIDTH-1:0]       l1d_req_addr;
    input      [L1_MSHR_ID_WIDTH-1:0] l1d_req_id;
    input                             l1d_fb_full;
    output                            l1d_ack;

    // L1D Dirty Write-Back Port
    input                             l1d_wr_ready;
    input      [ADDR_WIDTH-1:0]       l1d_wr_addr;
    input      [DATA_WIDTH-1:0]       l1d_wr_data;
    input                             l1d_wr_last;
    output                            l1d_wr_ack;

    // L1 Response Interface
    output                            l1_resp_ready;
    output                            l1_resp_dest;
    output     [DATA_WIDTH-1:0]       l1_resp_data;
    output     [L1_MSHR_ID_WIDTH-1:0] l1_resp_id;
    output                            l1_resp_last;

    // DRAM Memory Read Interface
    output                            mem_req_valid;
    output     [MSHR_ID_WIDTH-1:0]    mem_req_id;
    output     [ADDR_WIDTH-1:0]       mem_req_addr;
    input                             mem_ack;

    // DRAM Memory Return Interface
    input                             mem_resp_ready;
    input      [DATA_WIDTH-1:0]       mem_resp_data;
    input      [FB_ID_WIDTH-1:0]      mem_resp_id;
    input                             mem_resp_last;

    // DRAM Memory Writeback Interface
    output                            mem_wr_ready;
    output     [ADDR_WIDTH-1:0]       mem_wr_addr;
    output     [DATA_WIDTH-1:0]       mem_wr_data;
    output                            mem_wr_last;
    input                             mem_wr_ack;

    // =========================================================================
    // Internal Interconnect Wires
    // =========================================================================

    // Controller <-> Data Array
    wire [SET_IDX_WIDTH-1:0]    da_set_idx;
    wire [OFFSET_WIDTH-1:0]     da_block_offset;
    wire [WAY_IDX_WIDTH-1:0]    da_block_idx;
    wire                        da_write_en;
    wire                        da_enable;
    wire                        da_line_mode;
    wire [DATA_WIDTH-1:0]       da_write_data;
    wire [DATA_WIDTH-1:0]       da_data;
    wire                        da_ack;
    wire                        da_busy;

    // Controller <-> Tag Array
    wire [TAG_WIDTH-1:0]        ta_tag;
    wire [SET_IDX_WIDTH-1:0]    ta_set_idx;
    wire                        ta_fill_en;
    wire                        ta_write_en;
    wire                        ta_enable;
    wire [WAY_IDX_WIDTH-1:0]    ta_block_idx;
    wire                        ta_dirty;
    wire                        ta_hit;
    wire [WAY_IDX_WIDTH-1:0]    ta_hit_block_idx;
    wire [TAG_WIDTH-1:0]        ta_victim_tag;
    wire [NUM_WAYS-1:0]         ta_set_valid;

    // Controller <-> RRIP
    wire [SET_IDX_WIDTH-1:0]    rrip_set_idx;
    wire                        rrip_update;
    wire [WAY_IDX_WIDTH-1:0]    rrip_block_idx;
    wire                        rrip_get_victim;
    wire                        rrip_is_fill;
    wire [WAY_IDX_WIDTH-1:0]    rrip_victim_block_idx;
    wire                        rrip_victim_found;

    // Controller <-> MSHR
    wire                        m_hit;
    wire                        m_full;
    wire                        m_sub_full;
    wire [MSHR_ID_WIDTH-1:0]    m_id;
    wire [ADDR_WIDTH-1:0]       m_addr;
    wire [SUB_ENTRY_WIDTH-1:0]  m_sub_entry;
    wire                        mshr_alloc;
    wire                        mshr_free;
    wire [MSHR_ID_WIDTH-1:0]    mshr_free_id;
    wire [ADDR_WIDTH-1:0]       mshr_addr;
    wire                        mshr_is_write;
    wire                        mshr_req_src;
    wire [L1_MSHR_ID_WIDTH-1:0] mshr_l1_tag;

    // Controller <-> Fill Buffer
    wire                        fb_empty;
    wire                        fb_full;
    wire                        fb_valid;
    wire [FB_ID_WIDTH-1:0]      fb_ready_id;
    wire [DATA_WIDTH-1:0]       fb_data;
    wire [WORD_SEL_WIDTH-1:0]   rd_beat_idx;
    wire                        fb_ack;

    // Controller <-> Write Buffer
    wire                        wb_full;
    wire                        wb_hit;
    wire [DATA_WIDTH-1:0]       wb_snoop_data;
    wire                        wb_push;
    wire [ADDR_WIDTH-1:0]       wb_waddr;
    wire [DATA_WIDTH-1:0]       wb_wdata;
    wire [ADDR_WIDTH-1:0]       snoop_addr;
    wire [WORD_SEL_WIDTH-1:0]   snoop_beat_idx;

    // =========================================================================
    // Module Instantiations
    // =========================================================================

    // 1. Unified L2 Cache Controller
    l2_controller #(
        .ADDR_WIDTH      (ADDR_WIDTH),
        .DATA_WIDTH      (DATA_WIDTH),
        .CACHE_BYTES     (CACHE_BYTES),
        .NUM_WAYS        (NUM_WAYS),
        .L1_MSHR_ENTRIES (L1_MSHR_ENTRIES),
        .LINE_BYTES      (LINE_BYTES),
        .MSHR_ENTRIES    (MSHR_ENTRIES),
        .MSHR_SUB_SLOTS  (MSHR_SUB_SLOTS)
    ) u_controller (
        .l1i_req_valid   (l1i_req_valid),
        .l1i_req_addr    (l1i_req_addr),
        .l1i_req_id      (l1i_req_id),
        .l1i_fb_full     (l1i_fb_full),
        .l1i_ack         (l1i_ack),

        .l1d_req_valid   (l1d_req_valid),
        .l1d_req_addr    (l1d_req_addr),
        .l1d_req_id      (l1d_req_id),
        .l1d_fb_full     (l1d_fb_full),
        .l1d_ack         (l1d_ack),

        .l1d_wr_ready    (l1d_wr_ready),
        .l1d_wr_addr     (l1d_wr_addr),
        .l1d_wr_data     (l1d_wr_data),
        .l1d_wr_last     (l1d_wr_last),
        .l1d_wr_ack      (l1d_wr_ack),

        .l1_resp_ready   (l1_resp_ready),
        .l1_resp_dest    (l1_resp_dest),
        .l1_resp_data    (l1_resp_data),
        .l1_resp_id      (l1_resp_id),
        .l1_resp_last    (l1_resp_last),

        .data            (da_data),
        .ack             (da_ack),
        .busy            (da_busy),
        .da_set_idx      (da_set_idx),
        .da_block_offset (da_block_offset),
        .da_block_idx    (da_block_idx),
        .da_write_en     (da_write_en),
        .da_enable       (da_enable),
        .da_line_mode    (da_line_mode),
        .da_write_data   (da_write_data),

        .dirty           (ta_dirty),
        .hit             (ta_hit),
        .hit_block_idx   (ta_hit_block_idx),
        .victim_tag      (ta_victim_tag),
        .set_valid       (ta_set_valid),
        .ta_tag          (ta_tag),
        .ta_set_idx      (ta_set_idx),
        .ta_fill_en      (ta_fill_en),
        .ta_write_en     (ta_write_en),
        .ta_enable       (ta_enable),
        .ta_block_idx    (ta_block_idx),

        .victim_block_idx(rrip_victim_block_idx),
        .victim_found    (rrip_victim_found),
        .rrip_set_idx    (rrip_set_idx),
        .rrip_get_victim (rrip_get_victim),
        .rrip_update     (rrip_update),
        .rrip_is_fill    (rrip_is_fill),
        .rrip_block_idx  (rrip_block_idx),

        .m_hit           (m_hit),
        .m_full          (m_full),
        .m_sub_full      (m_sub_full),
        .m_id            (m_id),
        .m_addr          (m_addr),
        .m_sub_entry     (m_sub_entry),
        .mshr_alloc      (mshr_alloc),
        .mshr_free       (mshr_free),
        .mshr_free_id    (mshr_free_id),
        .mshr_addr       (mshr_addr),
        .mshr_is_write   (mshr_is_write),
        .mshr_req_src    (mshr_req_src),
        .mshr_l1_tag     (mshr_l1_tag),

        .fb_empty        (fb_empty),
        .fb_full         (fb_full),
        .fb_valid        (fb_valid),
        .fb_ready_id     (fb_ready_id),
        .fb_data         (fb_data),
        .rd_beat_idx     (rd_beat_idx),
        .fb_ack          (fb_ack),

        .wb_full         (wb_full),
        .wb_hit          (wb_hit),
        .wb_snoop_data   (wb_snoop_data),
        .wb_push         (wb_push),
        .wb_waddr        (wb_waddr),
        .wb_wdata        (wb_wdata),
        .snoop_addr      (snoop_addr),
        .snoop_beat_idx  (snoop_beat_idx),

        .clk             (clk),
        .reset           (reset)
    );

    // 2. Synchronous 1-Cycle Registered Data SRAM Array
    l2_data_array #(
        .ADDR_WIDTH      (ADDR_WIDTH),
        .DATA_WIDTH      (DATA_WIDTH),
        .CACHE_BYTES     (CACHE_BYTES),
        .NUM_WAYS        (NUM_WAYS),
        .LINE_BYTES      (LINE_BYTES)
    ) u_data_array (
        .set_idx         (da_set_idx),
        .block_offset    (da_block_offset),
        .write_en        (da_write_en),
        .enable          (da_enable),
        .write_data      (da_write_data),
        .block_idx       (da_block_idx),
        .line_mode       (da_line_mode),
        .clk             (clk),
        .reset           (reset),
        .data            (da_data),
        .ack             (da_ack),
        .busy            (da_busy)
    );

    // 3. Synchronous 1-Cycle Registered Tag SRAM Array
    l2_tag_array #(
        .ADDR_WIDTH      (ADDR_WIDTH),
        .CACHE_BYTES     (CACHE_BYTES),
        .NUM_WAYS        (NUM_WAYS),
        .LINE_BYTES      (LINE_BYTES)
    ) u_tag_array (
        .tag             (ta_tag),
        .set_idx         (ta_set_idx),
        .fill_en         (ta_fill_en),
        .write_en        (ta_write_en),
        .enable          (ta_enable),
        .block_idx       (ta_block_idx),
        .clk             (clk),
        .reset           (reset),
        .dirty           (ta_dirty),
        .hit             (ta_hit),
        .hit_block_idx   (ta_hit_block_idx),
        .victim_tag      (ta_victim_tag),
        .set_valid       (ta_set_valid)
    );

    // 4. Re-Reference Interval Prediction (RRIP) Replacement Unit
    l2_rrip #(
        .CACHE_BYTES     (CACHE_BYTES),
        .NUM_WAYS        (NUM_WAYS),
        .LINE_BYTES      (LINE_BYTES)
    ) u_rrip (
        .set_idx         (rrip_set_idx),
        .update          (rrip_update),
        .block_idx       (rrip_block_idx),
        .clk             (clk),
        .reset           (reset),
        .victim_block_idx(rrip_victim_block_idx),
        .get_victim      (rrip_get_victim),
        .is_fill         (rrip_is_fill),
        .victim_found    (rrip_victim_found)
    );

    // 5. MSHR File & DRAM Request Picker
    l2_mshr #(
        .ADDR_WIDTH      (ADDR_WIDTH),
        .DATA_WIDTH      (DATA_WIDTH),
        .LINE_BYTES      (LINE_BYTES),
        .MSHR_ENTRIES    (MSHR_ENTRIES),
        .MSHR_SUB_SLOTS  (MSHR_SUB_SLOTS),
        .L1_MSHR_ENTRIES (L1_MSHR_ENTRIES)
    ) u_mshr (
        .alloc           (mshr_alloc),
        .free            (mshr_free),
        .free_id         (mshr_free_id),
        .addr            (mshr_addr),
        .is_write        (mshr_is_write),
        .req_src         (mshr_req_src),
        .l1_tag          (mshr_l1_tag),
        .wb_full         (wb_full),
        .mem_ack         (mem_ack),
        .clk             (clk),
        .reset           (reset),
        .m_hit           (m_hit),
        .m_full          (m_full),
        .m_sub_full      (m_sub_full),
        .m_sub_entry     (m_sub_entry),
        .m_id            (m_id),
        .m_addr          (m_addr),
        .mem_req_valid   (mem_req_valid),
        .mem_req_id      (mem_req_id),
        .mem_req_addr    (mem_req_addr)
    );

    // 6. Fill Buffer
    l2_fill_buffer #(
        .DATA_WIDTH      (DATA_WIDTH),
        .LINE_BYTES      (LINE_BYTES),
        .FB_ENTRIES      (MSHR_ENTRIES)
    ) u_fill_buffer (
        .mem_resp_ready  (mem_resp_ready),
        .mem_resp_data   (mem_resp_data),
        .mem_resp_id     (mem_resp_id),
        .mem_last        (mem_resp_last),
        .rd_beat_idx     (rd_beat_idx),
        .fb_ack          (fb_ack),
        .clk             (clk),
        .reset           (reset),
        .fb_valid        (fb_valid),
        .fb_ready_id     (fb_ready_id),
        .fb_data         (fb_data),
        .fb_empty        (fb_empty),
        .fb_full         (fb_full)
    );

    // 7. Write Buffer (FIFO with youngest-to-oldest associative snooping)
    l2_wb #(
        .ADDR_WIDTH      (ADDR_WIDTH),
        .DATA_WIDTH      (DATA_WIDTH),
        .LINE_BYTES      (LINE_BYTES),
        .WB_ENTRIES      (WB_ENTRIES)
    ) u_wb (
        .wb_push         (wb_push),
        .wb_waddr        (wb_waddr),
        .wb_wdata        (wb_wdata),
        .snoop_addr      (snoop_addr),
        .snoop_beat_idx  (snoop_beat_idx),
        .mem_wr_ack      (mem_wr_ack),
        .clk             (clk),
        .reset           (reset),
        .wb_full         (wb_full),
        .wb_hit          (wb_hit),
        .wb_snoop_data   (wb_snoop_data),
        .mem_wr_ready    (mem_wr_ready),
        .mem_wr_addr     (mem_wr_addr),
        .mem_wr_data     (mem_wr_data),
        .mem_wr_last     (mem_wr_last)
    );

endmodule
