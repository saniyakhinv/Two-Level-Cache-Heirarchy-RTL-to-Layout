// =============================================================================
// Module Name: cache
// Description: Integrated Level 1 Data (L1D) and Level 2 (L2) Cache Top-Level.
//              Encapsulates l1d_top (L1D Cache) and l2_top (Unified L2 Cache).
// Standard:    SystemVerilog / Verilog-2001
// =============================================================================

module cache #(
    parameter int ADDR_WIDTH         = cache_pkg::SYS_ADDR_WIDTH,
    parameter int DATA_WIDTH         = cache_pkg::SYS_BEAT_WIDTH,
    parameter int LINE_BYTES         = cache_pkg::SYS_LINE_BYTES,
    // L1D Parameters
    parameter int L1_CACHE_BYTES     = cache_pkg::L1_CACHE_BYTES,
    parameter int L1_NUM_WAYS        = cache_pkg::L1_NUM_WAYS,
    parameter int L1_MSHR_ENTRIES    = cache_pkg::L1_MSHR_ENTRIES,
    parameter int L1_MSHR_SUB_SLOTS  = cache_pkg::L1_MSHR_SUB_SLOTS,
    parameter int L1_WB_ENTRIES      = cache_pkg::L1_WB_ENTRIES,
    parameter int L1_LSU_TAG_WIDTH   = cache_pkg::L1_LSU_TAG_WIDTH,
    // L2 Parameters
    parameter int L2_CACHE_BYTES     = cache_pkg::L2_CACHE_BYTES,
    parameter int L2_NUM_WAYS        = cache_pkg::L2_NUM_WAYS,
    parameter int L2_MSHR_ENTRIES    = cache_pkg::L2_MSHR_ENTRIES,
    parameter int L2_MSHR_SUB_SLOTS  = cache_pkg::L2_MSHR_SUB_SLOTS,
    parameter int L2_WB_ENTRIES      = cache_pkg::L2_WB_ENTRIES
) (
    // System
    clk,
    reset,

    // CPU / LSU Interface (to L1D Cache)
    req_valid,
    req_we,
    req_addr,
    req_tag,
    req_wdata,
    req_ready,
    resp_valid,
    resp_tag,
    resp_data,

    // L1I Demand Read Interface (to Unified L2 Cache)
    l1i_req_valid,
    l1i_req_addr,
    l1i_req_id,
    l1i_fb_full,
    l1i_ack,

    // Shared L1 Response Interface (0 = L1I, 1 = L1D)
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
    localparam L1_MSHR_ID_WIDTH = (L1_MSHR_ENTRIES > 1) ? $clog2(L1_MSHR_ENTRIES) : 1;
    localparam L2_MSHR_ID_WIDTH = (L2_MSHR_ENTRIES > 1) ? $clog2(L2_MSHR_ENTRIES) : 1;

    // =========================================================================
    // Port Declarations (Non-ANSI for clean parameter binding in Icarus)
    // =========================================================================
    input                              clk;
    input                              reset;

    // CPU / LSU Interface
    input                              req_valid;
    input                              req_we;
    input       [ADDR_WIDTH-1:0]       req_addr;
    input       [L1_LSU_TAG_WIDTH-1:0] req_tag;
    input       [DATA_WIDTH-1:0]       req_wdata;
    output                             req_ready;
    output                             resp_valid;
    output      [L1_LSU_TAG_WIDTH-1:0] resp_tag;
    output      [DATA_WIDTH-1:0]       resp_data;

    // L1I Demand Read Port
    input                              l1i_req_valid;
    input       [ADDR_WIDTH-1:0]       l1i_req_addr;
    input       [L1_MSHR_ID_WIDTH-1:0] l1i_req_id;
    input                              l1i_fb_full;
    output                             l1i_ack;

    // Shared L1 Response Interface
    output                             l1_resp_ready;
    output                             l1_resp_dest;
    output      [DATA_WIDTH-1:0]       l1_resp_data;
    output      [L1_MSHR_ID_WIDTH-1:0] l1_resp_id;
    output                             l1_resp_last;

    // DRAM Memory Read Interface
    output                             mem_req_valid;
    output      [L2_MSHR_ID_WIDTH-1:0] mem_req_id;
    output      [ADDR_WIDTH-1:0]       mem_req_addr;
    input                              mem_ack;

    // DRAM Memory Return Interface
    input                              mem_resp_ready;
    input       [DATA_WIDTH-1:0]       mem_resp_data;
    input       [L2_MSHR_ID_WIDTH-1:0] mem_resp_id;
    input                              mem_resp_last;

    // DRAM Memory Writeback Interface
    output                             mem_wr_ready;
    output      [ADDR_WIDTH-1:0]       mem_wr_addr;
    output      [DATA_WIDTH-1:0]       mem_wr_data;
    output                             mem_wr_last;
    input                              mem_wr_ack;

    // =========================================================================
    // Interconnect Wires between L1D and L2
    // =========================================================================
    // L1D Demand Read Channel -> L2
    wire                            l1d_req_valid;
    wire [L1_MSHR_ID_WIDTH-1:0]     l1d_req_id;
    wire [ADDR_WIDTH-1:0]           l1d_req_addr;
    wire                            l1d_ack;

    // L1D Dirty Write-Back Channel -> L2
    wire                            l1d_wr_ready;
    wire [ADDR_WIDTH-1:0]           l1d_wr_addr;
    wire [DATA_WIDTH-1:0]           l1d_wr_data;
    wire                            l1d_wr_last;
    wire                            l1d_wr_ack;

    // Filtered Return Stream into L1D (dest == 1'b1 selects L1D)
    wire                            l1d_resp_ready = l1_resp_ready & l1_resp_dest;
    wire [DATA_WIDTH-1:0]           l1d_resp_data  = l1_resp_data;
    wire [L1_MSHR_ID_WIDTH-1:0]     l1d_resp_id    = l1_resp_id;
    wire                            l1d_resp_last  = l1_resp_last;

    // =========================================================================
    // Level 1 Data (L1D) Cache Instance
    // =========================================================================
    l1d_top #(
        .ADDR_WIDTH      (ADDR_WIDTH),
        .DATA_WIDTH      (DATA_WIDTH),
        .CACHE_BYTES     (L1_CACHE_BYTES),
        .NUM_WAYS        (L1_NUM_WAYS),
        .LINE_BYTES      (LINE_BYTES),
        .MSHR_ENTRIES    (L1_MSHR_ENTRIES),
        .MSHR_SUB_SLOTS  (L1_MSHR_SUB_SLOTS),
        .WB_ENTRIES      (L1_WB_ENTRIES),
        .LSU_TAG_WIDTH   (L1_LSU_TAG_WIDTH)
    ) u_l1d (
        // CPU / LSU Interface
        .req_valid       (req_valid),
        .req_we          (req_we),
        .req_addr        (req_addr),
        .req_tag         (req_tag),
        .req_wdata       (req_wdata),
        .req_ready       (req_ready),
        .resp_valid      (resp_valid),
        .resp_tag        (resp_tag),
        .resp_data       (resp_data),

        // L2 Demand Read Interface
        .l2_ack          (l1d_ack),
        .l2_req_valid    (l1d_req_valid),
        .l2_req_id       (l1d_req_id),
        .l2_req_addr     (l1d_req_addr),

        // L2 Fill Return Interface
        .l2_resp_ready   (l1d_resp_ready),
        .l2_resp_data    (l1d_resp_data),
        .l2_resp_id      (l1d_resp_id),
        .l2_resp_last    (l1d_resp_last),

        // L2 Writeback Drain Interface
        .l2_wr_ack       (l1d_wr_ack),
        .l2_wr_ready     (l1d_wr_ready),
        .l2_wr_addr      (l1d_wr_addr),
        .l2_wr_data      (l1d_wr_data),
        .l2_wr_last      (l1d_wr_last),

        // System
        .clk             (clk),
        .reset           (reset)
    );

    // =========================================================================
    // Unified Level 2 (L2) Cache Top-Level Instance
    // =========================================================================
    l2_top #(
        .ADDR_WIDTH      (ADDR_WIDTH),
        .DATA_WIDTH      (DATA_WIDTH),
        .CACHE_BYTES     (L2_CACHE_BYTES),
        .NUM_WAYS        (L2_NUM_WAYS),
        .LINE_BYTES      (LINE_BYTES),
        .MSHR_ENTRIES    (L2_MSHR_ENTRIES),
        .MSHR_SUB_SLOTS  (L2_MSHR_SUB_SLOTS),
        .WB_ENTRIES      (L2_WB_ENTRIES),
        .L1_MSHR_ENTRIES (L1_MSHR_ENTRIES)
    ) u_l2 (
        // System
        .clk             (clk),
        .reset           (reset),

        // L1I Demand Read Port (from external CPU instruction fetch)
        .l1i_req_valid   (l1i_req_valid),
        .l1i_req_addr    (l1i_req_addr),
        .l1i_req_id      (l1i_req_id),
        .l1i_fb_full     (l1i_fb_full),
        .l1i_ack         (l1i_ack),

        // L1D Demand Read Port (from L1D Cache)
        .l1d_req_valid   (l1d_req_valid),
        .l1d_req_addr    (l1d_req_addr),
        .l1d_req_id      (l1d_req_id),
        .l1d_fb_full     (1'b0),
        .l1d_ack         (l1d_ack),

        // L1D Dirty Write-Back Port (from L1D Cache)
        .l1d_wr_ready    (l1d_wr_ready),
        .l1d_wr_addr     (l1d_wr_addr),
        .l1d_wr_data     (l1d_wr_data),
        .l1d_wr_last     (l1d_wr_last),
        .l1d_wr_ack      (l1d_wr_ack),

        // Shared L1 Response Interface
        .l1_resp_ready   (l1_resp_ready),
        .l1_resp_dest    (l1_resp_dest),
        .l1_resp_data    (l1_resp_data),
        .l1_resp_id      (l1_resp_id),
        .l1_resp_last    (l1_resp_last),

        // DRAM Memory Read Interface
        .mem_req_valid   (mem_req_valid),
        .mem_req_id      (mem_req_id),
        .mem_req_addr    (mem_req_addr),
        .mem_ack         (mem_ack),

        // DRAM Memory Return Interface
        .mem_resp_ready  (mem_resp_ready),
        .mem_resp_data   (mem_resp_data),
        .mem_resp_id     (mem_resp_id),
        .mem_resp_last   (mem_resp_last),

        // DRAM Memory Writeback Interface
        .mem_wr_ready    (mem_wr_ready),
        .mem_wr_addr     (mem_wr_addr),
        .mem_wr_data     (mem_wr_data),
        .mem_wr_last     (mem_wr_last),
        .mem_wr_ack      (mem_wr_ack)
    );

endmodule
