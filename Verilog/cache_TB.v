`timescale 1ns / 1ps

module tb_cache;

    // =========================================================================
    // 1. Parameters & Clock / Reset
    // =========================================================================
    parameter ADDR_WIDTH = 16;
    parameter DATA_WIDTH = 64;
    parameter CLK_PERIOD = 10.0; // 100 MHz (safe for pre-synth, post-synth, and post-PnR)

    reg clk;
    reg reset;

    initial begin
        clk = 1'b0;
        forever #(CLK_PERIOD / 2.0) clk = ~clk;
    end

    // =========================================================================
    // 2. Top-Level DUT Signals (Matches cache.v Boundary Across All 3 Stages)
    // =========================================================================
    // CPU / LSU Interface (to L1D)
    reg                   req_valid;
    reg                   req_we;
    reg  [ADDR_WIDTH-1:0] req_addr;
    reg  [2:0]            req_tag;
    reg  [DATA_WIDTH-1:0] req_wdata;
    wire                  req_ready;
    wire                  resp_valid;
    wire [2:0]            resp_tag;
    wire [DATA_WIDTH-1:0] resp_data;

    // L1I Interface (to L2)
    reg                   l1i_req_valid;
    reg  [ADDR_WIDTH-1:0] l1i_req_addr;
    reg  [1:0]            l1i_req_id;
    wire                  l1i_ack;
    reg                   l1i_fb_full;

    // Shared L1 Response Bus (from L2)
    wire                  l1_resp_ready;
    wire                  l1_resp_dest;
    wire [DATA_WIDTH-1:0] l1_resp_data;
    wire [1:0]            l1_resp_id;
    wire                  l1_resp_last;

    // Main Memory / DRAM Interface (from L2)
    wire                  mem_req_valid;
    wire [1:0]            mem_req_id;
    wire [ADDR_WIDTH-1:0] mem_req_addr;
    reg                   mem_ack;

    reg                   mem_resp_ready;
    reg  [DATA_WIDTH-1:0] mem_resp_data;
    reg  [1:0]            mem_resp_id;
    reg                   mem_resp_last;

    wire                  mem_wr_ready;
    wire [ADDR_WIDTH-1:0] mem_wr_addr;
    wire [DATA_WIDTH-1:0] mem_wr_data;
    wire                  mem_wr_last;
    reg                   mem_wr_ack;

    // =========================================================================
    // 3. Instantiate Top-Level Cache DUT
    //    (Note: No #(parameters) override here so gate-level netlists match!)
    // =========================================================================
    cache dut (
        .clk            (clk),
        .reset          (reset),

        // CPU / LSU
        .req_valid      (req_valid),
        .req_we         (req_we),
        .req_addr       (req_addr),
        .req_tag        (req_tag),
        .req_wdata      (req_wdata),
        .req_ready      (req_ready),
        .resp_valid     (resp_valid),
        .resp_tag       (resp_tag),
        .resp_data      (resp_data),

        // L1I
        .l1i_req_valid  (l1i_req_valid),
        .l1i_req_addr   (l1i_req_addr),
        .l1i_req_id     (l1i_req_id),
        .l1i_ack        (l1i_ack),
        .l1i_fb_full    (l1i_fb_full),

        // Shared L1 Response
        .l1_resp_ready  (l1_resp_ready),
        .l1_resp_dest   (l1_resp_dest),
        .l1_resp_data   (l1_resp_data),
        .l1_resp_id     (l1_resp_id),
        .l1_resp_last   (l1_resp_last),

        // Main Memory / DRAM
        .mem_req_valid  (mem_req_valid),
        .mem_req_id     (mem_req_id),
        .mem_req_addr   (mem_req_addr),
        .mem_ack        (mem_ack),
        .mem_resp_ready (mem_resp_ready),
        .mem_resp_data  (mem_resp_data),
        .mem_resp_id    (mem_resp_id),
        .mem_resp_last  (mem_resp_last),
        .mem_wr_ready   (mem_wr_ready),
        .mem_wr_addr    (mem_wr_addr),
        .mem_wr_data    (mem_wr_data),
        .mem_wr_last    (mem_wr_last),
        .mem_wr_ack     (mem_wr_ack)
    );

    // =========================================================================
    // 4. Behavioral Backing DRAM Model (8192 x 64-bit words = 64 KB)
    // =========================================================================
    reg [63:0] main_mem [0:8191];
    integer i;

    // DRAM Read Fetch Queue (handles L2 mem_req -> 8-beat mem_resp burst)
    reg                  dram_busy;
    reg [1:0]            dram_id;
    reg [ADDR_WIDTH-1:0] dram_base_addr;
    reg [3:0]            dram_beat;
    reg [2:0]            dram_latency_cnt;

    always @(posedge clk) begin
        if (reset) begin
            mem_ack          <= 1'b0;
            mem_resp_ready   <= 1'b0;
            mem_resp_data    <= 64'd0;
            mem_resp_id      <= 2'd0;
            mem_resp_last    <= 1'b0;
            dram_busy        <= 1'b0;
            dram_beat        <= 4'd0;
            dram_latency_cnt <= 3'd0;
        end else begin
            // Default pulse deassertions (#2 delay prevents gate-level hold races)
            #2;
            mem_ack        <= 1'b0;
            mem_resp_ready <= 1'b0;
            mem_resp_last  <= 1'b0;

            if (!dram_busy && mem_req_valid) begin
                dram_busy        <= 1'b1;
                dram_id          <= mem_req_id;
                dram_base_addr   <= {mem_req_addr[15:6], 6'b000000};
                dram_beat        <= 4'd0;
                dram_latency_cnt <= 3'd3; // 3-cycle simulated DRAM access latency
                mem_ack          <= 1'b1;
            end else if (dram_busy) begin
                if (dram_latency_cnt > 0) begin
                    dram_latency_cnt <= dram_latency_cnt - 3'd1;
                end else begin
                    mem_resp_ready <= 1'b1;
                    mem_resp_id    <= dram_id;
                    mem_resp_data  <= main_mem[(dram_base_addr >> 3) + dram_beat];
                    if (dram_beat == 4'd7) begin
                        mem_resp_last <= 1'b1;
                        dram_busy     <= 1'b0;
                    end else begin
                        dram_beat <= dram_beat + 4'd1;
                    end
                end
            end
        end
    end

    // DRAM Writeback Sink (accepts 8-beat dirty writebacks from L2 WB)
    reg [2:0] wb_beat_cnt;
    always @(posedge clk) begin
        if (reset) begin
            mem_wr_ack  <= 1'b0;
            wb_beat_cnt <= 3'd0;
        end else begin
            #2;
            if (mem_wr_ready) begin
                mem_wr_ack <= 1'b1;
                main_mem[(mem_wr_addr >> 3) + wb_beat_cnt] <= mem_wr_data;
                if (mem_wr_last)
                    wb_beat_cnt <= 3'd0;
                else
                    wb_beat_cnt <= wb_beat_cnt + 3'd1;
            end else begin
                mem_wr_ack <= 1'b0;
            end
        end
    end

    // =========================================================================
    // 5. Reusable Verification Tasks (CPU Load/Store & L1I Fetch)
    // =========================================================================
    integer pass_count = 0;
    integer fail_count = 0;

    // Issue CPU Store and wait for REQ_READY handshake
    task cpu_store;
        input [15:0] addr;
        input [2:0]  tag;
        input [63:0] data;
        begin
            @(posedge clk); #2;
            req_valid <= 1'b1;
            req_we    <= 1'b1;
            req_addr  <= addr;
            req_tag   <= tag;
            req_wdata <= data;

            // Wait until cache accepts request
            while (!req_ready) begin
                @(posedge clk); #2;
            end
            req_valid <= 1'b0;
            req_we    <= 1'b0;
            $display("[%0t] CPU STORE Accepted: Addr=0x%04h Tag=%0d Data=0x%016h", $time, addr, tag, data);
        end
    endtask

    // Issue CPU Load, wait for REQ_READY, then wait for split-transaction RESP_VALID
    task cpu_load_check;
        input [15:0] addr;
        input [2:0]  tag;
        input [63:0] expected_data;
        integer timeout;
        begin
            @(posedge clk); #2;
            req_valid <= 1'b1;
            req_we    <= 1'b0;
            req_addr  <= addr;
            req_tag   <= tag;

            // Wait for request acceptance
            while (!req_ready) begin
                @(posedge clk); #2;
            end
            req_valid <= 1'b0;

            // Wait for split-transaction load response
            timeout = 0;
            while (!resp_valid && timeout < 500) begin
                @(posedge clk); #2;
                timeout = timeout + 1;
            end

            if (timeout >= 500) begin
                $display("[FAIL][%0t] TIMEOUT waiting for CPU Load Addr=0x%04h Tag=%0d", $time, addr, tag);
                fail_count = fail_count + 1;
            end else if (resp_data === expected_data && resp_tag === tag) begin
                $display("[PASS][%0t] CPU LOAD Verified: Addr=0x%04h Tag=%0d Data=0x%016h", $time, addr, resp_tag, resp_data);
                pass_count = pass_count + 1;
            end else begin
                $display("[FAIL][%0t] CPU LOAD Mismatch: Addr=0x%04h GotTag=%0d (Exp %0d) GotData=0x%016h (Exp 0x%016h)",
                         $time, addr, resp_tag, tag, resp_data, expected_data);
                fail_count = fail_count + 1;
            end
        end
    endtask

    // Issue L1I Instruction Fetch Miss to L2 and verify 8-beat return on l1_resp_*
    task l1i_fetch_check;
        input [15:0] addr;
        input [1:0]  id;
        integer beats_rcvd;
        integer timeout;
        reg [63:0] first_beat_data;
        begin
            @(posedge clk); #2;
            l1i_req_valid <= 1'b1;
            l1i_req_addr  <= {addr[15:6], 6'b000000};
            l1i_req_id    <= id;

            while (!l1i_ack) begin
                @(posedge clk); #2;
            end
            l1i_req_valid <= 1'b0;

            beats_rcvd = 0;
            timeout    = 0;
            while (beats_rcvd < 8 && timeout < 500) begin
                @(posedge clk); #2;
                if (l1_resp_ready && (l1_resp_dest == 1'b0) && (l1_resp_id == id)) begin
                    if (beats_rcvd == 0)
                        first_beat_data = l1_resp_data;
                    beats_rcvd = beats_rcvd + 1;
                end
                timeout = timeout + 1;
            end

            if (beats_rcvd == 8 && first_beat_data === main_mem[addr >> 3]) begin
                $display("[PASS][%0t] L1I FETCH Verified (8 beats): Addr=0x%04h Beat0=0x%016h", $time, addr, first_beat_data);
                pass_count = pass_count + 1;
            end else begin
                $display("[FAIL][%0t] L1I FETCH Failed: Addr=0x%04h Beats=%0d Beat0=0x%016h", $time, addr, beats_rcvd, first_beat_data);
                fail_count = fail_count + 1;
            end
        end
    endtask

    // =========================================================================
    // 6. Main Test Sequence & VCD Dump Configuration
    // =========================================================================
    initial begin
        // Select VCD filename via +VCD_FILE=... plusarg (defaults to cache_wave.vcd)
        reg [1023:0] vcd_filename;
        if (!$value$plusargs("VCD_FILE=%s", vcd_filename))
            vcd_filename = "cache_wave.vcd";
        $dumpfile(vcd_filename);
        // Dump top-level testbench and DUT port signals (keeps VCD fast & clean on gate-level netlists)
        $dumpvars(1, tb_cache);
        $dumpvars(1, tb_cache.dut);

        // Initialize Backing Main Memory with deterministic pattern: {16'hMEM0, 32'd0, addr[15:0]}
        for (i = 0; i < 8192; i = i + 1) begin
            main_mem[i] = {32'hCAFE_0000, i[31:0]};
        end

        // Initialize Inputs & Assert Synchronous Reset
        reset         = 1'b1;
        req_valid     = 1'b0;
        req_we        = 1'b0;
        req_addr      = 16'd0;
        req_tag       = 3'd0;
        req_wdata     = 64'd0;
        l1i_req_valid = 1'b0;
        l1i_req_addr  = 16'd0;
        l1i_req_id    = 2'd0;
        l1i_fb_full   = 1'b0;

        repeat (6) @(posedge clk);
        #2 reset = 1'b0;
        repeat (4) @(posedge clk);

        $display("\n=== TEST 1: Cold Read Miss (L1D Miss -> L2 Miss -> DRAM Fill) ===");
        // Addr 0x0100 -> word index 0x0100 >> 3 = 32 (0x20)
        cpu_load_check(16'h0100, 3'd1, 64'hCAFE_0000_0000_0020);

        $display("\n=== TEST 2: L1D Fast Cache Hit (Same Block, Next Word 0x0108) ===");
        cpu_load_check(16'h0108, 3'd2, 64'hCAFE_0000_0000_0021);

        $display("\n=== TEST 3: Write-Allocate Store Miss & Subsequent Load Hit ===");
        // Addr 0x0240 -> cold line; write-allocate brings line from L2/DRAM and merges store
        cpu_store(16'h0240, 3'd3, 64'hDEAD_BEEF_1234_5678);
        repeat (20) @(posedge clk); // Allow Fill Buffer drain to L1D
        cpu_load_check(16'h0240, 3'd4, 64'hDEAD_BEEF_1234_5678);

        $display("\n=== TEST 4: L1I Instruction Fetch Miss via L2 ===");
        l1i_fetch_check(16'h0400, 2'd1);

        $display("\n=== TEST 5: Set Conflict & Dirty Eviction -> L1D WB -> L2 -> DRAM ===");
        // Fill 4 additional ways mapping to Set 0 (bits [7:6] == 2'b00 for 1KB L1D)
        // to force dirty line 0x0100/0x0200 eviction through L1D Write Buffer
        cpu_store(16'h0500, 3'd5, 64'h1111_2222_3333_4444);
        repeat (15) @(posedge clk);
        cpu_store(16'h0600, 3'd6, 64'h5555_6666_7777_8888);
        repeat (15) @(posedge clk);
        cpu_store(16'h0700, 3'd7, 64'h9999_AAAA_BBBB_CCCC);
        repeat (15) @(posedge clk);
        cpu_store(16'h0800, 3'd1, 64'hDDDD_EEEE_FFFF_0001);
        repeat (15) @(posedge clk);
        cpu_store(16'h0900, 3'd2, 64'h1234_5678_9ABC_DEF0);
        repeat (30) @(posedge clk);

        // Read back evicted dirty line 0x0500 (must fetch cleanly from L2 / DRAM writeback)
        cpu_load_check(16'h0500, 3'd3, 64'h1111_2222_3333_4444);

        repeat (20) @(posedge clk);
        $display("\n=======================================================");
        $display("  SIMULATION SUMMARY: PASS = %0d | FAIL = %0d", pass_count, fail_count);
        $display("=======================================================\n");
        $finish;
    end

endmodule