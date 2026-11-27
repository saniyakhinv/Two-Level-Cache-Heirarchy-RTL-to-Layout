module l1d_plru #(
    parameter int CACHE_BYTES = cache_pkg::L1_CACHE_BYTES,
    parameter int NUM_WAYS    = cache_pkg::L1_NUM_WAYS,
    parameter int LINE_BYTES  = cache_pkg::SYS_LINE_BYTES
) (
    set_idx,
    update,
    block_idx,
    clk,
    reset,
    victim_block_idx
);
    localparam NUM_SETS = CACHE_BYTES / (NUM_WAYS * LINE_BYTES);
    localparam SET_IDX_WIDTH = (NUM_SETS > 1) ? $clog2(NUM_SETS) : 1;
    localparam WAY_IDX_WIDTH = (NUM_WAYS > 1) ? $clog2(NUM_WAYS) : 1;
    localparam TREE_BITS = NUM_WAYS - 1;

    input[SET_IDX_WIDTH-1:0] set_idx;
    input update;
    input[WAY_IDX_WIDTH-1:0] block_idx;
    input clk;
    input reset;
    output reg[WAY_IDX_WIDTH-1:0] victim_block_idx;

    // Maintain a PLRU tree for each set (NUM_SETS sets x TREE_BITS bits)
    reg[TREE_BITS-1:0] plru[0:NUM_SETS-1];

    // Combinational victim driver for 4-way tree
    always @(*) begin
        if (plru[set_idx][0] == 1'b0) begin
            victim_block_idx = plru[set_idx][1] ? 2'b01 : 2'b00;
        end else begin
            victim_block_idx = plru[set_idx][2] ? 2'b11 : 2'b10;
        end
    end

    integer s;
    always @(posedge clk) begin
        if (reset) begin
            for (s = 0; s < NUM_SETS; s = s + 1) begin
                plru[s] <= {TREE_BITS{1'b0}};
            end
        end else if (update) begin
            case (block_idx)
                2'b00: plru[set_idx] <= {plru[set_idx][2], 1'b1, 1'b1};
                2'b01: plru[set_idx] <= {plru[set_idx][2], 1'b0, 1'b1};
                2'b10: plru[set_idx] <= {1'b1, plru[set_idx][1], 1'b0};
                2'b11: plru[set_idx] <= {1'b0, plru[set_idx][1], 1'b0};
                default: plru[set_idx] <= plru[set_idx];
            endcase
        end
    end

endmodule
