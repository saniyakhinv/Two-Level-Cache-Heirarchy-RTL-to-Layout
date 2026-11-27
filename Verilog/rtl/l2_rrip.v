module l2_rrip #(
    parameter int CACHE_BYTES = cache_pkg::L2_CACHE_BYTES,
    parameter int NUM_WAYS    = cache_pkg::L2_NUM_WAYS,
    parameter int LINE_BYTES  = cache_pkg::SYS_LINE_BYTES
) (
    set_idx,
    update,
    block_idx,
    clk,
    reset,
    victim_block_idx,
    get_victim,
    is_fill,
    victim_found
);
  localparam NUM_SETS = CACHE_BYTES / (NUM_WAYS * LINE_BYTES);
  localparam SET_IDX_WIDTH = (NUM_SETS > 1) ? $clog2(NUM_SETS) : 1;
  localparam WAY_IDX_WIDTH = (NUM_WAYS > 1) ? $clog2(NUM_WAYS) : 1;
  localparam RRPV_BITS = 2;
  localparam RRPV_HIT = 2'b00;
  localparam RRPV_FILL = 2'b10;
  localparam RRPV_MAX = 2'b11;

  input [SET_IDX_WIDTH-1:0] set_idx;
  input update;
  input [WAY_IDX_WIDTH-1:0] block_idx;
  input clk;
  input reset;
  output reg [WAY_IDX_WIDTH-1:0] victim_block_idx;
  input get_victim;
  input is_fill;
  output reg victim_found;

  // Maintain a rrpv for each set (NUM_SETS sets x NUM_WAYS ways)
  reg [RRPV_BITS-1:0] rrpv[0:NUM_SETS-1][0:NUM_WAYS-1];
  reg searching;
  reg [SET_IDX_WIDTH-1:0] latched_set;

  wire [SET_IDX_WIDTH-1:0] scan_set = searching ? latched_set : set_idx;

  // Combinational lowest rrpv search
  reg found_comb;
  reg [WAY_IDX_WIDTH-1:0] victim_comb;
  integer w;
  always @(*) begin
    found_comb  = 1'b0;
    victim_comb = {WAY_IDX_WIDTH{1'b0}};
    for (w = 0; w < NUM_WAYS; w = w + 1) begin
      if (!found_comb && rrpv[scan_set][w] == RRPV_MAX) begin
        found_comb  = 1'b1;
        victim_comb = w[WAY_IDX_WIDTH-1:0];
      end
    end
  end

  integer s, b;
  always @(posedge clk) begin
    if (reset) begin
      for (s = 0; s < NUM_SETS; s = s + 1) begin
        for (b = 0; b < NUM_WAYS; b = b + 1) begin
          rrpv[s][b] <= RRPV_MAX;
        end
      end
      searching <= 1'b0;
      latched_set <= {SET_IDX_WIDTH{1'b0}};
      victim_found <= 1'b0;
      victim_block_idx <= {WAY_IDX_WIDTH{1'b0}};
    end else begin
      if (!get_victim) begin
        searching <= 1'b0;
        victim_found <= 1'b0;
      end else if (!victim_found) begin
        if (!searching) begin
          latched_set <= set_idx;
        end
        if (found_comb) begin
          searching <= 1'b0;
          victim_found <= 1'b1;
          victim_block_idx <= victim_comb;
        end else begin
          searching <= 1'b1;
          for (b = 0; b < NUM_WAYS; b = b + 1) begin
            if (rrpv[scan_set][b] != RRPV_MAX) begin
              rrpv[scan_set][b] <= rrpv[scan_set][b] + 2'b01;
            end
          end
        end
      end

      if (update) begin
        rrpv[set_idx][block_idx] <= is_fill ? RRPV_FILL : RRPV_HIT;
      end
    end
  end

endmodule
