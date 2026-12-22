// -----------------------------------------------------------------------------
// keccak_core.sv
// Iterative Keccak-f[1600] permutation engine.
//
//  * Holds the 1600-bit state register.
//  * UNROLL rounds are computed combinationally per clock cycle
//    (UNROLL must divide 24 -> latency = 24/UNROLL cycles).
//  * Lane write port is only honoured while idle.
// -----------------------------------------------------------------------------
module keccak_core
  import keccak_pkg::*;
#(
  parameter int UNROLL = 1                 // 1,2,3,4,6,8,12,24
) (
  input  logic          clk,
  input  logic          rst_n,

  // Control
  input  logic          start,             // ignored while busy
  output logic          busy,
  output logic          done,              // 1-cycle pulse on completion

  // State access (byte-strobed lane write)
  input  logic          wr_en,
  input  logic [4:0]    wr_idx,            // lane index = x + 5*y
  input  logic [63:0]   wr_data,
  input  logic [7:0]    wr_strb,

  output state_t        state_o
);

  // ---------------------------------------------------------------- checks
  if (UNROLL < 1 || (NUM_ROUNDS % UNROLL) != 0) begin : g_param_check
    $error("keccak_core: UNROLL (%0d) must divide %0d", UNROLL, NUM_ROUNDS);
  end

  localparam int ITER = NUM_ROUNDS / UNROLL;
  localparam int IW   = (ITER > 1) ? $clog2(ITER) : 1;

  // ---------------------------------------------------------------- regs
  state_t           state_q, next_state;
  logic [IW-1:0]    iter_q;
  logic             busy_q, done_q;

  assign state_o = state_q;
  assign busy    = busy_q;
  assign done    = done_q;

  // ------------------------------------------------- combinational rounds
  always_comb begin
    next_state = state_q;
    for (int k = 0; k < UNROLL; k++)
      next_state = keccak_round(next_state, RC[int'(iter_q) * UNROLL + k]);
  end

  // ---------------------------------------------------------- sequential
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state_q <= '0;
      iter_q  <= '0;
      busy_q  <= 1'b0;
      done_q  <= 1'b0;
    end else begin
      done_q <= 1'b0;

      if (busy_q) begin
        state_q <= next_state;
        if (int'(iter_q) == ITER - 1) begin
          iter_q <= '0;
          busy_q <= 1'b0;
          done_q <= 1'b1;
        end else begin
          iter_q <= iter_q + 1'b1;
        end
      end else if (start) begin
        busy_q <= 1'b1;
        iter_q <= '0;
      end else if (wr_en) begin
        for (int b = 0; b < 8; b++)
          if (wr_strb[b]) state_q[wr_idx][8*b +: 8] <= wr_data[8*b +: 8];
      end
    end
  end

endmodule
