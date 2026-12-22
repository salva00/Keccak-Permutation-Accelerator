// -----------------------------------------------------------------------------
// keccak_core.sv
// Iterative Keccak-p[1600, ROUNDS] permutation engine (Keccak-f for ROUNDS=24).
//
//  * Holds the 1600-bit state register.
//  * UNROLL rounds are computed combinationally per clock cycle.
//  * Port list and handshake are identical to the previous revision, so
//    keccak_axi_slave instantiates it unchanged.
//
// Optimizations vs. previous revision
//  1. Zero-overhead start (START_REG=0): the first iteration is computed in
//     the same cycle START is accepted. Latency START -> state final is ITER cycles instead
//     of ITER+1 (UNROLL=1: 24 vs 25, UNROLL=12: 2 vs 3, UNROLL=24: 1 vs 2).
//  2. Any UNROLL in 1..ROUNDS is accepted, not only divisors of 24. When
//     UNROLL does not divide ROUNDS the last iteration takes its result from
//     an intermediate stage through ONE 2:1 mux at the end of the chain
//     (e.g. UNROLL=5 -> 5 cycles, UNROLL=7 -> 4 cycles).
//  3. ROUNDS parameter (default 24) gives Keccak-p[1600,nr] for nr < 24,
//     e.g. 12 rounds for TurboSHAKE / KangarooTwelve. Uses RC[24-nr .. 23].
//  4. Round constants are selected per unrolled stage with an explicit
//     iteration mux built from constants (no multiply-add index, no
//     out-of-range table access).
//  5. Timing knobs START_REG and STATE_RESET (see parameter list).
//
// Timing contract seen by the AXI wrapper (unchanged in substance):
//  * The cycle after START, either busy=1 or the state already holds the
//    final result (busy=0, done pulse). BUSY=0 therefore always means the
//    state is valid.
//  * done is a 1-cycle pulse, registered, coincident with busy falling.
//  * start while busy is ignored; wr_en is honoured only while idle and
//    not starting (start has priority over a lane write in the same cycle).
// -----------------------------------------------------------------------------
module keccak_core
  import keccak_pkg::*;
#(
  parameter int UNROLL      = 1,           // rounds per clock, 1..ROUNDS
  parameter int ROUNDS      = NUM_ROUNDS,  // 24 = Keccak-f[1600]
  // Timing knobs ------------------------------------------------------------
  // START_REG = 0 : first round computed in the START cycle (latency ITER).
  //                 START then selects the next value of all 1600 flops.
  // START_REG = 1 : START only sets busy; rounds begin next cycle
  //                 (latency ITER+1). The 1600-bit state mux is then
  //                 controlled by registers only (busy_q) - best for timing.
  parameter int START_REG   = 0,
  // STATE_RESET = 1 : async reset clears the state (as before).
  // STATE_RESET = 0 : no reset on the 1600 state flops - smaller reset tree,
  //                   lets FPGA tools pack enables/logic freely. State reads
  //                   are undefined until software writes it.
  parameter int STATE_RESET = 1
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
  if (ROUNDS < 1 || ROUNDS > int'(NUM_ROUNDS)) begin : g_rounds_check
    $error("keccak_core: ROUNDS (%0d) must be in 1..%0d", ROUNDS, NUM_ROUNDS);
  end
  if (UNROLL < 1 || UNROLL > ROUNDS) begin : g_unroll_check
    $error("keccak_core: UNROLL (%0d) must be in 1..ROUNDS (%0d)", UNROLL, ROUNDS);
  end

  localparam int ITER  = (ROUNDS + UNROLL - 1) / UNROLL;   // cycles per permutation
  localparam int TAIL  = ROUNDS - (ITER - 1) * UNROLL;     // rounds in last iteration
  localparam int FIRST = int'(NUM_ROUNDS) - ROUNDS;        // first RC index used
  localparam int IW    = (ITER > 1) ? $clog2(ITER) : 1;

  // ---------------------------------------------------------------- regs
  state_t           state_q, next_state;
  logic [IW-1:0]    iter_q;                // iteration computed *this* cycle
  logic             busy_q, done_q;
  logic             last_iter, advance;

  assign state_o   = state_q;
  assign busy      = busy_q;
  assign done      = done_q;

  assign last_iter = (int'(iter_q) == ITER - 1);
  // Rounds are computed whenever busy, or in the START cycle if !START_REG.
  assign advance   = busy_q | (start & (START_REG == 0));

  // ------------------------------------------------- round constants
  // rc[k] = RC[FIRST + iter*UNROLL + k], built as an AND-OR mux of constants.
  lane_t rc [UNROLL];

  always_comb begin
    for (int k = 0; k < UNROLL; k++) begin
      rc[k] = '0;
      for (int i = 0; i < ITER; i++)
        if (int'(iter_q) == i) rc[k] = keccak_rc(FIRST + i * UNROLL + k);
    end
  end

  // ------------------------------------------------- combinational rounds
  // UNROLL chained rounds. If UNROLL does not divide ROUNDS the last
  // iteration is short and takes the value after TAIL rounds (one 2:1 mux).
  state_t chain, tail;

  always_comb begin
    chain = state_q;
    tail  = state_q;
    for (int k = 0; k < UNROLL; k++) begin
      chain = keccak_round(chain, rc[k]);
      if (k == TAIL - 1) tail = chain;
    end
    next_state = (TAIL != UNROLL && last_iter) ? tail : chain;
  end

  // ---------------------------------------------------------- state register
  // Next-state mux: round result / byte-strobed CPU write / hold.
  // A write is ignored while busy or in a START cycle (start has priority).
  state_t state_d;
  logic   state_en, write_ok;

  assign write_ok = wr_en & ~busy_q & ~start;
  assign state_en = advance | write_ok;

  always_comb begin
    state_d = state_q;
    if (advance) begin
      state_d = next_state;
    end else begin
      for (int b = 0; b < 8; b++)
        if (wr_strb[b]) state_d[wr_idx][8*b +: 8] = wr_data[8*b +: 8];
    end
  end

  if (STATE_RESET != 0) begin : g_state_rst
    always_ff @(posedge clk or negedge rst_n)
      if (!rst_n)        state_q <= '0;
      else if (state_en) state_q <= state_d;
  end else begin : g_state_norst
    always_ff @(posedge clk)
      if (state_en)      state_q <= state_d;
  end

  // ---------------------------------------------------------- control
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      iter_q  <= '0;
      busy_q  <= 1'b0;
      done_q  <= 1'b0;
    end else begin
      done_q <= 1'b0;

      if (advance) begin
        if (last_iter) begin
          iter_q <= '0;
          busy_q <= 1'b0;
          done_q <= 1'b1;
        end else begin
          iter_q <= iter_q + 1'b1;
          busy_q <= 1'b1;
        end
      end else if (start) begin             // only reachable with START_REG=1
        busy_q <= 1'b1;
      end
    end
  end

  // ---------------------------------------------------------- assertions
`ifndef SYNTHESIS
  // iter_q is 0 whenever the core is idle (so START always begins at round 0)
  always_ff @(posedge clk)
    if (rst_n && !busy_q) assert (iter_q == '0)
      else $error("keccak_core: iter_q != 0 while idle");
  // done and busy never overlap
  always_ff @(posedge clk)
    if (rst_n) assert (!(done_q && busy_q))
      else $error("keccak_core: done asserted while busy");
`endif

endmodule
