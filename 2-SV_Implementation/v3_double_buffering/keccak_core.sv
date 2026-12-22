// -----------------------------------------------------------------------------
// keccak_core.sv
// Contains two modules:
//   keccak_core      - iterative core (UNROLL rounds per cycle), STAGES = 1
//   keccak_core_pipe - pipelined core (STAGES registers in the round loop)
// keccak_axi_slave selects one of them with its STAGES parameter.
// Rev. 4: added the absorb port (xor_en / xor_init / xor_data) used by the
//         keccak_axi_slave INPUT buffer. Round datapath unchanged.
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

  // Absorb port (rev. 4): state <= (xor_init ? 0 : state) ^ xor_data.
  // Honoured only while idle and not starting, like wr_en. Has priority over
  // wr_en (the AXI slave never asserts both).
  input  logic          xor_en,
  input  logic          xor_init,
  input  state_t        xor_data,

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
  // Next-state mux: round result / absorb XOR / byte-strobed CPU write / hold.
  // A write is ignored while busy or in a START cycle (start has priority).
  state_t state_d;
  logic   state_en, write_ok;

  logic   xor_ok;
  assign write_ok = wr_en  & ~busy_q & ~start;
  assign xor_ok   = xor_en & ~busy_q & ~start;
  assign state_en = advance | write_ok | xor_ok;

  always_comb begin
    state_d = state_q;
    if (advance) begin
      state_d = next_state;
    end else if (xor_en) begin
      // side path (not in the round loop): one XOR + AND per bit
      state_d = (xor_init ? '0 : state_q) ^ xor_data;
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


// -----------------------------------------------------------------------------
// keccak_core_pipe  (module 2 of keccak_core.sv)
// Rev. 4: added the absorb port (xor_en / xor_init / xor_data) used by the
//         keccak_axi_slave INPUT buffer. Round datapath unchanged.
// Iterative Keccak-p[1600, ROUNDS] engine with STAGES pipeline registers
// inside the round loop (timing-optimized variant of keccak_core).
//
// Same ports and handshake as keccak_core, so keccak_axi_slave can use either.
//
// Structure
//   One iteration = UNROLL rounds = 2*UNROLL half rounds
//   (H0 = theta+rho+pi, H1 = chi+iota, see keccak_pkg). The half rounds are
//   split over STAGES stages separated by registers:
//
//      state_q --[stage 0]--> p[1] --[stage 1]--> p[2] ... --[stage S-1]--+
//         ^                                                               |
//         +------------------- (lap end) ---------------------------------+
//
//   Stage s gets the half rounds [J0(s), J0(s+1)), J0(s) = s*2*UNROLL/STAGES.
//   A single state is in flight (single-message engine): it goes around the
//   ring once per iteration, so
//        latency = ITER * STAGES cycles,   ITER = ROUNDS / UNROLL
//   and the critical path is ~ (2*UNROLL/STAGES) half rounds instead of
//   UNROLL full rounds.
//
//   Useful settings (ROUNDS = 24)
//     UNROLL=1, STAGES=2 : H0 | H1          -> 48 cycles, shortest path
//     UNROLL=2, STAGES=2 : 1 round / stage  -> 24 cycles
//     UNROLL=2, STAGES=4 : H0|H1|H0|H1      -> 48 cycles
//     UNROLL=4, STAGES=4 : 1 round / stage  -> 24 cycles
//   STAGES = UNROLL (1 round/stage) or STAGES = 2*UNROLL (1 half/stage) give
//   balanced stages; other values are legal but less balanced.
//
// Timing-relevant details
//   * Pipeline registers p[] have no reset and no enable (free running). When
//     idle they settle to constants (state_q is stable), so they do not toggle.
//   * The 1600-bit next-state mux of state_q is selected by tok[STAGES-1], a
//     plain flop (no combinational START term) -> fan-out only, no logic.
//     Let the tool replicate it (e.g. Vivado max_fanout) if it is still long.
//   * Round constants for the current iteration are held in registers rc_q[]
//     (updated at lap end), so no iteration-mux sits in the datapath.
//   * START costs no extra cycle: in the START cycle stage 0 already computes
//     on state_q and p[1] captures it (p[] is free running anyway).
//
// Restrictions: ROUNDS % UNROLL == 0 and 2 <= STAGES <= 2*UNROLL.
//   (For STAGES = 1 use keccak_core; keccak_axi_slave selects automatically.)
//
// Timing contract seen by the AXI wrapper (same as keccak_core)
//  * busy=1 from the cycle after an accepted START until the state is final.
//  * done is a 1-cycle pulse, registered, coincident with busy falling.
//  * start while busy is ignored; wr_en is honoured only while idle and
//    not starting (start has priority over a lane write in the same cycle).
// -----------------------------------------------------------------------------
module keccak_core_pipe
  import keccak_pkg::*;
#(
  parameter int UNROLL      = 1,           // rounds per iteration (ring lap)
  parameter int ROUNDS      = NUM_ROUNDS,  // 24 = Keccak-f[1600]
  parameter int STAGES      = 2,           // registers in the loop, 2..2*UNROLL
  parameter int STATE_RESET = 1            // 1: async reset clears state_q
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

  // Absorb port (rev. 4): state <= (xor_init ? 0 : state) ^ xor_data.
  // Honoured only while idle and not starting, like wr_en. Has priority over
  // wr_en (the AXI slave never asserts both).
  input  logic          xor_en,
  input  logic          xor_init,
  input  state_t        xor_data,

  output state_t        state_o
);

  // ---------------------------------------------------------------- checks
  if (ROUNDS < 1 || ROUNDS > int'(NUM_ROUNDS)) begin : g_rounds_check
    $error("keccak_core_pipe: ROUNDS (%0d) must be in 1..%0d", ROUNDS, NUM_ROUNDS);
  end
  if (UNROLL < 1 || UNROLL > ROUNDS || (ROUNDS % UNROLL) != 0) begin : g_unroll_check
    $error("keccak_core_pipe: UNROLL (%0d) must divide ROUNDS (%0d)", UNROLL, ROUNDS);
  end
  if (STAGES < 2 || STAGES > 2*UNROLL) begin : g_stages_check
    $error("keccak_core_pipe: STAGES (%0d) must be in 2..2*UNROLL (%0d)", STAGES, 2*UNROLL);
  end

  localparam int ITER   = ROUNDS / UNROLL;                  // laps per permutation
  localparam int HALVES = 2 * UNROLL;                       // half rounds per lap
  localparam int FIRST  = int'(NUM_ROUNDS) - ROUNDS;        // first RC index used
  localparam int IW     = (ITER > 1) ? $clog2(ITER) : 1;

  // First half round of stage s (stage s covers [j0(s), j0(s+1)) )
  function automatic int j0(input int s);
    return (s * HALVES) / STAGES;
  endfunction

  // Round constants of round k of iteration i
  function automatic lane_t rc_of(input int i, input int k);
    return keccak_rc(FIRST + i * UNROLL + k);
  endfunction

  // ---------------------------------------------------------------- regs
  state_t           state_q;
  state_t           p [1:STAGES-1];         // pipeline registers (no reset)
  state_t           stg_in  [STAGES];
  state_t           stg_out [STAGES];

  lane_t            rc_q [UNROLL];          // RCs of the current iteration
  logic [IW-1:0]    iter_q;
  logic             last_q;                 // iter_q == ITER-1
  logic [STAGES-1:0] tok;                   // one-hot: where the state is
  logic             busy_q, done_q;

  logic             start_acc, lap_end, finish;

  assign state_o   = state_q;
  assign busy      = busy_q;
  assign done      = done_q;

  assign start_acc = start & ~busy_q;
  assign lap_end   = tok[STAGES-1];          // stage S-1 output is valid
  assign finish    = lap_end & last_q;

  // ------------------------------------------------- datapath: STAGES stages
  for (genvar s = 0; s < STAGES; s++) begin : g_stage
    localparam int JA = j0(s);
    localparam int JB = j0(s + 1);

    if (s == 0) begin : g_in0
      assign stg_in[s] = state_q;
    end else begin : g_inp
      assign stg_in[s] = p[s];
    end

    always_comb begin
      state_t x;
      x = stg_in[s];
      for (int j = JA; j < JB; j++) begin
        if (j % 2 == 0) x = keccak_theta_rhopi(x);
        else            x = keccak_chi_iota(x, rc_q[j / 2]);
      end
      stg_out[s] = x;
    end

    if (s < STAGES - 1) begin : g_preg
      always_ff @(posedge clk) p[s+1] <= stg_out[s];
    end
  end

  // ---------------------------------------------------------- state register
  // Next-state mux: ring output (lap end) / absorb XOR / byte-strobed CPU write / hold.
  state_t state_d;
  logic   state_en, write_ok;

  logic   xor_ok;
  assign write_ok = wr_en  & ~busy_q & ~start;
  assign xor_ok   = xor_en & ~busy_q & ~start;
  assign state_en = lap_end | write_ok | xor_ok;

  always_comb begin
    state_d = state_q;
    if (lap_end) begin
      state_d = stg_out[STAGES-1];
    end else if (xor_en) begin
      // side path (not in the round loop): one XOR + AND per bit
      state_d = (xor_init ? '0 : state_q) ^ xor_data;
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
  logic [IW-1:0] iter_nxt;
  assign iter_nxt = last_q ? '0 : iter_q + 1'b1;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      tok     <= '0;
      iter_q  <= '0;
      last_q  <= (ITER == 1);
      busy_q  <= 1'b0;
      done_q  <= 1'b0;
      for (int k = 0; k < UNROLL; k++) rc_q[k] <= rc_of(0, k);
    end else begin
      // token ring: stage s-1 -> s ; lap end -> state_q (tok[0]) unless done
      tok    <= {tok[STAGES-2:0], lap_end & ~last_q};
      if (start_acc) tok[1] <= 1'b1;

      done_q <= finish;
      if (start_acc) busy_q <= 1'b1;
      if (finish)    busy_q <= 1'b0;

      if (lap_end) begin
        iter_q <= iter_nxt;
        last_q <= (int'(iter_nxt) == ITER - 1);
        for (int k = 0; k < UNROLL; k++) begin
          rc_q[k] <= '0;
          for (int i = 0; i < ITER; i++)
            if (int'(iter_nxt) == i) rc_q[k] <= rc_of(i, k);
        end
      end
    end
  end

  // ---------------------------------------------------------- assertions
`ifndef SYNTHESIS
  // at most one token in the ring, none while idle
  always_ff @(posedge clk)
    if (rst_n) assert ($onehot0(tok) && (busy_q || tok == '0))
      else $error("keccak_core_pipe: bad token state %b (busy=%b)", tok, busy_q);
  // iteration counter is 0 whenever idle
  always_ff @(posedge clk)
    if (rst_n && !busy_q) assert (iter_q == '0)
      else $error("keccak_core_pipe: iter_q != 0 while idle");
  // done and busy never overlap
  always_ff @(posedge clk)
    if (rst_n) assert (!(done_q && busy_q))
      else $error("keccak_core_pipe: done asserted while busy");
`endif

endmodule
