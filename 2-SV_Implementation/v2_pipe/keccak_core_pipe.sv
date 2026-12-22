// -----------------------------------------------------------------------------
// keccak_core_pipe.sv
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
  // Next-state mux: ring output (lap end) / byte-strobed CPU write / hold.
  state_t state_d;
  logic   state_en, write_ok;

  assign write_ok = wr_en & ~busy_q & ~start;
  assign state_en = lap_end | write_ok;

  always_comb begin
    state_d = state_q;
    if (lap_end) begin
      state_d = stg_out[STAGES-1];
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
