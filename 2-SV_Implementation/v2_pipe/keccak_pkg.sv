// -----------------------------------------------------------------------------
// keccak_pkg.sv
// Types, constants and the combinational Keccak-f[1600] round function.
// Mirrors keccak_c_lib.c (Round / keccak_f / rot) one-to-one.
//
// Lane indexing: C model A[x][y]  <->  state[x + 5*y]
//
// Changes in rev. 3
//   * The round is also available as two half rounds (keccak_theta_rhopi,
//     keccak_chi_iota) for the pipelined core keccak_core_pipe.
//     keccak_round() is unchanged in function.
//
// Changes in rev. 2
//   * rol64 is branch-free ({v,v} slice), so every rotation elaborates to pure
//     wiring even in tools that do not constant-fold the n==0 branch.
//   * Rho+Pi uses a precomputed destination table (PI_DST) instead of modulo
//     arithmetic inside the loop; Chi uses precomputed neighbour indices.
//   * Iota is folded into Chi of lane 0 (one 4-input function per bit instead
//     of a separate XOR stage after Chi).
//   * keccak_rc() returns the round constant for a round index, or 0 for an
//     out-of-range index (used by the core for Keccak-p / non-divisor UNROLL).
// -----------------------------------------------------------------------------
package keccak_pkg;

  localparam int unsigned NUM_ROUNDS = 24;

  typedef logic [63:0] lane_t;
  typedef lane_t [24:0] state_t;           // packed: 25 lanes x 64 bit = 1600 bit

  // Iota round constants (same table as RC[] in the C library)
  localparam lane_t RC [NUM_ROUNDS] = '{
    64'h0000000000000001, 64'h0000000000008082,
    64'h800000000000808A, 64'h8000000080008000,
    64'h000000000000808B, 64'h0000000080000001,
    64'h8000000080008081, 64'h8000000000008009,
    64'h000000000000008A, 64'h0000000000000088,
    64'h0000000080008009, 64'h000000008000000A,
    64'h000000008000808B, 64'h800000000000008B,
    64'h8000000000008089, 64'h8000000000008003,
    64'h8000000000008002, 64'h8000000000000080,
    64'h000000000000800A, 64'h800000008000000A,
    64'h8000000080008081, 64'h8000000000008080,
    64'h0000000080000001, 64'h8000000080008008
  };

  // Rho rotation offsets r[x][y] from the C library, stored at index x + 5*y
  localparam int unsigned RHO [25] = '{
     0,  1, 62, 28, 27,     // y = 0 : x = 0..4
    36, 44,  6, 55, 20,     // y = 1
     3, 10, 43, 25, 39,     // y = 2
    41, 45, 15, 21,  8,     // y = 3
    18,  2, 61, 56, 14      // y = 4
  };

  // Pi destination of source lane x + 5*y :  y + 5*((2x + 3y) % 5)
  localparam int unsigned PI_DST [25] = '{
     0, 10, 20,  5, 15,     // y = 0
    16,  1, 11, 21,  6,     // y = 1
     7, 17,  2, 12, 22,     // y = 2
    23,  8, 18,  3, 13,     // y = 3
    14, 24,  9, 19,  4      // y = 4
  };

  // Round constant for round index r (0..23); 0 outside the table.
  function automatic lane_t keccak_rc(input int r);
    return (r >= 0 && r < int'(NUM_ROUNDS)) ? RC[r] : '0;
  endfunction

  // 64-bit rotate left (rot() in the C library). Branch-free: for a constant n
  // this is a pure bit permutation (no logic).
  function automatic lane_t rol64(input lane_t v, input int unsigned n);
    return lane_t'({v, v} >> (64 - (n % 64)));
  endfunction

  // ---------------------------------------------------------------------------
  // Half rounds. A round is split in two pieces of similar depth so that the
  // pipelined core can put a register between them:
  //   H0 = theta + rho + pi   (~2 LUT6 levels: 11-input XOR per bit, wiring)
  //   H1 = chi + iota         (~1 LUT6 level : 3/4-input function per bit)
  // keccak_round() = H1(H0(a)); the iterative core uses it unchanged.
  // ---------------------------------------------------------------------------

  // H0: theta, rho, pi
  function automatic state_t keccak_theta_rhopi(input state_t a);
    lane_t  c [5];
    lane_t  d [5];
    state_t b;

    // Theta: column parities and the per-column correction term
    for (int x = 0; x < 5; x++)
      c[x] = a[x] ^ a[x+5] ^ a[x+10] ^ a[x+15] ^ a[x+20];
    for (int x = 0; x < 5; x++)
      d[x] = c[(x+4) % 5] ^ rol64(c[(x+1) % 5], 1);

    // Theta-apply + Rho + Pi fused:  B[PI_DST[i]] = rot(A[i] ^ D[i%5], RHO[i])
    for (int i = 0; i < 25; i++)
      b[PI_DST[i]] = rol64(a[i] ^ d[i % 5], RHO[i]);
    return b;
  endfunction

  // H1: chi (+ iota folded into lane 0)
  function automatic state_t keccak_chi_iota(input state_t b, input lane_t rc);
    state_t o;
    for (int y = 0; y < 5; y++)
      for (int x = 0; x < 5; x++)
        o[x + 5*y] = b[x + 5*y]
                   ^ (~b[(x+1) % 5 + 5*y] & b[(x+2) % 5 + 5*y])
                   ^ ((x == 0 && y == 0) ? rc : '0);
    return o;
  endfunction

  // One full Keccak-f round: theta, rho, pi, chi, iota
  function automatic state_t keccak_round(input state_t a, input lane_t rc);
    return keccak_chi_iota(keccak_theta_rhopi(a), rc);
  endfunction

endpackage
