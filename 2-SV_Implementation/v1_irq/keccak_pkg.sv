// -----------------------------------------------------------------------------
// keccak_pkg.sv
// Types, constants and the combinational Keccak-f[1600] round function.
// Mirrors keccak_c_lib.c (Round / keccak_f / rot) one-to-one.
//
// Lane indexing: C model A[x][y]  <->  state[x + 5*y]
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

  // 64-bit rotate left (rot() in the C library)
  function automatic lane_t rol64(input lane_t v, input int unsigned n);
    if (n == 0) return v;
    else        return (v << n) | (v >> (64 - n));
  endfunction

  // One full Keccak-f round: theta, rho, pi, chi, iota
  function automatic state_t keccak_round(input state_t a, input lane_t rc);
    lane_t  c [5];
    lane_t  d [5];
    state_t t, b, o;

    // Theta
    for (int x = 0; x < 5; x++)
      c[x] = a[x] ^ a[x+5] ^ a[x+10] ^ a[x+15] ^ a[x+20];
    for (int x = 0; x < 5; x++)
      d[x] = c[(x+4) % 5] ^ rol64(c[(x+1) % 5], 1);
    for (int i = 0; i < 25; i++)
      t[i] = a[i] ^ d[i % 5];

    // Rho + Pi :  B[y][(2x+3y)%5] = rot(A[x][y], r[x][y])
    for (int x = 0; x < 5; x++)
      for (int y = 0; y < 5; y++)
        b[y + 5*((2*x + 3*y) % 5)] = rol64(t[x + 5*y], RHO[x + 5*y]);

    // Chi
    for (int x = 0; x < 5; x++)
      for (int y = 0; y < 5; y++)
        o[x + 5*y] = b[x + 5*y] ^ (~b[((x+1) % 5) + 5*y] & b[((x+2) % 5) + 5*y]);

    // Iota
    o[0] = o[0] ^ rc;
    return o;
  endfunction

endpackage
