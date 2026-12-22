// -----------------------------------------------------------------------------
// keccak_axi_slave.sv  (rev. 4: absorb mode with double buffering)
//
// Rev. 4: sponge "absorb" interface with double buffering.
//   * INPUT window (0x200): a 21-lane (1344-bit, max rate = SHAKE128) block
//     buffer. Software writes only the rate lanes of a block there; lanes it
//     does not write are 0 (the buffer is cleared after every absorb).
//   * CTRL.ABSORB: state ^= INPUT, INPUT cleared, then permute - in hardware,
//     no state transfer. With CTRL.INIT set too: state = INPUT (new message).
//   * Double buffering: the two buffers are INPUT and the core state. While
//     the core permutes block n, software fills INPUT with block n+1 and
//     writes ABSORB: the command is queued (STATUS.PENDING) and executed as
//     soon as the core is free (XOR 1 cycle + START 1 cycle).
//     A second INPUT slot would not raise throughput: per block the time is
//     already max(transfer, permutation).
//   * Flow control instead of polling: while a command is pending, writes to
//     INPUT and CTRL are held (WREADY = 0) until it is executed. Software can
//     stream "write block, write ABSORB" for the whole message and poll
//     STATUS only once at the end. Reads are never blocked.
//   * Fewer transfers per block: rate lanes in (e.g. 17 lanes = 34 words for
//     SHA3-256) instead of 50 words in + 50 out; at the end only the digest
//     lanes are read from STATE.
//   * The legacy STATE + CTRL.START interface is unchanged (START is also the
//     squeeze step for SHAKE: read rate lanes, START, read again).
//   Cost: 1344 + ~10 flops, a 2-input XOR/AND on the side input of the state
//   mux (not in the round loop). ADDR_W must now be >= 10.
//
// --- rev. 3 notes ---
// Rev. 3: new parameters STAGES and ROUNDS. STAGES > 1 selects keccak_core_pipe
// (registers inside the round loop, higher Fmax, more cycles per permutation).
// INFO now also reports STAGES and ROUNDS, so software can compute the latency.
// Ports, handshake and the rest of the register map are unchanged.
//
// --- rev. 2 notes ---
// AXI4 (full, **32-bit data bus**) memory-mapped slave wrapping keccak_core.
// Registers stay 64 bit wide internally: each one is seen as two 32-bit words,
// low word at offset +0, high word at offset +4 (address bit 2 selects the half).
//
// Ports, parameters (ID_W, ADDR_W, UNROLL), register map and responses are
// identical to the previous revision. New parameters are optional and only
// forwarded to the core (START_REG, STATE_RESET, see keccak_core.sv).
//
// Register map (byte offsets), rev. 4:
//   0x000 - 0x0C7  STATE   25 lanes x 64 bit, lane i = x + 5*y  (RW, only when idle)
//   0x100          CTRL    (W, self-clearing, reads 0)
//                          [0] START : permute the state as it is (legacy / squeeze)
//                                      SLVERR if BUSY.
//                          [1] ABSORB: state ^= INPUT, clear INPUT, permute.
//                                      Queued if the core is running.
//                          [2] INIT  : with ABSORB: state = INPUT (first block
//                                      of a new message). Alone: state = 0.
//                          ABSORB/INIT take precedence over START.
//                          [63:3] reserved (write ignored)
//   0x108          STATUS  [0] BUSY   (RO) core running or command pending
//                          [1] DONE   (sticky; W1C; set when the last queued
//                                      permutation ends, cleared by a new command)
//                          [2] PENDING(RO) ABSORB/INIT queued, INPUT locked
//   0x110          INFO    [7:0] UNROLL  [15:8] STAGES  [23:16] ROUNDS
//                          [31:24] INPUT lanes (21; 0 = no absorb mode)
//                          [63:32] 0x4B454343 ('KECC')
//                          Cycles per permutation = ROUNDS/UNROLL * STAGES
//   0x200 - 0x2A7  INPUT   21 lanes x 64 bit, same lane order as STATE
//                          (W; reads 0). Writes are held while PENDING.
//
// Typical SHA3-256 (rate 17 lanes), no polling between blocks:
//   for each padded block b: write 34 words to INPUT; CTRL = b==0 ? 0x6 : 0x2
//   poll STATUS until DONE; read 8 words (4 lanes) from STATE.
//
// Polling-only version: no interrupt output.
//
// Supports INCR / FIXED / WRAP bursts up to 256 beats, byte strobes,
// one outstanding transaction per direction.
// Errors (SLVERR): state access while busy, START while busy, unmapped address.
//
// Timing structure (what changed vs. the previous revision)
//  * No AXI input port drives deep logic or the 1600-bit state any more:
//    - every accepted W beat is first captured in a register stage
//      (wq_*); the state write, START, W1C and the SLVERR decision are taken
//      from that register one cycle later. B is returned after the last beat
//      has been applied, so ordering and error reporting are unchanged.
//    - the read lookup (25:1 lane mux + half select) is driven only by the
//      registered beat address raddr_q / registered decode rdec_q. The first
//      R beat therefore comes one cycle later than before (AXI-legal).
//  * Burst address generation has no multiplier: the size mask and wrap mask
//    are computed once at AW/AR accept and registered; per beat it is one
//    OR + increment + mask.
//  * Address decode is registered together with the address (wdec_q, rdec_q).
//  Cost: +1 cycle on the first R beat and on B; ~110 extra flops.
// -----------------------------------------------------------------------------
module keccak_axi_slave
  import keccak_pkg::*;
#(
  parameter int ID_W        = 4,
  parameter int ADDR_W      = 12,          // >= 10
  parameter int UNROLL      = 1,
  parameter int START_REG   = 0,           // forwarded to keccak_core (STAGES=1 only)
  parameter int STATE_RESET = 1,           // forwarded to the core
  // STAGES = 1 : iterative keccak_core (UNROLL rounds per cycle)
  // STAGES > 1 : keccak_core_pipe, STAGES registers inside the round loop
  //              (2..2*UNROLL, UNROLL must divide ROUNDS)
  parameter int STAGES      = 1,
  parameter int ROUNDS      = NUM_ROUNDS   // 24 = Keccak-f[1600]
) (
  input  logic                aclk,
  input  logic                aresetn,

  // Write address channel
  input  logic [ID_W-1:0]     s_axi_awid,
  input  logic [ADDR_W-1:0]   s_axi_awaddr,
  input  logic [7:0]          s_axi_awlen,
  input  logic [2:0]          s_axi_awsize,
  input  logic [1:0]          s_axi_awburst,
  input  logic                s_axi_awvalid,
  output logic                s_axi_awready,
  // Write data channel
  input  logic [31:0]         s_axi_wdata,
  input  logic [3:0]          s_axi_wstrb,
  input  logic                s_axi_wlast,
  input  logic                s_axi_wvalid,
  output logic                s_axi_wready,
  // Write response channel
  output logic [ID_W-1:0]     s_axi_bid,
  output logic [1:0]          s_axi_bresp,
  output logic                s_axi_bvalid,
  input  logic                s_axi_bready,
  // Read address channel
  input  logic [ID_W-1:0]     s_axi_arid,
  input  logic [ADDR_W-1:0]   s_axi_araddr,
  input  logic [7:0]          s_axi_arlen,
  input  logic [2:0]          s_axi_arsize,
  input  logic [1:0]          s_axi_arburst,
  input  logic                s_axi_arvalid,
  output logic                s_axi_arready,
  // Read data channel
  output logic [ID_W-1:0]     s_axi_rid,
  output logic [31:0]         s_axi_rdata,
  output logic [1:0]          s_axi_rresp,
  output logic                s_axi_rlast,
  output logic                s_axi_rvalid,
  input  logic                s_axi_rready
);

  // ------------------------------------------------------------- constants
  localparam logic [1:0] BURST_FIXED = 2'b00, BURST_WRAP = 2'b10;
  localparam logic [1:0] RESP_OKAY   = 2'b00, RESP_SLVERR = 2'b10;

  localparam logic [ADDR_W-1:0] ADDR_CTRL   = ADDR_W'('h100);
  localparam logic [ADDR_W-1:0] ADDR_STATUS = ADDR_W'('h108);
  localparam logic [ADDR_W-1:0] ADDR_INFO   = ADDR_W'('h110);
  // INPUT window at 0x200: decoded as addr[ADDR_W-1:9] == 1
  localparam int                BUF_LANES   = 21;      // max rate (SHAKE128)

  if (ADDR_W < 10) begin : g_addr_check
    $error("keccak_axi_slave: ADDR_W must be >= 10");
  end

  // ------------------------------------------------------------ helpers
  typedef struct packed {
    logic st;          // STATE lane
    logic ctrl;
    logic status;
    logic info;
    logic inb;         // INPUT buffer lane
  } dec_t;

  /* verilator lint_off UNUSEDSIGNAL */
  function automatic dec_t decode(input logic [ADDR_W-1:0] a);
    dec_t d;
    d.st     = (a[ADDR_W-1:8] == '0) && (a[7:3] < 5'd25);
    d.ctrl   = (a[ADDR_W-1:3] == ADDR_CTRL  [ADDR_W-1:3]);
    d.status = (a[ADDR_W-1:3] == ADDR_STATUS[ADDR_W-1:3]);
    d.info   = (a[ADDR_W-1:3] == ADDR_INFO  [ADDR_W-1:3]);
    d.inb    = (a[ADDR_W-1:9] == (ADDR_W-9)'(1)) && (a[8:3] < 6'(BUF_LANES));
    return d;
  endfunction
  /* verilator lint_on UNUSEDSIGNAL */

  // (1 << size) - 1 : byte-offset mask of one beat
  function automatic logic [ADDR_W-1:0] size_mask(input logic [2:0] size);
    return (ADDR_W'(1) << size) - 1'b1;
  endfunction

  // ((len + 1) << size) - 1 : wrap boundary mask (len is 1,3,7,15 for WRAP)
  function automatic logic [ADDR_W-1:0] wrap_mask(input logic [7:0] len, input logic [2:0] size);
    return ((ADDR_W'(len) + 1'b1) << size) - 1'b1;
  endfunction

  // Address of the next beat from registered masks: one OR, one increment.
  function automatic logic [ADDR_W-1:0] next_addr(
    input logic [ADDR_W-1:0] addr,
    input logic [ADDR_W-1:0] smask,
    input logic [ADDR_W-1:0] wmask,
    input logic [1:0]        burst
  );
    logic [ADDR_W-1:0] incr;
    incr = (addr | smask) + 1'b1;              // = aligned(addr) + bytes
    case (burst)
      BURST_FIXED: return addr;
      BURST_WRAP : return (addr & ~wmask) | (incr & wmask);
      default    : return incr;
    endcase
  endfunction

  // ------------------------------------------------------------ core
  logic         core_start, core_busy, core_done;
  logic         core_wr_en;
  state_t       core_state;
  logic         core_xor_en, core_xor_init;
  state_t       core_xor_data;

  // W pipeline register (beat accepted last cycle, applied this cycle)
  logic         wq_valid;
  dec_t         wq_dec;
  logic [4:0]   wq_lane;
  logic         wq_hi;
  logic [31:0]  wq_data;
  logic [3:0]   wq_strb;

  logic [63:0] core_wr_data;
  logic [7:0]  core_wr_strb;
  assign core_wr_data = {wq_data, wq_data};
  assign core_wr_strb = wq_hi ? {wq_strb, 4'b0000} : {4'b0000, wq_strb};

  if (STAGES <= 1) begin : g_core_iter
    keccak_core #(
      .UNROLL      (UNROLL),
      .ROUNDS      (ROUNDS),
      .START_REG   (START_REG),
      .STATE_RESET (STATE_RESET)
    ) u_core (
      .clk     (aclk),
      .rst_n   (aresetn),
      .start   (core_start),
      .busy    (core_busy),
      .done    (core_done),
      .wr_en   (core_wr_en),
      .wr_idx  (wq_lane),
      .wr_data (core_wr_data),
      .wr_strb (core_wr_strb),
      .xor_en  (core_xor_en),
      .xor_init(core_xor_init),
      .xor_data(core_xor_data),
      .state_o (core_state)
    );
  end else begin : g_core_pipe
    keccak_core_pipe #(
      .UNROLL      (UNROLL),
      .ROUNDS      (ROUNDS),
      .STAGES      (STAGES),
      .STATE_RESET (STATE_RESET)
    ) u_core (
      .clk     (aclk),
      .rst_n   (aresetn),
      .start   (core_start),
      .busy    (core_busy),
      .done    (core_done),
      .wr_en   (core_wr_en),
      .wr_idx  (wq_lane),
      .wr_data (core_wr_data),
      .wr_strb (core_wr_strb),
      .xor_en  (core_xor_en),
      .xor_init(core_xor_init),
      .xor_data(core_xor_data),
      .state_o (core_state)
    );
  end

  // =========================================================================
  //  WRITE PATH
  // =========================================================================
  typedef enum logic [1:0] {W_IDLE, W_DATA, W_LAST, W_RESP} wstate_e;
  wstate_e            wstate_q;
  logic [ID_W-1:0]    wid_q;
  logic [ADDR_W-1:0]  waddr_q, wsmask_q, wwmask_q, waddr_nxt;
  dec_t               wdec_q;
  logic [1:0]         wburst_q;
  logic [1:0]         bresp_q;

  assign s_axi_awready = (wstate_q == W_IDLE);
  // WREADY is held low for INPUT/CTRL beats while a command is pending
  // (flow control). Driven by registers only.
  logic buf_lock;
  assign s_axi_wready  = (wstate_q == W_DATA) & ~((wdec_q.inb | wdec_q.ctrl) & buf_lock);
  assign s_axi_bvalid  = (wstate_q == W_RESP);
  assign s_axi_bid     = wid_q;
  assign s_axi_bresp   = bresp_q;

  logic w_fire;
  assign w_fire    = s_axi_wvalid & s_axi_wready;
  assign waddr_nxt = next_addr(waddr_q, wsmask_q, wwmask_q, wburst_q);

  // ---- apply stage: everything below is driven by registers + core_busy
  logic wq_ctrl_w, wq_start_req, wq_xor_req, wq_err;

  // Absorb sequencer: pend_q (command queued) -> exec (XOR, 1 cycle when the
  // core is idle) -> go_q (START, 1 cycle, only after ABSORB)
  logic pend_q, pend_abs_q, pend_init_q, go_q;
  logic eng_busy, exec, xor_accept;
  lane_t ibuf_q [BUF_LANES];

  assign eng_busy     = core_busy | pend_q | go_q;
  assign exec         = pend_q & ~core_busy;
  // lock INPUT/CTRL writes while a command is queued or just being applied
  assign buf_lock     = pend_q | go_q | (wq_valid & wq_dec.ctrl);

  assign wq_ctrl_w    = wq_valid & wq_dec.ctrl & ~wq_hi & wq_strb[0];
  assign wq_xor_req   = wq_ctrl_w & (wq_data[1] | wq_data[2]);   // ABSORB / INIT
  assign wq_start_req = wq_ctrl_w & wq_data[0] & ~wq_xor_req;    // plain START
  assign xor_accept   = wq_xor_req & ~pend_q & ~go_q;

  assign core_wr_en    = wq_valid & wq_dec.st & ~eng_busy;
  assign core_start    = (wq_start_req & ~eng_busy) | go_q;
  assign core_xor_en   = exec;
  assign core_xor_init = pend_init_q;

  always_comb begin
    core_xor_data = '0;
    for (int i = 0; i < BUF_LANES; i++)
      core_xor_data[i] = pend_abs_q ? ibuf_q[i] : '0;
  end

  always_comb begin
    wq_err = 1'b0;
    if (wq_valid) begin
      if      (wq_dec.st)   wq_err = eng_busy;
      else if (wq_dec.ctrl) wq_err = (wq_start_req & eng_busy) |
                                     (wq_xor_req & (pend_q | go_q));
      else if (wq_dec.status || wq_dec.info || wq_dec.inb) wq_err = 1'b0;
      else                  wq_err = 1'b1;
    end
  end

  always_ff @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      pend_q      <= 1'b0;
      pend_abs_q  <= 1'b0;
      pend_init_q <= 1'b0;
      go_q        <= 1'b0;
    end else begin
      go_q <= exec & pend_abs_q;              // ABSORB: START right after XOR
      if (exec) pend_q <= 1'b0;
      if (xor_accept) begin
        pend_q      <= 1'b1;
        pend_abs_q  <= wq_data[1];
        pend_init_q <= wq_data[2];
      end
    end
  end

  // INPUT buffer: byte-strobed writes from the apply stage, cleared by ABSORB
  always_ff @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      for (int i = 0; i < BUF_LANES; i++) ibuf_q[i] <= '0;
    end else begin
      for (int i = 0; i < BUF_LANES; i++) begin
        if (exec && pend_abs_q) begin
          ibuf_q[i] <= '0;
        end else if (wq_valid && wq_dec.inb && int'(wq_lane) == i) begin
          for (int b = 0; b < 4; b++)
            if (wq_strb[b]) ibuf_q[i][32*wq_hi + 8*b +: 8] <= wq_data[8*b +: 8];
        end
      end
    end
  end

  always_ff @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      wstate_q <= W_IDLE;
      wid_q    <= '0;
      waddr_q  <= '0;
      wdec_q   <= '0;
      wsmask_q <= '0;
      wwmask_q <= '0;
      wburst_q <= '0;
      bresp_q  <= RESP_OKAY;
      wq_valid <= 1'b0;
      wq_dec   <= '0;
      wq_lane  <= '0;
      wq_hi    <= 1'b0;
      wq_data  <= '0;
      wq_strb  <= '0;
    end else begin
      // capture stage
      wq_valid <= w_fire;
      if (w_fire) begin
        wq_dec  <= wdec_q;
        wq_lane <= waddr_q[7:3];
        wq_hi   <= waddr_q[2];
        wq_data <= s_axi_wdata;
        wq_strb <= s_axi_wstrb;
      end

      // apply stage error accumulation
      if (wq_err) bresp_q <= RESP_SLVERR;

      case (wstate_q)
        W_IDLE: if (s_axi_awvalid) begin
          wid_q    <= s_axi_awid;
          waddr_q  <= s_axi_awaddr;
          wdec_q   <= decode(s_axi_awaddr);
          wsmask_q <= size_mask(s_axi_awsize);
          wwmask_q <= wrap_mask(s_axi_awlen, s_axi_awsize);
          wburst_q <= s_axi_awburst;
          bresp_q  <= RESP_OKAY;
          wstate_q <= W_DATA;
        end

        W_DATA: if (w_fire) begin
          waddr_q <= waddr_nxt;
          wdec_q  <= decode(waddr_nxt);
          if (s_axi_wlast) wstate_q <= W_LAST;
        end

        W_LAST: wstate_q <= W_RESP;           // last beat is applied this cycle

        W_RESP: if (s_axi_bready) wstate_q <= W_IDLE;

        default: wstate_q <= W_IDLE;
      endcase
    end
  end

  // STATUS side effects (DONE flag for polling) - from the apply stage
  logic done_sticky_q;

  always_ff @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      done_sticky_q <= 1'b0;
    end else begin
      if (wq_valid && wq_dec.status && !wq_hi && wq_strb[0] && wq_data[1])
        done_sticky_q <= 1'b0;
      // Only the last queued permutation sets DONE (none pending behind it)
      if (core_done && !pend_q) done_sticky_q <= 1'b1;
      // A new command in the same cycle as the previous run's done pulse
      // belongs to the NEW run: it must win, otherwise DONE=1 while BUSY=1.
      if (core_start || xor_accept) done_sticky_q <= 1'b0;
    end
  end

  // =========================================================================
  //  READ PATH
  // =========================================================================
  typedef enum logic [1:0] {R_IDLE, R_LOAD, R_DATA} rstate_e;
  rstate_e            rstate_q;
  logic [ID_W-1:0]    rid_q;
  logic [ADDR_W-1:0]  raddr_q, rsmask_q, rwmask_q, raddr_nxt;   // raddr_q = beat to look up
  dec_t               rdec_q;
  logic [7:0]         rlen_q, rcnt_q;
  logic [1:0]         rburst_q;
  logic [31:0]        rdata_q;
  logic [1:0]         rresp_q;
  logic               rlast_q;

  assign s_axi_arready = (rstate_q == R_IDLE);
  assign s_axi_rvalid  = (rstate_q == R_DATA);
  assign s_axi_rid     = rid_q;
  assign s_axi_rdata   = rdata_q;
  assign s_axi_rresp   = rresp_q;
  assign s_axi_rlast   = rlast_q;

  assign raddr_nxt = next_addr(raddr_q, rsmask_q, rwmask_q, rburst_q);

  // Lookup: registered address/decode -> 50:1 word mux -> rdata_q
  logic [31:0] lk_word;
  logic [1:0]  lk_resp;
  logic [63:0] lk_lane;

  assign lk_lane = core_state[raddr_q[7:3]];

  always_comb begin
    lk_word = '0;
    lk_resp = RESP_OKAY;
    if (rdec_q.st) begin
      if (eng_busy) lk_resp = RESP_SLVERR;
      else           lk_word = raddr_q[2] ? lk_lane[63:32] : lk_lane[31:0];
    end else if (rdec_q.ctrl) begin
      lk_word = '0;                                    // START self-clearing
    end else if (rdec_q.status) begin
      lk_word = raddr_q[2] ? 32'h0 : {29'b0, pend_q | go_q, done_sticky_q, eng_busy};
    end else if (rdec_q.info) begin
      lk_word = raddr_q[2] ? 32'h4B454343
                           : {8'(BUF_LANES), 8'(ROUNDS), 8'(STAGES < 1 ? 1 : STAGES), 8'(UNROLL)};
    end else if (rdec_q.inb) begin
      lk_word = '0;                                    // INPUT is write-only
    end else begin
      lk_resp = RESP_SLVERR;
    end
  end

  logic load_beat;
  assign load_beat = (rstate_q == R_LOAD) || (rstate_q == R_DATA && s_axi_rready && !rlast_q);

  always_ff @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      rstate_q <= R_IDLE;
      rid_q    <= '0;
      raddr_q  <= '0;
      rdec_q   <= '0;
      rsmask_q <= '0;
      rwmask_q <= '0;
      rlen_q   <= '0;
      rcnt_q   <= '0;
      rburst_q <= '0;
      rdata_q  <= '0;
      rresp_q  <= RESP_OKAY;
      rlast_q  <= 1'b0;
    end else begin
      if (load_beat) begin
        rdata_q <= lk_word;
        rresp_q <= lk_resp;
        raddr_q <= raddr_nxt;
        rdec_q  <= decode(raddr_nxt);
      end

      case (rstate_q)
        R_IDLE: if (s_axi_arvalid) begin
          rid_q    <= s_axi_arid;
          raddr_q  <= s_axi_araddr;
          rdec_q   <= decode(s_axi_araddr);
          rsmask_q <= size_mask(s_axi_arsize);
          rwmask_q <= wrap_mask(s_axi_arlen, s_axi_arsize);
          rlen_q   <= s_axi_arlen;
          rburst_q <= s_axi_arburst;
          rstate_q <= R_LOAD;
        end

        R_LOAD: begin                                  // beat 0 -> rdata_q
          rcnt_q   <= '0;
          rlast_q  <= (rlen_q == 8'd0);
          rstate_q <= R_DATA;
        end

        R_DATA: if (s_axi_rready) begin
          if (rlast_q) begin
            rstate_q <= R_IDLE;
          end else begin
            rcnt_q  <= rcnt_q + 1'b1;
            rlast_q <= (rcnt_q + 1'b1 == rlen_q);
          end
        end

        default: rstate_q <= R_IDLE;
      endcase
    end
  end

endmodule
