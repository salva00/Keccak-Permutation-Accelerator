// -----------------------------------------------------------------------------
// keccak_axi_slave.sv
// AXI4 (full, **32-bit data bus**) memory-mapped slave wrapping keccak_core.
// Registers stay 64 bit wide internally: each one is seen as two 32-bit words,
// low word at offset +0, high word at offset +4 (address bit 2 selects the half).
// Same register map as keccak_axi_slave; only the data bus width changes.
//
// Register map (byte offsets):
//   0x000 - 0x0C7  STATE   25 lanes x 64 bit, lane i = x + 5*y  (RW, only when idle)
//   0x100          CTRL    [0] START (W, self-clearing, reads 0)
//                          [63:1] reserved (write ignored, read as 0)
//   0x108          STATUS  [0] BUSY (RO)   [1] DONE (sticky; W1C, cleared by START)
//   0x110          INFO    [7:0] UNROLL (rounds per clock)  [63:32] 0x4B454343 ('KECC')
//   0x118          IER     [0] DONE interrupt enable (RW, reset 0)  [63:1] reserved
//
// Interrupt-driven version. Completion is signalled on `irq`:
//   irq = STATUS.DONE & IER[0]   (level, registered; for a level-triggered PLIC)
// irq stays high until software clears DONE (W1C on STATUS bit 1) or writes
// START again. With IER = 0 (reset value) the block behaves like the
// polling-only version: the CPU writes CTRL.START and polls STATUS.
// Core (keccak_core) and package (keccak_pkg) are unchanged.
//
// Supports INCR / FIXED / WRAP bursts up to 256 beats, byte strobes,
// one outstanding transaction per direction.
// Errors (SLVERR): state access while busy, START while busy, unmapped address.
// -----------------------------------------------------------------------------
module keccak_axi_slave
  import keccak_pkg::*;
#(
  parameter int ID_W    = 4,
  parameter int ADDR_W  = 12,              // >= 9
  parameter int UNROLL  = 1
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
  input  logic                s_axi_rready,

  // Interrupt (level, active high): DONE & IER[0]
  output logic                irq
);

  // ------------------------------------------------------------- constants
  localparam logic [1:0] BURST_FIXED = 2'b00, BURST_INCR = 2'b01, BURST_WRAP = 2'b10;
  localparam logic [1:0] RESP_OKAY   = 2'b00, RESP_SLVERR = 2'b10;

  localparam logic [ADDR_W-1:0] ADDR_CTRL   = ADDR_W'('h100);
  localparam logic [ADDR_W-1:0] ADDR_STATUS = ADDR_W'('h108);
  localparam logic [ADDR_W-1:0] ADDR_INFO   = ADDR_W'('h110);
  localparam logic [ADDR_W-1:0] ADDR_IER    = ADDR_W'('h118);

  if (ADDR_W < 9) begin : g_addr_check
    $error("keccak_axi_slave: ADDR_W must be >= 9");
  end

  // ------------------------------------------------------------ core + regs
  logic         core_start, core_busy, core_done;
  logic         core_wr_en;
  logic [4:0]   core_wr_idx;
  state_t       core_state;

  logic         done_sticky_q;
  logic [ADDR_W-1:0] waddr_q;   // declared early: used by the core write port

  keccak_core #(.UNROLL(UNROLL)) u_core (
    .clk     (aclk),
    .rst_n   (aresetn),
    .start   (core_start),
    .busy    (core_busy),
    .done    (core_done),
    .wr_en   (core_wr_en),
    .wr_idx  (core_wr_idx),
    .wr_data ({s_axi_wdata, s_axi_wdata}),
    .wr_strb (waddr_q[2] ? {s_axi_wstrb, 4'b0000} : {4'b0000, s_axi_wstrb}),
    .state_o (core_state)
  );

  // ------------------------------------------------------------ helpers
  function automatic logic [ADDR_W-1:0] next_addr(
    input logic [ADDR_W-1:0] addr,
    input logic [7:0]        len,
    input logic [2:0]        size,
    input logic [1:0]        burst
  );
    logic [ADDR_W-1:0] bytes, aligned, wrap_mask, incr;
    bytes     = ADDR_W'(1) << size;
    aligned   = addr & ~(bytes - 1'b1);
    incr      = aligned + bytes;
    wrap_mask = (bytes * (ADDR_W'(len) + 1'b1)) - 1'b1;
    case (burst)
      BURST_FIXED: return addr;
      BURST_WRAP : return (aligned & ~wrap_mask) | (incr & wrap_mask);
      default    : return incr;
    endcase
  endfunction

  function automatic logic is_state_addr(input logic [ADDR_W-1:0] a);
    return (a[ADDR_W-1:8] == '0) && (a[7:3] < 5'd25);
  endfunction

  // =========================================================================
  //  WRITE PATH
  // =========================================================================
  typedef enum logic [1:0] {W_IDLE, W_DATA, W_RESP} wstate_e;
  wstate_e            wstate_q;
  logic [ID_W-1:0]    wid_q;
  logic [7:0]         wlen_q;
  logic [2:0]         wsize_q;
  logic [1:0]         wburst_q;
  logic [1:0]         bresp_q;

  assign s_axi_awready = (wstate_q == W_IDLE);
  assign s_axi_wready  = (wstate_q == W_DATA);
  assign s_axi_bvalid  = (wstate_q == W_RESP);
  assign s_axi_bid     = wid_q;
  assign s_axi_bresp   = bresp_q;

  logic w_fire;
  logic wr_is_state, wr_is_ctrl, wr_is_status, wr_is_info, wr_is_ier;
  logic wr_start_req, wr_beat_err;

  assign w_fire       = s_axi_wvalid & s_axi_wready;
  assign wr_is_state  = is_state_addr(waddr_q);
  assign wr_is_ctrl   = (waddr_q[ADDR_W-1:3] == ADDR_CTRL  [ADDR_W-1:3]);
  assign wr_is_status = (waddr_q[ADDR_W-1:3] == ADDR_STATUS[ADDR_W-1:3]);
  assign wr_is_info   = (waddr_q[ADDR_W-1:3] == ADDR_INFO  [ADDR_W-1:3]);
  assign wr_is_ier    = (waddr_q[ADDR_W-1:3] == ADDR_IER   [ADDR_W-1:3]);

  assign wr_start_req = w_fire & wr_is_ctrl & ~waddr_q[2] & s_axi_wstrb[0] & s_axi_wdata[0];

  assign core_wr_en   = w_fire & wr_is_state & ~core_busy;
  assign core_wr_idx  = waddr_q[7:3];
  assign core_start   = wr_start_req & ~core_busy;

  always_comb begin
    wr_beat_err = 1'b0;
    if (w_fire) begin
      if      (wr_is_state)  wr_beat_err = core_busy;
      else if (wr_is_ctrl)   wr_beat_err = wr_start_req & core_busy;
      else if (wr_is_status || wr_is_info || wr_is_ier) wr_beat_err = 1'b0;
      else                   wr_beat_err = 1'b1;
    end
  end

  always_ff @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      wstate_q <= W_IDLE;
      wid_q    <= '0;
      waddr_q  <= '0;
      wlen_q   <= '0;
      wsize_q  <= '0;
      wburst_q <= '0;
      bresp_q  <= RESP_OKAY;
    end else begin
      case (wstate_q)
        W_IDLE: if (s_axi_awvalid) begin
          wid_q    <= s_axi_awid;
          waddr_q  <= s_axi_awaddr;
          wlen_q   <= s_axi_awlen;
          wsize_q  <= s_axi_awsize;
          wburst_q <= s_axi_awburst;
          bresp_q  <= RESP_OKAY;
          wstate_q <= W_DATA;
        end

        W_DATA: if (w_fire) begin
          if (wr_beat_err) bresp_q <= RESP_SLVERR;
          waddr_q <= next_addr(waddr_q, wlen_q, wsize_q, wburst_q);
          if (s_axi_wlast) wstate_q <= W_RESP;
        end

        W_RESP: if (s_axi_bready) wstate_q <= W_IDLE;

        default: wstate_q <= W_IDLE;
      endcase
    end
  end

  // STATUS side effects (DONE flag, source of the interrupt)
  always_ff @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      done_sticky_q <= 1'b0;
    end else begin
      if (w_fire && wr_is_status && !waddr_q[2] && s_axi_wstrb[0] && s_axi_wdata[1])
        done_sticky_q <= 1'b0;
      if (core_done)   done_sticky_q <= 1'b1;
      // A START in the same cycle as the previous run's done pulse belongs to
      // the NEW run: it must win, otherwise DONE (and irq) would be raised
      // while the new permutation is still running.
      if (core_start)  done_sticky_q <= 1'b0;
    end
  end

  // =========================================================================
  //  INTERRUPT
  // =========================================================================
  logic irq_en_q, irq_q;

  always_ff @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      irq_en_q <= 1'b0;
      irq_q    <= 1'b0;
    end else begin
      // IER write: low word, byte 0 (high word accepted and ignored)
      if (w_fire && wr_is_ier && !waddr_q[2] && s_axi_wstrb[0])
        irq_en_q <= s_axi_wdata[0];
      // Registered level output: no glitches towards the PLIC
      irq_q <= done_sticky_q & irq_en_q;
    end
  end

  assign irq = irq_q;

  // =========================================================================
  //  READ PATH
  // =========================================================================
  typedef enum logic {R_IDLE, R_DATA} rstate_e;
  rstate_e            rstate_q;
  logic [ID_W-1:0]    rid_q;
  logic [ADDR_W-1:0]  raddr_q;
  logic [7:0]         rlen_q, rcnt_q;
  logic [2:0]         rsize_q;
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

  // Address presented to the register mux for the *next* beat to be registered
  logic [ADDR_W-1:0] rd_lookup_addr;
  logic [63:0]       rd_lookup_data;
  logic [31:0]       rd_lookup_word;   // 32-bit half selected by address bit 2
  logic [1:0]        rd_lookup_resp;

  assign rd_lookup_addr = (rstate_q == R_IDLE)
                        ? s_axi_araddr
                        : next_addr(raddr_q, rlen_q, rsize_q, rburst_q);

  always_comb begin
    rd_lookup_data = '0;
    rd_lookup_resp = RESP_OKAY;
    if (is_state_addr(rd_lookup_addr)) begin
      if (core_busy) rd_lookup_resp = RESP_SLVERR;
      else           rd_lookup_data = core_state[rd_lookup_addr[7:3]];
    end else if (rd_lookup_addr[ADDR_W-1:3] == ADDR_CTRL[ADDR_W-1:3]) begin
      rd_lookup_data = '0;   // CTRL reads 0 (START is self-clearing)
    end else if (rd_lookup_addr[ADDR_W-1:3] == ADDR_STATUS[ADDR_W-1:3]) begin
      rd_lookup_data = {62'b0, done_sticky_q, core_busy};
    end else if (rd_lookup_addr[ADDR_W-1:3] == ADDR_INFO[ADDR_W-1:3]) begin
      rd_lookup_data = {32'h4B454343, 24'b0, 8'(UNROLL)};
    end else if (rd_lookup_addr[ADDR_W-1:3] == ADDR_IER[ADDR_W-1:3]) begin
      rd_lookup_data = {63'b0, irq_en_q};
    end else begin
      rd_lookup_resp = RESP_SLVERR;
    end
  end

  assign rd_lookup_word = rd_lookup_addr[2] ? rd_lookup_data[63:32] : rd_lookup_data[31:0];

  always_ff @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      rstate_q <= R_IDLE;
      rid_q    <= '0;
      raddr_q  <= '0;
      rlen_q   <= '0;
      rcnt_q   <= '0;
      rsize_q  <= '0;
      rburst_q <= '0;
      rdata_q  <= '0;
      rresp_q  <= RESP_OKAY;
      rlast_q  <= 1'b0;
    end else begin
      case (rstate_q)
        R_IDLE: if (s_axi_arvalid) begin
          rid_q    <= s_axi_arid;
          raddr_q  <= s_axi_araddr;
          rlen_q   <= s_axi_arlen;
          rsize_q  <= s_axi_arsize;
          rburst_q <= s_axi_arburst;
          rcnt_q   <= '0;
          rdata_q  <= rd_lookup_word;
          rresp_q  <= rd_lookup_resp;
          rlast_q  <= (s_axi_arlen == 8'd0);
          rstate_q <= R_DATA;
        end

        R_DATA: if (s_axi_rready) begin
          if (rlast_q) begin
            rstate_q <= R_IDLE;
          end else begin
            raddr_q <= rd_lookup_addr;
            rcnt_q  <= rcnt_q + 1'b1;
            rdata_q <= rd_lookup_word;
            rresp_q <= rd_lookup_resp;
            rlast_q <= (rcnt_q + 1'b1 == rlen_q);
          end
        end

        default: rstate_q <= R_IDLE;
      endcase
    end
  end

endmodule
