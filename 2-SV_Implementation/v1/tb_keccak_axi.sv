// -----------------------------------------------------------------------------
// tb_keccak_axi.sv  -  directed smoke test (all-zero state, one permutation)
// Expected lanes 0..4 are the well-known Keccak-f[1600] zero-state vector.
// Cross-check against keccak_f() from keccak_c_lib.c for further vectors.
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
module tb_keccak_axi;
  localparam int UNROLL = 2;

  logic clk = 0, rstn = 0;
  always #5 clk = ~clk;

  logic [3:0]  awid = '0, arid = '0;
  logic [11:0] awaddr, araddr;
  logic [7:0]  awlen, arlen;
  logic [2:0]  awsize = 3'd3, arsize = 3'd3;
  logic [1:0]  awburst = 2'b01, arburst = 2'b01;
  logic        awvalid = 0, awready, wvalid = 0, wready, wlast = 0;
  logic [63:0] wdata;
  logic [7:0]  wstrb = 8'hFF;
  logic        bvalid, bready = 1;
  logic [1:0]  bresp;
  logic        arvalid = 0, arready, rvalid, rready = 1, rlast;
  logic [63:0] rdata;
  logic [1:0]  rresp;
  logic [3:0]  bid, rid;
  logic        irq;

  keccak_axi_slave #(.ID_W(4), .ADDR_W(12), .UNROLL(UNROLL)) dut (
    .aclk(clk), .aresetn(rstn),
    .s_axi_awid(awid), .s_axi_awaddr(awaddr), .s_axi_awlen(awlen),
    .s_axi_awsize(awsize), .s_axi_awburst(awburst),
    .s_axi_awvalid(awvalid), .s_axi_awready(awready),
    .s_axi_wdata(wdata), .s_axi_wstrb(wstrb), .s_axi_wlast(wlast),
    .s_axi_wvalid(wvalid), .s_axi_wready(wready),
    .s_axi_bid(bid), .s_axi_bresp(bresp), .s_axi_bvalid(bvalid), .s_axi_bready(bready),
    .s_axi_arid(arid), .s_axi_araddr(araddr), .s_axi_arlen(arlen),
    .s_axi_arsize(arsize), .s_axi_arburst(arburst),
    .s_axi_arvalid(arvalid), .s_axi_arready(arready),
    .s_axi_rid(rid), .s_axi_rdata(rdata), .s_axi_rresp(rresp),
    .s_axi_rlast(rlast), .s_axi_rvalid(rvalid), .s_axi_rready(rready),
    .irq(irq)
  );

  task automatic axi_write(input logic [11:0] addr, input logic [63:0] data);
    @(posedge clk); #1;
    awaddr = addr; awlen = 0; awvalid = 1;
    @(posedge clk); while (!awready) @(posedge clk); #1;
    awvalid = 0;
    wdata = data; wlast = 1; wvalid = 1;
    @(posedge clk); while (!wready) @(posedge clk); #1;
    wvalid = 0; wlast = 0;
    while (!bvalid) @(posedge clk);
    @(posedge clk); #1;
  endtask

  // Burst read of n beats, results into array
  task automatic axi_read_burst(input logic [11:0] addr, input int n,
                                output logic [63:0] q [8]);
    @(posedge clk); #1;
    araddr = addr; arlen = 8'(n-1); arvalid = 1;
    @(posedge clk); while (!arready) @(posedge clk); #1;
    arvalid = 0;
    for (int i = 0; i < n; i++) begin
      @(posedge clk); while (!rvalid) @(posedge clk);
      q[i] = rdata;
    end
    @(posedge clk); #1;
  endtask

  localparam logic [63:0] EXP [5] = '{
    64'hF1258F7940E1DDE7, 64'h84D5CCF933C0478A, 64'hD598261EA65AA9EE,
    64'hBD1547306F80494D, 64'h8B284E056253D057 };

  logic [63:0] res [8];
  int errors = 0;

  initial begin
    repeat (4) @(posedge clk);
    rstn = 1;
    repeat (2) @(posedge clk);

    axi_write(12'h100, 64'h1);                 // START (state is all zero)
    @(posedge clk);
    do begin
      axi_read_burst(12'h108, 1, res);         // poll STATUS
    end while (!res[0][1]);                    // wait DONE (STATUS bit 1)

    axi_read_burst(12'h000, 5, res);           // burst read lanes 0..4
    for (int i = 0; i < 5; i++)
      if (res[i] !== EXP[i]) begin
        $display("FAIL lane %0d: got %016h exp %016h", i, res[i], EXP[i]);
        errors++;
      end

    if (errors == 0) $display("PASS");
    $finish;
  end

  initial begin #100_000; $display("TIMEOUT"); $finish; end
endmodule
