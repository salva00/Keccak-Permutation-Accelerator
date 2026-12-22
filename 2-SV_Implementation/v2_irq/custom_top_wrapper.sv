// -----------------------------------------------------------------------------
// custom_top_wrapper.sv  -  Simply-V custom IP wrapper for the Keccak accelerator
// Packaged by the Simply-V custom-IP flow as `custom_keccak`
// (hw/units/custom_keccak/{custom_top_wrapper.sv, rtl/*.sv}).
//
// Ports match the `custom_keccak keccak_u (...)` instance in simplyv.sv plus
// the interrupt output `irq_o`, to be wired to a PLIC source line.
//
// rtl/ must contain: keccak_pkg.sv, keccak_core.sv, keccak_axi_slave.sv
// -----------------------------------------------------------------------------
module custom_top_wrapper #(
  // Must equal the MBUS ID width (ID_WIDTH in config_main_bus.csv, 5 in the
  // stock embedded config). A narrower ID truncates BID/RID and the crossbar
  // can no longer route responses back to the right master.
  parameter int LOCAL_ID_WIDTH   = 5,
  parameter int LOCAL_ADDR_WIDTH = 32,     // MBUS address width
  // Accelerator configuration (see keccak_core.sv)
  parameter int UNROLL           = 2,
  parameter int START_REG        = 0,
  parameter int STATE_RESET      = 1
) (
  input  logic                          aclk,
  input  logic                          aresetn,

  input  logic [LOCAL_ID_WIDTH-1:0]     s_axi_awid,
  input  logic [LOCAL_ADDR_WIDTH-1:0]   s_axi_awaddr,
  input  logic [7:0]                    s_axi_awlen,
  input  logic [2:0]                    s_axi_awsize,
  input  logic [1:0]                    s_axi_awburst,
  input  logic                          s_axi_awvalid,
  output logic                          s_axi_awready,
  input  logic [31:0]                   s_axi_wdata,
  input  logic [3:0]                    s_axi_wstrb,
  input  logic                          s_axi_wlast,
  input  logic                          s_axi_wvalid,
  output logic                          s_axi_wready,
  output logic [LOCAL_ID_WIDTH-1:0]     s_axi_bid,
  output logic [1:0]                    s_axi_bresp,
  output logic                          s_axi_bvalid,
  input  logic                          s_axi_bready,
  input  logic [LOCAL_ID_WIDTH-1:0]     s_axi_arid,
  input  logic [LOCAL_ADDR_WIDTH-1:0]   s_axi_araddr,
  input  logic [7:0]                    s_axi_arlen,
  input  logic [2:0]                    s_axi_arsize,
  input  logic [1:0]                    s_axi_arburst,
  input  logic                          s_axi_arvalid,
  output logic                          s_axi_arready,
  output logic [LOCAL_ID_WIDTH-1:0]     s_axi_rid,
  output logic [31:0]                   s_axi_rdata,
  output logic [1:0]                    s_axi_rresp,
  output logic                          s_axi_rlast,
  output logic                          s_axi_rvalid,
  input  logic                          s_axi_rready,

  // Level interrupt to the PLIC: STATUS.DONE & IER[0]
  output logic                          irq_o
);

  // The register map spans 0x000-0x11F: 12 offset bits are enough. The MBUS
  // range for the accelerator must be 4 KiB aligned (offset = addr[11:0]).
  localparam int SLV_ADDR_W = 12;

  keccak_axi_slave #(
    .ID_W        ( LOCAL_ID_WIDTH ),
    .ADDR_W      ( SLV_ADDR_W     ),
    .UNROLL      ( UNROLL         ),
    .START_REG   ( START_REG      ),
    .STATE_RESET ( STATE_RESET    )
  ) u_keccak (
    .aclk          ( aclk                          ),
    .aresetn       ( aresetn                       ),
    .s_axi_awid    ( s_axi_awid                    ),
    .s_axi_awaddr  ( s_axi_awaddr[SLV_ADDR_W-1:0]  ),
    .s_axi_awlen   ( s_axi_awlen                   ),
    .s_axi_awsize  ( s_axi_awsize                  ),
    .s_axi_awburst ( s_axi_awburst                 ),
    .s_axi_awvalid ( s_axi_awvalid                 ),
    .s_axi_awready ( s_axi_awready                 ),
    .s_axi_wdata   ( s_axi_wdata                   ),
    .s_axi_wstrb   ( s_axi_wstrb                   ),
    .s_axi_wlast   ( s_axi_wlast                   ),
    .s_axi_wvalid  ( s_axi_wvalid                  ),
    .s_axi_wready  ( s_axi_wready                  ),
    .s_axi_bid     ( s_axi_bid                     ),
    .s_axi_bresp   ( s_axi_bresp                   ),
    .s_axi_bvalid  ( s_axi_bvalid                  ),
    .s_axi_bready  ( s_axi_bready                  ),
    .s_axi_arid    ( s_axi_arid                    ),
    .s_axi_araddr  ( s_axi_araddr[SLV_ADDR_W-1:0]  ),
    .s_axi_arlen   ( s_axi_arlen                   ),
    .s_axi_arsize  ( s_axi_arsize                  ),
    .s_axi_arburst ( s_axi_arburst                 ),
    .s_axi_arvalid ( s_axi_arvalid                 ),
    .s_axi_arready ( s_axi_arready                 ),
    .s_axi_rid     ( s_axi_rid                     ),
    .s_axi_rdata   ( s_axi_rdata                   ),
    .s_axi_rresp   ( s_axi_rresp                   ),
    .s_axi_rlast   ( s_axi_rlast                   ),
    .s_axi_rvalid  ( s_axi_rvalid                  ),
    .s_axi_rready  ( s_axi_rready                  ),
    .irq           ( irq_o                         )
  );

  // Upper address bits are decoded by the MBUS crossbar, not here.
  logic unused_addr;
  assign unused_addr = ^{s_axi_awaddr[LOCAL_ADDR_WIDTH-1:SLV_ADDR_W],
                         s_axi_araddr[LOCAL_ADDR_WIDTH-1:SLV_ADDR_W]};

endmodule
