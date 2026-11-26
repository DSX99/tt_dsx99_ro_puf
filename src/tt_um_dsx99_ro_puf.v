// Tiny Tapeout top of the RO-PUF readout chip (TT project tt_dsx99_ro_puf, sky130, 2x2 tiles).
//
// Pins (TT pinout convention: UART RX on ui_in[3], TX on uo_out[4]):
//   ui_in[3]   UART RX (host → chip), 8N1, BAUD below
//   uo_out[4]  UART TX
//   uo_out[0]  busy (a command is running)
//   uo_out[1]  ring frequency / 256 of the measured ring (scope check of the ring speed)
//   uo_out[2]  TRNG sample stream (synchronised tap)
//   everything else 0; uio unused (inputs)
// clk: CLK_HZ (default 50 MHz); the window length and the baud rate are derived from it.
// Ring counts: PUF_N7 ring-7 + PUF_N15 ring-15 (defaults 160 + 16); overridable with defines
// (src/config.json VERILOG_DEFINES "PUF_N7=130") so the area sweep needs no RTL edit.

`default_nettype none

`ifndef PUF_N7
 `define PUF_N7 160
`endif
`ifndef PUF_N15
 `define PUF_N15 16
`endif

module tt_um_dsx99_ro_puf #(
  parameter CLK_HZ = 50_000_000,
  parameter BAUD   = 115_200
) (
  input  wire [7:0] ui_in,
  output wire [7:0] uo_out,
  input  wire [7:0] uio_in,
  output wire [7:0] uio_out,
  output wire [7:0] uio_oe,
  input  wire       ena,
  input  wire       clk,
  input  wire       rst_n
);
  // reset: asynchronous assert, synchronous release (rs[1] is the async reset of the rest)
  /* verilator lint_off SYNCASYNCNET */
  reg [1:0] rs;
  /* verilator lint_on SYNCASYNCNET */
  always @(posedge clk or negedge rst_n)
    if (!rst_n) rs <= 2'b00;
    else        rs <= {rs[0], 1'b1};
  wire rst_ns = rs[1];

  wire tx, busy, dbg_div, dbg_trng;
  asic_ctrl #(.CLK_HZ(CLK_HZ), .BAUD(BAUD), .N7(`PUF_N7), .N15(`PUF_N15), .CW(28)) u_ctrl (
    .clk(clk), .rst_n(rst_ns), .uart_rx(ui_in[3]), .uart_tx(tx),
    .busy(busy), .dbg_div(dbg_div), .dbg_trng(dbg_trng));

  assign uo_out  = {3'b000, tx, 1'b0, dbg_trng, dbg_div, busy};
  assign uio_out = 8'h00;
  assign uio_oe  = 8'h00;

  wire _unused = &{ena, ui_in[7:4], ui_in[2:0], uio_in, 1'b0};
endmodule

`default_nettype wire
