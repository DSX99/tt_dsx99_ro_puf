// Tiny Tapeout top of the RO-PUF readout chip (TT project tt_dsx99_ro_puf, sky130, 3x2 tiles):
// PUF rings + raw TRNG sources, host link SPI (fast) or UART (fallback), same command frames.
//
// Pins (TT pinout convention for the UART: RX on ui_in[3], TX on uo_out[4]; SPI peripheral on the
// QSPI-Pmod positions of uio[3:0], directions reversed; TT has no convention for SPI peripherals):
//   ui_in[3]   UART RX (host → chip), 8N1, BAUD below
//   uo_out[4]  UART TX
//   uio[0]     SPI CS_n (in)       uio[1]  SPI MOSI (in)
//   uio[2]     SPI MISO (out)      uio[3]  SPI SCK (in)     mode 0, SCK ≤ clk/5, see asic_spi.v
//   uo_out[3]  SPI RDY: the response FIFO holds a word
//   uo_out[0]  busy (a command is running)
//   uo_out[1]  ring frequency / 256 of the measured ring (scope check of the ring speed)
//   uo_out[2]  TRNG sample stream (synchronised tap of the PUF ring in op TRNG)
//   everything else 0; uio[7:4] unused (inputs)
// clk: CLK_HZ (default 50 MHz); the window length and the baud rate are derived from it.
// Ring counts: PUF_N7 ring-7 + PUF_N15 ring-15 (defaults 160 + 16), PUF_SPI_FD SPI FIFO words (2),
// PUF_NTERO TERO instances (4); overridable with defines
// (src/config.json VERILOG_DEFINES "PUF_N7=130") so the area sweep needs no RTL edit.

`default_nettype none

`ifndef PUF_N7
 `define PUF_N7 160
`endif
`ifndef PUF_N15
 `define PUF_N15 16
`endif
`ifndef PUF_SPI_FD
 `define PUF_SPI_FD 2
`endif
`ifndef PUF_NTERO
 `define PUF_NTERO 4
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

  wire tx, busy, dbg_div, dbg_trng, miso, rdy;
  asic_ctrl #(.CLK_HZ(CLK_HZ), .BAUD(BAUD), .N7(`PUF_N7), .N15(`PUF_N15), .CW(28),
              .FD(`PUF_SPI_FD), .NTERO(`PUF_NTERO)) u_ctrl (
    .clk(clk), .rst_n(rst_ns), .uart_rx(ui_in[3]), .uart_tx(tx),
    .spi_sck(uio_in[3]), .spi_cs_n(uio_in[0]), .spi_mosi(uio_in[1]), .spi_miso(miso), .spi_rdy(rdy),
    .busy(busy), .dbg_div(dbg_div), .dbg_trng(dbg_trng));

  assign uo_out  = {3'b000, tx, rdy, dbg_trng, dbg_div, busy};
  assign uio_out = {5'b00000, miso, 2'b00};
  assign uio_oe  = 8'b0000_0100;

  wire _unused = &{ena, ui_in[7:4], ui_in[2:0], uio_in[7:4], uio_in[2], 1'b0};
endmodule

`default_nettype wire
