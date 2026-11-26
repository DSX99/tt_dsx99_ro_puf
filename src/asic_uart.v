// Minimal 8N1 UART, DIV = clock / baud (50 MHz / 115200 → 434). RX: 2-FF synchroniser, start bit
// checked at mid-bit, data sampled mid-bit, byte dropped on a bad stop bit. TX: one byte at a time,
// tx_ready while idle.

`default_nettype none

module asic_uart #(
  parameter DIV = 434
) (
  input  wire       clk,
  input  wire       rst_n,
  input  wire       rx,
  output reg  [7:0] rx_byte,
  output reg        rx_valid,
  input  wire       tx_start,
  input  wire [7:0] tx_byte,
  output wire       tx_ready,
  output reg        tx
);
  localparam DW = $clog2(DIV + 1);
  localparam [DW-1:0] DIVM1 = DIV - 1;
  localparam [DW-1:0] HALF  = DIV / 2;

  reg [1:0]    rs;
  reg          rbusy;
  reg [DW-1:0] rc;
  reg [3:0]    rbit;
  reg [7:0]    rsh;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rs <= 2'b11; rbusy <= 1'b0; rc <= {DW{1'b0}}; rbit <= 4'd0; rsh <= 8'd0;
      rx_byte <= 8'd0; rx_valid <= 1'b0;
    end else begin
      rs       <= {rs[0], rx};
      rx_valid <= 1'b0;
      if (!rbusy) begin
        if (!rs[1]) begin
          rbusy <= 1'b1;
          rc    <= HALF;
          rbit  <= 4'd0;
        end
      end else if (rc != {DW{1'b0}})
        rc <= rc - 1'b1;
      else begin
        rc <= DIVM1;
        if (rbit == 4'd0) begin                 // middle of the start bit
          if (rs[1]) rbusy <= 1'b0;            // glitch, not a start bit
          else       rbit  <= 4'd1;
        end else if (rbit <= 4'd8) begin
          rsh  <= {rs[1], rsh[7:1]};
          rbit <= rbit + 1'b1;
        end else begin                          // middle of the stop bit
          rbusy <= 1'b0;
          if (rs[1]) begin
            rx_byte  <= rsh;
            rx_valid <= 1'b1;
          end
        end
      end
    end
  end

  reg [8:0]    tsh;
  reg [3:0]    tn;
  reg [DW-1:0] tc;
  assign tx_ready = (tn == 4'd0);

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      tx <= 1'b1; tsh <= 9'h1FF; tn <= 4'd0; tc <= {DW{1'b0}};
    end else if (tn == 4'd0) begin
      if (tx_start) begin
        tx  <= 1'b0;                            // start bit
        tsh <= {1'b1, tx_byte};
        tn  <= 4'd10;
        tc  <= DIVM1;
      end
    end else if (tc != {DW{1'b0}})
      tc <= tc - 1'b1;
    else begin
      tn <= tn - 1'b1;
      if (tn != 4'd1) begin                     // data bits, then the stop bit
        tx  <= tsh[0];
        tsh <= {1'b1, tsh[8:1]};
        tc  <= DIVM1;
      end
    end
  end
endmodule

`default_nettype wire
