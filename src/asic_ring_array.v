// Ring array of the ASIC readout chip: N7 rings of 7 elements (index 0 … N7-1, the main Loop-PUF
// array, as on the FPGAs) + N15 rings of 15 elements (index N7 … N7+N15-1, side bank to compare
// ring length). One ring runs at a time (en = run & sel match); the challenge bus is shared:
// 7-element rings use cfg[6:0], 15-element rings cfg[14:0].
// Stopped rings park their tap at 1, so changing sel while run = 0 gives no edge on ring_clk.
// sel ≥ N7+N15 is never issued (asic_ctrl clamps it).
// Challenge bus: each group of G rings gets its own buffered copy of cfg (asic_buf_el), so every
// buffer drives ≤ G mux S pins. P&R can't do this split itself: the S pins belong to don't-touch
// ring cells, and OpenROAD won't insert a buffer in front of a don't-touch load.

`default_nettype none

module asic_ring_array #(
  parameter N7  = 160,
  parameter N15 = 16
) (
  input  wire [7:0]  sel,
  input  wire        run,
  input  wire [14:0] cfg,
  output wire        ring_clk
);
  localparam NR = N7 + N15;
  localparam G  = 8;                         // rings per challenge buffer (≤ MAX_FANOUT 10)
  localparam NG7  = (N7  + G - 1) / G;
  localparam NG15 = (N15 + G - 1) / G;
  wire [NR-1:0] taps;
  wire [7*NG7-1:0]   c7;                     // group k: c7[7k +: 7]
  wire [15*NG15-1:0] c15;                    // group k: c15[15k +: 15]

  // One buffer level: cfg[j] → NG group buffers → ≤ G rings each. The net cfg[j] → group buffers is
  // left to the P&R resizer. (A second, explicit root level was tried: it cleans that net's slew but
  // costs ~10 % wire length and routed worse at 2x2 / 130 rings, and ring count is routing-limited.)
  genvar r, k, j;
  generate
    for (k = 0; k < NG7; k = k + 1) begin : gb7
      for (j = 0; j < 7; j = j + 1) begin : gj
        asic_buf_el u_cb (.i(cfg[j]), .o(c7[7*k + j]));
      end
    end
    for (k = 0; k < NG15; k = k + 1) begin : gb15
      for (j = 0; j < 15; j = j + 1) begin : gj
        asic_buf_el u_cb (.i(cfg[j]), .o(c15[15*k + j]));
      end
    end
    for (r = 0; r < N7; r = r + 1) begin : g7
      asic_ring #(.NSTG(7), .RING_ID(r)) u_ring (
        .en(run & (sel == r)), .c(c7[7*(r/G) +: 7]), .tap(taps[r]));
    end
    for (r = 0; r < N15; r = r + 1) begin : g15
      asic_ring #(.NSTG(15), .RING_ID(N7 + r)) u_ring (
        .en(run & (sel == N7 + r)), .c(c15[15*(r/G) +: 15]), .tap(taps[N7 + r]));
    end
  endgenerate

  // padded to the full 8-bit index range (any NR lints clean); the pad is the parked level 1 and is
  // never selected (sel < NR), so synthesis folds it away
  wire [255:0] taps_p = {{(256 - NR){1'b1}}, taps};
  assign ring_clk = taps_p[sel];
endmodule

`default_nettype wire
