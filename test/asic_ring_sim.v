`timescale 1ns/1ps
// Simulatable stand-in for rtl/asic/asic_ring.v (compile INSTEAD of it, and without asic_cells.v).
// Same ports. Half period = asic_ring_hp(RING_ID, c, NSTG) (asic_ring_hp.vh, shared with the
// bench), so counts can be checked exactly. en = 0 parks the tap at 1, as the real ring does; a
// stopped ring schedules no events (176 rings would otherwise dominate the simulation time).
// The tap is X until en is known, and X while en is X: an X enable shows up on ring_clk.

module asic_ring #(
  parameter NSTG    = 7,
  parameter RING_ID = 0
) (
  input  wire            en,
  input  wire [NSTG-1:0] c,
  output reg             tap
);
`include "asic_ring_hp.vh"
  initial tap = 1'bx;
  always begin
    if (en === 1'b1) begin
      #(asic_ring_hp(RING_ID, {{(15-NSTG){1'b0}}, c}, NSTG));
      if (en === 1'b1) tap = ~tap;
    end else begin
      tap = (en === 1'b0) ? 1'b1 : 1'bx;
      @(en);
    end
  end
endmodule
