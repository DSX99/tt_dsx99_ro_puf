`timescale 1ns/1ps
// Simulatable stand-ins for rtl/asic/asic_loops.v (compile INSTEAD of it). Same modules and ports.
// Not a noise model: the jitter / TERO counts are pseudo-random only so that the samples toggle and
// the bench can check framing, packing and sequencing. Stopped loops park their tap at 1 (as the
// real ones) and schedule no events; X on an enable shows up as X on the tap.

module asic_ro_loop #(
  parameter NSTG = 31
) (
  input  wire en,
  output reg  tap
);
  real hp;
  initial tap = 1'bx;
  always begin
    if (en === 1'b1) begin
      hp = 0.05 * NSTG * (1.0 + 0.002 * ({$random} % 100));
      #(hp);
      if (en === 1'b1) tap = ~tap;
    end else begin
      tap = (en === 1'b0) ? 1'b1 : 1'bx;
      @(en);
    end
  end
endmodule

module asic_mro_loop #(
  parameter NSTG = 31
) (
  input  wire en,
  input  wire s,
  output reg  tap
);
  real hp;
  initial tap = 1'bx;
  always begin
    if (en === 1'b1) begin
      hp = (0.05 * NSTG + (s ? 0.1 : 0.0)) * (1.0 + 0.002 * ({$random} % 100));
      #(hp);
      if (en === 1'b1) tap = ~tap;
    end else begin
      tap = (en === 1'b0) ? 1'b1 : 1'bx;
      @(en);
    end
  end
endmodule

module asic_es_loop #(
  parameter NSTG = 31,
  parameter ND   = 8
) (
  input  wire          en,
  output wire [ND-1:0] taps
);
  wire r;
  asic_ro_loop #(.NSTG(NSTG)) u_ro (.en(en), .tap(r));
  genvar j;
  generate
    for (j = 0; j < ND; j = j + 1) begin : g_dl
      assign #(0.08 * j) taps[j] = r;
    end
  endgenerate
endmodule

module asic_tero_loop #(
  parameter NF = 4,
  parameter NC = 2
) (
  input  wire                 ctr,
  input  wire [2*(NF+NC)-1:0] c,
  output reg                  tap
);
  integer n, i;
  real hp;
  initial tap = 1'b1;
  always @(ctr) begin
    if (ctr === 1'b1) begin
      n  = 10 + (c % 16) + ({$random} % 40);
      hp = 0.3 + 0.05 * (NF + NC);
      for (i = 0; i < n && ctr === 1'b1; i = i + 1) begin
        #(hp) tap = 1'b0;
        #(hp) tap = 1'b1;
      end
      #(hp);
      if (ctr === 1'b1) tap = {$random} % 2;
      else              tap = 1'b1;
    end else
      tap = (ctr === 1'b0) ? 1'b1 : 1'bx;
  end
endmodule
