// Edge counters in the ring's own clock domain (ASIC).
//
// asic_ripple: ripple counter. Stage 0 toggles on the ring clock (when en), stage k on the falling
//   edge of stage k-1. The only fast path is one flip-flop + its enable mux, so it keeps up with any
//   ring this array can make (no carry chain as in a synchronous cnt + 1). The value is wrong only
//   while it ripples (CW × clk→Q ≈ 10 ns), and the system domain reads it only after a drain period
//   with en low (asic_meas), when it is static.
// asic_cnt2: two ripple counters, A and B, for back-to-back windows without stopping the ring
//   ("continuous" mode). en and ph (which counter counts) are synchronised into the ring domain
//   with 2 flip-flops each; every ring edge increments exactly one counter, so consecutive windows
//   are contiguous. Single measurements use A only (ph = 0).
//   rst_s clears the synchronisers (only while the ring is stopped). clr_a / clr_b clear a counter
//   asynchronously; asic_meas asserts them only while that counter is disabled in the ring domain.

`default_nettype none

module asic_ripple #(
  parameter CW = 28
) (
  input  wire          clk,       // ring clock
  input  wire          en,        // ring domain
  input  wire          clr,       // async, active high
  output wire [CW-1:0] q
);
  reg b0;
  always @(posedge clk or posedge clr)
    if (clr)     b0 <= 1'b0;
    else if (en) b0 <= ~b0;
  assign q[0] = b0;

  genvar k;
  generate
    for (k = 1; k < CW; k = k + 1) begin : g_st
      reg b;
      always @(negedge q[k-1] or posedge clr)
        if (clr) b <= 1'b0;
        else     b <= ~b;
      assign q[k] = b;
    end
  endgenerate
endmodule

module asic_cnt2 #(
  parameter CW = 28
) (
  input  wire          ring_clk,
  input  wire          rst_s,     // async, system domain: clears the ring-domain synchronisers
  input  wire          en_sys,
  input  wire          ph_sys,    // 0: A counts, 1: B counts
  input  wire          clr_a,
  input  wire          clr_b,
  output wire [CW-1:0] cnt_a,
  output wire [CW-1:0] cnt_b
);
  reg [1:0] en_s, ph_s;
  always @(posedge ring_clk or posedge rst_s)
    if (rst_s) begin
      en_s <= 2'b00;
      ph_s <= 2'b00;
    end else begin
      en_s <= {en_s[0], en_sys};
      ph_s <= {ph_s[0], ph_sys};
    end

  asic_ripple #(.CW(CW)) u_a (.clk(ring_clk), .en(en_s[1] & ~ph_s[1]), .clr(clr_a), .q(cnt_a));
  asic_ripple #(.CW(CW)) u_b (.clk(ring_clk), .en(en_s[1] &  ph_s[1]), .clr(clr_b), .q(cnt_b));
endmodule

`default_nettype wire
