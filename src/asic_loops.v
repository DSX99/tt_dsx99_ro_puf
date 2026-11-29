// Free-running loops of the raw TRNG sources (asic_tsrc.v). Like asic_ring.v these are
// combinational loops by design: excluded from STA, never simulated as they are
// (tbs/asic/asic_loops_sim.v replaces this file). Every loop is instantiated as `u_ring` and
// uses only the element wrappers in asic_cells.v (nets n*, blocks g_el*, instances u_gate* /
// u_el.u_*), so the ring pattern in src/config.json RSZ_DONT_TOUCH_RX also covers these loops:
// no resizing, no buffers inside a loop.
//
// asic_ro_loop   plain RO: AND gate (en) + NSTG inverters, NSTG odd. Stopped: tap parks at 1.
// asic_mro_loop  multiplexed RO: AND gate + NSTG inverters + one skip stage in the loop
//                (s = 0 direct, s = 1 two inverters more). s comes from a control ring, so the
//                loop length switches at that ring's rate.
// asic_es_loop   ES-TRNG RO1: plain RO with a tapped delay line on its output,
//                taps[0] = ring output, taps[k] = after k buf_1 stages.
// asic_tero_loop TERO: two branches, each a NAND (ctr) + NF inverting 2INV elements (fine tuning:
//                one challenge bit each, mismatch-sized steps) + NC skip stages (coarse tuning:
//                +2 inverter delays each), cross-coupled. ctr = 0: both NANDs high, static.
//                ctr 0 → 1: the loop oscillates for a random number of periods, then settles
//                into one of its two stable states. NF even, so the loop is non-inverting.
//                c[NF+NC-1:0] tunes branch A, c[2(NF+NC)-1:NF+NC] branch B.

`default_nettype none

module asic_ro_loop #(
  parameter NSTG = 31
) (
  input  wire en,
  output wire tap
);
  /* verilator lint_off UNOPTFLAT */
  (* keep *) wire [NSTG:0] n;
  /* verilator lint_on UNOPTFLAT */
  asic_gate_el u_gate (.i(n[NSTG]), .en(en), .o(n[0]));
  genvar j;
  generate
    for (j = 0; j < NSTG; j = j + 1) begin : g_el
      asic_inv_el u_el (.i(n[j]), .o(n[j+1]));
    end
  endgenerate
  assign tap = n[NSTG];
endmodule

module asic_mro_loop #(
  parameter NSTG = 31
) (
  input  wire en,
  input  wire s,
  output wire tap
);
  /* verilator lint_off UNOPTFLAT */
  (* keep *) wire [NSTG+1:0] n;
  /* verilator lint_on UNOPTFLAT */
  asic_gate_el u_gate (.i(n[NSTG+1]), .en(en), .o(n[0]));
  genvar j;
  generate
    for (j = 0; j < NSTG; j = j + 1) begin : g_el
      asic_inv_el u_el (.i(n[j]), .o(n[j+1]));
    end
    if (1) begin : g_el_sw
      asic_skip_el u_el (.i(n[NSTG]), .c(s), .o(n[NSTG+1]));
    end
  endgenerate
  assign tap = n[NSTG+1];
endmodule

module asic_es_loop #(
  parameter NSTG = 31,
  parameter ND   = 8
) (
  input  wire          en,
  output wire [ND-1:0] taps
);
  /* verilator lint_off UNOPTFLAT */
  (* keep *) wire [NSTG:0] n;
  /* verilator lint_on UNOPTFLAT */
  (* keep *) wire [ND-1:0] nd;
  asic_gate_el u_gate (.i(n[NSTG]), .en(en), .o(n[0]));
  genvar j;
  generate
    for (j = 0; j < NSTG; j = j + 1) begin : g_el
      asic_inv_el u_el (.i(n[j]), .o(n[j+1]));
    end
    assign nd[0] = n[NSTG];
    for (j = 1; j < ND; j = j + 1) begin : g_el_dl
      asic_dly_el u_el (.i(nd[j-1]), .o(nd[j]));
    end
  endgenerate
  assign taps = nd;
endmodule

module asic_tero_loop #(
  parameter NF = 4,
  parameter NC = 2
) (
  input  wire                 ctr,
  input  wire [2*(NF+NC)-1:0] c,
  output wire                 tap
);
  localparam NB = NF + NC;
  /* verilator lint_off UNOPTFLAT */
  (* keep *) wire [NB:0] na, nb;
  /* verilator lint_on UNOPTFLAT */
  asic_nand_el u_gate_a (.i(nb[NB]), .en(ctr), .o(na[0]));
  asic_nand_el u_gate_b (.i(na[NB]), .en(ctr), .o(nb[0]));
  genvar j;
  generate
    for (j = 0; j < NF; j = j + 1) begin : g_el_fa
      asic_delay_el u_el (.i(na[j]), .c(c[j]), .o(na[j+1]));
    end
    for (j = 0; j < NF; j = j + 1) begin : g_el_fb
      asic_delay_el u_el (.i(nb[j]), .c(c[NB + j]), .o(nb[j+1]));
    end
    for (j = NF; j < NB; j = j + 1) begin : g_el_ca
      asic_skip_el u_el (.i(na[j]), .c(c[j]), .o(na[j+1]));
    end
    for (j = NF; j < NB; j = j + 1) begin : g_el_cb
      asic_skip_el u_el (.i(nb[j]), .c(c[NB + j]), .o(nb[j+1]));
    end
  endgenerate
  assign tap = na[NB];
endmodule

`default_nettype wire
