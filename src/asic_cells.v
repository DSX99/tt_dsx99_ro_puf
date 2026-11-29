// Technology cells of the ASIC PUF rings: the ONLY technology-specific code in rtl/asic/.
//
// asic_delay_el: one Loop-PUF element, 1 challenge bit, always inverting (no forbidden state).
// Two element styles (define PUF_ASIC_EL_MUX selects the second):
//
//   2INV (default, 3 cells, ~5 GE)            MUX (1–2 cells, ~2.7 GE on sky130)
//          ┌─ INV_a ─ A0 ┐                           ┌─ A0 ┐
//   i ─────┤             MUX2 ── o           i ──────┤     MUX2(i) ── o     S = c
//          └─ INV_b ─ A1 ┘                           └─ A1 ┘
//
//   δ of the element = delay(path a) − delay(path b).
//   2INV: the INV_a / INV_b mismatch plus the mux's A0 / A1 input asymmetry. More random mismatch per
//         element, almost twice the area.
//   MUX:  only the mux's A0 / A1 asymmetry (as the FPGA LUT, where c picks a branch of the LUT's
//         own mux tree). sky130: one inverting mux2i_1; gf180: mux2_2 + inv_1 (no mux2i assumed).
//   The systematic part of δ (layout asymmetry, same in every element) is removed by the per-element
//   mean on the host; only the random part is key material. Which style gives the larger random δ
//   relative to noise is a first-silicon question.
//   The FPGA build's 2 "pin" bits per element are dropped (only the configurable-RO experiment used
//   them; the key path never did).
// asic_gate_el:  ring enable, o = i & en. Stopped ring: o = 0, the ring parks with its tap at 1.
// asic_buf_el:   challenge-bus buffer (buf_4), one per challenge bit per group of rings
//                (asic_ring_array.v). P&R can't buffer a net whose loads are the don't-touch ring
//                cells, so the fan-out to the mux S pins is split here, in the RTL.
//
// Exactly one PDK define per build:
//   PUF_ASIC_SKY130  sky130_fd_sc_hd cells (inv_1, mux2_1 / mux2i_1, and2_1)
//   PUF_ASIC_GF180   gf180mcu_fd_sc_mcu7t5v0 cells (inv_1, mux2_2, and2_1). Cell and pin names to be
//                    checked against the liberty once the PDK is installed.
//   (none)           behavioural: lint only. Simulation replaces asic_ring with tbs/asic/asic_ring_sim.v.
// Every instance is (* keep *). P&R must also leave the ring cells alone (src/config.json
// RSZ_DONT_TOUCH_RX matches the ring nets and instances): no resizing, no buffers inside a loop.
// The challenge buffers (asic_buf_el) are NOT don't-touch: P&R may resize them and must be able to
// buffer the net that feeds them.

`default_nettype none

module asic_delay_el (
  input  wire i,
  input  wire c,
  output wire o
);
`ifdef PUF_ASIC_EL_MUX
 `ifdef PUF_ASIC_SKY130
  (* keep *) sky130_fd_sc_hd__mux2i_1 u_m (.A0(i), .A1(i), .S(c), .Y(o));
 `elsif PUF_ASIC_GF180
  wire m;
  (* keep *) gf180mcu_fd_sc_mcu7t5v0__mux2_2 u_m (.I0(i), .I1(i), .S(c), .Z(m));
  (* keep *) gf180mcu_fd_sc_mcu7t5v0__inv_1  u_i (.I(m), .ZN(o));
 `else
  wire unused_c = c;
  assign o = ~i;
 `endif
`else
  wire a, b;
 `ifdef PUF_ASIC_SKY130
  (* keep *) sky130_fd_sc_hd__inv_1  u_a (.A(i), .Y(a));
  (* keep *) sky130_fd_sc_hd__inv_1  u_b (.A(i), .Y(b));
  (* keep *) sky130_fd_sc_hd__mux2_1 u_m (.A0(a), .A1(b), .S(c), .X(o));
 `elsif PUF_ASIC_GF180
  (* keep *) gf180mcu_fd_sc_mcu7t5v0__inv_1  u_a (.I(i), .ZN(a));
  (* keep *) gf180mcu_fd_sc_mcu7t5v0__inv_1  u_b (.I(i), .ZN(b));
  (* keep *) gf180mcu_fd_sc_mcu7t5v0__mux2_2 u_m (.I0(a), .I1(b), .S(c), .Z(o));
 `else
  assign a = ~i;
  assign b = ~i;
  assign o = c ? b : a;
 `endif
`endif
endmodule

module asic_gate_el (
  input  wire i,
  input  wire en,
  output wire o
);
`ifdef PUF_ASIC_SKY130
  (* keep *) sky130_fd_sc_hd__and2_1 u_g (.A(i), .B(en), .X(o));
`elsif PUF_ASIC_GF180
  (* keep *) gf180mcu_fd_sc_mcu7t5v0__and2_1 u_g (.A1(i), .A2(en), .Z(o));
`else
  assign o = i & en;
`endif
endmodule

module asic_buf_el (
  input  wire i,
  output wire o
);
`ifdef PUF_ASIC_SKY130
  (* keep *) sky130_fd_sc_hd__buf_4 u_b (.A(i), .X(o));
`elsif PUF_ASIC_GF180
  (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_4 u_b (.I(i), .Z(o));
`else
  assign o = i;
`endif
endmodule

`default_nettype wire

// ---- TRNG loop elements (asic_loops.v). Names follow the ring elements so the same
// RSZ_DONT_TOUCH_RX pattern covers them: instance u_m / u_a / u_b, internal nets a / b. ----
//
// asic_inv_el:  plain inverter stage (inv_1) of the TRNG ring oscillators.
// asic_dly_el:  non-inverting delay stage (buf_1): the ES-TRNG tapped delay line.
// asic_skip_el: non-inverting, selectable length: c = 0 → i straight through the mux, c = 1 → two
//               inverters first (+2 inverter delays). MRO feedback switch, TERO coarse tuning.
// asic_nand_el: o = ~(i & en). TERO branch head (en = CTR).

`default_nettype none

module asic_inv_el (
  input  wire i,
  output wire o
);
`ifdef PUF_ASIC_SKY130
  (* keep *) sky130_fd_sc_hd__inv_1 u_m (.A(i), .Y(o));
`elsif PUF_ASIC_GF180
  (* keep *) gf180mcu_fd_sc_mcu7t5v0__inv_1 u_m (.I(i), .ZN(o));
`else
  assign o = ~i;
`endif
endmodule

module asic_dly_el (
  input  wire i,
  output wire o
);
`ifdef PUF_ASIC_SKY130
  (* keep *) sky130_fd_sc_hd__buf_1 u_m (.A(i), .X(o));
`elsif PUF_ASIC_GF180
  (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_1 u_m (.I(i), .Z(o));
`else
  assign o = i;
`endif
endmodule

module asic_skip_el (
  input  wire i,
  input  wire c,
  output wire o
);
  wire a, b;
`ifdef PUF_ASIC_SKY130
  (* keep *) sky130_fd_sc_hd__inv_1  u_a (.A(i), .Y(a));
  (* keep *) sky130_fd_sc_hd__inv_1  u_b (.A(a), .Y(b));
  (* keep *) sky130_fd_sc_hd__mux2_1 u_m (.A0(i), .A1(b), .S(c), .X(o));
`elsif PUF_ASIC_GF180
  (* keep *) gf180mcu_fd_sc_mcu7t5v0__inv_1  u_a (.I(i), .ZN(a));
  (* keep *) gf180mcu_fd_sc_mcu7t5v0__inv_1  u_b (.I(a), .ZN(b));
  (* keep *) gf180mcu_fd_sc_mcu7t5v0__mux2_2 u_m (.I0(i), .I1(b), .S(c), .Z(o));
`else
  assign a = ~i;
  assign b = ~a;
  assign o = c ? b : i;
`endif
endmodule

module asic_nand_el (
  input  wire i,
  input  wire en,
  output wire o
);
`ifdef PUF_ASIC_SKY130
  (* keep *) sky130_fd_sc_hd__nand2_1 u_g (.A(i), .B(en), .Y(o));
`elsif PUF_ASIC_GF180
  (* keep *) gf180mcu_fd_sc_mcu7t5v0__nand2_1 u_g (.A1(i), .A2(en), .ZN(o));
`else
  assign o = ~(i & en);
`endif
endmodule

`default_nettype wire
