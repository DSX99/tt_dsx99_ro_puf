// One Loop-PUF ring: enable gate + NSTG inverting elements (asic_cells.v), closed into a loop.
//
//   n[NSTG] ──► gate(en) ──► el[0] ──► el[1] ── … ──► el[NSTG-1] ──► n[NSTG] = tap
//
// NSTG odd (7 or 15 here). c[j] = challenge bit of element j. A combinational loop by design:
// excluded from STA, never simulated as is (tbs/asic/asic_ring_sim.v replaces this module).

`default_nettype none

module asic_ring #(
  parameter NSTG    = 7,
  /* verilator lint_off UNUSEDPARAM */
  parameter RING_ID = 0          // unused in hardware; the simulation model uses it
  /* verilator lint_on UNUSEDPARAM */
) (
  input  wire            en,
  input  wire [NSTG-1:0] c,
  output wire            tap
);
  /* verilator lint_off UNOPTFLAT */
  (* keep *) wire [NSTG:0] n;
  /* verilator lint_on UNOPTFLAT */

  asic_gate_el u_gate (.i(n[NSTG]), .en(en), .o(n[0]));

  genvar j;
  generate
    for (j = 0; j < NSTG; j = j + 1) begin : g_el
      asic_delay_el u_el (.i(n[j]), .c(c[j]), .o(n[j+1]));
    end
  endgenerate

  assign tap = n[NSTG];
endmodule

`default_nettype wire
