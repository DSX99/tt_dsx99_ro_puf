// Raw TRNG sources of the ASIC readout chip and their sampling, system clock domain (op TSRC).
// No processing on chip: what the sources produce goes to the host as is (debiasing, health
// tests, conditioning are host-side). Loops: asic_loops.v.
//
// src  source                 sample                               per 32-bit word
//  0   MRO                    1 bit: synchronised tap, every 2^wlog clocks    32
//  1   ES (edge sampling)     ES_ND-bit snapshot of RO1's delay line            4 (8-bit)
//  2…  TERO 0 … NTERO-1       {timeout, count[14:0]} per attempt                2 (16-bit)
//  (src ≥ 2 + NTERO → MRO)
// Samples are shifted in MSB first: the oldest sample sits in the high bits of the word.
//
// src / cfg / wlog / t_* are NOT latched here: the controller holds them for the whole command.
// cfg (15 bits)
//  MRO   [1:0] mux control: 0 = static, cfg[2] (plain ring, short / long path);
//              1/2/3 = control ring of MRO_C1 / MRO_C2 / MRO_C3 inverters
//  ES    [0]   free-running (1) or restarted (0) rings between samples
//        [1]   capture only a snapshot that holds an edge (taps neither all 0 nor all 1)
//  TERO  [11:0] tuning, see asic_tero_loop: [5:0] branch A, [11:6] branch B
//        (instances 0 … NTERO/2-1: 4 fine + 2 coarse stages per branch; the others: 6 fine)
//
// Timing (clocks; t_set / t_drain are the SETUP registers, t_acc a TSRC command field)
//  MRO   SET (t_set, all off) → WARM (t_acc, ring on) → sample every 2^wlog clocks, until stop
//  ES    per sample: RESET (t_set: RO2-domain capture cleared, rings off unless free-running)
//        → ACC (t_acc: rings on, jitter accumulates) → ARM: the snapshot is taken at the first
//        RO2 rising edge (with cfg[1]: the first one that holds an edge); waits up to t_drain
//        clocks for it, a missing capture gives 0
//  TERO  per attempt: ARM (t_set: ctr 0, count cleared) → RUN (t_acc: ctr 1, the loop oscillates
//        and settles) → count read, again t_drain clocks later; timeout = they differ (the
//        loop was still oscillating). ctr stays 1 until the read is done.
// Output: out_valid = a full word and out_ready (combinational, out_word = the word); the
// controller takes it in that clock. MRO keeps sampling in the cycle a
// word leaves (no gap) as long as out_ready is high when the word is full; otherwise sampling
// waits (MRO: the sample stream has a gap; ES / TERO: the next restart waits). stall pulses once
// per held word, so the controller can report how many gaps a capture has.

`default_nettype none

module asic_tsrc #(
  parameter NTERO  = 4,
  parameter MRO_N  = 31,
  parameter MRO_C1 = 11,
  parameter MRO_C2 = 23,
  parameter MRO_C3 = 47,
  parameter ES_N1  = 31,
  parameter ES_N2  = 13,
  parameter ES_ND  = 8,        // ≤ 8
  parameter TCW    = 15        // TERO count width, ≤ 15
) (
  input  wire        clk,
  input  wire        rst_n,

  input  wire        start,
  input  wire        stop,        // level; ends the run at the next clock
  input  wire [2:0]  src,
  input  wire [14:0] cfg,
  input  wire [3:0]  wlog,
  input  wire [7:0]  t_set,
  input  wire [7:0]  t_drain,
  input  wire [15:0] t_acc,

  input  wire        out_ready,
  output wire        out_valid,
  output wire [31:0] out_word,
  output wire        busy,
  output wire        stall
);
  localparam [3:0] S_IDLE = 4'd0, S_SET = 4'd1, S_WARM = 4'd2, S_MRO = 4'd3, S_ERST = 4'd4,
                   S_EACC = 4'd5, S_EARM = 4'd6, S_TARM = 4'd7, S_TREL = 4'd8, S_TRUN = 4'd9,
                   S_TDRN = 4'd10;

  reg  [3:0]  st;
  reg  [15:0] tmr;
  reg         run, ctr, tclr, es_clr, arm;
  reg  [31:0] sh;                           // data only: no reset
  reg  [4:0]  nb;
  reg         full, stl_seen;
  reg  [3:0]  c1;                           // TERO count LSBs at the end of RUN (timeout check)
  reg  [1:0]  ms, ds;

  wire [2:0]  src_q = (src < NTERO + 2) ? src : 3'd0;
  wire [11:0] cfg_q = cfg[11:0];
  wire is_mro  = (src_q == 3'd0);
  wire is_es   = (src_q == 3'd1);
  wire is_tero = (src_q >= 3'd2);
  wire [2:0] ti = src_q - 3'd2;

  // ---------------- sources ----------------
  // MRO + its control rings (only the selected control ring runs)
  wire [2:0] ctl_tap;
  wire       mro_run = run & is_mro;
  wire       mro_sl  = (cfg_q[1:0] == 2'd0) ? cfg_q[2] : ctl_tap[cfg_q[1:0] - 2'd1];
  wire       mro_s, mro_tap;
  // Control inputs of the loops (mux S pins, NAND enables) are don't-touch loads: P&R can't buffer
  // the nets in front of them, so the buffers are here (asic_buf_el), as for the PUF challenge bus.
  asic_buf_el u_msb (.i(mro_sl), .o(mro_s));
  generate
    if (1) begin : g_mro
      asic_mro_loop #(.NSTG(MRO_N)) u_ring (.en(mro_run), .s(mro_s), .tap(mro_tap));
    end
    if (1) begin : g_ctl1
      asic_ro_loop #(.NSTG(MRO_C1)) u_ring (.en(mro_run & (cfg_q[1:0] == 2'd1)), .tap(ctl_tap[0]));
    end
    if (1) begin : g_ctl2
      asic_ro_loop #(.NSTG(MRO_C2)) u_ring (.en(mro_run & (cfg_q[1:0] == 2'd2)), .tap(ctl_tap[1]));
    end
    if (1) begin : g_ctl3
      asic_ro_loop #(.NSTG(MRO_C3)) u_ring (.en(mro_run & (cfg_q[1:0] == 2'd3)), .tap(ctl_tap[2]));
    end
  endgenerate

  // ES: RO1 + delay line, sampled on RO2's rising edge
  wire [ES_ND-1:0] es_taps;
  wire             es_clk;
  wire             es_run = run & is_es;
  generate
    if (1) begin : g_es1
      asic_es_loop #(.NSTG(ES_N1), .ND(ES_ND)) u_ring (.en(es_run), .taps(es_taps));
    end
    if (1) begin : g_es2
      asic_ro_loop #(.NSTG(ES_N2)) u_ring (.en(es_run), .tap(es_clk));
    end
  endgenerate

  reg  [1:0]       arm_s;
  reg  [ES_ND-1:0] snap, res;
  reg              done;
  wire             snap_edge = (snap != {ES_ND{1'b0}}) && (snap != {ES_ND{1'b1}});
  always @(posedge es_clk or posedge es_clr)
    if (es_clr) begin
      arm_s <= 2'b00; snap <= {ES_ND{1'b0}}; res <= {ES_ND{1'b0}}; done <= 1'b0;
    end else begin
      arm_s <= {arm_s[0], arm};
      if (!done) begin
        snap <= es_taps;
        if (arm_s[1] && (!cfg_q[1] || snap_edge)) begin
          res  <= snap;
          done <= 1'b1;
        end
      end
    end

  // TERO instances, one shared ripple counter on the selected one. Tuning bus: one buffer per bit
  // (fan-out NTERO), CTR: one buffer per instance (fan-out 2).
  wire [NTERO-1:0] tero_tap;
  wire [11:0]      tcfg;
  genvar k;
  generate
    for (k = 0; k < 12; k = k + 1) begin : g_tcb
      asic_buf_el u_cb (.i(cfg_q[k]), .o(tcfg[k]));
    end
    for (k = 0; k < NTERO; k = k + 1) begin : g_tero
      wire tctr;
      asic_buf_el u_ctb (.i(ctr & (src_q == k + 2)), .o(tctr));
      if (k < NTERO / 2) begin : g_a
        asic_tero_loop #(.NF(4), .NC(2)) u_ring (.ctr(tctr), .c(tcfg), .tap(tero_tap[k]));
      end else begin : g_b
        asic_tero_loop #(.NF(6), .NC(0)) u_ring (.ctr(tctr), .c(tcfg), .tap(tero_tap[k]));
      end
    end
  endgenerate
  wire [7:0] tero_tap_p = {{(8 - NTERO){1'b1}}, tero_tap};
  wire           tero_clk = is_tero ? tero_tap_p[ti] : 1'b1;
  wire [TCW-1:0] tcnt;
  asic_ripple #(.CW(TCW)) u_tcnt (.clk(tero_clk), .en(1'b1), .clr(tclr), .q(tcnt));

  // ---------------- sequencer + packer ----------------
  wire can_push = !full || out_ready;
  wire [5:0] nb_base = full ? 6'd0 : {1'b0, nb};
  wire [7:0] es_smp  = {{(8 - ES_ND){1'b0}}, res};
  wire [15:0] te_smp = {(c1 != tcnt[3:0]), {(15 - TCW){1'b0}}, tcnt};

  assign out_valid = full && out_ready;
  assign out_word  = sh;
  assign stall     = full && !out_ready && !stl_seen && (st != S_IDLE);

  // a push of w bits (MSB first): the sample goes into sh (block below), push() counts it; in the
  // clock a word leaves (out_valid) the push starts the next word
  task push(input [5:0] w);
    reg [5:0] n;
    begin
      n = nb_base + w;
      nb   <= n[4:0];
      full <= (n == 6'd32);
    end
  endtask

  always @(posedge clk)
    if (st == S_MRO && can_push && tmr == 16'd0) sh <= {sh[30:0], ms[1]};
    else if (st == S_EARM && can_push && (ds[1] || tmr == 16'd0)) sh <= {sh[23:0], es_smp};
    else if (st == S_TDRN && can_push && tmr == 16'd0) sh <= {sh[15:0], te_smp};

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      st <= S_IDLE; tmr <= 16'd0;
      run <= 1'b0; ctr <= 1'b0; tclr <= 1'b1; es_clr <= 1'b1; arm <= 1'b0;
      nb <= 5'd0; full <= 1'b0; stl_seen <= 1'b0; c1 <= 4'd0; ms <= 2'b11; ds <= 2'b00;
    end else begin
      ms <= {ms[0], mro_tap};
      ds <= {ds[0], done};
      if (tmr != 16'd0) tmr <= tmr - 1'b1;
      if (stall) stl_seen <= 1'b1;
      if (out_valid) begin
        full     <= 1'b0;
        nb       <= 5'd0;
        stl_seen <= 1'b0;
      end

      case (st)
        S_IDLE: if (start) begin
          run <= 1'b0; ctr <= 1'b0; tclr <= 1'b1; es_clr <= 1'b1; arm <= 1'b0;
          nb <= 5'd0; full <= 1'b0; stl_seen <= 1'b0;
          tmr <= {8'd0, t_set};
          st  <= S_SET;
        end
        S_SET: if (tmr == 16'd0) begin
          if (is_mro) begin
            run <= 1'b1; tmr <= t_acc; st <= S_WARM;
          end else if (is_es) begin
            run <= 1'b1; es_clr <= 1'b0; tmr <= t_acc; st <= S_EACC;
          end else begin
            tclr <= 1'b0; st <= S_TREL;
          end
        end
        S_WARM: if (tmr == 16'd0) st <= S_MRO;
        // tmr = clocks to the next sample
        S_MRO: if (can_push && tmr == 16'd0) begin
          push(6'd1);
          tmr <= (16'd1 << wlog) - 1'b1;
        end
        S_ERST: if (tmr == 16'd0) begin
          es_clr <= 1'b0; run <= 1'b1; tmr <= t_acc; st <= S_EACC;
        end
        S_EACC: if (tmr == 16'd0) begin
          arm <= 1'b1; tmr <= {8'd0, t_drain}; st <= S_EARM;
        end
        S_EARM: if (can_push && (ds[1] || tmr == 16'd0)) begin
          push(6'd8);
          arm <= 1'b0;
          es_clr <= 1'b1; run <= cfg_q[0]; tmr <= {8'd0, t_set}; st <= S_ERST;
        end
        S_TARM: if (tmr == 16'd0) begin
          tclr <= 1'b0; st <= S_TREL;
        end
        S_TREL: begin
          ctr <= 1'b1; tmr <= t_acc; st <= S_TRUN;
        end
        S_TRUN: if (tmr == 16'd0) begin
          c1 <= tcnt[3:0]; tmr <= {8'd0, t_drain}; st <= S_TDRN;
        end
        S_TDRN: if (can_push && tmr == 16'd0) begin
          push(6'd16);
          ctr <= 1'b0; tclr <= 1'b1; tmr <= {8'd0, t_set}; st <= S_TARM;
        end
        default: st <= S_IDLE;
      endcase

      if (stop && st != S_IDLE) begin
        run <= 1'b0; ctr <= 1'b0; tclr <= 1'b1; es_clr <= 1'b1; arm <= 1'b0;
        full <= 1'b0; nb <= 5'd0;
        st <= S_IDLE;
      end
    end
  end

  assign busy = (st != S_IDLE);

  wire _unused = &{cfg[14:12], 1'b0};
endmodule

`default_nettype wire
