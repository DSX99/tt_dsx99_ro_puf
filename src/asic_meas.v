// Ring measurement sequencer of the ASIC readout chip, system clock domain.
//
// The times are REGISTERS (asic_ctrl, SETUP command), not build parameters: the ring start-up /
// settling on silicon is unknown, so first silicon sweeps them.
//   t_set   clocks with every ring stopped and both counters cleared
//   t_warm  clocks with the selected ring running before counting starts (settling)
//   t_drain clocks between "counter disabled" and reading it (enable synchroniser + ripple settle;
//           must cover 2 ring periods + ~10 ns)
// Window W = 2^(wlog + WLOG_BASE) clocks.
//
// mode 0 SINGLE  SET → WARM → COUNT (W) → DRAIN → LATCH: count of counter A, ring stopped.
//                One output word, then idle. As puf_meas on the FPGAs.
// mode 1 CONT    "LATCH bypassed": SET → WARM, then the ring NEVER stops. Windows of W clocks run
//                back to back on counters A / B (asic_cnt2): at every window end ph flips, the idle
//                counter is drained, read and cleared while the other counts. One word per window
//                while the output is free; a window that can't be sent is dropped, and the next word
//                carries bit 31 = 1 ("not adjacent to the previous word"). Constraint:
//                t_drain + 4 < W. Runs until `stop`. For jitter accumulation (σ² of counts vs W
//                with an undisturbed ring phase), i.e. RO-TRNG characterisation on the PUF rings.
// mode 2 TRNG    SET → WARM, then the ring runs free; its tap, synchronised into the clock domain
//                (2 FFs), is sampled every 2^wlog clocks. 32 samples per word, MSB first = oldest.
//                Sampling pauses while a full word waits for the output (stall pulses once per
//                such word: the sample stream has a gap there). Runs until `stop`.
//                Counter A runs along (dbg_div shows the ring frequency).
// Output: out_valid (combinational, only while out_ready) with out_word; the controller takes the
// word in that clock. Count words are {flag, 0…, count[CW-1:0]}.
// mode / sel / cfg / wlog are NOT latched here: the controller holds them for the whole measurement.

`default_nettype none

module asic_meas #(
  parameter N7        = 160,
  parameter N15       = 16,
  parameter CW        = 28,      // ≤ 30
  parameter WLOG_BASE = 8,       // wlog = 0 → 256 clocks
  parameter DIVB      = 7        // dbg_div = counter bit DIVB: ring frequency / 2^(DIVB+1)
) (
  input  wire        clk,
  input  wire        rst_n,

  input  wire        start,
  input  wire [1:0]  mode,
  input  wire        stop,       // level; CONT / TRNG end at the next clock
  input  wire [7:0]  sel,
  input  wire [14:0] cfg,
  input  wire [3:0]  wlog,

  input  wire [7:0]  t_set,
  input  wire [15:0] t_warm,
  input  wire [7:0]  t_drain,

  input  wire        out_ready,
  output wire        out_valid,
  output wire [31:0] out_word,
  output wire        busy,
  output wire        stall,

  output wire        dbg_div,    // ring-domain divided clock, for a scope
  output wire        dbg_trng    // synchronised tap (the TRNG sample stream)
);
  localparam M_CONT = 2'd1, M_TRNG = 2'd2;     // 0 = SINGLE
  localparam S_IDLE = 3'd0, S_SET = 3'd1, S_WARM = 3'd2, S_RUN = 3'd3, S_DRAIN = 3'd4,
             S_EMIT = 3'd5, S_TRNG = 3'd6;
  localparam TW = WLOG_BASE + 16;

  reg [2:0]    st;
  wire [1:0]   mode_q = mode;
  wire [3:0]   wlog_q = wlog;
  reg [TW-1:0] tmr;
  reg [7:0]    dt;
  reg          dpend;
  reg          run, cnt_en, ph, clr_all, clr_pa, clr_pb, skipped;
  reg [15:0]   stmr;
  reg [31:0]   sh;          // data only: no reset
  reg [4:0]    nb;
  reg          full, stl_seen;
  reg [1:0]    ts;

  wire          ring_clk;
  wire [CW-1:0] cnt_a, cnt_b;
  wire [TW-1:0] wlen = {{(TW-1){1'b0}}, 1'b1} << (wlog_q + WLOG_BASE);

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      st <= S_IDLE;
      tmr <= {TW{1'b0}}; dt <= 8'd0; dpend <= 1'b0;
      run <= 1'b0; cnt_en <= 1'b0; ph <= 1'b0; clr_all <= 1'b1; clr_pa <= 1'b0; clr_pb <= 1'b0;
      skipped <= 1'b0; stmr <= 16'd0; nb <= 5'd0; full <= 1'b0; ts <= 2'b11;
      stl_seen <= 1'b0;
    end else begin
      clr_pa <= 1'b0;
      clr_pb <= 1'b0;
      ts <= {ts[0], ring_clk};
      if (stall) stl_seen <= 1'b1;
      if (tmr != {TW{1'b0}}) tmr <= tmr - 1'b1;
      case (st)
        S_IDLE: if (start) begin
          clr_all <= 1'b1; run <= 1'b0; cnt_en <= 1'b0; ph <= 1'b0;
          skipped <= 1'b0; dpend <= 1'b0; nb <= 5'd0; full <= 1'b0; stmr <= 16'd0;
          tmr <= {{(TW-8){1'b0}}, t_set};
          st <= S_SET;
        end
        S_SET: if (tmr == {TW{1'b0}}) begin
          clr_all <= 1'b0;
          run     <= 1'b1;
          tmr     <= {{(TW-16){1'b0}}, t_warm};
          st      <= S_WARM;
        end
        S_WARM: if (tmr == {TW{1'b0}}) begin
          cnt_en <= 1'b1;
          if (mode_q == M_TRNG) st <= S_TRNG;
          else begin
            tmr <= wlen;
            st  <= S_RUN;
          end
        end
        // window = exactly W clocks of cnt_en high (single) / between two ph flips (CONT)
        S_RUN: if (mode_q != M_CONT) begin
          if (tmr == {{(TW-1){1'b0}}, 1'b1}) begin
            cnt_en <= 1'b0;
            dt     <= t_drain;
            st     <= S_DRAIN;
          end
        end else if (stop) begin
          cnt_en <= 1'b0;
          run    <= 1'b0;
          st     <= S_IDLE;
        end else begin
          if (tmr == {{(TW-1){1'b0}}, 1'b1}) begin
            ph    <= ~ph;
            tmr   <= wlen;
            dt    <= t_drain;
            dpend <= 1'b1;
          end else if (dpend) begin
            if (dt != 8'd0) dt <= dt - 1'b1;
            else begin                       // idle counter = the one ph does NOT select
              dpend <= 1'b0;
              if (out_ready)                 // out_valid (cont_emit)
                skipped   <= 1'b0;
              else
                skipped   <= 1'b1;
              if (ph) clr_pa <= 1'b1; else clr_pb <= 1'b1;
            end
          end
        end
        S_DRAIN: if (dt != 8'd0) dt <= dt - 1'b1;
        else begin                           // LATCH: ring off, count static until the next start
          run      <= 1'b0;
          st       <= S_EMIT;
        end
        S_EMIT: if (out_ready) st <= S_IDLE; // out_valid
        S_TRNG: if (stop) begin
          cnt_en <= 1'b0;
          run    <= 1'b0;
          st     <= S_IDLE;
        end else if (full) begin
          if (out_ready) begin               // out_valid
            full      <= 1'b0;
            stl_seen  <= 1'b0;
          end
        end else if (stmr == 16'd0) begin
          nb   <= nb + 1'b1;
          full <= (nb == 5'd31);
          stmr <= (16'd1 << wlog_q) - 1'b1;
        end else
          stmr <= stmr - 1'b1;
        default: st <= S_IDLE;
      endcase
    end
  end

  // TRNG sample shift register (data, no reset); same condition as the nb / full update above
  always @(posedge clk)
    if (st == S_TRNG && !stop && !full && stmr == 16'd0) sh <= {sh[30:0], ts[1]};

  // output word: CONT window end, SINGLE latch, or a full TRNG word
  wire cont_emit = (st == S_RUN) && (mode_q == M_CONT) && !stop &&
                   (tmr != {{(TW-1){1'b0}}, 1'b1}) && dpend && (dt == 8'd0);
  assign out_valid = out_ready && (cont_emit || st == S_EMIT || (st == S_TRNG && !stop && full));
  assign out_word  = (st == S_TRNG) ? sh :
                     (st == S_EMIT) ? {{(32-CW){1'b0}}, cnt_a} :
                                      {skipped, {(31-CW){1'b0}}, ph ? cnt_a : cnt_b};

  assign busy     = (st != S_IDLE);
  assign stall    = (st == S_TRNG) && full && !out_ready && !stl_seen;
  assign dbg_div  = cnt_a[DIVB] ^ cnt_b[DIVB];
  assign dbg_trng = ts[1];

  asic_ring_array #(.N7(N7), .N15(N15)) u_arr (
    .sel(sel), .run(run), .cfg(cfg), .ring_clk(ring_clk));

  asic_cnt2 #(.CW(CW)) u_cnt (
    .ring_clk(ring_clk), .rst_s(clr_all), .en_sys(cnt_en), .ph_sys(ph),
    .clr_a(clr_all | clr_pa), .clr_b(clr_all | clr_pb), .cnt_a(cnt_a), .cnt_b(cnt_b));
endmodule

`default_nettype wire
