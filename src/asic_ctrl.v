// Command controller of the ASIC readout chip: command bytes in over UART or SPI, measurements
// (asic_meas: PUF rings; asic_tsrc: raw TRNG sources), 32-bit words out over the link the command
// came in on (UART: asic_uart, SPI: asic_spi and its word FIFO). Readout only: no key engine; extraction, masking, ECC and hashing run on the host
// (host/puf_key_model.py is bit-exact). DEBUG / CHARACTERISATION CHIP: the raw PUF response leaves
// the chip.
//
// Framing as rtl/puf_debug/puf_char_ctrl.sv (host/puf_proto.py): sync bytes A5 5A 3C C3, then a
// 16-byte little-endian command word. Only the used bits are stored.
//   [3:0]    op      0 ID, 1 SCAN, 2 ALT, 7 SETUP, 8 CONT, 9 TRNG, 10 TSRC, 15 ABORT
//   [7:4]    wlog    window 2^(wlog+8) clocks (TRNG, TSRC MRO: sample every 2^wlog clocks)
//   [15:8]   tag     echoed in header / trailer
//   [31:16]  reps    repetitions / words (0 = 1).  SETUP: t_warm
//   [39:32]  ringA   (≥ number of rings → ring 0).  SETUP: t_drain.  TSRC: source (asic_tsrc.v)
//   [47:40]  ringB                                  SETUP: t_set
//   [62:48]  cfgA    challenge, 1 bit per element: element j = cfgA[j]  (7-stage rings: [6:0])
//                    TSRC: source configuration (asic_tsrc.v)
//   [86:72]  cfgB
//   [111:96] t_acc   TSRC only: accumulation / warm-up / TERO run time, clocks
//   rest     ignored
// ID version 5 (= version 4 + SPI, TSRC, the stall word, ID word 4).
// CHANGED vs the FPGA builds (since ID version 4): cfg is 1 bit per element (no pin bits, no forbidden
// value); rings 0…N7-1 have 7 elements, N7…N7+N15-1 have 15; SENSOR is gone; new ops below.
//
// Response, 32-bit words, little-endian:
//   header   bytes A5, tag, op, 5A
//   ID       'PUF1' (0x31465550), {VERSION=5, CW, 7, N7+N15-1}, CLK_HZ, {0, 15, N15, N7},
//            {SPI FIFO depth, NTERO, ES delay-line taps, MRO stages}
//   SCAN     for rep: for ring 0 … N7+N15-1: count(ring, cfgA)        single measurements
//   ALT      for rep: count(ringA, cfgA), count(ringB, cfgB)          Loop-PUF: ringA = ringB, cfgB = ~cfgA
//   SETUP    sets t_warm = reps, t_drain = ringA, t_set = ringB; payload {t_warm, t_drain, t_set}
//   CONT     reps words of ringA / cfgA, windows back to back, ring never stopped (asic_meas mode 1);
//            bit 31 = a window was dropped before this one
//   TRNG     reps words of 32 raw samples of ringA / cfgA running free (asic_meas mode 2),
//            then the stall word
//   TSRC     reps words of raw samples of TRNG source ringA (asic_tsrc), then the stall word
//   stall    {16'h5354 "ST", number of words the link held up (saturates at 0xFFFF)}: 0 = the
//            samples are contiguous; > 0 = sampling waited that many times for the link
//   other    no payload
//   trailer  bytes E5, tag, op (| 0x80 if aborted), 5E
// Commands arriving while busy are ignored, except ABORT (stops after the current word), from either
// link. The response goes to the link the command's op byte came in on; a command waits until the
// previous response has left the chip (busy drops while its trailer is still queued). Use one link at a time:
// a UART byte arriving in the same clock as an SPI byte is dropped.
// Reset values of the times = the FPGA build's constants: t_set 8, t_warm 64, t_drain 16.

`default_nettype none

module asic_ctrl #(
  parameter CLK_HZ = 50_000_000,
  parameter BAUD   = 115_200,
  parameter N7     = 160,
  parameter N15    = 16,
  parameter CW     = 28,
  parameter FD     = 4,      // SPI response FIFO depth (words)
  parameter NTERO  = 4
) (
  input  wire clk,
  input  wire rst_n,
  input  wire uart_rx,
  output wire uart_tx,
  input  wire spi_sck,
  input  wire spi_cs_n,
  input  wire spi_mosi,
  output wire spi_miso,
  output wire spi_rdy,
  output wire busy,
  output wire dbg_div,
  output wire dbg_trng
);
  localparam NR = N7 + N15;
  localparam [3:0] OP_ID = 4'd0, OP_SCAN = 4'd1, OP_ALT = 4'd2, OP_SETUP = 4'd7, OP_CONT = 4'd8,
                   OP_TRNG = 4'd9, OP_TSRC = 4'd10, OP_ABORT = 4'd15;
  localparam [7:0]  VERSION = 8'd5;
  localparam [7:0]  CW8 = CW, NRM1 = NR - 1, N7_8 = N7, N15_8 = N15;
  localparam [7:0]  FD8 = FD, NTERO8 = NTERO, ES_ND8 = 8, MRO_N8 = 31;
  localparam [31:0] CLKW = CLK_HZ;
  localparam [3:0] C_IDLE = 4'd0, C_HDR = 4'd1, C_ID = 4'd2, C_SETW = 4'd3, C_MSTART = 4'd4,
                   C_MWAIT = 4'd5, C_SSTART = 4'd6, C_SRUN = 4'd7, C_SSTOP = 4'd8, C_TRL = 4'd9,
                   C_STAT = 4'd10;

  // ---- UART ----
  wire [7:0] u_rx_byte;
  wire       u_rx_valid, tx_ready;
  reg        tx_start;
  reg  [7:0] tx_byte;
  asic_uart #(.DIV(CLK_HZ / BAUD)) u_uart (
    .clk(clk), .rst_n(rst_n), .rx(uart_rx), .rx_byte(u_rx_byte), .rx_valid(u_rx_valid),
    .tx_start(tx_start), .tx_byte(tx_byte), .tx_ready(tx_ready), .tx(uart_tx));

  // ---- SPI ----
  wire [7:0] s_rx_byte;
  wire       s_rx_valid, s_full, s_push;
  reg  [31:0] wbuf;
  asic_spi #(.FD(FD)) u_spi (
    .clk(clk), .rst_n(rst_n), .sck(spi_sck), .cs_n(spi_cs_n), .mosi(spi_mosi), .miso(spi_miso),
    .rx_byte(s_rx_byte), .rx_valid(s_rx_valid), .push(s_push), .push_word(wbuf), .full(s_full),
    .rdy(spi_rdy), .busy(busy));

  // one byte stream into the parser; rx_spi = the byte came over SPI
  wire       rx_valid = s_rx_valid | u_rx_valid;
  wire [7:0] rx_byte  = s_rx_valid ? s_rx_byte : u_rx_byte;
  wire       rx_spi   = s_rx_valid;

  // ---- measurement ----
  reg         m_start, m_stop;
  reg  [1:0]  m_mode;
  reg  [7:0]  m_sel;
  reg  [14:0] m_cfg;
  reg  [7:0]  t_set, t_drain;
  reg  [15:0] t_warm;
  wire        m_valid, m_busy, m_stall;
  wire [31:0] m_word;
  reg         wfull;
  reg         rsp;          // response of the current command goes to SPI (else UART)
  reg         rsp_in;       // link of the pending command; becomes rsp when it starts
  wire        t_valid, t_busy, t_stall;
  wire [31:0] t_word;
  reg  [15:0] stalls;

  // ---- command fields ----
  reg [4:0]  ps;            // parser position: 0-3 sync, 4-19 command bytes
  reg        own;           // this frame loads the command registers (controller was idle at byte 0)
  reg [3:0]  op_in, op, wlog;
  reg [7:0]  tag, ra, rb;
  reg [15:0] reps;
  reg [14:0] ca, cb;
  reg [15:0] tacc;
  reg        cmd_pend, abort;

  // ---- sequencer ----
  reg [3:0]  cs;
  reg [2:0]  idx;
  reg [7:0]  ring;
  reg [15:0] rep, nw;
  reg        ab;
  reg [1:0]  sb;            // UART: next byte of wbuf

  wire        active  = (cs != C_IDLE);
  wire        is_ts   = (op == OP_TSRC);
  wire        s_valid = is_ts ? t_valid : m_valid;
  wire [31:0] s_word  = is_ts ? t_word  : m_word;
  wire [15:0] reps_m1 = (reps == 16'd0) ? 16'd0 : reps - 1'b1;
  wire        last    = (rep == reps_m1);
  wire [7:0]  sel_a   = (ra < NR) ? ra : 8'd0;
  wire [7:0]  sel_b   = (rb < NR) ? rb : 8'd0;
  wire [4:0]  bi      = ps - 5'd4;

  function [7:0] sync_byte(input [1:0] k);
    case (k)
      2'd0: sync_byte = 8'hA5;
      2'd1: sync_byte = 8'h5A;
      2'd2: sync_byte = 8'h3C;
      default: sync_byte = 8'hC3;
    endcase
  endfunction

  function [31:0] id_word(input [2:0] k);
    case (k)
      3'd0: id_word = 32'h31465550;                       // "PUF1"
      3'd1: id_word = {VERSION, CW8, 8'd7, NRM1};
      3'd2: id_word = CLKW;
      3'd3: id_word = {8'd0, 8'd15, N15_8, N7_8};         // second bank: NSTG, count, first index
      default: id_word = {FD8, NTERO8, ES_ND8, MRO_N8};   // SPI FIFO, TRNG sources
    endcase
  endfunction

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ps <= 5'd0; own <= 1'b0; op_in <= 4'd0; op <= 4'd0; wlog <= 4'd0; tag <= 8'd0;
      ra <= 8'd0; rb <= 8'd0; reps <= 16'd0; ca <= 15'd0; cb <= 15'd0; tacc <= 16'd0;
      rsp <= 1'b0; rsp_in <= 1'b0; stalls <= 16'd0;
      cmd_pend <= 1'b0; abort <= 1'b0;
      cs <= C_IDLE; idx <= 3'd0; ring <= 8'd0; rep <= 16'd0; nw <= 16'd0; ab <= 1'b0;
      wbuf <= 32'd0; wfull <= 1'b0; sb <= 2'd0; tx_start <= 1'b0; tx_byte <= 8'd0;
      m_start <= 1'b0; m_stop <= 1'b0; m_mode <= 2'd0; m_sel <= 8'd0; m_cfg <= 15'd0;
      t_set <= 8'd8; t_warm <= 16'd64; t_drain <= 8'd16;
    end else begin
      tx_start <= 1'b0;
      m_start  <= 1'b0;

      // ---- command parser ----
      if (rx_valid) begin
        if (ps < 5'd4) begin
          if (rx_byte == sync_byte(ps[1:0])) ps <= ps + 1'b1;
          else                               ps <= (rx_byte == 8'hA5) ? 5'd1 : 5'd0;
        end else begin
          if (bi == 5'd0) begin
            op_in <= rx_byte[3:0];
            own   <= !active && !cmd_pend;
            if (!active && !cmd_pend) begin
              op <= rx_byte[3:0]; wlog <= rx_byte[7:4]; rsp_in <= rx_spi;
            end
          end else if (own) begin
            case (bi)
              5'd1:  tag        <= rx_byte;
              5'd2:  reps[7:0]  <= rx_byte;
              5'd3:  reps[15:8] <= rx_byte;
              5'd4:  ra         <= rx_byte;
              5'd5:  rb         <= rx_byte;
              5'd6:  ca[7:0]    <= rx_byte;
              5'd7:  ca[14:8]   <= rx_byte[6:0];
              5'd9:  cb[7:0]    <= rx_byte;
              5'd10: cb[14:8]   <= rx_byte[6:0];
              5'd12: tacc[7:0]  <= rx_byte;
              5'd13: tacc[15:8] <= rx_byte;
              default: ;
            endcase
          end
          if (bi == 5'd15) begin
            ps <= 5'd0;
            if (own)                       cmd_pend <= 1'b1;
            else if (op_in == OP_ABORT)    abort    <= 1'b1;
          end else
            ps <= ps + 1'b1;
        end
      end

      // ---- response: wbuf → SPI FIFO (s_push), or → 4 UART bytes, LSB first (wbuf is free again
      //      once its last byte is in the UART) ----
      if (s_push) wfull <= 1'b0;
      if (wfull && !rsp && tx_ready && !tx_start) begin   // UART: the 4 bytes straight from wbuf
        tx_byte  <= wbuf[8*sb +: 8];
        tx_start <= 1'b1;
        sb       <= sb + 1'b1;
        if (sb == 2'd3) wfull <= 1'b0;
      end

      // ---- sequencer (writes wbuf only when !wfull, the serializer only clears it) ----
      case (cs)
        // the previous response's last word (wbuf) leaves on its own link first; only then may
        // rsp switch to the link of the new command
        C_IDLE: if (cmd_pend && !wfull) begin
          rsp      <= rsp_in;
          cmd_pend <= 1'b0;
          abort    <= 1'b0;
          cs       <= C_HDR;
        end
        C_HDR: if (!wfull) begin
          wbuf <= {8'h5A, 4'h0, op, tag, 8'hA5};
          wfull <= 1'b1;
          idx <= 3'd0; ring <= 8'd0; rep <= 16'd0; nw <= 16'd0; ab <= 1'b0; stalls <= 16'd0;
          case (op)
            OP_ID:            cs <= C_ID;
            OP_SETUP: begin
              t_warm <= reps; t_drain <= ra; t_set <= rb;
              cs <= C_SETW;
            end
            OP_SCAN, OP_ALT:  cs <= C_MSTART;
            OP_CONT, OP_TRNG, OP_TSRC: cs <= C_SSTART;
            default:          cs <= C_TRL;
          endcase
        end
        C_ID: if (!wfull) begin
          wbuf  <= id_word(idx);
          wfull <= 1'b1;
          idx   <= idx + 1'b1;
          if (idx == 3'd4) cs <= C_TRL;
        end
        C_SETW: if (!wfull) begin
          wbuf  <= {t_warm, t_drain, t_set};
          wfull <= 1'b1;
          cs    <= C_TRL;
        end
        C_MSTART: if (abort) cs <= C_TRL;
        else if (!wfull && !m_busy) begin
          m_start <= 1'b1;
          m_mode  <= 2'd0;
          m_sel   <= (op == OP_SCAN) ? ring : (ab ? sel_b : sel_a);
          m_cfg   <= (op == OP_ALT && ab) ? cb : ca;
          cs      <= C_MWAIT;
        end
        C_MWAIT: if (m_valid) begin
          wbuf  <= m_word;
          wfull <= 1'b1;
          cs    <= C_MSTART;
          if (op == OP_SCAN) begin
            if (ring == NRM1) begin
              ring <= 8'd0;
              if (last) cs <= C_TRL; else rep <= rep + 1'b1;
            end else
              ring <= ring + 1'b1;
          end else begin
            ab <= ~ab;
            if (ab) begin
              if (last) cs <= C_TRL; else rep <= rep + 1'b1;
            end
          end
        end
        C_SSTART: if (!m_busy && !t_busy) begin
          m_start <= 1'b1;
          m_mode  <= (op == OP_CONT) ? 2'd1 : 2'd2;
          m_sel   <= sel_a;
          m_cfg   <= ca;
          cs      <= C_SRUN;
        end
        C_SRUN: if (s_valid) begin
          wbuf  <= s_word;
          wfull <= 1'b1;
          nw    <= nw + 1'b1;
          if (nw == reps_m1) begin m_stop <= 1'b1; cs <= C_SSTOP; end
        end else if (abort) begin
          m_stop <= 1'b1;
          cs     <= C_SSTOP;
        end
        C_SSTOP: if (!m_busy && !t_busy) begin
          m_stop <= 1'b0;
          cs     <= (op == OP_CONT) ? C_TRL : C_STAT;
        end
        C_STAT: if (!wfull) begin
          wbuf  <= {16'h5354, stalls};
          wfull <= 1'b1;
          cs    <= C_TRL;
        end
        C_TRL: if (!wfull) begin
          wbuf  <= {8'h5E, abort, 3'b000, op, tag, 8'hE5};
          wfull <= 1'b1;
          cs    <= C_IDLE;
        end
        default: cs <= C_IDLE;
      endcase

      if ((m_stall || t_stall) && stalls != 16'hFFFF) stalls <= stalls + 1'b1;
    end
  end

  assign busy   = active;
  assign s_push = rsp && wfull && !s_full;

  asic_meas #(.N7(N7), .N15(N15), .CW(CW)) u_meas (
    .clk(clk), .rst_n(rst_n), .start(m_start && !is_ts), .mode(m_mode), .stop(m_stop),
    .sel(m_sel), .cfg(m_cfg), .wlog(wlog), .t_set(t_set), .t_warm(t_warm), .t_drain(t_drain),
    .out_ready(!wfull), .out_valid(m_valid), .out_word(m_word), .busy(m_busy), .stall(m_stall),
    .dbg_div(dbg_div), .dbg_trng(dbg_trng));

  asic_tsrc #(.NTERO(NTERO)) u_tsrc (
    .clk(clk), .rst_n(rst_n), .start(m_start && is_ts), .stop(m_stop), .src(ra[2:0]), .cfg(ca),
    .wlog(wlog), .t_set(t_set), .t_drain(t_drain), .t_acc(tacc),
    .out_ready(!wfull), .out_valid(t_valid), .out_word(t_word), .busy(t_busy), .stall(t_stall));
endmodule

`default_nettype wire
