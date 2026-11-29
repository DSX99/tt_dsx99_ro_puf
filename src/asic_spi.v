// SPI peripheral of the ASIC readout chip (host = controller), mode 0, MSB first, system clock
// domain: SCK, CS_n and MOSI are oversampled (2 flip-flops), there is no SCK clock domain.
//
// Timing (clk = 50 MHz): SCK ≤ clk / 5 (10 MHz), SCK high and low ≥ 2 clocks each, CS_n low →
// first SCK rising edge ≥ 5 clocks (100 ns), CS_n high between transactions ≥ 3 clocks.
//   MISO changes 2–3 clocks after the chip sees a rising SCK edge (not on the falling edge), so
//   bit k+1 is on MISO well before rising edge k+1 where the host samples it: a whole SCK period
//   covers the synchroniser plus the I/O path, and the bus is still plain mode 0 for the host.
//
// One transaction = CS_n low … high, full duplex, bytes MSB first:
//   MOSI  command bytes, straight into the command parser (asic_ctrl, same 20-byte frames as on the
//         UART). Filler between frames: 0x00 (the parser only starts on A5 5A 3C C3).
//   MISO  a chain of groups, as long as the host clocks:
//           status {2'b10, busy, 1'b0, n[3:0]}  n = response words in the FIFO when this status
//                                                byte was loaded (≤ FD)
//           n words, each little-endian (byte 0 = bits 7:0), as on the UART
//         then the next status byte, and so on (an idle chip sends status bytes with n = 0). So a
//         host can clock fixed-size blocks (DMA) and parse them afterwards. A word leaves the FIFO
//         when its 4th byte has been clocked out completely; a transaction ended inside a word sends
//         that word again, from its first byte, after the next transaction's first status byte.
//         Every transaction starts with a status byte.
// rdy (a pin) = the FIFO holds a word, for a host that waits instead of polling the status byte.
// The FIFO takes words from the controller (push / full); the controller only pushes into it while
// the response of the current command goes to SPI.

`default_nettype none

module asic_spi #(
  parameter FD = 4                 // FIFO depth in words, 2 … 15
) (
  input  wire        clk,
  input  wire        rst_n,
  input  wire        sck,
  input  wire        cs_n,
  input  wire        mosi,
  output wire        miso,

  output reg  [7:0]  rx_byte,
  output reg         rx_valid,

  input  wire        push,
  input  wire [31:0] push_word,
  output wire        full,
  output wire        rdy,
  input  wire        busy
);
  localparam AW = (FD > 8) ? 4 : (FD > 4) ? 3 : (FD > 2) ? 2 : 1;
  localparam integer  FDM1 = FD - 1;
  localparam [AW-1:0] LAST = FDM1[AW-1:0];

  // ---- synchronisers: s*[1] is the synchronised level, s*[2] the previous one ----
  reg [2:0] ssck, scs;
  reg [1:0] smosi;
  wire rise    = ssck[1] & ~ssck[2];
  wire act     = ~scs[1];
  wire cs_fall = ~scs[1] & scs[2];

  // ---- FIFO ----
  reg [31:0]   mem [0:FD-1];
  reg [AW-1:0] wp, rp;
  reg [3:0]    cnt;
  wire [AW-1:0] rp1 = (rp == LAST) ? {AW{1'b0}} : rp + 1'b1;
  assign full = (cnt == FD);
  assign rdy  = (cnt != 4'd0);

  // ---- shift registers ----
  reg [7:0] tsh;
  reg [6:0] rsh;
  reg [2:0] bc;          // bit in the current byte
  reg       stat;        // the byte on MISO is a status byte
  reg [3:0] wl;          // words of this group still to send (incl. the one on MISO)
  reg [1:0] bs;          // byte of the head word on MISO
  reg       pop;

  function [7:0] wbyte(input [31:0] w, input [1:0] b);
    wbyte = w[8*b +: 8];
  endfunction

  // next byte for MISO after the current one, and whether it is a status byte. A status byte
  // after the last byte of a word announces cnt - 1: that word's pop is still pending (cnt
  // updates one clock later); a word pushed in this clock is announced by the next status byte.
  wire [3:0] cnt_n = (!stat && bs == 2'd3) ? cnt - 1'b1 : cnt;
  wire       nstat = stat ? (wl == 4'd0) : (bs == 2'd3 && wl == 4'd1);
  reg  [7:0] nxt;
  always @(*) begin
    if (nstat)
      nxt = {2'b10, busy, 1'b0, cnt_n};
    else if (stat)
      nxt = wbyte(mem[rp], 2'd0);
    else if (bs == 2'd3)
      nxt = wbyte(mem[rp1], 2'd0);
    else
      nxt = wbyte(mem[rp], bs + 2'd1);
  end

  // FIFO storage: no reset (a word is read only after it was written; saves area)
  always @(posedge clk)
    if (push && !full) mem[wp] <= push_word;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ssck <= 3'b000; scs <= 3'b111; smosi <= 2'b00;
      wp <= {AW{1'b0}}; rp <= {AW{1'b0}}; cnt <= 4'd0;
      tsh <= 8'h00; rsh <= 7'h00; bc <= 3'd0; stat <= 1'b0; wl <= 4'd0; bs <= 2'd0; pop <= 1'b0;
      rx_byte <= 8'h00; rx_valid <= 1'b0;
    end else begin
      ssck  <= {ssck[1:0], sck};
      scs   <= {scs[1:0], cs_n};
      smosi <= {smosi[0], mosi};
      rx_valid <= 1'b0;
      pop <= 1'b0;

      if (cs_fall) begin
        bc   <= 3'd0;
        stat <= 1'b1;
        wl   <= cnt;
        bs   <= 2'd0;
        tsh  <= {2'b10, busy, 1'b0, cnt};
      end else if (act && rise) begin
        rsh <= {rsh[5:0], smosi[1]};
        bc  <= bc + 1'b1;
        if (bc == 3'd7) begin
          rx_byte  <= {rsh[6:0], smosi[1]};
          rx_valid <= 1'b1;
          tsh      <= nxt;
          stat     <= nstat;
          if (nstat)
            wl <= cnt_n;
          if (!stat) begin
            if (bs == 2'd3) begin
              pop <= 1'b1;
              if (!nstat) wl <= wl - 1'b1;
            end
            bs <= bs + 1'b1;
          end else
            bs <= 2'd0;
        end else
          tsh <= {tsh[6:0], 1'b0};
      end

      // FIFO pointers (pop is registered: rp moves one clock after the 4th byte; nxt for the
      // following byte is needed only 8 SCK edges later)
      if (push && !full) wp <= (wp == LAST) ? {AW{1'b0}} : wp + 1'b1;
      if (pop) rp <= rp1;
      cnt <= cnt + {3'd0, push && !full} - {3'd0, pop};
    end
  end

  assign miso = tsh[7];
endmodule

`default_nettype wire
