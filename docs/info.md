<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

A characterisation chip for a ring-oscillator PUF and for raw TRNG entropy sources. It does readout only.

**PUF.** 160 rings of 7 Loop-PUF elements and 32 rings of 15. Each element has 1 challenge bit, which selects one of two inverters (two paths of nearly equal delay) through a 2:1 mux. One ring runs at a time. Its rising edges are counted by a ripple counter during a window of 2^(wlog+8) clocks.

The host measures each ring with challenge c and with ¬c. The difference d(c) = Σ ±δⱼ cancels everything common to the ring and leaves the per-element path mismatches δⱼ. Their signs, after masking the weak ones, are the key bits. Extraction, masking, ECC and hashing all run on the host. The raw PUF response leaves the chip: this is a characterisation chip, not a key store.

**Raw TRNG sources (op TSRC).** The chip does no processing: no debiasing, no health tests, no conditioning. The host gets the samples as they are.
- **MRO (multiplexed RO):** a 31-inverter ring whose loop length switches (a +2 inverter detour) under the control of a second ring (11, 23 or 47 inverters). The tap is sampled every 2^wlog clocks, 1 bit per sample.
- **ES (edge sampling):** a 31-inverter ring with an 8-tap delay line on its output. The line is captured on a rising edge of a 13-inverter ring, after an accumulation time, optionally only when the capture holds an edge. 8 bits per sample; the host decodes the edge.
- **TERO (4 instances):** two cross-coupled branches started by CTR oscillate for a random number of periods, then settle. 16 bits per attempt: the full count (15 bits) and a timeout flag. 12 tuning bits per instance balance the branches (fine: 2-inverter/mux elements; coarse: +2 inverter detours). Instances 0–1 have 4 fine + 2 coarse stages per branch, 2–3 have 6 fine.

Every TSRC capture ends with a stall word: the number of times sampling had to wait for the link. 0 means the samples are contiguous.

**Other modes.**
- **SCAN / ALT:** single ring measurements.
- **CONT:** a ring never stops; back-to-back windows run on two counters (jitter accumulation).
- **TRNG:** a PUF ring's tap is sampled with the system clock.
- **SETUP:** sets the warm-up, drain and set times.

The protocol is in the header of `src/asic_ctrl.v`.

## How to test

Set the clock to 50 MHz. Two links carry the same 20-byte command frames (`A5 5A 3C C3` and a 16-byte command). Each response goes back on the link its command came in on.

**SPI (fast).** The chip is the peripheral: mode 0, MSB first, SCK up to 10 MHz (clk / 5). CS_n low to the first SCK edge must be at least 100 ns. Pins:
- uio[0] CS_n (in)
- uio[1] MOSI (in)
- uio[2] MISO (out)
- uio[3] SCK (in)
- uo[3] RDY: the response FIFO holds a word

MISO carries a chain of a status byte `{1, 0, busy, 0, n[3:0]}` followed by n response words (little-endian), repeating for as long as SCK runs. A host can therefore clock fixed blocks and parse them afterwards. A word cut off at the end of a transaction is sent again.

**UART (fallback).** 115200 8N1: ui[3] is RX (into the chip), uo[4] is TX. The demoboard's RP2350 can serve it with a hardware UART, for example `machine.UART(1, baudrate=115200, tx=tt.pins.ui_in3.raw_pin, rx=tt.pins.uo_out4.raw_pin)`.

ID (op 0) answers a frame with `PUF1`, the protocol version (5), the ring banks, the clock frequency and the TRNG / SPI inventory.

uo[0] is high while a command runs. uo[1] shows the measured ring's frequency divided by 256, as a scope check of the ring speed. uo[2] carries the PUF-ring TRNG sample stream.

## External hardware

None. SPI goes over the demoboard's RP2350 (a MicroPython PIO bridge, in the project repository). The UART goes over the RP2350 or any 3.3 V USB-UART adapter on the INPUT / OUTPUT Pmod headers.
