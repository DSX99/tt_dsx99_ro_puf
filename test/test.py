# SPDX-License-Identifier: Apache-2.0
# cocotb test of the RO-PUF readout chip through its TT pins: UART 115200 and SPI (mode 0, 10 MHz)
# at 50 MHz. The full functional bench (SETUP, SCAN, clamp, CONT, TRNG, TSRC, stalls, ABORT, over
# both links) lives in the PUF project repository (tbs/asic/tb_asic_puf.v); this one checks ID over
# both links, a Loop-PUF c / ~c measurement and raw TRNG samples (MRO, TERO) over SPI.
#
# RTL: the rings / TRNG loops are the models test/asic_ring_sim.v / asic_loops_sim.v. Gate level
# (GATES=yes): they are real zero-delay cell loops that can't oscillate in simulation, so only the
# ID tests run there.
import json
import os
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, Timer

GL = os.environ.get("GATES") == "yes"

# The host's protocol module (PUF repository, host/asic_proto.py), if it sits next to this repo:
# test_host_proto then drives the chip with the real host encoder / parsers. Skipped elsewhere (CI).
try:
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "PUF" / "host"))
    import asic_proto as ap
except ImportError:
    ap = None

# ring counts from src/config.json (the values the hardening uses)
_defs = json.loads((Path(__file__).parent.parent / "src" / "config.json").read_text())["VERILOG_DEFINES"]
_vals = dict(d.split("=", 1) for d in _defs if "=" in d)
N7 = int(_vals.get("PUF_N7", 160))
N15 = int(_vals.get("PUF_N15", 16))
FD = int(_vals.get("PUF_SPI_FD", 4))
NTERO = int(_vals.get("PUF_NTERO", 4))

CLK_NS = 20
DIV = 50_000_000 // 115_200
SYNC = bytes([0xA5, 0x5A, 0x3C, 0xC3])


def cmd(op, wlog=0, tag=0, reps=1, ra=0, rb=0, ca=0, cb=0, tacc=0):
    w = op | wlog << 4 | tag << 8 | reps << 16 | ra << 32 | rb << 40 | ca << 48 | cb << 72 | tacc << 96
    return SYNC + w.to_bytes(16, "little")


async def send(dut, data):
    for b in data:
        for bit in [0] + [(b >> i) & 1 for i in range(8)] + [1]:
            dut.ui_in.value = bit << 3
            await ClockCycles(dut.clk, DIV)


async def recv_bytes(dut, n, timeout_bits=20_000):
    out = []
    waited = 0
    while len(out) < n:
        await ClockCycles(dut.clk, 4)
        waited += 4
        assert waited < timeout_bits * DIV, "timeout waiting for UART TX"
        if (int(dut.uo_out.value) >> 4) & 1:
            continue
        await ClockCycles(dut.clk, DIV // 2)                # middle of the start bit
        b = 0
        for i in range(8):
            await ClockCycles(dut.clk, DIV)
            b |= ((int(dut.uo_out.value) >> 4) & 1) << i
        await ClockCycles(dut.clk, DIV)                     # stop bit
        out.append(b)
        waited = 0
    return out


async def words(dut, n):
    b = await recv_bytes(dut, 4 * n)
    return [int.from_bytes(bytes(b[4 * i:4 * i + 4]), "little") for i in range(n)]


# ---- SPI host: uio[0] CS_n, uio[1] MOSI, uio[2] MISO (chip output), uio[3] SCK; 10 MHz ----
SPI_HALF_NS = 50
_spi = {"cs_n": 1, "mosi": 0, "sck": 0}


def _spi_drive(dut):
    dut.uio_in.value = _spi["cs_n"] | _spi["mosi"] << 1 | _spi["sck"] << 3


async def spi_byte(dut, out):
    r = 0
    for i in range(7, -1, -1):
        _spi["mosi"] = (out >> i) & 1
        _spi_drive(dut)
        await Timer(SPI_HALF_NS, unit="ns")
        r |= ((int(dut.uio_out.value) >> 2) & 1) << i      # sample at the rising edge
        _spi["sck"] = 1
        _spi_drive(dut)
        await Timer(SPI_HALF_NS, unit="ns")
        _spi["sck"] = 0
        _spi_drive(dut)
    return r


async def spi_txn(dut, out=b""):
    """One transaction: send `out`, return the response words the status byte announced."""
    _spi["cs_n"] = 0
    _spi_drive(dut)
    await Timer(100, unit="ns")
    st = await spi_byte(dut, out[0] if out else 0)
    assert st & 0xD0 == 0x80, f"SPI status byte {st:02x}"
    n = st & 0x0F
    assert n <= FD
    data = []
    for i in range(1, max(len(out), 1 + 4 * n)):
        data.append(await spi_byte(dut, out[i] if i < len(out) else 0))
    _spi["cs_n"] = 1
    _spi_drive(dut)
    await Timer(100, unit="ns")
    b = bytes(data[:4 * n])
    return [int.from_bytes(b[4 * i:4 * i + 4], "little") for i in range(n)]


async def spi_frame(dut, command, polls=20_000):
    """Send a command over SPI and poll until its trailer; returns header … trailer."""
    w = await spi_txn(dut, command)
    for _ in range(polls):
        if len(w) >= 2 and w[-1] & 0xFF0000FF == 0x5E0000E5:
            return w
        w += await spi_txn(dut)
    raise AssertionError("timeout waiting for the SPI response trailer")


def check_id(w, tag):
    assert w[0] == 0xA5 | tag << 8 | 0 << 16 | 0x5A << 24, f"header {w[0]:08x}"
    assert w[1] == 0x31465550, "magic PUF1"
    assert w[2] == (5 << 24 | 28 << 16 | 7 << 8 | (N7 + N15 - 1)), f"version word {w[2]:08x}"
    assert w[3] == 50_000_000
    assert w[4] == (15 << 16 | N15 << 8 | N7), f"ring banks {w[4]:08x}"
    assert w[5] == (FD << 24 | NTERO << 16 | 8 << 8 | 31), f"TRNG / SPI word {w[5]:08x}"
    assert w[6] == 0xE5 | tag << 8 | 0 << 16 | 0x5E << 24, f"trailer {w[6]:08x}"


async def start(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_NS, unit="ns").start())
    dut.ena.value = 1
    dut.ui_in.value = 0x08                                  # RX idle high
    _spi.update(cs_n=1, mosi=0, sck=0)
    _spi_drive(dut)
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 10)


@cocotb.test()
async def test_id(dut):
    await start(dut)
    assert int(dut.uio_oe.value) == 0x04, "uio: only MISO (uio[2]) is an output"
    rx = cocotb.start_soon(words(dut, 7))
    await send(dut, cmd(0, tag=0x42))
    check_id(await rx, 0x42)
    assert int(dut.uo_out.value) & 0x01 == 0, "not busy after the command"


@cocotb.test()
async def test_id_spi(dut):
    await start(dut)
    w = await spi_frame(dut, cmd(0, tag=0x43))
    check_id(w, 0x43)
    assert (int(dut.uo_out.value) >> 4) & 1 == 1, "UART TX stays idle for an SPI command"
    assert (int(dut.uo_out.value) >> 3) & 1 == 0, "RDY low: FIFO drained"


@cocotb.test(skip=GL)
async def test_loop_c_notc(dut):
    await start(dut)
    rx = cocotb.start_soon(words(dut, 4))
    await send(dut, cmd(2, wlog=0, tag=7, reps=1, ra=3, rb=3, ca=0x15, cb=0x6A))
    w = await rx
    c, nc = w[1], w[2]
    dut._log.info(f"ring 3: count(c) = {c}, count(~c) = {nc}")
    assert 500 < c < 2000 and 500 < nc < 2000, "plausible counts"
    assert c != nc, "c and ~c give different periods in the model"
    assert w[3] & 0xFF0000FF == 0x5E0000E5


@cocotb.test(skip=GL)
async def test_tsrc_spi(dut):
    """Raw TRNG samples over SPI: MRO bits (a sample every 32 clocks), then TERO 0 counts."""
    await start(dut)
    w = await spi_frame(dut, cmd(10, wlog=5, tag=0x50, reps=4, ra=0, ca=0, tacc=32))
    assert w[0] & 0xFFFF00FF == 0x5A0A00A5 and len(w) == 1 + 4 + 1 + 1, [hex(x) for x in w]
    assert all(x not in (0, 0xFFFFFFFF) for x in w[1:5]), "MRO words toggle"
    assert w[5] == 0x53540000, f"stall word {w[5]:08x}: contiguous samples"
    w = await spi_frame(dut, cmd(10, tag=0x51, reps=2, ra=2, ca=5, tacc=200))
    assert len(w) == 1 + 2 + 1 + 1
    counts = [(x >> s) & 0xFFFF for x in w[1:3] for s in (16, 0)]
    dut._log.info(f"TERO 0 counts: {counts}")
    assert all(c < 0x8000 and 10 <= c <= 80 for c in counts), "TERO counts in range, no timeout"


async def spi_block(dut, out, n):
    """Exactly n MISO bytes in one transaction (a DMA-style host, as host/rp2350/spi_bridge.py)."""
    _spi["cs_n"] = 0
    _spi_drive(dut)
    await Timer(100, unit="ns")
    rx = bytes([await spi_byte(dut, out[i] if i < len(out) else 0) for i in range(n)])
    _spi["cs_n"] = 1
    _spi_drive(dut)
    await Timer(100, unit="ns")
    return rx


async def host_cmd_spi(dut, op, n_words, blk=23, **kw):
    """Command via asic_proto.encode, response bytes via asic_proto.parse_spi_block of fixed blocks
    (23 bytes: blocks end inside words and status groups), framing via asic_proto.split_response."""
    tag = kw.pop("tag")
    data = await spi_block(dut, ap.encode(op, tag=tag, **kw), max(blk, 20))
    raw = ap.parse_spi_block(data)
    for _ in range(20_000):
        if len(raw) >= 4 * (n_words + 2):
            break
        raw += ap.parse_spi_block(await spi_block(dut, b"", blk))
    return ap.split_response(raw, op, tag, n_words)


@cocotb.test(skip=GL or ap is None)
async def test_host_proto(dut):
    """The host code (asic_proto.py) against the chip: ID, SETUP over UART; TSRC MRO / ES / TERO 3 over SPI."""
    await start(dut)
    rx = cocotb.start_soon(words(dut, 2 + 5))
    await send(dut, ap.encode(ap.OP_ID, tag=0x61))
    info = ap.parse_id(ap.split_response(b"".join(w.to_bytes(4, "little") for w in await rx), ap.OP_ID, 0x61, 5))
    assert (info.n7, info.n15, info.spi_fd, info.ntero, info.clk_hz) == (N7, N15, FD, NTERO, 50_000_000), info

    pl = await host_cmd_spi(dut, ap.OP_SETUP, 1, tag=0x62, reps=64, ring_a=16, ring_b=8)
    assert pl == [64 << 16 | 16 << 8 | 8]

    pl = await host_cmd_spi(dut, ap.OP_TSRC, ap.n_payload(ap.OP_TSRC, 3), tag=0x63, reps=3, wlog=2,
                            ring_a=ap.SRC_MRO, cfg_a=ap.mro_cfg(2), t_acc=32)
    assert ap.stall_count(pl[-1]) == 0
    bits = ap.mro_bits(pl[:-1])
    assert len(bits) == 96 and 0 < bits.sum() < 96

    pl = await host_cmd_spi(dut, ap.OP_TSRC, ap.n_payload(ap.OP_TSRC, 2), tag=0x64, reps=2,
                            ring_a=ap.SRC_ES, cfg_a=ap.es_cfg(), t_acc=32)
    valid, _, _ = ap.es_decode(ap.es_snapshots(pl[:-1]))
    assert valid.all(), "edge-only ES snapshots hold one edge"

    pl = await host_cmd_spi(dut, ap.OP_TSRC, ap.n_payload(ap.OP_TSRC, 2), tag=0x65, reps=2,
                            ring_a=ap.SRC_TERO0 + NTERO - 1, cfg_a=ap.tero_cfg(5, 9), t_acc=200)
    count, timeout = ap.tero_samples(pl[:-1])
    dut._log.info(f"host TERO {NTERO - 1} counts: {count.tolist()}")
    assert not timeout.any() and (count >= 10).all()
