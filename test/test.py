# SPDX-License-Identifier: Apache-2.0
# cocotb test of the RO-PUF readout chip through its TT pins (UART 115200 at 50 MHz).
# The full functional bench (260 checks: SETUP, SCAN, clamp, CONT, TRNG, ABORT) lives in the PUF
# project repository (tbs/asic/tb_asic_puf.v); this one checks ID and a Loop-PUF c / ~c measurement.
#
# RTL: the rings are the model test/asic_ring_sim.v. Gate level (GATES=yes): the rings are real
# zero-delay cell loops that can't oscillate in simulation, so only the ID test runs there.
import json
import os
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

GL = os.environ.get("GATES") == "yes"

# ring counts from src/config.json (the values the hardening uses)
_defs = json.loads((Path(__file__).parent.parent / "src" / "config.json").read_text())["VERILOG_DEFINES"]
_vals = dict(d.split("=", 1) for d in _defs if "=" in d)
N7 = int(_vals.get("PUF_N7", 160))
N15 = int(_vals.get("PUF_N15", 16))

CLK_NS = 20
DIV = 50_000_000 // 115_200
SYNC = bytes([0xA5, 0x5A, 0x3C, 0xC3])


def cmd(op, wlog=0, tag=0, reps=1, ra=0, rb=0, ca=0, cb=0):
    w = op | wlog << 4 | tag << 8 | reps << 16 | ra << 32 | rb << 40 | ca << 48 | cb << 72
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


async def start(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_NS, unit="ns").start())
    dut.ena.value = 1
    dut.ui_in.value = 0x08                                  # RX idle high
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 10)


@cocotb.test()
async def test_id(dut):
    await start(dut)
    assert int(dut.uio_oe.value) == 0, "uio all inputs"
    rx = cocotb.start_soon(words(dut, 6))
    await send(dut, cmd(0, tag=0x42))
    w = await rx
    assert w[0] == 0xA5 | 0x42 << 8 | 0 << 16 | 0x5A << 24, f"header {w[0]:08x}"
    assert w[1] == 0x31465550, "magic PUF1"
    assert w[2] == (4 << 24 | 28 << 16 | 7 << 8 | (N7 + N15 - 1)), f"version word {w[2]:08x}"
    assert w[3] == 50_000_000
    assert w[4] == (15 << 16 | N15 << 8 | N7), f"ring banks {w[4]:08x}"
    assert w[5] == 0xE5 | 0x42 << 8 | 0 << 16 | 0x5E << 24, f"trailer {w[5]:08x}"
    assert int(dut.uo_out.value) & 0x01 == 0, "not busy after the command"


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
