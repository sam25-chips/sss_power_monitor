# Cocotb regression for the Tiny Tapeout power monitor.
import math

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge

SCK, CS_N, MOSI, CLEAR = 0, 1, 2, 3
OV, UV, OC, OP, PEAK, THERMAL, ANY = range(7)


class Chip:
    def __init__(self, dut):
        self.dut = dut
        self.pins = 1 << CS_N
        self.n = 0

    def pin(self, bit, value):
        self.pins = (self.pins & ~(1 << bit)) | (value << bit)
        self.dut.ui_in.value = self.pins

    async def wait(self, cycles):
        await ClockCycles(self.dut.clk, cycles)
        await FallingEdge(self.dut.clk)

    async def frame(self, cmd, data, post_wait=40):
        word = (cmd << 16) | (data & 0xFFFF)
        rx = 0
        self.pin(CS_N, 0)
        await self.wait(6)
        for b in range(23, -1, -1):
            self.pin(MOSI, (word >> b) & 1)
            await self.wait(4)
            rx = (rx << 1) | (int(self.dut.uio_out.value) & 1)
            self.pin(SCK, 1)
            await self.wait(4)
            self.pin(SCK, 0)
        await self.wait(6)
        self.pin(CS_N, 1)
        await self.wait(post_wait)
        return rx >> 8

    async def read(self, sel):
        self.pins = (self.pins & ~0x30) | (sel << 4)
        self.dut.ui_in.value = self.pins
        await self.wait(6)
        return await self.frame(0x00, 0)

    async def windows(self, count, amp_v, amp_i, lag=6, post_wait=40):
        for _ in range(count * 64):
            v = int(amp_v * math.sin(2 * math.pi * self.n / 64))
            i = int(amp_i * math.sin(2 * math.pi * (self.n - lag) / 64))
            await self.frame(0x01, ((v & 0xFF) << 8) | (i & 0xFF), post_wait=post_wait)
            self.n += 1

    async def clear(self):
        self.pin(CLEAR, 1)
        await self.wait(6)
        self.pin(CLEAR, 0)
        await self.wait(6)

    def flag(self, bit):
        return (int(self.dut.uo_out.value) >> bit) & 1


async def load_limits(chip, pairs):
    for cmd, value in pairs:
        await chip.frame(cmd, value)


@cocotb.test()
async def test_power_monitor_all_protections(dut):
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())
    chip = Chip(dut)

    dut.ena.value = 1
    dut.uio_in.value = 0
    dut.ui_in.value = chip.pins
    dut.rst_n.value = 0
    await chip.wait(10)
    dut.rst_n.value = 1
    await chip.wait(5)
    assert int(dut.uio_oe.value) == 0x01

    await load_limits(chip, [
        (0x02, 3433), (0x03, 1526), (0x04, 3000), (0x05, 3815),
        (0x06, 78), (0x07, 2), (0x08, 858), (0x09, 8)
    ])

    dut._log.info("nominal load")
    # Exercise the minimum permitted CS-high gap between successive frames.
    # The sample datapath must not depend on the SPI shift register after
    # accepting a frame.
    await chip.windows(1, 78, 39, post_wait=4)
    await chip.windows(1, 78, 39)
    ms_v, ms_i, power = [await chip.read(s) for s in (0, 1, 2)]
    dut._log.info(f"ms_v={ms_v} ms_i={ms_i} p={power}")
    assert 2900 < ms_v < 3100
    assert 700 < ms_i < 790
    assert 1200 < power < 1320
    assert chip.flag(ANY) == 0

    dut._log.info("peak-current protection")
    await chip.windows(1, 78, 94)
    assert chip.flag(PEAK)
    await chip.windows(1, 78, 39)
    await chip.clear()
    assert chip.flag(ANY) == 0

    dut._log.info("inverse-time thermal protection")
    await chip.windows(8, 78, 51)
    assert chip.flag(THERMAL)
    assert chip.flag(PEAK) == 0 and chip.flag(OC) == 0
    await chip.clear()
    assert chip.flag(ANY) == 0

    dut._log.info("under-voltage protection")
    await chip.windows(3, 47, 39)
    assert chip.flag(UV)
    await chip.clear()

    dut._log.info("over-voltage protection")
    await chip.windows(2, 90, 39)
    assert chip.flag(OV)
    assert chip.flag(UV) == 0 and chip.flag(OC) == 0
    await chip.clear()

    dut._log.info("over-current protection")
    await load_limits(chip, [
        (0x02, 0xFFFF), (0x03, 0), (0x04, 3000), (0x05, 0xFFFF),
        (0x06, 0xFF), (0x07, 2), (0x08, 0xFFFF), (0x09, 0xFFFF)
    ])
    await chip.windows(2, 78, 80)
    dut._log.info(f"DEBUG OC ms_i={int(dut.ms_i.value)} db_oc={int(dut.db_oc.value)} cmp_a={int(dut.cmp_a.value)} cmp_b={int(dut.cmp_b.value)} diff={int(dut.cmp_diff.value)} state={int(dut.state.value)} flags={int(dut.flags.value)}")
    assert chip.flag(OC)
    assert chip.flag(PEAK) == 0 and chip.flag(OP) == 0
    await chip.clear()

    dut._log.info("over-power protection with negative real power")
    await load_limits(chip, [
        (0x02, 0xFFFF), (0x03, 0), (0x04, 0xFFFF), (0x05, 3000),
        (0x06, 0xFF), (0x07, 2), (0x08, 0xFFFF), (0x09, 0xFFFF)
    ])
    await chip.windows(2, 100, 100, lag=40)
    negative_power = await chip.read(2)
    assert negative_power & 0x8000, f"expected signed negative power, got 0x{negative_power:04x}"
    assert chip.flag(OP)
    assert chip.flag(OV) == 0 and chip.flag(OC) == 0
