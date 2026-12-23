# Cocotb regression for the reduced 1x1 RMS protection core.
import math

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge

SCK, CS_N, MOSI, CLEAR = 0, 1, 2, 3
OV, UV, OC, ANY = 0, 1, 2, 6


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

    async def windows(self, count, amp_v, amp_i, post_wait=4):
        # One complete sine period is sampled in each 16-sample window.
        for _ in range(count * 16):
            v = int(amp_v * math.sin(2 * math.pi * self.n / 16))
            i = int(amp_i * math.sin(2 * math.pi * self.n / 16))
            await self.frame(0x01, ((v & 0xFF) << 8) | (i & 0xFF), post_wait)
            if self.n < 3 or self.n == 15:
                self.dut._log.info(f"sample={self.n} v={v} v_abs={int(self.dut.v_abs.value)} v_sq={int(self.dut.v_square.value)} acc_v={int(self.dut.acc_v.value)} count={int(self.dut.sample_count.value)} state={int(self.dut.state.value)}")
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
async def test_reduced_rms_protections(dut):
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

    await load_limits(chip, [(0x02, 3433), (0x03, 1526), (0x04, 3000)])

    dut._log.info("nominal RMS readback")
    await chip.windows(1, 78, 39)
    ms_v, ms_i = await chip.read(0), await chip.read(1)
    dut._log.info(f"mean_v2={ms_v} mean_i2={ms_i} v_abs={int(dut.v_abs.value)} i_abs={int(dut.i_abs.value)} v_square={int(dut.v_square.value)} acc_v={int(dut.acc_v.value)} mul_work={int(dut.mul_work.value)}")
    assert 2900 < ms_v < 3100
    assert 700 < ms_i < 790
    assert chip.flag(ANY) == 0

    dut._log.info("under-voltage protection")
    await chip.windows(1, 47, 39)
    assert chip.flag(UV)
    assert chip.flag(OV) == 0 and chip.flag(OC) == 0
    await chip.clear()
    assert chip.flag(ANY) == 0

    dut._log.info("over-voltage protection")
    await chip.windows(1, 90, 39)
    assert chip.flag(OV)
    assert chip.flag(UV) == 0 and chip.flag(OC) == 0
    await chip.clear()

    dut._log.info("over-current protection")
    await load_limits(chip, [(0x02, 0xFFFF), (0x03, 0), (0x04, 3000)])
    await chip.windows(1, 78, 80)
    assert chip.flag(OC)
    assert chip.flag(OV) == 0 and chip.flag(UV) == 0
    await chip.clear()
    assert chip.flag(ANY) == 0
