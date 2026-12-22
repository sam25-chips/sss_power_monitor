# Cocotb test for the Tiny Tapeout power monitor.
# Uses only the chip pins, so it also works for the gate-level test.
import math

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge

# ui_in bit positions (ui_in[5:4] = readback select)
SCK, CS_N, MOSI, CLEAR = 0, 1, 2, 3
# uo_out bit positions
OV, UV, OC, OP, PEAK, THERMAL, ANY = range(7)


class Chip:
    """Drives the serial port and keeps the sine-wave phase."""

    def __init__(self, dut):
        self.dut = dut
        self.pins = 1 << CS_N          # idle: cs_n high, everything else low
        self.n = 0                     # running sample number

    def pin(self, bit, value):
        self.pins = (self.pins & ~(1 << bit)) | (value << bit)
        self.dut.ui_in.value = self.pins

    async def wait(self, cycles):
        await ClockCycles(self.dut.clk, cycles)
        await FallingEdge(self.dut.clk)    # change inputs away from the active edge

    async def frame(self, cmd, data):
        """Send {cmd, data}; return the 16-bit word read back on MISO."""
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
        await self.wait(40)                # time for the three multiplications
        return rx >> 8

    async def read(self, sel):
        """0 = ms_v, 1 = ms_i, 2 = p_mean, 3 = heat[23:8]."""
        self.pins = (self.pins & ~0x30) | (sel << 4)
        self.dut.ui_in.value = self.pins
        await self.wait(6)
        return await self.frame(0x00, 0)

    async def windows(self, count, amp_v, amp_i):
        """64 samples per window; current lags voltage by 6 samples."""
        for _ in range(count * 64):
            v = int(amp_v * math.sin(2 * math.pi * self.n / 64))
            i = int(amp_i * math.sin(2 * math.pi * (self.n - 6) / 64))
            await self.frame(0x01, ((v & 0xFF) << 8) | (i & 0xFF))
            self.n += 1

    async def clear(self):
        self.pin(CLEAR, 1)
        await self.wait(6)
        self.pin(CLEAR, 0)
        await self.wait(6)

    def flag(self, bit):
        return (int(self.dut.uo_out.value) >> bit) & 1


@cocotb.test()
async def test_power_monitor(dut):
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())   # 50 MHz
    chip = Chip(dut)

    dut.ena.value = 1
    dut.uio_in.value = 0
    dut.ui_in.value = chip.pins
    dut.rst_n.value = 0
    await chip.wait(10)
    dut.rst_n.value = 1
    await chip.wait(5)
    assert int(dut.uio_oe.value) == 0x01

    # Limits (squared where the name says so). A small heat limit keeps the test short.
    for cmd, value in [(0x02, 3433), (0x03, 1526), (0x04, 3000), (0x05, 3815),
                       (0x06, 78), (0x07, 2), (0x08, 858), (0x09, 8)]:
        await chip.frame(cmd, value)

    dut._log.info("nominal load")
    await chip.windows(2, 78, 39)
    ms_v, ms_i, power = [await chip.read(s) for s in (0, 1, 2)]
    dut._log.info(f"ms_v={ms_v} ms_i={ms_i} p={power}")
    assert 2900 < ms_v < 3100
    assert 700 < ms_i < 790
    assert 1200 < power < 1320
    assert chip.flag(ANY) == 0

    dut._log.info("short circuit: peak path")
    await chip.windows(1, 78, 94)
    assert chip.flag(PEAK)
    await chip.windows(1, 78, 39)      # let a normal window pass
    await chip.clear()
    assert chip.flag(ANY) == 0

    dut._log.info("moderate overload: thermal element")
    await chip.windows(8, 78, 51)
    assert chip.flag(THERMAL)
    assert chip.flag(PEAK) == 0 and chip.flag(OC) == 0
    await chip.windows(1, 78, 39)
    await chip.clear()

    dut._log.info("voltage sag")
    await chip.windows(3, 47, 39)
    assert chip.flag(UV)
