<!---
This file is used to generate the project datasheet.
-->

## How it works

A power monitor and protection controller for signed 8-bit voltage and current
samples sent over a serial port.

Every 64 samples it computes the mean square voltage, mean square current and
real power. One shift-add multiplier is shared for v*v, i*i and v*i. There is no
square root: the voltage and current limits are loaded already squared.

Faults are latched until `fault_clear` is high:

| Output | Fault                  | Condition                              |
|--------|------------------------|----------------------------------------|
| uo[0]  | Over-voltage           | ms_v > ov_limit, for N windows         |
| uo[1]  | Under-voltage          | ms_v < uv_limit, for N windows         |
| uo[2]  | Over-current           | ms_i > oc_limit, for N windows         |
| uo[3]  | Over-power             | abs(P) > op_limit, for N windows       |
| uo[4]  | Peak current           | abs(i) > peak limit, on one sample     |
| uo[5]  | Thermal (inverse time) | accumulated excess of ms_i over pickup |

`uo[6]` is the OR of all faults and `uo[7]` toggles once per window.

After reset all protection is disabled until limits are loaded.

## How to test

Use a clock of up to 50 MHz. The serial port is SPI mode 0, with 24-bit frames
sent MSB first: 8-bit command, then 16-bit data. Keep `sck` at or below clk/8.
Hold `cs_n` low for at least 4 clocks before the first and after the last `sck`
edge, and keep it high for at least 40 clocks between frames.

| Command | Data                          | Example |
|---------|-------------------------------|---------|
| 0x01    | sample {v[7:0], i[7:0]}       |         |
| 0x02    | ov_limit (squared)            | 3433    |
| 0x03    | uv_limit (squared)            | 1526    |
| 0x04    | oc_limit (squared)            | 3000    |
| 0x05    | op_limit                      | 3815    |
| 0x06    | peak current limit            | 78      |
| 0x07    | debounce windows N (0 to 15)  | 8       |
| 0x08    | thermal pickup (squared)      | 858     |
| 0x09    | thermal heat limit / 256      | 668     |

1. Reset, then load the limits.
2. Send sine samples, 64 per cycle, with voltage amplitude 78 and current
   amplitude 39, current lagging by 6 samples. No fault should appear.
3. Raise the current amplitude to 94: the peak fault latches.
4. Pulse `fault_clear`, then hold the current amplitude at 63: the thermal
   fault latches after about 160 windows.

Readback: set `ui[5:4]` to choose ms_v (0), ms_i (1), real power (2, signed) or
heat[23:8] (3). The value is returned on `uio[0]` in the first 16 bits of the
next frame. Command 0x00 reads without changing anything.

## External hardware

A microcontroller or FPGA board to act as the serial master and supply samples
and limits. LEDs on `uo` are optional. Real measurements also need an ADC and
isolated voltage and current sensing, read by the microcontroller.
