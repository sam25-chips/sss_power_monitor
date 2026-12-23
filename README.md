# Compact RMS Power Monitor — Tiny Tapeout 1×1

[![RTL tests](https://github.com/sam25-chips/sss_power_monitor/actions/workflows/test.yaml/badge.svg?branch=experimental%2F1x1-serial-core)](https://github.com/sam25-chips/sss_power_monitor/actions/workflows/test.yaml)
[![GDS build](https://github.com/sam25-chips/sss_power_monitor/actions/workflows/gds.yaml/badge.svg?branch=experimental%2F1x1-serial-core)](https://github.com/sam25-chips/sss_power_monitor/actions/workflows/gds.yaml)
[![Documentation](https://github.com/sam25-chips/sss_power_monitor/actions/workflows/docs.yaml/badge.svg?branch=experimental%2F1x1-serial-core)](https://github.com/sam25-chips/sss_power_monitor/actions/workflows/docs.yaml)

A compact, SPI-programmed digital protection block for signed 8-bit voltage and current samples. The 1×1 implementation calculates voltage and current mean-square values over non-overlapping 16-sample windows and latches over-voltage, under-voltage, and over-current trips.

> **Implementation scope:** This 1×1 area-optimized branch intentionally contains a reduced feature set. It does not implement real-power measurement, peak-current protection, thermal/inverse-time protection, programmable debounce, or measurement readback. The original 2×2 implementation is preserved on `main`.

## Features

- SPI-mode-0 input for signed 8-bit voltage and current samples.
- One iterative shift/add multiplier shared between voltage-square and current-square calculations.
- Independent programmable mean-square thresholds for OV, UV, and OC.
- Non-overlapping 16-sample measurement windows.
- Sticky trip flags, cleared by the dedicated `fault_clear` input.
- Window-complete toggle output.
- No external SRAM, ADC, or analog front end is included.

## Architecture

For each accepted sample pair, the controller computes:

```text
v_sq = abs(v) × abs(v)
i_sq = abs(i) × abs(i)
```

The two square operations use the same iterative multiplier. Their results are accumulated separately for 16 samples:

```text
sum_v2 = Σ(v_sq),  sum_i2 = Σ(i_sq)
mean_v2 = sum_v2 / 16
mean_i2 = sum_i2 / 16
```

The implementation avoids a divider and square-root unit. Instead of calculating a square root to recover RMS amplitude, it compares each accumulated sum directly with its programmed mean-square threshold multiplied by 16:

- OV: `sum_v2 > ov_limit × 16`
- UV: `sum_v2 < uv_limit × 16`
- OC: `sum_i2 > oc_limit × 16`

Equality does not trigger a fault. Each trip remains asserted until `fault_clear` is asserted or reset is applied.

## Pinout

| Signal | Direction | Function |
|---|---|---|
| `ui[0]` | Input | SPI serial clock (`sck`) |
| `ui[1]` | Input | SPI chip select, active low (`cs_n`) |
| `ui[2]` | Input | SPI data input (`mosi`) |
| `ui[3]` | Input | Synchronous-to-core fault clear (internally synchronized) |
| `ui[7:4]` | Input | Unused |
| `uo[0]` | Output | Latched over-voltage trip |
| `uo[1]` | Output | Latched under-voltage trip |
| `uo[2]` | Output | Latched over-current trip |
| `uo[3:5]` | Output | Unused; driven low |
| `uo[6]` | Output | OR of OV, UV, and OC trip flags |
| `uo[7]` | Output | Toggles once per completed 16-sample window |
| `uio[7:0]` | Bidirectional | Unused; output enables are low |

There is no MISO/readback path in this reduced implementation. `uio_oe` is always zero.

## SPI protocol

The interface uses SPI mode 0 (idle-low clock, data captured on rising edges). Each transaction is exactly 24 bits, most-significant bit first:

| Bits | Meaning |
|---|---|
| [23:16] | 8-bit command |
| [15:0] | 16-bit data field |

Keep `sck` at or below `clk/8`. Allow at least four system-clock cycles of chip-select setup before the first SCK rising edge and at least four cycles after the final SCK falling edge before deasserting chip select. The RTL synchronizes the external serial/control inputs.

### Commands

| Command | Data field | Description |
|---|---|---|
| `0x01` | `{voltage[7:0], current[7:0]}` | Submit one signed sample pair |
| `0x02` | `data[14:0]` | Program OV mean-square threshold |
| `0x03` | `data[14:0]` | Program UV mean-square threshold |
| `0x04` | `data[14:0]` | Program OC mean-square threshold |

Voltage and current samples are signed 8-bit two's-complement values. For example, a sample pair with voltage = -12 and current = 25 is encoded as:

```text
command = 0x01
data    = 0xF419
```

Thresholds are unsigned 15-bit mean-square values (0–32767); they are **not** RMS amplitudes. For a desired RMS threshold, program its square. The hardware compares the sum of 16 squares against 16 times the programmed threshold.

### Reset defaults

| Threshold | Reset value | Behaviour |
|---|---:|---|
| OV | 32767 | Effectively disabled for the supported input range |
| UV | 0 | Effectively disabled |
| OC | 32767 | Effectively disabled for the supported input range |

All trip flags reset low. Program thresholds before relying on protection outputs.

## Window and timing behaviour

- A window contains 16 accepted sample pairs.
- Windows are non-overlapping.
- Each sample is processed serially by the shared multiplier and accumulator datapath.
- After the 16th sample has been accumulated, the controller evaluates OV, UV, and OC in sequence.
- The accumulators are cleared after the checks; the next window then begins.
- `uo[7]` toggles once when the 16th sample is accumulated.
- A sample frame is acted on only when the controller is idle. The SPI master should send sample frames at a rate that allows the preceding sample to finish; the provided regression test uses a substantial inter-frame gap.

## Fault clearing

Drive `ui[3]` high long enough to pass through the input synchronizer to clear all three sticky trip flags. This input clears the trip flags only; it does not serve as a reset for the SPI interface or measurement controller. A low pulse that is too short to be sampled may not be detected.

## Verification and physical implementation

The repository CI runs:
- Cocotb RTL regression for nominal operation and each retained protection function.
- Tiny Tapeout documentation generation.
- The ASIC hardening/GDS workflow for the configured 1×1 tile.

See the [latest branch workflow runs](https://github.com/sam25-chips/sss_power_monitor/actions?query=branch%3Aexperimental%2F1x1-serial-core) for the exact commit and status. Do not treat an RTL pass alone as proof of physical fit; the GDS workflow must also complete successfully.

## Limitations and intended use

This block is a digital sample-processing and thresholding core, not a complete mains or industrial power meter. Real-world deployment requires appropriately rated voltage/current sensors, isolation, analog conditioning, anti-alias filtering, and an ADC or external sampling device. The design does not provide electrical isolation or certify safety protection. Validate thresholds, sample scaling, latency, and fault response in the target system before use.

## Repository layout

- `src/tt_um_power_monitor.v` — synthesizable RTL.
- `test/test.py` — Cocotb functional regression.
- `docs/info.md` — Tiny Tapeout project datasheet content.
- `info.yaml` — project metadata, tile size, and pin labels.

## Build and test

The GitHub Actions workflows are the canonical CI path. For local RTL testing in the Tiny Tapeout test environment:

```sh
cd test
make -B
```

See [test/README.md](test/README.md) for simulator setup and gate-level test instructions.

## Branches

- `experimental/1x1-serial-core` — reduced-feature 1×1 implementation.
- `main` — preserved 2×2 baseline.
