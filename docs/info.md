<!---
This file is used to generate the Tiny Tapeout project datasheet.
-->

## Overview

The Compact RMS Power Monitor is a small digital protection core that accepts signed 8-bit voltage and current sample pairs over SPI. It evaluates the mean-square voltage and current over consecutive, non-overlapping windows of 16 samples and provides three sticky protection outputs: over-voltage (OV), under-voltage (UV), and over-current (OC).

This is the reduced-feature 1×1 implementation. Real-power measurement, peak-current protection, thermal/inverse-time protection, programmable debounce, and measurement readback are not included.

## Functional architecture

A single iterative shift/add multiplier is shared between the voltage-square and current-square operations. For each accepted sample pair:

```text
v_sq = abs(v) × abs(v)
i_sq = abs(i) × abs(i)
```

The squares are accumulated over 16 samples. The input range is signed 8-bit, so the absolute magnitude is 0–128 and the maximum square is 16384. A 19-bit accumulator is sufficient for a 16-sample sum.

The design does not calculate square roots. Limits are provided as mean-square values, and the accumulated sum is compared directly against the limit multiplied by 16:

| Protection | Trip condition |
|---|---|
| OV | `sum_v2 > ov_limit × 16` |
| UV | `sum_v2 < uv_limit × 16` |
| OC | `sum_i2 > oc_limit × 16` |

A value exactly equal to its programmed threshold does not trip. Each fault output is sticky until `fault_clear` or reset.

## Pinout

| Pin | Name | Description |
|---|---|---|
| `ui[0]` | `sck` | SPI serial clock |
| `ui[1]` | `cs_n` | SPI chip select, active low |
| `ui[2]` | `mosi` | SPI master-out, chip-in data |
| `ui[3]` | `fault_clear` | Clears all sticky trip flags |
| `ui[7:4]` | — | Unused |
| `uo[0]` | `trip_ov` | Over-voltage trip |
| `uo[1]` | `trip_uv` | Under-voltage trip |
| `uo[2]` | `trip_oc` | Over-current trip |
| `uo[3:5]` | — | Unused, driven low |
| `uo[6]` | `trip_any` | OR of the three trip flags |
| `uo[7]` | `window_toggle` | Toggles once per completed 16-sample window |
| `uio[7:0]` | — | Unused; output enables are low |

There is no serial output/readback signal.

## Serial protocol

SPI mode 0 is used. Each frame is 24 bits, most-significant bit first:

| Field | Width | Description |
|---|---:|---|
| Command | 8 bits | Operation selector |
| Data | 16 bits | Sample pair or threshold |

The serial clock should not exceed one eighth of the system clock. Allow at least four system-clock cycles of chip-select setup before the first rising SCK edge and at least four cycles after the last falling edge before releasing chip select. The input pins are synchronized internally.

| Command | Payload | Meaning |
|---|---|---|
| `0x01` | `{voltage[7:0], current[7:0]}` | Signed 8-bit voltage and current sample pair |
| `0x02` | `data[14:0]` | OV mean-square threshold |
| `0x03` | `data[14:0]` | UV mean-square threshold |
| `0x04` | `data[14:0]` | OC mean-square threshold |

Thresholds are unsigned 15-bit values from 0 to 32767 and are expressed in mean-square units. To specify a nominal RMS amplitude threshold, square that amplitude before programming it.

## Window processing

A complete measurement window contains 16 sample pairs. The controller processes voltage and current squares sequentially using the shared multiplier. Once the sixteenth sample has been accumulated, it checks OV, UV, and OC, clears the accumulators, and returns to sample acquisition. The window output toggles at completion of the sixteenth accumulation.

The SPI master should leave enough time between sample frames for the internal processing to complete. The supplied Cocotb testbench exercises the supported command set and the three protection conditions.

## Reset values

| Register | Reset value |
|---|---:|
| OV threshold | 32767 |
| UV threshold | 0 |
| OC threshold | 32767 |
| Trip flags | 0 |
| Window toggle | 0 |

The default OV and OC thresholds are above the maximum possible 16-sample mean-square value, and the default UV threshold is zero. Load application-specific thresholds before enabling the monitor in a system.

## Verification status

The implementation has passed the reported RTL regression, Tiny Tapeout precheck, detailed-routing DRC, antenna checks, and Magic DRC. The detailed post-route timing and physical-area/utilization figures, including report provenance and tool warnings, are documented in [`verification.md`](verification.md). Those values are tied to a specific implementation commit and workflow run; consult the verification report and the current GitHub Actions run before treating them as results for a newer commit.

## How to test

Run the RTL regression in the Tiny Tapeout test environment:

```sh
cd test
make -B
```

The GitHub Actions workflows also run RTL regression, documentation generation, and the ASIC hardening/GDS flow. Consult the workflow history for the status associated with a specific commit.

## External hardware and safety

A host microcontroller or FPGA is required to send samples and configure thresholds. The chip does not contain an ADC, voltage/current sensor, analog front end, or isolation circuitry. A real measurement system must provide correctly rated sensing, isolation, filtering, and sampling hardware.

This RTL block is not a certified safety device. Validate scaling, thresholds, latency, and fail-safe behaviour in the complete target system before relying on it for equipment protection.
