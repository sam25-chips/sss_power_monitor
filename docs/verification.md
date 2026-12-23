# 1×1 Implementation — Verification and Physical Results

## Report provenance

The numerical results below were extracted from the uploaded Tiny Tapeout/OpenROAD reports for implementation commit [`b1d974839eaecf98cf2d05801a1f213a172fefc5`](https://github.com/sam25-chips/sss_power_monitor/commit/b1d974839eaecf98cf2d05801a1f213a172fefc5), which was promoted to `main` without changing the RTL or physical-design configuration.

- GDS workflow: [run 51278868623](https://github.com/sam25-chips/sss_power_monitor/actions/runs/51278868623)
- RTL regression: [run 51278868592](https://github.com/sam25-chips/sss_power_monitor/actions/runs/51278868592)
- Documentation build: [run 51278868584](https://github.com/sam25-chips/sss_power_monitor/actions/runs/51278868584)
- PDK: IHP SG13CMOS5L
- Configured tile size: 1×1
- Configured clock: 50 MHz (20 ns period)

These are implementation-flow measurements, not silicon measurements. Re-run the workflows after any RTL, constraint, PDK, or floorplan change. The post-promotion `main` GDS run is tracked separately in the repository Actions page.

## Physical area and utilization

Values below are from the final OpenROAD RC extraction metrics:

| Metric | Reported value |
|---|---:|
| Die area | 31,318.4 µm² |
| Core area | 28,941.5 µm² |
| Standard-cell instance area | 25,541.3 µm² |
| Final standard-cell utilization | 88.25% |
| Standard-cell instances | 1,618 |
| I/O count | 45 |
| Macro instances | 0 |

**Utilization definition:** 88.25% is the reported standard-cell instance area divided by the core area at the final RC-extraction stage. It is not the die-area percentage, and it should not be confused with the earlier placement-stage utilization.

## Post-route timing

The following values are from the final post-route STA summary across the reported PVT corners:

| Check | Worst slack | Total negative slack | Violating paths |
|---|---:|---:|---:|
| Setup | +13.2086 ns | 0.0000 ns | 0 |
| Hold | +0.1058 ns | 0.0000 ns | 0 |

The limiting setup slack is from the slow corner (1.08 V, 125 °C); the limiting hold slack is from the fast corner (1.32 V, −40 °C). The final post-route summary reports zero setup and zero hold violations at all listed corners.

Do not quote intermediate pre-route timing as the final result. Earlier placement/CTS stages showed hold violations; the final routed/post-route timing summary shows those were repaired.

## DRC, antenna, and precheck results

| Check | Final reported result |
|---|---:|
| Detailed-routing DRC errors, final routing iteration | 0 |
| OpenROAD antenna-violating nets | 0 |
| OpenROAD antenna-violating pins | 0 |
| Magic DRC count | 0 |
| Tiny Tapeout precheck cases | 10 passed, 0 failed |
| OpenROAD flow errors in final RC extraction metrics | 0 |

The detailed router reduced its DRC count across routing iterations (626 → 358 → 307 → 25 → 0). The final iteration, not the initial routing count, is the result reported above.

The Tiny Tapeout precheck artifact reports passing checks for pin-label overlap, SG13CMOS5L KLayout DRC, zero-area geometry, KLayout checks, pin checks, boundary checks, layer checks, cell-name checks, analog-pin checks, and Verilog syntax.

## Warnings and interpretation

A clean pass does not mean every tool emitted zero warnings:

- Verilator emitted one `WIDTHEXPAND` warning on the 15-bit concatenation assigned to the 16-bit `mul_next` wire, plus two `UNUSEDSIGNAL` warnings (unused input bits and an unused multiplier-sum bit).
- Detailed routing emitted seven `DRT-0349` PDK/LEF warnings because `LEF58_ENCLOSURE` without `CUTCLASS` is unsupported by the router and skipped.
- The detailed-routing metrics report zero flow errors; the final route DRC count is zero. The Magic DRC report says `COUNT: 0`.

These warnings are recorded rather than silently represented as “zero warnings.” The width-expansion warning should be reviewed if the multiplier RTL is modified; this report does not claim that lint is warning-free.

## Reproducing and reviewing the results

1. Open the [GDS workflow](https://github.com/sam25-chips/sss_power_monitor/actions/workflows/gds.yaml) and select the run for the commit under review.
2. Download its `GDS_logs` artifact to inspect OpenROAD stage metrics, the post-route STA summary, detailed-routing metrics, and Magic DRC report.
3. Download its `precheck_reports` artifact to inspect the Tiny Tapeout precheck results.
4. Open the [RTL test workflow](https://github.com/sam25-chips/sss_power_monitor/actions/workflows/test.yaml) for the Cocotb regression and uploaded test results.

A later build supersedes these figures. Always identify the commit SHA and workflow run when quoting physical metrics.
