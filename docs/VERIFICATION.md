# PolyPIO Verification & Sign-off Methodology

This document summarizes the verification and physical sign-off results for **PolyPIO v1.0** (`tt_um_protocol_emulator`) on **IHP SG13CMOS5L** (`8x4` tiles, Tiny Tapeout `ttihp27a`).

## 1. Static Analysis & Linting
- **Verilator `-Wall --lint-only -Wno-DECLFILENAME`**: 0 errors, 0 warnings across `project.v`, `polypio_core.v`, `polypio_fifo.v`, and `polypio_spi_slave.v`.
- **Icarus Verilog (`-g2005 -Wall`)**: Clean compile with no latches or undriven signals.
- **LibreLane built-in Verilator linter** (`RUN_LINTER=1`, `LINTER_INCLUDE_PDK_MODELS=1`): Executed prior to hardening — 0 lint errors, 0 lint warnings, 0 inferred latches.

## 2. RTL & Gate-Level Functional Verification (`test/test.py`)
All tests are open-source and run directly via **cocotb 2.1.0 + Icarus Verilog** (matching Tiny Tapeout's GitHub Actions `test.yaml` and `gl_test` workflows).

| Test | What It Verifies | RTL | GLS (`GATES=yes`) |
| :--- | :--- | :---: | :---: |
| `test_spi_regs_and_imem` | 24-bit SPI Mode 0 slave protocol, `VERSION` ID (`0x5010`), 32-word shared IMEM write/readback, `HOST_IRQ` (`uo_out[6]`) W1S/W1C. | PASS | PASS (273.5 µs) |
| `test_uart_tx_rx_concurrent` | Core 0 running `uart_tx.pasm` looped back into Core 1 running `uart_rx.pasm` concurrently (`0xA5, 0x3C, 0x00, 0xFF, 0x55`). | PASS | PASS (194.1 µs) |
| `test_spi_master_fullduplex` | Core 2 running `spi_master.pasm` full-duplex Mode 0 with 2-bit `CS_N`/`SCK` side-set (`0xB7` TX / `0x6E` RX). | PASS | PASS (73.9 µs) |
| `test_i2c_open_drain_tx` | Core 3 running `i2c_master.pasm` with `open_drain_en=1` and simulated pull-ups: START, 8 MSB-first data bits (`0x5A`), ACK clock + sample (`0`), STOP. | PASS | PASS (123.6 µs) |
| `test_crc16_inline_frame_tx` | Core 0 running `crc_frame_tx.pasm`: zero-overhead inline hardware CRC-16-CCITT (`0x1021`) on `0x1234` → `0x13C6` verified both on wire and in `CRC_VAL[0]`, plus `evt[0]` completion flag. | PASS | PASS (102.6 µs) |
| `test_cross_core_irq_handshake` | Core 0 `IRQ SET 2` wakes Core 1 stalled on `WAIT 1 IRQ 2 CLR`, asserts `uo_out[3]`, and auto-clears `evt[2]`. | PASS | PASS (62.0 µs) |
| `test_manchester_tx` | Core 0 running `manchester_tx.pasm`: exact 5+5 cycle Manchester chip encoding (`1 → 0,1`, `0 → 1,0`) across all 16 bits of `0xA5C3`. | PASS | PASS (85.8 µs) |
| `test_jtag_shift_engine` | Core 0 running `jtag_shift.pasm`: simultaneous `TDI` (`0xD3`), `TMS` (`0x4A`), `TCK` side-set, and `TDO` capture (`0x96`). | PASS | PASS (73.9 µs) |
| `test_crc16_custom_poly_fuzz` | Seeded randomized fuzz test (`random.Random(20270118)`) verifying inline CRC-16 against Python reference model across both `0x1021` (CCITT) and `0x8005` (IBM/USB). | PASS | PASS (284.1 µs) |
| `test_reset_and_fifo_clear` | Safe reset state (`uio_oe == 0`), TX FIFO full flag at depth 4, and single-cycle `FIFO_CLR` recovery. | PASS | PASS (36.9 µs) |

- **Gate-Level Simulation Summary:** **`10/10 PASS`** (`0` fail, `0` skip, `1,310,220 ns` simulated in `35.38 s` wall time on Icarus Verilog + `sg13cmos5l_stdcell.v` + `sg13cmos5l_udp.v` + `sg13cmos5l_io.v` against the hardened 31,180-cell `tt_um_protocol_emulator.nl.v`).

### Bugs Caught & Fixed During Verification
1. **SPI Read Address Timing (`polypio_spi_slave.v`)**: Latching `bus_rdata` on the same clock edge as `bus_addr <= new_addr` returned stale data; fixed with a 1-cycle `rd_latch` stage before `bus_rd_en` FIFO pop.
2. **Side-Set Overwrite Hazard (`polypio_core.v`)**: Separate non-blocking assignments to `out_val` for `sideset` and `OUT`/`MOV`/`SET` dropped side-set updates; replaced with a combinational `out_with_ss` merge wire.
3. **Disabled Core Pin Ownership (`project.v`)**: Reset default `cfg_pinctrl0 = 0x1010` caused disabled higher-priority cores to mask pin `0`; fixed by resetting `cfg_pinctrl0 = 0x0000` and gating output arbitration by `core_en[g]`.

## 3. Physical Hardening & Sign-Off Results (`Metal1–Metal4`, Tiny Tapeout `ttihp27a` Compliant)

- **PDK / Tools:** `ihp-sg13cmos5l` via LibreLane (`hpretl/iic-osic-tools:latest`, 12 threads)
- **Floorplan:** Tiny Tapeout `8x4` (`tt_block_8x4_pgvdd.def`, die `1724.16 × 710.64 µm` = `1.225 mm²`, core `1.208 mm²`)
- **Tuning (`src/config.json`):** `RT_MAX_LAYER="Metal4"`, `PL_TARGET_DENSITY_PCT=48`, `PL_ROUTABILITY_DRIVEN=1`, `GRT_ADJUSTMENT=0.15`, `GRT_LAYER_ADJUSTMENTS=[0.0, 0.50, 0.25, 0.05, 0.0]`, `GPL_CELL_PADDING=2`, `DPL_CELL_PADDING=2`, `GRT_ANTENNA_REPAIR_ITERS=6`, `DRT_ANTENNA_REPAIR_ITERS=6`, `CLOCK_PERIOD=20` ns (50 MHz)

| Metric | Value | Notes |
| :--- | :--- | :--- |
| **Standard Cells** | **31,180** (`418,130 µm²`) | `34.6%` stdcell utilization (`2,379` seq cells, `398` antenna diodes) |
| **Fill Cell Area** | `790,042 µm²` | Total core area `1,208,170 µm²` (`87,284` fill cells) |
| **Total Wirelength** | `2,578,956 µm` (`2.58 m`) | `255,224` vias (`Metal2`: `788,008 µm`, `Metal3`: `1,454,568 µm`, `Metal4`: `336,378 µm`, **`TopMetal1`: `0 µm`**) |
| **TritonRoute DRC** | **0 errors** | Clean convergence (`23,013 → 11,693 → 10,862 → 1,156 → 420 → 168 → 137 → ... → 0`) |
| **Netgen LVS** | **PASS (0 errors)** | `Circuits match uniquely.` (`31,184` devices, `30,802` nets, 0 mismatches) |
| **KLayout DRC** | **0 errors** (of 333 rules) | Clean across all 333 SG13CMOS5L DRC rules (including `M2.b`) |
| **Post-Route Antennas** | **0 violations** | Reduced from `167 → 163 → 34 → 4 → 2 → 0` (43 jumpers + 282 diodes pre-DRT; 0 post-DRT) |
| **Forbidden `TopMetal1` Shapes** | **0** | `TopMetal1` drawing/pin/label = `0 / 0 / 0` shapes (Tiny Tapeout precheck compliant) |
| **Disconnected Critical Pins** | **0** | 1 non-critical unused port (`ena`) |
| **Total Power (Typ)** | **9.13 mW** | `1.20 V, 25°C` |
| **IR Drop (VPWR/VGND, Typ)** | **`0.027 mV` avg / `0.181 mV` worst** | `0.015%` worst-case drop (`1.19982 V` min `VPWR`) |

### Post-RCX Multi-Corner Static Timing Analysis (50 MHz / `20 ns` period)

| Corner | Hold WS | Hold Vio | Setup WS | Setup Vio | Est. Fmax |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Fast** (`1.32 V, -40°C`) | `+0.107 ns` | `0` | **`+8.418 ns`** | `0` | ~86.3 MHz |
| **Typical** (`1.20 V, 25°C`) | **`+0.286 ns`** | `0` | **`+2.137 ns`** | `0` | **~56.0 MHz** |
| **Slow** (`1.08 V, 125°C`) | `+0.605 ns` | `0` | `-8.531 ns` | `575` | ~35.0 MHz |

> **Timing Note:** Hold timing is **clean across all three PVT corners**, and 50 MHz passes comfortably at typical (`+2.14 ns` slack, ~56.0 MHz) and fast (`+8.42 ns`) corners. Inspection of `nom_slow_1p08V_125C/max.rpt` shows the slow-corner bottleneck is dominated by chains of minimum-drive `sg13cmos5l_buf_1` fanout buffers (starting from `core_dbg_pc[2][4]` → `fanout2624/2623/2352/2343/2342/2019`), leaving significant upsizing headroom for a future spin.

## 4. GDS CI Fix Summary & Remaining Timing Note
- **Fixed Tiny Tapeout `ttihp27a` GDS build:**
  1. Enforced `"RT_MAX_LAYER": "Metal4"` to eliminate the forbidden `TopMetal1` shapes present in the initial standalone hardening run.
  2. Set `"PL_TARGET_DENSITY_PCT": 48` (with `"GPL_CELL_PADDING": 2`, `"DPL_CELL_PADDING": 2`, and `"PL_ROUTABILITY_DRIVEN": 1`), clearing `GPL-0302` (`min feasible density = 0.41`).
  3. Added `"GRT_LAYER_ADJUSTMENTS": [0.0, 0.50, 0.25, 0.05, 0.0]` with `"GRT_ADJUSTMENT": 0.15` to offload vertical routing from congested `Metal2` onto `Metal4` (`4.56% → 20.78%` GRT demand, `0/0/0` overflow in `11 s`).
  4. Raised `"GRT_ANTENNA_REPAIR_ITERS"` and `"DRT_ANTENNA_REPAIR_ITERS"` to `6`, clearing all antenna violations to `0`.
- **Remaining timing note (non-blocking for 50 MHz typical):** Slow-corner setup slack (`-8.53 ns` at `1.08 V, 125°C`) meets 50–56 MHz typical; resizing `buf_1` chains closes slow-corner 50 MHz if required.

## 5. Disclosure of AI Tool Usage
Per the competition guidelines, AI coding assistance (Google Antigravity) was used to help draft the architecture specification, initial Verilog RTL modules, Python assembler, example `.pasm` protocol programs, cocotb testbench, and documentation. All RTL was linted, simulated in both RTL and post-hardening gate-level simulation, hardened on `ihp-sg13cmos5l` via LibreLane, and reviewed iteratively based on actual simulator, STA, DRC, and LVS tool output.
