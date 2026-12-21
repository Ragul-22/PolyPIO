# Verification & Sign-Off Reports (`polypio_run3_drt`)

This folder contains the exact simulation logs, testbench results, and physical sign-off reports for **PolyPIO v1.0** (`tt_um_protocol_emulator`) on **IHP SG13CMOS5L** (`8x4` tiles, Tiny Tapeout `ttihp27a`).

| File | Description | Key Result |
| :--- | :--- | :--- |
| `rtl_test_log.txt` | Full cocotb + Icarus Verilog RTL simulation log | **10 / 10 PASS** (`2.11 s`) |
| `rtl_results.xml` | JUnit XML output from RTL cocotb run | `TESTS=10 PASS=10 FAIL=0` |
| `gls_test_log.txt` | Full Gate-Level Simulation log (`GATES=yes`, 31,124-cell `nl.v` + `sg13cmos5l_stdcell.v`) | **10 / 10 PASS** (`35.43 s`) |
| `sta_summary.rpt` | Post-RCX multi-corner STA summary (`20 ns` / 50 MHz) | Typ `+3.77 ns`, Fast `+9.39 ns`, Slow `-5.86 ns`; Hold `0` vio all corners |
| `sta_typ_max_top.rpt` | Typical-corner (`1.20 V, 25°C`) critical setup path | Est. Fmax ~**61.6 MHz** |
| `sta_slow_max_top.rpt` | Slow-corner (`1.08 V, 125°C`) critical setup path | Shows `buf_1` fanout chain bottleneck |
| `sta_fast_min_top.rpt` | Fast-corner (`1.32 V, -40°C`) critical hold path | `+0.108 ns` slack |
| `lvs_summary.txt` | Netgen LVS result summary | **PASS** — `Circuits match uniquely.` (`0` errors) |
| `lvs.netgen.rpt` | Full Netgen LVS comparison report | `0` device/net/pin/property mismatches |
| `drc_klayout_summary.json` | KLayout DRC rule-by-rule breakdown (333 rules) | `1` marginal `M2.b` corner-spacing item (`0.2099 µm` vs `0.210 µm`) |
| `drc.klayout.lyrdb` | KLayout DRC marker database (openable in KLayout) | Marker at `(94.185, 465.59) \| (93.98, 465.635)` |
| `antenna_summary.rpt` | Post-route OpenROAD antenna check summary | `2` marginal Metal3 pins (`1.07×`, `1.01×`) |
| `final_metrics.json` | Complete LibreLane final sign-off metrics JSON | `31,124` stdcells, `34.6%` util, `9.13 mW`, `0.01%` IR drop |
