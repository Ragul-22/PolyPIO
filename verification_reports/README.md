# Verification & Sign-Off Reports (`Metal1–Metal4`, Tiny Tapeout `ttihp27a`)

This folder contains the exact simulation logs, testbench results, and physical sign-off reports for **PolyPIO v1.0** (`tt_um_protocol_emulator`) on **IHP SG13CMOS5L** (`8x4` tiles, Tiny Tapeout `ttihp27a`), routed strictly on **`Metal1–Metal4`** (`0` `TopMetal1` shapes).

| File | Description | Key Result |
| :--- | :--- | :--- |
| `rtl_test_log.txt` | Full cocotb + Icarus Verilog RTL simulation log | **10 / 10 PASS** (`2.15 s`) |
| `rtl_results.xml` | JUnit XML output from RTL cocotb run | `TESTS=10 PASS=10 FAIL=0` |
| `gls_test_log.txt` | Full Gate-Level Simulation log (`GATES=yes`, 31,180-cell `nl.v` + `sg13cmos5l_stdcell.v`) | **10 / 10 PASS** (`35.38 s`) |
| `sta_summary.rpt` | Post-RCX multi-corner STA summary (`20 ns` / 50 MHz) | Typ `+2.14 ns`, Fast `+8.42 ns`, Slow `-8.53 ns`; Hold `0` vio all corners |
| `sta_typ_max_top.rpt` | Typical-corner (`1.20 V, 25°C`) critical setup path | Est. Fmax ~**56.0 MHz** |
| `sta_slow_max_top.rpt` | Slow-corner (`1.08 V, 125°C`) critical setup path | Shows `buf_1` fanout chain bottleneck |
| `sta_fast_min_top.rpt` | Fast-corner (`1.32 V, -40°C`) critical hold path | `+0.107 ns` slack |
| `lvs_summary.txt` | Netgen LVS result summary | **PASS** — `Circuits match uniquely.` (`0` errors) |
| `lvs.netgen.rpt` | Full Netgen LVS comparison report | `0` device/net/pin/property mismatches (`31,184` devices, `30,802` nets) |
| `drc_klayout_summary.json` | KLayout DRC rule-by-rule breakdown (333 rules) | **`0` errors** (`total: 0`) |
| `drc.klayout.lyrdb` | KLayout DRC marker database (openable in KLayout) | Clean — `0` violation items |
| `antenna_summary.rpt` | Post-route OpenROAD antenna check summary | **`0` violations** |
| `final_metrics.json` | Complete LibreLane final sign-off metrics JSON | `31,180` stdcells, `34.6%` util, `9.13 mW`, `0.181 mV` worst IR drop |
