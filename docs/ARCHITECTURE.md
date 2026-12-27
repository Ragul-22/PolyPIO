# PolyPIO — 4-Core Programmable Protocol Emulator ASIC

Target: **IHP SG13CMOS5L** (Tiny Tapeout `8x4` tiles, ~1.0 mm², ~32K stdcells budget, target clock 50–60 MHz).

## Overview

**PolyPIO** is a general-purpose, post-fabrication reprogrammable protocol emulator designed for hardware debugging, reverse engineering, and bit-banging serial protocols with single-cycle determinism.

Inspired by RP2040 PIO and TI PRU, PolyPIO adds several architectural improvements tailored for compact ASIC protocol emulation:

1. **4 concurrent 16-bit protocol engines** sharing a **32 × 16-bit instruction memory** (parameterizable `IMEM_DEPTH`), with per-core `pc_base`, `wrap_bottom`, and `wrap_top`.
2. **Fractional clock divider (12.4 fixed-point)** per core — accurately generates standard UART baud rates (9600, 115200, 921600), SPI clocks, I2C (100/400 kHz), LS USB (1.5 Mbps), or 10BASE-T-rate timing from a single 60 MHz clock.
3. **Hardware `EDGE` wait instruction** — wait directly on rising or falling edges without wasting instructions on polling loops.
4. **Per-core inline CRC-16/LFSR engine** — shares a configurable 16-bit polynomial (`CRC_POLY`), fed automatically on `IN`/`OUT` shifts when enabled (`CRC_IN_EN`/`CRC_OUT_EN`), supporting MSB-first or LSB-first modes and `0x0000`/`0xFFFF` seeding.
5. **Cross-core event/IRQ matrix** — 4 shared sticky event flags (`evt[3:0]`) allow cores to pipeline tasks (e.g., Core 0 decodes line coding → Core 1 frames & checks CRC → Core 2 buffers to host).
6. **True open-drain & bidirectional pin control** across `uio[7:0]`, plus dedicated read/write access to `ui_in`/`uo_out`, with single-clock synchronized **4-wire Host SPI control** (no CDC clock domain issues).

---

## Tiny Tapeout Pinout (24 digital pins)

| Pin | Direction | Function |
| :--- | :--- | :--- |
| `ui_in[0]` | Input | `HOST_SCK` (SPI Mode 0 clock, max `clk / 6`; also readable on `in_bus[0]`) |
| `ui_in[1]` | Input | `HOST_MOSI` (SPI data in; also readable on `in_bus[1]`) |
| `ui_in[2]` | Input | `HOST_CS_N` (SPI chip select, active low; also readable on `in_bus[2]`) |
| `ui_in[7:3]` | Input | Protocol inputs (`in_bus[7:3]`) |
| `uo_out[5:0]` | Output | Protocol outputs (`out_bus[5:0]`) |
| `uo_out[6]` | Output | `HOST_IRQ` (OR of enabled `evt[3:0]` and optional RX-FIFO-non-empty) |
| `uo_out[7]` | Output | `HOST_MISO` (SPI data out, driven when `HOST_CS_N == 0`, else `0`) |
| `uio[7:0]` | Bidir | Protocol bidirectional pins (`in_bus[15:8]`, `out_bus[15:8]`, `uio_oe[7:0]`) |

`clk` and `rst_n` are the standard Tiny Tapeout clock and active-low reset. All flops reset cleanly to known states on `!rst_n`, with `uio_oe = 8'h00` (all bidirectional pins high-Z).

> **Note:** Internal `in_bus[15:0]` passes through a 2-FF synchronizer by default to prevent metastability. Per-core `CTRL[15:12]` allows bypassing the synchronizer for ultra-low-latency synchronous protocols.

---

## Pin Arbitration Across Cores

Each core drives a 16-bit `out_val` and an 8-bit `dir_val` (`uio_oe` for `out_bus[15:8]`). Each core owns the pins configured in its `OUT`, `SET`, and `SIDESET` windows:

- For each pin `p`:
  - `uio_oe[p-8]` (for `p >= 8`): if any core owns pin `p`, priority resolves `dir_val` (Core 3 highest → Core 0 lowest), or `open_drain_en` forces `out_val = 0` and uses `dir_val` as inverted output (`~bit` drives low / releases high-Z).
  - `out_bus[p]`: driven by the highest-priority core whose `OUT`, `SET`, or `SIDESET` mask includes pin `p` (defaults to `0` if unowned).

---

## 16-Bit Instruction Set (ISA)

Every instruction is 16 bits wide:

```
[15:13]  OP             (3 bits)
[12:8]   SIDESET/DELAY  (5 bits: top SIDESET_BITS = sideset value, remaining = delay 0..2^(5-S)-1)
[7:0]    OP ARGUMENTS   (8 bits)
```

- When `SIDESET_BITS > 0`, every executed instruction drives the top `SIDESET_BITS` of `[12:8]` onto `sideset_base + [0..sideset_cnt-1]` (when `sideset_cnt > 0`).
- Delay cycles execute *after* the instruction takes effect (at the core's clock-divider tick rate).

### Opcodes

| `OP` | Mnemonic | `[7:5]` | `[4:0]` | Semantics |
| :--- | :--- | :--- | :--- | :--- |
| `000` | `JMP` | `COND[2:0]` | `TARGET[4:0]` | Jump to `(pc_base + TARGET) & (IMEM_DEPTH-1)` if condition holds. `COND`: `000` always, `001` `!X`, `010` `X--` (jump if pre-dec X!=0), `011` `!Y`, `100` `Y--`, `101` `X!=Y`, `110` `PIN` (`in_bus[jmp_pin]`), `111` `!OSRE` (`out_cnt < pull_thresh`). |
| `001` | `WAIT` | `POL`, `SRC[1:0]` | `IDX[4:0]` | Stall until condition matches `POL`. `SRC`: `00` GPIO `in_bus[IDX[3:0]] == POL`; `01` IRQ `evt[IDX[1:0]] == POL` (clears flag if `IDX[4]`=1 and match); `10` EDGE on `in_bus[(in_base + IDX[0]) & 15]` (`POL=1` rising, `POL=0` falling); `11` FIFO (`IDX[0]=0`: `!tx_empty`, `IDX[0]=1`: `!rx_full`, inverted if `POL=0`). |
| `010` | `IN` | `SRC[2:0]` | `CNT[4:0]` | Shift `N` bits (`0` → 16, else `1..16`) into `ISR` (`in_shiftdir`: `0`=right, `1`=left). If `CRC_IN_EN`, feeds shifted bits into CRC-16. Auto-pushes to RX FIFO if `autopush && in_cnt >= push_thresh` (stalls if RX full). `SRC`: `000` PINS, `001` X, `010` Y, `011` NULL, `100` ISR, `101` OSR, `110` CRC, `111` STATUS (`16'hFFFF` if `rx_lvl < CNT[2:0]` when `CNT[3]=0`, or `tx_lvl < CNT[2:0]` when `CNT[3]=1`). |
| `011` | `OUT` | `DST[2:0]` | `CNT[4:0]` | Shift `N` bits (`0` → 16, else `1..16`) out of `OSR` (`out_shiftdir`: `0`=right, `1`=left). If `CRC_OUT_EN`, feeds shifted bits into CRC-16. Auto-pulls from TX FIFO if `autopull && out_cnt >= pull_thresh` (stalls if TX empty). `DST`: `000` PINS, `001` X, `010` Y, `011` NULL, `100` PINDIRS, `101` PC, `110` ISR, `111` NOP/EXEC_RSVD. |
| `100` | `PUSH`/`PULL` | `TYPE`, `IF`, `BLK` | `00000` | `TYPE=0` **PUSH**: push `ISR` to RX FIFO, clear `ISR` & `in_cnt` (conditional on `in_cnt >= push_thresh` if `IF=1`; stalls if full and `BLK=1`). `TYPE=1` **PULL**: pull TX FIFO to `OSR`, clear `out_cnt` (conditional on `out_cnt >= pull_thresh` if `IF=1`; stalls if empty and `BLK=1`; copies `X` to `OSR` if empty and `BLK=0`). |
| `101` | `MOV` | `DST[2:0]`, `OP[1:0]` | `SRC[2:0]` | `DST = op(SRC)`. `OP`: `00` copy, `01` bitwise NOT, `10` 16-bit reverse, `11` byte-swap. `DST`: `000` PINS, `001` X, `010` Y, `011` PINDIRS, `100` CRC (write seeds CRC), `101` PC, `110` ISR, `111` OSR. `SRC`: `000` PINS, `001` X, `010` Y, `011` NULL, `100` STATUS, `101` CRC, `110` ISR, `111` OSR. |
| `110` | `IRQ` | `CLR`, `WAIT`, `REL` | `IDX[4:0]` | `idx = REL ? (IDX[1:0] + CORE_ID) : IDX[1:0]`. If `CLR=1`, clears `evt[idx]`. Else sets `evt[idx]` (and if `WAIT=1`, stalls until cleared by another core or host). |
| `111` | `SET` | `DST[2:0]` | `DATA[4:0]` | Write 5-bit immediate `DATA`. `DST`: `000` PINS, `001` X (`{11'b0, DATA}`), `010` Y (`{11'b0, DATA}`), `011` CRC_CTRL (`[0]`=`crc_in_en`, `[1]`=`crc_out_en`, `[2]`=`crc_clear` pulse, `[3]`=`crc_msb_first`, `[4]`=`crc_out_shift_pin_mode` reserved), `100` PINDIRS, `101` X_ADD (`X = X + DATA`), `110` X_HI (`X = {DATA, X[10:0]}`), `111` Y_HI (`Y = {DATA, Y[10:0]}`). |

> **CRC-16 Tip:** For a 16-bit packet payload, `SET CRC_CTRL, 0b1010` (clear + `crc_out_en` + MSB-first) before shifting data out with `OUT` automatically computes the CRC-16 in hardware at zero cycle overhead. `MOV OSR, CRC` followed by `OUT PINS, 16` transmits it immediately!

---

## Host SPI Slave Protocol

SPI **Mode 0** (`CPOL=0`, `CPHA=0`), MSB-first, 24-bit frame while `HOST_CS_N == 0`:

1. **Command byte** (bits `[23:16]`): `[7]` = `WE` (`1` write, `0` read), `[6:0]` = `ADDR` (`0x00..0x7F`).
2. **Data word** (bits `[15:0]`):
   - Write: host sends 16-bit data; committed on bit 23 rising SCK.
   - Read: chip latches read data right after bit 7 (end of command byte) and shifts out MSB-first on `HOST_MISO` during bits `[15:0]`. (Note: reading `RX_FIFO` pops the head entry after the word is latched.)

### Register Map

| Address | Name | Access | Description |
| :--- | :--- | :--- | :--- |
| `0x00..0x1F` | `IMEM[0..31]` | RW | Shared 32 × 16-bit instruction memory (`IMEM_DEPTH = 32`) |
| `0x40` | `CTRL` | RW | `[3:0]` core enable, `[7:4]` core soft-reset pulse (WO), `[11:8]` FIFO clear pulse (WO), `[15:12]` bypass input 2-FF sync |
| `0x41` | `IRQ` | RW | `[3:0]` `evt[3:0]` (R: status, W1C), `[7:4]` W1S `evt[3:0]`, `[11:8]` `irq_en[3:0]` for `HOST_IRQ`, `[12]` `rx_irq_en` |
| `0x42` | `CRC_POLY` | RW | Shared 16-bit CRC polynomial (default `16'h1021` CCITT) |
| `0x43` | `STATUS` | RO | `[3:0]` TX empty, `[7:4]` TX full, `[11:8]` RX empty, `[15:12]` RX full |
| `0x44` | `VERSION` | RO | `16'h5010` (PolyPIO v1.0) |
| `0x48..0x4B` | `TX_FIFO[0..3]` | RW | W: push 16-bit word; R: `{12'b0, tx_level[3:0]}` |
| `0x4C..0x4F` | `RX_FIFO[0..3]` | RO | R: pop 16-bit word (`0` if empty) |
| `0x50+6c+0` | `CORE[c].CLKDIV` | RW | `[15:4]` int div (`0`/`1` = ÷1), `[3:0]` frac div (1/16ths) |
| `0x50+6c+1` | `CORE[c].EXECCTRL` | RW | `[5:0]` `wrap_bottom`, `[11:6]` `wrap_top`, `[15:12]` `jmp_pin[3:0]` |
| `0x50+6c+2` | `CORE[c].PINCTRL0` | RW | `[3:0]` `out_base`, `[7:4]` `out_cnt` (0..8), `[11:8]` `set_base`, `[15:12]` `set_cnt` (0..5) |
| `0x50+6c+3` | `CORE[c].PINCTRL1` | RW | `[3:0]` `in_base`, `[7:4]` `sideset_base`, `[10:8]` `sideset_cnt` (0..3), `[12:11]` `sideset_bits` (0..3) |
| `0x50+6c+4` | `CORE[c].SHIFTCTRL` | RW | `[0]` `in_shiftdir`, `[1]` `out_shiftdir`, `[2]` `autopush`, `[3]` `autopull`, `[8:4]` `push_thresh` (`0`→16), `[13:9]` `pull_thresh` (`0`→16), `[14]` `open_drain_en`, `[15]` `crc_init_ones` |
| `0x50+6c+5` | `CORE[c].MISC` | RW | W: `[4:0]` `pc_base`, `[6]` force load `PC = pc_base`. R: `{1'b0, live_pc[4:0], 2'b0, stalled, 2'b0, pc_base[4:0]}` |
| `0x68..0x6B` | `CRC_VAL[0..3]` | RO | Live 16-bit CRC accumulator for core `c` |

Default reset values for each core: `CLKDIV = 16'h0010` (÷1.0), `wrap_bottom = 0`, `wrap_top = 31`, `push_thresh = 0` (16), `pull_thresh = 0` (16), `out_cnt = 0`, `set_cnt = 0`, `sideset_bits = 0`, `sideset_cnt = 0` (no pins claimed until configured).
