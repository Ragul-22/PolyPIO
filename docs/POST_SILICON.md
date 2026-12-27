# PolyPIO Post-Silicon Validation & Bring-Up Guide

Target board: **Tiny Tapeout Demo Board (RP2350 host, 3.3 V I/O, 50 MHz nominal / ~56 MHz est. typical Fmax)**.

> **Important Note on Physical Pin Placement:** On the Tiny Tapeout CMOS5L shuttle, physical pin coordinates around the `8x4` macro boundary are **fixed by `tt_block_8x4_pgvdd.def`** so the chip connects to the shuttle mux. Logical pins are grouped cleanly on the header for easy oscilloscope/logic-analyzer probing:
> - **Inputs (`ui[7:0]`):** `ui[2:0]` = Host SPI (`SCK`, `MOSI`, `CS_N`), `ui[7:3]` = Protocol inputs.
> - **Outputs (`uo[7:0]`):** `uo[5:0]` = Protocol outputs, `uo[6]` = `HOST_IRQ`, `uo[7]` = `HOST_MISO`.
> - **Bidirectional (`uio[7:0]`):** Open-drain/bidir protocol bus (I2C, SWD, JTAG, SPI, UART).

For standalone non-TT visualization (inputs West, outputs East, `uio` South, `clk/rst_n/ena` North), see [openroad_standalone_io.tcl](../tools/openroad_standalone_io.tcl).

---

## Bring-Up Checklist

### Step 1: Power, Clock & Reset Smoke Test
1. Select the PolyPIO slot on the Tiny Tapeout demo board (slot power = **1.2 V** core).
2. Configure RP2350 clock output to **25 MHz** first (then ramp to **50 MHz** and **60 MHz** after passing).
3. Pulse `rst_n` low for ≥10 clock cycles.
4. Confirm all `uio[7:0]` pins are **high-Z** (`uio_oe == 0x00`) and `uo[6]` (`HOST_IRQ`) is `0`.

### Step 2: Host SPI Link Check (`≤ f_clk / 6`, e.g., 4 MHz at 25 MHz clk)
Send a 24-bit SPI Mode 0 read frame `[0x44, 0x00, 0x00]`:
- **Pass criterion:** Returns **`0x5010`** (`VERSION`).
- Write & read back alternating patterns (`0x55AA`, `0xAA55`) across `IMEM[0..31]` (`0x00..0x1F`).
- Test `HOST_IRQ` (`uo[6]`): write `0x0220` to `IRQ` (`0x41`) → confirm `uo[6] == 1`; write `0x0202` → confirm `uo[6] == 0`.

### Step 3: Core Timing & Protocol Suite (Probe Header)
Load protocol programs assembled with `tools/asm.py` (32-word shared IMEM holds multiple protocols concurrently, e.g., UART TX+RX or SPI+I2C; reload via Host SPI between suites):

| Test | Core | Probe Pins | External Hardware | Pass Criterion |
| :--- | :--- | :--- | :--- | :--- |
| **UART TX → RX** | Core 0 → Core 1 | Jumper `uo[0]` → `uio[3]` | None | Loopback `0xA5, 0x3C, 0x00, 0xFF, 0x55` at 115200 baud |
| **SPI Mode 0** | Core 2 | `uo[0]=MOSI, uo[1]=SCK, uo[2]=CS_N, uio[0]=MISO` | Optional SPI sensor/EEPROM | Full-duplex read/write matches scope decode |
| **I2C Open-Drain** | Core 3 | `uio[0]=SDA, uio[1]=SCL` | **4.7 kΩ pull-ups to 3.3 V** on Pmod | Clean START, addr, ACK=0, STOP on scope |
| **CRC-16 Framing** | Core 0 | `uo[0]=DATA, uo[1]=CLK` | None | `0x1234` emits `0x13C6` CRC-16-CCITT & sets `evt[0]` |
| **Manchester TX** | Core 0 | `uo[0]=TX` | None | Exact symmetric 5+5 tick chips (`1→0,1`, `0→1,0`) |
| **JTAG Shift** | Core 0 | `uo[0]=TDI, uo[1]=TMS, uo[2]=TCK, uio[0]=TDO` | Target TAP or jumper | Simultaneous TDI/TMS/TDO match |

### Step 4: Frequency Margin Shmoo
Sweep demo board clock (`25 → 40 → 50 → 60 MHz`), re-running Step 2 (IMEM pattern test) and Step 3 (`uart_tx`/`crc_frame_tx`) to find real silicon `f_max` and pad/mux jitter.

> **Reminder:** Deselecting the design powers it down and clears IMEM/CSRs. Always reload firmware after slot selection and reset.

### External Pmod Requirements
- **I2C / 1-Wire / PS/2:** External 4.7 kΩ pull-up resistors to **3.3 V** (demo board I/O voltage).
- **USB-LS / CAN / 10BASE-T:** Appropriate external transceiver/termination Pmod (no analog pads on die).
