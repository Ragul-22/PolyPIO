## How it works

**PolyPIO v1.0** (`tt_um_protocol_emulator`) is a 4-core programmable 16-bit protocol emulator ASIC targeting the **IHP SG13CMOS5L** process (`8x4` Tiny Tapeout tiles, 50 MHz nominal clock). Inspired by RP2040 PIO and TI PRU, it lets a host microcontroller dynamically load compact 16-bit protocol microprograms after fabrication to bit-bang and decode serial protocols with single-cycle determinism:

- **4 concurrent 16-bit engines** sharing a **32 × 16-bit instruction memory** (`IMEM[0..31]`), each with independent `pc_base`, `wrap_bottom`/`wrap_top`, 16-bit `X`/`Y`/`ISR`/`OSR` registers, and depth-4 TX/RX FIFOs.
- **Fractional 12.4 clock divider** per core for accurate UART, SPI, I2C, Manchester, and custom baud rates from a single system clock.
- **Shared write barrel shifter & side-set engine** supporting simultaneous data shifting and clock/chip-select side-set pins with zero overwrite hazards.
- **Inline hardware CRC-16 engine** per core with shared configurable polynomial (`CRC_POLY`, default `0x1021` CCITT), zero-cycle-overhead `IN`/`OUT` feeding, and MSB/LSB-first support.
- **Hardware `EDGE` wait & cross-core event matrix** (`evt[3:0]`) for zero-polling edge detection and multi-core protocol pipelining.
- **True open-drain & bidirectional pin control** across `uio[7:0]` with priority-based arbitration across enabled cores.
- **Single-clock synchronized Host SPI Mode 0 slave** (`ui[2:0]` = `SCK`/`MOSI`/`CS_N`, `uo[7]` = `MISO`, `uo[6]` = `HOST_IRQ`) eliminating CDC complexity.

Included example programs (`programs/`): `uart_tx`, `uart_rx`, `spi_master`, `i2c_master`, `crc_frame_tx`, `manchester_tx`, and `jtag_shift`, assembled via `tools/asm.py`.

See [ARCHITECTURE.md](ARCHITECTURE.md), [VERIFICATION.md](VERIFICATION.md), and [POST_SILICON.md](POST_SILICON.md) for full ISA, register map, sign-off, and bring-up documentation.

## How to test

1. Supply 1.2 V core power (3.3 V I/O on the Tiny Tapeout demo board), set clock to 25–50 MHz, and pulse `rst_n` low for ≥10 cycles. Confirm `uio_oe == 0x00` (all bidirectional pins high-Z) and `uo[6]` (`HOST_IRQ`) is `0`.
2. Send a 24-bit SPI Mode 0 read frame `[0x44, 0x00, 0x00]` on `ui[2:0]` (`SCK ≤ f_clk/6`) and verify `VERSION` returns **`0x5010`**.
3. Write and read back `IMEM[0..31]` (`0x00..0x1F`) with `0x55AA` / `0xAA55`, and toggle `HOST_IRQ` via `IRQ` (`0x41`).
4. Load any assembled `.pasm` program into `IMEM`, configure per-core `CLKDIV`, `EXECCTRL`, `PINCTRL0/1`, and `SHIFTCTRL` (`0x50..0x67`), enable cores via `CTRL` (`0x40`), and push/pop payloads through `TX_FIFO`/`RX_FIFO` (`0x48..0x4F`).

## External hardware

- **I2C / 1-Wire / PS/2:** External 4.7 kΩ pull-up resistors to 3.3 V on `uio[0]`/`uio[1]`.
- **UART loopback / SPI / JTAG:** Optional jumper wires on the Pmod header or an external SPI/JTAG target device.
- **Differential protocols (e.g., USB-LS, CAN, 10BASE-T):** Appropriate external transceiver/termination Pmod.
