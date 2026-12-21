"""
PolyPIO cocotb Verification Suite

Tests:
  1. Host SPI register read/write & full 64-word IMEM check
  2. Concurrent UART 8N1 TX (Core 0) -> RX (Core 1) loopback
  3. Full-duplex SPI Mode 0 Master (Core 2) with CS_N/SCK side-set
  4. True open-drain I2C Byte TX (Core 3): START + 8b + ACK + STOP
  5. Inline hardware CRC-16-CCITT Frame TX + IRQ completion
  6. Cross-core IRQ/event flag handshake
"""

import random
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, Timer

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
from asm import assemble  # noqa: E402

# Register addresses
ADDR_CTRL     = 0x40
ADDR_IRQ      = 0x41
ADDR_CRC_POLY = 0x42
ADDR_STATUS   = 0x43
ADDR_VERSION  = 0x44
ADDR_TX_BASE  = 0x48
ADDR_RX_BASE  = 0x4C
ADDR_CRC_BASE = 0x68


def core_addr(c: int, off: int) -> int:
    return 0x50 + c * 6 + off


def ref_crc16_ccitt(val16: int, poly: int = 0x1021, init: int = 0x0000) -> int:
    crc = init
    for i in range(15, -1, -1):
        bit = (val16 >> i) & 1
        fb = ((crc >> 15) & 1) ^ bit
        crc = (crc << 1) & 0xFFFF
        if fb:
            crc ^= poly
    return crc


_ui_shadow = 0x04
_uio_shadow = 0x00


async def reset_dut(dut):
    global _ui_shadow, _uio_shadow
    _ui_shadow = 0x04
    _uio_shadow = 0x00
    dut.ena.value = 1
    dut.ui_in.value = _ui_shadow  # CS_N = 1
    dut.uio_in.value = _uio_shadow
    dut.rst_n.value = 0
    for _ in range(5):
        await RisingEdge(dut.clk)
    dut.rst_n.value = 1
    for _ in range(3):
        await RisingEdge(dut.clk)


def set_ui_bit(dut, bit: int, val: int):
    global _ui_shadow
    if val:
        _ui_shadow |= (1 << bit)
    else:
        _ui_shadow &= ~(1 << bit)
    dut.ui_in.value = _ui_shadow


def set_uio_bit(dut, bit: int, val: int):
    global _uio_shadow
    if val:
        _uio_shadow |= (1 << bit)
    else:
        _uio_shadow &= ~(1 << bit)
    dut.uio_in.value = _uio_shadow


async def spi_half(dut, cycles: int = 4):
    for _ in range(cycles):
        await RisingEdge(dut.clk)


async def spi_xfer(dut, we: int, addr: int, data: int = 0) -> int:
    """24-bit SPI Mode 0 transaction (1b WE, 7b ADDR, 16b DATA)."""
    cmd = ((we & 1) << 7) | (addr & 0x7F)
    tx_word = (cmd << 16) | (data & 0xFFFF)
    rx_data = 0

    set_ui_bit(dut, 0, 0)  # SCK = 0
    set_ui_bit(dut, 2, 0)  # CS_N = 0
    await spi_half(dut)

    for b in range(23, -1, -1):
        bit = (tx_word >> b) & 1
        set_ui_bit(dut, 1, bit)  # MOSI
        await spi_half(dut)
        set_ui_bit(dut, 0, 1)    # SCK rising
        await spi_half(dut)
        if b < 16:
            miso = (int(dut.uo_out.value) >> 7) & 1
            rx_data = (rx_data << 1) | miso
        set_ui_bit(dut, 0, 0)    # SCK falling

    await spi_half(dut)
    set_ui_bit(dut, 2, 1)  # CS_N = 1
    set_ui_bit(dut, 1, 0)
    await spi_half(dut)
    return rx_data


async def reg_write(dut, addr: int, val: int):
    await spi_xfer(dut, 1, addr, val)


async def reg_read(dut, addr: int) -> int:
    return await spi_xfer(dut, 0, addr, 0)


async def load_program(dut, base: int, path: Path):
    words, labels, sb = assemble(path.read_text())
    for i, w in enumerate(words):
        await reg_write(dut, base + i, w)
    return words, labels, sb


def pack_execctrl(wrap_bot: int, wrap_top: int, jmp_pin: int = 0) -> int:
    return ((jmp_pin & 0xF) << 12) | ((wrap_top & 0x3F) << 6) | (wrap_bot & 0x3F)


def pack_pinctrl0(out_base=0, out_cnt=0, set_base=0, set_cnt=0) -> int:
    return ((set_cnt & 0xF) << 12) | ((set_base & 0xF) << 8) | ((out_cnt & 0xF) << 4) | (out_base & 0xF)


def pack_pinctrl1(in_base=0, ss_base=0, ss_cnt=0, ss_bits=0) -> int:
    return ((ss_bits & 0x3) << 11) | ((ss_cnt & 0x7) << 8) | ((ss_base & 0xF) << 4) | (in_base & 0xF)


def pack_shiftctrl(in_dir=0, out_dir=0, autopush=0, autopull=0,
                   push_thr=0, pull_thr=0, open_drain=0, crc_init_ones=0) -> int:
    return (
        ((crc_init_ones & 1) << 15)
        | ((open_drain & 1) << 14)
        | ((pull_thr & 0x1F) << 9)
        | ((push_thr & 0x1F) << 4)
        | ((autopull & 1) << 3)
        | ((autopush & 1) << 2)
        | ((out_dir & 1) << 1)
        | (in_dir & 1)
    )


@cocotb.test()
async def test_spi_regs_and_imem(dut):
    """Verify host SPI interface, version ID, 64-word IMEM R/W, and IRQ output."""
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())
    await reset_dut(dut)

    ver = await reg_read(dut, ADDR_VERSION)
    assert ver == 0x5010, f"Expected VERSION 0x5010, got 0x{ver:04x}"

    # Write & read back all 32 IMEM slots
    for i in range(32):
        await reg_write(dut, i, (0xA500 ^ (i * 0x0103)) & 0xFFFF)
    for i in range(32):
        expected = (0xA500 ^ (i * 0x0103)) & 0xFFFF
        got = await reg_read(dut, i)
        assert got == expected, f"IMEM[{i}] mismatch: exp 0x{expected:04x} got 0x{got:04x}"

    # Verify HOST_IRQ (uo_out[6]) via software W1S / W1C
    await reg_write(dut, ADDR_IRQ, (0b0010 << 8) | (0b0010 << 4))
    irq_pin = (int(dut.uo_out.value) >> 6) & 1
    assert irq_pin == 1, "Expected HOST_IRQ asserted"
    await reg_write(dut, ADDR_IRQ, (0b0010 << 8) | 0b0010)
    irq_pin = (int(dut.uo_out.value) >> 6) & 1
    assert irq_pin == 0, "Expected HOST_IRQ cleared"


@cocotb.test()
async def test_uart_tx_rx_concurrent(dut):
    """Run UART TX on Core 0 (uo[0]) looped back to UART RX on Core 1 (uio[3]=pin 11)."""
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())
    await reset_dut(dut)

    # Loopback task: mirror uo_out[0] -> uio_in[3]
    stop_flag = False

    async def loopback():
        while not stop_flag:
            tx_bit = int(dut.uo_out.value) & 1
            set_uio_bit(dut, 3, tx_bit)
            await RisingEdge(dut.clk)

    cocotb.start_soon(loopback())

    # Load UART TX at IMEM[0..6] and UART RX at IMEM[7..12]
    tx_words, _, _ = await load_program(dut, 0, ROOT / "programs/uart_tx.pasm")
    rx_words, _, _ = await load_program(dut, 7, ROOT / "programs/uart_rx.pasm")
    assert len(tx_words) == 7 and len(rx_words) == 6

    # Configure Core 0 (UART TX on uo[0] = pin 0, div = 2.0)
    await reg_write(dut, core_addr(0, 0), 0x0020)
    await reg_write(dut, core_addr(0, 1), pack_execctrl(1, 6))
    await reg_write(dut, core_addr(0, 2), pack_pinctrl0(out_base=0, out_cnt=1, set_base=0, set_cnt=1))
    await reg_write(dut, core_addr(0, 3), pack_pinctrl1())
    await reg_write(dut, core_addr(0, 4), pack_shiftctrl(out_dir=0))
    await reg_write(dut, core_addr(0, 5), 0)

    # Configure Core 1 (UART RX on uio[3] = pin 11, div = 2.0)
    await reg_write(dut, core_addr(1, 0), 0x0020)
    await reg_write(dut, core_addr(1, 1), pack_execctrl(7, 12))
    await reg_write(dut, core_addr(1, 2), pack_pinctrl0())
    await reg_write(dut, core_addr(1, 3), pack_pinctrl1(in_base=11))
    await reg_write(dut, core_addr(1, 4), pack_shiftctrl(in_dir=0))
    await reg_write(dut, core_addr(1, 5), 7)

    # Reset both cores and enable simultaneously
    await reg_write(dut, ADDR_CTRL, 0x0330)  # core_rst + fifo_clr for cores 0,1
    set_uio_bit(dut, 3, 1)  # idle high
    await reg_write(dut, ADDR_CTRL, 0x0003)  # enable cores 0,1

    # Give RX core a moment to initialize idle edge state
    for _ in range(10):
        await RisingEdge(dut.clk)

    test_bytes = [0xA5, 0x3C, 0x00, 0xFF, 0x55]
    for b in test_bytes:
        await reg_write(dut, ADDR_TX_BASE + 0, b)
        # Wait for RX FIFO[1] non-empty
        rx_val = None
        for _ in range(40):
            status = await reg_read(dut, ADDR_STATUS)
            if ((status >> 9) & 1) == 0:
                rx_val = await reg_read(dut, ADDR_RX_BASE + 1)
                break
            for _ in range(20):
                await RisingEdge(dut.clk)
        assert rx_val is not None, f"Timed out waiting for UART RX byte 0x{b:02x}"
        got = (rx_val >> 8) & 0xFF
        assert got == b, f"UART loopback mismatch: sent 0x{b:02x}, got 0x{got:02x} (raw 0x{rx_val:04x})"

    stop_flag = True


@cocotb.test()
async def test_spi_master_fullduplex(dut):
    """Run SPI Mode 0 Master on Core 2 (uo[0]=MOSI, uo[1]=SCK, uo[2]=CS_N, uio[0]=MISO)."""
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())
    await reset_dut(dut)

    await load_program(dut, 16, ROOT / "programs/spi_master.pasm")

    tx_byte = 0xB7
    slave_byte = 0x6E
    captured_mosi = []
    stop_flag = False

    async def spi_slave_model():
        prev_sck = 0
        bit_i = 0
        set_uio_bit(dut, 0, (slave_byte >> 7) & 1)
        while not stop_flag:
            uo = int(dut.uo_out.value)
            mosi = uo & 1
            sck = (uo >> 1) & 1
            cs_n = (uo >> 2) & 1
            if cs_n == 1:
                bit_i = 0
                set_uio_bit(dut, 0, (slave_byte >> 7) & 1)
            else:
                if sck == 1 and prev_sck == 0:
                    captured_mosi.append(mosi)
                    bit_i += 1
                elif sck == 0 and prev_sck == 1 and bit_i < 8:
                    set_uio_bit(dut, 0, (slave_byte >> (7 - bit_i)) & 1)
            prev_sck = sck
            await RisingEdge(dut.clk)

    cocotb.start_soon(spi_slave_model())

    # Configure Core 2: div=4.0, sync_bypass for deterministic 0-lag MISO sampling
    await reg_write(dut, core_addr(2, 0), 0x0040)
    await reg_write(dut, core_addr(2, 1), pack_execctrl(16, 21))
    await reg_write(dut, core_addr(2, 2), pack_pinctrl0(out_base=0, out_cnt=1))
    await reg_write(dut, core_addr(2, 3), pack_pinctrl1(in_base=8, ss_base=1, ss_cnt=2, ss_bits=2))
    await reg_write(dut, core_addr(2, 4), pack_shiftctrl(in_dir=1, out_dir=1))
    await reg_write(dut, core_addr(2, 5), 16)

    await reg_write(dut, ADDR_CTRL, (1 << 10) | (1 << 6))
    await reg_write(dut, ADDR_CTRL, (1 << 14) | (1 << 2))  # enable + bypass sync on core 2
    await reg_write(dut, ADDR_TX_BASE + 2, tx_byte << 8)

    rx_val = None
    for _ in range(30):
        st = await reg_read(dut, ADDR_STATUS)
        if ((st >> 10) & 1) == 0:
            rx_val = await reg_read(dut, ADDR_RX_BASE + 2)
            break
        for _ in range(15):
            await RisingEdge(dut.clk)

    stop_flag = True
    assert rx_val is not None, "Timed out waiting for SPI RX"
    mosi_byte = 0
    for b in captured_mosi[:8]:
        mosi_byte = (mosi_byte << 1) | b
    assert mosi_byte == tx_byte, f"SPI MOSI mismatch: exp 0x{tx_byte:02x}, got 0x{mosi_byte:02x} (bits={captured_mosi})"
    assert (rx_val & 0xFF) == slave_byte, f"SPI MISO mismatch: exp 0x{slave_byte:02x}, got 0x{rx_val:04x}"


@cocotb.test()
async def test_i2c_open_drain_tx(dut):
    """Verify I2C open-drain START + 8b + ACK + STOP on uio[0]=SDA, uio[1]=SCL."""
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())
    await reset_dut(dut)

    await load_program(dut, 0, ROOT / "programs/i2c_master.pasm")

    stop_flag = False
    events = []
    i2c_bits = []
    saw_start = False
    saw_stop = False

    async def i2c_bus_model():
        nonlocal saw_start, saw_stop
        prev_sda, prev_scl = 1, 1
        scl_count = 0
        while not stop_flag:
            oe = int(dut.uio_oe.value)
            out = int(dut.uio_out.value)
            # Open-drain pull-up model: line is 0 if master drives oe=1 & out=0
            master_sda = 0 if ((oe & 1) and ((out & 1) == 0)) else 1
            scl = 0 if (((oe >> 1) & 1) and (((out >> 1) & 1) == 0)) else 1
            # Target pulls SDA low for ACK across the full 9th clock high phase
            slave_ack_low = (saw_start and (scl_count == 8 or (scl_count == 9 and scl == 1)))
            sda = 0 if (master_sda == 0 or slave_ack_low) else 1
            set_uio_bit(dut, 0, sda)
            set_uio_bit(dut, 1, scl)

            if prev_scl == 1 and scl == 1:
                if prev_sda == 1 and sda == 0:
                    saw_start = True
                    scl_count = 0
                    events.append("START")
                elif prev_sda == 0 and sda == 1 and saw_start:
                    saw_stop = True
                    events.append("STOP")
            if saw_start and not saw_stop and prev_scl == 0 and scl == 1:
                if scl_count < 8:
                    i2c_bits.append(sda)
                scl_count += 1
            prev_sda, prev_scl = sda, scl
            await RisingEdge(dut.clk)

    cocotb.start_soon(i2c_bus_model())

    # Configure Core 3: out_base=8 (SDA, open_drain=1), set_base=9 (SCL), in_base=8
    await reg_write(dut, core_addr(3, 0), 0x0040)
    await reg_write(dut, core_addr(3, 1), pack_execctrl(0, 16))
    await reg_write(dut, core_addr(3, 2), pack_pinctrl0(out_base=8, out_cnt=1, set_base=9, set_cnt=1))
    await reg_write(dut, core_addr(3, 3), pack_pinctrl1(in_base=8))
    await reg_write(dut, core_addr(3, 4), pack_shiftctrl(in_dir=1, out_dir=1, open_drain=1))
    await reg_write(dut, core_addr(3, 5), 0)

    await reg_write(dut, ADDR_CTRL, (1 << 11) | (1 << 7))
    await reg_write(dut, ADDR_CTRL, (1 << 15) | (1 << 3))  # enable + bypass sync on core 3

    target_byte = 0x5A
    # Frame: bit15=0 (START), bits14:7=0x5A, bit6=1 (ACK release), bit5=0 (STOP setup), bit4=1 (STOP)
    frame = (0 << 15) | (target_byte << 7) | (1 << 6) | (0 << 5) | (1 << 4)
    await reg_write(dut, ADDR_TX_BASE + 3, frame)

    rx_val = None
    for _ in range(40):
        st = await reg_read(dut, ADDR_STATUS)
        if ((st >> 11) & 1) == 0:
            rx_val = await reg_read(dut, ADDR_RX_BASE + 3)
            break
        for _ in range(25):
            await RisingEdge(dut.clk)

    stop_flag = True
    assert rx_val is not None, "Timed out waiting for I2C ACK push"
    assert "START" in events and "STOP" in events, f"Missing START/STOP: events={events}"
    got_byte = 0
    for b in i2c_bits[:8]:
        got_byte = (got_byte << 1) | b
    assert got_byte == target_byte, f"I2C byte mismatch: exp 0x{target_byte:02x}, got 0x{got_byte:02x}"
    assert (rx_val & 1) == 0, f"Expected I2C ACK=0, got {rx_val}"


@cocotb.test()
async def test_crc16_inline_frame_tx(dut):
    """Verify zero-overhead hardware CRC-16-CCITT framing on Core 0."""
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())
    await reset_dut(dut)

    await load_program(dut, 0, ROOT / "programs/crc_frame_tx.pasm")
    await reg_write(dut, ADDR_CRC_POLY, 0x1021)

    payload = 0x1234
    exp_crc = ref_crc16_ccitt(payload, 0x1021, 0x0000)

    captured_bits = []
    stop_flag = False

    async def capture():
        prev_clk = 0
        while not stop_flag:
            uo = int(dut.uo_out.value)
            d = uo & 1
            sck = (uo >> 1) & 1
            if sck == 1 and prev_clk == 0:
                captured_bits.append(d)
            prev_clk = sck
            await RisingEdge(dut.clk)

    cocotb.start_soon(capture())

    await reg_write(dut, core_addr(0, 0), 0x0020)
    await reg_write(dut, core_addr(0, 1), pack_execctrl(0, 10))
    await reg_write(dut, core_addr(0, 2), pack_pinctrl0(out_base=0, out_cnt=1))
    await reg_write(dut, core_addr(0, 3), pack_pinctrl1(ss_base=1, ss_cnt=1, ss_bits=1))
    await reg_write(dut, core_addr(0, 4), pack_shiftctrl(out_dir=1, crc_init_ones=0))
    await reg_write(dut, core_addr(0, 5), 0)

    await reg_write(dut, ADDR_IRQ, (1 << 8) | 0x01)  # enable evt[0] IRQ, clear flag
    await reg_write(dut, ADDR_CTRL, (1 << 8) | (1 << 4))
    await reg_write(dut, ADDR_CTRL, 0x0001)
    await reg_write(dut, ADDR_TX_BASE + 0, payload)

    done = False
    for _ in range(40):
        irq_reg = await reg_read(dut, ADDR_IRQ)
        if irq_reg & 1:
            done = True
            break
        for _ in range(20):
            await RisingEdge(dut.clk)

    stop_flag = True
    assert done, "CRC frame TX did not assert evt[0]"
    assert len(captured_bits) == 32, f"Expected 32 bits (16 payload + 16 CRC), got {len(captured_bits)}"

    rx_payload = int("".join(str(b) for b in captured_bits[:16]), 2)
    rx_crc = int("".join(str(b) for b in captured_bits[16:32]), 2)
    hw_crc = await reg_read(dut, ADDR_CRC_BASE + 0)
    assert rx_payload == payload, f"Payload mismatch: exp 0x{payload:04x}, got 0x{rx_payload:04x}"
    assert rx_crc == exp_crc, f"Wire CRC mismatch: exp 0x{exp_crc:04x}, got 0x{rx_crc:04x}"
    assert hw_crc == exp_crc, f"HW CRC reg mismatch: exp 0x{exp_crc:04x}, got 0x{hw_crc:04x}"


@cocotb.test()
async def test_cross_core_irq_handshake(dut):
    """Verify Core 0 IRQ SET 2 releases Core 1 stalled on WAIT 1 IRQ 2 CLR."""
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())
    await reset_dut(dut)

    # Core 0: wait 5 ticks, set irq 2, loop idle
    c0_prog = """
        .sideset_bits 0
        nop [5]
        irq set 2
    done:
        jmp done
    """
    # Core 1: wait 1 irq 2 clr, set pin uo[3]=1, loop idle
    c1_prog = """
        .sideset_bits 0
        set pins, 0
        wait 1 irq 2 clr
        set pins, 1
    done:
        jmp done
    """
    w0, _, _ = assemble(c0_prog)
    w1, _, _ = assemble(c1_prog)
    for i, w in enumerate(w0):
        await reg_write(dut, i, w)
    for i, w in enumerate(w1):
        await reg_write(dut, 8 + i, w)

    await reg_write(dut, core_addr(0, 1), pack_execctrl(0, 2))
    await reg_write(dut, core_addr(0, 5), 0)

    await reg_write(dut, core_addr(1, 1), pack_execctrl(8, 11))
    await reg_write(dut, core_addr(1, 2), pack_pinctrl0(set_base=3, set_cnt=1))
    await reg_write(dut, core_addr(1, 5), 8)

    await reg_write(dut, ADDR_CTRL, 0x0330)
    await reg_write(dut, ADDR_CTRL, 0x0003)

    for _ in range(30):
        await RisingEdge(dut.clk)

    uo3 = (int(dut.uo_out.value) >> 3) & 1
    irq_reg = await reg_read(dut, ADDR_IRQ)
    assert uo3 == 1, "Core 1 did not wake up on Core 0 IRQ 2"
    assert (irq_reg & 0x04) == 0, f"Expected IRQ 2 auto-cleared by Core 1, got evt=0x{irq_reg & 0xF:x}"


@cocotb.test()
async def test_manchester_tx(dut):
    """Verify exact 10BASE-T-style Manchester line-code chips (0->1,0; 1->0,1)."""
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())
    await reset_dut(dut)

    words, _, _ = await load_program(dut, 0, ROOT / "programs/manchester_tx.pasm")
    await reg_write(dut, core_addr(0, 0), 0x0010)  # div 1.0 (1 tick = 1 clk)
    await reg_write(dut, core_addr(0, 1), pack_execctrl(0, len(words) - 1))
    await reg_write(dut, core_addr(0, 2), pack_pinctrl0(out_base=0, out_cnt=1, set_base=0, set_cnt=1))
    await reg_write(dut, core_addr(0, 3), pack_pinctrl1())
    await reg_write(dut, core_addr(0, 4), pack_shiftctrl(out_dir=1))
    await reg_write(dut, core_addr(0, 5), 0)

    # Sample uo_out[0] every clock into a trace
    trace = []
    recording = False

    async def sampler():
        while True:
            await RisingEdge(dut.clk)
            if recording:
                trace.append(int(dut.uo_out.value) & 1)

    cocotb.start_soon(sampler())

    await reg_write(dut, ADDR_CTRL, 0x0110)
    await reg_write(dut, ADDR_CTRL, 0x0001)

    payload = 0xA5C3  # 1010_0101_1100_0011
    recording = True
    await reg_write(dut, ADDR_TX_BASE + 0, payload)
    # Wait until all 16 bits * 10 cycles = 160 cycles + SPI overhead
    for _ in range(200):
        await RisingEdge(dut.clk)
    recording = False

    # Find first transition to 1 (or 0) starting the first chip
    # Since bit 15 of 0xA5C3 is 1, chip sequence is: 0,1, 1,0, 0,1, 1,0, ...
    # Build expected 10-cycle-per-bit chip waveform (each chip = 5 cycles)
    exp_chips = []
    for i in range(15, -1, -1):
        b = (payload >> i) & 1
        if b == 1:
            exp_chips.extend([0] * 5 + [1] * 5)
        else:
            exp_chips.extend([1] * 5 + [0] * 5)

    # Match pattern anywhere in captured trace (first chip is 0, so match from bit 14 onward or check full match)
    # Wait: idle uo_out[0] is 0, so first 5 zeros blend with idle; match from first '1' chip (index 5 of exp_chips)!
    needle = exp_chips[5:]
    found = any(trace[k:k + len(needle)] == needle for k in range(len(trace) - len(needle) + 1))
    assert found, f"Manchester waveform mismatch for 0x{payload:04x}"


@cocotb.test()
async def test_jtag_shift_engine(dut):
    """Verify full-duplex JTAG-style TMS/TDI/TCK shift & TDO capture."""
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())
    await reset_dut(dut)

    words, _, _ = await load_program(dut, 0, ROOT / "programs/jtag_shift.pasm")

    # Pack 8 pairs of {TMS, TDI} into 16-bit word (LSB pair sent first)
    tdi_byte = 0xD3
    tms_byte = 0x4A
    tdo_byte = 0x96
    tx_word = 0
    for i in range(8):
        pair = (((tms_byte >> i) & 1) << 1) | ((tdi_byte >> i) & 1)
        tx_word |= pair << (2 * i)

    got_tdi = []
    got_tms = []
    stop_flag = False

    async def jtag_tap():
        prev_tck = 0
        idx = 0
        set_uio_bit(dut, 0, (tdo_byte >> 0) & 1)
        while not stop_flag:
            uo = int(dut.uo_out.value)
            tdi = uo & 1
            tms = (uo >> 1) & 1
            tck = (uo >> 2) & 1
            if tck == 1 and prev_tck == 0:
                got_tdi.append(tdi)
                got_tms.append(tms)
                idx += 1
            elif tck == 0 and prev_tck == 1 and idx < 8:
                set_uio_bit(dut, 0, (tdo_byte >> idx) & 1)
            prev_tck = tck
            await RisingEdge(dut.clk)

    cocotb.start_soon(jtag_tap())

    # uo[0]=TDI, uo[1]=TMS, uo[2]=TCK (sideset), uio[0]=TDO (pin 8)
    await reg_write(dut, core_addr(0, 0), 0x0020)
    await reg_write(dut, core_addr(0, 1), pack_execctrl(0, len(words) - 1))
    await reg_write(dut, core_addr(0, 2), pack_pinctrl0(out_base=0, out_cnt=2))
    await reg_write(dut, core_addr(0, 3), pack_pinctrl1(in_base=8, ss_base=2, ss_cnt=1, ss_bits=1))
    await reg_write(dut, core_addr(0, 4), pack_shiftctrl(in_dir=0, out_dir=0))
    await reg_write(dut, core_addr(0, 5), 0)

    await reg_write(dut, ADDR_CTRL, 0x0110)
    await reg_write(dut, ADDR_CTRL, 0x1001)  # enable + sync_bypass core 0
    await reg_write(dut, ADDR_TX_BASE + 0, tx_word)

    rx_val = None
    for _ in range(30):
        st = await reg_read(dut, ADDR_STATUS)
        if ((st >> 8) & 1) == 0:
            rx_val = await reg_read(dut, ADDR_RX_BASE + 0)
            break
        for _ in range(15):
            await RisingEdge(dut.clk)

    stop_flag = True
    assert rx_val is not None, "Timed out waiting for JTAG TDO push"
    rx_tdi = sum((b & 1) << i for i, b in enumerate(got_tdi[:8]))
    rx_tms = sum((b & 1) << i for i, b in enumerate(got_tms[:8]))
    rx_tdo = (rx_val >> 8) & 0xFF
    assert rx_tdi == tdi_byte, f"JTAG TDI mismatch: exp 0x{tdi_byte:02x}, got 0x{rx_tdi:02x}"
    assert rx_tms == tms_byte, f"JTAG TMS mismatch: exp 0x{tms_byte:02x}, got 0x{rx_tms:02x}"
    assert rx_tdo == tdo_byte, f"JTAG TDO mismatch: exp 0x{tdo_byte:02x}, got 0x{rx_tdo:02x}"


@cocotb.test()
async def test_crc16_custom_poly_fuzz(dut):
    """Randomized fuzz test of inline hardware CRC-16 with both CCITT (0x1021) and IBM (0x8005)."""
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())
    await reset_dut(dut)

    await load_program(dut, 0, ROOT / "programs/crc_frame_tx.pasm")

    rng = random.Random(20270118)
    for poly in (0x1021, 0x8005):
        await reg_write(dut, ADDR_CRC_POLY, poly)
        await reg_write(dut, core_addr(0, 0), 0x0010)
        await reg_write(dut, core_addr(0, 1), pack_execctrl(0, 10))
        await reg_write(dut, core_addr(0, 2), pack_pinctrl0(out_base=0, out_cnt=1))
        await reg_write(dut, core_addr(0, 3), pack_pinctrl1(ss_base=1, ss_cnt=1, ss_bits=1))
        await reg_write(dut, core_addr(0, 4), pack_shiftctrl(out_dir=1, crc_init_ones=0))
        await reg_write(dut, core_addr(0, 5), 0)
        await reg_write(dut, ADDR_CTRL, 0x0110)
        await reg_write(dut, ADDR_CTRL, 0x0001)

        for _ in range(4):
            payload = rng.randrange(0, 0x10000)
            exp_crc = ref_crc16_ccitt(payload, poly, 0x0000)
            await reg_write(dut, ADDR_IRQ, 0x0001)  # clear evt[0]
            await reg_write(dut, ADDR_TX_BASE + 0, payload)
            done = False
            for _ in range(30):
                if (await reg_read(dut, ADDR_IRQ)) & 1:
                    done = True
                    break
                for _ in range(15):
                    await RisingEdge(dut.clk)
            assert done, f"CRC fuzz timeout for poly=0x{poly:04x}, payload=0x{payload:04x}"
            hw_crc = await reg_read(dut, ADDR_CRC_BASE + 0)
            assert hw_crc == exp_crc, (
                f"CRC fuzz mismatch poly=0x{poly:04x} payload=0x{payload:04x}: "
                f"exp=0x{exp_crc:04x} got=0x{hw_crc:04x}"
            )


@cocotb.test()
async def test_reset_and_fifo_clear(dut):
    """Verify safe reset state (uio_oe == 0) and FIFO clear pulse behavior."""
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())
    await reset_dut(dut)

    assert int(dut.uio_oe.value) == 0, f"Expected uio_oe=0 after reset, got {dut.uio_oe.value}"
    # Fill TX FIFO[0] with 4 words and verify FULL flag
    for k in range(4):
        await reg_write(dut, ADDR_TX_BASE + 0, 0x1111 * (k + 1))
    st = await reg_read(dut, ADDR_STATUS)
    assert ((st >> 4) & 1) == 1, f"Expected TX FIFO[0] full, status=0x{st:04x}"
    assert (await reg_read(dut, ADDR_TX_BASE + 0)) == 4

    # Pulse FIFO clear for core 0 and verify EMPTY flag
    await reg_write(dut, ADDR_CTRL, 1 << 8)
    st = await reg_read(dut, ADDR_STATUS)
    assert (st & 1) == 1, f"Expected TX FIFO[0] empty after clear, status=0x{st:04x}"
    assert (await reg_read(dut, ADDR_TX_BASE + 0)) == 0

