; PolyPIO Inline Hardware CRC-16-CCITT Frame Transmitter
; Demonstrates PolyPIO's zero-overhead 1-bit/cycle CRC-16 engine!
; Config: .sideset_bits 1, sideset_base=CLK, sideset_cnt=1
;         out_base=DATA, out_cnt=1, out_shiftdir=1 (MSB first)
;         CRC_POLY = 0x1021 (default)
; Transmits 16-bit payload MSB-first while computing CRC-16-CCITT in hardware,
; then immediately transmits the 16-bit CRC right behind it (no software loop!).

.sideset_bits 1

entry:
    pull block side 0         ; wait for 16-bit payload
    set crc_ctrl, 0x0E side 0 ; clear CRC, enable crc_out_en=1, msb_first=1
    set x, 15 side 0          ; 16 payload bits
payloop:
    out pins, 1 side 1 [1]    ; shift bit + feed CRC-16 + clock high
    jmp x-- payloop side 0    ; clock low
    set crc_ctrl, 0x08 side 0 ; disable crc_out_en (freeze CRC value)
    mov osr, crc side 0       ; load hardware CRC-16 into OSR!
    set x, 15 side 0          ; 16 CRC bits
crcloop:
    out pins, 1 side 1 [1]    ; shift CRC bit + clock high
    jmp x-- crcloop side 0    ; clock low
    irq set 0 side 0          ; notify host / peer core frame complete!
