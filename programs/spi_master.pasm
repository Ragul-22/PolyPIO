; PolyPIO SPI Mode 0 Full-Duplex Controller
; Config: .sideset_bits 2, sideset_base=SCK (bit0=SCK, bit1=CS_N), sideset_cnt=2
;         out_base=MOSI, out_cnt=1, in_base=MISO
;         out_shiftdir=1 (MSB first), in_shiftdir=1 (MSB first)
;         wrap_bottom=0, wrap_top=5
; TX word: byte in bits [15:8]. RX word: byte in bits [7:0].

.sideset_bits 2

entry:
    pull block side 2       ; idle: CS_N=1, SCK=0
    set x, 7 side 0 [1]     ; assert CS_N=0, SCK=0
bitloop:
    out pins, 1 side 0 [1]  ; shift MOSI out while SCK=0
    in pins, 1 side 1 [1]   ; sample MISO on SCK rising/high
    jmp x-- bitloop side 0  ; bring SCK=0 and loop
    push block side 2 [1]   ; deassert CS_N=1 and push RX byte
