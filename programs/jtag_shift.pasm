; PolyPIO JTAG-style TMS/TDI Shift Engine (Full-Duplex TDO Capture)
; Config: .sideset_bits 1, sideset_base=TCK, sideset_cnt=1
;         out_base=TDI (2 pins: bit0=TDI, bit1=TMS), out_cnt=2
;         in_base=TDO, out_shiftdir=0 (LSB first), in_shiftdir=0 (right-shift)
;         wrap_bottom=0, wrap_top=4
; TX word packing: pairs of {TMS, TDI} bits shifted out per TCK edge (up to 8 clocks/word).

.sideset_bits 1

entry:
    pull block side 0       ; wait for {TMS, TDI} packed word
    set x, 7 side 0         ; 8 JTAG clock cycles
shiftloop:
    out pins, 2 side 0 [1]  ; drive TDI + TMS with TCK=0
    in pins, 1 side 1 [1]   ; sample TDO on TCK rising edge
    jmp x-- shiftloop side 0
    push block side 0       ; push 8 sampled TDO bits in rx_data[15:8]
