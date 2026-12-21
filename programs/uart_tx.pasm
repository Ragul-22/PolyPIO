; PolyPIO UART 8N1 Transmitter
; Config: .sideset_bits 0, out_base=TX, out_cnt=1, set_base=TX, set_cnt=1
;         out_shiftdir=0 (LSB first), wrap_bottom=1, wrap_top=6
; Timing: 8 core ticks per bit (e.g. clkdiv = 60MHz / (8 * 115200) = 65.1 -> 0x0412)

.sideset_bits 0

init:
    set pins, 1          ; idle high
entry:
    pull block           ; wait for byte in TX FIFO (stays high while stalled)
    set x, 7             ; 8 data bits
    set pins, 0 [7]      ; START bit low (8 ticks)
bitloop:
    out pins, 1 [6]      ; data bit (7 ticks)
    jmp x-- bitloop      ; loop (1 tick -> 8 ticks/bit total)
    set pins, 1 [7]      ; STOP bit high (8 ticks)
