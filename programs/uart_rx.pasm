; PolyPIO UART 8N1 Receiver
; Config: .sideset_bits 0, in_base=RX (e.g. uio[3]=11), in_shiftdir=0 (right-shift)
;         wrap_bottom=0, wrap_top=5
; Timing: 8 core ticks per bit. Received 8-bit byte lands in rx_data[15:8].
; Note: wait 1 gpio 11 checks uio[3] for STOP bit.

.sideset_bits 0

entry:
    wait fall edge 0     ; hardware falling-edge detect on RX (START bit)
    set x, 7 [10]        ; wait 11 ticks -> center of bit 0 (1.5 bit periods)
bitloop:
    in pins, 1 [6]       ; sample bit (7 ticks)
    jmp x-- bitloop      ; loop (1 tick -> 8 ticks/bit total)
    wait 1 gpio 11       ; wait for STOP bit high (uio[3])
    push block           ; push {rx_byte, 8'h00} to RX FIFO
