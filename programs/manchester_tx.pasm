; PolyPIO Manchester Line-Code Transmitter (10BASE-T-style IEEE 802.3)
; Encodes each bit into two equal chips:
;   data bit 0 -> HIGH then LOW  (falling mid-bit transition)
;   data bit 1 -> LOW  then HIGH (rising mid-bit transition)
; Config: .sideset_bits 0, out_base=TX, out_cnt=1, set_base=TX, set_cnt=1
;         out_shiftdir=1 (MSB first), wrap_bottom=0, wrap_top=9
; Each chip is 4 core ticks -> 8 ticks/bit (e.g. 60MHz / (8 * 10MHz) -> 10Mbps-class at higher clk).

.sideset_bits 0

entry:
    pull block          ; fetch 16-bit word to transmit
    set y, 15           ; 16 bits per word
bitloop:
    out x, 1            ; shift next bit into X (1 tick)
    jmp !x send_zero    ; branch on bit value (1 tick)
    set pins, 0 [4]     ; bit 1: LOW chip  (5 ticks)
    set pins, 1 [1]     ;        HIGH chip (2 ticks + jmp y-- + out + jmp !x = 5 ticks)
    jmp y-- bitloop     ; (1 tick)
    jmp entry
send_zero:
    set pins, 1 [4]     ; bit 0: HIGH chip (5 ticks)
    set pins, 0 [1]     ;        LOW chip  (2 ticks + jmp y-- + out + jmp !x = 5 ticks)
    jmp y-- bitloop     ; (1 tick)
