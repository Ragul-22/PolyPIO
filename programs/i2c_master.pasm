; PolyPIO I2C Open-Drain Byte Transmitter (START + 8b + ACK + STOP)
; Config: .sideset_bits 0
;         out_base=8 (SDA=uio[0]), out_cnt=1, open_drain_en=1
;         set_base=9 (SCL=uio[1]), set_cnt=1
;         in_base=8 (SDA=uio[0]), out_shiftdir=1 (MSB first), in_shiftdir=1
; TX word packing (MSB->LSB):
;   bit 15    = 0 (START: pull SDA low while SCL high)
;   bits 14:7 = 8-bit address/data byte
;   bit 6     = 1 (release SDA for ACK)
;   bit 5     = 0 (STOP setup: pull SDA low)
;   bit 4     = 1 (STOP: release SDA high while SCL high)
; Note: host initializes out_val=0 for SCL (uio[1]) via initial pindirs=0 idle.

.sideset_bits 0

entry:
    pull block              ; wait for framed 12-bit command in OSR
    set x, 7
    set pindirs, 0 [3]      ; SCL release high
    out pins, 1 [3]         ; START: SDA low while SCL high (bit 15 = 0)
    set pindirs, 1 [3]      ; SCL pull low
bitloop:
    out pins, 1 [1]         ; drive data bit onto open-drain SDA (bits 14..7)
    set pindirs, 0 [3]      ; SCL high (target samples)
    set pindirs, 1 [1]      ; SCL low
    jmp x-- bitloop
    out pins, 1 [1]         ; release SDA high (bit 6 = 1) for ACK
    set pindirs, 0 [1]      ; SCL high for ACK
    in pins, 1 [1]          ; sample ACK bit on SDA (0=ACK, 1=NACK)
    set pindirs, 1 [2]      ; SCL low
    out pins, 1 [2]         ; SDA low (bit 5 = 0) for STOP setup
    set pindirs, 0 [3]      ; SCL high
    out pins, 1 [3]         ; STOP: release SDA high (bit 4 = 1) while SCL high
    push block              ; push sampled ACK bit in rx_data[0]
