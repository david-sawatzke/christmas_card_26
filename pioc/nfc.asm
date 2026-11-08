#include "pioc_ruleset.asm"

    #addr 0x0000
    dw 0x0000                   ; PC=0 is reserved / reset entry
    jmp nfc_init

; =============================================================================
; REGISTER ALLOCATIONS (0x20 - 0x3F)
; =============================================================================
R_DELAY_CNT   = SFR_DATA_REG0   ; 0x20: Delay loop counter
R_BIT_MASK    = SFR_DATA_REG1   ; 0x21: Mask / scratch temporary
R_RX_BYTE     = SFR_DATA_REG2   ; 0x22: RX buffer byte index
R_RX_BIT      = SFR_DATA_REG3   ; 0x23: Half-bit phase accumulator
R_SC_CNT      = SFR_DATA_REG3   ; 0x23: Subcarrier cycle counter (shared w/ R_RX_BIT)
R_RX_LOOP_I   = SFR_DATA_REG4   ; 0x24: Modified Miller pulse-gap counter
R_TX_ACC      = SFR_DATA_REG4   ; 0x24: TX Bresenham fractional phase accumulator
R_TX_BIT_CNT  = SFR_DATA_REG5   ; 0x25: TX bit loop counter
R_TX_PARITY   = SFR_DATA_REG6   ; 0x26: TX parity / FLL min |e| threshold
R_TX_DATA     = SFR_DATA_REG7   ; 0x27: Byte being serialized / FLL signed error
R_CRC_LO      = SFR_DATA_REG8   ; 0x28: CRC-16 low byte / FLL half-bit count H
R_CRC_HI      = SFR_DATA_REG9   ; 0x29: CRC-16 high byte / FLL gain K
R_CRC_CH      = SFR_DATA_REG10  ; 0x2A: CRC scratch byte
R_LAST_TMR0   = SFR_DATA_REG10  ; 0x2A: Latched 1X Timer0 at last RX pause rise
R_CRC_SCR     = SFR_DATA_REG11  ; 0x2B: Dedicated CRC / FLL scratch register
R_TX_LEN      = SFR_DATA_REG12  ; 0x2C: Dedicated TX length / FDT trim / |e|
R_SCRATCH     = SFR_DATA_REG13  ; 0x2D: General scratch (saves R_RX_BIT across FDT)
R_ROM_ADDR_LO = SFR_DATA_REG14  ; 0x2E: ROM word pointer (low 8 bits, high = ROM_DATA_PAGE)
R_PAUSE_W     = SFR_DATA_REG15  ; 0x2F: Measured SoC pause width W_meas (1X Timer0 ticks)
R_TAG_STATE   = SFR_DATA_EXCH   ; 0x1F: Tag state flags (bit 0 = HALTED)

; Shared PIOC SRAM table layout (ROM_DATA_PAGE = 0x04, word 0x0400..0x047A):
;   0x0400..0x043F (0x0800..0x087F): Type 2 tag storage (Blocks 0..31, 128B + 12B zero pad)
;   0x0450..0x046F (0x08A0..0x08DF): Precomputed READ(0..31) CRC-16 table [CRC_LO, CRC_HI]
;   0x0470..0x047A (0x08E0..0x08F5): Prebuilt ATQA / CL1 / CL2 reply frames
ROM_DATA_PAGE     = 0x04
ROM_CRC_BASE      = 0x50
ROM_ATQA_ADDR     = 0x70
ROM_CL1_ANTI_ADDR = 0x71
ROM_CL1_SAK_ADDR  = 0x74
ROM_CL2_ANTI_ADDR = 0x76
ROM_CL2_SAK_ADDR  = 0x79

; Working buffer (10 bytes) at SFR_DATA_REG16 to REG25 (0x30 - 0x39)
; Mailbox during WRITE:
;   BUF_BASE + 0 (0x30): Command (0xA2)
;   BUF_BASE + 1 (0x31): Block number
;   BUF_BASE + 2 (0x32): Data byte 0
;   BUF_BASE + 3 (0x33): Data byte 1
;   BUF_BASE + 4 (0x34): Data byte 2
;   BUF_BASE + 5 (0x35): Data byte 3
BUF_BASE      = 0x30            ; SFR_DATA_REG16
R_BIT_FRAC    = SFR_DATA_REG26  ; 0x3A: Calibrated bit-period frac (1/256 cy, nom 25)
R_BIT_INT     = SFR_DATA_REG27  ; 0x3B: Calibrated bit-period offset above 436 cy (nom 17 -> 453)
; Diagnostics:
;   REG28 (0x3C): boot counter
;   REG29 (0x3D): ATQA counter
;   REG30 (0x3E): rx_done counter
;   REG31 (0x3F): last decoded command byte
; Status GP flags (SFR_STATUS_REG):
;   SB_GP_BIT_X (bit 1): coarse FLL locked
;   SB_GP_BIT_Y (bit 3): fine FLL locked

; Bit-index constants for SFR / state flags
BIT_C         = 0               ; SFR_STATUS_REG: Carry / Borrow
BIT_X         = 1               ; SFR_STATUS_REG: SB_GP_BIT_X (coarse FLL locked)
BIT_Y         = 3               ; SFR_STATUS_REG: SB_GP_BIT_Y (fine FLL locked)
BIT_TOUT_RST  = 4               ; SFR_STATUS_REG: SB_EN_TOUT_RST
BIT_IO1_DIR   = 1               ; SFR_PORT_DIR:   IO1 direction (1=low, 0=float)
BIT_IO1_OUT   = 1               ; SFR_PORT_IO:    IO1 output latch (0)
BIT_IO0_IN    = 4               ; SFR_PORT_IO:    IO0 input state
BIT_INT_REQ   = 7               ; SFR_SYS_CFG:    SB_INT_REQ
BIT_HALTED    = 0               ; R_TAG_STATE:    Type 2 HALT state

; =============================================================================
; INITIALIZATION
; =============================================================================
nfc_init:
    mova1f 0x00                 ; Set both IO0 and IO1 as Input
    bc SFR_PORT_DIR, BIT_IO1_DIR ; OUT1 = float
    bc SFR_STATUS_REG, BIT_TOUT_RST ; Disable Timer0 timeout reset (SB_EN_TOUT_RST = 0)
    bc SFR_STATUS_REG, BIT_X    ; SB_GP_BIT_X = 0 (coarse FLL unlocked)
    bc SFR_STATUS_REG, BIT_Y    ; SB_GP_BIT_Y = 0 (fine FLL unlocked)
    clr R_TAG_STATE             ; Clear tag state flags (HALTED = 0)
    clr SFR_TMR0_INIT           ; Free-running mod-256 counter
    movl 0x27                   ; Timer0 enable, timer mode, 1X prescaler (48 MHz, 20.83 ns/tick)
    mova SFR_TIMER_CTRL
    movl 17                     ; Nominal 48.000 MHz bit period = 453.0977 cy (436 + 17 + 25/256)
    mova R_BIT_INT
    movl 25
    mova R_BIT_FRAC
    inc SFR_DATA_REG28, f       ; Diagnostic: increment boot counter (REG28)
    jmp rx_reset

#align 16
get_bit_mask:
    andl 0x07
    add SFR_PRG_COUNT, f
    retl 0x01
    retl 0x02
    retl 0x04
    retl 0x08
    retl 0x10
    retl 0x20
    retl 0x40
    retl 0x80

; =============================================================================
; RX: MODIFIED MILLER DEMODULATION (10x-unrolled rising-edge resync)
; =============================================================================
rx_field_off:
    bc R_TAG_STATE, BIT_HALTED           ; RF field dropped / timeout: clear HALT state
rx_reset:
    bc SFR_PORT_DIR, BIT_IO1_DIR          ; Ensure IO1 is Input (high-Z, antenna unmodulated)
    bc SFR_PORT_IO, BIT_IO1_OUT           ; Preload OUT1 = 0 (open-drain via DIR1)
    btss SFR_PORT_IO, BIT_IO0_IN         ; If RF field is already low on re-entry, clear HALT
    bc R_TAG_STATE, BIT_HALTED

    ; Reset falling flag
    clr SFR_BIT_CYCLE
    ; Wait for leading edge of reader transmission on IO0 (PC18 <- PA1 CMP1 out)
    waitb WB_PORT_I0_FALL
    clr SFR_TMR0_COUNT          ; Measure SoC pause width W from exact falling edge

    movl 0
    mova R_RX_BYTE
    mova R_RX_BIT
    mova BUF_BASE               ; Clear buffer[0]

    call wait_io0_high
    jc rx_field_off             ; RF field dropped / W > 5 us: abort cleanly & unhalt
    mov SFR_TMR0_COUNT, a       ; A = W_meas (<= 255 guaranteed by 230-cy timeout)
    clr SFR_TMR0_COUNT          ; Start 1X Timer0 at SoC rising edge (preserves A)
    mova R_PAUSE_W

    movl 4
    mova R_RX_LOOP_I            ; Gap counter i = 4 down to 1 (4 half-bits total)
    movl 55                     ; ~3.77 us post-rise (181 cy; widens k=4 margin at W=1.5us,+3%)
    call delay_3n
    jmp rx_gap_check

; Shared 10x-unrolled rising-edge wait: 23 cy/iter, 10*23 = 230 cy (~4.79 us timeout).
; Slot 0 returns directly ([3..8] cy, ctr 5.5) while Slots 1..9 jump ([5..7] cy, ctr 6.0),
; eliminating loop-wrap bias and cutting 5-cy wrap blind-spot rate by 20%.
wait_io0_high:
    bc SFR_STATUS_REG, BIT_C        ; Pre-clear C=0 so Slot 0 can ret directly
    movl 10
    mova R_DELAY_CNT
.L_wih:
    btsc SFR_PORT_IO, BIT_IO0_IN
    ret
    btsc SFR_PORT_IO, BIT_IO0_IN
    jmp .L_wih_ok
    btsc SFR_PORT_IO, BIT_IO0_IN
    jmp .L_wih_ok
    btsc SFR_PORT_IO, BIT_IO0_IN
    jmp .L_wih_ok
    btsc SFR_PORT_IO, BIT_IO0_IN
    jmp .L_wih_ok
    btsc SFR_PORT_IO, BIT_IO0_IN
    jmp .L_wih_ok
    btsc SFR_PORT_IO, BIT_IO0_IN
    jmp .L_wih_ok
    btsc SFR_PORT_IO, BIT_IO0_IN
    jmp .L_wih_ok
    btsc SFR_PORT_IO, BIT_IO0_IN
    jmp .L_wih_ok
    btsc SFR_PORT_IO, BIT_IO0_IN
    jmp .L_wih_ok
    decsz R_DELAY_CNT, f
    jmp .L_wih
    bs SFR_STATUS_REG, BIT_C
.L_wih_ok:
    ret

rx_loop:
    mov R_TX_LEN, a
    subl 46                     ; Compensates 0/parity rx_write (-3*R_TX_LEN on rollover) + jmp
    jmp rx_delay

rx_loop_bit1:
    mov R_TX_LEN, a
    subl 42                     ; Compensates 1-bit rx_write (-3*R_TX_LEN on rollover)
rx_delay:
    call delay_3n
    movl 4
    mova R_RX_LOOP_I            ; Gap counter i = 4 down to 1 (4 half-bits total)
    jmp rx_gap_check

rx_gap_poll:
    movl 72                     ; Subsequent half-bits: (1 + 3*72 + 4) + 6 cy loop = 227 cy (4.729 us)
    call delay_3n

rx_gap_check:
    ; Check IO0 pin state (Bit 4 of SFR_PORT_IO); fall through immediately to wait_io0_high on pulse
    btsc SFR_PORT_IO, BIT_IO0_IN
    jmp rx_no_pulse

rx_write:
    call wait_io0_high
    jc rx_field_off             ; RF field dropped / W > 4.8 us: abort cleanly & unhalt
    jmp .L_t0_rd                ; +2 cy (1 word): cancels 1-cy read-before-tick offset -> 0.0 cy bias
.L_t0_rd:
    mov SFR_TMR0_COUNT, a       ; Latch 1X Timer0 at pause rising edge (cancels pause width W)
    mova R_LAST_TMR0

    ; Decode pulse gap length (after rising-edge wait to minimize end-of-pause overshoot)
    mov R_RX_LOOP_I, a
    cmpl 4
    jz rx_reset                 ; Gap was 1 half-bit: illegal sequence
    cmpl 3
    jz .L_gap_ok                ; Gap was 2 half-bits
    cmpl 2
    jz .L_pulse_i1              ; Gap was 3 half-bits

    ; Gap was 4 half-bits (i == 1)
    inc R_RX_BIT, f
.L_pulse_i1:
    inc R_RX_BIT, f
.L_gap_ok:

    ; Check if byte + parity is complete (rx_bit >= 18)
    clr R_TX_LEN                ; 0 iterations subtracted unless byte rollover occurs
    movl 18
    sub R_RX_BIT, a
    jc .L_process_bit           ; C=1 (borrow) if rx_bit < 18

    movl 5
    mova R_TX_LEN               ; Compensate byte-rollover overhead in delay_3n
    inc R_RX_BYTE, f            ; Next buffer byte
    ; Bounds check: max 10 bytes (0x30..0x39), keep REG26/REG27 & REG28..31 safe
    movl 10
    sub R_RX_BYTE, a
    jnc rx_reset                ; C=0 (no borrow) if R_RX_BYTE >= 10 -> abort

    movl 18
    sub R_RX_BIT, f             ; rx_bit -= 18

    ; Clear new buffer slot
    movl BUF_BASE
    add R_RX_BYTE, a
    mova SFR_INDIR_ADDR
    movl 0
    mova SFR_INDIR_PORT

.L_process_bit:
    ; If rx_bit is odd, pulse landed in 2nd half -> data bit is 1
    mov R_RX_BIT, a
    andl 0x01
    jz .L_skip_write

    ; Skip parity bit: bit 4 set means rx_bit >= 16 (16 or 17 = parity bit)
    btsc R_RX_BIT, 4
    jmp .L_skip_write

    ; Data bit index is (rx_bit >> 1). Lookup 1 << (rx_bit >> 1) via jump table
    bc SFR_STATUS_REG, BIT_C
    rcr R_RX_BIT, a
    call get_bit_mask
    mova R_BIT_MASK

    ; OR bit mask into current buffer byte
    movl BUF_BASE
    add R_RX_BYTE, a
    mova SFR_INDIR_ADDR
    mov SFR_INDIR_PORT, a
    ior R_BIT_MASK, a
    mova SFR_INDIR_PORT

    inc R_RX_BIT, f
    inc R_RX_BIT, f             ; rx_bit += 2 (advance one full bit period)
    jmp rx_loop_bit1            ; Compensate extra 1-bit write cycles

.L_skip_write:
    inc R_RX_BIT, f
    inc R_RX_BIT, f             ; rx_bit += 2 (advance one full bit period)
    jmp rx_loop

rx_no_pulse:
    decsz R_RX_LOOP_I, f
    jmp rx_gap_poll

    ; No pulse for 4 half-bits -> End of Frame (EOF) falls through to rx_done
rx_done:
    inc SFR_DATA_REG30, f       ; Diagnostic: rx_done counter (REG30)
    mov R_RX_BIT, a
    jz .L_skip_diag
    ; Diagnostic: latch non-empty decoded command byte (REG31)
    mov BUF_BASE, a
    mova SFR_DATA_REG31
.L_skip_diag:

    ; Increment rx_byte if at least 7 bits received
    movl 8
    sub R_RX_BIT, a
    jc .L_rx_cnt_ok             ; C=1 (borrow): rx_bit < 8, no partial byte to count
    inc R_RX_BYTE, f
.L_rx_cnt_ok:
    mov R_RX_BYTE, a
    jz rx_reset

    ; Dynamic Frame Delay Time (FDT) Alignment
    mov R_RX_BIT, a
    mova R_SCRATCH              ; Save R_RX_BIT for FLL
    andl 0x01
    jz .L_fdt_nominal
    movl 46                     ; 226 + (R_BIT_INT - 17) cy: exact HSI-scaled half-bit (no rollover skew)
    call tx_cal_pause           ; R_TX_ACC (=R_RX_LOOP_I) is 0 at EOF -> exact, no carry

; =============================================================================
; COMMAND DISPATCH & FDT ROUTING
; =============================================================================
.L_fdt_nominal:
    mov BUF_BASE, a
    cmpl 0x26                   ; REQA
    jz cmd_reqa_pad
    cmpl 0x52                   ; WUPA
    jz cmd_wupa_check
    cmpl 0x30                   ; READ
    jz cmd_read
    cmpl 0xA2                   ; WRITE
    jz cmd_write
    cmpl 0x50                   ; HLTA
    jz cmd_hlta
    cmpl 0x93                   ; Cascade Level 1
    jz .L_check_cl1_anti
    cmpl 0x95                   ; Cascade Level 2
    jz .L_fdt_cl2
    jmp rx_reset

.L_check_cl1_anti:
    mov BUF_BASE + 1, a
    subl 0x20                   ; CL1 Anticollision (calibrates before FDT & TX)
    jz cmd_cl1_anti
    movl 214                    ; CL1 Select rising-edge FDT trim
    call delay_fdt_cal
    jmp cmd_cl1_sel_check

.L_fdt_cl2:
    movl 214                    ; CL2 Anti/Select rising-edge FDT trim
    call delay_fdt_cal

; =============================================================================
; COMMAND HANDLERS
; =============================================================================
cmd_cl2:
    mov BUF_BASE + 1, a         ; NVB byte
    cmpl 0x20                   ; Anticollision
    jz .L_cl2_anticollision
    cmpl 0x70                   ; Select
    jz .L_cl2_select
    jmp rx_reset

.L_cl2_anticollision:
    mov R_RX_BYTE, a
    subl 2
    jnz rx_reset
    mov R_SCRATCH, a
    subl 2
    jnz rx_reset
    ; Transmit prebuilt UID3..UID6 + BCC1 (5 bytes)
    movl 5
    mova R_TX_LEN
    movl ROM_CL2_ANTI_ADDR
    jmp tx_frame_from_rom

.L_cl2_select:
    movl 2                      ; CL2_SEL smoothing K=2 (averages w/ CL1_SEL)
    mova R_CRC_HI
    movl ROM_CL2_SAK_ADDR
tx_select_sak:
    mova R_ROM_ADDR_LO
    mov R_RX_BYTE, a
    subl 9
    jnz rx_reset
    movl 3
    mova R_TX_LEN
    call tx_start_frame
    nop
    call tx_stream_bytes
    call tx_end_frame
    call fll_from_select
    jmp rx_reset

cmd_hlta:
    ; Validate HLTA (50 00 57 CD): R_RX_BYTE==4, R_SCRATCH==2, bytes 1..3 == 00 57 CD
    mov R_RX_BYTE, a
    subl 4
    jnz rx_reset
    mov R_SCRATCH, a
    subl 2
    jnz rx_reset
    mov BUF_BASE + 1, a
    jnz rx_reset
    mov BUF_BASE + 2, a
    subl 0x57
    jnz rx_reset
    mov BUF_BASE + 3, a
    subl 0xCD
    jnz rx_reset
    bs R_TAG_STATE, BIT_HALTED           ; Enter HALT state (ignore REQA until WUPA or RF field drop)
    btss SFR_STATUS_REG, BIT_X      ; Require coarse lock (X==1) to prevent mod-256 aliasing on H=74
    jmp rx_reset
    ; Fine FLL lock on 74 half-bits (349.26 us) with deadbeat K=7
    movl 74
    mova R_CRC_LO
    movl 7
    mova R_CRC_HI
    clr R_TX_PARITY             ; min_abs_e = 0 (always commit)
    call fll_update
    btss SFR_STATUS_REG, BIT_C      ; Only set Y=1 if commit succeeded (C==0); X is already 1
    bs SFR_STATUS_REG, BIT_Y
    jmp rx_reset

cmd_reqa_pad:
    ; REQA: stay silent while HALTED; validate exact 7-bit EOF (R_SCRATCH==16, H=16)
    btsc R_TAG_STATE, BIT_HALTED
    jmp rx_reset
    mov R_SCRATCH, a
    subl 16
    jnz rx_reset
    movl 32                     ; H=16 deadbeat gain K=32
    mova R_CRC_HI
    movl 16
    mova R_CRC_LO
    jmp cmd_reqa_wupa

cmd_wupa_check:
    ; WUPA: validate exact 7-bit EOF (R_SCRATCH==15, H=15), clear HALT state
    mov R_SCRATCH, a
    subl 15
    jnz rx_reset
    bc R_TAG_STATE, BIT_HALTED           ; Wake from HALT state
    movl 34                     ; H=15 near-deadbeat gain K=34 (2*256/15 = 34.13)
    mova R_CRC_HI
    movl 15
    mova R_CRC_LO

cmd_reqa_wupa:
    mov R_RX_BYTE, a            ; Require exact 1 short 7-bit byte
    subl 1
    jnz rx_reset
    ; Calibrate/track HSI on WUPA/REQA BEFORE ATQA TX:
    ;   X==0, Y==0 -> full deadbeat (K=34/32, min|e|=0)
    ;   X==1, Y==0 -> half-gain smooth (K=17/16, min|e|=0) self-heals noisy WUPA#1
    ;   X==1, Y==1 -> thermal re-lock only on |e|>=12 (~0.35% shift)
    clr R_TX_PARITY
    btsc SFR_STATUS_REG, BIT_Y
    jmp .L_rw_ymode
    btss SFR_STATUS_REG, BIT_X
    jmp .L_rw_fll
    bc SFR_STATUS_REG, BIT_C
    rcr R_CRC_HI, f
    jmp .L_rw_fll
.L_rw_ymode:
    movl 12
    mova R_TX_PARITY
.L_rw_fll:
    call fll_update
    btss SFR_STATUS_REG, BIT_C      ; Set X = 1 ONLY if outlier check passed (C==0)
    bs SFR_STATUS_REG, BIT_X
.L_rw_fdt:
    movl 147                    ; ATQA rising-edge FDT trim
    call delay_fdt_cal

    inc SFR_DATA_REG29, f       ; Diagnostic: count ATQA transmissions
    ; Transmit prebuilt ATQA (0x44, 0x00)
    movl 2
    mova R_TX_LEN
    movl ROM_ATQA_ADDR
    jmp tx_frame_from_rom

cmd_cl1_anti:
    mov R_RX_BYTE, a
    subl 2
    jnz rx_reset
    mov R_SCRATCH, a
    subl 2
    jnz rx_reset
    btss SFR_STATUS_REG, BIT_X      ; Require coarse lock (X==1) to prevent H=38 mod-256 aliasing
    jmp .L_cl1_skip_fll
    ; Calibrate FLL on 93 20 (H=38, K=13) during FDT BEFORE transmitting CL1_ANTI.
    ; Near-deadbeat gain K=13 (2*256/38 = 13.47); when Y==1 require |e|>=8 to ignore dW droop.
    movl 38
    mova R_CRC_LO
    movl 13
    mova R_CRC_HI
    movl 0                      ; min_abs_e = 0 if Y==0, 8 if Y==1 (constant 4 cy)
    btsc SFR_STATUS_REG, BIT_Y
    movl 8
    mova R_TX_PARITY
    call fll_update
    jmp .L_cl1_fdt
.L_cl1_skip_fll:
    movl 88                     ; Constant-time match for fll_update when X==0
    call delay_3n
.L_cl1_fdt:
    movl 147                    ; CL1_ANTI rising-edge FDT trim
    call delay_fdt_cal

    ; Transmit prebuilt CT (0x88) + UID0..UID2 + BCC0 (5 bytes)
    movl 5
    mova R_TX_LEN
    movl ROM_CL1_ANTI_ADDR
    jmp tx_frame_from_rom

cmd_cl1_sel_check:
    mov BUF_BASE + 1, a
    subl 0x70
    jnz rx_reset
    movl 3                      ; CL1_SEL deadbeat K=3
    mova R_CRC_HI
    movl ROM_CL1_SAK_ADDR
    jmp tx_select_sak

cmd_read:
    ; Validate 4-byte READ frame and block < 32 (within 128-byte tag storage)
    mov R_RX_BYTE, a
    subl 4
    jnz rx_reset
    mov BUF_BASE + 1, a
    mova R_ROM_ADDR_LO
    movl 32
    sub R_ROM_ADDR_LO, a
    jnc rx_reset                ; C=0 (no borrow): block >= 32 -> out of bounds

    ; Load host-precomputed CRC-16 from word 0x0450 + block
    mov BUF_BASE + 1, a
    addl ROM_CRC_BASE
    mova SFR_INDIR_ADDR
    movl ROM_DATA_PAGE
    rdcode
    mova R_CRC_LO
    mov SFR_INDIR_ADDR, a
    mova R_CRC_HI

    ; Word Address = 0x0400 + (Block * 2)
    bc SFR_STATUS_REG, BIT_C
    rcl R_ROM_ADDR_LO, f        ; R_ROM_ADDR_LO = Block * 2

    movl 215                    ; READ rising-edge FDT trim (no runtime CRC loop)
    call delay_fdt_cal

    ; Stream 16 bytes + precomputed CRC-16 back-to-back with exact 10-cy spacing
    movl 16
    mova R_TX_LEN
    call tx_start_frame
    nop
    call tx_stream_bytes
    jmp .L_rd_p1
.L_rd_p1:
    nop
    mov R_CRC_LO, a
    call tx_byte
    jmp .L_rd_p2
.L_rd_p2:
    jmp .L_rd_p3
.L_rd_p3:
    jmp .L_rd_p4
.L_rd_p4:
    nop
    mov R_CRC_HI, a
    call tx_byte
    call tx_end_frame
    jmp rx_reset

cmd_write:
    ; Validate exact 8-byte WRITE frame and incoming CRC
    mov R_RX_BYTE, a
    subl 8
    jnz rx_reset
    call crc_init
    movl BUF_BASE
    mova SFR_INDIR_ADDR2
    movl 8
    mova R_SCRATCH

.L_write_crc_check:
    mov SFR_INDIR_PORT2, a
    call crc_update
    decsz R_SCRATCH, f
    jmp .L_write_crc_check

    movl 146                    ; WRITE ACK/NAK rising-edge FDT trim
    call delay_fdt_cal

    ; Valid CRC results in R_CRC_LO and R_CRC_HI == 0
    mov R_CRC_LO, a
    ior R_CRC_HI, a
    jnz .L_write_crc_err

    ; 1. Acknowledge to smartphone over RF FIRST
    movl 0x0A                   ; 4-bit ACK
    call tx_4bit

    ; 2. Wake Main CPU to commit data into SRAM
    bs SFR_SYS_CFG, BIT_INT_REQ           ; SB_INT_REQ = 1

    ; 3. Safely enter wait loop (safe point for host CPU suspension)
    jmp rx_reset

.L_write_crc_err:
    ; Transmit 4-bit NAK (0x01: CRC Error)
    movl 0x01
    call tx_4bit
    jmp rx_reset

; =============================================================================
; TX ENGINE: PER-BIT FRACTIONAL PHASE-COHERENT MANCHESTER ON IO1 (PC19)
; =============================================================================
; In Type A NFC (PICC to PCD, 106 kbps):
; - Subcarrier frequency fs = 847.5 kHz (13.56 MHz / 16).
; - Each half-bit (4.72 us) has 4 subcarrier cycles; full bit = ~453.1 cy @ 48 MHz.
; - Subcarrier modulation is generated on PC19 (IO1) in open-drain via DIR1:
;     OUT1 = 0, DIR1 = 1: Pulled to GND (load modulation active)
;     OUT1 = 0, DIR1 = 0: Released / Floating (load modulation inactive)
; - Timer0 is NOT used for TX output because it only routes to IO0 (PC18).

tx_init_byte:
    movl 8
    mova R_TX_BIT_CNT
    movl 1                      ; Preload odd parity tracker = 1 (bit 7 = 0 -> send parity)
    mova R_TX_PARITY
    ret

tx_start_frame:
    bc SFR_PORT_DIR, BIT_IO1_DIR
    bc SFR_PORT_IO, BIT_IO1_OUT           ; Preload OUT1 = 0 (open-drain via DIR1)
    movl 0x80
    mova R_TX_ACC               ; Center-rounded Bresenham phase accumulator
    ; Start Bit (logical '1'): Burst in 1st half, calibrated Pause in 2nd half
    call tx_subcarrier_burst
    call tx_init_byte           ; Preload first byte bit/parity counters (8 cy)
    movl 40                     ; 268 + 8 + 4*40 + R_BIT_INT = 436 + R_BIT_INT net cy w/ caller
    call tx_cal_pause
    ret

; Tail-callable full-frame TX from ROM_DATA_PAGE (0x04).
; Entry: A = low word addr, R_TX_LEN = byte count (>= 1). Ends via rx_reset (stack <= 4/6).
tx_frame_from_rom:
    mova R_ROM_ADDR_LO
    call tx_start_frame
    nop
    call tx_stream_bytes
    call tx_end_frame
    jmp rx_reset

tx_byte:
    mova R_TX_DATA

tx_bits_loop:
    rcr R_TX_DATA, f            ; Shift LSB into Carry
    jc .L_bit_one

.L_bit_zero:
    ; Half-bit-centered Manchester 0: shift pre/post around 205-cy burst in 4-cy steps
    ; k = (R_BIT_INT + 2) >> 3 (0..4): pre = 224 - 4*k + I + D cy, post = 4 + 4*k cy -> exact 436+I+D
    mov R_BIT_INT, a
    addl 2
    mova R_CRC_SCR
    bc SFR_STATUS_REG, BIT_C
    rcl R_CRC_SCR, f
    swap R_CRC_SCR, a
    andl 0x07
    mova R_CRC_SCR
    subl 47                     ; A = 47 - k
    call tx_cal_pause
    call tx_sc_4pulses
    mov R_CRC_SCR, a
    jz .L_bz_k0                 ; k==0: 1 + 2 + 1 = 4 cy
    mova R_DELAY_CNT
.L_bz_post:
    nop
    decsz R_DELAY_CNT, f
    jmp .L_bz_post              ; k>=1: 1 + 1 + 1 + (4*k - 1) + 2 = 4 + 4*k cy
    jmp .L_bit_adv

.L_bit_one:
    ; Manchester 1: Burst during 1st half, Calibrated Pause during 2nd half
    movl 1
    xor R_TX_PARITY, f          ; Invert parity tracker
    call tx_subcarrier_burst
    movl 44                     ; 254 + 4*44 + 6 + R_BIT_INT = 436 + R_BIT_INT cy
    call tx_cal_pause
    nop
.L_bz_k0:
    nop

.L_bit_adv:
    decsz R_TX_BIT_CNT, f
    jmp tx_bits_loop

    ; Equalize bit-7 -> parity timing with bits 0..6 (exact 4 cy); return early for tx_4bit
    btsc R_TX_PARITY, 7         ; Bit 7 == 0 (tx_byte) -> 2 cy skip; bit 7 == 1 (tx_4bit) -> ret
    ret
    nop
    nop
    mov R_TX_PARITY, a
    jz .L_parity_zero
.L_parity_one:
    call tx_subcarrier_burst
    call tx_init_byte           ; Preload next byte bit/parity counters (8 cy)
    movl 40                     ; 268 + 8 + 4*40 + R_BIT_INT = 436 + R_BIT_INT net cy
    call tx_cal_pause
    ret
.L_parity_zero:
    call tx_init_byte           ; 8 cy (preloads R_TX_BIT_CNT=8, R_TX_PARITY=1)
    btsc R_BIT_INT, 4           ; Split at I=16 so parity-0 burst stays centered +-25 deg across +-3%
    jmp .L_pz_hi
    movl 44                     ; I < 16: pre = 213+I+D, total = 420+I+D from jz (exact match)
    call tx_cal_pause
    jmp .L_pz_lo_go
.L_pz_lo_go:
    jmp tx_sc_4pulses
.L_pz_hi:
    movl 43                     ; I >= 16: pre = 209+I+D, post = +5 cy, total = 420+I+D exact
    call tx_cal_pause
    call tx_sc_4pulses
    jmp .L_pz_hi_end
.L_pz_hi_end:
    nop
    ret

tx_4bit:
    ; Transmit 4 bits without parity (for ACK / NAK) sharing tx_bits_loop
    mova R_TX_DATA
    call tx_start_frame
    jmp .L_tx4_1                ; Exact 11 cy from tx_start_frame return to rcr R_TX_DATA, f
.L_tx4_1:
    jmp .L_tx4_2
.L_tx4_2:
    nop
    movl 4
    mova R_TX_BIT_CNT
    movl 0x80                   ; Bit 7 = 1 suppresses parity bit in tx_bits_loop
    mova R_TX_PARITY
    call tx_bits_loop
    call tx_end_frame
    ret

tx_end_frame:
    bc SFR_PORT_IO, BIT_IO1_OUT           ; Preload OUT1 = 0
    bc SFR_PORT_DIR, BIT_IO1_DIR          ; IO1 floating
    ret

; =============================================================================
; BIT-BANGED SUBCARRIER BURST & CALIBRATED 1-CYCLE + FRACTIONAL PAUSE PRIMITIVES
; =============================================================================
tx_sc_4pulses:
    ; Shared 4-pulse 847.1 kHz burst core (57/56/57 cy periods, 28-cy LOW ~50% duty).
    ; Exact 205 cy total w/ call, leaves IO1 floating.
    movl 4
    mova R_SC_CNT               ; 4 LOW pulses, 3 HIGH gaps (REG3)
.L_sc_p:
    bs SFR_PORT_DIR, BIT_IO1_DIR ; PC19 LOW (load modulation active)
    movl 7
    mova R_DELAY_CNT
.L_sc_p1:
    decsz R_DELAY_CNT, f
    jmp .L_sc_p1
    nop
    nop
    decsz R_SC_CNT, f           ; Pulses 1..4: exact 28 cy LOW
    jmp .L_sc_hi
    nop
    bc SFR_PORT_DIR, BIT_IO1_DIR
    ret

.L_sc_hi:
    bc SFR_PORT_DIR, BIT_IO1_DIR ; PC19 FLOAT (load modulation released)
    movl 7
    mova R_DELAY_CNT
.L_sc_p2:
    decsz R_DELAY_CNT, f
    jmp .L_sc_p2
    nop
    btsc R_SC_CNT, 0            ; R_SC_CNT = 3, 2, 1 -> 29, 28, 29 cy HIGH (57, 56, 57 cy)
    jmp .L_sc_hi2
.L_sc_hi2:
    jmp .L_sc_p

tx_subcarrier_burst:
    call tx_sc_4pulses          ; 205 + 19 = 224 cy w/ call
    movl 4
    jmp delay_3n

; Calibrated pause: entry A = base_iters (4-cy loop).
; Total `call tx_cal_pause` = 25 + 4*base_iters + R_BIT_INT + carry(R_TX_ACC += R_BIT_FRAC) cy.
tx_cal_pause:
    bc SFR_PORT_DIR, BIT_IO1_DIR
    mova R_BIT_MASK
    mov R_BIT_INT, a
    mova R_DELAY_CNT
    bc SFR_STATUS_REG, BIT_C
    rcr R_DELAY_CNT, f
    bc SFR_STATUS_REG, BIT_C
    rcr R_DELAY_CNT, f
    mov R_BIT_MASK, a
    add R_DELAY_CNT, f
.L_tcp_loop:
    nop
    decsz R_DELAY_CNT, f
    jmp .L_tcp_loop
    mov R_BIT_FRAC, a
    add R_TX_ACC, f
    jnc .L_tcp_nf
    nop
    nop
.L_tcp_nf:
    mov R_BIT_INT, a
    andl 0x01
    jz .L_tcp_nr1
    nop
    nop
.L_tcp_nr1:
    mov R_BIT_INT, a
    andl 0x02
    jz .L_tcp_nr2
    nop
    nop
    nop
.L_tcp_nr2:
    ret

; Stream R_TX_LEN bytes (>= 1, even or odd) from ROM_DATA_PAGE:R_ROM_ADDR_LO.
; Maintains exact 10 cy between every pair of tx_byte calls.
tx_stream_bytes:
.L_stream_loop:
    mov R_ROM_ADDR_LO, a        ; 1 cy
    mova SFR_INDIR_ADDR         ; 1 cy
    movl ROM_DATA_PAGE          ; 1 cy
    rdcode                      ; 2 cy: A = Byte 1 (lo), SFR_INDIR_ADDR = Byte 2 (hi)
    call tx_byte                ; 2 cy (7 cy from .L_stream_loop)
    decsz R_TX_LEN, f           ; 1 cy if > 0, 2 cy if done
    jmp .L_stream_hi            ; 2 cy
    ret
.L_stream_hi:
    inc R_ROM_ADDR_LO, f        ; 1 cy
    jmp .L_sr1                  ; 2 cy
.L_sr1:
    nop                         ; 1 cy
    mov SFR_INDIR_ADDR, a       ; 1 cy
    call tx_byte                ; 2 cy (exact 10 cy from Byte 1)
    decsz R_TX_LEN, f           ; 1 cy if > 0, 2 cy if done
    jmp .L_stream_loop          ; 2 cy (exact 10 cy to next Byte 1)
    ret

; =============================================================================
; 1X-TIMER0 DIGITAL FREQUENCY-LOCKED LOOP (FLL)
; =============================================================================
; Entry (fll_from_select): R_CRC_HI = K (3 for CL1_SEL, 2 for CL2_SEL)
fll_from_select:
    btss SFR_STATUS_REG, BIT_X      ; Require coarse lock (X==1) to prevent H=164 mod-256 aliasing
    ret
    mov R_SCRATCH, a            ; Require exact 9-byte terminal bit phase: 19 (H=163) or 2 (H=164)
    cmpl 19
    jz .L_fll_sel_odd
    cmpl 2
    jnz .L_fll_sel_done
    movl 164                    ; Last bit 0 (even half-bits)
    jmp .L_fll_sel_go
.L_fll_sel_odd:
    movl 163                    ; Last bit 1 (odd half-bits)
.L_fll_sel_go:
    mova R_CRC_LO
    clr R_TX_PARITY             ; min_abs_e = 0
    call fll_update
    btss SFR_STATUS_REG, BIT_C      ; Set Y=1 only when commit succeeded (C==0); X is already 1
    bs SFR_STATUS_REG, BIT_Y
.L_fll_sel_done:
    ret

; Multi-frame 1X-Timer0 FLL update:
;   pred = (((H * ((0xB4 + R_BIT_INT)<<8 | R_BIT_FRAC)) >> 8) + 1) >> 1 ^ (0x80 if H odd else 0)
;   Inputs: R_CRC_LO = H (half-bits), R_CRC_HI = K (6-bit gain), R_TX_PARITY = min |e|
;   Returns: C = 0 if update committed, C = 1 if rejected/skipped.
fll_update:
    mov R_CRC_LO, a
    mova R_TX_DATA              ; h_tmp = H
    movl 0xB4
    add R_BIT_INT, a
    mova R_CRC_SCR              ; x_hi = 0xB4 + R_BIT_INT (<= 0xD4)
    clr R_BIT_MASK              ; p_hi = 0
    clr R_DELAY_CNT             ; p_lo = 0
    movl 8
    mova R_TX_BIT_CNT

.L_m1_loop:
    bc SFR_STATUS_REG, BIT_C
    rcr R_TX_DATA, f
    jnc .L_m1_zero              ; C is already 0
    mov R_BIT_FRAC, a
    add R_DELAY_CNT, f          ; p_lo += x_lo, C = c0
    mov R_CRC_SCR, a
    btsc SFR_STATUS_REG, BIT_C
    addl 1                      ; x_hi + c0 (<= 0xD5, never overflows)
    add R_BIT_MASK, f           ; p_hi += A, C = exact 17th-bit carry-out
    jmp .L_m1_shift
.L_m1_zero:                     ; Balance 0-bit (2+7=9 cy) to match 1-bit (1+6+2=9 cy)
    movl 2
    mova R_TX_LEN
.L_m1_z:
    decsz R_TX_LEN, f
    jmp .L_m1_z
.L_m1_shift:
    rcr R_BIT_MASK, f
    rcr R_DELAY_CNT, f
    decsz R_TX_BIT_CNT, f
    jmp .L_m1_loop

    inc R_DELAY_CNT, f          ; +1 rounding to (p_hi:p_lo)
    jnz .L_r_nz
    inc R_BIT_MASK, f
.L_r_nz:
    rcr R_BIT_MASK, f
    rcr R_DELAY_CNT, a
    btsc R_CRC_LO, 0            ; Skip xorl 0x80 when H is even; toggle bit 7 when H is odd
    xorl 0x80

    sub R_LAST_TMR0, a          ; Signed residual e = R_LAST_TMR0 - pred
    mova R_TX_DATA              ; Bit 7 = sign of e
    btsc R_TX_DATA, 7
    jmp .L_e_neg
    jmp .L_e_mag
.L_e_neg:
    xorl 0xFF
    addl 1
.L_e_mag:
    mova R_TX_LEN               ; R_TX_LEN = |e|

    ; Constant-time |e| * K (6-bit gain) -> 16-bit (R_BIT_MASK : R_DELAY_CNT) before commit gate
    ; so FDT stays invariant regardless of K or |e|.
    clr R_BIT_MASK
    clr R_DELAY_CNT
    mov R_CRC_HI, a
    mova R_CRC_SCR
    bc SFR_STATUS_REG, BIT_C
    rcl R_CRC_SCR, f
    bc SFR_STATUS_REG, BIT_C
    rcl R_CRC_SCR, f
    movl 6
    mova R_TX_BIT_CNT
.L_m2_loop:
    bc SFR_STATUS_REG, BIT_C
    rcl R_DELAY_CNT, f
    rcl R_BIT_MASK, f
    rcl R_CRC_SCR, f
    jc .L_m2_one
    nop
    nop
    nop
    jmp .L_m2_next
.L_m2_one:
    mov R_TX_LEN, a
    add R_DELAY_CNT, f
    btsc SFR_STATUS_REG, BIT_C
    inc R_BIT_MASK, f
.L_m2_next:
    decsz R_TX_BIT_CNT, f
    jmp .L_m2_loop

    ; Commit gate: require |e| <= 119 (~ +-3.3% on WUPA/REQA) and |e| >= min_abs_e
    movl 120
    sub R_TX_LEN, a
    jnc .L_fll_skip             ; |e| >= 120 -> reject outlier
    mov R_TX_PARITY, a
    sub R_TX_LEN, a
    jc .L_fll_skip              ; |e| < min_abs_e -> preserve fine lock

    btsc R_TX_DATA, 7
    jmp .L_fll_sub

    ; Positive: (R_BIT_INT:R_BIT_FRAC) += delta, clamp <= (32, 0) [468.0 cy = +3.29%]
    mov R_DELAY_CNT, a
    add R_BIT_FRAC, f
    mov R_BIT_MASK, a
    btsc SFR_STATUS_REG, BIT_C
    addl 1
    add R_BIT_INT, f
    movl 32
    sub R_BIT_INT, a
    jc .L_fll_ret               ; C=1 (borrow): R_BIT_INT < 32 -> within range
    movl 32
    mova R_BIT_INT
    clr R_BIT_FRAC
    jmp .L_fll_ret

.L_fll_sub:
    ; Negative: (R_BIT_INT:R_BIT_FRAC) -= delta, clamp >= (0, 0) [436.0 cy = -3.77%]
    mov R_DELAY_CNT, a
    sub R_BIT_FRAC, f
    mov R_BIT_MASK, a
    btsc SFR_STATUS_REG, BIT_C
    addl 1
    sub R_BIT_INT, f
    jnc .L_fll_ret              ; C=0 (no borrow): R_BIT_INT >= 0 -> within range
    clr R_BIT_INT
    clr R_BIT_FRAC
.L_fll_ret:
    bc SFR_STATUS_REG, BIT_C        ; C=0 signals commit
    ret
.L_fll_skip:                    ; Balance add/sub path so FDT stays aligned on skip
    movl 4
    mova R_DELAY_CNT
.L_fll_sp:
    decsz R_DELAY_CNT, f
    jmp .L_fll_sp
    bs SFR_STATUS_REG, BIT_C        ; C=1 signals rejected / skipped
    ret

; =============================================================================
; CRC-16 (ITU-V.41, PRESET 0x6363)
; =============================================================================
crc_init:
    movl 0x63
    mova R_CRC_LO
    mova R_CRC_HI
    ret

crc_update:
    ; On entry: A = input byte.
    ; Algorithm (CRC-16/ISO-14443-3 variant, seed 0x6363):
    ;   ch     = (byte ^ crc_lo) ^ ((byte ^ crc_lo) << 4)  [mod 256]
    ;   new_lo = crc_hi ^ (ch << 3) ^ (ch >> 4)
    ;   new_hi = ch ^ (ch >> 5)
    xor R_CRC_LO, a
    mova R_CRC_CH
    swap R_CRC_CH, a
    andl 0xF0
    xor R_CRC_CH, f

    mov R_CRC_CH, a
    mova R_CRC_SCR
    bc SFR_STATUS_REG, BIT_C
    rcl R_CRC_SCR, f
    bc SFR_STATUS_REG, BIT_C
    rcl R_CRC_SCR, f
    bc SFR_STATUS_REG, BIT_C
    rcl R_CRC_SCR, f

    swap R_CRC_CH, a
    andl 0x0F
    xor R_CRC_SCR, a
    xor R_CRC_HI, a
    mova R_CRC_LO

    swap R_CRC_CH, a
    mova R_CRC_SCR
    bc SFR_STATUS_REG, BIT_C
    rcr R_CRC_SCR, f
    mov R_CRC_SCR, a
    andl 0x07
    xor R_CRC_CH, a
    mova R_CRC_HI
    ret

; =============================================================================
; CALIBRATED DELAYS (48 MHz System Clock)
; =============================================================================
delay_3n:                       ; Entry A = N. Total w/ call delay_3n = 3*N + 4 cy
    mova R_DELAY_CNT
.L_d3n:
    decsz R_DELAY_CNT, f
    jmp .L_d3n
    ret

; HSI-calibrated FDT delay anchored to the rising edge (t_END) of the last PCD pause
; per ISO/IEC 14443-3 Section 6.2.1.1 (invariant to pause width W in [1.5, 3.5] us).
; Runs 9 calibrated pauses (auto-tracks HSI drift across 86.4 us), then A fine 4-cy
; trim iterations. Entry: A = trim_iters (1..255).
delay_fdt_cal:
    mova R_TX_LEN
    clr R_TX_ACC
    movl 9
    mova R_TX_DATA
.L_fdc_cal:
    movl 54
    call tx_cal_pause
    decsz R_TX_DATA, f
    jmp .L_fdc_cal
    mov R_TX_LEN, a
    mova R_DELAY_CNT
.L_fdc_trim:
    nop
    decsz R_DELAY_CNT, f
    jmp .L_fdc_trim
    ret

; =============================================================================
; CODE SIZE GUARD (Host populates NFC tag storage & tables at word 0x0400)
; =============================================================================
#assert $ <= 0x0400
