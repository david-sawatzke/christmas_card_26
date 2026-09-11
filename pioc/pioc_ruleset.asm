#include "CHRISC8B.asm"

; PIOC Core Special Function Register (SFR) Address Definitions
SFR_INDIR_PORT    = 0x00  ; Indirectly addressed data read-write port
SFR_INDIR_PORT2   = 0x01  ; Indirectly addressed 2 data read-write port (auto-increment)
SFR_PRG_COUNT     = 0x02  ; Low byte of program counter PC
SFR_STATUS_REG    = 0x03  ; Status register
SFR_INDIR_ADDR    = 0x04  ; Indirectly addressed address register (used by BP1F/BG1F)
SFR_TMR0_COUNT    = 0x05  ; Count register of timer 0
SFR_TIMER_CTRL    = 0x06  ; Control register of timer
SFR_TMR0_INIT     = 0x07  ; Initial value register of timer 0
SFR_BIT_CYCLE     = 0x08  ; Coded bit period register
SFR_INDIR_ADDR2   = 0x09  ; Address register of indirect addressing 2
SFR_PORT_DIR      = 0x0A  ; Port direction setting register
SFR_PORT_IO       = 0x0B  ; Port input output register
SFR_BIT_CONFIG    = 0x0C  ; Coded bit configuration register
SFR_SYS_CFG       = 0x1C  ; System configuration register
SFR_CTRL_RD       = 0x1D  ; eMCU read-write and host read-only register
SFR_CTRL_WR       = 0x1E  ; Host reads and writes and eMCU read-only register
SFR_DATA_EXCH     = 0x1F  ; Data exchange register (used by BP2F/BG2F)

; General Purpose Data Registers (0 to 31) [Address Range: 0x20 - 0x3F]
SFR_DATA_REG0     = 0x20
SFR_DATA_REG1     = 0x21
SFR_DATA_REG2     = 0x22
SFR_DATA_REG3     = 0x23
SFR_DATA_REG4     = 0x24
SFR_DATA_REG5     = 0x25
SFR_DATA_REG6     = 0x26
SFR_DATA_REG7     = 0x27
SFR_DATA_REG8     = 0x28
SFR_DATA_REG9     = 0x29
SFR_DATA_REG10    = 0x2A
SFR_DATA_REG11    = 0x2B
SFR_DATA_REG12    = 0x2C
SFR_DATA_REG13    = 0x2D
SFR_DATA_REG14    = 0x2E
SFR_DATA_REG15    = 0x2F
SFR_DATA_REG16    = 0x30
SFR_DATA_REG17    = 0x31
SFR_DATA_REG18    = 0x32
SFR_DATA_REG19    = 0x33
SFR_DATA_REG20    = 0x34
SFR_DATA_REG21    = 0x35
SFR_DATA_REG22    = 0x36
SFR_DATA_REG23    = 0x37
SFR_DATA_REG24    = 0x38
SFR_DATA_REG25    = 0x39
SFR_DATA_REG26    = 0x3A
SFR_DATA_REG27    = 0x3B
SFR_DATA_REG28    = 0x3C
SFR_DATA_REG29    = 0x3D
SFR_DATA_REG30    = 0x3E
SFR_DATA_REG31    = 0x3F

; =============================================================================
; Configuration Register Bitmask Definitions
; =============================================================================
; Status Register Bits (SFR_STATUS_REG)
SB_STACK_USED     = 1 << 5
SB_EN_TOUT_RST    = 1 << 4
SB_GP_BIT_Y       = 1 << 3
SB_FLAG_Z         = 1 << 2
SB_GP_BIT_X       = 1 << 1
SB_FLAG_C         = 1 << 0

; Port Direction Register Bits (SFR_PORT_DIR)
SB_PORT_MOD3      = 1 << 7
SB_PORT_MOD2      = 1 << 6
SB_PORT_MOD1      = 1 << 5
SB_PORT_MOD0      = 1 << 4
SB_PORT_PU1       = 1 << 3
SB_PORT_PU0       = 1 << 2
SB_PORT_DIR1      = 1 << 1
SB_PORT_DIR0      = 1 << 0

; Port Input/Output Register Bits (SFR_PORT_IO)
SB_PORT_IN_XOR    = 1 << 7
SB_BIT_RX_I0      = 1 << 6
SB_PORT_IN1       = 1 << 5
SB_PORT_IN0       = 1 << 4
SB_PORT_XOR1      = 1 << 3
SB_PORT_XOR0      = 1 << 2
SB_PORT_OUT1      = 1 << 1
SB_PORT_OUT0      = 1 << 0

; Timer Control Register Bits (SFR_TIMER_CTRL)
SB_EN_LEVEL1      = 1 << 7
SB_EN_LEVEL0      = 1 << 6
SB_TMR0_ENABLE    = 1 << 5
SB_TMR0_OUT_EN    = 1 << 4
SB_TMR0_MODE      = 1 << 3

; System Configuration Register Bits (SFR_SYS_CFG)
SB_INT_REQ        = 1 << 7
SB_DATA_SW_MR     = 1 << 6
SB_DATA_MW_SR     = 1 << 5
SB_MST_CFG_B4     = 1 << 4
SB_MST_IO_EN1     = 1 << 3
SB_MST_IO_EN0     = 1 << 2
SB_MST_RESET      = 1 << 1
SB_MST_CLK_GATE   = 1 << 0

; Coded Bit Configuration Register Bits (SFR_BIT_CONFIG)
SB_BIT_TX_EN      = 1 << 7
SB_BIT_CODE_MOD   = 1 << 6
SB_PORT_IN_EDGE   = 1 << 5
SB_BIT_CYC_TAIL   = 1 << 4

; WAITB event sources (not complete)
;;  TODO I'm unsure about the exact bit mapping, this is a guess
WB_PORT_I0_FALL   = 2
WB_PORT_I0_RISE   = 3
