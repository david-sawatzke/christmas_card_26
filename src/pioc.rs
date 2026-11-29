//! PIOC (eMCU) Driver for CH32X035
//!
//! # Hardware Mapping:
//! - **IO0 (PC18)**: PIOC IO0 pin, configured as floating input receiving PA1 (CMP1 output)
//!   for RX envelope detection.
//! - **IO1 (PC19)**: PIOC IO1 pin in AF output mode, shared with CMP1 non-inverting positive
//!   input (antenna "SIG" line). PIOC firmware emulates open-drain 847.5 kHz load modulation
//!   during TX by preloading `OUT1 = 0` and toggling `DIR1`.
//! - **PA1**: CMP1 analog comparator output, routed externally on the PCB to PC18.
//! - **PC3**: CMP1 inverting negative input ("REF" line, reference voltage level).
//!
//! Note on Timer0: The PIOC hardware Timer0 output signal is hardwired only to IO0 (PC18).
//! Because load modulation must occur on IO1 (PC19), the 847.5 kHz subcarrier is bit-banged
//! directly by PIOC software instructions on IO1 rather than driven by Timer0.
//!
//! # Memory Map:
//! - Total RAM: 20 KB. User CPU RAM: `0x20000000..0x20003FFF` (16 KB).
//! - PIOC Shared Program/Data SRAM: `0x20004000..0x20004FFF` (4 KB).
//! - Tag block storage begins at eMCU word `0x0400` (byte offset `0x0800` from `PIOC_SRAM_BASE`).

use ch32_hal::pac;
use ch32_hal::pac::pioc::Pioc as PiocPeriph;
use core::ptr;

/// Base address of PIOC shared SRAM (top 4 KB of 20 KB total RAM)
pub const PIOC_SRAM_BASE: usize = 0x20004000;
/// Size of PIOC program / data SRAM
pub const PIOC_SRAM_SIZE: usize = 4096;

/// Byte offset of NFC tag storage within PIOC SRAM (Word 0x0400 in eMCU ROM)
pub const NFC_TAG_STORAGE_OFFSET: usize = 0x0800;
/// Total size of NFC tag block storage in bytes (32 blocks of 4 bytes)
pub const NFC_TAG_STORAGE_SIZE: usize = 128;
/// Trailing zero pad after tag storage for 16-byte READ bursts on blocks 29..31
pub const NFC_TAG_PAD_SIZE: usize = 12;
/// Byte offset of precomputed READ(0..31) CRC-16 table (`Word 0x0450 + block` = [CRC_LO, CRC_HI])
pub const NFC_READ_CRC_OFFSET: usize = 0x08A0;
/// Byte offset of prebuilt ATQA / CL1 / CL2 reply frames (`Word 0x0470..0x047A`)
pub const NFC_REPLY_TABLE_OFFSET: usize = 0x08E0;

/// Mailbox register indices in DATA_REG array (0x20 + index)
/// Set up during smartphone WRITE command (BUF_BASE = DATA_REG16 = 0x30):
///   BUF_BASE + 0 (DATA_REG16 / 0x30): Command (0xA2)
///   BUF_BASE + 1 (DATA_REG17 / 0x31): Block number
///   BUF_BASE + 2 (DATA_REG18 / 0x32): Data byte 0
///   BUF_BASE + 3 (DATA_REG19 / 0x33): Data byte 1
///   BUF_BASE + 4 (DATA_REG20 / 0x34): Data byte 2
///   BUF_BASE + 5 (DATA_REG21 / 0x35): Data byte 3
pub const MAILBOX_BLOCK_REG: usize = 17;
pub const MAILBOX_DATA0_REG: usize = 18;
pub const MAILBOX_DATA1_REG: usize = 19;
pub const MAILBOX_DATA2_REG: usize = 20;
pub const MAILBOX_DATA3_REG: usize = 21;

/// Telemetry & FLL diagnostic register indices in `DATA_REG` array
pub const DIAG_PAUSE_W_REG: usize = 15;
pub const DIAG_BIT_FRAC_REG: usize = 26;
pub const DIAG_BIT_INT_REG: usize = 27;
pub const DIAG_BOOT_CNT_REG: usize = 28;
pub const DIAG_TX_CNT_REG: usize = 29;
pub const DIAG_RX_DONE_REG: usize = 30;
pub const DIAG_LAST_CMD_REG: usize = 31;

/// Snapshot of PIOC diagnostic counters and 1X-Timer0 FLL state.
#[derive(Debug, Clone, Copy)]
pub struct PiocStats {
    pub boot_cnt: u8,
    pub rx_done_cnt: u8,
    pub tx_cnt: u8,
    pub last_cmd: u8,
    pub sys_cfg: u8,
    pub fll_coarse_locked: bool,
    pub fll_fine_locked: bool,
    pub bit_int: u8,
    pub bit_frac: u8,
    pub pause_w: u8,
}

impl PiocStats {
    /// Fractional part of `436 + bit_int + bit_frac/256` rounded to thousandths (`0..=996`).
    pub const fn bit_period_milli(&self) -> u32 {
        ((self.bit_frac as u32) * 1000 + 128) >> 8
    }
}

/// Embedded PIOC NFC firmware binary (built from `nfc.asm`)
pub const NFC_FIRMWARE: &[u8] = include_bytes!("../pioc/nfc.bin");

const _: () = assert!(
    NFC_FIRMWARE.len() <= NFC_TAG_STORAGE_OFFSET,
    "PIOC firmware binary overlaps NFC tag storage (0x0800)"
);

pub struct Pioc {
    pub periph: PiocPeriph,
}

impl Pioc {
    /// Create a new Pioc driver instance wrapping the PAC peripheral.
    pub const fn new(periph: PiocPeriph) -> Self {
        Self { periph }
    }

    /// Load the default embedded NFC firmware into PIOC SRAM.
    pub fn load_program(&self) {
        self.load_firmware(NFC_FIRMWARE);
    }

    /// Load custom firmware bytes into PIOC SRAM.
    /// The PIOC must be halted/reset before or during loading.
    pub fn load_firmware(&self, firmware: &[u8]) {
        assert!(
            firmware.len() <= PIOC_SRAM_SIZE,
            "Firmware exceeds PIOC SRAM"
        );

        // Hold reset and pause clock gate while writing shared SRAM
        self.reset();
        self.write_sram_unchecked(0, firmware);
    }

    /// Configure GPIO pins for PIOC NFC emulation:
    /// - PC18: PIOC IO0 floating input (receives PA1 CMP1 envelope output)
    /// - PC19: PIOC IO1 AF output 50 MHz (CMP1 SIG antenna; PIOC toggles DIR1 with OUT1=0)
    /// - PA1:  CMP1 output (AF push-pull output routed externally to PC18 on PCB)
    /// - PC3:  CMP1 negative terminal (analog input, REF voltage)
    pub fn configure_pins(&self) {
        // Enable GPIOA, GPIOC, and AFIO clocks in RCC_APB2PCENR
        pac::RCC.apb2pcenr().modify(|w| {
            w.set_iopaen(true);
            w.set_iopcen(true);
            w.set_afioen(true);
        });

        // 1. Configure PA1 as Alternate Function Output Push-Pull (50MHz)
        // Offset 1 in CFGLR: bits [7:4]
        pac::GPIOA.cfglr().modify(|w| {
            w.set_mode(1, pac::gpio::vals::Mode::OUTPUT_50MHZ);
            w.set_cnf(1, pac::gpio::vals::Cnf::PULL_IN__AF_PUSH_PULL_OUT);
        });

        // 2. Configure PC3 as Analog Input (CMP1 REF)
        // Offset 3 in CFGLR: bits [15:12]
        pac::GPIOC.cfglr().modify(|w| {
            w.set_mode(3, pac::gpio::vals::Mode::INPUT);
            w.set_cnf(3, pac::gpio::vals::Cnf::ANALOG_IN__PUSH_PULL_OUT);
        });

        // 3. Configure PC18 (IO0) and PC19 (IO1) in GPIOC_CFGXR (pins 16..23)
        // PC18: index 2 (18-16), floating input (receives PA1 comparator output)
        // PC19: index 3 (19-16), AF output 50MHz (hardware requires AF mode for PIOC pin control;
        //       emulated open-drain via DIR1 with OUT1=0 in PIOC firmware)
        pac::GPIOC.cfgxr().modify(|w| {
            // PC18: Input mode, floating
            w.set_mode(2, pac::gpio::vals::Mode::INPUT);
            w.set_cnf(2, pac::gpio::vals::Cnf::FLOATING_IN__OPEN_DRAIN_OUT);

            // PC19: 50MHz Alternate Function output (PIOC drives DIR1 with OUT1=0)
            w.set_mode(3, pac::gpio::vals::Mode::OUTPUT_50MHZ);
            w.set_cnf(3, pac::gpio::vals::Cnf::PULL_IN__AF_PUSH_PULL_OUT);
        });
    }

    /// Configure built-in CMP1 analog comparator for NFC envelope detection.
    ///
    /// - Positive input: PC19 (`PSEL1 = 0`)
    /// - Negative input: PC3 (`NSEL1 = 0`)
    /// - Output: PA1 (`MODE1 = 1`)
    /// - Unlock keys: `0x45670123`, `0xCDEF89AB` written to `CMP_KEY` register.
    pub fn configure_cmp(&self) {
        // Unlock CMP registers
        pac::OPA
            .cmp_key()
            .write_value(pac::opa::regs::CmpKey(0x45670123));
        pac::OPA
            .cmp_key()
            .write_value(pac::opa::regs::CmpKey(0xCDEF89AB));

        // Configure CMP1 via CTLR2:
        // EN1 (bit 0): 1 = enable
        // MODE1 (bit 1): 1 = output to PA1
        // NSEL1 (bit 2): 0 = PC3
        // PSEL1 (bit 3): 0 = PC19
        // HYEN1 (bit 4): 0 = low-latency transitions
        pac::OPA.ctlr2().modify(|w| {
            w.set_en1(true);
            w.set_mode1(true); // Output to PA1
            w.set_nsel1(false); // Negative input is PC3
            w.set_psel1(false); // Positive input is PC19
            w.set_hyen1(false); // Low latency envelope transitions
            w.set_cmp_lock(false);
        });
    }

    /// Start the PIOC eMCU:
    /// - Releases hardware reset (`RESET = 0`)
    /// - Enables eMCU clock gate (`CLK_GATE = 1`)
    /// - Assigns IO0 (PC18) pin control to the PIOC (`IO_EN0 = 1`) for comparator sampling
    /// - Assigns IO1 (PC19) pin control to the PIOC (`IO_EN1 = 1`) for load modulation
    pub fn start_pioc(&self) {
        self.periph.sys_cfg().modify(|w| {
            w.set_mst_reset(false);
            w.set_mst_clk_gate(true);
            w.set_mst_io_en0(true); // PIOC samples comparator on IO0 (PC18)
            w.set_mst_io_en1(true); // PIOC drives load modulation on IO1 (PC19)
        });
    }

    /// Pause the PIOC core clock (safely access shared SRAM from the host).
    pub fn pause(&self) {
        self.periph.sys_cfg().modify(|w| w.set_mst_clk_gate(false));
    }

    /// Resume the PIOC core clock.
    pub fn resume(&self) {
        self.periph.sys_cfg().modify(|w| w.set_mst_clk_gate(true));
    }

    /// Pause the PIOC core clock inside a critical section, run `f`, and restore the clock state.
    /// Prevents the PIOC ISR from preempting a host SRAM access and resuming the clock early.
    pub fn with_paused<R>(&self, f: impl FnOnce() -> R) -> R {
        critical_section::with(|_| {
            let was_running = self.periph.sys_cfg().read().mst_clk_gate();
            if was_running {
                self.pause();
            }
            let res = f();
            if was_running {
                self.resume();
            }
            res
        })
    }

    /// Assert hardware reset on the PIOC core.
    pub fn reset(&self) {
        self.periph.sys_cfg().modify(|w| {
            w.set_mst_reset(true);
            w.set_mst_clk_gate(false);
        });
    }

    /// Check if the PIOC has raised an interrupt request to the host (`SB_INT_REQ`).
    pub fn has_interrupt(&self) -> bool {
        self.periph.sys_cfg().read().int_req()
    }

    /// Clear the PIOC interrupt request flag by performing a dummy write to `SFR_CTRL_RD`.
    pub fn clear_interrupt(&self) {
        self.periph.ctrl_rd().write_value(0x00);
    }

    /// Read data written to the mailbox by the PIOC during an NFC WRITE block command.
    /// Returns `(block_num, [d0, d1, d2, d3])`.
    pub fn read_mailbox_write(&self) -> (u8, [u8; 4]) {
        let block = self.periph.data_reg(MAILBOX_BLOCK_REG).read();
        let data = [
            self.periph.data_reg(MAILBOX_DATA0_REG).read(),
            self.periph.data_reg(MAILBOX_DATA1_REG).read(),
            self.periph.data_reg(MAILBOX_DATA2_REG).read(),
            self.periph.data_reg(MAILBOX_DATA3_REG).read(),
        ];
        (block, data)
    }

    /// Read PIOC diagnostic counters and current 1X-Timer0 FLL state.
    pub fn read_stats(&self) -> PiocStats {
        let tmr0_ctrl = self.periph.tmr0_ctrl().read().0;
        PiocStats {
            boot_cnt: self.periph.data_reg(DIAG_BOOT_CNT_REG).read(),
            rx_done_cnt: self.periph.data_reg(DIAG_RX_DONE_REG).read(),
            tx_cnt: self.periph.data_reg(DIAG_TX_CNT_REG).read(),
            last_cmd: self.periph.data_reg(DIAG_LAST_CMD_REG).read(),
            sys_cfg: self.periph.sys_cfg().read().0,
            fll_coarse_locked: ((tmr0_ctrl >> 4) & 1) != 0,
            fll_fine_locked: ((tmr0_ctrl >> 5) & 1) != 0,
            bit_int: self.periph.data_reg(DIAG_BIT_INT_REG).read(),
            bit_frac: self.periph.data_reg(DIAG_BIT_FRAC_REG).read(),
            pause_w: self.periph.data_reg(DIAG_PAUSE_W_REG).read(),
        }
    }

    /// Read `dest.len()` bytes from PIOC shared SRAM starting at byte `offset`.
    /// Caller must ensure the PIOC clock gate is disabled (e.g. via `reset()` or `with_paused()`).
    pub(crate) fn read_sram_unchecked(&self, offset: usize, dest: &mut [u8]) {
        debug_assert!(offset + dest.len() <= PIOC_SRAM_SIZE);
        let base = (PIOC_SRAM_BASE + offset) as *const u8;
        for (i, b) in dest.iter_mut().enumerate() {
            unsafe {
                *b = ptr::read_volatile(base.add(i));
            }
        }
    }

    /// Write `data` into PIOC shared SRAM starting at byte `offset`.
    /// Caller must ensure the PIOC clock gate is disabled (e.g. via `reset()` or `with_paused()`).
    pub(crate) fn write_sram_unchecked(&self, offset: usize, data: &[u8]) {
        debug_assert!(offset + data.len() <= PIOC_SRAM_SIZE);
        let base = (PIOC_SRAM_BASE + offset) as *mut u8;
        for (i, &b) in data.iter().enumerate() {
            unsafe {
                ptr::write_volatile(base.add(i), b);
            }
        }
    }

    /// Zero `len` bytes of PIOC shared SRAM starting at byte `offset`.
    /// Caller must ensure the PIOC clock gate is disabled (e.g. via `reset()` or `with_paused()`).
    pub(crate) fn zero_sram_unchecked(&self, offset: usize, len: usize) {
        debug_assert!(offset + len <= PIOC_SRAM_SIZE);
        let base = (PIOC_SRAM_BASE + offset) as *mut u8;
        for i in 0..len {
            unsafe {
                ptr::write_volatile(base.add(i), 0x00);
            }
        }
    }

    /// Read a 4-byte block directly from the NFC tag storage area in PIOC SRAM.
    pub fn read_tag_block(&self, block: u8, dest: &mut [u8; 4]) {
        let offset = (block as usize) * 4;
        if offset + 4 > NFC_TAG_STORAGE_SIZE {
            return;
        }

        self.with_paused(|| self.read_sram_unchecked(NFC_TAG_STORAGE_OFFSET + offset, dest));
    }
}
