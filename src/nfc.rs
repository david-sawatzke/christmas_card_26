//! NFC Tag Type 2 Emulation Module for CH32X035
//!
//! Handles NFC Forum Type 2 Tag memory layout, NDEF record framing,
//! UID management, and host-side event handling for PIOC interrupts.

use crate::pioc::{
    NFC_READ_CRC_OFFSET, NFC_REPLY_TABLE_OFFSET, NFC_TAG_PAD_SIZE, NFC_TAG_STORAGE_OFFSET,
    NFC_TAG_STORAGE_SIZE, Pioc,
};
use ch32_hal::pac;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;

/// Queue delivering NFC write events from the PIOC IRQ handler to async tasks.
pub static NFC_WRITE_EVENTS: Channel<CriticalSectionRawMutex, NfcEvent, 8> = Channel::new();

/// Default 7-byte UID for the emulated tag
pub const DEFAULT_UID: [u8; 7] = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77];

/// ISO 14443-A Cascade Tag
pub const CASCADE_TAG: u8 = 0x88;

/// Standard Capability Container (CC) for NFC Type 2 Tag:
/// - Byte 0: Magic byte (0xE1 = NFC Forum)
/// - Byte 1: Version (0x10 = Version 1.0)
/// - Byte 2: Tag size (0x0E = 112 bytes available for user data, Blocks 4..31 = 14 * 8 bytes)
/// - Byte 3: Read/Write access (0x00 = Read & Write allowed)
pub const DEFAULT_CAPABILITY_CONTAINER: [u8; 4] = [0xE1, 0x10, 0x0E, 0x00];

/// NDEF TLV Types
pub const TLV_NDEF_MESSAGE: u8 = 0x03;
pub const TLV_TERMINATOR: u8 = 0xFE;

/// ISO 14443-A CRC-16 (ITU-V.41, preset 0x6363, reflected poly 0x8408).
pub fn crc14443a(data: &[u8]) -> [u8; 2] {
    let mut crc: u16 = 0x6363;
    for &b in data {
        crc ^= b as u16;
        for _ in 0..8 {
            if (crc & 1) != 0 {
                crc = (crc >> 1) ^ 0x8408;
            } else {
                crc >>= 1;
            }
        }
    }
    [(crc & 0xFF) as u8, (crc >> 8) as u8]
}

/// Recompute precomputed READ(b) CRC-16 entries in PIOC SRAM for `first_block..=last_block`.
/// Caller must keep PIOC paused.
fn update_read_crcs_unchecked(pioc: &Pioc, first_block: u8, last_block: u8) {
    let mut window = [0u8; 16];
    let end = last_block.min(31);
    for b in first_block..=end {
        let addr = (b as usize) * 4;
        pioc.read_sram_unchecked(NFC_TAG_STORAGE_OFFSET + addr, &mut window);
        let crc = crc14443a(&window);
        pioc.write_sram_unchecked(NFC_READ_CRC_OFFSET + (b as usize) * 2, &crc);
    }
}

/// Compute ISO 14443-3A Cascade Level 1 and 2 UID block check bytes (`BCC0`, `BCC1`).
fn uid_bcc(uid: &[u8; 7]) -> (u8, u8) {
    (
        CASCADE_TAG ^ uid[0] ^ uid[1] ^ uid[2],
        uid[3] ^ uid[4] ^ uid[5] ^ uid[6],
    )
}

/// Write a 4-byte user block (`4..=31`) into PIOC SRAM and refresh affected `READ` CRCs.
/// Caller must keep PIOC paused. Returns `false` if `block` is read-only or out of bounds.
fn write_user_block_unchecked(pioc: &Pioc, block: u8, data: &[u8; 4]) -> bool {
    let offset = (block as usize) * 4;
    if block < 4 || offset + 4 > NFC_TAG_STORAGE_SIZE {
        return false;
    }
    pioc.write_sram_unchecked(NFC_TAG_STORAGE_OFFSET + offset, data);
    update_read_crcs_unchecked(pioc, block.saturating_sub(3), block);
    true
}

/// Write prebuilt ATQA / CL1 / CL2 reply frames to PIOC SRAM (`Word 0x0470..0x047A`).
/// Caller must keep PIOC paused.
fn write_reply_table_unchecked(pioc: &Pioc, uid: &[u8; 7]) {
    let (bcc0, bcc1) = uid_bcc(uid);
    let cl1_sak_crc = crc14443a(&[0x04]);
    let cl2_sak_crc = crc14443a(&[0x00]);
    let table: [u8; 22] = [
        0x44, 0x00,                                     // 0x0470: ATQA
        CASCADE_TAG, uid[0], uid[1], uid[2], bcc0, 0,   // 0x0471..0x0473: CL1_ANTI (5B + pad)
        0x04, cl1_sak_crc[0], cl1_sak_crc[1], 0,        // 0x0474..0x0475: CL1_SAK (3B + pad)
        uid[3], uid[4], uid[5], uid[6], bcc1, 0,        // 0x0476..0x0478: CL2_ANTI (5B + pad)
        0x00, cl2_sak_crc[0], cl2_sak_crc[1], 0,        // 0x0479..0x047A: CL2_SAK (3B + pad)
    ];
    pioc.write_sram_unchecked(NFC_REPLY_TABLE_OFFSET, &table);
}

/// Process a pending PIOC `SB_INT_REQ` write mailbox event, updating shared SRAM storage.
fn service_write_interrupt(pioc: &Pioc) -> Option<NfcEvent> {
    critical_section::with(|_| {
        if !pioc.has_interrupt() {
            return None;
        }

        let ((block, data), written) = pioc.with_paused(|| {
            let (block, data) = pioc.read_mailbox_write();
            let written = write_user_block_unchecked(pioc, block, &data);
            ((block, data), written)
        });

        pioc.clear_interrupt();

        written.then_some(NfcEvent::BlockWritten { block, data })
    })
}

/// Service the PIOC hardware interrupt and forward any `WRITE` event to [`NFC_WRITE_EVENTS`].
pub fn handle_pioc_interrupt() {
    let pioc = Pioc::new(pac::PIOC);
    if let Some(event) = service_write_interrupt(&pioc) {
        let _ = NFC_WRITE_EVENTS.try_send(event);
    }
}

/// Supported NDEF record payloads for Type 2 Tag initialization and updates.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NdefRecord<'a> {
    /// Well-Known URI record (auto-abbreviates `https://` and `http://`).
    Uri(&'a str),
    /// Well-Known UTF-8 English (`"en"`) Text record.
    Text(&'a str),
}

/// Event emitted when a reader/smartphone writes data to the tag
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NfcEvent {
    /// Smartphone wrote 4 bytes to the specified block number
    BlockWritten { block: u8, data: [u8; 4] },
}

/// NFC Tag Manager
pub struct NfcTag<'a> {
    pioc: &'a mut Pioc,
    uid: [u8; 7],
}

impl<'a> NfcTag<'a> {
    /// Create a new NfcTag manager wrapping a reference to the Pioc driver.
    pub fn new(pioc: &'a mut Pioc) -> Self {
        Self {
            pioc,
            uid: DEFAULT_UID,
        }
    }

    /// Full initialization with an NDEF record payload:
    /// - Configures pins, comparator, and loads PIOC firmware while PIOC is held in reset
    /// - Writes the tag storage layout (UID, BCC, CC, and NDEF record) to PIOC SRAM
    /// - Starts the PIOC core
    pub fn init(&mut self, uid: Option<[u8; 7]>, record: NdefRecord<'_>) -> Result<(), ()> {
        if let Some(custom_uid) = uid {
            self.uid = custom_uid;
        }

        self.pioc.configure_pins();
        self.pioc.configure_cmp();
        self.pioc.load_program();
        self.setup_tag_memory(record)?;
        self.pioc.start_pioc();
        Ok(())
    }

    /// Set up the complete 128-byte Type 2 Tag memory layout in PIOC SRAM.
    pub fn setup_tag_memory(&mut self, record: NdefRecord<'_>) -> Result<(), ()> {
        let mut storage = [0u8; NFC_TAG_STORAGE_SIZE];
        let (bcc0, bcc1) = uid_bcc(&self.uid);

        // Block 0: UID0..UID2, BCC0
        storage[0] = self.uid[0];
        storage[1] = self.uid[1];
        storage[2] = self.uid[2];
        storage[3] = bcc0;

        // Block 1: UID3..UID6
        storage[4..8].copy_from_slice(&self.uid[3..7]);

        // Block 2: BCC1, Internal, Lock0, Lock1
        storage[8] = bcc1;
        storage[9] = 0x00; // Internal / Reserved
        storage[10] = 0x00; // Lock 0 (unlocked)
        storage[11] = 0x00; // Lock 1 (unlocked)

        // Block 3: Capability Container
        storage[12..16].copy_from_slice(&DEFAULT_CAPABILITY_CONTAINER);

        // Block 4+: NDEF Record TLV + Terminator TLV
        let payload_len = Self::encode_ndef(record, &mut storage[16..]).ok_or(())?;
        storage[16 + payload_len] = TLV_TERMINATOR;

        // Commit full 128 bytes (+ trailing zero pad) to PIOC SRAM
        self.write_all_storage(&storage);
        Ok(())
    }

    /// Format and update the NDEF payload in PIOC SRAM (zero-padding trailing bytes).
    pub fn set_ndef(&mut self, record: NdefRecord<'_>) -> Result<(), ()> {
        let mut buf = [0u8; NFC_TAG_STORAGE_SIZE - 16];
        let len = Self::encode_ndef(record, &mut buf).ok_or(())?;
        buf[len] = TLV_TERMINATOR;

        self.pioc.with_paused(|| {
            self.pioc
                .write_sram_unchecked(NFC_TAG_STORAGE_OFFSET + 16, &buf);
            update_read_crcs_unchecked(self.pioc, 1, 31);
        });
        Ok(())
    }

    /// Read a 4-byte block from the tag storage.
    pub fn read_block(&self, block: u8, dest: &mut [u8; 4]) {
        self.pioc.read_tag_block(block, dest);
    }

    /// Write a 4-byte user block (blocks 4..31) into tag storage and refresh affected READ CRCs.
    pub fn write_block(&mut self, block: u8, data: &[u8; 4]) {
        self.pioc.with_paused(|| {
            write_user_block_unchecked(self.pioc, block, data);
        });
    }

    /// Helper: write all 128 bytes to tag storage in PIOC SRAM, plus 12 trailing zero bytes
    /// so 16-byte READ bursts on blocks 29..31 do not expose uninitialized SRAM,
    /// then populate the precomputed READ CRC-16 table and ATQA/CL1/CL2 reply frames.
    fn write_all_storage(&self, storage: &[u8; NFC_TAG_STORAGE_SIZE]) {
        self.pioc.with_paused(|| {
            self.pioc
                .write_sram_unchecked(NFC_TAG_STORAGE_OFFSET, storage);
            self.pioc
                .zero_sram_unchecked(NFC_TAG_STORAGE_OFFSET + NFC_TAG_STORAGE_SIZE, NFC_TAG_PAD_SIZE);
            update_read_crcs_unchecked(self.pioc, 0, 31);
            write_reply_table_unchecked(self.pioc, &self.uid);
        });
    }

    fn encode_ndef(record: NdefRecord<'_>, dest: &mut [u8]) -> Option<usize> {
        match record {
            NdefRecord::Text(text) => {
                Self::encode_short_record(b'T', &[2, b'e', b'n'], text.as_bytes(), dest)
            }
            NdefRecord::Uri(uri) => {
                let (prefix_code, stripped_uri) = if let Some(rest) = uri.strip_prefix("https://") {
                    (0x04u8, rest)
                } else if let Some(rest) = uri.strip_prefix("http://") {
                    (0x03u8, rest)
                } else {
                    (0x00u8, uri)
                };
                Self::encode_short_record(b'U', &[prefix_code], stripped_uri.as_bytes(), dest)
            }
        }
    }

    /// Encode a Well-Known Short Record wrapped in an NDEF Message TLV,
    /// reserving at least 1 trailing byte for `TLV_TERMINATOR` (`0xFE`).
    fn encode_short_record(
        record_type: u8,
        payload_prefix: &[u8],
        body: &[u8],
        dest: &mut [u8],
    ) -> Option<usize> {
        let payload_len = payload_prefix.len().checked_add(body.len())?;
        let record_len = 4usize.checked_add(payload_len)?;
        let total_tlv_len = 2usize.checked_add(record_len)?;

        if record_len > u8::MAX as usize || total_tlv_len + 1 > dest.len() {
            return None;
        }

        dest[0] = TLV_NDEF_MESSAGE;
        dest[1] = record_len as u8;
        dest[2] = 0xD1; // MB=1, ME=1, CF=0, SR=1, IL=0, TNF=0x01 (Well-Known)
        dest[3] = 0x01; // Type Length: 1 byte
        dest[4] = payload_len as u8;
        dest[5] = record_type;

        let prefix_end = 6 + payload_prefix.len();
        dest[6..prefix_end].copy_from_slice(payload_prefix);
        dest[prefix_end..total_tlv_len].copy_from_slice(body);

        Some(total_tlv_len)
    }
}
