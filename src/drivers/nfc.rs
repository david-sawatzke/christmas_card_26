//! NFC Tag Type 2 Emulation Module for CH32X035
//!
//! Handles NFC Forum Type 2 Tag memory layout, NDEF record framing,
//! UID management, and host-side event handling for PIOC interrupts.

use super::pioc::{
    NFC_READ_CRC_OFFSET, NFC_REPLY_TABLE_OFFSET, NFC_TAG_PAD_SIZE, NFC_TAG_STORAGE_OFFSET,
    NFC_TAG_STORAGE_SIZE, PIOC_SRAM_SIZE, Pioc,
};
use crate::util::sync::Signal;
use ch32_hal::pac;
use core::cell::RefCell;
use critical_section::Mutex;
use embassy_futures::select::select;
use embassy_time::{Duration, Instant, Timer};

const WRITE_DEBOUNCE: Duration = Duration::from_millis(60);

const BLOCK_SIZE: usize = 4;
const TOTAL_BLOCK_COUNT: usize = NFC_TAG_STORAGE_SIZE / BLOCK_SIZE;
const USER_START_BLOCK: u8 = 4;
const USER_STORAGE_OFFSET: usize = (USER_START_BLOCK as usize) * BLOCK_SIZE;
const USER_STORAGE_SIZE: usize = NFC_TAG_STORAGE_SIZE - USER_STORAGE_OFFSET;
const USER_BLOCK_COUNT: usize = USER_STORAGE_SIZE / BLOCK_SIZE;

const DEFAULT_UID: [u8; 7] = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77];
const CASCADE_TAG: u8 = 0x88;

/// Standard Capability Container (CC) for NFC Type 2 Tag:
/// - Byte 0: Magic byte (0xE1 = NFC Forum)
/// - Byte 1: Version (0x10 = Version 1.0)
/// - Byte 2: Tag size (0x0E = 112 bytes available for user data, Blocks 4..31 = 14 * 8 bytes)
/// - Byte 3: Read/Write access (0x00 = Read & Write allowed)
const DEFAULT_CAPABILITY_CONTAINER: [u8; 4] = [0xE1, 0x10, 0x0E, 0x00];

const TLV_NULL: u8 = 0x00;
const TLV_NDEF_MESSAGE: u8 = 0x03;
const TLV_TERMINATOR: u8 = 0xFE;

const NDEF_FLAG_MB: u8 = 0x80;
const NDEF_FLAG_ME: u8 = 0x40;
const NDEF_FLAG_CF: u8 = 0x20;
const NDEF_FLAG_SR: u8 = 0x10;
const NDEF_FLAG_IL: u8 = 0x08;
const NDEF_TNF_MASK: u8 = 0x07;
const NDEF_TNF_WELL_KNOWN: u8 = 0x01;

struct IsrWriteState {
    buf: [u8; USER_STORAGE_SIZE],
    written_mask: u32,
    last_write: Option<Instant>,
}

impl IsrWriteState {
    const fn new() -> Self {
        Self {
            buf: [0u8; USER_STORAGE_SIZE],
            written_mask: 0,
            last_write: None,
        }
    }

    fn reset(&mut self) {
        self.written_mask = 0;
        self.last_write = None;
    }

    fn contiguous_bytes(&self) -> &[u8] {
        let blocks = (self.written_mask.trailing_ones() as usize).min(USER_BLOCK_COUNT);
        &self.buf[..blocks * BLOCK_SIZE]
    }

    fn record_block(&mut self, block: u8, data: [u8; BLOCK_SIZE], now: Instant) -> bool {
        let Some(rel_block) = block.checked_sub(USER_START_BLOCK).map(usize::from) else {
            return false;
        };
        if rel_block >= USER_BLOCK_COUNT {
            return false;
        }

        // Pattern A writers clear NDEF TLV length to 0 in Block 4 at the start of a write;
        // reset any stale state even if two transactions arrive within WRITE_DEBOUNCE.
        if rel_block == 0 && data[0] == TLV_NDEF_MESSAGE && data[1] == 0 {
            self.written_mask = 0;
        }

        let offset = rel_block * BLOCK_SIZE;
        self.buf[offset..offset + BLOCK_SIZE].copy_from_slice(&data);
        self.written_mask |= 1u32 << rel_block;
        self.last_write = Some(now);
        true
    }
}

static NFC_WRITE_STATE: Mutex<RefCell<IsrWriteState>> =
    Mutex::new(RefCell::new(IsrWriteState::new()));
static NFC_WRITE_SIGNAL: Signal<()> = Signal::new();

/// Supported NDEF record payloads for Type 2 Tag initialization and updates.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NdefRecord<'a> {
    /// Well-Known URI record
    Uri(&'a str),
    /// Well-Known UTF-8 English (`"en"`) Text record.
    Text(&'a str),
}

/// Service the PIOC hardware interrupt, writing valid user blocks directly into `NFC_WRITE_STATE`
/// without modifying PIOC tag storage, and signal write activity to wake the debounce waiter.
pub fn handle_pioc_interrupt() {
    let pioc = Pioc::new(pac::PIOC);
    critical_section::with(|cs| {
        if !pioc.has_interrupt() {
            return;
        }

        let (block, data) = pioc.read_mailbox_write();
        pioc.clear_interrupt();

        let mut state = NFC_WRITE_STATE.borrow(cs).borrow_mut();
        if state.record_block(block, data, Instant::now()) {
            NFC_WRITE_SIGNAL.signal(());
        }
    });
}

/// ISO 14443-A CRC-16 (ITU-V.41, preset 0x6363, reflected poly 0x8408).
fn crc14443a(data: &[u8]) -> [u8; 2] {
    let mut crc: u16 = 0x6363;
    for &b in data {
        crc ^= b as u16;
        for _ in 0..8 {
            crc = if (crc & 1) != 0 {
                (crc >> 1) ^ 0x8408
            } else {
                crc >> 1
            };
        }
    }
    crc.to_le_bytes()
}

/// Recompute all precomputed `READ(b)` CRC-16 entries in PIOC SRAM.
fn update_read_crcs(sram: &mut [u8; PIOC_SRAM_SIZE]) {
    for b in 0..TOTAL_BLOCK_COUNT {
        let start = NFC_TAG_STORAGE_OFFSET + b * BLOCK_SIZE;
        let crc = crc14443a(&sram[start..start + 16]);
        let dst = NFC_READ_CRC_OFFSET + b * 2;
        sram[dst..dst + 2].copy_from_slice(&crc);
    }
}

/// Compute ISO 14443-3A Cascade Level 1 and 2 UID block check bytes (`BCC0`, `BCC1`).
fn uid_bcc(uid: &[u8; 7]) -> (u8, u8) {
    (
        CASCADE_TAG ^ uid[0] ^ uid[1] ^ uid[2],
        uid[3] ^ uid[4] ^ uid[5] ^ uid[6],
    )
}

/// Write prebuilt ATQA / CL1 / CL2 reply frames to PIOC SRAM (0x0470..0x047A).
fn write_reply_table(sram: &mut [u8; PIOC_SRAM_SIZE], uid: &[u8; 7]) {
    let (bcc0, bcc1) = uid_bcc(uid);
    let cl1_sak_crc = crc14443a(&[0x04]);
    let cl2_sak_crc = crc14443a(&[0x00]);
    let table: [u8; 22] = [
        0x44,
        0x00, // 0x0470: ATQA
        CASCADE_TAG,
        uid[0],
        uid[1],
        uid[2],
        bcc0,
        0, // 0x0471..0x0473: CL1_ANTI (5B + pad)
        0x04,
        cl1_sak_crc[0],
        cl1_sak_crc[1],
        0, // 0x0474..0x0475: CL1_SAK (3B + pad)
        uid[3],
        uid[4],
        uid[5],
        uid[6],
        bcc1,
        0, // 0x0476..0x0478: CL2_ANTI (5B + pad)
        0x00,
        cl2_sak_crc[0],
        cl2_sak_crc[1],
        0, // 0x0479..0x047A: CL2_SAK (3B + pad)
    ];
    sram[NFC_REPLY_TABLE_OFFSET..NFC_REPLY_TABLE_OFFSET + table.len()].copy_from_slice(&table);
}

/// NFC Tag Manager
pub struct NfcTag<'a> {
    pioc: &'a mut Pioc,
}

impl<'a> NfcTag<'a> {
    /// Create a new NfcTag manager wrapping a reference to the Pioc driver.
    pub fn new(pioc: &'a mut Pioc) -> Self {
        Self { pioc }
    }

    /// Full initialization with an NDEF record list:
    /// - Configures pins, comparator, and loads PIOC firmware while PIOC is held in reset
    /// - Writes the tag header, reply table, zero pad, and NDEF payload to PIOC SRAM
    /// - Starts the PIOC core
    pub fn init(&mut self, uid: Option<[u8; 7]>, records: &[NdefRecord<'_>]) -> Result<(), ()> {
        self.pioc.configure_pins();
        self.pioc.configure_cmp();
        self.pioc.load_program();

        let uid = uid.unwrap_or(DEFAULT_UID);
        let (bcc0, bcc1) = uid_bcc(&uid);
        let header = [
            uid[0],
            uid[1],
            uid[2],
            bcc0,
            uid[3],
            uid[4],
            uid[5],
            uid[6],
            bcc1,
            0x00,
            0x00,
            0x00,
            DEFAULT_CAPABILITY_CONTAINER[0],
            DEFAULT_CAPABILITY_CONTAINER[1],
            DEFAULT_CAPABILITY_CONTAINER[2],
            DEFAULT_CAPABILITY_CONTAINER[3],
        ];
        self.pioc.with_sram(|sram| {
            sram[NFC_TAG_STORAGE_OFFSET..NFC_TAG_STORAGE_OFFSET + header.len()]
                .copy_from_slice(&header);
            let pad_start = NFC_TAG_STORAGE_OFFSET + NFC_TAG_STORAGE_SIZE;
            sram[pad_start..pad_start + NFC_TAG_PAD_SIZE].fill(0);
            write_reply_table(sram, &uid);
        });

        self.set_ndef(records)?;
        self.pioc.start_pioc();
        Ok(())
    }

    /// Format and update a multi-record NDEF payload in PIOC SRAM (zero-padding trailing bytes).
    pub fn set_ndef(&mut self, records: &[NdefRecord<'_>]) -> Result<(), ()> {
        let mut buf = [0u8; USER_STORAGE_SIZE];
        encode_ndef_tlv(records, &mut buf)?;

        self.pioc.with_sram(|sram| {
            let user_start = NFC_TAG_STORAGE_OFFSET + USER_STORAGE_OFFSET;
            sram[user_start..user_start + USER_STORAGE_SIZE].copy_from_slice(&buf);
            update_read_crcs(sram);
        });
        Ok(())
    }
}

fn encode_ndef_tlv(records: &[NdefRecord<'_>], dest: &mut [u8]) -> Result<(), ()> {
    if records.is_empty() {
        return Err(());
    }

    let (tlv_hdr, mut out) = dest.split_first_chunk_mut::<2>().ok_or(())?;
    let start_remaining = out.len();

    for (idx, &record) in records.iter().enumerate() {
        let mut flags = NDEF_FLAG_SR | NDEF_TNF_WELL_KNOWN;
        if idx == 0 {
            flags |= NDEF_FLAG_MB;
        }
        if idx + 1 == records.len() {
            flags |= NDEF_FLAG_ME;
        }

        let (rec_type, prefix, body): (u8, &[u8], &[u8]) = match record {
            NdefRecord::Text(text) => (b'T', &[2, b'e', b'n'], text.as_bytes()),
            NdefRecord::Uri(uri) => match uri.strip_prefix("https://") {
                Some(rest) => (b'U', &[0x04u8], rest.as_bytes()),
                None => (b'U', &[0x00u8], uri.as_bytes()),
            },
        };

        let payload_len = prefix.len().checked_add(body.len()).ok_or(())?;
        let payload_len_u8 = u8::try_from(payload_len).map_err(|_| ())?;

        let (rec_hdr, rest) = out.split_first_chunk_mut::<4>().ok_or(())?;
        *rec_hdr = [flags, 0x01, payload_len_u8, rec_type];
        let (dst_prefix, rest) = rest.split_at_mut_checked(prefix.len()).ok_or(())?;
        dst_prefix.copy_from_slice(prefix);
        let (dst_body, rest) = rest.split_at_mut_checked(body.len()).ok_or(())?;
        dst_body.copy_from_slice(body);
        out = rest;
    }

    // 0xFF is reserved for 3-byte TLV length encoding; also reserve 1 byte for TLV_TERMINATOR.
    let ndef_len = start_remaining - out.len();
    if ndef_len >= usize::from(u8::MAX) {
        return Err(());
    }
    let (term, _) = out.split_first_mut().ok_or(())?;
    *tlv_hdr = [TLV_NDEF_MESSAGE, ndef_len as u8];
    *term = TLV_TERMINATOR;
    Ok(())
}

pub fn clear_written() {
    critical_section::with(|cs| {
        NFC_WRITE_STATE.borrow(cs).borrow_mut().reset();
        NFC_WRITE_SIGNAL.reset();
    });
}

/// Wait (cancel-safely) for an NFC write burst to settle for [`WRITE_DEBOUNCE`],
/// then evaluate `parse` across any UTF-8 Well-Known Text records inside a short
/// critical section before resetting the write buffer.
///
/// Note: `parse` runs with interrupts disabled and must stay fast and non-blocking
/// (avoid blocking logging inside `parse`).
pub async fn wait_for_written_text<T>(mut parse: impl FnMut(&str) -> Option<T>) -> Option<T> {
    loop {
        let action = critical_section::with(|cs| {
            let mut state = NFC_WRITE_STATE.borrow(cs).borrow_mut();
            let Some(last) = state.last_write else {
                return Err(None);
            };

            let deadline = last + WRITE_DEBOUNCE;
            if Instant::now() < deadline {
                return Err(Some(deadline));
            }

            NFC_WRITE_SIGNAL.reset();
            let result = extract_ndef_tlv(state.contiguous_bytes())
                .and_then(|ndef| find_in_text_records(ndef, &mut parse));
            state.reset();
            Ok(result)
        });

        match action {
            Ok(result) => return result,
            Err(None) => NFC_WRITE_SIGNAL.wait().await,
            Err(Some(deadline)) => {
                let _ = select(NFC_WRITE_SIGNAL.wait(), Timer::at(deadline)).await;
            }
        }
    }
}

fn extract_ndef_tlv(mut data: &[u8]) -> Option<&[u8]> {
    while let Some((&tag, rest)) = data.split_first() {
        match tag {
            TLV_NULL => data = rest,
            TLV_TERMINATOR => return None,
            _ => {
                let (&len, after_len) = rest.split_first().filter(|&(&len, _)| len != 0xFF)?;
                let (value, next) = after_len.split_at_checked(usize::from(len))?;
                if tag == TLV_NDEF_MESSAGE {
                    return (!value.is_empty()).then_some(value);
                }
                data = next;
            }
        }
    }
    None
}

fn find_in_text_records<T>(mut data: &[u8], mut parse: impl FnMut(&str) -> Option<T>) -> Option<T> {
    while let Some((&[flags, type_len], mut rest)) = data.split_first_chunk::<2>() {
        let payload_len = if (flags & NDEF_FLAG_SR) != 0 {
            let (&len, next) = rest.split_first()?;
            rest = next;
            usize::from(len)
        } else {
            let (&len_bytes, next) = rest.split_first_chunk::<4>()?;
            rest = next;
            usize::try_from(u32::from_be_bytes(len_bytes)).ok()?
        };

        let id_len = if (flags & NDEF_FLAG_IL) != 0 {
            let (&len, next) = rest.split_first()?;
            rest = next;
            usize::from(len)
        } else {
            0
        };

        let (rec_type, after_type) = rest.split_at_checked(usize::from(type_len))?;
        let (_id, after_id) = after_type.split_at_checked(id_len)?;
        let (payload, next) = after_id.split_at_checked(payload_len)?;
        data = next;

        if (flags & NDEF_FLAG_CF) == 0
            && (flags & NDEF_TNF_MASK) == NDEF_TNF_WELL_KNOWN
            && rec_type == b"T"
            && let Some((&status, body)) = payload.split_first()
            && (status & 0x80) == 0
            && let Some((_lang, text_bytes)) = body.split_at_checked(usize::from(status & 0x3F))
            && let Ok(text) = core::str::from_utf8(text_bytes)
            && let Some(parsed) = parse(text)
        {
            return Some(parsed);
        }

        if (flags & NDEF_FLAG_ME) != 0 {
            break;
        }
    }
    None
}
