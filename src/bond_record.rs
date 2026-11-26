//! The persisted bond record: magic, sequence, address, key, and CRC-32.
//!
//! The record is self-describing so the flash-backed bond store can pick the
//! newest of two sectors and reject a torn write without trusting the flash
//! contents. Its length is a multiple of four because the ESP32 flash driver
//! reads and writes whole words.

use bt_classic_core::{BdAddr, LinkKey};

/// Marks a record written by this firmware.
const MAGIC: [u8; 4] = *b"BND1";

/// Number of bytes in a record: magic, sequence, address, key, two padding
/// bytes, and CRC-32. Kept word-aligned for the flash driver.
pub const RECORD_LEN: usize = 36;

/// Offset of the CRC-32, which covers everything before it. Also the end of
/// the meaningful data; the two bytes before it are padding.
const CRC_OFFSET: usize = 32;

/// A stored pairing.
///
/// Deliberately not `Debug`/`Format`: it holds the link key, which stays out of
/// logs.
#[derive(Clone, Copy)]
pub struct Bond {
    /// The bonded peer.
    pub addr: BdAddr,
    /// The link key the controller generated for it.
    pub key: LinkKey,
    /// The record's sequence number, used to pick the newest sector.
    pub sequence: u32,
}

/// Encodes `bond` into `record`.
pub fn encode(bond: &Bond, record: &mut [u8; RECORD_LEN]) {
    record[0..4].copy_from_slice(&MAGIC);
    record[4..8].copy_from_slice(&bond.sequence.to_le_bytes());
    record[8..14].copy_from_slice(&bond.addr.octets());
    record[14..30].copy_from_slice(bond.key.as_bytes());
    record[30..32].fill(0);
    let crc = crc32(&record[..CRC_OFFSET]);
    record[CRC_OFFSET..].copy_from_slice(&crc.to_le_bytes());
}

/// Decodes a record, or returns `None` if it is empty or damaged.
pub fn decode(record: &[u8; RECORD_LEN]) -> Option<Bond> {
    if record[..4] != MAGIC {
        return None;
    }
    let crc = u32::from_le_bytes(record[CRC_OFFSET..].try_into().ok()?);
    if crc != crc32(&record[..CRC_OFFSET]) {
        return None;
    }

    let sequence = u32::from_le_bytes(record[4..8].try_into().ok()?);
    let mut addr = [0u8; 6];
    addr.copy_from_slice(&record[8..14]);
    let mut key = [0u8; 16];
    key.copy_from_slice(&record[14..30]);

    Some(Bond {
        addr: BdAddr::new(addr),
        key: LinkKey::new(key),
        sequence,
    })
}

/// CRC-32 (the reflected IEEE polynomial used by zlib).
fn crc32(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &byte in data {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}
