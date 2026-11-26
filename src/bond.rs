//! Single-bond storage in a dedicated flash partition.
//!
//! A source has to page the sink it bonded with, so the board persists the most
//! recent bond: the next boot can answer the controller's link key request
//! without pairing again. The record lives in the two sectors of the `bond`
//! data partition declared in `partitions.csv`.
//!
//! The sectors are used alternately. A save erases and rewrites only the sector
//! that does *not* hold the newest record, so losing power in the middle of a
//! write leaves the previous bond readable. Each record carries a sequence
//! number and a CRC-32; the encoding lives in [`crate::bond_record`].

use alloc::vec;
use bt_classic_core::{BdAddr, LinkKey};
use esp_bootloader_esp_idf::partitions::{PARTITION_TABLE_MAX_LEN, read_partition_table};
use esp_hal::Blocking;
use esp_hal::flash::Flash;

use crate::bond_record::{RECORD_LEN, decode, encode};

pub use crate::bond_record::Bond;

/// Label of the partition the bond lives in, as declared in `partitions.csv`.
const BOND_PARTITION_LABEL: &str = "bond";

/// Erase sector size, matching the flash driver.
const SECTOR_SIZE: u32 = 4096;

/// Number of words in one record.
const WORDS: usize = RECORD_LEN / 4;

const _: () = assert!(RECORD_LEN.is_multiple_of(4));

/// Why the bond store could not be created or used.
#[derive(Debug, defmt::Format)]
pub enum BondError {
    /// The flash driver could not be created.
    FlashConfig(esp_hal::flash::ConfigError),
    /// The partition table could not be read.
    PartitionTable(esp_bootloader_esp_idf::partitions::Error),
    /// The partition table has no `bond` partition. Flash it with the
    /// `partitions.csv` from this project.
    MissingPartition,
    /// The `bond` partition is smaller than the two sectors a store needs.
    PartitionTooSmall { len: u32 },
    /// The partition offset is not sector-aligned.
    Unaligned { offset: u32 },
    /// The partition is write protected.
    ReadOnlyPartition,
    /// The partition is flagged encrypted; the raw driver would write
    /// plaintext over ciphertext.
    EncryptedPartition,
    /// The partition does not fit the flash reported by the driver.
    OutOfBounds { offset: u32, capacity: usize },
    /// A flash operation failed.
    Flash(esp_hal::flash::Error),
}

impl From<esp_hal::flash::Error> for BondError {
    fn from(error: esp_hal::flash::Error) -> Self {
        Self::Flash(error)
    }
}

impl From<esp_bootloader_esp_idf::partitions::Error> for BondError {
    fn from(error: esp_bootloader_esp_idf::partitions::Error) -> Self {
        Self::PartitionTable(error)
    }
}

/// Reads and writes the persisted bond.
pub struct BondStore {
    flash: Flash<'static, Blocking>,
    /// The two sectors a record alternates between.
    sectors: [u32; 2],
    /// Index in [`BondStore::sectors`] of the newest valid record.
    active: usize,
    /// Sequence number of the newest valid record, or 0 if there is none.
    sequence: u32,
}

impl BondStore {
    /// Finds the `bond` partition and opens it.
    ///
    /// The partition table is read through the same driver, so the store only
    /// ever touches the region the flashed partition table reserved for it.
    pub fn new(mut flash: Flash<'static, Blocking>) -> Result<Self, BondError> {
        let mut table = vec![0u8; PARTITION_TABLE_MAX_LEN];
        let partition = {
            let table = read_partition_table(&mut flash, &mut table)?;
            table
                .iter()
                .find(|entry| entry.label_as_str() == BOND_PARTITION_LABEL)
                .ok_or(BondError::MissingPartition)?
        };

        if partition.len() < 2 * SECTOR_SIZE {
            return Err(BondError::PartitionTooSmall {
                len: partition.len(),
            });
        }
        if partition.is_read_only() {
            return Err(BondError::ReadOnlyPartition);
        }
        if partition.is_encrypted() {
            return Err(BondError::EncryptedPartition);
        }
        let base = partition.offset();
        if !base.is_multiple_of(SECTOR_SIZE) {
            return Err(BondError::Unaligned { offset: base });
        }
        if base as usize + 2 * SECTOR_SIZE as usize > flash.capacity() {
            return Err(BondError::OutOfBounds {
                offset: base,
                capacity: flash.capacity(),
            });
        }

        Ok(Self {
            flash,
            sectors: [base, base + SECTOR_SIZE],
            active: 0,
            sequence: 0,
        })
    }

    /// Creates the flash driver from the peripheral and opens the store.
    ///
    /// A bootloader that did not identify the flash chip cannot create the
    /// driver; the caller logs the error and runs without persistence.
    pub fn from_peripheral(flash: esp_hal::peripherals::FLASH<'static>) -> Result<Self, BondError> {
        let flash =
            Flash::new(flash, esp_hal::flash::Config::default()).map_err(BondError::FlashConfig)?;
        Self::new(flash)
    }

    /// Returns the newest bond, if any sector holds a valid record.
    pub fn load(&mut self) -> Option<Bond> {
        let mut best: Option<Bond> = None;
        let mut best_index = 0;

        for (index, offset) in self.sectors.iter().enumerate() {
            let mut words = [0u32; WORDS];
            if self.flash.read(*offset, &mut words).is_err() {
                continue;
            }
            let mut record = [0u8; RECORD_LEN];
            words_to_bytes(&words, &mut record);
            let Some(bond) = decode(&record) else {
                continue;
            };
            if best.is_none_or(|current| bond.sequence > current.sequence) {
                best = Some(bond);
                best_index = index;
            }
        }

        self.active = best_index;
        self.sequence = best.map_or(0, |bond| bond.sequence);
        best
    }

    /// Persists `addr` and `key`, replacing the previous bond.
    ///
    /// This erases a 4 KiB sector and programs one page, which stalls the core
    /// (interrupts are disabled) for tens of milliseconds. Call it when the
    /// link is quiet, for example right after pairing completes.
    pub fn save(&mut self, addr: BdAddr, key: LinkKey) -> Result<(), BondError> {
        let bond = Bond {
            addr,
            key,
            sequence: self.sequence.wrapping_add(1),
        };
        let index = self.active ^ 1;
        let offset = self.sectors[index];

        let mut record = [0u8; RECORD_LEN];
        encode(&bond, &mut record);
        let mut words = [0u32; WORDS];
        bytes_to_words(&record, &mut words);

        // SAFETY: the sectors live in the dedicated `bond` data partition,
        // which is not mapped for instruction fetch or as immutable data.
        unsafe {
            self.flash.erase(offset, offset + SECTOR_SIZE)?;
            self.flash.write(offset, &words)?;
        }

        self.active = index;
        self.sequence = bond.sequence;
        Ok(())
    }

    /// Forgets the stored bond.
    ///
    /// Both sectors are erased, so neither the newest record nor the one kept
    /// for an interrupted write survives: a bond the peer has rejected must not
    /// come back on the next boot.
    pub fn clear(&mut self) -> Result<(), BondError> {
        for offset in self.sectors {
            // SAFETY: see [`BondStore::save`].
            unsafe {
                self.flash.erase(offset, offset + SECTOR_SIZE)?;
            }
        }
        self.active = 0;
        self.sequence = 0;
        Ok(())
    }
}

/// Copies the word buffer the flash driver uses into the byte record format.
fn words_to_bytes(words: &[u32; WORDS], out: &mut [u8; RECORD_LEN]) {
    for (index, word) in words.iter().enumerate() {
        out[index * 4..][..4].copy_from_slice(&word.to_le_bytes());
    }
}

/// Copies the byte record into the word buffer the flash driver uses.
fn bytes_to_words(bytes: &[u8; RECORD_LEN], out: &mut [u32; WORDS]) {
    for (index, word) in out.iter_mut().enumerate() {
        *word = u32::from_le_bytes(bytes[index * 4..][..4].try_into().unwrap());
    }
}
