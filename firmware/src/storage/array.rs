//! Self-assembling multi-chip linear array with redundant tail labels.
//!
//! Each physical FeRAM chip reserves its **final 512-byte sector** for two
//! redundant copies (Slot A and Slot B) of an 80-byte [`ChipLabel`].
//!
//! Why tail placement + linear concatenation:
//! - Logical LBA 0 (MBR) starts physically at byte `0x0000` of Logical Chip 0.
//! - Every chip's first `N_data` sectors (`0x0000..capacity-512`) are 100% pure,
//!   contiguous, unshifted filesystem data for effortless archival recovery.
//! - Shuffling all `N` chips across physical CS slots (any of `N!` permutations)
//!   auto-assembles transparently at boot via `chip_index` and `volume_uuid`.
//! - If exactly 1 chip loses both label copies, its logical index is inferred by
//!   elimination and the array mounts **read-only** so data can be backed up safely.
//! - Pre-existing unlabelled or mixed-volume chips are NEVER auto-formatted.

use core::cmp::min;

use crate::driver::ChipBank;
use crate::storage::{crc32, BlockDevice, ByteAddressableBlockDevice, StorageError, BLOCK_SIZE};

pub const LABEL_MAGIC: [u8; 8] = *b"FERAMDK1";
pub const LABEL_SIZE: usize = 80;
pub const VOLUME_NAME_LEN: usize = 16;

/// Tail-sector byte offsets for the two redundant A/B label copies.
pub const LABEL_SLOT_A_OFFSET: usize = 0;
pub const LABEL_SLOT_B_OFFSET: usize = 128;

/// Feature flag stored in `ChipLabel::flags`: tail atomic WAL is enabled.
pub const LABEL_FLAG_ATOMIC_WAL: u32 = 1 << 0;

/// Self-describing per-chip archival metadata (fixed 80 bytes, little-endian).
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub struct ChipLabel {
    pub volume_uuid: [u8; 16],
    /// Human-readable ASCII volume note (space-padded, visible in any hex dump).
    pub volume_name: [u8; VOLUME_NAME_LEN],
    pub chip_index: u8,
    pub total_chips: u8,
    pub sector_size: u16,
    pub data_sectors_per_chip: u32,
    pub data_start_offset: u32,
    pub generation: u64,
    /// Reserved Unix timestamp (0 when MCU has no battery-backed RTC).
    pub timestamp_unix: u64,
    pub flags: u32,
}

impl ChipLabel {
    pub fn encode(&self) -> [u8; LABEL_SIZE] {
        let mut buf = [0u8; LABEL_SIZE];
        buf[0x00..0x08].copy_from_slice(&LABEL_MAGIC);
        buf[0x08..0x18].copy_from_slice(&self.volume_uuid);
        buf[0x18..0x28].copy_from_slice(&self.volume_name);
        buf[0x28] = self.chip_index;
        buf[0x29] = self.total_chips;
        buf[0x2A..0x2C].copy_from_slice(&self.sector_size.to_le_bytes());
        buf[0x2C..0x30].copy_from_slice(&self.data_sectors_per_chip.to_le_bytes());
        buf[0x30..0x34].copy_from_slice(&self.data_start_offset.to_le_bytes());
        buf[0x34..0x3C].copy_from_slice(&self.generation.to_le_bytes());
        buf[0x3C..0x44].copy_from_slice(&self.timestamp_unix.to_le_bytes());
        buf[0x44..0x48].copy_from_slice(&self.flags.to_le_bytes());
        // 0x48..0x4C reserved (0)
        let checksum = crc32(&buf[0x00..0x4C]);
        buf[0x4C..0x50].copy_from_slice(&checksum.to_le_bytes());
        buf
    }

    pub fn decode(buf: &[u8; LABEL_SIZE]) -> Option<Self> {
        if buf[0x00..0x08] != LABEL_MAGIC {
            return None;
        }
        let expected_crc = u32::from_le_bytes([buf[0x4C], buf[0x4D], buf[0x4E], buf[0x4F]]);
        if crc32(&buf[0x00..0x4C]) != expected_crc {
            return None;
        }

        let mut volume_uuid = [0u8; 16];
        volume_uuid.copy_from_slice(&buf[0x08..0x18]);
        let mut volume_name = [0u8; VOLUME_NAME_LEN];
        volume_name.copy_from_slice(&buf[0x18..0x28]);

        let chip_index = buf[0x28];
        let total_chips = buf[0x29];
        let sector_size = u16::from_le_bytes([buf[0x2A], buf[0x2B]]);
        let data_sectors_per_chip = u32::from_le_bytes([buf[0x2C], buf[0x2D], buf[0x2E], buf[0x2F]]);
        let data_start_offset = u32::from_le_bytes([buf[0x30], buf[0x31], buf[0x32], buf[0x33]]);
        let generation = u64::from_le_bytes([
            buf[0x34], buf[0x35], buf[0x36], buf[0x37], buf[0x38], buf[0x39], buf[0x3A], buf[0x3B],
        ]);
        let timestamp_unix = u64::from_le_bytes([
            buf[0x3C], buf[0x3D], buf[0x3E], buf[0x3F], buf[0x40], buf[0x41], buf[0x42], buf[0x43],
        ]);
        let flags = u32::from_le_bytes([buf[0x44], buf[0x45], buf[0x46], buf[0x47]]);

        if total_chips == 0 || chip_index >= total_chips || generation == 0 {
            return None;
        }

        Some(Self {
            volume_uuid,
            volume_name,
            chip_index,
            total_chips,
            sector_size,
            data_sectors_per_chip,
            data_start_offset,
            generation,
            timestamp_unix,
            flags,
        })
    }

    /// Formats an ASCII string into a 16-byte space-padded volume name.
    pub fn format_volume_name(name: &str) -> [u8; VOLUME_NAME_LEN] {
        let mut out = [b' '; VOLUME_NAME_LEN];
        let bytes = name.as_bytes();
        let len = min(bytes.len(), VOLUME_NAME_LEN);
        for i in 0..len {
            let b = bytes[i];
            out[i] = if b.is_ascii_graphic() || b == b' ' { b } else { b'_' };
        }
        out
    }
}

/// Parameters used ONLY when initializing provably blank factory chips.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub struct InitParams {
    pub volume_uuid: [u8; 16],
    pub volume_name: [u8; VOLUME_NAME_LEN],
    pub timestamp_unix: u64,
    pub flags: u32,
}

/// Mount outcome describing array health and whether auto-reordering or read-only rescue occurred.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum ArrayStatus {
    /// All N chips had valid, consistent labels (and may have been physically reordered).
    Healthy { reordered: bool },
    /// All N chips were 100% blank; fresh labels were written.
    FreshlyInitialized,
    /// N-1 chips had valid matching labels; 1 chip lost both label copies and was inferred by
    /// elimination. Array is forced READ-ONLY to protect archival data during backup.
    DegradedReadOnly {
        damaged_slot: usize,
        inferred_index: u8,
    },
}

#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum ArrayMountError {
    InvalidGeometry,
    MixedVolumes,
    DuplicateChipIndex(u8),
    IncompatibleLayout,
    /// Two or more chips lack valid labels, or unlabelled chips contain non-blank data.
    UnrecoverableCorruption { valid_labels: usize },
    /// Blank chips cannot be initialized when read-only mode is enforced.
    BlankInReadOnlyMode,
    Io,
}

#[derive(Copy, Clone, Debug, Eq, PartialEq)]
enum SlotRead {
    Valid {
        label: ChipLabel,
        needs_mirror_repair: bool,
    },
    Missing,
}

/// Linear self-assembling array across `N` physical FeRAM chip slots.
pub struct ChipArray<B, const N: usize> {
    bank: B,
    /// Maps `logical_chip_index -> physical_slot`.
    logical_to_slot: [usize; N],
    data_sectors_per_chip: u32,
    write_protected: bool,
    status: ArrayStatus,
    volume_uuid: [u8; 16],
    volume_name: [u8; VOLUME_NAME_LEN],
}

impl<B: ChipBank, const N: usize> ChipArray<B, N> {
    /// Mounts an existing array (handling arbitrary chip permutations and 1-chip label loss),
    /// or initializes a brand-new array ONLY if every byte across all `N` chips is provably blank.
    pub async fn mount(
        mut bank: B,
        init: InitParams,
        force_read_only: bool,
    ) -> Result<Self, ArrayMountError> {
        if N == 0 || N > u8::MAX as usize || bank.slot_count() != N {
            return Err(ArrayMountError::InvalidGeometry);
        }

        let chip_cap = bank.chip_capacity_bytes();
        if chip_cap < 2 * BLOCK_SIZE || !chip_cap.is_multiple_of(BLOCK_SIZE) {
            return Err(ArrayMountError::InvalidGeometry);
        }

        let tail_offset = chip_cap - BLOCK_SIZE;
        let data_sectors_per_chip = ((chip_cap / BLOCK_SIZE) - 1) as u32;

        let mut slot_reads = [SlotRead::Missing; N];
        let mut valid_count = 0usize;

        for (slot, entry) in slot_reads.iter_mut().enumerate() {
            *entry = read_slot_label(&mut bank, slot, tail_offset)
                .await
                .map_err(|_| ArrayMountError::Io)?;
            if matches!(entry, SlotRead::Valid { .. }) {
                valid_count += 1;
            }
        }

        if valid_count == 0 {
            // Never overwrite unlabelled chips that already hold user data!
            if !is_bank_blank(&mut bank, chip_cap)
                .await
                .map_err(|_| ArrayMountError::Io)?
            {
                return Err(ArrayMountError::UnrecoverableCorruption { valid_labels: 0 });
            }

            if force_read_only {
                return Err(ArrayMountError::BlankInReadOnlyMode);
            }

            let mut logical_to_slot = [0usize; N];
            for (i, slot) in logical_to_slot.iter_mut().enumerate() {
                *slot = i;
                let label = ChipLabel {
                    volume_uuid: init.volume_uuid,
                    volume_name: init.volume_name,
                    chip_index: i as u8,
                    total_chips: N as u8,
                    sector_size: BLOCK_SIZE as u16,
                    data_sectors_per_chip,
                    data_start_offset: 0,
                    generation: 1,
                    timestamp_unix: init.timestamp_unix,
                    flags: init.flags,
                };
                write_both_label_slots(&mut bank, i, tail_offset, &label)
                    .await
                    .map_err(|_| ArrayMountError::Io)?;
            }

            return Ok(Self {
                bank,
                logical_to_slot,
                data_sectors_per_chip,
                write_protected: false,
                status: ArrayStatus::FreshlyInitialized,
                volume_uuid: init.volume_uuid,
                volume_name: init.volume_name,
            });
        }

        // Validate consistency across all present labels and map logical_index -> slot.
        let mut reference: Option<ChipLabel> = None;
        let mut logical_to_slot: [Option<usize>; N] = [None; N];
        let mut missing_slot: Option<usize> = None;

        for (slot, entry) in slot_reads.iter().enumerate() {
            match *entry {
                SlotRead::Missing => {
                    if missing_slot.is_none() {
                        missing_slot = Some(slot);
                    }
                }
                SlotRead::Valid { label, .. } => {
                    if label.total_chips as usize != N
                        || label.sector_size as usize != BLOCK_SIZE
                        || label.data_sectors_per_chip != data_sectors_per_chip
                        || label.data_start_offset != 0
                    {
                        return Err(ArrayMountError::IncompatibleLayout);
                    }

                    if let Some(ref_lbl) = reference {
                        if label.volume_uuid != ref_lbl.volume_uuid {
                            return Err(ArrayMountError::MixedVolumes);
                        }
                    } else {
                        reference = Some(label);
                    }

                    let idx = label.chip_index as usize;
                    if logical_to_slot[idx].is_some() {
                        return Err(ArrayMountError::DuplicateChipIndex(label.chip_index));
                    }
                    logical_to_slot[idx] = Some(slot);
                }
            }
        }

        let ref_label = reference.expect("valid_count > 0 guarantees a reference label");

        if valid_count == N {
            let mut mapping = [0usize; N];
            let mut reordered = false;
            for i in 0..N {
                let slot = logical_to_slot[i].ok_or(ArrayMountError::IncompatibleLayout)?;
                mapping[i] = slot;
                if slot != i {
                    reordered = true;
                }
            }

            // Self-heal any single degraded A/B copy on healthy writable arrays.
            if !force_read_only {
                for (slot, entry) in slot_reads.iter().enumerate() {
                    if let SlotRead::Valid {
                        label,
                        needs_mirror_repair: true,
                    } = *entry
                    {
                        write_both_label_slots(&mut bank, slot, tail_offset, &label)
                            .await
                            .map_err(|_| ArrayMountError::Io)?;
                    }
                }
            }

            return Ok(Self {
                bank,
                logical_to_slot: mapping,
                data_sectors_per_chip,
                write_protected: force_read_only,
                status: ArrayStatus::Healthy { reordered },
                volume_uuid: ref_label.volume_uuid,
                volume_name: ref_label.volume_name,
            });
        }

        // Exactly 1 chip lost both label copies: infer its index by elimination and mount READ-ONLY!
        if valid_count == N - 1 {
            let damaged_slot = missing_slot.expect("exactly one missing slot");
            let inferred_idx = logical_to_slot
                .iter()
                .position(|s| s.is_none())
                .expect("exactly one missing index");

            let mut mapping = [0usize; N];
            for i in 0..N {
                mapping[i] = if i == inferred_idx {
                    damaged_slot
                } else {
                    logical_to_slot[i].unwrap()
                };
            }

            return Ok(Self {
                bank,
                logical_to_slot: mapping,
                data_sectors_per_chip,
                write_protected: true,
                status: ArrayStatus::DegradedReadOnly {
                    damaged_slot,
                    inferred_index: inferred_idx as u8,
                },
                volume_uuid: ref_label.volume_uuid,
                volume_name: ref_label.volume_name,
            });
        }

        Err(ArrayMountError::UnrecoverableCorruption {
            valid_labels: valid_count,
        })
    }

    pub const fn status(&self) -> ArrayStatus {
        self.status
    }

    pub const fn logical_to_slot(&self) -> &[usize; N] {
        &self.logical_to_slot
    }

    pub const fn volume_uuid(&self) -> &[u8; 16] {
        &self.volume_uuid
    }

    pub const fn volume_name(&self) -> &[u8; VOLUME_NAME_LEN] {
        &self.volume_name
    }

    pub fn into_bank(self) -> B {
        self.bank
    }

    fn locate_lba(&self, lba: u32) -> Result<(usize, usize), StorageError> {
        if lba >= self.block_count() {
            return Err(StorageError::OutOfRange);
        }
        let logical_chip = (lba / self.data_sectors_per_chip) as usize;
        let sector_in_chip = (lba % self.data_sectors_per_chip) as usize;
        let slot = self.logical_to_slot[logical_chip];
        Ok((slot, sector_in_chip * BLOCK_SIZE))
    }
}

impl<B: ChipBank, const N: usize> BlockDevice for ChipArray<B, N> {
    fn block_count(&self) -> u32 {
        self.data_sectors_per_chip * (N as u32)
    }

    fn is_write_protected(&self) -> bool {
        self.write_protected
    }

    async fn read_blocks(&mut self, lba: u32, buf: &mut [u8]) -> Result<(), StorageError> {
        if !buf.len().is_multiple_of(BLOCK_SIZE) {
            return Err(StorageError::OutOfRange);
        }
        let blocks = (buf.len() / BLOCK_SIZE) as u32;
        if blocks == 0 {
            return Ok(());
        }
        let end = lba.checked_add(blocks).ok_or(StorageError::OutOfRange)?;
        if end > self.block_count() {
            return Err(StorageError::OutOfRange);
        }

        let mut remaining = buf;
        let mut cur_lba = lba;

        while !remaining.is_empty() {
            let logical_chip = (cur_lba / self.data_sectors_per_chip) as usize;
            let sector_in_chip = cur_lba % self.data_sectors_per_chip;
            let avail_in_chip = self.data_sectors_per_chip - sector_in_chip;
            let req_blocks = (remaining.len() / BLOCK_SIZE) as u32;
            let step_blocks = min(avail_in_chip, req_blocks);
            let step_bytes = step_blocks as usize * BLOCK_SIZE;

            let (chunk, tail) = remaining.split_at_mut(step_bytes);
            let slot = self.logical_to_slot[logical_chip];
            self.bank
                .read_chip(slot, sector_in_chip as usize * BLOCK_SIZE, chunk)
                .await
                .map_err(|_| StorageError::HardwareError)?;

            cur_lba += step_blocks;
            remaining = tail;
        }

        Ok(())
    }

    async fn write_blocks(&mut self, lba: u32, data: &[u8]) -> Result<(), StorageError> {
        if self.write_protected {
            return Err(StorageError::WriteProtected);
        }
        if !data.len().is_multiple_of(BLOCK_SIZE) {
            return Err(StorageError::OutOfRange);
        }
        let blocks = (data.len() / BLOCK_SIZE) as u32;
        if blocks == 0 {
            return Ok(());
        }
        let end = lba.checked_add(blocks).ok_or(StorageError::OutOfRange)?;
        if end > self.block_count() {
            return Err(StorageError::OutOfRange);
        }

        let mut remaining = data;
        let mut cur_lba = lba;

        while !remaining.is_empty() {
            let logical_chip = (cur_lba / self.data_sectors_per_chip) as usize;
            let sector_in_chip = cur_lba % self.data_sectors_per_chip;
            let avail_in_chip = self.data_sectors_per_chip - sector_in_chip;
            let req_blocks = (remaining.len() / BLOCK_SIZE) as u32;
            let step_blocks = min(avail_in_chip, req_blocks);
            let step_bytes = step_blocks as usize * BLOCK_SIZE;

            let (chunk, tail) = remaining.split_at(step_bytes);
            let slot = self.logical_to_slot[logical_chip];
            self.bank
                .write_chip(slot, sector_in_chip as usize * BLOCK_SIZE, chunk)
                .await
                .map_err(|_| StorageError::HardwareError)?;

            cur_lba += step_blocks;
            remaining = tail;
        }

        Ok(())
    }
}

impl<B: ChipBank, const N: usize> ByteAddressableBlockDevice for ChipArray<B, N> {
    async fn read_block_bytes(
        &mut self,
        lba: u32,
        offset_in_block: usize,
        out: &mut [u8],
    ) -> Result<(), StorageError> {
        let end = offset_in_block
            .checked_add(out.len())
            .ok_or(StorageError::OutOfRange)?;
        if end > BLOCK_SIZE {
            return Err(StorageError::OutOfRange);
        }
        let (slot, block_base) = self.locate_lba(lba)?;
        self.bank
            .read_chip(slot, block_base + offset_in_block, out)
            .await
            .map_err(|_| StorageError::HardwareError)
    }

    async fn write_block_bytes(
        &mut self,
        lba: u32,
        offset_in_block: usize,
        data: &[u8],
    ) -> Result<(), StorageError> {
        if self.write_protected {
            return Err(StorageError::WriteProtected);
        }
        let end = offset_in_block
            .checked_add(data.len())
            .ok_or(StorageError::OutOfRange)?;
        if end > BLOCK_SIZE {
            return Err(StorageError::OutOfRange);
        }
        let (slot, block_base) = self.locate_lba(lba)?;
        self.bank
            .write_chip(slot, block_base + offset_in_block, data)
            .await
            .map_err(|_| StorageError::HardwareError)
    }
}

async fn read_slot_label<B: ChipBank>(
    bank: &mut B,
    slot: usize,
    tail_offset: usize,
) -> Result<SlotRead, B::Error> {
    let mut raw_a = [0u8; LABEL_SIZE];
    let mut raw_b = [0u8; LABEL_SIZE];
    bank.read_chip(slot, tail_offset + LABEL_SLOT_A_OFFSET, &mut raw_a)
        .await?;
    bank.read_chip(slot, tail_offset + LABEL_SLOT_B_OFFSET, &mut raw_b)
        .await?;

    let a = ChipLabel::decode(&raw_a);
    let b = ChipLabel::decode(&raw_b);

    match (a, b) {
        (Some(la), Some(lb)) => {
            if la == lb {
                Ok(SlotRead::Valid {
                    label: la,
                    needs_mirror_repair: false,
                })
            } else if la.generation >= lb.generation {
                Ok(SlotRead::Valid {
                    label: la,
                    needs_mirror_repair: true,
                })
            } else {
                Ok(SlotRead::Valid {
                    label: lb,
                    needs_mirror_repair: true,
                })
            }
        }
        (Some(la), None) => Ok(SlotRead::Valid {
            label: la,
            needs_mirror_repair: true,
        }),
        (None, Some(lb)) => Ok(SlotRead::Valid {
            label: lb,
            needs_mirror_repair: true,
        }),
        (None, None) => Ok(SlotRead::Missing),
    }
}

async fn write_both_label_slots<B: ChipBank>(
    bank: &mut B,
    slot: usize,
    tail_offset: usize,
    label: &ChipLabel,
) -> Result<(), B::Error> {
    let encoded = label.encode();
    bank.write_chip(slot, tail_offset + LABEL_SLOT_A_OFFSET, &encoded)
        .await?;
    bank.write_chip(slot, tail_offset + LABEL_SLOT_B_OFFSET, &encoded)
        .await
}

/// Returns `true` ONLY when every byte across every chip is uniformly `0x00` or uniformly `0xFF`.
async fn is_bank_blank<B: ChipBank>(bank: &mut B, chip_cap: usize) -> Result<bool, B::Error> {
    let mut buf = [0u8; BLOCK_SIZE];
    let mut expected: Option<u8> = None;

    for slot in 0..bank.slot_count() {
        let mut offset = 0usize;
        while offset < chip_cap {
            bank.read_chip(slot, offset, &mut buf).await?;
            for &b in &buf {
                match expected {
                    None if b == 0x00 || b == 0xFF => expected = Some(b),
                    Some(e) if b == e => {}
                    _ => return Ok(false),
                }
            }
            offset += BLOCK_SIZE;
        }
    }

    Ok(true)
}
