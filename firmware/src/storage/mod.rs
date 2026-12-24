//! Block storage abstractions, self-assembling chip array, atomic WAL, and blank FAT12 formatter.

pub mod array;
pub mod atomic;
pub mod cache;
pub mod fat12;

pub use array::{
    ArrayMountError, ArrayStatus, ChipArray, ChipLabel, LABEL_FLAG_ATOMIC_WAL, LABEL_SIZE,
    VOLUME_NAME_LEN,
};
pub use atomic::AtomicBlockStore;
pub use cache::{CacheStats, CachedBlockStore, DEFAULT_PREFETCH_SECTORS};
pub use fat12::format_fat12;

/// Standard logical sector size (bytes).
pub const BLOCK_SIZE: usize = 512;

#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum StorageError {
    NotReady,
    OutOfRange,
    WriteProtected,
    CorruptMetadata,
    HardwareError,
}

/// Core asynchronous block device contract shared across storage wrappers and USB MSC.
#[allow(async_fn_in_trait)]
pub trait BlockDevice {
    fn block_count(&self) -> u32;

    fn is_write_protected(&self) -> bool {
        false
    }

    /// Reads consecutive 512-byte blocks starting at `lba`.
    /// `buf.len()` must be a multiple of `BLOCK_SIZE`.
    async fn read_blocks(&mut self, lba: u32, buf: &mut [u8]) -> Result<(), StorageError>;

    /// Writes consecutive 512-byte blocks starting at `lba`.
    /// `data.len()` must be a multiple of `BLOCK_SIZE`.
    async fn write_blocks(&mut self, lba: u32, data: &[u8]) -> Result<(), StorageError>;

    /// Flushes any buffered writes.
    async fn flush(&mut self) -> Result<(), StorageError> {
        Ok(())
    }
}

/// Extension for byte-addressable block devices (such as FeRAM) enabling single-byte
/// atomic WAL commits without read-modify-write of an entire 512-byte sector.
#[allow(async_fn_in_trait)]
pub trait ByteAddressableBlockDevice: BlockDevice {
    async fn read_block_bytes(
        &mut self,
        lba: u32,
        offset_in_block: usize,
        out: &mut [u8],
    ) -> Result<(), StorageError>;

    async fn write_block_bytes(
        &mut self,
        lba: u32,
        offset_in_block: usize,
        data: &[u8],
    ) -> Result<(), StorageError>;
}

/// Standard IEEE 802.3 CRC-32 (reflected polynomial `0xEDB8_8320`).
pub fn crc32(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &byte in data {
        crc ^= byte as u32;
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg() & 0xEDB8_8320;
            crc = (crc >> 1) ^ mask;
        }
    }
    !crc
}
