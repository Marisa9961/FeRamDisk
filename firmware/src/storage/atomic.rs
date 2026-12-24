//! Filesystem-agnostic single-sector atomic Write-Ahead Log (WAL).
//!
//! Reserves the **last two blocks** of the underlying [`ByteAddressableBlockDevice`]:
//! - `header_lba = total - 2`: 16-byte CRC-protected metadata + **independent 1-byte commit flag** at offset 16.
//! - `shadow_lba = total - 1`: 512-byte shadow copy of the sector being written.
//!
//! Why tail placement + independent byte-16 commit flag:
//! 1. Logical LBA 0 maps 1:1 to underlying LBA 0 (zero offset shift — MBR stays at `0x0000`!).
//! 2. Protects EVERY sector (MBR, VBR, FAT, root dir, subdirectories, data) without parsing FAT12.
//! 3. True single-byte atomic commit: byte 16 (`0xA5`) is outside `meta_crc32`, written in one
//!    4-byte SPI transaction after shadow + meta are durable.
//! 4. Only 5 SPI operations per sector write (down from 17 in the legacy FAT12 journal).
//! 5. Read-only safe: if mounted over a write-protected rescue backend with a valid committed
//!    shadow pending, reads transparently serve the shadow without writing a single byte.

use crate::storage::{crc32, BlockDevice, ByteAddressableBlockDevice, StorageError, BLOCK_SIZE};

pub const WAL_RESERVED_BLOCKS: u32 = 2;

const WAL_MAGIC: [u8; 4] = *b"FWAL";
const WAL_META_LEN: usize = 16;
const WAL_COMMIT_OFFSET: usize = 16;
const WAL_HEADER_TOTAL_LEN: usize = 17;

const WAL_STATE_CLEAN: u8 = 0x00;
const WAL_STATE_COMMITTED: u8 = 0xA5;

/// Filesystem-agnostic single-sector atomic write wrapper.
pub struct AtomicBlockStore<B> {
    backend: B,
    visible_blocks: u32,
    header_lba: u32,
    shadow_lba: u32,
    /// When the backend is write-protected during recovery and a valid committed transaction
    /// exists, we serve `pending_ro_replay` directly from `shadow_lba` without mutating media.
    pending_ro_replay: Option<u32>,
    ready: bool,
}

impl<B: ByteAddressableBlockDevice> AtomicBlockStore<B> {
    pub fn new(backend: B) -> Self {
        let total = backend.block_count();
        let visible_blocks = total.saturating_sub(WAL_RESERVED_BLOCKS);
        let header_lba = visible_blocks;
        let shadow_lba = visible_blocks.saturating_add(1);

        Self {
            backend,
            visible_blocks,
            header_lba,
            shadow_lba,
            pending_ro_replay: None,
            ready: false,
        }
    }

    pub const fn header_lba(&self) -> u32 {
        self.header_lba
    }

    pub const fn shadow_lba(&self) -> u32 {
        self.shadow_lba
    }

    pub fn backend(&self) -> &B {
        &self.backend
    }

    pub fn into_backend(self) -> B {
        self.backend
    }

    /// Inspects the tail WAL header and replays any valid committed sector before marking ready.
    pub async fn initialize(&mut self) -> Result<(), StorageError> {
        if self.visible_blocks == 0 {
            return Err(StorageError::NotReady);
        }

        self.pending_ro_replay = None;
        self.recover_pending().await?;
        self.ready = true;
        Ok(())
    }

    async fn recover_pending(&mut self) -> Result<(), StorageError> {
        let mut hdr = [0u8; WAL_HEADER_TOTAL_LEN];
        self.backend
            .read_block_bytes(self.header_lba, 0, &mut hdr)
            .await?;

        let commit_flag = hdr[WAL_COMMIT_OFFSET];
        if commit_flag == WAL_STATE_CLEAN {
            return Ok(());
        }

        if commit_flag == WAL_STATE_COMMITTED {
            if let Some((target_lba, expected_shadow_crc)) = decode_meta(&hdr[..WAL_META_LEN]) {
                if target_lba < self.visible_blocks {
                    let mut shadow = [0u8; BLOCK_SIZE];
                    self.backend.read_blocks(self.shadow_lba, &mut shadow).await?;

                    if crc32(&shadow) == expected_shadow_crc {
                        if self.backend.is_write_protected() {
                            self.pending_ro_replay = Some(target_lba);
                            return Ok(());
                        }
                        self.backend.write_blocks(target_lba, &shadow).await?;
                    }
                }
            }
        }

        // Clear commit flag (whether replayed, corrupted, or stale non-clean byte on fresh chip).
        if !self.backend.is_write_protected() {
            self.backend
                .write_block_bytes(self.header_lba, WAL_COMMIT_OFFSET, &[WAL_STATE_CLEAN])
                .await?;
        }
        Ok(())
    }

    async fn write_single_block_atomic(
        &mut self,
        lba: u32,
        sector: &[u8],
    ) -> Result<(), StorageError> {
        debug_assert_eq!(sector.len(), BLOCK_SIZE);

        let shadow_crc = crc32(sector);
        let meta = encode_meta(lba, shadow_crc);

        // 1. Write full 512B shadow copy while commit_flag is CLEAN.
        self.backend.write_blocks(self.shadow_lba, sector).await?;

        // 2. Write 16B metadata + meta_crc32 while commit_flag is still CLEAN.
        self.backend
            .write_block_bytes(self.header_lba, 0, &meta)
            .await?;

        // 3. True single-byte atomic commit marker at independent byte offset 16.
        self.backend
            .write_block_bytes(self.header_lba, WAL_COMMIT_OFFSET, &[WAL_STATE_COMMITTED])
            .await?;

        // 4. Write target sector to its final logical LBA.
        self.backend.write_blocks(lba, sector).await?;

        // 5. Single-byte cleanup back to CLEAN.
        self.backend
            .write_block_bytes(self.header_lba, WAL_COMMIT_OFFSET, &[WAL_STATE_CLEAN])
            .await
    }
}

impl<B: ByteAddressableBlockDevice> BlockDevice for AtomicBlockStore<B> {
    fn block_count(&self) -> u32 {
        self.visible_blocks
    }

    fn is_write_protected(&self) -> bool {
        self.backend.is_write_protected()
    }

    async fn read_blocks(&mut self, lba: u32, buf: &mut [u8]) -> Result<(), StorageError> {
        if !self.ready {
            return Err(StorageError::NotReady);
        }
        if !buf.len().is_multiple_of(BLOCK_SIZE) {
            return Err(StorageError::OutOfRange);
        }
        let blocks = (buf.len() / BLOCK_SIZE) as u32;
        if blocks == 0 {
            return Ok(());
        }
        let end = lba.checked_add(blocks).ok_or(StorageError::OutOfRange)?;
        if end > self.visible_blocks {
            return Err(StorageError::OutOfRange);
        }

        self.backend.read_blocks(lba, buf).await?;

        // In read-only rescue mode with a pending committed WAL transaction, overlay the
        // committed shadow sector transparently without mutating the underlying storage.
        if let Some(replay_lba) = self.pending_ro_replay {
            if replay_lba >= lba && replay_lba < end {
                let idx = (replay_lba - lba) as usize;
                let dst = &mut buf[idx * BLOCK_SIZE..(idx + 1) * BLOCK_SIZE];
                self.backend.read_blocks(self.shadow_lba, dst).await?;
            }
        }

        Ok(())
    }

    async fn write_blocks(&mut self, lba: u32, data: &[u8]) -> Result<(), StorageError> {
        if !self.ready {
            return Err(StorageError::NotReady);
        }
        if self.backend.is_write_protected() {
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
        if end > self.visible_blocks {
            return Err(StorageError::OutOfRange);
        }

        for (i, sector) in data.as_chunks::<BLOCK_SIZE>().0.iter().enumerate() {
            self.write_single_block_atomic(lba + i as u32, sector)
                .await?;
        }

        Ok(())
    }

    async fn flush(&mut self) -> Result<(), StorageError> {
        self.backend.flush().await
    }
}

fn encode_meta(target_lba: u32, shadow_crc: u32) -> [u8; WAL_META_LEN] {
    let mut meta = [0u8; WAL_META_LEN];
    meta[0..4].copy_from_slice(&WAL_MAGIC);
    meta[4..8].copy_from_slice(&target_lba.to_le_bytes());
    meta[8..12].copy_from_slice(&shadow_crc.to_le_bytes());
    let meta_crc = crc32(&meta[0..12]);
    meta[12..16].copy_from_slice(&meta_crc.to_le_bytes());
    meta
}

fn decode_meta(meta: &[u8]) -> Option<(u32, u32)> {
    if meta.len() < WAL_META_LEN || meta[0..4] != WAL_MAGIC {
        return None;
    }
    let expected_crc = u32::from_le_bytes([meta[12], meta[13], meta[14], meta[15]]);
    if crc32(&meta[0..12]) != expected_crc {
        return None;
    }
    let target_lba = u32::from_le_bytes([meta[4], meta[5], meta[6], meta[7]]);
    let shadow_crc = u32::from_le_bytes([meta[8], meta[9], meta[10], meta[11]]);
    Some((target_lba, shadow_crc))
}
