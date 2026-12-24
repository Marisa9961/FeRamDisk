//! Two-zone SRAM block cache with sequential read-ahead prefetch and write-through durability.
//!
//! Architecture (100% filesystem-agnostic, zero `unsafe`, zero scratch-RAM duplication):
//! - **Pinned Low-LBA Zone (`PINNED` sectors, default 8 = 4 KiB)**:
//!   Directly indexed by `lba < PINNED` with O(1) lookup and **never evicted** by large
//!   sequential file reads. Keeps MBR, VBR, FAT1, FAT2, and Root Directory permanently hot
//!   in SRAM (and can be warmed in a single contiguous SPI DMA burst via [`warm_pinned`]).
//! - **General LRU Pool (`LRU` sectors, default 16 = 8 KiB)**:
//!   Caches subdirectories and hot data sectors (`lba >= PINNED`) with true LRU eviction
//!   plus configurable sequential read-ahead prefetching.
//! - **Write-Through + Identical-Write Deduplication**:
//!   Every mutating write commits immediately to the underlying [`BlockDevice`] (preserving
//!   FeRAM + WAL power-loss guarantees!), while redundant writes matching an already-cached
//!   sector skip SPI entirely.

use core::cmp::min;

use crate::storage::{BlockDevice, StorageError, BLOCK_SIZE};

/// Number of additional contiguous sectors to prefetch ahead on a sequential cache miss.
pub const DEFAULT_PREFETCH_SECTORS: u32 = 3;

/// Runtime hit/miss counters for diagnostics and deterministic unit testing.
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq)]
pub struct CacheStats {
    pub read_hits: u32,
    pub read_misses: u32,
    pub prefetched_blocks: u32,
    pub write_dedup_skips: u32,
    pub backend_read_blocks: u32,
    pub backend_write_blocks: u32,
}

#[derive(Copy, Clone)]
struct LruEntry {
    lba: Option<u32>,
    last_used: u64,
    data: [u8; BLOCK_SIZE],
}

impl LruEntry {
    const fn empty() -> Self {
        Self {
            lba: None,
            last_used: 0,
            data: [0u8; BLOCK_SIZE],
        }
    }
}

/// Partitioned write-through block cache wrapping any [`BlockDevice`].
pub struct CachedBlockStore<B, const PINNED: usize, const LRU: usize> {
    backend: B,
    pinned_valid: [bool; PINNED],
    pinned_data: [[u8; BLOCK_SIZE]; PINNED],
    lru: [LruEntry; LRU],
    clock: u64,
    /// Tracks the next expected LBA for sequential read-ahead detection.
    next_seq_lba: Option<u32>,
    prefetch_sectors: u32,
    stats: CacheStats,
}

impl<B: BlockDevice, const PINNED: usize, const LRU: usize> CachedBlockStore<B, PINNED, LRU> {
    pub fn new(backend: B) -> Self {
        Self::with_prefetch(backend, DEFAULT_PREFETCH_SECTORS)
    }

    pub fn with_prefetch(backend: B, prefetch_sectors: u32) -> Self {
        Self {
            backend,
            pinned_valid: [false; PINNED],
            pinned_data: [[0u8; BLOCK_SIZE]; PINNED],
            lru: [LruEntry::empty(); LRU],
            clock: 0,
            next_seq_lba: None,
            prefetch_sectors,
            stats: CacheStats::default(),
        }
    }

    pub fn stats(&self) -> CacheStats {
        self.stats
    }

    pub fn reset_stats(&mut self) {
        self.stats = CacheStats::default();
    }

    pub fn backend(&self) -> &B {
        &self.backend
    }

    pub fn into_backend(self) -> B {
        self.backend
    }

    /// Invalidates all cached sectors without touching underlying media.
    pub fn invalidate_all(&mut self) {
        self.pinned_valid.fill(false);
        for entry in &mut self.lru {
            entry.lba = None;
            entry.last_used = 0;
        }
        self.next_seq_lba = None;
    }

    /// Pre-loads the entire pinned low-LBA zone (`0..min(PINNED, block_count)`) in a single
    /// contiguous backend read burst so the very first host OS reads hit SRAM immediately.
    pub async fn warm_pinned(&mut self) -> Result<(), StorageError> {
        let count = min(PINNED, self.backend.block_count() as usize);
        if count == 0 {
            return Ok(());
        }

        let flat = self.pinned_data[..count].as_flattened_mut();
        self.backend.read_blocks(0, flat).await?;
        self.stats.backend_read_blocks += count as u32;
        self.pinned_valid[..count].fill(true);
        Ok(())
    }

    fn tick(&mut self) -> u64 {
        self.clock = self.clock.wrapping_add(1);
        self.clock
    }

    fn lookup_cached(&mut self, lba: u32) -> Option<&[u8; BLOCK_SIZE]> {
        let idx = lba as usize;
        if idx < PINNED {
            return self.pinned_valid[idx].then_some(&self.pinned_data[idx]);
        }

        let pos = self.lru.iter().position(|e| e.lba == Some(lba))?;
        let now = self.tick();
        self.lru[pos].last_used = now;
        Some(&self.lru[pos].data)
    }

    fn is_cached(&self, lba: u32) -> bool {
        let idx = lba as usize;
        if idx < PINNED {
            self.pinned_valid[idx]
        } else {
            self.lru.iter().any(|e| e.lba == Some(lba))
        }
    }

    fn insert_sector(&mut self, lba: u32, sector: &[u8; BLOCK_SIZE]) {
        let idx = lba as usize;
        if idx < PINNED {
            self.pinned_data[idx].copy_from_slice(sector);
            self.pinned_valid[idx] = true;
            return;
        }

        if LRU == 0 {
            return;
        }

        let slot = self.select_lru_slot(lba);
        let now = self.tick();
        self.lru[slot].lba = Some(lba);
        self.lru[slot].last_used = now;
        self.lru[slot].data.copy_from_slice(sector);
    }

    fn invalidate_sector(&mut self, lba: u32) {
        let idx = lba as usize;
        if idx < PINNED {
            self.pinned_valid[idx] = false;
            return;
        }
        if let Some(entry) = self.lru.iter_mut().find(|e| e.lba == Some(lba)) {
            entry.lba = None;
            entry.last_used = 0;
        }
    }

    fn select_lru_slot(&self, lba: u32) -> usize {
        if let Some(pos) = self.lru.iter().position(|e| e.lba == Some(lba)) {
            return pos;
        }
        if let Some(pos) = self.lru.iter().position(|e| e.lba.is_none()) {
            return pos;
        }
        self.lru
            .iter()
            .enumerate()
            .min_by_key(|(_, e)| e.last_used)
            .map(|(i, _)| i)
            .unwrap_or(0)
    }

    /// Reads up to `count` uncached contiguous sectors directly into cache slots (zero scratch RAM).
    async fn prefetch_from(&mut self, start_lba: u32, max_count: u32) -> Result<(), StorageError> {
        let total = self.backend.block_count();
        let mut cur = start_lba;
        let end = min(start_lba.saturating_add(max_count), total);

        while cur < end {
            if self.is_cached(cur) {
                cur += 1;
                continue;
            }

            let idx = cur as usize;
            if idx < PINNED {
                // Batch contiguous uncached sectors inside the pinned zone in one SPI burst.
                let pin_end = min(end as usize, PINNED);
                let mut run_end = idx + 1;
                while run_end < pin_end && !self.pinned_valid[run_end] {
                    run_end += 1;
                }
                let run_len = run_end - idx;
                let flat = self.pinned_data[idx..run_end].as_flattened_mut();
                self.backend.read_blocks(cur, flat).await?;
                self.pinned_valid[idx..run_end].fill(true);
                self.stats.backend_read_blocks += run_len as u32;
                self.stats.prefetched_blocks += run_len as u32;
                cur += run_len as u32;
            } else if LRU > 0 {
                let slot = self.select_lru_slot(cur);
                // Clear tag before awaiting so an I/O error or cancellation never exposes partial data.
                self.lru[slot].lba = None;
                self.backend.read_blocks(cur, &mut self.lru[slot].data).await?;
                let now = self.tick();
                self.lru[slot].lba = Some(cur);
                self.lru[slot].last_used = now;
                self.stats.backend_read_blocks += 1;
                self.stats.prefetched_blocks += 1;
                cur += 1;
            } else {
                break;
            }
        }

        Ok(())
    }
}

impl<B: BlockDevice, const PINNED: usize, const LRU: usize> BlockDevice
    for CachedBlockStore<B, PINNED, LRU>
{
    fn block_count(&self) -> u32 {
        self.backend.block_count()
    }

    fn is_write_protected(&self) -> bool {
        self.backend.is_write_protected()
    }

    async fn read_blocks(&mut self, lba: u32, buf: &mut [u8]) -> Result<(), StorageError> {
        if !buf.len().is_multiple_of(BLOCK_SIZE) {
            return Err(StorageError::OutOfRange);
        }
        let blocks = (buf.len() / BLOCK_SIZE) as u32;
        if blocks == 0 {
            return Ok(());
        }
        let end_lba = lba.checked_add(blocks).ok_or(StorageError::OutOfRange)?;
        if end_lba > self.backend.block_count() {
            return Err(StorageError::OutOfRange);
        }

        let is_sequential = self.next_seq_lba == Some(lba) || lba < PINNED as u32;
        let mut had_miss = false;

        let chunks = buf.as_chunks_mut::<BLOCK_SIZE>().0;
        let mut i = 0usize;

        while i < chunks.len() {
            let cur_lba = lba + i as u32;
            if let Some(cached) = self.lookup_cached(cur_lba) {
                chunks[i].copy_from_slice(cached);
                self.stats.read_hits += 1;
                i += 1;
                continue;
            }

            // Coalesce consecutive missing sectors into a single contiguous backend SPI burst
            // directly into the caller's `buf` (zero extra staging RAM!).
            had_miss = true;
            let run_start = i;
            let mut run_end = i + 1;
            while run_end < chunks.len() && !self.is_cached(lba + run_end as u32) {
                run_end += 1;
            }
            let run_len = run_end - run_start;
            let flat = chunks[run_start..run_end].as_flattened_mut();
            self.backend.read_blocks(cur_lba, flat).await?;
            self.stats.read_misses += run_len as u32;
            self.stats.backend_read_blocks += run_len as u32;

            for offset in 0..run_len {
                self.insert_sector(cur_lba + offset as u32, &chunks[run_start + offset]);
            }

            i = run_end;
        }

        // Trigger read-ahead prefetch on sequential misses (or metadata region misses)
        // when the LRU pool can hold the prefetched tail without thrashing pinned sectors.
        if had_miss && is_sequential && self.prefetch_sectors > 0 && end_lba < self.backend.block_count() {
            let prefetch_count = min(self.prefetch_sectors, LRU as u32);
            if prefetch_count > 0 {
                // Best-effort prefetch: never fail an already-completed host read if prefetch errs.
                let _ = self.prefetch_from(end_lba, prefetch_count).await;
            }
        }

        self.next_seq_lba = Some(end_lba);
        Ok(())
    }

    async fn write_blocks(&mut self, lba: u32, data: &[u8]) -> Result<(), StorageError> {
        // Check write-protection BEFORE dedup so identical writes to RO media still fail properly!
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
        let end_lba = lba.checked_add(blocks).ok_or(StorageError::OutOfRange)?;
        if end_lba > self.backend.block_count() {
            return Err(StorageError::OutOfRange);
        }

        let chunks = data.as_chunks::<BLOCK_SIZE>().0;
        let mut i = 0usize;

        while i < chunks.len() {
            let cur_lba = lba + i as u32;

            // Skip redundant SPI writes if the exact sector is already cached with identical bytes.
            if let Some(cached) = self.lookup_cached(cur_lba) {
                if cached == &chunks[i] {
                    self.stats.write_dedup_skips += 1;
                    i += 1;
                    continue;
                }
            }

            // Coalesce consecutive changed sectors into one write_blocks call to backend.
            let run_start = i;
            let mut run_end = i + 1;
            while run_end < chunks.len() {
                let next_lba = lba + run_end as u32;
                if let Some(cached) = self.lookup_cached(next_lba) {
                    if cached == &chunks[run_end] {
                        break;
                    }
                }
                run_end += 1;
            }

            let run_len = run_end - run_start;
            let flat = chunks[run_start..run_end].as_flattened();
            if let Err(err) = self.backend.write_blocks(cur_lba, flat).await {
                // On partial write failure, invalidate affected cache slots so no stale copy survives.
                for offset in 0..run_len {
                    self.invalidate_sector(cur_lba + offset as u32);
                }
                return Err(err);
            }

            self.stats.backend_write_blocks += run_len as u32;
            for offset in 0..run_len {
                self.insert_sector(cur_lba + offset as u32, &chunks[run_start + offset]);
            }

            i = run_end;
        }

        Ok(())
    }

    async fn flush(&mut self) -> Result<(), StorageError> {
        self.backend.flush().await
    }
}
