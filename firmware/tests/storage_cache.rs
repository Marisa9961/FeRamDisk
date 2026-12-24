#![cfg(not(feature = "hardware"))]

mod common;

use std::cell::RefCell;
use std::rc::Rc;

use common::{run_async, MockChipModel, MockSpiEnv};
use feramdisk_firmware::driver::ChipSpec;
use feramdisk_firmware::storage::array::InitParams;
use feramdisk_firmware::storage::fat12::DEFAULT_VOLUME_LABEL;
use feramdisk_firmware::storage::{
    format_fat12, AtomicBlockStore, BlockDevice, CachedBlockStore, ChipArray, ChipLabel,
    StorageError, BLOCK_SIZE, LABEL_FLAG_ATOMIC_WAL,
};

#[derive(Clone)]
struct CountingBackend {
    inner: Rc<RefCell<CountingInner>>,
}

struct CountingInner {
    blocks: Vec<[u8; BLOCK_SIZE]>,
    write_protected: bool,
    fail_next_write: bool,
    read_calls: Vec<(u32, usize)>,
    write_calls: Vec<(u32, usize)>,
}

impl CountingBackend {
    fn new(block_count: usize) -> Self {
        let mut blocks = vec![[0u8; BLOCK_SIZE]; block_count];
        for (lba, blk) in blocks.iter_mut().enumerate() {
            blk[0..4].copy_from_slice(&(lba as u32).to_le_bytes());
            blk[BLOCK_SIZE - 4..BLOCK_SIZE].copy_from_slice(&(!(lba as u32)).to_le_bytes());
        }
        Self {
            inner: Rc::new(RefCell::new(CountingInner {
                blocks,
                write_protected: false,
                fail_next_write: false,
                read_calls: Vec::new(),
                write_calls: Vec::new(),
            })),
        }
    }

    fn set_write_protected(&self, wp: bool) {
        self.inner.borrow_mut().write_protected = wp;
    }

    fn fail_next_write(&self) {
        self.inner.borrow_mut().fail_next_write = true;
    }

    fn block(&self, lba: u32) -> [u8; BLOCK_SIZE] {
        self.inner.borrow().blocks[lba as usize]
    }

    fn set_block(&self, lba: u32, data: [u8; BLOCK_SIZE]) {
        self.inner.borrow_mut().blocks[lba as usize] = data;
    }

    fn read_calls(&self) -> Vec<(u32, usize)> {
        self.inner.borrow().read_calls.clone()
    }

    fn write_calls(&self) -> Vec<(u32, usize)> {
        self.inner.borrow().write_calls.clone()
    }

    fn clear_calls(&self) {
        let mut st = self.inner.borrow_mut();
        st.read_calls.clear();
        st.write_calls.clear();
    }
}

impl BlockDevice for CountingBackend {
    fn block_count(&self) -> u32 {
        self.inner.borrow().blocks.len() as u32
    }

    fn is_write_protected(&self) -> bool {
        self.inner.borrow().write_protected
    }

    async fn read_blocks(&mut self, lba: u32, buf: &mut [u8]) -> Result<(), StorageError> {
        let count = buf.len() / BLOCK_SIZE;
        let mut st = self.inner.borrow_mut();
        st.read_calls.push((lba, count));
        for (i, dst) in buf.as_chunks_mut::<BLOCK_SIZE>().0.iter_mut().enumerate() {
            dst.copy_from_slice(&st.blocks[lba as usize + i]);
        }
        Ok(())
    }

    async fn write_blocks(&mut self, lba: u32, data: &[u8]) -> Result<(), StorageError> {
        let count = data.len() / BLOCK_SIZE;
        let mut st = self.inner.borrow_mut();
        st.write_calls.push((lba, count));
        if st.write_protected {
            return Err(StorageError::WriteProtected);
        }
        if st.fail_next_write {
            st.fail_next_write = false;
            return Err(StorageError::HardwareError);
        }
        for (i, src) in data.as_chunks::<BLOCK_SIZE>().0.iter().enumerate() {
            st.blocks[lba as usize + i].copy_from_slice(src);
        }
        Ok(())
    }
}

#[test]
fn warm_pinned_loads_in_single_burst_and_never_evicts_during_large_reads() {
    let backend = CountingBackend::new(128);
    let mut cache = CachedBlockStore::<_, 8, 16>::new(backend.clone());

    run_async(cache.warm_pinned()).unwrap();
    // Entire pinned zone (8 sectors = 4 KiB) must be fetched in ONE single contiguous read burst!
    assert_eq!(backend.read_calls(), vec![(0, 8)]);
    backend.clear_calls();

    // Reading all 8 metadata sectors hits SRAM with ZERO backend reads.
    let mut meta = [0u8; 8 * BLOCK_SIZE];
    run_async(cache.read_blocks(0, &mut meta)).unwrap();
    assert!(backend.read_calls().is_empty());
    assert_eq!(cache.stats().read_hits, 8);

    // Stream 64 consecutive data sectors (4x larger than the 16-slot LRU pool!).
    let mut chunk = [0u8; 4 * BLOCK_SIZE];
    for base in (10..74).step_by(4) {
        run_async(cache.read_blocks(base, &mut chunk)).unwrap();
    }
    backend.clear_calls();

    // Pinned metadata zone (LBA 0..8) must STILL be 100% resident in SRAM!
    run_async(cache.read_blocks(0, &mut meta)).unwrap();
    assert!(
        backend.read_calls().is_empty(),
        "large sequential file reads must never evict pinned metadata sectors"
    );
}

#[test]
fn sequential_read_prefetches_ahead_while_random_jump_does_not() {
    let backend = CountingBackend::new(128);
    let mut cache = CachedBlockStore::<_, 8, 16>::with_prefetch(backend.clone(), 3);
    let mut sector = [0u8; BLOCK_SIZE];

    // First cold random read at LBA 20 -> not sequential yet, so NO prefetch.
    run_async(cache.read_blocks(20, &mut sector)).unwrap();
    assert_eq!(backend.read_calls(), vec![(20, 1)]);
    assert_eq!(cache.stats().prefetched_blocks, 0);
    backend.clear_calls();

    // Next read at LBA 21 IS sequential -> misses LBA 21 and prefetches LBA 22, 23, 24!
    run_async(cache.read_blocks(21, &mut sector)).unwrap();
    assert_eq!(cache.stats().prefetched_blocks, 3);
    backend.clear_calls();

    // Subsequent reads of LBA 22, 23, 24 must all be 0-SPI SRAM hits!
    for lba in 22..=24 {
        run_async(cache.read_blocks(lba, &mut sector)).unwrap();
        assert_eq!(&sector[0..4], &lba.to_le_bytes());
    }
    assert!(backend.read_calls().is_empty());
    assert_eq!(cache.stats().read_hits, 3);

    // Random jump to LBA 90 must NOT trigger speculative prefetch.
    cache.reset_stats();
    run_async(cache.read_blocks(90, &mut sector)).unwrap();
    assert_eq!(backend.read_calls(), vec![(90, 1)]);
    assert_eq!(cache.stats().prefetched_blocks, 0);
}

#[test]
fn lru_evicts_least_recently_used_sector() {
    let backend = CountingBackend::new(64);
    // Tiny 2-slot LRU with prefetch disabled to test exact eviction determinism.
    let mut cache = CachedBlockStore::<_, 4, 2>::with_prefetch(backend.clone(), 0);
    let mut sec = [0u8; BLOCK_SIZE];

    run_async(cache.read_blocks(10, &mut sec)).unwrap(); // LRU: [10]
    run_async(cache.read_blocks(11, &mut sec)).unwrap(); // LRU: [10, 11]
    run_async(cache.read_blocks(10, &mut sec)).unwrap(); // Refresh 10 -> 11 is now oldest!
    run_async(cache.read_blocks(12, &mut sec)).unwrap(); // Evicts 11 -> LRU: [10, 12]
    backend.clear_calls();

    // 10 and 12 must hit; 11 must miss!
    run_async(cache.read_blocks(10, &mut sec)).unwrap();
    run_async(cache.read_blocks(12, &mut sec)).unwrap();
    assert!(backend.read_calls().is_empty());

    run_async(cache.read_blocks(11, &mut sec)).unwrap();
    assert_eq!(backend.read_calls(), vec![(11, 1)]);
}

#[test]
fn write_through_persists_immediately_and_deduplicates_identical_writes() {
    let backend = CountingBackend::new(64);
    let mut cache = CachedBlockStore::<_, 8, 16>::new(backend.clone());
    run_async(cache.warm_pinned()).unwrap();
    backend.clear_calls();

    // 1. Write new content to LBA 2 (FAT1) -> must write-through immediately!
    let fat_v1 = [0xAAu8; BLOCK_SIZE];
    run_async(cache.write_blocks(2, &fat_v1)).unwrap();
    assert_eq!(backend.write_calls(), vec![(2, 1)]);
    assert_eq!(backend.block(2), fat_v1);
    backend.clear_calls();

    // 2. Re-writing IDENTICAL bytes to LBA 2 must be deduplicated with 0 backend writes!
    run_async(cache.write_blocks(2, &fat_v1)).unwrap();
    assert!(backend.write_calls().is_empty());
    assert_eq!(cache.stats().write_dedup_skips, 1);

    // 3. Multi-block write where middle block is unchanged coalesces only changed blocks.
    let mut three = [0u8; 3 * BLOCK_SIZE];
    three[0..BLOCK_SIZE].fill(0x11); // LBA 1 changed
    three[BLOCK_SIZE..2 * BLOCK_SIZE].copy_from_slice(&fat_v1); // LBA 2 identical -> skip!
    three[2 * BLOCK_SIZE..3 * BLOCK_SIZE].fill(0x33); // LBA 3 changed
    run_async(cache.write_blocks(1, &three)).unwrap();
    assert_eq!(backend.write_calls(), vec![(1, 1), (3, 1)]);
    assert_eq!(backend.block(1), [0x11; BLOCK_SIZE]);
    assert_eq!(backend.block(3), [0x33; BLOCK_SIZE]);

    // 4. Subsequent reads of LBA 1..4 all hit SRAM with 0 backend reads!
    let mut out = [0u8; 3 * BLOCK_SIZE];
    run_async(cache.read_blocks(1, &mut out)).unwrap();
    assert!(backend.read_calls().is_empty());
    assert_eq!(out, three);
}

#[test]
fn write_protected_media_rejects_even_identical_writes() {
    let backend = CountingBackend::new(32);
    let mut cache = CachedBlockStore::<_, 8, 16>::new(backend.clone());
    run_async(cache.warm_pinned()).unwrap();
    let existing = backend.block(0);

    backend.set_write_protected(true);
    assert!(cache.is_write_protected());
    assert_eq!(
        run_async(cache.write_blocks(0, &existing)),
        Err(StorageError::WriteProtected)
    );
}

#[test]
fn write_error_invalidates_cached_slot_so_stale_data_is_never_served() {
    let backend = CountingBackend::new(32);
    let mut cache = CachedBlockStore::<_, 8, 16>::new(backend.clone());
    run_async(cache.warm_pinned()).unwrap();

    backend.fail_next_write();
    assert_eq!(
        run_async(cache.write_blocks(4, &[0xEE; BLOCK_SIZE])),
        Err(StorageError::HardwareError)
    );

    // Mutate underlying block directly to prove next read refetches from backend instead of stale cache.
    backend.set_block(4, [0x77; BLOCK_SIZE]);
    backend.clear_calls();

    let mut out = [0u8; BLOCK_SIZE];
    run_async(cache.read_blocks(4, &mut out)).unwrap();
    assert_eq!(out, [0x77; BLOCK_SIZE]);
    assert_eq!(backend.read_calls()[0], (4, 1));
}

#[test]
fn full_stack_cached_atomic_chip_array_serves_fat12_from_sram() {
    let env = MockSpiEnv::new(vec![MockChipModel::mb85rs256b(0x00); 4]);
    let init = InitParams {
        volume_uuid: [0x5B; 16],
        volume_name: ChipLabel::format_volume_name("CACHED_DISK"),
        timestamp_unix: 0,
        flags: LABEL_FLAG_ATOMIC_WAL,
    };

    let array = run_async(ChipArray::<_, 4>::mount(
        env.make_bank::<4>(ChipSpec::MB85RS256B),
        init,
        false,
    ))
    .unwrap();
    let mut wal = AtomicBlockStore::new(array);
    run_async(wal.initialize()).unwrap();
    run_async(format_fat12(&mut wal, DEFAULT_VOLUME_LABEL)).unwrap();

    let mut cached = CachedBlockStore::<_, 8, 16>::new(wal);
    run_async(cached.warm_pinned()).unwrap();

    let spi_reads_before = env.state.borrow().read_calls;
    let mut mbr = [0u8; BLOCK_SIZE];
    let mut vbr = [0u8; BLOCK_SIZE];
    run_async(cached.read_blocks(0, &mut mbr)).unwrap();
    run_async(cached.read_blocks(1, &mut vbr)).unwrap();

    assert_eq!(&mbr[510..512], &[0x55, 0xAA]);
    assert_eq!(&vbr[54..62], b"FAT12   ");
    assert_eq!(
        env.state.borrow().read_calls,
        spi_reads_before,
        "MBR and VBR reads must incur zero SPI bus transactions after warm_pinned"
    );
}
