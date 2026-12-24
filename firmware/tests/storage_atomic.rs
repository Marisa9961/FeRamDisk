#![cfg(not(feature = "hardware"))]

mod common;

use std::cell::RefCell;
use std::rc::Rc;

use common::{run_async, MockChipModel, MockSpiEnv};
use feramdisk_firmware::driver::ChipSpec;
use feramdisk_firmware::storage::array::InitParams;
use feramdisk_firmware::storage::fat12::DEFAULT_VOLUME_LABEL;
use feramdisk_firmware::storage::{
    crc32, format_fat12, ArrayStatus, AtomicBlockStore, BlockDevice, ByteAddressableBlockDevice,
    ChipArray, ChipLabel, StorageError, BLOCK_SIZE, LABEL_FLAG_ATOMIC_WAL,
};

#[derive(Clone, Debug, Eq, PartialEq)]
enum Op {
    ReadBlocks { lba: u32, count: usize },
    WriteBlocks { lba: u32, count: usize },
    ReadBytes { lba: u32, offset: usize, len: usize },
    WriteBytes { lba: u32, offset: usize, data: Vec<u8> },
}

#[derive(Clone)]
struct RecordingBackend {
    inner: Rc<RefCell<RecordingInner>>,
}

struct RecordingInner {
    blocks: Vec<[u8; BLOCK_SIZE]>,
    write_protected: bool,
    ops: Vec<Op>,
}

impl RecordingBackend {
    fn new(block_count: usize) -> Self {
        Self {
            inner: Rc::new(RefCell::new(RecordingInner {
                blocks: vec![[0u8; BLOCK_SIZE]; block_count],
                write_protected: false,
                ops: Vec::new(),
            })),
        }
    }

    fn set_write_protected(&self, wp: bool) {
        self.inner.borrow_mut().write_protected = wp;
    }

    fn set_block(&self, lba: u32, data: [u8; BLOCK_SIZE]) {
        self.inner.borrow_mut().blocks[lba as usize] = data;
    }

    fn block(&self, lba: u32) -> [u8; BLOCK_SIZE] {
        self.inner.borrow().blocks[lba as usize]
    }

    fn set_bytes(&self, lba: u32, offset: usize, data: &[u8]) {
        self.inner.borrow_mut().blocks[lba as usize][offset..offset + data.len()]
            .copy_from_slice(data);
    }

    fn byte(&self, lba: u32, offset: usize) -> u8 {
        self.inner.borrow().blocks[lba as usize][offset]
    }

    fn ops(&self) -> Vec<Op> {
        self.inner.borrow().ops.clone()
    }

    fn clear_ops(&self) {
        self.inner.borrow_mut().ops.clear();
    }
}

impl BlockDevice for RecordingBackend {
    fn block_count(&self) -> u32 {
        self.inner.borrow().blocks.len() as u32
    }

    fn is_write_protected(&self) -> bool {
        self.inner.borrow().write_protected
    }

    async fn read_blocks(&mut self, lba: u32, buf: &mut [u8]) -> Result<(), StorageError> {
        let count = buf.len() / BLOCK_SIZE;
        let mut st = self.inner.borrow_mut();
        st.ops.push(Op::ReadBlocks { lba, count });
        for (i, dst) in buf.as_chunks_mut::<BLOCK_SIZE>().0.iter_mut().enumerate() {
            dst.copy_from_slice(&st.blocks[lba as usize + i]);
        }
        Ok(())
    }

    async fn write_blocks(&mut self, lba: u32, data: &[u8]) -> Result<(), StorageError> {
        let count = data.len() / BLOCK_SIZE;
        let mut st = self.inner.borrow_mut();
        st.ops.push(Op::WriteBlocks { lba, count });
        if st.write_protected {
            return Err(StorageError::WriteProtected);
        }
        for (i, src) in data.as_chunks::<BLOCK_SIZE>().0.iter().enumerate() {
            st.blocks[lba as usize + i].copy_from_slice(src);
        }
        Ok(())
    }
}

impl ByteAddressableBlockDevice for RecordingBackend {
    async fn read_block_bytes(
        &mut self,
        lba: u32,
        offset_in_block: usize,
        out: &mut [u8],
    ) -> Result<(), StorageError> {
        let mut st = self.inner.borrow_mut();
        st.ops.push(Op::ReadBytes {
            lba,
            offset: offset_in_block,
            len: out.len(),
        });
        out.copy_from_slice(&st.blocks[lba as usize][offset_in_block..offset_in_block + out.len()]);
        Ok(())
    }

    async fn write_block_bytes(
        &mut self,
        lba: u32,
        offset_in_block: usize,
        data: &[u8],
    ) -> Result<(), StorageError> {
        let mut st = self.inner.borrow_mut();
        st.ops.push(Op::WriteBytes {
            lba,
            offset: offset_in_block,
            data: data.to_vec(),
        });
        if st.write_protected {
            return Err(StorageError::WriteProtected);
        }
        st.blocks[lba as usize][offset_in_block..offset_in_block + data.len()]
            .copy_from_slice(data);
        Ok(())
    }
}

fn encode_wal_meta(target_lba: u32, shadow_crc: u32) -> [u8; 16] {
    let mut meta = [0u8; 16];
    meta[0..4].copy_from_slice(b"FWAL");
    meta[4..8].copy_from_slice(&target_lba.to_le_bytes());
    meta[8..12].copy_from_slice(&shadow_crc.to_le_bytes());
    let mcrc = crc32(&meta[0..12]);
    meta[12..16].copy_from_slice(&mcrc.to_le_bytes());
    meta
}

#[test]
fn atomic_write_executes_exact_5_step_single_byte_commit_sequence() {
    let backend = RecordingBackend::new(16);
    let mut store = AtomicBlockStore::new(backend.clone());
    assert_eq!(store.block_count(), 14);
    assert_eq!(store.header_lba(), 14);
    assert_eq!(store.shadow_lba(), 15);

    run_async(store.initialize()).unwrap();
    backend.clear_ops();

    let sector = [0x6Bu8; BLOCK_SIZE];
    run_async(store.write_blocks(3, &sector)).unwrap();

    let ops = backend.ops();
    assert_eq!(ops.len(), 5, "atomic write must be exactly 5 ops: {:?}", ops);
    assert_eq!(ops[0], Op::WriteBlocks { lba: 15, count: 1 }); // 1. Shadow 512B
    assert!(matches!(ops[1], Op::WriteBytes { lba: 14, offset: 0, ref data } if data.len() == 16)); // 2. Meta 16B
    assert_eq!(
        ops[2],
        Op::WriteBytes {
            lba: 14,
            offset: 16,
            data: vec![0xA5],
        }
    ); // 3. Single-byte atomic commit!
    assert_eq!(ops[3], Op::WriteBlocks { lba: 3, count: 1 }); // 4. Target 512B
    assert_eq!(
        ops[4],
        Op::WriteBytes {
            lba: 14,
            offset: 16,
            data: vec![0x00],
        }
    ); // 5. Single-byte clean!

    assert_eq!(backend.block(3), sector);
    assert_eq!(backend.byte(14, 16), 0x00);
}

#[test]
fn power_loss_before_commit_preserves_old_sector() {
    let backend = RecordingBackend::new(16);
    backend.set_block(2, [0x11; BLOCK_SIZE]); // Old intact sector

    // Simulate power lost after shadow + meta were written, BEFORE byte 16 was flipped to 0xA5.
    let new_sector = [0x99; BLOCK_SIZE];
    backend.set_block(15, new_sector);
    backend.set_bytes(14, 0, &encode_wal_meta(2, crc32(&new_sector)));
    backend.set_bytes(14, 16, &[0x00]); // Still CLEAN

    let mut store = AtomicBlockStore::new(backend.clone());
    run_async(store.initialize()).unwrap();

    assert_eq!(backend.block(2), [0x11; BLOCK_SIZE]);
}

#[test]
fn power_loss_mid_torn_target_write_replays_complete_new_sector() {
    let backend = RecordingBackend::new(16);

    // Simulate torn target write: half new, half old, while commit_flag == 0xA5.
    let new_sector = [0xAB; BLOCK_SIZE];
    let mut torn = [0x11; BLOCK_SIZE];
    torn[..200].copy_from_slice(&new_sector[..200]);

    backend.set_block(5, torn);
    backend.set_block(15, new_sector);
    backend.set_bytes(14, 0, &encode_wal_meta(5, crc32(&new_sector)));
    backend.set_bytes(14, 16, &[0xA5]);

    let mut store = AtomicBlockStore::new(backend.clone());
    run_async(store.initialize()).unwrap();

    // Target sector must be completely healed from shadow, and commit flag cleared.
    assert_eq!(backend.block(5), new_sector);
    assert_eq!(backend.byte(14, 16), 0x00);
}

#[test]
fn corrupted_shadow_or_meta_crc_discards_without_corrupting_target() {
    let backend = RecordingBackend::new(16);
    backend.set_block(4, [0x22; BLOCK_SIZE]);
    backend.set_block(15, [0xEE; BLOCK_SIZE]);
    backend.set_bytes(14, 0, &encode_wal_meta(4, 0xDEAD_BEEF)); // Wrong shadow CRC
    backend.set_bytes(14, 16, &[0xA5]);

    let mut store = AtomicBlockStore::new(backend.clone());
    run_async(store.initialize()).unwrap();

    assert_eq!(backend.block(4), [0x22; BLOCK_SIZE]);
    assert_eq!(backend.byte(14, 16), 0x00);
}

#[test]
fn read_only_rescue_serves_committed_shadow_with_zero_media_writes() {
    let backend = RecordingBackend::new(16);
    let committed = [0x7Du8; BLOCK_SIZE];
    backend.set_block(3, [0x11; BLOCK_SIZE]); // Stale/torn target
    backend.set_block(15, committed);
    backend.set_bytes(14, 0, &encode_wal_meta(3, crc32(&committed)));
    backend.set_bytes(14, 16, &[0xA5]);
    backend.set_write_protected(true);
    backend.clear_ops();

    let mut store = AtomicBlockStore::new(backend.clone());
    run_async(store.initialize()).expect("RO init must succeed without writing");

    // Multi-block read spanning LBA 2..5 must transparently overlay LBA 3 from shadow!
    let mut buf = [0u8; 3 * BLOCK_SIZE];
    run_async(store.read_blocks(2, &mut buf)).unwrap();
    assert_eq!(&buf[0..BLOCK_SIZE], &[0x00; BLOCK_SIZE]);
    assert_eq!(&buf[BLOCK_SIZE..2 * BLOCK_SIZE], &committed);
    assert_eq!(&buf[2 * BLOCK_SIZE..3 * BLOCK_SIZE], &[0x00; BLOCK_SIZE]);

    // Zero writes must have been sent to the write-protected backend!
    assert!(
        !backend
            .ops()
            .iter()
            .any(|op| matches!(op, Op::WriteBlocks { .. } | Op::WriteBytes { .. })),
        "read-only mode must never write to media"
    );
    assert_eq!(
        run_async(store.write_blocks(0, &[0u8; BLOCK_SIZE])),
        Err(StorageError::WriteProtected)
    );
}

#[test]
fn full_stack_tail_wal_keeps_mbr_at_chip0_offset_zero_and_never_overwrites_user_format() {
    let env = MockSpiEnv::new(vec![MockChipModel::mb85rs256b(0x00); 4]);
    let init = InitParams {
        volume_uuid: [0x42; 16],
        volume_name: ChipLabel::format_volume_name("ARCHIVE_2026"),
        timestamp_unix: 0,
        flags: LABEL_FLAG_ATOMIC_WAL,
    };

    // First boot on blank media -> formats FAT12 cleanly.
    {
        let array = run_async(ChipArray::<_, 4>::mount(
            env.make_bank::<4>(ChipSpec::MB85RS256B),
            init,
            false,
        ))
        .unwrap();
        assert_eq!(array.status(), ArrayStatus::FreshlyInitialized);

        let mut store = AtomicBlockStore::new(array);
        assert_eq!(store.block_count(), 250); // 256 - 4 labels - 2 WAL = 250 blocks (125 KiB)
        run_async(store.initialize()).unwrap();
        run_async(format_fat12(&mut store, DEFAULT_VOLUME_LABEL)).unwrap();

        // Raw Chip 0 byte 0x0000 MUST be MBR (0x55AA at 0x1FE), and 0x0200 MUST be FAT12 VBR!
        let chip0 = env.chip_bytes(0);
        assert_eq!(&chip0[510..512], &[0x55, 0xAA]);
        assert_eq!(&chip0[512 + 54..512 + 62], b"FAT12   ");

        // Now simulate a user reformatting the disk on Windows with custom superfloppy / raw data!
        let mut custom_sector0 = [0x3Cu8; BLOCK_SIZE];
        custom_sector0[0..12].copy_from_slice(b"CUSTOM_USER!");
        run_async(store.write_blocks(0, &custom_sector0)).unwrap();
    }

    // Second boot (even after shuffling all 4 chips!) MUST NOT overwrite user's custom sector 0!
    env.permute_chips(&[2, 0, 3, 1]);
    let array2 = run_async(ChipArray::<_, 4>::mount(
        env.make_bank::<4>(ChipSpec::MB85RS256B),
        init,
        false,
    ))
    .unwrap();
    assert_eq!(array2.status(), ArrayStatus::Healthy { reordered: true });

    let mut store2 = AtomicBlockStore::new(array2);
    run_async(store2.initialize()).unwrap();

    let mut readback = [0u8; BLOCK_SIZE];
    run_async(store2.read_blocks(0, &mut readback)).unwrap();
    assert_eq!(&readback[0..12], b"CUSTOM_USER!");
}
