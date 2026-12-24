#![cfg(not(feature = "hardware"))]

mod common;

use common::{run_async, MockChipModel, MockSpiEnv};
use feramdisk_firmware::driver::ChipSpec;
use feramdisk_firmware::storage::array::{
    InitParams, LABEL_SLOT_A_OFFSET, LABEL_SLOT_B_OFFSET,
};
use feramdisk_firmware::storage::{
    ArrayMountError, ArrayStatus, BlockDevice, ChipArray, ChipLabel, StorageError, BLOCK_SIZE,
    LABEL_FLAG_ATOMIC_WAL, LABEL_SIZE,
};

const TAIL_OFFSET: usize = 32 * 1024 - BLOCK_SIZE;

fn sample_init(uuid_byte: u8) -> InitParams {
    InitParams {
        volume_uuid: [uuid_byte; 16],
        volume_name: ChipLabel::format_volume_name("COLD_ARCHIVE_01"),
        timestamp_unix: 0,
        flags: LABEL_FLAG_ATOMIC_WAL,
    }
}

#[test]
fn blank_chips_00_and_ff_initialize_dual_tail_labels_and_ascii_name() {
    for fill in [0x00u8, 0xFFu8] {
        let env = MockSpiEnv::new(vec![MockChipModel::mb85rs256b(fill); 4]);
        let bank = env.make_bank::<4>(ChipSpec::MB85RS256B);

        let array = run_async(ChipArray::<_, 4>::mount(bank, sample_init(0xA1), false))
            .expect("blank mount failed");

        assert_eq!(array.status(), ArrayStatus::FreshlyInitialized);
        assert_eq!(array.block_count(), 4 * 63);
        assert!(!array.is_write_protected());
        assert_eq!(array.volume_name(), b"COLD_ARCHIVE_01 ");

        // Verify both A and B copies in each chip's tail sector decode cleanly.
        for slot in 0..4 {
            let raw = env.chip_bytes(slot);
            let a: [u8; LABEL_SIZE] = raw
                [TAIL_OFFSET + LABEL_SLOT_A_OFFSET..TAIL_OFFSET + LABEL_SLOT_A_OFFSET + LABEL_SIZE]
                .try_into()
                .unwrap();
            let b: [u8; LABEL_SIZE] = raw
                [TAIL_OFFSET + LABEL_SLOT_B_OFFSET..TAIL_OFFSET + LABEL_SLOT_B_OFFSET + LABEL_SIZE]
                .try_into()
                .unwrap();
            let la = ChipLabel::decode(&a).expect("Slot A valid");
            let lb = ChipLabel::decode(&b).expect("Slot B valid");
            assert_eq!(la, lb);
            assert_eq!(la.chip_index, slot as u8);
            assert_eq!(la.total_chips, 4);
            assert_eq!(la.data_start_offset, 0);
            assert_eq!(la.data_sectors_per_chip, 63);
            assert_eq!(&a[0..8], b"FERAMDK1");
            assert_eq!(&a[0x18..0x28], b"COLD_ARCHIVE_01 ");
        }
    }
}

fn all_permutations_4() -> Vec<[usize; 4]> {
    let mut out = Vec::new();
    for a in 0..4 {
        for b in 0..4 {
            if b == a {
                continue;
            }
            for c in 0..4 {
                if c == a || c == b {
                    continue;
                }
                let d = 6 - a - b - c;
                out.push([a, b, c, d]);
            }
        }
    }
    assert_eq!(out.len(), 24);
    out
}

#[test]
fn all_24_chip_permutations_auto_assemble_and_preserve_data() {
    let env = MockSpiEnv::new(vec![MockChipModel::mb85rs256b(0x00); 4]);
    let mut array = run_async(ChipArray::<_, 4>::mount(
        env.make_bank::<4>(ChipSpec::MB85RS256B),
        sample_init(0x55),
        false,
    ))
    .unwrap();

    // Write unique deterministic data across ALL 252 logical sectors.
    for lba in 0..array.block_count() {
        let mut block = [0u8; BLOCK_SIZE];
        block[0..4].copy_from_slice(&lba.to_le_bytes());
        block[508..512].copy_from_slice(&(!lba).to_le_bytes());
        run_async(array.write_blocks(lba, &block)).unwrap();
    }

    // Verify zero-offset property: Logical LBA 0 is physically at Chip 0 byte 0x0000.
    assert_eq!(&env.chip_bytes(0)[0..4], &0u32.to_le_bytes());

    let snapshot_chips: Vec<MockChipModel> = env.state.borrow().chips.clone();

    // Exhaustively test every single one of the 4! = 24 physical slot shuffles!
    for perm in all_permutations_4() {
        let shuffled = vec![
            snapshot_chips[perm[0]].clone(),
            snapshot_chips[perm[1]].clone(),
            snapshot_chips[perm[2]].clone(),
            snapshot_chips[perm[3]].clone(),
        ];
        let perm_env = MockSpiEnv::new(shuffled);
        let mut mounted = run_async(ChipArray::<_, 4>::mount(
            perm_env.make_bank::<4>(ChipSpec::MB85RS256B),
            sample_init(0xEE), // Different init UUID must be ignored for existing array!
            false,
        ))
        .expect("reordered array must auto-assemble");

        let expected_reordered = perm != [0, 1, 2, 3];
        assert_eq!(
            mounted.status(),
            ArrayStatus::Healthy {
                reordered: expected_reordered,
            }
        );
        assert_eq!(mounted.volume_uuid(), &[0x55; 16]);

        // Spot-check first & last sector of every logical chip plus cross-chip multi-block read.
        for lba in [0u32, 62, 63, 125, 126, 188, 189, 251] {
            let mut got = [0u8; BLOCK_SIZE];
            run_async(mounted.read_blocks(lba, &mut got)).unwrap();
            assert_eq!(&got[0..4], &lba.to_le_bytes());
            assert_eq!(&got[508..512], &(!lba).to_le_bytes());
        }

        let mut span = [0u8; 4 * BLOCK_SIZE];
        run_async(mounted.read_blocks(61, &mut span)).unwrap();
        for (i, chunk) in span.as_chunks::<BLOCK_SIZE>().0.iter().enumerate() {
            let lba = 61 + i as u32;
            assert_eq!(&chunk[0..4], &lba.to_le_bytes());
        }
    }
}

#[test]
fn single_ab_mirror_corruption_self_heals_on_mount() {
    let env = MockSpiEnv::new(vec![MockChipModel::mb85rs256b(0x00); 4]);
    let _ = run_async(ChipArray::<_, 4>::mount(
        env.make_bank::<4>(ChipSpec::MB85RS256B),
        sample_init(0x22),
        false,
    ))
    .unwrap();

    // Corrupt Slot A on chip 1 and Slot B on chip 3.
    env.set_chip_bytes(1, TAIL_OFFSET + LABEL_SLOT_A_OFFSET, &[0xFF; 16]);
    env.set_chip_bytes(3, TAIL_OFFSET + LABEL_SLOT_B_OFFSET, &[0x00; 16]);

    let mounted = run_async(ChipArray::<_, 4>::mount(
        env.make_bank::<4>(ChipSpec::MB85RS256B),
        sample_init(0x99),
        false,
    ))
    .expect("mirror corruption must recover");
    assert_eq!(mounted.status(), ArrayStatus::Healthy { reordered: false });

    // Both corrupted mirrors should now be repaired!
    for slot in [1usize, 3] {
        let raw = env.chip_bytes(slot);
        let a: [u8; LABEL_SIZE] = raw
            [TAIL_OFFSET + LABEL_SLOT_A_OFFSET..TAIL_OFFSET + LABEL_SLOT_A_OFFSET + LABEL_SIZE]
            .try_into()
            .unwrap();
        let b: [u8; LABEL_SIZE] = raw
            [TAIL_OFFSET + LABEL_SLOT_B_OFFSET..TAIL_OFFSET + LABEL_SLOT_B_OFFSET + LABEL_SIZE]
            .try_into()
            .unwrap();
        assert_eq!(ChipLabel::decode(&a), ChipLabel::decode(&b));
        assert!(ChipLabel::decode(&a).is_some());
    }
}

#[test]
fn one_chip_losing_both_labels_mounts_degraded_read_only_rescue() {
    let env = MockSpiEnv::new(vec![MockChipModel::mb85rs256b(0x00); 4]);
    let mut array = run_async(ChipArray::<_, 4>::mount(
        env.make_bank::<4>(ChipSpec::MB85RS256B),
        sample_init(0x77),
        false,
    ))
    .unwrap();

    let marker = [0xC3u8; BLOCK_SIZE];
    run_async(array.write_blocks(130, &marker)).unwrap(); // Logical chip 2, sector 4

    // Wipe BOTH label copies on logical chip 2, then shuffle slots!
    env.set_chip_bytes(2, TAIL_OFFSET, &[0x00; BLOCK_SIZE]);
    env.permute_chips(&[3, 2, 0, 1]); // damaged logical chip 2 is now in physical slot 1!

    let mut rescued = run_async(ChipArray::<_, 4>::mount(
        env.make_bank::<4>(ChipSpec::MB85RS256B),
        sample_init(0x99),
        false,
    ))
    .expect("1 damaged chip must mount degraded read-only");

    assert_eq!(
        rescued.status(),
        ArrayStatus::DegradedReadOnly {
            damaged_slot: 1,
            inferred_index: 2,
        }
    );
    assert!(rescued.is_write_protected());

    // User data on the damaged chip is still completely readable!
    let mut got = [0u8; BLOCK_SIZE];
    run_async(rescued.read_blocks(130, &mut got)).unwrap();
    assert_eq!(got, marker);

    // Writes are strictly blocked to prevent secondary data corruption.
    assert_eq!(
        run_async(rescued.write_blocks(130, &[0x11; BLOCK_SIZE])),
        Err(StorageError::WriteProtected)
    );
}

#[test]
fn unlabelled_non_blank_or_two_damaged_chips_never_auto_format() {
    // Case 1: Unlabelled chips holding raw user data (0 valid labels).
    let env = MockSpiEnv::new(vec![MockChipModel::mb85rs256b(0x00); 4]);
    env.set_chip_bytes(0, 0, b"IMPORTANT_RAW_DATA");

    let err = run_async(ChipArray::<_, 4>::mount(
        env.make_bank::<4>(ChipSpec::MB85RS256B),
        sample_init(0x11),
        false,
    ))
    .err()
    .expect("must refuse auto-format on non-blank unlabelled media");
    assert_eq!(err, ArrayMountError::UnrecoverableCorruption { valid_labels: 0 });
    // Raw data untouched!
    assert_eq!(&env.chip_bytes(0)[0..18], b"IMPORTANT_RAW_DATA");

    // Case 2: 2 chips lost both labels.
    let env2 = MockSpiEnv::new(vec![MockChipModel::mb85rs256b(0x00); 4]);
    let _ = run_async(ChipArray::<_, 4>::mount(
        env2.make_bank::<4>(ChipSpec::MB85RS256B),
        sample_init(0x33),
        false,
    ))
    .unwrap();
    env2.set_chip_bytes(0, TAIL_OFFSET, &[0x00; BLOCK_SIZE]);
    env2.set_chip_bytes(1, TAIL_OFFSET, &[0x00; BLOCK_SIZE]);

    let err2 = run_async(ChipArray::<_, 4>::mount(
        env2.make_bank::<4>(ChipSpec::MB85RS256B),
        sample_init(0x44),
        false,
    ))
    .err()
    .expect("2 damaged labels must fail mount");
    assert_eq!(err2, ArrayMountError::UnrecoverableCorruption { valid_labels: 2 });
}

#[test]
fn mixed_volume_uuids_and_duplicate_indices_are_rejected() {
    let env_a = MockSpiEnv::new(vec![MockChipModel::mb85rs256b(0x00); 4]);
    let _ = run_async(ChipArray::<_, 4>::mount(
        env_a.make_bank::<4>(ChipSpec::MB85RS256B),
        sample_init(0xAA),
        false,
    ))
    .unwrap();

    let env_b = MockSpiEnv::new(vec![MockChipModel::mb85rs256b(0x00); 4]);
    let _ = run_async(ChipArray::<_, 4>::mount(
        env_b.make_bank::<4>(ChipSpec::MB85RS256B),
        sample_init(0xBB),
        false,
    ))
    .unwrap();

    // Mix chip 3 from disk B into disk A -> MixedVolumes!
    let mixed = vec![
        env_a.state.borrow().chips[0].clone(),
        env_a.state.borrow().chips[1].clone(),
        env_a.state.borrow().chips[2].clone(),
        env_b.state.borrow().chips[3].clone(),
    ];
    let mixed_env = MockSpiEnv::new(mixed);
    assert_eq!(
        run_async(ChipArray::<_, 4>::mount(
            mixed_env.make_bank::<4>(ChipSpec::MB85RS256B),
            sample_init(0xCC),
            false,
        ))
        .err(),
        Some(ArrayMountError::MixedVolumes)
    );

    // Duplicate chip 0 from disk A -> DuplicateChipIndex(0)!
    let dup = vec![
        env_a.state.borrow().chips[0].clone(),
        env_a.state.borrow().chips[0].clone(),
        env_a.state.borrow().chips[2].clone(),
        env_a.state.borrow().chips[3].clone(),
    ];
    let dup_env = MockSpiEnv::new(dup);
    assert_eq!(
        run_async(ChipArray::<_, 4>::mount(
            dup_env.make_bank::<4>(ChipSpec::MB85RS256B),
            sample_init(0xCC),
            false,
        ))
        .err(),
        Some(ArrayMountError::DuplicateChipIndex(0))
    );
}
