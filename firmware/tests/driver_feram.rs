#![cfg(not(feature = "hardware"))]

mod common;

use std::future::Future;
use std::pin::pin;
use std::task::{Context, Poll, Waker};

use common::{run_async, MockChipModel, MockSpiEnv};
use feramdisk_firmware::driver::{ChipBank, ChipProbe, ChipSpec, FeRamError};

#[test]
fn mb85rs256b_4byte_rdid_and_probe_all_succeeds() {
    let env = MockSpiEnv::new(vec![
        MockChipModel::mb85rs256b(0x00),
        MockChipModel::mb85rs256b(0x00),
        MockChipModel::mb85rs256b(0x00),
        MockChipModel::mb85rs256b(0x00),
    ]);
    let mut bank = env.make_bank::<4>(ChipSpec::MB85RS256B);

    let probes = run_async(bank.probe_all()).expect("probe_all must succeed");
    assert_eq!(probes, [ChipProbe::VerifiedId([0x04, 0x7F, 0x05, 0x09]); 4]);
    assert_eq!(env.active_cs_mask(), 0);
    assert!(!env.contention_detected());
}

#[test]
fn mb85rs256a_legacy_without_rdid_passes_non_destructive_wel_probe() {
    let mut chip = MockChipModel::mb85rs256a(0x5A);
    chip.memory[32 * 1024 - 1] = 0xDE;
    let env = MockSpiEnv::new(vec![chip]);
    let mut bank = env.make_bank::<1>(ChipSpec::MB85RS256B);

    let probe = run_async(bank.probe_slot(0)).expect("MB85RS256A should pass WEL probe");
    assert_eq!(probe, ChipProbe::VerifiedLegacy);
    // Probe must not alter any memory byte.
    assert_eq!(env.chip_bytes(0)[32 * 1024 - 1], 0xDE);
    assert_eq!(env.chip_bytes(0)[0], 0x5A);
}

#[test]
fn dead_or_missing_chip_fails_probe() {
    let env = MockSpiEnv::new(vec![
        MockChipModel::mb85rs256b(0x00),
        MockChipModel::dead(),
    ]);
    let mut bank = env.make_bank::<2>(ChipSpec::MB85RS256B);

    let err = run_async(bank.probe_all()).expect_err("dead slot 1 must fail probe");
    assert_eq!(
        err,
        FeRamError::ProbeFailed {
            slot: 1,
            id: [0xFF; 4],
        }
    );
}

#[test]
fn wrong_density_chip_fails_probe() {
    let env = MockSpiEnv::new(vec![MockChipModel::mb85rs2mt(0x00)]);
    let mut bank = env.make_bank::<1>(ChipSpec::MB85RS256B);

    let err = run_async(bank.probe_slot(0)).expect_err("2MT chip must fail 256B probe");
    assert_eq!(
        err,
        FeRamError::ProbeFailed {
            slot: 0,
            id: [0x04, 0x7F, 0x48, 0x03],
        }
    );
}

#[test]
fn read_write_roundtrip_on_16bit_and_24bit_chips() {
    // 16-bit addressing (MB85RS256B)
    let env16 = MockSpiEnv::new(vec![MockChipModel::mb85rs256b(0x00); 2]);
    let mut bank16 = env16.make_bank::<2>(ChipSpec::MB85RS256B);

    let payload = [0xA7u8; 512];
    run_async(async {
        bank16.write_chip(1, 0x7E00, &payload).await.unwrap();
        let mut out = [0u8; 512];
        bank16.read_chip(1, 0x7E00, &mut out).await.unwrap();
        assert_eq!(out, payload);
    });
    assert!(!env16.contention_detected());

    // 24-bit addressing (MB85RS2MT) past 64 KiB boundary
    let env24 = MockSpiEnv::new(vec![MockChipModel::mb85rs2mt(0x00)]);
    let mut bank24 = env24.make_bank::<1>(ChipSpec::MB85RS2MT);
    run_async(async {
        bank24.write_chip(0, 0x2_4000, b"HELLO_24BIT").await.unwrap();
        let mut out = [0u8; 11];
        bank24.read_chip(0, 0x2_4000, &mut out).await.unwrap();
        assert_eq!(&out, b"HELLO_24BIT");
    });
}

#[test]
fn out_of_range_and_invalid_slot_are_rejected() {
    let env = MockSpiEnv::new(vec![MockChipModel::mb85rs256b(0x00)]);
    let mut bank = env.make_bank::<1>(ChipSpec::MB85RS256B);

    run_async(async {
        assert_eq!(
            bank.write_chip(1, 0, &[1, 2, 3]).await,
            Err(FeRamError::InvalidSlot)
        );
        assert_eq!(
            bank.read_chip(0, 32 * 1024 - 2, &mut [0u8; 4]).await,
            Err(FeRamError::OutOfRange)
        );
    });
}

#[test]
fn cancelling_in_flight_write_releases_cs_via_raii_guard() {
    let env = MockSpiEnv::new(vec![
        MockChipModel::mb85rs256b(0x00),
        MockChipModel::mb85rs256b(0x00),
    ]);
    let mut bank = env.make_bank::<2>(ChipSpec::MB85RS256B);

    // Yield right in the middle of the first SPI write (while CS0 is LOW!).
    env.state.borrow_mut().yield_once_on_write = true;

    {
        let mut cx = Context::from_waker(Waker::noop());
        let mut fut = pin!(bank.write_chip(0, 0, &[0x42; 16]));
        assert!(matches!(fut.as_mut().poll(&mut cx), Poll::Pending));
        // CS0 is actively selected while future is suspended.
        assert_eq!(env.active_cs_mask(), 0b01);
        // Dropping `fut` here simulates async cancellation (`select` winning another branch).
    }

    // RAII CsGuard must have pulled CS0 HIGH on drop!
    assert_eq!(env.active_cs_mask(), 0);

    // Subsequent operation on slot 1 must succeed with ZERO bus contention.
    run_async(async {
        bank.write_chip(1, 0, &[0x99; 8]).await.unwrap();
        let mut out = [0u8; 8];
        bank.read_chip(1, 0, &mut out).await.unwrap();
        assert_eq!(out, [0x99; 8]);
    });
    assert!(!env.contention_detected());
}
