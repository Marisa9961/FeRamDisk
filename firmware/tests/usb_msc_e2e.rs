#![cfg(not(feature = "hardware"))]

mod common;

use embassy_futures::select::{select, Either};
use embassy_time::{Duration, Timer};
use embassy_usb::driver::{Event, Speed};

use common::{
    run_async, test_lock, ControlReply, MockChipModel, MockSpiEnv, MockUsbDriver, MockUsbHost,
};
use feramdisk_firmware::driver::ChipSpec;
use feramdisk_firmware::storage::array::InitParams;
use feramdisk_firmware::storage::fat12::DEFAULT_VOLUME_LABEL;
use feramdisk_firmware::storage::{
    format_fat12, AtomicBlockStore, BlockDevice, ChipArray, ChipLabel, BLOCK_SIZE,
    LABEL_FLAG_ATOMIC_WAL,
};
use feramdisk_firmware::usb::{
    run_msc, MscBuffers, MscDeviceInfo, UsbExitReason, MSOS_VENDOR_CODE,
};

const TEST_SERIAL: &str = "0123456789ABCDEF01234567"; // 24 uppercase hex chars (BOT §4.1.1)

fn cbw(tag: u32, data_len: u32, flags: u8, cdb: &[u8]) -> Vec<u8> {
    let mut pkt = vec![0u8; 31];
    pkt[0..4].copy_from_slice(&0x4342_5355u32.to_le_bytes());
    pkt[4..8].copy_from_slice(&tag.to_le_bytes());
    pkt[8..12].copy_from_slice(&data_len.to_le_bytes());
    pkt[12] = flags;
    pkt[13] = 0; // LUN 0
    pkt[14] = cdb.len() as u8;
    pkt[15..15 + cdb.len()].copy_from_slice(cdb);
    pkt
}

fn parse_csw(pkt: &[u8]) -> Option<(u32, u32, u8)> {
    if pkt.len() != 13 {
        return None;
    }
    if u32::from_le_bytes([pkt[0], pkt[1], pkt[2], pkt[3]]) != 0x5342_5355 {
        return None;
    }
    let tag = u32::from_le_bytes([pkt[4], pkt[5], pkt[6], pkt[7]]);
    let residue = u32::from_le_bytes([pkt[8], pkt[9], pkt[10], pkt[11]]);
    Some((tag, residue, pkt[12]))
}

fn setup_enumerate(host: &MockUsbHost) {
    host.push_event(Event::PowerDetected);
    host.push_event(Event::Reset(Speed::Full));
    // SET_ADDRESS(5)
    host.push_setup([0x00, 0x05, 5, 0, 0, 0, 0, 0]);
    // GET_DESCRIPTOR(Device)
    host.push_setup([0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 18, 0]);
    // GET_DESCRIPTOR(String #3 = Serial Number)
    host.push_setup([0x80, 0x06, 0x03, 0x03, 0x09, 0x04, 64, 0]);
    // SET_CONFIGURATION(1)
    host.push_setup([0x00, 0x09, 1, 0, 0, 0, 0, 0]);
    // Class GET_MAX_LUN (0xFE)
    host.push_setup([0xA1, 0xFE, 0, 0, 0, 0, 1, 0]);
}

async fn yield_ticks(ms: u64) {
    Timer::after(Duration::from_millis(ms)).await;
}

fn build_fresh_storage(env: &MockSpiEnv) -> AtomicBlockStore<ChipArray<feramdisk_firmware::driver::FeRamBank<common::MockSpiBus, common::MockCsPin, 4>, 4>> {
    let init = InitParams {
        volume_uuid: [0x19; 16],
        volume_name: ChipLabel::format_volume_name("FERAM_E2E"),
        timestamp_unix: 0,
        flags: LABEL_FLAG_ATOMIC_WAL,
    };
    let array = run_async(ChipArray::<_, 4>::mount(
        env.make_bank::<4>(ChipSpec::MB85RS256B),
        init,
        false,
    ))
    .unwrap();
    let mut store = AtomicBlockStore::new(array);
    run_async(store.initialize()).unwrap();
    run_async(format_fat12(&mut store, DEFAULT_VOLUME_LABEL)).unwrap();
    store
}

#[test]
fn e2e_enumeration_scsi_read_write_and_clean_eject_disables_usb() {
    let _guard = test_lock();

    let env = MockSpiEnv::new(vec![MockChipModel::mb85rs256b(0x00); 4]);
    let mut storage = build_fresh_storage(&env);
    let (driver, host) = MockUsbDriver::new();

    run_async(async {
        let mut buffers = MscBuffers::new();
        let info = MscDeviceInfo::default_with_serial(TEST_SERIAL);
        let device_fut = run_msc(driver, &mut storage, info, &mut buffers, 5);

        let host_fut = async {
            setup_enumerate(&host);
            yield_ticks(5).await;

            // Verify control responses from embassy-usb 0.7 Chapter 9 + MSC handler:
            assert_eq!(host.pop_control_reply(), Some(ControlReply::Accepted)); // SET_ADDRESS
            match host.pop_control_reply() {
                Some(ControlReply::DataIn(dev_desc, _)) => {
                    assert_eq!(dev_desc.len(), 18);
                    assert_eq!(dev_desc[1], 0x01); // DEVICE descriptor
                    assert_eq!(dev_desc[16], 0x03); // iSerialNumber = 3
                }
                other => panic!("unexpected device descriptor reply: {:?}", other),
            }
            match host.pop_control_reply() {
                Some(ControlReply::DataIn(str_desc, _)) => {
                    // Decode UTF-16LE serial string descriptor and verify 24-char BOT §4.1.1 compliance.
                    let utf16: Vec<u16> = str_desc[2..]
                        .as_chunks::<2>()
                        .0
                        .iter()
                        .map(|&c| u16::from_le_bytes(c))
                        .collect();
                    let serial = String::from_utf16(&utf16).unwrap();
                    assert_eq!(serial, TEST_SERIAL);
                }
                other => panic!("unexpected serial string reply: {:?}", other),
            }
            assert_eq!(host.pop_control_reply(), Some(ControlReply::Accepted)); // SET_CONFIGURATION
            assert_eq!(
                host.pop_control_reply(),
                Some(ControlReply::DataIn(vec![0], false)) // GET_MAX_LUN == 0
            );

            // 1. INQUIRY (standard 36B)
            host.push_bulk_out(1, cbw(1, 36, 0x80, &[0x12, 0, 0, 0, 36, 0]));
            yield_ticks(3).await;
            let pkts = host.take_bulk_in(1);
            assert_eq!(pkts.len(), 2);
            assert_eq!(&pkts[0].0[8..16], b"FeRam   ");
            assert_eq!(&pkts[0].0[16..32], b"FeRamDisk       ");
            assert_eq!(parse_csw(&pkts[1].0), Some((1, 0, 0)));

            // 2. INQUIRY EVPD=1 Page 0x00 (must return real VPD page list, NOT standard inquiry!)
            host.push_bulk_out(1, cbw(2, 16, 0x80, &[0x12, 0x01, 0x00, 0, 16, 0]));
            yield_ticks(3).await;
            let pkts = host.take_bulk_in(1);
            assert_eq!(pkts[0].0[1], 0x00); // Page code 0x00
            assert!(pkts[0].0[4..].contains(&0x80)); // Unit Serial Number VPD supported
            assert_eq!(parse_csw(&pkts.last().unwrap().0), Some((2, 16 - pkts[0].0.len() as u32, 0)));

            // 3. READ CAPACITY(10) -> last LBA = 249 (250 blocks), block size = 512
            host.push_bulk_out(1, cbw(3, 8, 0x80, &[0x25, 0, 0, 0, 0, 0, 0, 0, 0, 0]));
            yield_ticks(3).await;
            let pkts = host.take_bulk_in(1);
            assert_eq!(u32::from_be_bytes(pkts[0].0[0..4].try_into().unwrap()), 249);
            assert_eq!(u32::from_be_bytes(pkts[0].0[4..8].try_into().unwrap()), 512);
            assert_eq!(parse_csw(&pkts[1].0), Some((3, 0, 0)));

            // 4. Multi-block WRITE(10) spanning Chip 0 -> Chip 1 boundary (LBA 62..64, 2 blocks = 1024B)
            let mut write_payload = vec![0xD1u8; BLOCK_SIZE];
            write_payload.extend(vec![0xD2u8; BLOCK_SIZE]);
            host.push_bulk_out(
                1,
                cbw(4, 1024, 0x00, &[0x2A, 0, 0, 0, 0, 62, 0, 0, 2, 0]),
            );
            host.push_bulk_out(1, write_payload.clone());
            yield_ticks(5).await;
            let pkts = host.take_bulk_in(1);
            assert_eq!(parse_csw(&pkts[0].0), Some((4, 0, 0)));

            // 5. Multi-block READ(10) back across the chip boundary
            host.push_bulk_out(
                1,
                cbw(5, 1024, 0x80, &[0x28, 0, 0, 0, 0, 62, 0, 0, 2, 0]),
            );
            yield_ticks(5).await;
            let pkts = host.take_bulk_in(1);
            let mut data = Vec::new();
            for p in &pkts[..pkts.len() - 1] {
                data.extend_from_slice(&p.0);
            }
            assert_eq!(data, write_payload);
            assert_eq!(parse_csw(&pkts.last().unwrap().0), Some((5, 0, 0)));

            // 6. Unsupported SCSI opcode (0xFF) must NOT hang or deadlock!
            host.push_bulk_out(1, cbw(6, 36, 0x80, &[0xFF, 0, 0, 0, 0, 0]));
            yield_ticks(3).await;
            let pkts = host.take_bulk_in(1);
            // Expect clean ZLP + FAILED CSW (residue 36, status 1)
            assert!(pkts[0].0.is_empty());
            assert_eq!(parse_csw(&pkts[1].0), Some((6, 36, 1)));

            // Follow-up REQUEST SENSE -> ILLEGAL REQUEST (05h) / INVALID COMMAND OPCODE (20h)
            host.push_bulk_out(1, cbw(7, 18, 0x80, &[0x03, 0, 0, 0, 18, 0]));
            yield_ticks(3).await;
            let pkts = host.take_bulk_in(1);
            assert_eq!(pkts[0].0[2] & 0x0F, 0x05);
            assert_eq!(pkts[0].0[12], 0x20);
            assert_eq!(parse_csw(&pkts[1].0), Some((7, 0, 0)));

            // 7. START STOP UNIT (LoEj=1, Start=0 -> Eject!) must return PASSED and cleanly detach USB!
            host.push_bulk_out(1, cbw(8, 0, 0x00, &[0x1B, 0, 0, 0, 0x02, 0]));
            yield_ticks(20).await;
        };

        match select(device_fut, host_fut).await {
            Either::First(reason) => {
                assert_eq!(reason, UsbExitReason::Ejected);
            }
            Either::Second(()) => panic!("device_fut should have exited with UsbExitReason::Ejected"),
        }
    });

    // Verify PASSED CSW was sent for Eject AND USB bus was cleanly disabled (detached)!
    let final_pkts = host.take_bulk_in(1);
    assert_eq!(parse_csw(&final_pkts[0].0), Some((8, 0, 0)));
    assert!(host.is_bus_disabled(), "USB bus must be disabled after eject");
}

#[test]
fn e2e_degraded_read_only_rescue_reports_wp_and_blocks_writes() {
    let _guard = test_lock();

    let env = MockSpiEnv::new(vec![MockChipModel::mb85rs256b(0x00); 4]);
    {
        let mut store = build_fresh_storage(&env);
        let mut important = [0u8; BLOCK_SIZE];
        important[0..14].copy_from_slice(b"RESCUE_SECRET!");
        run_async(store.write_blocks(135, &important)).unwrap();
    }

    // Wipe BOTH tail label copies on chip 2 AND shuffle all 4 chips!
    env.set_chip_bytes(2, 32 * 1024 - BLOCK_SIZE, &[0x00; BLOCK_SIZE]);
    env.permute_chips(&[1, 3, 2, 0]);

    let init = InitParams {
        volume_uuid: [0x99; 16],
        volume_name: ChipLabel::format_volume_name("IGNORED"),
        timestamp_unix: 0,
        flags: LABEL_FLAG_ATOMIC_WAL,
    };
    let array = run_async(ChipArray::<_, 4>::mount(
        env.make_bank::<4>(ChipSpec::MB85RS256B),
        init,
        false,
    ))
    .unwrap();
    let mut store = AtomicBlockStore::new(array);
    run_async(store.initialize()).unwrap();
    assert!(store.is_write_protected());

    let (driver, host) = MockUsbDriver::new();

    run_async(async {
        let mut buffers = MscBuffers::new();
        let info = MscDeviceInfo::default_with_serial(TEST_SERIAL);
        let device_fut = run_msc(driver, &mut store, info, &mut buffers, 5);

        let host_fut = async {
            setup_enumerate(&host);
            yield_ticks(5).await;

            // MODE SENSE(6) must report Write Protect bit (0x80) in device-specific parameter byte 2!
            host.push_bulk_out(1, cbw(10, 4, 0x80, &[0x1A, 0, 0x3F, 0, 4, 0]));
            yield_ticks(3).await;
            let pkts = host.take_bulk_in(1);
            assert_eq!(pkts[0].0[2] & 0x80, 0x80, "MODE SENSE(6) must set WP bit");
            assert_eq!(parse_csw(&pkts[1].0), Some((10, 0, 0)));

            // READ(10) of LBA 135 (on the damaged shuffled chip!) recovers data intact!
            host.push_bulk_out(
                1,
                cbw(11, 512, 0x80, &[0x28, 0, 0, 0, 0, 135, 0, 0, 1, 0]),
            );
            yield_ticks(4).await;
            let pkts = host.take_bulk_in(1);
            assert_eq!(&pkts[0].0[0..14], b"RESCUE_SECRET!");
            assert_eq!(parse_csw(&pkts[1].0), Some((11, 0, 0)));

            // WRITE(10) must fail with DATA PROTECT (0x07 / 0x27) and leave media untouched!
            host.push_bulk_out(
                1,
                cbw(12, 512, 0x00, &[0x2A, 0, 0, 0, 0, 135, 0, 0, 1, 0]),
            );
            host.push_bulk_out(1, vec![0xFF; 512]);
            yield_ticks(4).await;
            let pkts = host.take_bulk_in(1);
            assert_eq!(parse_csw(&pkts[0].0), Some((12, 512, 1)));

            host.push_bulk_out(1, cbw(13, 18, 0x80, &[0x03, 0, 0, 0, 18, 0]));
            yield_ticks(3).await;
            let pkts = host.take_bulk_in(1);
            assert_eq!(pkts[0].0[2] & 0x0F, 0x07); // DATA PROTECT
            assert_eq!(pkts[0].0[12], 0x27); // WRITE PROTECTED
            assert_eq!(parse_csw(&pkts[1].0), Some((13, 0, 0)));

            // Eject cleanly to terminate run_msc
            host.push_bulk_out(1, cbw(14, 0, 0x00, &[0x1B, 0, 0, 0, 0x02, 0]));
            yield_ticks(20).await;
        };

        let res = select(device_fut, host_fut).await;
        assert!(matches!(res, Either::First(UsbExitReason::Ejected)));
    });
}

#[test]
fn e2e_dfu_runtime_descriptors_msos20_and_clean_detach() {
    let _guard = test_lock();

    let env = MockSpiEnv::new(vec![MockChipModel::mb85rs256b(0x00); 4]);
    let mut storage = build_fresh_storage(&env);
    let (driver, host) = MockUsbDriver::new();

    run_async(async {
        let mut buffers = MscBuffers::new();
        let info = MscDeviceInfo::default_with_serial(TEST_SERIAL);
        let device_fut = run_msc(driver, &mut storage, info, &mut buffers, 5);

        let host_fut = async {
            host.push_event(Event::PowerDetected);
            host.push_event(Event::Reset(Speed::Full));
            // SET_ADDRESS(5)
            host.push_setup([0x00, 0x05, 5, 0, 0, 0, 0, 0]);
            // GET_DESCRIPTOR(Configuration, wLength=128)
            host.push_setup([0x80, 0x06, 0x00, 0x02, 0x00, 0x00, 128, 0]);
            // GET_DESCRIPTOR(BOS, wLength=64)
            host.push_setup([0x80, 0x06, 0x00, 0x0F, 0x00, 0x00, 64, 0]);
            // MSOS 2.0 Descriptor Set Vendor Request (bRequest=MSOS_VENDOR_CODE, wIndex=0x0007)
            host.push_setup([0xC0, MSOS_VENDOR_CODE, 0x00, 0x00, 0x07, 0x00, 0xFF, 0x00]);
            // SET_CONFIGURATION(1)
            host.push_setup([0x00, 0x09, 1, 0, 0, 0, 0, 0]);
            // DFU_GETSTATUS on Interface 1
            host.push_setup([0xA1, 0x03, 0x00, 0x00, 0x01, 0x00, 0x06, 0x00]);
            yield_ticks(5).await;

            assert_eq!(host.pop_control_reply(), Some(ControlReply::Accepted)); // SET_ADDRESS

            // Check Configuration Descriptor contains 2 interfaces: MSC (0) + DFU Runtime (1)
            let cfg = match host.pop_control_reply() {
                Some(ControlReply::DataIn(data, _)) => data,
                other => panic!("unexpected config descriptor reply: {:?}", other),
            };
            assert_eq!(cfg[4], 2, "composite config must declare 2 interfaces (MSC + DFU)");
            assert!(
                cfg.windows(3).any(|w| w == [0x08, 0x06, 0x50]),
                "config descriptor missing MSC interface"
            );
            assert!(
                cfg.windows(3).any(|w| w == [0xFE, 0x01, 0x01]),
                "config descriptor missing DFU 1.1 Runtime interface"
            );
            assert!(
                cfg.windows(3).any(|w| w == [0x09, 0x21, 0x09]),
                "config descriptor missing DFU functional descriptor (CAN_DOWNLOAD | WILL_DETACH)"
            );

            // Check BOS Descriptor exists (bDescriptorType = 0x0F)
            let bos = match host.pop_control_reply() {
                Some(ControlReply::DataIn(data, _)) => data,
                other => panic!("unexpected BOS reply: {:?}", other),
            };
            assert_eq!(bos[1], 0x0F);

            // Check MSOS 2.0 descriptor binds WINUSB specifically to Interface 1 (DFU), not MSC!
            let msos = match host.pop_control_reply() {
                Some(ControlReply::DataIn(data, _)) => data,
                other => panic!("unexpected MSOS 2.0 reply: {:?}", other),
            };
            assert!(
                msos.windows(6).any(|w| w == b"WINUSB"),
                "MSOS 2.0 descriptor must bind WINUSB"
            );
            // Function Subset Header: wLength=8, wDescriptorType=0x0002, bFirstInterface=1
            assert!(
                msos.windows(5).any(|w| w == [0x08, 0x00, 0x02, 0x00, 0x01]),
                "MSOS 2.0 WINUSB must target Interface 1 (DFU), not Interface 0 (MSC)"
            );

            assert_eq!(host.pop_control_reply(), Some(ControlReply::Accepted)); // SET_CONFIGURATION

            // DFU_GETSTATUS must report Status::Ok (0) and State::AppIdle (0)
            match host.pop_control_reply() {
                Some(ControlReply::DataIn(status, _)) => {
                    assert_eq!(status.len(), 6);
                    assert_eq!(status[0], 0x00); // Status::Ok
                    assert_eq!(status[4], 0x00); // State::AppIdle
                }
                other => panic!("unexpected DFU_GETSTATUS reply: {:?}", other),
            }

            // Send DFU_DETACH on Interface 1 -> must ACK cleanly and exit run_msc with DfuRequested!
            host.push_setup([0x21, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00]);
            yield_ticks(20).await;
        };

        match select(device_fut, host_fut).await {
            Either::First(reason) => {
                assert_eq!(reason, UsbExitReason::DfuRequested);
            }
            Either::Second(()) => {
                panic!("device_fut should have exited with UsbExitReason::DfuRequested")
            }
        }
    });

    assert_eq!(
        host.pop_control_reply(),
        Some(ControlReply::Accepted),
        "DFU_DETACH must complete with USB Status Stage ACK"
    );
    assert!(
        host.is_bus_disabled(),
        "USB bus must detach cleanly before rebooting into ROM DFU"
    );
}
