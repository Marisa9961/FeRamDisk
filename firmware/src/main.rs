#![no_std]
#![no_main]

use embassy_futures::select::{select, Either};
use embassy_time::Timer;
use feramdisk_firmware::board::{self, CHIP_COUNT};
use feramdisk_firmware::dfu_boot;
use feramdisk_firmware::storage::array::InitParams;
use feramdisk_firmware::storage::fat12::DEFAULT_VOLUME_LABEL;
use feramdisk_firmware::storage::{
    format_fat12, ArrayStatus, BlockDevice, ChipArray, ChipLabel, LABEL_FLAG_ATOMIC_WAL,
};
use feramdisk_firmware::usb::{run_msc, MscBuffers, MscDeviceInfo, UsbExitReason};
use panic_halt as _;

#[cfg(feature = "atomic-wal")]
use feramdisk_firmware::storage::AtomicBlockStore;

macro_rules! log_info {
    ($($arg:tt)*) => {{
        #[cfg(feature = "rtt-log")]
        rtt_target::rprintln!($($arg)*);
        #[cfg(not(feature = "rtt-log"))]
        let _ = format_args!($($arg)*);
    }};
}

/// Runs before `.bss`/`.data` init right after hardware reset: jumps cleanly into
/// STM32G431's factory ROM USB DFU bootloader (`0x1FFF_0000`) if requested via USB DFU.
#[cortex_m_rt::pre_init]
unsafe fn pre_init() {
    dfu_boot::check_and_jump_if_requested();
}

/// Default ASCII volume note stored in each chip's tail `ChipLabel` (16 bytes, human-readable).
const DEFAULT_ASCII_VOLUME_NAME: &str = "FERAMDISK";

/// LED blink fault codes on fatal startup errors (PB12):
const FAULT_CHIP_PROBE: u8 = 2;
const FAULT_ARRAY_MOUNT: u8 = 3;
const FAULT_STORAGE_INIT: u8 = 4;

#[embassy_executor::main]
async fn main(_spawner: embassy_executor::Spawner) {
    let mut board = board::init();

    // 1. Hardware chip liveness & density verification across all 4 SPI FeRAM slots.
    match board.bank.probe_all().await {
        Ok(probes) => {
            for (slot, probe) in probes.iter().enumerate() {
                log_info!("FeRAM slot {}: {:?}", slot, probe);
            }
        }
        Err(e) => {
            log_info!("FeRAM probe failed: {:?}", e);
            board.led.fault_loop(FAULT_CHIP_PROBE).await;
        }
    }

    // 2. Mount self-assembling ChipArray (auto-reorders shuffled chips; never wipes unknown data).
    let init_params = InitParams {
        volume_uuid: board::volume_uuid_from_uid(),
        volume_name: ChipLabel::format_volume_name(DEFAULT_ASCII_VOLUME_NAME),
        timestamp_unix: 0,
        flags: if cfg!(feature = "atomic-wal") {
            LABEL_FLAG_ATOMIC_WAL
        } else {
            0
        },
    };

    let force_read_only = cfg!(feature = "read-only");
    let array =
        match ChipArray::<_, CHIP_COUNT>::mount(board.bank, init_params, force_read_only).await {
            Ok(array) => array,
            Err(e) => {
                log_info!("ChipArray mount failed (data preserved): {:?}", e);
                board.led.fault_loop(FAULT_ARRAY_MOUNT).await;
            }
        };

    let array_status = array.status();
    log_info!(
        "ChipArray mounted: status={:?}, mapping={:?}, ro={}",
        array_status,
        array.logical_to_slot(),
        array.is_write_protected()
    );

    // 3. Wrap with FS-agnostic tail WAL (if enabled) and replay any pending crash write FIRST.
    #[cfg(feature = "atomic-wal")]
    let mut storage = {
        let mut wal = AtomicBlockStore::new(array);
        if let Err(e) = wal.initialize().await {
            log_info!("AtomicBlockStore init failed: {:?}", e);
            board.led.fault_loop(FAULT_STORAGE_INIT).await;
        }
        wal
    };

    #[cfg(not(feature = "atomic-wal"))]
    let mut storage = array;

    // 4. Format FAT12 ONLY when factory-blank media was freshly initialized.
    if matches!(array_status, ArrayStatus::FreshlyInitialized) {
        if let Err(e) = format_fat12(&mut storage, DEFAULT_VOLUME_LABEL).await {
            log_info!("Initial blank FAT12 format failed: {:?}", e);
            board.led.fault_loop(FAULT_STORAGE_INIT).await;
        }
        log_info!(
            "Initialized blank FAT12 volume ({} blocks)",
            storage.block_count()
        );
    }

    // 5. Run composite USB MSC + DFU Runtime stack (slow LED blink warning in rescue mode).
    let info = MscDeviceInfo::default_with_serial(board::usb_serial());
    let mut buffers = MscBuffers::new();
    let degraded = matches!(array_status, ArrayStatus::DegradedReadOnly { .. });

    let exit_reason = if degraded {
        let mut led = board.led;
        let blink = async {
            loop {
                led.toggle();
                Timer::after_millis(500).await;
            }
        };
        let reason = match select(run_msc(board.usb, storage, info, &mut buffers, 50), blink).await
        {
            Either::First(reason) => reason,
            Either::Second(_) => unreachable!(),
        };
        led.set_off();
        reason
    } else {
        board.led.set_on();
        let reason = run_msc(board.usb, storage, info, &mut buffers, 50).await;
        board.led.set_off();
        reason
    };

    if exit_reason == UsbExitReason::DfuRequested {
        log_info!("DFU detach requested; rebooting into STM32G431 ROM USB DFU...");
        // Keep D+ pull-up detached briefly so the host registers disconnect cleanly
        // before ST's ROM bootloader re-enumerates as 0483:DF11.
        Timer::after_millis(30).await;
        dfu_boot::reboot_into_rom_dfu();
    }

    // Cleanly ejected & USB detached: remain idle (LED off = safe to unplug).
    loop {
        Timer::after_secs(60).await;
    }
}
