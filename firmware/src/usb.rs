//! USB composite device (Mass Storage Class + DFU 1.1 Runtime) built on `embassy-usb 0.7`.
//!
//! - Interface 0: `MscClass` (BOT + SCSI transparent command set, 2 KiB double-buffered
//!   pipelining, write-protect reporting, clean `START STOP UNIT` eject).
//! - Interface 1: `dfu::app_mode` (USB DFU 1.1 Runtime with function-scoped MSOS 2.0 WinUSB
//!   descriptors so Windows auto-binds WinUSB to DFU without disturbing `USBSTOR` on MSC).

use embassy_futures::select::{select, select3, Either3};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Timer};
use embassy_usb::class::dfu::device::app_mode::{self as dfu_app, DfuState};
use embassy_usb::class::dfu::device::consts::DfuAttributes;
use embassy_usb::class::msc::device::{self as msc, AsyncBlockDevice, MscClass};
use embassy_usb::driver::Driver;
use embassy_usb::msos;
use embassy_usb::{Builder, Config as UsbConfig, UsbVersion};

use crate::storage::{BlockDevice, StorageError, BLOCK_SIZE};

/// Double-buffered MSC transfer scratch space: 8 blocks (4 KiB) lets `MscClass`
/// overlap 4-block (2 KiB) USB transfers with 4-block FeRAM/cache DMA reads and writes.
pub const MSC_BUFFER_BYTES: usize = 8 * BLOCK_SIZE;

/// Vendor request code used by Windows to fetch the Microsoft OS 2.0 descriptor set.
pub const MSOS_VENDOR_CODE: u8 = 0x20;

/// Unique WinUSB DeviceInterfaceGUID bound exclusively to the DFU Runtime interface.
const DFU_INTERFACE_GUID: &str = "{7B3E4A10-4D2C-4F9B-9E8A-1C6F2A8D5E01}";

/// Event-driven bridge from synchronous `DfuState::control_out` to the async `run_msc` task.
static DFU_SIGNAL: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// Why [`run_msc`] exited cleanly and detached the USB bus.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum UsbExitReason {
    /// Host cleanly ejected the mass storage medium (`START STOP UNIT`, LoEj=1, Start=0).
    Ejected,
    /// Host requested firmware upgrade via USB DFU 1.1 `DFU_DETACH`.
    DfuRequested,
}

/// Device identity and SCSI INQUIRY strings.
#[derive(Copy, Clone, Debug)]
pub struct MscDeviceInfo<'a> {
    pub vid: u16,
    pub pid: u16,
    pub manufacturer: &'a str,
    pub product: &'a str,
    /// Must be >= 12 hexadecimal ASCII characters per USB MSC BOT 1.0 §4.1.1.
    pub serial_number: &'a str,
    pub scsi_vendor: &'a str,
    pub scsi_product: &'a str,
    pub scsi_revision: &'a str,
}

impl<'a> MscDeviceInfo<'a> {
    pub const fn default_with_serial(serial_number: &'a str) -> Self {
        Self {
            vid: 0x1209,
            pid: 0x0001,
            manufacturer: "FeRam",
            product: "FeRamDisk",
            serial_number,
            scsi_vendor: "FeRam",
            scsi_product: "FeRamDisk",
            scsi_revision: "2.00",
        }
    }
}

/// Adapts a mutable reference to [`BlockDevice`] to `embassy-usb`'s [`AsyncBlockDevice`]
/// without moving large storage/cache structs into the async USB task state machine.
pub struct StorageAdapter<'a, B: ?Sized>(pub &'a mut B);

impl<B: BlockDevice + ?Sized> AsyncBlockDevice for StorageAdapter<'_, B> {
    type Error = StorageError;

    fn block_size(&self) -> u32 {
        BLOCK_SIZE as u32
    }

    fn block_count(&self) -> u32 {
        self.0.block_count()
    }

    async fn read_blocks(&mut self, lba: u32, buf: &mut [u8]) -> Result<(), Self::Error> {
        self.0.read_blocks(lba, buf).await
    }

    async fn write_blocks(&mut self, lba: u32, data: &[u8]) -> Result<(), Self::Error> {
        self.0.write_blocks(lba, data).await
    }

    async fn flush(&mut self) -> Result<(), Self::Error> {
        self.0.flush().await
    }

    fn is_write_protected(&self) -> bool {
        self.0.is_write_protected()
    }
}

/// Deferred DFU detach handler: signals `run_msc` without resetting mid-control-transfer,
/// ensuring the `DFU_DETACH` status stage ACKs cleanly and storage flushes before reboot.
struct DfuSignalHandler;

impl dfu_app::Handler for DfuSignalHandler {
    fn enter_dfu(&mut self) {
        DFU_SIGNAL.signal(());
    }
}

/// Caller-owned buffers for the composite USB stack (MSC + DFU Runtime + MSOS 2.0).
pub struct MscBuffers<'d> {
    config_desc: [u8; 128],
    bos_desc: [u8; 64],
    msos_desc: [u8; 256],
    control_buf: [u8; 256],
    msc_state: msc::State<'d>,
    dfu_state: Option<DfuState<DfuSignalHandler>>,
    block_buf: [u8; MSC_BUFFER_BYTES],
}

impl<'d> MscBuffers<'d> {
    pub const fn new() -> Self {
        Self {
            config_desc: [0u8; 128],
            bos_desc: [0u8; 64],
            msos_desc: [0u8; 256],
            control_buf: [0u8; 256],
            msc_state: msc::State::new(),
            dfu_state: None,
            block_buf: [0u8; MSC_BUFFER_BYTES],
        }
    }
}

impl<'d> Default for MscBuffers<'d> {
    fn default() -> Self {
        Self::new()
    }
}

/// Runs the composite USB MSC + DFU Runtime device until either:
/// - the host ejects the medium (`UsbExitReason::Ejected`), or
/// - the host requests firmware upgrade via `DFU_DETACH` (`UsbExitReason::DfuRequested`).
///
/// In both cases, `usb.run()` stays alive for `detach_drain_ms` to complete the final
/// status handshake on the wire, flushes storage, and cleanly disables the USB peripheral.
pub async fn run_msc<'d, D, B>(
    driver: D,
    storage: &mut B,
    info: MscDeviceInfo<'d>,
    buffers: &'d mut MscBuffers<'d>,
    detach_drain_ms: u64,
) -> UsbExitReason
where
    D: Driver<'d>,
    B: BlockDevice + ?Sized,
{
    DFU_SIGNAL.reset();

    let mut usb_cfg = UsbConfig::new(info.vid, info.pid);
    // USB 2.1 + IAD composite layout is required for BOS + MSOS 2.0 WinUSB descriptors.
    usb_cfg.bcd_usb = UsbVersion::TwoOne;
    usb_cfg.composite_with_iads = true;
    usb_cfg.device_class = 0xEF;
    usb_cfg.device_sub_class = 0x02;
    usb_cfg.device_protocol = 0x01;
    usb_cfg.device_release = 0x0200;
    usb_cfg.max_power = 100;
    usb_cfg.manufacturer = Some(info.manufacturer);
    usb_cfg.product = Some(info.product);
    usb_cfg.serial_number = Some(info.serial_number);

    let mut builder = Builder::new(
        driver,
        usb_cfg,
        &mut buffers.config_desc,
        &mut buffers.bos_desc,
        &mut buffers.msos_desc,
        &mut buffers.control_buf,
    );

    builder.msos_descriptor(msos::windows_version::WIN8_1, MSOS_VENDOR_CODE);

    // Interface 0: USB Mass Storage Class (Bulk-Only Transport / SCSI).
    let msc_cfg = msc::Config::new()
        .vendor_id(info.scsi_vendor)
        .product_id(info.scsi_product)
        .product_revision_level(info.scsi_revision)
        .serial_number(info.serial_number);
    let mut msc = MscClass::new(&mut builder, &mut buffers.msc_state, msc_cfg);

    // Interface 1: USB DFU 1.1 Runtime (auto-bound to WinUSB via function-scoped MSOS 2.0).
    let dfu_state = buffers.dfu_state.insert(DfuState::new(
        DfuSignalHandler,
        DfuAttributes::CAN_DOWNLOAD | DfuAttributes::WILL_DETACH,
        Duration::from_millis(250),
    ));
    dfu_app::usb_dfu(&mut builder, dfu_state, |func| {
        func.msos_feature(msos::CompatibleIdFeatureDescriptor::new("WINUSB", ""));
        func.msos_feature(msos::RegistryPropertyFeatureDescriptor::new(
            "DeviceInterfaceGUIDs",
            msos::PropertyData::RegMultiSz(&[DFU_INTERFACE_GUID]),
        ));
    });

    let mut usb = builder.build();
    let mut adapter = StorageAdapter(storage);

    let exit_reason = match select3(
        usb.run(),
        msc.run(&mut adapter, &mut buffers.block_buf),
        DFU_SIGNAL.wait(),
    )
    .await
    {
        Either3::First(_) => unreachable!("usb.run() never returns"),
        Either3::Second(_) => UsbExitReason::Ejected,
        Either3::Third(()) => UsbExitReason::DfuRequested,
    };

    // Keep USB alive briefly so the final CSW or DFU_DETACH Status stage finishes on the bus.
    if detach_drain_ms > 0 {
        let _ = select(usb.run(), Timer::after_millis(detach_drain_ms)).await;
    }

    let _ = adapter.flush().await;
    usb.disable().await;

    exit_reason
}
