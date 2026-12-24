//! USB Mass Storage Class (MSC) application layer built directly on `embassy-usb`.
//!
//! Zero hand-written USB Chapter 9, BOT, or SCSI framing: all protocol handling,
//! double-buffered pipelining, write-protect reporting, and safe eject (`START STOP UNIT`)
//! are delegated to `embassy_usb::class::msc::device::MscClass`.

use embassy_futures::select::{select, Either};
use embassy_time::Timer;
use embassy_usb::class::msc::device::{self as msc, AsyncBlockDevice, MscClass, StopReason};
use embassy_usb::driver::Driver;
use embassy_usb::{Builder, Config as UsbConfig, UsbVersion};

use crate::storage::{BlockDevice, StorageError, BLOCK_SIZE};

/// Double-buffered MSC transfer scratch space: 4 blocks (2 KiB) lets `MscClass`
/// overlap 2-block USB transfers with 2-block FeRAM DMA reads/writes.
pub const MSC_BUFFER_BYTES: usize = 4 * BLOCK_SIZE;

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

/// Adapts our crate's [`BlockDevice`] to `embassy-usb`'s [`AsyncBlockDevice`].
pub struct StorageAdapter<B>(pub B);

impl<B: BlockDevice> AsyncBlockDevice for StorageAdapter<B> {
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

/// Caller-owned buffers for the USB device stack and double-buffered MSC transfers.
pub struct MscBuffers<'d> {
    config_desc: [u8; 64],
    bos_desc: [u8; 32],
    msos_desc: [u8; 0],
    control_buf: [u8; 64],
    msc_state: msc::State<'d>,
    block_buf: [u8; MSC_BUFFER_BYTES],
}

impl<'d> MscBuffers<'d> {
    pub const fn new() -> Self {
        Self {
            config_desc: [0u8; 64],
            bos_desc: [0u8; 32],
            msos_desc: [0u8; 0],
            control_buf: [0u8; 64],
            msc_state: msc::State::new(),
            block_buf: [0u8; MSC_BUFFER_BYTES],
        }
    }
}

impl<'d> Default for MscBuffers<'d> {
    fn default() -> Self {
        Self::new()
    }
}

/// Runs the USB MSC device until the host cleanly ejects the medium (`StopReason::Ejected`).
///
/// After the host receives the final `PASSED` CSW for `START STOP UNIT (LoEj=1, Start=0)`,
/// this function allows a brief grace window for the status transaction to finish and then
/// disables the USB peripheral (dropping D+ pull-up on STM32) so the host immediately
/// completes "Safely Remove Hardware".
pub async fn run_msc<'d, D, B>(
    driver: D,
    storage: B,
    info: MscDeviceInfo<'d>,
    buffers: &'d mut MscBuffers<'d>,
    eject_drain_ms: u64,
) -> StopReason
where
    D: Driver<'d>,
    B: BlockDevice,
{
    let mut usb_cfg = UsbConfig::new(info.vid, info.pid);
    usb_cfg.bcd_usb = UsbVersion::Two;
    usb_cfg.composite_with_iads = false;
    usb_cfg.device_class = 0x00;
    usb_cfg.device_sub_class = 0x00;
    usb_cfg.device_protocol = 0x00;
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

    let msc_cfg = msc::Config::new()
        .vendor_id(info.scsi_vendor)
        .product_id(info.scsi_product)
        .product_revision_level(info.scsi_revision)
        .serial_number(info.serial_number);

    let mut msc = MscClass::new(&mut builder, &mut buffers.msc_state, msc_cfg);
    let mut usb = builder.build();
    let mut adapter = StorageAdapter(storage);

    let reason = match select(usb.run(), msc.run(&mut adapter, &mut buffers.block_buf)).await {
        Either::First(_) => unreachable!("usb.run() never returns"),
        Either::Second(reason) => reason,
    };

    // Give the host a brief window to read the final CSW / finish USB housekeeping,
    // then cleanly detach the USB bus so "Safely Remove Hardware" completes immediately.
    if eject_drain_ms > 0 {
        let _ = select(usb.run(), Timer::after_millis(eject_drain_ms)).await;
    }
    usb.disable().await;

    reason
}
