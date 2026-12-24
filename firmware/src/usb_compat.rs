//! Minimal compatibility bridge from `embassy-stm32 0.6` (`embassy-usb-driver 0.2`)
//! to `embassy-usb 0.7` (`embassy-usb-driver 0.3`).
//!
//! Also applies two STM32G431-specific reliability fixes:
//! 1. Works around an upstream `embassy-stm32 0.6` bug where `endpoint_set_stalled(ep, false)`
//!    returns early on `Stat::STALL` without clearing STALL.
//! 2. Drives `USB.BCDR.DPPU` directly on `Bus::enable()` / `Bus::disable()` so ejecting the
//!    drive cleanly detaches from the host USB bus.

use core::cmp::min;
use core::sync::atomic::{AtomicU32, Ordering};

use embassy_futures::select::{select, Either};
use embassy_stm32::usb as stm32_usb;
use embassy_usb::driver::{
    self as v3, EndpointAddress as Addr3, EndpointAllocError as AllocErr3,
    EndpointConfig as EpConfig3, EndpointDisabledError, EndpointError as EpErr3,
    EndpointInfo as EpInfo3, EndpointInterval, EndpointType as EpType3, Event as Event3, Speed,
    Unsupported as Unsupported3,
};
use embassy_usb_driver_02::{
    Bus as Bus2, ControlPipe as Control2, Driver as Driver2, Endpoint as Ep2,
    EndpointAddress as Addr2, EndpointError as EpErr2, EndpointIn as EpIn2,
    EndpointOut as EpOut2, EndpointType as EpType2, Event as Event2,
};

/// Shared endpoint status bitmasks (STM32G431 has a single USB FS peripheral with 8 EP pairs).
static EP_ENABLED: AtomicU32 = AtomicU32::new(0);
static EP_STALLED: AtomicU32 = AtomicU32::new(0);

#[inline]
fn ep_bit(addr: Addr3) -> u32 {
    1u32 << (addr.index() * 2 + usize::from(addr.is_in()))
}

#[inline]
fn addr_v3_to_v2(addr: Addr3) -> Addr2 {
    Addr2::from(u8::from(addr))
}

#[inline]
fn addr_v2_to_v3(addr: Addr2) -> Addr3 {
    Addr3::from(u8::from(addr))
}

#[inline]
fn ep_type_v3_to_v2(t: EpType3) -> EpType2 {
    match t {
        EpType3::Control => EpType2::Control,
        EpType3::Isochronous => EpType2::Isochronous,
        EpType3::Bulk => EpType2::Bulk,
        EpType3::Interrupt => EpType2::Interrupt,
    }
}

#[inline]
fn ep_type_v2_to_v3(t: EpType2) -> EpType3 {
    match t {
        EpType2::Control => EpType3::Control,
        EpType2::Isochronous => EpType3::Isochronous,
        EpType2::Bulk => EpType3::Bulk,
        EpType2::Interrupt => EpType3::Interrupt,
    }
}

#[inline]
fn err_v2_to_v3(err: EpErr2) -> EpErr3 {
    match err {
        EpErr2::BufferOverflow => EpErr3::BufferOverflow,
        EpErr2::Disabled => EpErr3::Disabled,
    }
}

/// Wraps `embassy_stm32::usb::Driver` (`v0.2`) to implement `embassy_usb::driver::Driver` (`v0.3`).
pub struct Stm32UsbDriver<'d, T: stm32_usb::Instance> {
    inner: stm32_usb::Driver<'d, T>,
}

impl<'d, T: stm32_usb::Instance> Stm32UsbDriver<'d, T> {
    pub fn new(inner: stm32_usb::Driver<'d, T>) -> Self {
        Self { inner }
    }
}

impl<'d, T: stm32_usb::Instance> v3::Driver<'d> for Stm32UsbDriver<'d, T> {
    type EndpointOut = CompatEndpointOut<'d, T>;
    type EndpointIn = CompatEndpointIn<'d, T>;
    type Bus = CompatBus<'d, T>;

    fn max_speed(&self) -> Speed {
        Speed::Full
    }

    fn alloc_endpoint_out(&mut self, config: &EpConfig3) -> Result<Self::EndpointOut, AllocErr3> {
        let ep = self
            .inner
            .alloc_endpoint_out(
                ep_type_v3_to_v2(config.ep_type),
                config.addr.map(addr_v3_to_v2),
                config.max_packet_size,
                0,
            )
            .map_err(|_| AllocErr3)?;
        let info2 = ep.info();
        let info = EpInfo3::new(
            addr_v2_to_v3(info2.addr),
            ep_type_v2_to_v3(info2.ep_type),
            info2.max_packet_size,
            EndpointInterval::NONE,
        );
        Ok(CompatEndpointOut { inner: ep, info })
    }

    fn alloc_endpoint_in(&mut self, config: &EpConfig3) -> Result<Self::EndpointIn, AllocErr3> {
        let ep = self
            .inner
            .alloc_endpoint_in(
                ep_type_v3_to_v2(config.ep_type),
                config.addr.map(addr_v3_to_v2),
                config.max_packet_size,
                0,
            )
            .map_err(|_| AllocErr3)?;
        let info2 = ep.info();
        let info = EpInfo3::new(
            addr_v2_to_v3(info2.addr),
            ep_type_v2_to_v3(info2.ep_type),
            info2.max_packet_size,
            EndpointInterval::NONE,
        );
        Ok(CompatEndpointIn { inner: ep, info })
    }

    fn start(self, control_max_packet_size: u16) -> Self::Bus {
        EP_ENABLED.store(0, Ordering::Release);
        EP_STALLED.store(0, Ordering::Release);
        let (bus, control) = self.inner.start(control_max_packet_size);
        CompatBus {
            bus,
            control,
            control_mps: control_max_packet_size as usize,
        }
    }
}

pub struct CompatBus<'d, T: stm32_usb::Instance> {
    bus: stm32_usb::Bus<'d, T>,
    control: stm32_usb::ControlPipe<'d, T>,
    control_mps: usize,
}

impl<'d, T: stm32_usb::Instance> v3::Bus for CompatBus<'d, T> {
    async fn enable(&mut self) {
        embassy_stm32::pac::USB.bcdr().modify(|w| w.set_dppu(true));
        self.bus.enable().await;
    }

    async fn disable(&mut self) {
        EP_ENABLED.store(0, Ordering::Release);
        EP_STALLED.store(0, Ordering::Release);
        embassy_stm32::pac::USB.bcdr().modify(|w| w.set_dppu(false));
        self.bus.disable().await;
    }

    async fn poll(&mut self) -> Event3 {
        // `select` polls `bus.poll()` before `control.setup()`, ensuring bus Reset/Suspend
        // takes priority over any stale pending SETUP packet (as required by v0.3 contract).
        match select(self.bus.poll(), self.control.setup()).await {
            Either::First(Event2::Reset) => {
                EP_ENABLED.store(0, Ordering::Release);
                EP_STALLED.store(0, Ordering::Release);
                Event3::Reset(Speed::Full)
            }
            Either::First(Event2::Suspend) => Event3::Suspend,
            Either::First(Event2::Resume) => Event3::Resume,
            Either::First(Event2::PowerDetected) => Event3::PowerDetected,
            Either::First(Event2::PowerRemoved) => Event3::PowerRemoved,
            Either::Second(setup) => Event3::Setup(setup),
        }
    }

    fn control_max_packet_size(&self) -> usize {
        self.control_mps
    }

    async fn control_data_out(&mut self, buf: &mut [u8]) -> Result<usize, EpErr3> {
        let mut total = 0usize;
        while total < buf.len() {
            let chunk_cap = min(self.control_mps, buf.len() - total);
            let first = total == 0;
            let last = total + chunk_cap >= buf.len();
            let n = self
                .control
                .data_out(&mut buf[total..total + chunk_cap], first, last)
                .await
                .map_err(err_v2_to_v3)?;
            total += n;
            if n < self.control_mps {
                break;
            }
        }
        Ok(total)
    }

    async fn control_data_in(&mut self, data: &[u8], needs_zlp: bool) -> Result<(), EndpointDisabledError> {
        if data.is_empty() {
            return self
                .control
                .data_in(&[], true, true)
                .await
                .map_err(|_| EndpointDisabledError);
        }

        let num_data_packets = data.len().div_ceil(self.control_mps);
        let send_zlp = needs_zlp && data.len().is_multiple_of(self.control_mps);
        let total_packets = num_data_packets + usize::from(send_zlp);

        for idx in 0..num_data_packets {
            let start = idx * self.control_mps;
            let end = min(start + self.control_mps, data.len());
            let first = idx == 0;
            let last = idx + 1 == total_packets;
            self.control
                .data_in(&data[start..end], first, last)
                .await
                .map_err(|_| EndpointDisabledError)?;
        }

        if send_zlp {
            self.control
                .data_in(&[], false, true)
                .await
                .map_err(|_| EndpointDisabledError)?;
        }

        Ok(())
    }

    async fn control_accept(&mut self) {
        self.control.accept().await;
    }

    async fn control_reject(&mut self) {
        self.control.reject().await;
    }

    async fn control_accept_set_address(&mut self, addr: u8) {
        self.control.accept_set_address(addr).await;
    }

    async fn endpoint_set_enabled(&mut self, ep_addr: Addr3, enabled: bool) {
        let bit = ep_bit(ep_addr);
        if enabled {
            EP_ENABLED.fetch_or(bit, Ordering::Release);
            EP_STALLED.fetch_and(!bit, Ordering::Release);
        } else {
            EP_ENABLED.fetch_and(!bit, Ordering::Release);
            EP_STALLED.fetch_and(!bit, Ordering::Release);
        }
        self.bus.endpoint_set_enabled(addr_v3_to_v2(ep_addr), enabled);
    }

    fn endpoint_is_enabled(&mut self, ep_addr: Addr3) -> bool {
        (EP_ENABLED.load(Ordering::Acquire) & ep_bit(ep_addr)) != 0
    }

    async fn endpoint_set_stalled(&mut self, ep_addr: Addr3, stalled: bool) {
        let addr2 = addr_v3_to_v2(ep_addr);
        let bit = ep_bit(ep_addr);

        if stalled {
            EP_STALLED.fetch_or(bit, Ordering::Release);
            self.bus.endpoint_set_stalled(addr2, true);
        } else {
            EP_STALLED.fetch_and(!bit, Ordering::Release);
            // Work around `embassy-stm32 0.6` bug where `endpoint_set_stalled(false)`
            // breaks immediately when `stat == Stat::STALL`. Re-enabling cleanly moves
            // the endpoint register back to NAK (IN) / VALID (OUT).
            if self.bus.endpoint_is_stalled(addr2) {
                let was_enabled = self.endpoint_is_enabled(ep_addr);
                self.bus.endpoint_set_enabled(addr2, false);
                if was_enabled {
                    self.bus.endpoint_set_enabled(addr2, true);
                }
            }
        }
    }

    fn endpoint_is_stalled(&mut self, ep_addr: Addr3) -> bool {
        self.bus.endpoint_is_stalled(addr_v3_to_v2(ep_addr))
    }

    async fn remote_wakeup(&mut self) -> Result<(), Unsupported3> {
        self.bus.remote_wakeup().await.map_err(|_| Unsupported3)
    }
}

pub struct CompatEndpointOut<'d, T: stm32_usb::Instance> {
    inner: stm32_usb::Endpoint<'d, T, stm32_usb::Out>,
    info: EpInfo3,
}

impl<'d, T: stm32_usb::Instance> v3::Endpoint for CompatEndpointOut<'d, T> {
    fn info(&self) -> EpInfo3 {
        self.info
    }

    async fn wait_enabled(&mut self) {
        self.inner.wait_enabled().await;
    }

    fn is_enabled(&self) -> bool {
        (EP_ENABLED.load(Ordering::Acquire) & ep_bit(self.info.addr)) != 0
    }

    async fn set_stalled(&mut self, _stalled: bool) {
        // Handled via Bus in embassy-stm32 0.6; MSC class terminates errors via ZLP/drain.
    }

    fn is_stalled(&self) -> bool {
        (EP_STALLED.load(Ordering::Acquire) & ep_bit(self.info.addr)) != 0
    }
}

impl<'d, T: stm32_usb::Instance> v3::EndpointOut for CompatEndpointOut<'d, T> {
    async fn read_transfer(&mut self, buf: &mut [u8]) -> Result<usize, EpErr3> {
        let mps = self.info.max_packet_size as usize;
        if buf.len() < mps || !buf.len().is_multiple_of(mps) {
            return Err(EpErr3::BufferOverflow);
        }

        let mut total = 0usize;
        while total < buf.len() {
            let n = self
                .inner
                .read(&mut buf[total..total + mps])
                .await
                .map_err(err_v2_to_v3)?;
            total += n;
            if n < mps {
                break;
            }
        }
        Ok(total)
    }
}

pub struct CompatEndpointIn<'d, T: stm32_usb::Instance> {
    inner: stm32_usb::Endpoint<'d, T, stm32_usb::In>,
    info: EpInfo3,
}

impl<'d, T: stm32_usb::Instance> v3::Endpoint for CompatEndpointIn<'d, T> {
    fn info(&self) -> EpInfo3 {
        self.info
    }

    async fn wait_enabled(&mut self) {
        self.inner.wait_enabled().await;
    }

    fn is_enabled(&self) -> bool {
        (EP_ENABLED.load(Ordering::Acquire) & ep_bit(self.info.addr)) != 0
    }

    async fn set_stalled(&mut self, _stalled: bool) {}

    fn is_stalled(&self) -> bool {
        (EP_STALLED.load(Ordering::Acquire) & ep_bit(self.info.addr)) != 0
    }
}

impl<'d, T: stm32_usb::Instance> v3::EndpointIn for CompatEndpointIn<'d, T> {
    async fn write_transfer(&mut self, buf: &[u8], needs_zlp: bool) -> Result<(), EpErr3> {
        let mps = self.info.max_packet_size as usize;
        if buf.is_empty() {
            return self.inner.write(&[]).await.map_err(err_v2_to_v3);
        }

        for chunk in buf.chunks(mps) {
            self.inner.write(chunk).await.map_err(err_v2_to_v3)?;
        }

        if needs_zlp && buf.len().is_multiple_of(mps) {
            self.inner.write(&[]).await.map_err(err_v2_to_v3)?;
        }

        Ok(())
    }
}
