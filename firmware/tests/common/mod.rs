#![allow(dead_code)]

use std::cell::RefCell;
use std::collections::VecDeque;
use std::future::{poll_fn, Future};
use std::pin::pin;
use std::rc::Rc;
use std::sync::{Mutex, MutexGuard};
use std::task::{Context, Poll, Waker};

use embassy_time::{Duration, MockDriver};
use embassy_usb::driver::{
    Bus, Direction, Driver, Endpoint, EndpointAddress, EndpointAllocError, EndpointConfig,
    EndpointDisabledError, EndpointError, EndpointIn, EndpointInfo, EndpointInterval, EndpointOut,
    Event, Speed, Unsupported,
};
use embedded_hal::digital::{ErrorType as PinErrorType, OutputPin};
use embedded_hal_async::spi::{ErrorType as SpiErrorType, SpiBus};
use feramdisk_firmware::driver::{ChipSpec, FeRamBank};

static TEST_LOCK: Mutex<()> = Mutex::new(());

pub fn test_lock() -> MutexGuard<'static, ()> {
    TEST_LOCK
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

pub fn run_async<F: Future>(future: F) -> F::Output {
    MockDriver::get().reset();
    let waker = Waker::noop();
    let mut future = pin!(future);

    for _ in 0..200_000 {
        match future.as_mut().poll(&mut Context::from_waker(waker)) {
            Poll::Ready(out) => return out,
            Poll::Pending => MockDriver::get().advance(Duration::from_millis(1)),
        }
    }
    panic!("async test did not complete within poll budget");
}

// ============================================================================
// Behavioral SPI FeRAM Chip & Bus Simulator
// ============================================================================

#[derive(Clone, Debug)]
pub struct MockChipModel {
    pub memory: Vec<u8>,
    pub addr_bytes: u8,
    pub rdid: Option<[u8; 4]>,
    pub dead: bool,
    pub wel: bool,
    pub status: u8,
    pub sleeping: bool,
    tx_cursor: Option<ChipTxn>,
}

#[derive(Clone, Debug)]
enum ChipTxn {
    Rdid { pos: usize },
    Rdsr,
    Read { addr: usize },
    Write { addr: usize },
    Wrsr,
}

impl MockChipModel {
    pub fn mb85rs256b(fill: u8) -> Self {
        Self {
            memory: vec![fill; ChipSpec::MB85RS256B.capacity_bytes],
            addr_bytes: 2,
            rdid: ChipSpec::MB85RS256B.expected_id,
            dead: false,
            wel: false,
            status: 0,
            sleeping: false,
            tx_cursor: None,
        }
    }

    pub fn mb85rs256a(fill: u8) -> Self {
        Self {
            memory: vec![fill; ChipSpec::MB85RS256A.capacity_bytes],
            addr_bytes: 2,
            rdid: None,
            dead: false,
            wel: false,
            status: 0,
            sleeping: false,
            tx_cursor: None,
        }
    }

    pub fn mb85rs2mt(fill: u8) -> Self {
        Self {
            memory: vec![fill; ChipSpec::MB85RS2MT.capacity_bytes],
            addr_bytes: 3,
            rdid: ChipSpec::MB85RS2MT.expected_id,
            dead: false,
            wel: false,
            status: 0,
            sleeping: false,
            tx_cursor: None,
        }
    }

    pub fn dead() -> Self {
        Self {
            memory: vec![0xFF; ChipSpec::MB85RS256B.capacity_bytes],
            addr_bytes: 2,
            rdid: None,
            dead: true,
            wel: false,
            status: 0xFF,
            sleeping: false,
            tx_cursor: None,
        }
    }

    fn on_deselect(&mut self) {
        if matches!(self.tx_cursor, Some(ChipTxn::Write { .. } | ChipTxn::Wrsr)) {
            self.wel = false;
        }
        self.tx_cursor = None;
    }

    fn on_write(&mut self, bytes: &[u8]) {
        if self.dead || bytes.is_empty() {
            return;
        }
        if self.tx_cursor.is_none() {
            match bytes[0] {
                0x06 => self.wel = true,
                0x04 => self.wel = false,
                0x05 => self.tx_cursor = Some(ChipTxn::Rdsr),
                0x9F => self.tx_cursor = Some(ChipTxn::Rdid { pos: 0 }),
                0xB9 => self.sleeping = true,
                0x01 => {
                    self.tx_cursor = Some(ChipTxn::Wrsr);
                    if self.wel && bytes.len() >= 2 {
                        self.status = bytes[1] & !0x02;
                    }
                }
                0x03 => {
                    let hdr = 1 + self.addr_bytes as usize;
                    if bytes.len() >= hdr {
                        let addr = decode_addr(&bytes[1..hdr]) % self.memory.len();
                        self.tx_cursor = Some(ChipTxn::Read { addr });
                    }
                }
                0x02 => {
                    let hdr = 1 + self.addr_bytes as usize;
                    if bytes.len() >= hdr {
                        let mut addr = decode_addr(&bytes[1..hdr]) % self.memory.len();
                        if self.wel {
                            for &b in &bytes[hdr..] {
                                self.memory[addr] = b;
                                addr = (addr + 1) % self.memory.len();
                            }
                        }
                        self.tx_cursor = Some(ChipTxn::Write { addr });
                    }
                }
                _ => {}
            }
        } else if let Some(ChipTxn::Write { ref mut addr }) = self.tx_cursor {
            if self.wel {
                for &b in bytes {
                    self.memory[*addr] = b;
                    *addr = (*addr + 1) % self.memory.len();
                }
            }
        }
    }

    fn on_read(&mut self, out: &mut [u8]) {
        if self.dead {
            out.fill(0xFF);
            return;
        }
        match self.tx_cursor {
            Some(ChipTxn::Rdid { ref mut pos }) => {
                if let Some(id) = self.rdid {
                    for b in out.iter_mut() {
                        *b = id[*pos % 4];
                        *pos += 1;
                    }
                } else {
                    out.fill(0xFF);
                }
            }
            Some(ChipTxn::Rdsr) => {
                let val = (self.status & !0x02) | if self.wel { 0x02 } else { 0x00 };
                out.fill(val);
            }
            Some(ChipTxn::Read { ref mut addr }) => {
                for b in out.iter_mut() {
                    *b = self.memory[*addr];
                    *addr = (*addr + 1) % self.memory.len();
                }
            }
            _ => out.fill(0xFF),
        }
    }
}

fn decode_addr(bytes: &[u8]) -> usize {
    let mut addr = 0usize;
    for &b in bytes {
        addr = (addr << 8) | (b as usize);
    }
    addr
}

#[derive(Debug, Copy, Clone, Eq, PartialEq)]
pub struct MockSpiError;
impl embedded_hal::spi::Error for MockSpiError {
    fn kind(&self) -> embedded_hal::spi::ErrorKind {
        embedded_hal::spi::ErrorKind::Other
    }
}

#[derive(Debug, Copy, Clone, Eq, PartialEq)]
pub struct MockPinError;
impl embedded_hal::digital::Error for MockPinError {
    fn kind(&self) -> embedded_hal::digital::ErrorKind {
        embedded_hal::digital::ErrorKind::Other
    }
}

pub struct MockSpiState {
    pub chips: Vec<MockChipModel>,
    pub active_cs_mask: u32,
    pub contention_detected: bool,
    pub write_calls: usize,
    pub read_calls: usize,
    pub yield_once_on_write: bool,
    pub fail_next_spi: bool,
}

#[derive(Clone)]
pub struct MockSpiEnv {
    pub state: Rc<RefCell<MockSpiState>>,
}

impl MockSpiEnv {
    pub fn new(chips: Vec<MockChipModel>) -> Self {
        Self {
            state: Rc::new(RefCell::new(MockSpiState {
                chips,
                active_cs_mask: 0,
                contention_detected: false,
                write_calls: 0,
                read_calls: 0,
                yield_once_on_write: false,
                fail_next_spi: false,
            })),
        }
    }

    pub fn make_bank<const N: usize>(
        &self,
        spec: ChipSpec,
    ) -> FeRamBank<MockSpiBus, MockCsPin, N> {
        let bus = MockSpiBus {
            state: self.state.clone(),
        };
        let cs = core::array::from_fn(|slot| MockCsPin {
            slot,
            state: self.state.clone(),
        });
        FeRamBank::new(bus, cs, spec)
    }

    pub fn chip_bytes(&self, slot: usize) -> Vec<u8> {
        self.state.borrow().chips[slot].memory.clone()
    }

    pub fn set_chip_bytes(&self, slot: usize, offset: usize, data: &[u8]) {
        let mut st = self.state.borrow_mut();
        st.chips[slot].memory[offset..offset + data.len()].copy_from_slice(data);
    }

    pub fn active_cs_mask(&self) -> u32 {
        self.state.borrow().active_cs_mask
    }

    pub fn contention_detected(&self) -> bool {
        self.state.borrow().contention_detected
    }

    pub fn permute_chips(&self, new_order: &[usize]) {
        let mut st = self.state.borrow_mut();
        let old = st.chips.clone();
        for (dst, &src) in new_order.iter().enumerate() {
            st.chips[dst] = old[src].clone();
        }
    }
}

pub struct MockCsPin {
    slot: usize,
    state: Rc<RefCell<MockSpiState>>,
}

impl PinErrorType for MockCsPin {
    type Error = MockPinError;
}

impl OutputPin for MockCsPin {
    fn set_low(&mut self) -> Result<(), Self::Error> {
        let mut st = self.state.borrow_mut();
        let bit = 1u32 << self.slot;
        if (st.active_cs_mask & !bit) != 0 {
            st.contention_detected = true;
        }
        st.active_cs_mask |= bit;
        Ok(())
    }

    fn set_high(&mut self) -> Result<(), Self::Error> {
        let mut st = self.state.borrow_mut();
        let bit = 1u32 << self.slot;
        st.active_cs_mask &= !bit;
        st.chips[self.slot].on_deselect();
        Ok(())
    }
}

pub struct MockSpiBus {
    state: Rc<RefCell<MockSpiState>>,
}

impl SpiErrorType for MockSpiBus {
    type Error = MockSpiError;
}

impl SpiBus<u8> for MockSpiBus {
    async fn read(&mut self, words: &mut [u8]) -> Result<(), Self::Error> {
        let mut st = self.state.borrow_mut();
        st.read_calls += 1;
        if st.fail_next_spi {
            st.fail_next_spi = false;
            return Err(MockSpiError);
        }
        if st.active_cs_mask.count_ones() == 1 {
            let slot = st.active_cs_mask.trailing_zeros() as usize;
            st.chips[slot].on_read(words);
        } else {
            words.fill(0xFF);
        }
        Ok(())
    }

    async fn write(&mut self, words: &[u8]) -> Result<(), Self::Error> {
        let should_yield = {
            let mut st = self.state.borrow_mut();
            if st.yield_once_on_write {
                st.yield_once_on_write = false;
                true
            } else {
                false
            }
        };

        if should_yield {
            let mut yielded = false;
            poll_fn(|_| {
                if !yielded {
                    yielded = true;
                    Poll::Pending
                } else {
                    Poll::Ready(())
                }
            })
            .await;
        }

        let mut st = self.state.borrow_mut();
        st.write_calls += 1;
        if st.fail_next_spi {
            st.fail_next_spi = false;
            return Err(MockSpiError);
        }
        if st.active_cs_mask.count_ones() == 1 {
            let slot = st.active_cs_mask.trailing_zeros() as usize;
            st.chips[slot].on_write(words);
        }
        Ok(())
    }

    async fn transfer(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), Self::Error> {
        self.write(write).await?;
        self.read(read).await
    }

    async fn transfer_in_place(&mut self, words: &mut [u8]) -> Result<(), Self::Error> {
        let copy = words.to_vec();
        self.transfer(words, &copy).await
    }

    async fn flush(&mut self) -> Result<(), Self::Error> {
        Ok(())
    }
}

// ============================================================================
// Mock embassy-usb-driver 0.3 Driver + Host Controller for full E2E MSC tests
// ============================================================================

#[derive(Debug, Clone, Eq, PartialEq)]
pub enum ControlReply {
    Accepted,
    Rejected,
    DataIn(Vec<u8>, bool),
}

struct MockUsbInner {
    events: VecDeque<Event>,
    control_out_data: Vec<u8>,
    control_replies: VecDeque<ControlReply>,
    enabled_mask: u32,
    stalled_mask: u32,
    bus_disabled: bool,
    out_queues: [VecDeque<Vec<u8>>; 16],
    in_packets: [Vec<(Vec<u8>, bool)>; 16],
    bus_waker: Option<Waker>,
    ep_wakers: [Option<Waker>; 16],
}

impl Default for MockUsbInner {
    fn default() -> Self {
        Self {
            events: VecDeque::new(),
            control_out_data: Vec::new(),
            control_replies: VecDeque::new(),
            enabled_mask: 0,
            stalled_mask: 0,
            bus_disabled: false,
            out_queues: core::array::from_fn(|_| VecDeque::new()),
            in_packets: core::array::from_fn(|_| Vec::new()),
            bus_waker: None,
            ep_wakers: core::array::from_fn(|_| None),
        }
    }
}

#[derive(Clone)]
pub struct MockUsbHost {
    inner: Rc<RefCell<MockUsbInner>>,
}

impl MockUsbHost {
    pub fn push_event(&self, evt: Event) {
        let mut st = self.inner.borrow_mut();
        st.events.push_back(evt);
        if let Some(w) = st.bus_waker.take() {
            w.wake();
        }
    }

    pub fn push_setup(&self, setup: [u8; 8]) {
        self.push_event(Event::Setup(setup));
    }

    pub fn pop_control_reply(&self) -> Option<ControlReply> {
        self.inner.borrow_mut().control_replies.pop_front()
    }

    pub fn push_bulk_out(&self, ep_index: usize, data: Vec<u8>) {
        let mut st = self.inner.borrow_mut();
        if data.is_empty() {
            st.out_queues[ep_index].push_back(Vec::new());
        } else {
            for chunk in data.chunks(64) {
                st.out_queues[ep_index].push_back(chunk.to_vec());
            }
        }
        if let Some(w) = st.ep_wakers[ep_index].take() {
            w.wake();
        }
    }

    pub fn take_bulk_in(&self, ep_index: usize) -> Vec<(Vec<u8>, bool)> {
        core::mem::take(&mut self.inner.borrow_mut().in_packets[ep_index])
    }

    pub fn is_bus_disabled(&self) -> bool {
        self.inner.borrow().bus_disabled
    }
}

pub struct MockUsbDriver {
    inner: Rc<RefCell<MockUsbInner>>,
    next_ep: usize,
}

impl MockUsbDriver {
    pub fn new() -> (Self, MockUsbHost) {
        let inner = Rc::new(RefCell::new(MockUsbInner::default()));
        (
            Self {
                inner: inner.clone(),
                next_ep: 1,
            },
            MockUsbHost { inner },
        )
    }
}

impl<'d> Driver<'d> for MockUsbDriver {
    type EndpointOut = MockEndpoint;
    type EndpointIn = MockEndpoint;
    type Bus = MockUsbBus;

    fn max_speed(&self) -> Speed {
        Speed::Full
    }

    fn alloc_endpoint_out(&mut self, config: &EndpointConfig) -> Result<MockEndpoint, EndpointAllocError> {
        let addr = config
            .addr
            .unwrap_or_else(|| EndpointAddress::from_parts(self.next_ep, Direction::Out));
        Ok(MockEndpoint {
            info: EndpointInfo::new(addr, config.ep_type, config.max_packet_size, EndpointInterval::NONE),
            inner: self.inner.clone(),
        })
    }

    fn alloc_endpoint_in(&mut self, config: &EndpointConfig) -> Result<MockEndpoint, EndpointAllocError> {
        let addr = config
            .addr
            .unwrap_or_else(|| EndpointAddress::from_parts(self.next_ep, Direction::In));
        self.next_ep += 1;
        Ok(MockEndpoint {
            info: EndpointInfo::new(addr, config.ep_type, config.max_packet_size, EndpointInterval::NONE),
            inner: self.inner.clone(),
        })
    }

    fn start(self, control_max_packet_size: u16) -> MockUsbBus {
        MockUsbBus {
            inner: self.inner,
            control_mps: control_max_packet_size as usize,
        }
    }
}

fn mock_ep_bit(addr: EndpointAddress) -> u32 {
    1u32 << (addr.index() * 2 + usize::from(addr.is_in()))
}

pub struct MockUsbBus {
    inner: Rc<RefCell<MockUsbInner>>,
    control_mps: usize,
}

impl Bus for MockUsbBus {
    async fn enable(&mut self) {
        self.inner.borrow_mut().bus_disabled = false;
    }

    async fn disable(&mut self) {
        let mut st = self.inner.borrow_mut();
        st.bus_disabled = true;
        st.enabled_mask = 0;
        for w in st.ep_wakers.iter_mut() {
            if let Some(waker) = w.take() {
                waker.wake();
            }
        }
    }

    async fn poll(&mut self) -> Event {
        poll_fn(|cx| {
            let mut st = self.inner.borrow_mut();
            if let Some(evt) = st.events.pop_front() {
                if matches!(evt, Event::Reset(_)) {
                    st.enabled_mask = 0;
                    st.stalled_mask = 0;
                }
                Poll::Ready(evt)
            } else {
                st.bus_waker = Some(cx.waker().clone());
                Poll::Pending
            }
        })
        .await
    }

    fn control_max_packet_size(&self) -> usize {
        self.control_mps
    }

    async fn control_data_out(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        let st = self.inner.borrow();
        let n = buf.len().min(st.control_out_data.len());
        buf[..n].copy_from_slice(&st.control_out_data[..n]);
        Ok(n)
    }

    async fn control_data_in(&mut self, data: &[u8], needs_zlp: bool) -> Result<(), EndpointDisabledError> {
        self.inner
            .borrow_mut()
            .control_replies
            .push_back(ControlReply::DataIn(data.to_vec(), needs_zlp));
        Ok(())
    }

    async fn control_accept(&mut self) {
        self.inner
            .borrow_mut()
            .control_replies
            .push_back(ControlReply::Accepted);
    }

    async fn control_reject(&mut self) {
        self.inner
            .borrow_mut()
            .control_replies
            .push_back(ControlReply::Rejected);
    }

    async fn control_accept_set_address(&mut self, _addr: u8) {
        self.control_accept().await;
    }

    async fn endpoint_set_enabled(&mut self, ep_addr: EndpointAddress, enabled: bool) {
        let mut st = self.inner.borrow_mut();
        let bit = mock_ep_bit(ep_addr);
        if enabled {
            st.enabled_mask |= bit;
            st.stalled_mask &= !bit;
        } else {
            st.enabled_mask &= !bit;
        }
        if let Some(w) = st.ep_wakers[ep_addr.index()].take() {
            w.wake();
        }
    }

    fn endpoint_is_enabled(&mut self, ep_addr: EndpointAddress) -> bool {
        (self.inner.borrow().enabled_mask & mock_ep_bit(ep_addr)) != 0
    }

    async fn endpoint_set_stalled(&mut self, ep_addr: EndpointAddress, stalled: bool) {
        let mut st = self.inner.borrow_mut();
        let bit = mock_ep_bit(ep_addr);
        if stalled {
            st.stalled_mask |= bit;
        } else {
            st.stalled_mask &= !bit;
        }
    }

    fn endpoint_is_stalled(&mut self, ep_addr: EndpointAddress) -> bool {
        (self.inner.borrow().stalled_mask & mock_ep_bit(ep_addr)) != 0
    }

    async fn remote_wakeup(&mut self) -> Result<(), Unsupported> {
        Err(Unsupported)
    }
}

pub struct MockEndpoint {
    info: EndpointInfo,
    inner: Rc<RefCell<MockUsbInner>>,
}

impl Endpoint for MockEndpoint {
    fn info(&self) -> EndpointInfo {
        self.info
    }

    async fn wait_enabled(&mut self) {
        let bit = mock_ep_bit(self.info.addr);
        let idx = self.info.addr.index();
        poll_fn(|cx| {
            let mut st = self.inner.borrow_mut();
            if (st.enabled_mask & bit) != 0 {
                Poll::Ready(())
            } else {
                st.ep_wakers[idx] = Some(cx.waker().clone());
                Poll::Pending
            }
        })
        .await;
    }

    fn is_enabled(&self) -> bool {
        (self.inner.borrow().enabled_mask & mock_ep_bit(self.info.addr)) != 0
    }

    async fn set_stalled(&mut self, stalled: bool) {
        let mut st = self.inner.borrow_mut();
        let bit = mock_ep_bit(self.info.addr);
        if stalled {
            st.stalled_mask |= bit;
        } else {
            st.stalled_mask &= !bit;
        }
    }

    fn is_stalled(&self) -> bool {
        (self.inner.borrow().stalled_mask & mock_ep_bit(self.info.addr)) != 0
    }
}

impl EndpointOut for MockEndpoint {
    async fn read_transfer(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        let bit = mock_ep_bit(self.info.addr);
        let idx = self.info.addr.index();
        let mps = self.info.max_packet_size as usize;
        let mut total = 0usize;

        while total < buf.len() {
            let n = poll_fn(|cx| {
                let mut st = self.inner.borrow_mut();
                if (st.enabled_mask & bit) == 0 {
                    return Poll::Ready(Err(EndpointError::Disabled));
                }
                if let Some(pkt) = st.out_queues[idx].pop_front() {
                    if total + pkt.len() > buf.len() {
                        return Poll::Ready(Err(EndpointError::BufferOverflow));
                    }
                    buf[total..total + pkt.len()].copy_from_slice(&pkt);
                    Poll::Ready(Ok(pkt.len()))
                } else {
                    st.ep_wakers[idx] = Some(cx.waker().clone());
                    Poll::Pending
                }
            })
            .await?;

            total += n;
            if n < mps {
                break;
            }
        }

        Ok(total)
    }
}

impl EndpointIn for MockEndpoint {
    async fn write_transfer(&mut self, buf: &[u8], needs_zlp: bool) -> Result<(), EndpointError> {
        let bit = mock_ep_bit(self.info.addr);
        let idx = self.info.addr.index();
        let mut st = self.inner.borrow_mut();
        if (st.enabled_mask & bit) == 0 {
            return Err(EndpointError::Disabled);
        }
        st.in_packets[idx].push((buf.to_vec(), needs_zlp));
        Ok(())
    }
}
