//! STM32G431CB board support package (clocks, SPI1+DMA, 4x CS, USB FS, PB12 LED, 96-bit UID).

use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_stm32::mode::Async;
use embassy_stm32::rcc::mux::Clk48sel;
use embassy_stm32::rcc::{Hsi48Config, Pll, PllMul, PllPreDiv, PllRDiv, PllSource, Sysclk};
use embassy_stm32::spi::{self, mode::Master, Spi};
use embassy_stm32::time::Hertz;
use embassy_stm32::usb as stm32_usb;
use embassy_stm32::{bind_interrupts, dma, peripherals, uid, Config};
use embassy_time::Timer;

use crate::driver::{ChipSpec, FeRamBank};
use crate::storage::crc32;
use crate::usb_compat::Stm32UsbDriver;

pub const CHIP_COUNT: usize = 4;

/// SPI1 clock target. At 170 MHz APB2, `11_000_000` selects prescaler `/16` = **10.625 MHz**
/// (~2.65x faster than legacy 4 MHz with wide signal-integrity margin; raise to `22_000_000`
/// for prescaler `/8` = 21.25 MHz if board traces are verified clean).
const SPI_FREQUENCY: Hertz = Hertz(11_000_000);

bind_interrupts!(pub struct Irqs {
    DMA1_CHANNEL1 => dma::InterruptHandler<peripherals::DMA1_CH1>;
    DMA1_CHANNEL2 => dma::InterruptHandler<peripherals::DMA1_CH2>;
    USB_LP => stm32_usb::InterruptHandler<peripherals::USB>;
});

pub type BoardFeRam = FeRamBank<Spi<'static, Async, Master>, Output<'static>, CHIP_COUNT>;
pub type BoardUsb = Stm32UsbDriver<'static, peripherals::USB>;

/// On-board status LED (`D4` connected to `PB12` -> `R4` -> `GND`, active-high).
pub struct StatusLed {
    pin: Output<'static>,
}

impl StatusLed {
    pub fn set_on(&mut self) {
        self.pin.set_high();
    }

    pub fn set_off(&mut self) {
        self.pin.set_low();
    }

    pub fn toggle(&mut self) {
        self.pin.toggle();
    }

    /// Blinks `pulses` fast flashes followed by a pause, forever, to indicate fatal boot errors.
    pub async fn fault_loop(&mut self, pulses: u8) -> ! {
        loop {
            for _ in 0..pulses {
                self.set_on();
                Timer::after_millis(120).await;
                self.set_off();
                Timer::after_millis(120).await;
            }
            Timer::after_millis(900).await;
        }
    }
}

/// Owned board peripherals — zero runtime `Option` unwrapping.
pub struct Board {
    pub bank: BoardFeRam,
    pub usb: BoardUsb,
    pub led: StatusLed,
}

/// Initializes STM32G431CB clocks (170 MHz SYSCLK + USB-synced HSI48) and all peripherals.
pub fn init() -> Board {
    #[cfg(feature = "rtt-log")]
    rtt_target::rtt_init_print!();

    let mut cfg = Config::default();
    cfg.rcc.pll = Some(Pll {
        source: PllSource::HSI,
        prediv: PllPreDiv::DIV4,
        mul: PllMul::MUL85,
        divp: None,
        divq: None,
        divr: Some(PllRDiv::DIV2),
    });
    cfg.rcc.sys = Sysclk::PLL1_R;
    cfg.rcc.hsi48 = Some(Hsi48Config { sync_from_usb: true });
    cfg.rcc.mux.clk48sel = Clk48sel::HSI48;

    let p = embassy_stm32::init(cfg);

    let mut spi_cfg = spi::Config::default();
    spi_cfg.frequency = SPI_FREQUENCY;

    let spi = Spi::new(
        p.SPI1,
        p.PA5,
        p.PA7,
        p.PA6,
        p.DMA1_CH1,
        p.DMA1_CH2,
        Irqs,
        spi_cfg,
    );

    let cs = [
        Output::new(p.PA4, Level::High, Speed::VeryHigh),
        Output::new(p.PA3, Level::High, Speed::VeryHigh),
        Output::new(p.PA2, Level::High, Speed::VeryHigh),
        Output::new(p.PA1, Level::High, Speed::VeryHigh),
    ];

    let bank = FeRamBank::new(spi, cs, ChipSpec::MB85RS256B);
    let usb = Stm32UsbDriver::new(stm32_usb::Driver::new(p.USB, Irqs, p.PA12, p.PA11));
    let led = StatusLed {
        pin: Output::new(p.PB12, Level::Low, Speed::Low),
    };

    Board { bank, usb, led }
}

/// Returns a USB MSC BOT 1.0 §4.1.1 compliant 24-character uppercase hex serial string
/// derived directly from the STM32G431 96-bit factory unique device ID.
pub fn usb_serial() -> &'static str {
    uid::uid_hex()
}

/// Derives a unique 128-bit `volume_uuid` from the STM32G431 96-bit UID plus its CRC-32.
pub fn volume_uuid_from_uid() -> [u8; 16] {
    let raw = uid::uid();
    let tag = crc32(&raw).to_le_bytes();
    let mut uuid = [0u8; 16];
    uuid[0..12].copy_from_slice(&raw);
    uuid[12..16].copy_from_slice(&tag);
    uuid
}
