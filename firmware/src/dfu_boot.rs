//! Safe software entry into STM32G431CB's factory ROM USB DFU bootloader (`0x1FFF_0000`).
//!
//! Why two-stage `sys_reset()` + `#[cortex_m_rt::pre_init]`:
//! Jumping directly from a running Embassy application leaves PLL, DMA, SPI1, USB, and NVIC
//! state active, which can break ST's ROM bootloader. Instead we write a 64-bit magic cookie
//! into `.uninit` SRAM (preserved across `SYSRESETREQ`), trigger a full hardware reset, and
//! jump from `pre_init` while every peripheral and clock is in pristine reset state.
//!
//! Per ST AN2606, STM32G431's ROM USB DFU bootloader uses internal HSI48 + CRS (no external
//! HSE crystal required) on PA11/PA12 and never touches external SPI1 FeRAM chips.

use core::mem::MaybeUninit;
use core::ptr::{addr_of, addr_of_mut};

/// 64-bit magic cookie (`"FRDFUBOT"`) stored in `.uninit` SRAM across `SYSRESETREQ`.
#[link_section = ".uninit.DFU_BOOT_MAGIC"]
static mut DFU_BOOT_MAGIC: MaybeUninit<u64> = MaybeUninit::uninit();

const DFU_MAGIC: u64 = 0x4652_4446_5542_4F54;
const STM32G4_SYSMEM_BASE: u32 = 0x1FFF_0000;
const SCB_VTOR_ADDR: *mut u32 = 0xE000_ED08 as *mut u32;

/// Writes the retained DFU boot cookie and issues a Cortex-M system reset.
///
/// The chip immediately restarts into `pre_init`, detects the cookie, and hands off
/// cleanly to STM32G431's ROM USB DFU bootloader (`0483:DF11`).
pub fn reboot_into_rom_dfu() -> ! {
    cortex_m::interrupt::disable();
    unsafe {
        addr_of_mut!(DFU_BOOT_MAGIC).write_volatile(MaybeUninit::new(DFU_MAGIC));
    }
    cortex_m::asm::dsb();
    cortex_m::asm::isb();
    cortex_m::peripheral::SCB::sys_reset()
}

/// Checks for the DFU boot cookie before `.bss`/`.data` initialization and jumps to
/// STM32G431's System Memory ROM bootloader if set.
///
/// # Safety
/// Must be called ONLY from `#[cortex_m_rt::pre_init]` immediately after hardware reset.
pub unsafe fn check_and_jump_if_requested() {
    let magic = addr_of!(DFU_BOOT_MAGIC).read_volatile().assume_init();
    if magic != DFU_MAGIC {
        return;
    }

    // Clear magic immediately so the subsequent reset after flashing boots the new firmware.
    addr_of_mut!(DFU_BOOT_MAGIC).write_volatile(MaybeUninit::new(0));
    cortex_m::asm::dsb();

    // Enable SYSCFG clock and remap 0x0000_0000 -> System Flash Memory (0b001).
    embassy_stm32::pac::RCC
        .apb2enr()
        .modify(|w| w.set_syscfgen(true));
    let _ = embassy_stm32::pac::RCC.apb2enr().read();
    embassy_stm32::pac::SYSCFG
        .memrmp()
        .modify(|w| w.set_mem_mode(0b001));

    // Point VTOR directly at System Memory vector table as well.
    SCB_VTOR_ADDR.write_volatile(STM32G4_SYSMEM_BASE);
    cortex_m::asm::dsb();
    cortex_m::asm::isb();

    // Load System Memory MSP and branch to its Reset Handler without touching the stack.
    cortex_m::asm::bootload(STM32G4_SYSMEM_BASE as *const u32);
}
