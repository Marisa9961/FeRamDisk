//! Asynchronous multi-chip SPI FeRAM driver built on `embedded-hal-async`.
//!
//! Hardware-agnostic and `no_std`: runs identically on STM32G431 DMA SPI and
//! host-side mock SPI buses. Uses an RAII chip-select guard so cancelling an
//! in-flight future never leaves a chip selected on the shared MISO bus.

use core::cmp::min;

use embedded_hal::digital::OutputPin;
use embedded_hal_async::spi::SpiBus;

use crate::storage::BLOCK_SIZE;

const CMD_WRSR: u8 = 0x01;
const CMD_WRITE: u8 = 0x02;
const CMD_READ: u8 = 0x03;
const CMD_WRDI: u8 = 0x04;
const CMD_RDSR: u8 = 0x05;
const CMD_WREN: u8 = 0x06;
const CMD_RDID: u8 = 0x9F;
const CMD_SLEEP: u8 = 0xB9;

const SR_WEL: u8 = 1 << 1;

const MAX_HEADER_LEN: usize = 4; // 1 opcode + up to 3 address bytes

/// Physical characteristics of an SPI FeRAM chip family.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub struct ChipSpec {
    pub name: &'static str,
    pub capacity_bytes: usize,
    pub addr_bytes: u8,
    /// Expected 4-byte JEDEC RDID (`0x9F`) for chips that support it.
    pub expected_id: Option<[u8; 4]>,
    pub supports_sleep: bool,
}

impl ChipSpec {
    /// Fujitsu / RAMXEED MB85RS256B (256 Kbit = 32 KiB, 16-bit addressing, 4-byte RDID).
    pub const MB85RS256B: Self = Self {
        name: "MB85RS256B",
        capacity_bytes: 32 * 1024,
        addr_bytes: 2,
        expected_id: Some([0x04, 0x7F, 0x05, 0x09]),
        supports_sleep: true,
    };

    /// Fujitsu MB85RS256A (256 Kbit = 32 KiB, 16-bit addressing, no RDID/SLEEP).
    pub const MB85RS256A: Self = Self {
        name: "MB85RS256A",
        capacity_bytes: 32 * 1024,
        addr_bytes: 2,
        expected_id: None,
        supports_sleep: false,
    };

    /// Fujitsu / RAMXEED MB85RS2MT (2 Mbit = 256 KiB, 24-bit addressing, 4-byte RDID).
    pub const MB85RS2MT: Self = Self {
        name: "MB85RS2MT",
        capacity_bytes: 256 * 1024,
        addr_bytes: 3,
        expected_id: Some([0x04, 0x7F, 0x48, 0x03]),
        supports_sleep: true,
    };
}

/// Result of probing a physical chip slot.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum ChipProbe {
    /// Chip matched its 4-byte JEDEC RDID and passed non-destructive WEL liveness check.
    VerifiedId([u8; 4]),
    /// Chip does not respond to RDID (e.g. MB85RS256A) but passed non-destructive WEL check.
    VerifiedLegacy,
}

#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum FeRamError<SpiErr, CsErr> {
    InvalidSlot,
    OutOfRange,
    UnsupportedSpec,
    ProbeFailed { slot: usize, id: [u8; 4] },
    Spi(SpiErr),
    Cs(CsErr),
}

/// Abstraction over a bank of N independent byte-addressable physical chip slots.
#[allow(async_fn_in_trait)]
pub trait ChipBank {
    type Error;

    fn slot_count(&self) -> usize;
    fn chip_capacity_bytes(&self) -> usize;

    async fn read_chip(
        &mut self,
        slot: usize,
        offset: usize,
        out: &mut [u8],
    ) -> Result<(), Self::Error>;

    async fn write_chip(
        &mut self,
        slot: usize,
        offset: usize,
        data: &[u8],
    ) -> Result<(), Self::Error>;
}

/// RAII chip-select guard: guarantees CS returns high even if an async SPI future is cancelled.
struct CsGuard<'a, CS: OutputPin>(&'a mut CS);

impl<'a, CS: OutputPin> CsGuard<'a, CS> {
    fn select(cs: &'a mut CS) -> Result<Self, CS::Error> {
        cs.set_low()?;
        Ok(Self(cs))
    }

    fn deselect(self) -> Result<(), CS::Error> {
        let result = self.0.set_high();
        core::mem::forget(self);
        result
    }
}

impl<CS: OutputPin> Drop for CsGuard<'_, CS> {
    fn drop(&mut self) {
        let _ = self.0.set_high();
    }
}

/// Multi-chip SPI FeRAM bank sharing a single async SPI bus with `N` chip-select pins.
pub struct FeRamBank<SPI, CS, const N: usize> {
    spi: SPI,
    cs: [CS; N],
    spec: ChipSpec,
    /// Scratch buffer combining `[CMD, ADDR..., PAYLOAD...]` into a single DMA write.
    tx_buf: [u8; MAX_HEADER_LEN + BLOCK_SIZE],
}

impl<SPI, CS, const N: usize> FeRamBank<SPI, CS, N>
where
    SPI: SpiBus<u8>,
    CS: OutputPin,
{
    pub fn new(spi: SPI, cs: [CS; N], spec: ChipSpec) -> Self {
        assert!(spec.addr_bytes == 2 || spec.addr_bytes == 3);
        Self {
            spi,
            cs,
            spec,
            tx_buf: [0u8; MAX_HEADER_LEN + BLOCK_SIZE],
        }
    }

    pub const fn spec(&self) -> ChipSpec {
        self.spec
    }

    pub fn into_parts(self) -> (SPI, [CS; N]) {
        (self.spi, self.cs)
    }

    /// Reads the 4-byte JEDEC device ID (`RDID 0x9F`).
    pub async fn read_id(&mut self, slot: usize) -> Result<[u8; 4], FeRamError<SPI::Error, CS::Error>> {
        let mut id = [0u8; 4];
        let cs = self.cs.get_mut(slot).ok_or(FeRamError::InvalidSlot)?;
        let guard = CsGuard::select(cs).map_err(FeRamError::Cs)?;
        let spi_res = async {
            self.spi.write(&[CMD_RDID]).await?;
            self.spi.read(&mut id).await
        }
        .await;
        let cs_res = guard.deselect();
        finish(spi_res, cs_res)?;
        Ok(id)
    }

    /// Reads the 8-bit status register (`RDSR 0x05`).
    pub async fn read_status(&mut self, slot: usize) -> Result<u8, FeRamError<SPI::Error, CS::Error>> {
        let mut sr = [0u8; 1];
        let cs = self.cs.get_mut(slot).ok_or(FeRamError::InvalidSlot)?;
        let guard = CsGuard::select(cs).map_err(FeRamError::Cs)?;
        let spi_res = async {
            self.spi.write(&[CMD_RDSR]).await?;
            self.spi.read(&mut sr).await
        }
        .await;
        let cs_res = guard.deselect();
        finish(spi_res, cs_res)?;
        Ok(sr[0])
    }

    /// Writes the status register (`WREN` + `WRSR 0x01`).
    pub async fn write_status(
        &mut self,
        slot: usize,
        status: u8,
    ) -> Result<(), FeRamError<SPI::Error, CS::Error>> {
        self.send_opcode(slot, CMD_WREN).await?;
        let cs = self.cs.get_mut(slot).ok_or(FeRamError::InvalidSlot)?;
        let guard = CsGuard::select(cs).map_err(FeRamError::Cs)?;
        let spi_res = self.spi.write(&[CMD_WRSR, status]).await;
        let cs_res = guard.deselect();
        finish(spi_res, cs_res)
    }

    /// Puts a chip into low-power sleep mode if supported by its spec.
    pub async fn sleep(&mut self, slot: usize) -> Result<(), FeRamError<SPI::Error, CS::Error>> {
        if !self.spec.supports_sleep {
            return Ok(());
        }
        self.send_opcode(slot, CMD_SLEEP).await
    }

    /// Probes a single physical slot without mutating any FeRAM memory bytes:
    /// 1. Executes `RDID (0x9F)` and checks against `spec.expected_id` (allowing legacy
    ///    `0x00`/`0xFF` responses for `MB85RS256A` while rejecting mismatched densities).
    /// 2. Verifies hardware liveness by toggling `WEL` via `WREN -> RDSR -> WRDI -> RDSR`.
    pub async fn probe_slot(&mut self, slot: usize) -> Result<ChipProbe, FeRamError<SPI::Error, CS::Error>> {
        if slot >= N {
            return Err(FeRamError::InvalidSlot);
        }

        let id = self.read_id(slot).await?;
        let id_is_absent = id == [0x00; 4] || id == [0xFF; 4];

        // If the chip answered RDID with a non-trivial ID, verify density/manufacturer match.
        if let Some(expected) = self.spec.expected_id {
            if !id_is_absent {
                let same_family_and_density =
                    id[0] == expected[0] && id[1] == expected[1] && (id[2] & 0x1F) == (expected[2] & 0x1F);
                if id != expected && !same_family_and_density {
                    return Err(FeRamError::ProbeFailed { slot, id });
                }
            }
        }

        // Non-destructive liveness check supported by every SPI FeRAM (including MB85RS256A):
        // WREN must latch WEL=1, WRDI must clear WEL=0.
        self.send_opcode(slot, CMD_WREN).await?;
        let sr_after_wren = self.read_status(slot).await?;
        self.send_opcode(slot, CMD_WRDI).await?;
        let sr_after_wrdi = self.read_status(slot).await?;

        if (sr_after_wren & SR_WEL) == 0 || (sr_after_wrdi & SR_WEL) != 0 {
            return Err(FeRamError::ProbeFailed { slot, id });
        }

        if id_is_absent {
            Ok(ChipProbe::VerifiedLegacy)
        } else {
            Ok(ChipProbe::VerifiedId(id))
        }
    }

    /// Probes all `N` physical chip slots.
    pub async fn probe_all(&mut self) -> Result<[ChipProbe; N], FeRamError<SPI::Error, CS::Error>> {
        let mut results = [ChipProbe::VerifiedLegacy; N];
        for (slot, out) in results.iter_mut().enumerate() {
            *out = self.probe_slot(slot).await?;
        }
        Ok(results)
    }

    async fn send_opcode(&mut self, slot: usize, opcode: u8) -> Result<(), FeRamError<SPI::Error, CS::Error>> {
        let cs = self.cs.get_mut(slot).ok_or(FeRamError::InvalidSlot)?;
        let guard = CsGuard::select(cs).map_err(FeRamError::Cs)?;
        let spi_res = self.spi.write(&[opcode]).await;
        let cs_res = guard.deselect();
        finish(spi_res, cs_res)
    }

    fn encode_header(&self, opcode: u8, offset: usize, out: &mut [u8; MAX_HEADER_LEN]) -> usize {
        out[0] = opcode;
        match self.spec.addr_bytes {
            2 => {
                let addr = offset as u16;
                out[1] = (addr >> 8) as u8;
                out[2] = addr as u8;
                3
            }
            3 => {
                let addr = offset as u32;
                out[1] = (addr >> 16) as u8;
                out[2] = (addr >> 8) as u8;
                out[3] = addr as u8;
                4
            }
            _ => unreachable!("validated in FeRamBank::new"),
        }
    }

    fn check_bounds(&self, slot: usize, offset: usize, len: usize) -> Result<(), FeRamError<SPI::Error, CS::Error>> {
        if slot >= N {
            return Err(FeRamError::InvalidSlot);
        }
        let end = offset.checked_add(len).ok_or(FeRamError::OutOfRange)?;
        if end > self.spec.capacity_bytes {
            return Err(FeRamError::OutOfRange);
        }
        Ok(())
    }
}

impl<SPI, CS, const N: usize> ChipBank for FeRamBank<SPI, CS, N>
where
    SPI: SpiBus<u8>,
    CS: OutputPin,
{
    type Error = FeRamError<SPI::Error, CS::Error>;

    fn slot_count(&self) -> usize {
        N
    }

    fn chip_capacity_bytes(&self) -> usize {
        self.spec.capacity_bytes
    }

    async fn read_chip(
        &mut self,
        slot: usize,
        offset: usize,
        out: &mut [u8],
    ) -> Result<(), Self::Error> {
        self.check_bounds(slot, offset, out.len())?;
        if out.is_empty() {
            return Ok(());
        }

        let mut hdr = [0u8; MAX_HEADER_LEN];
        let hdr_len = self.encode_header(CMD_READ, offset, &mut hdr);

        let cs = &mut self.cs[slot];
        let guard = CsGuard::select(cs).map_err(FeRamError::Cs)?;
        let spi_res = async {
            self.spi.write(&hdr[..hdr_len]).await?;
            self.spi.read(out).await
        }
        .await;
        let cs_res = guard.deselect();
        finish(spi_res, cs_res)
    }

    async fn write_chip(
        &mut self,
        slot: usize,
        offset: usize,
        data: &[u8],
    ) -> Result<(), Self::Error> {
        self.check_bounds(slot, offset, data.len())?;
        if data.is_empty() {
            return Ok(());
        }

        let mut remaining = data;
        let mut cursor = offset;

        while !remaining.is_empty() {
            let chunk_len = min(remaining.len(), BLOCK_SIZE);
            let (chunk, tail) = remaining.split_at(chunk_len);

            self.send_opcode(slot, CMD_WREN).await?;

            let mut hdr = [0u8; MAX_HEADER_LEN];
            let hdr_len = self.encode_header(CMD_WRITE, cursor, &mut hdr);
            self.tx_buf[..hdr_len].copy_from_slice(&hdr[..hdr_len]);
            self.tx_buf[hdr_len..hdr_len + chunk_len].copy_from_slice(chunk);

            let cs = &mut self.cs[slot];
            let guard = CsGuard::select(cs).map_err(FeRamError::Cs)?;
            let spi_res = self.spi.write(&self.tx_buf[..hdr_len + chunk_len]).await;
            let cs_res = guard.deselect();
            finish(spi_res, cs_res)?;

            cursor += chunk_len;
            remaining = tail;
        }

        Ok(())
    }
}

fn finish<R, SpiErr, CsErr>(
    spi_res: Result<R, SpiErr>,
    cs_res: Result<(), CsErr>,
) -> Result<R, FeRamError<SpiErr, CsErr>> {
    match (spi_res, cs_res) {
        (Err(e), _) => Err(FeRamError::Spi(e)),
        (Ok(_), Err(e)) => Err(FeRamError::Cs(e)),
        (Ok(v), Ok(())) => Ok(v),
    }
}
