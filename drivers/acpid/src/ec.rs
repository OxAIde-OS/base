use std::time::Duration;

use acpi::aml::AmlError;
use acpi::aml::op_region::{OpRegion, RegionHandler, RegionSpace};
use common::io::{Io, Pio};
use common::timeout::Timeout;
use log::*;

const EC_DATA: u16 = 0x62;
const EC_SC: u16 = 0x66;

const OBF: u8 = 1 << 0; // output full / data ready for host <> empty
const IBF: u8 = 1 << 1; // input full / data ready for ec <> empty
const CMD: u8 = 1 << 3; // byte in data reg is command <> data
const BURST: u8 = 1 << 4; // burst mode <> normal mode
const SCI_EVT: u8 = 1 << 5; // sci event pending <> not
const SMI_EVT: u8 = 1 << 6; // smi event pending <> not

const RD_EC: u8 = 0x80;
const WR_EC: u8 = 0x81;
const BE_EC: u8 = 0x82;
const BD_EC: u8 = 0x83;
const QR_EC: u8 = 0x84;

const BURST_ACK: u8 = 0x90;

pub const DEFAULT_EC_TIMEOUT: Duration = Duration::from_millis(10);

#[repr(transparent)]
pub struct ScBits(u8);
#[allow(dead_code)]
impl ScBits {
    const fn obf(&self) -> bool {
        (self.0 & OBF) != 0
    }
    const fn ibf(&self) -> bool {
        (self.0 & IBF) != 0
    }
    const fn cmd(&self) -> bool {
        (self.0 & CMD) != 0
    }
    const fn burst(&self) -> bool {
        (self.0 & BURST) != 0
    }
    const fn sci_evt(&self) -> bool {
        (self.0 & SCI_EVT) != 0
    }
    const fn smi_evt(&self) -> bool {
        (self.0 & SMI_EVT) != 0
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Ec {
    sc: u16,
    data: u16,

    timeout: Duration,
}
impl Ec {
    pub fn new() -> Self {
        Self {
            sc: EC_SC,
            data: EC_DATA,
            timeout: DEFAULT_EC_TIMEOUT,
        }
    }
    #[allow(dead_code)]
    pub fn with_address(sc: u16, data: u16, timeout: Duration) -> Self {
        Self { sc, data, timeout }
    }
    #[inline]
    fn read_reg_sc(&self) -> ScBits {
        ScBits(Pio::<u8>::new(self.sc).read())
    }
    #[inline]
    fn read_reg_data(&self) -> u8 {
        Pio::<u8>::new(self.data).read()
    }
    #[inline]
    fn write_reg_sc(&self, value: u8) {
        Pio::<u8>::new(self.sc).write(value);
    }
    #[inline]
    fn write_reg_data(&self, value: u8) {
        Pio::<u8>::new(self.data).write(value);
    }
    #[inline]
    fn wait_for_write_ready(&self) -> Option<()> {
        let timeout = Timeout::new(self.timeout);
        loop {
            if !self.read_reg_sc().ibf() {
                return Some(());
            }
            timeout.run().ok()?;
        }
    }
    #[inline]
    fn wait_for_read_ready(&self) -> Option<()> {
        let timeout = Timeout::new(self.timeout);
        loop {
            if self.read_reg_sc().obf() {
                return Some(());
            }
            timeout.run().ok()?;
        }
    }

    //https://uefi.org/htmlspecs/ACPI_Spec_6_4_html/12_ACPI_Embedded_Controller_Interface_Specification/embedded-controller-command-set.html
    pub fn read(&self, address: u8) -> Option<u8> {
        trace!("ec read addr: {:x}", address);
        self.wait_for_write_ready()?;

        self.write_reg_sc(RD_EC);

        self.wait_for_write_ready()?;

        self.write_reg_data(address);

        self.wait_for_read_ready()?;

        let val = self.read_reg_data();
        trace!("got: {:x}", val);
        Some(val)
    }
    pub fn write(&self, address: u8, value: u8) -> Option<()> {
        trace!("ec write addr: {:x}, with: {:x}", address, value);
        self.wait_for_write_ready()?;

        self.write_reg_sc(WR_EC);

        self.wait_for_write_ready()?;

        self.write_reg_data(address);

        self.wait_for_write_ready()?;

        self.write_reg_data(value);
        trace!("done");
        Some(())
    }
    // disabled if not met
    //    First Access - 400 microseconds
    //    Subsequent Accesses - 50 microseconds each
    //    Total Burst Time - 1 millisecond
    //Accesses should be responded to within 50 microseconds.
    fn enable_burst(&self) -> bool {
        trace!("ec burst enable");
        self.wait_for_write_ready();

        self.write_reg_sc(BE_EC);

        self.wait_for_read_ready();

        let res = self.read_reg_data() == BURST_ACK;
        trace!("success: {}", res);
        res
    }
    fn disable_burst(&self) {
        trace!("ec burst disable");
        self.wait_for_write_ready();
        self.write_reg_sc(BD_EC);
        trace!("done");
    }
    /// Burst Enable then Burst Disable, once at startup. The Surface Pro 3's
    /// EC stays silent after a cold boot (no SCIs, no _Qxx events: lid and
    /// power button dead; EC byte 0x04 = 0x19) until the OS sends its first
    /// Burst Enable. Linux does so with its first EC transaction (a
    /// multi-byte field read), which is why the EC worked under Linux and
    /// after warm reboots from it. Verified on the SP3: 0x19 -> 0x71 and EC
    /// reads raise GPE 0x38 from then on. Harmless on other ECs.
    pub fn wake(&self) -> bool {
        // A stale byte in the data register would be taken for the ack.
        if self.read_reg_sc().obf() {
            let _ = self.read_reg_data();
        }
        let acked = self.enable_burst();
        self.disable_burst();
        acked
    }
    /// The EC has an event (SCI_EVT) waiting to be queried.
    pub(crate) fn sci_event_pending(&self) -> bool {
        let sc = self.read_reg_sc();
        // 0xFF: no EC at this port (e.g. QEMU); every bit would read as set.
        sc.0 != 0xFF && sc.sci_evt()
    }
    //OSPM driver sends this command when the SCI_EVT flag in the EC_SC register is set.
    pub(crate) fn queue_query(&mut self) -> u8 {
        trace!("ec query");
        self.wait_for_write_ready();

        self.write_reg_sc(QR_EC);

        self.wait_for_read_ready();

        let val = self.read_reg_data();
        trace!("got: {}", val);
        val
    }
}
/// EC address of a byte at `offset` into `region` (EC space is 256 bytes).
fn ec_address(region: &OpRegion, offset: usize) -> Result<u8, AmlError> {
    u8::try_from(region.base as usize + offset).map_err(|_| AmlError::NoHandlerForRegionAccess(RegionSpace::EmbeddedControl))
}

impl Ec {
    fn read_wide(&self, region: &OpRegion, offset: usize, bytes: usize) -> Result<u64, AmlError> {
        let mut v = 0u64;
        for i in 0..bytes {
            v |= u64::from(RegionHandler::read_u8(self, region, offset + i)?) << (8 * i);
        }
        Ok(v)
    }
    fn write_wide(&self, region: &OpRegion, offset: usize, bytes: usize, value: u64) -> Result<(), AmlError> {
        for i in 0..bytes {
            RegionHandler::write_u8(self, region, offset + i, (value >> (8 * i)) as u8)?;
        }
        Ok(())
    }
}

impl RegionHandler for Ec {
    fn read_u8(
        &self,
        region: &acpi::aml::op_region::OpRegion,
        offset: usize,
    ) -> Result<u8, acpi::aml::AmlError> {
        assert_eq!(region.space, RegionSpace::EmbeddedControl);
        // `offset` is relative to the OperationRegion's base: the SP3 has EC
        // regions at 0x09 (PWRS: AC and battery-present bits) and 0x0B (BATS).
        self.read(ec_address(region, offset)?).ok_or(AmlError::MutexAcquireTimeout) // TODO proper error type
    }
    fn write_u8(
        &self,
        region: &OpRegion,
        offset: usize,
        value: u8,
    ) -> Result<(), acpi::aml::AmlError> {
        assert_eq!(region.space, RegionSpace::EmbeddedControl);
        self.write(ec_address(region, offset)?, value)
            .ok_or(AmlError::MutexAcquireTimeout) // TODO proper error type
    }
    // Wider fields are read and written as consecutive byte transactions,
    // least significant byte first, as Linux's EC driver does. The SP3's
    // battery methods (_BST, _BIX) use 16- and 32-bit EC fields; refusing
    // them made every battery evaluation fail.
    fn read_u16(&self, region: &OpRegion, offset: usize) -> Result<u16, acpi::aml::AmlError> {
        Ok(self.read_wide(region, offset, 2)? as u16)
    }
    fn read_u32(&self, region: &OpRegion, offset: usize) -> Result<u32, acpi::aml::AmlError> {
        Ok(self.read_wide(region, offset, 4)? as u32)
    }
    fn read_u64(&self, region: &OpRegion, offset: usize) -> Result<u64, acpi::aml::AmlError> {
        self.read_wide(region, offset, 8)
    }
    fn write_u16(&self, region: &OpRegion, offset: usize, value: u16) -> Result<(), acpi::aml::AmlError> {
        self.write_wide(region, offset, 2, value.into())
    }
    fn write_u32(&self, region: &OpRegion, offset: usize, value: u32) -> Result<(), acpi::aml::AmlError> {
        self.write_wide(region, offset, 4, value.into())
    }
    fn write_u64(&self, region: &OpRegion, offset: usize, value: u64) -> Result<(), acpi::aml::AmlError> {
        self.write_wide(region, offset, 8, value)
    }
}
