use std::error::Error;

mod acpi;
mod devicetree;
mod legacy;

pub use self::acpi::AcpiBackend;
pub use self::devicetree::DeviceTreeBackend;
pub use self::legacy::LegacyBackend;

pub trait Backend {
    fn new() -> Result<Self, Box<dyn Error>>
    where
        Self: Sized;
    /// Runs before pcid is spawned: drivers that pcid itself depends on
    /// (bpmpd for a Tegra PCIe host). Default: nothing.
    fn early(&mut self) -> Result<(), Box<dyn Error>> {
        Ok(())
    }
    fn probe(&mut self) -> Result<(), Box<dyn Error>>;
}
