//! ZynqMP GPIO register map and bit math per AMD/Xilinx UG1087.
//!
//! Base physical address on Zynq UltraScale+: `0xFF0A0000`.
//! The controller has 6 banks:
//! - Bank 0: MIO 0-25 (26 pins)
//! - Bank 1: MIO 26-51 (26 pins)
//! - Bank 2: MIO 52-77 (26 pins)
//! - Bank 3: EMIO 78-109 (32 pins)
//! - Bank 4: EMIO 110-141 (32 pins)
//! - Bank 5: EMIO 142-173 (32 pins)

#![allow(dead_code)]

pub const NUM_BANKS: usize = 6;
pub const MAX_PINS: u32 = 174;

// ---------------------------------------------------------------------------
// Register offsets (UG1087)

/// Masked data write lower 16 bits (LSW) for bank `b` (0..=5).
pub const fn mask_data_lsw(bank: usize) -> usize {
    0x000 + bank * 8
}

/// Masked data write upper 16 bits (MSW) for bank `b` (0..=5).
pub const fn mask_data_msw(bank: usize) -> usize {
    0x004 + bank * 8
}

/// Output data read/write for bank `b` (0..=5).
pub const fn data(bank: usize) -> usize {
    0x040 + bank * 4
}

/// Input data read-only for bank `b` (0..=5).
pub const fn data_ro(bank: usize) -> usize {
    0x060 + bank * 4
}

// Bank control and interrupt registers (stride 0x40 per bank, Bank 0 starts at 0x200):

/// Direction mode (0 = input, 1 = output) for bank `b` (0..=5).
pub const fn dirm(bank: usize) -> usize {
    0x204 + bank * 0x40
}

/// Output enable (0 = disabled/high-Z, 1 = output enabled) for bank `b` (0..=5).
pub const fn oen(bank: usize) -> usize {
    0x208 + bank * 0x40
}

/// Interrupt mask status (1 = disabled, 0 = enabled) for bank `b` (0..=5).
pub const fn int_mask(bank: usize) -> usize {
    0x20C + bank * 0x40
}

/// Interrupt enable (write 1 to unmask) for bank `b` (0..=5).
pub const fn int_en(bank: usize) -> usize {
    0x210 + bank * 0x40
}

/// Interrupt disable (write 1 to mask) for bank `b` (0..=5).
pub const fn int_dis(bank: usize) -> usize {
    0x214 + bank * 0x40
}

/// Interrupt status (write 1 to clear) for bank `b` (0..=5).
pub const fn int_stat(bank: usize) -> usize {
    0x218 + bank * 0x40
}

/// Interrupt type (0 = level, 1 = edge) for bank `b` (0..=5).
pub const fn int_type(bank: usize) -> usize {
    0x21C + bank * 0x40
}

/// Interrupt polarity (0 = active-low/falling, 1 = active-high/rising) for bank `b` (0..=5).
pub const fn int_polarity(bank: usize) -> usize {
    0x220 + bank * 0x40
}

/// Interrupt on any edge (1 = both edges) for bank `b` (0..=5).
pub const fn int_any(bank: usize) -> usize {
    0x224 + bank * 0x40
}

// ---------------------------------------------------------------------------
// Bank and pin mapping

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct PinLocation {
    pub bank: usize,
    pub bit: u32,
}

/// Maps a global line number (0..173) to its GPIO bank and bit within that bank.
pub fn line_to_pin(line: u32) -> Option<PinLocation> {
    match line {
        0..=25 => Some(PinLocation { bank: 0, bit: line }),
        26..=51 => Some(PinLocation { bank: 1, bit: line - 26 }),
        52..=77 => Some(PinLocation { bank: 2, bit: line - 52 }),
        78..=109 => Some(PinLocation { bank: 3, bit: line - 78 }),
        110..=141 => Some(PinLocation { bank: 4, bit: line - 110 }),
        142..=173 => Some(PinLocation { bank: 5, bit: line - 142 }),
        _ => None,
    }
}

/// Computes the register offset and 32-bit word for an atomic masked write.
///
/// Per UG1087:
/// - Upper 16 bits [31:16] are mask bits (0 = write enabled, 1 = write masked/protected).
/// - Lower 16 bits [15:0] are data bits.
///
/// If `bit < 16`, uses `MASK_DATA_n_LSW`.
/// If `bit >= 16`, uses `MASK_DATA_n_MSW`.
pub fn mask_data_reg_and_val(bank: usize, bit: u32, value: bool) -> (usize, u32) {
    assert!(bit < 32);
    let val_bit = if value { 1u32 } else { 0u32 };
    if bit < 16 {
        let mask = !(1u32 << bit) & 0xFFFF;
        let data = val_bit << bit;
        let word = (mask << 16) | data;
        (mask_data_lsw(bank), word)
    } else {
        let b = bit - 16;
        let mask = !(1u32 << b) & 0xFFFF;
        let data = val_bit << b;
        let word = (mask << 16) | data;
        (mask_data_msw(bank), word)
    }
}

// ---------------------------------------------------------------------------
// Hardware controller wrapper

pub struct ZynqmpGpio(*mut u8);

unsafe impl Send for ZynqmpGpio {}
unsafe impl Sync for ZynqmpGpio {}

impl ZynqmpGpio {
    /// Create a controller accessor from mapped MMIO base pointer.
    ///
    /// # Safety
    /// Base must point to mapped MMIO for the ZynqMP GPIO device (`0xFF0A0000`).
    pub unsafe fn new(base: *mut u8) -> Self {
        Self(base)
    }

    pub fn read(&self, reg: usize) -> u32 {
        unsafe { core::ptr::read_volatile(self.0.add(reg) as *const u32) }
    }

    pub fn write(&self, reg: usize, val: u32) {
        unsafe { core::ptr::write_volatile(self.0.add(reg) as *mut u32, val) }
    }

    pub fn set_direction_output(&self, line: u32) -> Result<(), &'static str> {
        let pin = line_to_pin(line).ok_or("invalid gpio line")?;
        let bit = 1u32 << pin.bit;
        let d = self.read(dirm(pin.bank));
        self.write(dirm(pin.bank), d | bit);
        let o = self.read(oen(pin.bank));
        self.write(oen(pin.bank), o | bit);
        Ok(())
    }

    pub fn set_direction_input(&self, line: u32) -> Result<(), &'static str> {
        let pin = line_to_pin(line).ok_or("invalid gpio line")?;
        let bit = 1u32 << pin.bit;
        let o = self.read(oen(pin.bank));
        self.write(oen(pin.bank), o & !bit);
        let d = self.read(dirm(pin.bank));
        self.write(dirm(pin.bank), d & !bit);
        Ok(())
    }

    pub fn write_pin(&self, line: u32, value: bool) -> Result<(), &'static str> {
        let pin = line_to_pin(line).ok_or("invalid gpio line")?;
        let (reg, word) = mask_data_reg_and_val(pin.bank, pin.bit, value);
        self.write(reg, word);
        Ok(())
    }

    pub fn read_pin(&self, line: u32) -> Result<bool, &'static str> {
        let pin = line_to_pin(line).ok_or("invalid gpio line")?;
        let ro = self.read(data_ro(pin.bank));
        Ok(((ro >> pin.bit) & 1) != 0)
    }

    pub fn pulse_low(&self, line: u32, low_ms: u64) -> Result<(), &'static str> {
        self.set_direction_output(line)?;
        self.write_pin(line, false)?;
        std::thread::sleep(std::time::Duration::from_millis(low_ms));
        self.write_pin(line, true)?;
        // Let the device come out of reset before anyone probes it (the WILC
        // needs ~10 ms after its enable rises).
        std::thread::sleep(std::time::Duration::from_millis(20));
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Unit tests

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_line_to_pin_mapping() {
        // Bank 0: MIO 0..=25
        assert_eq!(line_to_pin(0), Some(PinLocation { bank: 0, bit: 0 }));
        assert_eq!(line_to_pin(7), Some(PinLocation { bank: 0, bit: 7 })); // WIFI_EN
        assert_eq!(line_to_pin(25), Some(PinLocation { bank: 0, bit: 25 }));

        // Bank 1: MIO 26..=51
        assert_eq!(line_to_pin(26), Some(PinLocation { bank: 1, bit: 0 }));
        assert_eq!(line_to_pin(51), Some(PinLocation { bank: 1, bit: 25 }));

        // Bank 2: MIO 52..=77
        assert_eq!(line_to_pin(52), Some(PinLocation { bank: 2, bit: 0 }));
        assert_eq!(line_to_pin(77), Some(PinLocation { bank: 2, bit: 25 }));

        // Bank 3: EMIO 78..=109
        assert_eq!(line_to_pin(78), Some(PinLocation { bank: 3, bit: 0 }));
        assert_eq!(line_to_pin(109), Some(PinLocation { bank: 3, bit: 31 }));

        // Bank 4: EMIO 110..=141
        assert_eq!(line_to_pin(110), Some(PinLocation { bank: 4, bit: 0 }));
        assert_eq!(line_to_pin(141), Some(PinLocation { bank: 4, bit: 31 }));

        // Bank 5: EMIO 142..=173
        assert_eq!(line_to_pin(142), Some(PinLocation { bank: 5, bit: 0 }));
        assert_eq!(line_to_pin(173), Some(PinLocation { bank: 5, bit: 31 }));

        // Out of bounds
        assert_eq!(line_to_pin(174), None);
        assert_eq!(line_to_pin(200), None);
    }

    #[test]
    fn test_register_offsets() {
        // MASK_DATA offsets:
        assert_eq!(mask_data_lsw(0), 0x000);
        assert_eq!(mask_data_msw(0), 0x004);
        assert_eq!(mask_data_lsw(1), 0x008);
        assert_eq!(mask_data_msw(1), 0x00C);
        assert_eq!(mask_data_lsw(2), 0x010);
        assert_eq!(mask_data_msw(2), 0x014);
        assert_eq!(mask_data_lsw(5), 0x028);
        assert_eq!(mask_data_msw(5), 0x02C);

        // DATA and DATA_RO:
        assert_eq!(data(0), 0x040);
        assert_eq!(data(1), 0x044);
        assert_eq!(data(5), 0x054);
        assert_eq!(data_ro(0), 0x060);
        assert_eq!(data_ro(1), 0x064);
        assert_eq!(data_ro(5), 0x074);

        // Bank 0 control/interrupt:
        assert_eq!(dirm(0), 0x204);
        assert_eq!(oen(0), 0x208);
        assert_eq!(int_mask(0), 0x20C);
        assert_eq!(int_en(0), 0x210);
        assert_eq!(int_dis(0), 0x214);
        assert_eq!(int_stat(0), 0x218);
        assert_eq!(int_type(0), 0x21C);
        assert_eq!(int_polarity(0), 0x220);
        assert_eq!(int_any(0), 0x224);

        // Bank 1 control/interrupt (stride 0x40):
        assert_eq!(dirm(1), 0x244);
        assert_eq!(oen(1), 0x248);
        assert_eq!(int_stat(1), 0x258);

        // Bank 5 control/interrupt:
        assert_eq!(dirm(5), 0x344);
        assert_eq!(oen(5), 0x348);
        assert_eq!(int_stat(5), 0x358);
    }

    #[test]
    fn test_mask_data_math() {
        // Line 7 (MIO 7) -> Bank 0, bit 7 (< 16 -> LSW)
        // Bit 7 unmasked: mask bit 7 is 0, other 15 bits are 1 -> 0xFF7F
        // Data bit 7 = 1 -> 0x0080
        // Combined word: (0xFF7F << 16) | 0x0080 = 0xFF7F0080
        let (reg, word) = mask_data_reg_and_val(0, 7, true);
        assert_eq!(reg, 0x000);
        assert_eq!(word, 0xFF7F_0080);

        // Bit 7 = 0
        let (reg, word) = mask_data_reg_and_val(0, 7, false);
        assert_eq!(reg, 0x000);
        assert_eq!(word, 0xFF7F_0000);

        // Bit 0 = 1
        let (reg, word) = mask_data_reg_and_val(0, 0, true);
        assert_eq!(reg, 0x000);
        assert_eq!(word, 0xFFFE_0001);

        // Bit 18 (Bank 3, bit 18 >= 16 -> MSW, bit 2 within MSW)
        // b = 18 - 16 = 2
        // Mask: !(1 << 2) & 0xFFFF = 0xFFFB
        // Data: 1 << 2 = 0x0004
        let (reg, word) = mask_data_reg_and_val(3, 18, true);
        assert_eq!(reg, mask_data_msw(3));
        assert_eq!(word, 0xFFFB_0004);
    }
}
