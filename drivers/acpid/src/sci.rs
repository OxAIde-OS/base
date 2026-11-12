//! ACPI System Control Interrupt: PM1 fixed events and GPE dispatch.
//!
//! The SCI is a level-triggered legacy IRQ (9 on PCs). The kernel masks it
//! when it fires; we read PM1 and GPE status, handle and clear what is both
//! set and enabled, then acknowledge, which unmasks it. Only events we
//! enable here can keep the line asserted, so nothing else is enabled.

use common::io::{Io, Pio};

use crate::acpi::AcpiContext;

/// PM1 status / enable bit for the power button.
const PWRBTN: u16 = 1 << 8;

pub struct Sci {
    pm1a_sts: u16,
    pm1a_en: u16,
    gpe0_sts: u16,
    gpe0_en: u16,
    gpe0_half: u16,
    gpe0_len: u16,
    /// The EC's GPE (`_GPE` of the EC device), dispatched to `_Qxx` queries.
    pub ec_gpe: Option<u8>,
}

#[derive(Default)]
pub struct SciEvents {
    pub power_button: bool,
    pub ec: bool,
}

impl Sci {
    pub fn new(ctx: &AcpiContext, ec_gpe: Option<u8>) -> Option<Self> {
        let fadt = ctx.fadt()?;
        let pm1a_evt = fadt.pm1a_event_block as u16;
        let pm1_len = u16::from(fadt.pm1_event_length);
        if pm1a_evt == 0 || pm1_len < 4 {
            return None;
        }
        let gpe0 = fadt.gpe0_block as u16;
        let gpe0_len = u16::from(fadt.gpe0_ength);
        Some(Sci {
            pm1a_sts: pm1a_evt,
            pm1a_en: pm1a_evt + pm1_len / 2,
            gpe0_sts: gpe0,
            gpe0_en: gpe0 + gpe0_len / 2,
            gpe0_half: if gpe0 == 0 { 0 } else { gpe0_len / 2 },
            ec_gpe: ec_gpe.filter(|&g| u16::from(g) / 8 < gpe0_len / 2),
            gpe0_len,
        })
    }

    fn gpe_reg(&self, gpe: u8) -> (u16, u8) {
        (u16::from(gpe) / 8, 1 << (gpe % 8))
    }

    /// Enable the power button and the EC GPE, clearing stale status first.
    pub fn enable(&mut self) {
        self.ec_gpe = self.ec_gpe.filter(|&g| u16::from(g) / 8 < self.gpe0_len / 2);
        Pio::<u16>::new(self.pm1a_sts).write(PWRBTN);
        let en = Pio::<u16>::new(self.pm1a_en).read();
        Pio::<u16>::new(self.pm1a_en).write(en | PWRBTN);
        if let Some(gpe) = self.ec_gpe {
            let (off, bit) = self.gpe_reg(gpe);
            Pio::<u8>::new(self.gpe0_sts + off).write(bit);
            let en = Pio::<u8>::new(self.gpe0_en + off).read();
            Pio::<u8>::new(self.gpe0_en + off).write(en | bit);
        }
        log::info!(
            "SCI: power button{} enabled (PM1 {:#x}, GPE0 {:#x})",
            match self.ec_gpe {
                Some(g) => format!(" and EC GPE {g:#04x}"),
                None => String::new(),
            },
            self.pm1a_sts,
            self.gpe0_sts
        );
    }

    /// Handle and clear every event that is both set and enabled.
    pub fn handle(&self, ctx: &AcpiContext) -> SciEvents {
        let mut ev = SciEvents::default();

        let sts = Pio::<u16>::new(self.pm1a_sts).read();
        let en = Pio::<u16>::new(self.pm1a_en).read();
        let active = sts & en;
        if active != 0 {
            // RW1C; only the bits we own.
            Pio::<u16>::new(self.pm1a_sts).write(active);
            if active & PWRBTN != 0 {
                ev.power_button = true;
            }
        }

        for off in 0..self.gpe0_half {
            let sts = Pio::<u8>::new(self.gpe0_sts + off).read();
            let en = Pio::<u8>::new(self.gpe0_en + off).read();
            let active = sts & en;
            if active == 0 {
                continue;
            }
            for b in 0..8u8 {
                if active & (1 << b) == 0 {
                    continue;
                }
                let gpe = (off as u8) * 8 + b;
                if Some(gpe) == self.ec_gpe {
                    ev.ec = true;
                } else {
                    run_gpe_method(ctx, gpe);
                }
            }
            // Clear after handling: for level GPEs the source has been
            // serviced, so the status does not latch again at once.
            Pio::<u8>::new(self.gpe0_sts + off).write(active);
        }
        ev
    }
}

fn run_gpe_method(ctx: &AcpiContext, gpe: u8) {
    use std::str::FromStr;
    for kind in ['L', 'E'] {
        let path = format!("\\_GPE._{kind}{gpe:02X}");
        let Ok(name) = ::acpi::aml::namespace::AmlName::from_str(&path) else {
            continue;
        };
        match ctx.aml_eval(name, Vec::new()) {
            Ok(_) => {
                log::info!("SCI: GPE {gpe:#04x}: ran {path}");
                return;
            }
            Err(_) => continue,
        }
    }
    log::warn!("SCI: GPE {gpe:#04x} has no _Lxx/_Exx method");
}
