//! Single-touch support for HID digitizers (touch screens and pens).
//!
//! Orbital has no multitouch protocol, so touch screens are presented as an
//! absolute pointer: the first finger moves the cursor and its Tip Switch acts
//! as the left button. This mirrors how FreeBSD's hms(4) treats absolute
//! pointers and how hmt(4) identifies contacts (sys/dev/hid/hms.c, hmt.c,
//! BSD-2-Clause, Copyright (c) 2020 Vladimir Kondratyev). Only the approach is
//! borrowed; no code is copied.
//!
//! Needed for the N-Trig touch screen in the Microsoft Surface Pro 3
//! (USB 1B96:1B05), and any other USB HID touch screen.

use std::collections::HashMap;

use rehid::hidreport::{Field, FieldAttributes, Report, ReportDescriptor};

pub const PAGE_GENERIC_DESKTOP: u16 = 0x01;
pub const PAGE_DIGITIZER: u16 = 0x0D;

const USAGE_X: u16 = 0x30;
const USAGE_Y: u16 = 0x31;

const DIG_PEN: u16 = 0x02;
const DIG_TOUCH_SCREEN: u16 = 0x04;
const DIG_FINGER: u16 = 0x22;
pub const DIG_TIP_SWITCH: u16 = 0x42;

/// Key identifying a field: (report id, field id), same as rehid's ReportEvent.
pub type FieldKey = (Option<u8>, u32);

/// What we do with an event coming from a given field.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FieldRole {
    /// Primary contact's position/tip. Handle normally.
    Primary,
    /// Belongs to a secondary finger in a multitouch report. Drop it.
    SecondaryContact,
}

pub struct DigitizerMap {
    /// Tip Switch fields that mean "click": inside a Touch Screen or Pen
    /// collection. A touchpad's tip switch only means a finger is resting on
    /// it (its click is a Button usage); treating it as a click made resting
    /// fingers press and release the left button and broke mouse drags.
    pub tip_click: std::collections::HashSet<FieldKey>,
    /// Logical range of every absolute variable field, used for scaling.
    pub abs_ranges: HashMap<FieldKey, (i64, i64)>,
    /// Role of fields inside Finger collections.
    pub roles: HashMap<FieldKey, FieldRole>,
    /// True if the device has any touch screen / pen / finger collection.
    pub is_digitizer: bool,
}

fn has_usage(collections: &[rehid::hidreport::Collection], page: u16, id: u16) -> bool {
    collections.iter().any(|c| {
        c.usages()
            .iter()
            .any(|u| u16::from(u.usage_page) == page && u16::from(u.usage_id) == id)
    })
}

impl DigitizerMap {
    pub fn new(descriptor: &ReportDescriptor) -> Self {
        let mut abs_ranges = HashMap::new();
        let mut roles = HashMap::new();
        let mut is_digitizer = false;
        let mut tip_click = std::collections::HashSet::new();

        for report in descriptor.input_reports() {
            let report_id = report.report_id().map(u8::from);
            // Within one report, fields appear in descriptor order, so the
            // first X, Y and Tip Switch inside a Finger collection belong to
            // the first contact slot.
            let mut seen_x = false;
            let mut seen_y = false;
            let mut seen_tip = false;

            for field in report.fields() {
                let key = (report_id, u32::from(field.id()));
                let Field::Variable(var) = field else {
                    continue;
                };
                let page = u16::from(var.usage.usage_page);
                let usage = u16::from(var.usage.usage_id);

                if !var.is_relative() {
                    let min = i64::from(i32::from(var.logical_minimum));
                    let max = i64::from(i32::from(var.logical_maximum));
                    if max > min {
                        abs_ranges.insert(key, (min, max));
                    }
                }

                let collections = field.collections();
                if (page, usage) == (PAGE_DIGITIZER, DIG_TIP_SWITCH)
                    && (has_usage(collections, PAGE_DIGITIZER, DIG_TOUCH_SCREEN)
                        || has_usage(collections, PAGE_DIGITIZER, DIG_PEN))
                {
                    tip_click.insert(key);
                }
                if has_usage(collections, PAGE_DIGITIZER, DIG_TOUCH_SCREEN)
                    || has_usage(collections, PAGE_DIGITIZER, DIG_PEN)
                {
                    is_digitizer = true;
                }
                if !has_usage(collections, PAGE_DIGITIZER, DIG_FINGER) {
                    continue;
                }
                is_digitizer = true;

                let seen = match (page, usage) {
                    (PAGE_GENERIC_DESKTOP, USAGE_X) => &mut seen_x,
                    (PAGE_GENERIC_DESKTOP, USAGE_Y) => &mut seen_y,
                    (PAGE_DIGITIZER, DIG_TIP_SWITCH) => &mut seen_tip,
                    _ => continue,
                };
                let role = if *seen {
                    FieldRole::SecondaryContact
                } else {
                    FieldRole::Primary
                };
                *seen = true;
                roles.insert(key, role);
            }
        }

        if is_digitizer {
            log::info!(
                "digitizer detected: {} absolute fields, {} contact fields",
                abs_ranges.len(),
                roles.len()
            );
        }

        Self {
            abs_ranges,
            roles,
            is_digitizer,
            tip_click,
        }
    }

    pub fn is_secondary(&self, key: &FieldKey) -> bool {
        self.roles.get(key) == Some(&FieldRole::SecondaryContact)
    }

    /// Scale an absolute value to the 0..=65535 range Orbital expects.
    /// Falls back to the historical 0..=32767 assumption if the range is unknown.
    pub fn scale_abs(&self, key: &FieldKey, value: i64) -> i32 {
        let (min, max) = self.abs_ranges.get(key).copied().unwrap_or((0, 32767));
        let clamped = value.clamp(min, max);
        (((clamped - min) * 65535) / (max - min)) as i32
    }
}
