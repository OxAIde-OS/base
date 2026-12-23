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
    /// (contact slot, 0 = X / 1 = Y / 2 = Tip Switch) of every field inside a Finger collection, for gestures.
    pub slot_fields: HashMap<FieldKey, (usize, u8)>,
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
        let mut slot_fields = HashMap::new();
        let mut is_digitizer = false;
        let mut tip_click = std::collections::HashSet::new();

        for report in descriptor.input_reports() {
            let report_id = report.report_id().map(u8::from);
            // Within one report, fields appear in descriptor order, so the
            // first X, Y and Tip Switch inside a Finger collection belong to
            // the first contact slot.
            let mut seen_x = 0usize;
            let mut seen_y = 0usize;
            let mut seen_tip = 0usize;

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

                let (seen, kind) = match (page, usage) {
                    (PAGE_GENERIC_DESKTOP, USAGE_X) => (&mut seen_x, 0u8),
                    (PAGE_GENERIC_DESKTOP, USAGE_Y) => (&mut seen_y, 1u8),
                    (PAGE_DIGITIZER, DIG_TIP_SWITCH) => (&mut seen_tip, 2u8),
                    _ => continue,
                };
                let role = if *seen > 0 {
                    FieldRole::SecondaryContact
                } else {
                    FieldRole::Primary
                };
                if *seen < MAX_CONTACTS {
                    slot_fields.insert(key, (*seen, kind));
                }
                *seen += 1;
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
            slot_fields,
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

pub const MAX_CONTACTS: usize = 10;

/// Last known state of one contact slot (position scaled to 0..=65535).
#[derive(Clone, Copy, Default)]
pub struct Contact {
    pub x: i32,
    pub y: i32,
    pub tip: bool,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum TouchState {
    Idle,
    /// Finger down, not moved yet: a tap (click) or the start of a scroll or drag.
    Pending,
    Scrolling,
    Dragging,
}

/// Scroll gestures. Orbital has no multitouch or touch events, so:
/// - touchpad: two fingers down scroll (the pointer stays put);
/// - touch screen: a quick drag with one finger scrolls, a tap clicks, and holding still for HOLD_MS before
///   moving drags (left button down at the touch point), so window moves and selections still work.
pub struct Gesture {
    state: TouchState,
    down_at: Option<std::time::Instant>,
    start: (i32, i32),
    prev_y: Option<i32>,
    accum: i32,
    pad_scrolling: bool,
}

pub struct GestureOut {
    /// Keep the pointer where it is (it is being used as a scroll gesture, not to point).
    pub hold_pointer: bool,
    /// Scroll notches to send (positive = up, like a wheel).
    pub scroll: i32,
    /// Touch screen: state of the left button the gesture wants.
    pub left_down: bool,
    /// Touch screen: a tap happened, send a press and a release.
    pub tap: bool,
}

const PAD_NOTCH: i32 = 1500;
const TS_NOTCH: i32 = 1200;
const TS_MOVE: i32 = 1500;
const HOLD_MS: u128 = 400;

impl Gesture {
    pub fn new() -> Self {
        Gesture {
            state: TouchState::Idle,
            down_at: None,
            start: (0, 0),
            prev_y: None,
            accum: 0,
            pad_scrolling: false,
        }
    }

    fn take_notches(&mut self, delta: i32, notch: i32) -> i32 {
        self.accum += delta;
        let n = self.accum / notch;
        self.accum -= n * notch;
        n
    }

    pub fn update(
        &mut self,
        contacts: &[Contact; MAX_CONTACTS],
        is_touchscreen: bool,
        now: std::time::Instant,
    ) -> GestureOut {
        let mut out = GestureOut { hold_pointer: false, scroll: 0, left_down: false, tap: false };
        if !is_touchscreen {
            let down: Vec<&Contact> = contacts.iter().filter(|c| c.tip).collect();
            if down.len() >= 2 {
                let mean = (down.iter().map(|c| i64::from(c.y)).sum::<i64>() / down.len() as i64) as i32;
                if self.pad_scrolling {
                    if let Some(prev) = self.prev_y {
                        out.scroll = self.take_notches(mean - prev, PAD_NOTCH);
                    }
                }
                self.pad_scrolling = true;
                self.prev_y = Some(mean);
                out.hold_pointer = true;
            } else if self.pad_scrolling {
                // The last report of the gesture: the fingers lift one after the other, keep the pointer.
                self.pad_scrolling = false;
                self.prev_y = None;
                self.accum = 0;
                out.hold_pointer = true;
            }
            return out;
        }

        let c = contacts[0];
        match self.state {
            TouchState::Idle => {
                if c.tip {
                    self.state = TouchState::Pending;
                    self.down_at = Some(now);
                    self.start = (c.x, c.y);
                    self.prev_y = Some(c.y);
                    self.accum = 0;
                }
            }
            TouchState::Pending => {
                if !c.tip {
                    self.state = TouchState::Idle;
                    out.tap = true;
                    out.hold_pointer = true;
                } else {
                    let moved = (c.x - self.start.0).abs().max((c.y - self.start.1).abs()) > TS_MOVE;
                    out.hold_pointer = true;
                    if moved {
                        let held = self.down_at.map(|t| now.duration_since(t).as_millis()).unwrap_or(0);
                        if held >= HOLD_MS {
                            self.state = TouchState::Dragging;
                            out.left_down = true;
                            out.hold_pointer = false;
                        } else {
                            self.state = TouchState::Scrolling;
                            self.prev_y = Some(c.y);
                            out.scroll = self.take_notches(c.y - self.start.1, TS_NOTCH);
                            self.prev_y = Some(c.y);
                        }
                    }
                }
            }
            TouchState::Scrolling => {
                if !c.tip {
                    self.state = TouchState::Idle;
                    out.hold_pointer = true;
                } else {
                    let prev = self.prev_y.unwrap_or(c.y);
                    out.scroll = self.take_notches(c.y - prev, TS_NOTCH);
                    self.prev_y = Some(c.y);
                    out.hold_pointer = true;
                }
            }
            TouchState::Dragging => {
                if !c.tip {
                    self.state = TouchState::Idle;
                } else {
                    out.left_down = true;
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod gesture_tests {
    use super::*;
    use std::time::{Duration, Instant};

    fn contacts(list: &[(i32, i32, bool)]) -> [Contact; MAX_CONTACTS] {
        let mut c = [Contact::default(); MAX_CONTACTS];
        for (i, &(x, y, tip)) in list.iter().enumerate() {
            c[i] = Contact { x, y, tip };
        }
        c
    }

    #[test]
    fn touchpad_two_fingers_scroll_and_hold_pointer() {
        let mut g = Gesture::new();
        let t = Instant::now();
        // one finger: pointer moves, no scroll
        let o = g.update(&contacts(&[(1000, 5000, true)]), false, t);
        assert!(!o.hold_pointer && o.scroll == 0);
        // second finger lands: scroll starts (no delta yet), pointer held
        let o = g.update(&contacts(&[(1000, 5000, true), (2000, 5000, true)]), false, t);
        assert!(o.hold_pointer && o.scroll == 0);
        // both fingers move up by 3 notches: scroll negative (wheel down), pointer held
        let o = g.update(&contacts(&[(1000, 500, true), (2000, 500, true)]), false, t);
        assert!(o.hold_pointer);
        assert_eq!(o.scroll, -3);
        // fingers move down by 1 notch
        let o = g.update(&contacts(&[(1000, 2000, true), (2000, 2000, true)]), false, t);
        assert_eq!(o.scroll, 1);
        // lifting: pointer still held for one report, then free
        let o = g.update(&contacts(&[(1000, 2000, true), (2000, 2000, false)]), false, t);
        assert!(o.hold_pointer);
        let o = g.update(&contacts(&[(1000, 2000, false)]), false, t);
        assert!(!o.hold_pointer);
    }

    #[test]
    fn touchscreen_tap_clicks() {
        let mut g = Gesture::new();
        let t = Instant::now();
        let o = g.update(&contacts(&[(30000, 30000, true)]), true, t);
        assert!(!o.tap && !o.left_down && !o.hold_pointer);
        let o = g.update(&contacts(&[(30010, 30010, false)]), true, t + Duration::from_millis(80));
        assert!(o.tap && !o.left_down);
    }

    #[test]
    fn touchscreen_quick_drag_scrolls() {
        let mut g = Gesture::new();
        let t = Instant::now();
        g.update(&contacts(&[(30000, 40000, true)]), true, t);
        // moves up by 3000 within 100 ms: scrolling, 2 notches down (-2) on the first report
        let o = g.update(&contacts(&[(30000, 37000, true)]), true, t + Duration::from_millis(100));
        assert!(o.hold_pointer && !o.left_down && !o.tap);
        assert_eq!(o.scroll, -2);
        let o = g.update(&contacts(&[(30000, 35000, true)]), true, t + Duration::from_millis(150));
        assert!(o.hold_pointer);
        // 2000 px more plus the 600 px left over from the first report = 2 more notches
        assert_eq!(o.scroll, -2);
        // lift: no click
        let o = g.update(&contacts(&[(30000, 35000, false)]), true, t + Duration::from_millis(200));
        assert!(!o.tap && !o.left_down);
    }

    #[test]
    fn touchscreen_hold_then_drag_drags() {
        let mut g = Gesture::new();
        let t = Instant::now();
        g.update(&contacts(&[(30000, 30000, true)]), true, t);
        let o = g.update(&contacts(&[(30000, 30000, true)]), true, t + Duration::from_millis(300));
        assert!(o.hold_pointer && !o.left_down);
        // after the hold time the first big move presses the button, pointer follows afterwards
        let o = g.update(&contacts(&[(33000, 30000, true)]), true, t + Duration::from_millis(600));
        assert!(o.left_down && !o.hold_pointer);
        let o = g.update(&contacts(&[(36000, 30000, true)]), true, t + Duration::from_millis(650));
        assert!(o.left_down && !o.hold_pointer);
        let o = g.update(&contacts(&[(36000, 30000, false)]), true, t + Duration::from_millis(700));
        assert!(!o.left_down);
    }
}
