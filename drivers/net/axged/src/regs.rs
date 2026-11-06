//! ASIX AX88178A / AX88179 / AX88179A register definitions.
//!
//! Values from FreeBSD sys/dev/usb/net/if_axgereg.h:
//!
//! Copyright (c) 2013-2014 Kevin Lo. All rights reserved.
//! SPDX-License-Identifier: BSD-2-Clause
//!
//! Redistribution and use in source and binary forms, with or without
//! modification, are permitted provided that the following conditions are met:
//! 1. Redistributions of source code must retain the above copyright notice,
//!    this list of conditions and the following disclaimer.
//! 2. Redistributions in binary form must reproduce the above copyright notice,
//!    this list of conditions and the following disclaimer in the documentation
//!    and/or other materials provided with the distribution.
//!
//! THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS "AS IS" AND ANY
//! EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
//! WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
//! DISCLAIMED. IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE FOR ANY
//! DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
//! (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
//! LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
//! ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
//! (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
//! THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

#![allow(dead_code)]

// Vendor control request codes (bRequest).
pub const ACCESS_MAC: u8 = 0x01;
pub const ACCESS_PHY: u8 = 0x02;
pub const FW_MODE: u8 = 0x08;

pub const FW_MODE_178A179: u16 = 0x0000;

/// Physical link status register (USB link speed).
pub const PLSR: u16 = 0x02;
pub const PLSR_USB_FS: u8 = 0x01;
pub const PLSR_USB_HS: u8 = 0x02;
pub const PLSR_USB_SS: u8 = 0x04;

/// Rx control register.
pub const RCR: u16 = 0x0b;
pub const RCR_STOP: u16 = 0x0000;
pub const RCR_PROMISC: u16 = 0x0001;
pub const RCR_ACPT_ALL_MCAST: u16 = 0x0002;
pub const RCR_ACPT_BCAST: u16 = 0x0008;
pub const RCR_ACPT_MCAST: u16 = 0x0010;
pub const RCR_START: u16 = 0x0080;
pub const RCR_DROP_CRCERR: u16 = 0x0100;

/// Node id (MAC address) register.
pub const NIDR: u16 = 0x10;

/// Medium status register.
pub const MSR: u16 = 0x22;
pub const MSR_GM: u16 = 0x0001;
pub const MSR_FD: u16 = 0x0002;
pub const MSR_EN_125MHZ: u16 = 0x0008;
pub const MSR_RFC: u16 = 0x0010;
pub const MSR_TFC: u16 = 0x0020;
pub const MSR_RE: u16 = 0x0100;
pub const MSR_PS: u16 = 0x0200;

/// Monitor mode status register (wake-on-LAN).
pub const MMSR: u16 = 0x24;

/// Ethernet PHY power & reset control register.
pub const EPPRCR: u16 = 0x26;
pub const EPPRCR_IPRL: u16 = 0x0020;

pub const RX_BULKIN_QCTRL: u16 = 0x2e;

pub const CLK_SELECT: u16 = 0x33;
pub const CLK_SELECT_BCS: u8 = 0x01;
pub const CLK_SELECT_ACS: u8 = 0x02;

/// Checksum offload control (we leave both disabled).
pub const CRCR: u16 = 0x34;
pub const CTCR: u16 = 0x35;

/// Pause water level high / low.
pub const PWLHR: u16 = 0x54;
pub const PWLLR: u16 = 0x55;

pub const PHY_ADDR: u16 = 3;

/// Rx bulk-in queue settings, indexed by link combination:
/// 0 = gigabit on USB 3, 1 = gigabit on USB 2, 2 = 100M on USB 2/3, 3 = slow.
pub const BULK_SIZE: [[u8; 5]; 4] = [
    [7, 0x4f, 0x00, 0x12, 0xff],
    [7, 0x20, 0x03, 0x16, 0xff],
    [7, 0xae, 0x07, 0x18, 0xff],
    [7, 0xcc, 0x4c, 0x18, 0x08],
];

// Tx frame header: two little-endian u32 words before each frame.
pub const TXLEN_MASK: u32 = 0x0001_FFFF;
pub const TX_PADDING: u32 = 0x8000_8000;
pub const TX_HDR_LEN: usize = 8;

// Rx per-packet header status word.
pub const RX_LEN_MASK: u32 = 0x1FFF_0000;
pub const RX_LEN_SHIFT: u32 = 16;
pub const RX_CRC_ERR: u32 = 0x2000_0000;
pub const RX_DROP_PKT: u32 = 0x8000_0000;

// Standard IEEE 802.3 clause 22 MII registers (not ASIX specific).
pub const MII_BMCR: u16 = 0x00;
pub const MII_BMSR: u16 = 0x01;
pub const MII_ANAR: u16 = 0x04;
pub const MII_ANLPAR: u16 = 0x05;
pub const MII_100T2CR: u16 = 0x09; // 1000BASE-T control
pub const MII_100T2SR: u16 = 0x0a; // 1000BASE-T status

pub const BMCR_AUTOEN: u16 = 0x1000;
pub const BMCR_STARTNEG: u16 = 0x0200;
pub const BMSR_LINK: u16 = 0x0004;
pub const BMSR_ACOMP: u16 = 0x0020;

pub const ANAR_10: u16 = 0x0020;
pub const ANAR_10_FD: u16 = 0x0040;
pub const ANAR_TX: u16 = 0x0080;
pub const ANAR_TX_FD: u16 = 0x0100;
pub const ANAR_PAUSE: u16 = 0x0400;

pub const GTCR_ADV_1000TFDX: u16 = 0x0200;
pub const GTCR_ADV_1000THDX: u16 = 0x0100;
pub const GTSR_LP_1000TFDX: u16 = 0x0800;
pub const GTSR_LP_1000THDX: u16 = 0x0400;
