// ---- Derived in part from FreeBSD sys/dev/eqos/if_eqos_reg.h, BSD-2-Clause
//
// SPDX-License-Identifier: BSD-2-Clause
//
// Copyright (c) 2022 Jared McNeill <jmcneill@invisible.ca>
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
// 1. Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in the
//    documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESS OR
// IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
// OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
// IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY DIRECT, INDIRECT,
// INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
// BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
// AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
// OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
// OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
// SUCH DAMAGE.
//
// $Id: eqos_reg.h 921 2022-08-09 18:38:11Z sos $
//
// ---- Derived in part from edk2-nvidia EqosDeviceDxe/nvethernetrm osi/core/eqos_core.c and eqos_core.h, MIT
//
// SPDX-FileCopyrightText: Copyright (c) 2018-2025 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
//
// Permission is hereby granted, free of charge, to any person obtaining a
// copy of this software and associated documentation files (the "Software"),
// to deal in the Software without restriction, including without limitation
// the rights to use, copy, modify, merge, publish, distribute, sublicense,
// and/or sell copies of the Software, and to permit persons to whom the
// Software is furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
// FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
// DEALINGS IN THE SOFTWARE.
//

//! DesignWare EQOS register offsets and bits. Names and values follow
//! FreeBSD's if_eqos_reg.h (BSD-2-Clause) and the databook layout; the
//! Tegra wrapper registers (0x8000...) follow edk2-nvidia's nvethernetrm
//! eqos_core.h (MIT).
#![allow(dead_code)]

pub const MAC_CONFIGURATION: usize = 0x0000;
pub const MAC_CONFIGURATION_BE: u32 = 1 << 18;
pub const MAC_CONFIGURATION_JD: u32 = 1 << 17;
pub const MAC_CONFIGURATION_JE: u32 = 1 << 16;
pub const MAC_CONFIGURATION_PS: u32 = 1 << 15;
pub const MAC_CONFIGURATION_FES: u32 = 1 << 14;
pub const MAC_CONFIGURATION_DM: u32 = 1 << 13;
pub const MAC_CONFIGURATION_DCRS: u32 = 1 << 9;
pub const MAC_CONFIGURATION_TE: u32 = 1 << 1;
pub const MAC_CONFIGURATION_RE: u32 = 1 << 0;

pub const MAC_PACKET_FILTER: usize = 0x0008;
pub const MAC_PACKET_FILTER_PR: u32 = 1 << 0; // promiscuous
pub const MAC_PACKET_FILTER_PM: u32 = 1 << 4; // pass all multicast
pub const MAC_PACKET_FILTER_PCF_ALL: u32 = 2 << 6;
pub const MAC_HASH_TABLE_REG0: usize = 0x0010;
pub const MAC_HASH_TABLE_REG1: usize = 0x0014;
pub const MAC_Q0_TX_FLOW_CTRL: usize = 0x0070;
pub const MAC_RX_FLOW_CTRL: usize = 0x0090;
pub const RXQ_CTRL0: usize = 0x00A0;
pub const MAC_INTERRUPT_STATUS: usize = 0x00B0;
pub const MAC_INTERRUPT_ENABLE: usize = 0x00B4;
pub const MAC_1US_TIC_COUNTER: usize = 0x00DC;
pub const MAC_VERSION: usize = 0x0110;
pub const MAC_HW_FEATURE0: usize = 0x011C;
pub const MAC_MDIO_ADDRESS: usize = 0x0200;
pub const MDIO_PA_SHIFT: u32 = 21;
pub const MDIO_RDA_SHIFT: u32 = 16;
pub const MDIO_GOC_READ: u32 = 3 << 2;
pub const MDIO_GOC_WRITE: u32 = 1 << 2;
pub const MDIO_GB: u32 = 1 << 0;
pub const MAC_MDIO_DATA: usize = 0x0204;
pub const MAC_ADDRESS0_HIGH: usize = 0x0300;
pub const MAC_ADDRESS0_LOW: usize = 0x0304;
pub const MMC_CONTROL: usize = 0x0700;
pub const MMC_CONTROL_CNTFREEZ: u32 = 1 << 3;
pub const MMC_CONTROL_CNTPRST: u32 = 1 << 4;
pub const MMC_CONTROL_CNTPRSTLVL: u32 = 1 << 5;

pub const MTL_INTERRUPT_STATUS: usize = 0x0C20;
pub const MTL_TXQ0_OPERATION_MODE: usize = 0x0D00;
pub const MTL_TXQ0_TXQEN_EN: u32 = 2 << 2;
pub const MTL_TXQ0_TSF: u32 = 1 << 1;
pub const MTL_TXQ0_FTQ: u32 = 1 << 0;
pub const MTL_Q0_INTERRUPT_CTRL_STATUS: usize = 0x0D2C;
pub const MTL_RXQ0_OPERATION_MODE: usize = 0x0D30;
pub const MTL_RXQ0_RSF: u32 = 1 << 5;
pub const MTL_RXQ0_FEP: u32 = 1 << 4;
pub const MTL_RXQ0_FUP: u32 = 1 << 3;

pub const DMA_MODE: usize = 0x1000;
pub const DMA_MODE_SWR: u32 = 1 << 0;
pub const DMA_SYSBUS_MODE: usize = 0x1004;
pub const DMA_CHAN0_CONTROL: usize = 0x1100;
pub const DMA_CHAN0_CONTROL_PBLX8: u32 = 1 << 16;
pub const DMA_CHAN0_TX_CONTROL: usize = 0x1104;
pub const DMA_CHAN0_TX_CONTROL_OSP: u32 = 1 << 4;
pub const DMA_CHAN0_TX_CONTROL_START: u32 = 1 << 0;
pub const DMA_CHAN0_RX_CONTROL: usize = 0x1108;
pub const DMA_CHAN0_RX_CONTROL_RBSZ_SHIFT: u32 = 1;
pub const DMA_CHAN0_RX_CONTROL_START: u32 = 1 << 0;
pub const DMA_CHAN0_TX_BASE_ADDR_HI: usize = 0x1110;
pub const DMA_CHAN0_TX_BASE_ADDR: usize = 0x1114;
pub const DMA_CHAN0_RX_BASE_ADDR_HI: usize = 0x1118;
pub const DMA_CHAN0_RX_BASE_ADDR: usize = 0x111C;
pub const DMA_CHAN0_TX_END_ADDR: usize = 0x1120;
pub const DMA_CHAN0_RX_END_ADDR: usize = 0x1128;
pub const DMA_CHAN0_TX_RING_LEN: usize = 0x112C;
pub const DMA_CHAN0_RX_RING_LEN: usize = 0x1130;
pub const DMA_CHAN0_INTR_ENABLE: usize = 0x1134;
pub const INTR_NIE: u32 = 1 << 15;
pub const INTR_AIE: u32 = 1 << 14;
pub const INTR_FBE: u32 = 1 << 12;
pub const INTR_RIE: u32 = 1 << 6;
pub const INTR_TIE: u32 = 1 << 0;
pub const DMA_CHAN0_STATUS: usize = 0x1160;
pub const STATUS_RI: u32 = 1 << 6;
pub const STATUS_TI: u32 = 1 << 0;

pub const TDES2_IOC: u32 = 1 << 31;
pub const TDES3_OWN: u32 = 1 << 31;
pub const TDES3_FD: u32 = 1 << 29;
pub const TDES3_LD: u32 = 1 << 28;
pub const RDES3_OWN: u32 = 1 << 31;
pub const RDES3_IOC: u32 = 1 << 30;
pub const RDES3_BUF1V: u32 = 1 << 24;
pub const RDES3_LD: u32 = 1 << 28;
pub const RDES3_OE: u32 = 1 << 21;
pub const RDES3_RE: u32 = 1 << 20;
pub const RDES3_LENGTH_MASK: u32 = 0x7fff;

// Tegra wrapper (nvethernetrm eqos_core.h)
pub const WRAP_CLOCK_CTRL_0: usize = 0x8000;
pub const WRAP_PAD_CRTL: usize = 0x8800;
pub const WRAP_PAD_AUTO_CAL_CFG: usize = 0x8804;
pub const WRAP_PAD_AUTO_CAL_STAT: usize = 0x880C;
pub const PAD_CRTL_E_INPUT_OR_E_PWRD: u32 = 1 << 31;
pub const PAD_AUTO_CAL_CFG_ENABLE: u32 = 1 << 29;
pub const PAD_AUTO_CAL_CFG_START: u32 = 1 << 31;
pub const PAD_AUTO_CAL_STAT_ACTIVE: u32 = 1 << 31;

// MII (clause 22)
pub const MII_BMCR: u32 = 0;
pub const MII_BMSR: u32 = 1;
pub const MII_PHYSID1: u32 = 2;
pub const MII_PHYSID2: u32 = 3;
pub const MII_ANAR: u32 = 4;
pub const MII_ANLPAR: u32 = 5;
pub const MII_CTRL1000: u32 = 9;
pub const MII_STAT1000: u32 = 10;
pub const BMCR_RESET: u16 = 0x8000;
pub const BMCR_ANENABLE: u16 = 0x1000;
pub const BMCR_ANRESTART: u16 = 0x0200;
pub const BMSR_LSTATUS: u16 = 0x0004;
pub const BMSR_ANEGCOMPLETE: u16 = 0x0020;
pub const ANAR_CSMA: u16 = 0x0001;
pub const ANAR_10HALF: u16 = 0x0020;
pub const ANAR_10FULL: u16 = 0x0040;
pub const ANAR_100HALF: u16 = 0x0080;
pub const ANAR_100FULL: u16 = 0x0100;
pub const ANAR_PAUSE: u16 = 0x0400;
pub const CTRL1000_FULL: u16 = 0x0200;
pub const CTRL1000_HALF: u16 = 0x0100;
pub const STAT1000_LP_FULL: u16 = 0x0800;
pub const STAT1000_LP_HALF: u16 = 0x0400;
