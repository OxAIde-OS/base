// SERDES2 (Cadence Sierra 16G, TI WIZ wrapper) USB3 bring-up for the AI-64, the bootarg
// `xhciserdes=N` picks the stage (0 = off). Without it the lane is enabled automatically (stage 3) when
// U-Boot's state is detected; otherwise nothing is written:
//   1: TI-SCI power and clocks only (no register access to the SERDES block);
//   2: + read-only peek at the WIZ_CONFIG registers (each address is logged before it is read);
//   3: minimal write: lane P0 enable + pipe divider only, then log the lane status;
//   4: full init (PoR, lane select, refclk, TI tables, reset release), then log the status.
// SERDES2 is the usb1 lane (DT: wiz@5020000/serdes@5020000/phy@1, USB3, 1 lane, 100 MHz core
// refclk). It shares the block with nothing else; lane 0 of the same block is left alone.
//
// The register values in `tables` are TI's J721E SERDES CSL tables for the 16G Sierra with a 100 MHz
// reference clock, USB, no SSC (csl_wiz16m_cs_refclk100MHz_20b_USB.c), reduced to
// (offset, bit field, value) triples by a script. The sequence follows csl_serdes3.c /
// csl_serdes3_usb.c from TI's mcupsdk-core (serdes_cd/V0). Their licence applies to the tables:
//
// (C) Copyright 2019, Texas Instruments, Inc.
// 
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
// 
// Redistributions of source code must retain the above copyright
// notice, this list of conditions and the following disclaimer.
// 
// Redistributions in binary form must reproduce the above copyright
// notice, this list of conditions and the following disclaimer in the
// documentation and/or other materials provided with the
// distribution.
// 
// Neither the name of Texas Instruments Incorporated nor the names of
// its contributors may be used to endorse or promote products derived
// from this software without specific prior written permission.
// 
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
// "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
// LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
// A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
// OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
// SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
// LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
// DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
// THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
// 
//

pub struct W {
    pub off: u32,
    pub msb: u32,
    pub lsb: u32,
    pub val: u32,
}

/// Lane stride in the Sierra register map.
pub const LANE_STRIDE: u32 = 0x400;

pub const CMN: &[W] = &[
    W { off: 0xc040, msb: 15, lsb: 0, val: 0xa0a },
    W { off: 0xc044, msb: 15, lsb: 0, val: 0x1000 },
    W { off: 0xc044, msb: 31, lsb: 16, val: 0x10 },
];

/// Per-lane table; offsets are for lane 0, add `LANE_STRIDE * lane`.
pub const LN_NO_SSC: &[W] = &[
    W { off: 0x4000, msb: 15, lsb: 0, val: 0xfe0a },
    W { off: 0x4000, msb: 31, lsb: 16, val: 0xf },
    W { off: 0x4004, msb: 15, lsb: 0, val: 0xa5 },
    W { off: 0x4004, msb: 31, lsb: 16, val: 0x69ad },
    W { off: 0x4008, msb: 15, lsb: 0, val: 0x241 },
    W { off: 0x4010, msb: 15, lsb: 0, val: 0x10 },
    W { off: 0x4010, msb: 31, lsb: 16, val: 0x14 },
    W { off: 0x4028, msb: 31, lsb: 16, val: 0xcf00 },
    W { off: 0x4050, msb: 15, lsb: 0, val: 0x1f },
    W { off: 0x4050, msb: 31, lsb: 16, val: 0x7 },
    W { off: 0x4054, msb: 15, lsb: 0, val: 0x3 },
    W { off: 0x4054, msb: 31, lsb: 16, val: 0x3 },
    W { off: 0x4060, msb: 15, lsb: 0, val: 0xfff },
    W { off: 0x4060, msb: 31, lsb: 16, val: 0x619 },
    W { off: 0x4064, msb: 15, lsb: 0, val: 0x3 },
    W { off: 0x4064, msb: 31, lsb: 16, val: 0x1 },
    W { off: 0x4074, msb: 15, lsb: 0, val: 0x1 },
    W { off: 0x407c, msb: 15, lsb: 0, val: 0x406 },
    W { off: 0x407c, msb: 31, lsb: 16, val: 0x5233 },
    W { off: 0x4094, msb: 31, lsb: 16, val: 0xca },
    W { off: 0x4098, msb: 15, lsb: 0, val: 0x2512 },
    W { off: 0x40d4, msb: 15, lsb: 0, val: 0 },
    W { off: 0x4100, msb: 31, lsb: 16, val: 0x873e },
    W { off: 0x410c, msb: 31, lsb: 16, val: 0x3cf },
    W { off: 0x4110, msb: 15, lsb: 0, val: 0x1ce },
    W { off: 0x411c, msb: 15, lsb: 0, val: 0x7b3c },
    W { off: 0x4120, msb: 31, lsb: 16, val: 0x33f },
    W { off: 0x4124, msb: 15, lsb: 0, val: 0x3232 },
    W { off: 0x4124, msb: 31, lsb: 16, val: 0 },
    W { off: 0x412c, msb: 15, lsb: 0, val: 0x8000 },
    W { off: 0x412c, msb: 31, lsb: 16, val: 0xcc44 },
    W { off: 0x4130, msb: 15, lsb: 0, val: 0x8453 },
    W { off: 0x4180, msb: 15, lsb: 0, val: 0x4110 },
    W { off: 0x4180, msb: 31, lsb: 16, val: 0x4110 },
    W { off: 0x4188, msb: 15, lsb: 0, val: 0x2 },
    W { off: 0x4190, msb: 15, lsb: 0, val: 0x3200 },
    W { off: 0x4190, msb: 31, lsb: 16, val: 0x5064 },
    W { off: 0x4198, msb: 31, lsb: 16, val: 0x30 },
    W { off: 0x419c, msb: 15, lsb: 0, val: 0x48 },
    W { off: 0x41a0, msb: 15, lsb: 0, val: 0x5a5a },
    W { off: 0x41b0, msb: 15, lsb: 0, val: 0x2f5 },
    W { off: 0x41c0, msb: 15, lsb: 0, val: 0x2f5 },
    W { off: 0x41c0, msb: 31, lsb: 16, val: 0x9a8a },
    W { off: 0x41d0, msb: 15, lsb: 0, val: 0x14 },
    W { off: 0x41d0, msb: 31, lsb: 16, val: 0x14 },
    W { off: 0x41d4, msb: 15, lsb: 0, val: 0x14 },
    W { off: 0x41d4, msb: 31, lsb: 16, val: 0x14 },
    W { off: 0x41d8, msb: 15, lsb: 0, val: 0x14 },
    W { off: 0x41d8, msb: 31, lsb: 16, val: 0x14 },
    W { off: 0x41dc, msb: 15, lsb: 0, val: 0x14 },
    W { off: 0x41dc, msb: 31, lsb: 16, val: 0x14 },
    W { off: 0x41e0, msb: 15, lsb: 0, val: 0x14 },
    W { off: 0x41e0, msb: 31, lsb: 16, val: 0x14 },
    W { off: 0x41e4, msb: 15, lsb: 0, val: 0x14 },
    W { off: 0x41e4, msb: 31, lsb: 16, val: 0x14 },
    W { off: 0x41e8, msb: 15, lsb: 0, val: 0x14 },
    W { off: 0x41e8, msb: 31, lsb: 16, val: 0x14 },
    W { off: 0x41ec, msb: 15, lsb: 0, val: 0x14 },
    W { off: 0x41ec, msb: 31, lsb: 16, val: 0x14 },
    W { off: 0x41f0, msb: 15, lsb: 0, val: 0x14 },
    W { off: 0x4210, msb: 15, lsb: 0, val: 0xbae },
    W { off: 0x4210, msb: 31, lsb: 16, val: 0xaeb },
    W { off: 0x4214, msb: 15, lsb: 0, val: 0xa28 },
    W { off: 0x4214, msb: 31, lsb: 16, val: 0x965 },
    W { off: 0x4218, msb: 15, lsb: 0, val: 0x8a2 },
    W { off: 0x4218, msb: 31, lsb: 16, val: 0x7df },
    W { off: 0x421c, msb: 15, lsb: 0, val: 0x71c },
    W { off: 0x421c, msb: 31, lsb: 16, val: 0x659 },
    W { off: 0x4220, msb: 15, lsb: 0, val: 0x596 },
    W { off: 0x4220, msb: 31, lsb: 16, val: 0x514 },
    W { off: 0x4224, msb: 15, lsb: 0, val: 0x492 },
    W { off: 0x4224, msb: 31, lsb: 16, val: 0x410 },
    W { off: 0x4228, msb: 15, lsb: 0, val: 0x38e },
    W { off: 0x4228, msb: 31, lsb: 16, val: 0x30c },
    W { off: 0x4250, msb: 15, lsb: 0, val: 0x3f4 },
    W { off: 0x4268, msb: 15, lsb: 0, val: 0x1 },
    W { off: 0x429c, msb: 31, lsb: 16, val: 0x3c01 },
    W { off: 0x42a0, msb: 15, lsb: 0, val: 0x3c40 },
    W { off: 0x42a0, msb: 31, lsb: 16, val: 0x1c08 },
    W { off: 0x42c0, msb: 31, lsb: 16, val: 0x33 },
    W { off: 0x42e0, msb: 15, lsb: 0, val: 0x400 },
    W { off: 0x42e0, msb: 31, lsb: 16, val: 0x330 },
    W { off: 0x42e8, msb: 15, lsb: 0, val: 0x1ff },
    W { off: 0x42f8, msb: 15, lsb: 0, val: 0x9 },
    W { off: 0x4304, msb: 31, lsb: 16, val: 0x3232 },
    W { off: 0x4310, msb: 15, lsb: 0, val: 0x5 },
    W { off: 0x4314, msb: 15, lsb: 0, val: 0xf },
    W { off: 0x4314, msb: 31, lsb: 16, val: 0x9 },
    W { off: 0x4318, msb: 15, lsb: 0, val: 0x1 },
    W { off: 0x4320, msb: 15, lsb: 0, val: 0x6313 },
    W { off: 0x4320, msb: 31, lsb: 16, val: 0x8013 },
    W { off: 0x4324, msb: 31, lsb: 16, val: 0x8009 },
    W { off: 0x433c, msb: 15, lsb: 0, val: 0x24 },
    W { off: 0x433c, msb: 31, lsb: 16, val: 0x20 },
    W { off: 0x4340, msb: 15, lsb: 0, val: 0x4243 },
];
