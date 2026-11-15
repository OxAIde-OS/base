#![allow(dead_code)]

use std::collections::HashMap;
use std::fmt::Write;
use std::task::Poll;
use std::time::Duration;
use std::{str, thread};

use audiod::{AudioChunk, HW_BUFFER_SIZE, NUM_SUB_BUFFS, SUB_BUFF_SIZE};
use common::dma::Dma;
use common::io::{Io, Mmio};
use common::timeout::Timeout;
use redox_scheme::scheme::SchemeSync;
use redox_scheme::{CallerCtx, OpenResult};
use scheme_utils::{FpathWriter, HandleMap};
use spin::Mutex;
use syscall::error::{
    Error, Result, EACCES, EBADF, EEXIST, EIO, ENODEV, ENOENT, ENOTDIR, EWOULDBLOCK,
};
use syscall::schemev2::NewFdFlags;

use super::common::*;
use super::{
    BitsPerSample, BufferDescriptorListEntry, CommandBuffer, HDANode, OutputStream, StreamBuffer,
    StreamDescriptorRegs,
};

// GCTL - Global Control
const CRST: u32 = 1 << 0; // 1 bit
const FNCTRL: u32 = 1 << 1; // 1 bit
const UNSOL: u32 = 1 << 8; // 1 bit

// CORBCTL
const CMEIE: u8 = 1 << 0; // 1 bit
const CORBRUN: u8 = 1 << 1; // 1 bit

// CORBSIZE
const CORBSZCAP: (u8, u8) = (4, 4);
const CORBSIZE: (u8, u8) = (0, 2);

// CORBRP
const CORBRPRST: u16 = 1 << 15;

// RIRBWP
const RIRBWPRST: u16 = 1 << 15;

// RIRBCTL
const RINTCTL: u8 = 1 << 0; // 1 bit
const RIRBDMAEN: u8 = 1 << 1; // 1 bit

// ICS
const ICB: u16 = 1 << 0;
const IRV: u16 = 1 << 1;

// CORB and RIRB offset

const COMMAND_BUFFER_OFFSET: usize = 0x40;

enum Handle {
    Todo,
    Pcmout(usize, usize, usize), // Card, index, block_ptr
    Pcmin(usize, usize, usize),  // Card, index, block_ptr
    StrBuf(Vec<u8>),
    SchemeRoot,
}

#[repr(C, packed)]
#[allow(dead_code)]
struct Regs {
    gcap: Mmio<u16>,
    vmin: Mmio<u8>,
    vmaj: Mmio<u8>,
    outpay: Mmio<u16>,
    inpay: Mmio<u16>,
    gctl: Mmio<u32>,
    wakeen: Mmio<u16>,
    statests: Mmio<u16>,
    gsts: Mmio<u16>,
    rsvd0: [Mmio<u8>; 6],
    outstrmpay: Mmio<u16>,
    instrmpay: Mmio<u16>,
    rsvd1: [Mmio<u8>; 4],
    intctl: Mmio<u32>,
    intsts: Mmio<u32>,
    rsvd2: [Mmio<u8>; 8],
    walclk: Mmio<u32>,
    rsvd3: Mmio<u32>,
    ssync: Mmio<u32>,
    rsvd4: Mmio<u32>,

    corblbase: Mmio<u32>,
    corbubase: Mmio<u32>,
    corbwp: Mmio<u16>,
    corbrp: Mmio<u16>,
    corbctl: Mmio<u8>,
    corbsts: Mmio<u8>,
    corbsize: Mmio<u8>,
    rsvd5: Mmio<u8>,

    rirblbase: Mmio<u32>,
    rirbubase: Mmio<u32>,
    rirbwp: Mmio<u16>,
    rintcnt: Mmio<u16>,
    rirbctl: Mmio<u8>,
    rirbsts: Mmio<u8>,
    rirbsize: Mmio<u8>,
    rsvd6: Mmio<u8>,

    icoi: Mmio<u32>,
    irii: Mmio<u32>,
    ics: Mmio<u16>,
    rsvd7: [Mmio<u8>; 6],

    dplbase: Mmio<u32>, // 0x70
    dpubase: Mmio<u32>, // 0x74
}

pub struct IntelHDA {
    vend_prod: u32,

    base: usize,
    regs: &'static mut Regs,

    //corb_rirb_base_phys: usize,
    cmd: CommandBuffer,

    codecs: Vec<CodecAddr>,

    outputs: Vec<WidgetAddr>,
    inputs: Vec<WidgetAddr>,

    widget_map: HashMap<WidgetAddr, HDANode>,

    output_pins: Vec<WidgetAddr>,
    input_pins: Vec<WidgetAddr>,

    beep_addr: WidgetAddr,

    buff_desc: Dma<[BufferDescriptorListEntry; 256]>,

    output_streams: Vec<OutputStream>,

    buffs: Vec<Vec<StreamBuffer>>,

    int_counter: usize,
    /// Headphone jack automute: (headphone pin, speaker pin, headphones
    /// present, last check).
    jack: Option<(WidgetAddr, WidgetAddr, Option<bool>, std::time::Instant)>,
    handles: Mutex<HandleMap<Handle>>,
    consumer: Option<redox_rings::user::Consumer<AudioChunk>>,
}

impl IntelHDA {
    pub unsafe fn new(base: usize, vend_prod: u32) -> Result<Self> {
        let regs = &mut *(base as *mut Regs);

        let buff_desc = Dma::<[BufferDescriptorListEntry; 256]>::zeroed()
            .expect("Could not allocate physical memory for buffer descriptor list.")
            .assume_init();

        log::debug!(
            "Virt: {:016X}, Phys: {:016X}",
            buff_desc.as_ptr() as usize,
            buff_desc.physical()
        );

        let cmd_buff = Dma::<[u8; 0x1000]>::zeroed()
            .expect("Could not allocate physical memory for CORB and RIRB.")
            .assume_init();

        log::debug!(
            "Virt: {:016X}, Phys: {:016X}",
            cmd_buff.as_ptr() as usize,
            cmd_buff.physical()
        );
        let mut module = IntelHDA {
            vend_prod,
            base,
            regs,

            cmd: CommandBuffer::new(base + COMMAND_BUFFER_OFFSET, cmd_buff),

            beep_addr: (0, 0),

            widget_map: HashMap::<WidgetAddr, HDANode>::new(),

            codecs: Vec::<CodecAddr>::new(),

            outputs: Vec::<WidgetAddr>::new(),
            inputs: Vec::<WidgetAddr>::new(),

            output_pins: Vec::<WidgetAddr>::new(),
            input_pins: Vec::<WidgetAddr>::new(),

            buff_desc,

            output_streams: Vec::<OutputStream>::new(),

            buffs: Vec::<Vec<StreamBuffer>>::new(),

            int_counter: 0,
            jack: None,
            handles: Mutex::new(HandleMap::new()),
            consumer: None,
        };

        module.init()?;
        log::info!("controller reset, codecs present: {:?}", module.codecs);

        module.info();
        log::info!("reading codec widgets");
        // Once init() has run, the controller has interrupts enabled and may
        // raise them (e.g. codec state changes). If we bail out now without
        // quiescing it, its INTx line stays asserted with nobody to ack it;
        // on the Surface Pro 3 every device shares IRQ 9, so that stalls the
        // rest of the boot. Always shut the controller down on failure.
        let result = module.enumerate().and_then(|()| module.configure());
        if let Err(err) = result {
            log::warn!("no usable output ({}), shutting the controller down", err);
            module.shutdown();
            return Err(err);
        }
        log::info!("initialization finished");
        Ok(module)
    }

    /// Stop everything and leave the controller in reset with interrupts off.
    pub fn shutdown(&mut self) {
        self.regs.intctl.write(0);
        for i in 0..self.num_output_streams() {
            if let Some(stream) = self.get_output_stream_descriptor(i) {
                stream.stop();
            }
        }
        let _ = self.cmd.stop();
        self.regs.statests.write(0x7FFF);
        self.regs.gctl.writef(CRST, false);
    }

    pub fn init(&mut self) -> Result<()> {
        self.reset_controller()?;

        let use_immediate_command_interface = match self.vend_prod {
            0x8086_2668 => false,
            _ => true,
        };

        self.cmd.init(use_immediate_command_interface)?;
        self.init_interrupts();

        Ok(())
    }

    pub fn init_interrupts(&mut self) {
        // TODO: provide a function to enable certain interrupts
        // This just enables the first output stream interupt and the global interrupt

        let iss = self.num_input_streams();
        self.regs
            .intctl
            .write((1 << 31) | /* (1 << 30) |*/ (1 << iss));
    }

    pub fn irq(&mut self) -> bool {
        self.int_counter += 1;
        let active = self.handle_interrupts();
        // The output stream runs all the time and interrupts every block
        // (~86/s): check the headphone jack from here, at most every 300 ms.
        if self.jack.is_some_and(|j| j.3.elapsed() >= Duration::from_millis(300)) {
            if let Err(e) = self.update_jack() {
                log::warn!("jack check: {e}");
            }
        }
        active
    }

    /// Headphones plugged in: headphone pin on, speaker off; unplugged: the
    /// reverse (what Linux calls automute). Both pins are fed by the same
    /// converter, so switching is just the two pin controls.
    fn update_jack(&mut self) -> Result<()> {
        let Some((hp, spk, was, _)) = self.jack else { return Ok(()) };
        let sense = self.cmd.cmd12(hp, 0xF09, 0)?;
        let present = sense & (1 << 31) != 0;
        if was.is_none() {
            log::info!("headphone jack {:X?}: pin sense {:#010x}", hp, sense);
        }
        if was != Some(present) {
            // As Linux does: both pins stay enabled, the unused one is muted
            // at its output amp (switching the speaker pin off kept the
            // ALC288's headphone jack silent too).
            self.cmd.cmd12(hp, 0x707, 0xC0)?;
            self.cmd.cmd12(spk, 0x707, 0x40)?;
            self.set_amplifier_gain_mute(hp, true, false, true, true, 0, !present, 0)?;
            self.set_amplifier_gain_mute(spk, true, false, true, true, 0, present, 0)?;
            log::info!("headphones {}: output on {}", if present { "plugged in" } else { "unplugged" }, if present { "headphone jack" } else { "speaker" });
            if present {
                self.dump_codec_state(hp);
            }
        }
        self.jack = Some((hp, spk, Some(present), std::time::Instant::now()));
        Ok(())
    }

    /// Give the headphone pin its own path (as Linux does on the ALC288:
    /// pin 0x21 -> mixer 0x0D -> DAC 0x03), with that DAC on the same
    /// stream and format as the speaker's, so both carry the same audio;
    /// power and unmute it, and start jack sensing.
    fn setup_jack(&mut self, spk: WidgetAddr, hp: WidgetAddr, spk_path: &[WidgetAddr]) -> Result<()> {
        self.realtek_coefs(hp.0)?;
        // Headset mic pin of the combo jack: input with 80% mic bias, as
        // Linux sets it (0x24) while a headset is in.
        if let Some(mic) = self.input_pins.iter().copied().find(|p| {
            let cd = self.widget_map.get(p).unwrap().configuration_default();
            matches!(cd.default_device(), DefaultDevice::MicIn)
                && !matches!(cd.port_connectivity(), PortConnectivity::FixedFunction | PortConnectivity::NoPhysicalConnection)
        }) {
            self.cmd.cmd12(mic, 0x707, 0x24)?;
            log::info!("headset mic pin {:X?}: input, 80% bias", mic);
        }
        // Prefer a connection whose path ends at a DAC of its own (0x0D ->
        // 0x03 here); the pin's power-on default (0x0C) shares the speaker's.
        let conns = self.widget_map.get(&hp).unwrap().connections.clone();
        let mut choice = None;
        for (i, &c) in conns.iter().enumerate() {
            if let Some(rest) = self.find_path_to_dac(c) {
                let own_dac = rest.last() != spk_path.last();
                if choice.is_none() || own_dac {
                    choice = Some((i, rest));
                }
                if own_dac {
                    break;
                }
            }
        }
        let (index, rest) = choice.ok_or_else(|| {
            log::warn!("headphone pin {:X?}: no path to a DAC", hp);
            Error::new(ENODEV)
        })?;
        self.cmd.cmd12(hp, 0x701, index as u8)?;
        let mut path = vec![hp];
        path.extend(rest);
        let dac = *path.last().unwrap();
        log::info!("headphone path {:X?} (speaker path {:X?})", path, spk_path);
        for &addr in &path {
            self.set_power_state(addr, 0)?;
        }
        if Some(&dac) != spk_path.last() {
            self.set_stream_channel(dac, 1, 0)?;
            self.set_converter_format(dac, &super::SR_44_1, BitsPerSample::Bits16, 2)?;
        }
        // Unmute every amp on the path at 0 dB (the caps' offset), as the
        // speaker path is.
        for &addr in &path {
            let caps = self.cmd.cmd12(addr, 0xF00, 0x09)?;
            if caps & (1 << 1) != 0 {
                let g = (self.cmd.cmd12(addr, 0xF00, 0x0D)? & 0x7f) as u8;
                self.set_amplifier_gain_mute(addr, false, true, true, true, 0, false, g)?;
            }
            if caps & (1 << 2) != 0 {
                let g = (self.cmd.cmd12(addr, 0xF00, 0x12)? & 0x7f) as u8;
                self.set_amplifier_gain_mute(addr, true, false, true, true, 0, false, g)?;
            }
        }
        self.jack = Some((hp, spk, None, std::time::Instant::now()));
        self.update_jack()
    }

    /// Realtek vendor coefficients (processing widget 0x20) that differ
    /// between this driver's reset state and a working Linux setup of the
    /// same codec, observed on the Surface Pro 3 (2026-11-15) with the
    /// headset playing under Linux: ALC288 coef 0x2a bit 4 and coef 0x67
    /// bit 0 are clear there (set after reset); without that the headphone
    /// jack stays silent. Linux has them clear plugged and unplugged.
    fn realtek_coefs(&mut self, codec: u8) -> Result<()> {
        let id = self.cmd.cmd12((codec, 0), 0xF00, 0x00)? as u32;
        if id != 0x10ec_0288 {
            return Ok(());
        }
        let vendor = (codec, 0x20);
        for (idx, clear) in [(0x2au16, 1u16 << 4), (0x67, 1 << 0)] {
            self.cmd.cmd4(vendor, 0x5, idx)?;
            let old = (self.cmd.cmd4(vendor, 0xC, 0)? & 0xffff) as u16;
            self.cmd.cmd4(vendor, 0x5, idx)?;
            self.cmd.cmd4(vendor, 0x4, old & !clear)?;
            log::info!("ALC288 coef {idx:#04x}: {old:#06x} -> {:#06x}", old & !clear);
        }
        Ok(())
    }

    /// Log what decides whether the headphones play, for comparison with a
    /// Linux capture of the same codec: the jack path's widget state and
    /// the Realtek vendor coefficients (processing widget 0x20).
    fn dump_codec_state(&mut self, hp: WidgetAddr) {
        let codec = hp.0;
        // Every node, in a form comparable with Linux's codec listing:
        // N nid pinctl P conn C pwr W eapd E unsol U out L/R in [L/R...]
        for nid in 0x01u16..=0x22 {
            let a = (codec, nid);
            let caps = self.cmd.cmd12(a, 0xF00, 0x09).map(|v| v as u32).unwrap_or(0);
            let ty = (caps >> 20) & 0xf;
            let nconn = if caps & (1 << 8) != 0 {
                (self.cmd.cmd12(a, 0xF00, 0x0E).map(|v| v as u32).unwrap_or(0) & 0x7f).min(16)
            } else {
                0
            };
            let amp = |s: &mut Self, payload: u16| s.cmd.cmd4(a, 0xB, payload).map(|v| v as u32 & 0xff).unwrap_or(0xee);
            let out_amp = if caps & (1 << 2) != 0 {
                format!("{:02x}/{:02x}", amp(self, 0xa000), amp(self, 0x8000))
            } else {
                "-".into()
            };
            let mut in_amp = String::new();
            if caps & (1 << 1) != 0 {
                for i in 0..nconn.max(1) as u16 {
                    let _ = write!(in_amp, " {:02x}/{:02x}", amp(self, 0x2000 | i), amp(self, i));
                }
            }
            let r = |s: &mut Self, verb: u32| s.cmd.cmd12(a, verb, 0).map(|v| v as u32).unwrap_or(0xeeee);
            log::info!(
                "N {:02x} type {:x} pinctl {:02x} conn {:02x} pwr {:02x} eapd {:02x} unsol {:02x} out {} in{}",
                nid,
                ty,
                r(self, 0xF07),
                r(self, 0xF01),
                r(self, 0xF05) & 0xff,
                r(self, 0xF0C),
                r(self, 0xF08),
                out_amp,
                in_amp
            );
        }
        let vendor = (codec, 0x20);
        let mut coefs = String::new();
        for idx in 0..0xc0u16 {
            let v = self.cmd.cmd4(vendor, 0x5, idx).and_then(|_| self.cmd.cmd4(vendor, 0xC, 0));
            match v {
                Ok(v) => {
                    let _ = write!(coefs, " {:02x}={:04x}", idx, v & 0xffff);
                }
                Err(_) => break,
            }
            if idx % 32 == 31 {
                log::info!("coef{}", coefs);
                coefs.clear();
            }
        }
    }

    /// The analog output pin of `device`, if the firmware wired one.
    fn pin_of(&self, device: DefaultDevice) -> Option<WidgetAddr> {
        self.output_pins.iter().copied().find(|out| {
            let cd = self.widget_map.get(out).unwrap().configuration_default();
            !matches!(cd.port_connectivity(), PortConnectivity::NoPhysicalConnection)
                && cd.sequence() == 0
                && cd.default_device() == device
        })
    }

    pub fn int_count(&self) -> usize {
        self.int_counter
    }

    pub fn read_node(&mut self, addr: WidgetAddr) -> Result<HDANode> {
        let mut node = HDANode::new();
        let mut temp: u64;

        node.addr = addr;

        temp = self.cmd.cmd12(addr, 0xF00, 0x04)?;

        node.subnode_count = (temp & 0xff) as u16;
        node.subnode_start = ((temp >> 16) & 0xff) as u16;

        if addr == (0, 0) {
            return Ok(node);
        }
        temp = self.cmd.cmd12(addr, 0xF00, 0x05)?;

        node.function_group_type = (temp & 0xff) as u8;

        temp = self.cmd.cmd12(addr, 0xF00, 0x09)?;
        node.capabilities = temp as u32;

        temp = self.cmd.cmd12(addr, 0xF00, 0x0E)?;

        node.conn_list_len = (temp & 0xFF) as u8;

        node.connections = self.node_get_connection_list(&node)?;

        node.connection_default = self.cmd.cmd12(addr, 0xF01, 0x00)? as u8;

        node.config_default = self.cmd.cmd12(addr, 0xF1C, 0x00)? as u32;

        Ok(node)
    }

    pub fn node_get_connection_list(&mut self, node: &HDANode) -> Result<Vec<WidgetAddr>> {
        // Only widgets advertising a connection list (capability bit 8) have
        // one. Vendor-defined widgets (e.g. 0x04/0x05/0x07/0x20 on the SP3's
        // ALC288) can report a nonzero length but return zero entries.
        if node.addr.1 != 0 && node.capabilities & (1 << 8) == 0 {
            return Ok(Vec::new());
        }

        let len_field: u8 = (self.cmd.cmd12(node.addr, 0xF00, 0x0E)? & 0xFF) as u8;

        // Highest bit is if addresses are represented in longer notation
        // lower 7 is actual count
        let count: u8 = len_field & 0x7F;
        let use_long_addr: bool = (len_field >> 7) & 0x1 == 1;
        // HDA spec 7.3.3.3: Get Connection List Entry with index n returns
        // entries n..n+3 (short form) or n..n+1 (long form). Advance by that
        // fixed amount; the old code advanced by the number of entries parsed,
        // which never moved on a zero entry and hung ihdad forever on the
        // Surface Pro 3.
        let per_response: u8 = if use_long_addr { 2 } else { 4 };

        let mut list = Vec::<WidgetAddr>::new();
        let mut current: u8 = 0;
        while current < count {
            let response: u32 = (self.cmd.cmd12(node.addr, 0xF02, current)? & 0xFFFFFFFF) as u32;
            let (bits, mask, range_bit) = if use_long_addr {
                (16, 0x7FFFu16, 15)
            } else {
                (8, 0x7Fu16, 7)
            };
            for i in 0..u32::from(per_response) {
                if u32::from(current) + i >= u32::from(count) {
                    break;
                }
                let addr_field = ((response >> (bits * i)) & ((1u32 << bits) - 1)) as u16;
                let addr = addr_field & mask;
                if addr == 0 {
                    continue;
                }
                let is_range = (addr_field >> range_bit) & 0x1 == 0x1;
                match list.last() {
                    Some(&(_, prev)) if is_range && prev < addr => {
                        for n in (prev + 1)..=addr {
                            list.push((node.addr.0, n));
                        }
                    }
                    _ => list.push((node.addr.0, addr)),
                }
            }
            current = current.saturating_add(per_response);
        }

        Ok(list)
    }

    pub fn enumerate(&mut self) -> Result<()> {
        self.output_pins.clear();
        self.input_pins.clear();

        // Walk every codec that answered in STATESTS, not just address 0.
        // Laptops like the Surface Pro 3 may have the analog codec at a
        // non-zero address or alongside an HDMI codec.
        let mut codecs = self.codecs.clone();
        if codecs.is_empty() {
            codecs.push(0);
        }
        for codec in codecs {
            if let Err(err) = self.enumerate_codec(codec) {
                log::warn!("failed to enumerate codec {}: {}", codec, err);
            }
        }
        Ok(())
    }

    fn enumerate_codec(&mut self, codec: CodecAddr) -> Result<()> {
        let root = self.read_node((codec, 0))?;
        log::info!(
            "codec {}: {} function group(s) from node {:#x}",
            codec, root.subnode_count, root.subnode_start
        );

        log::debug!("{}", root);

        let root_count = root.subnode_count;
        let root_start = root.subnode_start;

        for i in 0..root_count {
            let afg = self.read_node((codec, root_start + i))?;
            log::debug!("{}", afg);
            let afg_count = afg.subnode_count;
            let afg_start = afg.subnode_start;

            for j in 0..afg_count {
                let mut widget = self.read_node((codec, afg_start + j))?;
                widget.is_widget = true;
                log::info!(
                    "widget {:02X}: type {:?} caps {:08X} conns {:X?} cfg {:08X}",
                    widget.addr.1,
                    widget.widget_type(),
                    widget.capabilities,
                    widget.connections,
                    widget.config_default
                );
                match widget.widget_type() {
                    HDAWidgetType::AudioOutput => self.outputs.push(widget.addr),
                    HDAWidgetType::AudioInput => self.inputs.push(widget.addr),
                    HDAWidgetType::BeepGenerator => self.beep_addr = widget.addr,
                    HDAWidgetType::PinComplex => {
                        let config = widget.configuration_default();
                        if config.is_output() {
                            self.output_pins.push(widget.addr);
                        } else if config.is_input() {
                            self.input_pins.push(widget.addr);
                        }
                    }
                    _ => {}
                }

                log::debug!("{}", widget);
                self.widget_map.insert(widget.addr(), widget);
            }
        }

        Ok(())
    }

    pub fn find_best_output_pin(&mut self) -> Result<WidgetAddr> {
        let outs = &self.output_pins;
        // Only analog outputs (headphone, speaker, line out) are usable here.
        // A lone pin used to be accepted whatever its type, so a display-audio
        // controller (HDMI/DP pins only, e.g. Haswell 8086:0A0C on the Surface
        // Pro 3) claimed audiohw before the real speaker controller could.
        if !outs.is_empty() {
            //TODO: change output based on "unsolicited response" interrupts
            // Check for devices in this order: Headphone, Speaker, Line Out
            for supported_device in &[
                DefaultDevice::HPOut,
                DefaultDevice::Speaker,
                DefaultDevice::LineOut,
            ] {
                for &out in outs {
                    let widget = self.widget_map.get(&out).unwrap();
                    let cd = widget.configuration_default();
                    // Firmware marks unused pins "no physical connection"
                    // (e.g. 0x411111f0 on the SP3's ALC288) while their device
                    // field still says Speaker; never route audio to those.
                    if matches!(cd.port_connectivity(), PortConnectivity::NoPhysicalConnection) {
                        continue;
                    }
                    if cd.sequence() == 0 && &cd.default_device() == supported_device {
                        // Check for jack detect bit
                        let pin_caps = self.cmd.cmd12(widget.addr, 0xF00, 0x0C)?;
                        if pin_caps & (1 << 2) != 0 {
                            // Check for presence
                            let pin_sense = self.cmd.cmd12(widget.addr, 0xF09, 0)?;
                            if pin_sense & (1 << 31) == 0 {
                                // Skip if nothing is plugged in
                                continue;
                            }
                        }
                        return Ok(out);
                    }
                }
            }
        }
        Err(Error::new(ENODEV))
    }

    pub fn find_path_to_dac(&self, addr: WidgetAddr) -> Option<Vec<WidgetAddr>> {
        let widget = self.widget_map.get(&addr).unwrap();
        if widget.widget_type() == HDAWidgetType::AudioOutput {
            Some(vec![addr])
        } else {
            let connection = widget.connections.get(widget.connection_default as usize)?;
            let mut path = self.find_path_to_dac(*connection)?;
            path.insert(0, addr);
            Some(path)
        }
    }

    /*
      Here we update the buffers and split them into 128 byte sub chunks
      because each BufferDescriptorList needs to be 128 byte aligned,
      this makes it so each of the streams can have up to 128/16 (8) buffer descriptors
    */
    /*
      Vec of a Vec was doing something weird and causing the driver to hang.
      So now we have a set of variables instead.


      Fixed?
    */

    pub fn update_sound_buffers(&mut self) {
        /*
        for i in 0..self.buffs.len(){
            for j in 0.. min(self.buffs[i].len(), 128/16 ) {
                self.buff_desc[i * 128/16 + j].set_address(self.buffs[i][j].phys());
                self.buff_desc[i * 128/16 + j].set_length(self.buffs[i][j].length() as u32);
                self.buff_desc[i * 128/16 + j].set_interrupt_on_complete(true);
            }
        }*/

        let r = self.get_output_stream_descriptor(0).unwrap();

        self.output_streams
            .push(OutputStream::new(NUM_SUB_BUFFS, SUB_BUFF_SIZE, r));

        let o = self.output_streams.get_mut(0).unwrap();

        for i in 0..NUM_SUB_BUFFS {
            self.buff_desc[i].set_address((o.phys() + o.block_size() * i) as u64);
            self.buff_desc[i].set_length(o.block_size() as u32);
            self.buff_desc[i].set_interrupt_on_complete(true);
        }
    }

    pub fn configure(&mut self) -> Result<()> {
        // With both a speaker and a headphone jack, drive the speaker's path
        // and feed the jack from the same mixer, switching between them on
        // jack sense (update_jack); otherwise the best single output.
        let spk_pin = self.pin_of(DefaultDevice::Speaker);
        let hp_pin = self.pin_of(DefaultDevice::HPOut);
        let outpin = match (spk_pin, hp_pin) {
            (Some(spk), Some(_)) => spk,
            _ => self.find_best_output_pin()?,
        };

        log::info!("output pin {:01X}:{:02X}", outpin.0, outpin.1);

        let Some(path) = self.find_path_to_dac(outpin) else {
            log::error!(
                "failed to find path to DAC {:01X}:{:02X}",
                outpin.0,
                outpin.1
            );
            return Err(Error::new(EIO));
        };

        let dac = *path.last().unwrap();
        let pin = *path.first().unwrap();

        log::info!("path to DAC: {:X?}", path);

        // Set power state 0 (on) for all widgets in path
        for &addr in &path {
            self.set_power_state(addr, 0)?;
        }

        // Pin enable (0x80 = headphone amp enable, 0x40 = output enable).
        // The headphone amp only on headphone pins (default device 2): on
        // the SP3's speaker pin it gave a buzzy, distorted sound; Linux sets
        // 0x40 there.
        let pin_cfg = self.cmd.cmd12(pin, 0xF1C, 0x00)?;
        let device = (pin_cfg >> 20) & 0xf;
        let pin_ctl = if device == 2 { 0xC0 } else { 0x40 };
        log::info!("pin {:X?}: default device {}, pin control {:#04x}", pin, device, pin_ctl);
        self.cmd.cmd12(pin, 0x707, pin_ctl)?;

        // EAPD enable
        self.cmd.cmd12(pin, 0x70C, 2)?;

        // Set DAC stream and channel
        self.set_stream_channel(dac, 1, 0)?;

        self.update_sound_buffers();

        log::debug!(
            "Supported Formats: {:08X}",
            self.get_supported_formats((dac.0, 0x1))?
        );
        log::debug!("Capabilities: {:08X}", self.get_capabilities(path[0])?);

        // Create output stream
        let output = self.get_output_stream_descriptor(0).unwrap();
        output.set_address(self.buff_desc.physical());
        output.set_pcm_format(&super::SR_44_1, BitsPerSample::Bits16, 2);
        output.set_cyclic_buffer_length((NUM_SUB_BUFFS * SUB_BUFF_SIZE) as u32); // number of bytes
        output.set_stream_number(1);
        output.set_last_valid_index((NUM_SUB_BUFFS - 1) as u16);
        output.set_interrupt_on_completion(true);

        // Set DAC converter format
        self.set_converter_format(dac, &super::SR_44_1, BitsPerSample::Bits16, 2)?;

        // Get DAC converter format
        //TODO: should validate?
        self.cmd.cmd12(dac, 0xA00, 0)?;

        // Unmute and set gain to 0db for input and output amplifiers on all widgets in path
        for &addr in &path {
            // Read widget capabilities
            let caps = self.cmd.cmd12(addr, 0xF00, 0x09)?;

            //TODO: do we need to set any other indexes?
            let left = true;
            let right = true;
            let index = 0;
            let mute = false;

            // Check for input amp
            if (caps & (1 << 1)) != 0 {
                // Read input capabilities
                let in_caps = self.cmd.cmd12(addr, 0xF00, 0x0D)?;
                let in_gain = (in_caps & 0x7f) as u8;
                // Set input gain
                let output = false;
                let input = true;
                self.set_amplifier_gain_mute(
                    addr, output, input, left, right, index, mute, in_gain,
                )?;
                log::debug!("Set {:X?} input gain to 0x{:X}", addr, in_gain);
            }

            // Check for output amp
            if (caps & (1 << 2)) != 0 {
                // Read output capabilities
                let out_caps = self.cmd.cmd12(addr, 0xF00, 0x12)?;
                let out_gain = (out_caps & 0x7f) as u8;
                // Set output gain
                let output = true;
                let input = false;
                self.set_amplifier_gain_mute(
                    addr, output, input, left, right, index, mute, out_gain,
                )?;
                log::debug!("Set {:X?} output gain to 0x{:X}", addr, out_gain);
            }
        }

        //TODO: implement hda-verb?

        if let (Some(spk), Some(hp)) = (spk_pin, hp_pin) {
            if let Err(e) = self.setup_jack(spk, hp, &path) {
                log::warn!("headphone jack {:X?}: {e}; speaker only", hp);
            }
        }

        output.run();
        log::info!("output stream running");
        {
            log::debug!("Waiting for output 0 to start running...");
            let timeout = Timeout::from_secs(1);
            while output.control() & (1 << 1) == 0 {
                timeout.run().map_err(|()| {
                    log::error!("timeout on output running");
                    Error::new(EIO)
                })?;
            }
        }

        log::debug!(
            "Output 0 CONTROL {:#X} STATUS {:#X} POS {:#X}",
            output.control(),
            output.status(),
            output.link_position()
        );
        Ok(())
    }
    /*

    pub fn configure_vbox(&mut self) {

        let outpin = self.find_best_output_pin().expect("IHDA: No output pins?!");

        log::debug!("Best pin: {:01X}:{:02X}", outpin.0, outpin.1);

        let path = self.find_path_to_dac(outpin).unwrap();
        log::debug!("Path to DAC: {:X?}", path);

        // Pin enable
        self.cmd.cmd12((0,0xC), 0x707, 0x40);


        // EAPD enable
        self.cmd.cmd12((0,0xC), 0x70C, 2);

        self.set_stream_channel((0,0x3), 1, 0);

        self.update_sound_buffers();


        log::debug!("Supported Formats: {:08X}", self.get_supported_formats((0,0x1)));
        log::debug!("Capabilities: {:08X}", self.get_capabilities((0,0x1)));

        let output = self.get_output_stream_descriptor(0).unwrap();

        output.set_address(self.buff_desc_phys);

        output.set_pcm_format(&super::SR_44_1, BitsPerSample::Bits16, 2);
        output.set_cyclic_buffer_length((NUM_SUB_BUFFS * SUB_BUFF_SIZE) as u32);
        output.set_stream_number(1);
        output.set_last_valid_index((NUM_SUB_BUFFS - 1) as u16);
        output.set_interrupt_on_completion(true);


        self.set_power_state((0,0x3), 0); // Power state 0 is fully on
        self.set_converter_format((0,0x3), &super::SR_44_1, BitsPerSample::Bits16, 2);


        self.cmd.cmd12((0,0x3), 0xA00, 0);

        // Unmute and set gain for pin complex and DAC
        self.set_amplifier_gain_mute((0,0x3), true, true, true, true, 0, false, 0x7f);
        self.set_amplifier_gain_mute((0,0xC), true, true, true, true, 0, false, 0x7f);

        output.run();

        self.beep(1);

    }

    */

    pub fn dump_codec(&self, codec: u8) -> String {
        let mut string = String::new();

        for (_, widget) in self.widget_map.iter() {
            let _ = writeln!(string, "{}", widget);
        }

        string
    }

    // BEEP!!
    pub fn beep(&mut self, div: u8) {
        let addr = self.beep_addr;
        if addr != (0, 0) {
            let _ = self.cmd.cmd12(addr, 0xF0A, div);
        }
    }

    pub fn reset_controller(&mut self) -> Result<()> {
        self.cmd.stop()?;

        self.regs.statests.write(0x7FFF);

        // 3.3.7
        {
            let timeout = Timeout::from_secs(1);
            self.regs.gctl.writef(CRST, false);
            loop {
                if !self.regs.gctl.readf(CRST) {
                    break;
                }
                timeout.run().map_err(|()| {
                    log::error!("failed to start reset");
                    Error::new(EIO)
                })?;
            }
        }

        thread::sleep(Duration::from_millis(1));

        {
            let timeout = Timeout::from_secs(1);
            self.regs.gctl.writef(CRST, true);
            loop {
                if self.regs.gctl.readf(CRST) {
                    break;
                }
                timeout.run().map_err(|()| {
                    log::error!("failed to finish reset");
                    Error::new(EIO)
                })?;
            }
        }

        thread::sleep(Duration::from_millis(2));

        let mut ticks: u32 = 0;
        while self.regs.statests.read() == 0 {
            ticks += 1;
            if ticks > 10000 {
                break;
            }
        }

        let statests = self.regs.statests.read();
        log::debug!("Statests: {:04X}", statests);

        for i in 0..15 {
            if (statests >> i) & 0x1 == 1 {
                self.codecs.push(i as CodecAddr);
            }
        }
        Ok(())
    }

    pub fn num_output_streams(&self) -> usize {
        let gcap = self.regs.gcap.read();
        ((gcap >> 12) & 0xF) as usize
    }

    pub fn num_input_streams(&self) -> usize {
        let gcap = self.regs.gcap.read();
        ((gcap >> 8) & 0xF) as usize
    }

    pub fn num_bidirectional_streams(&self) -> usize {
        let gcap = self.regs.gcap.read();
        ((gcap >> 3) & 0xF) as usize
    }

    pub fn num_serial_data_out(&self) -> usize {
        let gcap = self.regs.gcap.read();
        ((gcap >> 1) & 0x3) as usize
    }

    pub fn info(&self) {
        log::debug!(
            "Intel HD Audio Version {}.{}",
            self.regs.vmaj.read(),
            self.regs.vmin.read()
        );
        log::debug!("IHDA: Input Streams: {}", self.num_input_streams());
        log::debug!("IHDA: Output Streams: {}", self.num_output_streams());
        log::debug!(
            "IHDA: Bidirectional Streams: {}",
            self.num_bidirectional_streams()
        );
        log::debug!("IHDA: Serial Data Outputs: {}", self.num_serial_data_out());
        log::debug!("IHDA: 64-Bit: {}", self.regs.gcap.read() & 1 == 1);
    }

    fn get_input_stream_descriptor(
        &self,
        index: usize,
    ) -> Option<&'static mut StreamDescriptorRegs> {
        unsafe {
            if index < self.num_input_streams() {
                Some(&mut *((self.base + 0x80 + index * 0x20) as *mut StreamDescriptorRegs))
            } else {
                None
            }
        }
    }

    fn get_output_stream_descriptor(
        &self,
        index: usize,
    ) -> Option<&'static mut StreamDescriptorRegs> {
        unsafe {
            if index < self.num_output_streams() {
                Some(
                    &mut *((self.base + 0x80 + self.num_input_streams() * 0x20 + index * 0x20)
                        as *mut StreamDescriptorRegs),
                )
            } else {
                None
            }
        }
    }

    fn get_bidirectional_stream_descriptor(
        &self,
        index: usize,
    ) -> Option<&'static mut StreamDescriptorRegs> {
        unsafe {
            if index < self.num_bidirectional_streams() {
                Some(
                    &mut *((self.base
                        + 0x80
                        + self.num_input_streams() * 0x20
                        + self.num_output_streams() * 0x20
                        + index * 0x20) as *mut StreamDescriptorRegs),
                )
            } else {
                None
            }
        }
    }

    fn set_dma_position_buff_addr(&mut self, addr: u64) {
        let addr_val = addr & !0x7F;
        self.regs.dplbase.write((addr_val & 0xFFFFFFFF) as u32);
        self.regs.dpubase.write((addr_val >> 32) as u32);
    }

    fn set_stream_channel(&mut self, addr: WidgetAddr, stream: u8, channel: u8) -> Result<()> {
        let val = ((stream & 0xF) << 4) | (channel & 0xF);
        self.cmd.cmd12(addr, 0x706, val)?;
        Ok(())
    }

    fn set_power_state(&mut self, addr: WidgetAddr, state: u8) -> Result<()> {
        self.cmd.cmd12(addr, 0x705, state & 0xF)?;
        Ok(())
    }

    fn get_supported_formats(&mut self, addr: WidgetAddr) -> Result<u32> {
        Ok(self.cmd.cmd12(addr, 0xF00, 0x0A)? as u32)
    }

    fn get_capabilities(&mut self, addr: WidgetAddr) -> Result<u32> {
        Ok(self.cmd.cmd12(addr, 0xF00, 0x09)? as u32)
    }

    fn set_converter_format(
        &mut self,
        addr: WidgetAddr,
        sr: &super::SampleRate,
        bps: BitsPerSample,
        channels: u8,
    ) -> Result<()> {
        let fmt = super::format_to_u16(sr, bps, channels);
        self.cmd.cmd4(addr, 0x2, fmt)?;
        Ok(())
    }

    fn set_amplifier_gain_mute(
        &mut self,
        addr: WidgetAddr,
        output: bool,
        input: bool,
        left: bool,
        right: bool,
        index: u8,
        mute: bool,
        gain: u8,
    ) -> Result<()> {
        let mut payload: u16 = 0;

        if output {
            payload |= 1 << 15;
        }
        if input {
            payload |= 1 << 14;
        }
        if left {
            payload |= 1 << 13;
        }
        if right {
            payload |= 1 << 12;
        }
        if mute {
            payload |= 1 << 7;
        }
        payload |= ((index as u16) & 0x0F) << 8;
        payload |= (gain as u16) & 0x7F;

        self.cmd.cmd4(addr, 0x3, payload)?;
        Ok(())
    }

    pub fn write_to_output(&mut self, index: u8, buf: &[u8]) -> Poll<Result<usize>> {
        let output = self.get_output_stream_descriptor(index as usize).unwrap();
        let os = self.output_streams.get_mut(index as usize).unwrap();

        //let sample_size:usize = output.sample_size();
        let open_block = (output.link_position() as usize) / os.block_size();

        //log::trace!("Status: {:02X} Pos: {:08X} Output CTL: {:06X}", output.status(), output.link_position(), output.control());

        if os.current_block() == (open_block + 3) % NUM_SUB_BUFFS {
            // Block if we already are 3 buffers ahead
            Poll::Pending
        } else {
            Poll::Ready(os.write_block(buf))
        }
    }

    pub fn handle_interrupts(&mut self) -> bool {
        let intsts = self.regs.intsts.read();
        if ((intsts >> 31) & 1) == 1 {
            // Global Interrupt Status
            if ((intsts >> 30) & 1) == 1 {
                // Controller Interrupt Status
                self.handle_controller_interrupt();
            }

            let sis = intsts & 0x3FFFFFFF;
            if sis != 0 {
                self.handle_stream_interrupts(sis);
            }
        }
        intsts != 0
    }

    pub fn handle_controller_interrupt(&mut self) {}

    pub fn handle_stream_interrupts(&mut self, sis: u32) {
        let iss = self.num_input_streams();
        let oss = self.num_output_streams();
        let bss = self.num_bidirectional_streams();

        for i in 0..iss {
            if ((sis >> i) & 1) == 1 {
                let input = self.get_input_stream_descriptor(i).unwrap();
                input.clear_interrupts();
            }
        }

        for i in 0..oss {
            if ((sis >> (i + iss)) & 1) == 1 {
                let output = self.get_output_stream_descriptor(i).unwrap();
                output.clear_interrupts();
            }
        }

        for i in 0..bss {
            if ((sis >> (i + iss + oss)) & 1) == 1 {
                let bid = self.get_bidirectional_stream_descriptor(i).unwrap();
                bid.clear_interrupts();
            }
        }
    }

    fn validate_path(&mut self, path: &Vec<&str>) -> bool {
        log::debug!("Path: {:?}", path);
        let mut it = path.iter();
        match it.next() {
            Some(card_str) if (*card_str).starts_with("card") => {
                match usize::from_str_radix(&(*card_str)[4..], 10) {
                    Ok(card_num) => {
                        log::debug!("Card# {}", card_num);
                        match it.next() {
                            Some(codec_str) if (*codec_str).starts_with("codec#") => {
                                match usize::from_str_radix(&(*codec_str)[6..], 10) {
                                    Ok(_codec_num) => {
                                        //let id = self.next_id.fetch_add(1, Ordering::SeqCst);
                                        //self.handles.lock().insert(id, Handle::Disk(disk.clone(), 0));
                                        true
                                    }
                                    _ => false,
                                }
                            }
                            Some(pcmout_str) if (*pcmout_str).starts_with("pcmout") => {
                                match usize::from_str_radix(&(*pcmout_str)[6..], 10) {
                                    Ok(pcmout_num) => {
                                        log::debug!("pcmout {}", pcmout_num);
                                        true
                                    }
                                    _ => false,
                                }
                            }
                            Some(pcmin_str) if (*pcmin_str).starts_with("pcmin") => {
                                match usize::from_str_radix(&(*pcmin_str)[6..], 10) {
                                    Ok(pcmin_num) => {
                                        log::debug!("pcmin {}", pcmin_num);
                                        true
                                    }
                                    _ => false,
                                }
                            }
                            _ => false,
                        }
                    }
                    _ => false,
                }
            }
            Some(cards_str) if *cards_str == "cards" => true,
            _ => false,
        }
    }
    pub fn process_audio_queue(&mut self) {
        let consumer: &mut redox_rings::user::Consumer<AudioChunk> = match self.consumer.as_mut() {
            Some(c) => c,
            None => {
                return;
            }
        };

        let chunk = match consumer.pop() {
            Ok(chunk) => chunk,
            Err(_) => [(0, 0); HW_BUFFER_SIZE],
        };

        let buf_ptr = chunk.as_ptr() as *const u8;
        let buf_len = size_of_val(&chunk);
        let buf = unsafe { std::slice::from_raw_parts(buf_ptr, buf_len) };

        let _ = self.write_to_output(0, buf);
    }
}

impl Drop for IntelHDA {
    fn drop(&mut self) {
        log::debug!("IHDA: Deallocating IHDA driver.");
    }
}

impl SchemeSync for IntelHDA {
    fn scheme_root(&mut self) -> Result<usize> {
        Ok(self.handles.lock().insert(Handle::SchemeRoot))
    }
    fn openat(
        &mut self,
        dirfd: usize,
        path: &str,
        _flags: usize,
        _fcntl_flags: u32,
        ctx: &CallerCtx,
    ) -> Result<OpenResult> {
        //let path: Vec<&str>;
        /*
        match str::from_utf8(_path) {
            Ok(p)  => {
                    path = p.split("/").collect();
                    if !self.validate_path(&path) {
                        return Err(Error::new(EINVAL));

                },
            Err(_) => {return Err(Error::new(EINVAL));},
        }*/

        // TODO:
        if ctx.uid != 0 {
            return Err(Error::new(EACCES));
        }
        let parent_handle_type = {
            let handles = self.handles.lock();
            let handle = handles.get(dirfd)?;
            if matches!(handle, Handle::SchemeRoot) {
                Handle::SchemeRoot
            } else if matches!(handle, Handle::Todo) {
                Handle::Todo
            } else {
                return Err(Error::new(ENOTDIR));
            }
        };
        match parent_handle_type {
            Handle::SchemeRoot => {
                //let path: Vec<&str>;
                /*
                match str::from_utf8(_path) {
                    Ok(p)  => {
                            path = p.split("/").collect();
                            if !self.validate_path(&path) {
                                return Err(Error::new(EINVAL));

                        },
                    Err(_) => {return Err(Error::new(EINVAL));},
                }*/
                let handle = match path.trim_matches('/') {
                    //TODO: allow multiple codecs
                    "codec" => Handle::StrBuf(self.dump_codec(0).into_bytes()),
                    _ => Handle::Todo,
                };
                let id = self.handles.lock().insert(handle);

                // TODO: always positioned?
                Ok(OpenResult::ThisScheme {
                    number: id,
                    flags: NewFdFlags::POSITIONED,
                })
            }
            Handle::Todo => {
                if path != "audio_shm" {
                    return Err(Error::new(ENOENT));
                }

                let shm_fd = libredox::Fd::open(
                    "/scheme/shm/audio_shm",
                    libredox::flag::O_CREAT
                        | libredox::flag::O_RDWR
                        | libredox::flag::O_CLOEXEC
                        | libredox::flag::O_EXCL,
                    0,
                )
                .map_err(|e| {
                    log::error!("ihdad: failed to open 'audio_shm': {:?}", e);
                    e
                })?;

                let fd = shm_fd.raw();

                let consumer =
                    redox_rings::user::Consumer::<AudioChunk>::from_fd(shm_fd, true, Some(2))?;

                if self.consumer.is_some() {
                    return Err(Error::new(EEXIST));
                } else {
                    self.consumer = Some(consumer);
                }

                Ok(OpenResult::OtherScheme { fd })
            }
            _ => Err(Error::new(EBADF)),
        }
    }
    fn read(
        &mut self,
        id: usize,
        buf: &mut [u8],
        offset: u64,
        _flags: u32,
        _ctx: &CallerCtx,
    ) -> Result<usize> {
        let handles = self.handles.lock();
        let Handle::StrBuf(strbuf) = handles.get(id)? else {
            return Err(Error::new(EBADF));
        };

        let src = usize::try_from(offset)
            .ok()
            .and_then(|o| strbuf.get(o..))
            .unwrap_or(&[]);
        let len = src.len().min(buf.len());
        buf[..len].copy_from_slice(&src[..len]);
        Ok(len)
    }

    fn write(
        &mut self,
        id: usize,
        buf: &[u8],
        _offset: u64,
        _flags: u32,
        _ctx: &CallerCtx,
    ) -> Result<usize> {
        let index = {
            let mut handles = self.handles.lock();
            match handles.get_mut(id)? {
                Handle::Todo => 0,
                _ => return Err(Error::new(EBADF)),
            }
        };

        //log::debug!("Int count: {}", self.int_counter);

        match self.write_to_output(index, buf) {
            Poll::Ready(r) => r,
            Poll::Pending => Err(Error::new(EWOULDBLOCK)),
        }
    }

    fn fpath(&mut self, _id: usize, buf: &mut [u8], _ctx: &CallerCtx) -> Result<usize> {
        FpathWriter::with(buf, "audiohw", |_| Ok(()))
    }

    fn on_close(&mut self, id: usize) {
        self.handles.lock().remove(id);
    }
}
