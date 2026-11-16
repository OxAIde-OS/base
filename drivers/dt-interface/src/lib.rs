//! Devicetree support for platform (non-PCI) drivers.
//!
//! * [`Tree`]: a small flattened-devicetree parser (no external crate) with
//!   the two pieces every platform driver needs resolved correctly:
//!   `reg` addresses translated through every ancestor's `ranges`, and
//!   interrupts resolved to their controller per the devicetree spec
//!   (own `interrupt-parent`, else inherited from an ancestor; plus
//!   `interrupts-extended`).
//! * [`DtDevice`]: what hwd passes to the driver it spawns for a node, in
//!   environment variables: node path, `compatible`, translated register
//!   ranges and irq scheme paths. Drivers map registers with
//!   [`DtDevice::map_reg`] and open interrupts with [`DtDevice::open_irq`].

use std::fs::File;
use std::process::Command;

pub const ENV_PATH: &str = "HWD_DT_PATH";
pub const ENV_COMPATIBLE: &str = "HWD_DT_COMPATIBLE";
pub const ENV_REGS: &str = "HWD_DT_REGS";
pub const ENV_IRQS: &str = "HWD_DT_IRQS";

/// The kernel's copy of the devicetree blob.
pub fn read_dtb() -> std::io::Result<Vec<u8>> {
    std::fs::read("/scheme/kernel.dtb")
}

// ---------------------------------------------------------------------------
// Parser

const FDT_MAGIC: u32 = 0xd00d_feed;
const FDT_BEGIN_NODE: u32 = 1;
const FDT_END_NODE: u32 = 2;
const FDT_PROP: u32 = 3;
const FDT_NOP: u32 = 4;
const FDT_END: u32 = 9;

pub struct Node<'a> {
    /// Name with unit address, e.g. `serial@ff010000`; empty for the root.
    pub name: &'a str,
    pub parent: Option<usize>,
    pub children: Vec<usize>,
    pub props: Vec<(&'a str, &'a [u8])>,
}

pub struct Tree<'a> {
    pub nodes: Vec<Node<'a>>,
}

fn be32(b: &[u8], off: usize) -> Option<u32> {
    Some(u32::from_be_bytes(b.get(off..off + 4)?.try_into().ok()?))
}

fn cstr(b: &[u8], off: usize) -> Option<&str> {
    let rest = b.get(off..)?;
    let len = rest.iter().position(|&c| c == 0)?;
    std::str::from_utf8(&rest[..len]).ok()
}

/// Read a big-endian number of `cells` 32-bit cells.
pub fn read_cells(b: &[u8], cells: usize) -> Option<u64> {
    if cells == 0 || cells > 2 || b.len() < cells * 4 {
        return None;
    }
    let mut v = 0u64;
    for i in 0..cells {
        v = (v << 32) | u64::from(be32(b, i * 4)?);
    }
    Some(v)
}

impl<'a> Tree<'a> {
    pub fn parse(dtb: &'a [u8]) -> Result<Self, &'static str> {
        if be32(dtb, 0) != Some(FDT_MAGIC) {
            return Err("bad devicetree magic");
        }
        let total = be32(dtb, 4).ok_or("short header")? as usize;
        let dtb = dtb.get(..total).ok_or("truncated devicetree")?;
        let off_struct = be32(dtb, 8).ok_or("short header")? as usize;
        let off_strings = be32(dtb, 12).ok_or("short header")? as usize;

        let mut nodes: Vec<Node<'a>> = Vec::new();
        let mut stack: Vec<usize> = Vec::new();
        let mut p = off_struct;
        loop {
            let token = be32(dtb, p).ok_or("unterminated structure block")?;
            p += 4;
            match token {
                FDT_BEGIN_NODE => {
                    let name = cstr(dtb, p).ok_or("bad node name")?;
                    p = (p + name.len() + 1 + 3) & !3;
                    let idx = nodes.len();
                    let parent = stack.last().copied();
                    nodes.push(Node { name, parent, children: Vec::new(), props: Vec::new() });
                    if let Some(parent) = parent {
                        nodes[parent].children.push(idx);
                    }
                    stack.push(idx);
                }
                FDT_END_NODE => {
                    stack.pop().ok_or("unbalanced END_NODE")?;
                }
                FDT_PROP => {
                    let len = be32(dtb, p).ok_or("bad property")? as usize;
                    let nameoff = be32(dtb, p + 4).ok_or("bad property")? as usize;
                    p += 8;
                    let value = dtb.get(p..p + len).ok_or("property past end")?;
                    p = (p + len + 3) & !3;
                    let name = cstr(dtb, off_strings + nameoff).ok_or("bad property name")?;
                    let node = *stack.last().ok_or("property outside a node")?;
                    nodes[node].props.push((name, value));
                }
                FDT_NOP => {}
                FDT_END => break,
                _ => return Err("unknown structure token"),
            }
        }
        if nodes.is_empty() {
            return Err("empty devicetree");
        }
        Ok(Self { nodes })
    }

    pub fn prop(&self, node: usize, name: &str) -> Option<&'a [u8]> {
        self.nodes[node].props.iter().find(|(n, _)| *n == name).map(|(_, v)| *v)
    }

    pub fn prop_u32(&self, node: usize, name: &str) -> Option<u32> {
        let v = self.prop(node, name)?;
        if v.len() == 4 { be32(v, 0) } else { None }
    }

    /// A string-list property (`compatible`, `status`, ...).
    pub fn strings(&self, node: usize, name: &str) -> Vec<&'a str> {
        self.prop(node, name)
            .map(|v| {
                v.split(|&b| b == 0)
                    .filter(|s| !s.is_empty())
                    .filter_map(|s| std::str::from_utf8(s).ok())
                    .collect()
            })
            .unwrap_or_default()
    }

    pub fn path(&self, node: usize) -> String {
        let mut parts = Vec::new();
        let mut cur = Some(node);
        while let Some(n) = cur {
            if self.nodes[n].parent.is_some() {
                parts.push(self.nodes[n].name);
            }
            cur = self.nodes[n].parent;
        }
        parts.reverse();
        format!("/{}", parts.join("/"))
    }

    pub fn find_path(&self, path: &str) -> Option<usize> {
        let mut cur = 0;
        for part in path.split('/').filter(|p| !p.is_empty()) {
            cur = *self.nodes[cur].children.iter().find(|&&c| {
                let name = self.nodes[c].name;
                name == part || name.split('@').next() == Some(part)
            })?;
        }
        Some(cur)
    }

    pub fn by_phandle(&self, phandle: u32) -> Option<usize> {
        (0..self.nodes.len()).find(|&n| {
            self.prop_u32(n, "phandle") == Some(phandle)
                || self.prop_u32(n, "linux,phandle") == Some(phandle)
        })
    }

    /// `status` absent, "okay" or "ok".
    pub fn is_enabled(&self, node: usize) -> bool {
        match self.strings(node, "status").first() {
            None => true,
            Some(s) => *s == "okay" || *s == "ok",
        }
    }

    fn address_cells(&self, bus: usize) -> usize {
        self.prop_u32(bus, "#address-cells").unwrap_or(2) as usize
    }

    fn size_cells(&self, bus: usize) -> usize {
        self.prop_u32(bus, "#size-cells").unwrap_or(1) as usize
    }

    /// `reg` entries as CPU physical (address, size), translated through
    /// every ancestor bus's `ranges`. Entries that don't translate (a bus
    /// without `ranges`) are left out.
    pub fn regs(&self, node: usize) -> Vec<(u64, u64)> {
        let Some(parent) = self.nodes[node].parent else { return Vec::new() };
        let Some(reg) = self.prop(node, "reg") else { return Vec::new() };
        let (ac, sc) = (self.address_cells(parent), self.size_cells(parent));
        let width = (ac + sc) * 4;
        if width == 0 {
            return Vec::new();
        }
        reg.chunks_exact(width)
            .filter_map(|e| {
                let addr = read_cells(e, ac)?;
                let size = if sc == 0 { 0 } else { read_cells(&e[ac * 4..], sc)? };
                Some((self.translate(parent, addr, size)?, size))
            })
            .collect()
    }

    /// Translate an address in `bus`'s child address space to the CPU's.
    pub fn translate(&self, mut bus: usize, mut addr: u64, size: u64) -> Option<u64> {
        while let Some(up) = self.nodes[bus].parent {
            let ranges = self.prop(bus, "ranges")?;
            if !ranges.is_empty() {
                let (cac, pac, sc) =
                    (self.address_cells(bus), self.address_cells(up), self.size_cells(bus));
                let width = (cac + pac + sc) * 4;
                let mut hit = None;
                for e in ranges.chunks_exact(width.max(4)) {
                    // PCI-style 3-cell child addresses: use the low 2 cells.
                    let child = read_cells(&e[(cac.saturating_sub(2)) * 4..], cac.min(2))?;
                    let parent_addr = read_cells(&e[cac * 4..], pac.min(2))?;
                    let len = read_cells(&e[(cac + pac) * 4..], sc.min(2))?;
                    if addr >= child && addr.checked_add(size)? <= child.checked_add(len)? {
                        hit = Some(parent_addr + (addr - child));
                        break;
                    }
                }
                addr = hit?;
            }
            bus = up;
        }
        Some(addr)
    }

    /// The interrupt parent of `node` and its `#interrupt-cells`.
    pub fn interrupt_parent(&self, node: usize) -> Option<(u32, usize)> {
        let mut cur = node;
        let mut first = true;
        loop {
            if !first && self.prop(cur, "interrupt-controller").is_some() {
                let phandle = self.prop_u32(cur, "phandle")?;
                return Some((phandle, self.prop_u32(cur, "#interrupt-cells")? as usize));
            }
            if let Some(phandle) = self.prop_u32(cur, "interrupt-parent") {
                let ctrl = self.by_phandle(phandle)?;
                return Some((phandle, self.prop_u32(ctrl, "#interrupt-cells")? as usize));
            }
            first = false;
            cur = self.nodes[cur].parent?;
        }
    }

    /// Interrupts as kernel irq scheme paths
    /// (`/scheme/irq/phandle-<controller>/<cell>,<cell>,...`).
    pub fn irq_paths(&self, node: usize) -> Vec<String> {
        let fmt = |phandle: u32, cells: &[u8]| {
            let parts: Vec<String> =
                cells.chunks_exact(4).filter_map(|c| be32(c, 0)).map(|v| v.to_string()).collect();
            format!("/scheme/irq/phandle-{}/{}", phandle, parts.join(","))
        };
        let mut out = Vec::new();
        if let Some(ext) = self.prop(node, "interrupts-extended") {
            let mut p = 0;
            while p + 4 <= ext.len() {
                let Some(phandle) = be32(ext, p) else { break };
                let Some(ctrl) = self.by_phandle(phandle) else { break };
                let Some(n) = self.prop_u32(ctrl, "#interrupt-cells") else { break };
                let end = p + 4 + n as usize * 4;
                let Some(cells) = ext.get(p + 4..end) else { break };
                out.push(fmt(phandle, cells));
                p = end;
            }
        } else if let Some(ints) = self.prop(node, "interrupts") {
            if let Some((phandle, n)) = self.interrupt_parent(node) {
                if n > 0 {
                    for cells in ints.chunks_exact(n * 4) {
                        out.push(fmt(phandle, cells));
                    }
                }
            }
        }
        out
    }
}

// ---------------------------------------------------------------------------
// hwd -> driver handoff

#[derive(Clone, Debug, Default)]
pub struct DtDevice {
    /// Full node path, e.g. `/pl061@9030000`.
    pub path: String,
    pub compatible: Vec<String>,
    /// CPU physical (address, size).
    pub regs: Vec<(u64, u64)>,
    /// Irq scheme paths to open with [`DtDevice::open_irq`].
    pub irqs: Vec<String>,
}

impl DtDevice {
    pub fn from_tree(tree: &Tree, node: usize) -> Self {
        Self {
            path: tree.path(node),
            compatible: tree.strings(node, "compatible").iter().map(|s| s.to_string()).collect(),
            regs: tree.regs(node),
            irqs: tree.irq_paths(node),
        }
    }

    pub fn set_env(&self, cmd: &mut Command) {
        let regs: Vec<String> =
            self.regs.iter().map(|(a, s)| format!("{a:#x}:{s:#x}")).collect();
        cmd.env(ENV_PATH, &self.path)
            // ';': compatible strings contain commas ("snps,dwc3")
            .env(ENV_COMPATIBLE, self.compatible.join(";"))
            .env(ENV_REGS, regs.join(";"))
            .env(ENV_IRQS, self.irqs.join(";"));
    }

    /// The device hwd spawned this driver for.
    pub fn from_env() -> Option<Self> {
        let path = std::env::var(ENV_PATH).ok()?;
        let list = |name: &str, sep: char| -> Vec<String> {
            std::env::var(name)
                .unwrap_or_default()
                .split(sep)
                .filter(|s| !s.is_empty())
                .map(str::to_string)
                .collect()
        };
        let regs = list(ENV_REGS, ';')
            .iter()
            .filter_map(|r| {
                let (a, s) = r.split_once(':')?;
                let hex = |v: &str| u64::from_str_radix(v.trim_start_matches("0x"), 16).ok();
                Some((hex(a)?, hex(s)?))
            })
            .collect();
        Some(Self { path, compatible: list(ENV_COMPATIBLE, ';'), regs, irqs: list(ENV_IRQS, ';') })
    }

    /// Map register range `index` as device memory.
    ///
    /// # Safety
    /// The range must be MMIO that this driver owns.
    pub unsafe fn map_reg(&self, index: usize) -> Result<*mut u8, String> {
        let (addr, size) = *self.regs.get(index).ok_or_else(|| format!("{}: no reg {index}", self.path))?;
        let page = 4096u64;
        let base = addr & !(page - 1);
        let len = (addr + size).next_multiple_of(page) - base;
        let ptr = unsafe {
            common::physmap(base as usize, len as usize, common::Prot::RW, common::MemoryType::DeviceMemory)
        }
        .map_err(|e| format!("{}: physmap {addr:#x}: {e}", self.path))?;
        Ok(unsafe { (ptr as *mut u8).add((addr - base) as usize) })
    }

    /// Open interrupt `index` (read: wait/count, write back: acknowledge).
    pub fn open_irq(&self, index: usize) -> Result<File, String> {
        let path = self.irqs.get(index).ok_or_else(|| format!("{}: no irq {index}", self.path))?;
        File::create(path).map_err(|e| format!("{}: open {path}: {e}", self.path))
    }
}
