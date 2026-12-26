//! seprobe: read-only look at the Tegra security engine (SE) and RNG nodes.
//!
//! Prints every devicetree node whose compatible string or name mentions `-se`, `rng` or `crypto`:
//! path, status, compatible, reg, clocks/resets/power-domains, and for each BPMP id the live state
//! from the bpmp scheme. It never touches the block's registers (an unclocked block can hang the bus).

use dt_interface::Tree;
use std::fs;

fn cells(tree: &Tree, node: usize, prop: &str) -> Vec<u32> {
    tree.prop(node, prop)
        .map(|v| v.chunks_exact(4).map(|c| u32::from_be_bytes(c.try_into().unwrap())).collect())
        .unwrap_or_default()
}

fn interesting(s: &str) -> bool {
    let s = s.to_ascii_lowercase();
    s.contains("-se") || s.contains("rng") || s.contains("crypto") || s.contains("tegra-se")
}

fn bpmp(kind: &str, id: u32) -> String {
    match fs::read_to_string(format!("/scheme/bpmp/{kind}/{id}")) {
        Ok(s) => s.trim().to_string(),
        Err(e) => format!("({e})"),
    }
}

fn main() {
    let dtb = dt_interface::read_dtb().expect("devicetree");
    let tree = Tree::parse(&dtb).expect("parse");
    let mut n = 0;
    for i in 0..tree.nodes.len() {
        let compat = tree.strings(i, "compatible");
        if !(compat.iter().any(|c| interesting(c)) || interesting(tree.nodes[i].name)) {
            continue;
        }
        n += 1;
        println!("node {} status={}", tree.path(i), if tree.is_enabled(i) { "enabled" } else { "disabled" });
        println!("  compatible {:?}", compat);
        for (a, s) in tree.regs(i) {
            println!("  reg {a:#x} size {s:#x}");
        }
        // BPMP phandle lists: <&bpmp id>, two cells each.
        for (prop, kind) in [("clocks", "clk"), ("resets", "reset"), ("power-domains", "pg")] {
            let c = cells(&tree, i, prop);
            let mut k = 0;
            while k + 1 < c.len() {
                let target = tree.by_phandle(c[k]).map(|t| tree.path(t)).unwrap_or_default();
                if target == "/bpmp" {
                    let id = c[k + 1];
                    let state = if kind == "reset" { String::new() } else { bpmp(kind, id) };
                    println!("  {prop} bpmp {id:#x} {state}");
                } else {
                    println!("  {prop} <{:#x} ..> -> {target}", c[k]);
                }
                k += 2;
            }
        }
        for p in ["iommus", "dma-coherent", "nvidia,secure", "status"] {
            if let Some(v) = tree.prop(i, p) {
                println!("  {p} {:02x?}", &v[..v.len().min(16)]);
            }
        }
    }
    println!("seprobe: {n} node(s) matched");
}
