//! AI-64 remote-reset listener for a free MAIN-domain Cortex-R5F core (r5f@5e00000, MAIN_1_R5_0 / host 40).
//!
//! Polls WKUP_UART0 for the line `RESET-AI64-<TAG>` and then sends TISCI_MSG_SYS_RESET to the System Firmware
//! through its own Secure Proxy threads. Also writes a status block (the "mailbox") at the start of its BTCM so
//! the A72 side (U-Boot `md`) can see that it is alive, even without a UART adapter.
//!
//! Register/ABI facts only from TI's public TISCI user guide and the Secure Proxy layout already used by tiscid.
#![no_std]
#![no_main]

use core::arch::{asm, global_asm};
use core::ptr::{read_volatile, write_volatile};

global_asm!(
    r#"
    .section .vectors,"ax"
    .global _vectors
    .arm
_vectors:
    ldr pc, =_start          @ reset
    ldr pc, =_trap_undef     @ undefined
    ldr pc, =_trap_svc       @ svc
    ldr pc, =_trap_pabt      @ prefetch abort
    ldr pc, =_trap_dabt      @ data abort
    nop
    ldr pc, =_trap_irq
    ldr pc, =_trap_fiq
    .ltorg

    .text
    .arm
_start:
    cpsid if
    ldr sp, =_stack_top
    @ Vectors at 0 (SCTLR.V = 0), ARM state exceptions (TE = 0), MPU/caches off, alignment checks off.
    mrc p15, 0, r0, c1, c0, 0
    ldr r1, =0x42003007        @ M, A, C, I, V, EE, TE: clear
    bic r0, r0, r1
    mcr p15, 0, r0, c1, c0, 0
    isb
    bl main
1:  wfi
    b 1b
_trap_undef: mov r0, #1
    b _trap
_trap_svc:   mov r0, #2
    b _trap
_trap_pabt:  mov r0, #3
    b _trap
_trap_dabt:  mov r0, #4
    b _trap
_trap_irq:   mov r0, #5
    b _trap
_trap_fiq:   mov r0, #6
    b _trap
_trap:
    ldr sp, =_stack_top
    bl trap_record
1:  wfi
    b 1b
    .ltorg
"#
);

const MAILBOX: *mut u32 = 0x4101_0000 as *mut u32;
// mailbox words
const MB_MAGIC: usize = 0; // 0xA64_0001 when running
const MB_HEARTBEAT: usize = 1;
const MB_STATE: usize = 2; // 1 up, 2 tisci version ok, 0x80+n tisci error n, 0x100 magic seen, 0x101 reset sent
const MB_TRAP: usize = 3; // trap kind (1 undef .. 4 dabt) in low byte
const MB_DFSR: usize = 4;
const MB_DFAR: usize = 5;
const MB_IFSR: usize = 6;
const MB_REPLY: usize = 8; // 8..23: last TISCI reply words (15)
const MB_UART_RX: usize = 24; // count of bytes received on the UART
const MB_SYNC_REPLY: usize = 25; // reply type/seq of the SYS_RESET attempt
const MB_LOOP: usize = 26; // free-running loop counter

fn mb_set(i: usize, v: u32) {
    unsafe { write_volatile(MAILBOX.add(i), v) }
}
fn mb_get(i: usize) -> u32 {
    unsafe { read_volatile(MAILBOX.add(i)) }
}

#[no_mangle]
extern "C" fn trap_record(kind: u32) {
    let (dfsr, dfar, ifsr): (u32, u32, u32);
    unsafe {
        asm!("mrc p15, 0, {0}, c5, c0, 0", out(reg) dfsr);
        asm!("mrc p15, 0, {0}, c6, c0, 0", out(reg) dfar);
        asm!("mrc p15, 0, {0}, c5, c0, 1", out(reg) ifsr);
    }
    mb_set(MB_DFSR, dfsr);
    mb_set(MB_DFAR, dfar);
    mb_set(MB_IFSR, ifsr);
    mb_set(MB_TRAP, kind);
}

// ---- WKUP_UART0 (TI K3 16550-compatible, 32-bit register stride, already set up for 115200 8N1 by the firmware) ----
const UART: usize = 0x4230_0000;
fn uart_rd(reg: usize) -> u32 {
    unsafe { read_volatile((UART + reg * 4) as *const u32) }
}
fn uart_wr(reg: usize, v: u32) {
    unsafe { write_volatile((UART + reg * 4) as *mut u32, v) }
}
const LSR: usize = 5;
const MB_PAD: usize = 27; // pad config readback (RX, TX)
/// Pad mux (mode 0 = WKUP_UART0 RXD/TXD), unlock the pad partition, then 115200 8N1 from the 48 MHz clock.
fn uart_setup() {
    const CTRL: usize = 0x4301_c000; // WKUP_CTRL_MMR0 padconfig base
    unsafe {
        // the pad partition is expected to be unlocked already (U-Boot); the readback below shows whether the write stuck
        write_volatile((CTRL + 0xa0) as *mut u32, 0x0005_0000); // RX: input enable, pull disabled, mode 0
        write_volatile((CTRL + 0xa4) as *mut u32, 0x0001_0000); // TX: output, pull disabled, mode 0
        mb_set(MB_PAD, read_volatile((CTRL + 0xa0) as *const u32));
        mb_set(MB_PAD + 1, read_volatile((CTRL + 0xa4) as *const u32));
    }
    uart_wr(1, 0); // IER off
    uart_wr(3, 0x83); // LCR: DLAB, 8N1
    uart_wr(0, 26); // DLL: 48 MHz / 16 / 26 = 115384 baud
    uart_wr(1, 0); // DLH
    uart_wr(3, 0x03);
    uart_wr(2, 0x07); // FCR: enable and clear FIFOs
    uart_wr(4, 0x03); // MCR
}
fn uart_put(b: u8) {
    let mut n = 0u32;
    while uart_rd(LSR) & 0x20 == 0 {
        n += 1;
        if n > 200_000 {
            return; // no adapter / no clock: never block the listener
        }
    }
    uart_wr(0, b as u32);
}
fn uart_puts(s: &str) {
    for b in s.bytes() {
        uart_put(b);
    }
}
fn uart_get() -> Option<u8> {
    if uart_rd(LSR) & 1 != 0 {
        mb_set(MB_UART_RX, mb_get(MB_UART_RX).wrapping_add(1));
        Some(uart_rd(0) as u8)
    } else {
        None
    }
}

// ---- TISCI over the MAIN Secure Proxy (NAVSS0_SEC_PROXY_0) ----
const SP_DATA: usize = 0x32c0_0000; // target_data
const SP_RT: usize = 0x3240_0000; // rt
const HOST: u8 = 40; // MAIN_1_R5_0, non-secure context 0 of R5FSS1 core0 (U-Boot only starts the primary core of a split cluster)
const TX_THREAD: usize = 82; // write, high priority
const RX_THREAD: usize = 81; // read, response
const STRIDE: usize = 0x1000;
const MSG_VERSION: u16 = 0x0002;
const MSG_SYS_RESET: u16 = 0x0005;
const FLAG_AOP: u32 = 1 << 1;
const WORDS: usize = 15;

fn sp_rd(base: usize, thread: usize, off: usize) -> u32 {
    unsafe { read_volatile((base + thread * STRIDE + off) as *const u32) }
}
fn sp_wr(base: usize, thread: usize, off: usize, v: u32) {
    unsafe { write_volatile((base + thread * STRIDE + off) as *mut u32, v) }
}

/// Returns 0 on success (reply words stored in the mailbox), otherwise an error code.
fn tisci(msg: u16, body0: u32, seq: u8, wait: bool) -> u32 {
    while sp_rd(SP_RT, RX_THREAD, 0) & 0xff != 0 {
        for i in 0..WORDS {
            sp_rd(SP_DATA, RX_THREAD, 4 + 4 * i);
        }
    }
    if sp_rd(SP_RT, TX_THREAD, 0) & 0xff == 0 {
        return 1; // no credit
    }
    let mut buf = [0u32; WORDS];
    buf[0] = msg as u32 | (HOST as u32) << 16 | (seq as u32) << 24;
    buf[1] = FLAG_AOP;
    buf[2] = body0;
    for (i, w) in buf.iter().enumerate() {
        sp_wr(SP_DATA, TX_THREAD, 4 + 4 * i, *w); // the last register triggers the send
    }
    if !wait {
        return 0;
    }
    let mut spin = 0u32;
    while sp_rd(SP_RT, RX_THREAD, 0) & 0xff == 0 {
        spin += 1;
        if spin > 20_000_000 {
            return 2; // timeout
        }
    }
    for i in 0..WORDS {
        mb_set(MB_REPLY + i, sp_rd(SP_DATA, RX_THREAD, 4 + 4 * i)); // the last read pops
    }
    let r0 = mb_get(MB_REPLY);
    if r0 as u16 != msg || (r0 >> 24) as u8 != seq {
        return 3;
    }
    if mb_get(MB_REPLY + 1) & (1 << 1) == 0 {
        return 4; // no ACK
    }
    0
}

// ---- cycle counter for the heartbeat ----
fn cycles() -> u32 {
    let c: u32;
    unsafe { asm!("mrc p15, 0, {0}, c9, c13, 0", out(reg) c) };
    c
}
fn pmu_start() {
    unsafe {
        asm!("mcr p15, 0, {0}, c9, c12, 0", in(reg) 0x5u32); // PMCR: E | C(reset cycle counter)
        asm!("mcr p15, 0, {0}, c9, c12, 1", in(reg) 0x8000_0000u32); // PMCNTENSET: cycle counter
    }
}

const MAGIC: &[u8] = b"RESET-AI64-7F3A";

#[no_mangle]
extern "C" fn main() -> ! {
    for i in 0..32 {
        mb_set(i, 0);
    }
    mb_set(MB_MAGIC, 0x0A64_0001);
    mb_set(MB_STATE, 1);
    pmu_start();
    uart_setup();
    uart_puts("\r\nai64-r5-reset: up (host 40)\r\n");

    // Prove the Secure Proxy path early, with a harmless request.
    let v = tisci(MSG_VERSION, 0, 1, true);
    mb_set(MB_STATE, if v == 0 { 2 } else { 0x80 + v });

    let mut matched = 0usize;
    let mut last_hb = cycles();
    let mut seq: u8 = 2;
    loop {
        if let Some(b) = uart_get() {
            if b == MAGIC[matched] {
                matched += 1;
                if matched == MAGIC.len() {
                    // a line must end with CR or LF right after the tag
                    mb_set(MB_STATE, 0x100);
                    let mut n = 0u32;
                    let ok = loop {
                        if let Some(c) = uart_get() {
                            break c == b'\r' || c == b'\n';
                        }
                        n += 1;
                        if n > 2_000_000 {
                            break false;
                        }
                    };
                    matched = 0;
                    if ok {
                        uart_puts("ai64-r5-reset: RESET\r\n");
                        seq = seq.wrapping_add(1);
                        // domain 0 = DOMGRP_COMPATIBILITY (whole system, same as the MCU group)
                        let r = tisci(MSG_SYS_RESET, 0, seq, true);
                        mb_set(MB_SYNC_REPLY, r);
                        mb_set(MB_STATE, 0x101);
                    }
                }
            } else {
                matched = if b == MAGIC[0] { 1 } else { 0 };
            }
        }
        // Test hook (cargo feature `mb-trigger`): the A72 side writes 0x52455345 to mailbox word 30 (U-Boot `mw`).
        #[cfg(feature = "mb-trigger")]
        if mb_get(30) == 0x5245_5345 {
            mb_set(30, 0);
            seq = seq.wrapping_add(1);
            mb_set(MB_SYNC_REPLY, tisci(MSG_SYS_RESET, 0, seq, true));
            mb_set(MB_STATE, 0x101);
        }
        let now = cycles();
        if now.wrapping_sub(last_hb) > 1_000_000_000 {
            last_hb = now;
            mb_set(MB_HEARTBEAT, mb_get(MB_HEARTBEAT).wrapping_add(1));
            uart_puts("ai64-r5-reset: alive\r\n");
        }
        // fast mailbox heartbeat to show the loop runs
        mb_set(MB_LOOP, mb_get(MB_LOOP).wrapping_add(1));
    }
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {}
}
