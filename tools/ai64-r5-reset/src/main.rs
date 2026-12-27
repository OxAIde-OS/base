//! AI-64 remote-reset listener for a free MAIN-domain Cortex-R5F core (r5f@5e00000, MAIN_1_R5_0 / host 40).
//!
//! Polls WKUP_UART0 for the line `RESET-AI64-<TAG>` and then sends TISCI_MSG_SYS_RESET to the System Firmware
//! through its own Secure Proxy threads. Also writes a status block (the "mailbox") at the start of its BTCM so
//! the A72 side (U-Boot `md`) can see that it is alive, even without a UART adapter.
//!
//! Heartbeat watchdog (the A72 side is `rtiwdt` in `mode=r5`): the A72 maps this core's BTCM (system address
//! 0x5e10000 = R5 address 0x41010000) and uses the mailbox words 32..37:
//! - `MB_WD_COUNT` (A72 writes): a counter the A72 increments every few seconds;
//! - `MB_WD_TIMEOUT` (A72 writes): seconds without a counter change before the reset (0 = 60, limited to 10..3600);
//! - `MB_WD_ARM` (A72 writes): `WD_MAGIC` arms (after COUNT and TIMEOUT are set), anything else disarms;
//! - `MB_WD_STATE` (R5 writes): 0 unarmed, 1 armed, 2 reset sent, 0x80+n send error n;
//! - `MB_WD_SINCE` (R5 writes): half seconds since the counter last changed; `MB_WD_FIRES`: resets attempted.
//! Unarmed (Debian, U-Boot) there is no watchdog. The time base is the R5 cycle counter assuming 1 GHz, so
//! "seconds" are approximate (+-25 %). All mailbox words are cleared when the listener starts.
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
const MB_WD_ARM: usize = 32;
const MB_WD_COUNT: usize = 33;
const MB_WD_TIMEOUT: usize = 34;
const MB_WD_STATE: usize = 35;
const MB_WD_SINCE: usize = 36;
const MB_WD_FIRES: usize = 37;
const MB_WORDS: usize = 64; // the 0x100-byte mailbox
const WD_MAGIC: u32 = 0x5744_4F47; // "WDOG"
const WD_TICK: u32 = 500_000_000; // 0.5 s at an assumed 1 GHz R5 clock
const WD_DEFAULT_S: u32 = 60;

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
    for i in 0..MB_WORDS {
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
    // heartbeat watchdog state
    let mut wd_armed = false;
    let mut wd_last_count = 0u32;
    let mut wd_since = 0u32; // half seconds
    let mut wd_limit = 0u32; // half seconds
    let mut wd_fired = false;
    let mut wd_tick = cycles();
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
        // ---- heartbeat watchdog ----
        let arm = mb_get(MB_WD_ARM) == WD_MAGIC;
        if arm && !wd_armed {
            let t = mb_get(MB_WD_TIMEOUT);
            let t = if t == 0 { WD_DEFAULT_S } else { t.clamp(10, 3600) };
            wd_limit = t * 2;
            wd_last_count = mb_get(MB_WD_COUNT);
            wd_since = 0;
            wd_fired = false;
            wd_armed = true;
            wd_tick = cycles();
            mb_set(MB_WD_SINCE, 0);
            mb_set(MB_WD_STATE, 1);
            uart_puts("ai64-r5-reset: watchdog armed\r\n");
        } else if !arm && wd_armed {
            wd_armed = false;
            mb_set(MB_WD_STATE, 0);
            uart_puts("ai64-r5-reset: watchdog disarmed\r\n");
        }
        if wd_armed {
            let c = mb_get(MB_WD_COUNT);
            if c != wd_last_count {
                wd_last_count = c;
                wd_since = 0;
                wd_fired = false;
                mb_set(MB_WD_SINCE, 0);
                mb_set(MB_WD_STATE, 1);
            }
            let t = cycles();
            if t.wrapping_sub(wd_tick) >= WD_TICK {
                wd_tick = t;
                wd_since = wd_since.saturating_add(1);
                mb_set(MB_WD_SINCE, wd_since);
                // fire once the limit is reached, then retry every 10 s if the reset did not take effect
                if wd_since >= wd_limit && (!wd_fired || (wd_since - wd_limit) % 20 == 0) {
                    wd_fired = true;
                    uart_puts("ai64-r5-reset: watchdog expired, RESET\r\n");
                    seq = seq.wrapping_add(1);
                    let r = tisci(MSG_SYS_RESET, 0, seq, true);
                    mb_set(MB_SYNC_REPLY, r);
                    mb_set(MB_WD_FIRES, mb_get(MB_WD_FIRES).wrapping_add(1));
                    mb_set(MB_WD_STATE, if r == 0 { 2 } else { 0x80 + r });
                }
            }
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
