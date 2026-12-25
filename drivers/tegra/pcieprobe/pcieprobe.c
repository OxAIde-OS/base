// ---- Derived in part from edk2-nvidia (Drivers/PcieDWControllerDxe, Drivers/TegraP2UDxe), BSD-2-Clause-Patent; licence text of the edk2-nvidia LICENSE file
//
// Copyright (c) 2019-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
//
// SPDX-License-Identifier: BSD-2-Clause-Patent
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
//
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
//
// Subject to the terms and conditions of this license, each copyright holder
// and contributor hereby grants to those receiving rights under this license
// a perpetual, worldwide, non-exclusive, no-charge, royalty-free, irrevocable
// (except for failure to satisfy the conditions of this license) patent
// license to make, have made, use, offer to sell, sell, import, and otherwise
// transfer this software, where such license applies only to those patent
// claims, already acquired or hereafter acquired, licensable by such copyright
// holder or contributor that are necessarily infringed by:
//
// (a) their Contribution(s) (the licensed copyrights of copyright holders and
//     non-copyrightable additions of contributors, in source or binary form)
//     alone; or
//
// (b) combination of their Contribution(s) with the work of authorship to
//     which such Contribution(s) was added by such copyright holder or
//     contributor, if, at the time the Contribution is added, such addition
//     causes such combination to be necessarily infringed. The patent license
//     shall not apply to any other combinations which include the
//     Contribution.
//
// Except as expressly stated above, no rights or licenses from any copyright
// holder or contributor is granted under this license, whether expressly, by
// implication, estoppel or otherwise.
//
// DISCLAIMER
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
//

/*
 * pcieprobe: bring up Tegra194 PCIe controller C5 (the NVMe slot) from Redox
 * userspace, in stages, and report what the hardware says. Staged so each step
 * can be checked before the next. Controller registers and BPMP only: nothing
 * below the root port is configured and the NVMe is never accessed.
 *
 *   pcieprobe 1   BPMP: power gate, core clock, APB reset, UPHY enable; read APPL
 *   pcieprobe 2   P2U PHYs, APPL setup, core reset release; read the DBI id
 *   pcieprobe 3   root-port (DBI) setup, PERST#/LTSSM, wait for the link
 *   pcieprobe 4   iATU outbound CFG0 window; read the config header of bus 1 dev 0 (reads only)
 *   pcieprobe 5   read the NVMe controller registers (CAP, VS, CC, CSTS) through BAR0 and the outbound memory window (reads only)
 *   pcieprobe off undo: PME turn-off, resets, clock, UPHY, power gate (as UEFI does at ExitBootServices)
 *
 * The register values and their order follow edk2-nvidia PcieControllerDxe.c
 * (InitializeController, PrepareHost) and TegraP2UDxe.c, for controller C5.
 */
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#define PG_PEX_C5   0x11
#define CLK_PEX_C5  0xe1
#define RST_APB     0x82
#define RST_CORE    0x81
#define CTRL_ID     5

#define APPL_BASE 0x141a0000UL
#define DBI_BASE  0x3a080000UL
#define APPL_SIZE 0x20000UL
#define DBI_SIZE  0x40000UL
static const unsigned long p2u[8] = { 0x3eb0000, 0x3ec0000, 0x3ed0000, 0x3ee0000, 0x3ef0000, 0x3f00000, 0x3f10000, 0x3f20000 };

#define APPL_PINMUX 0x0
#define APPL_CTRL 0x4
#define APPL_INTR_EN_L0_0 0x8
#define APPL_INTR_EN_L1_8_0 0x44
#define APPL_LINK_STATUS 0xcc
#define APPL_DEBUG 0xd0
#define APPL_DM_TYPE 0x100
#define APPL_CFG_BASE_ADDR 0x104
#define APPL_CFG_IATU_DMA_BASE_ADDR 0x108
#define APPL_CFG_MISC 0x110
#define APPL_CFG_SLCG_OVERRIDE 0x114

static volatile uint8_t *appl, *dbi;
static int bpmp_fail;

static volatile void *map(unsigned long phys, unsigned long size)
{
	int fd = open("/scheme/memory/physical@dev", O_RDWR | O_CLOEXEC);
	void *va;

	if (fd < 0) { perror("open physical@dev"); exit(1); }
	va = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)phys);
	close(fd);
	if (va == MAP_FAILED) { perror("mmap"); exit(1); }
	return va;
}
static uint32_t r32(volatile uint8_t *b, unsigned off) { return *(volatile uint32_t *)(b + off); }
static void w32(volatile uint8_t *b, unsigned off, uint32_t v) { *(volatile uint32_t *)(b + off) = v; }
static uint16_t r16(volatile uint8_t *b, unsigned off) { return *(volatile uint16_t *)(b + off); }
static void w16(volatile uint8_t *b, unsigned off, uint16_t v) { *(volatile uint16_t *)(b + off) = v; }
static uint8_t r8(volatile uint8_t *b, unsigned off) { return *(volatile uint8_t *)(b + off); }
static void w8(volatile uint8_t *b, unsigned off, uint8_t v) { *(volatile uint8_t *)(b + off) = v; }

/* bpmpd text interface: write a command to /scheme/bpmp/<path>, then read it back. */
static int bpmp(const char *path, const char *cmd, char *out, int outlen)
{
	char p[64];
	int fd, n = 0;

	snprintf(p, sizeof p, "/scheme/bpmp/%s", path);
	if (cmd) {
		fd = open(p, O_WRONLY);
		if (fd < 0 || write(fd, cmd, strlen(cmd)) < 0) {
			printf("  bpmp %s <- %s: FAILED\n", path, cmd);
			bpmp_fail++;
			if (fd >= 0) close(fd);
			return -1;
		}
		close(fd);
		printf("  bpmp %s <- %s: ok\n", path, cmd);
	}
	if (out) {
		fd = open(p, O_RDONLY);
		if (fd < 0) return -1;
		n = read(fd, out, outlen - 1);
		close(fd);
		if (n < 0) n = 0;
		out[n] = 0;
		while (n > 0 && out[n - 1] == '\n') out[--n] = 0;
	}
	return 0;
}
static void show(const char *path)
{
	char b[128];

	if (bpmp(path, NULL, b, sizeof b) == 0) printf("  bpmp %s = %s\n", path, b);
	else printf("  bpmp %s = (read failed)\n", path);
}
static void us(unsigned n) { struct timespec t = { n / 1000000, (n % 1000000) * 1000L }; nanosleep(&t, NULL); }

static void appl_dump(const char *tag)
{
	printf("  APPL %s: PINMUX %08x CTRL %08x LINK_STATUS %08x DEBUG %08x (LTSSM state %#x)\n", tag,
	    r32(appl, APPL_PINMUX), r32(appl, APPL_CTRL), r32(appl, APPL_LINK_STATUS), r32(appl, APPL_DEBUG),
	    (r32(appl, APPL_DEBUG) & 0x1f8) >> 3);
}

static void stage1(void)
{
	char b[128];

	printf("stage 1: BPMP power-on of C5 (ctrl %d)\n", CTRL_ID);
	show("pg/17"); show("clk/225");
	/* edk2 only sends this when PcdBPMPPCIeControllerEnable is set; the T194 BPMP lists controllers 0-4 (C5 may be rejected): not fatal. */
	{
		int f = bpmp_fail;

		if (bpmp("uphy/5", "on", NULL, 0) < 0) {
			bpmp_fail = f;
			printf("  (UPHY controller state rejected by the BPMP: continuing without it)\n");
		}
	}
	us(100000);	/* T_PVPERL as in UEFI */
	bpmp("pg/17", "on", NULL, 0);
	bpmp("clk/225", "enable", NULL, 0);
	bpmp("reset/130", "deassert", NULL, 0);	/* 0x82: apb */
	us(1000);
	show("pg/17"); show("clk/225");
	(void)b;
	if (bpmp_fail) {
		printf("  %d BPMP step(s) failed: not touching the controller registers (they could hang the SoC)\n", bpmp_fail);
		return;
	}
	appl = (volatile uint8_t *)map(APPL_BASE, APPL_SIZE);
	appl_dump("after APB reset deassert");
}

static void stage2(void)
{
	int i;
	uint32_t v;

	printf("stage 2: P2U, APPL, core reset, DBI id\n");
	appl = (volatile uint8_t *)map(APPL_BASE, APPL_SIZE);
	for (i = 0; i < 8; i++) {	/* TegraP2UInit, Tegra194 path */
		volatile uint8_t *p = (volatile uint8_t *)map(p2u[i], 0x1000);

		v = r32(p, 0xc0); v &= ~1u; v |= 2u; w32(p, 0xc0, v);		/* PERIODIC_EQ_CTRL_GEN3 */
		v = r32(p, 0xc4); v |= 2u; w32(p, 0xc4, v);			/* PERIODIC_EQ_CTRL_GEN4 */
		v = r32(p, 0xa4); v &= ~0xffffu; v |= 160; w32(p, 0xa4, v);	/* RX_DEBOUNCE_TIME */
		printf("  P2U%d %#lx: GEN3 %08x GEN4 %08x DEBOUNCE %08x\n", i, p2u[i], r32(p, 0xc0), r32(p, 0xc4), r32(p, 0xa4));
	}
	w32(appl, APPL_CFG_BASE_ADDR, DBI_BASE & 0xfffff000);
	w32(appl, APPL_DM_TYPE, 0x4);		/* root port */
	w32(appl, APPL_CFG_SLCG_OVERRIDE, 0);
	v = r32(appl, APPL_CTRL); w32(appl, APPL_CTRL, v | (1u << 6));			/* SYS_PRE_DET_STATE */
	v = r32(appl, APPL_CFG_MISC); v |= 3u << 10; w32(appl, APPL_CFG_MISC, v);	/* ARCACHE */
	v = r32(appl, APPL_PINMUX); v |= 1u << 2; v &= ~(1u << 3); w32(appl, APPL_PINMUX, v);	/* CLKREQ override */
	w32(appl, APPL_CFG_IATU_DMA_BASE_ADDR, 0x3a040000 & 0xfffc0000);
	v = r32(appl, APPL_INTR_EN_L0_0); v |= (1u << 8) | (1u << 30); w32(appl, APPL_INTR_EN_L0_0, v);
	v = r32(appl, APPL_INTR_EN_L1_8_0); v |= 1u << 11; w32(appl, APPL_INTR_EN_L1_8_0, v);
	appl_dump("after APPL setup");
	bpmp("reset/129", "deassert", NULL, 0);	/* 0x81: core */
	us(1000);
	dbi = (volatile uint8_t *)map(DBI_BASE, DBI_SIZE);
	v = r32(dbi, 0);
	printf("  DBI id %08x (vendor %04x device %04x)\n", v, v & 0xffff, v >> 16);
	printf("  DBI class/rev %08x, header/bist %08x, cap ptr %02x, LNKCAP %08x, LNKCTL/STA %08x\n", r32(dbi, 8),
	    r32(dbi, 0xc), r8(dbi, 0x34), r32(dbi, 0x7c), r32(dbi, 0x80));
	appl_dump("after core reset");
}

static unsigned find_ext_cap(unsigned cap)
{
	unsigned pos = 0x100, ttl = 480;
	uint32_t h = r32(dbi, pos);

	if (h == 0) return 0;
	while (ttl-- > 0) {
		if ((h & 0xffff) == cap) return pos;
		pos = (h >> 20) & 0xffc;
		if (pos < 0x100) break;
		h = r32(dbi, pos);
	}
	return 0;
}

static void stage3(void)
{
	uint32_t v;
	int i, up = 0;
	unsigned off;

	printf("stage 3: root port setup (PrepareHost), PERST#, LTSSM, link\n");
	appl = (volatile uint8_t *)map(APPL_BASE, APPL_SIZE);
	dbi = (volatile uint8_t *)map(DBI_BASE, DBI_SIZE);
	/* DBI_RO_WR_EN: needed to change the read-only link capability/class registers (cleared again at the end, as edk2 does). */
	w32(dbi, 0x8bc, r32(dbi, 0x8bc) | 1);
	w32(dbi, 0x1c, r32(dbi, 0x1c) & ~((1u << 0) | (1u << 8)));
	w32(dbi, 0x24, r32(dbi, 0x24) | 1u | (1u << 16));
	v = r32(dbi, 0x8d0); v &= ~(3u << 3); v |= 2u << 3; w32(dbi, 0x8d0, v);	/* CRS: 0xFFFF0001 */
	v = r32(dbi, 0x7c); v &= ~0x3f0; v |= 8u << 4; w32(dbi, 0x7c, v);	/* max link width 8 */
	/* Gen3/Gen4 EQ presets */
	off = find_ext_cap(0x26);
	for (i = 0; i < 8; i++) {
		uint16_t h = r16(dbi, 0x154 + i * 2);

		h &= ~0xfu; h |= 5; h &= ~0xf00u; h |= 5u << 8; w16(dbi, 0x154 + i * 2, h);
		if (off) { uint8_t c = r8(dbi, off + 0x20 + i); c &= ~0xfu; c |= 5; c &= ~0xf0u; c |= 5u << 4; w8(dbi, off + 0x20 + i, c); }
	}
	v = r32(dbi, 0x890); v &= ~(3u << 24); w32(dbi, 0x890, v);
	v = r32(dbi, 0x8a8); v &= ~0x00ffff00u; v |= 0x3ffu << 8; v &= ~0xfu; w32(dbi, 0x8a8, v);
	v = r32(dbi, 0x890); v &= ~(3u << 24); v |= 1u << 24; w32(dbi, 0x890, v);
	v = r32(dbi, 0x8a8); v &= ~0x00ffff00u; v &= ~0xfu; w32(dbi, 0x8a8, v);
	v = r32(dbi, 0x890); v &= ~(3u << 24); w32(dbi, 0x890, v);
	off = find_ext_cap(0x1e);	/* L1 PM substates: no CLKREQ dependency, so no L1.1/L1.2 */
	if (off) { v = r32(dbi, off + 4); v &= ~(0x8u | 0x4u); w32(dbi, off + 4, v); }
	v = r32(dbi, 0x7c); v &= ~0xfu; v |= 3; w32(dbi, 0x7c, v);		/* max link speed: Gen3 per the DT default (max-link-speed) */
	v = r32(dbi, 0xa0); v &= ~0xfu; v |= 3; w32(dbi, 0xa0, v);
	v = r32(dbi, 0x70c); v &= ~((0xffu << 8) | (0xffu << 16)); v |= (52u << 8) | (52u << 16); w32(dbi, 0x70c, v);	/* N_FTS */
	v = r32(dbi, 0x80c); v &= ~0xffu; w32(dbi, 0x80c, v);
	v = r32(dbi, 0x710); v &= ~(1u << 7); v |= 1u << 5; v &= ~0x3f0000u; v |= 0xfu << 16; w32(dbi, 0x710, v);
	v = r32(dbi, 0x80c); v &= ~0x1f00u; v |= 8u << 8; w32(dbi, 0x80c, v);
	w32(dbi, 0x10, 0); w32(dbi, 0x14, 0);
	v = r32(dbi, 0x3c); v &= 0xffff00ff; v |= 0x100; w32(dbi, 0x3c, v);
	v = r32(dbi, 0x18); v &= 0xff000000; v |= 0x00ff0100; w32(dbi, 0x18, v);	/* bus numbers: primary 0, secondary 1, subordinate ff */
	v = r32(dbi, 0x4); v &= 0xffff0000; v |= 0x7 | (1u << 8); w32(dbi, 0x4, v);	/* IO, MEM, bus master, SERR */
	w32(dbi, 0x8, (0x06u << 24) | (0x04u << 16) | (0u << 8) | 0xa1);	/* class PCI bridge / PCI-PCI */
	v = r32(dbi, 0x80c); v |= 1u << 17; w32(dbi, 0x80c, v);		/* direct speed change */
	w32(dbi, 0x8bc, r32(dbi, 0x8bc) & ~1u);
	bpmp("clk/225", "rate 500000000", NULL, 0);
	appl_dump("before PERST");
	v = r32(appl, APPL_PINMUX); v &= ~1u; w32(appl, APPL_PINMUX, v);	/* assert PEX_RST */
	us(1000);
	v = r32(appl, APPL_CTRL); v |= 1u << 7; w32(appl, APPL_CTRL, v);	/* LTSSM_EN */
	v = r32(appl, APPL_PINMUX); v |= 1u; w32(appl, APPL_PINMUX, v);		/* de-assert PEX_RST */
	us(200000);
	for (i = 0; i < 40 && !up; i++) {
		up = (r32(dbi, 0x80) >> 29) & 1;
		if (!up) us(50000);
	}
	appl_dump("after LTSSM enable");
	v = r32(dbi, 0x80);
	printf("  link %s: LNKCTL/STA %08x (speed gen%u, width x%u, DLL active %u)\n", up ? "UP" : "DOWN", v,
	    (v >> 16) & 0xf, (v >> 20) & 0x3f, (v >> 29) & 1);
}


#define CFG_BASE   0x3a000000UL
#define ATU_BASE   0x3a040000UL

static void atu_cfg(volatile uint8_t *atu, unsigned idx, uint32_t type, uint64_t cpu, uint64_t pci, uint64_t size)
{
	volatile uint8_t *r = atu + idx * 0x200;
	uint64_t max = cpu + size - 1;

	w32(r, 0x8, (uint32_t)cpu); w32(r, 0xc, (uint32_t)(cpu >> 32));
	w32(r, 0x10, (uint32_t)max); w32(r, 0x20, (uint32_t)(max >> 32));
	w32(r, 0x14, (uint32_t)pci); w32(r, 0x18, (uint32_t)(pci >> 32));
	w32(r, 0x0, type | (1u << 13));
	w32(r, 0x4, 1u << 31);
}

static void stage4(void)
{
	volatile uint8_t *atu, *cfg;
	uint32_t v, st;
	unsigned cap, n, i;

	printf("stage 4: iATU CFG0 window, config header of bus 1 dev 0 fn 0 (reads only)\n");
	dbi = (volatile uint8_t *)map(DBI_BASE, DBI_SIZE);
	appl = (volatile uint8_t *)map(APPL_BASE, APPL_SIZE);
	st = r32(dbi, 0x80);
	if (!((st >> 29) & 1)) { printf("  link is not up (LNKSTA %08x): not touching the window\n", st); return; }
	printf("  root port: bus numbers %08x (pri/sec/sub), LNKSTA %08x\n", r32(dbi, 0x18), st);
	atu = (volatile uint8_t *)map(ATU_BASE, 0x40000);
	cfg = (volatile uint8_t *)map(CFG_BASE, 0x40000);
	atu_cfg(atu, 0, 0x4 /* CFG0 */, CFG_BASE, (1u << 24) | (0u << 19) | (0u << 16), 0x40000);
	printf("  ATU0: base %08x%08x limit %08x%08x target %08x%08x cr1 %08x cr2 %08x\n", r32(atu, 0xc), r32(atu, 0x8), r32(atu, 0x20), r32(atu, 0x10),
	    r32(atu, 0x18), r32(atu, 0x14), r32(atu, 0x0), r32(atu, 0x4));
	v = r32(cfg, 0);
	printf("  id %08x (vendor %04x device %04x)\n", v, v & 0xffff, v >> 16);
	if (v == 0xffffffff || v == 0) { printf("  no device answered\n"); return; }
	printf("  cmd/status %08x, class/rev %08x (class %06x), header/lat/cache %08x\n", r32(cfg, 4), r32(cfg, 8), r32(cfg, 8) >> 8, r32(cfg, 0xc));
	for (i = 0; i < 6; i++) printf("  BAR%u raw %08x\n", i, r32(cfg, 0x10 + i * 4));
	printf("  subsys %08x, expansion ROM %08x, cap ptr %02x, int line/pin %08x\n", r32(cfg, 0x2c), r32(cfg, 0x30), r8(cfg, 0x34), r32(cfg, 0x3c));
	cap = r8(cfg, 0x34) & 0xfc;
	for (n = 0; cap && n < 24; n++) {
		uint32_t h = r32(cfg, cap);

		printf("  cap @%02x: id %02x next %02x%s\n", cap, h & 0xff, (h >> 8) & 0xff, (h & 0xff) == 0x10 ? " (PCIe)" : (h & 0xff) == 0x11 ? " (MSI-X)" : (h & 0xff) == 0x05 ? " (MSI)" : "");
		if ((h & 0xff) == 0x10) printf("    PCIe: LNKCAP %08x LNKCTL/STA %08x\n", r32(cfg, cap + 0xc), r32(cfg, cap + 0x10));
		cap = (h >> 8) & 0xfc;
	}
}

static void stage5(void)
{
	volatile uint8_t *atu, *cfg, *bar;
	uint32_t b0, b1, cmd;
	uint64_t pci, cpu;

	printf("stage 5: NVMe controller registers through BAR0 (reads only)\n");
	dbi = (volatile uint8_t *)map(DBI_BASE, DBI_SIZE);
	atu = (volatile uint8_t *)map(ATU_BASE, 0x40000);
	cfg = (volatile uint8_t *)map(CFG_BASE, 0x40000);
	atu_cfg(atu, 0, 0x4, CFG_BASE, (1u << 24), 0x40000);
	b0 = r32(cfg, 0x10); b1 = r32(cfg, 0x14); cmd = r32(cfg, 4);
	pci = ((uint64_t)b1 << 32) | (b0 & ~0xfu);
	cpu = pci + 0x1f00000000UL;
	printf("  endpoint cmd/status %08x, BAR0 %08x %08x -> PCI %#llx, CPU %#llx\n", cmd, b0, b1, (unsigned long long)pci, (unsigned long long)cpu);
	printf("  root port: bus %08x, mem window %08x, cmd %08x\n", r32(dbi, 0x18), r32(dbi, 0x20), r32(dbi, 4));
	printf("  ATU2: base %08x%08x limit %08x%08x target %08x%08x cr1 %08x cr2 %08x\n", r32(atu, 0x400 + 0xc), r32(atu, 0x400 + 0x8), r32(atu, 0x400 + 0x20), r32(atu, 0x400 + 0x10),
	    r32(atu, 0x400 + 0x18), r32(atu, 0x400 + 0x14), r32(atu, 0x400), r32(atu, 0x400 + 0x4));
	if (pci == 0) { printf("  BAR0 not assigned\n"); return; }
	bar = (volatile uint8_t *)map(cpu, 0x4000);
	printf("  CAP %08x%08x  VS %08x  CC %08x  CSTS %08x  AQA %08x\n", r32(bar, 4), r32(bar, 0), r32(bar, 8), r32(bar, 0x14), r32(bar, 0x1c), r32(bar, 0x24));
}

static void stage6(void)
{
	unsigned aer;

	printf("stage 6: root port error state (reads only)\n");
	appl = (volatile uint8_t *)map(APPL_BASE, APPL_SIZE);
	dbi = (volatile uint8_t *)map(DBI_BASE, DBI_SIZE);
	printf("  cmd/status %08x, bus %08x, io/secstatus %08x, mem %08x, bridge ctl/int %08x, LNKCTL/STA %08x, DEVCTL/STA %08x\n", r32(dbi, 4), r32(dbi, 0x18), r32(dbi, 0x1c), r32(dbi, 0x20),
	    r32(dbi, 0x3c), r32(dbi, 0x80), r32(dbi, 0x78));
	appl_dump("now");
	aer = find_ext_cap(0x1);
	if (aer) printf("  AER @%03x: uncorr status %08x mask %08x, corr status %08x, root status %08x\n", aer, r32(dbi, aer + 4), r32(dbi, aer + 8), r32(dbi, aer + 0x10), r32(dbi, aer + 0x30));
	else printf("  no AER capability\n");
	printf("  APPL INTR status L0 %08x, L1_8 %08x\n", r32(appl, 0xc), r32(appl, 0x4c));
}

static void off(void)
{
	uint32_t v;

	printf("off: power down C5 as UEFI does at ExitBootServices\n");
	appl = (volatile uint8_t *)map(APPL_BASE, APPL_SIZE);
	v = r32(appl, 0xe4); w32(appl, 0xe4, v | 1);	/* PME_Turn_Off */
	us(10000);
	bpmp("reset/129", "assert", NULL, 0);
	bpmp("reset/130", "assert", NULL, 0);
	bpmp("clk/225", "disable", NULL, 0);
	bpmp("uphy/5", "off", NULL, 0);
	bpmp("pg/17", "off", NULL, 0);
	show("pg/17"); show("clk/225");
}

int main(int argc, char **argv)
{
	const char *s = argc > 1 ? argv[1] : "";

	setvbuf(stdout, NULL, _IONBF, 0);
	if (!strcmp(s, "1")) stage1();
	else if (!strcmp(s, "2")) stage2();
	else if (!strcmp(s, "3")) stage3();
	else if (!strcmp(s, "4")) stage4();
	else if (!strcmp(s, "5")) stage5();
	else if (!strcmp(s, "6")) stage6();
	else if (!strcmp(s, "off")) off();
	else { fprintf(stderr, "usage: pcieprobe 1|2|3|4|5|6|off\n"); return 2; }
	return 0;
}
