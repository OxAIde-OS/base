/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Host side of the Tegra platform shim (built against relibc): Device-memory MMIO mappings and
 * the text interface of the bpmp scheme served by bpmpd (clk/<id>, reset/<id>, pg/<id>).
 */
#include <fcntl.h>
#include <poll.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

void *
tegra_host_mmio(unsigned long long phys, unsigned long long size)
{
	int fd = open("/scheme/memory/physical@dev", O_RDWR | O_CLOEXEC);
	void *va;

	if (fd < 0)
		return NULL;
	va = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)phys);
	close(fd);
	return va == MAP_FAILED ? NULL : va;
}

/* Write `cmd` (if not NULL) to /scheme/bpmp/<path>, then read the text back into out (if not NULL). */
int
tegra_host_bpmp(const char *path, const char *cmd, char *out, int outlen)
{
	char full[96];
	int fd, n = 0;

	snprintf(full, sizeof(full), "/scheme/bpmp/%s", path);
	fd = open(full, cmd ? O_WRONLY : O_RDONLY);
	if (fd < 0)
		return -1;
	if (cmd && write(fd, cmd, strlen(cmd)) < 0) {
		close(fd);
		return -2;
	}
	if (!cmd && out) {
		n = (int)read(fd, out, outlen - 1);
		out[n < 0 ? 0 : n] = 0;
	}
	close(fd);
	return n < 0 ? -3 : 0;
}

/* GIC phandle of the Xavier devicetree (hwd reports irq paths as /scheme/irq/phandle-1/<type>,<spi>,<flags>) */
int
tegra_host_irq_open(unsigned int spi)
{
	char path[96];
	const char *ph = getenv("TEGRA_GIC_PHANDLE");

	snprintf(path, sizeof(path), "/scheme/irq/phandle-%s/0,%u,4", ph ? ph : "1", spi);
	{
		int fd = open(path, O_RDWR | O_CREAT | O_TRUNC | O_CLOEXEC, 0600);
		unsigned long long zero = 0;

		/* The kernel unmasks the line when the current count is acknowledged (0 at open). */
		if (fd >= 0)
			(void)!write(fd, &zero, sizeof(zero));
		return fd;
	}
}

/*
 * The irq scheme's read() never blocks: it returns 0 bytes while the count equals the last
 * acknowledged one. Wait for an event with poll() and read again.
 */
int
tegra_host_irq_wait(int fd, unsigned long long *count)
{
	for (;;) {
		ssize_t r = read(fd, count, sizeof(*count));
		struct pollfd p = { .fd = fd, .events = POLLIN };

		if (r == (ssize_t)sizeof(*count))
			return 0;
		if (r < 0)
			return -1;
		(void)poll(&p, 1, 20);
	}
}

long
tegra_host_irq_ack(int fd, unsigned long long count)
{
	return (long)write(fd, &count, sizeof(count));
}

/*
 * Read-only dump of an ARM MMU-500 SMMU's global register space 0 (no writes): sCR0/1/2, the ID
 * registers, the fault status, and every SMR/S2CR entry that matches `sid` (the GPU's stream ID).
 */
static void
smmu_dump_one(unsigned long long base, unsigned int sid)
{
	volatile uint32_t *r = tegra_host_mmio(base, 0x1000);
	uint32_t idr0, n, i, cnt = 0;
	uint32_t type[4] = { 0, 0, 0, 0 };

	if (r == NULL) {
		printf("smmu %llx: map failed\n", base);
		return;
	}
	idr0 = r[0x20 / 4];
	n = idr0 & 0xff;
	printf("smmu %llx: sCR0 %08x sCR1 %08x sCR2 %08x sACR %08x\n", base, r[0], r[1], r[2], r[0x10 / 4]);
	printf("smmu %llx: sIDR0 %08x sIDR1 %08x sIDR2 %08x (NUMSMRG %u)\n", base, idr0, r[0x24 / 4], r[0x28 / 4], n);
	printf("smmu %llx: sGFSR %08x sGFSYNR0 %08x GBPA %08x\n", base, r[0x48 / 4], r[0x50 / 4], r[0x44 / 4]);
	for (i = 0; i < n && i < 128; i++) {
		uint32_t smr = r[(0x800 + 4 * i) / 4], s2cr = r[(0xc00 + 4 * i) / 4];

		type[(s2cr >> 16) & 3]++;
		if ((smr >> 31) && ((sid ^ (smr & 0x7fff)) & ~((smr >> 16) & 0x7fff)) == 0) {
			printf("smmu %llx: SMR[%u] %08x S2CR[%u] %08x  matches SID %u (S2CR type %u: 0 translate, 1 bypass, 2 fault)\n",
			    base, i, smr, i, s2cr, sid, (s2cr >> 16) & 3);
			cnt++;
		}
	}
	printf("smmu %llx: %u matching entries for SID %u; S2CR types over %u groups: translate %u bypass %u fault %u\n",
	    base, cnt, sid, n, type[0], type[1], type[2]);
	munmap((void *)r, 0x1000);
}

void
tegra_host_smmu_dump(unsigned int sid)
{
	smmu_dump_one(0x12000000ULL, sid);
	smmu_dump_one(0x11000000ULL, sid);
}

/* Read-only GIC-400 dump (distributor state of two SPIs, CPU interface of the calling CPU). */
int tegra_gic_cpu_if;	/* 0: distributor only, 1: also GICC */

void
tegra_host_gic_dump(const char *tag)
{
	volatile uint32_t *d = tegra_host_mmio(0x3881000ULL, 0x1000);
	volatile uint32_t *c = tegra_gic_cpu_if ? tegra_host_mmio(0x3882000ULL, 0x2000) : (volatile uint32_t *)d;
	static const unsigned int ids[2] = { 102, 226 };	/* SPI 70 (gpu), SPI 194 (eqos) */
	unsigned int k;

	if (d == NULL || c == NULL) {
		printf("gic: map failed\n");
		return;
	}
	printf("gic[%s]: GICD_CTLR %#x TYPER %#x\n", tag, d[0], d[4 / 4]);
	if (tegra_gic_cpu_if)
		printf("gic[%s]: GICC_CTLR %#x PMR %#x BPR %#x RPR %#x HPPIR %#x\n", tag, c[0], c[4 / 4], c[8 / 4], c[0x14 / 4], c[0x18 / 4]);
	for (k = 0; k < 2; k++) {
		unsigned int n = ids[k];
		uint32_t b = 1u << (n % 32), cfg = (d[(0xc00 + 4 * (n / 16)) / 4] >> (2 * (n % 16))) & 3;

		printf("gic[%s]: INTID %u: enabled %d pending %d active %d | target %#x prio %#x | ICFGR %u (%s)\n", tag, n,
		    !!(d[(0x100 + 4 * (n / 32)) / 4] & b), !!(d[(0x200 + 4 * (n / 32)) / 4] & b),
		    !!(d[(0x300 + 4 * (n / 32)) / 4] & b),
		    (d[(0x800 + (n & ~3u)) / 4] >> (8 * (n & 3))) & 0xff,
		    (d[(0x400 + (n & ~3u)) / 4] >> (8 * (n & 3))) & 0xff, cfg, cfg & 2 ? "edge" : "level");
	}
	munmap((void *)d, 0x1000);
	if (tegra_gic_cpu_if)
		munmap((void *)c, 0x2000);
}
