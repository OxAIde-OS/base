/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Host side of the Tegra platform shim (built against relibc): Device-memory MMIO mappings and
 * the text interface of the bpmp scheme served by bpmpd (clk/<id>, reset/<id>, pg/<id>).
 */
#include <fcntl.h>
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
	return open(path, O_RDWR | O_CREAT | O_TRUNC | O_CLOEXEC, 0600);
}

int
tegra_host_irq_wait(int fd, unsigned long long *count)
{
	return read(fd, count, sizeof(*count)) == (ssize_t)sizeof(*count) ? 0 : -1;
}

void
tegra_host_irq_ack(int fd, unsigned long long count)
{
	(void)!write(fd, &count, sizeof(count));
}
