/* SPDX-License-Identifier: MIT */
/*
 * Operations of a file in the driver fd table (dma-buf, sync_file, syncobj).
 * Include after `#undef file`: this is FreeBSD's struct file, not
 * LinuxKPI's linux_file.
 */
#ifndef _LKPI_FILEOPS_H_
#define _LKPI_FILEOPS_H_

struct fileops {
	int (*fo_close)(struct file *fp, struct thread *td);
};

#endif
