/* SPDX-License-Identifier: MIT */
/*
 * <linux/sync_file.h> for Redox: a file descriptor that carries one
 * dma_fence (explicit sync for atomic OUT_FENCE_PTR, syncobj import/export,
 * i915 execbuffer fences). Interface only; the Redox backend implements
 * the functions and the fd.
 */
#ifndef _REDOX_LINUX_SYNC_FILE_H_
#define _REDOX_LINUX_SYNC_FILE_H_

#include <linux/types.h>
#include <linux/wait.h>
#include <linux/fs.h>	/* struct file is LinuxKPI's linux_file (a macro) */
#include <linux/dma-fence.h>
#include <linux/dma-fence-array.h>

struct sync_file {
	struct file *file;
	char user_name[32];
	wait_queue_head_t wq;
	unsigned long flags;
	struct dma_fence *fence;
	struct dma_fence_cb cb;
};

#define POLL_ENABLED 0

struct sync_file *sync_file_create(struct dma_fence *fence);
struct dma_fence *sync_file_get_fence(int fd);
char *sync_file_get_name(struct sync_file *sync_file, char *buf, int len);

#endif
