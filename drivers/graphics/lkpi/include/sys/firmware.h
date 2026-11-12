/* SPDX-License-Identifier: MIT */
/*
 * firmware(9): named binary images. The Redox backend loads them from the
 * filesystem (e.g. /usr/lib/firmware/i915/*.bin) on first request.
 */
#ifndef _REDOX_SYS_FIRMWARE_H_
#define _REDOX_SYS_FIRMWARE_H_
#include <redox/base.h>

struct firmware {
	const char *name;
	const void *data;
	size_t datasize;
	unsigned int version;
};

#define FIRMWARE_UNLOAD 0x0001	/* firmware_put: drop the image too */
#define FIRMWARE_GET_NOWARN 0x0001	/* firmware_get_flags: no message if missing */

const struct firmware *firmware_get(const char *imagename);
const struct firmware *firmware_get_flags(const char *imagename, uint32_t flags);
void firmware_put(const struct firmware *fp, int flags);
#endif
