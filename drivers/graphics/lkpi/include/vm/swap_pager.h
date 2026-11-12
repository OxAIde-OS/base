/* SPDX-License-Identifier: MIT */
/* No swap on Redox: report none. */
#ifndef _REDOX_VM_SWAP_PAGER_H_
#define _REDOX_VM_SWAP_PAGER_H_

static inline void
swap_pager_status(int *total, int *used)
{
	*total = 0;
	*used = 0;
}

#endif
