/* SPDX-License-Identifier: MIT */
/* eventfd(2) kernel side as LinuxKPI expects it (struct eventfd, signal). */
#ifndef _REDOX_SYS_EVENTFD_H_
#define _REDOX_SYS_EVENTFD_H_

#include <redox/misc.h>

struct eventfd;
void eventfd_signal(struct eventfd *efd);

#endif
