/*
 * The fake GPU (lkpi_fake.c): a KMS-only DRM driver on a fake PCI
 * function, for running the backend without hardware.
 *
 * Copyright (c) 2026 the Redox SP3 port authors. SPDX-License-Identifier: MIT
 */
#ifndef LKPI_FAKE_H
#define LKPI_FAKE_H

/* Add the fake function and attach the driver (dri/card0). 0 or -errno. */
int lkpi_fake_gpu_attach(void);
_Bool lkpi_fake_gpu_attached(void);
/* Live GEM objects of the fake driver (leak checks). */
extern int lkpi_fake_bo_count;

#endif
