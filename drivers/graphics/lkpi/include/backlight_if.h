/* SPDX-License-Identifier: MIT */
/*
 * backlight(9) kobj interface. FreeBSD generates this from backlight_if.m;
 * on Redox DEVMETHOD tables are matched by name, so only the argument
 * types are needed here. The backend calls the methods via
 * lkpi_kobj_find(dev, "backlight_update_status") and friends.
 */
#ifndef _REDOX_BACKLIGHT_IF_H_
#define _REDOX_BACKLIGHT_IF_H_
#include <redox/bus.h>
#include <dev/backlight/backlight.h>
typedef int backlight_update_status_t(device_t dev, struct backlight_props *props);
typedef int backlight_get_status_t(device_t dev, struct backlight_props *props);
typedef int backlight_get_info_t(device_t dev, struct backlight_info *info);
#endif
