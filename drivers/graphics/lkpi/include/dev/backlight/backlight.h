/* SPDX-License-Identifier: MIT */
/*
 * <dev/backlight/backlight.h>: FreeBSD's backlight(9) interface, used by
 * LinuxKPI's backlight_device_register. The backend exposes it to Redox.
 */
#ifndef _REDOX_DEV_BACKLIGHT_BACKLIGHT_H_
#define _REDOX_DEV_BACKLIGHT_BACKLIGHT_H_
#include <redox/base.h>
#include <redox/bus.h>

#define BACKLIGHTMAXLEVELS 100

struct backlight_props {
	uint32_t brightness;
	uint32_t nlevels;
	uint32_t levels[BACKLIGHTMAXLEVELS];
};

enum backlight_info_type {
	BACKLIGHT_TYPE_PANEL = 0,
	BACKLIGHT_TYPE_KEYBOARD,
};

#define BACKLIGHTMAXNAMELENGTH 64
struct backlight_info {
	char name[BACKLIGHTMAXNAMELENGTH];
	enum backlight_info_type type;
};

struct cdev *backlight_register(const char *name, device_t dev);
int backlight_destroy(struct cdev *dev);
#endif
