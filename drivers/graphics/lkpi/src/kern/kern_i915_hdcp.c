// SPDX-License-Identifier: MIT
/*
 * HDCP through the GSC firmware (Meteor Lake and newer) is not built:
 * intel_hdcp_gsc*.c need a header that is only available under the GPL
 * (OxAIde-OS/base#68). These answer for the four functions intel_hdcp.c calls;
 * on older hardware that path is not used anyway.
 */
#include <linux/errno.h>
#include <linux/types.h>

struct intel_display;

bool intel_hdcp_gsc_cs_required(struct intel_display *display);
bool intel_hdcp_gsc_check_status(struct intel_display *display);
int intel_hdcp_gsc_init(struct intel_display *display);
void intel_hdcp_gsc_fini(struct intel_display *display);

bool
intel_hdcp_gsc_cs_required(struct intel_display *display)
{
	return (false);
}

bool
intel_hdcp_gsc_check_status(struct intel_display *display)
{
	return (false);
}

int
intel_hdcp_gsc_init(struct intel_display *display)
{
	return (-ENODEV);
}

void
intel_hdcp_gsc_fini(struct intel_display *display)
{
}
