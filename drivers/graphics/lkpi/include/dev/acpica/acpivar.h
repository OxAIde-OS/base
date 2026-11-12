/* SPDX-License-Identifier: MIT */
/*
 * <dev/acpica/acpivar.h>: the FreeBSD acpi(4) driver helpers LinuxKPI's
 * linux_acpi.c calls. On Redox acpid owns the namespace; the backend
 * implements these by asking acpid.
 */
#ifndef _REDOX_DEV_ACPICA_ACPIVAR_H_
#define _REDOX_DEV_ACPICA_ACPIVAR_H_
#include <redox/base.h>
#include <redox/bus.h>
#include <contrib/dev/acpica/include/acpi.h>

ACPI_STATUS acpi_GetInteger(ACPI_HANDLE handle, const char *path, UINT32 *number);
UINT64 acpi_DSMQuery(ACPI_HANDLE h, const uint8_t *uuid, int revision);
ACPI_STATUS acpi_EvaluateDSM(ACPI_HANDLE handle, const uint8_t *uuid, int revision,
    UINT64 function, ACPI_BUFFER *retbuf);
ACPI_STATUS acpi_EvaluateDSMTyped(ACPI_HANDLE handle, const uint8_t *uuid, int revision,
    UINT64 function, ACPI_OBJECT *package, ACPI_BUFFER *out_buf, ACPI_OBJECT_TYPE type);
device_t acpi_get_device(ACPI_HANDLE handle);
ACPI_HANDLE acpi_get_handle(device_t dev);

/* Sleep states (S0..S5) and the power/AC notify hooks. */
#define ACPI_STATE_S0 0
#define ACPI_STATE_S3 3
#define ACPI_STATE_S5 5
#define ACPI_NOTIFY_AC_STATE_CHANGE 0x80
#endif
