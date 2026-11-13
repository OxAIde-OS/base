/* drmtest: what libdrm (and so Mesa's loader) sees of i915d's render node.
 *   x86_64-unknown-redox-gcc -O2 -o drmtest drmtest.c -I$SYSROOT/usr/include/libdrm -ldrm
 */
#include <fcntl.h>
#include <stdio.h>
#include <sys/stat.h>
#include <unistd.h>
#include <xf86drm.h>

/* relibc has no sys/sysmacros.h; musl encoding, as relibc uses for st_rdev */
#define major(x) ((unsigned)((((x) >> 31 >> 1) & 0xfffff000) | (((x) >> 8) & 0x00000fff)))
#define minor(x) ((unsigned)((((x) >> 12) & 0xffffff00) | ((x) & 0x000000ff)))

static void show(const char *what, drmDevicePtr d) {
    printf("drmtest: %s: bus %d", what, d->bustype);
    for (int i = 0; i < DRM_NODE_MAX; i++)
        if (d->available_nodes & (1 << i)) printf(", node[%d] %s", i, d->nodes[i]);
    if (d->bustype == DRM_BUS_PCI)
        printf(", pci %04x:%02x:%02x.%d id %04x:%04x rev %02x", d->businfo.pci->domain, d->businfo.pci->bus,
               d->businfo.pci->dev, d->businfo.pci->func, d->deviceinfo.pci->vendor_id,
               d->deviceinfo.pci->device_id, d->deviceinfo.pci->revision_id);
    printf("\n");
}

int main(void) {
    struct stat st;
    if (stat("/dev/dri/renderD128", &st) == 0)
        printf("drmtest: stat: mode %o rdev %u:%u\n", st.st_mode, major(st.st_rdev), minor(st.st_rdev));
    else
        perror("drmtest: stat /dev/dri/renderD128");

    drmDevicePtr devs[8];
    int n = drmGetDevices2(0, devs, 8);
    printf("drmtest: drmGetDevices2: %d\n", n);
    for (int i = 0; i < n; i++) show("device", devs[i]);
    if (n > 0) drmFreeDevices(devs, n);

    int fd = open("/dev/dri/renderD128", O_RDWR);
    if (fd < 0) { perror("drmtest: open"); return 1; }
    printf("drmtest: node type %d, render name %s\n", drmGetNodeTypeFromFd(fd), drmGetRenderDeviceNameFromFd(fd));
    drmDevicePtr d;
    int r = drmGetDevice2(fd, DRM_DEVICE_GET_PCI_REVISION, &d);
    if (r == 0) { show("drmGetDevice2", d); drmFreeDevice(&d); }
    else printf("drmtest: drmGetDevice2 failed: %d\n", r);
    drmVersionPtr v = drmGetVersion(fd);
    if (v) { printf("drmtest: version %s %d.%d\n", v->name, v->version_major, v->version_minor); drmFreeVersion(v); }
    return 0;
}
