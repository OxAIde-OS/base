/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * nvdrm-probe: bring up the nouveau DRM layer in-process on the Xavier NX GPU (no render node yet) and call
 * its ioctl handlers directly: GETPARAM, GEM_NEW, VM_INIT, VM_BIND, CHANNEL_ALLOC, EXEC.
 * Usage: nvdrm-probe [nvkm-debug-string] [stage]
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <linux/platform_device.h>
#include <linux/gfp.h>
#include <asm/set_memory.h>
#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <core/device.h>
#include <core/tegra.h>
#include <redox/nouveau_compat.h>

#include "nouveau_drv.h"
#include "nouveau_abi16.h"
#include "nouveau_gem.h"
#include "nouveau_uvmm.h"
#include "nouveau_exec.h"
#include "nouveau_bo.h"
#include "nouveau_chan.h"
#include <linux/delay.h>
#include <drm/nouveau_drm.h>

extern int printf(const char *, ...);
extern int nouveau_noaccel;
void lkpi_init(void);
struct platform_device *lkpi_tegra_gpu_platform_device(const struct nvkm_device_tegra_func **func);
struct drm_device *nouveau_platform_device_create(const struct nvkm_device_tegra_func *func,
    struct platform_device *pdev, struct nvkm_device **pdevice);

/* Function tracing (NVFN=1 ./build-nvdrm.sh compiles the DRM layer with -finstrument-functions). */
int nvdrm_fn_trace;
void __cyg_profile_func_enter(void *fn, void *site) __attribute__((no_instrument_function));
void __cyg_profile_func_exit(void *fn, void *site) __attribute__((no_instrument_function));
void
__cyg_profile_func_enter(void *fn, void *site)
{
	if (nvdrm_fn_trace)
		printf("F: > %p\n", fn);
}
void
__cyg_profile_func_exit(void *fn, void *site)
{
	if (nvdrm_fn_trace)
		printf("F: < %p\n", fn);
}

extern struct drm_file *drm_file_alloc(struct drm_minor *minor);

/* Pushbuf encoding (Volta): header = (1 << 29) | (count << 16) | (subch << 13) | (method >> 2). */
#define PUSH_HDR(subch, mthd, n) ((1u << 29) | ((n) << 16) | ((subch) << 13) | ((mthd) >> 2))

static int
nvdrm_ioctls(struct drm_device *dev)
{
	struct drm_file *f;
	struct drm_nouveau_getparam gp = { .param = NOUVEAU_GETPARAM_CHIPSET_ID };
	struct drm_nouveau_vm_init vi = { .kernel_managed_addr = 0xff00000000ULL, .kernel_managed_size = 0x10000000ULL };
	struct drm_nouveau_channel_alloc ca;
	struct drm_nouveau_grobj_alloc go;
	struct drm_nouveau_gem_new gn[2];
	struct drm_nouveau_vm_bind vb;
	struct drm_nouveau_vm_bind_op ops[2];
	struct drm_nouveau_exec ex;
	struct drm_nouveau_exec_push pu;
	struct drm_gem_object *gobj[2];
	volatile u32 *buf, *push;
	const u64 va_push = 0x1000000, va_buf = 0x2000000;
	int ret, k, bad;
	u32 *p;

	f = drm_file_alloc(dev->render);
	if (IS_ERR_OR_NULL(f)) {
		printf("nvdrm: drm_file_alloc = %ld\\n", (long)PTR_ERR_OR_ZERO(f));
		return 1;
	}
	printf("nvdrm: drm_file ok, cli %p\\n", f->driver_priv);

	ret = nouveau_abi16_ioctl_getparam(dev, &gp, f);
	printf("nvdrm: GETPARAM chipset = %d value %#llx\\n", ret, (unsigned long long)gp.value);
	gp.param = NOUVEAU_GETPARAM_PTIMER_TIME;
	ret = nouveau_abi16_ioctl_getparam(dev, &gp, f);
	printf("nvdrm: GETPARAM ptimer = %d value %#llx\\n", ret, (unsigned long long)gp.value);

	ret = nouveau_uvmm_ioctl_vm_init(dev, &vi, f);
	printf("nvdrm: VM_INIT = %d\\n", ret);
	if (ret)
		return 1;

	memset(&ca, 0, sizeof(ca));
	ca.pushbuf_domains = NOUVEAU_GEM_DOMAIN_GART;
	ret = nouveau_abi16_ioctl_channel_alloc(dev, &ca, f);
	printf("nvdrm: CHANNEL_ALLOC = %d channel %d nr_subchan %u\\n", ret, ca.channel, ca.nr_subchan);
	if (ret)
		return 1;
	for (k = 0; k < (int)ca.nr_subchan && k < 8; k++)
		printf("nvdrm:   subchan %d handle %#x class %#x\\n", k, ca.subchan[k].handle, ca.subchan[k].grclass);

	{
		struct nouveau_abi16 *a16 = nouveau_abi16_get(f);
		struct nouveau_abi16_chan *ac;

		if (a16) {
			list_for_each_entry(ac, &a16->channels, head)
				printf("nvdrm: chan push.addr %#llx sema.addr %#llx gpfifo cur/max %u/%u\\n",
				    (unsigned long long)ac->chan->push.addr,
				    (unsigned long long)ac->chan->sema.vma->addr,
				    ac->chan->chan.gpfifo.cur, ac->chan->chan.gpfifo.max);
			nouveau_abi16_put(a16, 0);
		}
	}
	memset(&go, 0, sizeof(go));
	go.channel = ca.channel;
	go.handle = 0xe0;
	go.class = 0xc3b5;	/* VOLTA_DMA_COPY_A */
	ret = nouveau_abi16_ioctl_grobj_alloc(dev, &go, f);
	printf("nvdrm: GROBJ_ALLOC copy = %d\\n", ret);

	memset(gn, 0, sizeof(gn));
	for (k = 0; k < 2; k++) {
		gn[k].info.size = 0x1000;
		gn[k].info.domain = NOUVEAU_GEM_DOMAIN_GART | NOUVEAU_GEM_DOMAIN_COHERENT | NOUVEAU_GEM_DOMAIN_MAPPABLE;
		gn[k].align = 0x1000;
		ret = nouveau_gem_ioctl_new(dev, &gn[k], f);
		printf("nvdrm: GEM_NEW %d = %d handle %u map_handle %#llx\\n", k, ret, gn[k].info.handle,
		    (unsigned long long)gn[k].info.map_handle);
		if (ret)
			return 1;
		gobj[k] = drm_gem_object_lookup(f, gn[k].info.handle);
		if (!gobj[k]) {
			printf("nvdrm: lookup %d failed\\n", k);
			return 1;
		}
		ret = nouveau_bo_map(nouveau_gem_object(gobj[k]));
		printf("nvdrm: bo_map %d = %d\\n", k, ret);
	}
	push = nvbo_kmap_obj_iovirtual(nouveau_gem_object(gobj[0]));
	buf = nvbo_kmap_obj_iovirtual(nouveau_gem_object(gobj[1]));
	printf("nvdrm: cpu push %p buf %p\\n", push, buf);
	for (k = 0; k < 0x1000 / 4; k++)
		buf[k] = 0xdeadbeef;

	memset(ops, 0, sizeof(ops));
	ops[0].op = DRM_NOUVEAU_VM_BIND_OP_MAP;
	ops[0].handle = gn[0].info.handle;
	ops[0].addr = va_push;
	ops[0].range = 0x1000;
	ops[1].op = DRM_NOUVEAU_VM_BIND_OP_MAP;
	ops[1].handle = gn[1].info.handle;
	ops[1].addr = va_buf;
	ops[1].range = 0x1000;
	memset(&vb, 0, sizeof(vb));
	vb.op_count = 2;
	vb.op_ptr = (u64)(uintptr_t)ops;
	ret = nouveau_uvmm_ioctl_vm_bind(dev, &vb, f);
	printf("nvdrm: VM_BIND = %d\\n", ret);
	if (ret)
		return 1;

	/* Copy engine: memset 64 words at va_buf with a pattern, copy them to va_buf + 0x100. */
	p = (u32 *)push;
	k = 0;
	p[k++] = PUSH_HDR(4, 0, 1);
	p[k++] = 0xc3b5;
	p[k++] = PUSH_HDR(4, 0x408, 2);
	p[k++] = (u32)(va_buf >> 32);
	p[k++] = (u32)va_buf;
	p[k++] = PUSH_HDR(4, 0x700, 3);
	p[k++] = 0xc0ffee00;
	p[k++] = 0;
	p[k++] = 4 | (3 << 16);
	p[k++] = PUSH_HDR(4, 0x418, 2);
	p[k++] = 64;
	p[k++] = 1;
	p[k++] = PUSH_HDR(4, 0x300, 1);
	p[k++] = 2 | (1 << 2) | (1 << 7) | (1 << 8) | (1 << 10);
	p[k++] = PUSH_HDR(4, 0x400, 4);
	p[k++] = (u32)(va_buf >> 32);
	p[k++] = (u32)va_buf;
	p[k++] = (u32)((va_buf + 0x100) >> 32);
	p[k++] = (u32)(va_buf + 0x100);
	p[k++] = PUSH_HDR(4, 0x418, 1);
	p[k++] = 256;
	p[k++] = PUSH_HDR(4, 0x300, 1);
	p[k++] = 2 | (1 << 2) | (1 << 7) | (1 << 8);
	pu.va = va_push;
	pu.va_len = k * 4;
	pu.flags = 0;
	memset(&ex, 0, sizeof(ex));
	ex.channel = ca.channel;
	ex.push_count = 1;
	ex.push_ptr = (u64)(uintptr_t)&pu;
	ret = nouveau_exec_ioctl_exec(dev, &ex, f);
	printf("nvdrm: EXEC = %d\\n", ret);
	if (ret)
		return 1;
	for (k = 0; k < 2000; k++) {
		if (buf[0x100 / 4 + 63] == 0xc0ffee00)
			break;
		usleep_range(1000, 2000);
	}
	bad = 0;
	for (k = 0; k < 64; k++)
		if (buf[k] != 0xc0ffee00 || buf[0x100 / 4 + k] != 0xc0ffee00)
			bad++;
	printf("nvdrm: RESULT: EXEC copy-engine memset+copy %s (%d of 64 words wrong, first %#x copy %#x)\\n",
	    bad == 0 ? "WORKS" : "FAILED", bad, buf[0], buf[0x100 / 4]);
	return bad != 0;
}

int
main(int argc, char **argv)
{
	const struct nvkm_device_tegra_func *func;
	struct platform_device *pdev;
	struct nvkm_device *device = NULL;
	struct drm_device *dev;

	if (argc > 2 && strcmp(argv[2], "pages") == 0) {
		struct page *p;
		int r;

		lkpi_init();
		printf("nvdrm: alloc_page\n");
		p = alloc_page(GFP_KERNEL | __GFP_ZERO);
		printf("nvdrm: page %p\n", p);
		r = set_pages_array_uc(&p, 1);
		printf("nvdrm: set_pages_array_uc = %d\n", r);
		r = set_pages_array_wc(&p, 1);
		printf("nvdrm: set_pages_array_wc = %d\n", r);
		r = set_pages_array_wb(&p, 1);
		printf("nvdrm: set_pages_array_wb = %d\n", r);
		return 0;
	}
	printf("nvdrm: init\n");
	lkpi_init();
	pdev = lkpi_tegra_gpu_platform_device(&func);
	if (argc > 2 && strcmp(argv[2], "alloc") == 0) {
		static struct drm_driver drv = { .driver_features = DRIVER_GEM | DRIVER_RENDER, .name = "t", .desc = "t",
		    .major = 1 };
		struct drm_device *d;

		printf("nvdrm: bare drm_dev_alloc\n");
		d = drm_dev_alloc(&drv, &pdev->dev);
		printf("nvdrm: bare drm_dev_alloc = %p\n", d);
		return 0;
	}
	if (argc > 2 && strstr(argv[2], "noaccel") != NULL)
		nouveau_noaccel = 1;
	printf("nvdrm: nouveau_platform_device_create\n");
	dev = nouveau_platform_device_create(func, pdev, &device);
	if (IS_ERR(dev)) {
		printf("nvdrm: nouveau_platform_device_create = %ld\n", PTR_ERR(dev));
		return 1;
	}
	printf("nvdrm: drm device up (%p)\n", dev);
	if (argc > 2 && strstr(argv[2], "bo") != NULL) {
		struct nouveau_drm *drm = nouveau_drm(dev);
		struct nouveau_bo *bo = NULL;
		u32 domain = NOUVEAU_GEM_DOMAIN_GART | NOUVEAU_GEM_DOMAIN_COHERENT;
		int ret;

		extern int lkpi_tegra_dma_trace;

		lkpi_tegra_dma_trace = 1;
		nvdrm_fn_trace = 1;
		printf("nvdrm: nouveau_bo_new\n");
		ret = nouveau_bo_new(&drm->client, 4096, 0, domain, 0, 0, NULL, NULL, &bo);
		printf("nvdrm: nouveau_bo_new = %d\n", ret);
		if (ret == 0) {
			ret = nouveau_bo_pin(bo, domain, false);
			printf("nvdrm: nouveau_bo_pin = %d\n", ret);
			if (ret == 0) {
				ret = nouveau_bo_map(bo);
				printf("nvdrm: nouveau_bo_map = %d (kmap %p)\n", ret, nvbo_kmap_obj_iovirtual(bo));
			}
		}
	}
	if (argc > 2 && strstr(argv[2], "ioctl") != NULL)
		return nvdrm_ioctls(dev);
	return 0;
}
