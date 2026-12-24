/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * GR context + GPFIFO channel smoke test for nvkm on Xavier NX: drives nvkm through its ioctl
 * ABI (no nvif library is vendored), creates a VMM, a channel group, a Volta channel and a
 * compute object (which allocates the GR context), pushes a semaphore release and polls it.
 */
#include <linux/types.h>
#include <linux/slab.h>
#include <core/client.h>
#include <core/device.h>
#include <core/ioctl.h>
#include <subdev/vfn.h>
#include <nvif/ioctl.h>
#include <nvif/class.h>
#include <nvif/cl0080.h>
#include <nvif/if0008.h>
#include <nvif/if000a.h>
#include <nvif/if000c.h>
#include <nvif/if0020.h>
#include <nvif/if0021.h>

extern int lkpi_tegra_dma_trace;
extern unsigned long long lkpi_host_virt_to_phys(const void *);
static struct nvkm_client *cl;
static u64 next_id = 1;

/* Send one ioctl: header + body; the body is updated in place by nvkm. */
static int
nvc(u8 type, u64 object, void *body, u32 blen)
{
	static u8 buf[1024] __attribute__((aligned(8)));
	struct nvif_ioctl_v0 *h = (void *)buf;
	int ret;

	memset(buf, 0, sizeof(buf));
	h->version = 0;
	h->type = type;
	h->owner = NVIF_IOCTL_V0_OWNER_ANY;
	h->route = NVIF_IOCTL_V0_ROUTE_NVIF;
	h->token = 0;
	h->object = object;
	memcpy(h->data, body, blen);
	ret = nvkm_ioctl(cl, buf, sizeof(*h) + blen, NULL);
	memcpy(body, h->data, blen);
	return ret;
}

/* NEW child object: returns its id (>0) or a negative error. */
static s64
nvnew(u64 parent, s32 oclass, void *args, u32 alen)
{
	u8 b[256] __attribute__((aligned(8)));
	struct nvif_ioctl_new_v0 *n = (void *)b;
	u64 id = ++next_id;
	int ret;

	memset(b, 0, sizeof(b));
	n->version = 0;
	n->route = NVIF_IOCTL_V0_ROUTE_NVIF;
	n->token = 0;
	n->object = id;
	n->handle = (u32)id;
	n->oclass = oclass;
	if (alen)
		memcpy(n->data, args, alen);
	ret = nvc(NVIF_IOCTL_V0_NEW, parent, b, sizeof(*n) + alen);
	if (alen)
		memcpy(args, n->data, alen);
	if (ret) {
		printf("chan-test: NEW class %#x parent %llu -> %d\n", oclass, (unsigned long long)parent, ret);
		return ret;
	}
	return id;
}

static int
nvmthd(u64 object, u8 method, void *data, u32 dlen)
{
	u8 b[256] __attribute__((aligned(8)));
	struct nvif_ioctl_mthd_v0 *m = (void *)b;
	int ret;

	memset(b, 0, sizeof(b));
	m->version = 0;
	m->method = method;
	memcpy(m->data, data, dlen);
	ret = nvc(NVIF_IOCTL_V0_MTHD, object, b, sizeof(*m) + dlen);
	memcpy(data, m->data, dlen);
	return ret;
}

static void
cflush(void *p, unsigned long len)
{
	unsigned long a = (unsigned long)p & ~63UL, e = (unsigned long)p + len;

	for (; a < e; a += 64)
		__asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
	__asm__ volatile("dsb sy" ::: "memory");
}

struct buf { s64 id; void *cpu; u64 va; u64 size; };

static int
mem_new(u64 mmu, int type, u64 vmm, u64 size, struct buf *o)
{
	struct nvif_mem_v0 a = { .version = 0, .type = type, .page = 12, .size = size };
	struct { struct nvif_ioctl_map_v0 m; } map;
	struct nvif_vmm_get_v0 get = { .version = 0, .type = NVIF_VMM_GET_V0_ADDR, .page = 12, .size = size };
	struct { struct nvif_vmm_map_v0 m; } mp;
	int ret;

	o->id = nvnew(mmu, NVIF_CLASS_MEM_GF100, &a, sizeof(a));
	if (o->id < 0)
		return o->id;
	o->size = a.size;

	memset(&map, 0, sizeof(map));
	map.m.version = 0;
	map.m.type = NVIF_IOCTL_V0_MAP;
	ret = nvc(NVIF_IOCTL_V0_MAP, o->id, &map, sizeof(map));
	if (ret) {
		printf("chan-test: MAP mem -> %d\n", ret);
		return ret;
	}
	o->cpu = (void *)(unsigned long)map.m.handle;

	ret = nvmthd(vmm, NVIF_VMM_V0_GET, &get, sizeof(get));
	if (ret) {
		printf("chan-test: vmm GET -> %d\n", ret);
		return ret;
	}
	o->va = get.addr;
	memset(&mp, 0, sizeof(mp));
	mp.m.version = 0;
	mp.m.addr = o->va;
	mp.m.size = o->size;
	mp.m.memory = o->id;
	mp.m.offset = 0;
	ret = nvmthd(vmm, NVIF_VMM_V0_MAP, &mp, sizeof(mp));
	if (ret)
		printf("chan-test: vmm MAP -> %d\n", ret);
	return ret;
}

int
nvkm_chan_test(struct nvkm_device *device)
{
	struct nvif_mmu_v0 mmu_a = { .version = 0 };
	struct nvif_vmm_v0 vmm_a = { .version = 0, .type = NVIF_VMM_V0_TYPE_UNMANAGED, .addr = 0x1000, .size = 0 };
	struct { struct nvif_cgrp_v0 c; char name[8]; } cg = { .c = { .version = 0, .namelen = 8, .runlist = 0 } };
	struct { struct nvif_chan_v0 c; char name[8]; } ch;
	struct buf gpfifo, push, userd, sem, sem2;
	s64 dev, mmu, vmm, cgrp, chan, obj;
	int type = -1, ctype = -1, i, ret;
	volatile u32 *semp;
	u32 *p;

	ret = nvkm_client_new("probe", device->handle, NULL, NULL, NULL, &cl);
	if (ret) {
		printf("chan-test: nvkm_client_new = %d\n", ret);
		return ret;
	}
	if ((dev = nvnew(0, NV_DEVICE, NULL, 0)) < 0)
		return dev;
	printf("chan-test: device object ok\n");
	if ((mmu = nvnew(dev, NVIF_CLASS_MMU_GF100, &mmu_a, sizeof(mmu_a))) < 0)
		return mmu;
	printf("chan-test: mmu: %d heaps, %d types\n", mmu_a.heap_nr, mmu_a.type_nr);
	for (i = 0; i < mmu_a.type_nr; i++) {
		struct nvif_mmu_type_v0 t = { .version = 0, .index = i };

		if (nvmthd(mmu, NVIF_MMU_V0_TYPE, &t, sizeof(t)))
			continue;
		printf("chan-test: type %d heap %d vram %d host %d comp %d mappable %d coherent %d uncached %d\n",
		    i, t.heap, t.vram, t.host, t.comp, t.mappable, t.coherent, t.uncached);
		if (t.host && t.mappable && !t.comp && (type < 0 || (t.coherent && t.uncached)))
			type = i;
		if (t.host && t.mappable && !t.comp && t.coherent && !t.uncached)
			ctype = i;	/* cached coherent: the only kind nvkm accepts for USERD (kmap) */
	}
	if (type < 0) {
		printf("chan-test: no host mappable memory type\n");
		return -ENODEV;
	}
	printf("chan-test: using memory type %d\n", type);

	vmm = nvnew(mmu, NVIF_CLASS_VMM_GP100, &vmm_a, sizeof(vmm_a));
	if (vmm < 0)
		return vmm;
	printf("chan-test: vmm ok\n");
	lkpi_tegra_dma_trace = 1;
	if ((ret = mem_new(mmu, type, vmm, 0x1000, &gpfifo)) ||
	    (ret = mem_new(mmu, type, vmm, 0x1000, &push)) ||
	    (ret = mem_new(mmu, ctype, vmm, 0x1000, &userd)) ||
	    (ret = mem_new(mmu, type, vmm, 0x1000, &sem)) ||
	    (ret = mem_new(mmu, ctype, vmm, 0x1000, &sem2)))
		return ret;
	lkpi_tegra_dma_trace = 0;
	printf("chan-test: cpu phys: gpfifo %#llx push %#llx userd %#llx sem %#llx\n", lkpi_host_virt_to_phys(gpfifo.cpu), lkpi_host_virt_to_phys(push.cpu), lkpi_host_virt_to_phys(userd.cpu), lkpi_host_virt_to_phys(sem.cpu));
	printf("chan-test: memory ok (gpfifo va %#llx cpu %p, push va %#llx, sem va %#llx)\n",
	    (unsigned long long)gpfifo.va, gpfifo.cpu, (unsigned long long)push.va, (unsigned long long)sem.va);
	memset(gpfifo.cpu, 0, 0x1000);
	memset(push.cpu, 0, 0x1000);
	memset(userd.cpu, 0, 0x1000);
	memset(sem.cpu, 0, 0x1000);
	memset(sem2.cpu, 0, 0x1000);

	memcpy(cg.name, "cgrp", 5);
	cg.c.vmm = vmm;
	cgrp = nvnew(dev, KEPLER_CHANNEL_GROUP_A, &cg, sizeof(cg));
	if (cgrp < 0)
		return cgrp;
	printf("chan-test: cgrp ok (cgid %d)\n", cg.c.cgid);

	memset(&ch, 0, sizeof(ch));
	ch.c.version = 0;
	ch.c.namelen = 8;
	ch.c.runlist = 0;
	ch.c.runq = 0;
	ch.c.devm = 0xfff;
	ch.c.vmm = vmm;
	ch.c.offset = gpfifo.va;
	ch.c.length = 0x1000;
	ch.c.huserd = userd.id;
	ch.c.ouserd = 0;
	memcpy(ch.name, "chan", 5);
	chan = nvnew(cgrp, VOLTA_CHANNEL_GPFIFO_A, &ch, sizeof(ch));
	if (chan < 0)
		return chan;
	printf("chan-test: channel ok (chid %d token %u inst %#llx aper %d)\n", ch.c.chid, ch.c.token,
	    (unsigned long long)ch.c.inst, ch.c.aper);

	/* The compute object allocates the channel's GR context. */
	obj = nvnew(chan, VOLTA_COMPUTE_A, NULL, 0);
	if (obj < 0)
		return obj;
	printf("chan-test: VOLTA_COMPUTE_A object ok (GR context allocated)\n");

	/* Push: SET_OBJECT, then a 32-bit semaphore release via the host method SEM_*. */
	p = push.cpu;
	i = 0;
	p[i++] = (1 << 29) | (1 << 16) | (1 << 13) | (0x0000 >> 2);	/* SET_OBJECT */
	p[i++] = VOLTA_COMPUTE_A;
	p[i++] = (1 << 29) | (4 << 16) | (1 << 13) | (0x5c >> 2);	/* SEM_ADDR_LO .. SEM_PAYLOAD_HI */
	p[i++] = (u32)sem.va;
	p[i++] = (u32)(sem.va >> 32);
	p[i++] = 0x600d1dea;
	p[i++] = 0;
	p[i++] = (1 << 29) | (1 << 16) | (1 << 13) | (0x6c >> 2);	/* SEM_EXECUTE: release */
	p[i++] = 1 | (1u << 20);	/* RELEASE, release_wfi */
	p[i++] = (1 << 29) | (4 << 16) | (1 << 13) | (0x5c >> 2);	/* second release to the cached coherent page */
	p[i++] = (u32)sem2.va;
	p[i++] = (u32)(sem2.va >> 32);
	p[i++] = 0x600d1deb;
	p[i++] = 0;
	p[i++] = (1 << 29) | (1 << 16) | (1 << 13) | (0x6c >> 2);
	p[i++] = 1 | (1u << 20);
	((u64 *)gpfifo.cpu)[0] = ((u64)push.va & ~3ULL) | ((u64)i << 42);
	cflush(push.cpu, 0x1000);
	cflush(gpfifo.cpu, 0x1000);
	cflush(sem.cpu, 0x1000);
	cflush(sem2.cpu, 0x1000);
	((volatile u32 *)userd.cpu)[0x8c / 4] = 1;	/* GP_PUT */
	cflush(userd.cpu, 0x200);
	nvkm_wr32(device, device->vfn->addr.user + 0x90, ch.c.token);	/* doorbell */

	semp = (volatile u32 *)sem.cpu;
	for (i = 0; i < 2000; i++) {
		cflush(sem.cpu, 64);
		if (*semp == 0x600d1dea)
			break;
		usleep_range(1000, 2000);
	}
	cflush(userd.cpu, 0x200);
	cflush(sem2.cpu, 64);
	printf("chan-test: semaphore2 (cached coherent page) = %#x\n", *(volatile u32 *)sem2.cpu);
	{
		static const u32 pm[] = { 0x100, 0x104, 0x140, 0x144, 0x160, 0x164, 0x200 };
		unsigned int k;

		for (k = 0; k < sizeof(pm) / sizeof(pm[0]); k++)
			printf("chan-test: PMC[%#x] = %#x\n", pm[k], nvkm_rd32(device, pm[k]));
		for (k = 0; k < 0x180; k += 4) {
			u32 v = nvkm_rd32(device, 0x040000 + k);

			if (v)
				printf("chan-test: PBDMA0[%#x] = %#x\n", k, v);
		}
		printf("chan-test: PFIFO[0x2100] %#x [0x2140] %#x\n", nvkm_rd32(device, 0x2100), nvkm_rd32(device, 0x2140));
	}
	printf("chan-test: semaphore %#x after %d polls: %s\n", *semp, i,
	    *semp == 0x600d1dea ? "RELEASED" : "not released");
	printf("chan-test: GP_GET %u GP_PUT %u\n", ((volatile u32 *)userd.cpu)[0x88 / 4],
	    ((volatile u32 *)userd.cpu)[0x8c / 4]);
	/* Copy engine: memset 256 bytes with a pattern, copy them elsewhere, release a semaphore; verify on the CPU. */
	{
		struct buf ce;
		volatile u32 *c;
		u64 va, o2;
		int ceobj, bad = 0, k, ret2;

		if ((ret2 = mem_new(mmu, ctype, vmm, 0x1000, &ce)))
			return ret2;
		c = ce.cpu;
		for (k = 0; k < 0x1000 / 4; k++)
			c[k] = 0xdeadbeef;
		c[0x800 / 4] = 0;
		cflush(ce.cpu, 0x1000);
		ceobj = nvnew(chan, VOLTA_DMA_COPY_A, NULL, 0);
		if (ceobj < 0) {
			printf("chan-test: VOLTA_DMA_COPY_A object failed %d\n", ceobj);
			return ceobj;
		}
		printf("chan-test: VOLTA_DMA_COPY_A object ok\n");
		va = ce.va;
		o2 = va + 0x100;
		p = (u32 *)((u8 *)push.cpu + 0x200);
		i = 0;
		p[i++] = (1 << 29) | (1 << 16) | (4 << 13) | 0;
		p[i++] = VOLTA_DMA_COPY_A;
		p[i++] = (1 << 29) | (2 << 16) | (4 << 13) | (0x408 >> 2);
		p[i++] = (u32)(va >> 32);
		p[i++] = (u32)va;
		p[i++] = (1 << 29) | (3 << 16) | (4 << 13) | (0x700 >> 2);
		p[i++] = 0xc0ffee00;
		p[i++] = 0;
		p[i++] = 4 | (3 << 16);
		p[i++] = (1 << 29) | (2 << 16) | (4 << 13) | (0x418 >> 2);
		p[i++] = 64;
		p[i++] = 1;
		p[i++] = (1 << 29) | (1 << 16) | (4 << 13) | (0x300 >> 2);
		p[i++] = 2 | (1 << 2) | (1 << 7) | (1 << 8) | (1 << 10);
		p[i++] = (1 << 29) | (4 << 16) | (4 << 13) | (0x400 >> 2);
		p[i++] = (u32)(va >> 32);
		p[i++] = (u32)va;
		p[i++] = (u32)(o2 >> 32);
		p[i++] = (u32)o2;
		p[i++] = (1 << 29) | (1 << 16) | (4 << 13) | (0x418 >> 2);
		p[i++] = 256;
		p[i++] = (1 << 29) | (1 << 16) | (4 << 13) | (0x300 >> 2);
		p[i++] = 2 | (1 << 2) | (1 << 7) | (1 << 8);
		p[i++] = (1 << 29) | (3 << 16) | (4 << 13) | (0x240 >> 2);
		p[i++] = (u32)((va + 0x800) >> 32);
		p[i++] = (u32)(va + 0x800);
		p[i++] = 0xce5e1ea5;
		p[i++] = (1 << 29) | (1 << 16) | (4 << 13) | (0x300 >> 2);
		p[i++] = (1 << 2) | (1 << 3);
		((u64 *)gpfifo.cpu)[1] = ((u64)(push.va + 0x200) & ~3ULL) | ((u64)i << 42);
		cflush(push.cpu, 0x1000);
		cflush(gpfifo.cpu, 0x1000);
		((volatile u32 *)userd.cpu)[0x8c / 4] = 2;
		cflush(userd.cpu, 0x200);
		nvkm_wr32(device, device->vfn->addr.user + 0x90, ch.c.token);
		for (k = 0; k < 2000; k++) {
			cflush(ce.cpu, 0x1000);
			if (c[0x800 / 4] == 0xce5e1ea5)
				break;
			usleep_range(1000, 2000);
		}
		cflush(ce.cpu, 0x1000);
		printf("chan-test: CE semaphore %#x after %d polls\n", c[0x800 / 4], k);
		for (k = 0; k < 64; k++)
			if (c[k] != 0xc0ffee00)
				bad++;
		printf("chan-test: CE memset: %d of 64 words wrong (first %#x last %#x)\n", bad, c[0], c[63]);
		bad = 0;
		for (k = 0; k < 64; k++)
			if (c[0x100 / 4 + k] != 0xc0ffee00)
				bad++;
		printf("chan-test: CE copy: %d of 64 words wrong (first %#x last %#x); after the copy [0x200]=%#x (prefill, must stay)\n", bad,
		    c[0x100 / 4], c[0x100 / 4 + 63], c[0x200 / 4]);
		printf("chan-test: GP_GET %u GP_PUT %u\n", ((volatile u32 *)userd.cpu)[0x88 / 4], ((volatile u32 *)userd.cpu)[0x8c / 4]);
		printf("chan-test: RESULT: copy engine memset+copy %s\n",
		    (bad == 0 && c[0] == 0xc0ffee00 && c[0x800 / 4] == 0xce5e1ea5) ? "WORKS" : "FAILED");
	}
	printf("chan-test: RESULT: GPFIFO semaphore release %s (cached coherent page: %s, uncached NCOH page: %s)\n",
	    *(volatile u32 *)sem2.cpu == 0x600d1deb ? "WORKS" : "FAILED",
	    *(volatile u32 *)sem2.cpu == 0x600d1deb ? "seen" : "not seen", *semp == 0x600d1dea ? "seen" : "not seen");
	return *(volatile u32 *)sem2.cpu == 0x600d1deb ? 0 : -ETIMEDOUT;
}

/* Raise a real GPU interrupt (PTIMER alarm) with the polling thread off and see whether SPI 70 delivers it. */
extern int lkpi_tegra_irq_poll;
int
nvkm_irq_test(struct nvkm_device *device)
{
	u32 t0, i;

	extern void tegra_host_gic_dump(const char *);

	tegra_host_gic_dump("after init");
	lkpi_tegra_irq_poll = 0;
	printf("chan-test: irq test: PMC pending %#x, 0x180 %#x 0x184 %#x, timer INTR %#x EN %#x\n", nvkm_rd32(device, 0x100),
	    nvkm_rd32(device, 0x180), nvkm_rd32(device, 0x184), nvkm_rd32(device, 0x9100), nvkm_rd32(device, 0x9140));
	for (i = 0; i < 3; i++) {
		t0 = nvkm_rd32(device, 0x9400);
		nvkm_wr32(device, 0x9420, t0 + 5000000);	/* 5 ms from now */
		nvkm_wr32(device, 0x9140, 1);
		usleep_range(50000, 60000);
		printf("chan-test: irq test %u: PMC pending %#x timer INTR %#x EN %#x\n", i, nvkm_rd32(device, 0x100),
		    nvkm_rd32(device, 0x9100), nvkm_rd32(device, 0x9140));
	}
	tegra_host_gic_dump("end");
	return 0;
}
