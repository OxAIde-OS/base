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
#include "nouveau_fence.h"
#include <linux/delay.h>
#include <drm/nouveau_drm.h>

static struct drm_gem_object *nvdrm_refs[8];
static int nvdrm_nrefs;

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

/* Clean+invalidate CPU cache lines: the CPU mappings are cached and it is not known that the GPU snoops them. */
static void nv_cflush(volatile void *p, unsigned long len) __attribute__((no_instrument_function));
static void
nv_cflush(volatile void *p, unsigned long len)
{
	unsigned long a = (unsigned long)p & ~63UL, e = (unsigned long)p + len;

	for (; a < e; a += 64)
		__asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
	__asm__ volatile("dsb sy" ::: "memory");
}

static int nvdrm_do_compute, nvdrm_exit_only, nvdrm_imad, nvdrm_hang, nvdrm_hold, nvdrm_badva, nvdrm_do_fence;
extern struct drm_file *drm_file_alloc(struct drm_minor *minor);

/* Pushbuf encoding (Volta): header = (1 << 29) | (count << 16) | (subch << 13) | (method >> 2). */
#define PUSH_HDR(subch, mthd, n) ((1u << 29) | ((n) << 16) | ((subch) << 13) | ((mthd) >> 2))

/* Set bits hi..lo (inclusive, may span dwords, at most 32 wide) of a QMD (MW() ranges of clc3c0qmd.h). */
static void
qmd_set(u32 *q, unsigned int hi, unsigned int lo, u64 v)
{
	unsigned int b;

	for (b = lo; b <= hi; b++) {
		u32 bit = (v >> (b - lo)) & 1;

		q[b / 32] = (q[b / 32] & ~(1u << (b % 32))) | (bit << (b % 32));
	}
}

static int
nvdrm_compute(struct drm_device *dev, struct drm_file *f, struct nouveau_channel *unused, int channel,
    volatile u32 *push, u64 va_push, volatile u32 *buf, u64 va_buf)
{
	struct drm_nouveau_gem_new gn;
	struct drm_nouveau_grobj_alloc go;
	struct drm_nouveau_vm_bind vb;
	struct drm_nouveau_vm_bind_op op[2];
	struct drm_nouveau_gem_new gl;
	struct drm_nouveau_exec ex;
	struct drm_nouveau_exec_push pu;
	struct drm_gem_object *gobj;
	const u64 va_cmp = 0x3000000;
	const u64 va_lmem = 0x10000000;
	const u64 lmem_total = 0x800000, lmem_per_sm = 0x100000;
	const u64 out_va = va_buf + 0x200;
	volatile u32 *out = buf + 0x200 / 4;
	volatile u32 *cmp;
	/* Volta SASS: MOV R2,lo; MOV R3,hi; MOV R5,0xcafe0001; STG.E.SYS [R2],R5; EXIT; BRA self. Stall 15 on each. */
	u64 code[] = {
		((u64)(u32)out_va << 32) | 0x00027802ULL, 0x000ffe0000000f00ULL,
		((u64)(u32)(out_va >> 32) << 32) | 0x00037802ULL, 0x000ffe0000000f00ULL,
		(0xcafe0001ULL << 32) | 0x00057802ULL, 0x000ffe0000000f00ULL,
		0x0000000502007386ULL, 0x000ffe000c10e900ULL,
		0x000000000000794dULL, 0x000fea0003800000ULL,
		0xfffffff000007947ULL, 0x000fc0000383ffffULL,
	};
	u32 qmd[64] = { 0 };
	u32 *p;
	int ret, k;

	memset(&gn, 0, sizeof(gn));
	gn.info.size = 0x1000;
	gn.info.domain = NOUVEAU_GEM_DOMAIN_GART | NOUVEAU_GEM_DOMAIN_COHERENT | NOUVEAU_GEM_DOMAIN_MAPPABLE;
	gn.align = 0x1000;
	ret = nouveau_gem_ioctl_new(dev, &gn, f);
	if (ret)
		return ret;
	gobj = drm_gem_object_lookup(f, gn.info.handle);
	nvdrm_refs[nvdrm_nrefs++] = gobj;
	ret = nouveau_bo_map(nouveau_gem_object(gobj));
	cmp = nvbo_kmap_obj_iovirtual(nouveau_gem_object(gobj));
	printf("nvdrm: compute BO handle %u cpu %p (map %d)\n", gn.info.handle, cmp, ret);

	memset(&gl, 0, sizeof(gl));
	gl.info.size = lmem_total;
	gl.info.domain = NOUVEAU_GEM_DOMAIN_GART;
	gl.align = 0x1000;
	ret = nouveau_gem_ioctl_new(dev, &gl, f);
	printf("nvdrm: local memory GEM_NEW = %d\n", ret);
	if (ret)
		return ret;
	memset(op, 0, sizeof(op));
	op[0].op = DRM_NOUVEAU_VM_BIND_OP_MAP;
	op[0].handle = gn.info.handle;
	op[0].addr = va_cmp;
	op[0].range = 0x1000;
	op[1].op = DRM_NOUVEAU_VM_BIND_OP_MAP;
	op[1].handle = gl.info.handle;
	op[1].addr = va_lmem;
	op[1].range = lmem_total;
	memset(&vb, 0, sizeof(vb));
	vb.op_count = 2;
	vb.op_ptr = (u64)(uintptr_t)op;
	ret = nouveau_uvmm_ioctl_vm_bind(dev, &vb, f);
	printf("nvdrm: compute VM_BIND = %d\n", ret);
	if (ret)
		return ret;

	memset(&go, 0, sizeof(go));
	go.channel = channel;
	go.handle = 0xe1;
	go.class = 0xc3c0;	/* VOLTA_COMPUTE_A */
	ret = nouveau_abi16_ioctl_grobj_alloc(dev, &go, f);
	printf("nvdrm: GROBJ_ALLOC compute = %d\n", ret);
	if (ret)
		return ret;

	if (nvdrm_imad) {	/* IMAD.MOV.U32 Rd, RZ, RZ, imm: what ptxas emits for an immediate load */
		code[0] = ((u64)(u32)out_va << 32) | 0xff027424ULL;
		code[1] = 0x000ffe00078e00ffULL;
		code[2] = ((u64)(u32)(out_va >> 32) << 32) | 0xff037424ULL;
		code[3] = 0x000ffe00078e00ffULL;
		code[4] = (0xcafe0001ULL << 32) | 0xff057424ULL;
		code[5] = 0x000ffe00078e00ffULL;
	}
	if (nvdrm_exit_only) {	/* skip the three MOVs and the STG: program = EXIT; BRA */
		code[0] = code[8];
		code[1] = code[9];
		code[2] = code[10];
		code[3] = code[11];
	}
	if (nvdrm_hang) {	/* BRA self: a CTA that never finishes */
		code[0] = code[10];
		code[1] = code[11];
	}
	for (k = 0; k < (int)(sizeof(code) / 4); k++)
		cmp[k] = ((u32 *)code)[k];
	/* QMD v2.2 at +0x100 (256 byte aligned): 1x1x1 grid of 1x1x1 threads, program at va_cmp. */
	qmd_set(qmd, 1023, 1016, 0x72);			/* SASS_VERSION */
	qmd_set(qmd, 134, 134, 1);			/* SM_GLOBAL_CACHING_ENABLE */
	qmd_set(qmd, 378, 378, 1);			/* API_VISIBLE_CALL_LIMIT: no check */
	qmd_set(qmd, 382, 382, 1);			/* SAMPLER_INDEX via header index */
	qmd_set(qmd, 415, 384, 1);			/* CTA_RASTER_WIDTH */
	qmd_set(qmd, 431, 416, 1);			/* HEIGHT */
	qmd_set(qmd, 463, 448, 1);			/* DEPTH */
	qmd_set(qmd, 561, 544, 0x100);			/* SHARED_MEMORY_SIZE */
	qmd_set(qmd, 568, 562, 3);			/* MIN_SM_CONFIG_SHARED_MEM_SIZE */
	qmd_set(qmd, 575, 569, 25);			/* MAX */
	qmd_set(qmd, 579, 576, 2);			/* QMD_VERSION */
	qmd_set(qmd, 583, 580, 2);			/* QMD_MAJOR_VERSION */
	qmd_set(qmd, 607, 592, 1);			/* CTA_THREAD_DIMENSION0 */
	qmd_set(qmd, 623, 608, 1);
	qmd_set(qmd, 639, 624, 1);
	qmd_set(qmd, 656, 648, 16);			/* REGISTER_COUNT_V */
	qmd_set(qmd, 663, 657, 3);			/* TARGET_SM_CONFIG_SHARED_MEM_SIZE */
	qmd_set(qmd, 959, 955, 1);			/* BARRIER_COUNT */
	qmd_set(qmd, 991, 984, 16);			/* REGISTER_COUNT */
	qmd_set(qmd, 1015, 992, 0x800);			/* SHADER_LOCAL_MEMORY_CRS_SIZE */
	qmd_set(qmd, 1567, 1536, (u32)va_cmp);		/* PROGRAM_ADDRESS_LOWER */
	qmd_set(qmd, 1584, 1568, va_cmp >> 32);		/* PROGRAM_ADDRESS_UPPER */
	for (k = 0; k < 64; k++)
		cmp[0x100 / 4 + k] = qmd[k];

	out[0] = 0;
	p = (u32 *)push + 0x200 / 4;
	k = 0;
	p[k++] = PUSH_HDR(1, 0x0000, 1);		/* SET_OBJECT */
	p[k++] = 0xc3c0;
	p[k++] = PUSH_HDR(1, 0x02a0, 2);		/* SHARED_MEMORY_WINDOW A,B */
	p[k++] = 0;
	p[k++] = 0xfe000000;
	p[k++] = PUSH_HDR(1, 0x07b0, 2);		/* LOCAL_MEMORY_WINDOW A,B */
	p[k++] = 0;
	p[k++] = 0xff000000;
	p[k++] = PUSH_HDR(1, 0x0790, 2);		/* SET_SHADER_LOCAL_MEMORY A,B */
	p[k++] = (u32)(va_lmem >> 32);
	p[k++] = (u32)va_lmem;
	p[k++] = PUSH_HDR(1, 0x02e4, 3);		/* NON_THROTTLED A (size upper), B (size lower), C (max sm count) */
	p[k++] = (u32)(lmem_per_sm >> 32);
	p[k++] = (u32)lmem_per_sm;
	p[k++] = 0xff;
	p[k++] = PUSH_HDR(1, 0x021c, 1);		/* INVALIDATE_SHADER_CACHES: instruction, data, constant */
	p[k++] = (1 << 0) | (1 << 4) | (1 << 12);
	p[k++] = PUSH_HDR(1, 0x02b4, 1);		/* SEND_PCAS_A */
	p[k++] = (u32)((va_cmp + 0x100) >> 8);
	p[k++] = PUSH_HDR(1, 0x02bc, 1);		/* SEND_SIGNALING_PCAS_B: invalidate + schedule */
	p[k++] = 3;
	nv_cflush(cmp, 0x1000);
	nv_cflush(push, 0x1000);
	nv_cflush(buf, 0x1000);
	pu.va = va_push + 0x200;
	pu.va_len = k * 4;
	pu.flags = 0;
	memset(&ex, 0, sizeof(ex));
	ex.channel = channel;
	ex.push_count = 1;
	ex.push_ptr = (u64)(uintptr_t)&pu;
	ret = nouveau_exec_ioctl_exec(dev, &ex, f);
	printf("nvdrm: compute EXEC = %d\n", ret);
	if (ret)
		return ret;
	if (nvdrm_hold) {
		printf("nvdrm: HOLDING with the job in flight (kill me)\n");
		for (;;)
			msleep(1000);
	}
	for (k = 0; k < 3000; k++) {
		nv_cflush(out, 64);
		if (out[0] != 0)
			break;
		usleep_range(1000, 2000);
	}
	printf("nvdrm: out[0..3] = %#x %#x %#x %#x\n", out[0], out[1], out[2], out[3]);
	printf("nvdrm: RESULT: compute dispatch %s (out = %#x after %d polls)\n",
	    out[0] == 0xcafe0001 ? "WORKS" : "FAILED", out[0], k);
	return out[0] != 0xcafe0001;
}

void nouveau_platform_device_destroy(struct drm_device *dev, struct nvkm_device **pdevice);
void nouveau_tegra_close_file(struct drm_file *file);
int lkpi_tegra_gpu_power_cycle(void);
extern int nouveau_tegra_register_node;
static struct drm_file *nvdrm_file;

struct nvdrm_rel { volatile u32 *word; volatile u64 t_rel; };
static int
nvdrm_release_thread(void *data)
{
	struct nvdrm_rel *r = data;

	msleep(100);
	r->word[0] = 1;
	nv_cflush(r->word, 64);
	r->t_rel = ktime_get_ns();
	return 0;
}

/* A channel blocked on a semaphore acquire, a fence queued behind it, the CPU releases after 100 ms. */
static int
nvdrm_fence_wait_test(struct drm_device *dev, struct drm_file *f, struct nouveau_channel *chan, int channel,
    volatile u32 *push, u64 va_push, volatile u32 *buf, u64 va_buf)
{
	static struct nvdrm_rel rel;
	struct drm_nouveau_exec ex;
	struct drm_nouveau_exec_push pu;
	struct nouveau_fence *fence = NULL;
	const u64 sem_va = va_buf + 0x300;
	u32 *p = (u32 *)push + 0x400 / 4;
	u64 t0, t1;
	int k = 0, r, mode;

	for (mode = 0; mode < 2; mode++) {
		buf[0x300 / 4] = 0;
		nv_cflush(buf, 0x1000);
		k = 0;
		p[k++] = PUSH_HDR(4, 0x5c, 4);		/* SEM_ADDR_LO, HI, PAYLOAD_LO, HI */
		p[k++] = (u32)sem_va;
		p[k++] = (u32)(sem_va >> 32);
		p[k++] = 1;
		p[k++] = 0;
		p[k++] = PUSH_HDR(4, 0x6c, 1);		/* SEM_EXECUTE: ACQUIRE (wait until memory == payload) */
		p[k++] = 0;
		nv_cflush(push, 0x1000);
		pu.va = va_push + 0x400;
		pu.va_len = k * 4;
		pu.flags = 0;
		memset(&ex, 0, sizeof(ex));
		ex.channel = channel;
		ex.push_count = 1;
		ex.push_ptr = (u64)(uintptr_t)&pu;
		r = nouveau_exec_ioctl_exec(dev, &ex, f);
		if (r) {
			printf("nvdrm: fencewait EXEC = %d\n", r);
			return r;
		}
		msleep(50);	/* EXEC runs through the scheduler thread: let the acquire reach the GPFIFO before the fence */
		r = nouveau_fence_new(&fence, chan);
		if (r) {
			printf("nvdrm: fencewait fence_new = %d\n", r);
			return r;
		}
		rel.word = buf + 0x300 / 4;
		rel.t_rel = 0;
		t0 = ktime_get_ns();
		kthread_run(nvdrm_release_thread, &rel, "nvdrm-rel");
		r = nouveau_fence_wait(fence, mode == 1, false);
		t1 = ktime_get_ns();
		nv_cflush(buf, 0x1000);
		printf("nvdrm: fencewait (%s) = %d, woke %llu us after start; CPU released at %llu us; sem word %u\n",
		    mode ? "lazy, interrupt" : "busy poll", r, (unsigned long long)((t1 - t0) / 1000),
		    (unsigned long long)(rel.t_rel ? (rel.t_rel - t0) / 1000 : 0), buf[0x300 / 4]);
		msleep(200);
		nouveau_fence_unref(&fence);
	}
	return 0;
}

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
	nvdrm_file = f;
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

	if (nvdrm_badva)
		vi.kernel_managed_addr = 0x100000000000ULL;	/* beyond the 40-bit VA: the GPFIFO base truncates, HOST faults */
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
		nvdrm_refs[nvdrm_nrefs++] = gobj[k];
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
	nv_cflush(push, 0x1000);
	nv_cflush(buf, 0x1000);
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
		nv_cflush(buf, 0x1000);
		if (buf[0x100 / 4 + 63] == 0xc0ffee00)
			break;
		usleep_range(1000, 2000);
	}
	nv_cflush(buf, 0x1000);
	bad = 0;
	for (k = 0; k < 64; k++)
		if (buf[k] != 0xc0ffee00 || buf[0x100 / 4 + k] != 0xc0ffee00)
			bad++;
	printf("nvdrm: RESULT: EXEC copy-engine memset+copy %s (%d of 64 words wrong, first %#x copy %#x)\\n",
	    bad == 0 ? "WORKS" : "FAILED", bad, buf[0], buf[0x100 / 4]);
	if (bad == 0 && nvdrm_do_fence) {
		struct nouveau_abi16 *a16w = nouveau_abi16_get(f);
		struct nouveau_abi16_chan *acw;

		if (a16w) {
			list_for_each_entry(acw, &a16w->channels, head) {
				nvdrm_fence_wait_test(dev, f, acw->chan, ca.channel, push, va_push, buf, va_buf);
				break;
			}
			nouveau_abi16_put(a16w, 0);
		}
	}
	if (bad == 0 && nvdrm_do_fence) {
		struct nouveau_abi16 *a16 = nouveau_abi16_get(f);
		struct nouveau_abi16_chan *ac;

		if (a16) {
			list_for_each_entry(ac, &a16->channels, head) {
				int mode;

				for (mode = 0; mode < 2; mode++) {
					struct nouveau_fence *fence = NULL;
					u64 t0 = ktime_get_ns(), t1;
					int r = nouveau_fence_new(&fence, ac->chan);

					if (r) {
						printf("nvdrm: fence_new = %d\n", r);
						break;
					}
					r = nouveau_fence_wait(fence, mode == 1, false);
					t1 = ktime_get_ns();
					printf("nvdrm: fence wait (%s) = %d after %llu us\n", mode ? "lazy, interrupt" : "busy poll", r,
					    (unsigned long long)((t1 - t0) / 1000));
					nouveau_fence_unref(&fence);
				}
				break;
			}
			nouveau_abi16_put(a16, 0);
		}
	}
	if (bad == 0 && nvdrm_do_compute)
		return nvdrm_compute(dev, f, NULL, ca.channel, push, va_push, buf, va_buf);
	return bad != 0;
}

int
main(int argc, char **argv)
{
	const struct nvkm_device_tegra_func *func;
	struct platform_device *pdev;
	struct nvkm_device *device = NULL;
	struct drm_device *dev;
	int ret = 0;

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
	if (!(argc > 2 && strstr(argv[2], "nopg") != NULL))
		printf("nvdrm: power cycle = %d\n", lkpi_tegra_gpu_power_cycle());
	if (argc > 2 && strstr(argv[2], "register") != NULL)
		nouveau_tegra_register_node = 1;
	printf("nvdrm: nouveau_platform_device_create (register_node %d)\n", nouveau_tegra_register_node);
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
	nvdrm_do_fence = argc > 2 && strstr(argv[2], "fence") != NULL;
	nvdrm_badva = argc > 2 && strstr(argv[2], "badva") != NULL;
	nvdrm_hang = argc > 2 && strstr(argv[2], "hang") != NULL;
	nvdrm_hold = argc > 2 && strstr(argv[2], "hold") != NULL;
	nvdrm_imad = argc > 2 && strstr(argv[2], "imad") != NULL;
	nvdrm_exit_only = argc > 2 && strstr(argv[2], "exitonly") != NULL;
	nvdrm_do_compute = argc > 2 && strstr(argv[2], "compute") != NULL;
	if (argc > 2 && strstr(argv[2], "ioctl") != NULL)
		ret = nvdrm_ioctls(dev);
	if (argc > 2 && strstr(argv[2], "noteardown") != NULL) {
		printf("nvdrm: exiting WITHOUT teardown (ret %d)\n", ret);
		return ret;
	}
	printf("nvdrm: teardown (ret %d)\n", ret);
	while (nvdrm_nrefs > 0)
		drm_gem_object_put(nvdrm_refs[--nvdrm_nrefs]);
	if (nvdrm_file)
		nouveau_tegra_close_file(nvdrm_file);
	printf("nvdrm: client closed\n");
	nouveau_platform_device_destroy(dev, &device);
	printf("nvdrm: device destroyed\n");
	return ret;
}
