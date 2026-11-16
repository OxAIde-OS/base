/*
 * MLAN host ("moal") glue for Redox: the callback table MLAN uses to reach
 * the OS. Register access and DMA memory are forwarded to the Rust driver
 * (src/mlan.rs); everything else is implemented here with libc.
 *
 * Polled design: no interrupts and no timer threads. The Rust main loop
 * calls redox_mlan_poll(), which runs expired timers, reads the PCIe
 * interrupt status (mlan_interrupt) and runs mlan_main_process.
 *
 * Written for this port; MLAN itself is NXP's BSD-3 code (../mlan).
 * Semantics follow NXP's mlan_decl.h and Fuchsia's nxpfmac glue (ISC).
 */

#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <sys/mman.h>

#include "mlan.h"
#include "mlan_join.h"
#include "mlan_util.h"
#include "mlan_fw.h"
#include "mlan_main.h"
#include "mlan_pcie.h"

/* mlan_main.h turns these into 4-argument macros for MLAN itself. */
#undef memset
#undef memcpy
#undef memmove
#undef memcmp

/* Implemented in Rust (src/mlan.rs). */
extern t_u32 rs_reg_read(void *ctx, t_u32 reg);
extern void rs_reg_write(void *ctx, t_u32 reg, t_u32 val);
extern void *rs_dma_alloc(void *ctx, t_u32 size, t_u64 *phys);
/* Returns 1 if `virt` was a DMA allocation (and frees it), else 0. */
extern int rs_dma_free(void *ctx, void *virt);
/* Returns 1 and the bus address if `virt` lies in DMA memory, else 0. */
extern int rs_dma_phys(void *ctx, const void *virt, t_u64 *phys);
extern void rs_log(const char *msg);
/* Received Ethernet frame (copied by Rust before returning). */
extern void rs_rx_frame(void *ctx, const t_u8 *data, t_u32 len);

static void *g_ctx;
static t_void *g_adapter;
/* 0 = init pending, 1 = done, -1 = failed */
static volatile int g_init_state;

/*
 * The configured SSID must never reach a log (MLAN prints it in several
 * messages, e.g. "SSID not found in scan list: ssid=..."). Every line goes
 * through redact() first, which replaces it with "<ssid>".
 */
static t_u8 g_ssid[MLAN_MAX_SSID_LENGTH];
static t_u32 g_ssid_len;

static void redact(char *buf, size_t size)
{
	size_t n = strlen(buf);

	if (g_ssid_len == 0)
		return;
	for (size_t i = 0; i + g_ssid_len <= n; i++) {
		if (memcmp(buf + i, g_ssid, g_ssid_len) != 0)
			continue;
		static const char tag[] = "<ssid>";
		size_t tl = sizeof(tag) - 1, rest = n - i - g_ssid_len;
		if (i + tl + rest + 1 > size)
			rest = size - 1 - i - tl;
		memmove(buf + i + tl, buf + i + g_ssid_len, rest);
		memcpy(buf + i, tag, tl);
		n = i + tl + rest;
		buf[n] = 0;
		i += tl - 1;
	}
}

static void logf_(const char *fmt, ...)
{
	char buf[512];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	redact(buf, sizeof(buf));
	rs_log(buf);
}

static t_u64 now_ms(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (t_u64)ts.tv_sec * 1000 + (t_u64)ts.tv_nsec / 1000000;
}

/* ---- timers (polled) ---- */

typedef struct redox_timer {
	void (*cb)(t_void *);
	t_void *arg;
	int active;
	int periodic;
	t_u32 period_ms;
	t_u64 deadline;
	struct redox_timer *next;
} redox_timer;

static redox_timer *g_timers;
static pthread_mutex_t g_timer_lock = PTHREAD_MUTEX_INITIALIZER;

static void run_timers(void)
{
	t_u64 now = now_ms();
	for (;;) {
		redox_timer *due = NULL;
		pthread_mutex_lock(&g_timer_lock);
		for (redox_timer *t = g_timers; t; t = t->next) {
			if (t->active && now >= t->deadline) {
				due = t;
				if (t->periodic)
					t->deadline = now + t->period_ms;
				else
					t->active = 0;
				break;
			}
		}
		pthread_mutex_unlock(&g_timer_lock);
		if (!due)
			return;
		due->cb(due->arg);
	}
}

static mlan_status moal_init_timer(t_void *pmoal, t_void **pptimer,
				   t_void (*callback)(t_void *), t_void *pctx)
{
	redox_timer *t = calloc(1, sizeof(*t));
	if (!t)
		return MLAN_STATUS_FAILURE;
	t->cb = callback;
	t->arg = pctx;
	pthread_mutex_lock(&g_timer_lock);
	t->next = g_timers;
	g_timers = t;
	pthread_mutex_unlock(&g_timer_lock);
	*pptimer = t;
	return MLAN_STATUS_SUCCESS;
}

static mlan_status moal_free_timer(t_void *pmoal, t_void *ptimer)
{
	pthread_mutex_lock(&g_timer_lock);
	for (redox_timer **pp = &g_timers; *pp; pp = &(*pp)->next) {
		if (*pp == ptimer) {
			*pp = (*pp)->next;
			break;
		}
	}
	pthread_mutex_unlock(&g_timer_lock);
	free(ptimer);
	return MLAN_STATUS_SUCCESS;
}

static mlan_status moal_start_timer(t_void *pmoal, t_void *ptimer,
				    t_u8 periodic, t_u32 msec)
{
	redox_timer *t = ptimer;
	pthread_mutex_lock(&g_timer_lock);
	t->periodic = periodic;
	t->period_ms = msec;
	t->deadline = now_ms() + msec;
	t->active = 1;
	pthread_mutex_unlock(&g_timer_lock);
	return MLAN_STATUS_SUCCESS;
}

static mlan_status moal_stop_timer(t_void *pmoal, t_void *ptimer)
{
	redox_timer *t = ptimer;
	pthread_mutex_lock(&g_timer_lock);
	t->active = 0;
	pthread_mutex_unlock(&g_timer_lock);
	return MLAN_STATUS_SUCCESS;
}

/* ---- locks ---- */

static mlan_status moal_init_lock(t_void *pmoal, t_void **pplock)
{
	pthread_mutex_t *m = malloc(sizeof(*m));
	if (!m)
		return MLAN_STATUS_FAILURE;
	pthread_mutex_init(m, NULL);
	*pplock = m;
	return MLAN_STATUS_SUCCESS;
}

static mlan_status moal_free_lock(t_void *pmoal, t_void *plock)
{
	if (plock) {
		pthread_mutex_destroy(plock);
		free(plock);
	}
	return MLAN_STATUS_SUCCESS;
}

static mlan_status moal_spin_lock(t_void *pmoal, t_void *plock)
{
	if (plock)
		pthread_mutex_lock(plock);
	return MLAN_STATUS_SUCCESS;
}

static mlan_status moal_spin_unlock(t_void *pmoal, t_void *plock)
{
	if (plock)
		pthread_mutex_unlock(plock);
	return MLAN_STATUS_SUCCESS;
}

/* ---- memory ---- */

/* MLAN's own (non-DMA) memory comes from mmap, far from address 0. The
 * relibc heap starts a few KB above 0, so a write through a NULL struct
 * pointer silently corrupted MLAN's adapter instead of faulting. */
#define MLAN_HDR 64
static void *mlan_alloc(t_u32 size)
{
	size_t len = size + MLAN_HDR;
	void *p = mmap(NULL, len, PROT_READ | PROT_WRITE,
		       MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
	if (p == MAP_FAILED)
		return NULL;
	*(size_t *)p = len;
	return (char *)p + MLAN_HDR;
}

static void mlan_free(void *ptr)
{
	if (!ptr)
		return;
	char *base = (char *)ptr - MLAN_HDR;
	munmap(base, *(size_t *)base);
}

static mlan_status moal_malloc(t_void *pmoal, t_u32 size, t_u32 flag,
			       t_u8 **ppbuf)
{
	if (flag & MLAN_MEM_DMA) {
		t_u64 pa;
		*ppbuf = rs_dma_alloc(g_ctx, size, &pa);
	} else {
		*ppbuf = mlan_alloc(size);
	}
	return *ppbuf ? MLAN_STATUS_SUCCESS : MLAN_STATUS_RESOURCE;
}

static mlan_status moal_mfree(t_void *pmoal, t_u8 *pbuf)
{
	if (pbuf && !rs_dma_free(g_ctx, pbuf))
		mlan_free(pbuf);
	return MLAN_STATUS_SUCCESS;
}

static mlan_status moal_vmalloc(t_void *pmoal, t_u32 size, t_u8 **ppbuf)
{
	*ppbuf = mlan_alloc(size);
	return *ppbuf ? MLAN_STATUS_SUCCESS : MLAN_STATUS_RESOURCE;
}

static mlan_status moal_vfree(t_void *pmoal, t_u8 *pbuf)
{
	mlan_free(pbuf);
	return MLAN_STATUS_SUCCESS;
}

static mlan_status moal_malloc_consistent(t_void *pmoal, t_u32 size,
					  t_u8 **ppbuf, t_u64 *pbuf_pa)
{
	*ppbuf = rs_dma_alloc(g_ctx, size, pbuf_pa);
	return *ppbuf ? MLAN_STATUS_SUCCESS : MLAN_STATUS_RESOURCE;
}

static mlan_status moal_mfree_consistent(t_void *pmoal, t_u32 size,
					 t_u8 *pbuf, t_u64 buf_pa)
{
	rs_dma_free(g_ctx, pbuf);
	return MLAN_STATUS_SUCCESS;
}

/* Every buffer MLAN hands to the card comes from DMA memory, so mapping
 * is a lookup; there is no IOMMU on the SP3. */
static mlan_status moal_map_memory(t_void *pmoal, t_u8 *pbuf, t_u64 *pbuf_pa,
				   t_u32 size, t_u32 flag)
{
	if (!rs_dma_phys(g_ctx, pbuf, pbuf_pa)) {
		logf_("moal_map_memory: %p is not DMA memory", pbuf);
		return MLAN_STATUS_FAILURE;
	}
	return MLAN_STATUS_SUCCESS;
}

static mlan_status moal_unmap_memory(t_void *pmoal, t_u8 *pbuf, t_u64 buf_pa,
				     t_u32 size, t_u32 flag)
{
	return MLAN_STATUS_SUCCESS;
}

/* mlan_buffer and its data in one DMA allocation. */
static mlan_status moal_alloc_mlan_buffer(t_void *pmoal, t_u32 size,
					  ppmlan_buffer pmbuf)
{
	t_u32 head = (sizeof(mlan_buffer) + DMA_ALIGNMENT - 1) &
		     ~(DMA_ALIGNMENT - 1);
	t_u64 pa;
	t_u8 *mem = rs_dma_alloc(g_ctx, head + size, &pa);
	if (!mem)
		return MLAN_STATUS_RESOURCE;
	mlan_buffer *b = (mlan_buffer *)mem;
	memset(b, 0, sizeof(*b));
	b->pbuf = mem + head;
	b->data_offset = 0;
	b->data_len = 0;
	*pmbuf = b;
	return MLAN_STATUS_SUCCESS;
}

static mlan_status moal_free_mlan_buffer(t_void *pmoal, pmlan_buffer pmbuf)
{
	if (pmbuf)
		rs_dma_free(g_ctx, pmbuf);
	return MLAN_STATUS_SUCCESS;
}

static t_void *moal_memset(t_void *pmoal, t_void *pmem, t_u8 byte, t_u32 num)
{
	return memset(pmem, byte, num);
}

static t_void *moal_memcpy(t_void *pmoal, t_void *pdest, const t_void *psrc,
			   t_u32 num)
{
	return memcpy(pdest, psrc, num);
}

static t_void *moal_memcpy_ext(t_void *pmoal, t_void *pdest,
			       const t_void *psrc, t_u32 num, t_u32 dest_size)
{
	return memcpy(pdest, psrc, num < dest_size ? num : dest_size);
}

static t_void *moal_memmove(t_void *pmoal, t_void *pdest, const t_void *psrc,
			    t_u32 num)
{
	return memmove(pdest, psrc, num);
}

static t_s32 moal_memcmp(t_void *pmoal, const t_void *a, const t_void *b,
			 t_u32 num)
{
	return memcmp(a, b, num);
}

/* ---- time ---- */

/* Busy-wait: timed kernel waits can fail to wake on Redox (xhcid notes). */
static t_void moal_udelay(t_void *pmoal, t_u32 usec)
{
	struct timespec a, b;
	clock_gettime(CLOCK_MONOTONIC, &a);
	for (;;) {
		clock_gettime(CLOCK_MONOTONIC, &b);
		long long d = (b.tv_sec - a.tv_sec) * 1000000LL +
			      (b.tv_nsec - a.tv_nsec) / 1000;
		if (d >= usec)
			return;
		sched_yield();
	}
}

static t_void moal_usleep_range(t_void *pmoal, t_u32 min_delay,
				t_u32 max_delay)
{
	moal_udelay(pmoal, min_delay);
}

static mlan_status moal_get_boot_ktime(t_void *pmoal, t_u64 *pnsec)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	*pnsec = (t_u64)ts.tv_sec * 1000000000ULL + ts.tv_nsec;
	return MLAN_STATUS_SUCCESS;
}

static mlan_status moal_get_system_time(t_void *pmoal, t_u32 *psec,
					t_u32 *pusec)
{
	struct timespec ts;
	clock_gettime(CLOCK_REALTIME, &ts);
	*psec = ts.tv_sec;
	*pusec = ts.tv_nsec / 1000;
	return MLAN_STATUS_SUCCESS;
}

static t_u64 moal_do_div(t_u64 num, t_u32 base)
{
	return base ? num / base : 0;
}

/* ---- registers / bus ---- */

static mlan_status moal_write_reg(t_void *pmoal, t_u32 reg, t_u32 data)
{
	rs_reg_write(g_ctx, reg, data);
	return MLAN_STATUS_SUCCESS;
}

static mlan_status moal_read_reg(t_void *pmoal, t_u32 reg, t_u32 *data)
{
	*data = rs_reg_read(g_ctx, reg);
	return MLAN_STATUS_SUCCESS;
}

static mlan_status moal_write_data_sync(t_void *pmoal, pmlan_buffer pmbuf,
					t_u32 port, t_u32 timeout)
{
	logf_("moal_write_data_sync called (unexpected on PCIe)");
	return MLAN_STATUS_FAILURE;
}

static mlan_status moal_read_data_sync(t_void *pmoal, pmlan_buffer pmbuf,
				       t_u32 port, t_u32 timeout)
{
	logf_("moal_read_data_sync called (unexpected on PCIe)");
	return MLAN_STATUS_FAILURE;
}

static mlan_status moal_get_fw_data(t_void *pmoal, t_u32 offset, t_u32 len,
				    t_u8 *pbuf)
{
	return MLAN_STATUS_FAILURE;
}

static mlan_status moal_get_vdll_data(t_void *pmoal, t_u32 len, t_u8 *pbuf)
{
	return MLAN_STATUS_FAILURE;
}

/* ---- completions and data path (milestone 2: log only) ---- */

static mlan_status moal_get_hw_spec_complete(t_void *pmoal,
					     mlan_status status,
					     pmlan_hw_info phw,
					     pmlan_bss_tbl ptbl)
{
	logf_("GET_HW_SPEC complete: status %d, fw_cap 0x%08x",
	      (int)status, phw ? phw->fw_cap : 0);
	return MLAN_STATUS_SUCCESS;
}

static mlan_status moal_init_fw_complete(t_void *pmoal, mlan_status status)
{
	logf_("firmware init complete: status %d", (int)status);
	g_init_state = (status == MLAN_STATUS_SUCCESS) ? 1 : -1;
	return MLAN_STATUS_SUCCESS;
}

static volatile int g_shutdown_done;

static mlan_status moal_shutdown_fw_complete(t_void *pmoal, mlan_status status)
{
	logf_("firmware shutdown complete: status %d", (int)status);
	g_shutdown_done = 1;
	return MLAN_STATUS_SUCCESS;
}

static volatile t_u32 g_tx_inflight;

static mlan_status moal_send_packet_complete(t_void *pmoal, pmlan_buffer pmbuf,
					     mlan_status status)
{
	/* Our TX buffers (flag set in redox_mlan_tx) go back to the arena. */
	if (status != MLAN_STATUS_SUCCESS)
		logf_("tx complete: status %d", (int)status);
	if (pmbuf && pmbuf->pdesc == (t_void *)&g_tx_inflight) {
		rs_dma_free(g_ctx, pmbuf);
		if (g_tx_inflight)
			g_tx_inflight--;
	}
	return MLAN_STATUS_SUCCESS;
}

static mlan_status moal_recv_complete(t_void *pmoal, pmlan_buffer pmbuf,
				      t_u32 port, mlan_status status)
{
	return MLAN_STATUS_SUCCESS;
}

static mlan_status moal_recv_packet(t_void *pmoal, pmlan_buffer pmbuf)
{
	rs_rx_frame(g_ctx, pmbuf->pbuf + pmbuf->data_offset, pmbuf->data_len);
	return MLAN_STATUS_SUCCESS;
}

/* 1 = associated (DRV_CONNECTED), 2 = keys done (FW_PORT_RELEASE),
 * -1 = disconnected */
static volatile int g_link_state;

/* Deferred work requested by MLAN events, run from redox_mlan_poll()
 * (never from inside the callback, to avoid re-entering MLAN). */
static volatile int g_rx_work, g_main_again;

static mlan_status moal_recv_event(t_void *pmoal, pmlan_event pmevent)
{
	switch (pmevent->event_id) {
	case MLAN_EVENT_ID_DRV_DEFER_RX_WORK:
	case MLAN_EVENT_ID_DRV_FLUSH_RX_WORK:
		g_rx_work = 1;
		return MLAN_STATUS_SUCCESS;
	case MLAN_EVENT_ID_DRV_DEFER_HANDLING:
		g_main_again = 1;
		return MLAN_STATUS_SUCCESS;
	case MLAN_EVENT_ID_DRV_SCAN_REPORT:
		return MLAN_STATUS_SUCCESS;
	case MLAN_EVENT_ID_DRV_CONNECTED:
		logf_("event: associated");
		g_link_state = 1;
		break;
	case MLAN_EVENT_ID_FW_PORT_RELEASE:
		logf_("event: port released (WPA keys installed)");
		g_link_state = 2;
		break;
	case MLAN_EVENT_ID_FW_DISCONNECTED:
	case MLAN_EVENT_ID_FW_ADHOC_LINK_LOST:
		logf_("event: disconnected");
		g_link_state = -1;
		break;
	default:
		logf_("event 0x%x on bss %u", pmevent->event_id,
		      pmevent->bss_index);
	}
	return MLAN_STATUS_SUCCESS;
}

static volatile int g_ioctl_done;
static volatile mlan_status g_ioctl_status;

static mlan_status moal_ioctl_complete(t_void *pmoal, pmlan_ioctl_req req,
				       mlan_status status)
{
	g_ioctl_status = status;
	g_ioctl_done = 1;
	return MLAN_STATUS_SUCCESS;
}

static t_void moal_print(t_void *pmoal, t_u32 level, char *fmt, ...)
{
	char buf[512];
	va_list ap;
	va_start(ap, fmt);
	int n = vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	while (n > 0 && n < (int)sizeof(buf) && buf[n - 1] == '\n')
		buf[--n] = 0;
	redact(buf, sizeof(buf));
	rs_log(buf);
}

static t_void moal_print_netintf(t_void *pmoal, t_u32 bss_index, t_u32 level)
{
}

static t_void moal_assert(t_void *pmoal, t_u32 cond)
{
	if (!cond)
		logf_("MLAN assertion failed");
}

static t_void moal_hist_data_add(t_void *pmoal, t_u32 bss_index, t_u16 rx_rate,
				 t_s8 snr, t_s8 nflr, t_u8 antenna)
{
}

static t_void moal_updata_peer_signal(t_void *pmoal, t_u32 bss_index,
				      t_u8 *peer_addr, t_s8 snr, t_s8 nflr)
{
}

/* Throughput accounting hooks: MLAN calls these unconditionally on the
 * data path (a NULL here crashed the driver at association). */
static void moal_tp_accounting(t_void *pmoal, t_void *buf, t_u32 drop_point)
{
}

static void moal_tp_accounting_rx_param(t_void *pmoal, unsigned int type,
					unsigned int rsvd1)
{
}

static void moal_amsdu_tp_accounting(t_void *pmoal, t_s32 delay,
				     t_s32 copy_delay)
{
}

/* ---- API for Rust ---- */

/* Register with MLAN, download the firmware (MLAN skips it if the
 * firmware already runs) and start firmware init. Returns the mlan_status
 * of mlan_init_fw (PENDING means: keep calling redox_mlan_poll). */
int redox_mlan_start(void *ctx, const t_u8 *fw, t_u32 fw_len)
{
	static mlan_device dev;
	mlan_status st;

	g_ctx = ctx;
	g_init_state = 0;
	memset(&dev, 0, sizeof(dev));
	dev.pmoal_handle = ctx;
	dev.card_type = CARD_TYPE_PCIE8897;
	dev.bss_attr[0].bss_type = MLAN_BSS_TYPE_STA;
	dev.bss_attr[0].frame_type = MLAN_DATA_FRAME_TYPE_ETH_II;
	dev.bss_attr[0].active = MTRUE;
	dev.bss_attr[0].bss_priority = 0;
	dev.bss_attr[0].bss_num = 0;
	dev.indication_gpio = 0xff;
	/* No independent-reset config: firmware 15.x rejects the command. */
	dev.indrstcfg = 0xffffffff;
	/* The 8897 is 2x2; with STREAM_2X2 clear MLAN sends 1x1 antenna
	 * commands and the firmware rejects them. NXP's default sets all. */
	dev.feature_control = FEATURE_CTRL_DEFAULT;
	/* MLAN ANDs the firmware capabilities with this mask. Left at 0 it
	 * hid everything: no firmware supplicant (PMK silently ignored ->
	 * 4-way handshake timeout), 2.4 GHz only, no 11n/11ac. */
	dev.dev_cap_mask = 0xffffffff;
	/* Polled driver, and the Surface needs auto deep sleep off (per the
	 * samjay22/MarvellW8897 Surface notes): keep the card awake. */
	dev.auto_ds = MLAN_INIT_PARA_DISABLED;
	dev.ps_mode = MLAN_INIT_PARA_DISABLED;
#ifdef DEBUG_LEVEL1
	dev.drvdbg = MMSG | MFATAL | MERROR | MCMND | MEVENT;
#endif

	mlan_callbacks *cb = &dev.callbacks;
	cb->moal_get_fw_data = moal_get_fw_data;
	cb->moal_get_vdll_data = moal_get_vdll_data;
	cb->moal_get_hw_spec_complete = moal_get_hw_spec_complete;
	cb->moal_init_fw_complete = moal_init_fw_complete;
	cb->moal_shutdown_fw_complete = moal_shutdown_fw_complete;
	cb->moal_send_packet_complete = moal_send_packet_complete;
	cb->moal_recv_complete = moal_recv_complete;
	cb->moal_recv_packet = moal_recv_packet;
	cb->moal_recv_event = moal_recv_event;
	cb->moal_ioctl_complete = moal_ioctl_complete;
	cb->moal_alloc_mlan_buffer = moal_alloc_mlan_buffer;
	cb->moal_free_mlan_buffer = moal_free_mlan_buffer;
	cb->moal_write_reg = moal_write_reg;
	cb->moal_read_reg = moal_read_reg;
	cb->moal_write_data_sync = moal_write_data_sync;
	cb->moal_read_data_sync = moal_read_data_sync;
	cb->moal_malloc = moal_malloc;
	cb->moal_mfree = moal_mfree;
	cb->moal_vmalloc = moal_vmalloc;
	cb->moal_vfree = moal_vfree;
	cb->moal_malloc_consistent = moal_malloc_consistent;
	cb->moal_mfree_consistent = moal_mfree_consistent;
	cb->moal_map_memory = moal_map_memory;
	cb->moal_unmap_memory = moal_unmap_memory;
	cb->moal_memset = moal_memset;
	cb->moal_memcpy = moal_memcpy;
	cb->moal_memcpy_ext = moal_memcpy_ext;
	cb->moal_memmove = moal_memmove;
	cb->moal_memcmp = moal_memcmp;
	cb->moal_udelay = moal_udelay;
	cb->moal_usleep_range = moal_usleep_range;
	cb->moal_get_boot_ktime = moal_get_boot_ktime;
	cb->moal_get_system_time = moal_get_system_time;
	cb->moal_init_timer = moal_init_timer;
	cb->moal_free_timer = moal_free_timer;
	cb->moal_start_timer = moal_start_timer;
	cb->moal_stop_timer = moal_stop_timer;
	cb->moal_init_lock = moal_init_lock;
	cb->moal_free_lock = moal_free_lock;
	cb->moal_spin_lock = moal_spin_lock;
	cb->moal_spin_unlock = moal_spin_unlock;
	cb->moal_print = moal_print;
	cb->moal_print_netintf = moal_print_netintf;
	cb->moal_assert = moal_assert;
	cb->moal_hist_data_add = moal_hist_data_add;
	cb->moal_updata_peer_signal = moal_updata_peer_signal;
	cb->moal_do_div = moal_do_div;
	cb->moal_tp_accounting = moal_tp_accounting;
	cb->moal_tp_accounting_rx_param = moal_tp_accounting_rx_param;
	cb->moal_amsdu_tp_accounting = moal_amsdu_tp_accounting;

	st = mlan_register(&dev, &g_adapter);
	if (st != MLAN_STATUS_SUCCESS) {
		logf_("mlan_register failed: %d", (int)st);
		return (int)st;
	}
	{
		t_u64 pa = 0;
		logf_("adapter at %p (%u bytes), in DMA arena: %d", g_adapter,
		      (unsigned)sizeof(mlan_adapter),
		      rs_dma_phys(ctx, g_adapter, &pa));
	}
	mlan_set_int_mode(g_adapter, PCIE_INT_MODE_LEGACY, 0);

	mlan_fw_image img;
	memset(&img, 0, sizeof(img));
	img.pfw_buf = (t_u8 *)fw;
	img.fw_len = fw_len;
	st = mlan_dnld_fw(g_adapter, &img);
	if (st != MLAN_STATUS_SUCCESS) {
		logf_("mlan_dnld_fw failed: %d", (int)st);
		return (int)st;
	}

	st = mlan_init_fw(g_adapter);
	if (st == MLAN_STATUS_SUCCESS)
		g_init_state = 1;
	else if (st != MLAN_STATUS_PENDING) {
		logf_("mlan_init_fw failed: %d", (int)st);
		g_init_state = -1;
	}
	return (int)st;
}

/* Debug: catch corruption of the adapter (seen during association). */
static void check_adapter(const char *where)
{
	mlan_adapter *a = (mlan_adapter *)g_adapter;
	static int reported;
	if (a && (!a->ops.process_int_status || a->hs_activated) && !reported) {
		reported = 1;
		t_u64 pa = 0;
		logf_("ADAPTER CORRUPT at %s: process_int_status=%p hs_activated=%d adapter=%p in_dma=%d size=%u",
		      where, (void *)a->ops.process_int_status,
		      (int)a->hs_activated, (void *)a,
		      rs_dma_phys(g_ctx, a, &pa), (unsigned)sizeof(*a));
	}
}

void redox_mlan_poll(void)
{
	if (!g_adapter)
		return;
	check_adapter("poll start");
	run_timers();
	check_adapter("after timers");
	mlan_interrupt(0, g_adapter);
	check_adapter("after mlan_interrupt");
	if (((mlan_adapter *)g_adapter)->ops.process_int_status == MNULL) {
		logf_("refusing mlan_main_process on a corrupt adapter");
		return;
	}
	mlan_main_process(g_adapter);
	check_adapter("after mlan_main_process");
	for (int i = 0; i < 8 && (g_rx_work || g_main_again); i++) {
		if (g_rx_work) {
			g_rx_work = 0;
			mlan_rx_process(g_adapter, MNULL);
		}
		if (g_main_again) {
			g_main_again = 0;
			mlan_main_process(g_adapter);
		}
	}
}

/* Issue an ioctl and poll until it completes. `req` must stay valid. */
static mlan_status do_ioctl(pmlan_ioctl_req req, t_u32 timeout_ms)
{
	g_ioctl_done = 0;
	mlan_status st = mlan_ioctl(g_adapter, req);
	if (st != MLAN_STATUS_PENDING)
		return st;
	t_u64 until = now_ms() + timeout_ms;
	while (!g_ioctl_done) {
		redox_mlan_poll();
		if (now_ms() > until) {
			logf_("ioctl 0x%x timed out", req->req_id);
			return MLAN_STATUS_FAILURE;
		}
		sched_yield();
	}
	return g_ioctl_status;
}

/* Full active scan, then log the scan table. Returns the number of BSSs
 * found, or -1. */
static int g_scan_quiet;

static int scan_quiet(void)
{
	extern int redox_mlan_scan(void);
	g_scan_quiet = 1;
	int n = redox_mlan_scan();
	g_scan_quiet = 0;
	return n;
}

int redox_mlan_scan(void)
{
	static mlan_ds_scan scan;
	static mlan_ioctl_req req;

	memset(&scan, 0, sizeof(scan));
	memset(&req, 0, sizeof(req));
	scan.sub_command = MLAN_OID_SCAN_NORMAL;
	scan.param.scan_req.scan_mode = MLAN_SCAN_MODE_ANY;
	scan.param.scan_req.scan_type = MLAN_SCAN_TYPE_ACTIVE;
	req.req_id = MLAN_IOCTL_SCAN;
	req.action = MLAN_ACT_SET;
	req.bss_index = 0;
	req.pbuf = (t_u8 *)&scan;
	req.buf_len = sizeof(scan);
	mlan_status st = do_ioctl(&req, 20000);
	if (st != MLAN_STATUS_SUCCESS) {
		logf_("scan failed: %d", (int)st);
		return -1;
	}

	memset(&scan, 0, sizeof(scan));
	memset(&req, 0, sizeof(req));
	scan.sub_command = MLAN_OID_SCAN_NORMAL;
	req.req_id = MLAN_IOCTL_SCAN;
	req.action = MLAN_ACT_GET;
	req.pbuf = (t_u8 *)&scan;
	req.buf_len = sizeof(scan);
	st = do_ioctl(&req, 5000);
	if (st != MLAN_STATUS_SUCCESS) {
		logf_("reading scan table failed: %d", (int)st);
		return -1;
	}
	BSSDescriptor_t *t = (BSSDescriptor_t *)scan.param.scan_resp.pscan_table;
	t_u32 n = scan.param.scan_resp.num_in_scan_table;
	/* No SSIDs in the log (neither ours nor the neighbours'). */
	for (t_u32 i = 0; i < n && !g_scan_quiet; i++) {
		t_u32 len = t[i].ssid.ssid_len > 32 ? 32 : t[i].ssid.ssid_len;
		int target = g_ssid_len != 0 && len == g_ssid_len &&
			     memcmp(t[i].ssid.ssid, g_ssid, len) == 0;
		t_u8 *m = t[i].mac_address;
		logf_("BSS %02x:%02x:%02x:%02x:%02x:%02x ch %3u rssi -%d %s%sssid len %u%s",
		      m[0], m[1], m[2], m[3], m[4], m[5], t[i].channel,
		      (int)t[i].rssi, t[i].prsn_ie ? "RSN " : "",
		      t[i].pwpa_ie ? "WPA " : "", len, target ? " (target)" : "");
	}
	return (int)n;
}

int redox_mlan_state(void)
{
	return g_init_state;
}

int redox_mlan_link_state(void)
{
	return g_link_state > 0 ? 1 : 0;
}

/* Firmware version and MAC address, valid after init. */
void redox_mlan_info(t_u32 *fw_release, t_u8 mac[6])
{
	mlan_adapter *a = (mlan_adapter *)g_adapter;
	*fw_release = a ? a->fw_release_number : 0;
	if (a)
		memcpy(mac, a->permanent_addr, 6);
	else
		memset(mac, 0, 6);
}

/* Keep only AKM 00-0f-ac:2 (PSK) in an RSN element, in place. MLAN picks
 * PSK-SHA256 whenever the AP offers it, which the 8897's firmware
 * supplicant (2016) cannot complete: WPA2/WPA3 transition APs then
 * deauthenticate with reason 15 (4-way handshake timeout). Returns 1 if
 * the element now offers plain PSK. */
static int rsn_force_psk(t_u8 *ie)
{
	t_u32 len = ie[1];
	t_u8 *d = ie + 2;
	if (len < 2 + 4 + 2)
		return 0;
	t_u32 off = 2 + 4; /* version, group cipher */
	t_u16 npair = d[off] | (d[off + 1] << 8);
	off += 2 + 4 * npair;
	if (off + 2 > len)
		return 0;
	t_u16 nakm = d[off] | (d[off + 1] << 8);
	t_u32 akm_off = off + 2;
	if (akm_off + 4 * nakm > len)
		return 0;
	int has_psk = 0;
	for (t_u16 i = 0; i < nakm; i++) {
		t_u8 *a = d + akm_off + 4 * i;
		if (a[0] == 0x00 && a[1] == 0x0f && a[2] == 0xac && a[3] == 2)
			has_psk = 1;
	}
	if (!has_psk)
		return 0;
	if (nakm == 1)
		return 1;
	t_u32 tail = akm_off + 4 * nakm;
	d[off] = 1;
	d[off + 1] = 0;
	d[akm_off + 0] = 0x00;
	d[akm_off + 1] = 0x0f;
	d[akm_off + 2] = 0xac;
	d[akm_off + 3] = 0x02;
	memmove(d + akm_off + 4, d + tail, len - tail);
	ie[1] = len - 4 * (nakm - 1);
	return 1;
}

static int scan_quiet(void);

/* Reduce the target BSSs' RSN elements to plain PSK (see rsn_force_psk). */
static void prepare_targets(const t_u8 *ssid, t_u32 ssid_len)
{
	mlan_adapter *a = (mlan_adapter *)g_adapter;
	int n = 0;
	for (t_u32 i = 0; i < a->num_in_scan_table; i++) {
		BSSDescriptor_t *b = &a->pscan_table[i];
		if (b->ssid.ssid_len != ssid_len ||
		    memcmp(b->ssid.ssid, ssid, ssid_len) || !b->prsn_ie)
			continue;
		if (rsn_force_psk((t_u8 *)b->prsn_ie))
			n++;
	}
	logf_("%d target BSSs offer WPA2-PSK", n);
}

/* Connect to a WPA2-PSK network with the firmware supplicant, using a
 * precomputed PMK (PBKDF2 of passphrase and SSID). Needs a scan first.
 * Returns 2 when the port is released, 1 if only associated, <= 0 on
 * failure. The SSID and PMK are never logged here. */
int redox_mlan_connect(const t_u8 *ssid, t_u32 ssid_len, const t_u8 pmk[32])
{
	static mlan_ds_sec_cfg sec;
	static mlan_ds_bss bss;
	static mlan_ioctl_req req;
	mlan_status st;

	if (ssid_len == 0 || ssid_len > MLAN_MAX_SSID_LENGTH)
		return -1;
	memcpy(g_ssid, ssid, ssid_len);	/* for redact() */
	g_ssid_len = ssid_len;
	g_link_state = 0;

	memset(&sec, 0, sizeof(sec));
	memset(&req, 0, sizeof(req));
	sec.sub_command = MLAN_OID_SEC_CFG_EWPA_ENABLED;
	sec.param.ewpa_enabled = MTRUE;
	req.req_id = MLAN_IOCTL_SEC_CFG;
	req.action = MLAN_ACT_SET;
	req.pbuf = (t_u8 *)&sec;
	req.buf_len = sizeof(sec);
	st = do_ioctl(&req, 5000);
	if (st != MLAN_STATUS_SUCCESS) {
		logf_("enabling embedded WPA failed: %d", (int)st);
		return -2;
	}

	memset(&sec, 0, sizeof(sec));
	memset(&req, 0, sizeof(req));
	sec.sub_command = MLAN_OID_SEC_CFG_PASSPHRASE;
	sec.param.passphrase.ssid.ssid_len = ssid_len;
	memcpy(sec.param.passphrase.ssid.ssid, ssid, ssid_len);
	sec.param.passphrase.psk_type = MLAN_PSK_PMK;
	memcpy(sec.param.passphrase.psk.pmk.pmk, pmk, 32);
	req.req_id = MLAN_IOCTL_SEC_CFG;
	req.action = MLAN_ACT_SET;
	req.pbuf = (t_u8 *)&sec;
	req.buf_len = sizeof(sec);
	st = do_ioctl(&req, 5000);
	memset(&sec, 0, sizeof(sec)); /* drop the PMK copy */
	if (st != MLAN_STATUS_SUCCESS) {
		logf_("setting PMK failed: %d", (int)st);
		return -3;
	}
	logf_("PMK handed to firmware supplicant");

	prepare_targets(ssid, ssid_len);
	if (0) {
		mlan_adapter *a = (mlan_adapter *)g_adapter;
		for (t_u32 i = 0; i < a->num_in_scan_table; i++) {
			BSSDescriptor_t *b = &a->pscan_table[i];
			if (b->ssid.ssid_len != ssid_len ||
			    memcmp(b->ssid.ssid, ssid, ssid_len))
				continue;
			if (!b->prsn_ie) {
				logf_("target BSS ch %u: no RSN IE", b->channel);
				continue;
			}
			t_u8 *ie = (t_u8 *)b->prsn_ie;
			if (!rsn_force_psk(ie))
				logf_("target BSS ch %u: no plain PSK AKM", b->channel);
			t_u32 len = ie[1];
			char hex[300];
			t_u32 n = 0;
			for (t_u32 j = 0; j < len + 2 && n + 3 < sizeof(hex); j++)
				n += snprintf(hex + n, sizeof(hex) - n, "%02x", ie[j]);
			logf_("target BSS ch %u rssi -%d RSN IE %s", b->channel,
			      (int)b->rssi, hex);
		}
	}

	/* Status 30 ("rejected temporarily"): the AP still holds a
	 * protected association from an earlier run and runs SA Query
	 * first; try again after a pause. */
	for (int attempt = 1;; attempt++) {
		memset(&bss, 0, sizeof(bss));
		memset(&req, 0, sizeof(req));
		bss.sub_command = MLAN_OID_BSS_START;
		bss.param.ssid_bssid.ssid.ssid_len = ssid_len;
		memcpy(bss.param.ssid_bssid.ssid.ssid, ssid, ssid_len);
		req.req_id = MLAN_IOCTL_BSS;
		req.action = MLAN_ACT_SET;
		req.pbuf = (t_u8 *)&bss;
		req.buf_len = sizeof(bss);
		st = do_ioctl(&req, 20000);
		if (st == MLAN_STATUS_SUCCESS)
			break;
		logf_("association attempt %d failed: %d (status code 0x%x)",
		      attempt, (int)st, req.status_code);
		if (attempt >= 4)
			return -4;
		t_u64 until = now_ms() + 3000;
		while (now_ms() < until) {
			redox_mlan_poll();
			sched_yield();
		}
		/* The failed attempt leaves MLAN without a usable scan entry
		 * (later attempts failed with INVALID_PARAMETER): rescan. */
		scan_quiet();
		prepare_targets(ssid, ssid_len);
	}
	logf_("association command complete");

	t_u64 until = now_ms() + 20000;
	while (g_link_state != 2 && g_link_state != -1 && now_ms() < until) {
		redox_mlan_poll();
		sched_yield();
	}
	return g_link_state;
}

/* Queue one Ethernet frame for transmission. Returns 0 on success. */
int redox_mlan_tx(const t_u8 *frame, t_u32 len)
{
	if (!g_adapter || len == 0 || len > 1514 + 4)
		return -1;
	if (g_tx_inflight > 64)
		return -2; /* back-pressure */
	t_u32 head = (sizeof(mlan_buffer) + DMA_ALIGNMENT - 1) &
		     ~(DMA_ALIGNMENT - 1);
	t_u64 pa;
	t_u8 *mem = rs_dma_alloc(g_ctx, head + MLAN_MIN_DATA_HEADER_LEN + len,
				 &pa);
	if (!mem)
		return -3;
	mlan_buffer *b = (mlan_buffer *)mem;
	memset(b, 0, sizeof(*b));
	b->pbuf = mem + head;
	b->data_offset = MLAN_MIN_DATA_HEADER_LEN;
	b->data_len = len;
	b->buf_type = MLAN_BUF_TYPE_DATA;
	b->bss_index = 0;
	b->pdesc = (t_void *)&g_tx_inflight; /* marks our buffers */
	memcpy(b->pbuf + b->data_offset, frame, len);
	g_tx_inflight++;
	mlan_status st = mlan_send_packet(g_adapter, b);
	/* Push it to the card now. */
	mlan_main_process(g_adapter);
	if (st == MLAN_STATUS_PENDING)
		return 0;
	/* Completed (or failed) synchronously: no completion callback. */
	rs_dma_free(g_ctx, b);
	g_tx_inflight--;
	return st == MLAN_STATUS_SUCCESS ? 0 : -4;
}

/* Leave the BSS (deauthenticate), so the AP does not keep a stale
 * protected association around. */
void redox_mlan_disconnect(void)
{
	static mlan_ds_bss bss;
	static mlan_ioctl_req req;
	if (!g_adapter)
		return;
	memset(&bss, 0, sizeof(bss));
	memset(&req, 0, sizeof(req));
	bss.sub_command = MLAN_OID_BSS_STOP;
	req.req_id = MLAN_IOCTL_BSS;
	req.action = MLAN_ACT_SET;
	req.pbuf = (t_u8 *)&bss;
	req.buf_len = sizeof(bss);
	mlan_status st = do_ioctl(&req, 5000);
	logf_("disconnect: %d", (int)st);
}

/* Debug: why queued TX frames do not go out. */
void redox_mlan_txdiag(void)
{
	mlan_adapter *a = (mlan_adapter *)g_adapter;
	if (!a)
		return;
	mlan_private *p = a->priv[0];
	{
		const mlan_pcie_card_reg *r = a->pcard_pcie->reg;
		logf_("txdiag: hw TXBD rdptr 0x%x wrptr 0x%x, sw rdptr 0x%x wrptr 0x%x pending %u",
		      rs_reg_read(g_ctx, r->reg_txbd_rdptr),
		      rs_reg_read(g_ctx, r->reg_txbd_wrptr),
		      a->pcard_pcie->txbd_rdptr, a->pcard_pcie->txbd_wrptr,
		      (unsigned)a->pcard_pcie->txbd_pending);
	}
	{
		mlan_pcie_data_buf *d =
			(mlan_pcie_data_buf *)a->pcard_pcie->txbd_ring[0];
		pmlan_buffer mb = a->pcard_pcie->tx_buf_list[0];
		if (d)
			logf_("txdiag: bd0 flags 0x%x offset %u frag_len %u len %u paddr 0x%llx",
			      d->flags, d->offset, d->frag_len, d->len,
			      (unsigned long long)d->paddr);
		if (mb) {
			t_u8 *p0 = mb->pbuf + mb->data_offset;
			t_u64 pa = 0;
			rs_dma_phys(g_ctx, p0, &pa);
			char hex[200];
			int n = 0;
			for (int i = 0; i < 40 && n < 190; i++)
				n += snprintf(hex + n, sizeof(hex) - n, "%02x", p0[i]);
			logf_("txdiag: buf0 pa 0x%llx data_len %u: %s",
			      (unsigned long long)pa, mb->data_len, hex);
		}
	}
	logf_("txdiag: data_sent=%d ps_state=%d tx_lock=%d bypass_empty=%d wmm_empty=%d media_connected=%d port_open=%d queued=%d inflight=%u",
	      (int)a->data_sent, (int)a->ps_state, (int)a->tx_lock_flag,
	      (int)wlan_bypass_tx_list_empty(a), (int)wlan_wmm_lists_empty(a),
	      p ? (int)p->media_connected : -1, p ? (int)p->port_open : -1,
	      p ? (int)p->wmm.tx_pkts_queued.value : -1, g_tx_inflight);
}

/* Shut the firmware down (FUNC_SHUTDOWN), so the next driver start gets a
 * fresh firmware download: a second driver instance on firmware left
 * running by the first could not transmit. */
void redox_mlan_shutdown(void)
{
	if (!g_adapter)
		return;
	g_shutdown_done = 0;
	mlan_status st = mlan_shutdown_fw(g_adapter);
	if (st == MLAN_STATUS_PENDING) {
		t_u64 until = now_ms() + 5000;
		while (!g_shutdown_done && now_ms() < until) {
			redox_mlan_poll();
			sched_yield();
		}
	}
	logf_("shutdown: %d, scratch3 now 0x%x", (int)st,
	      rs_reg_read(g_ctx, PCIE_SCRATCH_3_REG));
}
