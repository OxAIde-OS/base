/* SPDX-License-Identifier: MIT */
/*
 * gtaskqueue(9): group task queues (per-CPU worker threads). LinuxKPI runs
 * tasklets on the "softirq" group. The backend can back each group with a
 * plain taskqueue thread.
 */
#ifndef _REDOX_SYS_GTASKQUEUE_H_
#define _REDOX_SYS_GTASKQUEUE_H_
#include <redox/kern.h>

#ifndef TASK_ENQUEUED
#define TASK_ENQUEUED 0x1
#define TASK_NOENQUEUE 0x2
#endif
typedef void gtask_fn_t(void *context);
struct gtask {
	STAILQ_ENTRY(gtask) ta_link;
	uint16_t ta_flags;
	u_short ta_priority;
	gtask_fn_t *ta_func;
	void *ta_context;
};
struct gtaskqueue;
struct resource;
struct taskqgroup;
struct grouptask {
	struct gtask gt_task;
	void *gt_taskqueue;
	LIST_ENTRY(grouptask) gt_list;
	void *gt_uniq;
	char gt_name[32];
	int16_t gt_irq;
	int16_t gt_cpu;
};

#define GTASK_INIT(gtask, flags, priority, func, context) do {	\
	(gtask)->ta_flags = (flags);				\
	(gtask)->ta_priority = (priority);			\
	(gtask)->ta_func = (func);				\
	(gtask)->ta_context = (context);			\
} while (0)
#define GROUPTASK_INIT(gtask, priority, func, context) \
	GTASK_INIT(&(gtask)->gt_task, 0, priority, func, context)
#define GROUPTASK_ENQUEUE(gtask) grouptaskqueue_enqueue((gtask)->gt_taskqueue, &(gtask)->gt_task)

int grouptaskqueue_enqueue(void *queue, struct gtask *task);
int taskqgroup_attach_cpu(struct taskqgroup *qgroup, struct grouptask *grptask, void *uniq,
    int cpu, device_t dev, struct resource *irq, const char *name);
void taskqgroup_detach(struct taskqgroup *qgroup, struct grouptask *gtask);
void taskqgroup_drain_all(struct taskqgroup *qgroup);
struct taskqgroup *taskqgroup_create(const char *name, int cnt, int stride);
void taskqgroup_destroy(struct taskqgroup *qgroup);

#define TASKQGROUP_DECLARE(name) extern struct taskqgroup *qgroup_##name
#define TASKQGROUP_DEFINE(name, cnt, stride) struct taskqgroup *qgroup_##name
TASKQGROUP_DECLARE(softirq);
#endif
