/* SPDX-License-Identifier: MIT */
/*
 * <linux/ratelimit.h> for Redox. LinuxKPI's version has an empty
 * struct ratelimit_state; i915_perf reads its counters, so this one keeps
 * the Linux field names. Like LinuxKPI, nothing is actually rate limited
 * yet: __ratelimit() always allows, so `missed` stays 0.
 */
#ifndef _REDOX_LINUX_RATELIMIT_H_
#define _REDOX_LINUX_RATELIMIT_H_
#define _LINUXKPI_LINUX_RATELIMIT_H

#include <linux/kernel.h>

#define RATELIMIT_MSG_ON_RELEASE (1 << 0)
/* 5 s in jiffies; static initializers need a constant, LinuxKPI HZ is a variable (1000 on Redox). */
#define DEFAULT_RATELIMIT_INTERVAL (5 * 1000)
#define DEFAULT_RATELIMIT_BURST 10

struct ratelimit_state {
	int interval;
	int burst;
	int printed;
	int missed;
	unsigned long begin;
	unsigned long flags;
};

#define RATELIMIT_STATE_INIT(name, i, b) { .interval = (i), .burst = (b) }
#define DEFINE_RATELIMIT_STATE(name, i, b) \
	struct ratelimit_state name = RATELIMIT_STATE_INIT(name, i, b)

static inline void
ratelimit_state_init(struct ratelimit_state *rs, int interval, int burst)
{
	*rs = (struct ratelimit_state)RATELIMIT_STATE_INIT(*rs, interval, burst);
}

static inline void
ratelimit_set_flags(struct ratelimit_state *rs, unsigned long flags)
{
	rs->flags = flags;
}

#define __ratelimit(rs) ((void)(rs), 1)

#define WARN_RATELIMIT(condition, ...) ({		\
	bool __ret_warn_on = (condition);		\
	if (unlikely(__ret_warn_on))			\
		pr_warn_ratelimited(__VA_ARGS__);	\
	unlikely(__ret_warn_on);			\
})

#endif
