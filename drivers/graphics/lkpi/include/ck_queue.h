/* SPDX-License-Identifier: MIT */
/*
 * Concurrency Kit's CK_LIST subset (used by LinuxKPI's hashtable.h).
 * Same field names as ck_queue.h (cle_next, cle_prev, clh_first), which
 * hashtable.h touches directly. Writers are serialized by the caller;
 * pointer publication uses release stores and readers use acquire loads,
 * so lockless (RCU-style) readers never see a half-initialised element.
 */
#ifndef _REDOX_CK_QUEUE_H_
#define _REDOX_CK_QUEUE_H_

#ifndef NULL
#define NULL ((void *)0)
#endif

#define CK_LIST_HEAD(name, type)                                            \
struct name {                                                               \
	struct type *clh_first;                                             \
}
#define CK_LIST_HEAD_INITIALIZER(head)    { NULL }
#define CK_LIST_ENTRY(type)                                                 \
struct {                                                                    \
	struct type *cle_next;                                              \
	struct type **cle_prev;                                             \
}

#define CK_LIST_FIRST(head)        __atomic_load_n(&(head)->clh_first, __ATOMIC_ACQUIRE)
#define CK_LIST_EMPTY(head)        (CK_LIST_FIRST(head) == NULL)
#define CK_LIST_NEXT(elm, field)   __atomic_load_n(&(elm)->field.cle_next, __ATOMIC_ACQUIRE)
#define CK_LIST_INIT(head)         __atomic_store_n(&(head)->clh_first, NULL, __ATOMIC_RELEASE)

#define CK_LIST_FOREACH(var, head, field)                                   \
	for ((var) = CK_LIST_FIRST(head); (var); (var) = CK_LIST_NEXT(var, field))
#define CK_LIST_FOREACH_SAFE(var, head, field, tvar)                        \
	for ((var) = CK_LIST_FIRST(head);                                   \
	    (var) && ((tvar) = CK_LIST_NEXT(var, field), 1); (var) = (tvar))

#define CK_LIST_INSERT_HEAD(head, elm, field) do {                          \
	(elm)->field.cle_next = (head)->clh_first;                          \
	if ((elm)->field.cle_next != NULL)                                  \
		(head)->clh_first->field.cle_prev = &(elm)->field.cle_next; \
	(elm)->field.cle_prev = &(head)->clh_first;                         \
	__atomic_store_n(&(head)->clh_first, (elm), __ATOMIC_RELEASE);      \
} while (0)

/* Readers still traversing elm keep a valid cle_next. */
#define CK_LIST_REMOVE(elm, field) do {                                     \
	__atomic_store_n((elm)->field.cle_prev, (elm)->field.cle_next,      \
	    __ATOMIC_RELEASE);                                              \
	if ((elm)->field.cle_next != NULL)                                  \
		(elm)->field.cle_next->field.cle_prev = (elm)->field.cle_prev; \
} while (0)

#endif
