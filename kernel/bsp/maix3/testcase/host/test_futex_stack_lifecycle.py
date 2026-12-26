#!/usr/bin/env python3
"""Host tests for LWP futex lifecycle cleanup and page-backed kernel thread stacks.

Compiles the unmodified production kernel sources under ASan/UBSan:
  - kernel/rt-thread/components/lwp/lwp_futex.c
  - kernel/rt-thread/components/lwp/lwp_avl.c
  - kernel/rt-thread/components/lwp/page.c
  - kernel/rt-thread/src/memheap.c
  - kernel/rt-thread/src/thread.c
  - kernel/rt-thread/src/idle.c
  - kernel/rt-thread/include/rtdef.h, rtservice.h, components/lwp/page.h, lwp_avl.h

Two binaries are built and run:
  1. futex_asan: uses libc malloc/free so AddressSanitizer directly catches any
     use-after-free, double-free, or out-of-bounds access on struct rt_futex,
     custom objects, AVL nodes, or freed struct rt_lwp across concurrent waits,
     wakes, timeouts, signal wakeups, EAGAIN/EINTR paths, ABA reuse, and fork.
  2. kernel_mem: links the real rt_memheap + buddy page allocator + thread.c +
     idle.c + lwp_futex.c to verify:
     - large power-of-2 stacks (>= 64 KB) use rt_pages_alloc/rt_pages_free,
     - small and non-power-of-2 stacks stay on rt_memheap,
     - fallback to rt_memheap when buddy pages are exhausted frees cleanly,
     - why the original bug caused thread creation failures (O1) even with
       >95% free heap (LIFO rt_memheap fragmentation by small leaked/persistent
       allocations inside freed 128 KB stack slots), and
     - 200 multi-thread camera-like laps with futex waits/wakes and persistent
       small memheap allocations succeed with zero leaks and zero failures.

Run with:
  python3 -B kernel/bsp/maix3/testcase/host/test_futex_stack_lifecycle.py
Pass --rtt-root <dir> to test against another rt-thread tree (e.g. pre-fix HEAD).
"""

import argparse
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

BSP = Path(__file__).resolve().parents[2]
DEFAULT_RTT = BSP.parents[1] / "rt-thread"

RTCONFIG_H = r"""
#pragma once
#include <errno.h>
#include <signal.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>
#include <time.h>

#define RTLIBC_H__
#define RT_NAME_MAX 20
#define RT_ALIGN_SIZE 64
#define RT_THREAD_PRIORITY_MAX 32
#define RT_TICK_PER_SECOND 1000
#define RT_USING_HEAP
#define RT_USING_MEMHEAP
#define RT_USING_MEMHEAP_AS_HEAP
#define RT_USING_SEMAPHORE
#define RT_USING_MUTEX
#define RT_USING_LWP
#define RT_USING_USERSPACE
#define LWP_TID_MAX_NR 128
#define ARCH_CPU_64BIT
#define ARCH_ADDRESS_WIDTH_BITS 64
#define ARCH_PAGE_SHIFT 12
#define ARCH_PAGE_SIZE 4096UL
#define PAGE_SIZE 4096UL
#define ARCH_PAGE_MASK (ARCH_PAGE_SIZE - 1UL)
#define IDLE_THREAD_STACK_SIZE 256
#define SYSTEM_THREAD_STACK_SIZE 256
"""

RTDEBUG_H = r"""
#pragma once
#include <assert.h>
#define RT_ASSERT(expr) assert(expr)
#define RT_DEBUG_LOG(type, message) do {} while (0)
#define RT_DEBUG_NOT_IN_INTERRUPT do {} while (0)
#define RT_DEBUG_IN_THREAD_CONTEXT do {} while (0)
"""

RTM_H = r"""
#pragma once
#define RTM_EXPORT(symbol)
"""

RTDBG_H = r"""
#pragma once
#define LOG_D(...) ((void)0)
#define LOG_I(...) ((void)0)
#define LOG_W(...) ((void)0)
#define LOG_E(...) ((void)0)
"""

MMU_H = r"""
#pragma once
"""

CLOCK_TIME_H = r"""
#pragma once
#include <time.h>
#define NANOSECOND_PER_SECOND 1000000000LL
"""

RTHW_H = r"""
#pragma once
#include <rtdef.h>
rt_base_t rt_hw_interrupt_disable(void);
void rt_hw_interrupt_enable(rt_base_t level);
rt_uint8_t *rt_hw_stack_init(void *tentry, void *parameter,
                             rt_uint8_t *stack_addr, void *texit);
"""

LWP_USER_MM_H = r"""
#pragma once
#include <stddef.h>
int lwp_user_accessable(void *addr, size_t size);
"""

LWP_H = r"""
#pragma once
#include <rthw.h>
#include <rtthread.h>
#include <lwp_avl.h>

#define FUTEX_WAIT         0
#define FUTEX_WAKE         1
#define FUTEX_REQUEUE      3
#define FUTEX_PRIVATE_FLAG 128

struct rt_lwp
{
    struct rt_mutex object_mutex;
    struct lwp_avl_struct *object_root;
    struct lwp_avl_struct *address_search_head;
};

int lwp_tid_get(void);
void lwp_tid_put(int tid);
rt_thread_t lwp_tid_get_thread(int tid);
void lwp_tid_set_thread(int tid, rt_thread_t thread);

struct rt_lwp *lwp_self(void);
void lwp_user_object_lock_init(struct rt_lwp *lwp);
void lwp_user_object_lock_destroy(struct rt_lwp *lwp);
int lwp_user_object_add(struct rt_lwp *lwp, rt_object_t object);
rt_err_t lwp_user_object_delete(struct rt_lwp *lwp, rt_object_t object);
void lwp_user_object_clear(struct rt_lwp *lwp);
void lwp_user_object_dup(struct rt_lwp *dst_lwp, struct rt_lwp *src_lwp);
"""

RTTHREAD_H = r"""
#pragma once
#include <rtconfig.h>
#include <rtdebug.h>
#include <rtdef.h>
#include <rtservice.h>
#include <rtm.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#undef INIT_PREV_EXPORT
#define INIT_PREV_EXPORT(fn) int init_##fn(void) { return fn(); }
#undef MSH_CMD_EXPORT
#define MSH_CMD_EXPORT(cmd, desc)

#define rt_memset memset
#define rt_memcpy memcpy
#define rt_strncmp strncmp
#define rt_strncpy strncpy
#define rt_strlen strlen
#define rt_sprintf sprintf

void rt_kprintf(const char *fmt, ...);

/* Object management */
void rt_object_init(struct rt_object *object, enum rt_object_class_type type, const char *name);
void rt_object_detach(rt_object_t object);
rt_object_t rt_object_allocate(enum rt_object_class_type type, const char *name);
void rt_object_delete(rt_object_t object);
rt_bool_t rt_object_is_systemobject(rt_object_t object);
rt_uint8_t rt_object_get_type(rt_object_t object);
struct rt_object_information *rt_object_get_information(enum rt_object_class_type type);
rt_object_t rt_custom_object_create(const char *name, void *data, rt_err_t (*data_destroy)(void *));
rt_err_t rt_custom_object_destroy(rt_object_t obj);

/* Memory */
void rt_system_heap_init(void *begin_addr, void *end_addr);
void *rt_malloc(rt_size_t nbytes);
void rt_free(void *ptr);
void *rt_realloc(void *ptr, rt_size_t nbytes);
void *rt_calloc(rt_size_t count, rt_size_t size);
rt_err_t rt_memheap_init(struct rt_memheap *memheap, const char *name, void *start_addr, rt_size_t size);
rt_err_t rt_memheap_detach(struct rt_memheap *heap);
void *rt_memheap_alloc(struct rt_memheap *heap, rt_size_t size);
void *rt_memheap_realloc(struct rt_memheap *heap, void *ptr, rt_size_t newsize);
void rt_memheap_free(void *ptr);

/* Errno */
void rt_set_errno(rt_err_t no);
rt_err_t rt_get_errno(void);

/* Timer / tick */
rt_tick_t rt_tick_get(void);
rt_tick_t rt_tick_from_millisecond(rt_int32_t ms);
void rt_timer_init(rt_timer_t timer, const char *name,
                   void (*timeout)(void *parameter), void *parameter,
                   rt_tick_t time, rt_uint8_t flag);
rt_err_t rt_timer_detach(rt_timer_t timer);
rt_err_t rt_timer_start(rt_timer_t timer);
rt_err_t rt_timer_stop(rt_timer_t timer);
rt_err_t rt_timer_control(rt_timer_t timer, int cmd, void *arg);

/* Scheduler / thread */
void rt_enter_critical(void);
void rt_exit_critical(void);
void rt_schedule(void);
void rt_schedule_insert_thread(struct rt_thread *thread);
void rt_schedule_remove_thread(struct rt_thread *thread);
rt_thread_t rt_thread_self(void);
rt_err_t rt_thread_init(struct rt_thread *thread, const char *name,
                        void (*entry)(void *parameter), void *parameter,
                        void *stack_start, rt_uint32_t stack_size,
                        rt_uint8_t priority, rt_uint32_t tick);
rt_thread_t rt_thread_create(const char *name, void (*entry)(void *parameter),
                             void *parameter, rt_uint32_t stack_size,
                             rt_uint8_t priority, rt_uint32_t tick);
rt_err_t rt_thread_delete(rt_thread_t thread);
rt_err_t rt_thread_detach(rt_thread_t thread);
rt_err_t rt_thread_startup(rt_thread_t thread);
rt_err_t rt_thread_suspend_with_flag(rt_thread_t thread, int suspend_flag);
rt_err_t rt_thread_suspend(rt_thread_t thread);
rt_err_t rt_thread_resume(rt_thread_t thread);
rt_err_t rt_thread_control(rt_thread_t thread, int cmd, void *arg);
void rt_thread_timeout(void *parameter);
void rt_thread_defunct_enqueue(rt_thread_t thread);
rt_thread_t rt_thread_defunct_dequeue(void);

/* IPC */
rt_err_t rt_sem_init(rt_sem_t sem, const char *name, rt_uint32_t value, rt_uint8_t flag);
rt_err_t rt_sem_detach(rt_sem_t sem);
rt_err_t rt_sem_take(rt_sem_t sem, rt_int32_t time);
rt_err_t rt_sem_release(rt_sem_t sem);
rt_err_t rt_mutex_init(rt_mutex_t mutex, const char *name, rt_uint8_t flag);
rt_err_t rt_mutex_detach(rt_mutex_t mutex);
rt_err_t rt_mutex_take(rt_mutex_t mutex, rt_int32_t time);
rt_err_t rt_mutex_take_interruptible(rt_mutex_t mutex, rt_int32_t time);
rt_err_t rt_mutex_release(rt_mutex_t mutex);
void rt_mutex_drop_thread(rt_mutex_t mutex, rt_thread_t thread);

/* Futex syscall */
int sys_futex(int *uaddr, int op, int val, const struct timespec *timeout,
              int *uaddr2, int val3);
"""

HARNESS_H = r"""
#pragma once
#include <pthread.h>
#include <stdbool.h>
#include <rtthread.h>
#include <lwp.h>

struct test_thread_ctrl
{
    struct rt_thread tcb;
    bool inject_suspend_eintr;
    bool inject_mutex_eintr;
    bool pause_after_schedule;
    bool paused_after_schedule;
    bool waiting_in_schedule;
    bool timer_started;
    rt_tick_t last_timer_ticks;
    size_t futex_lock_takes;
};

void harness_set_current(struct test_thread_ctrl *ctrl, struct rt_lwp *lwp);
struct test_thread_ctrl *harness_ctrl(rt_thread_t t);
void harness_wait_until_waiting(struct test_thread_ctrl *ctrl);
void harness_wait_until_paused(struct test_thread_ctrl *ctrl);
void harness_release_pause(struct test_thread_ctrl *ctrl);
void harness_simulate_timeout_isr(struct test_thread_ctrl *ctrl);
void harness_simulate_signal_wakeup(struct test_thread_ctrl *ctrl, rt_err_t err_or_keep);
void harness_run_defunct(void);
size_t harness_live_allocs(void);
size_t harness_custom_obj_count(void);
int init_futex_system_init(void);
"""

ENV_C = r"""
#include <assert.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <rtthread.h>
#include <rthw.h>
#include <lwp.h>
#include "harness.h"

#ifdef TEST_USE_REAL_MEMHEAP
#include <page.h>
#endif
#ifdef RT_USING_MODULE
#include <dlmodule.h>
#endif

struct rt_custom_object
{
    struct rt_object parent;
    rt_err_t (*destroy)(void *);
    void *data;
};

/* Global thread / IRQ / scheduler simulation state. */
static pthread_mutex_t g_irq_lock;
static pthread_mutex_t g_sched_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_sched_cv = PTHREAD_COND_INITIALIZER;
static pthread_mutex_t g_stat_lock = PTHREAD_MUTEX_INITIALIZER;

static __thread struct test_thread_ctrl *tls_ctrl = NULL;
static __thread int tls_irq_depth = 0;

static size_t g_live_allocs = 0;
static size_t g_custom_obj_count = 0;
static struct rt_object_information g_memheap_info;

/* Map rt_mutex / rt_sem to host pthread mutexes dynamically by address so we
 * don't depend on internal struct layout beyond standard RT-Thread fields. */
#define MAX_SYNC_SLOTS 64
struct mutex_slot {
    void *key;
    pthread_mutex_t mtx;
    bool used;
};
static struct mutex_slot g_mutex_slots[MAX_SYNC_SLOTS];
static pthread_mutex_t g_slot_lock = PTHREAD_MUTEX_INITIALIZER;

static pthread_mutex_t *get_host_mutex(void *key)
{
    pthread_mutex_lock(&g_slot_lock);
    for (int i = 0; i < MAX_SYNC_SLOTS; i++) {
        if (g_mutex_slots[i].used && g_mutex_slots[i].key == key) {
            pthread_mutex_unlock(&g_slot_lock);
            return &g_mutex_slots[i].mtx;
        }
    }
    for (int i = 0; i < MAX_SYNC_SLOTS; i++) {
        if (!g_mutex_slots[i].used) {
            pthread_mutexattr_t attr;
            pthread_mutexattr_init(&attr);
            pthread_mutexattr_settype(&attr, PTHREAD_MUTEX_RECURSIVE);
            pthread_mutex_init(&g_mutex_slots[i].mtx, &attr);
            pthread_mutexattr_destroy(&attr);
            g_mutex_slots[i].key = key;
            g_mutex_slots[i].used = true;
            pthread_mutex_unlock(&g_slot_lock);
            return &g_mutex_slots[i].mtx;
        }
    }
    pthread_mutex_unlock(&g_slot_lock);
    assert(!"out of mutex slots");
    return NULL;
}

static void release_host_mutex(void *key)
{
    pthread_mutex_lock(&g_slot_lock);
    for (int i = 0; i < MAX_SYNC_SLOTS; i++) {
        if (g_mutex_slots[i].used && g_mutex_slots[i].key == key) {
            pthread_mutex_destroy(&g_mutex_slots[i].mtx);
            g_mutex_slots[i].used = false;
            g_mutex_slots[i].key = NULL;
            break;
        }
    }
    pthread_mutex_unlock(&g_slot_lock);
}

__attribute__((constructor))
static void env_ctor(void)
{
    pthread_mutexattr_t attr;
    pthread_mutexattr_init(&attr);
    pthread_mutexattr_settype(&attr, PTHREAD_MUTEX_RECURSIVE);
    pthread_mutex_init(&g_irq_lock, &attr);
    pthread_mutexattr_destroy(&attr);
    rt_list_init(&g_memheap_info.object_list);
}

void rt_kprintf(const char *fmt, ...)
{
    (void)fmt;
}

rt_base_t rt_hw_interrupt_disable(void)
{
    int prev = tls_irq_depth;
    if (tls_irq_depth == 0) {
        pthread_mutex_lock(&g_irq_lock);
    }
    tls_irq_depth++;
    return (rt_base_t)prev;
}

void rt_hw_interrupt_enable(rt_base_t level)
{
    assert(tls_irq_depth > 0);
    tls_irq_depth--;
    assert(tls_irq_depth == (int)level);
    if (tls_irq_depth == 0) {
        pthread_mutex_unlock(&g_irq_lock);
    }
}

rt_uint8_t *rt_hw_stack_init(void *tentry, void *parameter,
                             rt_uint8_t *stack_addr, void *texit)
{
    (void)tentry;
    (void)parameter;
    (void)texit;
    return stack_addr;
}

void rt_enter_critical(void) {}
void rt_exit_critical(void) {}

__thread rt_thread_t rt_current_thread = RT_NULL;

void harness_set_current(struct test_thread_ctrl *ctrl, struct rt_lwp *lwp)
{
    tls_ctrl = ctrl;
    rt_current_thread = ctrl ? &ctrl->tcb : RT_NULL;
    if (ctrl) {
        ctrl->tcb.type = RT_Object_Class_Thread;
        ctrl->tcb.stat = RT_THREAD_RUNNING;
        ctrl->tcb.lwp = lwp;
        ctrl->tcb.error = RT_EOK;
        rt_list_init(&ctrl->tcb.tlist);
        ctrl->tcb.thread_timer.parent.type = RT_Object_Class_Timer | RT_Object_Class_Static;
    }
}

struct test_thread_ctrl *harness_ctrl(rt_thread_t t)
{
    return (struct test_thread_ctrl *)t;
}

struct rt_lwp *lwp_self(void)
{
    return tls_ctrl ? (struct rt_lwp *)tls_ctrl->tcb.lwp : RT_NULL;
}

int lwp_user_accessable(void *addr, size_t size)
{
    return addr != NULL && size > 0;
}

int lwp_suspend_sigcheck(rt_thread_t thread, int suspend_flag)
{
    (void)suspend_flag;
    struct test_thread_ctrl *ctrl = harness_ctrl(thread);
    if (ctrl && ctrl->inject_suspend_eintr) {
        return 0; /* 0 means do not suspend -> -RT_EINTR */
    }
    return 1;
}

void rt_set_errno(rt_err_t no)
{
    if (tls_ctrl) {
        tls_ctrl->tcb.error = no;
    }
}

rt_err_t rt_get_errno(void)
{
    return tls_ctrl ? tls_ctrl->tcb.error : 0;
}

rt_tick_t rt_tick_get(void) { return 0; }
rt_tick_t rt_tick_from_millisecond(rt_int32_t ms) { return (rt_tick_t)ms; }

void rt_timer_init(rt_timer_t timer, const char *name,
                   void (*timeout)(void *parameter), void *parameter,
                   rt_tick_t time, rt_uint8_t flag)
{
    memset(timer, 0, sizeof(*timer));
    strncpy(timer->parent.name, name ? name : "", RT_NAME_MAX - 1);
    timer->parent.type = RT_Object_Class_Timer | RT_Object_Class_Static;
    timer->parent.flag = flag;
    timer->timeout_func = timeout;
    timer->parameter = parameter;
    timer->init_tick = time;
}

rt_err_t rt_timer_detach(rt_timer_t timer)
{
    timer->parent.flag &= ~RT_TIMER_FLAG_ACTIVATED;
    return RT_EOK;
}

rt_err_t rt_timer_control(rt_timer_t timer, int cmd, void *arg)
{
    if (cmd == RT_TIMER_CTRL_SET_TIME && arg) {
        timer->init_tick = *(rt_tick_t *)arg;
    }
    return RT_EOK;
}

rt_err_t rt_timer_start(rt_timer_t timer)
{
    timer->parent.flag |= RT_TIMER_FLAG_ACTIVATED;
    if (tls_ctrl && timer == &tls_ctrl->tcb.thread_timer) {
        tls_ctrl->timer_started = true;
        tls_ctrl->last_timer_ticks = timer->init_tick;
    }
    return RT_EOK;
}

rt_err_t rt_timer_stop(rt_timer_t timer)
{
    timer->parent.flag &= ~RT_TIMER_FLAG_ACTIVATED;
    return RT_EOK;
}

void rt_schedule_remove_thread(struct rt_thread *thread)
{
    rt_list_remove(&thread->tlist);
}

void rt_schedule_insert_thread(struct rt_thread *thread)
{
    pthread_mutex_lock(&g_sched_lock);
    thread->stat = RT_THREAD_READY;
    pthread_cond_broadcast(&g_sched_cv);
    pthread_mutex_unlock(&g_sched_lock);
}

void rt_schedule(void)
{
    struct test_thread_ctrl *ctrl = tls_ctrl;
    if (!ctrl) {
        return;
    }
    /* Never block inside rt_schedule while holding IRQ lock. */
    assert(tls_irq_depth == 0);
    pthread_mutex_lock(&g_sched_lock);
    if ((ctrl->tcb.stat & RT_THREAD_SUSPEND_MASK) == RT_THREAD_SUSPEND_MASK) {
        ctrl->waiting_in_schedule = true;
        pthread_cond_broadcast(&g_sched_cv);
        while ((ctrl->tcb.stat & RT_THREAD_SUSPEND_MASK) == RT_THREAD_SUSPEND_MASK) {
            pthread_cond_wait(&g_sched_cv, &g_sched_lock);
        }
        ctrl->waiting_in_schedule = false;
        ctrl->tcb.stat = RT_THREAD_RUNNING;
        if (ctrl->pause_after_schedule) {
            ctrl->paused_after_schedule = true;
            pthread_cond_broadcast(&g_sched_cv);
            while (ctrl->pause_after_schedule) {
                pthread_cond_wait(&g_sched_cv, &g_sched_lock);
            }
            ctrl->paused_after_schedule = false;
        }
    }
    pthread_mutex_unlock(&g_sched_lock);
}

void harness_wait_until_waiting(struct test_thread_ctrl *ctrl)
{
    pthread_mutex_lock(&g_sched_lock);
    while (!ctrl->waiting_in_schedule) {
        pthread_cond_wait(&g_sched_cv, &g_sched_lock);
    }
    pthread_mutex_unlock(&g_sched_lock);
}

void harness_wait_until_paused(struct test_thread_ctrl *ctrl)
{
    pthread_mutex_lock(&g_sched_lock);
    while (!ctrl->paused_after_schedule) {
        pthread_cond_wait(&g_sched_cv, &g_sched_lock);
    }
    pthread_mutex_unlock(&g_sched_lock);
}

void harness_release_pause(struct test_thread_ctrl *ctrl)
{
    pthread_mutex_lock(&g_sched_lock);
    ctrl->pause_after_schedule = false;
    pthread_cond_broadcast(&g_sched_cv);
    pthread_mutex_unlock(&g_sched_lock);
}

void harness_simulate_timeout_isr(struct test_thread_ctrl *ctrl)
{
    rt_base_t level = rt_hw_interrupt_disable();
    /* Matches kernel/rt-thread/src/thread.c:rt_thread_timeout() */
    assert((ctrl->tcb.stat & RT_THREAD_SUSPEND_MASK) == RT_THREAD_SUSPEND_MASK);
    ctrl->tcb.error = -RT_ETIMEOUT;
    rt_list_remove(&ctrl->tcb.tlist);
    rt_schedule_insert_thread(&ctrl->tcb);
    rt_hw_interrupt_enable(level);
}

void harness_simulate_signal_wakeup(struct test_thread_ctrl *ctrl, rt_err_t err_or_keep)
{
    rt_base_t level = rt_hw_interrupt_disable();
    assert((ctrl->tcb.stat & RT_THREAD_SUSPEND_MASK) == RT_THREAD_SUSPEND_MASK);
    /* Pass err_or_keep == 1 to leave thread->error unchanged (as _do_signal_wakeup does). */
    if (err_or_keep != 1) {
        ctrl->tcb.error = err_or_keep;
    }
    rt_thread_resume(&ctrl->tcb);
    rt_hw_interrupt_enable(level);
}

/* IPC stubs */
rt_err_t rt_sem_init(rt_sem_t sem, const char *name, rt_uint32_t value, rt_uint8_t flag)
{
    (void)flag;
    rt_object_init(&sem->parent.parent, RT_Object_Class_Semaphore, name);
    sem->value = (rt_uint16_t)value;
    (void)get_host_mutex(sem);
    return RT_EOK;
}

rt_err_t rt_sem_detach(rt_sem_t sem)
{
    rt_object_detach(&sem->parent.parent);
    release_host_mutex(sem);
    return RT_EOK;
}

rt_err_t rt_sem_take(rt_sem_t sem, rt_int32_t time)
{
    /* memheap.c takes its semaphore; verify interrupts are enabled. */
    assert(tls_irq_depth == 0);
    if (time == 0)
        return pthread_mutex_trylock(get_host_mutex(sem)) ? -RT_ETIMEOUT : RT_EOK;
    pthread_mutex_lock(get_host_mutex(sem));
    return RT_EOK;
}

rt_err_t rt_sem_release(rt_sem_t sem)
{
    /* rt_thread_defunct_enqueue() calls rt_sem_release(&system_sem) with IRQs off,
     * and memheap calls it with IRQs on. */
    if (sem->parent.parent.type == (RT_Object_Class_Semaphore | RT_Object_Class_Static)) {
        if (tls_irq_depth == 0) {
            pthread_mutex_unlock(get_host_mutex(sem));
        }
    }
    return RT_EOK;
}

rt_err_t rt_mutex_init(rt_mutex_t mutex, const char *name, rt_uint8_t flag)
{
    (void)flag;
    memset(mutex, 0, sizeof(*mutex));
    mutex->parent.parent.type = RT_Object_Class_Mutex | RT_Object_Class_Static;
    if (name) {
        strncpy(mutex->parent.parent.name, name, RT_NAME_MAX - 1);
    }
    (void)get_host_mutex(mutex);
    return RT_EOK;
}

rt_err_t rt_mutex_detach(rt_mutex_t mutex)
{
    release_host_mutex(mutex);
    return RT_EOK;
}

rt_err_t rt_mutex_take(rt_mutex_t mutex, rt_int32_t time)
{
    (void)time;
    /* Must hold interrupts enabled when taking a mutex. */
    assert(tls_irq_depth == 0);
    pthread_mutex_lock(get_host_mutex(mutex));
    if (tls_ctrl) {
        if (strcmp(mutex->parent.parent.name, "futexList") == 0) {
            tls_ctrl->futex_lock_takes++;
        }
        /* Matches real ipc.c:_rt_mutex_take resetting thread->error = RT_EOK. */
        tls_ctrl->tcb.error = RT_EOK;
    }
    return RT_EOK;
}

rt_err_t rt_mutex_take_interruptible(rt_mutex_t mutex, rt_int32_t time)
{
    assert(tls_irq_depth == 0);
    if (tls_ctrl && tls_ctrl->inject_mutex_eintr) {
        return -RT_EINTR;
    }
    return rt_mutex_take(mutex, time);
}

rt_err_t rt_mutex_release(rt_mutex_t mutex)
{
    pthread_mutex_unlock(get_host_mutex(mutex));
    return RT_EOK;
}

void rt_mutex_drop_thread(rt_mutex_t mutex, rt_thread_t thread)
{
    (void)mutex; (void)thread;
}

/* Memory allocator: either libc malloc/free (ASan mode) or real memheap.c. */
#ifndef TEST_USE_REAL_MEMHEAP
void *rt_malloc(rt_size_t nbytes)
{
    assert(tls_irq_depth == 0);
    void *p = malloc(nbytes ? nbytes : 1);
    if (p) {
        pthread_mutex_lock(&g_stat_lock);
        g_live_allocs++;
        pthread_mutex_unlock(&g_stat_lock);
    }
    return p;
}

void rt_free(void *ptr)
{
    assert(tls_irq_depth == 0);
    if (ptr) {
        pthread_mutex_lock(&g_stat_lock);
        assert(g_live_allocs > 0);
        g_live_allocs--;
        pthread_mutex_unlock(&g_stat_lock);
        free(ptr);
    }
}
#endif

size_t harness_live_allocs(void)
{
    pthread_mutex_lock(&g_stat_lock);
    size_t v = g_live_allocs;
    pthread_mutex_unlock(&g_stat_lock);
    return v;
}

size_t harness_custom_obj_count(void)
{
    pthread_mutex_lock(&g_stat_lock);
    size_t v = g_custom_obj_count;
    pthread_mutex_unlock(&g_stat_lock);
    return v;
}

/* Kernel object + custom object + LWP user object tracking (mirrors object.c & lwp_pid.c). */
void rt_object_init(struct rt_object *object, enum rt_object_class_type type, const char *name)
{
    object->type = (rt_uint8_t)(type | RT_Object_Class_Static);
    strncpy(object->name, name ? name : "", RT_NAME_MAX - 1);
    object->name[RT_NAME_MAX - 1] = '\0';
    rt_list_init(&object->list);
#ifdef RT_USING_MODULE
    struct rt_dlmodule *module = dlmodule_self();
    if (module) {
        rt_list_insert_after(&module->object_list, &object->list);
        object->module_id = module;
        return;
    }
#endif
    if (type == RT_Object_Class_MemHeap) {
        rt_list_insert_after(&g_memheap_info.object_list, &object->list);
    }
}

void rt_object_detach(rt_object_t object)
{
    object->type = 0;
    rt_list_remove(&object->list);
}

rt_object_t rt_object_allocate(enum rt_object_class_type type, const char *name)
{
    size_t sz = 0;
    if (type == RT_Object_Class_Thread) {
        sz = sizeof(struct rt_thread);
    } else if (type == RT_Object_Class_Custom) {
        sz = sizeof(struct rt_custom_object);
    } else {
        assert(!"unsupported rt_object_allocate class");
    }
    struct rt_object *obj = (struct rt_object *)rt_malloc(sz);
    if (!obj) {
        return RT_NULL;
    }
    memset(obj, 0, sz);
    obj->type = (rt_uint8_t)type; /* dynamic: no RT_Object_Class_Static bit */
    strncpy(obj->name, name ? name : "", RT_NAME_MAX - 1);
    rt_list_init(&obj->list);
    return obj;
}

void rt_object_delete(rt_object_t object)
{
    rt_list_remove(&object->list);
    rt_free(object);
}

rt_bool_t rt_object_is_systemobject(rt_object_t object)
{
    return (object->type & RT_Object_Class_Static) ? RT_TRUE : RT_FALSE;
}

rt_uint8_t rt_object_get_type(rt_object_t object)
{
    return (rt_uint8_t)(object->type & ~RT_Object_Class_Static);
}

struct rt_object_information *rt_object_get_information(enum rt_object_class_type type)
{
    assert(type == RT_Object_Class_MemHeap);
    return &g_memheap_info;
}

rt_object_t rt_custom_object_create(const char *name, void *data, rt_err_t (*data_destroy)(void *))
{
    struct rt_custom_object *cobj =
        (struct rt_custom_object *)rt_object_allocate(RT_Object_Class_Custom, name);
    if (!cobj) {
        return RT_NULL;
    }
    cobj->destroy = data_destroy;
    cobj->data = data;
    pthread_mutex_lock(&g_stat_lock);
    g_custom_obj_count++;
    pthread_mutex_unlock(&g_stat_lock);
    return &cobj->parent;
}

rt_err_t rt_custom_object_destroy(rt_object_t obj)
{
    rt_err_t ret = -1;
    struct rt_custom_object *cobj = (struct rt_custom_object *)obj;
    if (obj && obj->type == RT_Object_Class_Custom) {
        if (cobj->destroy) {
            ret = cobj->destroy(cobj->data);
        }
        pthread_mutex_lock(&g_stat_lock);
        assert(g_custom_obj_count > 0);
        g_custom_obj_count--;
        pthread_mutex_unlock(&g_stat_lock);
        rt_object_delete(obj);
    }
    return ret;
}

void lwp_user_object_lock_init(struct rt_lwp *lwp)
{
    rt_mutex_init(&lwp->object_mutex, "lwp_obj", RT_IPC_FLAG_PRIO);
    lwp->object_root = RT_NULL;
    lwp->address_search_head = RT_NULL;
}

void lwp_user_object_lock_destroy(struct rt_lwp *lwp)
{
    rt_mutex_detach(&lwp->object_mutex);
}

int lwp_user_object_add(struct rt_lwp *lwp, rt_object_t object)
{
    int ret = -1;
    assert(tls_irq_depth == 0);
    if (lwp && object) {
        rt_mutex_take(&lwp->object_mutex, RT_WAITING_FOREVER);
        if (!lwp_avl_find((avl_key_t)object, lwp->object_root)) {
            struct lwp_avl_struct *node =
                (struct lwp_avl_struct *)rt_malloc(sizeof(struct lwp_avl_struct));
            if (node) {
                rt_base_t level = rt_hw_interrupt_disable();
                object->lwp_ref_count++;
                rt_hw_interrupt_enable(level);
                node->avl_key = (avl_key_t)object;
                node->data = RT_NULL;
                lwp_avl_insert(node, &lwp->object_root);
                ret = 0;
            }
        }
        rt_mutex_release(&lwp->object_mutex);
    }
    return ret;
}

static rt_err_t _object_node_delete(struct rt_lwp *lwp, struct lwp_avl_struct *node)
{
    rt_err_t ret = -1;
    rt_object_t object;
    if (!lwp || !node) {
        return ret;
    }
    object = (rt_object_t)node->avl_key;
    object->lwp_ref_count--;
    if (object->lwp_ref_count == 0) {
        assert(object->type == RT_Object_Class_Custom);
        ret = rt_custom_object_destroy(object);
    } else {
        ret = 0;
    }
    lwp_avl_remove(node, &lwp->object_root);
    rt_free(node);
    return ret;
}

rt_err_t lwp_user_object_delete(struct rt_lwp *lwp, rt_object_t object)
{
    rt_err_t ret = -1;
    assert(tls_irq_depth == 0);
    if (lwp && object) {
        struct lwp_avl_struct *node;
        rt_mutex_take(&lwp->object_mutex, RT_WAITING_FOREVER);
        node = lwp_avl_find((avl_key_t)object, lwp->object_root);
        ret = _object_node_delete(lwp, node);
        rt_mutex_release(&lwp->object_mutex);
    }
    return ret;
}

void lwp_user_object_clear(struct rt_lwp *lwp)
{
    struct lwp_avl_struct *node;
    assert(tls_irq_depth == 0);
    rt_mutex_take(&lwp->object_mutex, RT_WAITING_FOREVER);
    while ((node = lwp_map_find_first(lwp->object_root)) != RT_NULL) {
        _object_node_delete(lwp, node);
    }
    rt_mutex_release(&lwp->object_mutex);
}

static int _object_dup(struct lwp_avl_struct *node, void *arg)
{
    rt_object_t object = (rt_object_t)node->avl_key;
    struct rt_lwp *dst_lwp = (struct rt_lwp *)arg;
    lwp_user_object_add(dst_lwp, object);
    return 0;
}

void lwp_user_object_dup(struct rt_lwp *dst_lwp, struct rt_lwp *src_lwp)
{
    rt_mutex_take(&src_lwp->object_mutex, RT_WAITING_FOREVER);
    lwp_avl_traversal(src_lwp->object_root, _object_dup, dst_lwp);
    rt_mutex_release(&src_lwp->object_mutex);
}

#ifndef TEST_USE_REAL_MEMHEAP
/* In futex_asan mode idle.c is not compiled; provide minimal stubs for thread.c. */
void rt_thread_defunct_enqueue(rt_thread_t thread) { (void)thread; }
void harness_run_defunct(void) {}
void *rt_pages_alloc(uint32_t size_bits) { (void)size_bits; return NULL; }
int rt_pages_free(void *addr, uint32_t size_bits) { (void)addr; (void)size_bits; return 0; }
size_t rt_page_bits(size_t size) { (void)size; return 0; }
#endif
"""

FUTEX_TESTS_C = r"""
#include <assert.h>
#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <rtthread.h>
#include <lwp.h>
#include "harness.h"

struct waiter_arg {
    struct test_thread_ctrl ctrl;
    struct rt_lwp *lwp;
    int *uaddr;
    int expected;
    const struct timespec *timeout;
    int result;
    int saved_errno;
};

static void *waiter_fn(void *arg)
{
    struct waiter_arg *w = (struct waiter_arg *)arg;
    harness_set_current(&w->ctrl, w->lwp);
    w->result = sys_futex(w->uaddr, FUTEX_WAIT | FUTEX_PRIVATE_FLAG,
                          w->expected, w->timeout, RT_NULL, 0);
    w->saved_errno = (int)rt_get_errno();
    return NULL;
}

static void assert_clean_lwp(struct rt_lwp *lwp, size_t base_allocs, const char *label)
{
    if (lwp->address_search_head != RT_NULL ||
        lwp->object_root != RT_NULL ||
        harness_custom_obj_count() != 0 ||
        harness_live_allocs() != base_allocs) {
        fprintf(stderr,
                "FAIL [%s]: addr_tree=%p obj_tree=%p custom_objs=%zu live_allocs=%zu (base=%zu)\n",
                label, (void *)lwp->address_search_head, (void *)lwp->object_root,
                harness_custom_obj_count(), harness_live_allocs(), base_allocs);
        exit(1);
    }
}

static void test_distinct_wait_wake_no_leak(void)
{
    struct rt_lwp lwp;
    struct test_thread_ctrl main_ctrl = {0};
    lwp_user_object_lock_init(&lwp);
    harness_set_current(&main_ctrl, &lwp);

    size_t base = harness_live_allocs();
    enum { N = 400 };
    int words[N];
    for (int i = 0; i < N; i++) {
        words[i] = 1;
        struct waiter_arg w = { .lwp = &lwp, .uaddr = &words[i], .expected = 1 };
        pthread_t th;
        assert(pthread_create(&th, NULL, waiter_fn, &w) == 0);
        harness_wait_until_waiting(&w.ctrl);

        int woken = sys_futex(&words[i], FUTEX_WAKE | FUTEX_PRIVATE_FLAG, 1, RT_NULL, RT_NULL, 0);
        assert(woken == 1);
        assert(pthread_join(th, NULL) == 0);
        assert(w.result == 0);
        /* Normal futex_wake() already cleans up; waiter skips re-locking _futex_lock. */
        assert(w.ctrl.futex_lock_takes == 1);
    }
    assert_clean_lwp(&lwp, base, "distinct_wait_wake_no_leak");
    lwp_user_object_lock_destroy(&lwp);
    puts("  PASS: distinct_wait_wake_no_leak");
}

static void test_eagain_and_eintr_no_leak(void)
{
    struct rt_lwp lwp;
    struct test_thread_ctrl main_ctrl = {0};
    lwp_user_object_lock_init(&lwp);
    harness_set_current(&main_ctrl, &lwp);

    size_t base = harness_live_allocs();
    int words[200];
    for (int i = 0; i < 200; i++) {
        words[i] = 42;
        int rc = sys_futex(&words[i], FUTEX_WAIT | FUTEX_PRIVATE_FLAG, 99, RT_NULL, RT_NULL, 0);
        assert(rc == -EAGAIN);
    }
    assert_clean_lwp(&lwp, base, "eagain_no_leak");

    main_ctrl.inject_suspend_eintr = true;
    for (int i = 0; i < 100; i++) {
        words[i] = 7;
        int rc = sys_futex(&words[i], FUTEX_WAIT | FUTEX_PRIVATE_FLAG, 7, RT_NULL, RT_NULL, 0);
        assert(rc == -EINTR);
    }
    main_ctrl.inject_suspend_eintr = false;
    assert_clean_lwp(&lwp, base, "suspend_eintr_no_leak");

    lwp_user_object_lock_destroy(&lwp);
    puts("  PASS: eagain_and_eintr_no_leak");
}

static void test_timeout_signal_and_requeue_no_leak(void)
{
    struct rt_lwp lwp;
    struct test_thread_ctrl main_ctrl = {0};
    lwp_user_object_lock_init(&lwp);
    harness_set_current(&main_ctrl, &lwp);
    size_t base = harness_live_allocs();

    /* 1. Timeout wakeup (-RT_ETIMEOUT) */
    int w_to = 1;
    struct timespec ts = { .tv_sec = 0, .tv_nsec = 5000000 };
    struct waiter_arg w1 = { .lwp = &lwp, .uaddr = &w_to, .expected = 1, .timeout = &ts };
    pthread_t th;
    assert(pthread_create(&th, NULL, waiter_fn, &w1) == 0);
    harness_wait_until_waiting(&w1.ctrl);
    assert(w1.ctrl.timer_started && w1.ctrl.last_timer_ticks == 5);
    harness_simulate_timeout_isr(&w1.ctrl);
    assert(pthread_join(th, NULL) == 0);
    assert(w1.result == -ETIMEDOUT);
    assert(w1.ctrl.futex_lock_takes == 2);
    assert_clean_lwp(&lwp, base, "timeout_no_leak");

    /* 2. Signal wakeup leaving preset thread->error == -RT_EINTR (matches _do_signal_wakeup) */
    int w_sig1 = 1;
    struct waiter_arg w2 = { .lwp = &lwp, .uaddr = &w_sig1, .expected = 1 };
    assert(pthread_create(&th, NULL, waiter_fn, &w2) == 0);
    harness_wait_until_waiting(&w2.ctrl);
    harness_simulate_signal_wakeup(&w2.ctrl, 1 /* leave thread->error unchanged */);
    assert(pthread_join(th, NULL) == 0);
    assert(w2.result == -EINTR);
    assert(w2.saved_errno == EINTR);
    assert(w2.ctrl.futex_lock_takes == 2);
    assert_clean_lwp(&lwp, base, "signal_preset_eintr_no_leak");

    /* 3. Terminate/signal wakeup setting thread->error = -RT_EINTR */
    int w_sig2 = 1;
    struct waiter_arg w3 = { .lwp = &lwp, .uaddr = &w_sig2, .expected = 1 };
    assert(pthread_create(&th, NULL, waiter_fn, &w3) == 0);
    harness_wait_until_waiting(&w3.ctrl);
    harness_simulate_signal_wakeup(&w3.ctrl, -RT_EINTR);
    assert(pthread_join(th, NULL) == 0);
    assert(w3.result == -EINTR);
    assert(w3.ctrl.futex_lock_takes == 2);
    assert_clean_lwp(&lwp, base, "signal_eintr_no_leak");

    /* 4. musl FUTEX_REQUEUE (val=0, timeout=(void*)1, private) */
    int w_req = 1, w_dst = 0;
    struct waiter_arg w4 = { .lwp = &lwp, .uaddr = &w_req, .expected = 1 };
    assert(pthread_create(&th, NULL, waiter_fn, &w4) == 0);
    harness_wait_until_waiting(&w4.ctrl);
    int woken = sys_futex(&w_req, FUTEX_REQUEUE | FUTEX_PRIVATE_FLAG, 0,
                          (const struct timespec *)(uintptr_t)1, &w_dst, 0);
    assert(woken == 1);
    assert(pthread_join(th, NULL) == 0);
    assert(w4.result == 0);
    assert(w4.ctrl.futex_lock_takes == 1);
    assert_clean_lwp(&lwp, base, "requeue_no_leak");

    lwp_user_object_lock_destroy(&lwp);
    puts("  PASS: timeout_signal_and_requeue_no_leak");
}

static void test_multi_waiter_partial_wake_and_aba_reuse(void)
{
    struct rt_lwp lwp;
    struct test_thread_ctrl main_ctrl = {0};
    lwp_user_object_lock_init(&lwp);
    harness_set_current(&main_ctrl, &lwp);
    size_t base = harness_live_allocs();

    int word = 5;
    struct waiter_arg w1 = { .lwp = &lwp, .uaddr = &word, .expected = 5 };
    struct waiter_arg w2 = { .lwp = &lwp, .uaddr = &word, .expected = 5 };
    pthread_t t1, t2;

    assert(pthread_create(&t1, NULL, waiter_fn, &w1) == 0);
    harness_wait_until_waiting(&w1.ctrl);
    assert(pthread_create(&t2, NULL, waiter_fn, &w2) == 0);
    harness_wait_until_waiting(&w2.ctrl);

    /* EAGAIN and EINTR on same uaddr must not disturb live waiters. */
    assert(sys_futex(&word, FUTEX_WAIT | FUTEX_PRIVATE_FLAG, 999, RT_NULL, RT_NULL, 0) == -EAGAIN);
    main_ctrl.inject_suspend_eintr = true;
    assert(sys_futex(&word, FUTEX_WAIT | FUTEX_PRIVATE_FLAG, 5, RT_NULL, RT_NULL, 0) == -EINTR);
    main_ctrl.inject_suspend_eintr = false;
    assert(lwp.address_search_head != RT_NULL);

    /* Partial wake: wake only 1 waiter; futex must remain alive for the 2nd. */
    assert(sys_futex(&word, FUTEX_WAKE | FUTEX_PRIVATE_FLAG, 1, RT_NULL, RT_NULL, 0) == 1);
    assert(pthread_join(t1, NULL) == 0);
    assert(w1.result == 0);
    assert(w1.ctrl.futex_lock_takes == 1);
    assert(lwp.address_search_head != RT_NULL);
    assert(lwp.object_root != RT_NULL);

    /* Let the 2nd waiter exit via signal -> must clean up the remaining futex. */
    harness_simulate_signal_wakeup(&w2.ctrl, 1 /* leave preset -RT_EINTR */);
    assert(pthread_join(t2, NULL) == 0);
    assert(w2.result == -EINTR);
    assert(w2.ctrl.futex_lock_takes == 2);
    assert_clean_lwp(&lwp, base, "multi_waiter_partial_wake_then_signal");

    /* ABA reuse race on FUTEX_WAKE fast path:
     *   1. T3 waits on &word (futex1 created).
     *   2. Pause T3 right after rt_schedule() wakes.
     *   3. Wake T3 -> futex_wake frees futex1!
     *   4. T4 waits on the SAME &word (futex2 created while T3 is still paused!).
     *   5. Release T3 -> T3 sees RT_EOK, skips re-locking _futex_lock, does not
     *      UAF futex1, and does not disturb futex2!
     */
    struct waiter_arg w3 = { .lwp = &lwp, .uaddr = &word, .expected = 5 };
    struct waiter_arg w4 = { .lwp = &lwp, .uaddr = &word, .expected = 5 };
    w3.ctrl.pause_after_schedule = true;
    pthread_t t3, t4;
    assert(pthread_create(&t3, NULL, waiter_fn, &w3) == 0);
    harness_wait_until_waiting(&w3.ctrl);

    assert(sys_futex(&word, FUTEX_WAKE | FUTEX_PRIVATE_FLAG, 1, RT_NULL, RT_NULL, 0) == 1);
    harness_wait_until_paused(&w3.ctrl);
    /* futex1 is already freed here; tree is empty. */
    assert(lwp.address_search_head == RT_NULL);

    /* Now T4 creates futex2 on the same uaddr before T3 returns. */
    assert(pthread_create(&t4, NULL, waiter_fn, &w4) == 0);
    harness_wait_until_waiting(&w4.ctrl);
    assert(lwp.address_search_head != RT_NULL);

    /* Resume T3: returns directly without touching _futex_lock or futex2. */
    harness_release_pause(&w3.ctrl);
    assert(pthread_join(t3, NULL) == 0);
    assert(w3.result == 0);
    assert(w3.ctrl.futex_lock_takes == 1);

    /* futex2 must STILL be present and able to wake T4! */
    assert(lwp.address_search_head != RT_NULL);
    assert(sys_futex(&word, FUTEX_WAKE | FUTEX_PRIVATE_FLAG, 1, RT_NULL, RT_NULL, 0) == 1);
    assert(pthread_join(t4, NULL) == 0);
    assert(w4.result == 0);
    assert_clean_lwp(&lwp, base, "aba_reuse_wake_fastpath");

    /* ABA reuse race on post-schedule cleanup path (timeout + wake + new waiter):
     *   1. T5 waits on &word with pause_after_schedule (futex1 created).
     *   2. Timeout ISR removes T5 from waiting_thread and sets -RT_ETIMEOUT.
     *   3. Before T5 runs post-schedule cleanup, main calls FUTEX_WAKE (woken=0,
     *      cleans up empty futex1!).
     *   4. T6 waits on the SAME &word (futex2 created while T5 is still paused!).
     *   5. T5 resumes, takes _futex_lock, runs futex_cleanup_if_empty(&word, &lwp):
     *      must NOT UAF futex1 and must NOT destroy futex2!
     */
    struct waiter_arg w5 = { .lwp = &lwp, .uaddr = &word, .expected = 5 };
    struct waiter_arg w6 = { .lwp = &lwp, .uaddr = &word, .expected = 5 };
    w5.ctrl.pause_after_schedule = true;
    pthread_t t5, t6;
    assert(pthread_create(&t5, NULL, waiter_fn, &w5) == 0);
    harness_wait_until_waiting(&w5.ctrl);
    harness_simulate_timeout_isr(&w5.ctrl);
    harness_wait_until_paused(&w5.ctrl);

    assert(sys_futex(&word, FUTEX_WAKE | FUTEX_PRIVATE_FLAG, 1, RT_NULL, RT_NULL, 0) == 0);
    assert(lwp.address_search_head == RT_NULL);

    assert(pthread_create(&t6, NULL, waiter_fn, &w6) == 0);
    harness_wait_until_waiting(&w6.ctrl);
    assert(lwp.address_search_head != RT_NULL);

    harness_release_pause(&w5.ctrl);
    assert(pthread_join(t5, NULL) == 0);
    assert(w5.result == -ETIMEDOUT);
    assert(w5.ctrl.futex_lock_takes == 2);

    /* futex2 must STILL be present and able to wake T6! */
    assert(lwp.address_search_head != RT_NULL);
    assert(sys_futex(&word, FUTEX_WAKE | FUTEX_PRIVATE_FLAG, 1, RT_NULL, RT_NULL, 0) == 1);
    assert(pthread_join(t6, NULL) == 0);
    assert(w6.result == 0);
    assert_clean_lwp(&lwp, base, "aba_reuse_timeout_cleanup_race");

    /* Timeout + late FUTEX_WAKE race (tree stays empty when waiter resumes):
     *   1. T7 waits on &word with pause_after_schedule.
     *   2. Timeout ISR wakes T7 with -RT_ETIMEOUT.
     *   3. Main calls FUTEX_WAKE (woken=0, frees empty futex).
     *   4. T7 resumes, takes _futex_lock, sees futex_get() == RT_NULL, returns -ETIMEDOUT.
     */
    struct waiter_arg w7 = { .lwp = &lwp, .uaddr = &word, .expected = 5 };
    w7.ctrl.pause_after_schedule = true;
    pthread_t t7;
    assert(pthread_create(&t7, NULL, waiter_fn, &w7) == 0);
    harness_wait_until_waiting(&w7.ctrl);
    harness_simulate_timeout_isr(&w7.ctrl);
    harness_wait_until_paused(&w7.ctrl);

    assert(sys_futex(&word, FUTEX_WAKE | FUTEX_PRIVATE_FLAG, 1, RT_NULL, RT_NULL, 0) == 0);
    assert(lwp.address_search_head == RT_NULL);

    harness_release_pause(&w7.ctrl);
    assert(pthread_join(t7, NULL) == 0);
    assert(w7.result == -ETIMEDOUT);
    assert(w7.ctrl.futex_lock_takes == 2);
    assert_clean_lwp(&lwp, base, "timeout_then_wake_race");

    lwp_user_object_lock_destroy(&lwp);
    puts("  PASS: multi_waiter_partial_wake_and_aba_reuse");
}

static void test_fork_dup_and_parent_exit_before_child(void)
{
    /* Heap-allocate parent_lwp so ASan catches any UAF if child's futex_destory
     * dereferences futex->node.data (&parent_lwp->address_search_head). */
    struct rt_lwp *parent = (struct rt_lwp *)malloc(sizeof(*parent));
    struct rt_lwp *child = (struct rt_lwp *)malloc(sizeof(*child));
    assert(parent && child);
    struct test_thread_ctrl main_ctrl = {0};
    lwp_user_object_lock_init(parent);
    lwp_user_object_lock_init(child);
    harness_set_current(&main_ctrl, parent);
    size_t base = harness_live_allocs();

    int word = 1;
    struct waiter_arg w = { .lwp = parent, .uaddr = &word, .expected = 1 };
    pthread_t th;
    assert(pthread_create(&th, NULL, waiter_fn, &w) == 0);
    harness_wait_until_waiting(&w.ctrl);

    /* Simulate fork(): duplicates parent's user objects (lwp_ref_count: 1 -> 2). */
    lwp_user_object_dup(child, parent);

    /* Wake waiter in parent -> futex_cleanup_if_empty unlinks node, clears
     * futex->node.data = RT_NULL, and drops parent's ref (2 -> 1). */
    assert(sys_futex(&word, FUTEX_WAKE | FUTEX_PRIVATE_FLAG, 1, RT_NULL, RT_NULL, 0) == 1);
    assert(pthread_join(th, NULL) == 0);
    assert(parent->address_search_head == RT_NULL);
    assert(parent->object_root == RT_NULL);

    /* Parent exits and is freed while child still holds a ref to custom_obj. */
    lwp_user_object_clear(parent);
    lwp_user_object_lock_destroy(parent);
    free(parent);

    /* Child exits -> lwp_ref_count 1 -> 0 -> futex_destory() must see
     * futex->node.data == RT_NULL and NOT touch freed parent memory! */
    harness_set_current(&main_ctrl, child);
    lwp_user_object_clear(child);
    assert_clean_lwp(child, base, "fork_parent_exit_before_child");
    lwp_user_object_lock_destroy(child);
    free(child);
    puts("  PASS: fork_dup_and_parent_exit_before_child");
}

int main(void)
{
    assert(init_futex_system_init() == 0);
    test_distinct_wait_wake_no_leak();
    test_eagain_and_eintr_no_leak();
    test_timeout_signal_and_requeue_no_leak();
    test_multi_waiter_partial_wake_and_aba_reuse();
    test_fork_dup_and_parent_exit_before_child();
    puts("PASS [futex_asan]: all futex lifecycle & concurrency checks passed");
    return 0;
}
"""

KERNEL_MEM_TESTS_C = r"""
#include <assert.h>
#include <errno.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <rtthread.h>
#include <page.h>
#include <lwp.h>
#include "harness.h"

/* Include host-adapted idle.c directly so rt_defunct_execute() is callable. */
#include "idle_host.c"

void harness_run_defunct(void)
{
    rt_defunct_execute();
}

static uint8_t *g_heap_buf = NULL;
static size_t g_heap_size = 4 * 1024 * 1024; /* 4 MB kernel memheap */
static uint8_t *g_page_buf = NULL;
static size_t g_page_size = 16 * 1024 * 1024; /* 16 MB buddy page pool */

static bool ptr_in_range(const void *p, const void *base, size_t len)
{
    uintptr_t a = (uintptr_t)p;
    uintptr_t lo = (uintptr_t)base;
    return a >= lo && a < lo + len;
}

static size_t get_heap_avail(void)
{
    struct rt_object_information *info = rt_object_get_information(RT_Object_Class_MemHeap);
    assert(!rt_list_isempty(&info->object_list));
    struct rt_memheap *h = (struct rt_memheap *)rt_list_entry(
        info->object_list.next, struct rt_object, list);
    return h->available_size;
}

static void dummy_entry(void *arg) { (void)arg; }

static void test_stack_allocator_routing_and_fallback(void)
{
    size_t total_pages = 0, free_before = 0, free_after = 0;
    rt_page_get_info(&total_pages, &free_before);
    size_t heap_before = get_heap_avail();

    /* 1. 128 KB and 64 KB power-of-2 stacks -> buddy page allocator */
    rt_thread_t t128 = rt_thread_create("lwp128", dummy_entry, RT_NULL, 0x20000U, 20, 10);
    rt_thread_t t64  = rt_thread_create("lwp64",  dummy_entry, RT_NULL, 0x10000U, 20, 10);
    assert(t128 != RT_NULL && t64 != RT_NULL);

#ifdef RT_THREAD_FLAG_STACK_PAGES
    if ((t128->flags & RT_THREAD_FLAG_STACK_PAGES) == 0U ||
        !ptr_in_range(t128->stack_addr, g_page_buf, g_page_size)) {
        fprintf(stderr, "FAIL: 128 KB stack did not come from buddy pages\n");
        exit(1);
    }
    if ((t64->flags & RT_THREAD_FLAG_STACK_PAGES) == 0U ||
        !ptr_in_range(t64->stack_addr, g_page_buf, g_page_size)) {
        fprintf(stderr, "FAIL: 64 KB stack did not come from buddy pages\n");
        exit(1);
    }
    rt_page_get_info(&total_pages, &free_after);
    assert(free_before - free_after == (0x20000U + 0x10000U) / ARCH_PAGE_SIZE);
    /* Heap should only lose the two TCB objects, NOT 192 KB of stacks. */
    size_t max_two_tcbs = 2 * (RT_ALIGN(sizeof(struct rt_thread), RT_ALIGN_SIZE) + 256);
    assert(heap_before - get_heap_avail() <= max_two_tcbs);
#else
    fprintf(stderr, "FAIL: RT_THREAD_FLAG_STACK_PAGES is not defined (pre-fix tree)\n");
    exit(1);
#endif

    assert(rt_thread_delete(t128) == RT_EOK);
    assert(rt_thread_delete(t64) == RT_EOK);
    harness_run_defunct();

    rt_page_get_info(&total_pages, &free_after);
    assert(free_after == free_before);
    assert(get_heap_avail() == heap_before);

    /* 2. Small stacks (< 64 KB) and non-power-of-2 large stacks (80 KB, 96 KB) -> rt_memheap */
    const rt_uint32_t heap_sizes[] = { 4096U, 16384U, 32768U, 81920U, 98304U };
    for (size_t i = 0; i < sizeof(heap_sizes) / sizeof(heap_sizes[0]); i++) {
        rt_thread_t t = rt_thread_create("heapstk", dummy_entry, RT_NULL, heap_sizes[i], 20, 10);
        assert(t != RT_NULL);
#ifdef RT_THREAD_FLAG_STACK_PAGES
        assert((t->flags & RT_THREAD_FLAG_STACK_PAGES) == 0U);
#endif
        assert(ptr_in_range(t->stack_addr, g_heap_buf, g_heap_size));
        rt_page_get_info(&total_pages, &free_after);
        assert(free_after == free_before);
        assert(rt_thread_delete(t) == RT_EOK);
        harness_run_defunct();
        assert(get_heap_avail() == heap_before);
    }

    /* 3. Buddy page exhaustion -> graceful fallback to rt_memheap, and clean free via RT_KERNEL_FREE */
    void *held[512];
    int n_held = 0;
    while (n_held < 512) {
        void *blk = rt_pages_alloc((uint32_t)rt_page_bits(0x20000U));
        if (!blk) {
            break;
        }
        held[n_held++] = blk;
    }
    assert(n_held > 0);
    assert(rt_pages_alloc((uint32_t)rt_page_bits(0x20000U)) == RT_NULL);

    rt_thread_t tfb = rt_thread_create("fallback", dummy_entry, RT_NULL, 0x20000U, 20, 10);
    assert(tfb != RT_NULL);
#ifdef RT_THREAD_FLAG_STACK_PAGES
    assert((tfb->flags & RT_THREAD_FLAG_STACK_PAGES) == 0U);
#endif
    assert(ptr_in_range(tfb->stack_addr, g_heap_buf, g_heap_size));
    assert(rt_thread_delete(tfb) == RT_EOK);
    harness_run_defunct(); /* Must call RT_KERNEL_FREE, NOT rt_pages_free! */
    assert(get_heap_avail() == heap_before);

    for (int i = 0; i < n_held; i++) {
        rt_pages_free(held[i], (uint32_t)rt_page_bits(0x20000U));
    }
    rt_page_get_info(&total_pages, &free_after);
    assert(free_after == free_before);

    puts("  PASS: stack_allocator_routing_and_fallback");
}

static void test_demonstrate_memheap_lifo_fragmentation_bug(void)
{
    /* Prove WHY allocating 128 KB stacks in rt_memheap breaks even with >95%
     * free heap (the exact O1 mechanism):
     *   1. Threads allocate 128 KB stacks interleaved with small persistent
     *      allocations (e.g. leaked rt_futex objects or long-lived kernel
     *      objects), creating fenceposts:
     *        [128K stack][64B pin][128K stack][64B pin]...
     *   2. When those threads exit, each 128 KB stack is freed in place (unable
     *      to coalesce across the pins) and prepended to free_list (LIFO).
     *   3. The next small persistent allocations carve 128 bytes out of the
     *      head of each 128 KB free hole, shrinking every hole to 130,944 B
     *      (< 128 KB) permanently while >98% of the heap still reports free! */
    size_t heap_before = get_heap_avail();
    void *stacks[128];
    void *pins[256];
    int n_stacks = 0, n_pins = 0;

    /* Phase 1: interleave 128 KB stacks with 64 B fencepost pins. */
    while (n_stacks < 128) {
        void *stk = rt_malloc(0x20000U);
        if (!stk) {
            break;
        }
        stacks[n_stacks++] = stk;
        void *pin = rt_malloc(64);
        assert(pin != NULL);
        pins[n_pins++] = pin;
    }
    assert(n_stacks >= 20);

    /* Phase 2: threads exit one by one; each freed 128 KB hole is prepended to
     * free_list head (LIFO), and a single 64 B persistent allocation right after
     * each free shrinks that hole to 130,944 B (< 128 KB) permanently because
     * the Phase-1 fenceposts block coalescing with neighbors! */
    for (int i = 0; i < n_stacks; i++) {
        rt_free(stacks[i]);
        void *pin = rt_malloc(64);
        assert(pin != NULL);
        pins[n_pins++] = pin;
    }

    size_t avail_at_oom = get_heap_avail();
    assert(rt_malloc(0x20000U) == NULL);
    assert(avail_at_oom > (heap_before * 95) / 100);
    printf("  INFO: O1 mechanism reproduced: %d x 64B pins broke 128KB rt_memheap_alloc "
           "with %zu / %zu bytes (%.1f%%) STILL FREE!\n",
           n_pins, avail_at_oom, heap_before, 100.0 * (double)avail_at_oom / (double)heap_before);

    for (int i = 0; i < n_pins; i++) {
        rt_free(pins[i]);
    }
    assert(get_heap_avail() == heap_before);
    puts("  PASS: demonstrate_memheap_lifo_fragmentation_bug");
}

struct lap_waiter {
    struct test_thread_ctrl ctrl;
    struct rt_lwp *lwp;
    int *uaddr;
};

static void *lap_waiter_fn(void *arg)
{
    struct lap_waiter *w = (struct lap_waiter *)arg;
    harness_set_current(&w->ctrl, w->lwp);
    int rc = sys_futex(w->uaddr, FUTEX_WAIT | FUTEX_PRIVATE_FLAG, 1, RT_NULL, RT_NULL, 0);
    assert(rc == 0);
    return NULL;
}

static void test_o1_regression_200_camera_laps(void)
{
    /* Simulate 200 multi-camera laps in one long-lived process:
     *   - 45 threads per lap with 128 KB stacks (just like 3 K230 cameras)
     *   - Fresh distinct-address FUTEX_WAIT/WAKE per thread (pthread_join / condvar)
     *   - Plus persistent small rt_memheap allocations interleaved between laps
     *     (simulating legitimate long-lived small kernel objects)
     * Before the fix, this exhausts contiguous 128 KB rt_memheap blocks within
     * a few dozen laps and leaks thousands of futex objects. */
    struct rt_lwp lwp;
    struct test_thread_ctrl main_ctrl = {0};
    lwp_user_object_lock_init(&lwp);
    harness_set_current(&main_ctrl, &lwp);

    size_t total_pages = 0, free_before = 0, free_after = 0;
    rt_page_get_info(&total_pages, &free_before);
    size_t heap_before = get_heap_avail();

    enum { LAPS = 200, THREADS_PER_LAP = 45 };
    int *all_futex_words = (int *)calloc((size_t)LAPS * THREADS_PER_LAP, sizeof(int));
    assert(all_futex_words != NULL);
    void *persistent[LAPS * 2];
    int n_persistent = 0;

    for (int lap = 0; lap < LAPS; lap++) {
        rt_thread_t threads[THREADS_PER_LAP];
        int *futex_words = &all_futex_words[lap * THREADS_PER_LAP];

        for (int i = 0; i < THREADS_PER_LAP; i++) {
            threads[i] = rt_thread_create("cam_thr", dummy_entry, RT_NULL, 0x20000U, 20, 10);
            if (threads[i] == RT_NULL) {
                fprintf(stderr, "FAIL: O1 reproduced at lap %d thread %d (heap avail=%zu / %zu, %.1f%% free)\n",
                        lap, i, get_heap_avail(), heap_before,
                        100.0 * (double)get_heap_avail() / (double)heap_before);
                exit(1);
            }
            futex_words[i] = 1;
            /* Simulate a thread-local futex check right after thread creation
             * (interleaving futex allocations with thread stacks, as in real O1). */
            int rc = sys_futex(&futex_words[i], FUTEX_WAIT | FUTEX_PRIVATE_FLAG,
                               0 /* mismatch -> EAGAIN */, RT_NULL, RT_NULL, 0);
            assert(rc == -EAGAIN);
        }

        /* Also exercise a real blocking FUTEX_WAIT/WAKE on a fresh address per lap */
        struct lap_waiter w = { .lwp = &lwp, .uaddr = &futex_words[lap % THREADS_PER_LAP] };
        pthread_t pth;
        assert(pthread_create(&pth, NULL, lap_waiter_fn, &w) == 0);
        harness_wait_until_waiting(&w.ctrl);
        assert(sys_futex(&futex_words[lap % THREADS_PER_LAP],
                         FUTEX_WAKE | FUTEX_PRIVATE_FLAG, 1, RT_NULL, RT_NULL, 0) == 1);
        assert(pthread_join(pth, NULL) == 0);

        /* Delete & reap all 45 threads */
        for (int i = 0; i < THREADS_PER_LAP; i++) {
            assert(rt_thread_delete(threads[i]) == RT_EOK);
        }
        harness_run_defunct();

        /* Interleave small persistent rt_memheap allocations between laps! */
        persistent[n_persistent++] = rt_malloc(64);
        assert(persistent[n_persistent - 1] != RT_NULL);
    }
    free(all_futex_words);

    /* Zero leaked futex objects in LWP trees */
    if (lwp.address_search_head != RT_NULL || lwp.object_root != RT_NULL ||
        harness_custom_obj_count() != 0) {
        fprintf(stderr, "FAIL: futex leak detected after %d laps (custom_objs=%zu)\n",
                LAPS, harness_custom_obj_count());
        exit(1);
    }

    /* Clean up our intentional persistent small pins and verify zero heap/page leaks */
    for (int i = 0; i < n_persistent; i++) {
        rt_free(persistent[i]);
    }
    rt_page_get_info(&total_pages, &free_after);
    assert(free_after == free_before);
    assert(get_heap_avail() == heap_before);

    lwp_user_object_lock_destroy(&lwp);
    puts("  PASS: o1_regression_200_camera_laps (9000 x 128KB threads, 0 failures, 0 leaks)");
}

static void test_lwp_tid_capacity_and_wrap(void)
{
    int tids[LWP_TID_MAX_NR];

    /* Allocate all LWP_TID_MAX_NR (128) slots simultaneously. */
    for (int i = 0; i < LWP_TID_MAX_NR; i++) {
        tids[i] = lwp_tid_get();
        assert(tids[i] > 0);
        lwp_tid_set_thread(tids[i], (rt_thread_t)(uintptr_t)(0x1000 + i));
        assert(lwp_tid_get_thread(tids[i]) == (rt_thread_t)(uintptr_t)(0x1000 + i));
    }
    /* Slot table full -> next allocation returns 0. */
    assert(lwp_tid_get() == 0);

    /* Release all slots and cycle well past TID_MAX (10000) wraparound. */
    for (int i = 0; i < LWP_TID_MAX_NR; i++) {
        lwp_tid_put(tids[i]);
        assert(lwp_tid_get_thread(tids[i]) == RT_NULL);
    }

    for (int round = 0; round < 100; round++) {
        for (int i = 0; i < LWP_TID_MAX_NR; i++) {
            tids[i] = lwp_tid_get();
            assert(tids[i] > 0);
        }
        assert(lwp_tid_get() == 0);
        for (int i = 0; i < LWP_TID_MAX_NR; i++) {
            lwp_tid_put(tids[i]);
        }
    }
    printf("  PASS: lwp_tid_capacity_and_wrap (%d slots x 100 wrap rounds)\n", LWP_TID_MAX_NR);
}

int main(void)
{
    /* Use an 8 MB memheap so 45 x 128 KB (~5.76 MB) threads fit on lap 0 even
     * in pre-fix HEAD, proving fragmentation causes O1 on later laps with most
     * of the heap still free. */
    g_heap_size = 8 * 1024 * 1024;
    assert(posix_memalign((void **)&g_heap_buf, 64, g_heap_size) == 0);
    assert(posix_memalign((void **)&g_page_buf, 1UL << 20, g_page_size) == 0);

    rt_region_t reg = {
        .start = (size_t)g_page_buf,
        .end = (size_t)(g_page_buf + g_page_size),
    };
    rt_page_init(reg);
    rt_system_heap_init(g_heap_buf, g_heap_buf + g_heap_size);
    assert(init_futex_system_init() == 0);

    test_lwp_tid_capacity_and_wrap();
    test_demonstrate_memheap_lifo_fragmentation_bug();
    test_o1_regression_200_camera_laps();
    test_stack_allocator_routing_and_fallback();

    free(g_page_buf);
    free(g_heap_buf);
    puts("PASS [kernel_mem]: all stack page-allocator & O1 regression checks passed");
    return 0;
}
"""


def write_common_headers(build_dir: Path, rtt_root: Path) -> None:
    (build_dir / "libc").mkdir(exist_ok=True)
    (build_dir / "libc/libc_signal.h").write_text("#pragma once\n#include <signal.h>\n")
    (build_dir / "rtconfig.h").write_text(RTCONFIG_H)
    (build_dir / "rtdebug.h").write_text(RTDEBUG_H)
    (build_dir / "rtm.h").write_text(RTM_H)
    (build_dir / "rtdbg.h").write_text(RTDBG_H)
    (build_dir / "mmu.h").write_text(MMU_H)
    (build_dir / "clock_time.h").write_text(CLOCK_TIME_H)
    (build_dir / "rthw.h").write_text(RTHW_H)
    (build_dir / "lwp_user_mm.h").write_text(LWP_USER_MM_H)
    (build_dir / "lwp.h").write_text(LWP_H)
    (build_dir / "rtthread.h").write_text(RTTHREAD_H)
    (build_dir / "harness.h").write_text(HARNESS_H)
    (build_dir / "env.c").write_text(ENV_C)
    (build_dir / "futex_tests.c").write_text(FUTEX_TESTS_C)
    (build_dir / "kernel_mem_tests.c").write_text(KERNEL_MEM_TESTS_C)

    # Minimal host adaptations: make rt_current_thread thread-local for pthreads
    # and neutralize the RISC-V wfi instruction in unused rt_thread_idle_entry().
    thread_src = (rtt_root / "src/thread.c").read_text()
    assert "extern rt_thread_t rt_current_thread;" in thread_src
    (build_dir / "thread_host.c").write_text(
        thread_src.replace(
            "extern rt_thread_t rt_current_thread;",
            "extern __thread rt_thread_t rt_current_thread;",
            1,
        )
    )
    idle_src = (rtt_root / "src/idle.c").read_text()
    assert 'asm volatile("wfi");' in idle_src
    (build_dir / "idle_host.c").write_text(
        idle_src.replace('asm volatile("wfi");', "((void)0);", 1)
    )
    (build_dir / "lwp_tid_host.c").write_text((rtt_root / "components/lwp/lwp_tid.c").read_text())

    # Read default LWP_TID_MAX_NR from Kconfig so the test checks the actual Kconfig value.
    kconfig = (rtt_root / "components/lwp/Kconfig").read_text()
    m = re.search(r"config\s+LWP_TID_MAX_NR\b.*?default\s+(\d+)", kconfig, re.S)
    assert m, "LWP_TID_MAX_NR default not found in components/lwp/Kconfig"
    tid_max_nr = int(m.group(1))
    (build_dir / "rtconfig.h").write_text(
        RTCONFIG_H.replace("#define LWP_TID_MAX_NR 128", f"#define LWP_TID_MAX_NR {tid_max_nr}")
    )


def build_and_run(rtt_root: Path, suite: str) -> int:
    cc = os.environ.get("CC", "cc")
    with tempfile.TemporaryDirectory(prefix="k230-futex-stack-test-") as tmp:
        build_dir = Path(tmp)
        write_common_headers(build_dir, rtt_root)

        common_flags = [
            cc, "-std=gnu11", "-g", "-O1", "-pthread",
            "-Wall", "-Werror",
            "-Wno-unused-function", "-Wno-unused-variable",
            "-Wno-unused-but-set-variable", "-Wno-format",
            "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
            "-I", str(build_dir),
            "-I", str(rtt_root / "include"),
            "-I", str(rtt_root / "components/lwp"),
            "-I", str(rtt_root / "src"),
        ]

        rc = 0
        if suite in ("all", "futex"):
            bin_futex = build_dir / "futex_asan"
            srcs = [
                rtt_root / "components/lwp/lwp_avl.c",
                rtt_root / "components/lwp/lwp_futex.c",
                build_dir / "thread_host.c",
                build_dir / "env.c",
                build_dir / "futex_tests.c",
            ]
            subprocess.run([*common_flags, *map(str, srcs), "-o", str(bin_futex)], check=True)
            print("=== Running futex_asan ===", flush=True)
            res = subprocess.run([str(bin_futex)], timeout=60)
            if res.returncode != 0:
                rc = res.returncode

        if suite in ("all", "mem"):
            bin_mem = build_dir / "kernel_mem"
            srcs = [
                rtt_root / "components/lwp/lwp_avl.c",
                rtt_root / "components/lwp/lwp_futex.c",
                build_dir / "lwp_tid_host.c",
                rtt_root / "components/lwp/page.c",
                rtt_root / "src/memheap.c",
                build_dir / "thread_host.c",
                build_dir / "env.c",
                build_dir / "kernel_mem_tests.c",
            ]
            subprocess.run(
                [*common_flags, "-DTEST_USE_REAL_MEMHEAP", *map(str, srcs), "-o", str(bin_mem)],
                check=True,
            )
            print("=== Running kernel_mem ===", flush=True)
            res = subprocess.run([str(bin_mem)], timeout=60)
            if res.returncode != 0:
                rc = res.returncode

        return rc


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rtt-root", type=Path, default=DEFAULT_RTT,
                        help="Path to kernel/rt-thread tree to test")
    parser.add_argument("--suite", choices=("all", "futex", "mem"), default="all")
    args = parser.parse_args()
    sys.exit(build_and_run(args.rtt_root.resolve(), args.suite))


if __name__ == "__main__":
    main()
