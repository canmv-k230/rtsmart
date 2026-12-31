#!/usr/bin/env python3
"""Check who feeds the watchdog when its owner closes it, exits or crashes.

Compiles the production drivers/interdrv/wdt/drv_wdt.c and, if the SDK has it,
the production HAL (libs/rtsmart_hal/drivers/wdt/drv_wdt.c) against a simulated
WDT1, which counts time and resets the board, and against a small model of what
DFS and LWP do: only the last close of the shared devfs node reaches the driver,
process cleanup closes descriptors with pid 0, a finished process keeps its pid
until its parent waits for it, and execve() keeps the pid but not start_seq.
Variants: UP, SMP and the pretimeout code, which no firmware enables.

Run with python3 -B kernel/bsp/maix3/testcase/host/test_wdt_handoff.py. The
same cases on a board: wdt_handoff_board.c.
"""
from pathlib import Path
import os
import subprocess
import tempfile

BSP = Path(__file__).resolve().parents[2]
WDT = BSP / "drivers/interdrv/wdt"
HAL = BSP.parents[3] / "libs/rtsmart_hal/drivers/wdt/drv_wdt.c"

STUBS = r"""
#pragma once
#include <assert.h>
#include <errno.h>
#include <setjmp.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/types.h>

typedef int rt_err_t;
typedef int rt_bool_t;
typedef long rt_base_t;
typedef int32_t rt_int32_t;
typedef uint32_t rt_uint32_t;
typedef uint64_t rt_uint64_t;
#define RT_NULL NULL
#define RT_TRUE 1
#define RT_FALSE 0
#define RT_EOK 0
#define RT_ERROR 1
#define RT_ENOMEM 5
#define RT_EBUSY 7
#define RT_EINVAL 10
#define RT_ASSERT(x) assert(x)
#define LOG_E(...) assert(!"driver error")
#define LOG_D(...) ((void)0)
#define rt_kprintf(...) ((void)0)
#define INIT_DEVICE_EXPORT(fn)
#define RT_DEVICE_FLAG_RDWR 0x003
#define RT_DEVICE_FLAG_STANDALONE 0x008
#define RT_DEVICE_FLAG_ACTIVATED 0x010
#define RT_Device_Class_WDT 0

typedef struct rt_device *rt_device_t;
struct rt_device_ops {
    rt_err_t (*init)(rt_device_t); rt_err_t (*open)(rt_device_t, int);
    rt_err_t (*close)(rt_device_t); void *read, *write;
    rt_err_t (*control)(rt_device_t, int, void *);
};
struct rt_device {
    int type, flag; void *user_data, *rx_indicate, *tx_complete;
    const struct rt_device_ops *ops;
};
#define RT_USING_DEVICE_OPS
typedef struct rt_thread { void (*entry)(void *); void *arg; } *rt_thread_t;
struct rt_work { void (*fn)(struct rt_work *, void *); void *data; bool queued; };

/* --- lock: no recursion, and the hardware is only touched under it --- */
static bool locked;
static inline rt_base_t lock(void) { assert(!locked); locked = true; return 0; }
static inline void unlock(void) { assert(locked); locked = false; }
#ifdef RT_USING_SMP
typedef int rt_spinlock_t;
#define rt_spin_lock_init(l) ((void)(l))
#define rt_spin_lock_irqsave(l) ((void)(l), lock())
#define rt_spin_unlock_irqrestore(l, v) ((void)(l), (void)(v), unlock())
#endif
/* Nests, unlike a spinlock; UP uses it as the driver's lock. */
static int irq_off;
static inline rt_base_t rt_hw_interrupt_disable(void) {
#ifndef RT_USING_SMP
    if (!irq_off) lock();
#endif
    return irq_off++;
}
static inline void rt_hw_interrupt_enable(rt_base_t level) {
    assert(--irq_off == level);
#ifndef RT_USING_SMP
    if (!irq_off) unlock();
#endif
}

/* --- WDT1 --- */
#define ROOT_HZ 50000000u
static uint32_t hw_div = 1, hw_top, hw_latched_top;
static uint64_t hw_left;            /* clocks of ROOT_HZ */
static unsigned hw_restarts;
static bool hw_on, hw_irq_mode, hw_irq, board_reset;
static uint64_t hw_period(void) { return (1ull << (16 + hw_latched_top)) * hw_div; }
static int wdt_hw_init(void) { return 0; }
static void wdt_hw_deinit(void) { assert(!"deinit"); }
static bool wdt_hw_ready(void) { return true; }
static bool wdt_hw_uses_fix_top(void) { return true; }
static void wdt_hw_restart(void) {
    assert(locked);
    hw_latched_top = hw_top; hw_left = hw_period(); hw_irq = false; hw_restarts++;
}
static void wdt_hw_enable(void) { wdt_hw_restart(); hw_on = true; }
static void wdt_hw_set_response_mode(bool irq) { assert(locked || !hw_on); hw_irq_mode = irq; }
static void wdt_hw_set_top(uint32_t top) { assert(locked); hw_top = top; }
static uint32_t wdt_hw_get_top(void) { return hw_top; }
static uint32_t wdt_hw_counter(void) { return (uint32_t)(hw_left / hw_div); }
static bool wdt_hw_irq_pending(void) { return hw_irq; }
static void wdt_hw_clear_irq(void) { assert(locked); hw_irq = false; }

typedef int sysctl_clk_node_e;
enum { SYSCTL_CLK_ROOT_MAX = 10, SYSCTL_CLK_WDT1_CLK = 20, K230_PM_DEV_WDT1 = 1 };
static int sysctl_clk_get_leaf_parent(int leaf) { (void)leaf; return 0; }
static uint32_t sysctl_boot_get_root_clk_freq(int root) { (void)root; return ROOT_HZ; }
static uint32_t sysctl_clk_get_leaf_freq(int leaf) { (void)leaf; return ROOT_HZ / hw_div; }
static bool sysctl_clk_set_leaf_div(int leaf, int n, int d) { (void)leaf; assert(n == 1); hw_div = d; return true; }
static int k230_pm_get(int dev) { (void)dev; return 0; }
static int k230_pm_put(int dev) { (void)dev; assert(!"put"); return 0; }

/* --- LWP, IRQ and threads --- */
static pid_t current_pid;
static int lwp_getpid(void) { return current_pid; }
static int lwp_get_from_user_ex(void *dst, void *src, size_t n) { memcpy(dst, src, n); return 0; }
static int lwp_put_to_user_ex(void *dst, void *src, size_t n) { memcpy(dst, src, n); return 0; }
struct rt_lwp { int32_t finish; pid_t pid; uint64_t start_seq; };
static struct rt_lwp processes[16];
static bool pid_used[16];
static struct rt_lwp *lwp_self(void) { return current_pid ? &processes[current_pid] : NULL; }
static struct rt_lwp *lwp_from_pid(pid_t pid) {
    assert(irq_off && pid > 0 && pid < 16);
    return pid_used[pid] ? &processes[pid] : NULL;
}

static struct rt_thread feeder;
static jmp_buf feeder_sleeps;
static uint64_t feeder_ms;          /* until it runs again */
static rt_thread_t rt_thread_create(const char *name, void (*entry)(void *), void *arg, int stack, int prio, int slice) {
    (void)name; (void)stack; (void)prio; (void)slice;
    feeder.entry = entry; feeder.arg = arg; return &feeder;
}
static void rt_thread_startup(rt_thread_t t) { (void)t; }
static void rt_thread_mdelay(rt_int32_t ms) { assert(!locked && ms > 0); feeder_ms = ms; longjmp(feeder_sleeps, 1); }

static struct rt_device *watchdog;
static rt_err_t rt_device_register(rt_device_t dev, const char *name, int flag) {
    assert(!strcmp(name, "watchdog1")); dev->flag = flag; watchdog = dev; return 0;
}
static rt_err_t rt_device_unregister(rt_device_t dev) { (void)dev; assert(!"unregister"); return 0; }

static void (*irq_handler)(int, void *);
static void *irq_arg;
static inline void rt_hw_interrupt_install(int irq, void (*fn)(int, void *), void *arg, const char *name) {
    (void)irq; (void)name; irq_handler = fn; irq_arg = arg;
}
static inline void rt_hw_interrupt_umask(int irq) { (void)irq; }
static inline void rt_hw_interrupt_mask(int irq) { (void)irq; assert(!"mask"); }
static struct rt_work *work;
static inline void rt_work_init(struct rt_work *w, void (*fn)(struct rt_work *, void *), void *data) { w->fn = fn; w->data = data; work = w; }
static inline rt_err_t rt_work_submit(struct rt_work *w, int delay) { (void)delay; w->queued = true; return 0; }
#define SIGUSR2 12
static pid_t signalled;
static inline int lwp_kill(pid_t pid, int sig) { assert(sig == SIGUSR2); signalled = pid; return 0; }
"""

CASES = r"""
/* --- time: the feeder thread, the counter, then the pretimeout interrupt --- */
static void run_feeder(void) { if (!setjmp(feeder_sleeps)) feeder.entry(feeder.arg); }
static void run_ms(uint64_t ms) {
    for (; ms && !board_reset; --ms) {
        if (feeder_ms-- == 0) run_feeder();
        if (hw_left > ROOT_HZ / 1000) { hw_left -= ROOT_HZ / 1000; continue; }
        if (!hw_irq_mode || hw_irq) { board_reset = true; return; }
        hw_irq = true;
        hw_left = hw_period();
        assert(irq_handler);
        irq_handler(0, irq_arg);
    }
}
static void run_work(void) { if (work && work->queued) { work->queued = false; work->fn(work, work->data); } }

/* --- processes and the devfs node --- */
static int node_refs, device_refs;
static void as(pid_t pid) {
    assert(!pid || (pid_used[pid] && !processes[pid].finish));
    current_pid = pid;
}
static uint64_t started;
/* As lwp_new(): also a freed rt_lwp comes back at the same address. */
static void new_process(pid_t pid) {
    pid_used[pid] = true;
    processes[pid] = (struct rt_lwp){ .pid = pid, .start_seq = ++started };
}
static void node_open(void) { if (!node_refs++) device_refs++; }
/* rt_device_close(), which a process can also call without a descriptor. */
static int sys_device_close(void) {
    if (!device_refs) return -RT_ERROR;
    return --device_refs ? 0 : watchdog->ops->close(watchdog);
}
/* After an error, DFS keeps the descriptor. */
static int node_close(void) {
    assert(node_refs > 0);
    if (node_refs == 1 && sys_device_close() != 0) return -EIO;
    node_refs--;
    return 0;
}
static int control(int cmd, void *arg) { return watchdog->ops->control(watchdog, cmd, arg); }
/* lwp_free(), in the kernel's reaper thread. */
static void process_exit(pid_t pid, int descriptors, bool zombie) {
    as(0);
    while (descriptors--) node_close();
    processes[pid].finish = 1;
    pid_used[pid] = zombie;
}
/* sys_execve() closes the O_CLOEXEC descriptors of the old program first. */
static void process_exec(pid_t pid, int descriptors) {
    as(pid);
    while (descriptors--) node_close();
    processes[pid].start_seq = ++started;
}

static int start(void) { return control(KD_DEVICE_CTRL_WDT_START, NULL); }
static int feed(void) { return control(KD_DEVICE_CTRL_WDT_KEEPALIVE, NULL); }
static int release(void) { return control(KD_DEVICE_CTRL_WDT_RELEASE, NULL); }
static int set_timeout(uint32_t sec) { return control(KD_DEVICE_CTRL_WDT_SET_TIMEOUT, &sec); }
static int set_handoff(int on) { return control(KD_DEVICE_CTRL_WDT_SET_AUTO_HANDOFF, &on); }

static uint64_t get_timeout(void) {
    uint64_t sec = 0;
    assert(control(KD_DEVICE_CTRL_WDT_GET_TIMEOUT, &sec) == 0);
    return sec;
}

/* A new boot. The driver starts once, so later ones reset what it keeps. */
static void boot(void) {
    assert(!locked && !irq_off);
    for (pid_t pid = 1; pid < 16; ++pid) new_process(pid);
    as(0);
    hw_irq = board_reset = false;
    node_refs = device_refs = 0; signalled = 0; feeder_ms = 0;
    if (work) work->queued = false;
    rt_hw_wdt_init();
    kd_wdt_dev.state.auto_handoff = RT_TRUE;
    rt_base_t level = kd_wdt_runtime_lock(&kd_wdt_dev);
    kd_wdt_switch_to_kernel_locked(&kd_wdt_dev);
    kd_wdt_runtime_unlock(&kd_wdt_dev, level);
    run_ms(10);     /* the feeder thread has just gone to sleep */
}

#define APP 11
#define HELPER 12
#define OTHER 13
#define MINUTE 60000

static void own(int on) {
    boot();
    as(APP);
    node_open();
    assert(set_timeout(4) == 0 && start() == 0 && set_handoff(on) == 0);
    assert(get_timeout() >= 4 && get_timeout() < 8);
}

/* The kernel feeds with its own timeout, and the next process may own it. */
static void check_kernel_feeds(void) {
    run_ms(5 * MINUTE);
    assert(!board_reset && get_timeout() >= 20);
    if (!pid_used[OTHER]) new_process(OTHER);
    as(OTHER);
    assert(start() == 0 && set_handoff(1) == 0);
}

/* Nothing restarts the counter until it resets the board. */
static void check_expires(void) {
    static const pid_t pids[] = { 0, HELPER, OTHER, APP };
    unsigned restarts = hw_restarts;
    uint64_t left = hw_left;

    /* Before the driver looks for the owner, and after. The pid of an owner
     * that exited may be the next one that is handed out. */
    for (int later = 0; later <= 1; ++later) {
        node_open();
        for (int i = 0; i < 4; ++i) {
            if (pids[i]) new_process(pids[i]);
            as(pids[i]);
            assert(start() == -EBUSY && feed() == -EBUSY && set_timeout(60) == -EBUSY);
            assert(set_handoff(1) == -EBUSY && set_handoff(0) == -EBUSY && release() == -EBUSY);
            assert(kd_wdt_feed() == -RT_EBUSY);
            get_timeout();
        }
        node_close();
        process_exit(OTHER, 0, false);
        as(HELPER);
        assert(watchdog->ops->close(watchdog) == 0); /* sys_device_close() */
        assert(hw_restarts == restarts && hw_left == left);
        run_ms(later ? MINUTE : 500);
        left = hw_left;
    }
    assert(board_reset && hw_restarts == restarts);
}

static void default_handoff(void) {
    boot();
    check_kernel_feeds();

    own(1); run_ms(MINUTE); assert(board_reset);        /* it hangs */
    own(1); process_exit(APP, 1, false); check_kernel_feeds(); /* it crashes */
    own(1); node_close(); check_kernel_feeds();
    own(1); assert(release() == 0); check_kernel_feeds();
    own(0); assert(set_handoff(1) == 0 && release() == 0); node_close(); check_kernel_feeds();
}

static void shared_descriptor(void) {
    /* The owner releases it, or dies, while a helper has it open. */
    enum { RELEASES, DIES, ZOMBIE };
    for (int on = 0; on <= 1; ++on) {
        for (int how = RELEASES; how <= ZOMBIE; ++how) {
            own(on);
            node_open();
            if (how != RELEASES) { process_exit(APP, 1, how == ZOMBIE); }
            else { assert(release() == 0); node_close(); }
            assert(node_refs == 1);
            if (!on) { check_expires(); continue; }
            check_kernel_feeds();

            /* A replacement need not wait for the feeder thread. */
            own(1);
            node_open();
            if (how != RELEASES) { process_exit(APP, 1, how == ZOMBIE); } else { release(); node_close(); }
            as(OTHER);
            assert(start() == 0 && set_timeout(4) == 0);
        }
        /* The helper closes it last, or exits, after an owner that closed its
         * descriptor without a release: a HAL that has no such command. Only
         * the exit is known to be about the last descriptor, see below. */
        for (int exits = 0; exits <= 1; ++exits) {
            own(on);
            node_open(); node_close();
            if (exits) { process_exit(HELPER, 1, false); } else { as(HELPER); node_close(); }
            if (on && exits) { check_kernel_feeds(); continue; }
            /* The owner still runs, and may still feed. */
            as(APP); node_open();
            for (int i = 0; i < 30; ++i) { run_ms(2000); assert(!board_reset && feed() == 0); }
            process_exit(APP, 1, false);
            if (on) { check_kernel_feeds(); } else { check_expires(); }
        }

        /* A sys_device_close() by a process without a descriptor leaves the
         * owner alone: the board resets if that one hangs, whatever its policy. */
        own(on);
        unsigned restarts = hw_restarts;
        as(OTHER); assert(watchdog->ops->close(watchdog) == 0);
        assert(hw_restarts == restarts && start() == -EBUSY);
        as(APP); run_ms(2000); assert(!board_reset && feed() == 0);
        as(OTHER); assert(watchdog->ops->close(watchdog) == 0);
        run_ms(MINUTE); assert(board_reset);
    }

    /* The helper's own release, exit and close leave the owner alone. */
    own(0);
    node_open();
    as(HELPER); assert(release() == -EBUSY);
    process_exit(HELPER, 1, false);
    as(APP); assert(feed() == 0 && set_handoff(1) == 0 && set_handoff(0) == 0);
    assert(release() == 0);
    check_expires();
}

/* The owner dies while a helper has the device open, and its pid goes to the
 * next process before the driver looks for the owner. */
static void pid_reuse(void) {
    enum { IDLE, STARTS, FEEDS, SETS_TIMEOUT, SETS_HANDOFF, RELEASES, CLOSES, ACTIONS };
    for (int on = 0; on <= 1; ++on) {
        for (int action = IDLE; action < ACTIONS; ++action) {
            own(on);
            node_open();
            process_exit(APP, 1, false);
            new_process(APP);
            as(APP);
            unsigned restarts = hw_restarts;
            int taken = on ? 0 : -EBUSY;
            switch (action) {
            case STARTS: assert(start() == taken); break;
            case FEEDS: assert(feed() == taken); break;
            case SETS_TIMEOUT: assert(set_timeout(4) == taken); break;
            /* Not its watchdog yet, so not its policy either. */
            case SETS_HANDOFF: assert(set_handoff(!on) == -EBUSY); break;
            case RELEASES: assert(release() == -EBUSY); break;
            case CLOSES: node_close(); break;
            }
            if (!on) { assert(hw_restarts == restarts); check_expires(); continue; }
            if (action == STARTS || action == FEEDS || action == SETS_TIMEOUT) {
                /* It is the owner now, with a policy of its own. */
                assert(set_handoff(0) == 0 && set_handoff(1) == 0 && release() == 0);
            }
            check_kernel_feeds();
        }
    }
}

/* The next program has the pid of the owner, but neither its watchdog nor its
 * policy, also while a helper has the device open. */
static void execve_ends_ownership(void) {
    for (int shared = 0; shared <= 1; ++shared) {
        own(1); if (shared) node_open();
        process_exec(APP, 1); check_kernel_feeds();

        /* It need not wait for the feeder thread. */
        own(1); if (shared) node_open();
        process_exec(APP, 1);
        node_open();
        assert(set_handoff(0) == -EBUSY && release() == -EBUSY);
        assert(set_timeout(4) == 0 && start() == 0 && release() == 0);
        node_close(); check_kernel_feeds();

        own(0); if (shared) node_open();
        unsigned restarts = hw_restarts;
        process_exec(APP, 1);
        assert(set_handoff(1) == -EBUSY && start() == -EBUSY && hw_restarts == restarts);
        check_expires();
    }
}

/* A sys_device_close() by another process takes the device reference that the
 * last close needs. That one fails, but the watchdog does not depend on it. */
static void foreign_device_close(void) {
    for (int on = 0; on <= 1; ++on) {
        for (int dies = 0; dies <= 1; ++dies) {
            own(on);
            as(OTHER); assert(sys_device_close() == 0 && sys_device_close() == -RT_ERROR);
            as(APP); assert(feed() == 0);
            if (dies) { process_exit(APP, 1, false); }
            else { assert(release() == 0 && node_close() == -EIO); }
            if (on) { check_kernel_feeds(); } else { check_expires(); }
        }
    }
}

static void opted_out(void) {
    own(0); run_ms(MINUTE); assert(board_reset);
    own(0); process_exit(APP, 1, false); check_expires();
    own(0); process_exit(APP, 1, true); check_expires();
    own(0); node_close(); check_expires();
    own(0); assert(release() == 0); check_expires();
    own(0); assert(release() == 0); node_close(); check_expires();
    own(0); run_ms(3000); process_exit(APP, 1, false); check_expires(); /* the rest, not a new period */
}

/* 0 is refused, and does not make the caller the owner. */
static void timeouts(void) {
    boot(); as(APP); node_open();
    unsigned restarts = hw_restarts;
    assert(set_timeout(0) == -EINVAL && hw_restarts == restarts && release() == -EBUSY);
    assert(control(KD_DEVICE_CTRL_WDT_SET_TIMEOUT, NULL) == -EINVAL && control(-1, NULL) == -EINVAL);
#if !KD_WDT_ENABLE_PRETIMEOUT
    assert(control(KD_DEVICE_CTRL_WDT_GET_TIMELEFT, &restarts) == -EINVAL);
    assert(control(KD_DEVICE_CTRL_WDT_SET_PRETIMEOUT, &restarts) == -EINVAL);
#endif
    for (uint32_t sec = 1; sec <= 60; ++sec) {
        assert(set_timeout(sec) == 0 && get_timeout() >= sec);
        assert(hw_period() >= (uint64_t)sec * ROOT_HZ && hw_period() * 100 <= (uint64_t)sec * ROOT_HZ * 104);
    }
    node_close();
    check_kernel_feeds();
}

static void policy_is_the_owners(void) {
    own(0);
    unsigned restarts = hw_restarts;
    static const pid_t others[] = { 0, HELPER, OTHER };
    for (unsigned i = 0; i < 3; ++i) {
        as(others[i]);
        assert(set_handoff(1) == -EBUSY && set_handoff(0) == -EBUSY);
    }
    as(APP);
    assert(set_handoff(2) == -EINVAL && set_handoff(-1) == -EINVAL);
    assert(control(KD_DEVICE_CTRL_WDT_SET_AUTO_HANDOFF, NULL) == -EINVAL);
    assert(hw_restarts == restarts);
    node_close();
    check_expires();

    /* Before wdt_start() there is no owner whose policy it could be. */
    boot(); as(APP); node_open();
    assert(set_handoff(0) == -EBUSY && release() == -EBUSY);
    node_close();
    check_kernel_feeds();
}

#ifdef TEST_HAL
int wdt_set_timeout(uint32_t sec); int wdt_start(void); int wdt_feed(void);
int wdt_set_auto_handoff(int on); int wdt_close(void);
static bool old_kernel, close_fails;
static bool close_in_feed, fd_in_use;   /* by another thread of the process */
int hal_open(const char *path, int flags, ...) {
    assert(!strcmp(path, "/dev/watchdog1") && (flags & O_CLOEXEC));
    node_open();
    return 5;
}
int hal_close(int fd) {
    assert(fd == 5);
    if (fd_in_use) return 0;            /* the ioctl closes it when it is done */
    if (node_close() != 0) { errno = EIO; return -1; }
    return close_fails ? -1 : 0;
}
int hal_ioctl(int fd, unsigned long cmd, ...) {
    va_list args;
    assert(fd == 5);
    va_start(args, cmd);
    void *arg = va_arg(args, void *);
    va_end(args);
    bool closed = close_in_feed && (int)cmd == KD_DEVICE_CTRL_WDT_KEEPALIVE;
    if (closed) {
        close_in_feed = false; fd_in_use = true;
        assert(wdt_close() == 0);
        fd_in_use = false;
    }
    int ret = old_kernel && (int)cmd == KD_DEVICE_CTRL_WDT_RELEASE ? -RT_EINVAL : control((int)cmd, arg);
    if (closed) node_close();
    if (ret) errno = -ret;
    return ret ? -1 : 0;
}
static void hal_own(int on) {
    boot(); as(APP);
    assert(wdt_set_timeout(4) == 0 && wdt_start() == 0 && wdt_set_auto_handoff(on) == 0);
}
static void hal(void) {
    for (int shared = 0; shared <= 1; ++shared) {
        hal_own(1); if (shared) node_open();
        assert(wdt_close() == 0 && node_refs == shared); check_kernel_feeds();
        hal_own(0); if (shared) node_open();
        assert(wdt_close() == 0 && node_refs == shared); check_expires();
        hal_own(0); if (shared) node_open(); /* planned stop */
        assert(wdt_set_auto_handoff(1) == 0 && wdt_close() == 0); check_kernel_feeds();
    }
    boot(); as(APP);
    assert(wdt_close() == 0 && node_refs == 0 && wdt_set_auto_handoff(0) == -1);

    /* Not the owner: there is nothing to give up, and that is no failure. */
    hal_own(1);
    as(HELPER); node_open();
    assert(wdt_close() == 0);
    as(APP); assert(feed() == 0);
    process_exit(APP, 1, false); check_kernel_feeds();

    /* A kernel without the release command only sees the last close. wdt_close()
     * cannot tell whether this was the last one, and must not claim success. */
    old_kernel = true;
    hal_own(1); assert(wdt_close() == -1 && node_refs == 0 && wdt_close() == 0); check_kernel_feeds();
    hal_own(0); assert(wdt_close() == -1); check_expires();
    hal_own(1); node_open(); assert(wdt_close() == -1 && node_refs == 1);
    run_ms(MINUTE); assert(board_reset);
    old_kernel = false;

    /* A feed that another thread has in progress at the close may come after
     * the release. The last close hands the watchdog back then. */
    hal_own(1); close_in_feed = true;
    assert(wdt_feed() == 0 && !close_in_feed && node_refs == 0); check_kernel_feeds();
    hal_own(0); close_in_feed = true;
    assert(wdt_feed() == -1 && node_refs == 0); check_expires();
    /* With a helper there is no last close, and any later feed opens the device
     * again: both take the watchdog back. A program stops its feeding threads
     * before wdt_close(), as drv_wdt.h says. */
    for (int later = 0; later <= 1; ++later) {
        hal_own(1);
        if (later) { assert(wdt_close() == 0); } else { node_open(); close_in_feed = true; }
        assert(wdt_feed() == 0);
        as(OTHER); assert(start() == -EBUSY);
        as(APP); assert(wdt_feed() == 0 && wdt_close() == 0); check_kernel_feeds();
    }

    /* The release worked, but the descriptor could not be closed. */
    hal_own(1);
    as(OTHER); assert(sys_device_close() == 0);
    as(APP); assert(wdt_close() == -1 && wdt_close() == 0); check_kernel_feeds();

    /* A failed close is reported, once. */
    close_fails = true;
    hal_own(1); assert(wdt_close() == -1 && wdt_close() == 0);
    close_fails = false;
}
#endif

#if KD_WDT_ENABLE_PRETIMEOUT
static int set_pretimeout(uint32_t on) { return control(KD_DEVICE_CTRL_WDT_SET_PRETIMEOUT, &on); }
static uint64_t time_left(void) {
    uint64_t sec = 0;
    assert(control(KD_DEVICE_CTRL_WDT_GET_TIMELEFT, &sec) == 0);
    return sec;
}
static void run_to_interrupt(void) {
    work->queued = false;
    while (!work->queued && !board_reset) run_ms(1);
    assert(!board_reset);
}
static void pretimeout(void) {
    /* Default: the interrupt signals the owner, and the kernel takes over. */
    own(1);
    assert(set_pretimeout(1) == 0);
    run_to_interrupt(); run_work();
    assert(signalled == APP);
    check_kernel_feeds();

    /* Opted out: the interrupt is a warning, and an owner that then feeds or
     * starts has the full period and the next warning again. */
    own(0);
    assert(set_pretimeout(1) == 0);
    uint64_t timeout = get_timeout();
    for (int i = 0; i < 4; ++i) {
        unsigned restarts = hw_restarts;
        signalled = 0;
        assert(time_left() >= timeout - 1);
        run_to_interrupt(); run_work();
        assert(signalled == APP && hw_restarts == restarts);
        assert(get_timeout() == timeout && time_left() <= timeout / 2 + 1);
        run_ms(1000);
        assert(!board_reset && (i & 1 ? start() : feed()) == 0 && hw_irq_mode);
    }
    run_to_interrupt();
    run_ms(MINUTE); assert(board_reset);

    /* Once it has given up the watchdog, the late signal is not for it. */
    own(0);
    assert(set_pretimeout(1) == 0);
    run_to_interrupt();
    signalled = 0;
    assert(release() == 0); run_work();
    assert(!signalled);
    check_expires();
}
#endif

int main(void) {
    default_handoff();
    shared_descriptor();
    pid_reuse();
    execve_ends_ownership();
    foreign_device_close();
    opted_out();
    timeouts();
    policy_is_the_owners();
#ifdef TEST_HAL
    hal();
#endif
#if KD_WDT_ENABLE_PRETIMEOUT
    pretimeout();
#endif
    puts("PASS watchdog handoff");
    return 0;
}
"""


def main():
    cc = os.environ.get("CC", "cc")
    flags = ["-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
             "-Wno-missing-field-initializers", "-fsanitize=undefined", "-fno-sanitize-recover=all"]
    with tempfile.TemporaryDirectory(prefix="k230-wdt-test-") as directory:
        build = Path(directory)
        (build / "ipc").mkdir()
        (build / "stubs.h").write_text(STUBS)
        for name in ("rtdevice.h", "rtthread.h", "rtdef.h", "rtdbg.h", "lwp.h", "lwp_pid.h", "lwp_user_mm.h", "lwp_signal.h",
                     "wdt_hw.h", "sysctl_clk.h", "k230_pm.h", "ipc/workqueue.h"):
            (build / name).write_text('#include "stubs.h"\n')
        # Copies, so that their includes resolve to the stubs.
        for name in ("drv_wdt.c", "drv_wdt.h"):
            (build / name).write_text((WDT / name).read_text())
        source = build / "test.c"
        source.write_text('#include <fcntl.h>\n#include "drv_wdt.c"\n' + CASES)
        objects = []
        if HAL.exists():
            objects = [str(build / "hal.o")]
            subprocess.run([cc, *flags, "-Dopen=hal_open", "-Dclose=hal_close", "-Dioctl=hal_ioctl",
                            "-c", str(HAL), "-o", objects[0]], check=True)
            flags.append("-DTEST_HAL")
        for variant in ([], ["-DRT_USING_SMP"], ["-DKD_WDT_ENABLE_PRETIMEOUT=1", "-DRT_USING_SMP"]):
            binary = build / "test"
            subprocess.run([cc, *flags, *variant, "-I", str(build), str(source), *objects, "-o", str(binary)],
                           check=True)
            print(" ".join(variant) or "default", "hal" if objects else "no hal", flush=True)
            subprocess.run([str(binary)], check=True, timeout=60)


if __name__ == "__main__":
    main()
