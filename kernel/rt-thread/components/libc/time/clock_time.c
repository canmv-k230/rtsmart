/*
 * Copyright (c) 2006-2018, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2012-12-08     Bernard      fix the issue of _timevalue.tv_usec initialization,
 *                             which found by Rob <rdent@iinet.net.au>
 */

#include <rthw.h>
#include <rtdevice.h>
#include <time.h>
#include "clock_time.h"
#include "lwp.h"
#include "tick.h"

/* CLOCK_REALTIME less the CPU time; interrupts off guard it, so that no
 * reader sees half of an update. */
static struct timeval _timevalue;

/* CLOCK_REALTIME now; interrupts off. */
static void realtime_read(struct timespec *tp)
{
    /* use hardware timer for microsecond precision */
    uint64_t us = cpu_ticks_us();

    tp->tv_sec  = _timevalue.tv_sec + us / MICROSECOND_PER_SECOND;
    tp->tv_nsec = (_timevalue.tv_usec + us % MICROSECOND_PER_SECOND) * 1000;
    if (tp->tv_nsec >= NANOSECOND_PER_SECOND)
    {
        tp->tv_sec += tp->tv_nsec / NANOSECOND_PER_SECOND;
        tp->tv_nsec %= NANOSECOND_PER_SECOND;
    }
}

#ifdef RT_USING_CPUTIME
/*
 * Threads in an absolute CLOCK_REALTIME sleep, on their tlist as on the
 * suspend list of an IPC object: whatever else wakes one, its timer, a
 * signal or its deletion, also takes it off. clock_settime() wakes them all
 * to measure the time left again against the new clock, as POSIX asks.
 *
 * A clock set forward past the end of a sleep ends it even if the clock is
 * set back again before the sleeper runs. So each set logs the time it
 * overwrote, and a sleeper ends if any set since it last looked overwrote a
 * time at or past its end. Between sets the clock only goes forward, so
 * that and the time now give the latest time the clock has shown during the
 * sleep. realtime_sets counts the sets; the log keeps the last
 * REALTIME_SET_LOG of them, enough unless that many land while a sleeper
 * is ready to run but not running. Interrupts off guard all three.
 */
#define REALTIME_SET_LOG 16

static rt_list_t realtime_sleepers = RT_LIST_OBJECT_INIT(realtime_sleepers);
static rt_uint32_t realtime_sets;
static struct timespec realtime_set_from[REALTIME_SET_LOG];

static void realtime_wake_sleepers(void)
{
    rt_base_t level = rt_hw_interrupt_disable();
    int woke = 0;

    while (!rt_list_isempty(&realtime_sleepers))
    {
        rt_thread_t thread = rt_list_entry(realtime_sleepers.next, struct rt_thread, tlist);

        thread->error = RT_EOK;
        if (rt_thread_resume(thread) == RT_EOK) /* takes it off the list */
            woke = 1;
        else
            rt_list_remove(&thread->tlist); /* not suspended: cannot be */
    }
    rt_hw_interrupt_enable(level);
    if (woke)
        rt_schedule();
}
#endif

static rt_tick_t clock_tick_max_safe(void)
{
    return (rt_tick_t)(RT_TICK_MAX / 2U - 1U);
}

static rt_tick_t clock_duration_to_tick(time_t second, long nsecond)
{
    rt_int64_t second_delta = second;
    rt_int64_t nsecond_delta = nsecond;
    rt_uint64_t tick;
    rt_uint64_t tick_max = clock_tick_max_safe();

    if (nsecond_delta < 0)
    {
        nsecond_delta += NANOSECOND_PER_SECOND;
        second_delta -= 1;
    }

    if (second_delta < 0)
    {
        return 0;
    }

    tick = (rt_uint64_t)second_delta * RT_TICK_PER_SECOND;
    tick += ((rt_uint64_t)nsecond_delta * RT_TICK_PER_SECOND) / NANOSECOND_PER_SECOND;

    if (tick > tick_max)
    {
        tick = tick_max;
    }

    return (rt_tick_t)tick;
}

static rt_tick_t clock_realtime_to_tick(const struct timespec *time)
{
    struct timespec tp;
    rt_int64_t second;
    rt_int64_t nsecond;

    clock_gettime(CLOCK_REALTIME, &tp);

    second = (rt_int64_t)time->tv_sec - (rt_int64_t)tp.tv_sec;
    nsecond = (rt_int64_t)time->tv_nsec - (rt_int64_t)tp.tv_nsec;

    return clock_duration_to_tick((time_t)second, (long)nsecond);
}

int clock_time_system_init()
{
    time_t time;
    rt_device_t device;

    time = 0;
    device = rt_device_find("rtc");
    if (device != RT_NULL)
    {
        /* get realtime seconds */
        rt_device_control(device, RT_DEVICE_CTRL_RTC_GET_TIME, &time);
    }

    /* use hardware timer for microsecond precision */
    uint64_t us = cpu_ticks_us();

    _timevalue.tv_usec = us % MICROSECOND_PER_SECOND;
    /*
     * The -1 pre-compensates for the fractional second carry that occurs in
     * clock_gettime(): there tv_nsec is computed as
     *   (_timevalue.tv_usec + us % 1e6) * 1000
     * which can exceed 1 second, triggering a +1 sec carry.  By subtracting
     * 1 here the two cancel out and the result matches the RTC epoch time.
     */
    _timevalue.tv_sec = time - us / MICROSECOND_PER_SECOND - 1;

    return 0;
}
INIT_COMPONENT_EXPORT(clock_time_system_init);

int clock_time_to_tick(const struct timespec *time)
{
    RT_ASSERT(time != RT_NULL);

    return (int)clock_realtime_to_tick(time);
}
RTM_EXPORT(clock_time_to_tick);

int clock_getres(clockid_t clockid, struct timespec *res)
{
    int ret = 0;

    if (res == RT_NULL)
    {
        rt_set_errno(EINVAL);
        return -RT_ERROR;
    }

    switch (clockid)
    {
    case CLOCK_REALTIME:
        res->tv_sec = 0;
        res->tv_nsec = 1000; /* microsecond resolution from hardware timer */
        break;

#ifdef RT_USING_CPUTIME
    case CLOCK_MONOTONIC:
    case CLOCK_CPUTIME_ID:
        res->tv_sec  = 0;
        res->tv_nsec = clock_cpu_getres();
        break;
#endif

    default:
        ret = -RT_ERROR;
        rt_set_errno(EINVAL);
        break;
    }

    return ret;
}
RTM_EXPORT(clock_getres);

int clock_gettime(clockid_t clockid, struct timespec *tp)
{
    int ret = 0;

    if (tp == RT_NULL)
    {
        rt_set_errno(EINVAL);
        return -RT_ERROR;
    }

    switch (clockid)
    {
    case CLOCK_REALTIME:
        {
            rt_base_t level = rt_hw_interrupt_disable();

            realtime_read(tp);
            rt_hw_interrupt_enable(level);
        }
        break;

#ifdef RT_USING_CPUTIME
    case CLOCK_MONOTONIC:
    case CLOCK_CPUTIME_ID:
        {
            double unit = 0;
            uint64_t cpu_tick;

            unit = clock_cpu_getres();
            cpu_tick = clock_cpu_gettime();

            tp->tv_sec = ((uint64_t)(cpu_tick * unit)) / NANOSECOND_PER_SECOND;
            tp->tv_nsec = ((uint64_t)(cpu_tick * unit)) % NANOSECOND_PER_SECOND;
        }
        break;
#endif
    default:
        rt_set_errno(EINVAL);
        ret = -RT_ERROR;
    }

    return ret;
}
RTM_EXPORT(clock_gettime);

int clock_settime(clockid_t clockid, const struct timespec *tp)
{
    time_t second;
    rt_device_t device;
    rt_base_t level;
    uint64_t us;

    if ((clockid != CLOCK_REALTIME) || (tp == RT_NULL))
    {
        rt_set_errno(EINVAL);

        return -RT_ERROR;
    }

    /* get second */
    second = tp->tv_sec;

    level = rt_hw_interrupt_disable();
#ifdef RT_USING_CPUTIME
    realtime_read(&realtime_set_from[realtime_sets % REALTIME_SET_LOG]);
    realtime_sets++;
#endif
    /* use hardware timer for microsecond precision */
    us = cpu_ticks_us();

    /* update timevalue */
    _timevalue.tv_usec = MICROSECOND_PER_SECOND - (us % MICROSECOND_PER_SECOND);
    _timevalue.tv_sec = second - us / MICROSECOND_PER_SECOND - 1;
    rt_hw_interrupt_enable(level);

    /* update for RTC device */
    device = rt_device_find("rtc");
    if (device != RT_NULL)
    {
        /* set realtime seconds */
        rt_device_control(device, RT_DEVICE_CTRL_RTC_SET_TIME, &second);
    }
#ifdef RT_USING_CPUTIME
    /* After the RTC, so that a thread it wakes finds both set. */
    realtime_wake_sleepers();
#endif
    if (device == RT_NULL)
        return -RT_ERROR;

    return 0;
}
RTM_EXPORT(clock_settime);

#ifdef RT_USING_CPUTIME
/* Once a sleep has slept, a leftover up to this is spun out on the CPU
 * rather than slept for another tick. */
#define NANOSLEEP_SPIN_NS 100000UL

/* Of a sleep of n ticks or more, sleep all but n / NANOSLEEP_SLOW_TICKS
 * before checking the time again (see cpu_sleep). */
#define NANOSLEEP_SLOW_TICKS 64

/* A valid duration in nanoseconds. From 2^64 ns, about 584 years, it
 * saturates rather than wrap to a short sleep. */
static uint64_t duration_ns(uint64_t sec, long nsec)
{
    if (sec >= UINT64_MAX / NANOSECOND_PER_SECOND)
        return UINT64_MAX;
    return sec * NANOSECOND_PER_SECOND + (uint64_t)nsec;
}

/* Nanoseconds in CPU-time units, rounded up so a sleep never ends early. */
static uint64_t ns_to_cpu_units(uint64_t ns)
{
    double units = (double)ns / clock_cpu_getres();
    uint64_t whole;

    if (units >= 18446744073709551615.0)
        return UINT64_MAX;
    whole = (uint64_t)units;
    return whole < units ? whole + 1 : whole;
}

/* Nanoseconds from *now to *end, 0 if *end is not later. In whole seconds and
 * nanoseconds: a double holding the time since 1970 in nanoseconds is only
 * good to 256 ns. */
static uint64_t ns_between(const struct timespec *now, const struct timespec *end)
{
    uint64_t sec;
    long nsec;

    if (end->tv_sec < now->tv_sec || (end->tv_sec == now->tv_sec && end->tv_nsec <= now->tv_nsec))
        return 0;
    sec = (uint64_t)end->tv_sec - (uint64_t)now->tv_sec; /* end is later: fits */
    nsec = end->tv_nsec - now->tv_nsec;
    if (nsec < 0)
    {
        nsec += NANOSECOND_PER_SECOND;
        sec--;
    }
    return duration_ns(sec, nsec);
}

/* CPU-time units until CLOCK_REALTIME reaches *end; 0 if it has, now or
 * before a clock_settime() logged since the set *sets (see
 * realtime_sleepers). Moves *sets on past the sets it has looked at.
 * Interrupts off. */
static uint64_t realtime_left(const struct timespec *end, rt_uint32_t *sets)
{
    struct timespec now;

    if (realtime_sets - *sets > REALTIME_SET_LOG)
        *sets = realtime_sets - REALTIME_SET_LOG; /* the older ones are lost */
    for (; *sets != realtime_sets; ++*sets)
        if (!ns_between(&realtime_set_from[*sets % REALTIME_SET_LOG], end))
            return 0;
    realtime_read(&now);
    return ns_to_cpu_units(ns_between(&now, end));
}

/* CPU-time units until the end of a sleep: the CPU time end, or, with wall,
 * the CLOCK_REALTIME time *wall, as realtime_left() measures it. Interrupts
 * off. */
static uint64_t units_left(uint64_t end, const struct timespec *wall, rt_uint32_t *sets)
{
    uint64_t now;

    if (wall)
        return realtime_left(wall, sets);
    now = clock_cpu_gettime();
    return now < end ? end - now : 0;
}

/* The CPU time ns nanoseconds from now. */
static uint64_t cpu_time_after(uint64_t ns)
{
    uint64_t now = clock_cpu_gettime(), span = ns_to_cpu_units(ns);

    return span < UINT64_MAX - now ? now + span : UINT64_MAX;
}

/*
 * Sleep tick ticks, as rt_thread_delay() does, for cpu_sleep(), which has
 * turned interrupts off as level; this turns them back on. A signal ends it
 * with -RT_EINTR, as does one already pending, and so does a request to
 * exit: exit_group() and the like wake only threads already asleep, so one
 * about to sleep again must look for it itself. A wall-clock sleep goes on
 * realtime_sleepers, for clock_settime() to end it too. Otherwise returns
 * RT_EOK.
 */
static rt_err_t cpu_delay(rt_base_t level, rt_tick_t tick, int wall)
{
    rt_thread_t thread = rt_thread_self();
    rt_err_t err;

#ifdef RT_USING_LWP
    if (thread->lwp && thread->exit_request == LWP_EXIT_REQUEST_TRIGGERED)
    {
        rt_hw_interrupt_enable(level);
        return -RT_EINTR;
    }
#endif
    /* A signal already pending fails this at once. */
    err = rt_thread_suspend_with_flag(thread, RT_INTERRUPTIBLE);
    if (err != RT_EOK)
    {
        rt_hw_interrupt_enable(level);
        return err;
    }
    if (wall)
        rt_list_insert_before(&realtime_sleepers, &thread->tlist);
    rt_timer_control(&thread->thread_timer, RT_TIMER_CTRL_SET_TIME, &tick);
    rt_timer_start(&thread->thread_timer);
    /* A signal or an exit, unless the timer or clock_settime() says
     * otherwise; set before interrupts are back on, as in rt_thread_sleep(). */
    thread->error = -RT_EINTR;
    rt_hw_interrupt_enable(level);

    rt_schedule();

    if (thread->error == -RT_ETIMEOUT)
        thread->error = RT_EOK;
    return thread->error;
}

/*
 * Sleep until the CPU time reaches end, never less; or, with wall, until
 * CLOCK_REALTIME reaches *wall, following any clock_settime() meanwhile (see
 * realtime_sleepers). Each look at the time left, and the sleep that may
 * follow it, run with interrupts off, so that no clock_settime() comes
 * between them. A sleeping thread wakes only on a tick interrupt, the first
 * anywhere from 0 to 1 tick after the call, so sleep the whole ticks the
 * time left holds, and check again after the wakeup. Ticks can run slow,
 * though: on the K230 each interrupt sets the next one a tick after it was
 * handled, not a tick after it was due. So of a long sleep leave
 * 1/NANOSLEEP_SLOW_TICKS for after a check, which keeps ticks up to that
 * much slow from carrying it past the end. Spin out a leftover up to
 * NANOSLEEP_SPIN_NS; sleep another tick for a longer one, ending up to a
 * tick late. So a loop that only sleeps wakes on a tick just short of each
 * end and still sleeps exactly. A relative sleep, even of 0, sleeps to a
 * tick first, and so yields the CPU as before; an absolute one whose end has
 * passed returns at once, as POSIX asks.
 *
 * This used to sleep the whole ticks and spin out the rest, up to a tick,
 * which took the CPU for half a tick on average from a caller that sleeps
 * at any moment, however long it asked to sleep.
 *
 * Interrupted by a signal or a request to exit before the end, it stores the
 * time left in rmtp (unless RT_NULL) and fails with EINTR.
 */
static int cpu_sleep(uint64_t end, const struct timespec *wall, int relative, struct timespec *rmtp)
{
    double unit = clock_cpu_getres(); /* nanoseconds per CPU-time unit */
    uint64_t per_tick = (uint64_t)(NANOSECOND_PER_TICK / unit + 0.5);
    uint64_t spin = (uint64_t)(NANOSLEEP_SPIN_NS / unit);
    rt_uint32_t sets = realtime_sets; /* the clock sets from here on count */
    int slept = 0;

    for (;;)
    {
        rt_base_t level = rt_hw_interrupt_disable();
        uint64_t left = units_left(end, wall, &sets), tick;
        rt_err_t err;

        if (!left && (slept || !relative))
        {
            rt_hw_interrupt_enable(level);
            break;
        }
        if (slept && left <= spin)
        {
            rt_hw_interrupt_enable(level);
            continue; /* spin: a clock set back sends it to sleep again */
        }
        tick = left / per_tick;
        tick -= tick / NANOSLEEP_SLOW_TICKS;
        if (tick == 0)
            tick = 1;
        else if (tick > clock_tick_max_safe())
            tick = clock_tick_max_safe();
        err = cpu_delay(level, (rt_tick_t)tick, wall != RT_NULL);
        slept = 1;
        if (err != -RT_EINTR)
            continue;
        level = rt_hw_interrupt_disable();
        left = units_left(end, wall, &sets);
        rt_hw_interrupt_enable(level);
        if (left)
        {
            if (rmtp)
            {
                double ns = (double)left * unit;
                uint64_t whole = ns < 18446744073709551615.0 ? (uint64_t)ns : UINT64_MAX;

                rmtp->tv_sec = whole / NANOSECOND_PER_SECOND;
                rmtp->tv_nsec = whole % NANOSECOND_PER_SECOND;
            }
            rt_set_errno(EINTR);
            return -RT_ERROR;
        }
    }
    rt_set_errno(0);
    return 0;
}
#endif

int clock_nanosleep(clockid_t clockid, int flags, const struct timespec *rqtp, struct timespec *rmtp)
{
    if (rqtp->tv_sec < 0 || rqtp->tv_nsec < 0 || rqtp->tv_nsec >= NANOSECOND_PER_SECOND)
    {
        rt_set_errno(EINVAL);
        return -RT_ERROR;
    }
#ifdef RT_USING_CPUTIME
    switch (clockid)
    {
    case CLOCK_REALTIME:
    case CLOCK_MONOTONIC:
    case CLOCK_CPUTIME_ID:
    {
        /* All three advance with the CPU-time counter. A CLOCK_MONOTONIC
         * or CLOCK_CPUTIME_ID time is a count of it, so an absolute end
         * there is a count to wait for, which a wait before the sleep
         * starts cannot push back. An absolute CLOCK_REALTIME end is checked
         * against the clock itself, which clock_settime() can move. An
         * absolute end already passed returns at once, as POSIX asks; an
         * absolute sleep has no time left to report in rmtp. */
        uint64_t ns = duration_ns(rqtp->tv_sec, rqtp->tv_nsec);

        if ((flags & TIMER_ABSTIME) != TIMER_ABSTIME)
            return cpu_sleep(cpu_time_after(ns), RT_NULL, 1, rmtp);
        if (clockid == CLOCK_REALTIME)
            return cpu_sleep(0, rqtp, 0, RT_NULL);
        return cpu_sleep(ns_to_cpu_units(ns), RT_NULL, 0, RT_NULL);
    }
    default:
        rt_set_errno(EINVAL);
        return -RT_ERROR;
    }
#else
    switch (clockid)
    {
    case CLOCK_REALTIME:
    {
        rt_tick_t tick, tick_old = rt_tick_get();
        if ((flags & TIMER_ABSTIME) == TIMER_ABSTIME)
        {
            tick = clock_realtime_to_tick(rqtp);
        }
        else
        {
            tick = clock_duration_to_tick(rqtp->tv_sec, rqtp->tv_nsec);
        }

        rt_thread_delay(tick);

        if (rt_get_errno() == -RT_EINTR)
        {
            rt_tick_t tick_now = rt_tick_get();
            if ((tick_now - tick_old) < tick)
            {
                if (rmtp)
                {
                    tick = tick - (tick_now - tick_old);
                    /* get the passed time */
                    rmtp->tv_sec = tick / RT_TICK_PER_SECOND;
                    rmtp->tv_nsec = (tick % RT_TICK_PER_SECOND) * (NANOSECOND_PER_SECOND / RT_TICK_PER_SECOND);
                }
                rt_set_errno(EINTR);
                return -RT_ERROR;
            }
            else
                rt_set_errno(0);
        }
    }
    break;
    default:
        rt_set_errno(EINVAL);
        return -RT_ERROR;
    }

    return 0;
#endif
}
RTM_EXPORT(clock_nanosleep);

int nanosleep(const struct timespec *rqtp, struct timespec *rmtp)
{
    if (rqtp->tv_sec < 0 || rqtp->tv_nsec < 0 || rqtp->tv_nsec >= NANOSECOND_PER_SECOND)
    {
        rt_set_errno(EINVAL);
        return -RT_ERROR;
    }
#ifdef RT_USING_CPUTIME
    return cpu_sleep(cpu_time_after(duration_ns(rqtp->tv_sec, rqtp->tv_nsec)), RT_NULL, 1, rmtp);
#else
    rt_tick_t tick, tick_old = rt_tick_get();
    tick = clock_duration_to_tick(rqtp->tv_sec, rqtp->tv_nsec);
    rt_thread_delay(tick);

    if (rt_get_errno() == -RT_EINTR)
    {
        rt_tick_t tick_now = rt_tick_get();
        if ((tick_now - tick_old) < tick)
        {
            if (rmtp)
            {
                tick = tick_old + tick - tick_now;
                /* get the passed time */
                rmtp->tv_sec = tick / RT_TICK_PER_SECOND;
                rmtp->tv_nsec = (tick % RT_TICK_PER_SECOND) * (NANOSECOND_PER_SECOND / RT_TICK_PER_SECOND);
            }
            rt_set_errno(EINTR);
            return -RT_ERROR;
        }
        else
            rt_set_errno(0);
    }
#endif
    return 0;
}
RTM_EXPORT(nanosleep);

static void rtthread_timer_wrapper(void *timerobj)
{
    struct timer_obj *timer;
    siginfo_t info;

    timer = (struct timer_obj *)timerobj;

    rt_memset(&info, 0, sizeof(info));
    info.si_code = SI_TIMER;
    info.si_ptr = timer->val.sival_ptr;
    lwp_kill_ext(timer->pid, timer->sigev_signo, &info);

    if (timer->reload == 0U)
    {
        timer->status = NOT_ACTIVE;
    }

    // if (timer->sigev_notify_function != RT_NULL)
    // {
    //     (timer->sigev_notify_function)(timer->val);
    // }

    timer->reload = clock_duration_to_tick(timer->interval.tv_sec, timer->interval.tv_nsec);
    rt_timer_control(&timer->timer, RT_TIMER_CTRL_SET_TIME, &(timer->reload));
}

int timer_create(clockid_t clockid, struct sigevent *evp, timer_t *timerid)
{
    static int num = 0;
    struct timer_obj *timer;
    char timername[RT_NAME_MAX] = {0};

    if (clockid > CLOCK_TAI || evp->sigev_notify != SIGEV_NONE && evp->sigev_notify != SIGEV_SIGNAL)
    {
        rt_set_errno(EINVAL);
        return -RT_ERROR;
    }

    timer = rt_malloc(sizeof(struct timer_obj));
    if (timer == RT_NULL)
    {
        rt_set_errno(ENOMEM);
        return -RT_ENOMEM;
    }

    rt_snprintf(timername, RT_NAME_MAX, "psx_tm%02d", num++);
    num %= 100;
    timer->sigev_signo = evp->sigev_signo;
    timer->pid = lwp_self()->pid;
    timer->sigev_notify_function = evp->sigev_notify_function;
    timer->val = evp->sigev_value;
    timer->interval.tv_sec = 0;
    timer->interval.tv_nsec = 0;
    timer->reload = 0U;
    timer->status = NOT_ACTIVE;

    if (evp->sigev_notify == SIGEV_NONE)
    {
        rt_timer_init(&timer->timer, timername, RT_NULL, RT_NULL, 0, RT_TIMER_FLAG_ONE_SHOT | RT_TIMER_FLAG_SOFT_TIMER);
    }
    else
    {
        rt_timer_init(&timer->timer, timername, rtthread_timer_wrapper, timer, 0, RT_TIMER_FLAG_ONE_SHOT | RT_TIMER_FLAG_SOFT_TIMER);
    }

    *timerid = (timer_t)((uintptr_t)timer >> 1);

    return RT_EOK;
}
RTM_EXPORT(timer_create);

int timer_delete(timer_t timerid)
{
    struct timer_obj *timer = (struct timer_obj *)((uintptr_t)timerid << 1);

    if (timer == RT_NULL || rt_object_get_type(&timer->timer.parent) != RT_Object_Class_Timer)
    {
        rt_set_errno(EINVAL);
        return -RT_ERROR;
    }

    if (timer->status == ACTIVE)
    {
        timer->status = NOT_ACTIVE;
        rt_timer_stop(&timer->timer);
    }
    rt_timer_detach(&timer->timer);
    rt_free(timer);
    return RT_EOK;
}
RTM_EXPORT(timer_delete);

int timer_getoverrun(timer_t timerid)
{
    struct timer_obj *timer = (struct timer_obj *)((uintptr_t)timerid << 1);
    rt_set_errno(ENOSYS);
    return -RT_ERROR;
}

int timer_gettime(timer_t timerid, struct itimerspec *its)
{
    struct timer_obj *timer = (struct timer_obj *)((uintptr_t)timerid << 1);
    rt_tick_t remaining;
    rt_uint32_t seconds, nanoseconds;

    if (timer == NULL || rt_object_get_type(&timer->timer.parent) != RT_Object_Class_Timer)
    {
        rt_set_errno(EINVAL);
        return -RT_ERROR;
    }

    if (its == NULL)
    {
        rt_set_errno(EFAULT);
        return -RT_ERROR;
    }

    if (timer->status == ACTIVE)
    {
        rt_tick_t remain_tick;

        rt_timer_control(&timer->timer, RT_TIMER_CTRL_GET_REMAIN_TIME, &remain_tick);

        /* 'remain_tick' is minimum-unit in the RT-Thread' timer,
         * so the seconds, nanoseconds will be calculated by 'remain_tick'.
         */
        remaining = remain_tick - rt_tick_get();

        /* calculate 'second' */
        seconds = remaining / RT_TICK_PER_SECOND;

        /* calculate 'nanosecond';  To avoid lost of accuracy, because "RT_TICK_PER_SECOND" maybe 100, 1000, 1024 and so on.
         *
         *        remain_tick                  millisecond                                 remain_tick * MILLISECOND_PER_SECOND
         *  ------------------------- = --------------------------  --->  millisecond = -------------------------------------------
         *    RT_TICK_PER_SECOND          MILLISECOND_PER_SECOND                                RT_TICK_PER_SECOND
         *
         *                    remain_tick * MILLISECOND_PER_SECOND                          remain_tick * MILLISECOND_PER_SECOND * MICROSECOND_PER_SECOND
         *   millisecond = ----------------------------------------  ---> nanosecond = -------------------------------------------------------------------
         *                         RT_TICK_PER_SECOND                                                           RT_TICK_PER_SECOND
         *
         */
        nanoseconds = (((remaining % RT_TICK_PER_SECOND) * MILLISECOND_PER_SECOND) * MICROSECOND_PER_SECOND) / RT_TICK_PER_SECOND;

        its->it_value.tv_sec = (rt_int32_t)seconds;
        its->it_value.tv_nsec = (rt_int32_t)nanoseconds;
    }
    else
    {
        /* Timer is disarmed */
        its->it_value.tv_sec = 0;
        its->it_value.tv_nsec = 0;
    }

    /* The interval last set by timer_settime() */
    its->it_interval = timer->interval;
    return RT_EOK;
}
RTM_EXPORT(timer_gettime);

int timer_settime(timer_t timerid, int flags, const struct itimerspec *value,
                  struct itimerspec *ovalue)
{
    struct timer_obj *timer = (struct timer_obj *)((uintptr_t)timerid << 1);
    if (timer == NULL ||
        rt_object_get_type(&timer->timer.parent) != RT_Object_Class_Timer ||
        value->it_interval.tv_nsec < 0 ||
        value->it_interval.tv_nsec >= NANOSECOND_PER_SECOND ||
        value->it_interval.tv_sec < 0 ||
        value->it_value.tv_nsec < 0 ||
        value->it_value.tv_nsec >= NANOSECOND_PER_SECOND ||
        value->it_value.tv_sec < 0)
    {
        rt_set_errno(EINVAL);
        return -RT_ERROR;
    }

    /*  Save time to expire and old reload value. */
    if (ovalue != NULL)
    {
        timer_gettime(timerid, ovalue);
    }

    /* Stop the timer if the value is 0 */
    if ((value->it_value.tv_sec == 0) && (value->it_value.tv_nsec == 0))
    {
        if (timer->status == ACTIVE)
        {
            rt_timer_stop(&timer->timer);
        }

        timer->status = NOT_ACTIVE;
        return RT_EOK;
    }
    if ((flags & TIMER_ABSTIME) == TIMER_ABSTIME)
    {
        timer->reload = clock_realtime_to_tick(&value->it_value);
    }
    else
    {
        timer->reload = clock_duration_to_tick(value->it_value.tv_sec, value->it_value.tv_nsec);
    }
    timer->interval.tv_sec = value->it_interval.tv_sec;
    timer->interval.tv_nsec = value->it_interval.tv_nsec;
    timer->value.tv_sec = value->it_value.tv_sec;
    timer->value.tv_nsec = value->it_value.tv_nsec;

    if (timer->status == ACTIVE)
    {
        rt_timer_stop(&timer->timer);
    }

    timer->status = ACTIVE;

    if ((value->it_interval.tv_sec == 0) && (value->it_interval.tv_nsec == 0))
        rt_timer_control(&timer->timer, RT_TIMER_CTRL_SET_ONESHOT, RT_NULL);
    else
        rt_timer_control(&timer->timer, RT_TIMER_CTRL_SET_PERIODIC, RT_NULL);

    rt_timer_control(&timer->timer, RT_TIMER_CTRL_SET_TIME, &(timer->reload));
    rt_timer_start(&timer->timer);

    return RT_EOK;
}
RTM_EXPORT(timer_settime);
