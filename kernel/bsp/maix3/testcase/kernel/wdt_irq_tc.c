#include <rtthread.h>
#include <rtdevice.h>
#include <drv_wdt.h>
#include "utest.h"

#define WDT_DEVICE_NAME "watchdog1"

/* The kernel owns the watchdog and its feeder thread serves it, so this must
 * not reset the board, also not with a timeout that expires during the test.
 * The handoff to processes: testcase/host/test_wdt_handoff.py and
 * wdt_handoff_board.c. */
static void wdt_kernel_owner(void)
{
    rt_device_t wdt = rt_device_find(WDT_DEVICE_NAME);
    rt_uint32_t timeout = 5;
    rt_uint64_t previous = 0, actual = 0;

    uassert_not_null(wdt);
    if (!wdt)
    {
        return;
    }

    uassert_int_equal(rt_device_control(wdt, KD_DEVICE_CTRL_WDT_GET_TIMEOUT, &previous), RT_EOK);
    uassert_int_equal(rt_device_control(wdt, KD_DEVICE_CTRL_WDT_SET_TIMEOUT, &timeout), RT_EOK);
    uassert_int_equal(rt_device_control(wdt, KD_DEVICE_CTRL_WDT_START, RT_NULL), RT_EOK);
    uassert_int_equal(rt_device_control(wdt, KD_DEVICE_CTRL_WDT_KEEPALIVE, RT_NULL), RT_EOK);
    uassert_int_equal(rt_device_control(wdt, KD_DEVICE_CTRL_WDT_GET_TIMEOUT, &actual), RT_EOK);
    uassert_in_range(actual, 5, 9);

    rt_thread_mdelay((actual + 2) * 1000);

    /* Only a process can own the watchdog. */
    uassert_int_equal(rt_device_control(wdt, KD_DEVICE_CTRL_WDT_RELEASE, RT_NULL), -EBUSY);

    timeout = previous;
    uassert_int_equal(rt_device_control(wdt, KD_DEVICE_CTRL_WDT_SET_TIMEOUT, &timeout), RT_EOK);
    uassert_int_equal(rt_device_control(wdt, KD_DEVICE_CTRL_WDT_GET_TIMEOUT, &actual), RT_EOK);
    uassert_int_equal(actual, previous);
}

static void testcase(void)
{
    UTEST_UNIT_RUN(wdt_kernel_owner);
}

static rt_err_t utest_tc_init(void)
{
    return RT_EOK;
}

static rt_err_t utest_tc_cleanup(void)
{
    return RT_EOK;
}
UTEST_TC_EXPORT(testcase, "testcases.kernel.watchdog_test", utest_tc_init, utest_tc_cleanup, 20);
