/* SPDX-License-Identifier: Apache-2.0 */

#include <rtthread.h>
#include "sysctl_stc.h"
#include "utest.h"

static int stc_test_init(void)
{
    for (unsigned id = SYSCTL_STC_0; id < SYSCTL_STC_MAX; ++id) {
        sysctl_stc_config_t cfg;
        int ret = sysctl_stc_get_config(id, &cfg);

        if (ret != RT_EOK)
            return ret;
        if (cfg.mode >= SYSCTL_STC_MODE_MAX) {
            rt_kprintf("STC%u has an unsupported mode\n", id);
            return -RT_EINVAL;
        }
    }

    return RT_EOK;
}

static void check_config(sysctl_stc_id_e id, sysctl_stc_mode_e mode,
                         bool enabled, uint32_t audio_mask)
{
    sysctl_stc_config_t cfg;
    int ret = sysctl_stc_get_config(id, &cfg);

    uassert_int_equal(ret, RT_EOK);
    if (ret != RT_EOK)
        return;

    uassert_int_equal(cfg.mode, mode);
    uassert_true(cfg.enabled == enabled);
    uassert_int_equal(cfg.audio_capture_mask, audio_mask);
}

static void test_counters(void)
{
    for (unsigned id = SYSCTL_STC_0; id < SYSCTL_STC_MAX; ++id) {
        sysctl_stc_config_t saved;
        uint64_t saved_preset;
        int ret = sysctl_stc_get_config(id, &saved);

        uassert_int_equal(ret, RT_EOK);
        if (ret != RT_EOK)
            continue;
        ret = sysctl_stc_get_initial_value(id, &saved_preset);
        uassert_int_equal(ret, RT_EOK);
        if (ret != RT_EOK)
            continue;

        rt_kprintf("STC%u: preset, start/stop, mode and trigger checks\n", id);
        uassert_int_equal(sysctl_stc_disable(id), RT_EOK);
        for (unsigned mode = SYSCTL_STC_MODE_27M; mode < SYSCTL_STC_MODE_MAX; ++mode) {
            uint64_t preset = UINT64_C(0x13579bdf2468ace0) + (id << 8) + mode;
            uint64_t readback = 0;

            uassert_int_equal(sysctl_stc_set_initial_value(id, preset), RT_EOK);
            uassert_int_equal(sysctl_stc_get_initial_value(id, &readback), RT_EOK);
            uassert_true(readback == preset);
            uassert_int_equal(sysctl_stc_enable(id, mode, 0, true, false), RT_EOK);
            check_config(id, mode, true, saved.audio_capture_mask);
            uassert_int_equal(sysctl_stc_enable(id, mode, 0, false, false), RT_EOK);
            uassert_int_equal(sysctl_stc_enable(id, (mode + 1) % SYSCTL_STC_MODE_MAX,
                                               0, false, false), -RT_EBUSY);
            uassert_int_equal(sysctl_stc_enable(id, mode, 0, false, true), -RT_EBUSY);
            if (id == SYSCTL_STC_0)
                uassert_int_equal(sysctl_stc_enable_media_clock(0), -RT_EBUSY);
            uassert_int_equal(sysctl_stc_load(id), RT_EOK);
            uassert_int_equal(sysctl_stc_clear(id), RT_EOK);
            check_config(id, mode, true, saved.audio_capture_mask);
            uassert_int_equal(sysctl_stc_get_initial_value(id, &readback), RT_EOK);
            uassert_true(readback == preset);
            uassert_int_equal(sysctl_stc_disable(id), RT_EOK);
            check_config(id, mode, false, saved.audio_capture_mask);
        }

        uassert_int_equal(sysctl_stc_set_initial_value(id, saved_preset), RT_EOK);
        uassert_int_equal(sysctl_stc_enable(id, saved.mode, 0, false, false), RT_EOK);
        if (!saved.enabled)
            uassert_int_equal(sysctl_stc_disable(id), RT_EOK);
        check_config(id, saved.mode, saved.enabled, saved.audio_capture_mask);
    }
}

static void test_capture(void)
{
    sysctl_stc_config_t saved;
    uint32_t aud0 = SYSCTL_STC_AUDIO0_CAPTURE_EN;
    uint32_t aud1 = SYSCTL_STC_AUDIO1_CAPTURE_EN;
    int ret = sysctl_stc_get_config(SYSCTL_STC_0, &saved);

    uassert_int_equal(ret, RT_EOK);
    if (ret != RT_EOK)
        return;

    uassert_int_equal(sysctl_stc_set_audio_capture(aud0 | aud1, false), RT_EOK);
    uassert_int_equal(sysctl_stc_set_audio_capture(aud0, true), RT_EOK);
    check_config(SYSCTL_STC_0, saved.mode, saved.enabled, aud0);
    uassert_int_equal(sysctl_stc_set_audio_capture(aud1, true), RT_EOK);
    check_config(SYSCTL_STC_0, saved.mode, saved.enabled, aud0 | aud1);
    uassert_int_equal(sysctl_stc_set_audio_capture(aud0, false), RT_EOK);
    check_config(SYSCTL_STC_0, saved.mode, saved.enabled, aud1);
    uassert_int_equal(sysctl_stc_set_audio_capture(aud1, false), RT_EOK);
    check_config(SYSCTL_STC_0, saved.mode, saved.enabled, 0);
    uassert_int_equal(sysctl_stc_set_audio_capture(saved.audio_capture_mask, true), RT_EOK);

    /* With no active capture sources this checks idle latch reads, not events. */
    for (unsigned source = 0; source < SYSCTL_STC_CAPTURE_MAX; ++source) {
        uint64_t current = 0;
        uint64_t previous = 0;
        uint64_t one = 0;

        uassert_int_equal(sysctl_stc_read_capture(source, &current, &previous), RT_EOK);
        uassert_int_equal(sysctl_stc_read_capture(source, &one, RT_NULL), RT_EOK);
        uassert_true(one == current);
        uassert_int_equal(sysctl_stc_read_capture(source, RT_NULL, &one), RT_EOK);
        uassert_true(one == previous);
    }
    rt_kprintf("STC: checked six idle capture latches\n");
}

static void testcase(void)
{
    uassert_int_equal(sysctl_stc_enable(SYSCTL_STC_MAX, SYSCTL_STC_MODE_1M,
                                       0, false, false), -RT_EINVAL);
    uassert_int_equal(sysctl_stc_enable(SYSCTL_STC_0, SYSCTL_STC_MODE_1M,
                                       0, true, true), -RT_EINVAL);
    uassert_int_equal(sysctl_stc_read_capture(SYSCTL_STC_CAPTURE_VI0,
                                             RT_NULL, RT_NULL), -RT_EINVAL);
    UTEST_UNIT_RUN(test_counters);
    UTEST_UNIT_RUN(test_capture);
}

UTEST_TC_EXPORT(testcase, "testcases.kernel.stc_tc", stc_test_init, RT_NULL, 5);
