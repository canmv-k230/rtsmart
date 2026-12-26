/*
 * Copyright (c) 2006-2018, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2010-11-17     yi.qiu       first version
 */

#include <rtthread.h>
#include <rtm.h>

#include "dlmodule.h"

int dlclose(void *handle)
{
    struct rt_dlmodule *module;

    RT_ASSERT(handle != RT_NULL);

    module = (struct rt_dlmodule *)handle;

    rt_enter_critical();
    if (module->nref == 0)
    {
        rt_exit_critical();
        return RT_FALSE;
    }
    if (--module->nref != 0)
    {
        rt_exit_critical();
        return RT_TRUE;
    }
    rt_exit_critical();

    if (dlmodule_destroy(module) != RT_EOK)
    {
        /* Keep the last handle valid so the caller can retry close. */
        rt_enter_critical();
        module->nref++;
        rt_exit_critical();
        return RT_FALSE;
    }

    return RT_TRUE;
}
RTM_EXPORT(dlclose)
