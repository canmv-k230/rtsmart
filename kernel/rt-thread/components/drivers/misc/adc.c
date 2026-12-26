/*
 * Copyright (c) 2006-2018, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2018-05-07     aozima       the first version
 * 2018-11-16     Ernest Chen  add finsh command and update adc function
 */

#include <rtthread.h>
#include <rtdevice.h>

#include <string.h>

#define DBG_TAG "adc"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

static rt_size_t _adc_read(rt_device_t dev, rt_off_t pos, void *buffer, rt_size_t size)
{
    rt_err_t result = RT_EOK;
    rt_size_t i;
    struct rt_adc_device *adc = (struct rt_adc_device *)dev;
    rt_uint32_t *value = (rt_uint32_t *)buffer;

    for (i = 0; i < size; i += sizeof(int))
    {
        result = adc->ops->convert(adc, pos + i, value);
        if (result != RT_EOK)
        {
            return 0;
        }
        value++;
    }

    return i;
}

static rt_err_t _adc_control(rt_device_t dev, int cmd, void *args)
{
    rt_err_t result = RT_EOK;
    rt_adc_device_t adc = (struct rt_adc_device *)dev;

    if (adc->ops->enabled == RT_NULL)
    {
        return -RT_ENOSYS;
    }
    if (cmd == RT_ADC_CMD_ENABLE)
    {
        result = adc->ops->enabled(adc, (rt_uint32_t)(long)args, RT_TRUE);
    }
    else if (cmd == RT_ADC_CMD_DISABLE)
    {
        result = adc->ops->enabled(adc, (rt_uint32_t)(long)args, RT_FALSE);
    }

    return result;
}

#ifdef RT_USING_DEVICE_OPS
const static struct rt_device_ops adc_ops =
{
    RT_NULL,
    RT_NULL,
    RT_NULL,
    _adc_read,
    RT_NULL,
    _adc_control,
};
#endif

rt_err_t rt_hw_adc_register(rt_adc_device_t device, const char *name, const struct rt_adc_ops *ops, const void *user_data)
{
    rt_err_t result = RT_EOK;
    RT_ASSERT(ops != RT_NULL && ops->convert != RT_NULL);

    device->parent.type = RT_Device_Class_Miscellaneous;
    device->parent.rx_indicate = RT_NULL;
    device->parent.tx_complete = RT_NULL;

#ifdef RT_USING_DEVICE_OPS
    device->parent.ops         = &adc_ops;
#else
    device->parent.init        = RT_NULL;
    device->parent.open        = RT_NULL;
    device->parent.close       = RT_NULL;
    device->parent.read        = _adc_read;
    device->parent.write       = RT_NULL;
    device->parent.control     = _adc_control;
#endif
    device->ops = ops;
    device->parent.user_data = (void *)user_data;

    result = rt_device_register(&device->parent, name, RT_DEVICE_FLAG_RDWR);

    return result;
}

rt_uint32_t rt_adc_read(rt_adc_device_t dev, rt_uint32_t channel)
{
    rt_uint32_t value;

    RT_ASSERT(dev);

    dev->ops->convert(dev, channel, &value);

    return value;
}

rt_err_t rt_adc_enable(rt_adc_device_t dev, rt_uint32_t channel)
{
    rt_err_t result = RT_EOK;

    RT_ASSERT(dev);
    if (dev->ops->enabled != RT_NULL)
    {
        result = dev->ops->enabled(dev, channel, RT_TRUE);
    }
    else
    {
        result = -RT_ENOSYS;
    }

    return result;
}

rt_err_t rt_adc_disable(rt_adc_device_t dev, rt_uint32_t channel)
{
    rt_err_t result = RT_EOK;

    RT_ASSERT(dev);
    if (dev->ops->enabled != RT_NULL)
    {
        result = dev->ops->enabled(dev, channel, RT_FALSE);
    }
    else
    {
        result = -RT_ENOSYS;
    }

    return result;
}

#ifdef FINSH_USING_MSH
#include <msh.h>

static rt_adc_device_t adc_find(const char *name)
{
    rt_device_t dev = rt_device_find(name);

    /* Multiple unrelated device classes register as Miscellaneous. */
#ifdef RT_USING_DEVICE_OPS
    if (!dev || dev->ops != &adc_ops)
#else
    if (!dev || dev->read != _adc_read)
#endif
        return RT_NULL;
    return (rt_adc_device_t)dev;
}

static int adc(int argc, char **argv)
{
    static char selected[RT_NAME_MAX + 1];
    rt_adc_device_t dev;
    rt_uint32_t channel;
    rt_err_t result;

    if (argc != 3)
        goto usage;

    if (!strcmp(argv[1], "probe"))
    {
        selected[0] = '\0';
        if (strlen(argv[2]) > RT_NAME_MAX || !adc_find(argv[2]))
        {
            rt_kprintf("ADC device not found: %s\n", argv[2]);
            return -RT_ERROR;
        }
        rt_strncpy(selected, argv[2], RT_NAME_MAX);
        rt_kprintf("Selected ADC: %s\n", selected);
        return RT_EOK;
    }

    if (!msh_parse_u32(argv[2], &channel))
        goto usage;
    dev = selected[0] ? adc_find(selected) : RT_NULL;
    if (!dev)
    {
        rt_kprintf("Select an ADC with 'adc probe <name>' first\n");
        return -RT_ERROR;
    }
    if (!strcmp(argv[1], "read"))
    {
        rt_uint32_t value;
        /* Call ops->convert directly: rt_adc_read() discards the error status. */
        result = dev->ops->convert(dev, channel, &value);
        if (result == RT_EOK)
            rt_kprintf("%s channel %u: 0x%08x\n", selected, channel, value);
    }
    else if (!strcmp(argv[1], "enable"))
        result = rt_adc_enable(dev, channel);
    else if (!strcmp(argv[1], "disable"))
        result = rt_adc_disable(dev, channel);
    else
        goto usage;

    if (result != RT_EOK)
        rt_kprintf("ADC %s failed: %ld\n", argv[1], (long)result);
    return result;

usage:
    rt_kprintf("Usage: adc probe <name> | adc read|enable|disable <channel>\n");
    return -RT_EINVAL;
}
MSH_CMD_EXPORT(adc, probe or control an ADC channel);

#endif /* FINSH_USING_MSH */
