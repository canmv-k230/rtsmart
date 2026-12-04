/* Copyright (c) 2026, Canaan Bright Sight Co., Ltd
 *
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Thin RT-Thread block device slice ("bin_ab") exposing the active slot's
 * bin_a or bin_b TOC partition when A/B /bin is present.
 */
#include <rtthread.h>
#include <rtdevice.h>
#include <errno.h>
#include "ota_storage.h"

#define DBG_TAG "ota.bin_ab"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

#define BIN_AB_SECTOR_SIZE 512u
#define CROMFS_MAGIC_STR   "CROMFSMG"

static struct rt_device g_bin_ab_dev;
static struct ota_region g_bin_ab_region;
static rt_bool_t g_bin_ab_registered = RT_FALSE;
static rt_bool_t g_bin_ab_readonly = RT_FALSE;
static const char *g_bin_ab_fstype = RT_NULL;

static rt_err_t bin_ab_init(rt_device_t dev)
{
    (void)dev;
    return ota_storage_init();
}

/* Bounds-check in sectors first so pos * 512 cannot wrap. */
static rt_bool_t bin_ab_range_ok(rt_off_t pos, rt_size_t size)
{
    rt_uint64_t total = g_bin_ab_region.size / BIN_AB_SECTOR_SIZE;

    return size && pos >= 0 && (rt_uint64_t)pos < total &&
           (rt_uint64_t)size <= total - (rt_uint64_t)pos;
}

static rt_size_t bin_ab_read(rt_device_t dev, rt_off_t pos, void *buffer, rt_size_t size)
{
    (void)dev;
    if (!bin_ab_range_ok(pos, size))
        return 0;

    if (ota_storage_region_read(&g_bin_ab_region, (rt_uint64_t)pos * BIN_AB_SECTOR_SIZE,
                                buffer, size * BIN_AB_SECTOR_SIZE) != RT_EOK)
        return 0;

    return size;
}

static rt_size_t bin_ab_write(rt_device_t dev, rt_off_t pos, const void *buffer, rt_size_t size)
{
    (void)dev;
    if (g_bin_ab_readonly) {
        rt_set_errno(-EROFS);
        return 0;
    }
    if (!bin_ab_range_ok(pos, size))
        return 0;

    if (ota_storage_region_write(&g_bin_ab_region, (rt_uint64_t)pos * BIN_AB_SECTOR_SIZE,
                                 buffer, size * BIN_AB_SECTOR_SIZE) != RT_EOK)
        return 0;

    return size;
}

static rt_err_t bin_ab_control(rt_device_t dev, int cmd, void *args)
{
    (void)dev;

    if (cmd == RT_DEVICE_CTRL_BLK_GETGEOME) {
        struct rt_device_blk_geometry *geom = (struct rt_device_blk_geometry *)args;
        if (!geom)
            return -RT_EINVAL;
        geom->bytes_per_sector = BIN_AB_SECTOR_SIZE;
        geom->block_size = BIN_AB_SECTOR_SIZE;
        geom->sector_count = (rt_uint32_t)(g_bin_ab_region.size / BIN_AB_SECTOR_SIZE);
        return RT_EOK;
    } else if (cmd == RT_DEVICE_CTRL_BLK_SYNC) {
        return ota_storage_sync();
    }

    return -RT_ENOSYS;
}

#ifdef RT_USING_DEVICE_OPS
static const struct rt_device_ops bin_ab_ops = {
    bin_ab_init,
    RT_NULL,
    RT_NULL,
    bin_ab_read,
    bin_ab_write,
    bin_ab_control,
};
#endif

/*
 * On eMMC/SD, `bin_ab` is registered read-write (serving FAT "elm"), or
 * read-only CROMFS "crom" if the image starts with "CROMFSMG" and the kernel
 * has RT_USING_DFS_CROMFS (only the SPI NOR/NAND defconfigs enable it).
 * On SPI NOR / SPI NAND, in-place random 512 B writes are invalid, so `bin_ab`
 * is registered strictly read-only and requires a CROMFS ("CROMFSMG") image
 * (backed by ota_storage_region_read(), including NAND bad-block skipping).
 */
const char *ota_bin_ab_fstype(void)
{
    return g_bin_ab_fstype;
}

rt_err_t ota_bin_ab_register(rt_uint8_t booted_slot, rt_uint64_t offset, rt_uint64_t size)
{
    struct ota_storage_info info;
    rt_uint8_t magic[8];
    rt_bool_t is_flash;
    rt_bool_t is_cromfs = RT_FALSE;
    rt_err_t ret;

    if (g_bin_ab_registered)
        return RT_EOK;
    if (size < BIN_AB_SECTOR_SIZE || offset > ~0ULL - size)
        return -RT_EINVAL;

    ret = ota_storage_get_info(&info);
    if (ret != RT_EOK)
        return ret;

    is_flash = (info.boot_medium == SYSCTL_BOOT_NORFLASH ||
                info.boot_medium == SYSCTL_BOOT_NANDFLASH);
    if (!is_flash &&
        info.boot_medium != SYSCTL_BOOT_EMMC &&
        info.boot_medium != SYSCTL_BOOT_SDCARD) {
        LOG_I("A/B /bin slice not supported on boot medium %d", info.boot_medium);
        return -RT_ENOSYS;
    }

    g_bin_ab_region.base = offset;
    g_bin_ab_region.size = size;

    rt_memset(magic, 0, sizeof(magic));
    if (ota_storage_region_read(&g_bin_ab_region, 0, magic, sizeof(magic)) == RT_EOK &&
        rt_memcmp(magic, CROMFS_MAGIC_STR, sizeof(magic)) == 0) {
        is_cromfs = RT_TRUE;
    }

    if (is_flash && !is_cromfs) {
        LOG_W("A/B /bin on flash medium %d requires a CROMFS image (magic 'CROMFSMG' not found)",
              info.boot_medium);
        return -RT_ENOSYS;
    }
#ifndef RT_USING_DFS_CROMFS
    if (is_cromfs) {
        LOG_E("A/B /bin holds a CROMFS image, but this kernel is built without RT_USING_DFS_CROMFS");
        return -RT_ENOSYS;
    }
#endif

    g_bin_ab_readonly = (is_flash || is_cromfs) ? RT_TRUE : RT_FALSE;
    g_bin_ab_fstype = is_cromfs ? "crom" : "elm";

    rt_memset(&g_bin_ab_dev, 0, sizeof(g_bin_ab_dev));
    g_bin_ab_dev.type = RT_Device_Class_Block;
#ifdef RT_USING_DEVICE_OPS
    g_bin_ab_dev.ops = &bin_ab_ops;
#else
    g_bin_ab_dev.init = bin_ab_init;
    g_bin_ab_dev.read = bin_ab_read;
    g_bin_ab_dev.write = bin_ab_write;
    g_bin_ab_dev.control = bin_ab_control;
#endif

    ret = rt_device_register(&g_bin_ab_dev, "bin_ab",
                             g_bin_ab_readonly ? RT_DEVICE_FLAG_RDONLY : RT_DEVICE_FLAG_RDWR);
    if (ret == RT_EOK) {
        g_bin_ab_registered = RT_TRUE;
        LOG_I("registered A/B /bin slice 'bin_ab' -> bin_%c (fs=%s %s off=0x%llx size=0x%llx)",
              booted_slot ? 'b' : 'a',
              g_bin_ab_fstype,
              g_bin_ab_readonly ? "ro" : "rw",
              (unsigned long long)offset,
              (unsigned long long)size);
    }
    return ret;
}
