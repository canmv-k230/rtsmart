/* Copyright (c) 2025-2026, Canaan Bright Sight Co., Ltd
 *
 * SPDX-License-Identifier: BSD-2-Clause
 */
#include <rtthread.h>
#include <rtdevice.h>
#include <dfs_fs.h>
#include <drivers/mmcsd_core.h>

#include "ota_storage.h"

#ifndef OTA_MMC_SECTOR_SIZE
#define OTA_MMC_SECTOR_SIZE 512u
#endif

#define DBG_TAG "ota.mmc"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

static rt_device_t g_mmc_dev = RT_NULL;
static rt_uint64_t g_mmc_total_bytes = 0;

static rt_err_t ota_mmc_init(sysctl_boot_mode_e mode, struct ota_storage_info *info)
{
    char dev_name[8] = { 0 };
    int mmc_id = -1;
    rt_err_t ret;
    struct rt_device_blk_geometry geom;

    if (mode == SYSCTL_BOOT_EMMC) {
        mmc_id = 0;
    } else if (mode == SYSCTL_BOOT_SDCARD) {
        mmc_id = 1;
    } else {
        return -RT_EINVAL;
    }

    if (!g_mmc_dev) {
        rt_snprintf(dev_name, sizeof(dev_name), "sd%d", mmc_id);
        g_mmc_dev = rt_device_find(dev_name);
        if (!g_mmc_dev) {
            LOG_E("cannot find mmc device %s", dev_name);
            return -RT_ERROR;
        }

        ret = rt_device_open(g_mmc_dev, RT_DEVICE_OFLAG_RDWR);
        if ((ret != RT_EOK) && (ret != -RT_EBUSY)) {
            LOG_E("open %s failed: %d", dev_name, ret);
            g_mmc_dev = RT_NULL;
            return ret;
        }
    }

    rt_memset(&geom, 0, sizeof(geom));
    if (rt_device_control(g_mmc_dev, RT_DEVICE_CTRL_BLK_GETGEOME, &geom) == RT_EOK &&
        geom.bytes_per_sector > 0) {
        g_mmc_total_bytes = (rt_uint64_t)geom.sector_count * geom.bytes_per_sector;
    } else {
        g_mmc_total_bytes = 0;
    }

    if (info) {
        info->boot_medium = mode;
        info->page_size = OTA_MMC_SECTOR_SIZE;
        info->erase_size = OTA_MMC_SECTOR_SIZE;
        info->total_size = g_mmc_total_bytes;
        info->caps = 0;
    }

    return RT_EOK;
}

/* Byte-granular access at absolute disk offset; RMW at unaligned sector edges. */
static rt_err_t ota_mmc_rw(rt_bool_t is_write,
                           rt_uint64_t offset,
                           void *buffer,
                           rt_size_t len)
{
    const rt_uint32_t SECTOR = OTA_MMC_SECTOR_SIZE;
    rt_uint8_t tmp[OTA_MMC_SECTOR_SIZE];
    rt_uint8_t *buf = (rt_uint8_t *)buffer;
    rt_uint64_t cur_off;
    rt_uint64_t lba;
    rt_size_t sectors;
    rt_size_t done;

    if (!g_mmc_dev)
        return -RT_ERROR;

    if (!len)
        return RT_EOK;

    if (g_mmc_total_bytes &&
        (offset > g_mmc_total_bytes || (rt_uint64_t)len > g_mmc_total_bytes - offset)) {
        LOG_E("mmc %s exceeds disk size: off=0x%llx len=0x%lx total=0x%llx",
              is_write ? "write" : "read",
              (unsigned long long)offset,
              (unsigned long)len,
              (unsigned long long)g_mmc_total_bytes);
        return -RT_EINVAL;
    }

    cur_off = offset;

    /* Fast path: sector-aligned offset and length */
    if ((offset % SECTOR) == 0 && (len % SECTOR) == 0) {
        lba = offset / SECTOR;
        sectors = len / SECTOR;

        done = is_write ? rt_device_write(g_mmc_dev, (rt_off_t)lba, buf, sectors)
                        : rt_device_read(g_mmc_dev, (rt_off_t)lba, buf, sectors);
        if (done != sectors) {
            LOG_E("mmc %s failed, expect %u, done %d",
                  is_write ? "write" : "read", (unsigned int)sectors, (int)done);
            return -RT_EIO;
        }
        return RT_EOK;
    }

    /* 1) Unaligned head sector */
    if (cur_off % SECTOR) {
        rt_uint32_t head_off = (rt_uint32_t)(cur_off % SECTOR);
        rt_uint32_t head_len = SECTOR - head_off;

        if (head_len > len)
            head_len = (rt_uint32_t)len;

        lba = cur_off / SECTOR;
        if (rt_device_read(g_mmc_dev, (rt_off_t)lba, tmp, 1) != 1) {
            LOG_E("mmc read head sector failed at lba=%llu", (unsigned long long)lba);
            return -RT_EIO;
        }

        if (!is_write) {
            rt_memcpy(buf, tmp + head_off, head_len);
        } else {
            rt_memcpy(tmp + head_off, buf, head_len);
            if (rt_device_write(g_mmc_dev, (rt_off_t)lba, tmp, 1) != 1) {
                LOG_E("mmc write head sector failed at lba=%llu", (unsigned long long)lba);
                return -RT_EIO;
            }
        }

        cur_off += head_len;
        buf     += head_len;
        len     -= head_len;
    }

    /* 2) Middle whole sectors */
    if (len >= SECTOR) {
        sectors = len / SECTOR;
        lba = cur_off / SECTOR;

        done = is_write ? rt_device_write(g_mmc_dev, (rt_off_t)lba, buf, sectors)
                        : rt_device_read(g_mmc_dev, (rt_off_t)lba, buf, sectors);
        if (done != sectors) {
            LOG_E("mmc %s body failed, expect %u, done %d",
                  is_write ? "write" : "read", (unsigned int)sectors, (int)done);
            return -RT_EIO;
        }

        cur_off += (rt_uint64_t)sectors * SECTOR;
        buf     += (rt_uint64_t)sectors * SECTOR;
        len     -= (rt_uint64_t)sectors * SECTOR;
    }

    /* 3) Unaligned tail sector */
    if (len) {
        lba = cur_off / SECTOR;
        if (rt_device_read(g_mmc_dev, (rt_off_t)lba, tmp, 1) != 1) {
            LOG_E("mmc read tail sector failed at lba=%llu", (unsigned long long)lba);
            return -RT_EIO;
        }

        if (!is_write) {
            rt_memcpy(buf, tmp, len);
        } else {
            rt_memcpy(tmp, buf, len);
            if (rt_device_write(g_mmc_dev, (rt_off_t)lba, tmp, 1) != 1) {
                LOG_E("mmc write tail sector failed at lba=%llu", (unsigned long long)lba);
                return -RT_EIO;
            }
        }
    }

    return RT_EOK;
}

/*
 * Validate [rel, rel + len) against region r and return the absolute disk
 * offset of rel.
 */
static rt_err_t ota_mmc_region_abs(const struct ota_region *r, rt_uint64_t rel,
                                   rt_uint64_t len, rt_uint64_t *abs)
{
    if (!r || r->base > ~0ULL - r->size) {
        LOG_E("mmc region invalid: base=0x%llx size=0x%llx",
              r ? (unsigned long long)r->base : 0ULL,
              r ? (unsigned long long)r->size : 0ULL);
        return -RT_EINVAL;
    }
    if (rel > r->size || len > r->size - rel) {
        LOG_E("mmc access out of region: base=0x%llx rel=0x%llx len=0x%llx size=0x%llx",
              (unsigned long long)r->base, (unsigned long long)rel,
              (unsigned long long)len, (unsigned long long)r->size);
        return -RT_EINVAL;
    }

    *abs = r->base + rel;
    return RT_EOK;
}

static rt_err_t ota_mmc_read(const struct ota_region *r, rt_uint64_t rel,
                             void *buf, rt_size_t len)
{
    rt_uint64_t abs;
    rt_err_t ret = ota_mmc_region_abs(r, rel, len, &abs);

    if (ret != RT_EOK)
        return ret;
    return ota_mmc_rw(RT_FALSE, abs, buf, len);
}

static rt_err_t ota_mmc_write(const struct ota_region *r, rt_uint64_t rel,
                              const void *buf, rt_size_t len)
{
    rt_uint64_t abs;
    rt_err_t ret = ota_mmc_region_abs(r, rel, len, &abs);

    if (ret != RT_EOK)
        return ret;
    return ota_mmc_rw(RT_TRUE, abs, (void *)buf, len);
}

/*
 * MMC needs no erase before write; only validate the start. A len reaching
 * past the region end (e.g. ~0ULL) means "to the region end".
 */
static rt_err_t ota_mmc_erase(const struct ota_region *r, rt_uint64_t rel, rt_uint64_t len)
{
    rt_uint64_t abs;

    (void)len;
    if (!g_mmc_dev)
        return -RT_ERROR;
    return ota_mmc_region_abs(r, rel, 0, &abs);
}

static rt_err_t ota_mmc_sync(void)
{
    if (!g_mmc_dev)
        return -RT_ERROR;

    rt_err_t ret = rt_device_control(g_mmc_dev, RT_DEVICE_CTRL_BLK_SYNC, RT_NULL);
    /* Some block drivers return -RT_ENOSYS if they are always synchronous */
    if (ret == -RT_ENOSYS)
        return RT_EOK;
    return ret;
}

const struct ota_storage_ops ota_storage_mmc_ops = {
    .init  = ota_mmc_init,
    .read  = ota_mmc_read,
    .write = ota_mmc_write,
    .erase = ota_mmc_erase,
    .sync  = ota_mmc_sync,
};
