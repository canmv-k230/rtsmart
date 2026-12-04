/* Copyright (c) 2025-2026, Canaan Bright Sight Co., Ltd
 *
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * K230 OTA v2 SPI NOR storage backend (backed by board spinor_flash).
 */
#include <rtthread.h>

#include "ota_storage.h"

#define DBG_TAG "ota.nor"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

#ifdef BSP_USING_SPI_NOR
#include "spinor.h"

extern struct spinor_flash *board_spinor_get_flash(void);

static struct spinor_flash *g_nor_flash = RT_NULL;
static struct spinor_info   g_nor_info;

static rt_err_t ota_nor_init(sysctl_boot_mode_e mode, struct ota_storage_info *info)
{
    if (mode != SYSCTL_BOOT_NORFLASH)
        return -RT_EINVAL;

    g_nor_flash = board_spinor_get_flash();
    if (!g_nor_flash) {
        LOG_E("board SPI NOR flash not initialized");
        return -RT_ERROR;
    }

    rt_memset(&g_nor_info, 0, sizeof(g_nor_info));
    spinor_get_info(g_nor_flash, &g_nor_info);
    if (!g_nor_info.capacity || !g_nor_info.erase_size || !g_nor_info.page_size) {
        LOG_E("invalid SPI NOR geometry (cap=%u erase=%u page=%u)",
              g_nor_info.capacity, g_nor_info.erase_size, g_nor_info.page_size);
        g_nor_flash = RT_NULL;
        return -RT_EIO;
    }

    if (info) {
        info->boot_medium = mode;
        info->page_size   = g_nor_info.page_size;
        info->erase_size  = g_nor_info.erase_size;
        info->total_size  = g_nor_info.capacity;
        info->caps        = 0;
    }

    LOG_I("SPI NOR ready: %s cap=%u B erase=%u B page=%u B",
          g_nor_info.name ? g_nor_info.name : "unknown",
          g_nor_info.capacity, g_nor_info.erase_size, g_nor_info.page_size);
    return RT_EOK;
}

/*
 * Validate [rel, rel + len) against region r and the device, and return the
 * absolute flash offset of rel.
 */
static rt_err_t ota_nor_region_abs(const struct ota_region *r, rt_uint64_t rel,
                                   rt_uint64_t len, rt_uint64_t *abs)
{
    rt_uint64_t cap = g_nor_info.capacity;

    if (!r || r->base > cap || r->size > cap - r->base) {
        LOG_E("nor region outside device: base=0x%llx size=0x%llx cap=0x%llx",
              r ? (unsigned long long)r->base : 0ULL,
              r ? (unsigned long long)r->size : 0ULL, (unsigned long long)cap);
        return -RT_EINVAL;
    }
    if (rel > r->size || len > r->size - rel) {
        LOG_E("nor access out of region: rel=0x%llx len=0x%llx size=0x%llx",
              (unsigned long long)rel, (unsigned long long)len,
              (unsigned long long)r->size);
        return -RT_EINVAL;
    }

    *abs = r->base + rel;
    return RT_EOK;
}

static rt_err_t ota_nor_read(const struct ota_region *r, rt_uint64_t rel,
                             void *buf, rt_size_t len)
{
    rt_uint64_t abs;
    rt_err_t ret;

    if (!g_nor_flash)
        return -RT_ERROR;
    ret = ota_nor_region_abs(r, rel, len, &abs);
    if (ret != RT_EOK || !len)
        return ret;
    return spinor_read(g_nor_flash, (rt_uint32_t)abs, buf, len);
}

static rt_err_t ota_nor_write(const struct ota_region *r, rt_uint64_t rel,
                              const void *buf, rt_size_t len)
{
    rt_uint64_t abs;
    rt_err_t ret;

    if (!g_nor_flash)
        return -RT_ERROR;
    ret = ota_nor_region_abs(r, rel, len, &abs);
    if (ret != RT_EOK || !len)
        return ret;
    return spinor_write(g_nor_flash, (rt_uint32_t)abs, buf, len);
}

/*
 * rel must be erase-sector aligned (absolute offset). len is rounded up to
 * whole sectors; a len reaching past the region end (e.g. ~0ULL) means "to the
 * region end". The rounded range must still end inside the region.
 */
static rt_err_t ota_nor_erase(const struct ota_region *r, rt_uint64_t rel, rt_uint64_t len)
{
    rt_uint64_t erase_sz = g_nor_info.erase_size;
    rt_uint64_t abs, avail, sectors, aligned_len;
    rt_err_t ret;

    if (!g_nor_flash)
        return -RT_ERROR;
    ret = ota_nor_region_abs(r, rel, 0, &abs);
    if (ret != RT_EOK)
        return ret;
    if (abs % erase_sz) {
        LOG_E("nor erase offset 0x%llx not aligned to 0x%llx",
              (unsigned long long)abs, (unsigned long long)erase_sz);
        return -RT_EINVAL;
    }

    avail = r->size - rel;
    if (!len)
        return RT_EOK;

    if (len > avail) {
        /* "Erase to end": erase all whole sectors contained in the region, matching NAND. */
        sectors = avail / erase_sz;
        aligned_len = sectors * erase_sz;
        if (!aligned_len)
            return RT_EOK;
    } else {
        /* Overflow-safe round-up: len <= avail <= capacity here. */
        sectors = len / erase_sz + ((len % erase_sz) ? 1 : 0);
        aligned_len = sectors * erase_sz;
        if (aligned_len > avail) {
            LOG_E("nor erase would pass region end: abs=0x%llx aligned=0x%llx avail=0x%llx",
                  (unsigned long long)abs, (unsigned long long)aligned_len,
                  (unsigned long long)avail);
            return -RT_EINVAL;
        }
    }

    return spinor_erase(g_nor_flash, (rt_uint32_t)abs, (rt_size_t)aligned_len);
}

static rt_err_t ota_nor_sync(void)
{
    /* spinor_write() waits for BUSY=0 and verifies each page synchronously */
    return g_nor_flash ? RT_EOK : -RT_ERROR;
}

#else /* !BSP_USING_SPI_NOR */

static rt_err_t ota_nor_init(sysctl_boot_mode_e mode, struct ota_storage_info *info)
{
    (void)mode;
    (void)info;
    LOG_E("SPI NOR driver not enabled (BSP_USING_SPI_NOR=n)");
    return -RT_ENOSYS;
}

static rt_err_t ota_nor_read(const struct ota_region *r, rt_uint64_t rel,
                             void *buf, rt_size_t len)
{
    (void)r; (void)rel; (void)buf; (void)len;
    return -RT_ENOSYS;
}

static rt_err_t ota_nor_write(const struct ota_region *r, rt_uint64_t rel,
                              const void *buf, rt_size_t len)
{
    (void)r; (void)rel; (void)buf; (void)len;
    return -RT_ENOSYS;
}

static rt_err_t ota_nor_erase(const struct ota_region *r, rt_uint64_t rel, rt_uint64_t len)
{
    (void)r; (void)rel; (void)len;
    return -RT_ENOSYS;
}

static rt_err_t ota_nor_sync(void)
{
    return -RT_ENOSYS;
}

#endif /* BSP_USING_SPI_NOR */

const struct ota_storage_ops ota_storage_nor_ops = {
    .init  = ota_nor_init,
    .read  = ota_nor_read,
    .write = ota_nor_write,
    .erase = ota_nor_erase,
    .sync  = ota_nor_sync,
};
