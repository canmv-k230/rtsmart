/* Copyright (c) 2025-2026, Canaan Bright Sight Co., Ltd
 *
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * K230 OTA v2 SPI NAND storage backend.
 *
 * Mapping (must match U-Boot SPL k230_read_spi_nand()/k230_write_spi_nand()):
 * the SPL always starts at the region base and, at every erase-block boundary,
 * skips a block whose bad-block marker is set. So logical block k of a region
 * is the k-th good block counted from region->base. This backend recomputes
 * that mapping from region->base for every access; a small cache of
 * (region base, logical block) -> physical block only shortcuts the walk and is
 * dropped whenever a block is marked bad.
 *
 * Bad-block test (must match U-Boot spinand_isbad()): OOB bytes 0 and 1 of the
 * block's first page are read raw (on-die ECC disabled, ECC status ignored);
 * the block is bad if either byte is not 0xFF. A failed read is reported as an
 * error, never as "bad". The shared spinand_block_isbad() used by UFFS is not
 * used here: it reads byte 0 with ECC on and turns read errors into "bad".
 *
 * Writes: one page staging buffer. Writes to a region must be sequential (each
 * write continues at the offset where the previous one ended). A pending
 * partial page survives unrelated reads and is flushed (padded with 0xFF) only
 * by sync(), erase(), a write to another region/offset, or a read of the same
 * physical page. A new write sequence must start page aligned.
 *
 * Failures: an erase failure marks the block bad and the erase continues with
 * the next block. A program failure marks the block bad and returns -RT_EIO;
 * callers retry the whole erase + write of the region, which then lands on the
 * next good block. The SPL writer (k230_write_spi_nand) retires blocks the same
 * way on erase and program failure, so both sides keep the same mapping.
 *
 * Locking: every access holds flash->lock, the mutex the UFFS MTD layer takes.
 */
#include <rtthread.h>

#include "ota_storage.h"

#define DBG_TAG "ota.nand"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

#ifdef BSP_USING_SPI_NAND
#include "spinand.h"

extern struct aic_spinand *board_spinand_get_flash(void);

#define OTA_NAND_MAP_CACHE_SIZE 4
#define OTA_NAND_NO_PAGE        0xFFFFFFFFu

struct ota_nand_map_ent {
    rt_bool_t   valid;
    rt_uint32_t base_blk;   /* Region start block (key) */
    rt_uint32_t lblk;       /* Logical block within the region */
    rt_uint32_t pblk;       /* Physical block holding it */
};

struct ota_nand_ctx {
    struct aic_spinand *flash;
    rt_uint32_t         page_size;
    rt_uint32_t         pages_per_block;
    rt_uint32_t         block_size;
    rt_uint32_t         total_blocks;
    rt_uint64_t         total_size;

    /*
     * Sequential write stream. While wr_active, the next write to region
     * (wr_base, wr_size) at offset wr_next continues it; wr_buf holds the
     * first wr_fill bytes of the page starting at wr_next - wr_fill.
     */
    rt_uint8_t         *wr_buf;
    rt_bool_t           wr_active;
    rt_uint64_t         wr_base;
    rt_uint64_t         wr_size;
    rt_uint64_t         wr_next;
    rt_uint32_t         wr_fill;

    rt_uint8_t         *rd_buf;

    struct ota_nand_map_ent map[OTA_NAND_MAP_CACHE_SIZE];
    rt_uint32_t         map_victim;
};

static struct ota_nand_ctx g_nand;

static void nand_lock(void)
{
    rt_mutex_take((rt_mutex_t)g_nand.flash->lock, RT_WAITING_FOREVER);
}

static void nand_unlock(void)
{
    rt_mutex_release((rt_mutex_t)g_nand.flash->lock);
}

static void nand_map_invalidate(void)
{
    rt_memset(g_nand.map, 0, sizeof(g_nand.map));
    g_nand.map_victim = 0;
}

/* Returns 1 if bad, 0 if good, -RT_EIO if the marker could not be read. */
static int ota_nand_block_isbad(rt_uint32_t blk)
{
    rt_uint8_t marker[2] = { 0, 0 };
    int ret;

    ret = spinand_read_oob_raw(g_nand.flash, blk * g_nand.pages_per_block, 0,
                               marker, sizeof(marker));
    if (ret != SPINAND_SUCCESS) {
        LOG_E("bad-block marker read of block %u failed (%d)", blk, ret);
        return -RT_EIO;
    }

    return (marker[0] != 0xFF || marker[1] != 0xFF) ? 1 : 0;
}

/*
 * Mark blk bad and confirm that the marker now reads as bad, since the SPL
 * decides by the marker alone. The driver's markbad API comes first; it gives
 * up without writing when its ECC-on read of page 0 fails, which is typical
 * right after a failed erase or program, so fall back to a raw marker write
 * that needs neither a clean read nor a working erase.
 */
static rt_err_t nand_markbad_locked(rt_uint32_t blk)
{
    nand_map_invalidate();

    (void)spinand_block_markbad(g_nand.flash, (rt_uint16_t)blk);
    if (ota_nand_block_isbad(blk) == 1) {
        LOG_W("marked NAND block %u bad", blk);
        return RT_EOK;
    }

    (void)spinand_markbad_raw(g_nand.flash, (rt_uint16_t)blk);
    if (ota_nand_block_isbad(blk) == 1) {
        LOG_W("marked NAND block %u bad (raw marker)", blk);
        return RT_EOK;
    }

    LOG_E("could not mark NAND block %u bad; the SPL would still use it", blk);
    return -RT_EIO;
}

/* Advance *blk to the first good block in [*blk, end_blk). */
static rt_err_t nand_skip_bad_locked(rt_uint32_t *blk, rt_uint32_t end_blk)
{
    while (*blk < end_blk) {
        int bad = ota_nand_block_isbad(*blk);

        if (bad < 0)
            return -RT_EIO;
        if (!bad)
            return RT_EOK;
        LOG_D("skipping bad NAND block %u", *blk);
        (*blk)++;
    }

    return -RT_EFULL;
}

/*
 * Physical block of logical block lblk of the region [base_blk, end_blk):
 * the lblk-th good block counted from base_blk (0-based).
 */
static rt_err_t nand_map_block_locked(rt_uint32_t base_blk, rt_uint32_t end_blk,
                                      rt_uint32_t lblk, rt_uint32_t *pblk)
{
    struct ota_nand_map_ent *hit = RT_NULL;
    rt_uint32_t cur_l, cur_p;
    rt_err_t ret;
    int i;

    for (i = 0; i < OTA_NAND_MAP_CACHE_SIZE; i++) {
        if (g_nand.map[i].valid && g_nand.map[i].base_blk == base_blk) {
            hit = &g_nand.map[i];
            break;
        }
    }

    if (hit && hit->lblk <= lblk) {
        cur_l = hit->lblk;
        cur_p = hit->pblk;
        if (cur_p >= end_blk)
            return -RT_EFULL;
    } else {
        cur_l = 0;
        cur_p = base_blk;
        ret = nand_skip_bad_locked(&cur_p, end_blk);
        if (ret != RT_EOK)
            return ret;
    }

    while (cur_l < lblk) {
        cur_p++;
        ret = nand_skip_bad_locked(&cur_p, end_blk);
        if (ret != RT_EOK)
            return ret;
        cur_l++;
    }

    if (!hit) {
        hit = &g_nand.map[g_nand.map_victim];
        g_nand.map_victim = (g_nand.map_victim + 1) % OTA_NAND_MAP_CACHE_SIZE;
    }
    hit->valid    = RT_TRUE;
    hit->base_blk = base_blk;
    hit->lblk     = cur_l;
    hit->pblk     = cur_p;

    *pblk = cur_p;
    return RT_EOK;
}

/* Validate a region and convert it to whole erase blocks [base_blk, end_blk). */
static rt_err_t nand_region_blocks(const struct ota_region *r,
                                   rt_uint32_t *base_blk, rt_uint32_t *end_blk)
{
    if (!g_nand.flash)
        return -RT_ERROR;
    if (!r || !r->size || r->base >= g_nand.total_size ||
        r->size > g_nand.total_size - r->base) {
        LOG_E("nand region outside device: base=0x%llx size=0x%llx",
              r ? (unsigned long long)r->base : 0ULL,
              r ? (unsigned long long)r->size : 0ULL);
        return -RT_EINVAL;
    }
    if (r->base % g_nand.block_size) {
        /* The SPL writer rejects such regions and the skip rule assumes it. */
        LOG_E("nand region base 0x%llx not erase-block aligned (0x%x)",
              (unsigned long long)r->base, g_nand.block_size);
        return -RT_EINVAL;
    }

    *base_blk = (rt_uint32_t)(r->base / g_nand.block_size);
    /* Only whole blocks inside the region are used, like the SPL writer. */
    *end_blk = (rt_uint32_t)((r->base + r->size) / g_nand.block_size);
    return RT_EOK;
}

static rt_err_t nand_region_page_locked(const struct ota_region *r, rt_uint64_t rel,
                                        rt_uint32_t *page)
{
    rt_uint32_t base_blk, end_blk, pblk;
    rt_err_t ret;

    ret = nand_region_blocks(r, &base_blk, &end_blk);
    if (ret != RT_EOK)
        return ret;
    ret = nand_map_block_locked(base_blk, end_blk,
                                (rt_uint32_t)(rel / g_nand.block_size), &pblk);
    if (ret != RT_EOK)
        return ret;

    *page = pblk * g_nand.pages_per_block +
            (rt_uint32_t)((rel % g_nand.block_size) / g_nand.page_size);
    return RT_EOK;
}

static void nand_write_reset(void)
{
    g_nand.wr_active = RT_FALSE;
    g_nand.wr_fill   = 0;
}

/* Program one full page at page-aligned offset rel of region r. */
static rt_err_t nand_program_locked(const struct ota_region *r, rt_uint64_t rel,
                                    const rt_uint8_t *buf)
{
    rt_uint32_t page;
    rt_err_t ret;

    ret = nand_region_page_locked(r, rel, &page);
    if (ret != RT_EOK) {
        if (ret == -RT_EFULL)
            LOG_E("nand region base=0x%llx has no good block for offset 0x%llx",
                  (unsigned long long)r->base, (unsigned long long)rel);
        return ret;
    }

    if (spinand_write_page(g_nand.flash, page, buf, g_nand.page_size,
                           RT_NULL, 0) != SPINAND_SUCCESS) {
        rt_uint32_t blk = page / g_nand.pages_per_block;

        LOG_E("nand program of page %u failed; retiring block %u", page, blk);
        (void)nand_markbad_locked(blk);
        return -RT_EIO;
    }

    return RT_EOK;
}

/* Program the pending partial page (padded with 0xFF) and end the stream. */
static rt_err_t nand_flush_locked(void)
{
    struct ota_region r;
    rt_uint64_t page_rel;
    rt_err_t ret;

    if (!g_nand.wr_active || g_nand.wr_fill == 0) {
        nand_write_reset();
        return RT_EOK;
    }

    rt_memset(g_nand.wr_buf + g_nand.wr_fill, 0xFF,
              g_nand.page_size - g_nand.wr_fill);
    r.base   = g_nand.wr_base;
    r.size   = g_nand.wr_size;
    page_rel = g_nand.wr_next - g_nand.wr_fill;

    ret = nand_program_locked(&r, page_rel, g_nand.wr_buf);
    nand_write_reset();
    return ret;
}

/* Physical page of the pending partial page, or OTA_NAND_NO_PAGE. */
static rt_uint32_t nand_pending_page_locked(void)
{
    struct ota_region r;
    rt_uint32_t page;

    if (!g_nand.wr_active || g_nand.wr_fill == 0)
        return OTA_NAND_NO_PAGE;

    r.base = g_nand.wr_base;
    r.size = g_nand.wr_size;
    if (nand_region_page_locked(&r, g_nand.wr_next - g_nand.wr_fill, &page) != RT_EOK)
        return OTA_NAND_NO_PAGE; /* Unmappable: cannot alias anything; flush reports it */
    return page;
}

static rt_err_t ota_nand_init(sysctl_boot_mode_e mode, struct ota_storage_info *info)
{
    struct aic_spinand *flash;
    rt_uint32_t page_size;

    if (mode != SYSCTL_BOOT_NANDFLASH)
        return -RT_EINVAL;

    flash = board_spinand_get_flash();
    if (!flash || !flash->IsInited || !flash->info || !flash->lock) {
        LOG_E("board SPI NAND flash not initialized");
        return -RT_ERROR;
    }

    page_size = flash->info->page_size;
    if (!page_size || !flash->info->pages_per_eraseblock ||
        !flash->info->block_per_lun || flash->info->oob_size < 2) {
        LOG_E("invalid SPI NAND geometry");
        return -RT_EIO;
    }

    if (g_nand.wr_buf && g_nand.page_size != page_size) {
        rt_free(g_nand.wr_buf);
        rt_free(g_nand.rd_buf);
        g_nand.wr_buf = RT_NULL;
        g_nand.rd_buf = RT_NULL;
    }
    if (!g_nand.wr_buf)
        g_nand.wr_buf = (rt_uint8_t *)rt_malloc(page_size);
    if (!g_nand.rd_buf)
        g_nand.rd_buf = (rt_uint8_t *)rt_malloc(page_size);
    if (!g_nand.wr_buf || !g_nand.rd_buf) {
        rt_free(g_nand.wr_buf);
        rt_free(g_nand.rd_buf);
        g_nand.wr_buf = RT_NULL;
        g_nand.rd_buf = RT_NULL;
        return -RT_ENOMEM;
    }

    g_nand.flash           = flash;
    g_nand.page_size       = page_size;
    g_nand.pages_per_block = flash->info->pages_per_eraseblock;
    g_nand.block_size      = g_nand.page_size * g_nand.pages_per_block;
    g_nand.total_blocks    = flash->info->block_per_lun;
    g_nand.total_size      = (rt_uint64_t)g_nand.block_size * g_nand.total_blocks;
    nand_write_reset();
    nand_map_invalidate();

    if (info) {
        info->boot_medium = mode;
        info->page_size   = g_nand.page_size;
        info->erase_size  = g_nand.block_size;
        info->total_size  = g_nand.total_size;
        info->caps        = OTA_STORAGE_CAP_BAD_BLOCK;
    }

    LOG_I("SPI NAND ready: %s cap=%llu B blk=%u B page=%u B",
          flash->info->sz_description ? flash->info->sz_description : "unknown",
          (unsigned long long)g_nand.total_size,
          g_nand.block_size, g_nand.page_size);
    return RT_EOK;
}

/*
 * Erase ceil(len / block) good blocks starting at logical block rel / block.
 * A len reaching past the region end (e.g. ~0ULL) means "to the region end":
 * every remaining good block is erased and running out is not an error.
 */
static rt_err_t ota_nand_erase(const struct ota_region *r, rt_uint64_t rel, rt_uint64_t len)
{
    rt_uint32_t base_blk, end_blk, blk;
    rt_uint64_t avail, need, erased = 0;
    rt_bool_t to_end;
    rt_err_t ret;

    ret = nand_region_blocks(r, &base_blk, &end_blk);
    if (ret != RT_EOK)
        return ret;
    if ((rel % g_nand.block_size) != 0 || rel > r->size) {
        LOG_E("nand erase invalid: rel=0x%llx size=0x%llx blk=0x%x",
              (unsigned long long)rel, (unsigned long long)r->size, g_nand.block_size);
        return -RT_EINVAL;
    }
    if (!len)
        return RT_EOK;

    avail  = r->size - rel;
    to_end = (len > avail) ? RT_TRUE : RT_FALSE;
    need   = to_end ? ~0ULL
                    : len / g_nand.block_size + ((len % g_nand.block_size) ? 1 : 0);

    nand_lock();

    ret = nand_flush_locked();
    nand_map_invalidate();
    if (ret != RT_EOK)
        goto out;

    ret = nand_map_block_locked(base_blk, end_blk,
                                (rt_uint32_t)(rel / g_nand.block_size), &blk);
    if (ret == -RT_EFULL && to_end) {
        ret = RT_EOK; /* No good block left before the region end */
        goto out;
    }
    if (ret != RT_EOK)
        goto out;

    while (erased < need) {
        int bad;

        if (blk >= end_blk) {
            if (!to_end) {
                LOG_E("nand erase ran out of good blocks (erased=%llu need=%llu end_blk=%u)",
                      (unsigned long long)erased, (unsigned long long)need, end_blk);
                ret = -RT_EFULL;
            }
            break;
        }

        bad = ota_nand_block_isbad(blk);
        if (bad < 0) {
            ret = -RT_EIO;
            break;
        }
        if (bad) {
            blk++;
            continue;
        }

        if (spinand_block_erase(g_nand.flash, (rt_uint16_t)blk) != SPINAND_SUCCESS) {
            LOG_W("nand erase of block %u failed; marking bad", blk);
            ret = nand_markbad_locked(blk);
            if (ret != RT_EOK)
                break;
            blk++;
            continue;
        }

        erased++;
        blk++;
    }

out:
    nand_unlock();
    return ret;
}

static rt_err_t ota_nand_write(const struct ota_region *r, rt_uint64_t rel,
                               const void *buf, rt_size_t len)
{
    const rt_uint8_t *src = (const rt_uint8_t *)buf;
    rt_uint32_t base_blk, end_blk;
    rt_size_t left = len;
    rt_err_t ret;

    ret = nand_region_blocks(r, &base_blk, &end_blk);
    if (ret != RT_EOK)
        return ret;
    if (rel > r->size || (rt_uint64_t)len > r->size - rel) {
        LOG_E("nand write out of region: rel=0x%llx len=0x%lx size=0x%llx",
              (unsigned long long)rel, (unsigned long)len, (unsigned long long)r->size);
        return -RT_EINVAL;
    }
    if (!len)
        return RT_EOK;

    nand_lock();

    if (!g_nand.wr_active || g_nand.wr_base != r->base ||
        g_nand.wr_size != r->size || g_nand.wr_next != rel) {
        ret = nand_flush_locked();
        if (ret != RT_EOK)
            goto out;
        if ((rel % g_nand.page_size) != 0) {
            LOG_E("nand write at 0x%llx neither continues the stream nor is page aligned",
                  (unsigned long long)rel);
            ret = -RT_EINVAL;
            goto out;
        }
        g_nand.wr_active = RT_TRUE;
        g_nand.wr_base   = r->base;
        g_nand.wr_size   = r->size;
        g_nand.wr_next   = rel;
        g_nand.wr_fill   = 0;
    }

    while (left > 0) {
        rt_size_t copy;

        if (g_nand.wr_fill == 0 && left >= g_nand.page_size) {
            ret = nand_program_locked(r, g_nand.wr_next, src);
            if (ret != RT_EOK)
                goto fail;
            src  += g_nand.page_size;
            left -= g_nand.page_size;
            g_nand.wr_next += g_nand.page_size;
            continue;
        }

        copy = g_nand.page_size - g_nand.wr_fill;
        if (copy > left)
            copy = left;
        rt_memcpy(g_nand.wr_buf + g_nand.wr_fill, src, copy);
        g_nand.wr_fill += (rt_uint32_t)copy;
        g_nand.wr_next += copy;
        src  += copy;
        left -= copy;

        if (g_nand.wr_fill == g_nand.page_size) {
            g_nand.wr_fill = 0;
            ret = nand_program_locked(r, g_nand.wr_next - g_nand.page_size, g_nand.wr_buf);
            if (ret != RT_EOK)
                goto fail;
        }
    }
    goto out;

fail:
    nand_write_reset();
out:
    nand_unlock();
    return ret;
}

static rt_err_t ota_nand_read(const struct ota_region *r, rt_uint64_t rel,
                              void *buf, rt_size_t len)
{
    rt_uint8_t *dst = (rt_uint8_t *)buf;
    rt_uint32_t base_blk, end_blk, pending;
    rt_size_t left = len;
    rt_err_t ret;

    ret = nand_region_blocks(r, &base_blk, &end_blk);
    if (ret != RT_EOK)
        return ret;
    if (rel > r->size || (rt_uint64_t)len > r->size - rel) {
        LOG_E("nand read out of region: rel=0x%llx len=0x%lx size=0x%llx",
              (unsigned long long)rel, (unsigned long)len, (unsigned long long)r->size);
        return -RT_EINVAL;
    }
    if (!len)
        return RT_EOK;

    nand_lock();

    pending = nand_pending_page_locked();

    while (left > 0) {
        rt_uint32_t in_page = (rt_uint32_t)(rel % g_nand.page_size);
        rt_size_t copy = g_nand.page_size - in_page;
        rt_uint32_t page;

        if (copy > left)
            copy = left;

        ret = nand_region_page_locked(r, rel, &page);
        if (ret != RT_EOK) {
            LOG_E("nand read: cannot map rel=0x%llx in region base=0x%llx (%d)",
                  (unsigned long long)rel, (unsigned long long)r->base, (int)ret);
            goto out;
        }

        if (page == pending) {
            ret = nand_flush_locked();
            pending = OTA_NAND_NO_PAGE;
            if (ret != RT_EOK)
                goto out;
        }

        if (in_page == 0 && copy == g_nand.page_size) {
            if (spinand_read_page(g_nand.flash, page, dst, g_nand.page_size,
                                  RT_NULL, 0) != SPINAND_SUCCESS) {
                LOG_E("nand read page %u failed", page);
                ret = -RT_EIO;
                goto out;
            }
        } else {
            if (spinand_read_page(g_nand.flash, page, g_nand.rd_buf, g_nand.page_size,
                                  RT_NULL, 0) != SPINAND_SUCCESS) {
                LOG_E("nand read page %u failed", page);
                ret = -RT_EIO;
                goto out;
            }
            rt_memcpy(dst, g_nand.rd_buf + in_page, copy);
        }

        dst  += copy;
        left -= copy;
        rel  += copy;
    }

out:
    nand_unlock();
    return ret;
}

static rt_err_t ota_nand_sync(void)
{
    rt_err_t ret;

    if (!g_nand.flash)
        return -RT_ERROR;

    nand_lock();
    ret = nand_flush_locked();
    nand_unlock();
    return ret;
}

#else /* !BSP_USING_SPI_NAND */

static rt_err_t ota_nand_init(sysctl_boot_mode_e mode, struct ota_storage_info *info)
{
    (void)mode;
    (void)info;
    LOG_E("SPI NAND driver not enabled (BSP_USING_SPI_NAND=n)");
    return -RT_ENOSYS;
}

static rt_err_t ota_nand_read(const struct ota_region *r, rt_uint64_t rel,
                              void *buf, rt_size_t len)
{
    (void)r; (void)rel; (void)buf; (void)len;
    return -RT_ENOSYS;
}

static rt_err_t ota_nand_write(const struct ota_region *r, rt_uint64_t rel,
                               const void *buf, rt_size_t len)
{
    (void)r; (void)rel; (void)buf; (void)len;
    return -RT_ENOSYS;
}

static rt_err_t ota_nand_erase(const struct ota_region *r, rt_uint64_t rel, rt_uint64_t len)
{
    (void)r; (void)rel; (void)len;
    return -RT_ENOSYS;
}

static rt_err_t ota_nand_sync(void)
{
    return -RT_ENOSYS;
}

#endif /* BSP_USING_SPI_NAND */

const struct ota_storage_ops ota_storage_nand_ops = {
    .init  = ota_nand_init,
    .read  = ota_nand_read,
    .write = ota_nand_write,
    .erase = ota_nand_erase,
    .sync  = ota_nand_sync,
};
