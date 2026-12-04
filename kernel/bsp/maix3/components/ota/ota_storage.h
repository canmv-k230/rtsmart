/* Copyright (c) 2025-2026, Canaan Bright Sight Co., Ltd
 *
 * SPDX-License-Identifier: BSD-2-Clause
 */
#ifndef __K230_OTA_STORAGE_H__
#define __K230_OTA_STORAGE_H__

#include <rtthread.h>
#include <stdint.h>
#include <stddef.h>
#include "sysctl_boot.h"

struct ota_storage_info {
    sysctl_boot_mode_e boot_medium;
    rt_uint32_t        page_size;
    rt_uint32_t        erase_size;
    rt_uint64_t        total_size;
    rt_uint32_t        caps;
};

#define OTA_STORAGE_CAP_BAD_BLOCK    (1u << 1)

/*
 * A region is one TOC partition (or one ping-pong half of ota_meta).
 * Every storage access names the region and an offset relative to its base,
 * so a backend can bound the access and, on NAND, map it to physical blocks.
 *
 * NAND mapping rule (must match SPL k230_read_spi_nand/k230_write_spi_nand):
 * walk erase blocks from region->base, skipping blocks whose bad-block marker
 * is set; logical block k of the region is the k-th good block. The mapping
 * is recomputed from region->base on every access, never from a stream cursor.
 */
struct ota_region {
    rt_uint64_t base;   /* Absolute logical start (TOC offset) */
    rt_uint64_t size;   /* Region size in bytes */
};

struct ota_storage_ops {
    rt_err_t (*init)(sysctl_boot_mode_e mode, struct ota_storage_info *info);
    /* [rel, rel + len) must lie inside the region. */
    rt_err_t (*read)(const struct ota_region *r, rt_uint64_t rel, void *buf, rt_size_t len);
    /*
     * MMC: any alignment (read-modify-write at sector edges).
     * NOR: target must have been erased.
     * NAND: target must have been erased; writes to one region are buffered
     * per page and must be sequential within that region until sync() or a
     * write elsewhere flushes the partial page (padded with 0xFF).
     */
    rt_err_t (*write)(const struct ota_region *r, rt_uint64_t rel, const void *buf, rt_size_t len);
    /* rel must be erase-block aligned. A bounded len requires enough good
     * blocks; a len past the region end erases only the remaining good blocks. */
    rt_err_t (*erase)(const struct ota_region *r, rt_uint64_t rel, rt_uint64_t len);
    /* Flush buffered pages and device caches. */
    rt_err_t (*sync)(void);
};

extern const struct ota_storage_ops ota_storage_mmc_ops;
extern const struct ota_storage_ops ota_storage_nor_ops;
extern const struct ota_storage_ops ota_storage_nand_ops;

/* Unified storage API (implemented in ota.c) */
rt_err_t ota_storage_init(void);
rt_err_t ota_storage_get_info(struct ota_storage_info *info);
rt_err_t ota_storage_region_read(const struct ota_region *r, rt_uint64_t rel, void *buf, rt_size_t len);
rt_err_t ota_storage_region_write(const struct ota_region *r, rt_uint64_t rel, const void *buf, rt_size_t len);
rt_err_t ota_storage_region_erase(const struct ota_region *r, rt_uint64_t rel, rt_uint64_t len);
rt_err_t ota_storage_sync(void);

#endif /* __K230_OTA_STORAGE_H__ */
