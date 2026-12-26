/* Copyright (c) 2025-2026, Canaan Bright Sight Co., Ltd
 *
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * K230 OTA v2 character device (/dev/ota).
 *
 * Boot handoff: an OTA v2 SPL passes ATAG_K230_OTA (booted slot, slot state,
 * WDT0 state). When that ATAG is missing the running SPL predates OTA v2. It
 * only understands one legacy 'OTAV' block per slot (slot A at the start of
 * ota_meta, slot B at its middle) and boots the higher version, A on a tie.
 * An 'OTM2' block in a slot's half makes that SPL treat the slot as invalid,
 * so in legacy mode this driver never writes v2 metadata: it writes v1
 * blocks instead and there is no trial boot or automatic rollback.
 *
 * Error convention: ioctl()/write() fail with a negative POSIX errno; the
 * detailed ota_err_e is in ota_ioc_result.error (VERIFY_COMMIT) or
 * ota_ioc_progress.last_error.
 */
#include <rtthread.h>
#include <rthw.h>
#include <rtdevice.h>
#include <errno.h>
#include <string.h>

#ifdef RT_USING_SMART
#include <lwp.h>
#include <lwp_pid.h>
#include <lwp_user_mm.h>
#endif
#include <ioremap.h>
#include <riscv_io.h>

#include "board.h"
#include "sysctl_boot.h"
#include "sysctl_rst.h"
#include "k230_atag.h"
#include "sha256_ota.h"
#include "ota_uapi.h"
#include "ota_storage.h"
#include "ota_verify.h"

#ifdef K230_PM_RUNTIME
#include "k230_pm.h"
#endif

#ifndef CONFIG_OTA_CONFIRM_TIMEOUT_SEC
#define CONFIG_OTA_CONFIRM_TIMEOUT_SEC 120U
#endif

#define DBG_TAG "ota"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

extern rt_err_t ota_bin_ab_register(rt_uint8_t booted_slot, rt_uint64_t offset, rt_uint64_t size);

/* TOC layout (must match SPL k230_boot.c and tools/genimage_py/lib/toc.py) */
#define K230_TOC_OFFSET        0x000e0000ULL
#define K230_TOC_MAX_ENTRIES   16u
#define K230_TOC_ENTRY_SIZE    64u

/* K230 firmware header magic "K230"; NOR/NAND store the SPL 32-bit word swapped */
#define K230_FW_HEAD_MAGIC         0x3033324Bu
#define K230_FW_HEAD_MAGIC_SWAPPED 0x4B323330u

/*
 * BootROM image header (firmware_head_s, U-Boot board_common.h): magic,
 * body length, crypto type, then a 516 B verify union whose unsigned variant
 * starts with the SHA-256 of the body. The body follows the 528 B header.
 */
#define K230_FW_HEAD_SIZE          528u
#define K230_FW_HEAD_SHA_OFF       12u
#define K230_FW_CRYPTO_NONE        0u
#define K230_FW_CRYPTO_SM          1u
#define K230_FW_CRYPTO_INTL        2u

/* SPL images are staged in RAM and verified before they touch flash */
#define OTA_SPL_RAM_MAX        (2u * 1024u * 1024u)

/* Trial guard: WDT0 is fed from a soft timer until confirm or the deadline */
#define OTA_GUARD_TICK_MS      1000u
#define K230_WDT_REG_CRR       0x0Cu
#define K230_WDT_CRR_RESTART   0x76u

struct ota_partition {
    char        name[32];
    rt_uint64_t offset;
    rt_uint64_t size;
    rt_uint8_t  load;
    rt_uint8_t  boot;
    rt_uint8_t  reserved[14];
} __attribute__((packed, aligned(64)));

struct ota_toc {
    rt_uint32_t          entry_count;
    struct ota_partition entries[K230_TOC_MAX_ENTRIES];
};

/* Legacy v1 per-slot metadata block (old SPL and old kernel) */
struct ota_slot_meta_v1 {
    rt_uint32_t magic;
    rt_uint32_t version;
    rt_uint32_t crc32;
    rt_uint32_t reserved;
    rt_uint8_t  padding[OTA_META_BLOCK_SIZE - 16];
} __attribute__((packed));

/* Legacy KDIMG header & partition table format */
#define KDIMG_HDR_MAGIC          0x27CB8F93u
#define KDIMG_PART_MAGIC         0x91DF6DA4u
#define KDIMG_CONTENT_START_OFF  (64u * 1024u)
#define KDIMG_HDR_SIZE           512u
#define KDIMG_PART_ENTRY_SIZE    256u
#define KDIMG_MAX_PART_NUM       ((KDIMG_CONTENT_START_OFF - KDIMG_HDR_SIZE) / KDIMG_PART_ENTRY_SIZE)

struct kd_img_part {
    rt_uint32_t part_magic;
    rt_uint32_t part_offset;
    rt_uint32_t part_size;
    rt_uint32_t part_erase_size;
    rt_uint32_t part_max_size;
    rt_uint32_t reserved;
    rt_uint64_t part_flag;

    rt_uint32_t part_content_offset;
    rt_uint32_t part_content_size;
    rt_uint8_t  part_content_sha256[32];

    char        part_name[32];
} __attribute__((packed));

struct kd_img_hdr {
    rt_uint32_t img_hdr_magic;
    rt_uint32_t img_hdr_crc32;
    rt_uint32_t img_hdr_flag;
    rt_uint32_t img_hdr_version;

    rt_uint32_t part_tbl_num;
    rt_uint32_t part_tbl_crc32;

    char        image_info[32];
    char        chip_info[32];
    char        board_info[64];
} __attribute__((aligned(512)));

_Static_assert(sizeof(struct ota_slot_info_v2) == 128, "ota_slot_info_v2 must be 128B");
_Static_assert(sizeof(struct ota_meta_v2) == OTA_META_BLOCK_SIZE, "ota_meta_v2 must be 512B");
_Static_assert(sizeof(struct ota_slot_meta_v1) == OTA_META_BLOCK_SIZE, "ota_slot_meta_v1 must be 512B");
_Static_assert(sizeof(struct kota_comp_entry) == 128, "kota_comp_entry must be 128B");
_Static_assert(sizeof(struct kota_hdr) == KOTA_HDR_SIZE, "kota_hdr must be 4096B");
_Static_assert(sizeof(struct kfs1_hdr) == 32, "kfs1_hdr must be 32B");
_Static_assert(sizeof(struct kfs1_entry) == 192, "kfs1_entry must be 192B");
_Static_assert(sizeof(struct ota_ioc_slot_info) == 76, "ota_ioc_slot_info ABI");
_Static_assert(sizeof(struct ota_ioc_info) == 176, "ota_ioc_info ABI");
_Static_assert(sizeof(struct ota_ioc_result) == 12, "ota_ioc_result ABI");

#define OTA_VERIFY_BUF_SIZE 4096u

typedef enum {
    OTA_PKG_UNKNOWN = 0,
    OTA_PKG_KDIMG   = 1,
    OTA_PKG_KOTA    = 2,
} ota_pkg_fmt_e;

/*
 * One package component. Exactly one of these routes applies:
 *  - skip_write:  nothing is stored (unchanged SPL, or SPL without ALLOW_SPL)
 *  - stream_hash: FS bundle; hashed in flight, applied later by userspace
 *  - ram:         SPL; staged and verified in RAM, written at commit
 *  - otherwise:   A/B raw image streamed into dst (erased on first data)
 */
struct ota_comp_target {
    char              name[32];
    rt_uint8_t        comp_type;      /* KOTA_COMP_* */
    rt_bool_t         skip_write;
    rt_bool_t         stream_hash;
    rt_bool_t         erased;
    rt_bool_t         has_dst2;
    struct ota_region dst;            /* A/B partition, or spl_b / spl */
    struct ota_region dst2;           /* spl_a (dual SPL; order chosen at commit) */
    rt_uint8_t       *ram;
    rt_uint64_t       payload_offset;
    rt_uint64_t       payload_size;
    rt_uint64_t       written;
    rt_uint8_t        sha256[32];
    ota_sha256_ctx    sha;
    rt_bool_t         check_bin;      /* A/B "bin": validate the image magic */
    rt_uint8_t        head_len;
    rt_uint8_t        head[8];
};

struct ota_session_ctx {
    rt_bool_t   active;
    rt_bool_t   invalid;
    int         owner_pid;

    rt_uint32_t begin_flags;
    rt_uint8_t  max_tries;
    rt_uint16_t wdt_timeout_sec;
    rt_uint64_t expected_total_size;
    char        fw_ver_str_override[32];

    ota_stage_e stage;
    ota_err_e   last_error;

    rt_uint8_t  active_slot;
    rt_uint8_t  target_slot;
    rt_bool_t   legacy;
    rt_uint8_t  result_flags;

    ota_pkg_fmt_e pkg_fmt;
    rt_bool_t   header_done;
    rt_bool_t   ready_to_write;

    rt_uint64_t file_pos;

    /* Package header staging buffer (4096 B for KOTA, 512 B for KDIMG) */
    rt_size_t   hdr_have;
    rt_uint8_t *hdr_buf;

    /* Legacy KDIMG partition table buffer */
    rt_size_t   tbl_have;
    rt_size_t   tbl_total;
    rt_uint8_t *tbl_buf;
    rt_uint32_t tbl_num;
    struct kd_img_hdr kd_hdr;

    /* Parsed metadata to commit */
    rt_uint32_t pkg_fw_version;
    rt_uint32_t pkg_rollback_index;
    char        pkg_fw_ver_str[32];
    rt_uint8_t  manifest_sha256[32];
    rt_bool_t   has_rtapp;
    rt_bool_t   has_bin_ab;
    rt_bool_t   has_ab_update;
    rt_bool_t   has_fs_bundle;

    rt_uint32_t target_count;
    struct ota_comp_target targets[KOTA_MAX_COMPS];
};

/* Old-SPL view of the two v1 blocks */
struct ota_legacy_view {
    rt_bool_t   valid[2];
    rt_bool_t   v2_block[2];   /* half holds a valid 'OTM2' copy */
    rt_uint32_t ver[2];
    rt_uint8_t  active;        /* slot the old SPL boots */
    rt_bool_t   io_err;        /* a block could not be read: active is a guess */
};

struct ota_guard {
    rt_bool_t      active;
    rt_bool_t      wdt_armed;
    rt_bool_t      clk_held;
    void          *wdt_base;
    rt_tick_t      start;
    rt_tick_t      timeout;
    struct rt_timer timer;
};

static const struct ota_storage_ops *g_storage_ops = RT_NULL;
static struct ota_storage_info g_storage_info;
static rt_bool_t g_storage_inited = RT_FALSE;

static struct ota_toc g_ota_toc;
static rt_bool_t g_ota_toc_loaded = RT_FALSE;

static struct tag_k230_ota g_atag_ota;
static rt_bool_t g_atag_ota_valid = RT_FALSE;
static rt_bool_t g_legacy_spl = RT_FALSE;
/* SPL's FS-revert request for this boot (ATAG) has been handled or superseded */
static rt_bool_t g_atag_fs_revert_done = RT_FALSE;
/* An FS-only trial was armed during this boot (it starts at the next boot) */
static rt_bool_t g_fs_trial_armed_this_boot = RT_FALSE;

/*
 * Legacy mode: the slot the old SPL booted, computed once before any v1
 * block is written. The v1 view changes after a commit (it then shows the
 * slot the SPL boots next), so it must not be re-derived for "running".
 */
static int g_legacy_booted = -1;

static struct ota_guard g_guard;
static struct rt_mutex g_ota_lock;
static struct ota_session_ctx g_sess;

static const rt_uint8_t g_zero_block[OTA_META_BLOCK_SIZE];

/* ==================== Small helpers ==================== */

static int ota_current_pid(void)
{
#ifdef RT_USING_SMART
    return lwp_getpid();
#else
    return 0;
#endif
}

/* A session whose owner process exited (or is a zombie) is abandoned */
static rt_bool_t ota_pid_alive(int pid)
{
#ifdef RT_USING_SMART
    struct rt_lwp *lwp;
    rt_base_t level;
    rt_bool_t alive;

    if (pid <= 0)
        return RT_TRUE; /* kernel thread / msh */

    level = rt_hw_interrupt_disable();
    lwp = lwp_from_pid(pid);
    alive = (lwp != RT_NULL && !lwp->finish) ? RT_TRUE : RT_FALSE;
    rt_hw_interrupt_enable(level);
    return alive;
#else
    (void)pid;
    return RT_TRUE;
#endif
}

/*
 * ioctl argument copies. From a process, the pointer must lie in its own user
 * mapping: the kernel runs at VA == PA, so falling back to rt_memcpy() for a
 * pointer outside user space let any process read or write kernel memory.
 * The _ex helpers copy directly only when there is no calling process (kernel
 * threads); nothing in the kernel issues these ioctls with kernel buffers.
 */
static int ota_copy_from_user(void *dst, void *src, rt_size_t size)
{
    if (!dst || !src)
        return -EINVAL;
#ifdef RT_USING_SMART
    return (lwp_get_from_user_ex(dst, src, size) == 0) ? 0 : -EFAULT;
#else
    rt_memcpy(dst, src, size);
    return 0;
#endif
}

static int ota_copy_to_user(void *dst, const void *src, rt_size_t size)
{
    if (!dst || !src)
        return -EINVAL;
#ifdef RT_USING_SMART
    return (lwp_put_to_user_ex(dst, (void *)src, size) == 0) ? 0 : -EFAULT;
#else
    rt_memcpy(dst, src, size);
    return 0;
#endif
}

static rt_bool_t ota_digest_equal(const rt_uint8_t *a, const rt_uint8_t *b, rt_size_t len)
{
    rt_uint8_t diff = 0;

    for (rt_size_t i = 0; i < len; i++)
        diff |= (rt_uint8_t)(a[i] ^ b[i]);
    return (diff == 0) ? RT_TRUE : RT_FALSE;
}

static const rt_uint32_t ota_crc32_table[256] = {
    0x00000000, 0x77073096, 0xee0e612c, 0x990951ba, 0x076dc419, 0x706af48f,
    0xe963a535, 0x9e6495a3, 0x0edb8832, 0x79dcb8a4, 0xe0d5e91e, 0x97d2d988,
    0x09b64c2b, 0x7eb17cbd, 0xe7b82d07, 0x90bf1d91, 0x1db71064, 0x6ab020f2,
    0xf3b97148, 0x84be41de, 0x1adad47d, 0x6ddde4eb, 0xf4d4b551, 0x83d385c7,
    0x136c9856, 0x646ba8c0, 0xfd62f97a, 0x8a65c9ec, 0x14015c4f, 0x63066cd9,
    0xfa0f3d63, 0x8d080df5, 0x3b6e20c8, 0x4c69105e, 0xd56041e4, 0xa2677172,
    0x3c03e4d1, 0x4b04d447, 0xd20d85fd, 0xa50ab56b, 0x35b5a8fa, 0x42b2986c,
    0xdbbbc9d6, 0xacbcf940, 0x32d86ce3, 0x45df5c75, 0xdcd60dcf, 0xabd13d59,
    0x26d930ac, 0x51de003a, 0xc8d75180, 0xbfd06116, 0x21b4f4b5, 0x56b3c423,
    0xcfba9599, 0xb8bda50f, 0x2802b89e, 0x5f058808, 0xc60cd9b2, 0xb10be924,
    0x2f6f7c87, 0x58684c11, 0xc1611dab, 0xb6662d3d, 0x76dc4190, 0x01db7106,
    0x98d220bc, 0xefd5102a, 0x71b18589, 0x06b6b51f, 0x9fbfe4a5, 0xe8b8d433,
    0x7807c9a2, 0x0f00f934, 0x9609a88e, 0xe10e9818, 0x7f6a0dbb, 0x086d3d2d,
    0x91646c97, 0xe6635c01, 0x6b6b51f4, 0x1c6c6162, 0x856530d8, 0xf262004e,
    0x6c0695ed, 0x1b01a57b, 0x8208f4c1, 0xf50fc457, 0x65b0d9c6, 0x12b7e950,
    0x8bbeb8ea, 0xfcb9887c, 0x62dd1ddf, 0x15da2d49, 0x8cd37cf3, 0xfbd44c65,
    0x4db26158, 0x3ab551ce, 0xa3bc0074, 0xd4bb30e2, 0x4adfa541, 0x3dd895d7,
    0xa4d1c46d, 0xd3d6f4fb, 0x4369e96a, 0x346ed9fc, 0xad678846, 0xda60b8d0,
    0x44042d73, 0x33031de5, 0xaa0a4c5f, 0xdd0d7cc9, 0x5005713c, 0x270241aa,
    0xbe0b1010, 0xc90c2086, 0x5768b525, 0x206f85b3, 0xb966d409, 0xce61e49f,
    0x5edef90e, 0x29d9c998, 0xb0d09822, 0xc7d7a8b4, 0x59b33d17, 0x2eb40d81,
    0xb7bd5c3b, 0xc0ba6cad, 0xedb88320, 0x9abfb3b6, 0x03b6e20c, 0x74b1d29a,
    0xead54739, 0x9dd277af, 0x04db2615, 0x73dc1683, 0xe3630b12, 0x94643b84,
    0x0d6d6a3e, 0x7a6a5aa8, 0xe40ecf0b, 0x9309ff9d, 0x0a00ae27, 0x7d079eb1,
    0xf00f9344, 0x8708a3d2, 0x1e01f268, 0x6906c2fe, 0xf762575d, 0x806567cb,
    0x196c3671, 0x6e6b06e7, 0xfed41b76, 0x89d32be0, 0x10da7a5a, 0x67dd4acc,
    0xf9b9df6f, 0x8ebeeff9, 0x17b7be43, 0x60b08ed5, 0xd6d6a3e8, 0xa1d1937e,
    0x38d8c2c4, 0x4fdff252, 0xd1bb67f1, 0xa6bc5767, 0x3fb506dd, 0x48b2364b,
    0xd80d2bda, 0xaf0a1b4c, 0x36034af6, 0x41047a60, 0xdf60efc3, 0xa867df55,
    0x316e8eef, 0x4669be79, 0xcb61b38c, 0xbc66831a, 0x256fd2a0, 0x5268e236,
    0xcc0c7795, 0xbb0b4703, 0x220216b9, 0x5505262f, 0xc5ba3bbe, 0xb2bd0b28,
    0x2bb45a92, 0x5cb36a04, 0xc2d7ffa7, 0xb5d0cf31, 0x2cd99e8b, 0x5bdeae1d,
    0x9b64c2b0, 0xec63f226, 0x756aa39c, 0x026d930a, 0x9c0906a9, 0xeb0e363f,
    0x72076785, 0x05005713, 0x95bf4a82, 0xe2b87a14, 0x7bb12bae, 0x0cb61b38,
    0x92d28e9b, 0xe5d5be0d, 0x7cdcefb7, 0x0bdbdf21, 0x86d3d2d4, 0xf1d4e242,
    0x68ddb3f8, 0x1fda836e, 0x81be16cd, 0xf6b9265b, 0x6fb077e1, 0x18b74777,
    0x88085ae6, 0xff0f6a70, 0x66063bca, 0x11010b5c, 0x8f659eff, 0xf862ae69,
    0x616bffd3, 0x166ccf45, 0xa00ae278, 0xd70dd2ee, 0x4e048354, 0x3903b3c2,
    0xa7672661, 0xd06016f7, 0x4969474d, 0x3e6e77db, 0xaed16a4a, 0xd9d65adc,
    0x40df0b66, 0x37d83bf0, 0xa9bcae53, 0xdebb9ec5, 0x47b2cf7f, 0x30b5ffe9,
    0xbdbdf21c, 0xcabac28a, 0x53b39330, 0x24b4a3a6, 0xbad03605, 0xcdd70693,
    0x54de5729, 0x23d967bf, 0xb3667a2e, 0xc4614ab8, 0x5d681b02, 0x2a6f2b94,
    0xb40bbe37, 0xc30c8ea1, 0x5a05df1b, 0x2d02ef8d
};

static rt_uint32_t ota_crc32(const void *data, rt_size_t len)
{
    const rt_uint8_t *buf = (const rt_uint8_t *)data;
    rt_uint32_t res = 0xffffffffu;

    for (rt_size_t i = 0; i < len; i++)
        res = ota_crc32_table[(res ^ buf[i]) & 0xff] ^ (res >> 8);
    return res ^ 0xffffffffu;
}

/* ==================== Storage Backend Dispatch ==================== */

rt_err_t ota_storage_init(void)
{
    sysctl_boot_mode_e mode;
    rt_err_t ret;

    if (g_storage_inited && g_storage_ops)
        return RT_EOK;

    mode = sysctl_boot_get_boot_mode();
    rt_memset(&g_storage_info, 0, sizeof(g_storage_info));
    g_storage_info.boot_medium = mode;

    switch (mode) {
    case SYSCTL_BOOT_EMMC:
    case SYSCTL_BOOT_SDCARD:
        g_storage_ops = &ota_storage_mmc_ops;
        break;
    case SYSCTL_BOOT_NANDFLASH:
        g_storage_ops = &ota_storage_nand_ops;
        break;
    case SYSCTL_BOOT_NORFLASH:
        g_storage_ops = &ota_storage_nor_ops;
        break;
    default:
        LOG_E("invalid boot mode %d", mode);
        return -RT_ERROR;
    }

    ret = g_storage_ops->init(mode, &g_storage_info);
    if (ret == RT_EOK)
        g_storage_inited = RT_TRUE;
    return ret;
}

rt_err_t ota_storage_get_info(struct ota_storage_info *info)
{
    rt_err_t ret = ota_storage_init();

    if (ret != RT_EOK)
        return ret;
    if (info)
        *info = g_storage_info;
    return RT_EOK;
}

static rt_bool_t ota_region_span_ok(const struct ota_region *r, rt_uint64_t rel, rt_uint64_t len)
{
    return (r && rel <= r->size && len <= r->size - rel) ? RT_TRUE : RT_FALSE;
}

rt_err_t ota_storage_region_read(const struct ota_region *r, rt_uint64_t rel, void *buf, rt_size_t len)
{
    rt_err_t ret = ota_storage_init();

    if (ret != RT_EOK)
        return ret;
    if (!buf || !ota_region_span_ok(r, rel, len))
        return -RT_EINVAL;
    if (!len)
        return RT_EOK;
    return g_storage_ops->read(r, rel, buf, len);
}

rt_err_t ota_storage_region_write(const struct ota_region *r, rt_uint64_t rel, const void *buf, rt_size_t len)
{
    rt_err_t ret = ota_storage_init();

    if (ret != RT_EOK)
        return ret;
    if (!buf || !ota_region_span_ok(r, rel, len))
        return -RT_EINVAL;
    if (!len)
        return RT_EOK;
    return g_storage_ops->write(r, rel, buf, len);
}

/* Backends distinguish an exact logical extent from "erase to the end". */
rt_err_t ota_storage_region_erase(const struct ota_region *r, rt_uint64_t rel, rt_uint64_t len)
{
    rt_err_t ret = ota_storage_init();

    if (ret != RT_EOK)
        return ret;
    if (!r || rel > r->size)
        return -RT_EINVAL;
    if (!len || rel == r->size)
        return RT_EOK;
    return g_storage_ops->erase(r, rel, len);
}

rt_err_t ota_storage_sync(void)
{
    rt_err_t ret = ota_storage_init();

    if (ret != RT_EOK)
        return ret;
    return g_storage_ops->sync ? g_storage_ops->sync() : RT_EOK;
}

/* ==================== TOC Lookup ==================== */

static rt_err_t ota_toc_load(void)
{
    struct ota_region toc_rgn = { K230_TOC_OFFSET, sizeof(g_ota_toc.entries) };
    rt_err_t ret;

    if (g_ota_toc_loaded)
        return RT_EOK;

    ret = ota_storage_init();
    if (ret != RT_EOK)
        return ret;

    /* NAND maps whole erase blocks; the TOC occupies a dedicated block. */
    if (g_storage_info.boot_medium == SYSCTL_BOOT_NANDFLASH)
        toc_rgn.size = g_storage_info.erase_size;

    rt_memset(&g_ota_toc, 0, sizeof(g_ota_toc));
    ret = ota_storage_region_read(&toc_rgn, 0, g_ota_toc.entries, sizeof(g_ota_toc.entries));
    if (ret != RT_EOK) {
        LOG_E("read TOC failed: %d", ret);
        return ret;
    }

    g_ota_toc.entry_count = 0;
    for (rt_size_t i = 0; i < K230_TOC_MAX_ENTRIES; i++) {
        if (g_ota_toc.entries[i].name[0] == '\0' ||
            (rt_uint8_t)g_ota_toc.entries[i].name[0] == 0xff)
            break;
        g_ota_toc.entries[i].name[sizeof(g_ota_toc.entries[i].name) - 1] = '\0';
        g_ota_toc.entry_count++;
    }

    if (!g_ota_toc.entry_count) {
        LOG_E("TOC is empty");
        return -RT_ERROR;
    }

    /*
     * genimage writes size 0 for a partition without an explicit size (e.g.
     * a legacy `partition spl`). Infer it up to the next partition so bounds
     * checks and SHA256 readback work on existing images too.
     */
    for (rt_size_t i = 0; i < g_ota_toc.entry_count; i++) {
        struct ota_partition *e = &g_ota_toc.entries[i];

        if (e->offset > 0 && e->size == 0) {
            rt_uint64_t next_off = ~0ULL;

            for (rt_size_t j = 0; j < g_ota_toc.entry_count; j++) {
                rt_uint64_t o = g_ota_toc.entries[j].offset;

                if (o > e->offset && o < next_off)
                    next_off = o;
            }
            if (next_off != ~0ULL)
                e->size = next_off - e->offset;
        }
    }

    g_ota_toc_loaded = RT_TRUE;
    return RT_EOK;
}

static struct ota_partition *ota_find_partition(const char *name)
{
    if (!name || ota_toc_load() != RT_EOK)
        return RT_NULL;

    for (rt_size_t i = 0; i < g_ota_toc.entry_count; i++) {
        struct ota_partition *e = &g_ota_toc.entries[i];

        if (rt_strncmp(e->name, name, sizeof(e->name)) == 0)
            return e;
    }
    return RT_NULL;
}

static void ota_part_region(const struct ota_partition *p, struct ota_region *r)
{
    r->base = p->offset;
    r->size = p->size;
}

/* ==================== Metadata blocks ==================== */

static rt_bool_t ota_meta_halves(struct ota_region half[2])
{
    struct ota_partition *p = ota_find_partition("ota_meta");
    rt_uint64_t hs;

    if (!p || p->size < (2ULL * OTA_META_BLOCK_SIZE)) {
        LOG_E("invalid or missing 'ota_meta' partition in TOC");
        return RT_FALSE;
    }
    hs = p->size / 2;
    if (g_storage_info.boot_medium == SYSCTL_BOOT_NANDFLASH ||
        g_storage_info.boot_medium == SYSCTL_BOOT_NORFLASH) {
        rt_uint32_t align = g_storage_info.erase_size;

        if (!align) {
            LOG_E("invalid storage erase size 0 for ota_meta");
            return RT_FALSE;
        }
        /* SPL's SPI NOR driver erases 64 KiB blocks (4K sectors disabled);
         * match its alignment floor so the kernel never commits metadata SPL
         * will reject on reboot. */
        if (g_storage_info.boot_medium == SYSCTL_BOOT_NORFLASH && align < 65536u)
            align = 65536u;
        if ((p->offset % align) ||
            (p->size % (2u * (rt_uint64_t)align)) ||
            (hs % align) || hs < align) {
            LOG_E("ota_meta offset/half size must align to erase size 0x%x", align);
            return RT_FALSE;
        }
    }
    if ((p->offset % OTA_META_BLOCK_SIZE) ||
        (p->size % (2u * OTA_META_BLOCK_SIZE))) {
        LOG_E("ota_meta offset/half size must align to %u bytes", OTA_META_BLOCK_SIZE);
        return RT_FALSE;
    }
    half[0].base = p->offset;
    half[0].size = hs;
    half[1].base = p->offset + hs;
    half[1].size = hs;
    return RT_TRUE;
}

static rt_err_t ota_meta_read_half(int copy, void *blk)
{
    struct ota_region half[2];

    if (!ota_meta_halves(half))
        return -RT_ERROR;
    return ota_storage_region_read(&half[copy & 1], 0, blk, OTA_META_BLOCK_SIZE);
}

/*
 * Erase, write, sync and read back one 512 B block at the start of a half.
 * A failed NAND program marks the block bad, so the retry lands in the next
 * good block of the same half (where SPL also looks).
 */
static rt_err_t ota_meta_write_half(int copy, const void *blk)
{
    struct ota_region half[2];
    rt_uint8_t *vbuf;
    rt_err_t ret = -RT_EIO;

    if (!ota_meta_halves(half))
        return -RT_ERROR;
    vbuf = (rt_uint8_t *)rt_malloc(OTA_META_BLOCK_SIZE);
    if (!vbuf)
        return -RT_ENOMEM;

    copy &= 1;
    for (int attempt = 0; attempt < 2; attempt++) {
        ret = ota_storage_region_erase(&half[copy], 0, OTA_META_BLOCK_SIZE);
        if (ret == RT_EOK)
            ret = ota_storage_region_write(&half[copy], 0, blk, OTA_META_BLOCK_SIZE);
        if (ret == RT_EOK)
            ret = ota_storage_sync();
        if (ret == RT_EOK) {
            ret = ota_storage_region_read(&half[copy], 0, vbuf, OTA_META_BLOCK_SIZE);
            if (ret == RT_EOK && rt_memcmp(vbuf, blk, OTA_META_BLOCK_SIZE) != 0)
                ret = -RT_EIO;
        }
        if (ret == RT_EOK)
            break;
        LOG_W("meta half %d write attempt %d failed (%d)", copy, attempt + 1, ret);
    }

    rt_free(vbuf);
    return ret;
}

static rt_uint32_t ota_meta_v2_crc(const struct ota_meta_v2 *m)
{
    return ota_crc32(m, offsetof(struct ota_meta_v2, crc32));
}

static rt_bool_t ota_meta_v2_valid(const struct ota_meta_v2 *m)
{
    if (m->magic != OTA_META_V2_MAGIC)
        return RT_FALSE;
    if (m->struct_version != OTA_META_V2_VERSION ||
        m->struct_size != OTA_META_BLOCK_SIZE)
        return RT_FALSE;
    if (m->preferred_slot > 1 ||
        m->slots[0].state > OTA_SLOT_BAD || m->slots[1].state > OTA_SLOT_BAD)
        return RT_FALSE;
    return (ota_meta_v2_crc(m) == m->crc32) ? RT_TRUE : RT_FALSE;
}

static rt_bool_t ota_meta_v1_valid(const void *raw, rt_uint32_t *pver)
{
    struct ota_slot_meta_v1 tmp;
    rt_uint32_t saved;

    rt_memcpy(&tmp, raw, sizeof(tmp));
    if (tmp.magic != OTA_META_V1_MAGIC)
        return RT_FALSE;
    saved = tmp.crc32;
    tmp.crc32 = 0;
    if (ota_crc32(&tmp, sizeof(tmp)) != saved)
        return RT_FALSE;
    *pver = tmp.version;
    return RT_TRUE;
}

static void ota_meta_init_default(struct ota_meta_v2 *m, rt_uint8_t running)
{
    rt_memset(m, 0, sizeof(*m));
    m->magic = OTA_META_V2_MAGIC;
    m->struct_version = OTA_META_V2_VERSION;
    m->struct_size = OTA_META_BLOCK_SIZE;
    m->preferred_slot = running & 1u;
    m->last_booted_slot = m->preferred_slot;
    m->last_boot_reason = OTA_BOOT_REASON_FACTORY_DEFAULT;
    m->wdt_enable = 1;
    m->wdt_timeout_sec = OTA_DEFAULT_WDT_SEC;
    m->slots[m->preferred_slot].state = OTA_SLOT_GOOD;
    m->slots[m->preferred_slot ^ 1u].state = OTA_SLOT_EMPTY;
}

/* ---- Legacy (old SPL) view ---- */

static void ota_legacy_read(struct ota_legacy_view *v)
{
    rt_uint8_t blk[OTA_META_BLOCK_SIZE];

    rt_memset(v, 0, sizeof(*v));
    for (int i = 0; i < 2; i++) {
        /* The old SPL treats an unreadable block as invalid; do the same */
        if (ota_meta_read_half(i, blk) != RT_EOK) {
            v->io_err = RT_TRUE;
            continue;
        }
        v->valid[i] = ota_meta_v1_valid(blk, &v->ver[i]);
        v->v2_block[i] = ota_meta_v2_valid((const struct ota_meta_v2 *)blk);
        if (!v->valid[i])
            v->ver[i] = 0;
    }

    /* Old SPL k230_select_boot_slot(): higher version, A on a tie or no meta */
    if (v->valid[0] && !v->valid[1])
        v->active = 0;
    else if (!v->valid[0] && v->valid[1])
        v->active = 1;
    else if (v->valid[0] && v->valid[1])
        v->active = (v->ver[1] > v->ver[0]) ? 1 : 0;
    else
        v->active = 0;
}

/*
 * Slot the old SPL booted, or -1 if it cannot be known yet. It is frozen only
 * from a view where both blocks were read: a read error makes the view a
 * guess, and freezing a wrong guess would aim every later update at the
 * running slot.
 */
static int ota_legacy_booted_slot(void)
{
    if (g_legacy_booted < 0) {
        struct ota_legacy_view v;

        ota_legacy_read(&v);
        if (v.io_err) {
            LOG_W("legacy SPL: v1 metadata unreadable, booted slot unknown for now");
            return -1;
        }
        g_legacy_booted = v.active;
        LOG_I("legacy SPL booted slot %c", v.active ? 'B' : 'A');
    }
    return g_legacy_booted;
}

/* Booted slot if known, else the current best guess (for display and mounts only) */
static rt_uint8_t ota_legacy_booted_or_guess(void)
{
    int b = ota_legacy_booted_slot();
    struct ota_legacy_view v;

    if (b >= 0)
        return (rt_uint8_t)b;
    ota_legacy_read(&v);
    return v.active;
}

/* preferred = what the old SPL boots next; running slot shown GOOD */
static void ota_legacy_to_meta(const struct ota_legacy_view *v, struct ota_meta_v2 *m,
                               rt_uint8_t running)
{
    ota_meta_init_default(m, running);
    m->preferred_slot = v->active;
    m->last_boot_reason = OTA_BOOT_REASON_NORMAL;
    m->wdt_enable = 0;
    for (int i = 0; i < 2; i++) {
        m->slots[i].state = v->valid[i] ? OTA_SLOT_GOOD : OTA_SLOT_EMPTY;
        m->slots[i].fw_version = v->ver[i];
    }
    m->slots[running].state = OTA_SLOT_GOOD;
}

static rt_err_t ota_legacy_write_slot(rt_uint8_t slot, rt_uint32_t ver)
{
    struct ota_slot_meta_v1 m;

    rt_memset(&m, 0, sizeof(m));
    m.magic = OTA_META_V1_MAGIC;
    m.version = ver;
    m.crc32 = 0;
    m.crc32 = ota_crc32(&m, sizeof(m));
    return ota_meta_write_half(slot, &m);
}

/* Zero block: invalid for both SPL generations (MMC has no erase) */
static rt_err_t ota_legacy_invalidate_slot(rt_uint8_t slot)
{
    return ota_meta_write_half(slot, g_zero_block);
}

/* ---- v2 metadata ---- */

static rt_uint8_t ota_running_slot(void)
{
    if (g_atag_ota_valid)
        return g_atag_ota.booted_slot & 1u;
    return ota_legacy_booted_or_guess();
}

/*
 * Load the newest valid v2 copy. With no valid copy, migrate from v1 blocks
 * or fall back to defaults, but only when both copies were actually read:
 * a read error may hide the real newest copy, so never guess then.
 */
static rt_err_t ota_meta_load(struct ota_meta_v2 *out, int *cur_copy)
{
    struct ota_meta_v2 c[2];
    rt_bool_t valid[2] = { RT_FALSE, RT_FALSE };
    rt_bool_t io_err = RT_FALSE;
    int idx = -1;

    for (int i = 0; i < 2; i++) {
        rt_memset(&c[i], 0, sizeof(c[i]));
        if (ota_meta_read_half(i, &c[i]) == RT_EOK)
            valid[i] = ota_meta_v2_valid(&c[i]);
        else
            io_err = RT_TRUE;
    }

    *cur_copy = 1; /* first commit then writes copy 0 */
    if (valid[0] && valid[1])
        idx = (c[1].seq > c[0].seq) ? 1 : 0;
    else if (valid[0])
        idx = 0;
    else if (valid[1])
        idx = 1;

    if (idx >= 0) {
        *out = c[idx];
        *cur_copy = idx;
        return RT_EOK;
    }

    if (io_err) {
        LOG_E("OTA metadata unreadable; refusing to fall back to defaults");
        return -RT_EIO;
    }

    ota_meta_init_default(out, ota_running_slot());
    {
        rt_uint32_t ver_a = 0, ver_b = 0;
        rt_bool_t leg_a = ota_meta_v1_valid(&c[0], &ver_a);
        rt_bool_t leg_b = ota_meta_v1_valid(&c[1], &ver_b);

        if (leg_a || leg_b) {
            out->last_boot_reason = OTA_BOOT_REASON_NORMAL;
            out->slots[0].state = leg_a ? OTA_SLOT_GOOD : OTA_SLOT_EMPTY;
            out->slots[0].fw_version = ver_a;
            out->slots[1].state = leg_b ? OTA_SLOT_GOOD : OTA_SLOT_EMPTY;
            out->slots[1].fw_version = ver_b;
            out->slots[out->preferred_slot].state = OTA_SLOT_GOOD;
        }
    }
    return RT_EOK;
}

static rt_err_t ota_meta_commit(struct ota_meta_v2 *m, int *cur_copy)
{
    int dst_copy = (*cur_copy == 0) ? 1 : 0;
    rt_err_t ret;

    if (g_legacy_spl) {
        LOG_E("refusing to write v2 metadata: the running SPL only reads v1");
        return -RT_ERROR;
    }

    m->magic = OTA_META_V2_MAGIC;
    m->struct_version = OTA_META_V2_VERSION;
    m->struct_size = OTA_META_BLOCK_SIZE;
    m->seq++;
    m->crc32 = ota_meta_v2_crc(m);

    ret = ota_meta_write_half(dst_copy, m);
    if (ret != RT_EOK) {
        LOG_E("meta v2 commit to copy %d failed (%d)", dst_copy, ret);
        return ret;
    }

    *cur_copy = dst_copy;
    LOG_I("meta v2 committed to copy %d (seq=%llu, pref=%c)",
          dst_copy, (unsigned long long)m->seq, m->preferred_slot ? 'B' : 'A');
    return RT_EOK;
}

static rt_bool_t ota_slot_bootable(const struct ota_meta_v2 *m, rt_uint8_t slot)
{
    const struct ota_slot_info_v2 *s = &m->slots[slot & 1u];

    if (s->rollback_index < m->min_rollback_index)
        return RT_FALSE;
    if (s->state == OTA_SLOT_GOOD)
        return RT_TRUE;
    return (s->state == OTA_SLOT_TRIAL && s->tries_left > 0) ? RT_TRUE : RT_FALSE;
}

/* ==================== Trial guard (WDT0 + confirm deadline) ==================== */

/*
 * rt_timer_stop()/detach() do not wait for a soft-timer callback that is
 * already running, so the feed and ota_guard_stop()'s release of the mapping
 * exclude each other with interrupts off: the mapping is never unmapped (and
 * its clocks never dropped) between loading wdt_base and the write.
 */
static void ota_wdt0_feed(void)
{
    rt_base_t level = rt_hw_interrupt_disable();
    void *base = g_guard.wdt_base;

    if (base)
        writel(K230_WDT_CRR_RESTART, (rt_uint8_t *)base + K230_WDT_REG_CRR);
    rt_hw_interrupt_enable(level);
}

static void ota_wdt0_disarm(void)
{
    sysctl_reset(SYSCTL_RESET_WDT0);
    sysctl_reset(SYSCTL_RESET_WDT0_APB);
}

static void ota_guard_tick(void *param)
{
    (void)param;
    if (!g_guard.active)
        return;

    if (rt_tick_get() - g_guard.start >= g_guard.timeout) {
        rt_base_t level = rt_hw_interrupt_disable();
        rt_bool_t still_active = g_guard.active;

        /* A confirm that stopped the guard meanwhile wins over the deadline */
        g_guard.active = RT_FALSE;
        rt_hw_interrupt_enable(level);
        if (!still_active)
            return;
        LOG_E("OTA trial boot not confirmed within %us; resetting so SPL counts the attempt",
              (unsigned int)CONFIG_OTA_CONFIRM_TIMEOUT_SEC);
        sysctl_boot_reset_soc();
        return;
    }
    if (g_guard.wdt_armed)
        ota_wdt0_feed();
}

/*
 * The SPL-armed WDT0 keeps running through the trial so a kernel hang or
 * panic resets the SoC; it is fed from the soft-timer thread. Aggressive PM
 * gates unclaimed boot-pinned clocks at INIT_APP, so hold WDT0's clocks.
 */
static void ota_guard_start(rt_bool_t wdt_armed)
{
    if (g_guard.active)
        return;

    g_guard.start = rt_tick_get();
    g_guard.timeout = rt_tick_from_millisecond(CONFIG_OTA_CONFIRM_TIMEOUT_SEC * 1000U);

    if (wdt_armed) {
#ifdef K230_PM_RUNTIME
        if (k230_clk_get(SYSCTL_CLK_WDT0_PCLK) == 0) {
            if (k230_clk_get(SYSCTL_CLK_WDT0_CLK) == 0)
                g_guard.clk_held = RT_TRUE;
            else
                (void)k230_clk_put(SYSCTL_CLK_WDT0_PCLK);
        }
        if (!g_guard.clk_held)
            LOG_W("could not hold WDT0 clocks; PM may stop the trial watchdog");
#endif
        g_guard.wdt_base = rt_ioremap((void *)WDT0_BASE_ADDR, WDT0_IO_SIZE);
        if (g_guard.wdt_base) {
            g_guard.wdt_armed = RT_TRUE;
            ota_wdt0_feed();
        } else {
            LOG_E("cannot map WDT0; disarming it, trial relies on the confirm deadline only");
            ota_wdt0_disarm();
        }
    }

    rt_timer_init(&g_guard.timer, "ota_grd", ota_guard_tick, RT_NULL,
                  rt_tick_from_millisecond(OTA_GUARD_TICK_MS),
                  RT_TIMER_FLAG_PERIODIC | RT_TIMER_FLAG_SOFT_TIMER);
    g_guard.active = RT_TRUE;
    rt_timer_start(&g_guard.timer);
    LOG_I("OTA trial guard: confirm within %us; WDT0 %s",
          (unsigned int)CONFIG_OTA_CONFIRM_TIMEOUT_SEC,
          g_guard.wdt_armed ? "kept running and fed until then" : "not armed");
}

static void ota_guard_stop(void)
{
    rt_base_t level;
    rt_bool_t was_active;
    void *base;

    /* After this, a tick still in flight sees neither the guard nor the mapping */
    level = rt_hw_interrupt_disable();
    was_active = g_guard.active;
    base = RT_NULL;
    if (was_active) {
        g_guard.active = RT_FALSE;
        base = g_guard.wdt_base;
        g_guard.wdt_base = RT_NULL;
    }
    rt_hw_interrupt_enable(level);
    if (!was_active)
        return;

    rt_timer_stop(&g_guard.timer);
    rt_timer_detach(&g_guard.timer);

    if (g_guard.wdt_armed) {
        ota_wdt0_disarm();
        g_guard.wdt_armed = RT_FALSE;
    }
    if (base)
        rt_iounmap(base);
#ifdef K230_PM_RUNTIME
    if (g_guard.clk_held) {
        (void)k230_clk_put(SYSCTL_CLK_WDT0_CLK);
        (void)k230_clk_put(SYSCTL_CLK_WDT0_PCLK);
        g_guard.clk_held = RT_FALSE;
    }
#endif
    LOG_I("OTA trial guard stopped");
}

/* ==================== Verification Helpers ==================== */

static ota_err_e ota_region_sha256(const struct ota_region *r, rt_uint64_t len,
                                   rt_uint8_t digest[OTA_SHA256_DIGEST_LENGTH])
{
    ota_sha256_ctx sha;
    rt_uint8_t *buf;
    rt_uint64_t off = 0;

    if (!r || len == 0 || len > r->size)
        return OTA_ERR_INVALID_ARG;

    buf = (rt_uint8_t *)rt_malloc(OTA_VERIFY_BUF_SIZE);
    if (!buf)
        return OTA_ERR_NO_SPACE;

    ota_sha256_init(&sha);
    while (off < len) {
        rt_size_t chunk = (len - off > OTA_VERIFY_BUF_SIZE) ? OTA_VERIFY_BUF_SIZE : (rt_size_t)(len - off);

        if (ota_storage_region_read(r, off, buf, chunk) != RT_EOK) {
            rt_free(buf);
            return OTA_ERR_IO;
        }
        ota_sha256_update(&sha, buf, chunk);
        off += chunk;
    }

    rt_free(buf);
    ota_sha256_final(&sha, digest);
    return OTA_ERR_OK;
}

static ota_err_e ota_verify_region(const char *name, const struct ota_region *r,
                                   rt_uint64_t len, const rt_uint8_t expected[32])
{
    rt_uint8_t digest[OTA_SHA256_DIGEST_LENGTH];
    ota_err_e err = ota_region_sha256(r, len, digest);

    if (err != OTA_ERR_OK) {
        LOG_E("readback %s failed (%d)", name, err);
        return err;
    }
    if (!ota_digest_equal(digest, expected, OTA_SHA256_DIGEST_LENGTH)) {
        LOG_E("%s readback SHA256 mismatch", name);
        return OTA_ERR_SHA256;
    }
    LOG_I("%s readback SHA256 OK", name);
    return OTA_ERR_OK;
}

/*
 * Write a RAM image to the start of a region and read it back. A failed NAND
 * program marks the block bad, so one retry of the whole region remaps it.
 */
static ota_err_e ota_write_region_verified(const char *name, const struct ota_region *r,
                                           const rt_uint8_t *buf, rt_uint64_t len,
                                           const rt_uint8_t sha[32])
{
    ota_err_e err = OTA_ERR_IO;

    for (int attempt = 0; attempt < 2; attempt++) {
        if (ota_storage_region_erase(r, 0, len) != RT_EOK ||
            ota_storage_region_write(r, 0, buf, (rt_size_t)len) != RT_EOK ||
            ota_storage_sync() != RT_EOK) {
            LOG_E("write %s failed (attempt %d)", name, attempt + 1);
            err = OTA_ERR_IO;
            continue;
        }
        err = ota_verify_region(name, r, len, sha);
        if (err == OTA_ERR_OK)
            break;
    }
    return err;
}

static rt_uint32_t ota_spl_expected_magic(void)
{
    /* SPI NOR/NAND boot from swap_fn_u-boot-spl.bin (32-bit words swapped) */
    if (g_storage_info.boot_medium == SYSCTL_BOOT_NORFLASH ||
        g_storage_info.boot_medium == SYSCTL_BOOT_NANDFLASH)
        return K230_FW_HEAD_MAGIC_SWAPPED;
    return K230_FW_HEAD_MAGIC;
}

/*
 * What the BootROM makes of one SPL image. Unsigned images get the BootROM's
 * own check (magic, length, SHA-256 of the body). A signed or encrypted
 * image's body can only be checked with keys held in OTP, so only its header
 * is checked here and the result is UNVERIFIED: it may or may not boot.
 */
typedef enum {
    OTA_SPL_INVALID = 0,
    OTA_SPL_VALID,
    OTA_SPL_UNVERIFIED,
    OTA_SPL_NO_MEMORY,
    OTA_SPL_READ_ERROR,
} ota_spl_state_e;

typedef rt_err_t (*ota_spl_read_fn)(const void *src, rt_uint64_t off, void *buf, rt_size_t len);

struct ota_spl_ram {
    const rt_uint8_t *data;
    rt_uint64_t       size;
};

static rt_err_t ota_spl_read_region(const void *src, rt_uint64_t off, void *buf, rt_size_t len)
{
    return ota_storage_region_read((const struct ota_region *)src, off, buf, len);
}

static rt_err_t ota_spl_read_ram(const void *src, rt_uint64_t off, void *buf, rt_size_t len)
{
    const struct ota_spl_ram *m = (const struct ota_spl_ram *)src;

    if (off > m->size || len > m->size - off)
        return -RT_EINVAL;
    rt_memcpy(buf, m->data + off, len);
    return RT_EOK;
}

/* Undo the NOR/NAND storage format: bytes reversed in every 32-bit word */
static void ota_spl_unswap(rt_uint8_t *p, rt_size_t len)
{
    for (rt_size_t i = 0; i + 4 <= len; i += 4) {
        rt_uint8_t t0 = p[i], t1 = p[i + 1];

        p[i] = p[i + 3];
        p[i + 1] = p[i + 2];
        p[i + 2] = t1;
        p[i + 3] = t0;
    }
}

/*
 * Check the SPL image readable through rd() (at most avail bytes). On success
 * *extent is the number of stored bytes the image spans, header included (the
 * swapped format pads the body to whole words). Only a recognized signed
 * header is UNVERIFIED; failure to perform the check is a separate result.
 */
static ota_spl_state_e ota_spl_image_state(ota_spl_read_fn rd, const void *src, rt_uint64_t avail,
                                           rt_bool_t swapped, rt_uint64_t *extent)
{
    rt_uint8_t sig[OTA_SHA256_DIGEST_LENGTH];
    rt_uint8_t digest[OTA_SHA256_DIGEST_LENGTH];
    rt_uint32_t magic, length, crypto;
    rt_uint64_t stored, off;
    ota_sha256_ctx sha;
    ota_spl_state_e st = OTA_SPL_READ_ERROR;
    rt_uint8_t *buf;

    *extent = 0;
    if (avail < K230_FW_HEAD_SIZE)
        return OTA_SPL_INVALID;
    buf = (rt_uint8_t *)rt_malloc(OTA_VERIFY_BUF_SIZE);
    if (!buf)
        return OTA_SPL_NO_MEMORY;
    if (rd(src, 0, buf, K230_FW_HEAD_SIZE) != RT_EOK)
        goto out;
    if (swapped)
        ota_spl_unswap(buf, K230_FW_HEAD_SIZE);
    rt_memcpy(&magic, buf, 4);
    rt_memcpy(&length, buf + 4, 4);
    rt_memcpy(&crypto, buf + 8, 4);
    rt_memcpy(sig, buf + K230_FW_HEAD_SHA_OFF, sizeof(sig));

    st = OTA_SPL_INVALID;
    if (magic != K230_FW_HEAD_MAGIC || length == 0)
        goto out;
    stored = swapped ? (((rt_uint64_t)length + 3u) & ~(rt_uint64_t)3u) : length;
    if (stored > avail - K230_FW_HEAD_SIZE)
        goto out;
    *extent = K230_FW_HEAD_SIZE + stored;
    if (crypto != K230_FW_CRYPTO_NONE) {
        if (crypto == K230_FW_CRYPTO_SM || crypto == K230_FW_CRYPTO_INTL)
            st = OTA_SPL_UNVERIFIED;
        goto out;
    }

    ota_sha256_init(&sha);
    for (off = 0; off < stored;) {
        rt_size_t chunk = (stored - off > OTA_VERIFY_BUF_SIZE) ? OTA_VERIFY_BUF_SIZE
                                                              : (rt_size_t)(stored - off);
        rt_uint64_t left = (rt_uint64_t)length - off;

        if (rd(src, K230_FW_HEAD_SIZE + off, buf, chunk) != RT_EOK) {
            st = OTA_SPL_READ_ERROR;
            goto out;
        }
        if (swapped)
            ota_spl_unswap(buf, chunk); /* chunk is whole words: stored and the buffer are */
        /* The swap padding past length is not part of the image */
        ota_sha256_update(&sha, buf, (left < chunk) ? (rt_size_t)left : chunk);
        off += chunk;
    }
    ota_sha256_final(&sha, digest);
    st = ota_digest_equal(digest, sig, sizeof(sig)) ? OTA_SPL_VALID : OTA_SPL_INVALID;
out:
    rt_free(buf);
    return st;
}

static ota_spl_state_e ota_spl_region_state(const struct ota_region *r, rt_uint64_t *extent)
{
    ota_spl_state_e st = ota_spl_image_state(ota_spl_read_region, r, r->size,
                                             ota_spl_expected_magic() == K230_FW_HEAD_MAGIC_SWAPPED, extent);
    if (st == OTA_SPL_READ_ERROR || st == OTA_SPL_NO_MEMORY) {
        /* An unreadable installed copy might still boot. Do not classify
         * it as torn from a partially read header. */
        *extent = 0;
        return OTA_SPL_UNVERIFIED;
    }
    return st;
}

typedef enum {
    OTA_SPL_ORDER_B_FIRST = 0,
    OTA_SPL_ORDER_A_FIRST,
    OTA_SPL_ORDER_REFUSE,
} ota_spl_order_e;

/*
 * Both copies are to be rewritten: pick the one to erase first so that the
 * other still boots while it is written. The BootROM booted this board from a
 * copy it accepted, so a copy known to be INVALID cannot be the one keeping it
 * alive. Two signed copies that differ, neither of them a (partial) write of
 * this package, cannot be told apart here: refuse rather than guess (one of
 * them may be torn by an earlier, interrupted update).
 */
static ota_spl_order_e ota_spl_pick_order(ota_spl_state_e a, ota_spl_state_e b, rt_bool_t identical)
{
    if (a == OTA_SPL_VALID)
        return OTA_SPL_ORDER_B_FIRST;
    if (b == OTA_SPL_VALID)
        return OTA_SPL_ORDER_A_FIRST;
    if (b == OTA_SPL_INVALID)
        return OTA_SPL_ORDER_B_FIRST; /* spl_a, if anything, is what boots */
    if (a == OTA_SPL_INVALID)
        return OTA_SPL_ORDER_A_FIRST;
    return identical ? OTA_SPL_ORDER_B_FIRST : OTA_SPL_ORDER_REFUSE;
}

/* ==================== Session & Package Parsing ==================== */

static void ota_session_free_buffers_locked(void)
{
    if (g_sess.hdr_buf) {
        rt_free(g_sess.hdr_buf);
        g_sess.hdr_buf = RT_NULL;
    }
    if (g_sess.tbl_buf) {
        rt_free(g_sess.tbl_buf);
        g_sess.tbl_buf = RT_NULL;
    }
    for (rt_uint32_t i = 0; i < KOTA_MAX_COMPS; i++) {
        if (g_sess.targets[i].ram) {
            rt_free(g_sess.targets[i].ram);
            g_sess.targets[i].ram = RT_NULL;
        }
    }
}

static void ota_session_reset_locked(void)
{
    ota_session_free_buffers_locked();
    rt_memset(&g_sess, 0, sizeof(g_sess));
    g_sess.stage = OTA_STAGE_IDLE;
    g_sess.last_error = OTA_ERR_OK;
}

static void ota_session_fail_locked(ota_err_e err)
{
    g_sess.invalid = RT_TRUE;
    g_sess.stage = OTA_STAGE_FAILED;
    g_sess.last_error = err;
}

/*
 * OTA_IOC_FS_LOCK / OTA_IOC_FS_UNLOCK: serialise libk230_ota's FS overlay
 * transactions across processes (CanMV startup recovery, the
 * CONFIG_OTA_FS_RECOVER_CMD boot hook, msh-launched ota.elf). Owned like a
 * session: by pid, and a dead owner's lock is taken over. Never blocks here,
 * so g_ota_lock is held only briefly; userspace polls on EBUSY.
 */
static rt_bool_t g_fs_lock_held;
static int       g_fs_lock_pid;

static int ota_ioc_fs_lock_locked(void)
{
    int pid = ota_current_pid();

    if (g_fs_lock_held && g_fs_lock_pid != pid) {
        if (ota_pid_alive(g_fs_lock_pid))
            return -EBUSY;
        LOG_W("FS overlay lock owner pid %d exited; releasing its lock", g_fs_lock_pid);
    }
    g_fs_lock_held = RT_TRUE;
    g_fs_lock_pid = pid;
    return 0;
}

static int ota_ioc_fs_unlock_locked(void)
{
    if (!g_fs_lock_held || g_fs_lock_pid != ota_current_pid())
        return -EPERM;
    g_fs_lock_held = RT_FALSE;
    return 0;
}

/* Clear a session whose owner process is gone; returns RT_TRUE if one is still live */
static rt_bool_t ota_session_busy_locked(void)
{
    if (!g_sess.active)
        return RT_FALSE;
    if (ota_pid_alive(g_sess.owner_pid))
        return RT_TRUE;
    LOG_W("OTA session owner pid %d exited; aborting its session", g_sess.owner_pid);
    ota_session_reset_locked();
    return RT_FALSE;
}

static ota_err_e ota_add_target_locked(struct ota_session_ctx *s, const char *name,
                                       rt_uint8_t comp_type, rt_uint64_t off,
                                       rt_uint64_t size, const rt_uint8_t sha256[32],
                                       struct ota_comp_target **out)
{
    struct ota_comp_target *t;

    if (s->target_count >= KOTA_MAX_COMPS)
        return OTA_ERR_INVALID_ARG;
    if (size == 0 || off + size < off)
        return OTA_ERR_INVALID_ARG;
    if (s->expected_total_size && off + size > s->expected_total_size) {
        LOG_E("comp '%s' payload [0x%llx, +0x%llx) exceeds package size 0x%llx", name,
              (unsigned long long)off, (unsigned long long)size,
              (unsigned long long)s->expected_total_size);
        return OTA_ERR_INVALID_ARG;
    }
    for (rt_uint32_t i = 0; i < s->target_count; i++) {
        if (rt_strncmp(s->targets[i].name, name, sizeof(s->targets[i].name)) == 0) {
            LOG_E("duplicate component '%s'", name);
            return OTA_ERR_INVALID_ARG;
        }
    }

    t = &s->targets[s->target_count++];
    rt_memset(t, 0, sizeof(*t));
    rt_strncpy(t->name, name, sizeof(t->name) - 1);
    t->comp_type = comp_type;
    t->payload_offset = off;
    t->payload_size = size;
    rt_memcpy(t->sha256, sha256, 32);
    ota_sha256_init(&t->sha);
    *out = t;
    return OTA_ERR_OK;
}

/* Only these images have A/B partitions; anything else (e.g. "spl") is refused */
static rt_bool_t ota_ab_name_allowed(const char *name)
{
    return (rt_strcmp(name, "rtt") == 0 || rt_strcmp(name, "rtapp") == 0 ||
            rt_strcmp(name, "bin") == 0) ? RT_TRUE : RT_FALSE;
}

static ota_err_e ota_add_ab_target_locked(struct ota_session_ctx *s, const char *name,
                                          rt_uint64_t off, rt_uint64_t size,
                                          const rt_uint8_t sha256[32])
{
    char toc_name[40];
    struct ota_partition *dst;
    struct ota_comp_target *t;
    ota_err_e err;

    if (!ota_ab_name_allowed(name)) {
        LOG_E("A/B component '%s' not allowed (rtt, rtapp, bin)", name);
        return OTA_ERR_INVALID_ARG;
    }
    rt_snprintf(toc_name, sizeof(toc_name), "%s_%c", name, s->target_slot ? 'b' : 'a');
    dst = ota_find_partition(toc_name);
    if (!dst) {
        LOG_E("A/B component '%s': TOC partition '%s' not found", name, toc_name);
        return OTA_ERR_NO_SPACE;
    }
    if (size > dst->size) {
        LOG_E("'%s' (%llu B) does not fit '%s' (%llu B)", name,
              (unsigned long long)size, toc_name, (unsigned long long)dst->size);
        return OTA_ERR_NO_SPACE;
    }

    err = ota_add_target_locked(s, name, KOTA_COMP_AB_RAW, off, size, sha256, &t);
    if (err != OTA_ERR_OK)
        return err;
    ota_part_region(dst, &t->dst);

    s->has_ab_update = RT_TRUE;
    if (rt_strcmp(name, "rtapp") == 0) {
        s->has_rtapp = RT_TRUE;
    } else if (rt_strcmp(name, "bin") == 0) {
        if (size < sizeof(t->head)) {
            LOG_E("'bin' image too small (%llu B)", (unsigned long long)size);
            return OTA_ERR_INVALID_ARG;
        }
        s->has_bin_ab = RT_TRUE;
        t->check_bin = RT_TRUE;
    }

    LOG_I("comp '%s' -> TOC '%s' (off=0x%llx size=%llu)", name, toc_name,
          (unsigned long long)dst->offset, (unsigned long long)size);
    return OTA_ERR_OK;
}

/*
 * SPL policy: unchanged -> skip. Changed without ALLOW_SPL -> skip and flag
 * it (the rest of the package still installs). Changed with ALLOW_SPL ->
 * stage in RAM; at commit rewrite the copies that differ, one at a time, the
 * order chosen so the other copy still boots (ota_install_spl_dual_locked()),
 * or the single `spl`. Nothing is erased before the whole image has arrived
 * and verified.
 */
static ota_err_e ota_plan_spl_locked(struct ota_session_ctx *s, const struct kota_comp_entry *c)
{
    struct ota_partition *spl_a = ota_find_partition("spl_a");
    struct ota_partition *spl_b = ota_find_partition("spl_b");
    struct ota_partition *spl_single = ota_find_partition("spl");
    struct ota_partition *cur = spl_a ? spl_a : spl_single;
    rt_bool_t dual = (spl_a && spl_b) ? RT_TRUE : RT_FALSE;
    struct ota_comp_target *t;
    struct ota_region cur_rgn;
    rt_uint8_t digest[OTA_SHA256_DIGEST_LENGTH];
    ota_err_e err;

    if (!cur) {
        LOG_E("SPL comp: no 'spl' or 'spl_a' in TOC");
        return OTA_ERR_NO_SPACE;
    }
    if (c->payload_size < 4) {
        LOG_E("SPL comp too small (%llu B)", (unsigned long long)c->payload_size);
        return OTA_ERR_INVALID_ARG;
    }
    if (c->payload_size > cur->size || (dual && c->payload_size > spl_b->size)) {
        LOG_E("SPL comp (%llu B) does not fit the SPL partition", (unsigned long long)c->payload_size);
        return OTA_ERR_NO_SPACE;
    }

    err = ota_add_target_locked(s, "spl", KOTA_COMP_SPL, c->payload_offset,
                                c->payload_size, c->sha256, &t);
    if (err != OTA_ERR_OK)
        return err;

    ota_part_region(cur, &cur_rgn);
    if (ota_region_sha256(&cur_rgn, c->payload_size, digest) == OTA_ERR_OK &&
        ota_digest_equal(digest, c->sha256, OTA_SHA256_DIGEST_LENGTH)) {
        rt_bool_t match = RT_TRUE;

        if (dual) {
            struct ota_region bak_rgn;

            ota_part_region(spl_b, &bak_rgn);
            match = (ota_region_sha256(&bak_rgn, c->payload_size, digest) == OTA_ERR_OK &&
                     ota_digest_equal(digest, c->sha256, OTA_SHA256_DIGEST_LENGTH))
                    ? RT_TRUE : RT_FALSE;
        }
        if (match) {
            t->skip_write = RT_TRUE;
            LOG_I("SPL unchanged (matches installed SPL), skipping");
            return OTA_ERR_OK;
        }
    }
    if (!(s->begin_flags & OTA_BEGIN_FLAG_ALLOW_SPL)) {
        t->skip_write = RT_TRUE;
        s->result_flags |= OTA_RESULT_FLAG_SPL_SKIPPED;
        LOG_W("package SPL differs from the installed SPL; skipped (ALLOW_SPL not set)");
        return OTA_ERR_OK;
    }
    if (c->payload_size > OTA_SPL_RAM_MAX) {
        LOG_E("SPL comp too large to stage (%llu B)", (unsigned long long)c->payload_size);
        return OTA_ERR_NO_SPACE;
    }
    t->ram = (rt_uint8_t *)rt_malloc((rt_size_t)c->payload_size);
    if (!t->ram)
        return OTA_ERR_NO_SPACE;

    if (dual) {
        ota_part_region(spl_b, &t->dst);
        ota_part_region(spl_a, &t->dst2);
        t->has_dst2 = RT_TRUE;
    } else {
        ota_part_region(cur, &t->dst);
        LOG_W("single-copy SPL update: a power cut while writing it bricks the board");
    }
    LOG_I("SPL update staged in RAM (%llu B, %s)", (unsigned long long)c->payload_size,
          dual ? "spl_a + spl_b" : "spl");
    return OTA_ERR_OK;
}

/*
 * Before any byte of the target slot is erased, record in metadata that it
 * holds nothing bootable, so SPL can never fall back into a half-written
 * slot. The running slot is the one that stays bootable.
 */
static ota_err_e ota_prepare_target_slot_locked(struct ota_session_ctx *s)
{
    struct ota_meta_v2 meta;
    int cur_copy = 1;
    rt_uint8_t a = s->active_slot;
    rt_uint8_t t = s->target_slot;
    rt_bool_t changed = RT_FALSE;

    if (s->legacy) {
        if (ota_legacy_invalidate_slot(t) != RT_EOK) {
            LOG_E("legacy SPL: cannot invalidate slot %c before overwriting it", t ? 'B' : 'A');
            return OTA_ERR_META_COMMIT;
        }
        return OTA_ERR_OK;
    }

    if (ota_meta_load(&meta, &cur_copy) != RT_EOK)
        return OTA_ERR_IO;

    if (meta.slots[a].state != OTA_SLOT_GOOD) {
        meta.slots[a].state = OTA_SLOT_GOOD;
        meta.slots[a].tries_left = 0;
        changed = RT_TRUE;
    }
    if (meta.slots[t].state != OTA_SLOT_EMPTY) {
        rt_memset(&meta.slots[t], 0, sizeof(meta.slots[t]));
        meta.slots[t].state = OTA_SLOT_EMPTY;
        changed = RT_TRUE;
    }
    if (meta.preferred_slot != a) {
        meta.preferred_slot = a;
        changed = RT_TRUE;
    }
    if (changed && ota_meta_commit(&meta, &cur_copy) != RT_EOK)
        return OTA_ERR_META_COMMIT;
    return OTA_ERR_OK;
}

static ota_err_e ota_check_ab_pair_locked(struct ota_session_ctx *s, rt_bool_t seen_rtt,
                                          rt_bool_t seen_rtapp, rt_uint32_t hdr_flags)
{
    if (seen_rtt && !seen_rtapp) {
        struct ota_partition *rtapp_dst = ota_find_partition(s->target_slot ? "rtapp_b" : "rtapp_a");

        if (rtapp_dst && ((hdr_flags & KOTA_HDR_FLAG_REQUIRE_AB_PAIR) ||
                          !(s->begin_flags & OTA_BEGIN_FLAG_ALLOW_PARTIAL))) {
            LOG_E("package has 'rtt' without 'rtapp' (pass ALLOW_PARTIAL to override)");
            return OTA_ERR_INVALID_ARG;
        }
    }
    return OTA_ERR_OK;
}

/* Parse the verified KOTA v2 manifest (4096 B) */
static ota_err_e ota_parse_kota_header_locked(struct ota_session_ctx *s)
{
    const struct kota_hdr *hdr = (const struct kota_hdr *)s->hdr_buf;
    struct ota_meta_v2 meta;
    int cur_copy = 1;
    rt_uint32_t min_rb = 0;
    rt_uint32_t crc_calc;
    ota_err_e err;
    rt_bool_t seen_rtt = RT_FALSE, seen_rtapp = RT_FALSE;
    ota_sha256_ctx msha;

    if (!s->legacy) {
        if (ota_meta_load(&meta, &cur_copy) != RT_EOK)
            return OTA_ERR_IO;
        min_rb = meta.min_rollback_index;
    }

    crc_calc = ota_crc32(hdr, offsetof(struct kota_hdr, header_crc32));
    err = ota_verify_kota_manifest(hdr, crc_calc, s->begin_flags, min_rb);
    if (err != OTA_ERR_OK)
        return err;

    s->pkg_fw_version = hdr->fw_version;
    s->pkg_rollback_index = hdr->rollback_index;
    rt_memcpy(s->pkg_fw_ver_str, hdr->fw_ver_str, sizeof(s->pkg_fw_ver_str) - 1);
    s->pkg_fw_ver_str[sizeof(s->pkg_fw_ver_str) - 1] = '\0';
    if (hdr->total_pkg_size > 0) {
        if (s->expected_total_size && s->expected_total_size != hdr->total_pkg_size) {
            if (s->expected_total_size < hdr->total_pkg_size) {
                LOG_E("package truncated: caller total_size %llu < package total %llu",
                      (unsigned long long)s->expected_total_size,
                      (unsigned long long)hdr->total_pkg_size);
                return OTA_ERR_TRUNCATED;
            }
            LOG_E("caller total_size %llu != package total %llu",
                  (unsigned long long)s->expected_total_size,
                  (unsigned long long)hdr->total_pkg_size);
            return OTA_ERR_INVALID_ARG;
        }
        s->expected_total_size = hdr->total_pkg_size;
    }

    /* SHA-256 of the header exactly as streamed identifies the slot contents */
    ota_sha256_init(&msha);
    ota_sha256_update(&msha, (const rt_uint8_t *)hdr, sizeof(*hdr));
    ota_sha256_final(&msha, s->manifest_sha256);

    for (rt_uint32_t i = 0; i < hdr->comp_count; i++) {
        const struct kota_comp_entry *c = &hdr->comps[i];
        char cname[33];

        rt_memcpy(cname, c->name, 32);
        cname[32] = '\0';

        if (c->payload_offset < KOTA_HDR_SIZE || c->payload_size == 0 ||
            c->payload_offset + c->payload_size < c->payload_offset) {
            LOG_E("comp[%u] '%s' invalid bounds", i, cname);
            return OTA_ERR_INVALID_ARG;
        }

        if (c->comp_type == KOTA_COMP_FS_BUNDLE) {
            struct ota_comp_target *t;

            if (rt_strncmp(cname, "fs:/", 4) != 0) {
                LOG_E("FS bundle '%s' must be named fs:/<mount>", cname);
                return OTA_ERR_INVALID_ARG;
            }
            /* Hashed in flight; VERIFY_COMMIT requires it complete and intact */
            err = ota_add_target_locked(s, cname, KOTA_COMP_FS_BUNDLE, c->payload_offset,
                                        c->payload_size, c->sha256, &t);
            if (err != OTA_ERR_OK)
                return err;
            t->stream_hash = RT_TRUE;
            s->has_fs_bundle = RT_TRUE;
            LOG_I("comp '%s' (FS bundle, %llu B) -> applied by userspace",
                  cname, (unsigned long long)c->payload_size);
        } else if (c->comp_type == KOTA_COMP_AB_RAW) {
            err = ota_add_ab_target_locked(s, cname, c->payload_offset, c->payload_size, c->sha256);
            if (err != OTA_ERR_OK)
                return err;
            if (rt_strcmp(cname, "rtt") == 0)
                seen_rtt = RT_TRUE;
            else if (rt_strcmp(cname, "rtapp") == 0)
                seen_rtapp = RT_TRUE;
        } else if (c->comp_type == KOTA_COMP_SPL) {
            err = ota_plan_spl_locked(s, c);
            if (err != OTA_ERR_OK)
                return err;
        } else {
            LOG_E("unknown comp_type=%u for '%s'", c->comp_type, cname);
            return OTA_ERR_INVALID_ARG;
        }
    }

    err = ota_check_ab_pair_locked(s, seen_rtt, seen_rtapp, hdr->flags);
    if (err != OTA_ERR_OK)
        return err;

    if (s->has_ab_update) {
        err = ota_prepare_target_slot_locked(s);
        if (err != OTA_ERR_OK)
            return err;
    }

    s->header_done = RT_TRUE;
    s->ready_to_write = RT_TRUE;
    s->stage = OTA_STAGE_WRITING;
    return OTA_ERR_OK;
}

/* Legacy KDIMG header parse */
static ota_err_e ota_kd_parse_header_locked(struct ota_session_ctx *s)
{
    struct kd_img_hdr *hdr_view = (struct kd_img_hdr *)s->hdr_buf;
    rt_uint32_t saved_crc, crc;

    if (ota_verify_signature_required(s->begin_flags)) {
        LOG_E("legacy unsigned KDIMG rejected: signatures are required");
        return OTA_ERR_BAD_SIGNATURE;
    }

    saved_crc = hdr_view->img_hdr_crc32;
    hdr_view->img_hdr_crc32 = 0;
    crc = ota_crc32(hdr_view, sizeof(*hdr_view));
    hdr_view->img_hdr_crc32 = saved_crc;
    if (crc != saved_crc) {
        LOG_E("kdimg header crc mismatch: calc=0x%08x img=0x%08x", crc, saved_crc);
        return OTA_ERR_BAD_CRC;
    }

    if (hdr_view->part_tbl_num == 0 || hdr_view->part_tbl_num > KDIMG_MAX_PART_NUM)
        return OTA_ERR_INVALID_ARG;

    s->kd_hdr = *hdr_view;
    s->tbl_num = hdr_view->part_tbl_num;
    s->tbl_total = (rt_size_t)s->tbl_num * KDIMG_PART_ENTRY_SIZE;
    if (KDIMG_HDR_SIZE + s->tbl_total > KDIMG_CONTENT_START_OFF)
        return OTA_ERR_INVALID_ARG;

    s->tbl_buf = (rt_uint8_t *)rt_malloc(s->tbl_total);
    if (!s->tbl_buf)
        return OTA_ERR_NO_SPACE;

    s->tbl_have = 0;
    s->header_done = RT_TRUE;
    return OTA_ERR_OK;
}

static ota_err_e ota_kd_parse_part_table_locked(struct ota_session_ctx *s)
{
    const struct kd_img_part *part_rtt = RT_NULL, *part_rtapp = RT_NULL;
    ota_err_e err;

    if (ota_crc32(s->tbl_buf, s->tbl_total) != s->kd_hdr.part_tbl_crc32)
        return OTA_ERR_BAD_CRC;

    for (rt_uint32_t i = 0; i < s->tbl_num; i++) {
        struct kd_img_part *p = (struct kd_img_part *)(s->tbl_buf + (rt_size_t)i * KDIMG_PART_ENTRY_SIZE);

        if (p->part_magic != KDIMG_PART_MAGIC)
            return OTA_ERR_BAD_MAGIC;
        if (rt_strncmp(p->part_name, "rtt", sizeof(p->part_name)) == 0)
            part_rtt = p;
        else if (rt_strncmp(p->part_name, "rtapp", sizeof(p->part_name)) == 0)
            part_rtapp = p;
    }

    if (!part_rtt || part_rtt->part_content_offset < KDIMG_CONTENT_START_OFF)
        return OTA_ERR_INVALID_ARG;
    if (part_rtapp && part_rtapp->part_content_offset < KDIMG_CONTENT_START_OFF)
        return OTA_ERR_INVALID_ARG;

    rt_strncpy(s->pkg_fw_ver_str, s->kd_hdr.image_info, sizeof(s->pkg_fw_ver_str) - 1);
    rt_memcpy(s->manifest_sha256, part_rtt->part_content_sha256, 32);

    err = ota_add_ab_target_locked(s, "rtt", part_rtt->part_content_offset,
                                   part_rtt->part_content_size, part_rtt->part_content_sha256);
    if (err != OTA_ERR_OK)
        return err;
    if (part_rtapp) {
        err = ota_add_ab_target_locked(s, "rtapp", part_rtapp->part_content_offset,
                                       part_rtapp->part_content_size,
                                       part_rtapp->part_content_sha256);
        if (err != OTA_ERR_OK)
            return err;
    }
    err = ota_check_ab_pair_locked(s, RT_TRUE, part_rtapp != RT_NULL, 0);
    if (err != OTA_ERR_OK)
        return err;

    err = ota_prepare_target_slot_locked(s);
    if (err != OTA_ERR_OK)
        return err;

    s->ready_to_write = RT_TRUE;
    s->stage = OTA_STAGE_WRITING;
    LOG_I("KDIMG target slot=%c (active=%c), rtt=0x%xB, rtapp=0x%xB",
          s->target_slot ? 'B' : 'A', s->active_slot ? 'B' : 'A',
          part_rtt->part_content_size, part_rtapp ? part_rtapp->part_content_size : 0);
    return OTA_ERR_OK;
}

/*
 * The A/B "bin" slice is mounted by ota_bin_ab.c: read-only CROMFS on SPI
 * NOR/NAND (no in-place FAT writes there), CROMFS or FAT on eMMC/SD. Refuse an
 * image the new slot could not mount, before its partition is erased. The running
 * kernel's CROMFS support stands in for the new kernel's.
 */
static ota_err_e ota_check_bin_image(const rt_uint8_t head[8])
{
    rt_bool_t cromfs = (rt_memcmp(head, "CROMFSMG", 8) == 0) ? RT_TRUE : RT_FALSE;

    if (cromfs) {
#ifdef RT_USING_DFS_CROMFS
        return OTA_ERR_OK;
#else
        LOG_E("'bin' is a CROMFS image, but this kernel is built without RT_USING_DFS_CROMFS");
        return OTA_ERR_BAD_MAGIC;
#endif
    }
    if (g_storage_info.boot_medium == SYSCTL_BOOT_NORFLASH ||
        g_storage_info.boot_medium == SYSCTL_BOOT_NANDFLASH) {
        LOG_E("'bin' on SPI flash must be a CROMFS image (magic 'CROMFSMG')");
        return OTA_ERR_BAD_MAGIC;
    }
    return OTA_ERR_OK;
}

static ota_err_e ota_write_target_chunk(struct ota_comp_target *t, rt_uint64_t start,
                                        rt_uint64_t end, const rt_uint8_t *buf)
{
    rt_uint64_t r_start = t->payload_offset;
    rt_uint64_t r_end = r_start + t->payload_size;
    rt_uint64_t ov_start, ov_end, rel_off;
    rt_size_t len, held = 0;
    const rt_uint8_t *src;

    if (t->skip_write || end <= r_start || start >= r_end)
        return OTA_ERR_OK;

    ov_start = (start > r_start) ? start : r_start;
    ov_end = (end < r_end) ? end : r_end;
    len = (rt_size_t)(ov_end - ov_start);
    rel_off = ov_start - r_start;
    src = buf + (ov_start - start);

    if (rel_off != t->written) {
        LOG_E("'%s': out-of-order data at +0x%llx (have 0x%llx)", t->name,
              (unsigned long long)rel_off, (unsigned long long)t->written);
        return OTA_ERR_INVALID_ARG;
    }

    if (t->stream_hash) {
        ota_sha256_update(&t->sha, src, len);
        t->written += len;
        return OTA_ERR_OK;
    }

    /*
     * 'bin': nothing is erased until the image's first 8 bytes are known
     * good, even when they arrive split across write() calls. Bytes held
     * back so far are exactly [0, rel_off) and go out ahead of this chunk.
     */
    if (t->check_bin && t->head_len < sizeof(t->head)) {
        rt_size_t take = sizeof(t->head) - t->head_len;
        ota_err_e e;

        if (take > len)
            take = len;
        held = t->head_len;
        rt_memcpy(t->head + t->head_len, src, take);
        t->head_len += (rt_uint8_t)take;
        if (t->head_len < sizeof(t->head)) {
            t->written += len;
            return OTA_ERR_OK;
        }
        e = ota_check_bin_image(t->head);
        if (e != OTA_ERR_OK)
            return e;
    }

    if (t->ram) {
        rt_memcpy(t->ram + rel_off, src, len);
        ota_sha256_update(&t->sha, src, len);
        t->written += len;
        if (rel_off < 4 && t->written >= 4) {
            rt_uint32_t magic;

            rt_memcpy(&magic, t->ram, 4);
            if (magic != ota_spl_expected_magic()) {
                LOG_E("SPL payload magic 0x%08x, expected 0x%08x for this boot medium",
                      magic, ota_spl_expected_magic());
                return OTA_ERR_BAD_MAGIC;
            }
        }
        return OTA_ERR_OK;
    }

    if (!t->erased) {
        if (ota_storage_region_erase(&t->dst, 0, t->payload_size) != RT_EOK) {
            LOG_E("erase '%s' target failed", t->name);
            return OTA_ERR_IO;
        }
        t->erased = RT_TRUE;
    }
    if (held && ota_storage_region_write(&t->dst, 0, t->head, held) != RT_EOK) {
        LOG_E("write '%s' failed at +0x0", t->name);
        return OTA_ERR_IO;
    }
    if (ota_storage_region_write(&t->dst, rel_off, src, len) != RT_EOK) {
        LOG_E("write '%s' failed at +0x%llx", t->name, (unsigned long long)rel_off);
        return OTA_ERR_IO;
    }
    t->written += len;
    return OTA_ERR_OK;
}

static ota_err_e ota_stream_write_locked(struct ota_session_ctx *s, const rt_uint8_t *buf, rt_size_t size)
{
    rt_uint64_t pos = s->file_pos;
    const rt_uint8_t *p = buf;
    rt_size_t left = size;
    ota_err_e err;

    if (s->expected_total_size && (pos > s->expected_total_size ||
                                   (rt_uint64_t)size > s->expected_total_size - pos)) {
        LOG_E("data past the end of the package (pos=%llu len=%lu total=%llu)",
              (unsigned long long)pos, (unsigned long)size,
              (unsigned long long)s->expected_total_size);
        return OTA_ERR_INVALID_ARG;
    }

    /* Step 1: package format from the first 4 bytes */
    if (s->pkg_fmt == OTA_PKG_UNKNOWN) {
        rt_size_t need = 4 - s->hdr_have;
        rt_size_t cp = (left > need) ? need : left;
        rt_uint32_t magic = 0;

        rt_memcpy(s->hdr_buf + s->hdr_have, p, cp);
        s->hdr_have += cp;
        p += cp;
        left -= cp;
        pos += cp;

        if (s->hdr_have < 4)
            return OTA_ERR_OK;

        rt_memcpy(&magic, s->hdr_buf, 4);
        if (magic == KOTA_HDR_MAGIC) {
            s->pkg_fmt = OTA_PKG_KOTA;
        } else if (magic == KDIMG_HDR_MAGIC) {
            s->pkg_fmt = OTA_PKG_KDIMG;
        } else {
            LOG_E("unknown OTA package magic: 0x%08x", magic);
            return OTA_ERR_BAD_MAGIC;
        }
    }

    /* Step 2: buffer the header */
    if (!s->header_done && left) {
        rt_size_t hdr_target = (s->pkg_fmt == OTA_PKG_KOTA) ? KOTA_HDR_SIZE : KDIMG_HDR_SIZE;
        rt_size_t need = hdr_target - s->hdr_have;
        rt_size_t cp = (left > need) ? need : left;

        rt_memcpy(s->hdr_buf + s->hdr_have, p, cp);
        s->hdr_have += cp;
        p += cp;
        left -= cp;
        pos += cp;

        if (s->hdr_have >= hdr_target) {
            if (s->pkg_fmt == OTA_PKG_KOTA)
                err = ota_parse_kota_header_locked(s);
            else
                err = ota_kd_parse_header_locked(s);
            if (err != OTA_ERR_OK)
                return err;
        }
    }

    /* Step 3 (KDIMG only): buffer the partition table */
    if (s->pkg_fmt == OTA_PKG_KDIMG && s->header_done && !s->ready_to_write && left) {
        rt_size_t need = s->tbl_total - s->tbl_have;
        rt_size_t cp = (left > need) ? need : left;

        rt_memcpy(s->tbl_buf + s->tbl_have, p, cp);
        s->tbl_have += cp;
        p += cp;
        left -= cp;
        pos += cp;

        if (s->tbl_have >= s->tbl_total) {
            err = ota_kd_parse_part_table_locked(s);
            if (err != OTA_ERR_OK)
                return err;
        }
    }

    if (!s->ready_to_write || !left)
        return OTA_ERR_OK;

    /* Step 4: route payload bytes to every component they belong to */
    for (rt_uint32_t i = 0; i < s->target_count; i++) {
        err = ota_write_target_chunk(&s->targets[i], pos, pos + left, p);
        if (err != OTA_ERR_OK)
            return err;
    }
    return OTA_ERR_OK;
}

static rt_bool_t ota_region_holds(const struct ota_region *r, rt_uint64_t len, const rt_uint8_t sha[32])
{
    rt_uint8_t digest[OTA_SHA256_DIGEST_LENGTH];

    return (ota_region_sha256(r, len, digest) == OTA_ERR_OK &&
            ota_digest_equal(digest, sha, OTA_SHA256_DIGEST_LENGTH)) ? RT_TRUE : RT_FALSE;
}

/*
 * A signed copy cannot be checked here, but one that starts with this
 * package's header is either this image (as bootable as the package being
 * installed) or a write of it that was cut short (not bootable).
 */
static ota_spl_state_e ota_spl_signed_vs_package(const struct ota_region *r, ota_spl_state_e st,
                                                 rt_uint64_t ext, const struct ota_comp_target *t)
{
    rt_uint8_t da[OTA_SHA256_DIGEST_LENGTH], dp[OTA_SHA256_DIGEST_LENGTH];
    ota_sha256_ctx sha;
    rt_uint8_t *head;
    rt_bool_t same_head;

    if (st != OTA_SPL_UNVERIFIED || ext < K230_FW_HEAD_SIZE || ext > t->payload_size)
        return st;
    head = (rt_uint8_t *)rt_malloc(K230_FW_HEAD_SIZE);
    if (!head)
        return st;
    same_head = (ota_storage_region_read(r, 0, head, K230_FW_HEAD_SIZE) == RT_EOK &&
                 rt_memcmp(head, t->ram, K230_FW_HEAD_SIZE) == 0) ? RT_TRUE : RT_FALSE;
    rt_free(head);
    if (!same_head || ota_region_sha256(r, ext, da) != OTA_ERR_OK)
        return st;
    ota_sha256_init(&sha);
    ota_sha256_update(&sha, t->ram, (rt_size_t)ext);
    ota_sha256_final(&sha, dp);
    return ota_digest_equal(da, dp, sizeof(da)) ? OTA_SPL_VALID : OTA_SPL_INVALID;
}

/*
 * Dual SPL. Invariant: at every point of the update one copy the BootROM
 * accepts stays intact, so no single power cut leaves the board without an
 * SPL, including on a re-run after an interrupted update (spl_a torn, spl_b
 * already new) or with a different package. A copy that already holds the
 * package image is not rewritten; otherwise the copy that is not keeping the
 * board alive is rewritten first, and the second only once the first reads
 * back as the (BootROM-valid) package image.
 */
static ota_err_e ota_install_spl_dual_locked(struct ota_comp_target *t, rt_bool_t *wrote)
{
    const struct ota_region *a = &t->dst2, *b = &t->dst;
    rt_bool_t a_holds = ota_region_holds(a, t->payload_size, t->sha256);
    rt_bool_t b_holds = ota_region_holds(b, t->payload_size, t->sha256);
    ota_spl_state_e a_st, b_st;
    rt_uint64_t a_ext, b_ext;
    rt_bool_t identical = RT_FALSE;
    ota_spl_order_e order;
    ota_err_e err;

    if (a_holds && b_holds) {
        LOG_I("spl_a and spl_b already hold this SPL");
        return OTA_ERR_OK;
    }
    if (a_holds || b_holds) {
        /* The matching copy boots while the other one is rewritten */
        LOG_I("%s already holds this SPL; rewriting only %s", a_holds ? "spl_a" : "spl_b",
              a_holds ? "spl_b" : "spl_a");
        *wrote = RT_TRUE;
        return a_holds ? ota_write_region_verified("spl_b", b, t->ram, t->payload_size, t->sha256)
                       : ota_write_region_verified("spl_a", a, t->ram, t->payload_size, t->sha256);
    }

    a_st = ota_spl_region_state(a, &a_ext);
    b_st = ota_spl_region_state(b, &b_ext);
    a_st = ota_spl_signed_vs_package(a, a_st, a_ext, t);
    b_st = ota_spl_signed_vs_package(b, b_st, b_ext, t);
    if (a_st == OTA_SPL_UNVERIFIED && b_st == OTA_SPL_UNVERIFIED && a_ext && a_ext == b_ext) {
        rt_uint8_t da[OTA_SHA256_DIGEST_LENGTH], db[OTA_SHA256_DIGEST_LENGTH];

        identical = (ota_region_sha256(a, a_ext, da) == OTA_ERR_OK &&
                     ota_region_sha256(b, b_ext, db) == OTA_ERR_OK &&
                     ota_digest_equal(da, db, sizeof(da))) ? RT_TRUE : RT_FALSE;
    }
    order = ota_spl_pick_order(a_st, b_st, identical);
    LOG_I("SPL copies: spl_a=%d spl_b=%d (0 invalid, 1 valid, 2 signed/unchecked)", a_st, b_st);
    if (order == OTA_SPL_ORDER_REFUSE) {
        LOG_E("spl_a and spl_b are signed SPLs that differ and cannot be checked here, so the "
              "copy that boots is unknown; re-run the package of the interrupted SPL update first");
        return OTA_ERR_UNSUPPORTED;
    }

    *wrote = RT_TRUE;
    if (order == OTA_SPL_ORDER_A_FIRST) {
        err = ota_write_region_verified("spl_a", a, t->ram, t->payload_size, t->sha256);
        if (err == OTA_ERR_OK)
            err = ota_write_region_verified("spl_b", b, t->ram, t->payload_size, t->sha256);
    } else {
        err = ota_write_region_verified("spl_b", b, t->ram, t->payload_size, t->sha256);
        if (err == OTA_ERR_OK)
            err = ota_write_region_verified("spl_a", a, t->ram, t->payload_size, t->sha256);
    }
    return err;
}

static ota_err_e ota_install_spl_locked(struct ota_comp_target *t, rt_bool_t *wrote)
{
    rt_uint8_t digest[OTA_SHA256_DIGEST_LENGTH];
    ota_sha256_ctx sha = t->sha;
    struct ota_spl_ram img = { t->ram, t->payload_size };
    ota_spl_state_e state;
    rt_uint64_t ext;
    rt_uint32_t magic;

    *wrote = RT_FALSE;
    ota_sha256_final(&sha, digest);
    if (!ota_digest_equal(digest, t->sha256, OTA_SHA256_DIGEST_LENGTH)) {
        LOG_E("staged SPL SHA256 mismatch");
        return OTA_ERR_SHA256;
    }
    rt_memcpy(&magic, t->ram, 4);
    if (magic != ota_spl_expected_magic())
        return OTA_ERR_BAD_MAGIC;
    /* A copy is only a fallback if the image itself passes the BootROM check */
    state = ota_spl_image_state(ota_spl_read_ram, &img, t->payload_size,
                                magic == K230_FW_HEAD_MAGIC_SWAPPED, &ext);
    if (state == OTA_SPL_NO_MEMORY)
        return OTA_ERR_NO_SPACE;
    if (state == OTA_SPL_READ_ERROR)
        return OTA_ERR_IO;
    if (state != OTA_SPL_VALID && state != OTA_SPL_UNVERIFIED) {
        LOG_E("package SPL fails the BootROM header/SHA-256 check; not installing it");
        return OTA_ERR_BAD_MAGIC;
    }

    if (t->has_dst2)
        return ota_install_spl_dual_locked(t, wrote);
    *wrote = RT_TRUE;
    return ota_write_region_verified("spl", &t->dst, t->ram, t->payload_size, t->sha256);
}

/* ==================== IOCTL Implementations ==================== */

/*
 * This boot must settle an FS-only trial (confirm it, or roll it back): the
 * trial is armed for the booted slot and either SPL ran this boot as its trial
 * boot, or the overlay has been live since an earlier boot without SPL trial
 * support (an SPL predating FS trials, or one that could not record it).
 * Not set in the boot that armed it: that trial starts at the next boot.
 */
static rt_bool_t ota_fs_trial_boot(const struct ota_meta_v2 *m)
{
    rt_uint8_t af;

    if (!g_atag_ota_valid || !(m->global_flags & OTA_GFLAG_FS_TRIAL) ||
        (m->fs_slot & 1u) != (g_atag_ota.booted_slot & 1u))
        return RT_FALSE;
    af = g_atag_ota.reserved[0];
    if (af & OTA_ATAG_FS_TRIAL)
        return RT_TRUE;
    return (!g_fs_trial_armed_this_boot && !(af & OTA_ATAG_FS_REVERT)) ? RT_TRUE : RT_FALSE;
}

/* OTA_INFO_FLAG_FS_* for the current state */
static rt_uint16_t ota_fs_info_flags(const struct ota_meta_v2 *m)
{
    rt_uint16_t f = (rt_uint16_t)(m->global_flags & (OTA_GFLAG_FS_TRIAL | OTA_GFLAG_FS_REVERT));

    /* SPL requested a revert this boot even if its metadata write failed */
    if (g_atag_ota_valid && (g_atag_ota.reserved[0] & OTA_ATAG_FS_REVERT) && !g_atag_fs_revert_done) {
        f |= OTA_INFO_FLAG_FS_REVERT;
        f &= (rt_uint16_t)~OTA_INFO_FLAG_FS_TRIAL;
    }
    if (ota_fs_trial_boot(m))
        f |= OTA_INFO_FLAG_FS_TRIAL_BOOT;
    return f;
}

/*
 * An FS-only overlay revert that SPL requested (the metadata flag, or the
 * ATAG alone if SPL could not write the flag) and userspace has not carried
 * out yet: k230_ota_fs_recover() restores .ota/backup and then clears it with
 * OTA_IOC_FS_REVERT_DONE (older libraries: OTA_IOC_CONFIRM_BOOT). BEGIN and
 * VERIFY_COMMIT refuse with -EAGAIN until then, so no package is installed
 * over an overlay that is about to be reverted.
 */
static rt_bool_t ota_fs_revert_pending(const struct ota_meta_v2 *m)
{
    if (g_atag_ota_valid && (g_atag_ota.reserved[0] & OTA_ATAG_FS_REVERT) && !g_atag_fs_revert_done)
        return RT_TRUE;
    return (m->global_flags & OTA_GFLAG_FS_REVERT) ? RT_TRUE : RT_FALSE;
}

static int ota_ioc_get_info_locked(struct ota_ioc_info *out)
{
    struct ota_meta_v2 meta;
    int cur_copy = 1;
    rt_uint8_t active;

    rt_memset(out, 0, sizeof(*out));
    if (ota_storage_init() != RT_EOK)
        return -ENOSYS;

    if (g_legacy_spl) {
        struct ota_legacy_view v;

        active = ota_legacy_booted_or_guess();
        ota_legacy_read(&v);
        ota_legacy_to_meta(&v, &meta, active);
    } else {
        if (ota_meta_load(&meta, &cur_copy) != RT_EOK)
            return -EIO;
        active = g_atag_ota.booted_slot & 1u;
    }

    out->booted_slot = active;
    out->target_slot = active ^ 1u;
    out->preferred_slot = meta.preferred_slot;
    out->boot_reason = g_atag_ota_valid ? g_atag_ota.boot_reason : meta.last_boot_reason;
    out->wdt0_armed = g_guard.wdt_armed ? 1 : 0;
    out->atag_valid = g_atag_ota_valid ? 1 : 0;
    out->boot_medium = (rt_uint8_t)g_storage_info.boot_medium;
    out->legacy_spl = g_legacy_spl ? 1 : 0;
    out->wdt_timeout_sec = meta.wdt_timeout_sec;
    out->fs_flags = g_legacy_spl ? 0u : ota_fs_info_flags(&meta);
    out->min_rollback_index = meta.min_rollback_index;
    out->meta_seq = meta.seq;

    for (int i = 0; i < 2; i++) {
        out->slots[i].state = meta.slots[i].state;
        out->slots[i].tries_left = meta.slots[i].tries_left;
        out->slots[i].flags = meta.slots[i].flags;
        out->slots[i].fw_version = meta.slots[i].fw_version;
        out->slots[i].rollback_index = meta.slots[i].rollback_index;
        rt_strncpy(out->slots[i].fw_ver_str, meta.slots[i].fw_ver_str,
                   sizeof(out->slots[i].fw_ver_str) - 1);
        rt_memcpy(out->slots[i].manifest_sha256, meta.slots[i].manifest_sha256,
                  sizeof(out->slots[i].manifest_sha256));
    }
    return 0;
}

static int ota_ioc_begin_locked(const struct ota_ioc_begin *req)
{
    struct ota_meta_v2 meta;
    int cur_copy = 1;
    rt_uint8_t active;

    if (ota_session_busy_locked()) {
        LOG_W("OTA session already active (owner_pid=%d)", g_sess.owner_pid);
        return -EBUSY;
    }
    if (ota_storage_init() != RT_EOK)
        return -ENOSYS;

    if (g_legacy_spl) {
        int booted = ota_legacy_booted_slot();

        if (booted < 0)
            return -EIO;
        active = (rt_uint8_t)booted;
    } else {
        rt_uint8_t peer;

        if (ota_meta_load(&meta, &cur_copy) != RT_EOK)
            return -EIO;
        active = g_atag_ota.booted_slot & 1u;
        peer = active ^ 1u;
        if (meta.slots[active].state == OTA_SLOT_TRIAL || ota_fs_trial_boot(&meta)) {
            LOG_E("booted slot %c has an unconfirmed trial: confirm or roll back before updating",
                  active ? 'B' : 'A');
            g_sess.last_error = OTA_ERR_NOT_CONFIRMED;
            return -EPERM;
        }
        /*
         * Running a BAD slot normally means a rollback is pending a reboot.
         * But if SPL booted this slot already BAD because the peer failed to
         * load, a reboot cannot help: allow overwriting the unloadable peer.
         */
        if (meta.slots[active].state == OTA_SLOT_BAD && ota_slot_bootable(&meta, peer) &&
            !(g_atag_ota_valid && g_atag_ota.slot_state == OTA_SLOT_BAD &&
              g_atag_ota.boot_reason == OTA_BOOT_REASON_FALLBACK_LOAD_ERR)) {
            LOG_E("slot %c was rolled back; reboot into slot %c before updating",
                  active ? 'B' : 'A', peer ? 'B' : 'A');
            g_sess.last_error = OTA_ERR_NOT_CONFIRMED;
            return -EPERM;
        }
        if (ota_fs_revert_pending(&meta)) {
            LOG_W("FS overlay revert pending: run k230_ota_fs_recover() before updating");
            g_sess.last_error = OTA_ERR_BUSY;
            return -EAGAIN;
        }
    }
    if (req && req->wdt_timeout_sec != 0 && req->wdt_timeout_sec < OTA_MIN_WDT_SEC) {
        LOG_E("wdt_timeout_sec %u is below the %us minimum (SPL-to-kernel boot time)",
              (unsigned int)req->wdt_timeout_sec, (unsigned int)OTA_MIN_WDT_SEC);
        return -EINVAL;
    }

    ota_session_reset_locked();
    g_sess.hdr_buf = (rt_uint8_t *)rt_malloc(KOTA_HDR_SIZE);
    if (!g_sess.hdr_buf)
        return -ENOMEM;
    rt_memset(g_sess.hdr_buf, 0, KOTA_HDR_SIZE);

    g_sess.active = RT_TRUE;
    g_sess.owner_pid = ota_current_pid();
    g_sess.legacy = g_legacy_spl;
    g_sess.begin_flags = req ? req->flags : 0;
    g_sess.max_tries = (req && req->max_tries) ? req->max_tries : OTA_DEFAULT_MAX_TRIES;
    g_sess.wdt_timeout_sec = (req && req->wdt_timeout_sec) ? req->wdt_timeout_sec : OTA_DEFAULT_WDT_SEC;
    g_sess.expected_total_size = req ? req->total_size : 0;
    if (req && req->fw_ver_str[0] != '\0')
        rt_strncpy(g_sess.fw_ver_str_override, req->fw_ver_str, sizeof(g_sess.fw_ver_str_override) - 1);

    g_sess.active_slot = active;
    g_sess.target_slot = active ^ 1u;
    g_sess.stage = OTA_STAGE_HEADER;
    g_sess.last_error = OTA_ERR_OK;

    LOG_I("OTA session started (pid=%d, active=%c, target=%c%s)", g_sess.owner_pid,
          active ? 'B' : 'A', (active ^ 1u) ? 'B' : 'A', g_legacy_spl ? ", legacy SPL" : "");
    return 0;
}

static rt_err_t ota_legacy_commit_locked(struct ota_session_ctx *s, rt_uint32_t *new_ver)
{
    struct ota_legacy_view v;
    rt_uint32_t maxv, nv;
    rt_err_t ret;

    ota_legacy_read(&v);
    if (v.io_err)
        return -RT_EIO; /* an unread block may hold a higher version */
    maxv = (v.ver[0] > v.ver[1]) ? v.ver[0] : v.ver[1];
    if (maxv == 0xFFFFFFFFu)
        return -RT_ERROR;
    /* The old SPL boots the higher version, so the target must exceed the running one */
    nv = maxv + 1u;
    if (s->pkg_fw_version > nv)
        nv = s->pkg_fw_version;

    ret = ota_legacy_write_slot(s->target_slot, nv);
    if (ret != RT_EOK)
        return ret;

    /* An 'OTM2' block left in the running slot's half would make a later v2 SPL ignore this update */
    if (!v.valid[s->active_slot] && v.v2_block[s->active_slot]) {
        if (ota_legacy_invalidate_slot(s->active_slot) != RT_EOK)
            LOG_W("could not clear stale v2 block in slot %c half", s->active_slot ? 'B' : 'A');
    }
    *new_ver = nv;
    return RT_EOK;
}

static int ota_ioc_verify_commit_locked(struct ota_ioc_result *res)
{
    struct ota_meta_v2 meta;
    int cur_copy = 1;
    ota_err_e err = OTA_ERR_OK;
    rt_uint32_t new_ver = 0;

    rt_memset(res, 0, sizeof(*res));

    if (!g_sess.active) {
        res->error = OTA_ERR_NOT_STARTED;
        return -EINVAL;
    }
    if (g_sess.owner_pid != ota_current_pid()) {
        res->error = OTA_ERR_BUSY;
        return -EBUSY;
    }
    if (g_sess.invalid) {
        res->error = g_sess.last_error ? g_sess.last_error : OTA_ERR_INVALID_ARG;
        return -EIO;
    }
    if (!g_sess.ready_to_write || g_sess.target_count == 0 ||
        (g_sess.expected_total_size && g_sess.file_pos != g_sess.expected_total_size)) {
        LOG_E("package truncated: received %llu of %llu B",
              (unsigned long long)g_sess.file_pos, (unsigned long long)g_sess.expected_total_size);
        err = OTA_ERR_TRUNCATED;
        goto fail;
    }

    /* Every component, FS bundles included, must have arrived in full */
    for (rt_uint32_t i = 0; i < g_sess.target_count; i++) {
        struct ota_comp_target *t = &g_sess.targets[i];

        if (t->skip_write)
            continue;
        if (t->written != t->payload_size) {
            LOG_E("truncated comp '%s': %llu/%llu B", t->name,
                  (unsigned long long)t->written, (unsigned long long)t->payload_size);
            err = OTA_ERR_TRUNCATED;
            goto fail;
        }
        if (t->stream_hash) {
            rt_uint8_t digest[OTA_SHA256_DIGEST_LENGTH];
            ota_sha256_ctx sha = t->sha;

            ota_sha256_final(&sha, digest);
            if (!ota_digest_equal(digest, t->sha256, OTA_SHA256_DIGEST_LENGTH)) {
                LOG_E("comp '%s' SHA256 mismatch", t->name);
                err = OTA_ERR_SHA256;
                goto fail;
            }
        }
    }

    /*
     * A revert requested since BEGIN (e.g. OTA_IOC_ROLLBACK of an FS-only
     * trial) invalidates the session: abort it before recovery, then begin
     * again. Use one metadata snapshot under g_ota_lock through commit.
     */
    if (!g_sess.legacy) {
        if (ota_meta_load(&meta, &cur_copy) != RT_EOK) {
            err = OTA_ERR_META_COMMIT;
            goto fail;
        }
        if (ota_fs_revert_pending(&meta)) {
            LOG_W("FS revert pending: abort this session, recover, and start a new update");
            ota_session_fail_locked(OTA_ERR_BUSY);
            res->error = OTA_ERR_BUSY;
            return -EAGAIN;
        }
    }

    g_sess.stage = OTA_STAGE_VERIFYING;
    if (ota_storage_sync() != RT_EOK) {
        err = OTA_ERR_IO;
        goto fail;
    }

    for (rt_uint32_t i = 0; i < g_sess.target_count; i++) {
        struct ota_comp_target *t = &g_sess.targets[i];

        if (t->skip_write || t->stream_hash || t->ram)
            continue;
        err = ota_verify_region(t->name, &t->dst, t->payload_size, t->sha256);
        if (err != OTA_ERR_OK)
            goto fail;
    }

    /* SPL last before metadata: a failure here leaves the old slots selected */
    for (rt_uint32_t i = 0; i < g_sess.target_count; i++) {
        struct ota_comp_target *t = &g_sess.targets[i];
        rt_bool_t wrote = RT_FALSE;

        if (!t->ram || t->skip_write)
            continue;
        err = ota_install_spl_locked(t, &wrote);
        if (err != OTA_ERR_OK)
            goto fail;
        if (wrote)
            g_sess.result_flags |= OTA_RESULT_FLAG_SPL_WRITTEN;
    }

    g_sess.stage = OTA_STAGE_COMMITTING;
    if (g_sess.has_ab_update && g_sess.legacy) {
        if (ota_legacy_commit_locked(&g_sess, &new_ver) != RT_EOK) {
            err = OTA_ERR_META_COMMIT;
            goto fail;
        }
        g_sess.result_flags |= OTA_RESULT_FLAG_LEGACY_META;
        res->target_slot = g_sess.target_slot;
        LOG_W("legacy SPL: slot %c selected via v1 metadata (no trial boot or automatic rollback)",
              g_sess.target_slot ? 'B' : 'A');
    } else if (g_sess.has_ab_update) {
        struct ota_slot_info_v2 *tslot;
        rt_uint32_t max_ver;

        if (meta.slots[g_sess.active_slot].state != OTA_SLOT_GOOD)
            meta.slots[g_sess.active_slot].state = OTA_SLOT_GOOD;

        max_ver = (meta.slots[0].fw_version >= meta.slots[1].fw_version)
                  ? meta.slots[0].fw_version : meta.slots[1].fw_version;
        if (g_sess.pkg_fw_version > 0)
            new_ver = g_sess.pkg_fw_version;
        else
            new_ver = (max_ver == 0xFFFFFFFFu) ? 1u : (max_ver + 1u);

        tslot = &meta.slots[g_sess.target_slot];
        rt_memset(tslot, 0, sizeof(*tslot));
        tslot->state = OTA_SLOT_TRIAL;
        tslot->tries_left = g_sess.max_tries;
        tslot->flags = (g_sess.has_rtapp ? (1u << 0) : 0u) | (g_sess.has_bin_ab ? (1u << 1) : 0u);
        tslot->fw_version = new_ver;
        tslot->rollback_index = g_sess.pkg_rollback_index;
        if (g_sess.fw_ver_str_override[0] != '\0')
            rt_strncpy(tslot->fw_ver_str, g_sess.fw_ver_str_override, sizeof(tslot->fw_ver_str) - 1);
        else
            rt_strncpy(tslot->fw_ver_str, g_sess.pkg_fw_ver_str, sizeof(tslot->fw_ver_str) - 1);
        rt_memcpy(tslot->manifest_sha256, g_sess.manifest_sha256, 32);

        meta.preferred_slot = g_sess.target_slot;
        /* An armed FS-only trial is superseded. No revert is pending (checked
         * above), and OTA_GFLAG_FS_REVERT is left to OTA_IOC_CONFIRM_BOOT. */
        meta.global_flags &= (rt_uint16_t)~OTA_GFLAG_FS_TRIAL;
        meta.fs_tries_left = 0;
        meta.wdt_enable = (g_sess.begin_flags & OTA_BEGIN_FLAG_DISABLE_WDT) ? 0u : 1u;
        meta.wdt_timeout_sec = g_sess.wdt_timeout_sec;

        if (ota_meta_commit(&meta, &cur_copy) != RT_EOK) {
            err = OTA_ERR_META_COMMIT;
            goto fail;
        }
        res->target_slot = g_sess.target_slot;
    } else {
        /* FS-overlay-only or SPL-only update: the running slot stays selected */
        if (g_sess.legacy) {
            struct ota_legacy_view v;

            ota_legacy_read(&v);
            new_ver = v.ver[g_sess.active_slot];
        } else {
            new_ver = meta.slots[g_sess.active_slot].fw_version;
            if (g_sess.has_fs_bundle && !(g_sess.begin_flags & OTA_BEGIN_FLAG_FS_NO_TRIAL)) {
                meta.global_flags |= OTA_GFLAG_FS_TRIAL;
                meta.fs_tries_left = g_sess.max_tries;
                meta.fs_slot = g_sess.active_slot;
                meta.wdt_enable = (g_sess.begin_flags & OTA_BEGIN_FLAG_DISABLE_WDT) ? 0u : 1u;
                meta.wdt_timeout_sec = g_sess.wdt_timeout_sec;
                rt_memcpy(meta.fs_manifest_sha256, g_sess.manifest_sha256, 32);
                if (ota_meta_commit(&meta, &cur_copy) != RT_EOK) {
                    err = OTA_ERR_META_COMMIT;
                    goto fail;
                }
                g_fs_trial_armed_this_boot = RT_TRUE;
                LOG_I("FS-only trial armed (tries=%u, wdt=%u); confirm or reboot to verify",
                      meta.fs_tries_left, meta.wdt_enable);
            }
        }
        res->target_slot = g_sess.active_slot;
    }

    res->error = OTA_ERR_OK;
    res->new_fw_version = new_ver;
    res->flags = g_sess.result_flags;
    g_sess.stage = OTA_STAGE_DONE;
    g_sess.last_error = OTA_ERR_OK;
    g_sess.active = RT_FALSE;
    ota_session_free_buffers_locked();

    LOG_I("OTA commit succeeded: target=%c ver=%u ab=%u flags=0x%x",
          res->target_slot ? 'B' : 'A', new_ver, g_sess.has_ab_update ? 1u : 0u, res->flags);
    return 0;

fail:
    ota_session_fail_locked(err);
    res->error = err;
    res->flags = g_sess.result_flags;
    return -EIO;
}

/*
 * The FS state a confirm settles: a revert request always (libraries without
 * OTA_IOC_FS_REVERT_DONE confirm once they have carried the revert out), an
 * armed FS-only trial only on the slot it was armed for. A boot of the other
 * slot (SPL fell back after a load error) leaves that trial armed, as SPL
 * does. Returns whether anything changed.
 */
static rt_bool_t ota_confirm_settle_fs(struct ota_meta_v2 *m, rt_uint8_t active)
{
    rt_uint16_t flags = m->global_flags;
    rt_uint8_t tries = m->fs_tries_left;

    m->global_flags &= (rt_uint16_t)~OTA_GFLAG_FS_REVERT;
    if (!(m->global_flags & OTA_GFLAG_FS_TRIAL) || (m->fs_slot & 1u) == active) {
        m->global_flags &= (rt_uint16_t)~OTA_GFLAG_FS_TRIAL;
        m->fs_tries_left = 0;
    } else {
        LOG_I("FS-only trial armed for slot %c stays pending", (m->fs_slot & 1u) ? 'B' : 'A');
    }
    return (m->global_flags != flags || m->fs_tries_left != tries) ? RT_TRUE : RT_FALSE;
}

static int ota_ioc_confirm_boot_locked(void)
{
    struct ota_meta_v2 meta;
    int cur_copy = 1;
    rt_uint8_t active;
    struct ota_slot_info_v2 *s;

    if (g_legacy_spl) {
        LOG_I("legacy SPL: no trial state to confirm");
        return 0;
    }
    if (ota_meta_load(&meta, &cur_copy) != RT_EOK)
        return -EIO;

    active = g_atag_ota.booted_slot & 1u;
    s = &meta.slots[active];

    /* Already GOOD: settle FS-only trial/revert flags and stop guard */
    if (s->state == OTA_SLOT_GOOD) {
        if (ota_confirm_settle_fs(&meta, active)) {
            if (ota_meta_commit(&meta, &cur_copy) != RT_EOK)
                return -EIO;
            LOG_I("OTA FS-only trial/revert state cleared on slot %c", active ? 'B' : 'A');
        }
        g_atag_fs_revert_done = RT_TRUE;
        ota_guard_stop();
        return 0;
    }
    if (s->state == OTA_SLOT_BAD) {
        LOG_E("slot %c was rolled back; not confirming it", active ? 'B' : 'A');
        return -EPERM;
    }

    s->state = OTA_SLOT_GOOD;
    s->tries_left = 0;
    (void)ota_confirm_settle_fs(&meta, active);
    if (meta.preferred_slot != active && !ota_slot_bootable(&meta, meta.preferred_slot))
        meta.preferred_slot = active;
    meta.last_booted_slot = active;
    if (s->rollback_index > meta.min_rollback_index)
        meta.min_rollback_index = s->rollback_index;

    if (ota_meta_commit(&meta, &cur_copy) != RT_EOK)
        return -EIO;

    g_atag_fs_revert_done = RT_TRUE;
    ota_guard_stop();
    LOG_I("OTA slot %c confirmed GOOD (ver=%u, min_rollback=%u)",
          active ? 'B' : 'A', s->fw_version, meta.min_rollback_index);
    return 0;
}

/* OTA_IOC_FS_REVERT_DONE (ota_uapi.h) */
static int ota_ioc_fs_revert_done_locked(void)
{
    struct ota_meta_v2 meta;
    int cur_copy = 1;
    rt_bool_t changed = RT_FALSE;

    if (ota_session_busy_locked())
        return -EBUSY;
    if (g_legacy_spl)
        return 0; /* v1 metadata has no revert request */
    if (ota_meta_load(&meta, &cur_copy) != RT_EOK)
        return -EIO;
    if (meta.global_flags & OTA_GFLAG_FS_REVERT) {
        meta.global_flags &= (rt_uint16_t)~OTA_GFLAG_FS_REVERT;
        changed = RT_TRUE;
    }
    /* SPL can request a revert by ATAG when it could not persist the trial
     * decrement. Once userspace has reverted the files, settle that trial. */
    if (g_atag_ota_valid && (g_atag_ota.reserved[0] & OTA_ATAG_FS_REVERT) &&
        (meta.global_flags & OTA_GFLAG_FS_TRIAL) &&
        (meta.fs_slot & 1u) == (g_atag_ota.booted_slot & 1u)) {
        meta.global_flags &= (rt_uint16_t)~OTA_GFLAG_FS_TRIAL;
        meta.fs_tries_left = 0;
        changed = RT_TRUE;
    }
    if (changed) {
        if (ota_meta_commit(&meta, &cur_copy) != RT_EOK)
            return -EIO;
        LOG_I("FS overlay revert carried out; request cleared");
    }
    g_atag_fs_revert_done = RT_TRUE;
    return 0;
}

static int ota_ioc_rollback_locked(void)
{
    struct ota_meta_v2 meta;
    int cur_copy = 1;
    rt_uint8_t active, peer;

    if (g_legacy_spl) {
        struct ota_legacy_view v;
        int booted;

        if (ota_session_busy_locked())
            return -EBUSY;
        booted = ota_legacy_booted_slot();
        if (booted < 0)
            return -EIO;
        active = (rt_uint8_t)booted;
        peer = active ^ 1u;
        ota_legacy_read(&v);
        if (v.io_err)
            return -EIO;
        if (!v.valid[peer]) {
            LOG_E("cannot roll back: slot %c has no valid v1 metadata", peer ? 'B' : 'A');
            return -EINVAL;
        }
        if (ota_legacy_invalidate_slot(active) != RT_EOK)
            return -EIO;
        LOG_W("legacy SPL: rolled back to slot %c (reboot to take effect)", peer ? 'B' : 'A');
        return 0;
    }

    if (ota_meta_load(&meta, &cur_copy) != RT_EOK)
        return -EIO;

    active = g_atag_ota.booted_slot & 1u;
    peer = active ^ 1u;

    /* FS-only trial on a GOOD slot: request FS overlay revert without switching
     * away from the working firmware slot (works even if peer is EMPTY). */
    if (meta.slots[active].state == OTA_SLOT_GOOD &&
        (meta.global_flags & OTA_GFLAG_FS_TRIAL) && (meta.fs_slot & 1u) == active) {
        meta.global_flags &= (rt_uint16_t)~OTA_GFLAG_FS_TRIAL;
        meta.global_flags |= OTA_GFLAG_FS_REVERT;
        meta.fs_tries_left = 0;
        if (ota_meta_commit(&meta, &cur_copy) != RT_EOK)
            return -EIO;
        ota_guard_stop();
        LOG_W("OTA FS-only trial rolled back on slot %c (userspace will revert FS overlay)",
              active ? 'B' : 'A');
        return 0;
    }

    if (ota_session_busy_locked())
        return -EBUSY;
    if (meta.slots[peer].state != OTA_SLOT_GOOD || !ota_slot_bootable(&meta, peer)) {
        LOG_E("cannot roll back: slot %c is not a bootable GOOD slot (state=%u)",
              peer ? 'B' : 'A', meta.slots[peer].state);
        return -EINVAL;
    }

    meta.slots[active].state = OTA_SLOT_BAD;
    meta.slots[active].tries_left = 0;
    meta.preferred_slot = peer;
    if (ota_meta_commit(&meta, &cur_copy) != RT_EOK)
        return -EIO;

    LOG_W("OTA rolled back from slot %c to slot %c (reboot to take effect)",
          active ? 'B' : 'A', peer ? 'B' : 'A');
    return 0;
}

/* Called by app_canmv/main.c: SPL asked userspace to revert an FS-only overlay */
rt_bool_t ota_fs_revert_requested(void)
{
    return (g_atag_ota_valid && (g_atag_ota.reserved[0] & OTA_ATAG_FS_REVERT)) ? RT_TRUE : RT_FALSE;
}

/* Called by app_canmv/main.c right before mounting /bin */
rt_err_t ota_try_register_bin_ab(void)
{
    struct ota_partition *bin_a, *bin_b, *sel;
    rt_uint8_t active;

    rt_mutex_take(&g_ota_lock, RT_WAITING_FOREVER);
    bin_a = ota_find_partition("bin_a");
    bin_b = ota_find_partition("bin_b");
    /* Storage is up by now: also freezes the legacy booted slot early */
    active = (g_legacy_spl || (bin_a && bin_b)) ? ota_running_slot() : 0;
    rt_mutex_release(&g_ota_lock);

    if (!bin_a || !bin_b)
        return -RT_ERROR;
    sel = active ? bin_b : bin_a;
    return ota_bin_ab_register(active, sel->offset, sel->size);
}

/* ==================== RT-Thread Device Ops ==================== */

static rt_err_t ota_dev_init(rt_device_t dev)
{
    (void)dev;
    return ota_storage_init();
}

static rt_err_t ota_dev_open(rt_device_t dev, rt_uint16_t oflag)
{
    (void)dev;
    (void)oflag;
    return RT_EOK;
}

/* Runs on the last close only; a dead owner's session is also cleared lazily */
static rt_err_t ota_dev_close(rt_device_t dev)
{
    (void)dev;

    rt_mutex_take(&g_ota_lock, RT_WAITING_FOREVER);
    if (g_sess.active && (g_sess.owner_pid == ota_current_pid() || !ota_pid_alive(g_sess.owner_pid))) {
        LOG_W("OTA session closed without commit; aborting (pid=%d)", g_sess.owner_pid);
        ota_session_reset_locked();
    }
    rt_mutex_release(&g_ota_lock);
    return RT_EOK;
}

static rt_size_t ota_dev_read(rt_device_t dev, rt_off_t pos, void *buffer, rt_size_t size)
{
    (void)dev;
    (void)pos;
    (void)buffer;
    (void)size;
    return 0;
}

/*
 * The package is an append-only stream: pos is ignored (devfs adds even a
 * negative result to the file position). Errors are returned as -errno,
 * which devfs and sys_write turn into -1 with errno set.
 */
static rt_size_t ota_dev_write(rt_device_t dev, rt_off_t pos, const void *buffer, rt_size_t size)
{
    ota_err_e err;
    int ret = 0;

    (void)dev;
    (void)pos;
    if (!buffer || !size)
        return (rt_size_t)(-EINVAL);

    rt_mutex_take(&g_ota_lock, RT_WAITING_FOREVER);
    if (!g_sess.active)
        ret = -EINVAL;
    else if (g_sess.owner_pid != ota_current_pid())
        ret = -EBUSY;
    else if (g_sess.invalid)
        ret = -EIO;

    if (ret == 0) {
        err = ota_stream_write_locked(&g_sess, (const rt_uint8_t *)buffer, size);
        if (err != OTA_ERR_OK) {
            ota_session_fail_locked(err);
            ret = -EIO;
        } else {
            g_sess.file_pos += size;
        }
    }
    rt_mutex_release(&g_ota_lock);

    return (ret == 0) ? size : (rt_size_t)ret;
}

static rt_err_t ota_dev_control(rt_device_t dev, int cmd, void *args)
{
    int ret = 0;

    (void)dev;
    rt_mutex_take(&g_ota_lock, RT_WAITING_FOREVER);

    switch (cmd) {
    case OTA_IOC_GET_INFO: {
        struct ota_ioc_info info;

        if (!args) {
            ret = -EINVAL;
            break;
        }
        ret = ota_ioc_get_info_locked(&info);
        if (ret == 0)
            ret = ota_copy_to_user(args, &info, sizeof(info));
        break;
    }

    case OTA_IOC_BEGIN: {
        struct ota_ioc_begin req;

        rt_memset(&req, 0, sizeof(req));
        if (args) {
            ret = ota_copy_from_user(&req, args, sizeof(req));
            if (ret != 0)
                break;
        }
        ret = ota_ioc_begin_locked(&req);
        break;
    }

    case OTA_IOC_ABORT:
        if (ota_session_busy_locked() && g_sess.owner_pid != ota_current_pid())
            ret = -EBUSY;
        else
            ota_session_reset_locked();
        break;

    case OTA_IOC_VERIFY_COMMIT: {
        struct ota_ioc_result res;

        ret = ota_ioc_verify_commit_locked(&res);
        if (args) {
            int cp = ota_copy_to_user(args, &res, sizeof(res));

            if (cp != 0)
                ret = cp;
        }
        break;
    }

    case OTA_IOC_CONFIRM_BOOT:
        ret = ota_ioc_confirm_boot_locked();
        break;

    case OTA_IOC_ROLLBACK:
        ret = ota_ioc_rollback_locked();
        break;

    case OTA_IOC_GET_PROGRESS: {
        struct ota_ioc_progress prog;

        if (!args) {
            ret = -EINVAL;
            break;
        }
        rt_memset(&prog, 0, sizeof(prog));
        prog.stage = (rt_uint32_t)g_sess.stage;
        prog.last_error = (rt_int32_t)g_sess.last_error;
        prog.bytes_received = g_sess.file_pos;
        prog.total_size = g_sess.expected_total_size;
        prog.target_slot = g_sess.target_slot;
        for (rt_uint32_t i = 0; i < g_sess.target_count; i++) {
            if (rt_strcmp(g_sess.targets[i].name, "rtt") == 0) {
                prog.rtt_written = g_sess.targets[i].written;
                prog.rtt_total = g_sess.targets[i].payload_size;
            } else if (rt_strcmp(g_sess.targets[i].name, "rtapp") == 0) {
                prog.rtapp_written = g_sess.targets[i].written;
                prog.rtapp_total = g_sess.targets[i].payload_size;
            }
        }
        ret = ota_copy_to_user(args, &prog, sizeof(prog));
        break;
    }

    case OTA_IOC_SET_PUBKEY: {
        struct ota_ioc_pubkey pk;

        if (!args) {
            ret = -EINVAL;
            break;
        }
        ret = ota_copy_from_user(&pk, args, sizeof(pk));
        if (ret == 0)
            ret = ota_verify_set_pubkey(&pk);
        break;
    }

    case OTA_IOC_FS_LOCK:
        ret = ota_ioc_fs_lock_locked();
        break;

    case OTA_IOC_FS_UNLOCK:
        ret = ota_ioc_fs_unlock_locked();
        break;

    case OTA_IOC_FS_REVERT_DONE:
        ret = ota_ioc_fs_revert_done_locked();
        break;

    case OTA_IOC_REBOOT:
        (void)ota_storage_sync();
        rt_mutex_release(&g_ota_lock);
        LOG_I("OTA reboot requested (pid=%d)", ota_current_pid());
        rt_thread_mdelay(50);
        sysctl_boot_reset_soc();
        return RT_EOK; /* not reached */

    default:
        ret = -ENOSYS;
        break;
    }

    rt_mutex_release(&g_ota_lock);
    return ret;
}

#ifdef RT_USING_DEVICE_OPS
static const struct rt_device_ops ota_dev_ops = {
    ota_dev_init,
    ota_dev_open,
    ota_dev_close,
    ota_dev_read,
    ota_dev_write,
    ota_dev_control
};
#endif

static struct rt_device g_ota_device;

static int rt_hw_ota_register(void)
{
    rt_err_t ret;
    struct rt_device *device = &g_ota_device;

    rt_mutex_init(&g_ota_lock, "ota_lock", RT_IPC_FLAG_PRIO);
    ota_session_reset_locked();
    ota_verify_init();

    if (k230_atag_get_ota(&g_atag_ota)) {
        g_atag_ota_valid = RT_TRUE;
        g_legacy_spl = RT_FALSE;
        LOG_I("ATAG_K230_OTA: slot=%c state=%u reason=%u tries=%u wdt0=%u fs=0x%x ver=%u",
              g_atag_ota.booted_slot ? 'B' : 'A', g_atag_ota.slot_state,
              g_atag_ota.boot_reason, g_atag_ota.tries_left,
              g_atag_ota.wdt0_armed, g_atag_ota.reserved[0], g_atag_ota.fw_version);
        if (g_atag_ota.slot_state == OTA_SLOT_TRIAL ||
            (g_atag_ota.reserved[0] & OTA_ATAG_FS_TRIAL)) {
            ota_guard_start(g_atag_ota.wdt0_armed ? RT_TRUE : RT_FALSE);
        } else if (g_atag_ota.wdt0_armed) {
            LOG_W("WDT0 armed for a non-trial boot; disarming");
            ota_wdt0_disarm();
        }
    } else {
        g_atag_ota_valid = RT_FALSE;
        g_legacy_spl = RT_TRUE;
        LOG_W("ATAG_K230_OTA missing: running SPL predates OTA v2, using legacy v1 metadata "
              "(no trial boot or automatic rollback)");
    }

    rt_memset(device, 0, sizeof(*device));
    device->type = RT_Device_Class_Char;
#ifdef RT_USING_DEVICE_OPS
    device->ops = &ota_dev_ops;
#else
    device->init = ota_dev_init;
    device->open = ota_dev_open;
    device->close = ota_dev_close;
    device->read = ota_dev_read;
    device->write = ota_dev_write;
    device->control = ota_dev_control;
#endif

    ret = rt_device_register(device, "ota", RT_DEVICE_FLAG_RDWR);
    if (ret != RT_EOK) {
        LOG_E("device_register failed: %d", ret);
        return ret;
    }
    return RT_EOK;
}
INIT_DEVICE_EXPORT(rt_hw_ota_register);

#ifdef RT_USING_FINSH
#include <finsh.h>
static const char *ota_state_str(rt_uint8_t s)
{
    switch (s) {
    case OTA_SLOT_EMPTY: return "EMPTY";
    case OTA_SLOT_TRIAL: return "TRIAL";
    case OTA_SLOT_GOOD:  return "GOOD";
    case OTA_SLOT_BAD:   return "BAD";
    default:             return "UNKNOWN";
    }
}

static int cmd_ota_info(int argc, char **argv)
{
    struct ota_ioc_info info;
    int ret;

    (void)argc;
    (void)argv;
    rt_mutex_take(&g_ota_lock, RT_WAITING_FOREVER);
    ret = ota_ioc_get_info_locked(&info);
    rt_mutex_release(&g_ota_lock);
    if (ret != 0) {
        rt_kprintf("ota_info failed: %d\n", ret);
        return -1;
    }

    rt_kprintf("OTA v2 info (seq=%llu, atag=%u, legacy_spl=%u, wdt0=%u, min_rb=%u, medium=%u):\n",
               (unsigned long long)info.meta_seq, info.atag_valid, info.legacy_spl,
               info.wdt0_armed, info.min_rollback_index, info.boot_medium);
    rt_kprintf("  booted=%c  target=%c  preferred=%c  reason=%u  fs_flags=0x%x\n",
               info.booted_slot ? 'B' : 'A', info.target_slot ? 'B' : 'A',
               info.preferred_slot ? 'B' : 'A', info.boot_reason, info.fs_flags);
    for (int i = 0; i < 2; i++) {
        const rt_uint8_t *m = info.slots[i].manifest_sha256;

        rt_kprintf("  Slot %c: state=%s ver=%u rb=%u tries=%u str='%s' manifest=%02x%02x%02x%02x..\n",
                   i ? 'B' : 'A', ota_state_str(info.slots[i].state),
                   info.slots[i].fw_version, info.slots[i].rollback_index,
                   info.slots[i].tries_left, info.slots[i].fw_ver_str,
                   m[0], m[1], m[2], m[3]);
    }
    return 0;
}
MSH_CMD_EXPORT_ALIAS(cmd_ota_info, ota_info, Show OTA v2 slot and metadata status);

static int cmd_ota_confirm(int argc, char **argv)
{
    int ret;

    if (argc != 1) {
        rt_kprintf("Usage: %s\n", argv[0]);
        return -RT_EINVAL;
    }
    rt_mutex_take(&g_ota_lock, RT_WAITING_FOREVER);
    ret = ota_ioc_confirm_boot_locked();
    rt_mutex_release(&g_ota_lock);
    rt_kprintf("ota_confirm: %s (%d)\n", ret == 0 ? "OK" : "FAIL", ret);
    return (ret == 0) ? 0 : -1;
}
MSH_CMD_EXPORT_ALIAS(cmd_ota_confirm, ota_confirm, Confirm current OTA trial boot as GOOD);

static int cmd_ota_rollback(int argc, char **argv)
{
    int ret;

    if (argc != 1) {
        rt_kprintf("Usage: %s\n", argv[0]);
        return -RT_EINVAL;
    }
    rt_mutex_take(&g_ota_lock, RT_WAITING_FOREVER);
    ret = ota_ioc_rollback_locked();
    rt_mutex_release(&g_ota_lock);
    rt_kprintf("ota_rollback: %s (%d)\n", ret == 0 ? "OK" : "FAIL", ret);
    return (ret == 0) ? 0 : -1;
}
MSH_CMD_EXPORT_ALIAS(cmd_ota_rollback, ota_rollback, Mark current slot BAD and roll back to the peer);
#endif
