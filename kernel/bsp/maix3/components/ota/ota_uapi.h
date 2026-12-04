/* Copyright (c) 2025-2026, Canaan Bright Sight Co., Ltd
 *
 * SPDX-License-Identifier: BSD-2-Clause
 */
#ifndef __K230_OTA_UAPI_H__
#define __K230_OTA_UAPI_H__

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Metadata v2 binary constants (shared with SPL k230_boot.c) */
#define OTA_META_V1_MAGIC       0x4f544156u /* Legacy 'OTAV' */
#define OTA_META_V2_MAGIC       0x324D544Fu /* v2 'OTM2' */
#define OTA_META_V2_VERSION     2u
#define OTA_META_BLOCK_SIZE     512u
#define OTA_DEFAULT_MAX_TRIES   3u
#define OTA_DEFAULT_WDT_SEC     30u
/* WDT0 runs from SPL until the kernel starts feeding it, so shorter would reset every trial */
#define OTA_MIN_WDT_SEC         10u

typedef enum {
    OTA_SLOT_EMPTY = 0,
    OTA_SLOT_TRIAL = 1,
    OTA_SLOT_GOOD  = 2,
    OTA_SLOT_BAD   = 3,
} ota_slot_state_e;

typedef enum {
    OTA_BOOT_REASON_NORMAL            = 0,
    OTA_BOOT_REASON_TRIAL             = 1,
    OTA_BOOT_REASON_FALLBACK_LOAD_ERR = 2,
    OTA_BOOT_REASON_FALLBACK_TRIES    = 3,
    OTA_BOOT_REASON_FACTORY_DEFAULT   = 4,
} ota_boot_reason_e;

typedef enum {
    OTA_STAGE_IDLE       = 0,
    OTA_STAGE_HEADER     = 1,
    OTA_STAGE_WRITING    = 2,
    OTA_STAGE_VERIFYING  = 3,
    OTA_STAGE_COMMITTING = 4,
    OTA_STAGE_DONE       = 5,
    OTA_STAGE_FAILED     = 6,
} ota_stage_e;

typedef enum {
    OTA_ERR_OK             = 0,
    OTA_ERR_INVALID_ARG    = -1,
    OTA_ERR_BUSY           = -2,
    OTA_ERR_IO             = -3,
    OTA_ERR_BAD_MAGIC      = -4,
    OTA_ERR_BAD_CRC        = -5,
    OTA_ERR_BAD_SIGNATURE  = -6,
    OTA_ERR_BOARD_MISMATCH = -7,
    OTA_ERR_ROLLBACK_DENY  = -8,
    OTA_ERR_NO_SPACE       = -9,
    OTA_ERR_TRUNCATED      = -10,
    OTA_ERR_SHA256         = -11,
    OTA_ERR_META_COMMIT    = -12,
    OTA_ERR_NO_GOOD_PEER   = -13,
    OTA_ERR_NOT_STARTED    = -14,
    OTA_ERR_UNSUPPORTED    = -15,
    OTA_ERR_NOT_CONFIRMED  = -16, /* Booted slot is TRIAL: confirm or roll back first */
} ota_err_e;

/* Begin flags */
#define OTA_BEGIN_FLAG_DISABLE_WDT      (1u << 0)
#define OTA_BEGIN_FLAG_ALLOW_SPL        (1u << 1)
#define OTA_BEGIN_FLAG_ALLOW_PARTIAL    (1u << 2) /* Allow rtt-only without rtapp */
#define OTA_BEGIN_FLAG_REQUIRE_SIG      (1u << 3) /* Reject unsigned .kota packages */
#define OTA_BEGIN_FLAG_FS_NO_TRIAL      (1u << 4) /* FS-only low-space: no backups, skip FS trial */

/* ota_meta_v2.global_flags & ota_ioc_info.fs_flags / tag_k230_ota.reserved[0] */
#define OTA_GFLAG_FS_TRIAL              (1u << 0) /* FS-only trial active on current GOOD slot */
#define OTA_GFLAG_FS_REVERT             (1u << 1) /* FS-only trial exhausted/rolled back: revert */
#define OTA_ATAG_FS_TRIAL               (1u << 0)
#define OTA_ATAG_FS_REVERT              (1u << 1)
#define OTA_INFO_FLAG_FS_TRIAL          (1u << 0) /* FS-only trial armed in metadata */
#define OTA_INFO_FLAG_FS_REVERT         (1u << 1) /* revert requested (metadata, or SPL this boot) */
#define OTA_INFO_FLAG_FS_TRIAL_BOOT     (1u << 2) /* this boot is an unconfirmed FS-only trial */

/* ota_ioc_result.flags */
#define OTA_RESULT_FLAG_SPL_WRITTEN     (1u << 0) /* SPL component was installed */
#define OTA_RESULT_FLAG_SPL_SKIPPED     (1u << 1) /* SPL differed but ALLOW_SPL was not set */
#define OTA_RESULT_FLAG_LEGACY_META     (1u << 2) /* v1 SPL: wrote 'OTAV' meta, no trial/rollback */

/* ==================== KOTA v2 Signed Package Container ==================== */

#define KOTA_HDR_MAGIC          0x41544F4Bu /* 'KOTA' */
#define KOTA_FORMAT_VERSION     2u
#define KOTA_HDR_SIZE           4096u
#define KOTA_MAX_COMPS          16u
#define KOTA_SIG_MAX_LEN        256u
#define KOTA_PUBKEY_MAX_LEN     264u        /* RSA-2048: 256B n + 4B e; ECDSA/SM2: 32B x + 32B y */

typedef enum {
    KOTA_COMP_AB_RAW    = 1, /* rtt, rtapp, bin (when bin_a/b exists) */
    KOTA_COMP_FS_BUNDLE = 2, /* KFS1 archive applied atomically in userspace */
    KOTA_COMP_SPL       = 3, /* Guarded SPL update */
} kota_comp_type_e;

typedef enum {
    KOTA_SIG_NONE        = 0,
    KOTA_SIG_ECDSA_P256  = 1, /* 64B raw (r[32] || s[32]) over SHA256(signed_region) */
    KOTA_SIG_RSA2048_PSS = 2, /* 256B raw RSA-2048-PSS(SHA-256) over signed_region */
    KOTA_SIG_SM2         = 3, /* 64B raw (r[32] || s[32]) SM2 over signed_region */
} kota_sig_algo_e;

#define KOTA_HDR_FLAG_REQUIRE_AB_PAIR   (1u << 0)
#define KOTA_HDR_FLAG_ALLOW_SPL         (1u << 1)

struct kota_comp_entry {
    char     name[32];
    uint8_t  comp_type;         /* kota_comp_type_e */
    uint8_t  flags;
    uint16_t reserved0;
    uint32_t reserved1;
    uint64_t payload_offset;    /* Offset from start of .kota file (>= 4096) */
    uint64_t payload_size;      /* Exact payload byte size */
    uint64_t uncompressed_size;
    uint8_t  sha256[32];
    uint8_t  reserved2[32];
} __attribute__((packed));      /* 128 bytes */

struct kota_hdr {
    uint32_t magic;             /* KOTA_HDR_MAGIC */
    uint16_t format_version;    /* KOTA_FORMAT_VERSION */
    uint16_t header_size;       /* KOTA_HDR_SIZE (4096) */

    char     chip_info[32];     /* e.g. "k230", "k230d" */
    char     board_info[64];    /* e.g. "k230_canmv_01studio" */
    uint32_t hw_rev_min;
    uint32_t hw_rev_max;

    uint32_t fw_version;        /* Monotonic version (0 => auto max+1) */
    uint32_t rollback_index;    /* Must be >= meta.min_rollback_index */
    char     fw_ver_str[32];

    uint32_t flags;             /* KOTA_HDR_FLAG_* */
    uint32_t comp_count;        /* 1..KOTA_MAX_COMPS */
    uint64_t total_pkg_size;

    uint8_t  header_pad[88];    /* Fixed prefix = 256 bytes */

    struct kota_comp_entry comps[KOTA_MAX_COMPS]; /* 2048 bytes (256..2303) */

    uint32_t sig_algo;          /* kota_sig_algo_e (covered by signature) */
    uint32_t sig_len;           /* 0, 64, or 256   (covered by signature) */
    uint8_t  signature[KOTA_SIG_MAX_LEN]; /* 2312..2567 */

    uint8_t  reserved[1524];    /* 2568..4091 */
    uint32_t header_crc32;      /* IEEE CRC32 over [0..4091] */
} __attribute__((packed));      /* 4096 bytes */

/* KFS1 staged filesystem overlay bundle format (for KOTA_COMP_FS_BUNDLE) */
#define KFS1_MAGIC              0x3153464Bu /* 'KFS1' */
#define KFS1_VERSION            1u
#define KFS1_FLAG_DELETE        (1u << 0)   /* Delete rel_path (file_size must be 0) */
#define KFS1_FLAG_GZIP          (1u << 1)   /* Payload is gzip-compressed; uncompressed_size holds output size */

struct kfs1_hdr {
    uint32_t magic;
    uint32_t version;
    uint32_t file_count;
    uint32_t reserved[5];
} __attribute__((packed));      /* 32 bytes */

struct kfs1_entry {
    char     rel_path[128];     /* Relative path under target mount, no leading '/' or '..' */
    uint32_t mode;
    uint32_t flags;             /* KFS1_FLAG_* */
    uint64_t file_size;         /* Stored bytes in KFS1 stream (compressed if KFS1_FLAG_GZIP) */
    uint8_t  sha256[32];        /* SHA-256 of the uncompressed (installed) file */
    uint64_t uncompressed_size; /* Exact uncompressed size when KFS1_FLAG_GZIP is set (else 0) */
    uint8_t  reserved[8];
} __attribute__((packed));      /* 192 bytes */

struct ota_ioc_pubkey {
    uint32_t sig_algo;          /* kota_sig_algo_e */
    uint32_t key_len;           /* ECDSA-P256/SM2: 64 (x[32]||y[32]); RSA-2048: 260 (n[256]||e_le32) */
    uint8_t  key_data[KOTA_PUBKEY_MAX_LEN];
};

struct ota_slot_info_v2 {
    uint8_t  state;
    uint8_t  tries_left;
    uint16_t flags;
    uint32_t fw_version;
    uint32_t rollback_index;
    uint32_t reserved0;
    char     fw_ver_str[32];
    uint8_t  manifest_sha256[32];
    uint8_t  reserved1[48];
} __attribute__((packed));

struct ota_meta_v2 {
    uint32_t magic;
    uint16_t struct_version;
    uint16_t struct_size;
    uint64_t seq;

    uint8_t  preferred_slot;
    uint8_t  last_booted_slot;
    uint8_t  last_boot_reason;
    uint8_t  wdt_enable;
    uint16_t wdt_timeout_sec;
    uint16_t global_flags;

    uint32_t min_rollback_index;
    uint8_t  header_pad[36];

    struct ota_slot_info_v2 slots[2];

    uint8_t  fs_tries_left;
    uint8_t  fs_slot;           /* slot the FS-only trial was armed on */
    uint8_t  fs_manifest_sha256[32];
    uint8_t  reserved[154];
    uint32_t crc32;
} __attribute__((packed));

/* IOCTL payloads */
struct ota_ioc_slot_info {
    uint8_t  state;
    uint8_t  tries_left;
    uint16_t flags;
    uint32_t fw_version;
    uint32_t rollback_index;
    char     fw_ver_str[32];
    uint8_t  manifest_sha256[32]; /* SHA-256 of the 4096 B KOTA header installed in this slot */
};

struct ota_ioc_info {
    uint8_t  booted_slot;       /* 0 = A, 1 = B */
    uint8_t  target_slot;       /* 1 - booted_slot */
    uint8_t  preferred_slot;    /* From ota_meta_v2 */
    uint8_t  boot_reason;       /* ota_boot_reason_e */
    uint8_t  wdt0_armed;        /* 1 if trial-boot WDT0 active */
    uint8_t  atag_valid;        /* 1 if booted_slot came from ATAG_K230_OTA */
    uint8_t  boot_medium;       /* sysctl_boot_mode_e */
    uint8_t  legacy_spl;        /* 1 if the running SPL predates OTA v2 (no ATAG_K230_OTA) */
    uint16_t wdt_timeout_sec;
    uint16_t fs_flags;          /* OTA_INFO_FLAG_FS_* */
    uint32_t min_rollback_index;
    uint64_t meta_seq;
    struct ota_ioc_slot_info slots[2];
};

struct ota_ioc_begin {
    uint32_t flags;             /* OTA_BEGIN_FLAG_* */
    uint8_t  max_tries;         /* 0 => OTA_DEFAULT_MAX_TRIES */
    uint8_t  reserved0;
    uint16_t wdt_timeout_sec;   /* 0 => OTA_DEFAULT_WDT_SEC, else >= OTA_MIN_WDT_SEC */
    uint64_t total_size;        /* Optional expected package size (0 if unknown) */
    char     fw_ver_str[32];    /* Optional version string override */
};

struct ota_ioc_progress {
    uint32_t stage;             /* ota_stage_e */
    int32_t  last_error;        /* ota_err_e */
    uint64_t bytes_received;
    uint64_t total_size;
    uint64_t rtt_written;
    uint64_t rtt_total;
    uint64_t rtapp_written;
    uint64_t rtapp_total;
    uint8_t  target_slot;
    uint8_t  reserved[7];
};

struct ota_ioc_result {
    int32_t  error;             /* ota_err_e */
    uint32_t new_fw_version;
    uint8_t  target_slot;
    uint8_t  flags;             /* OTA_RESULT_FLAG_* */
    uint8_t  reserved[2];
};

/* IOCTL command numbers (unique 'O' group) */
#define OTA_IOC_MAGIC           'O'
#define OTA_IOC_GET_INFO        0x4F01
#define OTA_IOC_BEGIN           0x4F02
#define OTA_IOC_ABORT           0x4F03
/* EAGAIN: a pending FS revert invalidated this session. ABORT, recover the
 * overlay, then BEGIN a fresh session and resend the package. */
#define OTA_IOC_VERIFY_COMMIT   0x4F04
#define OTA_IOC_CONFIRM_BOOT    0x4F05
#define OTA_IOC_ROLLBACK        0x4F06  /* Slot switch: EBUSY during an update. FS-only revert is still allowed. */
#define OTA_IOC_GET_PROGRESS    0x4F07
#define OTA_IOC_SET_PUBKEY      0x4F08
#define OTA_IOC_REBOOT          0x4F09  /* Flush OTA storage and reset the SoC */
/* Cross-process lock for libk230_ota's FS overlay engine. Non-blocking:
 * EBUSY while another live process holds it (callers poll). Owned by the
 * caller's pid; a dead owner's lock is taken over. UNLOCK by a non-owner
 * fails with EPERM. No argument. */
#define OTA_IOC_FS_LOCK         0x4F0A
#define OTA_IOC_FS_UNLOCK       0x4F0B
/* Userspace has restored the files an FS-only revert asked for: clears
 * OTA_GFLAG_FS_REVERT (and this boot's ATAG request) and nothing else, in any
 * boot state, so BEGIN/VERIFY_COMMIT stop refusing with EAGAIN. CONFIRM_BOOT
 * also clears it, but only on a slot it can confirm (EPERM on a rolled-back
 * one). EBUSY while an OTA session is active. No argument. */
#define OTA_IOC_FS_REVERT_DONE  0x4F0C

/*
 * Error convention: ioctl()/write() fail with -1 and a POSIX errno
 * (EBUSY, EINVAL, EIO, ENOMEM, ENOSYS, EPERM, EACCES). The detailed reason
 * is ota_ioc_result.error for VERIFY_COMMIT, else ota_ioc_progress.last_error.
 */

#ifdef __cplusplus
}
#endif

#endif /* __K230_OTA_UAPI_H__ */
