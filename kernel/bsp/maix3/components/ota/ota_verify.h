/* Copyright (c) 2026, Canaan Bright Sight Co., Ltd
 *
 * SPDX-License-Identifier: BSD-2-Clause
 */
#ifndef __K230_OTA_VERIFY_H__
#define __K230_OTA_VERIFY_H__

#include <rtthread.h>
#include "ota_uapi.h"

/* Load the compiled-in public key (CONFIG_OTA_PUBKEY_FILE), if any */
void ota_verify_init(void);

/* Install the runtime public key once per boot; returns 0 or -EINVAL/-EPERM */
int ota_verify_set_pubkey(const struct ota_ioc_pubkey *pk);

/* Query whether a verification public key is currently installed */
rt_bool_t ota_verify_has_pubkey(void);

/* Unsigned packages are refused when this returns true */
rt_bool_t ota_verify_signature_required(rt_uint32_t begin_flags);

/* Verify KOTA v2 manifest: CRC32, chip/board match, anti-rollback, and PUFS signature */
ota_err_e ota_verify_kota_manifest(const struct kota_hdr *hdr,
                                   rt_uint32_t hdr_crc_calc,
                                   rt_uint32_t begin_flags,
                                   rt_uint32_t min_rollback_index);

#endif /* __K230_OTA_VERIFY_H__ */
