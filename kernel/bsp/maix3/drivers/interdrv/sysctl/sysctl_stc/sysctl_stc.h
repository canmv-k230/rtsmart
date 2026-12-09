/* Copyright (c) 2023, Canaan Bright Sight Co., Ltd
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 * 1. Redistributions of source code must retain the above copyright
 * notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 * notice, this list of conditions and the following disclaimer in the
 * documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND
 * CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
 * INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
 * NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#ifndef __SYSCTL_STC_H__
#define __SYSCTL_STC_H__

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    SYSCTL_STC_0 = 0,
    SYSCTL_STC_1,
    SYSCTL_STC_2,
    SYSCTL_STC_3,
    SYSCTL_STC_MAX,
} sysctl_stc_id_e;

typedef enum
{
    SYSCTL_STC_MODE_27M = 0,
    SYSCTL_STC_MODE_1M,
    SYSCTL_STC_MODE_90K,
    SYSCTL_STC_MODE_MAX,
} sysctl_stc_mode_e;

typedef enum
{
    SYSCTL_STC_CAPTURE_VI0 = 0,
    SYSCTL_STC_CAPTURE_VI1,
    SYSCTL_STC_CAPTURE_VI2,
    SYSCTL_STC_CAPTURE_VO,
    SYSCTL_STC_CAPTURE_AUDIO0,
    SYSCTL_STC_CAPTURE_AUDIO1,
    SYSCTL_STC_CAPTURE_MAX,
} sysctl_stc_capture_e;

#define SYSCTL_STC_AUDIO0_CAPTURE_EN (1U << 0)
#define SYSCTL_STC_AUDIO1_CAPTURE_EN (1U << 1)
#define SYSCTL_STC_AUDIO_CAPTURE_MASK \
    (SYSCTL_STC_AUDIO0_CAPTURE_EN | SYSCTL_STC_AUDIO1_CAPTURE_EN)

typedef struct
{
    sysctl_stc_mode_e mode;
    bool enabled;
    uint32_t audio_capture_mask;
} sysctl_stc_config_t;

/*
 * Start an STC without disturbing an already running compatible counter.
 * An incompatible mode or a trigger request on a running STC returns -RT_EBUSY.
 * Request at most one of load and clear. load uses the programmed initial value.
 * Audio capture bits are valid only for STC0, are added to existing ones, and
 * persist across disable/enable; use sysctl_stc_set_audio_capture() to clear.
 */
int sysctl_stc_enable(sysctl_stc_id_e id, sysctl_stc_mode_e mode,
                      uint32_t capture_mask, bool load, bool clear);

/*
 * The caller must coordinate stop, load and clear with other counter users.
 * Returns -RT_EBUSY on STC0 while claimed by sysctl_stc_enable_media_clock().
 */
int sysctl_stc_disable(sysctl_stc_id_e id);
int sysctl_stc_load(sysctl_stc_id_e id);
int sysctl_stc_clear(sysctl_stc_id_e id);

/*
 * Report the hardware configuration; audio_capture_mask is zero for STC1-3.
 * Returns -RT_EIO if the hardware mode field holds a reserved value.
 */
int sysctl_stc_get_config(sysctl_stc_id_e id, sysctl_stc_config_t *config);

/* Enable or disable the selected STC0 audio capture sources. */
int sysctl_stc_set_audio_capture(uint32_t capture_mask, bool enable);

/*
 * Start STC0 at 1 MHz in the cpu_ticks_us() epoch and claim it as the shared
 * media clock. Adopt STC0 already running at 1 MHz (e.g. from U-Boot)
 * without reloading it, assuming its epoch already matches cpu_ticks_us().
 * Return -RT_EBUSY at another running rate or after a generic epoch mutation.
 */
int sysctl_stc_enable_media_clock(uint32_t audio_capture_mask);

/*
 * Program/read the preset without changing the live count or enable state.
 * Setting STC0's preset returns -RT_EBUSY while claimed as the media clock.
 */
int sysctl_stc_set_initial_value(sysctl_stc_id_e id, uint64_t value);
int sysctl_stc_get_initial_value(sysctl_stc_id_e id, uint64_t *value);

/*
 * Read one or both hardware latches. When both outputs are requested, current
 * is re-checked after reading previous so the pair comes from the same event.
 * Returns -RT_EBUSY without changing the outputs if the latch is unstable.
 */
int sysctl_stc_read_capture(sysctl_stc_capture_e capture,
                            uint64_t *current, uint64_t *previous);

bool sysctl_stc_is_ready(void);

#ifdef __cplusplus
}
#endif

#endif /* __SYSCTL_STC_H__ */
