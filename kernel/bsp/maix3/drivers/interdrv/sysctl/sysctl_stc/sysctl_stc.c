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

#include <rthw.h>
#include <rtthread.h>

#include "board.h"
#include "ioremap.h"
#include "riscv_io.h"
#include "sysctl_clk.h"
#include "sysctl_stc.h"
#include "tick.h"

#define STC_CFG_ENABLE             (1U << 0)
#define STC_CFG_LOAD               (1U << 1)
#define STC_CFG_CLEAR              (1U << 2)
#define STC_CFG_MODE_SHIFT         3
#define STC_CFG_MODE_MASK          (3U << STC_CFG_MODE_SHIFT)
#define STC_CFG_AUDIO_CAPTURE_SHIFT 5
#define STC_CFG_AUDIO_CAPTURE_MASK (SYSCTL_STC_AUDIO_CAPTURE_MASK << STC_CFG_AUDIO_CAPTURE_SHIFT)
#define STC_CFG_PULSE_MASK         (STC_CFG_LOAD | STC_CFG_CLEAR)
#define STC_CFG_STRIDE             0x10U
#define STC_INIT_HIGH              0x04U
#define STC_INIT_LOW               0x08U
#define STC_CAPTURE_PREVIOUS       0x08U
#define STC_CAPTURE_READ_TRIES     3

typedef enum
{
    STC0_EPOCH_BOOT = 0,
    STC0_EPOCH_MEDIA_CLOCK,
    STC0_EPOCH_TAINTED,
} stc0_epoch_state_e;

static volatile uint8_t *g_sysctl_stc;
static stc0_epoch_state_e g_stc0_epoch;
#ifdef RT_USING_SMP
static struct rt_spinlock g_sysctl_stc_lock;
#endif

static inline rt_base_t sysctl_stc_lock(void)
{
#ifdef RT_USING_SMP
    return rt_spin_lock_irqsave(&g_sysctl_stc_lock);
#else
    return rt_hw_interrupt_disable();
#endif
}

static inline void sysctl_stc_unlock(rt_base_t level)
{
#ifdef RT_USING_SMP
    rt_spin_unlock_irqrestore(&g_sysctl_stc_lock, level);
#else
    rt_hw_interrupt_enable(level);
#endif
}

static void sysctl_stc_ensure_clock(void)
{
    if (!sysctl_clk_get_leaf_en(SYSCTL_CLK_STC_CLK)) {
        sysctl_clk_set_leaf_en(SYSCTL_CLK_STC_CLK, true);
        rt_hw_dmb();
    }
}

static bool sysctl_stc_read_u64_once(uint32_t offset, uint64_t *value)
{
    const volatile uint8_t *reg = g_sysctl_stc + offset;
    uint32_t high = readl(reg);
    uint32_t low = readl(reg + sizeof(uint32_t));

    if (high == readl(reg)) {
        *value = ((uint64_t)high << 32) | low;
        return true;
    }

    return false;
}

static int sysctl_stc_read_u64(uint32_t offset, uint64_t *value)
{
    /* The latch can be updated by hardware between the two 32-bit reads. */
    for (int i = 0; i < STC_CAPTURE_READ_TRIES; i++) {
        rt_base_t level = rt_hw_interrupt_disable();
        bool ok = sysctl_stc_read_u64_once(offset, value);

        rt_hw_interrupt_enable(level);
        if (ok)
            return RT_EOK;
    }

    return -RT_EBUSY;
}

bool sysctl_stc_is_ready(void)
{
    return g_sysctl_stc != RT_NULL;
}

static int sysctl_stc_get_regs(sysctl_stc_id_e id, volatile uint8_t **regs)
{
    if (!sysctl_stc_is_ready())
        return -RT_ENOSYS;
    if ((unsigned int)id >= SYSCTL_STC_MAX)
        return -RT_EINVAL;

    *regs = g_sysctl_stc + (uint32_t)id * STC_CFG_STRIDE;
    return RT_EOK;
}

static void sysctl_stc_update_cfg(volatile void *reg, uint32_t clear_mask,
                                  uint32_t set_mask)
{
    rt_base_t level = sysctl_stc_lock();
    uint32_t cfg = readl(reg) & ~(STC_CFG_PULSE_MASK | clear_mask);

    writel(cfg | set_mask, reg);
    rt_hw_dmb();
    sysctl_stc_unlock(level);
}

static int sysctl_stc_mutate_cfg(sysctl_stc_id_e id, uint32_t clear_mask,
                                 uint32_t set_mask)
{
    volatile uint8_t *regs;
    rt_base_t level;
    uint32_t cfg;
    int ret = sysctl_stc_get_regs(id, &regs);

    if (ret != RT_EOK)
        return ret;

    level = sysctl_stc_lock();
    if (id == SYSCTL_STC_0 && g_stc0_epoch == STC0_EPOCH_MEDIA_CLOCK) {
        sysctl_stc_unlock(level);
        return -RT_EBUSY;
    }

    cfg = readl(regs) & ~(STC_CFG_PULSE_MASK | clear_mask);
    writel(cfg | set_mask, regs);
    rt_hw_dmb();
    if (id == SYSCTL_STC_0)
        g_stc0_epoch = STC0_EPOCH_TAINTED;
    sysctl_stc_unlock(level);
    return RT_EOK;
}

int sysctl_stc_enable(sysctl_stc_id_e id, sysctl_stc_mode_e mode,
                      uint32_t capture_mask, bool load, bool clear)
{
    volatile uint8_t *regs;
    rt_base_t level;
    uint32_t cfg;
    uint32_t hw_mode;
    bool was_enabled;
    int ret = sysctl_stc_get_regs(id, &regs);

    if (ret != RT_EOK)
        return ret;
    if ((unsigned int)mode >= SYSCTL_STC_MODE_MAX ||
        (capture_mask & ~SYSCTL_STC_AUDIO_CAPTURE_MASK) ||
        (id != SYSCTL_STC_0 && capture_mask) || (load && clear))
        return -RT_EINVAL;

    hw_mode = (uint32_t)mode << STC_CFG_MODE_SHIFT;
    level = sysctl_stc_lock();
    cfg = readl(regs);
    was_enabled = (cfg & STC_CFG_ENABLE) != 0;

    if ((was_enabled &&
         ((cfg & STC_CFG_MODE_MASK) != hw_mode || load || clear)) ||
        (!was_enabled && id == SYSCTL_STC_0 &&
         g_stc0_epoch == STC0_EPOCH_MEDIA_CLOCK)) {
        sysctl_stc_unlock(level);
        return -RT_EBUSY;
    }

    sysctl_stc_ensure_clock();
    cfg &= ~(STC_CFG_PULSE_MASK | STC_CFG_MODE_MASK);
    cfg |= STC_CFG_ENABLE | hw_mode | (capture_mask << STC_CFG_AUDIO_CAPTURE_SHIFT);
    if (load)
        cfg |= STC_CFG_LOAD;
    if (clear)
        cfg |= STC_CFG_CLEAR;
    writel(cfg, regs);
    rt_hw_dmb();
    if (id == SYSCTL_STC_0 && !was_enabled)
        g_stc0_epoch = STC0_EPOCH_TAINTED;
    sysctl_stc_unlock(level);

    return RT_EOK;
}

int sysctl_stc_disable(sysctl_stc_id_e id)
{
    return sysctl_stc_mutate_cfg(id, STC_CFG_ENABLE, 0);
}

int sysctl_stc_enable_media_clock(uint32_t mask)
{
    volatile uint8_t *regs;
    const uint32_t mode = SYSCTL_STC_MODE_1M << STC_CFG_MODE_SHIFT;
    int ret = sysctl_stc_get_regs(SYSCTL_STC_0, &regs);

    if (ret != RT_EOK)
        return ret;
    if (mask & ~SYSCTL_STC_AUDIO_CAPTURE_MASK)
        return -RT_EINVAL;
    rt_base_t level = sysctl_stc_lock();
    uint32_t cfg = readl(regs) & ~STC_CFG_PULSE_MASK;
    if (!(cfg & STC_CFG_ENABLE)) {
        /* STC exposes latches, not a live read. Seed its epoch before any
         * capture so software-timestamped sources can use the same timeline. */
        uint64_t us = cpu_ticks_us();
        sysctl_stc_ensure_clock();
        writel((uint32_t)(us >> 32), regs + STC_INIT_HIGH);
        writel((uint32_t)us, regs + STC_INIT_LOW);
        rt_hw_dmb();
        cfg = (cfg & ~STC_CFG_MODE_MASK) | mode | STC_CFG_ENABLE | STC_CFG_LOAD;
    } else if ((cfg & STC_CFG_MODE_MASK) != mode ||
               g_stc0_epoch == STC0_EPOCH_TAINTED) {
        sysctl_stc_unlock(level);
        return -RT_EBUSY;
    } else {
        sysctl_stc_ensure_clock();
    }
    writel(cfg | (mask << STC_CFG_AUDIO_CAPTURE_SHIFT), regs);
    rt_hw_dmb();
    g_stc0_epoch = STC0_EPOCH_MEDIA_CLOCK;
    sysctl_stc_unlock(level);
    return RT_EOK;
}

int sysctl_stc_load(sysctl_stc_id_e id)
{
    return sysctl_stc_mutate_cfg(id, 0, STC_CFG_LOAD);
}

int sysctl_stc_clear(sysctl_stc_id_e id)
{
    return sysctl_stc_mutate_cfg(id, 0, STC_CFG_CLEAR);
}

int sysctl_stc_get_config(sysctl_stc_id_e id, sysctl_stc_config_t *config)
{
    volatile uint8_t *regs;
    uint32_t cfg;
    uint32_t mode;
    int ret = sysctl_stc_get_regs(id, &regs);

    if (ret != RT_EOK)
        return ret;
    if (!config)
        return -RT_EINVAL;

    cfg = readl(regs);
    mode = (cfg & STC_CFG_MODE_MASK) >> STC_CFG_MODE_SHIFT;
    if (mode >= SYSCTL_STC_MODE_MAX)
        return -RT_EIO;
    config->mode = (sysctl_stc_mode_e)mode;
    config->enabled = (cfg & STC_CFG_ENABLE) != 0;
    config->audio_capture_mask = id == SYSCTL_STC_0
        ? (cfg & STC_CFG_AUDIO_CAPTURE_MASK) >> STC_CFG_AUDIO_CAPTURE_SHIFT : 0;
    return RT_EOK;
}

int sysctl_stc_set_audio_capture(uint32_t capture_mask, bool enable)
{
    volatile uint8_t *regs;
    uint32_t hw_mask;
    int ret = sysctl_stc_get_regs(SYSCTL_STC_0, &regs);

    if (ret != RT_EOK)
        return ret;
    if (capture_mask & ~SYSCTL_STC_AUDIO_CAPTURE_MASK)
        return -RT_EINVAL;

    hw_mask = capture_mask << STC_CFG_AUDIO_CAPTURE_SHIFT;
    sysctl_stc_update_cfg(regs, hw_mask, enable ? hw_mask : 0);
    return RT_EOK;
}

int sysctl_stc_set_initial_value(sysctl_stc_id_e id, uint64_t value)
{
    volatile uint8_t *regs;
    rt_base_t level;
    int ret = sysctl_stc_get_regs(id, &regs);

    if (ret != RT_EOK)
        return ret;

    level = sysctl_stc_lock();
    if (id == SYSCTL_STC_0 && g_stc0_epoch == STC0_EPOCH_MEDIA_CLOCK) {
        sysctl_stc_unlock(level);
        return -RT_EBUSY;
    }
    writel((uint32_t)(value >> 32), regs + STC_INIT_HIGH);
    writel((uint32_t)value, regs + STC_INIT_LOW);
    /* Order both halves before a later LOAD from another caller. */
    rt_hw_dmb();
    sysctl_stc_unlock(level);
    return RT_EOK;
}

int sysctl_stc_get_initial_value(sysctl_stc_id_e id, uint64_t *value)
{
    volatile uint8_t *regs;
    rt_base_t level;
    uint32_t high;
    uint32_t low;
    int ret = sysctl_stc_get_regs(id, &regs);

    if (ret != RT_EOK)
        return ret;
    if (!value)
        return -RT_EINVAL;

    level = sysctl_stc_lock();
    high = readl(regs + STC_INIT_HIGH);
    low = readl(regs + STC_INIT_LOW);
    sysctl_stc_unlock(level);
    *value = ((uint64_t)high << 32) | low;
    return RT_EOK;
}

int sysctl_stc_read_capture(sysctl_stc_capture_e capture,
                            uint64_t *current, uint64_t *previous)
{
    static const uint32_t capture_offsets[SYSCTL_STC_CAPTURE_MAX] = {
        [SYSCTL_STC_CAPTURE_VI0] = 0x40,
        [SYSCTL_STC_CAPTURE_VI1] = 0x50,
        [SYSCTL_STC_CAPTURE_VI2] = 0x60,
        [SYSCTL_STC_CAPTURE_VO] = 0x70,
        [SYSCTL_STC_CAPTURE_AUDIO0] = 0x80,
        [SYSCTL_STC_CAPTURE_AUDIO1] = 0x90,
    };
    uint32_t offset;
    uint64_t current_value;
    uint64_t previous_value;

    if (!sysctl_stc_is_ready())
        return -RT_ENOSYS;
    if ((unsigned int)capture >= SYSCTL_STC_CAPTURE_MAX || (!current && !previous))
        return -RT_EINVAL;

    offset = capture_offsets[capture];
    if (current && previous) {
        /* Re-read current after previous so a capture event between the two
         * reads cannot return a mismatched pair (e.g., current == previous). */
        for (int i = 0; i < STC_CAPTURE_READ_TRIES; i++) {
            uint64_t verify_current;
            rt_base_t level = rt_hw_interrupt_disable();
            bool ok = sysctl_stc_read_u64_once(offset, &current_value) &&
                      sysctl_stc_read_u64_once(offset + STC_CAPTURE_PREVIOUS,
                                               &previous_value) &&
                      sysctl_stc_read_u64_once(offset, &verify_current) &&
                      current_value == verify_current;

            rt_hw_interrupt_enable(level);
            if (ok) {
                *current = current_value;
                *previous = previous_value;
                return RT_EOK;
            }
        }
        return -RT_EBUSY;
    }

    if ((current && sysctl_stc_read_u64(offset, &current_value) != RT_EOK) ||
        (previous && sysctl_stc_read_u64(offset + STC_CAPTURE_PREVIOUS,
                                         &previous_value) != RT_EOK))
        return -RT_EBUSY;

    if (current)
        *current = current_value;
    if (previous)
        *previous = previous_value;

    return RT_EOK;
}

static int rt_hw_sysctl_stc_init(void)
{
#ifdef RT_USING_SMP
    rt_spin_lock_init(&g_sysctl_stc_lock);
#endif
    g_stc0_epoch = STC0_EPOCH_BOOT;
    g_sysctl_stc = rt_ioremap((void *)STC_BASE_ADDR, STC_IO_SIZE);
    if (!g_sysctl_stc) {
        rt_kprintf("sysctl_stc ioremap error\n");
        return -RT_ENOMEM;
    }

    return RT_EOK;
}
INIT_BOARD_EXPORT(rt_hw_sysctl_stc_init);
