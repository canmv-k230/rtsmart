#!/usr/bin/env python3
"""Test the K230 STC driver with mocked MMIO. Run with python3 test_sysctl_stc.py."""

from pathlib import Path
import os
import subprocess
import tempfile

BSP = Path(__file__).resolve().parents[2]
DRIVER = BSP / "drivers/interdrv/sysctl/sysctl_stc"

STUBS = r"""
#pragma once
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define RT_NULL NULL
#define RT_EOK 0
#define RT_ENOMEM 5
#define RT_ENOSYS 6
#define RT_EBUSY 7
#define RT_EIO 8
#define RT_EINVAL 10
#define STC_BASE_ADDR 0x91108000UL
#define STC_IO_SIZE 0x1000UL
#define INIT_BOARD_EXPORT(fn) int stc_init(void) { return fn(); }
#define rt_kprintf(...) ((void)0)
#define rt_hw_dmb() ((void)0)
uint64_t cpu_ticks_us(void);

typedef enum {
    SYSCTL_CLK_STC_CLK = 1,
} sysctl_clk_node_e;
bool sysctl_clk_get_leaf_en(sysctl_clk_node_e leaf);
void sysctl_clk_set_leaf_en(sysctl_clk_node_e leaf, bool enable);

typedef long rt_base_t;
static bool irq_disabled;
static inline rt_base_t rt_hw_interrupt_disable(void)
{
    assert(!irq_disabled);
    irq_disabled = true;
    return 1;
}
static inline void rt_hw_interrupt_enable(rt_base_t level)
{
    assert(irq_disabled && level == 1);
    irq_disabled = false;
}
#ifdef RT_USING_SMP
struct rt_spinlock { int held; };
static inline void rt_spin_lock_init(struct rt_spinlock *lock)
{
    lock->held = 0;
}
static inline rt_base_t rt_spin_lock_irqsave(struct rt_spinlock *lock)
{
    assert(!lock->held);
    lock->held = 1;
    return rt_hw_interrupt_disable();
}
static inline void rt_spin_unlock_irqrestore(struct rt_spinlock *lock, rt_base_t level)
{
    assert(lock->held && level == 1);
    lock->held = 0;
    rt_hw_interrupt_enable(level);
}
#endif

void *rt_ioremap(void *address, size_t size);
uint32_t readl(const volatile void *address);
void writel(uint32_t value, volatile void *address);
"""

TEST = r"""
#include "sysctl_stc.c"

static uint32_t regs[STC_IO_SIZE / sizeof(uint32_t)];
static unsigned writes;
static unsigned high_changes;
static unsigned changing_offset;
static unsigned pair_events;
static bool map_fails = true;
static uint64_t now_us = UINT64_C(0x123456789);
static bool stc_clk_enabled = false;
static unsigned clk_enables = 0;

uint64_t cpu_ticks_us(void) { return now_us; }

bool sysctl_clk_get_leaf_en(sysctl_clk_node_e leaf)
{
    assert(leaf == SYSCTL_CLK_STC_CLK);
    return stc_clk_enabled;
}

void sysctl_clk_set_leaf_en(sysctl_clk_node_e leaf, bool enable)
{
    assert(leaf == SYSCTL_CLK_STC_CLK);
#ifdef RT_USING_SMP
    assert(g_sysctl_stc_lock.held);
#endif
    assert(irq_disabled);
    stc_clk_enabled = enable;
    if (enable)
        ++clk_enables;
}

void *rt_ioremap(void *address, size_t size)
{
    assert((uintptr_t)address == STC_BASE_ADDR && size == STC_IO_SIZE);
    return map_fails ? NULL : regs;
}

uint32_t readl(const volatile void *address)
{
    unsigned offset = (const volatile uint8_t *)address - (const uint8_t *)regs;
    assert(offset < sizeof(regs) && offset % 4 == 0);
    if (offset >= 0x40)
        assert(irq_disabled);
    uint32_t *reg = &regs[offset / 4];
    if (offset == 0x48 && pair_events) {
        --pair_events;
        regs[0x48 / 4] = regs[0x40 / 4];
        regs[0x4c / 4] = regs[0x44 / 4];
        regs[0x44 / 4] += 0x10;
    }
    if (offset == changing_offset && high_changes) {
        --high_changes;
        return (*reg)++;
    }
    return *reg;
}

void writel(uint32_t value, volatile void *address)
{
    unsigned offset = (volatile uint8_t *)address - (uint8_t *)regs;
#ifdef RT_USING_SMP
    assert(g_sysctl_stc_lock.held);
#else
    assert(irq_disabled);
#endif
    assert(offset <= 0x38 && (offset % 0x10 == 0 ||
                             offset % 0x10 == 4 || offset % 0x10 == 8));
    regs[offset / 4] = value;
    ++writes;
}

int main(void)
{
    uint64_t current = 0;
    uint64_t previous = 0;
    sysctl_stc_config_t config;

    assert(stc_init() == -RT_ENOMEM);
    assert(!sysctl_stc_is_ready());
    assert(sysctl_stc_enable(SYSCTL_STC_0, SYSCTL_STC_MODE_1M, 0, false, false) == -RT_ENOSYS);
    assert(sysctl_stc_set_initial_value(SYSCTL_STC_0, 0) == -RT_ENOSYS);
    assert(sysctl_stc_read_capture(SYSCTL_STC_CAPTURE_VI0, &current, NULL) == -RT_ENOSYS);

    map_fails = false;
    assert(stc_init() == RT_EOK && sysctl_stc_is_ready() && writes == 0);
    assert(sysctl_stc_enable(SYSCTL_STC_MAX, SYSCTL_STC_MODE_1M, 0, false, false) == -RT_EINVAL);
    assert(sysctl_stc_enable(SYSCTL_STC_0, SYSCTL_STC_MODE_MAX, 0, false, false) == -RT_EINVAL);
    assert(sysctl_stc_enable(SYSCTL_STC_0, SYSCTL_STC_MODE_1M, 4, false, false) == -RT_EINVAL);
    assert(sysctl_stc_enable(SYSCTL_STC_1, SYSCTL_STC_MODE_1M, 1, false, false) == -RT_EINVAL);
    assert(sysctl_stc_enable(SYSCTL_STC_0, SYSCTL_STC_MODE_1M, 0, true, true) == -RT_EINVAL);
    assert(sysctl_stc_disable(SYSCTL_STC_MAX) == -RT_EINVAL);
    assert(sysctl_stc_get_config(SYSCTL_STC_0, NULL) == -RT_EINVAL);
    assert(sysctl_stc_set_initial_value(SYSCTL_STC_MAX, 0) == -RT_EINVAL);
    assert(sysctl_stc_get_initial_value(SYSCTL_STC_0, NULL) == -RT_EINVAL);
    assert(sysctl_stc_set_audio_capture(4, false) == -RT_EINVAL);
    assert(sysctl_stc_clear(SYSCTL_STC_MAX) == -RT_EINVAL);
    assert(sysctl_stc_load(SYSCTL_STC_MAX) == -RT_EINVAL);
    assert(writes == 0);

    assert(sysctl_stc_enable(SYSCTL_STC_0, SYSCTL_STC_MODE_1M, 1, false, true) == RT_EOK);
    assert(stc_clk_enabled && clk_enables == 1);
    assert(regs[0] == 0x2d);
    assert(sysctl_stc_enable(SYSCTL_STC_0, SYSCTL_STC_MODE_1M, 2, true, false) == -RT_EBUSY);
    assert(sysctl_stc_enable(SYSCTL_STC_0, SYSCTL_STC_MODE_1M, 2, false, true) == -RT_EBUSY);
    assert(regs[0] == 0x2d && writes == 1);
    assert(sysctl_stc_enable(SYSCTL_STC_0, SYSCTL_STC_MODE_1M, 2, false, false) == RT_EOK);
    assert(regs[0] == 0x69);
    assert(sysctl_stc_enable(SYSCTL_STC_0, SYSCTL_STC_MODE_90K, 0, false, false) == -RT_EBUSY);
    assert(regs[0] == 0x69 && writes == 2);
    assert(sysctl_stc_enable(SYSCTL_STC_1, SYSCTL_STC_MODE_27M, 0, true, false) == RT_EOK);
    assert(sysctl_stc_enable(SYSCTL_STC_2, SYSCTL_STC_MODE_90K, 0, false, false) == RT_EOK);
    assert(sysctl_stc_enable(SYSCTL_STC_3, SYSCTL_STC_MODE_1M, 0, false, false) == RT_EOK);
    assert(regs[4] == 0x03 && regs[8] == 0x11 && regs[12] == 0x09);

    assert(sysctl_stc_get_config(SYSCTL_STC_0, &config) == RT_EOK);
    assert(config.enabled && config.mode == SYSCTL_STC_MODE_1M && config.audio_capture_mask == 3);
    regs[0] |= STC_CFG_MODE_MASK;
    config.mode = SYSCTL_STC_MODE_27M;
    assert(sysctl_stc_get_config(SYSCTL_STC_0, &config) == -RT_EIO);
    assert(config.mode == SYSCTL_STC_MODE_27M);
    regs[0] = (regs[0] & ~STC_CFG_MODE_MASK) | (SYSCTL_STC_MODE_1M << STC_CFG_MODE_SHIFT);
    assert(sysctl_stc_set_audio_capture(SYSCTL_STC_AUDIO0_CAPTURE_EN, false) == RT_EOK);
    assert(regs[0] == 0x49);
    assert(sysctl_stc_set_audio_capture(SYSCTL_STC_AUDIO0_CAPTURE_EN, true) == RT_EOK);
    assert(regs[0] == 0x69);

    for (unsigned id = 0; id < SYSCTL_STC_MAX; ++id) {
        unsigned offset = id * 4;
        uint32_t cfg = regs[offset] & ~0x06U;
        uint64_t preset = UINT64_C(0x0123456789abcdef) + id;
        uint64_t value = 0;

        assert(sysctl_stc_set_initial_value(id, preset) == RT_EOK);
        assert(regs[offset + 1] == 0x01234567);
        assert(regs[offset + 2] == 0x89abcdefU + id);
        assert(sysctl_stc_get_initial_value(id, &value) == RT_EOK && value == preset);
        assert(sysctl_stc_load(id) == RT_EOK && regs[offset] == (cfg | 0x02));
        assert(sysctl_stc_clear(id) == RT_EOK && regs[offset] == (cfg | 0x04));
        assert(sysctl_stc_disable(id) == RT_EOK && regs[offset] == (cfg & ~0x01U));
        assert(sysctl_stc_get_config(id, &config) == RT_EOK);
        assert(!config.enabled && config.audio_capture_mask == (id == 0 ? 3 : 0));
    }
    assert(sysctl_stc_enable(SYSCTL_STC_2, SYSCTL_STC_MODE_1M, 0, true, false) == RT_EOK);
    assert(regs[8] == 0x0b);

    for (unsigned i = 0x40 / 4; i <= 0x9c / 4; ++i)
        regs[i] = i * 4;
    assert(sysctl_stc_read_capture(SYSCTL_STC_CAPTURE_MAX, &current, NULL) == -RT_EINVAL);
    assert(sysctl_stc_read_capture(SYSCTL_STC_CAPTURE_VI0, NULL, NULL) == -RT_EINVAL);
    for (unsigned capture = 0; capture < SYSCTL_STC_CAPTURE_MAX; ++capture) {
        uint64_t offset = 0x40 + 0x10 * capture;

        assert(sysctl_stc_read_capture(capture, &current, &previous) == RT_EOK);
        assert(current == ((offset << 32) | (offset + 4)));
        assert(previous == (((offset + 8) << 32) | (offset + 12)));
    }

    changing_offset = 0x40;
    high_changes = 1;
    assert(sysctl_stc_read_capture(SYSCTL_STC_CAPTURE_VI0, &current, NULL) == RT_EOK);
    assert(current == UINT64_C(0x4100000044));

    /* Pair read must retry across a transient high-word rollover rather than aborting. */
    changing_offset = 0x40;
    high_changes = 1;
    assert(sysctl_stc_read_capture(SYSCTL_STC_CAPTURE_VI0, &current, &previous) == RT_EOK);
    assert(current == UINT64_C(0x4200000044) && previous == UINT64_C(0x480000004c));

    changing_offset = 0x48;
    high_changes = 1;
    assert(sysctl_stc_read_capture(SYSCTL_STC_CAPTURE_VI0, &current, &previous) == RT_EOK);
    assert(current == UINT64_C(0x4200000044) && previous == UINT64_C(0x490000004c));

    changing_offset = 0x48;
    high_changes = 10;
    current = 1;
    previous = 2;
    assert(sysctl_stc_read_capture(SYSCTL_STC_CAPTURE_VI0, &current, &previous) == -RT_EBUSY);
    assert(current == 1 && previous == 2);
    high_changes = 0;

    regs[0x40 / 4] = 0x40;
    regs[0x44 / 4] = 0x44;
    regs[0x48 / 4] = 0x40;
    regs[0x4c / 4] = 0x34;
    pair_events = 1;
    assert(sysctl_stc_read_capture(SYSCTL_STC_CAPTURE_VI0, &current, &previous) == RT_EOK);
    assert(current == UINT64_C(0x4000000054) && previous == UINT64_C(0x4000000044));

    pair_events = 10;
    current = 3;
    previous = 4;
    assert(sysctl_stc_read_capture(SYSCTL_STC_CAPTURE_VI0, &current, &previous) == -RT_EBUSY);
    assert(current == 3 && previous == 4);
    pair_events = 0;

    assert(sysctl_stc_disable(SYSCTL_STC_0) == RT_EOK);
    stc_clk_enabled = false;
    assert(sysctl_stc_enable_media_clock(SYSCTL_STC_AUDIO0_CAPTURE_EN) == RT_EOK);
    assert(stc_clk_enabled && clk_enables == 2);
    assert(sysctl_stc_get_initial_value(SYSCTL_STC_0, &current) == RT_EOK);
    assert(current == now_us && (regs[0] & STC_CFG_LOAD));
    ++now_us;
    stc_clk_enabled = false;
    assert(sysctl_stc_enable_media_clock(SYSCTL_STC_AUDIO1_CAPTURE_EN) == RT_EOK);
    assert(stc_clk_enabled && clk_enables == 3);
    assert(sysctl_stc_get_initial_value(SYSCTL_STC_0, &current) == RT_EOK);
    assert(current != now_us && !(regs[0] & STC_CFG_LOAD));
    assert(sysctl_stc_get_config(SYSCTL_STC_0, &config) == RT_EOK);
    assert(config.enabled && config.mode == SYSCTL_STC_MODE_1M);
    assert(config.audio_capture_mask == SYSCTL_STC_AUDIO_CAPTURE_MASK);

    /* Once claimed as the media clock, generic mutators on STC0 must be rejected. */
    assert(sysctl_stc_enable_media_clock(4) == -RT_EINVAL);
    unsigned saved_writes = writes;
    uint32_t saved_cfg0 = regs[0];
    uint64_t saved_init = 0;
    assert(sysctl_stc_get_initial_value(SYSCTL_STC_0, &saved_init) == RT_EOK);
    assert(sysctl_stc_disable(SYSCTL_STC_0) == -RT_EBUSY);
    assert(sysctl_stc_load(SYSCTL_STC_0) == -RT_EBUSY);
    assert(sysctl_stc_clear(SYSCTL_STC_0) == -RT_EBUSY);
    assert(sysctl_stc_set_initial_value(SYSCTL_STC_0, UINT64_C(0xdeadbeef)) == -RT_EBUSY);
    assert(sysctl_stc_enable(SYSCTL_STC_0, SYSCTL_STC_MODE_27M, 0, false, false) == -RT_EBUSY);
    assert(sysctl_stc_enable(SYSCTL_STC_0, SYSCTL_STC_MODE_90K, 0, false, false) == -RT_EBUSY);
    assert(sysctl_stc_enable(SYSCTL_STC_0, SYSCTL_STC_MODE_1M, 0, true, false) == -RT_EBUSY);
    assert(sysctl_stc_enable(SYSCTL_STC_0, SYSCTL_STC_MODE_1M, 0, false, true) == -RT_EBUSY);
    assert(writes == saved_writes && regs[0] == saved_cfg0);
    assert(sysctl_stc_get_initial_value(SYSCTL_STC_0, &current) == RT_EOK && current == saved_init);
    /* Compatible STC0 operations and generic STC1 operations remain allowed. */
    assert(sysctl_stc_enable(SYSCTL_STC_0, SYSCTL_STC_MODE_1M, 0, false, false) == RT_EOK);
    assert(sysctl_stc_set_audio_capture(SYSCTL_STC_AUDIO0_CAPTURE_EN, false) == RT_EOK);
    assert(sysctl_stc_set_audio_capture(SYSCTL_STC_AUDIO0_CAPTURE_EN, true) == RT_EOK);
    assert(sysctl_stc_set_initial_value(SYSCTL_STC_1, UINT64_C(0x1122334455667788)) == RT_EOK);
    assert(sysctl_stc_enable(SYSCTL_STC_1, SYSCTL_STC_MODE_27M, 0, true, false) == RT_EOK);
    assert(sysctl_stc_load(SYSCTL_STC_1) == RT_EOK);
    assert(sysctl_stc_clear(SYSCTL_STC_1) == RT_EOK);
    assert(sysctl_stc_disable(SYSCTL_STC_1) == RT_EOK);

    /* Boot-started 1 MHz STC0 (e.g. U-Boot harts_early_init) is accepted and claimed. */
    regs[0] = STC_CFG_ENABLE | (SYSCTL_STC_MODE_1M << STC_CFG_MODE_SHIFT) |
              (SYSCTL_STC_AUDIO0_CAPTURE_EN << STC_CFG_AUDIO_CAPTURE_SHIFT);
    regs[1] = 0;
    regs[2] = 0;
    assert(stc_init() == RT_EOK);
    assert(sysctl_stc_enable_media_clock(SYSCTL_STC_AUDIO1_CAPTURE_EN) == RT_EOK);
    assert(!(regs[0] & STC_CFG_LOAD) && regs[1] == 0 && regs[2] == 0);
    assert(sysctl_stc_get_config(SYSCTL_STC_0, &config) == RT_EOK);
    assert(config.enabled && config.mode == SYSCTL_STC_MODE_1M);
    assert(config.audio_capture_mask == SYSCTL_STC_AUDIO_CAPTURE_MASK);
    assert(sysctl_stc_disable(SYSCTL_STC_0) == -RT_EBUSY);
    assert(sysctl_stc_load(SYSCTL_STC_0) == -RT_EBUSY);
    assert(sysctl_stc_clear(SYSCTL_STC_0) == -RT_EBUSY);
    assert(sysctl_stc_set_initial_value(SYSCTL_STC_0, 1) == -RT_EBUSY);

    /* Boot-started non-1 MHz STC0 is rejected without claiming ownership. */
    regs[0] = STC_CFG_ENABLE | (SYSCTL_STC_MODE_27M << STC_CFG_MODE_SHIFT);
    regs[1] = 0;
    regs[2] = 0;
    assert(stc_init() == RT_EOK);
    assert(sysctl_stc_enable_media_clock(0) == -RT_EBUSY);
    assert(sysctl_stc_disable(SYSCTL_STC_0) == RT_EOK);
    now_us = UINT64_C(0x222233334);
    assert(sysctl_stc_enable_media_clock(0) == RT_EOK);
    assert(sysctl_stc_get_initial_value(SYSCTL_STC_0, &current) == RT_EOK);
    assert(current == now_us && (regs[0] & STC_CFG_LOAD));

    /* Generic caller starts STC0 at 1 MHz with custom preset -> media clock rejects. */
    regs[0] = 0;
    regs[1] = 0;
    regs[2] = 0;
    assert(stc_init() == RT_EOK);
    assert(sysctl_stc_set_initial_value(SYSCTL_STC_0, UINT64_C(0xabcdef)) == RT_EOK);
    assert(sysctl_stc_enable(SYSCTL_STC_0, SYSCTL_STC_MODE_1M, 0, true, false) == RT_EOK);
    assert(sysctl_stc_enable_media_clock(0) == -RT_EBUSY);
    /* Once stopped, media clock can re-seed from cpu_ticks_us() and claim STC0. */
    assert(sysctl_stc_disable(SYSCTL_STC_0) == RT_EOK);
    now_us = UINT64_C(0x333344445);
    assert(sysctl_stc_enable_media_clock(0) == RT_EOK);
    assert(sysctl_stc_get_initial_value(SYSCTL_STC_0, &current) == RT_EOK);
    assert(current == now_us && (regs[0] & STC_CFG_LOAD));

    /* Generic caller starts stopped STC0 at 1 MHz without load/clear -> tainted. */
    regs[0] = 0;
    assert(stc_init() == RT_EOK);
    assert(sysctl_stc_enable(SYSCTL_STC_0, SYSCTL_STC_MODE_1M, 0, false, false) == RT_EOK);
    assert(sysctl_stc_enable_media_clock(0) == -RT_EBUSY);

    /* Boot-started 1 MHz STC0 tainted by generic load -> media clock rejects. */
    regs[0] = STC_CFG_ENABLE | (SYSCTL_STC_MODE_1M << STC_CFG_MODE_SHIFT);
    assert(stc_init() == RT_EOK);
    assert(sysctl_stc_set_initial_value(SYSCTL_STC_0, UINT64_C(0x1234)) == RT_EOK);
    assert(sysctl_stc_load(SYSCTL_STC_0) == RT_EOK);
    assert(sysctl_stc_enable_media_clock(0) == -RT_EBUSY);

    /* Boot-started 1 MHz STC0 tainted by generic clear -> media clock rejects. */
    regs[0] = STC_CFG_ENABLE | (SYSCTL_STC_MODE_1M << STC_CFG_MODE_SHIFT);
    assert(stc_init() == RT_EOK);
    assert(sysctl_stc_clear(SYSCTL_STC_0) == RT_EOK);
    assert(sysctl_stc_enable_media_clock(0) == -RT_EBUSY);

    /* Boot-started 1 MHz STC0 with compatible non-trigger enable stays untainted. */
    regs[0] = STC_CFG_ENABLE | (SYSCTL_STC_MODE_1M << STC_CFG_MODE_SHIFT);
    regs[1] = 0;
    regs[2] = 0;
    assert(stc_init() == RT_EOK);
    assert(sysctl_stc_enable(SYSCTL_STC_0, SYSCTL_STC_MODE_1M,
                             SYSCTL_STC_AUDIO0_CAPTURE_EN, false, false) == RT_EOK);
    assert(sysctl_stc_enable_media_clock(SYSCTL_STC_AUDIO1_CAPTURE_EN) == RT_EOK);
    assert(!(regs[0] & STC_CFG_LOAD) && regs[1] == 0 && regs[2] == 0);
    assert(sysctl_stc_get_config(SYSCTL_STC_0, &config) == RT_EOK);
    assert(config.audio_capture_mask == SYSCTL_STC_AUDIO_CAPTURE_MASK);

    assert(!irq_disabled);
    return 0;
}
"""

if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as temp_dir:
        temp = Path(temp_dir)
        (temp / "rtthread.h").write_text(STUBS)
        for header in ("board.h", "ioremap.h", "riscv_io.h", "rthw.h", "sysctl_clk.h", "tick.h"):
            (temp / header).touch()
        executable = temp / "test_sysctl_stc"
        for defines in ([], ["-DRT_USING_SMP"]):
            subprocess.run(
                [os.environ.get("CC", "cc"), "-std=c99", "-Wall", "-Wextra", "-Werror",
                 *defines, "-I", temp, "-I", DRIVER, "-xc", "-", "-o", executable],
                input=TEST,
                text=True,
                check=True,
            )
            subprocess.run([executable], check=True)
    print("STC register tests passed (single-core and SMP)")
