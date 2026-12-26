/*
 * Copyright (c) 2006-2019, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2019-11-01     Jesven      The first version
 */
#include <stdint.h>

#include <rthw.h>
#include <rtthread.h>

#ifdef RT_USING_USERSPACE

#include <page.h>
#include <mmu.h>

#define ARCH_PAGE_LIST_SIZE     (ARCH_ADDRESS_WIDTH_BITS - ARCH_PAGE_SHIFT)

#define DBG_TAG "PAGE"
#define DBG_LVL DBG_WARNING
#include <rtdbg.h>

struct page
{
    struct page *next;  /* same level next */
    struct page *pre;   /* same level pre  */
    uint32_t size_bits; /* if is ARCH_ADDRESS_WIDTH_BITS, means not free */
    int ref_cnt;        /* page group ref count */
};

static struct page* page_start;
static void*  page_addr;
static size_t page_nr;
static size_t used_page_nr;
static size_t used_page_nr_peak;

static struct page *page_list[ARCH_PAGE_LIST_SIZE];
/* Keep shell snapshots bounded even when the page pool is fragmented. */
static size_t free_blocks[ARCH_PAGE_LIST_SIZE];

RT_WEAK int rt_hw_clz(size_t n)
{
    int bits = sizeof(size_t) * 8;

    n |= (n >> 1);
    n |= (n >> 2);
    n |= (n >> 4);
    n |= (n >> 8);
    n |= (n >> 16);

#ifdef ARCH_CPU_64BIT
    n |= (n >> 32);

    n = (n & 0x5555555555555555UL) + ((n >> 1) & 0x5555555555555555UL);
    n = (n & 0x3333333333333333UL) + ((n >> 2) & 0x3333333333333333UL);
    n = (n & 0x0707070707070707UL) + ((n >> 4) & 0x0707070707070707UL);
    n = (n & 0x000f000f000f000fUL) + ((n >> 8) & 0x000f000f000f000fUL);
    n = (n & 0x0000001f0000001fUL) + ((n >> 16) & 0x0000001f0000001fUL);
    n = (n & 0x000000000000003fUL) + ((n >> 32) & 0x000000000000003fUL);
#else
    n = (n & 0x55555555UL) + ((n >> 1) & 0x55555555UL);
    n = (n & 0x33333333UL) + ((n >> 2) & 0x33333333UL);
    n = (n & 0x07070707UL) + ((n >> 4) & 0x07070707UL);
    n = (n & 0x000f000fUL) + ((n >> 8) & 0x000f000fUL);
    n = (n & 0x0000001fUL) + ((n >> 16) & 0x0000001fUL);
#endif
    return bits - n;
}

RT_WEAK int rt_hw_ctz(size_t n)
{
    int ret = sizeof(size_t) * 8;

    if (n)
    {
        ret -= (rt_hw_clz(n ^ (n - 1)) + 1);
    }
    return ret;
}

size_t rt_page_bits(size_t size)
{
    if (size <= ARCH_PAGE_SIZE)
        return 0;
    int bit = sizeof(size_t) * 8 - rt_hw_clz(size) - 1;

    if ((size ^ (1UL << bit)) != 0)
    {
        bit++;
    }
    bit -= ARCH_PAGE_SHIFT;
    return bit;
}

static struct page * addr_to_page(void *addr)
{
    size_t off;

    if ((size_t)addr < (size_t)page_addr)
    {
        return 0;
    }
    off = (size_t)addr - (size_t)page_addr;
    off >>= ARCH_PAGE_SHIFT;
    if (off >= page_nr)
    {
        return 0;
    }
    return &page_start[off];
}

static void* page_to_addr(struct page* p)
{
    if (!p)
    {
        return 0;
    }
    return (void*)((char*)page_addr + ((p - page_start) << ARCH_PAGE_SHIFT));
}

static inline struct page *buddy_get(struct page *p, uint32_t size_bits)
{
    size_t addr;

    addr = (size_t)page_to_addr(p);
    addr ^= (1UL << (size_bits + ARCH_PAGE_SHIFT));
    return addr_to_page((void*)addr);
}

static void page_remove(struct page *p, uint32_t size_bits)
{
    free_blocks[size_bits]--;
    if (p->pre)
    {
        p->pre->next = p->next;
    }
    else
    {
        page_list[size_bits] = p->next;
    }

    if (p->next)
    {
        p->next->pre = p->pre;
    }

    p->size_bits = ARCH_ADDRESS_WIDTH_BITS;
}

static void page_insert(struct page *p, uint32_t size_bits)
{
    free_blocks[size_bits]++;
    p->next = page_list[size_bits];
    if (p->next)
    {
        p->next->pre = p;
    }
    p->pre = 0;
    page_list[size_bits] = p;
    p->size_bits = size_bits;
}

static struct page *page_group_head(void *addr, uint32_t size_bits)
{
    struct page *head = RT_NULL;

    if (size_bits >= ARCH_PAGE_LIST_SIZE)
    {
        LOG_W("Page order out of range: order=%u addr=%p", (unsigned int)size_bits, addr);
        return RT_NULL;
    }
    if (addr_to_page(addr))
    {
        /* buddy_get() aligns absolute addresses, not offsets from page_addr. */
        size_t bytes = 1UL << (ARCH_PAGE_SHIFT + size_bits);
        head = addr_to_page((void *)RT_ALIGN_DOWN((size_t)addr, bytes));
    }
    if (!head)
        LOG_W("Invalid page address: addr=%p order=%u", addr, (unsigned int)size_bits);
    return head;
}

static int _pages_free(struct page *p, uint32_t size_bits)
{
    uint32_t level = size_bits;
    struct page *buddy;

    RT_ASSERT(p->ref_cnt > 0);
    RT_ASSERT(p->size_bits == ARCH_ADDRESS_WIDTH_BITS);

    p->ref_cnt--;
    if (p->ref_cnt != 0)
    {
        return 0;
    }

    while (level < ARCH_PAGE_LIST_SIZE)
    {
        buddy = buddy_get(p, level);
        if (buddy && buddy->size_bits == level)
        {
            page_remove(buddy, level);
            p = (p < buddy) ? p : buddy;
            level++;
        }
        else
        {
            break;
        }
    }
    page_insert(p, level);
    used_page_nr -= (1 << size_bits);
    return 1;
}

static struct page *_pages_alloc(uint32_t size_bits)
{
    struct page *p;

    if (page_list[size_bits])
    {
        p = page_list[size_bits];
        page_remove(p, size_bits);
    }
    else
    {
        uint32_t level;

        for (level = size_bits + 1; level < ARCH_PAGE_LIST_SIZE; level++)
        {
            if (page_list[level])
            {
                break;
            }
        }
        if (level == ARCH_PAGE_LIST_SIZE)
        {
            return 0;
        }

        p = page_list[level];
        page_remove(p, level);
        while (level > size_bits)
        {
            page_insert(p, level - 1);
            p = buddy_get(p, level - 1);
            level--;
        }
    }
    p->size_bits = ARCH_ADDRESS_WIDTH_BITS;
    p->ref_cnt = 1;
    used_page_nr += (1 << size_bits);
    if (used_page_nr > used_page_nr_peak)
        used_page_nr_peak = used_page_nr;
    return p;
}

int rt_page_ref_get(void *addr, uint32_t size_bits)
{
    struct page *p;
    rt_base_t level;
    int ref;

    p = page_group_head(addr, size_bits);
    level = rt_hw_interrupt_disable();
    ref = p ? p->ref_cnt : 0;
    rt_hw_interrupt_enable(level);
    return ref;
}

void rt_page_ref_inc(void *addr, uint32_t size_bits)
{
    struct page *p;
    rt_base_t level;

    p = page_group_head(addr, size_bits);
    level = rt_hw_interrupt_disable();
    if (p)
        p->ref_cnt++;
    rt_hw_interrupt_enable(level);
}

void *rt_pages_alloc(uint32_t size_bits)
{
    struct page *p;
    rt_base_t level;

    if (size_bits >= ARCH_PAGE_LIST_SIZE)
        return RT_NULL;
    level = rt_hw_interrupt_disable();
    p = _pages_alloc(size_bits);
    rt_hw_interrupt_enable(level);
    return page_to_addr(p);
}

int rt_pages_free(void *addr, uint32_t size_bits)
{
    struct page *p;
    int real_free = 0;

    if (size_bits >= ARCH_PAGE_LIST_SIZE)
        return 0;
    p = addr_to_page(addr);
    if (p)
    {
        rt_base_t level;
        level = rt_hw_interrupt_disable();
        real_free = _pages_free(p, size_bits);
        rt_hw_interrupt_enable(level);
    }
    return real_free;
}

#define PAGE_ADDR_LIMIT 64

static void page_snapshot(struct rt_memory_stats *stats, size_t *counts, void **addresses)
{
    int i;
    size_t saved = 0;
    rt_base_t level = rt_hw_interrupt_disable();

    stats->total = page_nr << ARCH_PAGE_SHIFT;
    stats->used = used_page_nr << ARCH_PAGE_SHIFT;
    stats->peak = used_page_nr_peak << ARCH_PAGE_SHIFT;
    stats->largest = 0;
    stats->free_blocks = 0;

    for (i = 0; i < ARCH_PAGE_LIST_SIZE; i++)
    {
        if (counts)
            counts[i] = free_blocks[i];
        if (!free_blocks[i])
            continue;

        stats->largest = 1UL << (ARCH_PAGE_SHIFT + i);
        stats->free_blocks += free_blocks[i];
        if (addresses)
        {
            struct page *p;
            for (p = page_list[i]; p && saved < PAGE_ADDR_LIMIT; p = p->next)
                addresses[saved++] = page_to_addr(p);
        }
    }
    rt_hw_interrupt_enable(level);
}

void rt_page_get_stats(struct rt_memory_stats *stats)
{
    page_snapshot(stats, RT_NULL, RT_NULL);
}

#ifdef RT_USING_FINSH
static int list_page(int argc, char **argv)
{
    struct rt_memory_stats stats;
    size_t counts[ARCH_PAGE_LIST_SIZE];
    void *addresses[PAGE_ADDR_LIMIT];
    size_t shown = 0;
    int i;
    rt_bool_t verbose = argc == 2 && rt_strncmp(argv[1], "-a", 3) == 0;

    if (argc > 1 && !verbose)
    {
        rt_kprintf("Usage: list_page [-a]  (-a: first %d free block addresses)\n", PAGE_ADDR_LIMIT);
        return -RT_EINVAL;
    }
    page_snapshot(&stats, counts, verbose ? addresses : RT_NULL);
    rt_kprintf("Pages (%lu B): total %lu  used %lu  free %lu  peak %lu\n",
               (unsigned long)ARCH_PAGE_SIZE, (unsigned long)(stats.total >> ARCH_PAGE_SHIFT),
               (unsigned long)(stats.used >> ARCH_PAGE_SHIFT),
               (unsigned long)((stats.total - stats.used) >> ARCH_PAGE_SHIFT),
               (unsigned long)(stats.peak >> ARCH_PAGE_SHIFT));
    rt_kprintf("Free blocks: %lu  Largest: %lu KiB\n",
               (unsigned long)stats.free_blocks, (unsigned long)(stats.largest >> 10));
    if (!stats.free_blocks)
        return 0;

    rt_kprintf("Order  Block (KiB)  Blocks  Free pages  Free (KiB)\n");
    for (i = 0; i < ARCH_PAGE_LIST_SIZE; i++)
    {
        unsigned long block_kib;
        size_t j;

        if (!counts[i])
            continue;
        block_kib = (1UL << (ARCH_PAGE_SHIFT + i)) >> 10;
        rt_kprintf("%5d %12lu %7lu %11lu %11lu\n", i, block_kib,
                   (unsigned long)counts[i], (unsigned long)counts[i] << i,
                   block_kib * counts[i]);
        for (j = 0; verbose && j < counts[i] && shown < PAGE_ADDR_LIMIT; j++)
        {
            rt_kprintf("      0x%08lx\n", (unsigned long)addresses[shown++]);
        }
    }
    if (verbose && shown < stats.free_blocks)
        rt_kprintf("%lu more addresses omitted\n", (unsigned long)(stats.free_blocks - shown));
    return 0;
}
MSH_CMD_EXPORT(list_page, show buddy page usage and free blocks);
#endif

void rt_page_get_info(size_t *total_nr, size_t *free_nr)
{
    rt_base_t level = rt_hw_interrupt_disable();
    *total_nr = page_nr;
    *free_nr = page_nr - used_page_nr;
    rt_hw_interrupt_enable(level);
}

void rt_page_init(rt_region_t reg)
{
    int i;

    LOG_D("split 0x%08x 0x%08x\n", reg.start, reg.end);

    reg.start += ARCH_PAGE_MASK;
    reg.start &= ~ARCH_PAGE_MASK;

    reg.end &= ~ARCH_PAGE_MASK;

    {
        int nr = ARCH_PAGE_SIZE / sizeof(struct page);
        int total = (reg.end - reg.start) >> ARCH_PAGE_SHIFT;
        int mnr = (total + nr) / (nr + 1);

        LOG_D("nr = 0x%08x\n", nr);
        LOG_D("total = 0x%08x\n", total);
        LOG_D("mnr = 0x%08x\n", mnr);

        RT_ASSERT(mnr < total);

        page_start = (struct page*)reg.start;
        reg.start += (mnr << ARCH_PAGE_SHIFT);
        page_addr = (void*)reg.start;
        page_nr = (reg.end - reg.start) >> ARCH_PAGE_SHIFT;

        /* Stale descriptors can look like free buddies before being inserted. */
        rt_memset(page_start, 0, page_nr * sizeof(struct page));
        for (size_t page_idx = 0; page_idx < page_nr; page_idx++)
        {
            page_start[page_idx].size_bits = ARCH_ADDRESS_WIDTH_BITS;
        }
    }

    LOG_D("align 0x%08x 0x%08x\n", reg.start, reg.end);

    /* init free list */
    for (i = 0; i < ARCH_PAGE_LIST_SIZE; i++)
    {
        page_list[i] = 0;
        free_blocks[i] = 0;
    }

    /* add pages to free list */
    while (reg.start != reg.end)
    {
        struct page *p;
        int align_bits;
        int size_bits;

        size_bits = ARCH_ADDRESS_WIDTH_BITS - 1 - rt_hw_clz(reg.end - reg.start);
        align_bits = rt_hw_ctz(reg.start);
        if (align_bits < size_bits)
        {
            size_bits = align_bits;
        }
        p = addr_to_page((void*)reg.start);
        p->size_bits = ARCH_ADDRESS_WIDTH_BITS;
        p->ref_cnt = 1;
        _pages_free(p, size_bits - ARCH_PAGE_SHIFT);
        reg.start += (1UL << size_bits);
    }
    used_page_nr = 0;
    used_page_nr_peak = 0;
}
#endif
