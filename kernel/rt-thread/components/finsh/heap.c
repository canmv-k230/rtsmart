/* SPDX-License-Identifier: Apache-2.0 */
#include <rtthread.h>

#define HEAP_ROWS 16
static const rt_uint32_t limits[] = {64, 128, 256, 1024, 4096, 16384, 65536, 131072};
#define HEAP_BINS (sizeof(limits) / sizeof(limits[0]) + 1)

struct heap_row
{
    rt_ubase_t address;
    rt_size_t size;
    rt_bool_t used;
#ifdef RT_USING_MEMHEAP_TRACE
    struct rt_memheap_trace trace;
#endif
};

struct heap_report
{
    char name[RT_NAME_MAX + 1];
    rt_size_t total, available, largest;
    unsigned int bins[HEAP_BINS][2];
    unsigned int regions, matched, shown;
    rt_size_t matched_bytes;
    struct heap_row rows[HEAP_ROWS];
};

static void save_row(struct heap_report *report, struct rt_memheap_item *item, unsigned int offset)
{
    struct heap_row *row;

    report->matched_bytes += RT_MEMHEAP_ITEM_SIZE(item);
    if (report->matched++ < offset || report->shown == HEAP_ROWS)
        return;

    row = &report->rows[report->shown++];
    row->address = (rt_ubase_t)item + RT_MEMHEAP_SIZE;
    row->size = RT_MEMHEAP_ITEM_SIZE(item);
    row->used = RT_MEMHEAP_IS_USED(item);
#ifdef RT_USING_MEMHEAP_TRACE
    if (row->used)
        row->trace = item->trace;
#endif
}

/* The circular list ends in a used, zero-length sentinel. A pin is a whole
 * run of live blocks between free blocks, not necessarily a single object. */
static void collect_heap(struct rt_memheap *heap, struct heap_report *report,
                         char mode, unsigned int offset)
{
    struct rt_memheap_item *item, *left = RT_NULL;

    report->total = heap->pool_size;
    report->available = heap->available_size;
    for (item = heap->block_list; item->next != heap->block_list; item = item->next)
    {
        rt_size_t size = RT_MEMHEAP_ITEM_SIZE(item);
        unsigned int bin = 0;

        while (bin < HEAP_BINS - 1 && size > limits[bin])
            bin++;
        report->bins[bin][RT_MEMHEAP_IS_USED(item)]++;
        if (!RT_MEMHEAP_IS_USED(item))
        {
            if (size > report->largest)
                report->largest = size;
            if (left && left->next != item)
            {
                report->regions++;
                if (mode == 'p')
                {
                    struct rt_memheap_item *pin;
                    for (pin = left->next; pin != item; pin = pin->next)
                        save_row(report, pin, offset);
                }
            }
            left = item;
        }
        if (mode == 'a')
            save_row(report, item, offset);
#ifdef RT_USING_MEMHEAP_TRACE
        if (mode == 'd' && RT_MEMHEAP_IS_USED(item) && item->trace.epoch == heap->trace_epoch)
            save_row(report, item, offset);
#endif
    }
}

static void print_heap(const struct heap_report *report, char mode, unsigned int offset)
{
    unsigned int i;
    unsigned int frag = report->available ?
        (rt_uint64_t)(report->available - report->largest) * 10000 / report->available : 0;

    rt_kprintf("Heap: %.*s  Total: %lu B  Free: %lu B  Largest: %lu B\n",
               RT_NAME_MAX, report->name, (unsigned long)report->total,
               (unsigned long)report->available, (unsigned long)report->largest);
    rt_kprintf("Fragmentation: %u.%02u%%  Pinned regions: %u\n",
               frag / 100, frag % 100, report->regions);
    if (!mode)
    {
        rt_kprintf("Block size (B)    Allocated       Free\n");
        for (i = 0; i < HEAP_BINS; i++)
        {
            if (report->bins[i][0] || report->bins[i][1])
                rt_kprintf("%2s %11u %12u %10u\n", i == HEAP_BINS - 1 ? ">" : "<=",
                           limits[i == HEAP_BINS - 1 ? i - 1 : i],
                           report->bins[i][1], report->bins[i][0]);
        }
        return;
    }
    rt_kprintf("%s: %u blocks, %lu B\n", mode == 'd' ? "New live" : mode == 'p' ? "Pins" : "All",
               report->matched, (unsigned long)report->matched_bytes);
    for (i = 0; i < report->shown; i++)
    {
        const struct heap_row *row = &report->rows[i];
#ifdef RT_USING_MEMHEAP_TRACE
        if (row->used)
        {
            rt_kprintf("0x%08lx %9lu used  caller=0x%08lx tick=%lu %.*s\n",
                       (unsigned long)row->address, (unsigned long)row->size,
                       (unsigned long)row->trace.caller, (unsigned long)row->trace.tick,
                       RT_NAME_MAX, row->trace.thread);
            continue;
        }
#endif
        rt_kprintf("0x%08lx %9lu %s\n", (unsigned long)row->address,
                   (unsigned long)row->size, row->used ? "used" : "free");
    }
    if (offset + report->shown < report->matched)
        rt_kprintf("Next: list_heap -%c %u\n", mode, offset + report->shown);
}

static int list_heap(int argc, char **argv)
{
    unsigned int index, offset = 0;
    char mode = 0;

    if (argc > 1)
    {
        if (argc > 3 || argv[1][0] != '-' || !argv[1][1] || argv[1][2])
            goto usage;
        mode = argv[1][1];
        if (mode != 'a' && mode != 'p' && mode != 's' && mode != 'd')
            goto usage;
        if (argc == 3)
        {
            const char *p = argv[2];
            if (mode == 's' || !*p)
                goto usage;
            for (; *p; p++)
            {
                if (*p < '0' || *p > '9' || offset > (~0U - (*p - '0')) / 10)
                    goto usage;
                offset = offset * 10 + (*p - '0');
            }
        }
    }
#ifndef RT_USING_MEMHEAP_TRACE
    if (mode == 's' || mode == 'd')
    {
        rt_kprintf("Enable RT_USING_MEMHEAP_TRACE for snapshots.\n");
        return -RT_ENOSYS;
    }
#endif
    for (index = 0; ; index++)
    {
        struct heap_report report = {0};
        struct rt_memheap *heap;
        rt_err_t ret = rt_memheap_try_take_at(index, report.name, &heap);
        if (ret == -RT_EEMPTY)
            break;
        if (ret != RT_EOK)
        {
            rt_kprintf("%.*s: busy\n", RT_NAME_MAX, report.name);
            continue;
        }
#ifdef RT_USING_MEMHEAP_TRACE
        if (mode == 's')
        {
            heap->trace_epoch++;
            rt_sem_release(&heap->lock);
            rt_kprintf("%.*s: snapshot saved\n", RT_NAME_MAX, report.name);
            continue;
        }
        if (mode == 'd' && !heap->trace_epoch)
        {
            rt_sem_release(&heap->lock);
            rt_kprintf("%.*s: run list_heap -s first\n", RT_NAME_MAX, report.name);
            continue;
        }
#endif
        collect_heap(heap, &report, mode, offset);
        rt_sem_release(&heap->lock);
        print_heap(&report, mode, offset);
    }
    return 0;

usage:
    rt_kprintf("Usage: list_heap [-a|-p|-s|-d] [offset]\n"
               "  -a all blocks  -p pins  -s snapshot  -d live since snapshot\n");
    return -RT_EINVAL;
}
MSH_CMD_EXPORT(list_heap, show heap fragmentation and pinned allocations);
