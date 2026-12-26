#!/usr/bin/env python3
"""Check free/list_page snapshots against the real memheap and buddy allocators."""

import os
from pathlib import Path
import subprocess
import tempfile

from test_futex_stack_lifecycle import DEFAULT_RTT, write_common_headers


TEST_C = r"""
#include <assert.h>
#include <pthread.h>
#include <rtthread.h>
#include <page.h>

static pthread_barrier_t detach_started;
static rt_sem_t watched;

/* Keep the snapshot open until the detaching thread reaches its blocking take. */
static rt_err_t observe_take(rt_sem_t sem, rt_int32_t time)
{
    if (sem == watched && time == RT_WAITING_FOREVER)
        pthread_barrier_wait(&detach_started);
    return rt_sem_take(sem, time);
}

/* Simulate an owner detaching as soon as fallback drops its lock. */
static struct rt_memheap *detach_on_release;
static rt_err_t observe_release(rt_sem_t sem)
{
    rt_err_t ret = rt_sem_release(sem);
    if (detach_on_release && sem == &detach_on_release->lock) {
        struct rt_memheap *heap = detach_on_release;
        detach_on_release = NULL;
        assert(rt_memheap_detach(heap) == RT_EOK);
    }
    return ret;
}

#define rt_sem_take observe_take
#define rt_sem_release observe_release
#include "memheap.c"
#undef rt_sem_release
#undef rt_sem_take
#include <rtdbg.h>
static unsigned int page_warnings;
static const char *last_page_warning;
#undef LOG_W
#define LOG_W(fmt, ...) do { last_page_warning = (fmt); page_warnings++; } while (0)
#define RT_USING_FINSH
#include "page.c"
#undef RT_USING_FINSH
#undef LOG_W
#include "heap.c"

/* aligned allocation functions from kservice.c */

static rt_thread_t current;
rt_thread_t rt_thread_self(void) { return current; }

static unsigned char pool[1024 * 1024] __attribute__((aligned(4096)));

static void *detach_heap(void *arg)
{
    char name[RT_NAME_MAX + 1];
    struct rt_memory_stats stats;
    assert(rt_memheap_get_stats_at(0, name, &stats) == -RT_ETIMEOUT);
    assert(strlen(name) == RT_NAME_MAX);
    assert(rt_memheap_detach(arg) == RT_EOK);
    return NULL;
}

static void test_snapshot_lifetime(void)
{
    struct rt_memheap heap, *locked;
    struct rt_memory_stats stats;
    char name[RT_NAME_MAX + 1];
    pthread_t worker;
    assert(rt_memheap_init(&heap, "test", pool, sizeof(pool)) == RT_EOK);
    memset(heap.parent.name, 'h', RT_NAME_MAX);
    assert(rt_memheap_get_stats_at(0, name, &stats) == RT_EOK);
    assert(strlen(name) == RT_NAME_MAX && stats.total == sizeof(pool));
    assert(rt_memheap_try_take_at(0, name, &locked) == RT_EOK && locked == &heap);
    watched = &heap.lock;
    assert(!pthread_barrier_init(&detach_started, NULL, 2));
    assert(!pthread_create(&worker, NULL, detach_heap, &heap));
    pthread_barrier_wait(&detach_started);
    assert(rt_sem_release(&locked->lock) == RT_EOK);
    assert(!pthread_join(worker, NULL));
    assert(!pthread_barrier_destroy(&detach_started));
    watched = NULL;
    assert(rt_memheap_get_stats_at(0, name, &stats) == -RT_EEMPTY);
}

static void test_pins(void)
{
    struct rt_memheap heap;
    struct heap_report r = {0};
    char *snapshot[] = {"list_heap", "-s"};
    assert(rt_memheap_init(&heap, "test", pool, sizeof(pool)) == RT_EOK);
    void *a = rt_memheap_alloc(&heap, 4096);
    void *b = rt_memheap_alloc(&heap, 64);
    void *c = rt_memheap_alloc(&heap, 64);
    assert(a && b && c);
    rt_memheap_free(a);
    collect_heap(&heap, &r, 'p', 0);
    assert(r.regions == 1 && r.matched == 2 && r.matched_bytes == 128);
    assert(r.rows[0].address == (uintptr_t)b && r.rows[1].address == (uintptr_t)c);
#ifdef RT_USING_MEMHEAP_TRACE
    assert(list_heap(2, snapshot) == 0);
    void *d = rt_memheap_alloc(&heap, 4096);
    assert(d == a);
    memset(&r, 0, sizeof(r));
    collect_heap(&heap, &r, 'd', 0);
    assert(r.matched == 1 && r.rows[0].address == (uintptr_t)d);
    assert(r.rows[0].trace.caller && !strcmp(r.rows[0].trace.thread, "boot"));
    rt_memheap_free(d);
    memset(&r, 0, sizeof(r));
    collect_heap(&heap, &r, 'd', 0);
    assert(!r.matched);
    struct rt_thread thread = {0};
    memset(thread.name, 't', RT_NAME_MAX);
    current = &thread;
    d = rt_memheap_alloc(&heap, 64);
    current = RT_NULL;
    assert(d);
    memset(&r, 0, sizeof(r));
    collect_heap(&heap, &r, 'd', 0);
    assert(r.matched == 1 && !memcmp(r.rows[0].trace.thread, thread.name, RT_NAME_MAX));
    assert(r.rows[0].trace.thread[RT_NAME_MAX] == '\0');
    rt_memheap_free(d);
#else
    assert(list_heap(2, snapshot) == -RT_ENOSYS);
#endif
    rt_memheap_free(b);
    rt_memheap_free(c);
    assert(rt_memheap_detach(&heap) == RT_EOK);
}

static struct rt_memheap *owner(void *ptr)
{
    return ((struct rt_memheap_item *)((char *)ptr - RT_MEMHEAP_SIZE))->pool_ptr;
}

static unsigned char system_pool[8 * 1024 * 1024] __attribute__((aligned(4096)));

static void test_alignment(void)
{
    assert(!rt_malloc_align(SIZE_MAX, 8));
    assert(!rt_malloc_align(SIZE_MAX - 63, 64));
    assert(!rt_malloc_align(32, SIZE_MAX));
    assert(!rt_malloc_align(32, 0));
    assert(!rt_malloc_align(32, 24));
    for (size_t align = 1; align <= 4096; align *= 2) {
        unsigned char *p = rt_malloc_align(67, align);
        assert(p && !((uintptr_t)p % align));
        memset(p, 42, 67);
        rt_free_align(p);
    }
}

static void *try_fallback(void *unused)
{
    return rt_malloc(1024);
}

static void test_fallback(void)
{
    enum { EXTRA_SIZE = sizeof(pool) / 2, BUSY_SIZE = 8192, SMALL_SIZE = 512 };
    _Static_assert(EXTRA_SIZE + BUSY_SIZE + SMALL_SIZE <= sizeof(pool),
                   "fallback test heaps must not overlap");
    pthread_t worker;
    void *result;
    struct rt_memheap extra, small, busy;
    void *all = rt_malloc(_heap.available_size);
    assert(all && !_heap.available_size);
    assert(rt_memheap_init(&extra, "extra", pool, EXTRA_SIZE) == RT_EOK);
    assert(rt_sem_take(&extra.lock, 0) == RT_EOK);
    assert(!pthread_create(&worker, NULL, try_fallback, NULL));
    assert(!pthread_join(worker, &result) && !result);
    assert(rt_sem_release(&extra.lock) == RT_EOK);

    /* Visit busy -> small -> extra. Removing small must not skip extra. */
    assert(rt_memheap_init(&small, "small", pool + sizeof(pool) - SMALL_SIZE, SMALL_SIZE) == RT_EOK);
    assert(rt_memheap_init(&busy, "busy", pool + EXTRA_SIZE, BUSY_SIZE) == RT_EOK);
    detach_on_release = &small;
    assert(rt_sem_take(&busy.lock, 0) == RT_EOK);
    assert(!pthread_create(&worker, NULL, try_fallback, NULL));
    assert(!pthread_join(worker, &result) && result && owner(result) == &extra);
    assert(rt_sem_release(&busy.lock) == RT_EOK);
    rt_free(result);
    assert(!detach_on_release);
    assert(rt_memheap_detach(&busy) == RT_EOK);

    unsigned char *p = rt_malloc(1024);
    assert(p && owner(p) == &extra);
    p[1023] = 42;
    void *barrier = rt_memheap_alloc(&extra, 1024);
    assert(barrier && rt_memheap_detach(&extra) == -RT_EBUSY);
    unsigned char *moved = rt_realloc(p, 4096);
    assert(moved && moved != p && moved[1023] == 42);
    assert(rt_memheap_detach(&extra) == -RT_EBUSY);
    rt_free(moved);
    rt_memheap_free(barrier);
    assert(rt_memheap_detach(&extra) == RT_EOK);
    assert(!rt_malloc(1024));
    rt_free(all);
}

#ifdef RT_USING_MODULE
#include <dlmodule.h>
#define dlclose test_dlclose
#include "dlclose.c"
#undef dlclose

/* Only static heaps and their embedded semaphores are in this module. */
struct rt_module_symtab { void *addr; const char *name; };
#define dlmodule_destroy_subthread(...) assert(0)
#define rt_sem_delete(...) assert(0)
#define rt_mutex_delete(...) assert(0)
#define rt_timer_delete(...) assert(0)
/* dlmodule_destroy from dlmodule.c */

static struct rt_dlmodule *active_module;
struct rt_dlmodule *dlmodule_self(void) { return active_module; }
static int cleanup_count;
static void count_cleanup(struct rt_dlmodule *module) { cleanup_count++; }

static void test_module_detach(void)
{
    struct rt_memheap first, second;
    rt_size_t initial = _heap.available_size;
    struct rt_dlmodule *module = rt_calloc(1, sizeof(*module));
    assert(module);
    rt_list_init(&module->parent.list);
    rt_list_init(&module->object_list);
    module->cleanup_func = count_cleanup;
    module->nref = 2;
    module->mem_space = rt_malloc(8192);
    assert(module->mem_space);
    active_module = module;
    assert(rt_memheap_init(&first, "first", module->mem_space, 4096) == RT_EOK);
    assert(rt_memheap_init(&second, "second", (char *)module->mem_space + 4096, 4096) == RT_EOK);
    active_module = NULL;
    assert(rt_list_len(&module->object_list) == 4);
    assert(test_dlclose(module) == RT_TRUE && module->nref == 1 && !cleanup_count);

    /* Private heaps aren't fallback candidates. Inject a loan to exercise
       failure after the other heap and its semaphore have been removed. */
    void *loan = memheap_alloc(&first, 64, 0, RT_MEMHEAP_FALLBACK);
    assert(loan && test_dlclose(module) == RT_FALSE);
    assert(cleanup_count == 1 && module->nref == 1);
    assert(rt_list_len(&module->object_list) == 2 && !second.parent.type);
    rt_free(loan);
    assert(test_dlclose(module) == RT_TRUE);
    assert(cleanup_count == 1 && _heap.available_size == initial);
    assert(!first.parent.type && !first.lock.parent.parent.type);
}
#endif

#ifdef RT_USING_MEMHEAP_SMALL_POOLS
static void test_pools(void)
{
    void *held[512];
    void *stacks[63];
    size_t before = _heap.available_size;
    assert(!rt_malloc(SIZE_MAX));
    assert(!rt_calloc(SIZE_MAX / 2 + 1, 2));
    unsigned char *p = rt_calloc(8, 8);
    assert(p && owner(p) == &_heap64 && !p[63]);
    p[63] = 42;
    p = rt_realloc(p, 65);
    assert(p && owner(p) == &_heap256 && p[63] == 42);
    assert(!rt_realloc(p, SIZE_MAX) && p[63] == 42 && _heap.available_size == before);
    p = rt_realloc(p, 257);
    assert(p && owner(p) == &_heap && p[63] == 42);
    assert(!rt_realloc(p, sizeof(system_pool)) && p[63] == 42);
    rt_free(p);

    /* Replay the 126-pin case from test_futex_stack_lifecycle.py. */
    for (int i = 0; i < 63; i++) {
        stacks[i] = rt_malloc(131072);
        held[i] = rt_malloc(64);
        assert(stacks[i] && held[i] && owner(held[i]) == &_heap64);
    }
    for (int i = 0; i < 63; i++) {
        rt_free(stacks[i]);
        held[63 + i] = rt_malloc(64);
        assert(held[63 + i] && owner(held[63 + i]) == &_heap64);
    }
    assert(_heap.available_size == before);
    for (int i = 0; i < 63; i++) {
        stacks[i] = rt_malloc(131072);
        assert(stacks[i]);
    }
    for (int i = 0; i < 63; i++) rt_free(stacks[i]);
    int count = 126;
    do {
        assert(count < 512);
        held[count] = rt_malloc(64);
        assert(held[count]);
        count++;
    } while (owner(held[count - 1]) == &_heap64);
    assert(owner(held[count - 1]) == &_heap);
    assert(!_heap64.available_size);
    void *slot = held[2];
    rt_free(slot);
    assert(_heap64.available_size == 64);
    held[2] = rt_malloc(64);
    assert(held[2] == slot && !_heap64.available_size);
    struct heap_report r = {0};
    collect_heap(&_heap64, &r, 'a', 1);
    assert(r.shown == HEAP_ROWS && r.rows[0].address == (uintptr_t)held[1]);
    while (count) rt_free(held[--count]);
    assert(_heap.available_size == before);
    assert(_heap64.available_size == _heap64.pool_size - 2 * RT_MEMHEAP_SIZE);
    assert(_heap256.available_size == _heap256.pool_size - 2 * RT_MEMHEAP_SIZE);
}
#endif

static void test_heap(void)
{
    struct rt_memheap heap;
    struct rt_memory_stats s;
    assert(rt_memheap_init(&heap, "large", pool, (rt_size_t)RT_UINT32_MAX + 1) == -RT_EINVAL);
    assert(rt_memheap_init(&heap, "tiny", pool, 2 * RT_MEMHEAP_SIZE) == -RT_EINVAL);
    assert(rt_memheap_init(&heap, "test", pool, sizeof(pool)) == RT_EOK);
    size_t initial = heap.available_size;
    for (size_t tail = 0; tail <= RT_MEMHEAP_SIZE + RT_MEMHEAP_MINIALLOC; tail += RT_ALIGN_SIZE) {
        unsigned char *p = rt_memheap_alloc(&heap, 64);
        assert(p);
        p[63] = 42;
        assert(rt_memheap_realloc(&heap, p, initial - tail) == p && p[63] == 42);
        assert(rt_memheap_get_stats(&heap, &s) == RT_EOK);
        size_t remaining = tail == RT_MEMHEAP_SIZE + RT_MEMHEAP_MINIALLOC ? RT_MEMHEAP_MINIALLOC : 0;
        assert(s.largest == remaining && s.free_blocks == !!remaining);
        assert(s.used == s.total - remaining && s.peak == s.total);
        rt_memheap_free(p);
        assert(heap.available_size == initial);
    }
    assert(!rt_memheap_alloc(&heap, SIZE_MAX));
    unsigned char *whole = rt_memheap_alloc(&heap, initial);
    assert(whole && !heap.available_size);
    whole[initial - 1] = 42;
    assert(!rt_memheap_realloc(&heap, whole, SIZE_MAX) && whole[initial - 1] == 42);
    rt_memheap_free(whole);
    void *a = rt_memheap_alloc(&heap, 4096);
    void *b = rt_memheap_alloc(&heap, 4096);
    assert(a && b);
    rt_memheap_free(a);
    assert(rt_memheap_get_stats(&heap, &s) == RT_EOK);
    assert(s.total == sizeof(pool) && s.used == s.total - heap.available_size);
    assert(s.free_blocks == 2 && s.largest == heap.available_size - 4096);
    assert(s.peak > s.used);
    rt_memheap_free(b);
    assert(rt_memheap_get_stats(&heap, &s) == RT_EOK);
    assert(s.free_blocks == 1 && s.largest == initial);
    assert(rt_memheap_detach(&heap) == RT_EOK);
}

static void test_page_refs(void)
{
    assert(rt_page_bits(0) == 0 && rt_page_bits(ARCH_PAGE_SIZE) == 0);
    assert(rt_page_bits(ARCH_PAGE_SIZE + 1) == 1);
    /* The descriptor array takes two pages in either region. One pool
       therefore starts on an odd page, the other on an even page. */
    for (int i = 0; i < 2; i++) {
        rt_page_init((rt_region_t){(size_t)pool + i * ARCH_PAGE_SIZE, (size_t)pool + sizeof(pool)});
        assert(!rt_pages_alloc(ARCH_PAGE_LIST_SIZE));
        page_warnings = 0;
        rt_page_ref_inc(pool, 0);
        assert(!rt_page_ref_get(pool, 0));
        assert(page_warnings == 2 && strstr(last_page_warning, "Invalid page address"));
        rt_page_ref_inc(page_addr, ARCH_PAGE_LIST_SIZE);
        assert(!rt_page_ref_get(page_addr, ARCH_PAGE_LIST_SIZE));
        assert(page_warnings == 4 && strstr(last_page_warning, "Page order out of range"));
        if ((size_t)page_addr & ARCH_PAGE_SIZE) {
            /* The order-1 head would precede the start of this pool. */
            rt_page_ref_inc(page_addr, 1);
            assert(!rt_page_ref_get(page_addr, 1) && page_warnings == 6);
            assert(strstr(last_page_warning, "Invalid page address"));
        }
        page_warnings = 0;
        for (unsigned int order = 0; order <= 5; order++) {
            char *p = rt_pages_alloc(order);
            size_t bytes = ARCH_PAGE_SIZE << order;
            assert(p && rt_page_ref_get(p, order) == 1);
            rt_page_ref_inc(p + bytes - 1, order);
            assert(rt_page_ref_get(p, order) == 2);
            assert(!rt_pages_free(p, order));
            struct rt_memory_stats stats;
            rt_page_get_stats(&stats);
            assert(stats.used == bytes && rt_page_ref_get(p, order) == 1);
            assert(rt_pages_free(p, order));
            rt_page_get_stats(&stats);
            assert(!stats.used);
        }
        assert(!page_warnings);
    }
}

static void test_pages(void)
{
    void *held[sizeof(pool) / ARCH_PAGE_SIZE];
    char *args[] = {"list_page", "-a"};
    struct rt_memory_stats initial, s;
    rt_page_init((rt_region_t){(size_t)pool, (size_t)pool + sizeof(pool)});
    rt_page_get_stats(&initial);
    size_t n = initial.total / ARCH_PAGE_SIZE;
    assert(n > 2 * PAGE_ADDR_LIMIT && n <= sizeof(held) / sizeof(*held));
    for (size_t i = 0; i < n; i++) {
        held[i] = rt_pages_alloc(0);
        assert(held[i]);
    }
    rt_page_get_stats(&s);
    assert(s.used == s.total && !s.free_blocks && !s.largest);
    assert(list_page(1, args) == 0);

    /* Release just the even physical pages so no two buddies can merge. */
    size_t released = 0;
    for (size_t i = 0; i < n; i++) {
        if (((size_t)held[i] & ARCH_PAGE_SIZE) == 0) {
            assert(rt_pages_free(held[i], 0));
            held[i] = NULL;
            released++;
        }
    }
    rt_page_get_stats(&s);
    assert(s.free_blocks == released && s.largest == ARCH_PAGE_SIZE);
    assert(s.total - s.used == released * ARCH_PAGE_SIZE);
    assert(list_page(2, args) == 0);
    for (size_t i = 0; i < n; i++)
        if (held[i]) assert(rt_pages_free(held[i], 0));
    rt_page_get_stats(&s);
    assert(!s.used && s.peak == initial.total);
    assert(s.largest == initial.largest && s.free_blocks == initial.free_blocks);
}

int main(void)
{
    test_heap();
    test_snapshot_lifetime();
    test_pins();
    test_page_refs();
    test_pages();
    rt_system_heap_init(system_pool, system_pool + sizeof(system_pool));
    test_alignment();
    test_fallback();
#ifdef RT_USING_MODULE
    test_module_detach();
#endif
#ifdef RT_USING_MEMHEAP_SMALL_POOLS
    test_pools();
#endif
    puts("PASS: heap and buddy memory snapshots");
}
"""


def memory_test_source() -> str:
    service = (DEFAULT_RTT / "src/kservice.c").read_text()
    start = service.index("void *rt_malloc_align(")
    end = service.index("RTM_EXPORT(rt_free_align);", start)
    source = TEST_C.replace("/* aligned allocation functions from kservice.c */", service[start:end])
    module = (DEFAULT_RTT / "components/libc/libdl/dlmodule.c").read_text()
    start = module.index("rt_err_t dlmodule_destroy(")
    end = module.index("struct rt_dlmodule *dlmodule_self(", start)
    return source.replace("/* dlmodule_destroy from dlmodule.c */", module[start:end])


def main() -> None:
    with tempfile.TemporaryDirectory(prefix="k230-memory-stats-") as tmp:
        build = Path(tmp)
        write_common_headers(build, DEFAULT_RTT)
        exe = build / "stats"
        compile_cmd = [
            os.environ.get("CC", "cc"), "-std=gnu11", "-O1", "-g", "-pthread",
            "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
            "-ffunction-sections", "-Wl,--gc-sections", "-DTEST_USE_REAL_MEMHEAP",
            "-I", tmp, "-I", str(DEFAULT_RTT / "include"), "-I", str(DEFAULT_RTT / "src"),
            "-I", str(DEFAULT_RTT / "components/lwp"), "-I", str(DEFAULT_RTT / "components/finsh"),
            "-I", str(DEFAULT_RTT / "components/libc/libdl"),
            str(build / "env.c"), "-x", "c", "-", "-o", str(exe),
        ]
        trace = ["-DRT_USING_MEMHEAP_TRACE"]
        pools = ["-DRT_USING_MEMHEAP_SMALL_POOLS", "-DRT_MEMHEAP_POOL64_KB=32",
                 "-DRT_MEMHEAP_POOL256_KB=32"]
        for flags in ([], trace, pools, trace + pools, ["-DRT_USING_MODULE"]):
            subprocess.run(compile_cmd + flags, input=memory_test_source(), text=True, check=True)
            subprocess.run([str(exe)], check=True, timeout=10)


if __name__ == "__main__":
    main()
