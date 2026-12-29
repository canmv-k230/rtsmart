#!/usr/bin/env python3
"""Check the cache of the file systems (dfs/src/dfs_cache.c).

Compiles the production file unmodified against a small RT-Thread stub whose
page allocator can run out of memory, and checks

- that a line holds the data of its key until it is evicted or dropped, and
  that the counters agree with the lines, over random operations with and
  without memory;
- that loops up to four times larger than the cache keep hitting;
- that hot lines nobody uses any more make room for others;
- that a scan does not evict what is used often, also with memory for half of
  the lines only, that the lines come back when there is memory again, and that
  a failed allocation is not repeated at every miss;
- that data which is only read ahead never takes the place of a hot line;
- that the line to be kept is not returned, not even while it is empty;
- that sizes which cannot work are refused.
Run with python3 -B kernel/bsp/maix3/testcase/host/test_dfs_cache.py.
"""
from pathlib import Path
import os
import subprocess
import sys
import tempfile

BSP = Path(__file__).resolve().parents[2]
DFS = Path(os.environ.get("DFS_DIR", BSP.parents[1] / "rt-thread/components/dfs"))

RTTHREAD = r"""
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
typedef uint8_t rt_uint8_t;
typedef uint32_t rt_uint32_t;
typedef uint64_t rt_uint64_t;
typedef size_t rt_size_t;
typedef int rt_bool_t;
#define RT_NULL 0
#define RT_TRUE 1
#define RT_FALSE 0
#define RT_USING_USERSPACE
#define rt_calloc calloc
#define rt_free free
"""

PAGE = r"""
#pragma once
#include <rtthread.h>
rt_uint32_t rt_page_bits(rt_size_t size);
void *rt_pages_alloc(rt_uint32_t bits);
void rt_pages_free(void *data, rt_uint32_t bits);
"""

TEST = r"""
#include <stdio.h>
#include <string.h>
#include <page.h>
#include <dfs_cache.h>

#define CHECK(x) do { if (!(x)) { printf("line %d: %s\n", __LINE__, #x); bad++; } } while (0)

static int bad, live, limit = 1 << 30, asked;

rt_uint32_t rt_page_bits(rt_size_t size)
{
    rt_uint32_t bits = 0;

    while ((4096u << bits) < size)
        bits++;
    return bits;
}

void *rt_pages_alloc(rt_uint32_t bits)
{
    asked++;
    if (live >= limit)
        return 0;
    live++;
    return malloc(4096u << bits);
}

void rt_pages_free(void *data, rt_uint32_t bits)
{
    live--;
    free(data);
}

/* As a file system does it. Returns 1 for a hit */
static int get(struct dfs_cache *c, rt_uint32_t key)
{
    struct dfs_cache_line *l = dfs_cache_find(c, key);
    int hit = l != 0;

    if (!l)
    {
        l = dfs_cache_victim(c, 0, 0);
        if (!l)
            return -1;
        dfs_cache_evict(c, l);
        memcpy(l->data, &key, sizeof(key));
        dfs_cache_fill(c, l, key);
    }
    if (memcmp(l->data, &key, sizeof(key)))
    {
        printf("key %u has other data\n", key);
        bad++;
    }
    dfs_cache_use(c, l);
    return hit;
}

static void check(struct dfs_cache *c, int line)
{
    rt_uint32_t i, k, hot = 0, ready = 0;

    for (i = 0; i < c->lines; i++)
    {
        hot += c->line[i].hot;
        ready += c->line[i].data != 0;
        if (c->line[i].hot && !c->line[i].used)
        {
            printf("line %d: an empty line is hot\n", line);
            bad++;
        }
        for (k = 0; k < i; k++)
        {
            if (c->line[i].used && c->line[k].used && c->line[i].key == c->line[k].key)
            {
                printf("line %d: key %u twice\n", line, c->line[i].key);
                bad++;
            }
        }
    }
    if (hot != c->hot || (int)ready != live)
    {
        printf("line %d: hot %u of %u, ready %u of %d\n", line, c->hot, hot, ready, live);
        bad++;
    }
}

static unsigned rnd(void)
{
    static uint64_t x = 88172645463325252ull;

    x ^= x << 13;
    x ^= x >> 7;
    x ^= x << 17;
    return x >> 11;
}

static double loop(rt_uint32_t lines, rt_uint32_t n, int rounds)
{
    struct dfs_cache *c = dfs_cache_create(4096, lines);
    int hits = 0;

    for (int r = 0; r < rounds; r++)
        for (rt_uint32_t k = 0; k < n; k++)
            hits += get(c, k * 8) == 1 && r > 1;
    check(c, __LINE__);
    dfs_cache_delete(c);
    return (double)hits / n / (rounds - 2);
}

static void random_ops(rt_uint32_t lines)
{
    struct dfs_cache *c = dfs_cache_create(4096, lines);
    struct dfs_cache_line *l, *keep;

    for (int n = 0; n < 60000; n++)
    {
        rt_uint32_t key = rnd() % (rnd() % 2 ? lines : lines * 6) * 8;

        if (n % 500 == 0)
            limit = rnd() % 3 ? 1 << 30 : (int)(rnd() % (lines + 1));
        switch (rnd() % 16)
        {
        case 0:
            dfs_cache_drop(c, key, 8 * (rnd() % 5));
            break;
        case 1:                                 /* Reads some more ahead */
            if (get(c, key) < 0)
                break;
            keep = dfs_cache_find(c, key);
            rt_uint64_t start = c->now;
            for (rt_uint32_t k = key + 8; k < key + 48 && !dfs_cache_find(c, k); k += 8)
            {
                l = dfs_cache_victim(c, keep, start);
                if (!l)
                    break;
                CHECK(l != keep && !l->hot && !(l->used && l->queued > start));
                dfs_cache_evict(c, l);
                memcpy(l->data, &k, sizeof(k));
                dfs_cache_fill(c, l, k);
            }
            CHECK(dfs_cache_find(c, key) == keep);
            break;
        default:
            get(c, key);
        }
        if (n % 64 == 0)
            check(c, __LINE__);
    }
    limit = 1 << 30;
    dfs_cache_delete(c);
    CHECK(live == 0);
}

int main(void)
{
    struct dfs_cache *c;
    struct dfs_cache_line *l, *m;
    int hits, i, r;

    /* Sizes */
    CHECK(dfs_cache_create(0, 16) == 0);
    CHECK(dfs_cache_create(4096, 0xffffffffu) == 0);
    CHECK(dfs_cache_create(4096, 0x40000001u) == 0);
    c = dfs_cache_create(512, 0);
    CHECK(c && c->lines == 4);
    dfs_cache_delete(c);
    dfs_cache_delete(0);

    /* The kept line, empty */
    c = dfs_cache_create(4096, 4);
    l = dfs_cache_victim(c, 0, 0);
    m = dfs_cache_victim(c, l, 0);
    CHECK(l && m && l != m);
    limit = live;                               /* and with no memory for another one */
    c->now += 1000;
    dfs_cache_fill(c, l, 8);
    dfs_cache_fill(c, m, 16);
    dfs_cache_evict(c, l);
    CHECK(dfs_cache_victim(c, l, 0) == m);
    dfs_cache_delete(c);
    limit = 1 << 30;

    /* Loops */
    for (i = 16; i <= 256; i *= 4)
    {
        double a = loop(i, i, 20), b = loop(i, i * 5 / 4, 20), d = loop(i, i * 4, 20);
        printf("%d lines: loop of the same size %.0f %%, 1.25 times %.0f %%, 4 times %.0f %% hits\n", i, a * 100, b * 100, d * 100);
        CHECK(a > .99 && b > .55 && d > .15);
    }

    /* 48 lines were used once, or often, then come loops over 300 others */
    for (i = 1; i <= 20; i += 19)
    {
        int left = 0;

        c = dfs_cache_create(4096, 64);
        for (r = 0; r < i; r++)
            for (rt_uint32_t k = 0; k < 48; k++)
                get(c, 100000 + k * 8);
        for (r = hits = 0; r < 40; r++)
            for (rt_uint32_t k = 0; k < 300; k++)
                hits += get(c, k * 8) == 1 && r >= 30;
        printf("after another use: %.0f %% hits\n", hits / 30.);
        CHECK(hits > 300);
        for (rt_uint32_t k = 0; k < 48; k++)
            left += dfs_cache_find(c, 100000 + k * 8) != 0;
        CHECK(left < 4);
        check(c, __LINE__);
        dfs_cache_delete(c);
    }

    /* Memory for 32 of 64 lines. 12 are used all the time while a scan goes on */
    c = dfs_cache_create(4096, 64);
    limit = 32;
    for (r = hits = 0; r < 200; r++)
    {
        for (rt_uint32_t k = 0; k < 12; k++)
            hits += get(c, 500000 + k * 8) == 1;
        for (rt_uint32_t k = 0; k < 40; k++)
            get(c, (r * 40 + k) * 8);
        if (r == 100)
            asked = 0;
    }
    printf("memory for half of the lines: %.0f %% hits, %d allocations tried for 4000 misses\n", hits / 24., asked);
    CHECK(hits > 12 * 195);
    CHECK(asked > 0 && asked < 400);
    check(c, __LINE__);
    CHECK(live == 32);
    limit = 1 << 30;
    for (r = 0; r < 400; r++)
        get(c, 900000 + r * 8);
    CHECK(live == 64);
    check(c, __LINE__);
    dfs_cache_delete(c);

    /* No memory at all, and then some */
    c = dfs_cache_create(4096, 16);
    limit = 0;
    CHECK(get(c, 8) < 0 && get(c, 8) < 0);
    limit = 1;
    CHECK(get(c, 8) == 0 && get(c, 8) == 1 && get(c, 16) == 0 && get(c, 16) == 1);
    check(c, __LINE__);
    dfs_cache_delete(c);
    limit = 1 << 30;

    /* Reading ahead as long as it gets lines */
    for (i = 0; i < 2; i++)
    {
        int hot = 0;

        c = dfs_cache_create(4096, 16);
        if (i)
            limit = 6;
        for (r = 0; r < 4; r++)
            for (rt_uint32_t k = 0; k < 40; k++)
                get(c, k * 8);
        for (rt_uint32_t k = 0; k < c->lines; k++)
            hot += c->line[k].hot;
        CHECK(hot > 0);
        l = 0;
        for (r = 0; r < c->lines; r++)
            if (c->line[r].used && !c->line[r].hot)
                l = &c->line[r];
        for (r = 0; r < 40 && (m = dfs_cache_victim(c, l, c->now + 1000)) != 0; r++)
        {
            CHECK(!m->hot && m != l);
            dfs_cache_evict(c, m);
            dfs_cache_fill(c, m, 700000 + r * 8);
        }
        CHECK(c->hot == hot);
        rt_uint64_t start = c->now;
        for (r = 0; r < 40 && (m = dfs_cache_victim(c, l, start)) != 0; r++)
        {
            dfs_cache_evict(c, m);
            dfs_cache_fill(c, m, 800000 + r * 8);
        }
        CHECK(r > 0 && r < 16 && c->hot == hot);
        dfs_cache_delete(c);
        limit = 1 << 30;
    }

    for (i = 0; i < 4; i++)
        random_ops(4 << i * 2);
    if (!bad)
        printf("OK\n");
    return bad != 0;
}
"""


def main():
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        (tmp / "rtthread.h").write_text(RTTHREAD)
        (tmp / "page.h").write_text(PAGE)
        (tmp / "test.c").write_text(TEST)
        cmd = [os.environ.get("CC", "cc"), "-std=gnu11", "-O1", "-g", "-Wall",
               "-fsanitize=address,undefined", "-fno-sanitize-recover=undefined",
               f"-I{tmp}", f"-I{DFS}/include", str(tmp / "test.c"),
               str(DFS / "src/dfs_cache.c"), "-o", str(tmp / "test")]
        subprocess.run(cmd, check=True)
        return subprocess.run([str(tmp / "test")], timeout=100).returncode


if __name__ == "__main__":
    sys.exit(main())
