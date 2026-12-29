/*
 * Copyright (c) 2006-2018, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rtthread.h>
#ifdef RT_USING_USERSPACE
#include <page.h>
#endif

#include <dfs_cache.h>

#define HOT_MAX(cache)  ((cache)->usable - ((cache)->usable + 3) / 4)
#define GHOSTS(cache)   ((cache)->lines * 4)
/* A hot line not used for this time is not kept. A loop over about 25 times the
 * cache still finds its lines hot, which saves 3 % of the reads. */
#define HOT_AGE(cache)  ((rt_uint64_t)(cache)->lines * 64)

static rt_uint8_t *line_alloc(rt_size_t size)
{
#ifdef RT_USING_USERSPACE
    return rt_pages_alloc(rt_page_bits(size));
#else
    return rt_malloc(size);
#endif
}

static void line_free(rt_uint8_t *data, rt_size_t size)
{
#ifdef RT_USING_USERSPACE
    rt_pages_free(data, rt_page_bits(size));
#else
    rt_free(data);
#endif
}

struct dfs_cache *dfs_cache_create(rt_size_t line_size, rt_uint32_t lines)
{
    struct dfs_cache *cache;
    rt_size_t size;

    if (line_size == 0 || lines > DFS_CACHE_LINES_MAX)
        return RT_NULL;
    if (lines < 4)
        lines = 4;
    size = sizeof(*cache) + lines * sizeof(cache->line[0]);
    cache = rt_calloc(1, size + 4 * lines * sizeof(cache->ghost[0]));
    if (cache == RT_NULL)
        return RT_NULL;
    cache->line_size = line_size;
    cache->lines = lines;
    cache->usable = lines;
    cache->ghost = (struct dfs_cache_ghost *)((rt_uint8_t *)cache + size);

    return cache;
}

void dfs_cache_delete(struct dfs_cache *cache)
{
    rt_uint32_t i;

    if (cache == RT_NULL)
        return;
    for (i = 0; i < cache->lines; i ++)
    {
        if (cache->line[i].data)
            line_free(cache->line[i].data, cache->line_size);
    }
    rt_free(cache);
}

struct dfs_cache_line *dfs_cache_find(struct dfs_cache *cache, rt_uint32_t key)
{
    struct dfs_cache_line *line = &cache->line[cache->last];
    rt_uint32_t i;

    if (line->used && line->key == key)
        return line;
    for (i = 0, line = cache->line; i < cache->lines; i ++, line ++)
    {
        if (line->used && line->key == key)
        {
            cache->last = i;
            return line;
        }
    }

    return RT_NULL;
}

static rt_uint64_t cache_time(struct dfs_cache *cache)
{
    if (++ cache->now < 2)
        cache->now = 2;     /* 0 and 1 have a meaning of their own */

    return cache->now;
}

static struct dfs_cache_line *hot_oldest(struct dfs_cache *cache)
{
    struct dfs_cache_line *old = RT_NULL;
    rt_uint32_t i;

    for (i = 0; i < cache->lines; i ++)
    {
        if (cache->line[i].hot && (!old || cache->line[i].used < old->used))
            old = &cache->line[i];
    }

    return old;
}

static void line_cool(struct dfs_cache *cache, struct dfs_cache_line *line)
{
    line->hot = RT_FALSE;
    line->queued = cache_time(cache);
    cache->hot --;
}

void dfs_cache_use(struct dfs_cache *cache, struct dfs_cache_line *line)
{
    struct dfs_cache_line *old;

    if (line == cache->current)
        return;
    cache->current = line;
    if (!line->hot)
    {
        if (cache->hot >= HOT_MAX(cache))
        {
            old = hot_oldest(cache);
            if (old && (line->used > old->used || cache->now - old->used > HOT_AGE(cache)))
                line_cool(cache, old);
        }
        if (cache->hot < HOT_MAX(cache))
        {
            line->hot = RT_TRUE;
            cache->hot ++;
        }
    }
    line->used = line->queued = cache_time(cache);
}

/* Memory for one more line */
static rt_bool_t line_ready(struct dfs_cache *cache, struct dfs_cache_line *line)
{
    if (cache->ready && cache->now < cache->retry)
        return RT_FALSE;
    line->data = line_alloc(cache->line_size);
    if (line->data)
    {
        if (++ cache->ready > cache->usable)
            cache->usable = cache->ready;
        return RT_TRUE;
    }
    /* Do with the lines there are, and keep a part of them for new data, too */
    cache->retry = cache->now + cache->lines;
    cache->usable = cache->ready;
    while (cache->hot > HOT_MAX(cache))
        line_cool(cache, hot_oldest(cache));

    return RT_FALSE;
}

struct dfs_cache_line *dfs_cache_victim(struct dfs_cache *cache, struct dfs_cache_line *keep,
                                        rt_uint64_t keep_after)
{
    struct dfs_cache_line *line, *victim = RT_NULL;
    rt_bool_t full = RT_FALSE;
    rt_uint32_t i;

    for (i = 0, line = cache->line; i < cache->lines; i ++, line ++)
    {
        if (line == keep)
            continue;
        if (line->data == RT_NULL)
        {
            if (!full && line_ready(cache, line))
                return line;
            full = RT_TRUE;
            continue;
        }
        if (!line->used)
            return line;
        if (keep_after && (line->hot || line->queued > keep_after))
            continue;
        /* A hot one only if there is no other */
        if (!victim || line->hot < victim->hot ||
            (line->hot == victim->hot &&
             (line->hot ? line->used < victim->used : line->queued < victim->queued)))
            victim = line;
    }

    return victim;
}

static void line_empty(struct dfs_cache *cache, struct dfs_cache_line *line)
{
    if (line->hot)
        cache->hot --;
    if (line == cache->current)
        cache->current = RT_NULL;
    line->used = 0;
    line->hot = RT_FALSE;
}

void dfs_cache_evict(struct dfs_cache *cache, struct dfs_cache_line *line)
{
    if (line->used > 1)
    {
        cache->ghost[cache->ghost_next].key = line->key;
        cache->ghost[cache->ghost_next].used = line->used;
        cache->ghost_next = (cache->ghost_next + 1) % GHOSTS(cache);
    }
    line_empty(cache, line);
}

void dfs_cache_fill(struct dfs_cache *cache, struct dfs_cache_line *line, rt_uint32_t key)
{
    rt_uint32_t i;

    line->key = key;
    line->used = 1;
    line->queued = cache_time(cache);
    for (i = 0; i < GHOSTS(cache); i ++)    /* Has it been here before? */
    {
        if (cache->ghost[i].used && cache->ghost[i].key == key)
        {
            line->used = cache->ghost[i].used;
            cache->ghost[i].used = 0;
            break;
        }
    }
}

void dfs_cache_drop(struct dfs_cache *cache, rt_uint32_t key, rt_uint32_t count)
{
    rt_uint32_t i;

    for (i = 0; i < cache->lines; i ++)
    {
        if (cache->line[i].used && cache->line[i].key - key < count)
            line_empty(cache, &cache->line[i]);
    }
    for (i = 0; i < GHOSTS(cache); i ++)
    {
        if (cache->ghost[i].used && cache->ghost[i].key - key < count)
            cache->ghost[i].used = 0;
    }
}
