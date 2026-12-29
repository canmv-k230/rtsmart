/*
 * Copyright (c) 2006-2018, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* A cache for the file systems: pieces of the medium, kept in lines of one size.
 *
 * File systems look for a name from the start of the directory, and for a
 * cluster from the start of the chain, and big files are read from end to end.
 * When that is larger than the cache, evicting the least recently used line
 * drops each one just before it is needed again. So most lines are kept for
 * pieces that proved to be used again soon (LIRS replacement): hot lines stay,
 * everything else passes through the other quarter of the cache. A line gets hot
 * when it is used twice within the time since the last use of all hot lines, and
 * takes the place of the one that was not used for longest. To see that, the
 * last use of lines that have been evicted is remembered. A hot line that was not
 * used for very long gives way to any other: the files it is from may be closed,
 * and those in use too large for that memory.
 *
 * It only holds the data. Reading, writing back and dropping what has changed on
 * the medium is up to the file system. Each mounted volume has a cache of its own,
 * under the lock of the volume. */

#ifndef __DFS_CACHE_H__
#define __DFS_CACHE_H__

#include <rtthread.h>

#ifdef __cplusplus
extern "C" {
#endif

struct dfs_cache_line
{
    rt_uint8_t *data;       /* line_size bytes, allocated on first use */
    rt_uint32_t key;        /* Where it is from, for example the first sector */
    rt_bool_t hot;          /* Kept, see above */
    rt_uint64_t used;       /* Time of the last use, 0: the line is empty, 1: only read ahead */
    rt_uint64_t queued;     /* Time it was filled or stopped being hot, the oldest is evicted */
};

struct dfs_cache_ghost
{
    rt_uint32_t key;
    rt_uint64_t used;       /* Time of the last use, 0: empty */
};

struct dfs_cache
{
    rt_size_t line_size;
    rt_uint32_t lines;
    rt_uint32_t ready;              /* Lines that have memory */
    rt_uint32_t usable;             /* All lines, or the ready ones if there was no memory for more */
    rt_uint32_t hot;                /* Number of hot lines */
    rt_uint32_t last;               /* Line found last */
    rt_uint32_t ghost_next;         /* Ghost to be overwritten next */
    rt_uint64_t now;                /* Clock for used and queued */
    rt_uint64_t retry;              /* Time to ask for memory again after there was none */
    struct dfs_cache_line *current; /* Line used last */
    struct dfs_cache_ghost *ghost;  /* Evicted lines */
    struct dfs_cache_line line[];
};

/* RT_NULL without memory for it, or if line_size is 0 or there are more than
 * DFS_CACHE_LINES_MAX lines. At least 4 lines. */
#define DFS_CACHE_LINES_MAX 65536
struct dfs_cache *dfs_cache_create(rt_size_t line_size, rt_uint32_t lines);
void dfs_cache_delete(struct dfs_cache *cache);

/* The line filled for @key, or RT_NULL. Does not count as a use. */
struct dfs_cache_line *dfs_cache_find(struct dfs_cache *cache, rt_uint32_t key);
/* Data of the line is needed. Several times in a row are one use. */
void dfs_cache_use(struct dfs_cache *cache, struct dfs_cache_line *line);

/* The line to be filled next: an empty one, or the one to evict, which still has
 * its data. Not @keep. RT_NULL if there is none. For data that is only read ahead,
 * @keep_after is the time that began (else 0): it takes the place of no hot line,
 * and of none queued after that time. */
struct dfs_cache_line *dfs_cache_victim(struct dfs_cache *cache, struct dfs_cache_line *keep,
                                        rt_uint64_t keep_after);
/* Makes the line empty. Its data can be overwritten then. */
void dfs_cache_evict(struct dfs_cache *cache, struct dfs_cache_line *line);
/* The empty line has the data of @key now. */
void dfs_cache_fill(struct dfs_cache *cache, struct dfs_cache_line *line, rt_uint32_t key);

/* Forgets the lines with keys from @key on, @count of them. */
void dfs_cache_drop(struct dfs_cache *cache, rt_uint32_t key, rt_uint32_t count);

#ifdef __cplusplus
}
#endif

#endif
