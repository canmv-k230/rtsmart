/*
 * Copyright (c) 2006-2018, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Mapped files, on every file system that can read them.
 *
 * All mappings of a file share its pages: fnode->map holds those that something
 * maps, for as long as something does, and keeps the file open meanwhile. So
 * the file can be closed and deleted while it is mapped.
 *
 * A page is read when it is mapped, not when it is first used: there is no
 * loading from a page fault here, and the kernel takes user memory straight from
 * the page tables. A mapping of a whole file needs memory for all of it.
 *
 * read(), write() and ftruncate() keep the pages in step with the file. What a
 * program writes to a page reaches the file when the page is unmapped (also by
 * the end of the process), with msync() and with fsync(). Nothing tells which
 * pages a program wrote to, so each has the checksum of what the file held when
 * the page was read or written back. After a write() or ftruncate() of the page
 * that is something else, so it is written back whatever its checksum is.
 *
 * Unmapping cannot fail for a page that cannot be written: that is what the next
 * fsync() or msync(MS_SYNC) of the file returns, as on Linux.
 *
 * The pages past the end of a file that got shorter stay, as zeros. A program
 * that uses them gets no signal.
 */

#include <rtthread.h>

#ifdef RT_USING_USERSPACE

#include <rthw.h>
#include <mmu.h>
#include <page.h>

#include <dfs_mmap.h>
#include <dfs_private.h>

/* Pages of a file that are kept together: 1 MiB */
#define CHUNK_PAGES     256
/* Files are read and written in up to 64 KiB */
#define BUFFER_BITS     4

struct map_chunk
{
    rt_uint8_t *page[CHUNK_PAGES];      /* NULL: not mapped */
    rt_uint64_t sum[CHUNK_PAGES];       /* of what the file holds */
    rt_uint8_t stale[CHUNK_PAGES];      /* the file changed since, sum is of what it held */
    rt_uint8_t unused[CHUNK_PAGES];     /* to be freed, see release_locked() */
};

struct dfs_map
{
    int ref;                    /* one per mapping, and per thread that works on it here */
    struct dfs_fd *file;        /* keeps the file open */
    struct rt_mutex lock;       /* for what follows, and for changes of the mapped file */
    rt_bool_t writable;         /* mapped for writing, now or before */
    size_t chunks;
    struct map_chunk **chunk;   /* NULL: none of its pages is mapped */
};

struct map_buffer
{
    rt_uint8_t *data;
    rt_uint32_t bits;
    size_t pages;
};

static size_t pages_of(size_t size)
{
    return (size >> ARCH_PAGE_SHIFT) + ((size & ARCH_PAGE_MASK) != 0);
}

/* Each step can be undone, so a page with one changed word never has the sum it
 * had before. The second multiplication is for changes of several words: without
 * it the top bits of a word only change a few bits of the sum, which the same
 * bits of the next word change back. Three floats in a row that get another sign
 * did that. */
static rt_uint64_t page_sum(const rt_uint8_t *page)
{
    const rt_uint64_t *word = (const rt_uint64_t *)page;
    rt_uint64_t sum = 0;
    size_t i;

    for (i = 0; i < ARCH_PAGE_SIZE / sizeof(*word); i ++)
    {
        sum = (sum ^ word[i]) * 0x9E3779B97F4A7C15ULL;
        sum ^= sum >> 32;
        sum *= 0xC2B2AE3D27D4EB4FULL;
    }

    return sum;
}

static int buffer_get(struct map_buffer *buffer)
{
    for (buffer->bits = BUFFER_BITS; ; buffer->bits = 0)
    {
        buffer->data = rt_pages_alloc(buffer->bits);
        buffer->pages = 1 << buffer->bits;
        if (buffer->data != RT_NULL)
            return 0;
        if (buffer->bits == 0)
            return -ENOMEM;
    }
}

static void buffer_put(struct map_buffer *buffer)
{
    if (buffer->data != RT_NULL)
        rt_pages_free(buffer->data, buffer->bits);
}

/*
 * The functions named _locked are called with map->lock held.
 */

/* The part of the file that is at @buf, @len bytes or up to its end. */
static int io_locked(struct dfs_map *map, off_t pos, rt_uint8_t *buf, size_t len, rt_bool_t write)
{
    struct dfs_fd file = *map->file;    /* has a position of its own */
    size_t done = 0;
    int result = 0;

    file.flags = (file.flags & ~(O_ACCMODE | O_APPEND)) | (write ? O_RDWR : O_RDONLY);
    file.pos = pos;
    while (done < len)
    {
        if (write)
            result = file.fnode->fops->write(&file, buf + done, len - done);
        else
            result = file.fnode->fops->read(&file, buf + done, len - done);
        if (result <= 0)
            break;
        done += result;
    }
    if (result < 0)
        return result;
    if (write && done < len)
        return -EIO;

    return (int)done;
}

static rt_uint8_t *page_locked(struct dfs_map *map, size_t index)
{
    if (index / CHUNK_PAGES >= map->chunks || map->chunk[index / CHUNK_PAGES] == RT_NULL)
        return RT_NULL;

    return map->chunk[index / CHUNK_PAGES]->page[index % CHUNK_PAGES];
}

/* Room for the pages of a range. */
static int add_chunks_locked(struct dfs_map *map, size_t first, size_t count)
{
    size_t needed = (first + count - 1) / CHUNK_PAGES + 1;
    size_t i;

    if (needed > map->chunks)
    {
        struct map_chunk **chunk = rt_realloc(map->chunk, needed * sizeof(*chunk));

        if (chunk == RT_NULL)
            return -ENOMEM;
        rt_memset(chunk + map->chunks, 0, (needed - map->chunks) * sizeof(*chunk));
        map->chunk = chunk;
        map->chunks = needed;
    }
    for (i = first / CHUNK_PAGES; i < needed; i ++)
    {
        if (map->chunk[i] == RT_NULL)
            map->chunk[i] = rt_calloc(1, sizeof(struct map_chunk));
        if (map->chunk[i] == RT_NULL)
            return -ENOMEM;
    }

    return 0;
}

/* Reads the pages of a range that are not there yet. */
static int load_locked(struct dfs_map *map, size_t first, size_t count)
{
    struct map_buffer buffer = { 0 };
    size_t index = first;
    int result = 0;

    while (result >= 0 && index < first + count)
    {
        size_t run = 0, got, i;

        if (page_locked(map, index) != RT_NULL)
        {
            index ++;
            continue;
        }
        if (buffer.data == RT_NULL && (result = buffer_get(&buffer)) < 0)
            break;

        while (run < buffer.pages && index + run < first + count && page_locked(map, index + run) == RT_NULL)
            run ++;
        result = io_locked(map, (off_t)index << ARCH_PAGE_SHIFT, buffer.data, run << ARCH_PAGE_SHIFT, RT_FALSE);
        if (result < 0)
            break;
        got = result;
        rt_memset(buffer.data + got, 0, (run << ARCH_PAGE_SHIFT) - got);

        for (i = 0; i < run; i ++, index ++)
        {
            struct map_chunk *chunk = map->chunk[index / CHUNK_PAGES];
            rt_uint8_t *page = rt_pages_alloc(0);

            if (page == RT_NULL)
            {
                result = -ENOMEM;
                break;
            }
            rt_memcpy(page, buffer.data + (i << ARCH_PAGE_SHIFT), ARCH_PAGE_SIZE);
            chunk->sum[index % CHUNK_PAGES] = page_sum(page);
            chunk->stale[index % CHUNK_PAGES] = 0;
            chunk->page[index % CHUNK_PAGES] = page;
        }
    }
    buffer_put(&buffer);

    return result < 0 ? result : 0;
}

/* A page that is mapped, and can hold something else than the file. */
static rt_bool_t changed_locked(struct dfs_map *map, size_t index)
{
    const rt_uint8_t *page = page_locked(map, index);
    const struct map_chunk *chunk;

    if (page == RT_NULL)
        return RT_FALSE;
    chunk = map->chunk[index / CHUNK_PAGES];

    return chunk->stale[index % CHUNK_PAGES] || page_sum(page) != chunk->sum[index % CHUNK_PAGES];
}

/* Writes the changed pages of a range to the file. A program can go on writing
 * to them: what is written is a copy, and the checksum is that of the copy.
 * Without memory for a copy only those are written that nothing maps, which do
 * not change any more. */
static int store_locked(struct dfs_map *map, size_t first, size_t count)
{
    struct map_buffer buffer = { 0 };
    size_t size = map->file->fnode->size;
    size_t index = first, end = first + count;
    int error = 0;

    if (!map->writable)
        return 0;
    /* Not what is past the end of the file, and nothing past the chunks. */
    if (end > pages_of(size))
        end = pages_of(size);
    if (end > map->chunks * CHUNK_PAGES)
        end = map->chunks * CHUNK_PAGES;

    while (index < end)
    {
        rt_uint64_t sum[1 << BUFFER_BITS];
        size_t run = 0, start, len, i;
        rt_uint8_t *data;
        int result;

        if (!changed_locked(map, index))
        {
            index ++;
            continue;
        }
        if (buffer.data == RT_NULL && (result = buffer_get(&buffer)) < 0)
        {
            if (!map->chunk[index / CHUNK_PAGES]->unused[index % CHUNK_PAGES])
            {
                if (error == 0)
                    error = result;
                index ++;
                continue;
            }
            data = page_locked(map, index);
            sum[run ++] = page_sum(data);
        }
        else
        {
            data = buffer.data;
            do
            {
                rt_uint8_t *copy = data + (run << ARCH_PAGE_SHIFT);

                rt_memcpy(copy, page_locked(map, index + run), ARCH_PAGE_SIZE);
                sum[run ++] = page_sum(copy);
            }
            while (run < buffer.pages && index + run < end && changed_locked(map, index + run));
        }

        start = index << ARCH_PAGE_SHIFT;
        len = run << ARCH_PAGE_SHIFT;
        if (len > size - start)
            len = size - start;
        result = io_locked(map, start, data, len, RT_TRUE);
        /* On an error the others are still written, and these with the next try. */
        if (result < 0 && error == 0)
            error = result;
        for (i = 0; result >= 0 && i < run; i ++)
        {
            struct map_chunk *chunk = map->chunk[(index + i) / CHUNK_PAGES];

            chunk->sum[(index + i) % CHUNK_PAGES] = sum[i];
            chunk->stale[(index + i) % CHUNK_PAGES] = 0;
        }
#if defined (CHERRY_USB_DEVICE_ENABLE_CLASS_MTP)
        if (result >= 0)
        {
            dfs_fd_lock();
            map->file->flags |= DFS_F_MTP_DIRTY;
            dfs_fd_unlock();
        }
#endif // CHERRY_USB_DEVICE_ENABLE_CLASS_MTP
        index += run;
    }
    buffer_put(&buffer);

    return error;
}

/* Frees the pages of a range that nothing maps, once they are in the file. These
 * are found first: they do not change any more. A page that is unmapped while
 * the others are written can have changed since, and is left to whoever unmapped
 * it, who waits for the lock here. */
static void release_locked(struct dfs_map *map, size_t first, size_t count)
{
    size_t in_file = pages_of(map->file->fnode->size);
    rt_bool_t lost = RT_FALSE;
    size_t index;
    int result;

    for (index = first; index < first + count; index ++)
    {
        rt_uint8_t *page = page_locked(map, index);

        if (page != RT_NULL && rt_page_ref_get(page, 0) == 1)
            map->chunk[index / CHUNK_PAGES]->unused[index % CHUNK_PAGES] = 1;
    }

    result = store_locked(map, first, count);

    for (index = first; index < first + count; index ++)
    {
        rt_uint8_t *page = page_locked(map, index);
        struct map_chunk *chunk;

        if (page == RT_NULL)
            continue;
        chunk = map->chunk[index / CHUNK_PAGES];
        if (chunk->unused[index % CHUNK_PAGES])
        {
            /* The others stay, and are written with the next try. */
            if (result < 0 && index < in_file && changed_locked(map, index))
                lost = RT_TRUE;
            chunk->unused[index % CHUNK_PAGES] = 0;
            chunk->page[index % CHUNK_PAGES] = RT_NULL;
            rt_pages_free(page, 0);
        }
    }

    if (lost)
    {
        LOG_E("mapped data of %s is lost: %d", map->file->fnode->fullpath, result);
        __atomic_store_n(&map->file->fnode->map_error, result, __ATOMIC_SEQ_CST);
    }
}

enum map_copy { TO_PAGES, FROM_PAGES, CLEAR_PAGES };

/* Copies the part of the file at @pos, where it is mapped. To the pages after the
 * file itself changed there. */
static void copy_locked(struct dfs_map *map, size_t pos, rt_uint8_t *buf, size_t len, enum map_copy how)
{
    /* Pages past the chunks cannot be mapped. */
    if (pos >= map->chunks * CHUNK_PAGES * ARCH_PAGE_SIZE)
        return;
    if (len > map->chunks * CHUNK_PAGES * ARCH_PAGE_SIZE - pos)
        len = map->chunks * CHUNK_PAGES * ARCH_PAGE_SIZE - pos;

    while (len > 0)
    {
        rt_uint8_t *page = page_locked(map, pos >> ARCH_PAGE_SHIFT);
        size_t offset = pos & ARCH_PAGE_MASK;
        size_t part = ARCH_PAGE_SIZE - offset;

        if (part > len)
            part = len;
        if (page != RT_NULL)
        {
            if (how == TO_PAGES)
                rt_memcpy(page + offset, buf, part);
            else if (how == FROM_PAGES)
                rt_memcpy(buf, page + offset, part);
            else
                rt_memset(page + offset, 0, part);
            /* A new sum could be wrong: a program may be writing to the page,
             * and what it wrote would seem to be in the file. */
            if (how != FROM_PAGES)
                map->chunk[(pos >> ARCH_PAGE_SHIFT) / CHUNK_PAGES]->stale[(pos >> ARCH_PAGE_SHIFT) % CHUNK_PAGES] = 1;
        }
        if (how != CLEAR_PAGES)
            buf += part;
        pos += part;
        len -= part;
    }
}

/* Reads the part of the file from @pos to @end again, where it is mapped. For
 * what was past the end of the file and is in it now: zeros, whatever a program
 * wrote there, or what another client of an NFS server appended. */
static void reload_locked(struct dfs_map *map, size_t pos, size_t end)
{
    /* Pages past the chunks cannot be mapped. */
    if (end > map->chunks * CHUNK_PAGES * ARCH_PAGE_SIZE)
        end = map->chunks * CHUNK_PAGES * ARCH_PAGE_SIZE;

    while (pos < end)
    {
        size_t index = pos >> ARCH_PAGE_SHIFT;
        rt_uint8_t *page = page_locked(map, index);
        size_t offset = pos & ARCH_PAGE_MASK;
        size_t part = ARCH_PAGE_SIZE - offset;

        if (part > end - pos)
            part = end - pos;
        if (page != RT_NULL)
        {
            int got = io_locked(map, pos, page + offset, part, RT_FALSE);

            if (got < 0)
                got = 0;
            rt_memset(page + offset + got, 0, part - got);
            map->chunk[index / CHUNK_PAGES]->stale[index % CHUNK_PAGES] = 1;    /* as in copy_locked() */
        }
        pos += part;
    }
}

/*
 * References. fnode->map is set and cleared under the fnode lock.
 */

void dfs_map_ref(struct dfs_map *map)
{
    __atomic_add_fetch(&map->ref, 1, __ATOMIC_SEQ_CST);
}

/* Not under map->lock: it can close the file. */
void dfs_map_put(struct dfs_map *map)
{
    struct dfs_fd *file = map->file;
    size_t i;
    int left;

    dfs_fm_lock();
    left = __atomic_sub_fetch(&map->ref, 1, __ATOMIC_SEQ_CST);
    if (left == 0)
        __atomic_store_n(&file->fnode->map, RT_NULL, __ATOMIC_SEQ_CST);
    dfs_fm_unlock();
    if (left != 0)
        return;

    for (i = 0; i < map->chunks; i ++)
        rt_free(map->chunk[i]);
    rt_free(map->chunk);
    rt_mutex_detach(&map->lock);
    rt_free(map);
    fd_put(file);
}

static struct dfs_map *map_get(struct dfs_fnode *fnode)
{
    struct dfs_map *map;

    dfs_fm_lock();
    map = fnode->map;
    if (map != RT_NULL)
        dfs_map_ref(map);
    dfs_fm_unlock();

    return map;
}

/* The map of an open file, a new one if it is not mapped, with a reference and
 * locked. */
static struct dfs_map *map_get_locked(struct dfs_fd *file)
{
    struct dfs_fnode *fnode = file->fnode;
    struct dfs_map *map, *created;

    map = map_get(fnode);
    if (map == RT_NULL)
    {
        created = rt_calloc(1, sizeof(*created));
        if (created == RT_NULL)
            return RT_NULL;
        rt_mutex_init(&created->lock, "dfs_map", RT_IPC_FLAG_PRIO);
        rt_mutex_take(&created->lock, RT_WAITING_FOREVER);
        created->ref = 1;
        created->file = file;

        dfs_fm_lock();
        map = fnode->map;
        if (map != RT_NULL)
            dfs_map_ref(map);
        else
            __atomic_store_n(&fnode->map, created, __ATOMIC_SEQ_CST);
        dfs_fm_unlock();

        if (map == RT_NULL)
        {
            dfs_fd_lock();
            file->ref_count ++;
            dfs_fd_unlock();
            /* A change that began before there was a map does not know of it: the
             * pages are read after it. Those that begin now wait for the lock. */
            while (__atomic_load_n(&fnode->changing, __ATOMIC_SEQ_CST) != 0)
                rt_thread_mdelay(1);
            return created;
        }
        rt_mutex_release(&created->lock);
        rt_mutex_detach(&created->lock);
        rt_free(created);
    }
    rt_mutex_take(&map->lock, RT_WAITING_FOREVER);

    return map;
}

/*
 * For whoever maps the pages
 */

int dfs_map_open(struct dfs_fd *file, off_t first, size_t count, rt_bool_t writable,
                 struct dfs_map **result, void ***pages)
{
    struct dfs_map *map;
    void **list = RT_NULL;
    size_t in_file, i;
    int error;

    RT_ASSERT(count > 0);
    if (file->fnode->fops->read == RT_NULL || (writable && file->fnode->fops->write == RT_NULL))
        return -ENODEV;
    if (first < 0)
        return -EINVAL;

    map = map_get_locked(file);
    if (map == RT_NULL)
        return -ENOMEM;

    in_file = pages_of(file->fnode->size);
    if ((size_t)first >= in_file || count > in_file - first)
        error = -ENXIO;
    else if ((list = rt_malloc(count * sizeof(*list))) == RT_NULL)
        error = -ENOMEM;
    else if ((error = add_chunks_locked(map, first, count)) == 0)
        error = load_locked(map, first, count);
    if (error == 0)
    {
        for (i = 0; i < count; i ++)
        {
            list[i] = page_locked(map, first + i);
            rt_page_ref_inc(list[i], 0);
        }
        if (writable)
            __atomic_store_n(&map->writable, RT_TRUE, __ATOMIC_SEQ_CST);
    }
    else if (list != RT_NULL)
        release_locked(map, first, count);
    rt_mutex_release(&map->lock);

    if (error < 0)
    {
        rt_free(list);
        dfs_map_put(map);
        return error;
    }
    *result = map;
    *pages = list;

    return 0;
}

/* What happened to pages since the last call: each loss is reported once. */
static int take_error(struct dfs_fnode *fnode)
{
    return __atomic_exchange_n(&fnode->map_error, 0, __ATOMIC_SEQ_CST);
}

int dfs_map_sync(struct dfs_map *map, size_t first, size_t count, rt_bool_t flush)
{
    const struct dfs_file_ops *fops = map->file->fnode->fops;
    int result;

    rt_mutex_take(&map->lock, RT_WAITING_FOREVER);
    result = store_locked(map, first, count);
    if (result == 0 && flush && map->writable && fops->flush != RT_NULL)
        result = fops->flush(map->file);
    if (result == 0 && flush)
        result = take_error(map->file->fnode);
    rt_mutex_release(&map->lock);

    return result;
}

void dfs_map_close(struct dfs_map *map, size_t first, size_t count)
{
    rt_mutex_take(&map->lock, RT_WAITING_FOREVER);
    release_locked(map, first, count);
    rt_mutex_release(&map->lock);
    dfs_map_put(map);
}

/*
 * For dfs_file.c
 */

/* Around a change of a file: its map, locked and with a reference, or NULL and
 * the change is counted, for a map that is created meanwhile. */
static struct dfs_map *change_begin(struct dfs_fnode *fnode)
{
    struct dfs_map *map;

    for (;;)
    {
        __atomic_add_fetch(&fnode->changing, 1, __ATOMIC_SEQ_CST);
        if (__atomic_load_n(&fnode->map, __ATOMIC_SEQ_CST) == RT_NULL)
            return RT_NULL;
        __atomic_sub_fetch(&fnode->changing, 1, __ATOMIC_SEQ_CST);

        map = map_get(fnode);
        if (map != RT_NULL)
        {
            rt_mutex_take(&map->lock, RT_WAITING_FOREVER);
            return map;
        }
    }
}

static void change_end(struct dfs_fnode *fnode, struct dfs_map *map)
{
    if (map == RT_NULL)
    {
        __atomic_sub_fetch(&fnode->changing, 1, __ATOMIC_SEQ_CST);
        return;
    }
    rt_mutex_release(&map->lock);
    dfs_map_put(map);
}

/* The backend's read or write of a mapped file, and where it was. With a
 * descriptor of its own: lseek() takes no lock, so file->pos does not tell. */
static int io_mapped(struct dfs_fd *file, void *buf, size_t len, rt_bool_t write, size_t *start)
{
    struct dfs_fd own = *file;
    int result;

    own.pos = __atomic_load_n(&file->pos, __ATOMIC_RELAXED);
    if (write)
        result = own.fnode->fops->write(&own, buf, len);
    else
        result = own.fnode->fops->read(&own, buf, len);
    if (result > 0)
    {
        *start = (size_t)(own.pos - result);
        __atomic_store_n(&file->pos, own.pos, __ATOMIC_RELAXED);
    }

    return result;
}

int dfs_map_read(struct dfs_fd *file, void *buf, size_t len)
{
    struct dfs_map *map = RT_NULL;
    int result;

    if (__atomic_load_n(&file->fnode->map, __ATOMIC_SEQ_CST) != RT_NULL)
        map = map_get(file->fnode);
    if (map == RT_NULL)
        return file->fnode->fops->read(file, buf, len);

    /* What was written to the pages may not be in the file yet. */
    if (__atomic_load_n(&map->writable, __ATOMIC_SEQ_CST))
    {
        size_t start;

        rt_mutex_take(&map->lock, RT_WAITING_FOREVER);
        result = io_mapped(file, buf, len, RT_FALSE, &start);
        if (result > 0)
            copy_locked(map, start, buf, result, FROM_PAGES);
        rt_mutex_release(&map->lock);
    }
    else
        result = file->fnode->fops->read(file, buf, len);
    dfs_map_put(map);

    return result;
}

int dfs_map_write(struct dfs_fd *file, const void *buf, size_t len)
{
    struct dfs_fnode *fnode = file->fnode;
    struct dfs_map *map = change_begin(fnode);
    int result;

    if (map == RT_NULL)
        result = fnode->fops->write(file, buf, len);
    else
    {
        size_t old_size = fnode->size;
        size_t start;

        result = io_mapped(file, (void *)buf, len, RT_TRUE, &start);
        if (result > 0)
        {
            if (start > old_size)
                reload_locked(map, old_size, start);
            copy_locked(map, start, (rt_uint8_t *)buf, result, TO_PAGES);
        }
    }
    change_end(fnode, map);

    return result;
}

struct dfs_map *dfs_map_begin_resize(struct dfs_fnode *fnode, size_t *old_size)
{
    struct dfs_map *map = change_begin(fnode);

    *old_size = map ? fnode->size : 0;

    return map;
}

void dfs_map_end_resize(struct dfs_fnode *fnode, struct dfs_map *map, size_t old_size)
{
    /* What was cut off, or was past the end and is in the file now. */
    if (map != RT_NULL && fnode->size < old_size)
        copy_locked(map, fnode->size, RT_NULL, (pages_of(old_size) << ARCH_PAGE_SHIFT) - fnode->size, CLEAR_PAGES);
    else if (map != RT_NULL && fnode->size > old_size)
        reload_locked(map, old_size, pages_of(fnode->size) << ARCH_PAGE_SHIFT);
    change_end(fnode, map);
}

int dfs_map_flush(struct dfs_fnode *fnode)
{
    struct dfs_map *map = RT_NULL;
    int result = 0;

    if (__atomic_load_n(&fnode->map, __ATOMIC_SEQ_CST) != RT_NULL)
        map = map_get(fnode);
    if (map != RT_NULL)
    {
        rt_mutex_take(&map->lock, RT_WAITING_FOREVER);
        result = store_locked(map, 0, map->chunks * CHUNK_PAGES);
        rt_mutex_release(&map->lock);
        dfs_map_put(map);
    }
    if (result == 0)
        result = take_error(fnode);

    return result;
}

#endif /* RT_USING_USERSPACE */
