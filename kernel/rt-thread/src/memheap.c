/*
 * Copyright (c) 2006-2018, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * File      : memheap.c
 *
 * Change Logs:
 * Date           Author       Notes
 * 2012-04-10     Bernard      first implementation
 * 2012-10-16     Bernard      add the mutex lock for heap object.
 * 2012-12-29     Bernard      memheap can be used as system heap.
 *                             change mutex lock to semaphore lock.
 * 2013-04-10     Bernard      add rt_memheap_realloc function.
 * 2013-05-24     Bernard      fix the rt_memheap_realloc issue.
 * 2013-07-11     Grissiom     fix the memory block splitting issue.
 * 2013-07-15     Grissiom     optimize rt_memheap_realloc
 */

#include <rthw.h>
#include <rtthread.h>

#ifdef RT_USING_MEMHEAP

/* dynamic pool magic and mask */
#define RT_MEMHEAP_MAGIC        0x1ea01ea0
#define RT_MEMHEAP_FALLBACK     0x02
#define RT_MEMHEAP_MASK         0xfffffffc
#define RT_MEMHEAP_FREED        0x00

#define RT_MEMHEAP_MINIALLOC    RT_ALIGN(12, RT_ALIGN_SIZE)

#define MEMITEM_SIZE(item)      RT_MEMHEAP_ITEM_SIZE(item)

#if defined(RT_USING_MEMHEAP_TRACE) && defined(__GNUC__)
#define MEMHEAP_CALLER ((rt_ubase_t)__builtin_return_address(0))
#else
#define MEMHEAP_CALLER 0
#endif

/*
 * The initialized memory pool will be:
 * +-----------------------------------+--------------------------+
 * | whole freed memory block          | Used Memory Block Tailer |
 * +-----------------------------------+--------------------------+
 *
 * block_list --> whole freed memory block
 *
 * The length of Used Memory Block Tailer is 0,
 * which is prevents block merging across list
 */
rt_err_t rt_memheap_init(struct rt_memheap *memheap,
                         const char        *name,
                         void              *start_addr,
                         rt_size_t         size)
{
    struct rt_memheap_item *item;

    RT_ASSERT(memheap != RT_NULL);

    /* pool_size, available_size and max_used_size are 32-bit even on LP64. */
    if (size > RT_UINT32_MAX ||
        RT_ALIGN_DOWN(size, RT_ALIGN_SIZE) < 2 * RT_MEMHEAP_SIZE + RT_MEMHEAP_MINIALLOC)
        return -RT_EINVAL;

    memheap->start_addr     = start_addr;
    memheap->pool_size      = RT_ALIGN_DOWN(size, RT_ALIGN_SIZE);
    memheap->available_size = memheap->pool_size - (2 * RT_MEMHEAP_SIZE);
    memheap->max_used_size  = memheap->pool_size - memheap->available_size;
#ifdef RT_USING_MEMHEAP_TRACE
    memheap->trace_epoch = 0;
#endif

    /* initialize the free list header */
    item            = &(memheap->free_header);
    item->magic     = RT_MEMHEAP_MAGIC;
    item->pool_ptr  = memheap;
    item->next      = RT_NULL;
    item->prev      = RT_NULL;
    item->next_free = item;
    item->prev_free = item;

    /* set the free list to free list header */
    memheap->free_list = item;

    /* initialize the first big memory block */
    item            = (struct rt_memheap_item *)start_addr;
    item->magic     = RT_MEMHEAP_MAGIC;
    item->pool_ptr  = memheap;
    item->next      = RT_NULL;
    item->prev      = RT_NULL;
    item->next_free = item;
    item->prev_free = item;

    item->next = (struct rt_memheap_item *)
                 ((rt_uint8_t *)item + memheap->available_size + RT_MEMHEAP_SIZE);
    item->prev = item->next;

    /* block list header */
    memheap->block_list = item;

    /* place the big memory block to free list */
    item->next_free = memheap->free_list->next_free;
    item->prev_free = memheap->free_list;
    memheap->free_list->next_free->prev_free = item;
    memheap->free_list->next_free            = item;

    /* move to the end of memory pool to build a small tailer block,
     * which prevents block merging
     */
    item = item->next;
    /* it's a used memory block */
    item->magic     = RT_MEMHEAP_MAGIC | RT_MEMHEAP_USED;
    item->pool_ptr  = memheap;
    item->next      = (struct rt_memheap_item *)start_addr;
    item->prev      = (struct rt_memheap_item *)start_addr;
    /* not in free list */
    item->next_free = item->prev_free = RT_NULL;

    /* Publish only after the block lists and lock are ready for inspection. */
    rt_sem_init(&(memheap->lock), name, 1, RT_IPC_FLAG_FIFO);
    rt_object_init(&(memheap->parent), RT_Object_Class_MemHeap, name);

    RT_DEBUG_LOG(RT_DEBUG_MEMHEAP,
                 ("memory heap: start addr 0x%08x, size %d, free list header 0x%08x\n",
                  start_addr, size, &(memheap->free_header)));

    return RT_EOK;
}
RTM_EXPORT(rt_memheap_init);

rt_err_t rt_memheap_detach(struct rt_memheap *heap)
{
    rt_err_t ret;

    RT_ASSERT(heap);
    RT_ASSERT(rt_object_get_type(&heap->parent) == RT_Object_Class_MemHeap);
    RT_ASSERT(rt_object_is_systemobject(&heap->parent));

    /* Wait for active snapshots, then unpublish before dropping the lock. */
    ret = rt_sem_take(&heap->lock, RT_WAITING_FOREVER);
    if (ret != RT_EOK)
        return ret;
#ifdef RT_USING_MEMHEAP_AS_HEAP
    /* The owner can discard private allocations, but not blocks loaned
     * to rt_malloc callers who have no knowledge of this heap's lifetime. */
    for (struct rt_memheap_item *item = heap->block_list; item->next != heap->block_list; item = item->next)
    {
        if (item->magic & RT_MEMHEAP_FALLBACK)
        {
            rt_sem_release(&heap->lock);
            return -RT_EBUSY;
        }
    }
#endif
    rt_object_detach(&heap->parent);
    rt_sem_release(&heap->lock);
    return rt_sem_detach(&heap->lock);
}
RTM_EXPORT(rt_memheap_detach);

static void *memheap_alloc_locked(struct rt_memheap *heap, rt_size_t size,
                                  rt_ubase_t caller, rt_uint32_t flags)
{
    rt_uint32_t free_size;
    struct rt_memheap_item *header_ptr;

    (void)caller;
    RT_ASSERT(heap != RT_NULL);
    RT_ASSERT(rt_object_get_type(&heap->parent) == RT_Object_Class_MemHeap);

    /* The pool size is already aligned, so this also rules out alignment overflow. */
    if (size > heap->pool_size)
        return RT_NULL;
    size = RT_ALIGN(size, RT_ALIGN_SIZE);
    if (size < RT_MEMHEAP_MINIALLOC)
        size = RT_MEMHEAP_MINIALLOC;

    RT_DEBUG_LOG(RT_DEBUG_MEMHEAP, ("allocate %d on heap:%8.*s",
                                    size, RT_NAME_MAX, heap->parent.name));

    if (size <= heap->available_size)
    {
        /* search on free list */
        free_size = 0;

        /* get the first free memory block */
        header_ptr = heap->free_list->next_free;
        while (header_ptr != heap->free_list && free_size < size)
        {
            /* get current freed memory block size */
            free_size = MEMITEM_SIZE(header_ptr);
            if (free_size < size)
            {
                /* move to next free memory block */
                header_ptr = header_ptr->next_free;
            }
        }

        /* determine if the memory is available. */
        if (free_size >= size)
        {
            /* a block that satisfies the request has been found. */

            /* determine if the block needs to be split. */
            if (free_size - size >= RT_MEMHEAP_SIZE + RT_MEMHEAP_MINIALLOC)
            {
                struct rt_memheap_item *new_ptr;

                /* split the block. */
                new_ptr = (struct rt_memheap_item *)
                          (((rt_uint8_t *)header_ptr) + size + RT_MEMHEAP_SIZE);

                RT_DEBUG_LOG(RT_DEBUG_MEMHEAP,
                             ("split: block[0x%08x] nextm[0x%08x] prevm[0x%08x] to new[0x%08x]\n",
                              header_ptr,
                              header_ptr->next,
                              header_ptr->prev,
                              new_ptr));

                /* mark the new block as a memory block and freed. */
                new_ptr->magic = RT_MEMHEAP_MAGIC;

                /* put the pool pointer into the new block. */
                new_ptr->pool_ptr = heap;

                /* break down the block list */
                new_ptr->prev          = header_ptr;
                new_ptr->next          = header_ptr->next;
                header_ptr->next->prev = new_ptr;
                header_ptr->next       = new_ptr;

                /* remove header ptr from free list */
                header_ptr->next_free->prev_free = header_ptr->prev_free;
                header_ptr->prev_free->next_free = header_ptr->next_free;
                header_ptr->next_free = RT_NULL;
                header_ptr->prev_free = RT_NULL;

                /* insert new_ptr to free list */
                new_ptr->next_free = heap->free_list->next_free;
                new_ptr->prev_free = heap->free_list;
                heap->free_list->next_free->prev_free = new_ptr;
                heap->free_list->next_free            = new_ptr;
                RT_DEBUG_LOG(RT_DEBUG_MEMHEAP, ("new ptr: next_free 0x%08x, prev_free 0x%08x\n",
                                                new_ptr->next_free,
                                                new_ptr->prev_free));

                /* decrement the available byte count.  */
                heap->available_size = heap->available_size -
                                       size -
                                       RT_MEMHEAP_SIZE;
                if (heap->pool_size - heap->available_size > heap->max_used_size)
                    heap->max_used_size = heap->pool_size - heap->available_size;
            }
            else
            {
                /* decrement the entire free size from the available bytes count. */
                heap->available_size = heap->available_size - free_size;
                if (heap->pool_size - heap->available_size > heap->max_used_size)
                    heap->max_used_size = heap->pool_size - heap->available_size;

                /* remove header_ptr from free list */
                RT_DEBUG_LOG(RT_DEBUG_MEMHEAP,
                             ("one block: block[0x%08x], next_free 0x%08x, prev_free 0x%08x\n",
                              header_ptr,
                              header_ptr->next_free,
                              header_ptr->prev_free));

                header_ptr->next_free->prev_free = header_ptr->prev_free;
                header_ptr->prev_free->next_free = header_ptr->next_free;
                header_ptr->next_free = RT_NULL;
                header_ptr->prev_free = RT_NULL;
            }

            /* Mark the allocated block as not available. */
            header_ptr->magic |= RT_MEMHEAP_USED | flags;

#ifdef RT_USING_MEMHEAP_TRACE
            {
                rt_thread_t thread = rt_thread_self();
                header_ptr->trace.caller = caller;
                header_ptr->trace.tick = rt_tick_get();
                header_ptr->trace.epoch = heap->trace_epoch;
                rt_strncpy(header_ptr->trace.thread, thread ? thread->name : "boot", RT_NAME_MAX);
                header_ptr->trace.thread[RT_NAME_MAX] = '\0';
            }
#endif

            /* Return a memory address to the caller.  */
            RT_DEBUG_LOG(RT_DEBUG_MEMHEAP,
                         ("alloc mem: memory[0x%08x], heap[0x%08x], size: %d\n",
                          (void *)((rt_uint8_t *)header_ptr + RT_MEMHEAP_SIZE),
                          header_ptr,
                          size));

            return (void *)((rt_uint8_t *)header_ptr + RT_MEMHEAP_SIZE);
        }
    }

    RT_DEBUG_LOG(RT_DEBUG_MEMHEAP, ("allocate memory: failed\n"));

    /* Return the completion status.  */
    return RT_NULL;
}

static void *memheap_alloc(struct rt_memheap *heap, rt_size_t size,
                           rt_ubase_t caller, rt_uint32_t flags)
{
    void *ptr;
    rt_err_t ret;

    RT_ASSERT(heap != RT_NULL);
    if (size > heap->pool_size)
        return RT_NULL;
    ret = rt_sem_take(&heap->lock, RT_WAITING_FOREVER);
    if (ret != RT_EOK)
    {
        rt_set_errno(ret);
        return RT_NULL;
    }
    ptr = memheap_alloc_locked(heap, size, caller, flags);
    rt_sem_release(&heap->lock);
    return ptr;
}

void *rt_memheap_alloc(struct rt_memheap *heap, rt_size_t size)
{
    return memheap_alloc(heap, size, MEMHEAP_CALLER, 0);
}
RTM_EXPORT(rt_memheap_alloc);

static void *memheap_realloc(struct rt_memheap *heap, void *ptr, rt_size_t newsize, rt_ubase_t caller)
{
    rt_err_t result;
    rt_size_t oldsize;
    struct rt_memheap_item *header_ptr;
    struct rt_memheap_item *new_ptr;

    RT_ASSERT(heap);
    RT_ASSERT(rt_object_get_type(&heap->parent) == RT_Object_Class_MemHeap);

    if (newsize == 0)
    {
        rt_memheap_free(ptr);

        return RT_NULL;
    }
    if (newsize > heap->pool_size)
        return RT_NULL;
    newsize = RT_ALIGN(newsize, RT_ALIGN_SIZE);
    if (newsize < RT_MEMHEAP_MINIALLOC)
        newsize = RT_MEMHEAP_MINIALLOC;

    if (ptr == RT_NULL)
    {
        return memheap_alloc(heap, newsize, caller, 0);
    }

    /* get memory block header and get the size of memory block */
    header_ptr = (struct rt_memheap_item *)
                 ((rt_uint8_t *)ptr - RT_MEMHEAP_SIZE);
    oldsize = MEMITEM_SIZE(header_ptr);
    /* re-allocate memory */
    if (newsize > oldsize)
    {
        void *new_ptr;
        struct rt_memheap_item *next_ptr;

        /* lock memheap */
        result = rt_sem_take(&(heap->lock), RT_WAITING_FOREVER);
        if (result != RT_EOK)
        {
            rt_set_errno(result);
            return RT_NULL;
        }

        next_ptr = header_ptr->next;

        /* header_ptr should not be the tail */
        RT_ASSERT(next_ptr > header_ptr);

        /* check whether the following free space is enough to expand */
        if (!RT_MEMHEAP_IS_USED(next_ptr))
        {
            rt_size_t nextsize = MEMITEM_SIZE(next_ptr);
            rt_size_t capacity = oldsize + RT_MEMHEAP_SIZE + nextsize;

            if (newsize <= capacity)
            {
                next_ptr->next_free->prev_free = next_ptr->prev_free;
                next_ptr->prev_free->next_free = next_ptr->next_free;
                header_ptr->next = next_ptr->next;
                header_ptr->next->prev = header_ptr;
                heap->available_size -= nextsize;

                /* An unsplittable remainder belongs to the growing block,
                 * including the space formerly occupied by the free header. */
                if (capacity - newsize >= RT_MEMHEAP_SIZE + RT_MEMHEAP_MINIALLOC)
                {
                    next_ptr = (struct rt_memheap_item *)((char *)ptr + newsize);
                    next_ptr->magic = RT_MEMHEAP_MAGIC;
                    next_ptr->pool_ptr = heap;
                    next_ptr->prev = header_ptr;
                    next_ptr->next = header_ptr->next;
                    header_ptr->next->prev = next_ptr;
                    header_ptr->next = next_ptr;

                    next_ptr->next_free = heap->free_list->next_free;
                    next_ptr->prev_free = heap->free_list;
                    next_ptr->next_free->prev_free = next_ptr;
                    heap->free_list->next_free = next_ptr;
                    heap->available_size += MEMITEM_SIZE(next_ptr);
                }
                if (heap->pool_size - heap->available_size > heap->max_used_size)
                    heap->max_used_size = heap->pool_size - heap->available_size;

                rt_sem_release(&heap->lock);
                return ptr;
            }
        }

        /* release lock */
        rt_sem_release(&(heap->lock));

        /* re-allocate a memory block */
        new_ptr = memheap_alloc(heap, newsize, caller, header_ptr->magic & RT_MEMHEAP_FALLBACK);
        if (new_ptr != RT_NULL)
        {
            rt_memcpy(new_ptr, ptr, oldsize < newsize ? oldsize : newsize);
            rt_memheap_free(ptr);
        }

        return new_ptr;
    }

    /* don't split when there is less than one node space left */
    if (oldsize - newsize < RT_MEMHEAP_SIZE + RT_MEMHEAP_MINIALLOC)
        return ptr;

    /* lock memheap */
    result = rt_sem_take(&(heap->lock), RT_WAITING_FOREVER);
    if (result != RT_EOK)
    {
        rt_set_errno(result);

        return RT_NULL;
    }

    /* split the block. */
    new_ptr = (struct rt_memheap_item *)
              (((rt_uint8_t *)header_ptr) + newsize + RT_MEMHEAP_SIZE);

    RT_DEBUG_LOG(RT_DEBUG_MEMHEAP,
                 ("split: block[0x%08x] nextm[0x%08x] prevm[0x%08x] to new[0x%08x]\n",
                  header_ptr,
                  header_ptr->next,
                  header_ptr->prev,
                  new_ptr));

    /* mark the new block as a memory block and freed. */
    new_ptr->magic = RT_MEMHEAP_MAGIC;
    /* put the pool pointer into the new block. */
    new_ptr->pool_ptr = heap;

    /* break down the block list */
    new_ptr->prev          = header_ptr;
    new_ptr->next          = header_ptr->next;
    header_ptr->next->prev = new_ptr;
    header_ptr->next       = new_ptr;

    /* determine if the block can be merged with the next neighbor. */
    if (!RT_MEMHEAP_IS_USED(new_ptr->next))
    {
        struct rt_memheap_item *free_ptr;

        /* merge block with next neighbor. */
        free_ptr = new_ptr->next;
        heap->available_size = heap->available_size - MEMITEM_SIZE(free_ptr);

        RT_DEBUG_LOG(RT_DEBUG_MEMHEAP,
                     ("merge: right node 0x%08x, next_free 0x%08x, prev_free 0x%08x\n",
                      header_ptr, header_ptr->next_free, header_ptr->prev_free));

        free_ptr->next->prev = new_ptr;
        new_ptr->next   = free_ptr->next;

        /* remove free ptr from free list */
        free_ptr->next_free->prev_free = free_ptr->prev_free;
        free_ptr->prev_free->next_free = free_ptr->next_free;
    }

    /* insert the split block to free list */
    new_ptr->next_free = heap->free_list->next_free;
    new_ptr->prev_free = heap->free_list;
    heap->free_list->next_free->prev_free = new_ptr;
    heap->free_list->next_free            = new_ptr;
    RT_DEBUG_LOG(RT_DEBUG_MEMHEAP, ("new free ptr: next_free 0x%08x, prev_free 0x%08x\n",
                                    new_ptr->next_free,
                                    new_ptr->prev_free));

    /* increment the available byte count.  */
    heap->available_size = heap->available_size + MEMITEM_SIZE(new_ptr);

    /* release lock */
    rt_sem_release(&(heap->lock));

    /* return the old memory block */
    return ptr;
}
void *rt_memheap_realloc(struct rt_memheap *heap, void *ptr, rt_size_t newsize)
{
    return memheap_realloc(heap, ptr, newsize, MEMHEAP_CALLER);
}
RTM_EXPORT(rt_memheap_realloc);

void rt_memheap_free(void *ptr)
{
    rt_err_t result;
    struct rt_memheap *heap;
    struct rt_memheap_item *header_ptr, *new_ptr;
    rt_uint32_t insert_header;

    /* NULL check */
    if (ptr == RT_NULL) return;

    /* set initial status as OK */
    insert_header = 1;
    new_ptr       = RT_NULL;
    header_ptr    = (struct rt_memheap_item *)
                    ((rt_uint8_t *)ptr - RT_MEMHEAP_SIZE);

    RT_DEBUG_LOG(RT_DEBUG_MEMHEAP, ("free memory: memory[0x%08x], block[0x%08x]\n",
                                    ptr, header_ptr));

    /* check magic */
    RT_ASSERT((header_ptr->magic & RT_MEMHEAP_MASK) == RT_MEMHEAP_MAGIC);
    RT_ASSERT(header_ptr->magic & RT_MEMHEAP_USED);
    /* check whether this block of memory has been over-written. */
    RT_ASSERT((header_ptr->next->magic & RT_MEMHEAP_MASK) == RT_MEMHEAP_MAGIC);

    /* get pool ptr */
    heap = header_ptr->pool_ptr;

    RT_ASSERT(heap);
    RT_ASSERT(rt_object_get_type(&heap->parent) == RT_Object_Class_MemHeap);

    /* lock memheap */
    result = rt_sem_take(&(heap->lock), RT_WAITING_FOREVER);
    if (result != RT_EOK)
    {
        rt_set_errno(result);

        return ;
    }

    /* Mark the memory as available. */
    header_ptr->magic = RT_MEMHEAP_MAGIC;
    /* Adjust the available number of bytes. */
    heap->available_size = heap->available_size + MEMITEM_SIZE(header_ptr);

    /* Determine if the block can be merged with the previous neighbor. */
    if (!RT_MEMHEAP_IS_USED(header_ptr->prev))
    {
        RT_DEBUG_LOG(RT_DEBUG_MEMHEAP, ("merge: left node 0x%08x\n",
                                        header_ptr->prev));

        /* adjust the available number of bytes. */
        heap->available_size = heap->available_size + RT_MEMHEAP_SIZE;

        /* yes, merge block with previous neighbor. */
        (header_ptr->prev)->next = header_ptr->next;
        (header_ptr->next)->prev = header_ptr->prev;

        /* move header pointer to previous. */
        header_ptr = header_ptr->prev;
        /* don't insert header to free list */
        insert_header = 0;
    }

    /* determine if the block can be merged with the next neighbor. */
    if (!RT_MEMHEAP_IS_USED(header_ptr->next))
    {
        /* adjust the available number of bytes. */
        heap->available_size = heap->available_size + RT_MEMHEAP_SIZE;

        /* merge block with next neighbor. */
        new_ptr = header_ptr->next;

        RT_DEBUG_LOG(RT_DEBUG_MEMHEAP,
                     ("merge: right node 0x%08x, next_free 0x%08x, prev_free 0x%08x\n",
                      new_ptr, new_ptr->next_free, new_ptr->prev_free));

        new_ptr->next->prev = header_ptr;
        header_ptr->next    = new_ptr->next;

        /* remove new ptr from free list */
        new_ptr->next_free->prev_free = new_ptr->prev_free;
        new_ptr->prev_free->next_free = new_ptr->next_free;
    }

    if (insert_header)
    {
        /* no left merge, insert to free list */
        header_ptr->next_free = heap->free_list->next_free;
        header_ptr->prev_free = heap->free_list;
        heap->free_list->next_free->prev_free = header_ptr;
        heap->free_list->next_free            = header_ptr;

        RT_DEBUG_LOG(RT_DEBUG_MEMHEAP,
                     ("insert to free list: next_free 0x%08x, prev_free 0x%08x\n",
                      header_ptr->next_free, header_ptr->prev_free));
    }

    /* release lock */
    rt_sem_release(&(heap->lock));
}
RTM_EXPORT(rt_memheap_free);

/* Keep lookup and try-take together: a saved pointer could be detached
 * as soon as scheduling resumes. A zero timeout never suspends the caller;
 * the potentially long block scan runs outside the scheduler lock. */
rt_err_t rt_memheap_try_take_at(rt_size_t index, char name[RT_NAME_MAX + 1],
                                struct rt_memheap **result)
{
    struct rt_object_information *info = rt_object_get_information(RT_Object_Class_MemHeap);
    struct rt_list_node *node;
    rt_err_t ret = -RT_EEMPTY;

    *result = RT_NULL;
    rt_enter_critical();
    rt_list_for_each(node, &info->object_list)
    {
        struct rt_memheap *heap;
        if (index--)
            continue;
        heap = (struct rt_memheap *)rt_list_entry(node, struct rt_object, list);
        if (name)
        {
            rt_memcpy(name, heap->parent.name, RT_NAME_MAX);
            name[RT_NAME_MAX] = '\0';
        }
        ret = rt_sem_take(&heap->lock, 0);
        if (ret == RT_EOK)
            *result = heap;
        break;
    }
    rt_exit_critical();
    return ret;
}

static void memheap_stats_locked(struct rt_memheap *heap, struct rt_memory_stats *stats)
{
    struct rt_memheap_item *item;

    stats->total = heap->pool_size;
    stats->used = heap->pool_size - heap->available_size;
    stats->peak = heap->max_used_size;
    stats->largest = 0;
    stats->free_blocks = 0;
    for (item = heap->free_list->next_free; item != heap->free_list; item = item->next_free)
    {
        rt_size_t size = MEMITEM_SIZE(item);
        if (size > stats->largest)
            stats->largest = size;
        stats->free_blocks++;
    }
}

rt_err_t rt_memheap_get_stats(struct rt_memheap *heap, struct rt_memory_stats *stats)
{
    rt_err_t ret = rt_sem_take(&heap->lock, 0);
    if (ret != RT_EOK)
        return ret;
    memheap_stats_locked(heap, stats);
    rt_sem_release(&heap->lock);
    return RT_EOK;
}

rt_err_t rt_memheap_get_stats_at(rt_size_t index, char name[RT_NAME_MAX + 1],
                                 struct rt_memory_stats *stats)
{
    struct rt_memheap *heap;
    rt_err_t ret = rt_memheap_try_take_at(index, name, &heap);
    if (ret != RT_EOK)
        return ret;
    memheap_stats_locked(heap, stats);
    rt_sem_release(&heap->lock);
    return RT_EOK;
}

#ifdef RT_USING_MEMHEAP_AS_HEAP
static struct rt_memheap _heap;
#ifdef RT_USING_MEMHEAP_SMALL_POOLS
static struct rt_memheap _heap64, _heap256;
#endif

void rt_system_heap_init(void *begin_addr, void *end_addr)
{
    RT_ASSERT((rt_size_t)end_addr > (rt_size_t)begin_addr);
#ifdef RT_USING_MEMHEAP_SMALL_POOLS
    const rt_size_t small = RT_MEMHEAP_POOL64_KB * 1024UL;
    const rt_size_t medium = RT_MEMHEAP_POOL256_KB * 1024UL;
    rt_size_t end = RT_ALIGN_DOWN((rt_size_t)end_addr, RT_ALIGN_SIZE);

    /* Carve from the top. Keep the original heap on undersized boards. */
    if (end > (rt_size_t)begin_addr + small + medium + 2 * RT_MEMHEAP_SIZE + RT_MEMHEAP_MINIALLOC)
    {
        end -= small;
        rt_memheap_init(&_heap64, "heap64", (void *)end, small);
        end -= medium;
        rt_memheap_init(&_heap256, "heap256", (void *)end, medium);
        end_addr = (void *)end;
    }
#endif
    /* initialize a default heap in the system */
    rt_memheap_init(&_heap,
                    "heap",
                    begin_addr,
                    (rt_size_t)end_addr - (rt_size_t)begin_addr);
}

static rt_bool_t is_system_heap(struct rt_memheap *heap)
{
#ifdef RT_USING_MEMHEAP_SMALL_POOLS
    if (heap == &_heap64 || heap == &_heap256)
        return RT_TRUE;
#endif
    return heap == &_heap;
}

/* The current heap's lock pins its list node against detach. Fallback holds
 * at most two heap locks during handoff (current and next), both acquired
 * by try-lock. With the scheduler locked, rt_sem_take(..., 0) must never
 * block or schedule. Release current before scanning the next heap. */
static struct rt_memheap *next_fallback_heap(rt_list_t *head, struct rt_memheap *current)
{
    rt_list_t *node;
    struct rt_memheap *next = RT_NULL;

    rt_enter_critical();
    for (node = current ? current->parent.list.next : head->next; node != head; node = node->next)
    {
        struct rt_memheap *heap = (struct rt_memheap *)rt_list_entry(node, struct rt_object, list);
        if (!is_system_heap(heap) && rt_sem_take(&heap->lock, 0) == RT_EOK)
        {
            next = heap;
            break;
        }
    }
    rt_exit_critical();

    if (current)
        rt_sem_release(&current->lock);
    return next;
}

static void *system_alloc(rt_size_t size, rt_ubase_t caller)
{
    void *ptr;

#ifdef RT_USING_MEMHEAP_SMALL_POOLS
    if (size <= 256 && _heap64.pool_size)
    {
        ptr = memheap_alloc(size <= 64 ? &_heap64 : &_heap256, size, caller, 0);
        if (ptr)
            return ptr;
    }
#endif
    /* try to allocate in system heap */
    ptr = memheap_alloc(&_heap, size, caller, 0);
    if (ptr == RT_NULL)
    {
        rt_list_t *head = &rt_object_get_information(RT_Object_Class_MemHeap)->object_list;
        struct rt_memheap *heap = RT_NULL;

        /* Fallback is best effort: busy heaps are skipped even if they
         * have enough free space, so contention can yield RT_NULL. */
        while ((heap = next_fallback_heap(head, heap)) != RT_NULL)
        {
            ptr = memheap_alloc_locked(heap, size, caller, RT_MEMHEAP_FALLBACK);
            if (ptr != RT_NULL)
            {
                rt_sem_release(&heap->lock);
                break;
            }
        }
    }

    return ptr;
}

void *rt_malloc(rt_size_t size)
{
    return system_alloc(size, MEMHEAP_CALLER);
}
RTM_EXPORT(rt_malloc);

void rt_free(void *rmem)
{
    rt_memheap_free(rmem);
}
RTM_EXPORT(rt_free);

void *rt_realloc(void *rmem, rt_size_t newsize)
{
    void *new_ptr;
    struct rt_memheap_item *header_ptr;

    if (rmem == RT_NULL)
        return system_alloc(newsize, MEMHEAP_CALLER);

    if (newsize == 0)
    {
        rt_free(rmem);
        return RT_NULL;
    }

    /* get old memory item */
    header_ptr = (struct rt_memheap_item *)
                 ((rt_uint8_t *)rmem - RT_MEMHEAP_SIZE);

    new_ptr = RT_NULL;
#ifdef RT_USING_MEMHEAP_SMALL_POOLS
    /* Growing past a size class must use the normal copy-and-free path. */
    if (!(header_ptr->pool_ptr == &_heap64 && newsize > 64) &&
        !(header_ptr->pool_ptr == &_heap256 && newsize > 256))
#endif
    {
        new_ptr = memheap_realloc(header_ptr->pool_ptr, rmem, newsize, MEMHEAP_CALLER);
    }
    if (new_ptr == RT_NULL && newsize != 0)
    {
        /* allocate memory block from other memheap */
        new_ptr = system_alloc(newsize, MEMHEAP_CALLER);
        if (new_ptr != RT_NULL && rmem != RT_NULL)
        {
            rt_size_t oldsize;

            /* get the size of old memory block */
            oldsize = MEMITEM_SIZE(header_ptr);
            if (newsize > oldsize)
                rt_memcpy(new_ptr, rmem, oldsize);
            else
                rt_memcpy(new_ptr, rmem, newsize);

            rt_free(rmem);
        }
    }

    return new_ptr;
}
RTM_EXPORT(rt_realloc);

void *rt_calloc(rt_size_t count, rt_size_t size)
{
    void *ptr;
    rt_size_t total_size;

    if (size && count > (rt_size_t)-1 / size)
        return RT_NULL;
    total_size = count * size;
    ptr = system_alloc(total_size, MEMHEAP_CALLER);
    if (ptr != RT_NULL)
    {
        /* clean memory */
        rt_memset(ptr, 0, total_size);
    }

    return ptr;
}
RTM_EXPORT(rt_calloc);

#endif

#endif
