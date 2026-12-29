/*
 * JFFS2 -- Journalling Flash File System, Version 2.
 *
 * Copyright (C) 2001-2003 Free Software Foundation, Inc.
 *
 * Created by David Woodhouse <dwmw2@cambridge.redhat.com>
 *
 * For licensing information, see the file 'LICENCE' in this directory.
 *
 * $Id: malloc-ecos.c,v 1.4 2003/11/26 15:55:35 dwmw2 Exp $
 *
 */

#include <linux/kernel.h>
#include <cyg/hal/drv_api.h>
#include "nodelist.h"

/* Records that stay in memory while a volume is mounted or a file is open: one
 * raw_node_ref for each node on the flash, one full_dnode and node_frag for each
 * node of an open file, one inode_cache for each file, one full_dirent for each
 * name. There can be tens of thousands. On the heap each would carry a header
 * larger than itself, and leave the heap in pieces.
 *
 * They are kept in slabs: pages that hold records of one type only. A slab is
 * aligned to its size, so the address of a record gives its slab. Types are not
 * mixed because they are freed at different times: closing a file empties the
 * slabs of its full_dnodes and node_frags. An empty slab is given back at once.
 *
 * The first mount reserves RT_JFFS2_NODE_POOL_KB for slabs, for all types and
 * volumes together, and the last unmount releases it. More pages are added when
 * it is used up: a limit would let mounts and garbage collection fail, and keep a
 * flash full even after all files are deleted. */
#ifndef RT_JFFS2_NODE_POOL_KB
#define RT_JFFS2_NODE_POOL_KB 0
#endif

#define SLAB_SIZE		4096
#ifdef RT_USING_USERSPACE
#include <page.h>
#define slab_mem_alloc(size)	rt_pages_alloc(rt_page_bits(size))
#define slab_mem_free(mem, size) rt_pages_free(mem, rt_page_bits(size))
#else
#define slab_mem_alloc(size)	rt_malloc_align(size, SLAB_SIZE)
#define slab_mem_free(mem, size) rt_free_align(mem)
#endif

struct slab_cache {
	rt_list_t partial;	/* slabs with free records, reserved ones first */
	uint16_t size;		/* of a record, a multiple of the pointer size */
	uint16_t count;		/* records in a slab */
};

struct slab {
	rt_list_t list;		/* in cache->partial or full_slabs */
	struct slab_cache *cache;
	void *free;		/* freed records, linked by their first word */
	uint16_t used;
	uint16_t fresh;		/* records from this one on were never used */
	void *records[];
};

/* A name has at most 255 bytes, and a terminating zero. */
#define DIRENT_SIZE(name)	(sizeof(struct jffs2_full_dirent) + (name))
#define CACHE(bytes)		{ .size = RT_ALIGN(bytes, sizeof(void *)), \
	.count = (SLAB_SIZE - sizeof(struct slab)) / RT_ALIGN(bytes, sizeof(void *)) }

enum { REF, DNODE, FRAG, TMP_DNODE, INODE_CACHE, DIRENT, NR_CACHES = DIRENT + 5 };
static struct slab_cache caches[NR_CACHES] = {
	[REF]		= CACHE(sizeof(struct jffs2_raw_node_ref)),
	[DNODE]		= CACHE(sizeof(struct jffs2_full_dnode)),
	[FRAG]		= CACHE(sizeof(struct jffs2_node_frag)),
	[TMP_DNODE]	= CACHE(sizeof(struct jffs2_tmp_dnode_info)),
	[INODE_CACHE]	= CACHE(sizeof(struct jffs2_inode_cache)),
	/* by length of the name, shortest first */
	[DIRENT]	= CACHE(DIRENT_SIZE(16)),
	[DIRENT + 1]	= CACHE(DIRENT_SIZE(32)),
	[DIRENT + 2]	= CACHE(DIRENT_SIZE(64)),
	[DIRENT + 3]	= CACHE(DIRENT_SIZE(128)),
	[DIRENT + 4]	= CACHE(DIRENT_SIZE(256)),
};

static rt_list_t full_slabs;
static struct rt_mutex slab_mutex;
static char *reserve;		/* RT_JFFS2_NODE_POOL_KB, NULL if there is none */
static size_t reserve_size;
static void *reserve_free;	/* its unused slabs, linked by their first word */

static int slab_is_reserved(struct slab *slab)
{
	return (rt_ubase_t)slab - (rt_ubase_t)reserve < reserve_size;
}

static void slab_list_partial(struct slab *slab)
{
	/* Fill up the reserved slabs first, so that the others become empty. */
	if (slab_is_reserved(slab))
		rt_list_insert_after(&slab->cache->partial, &slab->list);
	else
		rt_list_insert_before(&slab->cache->partial, &slab->list);
}

static struct slab *slab_create(struct slab_cache *cache)
{
	struct slab *slab = reserve_free;
	if (slab)
		reserve_free = *(void **)slab;
	else if (!(slab = slab_mem_alloc(SLAB_SIZE)))
		return NULL;
	slab->cache = cache;
	slab->free = NULL;
	slab->used = 0;
	slab->fresh = 0;
	slab_list_partial(slab);
	return slab;
}

static void slab_destroy(struct slab *slab)
{
	rt_list_remove(&slab->list);
	if (slab_is_reserved(slab)) {
		*(void **)slab = reserve_free;
		reserve_free = slab;
	} else {
		slab_mem_free(slab, SLAB_SIZE);
	}
}

/* Like rt_malloc(), this does not clear the record. */
static void *slab_alloc(struct slab_cache *cache)
{
	struct slab *slab;
	void *record = NULL;

	rt_mutex_take(&slab_mutex, RT_WAITING_FOREVER);
	if (!rt_list_isempty(&cache->partial))
		slab = rt_list_entry(cache->partial.next, struct slab, list);
	else
		slab = slab_create(cache);
	if (slab) {
		record = slab->free;
		if (record)
			slab->free = *(void **)record;
		else
			record = (char *)slab->records + slab->fresh++ * cache->size;
		if (++slab->used == cache->count) {
			rt_list_remove(&slab->list);
			rt_list_insert_after(&full_slabs, &slab->list);
		}
	}
	rt_mutex_release(&slab_mutex);
	return record;
}

static void slab_free(void *record)
{
	struct slab *slab = (struct slab *)RT_ALIGN_DOWN((rt_ubase_t)record, SLAB_SIZE);

	if (!record)
		return;
	rt_mutex_take(&slab_mutex, RT_WAITING_FOREVER);
	*(void **)record = slab->free;
	slab->free = record;
	if (slab->used-- == slab->cache->count) {
		rt_list_remove(&slab->list);
		slab_list_partial(slab);
	}
	if (!slab->used)
		slab_destroy(slab);
	rt_mutex_release(&slab_mutex);
}

int jffs2_create_slab_caches(void)
{
	int i;

	if (rt_mutex_init(&slab_mutex, "jffs2mem", RT_IPC_FLAG_PRIO) != RT_EOK)
		return -ENOMEM;
	for (i = 0; i < NR_CACHES; i++)
		rt_list_init(&caches[i].partial);
	rt_list_init(&full_slabs);
#if RT_JFFS2_NODE_POOL_KB > 0
	reserve = slab_mem_alloc(RT_JFFS2_NODE_POOL_KB * 1024UL);
	if (reserve) {
		reserve_size = RT_JFFS2_NODE_POOL_KB * 1024UL / SLAB_SIZE * SLAB_SIZE;
		for (i = reserve_size / SLAB_SIZE; i-- > 0;) {
			*(void **)(reserve + i * SLAB_SIZE) = reserve_free;
			reserve_free = reserve + i * SLAB_SIZE;
		}
	} else {
		printk(KERN_WARNING "JFFS2: cannot reserve %d KB for node records\n", RT_JFFS2_NODE_POOL_KB);
	}
#endif
	return 0;
}

void jffs2_destroy_slab_caches(void)
{
	int i;

	/* The caller has released all volumes. Records that a failed mount left
	 * behind go with their slabs. */
	for (i = 0; i < NR_CACHES; i++)
		while (!rt_list_isempty(&caches[i].partial))
			slab_destroy(rt_list_entry(caches[i].partial.next, struct slab, list));
	while (!rt_list_isempty(&full_slabs))
		slab_destroy(rt_list_entry(full_slabs.next, struct slab, list));
	if (reserve)
		slab_mem_free(reserve, RT_JFFS2_NODE_POOL_KB * 1024UL);
	reserve = NULL;
	reserve_size = 0;
	reserve_free = NULL;
	rt_mutex_detach(&slab_mutex);
}

struct jffs2_full_dirent *jffs2_alloc_full_dirent(int namesize)
{
	int i;

	for (i = DIRENT; i < NR_CACHES; i++)
		if (DIRENT_SIZE(namesize) <= caches[i].size)
			return slab_alloc(&caches[i]);
	return NULL;
}

void jffs2_free_full_dirent(struct jffs2_full_dirent *x)
{
	slab_free(x);
}

struct jffs2_full_dnode *jffs2_alloc_full_dnode(void)
{
	return slab_alloc(&caches[DNODE]);
}

void jffs2_free_full_dnode(struct jffs2_full_dnode *x)
{
	slab_free(x);
}

struct jffs2_tmp_dnode_info *jffs2_alloc_tmp_dnode_info(void)
{
	return slab_alloc(&caches[TMP_DNODE]);
}

void jffs2_free_tmp_dnode_info(struct jffs2_tmp_dnode_info *x)
{
	slab_free(x);
}

struct jffs2_node_frag *jffs2_alloc_node_frag(void)
{
	return slab_alloc(&caches[FRAG]);
}

void jffs2_free_node_frag(struct jffs2_node_frag *x)
{
	slab_free(x);
}

struct jffs2_raw_node_ref *jffs2_alloc_raw_node_ref(void)
{
	return slab_alloc(&caches[REF]);
}

void jffs2_free_raw_node_ref(struct jffs2_raw_node_ref *x)
{
	slab_free(x);
}

struct jffs2_inode_cache *jffs2_alloc_inode_cache(void)
{
	struct jffs2_inode_cache *ret = slab_alloc(&caches[INODE_CACHE]);
	D1(printk(KERN_DEBUG "Allocated inocache at %p\n", ret));
	return ret;
}

void jffs2_free_inode_cache(struct jffs2_inode_cache *x)
{
	D1(printk(KERN_DEBUG "Freeing inocache at %p\n", x));
	slab_free(x);
}

/* Buffers for one node header, held only during an operation. */
struct jffs2_raw_dirent *jffs2_alloc_raw_dirent(void)
{
	return rt_malloc(sizeof(struct jffs2_raw_dirent));
}

void jffs2_free_raw_dirent(struct jffs2_raw_dirent *x)
{
	rt_free(x);
}

struct jffs2_raw_inode *jffs2_alloc_raw_inode(void)
{
	return rt_malloc(sizeof(struct jffs2_raw_inode));
}

void jffs2_free_raw_inode(struct jffs2_raw_inode *x)
{
	rt_free(x);
}
