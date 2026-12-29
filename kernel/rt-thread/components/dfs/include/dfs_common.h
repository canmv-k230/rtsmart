/*
 * Copyright (c) 2006-2018, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* What the file systems' DFS side has in common. */

#ifndef __DFS_COMMON_H__
#define __DFS_COMMON_H__

#include <rtthread.h>
#include <dfs.h>
#include <dfs_fs.h>
#include <dfs_file.h>

#ifdef __cplusplus
extern "C" {
#endif

/* One entry of a listing. @type is DT_xxx. */
void dfs_dirent_fill(struct dirent *d, const char *name, rt_uint8_t type);

/* A later open of a path (ref_count > 1), for file systems that open a folder
 * only with O_DIRECTORY. The position is 0 after it. */
int dfs_open_again(struct dfs_fd *file);
/* Goes to any position from 0 on. */
int dfs_seek_any(struct dfs_fd *file, off_t offset);
/* fsync() where every write is stored at once, or nothing outlives the power. */
int dfs_flush_none(struct dfs_fd *file);

/* A listing of a folder whose entries have no fixed place. The names are copied
 * when it starts (position 0), so entries that come and go do not shift the
 * others. The copy belongs to the descriptor (file->data). */
struct dfs_name_list;
/* @copy adds every entry, under the lock that guards them. It can run twice. */
int dfs_name_list_getdents(struct dfs_fd *file, struct dirent *dirp, uint32_t count,
                           void (*copy)(struct dfs_fd *file, struct dfs_name_list *list));
/* @type is DT_xxx. Does not block. */
void dfs_name_list_add(struct dfs_name_list *list, const char *name, rt_uint8_t type);
/* Adds the kernel objects of a class. @d_type gives the DT_xxx of an object
 * (called with interrupts off), without it all are DT_REG. */
void dfs_name_list_add_objects(struct dfs_name_list *list, enum rt_object_class_type type,
                               rt_uint8_t (*d_type)(struct rt_object *object));
/* For the close of every descriptor of such a folder. */
void dfs_name_list_free(struct dfs_fd *file);

/* The content of a file kept in memory. The caller holds the lock that guards it. */
struct dfs_memfile
{
    rt_uint8_t *data;
    rt_size_t size;
    /* As rt_realloc() of data; size is still the old one. */
    void *(*realloc)(struct dfs_memfile *content, rt_size_t size);
};

/* After an open: empties the file for O_TRUNC, sets the size and the position. */
void dfs_memfile_open(struct dfs_fd *file, struct dfs_memfile *content);
int dfs_memfile_read(struct dfs_fd *file, const struct dfs_memfile *content, void *buf, size_t count);
int dfs_memfile_write(struct dfs_fd *file, struct dfs_memfile *content, const void *buf, size_t count);
/* 0 or -ENOSPC. Bytes added by growing are not initialized. */
int dfs_memfile_resize(struct dfs_memfile *content, rt_size_t size);
/* RT_FIOFTRUNCATE. */
int dfs_memfile_truncate(struct dfs_fd *file, struct dfs_memfile *content, off_t length);

/* stat() of an entry without owner and dates. @type is S_IFxxx. */
void dfs_stat_fill(struct stat *st, rt_uint32_t type, rt_size_t size);

#ifdef __cplusplus
}
#endif

#endif
