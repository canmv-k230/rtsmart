/*
 * Copyright (c) 2006-2018, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* Mapped files, see dfs_mmap.c. */

#ifndef __DFS_MMAP_H__
#define __DFS_MMAP_H__

#include <dfs.h>
#include <dfs_file.h>

#ifdef __cplusplus
extern "C" {
#endif

struct dfs_map;

#ifdef RT_USING_USERSPACE

/*
 * For whoever maps the pages. Pages are counted from the start of the file.
 */

/* Loads @count pages from page @first on. With 0 the caller gets their kernel
 * addresses in *@pages, to be freed with rt_free(), a reference on each page
 * and one on *@map. @writable: what is written to the pages goes to the file.
 *
 * -ENXIO if the range goes past the last page of the file, and mmap() fails with
 * it. POSIX allows that, but Linux maps such a range. A program that maps more
 * than the file holds, to let it grow later, has to call ftruncate() first. */
int dfs_map_open(struct dfs_fd *file, off_t first, size_t count, rt_bool_t writable,
                 struct dfs_map **map, void ***pages);
/* One more reference, for a part that is split off or a copy of the mapping. */
void dfs_map_ref(struct dfs_map *map);
void dfs_map_put(struct dfs_map *map);
/* Writes changed pages back; @flush: also what the file system keeps back. */
int dfs_map_sync(struct dfs_map *map, size_t first, size_t count, rt_bool_t flush);
/* For pages that are not mapped any more, without their references: writes them
 * back and drops the reference on @map. Not under a lock, it writes files. */
void dfs_map_close(struct dfs_map *map, size_t first, size_t count);

/*
 * For dfs_file.c, which reads, writes and resizes mapped files.
 */

/* The backend's read and write, with the pages kept in step. */
int dfs_map_read(struct dfs_fd *file, void *buf, size_t len);
int dfs_map_write(struct dfs_fd *file, const void *buf, size_t len);
/* Around what changes the size in another way. */
struct dfs_map *dfs_map_begin_resize(struct dfs_fnode *fnode, size_t *old_size);
void dfs_map_end_resize(struct dfs_fnode *fnode, struct dfs_map *map, size_t old_size);
/* Writes back all pages of a file. */
int dfs_map_flush(struct dfs_fnode *fnode);

#else

#define dfs_map_read(file, buf, len)    ((file)->fnode->fops->read(file, buf, len))
#define dfs_map_write(file, buf, len)   ((file)->fnode->fops->write(file, buf, len))
#define dfs_map_begin_resize(fnode, old_size)       ((void)(old_size), (struct dfs_map *)RT_NULL)
#define dfs_map_end_resize(fnode, map, old_size)    ((void)(map), (void)(old_size))
#define dfs_map_flush(fnode)            (0)

#endif /* RT_USING_USERSPACE */

#ifdef __cplusplus
}
#endif

#endif
