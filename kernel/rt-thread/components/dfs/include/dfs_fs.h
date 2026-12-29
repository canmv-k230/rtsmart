/*
 * Copyright (c) 2006-2018, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2005-02-22     Bernard      The first version.
 */

#ifndef __DFS_FS_H__
#define __DFS_FS_H__

#include <dfs.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Pre-declaration */
struct dfs_filesystem;
struct dfs_fnode;
struct dfs_fd;

/* File system operations */
struct dfs_filesystem_ops
{
    char *name;
    uint32_t flags;      /* flags for file system operations */

    /* operations for file */
    const struct dfs_file_ops *fops;

    /* mount and unmount file system */
    int (*mount)    (struct dfs_filesystem *fs, unsigned long rwflag, const void *data);
    int (*unmount)  (struct dfs_filesystem *fs);

    /* make a file system */
    int (*mkfs)     (rt_device_t dev_id, const char *fs_name);
    int (*statfs)   (struct dfs_filesystem *fs, struct statfs *buf);

    int (*unlink)   (struct dfs_filesystem *fs, const char *pathname);
    int (*stat)     (struct dfs_filesystem *fs, const char *filename, struct stat *buf);
    int (*rename)   (struct dfs_filesystem *fs, const char *oldpath, const char *newpath);

    /* As rename() of an open file, which stays usable: @fnode, now at
     * fnode->path. Without it, rename() does that. No open or close of the file
     * runs meanwhile, but reads and writes may. */
    int (*rename_open)(struct dfs_filesystem *fs, struct dfs_fnode *fnode, const char *newpath);
};

/* Mounted file system */
struct dfs_filesystem
{
    rt_device_t dev_id;     /* Attached device */

    char *path;             /* File system mount point */
    const struct dfs_filesystem_ops *ops; /* Operations for file system type */

    void *data;             /* Specific file system data */
    rt_bool_t mounting;     /* Table slot reserved, mount callback not finished */
    rt_bool_t unmounting;   /* Not found any more, unmount waits for users to be 0 */
    rt_uint32_t users;      /* Operations in progress, see dfs_filesystem_get() */
    rt_uint32_t id;         /* Number of this mount, as a slot is used again. Not 0 */
};

/* file system partition table */
struct dfs_partition
{
    uint8_t type;        /* file system type */
    off_t  offset;       /* partition start offset */
    size_t size;         /* partition size */
    rt_sem_t lock;
};

/* mount table */
struct dfs_mount_tbl
{
    const char   *device_name;
    const char   *path;
    const char   *filesystemtype;
    unsigned long rwflag;
    const void   *data;
};

int dfs_register(const struct dfs_filesystem_ops *ops);
struct dfs_filesystem *dfs_filesystem_lookup(const char *path);
/* As dfs_filesystem_lookup(), and keeps the file system mounted until _put(). */
struct dfs_filesystem *dfs_filesystem_get(const char *path);
/* The same for a file system known from before. RT_FALSE if mount id is gone. */
rt_bool_t dfs_filesystem_hold(struct dfs_filesystem *fs, rt_uint32_t id);
/* RT_TRUE once mount id of fs is unmounted. Not yet during that: it can fail. */
rt_bool_t dfs_filesystem_gone(struct dfs_filesystem *fs, rt_uint32_t id);
void dfs_filesystem_put(struct dfs_filesystem *fs);
const char *dfs_filesystem_get_mounted_path(struct rt_device *device);
/* RT_TRUE if device is referenced by any filesystem_table entry (including mounting/unmounting). */
rt_bool_t dfs_filesystem_device_busy(struct rt_device *device);
/* RT_TRUE if another filesystem is mounted (or mounting) inside @path. */
rt_bool_t dfs_filesystem_has_submount(const char *path);

int dfs_filesystem_get_partition(struct dfs_partition *part,
                                 uint8_t         *buf,
                                 uint32_t        pindex);

int dfs_mount(const char *device_name,
              const char *path,
              const char *filesystemtype,
              unsigned long rwflag,
              const void *data);
int dfs_unmount(const char *specialfile);

int dfs_mkfs(const char *fs_name, const char *device_name);
int dfs_statfs(const char *path, struct statfs *buffer);
int dfs_mount_device(rt_device_t dev);
int dfs_unmount_device(rt_device_t dev);

#ifdef __cplusplus
}
#endif

#endif
