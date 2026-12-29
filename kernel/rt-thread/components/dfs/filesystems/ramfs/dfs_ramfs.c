/*
 * Copyright (c) 2006-2018, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2013-04-15     Bernard      the first version
 * 2013-05-05     Bernard      remove CRC for ramfs persistence
 * 2013-05-22     Bernard      fix the no entry issue.
 */

#include <rtthread.h>
#include <dfs.h>
#include <dfs_fs.h>
#include <dfs_file.h>

#include "dfs_ramfs.h"

/* Guards the files of every ramfs. The functions named _locked are called with it. */
static struct rt_mutex ramfs_mutex;

static void ramfs_lock(void)
{
    rt_mutex_take(&ramfs_mutex, RT_WAITING_FOREVER);
}

static void ramfs_unlock(void)
{
    rt_mutex_release(&ramfs_mutex);
}

/* The name in a path: there are no folders, so all of it but the leading '/'. */
static const char *_file_name(const char *path)
{
    while (*path == '/')
        path ++;

    return path;
}

static struct ramfs_dirent *_find_locked(struct dfs_ramfs *ramfs, const char *path)
{
    const char *name = _file_name(path);
    struct ramfs_dirent *dirent;

    if (! *name) /* is root directory */
        return &(ramfs->root);

    for (dirent = rt_list_entry(ramfs->root.list.next, struct ramfs_dirent, list);
         dirent != &(ramfs->root);
         dirent = rt_list_entry(dirent->list.next, struct ramfs_dirent, list))
    {
        if (rt_strcmp(dirent->name, name) == 0)
            return dirent;
    }

    /* not found */
    return NULL;
}

/*
 * File operations
 */

static void *_realloc_locked(struct dfs_memfile *content, rt_size_t size)
{
    struct dfs_ramfs *ramfs = rt_container_of(content, struct ramfs_dirent, content)->fs;

    return rt_memheap_realloc(&(ramfs->memheap), content->data, size);
}

static int _create_locked(struct dfs_ramfs *ramfs, const char *path, struct ramfs_dirent **created)
{
    const char *name = _file_name(path);
    struct ramfs_dirent *dirent;

    if (rt_strlen(name) >= RAMFS_NAME_MAX)
        return -ENAMETOOLONG;

    dirent = (struct ramfs_dirent *)rt_memheap_alloc(&(ramfs->memheap), sizeof(struct ramfs_dirent));
    if (dirent == NULL)
        return -ENOMEM;

    rt_memset(dirent, 0, sizeof(struct ramfs_dirent));
    strcpy(dirent->name, name);
    rt_list_init(&(dirent->list));
    dirent->fs = ramfs;
    dirent->content.realloc = _realloc_locked;

    /* add to the root directory */
    rt_list_insert_after(&(ramfs->root.list), &(dirent->list));
    *created = dirent;

    return 0;
}

int dfs_ramfs_open(struct dfs_fd *file)
{
    struct dfs_ramfs *ramfs;
    struct ramfs_dirent *dirent;
    int result = 0;

    RT_ASSERT(file->fnode->ref_count > 0);
    if (file->fnode->ref_count > 1)
    {
        result = dfs_open_again(file);
        if (result < 0)
            return result;
        dirent = (struct ramfs_dirent *)file->fnode->data;
        ramfs_lock();
        dfs_memfile_open(file, &dirent->content);
        ramfs_unlock();
        return 0;
    }

    ramfs = (struct dfs_ramfs *)file->fnode->fs->data;
    RT_ASSERT(ramfs != NULL);

    ramfs_lock();
    dirent = _find_locked(ramfs, file->fnode->path);
    if (file->flags & O_DIRECTORY)
    {
        /* The root is the only directory. */
        if (file->flags & O_CREAT)
            result = (dirent != NULL) ? -EEXIST : -ENOSPC;
        else if (dirent == NULL)
            result = -ENOENT;
        else if (dirent != &(ramfs->root))
            result = -ENOTDIR;
        else if ((file->flags & O_ACCMODE) != O_RDONLY)
            result = -EISDIR;
        file->fnode->type = FT_DIRECTORY;
    }
    else
    {
        if (dirent == &(ramfs->root))
            result = -ENOENT;
        else if (dirent == NULL)
        {
            if (file->flags & O_CREAT)
                result = _create_locked(ramfs, file->fnode->path, &dirent);
            else
                result = -ENOENT;
        }
        else if ((file->flags & (O_CREAT | O_EXCL)) == (O_CREAT | O_EXCL))
            result = -EEXIST;
        file->fnode->type = FT_REGULAR;
    }

    if (result == 0)
    {
        dirent->opens ++;
        file->fnode->data = dirent;
        dfs_memfile_open(file, &dirent->content);
    }
    ramfs_unlock();

    return result;
}

int dfs_ramfs_close(struct dfs_fd *file)
{
    struct ramfs_dirent *dirent;

    if (file->fnode->type == FT_DIRECTORY)
        dfs_name_list_free(file);

    RT_ASSERT(file->fnode->ref_count > 0);
    if (file->fnode->ref_count > 1)
    {
        return 0;
    }

    dirent = (struct ramfs_dirent *)file->fnode->data;
    if (dirent != NULL)
    {
        ramfs_lock();
        dirent->opens --;
        ramfs_unlock();
    }
    file->fnode->data = NULL;

    return RT_EOK;
}

int dfs_ramfs_ioctl(struct dfs_fd *file, int cmd, void *args)
{
    struct ramfs_dirent *dirent = (struct ramfs_dirent *)file->fnode->data;
    int result;

    if (cmd != RT_FIOFTRUNCATE)
        return -EIO;
    if (args == NULL || file->fnode->type != FT_REGULAR)
        return -EINVAL;
    if ((file->flags & O_ACCMODE) == O_RDONLY)
        return -EBADF;

    ramfs_lock();
    result = dfs_memfile_truncate(file, &dirent->content, *(off_t *)args);
    ramfs_unlock();

    return result;
}

int dfs_ramfs_read(struct dfs_fd *file, void *buf, size_t count)
{
    struct ramfs_dirent *dirent = (struct ramfs_dirent *)file->fnode->data;
    int result;

    RT_ASSERT(dirent != NULL);
    if (file->fnode->type == FT_DIRECTORY || dirent == &(dirent->fs->root))
        return -EISDIR;

    ramfs_lock();
    result = dfs_memfile_read(file, &dirent->content, buf, count);
    ramfs_unlock();

    return result;
}

int dfs_ramfs_write(struct dfs_fd *fd, const void *buf, size_t count)
{
    struct ramfs_dirent *dirent = (struct ramfs_dirent *)fd->fnode->data;
    int result;

    RT_ASSERT(dirent != NULL);
    if (fd->fnode->type == FT_DIRECTORY || dirent == &(dirent->fs->root))
        return -EISDIR;

    ramfs_lock();
    result = dfs_memfile_write(fd, &dirent->content, buf, count);
    ramfs_unlock();

    return result;
}

static void _copy_names(struct dfs_fd *file, struct dfs_name_list *names)
{
    struct ramfs_dirent *dir = (struct ramfs_dirent *)file->fnode->data;
    rt_list_t *list;

    ramfs_lock();
    rt_list_for_each(list, &dir->list)
    {
        dfs_name_list_add(names, rt_list_entry(list, struct ramfs_dirent, list)->name, DT_REG);
    }
    ramfs_unlock();
}

int dfs_ramfs_getdents(struct dfs_fd *file,
                       struct dirent *dirp,
                       uint32_t    count)
{
    struct ramfs_dirent *dirent = (struct ramfs_dirent *)file->fnode->data;

    /* The root is the only directory. */
    if (dirent != &(dirent->fs->root))
        return -EINVAL;

    return dfs_name_list_getdents(file, dirp, count, _copy_names);
}

static const struct dfs_file_ops _ram_fops =
{
    dfs_ramfs_open,
    dfs_ramfs_close,
    dfs_ramfs_ioctl,
    dfs_ramfs_read,
    dfs_ramfs_write,
    dfs_flush_none,
    dfs_seek_any,
    dfs_ramfs_getdents,
};

/*
 * File system operations
 */

int dfs_ramfs_mount(struct dfs_filesystem *fs,
                    unsigned long          rwflag,
                    const void            *data)
{
    struct dfs_ramfs *ramfs;

    if (data == NULL)
        return -EIO;

    ramfs = (struct dfs_ramfs *)data;
    fs->data = ramfs;

    return RT_EOK;
}

int dfs_ramfs_unmount(struct dfs_filesystem *fs)
{
    struct dfs_ramfs *ramfs = (struct dfs_ramfs *)fs->data;
    struct ramfs_dirent *dirent;
    int result = RT_EOK;

    ramfs_lock();
    if (ramfs->root.opens != 0)
        result = -EBUSY;
    for (dirent = rt_list_entry(ramfs->root.list.next, struct ramfs_dirent, list);
         dirent != &(ramfs->root);
         dirent = rt_list_entry(dirent->list.next, struct ramfs_dirent, list))
    {
        if (dirent->opens != 0)
            result = -EBUSY;
    }
    ramfs_unlock();

    if (result == RT_EOK)
        fs->data = NULL;

    return result;
}

int dfs_ramfs_statfs(struct dfs_filesystem *fs, struct statfs *buf)
{
    struct dfs_ramfs *ramfs;

    ramfs = (struct dfs_ramfs *)fs->data;
    RT_ASSERT(ramfs != NULL);
    RT_ASSERT(buf != NULL);

    buf->f_bsize  = 512;
    buf->f_blocks = ramfs->memheap.pool_size / 512;
    buf->f_bfree  = ramfs->memheap.available_size / 512;

    return RT_EOK;
}

int dfs_ramfs_unlink(struct dfs_filesystem *fs, const char *path)
{
    struct dfs_ramfs *ramfs;
    struct ramfs_dirent *dirent;
    int result = RT_EOK;

    ramfs = (struct dfs_ramfs *)fs->data;
    RT_ASSERT(ramfs != NULL);

    ramfs_lock();
    dirent = _find_locked(ramfs, path);
    if (dirent == NULL)
        result = -ENOENT;
    else if (dirent == &(ramfs->root) || dirent->opens != 0)
        result = -EBUSY;
    else
    {
        rt_list_remove(&(dirent->list));
        dfs_memfile_resize(&dirent->content, 0);
        rt_memheap_free(dirent);
    }
    ramfs_unlock();

    return result;
}

int dfs_ramfs_stat(struct dfs_filesystem *fs,
                   const char            *path,
                   struct stat           *st)
{
    struct ramfs_dirent *dirent;
    struct dfs_ramfs *ramfs;

    ramfs = (struct dfs_ramfs *)fs->data;

    ramfs_lock();
    dirent = _find_locked(ramfs, path);
    if (dirent == NULL)
    {
        ramfs_unlock();
        return -ENOENT;
    }

    dfs_stat_fill(st, dirent == &(ramfs->root) ? S_IFDIR : S_IFREG, dirent->content.size);
    ramfs_unlock();

    return RT_EOK;
}

/* @open: or an open file is busy. */
static int _rename(struct dfs_filesystem *fs, const char *oldpath,
                   const char *newpath, rt_bool_t open)
{
    struct ramfs_dirent *dirent;
    struct dfs_ramfs *ramfs;
    int result = RT_EOK;

    ramfs = (struct dfs_ramfs *)fs->data;
    RT_ASSERT(ramfs != NULL);

    /* The mount point itself: DFS has no path below it. */
    if (oldpath == NULL || newpath == NULL)
        return -EBUSY;

    ramfs_lock();
    dirent = _find_locked(ramfs, oldpath);
    if (dirent == NULL)
        result = -ENOENT;
    else if (dirent == &(ramfs->root) || (dirent->opens != 0 && !open))
        result = -EBUSY;
    else if (_find_locked(ramfs, newpath) != NULL)
        result = -EEXIST;
    else if (rt_strlen(_file_name(newpath)) >= RAMFS_NAME_MAX)
        result = -ENAMETOOLONG;
    else
        strcpy(dirent->name, _file_name(newpath));
    ramfs_unlock();

    return result;
}

int dfs_ramfs_rename(struct dfs_filesystem *fs,
                     const char            *oldpath,
                     const char            *newpath)
{
    return _rename(fs, oldpath, newpath, RT_FALSE);
}

static int dfs_ramfs_rename_open(struct dfs_filesystem *fs, struct dfs_fnode *fnode,
                                 const char *newpath)
{
    return _rename(fs, fnode->path, newpath, RT_TRUE);
}

static const struct dfs_filesystem_ops _ramfs =
{
    "ram",
    DFS_FS_FLAG_DEFAULT | DFS_FS_FLAG_LSEEK_POS,
    &_ram_fops,

    dfs_ramfs_mount,
    dfs_ramfs_unmount,
    NULL, /* mkfs */
    dfs_ramfs_statfs,

    dfs_ramfs_unlink,
    dfs_ramfs_stat,
    dfs_ramfs_rename,
    dfs_ramfs_rename_open,
};

int dfs_ramfs_init(void)
{
    rt_mutex_init(&ramfs_mutex, "ramfs", RT_IPC_FLAG_PRIO);

    /* register ram file system */
    dfs_register(&_ramfs);

    return 0;
}
INIT_COMPONENT_EXPORT(dfs_ramfs_init);

struct dfs_ramfs *dfs_ramfs_create(rt_uint8_t *pool, rt_size_t size)
{
    struct dfs_ramfs *ramfs;
    rt_uint8_t *data_ptr;
    rt_err_t result;

    size  = RT_ALIGN_DOWN(size, RT_ALIGN_SIZE);
    ramfs = (struct dfs_ramfs *)pool;

    data_ptr = (rt_uint8_t *)(ramfs + 1);
    size = size - sizeof(struct dfs_ramfs);
    size = RT_ALIGN_DOWN(size, RT_ALIGN_SIZE);

    result = rt_memheap_init(&ramfs->memheap, "ramfs", data_ptr, size);
    if (result != RT_EOK)
        return NULL;
    /* Detach this memheap and its lock from the system: the pool belongs to
     * the caller, who may free it after the unmount. */
    rt_object_detach((rt_object_t) & (ramfs->memheap));
    rt_object_detach((rt_object_t) & (ramfs->memheap.lock));

    /* initialize ramfs object */
    ramfs->magic = RAMFS_MAGIC;
    ramfs->memheap.parent.type = RT_Object_Class_MemHeap | RT_Object_Class_Static;
    ramfs->memheap.lock.parent.parent.type = RT_Object_Class_Semaphore | RT_Object_Class_Static;

    /* initialize root directory */
    memset(&(ramfs->root), 0x00, sizeof(ramfs->root));
    rt_list_init(&(ramfs->root.list));
    strcpy(ramfs->root.name, ".");
    ramfs->root.fs = ramfs;

    return ramfs;
}

