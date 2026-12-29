/*
 * Copyright (c) 2006-2018, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2022-10-24     flybreak     the first version
 */

#include <rtthread.h>
#include <dfs.h>
#include <dfs_fs.h>
#include <dfs_file.h>

#include "dfs_tmpfs.h"

#define DBG_TAG              "tmpfs"
#define DBG_LVL              DBG_INFO
#include <rtdbg.h>

/* Guards the tree, the files' data and the open counts of every tmpfs mount. One
 * for all: a mount's own lock could be freed by an unmount while the last close
 * still releases it. */
static struct rt_mutex tmpfs_mutex;

static void tmpfs_lock(void)
{
    rt_mutex_take(&tmpfs_mutex, RT_WAITING_FOREVER);
}

static void tmpfs_unlock(void)
{
    rt_mutex_release(&tmpfs_mutex);
}

/* The functions named _locked are called with the lock held. */

/* The entry that the first len characters of path name, NULL if there is none. */
static struct tmpfs_file *_find_locked(struct tmpfs_sb *superblock, const char *path, rt_size_t len)
{
    struct tmpfs_file *file = &superblock->root;
    const char *end = path + len;

    while (file != NULL)
    {
        struct tmpfs_file *child = NULL;
        const char *name;
        rt_size_t name_len;
        rt_list_t *list;

        while (path < end && *path == '/')
            path ++;
        if (path == end)
            return file;

        name = path;
        while (path < end && *path != '/')
            path ++;
        name_len = path - name;

        rt_list_for_each(list, &file->subdirs)
        {
            struct tmpfs_file *entry = rt_list_entry(list, struct tmpfs_file, sibling);

            if (strlen(entry->name) == name_len && memcmp(entry->name, name, name_len) == 0)
            {
                child = entry;
                break;
            }
        }
        file = child;
    }

    return NULL;
}

/* The directory a new entry at path goes into, and the entry's name. */
static int _find_parent_locked(struct tmpfs_sb *superblock, const char *path,
                               struct tmpfs_file **parent, const char **name)
{
    const char *slash = strrchr(path, '/');

    if (slash == NULL || slash[1] == '\0')
        return -ENOENT;
    if (strlen(slash + 1) >= TMPFS_NAME_MAX)
        return -ENAMETOOLONG;

    *parent = _find_locked(superblock, path, slash - path);
    if (*parent == NULL)
        return -ENOENT;
    if ((*parent)->type != TMPFS_TYPE_DIR)
        return -ENOTDIR;
    *name = slash + 1;

    return 0;
}

/*
 * File operations
 */

static void *_realloc_locked(struct dfs_memfile *content, rt_size_t size)
{
    struct tmpfs_sb *superblock = rt_container_of(content, struct tmpfs_file, content)->sb;
    void *data = rt_realloc(content->data, size);

    if (data != NULL || size == 0)
        superblock->df_size = superblock->df_size - content->size + size;

    return data;
}

static int _create_locked(struct tmpfs_sb *superblock, const char *path,
                          rt_uint32_t type, struct tmpfs_file **created)
{
    struct tmpfs_file *d_file, *p_file;
    const char *name;
    int result;

    result = _find_parent_locked(superblock, path, &p_file, &name);
    if (result < 0)
        return result;

    d_file = (struct tmpfs_file *)rt_calloc(1, sizeof(struct tmpfs_file));
    if (d_file == NULL)
        return -ENOMEM;

    strcpy(d_file->name, name);
    rt_list_init(&(d_file->subdirs));
    rt_list_init(&(d_file->sibling));
    d_file->sb   = superblock;
    d_file->type = type;
    d_file->content.realloc = _realloc_locked;

    superblock->df_size += sizeof(struct tmpfs_file);
    rt_list_insert_after(&(p_file->subdirs), &(d_file->sibling));
    *created = d_file;

    return 0;
}

/* An open of a path that is open already: DFS shares the fnode. */
static int _open_again(struct dfs_fd *file)
{
    struct tmpfs_file *d_file = (struct tmpfs_file *)file->fnode->data;

    /* The path exists (it is open). */
    if ((file->flags & O_CREAT) && (file->flags & (O_EXCL | O_DIRECTORY)))
        return -EEXIST;
    if (file->fnode->type == FT_DIRECTORY)
    {
        if ((file->flags & O_ACCMODE) != O_RDONLY)
            return -EISDIR;
    }
    else if (file->flags & O_DIRECTORY)
        return -ENOTDIR;

    tmpfs_lock();
    dfs_memfile_open(file, &d_file->content);
    tmpfs_unlock();

    return 0;
}

int dfs_tmpfs_open(struct dfs_fd *file)
{
    struct tmpfs_sb *superblock;
    struct tmpfs_file *d_file;
    const char *path = file->fnode->path;
    int result = 0;

    RT_ASSERT(file->fnode->ref_count > 0);
    if (file->fnode->ref_count > 1)
    {
        return _open_again(file);
    }

    superblock = (struct tmpfs_sb *)file->fnode->fs->data;
    RT_ASSERT(superblock != NULL);

    tmpfs_lock();

    d_file = _find_locked(superblock, path, strlen(path));
    if (d_file == NULL)
    {
        if (file->flags & O_CREAT)
        {
            if ((file->flags & O_DIRECTORY) && (file->flags & O_ACCMODE) != O_RDONLY)
                result = -EISDIR;
            else
                result = _create_locked(superblock, path,
                                        (file->flags & O_DIRECTORY) ? TMPFS_TYPE_DIR : TMPFS_TYPE_FILE,
                                        &d_file);
        }
        else
            result = -ENOENT;
    }
    /* O_CREAT|O_EXCL fails on an existing path; so does mkdir()
     * (O_CREAT|O_DIRECTORY, which open() itself never passes). */
    else if ((file->flags & O_CREAT) && (file->flags & (O_EXCL | O_DIRECTORY)))
        result = -EEXIST;
    if (result < 0)
        goto __exit;

    /* A directory opens read-only without O_DIRECTORY too, as POSIX has it. */
    if (d_file->type == TMPFS_TYPE_DIR)
    {
        if ((file->flags & O_ACCMODE) != O_RDONLY)
        {
            result = -EISDIR;
            goto __exit;
        }
        file->fnode->type = FT_DIRECTORY;
    }
    else
    {
        if (file->flags & O_DIRECTORY)
        {
            result = -ENOTDIR;
            goto __exit;
        }
        file->fnode->type = FT_REGULAR;
    }

    /* From here on it is not deleted, until the last close. */
    d_file->opens ++;
    superblock->opens ++;
    file->fnode->data = d_file;
    dfs_memfile_open(file, &d_file->content);

__exit:
    tmpfs_unlock();

    return result;
}

int dfs_tmpfs_close(struct dfs_fd *file)
{
    struct tmpfs_file *d_file;

    if (file->fnode->type == FT_DIRECTORY)
        dfs_name_list_free(file);

    RT_ASSERT(file->fnode->ref_count > 0);
    if (file->fnode->ref_count > 1)
    {
        return 0;
    }

    d_file = (struct tmpfs_file *)file->fnode->data;
    if (d_file != NULL)
    {
        tmpfs_lock();
        d_file->opens --;
        d_file->sb->opens --;
        tmpfs_unlock();
    }
    file->fnode->data = NULL;

    return RT_EOK;
}

int dfs_tmpfs_ioctl(struct dfs_fd *file, int cmd, void *args)
{
    struct tmpfs_file *d_file = (struct tmpfs_file *)file->fnode->data;
    int result;

    RT_ASSERT(d_file != NULL);

    if (cmd != RT_FIOFTRUNCATE)
        return -EIO;
    if (args == NULL || d_file->type != TMPFS_TYPE_FILE)
        return -EINVAL;
    if ((file->flags & O_ACCMODE) == O_RDONLY)
        return -EBADF;

    tmpfs_lock();
    result = dfs_memfile_truncate(file, &d_file->content, *(off_t *)args);
    tmpfs_unlock();

    return result;
}

int dfs_tmpfs_read(struct dfs_fd *file, void *buf, size_t count)
{
    struct tmpfs_file *d_file = (struct tmpfs_file *)file->fnode->data;
    int result;

    RT_ASSERT(d_file != NULL);
    if (file->fnode->type == FT_DIRECTORY || d_file->type == TMPFS_TYPE_DIR)
        return -EISDIR;

    tmpfs_lock();
    result = dfs_memfile_read(file, &d_file->content, buf, count);
    tmpfs_unlock();

    return result;
}

int dfs_tmpfs_write(struct dfs_fd *fd, const void *buf, size_t count)
{
    struct tmpfs_file *d_file = (struct tmpfs_file *)fd->fnode->data;
    int result;

    RT_ASSERT(d_file != NULL);
    if (fd->fnode->type == FT_DIRECTORY || d_file->type == TMPFS_TYPE_DIR)
        return -EISDIR;

    tmpfs_lock();
    result = dfs_memfile_write(fd, &d_file->content, buf, count);
    tmpfs_unlock();

    return result;
}

static void _copy_names(struct dfs_fd *file, struct dfs_name_list *names)
{
    struct tmpfs_file *d_file = (struct tmpfs_file *)file->fnode->data;
    rt_list_t *list;

    RT_ASSERT(d_file != NULL);

    tmpfs_lock();
    rt_list_for_each(list, &d_file->subdirs)
    {
        struct tmpfs_file *entry = rt_list_entry(list, struct tmpfs_file, sibling);

        dfs_name_list_add(names, entry->name, entry->type == TMPFS_TYPE_DIR ? DT_DIR : DT_REG);
    }
    tmpfs_unlock();
}

int dfs_tmpfs_getdents(struct dfs_fd *file,
                       struct dirent *dirp,
                       uint32_t    count)
{
    return dfs_name_list_getdents(file, dirp, count, _copy_names);
}

static const struct dfs_file_ops _tmp_fops =
{
    dfs_tmpfs_open,
    dfs_tmpfs_close,
    dfs_tmpfs_ioctl,
    dfs_tmpfs_read,
    dfs_tmpfs_write,
    dfs_flush_none,
    dfs_seek_any,
    dfs_tmpfs_getdents,
};

/*
 * File system operations
 */

static void _free_subdir_locked(struct tmpfs_file *dfile)
{
    struct tmpfs_file *file;
    rt_list_t *list, *temp_list;

    RT_ASSERT(dfile->type == TMPFS_TYPE_DIR);

    rt_list_for_each_safe(list, temp_list, &dfile->subdirs)
    {
        file = rt_list_entry(list, struct tmpfs_file, sibling);
        if (file->type == TMPFS_TYPE_DIR)
        {
            _free_subdir_locked(file);
        }
        rt_free(file->content.data);
        rt_list_remove(&(file->sibling));
        rt_free(file);
    }
}

int dfs_tmpfs_mount(struct dfs_filesystem *fs,
                    unsigned long          rwflag,
                    const void            *data)
{
    struct tmpfs_sb *superblock;

    superblock = rt_calloc(1, sizeof(struct tmpfs_sb));
    if (superblock == NULL)
        return -ENOMEM;
    superblock->df_size = sizeof(struct tmpfs_sb);
    superblock->magic = TMPFS_MAGIC;
    rt_list_init(&superblock->sibling);

    superblock->root.name[0] = '/';
    superblock->root.sb = superblock;
    superblock->root.type = TMPFS_TYPE_DIR;
    rt_list_init(&superblock->root.sibling);
    rt_list_init(&superblock->root.subdirs);

    fs->data = superblock;

    return RT_EOK;
}

int dfs_tmpfs_unmount(struct dfs_filesystem *fs)
{
    struct tmpfs_sb *superblock;

    superblock = (struct tmpfs_sb *)fs->data;
    RT_ASSERT(superblock != NULL);

    tmpfs_lock();
    if (superblock->opens != 0)
    {
        tmpfs_unlock();
        return -EBUSY;
    }
    _free_subdir_locked(&(superblock->root));
    tmpfs_unlock();
    rt_free(superblock);

    fs->data = NULL;

    return RT_EOK;
}

int dfs_tmpfs_statfs(struct dfs_filesystem *fs, struct statfs *buf)
{
    struct tmpfs_sb *superblock;

    superblock = (struct tmpfs_sb *)fs->data;
    RT_ASSERT(superblock != NULL);
    RT_ASSERT(buf != NULL);

    buf->f_bsize  = 512;
    tmpfs_lock();
    buf->f_blocks = (superblock->df_size + 511) / 512;
    tmpfs_unlock();
    buf->f_bfree  = 1;

    return RT_EOK;
}

int dfs_tmpfs_unlink(struct dfs_filesystem *fs, const char *path)
{
    struct tmpfs_sb *superblock;
    struct tmpfs_file *d_file;
    int result = RT_EOK;

    superblock = (struct tmpfs_sb *)fs->data;
    RT_ASSERT(superblock != NULL);

    tmpfs_lock();
    d_file = _find_locked(superblock, path, strlen(path));
    if (d_file == NULL)
        result = -ENOENT;
    else if (d_file == &superblock->root || d_file->opens != 0)
        result = -EBUSY;
    else if (!rt_list_isempty(&(d_file->subdirs)))
        result = -ENOTEMPTY;
    else
    {
        dfs_memfile_resize(&d_file->content, 0);
        superblock->df_size -= sizeof(struct tmpfs_file);
        rt_list_remove(&(d_file->sibling));
        rt_free(d_file);
    }
    tmpfs_unlock();

    return result;
}

int dfs_tmpfs_stat(struct dfs_filesystem *fs,
                   const char            *path,
                   struct stat           *st)
{
    struct tmpfs_file *d_file;
    struct tmpfs_sb *superblock;

    superblock = (struct tmpfs_sb *)fs->data;

    tmpfs_lock();
    d_file = _find_locked(superblock, path, strlen(path));
    if (d_file == NULL)
    {
        tmpfs_unlock();
        return -ENOENT;
    }

    dfs_stat_fill(st, d_file->type == TMPFS_TYPE_DIR ? S_IFDIR : S_IFREG, d_file->content.size);
    tmpfs_unlock();

    return RT_EOK;
}

/* @open: or an open file is busy. */
static int _rename(struct dfs_filesystem *fs, const char *oldpath,
                   const char *newpath, rt_bool_t open)
{
    struct tmpfs_file *d_file, *p_file;
    struct tmpfs_sb *superblock;
    const char *name;
    int result = RT_EOK;

    superblock = (struct tmpfs_sb *)fs->data;
    RT_ASSERT(superblock != NULL);

    /* The mount point itself: DFS has no path below it. */
    if (oldpath == NULL || newpath == NULL)
        return -EBUSY;

    tmpfs_lock();
    d_file = _find_locked(superblock, oldpath, strlen(oldpath));
    if (d_file == NULL)
        result = -ENOENT;
    else if (d_file == &superblock->root || (d_file->opens != 0 && !open))
        result = -EBUSY;
    else if (_find_locked(superblock, newpath, strlen(newpath)) != NULL)
        result = -EEXIST;
    /* A directory cannot go below itself. */
    else if (strncmp(newpath, oldpath, strlen(oldpath)) == 0 && newpath[strlen(oldpath)] == '/')
        result = -EINVAL;
    else
        result = _find_parent_locked(superblock, newpath, &p_file, &name);

    if (result == RT_EOK)
    {
        strcpy(d_file->name, name);
        rt_list_remove(&(d_file->sibling));
        rt_list_insert_after(&(p_file->subdirs), &(d_file->sibling));
    }
    tmpfs_unlock();

    return result;
}

int dfs_tmpfs_rename(struct dfs_filesystem *fs,
                     const char            *oldpath,
                     const char            *newpath)
{
    return _rename(fs, oldpath, newpath, RT_FALSE);
}

static int dfs_tmpfs_rename_open(struct dfs_filesystem *fs, struct dfs_fnode *fnode,
                                 const char *newpath)
{
    return _rename(fs, fnode->path, newpath, RT_TRUE);
}

static const struct dfs_filesystem_ops _tmpfs =
{
    "tmp",
    DFS_FS_FLAG_DEFAULT | DFS_FS_FLAG_LSEEK_POS,
    &_tmp_fops,

    dfs_tmpfs_mount,
    dfs_tmpfs_unmount,
    NULL, /* mkfs */
    dfs_tmpfs_statfs,

    dfs_tmpfs_unlink,
    dfs_tmpfs_stat,
    dfs_tmpfs_rename,
    dfs_tmpfs_rename_open,
};

int dfs_tmpfs_init(void)
{
    rt_mutex_init(&tmpfs_mutex, "tmpfs", RT_IPC_FLAG_PRIO);

    /* register tmp file system */
    dfs_register(&_tmpfs);

    return 0;
}
INIT_COMPONENT_EXPORT(dfs_tmpfs_init);
