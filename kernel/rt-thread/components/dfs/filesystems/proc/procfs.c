/* Copyright (c) 2022, Canaan Bright Sight Co., Ltd
 *
*/
#include <rtthread.h>
#include <rtdevice.h>

#include <dfs.h>
#include <dfs_fs.h>
#include <dfs_file.h>
#include <dfs_common.h>

#ifdef RT_USING_DFS_PROCFS
#ifdef RT_USING_PROC

/*
 * File operations
 */

int dfs_proc_fs_open(struct dfs_fd *file)
{
    rt_err_t result;
    rt_proc_entry_t entry;
    RT_ASSERT(file->fnode->ref_count > 0);

    if (file->fnode->ref_count > 1)
    {
        if ((file->flags & O_CREAT) && (file->flags & (O_EXCL | O_DIRECTORY)))
            return -EEXIST;
        if (file->fnode->type == FT_DIRECTORY)
        {
            if (!(file->flags & O_DIRECTORY))
                return -ENODEV;
            if ((file->flags & O_ACCMODE) != O_RDONLY)
                return -EISDIR;
        }
        else if (file->flags & O_DIRECTORY)
        {
            return -ENOTDIR;
        }
        file->pos = 0;
        return 0;
    }

    /* open root directory */
    if ((file->fnode->path[0] == '/') && (file->fnode->path[1] == '\0'))
    {
        if ((file->flags & O_CREAT) && (file->flags & (O_EXCL | O_DIRECTORY)))
            return -EEXIST;
        if (!(file->flags & O_DIRECTORY))
            return -ENODEV;
        if ((file->flags & O_ACCMODE) != O_RDONLY)
            return -EISDIR;
        file->fnode->type = FT_DIRECTORY;
        return 0;
    }

    if (file->flags & O_DIRECTORY)
    {
        return -ENOTDIR;
    }

    entry = rt_proc_entry_find(&file->fnode->path[1]);
    if (entry == RT_NULL)
    {
        return -ENODEV;
    }

    result = -EIO;
#ifdef RT_USING_POSIX
    if (entry->fops)
    {

        file->fnode->fops = entry->fops;
        file->fnode->data = (void *)entry;

        /* POSIX, as for devfs: later opens of this path call fops->open
         * from dfs_file_open(). */
        if (file->fnode->fops->open)
        {
            result = file->fnode->fops->open(file);
            if (result >= 0)
            {
                file->fnode->type = FT_DEVICE;
                return 0;
            }
            result = dfs_open_errno(result);
        }
    }
#endif

    file->fnode->data = RT_NULL;
    return result;
}

int dfs_proc_fs_close(struct dfs_fd *file)
{
    rt_proc_entry_t entry_id;

    RT_ASSERT(file != RT_NULL);
    RT_ASSERT(file->fnode->ref_count > 0);

    if (file->fnode->type == FT_DIRECTORY)
    {
        dfs_name_list_free(file);
        return 0;
    }

    if (file->fnode->ref_count > 1)
    {
        return 0;
    }

    entry_id = (rt_proc_entry_t)file->fnode->data;
    RT_ASSERT(entry_id != RT_NULL);
    file->fnode->data = RT_NULL;

    return RT_EOK;

}

/* Directories only (entries open with their own ops): rewinddir()/seekdir(). */
static int dfs_proc_fs_lseek(struct dfs_fd *file, off_t offset)
{
    if (file->fnode->type != FT_DIRECTORY)
        return -ESPIPE;
    return dfs_seek_any(file, offset);
}

static void proc_copy_names(struct dfs_fd *file, struct dfs_name_list *names)
{
    dfs_name_list_add_objects(names, RT_Object_Class_Proc, RT_NULL);
}

int dfs_proc_fs_getdents(struct dfs_fd *file, struct dirent *dirp, uint32_t count)
{
    return dfs_name_list_getdents(file, dirp, count, proc_copy_names);
}

static const struct dfs_file_ops _proc_fops =
{
    dfs_proc_fs_open,
    dfs_proc_fs_close,
    RT_NULL,                    
    RT_NULL,                    /* read */
    RT_NULL,                    /* write */
    RT_NULL,                    /* flush */
    dfs_proc_fs_lseek,          /* lseek */
    dfs_proc_fs_getdents,
    RT_NULL,
};

/*
 * File system operations
 */

int dfs_proc_fs_mount(struct dfs_filesystem *fs, unsigned long rwflag, const void *data)
{
    return RT_EOK;
}

int dfs_proc_fs_stat(struct dfs_filesystem *fs, const char *path, struct stat *st)
{
    /* stat root directory */
    if ((path[0] == '/') && (path[1] == '\0'))
        dfs_stat_fill(st, S_IFDIR, 0);
    else if (rt_proc_entry_find(&path[1]) != RT_NULL)
        dfs_stat_fill(st, S_IFREG, 0);
    else
        return -ENOENT;

    return RT_EOK;
}

static const struct dfs_filesystem_ops _proc_fs =
{
    "procfs",
    DFS_FS_FLAG_DEFAULT,
    &_proc_fops,

    dfs_proc_fs_mount,
    RT_NULL,
    RT_NULL,
    RT_NULL,

    RT_NULL,
    dfs_proc_fs_stat,
    RT_NULL,
};

int procfs_init(void)
{
    int ret = 0;
    ret = dfs_register(&_proc_fs);
    return 0;
}
#endif
#endif