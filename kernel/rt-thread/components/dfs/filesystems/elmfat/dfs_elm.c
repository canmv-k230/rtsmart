/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2008-02-22     QiuYi        The first version.
 * 2011-10-08     Bernard      fixed the block size in statfs.
 * 2011-11-23     Bernard      fixed the rename issue.
 * 2012-07-26     aozima       implement ff_memalloc and ff_memfree.
 * 2012-12-19     Bernard      fixed the O_APPEND and lseek issue.
 * 2013-03-01     aozima       fixed the stat(st_mtime) issue.
 * 2014-01-26     Bernard      Check the sector size before mount.
 * 2017-02-13     Hichard      Update Fatfs version to 0.12b, support exFAT.
 * 2017-04-11     Bernard      fix the st_blksize issue.
 * 2017-05-26     Urey         fix f_mount error when mount more fats
 */

#include <rtthread.h>
#include "ffconf.h"
#include "ff.h"
#include <limits.h>
#include <string.h>
#include <time.h>

/* ELM FatFs provide a DIR struct */
#define HAVE_DIR_STRUCTURE

#include <dfs_fs.h>
#include <dfs_file.h>
#include <dfs_common.h>

static rt_device_t disk[_VOLUMES] = {0};
static struct rt_mutex disk_lock;

/* FatFs deliberately forbids a second FIL beside a writer. Keep one FIL
 * per DFS inode instead; independent DFS positions are applied under this
 * mutex before every operation, including append. Its cache and size then
 * remain coherent for every descriptor without disabling FatFs locking. */
struct elm_file
{
    FIL fil; /* first: existing helpers consume a FIL pointer */
    struct rt_mutex lock;
};

static int elm_result_to_dfs(FRESULT result)
{
    /* Negative errnos for user space; unlisted codes were -1 (EPERM there),
     * and FR_INVALID_OBJECT read as EEXIST. */
    switch (result)
    {
    case FR_OK:
        return RT_EOK;

    case FR_NO_FILE:
    case FR_NO_PATH:
    case FR_NO_FILESYSTEM:
        return -ENOENT;

    case FR_INVALID_NAME:
    case FR_MKFS_ABORTED:
    case FR_INVALID_PARAMETER:
        return -EINVAL;

    case FR_EXIST:
        return -EEXIST;

    case FR_INVALID_OBJECT:
        return -EBADF;

    case FR_DISK_ERR:
    case FR_NOT_READY:
    case FR_INT_ERR:
        return -EIO;

    case FR_WRITE_PROTECTED:
        return -EROFS;

    case FR_DENIED:
        /* A read-only file opened for writing, a full directory, or a
         * directory that is not empty (dfs_elm_unlink() tells that one). */
        return -EACCES;

    case FR_INVALID_DRIVE:
    case FR_NOT_ENABLED:
        return -ENODEV;

    case FR_TIMEOUT:
    case FR_LOCKED:
        return -EBUSY;

    case FR_NOT_ENOUGH_CORE:
        return -ENOMEM;

    case FR_TOO_MANY_OPEN_FILES:
        return -EMFILE;

    default:
        return -EIO;
    }
}

/*
 * File operations
 */

static void elm_lock(struct dfs_fd *file)
{
    rt_mutex_take(&((struct elm_file *)file->data)->lock, RT_WAITING_FOREVER);
}

static void elm_unlock(struct dfs_fd *file)
{
    rt_mutex_release(&((struct elm_file *)file->data)->lock);
}

int dfs_elm_open(struct dfs_fd *file)
{
    FIL *fd;
    BYTE mode;
    FRESULT result;
    char *drivers_fn;

#if (_VOLUMES > 1)
    int vol;
    struct dfs_filesystem *fs = file->fnode->fs;
    extern int elm_get_vol(FATFS * fat);

    RT_ASSERT(file->fnode->ref_count > 0);
    // if (file->fnode->ref_count > 1)
    // {
    //     if (file->fnode->type == FT_DIRECTORY
    //             && !(file->flags & O_DIRECTORY))
    //     {
    //         return -ENOENT;
    //     }
    //     file->pos = 0;
    //     return 0;
    // }

    if (fs == NULL)
    {
        return -ENOENT;
    }

    /* add path for ELM FatFS driver support */
    vol = elm_get_vol((FATFS *)fs->data);
    if (vol < 0)
    {
        return -ENOENT;
    }
    drivers_fn = (char *)rt_malloc(rt_strlen(file->fnode->path) + 4);
    if (drivers_fn == RT_NULL)
    {
        return -ENOMEM;
    }

    rt_snprintf(drivers_fn, rt_strlen(file->fnode->path) + 4, "%d:%s", vol, file->fnode->path);
#else
    drivers_fn = file->fnode->path;
#endif

    int as_dir = (file->flags & O_DIRECTORY) != 0 || !strcmp(file->fnode->path, "/");

open_dir:
    if (as_dir)
    {
        DIR *dir;

        if ((file->flags & (O_CREAT | O_EXCL)) == (O_CREAT | O_EXCL) &&
            !(file->flags & O_DIRECTORY))
        {
#if _VOLUMES > 1
            rt_free(drivers_fn);
#endif
            return -EEXIST;
        }
        if ((file->flags & O_CREAT) && (file->flags & (O_EXCL | O_DIRECTORY)) &&
            !strcmp(file->fnode->path, "/"))
        {
#if _VOLUMES > 1
            rt_free(drivers_fn);
#endif
            return -EEXIST;
        }
        if ((file->flags & O_ACCMODE) != O_RDONLY)
        {
#if _VOLUMES > 1
            rt_free(drivers_fn);
#endif
            return -EISDIR;
        }

        if ((file->flags & O_CREAT) && (file->flags & O_DIRECTORY))
        {
            result = f_mkdir(drivers_fn);
            if (result != FR_OK)
            {
#if _VOLUMES > 1
                rt_free(drivers_fn);
#endif
                return elm_result_to_dfs(result);
            }
        }

        /* open directory */
        dir = (DIR *)rt_malloc(sizeof(DIR));
        if (dir == RT_NULL)
        {
#if _VOLUMES > 1
            rt_free(drivers_fn);
#endif
            return -ENOMEM;
        }

        result = f_opendir(dir, drivers_fn);
        if (result == FR_NO_PATH || result == FR_NO_FILE)
        {
            FILINFO fno;

            /* O_DIRECTORY of a file: ENOTDIR, not ENOENT. */
            if (f_stat(drivers_fn, &fno) == FR_OK && !(fno.fattrib & AM_DIR))
            {
#if _VOLUMES > 1
                rt_free(drivers_fn);
#endif
                rt_free(dir);
                return -ENOTDIR;
            }
        }
#if _VOLUMES > 1
        rt_free(drivers_fn);
#endif
        if (result != FR_OK)
        {
            rt_free(dir);
            return elm_result_to_dfs(result);
        }

        file->data = dir;
        file->fnode->type = FT_DIRECTORY;
        return RT_EOK;
    }
    else
    {
        mode = FA_READ;

        if (file->flags & O_WRONLY)
        {
            mode |= FA_WRITE;
        }
        if ((file->flags & O_ACCMODE) & O_RDWR)
        {
            mode |= FA_WRITE;
        }
        /* POSIX: only O_CREAT creates. O_EXCL and O_TRUNC used to create the
         * file on their own (FA_CREATE_NEW/FA_CREATE_ALWAYS). */
        if (file->flags & O_CREAT)
        {
            if (file->flags & O_EXCL)
                mode |= FA_CREATE_NEW;      /* fails if it exists */
            else if ((file->flags & O_TRUNC) && (mode & FA_WRITE))
                mode |= FA_CREATE_ALWAYS;   /* created or truncated */
            else
                mode |= FA_OPEN_ALWAYS;
        }

        if (file->fnode->data)
        {
            struct elm_file *shared = file->fnode->data;
            fd = &shared->fil;
#if _VOLUMES > 1
            rt_free(drivers_fn);
#endif
            if ((file->flags & (O_CREAT | O_EXCL)) == (O_CREAT | O_EXCL))
                return -EEXIST;
            if ((mode & FA_WRITE) && !(fd->flag & FA_WRITE))
                return -EACCES;
            file->data = shared;
            elm_lock(file);
            result = FR_OK;
            if ((file->flags & O_TRUNC) && (mode & FA_WRITE))
            {
                result = f_lseek(fd, 0);
                if (result == FR_OK) result = f_truncate(fd);
                file->fnode->size = f_size(fd);
            }
            file->pos = (file->flags & O_APPEND) ? f_size(fd) : 0;
            elm_unlock(file);
            return elm_result_to_dfs(result);
        }

        /* A read-only descriptor may share a later writer's FIL. Honour
         * FAT read-only attributes by falling back to a read-only FIL.
         * The first open fixes the shared FIL's write capability until its
         * last close; after a read-only fallback, later writers get EACCES. */
        fd = (FIL *)rt_malloc(sizeof(struct elm_file));
        if (fd == RT_NULL)
        {
#if _VOLUMES > 1
            rt_free(drivers_fn);
#endif
            return -ENOMEM;
        }

        result = f_open(fd, drivers_fn, mode | FA_WRITE);
        if ((result == FR_DENIED || result == FR_WRITE_PROTECTED) && !(mode & FA_WRITE))
            result = f_open(fd, drivers_fn, mode);
        /* POSIX: a directory opens read-only without O_DIRECTORY too, and is
         * EISDIR for writing. f_open() refuses it one of these ways, so
         * opening a file does not need to look it up twice. */
        if (result == FR_NO_FILE || result == FR_DENIED || result == FR_EXIST)
        {
            FILINFO fno;

            if (f_stat(drivers_fn, &fno) == FR_OK && (fno.fattrib & AM_DIR))
            {
                rt_free(fd);
                as_dir = 1;
                goto open_dir;
            }
        }
#if _VOLUMES > 1
        rt_free(drivers_fn);
#endif
        /* O_TRUNC of an existing file opened for writing (without O_CREAT,
         * or with O_CREAT handled above). */
        if (result == FR_OK && (file->flags & O_TRUNC) && (mode & FA_WRITE) &&
            !(mode & FA_CREATE_ALWAYS) && f_size(fd) != 0)
        {
            result = f_truncate(fd);
            if (result != FR_OK)
                f_close(fd);
        }
        if (result == FR_OK)
        {
            file->pos  = fd->fptr;
            file->fnode->size = f_size(fd);
            file->fnode->type = FT_REGULAR;
            file->data = fd;
            file->fnode->data = fd;
            rt_mutex_init(&((struct elm_file *)fd)->lock, "fatfile", RT_IPC_FLAG_PRIO);

            if (file->flags & O_APPEND)
            {
                /* seek to the end of file */
                f_lseek(fd, f_size(fd));
                file->pos = fd->fptr;
            }
        }
        else
        {
            /* open failed, return */
            rt_free(fd);
            return elm_result_to_dfs(result);
        }
    }

    return RT_EOK;
}

int dfs_elm_close(struct dfs_fd *file)
{
    FRESULT result;
    FATFS *fat = RT_NULL;
    int reclaim = 0;

    RT_ASSERT(file->fnode->ref_count > 0);
    result = FR_OK;
    if (file->fnode->type == FT_DIRECTORY)
    {
        DIR *dir = RT_NULL;

        dir = (DIR *)(file->data);
        RT_ASSERT(dir != RT_NULL);

        fat = dir->obj.fs;
        if (fat && fat->unmounting)
        {
            dir->obj.fs = RT_NULL;
            reclaim = ff_forget_object(fat);
        }
        else
        {
            result = f_closedir(dir);
        }

        if (result != FR_OK && dir->obj.fs)
        {
            dir->obj.fs = RT_NULL;
            reclaim = ff_forget_object(fat);
        }
        /* close is terminal even when flushing or media access failed */
        rt_free(dir);
        file->data = RT_NULL;
    }
    else if (file->fnode->type == FT_REGULAR)
    {
        FIL *fd = RT_NULL;
        fd = (FIL *)(file->data);
        RT_ASSERT(fd != RT_NULL);
        if (file->fnode->ref_count > 1)
        {
            elm_lock(file);
            result = f_sync(fd);
            elm_unlock(file);
            file->data = RT_NULL;
            file->flags |= DFS_F_CLOSE_TERMINAL;
            return elm_result_to_dfs(result);
        }

        fat = fd->obj.fs;
        if (fat && fat->unmounting)
        {
            fd->obj.fs = RT_NULL;
            reclaim = ff_forget_object(fat);
        }
        else
        {
            result = f_close(fd);
        }

        if (result != FR_OK && fd->obj.fs)
        {
            fd->obj.fs = RT_NULL;
            reclaim = ff_forget_object(fat);
        }
        /* close is terminal even when flushing or media access failed */
        rt_mutex_detach(&((struct elm_file *)fd)->lock);
        rt_free(fd);
        file->data = RT_NULL;
        file->fnode->data = RT_NULL;
    }

    if (reclaim)
    {
        rt_free(fat);
    }

    /* FIL/DIR and its volume reference were consumed even if final
     * writeback failed, so DFS must not retry this close operation. */
    file->flags |= DFS_F_CLOSE_TERMINAL;
    return elm_result_to_dfs(result);
}

#define ELM_ZEROS_MAX   32768

/* Makes the file @size long, with zeros: f_lseek() would leave what the disk
 * held there. If that fails the file has its old size again. */
static int elm_extend(FIL *fd, FSIZE_t size)
{
    FSIZE_t old_size = f_size(fd);
    UINT room;
    UINT length, written;
    FRESULT result;
    void *zeros;
    int error;

    if (fd->obj.fs && fd->obj.fs->fs_type != FS_EXFAT && size > 0xFFFFFFFFULL)
        return -EFBIG;
    room = (size - old_size < ELM_ZEROS_MAX) ? (UINT)(size - old_size) : ELM_ZEROS_MAX;

    zeros = rt_calloc(1, room);
    if (zeros == RT_NULL)
        return -ENOMEM;

    result = f_lseek(fd, old_size);
    error = elm_result_to_dfs(result);
    while (error == 0 && f_size(fd) < size)
    {
        length = (size - f_size(fd) < room) ? (UINT)(size - f_size(fd)) : room;
        result = f_write(fd, zeros, length, &written);
        error = elm_result_to_dfs(result);
        if (error == 0 && written < length)
            error = -ENOSPC;
    }
    rt_free(zeros);

    if (error != 0 && f_lseek(fd, old_size) == FR_OK)
        f_truncate(fd);

    return error;
}

static int elm_ioctl_locked(struct dfs_fd *file, int cmd, void *args)
{
    /* These treat file->data as a FIL: on a directory it is a DIR, and a user
     * ftruncate() of a directory fd corrupted kernel memory. */
    if ((cmd == RT_FIOFTRUNCATE || cmd == RT_FIOPREALLOCATE) &&
        (file->fnode->type != FT_REGULAR || args == RT_NULL))
    {
        return -EINVAL;
    }

    switch (cmd)
    {
    case RT_FIOFTRUNCATE:
        {
            if ((file->flags & O_ACCMODE) == O_RDONLY) return -EBADF;
            FIL *fd;
            off_t req_len;
            FSIZE_t length;
            FRESULT result = FR_OK;
            fd = (FIL *)(file->data);
            RT_ASSERT(fd != RT_NULL);

            req_len = *(off_t*)args;
            if (req_len < 0) return -EINVAL;
            length = (FSIZE_t)req_len;
            if (length <= fd->obj.objsize)
            {
                result = f_lseek(fd, length);
                if (result == FR_OK) result = f_truncate(fd);
            }
            else
            {
                int extended = elm_extend(fd, length);

                file->fnode->size = f_size(fd);
                return extended;
            }
            file->fnode->size = f_size(fd);
            /* Logical descriptor positions stay unchanged; the shared FIL
             * must keep its cluster cursor consistent with its fptr. */
            return elm_result_to_dfs(result);
        }
    case RT_FIOPREALLOCATE:
        {
            if ((file->flags & O_ACCMODE) == O_RDONLY) return -EBADF;
            FIL *fd;
            const struct dfs_preallocate_args *prealloc;
            unsigned long long target_size;
            FRESULT result = FR_OK;

            fd = (FIL *)(file->data);
            RT_ASSERT(fd != RT_NULL);

            prealloc = (const struct dfs_preallocate_args *)args;
            if (prealloc == RT_NULL || prealloc->offset < 0 || prealloc->len <= 0)
            {
                return -EINVAL;
            }

            if (!(fd->flag & FA_WRITE))
            {
                return -EBADF;
            }

            if (prealloc->offset != 0)
            {
                return -EOPNOTSUPP;
            }

            target_size = (unsigned long long)prealloc->len;
            if ((unsigned long long)(FSIZE_t)target_size != target_size)
            {
                return -EFBIG;
            }

            if (fd->obj.objsize >= (FSIZE_t)target_size)
            {
                return 0;
            }

            if (fd->obj.objsize != 0)
            {
                return -EOPNOTSUPP;
            }

            result = f_expand(fd, (FSIZE_t)target_size, 1);
            if (result == FR_OK)
            {
                file->fnode->size = f_size(fd);
                return 0;
            }

            if (result == FR_DENIED)
            {
                return -ENOSPC;
            }

            return elm_result_to_dfs(result);
        }
    case F_GETLK:
            return 0;
    case F_SETLK:
            return 0;
    }
    return -ENOSYS;
}

int dfs_elm_ioctl(struct dfs_fd *file, int cmd, void *args)
{
    int result;
    if (file->fnode->type != FT_REGULAR)
        return -EINVAL;
    elm_lock(file);
    result = elm_ioctl_locked(file, cmd, args);
    elm_unlock(file);
    return result;
}

int dfs_elm_read(struct dfs_fd *file, void *buf, size_t len)
{
    FIL *fd;
    FRESULT result;
    UINT byte_read;
    off_t pos;

    if (file->fnode->type == FT_DIRECTORY)
    {
        return -EISDIR;
    }

    if ((file->flags & O_ACCMODE) == O_WRONLY) return -EBADF;
    if (len > (size_t)INT_MAX) len = (size_t)INT_MAX;
    fd = (FIL *)(file->data);
    RT_ASSERT(fd != RT_NULL);

    elm_lock(file);
    if (fd->obj.fs == RT_NULL)
    {
        elm_unlock(file);
        return -EBADF;
    }
    /* lseek() does not take the lock: file->pos can change here, and f_lseek()
     * to past the end would make the file longer. */
    pos = __atomic_load_n(&file->pos, __ATOMIC_RELAXED);
    if ((FSIZE_t)pos >= f_size(fd))
    {
        elm_unlock(file);
        return 0;
    }
    result = f_lseek(fd, pos);
    if (result == FR_OK)
    {
        result = f_read(fd, buf, (UINT)len, &byte_read);
        file->pos = fd->fptr;
    }
    elm_unlock(file);
    if (result == FR_OK)
    {
        return byte_read;
    }

    return elm_result_to_dfs(result);
}

int dfs_elm_write(struct dfs_fd *file, const void *buf, size_t len)
{
    FIL *fd;
    FRESULT result;
    UINT byte_write;
    FSIZE_t old_size;
    FSIZE_t target_pos;
    int did_extend = 0;

    if (file->fnode->type == FT_DIRECTORY)
    {
        return -EISDIR;
    }

    if ((file->flags & O_ACCMODE) == O_RDONLY) return -EBADF;
    if (len == 0) return 0;
    if (len > (size_t)INT_MAX) len = (size_t)INT_MAX;
    fd = (FIL *)(file->data);
    RT_ASSERT(fd != RT_NULL);

    elm_lock(file);
    if (fd->obj.fs == RT_NULL)
    {
        elm_unlock(file);
        return -EBADF;
    }
    old_size = f_size(fd);
    target_pos = (file->flags & O_APPEND) ? old_size : (FSIZE_t)file->pos;
    if (fd->obj.fs->fs_type != FS_EXFAT && target_pos >= 0xFFFFFFFFULL)
    {
        elm_unlock(file);
        return -EFBIG;
    }
    if (!(file->flags & O_APPEND) && target_pos > old_size)
    {
        int extended = elm_extend(fd, target_pos);

        if (extended < 0)
        {
            file->fnode->size = f_size(fd);
            elm_unlock(file);
            return extended;
        }
        did_extend = 1;
    }
    result = f_lseek(fd, (file->flags & O_APPEND) ? f_size(fd) : target_pos);
    if (result == FR_OK)
    {
        result = f_write(fd, buf, (UINT)len, &byte_write);
        if (did_extend && (result != FR_OK || byte_write == 0))
        {
            if (f_lseek(fd, old_size) == FR_OK)
                f_truncate(fd);
        }
        else if (result == FR_OK && byte_write > 0)
        {
            file->pos = fd->fptr;
        }
    }
    else if (did_extend)
    {
        if (f_lseek(fd, old_size) == FR_OK)
            f_truncate(fd);
    }
    file->fnode->size = f_size(fd);
    elm_unlock(file);
    if (result == FR_OK)
    {
        /* FatFs reports a full volume as success with a short count; 0
         * bytes made stdio retry forever. */
        if (byte_write == 0 && len > 0)
            return -ENOSPC;
        return byte_write;
    }

    return elm_result_to_dfs(result);
}

int dfs_elm_flush(struct dfs_fd *file)
{
    FIL *fd;
    FRESULT result;

    fd = (FIL *)(file->data);
    RT_ASSERT(fd != RT_NULL);

    if (file->fnode->type == FT_DIRECTORY) return 0;
    elm_lock(file);
    result = f_sync(fd);
    elm_unlock(file);
    return elm_result_to_dfs(result);
}

/* DFS_FS_FLAG_LSEEK_POS: 0 on success with the position in file->pos (an
 * int return cannot hold one past 2 GiB). */
int dfs_elm_lseek(struct dfs_fd *file, off_t offset)
{
    FRESULT result = FR_OK;

    if (offset < 0)
        return -EINVAL;
    if (file->fnode->type == FT_REGULAR)
    {
        /* Every read and write goes to file->pos itself. f_lseek() here would
         * make a file longer that is only sought, not written. */
        file->pos = offset;
        return 0;
    }
    else if (file->fnode->type == FT_DIRECTORY)
    {
        /* which is a directory */
        DIR *dir = RT_NULL;
        rt_uint64_t entry_idx = (rt_uint64_t)offset / sizeof(struct dirent);

        if (entry_idx > INT_MAX)
            return -EINVAL;
        dir = (DIR *)(file->data);
        RT_ASSERT(dir != RT_NULL);

        result = f_seekdir(dir, (int)entry_idx);
        if (result == FR_OK)
        {
            /* update file position */
            file->pos = offset;
            return 0;
        }
    }

    return elm_result_to_dfs(result);
}

int dfs_elm_getdents(struct dfs_fd *file, struct dirent *dirp, uint32_t count)
{
    DIR *dir;
    FILINFO fno;
    FRESULT result;
    rt_uint32_t index;
    struct dirent *d;

    dir = (DIR *)(file->data);
    RT_ASSERT(dir != RT_NULL);

    /* make integer count */
    count = (count / sizeof(struct dirent)) * sizeof(struct dirent);
    if (count == 0)
    {
        return -EINVAL;
    }

    index = 0;
    while (1)
    {
        char *fn;

        d = dirp + index;

        result = f_readdir(dir, &fno);
        if (result != FR_OK || fno.fname[0] == 0)
        {
            break;
        }

#if _USE_LFN
        fn = *fno.fname ? fno.fname : fno.altname;
#else
        fn = fno.fname;
#endif

        dfs_dirent_fill(d, fn, (fno.fattrib & AM_DIR) ? DT_DIR : DT_REG);
#if !defined(MTP_USE_FILE_STAT_OPERATION) && !defined(CONFIG_MTP_USE_FILE_STAT_OPERATION)
        d->fsize = fno.fsize;
        d->fdate = fno.fdate;
        d->ftime = fno.ftime;
        d->d_info_flags = DFS_DIRENT_INFO_METADATA_VALID;
#endif

        index++;
        if (index * sizeof(struct dirent) >= count)
        {
            break;
        }
    }

    if (index == 0)
    {
        return elm_result_to_dfs(result);
    }

    file->pos += index * sizeof(struct dirent);

    return index * sizeof(struct dirent);
}

static const struct dfs_file_ops dfs_elm_fops =
{
    dfs_elm_open,
    dfs_elm_close,
    dfs_elm_ioctl,
    dfs_elm_read,
    dfs_elm_write,
    dfs_elm_flush,
    dfs_elm_lseek,
    dfs_elm_getdents,
    RT_NULL, /* poll interface */
};

/*
 * File system operations
 */

/* results:
 *  -1, no space to install fatfs driver
 *  >= 0, there is an space to install fatfs driver
 */
static int get_disk(rt_device_t id)
{
    int index;

    for (index = 0; index < _VOLUMES; index++)
    {
        if (disk[index] == id)
        {
            return index;
        }
    }

    return -1;
}

int dfs_elm_mount(struct dfs_filesystem *fs, unsigned long rwflag, const void *data)
{
    FATFS *fat;
    FRESULT result;
    int index;
    struct rt_device_blk_geometry geometry;
    char logic_nbr[3] = {'0', ':', '\0'};

    /* An MTD device counts in erase blocks, larger than the sector buffers */
    if (fs->dev_id->type != RT_Device_Class_Block)
    {
        return -EINVAL;
    }

    /* check sector size before claiming a volume slot */
    if (rt_device_control(fs->dev_id, RT_DEVICE_CTRL_BLK_GETGEOME, &geometry) == RT_EOK)
    {
        if (geometry.bytes_per_sector > _MAX_SS)
        {
            rt_kprintf("The sector size of device is greater than the sector size of FAT.\n");
            return -EINVAL;
        }
    }

    fat = (FATFS *)rt_malloc(sizeof(FATFS));
    if (fat == RT_NULL)
    {
        return -ENOMEM;
    }

    /* get an empty position */
    rt_mutex_take(&disk_lock, RT_WAITING_FOREVER);
    index = get_disk(RT_NULL);
    if (index == -1)
    {
        rt_mutex_release(&disk_lock);
        rt_free(fat);
        return -ENOSPC; /* -ENOENT means that there is no FAT file system */
    }
    disk[index] = fs->dev_id;
    rt_mutex_release(&disk_lock);
    logic_nbr[0] = '0' + index;

    /* mount fatfs, always 0 logic driver */
    result = f_mount(fat, (const TCHAR *)logic_nbr, 1);
    if (result == FR_OK)
    {
        char drive[8];
        DIR *dir;

        rt_snprintf(drive, sizeof(drive), "%d:/", index);
        dir = (DIR *)rt_malloc(sizeof(DIR));
        if (dir == RT_NULL)
        {
            f_mount(RT_NULL, (const TCHAR *)logic_nbr, 1);
            rt_mutex_take(&disk_lock, RT_WAITING_FOREVER);
            disk[index] = RT_NULL;
            rt_mutex_release(&disk_lock);
            rt_free(fat);
            return -ENOMEM;
        }

        /* open the root directory to test whether the fatfs is valid */
        result = f_opendir(dir, drive);
        if (result != FR_OK)
        {
            rt_free(dir);
            goto __err;
        }

        result = f_closedir(dir);
        if (result != FR_OK)
        {
            if (dir->obj.fs)
            {
                ff_forget_object(dir->obj.fs);
            }
            rt_free(dir);
            goto __err;
        }

        /* mount succeed! */
        fs->data = fat;
        rt_free(dir);
        return 0;
    }

__err:
    f_mount(RT_NULL, (const TCHAR *)logic_nbr, 1);
    rt_mutex_take(&disk_lock, RT_WAITING_FOREVER);
    disk[index] = RT_NULL;
    rt_mutex_release(&disk_lock);
    rt_free(fat);
    return elm_result_to_dfs(result);
}

int dfs_elm_unmount(struct dfs_filesystem *fs)
{
    FATFS *fat;
    FRESULT result;
    int  index;
    char logic_nbr[3] = {'0', ':', '\0'};

    fat = (FATFS *)fs->data;

    RT_ASSERT(fat != RT_NULL);

    /* find the device index and then umount it */
    rt_mutex_take(&disk_lock, RT_WAITING_FOREVER);
    index = get_disk(fs->dev_id);
    rt_mutex_release(&disk_lock);
    if (index == -1) /* not found */
    {
        return -ENOENT;
    }

    logic_nbr[0] = '0' + index;
    ff_prepare_unmount(fat);
    result = f_mount(RT_NULL, logic_nbr, (BYTE)1);
    if (result == FR_DISK_ERR)
    {
        /* It is unmounted. Do not fail, or a card that is gone could not be removed. */
        rt_kprintf("unmount %s: the last changes could not be written\n", fs->path ? fs->path : "");
    }
    else if (result != FR_OK)
    {
        return elm_result_to_dfs(result);
    }

    fs->data = RT_NULL;
    rt_mutex_take(&disk_lock, RT_WAITING_FOREVER);
    disk[index] = RT_NULL;
    rt_mutex_release(&disk_lock);
    /* Open files still use it: then the last close frees it. */
    if (ff_finish_unmount(fat))
    {
        rt_free(fat);
    }

    return RT_EOK;
}

/* f_mkfs() writes the FAT and the root directory one work buffer at a time:
 * with a single sector, formatting a large card took thousands of commands. */
#define ELM_MKFS_WORK_SIZE (64 * 1024)

/* type: "exfat", "fat32", or "fat" to choose between FAT12/16/32;
 * au: cluster size in bytes, 0 to choose it from the volume size. */
int dfs_elm_format(rt_device_t dev_id, const char *type, rt_uint32_t au)
{
#define FSM_STATUS_INIT            0
#define FSM_STATUS_USE_TEMP_DRIVER 1
    FATFS *fat = RT_NULL;
    BYTE *work;
    UINT work_size = ELM_MKFS_WORK_SIZE;
    BYTE fmt;
    int flag;
    FRESULT result;
    int index;
    char logic_nbr[3] = {'0', ':', '\0'};

    if (dev_id == RT_NULL || dev_id->type != RT_Device_Class_Block || type == RT_NULL)
    {
        return -EINVAL;
    }
    if (strcmp(type, "exfat") == 0)
        fmt = FM_EXFAT;
    else if (strcmp(type, "fat32") == 0)
        fmt = FM_FAT32;
    else if (strcmp(type, "fat") == 0)
        fmt = FM_FAT | FM_FAT32;
    else
        return -EINVAL;

    work = (BYTE *)rt_malloc(work_size);
    if (RT_NULL == work)
    {
        work_size = _MAX_SS;
        work = (BYTE *)rt_malloc(work_size);
    }
    if (RT_NULL == work)
    {
        return -ENOMEM;
    }

    /* if the device is already mounted, then just do mkfs to the drv,
     * while if it is not mounted yet, then find an empty drive to do mkfs
     */

    flag = FSM_STATUS_INIT;
    rt_mutex_take(&disk_lock, RT_WAITING_FOREVER);
    index = get_disk(dev_id);
    if (index == -1)
    {
        /* not found the device id */
        index = get_disk(RT_NULL);
        if (index == -1)
        {
            rt_mutex_release(&disk_lock);
            /* no space to store an temp driver */
            rt_kprintf("sorry, there is no space to do mkfs! \n");
            rt_free(work); /* release memory */
            return -ENOSPC;
        }
        else
        {
            fat = (FATFS *)rt_malloc(sizeof(FATFS));
            if (fat == RT_NULL)
            {
                rt_mutex_release(&disk_lock);
                rt_free(work); /* release memory */
                return -ENOMEM;
            }

            flag = FSM_STATUS_USE_TEMP_DRIVER;

            disk[index] = dev_id;
            rt_mutex_release(&disk_lock);
            /* try to open device */
            if (rt_device_open(dev_id, RT_DEVICE_OFLAG_RDWR) != RT_EOK)
            {
                rt_mutex_take(&disk_lock, RT_WAITING_FOREVER);
                disk[index] = RT_NULL;
                rt_mutex_release(&disk_lock);
                rt_free(fat);
                rt_free(work);
                return -EBUSY;
            }

            /* just fill the FatFs[vol] in ff.c, or mkfs will failded!
             * consider this condition: you just umount the elm fat,
             * then the space in FatFs[index] is released, and now do mkfs
             * on the disk, you will get a failure. so we need f_mount here,
             * just fill the FatFS[index] in elm fatfs to make mkfs work.
             */
            logic_nbr[0] = '0' + index;
            f_mount(fat, logic_nbr, 0);
        }
    }
    else
    {
        rt_mutex_release(&disk_lock);
        logic_nbr[0] = '0' + index;
    }

    /* [IN] Logical drive number */
    /* [IN] Format options */
    /* [IN] Size of the allocation unit */
    /* [-]  Working buffer */
    /* [IN] Size of working buffer */
    result = f_mkfs(logic_nbr, fmt | FM_SFD, au, work, work_size);
    rt_free(work);
    work = RT_NULL;

    /* check flag status, we need clear the temp driver stored in disk[] */
    if (flag == FSM_STATUS_USE_TEMP_DRIVER)
    {
        /* f_mount() still uses the old volume object */
        f_mount(RT_NULL, logic_nbr, 0);
        rt_free(fat);
        rt_mutex_take(&disk_lock, RT_WAITING_FOREVER);
        disk[index] = RT_NULL;
        rt_mutex_release(&disk_lock);
        /* close device */
        rt_device_close(dev_id);
    }

    if (result != FR_OK)
    {
        rt_kprintf("format error\n");
        return elm_result_to_dfs(result);
    }

    return RT_EOK;
}

int dfs_elm_mkfs(rt_device_t dev_id, const char *fs_name)
{
    (void)fs_name;

    return dfs_elm_format(dev_id, "exfat", 0);
}

int dfs_elm_statfs(struct dfs_filesystem *fs, struct statfs *buf)
{
    FATFS *f;
    FRESULT res;
    char driver[4];
    DWORD fre_clust, fre_sect, tot_sect;

    RT_ASSERT(fs != RT_NULL);
    RT_ASSERT(buf != RT_NULL);

    f = (FATFS *)fs->data;

    rt_snprintf(driver, sizeof(driver), "%d:", f->drv);
    res = f_getfree(driver, &fre_clust, &f);
    if (res)
    {
        return elm_result_to_dfs(res);
    }

    /* Get total sectors and free sectors */
    tot_sect = (f->n_fatent - 2) * f->csize;
    fre_sect = fre_clust * f->csize;

    buf->f_bfree = fre_sect;
    buf->f_blocks = tot_sect;
#if _MAX_SS != 512
    buf->f_bsize = f->ssize;
#else
    buf->f_bsize = 512;
#endif

    return 0;
}

int dfs_elm_unlink(struct dfs_filesystem *fs, const char *path)
{
    FRESULT result;

#if _VOLUMES > 1
    int vol;
    char *drivers_fn;
    extern int elm_get_vol(FATFS * fat);

    /* add path for ELM FatFS driver support */
    vol = elm_get_vol((FATFS *)fs->data);
    if (vol < 0)
    {
        return -ENOENT;
    }
    drivers_fn = (char *)rt_malloc(rt_strlen(path) + 4);
    if (drivers_fn == RT_NULL)
    {
        return -ENOMEM;
    }

    rt_snprintf(drivers_fn, rt_strlen(path) + 4, "%d:%s", vol, path);
#else
    const char *drivers_fn;
    drivers_fn = path;
#endif

    result = f_unlink(drivers_fn);
    if (result == FR_DENIED)
    {
        FILINFO fno;

        /* f_unlink() refuses a directory that is not empty this way. */
        if (f_stat(drivers_fn, &fno) == FR_OK && (fno.fattrib & AM_DIR))
        {
#if _VOLUMES > 1
            rt_free(drivers_fn);
#endif
            return -ENOTEMPTY;
        }
    }
#if _VOLUMES > 1
    rt_free(drivers_fn);
#endif
    return elm_result_to_dfs(result);
}

int dfs_elm_stat(struct dfs_filesystem *fs, const char *path, struct stat *st)
{
    FILINFO file_info;
    FRESULT result;

#if _VOLUMES > 1
    int vol;
    char *drivers_fn;
    extern int elm_get_vol(FATFS * fat);

    /* add path for ELM FatFS driver support */
    vol = elm_get_vol((FATFS *)fs->data);
    if (vol < 0)
    {
        return -ENOENT;
    }
    drivers_fn = (char *)rt_malloc(rt_strlen(path) + 4);
    if (drivers_fn == RT_NULL)
    {
        return -ENOMEM;
    }

    rt_snprintf(drivers_fn, rt_strlen(path) + 4, "%d:%s", vol, path);
#else
    const char *drivers_fn;
    drivers_fn = path;
#endif

    result = f_stat(drivers_fn, &file_info);
#if _VOLUMES > 1
    rt_free(drivers_fn);
#endif
    if (result == FR_OK)
    {
        /* convert to dfs stat structure */
        dfs_stat_fill(st, (file_info.fattrib & AM_DIR) ? S_IFDIR : S_IFREG, file_info.fsize);
        if (file_info.fattrib & AM_RDO)
        {
            st->st_mode &= ~(S_IWUSR | S_IWGRP | S_IWOTH);
        }

        /* get st_mtime. */
        {
            struct tm tm_file;
            int year, mon, day, hour, min, sec;
            WORD tmp;

            tmp = file_info.fdate;
            day = tmp & 0x1F;           /* bit[4:0] Day(1..31) */
            tmp >>= 5;
            mon = tmp & 0x0F;           /* bit[8:5] Month(1..12) */
            tmp >>= 4;
            year = (tmp & 0x7F) + 1980; /* bit[15:9] Year origin from 1980(0..127) */

            tmp = file_info.ftime;
            sec = (tmp & 0x1F) * 2;     /* bit[4:0] Second/2(0..29) */
            tmp >>= 5;
            min = tmp & 0x3F;           /* bit[10:5] Minute(0..59) */
            tmp >>= 6;
            hour = tmp & 0x1F;          /* bit[15:11] Hour(0..23) */

            memset(&tm_file, 0, sizeof(tm_file));
            tm_file.tm_year = year - 1900; /* Years since 1900 */
            tm_file.tm_mon  = mon - 1;     /* Months *since* january: 0-11 */
            tm_file.tm_mday = day;         /* Day of the month: 1-31 */
            tm_file.tm_hour = hour;        /* Hours since midnight: 0-23 */
            tm_file.tm_min  = min;         /* Minutes: 0-59 */
            tm_file.tm_sec  = sec;         /* Seconds: 0-59 */

            st->st_mtime = mktime(&tm_file);
        } /* get st_mtime. */
    }

    return elm_result_to_dfs(result);
}

int dfs_elm_rename(struct dfs_filesystem *fs, const char *oldpath, const char *newpath)
{
    FRESULT result;

#if _VOLUMES > 1
    char *drivers_oldfn;
    const char *drivers_newfn;
    int vol;
    extern int elm_get_vol(FATFS * fat);

    /* add path for ELM FatFS driver support */
    vol = elm_get_vol((FATFS *)fs->data);
    if (vol < 0)
    {
        return -ENOENT;
    }

    drivers_oldfn = (char *)rt_malloc(rt_strlen(oldpath) + 4);
    if (drivers_oldfn == RT_NULL)
    {
        return -ENOMEM;
    }
    drivers_newfn = newpath;

    rt_snprintf(drivers_oldfn, rt_strlen(oldpath) + 4, "%d:%s", vol, oldpath);
#else
    const char *drivers_oldfn, *drivers_newfn;

    drivers_oldfn = oldpath;
    drivers_newfn = newpath;
#endif

    result = f_rename(drivers_oldfn, drivers_newfn);
#if _VOLUMES > 1
    rt_free(drivers_oldfn);
#endif
    return elm_result_to_dfs(result);
}

/* FatFs renames no open file: the FIL knows where its directory entry is. The
 * file is closed meanwhile, and its lock keeps reads and writes waiting. */
static int dfs_elm_rename_open(struct dfs_filesystem *fs, struct dfs_fnode *fnode,
                               const char *newpath)
{
    struct elm_file *shared = fnode->data;
    FIL *fd = &shared->fil;
    char *name;
    BYTE mode;
    int result;
    int error;
    int retry;
    int vol = 0;
#if _VOLUMES > 1
    extern int elm_get_vol(FATFS * fat);

    vol = elm_get_vol((FATFS *)fs->data);
    if (vol < 0)
        return -ENOENT;
#endif

    rt_size_t old_len = rt_strlen(fnode->path);
    rt_size_t new_len = rt_strlen(newpath);
    rt_size_t name_sz = (old_len > new_len ? old_len : new_len) + 4;

    name = rt_malloc(name_sz);
    if (name == RT_NULL)
        return -ENOMEM;

    rt_mutex_take(&shared->lock, RT_WAITING_FOREVER);
    mode = fd->flag & (FA_READ | FA_WRITE);
    result = elm_result_to_dfs(f_close(fd));
    if (result == 0)
    {
        result = dfs_elm_rename(fs, fnode->path, newpath);
        rt_snprintf(name, name_sz, "%d:%s", vol, result == 0 ? newpath : fnode->path);
        error = elm_result_to_dfs(f_open(fd, name, mode));
        /* It needs a buffer for the long name: memory may be short for a moment. */
        for (retry = 0; error == -ENOMEM && retry < 100; retry++)
        {
            rt_thread_mdelay(10);
            error = elm_result_to_dfs(f_open(fd, name, mode));
        }
        /* Every use of the FIL fails then; what was written is stored. */
        if (error < 0)
            rt_kprintf("elm: %s cannot be used any more: %d\n", fnode->fullpath, error);
    }
    rt_mutex_release(&shared->lock);
    rt_free(name);

    return result;
}

const struct dfs_filesystem_ops dfs_elm =
{
    "elm",
    DFS_FS_FLAG_DEFAULT | DFS_FS_FLAG_LSEEK_POS | DFS_FS_FLAG_OPEN_SIZE | DFS_FS_FLAG_KEEP_RDONLY,
    &dfs_elm_fops,

    dfs_elm_mount,
    dfs_elm_unmount,
    dfs_elm_mkfs,
    dfs_elm_statfs,

    dfs_elm_unlink,
    dfs_elm_stat,
    dfs_elm_rename,
    dfs_elm_rename_open,
};

int elm_init(void)
{
    rt_mutex_init(&disk_lock, "elm_disk", RT_IPC_FLAG_PRIO);
    /* register fatfs file system */
    dfs_register(&dfs_elm);

    return 0;
}
INIT_COMPONENT_EXPORT(elm_init);

/*
 * RT-Thread Device Interface for ELM FatFs
 */
#include "diskio.h"

/* Initialize a Drive */
DSTATUS disk_initialize(BYTE drv)
{
    return 0;
}

/* Return Disk Status */
DSTATUS disk_status(BYTE drv)
{
    return 0;
}

/* Read Sector(s) */
DRESULT disk_read(BYTE drv, BYTE *buff, DWORD sector, UINT count)
{
    rt_size_t result;
    rt_device_t device = disk[drv];

    result = rt_device_read(device, sector, buff, count);
    if (result == count)
    {
        return RES_OK;
    }

    return RES_ERROR;
}

/* Write Sector(s) */
DRESULT disk_write(BYTE drv, const BYTE *buff, DWORD sector, UINT count)
{
    rt_size_t result;
    rt_device_t device = disk[drv];

    result = rt_device_write(device, sector, buff, count);
    if (result == count)
    {
        return RES_OK;
    }

    return RES_ERROR;
}

/* Miscellaneous Functions */
DRESULT disk_ioctl(BYTE drv, BYTE ctrl, void *buff)
{
    rt_device_t device = disk[drv];

    if (device == RT_NULL)
    {
        return RES_ERROR;
    }

    if (ctrl == GET_SECTOR_COUNT)
    {
        struct rt_device_blk_geometry geometry;

        rt_memset(&geometry, 0, sizeof(geometry));
        rt_device_control(device, RT_DEVICE_CTRL_BLK_GETGEOME, &geometry);

        if (geometry.sector_count == 0 || geometry.sector_count > 0xFFFFFFFFULL)
        {
            return RES_ERROR;
        }
        *(DWORD *)buff = (DWORD)geometry.sector_count;
    }
    else if (ctrl == GET_SECTOR_SIZE)
    {
        struct rt_device_blk_geometry geometry;

        rt_memset(&geometry, 0, sizeof(geometry));
        rt_device_control(device, RT_DEVICE_CTRL_BLK_GETGEOME, &geometry);

        *(WORD *)buff = (WORD)(geometry.bytes_per_sector);
    }
    else if (ctrl == GET_BLOCK_SIZE) /* Get erase block size in unit of sectors (DWORD) */
    {
        struct rt_device_blk_geometry geometry;

        rt_memset(&geometry, 0, sizeof(geometry));
        rt_device_control(device, RT_DEVICE_CTRL_BLK_GETGEOME, &geometry);

        *(DWORD *)buff = geometry.block_size / geometry.bytes_per_sector;
    }
    else if (ctrl == CTRL_SYNC)
    {
        if (rt_device_control(device, RT_DEVICE_CTRL_BLK_SYNC, RT_NULL) != RT_EOK)
            return RES_ERROR;
    }
    else if (ctrl == CTRL_TRIM)
    {
        if (rt_device_control(device, RT_DEVICE_CTRL_BLK_ERASE, buff) != RT_EOK)
            return RES_ERROR;
    }

    return RES_OK;
}

DWORD get_fattime(void)
{
    DWORD fat_time = 0;

#ifdef RT_USING_LIBC
    time_t now;
    struct tm *p_tm;
    struct tm tm_now;

    /* get current time */
    now = time(RT_NULL);

    /* lock scheduler. */
    rt_enter_critical();
    /* converts calendar time time into local time. */
    p_tm = localtime(&now);
    /* copy the statically located variable */
    memcpy(&tm_now, p_tm, sizeof(struct tm));
    /* unlock scheduler. */
    rt_exit_critical();

    fat_time = (DWORD)(tm_now.tm_year - 80) << 25 |
               (DWORD)(tm_now.tm_mon + 1)   << 21 |
               (DWORD)tm_now.tm_mday        << 16 |
               (DWORD)tm_now.tm_hour        << 11 |
               (DWORD)tm_now.tm_min         <<  5 |
               (DWORD)tm_now.tm_sec / 2 ;
#endif /* RT_USING_LIBC  */

    return fat_time;
}

#if _FS_REENTRANT
int ff_cre_syncobj(BYTE drv, _SYNC_t *m)
{
    char name[8];
    rt_mutex_t mutex;

    rt_snprintf(name, sizeof(name), "fat%d", drv);
    mutex = rt_mutex_create(name, RT_IPC_FLAG_FIFO);
    if (mutex != RT_NULL)
    {
        *m = mutex;
        return RT_TRUE;
    }

    return RT_FALSE;
}

int ff_del_syncobj(_SYNC_t m)
{
    if (m != RT_NULL)
    {
        rt_mutex_delete(m);
    }

    return RT_TRUE;
}

int ff_req_grant(_SYNC_t m)
{
    if (rt_mutex_take(m, _FS_TIMEOUT) == RT_EOK)
    {
        return RT_TRUE;
    }

    return RT_FALSE;
}

void ff_rel_grant(_SYNC_t m)
{
    rt_mutex_release(m);
}

#endif

/* Memory functions */
#if _USE_LFN == 3
/* Allocate memory block */
void *ff_memalloc(UINT size)
{
    return rt_malloc(size);
}

/* Free memory block */
void ff_memfree(void *mem)
{
    rt_free(mem);
}
#endif /* _USE_LFN == 3 */
