/*
 * Copyright (c) 2006-2018, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2011-10-22     prife        the first version
 * 2012-03-28     prife        use mtd device interface
 * 2012-04-05     prife        update uffs with official repo and use uffs_UnMount/Mount
 * 2017-04-12     lizhen9880   fix the f_bsize and f_blocks issue in function dfs_uffs_statfs
 */

#include <rtthread.h>

#include <dfs_fs.h>
#include <dfs_file.h>
#include <dfs_common.h>
#include <rtdevice.h>

#include "dfs_uffs.h"

#include "uffs/uffs_fd.h" /* posix file api is here */
#include "uffs/uffs_mtb.h"
#include "uffs/uffs_mem.h"
#include "uffs/uffs_utils.h"

/*
 * RT-Thread DFS Interface for uffs
 */
#define UFFS_DEVICE_MAX         2    /* the max partions on a nand deivce*/
#define UFFS_MOUNT_PATH_MAX     128  /* the mount point max length */
#define FILE_PATH_MAX           256  /* the longest file path */

struct _nand_dev
{
    /* Owner of the slot, set once a mount succeeded; NULL = free */
    struct rt_mtd_nand_device *dev;
    /* UFFS is mounted on it (false after mkfs failed to remount) */
    rt_bool_t mounted;
    struct uffs_StorageAttrSt storage;
    uffs_Device uffs_dev;
    uffs_MountTable mount_table;
    char mount_path[UFFS_MOUNT_PATH_MAX];
    void *data;   /* when uffs use static buf, it will save ptr here */
};
/* make sure the following struct var had been initilased to 0! */
static struct _nand_dev nand_part[UFFS_DEVICE_MAX] = {0};
/* Serializes nand_part[] (mount, unmount, mkfs, statfs). dfs_mount() makes
 * the filesystem reachable before mount() returns: statfs waits here. */
static struct rt_mutex nand_part_lock;

static int uffs_result_to_dfs(int result)
{
    int status = -1;

    result = result < 0 ? -result : result;
    switch (result)
    {
    case UENOERR:/** no error */
        status = 0;
        break;
    case UEACCES:/** Tried to open read-only file for writing, or files sharing mode
                   does not allow specified operations, or given path is directory */
        status = -EINVAL;
        break;/* no suitable */
    case UEEXIST:   /** _O_CREAT and _O_EXCL flags specified, but filename already exists */
        status = -EEXIST;
        break;
    case UEINVAL:  /** Invalid oflag or pmode argument */
        status = -EINVAL;
        break;
    case UEMFILE: /** No more file handles available(too many open files)  */
        status = -EMFILE;
        break;
    case UENOENT: /** file or path not found */
        status = -ENOENT;
        break;
    case UETIME: /** can't set file time */
        status = -EIO;
        break;
    case UEBADF: /** invalid file handle */
        status = -EBADF;
        break;
    case UENOMEM:/** no enough memory */
        status = -ENOSPC;
        break;
    case UEIOERR: /** I/O error from lower level flash operation */
        status = -EIO;
        break;
    case UENOTDIR: /** Not a directory */
        status = -ENOTDIR;
        break;
    case UEISDIR: /** Is a directory */
        status = -EISDIR;
        break;
    case UEUNKNOWN_ERR:
    default:
        status = -EIO;
        break; /* unknown error! */
    }

    return status;
}

/* The error of the UFFS call that just failed. It is a global variable: under
 * uffs_GlobalFsLockLock(), taken before that call. */
static int _last_error(void)
{
    int result = uffs_result_to_dfs(uffs_get_error());

    return result < 0 ? result : -EIO;
}

/*
 * File operations
 */

/* Under uffs_GlobalFsLockLock(): cuts off what the file has after @length.
 * uffs_ftruncate() has two traps. It loads the page of the new end, and never
 * returns if that fails: see first that it can be read. And with the end on the
 * border of a page, the whole next page is in the file again after a mount: cut
 * one byte more there, and write it again. */
static int _cut_file(int fd, long length)
{
    struct uffs_stat st;
    long end = length;
    char last;

    if (uffs_fstat(fd, &st) < 0)
        return _last_error();
    if (st.st_size <= length)
        return 0;
    if (length > 0 && length % st.st_blksize == 0)
        end = length - 1;

    uffs_seek(fd, end, USEEK_SET);
    if (uffs_read(fd, &last, 1) != 1 || uffs_ftruncate(fd, end) < 0)
        return _last_error();
    if (end < length)
    {
        uffs_seek(fd, end, USEEK_SET);
        if (uffs_write(fd, &last, 1) != 1)
            return uffs_get_error() ? _last_error() : -ENOSPC;
    }

    return 0;
}

/* UFFS keeps the names in MAX_FILENAME_LENGTH bytes. It cuts off a longer one of a
 * new file, which is not found then, and a rename writes past the end. */
static rt_bool_t _name_too_long(const char *path)
{
    size_t length = 0;

    for (; *path; path++)
    {
        length = (*path == '/') ? 0 : length + 1;
        if (length >= MAX_FILENAME_LENGTH)
            return RT_TRUE;
    }

    return RT_FALSE;
}

/*
 * The opens of a file share one UFFS file (fnode->data), which has a position
 * of its own: every access goes to the position of its descriptor first. The
 * UFFS lock is recursive and keeps the two together, and the global error of
 * UFFS with the call that set it. An open folder has a UFFS_DIR per
 * descriptor (file->data).
 */
static int dfs_uffs_open(struct dfs_fd *file)
{
    int fd;
    int oflag, mode;
    int result;
    char *file_path;

    RT_ASSERT(file->fnode->ref_count > 0);
    if (file->fnode->ref_count > 1)
    {
        result = dfs_open_again(file);
        if (result < 0)
            return result;
        if (file->fnode->type != FT_DIRECTORY)
        {
            int end_pos;

            uffs_GlobalFsLockLock();
            fd = (int)(rt_ubase_t)file->fnode->data;
            if (fd < 0)
            {
                uffs_GlobalFsLockUnlock();
                return -EBADF;
            }
            if ((file->flags & O_TRUNC) && (file->flags & O_ACCMODE) != O_RDONLY)
                result = _cut_file(fd, 0);
            end_pos = uffs_seek(fd, 0, USEEK_END);
            if (end_pos >= 0)
            {
                file->fnode->size = end_pos;
                if (file->flags & O_APPEND)
                    file->pos = file->fnode->size;
            }
            else if (result == 0)
            {
                result = _last_error();
            }
            uffs_GlobalFsLockUnlock();

            return result;
        }
    }

    if (_name_too_long(file->fnode->path))
        return -ENAMETOOLONG;

    oflag = file->flags;
    if (oflag & O_DIRECTORY)   /* operations about dir */
    {
        uffs_DIR *dir;

        if (oflag & O_CREAT)   /* create a dir*/
        {
            result = 0;
            uffs_GlobalFsLockLock();
            if (uffs_mkdir(file->fnode->path) < 0)
                result = _last_error();
            uffs_GlobalFsLockUnlock();
            if (result < 0)
                return result;
        }
        /* open dir */
        file_path = rt_malloc(FILE_PATH_MAX);
        if (file_path == RT_NULL)
            return -ENOMEM;

        if (file->fnode->path[0] == '/' && !(file->fnode->path[1] == 0))
            rt_snprintf(file_path, FILE_PATH_MAX, "%s/", file->fnode->path);
        else
        {
            file_path[0] = '/';
            file_path[1] = 0;
        }

        uffs_GlobalFsLockLock();
        dir = uffs_opendir(file_path);
        result = (dir == RT_NULL) ? _last_error() : 0;
        uffs_GlobalFsLockUnlock();
        rt_free(file_path);
        if (result < 0)
            return result;

        /* save this pointer,will used by  dfs_uffs_getdents*/
        file->data = dir;
        file->fnode->type = FT_DIRECTORY;
        return RT_EOK;
    }
    /* regular file operations */
    /* int uffs_open(const char *name, int oflag, ...); what is this?
     * uffs_open can open dir!!  **/
    /* A later open may write or read: DFS checks each descriptor's mode. */
    mode = UO_RDWR;
    /* Opens the file, if it is existing. If not, a new file is created. */
    if (oflag & O_CREAT) mode |= UO_CREATE;
    /* Creates a new file. The function fails if the file is already existing. */
    if (oflag & O_EXCL) mode |= UO_EXCL;

    uffs_GlobalFsLockLock();
    fd = uffs_open(file->fnode->path, mode);
    if (fd < 0)
    {
        struct uffs_stat st;

        result = _last_error();
        /* UFFS looks for a file only, and says that a directory is not there */
        if (!(oflag & O_EXCL) && uffs_stat(file->fnode->path, &st) == 0 &&
            (st.st_mode & US_IFMT) == US_IFDIR)
            result = -EISDIR;
        uffs_GlobalFsLockUnlock();
        return result;
    }
    /* If the file is existing, it is truncated and overwritten. */
    if ((oflag & O_TRUNC) && (oflag & O_ACCMODE) != O_RDONLY)
    {
        result = _cut_file(fd, 0);
        if (result < 0)
        {
            uffs_close(fd);
            uffs_GlobalFsLockUnlock();
            return result;
        }
    }

    /* save this pointer, it will be used when calling read(), write(),
     * flush(), seek(), and will be free when calling close()*/

    file->fnode->data = (void *)(rt_ubase_t)fd;
    file->fnode->size = uffs_seek(fd, 0, USEEK_END);
    file->pos = (oflag & O_APPEND) ? file->fnode->size : 0;
    uffs_GlobalFsLockUnlock();
    return 0;
}

static int dfs_uffs_close(struct dfs_fd *file)
{
    int fd;
    int result = 0;

    RT_ASSERT(file->fnode->ref_count > 0);
    if (file->fnode->type == FT_DIRECTORY)
    {
        /* operations about dir */
        uffs_GlobalFsLockLock();
        if (uffs_closedir((uffs_DIR *)(file->data)) < 0)
            result = _last_error();
        else
            file->data = RT_NULL;
        uffs_GlobalFsLockUnlock();
        return result;
    }
    if (file->fnode->ref_count > 1)
    {
        return 0;
    }
    /* regular file operations */
    uffs_GlobalFsLockLock();
    fd = (int)(rt_ubase_t)file->fnode->data;
    /* Negative: dfs_uffs_rename_open() lost it. */
    if (fd >= 0 && uffs_close(fd) != 0)
    {
        /* What was written is not all on the flash, and fd is closed anyway. */
        result = _last_error();
        file->flags |= DFS_F_CLOSE_TERMINAL;
    }
    uffs_GlobalFsLockUnlock();

    return result;
}

static int dfs_uffs_ioctl(struct dfs_fd *file, int cmd, void *args)
{
    off_t length;
    int fd, old_size;
    int result = 0;

    if (cmd != RT_FIOFTRUNCATE)
        return -ENOSYS;
    if (args == RT_NULL || file->fnode->type != FT_REGULAR)
        return -EINVAL;
    if ((file->flags & O_ACCMODE) == O_RDONLY)
        return -EBADF;
    length = *(off_t *)args;
    if (length < 0)
        return -EINVAL;
    if (length > INT32_MAX)
        return -EFBIG;

    uffs_GlobalFsLockLock();
    fd = (int)(rt_ubase_t)file->fnode->data;
    if (fd < 0)
    {
        uffs_GlobalFsLockUnlock();
        return -EBADF;
    }
    old_size = uffs_seek(fd, 0, USEEK_END);
    if (old_size < 0)
    {
        result = _last_error();
    }
    else if (length < old_size)
    {
        result = _cut_file(fd, length);
    }
    else if (length > old_size && uffs_ftruncate(fd, length) < 0)
    {
        /* It has no room for all the zeros. UFFS calls that an I/O error. */
        result = -ENOSPC;
        if (uffs_seek(fd, 0, USEEK_END) > old_size)
            _cut_file(fd, old_size);
    }
    old_size = uffs_seek(fd, 0, USEEK_END);
    if (old_size >= 0)
        file->fnode->size = old_size;
    uffs_GlobalFsLockUnlock();

    return result;
}

static int dfs_uffs_read(struct dfs_fd *file, void *buf, size_t len)
{
    int fd;
    int char_read;
    int result = 0;
    off_t pos;

    if (file->fnode->type == FT_DIRECTORY)
        return -EISDIR;

    uffs_GlobalFsLockLock();
    fd = (int)(rt_ubase_t)file->fnode->data;
    if (fd < 0)
    {
        uffs_GlobalFsLockUnlock();
        return -EBADF;
    }
    /* lseek() does not take the lock: file->pos can change during the read. */
    pos = __atomic_load_n(&file->pos, __ATOMIC_RELAXED);
    uffs_seek(fd, pos, USEEK_SET);
    char_read = uffs_read(fd, buf, len);
    /* UFFS returns what it got before an error, 0 bytes would be the end. */
    if (char_read <= 0 && uffs_get_error() != 0)
        result = uffs_result_to_dfs(uffs_get_error());
    else if (char_read > 0)
        __atomic_store_n(&file->pos, pos + char_read, __ATOMIC_RELAXED);
    uffs_GlobalFsLockUnlock();
    if (result < 0)
        return result;

    return char_read;
}

static int dfs_uffs_write(struct dfs_fd *file,
                          const void *buf,
                          size_t len)
{
    int fd;
    int char_write;
    int end_pos;
    int result = 0;
    off_t pos;

    if (file->fnode->type == FT_DIRECTORY)
        return -EISDIR;
    if (len == 0)
        return 0;

    uffs_GlobalFsLockLock();
    fd = (int)(rt_ubase_t)file->fnode->data;
    if (fd < 0)
    {
        uffs_GlobalFsLockUnlock();
        return -EBADF;
    }
    /* O_APPEND: every write goes to the end, not only the first. */
    if (file->flags & O_APPEND)
    {
        end_pos = uffs_seek(fd, 0, USEEK_END);
        if (end_pos < 0)
        {
            result = _last_error();
            uffs_GlobalFsLockUnlock();
            return result;
        }
        pos = end_pos;
    }
    else
    {
        pos = __atomic_load_n(&file->pos, __ATOMIC_RELAXED);    /* as for reads */
        uffs_seek(fd, pos, USEEK_SET);
    }
    char_write = uffs_write(fd, buf, len);
    /* As for reads. Without an error it is full; stdio retries a 0-byte
     * write forever. */
    if (char_write <= 0)
        result = uffs_get_error() ? uffs_result_to_dfs(uffs_get_error()) : -ENOSPC;
    else
        __atomic_store_n(&file->pos, pos + char_write, __ATOMIC_RELAXED);
    end_pos = uffs_seek(fd, 0, USEEK_END);
    if (end_pos >= 0)
        file->fnode->size = end_pos;
    uffs_GlobalFsLockUnlock();
    if (result < 0)
        return result;

    return char_write;
}

static int dfs_uffs_flush(struct dfs_fd *file)
{
    int fd;
    int result;

    if (file->fnode->type == FT_DIRECTORY)
        return 0;

    uffs_GlobalFsLockLock();
    fd = (int)(rt_ubase_t)file->fnode->data;
    if (fd < 0)
    {
        uffs_GlobalFsLockUnlock();
        return -EBADF;
    }
    result = uffs_flush(fd) < 0 ? _last_error() : 0;
    uffs_GlobalFsLockUnlock();

    return result;
}

int uffs_seekdir(uffs_DIR *dir, long offset)
{
    int i = 0;

    while (i < offset)
    {
        if (uffs_readdir(dir) == RT_NULL)
            return -1;
        i++;
    }
    return 0;
}

static int dfs_uffs_seek(struct dfs_fd *file,
                         rt_off_t offset)
{
    /* past the last entry of a folder is its end, as elsewhere */
    if (file->fnode->type == FT_DIRECTORY && offset >= 0)
    {
        uffs_GlobalFsLockLock();
        uffs_rewinddir((uffs_DIR *)(file->data));
        uffs_seekdir((uffs_DIR *)(file->data), offset / sizeof(struct dirent));
        uffs_GlobalFsLockUnlock();
    }

    return dfs_seek_any(file, offset);
}

/* return the size of struct dirent*/
static int dfs_uffs_getdents(
    struct dfs_fd *file,
    struct dirent *dirp,
    uint32_t count)
{
    rt_uint32_t index;
#if !defined(MTP_USE_FILE_STAT_OPERATION) && !defined(CONFIG_MTP_USE_FILE_STAT_OPERATION)
    char *file_path;
#endif
    struct dirent *d;
    uffs_DIR *dir;
    struct uffs_dirent *uffs_d;

    dir = (uffs_DIR *)(file->data);
    RT_ASSERT(dir != RT_NULL);

    /* Limit the result to complete DFS directory entries. */
    count = (count / sizeof(struct dirent)) * sizeof(struct dirent);
    if (count == 0) return -EINVAL;

#if !defined(MTP_USE_FILE_STAT_OPERATION) && !defined(CONFIG_MTP_USE_FILE_STAT_OPERATION)
    file_path = rt_malloc(FILE_PATH_MAX);
    if (file_path == RT_NULL)
        return -ENOMEM;
#endif

    index = 0;
    uffs_GlobalFsLockLock();
    while (1)
    {
        d = dirp + index;

        uffs_d = uffs_readdir(dir);
        if (uffs_d == RT_NULL)
            break;

        dfs_dirent_fill(d, uffs_d->d_name, (uffs_d->d_type & FILE_ATTR_DIR) ? DT_DIR : DT_REG);

#if !defined(MTP_USE_FILE_STAT_OPERATION) && !defined(CONFIG_MTP_USE_FILE_STAT_OPERATION)
        {
            struct uffs_stat s;

            d->d_info_flags = 0;
            if (file->fnode->path[0] == '/' && file->fnode->path[1] != 0)
                rt_snprintf(file_path, FILE_PATH_MAX, "%s/%s", file->fnode->path, uffs_d->d_name);
            else
                rt_strncpy(file_path, uffs_d->d_name, FILE_PATH_MAX);

            if (uffs_stat(file_path, &s) == 0)
            {
                d->fsize = (rt_uint32_t)s.st_size;
                d->mtime = (rt_uint32_t)s.st_mtime;
                d->d_info_flags = DFS_DIRENT_INFO_METADATA_VALID;
            }
        }
#endif

        index ++;
        if (index * sizeof(struct dirent) >= count)
            break;
    }
    uffs_GlobalFsLockUnlock();

#if !defined(MTP_USE_FILE_STAT_OPERATION) && !defined(CONFIG_MTP_USE_FILE_STAT_OPERATION)
    rt_free(file_path);
#endif

    if (index == 0)
        return 0;

    file->pos += index * sizeof(struct dirent);

    return index * sizeof(struct dirent);
}

static const struct dfs_file_ops dfs_uffs_fops =
{
    dfs_uffs_open,
    dfs_uffs_close,
    dfs_uffs_ioctl,
    dfs_uffs_read,
    dfs_uffs_write,
    dfs_uffs_flush,
    dfs_uffs_seek,
    dfs_uffs_getdents,
};

/*
 * File system operations
 */

/* Caller holds nand_part_lock. Slot index of @mtd, or -1. */
static rt_base_t _find_part(struct rt_mtd_nand_device *mtd)
{
    rt_base_t index;

    for (index = 0; index < UFFS_DEVICE_MAX; index++)
    {
        if (mtd != RT_NULL && nand_part[index].dev == mtd)
            return index;
    }
    return -1;
}

static URET _device_init(uffs_Device *dev)
{
    dev->attr->_private = NULL; // hook nand_chip data structure to attr->_private
    dev->ops = (struct uffs_FlashOpsSt *)&nand_ops;

    return U_SUCC;
}

static URET _device_release(uffs_Device *dev)
{
    return U_SUCC;
}

/* Every path lookup, of other mounts too, walks the list it leaves. */
static int _unmount(struct _nand_dev *part)
{
    int result;

    uffs_GlobalFsLockLock();
    result = uffs_UnMount(part->mount_path);
    uffs_GlobalFsLockUnlock();
    if (result == U_SUCC)
        part->mounted = RT_FALSE;

    return result == U_SUCC ? 0 : -EBUSY;
}

static int init_uffs_fs(
    struct _nand_dev *nand_part,
    struct rt_mtd_nand_device *nand)
{
    uffs_MountTable *mtb;
    struct uffs_StorageAttrSt *flash_storage;

    mtb = &nand_part->mount_table;
    flash_storage = &nand_part->storage;

    /* setup nand storage attributes */
    uffs_setup_storage(flash_storage, nand);

    int ret;

    /* register mount table and mount under UFFS global lock */
    uffs_GlobalFsLockLock();
    if (mtb->dev)
    {
        /* set memory allocator for uffs */
#if CONFIG_USE_SYSTEM_MEMORY_ALLOCATOR > 0
        uffs_MemSetupSystemAllocator(&mtb->dev->mem);
#endif
        /* setup device init/release entry */
        mtb->dev->Init = _device_init;
        mtb->dev->Release = _device_release;
        mtb->dev->attr = flash_storage;

        uffs_RegisterMountTable(mtb);
    }
    /* mount uffs partion on nand device; it sets no uffs error, and 0 would
     * be a mount that succeeded */
    ret = uffs_Mount(nand_part->mount_path) == U_SUCC ? 0 : -EIO;
    uffs_GlobalFsLockUnlock();
    return ret;
}

static int dfs_uffs_mount(
    struct dfs_filesystem *fs,
    unsigned long rwflag,
    const void *data)
{
    rt_base_t index;
    int result = 0;
    uffs_MountTable *mount_part;
    struct rt_mtd_nand_device *dev;

    RT_ASSERT(rt_strlen(fs->path) < (UFFS_MOUNT_PATH_MAX - 1));
    if (!rt_mtd_is_nand_device(fs->dev_id))
        return -EINVAL;
    dev = RT_MTD_NAND_DEVICE(fs->dev_id);

    rt_mutex_take(&nand_part_lock, RT_WAITING_FOREVER);

    /* two UFFS instances on one device would corrupt it */
    if (_find_part(dev) >= 0)
    {
        result = -EBUSY;
        goto out;
    }

    /*1. find a empty entry in partition table */
    for (index = 0; index < UFFS_DEVICE_MAX ; index ++)
    {
        if (nand_part[index].dev == RT_NULL)
            break;
    }
    if (index == UFFS_DEVICE_MAX)
    {
        result = -ENOENT;
        goto out;
    }

    /*2. fill partition structure; .dev is set only once the mount succeeded
     * (statfs reads the uffs device through it) */

    /* make a right mount path for uffs, end with '/' */
    rt_snprintf(nand_part[index].mount_path, UFFS_MOUNT_PATH_MAX, "%s/", fs->path);
    if (nand_part[index].mount_path[1] == '/')
        nand_part[index].mount_path[1] = 0;

    mount_part = &(nand_part[index].mount_table);
    mount_part->mount   = nand_part[index].mount_path;
    mount_part->dev = &(nand_part[index].uffs_dev);
    rt_memset(mount_part->dev, 0, sizeof(uffs_Device));//in order to make uffs happy.
    mount_part->dev->_private = dev;   /* save dev_id into uffs */
    mount_part->start_block = dev->block_start;
    mount_part->end_block = dev->block_end;
    /*3. mount uffs */
    result = init_uffs_fs(&nand_part[index], dev);
    if (result < 0)
    {
        /* init_uffs_fs() registered it; the slot stays free */
        uffs_GlobalFsLockLock();
        uffs_UnRegisterMountTable(mount_part);
        uffs_GlobalFsLockUnlock();
        goto out;
    }
    nand_part[index].mounted = RT_TRUE;
    nand_part[index].dev = dev;

out:
    rt_mutex_release(&nand_part_lock);
    return result;
}

static int dfs_uffs_unmount(struct dfs_filesystem *fs)
{
    rt_base_t index;
    int result = RT_EOK;
    struct _nand_dev *part;

    rt_mutex_take(&nand_part_lock, RT_WAITING_FOREVER);
    /* find the device index and then unmount it */
    index = _find_part(RT_MTD_NAND_DEVICE(fs->dev_id));
    if (index < 0)
    {
        result = -ENOENT;
        goto out;
    }
    part = &nand_part[index];

    if (part->mounted)
    {
        /* Fails while files are open: the slot and the mount stay */
        result = _unmount(part);
        if (result < 0)
            goto out;
    }
    uffs_GlobalFsLockLock();
    uffs_UnRegisterMountTable(&part->mount_table);
    uffs_GlobalFsLockUnlock();
    part->dev = RT_NULL;

out:
    rt_mutex_release(&nand_part_lock);
    return result;
}

static int dfs_uffs_mkfs(rt_device_t dev_id, const char *fs_name)
{
    rt_base_t index;
    rt_uint32_t block;
    int result = RT_EOK;
    struct rt_mtd_nand_device *mtd = RT_MTD_NAND_DEVICE(dev_id);
    struct _nand_dev *part = RT_NULL;

    if (!rt_mtd_is_nand_device(dev_id))
        return -EINVAL;

    /* Held throughout: a mount or statfs of the device waits for the erase */
    rt_mutex_take(&nand_part_lock, RT_WAITING_FOREVER);

    /*1. find the device index */
    index = _find_part(mtd);
    if (index >= 0)
    {
        part = &nand_part[index];

        /*2. then unmount the partition, unless files are open on it */
        if (part->mounted)
        {
            result = _unmount(part);
            if (result < 0)
                goto out;
        }
    }
    /* else not mounted (e.g. its mount failed): erase only */

    /*3. erase all blocks on the partition */
    block = mtd->block_start;
    for (; block <= mtd->block_end; block++)
    {
        rt_mtd_nand_erase_block(mtd, block);
#if defined(RT_UFFS_USE_CHECK_MARK_FUNCITON)
        if (rt_mtd_nand_check_block(mtd, block) != RT_EOK)
        {
            rt_kprintf("found bad block %d\n", block);
            rt_mtd_nand_mark_badblock(mtd, block);
        }
#endif
    }

    /*4. remount it, if it was mounted */
    if (part != RT_NULL)
    {
        result = init_uffs_fs(part, mtd);
        /* On failure the DFS mount stays: unmount still finds the slot */
        if (result < 0)
            goto out;
        part->mounted = RT_TRUE;
    }

out:
    rt_mutex_release(&nand_part_lock);
    return result;
}

static int dfs_uffs_statfs(struct dfs_filesystem *fs,
                           struct statfs *buf)
{
    rt_base_t index;
    rt_size_t reserved;
    int free_bytes;
    struct rt_mtd_nand_device *mtd = RT_MTD_NAND_DEVICE(fs->dev_id);

    /* Waits for a mount in progress (msh `df` during boot); unmount can't
     * release the device underneath */
    rt_mutex_take(&nand_part_lock, RT_WAITING_FOREVER);

    /* find the device index; fs->dev_id is NULL once dfs cleared the entry */
    index = _find_part(mtd);
    if (index < 0 || !nand_part[index].mounted)
    {
        rt_mutex_release(&nand_part_lock);
        return -ENOENT;
    }

    /* the counters change under the uffs fd layer's lock */
    uffs_GlobalFsLockLock();
    free_bytes = uffs_GetDeviceFree(&nand_part[index].uffs_dev);
    reserved = nand_part[index].uffs_dev.cfg.reserved_free_blocks;
    uffs_GlobalFsLockUnlock();
    rt_mutex_release(&nand_part_lock);

    buf->f_bsize = mtd->page_size * mtd->pages_per_block;
    buf->f_blocks = (mtd->block_end - mtd->block_start + 1);
    buf->f_bfree = free_bytes / buf->f_bsize ;
    /* Writes stop allocating blocks once fewer than reserved_free_blocks
     * erased blocks are left (do_WriteObject()): not available to files */
    buf->f_bfree = (buf->f_bfree > reserved) ? buf->f_bfree - reserved : 0;

    return 0;
}

static int dfs_uffs_unlink(struct dfs_filesystem *fs, const char *path)
{
    int result;
    struct uffs_stat s;
    rt_bool_t folder = RT_FALSE;

    /* judge file type, dir is to be delete by uffs_rmdir, others by uffs_remove */
    uffs_GlobalFsLockLock();
    result = uffs_lstat(path, &s);
    if (result == 0)
    {
        folder = (s.st_mode & US_IFMT) == US_IFDIR;
        result = folder ? uffs_rmdir(path) : uffs_remove(path);
    }
    /* A folder that is not empty: DFS lets no open one get here. */
    if (result < 0)
        result = (folder && uffs_get_error() == -UEACCES) ? -ENOTEMPTY : _last_error();
    uffs_GlobalFsLockUnlock();

    return result;
}

static int dfs_uffs_stat(struct dfs_filesystem *fs, const char *path, struct stat *st)
{
    int result;
    struct uffs_stat s;

    uffs_GlobalFsLockLock();
    result = uffs_stat(path, &s) < 0 ? _last_error() : 0;
    uffs_GlobalFsLockUnlock();
    if (result < 0)
        return result;

    /* convert uffs stat to dfs stat structure */
    /* FIXME, these field may not be the same */
    st->st_dev  = 0;
    st->st_mode = s.st_mode;
    st->st_size = s.st_size;
    st->st_mtime = s.st_mtime;

    return 0;
}

/* UFFS finds its buffered pages by the numbers of the folder and the file, and
 * a rename leaves some with the old folder's: a later file with the same number
 * would have them as its content there. They are written, so forget them. */
static void _forget_pages(const char *path, int number)
{
    uffs_Device *dev = uffs_GetDeviceFromMountPointEx(path, uffs_GetMatchedMountPointSize(path));
    uffs_Buf *buf;

    if (dev == RT_NULL)
        return;
    for (buf = dev->buf.head; buf != RT_NULL; buf = buf->next)
    {
        if (buf->serial == number && buf->mark == UFFS_BUF_VALID)
            uffs_BufMarkEmpty(dev, buf);
    }
    uffs_PutDevice(dev);
}

static int dfs_uffs_rename(
    struct dfs_filesystem *fs,
    const char *oldpath,
    const char *newpath)
{
    struct uffs_stat st;
    int result;

    if (_name_too_long(newpath))
        return -ENAMETOOLONG;

    uffs_GlobalFsLockLock();
    /* uffs_rename() has no error of its own for a missing file. */
    result = (uffs_stat(oldpath, &st) < 0 || uffs_rename(oldpath, newpath) < 0) ? _last_error() : 0;
    if (result == 0)
        _forget_pages(newpath, st.st_ino);
    uffs_GlobalFsLockUnlock();

    return result;
}

/* UFFS renames a file through another object: the open one would go on with the
 * old folder, and so would its buffers. It is closed meanwhile. */
static int dfs_uffs_rename_open(struct dfs_filesystem *fs, struct dfs_fnode *fnode,
                                const char *newpath)
{
    int fd;
    int result;

    uffs_GlobalFsLockLock();
    fd = (int)(rt_ubase_t)fnode->data;
    if (fd < 0)
    {
        uffs_GlobalFsLockUnlock();
        return -EBADF;
    }
    if (uffs_close(fd) != 0)
        result = _last_error();
    else
        result = dfs_uffs_rename(fs, fnode->path, newpath);
    fd = uffs_open(result == 0 ? newpath : fnode->path, UO_RDWR);
    if (fd < 0)
        rt_kprintf("uffs: %s cannot be used any more: %d\n", fnode->fullpath, _last_error());
    fnode->data = (void *)(rt_base_t)fd;
    uffs_GlobalFsLockUnlock();

    return result;
}

static const struct dfs_filesystem_ops dfs_uffs_ops =
{
    "uffs", /* file system type: uffs */
#if RTTHREAD_VERSION >= 10100
    DFS_FS_FLAG_FULLPATH,
#else
#error "uffs can only work with rtthread whose version should >= 1.01\n"
#endif
    &dfs_uffs_fops,

    dfs_uffs_mount,
    dfs_uffs_unmount,
    dfs_uffs_mkfs,
    dfs_uffs_statfs,

    dfs_uffs_unlink,
    dfs_uffs_stat,
    dfs_uffs_rename,
    dfs_uffs_rename_open,
};

int dfs_uffs_init(void)
{
    rt_mutex_init(&nand_part_lock, "uffspart", RT_IPC_FLAG_PRIO);

    /* register uffs file system */
    dfs_register(&dfs_uffs_ops);

    if (uffs_InitObjectBuf() == U_SUCC)
    {
        if (uffs_DirEntryBufInit() == U_SUCC)
        {
            uffs_InitGlobalFsLock();
            return RT_EOK;
        }
    }
    return -RT_ERROR;
}
INIT_COMPONENT_EXPORT(dfs_uffs_init);
