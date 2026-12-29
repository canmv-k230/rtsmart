/*
 * Copyright (c) 2006-2018, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2012-1-7       prife        the first version
 */

#include <rtthread.h>
#include <rtdevice.h>

#include "cyg/infra/cyg_type.h"
#include "cyg/fileio/fileio.h"
#include "port/codes.h"
#include "port/fcntl.h"
#undef mode_t

#include <dfs_fs.h>
#include <dfs_file.h>
#include <dfs_common.h>

#include "dfs_jffs2.h"
#include "jffs2_config.h"
#include "porting.h"
#include <string.h>

/* make sure the following struct var had been initilased to 0! */
struct device_part
{
    struct cyg_mtab_entry * mte;
    struct rt_mtd_nor_device *dev;
};
static struct device_part device_partition[DEVICE_PART_MAX] = {0};
static struct rt_mutex jffs2_lock;

#define jffs2_mount         jffs2_fste.mount
#define jffs2_umount        jffs2_fste.umount
#define jffs2_open          jffs2_fste.open
#define jffs2_file_unlink   jffs2_fste.unlink
#define jffs2_mkdir         jffs2_fste.mkdir
#define jffs2_rmdir         jffs2_fste.rmdir
#define jffs2_rename        jffs2_fste.rename
#define jffs2_link          jffs2_fste.link
#define jffs2_opendir       jffs2_fste.opendir
#define jffs2_chdir         jffs2_fste.chdir
#define jffs2_ops_stat      jffs2_fste.stat
#define jffs2_getinfo       jffs2_fste.getinfo
#define jffs2_setinfo       jffs2_fste.setinfo

#define jffs2_file_read     jffs2_fileops.fo_read
#define jffs2_file_write    jffs2_fileops.fo_write
#define jffs2_file_lseek    jffs2_fileops.fo_lseek
#define jffs2_file_ioctl    jffs2_fileops.fo_ioctl
#define jffs2_file_select   jffs2_fileops.fo_select
#define jffs2_file_fsync    jffs2_fileops.fo_fsync
#define jffs2_file_colse    jffs2_fileops.fo_close
#define jffs2_file_fstat    jffs2_fileops.fo_fstat
#define jffs2_file_getinfo  jffs2_fileops.fo_getinfo
#define jffs2_file_setinfo  jffs2_fileops.fo_setinfo

#define jffs2_dir_read      jffs2_dirops.fo_read
//#define jffs2_dir_write   jffs2_dirops.fo_write
#define jffs2_dir_lseek     jffs2_dirops.fo_lseek
//#define jffs2_dir_ioctl   jffs2_dirops.fo_ioctl
#define jffs2_dir_select    jffs2_dirops.fo_select
//#define jffs2_dir_fsync   jffs2_dirops.fo_fsync
#define jffs2_dir_colse     jffs2_dirops.fo_close

//#define jffs2_dir_fstat   jffs2_dirops.fo_fstat
//#define jffs2_dir_getinfo jffs2_dirops.fo_getinfo
//#define jffs2_dir_setinfo jffs2_dirops.fo_setinfo

/*
 * RT-Thread Device Interface for jffs2
 */

static int jffs2_result_to_dfs(int result)
{
    if (result < 0) return  result;
    if (result > 0) return -result;

    return 0;
}

static int _find_fs(struct cyg_mtab_entry ** mte, rt_device_t dev_id)
{
    unsigned index;

    /* find device index */
    for (index = 0; index < DEVICE_PART_MAX; index++)
    {
        if (device_partition[index].dev == RT_MTD_NOR_DEVICE(dev_id))
        {
            /* Callers hold jffs2_lock, which a mount holds from setting .dev
             * until .mte is set. A free slot also matches here: dfs_mount()
             * clears the entry (dev_id NULL) of a failed mount. */
            if (device_partition[index].mte == RT_NULL)
                return -1;
            *mte = device_partition[index].mte;
            return 0;
        }
    }

    rt_kprintf("error, could not found the fs!");
    return -1;
}

static const char jffs2_root_path[] = ".";

/*
 * File operations
 */

/* Under jffs2_lock. */
static void _get_size(struct dfs_fd *file)
{
    off_t size = 0;

    jffs2_file_lseek((cyg_file *)file->fnode->data, &size, SEEK_END);
    file->fnode->size = size;
}

/* Under jffs2_lock, at the start of a folder or of its first real entry. */
static void _rewind_dir(cyg_file *dir)
{
#ifdef  CONFIG_JFFS2_NO_RELATIVEDIR
    dir->f_offset = 2;
#else
    dir->f_offset = 0;
#endif
}

/* An open of a file that is open already. */
static int _open_file_again(struct dfs_fd *file)
{
    cyg_file *jffs2_file = (cyg_file *)file->fnode->data;
    int result = 0;

    rt_mutex_take(&jffs2_lock, RT_WAITING_FOREVER);
    if ((file->flags & O_TRUNC) && (file->flags & O_ACCMODE) != O_RDONLY)
    {
        result = jffs2_cut_file((void *)jffs2_file->f_data, 0);
    }
    _get_size(file);
    if (file->flags & O_APPEND)
        file->pos = file->fnode->size;
    rt_mutex_release(&jffs2_lock);

    return jffs2_result_to_dfs(result);
}

/*
 * The opens of a file share one cyg_file (fnode->data), which has a position
 * of its own: every access sets it to the position of its descriptor first,
 * under jffs2_lock. An open folder has a cyg_file per descriptor (file->data).
 */
static int dfs_jffs2_open(struct dfs_fd* file)
{
    int result;
    int oflag, mode;
    const char * name;
    cyg_file * jffs2_file;
    struct dfs_filesystem *fs;
    struct cyg_mtab_entry * mte;

    RT_ASSERT(file->fnode->ref_count > 0);
    if (file->fnode->ref_count > 1)
    {
        result = dfs_open_again(file);
        if (result < 0)
            return result;
        if (file->fnode->type != FT_DIRECTORY)
            return _open_file_again(file);
    }

    oflag = file->flags;
    fs = file->fnode->fs;
    RT_ASSERT(fs != RT_NULL);

    jffs2_file = rt_malloc(sizeof(cyg_file));
    if (jffs2_file == RT_NULL)
    {
        return -ENOMEM;
    }

    /* just escape '/' provided by dfs code */
    name = file->fnode->path;
    if ((name[0] == '/') && (name[1] == 0))
    {
        name = jffs2_root_path;
    }
    else /* name[0] still will be '/' */
    {
        name++;
    }

    /* Held from the lookup to the last use of mte: unmount frees mte under
     * this lock, and a mount in progress holds it until mte is set */
    rt_mutex_take(&jffs2_lock, RT_WAITING_FOREVER);
    result = _find_fs(&mte, fs->dev_id);
    if (result)
    {
        rt_mutex_release(&jffs2_lock);
        rt_free(jffs2_file);
        return -ENOENT;
    }

    /* set mount table */
    jffs2_file->f_mte = mte;

    if (oflag & O_DIRECTORY) /* operations about dir */
    {
        if (oflag & O_CREAT) /* create a dir*/
        {
            /* fixme, should test file->path can end with '/' */
            result = jffs2_mkdir(mte, mte->root, name);
            if (result)
            {
                rt_mutex_release(&jffs2_lock);
                rt_free(jffs2_file);
                return jffs2_result_to_dfs(result);
            }
        }

        /* open dir */
        result = jffs2_opendir(mte, mte->root, name, jffs2_file);
        rt_mutex_release(&jffs2_lock);
        if (result)
        {
            rt_free(jffs2_file);
            return jffs2_result_to_dfs(result);
        }
        _rewind_dir(jffs2_file);
        /* save this pointer, it will be used by dfs_jffs2_getdents*/
        file->data = jffs2_file;
        file->fnode->type = FT_DIRECTORY;
        return 0;
    }
    /* regular file operations */
    mode = JFFS2_O_RDONLY;
    if (oflag & O_WRONLY) mode |= JFFS2_O_WRONLY;
    if (oflag & O_RDWR)   mode |= JFFS2_O_RDWR;
    /* Opens the file, if it is existing. If not, a new file is created. */
    if (oflag & O_CREAT) mode |= JFFS2_O_CREAT;
    /* Creates a new file. If the file is existing, it is truncated and overwritten. */
    if ((oflag & O_TRUNC) && (oflag & O_ACCMODE) != O_RDONLY) mode |= JFFS2_O_TRUNC;
    /* Creates a new file. The function fails if the file is already existing. */
    if (oflag & O_EXCL) mode |= JFFS2_O_EXCL;

    result = jffs2_open(mte, 0, name, mode, jffs2_file);
    if (result != 0)
    {
        rt_mutex_release(&jffs2_lock);
        rt_free(jffs2_file);
        return jffs2_result_to_dfs(result);
    }

    /* save this pointer, it will be used when calling read(), write(),
    flush(), lessk(), and will be rt_free when calling close()*/
    file->fnode->data = jffs2_file;
    file->fnode->type = FT_REGULAR;
    _get_size(file);
    file->pos = (oflag & O_APPEND) ? file->fnode->size : 0;
    rt_mutex_release(&jffs2_lock);

    return 0;
}

static int dfs_jffs2_close(struct dfs_fd* file)
{
    int result;
    cyg_file * jffs2_file;

    RT_ASSERT(file->fnode->ref_count > 0);

    if (file->fnode->type == FT_DIRECTORY) /* operations about dir */
    {
        jffs2_file = (cyg_file *)(file->data);
        RT_ASSERT(jffs2_file != NULL);
        rt_mutex_take(&jffs2_lock, RT_WAITING_FOREVER);
        result = jffs2_dir_colse(jffs2_file);
        rt_mutex_release(&jffs2_lock);
        if (result)
        {
            return jffs2_result_to_dfs(result);
        }

        rt_free(jffs2_file);
        file->data = NULL;
        return 0;
    }
    if (file->fnode->ref_count > 1)
    {
        return 0;
    }
    /* regular file operations */
    jffs2_file = (cyg_file *)(file->fnode->data);
    RT_ASSERT(jffs2_file != NULL);
    rt_mutex_take(&jffs2_lock, RT_WAITING_FOREVER);
    result = jffs2_file_colse(jffs2_file);
    rt_mutex_release(&jffs2_lock);
    if (result)
    {
        return jffs2_result_to_dfs(result);
    }

    /* release memory */
    rt_free(jffs2_file);
    return 0;
}

/* Under jffs2_lock: what is at @buf goes to @pos, and *@written says how much. */
static int _write_at(cyg_file *jffs2_file, off_t pos, const void *buf, size_t len, int *written)
{
    struct CYG_UIO_TAG uio_s;
    struct CYG_IOVEC_TAG iovec;
    int result;

    uio_s.uio_iov = &iovec;
    uio_s.uio_iov->iov_base = (void *)buf;
    uio_s.uio_iov->iov_len = len;
    uio_s.uio_iovcnt = 1; //must be 1
    //uio_s.uio_offset //not used...
    uio_s.uio_resid = uio_s.uio_iov->iov_len; //seem no use in jffs2;

    jffs2_file->f_offset = pos;
    result = jffs2_file_write(jffs2_file, &uio_s);
    *written = jffs2_file->f_offset - pos;

    return jffs2_result_to_dfs(result);
}

static int dfs_jffs2_ioctl(struct dfs_fd* file, int cmd, void* args)
{
    cyg_file * jffs2_file;
    off_t length;
    size_t old_size;
    int written;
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

    jffs2_file = (cyg_file *)(file->fnode->data);
    rt_mutex_take(&jffs2_lock, RT_WAITING_FOREVER);
    _get_size(file);
    old_size = file->fnode->size;
    if (length < old_size)
    {
        result = -jffs2_cut_file((void *)jffs2_file->f_data, length);
    }
    else if (length > old_size)
    {
        /* A write past the end fills the gap with zeros. */
        result = _write_at(jffs2_file, length - 1, "", 1, &written);
        if (result < 0)
        {
            _get_size(file);
            if (file->fnode->size > old_size)
                jffs2_cut_file((void *)jffs2_file->f_data, old_size);
        }
    }
    _get_size(file);
    rt_mutex_release(&jffs2_lock);

    return result;
}

static int dfs_jffs2_read(struct dfs_fd* file, void* buf, size_t len)
{
    cyg_file * jffs2_file;
    struct CYG_UIO_TAG uio_s;
    struct CYG_IOVEC_TAG iovec;
    off_t pos;
    int char_read;
    int result;

    if (file->fnode->type == FT_DIRECTORY)
        return -EISDIR;

    RT_ASSERT(file->fnode->data != NULL);
    jffs2_file = (cyg_file *)(file->fnode->data);
    uio_s.uio_iov = &iovec;
    uio_s.uio_iov->iov_base = buf;
    uio_s.uio_iov->iov_len = len;
    uio_s.uio_iovcnt = 1; //must be 1
    //uio_s.uio_offset //not used...
    uio_s.uio_resid = uio_s.uio_iov->iov_len; //seem no use in jffs2;

    rt_mutex_take(&jffs2_lock, RT_WAITING_FOREVER);
    /* lseek() does not take the lock: file->pos can change during the read. */
    pos = __atomic_load_n(&file->pos, __ATOMIC_RELAXED);
    jffs2_file->f_offset = pos;
    result = jffs2_file_read(jffs2_file, &uio_s);
    char_read = jffs2_file->f_offset - pos;
    if (result == 0)
        __atomic_store_n(&file->pos, pos + char_read, __ATOMIC_RELAXED);
    rt_mutex_release(&jffs2_lock);
    if (result)
    {
        return jffs2_result_to_dfs(result);
    }

    return char_read;
}

static int dfs_jffs2_write(struct dfs_fd* file,
                    const void* buf,
                    size_t len)
{
    off_t pos;
    int char_write;
    int result;

    if (file->fnode->type == FT_DIRECTORY)
        return -EISDIR;
    if (len == 0)
        return 0;

    RT_ASSERT(file->fnode->data != NULL);

    rt_mutex_take(&jffs2_lock, RT_WAITING_FOREVER);
    /* O_APPEND: every write goes to the end, not only the first. */
    if (file->flags & O_APPEND)
    {
        _get_size(file);
        pos = file->fnode->size;
    }
    else
    {
        pos = __atomic_load_n(&file->pos, __ATOMIC_RELAXED);    /* as for reads */
    }
    result = _write_at((cyg_file *)(file->fnode->data), pos, buf, len, &char_write);
    _get_size(file);
    if (result == 0)
        __atomic_store_n(&file->pos, pos + char_write, __ATOMIC_RELAXED);
    rt_mutex_release(&jffs2_lock);
    if (result)
    {
        return result;
    }

    return char_write;
}

/* Under jffs2_lock: 0 and the next name of a folder ("" at its end), or an error. */
static int _read_dir(cyg_file *dir, struct jffs2_dirent *entry)
{
    struct CYG_UIO_TAG uio_s;
    struct CYG_IOVEC_TAG iovec;
    int result;

    memset(&uio_s, 0, sizeof(uio_s));
    uio_s.uio_iov = &iovec;
    uio_s.uio_iov->iov_base = entry;
    uio_s.uio_iov->iov_len = sizeof(*entry);
    uio_s.uio_iovcnt = 1; //must be 1
    uio_s.uio_rw = UIO_READ;
    uio_s.uio_resid = sizeof(*entry);

    memset(entry, 0, sizeof(*entry));
    result = jffs2_dir_read(dir, &uio_s);
    if (result == 0 && uio_s.uio_resid != 0)
        entry->d_name[0] = '\0';

    return result;
}

static int dfs_jffs2_lseek(struct dfs_fd* file,
                    off_t offset)
{
    struct jffs2_dirent jffs2_d;
    size_t skip = offset / sizeof(struct dirent);
    int result = 0;

    if (offset < 0 || file->fnode->type != FT_DIRECTORY)
        return dfs_seek_any(file, offset);

    /* JFFS2 counts deleted entries too, so its position cannot be computed. */
    rt_mutex_take(&jffs2_lock, RT_WAITING_FOREVER);
    _rewind_dir((cyg_file *)file->data);
    for (; result == 0 && skip > 0; skip--)
    {
        result = _read_dir((cyg_file *)file->data, &jffs2_d);
        if (jffs2_d.d_name[0] == '\0')
            break;
    }
    rt_mutex_release(&jffs2_lock);
    if (result)
    {
        return jffs2_result_to_dfs(result);
    }

    return dfs_seek_any(file, offset);
}

/* return the size of  struct dirent*/
static int dfs_jffs2_getdents(struct dfs_fd* file,
                       struct dirent* dirp,
                       rt_uint32_t count)
{
    cyg_file * jffs2_file;
    struct jffs2_dirent jffs2_d;
    struct dirent * d;
    rt_uint32_t index;
#if !defined (CYGPKG_FS_JFFS2_RET_DIRENT_DTYPE)
    struct stat s;
    cyg_mtab_entry * mte;
#endif
    int result;

    jffs2_file = (cyg_file*)(file->data);
    RT_ASSERT(jffs2_file != RT_NULL);
#if !defined (CYGPKG_FS_JFFS2_RET_DIRENT_DTYPE)
    mte = jffs2_file->f_mte;
#endif

    /* make integer count, usually count is 1 */
    count = (count / sizeof(struct dirent)) * sizeof(struct dirent);
    if (count == 0) return -EINVAL;

    index = 0;
    /* Held throughout: a file deleted between the reading of its name and
     * its stat would end the listing. */
    rt_mutex_take(&jffs2_lock, RT_WAITING_FOREVER);
    /* usually, the while loop should only be looped only once! */
    while (1)
    {
        off_t prev_offset = jffs2_file->f_offset;

        d = dirp + index;
        result = _read_dir(jffs2_file, &jffs2_d);
        /* if met a error or all entry are read over, break while*/
        if (result || jffs2_d.d_name[0] == '\0')
        {
            if (result && index > 0)
                jffs2_file->f_offset = prev_offset;
            break;
        }

        if (rt_strlen(jffs2_d.d_name) >= sizeof(d->d_name))
        {
            result = -ENAMETOOLONG;
            if (index > 0)
                jffs2_file->f_offset = prev_offset;
            break;
        }
        memset(d, 0, sizeof(*d));
        dfs_dirent_fill(d, jffs2_d.d_name, DT_UNKNOWN);
#if defined (CYGPKG_FS_JFFS2_RET_DIRENT_DTYPE)
        switch(jffs2_d.d_type & S_IFMT)
        {
        case S_IFREG: d->d_type = DT_REG; break;
        case S_IFDIR: d->d_type = DT_DIR; break;
        default: break;
        }
#else
        result = jffs2_ops_stat(mte, (cyg_dir)jffs2_file->f_data, jffs2_d.d_name, &s);
        if (result)
        {
            if (index > 0)
                jffs2_file->f_offset = prev_offset;
            break;
        }
        /* convert to dfs stat structure */
        switch(s.st_mode & S_IFMT)
        {
        case S_IFREG: d->d_type = DT_REG; break;
        case S_IFDIR: d->d_type = DT_DIR; break;
        default: break;
        }
#endif
        index++;
        if (index * sizeof(struct dirent) >= count)
        {
            break;
        }
    }
    if (index > 0)
        file->pos += index * sizeof(struct dirent);
    rt_mutex_release(&jffs2_lock);
    /* An error after some entries: the next call reports it. */
    if (result && index == 0)
    {
        return jffs2_result_to_dfs(result);
    }
    return index * sizeof(struct dirent);
}

static const struct dfs_file_ops _jffs2_fops =
{
    dfs_jffs2_open,
    dfs_jffs2_close,
    dfs_jffs2_ioctl,
    dfs_jffs2_read,
    dfs_jffs2_write,
    dfs_flush_none,
    dfs_jffs2_lseek,
    dfs_jffs2_getdents,
};

/*
 * File system operations
 */

static int dfs_jffs2_mount_locked(struct dfs_filesystem* fs,
                    unsigned long rwflag,
                    const void* data)
{
    unsigned index;
    struct cyg_mtab_entry * mte;
    int result;

    /* find a empty entry in partition table */
    for (index = 0; index < DEVICE_PART_MAX; index ++)
    {
        if (device_partition[index].dev == RT_NULL)
        {
            break;
        }
    }
    if (index == DEVICE_PART_MAX)
    {
        return -ENOSPC;
    }

    mte = rt_calloc(1, sizeof(struct cyg_mtab_entry));
    if (mte == RT_NULL)
    {
        return -ENOMEM;
    }

    mte->name = fs->path;
    mte->fsname = "jffs2";
    mte->fs = &jffs2_fste;
    mte->devname = NULL;
    /* note that, i use mte->data to store rtt's device
     * while, in jffs2_mount, mte->data will be copy into
     * s_dev in struct super_block, and mte->data will be
     * filled with jffs2_sb(see the source of jffs2_mount.
     */
    mte->data = (CYG_ADDRWORD)fs->dev_id;

    device_partition[index].dev = RT_MTD_NOR_DEVICE(fs->dev_id);
    /* after jffs2_mount, mte->data will not be dev_id any more */
    result = jffs2_mount(NULL, mte);
    if (result != 0)
    {
        device_partition[index].dev = NULL;
        rt_free(mte);
        return jffs2_result_to_dfs(result);
    }

    /* save this pointer */
    device_partition[index].mte = mte;
    return 0;
}

static int dfs_jffs2_mount(struct dfs_filesystem *fs, unsigned long rwflag, const void *data)
{
    int result;

    if (!rt_mtd_is_nor_device(fs->dev_id))
        return -EINVAL;
    /* Shared caches/compressors are created on first mount and destroyed on
     * last unmount. Serialize that lifecycle with other filesystem calls. */
    rt_mutex_take(&jffs2_lock, RT_WAITING_FOREVER);
    result = dfs_jffs2_mount_locked(fs, rwflag, data);
    rt_mutex_release(&jffs2_lock);
    return result;
}

static int dfs_jffs2_unmount_locked(struct dfs_filesystem* fs)
{
    int result;
    unsigned index;

    /* find device index, then umount it */
    for (index = 0; index < DEVICE_PART_MAX; index++)
    {
        if (device_partition[index].dev == RT_MTD_NOR_DEVICE(fs->dev_id))
        {
            result = jffs2_umount(device_partition[index].mte);
            if (result) return jffs2_result_to_dfs(result);

            rt_free(device_partition[index].mte);
            device_partition[index].dev = NULL;
            device_partition[index].mte = NULL;
            return RT_EOK;
        }
    }

    return -ENOENT;
}

static int dfs_jffs2_unmount(struct dfs_filesystem *fs)
{
    int result;
    rt_mutex_take(&jffs2_lock, RT_WAITING_FOREVER);
    result = dfs_jffs2_unmount_locked(fs);
    rt_mutex_release(&jffs2_lock);
    return result;
}

/* An erased partition is an empty jffs2: mounting writes what it needs. */
static int dfs_jffs2_mkfs(rt_device_t dev_id, const char *fs_name)
{
    struct rt_mtd_nor_device *mtd = RT_MTD_NOR_DEVICE(dev_id);
    unsigned index;
    rt_uint32_t block;
    int result = 0;

    if (!rt_mtd_is_nor_device(dev_id))
        return -EINVAL;

    rt_mutex_take(&jffs2_lock, RT_WAITING_FOREVER);
    for (index = 0; index < DEVICE_PART_MAX; index++)
    {
        if (device_partition[index].dev == mtd)
            result = -EBUSY;
    }
    for (block = 0; result == 0 && block < mtd->block_end - mtd->block_start; block++)
    {
        /* Offsets count from the start of the partition, see jffs2_flash_erase() */
        if (rt_mtd_nor_erase_block(mtd, (rt_off_t)block * mtd->block_size, mtd->block_size) != RT_EOK)
            result = -EIO;
    }
    rt_mutex_release(&jffs2_lock);

    return result;
}

static int dfs_jffs2_statfs(struct dfs_filesystem* fs,
                     struct statfs *buf)
{
    /* since the limit of unsigned long, so the max size of flash device is 4G */
    struct cyg_mtab_entry * mte;
    struct jffs2_fs_info info;
    int result;

    /* Waits for a mount in progress (msh `df` during boot) and keeps
     * unmount from freeing mte underneath */
    rt_mutex_take(&jffs2_lock, RT_WAITING_FOREVER);
    result = _find_fs(&mte, fs->dev_id);
    if (result || mte->data == 0)
    {
        rt_mutex_release(&jffs2_lock);
        return -ENOENT;
    }

    jffs2_get_info_from_sb((void *)mte->data, &info);
    rt_mutex_release(&jffs2_lock);
    buf->f_bsize = info.sector_size;
    buf->f_blocks = info.nr_blocks;
    buf->f_bfree = info.free_size / info.sector_size;

    return 0;
}

static int dfs_jffs2_unlink(struct dfs_filesystem* fs, const char* path)
{
    int result;
    struct stat s;
    cyg_mtab_entry * mte;

    /* deal path */
    if (path[0] == '/')
    {
        path++;
    }

    /* Held from the lookup to the last use of mte (see dfs_jffs2_open) */
    rt_mutex_take(&jffs2_lock, RT_WAITING_FOREVER);
    result = _find_fs(&mte, fs->dev_id);
    if (result)
    {
        rt_mutex_release(&jffs2_lock);
        return -ENOENT;
    }

    /* judge file type, dir is to be delete by rmdir, others by unlink */
    result = jffs2_ops_stat(mte, mte->root, path, &s);
    if (result)
    {
        rt_mutex_release(&jffs2_lock);
        return jffs2_result_to_dfs(result);
    }

    switch(s.st_mode & S_IFMT)
    {
    case S_IFREG:
        result = jffs2_file_unlink(mte, mte->root, path);
        break;
    case S_IFDIR:
        result = jffs2_rmdir(mte, mte->root, path);
        if (result == EPERM || result == -EPERM)
            result = -ENOTEMPTY;    /* it is a folder */
        break;
    default:
        /* unknown file type */
        rt_mutex_release(&jffs2_lock);
        return -1;
    }
    rt_mutex_release(&jffs2_lock);
    if (result)
    {
        return jffs2_result_to_dfs(result);
    }
    return 0;
}

static int dfs_jffs2_stat(struct dfs_filesystem* fs, const char *path, struct stat *st)
{
    int result;
    struct stat s;
    cyg_mtab_entry * mte;

    /* deal the path for jffs2 */
    if (path[0] == '/' && path[1] == 0)
    {
        path = jffs2_root_path;
    }
    else if (path[0] == '/')
    {
        path++;
    }

    /* Held from the lookup to the last use of mte (see dfs_jffs2_open) */
    rt_mutex_take(&jffs2_lock, RT_WAITING_FOREVER);
    result = _find_fs(&mte, fs->dev_id);
    if (result)
    {
        rt_mutex_release(&jffs2_lock);
        return -ENOENT;
    }

    result = jffs2_ops_stat(mte, mte->root, path, &s);
    rt_mutex_release(&jffs2_lock);

    if (result)
    {
        return jffs2_result_to_dfs(result);
    }
    *st = s;

    return 0;
}

static int dfs_jffs2_rename(struct dfs_filesystem* fs,
                     const char* oldpath,
                     const char* newpath)
{
    int result;
    cyg_mtab_entry * mte;
    struct stat from, to;

    if (*oldpath == '/')
    {
        oldpath += 1;
    }
    if (*newpath == '/')
    {
        newpath += 1;
    }
    /* Held from the lookup to the last use of mte (see dfs_jffs2_open) */
    rt_mutex_take(&jffs2_lock, RT_WAITING_FOREVER);
    result = _find_fs(&mte, fs->dev_id);
    if (result)
    {
        rt_mutex_release(&jffs2_lock);
        return -ENOENT;
    }
    result = jffs2_ops_stat(mte, mte->root, oldpath, &from);
    /* JFFS2 replaces a folder with all that is in it, and mixes up its folders
     * if it refuses. DFS deletes an empty one first, on -EEXIST. */
    if (result == 0 && jffs2_ops_stat(mte, mte->root, newpath, &to) == 0 &&
        (S_ISDIR(from.st_mode) || S_ISDIR(to.st_mode)))
        result = -EEXIST;
    if (result == 0)
        result = jffs2_rename(mte, mte->root, oldpath, mte->root, newpath);
    rt_mutex_release(&jffs2_lock);
    if (result)
    {
        return jffs2_result_to_dfs(result);
    }
    return 0;
}

static const struct dfs_filesystem_ops _jffs2_ops =
{
    "jffs2",
    DFS_FS_FLAG_DEFAULT,
    &_jffs2_fops,

    dfs_jffs2_mount,
    dfs_jffs2_unmount,
    dfs_jffs2_mkfs,
    dfs_jffs2_statfs,

    dfs_jffs2_unlink,
    dfs_jffs2_stat,
    dfs_jffs2_rename,
};

int dfs_jffs2_init(void)
{
    /* register JFFS2 file system */
    dfs_register(&_jffs2_ops);

    /* initialize mutex */
    if (rt_mutex_init(&jffs2_lock, "jffs2lock", RT_IPC_FLAG_FIFO) != RT_EOK)
    {
        rt_kprintf("JFFS2: mutex initialization failed\n");
    }
    return 0;
}
INIT_COMPONENT_EXPORT(dfs_jffs2_init);
