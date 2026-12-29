/*
 * Copyright (c) 2006-2018, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2018-02-11     Bernard      Ignore O_CREAT flag in open.
 */
#include <limits.h>
#include <rtthread.h>
#include <rtdevice.h>

#include <dfs.h>
#include <dfs_fs.h>
#include <dfs_file.h>
#include <dfs_common.h>

#include "devfs.h"

/* DT_xxx of a device; S_IFxxx is the same number << 12. */
static rt_uint8_t devfs_d_type(struct rt_object *object)
{
    switch (((rt_device_t)object)->type)
    {
    case RT_Device_Class_Bus:
        return DT_DIR;
    case RT_Device_Class_Block:
        return DT_BLK;
    case RT_Device_Class_Pipe:
        return DT_FIFO;
    case RT_Device_Class_Char:
        return DT_CHR;
    default:
        return DT_REG;
    }
}

/*
 * File operations
 */

/*
 * rt_device_open() returns RT-Thread codes (rtdef.h). RT_ERROR..RT_EINVAL
 * are 1..10, numbers that POSIX gives to other errors (-RT_ENOMEM is -EIO,
 * -RT_EBUSY is -E2BIG), so they are translated rather than passed on. A
 * negative code past that range is a POSIX errno from a driver that already
 * speaks it, such as -ENODEV.
 */
static int devfs_rt_errno(rt_err_t result, rt_bool_t opened)
{
    switch (result)
    {
    case RT_EOK:
        return 0;
    case -RT_ENOSYS:
        /* From the open op this means there was nothing to do, and
         * rt_device_open() counted the device as opened. From init it is a
         * failure that takes no reference. */
        return opened ? 0 : -ENODEV;
    case -RT_ERROR:
    case -RT_EIO:
        return -EIO;
    case -RT_ETIMEOUT:
        return -ETIMEDOUT;
    case -RT_EFULL:
        return -ENOSPC;
    case -RT_EEMPTY:
        return -ENODATA;
    case -RT_ENOMEM:
        return -ENOMEM;
    case -RT_EBUSY:
        return -EBUSY;
    case -RT_EINTR:
        return -EINTR;
    case -RT_EINVAL:
        return -EINVAL;
    default:
        /* A positive code is a failure too: the device was not opened. */
        return result < 0 ? dfs_open_errno((int)result) : -EIO;
    }
}

int devfs_device_open(rt_device_t device, rt_uint16_t oflag)
{
    /* Whether rt_device_open() took a reference. RT_DEVICE_FLAG_ACTIVATED
     * would not do: a close can clear it (hwtimer does). */
    rt_uint8_t refs = device->ref_count;
    rt_err_t result = rt_device_open(device, oflag);

    return devfs_rt_errno(result, device->ref_count != refs);
}

int dfs_device_fs_open(struct dfs_fd *file)
{
    rt_err_t result;
    rt_device_t device;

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
#ifdef RT_USING_DEV_BUS
    else if (file->flags & O_CREAT)
    {
        if (!(file->flags & O_DIRECTORY))
        {
            return -ENOSYS;
        }
        /* regester bus device */
        if (rt_device_bus_create(&file->fnode->path[1], 0) == RT_NULL)
        {
            return -EEXIST;
        }
    }
#endif

    device = rt_device_find(&file->fnode->path[1]);
    if (device == RT_NULL)
    {
        return -ENODEV;
    }
    /* A bus is a folder, and what /dev/shm is mounted on. */
    if ((file->flags & O_DIRECTORY) && device->type != RT_Device_Class_Bus)
    {
        return -ENOTDIR;
    }

    /* A driver without an open callback cannot be opened: later opens of
     * the path would call it through the fnode. */
    result = -EIO;
#ifdef RT_USING_POSIX
    if (device->fops)
    {
        /* use device fops */
        file->fnode->fops = device->fops;
        file->fnode->data = (void *)device;

        /* Later opens of this path call fops->open from dfs_file_open(),
         * which applies the same rules. */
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
    else
#endif
    {
        result = devfs_device_open(device, RT_DEVICE_OFLAG_RDWR);
        if (result == 0)
        {
            file->fnode->data = device;
            file->fnode->type = FT_DEVICE;
            return RT_EOK;
        }
    }

    file->fnode->data = RT_NULL;
    /* open device failed. */
    return result;
}

int dfs_device_fs_close(struct dfs_fd *file)
{
    rt_err_t result;
    rt_device_t dev_id;

    RT_ASSERT(file != RT_NULL);
    RT_ASSERT(file->fnode->ref_count > 0);

    if (file->fnode->type == FT_DIRECTORY && (file->fnode->path[0] == '/') && (file->fnode->path[1] == '\0'))
    {
        dfs_name_list_free(file);
        return 0;
    }

    if (file->fnode->ref_count > 1)
    {
        return 0;
    }

    /* get device handler */
    dev_id = (rt_device_t)file->fnode->data;
    RT_ASSERT(dev_id != RT_NULL);

    /* close device handler */
    result = rt_device_close(dev_id);
    if (result == RT_EOK)
    {
        file->fnode->data = RT_NULL;

        return RT_EOK;
    }

    return -EIO;
}

int dfs_device_fs_ioctl(struct dfs_fd *file, int cmd, void *args)
{
    rt_err_t result;
    rt_device_t dev_id;

    RT_ASSERT(file != RT_NULL);

    if (file->fnode->type == FT_DIRECTORY ||
        ((file->fnode->path[0] == '/') && (file->fnode->path[1] == '\0')))
        return -EINVAL;

    /* get device handler */
    dev_id = (rt_device_t)file->fnode->data;
    RT_ASSERT(dev_id != RT_NULL);

    /* close device handler */
    result = rt_device_control(dev_id, cmd, args);
    if (result == RT_EOK)
        return RT_EOK;

    return result;
}

/* Block devices count in sectors, files in bytes. Parts of a sector go through
 * a buffer; writing one reads it first. */
static int devfs_block_rw(struct dfs_fd *file, rt_device_t dev, rt_uint8_t *buf,
                          size_t count, rt_bool_t write)
{
    struct rt_device_blk_geometry geometry;
    rt_uint8_t *sector = RT_NULL;
    rt_uint64_t size;
    rt_size_t bytes;
    size_t done = 0;
    int result = 0;
    /* lseek() takes no lock: file->pos can change meanwhile, to a position that
     * is not within the size checked here. */
    off_t pos = __atomic_load_n(&file->pos, __ATOMIC_RELAXED);

    rt_memset(&geometry, 0, sizeof(geometry));
    if (rt_device_control(dev, RT_DEVICE_CTRL_BLK_GETGEOME, &geometry) != RT_EOK ||
        geometry.bytes_per_sector == 0)
        return -EIO;
    bytes = geometry.bytes_per_sector;
    size = (rt_uint64_t)geometry.sector_count * bytes;
    if ((rt_uint64_t)pos >= size)
        return (write && count > 0) ? -ENOSPC : 0;
    if (count > size - pos)
        count = size - pos;
    if (count > INT_MAX)
        count = INT_MAX;

    while (done < count)
    {
        rt_off_t first = pos / bytes;
        rt_size_t skip = pos % bytes;
        rt_size_t length = count - done;

        result = -EIO;
        if (skip == 0 && length >= bytes)
        {
            rt_size_t sectors = length / bytes;

            length = sectors * bytes;
            if ((write ? rt_device_write(dev, first, buf + done, sectors) :
                         rt_device_read(dev, first, buf + done, sectors)) != sectors)
                break;
        }
        else
        {
            if (length > bytes - skip)
                length = bytes - skip;
            if (sector == RT_NULL && (sector = rt_malloc(bytes)) == RT_NULL)
            {
                result = -ENOMEM;
                break;
            }
            if (rt_device_read(dev, first, sector, 1) != 1)
                break;
            if (write)
            {
                rt_memcpy(sector + skip, buf + done, length);
                if (rt_device_write(dev, first, sector, 1) != 1)
                    break;
            }
            else
            {
                rt_memcpy(buf + done, sector + skip, length);
            }
        }
        pos += length;
        done += length;
        result = 0;
    }
    rt_free(sector);
    if (done > 0)
        __atomic_store_n(&file->pos, pos, __ATOMIC_RELAXED);

    /* An error after some data: the next call reports it. */
    return done > 0 ? (int)done : result;
}

int dfs_device_fs_read(struct dfs_fd *file, void *buf, size_t count)
{
    int result;
    rt_device_t dev_id;

    RT_ASSERT(file != RT_NULL);

    if (file->fnode->type == FT_DIRECTORY ||
        ((file->fnode->path[0] == '/') && (file->fnode->path[1] == '\0')))
        return -EISDIR;

    /* get device handler */
    dev_id = (rt_device_t)file->fnode->data;
    RT_ASSERT(dev_id != RT_NULL);

    if (dev_id->type == RT_Device_Class_Block)
        return devfs_block_rw(file, dev_id, buf, count, RT_FALSE);

    /* read device data */
    result = rt_device_read(dev_id, file->pos, buf, count);
    if (result > 0)
        file->pos += result;

    return result;
}

int dfs_device_fs_write(struct dfs_fd *file, const void *buf, size_t count)
{
    int result;
    rt_device_t dev_id;

    RT_ASSERT(file != RT_NULL);

    if (file->fnode->type == FT_DIRECTORY ||
        ((file->fnode->path[0] == '/') && (file->fnode->path[1] == '\0')))
        return -EISDIR;

    /* get device handler */
    dev_id = (rt_device_t)file->fnode->data;
    RT_ASSERT(dev_id != RT_NULL);

    if (dev_id->type == RT_Device_Class_Block)
        return devfs_block_rw(file, dev_id, (rt_uint8_t *)buf, count, RT_TRUE);

    /* write device data */
    result = rt_device_write(dev_id, file->pos, buf, count);
    if (result > 0)
        file->pos += result;

    return result;
}

int dfs_device_fs_lseek(struct dfs_fd *file, off_t offset)
{
    RT_ASSERT(file != RT_NULL);
    /* A disk can have more than 2 GB, but no folder has such positions. */
    if (file->fnode->type == FT_DIRECTORY && offset > INT_MAX)
        return -EOVERFLOW;

    return dfs_seek_any(file, offset);
}

static int dfs_device_fs_poll(struct dfs_fd *fd, struct rt_pollreq *req)
{
    int mask = 0;

    return mask;
}

static void devfs_copy_names(struct dfs_fd *file, struct dfs_name_list *names)
{
    dfs_name_list_add_objects(names, RT_Object_Class_Device, devfs_d_type);
}

int dfs_device_fs_getdents(struct dfs_fd *file, struct dirent *dirp, uint32_t count)
{
    return dfs_name_list_getdents(file, dirp, count, devfs_copy_names);
}

static const struct dfs_file_ops _device_fops =
{
    dfs_device_fs_open,
    dfs_device_fs_close,
    dfs_device_fs_ioctl,
    dfs_device_fs_read,
    dfs_device_fs_write,
    RT_NULL,                    /* flush */
    dfs_device_fs_lseek,
    dfs_device_fs_getdents,
    dfs_device_fs_poll,
};

/*
 * File system operations
 */

int dfs_device_fs_mount(struct dfs_filesystem *fs, unsigned long rwflag, const void *data)
{
    return RT_EOK;
}

int dfs_device_fs_unlink(struct dfs_filesystem *fs, const char *path)
{
#ifdef RT_USING_DEV_BUS
    rt_device_t dev_id;

    dev_id = rt_device_find(&path[1]);
    if (dev_id == RT_NULL)
    {
        return -1;
    }
    if (dev_id->type != RT_Device_Class_Bus)
    {
        return -1;
    }
    rt_device_bus_destroy(dev_id);
#endif
    return RT_EOK;
}

int dfs_device_fs_stat(struct dfs_filesystem *fs, const char *path, struct stat *st)
{
    rt_device_t dev_id;
    rt_uint32_t type = S_IFDIR;

    /* not the root directory */
    if ((path[0] != '/') || (path[1] != '\0'))
    {
        /* It may be removed and freed right after. */
        rt_enter_critical();
        dev_id = rt_device_find(&path[1]);
        if (dev_id != RT_NULL)
            type = devfs_d_type(&dev_id->parent) << 12;
        rt_exit_critical();

        if (dev_id == RT_NULL)
            return -ENOENT;
    }
    dfs_stat_fill(st, type, 0);

    return RT_EOK;
}

static const struct dfs_filesystem_ops _device_fs =
{
    "devfs",
    /* Also for the lseek of a driver's own file operations. */
    DFS_FS_FLAG_DEFAULT | DFS_FS_FLAG_LSEEK_POS,
    &_device_fops,
    dfs_device_fs_mount,
    RT_NULL, /*unmount*/
    RT_NULL, /*mkfs*/
    RT_NULL, /*statfs*/
    dfs_device_fs_unlink,
    dfs_device_fs_stat,
    RT_NULL, /*rename*/
};

int devfs_init(void)
{
    /* register device file system */
    dfs_register(&_device_fs);

    return 0;
}
