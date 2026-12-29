/*
 * Copyright (c) 2006-2018, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 */

#include <stdio.h>
#include <rtthread.h>
#include <dfs_fs.h>
#include <dfs.h>
#include <dfs_file.h>
#include <dfs_common.h>

#include <rpc/rpc.h>

#include "mount.h"
#include "nfs.h"

#define DFS_NFS_MAX_MTU  0x540

#ifdef _WIN32
#define strtok_r strtok_s
#endif

/* An open file or folder. Every descriptor has its own (file->data): the
 * server can have replaced what an earlier open of the path found. */
struct nfs_file
{
    nfs_fh3 handle;

    /* A folder: the reply being listed, its next entry, and what to ask for
     * after it. */
    READDIR3res res;
    entry3 *entry;
    cookie3 cookie;
    cookieverf3 cookieverf;
    bool_t eof;
};

#define HOST_LENGTH         256
#define EXPORT_PATH_LENGTH  256

struct nfs_filesystem
{
    nfs_fh3 root_handle;
    CLIENT *nfs_client;
    CLIENT *mount_client;
    rt_uint32_t opens;      /* open descriptors, under nfs_lock() */

    char host[HOST_LENGTH];
    char export[EXPORT_PATH_LENGTH];
};

typedef struct nfs_filesystem nfs_filesystem;
typedef struct nfs_file nfs_file;

/* Recursive. The RPC layer holds it during a call: one runs at a time. */
static struct rt_mutex nfs_mutex;

void nfs_lock(void)
{
    rt_mutex_take(&nfs_mutex, RT_WAITING_FOREVER);
}

void nfs_unlock(void)
{
    rt_mutex_release(&nfs_mutex);
}

/* The result of a call. @status is where its reply starts. */
static int _result(enum clnt_stat called, const nfsstat3 *status)
{
    if (called != RPC_SUCCESS)
    {
        rt_kprintf("nfs: no valid answer from the server (%d)\n", called);
        return -EIO;
    }

    switch (*status)
    {
    case NFS3ERR_NAMETOOLONG:
        return -ENAMETOOLONG;
    case NFS3ERR_NOTEMPTY:
        return -ENOTEMPTY;
    case NFS3ERR_DQUOT:
        return -EDQUOT;
    case NFS3ERR_STALE:
        return -ESTALE;
    default:
        /* The others up to here are the errno of the same number. */
        return (unsigned int)*status <= NFS3ERR_MLINK ? -(int)*status : -EIO;
    }
}

/* Under the lock until its result is read: the next call of the client
 * overwrites that. */
#define NFS_CALL(nfs, proc, args, res)                  \
({                                                      \
    int _r;                                             \
    nfs_lock();                                         \
    _r = _result(proc(args, res, (nfs)->nfs_client), &(res)->status); \
    nfs_unlock();                                       \
    _r;                                                 \
})

static int _copy_handle(nfs_fh3 *dest, const nfs_fh3 *source)
{
    dest->data.data_len = 0;
    dest->data.data_val = rt_malloc(source->data.data_len);
    if (dest->data.data_val == NULL)
        return -ENOMEM;

    dest->data.data_len = source->data.data_len;
    memcpy(dest->data.data_val, source->data.data_val, source->data.data_len);

    return 0;
}

static void _free_handle(nfs_fh3 *handle)
{
    xdr_free((xdrproc_t)xdr_nfs_fh3, (char *)handle);
}

/* Finds the first @length characters of @path. With 0 the caller has to free
 * the handle. */
static int _lookup(nfs_filesystem *nfs, const char *path, size_t length, nfs_fh3 *handle)
{
    LOOKUP3args args;
    LOOKUP3res res;
    char *copy, *rest;
    int result;
    int again = 10;

    copy = rt_malloc(length + 1);
    if (copy == NULL)
        return -ENOMEM;

    do
    {
        char *cursor;

        memcpy(copy, path, length);
        copy[length] = '\0';
        cursor = copy;

        result = _copy_handle(handle, &nfs->root_handle);
        while (result == 0 && (args.what.name = strtok_r(cursor, "/", &rest)) != NULL)
        {
            cursor = NULL;
            args.what.dir = *handle;
            memset(&res, 0, sizeof(res));
            result = NFS_CALL(nfs, nfsproc3_lookup_3, args, &res);
            _free_handle(handle);
            if (result == 0)
                result = _copy_handle(handle, &res.LOOKUP3res_u.resok.object);
            xdr_free((xdrproc_t)xdr_LOOKUP3res, (char *)&res);
        }
        /* A folder on the way was removed since: is there another one? */
    } while (result == -ESTALE && again-- > 0);
    rt_free(copy);

    return result;
}

/* Finds the folder @path is in. With 0 the caller has to free where->dir. */
static int _lookup_parent(nfs_filesystem *nfs, const char *path, diropargs3 *where)
{
    const char *name = strrchr(path, '/');

    name = (name == NULL) ? path : name + 1;
    if (name[0] == '\0')
        return -EBUSY;      /* the root */
    where->name = (char *)name;

    return _lookup(nfs, path, name - path, &where->dir);
}

static int _get_attributes(nfs_filesystem *nfs, const nfs_fh3 *handle, fattr3 *attributes)
{
    GETATTR3args args;
    GETATTR3res res;
    int result;

    args.object = *handle;
    memset(&res, 0, sizeof(res));
    result = NFS_CALL(nfs, nfsproc3_getattr_3, args, &res);
    if (result == 0)
        *attributes = res.GETATTR3res_u.resok.obj_attributes;
    xdr_free((xdrproc_t)xdr_GETATTR3res, (char *)&res);

    return result;
}

/*
 * File operations
 */

static nfs_filesystem *_filesystem_of(struct dfs_fd *file)
{
    RT_ASSERT(file->fnode->fs != NULL);
    RT_ASSERT(file->fnode->fs->data != NULL);

    return (nfs_filesystem *)file->fnode->fs->data;
}

/* Never UNCHECKED: some servers empty a file that exists then. */
static int _create(nfs_filesystem *nfs, const char *path)
{
    CREATE3args args;
    CREATE3res res;
    int result;

    memset(&args, 0, sizeof(args));     /* no attribute set */
    result = _lookup_parent(nfs, path, &args.where);
    if (result < 0)
        return result;

    args.how.mode = GUARDED;
    args.how.createhow3_u.obj_attributes.mode.set_it = TRUE;
    args.how.createhow3_u.obj_attributes.mode.set_mode3_u.mode = 0664;

    memset(&res, 0, sizeof(res));
    result = NFS_CALL(nfs, nfsproc3_create_3, args, &res);
    xdr_free((xdrproc_t)xdr_CREATE3res, (char *)&res);
    _free_handle(&args.where.dir);

    return result;
}

static int _mkdir(nfs_filesystem *nfs, const char *path)
{
    MKDIR3args args;
    MKDIR3res res;
    int result;

    memset(&args, 0, sizeof(args));     /* no attribute set */
    result = _lookup_parent(nfs, path, &args.where);
    if (result < 0)
        return result;

    args.attributes.mode.set_it = TRUE;
    args.attributes.mode.set_mode3_u.mode = 0755;

    memset(&res, 0, sizeof(res));
    result = NFS_CALL(nfs, nfsproc3_mkdir_3, args, &res);
    xdr_free((xdrproc_t)xdr_MKDIR3res, (char *)&res);
    _free_handle(&args.where.dir);

    return result;
}

static int _set_size(nfs_filesystem *nfs, const nfs_fh3 *handle, off_t size)
{
    SETATTR3args args;
    SETATTR3res res;
    int result;

    memset(&args, 0, sizeof(args));
    args.object = *handle;
    args.new_attributes.size.set_it = TRUE;
    args.new_attributes.size.set_size3_u.size = size;

    memset(&res, 0, sizeof(res));
    result = NFS_CALL(nfs, nfsproc3_setattr_3, args, &res);
    xdr_free((xdrproc_t)xdr_SETATTR3res, (char *)&res);

    return result;
}

static int nfs_open(struct dfs_fd *file)
{
    nfs_filesystem *nfs = _filesystem_of(file);
    const char *path = file->fnode->path;
    rt_bool_t folder = (file->flags & O_DIRECTORY) != 0;
    rt_bool_t create = (file->flags & O_CREAT) != 0;
    rt_bool_t exclusive = create && (folder || (file->flags & O_EXCL));
    fattr3 attributes;
    nfs_file *fd;
    int result = 0;

    RT_ASSERT(file->fnode->ref_count > 0);
    if (file->fnode->ref_count > 1)
        result = dfs_open_again(file);
    if (result < 0)
        return result;

    fd = rt_calloc(1, sizeof(*fd));
    if (fd == NULL)
        return -ENOMEM;

    result = exclusive ? -ENOENT : _lookup(nfs, path, strlen(path), &fd->handle);
    if (result == -ENOENT && create)
    {
        result = folder ? _mkdir(nfs, path) : _create(nfs, path);
        if (result == -EEXIST && !exclusive)
            result = 0;     /* another client was faster */
        if (result == 0)
            result = _lookup(nfs, path, strlen(path), &fd->handle);
    }
    if (result < 0)
        goto fail;

    /* A write through another descriptor must not come between the reading
     * of the size and the setting of fnode->size. */
    nfs_lock();
    result = _get_attributes(nfs, &fd->handle, &attributes);
    if (result == 0 && folder != (attributes.type == NFS3DIR))
        result = folder ? -ENOTDIR : -EISDIR;
    if (result == 0 && folder && (file->flags & O_ACCMODE) != O_RDONLY)
        result = -EISDIR;
    if (result == 0 && !folder && (file->flags & O_TRUNC) && (file->flags & O_ACCMODE) != O_RDONLY)
    {
        result = _set_size(nfs, &fd->handle, 0);
        attributes.size = 0;
    }
    if (result < 0)
    {
        nfs_unlock();
        _free_handle(&fd->handle);
        goto fail;
    }

    nfs->opens ++;
    file->data = fd;
    file->fnode->type = folder ? FT_DIRECTORY : FT_REGULAR;
    file->fnode->size = folder ? 0 : attributes.size;
    file->pos = (!folder && (file->flags & O_APPEND)) ? attributes.size : 0;
    nfs_unlock();

    return 0;

fail:
    rt_free(fd);

    return result;
}

static int nfs_close(struct dfs_fd *file)
{
    nfs_filesystem *nfs = _filesystem_of(file);
    nfs_file *fd = (nfs_file *)file->data;

    RT_ASSERT(fd != NULL);
    _free_handle(&fd->handle);
    xdr_free((xdrproc_t)xdr_READDIR3res, (char *)&fd->res);
    rt_free(fd);
    file->data = NULL;

    nfs_lock();
    nfs->opens --;
    nfs_unlock();

    return 0;
}

static int nfs_ioctl(struct dfs_fd *file, int cmd, void *args)
{
    nfs_file *fd = (nfs_file *)file->data;
    off_t length;
    int result;

    if (cmd != RT_FIOFTRUNCATE)
        return -ENOSYS;
    if (args == NULL || file->fnode->type != FT_REGULAR)
        return -EINVAL;
    if ((file->flags & O_ACCMODE) == O_RDONLY)
        return -EBADF;
    length = *(off_t *)args;
    if (length < 0)
        return -EINVAL;

    /* A write must not come between the call and the new size. */
    nfs_lock();
    result = _set_size(_filesystem_of(file), &fd->handle, length);
    if (result == 0)
        file->fnode->size = length;
    nfs_unlock();

    return result;
}

static int nfs_read(struct dfs_fd *file, void *buf, size_t count)
{
    nfs_filesystem *nfs = _filesystem_of(file);
    nfs_file *fd = (nfs_file *)file->data;
    READ3args args;
    READ3res res;
    size_t total = 0;
    size_t bytes;
    bool_t eof = FALSE;
    int result = 0;
    off_t pos;

    if (file->fnode->type == FT_DIRECTORY)
        return -EISDIR;
    if (count == 0)
        return 0;

    RT_ASSERT(fd != NULL);
    args.file = fd->handle;
    /* lseek() takes no lock: file->pos can change between two calls. */
    pos = __atomic_load_n(&file->pos, __ATOMIC_RELAXED);
    while (result == 0 && total < count && !eof)
    {
        args.offset = pos;
        args.count = (count - total) > DFS_NFS_MAX_MTU ? DFS_NFS_MAX_MTU : (count - total);

        memset(&res, 0, sizeof(res));
        result = NFS_CALL(nfs, nfsproc3_read_3, args, &res);
        if (result == 0)
        {
            bytes = res.READ3res_u.resok.data.data_len;
            if (bytes > args.count)
            {
                result = -EIO;      /* more than buf has room for */
            }
            else
            {
                if (bytes > 0)
                    memcpy((char *)buf + total, res.READ3res_u.resok.data.data_val, bytes);
                total += bytes;
                pos += bytes;
                eof = res.READ3res_u.resok.eof || bytes == 0;
            }
        }
        xdr_free((xdrproc_t)xdr_READ3res, (char *)&res);
    }
    if (total > 0)
        __atomic_store_n(&file->pos, pos, __ATOMIC_RELAXED);

    /* An error after some data: the next call reports it. */
    return total > 0 ? (int)total : result;
}

static int nfs_write(struct dfs_fd *file, const void *buf, size_t count)
{
    nfs_filesystem *nfs = _filesystem_of(file);
    nfs_file *fd = (nfs_file *)file->data;
    WRITE3args args;
    WRITE3res res;
    size_t total = 0;
    int result = 0;
    off_t pos;

    if (file->fnode->type == FT_DIRECTORY)
        return -EISDIR;
    if (count == 0)
        return 0;

    RT_ASSERT(fd != NULL);
    args.file = fd->handle;
    args.stable = FILE_SYNC;

    /* Appends of this board do not mix. */
    nfs_lock();
    pos = __atomic_load_n(&file->pos, __ATOMIC_RELAXED);    /* as for reads */
    if (file->flags & O_APPEND)
    {
        fattr3 attributes;

        /* Every write goes to the end, not only the first; others write too. */
        result = _get_attributes(nfs, &fd->handle, &attributes);
        if (result == 0)
            pos = attributes.size;
    }

    while (result == 0 && total < count)
    {
        args.offset = pos;
        args.count = (count - total) > DFS_NFS_MAX_MTU ? DFS_NFS_MAX_MTU : (count - total);
        args.data.data_len = args.count;
        args.data.data_val = (char *)buf + total;

        memset(&res, 0, sizeof(res));
        result = NFS_CALL(nfs, nfsproc3_write_3, args, &res);
        if (result == 0)
        {
            /* It may take less than it got. */
            if (res.WRITE3res_u.resok.count == 0 || res.WRITE3res_u.resok.count > args.count)
            {
                result = -EIO;
            }
            else
            {
                total += res.WRITE3res_u.resok.count;
                pos += res.WRITE3res_u.resok.count;
                if (file->fnode->size < pos)
                    file->fnode->size = pos;
            }
        }
        xdr_free((xdrproc_t)xdr_WRITE3res, (char *)&res);
    }
    if (total > 0)
        __atomic_store_n(&file->pos, pos, __ATOMIC_RELAXED);
    nfs_unlock();

    /* An error after some data: the next call reports it. */
    return total > 0 ? (int)total : result;
}

static int nfs_flush(struct dfs_fd *file)
{
    /* Writes are FILE_SYNC: the server has stored them. */
    return 0;
}

/* The name of the next entry, valid until the next call, or NULL at the end.
 * Under nfs_lock(), as its caller uses the name. */
static int _read_dir(nfs_filesystem *nfs, nfs_file *dir, const char **name)
{
    int result;

    *name = NULL;
    while (dir->entry == NULL)
    {
        READDIR3args args;

        if (dir->eof)
            return 0;

        xdr_free((xdrproc_t)xdr_READDIR3res, (char *)&dir->res);
        memset(&dir->res, 0, sizeof(dir->res));

        args.dir = dir->handle;
        args.cookie = dir->cookie;
        memcpy(&args.cookieverf, &dir->cookieverf, sizeof(cookieverf3));
        args.count = 1024;

        result = NFS_CALL(nfs, nfsproc3_readdir_3, args, &dir->res);
        if (result < 0)
            return result;

        memcpy(&dir->cookieverf, &dir->res.READDIR3res_u.resok.cookieverf, sizeof(cookieverf3));
        dir->entry = dir->res.READDIR3res_u.resok.reply.entries;
        /* No entry is the end too, or it would ask for ever. */
        dir->eof = dir->res.READDIR3res_u.resok.reply.eof || dir->entry == NULL;
    }

    *name = dir->entry->name;
    dir->cookie = dir->entry->cookie;
    dir->entry = dir->entry->nextentry;

    return 0;
}

/* As _read_dir(), without the entries DFS does not list. */
static int _read_name(nfs_filesystem *nfs, nfs_file *dir, const char **name)
{
    int result;

    do
    {
        result = _read_dir(nfs, dir, name);
    }
    while (*name != NULL && (strcmp(*name, ".") == 0 || strcmp(*name, "..") == 0));

    return result;
}

static int nfs_lseek(struct dfs_fd *file, off_t offset)
{
    nfs_filesystem *nfs = _filesystem_of(file);
    nfs_file *dir = (nfs_file *)file->data;
    size_t skip = offset / sizeof(struct dirent);
    const char *name;
    int result = 0;

    if (offset < 0 || file->fnode->type != FT_DIRECTORY)
        return dfs_seek_any(file, offset);

    /* A cookie means something to the server only: read up to the entry. */
    RT_ASSERT(dir != NULL);
    nfs_lock();
    dir->entry = NULL;
    dir->cookie = 0;
    memset(&dir->cookieverf, 0, sizeof(cookieverf3));
    dir->eof = FALSE;
    for (; result == 0 && skip > 0; skip --)
    {
        result = _read_name(nfs, dir, &name);
        if (name == NULL)
            break;
    }
    nfs_unlock();

    return result < 0 ? result : dfs_seek_any(file, offset);
}

/* A listing has no types. DT_UNKNOWN if the server does not tell. */
static rt_uint8_t _entry_type(nfs_filesystem *nfs, const nfs_file *dir, const char *name)
{
    LOOKUP3args args;
    LOOKUP3res res;
    rt_uint8_t type = DT_UNKNOWN;

    args.what.dir = dir->handle;
    args.what.name = (char *)name;
    memset(&res, 0, sizeof(res));
    if (NFS_CALL(nfs, nfsproc3_lookup_3, args, &res) == 0 &&
            res.LOOKUP3res_u.resok.obj_attributes.attributes_follow)
    {
        switch (res.LOOKUP3res_u.resok.obj_attributes.post_op_attr_u.attributes.type)
        {
        case NFS3REG: type = DT_REG; break;
        case NFS3DIR: type = DT_DIR; break;
        default: break;
        }
    }
    xdr_free((xdrproc_t)xdr_LOOKUP3res, (char *)&res);

    return type;
}

static int nfs_getdents(struct dfs_fd *file, struct dirent *dirp, uint32_t count)
{
    nfs_filesystem *nfs = _filesystem_of(file);
    nfs_file *dir = (nfs_file *)file->data;
    rt_uint32_t index;
    const char *name;
    int result = 0;

    RT_ASSERT(dir != NULL);

    count = count / sizeof(struct dirent);
    if (count == 0)
        return -EINVAL;

    nfs_lock();
    for (index = 0; index < count; index ++)
    {
        result = _read_name(nfs, dir, &name);
        if (name == NULL)
            break;
        dfs_dirent_fill(&dirp[index], name, _entry_type(nfs, dir, name));
    }
    nfs_unlock();

    /* An error after some entries: the next call reports it. */
    if (index == 0 && result < 0)
        return result;
    file->pos += index * sizeof(struct dirent);

    return index * sizeof(struct dirent);
}

static const struct dfs_file_ops nfs_fops =
{
    nfs_open,
    nfs_close,
    nfs_ioctl,
    nfs_read,
    nfs_write,
    nfs_flush,
    nfs_lseek,
    nfs_getdents,
    NULL, /* poll */
};

/*
 * File system operations
 */

static int nfs_parse_host_export(const char *host_export,
                                 char       *host,
                                 size_t      host_len,
                                 char       *export,
                                 size_t      export_len)
{
    int index;

    for (index = 0; index < host_len; index ++)
    {
        /* it's end of string, failed */
        if (host_export[index] == 0)
            return -1;

        /* copy to host buffer */
        if (host_export[index] != ':')
            host[index] = host_export[index];
        else
            break;
    }

    /* host buffer is not enough, failed */
    if (index == host_len)
        return -1;

    /* make NULL */
    host_len = index;
    host[host_len] = '\0';

    host_len ++;

    /* copy export path */
    for (index = host_len; index < host_len + export_len; index ++)
    {
        if (host_export[index] == 0)
        {
            export[index - host_len] = '\0';

            return 0;
        }

        export[index - host_len] = host_export[index];
    }

    return -1;
}

static void _destroy_client(CLIENT *client)
{
    if (client == NULL)
        return;
    if (client->cl_auth != NULL)
        auth_destroy(client->cl_auth);
    clnt_destroy(client);
}

static void _free_filesystem(nfs_filesystem *nfs)
{
    _destroy_client(nfs->nfs_client);
    _destroy_client(nfs->mount_client);
    _free_handle(&nfs->root_handle);
    rt_free(nfs);
}

/* mount(NULL, "/mnt", "nfs", 0, "192.168.1.1:/export") */
static int nfs_mount(struct dfs_filesystem *fs, unsigned long rwflag, const void *data)
{
    enum clnt_stat called;
    mountres3 res;
    nfs_filesystem *nfs;
    int result = -EIO;

    if (data == NULL)
        return -EINVAL;

    nfs = (nfs_filesystem *)rt_calloc(1, sizeof(nfs_filesystem));
    if (nfs == NULL)
        return -ENOMEM;

    if (nfs_parse_host_export((const char *)data, nfs->host, HOST_LENGTH,
                              nfs->export, EXPORT_PATH_LENGTH) < 0)
    {
        rt_kprintf("nfs: %s is not host:/path\n", (const char *)data);
        result = -EINVAL;
        goto fail;
    }

    nfs->mount_client = clnt_create((char *)nfs->host, MOUNT_PROGRAM, MOUNT_V3, "udp");
    if (nfs->mount_client == NULL)
    {
        rt_kprintf("nfs: no mount service on %s\n", nfs->host);
        goto fail;
    }
    nfs->nfs_client = clnt_create((char *)nfs->host, NFS_PROGRAM, NFS_V3, "udp");
    if (nfs->nfs_client == NULL)
    {
        rt_kprintf("nfs: no nfs service on %s\n", nfs->host);
        goto fail;
    }

    memset(&res, 0, sizeof(res));
    called = mountproc3_mnt_3((char *)nfs->export, &res, nfs->mount_client);
    if (called == RPC_SUCCESS && res.fhs_status == MNT3_OK)
        result = _copy_handle(&nfs->root_handle, (nfs_fh3 *)&res.mountres3_u.mountinfo.fhandle);
    else
        rt_kprintf("nfs: mount of %s failed (%d, %d)\n", (const char *)data, called, res.fhs_status);
    xdr_free((xdrproc_t)xdr_mountres3, (char *)&res);
    if (result < 0)
        goto fail;

    fs->data = nfs;

    return 0;

fail:
    _free_filesystem(nfs);

    return result;
}

static int nfs_unmount(struct dfs_filesystem *fs)
{
    nfs_filesystem *nfs;
    rt_bool_t busy;

    RT_ASSERT(fs != NULL);
    RT_ASSERT(fs->data != NULL);
    nfs = (nfs_filesystem *)fs->data;

    nfs_lock();
    busy = nfs->opens != 0;
    nfs_unlock();
    if (busy)
        return -EBUSY;

    /* Only takes this board off a list. A server that is gone must not keep
     * the path mounted. */
    if (mountproc3_umnt_3((char *)nfs->export, NULL, nfs->mount_client) != RPC_SUCCESS)
        rt_kprintf("nfs: the server was not told of the unmount\n");

    _free_filesystem(nfs);
    fs->data = NULL;

    return 0;
}

static int nfs_stat(struct dfs_filesystem *fs, const char *path, struct stat *st)
{
    nfs_filesystem *nfs = (nfs_filesystem *)fs->data;
    fattr3 attributes;
    nfs_fh3 handle;
    int result;
    int again = 10;

    do
    {
        result = _lookup(nfs, path, strlen(path), &handle);
        if (result < 0)
            return result;
        result = _get_attributes(nfs, &handle, &attributes);
        _free_handle(&handle);
        /* Another file has the name since the lookup: ask for that one. */
    } while (result == -ESTALE && again-- > 0);
    if (result < 0)
        return result;

    dfs_stat_fill(st, attributes.type == NFS3DIR ? S_IFDIR : S_IFREG, attributes.size);
    st->st_mtime = attributes.mtime.seconds;

    return 0;
}

static int nfs_unlink(struct dfs_filesystem *fs, const char *path)
{
    nfs_filesystem *nfs = (nfs_filesystem *)fs->data;
    diropargs3 where;
    struct stat st;
    int result;

    result = nfs_stat(fs, path, &st);
    if (result == 0)
        result = _lookup_parent(nfs, path, &where);
    if (result < 0)
        return result;

    if (S_ISDIR(st.st_mode))
    {
        RMDIR3args args;
        RMDIR3res res;

        args.object = where;
        memset(&res, 0, sizeof(res));
        result = NFS_CALL(nfs, nfsproc3_rmdir_3, args, &res);
        xdr_free((xdrproc_t)xdr_RMDIR3res, (char *)&res);
    }
    else
    {
        REMOVE3args args;
        REMOVE3res res;

        args.object = where;
        memset(&res, 0, sizeof(res));
        result = NFS_CALL(nfs, nfsproc3_remove_3, args, &res);
        xdr_free((xdrproc_t)xdr_REMOVE3res, (char *)&res);
    }
    _free_handle(&where.dir);

    return result;
}

static int nfs_rename(struct dfs_filesystem *fs, const char *src, const char *dest)
{
    nfs_filesystem *nfs = (nfs_filesystem *)fs->data;
    RENAME3args args;
    RENAME3res res;
    int result;

    result = _lookup_parent(nfs, src, &args.from);
    if (result < 0)
        return result;
    result = _lookup_parent(nfs, dest, &args.to);
    if (result == 0)
    {
        memset(&res, 0, sizeof(res));
        result = NFS_CALL(nfs, nfsproc3_rename_3, args, &res);
        xdr_free((xdrproc_t)xdr_RENAME3res, (char *)&res);
        _free_handle(&args.to.dir);
    }
    _free_handle(&args.from.dir);

    return result;
}

static const struct dfs_filesystem_ops _nfs =
{
    "nfs",
    DFS_FS_FLAG_DEFAULT | DFS_FS_FLAG_LSEEK_POS,
    &nfs_fops,
    nfs_mount,
    nfs_unmount,
    NULL, /* mkfs */
    NULL, /* statfs */
    nfs_unlink,
    nfs_stat,
    nfs_rename,
};

int nfs_init(void)
{
    rt_mutex_init(&nfs_mutex, "nfs_mutex", 0);
    /* register nfs file system */
    dfs_register(&_nfs);

    return RT_EOK;
}
INIT_COMPONENT_EXPORT(nfs_init);
