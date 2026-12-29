/*
 * Copyright (c) 2006-2018, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2005-02-22     Bernard      The first version.
 */

#ifndef __DFS_H__
#define __DFS_H__

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include <time.h>
#include <rtthread.h>
#include <rtdevice.h>

#ifndef DFS_FILESYSTEMS_MAX
#define DFS_FILESYSTEMS_MAX     2
#endif

#ifndef DFS_FD_MAX
#define DFS_FD_MAX              4
#endif

/*
 * skip stdin/stdout/stderr normally
 */
#ifndef DFS_STDIO_OFFSET
#define DFS_STDIO_OFFSET           3
#endif

#ifndef DFS_PATH_MAX
#define DFS_PATH_MAX             256
#endif

#ifndef SECTOR_SIZE
#define SECTOR_SIZE              512
#endif

#ifndef DFS_FILESYSTEM_TYPES_MAX
#define DFS_FILESYSTEM_TYPES_MAX 2
#endif

#define DFS_FS_FLAG_DEFAULT     0x00    /* default flag */
#define DFS_FS_FLAG_FULLPATH    0x01    /* set full path to underlaying file system */
/* The filesystem's lseek returns 0 and leaves the new position in fd->pos:
 * an int return cannot hold a position past 2 GiB (FAT files go to 4 GiB).
 * A flag here, not a new dfs_file_ops member, keeps driver ops (prebuilt MPP
 * libraries) unchanged. */
#define DFS_FS_FLAG_LSEEK_POS   0x02
/* The filesystem's stat reads the size on the disk, which is only brought up
 * to date by fsync and close: stat() of an open file takes fnode->size. */
#define DFS_FS_FLAG_OPEN_SIZE   0x04
/* The filesystem does not delete or replace a file that nobody may write to
 * (FAT). Elsewhere that depends on the folder only: for an open file, this is
 * refused at once instead of at the last close, where nobody would see it. */
#define DFS_FS_FLAG_KEEP_RDONLY 0x08

/* File types */
#define FT_REGULAR               0   /* regular file */
#define FT_SOCKET                1   /* socket file  */
#define FT_DIRECTORY             2   /* directory    */
#define FT_USER                  3   /* user defined */
#define FT_DEVICE                4   /* device */

/* File flags */
#define DFS_F_OPEN              0x01000000
#define DFS_F_DIRECTORY         0x02000000
#define DFS_F_EOF               0x04000000
#define DFS_F_ERR               0x08000000
#define DFS_F_CLOSE_TERMINAL    0x20000000 /* close consumed private state */
#define DFS_F_CLOSING           0x40000000 /* final backend close in progress */
#define DFS_F_OPENING           0x80000000 /* dfs_file_open() in progress */
/* DFS's own bits of dfs_fd.flags, above every O_* flag (O_TMPFILE is
 * 0x410000): never taken from user open flags. */
#define DFS_F_INTERNAL_MASK     0xFF000000

#ifdef __cplusplus
extern "C" {
#endif

struct statfs
{
    size_t f_bsize;   /* block size */
    size_t f_blocks;  /* total data blocks in file system */
    size_t f_bfree;   /* free blocks in file system */
};

#define DFS_DIRENT_INFO_METADATA_VALID 0x00000001U

struct dirent
{
    uint8_t d_type;           /* The type of the file */
    uint8_t d_namlen;         /* The length of the not including the terminating null file name */
    uint16_t d_reclen;        /* length of this record */
#if !defined(MTP_USE_FILE_STAT_OPERATION) && !defined(CONFIG_MTP_USE_FILE_STAT_OPERATION)
    uint32_t fsize;           /* file size */
    uint32_t mtime;           /* filesystem modification time, when available */
    uint16_t fdate;           /* FAT modification date */
    uint16_t ftime;           /* FAT modification time */
    uint32_t d_info_flags;    /* DFS_DIRENT_INFO_* values */
#endif
    char d_name[DFS_PATH_MAX];   /* The null-terminated file name */
};

struct dfs_fdtable
{
    uint32_t maxfd;
    struct dfs_fd **fds;
};

/* FD_CLOEXEC, per descriptor slot as POSIX has it (dup() and dup2() of a
 * close-on-exec descriptor give one without it). Kept outside struct
 * dfs_fdtable (at the end of struct rt_lwp) so that neither struct moves a
 * field that separately built code reads. Guarded by the descriptor lock. */
#define DFS_FD_CLOEXEC_WORDS ((DFS_FD_MAX + 31) / 32)

/* musl's fcntl() and ioctl() reach the kernel as the same system call, so a
 * device's ioctl commands 0, 1, 2 (ADC enable/disable, I2C slave buffer size
 * and address, ...) cannot be told from F_DUPFD, F_GETFD, F_SETFD. User space
 * that means fcntl (k230_syscalls' fcntl()) adds this tag to the command; an
 * untagged one on a device file goes to the driver. User-space ABI. */
#define DFS_FCNTL_TAG           0x46430000
#define DFS_FCNTL_TAG_MASK      0xffff0000

/* Initialization of dfs */
int dfs_init(void);

char *dfs_normalize_path(const char *directory, const char *filename);
const char *dfs_subdir(const char *directory, const char *filename);

void dfs_lock(void);
void dfs_unlock(void);

void dfs_fd_lock(void);
void dfs_fd_unlock(void);

void dfs_fm_lock(void);
void dfs_fm_unlock(void);

/* FD APIs */
int fdt_fd_new(struct dfs_fdtable *fdt);
struct dfs_fd *fdt_fd_get(struct dfs_fdtable* fdt, int fd);
void fdt_fd_release(struct dfs_fdtable* fdt, int fd);
int fd_new(void);
/* Attach a live source descriptor to an empty destination slot. */
int fd_associate(struct dfs_fdtable *fdt, int fd, struct dfs_fd *file);
int fd_get_cloexec(int fd);
int fd_set_cloexec(int fd, int on);
int fd_dup_from(int oldfd, int minfd, int cloexec);
void fdt_close_on_exec(struct dfs_fdtable *fdt);
/* Borrowed lookup; the caller must prevent concurrent close. */
struct dfs_fd *fd_get(int fd);
/* Pin through a blocking operation; pair with fd_put(), not fd_release(). */
struct dfs_fd *fd_get_ref(int fd);
void fd_put(struct dfs_fd *fd);
/* Close this table entry; success does not guarantee backend closure while
 * aliases or operation pins remain. Retryable failures in a later fd_put()
 * (including interrupted socket draining) are logged and queued for retry
 * on allocation or explicit close, without changing the earlier success.
 * type < 0 accepts any descriptor; otherwise require the given FT_* type. */
int fdt_fd_close(struct dfs_fdtable *fdt, int fd, int type);
int fd_get_fd_index(struct dfs_fd *file);
void fd_release(int fd);

void fd_init(struct dfs_fd *fd);

struct dfs_fdtable *dfs_fdtable_get(void);
struct dfs_fdtable *dfs_fdtable_get_global(void);

#ifdef __cplusplus
}
#endif

#endif
