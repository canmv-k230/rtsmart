/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2015-09-25     Bernard      the first verion for FinSH
 */

#include <rtthread.h>
#include "msh.h"

#if defined(RT_USING_MSH) && defined(RT_USING_DFS)
#include <dfs_posix.h>
#include <dfs_fs.h>
#include <dfs_private.h>
#ifdef RT_USING_DFS_ELMFAT
#include <stdlib.h>
#include <dfs_elm.h>
#endif

#ifdef DFS_USING_WORKDIR
extern char working_directory[];
#endif

int cmd_ls(int argc, char **argv)
{
    extern void ls(const char *pathname);

    if (argc == 1)
    {
#ifdef DFS_USING_WORKDIR
        ls(working_directory);
#else
        ls("/");
#endif
    }
    else
    {
        ls(argv[1]);
    }

    return 0;
}
MSH_CMD_EXPORT_ALIAS(cmd_ls, ls, List information about the FILEs.);

int cmd_cp(int argc, char **argv)
{
    void copy(const char *src, const char *dst);

    if (argc != 3)
    {
        rt_kprintf("Usage: cp SOURCE DEST\n");
        rt_kprintf("Copy SOURCE to DEST.\n");
    }
    else
    {
        copy(argv[1], argv[2]);
    }

    return 0;
}
MSH_CMD_EXPORT_ALIAS(cmd_cp, cp, Copy SOURCE to DEST.);

int cmd_mv(int argc, char **argv)
{
    if (argc != 3)
    {
        rt_kprintf("Usage: mv SOURCE DEST\n");
        rt_kprintf("Rename SOURCE to DEST, or move SOURCE(s) to DIRECTORY.\n");
    }
    else
    {
        int fd;
        char *dest = RT_NULL;

        rt_kprintf("%s => %s\n", argv[1], argv[2]);

        fd = open(argv[2], O_DIRECTORY, 0);
        if (fd >= 0)
        {
            char *src;

            close(fd);

            /* it's a directory */
            dest = (char *)rt_malloc(DFS_PATH_MAX);
            if (dest == RT_NULL)
            {
                rt_kprintf("out of memory\n");
                return -RT_ENOMEM;
            }

            src = argv[1] + rt_strlen(argv[1]);
            while (src != argv[1])
            {
                if (*src == '/') break;
                src --;
            }

            rt_snprintf(dest, DFS_PATH_MAX - 1, "%s/%s", argv[2], src);
        }
        else
        {
            fd = open(argv[2], O_RDONLY, 0);
            if (fd >= 0)
            {
                close(fd);

                unlink(argv[2]);
            }

            dest = argv[2];
        }

        rename(argv[1], dest);
        if (dest != RT_NULL && dest != argv[2]) rt_free(dest);
    }

    return 0;
}
MSH_CMD_EXPORT_ALIAS(cmd_mv, mv, Rename SOURCE to DEST.);

int cmd_cat(int argc, char **argv)
{
    int index;
    extern void cat(const char *filename);

    if (argc == 1)
    {
        rt_kprintf("Usage: cat [FILE]...\n");
        rt_kprintf("Concatenate FILE(s)\n");
        return 0;
    }

    for (index = 1; index < argc; index ++)
    {
        cat(argv[index]);
    }

    return 0;
}
MSH_CMD_EXPORT_ALIAS(cmd_cat, cat, Concatenate FILE(s));

static void msh_hexdump_line(rt_off_t offset, const unsigned char *buffer, int length)
{
    int index;

    rt_kprintf("%08x  ", (unsigned int)offset);
    for (index = 0; index < 16; index++)
    {
        if (index < length)
            rt_kprintf("%02x ", buffer[index]);
        else
            rt_kprintf("   ");

        if (index == 7)
            rt_kprintf(" ");
    }

    rt_kprintf(" | ");
    for (index = 0; index < length; index++)
    {
        char ch = (char)buffer[index];

        if (ch >= 0x20 && ch <= 0x7e)
            rt_kprintf("%c", ch);
        else
            rt_kprintf(".");
    }
    rt_kprintf("\n");
}

static void msh_hexdump(const char *filename)
{
    int fd;
    int read_size;
    rt_off_t offset = 0;
    unsigned char buffer[16];

    fd = open(filename, O_RDONLY, 0);
    if (fd < 0)
    {
        rt_kprintf("open file:%s failed!\n", filename);
        return;
    }

    rt_kprintf("%s:\n", filename);
    while ((read_size = read(fd, buffer, sizeof(buffer))) > 0)
    {
        msh_hexdump_line(offset, buffer, read_size);
        offset += read_size;
    }

    if (read_size < 0)
    {
        rt_kprintf("read file:%s failed!\n", filename);
    }

    close(fd);
}

int cmd_hexdump(int argc, char **argv)
{
    int index;

    if (argc == 1)
    {
        rt_kprintf("Usage: hexdump [FILE]...\n");
        rt_kprintf("Dump FILE(s) in hexadecimal.\n");
        return 0;
    }

    for (index = 1; index < argc; index++)
    {
        msh_hexdump(argv[index]);
    }

    return 0;
}
MSH_CMD_EXPORT_ALIAS(cmd_hexdump, hexdump, Dump FILE(s) in hexadecimal.);

static void msh_deltree(const char *pathname, char f, char v)
{
    DIR *dir = NULL;
    struct dirent *dirent = NULL;
    char *full_path;

    if (pathname == RT_NULL)
        return;

    full_path = (char *)rt_malloc(DFS_PATH_MAX);
    if (full_path == RT_NULL)
        return;

    dir = opendir(pathname);
    if (dir == RT_NULL)
    {
        if (f == 0)
        {
            rt_kprintf("cannot remove '%s'\n", pathname);
        }
        rt_free(full_path);
        return;
    }

    while (1)
    {
        dirent = readdir(dir);
        if (dirent == RT_NULL)
            break;
        if (rt_strcmp(".", dirent->d_name) != 0 &&
            rt_strcmp("..", dirent->d_name) != 0)
        {
            rt_sprintf(full_path, "%s/%s", pathname, dirent->d_name);
            if (dirent->d_type == DT_REG)
            {
                if (unlink(full_path) != 0)
                {
                    if (f == 0)
                        rt_kprintf("cannot remove '%s'\n", full_path);
                }
                else if (v)
                {
                    rt_kprintf("removed '%s'\n", full_path);
                }
            }
            else if (dirent->d_type == DT_DIR)
            {
                msh_deltree(full_path, f, v);
            }
        }
    }
    closedir(dir);
    rt_free(full_path);
    if (unlink(pathname) != 0)
    {
        if (f == 0)
            rt_kprintf("cannot remove '%s'\n", pathname);
    }
    else if (v)
    {
        rt_kprintf("removed directory '%s'\n", pathname);
    }
}

int cmd_rm(int argc, char **argv)
{
    int index, n;
    char f = 0, r = 0, v = 0;

    if (argc == 1)
    {
        rt_kprintf("Usage: rm option(s) FILE...\n");
        rt_kprintf("Remove (unlink) the FILE(s).\n");
        return 0;
    }

    if (argv[1][0] == '-')
    {
        for (n = 0; argv[1][n]; n++)
        {
            switch (argv[1][n])
            {
                case 'f': f = 1; break;
                case 'r': r = 1; break;
                case 'v': v = 1; break;
                case '-': break;
                default:
                    rt_kprintf("Error: Bad option: %c\n", argv[1][n]);
                    return 0;
            }
        }
        argc -= 1;
        argv = argv + 1;
    }

    for (index = 1; index < argc; index ++)
    {
        struct stat s;
        if (stat (argv[index], &s) == 0)
        {
            if (s.st_mode & S_IFDIR)
            {
                if (r == 0)
                    rt_kprintf("cannot remove '%s': Is a directory\n", argv[index]);
                else
                    msh_deltree(argv[index], f, v);
            }
            else if (s.st_mode & S_IFREG)
            {
                if (unlink(argv[index]) != 0)
                {
                    if (f == 0)
                        rt_kprintf("cannot remove '%s'\n", argv[index]);
                }
                else if (v)
                {
                    rt_kprintf("removed '%s'\n", argv[index]);
                }
            }
        }
        else if (f == 0)
        {
            rt_kprintf("cannot remove '%s': No such file or directory\n", argv[index]);
        }
    }
    return 0;
}
MSH_CMD_EXPORT_ALIAS(cmd_rm, rm, Remove(unlink) the FILE(s).);

#ifdef DFS_USING_WORKDIR
int cmd_cd(int argc, char **argv)
{
    if (argc == 1)
    {
        rt_kprintf("%s\n", working_directory);
    }
    else if (argc == 2)
    {
        if (chdir(argv[1]) != 0)
        {
            rt_kprintf("No such directory: %s\n", argv[1]);
        }
    }

    return 0;
}
MSH_CMD_EXPORT_ALIAS(cmd_cd, cd, Change the shell working directory.);

int cmd_pwd(int argc, char **argv)
{
    rt_kprintf("%s\n", working_directory);
    return 0;
}
MSH_CMD_EXPORT_ALIAS(cmd_pwd, pwd, Print the name of the current working directory.);
#endif

int cmd_mkdir(int argc, char **argv)
{
    if (argc == 1)
    {
        rt_kprintf("Usage: mkdir [OPTION] DIRECTORY\n");
        rt_kprintf("Create the DIRECTORY, if they do not already exist.\n");
    }
    else
    {
        mkdir(argv[1], 0);
    }

    return 0;
}
MSH_CMD_EXPORT_ALIAS(cmd_mkdir, mkdir, Create the DIRECTORY.);

static int mkfs_usage(void)
{
    int i;

    rt_kprintf("Usage: mkfs [-t type] [-c cluster_KB] device\n");
    rt_kprintf("types:");
#ifdef RT_USING_DFS_ELMFAT
    rt_kprintf(" exfat fat32 fat");
#endif
    for (i = 0; i < DFS_FILESYSTEM_TYPES_MAX; i++)
    {
        const struct dfs_filesystem_ops *ops = filesystem_operation_table[i];

        if (ops && ops->mkfs)
            rt_kprintf(" %s", ops->name);
    }
    rt_kprintf("\n");
#ifdef RT_USING_DFS_ELMFAT
    rt_kprintf("-c is for exfat, fat32 and fat; the default type is elm, which formats as exfat\n");
#endif

    return -RT_EINVAL;
}

/* A whole disk, sd0, is in use when it or any of its partitions is mounted or open. */
static rt_bool_t mkfs_in_use(rt_device_t dev, const char *device)
{
    const char *path = dfs_filesystem_get_mounted_path(dev);
    char part[RT_NAME_MAX + 1];
    struct dfs_partition pinfo;
    int i;

    if (path)
    {
        rt_kprintf("%s is mounted, 'unmount %s' first\n", device, path);
        return RT_TRUE;
    }
    if (dfs_filesystem_device_busy(dev) || dev->ref_count != 0)
    {
        rt_kprintf("%s is in use\n", device);
        return RT_TRUE;
    }
    if (dev->type == RT_Device_Class_Block)
    {
        rt_memset(&pinfo, 0, sizeof(pinfo));
        if (rt_device_control(dev, RT_DEVICE_CTRL_BLK_PARTITION, &pinfo) == RT_EOK &&
            (pinfo.offset != 0 || pinfo.size != 0))
        {
            /* Formatting a partition: check the parent whole disk too. */
            rt_size_t len = rt_strlen(device);

            while (len > 0 && device[len - 1] >= '0' && device[len - 1] <= '9')
                len--;
            if (len > 0 && len < sizeof(part) - 1)
            {
                rt_device_t parent;

                /* sd00 -> sd0 (keep one disk-number digit if stripping all went too far) */
                if (len + 1 < rt_strlen(device))
                    len++;
                rt_memcpy(part, device, len);
                part[len] = '\0';
                parent = rt_device_find(part);
                if (parent && parent != dev)
                {
                    if ((path = dfs_filesystem_get_mounted_path(parent)) != RT_NULL)
                    {
                        rt_kprintf("%s is mounted, 'unmount %s' first\n", part, path);
                        return RT_TRUE;
                    }
                    if (dfs_filesystem_device_busy(parent))
                    {
                        rt_kprintf("%s is in use\n", part);
                        return RT_TRUE;
                    }
                }
            }
        }
        else
        {
            /* Whole disk: check registered partitions sdX0..sdX15. */
            for (i = 0; i < 16; i++)
            {
                rt_device_t sub;

                rt_snprintf(part, sizeof(part), "%s%d", device, i);
                sub = rt_device_find(part);
                if (!sub)
                    continue;
                if ((path = dfs_filesystem_get_mounted_path(sub)) != RT_NULL)
                {
                    rt_kprintf("%s is mounted, 'unmount %s' first\n", part, path);
                    return RT_TRUE;
                }
                if (dfs_filesystem_device_busy(sub) || sub->ref_count != 0)
                {
                    rt_kprintf("%s is in use\n", part);
                    return RT_TRUE;
                }
                rt_kprintf("%s has partition %s, format %s or remove partitions with fdisk first\n",
                           device, part, part);
                return RT_TRUE;
            }
        }
    }

    return RT_FALSE;
}

/* Any registered file system that can format a device; "exfat", "fat32" and
 * "fat" select what elm writes. */
int cmd_mkfs(int argc, char **argv)
{
    int result;
    const char *type = "elm"; /* use the default file system type as 'fatfs' */
    const char *device = RT_NULL;
    const char *cluster = RT_NULL;
    rt_device_t dev;
    int i;

    for (i = 1; i < argc; i++)
    {
        if (strcmp(argv[i], "-t") == 0 && i + 1 < argc && argv[i + 1][0] && argv[i + 1][0] != '-')
            type = argv[++i];
        else if (strcmp(argv[i], "-c") == 0 && i + 1 < argc)
            cluster = argv[++i];
        else if (!device && argv[i][0] && argv[i][0] != '-')
            device = argv[i];
        else
            return mkfs_usage();
    }
    if (!device)
        return mkfs_usage();

    dev = rt_device_find(device);
    if (!dev)
    {
        rt_kprintf("no device '%s'\n", device);
        return -RT_EINVAL;
    }
    if (mkfs_in_use(dev, device))
        return -RT_EBUSY;

#ifdef RT_USING_DFS_ELMFAT
    if (strcmp(type, "elm") == 0)
        type = "exfat";
    if (strcmp(type, "exfat") == 0 || strcmp(type, "fat32") == 0 || strcmp(type, "fat") == 0)
    {
        rt_uint32_t kb = 0;

        if (cluster)
        {
            char *end;
            unsigned long val;

            if (cluster[0] < '0' || cluster[0] > '9')
                return mkfs_usage();
            val = strtoul(cluster, &end, 10);
            if (*end || val == 0 || val > 16 * 1024 || (val & (val - 1)))
                return mkfs_usage();
            kb = (rt_uint32_t)val;
        }
        if (dev->type != RT_Device_Class_Block)
        {
            rt_kprintf("%s is not a block device\n", device);
            return -RT_EINVAL;
        }
        result = dfs_elm_format(dev, type, kb * 1024);
    }
    else
#endif
    {
        if (cluster)
            return mkfs_usage();
        result = dfs_mkfs(type, device);
    }

    if (result != RT_EOK)
        rt_kprintf("mkfs failed, result=%d\n", result);

    return result;
}
MSH_CMD_EXPORT_ALIAS(cmd_mkfs, mkfs, format disk with file system);

extern int df(const char *path);
int cmd_df(int argc, char** argv)
{
    if (argc != 2)
    {
        df("/");
    }
    else
    {
        if ((strcmp(argv[1], "--help") == 0) || (strcmp(argv[1], "-h") == 0))
        {
            rt_kprintf("df [path]\n");
        }
        else
        {
            df(argv[1]);
        }
    }

    return 0;
}
MSH_CMD_EXPORT_ALIAS(cmd_df, df, disk free);

int cmd_echo(int argc, char** argv)
{
    if (argc == 2)
    {
        rt_kprintf("%s\n", argv[1]);
    }
    else if (argc == 3)
    {
        int fd;

        fd = open(argv[2], O_RDWR | O_APPEND /* | O_CREAT */, 0);
        if (fd >= 0)
        {
            write (fd, argv[1], strlen(argv[1]));
            close(fd);
        }
        else
        {
            rt_kprintf("open file:%s failed!\n", argv[2]);
        }
    }
    else
    {
        rt_kprintf("Usage: echo \"string\" [filename]\n");
    }

    return 0;
}
MSH_CMD_EXPORT_ALIAS(cmd_echo, echo, echo string to file);

#endif /* defined(RT_USING_MSH) && defined(RT_USING_DFS) */
