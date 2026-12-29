/*
 * Copyright (c) 2026, Canaan Bright Sight Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * fdisk: MBR partition editor for disks, such as SD cards and eMMC.
 *
 *   fdisk sd0                      print the partition table
 *   fdisk sd0 new [size] [type]    add a partition after the last one
 *   fdisk sd0 del <n>              delete partition n, the last one only
 *   fdisk sd0 init                 write an empty partition table
 *
 * Partition n of sd0 is the device sd0<n>. The probe code stops at the first
 * empty slot, so partitions are only added and deleted at the end.
 */
#include <rtthread.h>

#ifdef RT_USING_MSH

#include <finsh.h>
#include <stdlib.h>
#include <string.h>

#include <dfs_fs.h>

#define FDISK_SECTOR        512U
#define FDISK_TABLE         0x1be
#define FDISK_ENTRY         16
#define FDISK_ENTRIES       4
#define FDISK_ALIGN         (4U * 1024 * 1024 / FDISK_SECTOR) /* SD allocation unit */
#define FDISK_MB            (1024U * 1024 / FDISK_SECTOR)
#define FDISK_BOOT_SECTOR   (0x100000U / FDISK_SECTOR)        /* BootROM loads the SPL here */

#define FDISK_TYPE_EXFAT    0x07
#define FDISK_TYPE_FAT32    0x0c
#define FDISK_TYPE_GPT      0xee

struct fdisk_part
{
    rt_uint8_t type;
    rt_uint32_t start;
    rt_uint32_t size;
};

static rt_uint32_t fdisk_get32(const rt_uint8_t *p)
{
    return p[0] | (rt_uint32_t)p[1] << 8 | (rt_uint32_t)p[2] << 16 | (rt_uint32_t)p[3] << 24;
}

static void fdisk_put32(rt_uint8_t *p, rt_uint32_t val)
{
    p[0] = val;
    p[1] = val >> 8;
    p[2] = val >> 16;
    p[3] = val >> 24;
}

static void fdisk_entry(const rt_uint8_t *mbr, int n, struct fdisk_part *part)
{
    const rt_uint8_t *p = mbr + FDISK_TABLE + n * FDISK_ENTRY;

    part->type = p[4];
    part->start = fdisk_get32(p + 8);
    part->size = fdisk_get32(p + 12);
}

static rt_bool_t fdisk_signed(const rt_uint8_t *sector)
{
    return sector[510] == 0x55 && sector[511] == 0xaa;
}

/* A card formatted without a partition table has a FAT boot sector here. */
static rt_bool_t fdisk_is_filesystem(const rt_uint8_t *sector)
{
    return fdisk_signed(sector) &&
           (rt_memcmp(sector + 3, "EXFAT   ", 8) == 0 ||
            rt_memcmp(sector + 54, "FAT", 3) == 0 ||
            rt_memcmp(sector + 82, "FAT32", 5) == 0);
}

static int fdisk_write_mbr(rt_device_t disk, const rt_uint8_t *mbr)
{
    rt_uint8_t *check;
    int ret = -RT_EIO;

    if (rt_device_write(disk, 0, mbr, 1) != 1)
        return ret;
    rt_device_control(disk, RT_DEVICE_CTRL_BLK_SYNC, RT_NULL);

    check = (rt_uint8_t *)rt_malloc(FDISK_SECTOR);
    if (!check)
        return -RT_ENOMEM;
    if (rt_device_read(disk, 0, check, 1) == 1 && rt_memcmp(check, mbr, FDISK_SECTOR) == 0)
        ret = RT_EOK;
    rt_free(check);

    return ret;
}

static void fdisk_print(const char *name, const rt_uint8_t *mbr, rt_uint32_t sectors)
{
    int n;

    rt_kprintf("%s: %u MB, %u sectors\n", name, sectors / FDISK_MB, sectors);
    rt_kprintf("%-10s %-12s %-12s %-10s %-4s %s\n",
               "device", "start", "sectors", "size(MB)", "type", "mounted on");
    for (n = 0; n < FDISK_ENTRIES; n++)
    {
        struct fdisk_part part;
        char dname[RT_NAME_MAX + 1];
        const char *path = RT_NULL;
        rt_device_t dev;

        fdisk_entry(mbr, n, &part);
        if (part.type == 0)
            continue;
        rt_snprintf(dname, sizeof(dname), "%s%d", name, n);
        dev = rt_device_find(dname);
        if (dev)
            path = dfs_filesystem_get_mounted_path(dev);
        rt_kprintf("%-10s %-12u %-12u %-10u %02x   %s\n", dname, part.start, part.size,
                   part.size / FDISK_MB, part.type, !dev ? "(no device)" : path ? path : "-");
    }
}

/* "300", "300M" and "8G"; the result is in sectors. */
static int fdisk_parse_size(const char *text, rt_uint32_t *sectors)
{
    char *end;
    unsigned long long val = strtoull(text, &end, 10);

    if (end == text || val == 0 || val > 0xffffffffULL)
        return -RT_EINVAL;
    if (*end == 'G' || *end == 'g')
    {
        val *= 1024;
        end++;
    }
    else if (*end == 'M' || *end == 'm')
    {
        end++;
    }
    if (*end != '\0')
        return -RT_EINVAL;
    val *= FDISK_MB;
    *sectors = val > 0xffffffffULL ? 0xffffffffU : (rt_uint32_t)val;

    return RT_EOK;
}

static rt_device_t fdisk_find_part(const char *name, int n)
{
    char dname[RT_NAME_MAX + 1];

    rt_snprintf(dname, sizeof(dname), "%s%d", name, n);
    return rt_device_find(dname);
}

static int fdisk_new(rt_device_t disk, const char *name, rt_uint8_t *mbr,
                     rt_uint32_t sectors, int argc, char **argv)
{
    struct rt_device_blk_partition add;
    rt_uint8_t *entry;
    rt_uint8_t type = FDISK_TYPE_EXFAT;
    rt_uint32_t want = 0;
    rt_uint32_t start, room;
    rt_uint64_t end = 0;
    int slot = -1;
    int n, ret;

    if (argc > 0 && fdisk_parse_size(argv[0], &want) != RT_EOK)
    {
        rt_kprintf("bad size '%s', use for example 300M or 8G\n", argv[0]);
        return -RT_EINVAL;
    }
    if (argc > 1)
    {
        char *tail;
        unsigned long id = strtoul(argv[1], &tail, 16); /* any other file system */

        if (strcmp(argv[1], "fat32") == 0)
            type = FDISK_TYPE_FAT32;
        else if (strcmp(argv[1], "exfat") != 0)
        {
            if (*tail || id == 0 || id > 0xff || id == FDISK_TYPE_GPT)
            {
                rt_kprintf("bad type '%s', use exfat, fat32 or a hex number such as 83\n", argv[1]);
                return -RT_EINVAL;
            }
            type = (rt_uint8_t)id;
        }
    }

    for (n = 0; n < FDISK_ENTRIES; n++)
    {
        struct fdisk_part part;

        fdisk_entry(mbr, n, &part);
        if (part.type == 0)
        {
            if (slot < 0)
                slot = n;
        }
        else if (slot >= 0)
        {
            rt_kprintf("the table has an empty slot before partition %d, not supported\n", n);
            return -RT_ERROR;
        }
        else if ((rt_uint64_t)part.start + part.size > end)
        {
            end = (rt_uint64_t)part.start + part.size;
        }
    }
    if (slot < 0)
    {
        rt_kprintf("all %d partitions are in use\n", FDISK_ENTRIES);
        return -RT_EFULL;
    }

    if (end == 0)
    {
        rt_uint8_t *boot = (rt_uint8_t *)rt_malloc(FDISK_SECTOR);
        rt_bool_t firmware;

        /* The firmware lies outside every partition: nothing but this keeps
         * the first partition of a boot card from overwriting it. */
        if (!boot)
            return -RT_ENOMEM;
        firmware = rt_device_read(disk, FDISK_BOOT_SECTOR, boot, 1) != 1 ||
                   rt_memcmp(boot, "K230", 4) == 0;
        rt_free(boot);
        if (firmware)
        {
            rt_kprintf("%s holds the boot firmware, refusing to use its space\n", name);
            return -RT_EBUSY;
        }
    }

    end = (end + FDISK_ALIGN - 1) / FDISK_ALIGN * FDISK_ALIGN;
    if (end == 0)
        end = FDISK_ALIGN;
    if (end + FDISK_MB > sectors)
    {
        rt_kprintf("no free space after the last partition, 'fdisk %s del' makes some\n", name);
        return -RT_EFULL;
    }
    start = (rt_uint32_t)end;
    room = (sectors - start) / FDISK_MB * FDISK_MB;
    if (want == 0)
        want = room;
    if (want > room)
    {
        rt_kprintf("only %u MB are free\n", room / FDISK_MB);
        return -RT_EFULL;
    }

    entry = mbr + FDISK_TABLE + slot * FDISK_ENTRY;
    rt_memset(entry, 0, FDISK_ENTRY);
    rt_memcpy(entry + 1, "\xfe\xff\xff", 3); /* CHS: use the LBA fields */
    entry[4] = type;
    rt_memcpy(entry + 5, "\xfe\xff\xff", 3);
    fdisk_put32(entry + 8, start);
    fdisk_put32(entry + 12, want);

    ret = fdisk_write_mbr(disk, mbr);
    if (ret != RT_EOK)
    {
        rt_kprintf("writing the partition table failed: %d\n", ret);
        return ret;
    }

    add.index = slot;
    add.type = type;
    add.sector_begin = start;
    add.sector_count = want;
    ret = rt_device_control(disk, RT_DEVICE_CTRL_BLK_PART_ATTACH, &add);
    if (ret != RT_EOK || !fdisk_find_part(name, slot))
        rt_kprintf("partition written, reboot to use %s%d\n", name, slot);
    else
        rt_kprintf("created %s%d: start %u, %u MB. Format it with mkfs before mounting it\n",
                   name, slot, start, want / FDISK_MB);

    return RT_EOK;
}

static int fdisk_del(rt_device_t disk, const char *name, rt_uint8_t *mbr, const char *arg)
{
    struct rt_device_blk_partition del;
    rt_device_t dev;
    int last = -1;
    int n, ret;

    for (n = 0; n < FDISK_ENTRIES; n++)
    {
        struct fdisk_part part;

        fdisk_entry(mbr, n, &part);
        if (part.type)
            last = n;
    }
    if (arg[0] < '0' || arg[0] > '3' || arg[1] != '\0' || arg[0] - '0' != last)
    {
        if (last < 0)
            rt_kprintf("no partition to delete\n");
        else
            rt_kprintf("only the last partition, %d, can be deleted\n", last);
        return -RT_EINVAL;
    }

    rt_memset(&del, 0, sizeof(del));
    del.index = last;
    dev = fdisk_find_part(name, last);
    if (dev && (dfs_filesystem_get_mounted_path(dev) || dev->ref_count ||
                rt_device_control(disk, RT_DEVICE_CTRL_BLK_PART_DETACH, &del) == -RT_EBUSY))
    {
        rt_kprintf("%s%d is in use, unmount it with 'unmount <mountpoint>' first\n", name, last);
        return -RT_EBUSY;
    }

    rt_memset(mbr + FDISK_TABLE + last * FDISK_ENTRY, 0, FDISK_ENTRY);
    ret = fdisk_write_mbr(disk, mbr);
    rt_kprintf(ret != RT_EOK ? "deleting %s%d failed, reboot\n" :
               fdisk_find_part(name, last) ? "deleted %s%d, reboot to remove the device\n" :
                                             "deleted %s%d\n", name, last);

    return ret;
}

static int fdisk_init(rt_device_t disk, const char *name, rt_uint8_t *mbr)
{
    int n, ret;

    if (dfs_filesystem_get_mounted_path(disk))
    {
        rt_kprintf("%s is in use, unmount it with 'unmount <mountpoint>' first\n", name);
        return -RT_EBUSY;
    }
    for (n = 0; n < FDISK_ENTRIES && fdisk_signed(mbr) && !fdisk_is_filesystem(mbr); n++)
    {
        struct fdisk_part part;

        fdisk_entry(mbr, n, &part);
        if (part.type)
        {
            rt_kprintf("%s has partitions, delete them first\n", name);
            return -RT_EBUSY;
        }
    }

    rt_memset(mbr, 0, FDISK_SECTOR);
    mbr[510] = 0x55;
    mbr[511] = 0xaa;
    ret = fdisk_write_mbr(disk, mbr);
    rt_kprintf(ret == RT_EOK ? "%s: new empty partition table\n" :
                               "%s: writing the partition table failed\n", name);

    return ret;
}

static rt_bool_t fdisk_is_gpt(const rt_uint8_t *mbr)
{
    int n;

    if (!fdisk_signed(mbr))
        return RT_FALSE;
    for (n = 0; n < FDISK_ENTRIES; n++)
    {
        if (mbr[FDISK_TABLE + n * FDISK_ENTRY + 4] == FDISK_TYPE_GPT)
            return RT_TRUE;
    }
    return RT_FALSE;
}

static int cmd_fdisk(int argc, char **argv)
{
    struct rt_device_blk_geometry geometry;
    struct dfs_partition part;
    rt_uint8_t *mbr;
    rt_device_t disk;
    int ret = -RT_EINVAL;

    if (argc < 2 || argc > 5)
        goto usage;

    disk = rt_device_find(argv[1]);
    if (!disk || disk->type != RT_Device_Class_Block)
    {
        rt_kprintf("no block device '%s'\n", argv[1]);
        return -RT_EINVAL;
    }
    rt_memset(&part, 0, sizeof(part));
    if (rt_device_control(disk, RT_DEVICE_CTRL_BLK_PARTITION, &part) == RT_EOK &&
        (part.offset != 0 || part.size != 0))
    {
        rt_kprintf("%s is a partition, pass the whole disk\n", argv[1]);
        return -RT_EINVAL;
    }
    rt_memset(&geometry, 0, sizeof(geometry));
    if (rt_device_control(disk, RT_DEVICE_CTRL_BLK_GETGEOME, &geometry) != RT_EOK ||
        geometry.bytes_per_sector != FDISK_SECTOR || geometry.sector_count == 0)
    {
        rt_kprintf("%s: unsupported sector size\n", argv[1]);
        return -RT_EINVAL;
    }
    if (geometry.sector_count > 0xffffffffULL)
    {
        rt_kprintf("%s is larger than 2 TiB, MBR is not supported\n", argv[1]);
        return -RT_EINVAL;
    }

    mbr = (rt_uint8_t *)rt_malloc(FDISK_SECTOR);
    if (!mbr)
        return -RT_ENOMEM;
    if (rt_device_open(disk, RT_DEVICE_OFLAG_RDWR) != RT_EOK)
    {
        /* A USB disk is open as a whole while it is mounted. */
        rt_kprintf("%s is in use, unmount it with 'unmount <mountpoint>' first\n", argv[1]);
        rt_free(mbr);
        return -RT_EBUSY;
    }

    if (rt_device_read(disk, 0, mbr, 1) != 1)
    {
        rt_kprintf("%s: read failed\n", argv[1]);
        ret = -RT_EIO;
    }
    else if (fdisk_is_gpt(mbr))
    {
        rt_kprintf("%s uses GPT, only MBR is supported\n", argv[1]);
        ret = -RT_ERROR;
    }
    else if (argc == 3 && strcmp(argv[2], "init") == 0)
    {
        ret = fdisk_init(disk, argv[1], mbr);
    }
    else if (!fdisk_signed(mbr) || fdisk_is_filesystem(mbr))
    {
        rt_kprintf("%s has no partition table%s. 'fdisk %s init' creates one%s\n", argv[1],
                   fdisk_signed(mbr) ? " but a file system" : "", argv[1],
                   fdisk_signed(mbr) ? " and ERASES the file system" : "");
        ret = -RT_ERROR;
    }
    else if (argc == 2)
    {
        fdisk_print(argv[1], mbr, geometry.sector_count);
        ret = RT_EOK;
    }
    else if (strcmp(argv[2], "new") == 0)
    {
        ret = fdisk_new(disk, argv[1], mbr, geometry.sector_count, argc - 3, argv + 3);
    }
    else if (argc == 4 && strcmp(argv[2], "del") == 0)
    {
        ret = fdisk_del(disk, argv[1], mbr, argv[3]);
    }
    else
    {
        rt_device_close(disk);
        rt_free(mbr);
        goto usage;
    }

    rt_device_close(disk);
    rt_free(mbr);
    return ret;

usage:
    rt_kprintf("Usage: fdisk <disk>              print the partition table\n");
    rt_kprintf("       fdisk <disk> new [size] [exfat|fat32|hex type]  add a partition, e.g. 300M or 8G\n");
    rt_kprintf("       fdisk <disk> del <n>      delete the last partition\n");
    rt_kprintf("       fdisk <disk> init         write an empty partition table\n");
    return -RT_EINVAL;
}
MSH_CMD_EXPORT_ALIAS(cmd_fdisk, fdisk, edit the partition table of a disk);

#endif /* RT_USING_MSH */
