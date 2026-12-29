/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author        Notes
 * 2011-07-25     weety     first version
 */

#include <rtthread.h>
#include <dfs_fs.h>

#include <drivers/mmcsd_core.h>
#include <drivers/mmc.h>
#include <drivers/gpt.h>

#define DBG_TAG               "SDIO"
#ifdef RT_SDIO_DEBUG
#define DBG_LVL               DBG_LOG
#else
#define DBG_LVL               DBG_INFO
#endif /* RT_SDIO_DEBUG */
#include <rtdbg.h>

static rt_list_t blk_devices = RT_LIST_OBJECT_INIT(blk_devices);

/* Devices that were removed, for the next ones with their names. They are not
 * freed: a thread that found one by its name before can still be about to open
 * it, and nothing tells when. It gets -RT_EBUSY, or the new device. */
static rt_list_t blk_retired = RT_LIST_OBJECT_INIT(blk_retired);

/* Held while the devices of a card are added or removed: the card detect thread
 * does that for whole cards, fdisk and the first boot for single partitions.
 * Taken before the lock of dfs and before the lock of a partition. */
static struct rt_mutex blk_devices_lock;

static int mmcsd_blk_lock_init(void)
{
    return rt_mutex_init(&blk_devices_lock, "sd_blk", RT_IPC_FLAG_PRIO);
}
INIT_PREV_EXPORT(mmcsd_blk_lock_init);

#define BLK_MIN(a, b) ((a) < (b) ? (a) : (b))
#define MMCSD_ERASE_TIMEOUT_MS 30000U

static rt_uint32_t mmcsd_geometry_block_size(const struct rt_mmcsd_card *card)
{
    if (card->erase_size != 0)
    {
        return card->erase_size << 9;
    }

    return card->card_blksize;
}

struct mmcsd_blk_device
{
    struct rt_mmcsd_card *card;
    rt_bool_t is_whole;
    rt_bool_t removing;
    rt_bool_t opened;
    rt_list_t list;
    struct rt_device dev;
    struct dfs_partition part;
    struct rt_device_blk_geometry geometry;
    rt_size_t max_req_size;
};

#ifndef RT_MMCSD_MAX_PARTITION
#define RT_MMCSD_MAX_PARTITION 16
#endif
#define RT_GPT_PARTITION_MAX 128

static int __send_status(struct rt_mmcsd_card *card, rt_uint32_t *status, unsigned retries)
{
    int err;
    struct rt_mmcsd_cmd cmd;

    /* mmcsd_send_cmd() only clears resp[], data, retries and err, so anything
     * else a host driver reads - busy_timeout, for one - is stack garbage
     * unless it is zeroed here. */
    rt_memset(&cmd, 0, sizeof(cmd));
    cmd.cmd_code = SEND_STATUS;
    cmd.arg = card->rca << 16;
    cmd.flags = RESP_R1 | CMD_AC;
    err = mmcsd_send_cmd(card->host, &cmd, retries);
    if (err)
        return err;

    if (status)
        *status = cmd.resp[0];

    return 0;
}

static int card_busy_detect(struct rt_mmcsd_card *card, unsigned int timeout_ms,
                            rt_uint32_t *resp_errs)
{
    int timeout = rt_tick_from_millisecond(timeout_ms);
    int err = 0;
    rt_uint32_t status;
    rt_tick_t start;

    start = rt_tick_get();
    do
    {
        rt_bool_t out = (int)(rt_tick_get() - start) > timeout;

        err = __send_status(card, &status, 5);
        if (err)
        {
            LOG_E("error %d requesting status", err);
            return err;
        }

        /* Accumulate any response error bits seen */
        if (resp_errs)
            *resp_errs |= status;

        if (out)
        {
            LOG_E("wait card busy timeout");
            return -RT_ETIMEOUT;
        }
        /*
         * Some cards mishandle the status bits,
         * so make sure to check both the busy
         * indication and the card state.
         */
    }
    while (!(status & R1_READY_FOR_DATA) ||
            (R1_CURRENT_STATE(status) == 7));

    return err;
}

static rt_err_t mmcsd_send_erase_cmd(struct rt_mmcsd_card *card,
                                     rt_uint32_t cmd_code,
                                     rt_uint32_t arg,
                                     rt_uint32_t flags)
{
    struct rt_mmcsd_cmd cmd;
    rt_uint32_t status_errors;
    rt_err_t err;

    rt_memset(&cmd, 0, sizeof(cmd));
    cmd.cmd_code = cmd_code;
    cmd.arg = arg;
    cmd.flags = flags;
    if ((flags & RESP_MASK) == RESP_R1B)
        cmd.busy_timeout = MMCSD_ERASE_TIMEOUT_MS;

    err = mmcsd_send_cmd(card->host, &cmd, 0);
    if (err)
        return err;

    status_errors = cmd.resp[0] & (R1_ERROR | R1_ILLEGAL_COMMAND |
                                   R1_COM_CRC_ERROR | R1_CC_ERROR |
                                   R1_ERASE_SEQ_ERROR | R1_ERASE_PARAM |
                                   R1_WP_ERASE_SKIP | R1_OUT_OF_RANGE);
    if (status_errors)
    {
        LOG_E("erase cmd%d status error 0x%08x", cmd_code, cmd.resp[0]);
        return -RT_ERROR;
    }

    return RT_EOK;
}

static rt_err_t mmcsd_erase_range(struct rt_mmcsd_card *card,
                                  rt_uint32_t start,
                                  rt_uint32_t end)
{
    rt_uint32_t start_arg;
    rt_uint32_t end_arg;
    rt_uint32_t erase_arg = MMC_ERASE_ARG;
    rt_uint32_t start_cmd;
    rt_uint32_t end_cmd;
    rt_err_t err;

    if (!card || end < start)
        return -RT_EINVAL;

    if (!(card->csd.card_cmd_class & (1 << 5)))
        return RT_EOK;

    if (card->card_type == CARD_TYPE_SD)
    {
        start_cmd = SD_ERASE_WR_BLK_START;
        end_cmd = SD_ERASE_WR_BLK_END;
        erase_arg = 0;
    }
    else if (card->card_type == CARD_TYPE_MMC)
    {
        start_cmd = ERASE_GROUP_START;
        end_cmd = ERASE_GROUP_END;
        if (card->emmc_sec_feature_support & EXT_CSD_SEC_GB_CL_EN)
            erase_arg = MMC_TRIM_ARG;
    }
    else
    {
        return RT_EOK;
    }

    start_arg = start;
    end_arg = end;
    if (!(card->flags & CARD_FLAG_SDHC))
    {
        start_arg <<= 9;
        end_arg <<= 9;
    }

    if (card->card_type == CARD_TYPE_MMC)
    {
        err = mmc_flush_cache(card);
        if (err)
            return err;
    }

    err = mmcsd_send_erase_cmd(card, start_cmd, start_arg,
                               RESP_SPI_R1 | RESP_R1 | CMD_AC);
    if (err)
        return err;

    err = mmcsd_send_erase_cmd(card, end_cmd, end_arg,
                               RESP_SPI_R1 | RESP_R1 | CMD_AC);
    if (err)
        return err;

    err = mmcsd_send_erase_cmd(card, ERASE, erase_arg,
                               RESP_SPI_R1B | RESP_R1B | CMD_AC);
    if (err)
        return err;

    return card_busy_detect(card, MMCSD_ERASE_TIMEOUT_MS, RT_NULL);
}

rt_int32_t mmcsd_num_wr_blocks(struct rt_mmcsd_card *card)
{
    rt_int32_t err;
    rt_uint32_t blocks;

    struct rt_mmcsd_req req;
    struct rt_mmcsd_cmd cmd;
    struct rt_mmcsd_data data;
    rt_uint32_t timeout_us;

    rt_memset(&cmd, 0, sizeof(struct rt_mmcsd_cmd));

    cmd.cmd_code = APP_CMD;
    cmd.arg = card->rca << 16;
    cmd.flags = RESP_SPI_R1 | RESP_R1 | CMD_AC;

    err = mmcsd_send_cmd(card->host, &cmd, 0);
    if (err)
        return -RT_ERROR;
    if (!controller_is_spi(card->host) && !(cmd.resp[0] & R1_APP_CMD))
        return -RT_ERROR;

    rt_memset(&cmd, 0, sizeof(struct rt_mmcsd_cmd));

    cmd.cmd_code = SD_APP_SEND_NUM_WR_BLKS;
    cmd.arg = 0;
    cmd.flags = RESP_SPI_R1 | RESP_R1 | CMD_ADTC;

    rt_memset(&data, 0, sizeof(struct rt_mmcsd_data));

    data.timeout_ns = card->tacc_ns * 100;
    data.timeout_clks = card->tacc_clks * 100;

    timeout_us = data.timeout_ns / 1000;
    timeout_us += data.timeout_clks * 1000 /
                  (card->host->io_cfg.clock / 1000);

    if (timeout_us > 100000)
    {
        data.timeout_ns = 100000000;
        data.timeout_clks = 0;
    }

    data.blksize = 4;
    data.blks = 1;
    data.flags = DATA_DIR_READ;
    data.buf = &blocks;

    rt_memset(&req, 0, sizeof(struct rt_mmcsd_req));

    req.cmd = &cmd;
    req.data = &data;

    mmcsd_send_request(card->host, &req);

    if (cmd.err || data.err)
        return -RT_ERROR;

    return blocks;
}

static rt_err_t rt_mmcsd_req_blk(struct rt_mmcsd_card *card,
                                 rt_uint32_t           sector,
                                 void                 *buf,
                                 rt_size_t             blks,
                                 rt_uint8_t            dir)
{
    struct rt_mmcsd_cmd  cmd, stop;
    struct rt_mmcsd_data  data;
    struct rt_mmcsd_req  req;
    struct rt_mmcsd_host *host = card->host;
    rt_uint32_t r_cmd, w_cmd;

    mmcsd_host_lock(host);
    rt_memset(&req, 0, sizeof(struct rt_mmcsd_req));
    rt_memset(&cmd, 0, sizeof(struct rt_mmcsd_cmd));
    rt_memset(&stop, 0, sizeof(struct rt_mmcsd_cmd));
    rt_memset(&data, 0, sizeof(struct rt_mmcsd_data));
    req.cmd = &cmd;
    req.data = &data;

    cmd.arg = sector;
    if (!(card->flags & CARD_FLAG_SDHC))
    {
        cmd.arg <<= 9;
    }
    cmd.flags = RESP_SPI_R1 | RESP_R1 | CMD_ADTC;

    data.blksize = SECTOR_SIZE;
    data.blks  = blks;

    if (blks > 1)
    {
        if (!controller_is_spi(card->host) || !dir)
        {
            req.stop = &stop;
            stop.cmd_code = STOP_TRANSMISSION;
            stop.arg = 0;
            stop.flags = RESP_SPI_R1B | RESP_R1B | CMD_AC;
        }
        r_cmd = READ_MULTIPLE_BLOCK;
        w_cmd = WRITE_MULTIPLE_BLOCK;
    }
    else
    {
        req.stop = RT_NULL;
        r_cmd = READ_SINGLE_BLOCK;
        w_cmd = WRITE_BLOCK;
    }

    if (!controller_is_spi(card->host) && (card->flags & 0x8000))
    {
        /* last request is WRITE,need check busy */
        card_busy_detect(card, 10000, RT_NULL);
    }

    if (!dir)
    {
        cmd.cmd_code = r_cmd;
        data.flags |= DATA_DIR_READ;
        card->flags &= 0x7fff;
    }
    else
    {
        cmd.cmd_code = w_cmd;
        data.flags |= DATA_DIR_WRITE;
        card->flags |= 0x8000;
    }

    mmcsd_set_data_timeout(&data, card);
    data.buf = buf;

    mmcsd_send_request(host, &req);

    mmcsd_host_unlock(host);

    if (cmd.err || data.err || stop.err)
    {
        LOG_E("mmcsd request blocks error");
        LOG_E("%d,%d,%d, 0x%08x,0x%08x",
              cmd.err, data.err, stop.err, data.flags, sector);

        return -RT_ERROR;
    }

    if (dir && card->card_type == CARD_TYPE_MMC && card->emmc_cache_enabled)
        card->emmc_cache_dirty = 1;

    return RT_EOK;
}

static rt_err_t rt_mmcsd_init(rt_device_t dev)
{
    return RT_EOK;
}

static rt_err_t rt_mmcsd_open(rt_device_t dev, rt_uint16_t oflag)
{
    struct mmcsd_blk_device *blk_dev;
    rt_err_t result;

    (void)oflag;

    blk_dev = (struct mmcsd_blk_device *)dev->user_data;
    result = rt_sem_take(blk_dev->part.lock, RT_WAITING_FOREVER);
    if (result != RT_EOK)
    {
        return result;
    }

    if (blk_dev->removing)
    {
        result = -RT_EBUSY;
    }
    else
    {
        /* rt_device_open() increments dev.ref_count after this callback.
         * Record admission here so removal cannot miss an in-flight open. */
        blk_dev->opened = RT_TRUE;
        result = RT_EOK;
    }

    rt_sem_release(blk_dev->part.lock);
    return result;
}

static rt_err_t rt_mmcsd_close(rt_device_t dev)
{
    struct mmcsd_blk_device *blk_dev;
    rt_err_t result;

    blk_dev = (struct mmcsd_blk_device *)dev->user_data;
    result = rt_sem_take(blk_dev->part.lock, RT_WAITING_FOREVER);
    if (result != RT_EOK)
    {
        return result;
    }

    /* The device core invokes close only when its final reference is dropped. */
    blk_dev->opened = RT_FALSE;
    rt_sem_release(blk_dev->part.lock);
    return RT_EOK;
}

static rt_err_t mmcsd_blk_part_attach(rt_device_t disk, const struct rt_device_blk_partition *arg);
static rt_err_t mmcsd_blk_part_detach(rt_device_t disk, const struct rt_device_blk_partition *arg);

static rt_err_t rt_mmcsd_control(rt_device_t dev, int cmd, void *args)
{
    struct mmcsd_blk_device *blk_dev = (struct mmcsd_blk_device *)dev->user_data;
    switch (cmd)
    {
    case RT_DEVICE_CTRL_BLK_GETGEOME:
        rt_memcpy(args, &blk_dev->geometry, sizeof(struct rt_device_blk_geometry));
        break;
    case RT_DEVICE_CTRL_BLK_PARTITION:
        rt_memcpy(args, &blk_dev->part, sizeof(struct dfs_partition));
        break;
    case RT_DEVICE_CTRL_BLK_PART_ATTACH:
        return mmcsd_blk_part_attach(dev, args);
    case RT_DEVICE_CTRL_BLK_PART_DETACH:
        return mmcsd_blk_part_detach(dev, args);
    case RT_DEVICE_CTRL_BLK_SYNC:
        if (blk_dev && blk_dev->card && blk_dev->card->card_type == CARD_TYPE_MMC)
        {
            rt_err_t ret;

            ret = rt_sem_take(blk_dev->part.lock, RT_WAITING_FOREVER);
            if (ret != RT_EOK)
                return ret;
            if (blk_dev->removing)
            {
                rt_sem_release(blk_dev->part.lock);
                return -RT_EIO;
            }
            mmcsd_host_lock(blk_dev->card->host);
            ret = mmc_flush_cache(blk_dev->card);
            mmcsd_host_unlock(blk_dev->card->host);
            rt_sem_release(blk_dev->part.lock);
            return ret;
        }
        break;
    case RT_DEVICE_CTRL_BLK_ERASE:
        if (blk_dev && blk_dev->card && args)
        {
            rt_uint32_t *range = (rt_uint32_t *)args;
            rt_uint32_t start = blk_dev->part.offset + range[0];
            rt_uint32_t end = blk_dev->part.offset + range[1];
            rt_err_t ret;

            ret = rt_sem_take(blk_dev->part.lock, RT_WAITING_FOREVER);
            if (ret != RT_EOK)
                return ret;
            if (blk_dev->removing)
            {
                rt_sem_release(blk_dev->part.lock);
                return -RT_EIO;
            }
            mmcsd_host_lock(blk_dev->card->host);
            ret = mmcsd_erase_range(blk_dev->card, start, end);
            mmcsd_host_unlock(blk_dev->card->host);
            rt_sem_release(blk_dev->part.lock);
            return ret;
        }
        return -RT_EINVAL;
    default:
        break;
    }
    return RT_EOK;
}

static rt_size_t rt_mmcsd_read(rt_device_t dev,
                               rt_off_t    pos,
                               void       *buffer,
                               rt_size_t   size)
{
    rt_err_t err = 0;
    rt_size_t offset = 0;
    rt_size_t req_size = 0;
    rt_size_t remain_size = size;
    void *rd_ptr = (void *)buffer;
    struct mmcsd_blk_device *blk_dev;
    struct dfs_partition *part;

    if (dev == RT_NULL)
    {
        rt_set_errno(-EINVAL);
        return 0;
    }

    blk_dev = (struct mmcsd_blk_device *)dev->user_data;
    part = &blk_dev->part;

    err = rt_sem_take(part->lock, RT_WAITING_FOREVER);
    if (err != RT_EOK)
    {
        rt_set_errno(-EIO);
        return 0;
    }
    if (blk_dev->removing)
    {
        rt_sem_release(part->lock);
        rt_set_errno(-EIO);
        return 0;
    }
    while (remain_size)
    {
        req_size = (remain_size > blk_dev->max_req_size) ? blk_dev->max_req_size : remain_size;
        err = rt_mmcsd_req_blk(blk_dev->card, part->offset + pos + offset, rd_ptr, req_size, 0);
        if (err)
            break;
        offset += req_size;
        rd_ptr = (void *)((rt_uint8_t *)rd_ptr + (req_size << 9));
        remain_size -= req_size;
    }
    rt_sem_release(part->lock);

    /* the length of reading must align to SECTOR SIZE */
    if (err)
    {
        rt_set_errno(-EIO);
        return 0;
    }
    return size - remain_size;
}

static rt_size_t rt_mmcsd_write(rt_device_t dev,
                                rt_off_t    pos,
                                const void *buffer,
                                rt_size_t   size)
{
    rt_err_t err = 0;
    rt_size_t offset = 0;
    rt_size_t req_size = 0;
    rt_size_t remain_size = size;
    void *wr_ptr = (void *)buffer;
    struct mmcsd_blk_device *blk_dev;
    struct dfs_partition *part;

    if (dev == RT_NULL)
    {
        rt_set_errno(-EINVAL);
        return 0;
    }

    blk_dev = (struct mmcsd_blk_device *)dev->user_data;
    part = &blk_dev->part;

    err = rt_sem_take(part->lock, RT_WAITING_FOREVER);
    if (err != RT_EOK)
    {
        rt_set_errno(-EIO);
        return 0;
    }
    if (blk_dev->removing)
    {
        rt_sem_release(part->lock);
        rt_set_errno(-EIO);
        return 0;
    }
    while (remain_size)
    {
        req_size = (remain_size > blk_dev->max_req_size) ? blk_dev->max_req_size : remain_size;
        err = rt_mmcsd_req_blk(blk_dev->card, part->offset + pos + offset, wr_ptr, req_size, 1);
        if (err)
            break;
        offset += req_size;
        wr_ptr = (void *)((rt_uint8_t *)wr_ptr + (req_size << 9));
        remain_size -= req_size;
    }
    rt_sem_release(part->lock);

    /* the length of reading must align to SECTOR SIZE */
    if (err)
    {
        rt_set_errno(-EIO);

        return 0;
    }
    return size - remain_size;
}

static rt_int32_t mmcsd_set_blksize(struct rt_mmcsd_card *card)
{
    struct rt_mmcsd_cmd cmd;
    int err;

    /* Block-addressed cards ignore MMC_SET_BLOCKLEN. */
    if (card->flags & CARD_FLAG_SDHC)
        return 0;

    mmcsd_host_lock(card->host);
    cmd.cmd_code = SET_BLOCKLEN;
    cmd.arg = 512;
    cmd.flags = RESP_SPI_R1 | RESP_R1 | CMD_AC;
    err = mmcsd_send_cmd(card->host, &cmd, 5);
    mmcsd_host_unlock(card->host);

    if (err)
    {
        LOG_E("MMCSD: unable to set block size to %d: %d", cmd.arg, err);

        return -RT_ERROR;
    }

    return 0;
}
rt_int32_t read_lba(struct rt_mmcsd_card *card, size_t lba, uint8_t *buffer, size_t count)
{
    rt_uint8_t status = 0;

    status = mmcsd_set_blksize(card);
    if (status)
    {
        return status;
    }
    mmcsd_delay_ms(1);
    status = rt_mmcsd_req_blk(card, lba, buffer, count, 0);
    return status;
}

#ifdef RT_USING_DEVICE_OPS
const static struct rt_device_ops mmcsd_blk_ops =
{
    rt_mmcsd_init,
    rt_mmcsd_open,
    rt_mmcsd_close,
    rt_mmcsd_read,
    rt_mmcsd_write,
    rt_mmcsd_control
};
#endif

/* Called with blk_devices_lock held. A device for the name, with its lock, that
 * nobody can open yet if there was one before. */
static struct mmcsd_blk_device *mmcsd_blk_alloc(const char *dname, const char *sname)
{
    struct mmcsd_blk_device *blk_dev;
    rt_list_t *l;

    for (l = (&blk_retired)->next; l != &blk_retired; l = l->next)
    {
        blk_dev = rt_list_entry(l, struct mmcsd_blk_device, list);
        if (rt_strncmp(blk_dev->dev.parent.name, dname, RT_NAME_MAX) == 0)
        {
            rt_list_remove(&blk_dev->list);
            return blk_dev;
        }
    }

    blk_dev = rt_calloc(1, sizeof(struct mmcsd_blk_device));
    if (!blk_dev)
    {
        LOG_E("mmcsd:malloc memory failed!");
        return RT_NULL;
    }
    blk_dev->part.lock = rt_sem_create(sname, 1, RT_IPC_FLAG_FIFO);
    if (!blk_dev->part.lock)
    {
        rt_free(blk_dev);
        return RT_NULL;
    }

    return blk_dev;
}

/* Called with blk_devices_lock held, but not the lock of the partition. Nobody
 * has the device open, and removing keeps it that way. */
static void mmcsd_blk_retire(struct mmcsd_blk_device *blk_dev)
{
    rt_enter_critical();
    rt_device_unregister(&blk_dev->dev);
    /* rt_device_open() asserts that it is a device. */
    blk_dev->dev.parent.type = RT_Object_Class_Device | RT_Object_Class_Static;
    rt_exit_critical();
    blk_dev->card = RT_NULL;
    rt_list_remove(&blk_dev->list);
    rt_list_insert_after(&blk_retired, &blk_dev->list);
}

/* Register the whole card (index < 0, part RT_NULL) or one partition. Called with
 * blk_devices_lock held. */
static struct mmcsd_blk_device *mmcsd_blk_register(struct rt_mmcsd_card *card,
                                                   const struct dfs_partition *part,
                                                   int index)
{
    struct mmcsd_blk_device *blk_dev;
    char dname[RT_NAME_MAX + 1];
    char sname[RT_NAME_MAX + 1];

    if (part)
        rt_snprintf(dname, sizeof(dname), "%s%d", card->host->name, index);
    else
        rt_snprintf(dname, sizeof(dname), "%s", card->host->name);
    rt_snprintf(sname, sizeof(sname), "sem_%s%d", card->host->name, index + 1);

    blk_dev = mmcsd_blk_alloc(dname, sname);
    if (!blk_dev)
        return RT_NULL;

    blk_dev->max_req_size = BLK_MIN((card->host->max_dma_segs *
                                     card->host->max_seg_size) >> 9,
                                    (card->host->max_blk_count *
                                     card->host->max_blk_size) >> 9);
    if (part)
    {
        rt_sem_t lock = blk_dev->part.lock;

        blk_dev->part = *part;
        blk_dev->part.lock = lock;
    }

    /* register mmcsd device */
    blk_dev->dev.type = RT_Device_Class_Block;
#ifdef RT_USING_DEVICE_OPS
    blk_dev->dev.ops  = &mmcsd_blk_ops;
#else
    blk_dev->dev.init = rt_mmcsd_init;
    blk_dev->dev.open = rt_mmcsd_open;
    blk_dev->dev.close = rt_mmcsd_close;
    blk_dev->dev.read = rt_mmcsd_read;
    blk_dev->dev.write = rt_mmcsd_write;
    blk_dev->dev.control = rt_mmcsd_control;
#endif
    blk_dev->card = card;
    blk_dev->is_whole = (part == RT_NULL);

    blk_dev->geometry.bytes_per_sector = 1 << 9;
    blk_dev->geometry.block_size = mmcsd_geometry_block_size(card);
    blk_dev->geometry.sector_count = part ? part->size :
                                     (rt_uint64_t)card->card_capacity * (1024 / 512);

    blk_dev->dev.user_data = blk_dev;

    if (rt_device_register(&(blk_dev->dev), dname, RT_DEVICE_FLAG_RDWR) != RT_EOK)
    {
        LOG_E("register block device %s failed", dname);
        if (blk_dev->removing)
        {
            blk_dev->card = RT_NULL;
            rt_list_insert_after(&blk_retired, &blk_dev->list);
        }
        else
        {
            rt_sem_delete(blk_dev->part.lock);
            rt_free(blk_dev);
        }
        return RT_NULL;
    }
    rt_list_insert_after(&blk_devices, &blk_dev->list);
    /* Not before: registering it resets its reference count. */
    blk_dev->removing = RT_FALSE;

    return blk_dev;
}

#ifdef RT_USING_DFS_MNTTABLE
#define MMCSD_BLK_AUTOMOUNT(blk_dev)              \
    do                                            \
    {                                             \
        LOG_I("try to mount file system!");       \
        dfs_mount_device(&((blk_dev)->dev));      \
    } while (0)
#else
#define MMCSD_BLK_AUTOMOUNT(blk_dev) ((void)(blk_dev))
#endif

rt_int32_t gpt_device_probe(struct rt_mmcsd_card *card)
{
    rt_int32_t err = RT_EOK;
    int i;
    struct dfs_partition part;
    struct mmcsd_blk_device *blk_dev;

    if (!mmcsd_blk_register(card, RT_NULL, -1))
    {
        gpt_free();
        return -1;
    }

    for (i = 0; i < RT_GPT_PARTITION_MAX; i++)
    {
        rt_memset(&part, 0, sizeof(part));
        if (gpt_get_partition_param(card, &part, i) != RT_EOK)
            break;

        blk_dev = mmcsd_blk_register(card, &part, i);
        if (!blk_dev)
            break;
        MMCSD_BLK_AUTOMOUNT(blk_dev);
    }
    gpt_free();

    return err;
}

rt_int32_t mbr_device_probe(struct rt_mmcsd_card *card)
{
    rt_int32_t err = 0;
    int i;
    rt_uint8_t *sector;
    struct dfs_partition part;
    struct mmcsd_blk_device *blk_dev;

    err = mmcsd_set_blksize(card);
    if (err)
    {
        return err;
    }
    mmcsd_delay_ms(1);
    /* get the first sector to read partition table */
    sector = (rt_uint8_t *)rt_malloc(SECTOR_SIZE);
    if (sector == RT_NULL)
    {
        LOG_E("allocate partition sector buffer failed!");

        return -RT_ENOMEM;
    }

    if (rt_mmcsd_req_blk(card, 0, sector, 1, 0) != RT_EOK)
    {
        LOG_E("read mmcsd first sector failed");
        err = -RT_ERROR;
    }
    else if (!mmcsd_blk_register(card, RT_NULL, -1))
    {
        err = -1;
    }
    else if (sector[510] == 0x55 && sector[511] == 0xAA &&
             rt_memcmp(sector + 3, "EXFAT   ", 8) != 0 &&
             rt_memcmp(sector + 54, "FAT", 3) != 0 &&
             rt_memcmp(sector + 82, "FAT32", 5) != 0)
    {
        for (i = 0; i < 4 && i < RT_MMCSD_MAX_PARTITION; i++)
        {
            rt_memset(&part, 0, sizeof(part));
            if (dfs_filesystem_get_partition(&part, sector, i) != RT_EOK)
                break;
            if (part.size == 0)
                continue;

            blk_dev = mmcsd_blk_register(card, &part, i);
            if (!blk_dev)
                break;
            MMCSD_BLK_AUTOMOUNT(blk_dev);
        }
    }

    /* release sector buffer */
    rt_free(sector);

    return err;
}

rt_int32_t rt_mmcsd_blk_probe(struct rt_mmcsd_card *card)
{
    uint32_t err = 0;

    LOG_D("probe mmcsd block device!");
    rt_mutex_take(&blk_devices_lock, RT_WAITING_FOREVER);
    if (check_gpt(card) != 0)
    {
        err = gpt_device_probe(card);
    }
    else
    {
        err = mbr_device_probe(card);
    }
    rt_mutex_release(&blk_devices_lock);
    return err;
}

static rt_err_t mmcsd_blk_remove_locked(struct rt_mmcsd_card *card)
{
    rt_list_t *l, *n;
    struct mmcsd_blk_device *blk_dev;
    rt_err_t result;

    /* Stop new transfers and drain every request that already entered a
     * partition before unmounting. No MMC host lock may be held here. */
    for (l = (&blk_devices)->next; l != &blk_devices; l = l->next)
    {
        blk_dev = (struct mmcsd_blk_device *)rt_list_entry(
            l, struct mmcsd_blk_device, list);
        if (blk_dev->card != card)
        {
            continue;
        }

        result = rt_sem_take(blk_dev->part.lock, RT_WAITING_FOREVER);
        if (result != RT_EOK)
        {
            LOG_E("failed to stop I/O for device %s: %d",
                  blk_dev->dev.parent.name, result);
            goto restore_devices;
        }
        blk_dev->removing = RT_TRUE;
        rt_sem_release(blk_dev->part.lock);
    }

    for (l = (&blk_devices)->next; l != &blk_devices; l = l->next)
    {
        blk_dev = (struct mmcsd_blk_device *)rt_list_entry(
            l, struct mmcsd_blk_device, list);
        if (blk_dev->card != card)
        {
            continue;
        }

        if (!dfs_filesystem_get_mounted_path(&blk_dev->dev))
        {
            continue;
        }

        LOG_D("unmount file system for device %s.\r\n", blk_dev->dev.parent.name);
        result = dfs_unmount_device(&blk_dev->dev);
        /* Another thread may have unmounted it in the meantime */
        if (result != RT_EOK && dfs_filesystem_get_mounted_path(&blk_dev->dev))
        {
            LOG_E("failed to unmount file system for device %s: %d",
                  blk_dev->dev.parent.name, result);
            goto restore_devices;
        }
    }

    for (l = (&blk_devices)->next; l != &blk_devices; l = l->next)
    {
        rt_bool_t busy;

        blk_dev = (struct mmcsd_blk_device *)rt_list_entry(
            l, struct mmcsd_blk_device, list);
        if (blk_dev->card != card)
        {
            continue;
        }

        result = rt_sem_take(blk_dev->part.lock, RT_WAITING_FOREVER);
        if (result != RT_EOK)
        {
            goto restore_devices;
        }
        busy = blk_dev->opened || blk_dev->dev.ref_count != 0;
        rt_sem_release(blk_dev->part.lock);

        if (busy)
        {
            LOG_E("device %s is still open (%u references)",
                  blk_dev->dev.parent.name, blk_dev->dev.ref_count);
            result = -RT_EBUSY;
            goto restore_devices;
        }
    }

    for (l = (&blk_devices)->next, n = l->next;
         l != &blk_devices; l = n, n = n->next)
    {
        blk_dev = (struct mmcsd_blk_device *)rt_list_entry(
            l, struct mmcsd_blk_device, list);
        if (blk_dev->card != card)
        {
            continue;
        }

        mmcsd_blk_retire(blk_dev);
    }

    return RT_EOK;

restore_devices:
    for (l = (&blk_devices)->next; l != &blk_devices; l = l->next)
    {
        blk_dev = (struct mmcsd_blk_device *)rt_list_entry(
            l, struct mmcsd_blk_device, list);
        if (blk_dev->card != card || !blk_dev->removing)
        {
            continue;
        }

        if (rt_sem_take(blk_dev->part.lock, RT_WAITING_FOREVER) == RT_EOK)
        {
            blk_dev->removing = RT_FALSE;
            rt_sem_release(blk_dev->part.lock);
        }
    }

    return result;
}

rt_err_t rt_mmcsd_blk_remove(struct rt_mmcsd_card *card)
{
    rt_err_t result;

    rt_mutex_take(&blk_devices_lock, RT_WAITING_FOREVER);
    result = mmcsd_blk_remove_locked(card);
    rt_mutex_release(&blk_devices_lock);

    return result;
}

/* The block device of a whole card, or RT_NULL if disk is something else. */
static struct mmcsd_blk_device *mmcsd_blk_whole(rt_device_t disk)
{
    rt_list_t *l;

    for (l = (&blk_devices)->next; l != &blk_devices; l = l->next)
    {
        struct mmcsd_blk_device *blk_dev =
            rt_list_entry(l, struct mmcsd_blk_device, list);

        if (&blk_dev->dev == disk && blk_dev->is_whole)
            return blk_dev;
    }

    return RT_NULL;
}

static rt_err_t mmcsd_blk_part_attach_locked(rt_device_t disk, const struct rt_device_blk_partition *arg)
{
    struct mmcsd_blk_device *whole = mmcsd_blk_whole(disk);
    struct dfs_partition part;
    rt_uint64_t end_sector;

    if (!whole || !arg || arg->index >= RT_MMCSD_MAX_PARTITION || arg->sector_count == 0)
        return -RT_EINVAL;

    end_sector = (rt_uint64_t)arg->sector_begin + arg->sector_count;
    if ((rt_uint64_t)arg->sector_begin >= whole->geometry.sector_count ||
        end_sector > whole->geometry.sector_count ||
        end_sector > 0x100000000ULL)
        return -RT_EINVAL;

    rt_memset(&part, 0, sizeof(part));
    part.type = arg->type;
    part.offset = arg->sector_begin;
    part.size = arg->sector_count;

    return mmcsd_blk_register(whole->card, &part, arg->index) ? RT_EOK : -RT_ERROR;
}

/* Make a partition just added to the partition table of disk usable without
 * probing the card again. The caller has opened disk, which keeps it from being
 * removed. */
static rt_err_t mmcsd_blk_part_attach(rt_device_t disk, const struct rt_device_blk_partition *arg)
{
    rt_err_t result;

    rt_mutex_take(&blk_devices_lock, RT_WAITING_FOREVER);
    result = mmcsd_blk_part_attach_locked(disk, arg);
    rt_mutex_release(&blk_devices_lock);

    return result;
}

static rt_err_t mmcsd_blk_part_detach_locked(rt_device_t disk, const struct rt_device_blk_partition *arg)
{
    struct mmcsd_blk_device *whole = mmcsd_blk_whole(disk);
    struct mmcsd_blk_device *blk_dev = RT_NULL;
    rt_list_t *l;
    char dname[RT_NAME_MAX + 1];
    rt_bool_t busy;

    if (!whole || !arg || arg->index >= RT_MMCSD_MAX_PARTITION)
        return -RT_EINVAL;

    rt_snprintf(dname, sizeof(dname), "%s%d", whole->card->host->name, arg->index);
    for (l = (&blk_devices)->next; l != &blk_devices; l = l->next)
    {
        struct mmcsd_blk_device *iter =
            rt_list_entry(l, struct mmcsd_blk_device, list);

        if (iter->card == whole->card && !iter->is_whole &&
            rt_strncmp(iter->dev.parent.name, dname, RT_NAME_MAX) == 0)
        {
            blk_dev = iter;
            break;
        }
    }
    if (!blk_dev)
        return -RT_EEMPTY;

    if (rt_sem_take(blk_dev->part.lock, RT_WAITING_FOREVER) != RT_EOK)
        return -RT_ERROR;
    busy = blk_dev->opened || blk_dev->dev.ref_count != 0;
    if (!busy)
        blk_dev->removing = RT_TRUE;
    rt_sem_release(blk_dev->part.lock);
    if (busy)
        return -RT_EBUSY;

    /* A mount that has begun, but not opened it yet. Not under the lock of the
     * partition, which an unmount takes under the lock of dfs. */
    if (dfs_filesystem_device_busy(&blk_dev->dev))
    {
        if (rt_sem_take(blk_dev->part.lock, RT_WAITING_FOREVER) == RT_EOK)
        {
            blk_dev->removing = RT_FALSE;
            rt_sem_release(blk_dev->part.lock);
        }
        return -RT_EBUSY;
    }
    mmcsd_blk_retire(blk_dev);

    return RT_EOK;
}

/* Remove the block device of a partition. -RT_EBUSY while it is in use. The
 * caller has opened disk, as for mmcsd_blk_part_attach(). */
static rt_err_t mmcsd_blk_part_detach(rt_device_t disk, const struct rt_device_blk_partition *arg)
{
    rt_err_t result;

    rt_mutex_take(&blk_devices_lock, RT_WAITING_FOREVER);
    result = mmcsd_blk_part_detach_locked(disk, arg);
    rt_mutex_release(&blk_devices_lock);

    return result;
}

/*
 * This function will initialize block device on the mmc/sd.
 *
 * @deprecated since 2.1.0, this function does not need to be invoked
 * in the system initialization.
 */
int rt_mmcsd_blk_init(void)
{
    /* nothing */
    return 0;
}
