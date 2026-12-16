/* /dev/<name>: open identifies the FPGA, ioctl starts and stops capture,
 * PDM_ARRAY_IOC_READ, read and poll take frames from the capture buffer. One
 * open file at a time.
 */
#include <errno.h>
#include <fcntl.h>
#include <dfs_file.h>
#include <dfs_poll.h>
#include <lwp_user_mm.h>

#include "pdm_array_core.h"

#define DBG_TAG "pdm_array"
#define DBG_LVL DBG_WARNING
#include <rtdbg.h>

static struct pdm_array *file_array(struct dfs_fd *fd)
{
    return (struct pdm_array *)fd->fnode->data;
}

static int pa_open(struct dfs_fd *fd)
{
    struct pdm_array *pa = file_array(fd);
    int ret;

    if ((fd->flags & O_ACCMODE) != O_RDONLY)
        return -EACCES;
    if (rt_mutex_take_interruptible(&pa->lock, RT_WAITING_FOREVER) != RT_EOK)
        return -EINTR;
    ret = pa->opened ? -EBUSY : pdm_array_identify(pa);
    if (!ret)
        pa->opened = RT_TRUE;
    rt_mutex_release(&pa->lock);
    return ret;
}

static int pa_close(struct dfs_fd *fd)
{
    struct pdm_array *pa = file_array(fd);

    rt_mutex_take(&pa->lock, RT_WAITING_FOREVER);
    pdm_array_close(pa);
    pa->opened = RT_FALSE;
    rt_mutex_release(&pa->lock);
    return 0;
}

static int copy_kernel(void *dst, const void *src, rt_size_t len)
{
    rt_memcpy(dst, src, len);
    return 0;
}

static int copy_user(void *dst, const void *src, rt_size_t len)
{
    return lwp_put_to_user_ex(dst, (void *)src, len) ? -EFAULT : 0;
}

/* Wait up to `timeout` ticks (RT_WAITING_FOREVER, or 0 for not at all) for
 * the reader lock and a queued frame, then take up to `frames` with
 * consecutive indices, no more than `room` bytes. *frame_bytes gets the frame size. Returns the frames
 * taken, 0 when the wait ran out, or -errno: frames queued before STOP or an
 * error are still returned, then EPIPE (stopped) or the error. */
static int take_frames(struct pdm_array *pa, void *buf, rt_size_t frames, rt_size_t room, rt_int32_t timeout,
                       rt_uint32_t *first_index, rt_uint32_t *frame_bytes, pdm_array_copy_t copy)
{
    rt_tick_t start = rt_tick_get();
    rt_err_t err;
    int ret;

    /* Another reader may hold the lock while it waits for frames. */
    err = rt_mutex_take_interruptible(&pa->read_lock, timeout);
    if (err == -RT_ETIMEOUT)
        return 0;
    if (err != RT_EOK)
        return -EINTR;
    for (;;) {
        rt_tick_t waited = rt_tick_get() - start;

        if (!pa->ring) {
            ret = -EPIPE;
            break;
        }
        /* The frame size holds while the buffer exists and read_lock is held. */
        *frame_bytes = pa->frame_bytes;
        if (room / pa->frame_bytes < frames)
            frames = room / pa->frame_bytes;
        if (!frames) {
            ret = -EINVAL;
            break;
        }
        if ((ret = pdm_array_dequeue(pa, buf, frames, first_index, copy)))
            break;
        if (pa->error) {
            ret = pa->error;
            break;
        }
        if (!pa->running) {
            ret = -EPIPE;
            break;
        }
        if (timeout != RT_WAITING_FOREVER && waited >= (rt_tick_t)timeout)
            break;
        err = rt_sem_take_interruptible(&pa->data,
                                        timeout == RT_WAITING_FOREVER ? RT_WAITING_FOREVER : timeout - (rt_int32_t)waited);
        if (err != RT_EOK && err != -RT_ETIMEOUT) {
            ret = -EINTR;
            break;
        }
    }
    rt_mutex_release(&pa->read_lock);
    return ret;
}

/* timeout_ms in ticks, rounded up. An RT-Thread timer runs for less than
 * RT_TICK_MAX / 2 ticks (24.8 days at 1 kHz): a longer wait is cut to that. */
static rt_int32_t read_timeout(int32_t ms)
{
    rt_uint64_t ticks;

    if (ms < 0)
        return RT_WAITING_FOREVER;
    ticks = ((rt_uint64_t)ms * RT_TICK_PER_SECOND + 999) / 1000;
    return ticks < RT_TICK_MAX / 2 ? (rt_int32_t)ticks : (rt_int32_t)(RT_TICK_MAX / 2 - 1);
}

static int ioc_read(struct pdm_array *pa, void *args)
{
    struct pdm_array_read r;
    rt_uint32_t frame_bytes;
    rt_int32_t timeout;
    int ret;

    if (lwp_get_from_user_ex(&r, args, sizeof(r)))
        return -EFAULT;
    if (!r.frames || r.timeout_ms < -1)
        return -EINVAL;
    timeout = read_timeout(r.timeout_ms);
    /* r.buf is the caller's memory; copy_user checks it. */
    ret = take_frames(pa, r.buf, r.frames, (rt_size_t)-1, timeout, &r.first_index, &frame_bytes, copy_user);
    if (ret < 0)
        return ret;
    r.frames = (uint32_t)ret;
    return lwp_put_to_user_ex(args, &r, sizeof(r)) ? -EFAULT : 0;
}

static int pa_ioctl(struct dfs_fd *fd, int cmd, void *args)
{
    struct pdm_array *pa = file_array(fd);
    struct pdm_array_start_ext start = {0};
    rt_size_t start_size;
    struct pdm_array_stats stats;
    struct pdm_array_gain gain;
    struct pdm_array_timing timing = {0};
    rt_uint32_t disconnected;
    rt_uint32_t mask;
    struct pdm_array_meters meters = {0};
    struct pdm_array_flash flash;
    int ret;

    switch ((unsigned int)cmd) {
    case PDM_ARRAY_IOC_FLASH:
        if (lwp_get_from_user_ex(&flash, args, sizeof(flash)))
            return -EFAULT;
        if (rt_mutex_take_interruptible(&pa->lock, RT_WAITING_FOREVER) != RT_EOK)
            return -EINTR;
        ret = pdm_array_flash_op(pa, &flash);
        rt_mutex_release(&pa->lock);
        if (!ret && flash.op == 1 && lwp_put_to_user_ex(args, &flash, sizeof(flash)))
            return -EFAULT;
        return ret;
    case PDM_ARRAY_IOC_INFO:
        return lwp_put_to_user_ex(args, &pa->info, sizeof(pa->info)) ? -EFAULT : 0;
    case PDM_ARRAY_IOC_TIMING:
        if (rt_mutex_take_interruptible(&pa->lock, RT_WAITING_FOREVER) != RT_EOK)
            return -EINTR;
        ret = pdm_array_get_timing(pa, &timing);
        rt_mutex_release(&pa->lock);
        if (!ret && lwp_put_to_user_ex(args, &timing, sizeof(timing)))
            return -EFAULT;
        return ret;
    case PDM_ARRAY_IOC_MUTE:
    case PDM_ARRAY_IOC_POLARITY:
        if (lwp_get_from_user_ex(&mask, args, sizeof(mask)))
            return -EFAULT;
        if (rt_mutex_take_interruptible(&pa->lock, RT_WAITING_FOREVER) != RT_EOK)
            return -EINTR;
        ret = (unsigned int)cmd == PDM_ARRAY_IOC_MUTE ? pdm_array_set_mute(pa, mask) :
                                                       pdm_array_set_polarity(pa, mask);
        rt_mutex_release(&pa->lock);
        return ret;
    case PDM_ARRAY_IOC_METERS:
        if (rt_mutex_take_interruptible(&pa->lock, RT_WAITING_FOREVER) != RT_EOK)
            return -EINTR;
        ret = pdm_array_get_meters(pa, &meters);
        rt_mutex_release(&pa->lock);
        if (!ret && lwp_put_to_user_ex(args, &meters, sizeof(meters)))
            return -EFAULT;
        return ret;
    case PDM_ARRAY_IOC_DETECT:
        if (rt_mutex_take_interruptible(&pa->lock, RT_WAITING_FOREVER) != RT_EOK)
            return -EINTR;
        ret = pdm_array_detect(pa, &disconnected);
        rt_mutex_release(&pa->lock);
        if (!ret && lwp_put_to_user_ex(args, &disconnected, sizeof(disconnected)))
            return -EFAULT;
        return ret;
    case PDM_ARRAY_IOC_START:
    case PDM_ARRAY_IOC_START_EXT:
        start_size = (unsigned int)cmd == PDM_ARRAY_IOC_START ? sizeof(start.params) : sizeof(start);
        if (lwp_get_from_user_ex(&start, args, start_size))
            return -EFAULT;
        if (rt_mutex_take_interruptible(&pa->lock, RT_WAITING_FOREVER) != RT_EOK)
            return -EINTR;
        ret = pdm_array_start(pa, &start);
        if (!ret && lwp_put_to_user_ex(args, &start, start_size)) {
            pdm_array_stop(pa);
            ret = -EFAULT;
        }
        rt_mutex_release(&pa->lock);
        return ret;
    case PDM_ARRAY_IOC_STOP:
        rt_mutex_take(&pa->lock, RT_WAITING_FOREVER);
        ret = pdm_array_stop(pa);
        rt_mutex_release(&pa->lock);
        return ret;
    case PDM_ARRAY_IOC_STATS:
        stats = pa->stats;
        return lwp_put_to_user_ex(args, &stats, sizeof(stats)) ? -EFAULT : 0;
    case PDM_ARRAY_IOC_READ:
        return ioc_read(pa, args);
    case PDM_ARRAY_IOC_SET_GAIN:
        if (lwp_get_from_user_ex(&gain, args, sizeof(gain)))
            return -EFAULT;
        if (rt_mutex_take_interruptible(&pa->lock, RT_WAITING_FOREVER) != RT_EOK)
            return -EINTR;
        ret = pdm_array_set_gain(pa, &gain);
        rt_mutex_release(&pa->lock);
        return ret;
    case PDM_ARRAY_IOC_GET_GAIN:
        if (lwp_get_from_user_ex(&gain, args, sizeof(gain)))
            return -EFAULT;
        if (rt_mutex_take_interruptible(&pa->lock, RT_WAITING_FOREVER) != RT_EOK)
            return -EINTR;
        ret = pdm_array_get_gain(pa, &gain);
        rt_mutex_release(&pa->lock);
        if (!ret && lwp_put_to_user_ex(args, &gain, sizeof(gain)))
            ret = -EFAULT;
        return ret;
    default:
        return -ENOTTY;
    }
}

/* Whole frames, like PDM_ARRAY_IOC_READ without the index. */
static int pa_read(struct dfs_fd *fd, void *buf, size_t len)
{
    struct pdm_array *pa = file_array(fd);
    rt_uint32_t frame_bytes, index;
    int ret;

    ret = take_frames(pa, buf, len, len, fd->flags & O_NONBLOCK ? 0 : RT_WAITING_FOREVER, &index, &frame_bytes,
                      copy_kernel);
    if (!ret)
        return -EAGAIN;
    return ret < 0 ? ret : ret * (int)frame_bytes;
}

static int pa_poll(struct dfs_fd *fd, struct rt_pollreq *req)
{
    struct pdm_array *pa = file_array(fd);

    rt_poll_add(&pa->dev.wait_queue, req);
    if (pdm_array_queued(pa))
        return POLLIN;
    if (pa->error)
        return POLLERR;
    if (!pa->running)
        return POLLHUP;
    return 0;
}

static const struct dfs_file_ops pa_fops = {
    .open = pa_open,
    .close = pa_close,
    .ioctl = pa_ioctl,
    .read = pa_read,
    .poll = pa_poll,
};

void pdm_array_wake_readers(struct pdm_array *pa, int events)
{
    /* One pending count is enough: the reader rechecks the buffer. */
    if (!pa->data.value)
        rt_sem_release(&pa->data);
    rt_wqueue_wakeup(&pa->dev.wait_queue, (void *)(rt_ubase_t)events);
}

rt_err_t pdm_array_dev_register(struct pdm_array *pa, const char *name)
{
    rt_err_t ret;

    pa->dev.type = RT_Device_Class_Char;
    ret = rt_device_register(&pa->dev, name, RT_DEVICE_FLAG_RDONLY);
    if (ret != RT_EOK) {
        LOG_E("cannot register %s (%d)", name, ret);
        return ret;
    }
    /* rt_device_register() clears fops. */
    pa->dev.fops = &pa_fops;
    pa->dev_registered = RT_TRUE;
    return RT_EOK;
}

void pdm_array_dev_unregister(struct pdm_array *pa)
{
    if (pa->dev_registered) {
        rt_device_unregister(&pa->dev);
        pa->dev_registered = RT_FALSE;
    }
}
