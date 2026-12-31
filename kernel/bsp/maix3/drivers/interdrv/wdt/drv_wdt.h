/*
 * Copyright (c) 2011-2022, Shanghai Real-Thread Electronic Technology Co.,Ltd
 *
 * Change Logs:
 * Date           Author       Notes
 * 2022-04-01     SummerGift   add i2c driver
 */

#ifndef DRV_WDT_H_
#define DRV_WDT_H_

#include <rtdef.h>
#include <sys/ioctl.h>

/* Errors are POSIX codes, so that errno is right in a process: EBUSY if the caller
 * is not the owner and cannot become it, EINVAL for a bad argument or a command
 * that this kernel does not have. */
#define KD_DEVICE_CTRL_WDT_START            _IOW('W', 1, int) /* start watchdog */
#define KD_DEVICE_CTRL_WDT_KEEPALIVE        _IOW('W', 2, int) /* refresh watchdog */
#define KD_DEVICE_CTRL_WDT_SET_TIMEOUT      _IOW('W', 3, int) /* set timeout(in seconds), at least 1 */
#define KD_DEVICE_CTRL_WDT_GET_TIMEOUT      _IOW('W', 4, int) /* get timeout(in seconds), writes an rt_uint64_t */
#define KD_DEVICE_CTRL_WDT_GET_TIMELEFT     _IOW('W', 5, int) /* future: get the left time before reboot, EINVAL without KD_WDT_ENABLE_PRETIMEOUT */
#define KD_DEVICE_CTRL_WDT_SET_PRETIMEOUT   _IOW('W', 6, int) /* future: set pretimeout(in seconds), EINVAL without KD_WDT_ENABLE_PRETIMEOUT */
#define KD_DEVICE_CTRL_WDT_SET_AUTO_HANDOFF _IOW('W', 7, int) /* owner: 1 resumes kernel feeding on release */
#define KD_DEVICE_CTRL_WDT_RELEASE          _IO('W', 8) /* owner: give up the watchdog now */

/* Restarts the watchdog, unless a process has disabled automatic handoff. */
rt_err_t kd_wdt_feed(void);

#endif /* DRV_WDT_H_ */
