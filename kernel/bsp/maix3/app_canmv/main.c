/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 */
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdbool.h>

#include <fcntl.h>

#include <rthw.h>
#include <rtthread.h>

#ifdef RT_USING_MSH
#include <msh.h>
#endif

#include <dfs_fs.h>
#include <dfs_posix.h>
#include <sys/stat.h>

#ifdef RT_USING_LWP
#include <lwp.h>
#include <lwp_pid.h>
#endif

#include <ioremap.h>
#include <riscv_io.h>

#include "board.h"

#include "./config.h"
#include "sdk_version.h"

#include "drv_gpio.h"

#include "sysctl_pwr.h"
#include "sysctl_boot.h"

#define K230_TRUSTED_PRELOAD_CMD "@preload"
#define MMCSD_CARD_DETECT_TIMEOUT_MS 600

#ifdef RT_USING_SDIO
extern int kd_sdhci_wait_card(int id, int timeout);
#endif

#ifdef ENABLE_CHERRY_USB

#ifdef ENABLE_CHERRY_USB_OTG
#include "usbotg_core.h"
#endif // ENABLE_CHERRY_USB_OTG

#if defined(ENABLE_CHERRY_USB_DEVICE) || defined(ENABLE_CHERRY_USB_OTG)
#include "usbd_desc.h"
#endif // ENABLE_CHERRY_USB_DEVICE || ENABLE_CHERRY_USB_OTG

#if defined(ENABLE_CHERRY_USB_HOST) || defined(ENABLE_CHERRY_USB_OTG)
#include "usbh_core.h"
#include "drv_gpio.h"
#endif // ENABLE_CHERRY_USB_HOST || ENABLE_CHERRY_USB_OTG

#if defined(ENABLE_CHERRY_USB_DEVICE) && defined (ENABLE_CHERRY_USB_HOST) && !defined(ENABLE_CHERRY_USB_OTG)
  #if CHERRY_USB_DEVICE_USING_DEV + CHERRY_USB_HOST_USING_DEV != 1
    #error "Can not set same usb device as device and host"
  #endif
#endif

#endif // ENABLE_CHERRY_USB

bool g_fs_mount_data_succ = false;
bool g_fs_mount_sdcard_succ = false;

pid_t exec(char *filename, int debug, int argc, char **argv);

#if defined(ENABLE_CHERRY_USB) && !defined(ENABLE_CHERRY_USB_OTG) && defined(ENABLE_CHERRY_USB_HOST) && defined(ENABLE_CANMV_USB_HOST)
struct usbh_initialize_async_arg {
  uint8_t busid;
  uint32_t reg_base;
};

static struct usbh_initialize_async_arg usbh_initialize_async_args;

static void usbh_initialize_async_entry(void *parameter)
{
  struct usbh_initialize_async_arg *arg = (struct usbh_initialize_async_arg *)parameter;

  usbh_initialize(arg->busid, arg->reg_base);
}

static int usbh_initialize_async(uint8_t busid, uint32_t reg_base)
{
  rt_thread_t tid;

  usbh_initialize_async_args.busid = busid;
  usbh_initialize_async_args.reg_base = reg_base;

  tid = rt_thread_create("usbh_init",
                         usbh_initialize_async_entry,
                         &usbh_initialize_async_args,
                         4096,
                         RT_THREAD_PRIORITY_MAX - 1,
                         20);
  if (tid) {
    rt_thread_startup(tid);
    return 0;
  }

  return usbh_initialize(busid, reg_base);
}
#endif

/* How long VBUS is held low at boot to force a USB device re-enumeration. */
#ifndef CANMV_USB_PWR_CYCLE_MS
#define CANMV_USB_PWR_CYCLE_MS 100
#endif

static const struct dfs_mount_tbl* const auto_mount_table[SYSCTL_BOOT_MAX] = {
    (const struct dfs_mount_tbl[]) {
        /* Nor Flash */
#ifdef BSP_USING_SPI_NOR
        { "nor0", "/bin", "jffs2", 0, 0 },
        { "nor1", "/sdcard", "jffs2", 0, 0 },
#endif
        { 0 },
    },
    (const struct dfs_mount_tbl[]) {
        /* Nand Flash */
#ifdef BSP_USING_SPI_NAND
        { "nand0", "/bin", "uffs", 0, 0 },
        { "nand1", "/sdcard", "uffs", 0, 0 },
#endif
        { 0 },
    },
    (const struct dfs_mount_tbl[]) {
        /* EMMC */
        { "sd00", "/bin", "elm", 0, 0 },
#if CONFIG_RT_PARTITION_NUMBER == 2
        { "sd01", "/data", "elm", 0, 0 },
#elif CONFIG_RT_PARTITION_NUMBER == 3
        { "sd01", "/sdcard", "elm", 0, 0 },
        { "sd02", "/data", "elm", 0, 0 },
#endif
        { 0 },
    },
    (const struct dfs_mount_tbl[]) {
        /* SdCard */
        { "sd10", "/bin", "elm", 0, 0 },
#if CONFIG_RT_PARTITION_NUMBER == 2
        { "sd11", "/data", "elm", 0, 0 },
#elif CONFIG_RT_PARTITION_NUMBER == 3
        { "sd11", "/sdcard", "elm", 0, 0 },
        { "sd12", "/data", "elm", 0, 0 },
#endif
        { 0 },
    },
};

#ifdef CONFIG_ENABLE_OTA
extern rt_err_t ota_try_register_bin_ab(void);
extern const char *ota_bin_ab_fstype(void);
#endif

/* May a /data partition without a file system be formatted? */
static bool mnt_data_format_due(void)
{
#if defined(CONFIG_RT_AUTO_RESIZE_PARTITION_ALWAYS)
    return true;
#elif defined(CONFIG_RT_AUTO_RESIZE_PARTITION)
    /* Only the partition that config.c created */
    int fd = open(DATA_FORMAT_MARKER_PATH, O_RDONLY);

    if (0 <= fd) {
        close(fd);
        return true;
    }
    return false;
#else
    return false;
#endif
}

/* Mount /data. A partition that was created for it, by this boot or by one that
 * left the marker, and has no file system yet is formatted. One that cannot be
 * read never is: it may be full of recordings. */
int mnt_mount_data(bool created)
{
    const struct dfs_mount_tbl *tbl;
    int err;

    if (g_sysctl_boot_mode >= SYSCTL_BOOT_MAX)
        return -EINVAL;
    for (tbl = auto_mount_table[g_sysctl_boot_mode]; tbl->path; tbl++) {
        if (0 == rt_strcmp("/data", tbl->path))
            break;
    }
    if (!tbl->path)
        return -ENODEV;

    err = dfs_mount(tbl->device_name, tbl->path, tbl->filesystemtype, tbl->rwflag, tbl->data) ? errno : 0;
    if ((-ENOENT == err) && (created || mnt_data_format_due())) {
        rt_kprintf("%s has no file system, formatting it for /data\n", tbl->device_name);
        err = dfs_mkfs(tbl->filesystemtype, tbl->device_name);
        if (0 == err) {
            err = dfs_mount(tbl->device_name, tbl->path, tbl->filesystemtype, tbl->rwflag, tbl->data) ? errno : 0;
        }
    }

    if (0 == err) {
        g_fs_mount_data_succ = true;
        return 0;
    }

    if (-ENODEV == err) {
        rt_kprintf("no partition %s for /data\n", tbl->device_name);
    } else {
        rt_kprintf("mount %s on /data failed, error %d.\n", tbl->device_name, err);
    }
    if (-ENOENT == err) {
        /* The address is an argument, it is full of '%' */
        rt_kprintf("%s has no file system, please format it as exFAT or FAT32.\nRefer to %s\n", tbl->device_name,
                   "https://support.microsoft.com/zh-cn/windows/"
                   "%E5%88%9B%E5%BB%BA%E5%92%8C%E6%A0%BC%E5%BC%8F%E5%8C%96%E7%A1%AC%E7%9B%98%E5%88%86%E5%"
                   "8C%BA-bbb8e185-1bda-ecd1-3465-c9728f7d7d2e");
    }
    return err;
}

static void mnt_mount_table(void)
{
    int ret;
    int err                     = 0;
#ifdef CONFIG_ENABLE_OTA
    bool has_bin_ab             = false;
#endif

    sysctl_boot_mode_e          boot_mode;
    const struct dfs_mount_tbl* mnt_tbl = NULL;

    boot_mode = g_sysctl_boot_mode;
    if (boot_mode >= SYSCTL_BOOT_MAX) {
        rt_kprintf("invalid boot mode %d\n", boot_mode);
        return;
    }

#ifdef CONFIG_ENABLE_OTA
    if (ota_try_register_bin_ab() == RT_EOK && rt_device_find("bin_ab") != RT_NULL) {
        has_bin_ab = true;
    }
#endif

    mnt_tbl = auto_mount_table[boot_mode];

    while (1) {
        const char *dev_name;
        const char *fs_type;
        if (!mnt_tbl->path) {
            break;
        }

        if (0x00 == rt_strcmp("/data", mnt_tbl->path)) {
            mnt_mount_data(false);
            mnt_tbl++;
            continue;
        }

#ifdef CONFIG_ENABLE_OTA
        if (has_bin_ab && rt_strcmp(mnt_tbl->path, "/bin") == 0) {
            dev_name = "bin_ab";
            fs_type = ota_bin_ab_fstype() ? ota_bin_ab_fstype() : mnt_tbl->filesystemtype;
        } else
#endif
        {
            dev_name = mnt_tbl->device_name;
            fs_type = mnt_tbl->filesystemtype;
        }
        ret = dfs_mount(dev_name, mnt_tbl->path, fs_type,
                        mnt_tbl->rwflag, mnt_tbl->data);
        if (ret != 0)
            err = errno;
        if (ret == 0) {
            if (0x00 == rt_strcmp("/sdcard", mnt_tbl->path)) {
                g_fs_mount_sdcard_succ = true;
            }
        } else {
            rt_kprintf("mount fs[%s] on %s failed(%d), error %d.\n", fs_type, mnt_tbl->path, ret, err);
        }

        mnt_tbl++;
    }
}

#ifdef MOUNT_SECOND_CARD

static void mount_second_card(void)
{
    int second_host;

    sysctl_boot_mode_e boot_mode = g_sysctl_boot_mode;

    second_host = SYSCTL_BOOT_EMMC == boot_mode ? 1 : 0;
    board_sdio_cd_mount(second_host);
}
#endif

static rt_bool_t auto_exec_cmd_is_trusted_preload(const char *cmd)
{
  rt_size_t leading = 0;
  rt_size_t cmd0_size = 0;

  while (cmd[leading] == ' ' || cmd[leading] == '\t') {
    leading++;
  }

  cmd += leading;

  while (cmd[cmd0_size] != '\0' && cmd[cmd0_size] != ' ' && cmd[cmd0_size] != '\t') {
    cmd0_size++;
  }

  return cmd0_size == (sizeof(K230_TRUSTED_PRELOAD_CMD) - 1)
      && rt_strncmp(cmd, K230_TRUSTED_PRELOAD_CMD, cmd0_size) == 0;
}

#ifdef FINSH_ARG_MAX
#define AUTO_EXEC_ARG_MAX FINSH_ARG_MAX
#else
#define AUTO_EXEC_ARG_MAX 10
#endif

static void auto_exec_trusted_preload(const char *cmd_line)
{
  char *cmd_copy;
  char *cursor;
  char *argv[AUTO_EXEC_ARG_MAX];
  int argc = 0;

  cmd_copy = rt_strdup(cmd_line);
  if (cmd_copy == RT_NULL) {
    rt_kprintf("auto exec trusted preload failed: no memory\n");
    return;
  }

  rt_memset(argv, 0x00, sizeof(argv));
  cursor = cmd_copy;
  while (*cursor != '\0' && argc < (int)(sizeof(argv) / sizeof(argv[0]))) {
    while (*cursor == ' ' || *cursor == '\t') {
      *cursor = '\0';
      cursor++;
    }

    if (*cursor == '\0') {
      break;
    }

    argv[argc++] = cursor;

    while (*cursor != '\0' && *cursor != ' ' && *cursor != '\t') {
      cursor++;
    }
  }

  if (argc <= 0 || exec(argv[0], 0, argc, argv) <= 0) {
    rt_kprintf("trusted preload image unavailable, enable fast boot and ensure U-Boot preloads rtapp\n");
  }

  rt_free(cmd_copy);
}

#if defined(CONFIG_ENABLE_OTA) && defined(CONFIG_OTA_FS_RECOVER_CMD) && \
    defined(RT_USING_LWP) && !defined(CONFIG_SECURE_BOOT_FIRMWARE_ENABLE)
#define OTA_FS_RECOVER_HOOK 1
#define OTA_FS_RECOVER_TIMEOUT_MS (120 * 1000)

extern rt_bool_t ota_fs_revert_requested(void);

static rt_bool_t ota_fs_journal_present(void)
{
  static const char *const journals[] = {
    "/sdcard/.ota/journal", "/sdcard/.ota/journal.tmp",
    "/data/.ota/journal",   "/data/.ota/journal.tmp",
    "/bin/.ota/journal",    "/bin/.ota/journal.tmp",
  };
  struct stat st;

  for (rt_size_t i = 0; i < sizeof(journals) / sizeof(journals[0]); i++) {
    if (stat(journals[i], &st) == 0) {
      return RT_TRUE;
    }
  }
  return RT_FALSE;
}

/*
 * RT-Smart-only images have no CanMV process to run k230_ota_fs_recover()
 * before the application starts. When an FS overlay journal exists (an A/B
 * overlay waiting for this slot's first boot, an interrupted swap) or SPL
 * requested an FS-only revert, run the configured helper and wait for it.
 */
static void ota_run_fs_recover_hook(void)
{
  char *cmd_copy;
  char *cursor;
  char *argv[AUTO_EXEC_ARG_MAX];
  int argc = 0;
  int pid;
  rt_tick_t start;
  struct stat st;

  if (rt_strlen(CONFIG_OTA_FS_RECOVER_CMD) == 0) {
    return;
  }
  if (!ota_fs_journal_present() && !ota_fs_revert_requested()) {
    return;
  }

  cmd_copy = rt_strdup(CONFIG_OTA_FS_RECOVER_CMD);
  if (cmd_copy == RT_NULL) {
    return;
  }
  rt_memset(argv, 0x00, sizeof(argv));
  cursor = cmd_copy;
  while (*cursor != '\0' && argc < (int)(sizeof(argv) / sizeof(argv[0]))) {
    while (*cursor == ' ' || *cursor == '\t') {
      *cursor = '\0';
      cursor++;
    }
    if (*cursor == '\0') {
      break;
    }
    argv[argc++] = cursor;
    while (*cursor != '\0' && *cursor != ' ' && *cursor != '\t') {
      cursor++;
    }
  }

  if (argc <= 0 || stat(argv[0], &st) != 0) {
    rt_kprintf("[ota] FS overlay update pending, but '%s' is missing; run '<ota.elf> fs-recover'\n",
               argc > 0 ? argv[0] : "");
    rt_free(cmd_copy);
    return;
  }

  rt_kprintf("[ota] FS overlay update pending: running %s\n", CONFIG_OTA_FS_RECOVER_CMD);
  pid = exec(argv[0], 0, argc, argv);
  if (pid <= 0) {
    rt_kprintf("[ota] cannot start %s (%d)\n", argv[0], pid);
    rt_free(cmd_copy);
    return;
  }
  start = rt_tick_get();
  for (;;) {
    rt_bool_t alive;
    rt_base_t level = rt_hw_interrupt_disable();
    struct rt_lwp *lwp = lwp_from_pid((pid_t)pid);
    alive = (lwp != RT_NULL && !lwp->finish) ? RT_TRUE : RT_FALSE;
    rt_hw_interrupt_enable(level);
    if (!alive)
      break;
    if (rt_tick_get() - start >= rt_tick_from_millisecond(OTA_FS_RECOVER_TIMEOUT_MS)) {
      rt_kprintf("[ota] %s still running after %u s; continuing boot\n", argv[0],
                 (unsigned int)(OTA_FS_RECOVER_TIMEOUT_MS / 1000));
      break;
    }
    rt_thread_mdelay(50);
  }
  rt_free(cmd_copy);
}
#endif /* OTA_FS_RECOVER_HOOK */

int main(void) {
#ifdef CONFIG_FAST_BOOT_QUIET
  rt_kprintf("SDK: %s, nncase: %s\n", SDK_VERSION_, NNCASE_VERSION_);
#else
  rt_kprintf("\n#############SDK VERSION######################################\n");
  rt_kprintf("SDK   : %s\n", SDK_VERSION_);
#ifdef CONFIG_SDK_ENABLE_CANMV
  rt_kprintf("CanMV : %s\n", CANMV_VERSION_);
#endif //CONFIG_SDK_ENABLE_CANMV
  rt_kprintf("nncase: %s\n", NNCASE_VERSION_);
  rt_kprintf("##############################################################\n");
#endif

#ifdef RT_USING_SDIO
  if (g_sysctl_boot_mode == SYSCTL_BOOT_EMMC ||
      g_sysctl_boot_mode == SYSCTL_BOOT_SDCARD) {
    int boot_host = g_sysctl_boot_mode == SYSCTL_BOOT_EMMC ? 0 : 1;
    if (kd_sdhci_wait_card(boot_host,
                           rt_tick_from_millisecond(
                               MMCSD_CARD_DETECT_TIMEOUT_MS)) !=
        MMCSD_HOST_PLUGED) {
      rt_kprintf("no boot mmc device on SDIO%d\n", boot_host);
    }
  }
#endif //RT_USING_SDIO

#if defined(ENABLE_CHERRY_USB) && !defined(ENABLE_CHERRY_USB_OTG) && defined(ENABLE_CHERRY_USB_HOST) && defined(ENABLE_CANMV_USB_HOST)
  /* Start the host and its VBUS off interval before mounting. Flash I/O gives
   * the background host thread time to run; device initialization stays later. */
  void *usb_host_base = rt_ioremap((void *)(0x91500000UL +
                                           CHERRY_USB_HOST_USING_DEV * 0x40000UL), 0x10000);
#ifdef CANMV_USB_PWR_PIN
  int usb_host_pin = CANMV_USB_PWR_PIN;
  rt_tick_t usb_host_power_off_tick = 0;
  if (usb_host_pin >= 0) {
    /* Reset does not clear the output latch. Keep the cold-plug power cycle
     * so a previously enumerated peripheral drops its old USB address. */
    kd_pin_mode(usb_host_pin, GPIO_DM_OUTPUT);
    kd_pin_write(usb_host_pin, !CANMV_USB_PWR_PIN_VALID_VAL);
    usb_host_power_off_tick = rt_tick_get();
  }
#endif
  usbh_initialize_async(0, (uint32_t)(uintptr_t)usb_host_base);
#endif

  mnt_mount_table();
  excute_sdcard_config();

#if defined (RT_USING_SDIO) && defined (MOUNT_SECOND_CARD)
  mount_second_card();
#endif // MOUNT_SECOND_CARD

#if defined (RT_RECOVERY_MPY_AUTO_EXEC_PY)
  extern int check_delete_file_mark(void);
  check_delete_file_mark();
#endif

#ifdef ENABLE_CHERRY_USB
  void *usb_base;
  const void *usb_dev_addr[2] = {(void *)0x91500000UL, (void *)0x91540000UL};

#if defined (ENABLE_CHERRY_USB_OTG)
  usb_base = (void *)rt_ioremap((void *)usb_dev_addr[CHERRY_USB_OTG_USING_DEV], 0x10000);
  board_usb_device_register();
  usbotg_initialize(0, (uint32_t)(long)usb_base, board_usb_device_event_handler, USBOTG_MODE_OTG);
#else
  /* The host was started before mounting, ahead of USB device setup. */
#if defined (ENABLE_CHERRY_USB_HOST) && defined (ENABLE_CANMV_USB_HOST)
#ifdef CANMV_USB_PWR_PIN
  if(0 <= usb_host_pin) {
    rt_tick_t elapsed = (rt_tick_t)(rt_tick_get() - usb_host_power_off_tick);
    /* One extra tick covers the fractional tick at the GPIO transition. */
    rt_tick_t off_ticks = rt_tick_from_millisecond(CANMV_USB_PWR_CYCLE_MS) + 1;
    if (elapsed < off_ticks)
      rt_thread_delay(off_ticks - elapsed);
    kd_pin_write(usb_host_pin, CANMV_USB_PWR_PIN_VALID_VAL);
  }
#endif

#endif // ENABLE_CHERRY_USB_HOST

#if defined (ENABLE_CHERRY_USB_DEVICE)
  usb_base = (void *)rt_ioremap((void *)usb_dev_addr[CHERRY_USB_DEVICE_USING_DEV], 0x10000);
  board_usb_device_init(usb_base);
#endif // ENABLE_CHERRY_USB_DEVICE

#endif // ENABLE_CHERRY_USB_OTG
#endif //ENABLE_CHERRY_USB

#if defined CONFIG_BOARD_K230D_CANMV_LABPLUS_AI_CAMERA \
  || CONFIG_BOARD_K230D_CANMV_LABPLUS_AI_CAMERA_V2

  writel(0x8009900d, (volatile void *)(uintptr_t)(CMU_BASE_ADDR + 0x04UL));
  writel(0x8000040d, (volatile void *)(uintptr_t)(CMU_BASE_ADDR + 0x08UL));
  writel(0x80000c67, (volatile void *)(uintptr_t)(CMU_BASE_ADDR + 0x0CUL));
  writel(0x800002c2, (volatile void *)(uintptr_t)(CMU_BASE_ADDR + 0x80UL));

#endif

#ifdef OTA_FS_RECOVER_HOOK
  ota_run_fs_recover_hook();
#endif

  {
    size_t cmd_length = rt_strlen(CONFIG_RTT_AUTO_EXEC_CMD);

    if(cmd_length) {
      if (auto_exec_cmd_is_trusted_preload(CONFIG_RTT_AUTO_EXEC_CMD)) {
        auto_exec_trusted_preload(CONFIG_RTT_AUTO_EXEC_CMD);
      }
#ifdef CONFIG_SECURE_BOOT_FIRMWARE_ENABLE
      else {
        rt_kprintf("secure boot requires CONFIG_RTT_AUTO_EXEC_CMD to start with @preload; skip auto exec\n");
      }
#elif defined(RT_USING_MSH)
      else {
        msh_exec(CONFIG_RTT_AUTO_EXEC_CMD, cmd_length);
      }
#else
      else {
        rt_kprintf("msh disabled; skip auto exec\n");
      }
#endif
    }
  }

  return 0;
}
