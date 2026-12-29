#pragma once

#include <stdbool.h>
#include <stdint.h>

#define LINE_MAX_SIZE       (64)

#define RT_SMART_CONFIG_FILE_PATH  "/bin/config.txt"

/* Exists from before the /data partition is created until it is formatted and
 * mounted, so that a power failure in between is made up for at the next boot. */
#define DATA_FORMAT_MARKER_PATH    "/bin/auto_mkfs_data"

extern bool g_fs_mount_data_succ;

static inline __attribute__((always_inline)) uint32_t shash(const char *s) {
  uint32_t v = 5381;
  if (s) {
    while (*s)
      v = (v << 5) + v + (*s++);
  }
  return v;
}

void excute_sdcard_config(void);

/* main.c: 0 or a negative errno, sets g_fs_mount_data_succ */
int mnt_mount_data(bool created);
