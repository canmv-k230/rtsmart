#include <linux/kernel.h>
#include "nodelist.h"

#include "porting.h"

time_t jffs2_get_timestamp(void)
{
    return 0;
}

void jffs2_get_info_from_sb(void * data, struct jffs2_fs_info * info)
{
	struct super_block *jffs2_sb;
	struct jffs2_sb_info *c;
	uint32_t avail, resv;

	jffs2_sb = (struct super_block *)(data);
	c = JFFS2_SB_INFO(jffs2_sb);

	info->sector_size = c->sector_size;
	info->nr_blocks = c->nr_blocks;
	/* As Linux jffs2_statfs(): writes fail with ENOSPC once fewer than
	 * resv_blocks_write erase blocks are left (4 blocks = 256 KiB on a
	 * 4 MiB / 64 KiB NOR partition), so that space is not available. */
	avail = c->free_size + c->dirty_size;
	resv = c->resv_blocks_write * c->sector_size;
	info->free_size = (avail > resv) ? avail - resv : 0;
}
