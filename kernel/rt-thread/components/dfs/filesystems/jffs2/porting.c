#include <linux/kernel.h>
#include <linux/crc32.h>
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

/* As jffs2_truncate_file() of fs-ecos.c, which only empties a file: a node
 * without data sets the size, in the version order of the file's nodes. */
int jffs2_cut_file(void * node, unsigned size)
{
#ifndef CYGOPT_FS_JFFS2_WRITE
	(void)node;
	(void)size;
	return EROFS;
#else
	struct _inode *inode = (struct _inode *)node;
	struct jffs2_inode_info *f = JFFS2_INODE_INFO(inode);
	struct jffs2_sb_info *c = JFFS2_SB_INFO(inode->i_sb);
	struct jffs2_full_dnode *new_metadata, *old_metadata;
	struct jffs2_raw_inode *ri;
	uint32_t phys_ofs, alloclen;
	int err;

	ri = jffs2_alloc_raw_inode();
	if (!ri)
		return ENOMEM;
	err = jffs2_reserve_space(c, sizeof(*ri), &phys_ofs, &alloclen, ALLOC_NORMAL);
	if (err) {
		jffs2_free_raw_inode(ri);
		return err < 0 ? -err : err;
	}
	down(&f->sem);
	memset(ri, 0, sizeof(*ri));
	ri->magic = cpu_to_je16(JFFS2_MAGIC_BITMASK);
	ri->nodetype = cpu_to_je16(JFFS2_NODETYPE_INODE);
	ri->totlen = cpu_to_je32(sizeof(*ri));
	ri->hdr_crc = cpu_to_je32(crc32(0, ri, sizeof(struct jffs2_unknown_node)-4));

	ri->ino = cpu_to_je32(inode->i_ino);
	ri->version = cpu_to_je32(++f->highest_version);
	ri->uid = cpu_to_je16(inode->i_uid);
	ri->gid = cpu_to_je16(inode->i_gid);
	ri->mode = cpu_to_jemode(inode->i_mode);
	ri->isize = cpu_to_je32(size);
	ri->atime = cpu_to_je32(inode->i_atime);
	ri->ctime = cpu_to_je32(inode->i_ctime);
	ri->mtime = cpu_to_je32(jffs2_get_timestamp());
	ri->compr = JFFS2_COMPR_NONE;
	ri->node_crc = cpu_to_je32(crc32(0, ri, sizeof(*ri)-8));
	new_metadata = jffs2_write_dnode(c, f, ri, NULL, 0, phys_ofs, ALLOC_NORMAL);
	jffs2_free_raw_inode(ri);
	if (IS_ERR(new_metadata)) {
		up(&f->sem);
		jffs2_complete_reservation(c);
		err = PTR_ERR(new_metadata);
		return err < 0 ? -err : err;
	}

	inode->i_mtime = jffs2_get_timestamp();
	inode->i_size = size;
	jffs2_truncate_fragtree(c, &f->fragtree, size);
	old_metadata = f->metadata;
	f->metadata = new_metadata;
	if (old_metadata) {
		jffs2_mark_node_obsolete(c, old_metadata->raw);
		jffs2_free_full_dnode(old_metadata);
	}
	up(&f->sem);
	jffs2_complete_reservation(c);

	return 0;
#endif
}
