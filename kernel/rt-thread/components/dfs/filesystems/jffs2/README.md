# RT-Smart JFFS2

This is the eCos-derived JFFS2 core with RT-Thread DFS/MTD adapters. Its scan
and node-management sources retain July 2005 revision identifiers. It is not
a complete port of a current Linux release.

The mount path was compared against Linux mainline commit
[`d89e1d186ec9`](https://github.com/torvalds/linux/tree/d89e1d186ec9271bf78e62771779e9fc03bf0fc3/fs/jffs2)
on 2026-10-30. The following changes are incorporated:

| Change | Upstream reference | RT-Smart adaptation |
| --- | --- | --- |
| Allocate node references in batches | [9bfeb691e75b](https://github.com/torvalds/linux/commit/9bfeb691e75b21fdaa80ffae719083200b190381) | References come from slabs, see below. Existing `next_phys` links and individual free calls remain compatible with the eCos core. |
| Reduce the initial empty-block probe to 256 bytes | [41bdc602eca8](https://github.com/torvalds/linux/commit/41bdc602eca8738d6f3c71235744f72d888fe6b4) | Retain a separate 1 KiB refill buffer so a directory node with a 255-byte filename fits. |
| Check every inode header CRC before accepting the node | [53043002ef6c](https://github.com/torvalds/linux/commit/53043002ef6cc0369fd5c5fa0a257f290ba6a3a6) | Reject a corrupt later version even when its inode already has a cache entry. |
| Accept a valid inode-only image with erased blocks | [a68005a36dc3](https://github.com/torvalds/linux/commit/a68005a36dc3a351957821d8820ffbfacb21dd36) | Any node with a valid header CRC, also an obsolete one, shows that the flash holds JFFS2. A mount leaves blocks unerased, so after a power cut in the first write there may be neither a cleanmarker nor a valid node. |

Records that live as long as a mount or an open file (`raw_node_ref`, `full_dnode`,
`node_frag`, `tmp_dnode_info`, `inode_cache`, `full_dirent`) are kept in slabs: 4 KiB
pages from the page allocator that hold one type each. On the heap each record
would carry a 48-byte header, and tens of thousands of them would leave it in
pieces. An empty slab is given back at once, so closing or deleting files returns
their memory. Without `RT_USING_USERSPACE` the slabs come from the heap.

The first mount reserves `RT_JFFS2_NODE_POOL_KB` (default 256) for the slabs of all
types and volumes, and the last unmount releases it. The size is not a limit.
JFFS2 needs a reference for every node, also for deleted names, so refusing new
nodes can keep a flash full after all files are deleted.

A mount does not erase blocks. Blocks that hold only deleted data stay pending and
are erased one by one when a write needs space. After many deletions the mount is
fast, and the writes that follow take the erase time instead: about 0.16 s for each
64 KiB on SPI NOR.

A node is checked and decompressed as a whole, up to 4 KiB, also for a read of a few
bytes. Nodes read in part are kept in a cache of `RT_JFFS2_READ_CACHE_KB` (default 64)
for each volume, see `dfs_cache.h`, for the reads of their other parts. A node never
changes, so its place on the flash identifies it until the block is erased:
`jffs2_flash_erase()` drops the nodes of the block. Any other way to erase or rewrite a
block of a mounted volume would have to do that, too. Without memory for a line, a read
uses a temporary buffer as before.

Mount/unmount use the DFS adapter's filesystem mutex to protect the lifecycle of
the slabs and compressors; a mutex protects the slabs themselves. When no memory
is left, operations fail with `ENOMEM`. A file whose node tree cannot be built
completely is not opened, because reads would return zeros or old data.
Allocated records are not zeroed; callers initialize each field before use.
Once a reference is linked into the physical node list, that list owns its
lifetime. GC write failures retain partial-write references in that list and
free unused retry references exactly once.

The on-flash format is unchanged. Existing compressed images and writable
mounts remain supported. This does not add Linux's compact reference layout,
XATTR support, or eraseblock summaries. Summary support would require both
summary scanning/writing in the filesystem and generation of summary nodes
in factory images; running `sumtool` alone does not accelerate this port.

There are no automated tests. Board mount, read/write, remount and
power-loss checks are needed for each change.
