# RT-Smart heap diagnostics

Run `free` (bytes) or `free -h` to compare the heap and buddy page pools.
`Largest` is the largest free block, not the total space available across
blocks. `Blocks` counts free blocks. Used and peak include allocator overhead.
`list_page` shows the buddy orders; `list_page -a` includes up to 64 addresses.

## Heap fallback and lifetime

If the system heap cannot satisfy a request, `rt_malloc` tries other globally
registered heaps without waiting for their locks. It can return `NULL` when
the only suitable heap is busy. Waiting on an unprotected heap would race
with its removal. Module-private heaps are not in the global registry.

While a fallback allocation is live, `rt_memheap_detach` returns `-RT_EBUSY`.
Keep the heap and its backing memory intact until detach succeeds.

## Finding fragmentation

`list_heap` reports each memheap's block distribution by payload capacity,
not requested size. Each block belongs to the first bin it fits. Fragmentation
is `100 * (free - largest) / free`, or zero for a full heap.

- `list_heap -p` shows live blocks between free regions. All blocks in a run
  would have to be released for the two holes to merge. Pins can be legitimate.
- `list_heap -a` shows allocated and free blocks in address order.
- Detail views report totals and up to 16 rows per heap. Use an offset such as
  `list_heap -p 16` for the next rows. Each invocation takes a fresh sample.
  Retry a command if a heap reports busy.

## Comparing live allocations

Enable `RT_USING_MEMHEAP_TRACE` in RT-Smart menuconfig for a diagnostic build.
It adds metadata to every block header, changing the usable capacity. Keep the
matching unstripped `rtthread.elf` for address resolution.

1. Warm up the workload and run `list_heap -s` to mark a baseline.
2. Run the workload, then let worker threads and deferred cleanup finish.
3. Run `list_heap -d` to inspect blocks allocated since the baseline that
   are still live. Repeating this command does not move the baseline.
   In-place reallocations retain the original allocation identity.
4. Compare repeated laps at the same idle point. Look for growing live counts
   and bytes at the same caller, not just recently replaced background objects.
   Resolve a caller PC with
   `riscv64-unknown-linux-musl-addr2line -f -e rtthread.elf 0xADDRESS`.

The recorded caller is the function that called the allocator directly. Blocks
requested through `rt_malloc_align`, `rt_strdup`, `rt_object_allocate` or the C
library `malloc`, `calloc` and `realloc` therefore show that wrapper, not the
code that asked for the memory. Growth at one of these addresses can come from
several places; use the block size, thread name and tick to tell them apart.

## Isolating small allocations

Enable `RT_USING_MEMHEAP_SMALL_POOLS` independently of tracing to reserve
`RT_MEMHEAP_POOL64_KB` KiB for requests up to 64 bytes and
`RT_MEMHEAP_POOL256_KB` KiB for requests of 65 to 256 bytes. Defaults are 128
and 256 KiB respectively, taken from the existing system heap. If the heap
cannot accommodate both reserves, the original heap is used. Full classes
spill into the general heap; general allocations do not consume the reserves.
Use peak usage in `free` to size the pools. This policy never relocates live
allocations or frees suspected leaks.

Run `python3 -B test_memory_stats.py` here for the host sanitizer matrix
(default, trace, small pools, both, and a module unload/retry build).
`test_futex_stack_lifecycle.py` includes the original fragmentation reproducer
without small pools.
