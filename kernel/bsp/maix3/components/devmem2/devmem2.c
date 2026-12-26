#include <rtthread.h>
#ifdef RT_USING_MSH
#include <rthw.h>
#include <stdint.h>
#include <ioremap.h>
#include "riscv_io.h"
#include "riscv_mmu.h"

#define MAP_SIZE    PAGE_SIZE
#define MAP_MASK    (MAP_SIZE - 1)

static rt_bool_t devmem2_parse_u64(const char *arg, rt_uint64_t *value)
{
    rt_uint64_t result = 0;
    unsigned int base = 10;
    const char *p = arg;

    if (!p || !*p)
        return RT_FALSE;

    if (p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) {
        base = 16;
        p += 2;
        if (!*p)
            return RT_FALSE;
    }

    for (; *p; ++p) {
        unsigned int digit;

        if (*p >= '0' && *p <= '9') {
            digit = (unsigned int)(*p - '0');
        } else if (base == 16 && *p >= 'a' && *p <= 'f') {
            digit = (unsigned int)(*p - 'a' + 10);
        } else if (base == 16 && *p >= 'A' && *p <= 'F') {
            digit = (unsigned int)(*p - 'A' + 10);
        } else {
            return RT_FALSE;
        }

        if (result > (UINT64_MAX - digit) / base)
            return RT_FALSE;
        result = result * base + digit;
    }

    *value = result;
    return RT_TRUE;
}

static rt_bool_t devmem2_parse_type(const char *arg, unsigned int *width, rt_uint64_t *max_val)
{
    if (!arg || !arg[0] || arg[1] != '\0')
        return RT_FALSE;

    switch (arg[0]) {
    case 'b':
    case 'B':
        *width = 1;
        *max_val = UINT8_MAX;
        return RT_TRUE;
    case 'h':
    case 'H':
        *width = 2;
        *max_val = UINT16_MAX;
        return RT_TRUE;
    case 'w':
    case 'W':
        *width = 4;
        *max_val = UINT32_MAX;
        return RT_TRUE;
    case 'd':
    case 'D':
        *width = 8;
        *max_val = UINT64_MAX;
        return RT_TRUE;
    default:
        return RT_FALSE;
    }
}

static rt_uint64_t devmem2_read(const volatile void *addr, unsigned int width)
{
    switch (width) {
    case 1:
        return (rt_uint64_t)readb(addr) & UINT8_MAX;
    case 2:
        return (rt_uint64_t)readw(addr) & UINT16_MAX;
    case 4:
        return (rt_uint64_t)readl(addr) & UINT32_MAX;
    default:
        return readq(addr);
    }
}

static void devmem2_write(volatile void *addr, unsigned int width, rt_uint64_t val)
{
    switch (width) {
    case 1:
        writeb((rt_uint8_t)val, addr);
        break;
    case 2:
        writew((rt_uint16_t)val, addr);
        break;
    case 4:
        writel((rt_uint32_t)val, addr);
        break;
    default:
        writeq(val, addr);
        break;
    }
}

static int devmem2(int argc, char **argv)
{
    volatile rt_uint8_t *virt_addr;
    void *map_base;
    rt_uint64_t target;
    rt_uint64_t read_result;
    rt_uint64_t writeval = 0;
    rt_uint64_t max_val = UINT32_MAX;
    unsigned int width = 4;
    rt_ubase_t page_base;
    rt_ubase_t page_offset;
    int hex_digits;

    if (argc < 2 || argc > 4) {
        rt_kprintf("\nUsage:\t%s { address } [ type [ data ] ]\n"
                   "\taddress : physical address (hex 0x... or decimal)\n"
                   "\ttype    : [b]yte (8-bit), [h]alfword (16-bit), [w]ord (32-bit), [d]word (64-bit)\n"
                   "\tdata    : data to be written\n\n",
                   argv[0]);
        return -RT_EINVAL;
    }

    if (!devmem2_parse_u64(argv[1], &target)) {
        rt_kprintf("Invalid address '%s'.\n", argv[1]);
        return -RT_EINVAL;
    }

#if defined(PHYSICAL_ADDRESS_WIDTH_BITS) && (PHYSICAL_ADDRESS_WIDTH_BITS < 64)
    if (target >= (1ULL << PHYSICAL_ADDRESS_WIDTH_BITS)) {
        rt_kprintf("Physical address 0x%lX exceeds %u-bit width.\n",
                   (unsigned long)target, (unsigned int)PHYSICAL_ADDRESS_WIDTH_BITS);
        return -RT_EINVAL;
    }
#endif

    if (argc >= 3 && !devmem2_parse_type(argv[2], &width, &max_val)) {
        rt_kprintf("Illegal data type '%s' (expected b, h, w, or d).\n", argv[2]);
        return -RT_EINVAL;
    }

    if ((target & (width - 1U)) != 0) {
        rt_kprintf("Address 0x%lX must be %u-byte aligned for type '%c'.\n",
                   (unsigned long)target, width, argc >= 3 ? argv[2][0] : 'w');
        return -RT_EINVAL;
    }

    if (argc == 4) {
        if (!devmem2_parse_u64(argv[3], &writeval)) {
            rt_kprintf("Invalid data '%s'.\n", argv[3]);
            return -RT_EINVAL;
        }
        if (writeval > max_val) {
            rt_kprintf("Data 0x%lX exceeds %u-bit range.\n",
                       (unsigned long)writeval, width * 8U);
            return -RT_EINVAL;
        }
    }

    page_base = (rt_ubase_t)(target & ~(rt_uint64_t)MAP_MASK);
    page_offset = (rt_ubase_t)(target & (rt_uint64_t)MAP_MASK);

    map_base = rt_ioremap_nocache((void *)page_base, MAP_SIZE);
    if (map_base == RT_NULL) {
        rt_kprintf("Failed to map address 0x%lX.\n", (unsigned long)target);
        return -RT_ENOMEM;
    }

    virt_addr = (volatile rt_uint8_t *)map_base + page_offset;
    hex_digits = (int)(width * 2U);

    read_result = devmem2_read(virt_addr, width);
    rt_kprintf("Value at address 0x%lX (%p): 0x%0*lX\n",
               (unsigned long)target, (void *)virt_addr,
               hex_digits, (unsigned long)read_result);

    if (argc == 4) {
        devmem2_write(virt_addr, width, writeval);
        read_result = devmem2_read(virt_addr, width);
        rt_kprintf("Written 0x%0*lX; readback 0x%0*lX\n",
                   hex_digits, (unsigned long)writeval,
                   hex_digits, (unsigned long)read_result);
    }

    rt_iounmap(map_base);
    return RT_EOK;
}

MSH_CMD_EXPORT(devmem2, Read or write physical memory);
#endif
