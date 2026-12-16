/* Host tests of the production control paths. No capture thread runs. */
#include <assert.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint8_t rt_uint8_t;
typedef uint16_t rt_uint16_t;
typedef uint32_t rt_uint32_t, rt_tick_t;
typedef uint64_t rt_uint64_t;
typedef int32_t rt_int32_t;
typedef int rt_bool_t, rt_err_t;
typedef size_t rt_size_t;
typedef void *rt_thread_t;
struct rt_device { int unused; };
struct rt_qspi_device { int unused; };
struct rt_mutex { int unused; };
struct rt_semaphore { int unused; };

#define RT_NULL NULL
#define RT_TRUE 1
#define RT_FALSE 0
#define RT_EOK 0
#define RT_UINT32_MAX UINT32_MAX
#define RT_TICK_PER_SECOND 1000
#define rt_memset memset
#define rt_memcpy memcpy
#define rt_malloc malloc
#define rt_calloc calloc
#define rt_free free
#define rt_thread_create(name, entry, arg, ...) ((void)(entry), (arg))
#define rt_thread_startup(t) ((void)(t))
#define rt_thread_delete(t) ((void)(t))
#define rt_thread_mdelay(ms) ((void)(ms))
#define rt_tick_get() 1u
#define rt_tick_from_millisecond(ms) ((rt_tick_t)(ms))
#define rt_hw_enable_vector() ((void)0)
#define rt_mutex_init(...) ((void)0)
#define rt_mutex_take(...) ((void)0)
#define rt_mutex_release(...) ((void)0)
#define rt_mutex_detach(...) ((void)0)
#define rt_sem_init(...) ((void)0)
#define rt_sem_control(...) ((void)0)
#define rt_sem_release(sem) ((void)(sem))
#define rt_sem_take(sem, timeout) mock_wait(sem)
#define rt_sem_detach(...) ((void)0)
#define kd_pin_attach_irq(pin, edge, fn, arg) ((void)(fn), RT_EOK)
#define kd_pin_detach_irq(...) ((void)0)
#define kd_pin_irq_enable(...) ((void)0)
#define kd_pin_mode(...) ((void)0)
#define kd_pin_write(...) ((void)0)
#define kd_pin_set_dr(...) ((void)0)
#define cpu_ticks_delay_us(us) ((void)(us))
#define LOG_E(...) ((void)0)
#define LOG_W(...) ((void)0)

static int mock_wait(struct rt_semaphore *sem)
{
    (void)sem;
    return RT_EOK;
}

#include "../pdm_array_core.c"

static struct pdm_array pa;
static uint32_t regs[256], pages[PA_PAGE_COUNT][PA_PAGE_SIZE];
static unsigned writes, begin_status;
static int fail_reg;
static unsigned fail_value;
static int lost_reply;

static void fail_write(int reg, unsigned value, int committed)
{
    fail_reg = reg;
    fail_value = value;
    lost_reply = committed;
}

static uint32_t *word(unsigned reg)
{
    if (reg >= PA_REG_WINDOW && reg < PA_REG_WINDOW + PA_PAGE_SIZE)
        return &pages[regs[PA_REG_PAGE_SEL]][reg - PA_REG_WINDOW];
    return &regs[reg];
}

int pdm_array_reg_read(struct pdm_array *device, rt_uint8_t reg, rt_uint32_t *value)
{
    assert(device == &pa);
    assert(reg != PA_REG_AUDIO_CAPS && reg != PA_REG_DIAG_CAPS);
    *value = *word(reg);
    return 0;
}

int pdm_array_reg_write(struct pdm_array *device, rt_uint8_t reg, rt_uint32_t value)
{
    assert(device == &pa);
    writes++;
    int fail = reg == fail_reg && value == fail_value;
    if (fail) {
        fail_reg = -1;
        if (!lost_reply)
            return -ETIMEDOUT;
    }
    if (reg == PA_REG_GAIN_CTRL)
        value = value == PA_GAIN_CTRL_BEGIN ? begin_status : 0;
    if (reg == PA_P1_FLASH_CMD && regs[PA_REG_PAGE_SEL] == PA_PAGE_FLASH)
        value = 0; /* completion */
    *word(reg) = value;
    return fail ? -ETIMEDOUT : 0;
}

rt_uint32_t pdm_array_bus_burst_limit(rt_uint32_t bytes)
{
    return 4096 / bytes;
}

void pdm_array_wake_readers(struct pdm_array *device, int events)
{
    assert(device == &pa && events == POLLHUP);
}

static struct pdm_array_start_ext setup(unsigned mics)
{
    pa = (struct pdm_array){
        .irq_pin = -1, .rate_mask = 1, .buffer_ms = 100,
        .info = {
            .mics = mics, .fifo_depth = 256, .format_mask = 7,
            .audio_caps = PA_AUDIO_MUTE | PA_AUDIO_RX_PHASE | PA_AUDIO_DC | PA_AUDIO_CH_MAP |
                          PA_AUDIO_DELAY | PA_AUDIO_FIR_PROFILE | PA_AUDIO_LIMITER |
                          PA_AUDIO_GAIN | PA_AUDIO_GAIN_SHADOW,
            .diag_caps = PA_DIAG_TEST_MODE | PA_DIAG_REG_PAGE | PA_DIAG_USER_FLASH | PA_DIAG_SPIKES
        }
    };
    memset(regs, 0, sizeof(regs));
    memset(pages, 0, sizeof(pages));
    regs[PA_REG_PAGE_SEL] = PA_PAGE_SPIKES;
    regs[PA_REG_WORD_BYTES] = 2;
    regs[PA_REG_FRAME_BYTES] = 8 + 2 * mics;
    writes = 0;
    fail_reg = -1;
    return (struct pdm_array_start_ext){.params = {.rate = 8000}};
}

static void test_start(void)
{
    struct pdm_array_start_ext s = setup(16);
    s.mute_mask = 1u << 16;
    assert(pdm_array_start(&pa, &s) == -EINVAL);
    s.mute_mask = 0xffff;
    unsigned invalid[] = {0x45, 0x54, 0x9a, 0xa9, 0x155};
    for (unsigned i = 0; i < ARRAY_LEN(invalid); i++) {
        s.rx_phase = invalid[i];
        assert(pdm_array_start(&pa, &s) == -EINVAL);
    }
    s.rx_phase = 0x55;
    s.map_count = 2;
    assert(pdm_array_start(&pa, &s) == -EINVAL); /* duplicate source */
    s.map[0] = 1;
    s.test = (16 << 8) | 5;
    assert(pdm_array_start(&pa, &s) == -EINVAL);
    s.test = (15 << 8) | 5;
    s.delay[16] = 1;
    assert(pdm_array_start(&pa, &s) == -EINVAL);
    s.delay[16] = 0;
    pa.info.diag_caps &= ~PA_DIAG_TEST_MODE;
    assert(pdm_array_start(&pa, &s) == -ENOSYS);
    assert(!writes);
    pa.info.diag_caps |= PA_DIAG_TEST_MODE;
    assert(!pdm_array_start(&pa, &s));
    assert(!pdm_array_stop(&pa));
    s.rx_phase = 0x99;
    assert(!pdm_array_start(&pa, &s));
    assert(!pdm_array_stop(&pa));
}

static void test_flash(void)
{
    setup(16);
    struct pdm_array_flash f = {.op = 1, .index = 1024};
    assert(pdm_array_flash_op(&pa, &f) == -EINVAL);
    f.index = 1023;
    assert(!pdm_array_flash_op(&pa, &f));
    f.op = 3;
    assert(pdm_array_flash_op(&pa, &f) == -EINVAL);
    f.index = 512;
    assert(!pdm_array_flash_op(&pa, &f));
    f.index = 0;
    assert(!pdm_array_flash_op(&pa, &f));
    assert(regs[PA_REG_PAGE_SEL] == PA_PAGE_SPIKES);
    fail_write(PA_REG_PAGE_SEL, PA_PAGE_FLASH, 1);
    assert(pdm_array_flash_op(&pa, &f) == -ETIMEDOUT);
    assert(regs[PA_REG_PAGE_SEL] == PA_PAGE_SPIKES);
}

static void test_live(void)
{
    struct pdm_array_start_ext s = setup(32);
    struct pdm_array_gain gain = {.count = 1, .gain = {1234}};
    struct pdm_array_meters meters = {0};
    assert(!pdm_array_start(&pa, &s));
    regs[PA_REG_PAGE_SEL] = PA_PAGE_DELAY;
    pages[PA_PAGE_SPIKES][31] = 7;
    assert(!pdm_array_get_meters(&pa, &meters));
    assert(meters.spikes[31] == 7 && regs[PA_REG_PAGE_SEL] == PA_PAGE_DELAY);
    assert(pdm_array_set_mute(&pa, 0x10001) == -EINVAL);
    assert(!regs[PA_REG_MUTE_LO] && !regs[PA_REG_MUTE_HI]);
    assert(!pdm_array_set_mute(&pa, 0x10000));
    assert(pdm_array_set_mute(&pa, 0x10000) == -EALREADY);
    begin_status = 0;
    assert(pdm_array_set_gain(&pa, &gain) == -EPROTO);
    begin_status = PA_GAIN_CTRL_STAGING | PA_GAIN_CTRL_BUSY;
    assert(pdm_array_set_gain(&pa, &gain) == -EPROTO);
    assert(!regs[PA_REG_GAIN]);
    begin_status = PA_GAIN_CTRL_STAGING | 0x8000; /* unrelated status bit */
    assert(!pdm_array_set_gain(&pa, &gain));
    assert(regs[PA_REG_GAIN] == 1234);
    assert(!pdm_array_stop(&pa));
}

static void check_restored(void)
{
    assert(!pa.thread && !pa.running && !pa.cleanup_pending && !pa.ring);
    assert(!regs[PA_REG_CONTROL] && !regs[PA_REG_FIR_PROFILE] && !regs[PA_REG_DC_MODE]);
    assert(!regs[PA_REG_MUTE_LO] && !regs[PA_REG_LIMIT_LEVEL]);
    assert(regs[PA_REG_RX_PHASE] == PA_RX_PHASE_DEFAULT);
    assert(regs[PA_REG_SPIKE_THRESHOLD] == PA_SPIKE_THRESHOLD_DEFAULT);
    assert(regs[PA_REG_CH_MAP] == 0 && regs[PA_REG_CH_MAP + 1] == 1);
    assert(!pages[PA_PAGE_DELAY][1] && regs[PA_REG_PAGE_SEL] == PA_PAGE_SPIKES);
}

static void test_recovery(void)
{
    struct pdm_array_start_ext s = setup(16);
    s.map_count = 2;
    s.map[0] = 1;
    s.fir_profile = s.dc_mode = s.spike_set = s.mute_mask = 1;
    s.delay[1] = 63;
    s.limit_level = 32767;
    s.rx_phase = 0x59;
    fail_write(PA_REG_CONTROL, 1, 1);
    assert(pdm_array_start(&pa, &s) == -ETIMEDOUT);
    check_restored();

    assert(!pdm_array_start(&pa, &s));
    assert(regs[PA_REG_FIR_PROFILE] && regs[PA_REG_DC_MODE] && regs[PA_REG_CH_MAP]);
    assert(pages[PA_PAGE_DELAY][1] == 63 && regs[PA_REG_PAGE_SEL] == PA_PAGE_SPIKES);
    fail_write(PA_REG_CONTROL, 0, 1);
    assert(pdm_array_stop(&pa) == -ETIMEDOUT);
    check_restored();

    assert(!pdm_array_start(&pa, &s));
    fail_write(PA_REG_CONTROL, 0, 0);
    assert(pdm_array_stop(&pa) == -ETIMEDOUT);
    assert(pa.cleanup_pending && regs[PA_REG_CONTROL] && regs[PA_REG_MUTE_LO]);
    fail_write(PA_REG_FIR_PROFILE, 0, 0);
    assert(pdm_array_stop(&pa) == -ETIMEDOUT);
    assert(pa.cleanup_pending && pa.fir_changed);
    assert(!pdm_array_stop(&pa));
    check_restored();
}

int main(void)
{
    test_start();
    test_flash();
    test_live();
    test_recovery();
    puts("PASS: START, Flash, live gain/mute, STOP and failed-write recovery");
    return 0;
}
