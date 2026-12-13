/* PDM array core: identification, capture setup, and the capture thread that
 * moves frames from the FPGA FIFO into the read() buffer. pdm_array_core.h
 * describes the FPGA protocol.
 */
#include <errno.h>
#include <dfs_poll.h>

#include "context.h"
#include "drv_gpio.h"
#include "pdm_array_core.h"
#include "tick.h"

#define DBG_TAG "pdm_array"
#define DBG_LVL DBG_WARNING
#include <rtdbg.h>

#define PA_STALL_MS  1000   /* no frames for this long: check that the FPGA still runs */
/* The FPGA takes host_reset_n low for 2 + 255 cycles of 48 MHz, 5.4 us,
 * before it resets, and runs again 6 cycles after the release. Busy-wait:
 * a sleep of a tick can end at once, on the next tick or a pending signal. */
#define PA_RESET_LOW_US     20
#define PA_RESET_RELEASE_US 2
#define ARRAY_LEN(a) (sizeof(a) / sizeof((a)[0]))

/* RATE codes. */
static const rt_uint32_t rate_hz[] = {8000, 16000, 24000, 32000, 48000};

/* PCM_FORMAT value and bytes per sample for each read() format. The FPGA
 * sends 16-bit samples in 2 bytes and 24-bit ones in 3, which the driver
 * widens to 4 for read(). */
static const struct {
    rt_uint8_t code;
    rt_uint8_t word_bytes; /* read() */
    rt_uint8_t wire_bytes; /* frame */
} formats[] = {
    [PDM_ARRAY_FMT_S16] = {PA_FORMAT_16, 2, 2},
    [PDM_ARRAY_FMT_S24] = {PA_FORMAT_24, 4, 3},
    [PDM_ARRAY_FMT_S32] = {PA_FORMAT_24, 4, 3},
};

#define PA_CRC_POLY 0xedb88320u           /* reflected */
#define PA_CRC_QT   0x5a72d812fb808b20ull /* x^96 / P, reflected, its x^64 bit implicit */

static rt_uint32_t crc_table[256];

static void crc_init(void)
{
    for (rt_uint32_t i = 0; i < 256; i++) {
        rt_uint32_t c = i;
        for (int bit = 0; bit < 8; bit++)
            c = c & 1 ? (c >> 1) ^ PA_CRC_POLY : c >> 1;
        crc_table[i] = c;
    }
}

/* Eight bytes, little-endian, from any address: wire frames start at odd
 * offsets in the burst buffer, and the C908 loads misaligned words in
 * hardware (2.5 ns, against 1.9 ns aligned). */
static inline rt_uint64_t load_le64(const rt_uint8_t *p)
{
    rt_uint64_t v;

    __asm__ volatile("ld %0, 0(%1)" : "=r"(v) : "r"(p) : "memory");
    return v;
}

/* IEEE 802.3 CRC-32, as zlib.crc32: reflected polynomial 0xEDB88320,
 * initial value and final XOR 0xFFFFFFFF. Eight bytes at a time with the
 * C908's carry-less multiply (Zbc): XOR the next word into the CRC, then
 * reduce the 64 bits to 32 by Barrett reduction, as Linux's
 * arch/riscv/lib/crc32.c does. The tail goes through the table a byte at a
 * time. On the K230 a 32-mic 24-bit frame takes 138 ns, against 741 ns a
 * byte at a time; the vector unit has no carry-less multiply (Zvbc), and
 * the table method in RVV, one frame per lane, took 293 ns. */
static rt_uint32_t crc32(const rt_uint8_t *p, rt_size_t len)
{
    rt_uint32_t c = 0xffffffffu;

    for (; len >= 8; len -= 8, p += 8) {
        rt_uint64_t s = c ^ load_le64(p), r;

        __asm__(".option push\n"
                ".option arch, +zbc\n"
                "clmul  %0, %1, %2\n" /* the quotient, s * QT ... */
                "slli   %0, %0, 1\n"
                "xor    %0, %0, %1\n" /* ... + s for QT's implicit bit */
                "clmulr %0, %0, %3\n" /* times P: the CRC is the top half */
                "srli   %0, %0, 32\n"
                ".option pop\n"
                : "=&r"(r)
                : "r"(s), "r"(PA_CRC_QT), "r"((rt_uint64_t)PA_CRC_POLY << 32));
        c = (rt_uint32_t)r;
    }
    while (len--)
        c = crc_table[(c ^ *p++) & 0xff] ^ (c >> 8);
    return ~c;
}

/* Wire frames start at odd offsets in the burst buffer: read bytewise. */
static rt_uint32_t get_le32(const rt_uint8_t *p)
{
    return p[0] | (rt_uint32_t)p[1] << 8 | (rt_uint32_t)p[2] << 16 | (rt_uint32_t)p[3] << 24;
}

static rt_uint32_t safe_hz(struct pdm_array *pa)
{
    return pa->max_hz < PA_SAFE_HZ ? pa->max_hz : PA_SAFE_HZ;
}

/* Reset LINK_CONFIG settings: commands on IO0, four dummy cycles. */
static void link_default(struct pdm_array *pa)
{
    pa->link_config = 0;
    pa->cmd_lines = 1;
    pa->reg_dummy = PA_DUMMY_CYCLES;
}

/* Clear LINK_CONFIG at the safe SCK without knowing what the FPGA holds:
 * without a reset pin it keeps the last session's settings, even across a
 * K230 reboot, and those may come from a kernel built with or without
 * RT_PDM_ARRAY_QUAD_COMMAND. A quad-line write reaches an FPGA in QUAD_CMD
 * mode; one in single-line mode sees no valid opcode in it. Then a
 * single-line write reaches the rest. */
static int link_reset(struct pdm_array *pa)
{
    int ret = pdm_array_bus_speed(pa, safe_hz(pa));

    link_default(pa);
    if (ret)
        return ret;
    pdm_array_reg_write_blind(pa, PA_REG_LINK_CONFIG, 0, 4);
    pdm_array_reg_write_blind(pa, PA_REG_LINK_CONFIG, 0, 1);
    return 0;
}

/* Dummy cycles for register commands: 4 + REG_DUMMY. The FPGA answers a
 * register command in its 48 MHz domain and needs 2 + REG_DUMMY SCK periods
 * to cover 100 ns, so REG_DUMMY = ceil(SCK / 10 MHz) - 2 at least; too few
 * gives PA_RES_TIMEOUT. One more cycle of margin: 5 at 20 MHz, 6 at 25 MHz,
 * 7 at 33.3 MHz, 8 at 50 MHz. */
static rt_uint32_t reg_dummy_cycles(rt_uint32_t hz)
{
    rt_uint32_t tens = (hz + 9999999u) / 10000000u;
    rt_uint32_t extra = (tens > 2 ? tens - 2 : 0) + 1;

    return PA_DUMMY_CYCLES + (extra > 15 ? 15 : extra);
}

/* Launch reply nibbles on rising edges, so the host samples each a full SCK
 * period after it changes rather than half of one, and give register
 * commands the dummy cycles the SCK needs. Then run at the board's SCK. */
static int link_setup(struct pdm_array *pa)
{
    rt_uint32_t hz = pdm_array_bus_sck(pa, pa->max_hz), link, dummy;
    int ret;

    dummy = reg_dummy_cycles(hz);
    link = PA_LINK_LAUNCH_RISE | PA_LINK_REG_DUMMY(dummy - PA_DUMMY_CYCLES);
#ifdef RT_PDM_ARRAY_QUAD_COMMAND
    link |= PA_LINK_QUAD_CMD;
#endif
    /* The write's own reply still uses the old settings. */
    if ((ret = pdm_array_reg_write(pa, PA_REG_LINK_CONFIG, link)))
        return ret;
    pa->link_config = link;
    pa->cmd_lines = link & PA_LINK_QUAD_CMD ? 4 : 1;
    pa->reg_dummy = dummy;
    return pdm_array_bus_speed(pa, hz);
}

int pdm_array_identify(struct pdm_array *pa)
{
    struct pdm_array_info *info = &pa->info;
    rt_uint32_t id, version, mics, depth, rates;
    int ret;

    /* Start each session from a reset FPGA. */
    if (pa->reset_pin >= 0) {
        kd_pin_write(pa->reset_pin, GPIO_PV_LOW);
        cpu_ticks_delay_us(PA_RESET_LOW_US);
        kd_pin_write(pa->reset_pin, GPIO_PV_HIGH);
        cpu_ticks_delay_us(PA_RESET_RELEASE_US);
    }

    if ((ret = link_reset(pa)) || (ret = pdm_array_reg_read(pa, PA_REG_DEVICE_ID, &id)) ||
        (ret = pdm_array_reg_read(pa, PA_REG_MAP_VERSION, &version)))
        return ret;
    if (id != PA_DEVICE_ID || version != PA_MAP_VERSION) {
        LOG_E("unsupported FPGA: DEVICE_ID 0x%04x, MAP_VERSION %u; this driver needs 0x%04x, %u", id, version,
              PA_DEVICE_ID, PA_MAP_VERSION);
        return -ENODEV;
    }
    if ((ret = link_setup(pa)))
        goto fail;
    /* At the link's full speed, which checks it. */
    if ((ret = pdm_array_reg_read(pa, PA_REG_MIC_COUNT, &mics)) ||
        (ret = pdm_array_reg_read(pa, PA_REG_FIFO_DEPTH, &depth)) ||
        (ret = pdm_array_reg_read(pa, PA_REG_RATE_MASK, &rates)))
        goto fail;
    if ((mics != 16 && mics != 32) || !depth) {
        LOG_E("unexpected geometry: %u mics, FIFO %u frames", mics, depth);
        ret = -EPROTO;
        goto fail;
    }
    /* Stop and flush whatever an earlier session left running. */
    if ((ret = pdm_array_reg_write(pa, PA_REG_CONTROL, 0)))
        goto fail;
    /* Every mic starts at 0 dB. The reset pulse did that; without a reset
     * pin, an earlier session that ended uncleanly may have left gains. */
    for (rt_uint32_t mic = 0; mic < ARRAY_LEN(pa->gain); mic++)
        pa->gain[mic] = PDM_ARRAY_GAIN_UNITY;
    pa->gain_changed = 0;
    for (rt_uint32_t mic = 0; pa->reset_pin < 0 && mic < mics; mic++)
        if ((ret = pdm_array_reg_write(pa, PA_REG_GAIN + mic, PDM_ARRAY_GAIN_UNITY)))
            goto fail;

    info->mics = mics;
    info->fifo_depth = depth;
    info->rate_count = 0;
    rt_memset(info->rates, 0, sizeof(info->rates));
    for (rt_uint32_t code = 0; code < ARRAY_LEN(rate_hz); code++)
        if (rates & (1u << code))
            info->rates[info->rate_count++] = rate_hz[code];
    pa->rate_mask = rates;
    return 0;

fail:
    if (pa->link_config)
        link_reset(pa);
    return ret;
}

void pdm_array_close(struct pdm_array *pa)
{
    pdm_array_stop(pa);
    /* Gains back to 0 dB too, before the link settings change. */
    for (rt_uint32_t mic = 0; pa->gain_changed; mic++) {
        if (pa->gain_changed & (1u << mic)) {
            pdm_array_reg_write(pa, PA_REG_GAIN + mic, PDM_ARRAY_GAIN_UNITY);
            pa->gain[mic] = PDM_ARRAY_GAIN_UNITY;
            pa->gain_changed &= ~(1u << mic);
        }
    }
    if (pa->link_config) {
        /* Leave the FPGA as a reset would, for the next session or a host
         * without a reset pin. */
        pdm_array_reg_write(pa, PA_REG_LINK_CONFIG, 0);
        link_default(pa);
        pdm_array_bus_speed(pa, safe_hz(pa));
    }
}

int pdm_array_set_gain(struct pdm_array *pa, const struct pdm_array_gain *g)
{
    rt_uint32_t mics = pa->info.mics;
    int ret;

    if (pa->thread)
        return -EBUSY;
    if (g->first >= mics || !g->count || g->count > mics - g->first)
        return -EINVAL;
    /* Write every value, even one the FPGA should already hold: it may have
     * been reconfigured since. */
    for (rt_uint32_t i = 0; i < g->count; i++) {
        rt_uint32_t mic = g->first + i;

        /* Record it first: a timed-out write may still have committed, and
         * close() must then put it back. */
        pa->gain_changed |= 1u << mic;
        if ((ret = pdm_array_reg_write(pa, PA_REG_GAIN + mic, g->gain[i])))
            return ret;
        pa->gain[mic] = g->gain[i];
        if (g->gain[i] == PDM_ARRAY_GAIN_UNITY)
            pa->gain_changed &= ~(1u << mic);
    }
    return 0;
}

int pdm_array_get_gain(struct pdm_array *pa, struct pdm_array_gain *g)
{
    rt_uint32_t mics = pa->info.mics, value;
    int ret;

    if (g->first >= mics || !g->count || g->count > mics - g->first)
        return -EINVAL;
    for (rt_uint32_t i = 0; i < g->count; i++) {
        /* The registers, not what was written: they also show a reset or a
         * reconfiguration. Reads are allowed while capturing; the bus lock
         * puts them between the capture thread's bursts. */
        if ((ret = pdm_array_reg_read(pa, PA_REG_GAIN + g->first + i, &value)))
            return ret;
        g->gain[i] = (rt_uint16_t)value;
    }
    return 0;
}

rt_size_t pdm_array_queued(struct pdm_array *pa)
{
    return __atomic_load_n(&pa->head, __ATOMIC_ACQUIRE) - __atomic_load_n(&pa->tail, __ATOMIC_ACQUIRE);
}

int pdm_array_dequeue(struct pdm_array *pa, void *buf, rt_size_t frames, rt_uint32_t *first_index,
                      pdm_array_copy_t copy)
{
    rt_size_t tail = pa->tail;
    rt_size_t queued = __atomic_load_n(&pa->head, __ATOMIC_ACQUIRE) - tail;
    rt_size_t n = frames < queued ? frames : queued;
    rt_size_t first = tail % pa->ring_frames;
    rt_size_t chunk = pa->ring_frames - first;
    rt_uint32_t index = pa->ring_index[first];

    if (!n)
        return 0;
    /* Stop at a gap, so the reader can tell where frames were lost. */
    for (rt_size_t k = 1; k < n; k++) {
        if (pa->ring_index[(tail + k) % pa->ring_frames] != index + k) {
            n = k;
            break;
        }
    }
    if (chunk > n)
        chunk = n;
    if (copy(buf, pa->ring + first * pa->frame_bytes, chunk * pa->frame_bytes) ||
        (n > chunk && copy((rt_uint8_t *)buf + chunk * pa->frame_bytes, pa->ring, (n - chunk) * pa->frame_bytes)))
        return -EFAULT;
    *first_index = index;
    __atomic_store_n(&pa->tail, tail + n, __ATOMIC_RELEASE);
    return (int)n;
}

/* One frame's samples in read() layout: 16-bit ones as they are, 24-bit
 * ones widened from 3 bytes to 4 by the vector unit (capture_thread turns
 * it on). A segment load puts the samples' first, second and third bytes
 * in three register groups; a segment store interleaves four groups: a
 * zero byte and the three for S32, the three and their sign for S24. On
 * the K230, 32 samples take 43 ns, against 174 ns a byte at a time. */
static void copy_samples(struct pdm_array *pa, rt_uint8_t *dst, const rt_uint8_t *src)
{
    rt_size_t n, vl;

    if (pa->wire_word == pa->word_bytes) {
        rt_memcpy(dst, src, pa->frame_bytes);
        return;
    }
    for (n = pa->channels; n; n -= vl, src += 3 * vl, dst += 4 * vl) {
        if (pa->format == PDM_ARRAY_FMT_S32)
            __asm__ volatile("vsetvli %0, %1, e8, m2, ta, ma\n"
                             "vlseg3e8.v v10, (%2)\n"
                             "vmv.v.i v8, 0\n"
                             "vsseg4e8.v v8, (%3)\n"
                             : "=&r"(vl)
                             : "r"(n), "r"(src), "r"(dst)
                             : "v8", "v9", "v10", "v11", "v12", "v13", "v14", "v15", "memory");
        else
            __asm__ volatile("vsetvli %0, %1, e8, m2, ta, ma\n"
                             "vlseg3e8.v v8, (%2)\n"
                             "vsra.vi v14, v12, 7\n"
                             "vsseg4e8.v v8, (%3)\n"
                             : "=&r"(vl)
                             : "r"(n), "r"(src), "r"(dst)
                             : "v8", "v9", "v10", "v11", "v12", "v13", "v14", "v15", "memory");
    }
}

static rt_bool_t enqueue(struct pdm_array *pa, const rt_uint8_t *samples, rt_uint32_t index)
{
    rt_size_t head = pa->head;

    if (head - __atomic_load_n(&pa->tail, __ATOMIC_ACQUIRE) >= pa->ring_frames) {
        pa->stats.buffer_dropped++;
        return RT_FALSE;
    }
    pa->ring_index[head % pa->ring_frames] = index;
    copy_samples(pa, pa->ring + (head % pa->ring_frames) * pa->frame_bytes, samples);
    __atomic_store_n(&pa->head, head + 1, __ATOMIC_RELEASE);
    pa->stats.frames++;
    return RT_TRUE;
}

/* Sync byte and CRC of one wire frame. */
static rt_bool_t frame_ok(struct pdm_array *pa, const rt_uint8_t *wire)
{
    rt_size_t payload = pa->wire_bytes - PA_FRAME_CRC;

    return wire[0] == PA_SYNC && crc32(wire, payload) == get_le32(wire + payload);
}

/* Full frame index. Frames carry its low 24 bits: take the nearest value to
 * the one expected, which is right unless 8 million frames went missing. */
static rt_uint32_t frame_index(struct pdm_array *pa, const rt_uint8_t *wire)
{
    rt_uint32_t low = wire[1] | (rt_uint32_t)wire[2] << 8 | (rt_uint32_t)wire[3] << 16;

    return pa->next_index + (rt_uint32_t)((rt_int32_t)((low - pa->next_index) << 8) >> 8);
}

/* Check and queue a burst of wire frames. Returns frames queued. */
static rt_size_t unpack(struct pdm_array *pa, const rt_uint8_t *wire, rt_uint32_t frames)
{
    rt_size_t queued = 0;

    for (rt_uint32_t i = 0; i < frames; i++, wire += pa->wire_bytes) {
        rt_uint32_t index, missing;

        if (!frame_ok(pa, wire)) {
            pa->stats.bad_frames++;
            pa->bad_run++;
            continue;
        }
        /* The index counts every filter output, including frames the FPGA
         * dropped on overrun; frames we discarded are already counted. */
        index = frame_index(pa, wire);
        missing = index - pa->next_index;
        if (missing >= 0x80000000u)
            LOG_W("frame index went back from %u to %u", pa->next_index, index);
        else if (missing > pa->bad_run)
            pa->stats.fpga_dropped += missing - pa->bad_run;
        pa->bad_run = 0;
        pa->next_index = index + 1;
        queued += enqueue(pa, wire + PA_FRAME_HEADER, index);
    }
    return queued;
}

/* Empty the FPGA FIFO. Each burst reply carries the FIFO level before the
 * burst, so there are no FIFO_LEVEL reads. After a FIFO_IRQ pulse the FIFO
 * holds at least the watermark, so take that many; each reply then tells
 * how many more are queued. FIFO_IRQ pulses when the level reaches the
 * watermark, then not again until it has fallen below the re-arm point, so
 * go on until a reply shows a level below that: if frames arriving during a
 * drain kept the level higher, no pulse would come. Then take the frames
 * that reply counted, and stop: later arrivals wait for the next pulse, as
 * chasing them would keep this thread busy. When nothing is known to be
 * queued, a one-frame burst probes. A burst asking for more frames than the
 * FIFO holds is rejected whole and only reports the level, which also
 * covers a pulse that an earlier drain emptied. Without FIFO_IRQ the re-arm
 * point is infinite: probe, then take what the probe counted.
 *
 * Replies only show the level before each burst. With a re-arm point that
 * low (watermark 1 or 2) and frames arriving about once per burst, no reply
 * may ever show it, although the FPGA re-arms each time a burst empties the
 * FIFO. So stop after a FIFO's worth of frames, with *rearmed false: the
 * pulse the FPGA raised meanwhile, if it re-armed, or a short wait starts
 * the next drain. */
static int drain(struct pdm_array *pa, rt_bool_t pulsed, rt_bool_t *rearmed)
{
    rt_uint32_t ask = pulsed && pa->watermark ? pa->watermark : 1;
    rt_uint32_t left = 0; /* frames still to take once re-armed */
    rt_uint32_t taken = 0;

    *rearmed = RT_FALSE;

    while (pa->running) {
        rt_uint32_t level, got;
        int ret;

        if (ask > pa->burst_frames)
            ask = pa->burst_frames;
        ret = pdm_array_burst_read(pa, ask, pa->burst, &level);
        if (ret && ret != -EAGAIN)
            return ret;
        got = ret ? 0 : ask;
        /* Frames leave the FIFO only through bursts, so the levels must add
         * up; anything else is a corrupted reply. */
        if (level > pa->info.fifo_depth || (got && level < ask) || (!got && (level >= ask || *rearmed))) {
            LOG_E("FIFO level %u for a burst of %u (result 0x%02x): corrupted reply", level, ask, pa->burst[0]);
            return -EPROTO;
        }
        if (level > pa->stats.max_fifo_level)
            pa->stats.max_fifo_level = level;
        if (got) {
            if (unpack(pa, pa->burst + PA_BURST_REPLY, got))
                pdm_array_wake_readers(pa, POLLIN);
            pa->last_frame = rt_tick_get();
            taken += got;
        }
        if (*rearmed) {
            left -= got;
        } else if (level < pa->rearm_level) {
            *rearmed = RT_TRUE;
            left = level - got;
        } else if (taken >= pa->info.fifo_depth) {
            break;
        } else {
            ask = level - got ? level - got : 1;
            continue;
        }
        if (!left)
            break;
        ask = left;
    }
    return 0;
}

/* An FPGA that was reset or reconfigured stops producing frames but still
 * answers; notice that instead of leaving readers waiting forever. */
static int check_running(struct pdm_array *pa)
{
    rt_uint32_t flags;
    int ret;

    if ((rt_tick_t)(rt_tick_get() - pa->last_frame) < rt_tick_from_millisecond(PA_STALL_MS))
        return 0;
    pa->last_frame = rt_tick_get();
    if ((ret = pdm_array_reg_read(pa, PA_REG_FLAGS, &flags)))
        return ret;
    if (!(flags & PA_FLAGS_RUN)) {
        LOG_E("the FPGA stopped capturing (reset or reconfigured)");
        return -EIO;
    }
    return 0;
}

static void capture_thread(void *arg)
{
    struct pdm_array *pa = arg;
    rt_bool_t rearmed = RT_TRUE;
    int ret = 0;

    /* copy_samples() uses the vector unit. With it on, this thread's
     * context switches save the vector registers, and drv_spi copies the
     * bursts it receives with rvv_memcpy() instead of rt_memcpy(). */
    rt_hw_enable_vector();

    while (pa->running) {
        /* A drain that stopped before it saw the FIFO_IRQ re-arm level may
         * get no pulse: look again within a tick. */
        rt_bool_t pulsed = rt_sem_take(&pa->wake, rearmed ? pa->wait_ticks : 1) == RT_EOK;

        if (!pa->running)
            break;
        if ((ret = drain(pa, pulsed, &rearmed)) || (ret = check_running(pa)))
            break;
    }
    if (ret) {
        pa->error = ret;
        pa->running = 0;
        pdm_array_wake_readers(pa, POLLERR);
    }
    rt_sem_release(&pa->exited);
}

static void free_buffers(struct pdm_array *pa)
{
    rt_free(pa->ring);
    rt_free(pa->ring_index);
    rt_free(pa->burst);
    pa->ring = RT_NULL;
    pa->ring_index = RT_NULL;
    pa->burst = RT_NULL;
    pa->ring_frames = 0;
    pa->head = 0;
    pa->tail = 0;
}

int pdm_array_start(struct pdm_array *pa, struct pdm_array_params *params)
{
    const struct pdm_array_info *info = &pa->info;
    rt_uint32_t all = info->mics == 32 ? 0xffffffffu : 0xffffu;
    rt_uint32_t code, mask, word, wire_word, depth = info->fifo_depth;
    rt_uint32_t watermark, margin, wait_frames, wire_bytes, frame_bytes, channels;
    rt_uint64_t wait, fill;
    rt_size_t ring_frames;
    rt_uint8_t *ring, *burst;
    rt_uint32_t *ring_index;
    rt_thread_t thread;
    int ret;

    if (pa->thread)
        return -EBUSY;
    for (code = 0; code < ARRAY_LEN(rate_hz) && rate_hz[code] != params->rate; code++)
        ;
    if (code == ARRAY_LEN(rate_hz) || !(pa->rate_mask & (1u << code)) ||
        params->format >= ARRAY_LEN(formats) || (params->channel_mask & ~all) || params->watermark > depth)
        return -EINVAL;
    mask = params->channel_mask ? params->channel_mask : all;
    channels = (rt_uint32_t)__builtin_popcount(mask);
    word = formats[params->format].word_bytes;
    wire_word = formats[params->format].wire_bytes;
    wire_bytes = PA_FRAME_HEADER + wire_word * channels + PA_FRAME_CRC;

    /* With FIFO_IRQ, the FPGA pulses at the watermark. The default is
     * half the FIFO, lowered where that leaves less than two ticks'
     * worth of frames above it (GW1N-4D's 128 frames at 48 kHz: 32, not
     * 64), so the thread has at least two ticks to drain after the
     * pulse. A FIFO that holds no more than two ticks keeps half. In
     * case an edge is missed, the thread also wakes halfway between the
     * watermark and a full FIFO: late enough not to beat the pulse,
     * early enough to drain before the FIFO overflows. The wait is
     * rounded up to whole ticks, and a sleep of n ticks lasts n - 1 to
     * n, so it ends between the watermark's fill time and the full
     * FIFO's unless the watermark is within two ticks' worth of frames
     * of the depth (96 frames at 48 kHz). Such a wait is cut to the
     * whole ticks an empty FIFO takes to fill: it may then beat the
     * pulse, but from a drained FIFO it does not let the FIFO overflow.
     * Without FIFO_IRQ, poll four times per fill, rounding down. */
    if (pa->irq_pin < 0)
        watermark = 0;
    else if (params->watermark)
        watermark = params->watermark;
    else {
        margin = (rt_uint32_t)(2ull * params->rate / RT_TICK_PER_SECOND);
        watermark = depth / 2 ? depth / 2 : 1;
        if (depth - watermark < margin && depth > margin)
            watermark = depth - margin;
    }
    pa->rearm_level = watermark ? (watermark + 1) / 2 : RT_UINT32_MAX;
    wait_frames = watermark ? (watermark + depth) / 2 : depth / 4;
    wait = (rt_uint64_t)wait_frames * RT_TICK_PER_SECOND;
    wait = watermark ? (wait + params->rate - 1) / params->rate : wait / params->rate;
    fill = (rt_uint64_t)depth * RT_TICK_PER_SECOND / params->rate;
    if (wait > fill)
        wait = fill;
    pa->wait_ticks = wait ? (rt_tick_t)wait : 1;

    /* Configure while stopped. */
    if ((ret = pdm_array_reg_write(pa, PA_REG_CONTROL, 0)) ||
        (ret = pdm_array_reg_write(pa, PA_REG_RATE, code)) ||
        (ret = pdm_array_reg_write(pa, PA_REG_PCM_FORMAT, formats[params->format].code)) ||
        (ret = pdm_array_reg_write(pa, PA_REG_MIC_ENABLE_LO, mask & 0xffff)) ||
        (info->mics == 32 && (ret = pdm_array_reg_write(pa, PA_REG_MIC_ENABLE_HI, mask >> 16))) ||
        (ret = pdm_array_reg_write(pa, PA_REG_IRQ_WATERMARK, watermark)) ||
        (ret = pdm_array_reg_read(pa, PA_REG_FRAME_BYTES, &frame_bytes)))
        return ret;
    if (frame_bytes != wire_bytes) {
        LOG_E("FPGA frame is %u bytes, expected %u", frame_bytes, wire_bytes);
        return -EPROTO;
    }

    pa->word_bytes = word;
    pa->wire_word = wire_word;
    pa->wire_bytes = wire_bytes;
    pa->format = params->format;
    pa->watermark = watermark;
    pa->channels = channels;
    pa->frame_bytes = channels * word;
    /* One burst takes all the frames a reply counted. */
    pa->burst_frames = pdm_array_bus_burst_limit(wire_bytes);
    if (pa->burst_frames > depth)
        pa->burst_frames = depth;

    ring_frames = (rt_size_t)params->rate * pa->buffer_ms / 1000;
    if (ring_frames < 2 * pa->burst_frames)
        ring_frames = 2 * pa->burst_frames;
    burst = rt_malloc(PA_BURST_REPLY + pa->burst_frames * wire_bytes);
    ring = rt_malloc(ring_frames * pa->frame_bytes);
    ring_index = rt_malloc(ring_frames * sizeof(*ring_index));
    thread = rt_thread_create("pdm_array", capture_thread, pa, RT_PDM_ARRAY_THREAD_STACK_SIZE,
                              RT_PDM_ARRAY_THREAD_PRIORITY, 10);
    if (!burst || !ring || !ring_index || !thread) {
        rt_free(burst);
        rt_free(ring);
        rt_free(ring_index);
        if (thread)
            rt_thread_delete(thread);
        return -ENOMEM;
    }

    /* No reader takes frames while stopped, but take its lock so the
     * buffer is published whole. */
    rt_mutex_take(&pa->read_lock, RT_WAITING_FOREVER);
    pa->burst = burst;
    pa->ring = ring;
    pa->ring_index = ring_index;
    pa->ring_frames = ring_frames;
    pa->head = 0;
    pa->tail = 0;
    rt_memset(&pa->stats, 0, sizeof(pa->stats));
    pa->next_index = 0;
    pa->bad_run = 0;
    pa->error = 0;
    pa->running = 1;
    rt_sem_control(&pa->wake, RT_IPC_CMD_RESET, 0);
    rt_sem_control(&pa->data, RT_IPC_CMD_RESET, 0);
    rt_sem_control(&pa->exited, RT_IPC_CMD_RESET, 0);
    rt_mutex_release(&pa->read_lock);

    if ((ret = pdm_array_reg_write(pa, PA_REG_CONTROL, PA_CONTROL_RUN))) {
        /* A timed-out write may still have committed. */
        pdm_array_reg_write(pa, PA_REG_CONTROL, 0);
        pa->running = 0;
        rt_thread_delete(thread);
        /* A reader that came in since running was set waits for frames
         * with read_lock held: wake it, as STOP does, before taking it. */
        pdm_array_wake_readers(pa, POLLHUP);
        rt_mutex_take(&pa->read_lock, RT_WAITING_FOREVER);
        free_buffers(pa);
        rt_mutex_release(&pa->read_lock);
        return ret;
    }
    /* The first frame follows a 100 ms filter warmup. */
    pa->last_frame = rt_tick_get();
    pa->thread = thread;
    if (pa->irq_pin >= 0)
        kd_pin_irq_enable(pa->irq_pin, RT_TRUE);
    rt_thread_startup(thread);

    params->channel_mask = mask;
    params->channels = pa->channels;
    params->frame_bytes = pa->frame_bytes;
    params->watermark = watermark;
    return 0;
}

int pdm_array_stop(struct pdm_array *pa)
{
    int ret;

    if (!pa->thread)
        return 0;
    pa->running = 0;
    if (pa->irq_pin >= 0)
        kd_pin_irq_enable(pa->irq_pin, RT_FALSE);
    rt_sem_release(&pa->wake);
    rt_sem_take(&pa->exited, RT_WAITING_FOREVER);
    pa->thread = RT_NULL;
    ret = pdm_array_reg_write(pa, PA_REG_CONTROL, 0);

    /* Wake a blocked reader, and wait for it to leave before freeing. */
    pdm_array_wake_readers(pa, POLLHUP);
    rt_mutex_take(&pa->read_lock, RT_WAITING_FOREVER);
    free_buffers(pa);
    rt_mutex_release(&pa->read_lock);
    return ret;
}

static void fifo_irq(void *arg)
{
    struct pdm_array *pa = arg;

    rt_sem_release(&pa->wake);
}

struct pdm_array *pdm_array_attach(const struct pdm_array_config *config)
{
    struct pdm_array *pa;

    if (!config || !config->bus || !config->spi_device || !config->name || config->cs_pin < 0 ||
        config->cs_pin > 63 || config->irq_pin < -1 || config->irq_pin > 63 || config->irq_pin == config->cs_pin ||
        config->reset_pin < -1 || config->reset_pin > 63 || config->reset_pin == config->cs_pin ||
        (config->reset_pin >= 0 && config->reset_pin == config->irq_pin) ||
        config->max_hz < 1000000 || config->max_hz > PA_MAX_HZ || !config->buffer_ms) {
        LOG_E("invalid configuration");
        return RT_NULL;
    }
    if (!crc_table[1])
        crc_init();

    pa = rt_calloc(1, sizeof(*pa));
    if (!pa)
        return RT_NULL;
    pa->cs_pin = config->cs_pin;
    pa->irq_pin = config->irq_pin;
    pa->reset_pin = config->reset_pin;
    pa->buffer_ms = config->buffer_ms;
    pa->max_hz = config->max_hz;
    link_default(pa);
    rt_mutex_init(&pa->lock, "pdm_lock", RT_IPC_FLAG_PRIO);
    rt_mutex_init(&pa->read_lock, "pdm_read", RT_IPC_FLAG_PRIO);
    rt_sem_init(&pa->wake, "pdm_wake", 0, RT_IPC_FLAG_FIFO);
    rt_sem_init(&pa->data, "pdm_data", 0, RT_IPC_FLAG_FIFO);
    rt_sem_init(&pa->exited, "pdm_exit", 0, RT_IPC_FLAG_FIFO);

    if (pdm_array_bus_attach(pa, config) != RT_EOK)
        goto fail;
    if (pa->reset_pin >= 0) {
        /* High (released) from the moment it becomes an output, so the FPGA
         * runs until a session opens the device. kd_pin_write() refuses an
         * input pin, so set the output register directly. */
        kd_pin_set_dr(pa->reset_pin, GPIO_PV_HIGH);
        kd_pin_mode(pa->reset_pin, GPIO_DM_OUTPUT);
    }
    if (pa->irq_pin >= 0) {
        kd_pin_mode(pa->irq_pin, GPIO_DM_INPUT_PULLDOWN);
        if (kd_pin_attach_irq(pa->irq_pin, GPIO_PE_RISING, fifo_irq, pa) != RT_EOK) {
            LOG_E("cannot attach the FIFO_IRQ handler to GPIO%d", pa->irq_pin);
            goto fail;
        }
        pa->irq_attached = RT_TRUE;
    }
    if (pdm_array_dev_register(pa, config->name) != RT_EOK)
        goto fail;
    return pa;

fail:
    pdm_array_detach(pa);
    return RT_NULL;
}

void pdm_array_detach(struct pdm_array *pa)
{
    if (!pa)
        return;
    pdm_array_dev_unregister(pa);
    if (pa->irq_attached) {
        kd_pin_irq_enable(pa->irq_pin, RT_FALSE);
        kd_pin_detach_irq(pa->irq_pin);
    }
    pdm_array_bus_detach(pa);
    rt_sem_detach(&pa->exited);
    rt_sem_detach(&pa->data);
    rt_sem_detach(&pa->wake);
    rt_mutex_detach(&pa->read_lock);
    rt_mutex_detach(&pa->lock);
    rt_free(pa);
}
