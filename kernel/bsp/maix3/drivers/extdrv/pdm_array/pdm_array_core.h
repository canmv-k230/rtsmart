/* Private to the PDM array driver: the FPGA protocol, device state and the
 * interfaces between the bus binding, the core and the character device.
 *
 * The FPGA (DEVICE_ID 0x00D1, MAP_VERSION 2) is a QSPI slave in SPI mode 0.
 * A command is CS# low, an opcode and its big-endian argument on IO0 (on
 * IO0-IO3 with LINK_CONFIG.QUAD_CMD), dummy cycles, then the FPGA's reply on
 * IO0-IO3, high nibble first:
 *
 *   0x20 register read   addr             4 + REG_DUMMY  result, value[15:8], value[7:0]
 *   0x21 register write  addr, value      4 + REG_DUMMY  result
 *   0x6B burst read      frame count N    4              result, LEVEL[15:8], LEVEL[7:0], N frames
 *
 * A write commits once its argument is in, whatever happens after. LEVEL is
 * the number of frames queued when the burst was admitted; the FPGA accepts
 * a burst when 1 <= N <= LEVEL and otherwise answers PA_RES_REJECTED with
 * the level and no frames. Each frame leaves the FIFO as its last CRC nibble
 * goes out, so a frame that was sent cannot be read again; a burst cut short
 * by CS# leaves the unfinished frame at the head of the FIFO.
 *
 * A frame is the sync byte 0xA5, the low 24 bits of the frame index, one
 * sample per enabled mic in ascending mic order (2 bytes for 16-bit, 3 for
 * 24-bit), and the CRC-32 of all that as zlib.crc32 computes it. Every value
 * is little-endian. The index counts every frame the filters produced since
 * START, including frames the FPGA dropped because its FIFO was full.
 *
 * FIFO_IRQ is a 1 us pulse that starts while CS# is high, when the FIFO level
 * reaches IRQ_WATERMARK. It re-arms once the level falls below
 * ceil(IRQ_WATERMARK / 2).
 */
#ifndef PDM_ARRAY_CORE_H
#define PDM_ARRAY_CORE_H

#include <rtthread.h>
#include <rtdevice.h>
#include <drivers/spi.h>

#include "pdm_array.h"
#include "pdm_array_ioctl.h"

/* Registers. Values are 16 bits. The ones marked "stopped" accept writes
 * only while CONTROL.RUN is 0 (else PA_RES_RUNNING). */
enum {
    PA_REG_DEVICE_ID     = 0x00, /* 0x00D1 */
    PA_REG_MAP_VERSION   = 0x01, /* PA_MAP_VERSION */
    PA_REG_MIC_COUNT     = 0x02, /* 16 or 32 */
    PA_REG_FIFO_DEPTH    = 0x03, /* FIFO capacity in frames */
    PA_REG_RATE_MASK     = 0x04, /* bit n: RATE code n is supported */
    PA_REG_FRAME_BYTES   = 0x07, /* 8 + bytes per sample * enabled mics */
    PA_REG_CONTROL       = 0x10, /* RUN: 1 starts, 0 stops and flushes the FIFO */
    PA_REG_RATE          = 0x11, /* stopped: 0-4 = 8, 16, 24, 32, 48 kHz */
    PA_REG_PCM_FORMAT    = 0x12, /* stopped: PA_FORMAT_16 or PA_FORMAT_24 */
    PA_REG_MIC_ENABLE_LO = 0x13, /* stopped: mics 0-15 */
    PA_REG_MIC_ENABLE_HI = 0x14, /* stopped: mics 16-31 */
    PA_REG_IRQ_WATERMARK = 0x15, /* stopped: 0 = no FIFO_IRQ, 1..FIFO_DEPTH */
    PA_REG_LINK_CONFIG   = 0x16, /* PA_LINK_*; applies from the next command */
    PA_REG_FLAGS         = 0x20, /* PA_FLAGS_* */
    PA_REG_FIFO_LEVEL    = 0x21,
    PA_REG_GAIN          = 0x40, /* stopped: GAIN_n at 0x40 + n, unsigned Q4.12 */
};

/* Result bytes. */
enum {
    PA_RES_OK          = 0x00,
    PA_RES_REJECTED    = 0xe1, /* 0x6B asked for no frame or more than LEVEL */
    PA_RES_BAD_ADDRESS = 0xe2,
    PA_RES_BAD_ACCESS  = 0xe3, /* write to a read-only register */
    PA_RES_BAD_VALUE   = 0xe4, /* also START with no mic enabled */
    PA_RES_RUNNING     = 0xe5,
    PA_RES_TIMEOUT     = 0xe6, /* register reply missed its dummy cycles; a write may have committed */
};

#define PA_DEVICE_ID     0x00d1
#define PA_MAP_VERSION   2
#define PA_CONTROL_RUN   0x0001
#define PA_FLAGS_RUN     0x0001
#define PA_FORMAT_16     0x02
#define PA_FORMAT_24     0x04
#define PA_MAX_MICS      32
#define PA_SYNC          0xa5
#define PA_FRAME_HEADER  4  /* sync, 24-bit index */
#define PA_FRAME_CRC     4
#define PA_BURST_REPLY   3  /* result, LEVEL */

/* SCK is the bus's SSI clock over an even divisor: 50, 33.3, 25, 20 MHz
 * ... from the 01Studio's 200 MHz. Identification runs at PA_SAFE_HZ with
 * the reset link settings, slow enough for either launch edge at any RX
 * sample delay that suits the fast link; the link then runs at the board's
 * limit. */
#define PA_MAX_HZ        50000000
#define PA_SAFE_HZ       10000000

/* LINK_CONFIG, 0 after reset: reply nibbles launched on falling SCK edges,
 * commands on IO0, four dummy cycles. */
#define PA_LINK_LAUNCH_RISE  0x0001 /* launch reply nibbles just after rising edges */
#define PA_LINK_QUAD_CMD     0x0002 /* opcodes and arguments on IO0-IO3 */
#define PA_LINK_REG_DUMMY(n) ((n) << 4) /* extra register-command dummy cycles, 0-15 */
#define PA_DUMMY_CYCLES      4          /* 0x6B always; register commands by default */

struct pdm_array {
    struct rt_device dev;       /* /dev/<name>; keep first */
    struct rt_qspi_device spi;
    struct rt_mutex lock;       /* open state, START/STOP and FPGA setup */
    struct rt_mutex read_lock;  /* held by the reader; STOP waits for it */
    struct rt_semaphore wake;   /* FIFO_IRQ edge or STOP -> capture thread */
    struct rt_semaphore data;   /* frames queued or stream ended -> reader */
    struct rt_semaphore exited; /* capture thread finished */
    rt_thread_t thread;         /* non-NULL from START until STOP */
    int cs_pin;
    int irq_pin;
    int reset_pin;
    rt_uint32_t buffer_ms;
    rt_bool_t spi_attached;
    rt_bool_t irq_attached;
    rt_bool_t dev_registered;
    rt_bool_t opened;
    rt_uint32_t max_hz;         /* SCK limit from the board */
    int ssi_clock;              /* sysctl_clk_node_e of the bus's SSI clock */
    struct pdm_array_info info; /* read at open */
    rt_uint32_t rate_mask;      /* RATE_MASK register */

    /* Link, set at open. Commands use these. */
    rt_uint32_t link_config;    /* LINK_CONFIG value the FPGA holds */
    rt_uint8_t cmd_lines;       /* 1, or 4 with PA_LINK_QUAD_CMD */
    rt_uint8_t reg_dummy;       /* dummy cycles of register commands */

    /* Mic gains (Q4.12) the FPGA holds, and which of them differ from
     * unity, so close() can put those back. */
    rt_uint16_t gain[PA_MAX_MICS];
    rt_uint32_t gain_changed;

    /* Stream. Set by START before the capture thread runs. */
    volatile int running;       /* capture thread should continue */
    volatile int error;         /* negative errno that ended the stream */
    rt_uint32_t wire_bytes;     /* FPGA frame size */
    rt_uint32_t wire_word;      /* bytes per sample on the wire */
    rt_uint32_t word_bytes;     /* bytes per sample in read() */
    rt_uint32_t format;         /* enum pdm_array_format */
    rt_uint32_t frame_bytes;    /* frame size for the reader */
    rt_uint32_t channels;
    rt_tick_t wait_ticks;       /* capture thread wait between FIFO checks */
    rt_uint32_t watermark;      /* IRQ_WATERMARK, 0 without FIFO_IRQ */
    rt_uint32_t rearm_level;    /* drain until a FIFO level seen is below this */
    rt_uint8_t *burst;          /* PA_BURST_REPLY + burst_frames wire frames */
    rt_uint32_t burst_frames;   /* most frames per burst: the FIFO depth if one transfer can carry it */
    rt_uint32_t next_index;     /* frame index expected next */
    rt_uint32_t bad_run;        /* frames discarded since the last good one */
    rt_tick_t last_frame;

    /* Frames for the reader: the capture thread advances head, the reader
     * advances tail. Both count frames and never wrap. */
    rt_uint8_t *ring;
    rt_uint32_t *ring_index;    /* FPGA frame index of each ring slot */
    rt_size_t ring_frames;
    rt_size_t head;
    rt_size_t tail;

    struct pdm_array_stats stats;
};

/* pdm_array_qspi.c: SPI device and FPGA commands. Return 0 or -errno. */
rt_err_t pdm_array_bus_attach(struct pdm_array *pa, const struct pdm_array_config *config);
void pdm_array_bus_detach(struct pdm_array *pa);
/* The SCK the bus makes for a limit of `hz`: the SSI clock over the
 * smallest even divisor whose rate, rounded to whole Hz, is at most hz (so
 * 33333333 gives 200 MHz / 6). */
rt_uint32_t pdm_array_bus_sck(struct pdm_array *pa, rt_uint32_t hz);
/* Run SCK at pdm_array_bus_sck(hz) and report it in pa->info.sck_hz.
 * Commands then use pa->cmd_lines and pa->reg_dummy. */
int pdm_array_bus_speed(struct pdm_array *pa, rt_uint32_t hz);
int pdm_array_reg_read(struct pdm_array *pa, rt_uint8_t reg, rt_uint32_t *value);
int pdm_array_reg_write(struct pdm_array *pa, rt_uint8_t reg, rt_uint32_t value);
/* A register write whose reply is not checked, sent with `lines` command
 * lines and four dummy cycles: for putting LINK_CONFIG back to its reset
 * value when the FPGA's link settings are unknown. */
void pdm_array_reg_write_blind(struct pdm_array *pa, rt_uint8_t reg, rt_uint32_t value, rt_uint8_t lines);
/* Read `frames` wire frames; buf gets the PA_BURST_REPLY bytes, then the
 * frames. *level gets the FIFO level before the burst, also when the FPGA
 * rejects the burst for asking more than it holds: that returns -EAGAIN,
 * consumes nothing and is not logged. */
int pdm_array_burst_read(struct pdm_array *pa, rt_uint32_t frames, rt_uint8_t *buf, rt_uint32_t *level);
/* The most wire frames of `wire_bytes` one burst transfer can carry. */
rt_uint32_t pdm_array_bus_burst_limit(rt_uint32_t wire_bytes);

/* pdm_array_core.c. Callers hold pa->lock. */
int pdm_array_identify(struct pdm_array *pa);
int pdm_array_start(struct pdm_array *pa, struct pdm_array_params *params);
int pdm_array_stop(struct pdm_array *pa);
/* End of a session: stop, and put the link back to its reset settings. */
void pdm_array_close(struct pdm_array *pa);
/* Write mic gains while stopped (PDM_ARRAY_IOC_SET_GAIN), and read them
 * back from the FPGA at any time, capturing or not (PDM_ARRAY_IOC_GET_GAIN). */
int pdm_array_set_gain(struct pdm_array *pa, const struct pdm_array_gain *g);
int pdm_array_get_gain(struct pdm_array *pa, struct pdm_array_gain *g);
/* Reader side; the caller holds pa->read_lock. */
rt_size_t pdm_array_queued(struct pdm_array *pa);
/* Copies `len` bytes into a reader's buffer: 0, or -EFAULT. */
typedef int (*pdm_array_copy_t)(void *dst, const void *src, rt_size_t len);
/* Up to `frames` frames with consecutive indices, copied out with `copy`;
 * *first_index gets the first one's index. Returns the frames taken, or
 * -EFAULT with every frame left queued. */
int pdm_array_dequeue(struct pdm_array *pa, void *buf, rt_size_t frames, rt_uint32_t *first_index,
                      pdm_array_copy_t copy);

/* pdm_array_dev.c */
rt_err_t pdm_array_dev_register(struct pdm_array *pa, const char *name);
void pdm_array_dev_unregister(struct pdm_array *pa);
/* Wake readers and poll() after frames are queued or the stream ends. */
void pdm_array_wake_readers(struct pdm_array *pa, int events);

#endif
