/* Private to the PDM array driver: the FPGA protocol, device state and the
 * interfaces between the bus binding, the core and the character device.
 *
 * The FPGA (DEVICE_ID 0x00D1, MAP_VERSION 4) is a QSPI slave in SPI mode 0.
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
 * sample per enabled mic in ascending mic order (2, 3 or 4 bytes), and
 * the CRC-32 of all that as zlib.crc32 computes it. Every value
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

/* Register map, in address order (docs/trm.md section 3 in the FPGA repo).
 * Addresses are 8 bits and values 16 bits. 0x80-0xBF is a window onto the
 * page PAGE_SEL selects; every other address is fixed, so streaming, live
 * gain and mute, STOP, link recovery and discovery never depend on the
 * selected page. "stopped" registers accept writes only while CONTROL.RUN
 * is 0 (else PA_RES_RUNNING). Registers of absent features answer
 * PA_RES_BAD_ADDRESS. Multiword values are low word first. */
enum {
    /* 0x00-0x0F: identity, capabilities and frame geometry (read-only) */
    PA_REG_DEVICE_ID       = 0x00, /* PA_DEVICE_ID */
    PA_REG_MAP_VERSION     = 0x01, /* PA_MAP_VERSION */
    PA_REG_MIC_COUNT       = 0x02, /* 16 or 32 */
    PA_REG_FIFO_DEPTH      = 0x03, /* FIFO capacity in frames */
    PA_REG_RATE_MASK       = 0x04, /* bit n: RATE code n is supported */
    PA_REG_FORMAT_MASK     = 0x05, /* PA_FMASK_* */
    PA_REG_WORD_BYTES      = 0x06, /* bytes per sample on the wire */
    PA_REG_FRAME_BYTES     = 0x07, /* 8 + bytes per sample * enabled mics */
    PA_REG_AUDIO_CAPS      = 0x08, /* PA_AUDIO_* */
    PA_REG_DIAG_CAPS       = 0x09, /* PA_DIAG_* */
    PA_REG_METRIC_CAPS     = 0x0a, /* PA_METRIC_* */
    PA_REG_BUILD_FLAGS     = 0x0b, /* PA_BUILD_* */
    PA_REG_BUILD_LO        = 0x0c, /* input fingerprint, 2 words */
    PA_REG_BUILD_HI        = 0x0d,
    PA_REG_GIT_HASH_LO     = 0x0e, /* FPGA repo HEAD, 2 words */
    PA_REG_GIT_HASH_HI     = 0x0f,

    /* 0x10-0x1F: capture configuration and link */
    PA_REG_CONTROL         = 0x10, /* PA_CONTROL_RUN: 1 starts, 0 stops and flushes the FIFO */
    PA_REG_RATE            = 0x11, /* stopped: 0-4 = 8, 16, 24, 32, 48 kHz */
    PA_REG_PCM_FORMAT      = 0x12, /* stopped: PA_FORMAT_* */
    PA_REG_MIC_ENABLE_LO   = 0x13, /* stopped: mics 0-15 */
    PA_REG_MIC_ENABLE_HI   = 0x14, /* stopped: mics 16-31 */
    PA_REG_IRQ_WATERMARK   = 0x15, /* stopped: 0 = no FIFO_IRQ, 1..FIFO_DEPTH */
    PA_REG_LINK_CONFIG     = 0x16, /* PA_LINK_*; applies from the next command */
    PA_REG_DC_MODE         = 0x17, /* stopped: 0 bypass, 1-3 about 10/20/80 Hz */
    PA_REG_POLARITY_LO     = 0x18, /* stopped: physical inputs inverted, 2 words */
    PA_REG_POLARITY_HI     = 0x19,
    PA_REG_STUCK_WINDOW    = 0x1a, /* stopped: PDM bits per detection window */
    PA_REG_FIR_PROFILE     = 0x1b, /* stopped: 0 compensated, 1 no CIC correction, 2/3 voice */
    PA_REG_LIMIT_LEVEL     = 0x1c, /* stopped: 0 bypass, else ceiling in S16 units */
    PA_REG_SPIKE_THRESHOLD = 0x1d, /* stopped: S16 units, 0 disables */
    PA_REG_GAIN_CTRL       = 0x1e, /* live gain: write PA_GAIN_CTRL_* commands, read status */
    PA_REG_RX_PHASE        = 0x1f, /* stopped: PDM sample ticks after each clock edge */

    /* 0x20-0x2F: live status, mute and limiter */
    PA_REG_FLAGS           = 0x20, /* PA_FLAGS_* */
    PA_REG_FIFO_LEVEL      = 0x21, /* complete frames queued */
    PA_REG_CLIP_LO         = 0x22, /* sticky clip flags by slot, 2 words */
    PA_REG_CLIP_HI         = 0x23,
    PA_REG_STUCK_LO        = 0x24, /* physical inputs stuck in the last window, 2 words */
    PA_REG_STUCK_HI        = 0x25,
    PA_REG_DROP_COUNT      = 0x26, /* frames lost to a full FIFO, saturating */
    PA_REG_FIFO_PEAK       = 0x27, /* highest FIFO level, in frames */
    PA_REG_MISSING_LO      = 0x28, /* physical inputs at extreme density, 2 words */
    PA_REG_MISSING_HI      = 0x29,
    PA_REG_DETECT_READY    = 0x2a, /* bit 0: three detection windows done */
    PA_REG_STATS_READY     = 0x2b, /* bit 0: stopped snapshot stable */
    PA_REG_MUTE_LO         = 0x2c, /* physical mute mask, 2 words; live writes ramp */
    PA_REG_MUTE_HI         = 0x2d,
    PA_REG_LIMIT_GAIN      = 0x2e, /* limiter attenuation, Q14 */

    /* 0x30-0x3F: window metrics of the input METER_INDEX selects */
    PA_REG_METER_INDEX     = 0x30,
    PA_REG_PDM_ONES        = 0x31,
    PA_REG_PDM_EPOCH       = 0x32, /* PA_EPOCH_VALID */
    PA_REG_PDM_LENGTH      = 0x33,
    PA_REG_PCM_EPOCH       = 0x34, /* PA_EPOCH_VALID */
    PA_REG_ENERGY          = 0x35, /* 3 words */
    PA_REG_DC_SUM          = 0x38, /* 2 words */
    PA_REG_WINDOW_SPIKES   = 0x3a,
    PA_REG_FIRST_SPIKE     = 0x3b, /* 2 words */

    /* 0x40-0xDF: per-mic tables and the page window */
    PA_REG_GAIN            = 0x40, /* + physical mic: unsigned Q4.12; stopped or staging */
    PA_REG_CH_MAP          = 0x60, /* + slot: stopped, the physical mic the slot carries */
    PA_REG_WINDOW          = 0x80, /* + offset 0-63 on the selected page, see PA_PAGE_* */
    PA_REG_PEAK            = 0xc0, /* + slot: peak magnitude in S16 units */

    /* 0xE0-0xFF: diagnostics, timebase and page discovery */
    PA_REG_TEST_MODE       = 0xe0, /* optional; cleared by STOP */
    PA_REG_TIME_STATUS     = 0xe8, /* PA_TIME_* */
    PA_REG_EPOCH_LO        = 0xe9, /* frame zero in 48 MHz ticks, 3 words */
    PA_REG_APPLY_LO        = 0xec, /* first frame of the latest live change, 2 words */
    PA_REG_PAGE_INFO       = 0xfd, /* page count << 8 | words per page */
    PA_REG_PAGE_MASK       = 0xfe, /* bit p: page p populated */
    PA_REG_PAGE_SEL        = 0xff, /* optional; pages 0-15, reset to 0 */
};

/* Pages behind PA_REG_WINDOW. Hold pa->lock from select_page() through
 * restore_page(), including all window commands in the transaction.
 * Never cache the selection. Page 0 stays empty, so window writes after a
 * reset do nothing. */
#define PA_PAGE_COUNT    16
#define PA_PAGE_SIZE     64
#define PA_PAGE_FLASH    1 /* PA_DIAG_USER_FLASH */
#define PA_PAGE_DELAY    2 /* PA_AUDIO_DELAY */
#define PA_PAGE_SPIKES   3 /* PA_DIAG_SPIKES */
enum {
    /* Page 1: User Flash. Stopped, with exclusive bus ownership. */
    PA_P1_FLASH_INDEX    = PA_REG_WINDOW + 0, /* bit 9 slot, bits 8:0 word */
    PA_P1_FLASH_DATA_LO  = PA_REG_WINDOW + 1, /* 32-bit word, low half */
    PA_P1_FLASH_DATA_HI  = PA_REG_WINDOW + 2,
    PA_P1_FLASH_CMD      = PA_REG_WINDOW + 3, /* write PA_FLASH_*, read PA_FLASH_BUSY */
    /* Page 2: physical mic delay */
    PA_P2_DELAY          = PA_REG_WINDOW + 0, /* + physical mic: stopped, 0-63 PDM ticks */
    /* Page 3: spike counts */
    PA_P3_SPIKES         = PA_REG_WINDOW + 0, /* + slot: count, saturating */
};

/* Register fields, in register order. */
#define PA_DEVICE_ID     0x00d1
#define PA_MAP_VERSION   4

/* FORMAT_MASK */
#define PA_FMASK_PCM     0x0007 /* bits 0-2: S16, S24, S32 */
#define PA_FMASK_FIFO32  0x0100 /* native 32-bit FIFO */

/* AUDIO_CAPS */
#define PA_AUDIO_DC          0x0001
#define PA_AUDIO_CLIP        0x0002
#define PA_AUDIO_POLARITY    0x0004
#define PA_AUDIO_CH_MAP      0x0008
#define PA_AUDIO_GAIN        0x0010
#define PA_AUDIO_MASK        0x0020
#define PA_AUDIO_IRQ         0x0100
#define PA_AUDIO_DELAY       0x0200 /* page 2 */
#define PA_AUDIO_FIR_PROFILE 0x0400
#define PA_AUDIO_GAIN_SHADOW 0x0800
#define PA_AUDIO_GAIN_RAMP   0x1000
#define PA_AUDIO_MUTE        0x2000
#define PA_AUDIO_LIMITER     0x4000
#define PA_AUDIO_RX_PHASE    0x8000

/* DIAG_CAPS */
#define PA_DIAG_STUCK        0x0001
#define PA_DIAG_DROPS        0x0002
#define PA_DIAG_FIFO_PEAK    0x0004
#define PA_DIAG_PEAK         0x0010
#define PA_DIAG_TEST_MODE    0x0020
#define PA_DIAG_REG_PAGE     0x0040
#define PA_DIAG_DENSITY      0x0080
#define PA_DIAG_USER_FLASH   0x0100 /* page 1 */
#define PA_DIAG_SPIKES       0x0200 /* page 3 */
#define PA_DIAG_SNAPSHOT     0x0400
#define PA_DIAG_BUILD_ID     0x0800
#define PA_DIAG_TIMESTAMP    0x1000
#define PA_DIAG_GIT          0x2000

/* METRIC_CAPS */
#define PA_METRIC_DENSITY       0x0001
#define PA_METRIC_ENERGY        0x0002
#define PA_METRIC_DC            0x0004
#define PA_METRIC_WINDOW_SPIKES 0x0008
#define PA_METRIC_FIRST_SPIKE   0x0010
/* The metrics that use PCM_EPOCH. */
#define PA_METRIC_PCM (PA_METRIC_ENERGY | PA_METRIC_DC | PA_METRIC_WINDOW_SPIKES)

/* BUILD_FLAGS */
#define PA_BUILD_DIRTY       0x0001
#define PA_BUILD_TEST_MODE   0x0004 /* agrees with PA_DIAG_TEST_MODE */
#define PA_BUILD_OSS         0x0008

/* CONTROL, PCM_FORMAT */
#define PA_CONTROL_RUN   0x0001
#define PA_FORMAT_16     0x02
#define PA_FORMAT_24     0x04
#define PA_FORMAT_32     0x08

/* LINK_CONFIG, 0 after reset: reply nibbles launched on falling SCK edges,
 * commands on IO0, four dummy cycles. */
#define PA_LINK_LAUNCH_RISE  0x0001 /* launch reply nibbles just after rising edges */
#define PA_LINK_QUAD_CMD     0x0002 /* opcodes and arguments on IO0-IO3 */
#define PA_LINK_REG_DUMMY(n) ((n) << 4) /* extra register-command dummy cycles, 0-15 */
#define PA_DUMMY_CYCLES      4          /* 0x6B always; register commands by default */

/* SPIKE_THRESHOLD, RX_PHASE reset values */
#define PA_SPIKE_THRESHOLD_DEFAULT 1024
#define PA_RX_PHASE_DEFAULT        0x88

/* GAIN_CTRL commands (write) and status (read) */
#define PA_GAIN_CTRL_DISCARD  0
#define PA_GAIN_CTRL_BEGIN    1
#define PA_GAIN_CTRL_STEP     2
#define PA_GAIN_CTRL_RAMP64   3
#define PA_GAIN_CTRL_RAMP256  4
#define PA_GAIN_CTRL_RAMP1024 5
#define PA_GAIN_CTRL_STAGING  0x0001
#define PA_GAIN_CTRL_BUSY     0x0002

/* FLAGS */
#define PA_FLAGS_RUN     0x0001

/* PDM_EPOCH, PCM_EPOCH */
#define PA_EPOCH_VALID   0x8000

/* TIME_STATUS */
#define PA_TIME_EPOCH    0x0001 /* EPOCH valid */
#define PA_TIME_APPLY    0x0002 /* APPLY valid */

/* Page 1 FLASH_CMD */
#define PA_FLASH_READ    0x0001
#define PA_FLASH_KEY     0x5a3c /* must directly precede PROGRAM or ERASE */
#define PA_FLASH_PROGRAM 0xc302
#define PA_FLASH_ERASE   0xc303
#define PA_FLASH_BUSY    0x0001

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

#define PA_MAX_MICS      32
#define PA_SYNC          0xa5
#define PA_FRAME_HEADER  4  /* sync, 24-bit index */
#define PA_FRAME_CRC     4
#define PA_MAX_FRAME_BYTES (PA_FRAME_HEADER + 4 * PA_MAX_MICS + PA_FRAME_CRC)
#define PA_BURST_REPLY   3  /* result, LEVEL */

/* SCK is the bus's SSI clock over an even divisor: 50, 33.3, 25, 20 MHz
 * ... from the 01Studio's 200 MHz. Identification runs at PA_SAFE_HZ with
 * the reset link settings, slow enough for either launch edge at any RX
 * sample delay that suits the fast link; the link then runs at the board's
 * limit. */
#define PA_MAX_HZ        50000000
#define PA_SAFE_HZ       10000000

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
    rt_bool_t polarity_changed;
    rt_uint32_t map_count;
    rt_bool_t delay_changed;
    rt_bool_t fir_changed, spike_changed;
    rt_bool_t dc_changed;
    rt_bool_t cleanup_pending;  /* STOP or restoration failed; retry on STOP/close */

    /* Stream. Set by START before the capture thread runs. */
    volatile int running;       /* capture thread should continue */
    volatile int error;         /* negative errno that ended the stream */
    rt_uint32_t wire_bytes;     /* FPGA frame size */
    rt_uint32_t wire_word;      /* bytes per sample on the wire */
    rt_uint32_t word_bytes;     /* bytes per sample in read() */
    rt_uint32_t frame_bytes;    /* frame size for the reader */
    rt_uint32_t channels;
    rt_tick_t wait_ticks;       /* capture thread wait between FIFO checks */
    rt_uint32_t watermark;      /* IRQ_WATERMARK, 0 without FIFO_IRQ */
    rt_uint32_t rearm_level;    /* drain until a FIFO level seen is below this */
    rt_uint8_t *burst;          /* PA_BURST_REPLY + burst_frames wire frames */
    rt_uint32_t burst_frames;   /* most frames per burst: the FIFO depth if one transfer can carry it */
    rt_uint32_t next_index;     /* frame index expected next */
    rt_uint32_t bad_run;        /* frames discarded since the last good one */
    rt_tick_t last_valid_frame;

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
int pdm_array_flash_op(struct pdm_array *pa, struct pdm_array_flash *req);
int pdm_array_identify(struct pdm_array *pa);
int pdm_array_detect(struct pdm_array *pa, rt_uint32_t *mask);
int pdm_array_set_polarity(struct pdm_array *pa, rt_uint32_t mask);
int pdm_array_get_meters(struct pdm_array *pa, struct pdm_array_meters *m);
int pdm_array_start(struct pdm_array *pa, struct pdm_array_start_ext *start);
int pdm_array_stop(struct pdm_array *pa);
/* End of a session: stop, and put the link back to its reset settings. */
void pdm_array_close(struct pdm_array *pa);
/* Live writes require shadow registers. Reads return targets, not ramp samples. */
int pdm_array_set_gain(struct pdm_array *pa, const struct pdm_array_gain *g);
int pdm_array_set_mute(struct pdm_array *pa, rt_uint32_t mask);
int pdm_array_get_timing(struct pdm_array *pa, struct pdm_array_timing *t);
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
