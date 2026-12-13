/* User ABI of /dev/pdm_array<n>.
 *
 * Frames are interleaved PCM: one sample per enabled microphone, in
 * ascending microphone order, little-endian. PDM_ARRAY_IOC_READ takes whole
 * frames with their frame index and a timeout. read() also returns whole
 * frames, without the index: it blocks until at least one frame is queued
 * unless the file is O_NONBLOCK. The kernel may split a large read() into
 * several driver calls, so one read() can span a gap, and once it has
 * frames it can wait again for more. poll() reports POLLIN when a frame is
 * queued.
 *
 * The rtsmart_hal drv_pdm_array library mirrors these definitions. Change
 * both together.
 */
#ifndef PDM_ARRAY_IOCTL_H
#define PDM_ARRAY_IOCTL_H

#include <rtthread.h>
#include <stdint.h>

/* Sample format of read() data. The FPGA filters produce 24-bit samples;
 * DC full scale is +-4,000,000 at 24 bits. */
enum pdm_array_format {
    PDM_ARRAY_FMT_S16 = 0, /* int16, rounded from 24 bits */
    PDM_ARRAY_FMT_S24 = 1, /* int32 holding the 24-bit sample, sign-extended */
    PDM_ARRAY_FMT_S32 = 2, /* int32 holding the 24-bit sample << 8 */
};

#define PDM_ARRAY_MAX_RATES 8

struct pdm_array_info {
    uint32_t mics;       /* microphone slots: 16 or 32 */
    uint32_t fifo_depth; /* FPGA FIFO capacity in frames */
    uint32_t rate_count;
    uint32_t rates[PDM_ARRAY_MAX_RATES]; /* supported sample rates, Hz */
    uint32_t sck_hz;     /* SCK the link runs at */
};

struct pdm_array_params {
    uint32_t rate;         /* in: sample rate, Hz */
    uint32_t format;       /* in: enum pdm_array_format */
    uint32_t channel_mask; /* in: bit n enables mic n, 0 = all; out: effective */
    uint32_t channels;     /* out: samples per frame */
    uint32_t frame_bytes;  /* out: bytes per frame */
    /* in: FIFO level, in frames, at which the FPGA interrupts and the
     * driver drains its FIFO, up to fifo_depth; 0 = half the FIFO.
     * Lower means less latency and more headroom for a late drain, but
     * more interrupts; at fifo_depth the FIFO is full when it interrupts.
     * out: effective, 0 if the board has no FIFO_IRQ pin (polling). */
    uint32_t watermark;
};

/* Counters since the last START. A frame lost anywhere is missing from the
 * stream; the channels within each delivered frame stay aligned. */
struct pdm_array_stats {
    uint64_t frames;         /* frames queued for reading */
    uint64_t fpga_dropped;   /* frames the FPGA dropped on FIFO overrun */
    uint64_t bad_frames;     /* frames discarded for a bad sync byte or CRC */
    uint64_t buffer_dropped; /* frames discarded because reading fell behind */
    uint32_t max_fifo_level; /* highest FPGA FIFO level seen, in frames */
    uint32_t reserved;
};

/* Per-mic gain, unsigned Q4.12: PDM_ARRAY_GAIN_UNITY is 0 dB, 0 mutes, and
 * 0xffff is x15.9998 (+24.08 dB). The FPGA scales each 24-bit sample by it,
 * rounding half up, before clipping to +-4,194,304 and 16-bit rounding.
 * Every mic starts each open() at 0 dB. */
#define PDM_ARRAY_GAIN_UNITY 0x1000u

struct pdm_array_read {
    void *buf;            /* in: room for `frames` frames */
    uint32_t frames;      /* in: most frames to take, >= 1; out: frames taken, 0 on timeout */
    int32_t timeout_ms;   /* in: wait for the first frame: -1 forever, 0 not at all */
    uint32_t first_index; /* out: frame index of the first frame taken */
    uint32_t reserved;
};

struct pdm_array_gain {
    uint32_t first;     /* first mic */
    uint32_t count;     /* mics, 1..mics - first */
    uint16_t gain[32];  /* gain[i] applies to mic first + i */
};

/* Geometry of the FPGA; valid from open(). */
#define PDM_ARRAY_IOC_INFO  _IOR('m', 1, struct pdm_array_info)
/* Configure and start capture. EBUSY if already started. */
#define PDM_ARRAY_IOC_START _IOWR('m', 2, struct pdm_array_params)
/* Stop capture and discard queued frames. Blocked readers return EPIPE. */
#define PDM_ARRAY_IOC_STOP  _IO('m', 3)
#define PDM_ARRAY_IOC_STATS _IOR('m', 4, struct pdm_array_stats)
/* Take queued frames. Each frame has an index, counting from 0 at START;
 * the frames of one call are consecutive, ending early where frames were
 * lost, so the next call starts after the gap. Frames queued before STOP or
 * an error are still returned; after that EPIPE (stopped) or the error. */
#define PDM_ARRAY_IOC_READ _IOWR('m', 5, struct pdm_array_read)
/* Set mic gains while stopped: EBUSY while started, EINVAL for a range
 * outside the mics. They hold for every capture until changed or close(). */
#define PDM_ARRAY_IOC_SET_GAIN _IOW('m', 6, struct pdm_array_gain)
/* Read mics first..first + count - 1 into gain[0..count - 1] from the
 * FPGA's registers. Allowed at any time, also while capturing. */
#define PDM_ARRAY_IOC_GET_GAIN _IOWR('m', 7, struct pdm_array_gain)

#endif
