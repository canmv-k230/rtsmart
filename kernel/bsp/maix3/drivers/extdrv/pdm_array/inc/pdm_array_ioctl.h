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

/* MAP_VERSION 4: DC full scale is +/-31250, 8000000 or 2048000000. */
enum pdm_array_format {
    PDM_ARRAY_FMT_S16 = 0, /* int16 */
    PDM_ARRAY_FMT_S24 = 1, /* int32 holding the 24-bit sample, sign-extended */
    PDM_ARRAY_FMT_S32 = 2, /* int32; low byte zero on compact FPGA builds */
};

#define PDM_ARRAY_MAX_RATES 8

struct pdm_array_info {
    uint32_t mics;       /* microphone slots: 16 or 32 */
    uint32_t fifo_depth; /* FPGA FIFO capacity in frames */
    uint32_t rate_count;
    uint32_t rates[PDM_ARRAY_MAX_RATES]; /* supported sample rates, Hz */
    uint32_t sck_hz;     /* SCK the link runs at */
    uint32_t diag_caps, build_id;
    uint32_t device_id, map_version, format_mask, link_config;
    uint32_t audio_caps, page_mask, git_hash, build_flags;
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
    uint32_t order_errors;   /* rejected duplicate/backward frames; formerly reserved */
};

/* Per-mic gain, unsigned Q4.12: PDM_ARRAY_GAIN_UNITY is 0 dB, 0 mutes, and
 * 0xffff is x15.9998 (+24.08 dB). Applied before output rounding and
 * saturation to the selected signed PCM range.
 * Every mic starts each open() at 0 dB. */
#define PDM_ARRAY_GAIN_UNITY 0x1000u
#define PDM_ARRAY_GAIN_AUTO  0xffffffffu

struct pdm_array_read {
    void *buf;            /* in: room for `frames` frames */
    uint32_t frames;      /* in: most frames to take, >= 1; out: frames taken, 0 on timeout */
    int32_t timeout_ms;   /* in: wait for the first frame: -1 forever, 0 not at all */
    uint32_t first_index; /* out: frame index of the first frame taken */
    uint32_t reserved;
};

struct pdm_array_start_ext {
    struct pdm_array_params params;
    uint32_t test;       /* 0 live, 1..5 diagnostic mode; bits 12:8 SINGLE source */
    uint32_t dc_mode;    /* 0 bypass, 1/2/3 approx. 10/20/80 Hz */
    uint32_t map_count;  /* map[0..count-1] permutes this prefix, rest identity */
    uint8_t map[32];
    uint8_t delay[32];   /* 0..63 PDM ticks per physical mic, before map */
    uint32_t fir_profile; /* 0 compensated, 1 plain, 2 narrow, 3 wide speech */
    uint32_t spike_set, spike_threshold; /* override default 1024; 0 disables */
    uint32_t mute_mask;   /* physical mics; does not change the frame size */
    uint32_t limit_level; /* S16 units, 0 bypasses, 1..32767 */
    uint32_t rx_phase;    /* odd/even nibbles 5..9, zero selects 0x88 */
};


struct pdm_array_gain {
    uint32_t first;     /* first mic */
    uint32_t count;     /* mics, 1..mics - first */
    uint16_t gain[32];  /* gain[i] applies to mic first + i */
    uint32_t ramp_frames; /* SET: AUTO, 0 (step), 64, 256 or 1024 */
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
/* While stopped, AUTO and 0 write directly. During capture, AUTO uses a
 * 256-frame ramp if available, else an atomic step. EBUSY if no shadow
 * registers or a previous update is still active. Returns on acceptance. */
#define PDM_ARRAY_IOC_SET_GAIN _IOW('m', 6, struct pdm_array_gain)
/* Read mics first..first + count - 1 into gain[0..count - 1] from the
 * FPGA's registers. During a ramp this reads the committed target. */
#define PDM_ARRAY_IOC_GET_GAIN _IOWR('m', 7, struct pdm_array_gain)
/* As START, with optional verified audio routing, filtering and diagnostic source. */
#define PDM_ARRAY_IOC_START_EXT _IOWR('m', 8, struct pdm_array_start_ext)
/* While stopped: scan physical PDM inputs; one bit per suspected disconnect. */
#define PDM_ARRAY_IOC_DETECT _IOR('m', 9, uint32_t)
#define PDM_ARRAY_IOC_POLARITY _IOW('m', 10, uint32_t)
struct pdm_array_meters {
    uint32_t audio_caps, diag_caps;
    uint32_t clipped;       /* Sticky output slot mask. */
    uint32_t drops, fifo_peak;
    uint16_t peak[32];      /* Maximum absolute output in 16-bit units. */
    uint16_t spikes[32];    /* Saturating counts per output slot, before host AGC. */
    uint32_t snapshot;      /* Frozen after STOP; cleared by the next START. */
    uint32_t metric_caps, pdm_epoch, pdm_length, pcm_epoch;
    uint16_t pdm_ones[32];  /* Physical inputs; all remaining arrays are output slots. */
    uint16_t window_spikes[32];
    uint32_t first_spike[32], rms_q8[32];
    int32_t dc_q10[32];     /* Signed sum of 1024 S16 samples. */
};
#define PDM_ARRAY_IOC_METERS _IOR('m', 11, struct pdm_array_meters)

/* Stopped only. Index 0..1023 addresses two reserved User Flash pages.
 * 1 read, 2 program, 3 erase (index 0 or 512). */
struct pdm_array_flash {
    uint32_t op, index, value;
};
#define PDM_ARRAY_IOC_FLASH _IOWR('m', 12, struct pdm_array_flash)

struct pdm_array_timing {
    uint64_t epoch;
    uint32_t valid, apply_frame;
};
#define PDM_ARRAY_IOC_TIMING _IOR('m', 13, struct pdm_array_timing)
#define PDM_ARRAY_IOC_MUTE _IOW('m', 14, uint32_t)

#endif
