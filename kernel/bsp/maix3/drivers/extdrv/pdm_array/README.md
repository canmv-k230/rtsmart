# PDM microphone array

Driver for the Tang Nano 9K PDM microphone array (`DEVICE_ID` 0x00D1,
`MAP_VERSION` 4): 16 or 32 microphones behind an FPGA that filters PDM to
PCM and queues frames for a QSPI host. `pdm_array_core.h` summarizes the
FPGA protocol the driver relies on: commands, registers, result codes and
the frame layout.

The header lists the registers in address order under the FPGA TRM's
block headings (`PA_REG_*`), then the pages behind the 0x80..0xBF window
(`PA_PAGE_*`, words as `PA_P<page>_*`), then field values and bits. The
FPGA repository's `tests/test_register_map.py` checks it against the RTL
and the TRM when `PDM_K230_DRIVER` points at this directory; run it after
editing the map on either side.

| File | Responsibility |
| --- | --- |
| `inc/pdm_array.h` | Kernel API: `pdm_array_attach()` / `pdm_array_detach()` with the board wiring |
| `inc/pdm_array_ioctl.h` | User ABI of `/dev/pdm_array<n>` |
| `pdm_array_core.h` | Private: FPGA protocol and register map, device state, internal interfaces |
| `pdm_array_qspi.c` | QSPI device attach, SCK changes and the three FPGA commands: register read, register write, PCM burst |
| `pdm_array_core.c` | Identification, link setup, capture setup, capture thread, frame checks, read buffer, counters |
| `pdm_array_dev.c` | Character device: open, close, ioctl, read, poll |
| `board/pdm_array.c` (outside this directory) | Pin routing and the configuration from `BSP_PDM_ARRAY_*` |

## Board setup

`BSP_USING_PDM_ARRAY` in the board menu selects the bus (spi1 = QSPI0 or
spi2 = QSPI1), the CS#, SCK, IO0-IO3 and optional FIFO_IRQ and reset pins,
the SCK limit and the read buffer length. The defaults are the CanMV K230
01Studio wiring in `examples/peripheral/pdm_array/README.md`. At boot the
board file routes the pins and calls:

```c
static const struct pdm_array_config config = {
    .bus = "spi1", .spi_device = "pdm_array_spi", .name = "pdm_array0",
    .cs_pin = 14, .irq_pin = 47, .reset_pin = 46, .max_hz = 33333333, .buffer_ms = 200,
};
pdm_array_attach(&config);
```

CS# is a GPIO driven as software chip select, so any free GPIO works and the
FPGA's 200 ns CS# setup and idle times hold at every SCK rate. Attaching
does not touch the FPGA, so it may be configured after boot.

| Option | Default | Meaning |
| --- | --- | --- |
| `BSP_PDM_ARRAY_MAX_HZ` | 20 MHz | SCK limit after identification; see Link timing |
| `BSP_PDM_ARRAY_IRQ_PIN` | -1 | GPIO wired to FIFO_IRQ; -1 polls the FIFO |
| `BSP_PDM_ARRAY_RESET_PIN` | -1 | GPIO wired to the FPGA's active-low host reset; -1 for none |
| `BSP_PDM_ARRAY_BUFFER_MS` | 200 | Audio held between the FPGA FIFO and the reader |
| `RT_PDM_ARRAY_THREAD_PRIORITY` | 10 | Capture thread; it must outrank the threads that consume the data |
| `RT_PDM_ARRAY_QUAD_COMMAND` | n | Send opcodes and arguments on IO0-IO3 |

## Capture

- `open()` pulses the reset pin (20 us low, busy-waited: the FPGA ignores
  a pulse under 5.4 us), drops SCK to 10 MHz, clears `LINK_CONFIG`
  (see Link timing), and reads `DEVICE_ID` and `MAP_VERSION`. Any other
  device or map version fails the open with `ENODEV` and the kernel log
  names what it found. The driver then sets up the link and raises SCK to
  the board's limit; the remaining reads (microphone count, FIFO depth,
  rates) run at that speed, so a link that cannot keep up fails here rather
  than mid-stream. Last, it stops any capture left running, and every
  microphone starts at 0 dB (the reset pulse does that; without a reset
  pin, the driver writes the gain registers). One open file at a time.
  `PDM_ARRAY_IOC_INFO` reports the geometry, the rates and the SCK in use.
- `PDM_ARRAY_IOC_FLASH` performs one stopped-only User Flash operation
  (read/program word 0..1023 or erase at 0/512). The device lock covers
  page selection, key, command, completion polling and page restoration.
  V4 discovers page geometry and presence at 0xFD/0xFE. Only 0x80..0xBF
  follows PAGE_SEL (0xFF). Page 1 is Flash, page 2 physical delay and
  page 3 logical spike counts. The driver checks the directory at open
  and restores the previous page after each operation. Deploy the V4
  bitstream and driver together; the V3 map is incompatible.
  Do not retry destructive operations blindly. Serialize the complete
  journal transaction in the application. Calibration selection and
  validation are USB server policies; bare HAL gains still start at unity.
- `PDM_ARRAY_IOC_SET_GAIN` sets per-microphone gains while stopped or,
  with shadow registers, during capture (see Gain).
  `PDM_ARRAY_IOC_GET_GAIN` reads them back at any time.
- `PDM_ARRAY_IOC_START` takes a rate in Hz, a sample format, a channel mask
  and a watermark, programs the FPGA, checks its frame size, allocates the
  read buffer and starts the capture thread. The first frame follows a
  100 ms filter warmup.
- The FPGA pulses FIFO_IRQ when its FIFO reaches the watermark (default
  half the FIFO), and re-arms once the level falls below half the
  watermark. The capture thread waits for the pulse; every burst reply
  carries the FIFO level, so it drains until a reply shows the level below
  the re-arm point (otherwise frames arriving during a drain could leave
  the pulse disarmed), takes the frames that reply counted, and waits
  again. In case an edge is missed, it also wakes by itself halfway
  between the watermark and a full FIFO, but no later than an empty FIFO
  takes to fill (in whole ticks). Without an IRQ pin it polls four
  times per FIFO fill time with a one-frame burst, which the FPGA rejects
  whole when the FIFO is empty.
- The thread checks each frame's sync byte and CRC-32 and copies the
  samples into the read buffer. The CRC uses the C908's carry-less
  multiply (Zbc), eight bytes at a time; the widening of 24-bit samples to
  32 bits uses the vector unit, which the thread turns on for itself.
- `PDM_ARRAY_IOC_READ` returns whole frames of interleaved little-endian
  PCM, enabled microphones in ascending order, with the frame index of the
  first. It waits up to a timeout for a frame. The frames of one call are
  consecutive: a call ends early at a gap in the frame index. `read()`
  returns the same frames without the index; it blocks until a frame is
  queued unless the file is `O_NONBLOCK`, and as the kernel may split a
  large `read()` into several driver calls, one `read()` can span a gap.
  `poll()` reports `POLLIN`.
- `PDM_ARRAY_IOC_STOP`, or closing the file, stops the FPGA and frees the
  buffer. A blocked reader returns `EPIPE`. Closing also puts any gain it
  changed back to 0 dB and the link back to its reset settings.

Lost frames do not stop capture. `PDM_ARRAY_IOC_STATS` counts them by cause:
FPGA FIFO overrun (gaps in the frame index), a bad sync byte or CRC, and a
full read buffer. It also reports the highest FIFO level seen. With
FIFO_IRQ, that level minus the watermark is the frames that arrived between
the pulse and the first burst: the worst-case drain latency, for choosing a
watermark. Channels within a delivered frame stay aligned; the stream has a
gap where frames were lost.

An SPI failure, a corrupted reply (a result byte that is not a result code,
or a FIFO level that is above the depth or does not add up with the burst),
or an FPGA that stopped capturing (reset or reconfigured) ends the stream:
reading returns the error once the buffer is empty, and the stream must be
stopped and started again. Nothing is retried: the FPGA frees each frame as
a burst sends it, so a corrupted burst cannot be read again, and its small
FIFO leaves no time for it anyway. Fix the link instead (see Link timing).

## V4 controls

Use the structures in [inc/pdm_array_ioctl.h](inc/pdm_array_ioctl.h). Rebuild
the kernel, HAL and applications together: INFO and the gain ioctls encode
the structure size in the command number. Capabilities are read at open.
Close and reopen after replacing the FPGA image.

`PDM_ARRAY_IOC_INFO` includes `device_id`, `map_version`, `format_mask`
(bits 0..2 for S16/S24/S32, bit 8 for a native 32-bit FIFO), `link_config`,
`audio_caps`, `diag_caps`, `page_mask`, `build_id`, `git_hash` and
`build_flags`. See `pdm_array_core.h` for the bit definitions. Build flags
indicate a dirty tree (bit 0), valid Git identity (1), diagnostic test
support (2) and an open-source flow build (3).

`PDM_ARRAY_IOC_START_EXT` takes the same `params` as START. Zero-initialize
the rest for START defaults. Invalid options return `EINVAL`; valid options
requiring absent FPGA features return `ENOSYS`.

| Field | Values and meaning |
| --- | --- |
| `test` | 0 live, 1 PCM ramp, 2 DC, 3 PRBS, 4 common tone, `5 \| (mic << 8)` tone on one physical mic (zero-based) |
| `dc_mode` | 0 bypass, 1/2/3 high-pass at approximately 10/20/80 Hz |
| `map_count`, `map[]` | Permute the first `map_count` slots (0..mic count). Each source in that prefix must appear exactly once; other slots retain identity. |
| `delay[]` | 0..63 PDM ticks per physical input, before mapping. Unused entries must be zero. |
| `fir_profile` | 0 compensated, 1 plain, 2 narrow speech, 3 wide speech |
| `spike_set`, `spike_threshold` | Set `spike_set=1` to override the default 1024. Threshold 0 disables counting; range 0..32768 in S16 units. |
| `mute_mask` | One bit per physical input, without changing the frame size. Bits beyond the mic count must be zero. |
| `limit_level` | 0 bypass, otherwise ceiling 1..32767 in S16 units |
| `rx_phase` | Odd/even phase nibbles each 5..9, or zero for the default 0x88 |

- `PDM_ARRAY_IOC_DETECT` requires stopped capture. It returns a mask of
  suspected disconnected physical inputs. The scan holds the device lock
  for a 60 ms wait and, if needed, another 30 ms plus bus time. Other
  operations needing that lock wait for it.
- `PDM_ARRAY_IOC_POLARITY` inverts the selected physical inputs. Set it
  while stopped; it persists across captures until changed or closed.
- `PDM_ARRAY_IOC_MUTE` changes the physical mute mask during capture.
  A live update ramps one 16-bit bank. Changing both banks in one call
  returns `EINVAL` without writing either. An unchanged mask returns
  `EALREADY`; staging or a busy ramp returns `EBUSY`.
- `PDM_ARRAY_IOC_METERS` returns live readings during capture. After STOP,
  check `snapshot` before using frozen data and `metric_caps` for available
  window metrics. The next START clears the snapshot. Density counts use
  physical inputs; peaks, clip flags and spike counts use output slots.
- `PDM_ARRAY_IOC_TIMING` reports the frame-zero epoch in 48 MHz ticks
  when `valid & 1`, and the first frame using the latest live update
  when `valid & 2`. This is the start of a ramp, not its completion.

## Sample formats

| Format | Bytes per sample | FPGA sends | Value |
| --- | ---: | ---: | --- |
| `PDM_ARRAY_FMT_S16` | 2 | 2 | signed PCM rounded half up to 16 bits |
| `PDM_ARRAY_FMT_S24` | 4 | 3 | 24-bit sample, sign-extended |
| `PDM_ARRAY_FMT_S32` | 4 | 4 | S32_LE, low byte zero only on compact builds |

DC full scale is +/-31,250, +/-8,000,000 or +/-2,048,000,000 respectively.
START checks format support and reads back both the wire word and frame sizes.

## Gain

The FPGA scales each microphone's 24-bit sample by its own gain before it
clips and rounds 16-bit samples: unsigned Q4.12, `(s * G + 2048) >> 12`.
`PDM_ARRAY_GAIN_UNITY` (0x1000) is 0 dB and passes samples through
unchanged, 0 mutes, 0x2000 is +6.02 dB and 0xffff is +24.08 dB; in general
dB = 20 log10(G / 4096). It is a codec's digital volume, one per channel:
a few tenths of a dB match microphone sensitivities for beamforming, and
some gain lifts quiet signals clear of `S16`'s rounding. It does not move
the microphone's own overload point or noise floor.

`PDM_ARRAY_IOC_SET_GAIN` takes a physical mic range, gain values and
`ramp_frames`. An invalid range returns `EINVAL`. Gains persist across
captures until changed or closed.

- While stopped, use 0 or `PDM_ARRAY_GAIN_AUTO` for direct writes.
- During capture, 0 commits an atomic step. Supported ramps are 64, 256
  and 1024 frames. AUTO chooses 256 when available, otherwise a step.
  No shadow registers or a busy update returns `EBUSY`; requesting an
  explicit ramp without ramp support returns `ENOSYS`.
- Success means the FPGA accepted the update. During a ramp, GET_GAIN
  reads the committed target. Already queued samples do not change.

`PDM_ARRAY_IOC_GET_GAIN` reads the FPGA's gain registers, so it shows what
the FPGA holds, also after a reset or a reconfiguration. Register reads are
allowed while capturing; the bus lock puts them between the capture
thread's bursts.

## Throughput and watermark

A frame is 8 bytes plus 2, 3 or 4 per enabled microphone: 136 bytes for 32
microphones in S32, 6.528 MB/s at 48 kHz, against 16.7 MB/s raw on four
lines at 33.3 MHz SCK. The FPGA FIFO holds 256 frames with 32 microphones
(5.3 ms at 48 kHz) and 512 with 16 (10.7 ms). Use FIFO_IRQ for 32
microphones at high rates.

The watermark sets how full the FIFO gets before the thread drains it. The
default, half the FIFO, leaves the other half for a late drain: 2.7 ms for
32 microphones at 48 kHz. A burst can take the whole FIFO, so a drain after
a pulse is typically three transfers: the watermark's frames, one frame
whose reply gives the level, and the frames that arrived during the first.
A lower watermark gives less latency and more headroom but more interrupts;
one at the depth means the FIFO is already full when it interrupts. Set it
per capture with `watermark` in `PDM_ARRAY_IOC_START` (the HAL's
`drv_pdm_array_cfg_t.watermark`).

Measured on a CanMV K230 01Studio at 33.3 MHz SCK with FIFO_IRQ, streaming
all 32 microphones at 48 kHz in 24-bit to a host through `pdm_array_usb`
for 60 s per watermark, without a lost frame. The FIFO peak shows the drain
starting within two frames of the pulse (an earlier run peaked at 193 with
a watermark of 192); CPU is the average of `top`'s whole-percent samples:

| Watermark | FIFO peak | `pdm_array` thread | `pdm_array_usb` |
|---|---|---|---|
| 16 | 18 | 5% | 1% |
| 128 (default) | 130 | 2% | 1% |

Each burst costs the driver a little, so a higher watermark saves CPU in
the driver. A reader pays for each read instead, so `pdm_array_usb` lets a
1024-frame chunk gather after a short read. Taking each drain as it came
cost it 8% at 128 and 26% at 16. Per-frame
work, the CRC check and the sample copy, does not depend on the watermark.
Done a byte at a time, it took 4 points more at either watermark: 6% at
128, 11% at 16. Measured alone on the K230 for a 32-mic 24-bit frame, the
CRC takes 138 ns with Zbc against 741 ns from a byte table, 583 ns sliced
by eight and 293 ns with the table lookups as RVV gathers, one frame per
lane (the C908 has no vector carry-less multiply, Zvbc); the widening copy
takes 43 ns with RVV segment loads and stores against 174 ns a byte at a
time.

## Link timing

After identification the driver writes `LINK_CONFIG`:

- `LAUNCH_RISE`: the FPGA launches each reply nibble just after an SCK
  rising edge, and the host samples it a full SCK period later, at the next
  rising edge. With the reset setting the nibble changes on the falling
  edge, half a period before the host samples it.
- `REG_DUMMY`: register commands get `4 + REG_DUMMY` dummy cycles, so that
  the FPGA has 100 ns to answer, with one cycle of margin: 5 at 20 MHz, 6
  at 25 MHz, 7 at 33.3 MHz, 8 at 50 MHz. Bursts keep four. Too few makes
  the FPGA answer `E6`.
- `QUAD_CMD`, only with `RT_PDM_ARRAY_QUAD_COMMAND`: opcodes and arguments
  on IO0-IO3. It saves 18 SCK cycles per burst, which matters little.

Closing the device writes `LINK_CONFIG` back to 0, so a host without a reset
pin finds the FPGA as a reset would leave it. In case it does not (the K230
rebooted mid-session), `open()` clears `LINK_CONFIG` blind at 10 MHz before
anything else, with a four-line write and then a one-line one, whether or
not this kernel sends quad commands: the last kernel may have. At 10 MHz either launch edge leaves at least 50 ns, so
identification works at any RX sample delay that suits the fast link.

SCK's trip to the FPGA, the FPGA's output delay and the data's trip back
all come out of the sampling window, so long wires need the host to sample
later. Move the sampling point with the bus's RX sample delay:
`RT_SPI1_RXSD` for QSPI0 or `RT_SPI2_RXSD` for QSPI1, under the SPI driver
options. It counts SSI clock cycles; the 01Studio runs the SSI clock at
200 MHz, so a step is 5 ns. It applies to every device on the bus. A
sampling point too early or too late shows as frames with CRC errors in
the counters, or as a `corrupted reply` in the kernel log (often a byte
shifted by a nibble), which ends the stream.

SCK is the SSI clock divided by an even number: the driver takes the
fastest such rate that, rounded to whole Hz, does not exceed
`BSP_PDM_ARRAY_MAX_HZ`. From the 01Studio's 200 MHz SSI clock the top
rates are 50000000, 33333333, 25000000 and 20000000 Hz.

To set up a board, raise `BSP_PDM_ARRAY_MAX_HZ` one of those steps at a
time and, at each, find the RX sample delays that pass a long capture of
every microphone; pick the middle of that range. A 01Studio wired to the
array with jumper wires passes at 33.3 MHz with `RT_SPI1_RXSD` 0 to 3 and
runs with 1, the setting in `k230_canmv_01studio_pdm_array_defconfig`;
50 MHz loses most frames over such wires.

## Userspace

The `drv_pdm_array` HAL in `rtsmart_hal` wraps this ABI.
`examples/peripheral/pdm_array` captures, reports the counters and can save
a `.pdmcap` file or one WAV file per microphone;
`examples/peripheral/pdm_array_usb` serves the array to host tools over USB.

## Host checks

From this directory, run the control tests with GCC and the address and
undefined-behavior sanitizers. The mock bus covers option validation,
page selection, live controls, STOP and lost-write replies. It does not
exercise the capture thread or QSPI hardware.

```sh
python3 tests/run_tests.py
PDM_K230_DRIVER="$PWD" python3 "$FPGA_REPO/tests/test_register_map.py"
```

Set `FPGA_REPO` to the FPGA checkout for the second command.
