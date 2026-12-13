/* Tang Nano 9K PDM microphone array on a K230 QSPI bus.
 *
 * The board file routes the pins and calls pdm_array_attach() with its
 * wiring; see board/pdm_array.c. The driver then registers /dev/<name>, whose
 * user ABI is in pdm_array_ioctl.h.
 */
#ifndef PDM_ARRAY_H
#define PDM_ARRAY_H

#include <rtthread.h>

struct pdm_array;

struct pdm_array_config {
    const char *bus;        /* QSPI bus: "spi1" (QSPI0) or "spi2" (QSPI1) */
    const char *spi_device; /* name of the attached SPI device */
    const char *name;       /* character device, opened as /dev/<name> */
    int cs_pin;             /* GPIO driven as CS# (software chip select) */
    int irq_pin;            /* GPIO wired to FIFO_IRQ, or -1 to poll FIFO_LEVEL */
    int reset_pin;          /* GPIO wired to the FPGA's active-low host reset, or -1 */
    rt_uint32_t max_hz;     /* SCK limit, 1-50 MHz; check the link above 20 MHz (README.md) */
    rt_uint32_t buffer_ms;  /* audio held between the FPGA FIFO and read() */
};

/* Attach the SPI device and register the character device. The FPGA does
 * not have to be configured yet: it is identified when the device is opened,
 * after a reset pulse if there is a reset pin. The CS#, FIFO_IRQ and reset
 * pins must already be routed to GPIO, and the SCK and IO0-IO3 pins to the
 * bus. Returns RT_NULL on failure. */
struct pdm_array *pdm_array_attach(const struct pdm_array_config *config);

/* Undo pdm_array_attach(). The device must not be open. */
void pdm_array_detach(struct pdm_array *array);

#endif
