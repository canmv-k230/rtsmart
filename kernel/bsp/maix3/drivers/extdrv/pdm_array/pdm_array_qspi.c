/* RT-Thread QSPI binding: attach/detach and the three FPGA commands
 * (pdm_array_core.h). The opcode and its argument go out on IO0 (or on
 * IO0-IO3 with LINK_CONFIG.QUAD_CMD), then dummy cycles, then the FPGA
 * answers on IO0-IO3 with a result byte followed by the data.
 */
#include <errno.h>

#include "drv_gpio.h"
#include "drv_spi.h"
#include "pdm_array_core.h"
#include "sysctl_clk.h"

#define DBG_TAG "pdm_array"
#define DBG_LVL DBG_WARNING
#include <rtdbg.h>

enum {
    PA_OP_REG_READ  = 0x20,
    PA_OP_REG_WRITE = 0x21,
    PA_OP_PCM_BURST = 0x6b,
};

struct command {
    rt_uint8_t op;
    rt_uint8_t arg_bits;
    rt_uint8_t lines;  /* command and argument lines */
    rt_uint8_t dummy;  /* dummy cycles */
    rt_uint32_t arg;
};

static int result_errno(rt_uint8_t result)
{
    switch (result) {
    case PA_RES_REJECTED:
        return -EIO;
    case PA_RES_BAD_ADDRESS:
    case PA_RES_BAD_ACCESS:
    case PA_RES_BAD_VALUE:
        return -EINVAL;
    case PA_RES_RUNNING:
        return -EBUSY;
    case PA_RES_TIMEOUT:
        return -ETIMEDOUT;
    default:
        return -EPROTO;
    }
}

static int transfer(struct pdm_array *pa, const struct command *cmd, rt_uint8_t *rx, rt_size_t len)
{
    struct rt_qspi_message msg;

    rt_memset(&msg, 0, sizeof(msg));
    msg.parent.recv_buf = rx;
    msg.parent.length = len;
    msg.parent.cs_take = 1;
    msg.parent.cs_release = 1;
    msg.instruction.content = cmd->op;
    msg.instruction.size = 8;
    msg.instruction.qspi_lines = cmd->lines;
    msg.address.content = cmd->arg;
    msg.address.size = cmd->arg_bits;
    msg.address.qspi_lines = cmd->lines;
    msg.dummy_cycles = cmd->dummy;
    msg.qspi_data_lines = 4;

    if (rt_qspi_transfer_message(&pa->spi, &msg) != len) {
        LOG_E("opcode 0x%02x argument 0x%x: transfer failed", cmd->op, cmd->arg);
        return -EIO;
    }
    return 0;
}

/* Nothing is retried: a burst frees each frame as it is sent, so a
 * corrupted reply means lost frames, and the link must be fixed. */
static int check(const struct command *cmd, rt_uint8_t result)
{
    int ret;

    if (result == PA_RES_OK)
        return 0;
    ret = result_errno(result);
    if (ret == -EPROTO && result == 0xff)
        /* Nothing drove IO0-IO3. */
        LOG_E("opcode 0x%02x argument 0x%x: no reply; is the FPGA configured, out of reset and wired?",
              cmd->op, cmd->arg);
    else if (ret == -EPROTO)
        /* Typically the reply shifted by a nibble (0x?0 or 0x0?): the host
         * samples IO0-IO3 too close to the FPGA's output transition. */
        LOG_E("opcode 0x%02x argument 0x%x: corrupted reply 0x%02x; tune the bus RX sample delay or lower SCK",
              cmd->op, cmd->arg, result);
    else if (ret == -ETIMEDOUT)
        LOG_E("opcode 0x%02x argument 0x%x: result 0xe6, the register bridge needs more dummy cycles",
              cmd->op, cmd->arg);
    else
        LOG_E("opcode 0x%02x argument 0x%x: result 0x%02x", cmd->op, cmd->arg, result);
    return ret;
}

static int command(struct pdm_array *pa, const struct command *cmd, rt_uint8_t *rx, rt_size_t len)
{
    int ret = transfer(pa, cmd, rx, len);

    return ret ? ret : check(cmd, rx[0]);
}

int pdm_array_reg_read(struct pdm_array *pa, rt_uint8_t reg, rt_uint32_t *value)
{
    const struct command cmd = {PA_OP_REG_READ, 8, pa->cmd_lines, pa->reg_dummy, reg};
    rt_uint8_t rx[3]; /* result, value high byte, value low byte */
    int ret = command(pa, &cmd, rx, sizeof(rx));

    if (!ret)
        *value = (rt_uint32_t)rx[1] << 8 | rx[2];
    return ret;
}

int pdm_array_reg_write(struct pdm_array *pa, rt_uint8_t reg, rt_uint32_t value)
{
    const struct command cmd = {PA_OP_REG_WRITE, 24, pa->cmd_lines, pa->reg_dummy,
                                (rt_uint32_t)reg << 16 | (value & 0xffff)};
    rt_uint8_t result;

    return command(pa, &cmd, &result, 1);
}

/* The FPGA commits a write once its argument is in, whatever the dummy
 * cycles; only the reply needs matching link settings. */
void pdm_array_reg_write_blind(struct pdm_array *pa, rt_uint8_t reg, rt_uint32_t value, rt_uint8_t lines)
{
    const struct command cmd = {PA_OP_REG_WRITE, 24, lines, PA_DUMMY_CYCLES,
                                (rt_uint32_t)reg << 16 | (value & 0xffff)};
    rt_uint8_t result;

    transfer(pa, &cmd, &result, 1);
}

int pdm_array_burst_read(struct pdm_array *pa, rt_uint32_t frames, rt_uint8_t *buf, rt_uint32_t *level)
{
    const struct command cmd = {PA_OP_PCM_BURST, 16, pa->cmd_lines, PA_DUMMY_CYCLES, frames};
    rt_size_t len = PA_BURST_REPLY + (rt_size_t)frames * pa->wire_bytes;
    int ret;

    /* Result, LEVEL[15:8], LEVEL[7:0]. PA_RES_REJECTED (asked for more than
     * the FIFO holds) is an answer here, not a failure. */
    if ((ret = transfer(pa, &cmd, buf, len)))
        return ret;
    *level = (rt_uint32_t)buf[1] << 8 | buf[2];
    return buf[0] == PA_RES_REJECTED ? -EAGAIN : check(&cmd, buf[0]);
}

/* drv_spi moves at most DW_SSI_MAX_XFER_FRAMES data frames per
 * transaction, and ours are bytes. */
rt_uint32_t pdm_array_bus_burst_limit(rt_uint32_t wire_bytes)
{
    return (DW_SSI_MAX_XFER_FRAMES - PA_BURST_REPLY) / wire_bytes;
}

/* The SSI clock as drv_spi reads it when it sets SCK, and its divisor. */
static rt_uint32_t sck_divisor(struct pdm_array *pa, rt_uint32_t hz, rt_uint32_t *ssi_hz)
{
    rt_uint32_t div = 2;

    *ssi_hz = sysctl_clk_get_leaf_freq((sysctl_clk_node_e)pa->ssi_clock);
    while ((*ssi_hz + div / 2) / div > hz)
        div += 2;
    return div;
}

rt_uint32_t pdm_array_bus_sck(struct pdm_array *pa, rt_uint32_t hz)
{
    rt_uint32_t ssi_hz, div = sck_divisor(pa, hz, &ssi_hz);

    return (ssi_hz + div / 2) / div;
}

int pdm_array_bus_speed(struct pdm_array *pa, rt_uint32_t hz)
{
    struct rt_qspi_configuration cfg;
    rt_uint32_t ssi_hz, div = sck_divisor(pa, hz, &ssi_hz);
    rt_err_t ret;

    rt_memset(&cfg, 0, sizeof(cfg));
    cfg.parent.mode = RT_SPI_MODE_0 | RT_SPI_MSB;
    cfg.parent.data_width = 8;
    /* drv_spi takes the smallest even divisor whose rate does not exceed
     * max_hz, so ask for this divisor's rate rounded up. */
    cfg.parent.max_hz = (ssi_hz + div - 1) / div;
    cfg.parent.soft_cs = 0x80 | pa->cs_pin;
    cfg.qspi_dl_width = 4;
    ret = rt_qspi_configure(&pa->spi, &cfg);
    if (ret != RT_EOK) {
        LOG_E("cannot set SCK to %u Hz (%d)", hz, ret);
        return -EIO;
    }
    pa->info.sck_hz = (ssi_hz + div / 2) / div;
    return 0;
}

rt_err_t pdm_array_bus_attach(struct pdm_array *pa, const struct pdm_array_config *config)
{
    /* drv_spi's buses and their SSI clocks. */
    static const struct {
        const char *bus;
        sysctl_clk_node_e clock;
    } ssi[] = {{"spi0", SYSCTL_CLK_SSI0_CLK}, {"spi1", SYSCTL_CLK_SSI1_CLK}, {"spi2", SYSCTL_CLK_SSI2_CLK}};
    rt_err_t ret;

    pa->ssi_clock = -1;
    for (rt_size_t i = 0; i < sizeof(ssi) / sizeof(ssi[0]); i++)
        if (!rt_strcmp(config->bus, ssi[i].bus))
            pa->ssi_clock = ssi[i].clock;
    if (pa->ssi_clock < 0 || !sysctl_clk_get_leaf_freq((sysctl_clk_node_e)pa->ssi_clock)) {
        LOG_E("%s: no SSI clock known for this bus", config->bus);
        return -RT_EINVAL;
    }

    /* Hold CS# high until drv_spi drives it as the software chip select. */
    kd_pin_mode(config->cs_pin, GPIO_DM_OUTPUT);
    kd_pin_write(config->cs_pin, GPIO_PV_HIGH);

    ret = rt_spi_bus_attach_device(&pa->spi.parent, config->spi_device, config->bus, pa);
    if (ret != RT_EOK) {
        LOG_E("cannot attach %s to %s (%d)", config->spi_device, config->bus, ret);
        return ret;
    }
    pa->spi_attached = RT_TRUE;
    if (!(pa->spi.parent.bus->mode & RT_SPI_BUS_MODE_QSPI)) {
        LOG_E("%s is not a QSPI bus", config->bus);
        return -RT_EINVAL;
    }

    /* Identification sets the link speed. */
    return pdm_array_bus_speed(pa, config->max_hz < PA_SAFE_HZ ? config->max_hz : PA_SAFE_HZ) ? -RT_EIO : RT_EOK;
}

void pdm_array_bus_detach(struct pdm_array *pa)
{
    if (pa->spi_attached) {
        rt_device_unregister(&pa->spi.parent.parent);
        pa->spi_attached = RT_FALSE;
    }
}
