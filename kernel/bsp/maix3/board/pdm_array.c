#include <rtthread.h>
#include <rtdevice.h>

#ifdef BSP_USING_PDM_ARRAY
#include "drv_fpioa.h"
#include "pdm_array.h"

#ifdef BSP_PDM_ARRAY_ON_QSPI0
#define PDM_ARRAY_BUS "spi1"
static const fpioa_func_t bus_funcs[] = {QSPI0_CLK, QSPI0_D0, QSPI0_D1, QSPI0_D2, QSPI0_D3};
#else
#define PDM_ARRAY_BUS "spi2"
static const fpioa_func_t bus_funcs[] = {QSPI1_CLK, QSPI1_D0, QSPI1_D1, QSPI1_D2, QSPI1_D3};
#endif

static const int bus_pins[] = {
    BSP_PDM_ARRAY_SCK_PIN, BSP_PDM_ARRAY_IO0_PIN, BSP_PDM_ARRAY_IO1_PIN,
    BSP_PDM_ARRAY_IO2_PIN, BSP_PDM_ARRAY_IO3_PIN,
};

static const struct pdm_array_config pdm_config = {
    .bus = PDM_ARRAY_BUS,
    .spi_device = "pdm_array_spi",
    .name = "pdm_array0",
    .cs_pin = BSP_PDM_ARRAY_CS_PIN,
    .irq_pin = BSP_PDM_ARRAY_IRQ_PIN,
    .reset_pin = BSP_PDM_ARRAY_RESET_PIN,
    .max_hz = BSP_PDM_ARRAY_MAX_HZ,
    .buffer_ms = BSP_PDM_ARRAY_BUFFER_MS,
};

static int board_pdm_array_init(void)
{
    const int gpio_pins[] = {BSP_PDM_ARRAY_CS_PIN, BSP_PDM_ARRAY_IRQ_PIN, BSP_PDM_ARRAY_RESET_PIN};
    int all[8];
    rt_size_t count = 0;

    for (rt_size_t i = 0; i < sizeof(bus_pins) / sizeof(bus_pins[0]); i++)
        all[count++] = bus_pins[i];
    for (rt_size_t i = 0; i < sizeof(gpio_pins) / sizeof(gpio_pins[0]); i++)
        if (gpio_pins[i] >= 0)
            all[count++] = gpio_pins[i];
    for (rt_size_t i = 0; i < count; i++) {
        for (rt_size_t j = i + 1; j < count; j++) {
            if (all[i] == all[j]) {
                rt_kprintf("PDM array: GPIO%d is assigned twice\n", all[i]);
                return -RT_EINVAL;
            }
        }
    }

    for (rt_size_t i = 0; i < sizeof(bus_pins) / sizeof(bus_pins[0]); i++) {
        if (drv_fpioa_set_pin_func(bus_pins[i], bus_funcs[i]) != 0) {
            rt_kprintf("PDM array: cannot route GPIO%d to %s\n", bus_pins[i], PDM_ARRAY_BUS);
            return -RT_EINVAL;
        }
    }
    for (rt_size_t i = 0; i < sizeof(gpio_pins) / sizeof(gpio_pins[0]); i++) {
        if (gpio_pins[i] >= 0 && drv_fpioa_set_pin_func(gpio_pins[i], (fpioa_func_t)(GPIO0 + gpio_pins[i])) != 0) {
            rt_kprintf("PDM array: cannot route GPIO%d as GPIO\n", gpio_pins[i]);
            return -RT_EINVAL;
        }
    }

    return pdm_array_attach(&pdm_config) ? RT_EOK : -RT_EIO;
}
INIT_COMPONENT_EXPORT(board_pdm_array_init);
#endif
