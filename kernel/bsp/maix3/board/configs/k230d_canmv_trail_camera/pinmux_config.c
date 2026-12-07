/* Copyright (c) 2026, Canaan Bright Sight Co., Ltd
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 * 1. Redistributions of source code must retain the above copyright
 * notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 * notice, this list of conditions and the following disclaimer in the
 * documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND
 * CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
 * INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
 * NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/*
 * NOTE: This file mirrors the U-Boot IOMUX in
 *   src/uboot/uboot/arch/riscv/dts/k230d_canmv_trail_camera.dts
 * It is only compiled when CONFIG_RT_BOARD_ENABLE_PINMUX (or
 * PIN_INIT_SEQUENCE) is enabled in rtsmart-menuconfig. On this board that
 * option is OFF, so U-Boot's DTS is the single source of truth for pinmux;
 * keep the two in sync if you ever enable it.
 */

#include "drv_fpioa.h"

/* Bank voltages MUST match the U-Boot DTS BANK_VOLTAGE_* defines (and the
 * board VDDIO rails). Wrong voltage can damage the chip. */
#define VOL_BANK_IO0_1     BANK_VOL_1V8_MSC
#define VOL_BANK0_IO2_13   BANK_VOL_3V3_MSC
#define VOL_BANK1_IO14_25  BANK_VOL_1V8_MSC
#define VOL_BANK2_IO26_37  BANK_VOL_3V3_MSC
#define VOL_BANK3_IO38_49  BANK_VOL_1V8_MSC
#define VOL_BANK4_IO50_61  BANK_VOL_1V8_MSC
#define VOL_BANK5_IO62_63  BANK_VOL_1V8_MSC

/* clang-format off */
const board_pinmux_cfg_t board_pinmux_cfg[FPIOA_PIN_MAX_NUM] = {

    /* BOOT IO */
    [0 ] = PINMUX_CFG(1, VOL_BANK_IO0_1, 1, 0, 0, 0, 0, 1), // BOOT0
    [1 ] = PINMUX_CFG(1, VOL_BANK_IO0_1, 1, 0, 0, 0, 0, 1), // BOOT1

    /* BANK0 */
    [2 ] = PINMUX_CFG(0, VOL_BANK0_IO2_13, 1, 1, 0, 0, 7, 1), // GPIO2
    [3 ] = PINMUX_CFG(0, VOL_BANK0_IO2_13, 0, 0, 0, 0, 0, 0), // GPIO3
    [4 ] = PINMUX_CFG(0, VOL_BANK0_IO2_13, 0, 0, 0, 0, 0, 0), // GPIO4
    [5 ] = PINMUX_CFG(0, VOL_BANK0_IO2_13, 0, 0, 0, 0, 0, 0), // GPIO5
    [6 ] = PINMUX_CFG(0, VOL_BANK0_IO2_13, 0, 0, 0, 0, 0, 0), // NC
    [7 ] = PINMUX_CFG(0, VOL_BANK0_IO2_13, 1, 1, 0, 0, 7, 1), // GPIO7
    [8 ] = PINMUX_CFG(0, VOL_BANK0_IO2_13, 1, 1, 0, 0, 7, 1), // GPIO8
    [9 ] = PINMUX_CFG(0, 0, 0, 0, 0, 0, 7, 1), // GPIO9 (drop, not on K230D)
    [10] = PINMUX_CFG(0, VOL_BANK0_IO2_13, 1, 1, 0, 0, 7, 1), // GPIO10
    [11] = PINMUX_CFG(0, VOL_BANK0_IO2_13, 0, 0, 0, 0, 0, 0), // GPIO11
    [12] = PINMUX_CFG(0, VOL_BANK0_IO2_13, 1, 1, 0, 0, 7, 1), // GPIO12
    [13] = PINMUX_CFG(0, VOL_BANK0_IO2_13, 0, 0, 0, 0, 0, 0), // NC

    /* BANK1 */
    [14] = PINMUX_CFG(1, VOL_BANK1_IO14_25, 0, 1, 1, 0, 7, 0), // OSPI_CS
    [15] = PINMUX_CFG(1, VOL_BANK1_IO14_25, 0, 1, 0, 0, 7, 0), // OSPI_CLK
    [16] = PINMUX_CFG(1, VOL_BANK1_IO14_25, 1, 1, 0, 0, 7, 1), // OSPI_D0
    [17] = PINMUX_CFG(1, VOL_BANK1_IO14_25, 1, 1, 0, 0, 7, 1), // OSPI_D1
    [18] = PINMUX_CFG(1, VOL_BANK1_IO14_25, 1, 1, 0, 0, 7, 1), // OSPI_D2
    [19] = PINMUX_CFG(1, VOL_BANK1_IO14_25, 1, 1, 0, 0, 7, 1), // OSPI_D3
    [20] = PINMUX_CFG(0, VOL_BANK1_IO14_25, 0, 0, 0, 0, 0, 0), // GPIO20
    [21] = PINMUX_CFG(0, VOL_BANK1_IO14_25, 0, 0, 0, 0, 0, 0), // GPIO21
    [22] = PINMUX_CFG(0, VOL_BANK1_IO14_25, 0, 0, 0, 0, 0, 0), // GPIO22
    [23] = PINMUX_CFG(0, VOL_BANK1_IO14_25, 0, 0, 0, 0, 0, 0), // NC
    [24] = PINMUX_CFG(0, VOL_BANK1_IO14_25, 1, 1, 0, 0, 7, 1), // GPIO24
    [25] = PINMUX_CFG(0, VOL_BANK1_IO14_25, 0, 0, 0, 0, 0, 0), // GPIO25

    /* BANK2 */
    [26] = PINMUX_CFG(1, VOL_BANK2_IO26_37, 0, 1, 0, 0, 7, 0), // MMC1_CLK
    [27] = PINMUX_CFG(1, VOL_BANK2_IO26_37, 1, 1, 1, 0, 7, 1), // MMC1_CMD
    [28] = PINMUX_CFG(1, VOL_BANK2_IO26_37, 1, 1, 1, 0, 7, 1), // MMC1_D0
    [29] = PINMUX_CFG(1, VOL_BANK2_IO26_37, 1, 1, 1, 0, 7, 1), // MMC1_D1
    [30] = PINMUX_CFG(1, VOL_BANK2_IO26_37, 1, 1, 1, 0, 7, 1), // MMC1_D2
    [31] = PINMUX_CFG(1, VOL_BANK2_IO26_37, 1, 1, 1, 0, 7, 1), // MMC1_D3
    [32] = PINMUX_CFG(0, VOL_BANK2_IO26_37, 0, 0, 0, 0, 0, 0), // NC
    [33] = PINMUX_CFG(0, VOL_BANK2_IO26_37, 0, 0, 0, 0, 0, 0), // NC
    [34] = PINMUX_CFG(0, VOL_BANK2_IO26_37, 0, 0, 0, 0, 0, 0), // NC
    [35] = PINMUX_CFG(0, VOL_BANK2_IO26_37, 0, 0, 0, 0, 0, 0), // NC
    [36] = PINMUX_CFG(0, VOL_BANK2_IO26_37, 0, 0, 0, 0, 0, 0), // NC
    [37] = PINMUX_CFG(0, VOL_BANK2_IO26_37, 0, 0, 0, 0, 0, 0), // NC

    /* BANK3 */
    [38] = PINMUX_CFG(1, VOL_BANK3_IO38_49, 0, 1, 0, 0, 7, 0), // UART0_TXD
    [39] = PINMUX_CFG(1, VOL_BANK3_IO38_49, 1, 0, 0, 0, 0, 1), // UART0_RXD
    [40] = PINMUX_CFG(2, VOL_BANK3_IO38_49, 1, 1, 0, 0, 7, 1), // IIC1_SCL
    [41] = PINMUX_CFG(2, VOL_BANK3_IO38_49, 1, 1, 0, 0, 7, 1), // IIC1_SDA
    [42] = PINMUX_CFG(0, 0, 0, 0, 0, 0, 7, 1), // GPIO42 (drop, not on K230D)
    [43] = PINMUX_CFG(0, 0, 0, 0, 0, 0, 7, 1), // GPIO43 (drop, not on K230D)
    [44] = PINMUX_CFG(1, VOL_BANK3_IO38_49, 0, 1, 0, 0, 7, 0), // UART2_TXD
    [45] = PINMUX_CFG(1, VOL_BANK3_IO38_49, 1, 0, 0, 0, 0, 1), // UART2_RXD
    [46] = PINMUX_CFG(0, 0, 0, 0, 0, 0, 7, 1), // GPIO46 (drop, not on K230D)
    [47] = PINMUX_CFG(0, 0, 0, 0, 0, 0, 7, 1), // GPIO47 (drop, not on K230D)
    [48] = PINMUX_CFG(0, VOL_BANK3_IO38_49, 0, 0, 0, 0, 0, 0), // NC
    [49] = PINMUX_CFG(0, VOL_BANK3_IO38_49, 0, 0, 0, 0, 0, 0), // GPIO49

    /* BANK4 */
    [50] = PINMUX_CFG(0, VOL_BANK4_IO50_61, 0, 0, 0, 0, 7, 1), // GPIO50 (drop, not on K230D)
    [51] = PINMUX_CFG(0, VOL_BANK4_IO50_61, 0, 0, 0, 0, 7, 1), // GPIO51 (drop, not on K230D)
    [52] = PINMUX_CFG(0, VOL_BANK4_IO50_61, 0, 0, 0, 0, 7, 1), // GPIO52 (drop, not on K230D)
    [53] = PINMUX_CFG(0, VOL_BANK4_IO50_61, 0, 0, 0, 0, 7, 1), // GPIO53 (drop, not on K230D)
    [54] = PINMUX_CFG(0, VOL_BANK4_IO50_61, 0, 0, 0, 0, 7, 1), // GPIO54 (drop, not on K230D)
    [55] = PINMUX_CFG(0, VOL_BANK4_IO50_61, 0, 0, 0, 0, 7, 1), // GPIO55 (drop, not on K230D)
    [56] = PINMUX_CFG(0, VOL_BANK4_IO50_61, 0, 0, 0, 0, 7, 1), // GPIO56 (drop, not on K230D)
    [57] = PINMUX_CFG(0, VOL_BANK4_IO50_61, 0, 0, 0, 0, 7, 1), // GPIO57 (drop, not on K230D)
    [58] = PINMUX_CFG(0, VOL_BANK4_IO50_61, 0, 0, 0, 0, 7, 1), // GPIO58 (drop, not on K230D)
    [59] = PINMUX_CFG(0, VOL_BANK4_IO50_61, 0, 0, 0, 0, 0, 0), // GPIO59
    [60] = PINMUX_CFG(0, VOL_BANK4_IO50_61, 0, 0, 0, 0, 0, 0), // NC
    [61] = PINMUX_CFG(0, VOL_BANK4_IO50_61, 0, 0, 0, 0, 0, 0), // NC

    /* BANK5 */
    [62] = PINMUX_CFG(0, VOL_BANK5_IO62_63, 0, 0, 0, 0, 0, 0), // NC
    [63] = PINMUX_CFG(0, VOL_BANK5_IO62_63, 1, 1, 0, 0, 7, 1), // GPIO63

#if FPIOA_PIN_MAX_NUM > 64
    /* PMU IO */
    [64] = PMU_GPIO(GPIO64),
    [65] = PMU_GPIO(GPIO65),
    [66] = PMU_GPIO(GPIO66),
    [67] = PMU_GPIO(GPIO67),
    [68] = PMU_GPIO(GPIO68),
    [69] = PMU_GPIO(GPIO69),
    [70] = PMU_GPIO(GPIO70),
    [71] = PMU_GPIO(GPIO71),
#endif
};
/* clang-format on */

static inline __attribute__((always_inline)) void board_specific_pin_init_sequence() { }
