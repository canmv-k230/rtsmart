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

#include "regulator.h"

#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))

/* SD1 (mmc1) I/O rail voltage switch.
 *
 * Hardware: SDVOLCTL (GPIO49) drives a TPS2116 power mux that selects VCC_SD
 * (the supply and pull-ups of the MMC1 data bank, bank2 / IO26-37):
 *     GPIO49 = 0 -> VCC_SD 1.8 V ,  GPIO49 = 1 -> VCC_SD 3.3 V
 * The select GPIO is low -> volts[0], high -> volts[1]. (The voltages in
 * .volts are the VCC_SD rail, NOT GPIO49's own level.)
 *
 * Note GPIO49 is in bank3 (IO38-49), a 1.8 V pad bank (U-Boot bank3 MSC =
 * 1V8), so its logic-high level is 1.8 V; the external pull is to VCC_1V8.
 * That 1.8 V high still selects the TPS2116's 3.3 V output (verified on HW).
 *
 * At boot the MMC1 data pads (bank2 / IO26-37) come up at 3.3 V (OTP
 * sdio1_iomux_msc = 0 and U-Boot bank2 MSC = 3V3), and the pull to VCC_1V8
 * holds GPIO49 high, so VCC_SD defaults to 3.3 V. The gpio rail claims GPIO49
 * at that level, so registering does not glitch it.
 */
static const struct regulator_gpio_data sd1_vqmmc_rail_data = {
    .enable_pin = -1,                     /* VCC_SD has no separate enable */
    .enable_active_low = false,
    .select_pin = 49,                     /* SDVOLCTL */
    .volts = { 1800000, 3300000 },        /* low -> 1.8 V, high -> 3.3 V */
};

/* The vqmmc handed to mmc1: switches the bank-2 pad voltage mode (MSC) of
 * IO26-37 together with the external VCC_SD rail above, in the safe order
 * (rail down before pads to 1.8 V; pads up before rail to 3.3 V). */
static const struct regulator_k230_iobank_data sd1_vqmmc_data = {
    .bank = K230_IOBANK_IO26_37,
    .supply = "sd1_vqmmc_rail",
    .fall_us = 5000,                      /* TPS2116 + output-cap fall to 1.8 V */
};

static const struct regulator_config board_regulators[] = {
    {
        /* External VCC_SD rail (listed first so the iobank can get it). */
        .name = "sd1_vqmmc_rail",
        .driver = &regulator_gpio_driver,
        .min_uv = 1800000,
        .max_uv = 3300000,
        /* Settle after the rail rises to 3.3 V (TPS2116 + output-cap charge);
         * the fall to 1.8 V is covered by the iobank's fall_us. */
        .settle_us = 1000,
        .data = &sd1_vqmmc_rail_data,
    },
    {
        /* RT_SDIO1_VQMMC: pad MSC + external rail together. */
        .name = "sd1_vqmmc",
        .driver = &regulator_k230_iobank_driver,
        .min_uv = 1800000,
        .max_uv = 3300000,
        .data = &sd1_vqmmc_data,
    },
};

const struct regulator_config *board_regulator_configs(unsigned int *count)
{
    *count = ARRAY_SIZE(board_regulators);
    return board_regulators;
}
