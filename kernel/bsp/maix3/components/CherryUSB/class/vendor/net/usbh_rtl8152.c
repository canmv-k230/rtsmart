/*
 * Copyright (c) 2024, sakumisu
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <rtthread.h>

#include "usbh_core.h"
#include "usbh_rtl8152.h"

#undef USB_DBG_TAG
#define USB_DBG_TAG "rtl8152"
#include "usb_log.h"

#define DEV_FORMAT "/dev/rtl8152"

#define CONFIG_USBHOST_RTL8152_ETH_MAX_RX_SEGSZE (16 * 1024)
#define CONFIG_USBHOST_RTL8152_ETH_MAX_SEGSZE    (2048)
#define VENDOR_ID_REALTEK                        0x0bda
#define PRODUCT_ID_RTL8152                       0x8152
#define VENDOR_ID_SR9900                         0x0fe6
#define PRODUCT_ID_SR9900                        0x9900

static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t
    g_rtl8152_rx_buffer[RTL8152_MAX_RX][CONFIG_USBHOST_RTL8152_ETH_MAX_RX_SEGSZE];
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t
    g_rtl8152_tx_buffer[RTL8152_MAX_TX][CONFIG_USBHOST_RTL8152_ETH_MAX_SEGSZE];
USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t g_rtl8152_buf[USB_ALIGN_UP(32, CONFIG_USB_ALIGN_SIZE)];

static struct usbh_rtl8152 g_rtl8152_class;
static usb_osal_mutex_t g_rtl8152_tx_mutex;
static usb_osal_mutex_t g_rtl8152_rx_mutex;
static usb_osal_sem_t g_rtl8152_tx_available;
static usb_osal_mq_t g_rtl8152_rx_queue;

struct rtl8152_tx_context {
    uint8_t index;
    bool busy;
};

struct rtl8152_rx_context {
    uint8_t index;
    volatile bool submitted;
    int status;
    uint32_t length;
};

static struct rtl8152_tx_context g_rtl8152_tx_context[RTL8152_MAX_TX];
static struct rtl8152_rx_context g_rtl8152_rx_context[RTL8152_MAX_RX];

#ifdef CHERRY_USB_RTL8152_STATS
struct rtl8152_stats {
    uint32_t tx_submitted;
    uint32_t tx_completed;
    uint32_t tx_errors;
    uint32_t tx_submit_errors;
    uint32_t tx_not_ready;
    int tx_last_submit_error;
    uint32_t phy_link_reads;
    uint32_t phy_link_errors;
    uint32_t phy_last_status;
    uint32_t phy_last_tick;
    uint32_t link_wait_ticks;
    uint32_t rx_submitted;
    uint32_t rx_completed;
    uint32_t rx_bytes;
    uint32_t rx_zero_length;
    uint32_t rx_errors;
    uint32_t rx_queue_drops;
    uint32_t rx_frames;
    uint32_t rx_crc_errors;
    uint32_t rx_descriptor_errors;
    uint32_t rx_pbuf_errors;
    uint32_t rx_input_errors;
    uint32_t rx_context_completed[RTL8152_MAX_RX];
};

static struct rtl8152_stats g_rtl8152_stats;
#define RTL8152_STAT(statement) ((void)(statement))
#else
#define RTL8152_STAT(statement) ((void)0)
#endif

static bool usbh_rtl8152_is_sr9900(struct usbh_rtl8152 *rtl8152_class)
{
    return rtl8152_class->hport &&
           rtl8152_class->hport->device_desc.idVendor == VENDOR_ID_SR9900 &&
           rtl8152_class->hport->device_desc.idProduct == PRODUCT_ID_SR9900;
}

static bool usbh_rtl8152_is_active(struct usbh_rtl8152 *rtl8152_class)
{
    return rtl8152_class->plug && !rtl8152_class->stop_requested &&
           rtl8152_class->hport && rtl8152_class->hport->connected &&
           !rtl8152_class->hport->connection_lost &&
           usbh_find_class_instance(DEV_FORMAT) == rtl8152_class;
}

static bool usbh_rtl8152_can_xmit(struct usbh_rtl8152 *rtl8152_class)
{
    return usbh_rtl8152_is_active(rtl8152_class) &&
           rtl8152_class->connect_status &&
           rtl8152_class->hport &&
           rtl8152_class->bulkout;
}

static void usbh_rtl8152_prepare_recovery(struct usbh_rtl8152 *rtl8152_class,
                                          bool device_alive);

static void usbh_rtl8152_kill_tx_urbs(struct usbh_rtl8152 *rtl8152_class);
static void usbh_rtl8152_kill_rx_urbs(struct usbh_rtl8152 *rtl8152_class);

static void usbh_rtl8152_release_tx(struct rtl8152_tx_context *context)
{
    bool busy;
    size_t flags;

    flags = usb_osal_enter_critical_section();
    busy = context->busy;
    context->busy = false;
    usb_osal_leave_critical_section(flags);

    if (busy)
        usb_osal_sem_give(g_rtl8152_tx_available);
}

static void usbh_rtl8152_tx_complete(void *arg, int nbytes)
{
    struct rtl8152_tx_context *context = arg;

    if (nbytes < 0) {
        RTL8152_STAT(g_rtl8152_stats.tx_errors++);
        if (usbh_rtl8152_is_active(&g_rtl8152_class)) {
            g_rtl8152_class.connect_status = false;
            usb_osal_mq_send(g_rtl8152_rx_queue, 0);
        }
    } else {
        RTL8152_STAT(g_rtl8152_stats.tx_completed++);
    }
    usbh_rtl8152_release_tx(context);
}

static void usbh_rtl8152_rx_complete(void *arg, int nbytes)
{
    struct rtl8152_rx_context *context = arg;

#ifdef CHERRY_USB_RTL8152_STATS
    g_rtl8152_stats.rx_completed++;
    g_rtl8152_stats.rx_context_completed[context->index]++;
    if (nbytes < 0) {
        g_rtl8152_stats.rx_errors++;
    } else if (nbytes == 0) {
        g_rtl8152_stats.rx_zero_length++;
    } else {
        g_rtl8152_stats.rx_bytes += (uint32_t)nbytes;
    }
#endif
    context->status = nbytes;
    context->length = nbytes > 0 ? (uint32_t)nbytes : 0;
    context->submitted = false;
    if (usb_osal_mq_send(g_rtl8152_rx_queue, (uintptr_t)context) < 0) {
        RTL8152_STAT(g_rtl8152_stats.rx_queue_drops++);
        USB_LOG_ERR("RTL8152 RX completion queue full\r\n");
    }
}

static int usbh_rtl8152_submit_rx(struct usbh_rtl8152 *rtl8152_class,
                                  struct rtl8152_rx_context *context,
                                  uint32_t transfer_size)
{
    struct usbh_urb *urb = &rtl8152_class->bulkin_urb[context->index];
    int ret;

    usb_osal_mutex_take(g_rtl8152_rx_mutex);
    if (!usbh_rtl8152_is_active(rtl8152_class) ||
        !rtl8152_class->hport || !rtl8152_class->bulkin) {
        usb_osal_mutex_give(g_rtl8152_rx_mutex);
        return -USB_ERR_NOTCONN;
    }

    /* RX is prepared before carrier is published to DHCP/TX. The RX
     * owner controls this lifecycle; connect_status only gates transmit. */
    context->submitted = true;
    usbh_bulk_urb_fill(urb,
                       rtl8152_class->hport,
                       rtl8152_class->bulkin,
                       g_rtl8152_rx_buffer[context->index],
                       transfer_size,
                       0,
                       usbh_rtl8152_rx_complete,
                       context);
    urb->transfer_flags = 0;
    ret = usbh_submit_urb(urb);
    if (ret < 0) {
        context->submitted = false;
    } else {
        RTL8152_STAT(g_rtl8152_stats.rx_submitted++);
    }
    usb_osal_mutex_give(g_rtl8152_rx_mutex);
    return ret;
}

static void usbh_rtl8152_kill_tx_urbs(struct usbh_rtl8152 *rtl8152_class)
{
    unsigned int i;

    for (i = 0; i < RTL8152_MAX_TX; i++) {
        if (g_rtl8152_tx_context[i].busy) {
            usbh_kill_urb(&rtl8152_class->bulkout_urb[i]);
            /* Cancellation is synchronous. Its callback has returned the TX
             * credit, unless the URB was never submitted: do it here then.
             * The caller holds the TX mutex, preventing reuse during cancel. */
            usbh_rtl8152_release_tx(&g_rtl8152_tx_context[i]);
        }
    }
}

static void usbh_rtl8152_kill_rx_urbs(struct usbh_rtl8152 *rtl8152_class)
{
    unsigned int i;

    if (g_rtl8152_rx_mutex == NULL) {
        return;
    }
    usb_osal_mutex_take(g_rtl8152_rx_mutex);
    for (i = 0; i < RTL8152_MAX_RX; i++) {
        if (g_rtl8152_rx_context[i].submitted) {
            usbh_kill_urb(&rtl8152_class->bulkin_urb[i]);
        }
    }
    usb_osal_mutex_give(g_rtl8152_rx_mutex);
}

#define RTL8152_REQ_GET_REGS 0x05
#define RTL8152_REQ_SET_REGS 0x05

#define BYTE_EN_DWORD      0xff
#define BYTE_EN_WORD       0x33
#define BYTE_EN_BYTE       0x11
#define BYTE_EN_SIX_BYTES  0x3f
#define BYTE_EN_START_MASK 0x0f
#define BYTE_EN_END_MASK   0xf0

#define MCU_TYPE_PLA 0x0100
#define MCU_TYPE_USB 0x0000

/* Define these values to match your device */
#define VENDOR_ID_REALTEK   0x0bda
#define VENDOR_ID_MICROSOFT 0x045e
#define VENDOR_ID_SAMSUNG   0x04e8
#define VENDOR_ID_LENOVO    0x17ef
#define VENDOR_ID_LINKSYS   0x13b1
#define VENDOR_ID_NVIDIA    0x0955
#define VENDOR_ID_TPLINK    0x2357
#define VENDOR_ID_DLINK     0x2001
#define VENDOR_ID_ASUS      0x0b05
#define R8152_PHY_ID 32

#define PLA_IDR              0xc000
#define PLA_RCR              0xc010
#define PLA_RCR1             0xc012
#define PLA_RMS              0xc016
#define PLA_RXFIFO_CTRL0     0xc0a0
#define PLA_RXFIFO_FULL      0xc0a2
#define PLA_RXFIFO_CTRL1     0xc0a4
#define PLA_RX_FIFO_FULL     0xc0a6
#define PLA_RXFIFO_CTRL2     0xc0a8
#define PLA_RX_FIFO_EMPTY    0xc0aa
#define PLA_DMY_REG0         0xc0b0
#define PLA_FMC              0xc0b4
#define PLA_CFG_WOL          0xc0b6
#define PLA_TEREDO_CFG       0xc0bc
#define PLA_TEREDO_WAKE_BASE 0xc0c4
#define PLA_MAR              0xcd00
#define PLA_BACKUP           0xd000
#define PLA_BDC_CR           0xd1a0
#define PLA_TEREDO_TIMER     0xd2cc
#define PLA_REALWOW_TIMER    0xd2e8
#define PLA_UPHY_TIMER       0xd388
#define PLA_SUSPEND_FLAG     0xd38a
#define PLA_INDICATE_FALG    0xd38c
#define PLA_MACDBG_PRE       0xd38c /* RTL_VER_04 only */
#define PLA_MACDBG_POST      0xd38e /* RTL_VER_04 only */
#define PLA_EXTRA_STATUS     0xd398
#define PLA_GPHY_CTRL        0xd3ae
#define PLA_POL_GPIO_CTRL    0xdc6a
#define PLA_EFUSE_DATA       0xdd00
#define PLA_EFUSE_CMD        0xdd02
#define PLA_LEDSEL           0xdd90
#define PLA_LED_FEATURE      0xdd92
#define PLA_PHYAR            0xde00
#define PLA_BOOT_CTRL        0xe004
#define PLA_LWAKE_CTRL_REG   0xe007
#define PLA_GPHY_INTR_IMR    0xe022
#define PLA_EEE_CR           0xe040
#define PLA_EEE_TXTWSYS      0xe04c
#define PLA_EEE_TXTWSYS_2P5G 0xe058
#define PLA_EEEP_CR          0xe080
#define PLA_MAC_PWR_CTRL     0xe0c0
#define PLA_MAC_PWR_CTRL2    0xe0ca
#define PLA_MAC_PWR_CTRL3    0xe0cc
#define PLA_MAC_PWR_CTRL4    0xe0ce
#define PLA_WDT6_CTRL        0xe428
#define PLA_TCR0             0xe610
#define PLA_TCR1             0xe612
#define PLA_MTPS             0xe615
#define PLA_TXFIFO_CTRL      0xe618
#define PLA_TXFIFO_FULL      0xe61a
#define PLA_RSTTALLY         0xe800
#define PLA_CR               0xe813
#define PLA_CRWECR           0xe81c
#define PLA_CONFIG12         0xe81e /* CONFIG1, CONFIG2 */
#define PLA_CONFIG34         0xe820 /* CONFIG3, CONFIG4 */
#define PLA_CONFIG5          0xe822
#define PLA_PHY_PWR          0xe84c
#define PLA_OOB_CTRL         0xe84f
#define PLA_CPCR             0xe854
#define PLA_MISC_0           0xe858
#define PLA_MISC_1           0xe85a
#define PLA_OCP_GPHY_BASE    0xe86c
#define PLA_TALLYCNT         0xe890
#define PLA_SFF_STS_7        0xe8de
#define PLA_PHYSTATUS        0xe908
#define PLA_CONFIG6          0xe90a /* CONFIG6 */
#define PLA_USB_CFG          0xe952
#define PLA_BP_BA            0xfc26
#define PLA_BP_0             0xfc28
#define PLA_BP_1             0xfc2a
#define PLA_BP_2             0xfc2c
#define PLA_BP_3             0xfc2e
#define PLA_BP_4             0xfc30
#define PLA_BP_5             0xfc32
#define PLA_BP_6             0xfc34
#define PLA_BP_7             0xfc36
#define PLA_BP_EN            0xfc38

#define USB_USB2PHY           0xb41e
#define USB_SSPHYLINK1        0xb426
#define USB_SSPHYLINK2        0xb428
#define USB_L1_CTRL           0xb45e
#define USB_U2P3_CTRL         0xb460
#define USB_CSR_DUMMY1        0xb464
#define USB_CSR_DUMMY2        0xb466
#define USB_DEV_STAT          0xb808
#define USB_CONNECT_TIMER     0xcbf8
#define USB_MSC_TIMER         0xcbfc
#define USB_BURST_SIZE        0xcfc0
#define USB_FW_FIX_EN0        0xcfca
#define USB_FW_FIX_EN1        0xcfcc
#define USB_LPM_CONFIG        0xcfd8
#define USB_ECM_OPTION        0xcfee
#define USB_CSTMR             0xcfef /* RTL8153A */
#define USB_MISC_2            0xcfff
#define USB_ECM_OP            0xd26b
#define USB_GPHY_CTRL         0xd284
#define USB_SPEED_OPTION      0xd32a
#define USB_FW_CTRL           0xd334 /* RTL8153B */
#define USB_FC_TIMER          0xd340
#define USB_USB_CTRL          0xd406
#define USB_PHY_CTRL          0xd408
#define USB_TX_AGG            0xd40a
#define USB_RX_BUF_TH         0xd40c
#define USB_USB_TIMER         0xd428
#define USB_RX_EARLY_TIMEOUT  0xd42c
#define USB_RX_EARLY_SIZE     0xd42e
#define USB_PM_CTRL_STATUS    0xd432 /* RTL8153A */
#define USB_RX_EXTRA_AGGR_TMR 0xd432 /* RTL8153B */
#define USB_TX_DMA            0xd434
#define USB_UPT_RXDMA_OWN     0xd437
#define USB_UPHY3_MDCMDIO     0xd480
#define USB_TOLERANCE         0xd490
#define USB_LPM_CTRL          0xd41a
#define USB_BMU_RESET         0xd4b0
#define USB_BMU_CONFIG        0xd4b4
#define USB_U1U2_TIMER        0xd4da
#define USB_FW_TASK           0xd4e8 /* RTL8153B */
#define USB_RX_AGGR_NUM       0xd4ee
#define USB_UPS_CTRL          0xd800
#define USB_POWER_CUT         0xd80a
#define USB_MISC_0            0xd81a
#define USB_MISC_1            0xd81f
#define USB_AFE_CTRL2         0xd824
#define USB_UPHY_XTAL         0xd826
#define USB_UPS_CFG           0xd842
#define USB_UPS_FLAGS         0xd848
#define USB_WDT1_CTRL         0xe404
#define USB_WDT11_CTRL        0xe43c
#define USB_BP_BA             PLA_BP_BA
#define USB_BP_0              PLA_BP_0
#define USB_BP_1              PLA_BP_1
#define USB_BP_2              PLA_BP_2
#define USB_BP_3              PLA_BP_3
#define USB_BP_4              PLA_BP_4
#define USB_BP_5              PLA_BP_5
#define USB_BP_6              PLA_BP_6
#define USB_BP_7              PLA_BP_7
#define USB_BP_EN             PLA_BP_EN /* RTL8153A */
#define USB_BP_8              0xfc38    /* RTL8153B */
#define USB_BP_9              0xfc3a
#define USB_BP_10             0xfc3c
#define USB_BP_11             0xfc3e
#define USB_BP_12             0xfc40
#define USB_BP_13             0xfc42
#define USB_BP_14             0xfc44
#define USB_BP_15             0xfc46
#define USB_BP2_EN            0xfc48

/* OCP Registers */
#define OCP_ALDPS_CONFIG   0x2010
#define OCP_EEE_CONFIG1    0x2080
#define OCP_EEE_CONFIG2    0x2092
#define OCP_EEE_CONFIG3    0x2094
#define OCP_BASE_MII       0xa400
#define OCP_EEE_AR         0xa41a
#define OCP_EEE_DATA       0xa41c
#define OCP_PHY_STATUS     0xa420
#define OCP_INTR_EN        0xa424
#define OCP_NCTL_CFG       0xa42c
#define OCP_POWER_CFG      0xa430
#define OCP_EEE_CFG        0xa432
#define OCP_SRAM_ADDR      0xa436
#define OCP_SRAM_DATA      0xa438
#define OCP_DOWN_SPEED     0xa442
#define OCP_EEE_ABLE       0xa5c4
#define OCP_EEE_ADV        0xa5d0
#define OCP_EEE_LPABLE     0xa5d2
#define OCP_10GBT_CTRL     0xa5d4
#define OCP_10GBT_STAT     0xa5d6
#define OCP_EEE_ADV2       0xa6d4
#define OCP_PHY_STATE      0xa708 /* nway state for 8153 */
#define OCP_PHY_PATCH_STAT 0xb800
#define OCP_PHY_PATCH_CMD  0xb820
#define OCP_PHY_LOCK       0xb82e
#define OCP_ADC_IOFFSET    0xbcfc
#define OCP_ADC_CFG        0xbc06
#define OCP_SYSCLK_CFG     0xc416

/* SRAM Register */
#define SRAM_GREEN_CFG   0x8011
#define SRAM_LPF_CFG     0x8012
#define SRAM_GPHY_FW_VER 0x801e
#define SRAM_10M_AMP1    0x8080
#define SRAM_10M_AMP2    0x8082
#define SRAM_IMPEDANCE   0x8084
#define SRAM_PHY_LOCK    0xb82e

/* PLA_RCR */
#define RCR_AAP      0x00000001
#define RCR_APM      0x00000002
#define RCR_AM       0x00000004
#define RCR_AB       0x00000008
#define RCR_ACPT_ALL (RCR_AAP | RCR_APM | RCR_AM | RCR_AB)
#define SLOT_EN      BIT(11)

/* PLA_RCR1 */
#define OUTER_VLAN BIT(7)
#define INNER_VLAN BIT(6)

/* PLA_RXFIFO_CTRL0 */
#define RXFIFO_THR1_NORMAL 0x00080002
#define RXFIFO_THR1_OOB    0x01800003

/* PLA_RXFIFO_FULL */
#define RXFIFO_FULL_MASK 0xfff

/* PLA_RXFIFO_CTRL1 */
#define RXFIFO_THR2_FULL   0x00000060
#define RXFIFO_THR2_HIGH   0x00000038
#define RXFIFO_THR2_OOB    0x0000004a
#define RXFIFO_THR2_NORMAL 0x00a0

/* PLA_RXFIFO_CTRL2 */
#define RXFIFO_THR3_FULL   0x00000078
#define RXFIFO_THR3_HIGH   0x00000048
#define RXFIFO_THR3_OOB    0x0000005a
#define RXFIFO_THR3_NORMAL 0x0110

/* PLA_TXFIFO_CTRL */
#define TXFIFO_THR_NORMAL  0x00400008
#define TXFIFO_THR_NORMAL2 0x01000008

/* PLA_DMY_REG0 */
#define ECM_ALDPS 0x0002

/* PLA_FMC */
#define FMC_FCR_MCU_EN 0x0001

/* PLA_EEEP_CR */
#define EEEP_CR_EEEP_TX 0x0002

/* PLA_WDT6_CTRL */
#define WDT6_SET_MODE 0x0010

/* PLA_TCR0 */
#define TCR0_TX_EMPTY  0x0800
#define TCR0_AUTO_FIFO 0x0080

/* PLA_TCR1 */
#define VERSION_MASK 0x7cf0
#define IFG_MASK     (BIT(3) | BIT(9) | BIT(8))
#define IFG_144NS    BIT(9)
#define IFG_96NS     (BIT(9) | BIT(8))

/* PLA_MTPS */
#define MTPS_JUMBO   (12 * 1024 / 64)
#define MTPS_DEFAULT (6 * 1024 / 64)

/* PLA_RSTTALLY */
#define TALLY_RESET 0x0001

/* PLA_CR */
#define CR_RST 0x10
#define CR_RE  0x08
#define CR_TE  0x04

/* PLA_CRWECR */
#define CRWECR_NORAML 0x00
#define CRWECR_CONFIG 0xc0

/* PLA_OOB_CTRL */
#define NOW_IS_OOB      0x80
#define TXFIFO_EMPTY    0x20
#define RXFIFO_EMPTY    0x10
#define LINK_LIST_READY 0x02
#define DIS_MCU_CLROOB  0x01
#define FIFO_EMPTY      (TXFIFO_EMPTY | RXFIFO_EMPTY)

/* PLA_MISC_1 */
#define RXDY_GATED_EN 0x0008

/* PLA_SFF_STS_7 */
#define RE_INIT_LL  0x8000
#define MCU_BORW_EN 0x4000

/* PLA_CPCR */
#define FLOW_CTRL_EN BIT(0)
#define CPCR_RX_VLAN 0x0040

/* PLA_CFG_WOL */
#define MAGIC_EN 0x0001

/* PLA_TEREDO_CFG */
#define TEREDO_SEL           0x8000
#define TEREDO_WAKE_MASK     0x7f00
#define TEREDO_RS_EVENT_MASK 0x00fe
#define OOB_TEREDO_EN        0x0001

/* PLA_BDC_CR */
#define ALDPS_PROXY_MODE 0x0001

/* PLA_EFUSE_CMD */
#define EFUSE_READ_CMD   BIT(15)
#define EFUSE_DATA_BIT16 BIT(7)

/* PLA_CONFIG34 */
#define LINK_ON_WAKE_EN  0x0010
#define LINK_OFF_WAKE_EN 0x0008

/* PLA_CONFIG6 */
#define LANWAKE_CLR_EN BIT(0)

/* PLA_USB_CFG */
#define EN_XG_LIP BIT(1)
#define EN_G_LIP  BIT(2)

/* PLA_CONFIG5 */
#define BWF_EN      0x0040
#define MWF_EN      0x0020
#define UWF_EN      0x0010
#define LAN_WAKE_EN 0x0002

/* PLA_LED_FEATURE */
#define LED_MODE_MASK 0x0700

/* PLA_PHY_PWR */
#define TX_10M_IDLE_EN 0x0080
#define PFM_PWM_SWITCH 0x0040
#define TEST_IO_OFF    BIT(4)

/* PLA_MAC_PWR_CTRL */
#define D3_CLK_GATED_EN    0x00004000
#define MCU_CLK_RATIO      0x07010f07
#define MCU_CLK_RATIO_MASK 0x0f0f0f0f
#define ALDPS_SPDWN_RATIO  0x0f87

/* PLA_MAC_PWR_CTRL2 */
#define EEE_SPDWN_RATIO      0x8007
#define MAC_CLK_SPDWN_EN     BIT(15)
#define EEE_SPDWN_RATIO_MASK 0xff

/* PLA_MAC_PWR_CTRL3 */
#define PLA_MCU_SPDWN_EN   BIT(14)
#define PKT_AVAIL_SPDWN_EN 0x0100
#define SUSPEND_SPDWN_EN   0x0004
#define U1U2_SPDWN_EN      0x0002
#define L1_SPDWN_EN        0x0001

/* PLA_MAC_PWR_CTRL4 */
#define PWRSAVE_SPDWN_EN 0x1000
#define RXDV_SPDWN_EN    0x0800
#define TX10MIDLE_EN     0x0100
#define IDLE_SPDWN_EN    BIT(6)
#define TP100_SPDWN_EN   0x0020
#define TP500_SPDWN_EN   0x0010
#define TP1000_SPDWN_EN  0x0008
#define EEE_SPDWN_EN     0x0001

/* PLA_GPHY_INTR_IMR */
#define GPHY_STS_MSK      0x0001
#define SPEED_DOWN_MSK    0x0002
#define SPDWN_RXDV_MSK    0x0004
#define SPDWN_LINKCHG_MSK 0x0008

/* PLA_PHYAR */
#define PHYAR_FLAG 0x80000000

/* PLA_EEE_CR */
#define EEE_RX_EN 0x0001
#define EEE_TX_EN 0x0002

/* PLA_BOOT_CTRL */
#define AUTOLOAD_DONE 0x0002

/* PLA_LWAKE_CTRL_REG */
#define LANWAKE_PIN BIT(7)

/* PLA_SUSPEND_FLAG */
#define LINK_CHG_EVENT BIT(0)

/* PLA_INDICATE_FALG */
#define UPCOMING_RUNTIME_D3 BIT(0)

/* PLA_MACDBG_PRE and PLA_MACDBG_POST */
#define DEBUG_OE    BIT(0)
#define DEBUG_LTSSM 0x0082

/* PLA_EXTRA_STATUS */
#define CUR_LINK_OK      BIT(15)
#define U3P3_CHECK_EN    BIT(7) /* RTL_VER_05 only */
#define LINK_CHANGE_FLAG BIT(8)
#define POLL_LINK_CHG    BIT(0)

/* PLA_GPHY_CTRL */
#define GPHY_FLASH BIT(1)

/* PLA_POL_GPIO_CTRL */
#define DACK_DET_EN    BIT(15)
#define POL_GPHY_PATCH BIT(4)

/* USB_USB2PHY */
#define USB2PHY_SUSPEND 0x0001
#define USB2PHY_L1      0x0002

/* USB_SSPHYLINK1 */
#define DELAY_PHY_PWR_CHG BIT(1)

/* USB_SSPHYLINK2 */
#define pwd_dn_scale_mask 0x3ffe
#define pwd_dn_scale(x)   ((x) << 1)

/* USB_CSR_DUMMY1 */
#define DYNAMIC_BURST 0x0001

/* USB_CSR_DUMMY2 */
#define EP4_FULL_FC 0x0001

/* USB_DEV_STAT */
#define STAT_SPEED_MASK 0x0006
#define STAT_SPEED_HIGH 0x0000
#define STAT_SPEED_FULL 0x0002

/* USB_FW_FIX_EN0 */
#define FW_FIX_SUSPEND BIT(14)

/* USB_FW_FIX_EN1 */
#define FW_IP_RESET_EN BIT(9)

/* USB_LPM_CONFIG */
#define LPM_U1U2_EN BIT(0)

/* USB_TX_AGG */
#define TX_AGG_MAX_THRESHOLD 0x03

/* USB_RX_BUF_TH */
#define RX_THR_SUPPER 0x0c350180
#define RX_THR_HIGH   0x7a120180
#define RX_THR_SLOW   0xffff0180
#define RX_THR_B      0x00010001

/* USB_TX_DMA */
#define TEST_MODE_DISABLE 0x00000001
#define TX_SIZE_ADJUST1   0x00000100

/* USB_BMU_RESET */
#define BMU_RESET_EP_IN  0x01
#define BMU_RESET_EP_OUT 0x02

/* USB_BMU_CONFIG */
#define ACT_ODMA BIT(1)

/* USB_UPT_RXDMA_OWN */
#define OWN_UPDATE BIT(0)
#define OWN_CLEAR  BIT(1)

/* USB_FW_TASK */
#define FC_PATCH_TASK BIT(1)

/* USB_RX_AGGR_NUM */
#define RX_AGGR_NUM_MASK 0x1ff

/* USB_UPS_CTRL */
#define POWER_CUT 0x0100

/* USB_PM_CTRL_STATUS */
#define RESUME_INDICATE 0x0001

/* USB_ECM_OPTION */
#define BYPASS_MAC_RESET BIT(5)

/* USB_CSTMR */
#define FORCE_SUPER BIT(0)

/* USB_MISC_2 */
#define UPS_FORCE_PWR_DOWN BIT(0)

/* USB_ECM_OP */
#define EN_ALL_SPEED BIT(0)

/* USB_GPHY_CTRL */
#define GPHY_PATCH_DONE BIT(2)
#define BYPASS_FLASH    BIT(5)
#define BACKUP_RESTRORE BIT(6)

/* USB_SPEED_OPTION */
#define RG_PWRDN_EN   BIT(8)
#define ALL_SPEED_OFF BIT(9)

/* USB_FW_CTRL */
#define FLOW_CTRL_PATCH_OPT BIT(1)
#define AUTO_SPEEDUP        BIT(3)
#define FLOW_CTRL_PATCH_2   BIT(8)

/* USB_FC_TIMER */
#define CTRL_TIMER_EN BIT(15)

/* USB_USB_CTRL */
#define CDC_ECM_EN     BIT(3)
#define RX_AGG_DISABLE 0x0010
#define RX_ZERO_EN     0x0080

/* USB_U2P3_CTRL */
#define U2P3_ENABLE 0x0001
#define RX_DETECT8  BIT(3)

/* USB_POWER_CUT */
#define PWR_EN      0x0001
#define PHASE2_EN   0x0008
#define UPS_EN      BIT(4)
#define USP_PREWAKE BIT(5)

/* USB_MISC_0 */
#define PCUT_STATUS 0x0001

/* USB_RX_EARLY_TIMEOUT */
#define COALESCE_SUPER 85000U
#define COALESCE_HIGH  250000U
#define COALESCE_SLOW  524280U

/* USB_WDT1_CTRL */
#define WTD1_EN BIT(0)

/* USB_WDT11_CTRL */
#define TIMER11_EN 0x0001

/* USB_LPM_CTRL */
/* bit 4 ~ 5: fifo empty boundary */
#define FIFO_EMPTY_1FB 0x30 /* 0x1fb * 64 = 32448 bytes */
/* bit 2 ~ 3: LMP timer */
#define LPM_TIMER_MASK  0x0c
#define LPM_TIMER_500MS 0x04 /* 500 ms */
#define LPM_TIMER_500US 0x0c /* 500 us */
#define ROK_EXIT_LPM    0x02

/* USB_AFE_CTRL2 */
#define SEN_VAL_MASK   0xf800
#define SEN_VAL_NORMAL 0xa000
#define SEL_RXIDLE     0x0100

/* USB_UPHY_XTAL */
#define OOBS_POLLING BIT(8)

/* USB_UPS_CFG */
#define SAW_CNT_1MS_MASK 0x0fff
#define MID_REVERSE      BIT(5) /* RTL8156A */

/* USB_UPS_FLAGS */
#define UPS_FLAGS_R_TUNE          BIT(0)
#define UPS_FLAGS_EN_10M_CKDIV    BIT(1)
#define UPS_FLAGS_250M_CKDIV      BIT(2)
#define UPS_FLAGS_EN_ALDPS        BIT(3)
#define UPS_FLAGS_CTAP_SHORT_DIS  BIT(4)
#define UPS_FLAGS_SPEED_MASK      (0xf << 16)
#define ups_flags_speed(x)        ((x) << 16)
#define UPS_FLAGS_EN_EEE          BIT(20)
#define UPS_FLAGS_EN_500M_EEE     BIT(21)
#define UPS_FLAGS_EN_EEE_CKDIV    BIT(22)
#define UPS_FLAGS_EEE_PLLOFF_100  BIT(23)
#define UPS_FLAGS_EEE_PLLOFF_GIGA BIT(24)
#define UPS_FLAGS_EEE_CMOD_LV_EN  BIT(25)
#define UPS_FLAGS_EN_GREEN        BIT(26)
#define UPS_FLAGS_EN_FLOW_CTR     BIT(27)

enum spd_duplex {
    NWAY_10M_HALF,
    NWAY_10M_FULL,
    NWAY_100M_HALF,
    NWAY_100M_FULL,
    NWAY_1000M_FULL,
    FORCE_10M_HALF,
    FORCE_10M_FULL,
    FORCE_100M_HALF,
    FORCE_100M_FULL,
    FORCE_1000M_FULL,
    NWAY_2500M_FULL,
};

/* OCP_ALDPS_CONFIG */
#define ENPWRSAVE  0x8000
#define ENPDNPS    0x0200
#define LINKENA    0x0100
#define DIS_SDSAVE 0x0010

/* OCP_PHY_STATUS */
#define PHY_STAT_MASK     0x0007
#define PHY_STAT_EXT_INIT 2
#define PHY_STAT_LAN_ON   3
#define PHY_STAT_PWRDN    5

/* OCP_INTR_EN */
#define INTR_SPEED_FORCE BIT(3)

/* OCP_NCTL_CFG */
#define PGA_RETURN_EN BIT(1)

/* OCP_POWER_CFG */
#define EEE_CLKDIV_EN 0x8000
#define EN_ALDPS      0x0004
#define EN_10M_PLLOFF 0x0001

/* OCP_EEE_CONFIG1 */
#define RG_TXLPI_MSK_HFDUP 0x8000
#define RG_MATCLR_EN       0x4000
#define EEE_10_CAP         0x2000
#define EEE_NWAY_EN        0x1000
#define TX_QUIET_EN        0x0200
#define RX_QUIET_EN        0x0100
#define sd_rise_time_mask  0x0070
#define sd_rise_time(x)    (MIN(x, 7) << 4) /* bit 4 ~ 6 */
#define RG_RXLPI_MSK_HFDUP 0x0008
#define SDFALLTIME         0x0007 /* bit 0 ~ 2 */

/* OCP_EEE_CONFIG2 */
#define RG_LPIHYS_NUM  0x7000 /* bit 12 ~ 15 */
#define RG_DACQUIET_EN 0x0400
#define RG_LDVQUIET_EN 0x0200
#define RG_CKRSEL      0x0020
#define RG_EEEPRG_EN   0x0010

/* OCP_EEE_CONFIG3 */
#define fast_snr_mask 0xff80
#define fast_snr(x)   (MIN(x, 0x1ff) << 7) /* bit 7 ~ 15 */
#define RG_LFS_SEL    0x0060               /* bit 6 ~ 5 */
#define MSK_PH        0x0006               /* bit 0 ~ 3 */

/* OCP_EEE_AR */
/* bit[15:14] function */
#define FUN_ADDR 0x0000
#define FUN_DATA 0x4000
/* bit[4:0] device addr */

/* OCP_EEE_CFG */
#define CTAP_SHORT_EN 0x0040
#define EEE10_EN      0x0010

/* OCP_DOWN_SPEED */
#define EN_EEE_CMODE  BIT(14)
#define EN_EEE_1000   BIT(13)
#define EN_EEE_100    BIT(12)
#define EN_10M_CLKDIV BIT(11)
#define EN_10M_BGOFF  0x0080

/* OCP_10GBT_CTRL */
#define RTL_ADV2_5G_F_R BIT(5) /* Advertise 2.5GBASE-T fast-retrain */

/* OCP_PHY_STATE */
#define TXDIS_STATE 0x01
#define ABD_STATE   0x02

/* OCP_PHY_PATCH_STAT */
#define PATCH_READY BIT(6)

/* OCP_PHY_PATCH_CMD */
#define PATCH_REQUEST BIT(4)

/* OCP_PHY_LOCK */
#define PATCH_LOCK BIT(0)

/* OCP_ADC_CFG */
#define CKADSEL_L 0x0100
#define ADC_EN    0x0080
#define EN_EMI_L  0x0040

/* OCP_SYSCLK_CFG */
#define sysclk_div_expo(x) (MIN(x, 5) << 8)
#define clk_div_expo(x)    (MIN(x, 5) << 4)

/* SRAM_GREEN_CFG */
#define GREEN_ETH_EN BIT(15)
#define R_TUNE_EN    BIT(11)

/* SRAM_LPF_CFG */
#define LPF_AUTO_TUNE 0x8000

/* SRAM_10M_AMP1 */
#define GDAC_IB_UPALL 0x0008

/* SRAM_10M_AMP2 */
#define AMP_DN 0x0200

/* SRAM_IMPEDANCE */
#define RX_DRIVING_MASK 0x6000

/* SRAM_PHY_LOCK */
#define PHY_PATCH_LOCK 0x0001

/* MAC PASSTHRU */
#define AD_MASK        0xfee0
#define BND_MASK       0x0004
#define BD_MASK        0x0001
#define EFUSE          0xcfdb
#define PASS_THRU_MASK 0x1

#define BP4_SUPER_ONLY 0x1578 /* RTL_VER_04 only */

enum rtl_register_content {
    _2500bps = BIT(10),
    _1250bps = BIT(9),
    _500bps = BIT(8),
    _tx_flow = BIT(6),
    _rx_flow = BIT(5),
    _1000bps = 0x10,
    _100bps = 0x08,
    _10bps = 0x04,
    LINK_STATUS = 0x02,
    FULL_DUP = 0x01,
};

#define is_speed_2500(_speed)   (((_speed) & (_2500bps | LINK_STATUS)) == (_2500bps | LINK_STATUS))
#define is_flow_control(_speed) (((_speed) & (_tx_flow | _rx_flow)) == (_tx_flow | _rx_flow))

#define INTBUFSIZE     2
#define TX_ALIGN       4
#define RX_ALIGN       8

#define RTL8152_RX_MAX_PENDING 4096
#define RTL8152_RXFG_HEADSZ    256

#define VLAN_ETH_HLEN      18
#define ETH_FCS_LEN        4
#define VLAN_ETH_FRAME_LEN 1514

#define RTL8152_RMS         (VLAN_ETH_FRAME_LEN + ETH_FCS_LEN)
#define RTL8153_RMS         RTL8153_MAX_PACKET
#define mtu_to_size(m)      ((m) + VLAN_ETH_HLEN + ETH_FCS_LEN)
#define size_to_mtu(s)      ((s)-VLAN_ETH_HLEN - ETH_FCS_LEN)
#define rx_reserved_size(x) (mtu_to_size(x) + sizeof(struct rx_desc) + RX_ALIGN)

struct rx_desc {
    uint32_t opts1;
#define RD_CRC      BIT(15)
#define RX_LEN_MASK 0x7fff

    uint32_t opts2;
#define RD_UDP_CS  BIT(23)
#define RD_TCP_CS  BIT(22)
#define RD_IPV6_CS BIT(20)
#define RD_IPV4_CS BIT(19)

    uint32_t opts3;
#define IPF         BIT(23) /* IP checksum fail */
#define UDPF        BIT(22) /* UDP checksum fail */
#define TCPF        BIT(21) /* TCP checksum fail */
#define RX_VLAN_TAG BIT(16)

    uint32_t opts4;
    uint32_t opts5;
    uint32_t opts6;
};

struct tx_desc {
    uint32_t opts1;
#define TX_FS         BIT(31) /* First segment of a packet */
#define TX_LS         BIT(30) /* Final segment of a packet */
#define LGSEND        BIT(29)
#define GTSENDV4      BIT(28)
#define GTSENDV6      BIT(27)
#define GTTCPHO_SHIFT 18
#define GTTCPHO_MAX   0x7fU
#define TX_LEN_MAX    0x3ffffU

    uint32_t opts2;
#define UDP_CS      BIT(31) /* Calculate UDP/IP checksum */
#define TCP_CS      BIT(30) /* Calculate TCP/IP checksum */
#define IPV4_CS     BIT(29) /* Calculate IPv4 checksum */
#define IPV6_CS     BIT(28) /* Calculate IPv6 checksum */
#define MSS_SHIFT   17
#define MSS_MAX     0x7ffU
#define TCPHO_SHIFT 17
#define TCPHO_MAX   0x7ffU
#define TX_VLAN_TAG BIT(16)
};

enum rtl_version {
    RTL_VER_UNKNOWN = 0,
    RTL_VER_01,
    RTL_VER_02,
    RTL_VER_03,
    RTL_VER_04,
    RTL_VER_05,
    RTL_VER_06,
    RTL_VER_07,
    RTL_VER_08,
    RTL_VER_09,

    RTL_TEST_01,
    RTL_VER_10,
    RTL_VER_11,
    RTL_VER_12,
    RTL_VER_13,
    RTL_VER_14,
    RTL_VER_15,

    RTL_VER_MAX
};

/* mii.h */
/* Generic MII registers. */
#define MII_BMCR        0x00 /* Basic mode control register */
#define MII_BMSR        0x01 /* Basic mode status register  */
#define MII_PHYSID1     0x02 /* PHYS ID 1                   */
#define MII_PHYSID2     0x03 /* PHYS ID 2                   */
#define MII_ADVERTISE   0x04 /* Advertisement control reg   */
#define MII_LPA         0x05 /* Link partner ability reg    */
#define MII_EXPANSION   0x06 /* Expansion register          */
#define MII_CTRL1000    0x09 /* 1000BASE-T control          */
#define MII_STAT1000    0x0a /* 1000BASE-T status           */
#define MII_MMD_CTRL    0x0d /* MMD Access Control Register */
#define MII_MMD_DATA    0x0e /* MMD Access Data Register */
#define MII_ESTATUS     0x0f /* Extended Status             */
#define MII_DCOUNTER    0x12 /* Disconnect counter          */
#define MII_FCSCOUNTER  0x13 /* False carrier counter       */
#define MII_NWAYTEST    0x14 /* N-way auto-neg test reg     */
#define MII_RERRCOUNTER 0x15 /* Receive error counter       */
#define MII_SREVISION   0x16 /* Silicon revision            */
#define MII_RESV1       0x17 /* Reserved...                 */
#define MII_LBRERROR    0x18 /* Lpback, rx, bypass error    */
#define MII_PHYADDR     0x19 /* PHY address                 */
#define MII_RESV2       0x1a /* Reserved...                 */
#define MII_TPISTATUS   0x1b /* TPI status for 10mbps       */
#define MII_NCONFIG     0x1c /* Network interface config    */

/* Clause 45 auto-negotiation registers accessed through the OCP MMD window. */
#define MDIO_MMD_AN       7
#define MDIO_AN_EEE_ADV   0x003c
#define MDIO_AN_EEE_LPABLE 0x003d
#define MDIO_EEE_100TX    0x0002

/* Basic mode control register. */
#define BMCR_RESV      0x003f /* Unused...                   */
#define BMCR_SPEED1000 0x0040 /* MSB of Speed (1000)         */
#define BMCR_CTST      0x0080 /* Collision test              */
#define BMCR_FULLDPLX  0x0100 /* Full duplex                 */
#define BMCR_ANRESTART 0x0200 /* Auto negotiation restart    */
#define BMCR_ISOLATE   0x0400 /* Isolate data paths from MII */
#define BMCR_PDOWN     0x0800 /* Enable low power state      */
#define BMCR_ANENABLE  0x1000 /* Enable auto negotiation     */
#define BMCR_SPEED100  0x2000 /* Select 100Mbps              */
#define BMCR_LOOPBACK  0x4000 /* TXD loopback bits           */
#define BMCR_RESET     0x8000 /* Reset to default state      */
#define BMCR_SPEED10   0x0000 /* Select 10Mbps               */

/* Basic mode status register. */
#define BMSR_ERCAP        0x0001 /* Ext-reg capability          */
#define BMSR_JCD          0x0002 /* Jabber detected             */
#define BMSR_LSTATUS      0x0004 /* Link status                 */
#define BMSR_ANEGCAPABLE  0x0008 /* Able to do auto-negotiation */
#define BMSR_RFAULT       0x0010 /* Remote fault detected       */
#define BMSR_ANEGCOMPLETE 0x0020 /* Auto-negotiation complete   */
#define BMSR_RESV         0x00c0 /* Unused...                   */
#define BMSR_ESTATEN      0x0100 /* Extended Status in R15      */
#define BMSR_100HALF2     0x0200 /* Can do 100BASE-T2 HDX       */
#define BMSR_100FULL2     0x0400 /* Can do 100BASE-T2 FDX       */
#define BMSR_10HALF       0x0800 /* Can do 10mbps, half-duplex  */
#define BMSR_10FULL       0x1000 /* Can do 10mbps, full-duplex  */
#define BMSR_100HALF      0x2000 /* Can do 100mbps, half-duplex */
#define BMSR_100FULL      0x4000 /* Can do 100mbps, full-duplex */
#define BMSR_100BASE4     0x8000 /* Can do 100mbps, 4k packets  */

/* Advertisement control register. */
#define ADVERTISE_SLCT          0x001f /* Selector bits               */
#define ADVERTISE_CSMA          0x0001 /* Only selector supported     */
#define ADVERTISE_10HALF        0x0020 /* Try for 10mbps half-duplex  */
#define ADVERTISE_1000XFULL     0x0020 /* Try for 1000BASE-X full-duplex */
#define ADVERTISE_10FULL        0x0040 /* Try for 10mbps full-duplex  */
#define ADVERTISE_1000XHALF     0x0040 /* Try for 1000BASE-X half-duplex */
#define ADVERTISE_100HALF       0x0080 /* Try for 100mbps half-duplex */
#define ADVERTISE_1000XPAUSE    0x0080 /* Try for 1000BASE-X pause    */
#define ADVERTISE_100FULL       0x0100 /* Try for 100mbps full-duplex */
#define ADVERTISE_1000XPSE_ASYM 0x0100 /* Try for 1000BASE-X asym pause */
#define ADVERTISE_100BASE4      0x0200 /* Try for 100mbps 4k packets  */
#define ADVERTISE_PAUSE_CAP     0x0400 /* Try for pause               */
#define ADVERTISE_PAUSE_ASYM    0x0800 /* Try for asymetric pause     */
#define ADVERTISE_RESV          0x1000 /* Unused...                   */
#define ADVERTISE_RFAULT        0x2000 /* Say we can detect faults    */
#define ADVERTISE_LPACK         0x4000 /* Ack link partners response  */
#define ADVERTISE_NPAGE         0x8000 /* Next page bit               */

#define ADVERTISE_FULL (ADVERTISE_100FULL | ADVERTISE_10FULL | \
                        ADVERTISE_CSMA)
#define ADVERTISE_ALL (ADVERTISE_10HALF | ADVERTISE_10FULL | \
                       ADVERTISE_100HALF | ADVERTISE_100FULL)

/* 1000BASE-T Control register */
#define ADVERTISE_1000FULL    0x0200 /* Advertise 1000BASE-T full duplex */
#define ADVERTISE_1000HALF    0x0100 /* Advertise 1000BASE-T half duplex */
#define CTL1000_AS_MASTER     0x0800
#define CTL1000_ENABLE_MASTER 0x1000

/* ethtool.h */
/* The forced speed, 10Mb, 100Mb, gigabit. */
#define SPEED_10   10
#define SPEED_100  100
#define SPEED_1000 1000

#define SPEED_UNKNOWN -1

/* Duplex, half or full. */
#define DUPLEX_HALF    0x00
#define DUPLEX_FULL    0x01
#define DUPLEX_UNKNOWN 0xff

/* Enable or disable autonegotiation. */
#define AUTONEG_DISABLE 0x00
#define AUTONEG_ENABLE  0x01

static int usbh_rtl8152_read_regs(struct usbh_rtl8152 *rtl8152_class,
                                  uint16_t value,
                                  uint16_t index,
                                  uint16_t size,
                                  void *data)
{
    struct usb_setup_packet *setup;
    int ret;

    if (rtl8152_class->io_error < 0) {
        return rtl8152_class->io_error;
    }
    if (!rtl8152_class->hport || !rtl8152_class->hport->connected ||
        rtl8152_class->hport->connection_lost ||
        !rtl8152_class->hport->setup) {
        rtl8152_class->io_error = -USB_ERR_NOTCONN;
        return rtl8152_class->io_error;
    }

    setup = rtl8152_class->hport->setup;
    setup->bmRequestType = USB_REQUEST_DIR_IN | USB_REQUEST_VENDOR | USB_REQUEST_RECIPIENT_DEVICE;
    setup->bRequest = RTL8152_REQ_GET_REGS;
    setup->wValue = value;
    setup->wIndex = index;
    setup->wLength = size;

    ret = usbh_control_transfer(rtl8152_class->hport, setup, g_rtl8152_buf);
    if (ret < 0) {
        rtl8152_class->io_error = ret;
        return rtl8152_class->io_error;
    }
    if (ret != (int)(USB_SIZEOF_SETUP_PACKET + size)) {
        rtl8152_class->io_error = -USB_ERR_IO;
        return rtl8152_class->io_error;
    }
    usb_memcpy(data, g_rtl8152_buf, size);

    return ret;
}

static int usbh_rtl8152_write_regs(struct usbh_rtl8152 *rtl8152_class,
                                   uint16_t value,
                                   uint16_t index,
                                   uint16_t size,
                                   void *data)
{
    struct usb_setup_packet *setup;
    int ret;

    if (rtl8152_class->io_error < 0) {
        return rtl8152_class->io_error;
    }
    if (!rtl8152_class->hport || !rtl8152_class->hport->connected ||
        rtl8152_class->hport->connection_lost ||
        !rtl8152_class->hport->setup) {
        rtl8152_class->io_error = -USB_ERR_NOTCONN;
        return rtl8152_class->io_error;
    }

    setup = rtl8152_class->hport->setup;
    setup->bmRequestType = USB_REQUEST_DIR_OUT | USB_REQUEST_VENDOR | USB_REQUEST_RECIPIENT_DEVICE;
    setup->bRequest = RTL8152_REQ_SET_REGS;
    setup->wValue = value;
    setup->wIndex = index;
    setup->wLength = size;

    usb_memcpy(g_rtl8152_buf, data, size);
    ret = usbh_control_transfer(rtl8152_class->hport, setup, g_rtl8152_buf);
    if (ret < 0) {
        rtl8152_class->io_error = ret;
        return rtl8152_class->io_error;
    }
    if (ret != (int)(USB_SIZEOF_SETUP_PACKET + size)) {
        rtl8152_class->io_error = -USB_ERR_IO;
        return rtl8152_class->io_error;
    }
    return ret;
}

static int generic_ocp_read(struct usbh_rtl8152 *tp, uint16_t index, uint16_t size,
                            void *data, uint16_t type)
{
    uint16_t limit = 64;
    int ret = 0;

    /* both size and indix must be 4 bytes align */
    if ((size & 3) || !size || (index & 3) || !data)
        return -USB_ERR_INVAL;

    if ((uint32_t)index + (uint32_t)size > 0xffff)
        return -USB_ERR_INVAL;

    while (size) {
        if (size > limit) {
            ret = usbh_rtl8152_read_regs(tp, index, type, limit, data);
            if (ret < 0)
                break;

            index += limit;
            data += limit;
            size -= limit;
        } else {
            ret = usbh_rtl8152_read_regs(tp, index, type, size, data);
            if (ret < 0)
                break;

            index += size;
            data += size;
            size = 0;
            break;
        }
    }

    return ret;
}

static int generic_ocp_write(struct usbh_rtl8152 *tp, uint16_t index, uint16_t byteen,
                             uint16_t size, void *data, uint16_t type)
{
    int ret;
    uint16_t byteen_start, byteen_end, byen;
    uint16_t limit = 512;

    /* both size and indix must be 4 bytes align */
    if ((size & 3) || !size || (index & 3) || !data)
        return -USB_ERR_INVAL;

    if ((uint32_t)index + (uint32_t)size > 0xffff)
        return -USB_ERR_INVAL;

    byteen_start = byteen & BYTE_EN_START_MASK;
    byteen_end = byteen & BYTE_EN_END_MASK;

    byen = byteen_start | (byteen_start << 4);

    /* Split the first DWORD if the byte_en is not 0xff */
    if (byen != BYTE_EN_DWORD) {
        ret = usbh_rtl8152_write_regs(tp, index, type | byen, 4, data);
        if (ret < 0)
            goto error1;

        index += 4;
        data += 4;
        size -= 4;
    }

    if (size) {
        byen = byteen_end | (byteen_end >> 4);

        /* Split the last DWORD if the byte_en is not 0xff */
        if (byen != BYTE_EN_DWORD)
            size -= 4;

        while (size) {
            if (size > limit) {
                ret = usbh_rtl8152_write_regs(tp, index,
                                              type | BYTE_EN_DWORD,
                                              limit, data);
                if (ret < 0)
                    goto error1;

                index += limit;
                data += limit;
                size -= limit;
            } else {
                ret = usbh_rtl8152_write_regs(tp, index,
                                              type | BYTE_EN_DWORD,
                                              size, data);
                if (ret < 0)
                    goto error1;

                index += size;
                data += size;
                size = 0;
                break;
            }
        }

        /* Set the last DWORD */
        if (byen != BYTE_EN_DWORD)
            ret = usbh_rtl8152_write_regs(tp, index, type | byen, 4, data);
    }

error1:

    return ret;
}

static inline int pla_ocp_read(struct usbh_rtl8152 *tp, uint16_t index, uint16_t size, void *data)
{
    return generic_ocp_read(tp, index, size, data, MCU_TYPE_PLA);
}

static inline int pla_ocp_write(struct usbh_rtl8152 *tp, uint16_t index, uint16_t byteen, uint16_t size, void *data)
{
    return generic_ocp_write(tp, index, byteen, size, data, MCU_TYPE_PLA);
}

static inline int usb_ocp_write(struct usbh_rtl8152 *tp, uint16_t index, uint16_t byteen, uint16_t size, void *data)
{
    return generic_ocp_write(tp, index, byteen, size, data, MCU_TYPE_USB);
}

static uint32_t ocp_read_dword(struct usbh_rtl8152 *tp, uint16_t type, uint16_t index)
{
    uint32_t data = 0;

    generic_ocp_read(tp, index, sizeof(data), &data, type);

    return data;
}

static void ocp_write_dword(struct usbh_rtl8152 *tp, uint16_t type, uint16_t index, uint32_t data)
{
    uint32_t tmp = data;

    generic_ocp_write(tp, index, BYTE_EN_DWORD, sizeof(tmp), &tmp, type);
}

static uint16_t ocp_read_word(struct usbh_rtl8152 *tp, uint16_t type, uint16_t index)
{
    uint32_t data;
    uint32_t tmp = 0;
    uint16_t byen = BYTE_EN_WORD;
    uint8_t shift = index & 2;

    index &= ~3;
    byen <<= shift;

    generic_ocp_read(tp, index, sizeof(tmp), &tmp, type | byen);

    data = tmp;
    data >>= (shift * 8);
    data &= 0xffff;

    return (uint16_t)data;
}

static void ocp_write_word(struct usbh_rtl8152 *tp, uint16_t type, uint16_t index, uint32_t data)
{
    uint32_t mask = 0xffff;
    uint32_t tmp;
    uint16_t byen = BYTE_EN_WORD;
    uint8_t shift = index & 2;

    data &= mask;

    if (index & 2) {
        byen <<= shift;
        mask <<= (shift * 8);
        data <<= (shift * 8);
        index &= ~3;
    }

    tmp = data;

    generic_ocp_write(tp, index, byen, sizeof(tmp), &tmp, type);
}

static uint8_t ocp_read_byte(struct usbh_rtl8152 *tp, uint16_t type, uint16_t index)
{
    uint32_t data;
    uint32_t tmp = 0;
    uint8_t shift = index & 3;

    index &= ~3;

    generic_ocp_read(tp, index, sizeof(tmp), &tmp, type);

    data = tmp;
    data >>= (shift * 8);
    data &= 0xff;

    return (uint8_t)data;
}

static void ocp_write_byte(struct usbh_rtl8152 *tp, uint16_t type, uint16_t index, uint32_t data)
{
    uint32_t mask = 0xff;
    uint32_t tmp;
    uint16_t byen = BYTE_EN_BYTE;
    uint8_t shift = index & 3;

    data &= mask;

    if (index & 3) {
        byen <<= shift;
        mask <<= (shift * 8);
        data <<= (shift * 8);
        index &= ~3;
    }

    tmp = data;

    generic_ocp_write(tp, index, byen, sizeof(tmp), &tmp, type);
}

static uint16_t ocp_reg_read(struct usbh_rtl8152 *tp, uint16_t addr)
{
    uint16_t ocp_base, ocp_index;

    ocp_base = addr & 0xf000;
    if (ocp_base != tp->ocp_base) {
        ocp_write_word(tp, MCU_TYPE_PLA, PLA_OCP_GPHY_BASE, ocp_base);
        tp->ocp_base = ocp_base;
    }

    ocp_index = (addr & 0x0fff) | 0xb000;
    return ocp_read_word(tp, MCU_TYPE_PLA, ocp_index);
}

static void ocp_reg_write(struct usbh_rtl8152 *tp, uint16_t addr, uint16_t data)
{
    uint16_t ocp_base, ocp_index;

    ocp_base = addr & 0xf000;
    if (ocp_base != tp->ocp_base) {
        ocp_write_word(tp, MCU_TYPE_PLA, PLA_OCP_GPHY_BASE, ocp_base);
        tp->ocp_base = ocp_base;
    }

    ocp_index = (addr & 0x0fff) | 0xb000;
    ocp_write_word(tp, MCU_TYPE_PLA, ocp_index, data);
}

static inline void r8152_mdio_write(struct usbh_rtl8152 *tp, uint32_t reg_addr, uint32_t value)
{
    ocp_reg_write(tp, OCP_BASE_MII + reg_addr * 2, value);
}

static inline int r8152_mdio_read(struct usbh_rtl8152 *tp, uint32_t reg_addr)
{
    return ocp_reg_read(tp, OCP_BASE_MII + reg_addr * 2);
}

static uint8_t usbh_rtl8152_get_version(struct usbh_rtl8152 *rtl8152_class)
{
    uint8_t version;
    uint32_t temp = 0;
    uint32_t ocp_data;

    usbh_rtl8152_read_regs(rtl8152_class, PLA_TCR0, MCU_TYPE_PLA, 4, &temp);

    ocp_data = (temp >> 16) & VERSION_MASK;
    switch (ocp_data) {
        case 0x4c00:
            version = RTL_VER_01;
            break;
        case 0x4c10:
            version = RTL_VER_02;
            break;
        case 0x5c00:
            version = RTL_VER_03;
            break;
        case 0x5c10:
            version = RTL_VER_04;
            break;
        case 0x5c20:
            version = RTL_VER_05;
            break;
        case 0x5c30:
            version = RTL_VER_06;
            break;
        case 0x4800:
            version = RTL_VER_07;
            break;
        case 0x6000:
            version = RTL_VER_08;
            break;
        case 0x6010:
            version = RTL_VER_09;
            break;
        case 0x7010:
            version = RTL_TEST_01;
            break;
        case 0x7020:
            version = RTL_VER_10;
            break;
        case 0x7030:
            version = RTL_VER_11;
            break;
        case 0x7400:
            version = RTL_VER_12;
            break;
        case 0x7410:
            version = RTL_VER_13;
            break;
        case 0x6400:
            version = RTL_VER_14;
            break;
        case 0x7420:
            version = RTL_VER_15;
            break;
        default:
            version = RTL_VER_UNKNOWN;
            break;
    }

    return version;
}

#define WAKE_PHY         (1 << 0)
#define WAKE_UCAST       (1 << 1)
#define WAKE_MCAST       (1 << 2)
#define WAKE_BCAST       (1 << 3)
#define WAKE_ARP         (1 << 4)
#define WAKE_MAGIC       (1 << 5)
#define WAKE_MAGICSECURE (1 << 6) /* only meaningful if WAKE_MAGIC */
#define WAKE_FILTER      (1 << 7)

#define WAKE_ANY (WAKE_PHY | WAKE_MAGIC | WAKE_UCAST | WAKE_BCAST | WAKE_MCAST)

static uint32_t __rtl_get_wol(struct usbh_rtl8152 *tp)
{
    uint32_t ocp_data;
    uint32_t wolopts = 0;

    ocp_data = ocp_read_word(tp, MCU_TYPE_PLA, PLA_CONFIG34);
    if (ocp_data & LINK_ON_WAKE_EN)
        wolopts |= WAKE_PHY;

    ocp_data = ocp_read_word(tp, MCU_TYPE_PLA, PLA_CONFIG5);
    if (ocp_data & UWF_EN)
        wolopts |= WAKE_UCAST;
    if (ocp_data & BWF_EN)
        wolopts |= WAKE_BCAST;
    if (ocp_data & MWF_EN)
        wolopts |= WAKE_MCAST;

    ocp_data = ocp_read_word(tp, MCU_TYPE_PLA, PLA_CFG_WOL);
    if (ocp_data & MAGIC_EN)
        wolopts |= WAKE_MAGIC;

    return wolopts;
}

#ifdef CHERRY_USB_RTL8152_DEBUG
/* SR9900.sys uses PHYAR rather than the RTL OCP PHY window. Compare the
 * independent access paths without writing PHY configuration or selecting
 * a page. Only the startup/RX control owner may issue these requests. */
static int sr9900_phyar_read(struct usbh_rtl8152 *tp, uint8_t reg,
                             uint16_t *value)
{
    uint32_t data = (reg & 0x1f) << 16;
    int ret;

    /* Match the vendor's dword read-command write: request 05, index 010f. */
    ret = usbh_rtl8152_write_regs(tp, PLA_PHYAR, MCU_TYPE_PLA | 0x0f,
                                 sizeof(data), &data);
    if (ret < 0)
        return ret;
    for (unsigned int i = 0; i < 20; i++) {
        usb_osal_msleep(1);
        ret = usbh_rtl8152_read_regs(tp, PLA_PHYAR, MCU_TYPE_PLA,
                                    sizeof(data), &data);
        if (ret < 0)
            return ret;
        if (data & PHYAR_FLAG) {
            *value = data & 0xffff;
            return 0;
        }
    }
    /* An unsupported/busy diagnostic interface must not change PHY policy. */
    return -USB_ERR_TIMEOUT;
}

static void sr9900_log_phy_access(struct usbh_rtl8152 *tp, const char *stage)
{
    uint16_t page, bmcr, bmsr, aldps, id1, id2;
    uint16_t ocp_bmcr, ocp_bmsr, ocp_aldps;
    int ret;

    if (!usbh_rtl8152_is_sr9900(tp) || tp->io_error < 0)
        return;
    ret = sr9900_phyar_read(tp, 0x1f, &page);
    if (ret < 0)
        goto failed;
    if (page != 0) {
        rt_kprintf("[I/rtl8152] PHY access %s page=%04x (comparison skipped)\n",
                   stage, page);
        return;
    }
    /* Read BMSR twice on each interface to clear latched status and compare
     * the current state. The first value is deliberately discarded. */
    ocp_bmcr = r8152_mdio_read(tp, MII_BMCR);
    r8152_mdio_read(tp, MII_BMSR);
    ocp_bmsr = r8152_mdio_read(tp, MII_BMSR);
    ocp_aldps = ocp_reg_read(tp, OCP_ALDPS_CONFIG);
    if (tp->io_error < 0) {
        ret = tp->io_error;
        goto failed;
    }
    if ((ret = sr9900_phyar_read(tp, MII_BMCR, &bmcr)) < 0 ||
        (ret = sr9900_phyar_read(tp, MII_BMSR, &bmsr)) < 0 ||
        (ret = sr9900_phyar_read(tp, MII_BMSR, &bmsr)) < 0 ||
        (ret = sr9900_phyar_read(tp, 0x18, &aldps)) < 0 ||
        (ret = sr9900_phyar_read(tp, MII_PHYSID1, &id1)) < 0 ||
        (ret = sr9900_phyar_read(tp, MII_PHYSID2, &id2)) < 0)
        goto failed;
    rt_kprintf("[I/rtl8152] PHY access %s page=%04x ocp=%04x/%04x/%04x phyar=%04x/%04x/%04x id=%04x:%04x\n",
               stage, page, ocp_bmcr, ocp_bmsr, ocp_aldps,
               bmcr, bmsr, aldps, id1, id2);
    return;
failed:
    rt_kprintf("[I/rtl8152] PHY access %s error=%d\n", stage, ret);
}
#endif

static void r8152_aldps_en(struct usbh_rtl8152 *tp, bool enable)
{
    ocp_reg_write(tp, OCP_ALDPS_CONFIG,
                  (enable ? ENPWRSAVE : 0) | ENPDNPS | LINKENA | DIS_SDSAVE);
    if (!enable)
        usb_osal_msleep(20);
}

static void sr9900_aldps_en(struct usbh_rtl8152 *tp, bool enable)
{
    /* Preserve the current SR9900 experiment, including transition delays.
     * The Windows reference enables ALDPS; this policy still needs DUT
     * validation and must not change the genuine RTL8152 policy. */
    ocp_reg_write(tp, OCP_ALDPS_CONFIG, ENPDNPS | LINKENA | DIS_SDSAVE);
    if (!enable)
        usb_osal_msleep(20);
}

static void r8152_mmd_select(struct usbh_rtl8152 *tp, uint16_t dev, uint16_t reg)
{
    ocp_reg_write(tp, OCP_EEE_AR, FUN_ADDR | dev);
    ocp_reg_write(tp, OCP_EEE_DATA, reg);
    ocp_reg_write(tp, OCP_EEE_AR, FUN_DATA | dev);
}

static uint16_t r8152_mmd_read(struct usbh_rtl8152 *tp, uint16_t dev, uint16_t reg)
{
    uint16_t value;

    r8152_mmd_select(tp, dev, reg);
    value = ocp_reg_read(tp, OCP_EEE_DATA);
    ocp_reg_write(tp, OCP_EEE_AR, 0);
    return value;
}

static void r8152_mmd_write(struct usbh_rtl8152 *tp, uint16_t dev,
                            uint16_t reg, uint16_t value)
{
    r8152_mmd_select(tp, dev, reg);
    ocp_reg_write(tp, OCP_EEE_DATA, value);
    ocp_reg_write(tp, OCP_EEE_AR, 0);
}

static void rtl_eee_plus_en(struct usbh_rtl8152 *tp, bool enable)
{
    uint32_t ocp_data;

    ocp_data = ocp_read_word(tp, MCU_TYPE_PLA, PLA_EEEP_CR);
    if (enable)
        ocp_data |= EEEP_CR_EEEP_TX;
    else
        ocp_data &= ~EEEP_CR_EEEP_TX;
    ocp_write_word(tp, MCU_TYPE_PLA, PLA_EEEP_CR, ocp_data);
}

static void r8152_eee_en(struct usbh_rtl8152 *tp, bool enable)
{
    uint16_t value;

    value = ocp_read_word(tp, MCU_TYPE_PLA, PLA_EEE_CR);
    value &= ~(EEE_RX_EN | EEE_TX_EN);
    if (enable)
        value |= EEE_RX_EN | EEE_TX_EN;
    ocp_write_word(tp, MCU_TYPE_PLA, PLA_EEE_CR, value);

    value = ocp_reg_read(tp, OCP_EEE_CONFIG1);
    value &= ~sd_rise_time_mask;
    if (enable) {
        value |= EEE_10_CAP | EEE_NWAY_EN | TX_QUIET_EN | RX_QUIET_EN | sd_rise_time(1);
    } else {
        value &= ~(EEE_10_CAP | EEE_NWAY_EN | TX_QUIET_EN | RX_QUIET_EN);
        value |= sd_rise_time(7);
    }
    ocp_reg_write(tp, OCP_EEE_CONFIG1, value);

    value = ocp_reg_read(tp, OCP_EEE_CONFIG2);
    value &= ~(RG_DACQUIET_EN | RG_LDVQUIET_EN);
    if (enable)
        value |= RG_DACQUIET_EN | RG_LDVQUIET_EN;
    ocp_reg_write(tp, OCP_EEE_CONFIG2, value);

    value = ocp_reg_read(tp, OCP_EEE_CONFIG3);
    value &= ~fast_snr_mask;
    value |= enable ? fast_snr(42) : fast_snr(511);
    ocp_reg_write(tp, OCP_EEE_CONFIG3, value);
}

static void sr9900_eee_en(struct usbh_rtl8152 *tp, bool enable)
{
    uint16_t value = ocp_read_word(tp, MCU_TYPE_PLA, PLA_EEE_CR);

    value &= ~(EEE_RX_EN | EEE_TX_EN);
    if (enable)
        value |= EEE_RX_EN | EEE_TX_EN;
    ocp_write_word(tp, MCU_TYPE_PLA, PLA_EEE_CR, value);

    /* SR9900.sys 2.0.7.0 programs all three PHY words before negotiation:
     * f31f/7630/1566. Do not inherit reset-dependent fields from the RTL
     * read/modify/write path. The disabled policy uses the same baseline. */
    value = RG_TXLPI_MSK_HFDUP | RG_MATCLR_EN | RG_RXLPI_MSK_HFDUP | SDFALLTIME;
    value |= enable ? (EEE_10_CAP | EEE_NWAY_EN | TX_QUIET_EN | RX_QUIET_EN |
                       sd_rise_time(1)) : sd_rise_time(7);
    ocp_reg_write(tp, OCP_EEE_CONFIG1, value);

    value = RG_LPIHYS_NUM | RG_CKRSEL | RG_EEEPRG_EN;
    if (enable)
        value |= RG_DACQUIET_EN | RG_LDVQUIET_EN;
    ocp_reg_write(tp, OCP_EEE_CONFIG2, value);
    ocp_reg_write(tp, OCP_EEE_CONFIG3,
                  RG_LFS_SEL | MSK_PH | (enable ? fast_snr(42) : fast_snr(511)));
}

#ifdef CHERRY_USB_RTL8152_DEBUG
static void rtl8152_log_eee_config(struct usbh_rtl8152 *tp, const char *stage)
{
    uint16_t config1 = ocp_reg_read(tp, OCP_EEE_CONFIG1);
    uint16_t config2 = ocp_reg_read(tp, OCP_EEE_CONFIG2);
    uint16_t config3 = ocp_reg_read(tp, OCP_EEE_CONFIG3);

    rt_kprintf("[I/rtl8152] PHY EEE %s config=%04x/%04x/%04x io_error=%d\n",
               stage, config1, config2, config3, tp->io_error);
    sr9900_log_phy_access(tp, stage);
}
#endif

static void r8152b_hw_phy_cfg(struct usbh_rtl8152 *tp)
{
    uint16_t advertise, eee_adv, aldps;

    /* Complete the 10/100 PHY setup before set_speed resets the PHY and
     * starts negotiation, as in Linux r8152b_hw_phy_cfg(). These revisions
     * (RTL_VER_01/02/07) do not use a firmware blob in Linux rtl_fw_init(). */
    tp->chip_ops->set_eee(tp, tp->eee_en);
    /* EEE+ is separate from standard EEE. Clear any boot-time state before
     * negotiation too; MAC enable must not restore it when EEE is disabled. */
    if (!tp->eee_en)
        rtl_eee_plus_en(tp, false);
    r8152_mmd_write(tp, MDIO_MMD_AN, MDIO_AN_EEE_ADV,
                    tp->eee_en ? tp->eee_adv : 0);
    tp->chip_ops->set_aldps(tp, true);

    advertise = r8152_mdio_read(tp, MII_ADVERTISE);
    advertise |= ADVERTISE_PAUSE_CAP | ADVERTISE_PAUSE_ASYM;
    r8152_mdio_write(tp, MII_ADVERTISE, advertise);
    if (tp->io_error >= 0)
        tp->phy_reset_pending = true;

    eee_adv = r8152_mmd_read(tp, MDIO_MMD_AN, MDIO_AN_EEE_ADV);
    advertise = r8152_mdio_read(tp, MII_ADVERTISE);
    aldps = ocp_reg_read(tp, OCP_ALDPS_CONFIG);
    if (tp->io_error >= 0) {
        USB_LOG_INFO("[I/rtl8152] PHY configured version=%u eee=%u eee_adv=%04x advertise=%04x aldps=%04x\n",
                   (unsigned)tp->version, (unsigned)tp->eee_en, eee_adv, advertise, aldps);
    }
#ifdef CHERRY_USB_RTL8152_DEBUG
    rtl8152_log_eee_config(tp, "configured");
#endif
}

static void r8152_power_cut_en(struct usbh_rtl8152 *tp, bool enable)
{
    uint32_t ocp_data;

    ocp_data = ocp_read_word(tp, MCU_TYPE_USB, USB_UPS_CTRL);
    if (enable)
        ocp_data |= POWER_CUT;
    else
        ocp_data &= ~POWER_CUT;
    ocp_write_word(tp, MCU_TYPE_USB, USB_UPS_CTRL, ocp_data);

    ocp_data = ocp_read_word(tp, MCU_TYPE_USB, USB_PM_CTRL_STATUS);
    ocp_data &= ~RESUME_INDICATE;
    ocp_write_word(tp, MCU_TYPE_USB, USB_PM_CTRL_STATUS, ocp_data);
}

static void rtl_tally_reset(struct usbh_rtl8152 *tp)
{
    uint32_t ocp_data;

    ocp_data = ocp_read_word(tp, MCU_TYPE_PLA, PLA_RSTTALLY);
    ocp_data |= TALLY_RESET;
    ocp_write_word(tp, MCU_TYPE_PLA, PLA_RSTTALLY, ocp_data);
}

static void r8152b_reset_packet_filter(struct usbh_rtl8152 *tp)
{
    uint32_t ocp_data;

    ocp_data = ocp_read_word(tp, MCU_TYPE_PLA, PLA_FMC);
    ocp_data &= ~FMC_FCR_MCU_EN;
    ocp_write_word(tp, MCU_TYPE_PLA, PLA_FMC, ocp_data);
    ocp_data |= FMC_FCR_MCU_EN;
    ocp_write_word(tp, MCU_TYPE_PLA, PLA_FMC, ocp_data);
}

static inline void r8153b_rx_agg_chg_indicate(struct usbh_rtl8152 *tp)
{
    ocp_write_byte(tp, MCU_TYPE_USB, USB_UPT_RXDMA_OWN,
                   OWN_UPDATE | OWN_CLEAR);
}

static void rxdy_gated_en(struct usbh_rtl8152 *tp, bool enable)
{
    uint32_t ocp_data;

    ocp_data = ocp_read_word(tp, MCU_TYPE_PLA, PLA_MISC_1);
    if (enable)
        ocp_data |= RXDY_GATED_EN;
    else
        ocp_data &= ~RXDY_GATED_EN;
    ocp_write_word(tp, MCU_TYPE_PLA, PLA_MISC_1, ocp_data);
}

static inline uint16_t rtl8152_get_speed(struct usbh_rtl8152 *tp)
{
    return ocp_read_word(tp, MCU_TYPE_PLA, PLA_PHYSTATUS);
}

static void rtl_set_eee_plus(struct usbh_rtl8152 *tp)
{
    if (tp->eee_en && (rtl8152_get_speed(tp) & _10bps))
        rtl_eee_plus_en(tp, true);
    else
        rtl_eee_plus_en(tp, false);
}

static void rtl8152_nic_reset(struct usbh_rtl8152 *tp)
{
    uint32_t ocp_data;
    int i;

    switch (tp->version) {
        case RTL_TEST_01:
        case RTL_VER_10:
        case RTL_VER_11:
            ocp_data = ocp_read_byte(tp, MCU_TYPE_PLA, PLA_CR);
            ocp_data &= ~CR_TE;
            ocp_write_byte(tp, MCU_TYPE_PLA, PLA_CR, ocp_data);

            ocp_data = ocp_read_word(tp, MCU_TYPE_USB, USB_BMU_RESET);
            ocp_data &= ~BMU_RESET_EP_IN;
            ocp_write_word(tp, MCU_TYPE_USB, USB_BMU_RESET, ocp_data);

            ocp_data = ocp_read_word(tp, MCU_TYPE_USB, USB_USB_CTRL);
            ocp_data |= CDC_ECM_EN;
            ocp_write_word(tp, MCU_TYPE_USB, USB_USB_CTRL, ocp_data);

            ocp_data = ocp_read_byte(tp, MCU_TYPE_PLA, PLA_CR);
            ocp_data &= ~CR_RE;
            ocp_write_byte(tp, MCU_TYPE_PLA, PLA_CR, ocp_data);

            ocp_data = ocp_read_word(tp, MCU_TYPE_USB, USB_BMU_RESET);
            ocp_data |= BMU_RESET_EP_IN;
            ocp_write_word(tp, MCU_TYPE_USB, USB_BMU_RESET, ocp_data);

            ocp_data = ocp_read_word(tp, MCU_TYPE_USB, USB_USB_CTRL);
            ocp_data &= ~CDC_ECM_EN;
            ocp_write_word(tp, MCU_TYPE_USB, USB_USB_CTRL, ocp_data);
            break;

        default:
            ocp_write_byte(tp, MCU_TYPE_PLA, PLA_CR, CR_RST);

            for (i = 0; i < 1000; i++) {
                if (!(ocp_read_byte(tp, MCU_TYPE_PLA, PLA_CR) & CR_RST) ||
                    tp->io_error < 0)
                    break;
                usb_osal_msleep(1);
            }
            break;
    }
}

static void rtl_disable(struct usbh_rtl8152 *tp)
{
    uint32_t ocp_data;
    int i;

    ocp_data = ocp_read_dword(tp, MCU_TYPE_PLA, PLA_RCR);
    ocp_data &= ~RCR_ACPT_ALL;
    ocp_write_dword(tp, MCU_TYPE_PLA, PLA_RCR, ocp_data);

    rxdy_gated_en(tp, true);

    for (i = 0; i < 1000; i++) {
        ocp_data = ocp_read_byte(tp, MCU_TYPE_PLA, PLA_OOB_CTRL);
        if ((ocp_data & FIFO_EMPTY) == FIFO_EMPTY || tp->io_error < 0)
            break;
        usb_osal_msleep(1);
    }

    for (i = 0; i < 1000; i++) {
        if ((ocp_read_word(tp, MCU_TYPE_PLA, PLA_TCR0) & TCR0_TX_EMPTY) ||
            tp->io_error < 0)
            break;
        usb_osal_msleep(1);
    }

    rtl8152_nic_reset(tp);
}

static void rtl_rx_vlan_en(struct usbh_rtl8152 *tp, bool enable)
{
    uint32_t ocp_data;

    switch (tp->version) {
        case RTL_VER_01:
        case RTL_VER_02:
        case RTL_VER_03:
        case RTL_VER_04:
        case RTL_VER_05:
        case RTL_VER_06:
        case RTL_VER_07:
        case RTL_VER_08:
        case RTL_VER_09:
        case RTL_VER_14:
            ocp_data = ocp_read_word(tp, MCU_TYPE_PLA, PLA_CPCR);
            if (enable)
                ocp_data |= CPCR_RX_VLAN;
            else
                ocp_data &= ~CPCR_RX_VLAN;
            ocp_write_word(tp, MCU_TYPE_PLA, PLA_CPCR, ocp_data);
            break;

        case RTL_TEST_01:
        case RTL_VER_10:
        case RTL_VER_11:
        case RTL_VER_12:
        case RTL_VER_13:
        case RTL_VER_15:
        default:
            ocp_data = ocp_read_word(tp, MCU_TYPE_PLA, PLA_RCR1);
            if (enable)
                ocp_data |= OUTER_VLAN | INNER_VLAN;
            else
                ocp_data &= ~(OUTER_VLAN | INNER_VLAN);
            ocp_write_word(tp, MCU_TYPE_PLA, PLA_RCR1, ocp_data);
            break;
    }
}

static void wait_oob_link_list_ready(struct usbh_rtl8152 *tp)
{
    uint32_t ocp_data;
    int i;

    for (i = 0; i < 1000; i++) {
        ocp_data = ocp_read_byte(tp, MCU_TYPE_PLA, PLA_OOB_CTRL);
        if ((ocp_data & LINK_LIST_READY) || tp->io_error < 0)
            break;
        usb_osal_msleep(1);
    }
}

static void r8153_teredo_off(struct usbh_rtl8152 *tp)
{
    uint32_t ocp_data;

    switch (tp->version) {
        case RTL_VER_01:
        case RTL_VER_02:
        case RTL_VER_03:
        case RTL_VER_04:
        case RTL_VER_05:
        case RTL_VER_06:
        case RTL_VER_07:
            ocp_data = ocp_read_word(tp, MCU_TYPE_PLA, PLA_TEREDO_CFG);
            ocp_data &= ~(TEREDO_SEL | TEREDO_RS_EVENT_MASK |
                          OOB_TEREDO_EN);
            ocp_write_word(tp, MCU_TYPE_PLA, PLA_TEREDO_CFG, ocp_data);
            break;

        case RTL_VER_08:
        case RTL_VER_09:
        case RTL_TEST_01:
        case RTL_VER_10:
        case RTL_VER_11:
        case RTL_VER_12:
        case RTL_VER_13:
        case RTL_VER_14:
        case RTL_VER_15:
        default:
            /* The bit 0 ~ 7 are relative with teredo settings. They are
		 * W1C (write 1 to clear), so set all 1 to disable it.
		 */
            ocp_write_byte(tp, MCU_TYPE_PLA, PLA_TEREDO_CFG, 0xff);
            break;
    }

    ocp_write_word(tp, MCU_TYPE_PLA, PLA_WDT6_CTRL, WDT6_SET_MODE);
    ocp_write_word(tp, MCU_TYPE_PLA, PLA_REALWOW_TIMER, 0);
    ocp_write_dword(tp, MCU_TYPE_PLA, PLA_TEREDO_TIMER, 0);
}

static void r8152b_exit_oob(struct usbh_rtl8152 *tp)
{
    uint32_t ocp_data;

    ocp_data = ocp_read_dword(tp, MCU_TYPE_PLA, PLA_RCR);
    ocp_data &= ~RCR_ACPT_ALL;
    ocp_write_dword(tp, MCU_TYPE_PLA, PLA_RCR, ocp_data);

    rxdy_gated_en(tp, true);
    r8153_teredo_off(tp);
    ocp_write_byte(tp, MCU_TYPE_PLA, PLA_CRWECR, CRWECR_NORAML);
    ocp_write_byte(tp, MCU_TYPE_PLA, PLA_CR, 0x00);

    ocp_data = ocp_read_byte(tp, MCU_TYPE_PLA, PLA_OOB_CTRL);
    ocp_data &= ~NOW_IS_OOB;
    ocp_write_byte(tp, MCU_TYPE_PLA, PLA_OOB_CTRL, ocp_data);

    ocp_data = ocp_read_word(tp, MCU_TYPE_PLA, PLA_SFF_STS_7);
    ocp_data &= ~MCU_BORW_EN;
    ocp_write_word(tp, MCU_TYPE_PLA, PLA_SFF_STS_7, ocp_data);

    wait_oob_link_list_ready(tp);

    ocp_data = ocp_read_word(tp, MCU_TYPE_PLA, PLA_SFF_STS_7);
    ocp_data |= RE_INIT_LL;
    ocp_write_word(tp, MCU_TYPE_PLA, PLA_SFF_STS_7, ocp_data);

    wait_oob_link_list_ready(tp);

    rtl8152_nic_reset(tp);

    /* rx share fifo credit full threshold */
    ocp_write_dword(tp, MCU_TYPE_PLA, PLA_RXFIFO_CTRL0, RXFIFO_THR1_NORMAL);

    if (tp->hport->speed == USB_SPEED_FULL ||
        tp->hport->speed == USB_SPEED_LOW) {
        /* rx share fifo credit near full threshold */
        ocp_write_dword(tp, MCU_TYPE_PLA, PLA_RXFIFO_CTRL1,
                        RXFIFO_THR2_FULL);
        ocp_write_dword(tp, MCU_TYPE_PLA, PLA_RXFIFO_CTRL2,
                        RXFIFO_THR3_FULL);
    } else {
        /* rx share fifo credit near full threshold */
        ocp_write_dword(tp, MCU_TYPE_PLA, PLA_RXFIFO_CTRL1,
                        RXFIFO_THR2_HIGH);
        ocp_write_dword(tp, MCU_TYPE_PLA, PLA_RXFIFO_CTRL2,
                        RXFIFO_THR3_HIGH);
    }

    /* TX share fifo free credit full threshold */
    ocp_write_dword(tp, MCU_TYPE_PLA, PLA_TXFIFO_CTRL, TXFIFO_THR_NORMAL2);

    ocp_write_byte(tp, MCU_TYPE_USB, USB_TX_AGG, TX_AGG_MAX_THRESHOLD);
    ocp_write_dword(tp, MCU_TYPE_USB, USB_RX_BUF_TH, RX_THR_HIGH);
    ocp_write_dword(tp, MCU_TYPE_USB, USB_TX_DMA,
                    TEST_MODE_DISABLE | TX_SIZE_ADJUST1);

    rtl_rx_vlan_en(tp, true);

    ocp_write_word(tp, MCU_TYPE_PLA, PLA_RMS, RTL8152_RMS);

    ocp_data = ocp_read_word(tp, MCU_TYPE_PLA, PLA_TCR0);
    ocp_data |= TCR0_AUTO_FIFO;
    ocp_write_word(tp, MCU_TYPE_PLA, PLA_TCR0, ocp_data);
}

static void r8152b_enter_oob(struct usbh_rtl8152 *tp)
{
    uint32_t ocp_data;

    ocp_data = ocp_read_byte(tp, MCU_TYPE_PLA, PLA_OOB_CTRL);
    ocp_data &= ~NOW_IS_OOB;
    ocp_write_byte(tp, MCU_TYPE_PLA, PLA_OOB_CTRL, ocp_data);

    ocp_write_dword(tp, MCU_TYPE_PLA, PLA_RXFIFO_CTRL0, RXFIFO_THR1_OOB);
    ocp_write_dword(tp, MCU_TYPE_PLA, PLA_RXFIFO_CTRL1, RXFIFO_THR2_OOB);
    ocp_write_dword(tp, MCU_TYPE_PLA, PLA_RXFIFO_CTRL2, RXFIFO_THR3_OOB);

    rtl_disable(tp);

    wait_oob_link_list_ready(tp);

    ocp_data = ocp_read_word(tp, MCU_TYPE_PLA, PLA_SFF_STS_7);
    ocp_data |= RE_INIT_LL;
    ocp_write_word(tp, MCU_TYPE_PLA, PLA_SFF_STS_7, ocp_data);

    wait_oob_link_list_ready(tp);

    ocp_write_word(tp, MCU_TYPE_PLA, PLA_RMS, RTL8152_RMS);

    rtl_rx_vlan_en(tp, true);

    ocp_data = ocp_read_word(tp, MCU_TYPE_PLA, PLA_BDC_CR);
    ocp_data |= ALDPS_PROXY_MODE;
    ocp_write_word(tp, MCU_TYPE_PLA, PLA_BDC_CR, ocp_data);

    ocp_data = ocp_read_byte(tp, MCU_TYPE_PLA, PLA_OOB_CTRL);
    ocp_data |= NOW_IS_OOB | DIS_MCU_CLROOB;
    ocp_write_byte(tp, MCU_TYPE_PLA, PLA_OOB_CTRL, ocp_data);

    rxdy_gated_en(tp, false);

    ocp_data = ocp_read_dword(tp, MCU_TYPE_PLA, PLA_RCR);
    ocp_data |= RCR_APM | RCR_AM | RCR_AB;
    ocp_write_dword(tp, MCU_TYPE_PLA, PLA_RCR, ocp_data);
}

static void r8152b_init(struct usbh_rtl8152 *tp)
{
    uint32_t ocp_data;
    uint16_t data;

    data = r8152_mdio_read(tp, MII_BMCR);
    if (data & BMCR_PDOWN) {
        data &= ~BMCR_PDOWN;
        r8152_mdio_write(tp, MII_BMCR, data);
    }

    tp->chip_ops->set_aldps(tp, false);

    if (tp->version == RTL_VER_01) {
        ocp_data = ocp_read_word(tp, MCU_TYPE_PLA, PLA_LED_FEATURE);
        ocp_data &= ~LED_MODE_MASK;
        ocp_write_word(tp, MCU_TYPE_PLA, PLA_LED_FEATURE, ocp_data);
    }

    r8152_power_cut_en(tp, false);

    ocp_data = ocp_read_word(tp, MCU_TYPE_PLA, PLA_PHY_PWR);
    ocp_data |= TX_10M_IDLE_EN | PFM_PWM_SWITCH;
    ocp_write_word(tp, MCU_TYPE_PLA, PLA_PHY_PWR, ocp_data);
    ocp_data = ocp_read_dword(tp, MCU_TYPE_PLA, PLA_MAC_PWR_CTRL);
    ocp_data &= ~MCU_CLK_RATIO_MASK;
    ocp_data |= MCU_CLK_RATIO | D3_CLK_GATED_EN;
    ocp_write_dword(tp, MCU_TYPE_PLA, PLA_MAC_PWR_CTRL, ocp_data);
    ocp_data = GPHY_STS_MSK | SPEED_DOWN_MSK |
               SPDWN_RXDV_MSK | SPDWN_LINKCHG_MSK;
    ocp_write_word(tp, MCU_TYPE_PLA, PLA_GPHY_INTR_IMR, ocp_data);

    rtl_tally_reset(tp);

    /* enable rx aggregation */
    ocp_data = ocp_read_word(tp, MCU_TYPE_USB, USB_USB_CTRL);
    ocp_data &= ~(RX_AGG_DISABLE | RX_ZERO_EN);
    ocp_write_word(tp, MCU_TYPE_USB, USB_USB_CTRL, ocp_data);
}

static int rtl_enable(struct usbh_rtl8152 *tp)
{
    uint32_t ocp_data;

    r8152b_reset_packet_filter(tp);

    ocp_data = ocp_read_byte(tp, MCU_TYPE_PLA, PLA_CR);
    ocp_data |= CR_RE | CR_TE;
    ocp_write_byte(tp, MCU_TYPE_PLA, PLA_CR, ocp_data);

    switch (tp->version) {
        case RTL_VER_01:
        case RTL_VER_02:
        case RTL_VER_03:
        case RTL_VER_04:
        case RTL_VER_05:
        case RTL_VER_06:
        case RTL_VER_07:
            break;
        default:
            r8153b_rx_agg_chg_indicate(tp);
            break;
    }

    rxdy_gated_en(tp, false);

    return tp->io_error;
}

static int rtl8152_enable(struct usbh_rtl8152 *tp)
{
    rtl_set_eee_plus(tp);

    return rtl_enable(tp);
}

static void rtl8152_disable(struct usbh_rtl8152 *tp)
{
    tp->chip_ops->set_aldps(tp, false);
    rtl_disable(tp);
    tp->chip_ops->set_aldps(tp, true);
}

static void rtl8152_up(struct usbh_rtl8152 *tp)
{
    tp->chip_ops->set_aldps(tp, false);
    r8152b_exit_oob(tp);
    tp->chip_ops->set_aldps(tp, true);
}

static void rtl8152_down(struct usbh_rtl8152 *tp)
{
    r8152_power_cut_en(tp, false);
    tp->chip_ops->set_aldps(tp, false);
    r8152b_enter_oob(tp);
    tp->chip_ops->set_aldps(tp, true);
}

static void rtl8152_set_rx_mode(struct usbh_rtl8152 *tp)
{
    uint32_t ocp_data;
    uint32_t mc_filter[2];

    ocp_data = ocp_read_dword(tp, MCU_TYPE_PLA, PLA_RCR);
    ocp_data &= ~RCR_ACPT_ALL;
    ocp_data |= RCR_AB | RCR_APM;

    ocp_data |= RCR_AM;
    mc_filter[1] = 0xffffffff;
    mc_filter[0] = 0xffffffff;

    pla_ocp_write(tp, PLA_MAR, BYTE_EN_DWORD, sizeof(mc_filter), mc_filter);
    ocp_write_dword(tp, MCU_TYPE_PLA, PLA_RCR, ocp_data);
}

static int rtl8152_set_speed(struct usbh_rtl8152 *tp, uint8_t autoneg, uint16_t speed, uint8_t duplex)
{
    uint16_t bmcr;

    if ((autoneg != AUTONEG_ENABLE && autoneg != AUTONEG_DISABLE) ||
        (duplex != DUPLEX_HALF && duplex != DUPLEX_FULL))
        return -USB_ERR_INVAL;

    if (autoneg == AUTONEG_DISABLE) {
        if (speed == SPEED_10) {
            bmcr = 0;
        } else if (speed == SPEED_100) {
            bmcr = BMCR_SPEED100;
        } else if (speed == SPEED_1000 && tp->supports_gmii) {
            bmcr = BMCR_SPEED1000;
        } else {
            return -USB_ERR_INVAL;
        }

        if (duplex == DUPLEX_FULL)
            bmcr |= BMCR_FULLDPLX;
    } else {
        uint16_t anar, gbcr, old_anar, old_gbcr;

        /* Advertisement registers apply only to autonegotiation. */
        old_anar = anar = r8152_mdio_read(tp, MII_ADVERTISE);
        anar &= ~(ADVERTISE_10HALF | ADVERTISE_10FULL |
                  ADVERTISE_100HALF | ADVERTISE_100FULL);
        if (tp->supports_gmii) {
            old_gbcr = gbcr = r8152_mdio_read(tp, MII_CTRL1000);
            gbcr &= ~(ADVERTISE_1000FULL | ADVERTISE_1000HALF);
        } else {
            old_gbcr = gbcr = 0;
        }

        if (speed == SPEED_10) {
            if (duplex == DUPLEX_FULL)
                anar |= ADVERTISE_10HALF | ADVERTISE_10FULL;
            else
                anar |= ADVERTISE_10HALF;
        } else if (speed == SPEED_100) {
            if (duplex == DUPLEX_FULL) {
                anar |= ADVERTISE_10HALF | ADVERTISE_10FULL;
                anar |= ADVERTISE_100HALF | ADVERTISE_100FULL;
            } else {
                anar |= ADVERTISE_10HALF;
                anar |= ADVERTISE_100HALF;
            }
        } else if (speed == SPEED_1000 && tp->supports_gmii) {
            if (duplex == DUPLEX_FULL) {
                anar |= ADVERTISE_10HALF | ADVERTISE_10FULL;
                anar |= ADVERTISE_100HALF | ADVERTISE_100FULL;
                gbcr |= ADVERTISE_1000FULL | ADVERTISE_1000HALF;
            } else {
                anar |= ADVERTISE_10HALF;
                anar |= ADVERTISE_100HALF;
                gbcr |= ADVERTISE_1000HALF;
            }
        } else {
            return -USB_ERR_INVAL;
        }

        if (tp->supports_gmii && gbcr != old_gbcr)
            r8152_mdio_write(tp, MII_CTRL1000, gbcr);
        if (anar != old_anar)
            r8152_mdio_write(tp, MII_ADVERTISE, anar);

        bmcr = BMCR_ANENABLE | BMCR_ANRESTART;
    }

    /* Reset only after a configuration change marked it necessary. */
    if (tp->phy_reset_pending)
        bmcr |= BMCR_RESET;
    r8152_mdio_write(tp, MII_BMCR, bmcr);

    if (tp->io_error < 0)
        return tp->io_error;

    if (bmcr & BMCR_RESET) {
        /* PHY reset is asynchronous. Finish it before the caller restores
         * power policy or publishes the device. Match the Linux r8152 reset
         * polling interval, but report a reset that never completes. */
        for (unsigned int i = 0; i < 50; i++) {
            usb_osal_msleep(20);
            bmcr = r8152_mdio_read(tp, MII_BMCR);
            /* Register helpers return zero on IO failure; that must not be
             * mistaken for a cleared reset bit. */
            if (tp->io_error < 0)
                return tp->io_error;
            if (!(bmcr & BMCR_RESET)) {
                tp->phy_reset_pending = false;
#ifdef CHERRY_USB_RTL8152_DEBUG
                rt_kprintf("[I/rtl8152] PHY reset complete tick=%u polls=%u bmcr=%04x\n",
                           (unsigned)rt_tick_get(), i + 1, bmcr);
                rtl8152_log_eee_config(tp, "after-reset");
#endif
                return tp->io_error;
            }
        }
        USB_LOG_ERR("PHY reset timeout tick=%u bmcr=%04x\r\n",
                    (unsigned)rt_tick_get(), bmcr);
        return -USB_ERR_TIMEOUT;
    }

    return tp->io_error;
}

int r8152_write_hwaddr(struct usbh_rtl8152 *tp, unsigned char *mac)
{
    unsigned char enetaddr[8] = { 0 };
    usb_memcpy(enetaddr, mac, 6);
    ocp_write_byte(tp, MCU_TYPE_PLA, PLA_CRWECR, CRWECR_CONFIG);
    pla_ocp_write(tp, PLA_IDR, BYTE_EN_SIX_BYTES, 8, enetaddr);
    ocp_write_byte(tp, MCU_TYPE_PLA, PLA_CRWECR, CRWECR_NORAML);
    return tp->io_error;
}

static bool rtl8152_valid_mac(const uint8_t *mac)
{
    uint8_t any = 0;

    for (unsigned int i = 0; i < 6; i++)
        any |= mac[i];
    return any != 0 && !(mac[0] & 1);
}

/* Random bits for a generated MAC address. Read the system RNG device
 * ("hwrng", the PUFS TRNG), which refuses reads before the RNG is ready or
 * while its output is stuck, rather than the raw RNG register. */
static uint32_t rtl8152_random(struct usbh_rtl8152 *tp)
{
    uint32_t value = 0;
    rt_device_t dev = rt_device_find("hwrng");

    if (dev && rt_device_open(dev, RT_DEVICE_OFLAG_RDONLY) == RT_EOK) {
        rt_size_t got = rt_device_read(dev, 0, &value, sizeof(value));

        rt_device_close(dev);
        if (got == sizeof(value))
            return value;
    }
    /* No usable RNG: still avoid one fixed address for every adapter. */
    USB_LOG_WRN("hwrng unavailable, MAC address from tick and USB address\r\n");
    return ((uint32_t)rt_tick_get() * 2654435761u) ^
           (((uint32_t)tp->hport->dev_addr << 16) | ((uint32_t)tp->hport->port << 8));
}

static int rtl8152_read_mac(struct usbh_rtl8152 *tp, uint16_t reg, uint8_t *mac)
{
    uint8_t addr[8] = { 0 };
    int ret = pla_ocp_read(tp, reg, sizeof(addr), addr);

    if (ret < 0)
        return ret;
    if (!rtl8152_valid_mac(addr)) {
        /* As in Linux, retain a valid adapter address and generate one
         * only as a fallback, with a locally administered unicast prefix,
         * not Realtek's global OUI. */
        uint32_t random = rtl8152_random(tp);
        addr[0] = 0x02;
        addr[1] = 0xe0;
        addr[2] = 0x4c;
        addr[3] = random;
        addr[4] = random >> 8;
        addr[5] = random >> 16;
    }
    usb_memcpy(mac, addr, 6);
    return 0;
}

static int rtl8152_get_mac(struct usbh_rtl8152 *tp, uint8_t *mac)
{
    /* Linux determine_ethernet_addr(): revision 1 uses the active IDR;
     * later revisions keep the factory address in the backup registers. */
    return rtl8152_read_mac(tp, tp->version == RTL_VER_01 ? PLA_IDR : PLA_BACKUP, mac);
}

/* SR9900.sys reads and writes the station address at c2f0/c2f4. */
#define SR9900_IDR 0xc2f0

static int sr9900_get_mac(struct usbh_rtl8152 *tp, uint8_t *mac)
{
    return rtl8152_read_mac(tp, SR9900_IDR, mac);
}

static int sr9900_set_mac(struct usbh_rtl8152 *tp, unsigned char *mac)
{
    uint8_t addr[8] = { 0 };

    usb_memcpy(addr, mac, 6);
    return pla_ocp_write(tp, SR9900_IDR, BYTE_EN_DWORD, sizeof(addr), addr);
}

static int usbh_rtl8152_read_link_status(struct usbh_rtl8152 *rtl8152_class,
                                         bool *connected)
{
    uint32_t phystatus = 0;
    int ret;

    /* The interrupt endpoint reports link-change events, not a reliable
     * snapshot of the current state. Read the PHY status for both initial
     * carrier detection and periodic checks. */
    ret = generic_ocp_read(rtl8152_class, PLA_PHYSTATUS,
                           sizeof(phystatus), &phystatus, MCU_TYPE_PLA);
    RTL8152_STAT(g_rtl8152_stats.phy_link_reads++);
    RTL8152_STAT(g_rtl8152_stats.phy_last_tick = (uint32_t)rt_tick_get());
    if (ret < 0)
    {
        RTL8152_STAT(g_rtl8152_stats.phy_link_errors++);
        return ret;
    }

    RTL8152_STAT(g_rtl8152_stats.phy_last_status = phystatus);
    *connected = (phystatus & LINK_STATUS) != 0;
    return 0;
}

#ifdef CHERRY_USB_RTL8152_DEBUG
/* Snapshot before changing MAC state, so later recovery writes cannot be
 * mistaken for the cause of the original carrier loss. RX owner only. */
static void rtl8152_log_phy_event(struct usbh_rtl8152 *tp, const char *event)
{
    uint16_t status = rtl8152_get_speed(tp);
    uint16_t bmcr = r8152_mdio_read(tp, MII_BMCR);
    uint16_t bmsr_latched = r8152_mdio_read(tp, MII_BMSR);
    uint16_t bmsr = r8152_mdio_read(tp, MII_BMSR);
    uint16_t partner = r8152_mdio_read(tp, MII_LPA);
    uint16_t aldps = ocp_reg_read(tp, OCP_ALDPS_CONFIG);

    if (tp->io_error < 0) {
        rt_kprintf("[I/rtl8152] PHY event=%s tick=%u io_error=%d\n",
                   event, (unsigned)rt_tick_get(), tp->io_error);
        return;
    }
    rt_kprintf("[I/rtl8152] PHY event=%s tick=%u status=%04x bmcr=%04x bmsr_latched=%04x bmsr=%04x partner=%04x aldps=%04x io_error=0\n",
               event, (unsigned)rt_tick_get(), status, bmcr, bmsr_latched,
               bmsr, partner, aldps);
    sr9900_log_phy_access(tp, event);
}

/* Called only by the RX thread while waiting for carrier.
 * Shell diagnostics use cached counters to preserve control-IO ownership. */
static void rtl8152_log_link_wait(struct usbh_rtl8152 *tp, rt_tick_t waited)
{
    uint16_t bmcr = r8152_mdio_read(tp, MII_BMCR);
    uint16_t bmsr_latched = r8152_mdio_read(tp, MII_BMSR);
    uint16_t bmsr = r8152_mdio_read(tp, MII_BMSR);
    uint16_t advertise = r8152_mdio_read(tp, MII_ADVERTISE);
    uint16_t partner = r8152_mdio_read(tp, MII_LPA);
    uint16_t aldps = ocp_reg_read(tp, OCP_ALDPS_CONFIG);
    uint16_t eee_cr = ocp_read_word(tp, MCU_TYPE_PLA, PLA_EEE_CR);
    uint16_t eee_adv = r8152_mmd_read(tp, MDIO_MMD_AN, MDIO_AN_EEE_ADV);
    uint16_t eee_partner = r8152_mmd_read(tp, MDIO_MMD_AN, MDIO_AN_EEE_LPABLE);

    /* Read BMSR twice because link status can be latched low. */
#ifdef CHERRY_USB_RTL8152_STATS
    USB_LOG_WRN("Link wait tick=%u waited_ticks=%u phy=%08x reads=%u errors=%u\r\n",
                (unsigned)rt_tick_get(), (unsigned)waited,
                g_rtl8152_stats.phy_last_status,
                g_rtl8152_stats.phy_link_reads,
                g_rtl8152_stats.phy_link_errors);
#else
    USB_LOG_WRN("Link wait tick=%u waited_ticks=%u\r\n",
                (unsigned)rt_tick_get(), (unsigned)waited);
#endif
    USB_LOG_WRN("PHY bmcr=%04x bmsr_latched=%04x bmsr=%04x advertise=%04x partner=%04x aldps=%04x io_error=%d\r\n",
                bmcr, bmsr_latched, bmsr, advertise, partner, aldps, tp->io_error);
    USB_LOG_WRN("PHY EEE cr=%04x advertise=%04x partner=%04x io_error=%d\r\n",
                eee_cr, eee_adv, eee_partner, tp->io_error);
    rtl8152_log_eee_config(tp, "link-wait");
}
#endif


struct rtl8152_link_recovery {
    rt_tick_t last_attempt;
    unsigned int attempts;
};

static int sr9900_recover_initial_link(struct usbh_rtl8152 *tp,
                                       struct rtl8152_link_recovery *recovery)
{
    rt_tick_t now = rt_tick_get();
    uint16_t bmcr, bmsr;
    int ret;

    /* SR9900 can remain in autonegotiation indefinitely after USB startup.
     * Run only in the RX thread before starting RX, so indirect PHY
     * accesses cannot race another register user. Bound the
     * attempts per attachment: an unplugged cable must not cause a reset
     * loop, and a healthy RTL8152 must retain its normal startup sequence. */
    if (!usbh_rtl8152_is_active(tp) ||
        tp->connect_status || recovery->attempts >= 2 ||
        (rt_tick_t)(now - recovery->last_attempt) < rt_tick_from_millisecond(10000))
        return 0;
    if (tp->io_error < 0)
        return tp->io_error;

    recovery->last_attempt = now;
    r8152_mdio_read(tp, MII_BMSR); /* Clear latched-low link status. */
    bmsr = r8152_mdio_read(tp, MII_BMSR);
    bmcr = r8152_mdio_read(tp, MII_BMCR);
    if (tp->io_error < 0)
        return tp->io_error;
    if ((bmsr & BMSR_LSTATUS) || !(bmcr & BMCR_ANENABLE) ||
        (bmcr & (BMCR_RESET | BMCR_PDOWN)))
        return 0;

    ++recovery->attempts;
    USB_LOG_WRN("SR9900 link recovery attempt=%u tick=%u bmcr=%04x bmsr=%04x\r\n",
                recovery->attempts, (unsigned)now, bmcr, bmsr);
    if (recovery->attempts == 1) {
        /* First retry normal negotiation without changing advertisement. */
        r8152_mdio_write(tp, MII_BMCR, bmcr | BMCR_ANRESTART);
    } else {
        /* If restarting negotiation did not help, cycle PHY power and
         * restore the configured PHY policy before its asynchronous reset.
         * No USB reset or speed/duplex fallback is involved. */
        r8152_mdio_write(tp, MII_BMCR, (bmcr & ~BMCR_ANRESTART) | BMCR_PDOWN);
        if (tp->io_error < 0)
            return tp->io_error;
        usb_osal_msleep(20);
        if (!usbh_rtl8152_is_active(tp))
            return -USB_ERR_NODEV;
        r8152_mdio_write(tp, MII_BMCR, bmcr & ~(BMCR_PDOWN | BMCR_ANRESTART));
        if (tp->io_error < 0)
            return tp->io_error;
        usb_osal_msleep(20);
        if (!usbh_rtl8152_is_active(tp))
            return -USB_ERR_NODEV;
        tp->chip_ops->hw_phy_cfg(tp);
        if (tp->io_error < 0)
            return tp->io_error;
        ret = tp->chip_ops->set_speed(tp, AUTONEG_ENABLE, SPEED_100, DUPLEX_FULL);
        if (ret < 0)
            return ret;
        /* PHY reset restores ALDPS defaults. Restore the configured policy
         * here just as sr9900_start() does after the initial reset. */
        tp->chip_ops->set_aldps(tp, true);
    }
    return tp->io_error;
}

static int rtl8152_start(struct usbh_rtl8152 *tp)
{
    int ret = tp->chip_ops->set_speed(tp, AUTONEG_ENABLE,
                                    tp->supports_gmii ? SPEED_1000 : SPEED_100,
                                    DUPLEX_FULL);
    if (ret < 0)
        return ret;
    tp->chip_ops->up(tp);
    return tp->io_error;
}

static int sr9900_start(struct usbh_rtl8152 *tp)
{
    int ret;

    /* SR9900.sys 2.0.7.0 enables MAC RX/TX (PLA_CR = 0x0c) before
     * restarting the PHY (BMCR = 0x9200). up() only prepares the FIFO and
     * leaves the MAC disabled; complete that enable before negotiation.
     * Carrier is still published only after the RX URBs have been posted.
     * Keep the genuine RTL8152 startup in its own callback. */
    tp->chip_ops->up(tp);
    if (tp->io_error < 0)
        return tp->io_error;
    ret = tp->chip_ops->enable(tp);
    if (ret < 0)
        return ret;
    ret = tp->chip_ops->set_speed(tp, AUTONEG_ENABLE, SPEED_100, DUPLEX_FULL);
    if (ret < 0)
        return ret;

    /* Reset can restore ALDPS defaults. up() ran before reset, so it can no
     * longer supply this final write; preserve the SR9900 disabled policy. */
    tp->chip_ops->set_aldps(tp, true);
    return tp->io_error;
}

static const struct rtl8152_chip_ops rtl8152_chip_ops = {
    .name = "RTL8152",
    .rx_urb_count = RTL8152_MAX_RX,
    .init = r8152b_init,
    .hw_phy_cfg = r8152b_hw_phy_cfg,
    .start = rtl8152_start,
    .set_eee = r8152_eee_en,
    .set_aldps = r8152_aldps_en,
    .set_speed = rtl8152_set_speed,
    .get_mac = rtl8152_get_mac,
    .set_mac = r8152_write_hwaddr,
    .enable = rtl8152_enable,
    .disable = rtl8152_disable,
    .up = rtl8152_up,
    .down = rtl8152_down,
};

static const struct rtl8152_chip_ops sr9900_chip_ops = {
    .name = "SR9900",
    .rx_urb_count = 1,
    .init = r8152b_init,
    .hw_phy_cfg = r8152b_hw_phy_cfg,
    .start = sr9900_start,
    .set_eee = sr9900_eee_en,
    .set_aldps = sr9900_aldps_en,
    .set_speed = rtl8152_set_speed,
    .get_mac = sr9900_get_mac,
    .set_mac = sr9900_set_mac,
    .enable = rtl8152_enable,
    .disable = rtl8152_disable,
    .up = rtl8152_up,
    .down = rtl8152_down,
    .recover_initial_link = sr9900_recover_initial_link,
};

static int rtl_ops_init(struct usbh_rtl8152 *tp)
{
    /* Only the supported 10/100 revisions use these MAC/PHY operations.
     * Do not bind a gigabit revision merely because its USB ID matches. */
    switch (tp->version) {
        case RTL_VER_01:
        case RTL_VER_02:
        case RTL_VER_07:
            break;
        default:
            USB_LOG_ERR("Unsupported rtl version:%d\r\n", tp->version);
            return -USB_ERR_NODEV;
    }

    if (usbh_rtl8152_is_sr9900(tp)) {
        tp->chip_ops = &sr9900_chip_ops;
    } else if (tp->hport &&
               tp->hport->device_desc.idVendor == VENDOR_ID_REALTEK &&
               tp->hport->device_desc.idProduct == PRODUCT_ID_RTL8152) {
        tp->chip_ops = &rtl8152_chip_ops;
    } else {
        return -USB_ERR_NODEV;
    }
    tp->rx_urb_count = tp->chip_ops->rx_urb_count;
    tp->rx_buf_sz = CONFIG_USBHOST_RTL8152_ETH_MAX_RX_SEGSZE;
#ifdef CHERRY_USB_RTL8152_EEE
    tp->eee_en = true;
#else
    tp->eee_en = false;
#endif
    tp->eee_adv = MDIO_EEE_100TX;
    return 0;
}

static int rtl8152_recover_initial_link(struct usbh_rtl8152 *tp,
                                       struct rtl8152_link_recovery *state)
{
    if (tp->chip_ops->recover_initial_link)
        return tp->chip_ops->recover_initial_link(tp, state);
    return 0;
}

static int usbh_rtl8152_connect(struct usbh_hubport *hport, uint8_t intf)
{
    struct usb_endpoint_descriptor *ep_desc;
    int ret;

    struct usbh_rtl8152 *rtl8152_class = &g_rtl8152_class;

    if (g_rtl8152_tx_mutex == NULL) {
        g_rtl8152_tx_mutex = usb_osal_mutex_create();
        if (g_rtl8152_tx_mutex == NULL) {
            return -USB_ERR_NOMEM;
        }
    }
    if (g_rtl8152_rx_mutex == NULL) {
        g_rtl8152_rx_mutex = usb_osal_mutex_create();
        if (g_rtl8152_rx_mutex == NULL) {
            return -USB_ERR_NOMEM;
        }
    }
    if (g_rtl8152_tx_available == NULL) {
        g_rtl8152_tx_available = usb_osal_sem_create(RTL8152_MAX_TX);
        if (g_rtl8152_tx_available == NULL) {
            return -USB_ERR_NOMEM;
        }
    }
    if (g_rtl8152_rx_queue == NULL) {
        g_rtl8152_rx_queue = usb_osal_mq_create(RTL8152_MAX_RX);
        if (g_rtl8152_rx_queue == NULL) {
            return -USB_ERR_NOMEM;
        }
    }

    usb_osal_sem_reset(g_rtl8152_tx_available);
    for (unsigned int i = 0; i < RTL8152_MAX_TX; i++) {
        g_rtl8152_tx_context[i].index = i;
        g_rtl8152_tx_context[i].busy = false;
        usb_osal_sem_give(g_rtl8152_tx_available);
    }
    for (unsigned int i = 0; i < RTL8152_MAX_RX; i++) {
        g_rtl8152_rx_context[i].index = i;
        g_rtl8152_rx_context[i].submitted = false;
        g_rtl8152_rx_context[i].status = 0;
        g_rtl8152_rx_context[i].length = 0;
    }
    {
        uintptr_t stale;

        while (usb_osal_mq_recv(g_rtl8152_rx_queue, &stale, 0) == 0) {
        }
    }

    usb_memset(rtl8152_class, 0, sizeof(struct usbh_rtl8152));

    rtl8152_class->hport = hport;
    rtl8152_class->intf = intf;
    rtl8152_class->plug = true;
    rtl8152_class->stop_requested = false;

    if (hport->connection_lost) {
        ret = -USB_ERR_NOTCONN;
        goto probe_failed;
    }

    rtl8152_class->version = usbh_rtl8152_get_version(rtl8152_class);

    if (rtl8152_class->io_error < 0) {
        ret = rtl8152_class->io_error;
        goto probe_failed;
    }
    if (rtl8152_class->version == RTL_VER_UNKNOWN) {
        USB_LOG_ERR("Unknown version 0x%04x\r\n", rtl8152_class->version);
        ret = -USB_ERR_NOTSUPP;
        goto probe_failed;
    } else {
        USB_LOG_DBG("rtl8152 version 0x%04x\r\n", rtl8152_class->version);
    }

    /* MTU range: 68 - 1500 or 9194 */
    rtl8152_class->min_mtu = 68;
    switch (rtl8152_class->version) {
        case RTL_VER_03:
        case RTL_VER_04:
        case RTL_VER_05:
        case RTL_VER_06:
        case RTL_VER_08:
        case RTL_VER_09:
        case RTL_VER_14:
            rtl8152_class->max_mtu = size_to_mtu(9 * 1024);
            break;
        case RTL_VER_10:
        case RTL_VER_11:
            rtl8152_class->max_mtu = size_to_mtu(15 * 1024);
            break;
        case RTL_VER_12:
        case RTL_VER_13:
        case RTL_VER_15:
            rtl8152_class->max_mtu = size_to_mtu(16 * 1024);
            break;
        case RTL_VER_01:
        case RTL_VER_02:
        case RTL_VER_07:
        default:
            rtl8152_class->max_mtu = 1500;
            break;
    }

    rtl8152_class->saved_wolopts = __rtl_get_wol(rtl8152_class);
    if (rtl8152_class->io_error < 0) {
        ret = rtl8152_class->io_error;
        goto probe_failed;
    }
    ret = rtl_ops_init(rtl8152_class);
    if (ret < 0) {
        goto probe_failed;
    }

    rtl8152_class->chip_ops->init(rtl8152_class);
    if (rtl8152_class->io_error < 0) {
        ret = rtl8152_class->io_error;
        goto probe_failed;
    }
    rtl8152_class->chip_ops->hw_phy_cfg(rtl8152_class);
    if (rtl8152_class->io_error < 0) {
        ret = rtl8152_class->io_error;
        goto probe_failed;
    }
    ret = rtl8152_class->chip_ops->start(rtl8152_class);
    if (ret < 0) {
        goto probe_failed;
    }

    if (rtl8152_class->rx_buf_sz > CONFIG_USBHOST_RTL8152_ETH_MAX_RX_SEGSZE) {
        USB_LOG_ERR("rx_buf_sz is overflow, default is %d\r\n", CONFIG_USBHOST_RTL8152_ETH_MAX_RX_SEGSZE);
        ret = -USB_ERR_NOMEM;
        goto probe_failed;
    }

    ret = rtl8152_class->chip_ops->get_mac(rtl8152_class, rtl8152_class->mac);
    if (ret < 0)
        goto probe_failed;
    ret = rtl8152_class->chip_ops->set_mac(rtl8152_class, rtl8152_class->mac);
    if (ret < 0)
        goto probe_failed;

    USB_LOG_DBG("%s MAC address %02x:%02x:%02x:%02x:%02x:%02x\r\n",
                 rtl8152_class->chip_ops->name,
                 rtl8152_class->mac[0],
                 rtl8152_class->mac[1],
                 rtl8152_class->mac[2],
                 rtl8152_class->mac[3],
                 rtl8152_class->mac[4],
                 rtl8152_class->mac[5]);

    for (uint8_t i = 0; i < hport->config.intf[intf].altsetting[0].intf_desc.bNumEndpoints; i++) {
        ep_desc = &hport->config.intf[intf].altsetting[0].ep[i].ep_desc;

        if (USB_GET_ENDPOINT_TYPE(ep_desc->bmAttributes) == USB_ENDPOINT_TYPE_INTERRUPT) {
            if (ep_desc->bEndpointAddress & 0x80) {
                USBH_EP_INIT(rtl8152_class->intin, ep_desc);
            } else {
                ret = -USB_ERR_NOTSUPP;
                goto probe_failed;
            }
        } else {
            if (ep_desc->bEndpointAddress & 0x80) {
                USBH_EP_INIT(rtl8152_class->bulkin, ep_desc);
            } else {
                USBH_EP_INIT(rtl8152_class->bulkout, ep_desc);
            }
        }
    }

    hport->config.intf[intf].priv = rtl8152_class;
    usb_memcpy(hport->config.intf[intf].devname, DEV_FORMAT, CONFIG_USBHOST_DEV_NAMELEN);

    USB_LOG_DBG("Register %s Class:%s\r\n", rtl8152_class->chip_ops->name,
                hport->config.intf[intf].devname);

    ret = usbh_rtl8152_run(rtl8152_class);
    if (ret < 0) {
        hport->config.intf[intf].priv = NULL;
        hport->config.intf[intf].devname[0] = '\0';
        goto probe_failed;
    }
    return 0;

probe_failed:
    rtl8152_class->connect_status = false;
    rtl8152_class->stop_requested = true;
    rtl8152_class->plug = false;
    return ret;
}

static int usbh_rtl8152_disconnect(struct usbh_hubport *hport, uint8_t intf)
{
    int ret = 0;
    bool registered;

    struct usbh_rtl8152 *rtl8152_class = (struct usbh_rtl8152 *)hport->config.intf[intf].priv;

    if (rtl8152_class) {
        rtl8152_class->stop_requested = true;
        rtl8152_class->plug = false;
        registered = hport->config.intf[intf].devname[0] != '\0';
        hport->config.intf[intf].priv = NULL;
        hport->config.intf[intf].devname[0] = '\0';
        usbh_rtl8152_prepare_recovery(rtl8152_class, false);
        /* Wake the RX owner even if no receive URB is pending. */
        usb_osal_mq_send(g_rtl8152_rx_queue, 0);

        if (rtl8152_class->intin) {
            usbh_kill_urb(&rtl8152_class->intin_urb);
        }

        if (registered) {
            USB_LOG_DBG("Unregister rtl8152 Class:%s\r\n", DEV_FORMAT);
            usbh_rtl8152_stop(rtl8152_class);
        }

        usb_memset(rtl8152_class, 0, sizeof(struct usbh_rtl8152));
    }

    return ret;
}

static void usbh_rtl8152_prepare_recovery(struct usbh_rtl8152 *tp,
                                          bool device_alive)
{
    tp->connect_status = false;
    usbh_rtl8152_link_changed(tp, 0);
    usbh_rtl8152_kill_rx_urbs(tp);
    if (g_rtl8152_tx_mutex) {
        usb_osal_mutex_take(g_rtl8152_tx_mutex);
        usbh_rtl8152_kill_tx_urbs(tp);
        usb_osal_mutex_give(g_rtl8152_tx_mutex);
    }
    /* As in Linux set_carrier(), stop transfers before disabling the MAC.
     * The RX thread owns live-device control IO. Disconnect only cancels
     * transfers, so the hub never waits for a control timeout on a dead NIC. */
    if (device_alive && usbh_rtl8152_is_active(tp) && tp->chip_ops)
        tp->chip_ops->disable(tp);
}

#ifdef CHERRY_USB_RTL8152_LINKCHECK
#define CHECK_LINK_DEBOUNCE_CNT 5

static int rtl8152_check_carrier(struct usbh_rtl8152 *tp, unsigned int *down_count)
{
    bool link_up;
    int ret = usbh_rtl8152_read_link_status(tp, &link_up);

    if (ret < 0)
        return ret;
    if (link_up) {
        *down_count = 0;
        /* A TX error may have stopped the data path despite PHY carrier.
         * Re-enable the MAC/RX before publishing that link again. */
        return tp->connect_status ? 0 : 1;
    }
    if (++*down_count < CHECK_LINK_DEBOUNCE_CNT)
        return 0;
#ifdef CHERRY_USB_RTL8152_DEBUG
    rtl8152_log_phy_event(tp, "down");
#endif
    USB_LOG_WRN("Link down\r\n");
    return 1;
}
#endif

void usbh_rtl8152_rx_thread(void *argument)
{
    struct rtl8152_link_recovery recovery = { .last_attempt = rt_tick_get() };
    uint32_t rx_length;
    uint32_t transfer_size;
    uintptr_t message;
    int ret;
    err_t err;
    uint32_t data_offset;
#if defined(CHERRY_USB_RTL8152_STATS) || defined(CHERRY_USB_RTL8152_DEBUG)
    rt_tick_t link_wait_start;
#endif
#ifdef CHERRY_USB_RTL8152_DEBUG
    rt_tick_t link_wait_logged;
#endif
    struct pbuf *p;
    struct netif *netif = (struct netif *)argument;
#ifdef CHERRY_USB_RTL8152_LINKCHECK
    rt_tick_t link_checked;
    unsigned int link_down_count;
#endif

    USB_LOG_DBG("Create rtl8152 rx thread\r\n");
    g_rtl8152_class.rx_thread_running = true;
    // clang-format off
find_class:
    // clang-format on
#ifdef CHERRY_USB_RTL8152_LINKCHECK
    link_down_count = 0;
#endif
    g_rtl8152_class.connect_status = false;
    usbh_rtl8152_link_changed(&g_rtl8152_class, 0);
    if (!usbh_rtl8152_is_active(&g_rtl8152_class)) {
        goto delete;
    }
    g_rtl8152_class.io_error = 0;

#if defined(CHERRY_USB_RTL8152_STATS) || defined(CHERRY_USB_RTL8152_DEBUG)
    link_wait_start = rt_tick_get();
#endif
    RTL8152_STAT(g_rtl8152_stats.link_wait_ticks = 0);
#ifdef CHERRY_USB_RTL8152_DEBUG
    link_wait_logged = link_wait_start;
    rt_kprintf("[I/rtl8152] waiting for link tick=%u\n", (unsigned)rt_tick_get());
#endif
    while (!g_rtl8152_class.stop_requested) {
        bool carrier;

        ret = usbh_rtl8152_read_link_status(&g_rtl8152_class, &carrier);
        if (ret < 0) {
            if (!usbh_rtl8152_is_active(&g_rtl8152_class)) {
                goto delete;
            }
            usb_osal_msleep(100);
            goto find_class;
        }
        RTL8152_STAT(g_rtl8152_stats.link_wait_ticks = (rt_tick_t)(rt_tick_get() - link_wait_start));
        if (carrier)
            break;
        {
            ret = rtl8152_recover_initial_link(&g_rtl8152_class, &recovery);
            if (ret < 0) {
                USB_LOG_ERR("Initial link recovery failed: %d\r\n", ret);
                usb_osal_msleep(100);
                goto find_class;
            }
#ifdef CHERRY_USB_RTL8152_DEBUG
            rt_tick_t now = rt_tick_get();

            if ((rt_tick_t)(now - link_wait_logged) >= rt_tick_from_millisecond(10000)) {
                link_wait_logged = now;
                rtl8152_log_link_wait(&g_rtl8152_class, (rt_tick_t)(now - link_wait_start));
            }
#endif
            usb_osal_msleep(100);
        }
    }

    if (g_rtl8152_class.stop_requested) {
        goto delete;
    }

    /* Initial carrier has arrived. Keep the bounded PHY workaround out
     * of later MAC/RX recovery; a cable disconnect must not reset the PHY. */
    recovery.attempts = 2;

#ifdef CHERRY_USB_RTL8152_DEBUG
    rtl8152_log_phy_event(&g_rtl8152_class, "ready");
#endif
    if (g_rtl8152_class.chip_ops->enable) {
        ret = g_rtl8152_class.chip_ops->enable(&g_rtl8152_class);
        if (ret < 0) {
            usbh_rtl8152_prepare_recovery(&g_rtl8152_class, true);
            goto find_class;
        }
    } else {
        goto delete;
    }

    rtl8152_set_rx_mode(&g_rtl8152_class);
    if (g_rtl8152_class.io_error < 0) {
        usbh_rtl8152_prepare_recovery(&g_rtl8152_class, true);
        goto find_class;
    }

    transfer_size = g_rtl8152_class.rx_buf_sz;
    if (transfer_size == 0 ||
        transfer_size > sizeof(g_rtl8152_rx_buffer[0])) {
        transfer_size = sizeof(g_rtl8152_rx_buffer[0]);
    }

    while (usb_osal_mq_recv(g_rtl8152_rx_queue, &message, 0) == 0) {
    }
    for (unsigned int i = 0; i < g_rtl8152_class.rx_urb_count; i++) {
        ret = usbh_rtl8152_submit_rx(&g_rtl8152_class,
                                     &g_rtl8152_rx_context[i],
                                     transfer_size);
        if (ret < 0) {
            usbh_rtl8152_prepare_recovery(&g_rtl8152_class,
                                          usbh_rtl8152_is_active(&g_rtl8152_class));
            goto find_class;
        }
    }

    /* DHCP may transmit immediately from the link-up callback, so carrier
     * must not be published until all receive URBs are ready for the reply. */
#ifdef CHERRY_USB_RTL8152_DEBUG
    rt_kprintf("[I/rtl8152] RX ready, link up tick=%u rx_urbs=%u\n",
               (unsigned)rt_tick_get(), (unsigned)g_rtl8152_class.rx_urb_count);
#endif
    g_rtl8152_class.connect_status = true;
    usbh_rtl8152_link_changed(&g_rtl8152_class, 1);

#ifdef CHERRY_USB_RTL8152_LINKCHECK
    link_checked = rt_tick_get();
#endif

    while (g_rtl8152_class.plug && !g_rtl8152_class.stop_requested) {
        struct rtl8152_rx_context *context;
        uint8_t *rx_buffer;

        if (!g_rtl8152_class.bulkin || !g_rtl8152_class.hport || !usbh_rtl8152_is_active(&g_rtl8152_class)) {
            goto find_class;
        }
        if (!g_rtl8152_class.connect_status) {
            /* A TX failure wakes this owner even with link polling off. */
            usbh_rtl8152_prepare_recovery(&g_rtl8152_class, true);
            goto find_class;
        }

#ifdef CHERRY_USB_RTL8152_LINKCHECK
        /* One owner serializes PHY windows, MAC resets and RX submission.
         * Check by elapsed time even under continuous packet traffic. */
        if ((rt_tick_t)(rt_tick_get() - link_checked) >= rt_tick_from_millisecond(500)) {
            link_checked = rt_tick_get();
            ret = rtl8152_check_carrier(&g_rtl8152_class, &link_down_count);
            if (ret != 0) {
                usbh_rtl8152_prepare_recovery(&g_rtl8152_class,
                                              usbh_rtl8152_is_active(&g_rtl8152_class));
                goto find_class;
            }
        }
        ret = usb_osal_mq_recv(g_rtl8152_rx_queue, &message, 500);
#else
        ret = usb_osal_mq_recv(g_rtl8152_rx_queue, &message,
                               USB_OSAL_WAITING_FOREVER);
#endif
        if (ret < 0 || message == 0) {
            continue;
        }
        context = (struct rtl8152_rx_context *)message;
        if (context->status < 0) {
            if (!usbh_rtl8152_is_active(&g_rtl8152_class) ||
                g_rtl8152_class.stop_requested) {
                goto delete;
            }
            /* If we are here because the device was unplugged we must not
             * issue further IO on it; only treat the device as alive when the
             * hub still owns the class instance. */
            usbh_rtl8152_prepare_recovery(&g_rtl8152_class,
                                          usbh_rtl8152_is_active(&g_rtl8152_class));
            goto find_class;
        }

        rx_length = context->length;
        rx_buffer = g_rtl8152_rx_buffer[context->index];
        data_offset = 0;

        USB_LOG_DBG("rxlen:%u\r\n", (unsigned)rx_length);
        while (rx_length - data_offset >= sizeof(struct rx_desc)) {
            struct rx_desc *rx_desc =
                (struct rx_desc *)&rx_buffer[data_offset];
            uint32_t packet_length = rx_desc->opts1 & RX_LEN_MASK;
            uint32_t frame_length;
            uint32_t advance;

            if (packet_length < ETH_FCS_LEN ||
                packet_length + sizeof(struct rx_desc) >
                    rx_length - data_offset) {
                RTL8152_STAT(g_rtl8152_stats.rx_descriptor_errors++);
                USB_LOG_ERR("RTL8152 RX descriptor len invalid (%u, remaining %u)\r\n",
                            (unsigned)packet_length,
                            (unsigned)(rx_length - data_offset));
                break;
            }

            frame_length = packet_length - ETH_FCS_LEN;
            USB_LOG_DBG("data_offset:%u, eth len:%u\r\n",
                        (unsigned)data_offset, (unsigned)frame_length);

            if (!(rx_desc->opts1 & RD_CRC)) {
                p = pbuf_alloc(PBUF_RAW, frame_length, PBUF_POOL);
                if (p == NULL) {
                    /*
                     * Data that applications have not read yet can fill the
                     * pool: a few connections with full receive windows are
                     * enough. Use the heap then, as Wi-Fi does, or no frame
                     * gets through until they read. lwIP limits the amount.
                     */
                    p = pbuf_alloc(PBUF_RAW, frame_length, PBUF_RAM);
                }
                if (p != NULL) {
                    err = pbuf_take(
                        p,
                        &rx_buffer[data_offset + sizeof(struct rx_desc)],
                        frame_length);
                    if (err == ERR_OK) {
                        err = netif->input(p, netif);
                    }
                    if (err != ERR_OK) {
                        RTL8152_STAT(g_rtl8152_stats.rx_input_errors++);
                        pbuf_free(p);
                    } else {
                        RTL8152_STAT(g_rtl8152_stats.rx_frames++);
                    }
                } else {
                    RTL8152_STAT(g_rtl8152_stats.rx_pbuf_errors++);
                    USB_LOG_ERR("No memory to alloc pbuf for rtl8152 rx\r\n");
                }
            } else {
                RTL8152_STAT(g_rtl8152_stats.rx_crc_errors++);
            }

            advance = sizeof(struct rx_desc) +
                      USB_ALIGN_UP(packet_length, RX_ALIGN);
            if (advance > rx_length - data_offset) {
                break;
            }
            data_offset += advance;
        }

        ret = usbh_rtl8152_submit_rx(&g_rtl8152_class, context,
                                     transfer_size);
        if (ret < 0) {
            usbh_rtl8152_prepare_recovery(&g_rtl8152_class,
                                          usbh_rtl8152_is_active(&g_rtl8152_class));
            goto find_class;
        }
    }
    // clang-format off
delete:
    USB_LOG_DBG("Delete rtl8152 rx thread\r\n");
    usbh_rtl8152_prepare_recovery(&g_rtl8152_class, false);
    g_rtl8152_class.rx_thread_running = false;
    usb_osal_thread_delete(NULL);
    // clang-format on
}

err_t usbh_rtl8152_linkoutput(struct netif *netif, struct pbuf *p)
{
    struct rtl8152_tx_context *context = NULL;
    struct usbh_urb *urb;
    int ret;
    struct pbuf *q;
    uint8_t *buffer;
    struct tx_desc *tx_desc;
    uint32_t tx_len = p->tot_len + sizeof(struct tx_desc);
    unsigned int i;
    size_t flags;

    if (g_rtl8152_tx_mutex == NULL) {
        return ERR_BUF;
    }

    if (usb_osal_sem_take(g_rtl8152_tx_available,
                          USB_OSAL_WAITING_FOREVER) < 0) {
        return ERR_BUF;
    }

    usb_osal_mutex_take(g_rtl8152_tx_mutex);

    if (!usbh_rtl8152_can_xmit(&g_rtl8152_class)) {
        RTL8152_STAT(g_rtl8152_stats.tx_not_ready++);
#if defined(CHERRY_USB_RTL8152_STATS) && defined(CHERRY_USB_RTL8152_DEBUG)
        if (g_rtl8152_stats.tx_not_ready == 1) {
            USB_LOG_WRN("TX not ready tick=%u active=%d link=%d\r\n",
                        (unsigned)rt_tick_get(),
                        usbh_rtl8152_is_active(&g_rtl8152_class),
                        g_rtl8152_class.connect_status);
        }
#endif
        usb_osal_mutex_give(g_rtl8152_tx_mutex);
        usb_osal_sem_give(g_rtl8152_tx_available);
        return ERR_BUF;
    }

    if (tx_len > sizeof(g_rtl8152_tx_buffer[0])) {
        USB_LOG_ERR("RTL8152 TX frame too large (%u > %u)\r\n", (unsigned)tx_len, (unsigned)sizeof(g_rtl8152_tx_buffer[0]));
        usb_osal_mutex_give(g_rtl8152_tx_mutex);
        usb_osal_sem_give(g_rtl8152_tx_available);
        return ERR_BUF;
    }

    flags = usb_osal_enter_critical_section();
    for (i = 0; i < RTL8152_MAX_TX; i++) {
        if (!g_rtl8152_tx_context[i].busy) {
            context = &g_rtl8152_tx_context[i];
            context->busy = true;
            break;
        }
    }
    usb_osal_leave_critical_section(flags);
    if (context == NULL) {
        usb_osal_mutex_give(g_rtl8152_tx_mutex);
        usb_osal_sem_give(g_rtl8152_tx_available);
        return ERR_BUF;
    }

    tx_desc = (struct tx_desc *)g_rtl8152_tx_buffer[context->index];
    tx_desc->opts1 = p->tot_len | TX_FS | TX_LS;
    tx_desc->opts2 = 0;

    buffer = g_rtl8152_tx_buffer[context->index] + sizeof(struct tx_desc);

    for (q = p; q != NULL; q = q->next) {
        usb_memcpy(buffer, q->payload, q->len);
        buffer += q->len;
    }

    USB_LOG_DBG("txlen:%d\r\n", tx_len);

    urb = &g_rtl8152_class.bulkout_urb[context->index];
    usbh_bulk_urb_fill(urb, g_rtl8152_class.hport,
                       g_rtl8152_class.bulkout,
                       g_rtl8152_tx_buffer[context->index], tx_len, 0,
                       usbh_rtl8152_tx_complete, context);
    urb->transfer_flags = 0;
    if ((tx_len % USB_GET_MAXPACKETSIZE(g_rtl8152_class.bulkout->wMaxPacketSize)) == 0) {
        urb->transfer_flags |= URB_ZERO_PACKET;
    }

    ret = usbh_submit_urb(urb);
    if (ret < 0) {
        RTL8152_STAT(g_rtl8152_stats.tx_errors++);
        RTL8152_STAT(g_rtl8152_stats.tx_submit_errors++);
        RTL8152_STAT(g_rtl8152_stats.tx_last_submit_error = ret);
        USB_LOG_ERR("TX submit failed tick=%u ret=%d len=%u\r\n",
                    (unsigned)rt_tick_get(), ret, (unsigned)tx_len);
        context->busy = false;
        g_rtl8152_class.connect_status = false;
        usb_osal_mq_send(g_rtl8152_rx_queue, 0);
        usb_osal_mutex_give(g_rtl8152_tx_mutex);
        usb_osal_sem_give(g_rtl8152_tx_available);
        return ERR_BUF;
    }

    RTL8152_STAT(g_rtl8152_stats.tx_submitted++);
#if defined(CHERRY_USB_RTL8152_STATS) && defined(CHERRY_USB_RTL8152_DEBUG)
    if (g_rtl8152_stats.tx_submitted == 1) {
        rt_kprintf("[I/rtl8152] first TX submitted tick=%u len=%u\n",
                   (unsigned)rt_tick_get(), (unsigned)tx_len);
    }
#endif

    usb_osal_mutex_give(g_rtl8152_tx_mutex);
    return ERR_OK;
}

#if defined(CHERRY_USB_RTL8152_STATS) && defined(RT_USING_MSH)
/* Software counters only: the RX thread owns register IO after probe. */
static int rtl8152_stats_cmd(int argc, char **argv)
{
    unsigned int i;

    if (argc > 1 && strcmp(argv[1], "reset") == 0) {
        usb_memset(&g_rtl8152_stats, 0, sizeof(g_rtl8152_stats));
        rt_kprintf("rtl8152 stats reset\n");
        return 0;
    }

    const struct rtl8152_chip_ops *chip_ops = g_rtl8152_class.chip_ops;

    rt_kprintf("chip=%s\n", chip_ops ? chip_ops->name : "none");
    rt_kprintf("rtl8152 active=%d link=%d io_error=%d\n",
               usbh_rtl8152_is_active(&g_rtl8152_class),
               g_rtl8152_class.connect_status,
               g_rtl8152_class.io_error);
    rt_kprintf("tx submitted=%u completed=%u errors=%u\n",
               g_rtl8152_stats.tx_submitted,
               g_rtl8152_stats.tx_completed,
               g_rtl8152_stats.tx_errors);
    rt_kprintf("tx submit_errors=%u not_ready=%u last_submit_error=%d\n",
               g_rtl8152_stats.tx_submit_errors,
               g_rtl8152_stats.tx_not_ready,
               g_rtl8152_stats.tx_last_submit_error);
    rt_kprintf("phy reads=%u errors=%u last_status=%08x last_tick=%u link_wait_ms=%u\n",
               g_rtl8152_stats.phy_link_reads,
               g_rtl8152_stats.phy_link_errors,
               g_rtl8152_stats.phy_last_status,
               g_rtl8152_stats.phy_last_tick,
               (uint32_t)((uint64_t)g_rtl8152_stats.link_wait_ticks * 1000 / RT_TICK_PER_SECOND));
    rt_kprintf("rx submitted=%u completed=%u bytes=%u zero=%u errors=%u queue_drops=%u\n",
               g_rtl8152_stats.rx_submitted,
               g_rtl8152_stats.rx_completed,
               g_rtl8152_stats.rx_bytes,
               g_rtl8152_stats.rx_zero_length,
               g_rtl8152_stats.rx_errors,
               g_rtl8152_stats.rx_queue_drops);
    rt_kprintf("rx frames=%u crc_errors=%u descriptor_errors=%u pbuf_errors=%u input_errors=%u\n",
               g_rtl8152_stats.rx_frames,
               g_rtl8152_stats.rx_crc_errors,
               g_rtl8152_stats.rx_descriptor_errors,
               g_rtl8152_stats.rx_pbuf_errors,
               g_rtl8152_stats.rx_input_errors);
    rt_kprintf("rx context completions:");
    for (i = 0; i < RTL8152_MAX_RX; i++) {
        rt_kprintf(" %u", g_rtl8152_stats.rx_context_completed[i]);
    }
    rt_kprintf("\n");
    return 0;
}
MSH_CMD_EXPORT_ALIAS(rtl8152_stats_cmd, rtl8152_stats, show or reset RTL8152 statistics);
#endif

__WEAK int usbh_rtl8152_run(struct usbh_rtl8152 *rtl8152_class)
{
    return 0;
}

__WEAK void usbh_rtl8152_stop(struct usbh_rtl8152 *rtl8152_class)
{
}

__WEAK void usbh_rtl8152_link_changed(struct usbh_rtl8152 *rtl8152_class, int state)
{
}

static const struct usbh_class_driver rtl8152_class_driver = {
    .driver_name = "rtl8152",
    .connect = usbh_rtl8152_connect,
    .disconnect = usbh_rtl8152_disconnect
};

CLASS_INFO_DEFINE const struct usbh_class_info rtl8152_class_info = {
    .match_flags = USB_CLASS_MATCH_VENDOR | USB_CLASS_MATCH_PRODUCT | USB_CLASS_MATCH_INTF_CLASS,
    .class = 0xff,
    .subclass = 0x00,
    .protocol = 0x00,
    .vid = 0x0BDA,
    .pid = 0x8152,
    .class_driver = &rtl8152_class_driver
};

CLASS_INFO_DEFINE const struct usbh_class_info sr9900_rtl8152_class_info = {
    .match_flags = USB_CLASS_MATCH_VENDOR | USB_CLASS_MATCH_PRODUCT | USB_CLASS_MATCH_INTF_CLASS,
    .class = 0xff,
    .subclass = 0x00,
    .protocol = 0x00,
    .vid = VENDOR_ID_SR9900,
    .pid = PRODUCT_ID_SR9900,
    .class_driver = &rtl8152_class_driver
};
