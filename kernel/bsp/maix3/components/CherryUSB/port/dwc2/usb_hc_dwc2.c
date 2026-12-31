/*
 * Copyright (c) 2022, sakumisu
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "usbh_core.h"
#include "usbh_hub.h"
#include "usb_dwc2_reg.h"
#include <rtthread.h>
#include <rthw.h>
#include "board.h"
#include <cache.h>
#include "tick.h"

#define USB_BUF_ALIGN_SIZE (16*1024)
#ifndef CONFIG_USBHOST_PIPE_NUM
#define CONFIG_USBHOST_PIPE_NUM 12
#endif

/*
 * FIFO sizes in 32-bit words, the K230 has 3016. A FIFO has to hold two packets of its kind at
 * least: with room for only one, the next cannot be fetched while the first is on the bus.
 */
#ifndef CONFIG_USB_DWC2_NPTX_FIFO_SIZE
#define CONFIG_USB_DWC2_NPTX_FIFO_SIZE 512
#endif

#ifndef CONFIG_USB_DWC2_PTX_FIFO_SIZE
#define CONFIG_USB_DWC2_PTX_FIFO_SIZE 1024
#endif

#ifndef CONFIG_USB_DWC2_RX_FIFO_SIZE
#define CONFIG_USB_DWC2_RX_FIFO_SIZE 1024
#endif

/* An IN urb holds its channel until the device has data, maybe forever. Keep this many channels
 * for control and OUT transfers, which every device needs to make any progress. */
#define DWC2_CHAN_RESERVED 2

/* Transaction errors in a row before an urb fails, as in the USB specification. */
#define DWC2_MAX_ERRORS 3

/* Longest wait for a channel to stop. It takes a (micro)frame at most. */
#define DWC2_HALT_TIMEOUT_US 1000

#define USB_OTG_GLB     ((USB_OTG_GlobalTypeDef *)(bus->hcd.reg_base))
#define USB_OTG_PCGCCTL *(__IO uint32_t *)((uint32_t)bus->hcd.reg_base + USB_OTG_PCGCCTL_BASE)
#define USB_OTG_HPRT    *(__IO uint32_t *)((uint32_t)bus->hcd.reg_base + USB_OTG_HOST_PORT_BASE)
#define USB_OTG_HOST    ((USB_OTG_HostTypeDef *)(bus->hcd.reg_base + USB_OTG_HOST_BASE))
#define USB_OTG_HC(i)   ((USB_OTG_HostChannelTypeDef *)(bus->hcd.reg_base + USB_OTG_HOST_CHANNEL_BASE + ((i)*USB_OTG_HOST_CHANNEL_SIZE)))
#define USB_OTG_FIFO(i) *(__IO uint32_t *)(bus->hcd.reg_base + USB_OTG_FIFO_BASE + ((i)*USB_OTG_FIFO_SIZE))

struct dwc2_chan {
    uint8_t ep0_state;
    uint16_t num_packets;
    uint32_t xferlen;
    uint32_t buf_len; /* how much of xferlen the caller's buffer has room for */
    uint8_t chidx;
    bool inuse;
    bool halting;      /* has lost its urb, but the core still has to stop it */
    bool zero_packet;  /* sending the zero-length packet at the end of an OUT urb */
    bool do_ping;      /* ask the device whether it has room before sending again */
    uint8_t err_count; /* transaction errors in a row */
    struct usbh_urb *urb;
    uint32_t iso_frame_idx;
    uint8_t *buf;
    uint8_t *buf_align;
    uint8_t align_used;
    int32_t do_split;
    int32_t complete_split;
    uint8_t hub_addr;
    uint8_t hub_port;
    uint16_t ssplit_frame;
};

struct dwc2_hcd {
    volatile bool port_csc;
    volatile bool port_pec;
    volatile bool port_occ;
    struct usbh_urb *waiting; /* urbs without a channel, oldest first */
    struct dwc2_chan chan_pool[CONFIG_USBHOST_PIPE_NUM];
} g_dwc2_hcd[CONFIG_USBHOST_MAX_BUS];

#define DWC2_EP0_STATE_SETUP     0
#define DWC2_EP0_STATE_INDATA    1
#define DWC2_EP0_STATE_OUTDATA   2
#define DWC2_EP0_STATE_INSTATUS  3
#define DWC2_EP0_STATE_OUTSTATUS 4

static inline int dwc2_reset(struct usbh_bus *bus)
{
    volatile uint32_t count = 0U;
    uint32_t greset;
    
    USB_OTG_GLB->GRSTCTL |= USB_OTG_GRSTCTL_CSRST;
    /* Wait for CSftRstDone. */
    do {
        if (++count > 200000U) {
            USB_LOG_INFO("0USB_OTG_GLB->GRSTCTL = 0x%x\n", USB_OTG_GLB->GRSTCTL);
            return -1;
        }
    } while ((USB_OTG_GLB->GRSTCTL & (0x1 << 29)) == 0U);
    
    greset = USB_OTG_GLB->GRSTCTL;
    greset &= ~0x1;
    greset |= (0x1 << 29);
    USB_OTG_GLB->GRSTCTL = greset;

    /* Wait for AHB master IDLE state. */
    do {
        if (++count > 200000U) {
            return -1;
        }
    } while ((USB_OTG_GLB->GRSTCTL & USB_OTG_GRSTCTL_AHBIDL) == 0U);

    return 0;
}

static inline int dwc2_core_init(struct usbh_bus *bus)
{
    int ret;
#if defined(CONFIG_USB_HS)
    /* Init The ULPI Interface */
    USB_OTG_GLB->GUSBCFG &= ~(USB_OTG_GUSBCFG_TSDPS | USB_OTG_GUSBCFG_ULPIFSLS | USB_OTG_GUSBCFG_PHYSEL);

    /* Select vbus source */
    USB_OTG_GLB->GUSBCFG &= ~(USB_OTG_GUSBCFG_ULPIEVBUSD | USB_OTG_GUSBCFG_ULPIEVBUSI);

    //USB_OTG_GLB->GUSBCFG |= USB_OTG_GUSBCFG_ULPIEVBUSD;
    /* Reset after a PHY select */
    ret = dwc2_reset(bus);
#else
    /* Select FS Embedded PHY */
    USB_OTG_GLB->GUSBCFG |= USB_OTG_GUSBCFG_PHYSEL;
    /* Reset after a PHY select */
    ret = dwc2_reset(bus);
#endif
    return ret;
}

static inline void dwc2_set_mode(struct usbh_bus *bus, uint8_t mode)
{
    USB_OTG_GLB->GUSBCFG &= ~(USB_OTG_GUSBCFG_FHMOD | USB_OTG_GUSBCFG_FDMOD);

    if (mode == USB_OTG_MODE_HOST) {
        USB_OTG_GLB->GUSBCFG |= USB_OTG_GUSBCFG_FHMOD;
    } else if (mode == USB_OTG_MODE_DEVICE) {
        USB_OTG_GLB->GUSBCFG |= USB_OTG_GUSBCFG_FDMOD;
    }
}

static inline int dwc2_flush_rxfifo(struct usbh_bus *bus)
{
    volatile uint32_t count = 0;

    USB_OTG_GLB->GRSTCTL = USB_OTG_GRSTCTL_RXFFLSH;

    do {
        if (++count > 200000U) {
            return -1;
        }
    } while ((USB_OTG_GLB->GRSTCTL & USB_OTG_GRSTCTL_RXFFLSH) == USB_OTG_GRSTCTL_RXFFLSH);

    return 0;
}

static inline int dwc2_flush_txfifo(struct usbh_bus *bus, uint32_t num)
{
    volatile uint32_t count = 0U;

    USB_OTG_GLB->GRSTCTL = (USB_OTG_GRSTCTL_TXFFLSH | (num << 6));

    do {
        if (++count > 200000U) {
            return -1;
        }
    } while ((USB_OTG_GLB->GRSTCTL & USB_OTG_GRSTCTL_TXFFLSH) == USB_OTG_GRSTCTL_TXFFLSH);

    return 0;
}

static inline void dwc2_drivebus(struct usbh_bus *bus, uint8_t state)
{
    __IO uint32_t hprt0 = 0U;

    hprt0 = USB_OTG_HPRT;

    hprt0 &= ~(USB_OTG_HPRT_PENA | USB_OTG_HPRT_PCDET |
               USB_OTG_HPRT_PENCHNG | USB_OTG_HPRT_POCCHNG);

    if (((hprt0 & USB_OTG_HPRT_PPWR) == 0U) && (state == 1U)) {
        USB_OTG_HPRT = (USB_OTG_HPRT_PPWR | hprt0);
    }
    if (((hprt0 & USB_OTG_HPRT_PPWR) == USB_OTG_HPRT_PPWR) && (state == 0U)) {
        USB_OTG_HPRT = ((~USB_OTG_HPRT_PPWR) & hprt0);
    }
}

static inline uint8_t usbh_get_port_speed(struct usbh_bus *bus, const uint8_t port)
{
    __IO uint32_t hprt0 = 0U;
    uint8_t speed;

    hprt0 = USB_OTG_HPRT;

    speed = (hprt0 & USB_OTG_HPRT_PSPD) >> 17;

    if (speed == HPRT0_PRTSPD_HIGH_SPEED) {
        return USB_SPEED_HIGH;
    } else if (speed == HPRT0_PRTSPD_FULL_SPEED) {
        return USB_SPEED_FULL;
    } else if (speed == HPRT0_PRTSPD_LOW_SPEED) {
        return USB_SPEED_LOW;
    } else {
        return USB_SPEED_UNKNOWN;
    }
}

static inline void dwc2_chan_char_init(struct usbh_bus *bus, uint8_t ch_num, uint8_t devaddr, uint8_t ep_addr, uint8_t ep_type, uint16_t ep_mps, uint8_t speed)
{
    uint32_t regval;

    /* Program the HCCHAR register */
    regval = (((uint32_t)ep_mps << USB_OTG_HCCHAR_MPSIZ_Pos) & USB_OTG_HCCHAR_MPSIZ) |
             ((((uint32_t)ep_addr & 0x7FU) << USB_OTG_HCCHAR_EPNUM_Pos) & USB_OTG_HCCHAR_EPNUM) |
             (((uint32_t)ep_type << USB_OTG_HCCHAR_EPTYP_Pos) & USB_OTG_HCCHAR_EPTYP) |
             USB_OTG_HCCHAR_MC_0 | /* one transaction at a time, 0 is reserved */
             (((uint32_t)devaddr << USB_OTG_HCCHAR_DAD_Pos) & USB_OTG_HCCHAR_DAD);

    if ((ep_addr & 0x80U) == 0x80U) {
        regval |= USB_OTG_HCCHAR_EPDIR;
    }

    /* LS device plugged to HUB */
    if ((speed == USB_SPEED_LOW) && (usbh_get_port_speed(bus, 0) != USB_SPEED_LOW)) {
        regval |= USB_OTG_HCCHAR_LSDEV;
    }

    if (ep_type == USB_ENDPOINT_TYPE_INTERRUPT) {
        regval |= USB_OTG_HCCHAR_ODDFRM;
    }

    USB_OTG_HC((uint32_t)ch_num)->HCCHAR = regval;
}

static inline void dwc2_chan_splt_init(struct usbh_bus *bus, uint8_t ch_num)
{
    struct dwc2_chan *chan;
    uint32_t hcsplt;

    chan = &g_dwc2_hcd[bus->hcd.hcd_id].chan_pool[ch_num];

    if (chan->do_split) {
        hcsplt = USB_OTG_HCSPLT_SPLITEN;
        hcsplt |= (chan->hub_addr << USB_OTG_HCSPLT_HUBADDR_Pos);
        hcsplt |= chan->hub_port;

        if (chan->complete_split) {
            hcsplt |= USB_OTG_HCSPLT_COMPLSPLT;
        } else {
            hcsplt &= ~USB_OTG_HCSPLT_COMPLSPLT;
        }

        USB_OTG_HC((uint32_t)ch_num)->HCSPLT = hcsplt;
    } else {
        USB_OTG_HC((uint32_t)ch_num)->HCSPLT = 0;
    }
}

static void dwc2_chan_init(struct usbh_bus *bus, uint8_t ch_num, uint8_t devaddr, uint8_t ep_addr, uint8_t ep_type, uint16_t ep_mps, uint8_t speed)
{
    /* Clear old interrupt conditions for this host channel. */
    USB_OTG_HC((uint32_t)ch_num)->HCINT = 0xFFFFFFFFU;

    /* With DMA the core halts the channel for everything that needs attention. */
    USB_OTG_HC((uint32_t)ch_num)->HCINTMSK = USB_OTG_HCINTMSK_CHHM;

    /* Enable the top level host channel interrupt. */
    USB_OTG_HOST->HAINTMSK |= 1UL << (ch_num & 0xFU);

    dwc2_chan_char_init(bus, ch_num, devaddr, ep_addr, ep_type, ep_mps, speed);
    dwc2_chan_splt_init(bus, ch_num);
}

/* For IN channel HCTSIZ.XferSize is expected to be an integer multiple of ep_mps size.*/
static inline void dwc2_chan_transfer(struct usbh_bus *bus, uint8_t ch_num, uint8_t ep_addr, uint8_t *buf, uint32_t size, uint16_t num_packets, uint8_t pid)
{
    __IO uint32_t tmpreg;
    uint8_t is_oddframe;
    struct dwc2_chan *chan;
    uint8_t *dma_buf;
    uint32_t hctsiz;

    chan = &g_dwc2_hcd[bus->hcd.hcd_id].chan_pool[ch_num];

    /* Initialize the HCTSIZn register */
    hctsiz = (size & USB_OTG_HCTSIZ_XFRSIZ) |
             (((uint32_t)num_packets << 19) & USB_OTG_HCTSIZ_PKTCNT) |
             (((uint32_t)pid << 29) & USB_OTG_HCTSIZ_DPID);
    if (chan->do_ping && !(ep_addr & 0x80U) && pid != HC_PID_SETUP) {
        hctsiz |= USB_OTG_HCTSIZ_DOPING;
    }
    chan->do_ping = false;
    USB_OTG_HC(ch_num)->HCTSIZ = hctsiz;

    chan->buf = buf;

    /* EP0 status stages do not carry a caller buffer, so use the per-channel scratch buffer. */
    if (buf == NULL) {
        dma_buf = chan->buf_align;
        chan->align_used = 1;
    } else if ((((uintptr_t)chan->buf & 0x3fU) != 0U) || ((size % 64U) != 0U) ||
               (((ep_addr & 0x80U) != 0U) && (size > chan->buf_len))) {
        dma_buf = chan->buf_align;
        chan->align_used = 1;
    } else {
        dma_buf = chan->buf;
        chan->align_used = 0;
    }

    if (chan->align_used && (ep_addr & 0x80U) == 0x00U && (chan->buf != NULL) && (size > 0U)) {
        usb_memcpy(chan->buf_align, chan->buf, size);
    }
    rt_hw_cpu_dcache_clean((void *)dma_buf, size);
    /* xfer_buff MUST be 32-bits aligned */
    USB_OTG_HC(ch_num)->HCDMA = (uint32_t)(uintptr_t)dma_buf;

    is_oddframe = (((uint32_t)USB_OTG_HOST->HFNUM & 0x01U) != 0U) ? 0U : 1U;
    USB_OTG_HC(ch_num)->HCCHAR &= ~USB_OTG_HCCHAR_ODDFRM;
    USB_OTG_HC(ch_num)->HCCHAR |= (uint32_t)is_oddframe << 29;

    /* Set host channel enable */
    tmpreg = USB_OTG_HC(ch_num)->HCCHAR;
    tmpreg &= ~USB_OTG_HCCHAR_CHDIS;
    tmpreg |= USB_OTG_HCCHAR_CHENA;
    USB_OTG_HC(ch_num)->HCCHAR = tmpreg;
}

/* Take a channel from its urb and stop it. It is free afterwards, unless the core does not stop it
 * in time: then it stays in use until its interrupt comes. */
static void dwc2_chan_stop(struct usbh_bus *bus, struct dwc2_chan *chan)
{
    USB_OTG_HostChannelTypeDef *hc = USB_OTG_HC(chan->chidx);
    uint64_t start;

    chan->urb = NULL;
    hc->HCINTMSK = 0;

    if (hc->HCCHAR & USB_OTG_HCCHAR_CHENA) {
        /* The core takes the request only with both bits set. */
        hc->HCCHAR |= USB_OTG_HCCHAR_CHDIS | USB_OTG_HCCHAR_CHENA;

        /* No channel stops while the port is disabled. */
        start = cpu_ticks_us();
        while ((hc->HCCHAR & USB_OTG_HCCHAR_CHENA) && (USB_OTG_HPRT & USB_OTG_HPRT_PENA) &&
               (cpu_ticks_us() - start < DWC2_HALT_TIMEOUT_US)) {
        }
    }

    if (hc->HCCHAR & USB_OTG_HCCHAR_CHENA) {
        chan->halting = true;
        hc->HCINTMSK = USB_OTG_HCINTMSK_CHHM;
        return;
    }

    hc->HCINT = 0xFFFFFFFFU;
    chan->inuse = false;
}

static int usbh_reset_port(struct usbh_bus *bus, const uint8_t port)
{
    __IO uint32_t hprt0 = 0U;

    hprt0 = USB_OTG_HPRT;

    hprt0 &= ~(USB_OTG_HPRT_PENA | USB_OTG_HPRT_PCDET |
               USB_OTG_HPRT_PENCHNG | USB_OTG_HPRT_POCCHNG);

    USB_OTG_HPRT = (USB_OTG_HPRT_PRST | hprt0);
    usb_osal_msleep(100U); /* See Note #1 */
    USB_OTG_HPRT = ((~USB_OTG_HPRT_PRST) & hprt0);
    usb_osal_msleep(10U);

    /* The device can be gone by now. The hub driver reads the status, and tries again. */
    for (uint8_t i = 0; i < 20 && !(USB_OTG_HPRT & USB_OTG_HPRT_PENA); i++) {
        usb_osal_msleep(10U);
    }
    return 0;
}

/**
  * @brief  dwc2_get_glb_intstatus: return the global USB interrupt status
  * @retval status
  */
static inline uint32_t dwc2_get_glb_intstatus(struct usbh_bus *bus)
{
    uint32_t tmpreg;

    tmpreg = USB_OTG_GLB->GINTSTS;
    tmpreg &= USB_OTG_GLB->GINTMSK;

    return tmpreg;
}

/*
 * DATA0/DATA1 belongs to the endpoint, not to the urb: several urbs can share an endpoint, and
 * each has to go on where the one before it stopped. Only control transfers start over every
 * time, so theirs is kept in the urb.
 */
static uint8_t dwc2_get_toggle(struct usbh_urb *urb)
{
    uint8_t ep_addr = urb->ep->bEndpointAddress;

    return (urb->hport->ep_toggle[ep_addr >> 7] & (1U << (ep_addr & 0x0f))) ? HC_PID_DATA1 : HC_PID_DATA0;
}

static void dwc2_reset_toggle(struct usbh_hubport *hport, uint8_t ep_addr)
{
    hport->ep_toggle[ep_addr >> 7] &= ~(1U << (ep_addr & 0x0f));
}

static void dwc2_save_toggle(struct usbh_bus *bus, uint8_t ch_num, struct usbh_urb *urb)
{
    uint8_t ep_addr = urb->ep->bEndpointAddress;
    uint8_t pid = (USB_OTG_HC(ch_num)->HCTSIZ & USB_OTG_HCTSIZ_DPID) >> USB_OTG_HCTSIZ_DPID_Pos;

    if (USB_GET_ENDPOINT_TYPE(urb->ep->bmAttributes) == USB_ENDPOINT_TYPE_CONTROL) {
        urb->data_toggle = (pid == HC_PID_DATA0) ? HC_PID_DATA0 : HC_PID_DATA1;
    } else if (pid == HC_PID_DATA0) {
        dwc2_reset_toggle(urb->hport, ep_addr);
    } else {
        urb->hport->ep_toggle[ep_addr >> 7] |= 1U << (ep_addr & 0x0f);
    }
}

/* After these requests the device starts again with DATA0, so the host has to do the same. */
static void dwc2_control_reset_toggles(struct usbh_urb *urb)
{
    struct usb_setup_packet *setup = urb->setup;
    struct usbh_hubport *hport = urb->hport;

    if ((setup->bmRequestType & USB_REQUEST_TYPE_MASK) != USB_REQUEST_STANDARD) {
        return;
    }

    if (setup->bRequest == USB_REQUEST_SET_CONFIGURATION) {
        hport->ep_toggle[0] = 0;
        hport->ep_toggle[1] = 0;
    } else if (setup->bRequest == USB_REQUEST_CLEAR_FEATURE) {
        if ((setup->bmRequestType & USB_REQUEST_RECIPIENT_MASK) == USB_REQUEST_RECIPIENT_ENDPOINT &&
            setup->wValue == USB_FEATURE_ENDPOINT_HALT) {
            dwc2_reset_toggle(hport, setup->wIndex & 0x8f);
        }
    } else if (setup->bRequest == USB_REQUEST_SET_INTERFACE) {
        for (uint8_t i = 0; i < CONFIG_USBHOST_MAX_INTERFACES; i++) {
            struct usbh_interface *intf = &hport->config.intf[i];

            if (intf->altsetting[0].intf_desc.bInterfaceNumber != (setup->wIndex & 0xff)) {
                continue;
            }
            for (uint8_t alt = 0; alt < intf->altsetting_num && alt < CONFIG_USBHOST_MAX_INTF_ALTSETTINGS; alt++) {
                for (uint8_t ep = 0; ep < intf->altsetting[alt].intf_desc.bNumEndpoints && ep < CONFIG_USBHOST_MAX_ENDPOINTS; ep++) {
                    dwc2_reset_toggle(hport, intf->altsetting[alt].ep[ep].ep_desc.bEndpointAddress & 0x8f);
                }
            }
        }
    }
}

/* A free channel for this urb, or NULL. */
static struct dwc2_chan *dwc2_chan_alloc(struct usbh_bus *bus, struct usbh_urb *urb)
{
    struct dwc2_hcd *hcd = &g_dwc2_hcd[bus->hcd.hcd_id];
    struct dwc2_chan *chan = NULL;
    uint8_t free_num = 0;

    for (uint8_t chidx = 0; chidx < CONFIG_USBHOST_PIPE_NUM; chidx++) {
        struct usbh_urb *other = hcd->chan_pool[chidx].urb;

        if (other && other->hport == urb->hport &&
            other->ep->bEndpointAddress == urb->ep->bEndpointAddress) {
            /* One urb at a time: the packets of an endpoint have one order. */
            return NULL;
        }
        if (!hcd->chan_pool[chidx].inuse) {
            free_num++;
            if (chan == NULL) {
                chan = &hcd->chan_pool[chidx];
                chan->chidx = chidx;
            }
        }
    }

    if ((urb->ep->bEndpointAddress & 0x80) && free_num <= DWC2_CHAN_RESERVED) {
        return NULL;
    }
    return chan;
}

/* One channel transfer moves 256 packets at most, *output_size is what it moves. */
static uint16_t dwc2_calculate_packet_num(uint32_t input_size, uint8_t ep_addr, uint16_t ep_mps,
                                          const uint8_t *buf, uint32_t *output_size)
{
    uint32_t num_packets;
    uint32_t max_packets = 256;
    struct dwc2_chan *chan;

    chan = usb_container_of(output_size, struct dwc2_chan, xferlen);
    if (chan->do_split) {
        chan->buf_len = (input_size < ep_mps ? input_size : ep_mps);
        /* The core receives whole packets, see below. */
        chan->xferlen = (ep_addr & 0x80) ? ep_mps : chan->buf_len;
        num_packets = 1;
        goto out;
    }

    /* Keep transfers that must bounce through chan->buf_align within USB_BUF_ALIGN_SIZE. */
    if (buf != NULL && (((uintptr_t)buf & 0x3fU) != 0U)) {
        uint32_t align_packets = USB_BUF_ALIGN_SIZE / ep_mps;
        if (align_packets == 0) {
            align_packets = 1;
        }
        if (max_packets > align_packets) {
            max_packets = align_packets;
        }
    }

    num_packets = (input_size + ep_mps - 1U) / ep_mps;

    if (num_packets > max_packets) {
        num_packets = max_packets;
        input_size = num_packets * ep_mps;
    }

    if (input_size == 0) {
        num_packets = 1;
    }

    chan->buf_len = input_size;

    if (ep_addr & 0x80) {
        /* The core receives whole packets. A last packet that is longer than the rest of the
         * buffer goes through chan->buf_align, the whole packets before it do not need to. */
        if (input_size > ep_mps && (input_size % ep_mps) != 0U) {
            num_packets = input_size / ep_mps;
            chan->buf_len = num_packets * ep_mps;
        }
        input_size = num_packets * ep_mps;
        if (buf != NULL && ((input_size % 64U) != 0U) && (input_size > USB_BUF_ALIGN_SIZE)) {
            uint32_t align_packets = USB_BUF_ALIGN_SIZE / ep_mps;
            if (align_packets == 0) {
                align_packets = 1;
            }
            num_packets = align_packets;
            input_size = num_packets * ep_mps;
            chan->buf_len = input_size;
        }
    } else if (buf != NULL && (((uintptr_t)buf & 0x3fU) == 0U) &&
               ((input_size % 64U) != 0U) && (input_size > USB_BUF_ALIGN_SIZE)) {
        /* Aligned OUT buffer with a non-64B-multiple tail: send a 64B-aligned
         * ep_mps-multiple prefix directly via DMA, leaving the tail <= USB_BUF_ALIGN_SIZE. */
        uint32_t prefix_packets = input_size / ep_mps;
        uint32_t prefix_size = prefix_packets * ep_mps;
        if ((prefix_size % 64U) == 0U && prefix_size > 0U) {
            num_packets = prefix_packets;
            input_size = prefix_size;
        } else {
            uint32_t align_packets = USB_BUF_ALIGN_SIZE / ep_mps;
            if (align_packets == 0) {
                align_packets = 1;
            }
            num_packets = align_packets;
            input_size = num_packets * ep_mps;
        }
    }

    chan->xferlen = input_size;

out:
    return num_packets;
}

static void dwc2_control_urb_init(struct usbh_bus *bus, uint8_t chidx, struct usbh_urb *urb, struct usb_setup_packet *setup, uint8_t *buffer, uint32_t buflen)
{
    struct dwc2_chan *chan;
    uint32_t done_len = 0;

    chan = &g_dwc2_hcd[bus->hcd.hcd_id].chan_pool[chidx];

    if (urb->actual_length > USB_SIZEOF_SETUP_PACKET) {
        done_len = urb->actual_length - USB_SIZEOF_SETUP_PACKET;
    }

    if (chan->ep0_state == DWC2_EP0_STATE_SETUP) /* fill setup */
    {
        chan->num_packets = dwc2_calculate_packet_num(8, 0x00, USB_GET_MAXPACKETSIZE(urb->ep->wMaxPacketSize), (uint8_t *)setup, &chan->xferlen);
        dwc2_chan_init(bus, chidx, urb->hport->dev_addr, 0x00, USB_ENDPOINT_TYPE_CONTROL, USB_GET_MAXPACKETSIZE(urb->ep->wMaxPacketSize), urb->hport->speed);
        dwc2_chan_transfer(bus, chidx, 0x00, (uint8_t *)setup, chan->xferlen, chan->num_packets, HC_PID_SETUP);
    } else if (chan->ep0_state == DWC2_EP0_STATE_INDATA) /* fill in data */
    {
        chan->num_packets = dwc2_calculate_packet_num(setup->wLength - done_len, 0x80, USB_GET_MAXPACKETSIZE(urb->ep->wMaxPacketSize), buffer + done_len, &chan->xferlen);
        dwc2_chan_init(bus, chidx, urb->hport->dev_addr, 0x80, USB_ENDPOINT_TYPE_CONTROL, USB_GET_MAXPACKETSIZE(urb->ep->wMaxPacketSize), urb->hport->speed);
        dwc2_chan_transfer(bus, chidx, 0x80, buffer + done_len, chan->xferlen, chan->num_packets, (chan->do_split || done_len > 0) ? urb->data_toggle : HC_PID_DATA1);
    } else if (chan->ep0_state == DWC2_EP0_STATE_OUTDATA) /* fill out data */
    {
        chan->num_packets = dwc2_calculate_packet_num(setup->wLength - done_len, 0x00, USB_GET_MAXPACKETSIZE(urb->ep->wMaxPacketSize), buffer + done_len, &chan->xferlen);
        dwc2_chan_init(bus, chidx, urb->hport->dev_addr, 0x00, USB_ENDPOINT_TYPE_CONTROL, USB_GET_MAXPACKETSIZE(urb->ep->wMaxPacketSize), urb->hport->speed);
        dwc2_chan_transfer(bus, chidx, 0x00, buffer + done_len, chan->xferlen, chan->num_packets, (chan->do_split || done_len > 0) ? urb->data_toggle : HC_PID_DATA1);
    } else if (chan->ep0_state == DWC2_EP0_STATE_INSTATUS) /* fill in status */
    {
        chan->num_packets = dwc2_calculate_packet_num(0, 0x80, USB_GET_MAXPACKETSIZE(urb->ep->wMaxPacketSize), NULL, &chan->xferlen);
        dwc2_chan_init(bus, chidx, urb->hport->dev_addr, 0x80, USB_ENDPOINT_TYPE_CONTROL, USB_GET_MAXPACKETSIZE(urb->ep->wMaxPacketSize), urb->hport->speed);
        dwc2_chan_transfer(bus, chidx, 0x80, NULL, chan->xferlen, chan->num_packets, HC_PID_DATA1);
    } else if (chan->ep0_state == DWC2_EP0_STATE_OUTSTATUS) /* fill out status */
    {
        chan->num_packets = dwc2_calculate_packet_num(0, 0x00, USB_GET_MAXPACKETSIZE(urb->ep->wMaxPacketSize), NULL, &chan->xferlen);
        dwc2_chan_init(bus, chidx, urb->hport->dev_addr, 0x00, USB_ENDPOINT_TYPE_CONTROL, USB_GET_MAXPACKETSIZE(urb->ep->wMaxPacketSize), urb->hport->speed);
        dwc2_chan_transfer(bus, chidx, 0x00, NULL, chan->xferlen, chan->num_packets, HC_PID_DATA1);
    }
}

static void dwc2_bulk_intr_urb_init(struct usbh_bus *bus, uint8_t chidx, struct usbh_urb *urb, uint8_t *buffer, uint32_t buflen)
{
    struct dwc2_chan *chan;
    uint32_t done_len = urb->actual_length; /* not 0 when the urb takes several transfers */

    chan = &g_dwc2_hcd[bus->hcd.hcd_id].chan_pool[chidx];

    chan->num_packets = dwc2_calculate_packet_num(buflen - done_len, urb->ep->bEndpointAddress, USB_GET_MAXPACKETSIZE(urb->ep->wMaxPacketSize), buffer + done_len, &chan->xferlen);
    dwc2_chan_init(bus, chidx, urb->hport->dev_addr, urb->ep->bEndpointAddress, USB_GET_ENDPOINT_TYPE(urb->ep->bmAttributes), USB_GET_MAXPACKETSIZE(urb->ep->wMaxPacketSize), urb->hport->speed);
    dwc2_chan_transfer(bus, chidx, urb->ep->bEndpointAddress, buffer + done_len, chan->xferlen, chan->num_packets, dwc2_get_toggle(urb));
}

static void dwc2_iso_urb_init(struct usbh_bus *bus, uint8_t chidx, struct usbh_urb *urb, struct usbh_iso_frame_packet *iso_packet)
{
    struct dwc2_chan *chan;

    chan = &g_dwc2_hcd[bus->hcd.hcd_id].chan_pool[chidx];

    chan->num_packets = dwc2_calculate_packet_num(iso_packet->transfer_buffer_length, urb->ep->bEndpointAddress, USB_GET_MAXPACKETSIZE(urb->ep->wMaxPacketSize), iso_packet->transfer_buffer, &chan->xferlen);
    dwc2_chan_init(bus, chidx, urb->hport->dev_addr, urb->ep->bEndpointAddress, USB_ENDPOINT_TYPE_ISOCHRONOUS, USB_GET_MAXPACKETSIZE(urb->ep->wMaxPacketSize), urb->hport->speed);
    dwc2_chan_transfer(bus, chidx, urb->ep->bEndpointAddress, iso_packet->transfer_buffer, chan->xferlen, chan->num_packets, HC_PID_DATA0);
}

/* Start the next transfer of the channel's urb, or repeat the one that failed. */
static void dwc2_chan_start(struct usbh_bus *bus, struct dwc2_chan *chan)
{
    struct usbh_urb *urb = chan->urb;

    if (USB_GET_ENDPOINT_TYPE(urb->ep->bmAttributes) == USB_ENDPOINT_TYPE_CONTROL) {
        dwc2_control_urb_init(bus, chan->chidx, urb, urb->setup, urb->transfer_buffer, urb->transfer_buffer_length);
    } else {
        dwc2_bulk_intr_urb_init(bus, chan->chidx, urb, urb->transfer_buffer, urb->transfer_buffer_length);
    }
}

/* Give channels to the waiting urbs, oldest first. Call with interrupts disabled. */
static void dwc2_schedule(struct usbh_bus *bus)
{
    struct usbh_urb **link = &g_dwc2_hcd[bus->hcd.hcd_id].waiting;
    struct dwc2_chan *chan;
    struct usbh_urb *urb;

    if (!(USB_OTG_HPRT & USB_OTG_HPRT_PENA)) {
        /* A channel started now would never stop. dwc2_port_down() ends the urbs. */
        return;
    }

    while ((urb = *link) != NULL) {
        chan = dwc2_chan_alloc(bus, urb);
        if (chan == NULL) {
            link = &urb->next;
            continue;
        }
        *link = urb->next;
        urb->next = NULL;

        chan->inuse = true;
        chan->halting = false;
        chan->urb = urb;
        chan->buf = NULL;
        chan->align_used = 0;
        chan->zero_packet = false;
        chan->do_ping = false;
        chan->err_count = 0;
        chan->ep0_state = DWC2_EP0_STATE_SETUP;
        chan->do_split = 0;
        chan->complete_split = 0;
        if (urb->hport->speed != USB_SPEED_HIGH &&
            usbh_get_port_speed(bus, 0) == USB_SPEED_HIGH) {
            /* FS/LS device behind a HS hub */
            chan->do_split = 1;
            chan->hub_port = urb->hport->port;
            chan->hub_addr = urb->hport->parent->hub_addr;
        }
        urb->hcpriv = chan;

        dwc2_chan_start(bus, chan);
    }
}

/* The last thing done with an urb that has no channel any more and does not wait for one. */
static void dwc2_urb_end(struct usbh_urb *urb, int errorcode)
{
    usb_osal_sem_t waitsem = urb->waitsem;

    urb->hcpriv = NULL;
    urb->waitsem = NULL;
    urb->errorcode = errorcode;

    if (urb->complete) {
        urb->complete(urb->arg, errorcode < 0 ? errorcode : (int)urb->actual_length);
    }
    if (waitsem) {
        usb_osal_sem_give(waitsem);
    }
}

/* The channel has halted, and its urb is finished. */
static void dwc2_chan_finish(struct usbh_bus *bus, struct dwc2_chan *chan, int errorcode)
{
    struct usbh_urb *urb = chan->urb;

    chan->urb = NULL;
    chan->inuse = false;

    /* First, so that the next urb of the endpoint does not wait for the callback. */
    dwc2_schedule(bus);
    dwc2_urb_end(urb, errorcode);
}

__WEAK void usb_hc_low_level_init(struct usbh_bus *bus)
{
}

__WEAK void usb_hc_low_level_deinit(struct usbh_bus *bus)
{
}

int usb_hc_init(struct usbh_bus *bus)
{
    int ret;

    usb_memset(&g_dwc2_hcd[bus->hcd.hcd_id], 0, sizeof(struct dwc2_hcd));

    for (uint8_t chidx = 0; chidx < CONFIG_USBHOST_PIPE_NUM; chidx++) {
        uint8_t *buf_align = rt_malloc_align(USB_BUF_ALIGN_SIZE, 64);

        if (buf_align == NULL) {
            while (chidx-- > 0) {
                rt_free_align(g_dwc2_hcd[bus->hcd.hcd_id].chan_pool[chidx].buf_align);
            }
            return -USB_ERR_NOMEM;
        }
        g_dwc2_hcd[bus->hcd.hcd_id].chan_pool[chidx].buf_align = buf_align;
    }

    usb_hc_low_level_init(bus);

    USB_LOG_INFO("========== dwc2 hcd params ==========\r\n");
    USB_LOG_INFO("CID:%08x\r\n", USB_OTG_GLB->CID);
    USB_LOG_INFO("GSNPSID:%08x\r\n", USB_OTG_GLB->GSNPSID);
    USB_LOG_INFO("GHWCFG1:%08x\r\n", USB_OTG_GLB->GHWCFG1);
    USB_LOG_INFO("GHWCFG2:%08x\r\n", USB_OTG_GLB->GHWCFG2);
    USB_LOG_INFO("GHWCFG3:%08x\r\n", USB_OTG_GLB->GHWCFG3);
    USB_LOG_INFO("GHWCFG4:%08x\r\n", USB_OTG_GLB->GHWCFG4);

    USB_LOG_INFO("dwc2 has %d channels and dfifo depth(32-bit words) is %d\r\n", ((USB_OTG_GLB->GHWCFG2 & (0x0f << 14)) >> 14) + 1, (USB_OTG_GLB->GHWCFG3 >> 16));

    if (((USB_OTG_GLB->GHWCFG2 & (0x3U << 3)) >> 3) != 2) {
        USB_LOG_ERR("This dwc2 version does not support dma mode, so stop working\r\n");
        while (1) {
        }
    }

    if ((CONFIG_USB_DWC2_RX_FIFO_SIZE + CONFIG_USB_DWC2_NPTX_FIFO_SIZE + CONFIG_USB_DWC2_PTX_FIFO_SIZE) > (USB_OTG_GLB->GHWCFG3 >> 16)) {
        USB_LOG_ERR("Your fifo config is overflow, please check\r\n");
        while (1) {
        }
    }

    USB_OTG_GLB->GAHBCFG &= ~USB_OTG_GAHBCFG_GINT;

    /* This is vendor register */
    USB_OTG_GLB->GCCFG = usbh_get_dwc2_gccfg_conf(bus->hcd.reg_base);

    ret = dwc2_core_init(bus);

    /* Force Host Mode*/
    dwc2_set_mode(bus, USB_OTG_MODE_HOST);
    usb_osal_msleep(50);

    /* Longest wait for a handshake: the PHY delays it, and one that comes too late counts as a
     * transaction error. */
    USB_OTG_GLB->GUSBCFG |= USB_OTG_GUSBCFG_TOCAL;

    /* Restart the Phy Clock */
    USB_OTG_PCGCCTL = 0U;

    dwc2_drivebus(bus, 1);
    usb_osal_msleep(200);

    /* Set default Max speed support */
    USB_OTG_HOST->HCFG &= ~(USB_OTG_HCFG_FSLSS);

    /* Clear all pending HC Interrupts */
    for (uint8_t i = 0U; i < CONFIG_USBHOST_PIPE_NUM; i++) {
        USB_OTG_HC(i)->HCINT = 0xFFFFFFFFU;
        USB_OTG_HC(i)->HCINTMSK = 0U;
    }

    /* Disable all interrupts. */
    USB_OTG_GLB->GINTMSK = 0U;

    /* Clear any pending interrupts */
    USB_OTG_GLB->GINTSTS = 0xFFFFFFFFU;

    /* set Rx FIFO size */
    USB_OTG_GLB->GRXFSIZ = CONFIG_USB_DWC2_RX_FIFO_SIZE;
    USB_OTG_GLB->DIEPTXF0_HNPTXFSIZ = (uint32_t)(((CONFIG_USB_DWC2_NPTX_FIFO_SIZE << 16) & USB_OTG_NPTXFD) | CONFIG_USB_DWC2_RX_FIFO_SIZE);
    USB_OTG_GLB->HPTXFSIZ = (uint32_t)(((CONFIG_USB_DWC2_PTX_FIFO_SIZE << 16) & USB_OTG_HPTXFSIZ_PTXFD) | (CONFIG_USB_DWC2_RX_FIFO_SIZE + CONFIG_USB_DWC2_NPTX_FIFO_SIZE));

    ret = dwc2_flush_txfifo(bus, 0x10U);
    ret = dwc2_flush_rxfifo(bus);

    USB_OTG_GLB->GAHBCFG |= USB_OTG_GAHBCFG_HBSTLEN_4;
    USB_OTG_GLB->GAHBCFG |= USB_OTG_GAHBCFG_DMAEN;

    /* Enable interrupts matching to the Host mode ONLY */
    USB_OTG_GLB->GINTMSK |= (USB_OTG_GINTMSK_PRTIM | USB_OTG_GINTMSK_HCIM |
                             USB_OTG_GINTSTS_DISCINT);

    USB_OTG_GLB->GAHBCFG |= USB_OTG_GAHBCFG_GINT;

    return ret;
}

int usb_hc_deinit(struct usbh_bus *bus)
{
    volatile uint32_t count = 0U;
    uint32_t value;

    USB_OTG_GLB->GAHBCFG &= ~USB_OTG_GAHBCFG_GINT;

    dwc2_flush_txfifo(bus, 0x10U);
    dwc2_flush_rxfifo(bus);

    /* Flush out any leftover queued requests. */
    for (uint32_t i = 0U; i <= 15U; i++) {
        value = USB_OTG_HC(i)->HCCHAR;
        value |= USB_OTG_HCCHAR_CHDIS;
        value &= ~USB_OTG_HCCHAR_CHENA;
        value &= ~USB_OTG_HCCHAR_EPDIR;
        USB_OTG_HC(i)->HCCHAR = value;
    }

    /* Halt all channels to put them into a known state. */
    for (uint32_t i = 0U; i <= 15U; i++) {
        value = USB_OTG_HC(i)->HCCHAR;
        value |= USB_OTG_HCCHAR_CHDIS;
        value |= USB_OTG_HCCHAR_CHENA;
        value &= ~USB_OTG_HCCHAR_EPDIR;
        USB_OTG_HC(i)->HCCHAR = value;

        do {
            if (++count > 1000U) {
                return -USB_ERR_TIMEOUT;
            }
        } while ((USB_OTG_HC(i)->HCCHAR & USB_OTG_HCCHAR_CHENA) == USB_OTG_HCCHAR_CHENA);
    }

    /* Disable all interrupts. */
    USB_OTG_GLB->GINTMSK = 0U;

    /* Clear any pending Host interrupts */
    USB_OTG_HOST->HAINT = 0xFFFFFFFFU;
    USB_OTG_GLB->GINTSTS = 0xFFFFFFFFU;

    dwc2_drivebus(bus, 0);
    usb_osal_msleep(200);

    for (uint8_t chidx = 0; chidx < CONFIG_USBHOST_PIPE_NUM; chidx++) {
        rt_free_align(g_dwc2_hcd[bus->hcd.hcd_id].chan_pool[chidx].buf_align);
    }

    usb_hc_low_level_deinit(bus);
    return 0;
}

uint16_t usbh_get_frame_number(struct usbh_bus *bus)
{
    return (USB_OTG_HOST->HFNUM & USB_OTG_HFNUM_FRNUM);
}

int usbh_roothub_control(struct usbh_bus *bus, struct usb_setup_packet *setup, uint8_t *buf)
{
    __IO uint32_t hprt0;
    uint8_t nports;
    uint8_t port;
    uint32_t status;

    nports = CONFIG_USBHOST_MAX_RHPORTS;
    port = setup->wIndex;
    if (setup->bmRequestType & USB_REQUEST_RECIPIENT_DEVICE) {
        switch (setup->bRequest) {
            case HUB_REQUEST_CLEAR_FEATURE:
                switch (setup->wValue) {
                    case HUB_FEATURE_HUB_C_LOCALPOWER:
                        break;
                    case HUB_FEATURE_HUB_C_OVERCURRENT:
                        break;
                    default:
                        return -USB_ERR_NOTSUPP;
                }
                break;
            case HUB_REQUEST_SET_FEATURE:
                switch (setup->wValue) {
                    case HUB_FEATURE_HUB_C_LOCALPOWER:
                        break;
                    case HUB_FEATURE_HUB_C_OVERCURRENT:
                        break;
                    default:
                        return -USB_ERR_NOTSUPP;
                }
                break;
            case HUB_REQUEST_GET_DESCRIPTOR:
                break;
            case HUB_REQUEST_GET_STATUS:
                usb_memset(buf, 0, 4);
                break;
            default:
                break;
        }
    } else if (setup->bmRequestType & USB_REQUEST_RECIPIENT_OTHER) {
        switch (setup->bRequest) {
            case HUB_REQUEST_CLEAR_FEATURE:
                if (!port || port > nports) {
                    return -USB_ERR_INVAL;
                }

                switch (setup->wValue) {
                    case HUB_PORT_FEATURE_ENABLE:
                        USB_OTG_HPRT &= ~USB_OTG_HPRT_PENA;
                        break;
                    case HUB_PORT_FEATURE_SUSPEND:
                    case HUB_PORT_FEATURE_C_SUSPEND:
                        break;
                    case HUB_PORT_FEATURE_POWER:
                        break;
                    case HUB_PORT_FEATURE_C_CONNECTION:
                        g_dwc2_hcd[bus->hcd.hcd_id].port_csc = 0;
                        break;
                    case HUB_PORT_FEATURE_C_ENABLE:
                        g_dwc2_hcd[bus->hcd.hcd_id].port_pec = 0;
                        break;
                    case HUB_PORT_FEATURE_C_OVER_CURREN:
                        g_dwc2_hcd[bus->hcd.hcd_id].port_occ = 0;
                        break;
                    case HUB_PORT_FEATURE_C_RESET:
                        break;
                    default:
                        return -USB_ERR_NOTSUPP;
                }
                break;
            case HUB_REQUEST_SET_FEATURE:
                if (!port || port > nports) {
                    return -USB_ERR_INVAL;
                }

                switch (setup->wValue) {
                    case HUB_PORT_FEATURE_SUSPEND:
                        break;
                    case HUB_PORT_FEATURE_POWER:
                        USB_OTG_HPRT &= ~USB_OTG_HPRT_PPWR;
                        break;
                    case HUB_PORT_FEATURE_RESET:
                        usbh_reset_port(bus, port);
                        break;

                    default:
                        return -USB_ERR_NOTSUPP;
                }
                break;
            case HUB_REQUEST_GET_STATUS:
                if (!port || port > nports) {
                    return -USB_ERR_INVAL;
                }
                hprt0 = USB_OTG_HPRT;

                status = 0;
                if (g_dwc2_hcd[bus->hcd.hcd_id].port_csc) {
                    status |= (1 << HUB_PORT_FEATURE_C_CONNECTION);
                }
                if (g_dwc2_hcd[bus->hcd.hcd_id].port_pec) {
                    status |= (1 << HUB_PORT_FEATURE_C_ENABLE);
                }
                if (g_dwc2_hcd[bus->hcd.hcd_id].port_occ) {
                    status |= (1 << HUB_PORT_FEATURE_C_OVER_CURREN);
                }

                if (hprt0 & USB_OTG_HPRT_PCSTS) {
                    status |= (1 << HUB_PORT_FEATURE_CONNECTION);
                }
                if (hprt0 & USB_OTG_HPRT_PENA) {
                    status |= (1 << HUB_PORT_FEATURE_ENABLE);
                    if (usbh_get_port_speed(bus, port) == USB_SPEED_LOW) {
                        status |= (1 << HUB_PORT_FEATURE_LOWSPEED);
                    } else if (usbh_get_port_speed(bus, port) == USB_SPEED_HIGH) {
                        status |= (1 << HUB_PORT_FEATURE_HIGHSPEED);
                    }
                }
                if (hprt0 & USB_OTG_HPRT_POCA) {
                    status |= (1 << HUB_PORT_FEATURE_OVERCURRENT);
                }
                if (hprt0 & USB_OTG_HPRT_PRST) {
                    status |= (1 << HUB_PORT_FEATURE_RESET);
                }
                if (hprt0 & USB_OTG_HPRT_PPWR) {
                    status |= (1 << HUB_PORT_FEATURE_POWER);
                }

                usb_memcpy(buf, &status, 4);
                break;
            default:
                break;
        }
    }
    return 0;
}

int usbh_submit_urb(struct usbh_urb *urb)
{
    struct rt_semaphore waitsem;
    struct usbh_urb **link;
    struct usbh_bus *bus;
    uint32_t timeout;
    size_t flags;
    int ret = 0;

    if (!urb || !urb->hport || !urb->ep || !urb->hport->bus) {
        return -USB_ERR_INVAL;
    }

    if (urb->errorcode == -USB_ERR_BUSY) {
        return -USB_ERR_BUSY;
    }

    if (USB_GET_MAXPACKETSIZE(urb->ep->wMaxPacketSize) == 0 ||
        (urb->transfer_buffer == NULL && urb->transfer_buffer_length > USB_BUF_ALIGN_SIZE)) {
        return -USB_ERR_INVAL;
    }

    switch (USB_GET_ENDPOINT_TYPE(urb->ep->bmAttributes)) {
        case USB_ENDPOINT_TYPE_CONTROL:
            if (!urb->setup || urb->setup->wLength > urb->transfer_buffer_length) {
                return -USB_ERR_INVAL;
            }
            break;
        case USB_ENDPOINT_TYPE_ISOCHRONOUS:
            return -USB_ERR_NOTSUPP;
        default:
            break;
    }

    bus = urb->hport->bus;
    timeout = urb->timeout;

    if (timeout > 0 && rt_sem_init(&waitsem, "urb", 0, RT_IPC_FLAG_FIFO) != RT_EOK) {
        return -USB_ERR_NOMEM;
    }

    flags = usb_osal_enter_critical_section();

    /* A channel that is started on a disabled port never stops. */
    if (!(USB_OTG_HPRT & USB_OTG_HPRT_PCSTS) || !(USB_OTG_HPRT & USB_OTG_HPRT_PENA) ||
        !urb->hport->connected || urb->hport->connection_lost) {
        usb_osal_leave_critical_section(flags);
        ret = -USB_ERR_NOTCONN;
        goto out;
    }

    urb->hcpriv = NULL;
    urb->next = NULL;
    urb->waitsem = (timeout > 0) ? &waitsem : NULL;
    urb->errorcode = -USB_ERR_BUSY;
    urb->actual_length = 0;

    for (link = &g_dwc2_hcd[bus->hcd.hcd_id].waiting; *link != NULL; link = &(*link)->next) {
    }
    *link = urb;
    dwc2_schedule(bus);

    usb_osal_leave_critical_section(flags);

    if (timeout > 0) {
        /* wait until timeout or sem give */
        ret = usb_osal_sem_take((usb_osal_sem_t)&waitsem, timeout);
        if (ret < 0) {
            if (usbh_kill_urb(urb) == 0) {
                ret = -USB_ERR_TIMEOUT;
                goto out;
            }
            /* It has ended in the meantime, and giving the semaphore is the last step of that. */
            usb_osal_sem_take((usb_osal_sem_t)&waitsem, USB_OSAL_WAITING_FOREVER);
        }
        ret = urb->errorcode;
    }

out:
    if (timeout > 0) {
        rt_sem_detach(&waitsem);
    }
    return ret;
}

int usbh_kill_urb(struct usbh_urb *urb)
{
    struct dwc2_chan *chan;
    struct usbh_urb **link;
    struct usbh_bus *bus;
    usb_osal_sem_t waitsem;
    size_t flags;

    if (!urb || !urb->hport || !urb->hport->bus) {
        return -USB_ERR_INVAL;
    }

    bus = urb->hport->bus;

    flags = usb_osal_enter_critical_section();

    chan = (struct dwc2_chan *)urb->hcpriv;
    if (chan != NULL) {
        dwc2_chan_stop(bus, chan);
        /* The device may have sent or taken packets before the channel stopped. */
        dwc2_save_toggle(bus, chan->chidx, urb);
        urb->hcpriv = NULL;
    } else {
        for (link = &g_dwc2_hcd[bus->hcd.hcd_id].waiting; *link != NULL && *link != urb; link = &(*link)->next) {
        }
        if (*link == NULL) {
            /* Never submitted, or it has ended. */
            usb_osal_leave_critical_section(flags);
            return -USB_ERR_INVAL;
        }
        *link = urb->next;
        urb->next = NULL;
    }
    waitsem = urb->waitsem;
    urb->waitsem = NULL;
    dwc2_schedule(bus);

    usb_osal_leave_critical_section(flags);

    /* errorcode is still -USB_ERR_BUSY, so the callback cannot submit the urb again. */
    if (urb->complete) {
        urb->complete(urb->arg, -USB_ERR_SHUTDOWN);
    }
    urb->errorcode = -USB_ERR_SHUTDOWN;
    if (waitsem) {
        usb_osal_sem_give(waitsem);
    }

    return 0;
}

static inline uint16_t dwc2_get_frame_num(struct usbh_bus *bus)
{
    uint32_t hfnum;

    hfnum = USB_OTG_HOST->HFNUM;

    return (hfnum & USB_OTG_HFNUM_FRNUM_Msk) >> USB_OTG_HFNUM_FRNUM_Pos;
}

static inline uint16_t dwc2_get_full_frame_num(struct usbh_bus *bus)
{
    uint16_t frame = dwc2_get_frame_num(bus);

    /* USB_OTG_HFNUM_FRNUM_Msk is 0xFFFF，but max frame num is 0x3FFF */
    return ((frame & 0x3FFF) >> 3);
}

/*
 * Take over what the halted channel has moved: everything if the transfer is complete, otherwise
 * the packets that got through. Returns the number of bytes.
 */
static uint32_t dwc2_chan_account(struct usbh_bus *bus, struct dwc2_chan *chan, bool complete)
{
    USB_OTG_HostChannelTypeDef *hc = USB_OTG_HC(chan->chidx);
    struct usbh_urb *urb = chan->urb;
    uint32_t count = chan->xferlen;
    uint32_t copied;

    if (!complete) {
        /* Not XFRSIZ: it counts what went to or from memory, not what the device has taken. */
        count = (chan->num_packets - ((hc->HCTSIZ & USB_OTG_HCTSIZ_PKTCNT) >> USB_OTG_HCTSIZ_PKTCNT_Pos)) *
                USB_GET_MAXPACKETSIZE(urb->ep->wMaxPacketSize);
    } else if (hc->HCCHAR & USB_OTG_HCCHAR_EPDIR) {
        count -= hc->HCTSIZ & USB_OTG_HCTSIZ_XFRSIZ;
    }

    copied = (count < chan->buf_len) ? count : chan->buf_len;

    if ((hc->HCCHAR & USB_OTG_HCCHAR_EPDIR) && count > 0U) {
        if (chan->align_used) {
            rt_hw_cpu_dcache_invalidate((void *)chan->buf_align, count);
            if (chan->buf != NULL && copied > 0U) {
                usb_memcpy(chan->buf, chan->buf_align, copied);
            }
        } else {
            rt_hw_cpu_dcache_invalidate((void *)chan->buf, count);
        }
    }

    urb->actual_length += copied;
    dwc2_save_toggle(bus, chan->chidx, urb);
    return count;
}

/* The transfer is complete: start the next one of the urb, or finish it. */
static void dwc2_chan_complete(struct usbh_bus *bus, struct dwc2_chan *chan)
{
    struct usbh_urb *urb = chan->urb;
    bool more = dwc2_chan_account(bus, chan, true) >= chan->xferlen; /* no short packet */

    chan->err_count = 0;
    chan->complete_split = 0;

    if (USB_GET_ENDPOINT_TYPE(urb->ep->bmAttributes) == USB_ENDPOINT_TYPE_CONTROL) {
        switch (chan->ep0_state) {
            case DWC2_EP0_STATE_SETUP:
                if (urb->setup->wLength == 0) {
                    chan->ep0_state = DWC2_EP0_STATE_INSTATUS;
                } else if (urb->setup->bmRequestType & 0x80) {
                    chan->ep0_state = DWC2_EP0_STATE_INDATA;
                } else {
                    chan->ep0_state = DWC2_EP0_STATE_OUTDATA;
                }
                break;
            case DWC2_EP0_STATE_INDATA:
            case DWC2_EP0_STATE_OUTDATA:
                if (!more || (urb->actual_length - USB_SIZEOF_SETUP_PACKET) >= urb->setup->wLength) {
                    chan->ep0_state = (chan->ep0_state == DWC2_EP0_STATE_INDATA) ? DWC2_EP0_STATE_OUTSTATUS : DWC2_EP0_STATE_INSTATUS;
                }
                break;
            default:
                dwc2_control_reset_toggles(urb);
                dwc2_chan_finish(bus, chan, 0);
                return;
        }
        dwc2_chan_start(bus, chan);
        return;
    }

    if (more && urb->actual_length < urb->transfer_buffer_length) {
        /* Longer than one channel transfer. */
        dwc2_chan_start(bus, chan);
        return;
    }

    if (!(urb->ep->bEndpointAddress & 0x80) && (urb->transfer_flags & URB_ZERO_PACKET) && !chan->zero_packet &&
        urb->actual_length > 0 && (urb->actual_length % USB_GET_MAXPACKETSIZE(urb->ep->wMaxPacketSize)) == 0) {
        /* The device sees the end of the data only by a short packet. */
        chan->zero_packet = true;
        dwc2_chan_start(bus, chan);
        return;
    }

    dwc2_chan_finish(bus, chan, 0);
}

/* A packet got lost or damaged. That happens on a healthy bus too, so send or ask for it again. */
static void dwc2_chan_retry(struct usbh_bus *bus, struct dwc2_chan *chan, uint32_t chan_intstatus)
{
    uint32_t count = 0;

    if (!chan->do_split) {
        count = dwc2_chan_account(bus, chan, false);
        if (count > 0 || (chan_intstatus & (USB_OTG_HCINT_ACK | USB_OTG_HCINT_NAK | USB_OTG_HCINT_NYET))) {
            /* The device is alive: it has taken packets, or answered the PING before this one. */
            chan->err_count = 0;
        }
    }

    /* If all packets got through and only the end is missing, a repeat would send an empty one. */
    if (++chan->err_count >= DWC2_MAX_ERRORS || (count > 0 && count >= chan->xferlen)) {
        dwc2_chan_finish(bus, chan, -USB_ERR_IO);
        return;
    }

    chan->complete_split = 0;
    chan->do_ping = (chan->urb->hport->speed == USB_SPEED_HIGH);
    dwc2_chan_start(bus, chan);
}

static void dwc2_chan_irq_handler(struct usbh_bus *bus, uint8_t ch_num)
{
    struct dwc2_chan *chan = &g_dwc2_hcd[bus->hcd.hcd_id].chan_pool[ch_num];
    uint32_t chan_intstatus = USB_OTG_HC(ch_num)->HCINT;

    if (!(chan_intstatus & USB_OTG_HCINT_CHH)) {
        return;
    }

    /* Now, not at the end: by then the channel can be busy with its next transfer. */
    USB_OTG_HC(ch_num)->HCINT = chan_intstatus;

    if (chan->urb == NULL) {
        if (chan->halting) {
            /* dwc2_chan_stop() has not waited for this one. */
            USB_OTG_HC(ch_num)->HCINTMSK = 0;
            chan->halting = false;
            chan->inuse = false;
            dwc2_schedule(bus);
        }
        return;
    }

    /* An error can come together with an ACK or NAK of the same transfer, so errors are first. */
    if (chan_intstatus & USB_OTG_HCINT_XFRC) {
        dwc2_chan_complete(bus, chan);
    } else if (chan_intstatus & USB_OTG_HCINT_STALL) {
        dwc2_chan_finish(bus, chan, -USB_ERR_STALL);
    } else if (chan_intstatus & USB_OTG_HCINT_AHBERR) {
        dwc2_chan_finish(bus, chan, -USB_ERR_IO);
    } else if (chan_intstatus & USB_OTG_HCINT_BBERR) {
        dwc2_chan_finish(bus, chan, -USB_ERR_BABBLE);
    } else if (chan_intstatus & (USB_OTG_HCINT_TXERR | USB_OTG_HCINT_DTERR)) {
        dwc2_chan_retry(bus, chan, chan_intstatus);
    } else if (chan->do_split) {
        if (chan_intstatus & USB_OTG_HCINT_ACK) {
            /* The hub has taken the SSPLIT, now ask it for the result. */
            chan->complete_split = 1;
            chan->ssplit_frame = dwc2_get_full_frame_num(bus);
        } else if (chan_intstatus & USB_OTG_HCINT_NYET) {
            /* The hub has no result yet: ask again. Only a control transfer has no time limit. */
            chan->complete_split = USB_GET_ENDPOINT_TYPE(chan->urb->ep->bmAttributes) == USB_ENDPOINT_TYPE_CONTROL ||
                                   ((dwc2_get_full_frame_num(bus) - chan->ssplit_frame) & 0x7FF) <= 4;
        } else {
            /* NAK, or too late for this frame: start over with the SSPLIT. */
            if (chan_intstatus & USB_OTG_HCINT_NAK) {
                chan->err_count = 0;
            }
            chan->complete_split = 0;
        }
        dwc2_chan_start(bus, chan);
    } else if (chan_intstatus & (USB_OTG_HCINT_NAK | USB_OTG_HCINT_NYET | USB_OTG_HCINT_FRMOR)) {
        /* An interrupt endpoint without news, or its turn was missed: the class driver polls again. */
        dwc2_chan_finish(bus, chan, -USB_ERR_NAK);
    } else {
        dwc2_chan_retry(bus, chan, chan_intstatus);
    }
}

/*
 * The root port is disabled or has no device any more. Nothing on the bus answers until the port
 * has been reset, so end all urbs now, and let the hub driver enumerate again.
 */
static void dwc2_port_down(struct usbh_bus *bus)
{
    struct dwc2_hcd *hcd = &g_dwc2_hcd[bus->hcd.hcd_id];
    struct usbh_urb *urb;

    for (uint8_t chidx = 0; chidx < CONFIG_USBHOST_PIPE_NUM; chidx++) {
        urb = hcd->chan_pool[chidx].urb;
        if (urb != NULL) {
            dwc2_chan_stop(bus, &hcd->chan_pool[chidx]);
            dwc2_urb_end(urb, -USB_ERR_NOTCONN);
        }
    }

    while ((urb = hcd->waiting) != NULL) {
        hcd->waiting = urb->next;
        urb->next = NULL;
        dwc2_urb_end(urb, -USB_ERR_NOTCONN);
    }

    bus->hcd.roothub.int_buffer[0] = (1 << 1);
    usbh_hub_thread_wakeup(&bus->hcd.roothub);
}

static void dwc2_port_irq_handler(struct usbh_bus *bus)
{
    __IO uint32_t hprt0, hprt0_dup, regval;

    /* Handle Host Port Interrupts */
    hprt0 = USB_OTG_HPRT;
    hprt0_dup = USB_OTG_HPRT;

    hprt0_dup &= ~(USB_OTG_HPRT_PENA | USB_OTG_HPRT_PCDET |
                   USB_OTG_HPRT_PENCHNG | USB_OTG_HPRT_POCCHNG);

    /* Check whether Port Connect detected */
    if ((hprt0 & USB_OTG_HPRT_PCDET) == USB_OTG_HPRT_PCDET) {
        if ((hprt0 & USB_OTG_HPRT_PCSTS) == USB_OTG_HPRT_PCSTS) {
            bus->hcd.roothub.int_buffer[0] = (1 << 1);
            usbh_hub_thread_wakeup(&bus->hcd.roothub);
        }
        hprt0_dup |= USB_OTG_HPRT_PCDET;
        g_dwc2_hcd[bus->hcd.hcd_id].port_csc = 1;
    }

    /* Check whether Port Enable Changed */
    if ((hprt0 & USB_OTG_HPRT_PENCHNG) == USB_OTG_HPRT_PENCHNG) {
        hprt0_dup |= USB_OTG_HPRT_PENCHNG;
        g_dwc2_hcd[bus->hcd.hcd_id].port_pec = 1;

        if ((hprt0 & USB_OTG_HPRT_PENA) == USB_OTG_HPRT_PENA) {
#if defined(CONFIG_USB_HS)
#else
            if ((hprt0 & USB_OTG_HPRT_PSPD) == (HPRT0_PRTSPD_LOW_SPEED << 17)) {
                USB_OTG_HOST->HFIR = 6000U;
                if ((USB_OTG_HOST->HCFG & USB_OTG_HCFG_FSLSPCS) != USB_OTG_HCFG_FSLSPCS_1) {
                    regval = USB_OTG_HOST->HCFG;
                    regval &= ~USB_OTG_HCFG_FSLSPCS;
                    regval |= USB_OTG_HCFG_FSLSPCS_1;
                    USB_OTG_HOST->HCFG = regval;
                }
            } else {
                USB_OTG_HOST->HFIR = 48000U;
                if ((USB_OTG_HOST->HCFG & USB_OTG_HCFG_FSLSPCS) != USB_OTG_HCFG_FSLSPCS_0) {
                    regval = USB_OTG_HOST->HCFG;
                    regval &= ~USB_OTG_HCFG_FSLSPCS;
                    regval |= USB_OTG_HCFG_FSLSPCS_0;
                    USB_OTG_HOST->HCFG = regval;
                }
            }
#endif
        } else {
            dwc2_port_down(bus);
        }
    }

    /* Check for an overcurrent */
    if ((hprt0 & USB_OTG_HPRT_POCCHNG) == USB_OTG_HPRT_POCCHNG) {
        hprt0_dup |= USB_OTG_HPRT_POCCHNG;
        g_dwc2_hcd[bus->hcd.hcd_id].port_occ = 1;
    }
    /* Clear Port Interrupts */
    USB_OTG_HPRT = hprt0_dup;
}

void USBH_IRQHandler(uint8_t busid)
{
    uint32_t gint_status, chan_int;
    struct usbh_bus *bus;

    bus = &g_usbhost_bus[busid];
    gint_status = dwc2_get_glb_intstatus(bus);
    if ((USB_OTG_GLB->GINTSTS & 0x1U) == USB_OTG_MODE_HOST) {
        /* Avoid spurious interrupt */
        if (gint_status == 0) {
            return;
        }

        if (gint_status & USB_OTG_GINTSTS_HPRTINT) {
            dwc2_port_irq_handler(bus);
        }
        if (gint_status & USB_OTG_GINTSTS_DISCINT) {
            g_dwc2_hcd[bus->hcd.hcd_id].port_csc = 1;
            dwc2_port_down(bus);

            USB_OTG_GLB->GINTSTS = USB_OTG_GINTSTS_DISCINT;
        }
        if (gint_status & USB_OTG_GINTSTS_HCINT) {
            chan_int = (USB_OTG_HOST->HAINT & USB_OTG_HOST->HAINTMSK) & 0xFFFFU;
            for (uint8_t i = 0U; i < CONFIG_USBHOST_PIPE_NUM; i++) {
                if ((chan_int & (1UL << (i & 0xFU))) != 0U) {
                    dwc2_chan_irq_handler(bus, i);
                }
            }
            USB_OTG_GLB->GINTSTS = USB_OTG_GINTSTS_HCINT;
        }
    }
}
