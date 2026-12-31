/*
 * Copyright (c) 2024, sakumisu
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "usbh_core.h"
#include "usbh_cdc_ecm.h"

#undef USB_DBG_TAG
#define USB_DBG_TAG "usbh_cdc_ecm"
#include "usb_log.h"

#define DEV_FORMAT "/dev/cdc_ether"

/* general descriptor field offsets */
#define DESC_bLength            0 /** Length offset */
#define DESC_bDescriptorType    1 /** Descriptor type offset */
#define DESC_bDescriptorSubType 2 /** Descriptor subtype offset */

/* interface descriptor field offsets */
#define INTF_DESC_bInterfaceNumber  2 /** Interface number offset */
#define INTF_DESC_bAlternateSetting 3 /** Alternate setting offset */

#define CONFIG_USBHOST_CDC_ECM_PKT_FILTER     0x000C
#define CONFIG_USBHOST_CDC_ECM_ETH_MAX_SEGSZE 1522U

static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t g_cdc_ecm_rx_buffer[USB_ALIGN_UP(CONFIG_USBHOST_CDC_ECM_ETH_MAX_SEGSZE * 4, CONFIG_USB_ALIGN_SIZE)];
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t g_cdc_ecm_tx_buffer[USB_ALIGN_UP(CONFIG_USBHOST_CDC_ECM_ETH_MAX_SEGSZE * 4, CONFIG_USB_ALIGN_SIZE)];
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t g_cdc_ecm_inttx_buffer[USB_ALIGN_UP(16, CONFIG_USB_ALIGN_SIZE)];

static struct usbh_cdc_ecm g_cdc_ecm_class;
static usb_osal_mutex_t g_cdc_ecm_tx_mutex;

static void usbh_cdc_ecm_set_link_state(struct usbh_cdc_ecm *cdc_ecm_class, bool connected)
{
    if (cdc_ecm_class->connect_status != connected) {
        cdc_ecm_class->connect_status = connected;
        usbh_cdc_ecm_link_changed(cdc_ecm_class, connected);
    } else {
        cdc_ecm_class->connect_status = connected;
    }
}

static bool usbh_cdc_ecm_is_active(struct usbh_cdc_ecm *cdc_ecm_class)
{
    return !cdc_ecm_class->stop_requested &&
           usbh_find_class_instance(DEV_FORMAT) == cdc_ecm_class;
}

static bool usbh_cdc_ecm_can_xmit(struct usbh_cdc_ecm *cdc_ecm_class)
{
    return usbh_cdc_ecm_is_active(cdc_ecm_class) &&
           cdc_ecm_class->connect_status &&
           cdc_ecm_class->hport &&
           cdc_ecm_class->bulkout &&
           USB_GET_MAXPACKETSIZE(cdc_ecm_class->bulkout->wMaxPacketSize) != 0;
}

static void usbh_cdc_ecm_handle_rx_error(struct usbh_cdc_ecm *cdc_ecm_class)
{
    usbh_cdc_ecm_set_link_state(cdc_ecm_class, false);
}

static int usbh_cdc_ecm_set_eth_packet_filter(struct usbh_cdc_ecm *cdc_ecm_class, uint16_t filter_value)
{
    struct usb_setup_packet *setup = cdc_ecm_class->hport->setup;

    setup->bmRequestType = USB_REQUEST_DIR_OUT | USB_REQUEST_CLASS | USB_REQUEST_RECIPIENT_INTERFACE;
    setup->bRequest = CDC_REQUEST_SET_ETHERNET_PACKET_FILTER;
    setup->wValue = filter_value;
    setup->wIndex = cdc_ecm_class->ctrl_intf;
    setup->wLength = 0;

    return usbh_control_transfer(cdc_ecm_class->hport, setup, NULL);
}

int usbh_cdc_ecm_get_connect_status(struct usbh_cdc_ecm *cdc_ecm_class)
{
    int ret;

    usbh_int_urb_fill(&cdc_ecm_class->intin_urb, cdc_ecm_class->hport, cdc_ecm_class->intin, g_cdc_ecm_inttx_buffer, 16, USB_OSAL_WAITING_FOREVER, NULL, NULL);
    ret = usbh_submit_urb(&cdc_ecm_class->intin_urb);
    if (ret < 0) {
        return ret;
    }

    if (g_cdc_ecm_inttx_buffer[1] == CDC_ECM_NOTIFY_CODE_NETWORK_CONNECTION) {
        if (g_cdc_ecm_inttx_buffer[2] == CDC_ECM_NET_CONNECTED) {
            usbh_cdc_ecm_set_link_state(cdc_ecm_class, true);
        } else {
            usbh_cdc_ecm_set_link_state(cdc_ecm_class, false);
        }
    } else if (g_cdc_ecm_inttx_buffer[1] == CDC_ECM_NOTIFY_CODE_CONNECTION_SPEED_CHANGE) {
        usb_memcpy(cdc_ecm_class->speed, &g_cdc_ecm_inttx_buffer[8], 8);
    }
    return 0;
}

static int usbh_cdc_ecm_connect(struct usbh_hubport *hport, uint8_t intf)
{
    struct usb_endpoint_descriptor *ep_desc;
    int ret;
    uint8_t altsetting = 0;
    char mac_buffer[12];
    uint8_t *p;
    uint16_t remaining;
    uint8_t cur_iface = 0xff;
    uint8_t mac_str_idx = 0xff;

    struct usbh_cdc_ecm *cdc_ecm_class = &g_cdc_ecm_class;

    if (g_cdc_ecm_tx_mutex == NULL) {
        g_cdc_ecm_tx_mutex = usb_osal_mutex_create();
        if (g_cdc_ecm_tx_mutex == NULL) {
            return -USB_ERR_NOMEM;
        }
    }

    usb_memset(cdc_ecm_class, 0, sizeof(struct usbh_cdc_ecm));

    cdc_ecm_class->hport = hport;
    cdc_ecm_class->ctrl_intf = intf;
    cdc_ecm_class->data_intf = intf + 1;

    hport->config.intf[intf].priv = cdc_ecm_class;
    hport->config.intf[intf + 1].priv = NULL;

    p = hport->raw_config_desc;
    remaining = hport->config.config_desc.wTotalLength;
    while (remaining >= 2 && p[DESC_bLength] >= 2 && p[DESC_bLength] <= remaining) {
        switch (p[DESC_bDescriptorType]) {
            case USB_DESCRIPTOR_TYPE_INTERFACE:
                if (p[DESC_bLength] < USB_SIZEOF_INTERFACE_DESC) {
                    break;
                }
                cur_iface = p[INTF_DESC_bInterfaceNumber];
                //cur_alt_setting = p[INTF_DESC_bAlternateSetting];
                break;
            case CDC_CS_INTERFACE:
                if ((cur_iface == cdc_ecm_class->ctrl_intf) && p[DESC_bLength] >= sizeof(struct cdc_eth_descriptor) &&
                    p[DESC_bDescriptorSubType] == CDC_FUNC_DESC_ETHERNET_NETWORKING) {
                    struct cdc_eth_descriptor *desc = (struct cdc_eth_descriptor *)p;
                    mac_str_idx = desc->iMACAddress;
                    cdc_ecm_class->max_segment_size = desc->wMaxSegmentSize;
                    goto get_mac;
                }
                break;

            default:
                break;
        }
        /* skip to next descriptor */
        remaining -= p[DESC_bLength];
        p += p[DESC_bLength];
    }

get_mac:
    if (mac_str_idx == 0xff) {
        USB_LOG_ERR("Do not find cdc ecm mac string\r\n");
        return -1;
    }

    usb_memset(mac_buffer, 0, 12);
    ret = usbh_get_string_desc(cdc_ecm_class->hport, mac_str_idx, (uint8_t *)mac_buffer, sizeof(mac_buffer));
    if (ret < 0) {
        return ret;
    }

    for (int i = 0, j = 0; i < 12; i += 2, j++) {
        char byte_str[3];
        byte_str[0] = mac_buffer[i];
        byte_str[1] = mac_buffer[i + 1];
        byte_str[2] = '\0';

        uint32_t byte = strtoul(byte_str, NULL, 16);
        cdc_ecm_class->mac[j] = (unsigned char)byte;
    }

    USB_LOG_DBG("CDC ECM MAC address %02x:%02x:%02x:%02x:%02x:%02x\r\n",
                 cdc_ecm_class->mac[0],
                 cdc_ecm_class->mac[1],
                 cdc_ecm_class->mac[2],
                 cdc_ecm_class->mac[3],
                 cdc_ecm_class->mac[4],
                 cdc_ecm_class->mac[5]);

    if (cdc_ecm_class->max_segment_size > sizeof(g_cdc_ecm_rx_buffer)) {
        USB_LOG_ERR("CDC ECM Max Segment Size is overflow, buffer is %u, but device reports %u\r\n", (unsigned)sizeof(g_cdc_ecm_rx_buffer), cdc_ecm_class->max_segment_size);
    } else {
        USB_LOG_DBG("CDC ECM Max Segment Size:%u\r\n", cdc_ecm_class->max_segment_size);
    }

    /* enable int ep */
    ep_desc = &hport->config.intf[intf].altsetting[0].ep[0].ep_desc;
    USBH_EP_INIT(cdc_ecm_class->intin, ep_desc);

    if (hport->config.intf[intf + 1].altsetting_num > 1) {
        altsetting = hport->config.intf[intf + 1].altsetting_num - 1;

        for (uint8_t i = 0; i < hport->config.intf[intf + 1].altsetting[altsetting].intf_desc.bNumEndpoints; i++) {
            ep_desc = &hport->config.intf[intf + 1].altsetting[altsetting].ep[i].ep_desc;

            if (ep_desc->bEndpointAddress & 0x80) {
                USBH_EP_INIT(cdc_ecm_class->bulkin, ep_desc);
            } else {
                USBH_EP_INIT(cdc_ecm_class->bulkout, ep_desc);
            }
        }

        USB_LOG_DBG("Select cdc ecm altsetting: %d\r\n", altsetting);
        usbh_set_interface(cdc_ecm_class->hport, cdc_ecm_class->data_intf, altsetting);
    } else {
        for (uint8_t i = 0; i < hport->config.intf[intf + 1].altsetting[0].intf_desc.bNumEndpoints; i++) {
            ep_desc = &hport->config.intf[intf + 1].altsetting[0].ep[i].ep_desc;

            if (ep_desc->bEndpointAddress & 0x80) {
                USBH_EP_INIT(cdc_ecm_class->bulkin, ep_desc);
            } else {
                USBH_EP_INIT(cdc_ecm_class->bulkout, ep_desc);
            }
        }
    }

    /* bit0 Promiscuous 
    * bit1 ALL Multicast
    * bit2 Directed
    * bit3 Broadcast
    * bit4 Multicast
    */
    ret = usbh_cdc_ecm_set_eth_packet_filter(cdc_ecm_class, CONFIG_USBHOST_CDC_ECM_PKT_FILTER);
    if (ret < 0) {
        return ret;
    }
    USB_LOG_DBG("Set CDC ECM packet filter:%04x\r\n", CONFIG_USBHOST_CDC_ECM_PKT_FILTER);

    usb_memcpy(hport->config.intf[intf].devname, DEV_FORMAT, CONFIG_USBHOST_DEV_NAMELEN);

    USB_LOG_DBG("Register CDC ECM Class:%s\r\n", hport->config.intf[intf].devname);

    usbh_cdc_ecm_run(cdc_ecm_class);
    return ret;
}

static int usbh_cdc_ecm_disconnect(struct usbh_hubport *hport, uint8_t intf)
{
    int ret = 0;
    bool registered;

    struct usbh_cdc_ecm *cdc_ecm_class = (struct usbh_cdc_ecm *)hport->config.intf[intf].priv;

    if (cdc_ecm_class) {
        cdc_ecm_class->stop_requested = true;
        usbh_cdc_ecm_set_link_state(cdc_ecm_class, false);
        registered = hport->config.intf[intf].devname[0] != '\0';
        hport->config.intf[intf].priv = NULL;
        hport->config.intf[intf].devname[0] = '\0';

        if (cdc_ecm_class->bulkin) {
            usbh_kill_urb(&cdc_ecm_class->bulkin_urb);
        }

        if (cdc_ecm_class->bulkout) {
            usbh_kill_urb(&cdc_ecm_class->bulkout_urb);
        }

        if (cdc_ecm_class->intin) {
            usbh_kill_urb(&cdc_ecm_class->intin_urb);
        }

        if (g_cdc_ecm_tx_mutex) {
            usb_osal_mutex_take(g_cdc_ecm_tx_mutex);
            usb_osal_mutex_give(g_cdc_ecm_tx_mutex);
        }

        if (registered) {
            USB_LOG_DBG("Unregister CDC ECM Class:%s\r\n", DEV_FORMAT);
            usbh_cdc_ecm_stop(cdc_ecm_class);
        }

        usb_memset(cdc_ecm_class, 0, sizeof(struct usbh_cdc_ecm));
    }

    return ret;
}

void usbh_cdc_ecm_rx_thread(void *argument)
{
    uint32_t g_cdc_ecm_rx_length;
    int ret;
    err_t err;
    struct pbuf *p;
    struct netif *netif = (struct netif *)argument;

    USB_LOG_DBG("Create cdc ecm rx thread\r\n");
    g_cdc_ecm_class.rx_thread_running = true;
    // clang-format off
find_class:
    // clang-format on
    usbh_cdc_ecm_set_link_state(&g_cdc_ecm_class, false);
    if (!usbh_cdc_ecm_is_active(&g_cdc_ecm_class)) {
        goto delete;
    }

    while (!g_cdc_ecm_class.stop_requested && g_cdc_ecm_class.connect_status == false) {
        ret = usbh_cdc_ecm_get_connect_status(&g_cdc_ecm_class);
        if (ret < 0) {
            if (!usbh_cdc_ecm_is_active(&g_cdc_ecm_class)) {
                goto delete;
            }
            usb_osal_msleep(100);
            goto find_class;
        }
    }

    if (g_cdc_ecm_class.stop_requested) {
        goto delete;
    }

    g_cdc_ecm_rx_length = 0;
    while (!g_cdc_ecm_class.stop_requested) {
        if (!g_cdc_ecm_class.bulkin || !g_cdc_ecm_class.hport || !usbh_cdc_ecm_is_active(&g_cdc_ecm_class)) {
            goto find_class;
        }

        uint32_t max_pkt = USB_GET_MAXPACKETSIZE(g_cdc_ecm_class.bulkin->wMaxPacketSize);
        if (max_pkt == 0) {
            USB_LOG_ERR("CDC ECM bulk in endpoint has no packet size\r\n");
            usbh_cdc_ecm_set_link_state(&g_cdc_ecm_class, false);
            goto delete;
        }
        /*
         * Ask for a whole frame at once; a short packet ends it early. With one
         * request per USB packet the device is read too slowly: its buffer
         * fills up in a burst, and it drops frames.
         *
         * Whole packets, or the controller writes past the request. Not
         * USB_ALIGN_UP: the device chooses the packet size, and it need not be a
         * power of two.
         */
        uint32_t xfer_len = (CONFIG_USBHOST_CDC_ECM_ETH_MAX_SEGSZE + max_pkt - 1) / max_pkt * max_pkt;

        if (g_cdc_ecm_rx_length + xfer_len > sizeof(g_cdc_ecm_rx_buffer)) {
            USB_LOG_ERR("CDC ECM RX overflow, dropping frame (len=%u)\r\n", g_cdc_ecm_rx_length);
            /* Drain remaining packets of this frame until short packet (end of frame) */
            for (int drain = 0; drain < 128; drain++) {
                usbh_bulk_urb_fill(&g_cdc_ecm_class.bulkin_urb, g_cdc_ecm_class.hport, g_cdc_ecm_class.bulkin, g_cdc_ecm_rx_buffer, xfer_len, USB_OSAL_WAITING_FOREVER, NULL, NULL);
                ret = usbh_submit_urb(&g_cdc_ecm_class.bulkin_urb);
                if (ret < 0) {
                    usbh_cdc_ecm_handle_rx_error(&g_cdc_ecm_class);
                    goto find_class;
                }
                if (g_cdc_ecm_class.bulkin_urb.actual_length != xfer_len) {
                    break; /* Short packet = end of frame */
                }
            }
            g_cdc_ecm_rx_length = 0;
            continue;
        }

        usbh_bulk_urb_fill(&g_cdc_ecm_class.bulkin_urb, g_cdc_ecm_class.hport, g_cdc_ecm_class.bulkin, &g_cdc_ecm_rx_buffer[g_cdc_ecm_rx_length], xfer_len, USB_OSAL_WAITING_FOREVER, NULL, NULL);
        ret = usbh_submit_urb(&g_cdc_ecm_class.bulkin_urb);
        if (ret < 0) {
            usbh_cdc_ecm_handle_rx_error(&g_cdc_ecm_class);
            goto find_class;
        }

        g_cdc_ecm_rx_length += g_cdc_ecm_class.bulkin_urb.actual_length;

        if (g_cdc_ecm_class.bulkin_urb.actual_length != xfer_len) {
            USB_LOG_DBG("rxlen:%d\r\n", g_cdc_ecm_rx_length);

            p = pbuf_alloc(PBUF_RAW, g_cdc_ecm_rx_length, PBUF_POOL);
            if (p == NULL) {
                /* The pool is full of data that applications have not read yet: use
                 * the heap, or no frame gets through until they read. */
                p = pbuf_alloc(PBUF_RAW, g_cdc_ecm_rx_length, PBUF_RAM);
            }
            if (p != NULL) {
                /* A frame can span several pool pbufs. */
                pbuf_take(p, (uint8_t *)g_cdc_ecm_rx_buffer, g_cdc_ecm_rx_length);
                g_cdc_ecm_rx_length = 0;

                err = netif->input(p, netif);
                if (err != ERR_OK) {
                    pbuf_free(p);
                }
            } else {
                g_cdc_ecm_rx_length = 0;
                USB_LOG_ERR("No memory to alloc pbuf for cdc ecm rx\r\n");
            }
        } else {
            /* read continue util read short packet */
        }
    }
    // clang-format off
delete:
    g_cdc_ecm_class.rx_thread_running = false;
    USB_LOG_DBG("Delete cdc ecm rx thread\r\n");
    usb_osal_thread_delete(NULL);
    // clang-format on
}

err_t usbh_cdc_ecm_linkoutput(struct netif *netif, struct pbuf *p)
{
    int ret;
    struct pbuf *q;
    uint8_t *buffer = g_cdc_ecm_tx_buffer;

    if (g_cdc_ecm_tx_mutex == NULL) {
        return ERR_BUF;
    }

    usb_osal_mutex_take(g_cdc_ecm_tx_mutex);

    if (!usbh_cdc_ecm_can_xmit(&g_cdc_ecm_class)) {
        usb_osal_mutex_give(g_cdc_ecm_tx_mutex);
        return ERR_BUF;
    }

    if (p->tot_len > sizeof(g_cdc_ecm_tx_buffer)) {
        USB_LOG_ERR("CDC ECM TX frame too large (%u > %u)\r\n", p->tot_len, (unsigned)sizeof(g_cdc_ecm_tx_buffer));
        usb_osal_mutex_give(g_cdc_ecm_tx_mutex);
        return ERR_BUF;
    }

    for (q = p; q != NULL; q = q->next) {
        usb_memcpy(buffer, q->payload, q->len);
        buffer += q->len;
    }

    USB_LOG_DBG("txlen:%d\r\n", p->tot_len);

    usbh_bulk_urb_fill(&g_cdc_ecm_class.bulkout_urb, g_cdc_ecm_class.hport, g_cdc_ecm_class.bulkout, g_cdc_ecm_tx_buffer, p->tot_len, USB_OSAL_WAITING_FOREVER, NULL, NULL);
    if (((p->tot_len) % USB_GET_MAXPACKETSIZE(g_cdc_ecm_class.bulkout->wMaxPacketSize)) == 0) {
        g_cdc_ecm_class.bulkout_urb.transfer_flags = 0x0;
        g_cdc_ecm_class.bulkout_urb.transfer_flags |= URB_ZERO_PACKET;
    }

    ret = usbh_submit_urb(&g_cdc_ecm_class.bulkout_urb);
    if (ret < 0) {
        usbh_cdc_ecm_set_link_state(&g_cdc_ecm_class, false);
        usb_osal_mutex_give(g_cdc_ecm_tx_mutex);
        return ERR_BUF;
    }

    usb_osal_mutex_give(g_cdc_ecm_tx_mutex);
    return ERR_OK;
}

__WEAK void usbh_cdc_ecm_run(struct usbh_cdc_ecm *cdc_ecm_class)
{
}

__WEAK void usbh_cdc_ecm_stop(struct usbh_cdc_ecm *cdc_ecm_class)
{
}

__WEAK void usbh_cdc_ecm_link_changed(struct usbh_cdc_ecm *cdc_ecm_class, bool state)
{
}

const struct usbh_class_driver cdc_ecm_class_driver = {
    .driver_name = "cdc_ecm",
    .connect = usbh_cdc_ecm_connect,
    .disconnect = usbh_cdc_ecm_disconnect
};

CLASS_INFO_DEFINE const struct usbh_class_info cdc_ecm_class_info = {
    .match_flags = USB_CLASS_MATCH_INTF_CLASS | USB_CLASS_MATCH_INTF_SUBCLASS | USB_CLASS_MATCH_INTF_PROTOCOL,
    .class = USB_DEVICE_CLASS_CDC,
    .subclass = CDC_ETHERNET_NETWORKING_CONTROL_MODEL,
    .protocol = CDC_COMMON_PROTOCOL_NONE,
    .vid = 0x00,
    .pid = 0x00,
    .class_driver = &cdc_ecm_class_driver
};
