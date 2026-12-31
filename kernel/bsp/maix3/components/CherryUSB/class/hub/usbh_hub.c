/*
 * Copyright (c) 2022, sakumisu
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "usbh_core.h"
#include "usbh_hub.h"

#undef USB_DBG_TAG
#define USB_DBG_TAG "usbh_hub"
#include "usb_log.h"

#define DEV_FORMAT "/dev/hub%d"

#define HUB_DEBOUNCE_TIMEOUT   1500
#define HUB_DEBOUNCE_STEP      25
#define HUB_DEBOUNCE_STABLE    100
#define DELAY_TIME_AFTER_RESET 200
#define HUB_PORT_RESET_RETRIES 5
#define HUB_PORT_RESET_BOUNCE_DELAY 1000
/*
 * Recovery re-enumerations (a port the hub disabled, a hub that stopped
 * answering) per port and window. The budget lives in the parent hub, so it
 * survives the re-enumeration it limits; a real reconnect resets it.
 */
#define HUB_REENUM_MAX       3
#define HUB_REENUM_WINDOW_MS 60000
#define DELAY_TIME_BEFORE_ENUMERATE 20
#define DELAY_TIME_ENUM_NOTCONN_BACKOFF 100

#define EXTHUB_FIRST_INDEX 2

/*
 * Port bitmaps (int_buffer, force_reenumerate, unreachable_reported) are
 * 8 bits wide with bit 0 for the hub itself, and the root hub uses child[].
 */
#if CONFIG_USBHOST_MAX_EHPORTS > 7
#error "CONFIG_USBHOST_MAX_EHPORTS > 7 needs wider hub port bitmaps"
#endif
#if CONFIG_USBHOST_MAX_RHPORTS > CONFIG_USBHOST_MAX_EHPORTS
#error "CONFIG_USBHOST_MAX_RHPORTS must not exceed CONFIG_USBHOST_MAX_EHPORTS"
#endif

USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t g_hub_buf[CONFIG_USBHOST_MAX_BUS][USB_ALIGN_UP(32, CONFIG_USB_ALIGN_SIZE)];
USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t g_hub_intbuf[CONFIG_USBHOST_MAX_BUS][CONFIG_USBHOST_MAX_EXTHUBS + 1][USB_ALIGN_UP(1, CONFIG_USB_ALIGN_SIZE)];

extern int usbh_free_devaddr(struct usbh_hubport *hport);
extern int usbh_enumerate(struct usbh_hubport *hport);

static const char *speed_table[] = { "error-speed", "low-speed", "full-speed", "high-speed", "wireless-speed", "super-speed", "superplus-speed" };

#if CONFIG_USBHOST_MAX_EXTHUBS > 0
static void usbh_hub_reset(struct usbh_hub *hub)
{
    uint8_t *hub_start = (uint8_t *)hub;
    uint8_t *child_start = (uint8_t *)&hub->child[0];
    uint8_t *child_end = child_start + sizeof(hub->child);

    usb_memset(hub_start, 0, child_start - hub_start);
    usb_memset(child_end, 0,
               sizeof(struct usbh_hub) - (child_end - hub_start));

    for (uint8_t port = 0; port < CONFIG_USBHOST_MAX_EHPORTS; port++) {
        usbh_hubport_reset(&hub->child[port]);
    }
}
#endif

#ifdef CONFIG_USBHOST_XHCI
struct usbh_hubport *usbh_get_roothub_port(unsigned int port)
{
    return &roothub.child[port - 1];
}
#endif

#if CONFIG_USBHOST_MAX_EXTHUBS > 0
static struct usbh_hub g_hub_class[CONFIG_USBHOST_MAX_EXTHUBS];
static uint32_t g_devinuse = 0;

static struct usbh_hub *usbh_hub_class_alloc(void)
{
    int devno;

    for (devno = 0; devno < CONFIG_USBHOST_MAX_EXTHUBS; devno++) {
        if ((g_devinuse & (1 << devno)) == 0) {
            g_devinuse |= (1 << devno);
            usbh_hub_reset(&g_hub_class[devno]);
            g_hub_class[devno].index = EXTHUB_FIRST_INDEX + devno;
            return &g_hub_class[devno];
        }
    }
    return NULL;
}

static void usbh_hub_class_free(struct usbh_hub *hub_class)
{
    int devno = hub_class->index - EXTHUB_FIRST_INDEX;

    if (devno >= 0 && devno < 32) {
        g_devinuse &= ~(1 << devno);
    }
    usbh_hub_reset(hub_class);
}
#endif

#if CONFIG_USBHOST_MAX_EXTHUBS > 0
static int _usbh_hub_get_hub_descriptor(struct usbh_hub *hub, uint8_t *buffer)
{
    struct usb_setup_packet *setup;
    uint8_t nports;
    int ret;

    setup = hub->parent->setup;

    setup->bmRequestType = USB_REQUEST_DIR_IN | USB_REQUEST_CLASS | USB_REQUEST_RECIPIENT_DEVICE;
    setup->bRequest = USB_REQUEST_GET_DESCRIPTOR;

    /* TODO: hub descriptor has some difference between USB 2.0 and USB 3.x,
       and we havn't handle the difference here */
    if ((hub->parent->speed == USB_SPEED_SUPER) ||
        (hub->parent->speed == USB_SPEED_SUPER_PLUS)) {
        setup->wValue = HUB_DESCRIPTOR_TYPE_HUB3 << 8;
    } else {
        setup->wValue = HUB_DESCRIPTOR_TYPE_HUB << 8;
    }

    setup->wIndex = 0;
    setup->wLength = USB_SIZEOF_HUB_DESC;

    ret = usbh_control_transfer(hub->parent, setup, g_hub_buf[hub->bus->busid]);
    if (ret < 0) {
        return ret;
    }

    /*
     * Every per-port array (child[], reenum_budget[], g_setup_buffer) has
     * CONFIG_USBHOST_MAX_EHPORTS entries and is indexed by bNbrPorts, so
     * reject a hub reporting more ports. Check before copying: on failure the
     * disconnect path walks hub_desc.bNbrPorts, which must stay 0.
     */
    nports = ((struct usb_hub_descriptor *)g_hub_buf[hub->bus->busid])->bNbrPorts;
    if (nports == 0 || nports > CONFIG_USBHOST_MAX_EHPORTS) {
        USB_LOG_ERR("Hub reports %u ports, only 1-%u supported (CONFIG_USBHOST_MAX_EHPORTS)\r\n",
                    nports, CONFIG_USBHOST_MAX_EHPORTS);
        return -USB_ERR_INVAL;
    }
    usb_memcpy(buffer, g_hub_buf[hub->bus->busid], USB_SIZEOF_HUB_DESC);
    return ret;
}
#if 0
static int _usbh_hub_get_status(struct usbh_hub *hub, uint8_t *buffer)
{
    struct usb_setup_packet *setup;
    int ret;

    setup = hub->parent->setup;

    setup->bmRequestType = USB_REQUEST_DIR_IN | USB_REQUEST_CLASS | USB_REQUEST_RECIPIENT_DEVICE;
    setup->bRequest = HUB_REQUEST_GET_STATUS;
    setup->wValue = 0;
    setup->wIndex = 0;
    setup->wLength = 2;

    ret = usbh_control_transfer(hub->parent, setup, g_hub_buf);
    if (ret < 0) {
        return ret;
    }
    usb_memcpy(buffer, g_hub_buf, 2);
    return ret;
}
#endif
#endif

static int _usbh_hub_get_portstatus(struct usbh_hub *hub, uint8_t port, struct hub_port_status *port_status)
{
    struct usb_setup_packet *setup;
    int ret;

    setup = hub->parent->setup;

    setup->bmRequestType = USB_REQUEST_DIR_IN | USB_REQUEST_CLASS | USB_REQUEST_RECIPIENT_OTHER;
    setup->bRequest = HUB_REQUEST_GET_STATUS;
    setup->wValue = 0;
    setup->wIndex = port;
    setup->wLength = 4;

    ret = usbh_control_transfer(hub->parent, setup, g_hub_buf[hub->bus->busid]);
    if (ret < 0) {
        return ret;
    }
    usb_memcpy(port_status, g_hub_buf[hub->bus->busid], 4);
    return ret;
}

static int _usbh_hub_set_feature(struct usbh_hub *hub, uint8_t port, uint8_t feature)
{
    struct usb_setup_packet *setup;

    setup = hub->parent->setup;

    setup->bmRequestType = USB_REQUEST_DIR_OUT | USB_REQUEST_CLASS | USB_REQUEST_RECIPIENT_OTHER;
    setup->bRequest = HUB_REQUEST_SET_FEATURE;
    setup->wValue = feature;
    setup->wIndex = port;
    setup->wLength = 0;

    return usbh_control_transfer(hub->parent, setup, NULL);
}

static int _usbh_hub_clear_feature(struct usbh_hub *hub, uint8_t port, uint8_t feature)
{
    struct usb_setup_packet *setup;

    setup = hub->parent->setup;

    setup->bmRequestType = USB_REQUEST_DIR_OUT | USB_REQUEST_CLASS | USB_REQUEST_RECIPIENT_OTHER;
    setup->bRequest = HUB_REQUEST_CLEAR_FEATURE;
    setup->wValue = feature;
    setup->wIndex = port;
    setup->wLength = 0;

    return usbh_control_transfer(hub->parent, setup, NULL);
}

static int _usbh_hub_set_depth(struct usbh_hub *hub, uint16_t depth)
{
    struct usb_setup_packet *setup;

    setup = hub->parent->setup;

    setup->bmRequestType = USB_REQUEST_DIR_OUT | USB_REQUEST_CLASS | USB_REQUEST_RECIPIENT_DEVICE;
    setup->bRequest = HUB_REQUEST_SET_HUB_DEPTH;
    setup->wValue = depth;
    setup->wIndex = 0;
    setup->wLength = 0;

    return usbh_control_transfer(hub->parent, setup, NULL);
}

#if CONFIG_USBHOST_MAX_EXTHUBS > 0
static int parse_hub_descriptor(struct usb_hub_descriptor *desc, uint16_t length)
{
    if (desc->bLength != USB_SIZEOF_HUB_DESC) {
        USB_LOG_ERR("invalid device bLength 0x%02x\r\n", desc->bLength);
        return -1;
    } else if (desc->bDescriptorType != HUB_DESCRIPTOR_TYPE_HUB) {
        USB_LOG_ERR("unexpected descriptor 0x%02x\r\n", desc->bDescriptorType);
        return -2;
    } else {
        USB_LOG_DBG("Hub: ports=%u characteristics=0x%04x power-good=%u current=%u removable=0x%02x power-mask=0x%02x\r\n",
                    desc->bNbrPorts, desc->wHubCharacteristics,
                    desc->bPwrOn2PwrGood, desc->bHubContrCurrent,
                    desc->DeviceRemovable, desc->PortPwrCtrlMask);
    }
    return 0;
}
#endif

static int usbh_hub_get_portstatus(struct usbh_hub *hub, uint8_t port, struct hub_port_status *port_status)
{
    struct usb_setup_packet roothub_setup;
    struct usb_setup_packet *setup;

    if (hub->is_roothub) {
        setup = &roothub_setup;
        setup->bmRequestType = USB_REQUEST_DIR_IN | USB_REQUEST_CLASS | USB_REQUEST_RECIPIENT_OTHER;
        setup->bRequest = HUB_REQUEST_GET_STATUS;
        setup->wValue = 0;
        setup->wIndex = port;
        setup->wLength = 4;
        return usbh_roothub_control(hub->bus, &roothub_setup, (uint8_t *)port_status);
    } else {
        return _usbh_hub_get_portstatus(hub, port, port_status);
    }
}

int usbh_hub_set_feature(struct usbh_hub *hub, uint8_t port, uint8_t feature)
{
    struct usb_setup_packet roothub_setup;
    struct usb_setup_packet *setup;

    if (hub->is_roothub) {
        setup = &roothub_setup;
        setup->bmRequestType = USB_REQUEST_DIR_OUT | USB_REQUEST_CLASS | USB_REQUEST_RECIPIENT_OTHER;
        setup->bRequest = HUB_REQUEST_SET_FEATURE;
        setup->wValue = feature;
        setup->wIndex = port;
        setup->wLength = 0;
        return usbh_roothub_control(hub->bus, setup, NULL);
    } else {
        return _usbh_hub_set_feature(hub, port, feature);
    }
}

int usbh_hub_clear_feature(struct usbh_hub *hub, uint8_t port, uint8_t feature)
{
    struct usb_setup_packet roothub_setup;
    struct usb_setup_packet *setup;

    if (hub->is_roothub) {
        setup = &roothub_setup;
        setup->bmRequestType = USB_REQUEST_DIR_OUT | USB_REQUEST_CLASS | USB_REQUEST_RECIPIENT_OTHER;
        setup->bRequest = HUB_REQUEST_CLEAR_FEATURE;
        setup->wValue = feature;
        setup->wIndex = port;
        setup->wLength = 0;
        return usbh_roothub_control(hub->bus, setup, NULL);
    } else {
        return _usbh_hub_clear_feature(hub, port, feature);
    }
}

static int usbh_hub_set_depth(struct usbh_hub *hub, uint16_t depth)
{
    struct usb_setup_packet roothub_setup;
    struct usb_setup_packet *setup;

    if (hub->is_roothub) {
        setup = &roothub_setup;
        setup->bmRequestType = USB_REQUEST_DIR_OUT | USB_REQUEST_CLASS | USB_REQUEST_RECIPIENT_DEVICE;
        setup->bRequest = HUB_REQUEST_SET_HUB_DEPTH;
        setup->wValue = depth;
        setup->wIndex = 0;
        setup->wLength = 0;
        return usbh_roothub_control(hub->bus, setup, NULL);
    } else {
        return _usbh_hub_set_depth(hub, depth);
    }
}

static void usbh_hubport_release(struct usbh_hubport *child)
{
    child->connection_lost = true;
    child->connection_generation++;
    if (child->connected) {
        child->connected = false;
        usbh_free_devaddr(child);
        for (uint8_t i = 0; i < CONFIG_USBHOST_MAX_INTERFACES; i++) {
            if (!usbh_intf_slot_valid(child, i)) {
                continue;
            }

            if (child->config.intf[i].class_driver && child->config.intf[i].class_driver->disconnect) {
                CLASS_DISCONNECT(child, i);
            }
        }
        child->config.config_desc.bNumInterfaces = 0;
        usbh_kill_urb(&child->ep0_urb);

#ifdef CHERRY_USB_HC_DRV_DWC2
extern int dwc2_hcd_endpoint_disable(struct usbh_hcd *hcd, struct usb_host_endpoint *ep, int retry);

        if (child->bus != NULL) {
            struct usbh_hcd *hcd = &child->bus->hcd;
            for (int i = 0; i < 16; i++) {
                dwc2_hcd_endpoint_disable(hcd, &child->hep_in[i], 250);
                dwc2_hcd_endpoint_disable(hcd, &child->hep_out[i], 250);
            }
        }
#endif
    }
}

#if CONFIG_USBHOST_MAX_EXTHUBS > 0
static void hub_int_complete_callback(void *arg, int nbytes)
{
    struct usbh_hub *hub = (struct usbh_hub *)arg;

    if (nbytes > 0) {
        USB_LOG_DBG("wake hub\n");
        usbh_hub_thread_wakeup(hub);
    }
#ifndef CHERRY_USB_HC_DRV_DWC2
    else if (nbytes == -USB_ERR_NAK) {
        /* Restart timer to submit urb again */
        USB_LOG_DBG("Restart timer\r\n");
        usb_osal_timer_start(hub->int_timer);
    } else if (nbytes == -USB_ERR_DT) {
        usbh_submit_urb(&hub->intin_urb);
    }
#else
    else if (nbytes == -ECONNRESET){
        USB_LOG_DBG("hub disconnect\r\n");
    } else {
        USB_LOG_ERR("%s: %d", __func__, nbytes);
    }
    usbh_submit_urb(&hub->intin_urb);
#endif
}

#ifndef CHERRY_USB_HC_DRV_DWC2
static void hub_int_timeout(void *arg)
{
    struct usbh_hub *hub = (struct usbh_hub *)arg;

    usbh_int_urb_fill(&hub->intin_urb, hub->parent, hub->intin, hub->int_buffer, 1, 0, hub_int_complete_callback, hub);
    usbh_submit_urb(&hub->intin_urb);
}
#endif

#ifdef CHERRY_USB_HC_DRV_DWC2
extern void hub_tt_work(struct rt_work* work, void* work_data);
#endif

static int usbh_hub_connect(struct usbh_hubport *hport, uint8_t intf)
{
    struct usb_endpoint_descriptor *ep_desc;
    struct hub_port_status port_status;
    int ret;

    struct usbh_hub *hub = usbh_hub_class_alloc();
    if (hub == NULL) {
        USB_LOG_ERR("Fail to alloc hub_class\r\n");
        return -USB_ERR_NOMEM;
    }

    hub->hub_addr = hport->dev_addr;
    hub->parent = hport;
    hub->bus = hport->bus;

    /* Set before the first return: on an error the caller frees the hub through it. */
    hport->config.intf[intf].priv = hub;

#ifdef CHERRY_USB_HC_DRV_DWC2
    uint16_t wHubCharacteristics;

    rt_spin_lock_init(&hub->tt.lock);
    usb_dlist_init(&hub->tt.clear_list);
    rt_work_init(&hub->tt.clear_work, hub_tt_work, hub);

    switch (hport->device_desc.bDeviceProtocol) {
    case USB_HUB_PR_FS:
        USB_LOG_ERR("Currently Don't Support Full Speed Hubs\n");
        return -1;
        break;
    case USB_HUB_PR_HS_SINGLE_TT:
        USB_LOG_DBG("Single TT\n");
        hub->tt.hub = hport;
        break;
    case USB_HUB_PR_HS_MULTI_TT:
        ret = usbh_set_interface(hport, 0, 1);
        if (ret > 0) {
            USB_LOG_DBG("TT per port\n");
            hub->tt.multi = 1;
        } else
            USB_LOG_ERR("Using single TT (err %d)\n", ret);
        hub->tt.hub = hport;
        break;
    case USB_HUB_PR_SS:
        /* USB 3.0 hubs don't have a TT */
        break;
    default:
        USB_LOG_INFO("Unrecognized hub protocol %d\n",
                     hport->device_desc.bDeviceProtocol);
        break;
    }

    wHubCharacteristics = hub->hub_desc.wHubCharacteristics;

    /* Note 8 FS bit times == (8 bits / 12000000 bps) ~= 666ns */
    switch (wHubCharacteristics & HUB_CHAR_TTTT_MASK) {
    case HUB_CHAR_TTTT_8_BITS:
        if (hport->device_desc.bDeviceProtocol != 0) {
            hub->tt.think_time = 666;
            USB_LOG_DBG("TT requires at most %d "
                        "FS bit times (%d ns)\n",
                        8, hub->tt.think_time);
        }
        break;
    case HUB_CHAR_TTTT_16_BITS:
        hub->tt.think_time = 666 * 2;
        USB_LOG_DBG("TT requires at most %d "
                    "FS bit times (%d ns)\n",
                    16, hub->tt.think_time);
        break;
    case HUB_CHAR_TTTT_24_BITS:
        hub->tt.think_time = 666 * 3;
        USB_LOG_DBG("TT requires at most %d "
                    "FS bit times (%d ns)\n",
                    24, hub->tt.think_time);
        break;
    case HUB_CHAR_TTTT_32_BITS:
        hub->tt.think_time = 666 * 4;
        USB_LOG_DBG("TT requires at most %d "
                    "FS bit times (%d ns)\n",
                    32, hub->tt.think_time);
        break;
    }
#endif

    ret = _usbh_hub_get_hub_descriptor(hub, (uint8_t *)&hub->hub_desc);
    if (ret < 0) {
        return ret;
    }

    parse_hub_descriptor(&hub->hub_desc, USB_SIZEOF_HUB_DESC);

    for (uint8_t port = 0; port < hub->hub_desc.bNbrPorts; port++) {
        hub->child[port].port = port + 1;
        hub->child[port].parent = hub;
        hub->child[port].bus = hport->bus;
    }

    ep_desc = &hport->config.intf[intf].altsetting[0].ep[0].ep_desc;
    if (ep_desc->bEndpointAddress & 0x80) {
        USBH_EP_INIT(hub->intin, ep_desc);
    } else {
        return -1;
    }

    if (hport->speed == USB_SPEED_SUPER) {
        uint16_t depth = 0;
        struct usbh_hubport *parent = hport->parent->parent;
        while (parent) {
            depth++;
            parent = parent->parent->parent;
        }

        ret = usbh_hub_set_depth(hub, depth);
        if (ret < 0) {
            return ret;
        }
    }

    for (uint8_t port = 0; port < hub->hub_desc.bNbrPorts; port++) {
        ret = usbh_hub_set_feature(hub, port + 1, HUB_PORT_FEATURE_POWER);
        if (ret < 0) {
            return ret;
        }
    }

    for (uint8_t port = 0; port < hub->hub_desc.bNbrPorts; port++) {
        ret = usbh_hub_get_portstatus(hub, port + 1, &port_status);
        USB_LOG_DBG("port %u, status:0x%02x, change:0x%02x\r\n", port + 1, port_status.wPortStatus, port_status.wPortChange);
        if (ret < 0) {
            return ret;
        }
    }

    hub->connected = true;
    snprintf(hport->config.intf[intf].devname, CONFIG_USBHOST_DEV_NAMELEN, DEV_FORMAT, hub->index);

    usb_slist_add_tail(&hub->bus->hub_list, &hub->list);

    USB_LOG_INFO("USB hub attached as %s, %u port(s)\r\n",
                 hport->config.intf[intf].devname,
                 hub->hub_desc.bNbrPorts);

    hub->int_buffer = g_hub_intbuf[hub->bus->busid][hub->index - 1];

#ifndef CHERRY_USB_HC_DRV_DWC2
#define USBH_GET_URB_INTERVAL_MS(interval, speed) (speed < USB_SPEED_HIGH ? (interval) : ((1 << (interval - 1)) * 125) / 1000)
    hub->int_timer = usb_osal_timer_create("hubint_tim", USBH_GET_URB_INTERVAL_MS(hub->intin->bInterval, hport->speed), hub_int_timeout, hub, 0);
    usb_osal_timer_start(hub->int_timer);
#else
    usbh_int_urb_fill(&hub->intin_urb, hub->parent, hub->intin,
                      hub->int_buffer, 1, 0,
                      hub_int_complete_callback, hub);
    ret = usbh_submit_urb(&hub->intin_urb);
    if (ret < 0) {
        USB_LOG_ERR("Failed to submit HUB interrupt URB, ret=%d\r\n", ret);
        return ret;
    }
#endif
    return 0;
}

static int usbh_hub_disconnect(struct usbh_hubport *hport, uint8_t intf)
{
    struct usbh_hubport *child;
    int ret = 0;

    struct usbh_hub *hub = (struct usbh_hub *)hport->config.intf[intf].priv;

    if (hub) {
        if (hub->intin) {
            usbh_kill_urb(&hub->intin_urb);
        }

#ifndef CHERRY_USB_HC_DRV_DWC2
        usb_osal_timer_delete(hub->int_timer);
#endif

        for (uint8_t port = 0; port < hub->hub_desc.bNbrPorts; port++) {
            child = &hub->child[port];
            usbh_hubport_release(child);
            child->parent = NULL;
        }

        if (hport->config.intf[intf].devname[0] != '\0') {
            USB_LOG_INFO("USB hub detached from %s\r\n",
                         hport->config.intf[intf].devname);
            usb_slist_remove(&hub->bus->hub_list, &hub->list);
        }

        usbh_hub_class_free(hub);
    }
    return ret;
}
#endif

static void usbh_hubport_enumerate_thread(void *argument)
{
    struct usbh_hubport *child = (struct usbh_hubport *)argument;

    if (usbh_enumerate(child) < 0) {
        /** release child sources */
        usbh_hubport_release(child);
        USB_LOG_ERR("Port %u enumerate fail\r\n", child->port);
    }
    usb_osal_thread_delete(NULL);
}

/* Take one recovery re-enumeration of @port (0-based) of @hub, if any is left. */
static bool usbh_hub_reenum_budget_take(struct usbh_hub *hub, uint8_t port)
{
    uint32_t now = usb_osal_timestamp();

    if (hub->reenum_budget[port].count == 0 ||
        now - hub->reenum_budget[port].start_ms >= HUB_REENUM_WINDOW_MS) {
        hub->reenum_budget[port].count = 0;
        hub->reenum_budget[port].start_ms = now;
    }
    if (hub->reenum_budget[port].count >= HUB_REENUM_MAX) {
        return false;
    }
    hub->reenum_budget[port].count++;
    return true;
}

/*
 * An external hub whose port-status requests time out has stopped answering
 * (seen after a downstream power dip: every device behind it went silent).
 * Reset it from its upstream port; returns true if that was requested.
 */
static bool usbh_hub_recover_unresponsive(struct usbh_hub *hub, int err)
{
    if (hub->is_roothub || !hub->parent || !hub->parent->parent ||
        err != -USB_ERR_TIMEOUT ||
        !usbh_hub_reenum_budget_take(hub->parent->parent, hub->parent->port - 1)) {
        return false;
    }

    USB_LOG_WRN("Bus %u, Hub %u stopped answering (%d); resetting it from its upstream port\r\n",
                hub->bus->busid, hub->index, err);
    return usbh_hubport_reenumerate(hub->parent) >= 0;
}

/* Prepare the child of a port (0-based) that has just been reset and enabled. */
static int usbh_hubport_setup(struct usbh_hub *hub, uint8_t port, uint8_t speed)
{
    struct usbh_hubport *child = &hub->child[port];

    usbh_hubport_reset(child);
    child->parent = hub;
    child->connected = true;
    child->port = port + 1;
    child->speed = speed;
    child->bus = hub->bus;
    if (child->mutex == NULL) {
        child->mutex = usb_osal_mutex_create();
    }
    if (child->mutex == NULL) {
        USB_LOG_ERR("Failed to create port %u mutex\r\n", port + 1);
        return -USB_ERR_NOMEM;
    }
#ifdef CHERRY_USB_HC_DRV_DWC2
    if (hub->parent) {
        if (speed != USB_SPEED_HIGH &&
            hub->parent->speed == USB_SPEED_HIGH) {
            if (!hub->tt.hub) {
                USB_LOG_ERR("parent hub has no TT\n");
                return -USB_ERR_INVAL;
            }
            child->tt = &hub->tt;
            child->ttport = port + 1;
        }
    } else {
        child->tt = &hub->tt;
        child->ttport = 1;
    }
#endif
    return 0;
}

/*
 * Give up on the device of a port (0-based) that has been reset. It still answers
 * to address 0, where the next device of this bus starts, so cut it off. Not on
 * the root port: it has no other device, and only a reset enables it again.
 */
static void usbh_hub_port_give_up(struct usbh_hub *hub, uint8_t port)
{
    usbh_hubport_release(&hub->child[port]);
    if (!hub->is_roothub) {
        usbh_hub_clear_feature(hub, port + 1, HUB_PORT_FEATURE_ENABLE);
    }
}

static void usbh_hub_events(struct usbh_hub *hub)
{
    struct usbh_hubport *child;
    struct hub_port_status port_status;
    uint8_t portchange_index;
    uint16_t portstatus;
    uint16_t portchange;
    uint16_t mask;
    uint16_t feat;
    uint8_t speed;
    uint8_t force_reenumerate;
    size_t flags;
    int ret;

    if (!hub->connected) {
        return;
    }

    flags = usb_osal_enter_critical_section();
    force_reenumerate = hub->force_reenumerate;
    hub->force_reenumerate = 0;
    usb_osal_leave_critical_section(flags);

    portchange_index = hub->int_buffer[0] | force_reenumerate;
    hub->int_buffer[0] &= ~portchange_index;

    for (uint8_t port = 0; port < hub->hub_desc.bNbrPorts; port++) {
        bool forced = force_reenumerate & (1 << (port + 1));

        USB_LOG_DBG("Port change:0x%02x\r\n", portchange_index);

        if (!(portchange_index & (1 << (port + 1)))) {
            continue;
        }
        portchange_index &= ~(1 << (port + 1));
        USB_LOG_DBG("Port %d change\r\n", port + 1);

        /* Read hub port status */
        ret = usbh_hub_get_portstatus(hub, port + 1, &port_status);
        if (ret < 0) {
            USB_LOG_ERR("Failed to read port %u status, errorcode: %d\r\n", port + 1, ret);
            /* The other ports would time out too; the reset re-reads all. */
            if (usbh_hub_recover_unresponsive(hub, ret)) {
                break;
            }
            continue;
        }

        portstatus = port_status.wPortStatus;
        portchange = port_status.wPortChange;

        if (!(portstatus & HUB_PORT_STATUS_CONNECTION)) {
            hub->unreachable_reported &= ~(1 << port);
        }

        USB_LOG_DBG("port %u, status:0x%02x, change:0x%02x\r\n", port + 1, portstatus, portchange);

        /* First, clear all change bits */
        mask = 1;
        feat = HUB_PORT_FEATURE_C_CONNECTION;
        while (portchange && mask) {
            if (portchange & mask) {
                ret = usbh_hub_clear_feature(hub, port + 1, feat);
                if (ret < 0) {
                    USB_LOG_ERR("Failed to clear port %u, change mask:%04x, errorcode:%d\r\n", port + 1, mask, ret);
                } else {
                    portchange &= (~mask);
                }
            }
            mask <<= 1;
            feat++;
        }

        portchange = port_status.wPortChange;

        if (!hub->is_roothub && hub->child[port].connected) {
            if (portchange & HUB_PORT_STATUS_C_OVERCURRENT) {
                USB_LOG_WRN("Bus %u, Hub %u, Port %u over-current change, status:0x%04x\r\n",
                            hub->bus->busid, hub->index, port + 1, portstatus);
            }
            if (portchange & HUB_PORT_STATUS_C_CONNECTION) {
                /* Info only: firmware-loading devices (AIC8800) reconnect on purpose. */
                USB_LOG_INFO("Bus %u, Hub %u, Port %u connection changed under an active device, status:0x%04x, change:0x%04x\r\n",
                            hub->bus->busid, hub->index, port + 1, portstatus, portchange);
            } else if ((portchange & HUB_PORT_STATUS_C_ENABLE) &&
                       !(portstatus & HUB_PORT_STATUS_ENABLE) &&
                       (portstatus & HUB_PORT_STATUS_CONNECTION) && !forced) {
                /*
                 * The hub disabled the port without a disconnect (babble or
                 * another port error). Every transfer to the device now fails,
                 * so re-enumerate it, as Linux does for "port disabled by hub".
                 */
                if (usbh_hub_reenum_budget_take(hub, port)) {
                    USB_LOG_WRN("Bus %u, Hub %u, Port %u disabled by hub, status:0x%04x; re-enumerating\r\n",
                                hub->bus->busid, hub->index, port + 1, portstatus);
                    forced = true;
                } else {
                    USB_LOG_ERR("Bus %u, Hub %u, Port %u keeps being disabled by the hub; leaving it disabled until replug\r\n",
                                hub->bus->busid, hub->index, port + 1);
                }
            }
        } else if (hub->is_roothub &&
                   !(portchange & HUB_PORT_STATUS_C_CONNECTION) &&
                   !(portstatus & HUB_PORT_STATUS_ENABLE) &&
                   (portstatus & HUB_PORT_STATUS_CONNECTION)) {
            /*
             * The controller disabled its own port, so every device on the bus
             * is cut off. Not rate-limited: only a port reset helps, and the
             * port may lead to an on-board hub that nobody can replug. This code
             * never disables the root port, so its state alone is proof: the
             * change bit can be used up by a reset, and there is no child if it
             * happened during the last enumeration attempt.
             */
            USB_LOG_WRN("Bus %u, root port %u disabled by the controller (babble or port error), status:0x%04x; re-enumerating\r\n",
                        hub->bus->busid, port + 1, portstatus);
            if (!hub->child[port].connected) {
                /* Do not keep a device that causes this every time in a reset storm. */
                usb_osal_msleep(HUB_PORT_RESET_BOUNCE_DELAY);
            }
            forced = true;
        }

        if (portchange & HUB_PORT_STATUS_C_CONNECTION) {
            /* A replug (or a deliberate reconnect) starts the limit over. */
            hub->reenum_budget[port].count = 0;
        }

        /* Second, if port changes, debounces first */
        if ((portchange & HUB_PORT_STATUS_C_CONNECTION) || forced) {
            uint16_t connection = 0;
            uint16_t debouncestable = 0;
            for (uint32_t debouncetime = 0;
                 !forced && debouncetime < HUB_DEBOUNCE_TIMEOUT;
                 debouncetime += HUB_DEBOUNCE_STEP) {
                /* Read hub port status */
                ret = usbh_hub_get_portstatus(hub, port + 1, &port_status);
                if (ret < 0) {
                    USB_LOG_ERR("Failed to read port %u status, errorcode: %d\r\n", port + 1, ret);
                    continue;
                }

                portstatus = port_status.wPortStatus;
                portchange = port_status.wPortChange;

                USB_LOG_DBG("Port %u, status:0x%02x, change:0x%02x\r\n", port + 1, portstatus, portchange);

                if (!(portchange & HUB_PORT_STATUS_C_CONNECTION) &&
                    ((portstatus & HUB_PORT_STATUS_CONNECTION) == connection)) {
                    debouncestable += HUB_DEBOUNCE_STEP;
                    if (debouncestable >= HUB_DEBOUNCE_STABLE) {
                        break;
                    }
                } else {
                    debouncestable = 0;
                    connection = portstatus & HUB_PORT_STATUS_CONNECTION;
                }

                if (portchange & HUB_PORT_STATUS_C_CONNECTION) {
                    usbh_hub_clear_feature(hub, port + 1, HUB_PORT_FEATURE_C_CONNECTION);
                }

                usb_osal_msleep(HUB_DEBOUNCE_STEP);
            }

            /** check if debounce ok */
            if (!forced && debouncestable < HUB_DEBOUNCE_STABLE) {
                USB_LOG_ERR("Failed to debounce port %u\r\n", port + 1);
                /* Not break: a forced event of another port would be lost. */
                continue;
            }

            /* Last, check connect status */
            if (portstatus & HUB_PORT_STATUS_CONNECTION) {
                if (forced) {
                    USB_LOG_INFO("Re-enumerating Bus %u, Hub %u, Port %u\r\n",
                                 hub->bus->busid, hub->index, port + 1);
                }
                /*
                 * Before the reset, also after a short disconnect: once the port
                 * is enabled again, the drivers of the old devices could start
                 * transfers on it.
                 */
                child = &hub->child[port];
                usbh_hubport_release(child);
                bool connection_bounced = false;

                for (uint8_t reset_retry = 0; reset_retry < HUB_PORT_RESET_RETRIES; reset_retry++) {
                    ret = usbh_hub_set_feature(hub, port + 1, HUB_PORT_FEATURE_RESET);
                    if (ret < 0) {
                        USB_LOG_ERR("Failed to reset port %u, errorcode: %d\r\n", port + 1, ret);
                        break;
                    }

                    usb_osal_msleep(DELAY_TIME_AFTER_RESET);
                    ret = usbh_hub_get_portstatus(hub, port + 1, &port_status);
                    if (ret < 0) {
                        USB_LOG_ERR("Failed to read port %u status, errorcode: %d\r\n", port + 1, ret);
                        break;
                    }

                    portstatus = port_status.wPortStatus;
                    portchange = port_status.wPortChange;
                    connection_bounced = (portchange & HUB_PORT_STATUS_C_CONNECTION) != 0;

                    if (portchange & HUB_PORT_STATUS_C_RESET) {
                        ret = usbh_hub_clear_feature(hub, port + 1, HUB_PORT_FEATURE_C_RESET);
                        if (ret < 0) {
                            USB_LOG_ERR("Failed to clear port %u reset change, errorcode: %d\r\n", port + 1, ret);
                            break;
                        }
                    }

                    if (connection_bounced) {
                        ret = usbh_hub_clear_feature(hub, port + 1, HUB_PORT_FEATURE_C_CONNECTION);
                        if (ret < 0) {
                            USB_LOG_ERR("Failed to clear port %u connection change after reset, errorcode: %d\r\n",
                                        port + 1, ret);
                            break;
                        }
                    }

                    if (!(portstatus & HUB_PORT_STATUS_RESET) &&
                        (portstatus & HUB_PORT_STATUS_ENABLE) &&
                        !connection_bounced) {
                        break;
                    }
                    if (!(portstatus & HUB_PORT_STATUS_CONNECTION)) {
                        break;
                    }

                    USB_LOG_DBG("Port %u reset attempt %u did not enable, status:0x%04x, change:0x%04x\r\n",
                                port + 1, reset_retry + 1, portstatus, portchange);

                    if (connection_bounced && reset_retry + 1 < HUB_PORT_RESET_RETRIES) {
                        /* Do not keep a reconnecting device in a reset storm. */
                        usb_osal_msleep(HUB_PORT_RESET_BOUNCE_DELAY);
                    }
                }
                if (ret < 0) {
                    usbh_hub_port_give_up(hub, port);
                    continue;
                }

                if (!(portstatus & HUB_PORT_STATUS_RESET) &&
                    (portstatus & HUB_PORT_STATUS_ENABLE) &&
                    !connection_bounced) {
                    if (portstatus & HUB_PORT_STATUS_HIGH_SPEED) {
                        speed = USB_SPEED_HIGH;
                    } else if (portstatus & HUB_PORT_STATUS_LOW_SPEED) {
                        speed = USB_SPEED_LOW;
                    }
#ifdef CONFIG_USBHOST_XHCI
                    else {
                        extern uint8_t usbh_get_port_speed(struct usbh_hub * hub, const uint8_t port);

                        /* USB3.0 speed cannot get from portstatus, checkout port speed instead */
                        uint8_t super_speed = usbh_get_port_speed(hub, port + 1);
                        if (super_speed > USB_SPEED_HIGH) {
                            /* assert that when using USB 3.0 ports, attached device must also be USB 3.0 speed */
                            speed = super_speed;
                        } else {
                            speed = USB_SPEED_FULL;
                        }
                    }
#else
                    else {
                        speed = USB_SPEED_FULL;
                    }
#endif

                    child = &hub->child[port];
                    /** release child sources first */
                    usbh_hubport_release(child);

#ifdef CHERRY_USB_HC_DRV_DWC2
                    /*
                     * A full/low-speed device behind a high-speed hub needs
                     * split transactions, which DWC2 descriptor DMA cannot
                     * issue. Every attempt would fail: switch the port off and
                     * report it once per connected device.
                     */
                    if (hub->parent && speed != USB_SPEED_HIGH &&
                        hub->parent->speed == USB_SPEED_HIGH &&
                        !usbh_dwc2_split_supported(hub->bus)) {
                        if (!(hub->unreachable_reported & (1 << port))) {
                            hub->unreachable_reported |= 1 << port;
                            USB_LOG_WRN("Bus %u, Hub %u, Port %u: %s device needs split transactions, which descriptor DMA cannot do; not enumerating it\r\n",
                                        hub->bus->busid, hub->index, port + 1, speed_table[speed]);
                        }
                        usbh_hub_clear_feature(hub, port + 1, HUB_PORT_FEATURE_ENABLE);
                        continue;
                    }
#endif

                    ret = usbh_hubport_setup(hub, port, speed);
                    if (ret < 0) {
                        usbh_hub_port_give_up(hub, port);
                        continue;
                    }
                    USB_LOG_INFO("New %s device on Bus %u, Hub %u, Port %u connected\r\n", speed_table[speed], hub->bus->busid, hub->index, port + 1);

                    /* create disposable thread to enumerate device on current hport, do not block hub thread */
#if 0
                    usb_osal_thread_create("usbh_enum", CONFIG_USBHOST_PSC_STACKSIZE, CONFIG_USBHOST_PSC_PRIO + 1, usbh_hubport_enumerate_thread, (void *)child);
#else
                    for (uint8_t enum_retry = 0; enum_retry < 3; enum_retry++) {
                        /* A fast unplug/replug can report port enable before the
                         * device is ready for the first EP0 descriptor read.
                         * The removed printk path used to provide this settle
                         * time implicitly. */
                        usb_osal_msleep(DELAY_TIME_BEFORE_ENUMERATE);
                        ret = usbh_enumerate(child);
                        if (ret >= 0)
                            break;

                        if (ret == -USB_ERR_NOTCONN) {
                            /* The device bounced away during the first GET_DESCRIPTOR.
                             * Wait for the connect state to settle before re-resetting. */
                            usb_osal_msleep(DELAY_TIME_ENUM_NOTCONN_BACKOFF);
                        }

                        USB_LOG_WRN("Port %u enumerate attempt %u failed (%d)%s\r\n",
                                    child->port, enum_retry + 1, ret,
                                    enum_retry < 2 ? ", re-resetting" : "");
                        /* Keep the last enumeration error for final cleanup.
                         * A successful reset is not a successful enumeration. */
                        if (enum_retry == 2)
                            break;
                        usbh_hubport_release(child);

                        /* Re-reset the port so the PHY re-initialises */
                        ret = usbh_hub_set_feature(hub, port + 1, HUB_PORT_FEATURE_RESET);
                        if (ret < 0)
                            break;
                        usb_osal_msleep(DELAY_TIME_AFTER_RESET);

                        /* Re-read port status after reset */
                        ret = usbh_hub_get_portstatus(hub, port + 1, &port_status);
                        if (ret < 0)
                            break;
                        portstatus = port_status.wPortStatus;
                        if (!(portstatus & HUB_PORT_STATUS_CONNECTION)) {
                            ret = -USB_ERR_NOTCONN;
                            break;
                        }
                        if ((portstatus & HUB_PORT_STATUS_RESET) ||
                            !(portstatus & HUB_PORT_STATUS_ENABLE)) {
                            ret = -USB_ERR_IO;
                            break;
                        }

                        ret = usbh_hubport_setup(hub, port, speed);
                        if (ret < 0)
                            break;
                    }
                    if (ret < 0) {
                        usbh_hub_port_give_up(hub, port);
                        USB_LOG_ERR("Port %u enumerate fail\r\n", port + 1);
                    }
#endif
                } else {
                    /* Can be enabled here, if the connection bounced. */
                    usbh_hub_port_give_up(hub, port);

                    if (portstatus & HUB_PORT_STATUS_CONNECTION) {
                        USB_LOG_WRN("Port %u failed to enable after %u reset attempts, status:0x%04x, change:0x%04x\r\n",
                                    port + 1, HUB_PORT_RESET_RETRIES, portstatus, portchange);
                    } else {
                        USB_LOG_DBG("Port %u disconnected during reset%s, status:0x%04x, change:0x%04x\r\n",
                                    port + 1, forced ? " (forced re-enumeration)" : "",
                                    portstatus, portchange);
                    }
                    continue;
                }
            } else {
                child = &hub->child[port];
                /** release child sources */
                usbh_hubport_release(child);
                USB_LOG_INFO("Device on Bus %u, Hub %u, Port %u disconnected\r\n", hub->bus->busid, hub->index, port + 1);
            }
        }
    }

#ifndef CHERRY_USB_HC_DRV_DWC2
    /* Start next hub int transfer */
    if (!hub->is_roothub && hub->connected) {
        usb_osal_timer_start(hub->int_timer);
    }
#endif
}

static uint32_t usbh_hub_event_bit(struct usbh_bus *bus, struct usbh_hub *hub)
{
#if CONFIG_USBHOST_MAX_EXTHUBS > 0
    /* Not hub->index: a hub released in the meantime has lost it. */
    if (hub != &bus->hcd.roothub) {
        return 2U << (hub - g_hub_class);
    }
#endif
    return 1U;
}

/*
 * A hub reports a pending change again and again while the hub thread is busy.
 * Queue each hub only once: otherwise its repeats fill hub_mq, and the event of
 * another hub, such as an error of the root port, is lost.
 */
static int usbh_hub_queue_event(struct usbh_hub *hub)
{
    struct usbh_bus *bus = hub->bus;
    uint32_t bit = usbh_hub_event_bit(bus, hub);
    bool queued;
    size_t flags;
    int ret;

    /* The send can switch to the hub thread at once, so mark it before. */
    flags = usb_osal_enter_critical_section();
    queued = (bus->hub_events & bit) != 0;
    bus->hub_events |= bit;
    usb_osal_leave_critical_section(flags);

    if (queued) {
        return 0;
    }

    ret = usb_osal_mq_send(bus->hub_mq, (uintptr_t)hub);
    if (ret < 0) {
        flags = usb_osal_enter_critical_section();
        bus->hub_events &= ~bit;
        usb_osal_leave_critical_section(flags);
    }
    return ret;
}

static void usbh_hub_thread(void *argument)
{
    struct usbh_hub *hub;
    size_t flags;
    int ret = 0;

    struct usbh_bus *bus = (struct usbh_bus *)argument;

    while (1) {
        ret = usb_osal_mq_recv(bus->hub_mq, (uintptr_t *)&hub, USB_OSAL_WAITING_FOREVER);
        if (ret < 0) {
            continue;
        }
        flags = usb_osal_enter_critical_section();
        bus->hub_events &= ~usbh_hub_event_bit(bus, hub);
        usb_osal_leave_critical_section(flags);
        usbh_hub_events(hub);
    }
}

void usbh_hub_thread_wakeup(struct usbh_hub *hub)
{
    usbh_hub_queue_event(hub);
}

int usbh_hubport_reenumerate(struct usbh_hubport *hport)
{
    struct usbh_hub *hub;
    uint8_t mask;
    bool pending;
    size_t flags;
    int ret;

    if (!hport || !hport->connected || !hport->parent || !hport->bus) {
        return -USB_ERR_NOTCONN;
    }
    hub = hport->parent;
    if (!hub->connected || hub->bus != hport->bus || !hport->port ||
        hport->port > hub->hub_desc.bNbrPorts || hport->port >= 8) {
        return -USB_ERR_INVAL;
    }

    mask = 1 << hport->port;
    flags = usb_osal_enter_critical_section();
    if (!hport->connected || hport->parent != hub) {
        usb_osal_leave_critical_section(flags);
        return -USB_ERR_NOTCONN;
    }
    pending = (hub->force_reenumerate & mask) != 0;
    hub->force_reenumerate |= mask;
    usb_osal_leave_critical_section(flags);

    if (pending) {
        return 0;
    }
    ret = usbh_hub_queue_event(hub);
    if (ret < 0) {
        flags = usb_osal_enter_critical_section();
        hub->force_reenumerate &= ~mask;
        usb_osal_leave_critical_section(flags);
    }
    return ret;
}

int usbh_hub_initialize(struct usbh_bus *bus)
{
    char thread_name[32] = { 0 };
    int ret;

    bus->hub_events = 0;
    bus->hub_mq = usb_osal_mq_create(7);
    if (bus->hub_mq == NULL) {
        USB_LOG_ERR("Failed to create hub mq\r\n");
        return -1;
    }

    ret = usb_hc_init(bus);
    if (ret < 0) {
        USB_LOG_ERR("Failed to init host controller, ret=%d\r\n", ret);
        usb_osal_mq_delete(bus->hub_mq);
        bus->hub_mq = NULL;
        return ret;
    }

    snprintf(thread_name, 32, "usbh_hub%u", bus->busid);
    bus->hub_thread = usb_osal_thread_create(thread_name, CONFIG_USBHOST_PSC_STACKSIZE, CONFIG_USBHOST_PSC_PRIO, usbh_hub_thread, bus);
    if (bus->hub_thread == NULL) {
        USB_LOG_ERR("Failed to create hub thread\r\n");
        usb_hc_deinit(bus);
        usb_osal_mq_delete(bus->hub_mq);
        bus->hub_mq = NULL;
        return -1;
    }
    return 0;
}

int usbh_hub_deinitialize(struct usbh_bus *bus)
{
    usb_slist_t *hub_list;
    struct usbh_hubport *hport;
    size_t flags;

    flags = usb_osal_enter_critical_section();

    usb_slist_for_each(hub_list, &bus->hub_list)
    {
        struct usbh_hub *hub = usb_slist_entry(hub_list, struct usbh_hub, list);

        for (uint8_t port = 0; port < hub->hub_desc.bNbrPorts; port++) {
            hport = &hub->child[port];

            usbh_hubport_release(hport);
        }
    }

    usb_hc_deinit(bus);

    usb_osal_leave_critical_section(flags);

    usb_osal_mq_delete(bus->hub_mq);
    usb_osal_thread_delete(bus->hub_thread);

    return 0;
}

#if CONFIG_USBHOST_MAX_EXTHUBS > 0
const struct usbh_class_driver hub_class_driver = {
    .driver_name = "hub",
    .connect = usbh_hub_connect,
    .disconnect = usbh_hub_disconnect
};

CLASS_INFO_DEFINE const struct usbh_class_info hub_class_info = {
    .match_flags = USB_CLASS_MATCH_INTF_CLASS,
    .class = USB_DEVICE_CLASS_HUB,
    .subclass = 0,
    .protocol = 0,
    .vid = 0x00,
    .pid = 0x00,
    .class_driver = &hub_class_driver
};
#endif
